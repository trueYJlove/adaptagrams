// Primary-button press handler for blocks, pins, wires, and resize handles.
// Initiates DragKind transitions, selection toggles, and click-connect flows.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <QColorDialog>
#include <QContextMenuEvent>
#include <QCursor>
#include <QDragEnterEvent>
#include <QDragLeaveEvent>
#include <QDragMoveEvent>
#include <QDropEvent>
#include <QFocusEvent>
#include <QInputDialog>
#include <QKeyEvent>
#include <QMenu>
#include <QMimeData>
#include <QMouseEvent>
#include <QMoveEvent>
#include <QNativeGestureEvent>
#include <QShowEvent>
#include <QWheelEvent>
#include <QtGlobal>
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "canvas/core/config_service.h"
#include "canvas_cursors.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas::core;

using namespace canvas_geometry;

void CanvasWidget::HandleMousePressPrimaryCanvas(QMouseEvent* event) {
  const bool canvas_locked = is_canvas_locked();
  // Layer 3 priority: Port magnetic zone (8px/zoom) -> PortWiring / Subsystem
  // port drag.
  const PinHit pin_hit =
      canvas_locked ? PinHit{}
                    : HitTestPin(event->pos(), interaction_config_.port_hit_radius_px);
  if (pin_hit.valid) {
    const CanvasBlockState* bv = canvas_model_.FindBlock(pin_hit.block_id);
    if ((event->modifiers() & Qt::AltModifier) && bv &&
        !bv->has_mask && !bv->protected_or_unloaded_model &&
        (bv->shape == BlockShape::kSubsystem ||
         bv->shape == BlockShape::kModelReference)) {
      BeginSubsystemPortMove(pin_hit.block_id, pin_hit.pin_id, event->pos());
      return;
    }
    interaction_.pointer.drag_kind = DragKind::kWiring;
    interaction_.wiring.wire_src = pin_hit;
    interaction_.pointer.drag_start_world =
        QPointF(pin_hit.world_pos.x, pin_hit.world_pos.y);
    interaction_.pointer.drag_current_world =
        interaction_.pointer.drag_start_world;
    interaction_.wiring.hover_pin = PinHit{};
    setCursor(Qt::CrossCursor);
    update();
    return;
  }

  // Subsystem 4-edge dynamic '+' port creation on Alt+click (prevents normal
  // click selection/drag from being hijacked).
  localroute::Id sub_edge_bid = 0;
  PinSide sub_edge_side = PinSide::kLeft;
  double sub_edge_frac = 0.5;
  if (!canvas_locked && (event->modifiers() & Qt::AltModifier) &&
      HitTestSubsystemEdge(event->pos(), &sub_edge_bid, &sub_edge_side,
                           &sub_edge_frac)) {
    AddSubsystemEdgePort(sub_edge_bid, sub_edge_side, sub_edge_frac);
    return;
  }

  // Multi-input left edge '+' hover drag-out to add new input port and wire.
  localroute::Id dyn_plus_bid = 0;
  if (!canvas_locked && HitTestMultiInputDynamicEdge(event->pos(), &dyn_plus_bid)) {
    const auto bit = ActiveView().all_blocks().find(dyn_plus_bid);
    if (bit != ActiveView().all_blocks().end()) {
      const QPointF w = ScreenToWorld(event->pos());
      interaction_.pointer.drag_kind = DragKind::kWiring;
      interaction_.wiring.dynamic_plus_block_id = dyn_plus_bid;
      interaction_.wiring.wire_src = {
          true, dyn_plus_bid, 0, localroute::Point{bit->second.rect.l, w.y()}};
      interaction_.pointer.drag_start_world =
          QPointF(interaction_.wiring.wire_src.world_pos.x,
                  interaction_.wiring.wire_src.world_pos.y);
      interaction_.pointer.drag_current_world = w;
      interaction_.wiring.hover_pin = PinHit{};
      interaction_.wiring.hover_branch_target = BranchTargetHit{};
      setCursor(canvas_cursors::ArrowPlusBoxCursor());
      update();
      return;
    }
  }

  // Signal label or Block name label drag / slow-second-click inline rename.
  localroute::Id lbl_cid = 0;
  if (!canvas_locked && HitTestSignalLabel(event->pos(), &lbl_cid)) {
    if (const auto* signal = canvas_model_.FindSignal(lbl_cid)) {
      interaction_.pointer.drag_kind = DragKind::kMoveLabel;
      if (event->modifiers() & Qt::ControlModifier) {
        active_gesture_.emplace<EditPayload::LabelEdit>(
            EditPayload::ExtraLabelChange{lbl_cid, signal->extra_labels, {}});
      } else {
        active_gesture_.emplace<EditPayload::LabelEdit>(
            EditPayload::SignalLabelChange{
                lbl_cid, EditPayload::SignalLabelPose::Read(*signal), {}});
      }
      return;
    }
  }
  localroute::Id name_bid = 0;
  if (!canvas_locked && HitTestBlockNameLabel(event->pos(), &name_bid)) {
    const qint64 now = render_state_.metrics.fps_clock.elapsed();
    if (interaction_.selection.blocks.count(name_bid) &&
        interaction_.selection.click_selected_candidate_block == name_bid &&
        now - interaction_.selection.click_selected_time_ms >= 350 &&
        now - interaction_.selection.click_selected_time_ms <= 1800) {
      interaction_.selection.click_selected_candidate_block = 0;
      const CanvasBlockState* vis = canvas_model_.FindBlock(name_bid);
      const auto bit = ActiveView().all_blocks().find(name_bid);
      if (vis && bit != ActiveView().all_blocks().end()) {
        const localroute::Rect& r = bit->second.rect;
        const double y =
            vis->name_placement == NamePlacement::kAbove ? r.t - 18.0 : r.b + 2.0;
        BeginInlineEdit(EditPayload::TextTarget::kBlockName, name_bid,
                        WorldToScreen(QPointF((r.l + r.r) * 0.5, y)), vis->name);
      }
      return;
    }
    if (const auto* block = canvas_model_.FindBlock(name_bid)) {
      interaction_.pointer.drag_kind = DragKind::kMoveLabel;
      active_gesture_.emplace<EditPayload::LabelEdit>(
          EditPayload::BlockLabelChange{name_bid, block->name_placement,
                                        block->name_placement});
      return;
    }
  }

  // Block hit (or multi-select bounding box border).
  const QPointF world_pos = ScreenToWorld(event->pos());
  const localroute::Id hit = HitTestBlock(world_pos);
  const auto& view = ActiveView();

  if (hit != std::numeric_limits<localroute::Id>::max()) {
    interaction_.pointer.focused_block_id = hit;
    if (interaction_.pointer.selection_mode) {
      update();
      return;
    }
    if (canvas_locked) {
      if (interaction_.pointer.shift_at_press) {
        if (!interaction_.selection.blocks.insert(hit).second &&
            interaction_.selection.blocks.size() > 1) {
          interaction_.selection.blocks.erase(hit);
          ReconcileReferenceSelection();
        } else if (interaction_.selection.reference_kind ==
                   ReferenceSelectionKind::kNone) {
          SetReferenceBlock(hit);
        }
      } else if (!interaction_.selection.blocks.count(hit)) {
        ClearAllSelectionSets();
        interaction_.selection.blocks.insert(hit);
        SetReferenceBlock(hit);
      } else if (interaction_.selection.reference_kind ==
                 ReferenceSelectionKind::kNone) {
        SetReferenceBlock(hit);
      }
      SyncActionBarOverlay();
      update();
      emit SelectionChanged();
      return;
    }
    const CanvasBlockState* hit_vis = canvas_model_.FindBlock(hit);
    if (hit_vis && hit_vis->kind == BlockKind::kBusSelector &&
        !(event->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier)) &&
        view.all_blocks().count(hit)) {
      const localroute::Rect& br = view.block(hit).rect;
      const double right_sx = WorldToScreen(QPointF(br.r, 0.0)).x();
      if (event->pos().x() >= right_sx - 12.0 &&
          event->pos().x() <= right_sx + 10.0) {
        OpenBusElementPicker(hit, event->pos());
        return;
      }
    }
    if (hit_vis &&
        (hit_vis->shape == BlockShape::kGoto ||
         hit_vis->shape == BlockShape::kFrom) &&
        (event->modifiers() & Qt::ControlModifier) &&
        (event->modifiers() & Qt::ShiftModifier)) {
      interaction_.selection.goto_tear_off_active = true;
      interaction_.selection.goto_tear_off_source_id = hit;
      interaction_.pointer.drag_kind = DragKind::kMoveBlocks;
      interaction_.pointer.drag_start_world = world_pos;
      interaction_.pointer.drag_current_world = world_pos;
      interaction_.block_drag.initial_rects.clear();
      setCursor(canvas_cursors::ArrowPlusBoxCursor());
      update();
      return;
    }
    // Branch Gesture #4: selected wire + Ctrl+Click target block -> branch!
    if ((event->modifiers() & Qt::ControlModifier) &&
        interaction_.selection.blocks.empty() &&
        interaction_.selection.highlighted_conns.size() == 1 &&
        TryBranchToTargetBlock(
            *interaction_.selection.highlighted_conns.begin(), hit)) {
      return;
    }

    canvas_model_.ClearHealingPrompts();
    const bool already_single =
        !(event->modifiers() &
          (Qt::ControlModifier | Qt::ShiftModifier | Qt::AltModifier)) &&
        !interaction_.pointer.space_pressed &&
        interaction_.selection.blocks.size() == 1 &&
        interaction_.selection.blocks.count(hit) == 1;
    if (already_single || !interaction_.pointer.shift_at_press ||
        interaction_.selection.reference_kind ==
            ReferenceSelectionKind::kNone) {
      SetReferenceBlock(hit);
    }
    interaction_.block_drag.active_guides.clear();
    interaction_.block_drag.initial_rects.clear();

    if (event->modifiers() & Qt::ControlModifier) {
      interaction_.block_drag.ctrl_dup_armed = true;
      interaction_.block_drag.duplicate = true;
      interaction_.block_drag.ctrl_click_block = hit;
      interaction_.block_drag.ctrl_press_screen = event->pos();
      interaction_.block_drag.ctrl_click_was_selected =
          interaction_.selection.blocks.count(hit) != 0;
      interaction_.block_drag.has_pending_dup_cmd = false;
      interaction_.pointer.drag_kind = DragKind::kMoveBlocks;
      interaction_.pointer.drag_start_world = world_pos;
      if (interaction_.block_drag.ctrl_click_was_selected) {
        for (localroute::Id id : interaction_.selection.blocks) {
          const auto bit = view.all_blocks().find(id);
          if (bit != view.all_blocks().end()) {
            interaction_.block_drag.initial_rects.emplace(id, bit->second.rect);
          }
        }
      } else {
        const auto bit = view.all_blocks().find(hit);
        if (bit != view.all_blocks().end()) {
          interaction_.block_drag.initial_rects.emplace(hit, bit->second.rect);
        }
      }
      return;
    }
    interaction_.block_drag.ctrl_dup_armed = false;
    interaction_.block_drag.has_pending_dup_cmd = false;
    if (interaction_.pointer.shift_at_press) {
      if (!interaction_.selection.blocks.count(hit)) {
        interaction_.selection.blocks.insert(hit);
        if (interaction_.selection.reference_kind ==
            ReferenceSelectionKind::kNone) {
          SetReferenceBlock(hit);
        }
      } else if (interaction_.selection.blocks.size() > 1) {
        // Defer Shift-deselect until release without drag so Shift+drag
        // moves and disconnects the full multi-selection.
        interaction_.pointer.shift_click_toggle_pending = true;
        interaction_.pointer.shift_click_block = hit;
      }
    } else if (!interaction_.selection.blocks.count(hit)) {
      ClearAllSelectionSets();
      interaction_.selection.blocks.insert(hit);
      SetReferenceBlock(hit);
    } else if (interaction_.selection.reference_kind ==
               ReferenceSelectionKind::kNone) {
      SetReferenceBlock(hit);
    }
    interaction_.selection.pressed_already_single_selected_block =
        already_single;
    interaction_.selection.pressed_single_block_id = already_single ? hit : 0;
    interaction_.selection.click_selected_candidate_block = hit;
    interaction_.selection.click_selected_time_ms =
        render_state_.metrics.fps_clock.elapsed();
    interaction_.pointer.drag_kind = DragKind::kMoveBlocks;
    interaction_.pointer.drag_start_world = world_pos;
    for (localroute::Id id : interaction_.selection.blocks) {
      const auto bit = view.all_blocks().find(id);
      if (bit != view.all_blocks().end()) {
        interaction_.block_drag.initial_rects.emplace(id, bit->second.rect);
      }
    }
    CaptureInternalDragRoutes();
    CaptureSelectedAnnotationsForDrag();
    UpdateViewportPriority();
    SetHintsMode(HintsMode::kMovement);
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  // Multi-selection group bounding box edge drags all selected items.
  if (!canvas_locked && HitTestMultiSelectionBoxEdge(event->pos())) {
    if (interaction_.selection.blocks.empty()) {
      active_gesture_.emplace<std::monostate>();
      interaction_.pointer.drag_kind = DragKind::kMoveAnnotation;
      interaction_.pointer.drag_start_world = world_pos;
      CaptureSelectedAnnotationsForDrag();
    } else {
      interaction_.pointer.drag_kind = DragKind::kMoveBlocks;
      interaction_.pointer.drag_start_world = world_pos;
      interaction_.block_drag.initial_rects.clear();
      for (localroute::Id id : interaction_.selection.blocks) {
        if (view.all_blocks().count(id)) {
          interaction_.block_drag.initial_rects.emplace(id,
                                                        view.block(id).rect);
        }
      }
      CaptureInternalDragRoutes();
      CaptureSelectedAnnotationsForDrag();
    }
    setCursor(Qt::SizeAllCursor);
    UpdateViewportPriority();
    SetHintsMode(HintsMode::kMovement);
    SyncActionBarOverlay();
    update();
    return;
  }

  // Layer 2: Wire vertex Shift+Drag diagonal edit (VertexDragging).
  localroute::Id vtx_cid = 0;
  std::size_t vtx_idx = 0;
  if (!canvas_locked && (event->modifiers() & Qt::ShiftModifier) &&
      HitTestWireVertex(event->pos(), &vtx_cid, &vtx_idx)) {
    const auto rit = view.all_routes().find(vtx_cid);
    if (rit != view.all_routes().end()) {
      const auto* signal = canvas_model_.FindSignal(vtx_cid);
      active_gesture_.emplace<VertexDragSession>(
          VertexDragSession{vtx_cid, vtx_idx, rit->second,
                            signal && signal->is_diagonal_manual, false});
      interaction_.pointer.drag_kind = DragKind::kMoveVertex;
      const bool had_other_sel = !interaction_.selection.blocks.empty() ||
                                 !interaction_.selection.dangling_ids.empty() ||
                                 !interaction_.selection.annotations.empty() ||
                                 !interaction_.selection.area_ids.empty() ||
                                 interaction_.selection.selected_area_id != 0;
      ClearAllSelectionSets();
      interaction_.selection.highlighted_conns.insert(vtx_cid);
      if (had_other_sel) {
        InvalidateMinimapCache(false);
        emit SelectionChanged();
      }
      return;
    }
  }

  // Layer 2: Wire segment hit (Ctrl+Drag branch #1 vs orthogonal segment drag).
  localroute::Id seg_cid = 0;
  std::size_t seg_idx = 0;
  bool seg_vert = false;
  if (HitTestWireSegment(event->pos(), &seg_cid, &seg_idx, &seg_vert)) {
    const auto cit = view.all_conns().find(seg_cid);
    const auto rit = view.all_routes().find(seg_cid);
    if (!canvas_locked && (event->modifiers() & Qt::ControlModifier) &&
        cit != view.all_conns().end() && rit != view.all_routes().end() &&
        seg_idx + 1 < rit->second.points.size()) {
      const localroute::Conn& base = cit->second;
      const auto& p0 = rit->second.points[seg_idx];
      const auto& p1 = rit->second.points[seg_idx + 1];
      localroute::Point branch_pt =
          seg_vert ? localroute::Point{p0.x,
                                       std::clamp(world_pos.y(),
                                                  std::min(p0.y, p1.y),
                                                  std::max(p0.y, p1.y))}
                   : localroute::Point{std::clamp(world_pos.x(),
                                                  std::min(p0.x, p1.x),
                                                  std::max(p0.x, p1.x)),
                                       p0.y};
      interaction_.pointer.drag_kind = DragKind::kWiring;
      interaction_.wiring.wire_src = {true, base.src, base.sp, branch_pt};
      interaction_.pointer.drag_start_world = QPointF(branch_pt.x, branch_pt.y);
      interaction_.pointer.drag_current_world =
          interaction_.pointer.drag_start_world;
      interaction_.wiring.hover_pin = PinHit{};
      setCursor(Qt::CrossCursor);
      update();
      return;
    }

    localroute::Point click_world{world_pos.x(), world_pos.y()};
    const std::vector<localroute::Id> subtree =
        CollectBranchSubtreeConns(seg_cid, event->pos(), &click_world);
    const bool had_prior_selection =
        interaction_.pointer.shift_at_press && TotalSelectedItemCount() > 0;
    if (!interaction_.pointer.shift_at_press) {
      ClearAllSelectionSets();
    }
    for (localroute::Id cid : subtree) {
      interaction_.selection.highlighted_conns.insert(cid);
    }
    if (!interaction_.pointer.shift_at_press ||
        (!had_prior_selection && interaction_.selection.reference_kind ==
                                     ReferenceSelectionKind::kNone)) {
      SetReferenceConn(seg_cid);
    }
    interaction_.selection.last_signal_click_world =
        QPointF(click_world.x, click_world.y);
    interaction_.selection.has_last_signal_click = true;
    interaction_.selection.last_signal_click_conn_id = seg_cid;
    if (!canvas_locked) {
      interaction_.pointer.drag_kind = DragKind::kMoveSegment;
      active_gesture_.emplace<SegmentDragSession>(SegmentDragSession{
          seg_cid, seg_idx, seg_vert, world_pos, {}, {}, {}});
      setCursor(seg_vert ? Qt::SizeHorCursor : Qt::SizeVerCursor);
    }
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  localroute::Id hit_cid = 0;
  if (!canvas_locked && (event->modifiers() & Qt::ControlModifier) &&
      HitTestWire(event->pos(), &hit_cid)) {
    const auto cit = view.all_conns().find(hit_cid);
    const auto rit = view.all_routes().find(hit_cid);
    if (cit != view.all_conns().end() && rit != view.all_routes().end() &&
        rit->second.points.size() >= 2) {
      const auto& pts = rit->second.points;
      localroute::Point branch_pt = pts.front();
      double best_d2 = std::numeric_limits<double>::max();
      for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
        const localroute::Point pr = ProjectPointToSeg(
            world_pos, QPointF(pts[i].x, pts[i].y),
            QPointF(pts[i + 1].x, pts[i + 1].y));
        const double d2 = (world_pos.x() - pr.x) * (world_pos.x() - pr.x) +
                          (world_pos.y() - pr.y) * (world_pos.y() - pr.y);
        if (d2 < best_d2) {
          best_d2 = d2;
          branch_pt = pr;
        }
      }
      interaction_.pointer.drag_kind = DragKind::kWiring;
      interaction_.wiring.wire_src = {true, cit->second.src, cit->second.sp,
                                      branch_pt};
      interaction_.pointer.drag_start_world = QPointF(branch_pt.x, branch_pt.y);
      interaction_.pointer.drag_current_world =
          interaction_.pointer.drag_start_world;
      interaction_.wiring.hover_pin = PinHit{};
      setCursor(Qt::CrossCursor);
      update();
      return;
    }
  }
  if (!(event->modifiers() & Qt::ControlModifier) &&
      HitTestWire(event->pos(), &hit_cid)) {
    localroute::Point click_world{world_pos.x(), world_pos.y()};
    const std::vector<localroute::Id> subtree =
        CollectBranchSubtreeConns(hit_cid, event->pos(), &click_world);
    if (interaction_.pointer.shift_at_press) {
      bool all_selected = !subtree.empty();
      for (localroute::Id cid : subtree) {
        if (!interaction_.selection.highlighted_conns.count(cid)) {
          all_selected = false;
          break;
        }
      }
      if (all_selected) {
        for (localroute::Id cid : subtree)
          interaction_.selection.highlighted_conns.erase(cid);
        ReconcileReferenceSelection();
      } else {
        const bool had_prior_selection = TotalSelectedItemCount() > 0;
        for (localroute::Id cid : subtree)
          interaction_.selection.highlighted_conns.insert(cid);
        if (!had_prior_selection && interaction_.selection.reference_kind ==
                                        ReferenceSelectionKind::kNone) {
          SetReferenceConn(hit_cid);
        }
      }
    } else {
      ClearAllSelectionSets();
      for (localroute::Id cid : subtree) {
        interaction_.selection.highlighted_conns.insert(cid);
      }
      SetReferenceConn(hit_cid);
    }
    interaction_.selection.last_signal_click_world =
        QPointF(click_world.x, click_world.y);
    interaction_.selection.has_last_signal_click =
        !interaction_.selection.highlighted_conns.empty();
    interaction_.selection.last_signal_click_conn_id = hit_cid;
    if (scene_.visual.simulation_preview_enabled && !canvas_locked &&
        !subtree.empty()) {
      for (localroute::Id cid : subtree) {
        CanvasSignalState& s = canvas_model_.EnsureSignal(cid);
        s.simulation_value_visible = !s.simulation_value_visible;
      }
      MarkProjectModified();
    }
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  localroute::Id hit_dangling = 0;
  if (HitTestDanglingSignal(event->pos(), &hit_dangling)) {
    if (interaction_.pointer.shift_at_press) {
      if (!interaction_.selection.dangling_ids.insert(hit_dangling).second) {
        interaction_.selection.dangling_ids.erase(hit_dangling);
      }
      ReconcileReferenceSelection();
    } else {
      ClearAllSelectionSets();
      interaction_.selection.dangling_ids.insert(hit_dangling);
    }
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  // Non-area Annotations.
  const localroute::Id ann_id = HitTestAnnotation(world_pos, false);
  if (ann_id != 0) {
    for (const CanvasAnnotation& a : canvas_model_.annotations()) {
      if (a.id == ann_id) {
        if (!canvas_locked && (event->modifiers() & Qt::AltModifier) &&
            event->button() == Qt::LeftButton) {
          active_gesture_.emplace<AnnotationLinkSession>(
              AnnotationLinkSession{ann_id, world_pos, world_pos});
          interaction_.pointer.drag_kind = DragKind::kLinkAnnotation;
          setCursor(Qt::CrossCursor);
          return;
        }
        if (!a.link_url.empty() && event->button() == Qt::LeftButton) {
          last_clicked_annotation_link_ = QString::fromUtf8(
              a.link_url.data(), static_cast<int>(a.link_url.size()));
          emit AnnotationLinkClicked(last_clicked_annotation_link_);
        }
        if (interaction_.pointer.shift_at_press) {
          if (!interaction_.selection.annotations.insert(ann_id).second) {
            interaction_.selection.annotations.erase(ann_id);
            SyncActionBarOverlay();
            update();
            emit SelectionChanged();
            return;
          }
        } else if (!interaction_.selection.annotations.count(ann_id)) {
          ClearAllSelectionSets();
          interaction_.selection.annotations.insert(ann_id);
        }
        if (canvas_locked) {
          SyncActionBarOverlay();
          update();
          emit SelectionChanged();
          return;
        }
        if (!interaction_.selection.blocks.empty() &&
            interaction_.selection.annotations.count(ann_id) != 0) {
          interaction_.block_drag.initial_rects.clear();
          for (localroute::Id id : interaction_.selection.blocks) {
            const auto bit = view.all_blocks().find(id);
            if (bit != view.all_blocks().end()) {
              interaction_.block_drag.initial_rects.emplace(id,
                                                            bit->second.rect);
            }
          }
          CaptureInternalDragRoutes();
          CaptureSelectedAnnotationsForDrag();
          interaction_.pointer.drag_start_world = world_pos;
          interaction_.pointer.drag_kind = DragKind::kMoveBlocks;
          UpdateViewportPriority();
          SetHintsMode(HintsMode::kMovement);
          SyncActionBarOverlay();
          update();
          emit SelectionChanged();
          return;
        }
        active_gesture_.emplace<AnnotationMoveSession>(
            AnnotationMoveSession{ann_id, a.rect});
        interaction_.pointer.drag_kind = DragKind::kMoveAnnotation;
        CaptureSelectedAnnotationsForDrag();
        interaction_.pointer.drag_start_world = world_pos;
        SyncActionBarOverlay();
        update();
        emit SelectionChanged();
        return;
      }
    }
  }

  // Layer 1: Area 6px grip edge drag.
  int area_edge = -1;
  const localroute::Id area_id = HitTestAreaGrip(event->pos(), &area_edge);
  if (area_id != 0) {
    if (canvas_locked) {
      ClearAllSelectionSets();
      interaction_.selection.selected_area_id = area_id;
      SyncActionBarOverlay();
      update();
      emit SelectionChanged();
      return;
    }
    for (const CanvasAnnotation& a : canvas_model_.annotations()) {
      if (a.id == area_id) {
        interaction_.selection.selected_area_id = area_id;
        interaction_.pointer.drag_start_world = world_pos;
        interaction_.pointer.drag_kind = DragKind::kMoveArea;
        auto& area = active_gesture_.emplace<AreaDragSession>();
        area.area_id = area_id;
        area.initial_rect = a.rect;
        area.move_contents = !(event->modifiers() & Qt::AltModifier);
        area.duplicate = (event->modifiers() & Qt::ControlModifier) != 0;
        area.dup_spawned = false;
        if (area.move_contents || area.duplicate) {
          for (const auto& kv : view.all_blocks()) {
            const localroute::Rect& br = kv.second.rect;
            if (br.l >= a.rect.l && br.r <= a.rect.r && br.t >= a.rect.t &&
                br.b <= a.rect.b) {
              area.block_ids.push_back(kv.first);
              area.block_initial.emplace(kv.first, br);
            }
          }
          for (const CanvasAnnotation& child : canvas_model_.annotations()) {
            if (child.id == area_id) continue;
            if (child.rect.l >= a.rect.l && child.rect.r <= a.rect.r &&
                child.rect.t >= a.rect.t && child.rect.b <= a.rect.b) {
              area.ann_initial.emplace_back(child.id, child.rect);
            }
          }
          std::unordered_set<localroute::Id> seen_conns;
          for (localroute::Id bid : area.block_ids) {
            for (localroute::Id cid : view.adjacent_conns(bid)) {
              if (!seen_conns.insert(cid).second) continue;
              const auto rit = view.all_routes().find(cid);
              if (rit != view.all_routes().end()) {
                area.before_routes.emplace_back(cid, rit->second);
              }
            }
          }
        }
        if (!area.duplicate) {
          ClearAllSelectionSets();
          interaction_.selection.selected_area_id = area_id;
        }
        SyncActionBarOverlay();
        update();
        return;
      }
    }
  }

  // Empty space (including interior of multi-select bounding box & Area body):
  // rubber-band marquee selection.
  if (interaction_.pointer.selection_mode) {
    interaction_.pointer.focused_block_id = 0;
    update();
    return;
  }
  auto& marquee = active_gesture_.emplace<MarqueeSession>();
  marquee.base_blocks = interaction_.selection.blocks;
  marquee.base_conns = interaction_.selection.highlighted_conns;
  marquee.base_dangling = interaction_.selection.dangling_ids;
  marquee.base_annotations = interaction_.selection.annotations;
  marquee.base_areas = interaction_.selection.area_ids;
  marquee.base_area_id = interaction_.selection.selected_area_id;
  marquee.base_ref_kind = interaction_.selection.reference_kind;
  marquee.base_ref_block_id = interaction_.selection.reference_block_id;
  marquee.base_ref_conn_id = interaction_.selection.reference_conn_id;
  marquee.base_has_last_sig_click =
      interaction_.selection.has_last_signal_click;
  marquee.base_last_sig_click_world =
      interaction_.selection.last_signal_click_world;
  marquee.base_last_sig_click_conn_id =
      interaction_.selection.last_signal_click_conn_id;
  marquee.additive =
      (event->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier)) != 0;
  if (!marquee.additive) {
    ClearAllSelectionSets();
  }
  interaction_.pointer.has_empty_box_cue = false;
  interaction_.pointer.drag_kind = DragKind::kRubberBand;
  interaction_.pointer.drag_start_world = world_pos;
  interaction_.pointer.drag_current_world = world_pos;
  SyncActionBarOverlay();
  update();
}

