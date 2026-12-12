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
      move_port_block_id_ = pin_hit.block_id;
      move_port_pin_id_ = pin_hit.pin_id;
      move_port_old_pins_ = ActiveView().block(pin_hit.block_id).pins;
      drag_kind_ = DragKind::kMoveSubsystemPort;
      setCursor(Qt::CrossCursor);
      return;
    }
    drag_kind_ = DragKind::kWiring;
    wire_src_ = pin_hit;
    drag_start_world_ = QPointF(pin_hit.world_pos.x, pin_hit.world_pos.y);
    drag_current_world_ = drag_start_world_;
    hover_pin_ = PinHit{};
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
      drag_kind_ = DragKind::kWiring;
      dynamic_plus_block_id_ = dyn_plus_bid;
      wire_src_ = {true, dyn_plus_bid, 0,
                   localroute::Point{bit->second.rect.l, w.y()}};
      drag_start_world_ = QPointF(wire_src_.world_pos.x, wire_src_.world_pos.y);
      drag_current_world_ = w;
      hover_pin_ = PinHit{};
      hover_branch_target_ = BranchTargetHit{};
      setCursor(canvas_cursors::ArrowPlusBoxCursor());
      update();
      return;
    }
  }

  // Signal label or Block name label drag / slow-second-click inline rename.
  localroute::Id lbl_cid = 0;
  if (!canvas_locked && HitTestSignalLabel(event->pos(), &lbl_cid)) {
    drag_seg_conn_id_ = lbl_cid;
    move_label_block_id_ = 0;
    drag_duplicate_ = (event->modifiers() & Qt::ControlModifier) != 0;
    drag_kind_ = DragKind::kMoveLabel;
    drag_start_world_ = ScreenToWorld(event->pos());
    pending_dup_cmd_ = EditPayload{};
    if (const CanvasSignalState* sig = canvas_model_.FindSignal(lbl_cid)) {
      pending_dup_cmd_.signal_visuals.emplace_back(lbl_cid, *sig);
    }
    return;
  }
  localroute::Id name_bid = 0;
  if (!canvas_locked && HitTestBlockNameLabel(event->pos(), &name_bid)) {
    const qint64 now = fps_clock_.elapsed();
    if (selected_blocks_.count(name_bid) &&
        click_selected_candidate_block_ == name_bid &&
        now - click_selected_time_ms_ >= 350 &&
        now - click_selected_time_ms_ <= 1800) {
      click_selected_candidate_block_ = 0;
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
    drag_seg_conn_id_ = 0;
    move_label_block_id_ = name_bid;
    drag_kind_ = DragKind::kMoveLabel;
    pending_dup_cmd_ = EditPayload{};
    if (const CanvasBlockState* blk = canvas_model_.FindBlock(name_bid)) {
      pending_dup_cmd_.pin_block_id = name_bid;
      pending_dup_cmd_.old_block_visual = *blk;
      pending_dup_cmd_.has_block_visual = true;
    }
    return;
  }

  // Block hit (or multi-select bounding box border).
  const QPointF world_pos = ScreenToWorld(event->pos());
  const localroute::Id hit = HitTestBlock(world_pos);
  const auto& view = ActiveView();

  if (hit != std::numeric_limits<localroute::Id>::max()) {
    focused_block_id_ = hit;
    if (selection_mode_) {
      update();
      return;
    }
    if (canvas_locked) {
      if (shift_at_press_) {
        if (!selected_blocks_.insert(hit).second && selected_blocks_.size() > 1) {
          selected_blocks_.erase(hit);
          ReconcileReferenceSelection();
        } else if (reference_kind_ == ReferenceSelectionKind::kNone) {
          SetReferenceBlock(hit);
        }
      } else if (!selected_blocks_.count(hit)) {
        ClearAllSelectionSets();
        selected_blocks_.insert(hit);
        SetReferenceBlock(hit);
      } else if (reference_kind_ == ReferenceSelectionKind::kNone) {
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
      goto_tear_off_active_ = true;
      goto_tear_off_source_id_ = hit;
      drag_kind_ = DragKind::kMoveBlocks;
      drag_start_world_ = world_pos;
      drag_current_world_ = world_pos;
      drag_initial_rects_.clear();
      setCursor(canvas_cursors::ArrowPlusBoxCursor());
      update();
      return;
    }
    // Branch Gesture #4: selected wire + Ctrl+Click target block -> branch!
    if ((event->modifiers() & Qt::ControlModifier) &&
        selected_blocks_.empty() && highlighted_conns_.size() == 1 &&
        TryBranchToTargetBlock(*highlighted_conns_.begin(), hit)) {
      return;
    }

    canvas_model_.ClearHealingPrompts();
    const bool already_single =
        !(event->modifiers() &
          (Qt::ControlModifier | Qt::ShiftModifier | Qt::AltModifier)) &&
        !space_pressed_ && selected_blocks_.size() == 1 &&
        selected_blocks_.count(hit) == 1;
    if (already_single || !shift_at_press_ ||
        reference_kind_ == ReferenceSelectionKind::kNone) {
      SetReferenceBlock(hit);
    }
    active_guides_.clear();
    drag_initial_rects_.clear();

    if (event->modifiers() & Qt::ControlModifier) {
      ctrl_dup_armed_ = true;
      drag_duplicate_ = true;
      ctrl_click_block_ = hit;
      ctrl_press_screen_ = event->pos();
      ctrl_click_was_selected_ = selected_blocks_.count(hit) != 0;
      has_pending_dup_cmd_ = false;
      drag_kind_ = DragKind::kMoveBlocks;
      drag_start_world_ = world_pos;
      if (ctrl_click_was_selected_) {
        for (localroute::Id id : selected_blocks_) {
          const auto bit = view.all_blocks().find(id);
          if (bit != view.all_blocks().end()) {
            drag_initial_rects_.emplace(id, bit->second.rect);
          }
        }
      } else {
        const auto bit = view.all_blocks().find(hit);
        if (bit != view.all_blocks().end()) {
          drag_initial_rects_.emplace(hit, bit->second.rect);
        }
      }
      return;
    }
    ctrl_dup_armed_ = false;
    has_pending_dup_cmd_ = false;
    if (shift_at_press_) {
      if (!selected_blocks_.count(hit)) {
        selected_blocks_.insert(hit);
        if (reference_kind_ == ReferenceSelectionKind::kNone) {
          SetReferenceBlock(hit);
        }
      } else if (selected_blocks_.size() > 1) {
        // Defer Shift-deselect until release without drag so Shift+drag
        // moves and disconnects the full multi-selection.
        shift_click_toggle_pending_ = true;
        shift_click_block_ = hit;
      }
    } else if (!selected_blocks_.count(hit)) {
      ClearAllSelectionSets();
      selected_blocks_.insert(hit);
      SetReferenceBlock(hit);
    } else if (reference_kind_ == ReferenceSelectionKind::kNone) {
      SetReferenceBlock(hit);
    }
    pressed_already_single_selected_block_ = already_single;
    pressed_single_block_id_ = already_single ? hit : 0;
    click_selected_candidate_block_ = hit;
    click_selected_time_ms_ = fps_clock_.elapsed();
    drag_kind_ = DragKind::kMoveBlocks;
    drag_start_world_ = world_pos;
    for (localroute::Id id : selected_blocks_) {
      const auto bit = view.all_blocks().find(id);
      if (bit != view.all_blocks().end()) {
        drag_initial_rects_.emplace(id, bit->second.rect);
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
    if (selected_blocks_.empty()) {
      alt_ann_connector_active_ = false;
      active_annotation_id_ = 0;
      annotation_drag_initial_rect_ = {};
      drag_kind_ = DragKind::kMoveAnnotation;
      drag_start_world_ = world_pos;
      CaptureSelectedAnnotationsForDrag();
    } else {
      drag_kind_ = DragKind::kMoveBlocks;
      drag_start_world_ = world_pos;
      drag_initial_rects_.clear();
      for (localroute::Id id : selected_blocks_) {
        if (view.all_blocks().count(id)) {
          drag_initial_rects_.emplace(id, view.block(id).rect);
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
      seg_drag_before_routes_.clear();
      seg_drag_before_routes_.emplace_back(vtx_cid, rit->second);
      drag_seg_conn_id_ = vtx_cid;
      drag_vertex_index_ = vtx_idx;
      drag_kind_ = DragKind::kMoveVertex;
      const bool had_other_sel = !selected_blocks_.empty() ||
                                 !selected_dangling_ids_.empty() ||
                                 !selected_annotations_.empty() ||
                                 !selected_area_ids_.empty() ||
                                 selected_area_id_ != 0;
      ClearAllSelectionSets();
      highlighted_conns_.insert(vtx_cid);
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
      drag_kind_ = DragKind::kWiring;
      wire_src_ = {true, base.src, base.sp, branch_pt};
      drag_start_world_ = QPointF(branch_pt.x, branch_pt.y);
      drag_current_world_ = drag_start_world_;
      hover_pin_ = PinHit{};
      setCursor(Qt::CrossCursor);
      update();
      return;
    }

    seg_drag_before_routes_.clear();
    if (cit != view.all_conns().end()) {
      const localroute::Conn& base = cit->second;
      for (localroute::Id sib_cid : view.adjacent_conns(base.src)) {
        const auto scit = view.all_conns().find(sib_cid);
        const auto srit = view.all_routes().find(sib_cid);
        if (scit != view.all_conns().end() && srit != view.all_routes().end() &&
            scit->second.src == base.src && scit->second.sp == base.sp) {
          seg_drag_before_routes_.emplace_back(sib_cid, srit->second);
        }
      }
    }
    localroute::Point click_world{world_pos.x(), world_pos.y()};
    const std::vector<localroute::Id> subtree =
        CollectBranchSubtreeConns(seg_cid, event->pos(), &click_world);
    const bool had_prior_selection =
        shift_at_press_ && TotalSelectedItemCount() > 0;
    if (!shift_at_press_) {
      ClearAllSelectionSets();
    }
    for (localroute::Id cid : subtree) {
      highlighted_conns_.insert(cid);
    }
    if (!shift_at_press_ ||
        (!had_prior_selection &&
         reference_kind_ == ReferenceSelectionKind::kNone)) {
      SetReferenceConn(seg_cid);
    }
    last_signal_click_world_ = QPointF(click_world.x, click_world.y);
    has_last_signal_click_ = true;
    last_signal_click_conn_id_ = seg_cid;
    if (!canvas_locked) {
      drag_kind_ = DragKind::kMoveSegment;
      drag_seg_conn_id_ = seg_cid;
      drag_seg_index_ = seg_idx;
      drag_seg_is_vertical_ = seg_vert;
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
      drag_kind_ = DragKind::kWiring;
      wire_src_ = {true, cit->second.src, cit->second.sp, branch_pt};
      drag_start_world_ = QPointF(branch_pt.x, branch_pt.y);
      drag_current_world_ = drag_start_world_;
      hover_pin_ = PinHit{};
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
    if (shift_at_press_) {
      bool all_selected = !subtree.empty();
      for (localroute::Id cid : subtree) {
        if (!highlighted_conns_.count(cid)) {
          all_selected = false;
          break;
        }
      }
      if (all_selected) {
        for (localroute::Id cid : subtree) highlighted_conns_.erase(cid);
        ReconcileReferenceSelection();
      } else {
        const bool had_prior_selection = TotalSelectedItemCount() > 0;
        for (localroute::Id cid : subtree) highlighted_conns_.insert(cid);
        if (!had_prior_selection &&
            reference_kind_ == ReferenceSelectionKind::kNone) {
          SetReferenceConn(hit_cid);
        }
      }
    } else {
      ClearAllSelectionSets();
      for (localroute::Id cid : subtree) {
        highlighted_conns_.insert(cid);
      }
      SetReferenceConn(hit_cid);
    }
    last_signal_click_world_ = QPointF(click_world.x, click_world.y);
    has_last_signal_click_ = !highlighted_conns_.empty();
    last_signal_click_conn_id_ = hit_cid;
    if (simulation_visual_preview_enabled_ && !canvas_locked &&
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
    if (shift_at_press_) {
      if (!selected_dangling_ids_.insert(hit_dangling).second) {
        selected_dangling_ids_.erase(hit_dangling);
      }
      ReconcileReferenceSelection();
    } else {
      ClearAllSelectionSets();
      selected_dangling_ids_.insert(hit_dangling);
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
          alt_ann_connector_active_ = true;
          alt_ann_connector_id_ = ann_id;
          active_annotation_id_ = ann_id;
          drag_start_world_ = world_pos;
          drag_kind_ = DragKind::kMoveAnnotation;
          setCursor(Qt::CrossCursor);
          return;
        }
        if (!a.link_url.empty() && event->button() == Qt::LeftButton) {
          last_clicked_annotation_link_ = QString::fromUtf8(
              a.link_url.data(), static_cast<int>(a.link_url.size()));
          emit AnnotationLinkClicked(last_clicked_annotation_link_);
        }
        if (shift_at_press_) {
          if (!selected_annotations_.insert(ann_id).second) {
            selected_annotations_.erase(ann_id);
            SyncActionBarOverlay();
            update();
            emit SelectionChanged();
            return;
          }
        } else if (!selected_annotations_.count(ann_id)) {
          ClearAllSelectionSets();
          selected_annotations_.insert(ann_id);
        }
        if (canvas_locked) {
          SyncActionBarOverlay();
          update();
          emit SelectionChanged();
          return;
        }
        if (!selected_blocks_.empty() &&
            selected_annotations_.count(ann_id) != 0) {
          active_annotation_id_ = ann_id;
          annotation_drag_initial_rect_ = a.rect;
          drag_initial_rects_.clear();
          for (localroute::Id id : selected_blocks_) {
            const auto bit = view.all_blocks().find(id);
            if (bit != view.all_blocks().end()) {
              drag_initial_rects_.emplace(id, bit->second.rect);
            }
          }
          CaptureInternalDragRoutes();
          CaptureSelectedAnnotationsForDrag();
          drag_start_world_ = world_pos;
          drag_kind_ = DragKind::kMoveBlocks;
          UpdateViewportPriority();
          SetHintsMode(HintsMode::kMovement);
          SyncActionBarOverlay();
          update();
          emit SelectionChanged();
          return;
        }
        active_annotation_id_ = ann_id;
        annotation_drag_initial_rect_ = a.rect;
        CaptureSelectedAnnotationsForDrag();
        drag_start_world_ = world_pos;
        drag_kind_ = DragKind::kMoveAnnotation;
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
      selected_area_id_ = area_id;
      SyncActionBarOverlay();
      update();
      emit SelectionChanged();
      return;
    }
    for (const CanvasAnnotation& a : canvas_model_.annotations()) {
      if (a.id == area_id) {
        selected_area_id_ = area_id;
        active_annotation_id_ = area_id;
        annotation_drag_initial_rect_ = a.rect;
        drag_start_world_ = world_pos;
        drag_kind_ = DragKind::kMoveArea;
        area_drag_move_contents_ = !(event->modifiers() & Qt::AltModifier);
        area_drag_duplicate_ = (event->modifiers() & Qt::ControlModifier) != 0;
        area_dup_spawned_ = false;
        area_drag_block_ids_.clear();
        area_drag_block_initial_.clear();
        area_drag_ann_initial_.clear();
        area_drag_before_routes_.clear();
        if (area_drag_move_contents_ || area_drag_duplicate_) {
          for (const auto& kv : view.all_blocks()) {
            const localroute::Rect& br = kv.second.rect;
            if (br.l >= a.rect.l && br.r <= a.rect.r && br.t >= a.rect.t &&
                br.b <= a.rect.b) {
              area_drag_block_ids_.push_back(kv.first);
              area_drag_block_initial_.emplace(kv.first, br);
            }
          }
          for (const CanvasAnnotation& child : canvas_model_.annotations()) {
            if (child.id == area_id) continue;
            if (child.rect.l >= a.rect.l && child.rect.r <= a.rect.r &&
                child.rect.t >= a.rect.t && child.rect.b <= a.rect.b) {
              area_drag_ann_initial_.emplace_back(child.id, child.rect);
            }
          }
          std::unordered_set<localroute::Id> seen_conns;
          for (localroute::Id bid : area_drag_block_ids_) {
            for (localroute::Id cid : view.adjacent_conns(bid)) {
              if (!seen_conns.insert(cid).second) continue;
              const auto rit = view.all_routes().find(cid);
              if (rit != view.all_routes().end()) {
                area_drag_before_routes_.emplace_back(cid, rit->second);
              }
            }
          }
        }
        if (!area_drag_duplicate_) {
          ClearAllSelectionSets();
          selected_area_id_ = area_id;
        }
        SyncActionBarOverlay();
        update();
        return;
      }
    }
  }

  // Empty space (including interior of multi-select bounding box & Area body):
  // rubber-band marquee selection.
  if (selection_mode_) {
    focused_block_id_ = 0;
    update();
    return;
  }
  marquee_base_blocks_ = selected_blocks_;
  marquee_base_conns_ = highlighted_conns_;
  marquee_base_dangling_ = selected_dangling_ids_;
  marquee_base_annotations_ = selected_annotations_;
  marquee_base_areas_ = selected_area_ids_;
  marquee_base_area_id_ = selected_area_id_;
  marquee_base_ref_kind_ = reference_kind_;
  marquee_base_ref_block_id_ = reference_block_id_;
  marquee_base_ref_conn_id_ = reference_conn_id_;
  marquee_base_has_last_sig_click_ = has_last_signal_click_;
  marquee_base_last_sig_click_world_ = last_signal_click_world_;
  marquee_base_last_sig_click_conn_id_ = last_signal_click_conn_id_;
  marquee_enter_order_.clear();

  marquee_additive_ =
      (event->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier)) != 0;
  if (!marquee_additive_) {
    ClearAllSelectionSets();
  }
  has_empty_box_cue_ = false;
  drag_kind_ = DragKind::kRubberBand;
  drag_start_world_ = world_pos;
  drag_current_world_ = world_pos;
  SyncActionBarOverlay();
  update();
}

