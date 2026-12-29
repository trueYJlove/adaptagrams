// Mouse-move tracking, active drag updates, and edge-scroll timer ticks.
// Drives live block dragging, marquee updates, wiring previews, and panning.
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

// 鼠标移动状态机：严格依据按下瞬间的修饰键快照区分起手动作与拖中约束
// （如起手 Shift 断线移出 vs 裸拖途中 Shift 锁轴），复制/拖拽均过系统阈值。
void CanvasWidget::mouseMoveEvent(QMouseEvent* event) {
  const QPointF pos = event->pos();
  interaction_.pointer.pointer_in_canvas = true;
  UpdateEdgeScrollTimer(pos, event->modifiers(), event->buttons());

  auto add_drag_copy = [&](localroute::Id source, localroute::Block copy,
                           EditPayload& command,
                           canvas::core::CopyNameBatch& names) {
    const auto id = copy.id;
    command.blocks.push_back(copy);
    const auto* original = canvas_model_.FindBlock(source);
    if (original) {
      CanvasBlockState visual = *original;
      visual.name = names.Allocate(visual.name);
      visual.z_order = canvas_model_.NextZOrder();
      canvas_model_.EnsureBlock(id, visual.name) = visual;
      command.block_visuals.emplace_back(id, visual);
    }
    AddBlockIncremental(std::move(copy));
    // Older projects can omit visual data. Keep the actual fallback name
    // inserted above visible to later allocations in this same drag.
    if (!original) names.Include(canvas_model_.FindBlock(id)->name);
  };

  if (interaction_.pointer.drag_kind == DragKind::kPan) {
    const QPointF delta = pos - interaction_.pointer.last_mouse_pos;
    interaction_.pointer.last_mouse_pos = pos;
    pan_offset_ += delta;
    UpdateViewportPriority();
    update();
    return;
  }
  if (interaction_.pointer.drag_kind == DragKind::kMinimapPan) {
    if (!ShouldShowMinimap()) {
      CancelActiveDrag();
      return;
    }
    localroute::Rect bounds;
    double scale = 1.0;
    const QRectF map = MinimapInnerRect(MinimapRect(), &bounds, &scale);
    const double wb_w = std::max(1.0, bounds.r - bounds.l);
    const double wb_h = std::max(1.0, bounds.b - bounds.t);
    const double nx =
        std::clamp((pos.x() - map.left()) / std::max(1.0, map.width()), 0.0,
                   1.0);
    const double ny =
        std::clamp((pos.y() - map.top()) / std::max(1.0, map.height()), 0.0,
                   1.0);
    QPointF target_center(bounds.l + nx * wb_w, bounds.t + ny * wb_h);
    if (interaction_.pointer.minimap_pan_has_offset) {
      target_center += interaction_.pointer.minimap_pan_grab_offset_world;
    }
    PanViewportCenterTo(target_center);
    interaction_.pointer.last_mouse_pos = pos;
    return;
  }
  if (interaction_.pointer.drag_kind == DragKind::kHudDrag) {
    const auto* hud = Gesture<HudDragSession>();
    if (!scene_.visual.hud_visible || !hud) {
      CancelActiveDrag();
      return;
    }
    const QRectF cur = HudRect();
    const double max_x = std::max(12.0, width() - cur.width() - 12.0);
    const double max_y = std::max(12.0, height() - cur.height() - 12.0);
    const QPointF raw = pos - hud->grab_offset;
    scene_.visual.hud_pos = QPointF(std::clamp(raw.x(), 12.0, max_x),
                                    std::clamp(raw.y(), 12.0, max_y));
    scene_.visual.hud_has_custom_pos = true;
    interaction_.pointer.last_mouse_pos = pos;
    update();
    return;
  }
  if (interaction_.pointer.drag_kind == DragKind::kRightPress) {
    if (is_canvas_locked()) return;
    const QPointF delta = pos - interaction_.pointer.right_press_screen;
    const double threshold = QApplication::startDragDistance();
    if (delta.x() * delta.x() + delta.y() * delta.y() < threshold * threshold) {
      return;
    }
    interaction_.pointer.right_drag_exceeded = true;
    if (interaction_.pointer.right_target_block_id !=
        std::numeric_limits<localroute::Id>::max()) {
      const auto& view = ActiveView();
      interaction_.block_drag.ctrl_dup_armed = true;
      interaction_.block_drag.duplicate = true;
      interaction_.block_drag.ctrl_click_block =
          interaction_.pointer.right_target_block_id;
      interaction_.block_drag.ctrl_press_screen =
          interaction_.pointer.right_press_screen;
      interaction_.block_drag.ctrl_click_was_selected =
          interaction_.selection.blocks.count(
              interaction_.pointer.right_target_block_id) != 0;
      interaction_.block_drag.has_pending_dup_cmd = false;
      interaction_.block_drag.initial_rects.clear();
      if (interaction_.block_drag.ctrl_click_was_selected) {
        for (localroute::Id id : interaction_.selection.blocks) {
          if (view.all_blocks().count(id)) {
            interaction_.block_drag.initial_rects.emplace(id,
                                                          view.block(id).rect);
          }
        }
      } else if (view.all_blocks().count(
                     interaction_.pointer.right_target_block_id)) {
        interaction_.block_drag.initial_rects.emplace(
            interaction_.pointer.right_target_block_id,
            view.block(interaction_.pointer.right_target_block_id).rect);
      }
      interaction_.pointer.drag_start_world =
          interaction_.pointer.right_press_world;
      interaction_.pointer.drag_kind = DragKind::kMoveBlocks;
      mouseMoveEvent(event);
      return;
    }
    if (interaction_.pointer.right_target_conn_id != 0) {
      const auto& view = ActiveView();
      const auto conn =
          view.all_conns().find(interaction_.pointer.right_target_conn_id);
      const auto route =
          view.all_routes().find(interaction_.pointer.right_target_conn_id);
      if (conn != view.all_conns().end() && route != view.all_routes().end() &&
          route->second.points.size() >= 2) {
        const auto& pts = route->second.points;
        const QPointF world = ScreenToWorld(pos);
        localroute::Point branch = pts.front();
        double best_d2 = std::numeric_limits<double>::max();
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
          const localroute::Point pr = ProjectPointToSeg(
              interaction_.pointer.right_press_world,
              QPointF(pts[i].x, pts[i].y), QPointF(pts[i + 1].x, pts[i + 1].y));
          const double d2 =
              (interaction_.pointer.right_press_world.x() - pr.x) *
                  (interaction_.pointer.right_press_world.x() - pr.x) +
              (interaction_.pointer.right_press_world.y() - pr.y) *
                  (interaction_.pointer.right_press_world.y() - pr.y);
          if (d2 < best_d2) {
            best_d2 = d2;
            branch = pr;
          }
        }
        interaction_.wiring.wire_src = {true, conn->second.src, conn->second.sp,
                                        branch};
        interaction_.pointer.drag_start_world = QPointF(branch.x, branch.y);
        interaction_.pointer.drag_current_world = world;
        interaction_.wiring.hover_pin =
            HitTestPin(pos, interaction_config_.port_hit_radius_px, true);
        interaction_.pointer.drag_kind = DragKind::kWiring;
        setCursor(Qt::CrossCursor);
        update();
        return;
      }
    }
    interaction_.pointer.drag_kind = DragKind::kNone;
    return;
  }
  interaction_.pointer.last_mouse_pos = pos;

  if (interaction_.pointer.drag_kind == DragKind::kResizeBlock) {
    UpdateBlockResize(pos, event->modifiers());
    return;
  }
  if (interaction_.pointer.drag_kind == DragKind::kMoveSubsystemPort) {
    UpdateSubsystemPortMove(pos);
    return;
  }
  if (interaction_.pointer.drag_kind == DragKind::kReattachEndpoint) {
    UpdateReattachEndpointDrag(pos);
    return;
  }
  if (interaction_.pointer.drag_kind == DragKind::kDragDanglingEndpoint) {
    UpdateDragDanglingEndpoint(pos);
    return;
  }
  if (interaction_.pointer.drag_kind == DragKind::kMoveVertex) {
    UpdateVertexDiagonalDrag(pos);
    return;
  }
  if (interaction_.pointer.drag_kind == DragKind::kLinkAnnotation) {
    if (auto* link = Gesture<AnnotationLinkSession>()) {
      link->pointer = ScreenToWorld(pos);
    }
    update();
    return;
  }
  if (interaction_.pointer.drag_kind == DragKind::kMoveAnnotation) {
    const QPointF w = ScreenToWorld(pos);
    const double dx = w.x() - interaction_.pointer.drag_start_world.x();
    const double dy = w.y() - interaction_.pointer.drag_start_world.y();
    if (!interaction_.block_drag.initial_annotations.empty()) {
      for (CanvasAnnotation& a : canvas_model_.annotations()) {
        for (const auto& init : interaction_.block_drag.initial_annotations) {
          if (a.id == init.first) {
            a.rect = {init.second.l + dx, init.second.t + dy,
                      init.second.r + dx, init.second.b + dy};
            break;
          }
        }
      }
    } else if (const auto* note = Gesture<AnnotationMoveSession>()) {
      for (CanvasAnnotation& a : canvas_model_.annotations()) {
        if (a.id == note->id) {
          a.rect = {note->initial_rect.l + dx, note->initial_rect.t + dy,
                    note->initial_rect.r + dx, note->initial_rect.b + dy};
          break;
        }
      }
    }
    update();
    return;
  }
  if (interaction_.pointer.drag_kind == DragKind::kMoveArea) {
    auto* area = Gesture<AreaDragSession>();
    if (!area) return;
    const QPointF w = ScreenToWorld(pos);
    const double dx = w.x() - interaction_.pointer.drag_start_world.x();
    const double dy = w.y() - interaction_.pointer.drag_start_world.y();
    if (area->duplicate && !area->dup_spawned) {
      const QPointF delta_px =
          pos - WorldToScreen(interaction_.pointer.drag_start_world);
      const double threshold = QApplication::startDragDistance();
      if (delta_px.x() * delta_px.x() + delta_px.y() * delta_px.y() <
          threshold * threshold) {
        return;
      }
      BlockCopies copies;
      if (!BeginAreaCopy(&copies)) {
        CancelActiveDrag();
        return;
      }
      const auto& view = ActiveView();
      const auto& old_to_new = copies.ids;
      std::unordered_map<localroute::Id, localroute::Rect> new_blk_init;
      std::vector<localroute::Id> new_blk_ids;
      canvas::core::CopyNameBatch names(canvas_model_);
      for (localroute::Id old_bid : area->block_ids) {
        const auto bit = view.all_blocks().find(old_bid);
        if (bit == view.all_blocks().end()) continue;
        localroute::Block copy = bit->second;
        copy.id = old_to_new.at(old_bid);
        new_blk_init.emplace(copy.id, copy.rect);
        new_blk_ids.push_back(copy.id);
        add_drag_copy(old_bid, std::move(copy),
                      interaction_.block_drag.pending_dup_cmd, names);
      }
      std::unordered_set<localroute::Id> seen_conns;
      for (localroute::Id old_bid : area->block_ids) {
        for (localroute::Id cid : view.adjacent_conns(old_bid)) {
          if (!seen_conns.insert(cid).second) continue;
          const auto cit = view.all_conns().find(cid);
          if (cit == view.all_conns().end()) continue;
          const auto sit = old_to_new.find(cit->second.src);
          const auto dit = old_to_new.find(cit->second.dst);
          if (sit != old_to_new.end() && dit != old_to_new.end()) {
            const localroute::Conn nc{scene_.routing.next_conn_id++,
                                      sit->second, cit->second.sp, dit->second,
                                      cit->second.dp};
            interaction_.block_drag.pending_dup_cmd.conns.push_back(nc);
            if (const CanvasSignalState* ov = canvas_model_.FindSignal(cid)) {
              CanvasSignalState cv = *ov;
              canvas_model_.EnsureSignal(nc.id) = cv;
              interaction_.block_drag.pending_dup_cmd.signal_visuals
                  .emplace_back(nc.id, cv);
            }
          }
        }
      }
      for (const localroute::Conn& nc :
           interaction_.block_drag.pending_dup_cmd.conns) {
        AddConnectorIncremental(nc, nullptr, /*sync_nets=*/false);
      }
      if (!interaction_.block_drag.pending_dup_cmd.conns.empty()) {
        SyncRouterEquipotentialNets();
      }
      InstallCopiedPages(&copies);
      area->block_ids = std::move(new_blk_ids);
      area->block_initial = std::move(new_blk_init);
      area->before_routes.clear();
      interaction_.block_drag.has_pending_dup_cmd = true;
    }

    for (CanvasAnnotation& a : canvas_model_.annotations()) {
      if (a.id == area->area_id) {
        a.rect = {area->initial_rect.l + dx, area->initial_rect.t + dy,
                  area->initial_rect.r + dx, area->initial_rect.b + dy};
        continue;
      }
      for (const auto& child : area->ann_initial) {
        if (a.id == child.first) {
          a.rect = {child.second.l + dx, child.second.t + dy,
                    child.second.r + dx, child.second.b + dy};
          break;
        }
      }
    }
    if ((area->move_contents || area->dup_spawned) &&
        !area->block_initial.empty()) {
      std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
      moves.reserve(area->block_initial.size());
      for (const auto& kv : area->block_initial) {
        moves.push_back({kv.first,
                         {kv.second.l + dx, kv.second.t + dy,
                          kv.second.r + dx, kv.second.b + dy}});
      }
      ApplyBlockMovesDelta(moves);
    }
    InvalidateMinimapCache(true);
    update();
    return;
  }
  if (interaction_.pointer.drag_kind == DragKind::kMoveLabel) {
    const auto* label_edit = Gesture<EditPayload::LabelEdit>();
    if (!label_edit) return;
    const QPointF w = ScreenToWorld(pos);
    const auto* move = std::get_if<EditPayload::SignalLabelChange>(label_edit);
    const auto* copy = std::get_if<EditPayload::ExtraLabelChange>(label_edit);
    if (move || copy) {
      const auto id = move ? move->id : copy->id;
      if (CanvasSignalState* s = canvas_model_.FindSignal(id)) {
        const auto rit = ActiveView().all_routes().find(id);
        if (rit != ActiveView().all_routes().end() &&
            rit->second.points.size() >= 2) {
          const auto& pts = rit->second.points;
          double best_d2 = std::numeric_limits<double>::max();
          double total = 0.0;
          for (std::size_t i = 1; i < pts.size(); ++i) {
            total += std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
          }
          double accum = 0.0;
          double best_t = 0.5;
          localroute::Point best_proj = pts.front();
          for (std::size_t i = 1; i < pts.size(); ++i) {
            const double len =
                std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
            const localroute::Point pr =
                ProjectPointToSeg(w, QPointF(pts[i - 1].x, pts[i - 1].y),
                                  QPointF(pts[i].x, pts[i].y));
            const double d2 = (w.x() - pr.x) * (w.x() - pr.x) +
                              (w.y() - pr.y) * (w.y() - pr.y);
            if (d2 < best_d2 && len > 1e-6) {
              best_d2 = d2;
              best_proj = pr;
              const double seg_t =
                  std::hypot(pr.x - pts[i - 1].x, pr.y - pts[i - 1].y) / len;
              best_t = total > 1e-6 ? (accum + seg_t * len) / total : 0.5;
            }
            accum += len;
          }
          const double clamped_t = std::clamp(best_t, 0.05, 0.95);
          if (copy) {
            const std::size_t base_count = copy->before.size();
            const std::string lbl = s->name.empty()
                                        ? QString("sig%1").arg(id).toStdString()
                                        : s->name;
            if (s->extra_labels.size() <= base_count) {
              s->extra_labels.emplace_back(lbl, clamped_t);
            } else {
              s->extra_labels.back().second = clamped_t;
            }
          } else {
            s->label_t = clamped_t;
            const double dx_s = (w.x() - best_proj.x) * zoom_;
            const double dy_s = (w.y() - best_proj.y) * zoom_;
            // Snap signal label neatly to one of 4 sides around anchor.
            if (std::abs(dx_s) > std::abs(dy_s)) {
              s->label_dx = dx_s >= 0 ? 10.0 : -46.0;
              s->label_dy = 4.0;
            } else {
              s->label_dx = -16.0;
              s->label_dy = dy_s >= 0 ? 14.0 : -10.0;
            }
            s->label_offset_custom = true;
          }
        }
      }
    } else if (const auto* label =
                   std::get_if<EditPayload::BlockLabelChange>(label_edit)) {
      const auto it = ActiveView().all_blocks().find(label->id);
      if (it != ActiveView().all_blocks().end()) {
        const auto& r = it->second.rect;
        auto* b = canvas_model_.FindBlock(label->id);
        if (!b) return;
        const double cx = (r.l + r.r) * 0.5;
        const double cy = (r.t + r.b) * 0.5;
        const double nx =
            (w.x() - cx) / std::max(1.0, (r.r - r.l) * 0.5);
        const double ny =
            (w.y() - cy) / std::max(1.0, (r.b - r.t) * 0.5);
        if (std::abs(nx) > std::abs(ny)) {
          b->name_placement =
              nx < 0.0 ? NamePlacement::kLeft : NamePlacement::kRight;
        } else {
          b->name_placement =
              ny < 0.0 ? NamePlacement::kAbove : NamePlacement::kBelow;
        }
      }
    }
    update();
    return;
  }

  if (interaction_.pointer.drag_kind == DragKind::kWiring) {
    interaction_.pointer.drag_current_world = ScreenToWorld(pos);
    interaction_.wiring.hover_branch_target = BranchTargetHit{};
    interaction_.wiring.hover_busbar_target = BusbarAttachTarget{};
    interaction_.wiring.dynamic_plus_block_id = 0;

    PinHit target =
        HitTestPin(pos, interaction_config_.port_hit_radius_px, true);
    if (ShouldSkipOppositeBusbarPin(interaction_.wiring.wire_src, target)) {
      target = PinHit{};
    }
    if (target.valid &&
        (target.block_id != interaction_.wiring.wire_src.block_id ||
         target.pin_id != interaction_.wiring.wire_src.pin_id)) {
      interaction_.wiring.hover_pin = target;
      interaction_.pointer.drag_current_world =
          QPointF(target.world_pos.x, target.world_pos.y);
      setCursor(Qt::CrossCursor);
    } else {
      interaction_.wiring.hover_pin = PinHit{};
      interaction_.wiring.hover_busbar_target =
          HitTestBusbarAttachTarget(pos, interaction_.wiring.wire_src);
      if (interaction_.wiring.hover_busbar_target.valid) {
        interaction_.pointer.drag_current_world =
            QPointF(interaction_.wiring.hover_busbar_target.world_pos.x,
                    interaction_.wiring.hover_busbar_target.world_pos.y);
        setCursor(canvas_cursors::ArrowPlusBoxCursor());
        update();
        return;
      }
      // Branch Gesture #3: reverse drag from an input port onto an existing
      // wire shows a solder-joint target preview.
      bool src_is_input = (interaction_.wiring.wire_src.pin_id == 0);
      if (!src_is_input && ActiveView().all_blocks().count(
                               interaction_.wiring.wire_src.block_id)) {
        for (const auto& p :
             ActiveView().block(interaction_.wiring.wire_src.block_id).pins) {
          if (p.id == interaction_.wiring.wire_src.pin_id) {
            src_is_input = IsInputPinSide(ClassifyPinSide(p));
            break;
          }
        }
      }
      if (interaction_.wiring.wire_src.pin_id == 0 && target.valid &&
          target.block_id != interaction_.wiring.wire_src.block_id) {
        // Deferred left-input port accepts compatible output ports.
      }
      if (src_is_input) {
        interaction_.wiring.hover_branch_target = FindBranchWireTarget(pos);
        if (interaction_.wiring.hover_branch_target.valid &&
            IsBusbarBlock(interaction_.wiring.wire_src.block_id) &&
            IsBusbarBlock(interaction_.wiring.hover_branch_target.src_block)) {
          interaction_.wiring.hover_branch_target = BranchTargetHit{};
        }
        if (interaction_.wiring.hover_branch_target.valid) {
          interaction_.pointer.drag_current_world =
              QPointF(interaction_.wiring.hover_branch_target.point.x,
                      interaction_.wiring.hover_branch_target.point.y);
        }
      } else {
        // Multi-input dynamic '+' left edge cursor & highlight.
        localroute::Id dyn_bid = 0;
        if (HitTestMultiInputDynamicEdge(pos, &dyn_bid, true) &&
            dyn_bid != interaction_.wiring.wire_src.block_id) {
          interaction_.wiring.dynamic_plus_block_id = dyn_bid;
          setCursor(canvas_cursors::ArrowPlusBoxCursor());
        } else {
          setCursor(Qt::CrossCursor);
        }
      }
    }
    update();
    return;
  }

  if (interaction_.pointer.drag_kind == DragKind::kRubberBand) {
    interaction_.pointer.drag_current_world = ScreenToWorld(pos);
    UpdateRubberBandLiveSelection();
    update();
    return;
  }
  if (interaction_.pointer.drag_kind == DragKind::kZoomBox ||
      interaction_.pointer.drag_kind == DragKind::kCreateAreaBox) {
    interaction_.pointer.drag_current_world = ScreenToWorld(pos);
    update();
    return;
  }

  if (interaction_.pointer.drag_kind == DragKind::kMoveSegment) {
    UpdateOrthogonalSegmentDrag(pos, event->modifiers());
    return;
  }

  if (interaction_.pointer.drag_kind == DragKind::kMoveBlocks &&
      interaction_.selection.goto_tear_off_active) {
    interaction_.pointer.drag_current_world = ScreenToWorld(pos);
    update();
    return;
  }

  if (interaction_.pointer.drag_kind == DragKind::kMoveBlocks &&
      !interaction_.block_drag.initial_rects.empty()) {
    if ((ScreenToWorld(pos) - interaction_.pointer.drag_start_world)
                .manhattanLength() *
            zoom_ >
        3.0) {
      interaction_.selection.pressed_already_single_selected_block = false;
      interaction_.selection.pressed_single_block_id = 0;
    }
    if (interaction_.block_drag.ctrl_dup_armed) {
      const QPointF delta_px = pos - interaction_.block_drag.ctrl_press_screen;
      const double threshold = QApplication::startDragDistance();
      if (delta_px.x() * delta_px.x() + delta_px.y() * delta_px.y() <
          threshold * threshold) {
        return;
      }
      std::vector<localroute::Id> roots;
      roots.reserve(interaction_.block_drag.initial_rects.size());
      for (const auto& entry : interaction_.block_drag.initial_rects)
        roots.push_back(entry.first);
      BlockCopies copies;
      if (!PrepareBlockCopies(roots, &copies)) {
        CancelActiveDrag();
        return;
      }
      interaction_.block_drag.ctrl_dup_armed = false;
      interaction_.block_drag.dup_prev_selected_blocks =
          interaction_.selection.blocks;
      const auto& view = ActiveView();
      const auto& old_to_new = copies.ids;
      std::unordered_map<localroute::Id, localroute::Rect> new_initial;
      EditPayload dup_cmd;
      dup_cmd.kind = EditPayload::Kind::kAddItems;

      ClearAllSelectionSets();
      localroute::Id first_dup_blk = 0;
      canvas::core::CopyNameBatch names(canvas_model_);
      for (const auto& kv : interaction_.block_drag.initial_rects) {
        if (!view.all_blocks().count(kv.first)) continue;
        localroute::Block copy = view.block(kv.first);
        copy.id = old_to_new.at(kv.first);
        new_initial.emplace(copy.id, copy.rect);
        interaction_.selection.blocks.insert(copy.id);
        if (first_dup_blk == 0) first_dup_blk = copy.id;
        add_drag_copy(kv.first, std::move(copy), dup_cmd, names);
      }
      if (first_dup_blk != 0) SetReferenceBlock(first_dup_blk);
      std::unordered_set<localroute::Id> seen_dup_conns;
      const auto& all_conns = view.all_conns();
      for (const auto& kv : interaction_.block_drag.initial_rects) {
        for (localroute::Id cid : view.adjacent_conns(kv.first)) {
          if (!seen_dup_conns.insert(cid).second) continue;
          const auto cit = all_conns.find(cid);
          if (cit == all_conns.end()) continue;
          const localroute::Conn& c = cit->second;
          const auto sit = old_to_new.find(c.src);
          const auto dit = old_to_new.find(c.dst);
          if (sit != old_to_new.end() && dit != old_to_new.end()) {
            const localroute::Id new_cid = scene_.routing.next_conn_id++;
            const localroute::Conn new_conn{new_cid, sit->second, c.sp,
                                            dit->second, c.dp};
            dup_cmd.conns.push_back(new_conn);
            if (const CanvasSignalState* old_signal =
                    canvas_model_.FindSignal(c.id)) {
              CanvasSignalState copy_signal = *old_signal;
              canvas_model_.EnsureSignal(new_cid) = copy_signal;
              dup_cmd.signal_visuals.emplace_back(new_cid, copy_signal);
            }
          }
        }
      }
      for (const auto& new_conn : dup_cmd.conns) {
        AddConnectorIncremental(new_conn, nullptr, /*sync_nets=*/false);
      }
      if (!dup_cmd.conns.empty()) {
        SyncRouterEquipotentialNets();
      }
      InstallCopiedPages(&copies);
      interaction_.block_drag.initial_rects = std::move(new_initial);
      CaptureInternalDragRoutes();
      interaction_.block_drag.pending_dup_cmd = std::move(dup_cmd);
      interaction_.block_drag.has_pending_dup_cmd = true;
      scene_.routing.current_block_count =
          static_cast<unsigned>(ActiveView().all_blocks().size());
      scene_.routing.current_conn_count =
          static_cast<unsigned>(ActiveView().all_conns().size());
      emit SelectionChanged();
    }

    if (!interaction_.block_drag.ctrl_dup_armed) {
      const QPointF delta_px =
          pos - WorldToScreen(interaction_.pointer.drag_start_world);
      const double threshold = QApplication::startDragDistance();
      if (delta_px.x() * delta_px.x() + delta_px.y() * delta_px.y() <
          threshold * threshold) {
        return;
      }
    }

    if (interaction_.pointer.shift_at_press &&
        !interaction_.block_drag.duplicate &&
        !interaction_.block_drag.shift_disconnect_performed) {
      DisconnectBoundaryWiresForShift();
    }

    const QPointF world_pos = ScreenToWorld(pos);
    double dx = world_pos.x() - interaction_.pointer.drag_start_world.x();
    double dy = world_pos.y() - interaction_.pointer.drag_start_world.y();
    if (!interaction_.pointer.shift_at_press &&
        (event->modifiers() & Qt::ShiftModifier)) {
      if (interaction_.pointer.axis_lock == 0)
        interaction_.pointer.axis_lock = std::abs(dx) >= std::abs(dy) ? 1 : 2;
      if (interaction_.pointer.axis_lock == 1)
        dy = 0.0;
      else dx = 0.0;
    } else {
      interaction_.pointer.axis_lock = 0;
    }

    const bool skip_guides = (event->modifiers() & Qt::AltModifier) != 0;
    ComputeBlockDragSnapping(&dx, &dy, skip_guides);

    if (interaction_.block_drag.initial_rects.size() == 1) {
      const localroute::Rect& r0 =
          interaction_.block_drag.initial_rects.begin()->second;
      UpdateSplitAndPreconnectPreview({r0.l + dx, r0.t + dy, r0.r + dx, r0.b + dy});
    }

    std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
    std::vector<localroute::Id> moved_ids;
    moves.reserve(interaction_.block_drag.initial_rects.size());
    moved_ids.reserve(interaction_.block_drag.initial_rects.size());
    for (const auto& kv : interaction_.block_drag.initial_rects) {
      const auto& r = kv.second;
      moves.push_back({kv.first, {r.l + dx, r.t + dy, r.r + dx, r.b + dy}});
      moved_ids.push_back(kv.first);
    }

    const std::vector<localroute::Id> boundary = BoundaryDragConnectors();
    QElapsedTimer timer;
    timer.start();
    if (mode_ == RouteMode::kSync && sync_router_) {
      sync_router_->MoveBlocksBatch(moves);
      const auto changed = sync_router_->RerouteConnectors(boundary);
      std::vector<localroute::Id> restored;
      RestoreInternalDragRoutes(dx, dy, &restored);
      render_state_.metrics.route_time_ms =
          static_cast<double>(timer.nsecsElapsed()) / 1e6;
      std::vector<localroute::Id> changed_ids = changed;
      changed_ids.insert(changed_ids.end(), restored.begin(), restored.end());
      UpdateRouteCacheForIds(changed_ids);
    } else if (mode_ == RouteMode::kAsync && async_router_) {
      async_router_->Move(moves, boundary);
      std::vector<localroute::Id> updated;
      RestoreInternalDragRoutes(dx, dy, &updated);
      const bool poll_ok = SafePollAsync(128, &updated);
      render_state_.metrics.route_time_ms =
          static_cast<double>(timer.nsecsElapsed()) / 1e6;
      for (localroute::Id id : moved_ids) UpdateRouteBoundsFromBlock(id);
      if (!updated.empty()) UpdateRouteCacheForIds(updated);
      if (poll_ok && !async_timer_.isActive()) async_timer_.start();
    }
    SyncAttachedDanglingSignals();
    if (!interaction_.block_drag.initial_annotations.empty()) {
      for (CanvasAnnotation& a : canvas_model_.annotations()) {
        for (const auto& init : interaction_.block_drag.initial_annotations) {
          if (a.id == init.first) {
            a.rect = {init.second.l + dx, init.second.t + dy,
                      init.second.r + dx, init.second.b + dy};
            break;
          }
        }
      }
    }
    RecordRouteSample(render_state_.metrics.route_time_ms);
    InvalidateMinimapCache(true);
    SyncActionBarOverlay();
    update();
    emit StatusChanged();
    return;
  }

  // Idle hover detection (HUD short-circuit, Minimap short-circuit, then block, pin, Area edge, cursor).
  if (interaction_.pointer.drag_kind == DragKind::kNone) {
    const localroute::Id prev_handle_block = ActiveResizeHandleBlock();
    interaction_.pointer.last_mouse_pos = pos;
    if (scene_.visual.hud_visible) {
      const QRectF hud_rect = HudRect();
      if (hud_rect.contains(pos)) {
        const bool close_hov = HudCloseRect(hud_rect).contains(pos);
        bool need_update = (scene_.visual.hud_close_hovered != close_hov);
        scene_.visual.hud_close_hovered = close_hov;
        if (interaction_.selection.hover_block_id != 0 ||
            interaction_.selection.hover_name_revealed_block_id != 0) {
          interaction_.selection.hover_block_id = 0;
          interaction_.selection.hover_name_revealed_block_id = 0;
          hover_name_timer_.stop();
          need_update = true;
        }
        if (interaction_.wiring.dynamic_plus_block_id != 0) {
          interaction_.wiring.dynamic_plus_block_id = 0;
          need_update = true;
        }
        if (interaction_.selection.hover_area_id != 0 ||
            interaction_.selection.hover_area_edge != -1) {
          interaction_.selection.hover_area_id = 0;
          interaction_.selection.hover_area_edge = -1;
          need_update = true;
        }
        if (interaction_.wiring.hover_pin.valid) {
          interaction_.wiring.hover_pin = PinHit{};
          need_update = true;
        }
        if (need_update) {
          update();
        }
        setCursor(close_hov
                      ? Qt::PointingHandCursor
                      : (HudHeaderRect(hud_rect).contains(pos)
                             ? Qt::OpenHandCursor
                             : Qt::ArrowCursor));
        return;
      }
    }
    if (scene_.visual.hud_close_hovered) {
      scene_.visual.hud_close_hovered = false;
      update();
    }
    if (ShouldShowMinimap()) {
      const QRectF map_rect = MinimapRect();
      if (map_rect.contains(pos)) {
        const bool close_hov = MinimapCloseRect(map_rect).contains(pos);
        bool need_update =
            (interaction_.pointer.minimap_close_hovered != close_hov);
        interaction_.pointer.minimap_close_hovered = close_hov;
        if (interaction_.selection.hover_block_id != 0 ||
            interaction_.selection.hover_name_revealed_block_id != 0) {
          interaction_.selection.hover_block_id = 0;
          interaction_.selection.hover_name_revealed_block_id = 0;
          hover_name_timer_.stop();
          need_update = true;
        }
        if (interaction_.wiring.dynamic_plus_block_id != 0) {
          interaction_.wiring.dynamic_plus_block_id = 0;
          need_update = true;
        }
        if (interaction_.selection.hover_area_id != 0 ||
            interaction_.selection.hover_area_edge != -1) {
          interaction_.selection.hover_area_id = 0;
          interaction_.selection.hover_area_edge = -1;
          need_update = true;
        }
        if (interaction_.wiring.hover_pin.valid) {
          interaction_.wiring.hover_pin = PinHit{};
          need_update = true;
        }
        if (need_update) {
          update();
        }
        setCursor(close_hov ? Qt::PointingHandCursor : Qt::ArrowCursor);
        return;
      }
    }
    if (interaction_.pointer.minimap_close_hovered) {
      interaction_.pointer.minimap_close_hovered = false;
      update();
    }
    const localroute::Id hover_block = HitTestBlock(ScreenToWorld(pos));
    localroute::Id clean_hover =
        hover_block == std::numeric_limits<localroute::Id>::max() ? 0
                                                                  : hover_block;
    if (clean_hover == 0 && interaction_.selection.hover_block_id != 0) {
      localroute::Id rh_bid = 0;
      int rh_corner = 0;
      if (HitTestResizeHandle(pos, &rh_bid, &rh_corner) &&
          rh_bid == interaction_.selection.hover_block_id) {
        clean_hover = interaction_.selection.hover_block_id;
      }
    }
    if (interaction_.selection.hover_block_id != clean_hover) {
      interaction_.selection.hover_block_id = clean_hover;
      if (clean_hover == 0) {
        hover_name_timer_.stop();
        interaction_.selection.hover_name_revealed_block_id = 0;
      } else if (interaction_config_.block_name_hover_delay_ms <= 0) {
        hover_name_timer_.stop();
        interaction_.selection.hover_name_revealed_block_id = clean_hover;
      } else {
        interaction_.selection.hover_name_revealed_block_id = 0;
        hover_name_timer_.start(interaction_config_.block_name_hover_delay_ms);
      }
      if (interaction_.pointer.selection_mode && clean_hover != 0)
        interaction_.pointer.focused_block_id = clean_hover;
      update();
    } else if (ActiveResizeHandleBlock() != prev_handle_block) {
      update();
    }
    localroute::Id dyn_plus = 0;
    const PinHit p = HitTestPin(pos, interaction_config_.port_hit_radius_px,
                                interaction_.wiring.click_connect_active);
    if (!p.valid) {
      (void)HitTestMultiInputDynamicEdge(pos, &dyn_plus);
    }
    if (interaction_.wiring.dynamic_plus_block_id != dyn_plus) {
      interaction_.wiring.dynamic_plus_block_id = dyn_plus;
      update();
    }
    int edge = -1;
    const localroute::Id area_hover = HitTestAreaGrip(pos, &edge);
    if (interaction_.selection.hover_area_id != area_hover ||
        interaction_.selection.hover_area_edge != edge) {
      interaction_.selection.hover_area_id = area_hover;
      interaction_.selection.hover_area_edge = edge;
      update();
    }
    const bool changed =
        (p.valid != interaction_.wiring.hover_pin.valid) ||
        (p.valid && (p.block_id != interaction_.wiring.hover_pin.block_id ||
                     p.pin_id != interaction_.wiring.hover_pin.pin_id));
    if (changed) {
      interaction_.wiring.hover_pin = p;
      update();
    }
    UpdateIdleCursor(pos, event->modifiers(), /*has_precomputed_hover=*/true,
                     clean_hover, &interaction_.wiring.hover_pin, area_hover,
                     dyn_plus);
  }
}

// 仅对会修改视口内选区或落点的交互拖拽开启边缘自动滚屏定时器。
void CanvasWidget::UpdateEdgeScrollTimer(const QPointF& screen_pos,
                                         Qt::KeyboardModifiers modifiers,
                                         Qt::MouseButtons buttons) {
  interaction_.pointer.edge_scroll_pointer_pos = screen_pos;
  interaction_.pointer.edge_scroll_modifiers = modifiers;
  interaction_.pointer.edge_scroll_buttons = buttons;
  const bool drag_can_scroll =
      interaction_.pointer.drag_kind == DragKind::kMoveBlocks ||
      interaction_.pointer.drag_kind == DragKind::kRubberBand ||
      interaction_.pointer.drag_kind == DragKind::kWiring ||
      interaction_.pointer.drag_kind == DragKind::kMoveSegment ||
      interaction_.pointer.drag_kind == DragKind::kReattachEndpoint ||
      interaction_.pointer.drag_kind == DragKind::kDragDanglingEndpoint ||
      interaction_.pointer.drag_kind == DragKind::kResizeBlock ||
      interaction_.pointer.drag_kind == DragKind::kMoveArea ||
      interaction_.pointer.drag_kind == DragKind::kMoveAnnotation ||
      interaction_.pointer.drag_kind == DragKind::kLinkAnnotation ||
      interaction_.pointer.drag_kind == DragKind::kMoveVertex ||
      interaction_.pointer.drag_kind == DragKind::kMoveSubsystemPort ||
      interaction_.pointer.drag_kind == DragKind::kCreateAreaBox ||
      interaction_.pointer.drag_kind == DragKind::kZoomBox;
  const double band = interaction_config_.edge_scroll_band_px;
  const bool near_edge =
      screen_pos.x() < band || screen_pos.x() > width() - band ||
      screen_pos.y() < band || screen_pos.y() > height() - band;
  if (drag_can_scroll && near_edge) {
    if (!edge_scroll_timer_.isActive()) edge_scroll_timer_.start();
  } else {
    edge_scroll_timer_.stop();
  }
}

void CanvasWidget::OnEdgeScrollTick() {
  const bool drag_can_scroll =
      interaction_.pointer.drag_kind == DragKind::kMoveBlocks ||
      interaction_.pointer.drag_kind == DragKind::kRubberBand ||
      interaction_.pointer.drag_kind == DragKind::kWiring ||
      interaction_.pointer.drag_kind == DragKind::kMoveSegment ||
      interaction_.pointer.drag_kind == DragKind::kReattachEndpoint ||
      interaction_.pointer.drag_kind == DragKind::kDragDanglingEndpoint ||
      interaction_.pointer.drag_kind == DragKind::kResizeBlock ||
      interaction_.pointer.drag_kind == DragKind::kMoveArea ||
      interaction_.pointer.drag_kind == DragKind::kMoveAnnotation ||
      interaction_.pointer.drag_kind == DragKind::kLinkAnnotation ||
      interaction_.pointer.drag_kind == DragKind::kMoveVertex ||
      interaction_.pointer.drag_kind == DragKind::kMoveSubsystemPort ||
      interaction_.pointer.drag_kind == DragKind::kCreateAreaBox ||
      interaction_.pointer.drag_kind == DragKind::kZoomBox;
  if (!drag_can_scroll) {
    edge_scroll_timer_.stop();
    return;
  }
  const double band = interaction_config_.edge_scroll_band_px;
  const auto speed_for_distance = [this, band](double distance) {
    const double t = std::clamp((band - distance) / band, 0.0, 1.0);
    return interaction_config_.edge_scroll_min_px_per_frame +
           (interaction_config_.edge_scroll_max_px_per_frame -
            interaction_config_.edge_scroll_min_px_per_frame) *
               (t * t);
  };
  QPointF scroll_delta;
  const QPointF pos = interaction_.pointer.edge_scroll_pointer_pos;
  if (pos.x() < band) scroll_delta.rx() = speed_for_distance(pos.x());
  else if (pos.x() > width() - band)
    scroll_delta.rx() = -speed_for_distance(width() - pos.x());
  if (pos.y() < band) scroll_delta.ry() = speed_for_distance(pos.y());
  else if (pos.y() > height() - band)
    scroll_delta.ry() = -speed_for_distance(height() - pos.y());
  if (scroll_delta.isNull()) {
    edge_scroll_timer_.stop();
    return;
  }
  pan_offset_ += scroll_delta;
  UpdateViewportPriority();
  QMouseEvent drag_update(
      QEvent::MouseMove, interaction_.pointer.edge_scroll_pointer_pos,
      Qt::NoButton, interaction_.pointer.edge_scroll_buttons,
      interaction_.pointer.edge_scroll_modifiers);
  mouseMoveEvent(&drag_update);
  update();
}

