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

using namespace canvas_geometry;

void CanvasWidget::mouseMoveEvent(QMouseEvent* event) {
  const QPointF pos = event->pos();
  pointer_in_canvas_ = true;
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

  if (drag_kind_ == DragKind::kPan) {
    const QPointF delta = pos - last_mouse_pos_;
    last_mouse_pos_ = pos;
    pan_offset_ += delta;
    UpdateViewportPriority();
    update();
    return;
  }
  if (drag_kind_ == DragKind::kMinimapPan) {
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
    if (minimap_pan_has_offset_) {
      target_center += minimap_pan_grab_offset_world_;
    }
    PanViewportCenterTo(target_center);
    last_mouse_pos_ = pos;
    return;
  }
  if (drag_kind_ == DragKind::kHudDrag) {
    if (!hud_visible_) {
      CancelActiveDrag();
      return;
    }
    const QRectF cur = HudRect();
    const double max_x = std::max(12.0, width() - cur.width() - 12.0);
    const double max_y = std::max(12.0, height() - cur.height() - 12.0);
    const QPointF raw = pos - hud_drag_grab_offset_;
    hud_pos_ = QPointF(std::clamp(raw.x(), 12.0, max_x),
                       std::clamp(raw.y(), 12.0, max_y));
    hud_has_custom_pos_ = true;
    last_mouse_pos_ = pos;
    update();
    return;
  }
  if (drag_kind_ == DragKind::kRightPress) {
    if (is_canvas_locked()) return;
    const QPointF delta = pos - right_press_screen_;
    const double threshold = QApplication::startDragDistance();
    if (delta.x() * delta.x() + delta.y() * delta.y() < threshold * threshold) {
      return;
    }
    right_drag_exceeded_ = true;
    if (right_target_block_id_ != std::numeric_limits<localroute::Id>::max()) {
      const auto& view = ActiveView();
      ctrl_dup_armed_ = true;
      drag_duplicate_ = true;
      ctrl_click_block_ = right_target_block_id_;
      ctrl_press_screen_ = right_press_screen_;
      ctrl_click_was_selected_ =
          selected_blocks_.count(right_target_block_id_) != 0;
      has_pending_dup_cmd_ = false;
      drag_initial_rects_.clear();
      if (ctrl_click_was_selected_) {
        for (localroute::Id id : selected_blocks_) {
          if (view.all_blocks().count(id)) {
            drag_initial_rects_.emplace(id, view.block(id).rect);
          }
        }
      } else if (view.all_blocks().count(right_target_block_id_)) {
        drag_initial_rects_.emplace(right_target_block_id_,
                                    view.block(right_target_block_id_).rect);
      }
      drag_start_world_ = right_press_world_;
      drag_kind_ = DragKind::kMoveBlocks;
      mouseMoveEvent(event);
      return;
    }
    if (right_target_conn_id_ != 0) {
      const auto& view = ActiveView();
      const auto conn = view.all_conns().find(right_target_conn_id_);
      const auto route = view.all_routes().find(right_target_conn_id_);
      if (conn != view.all_conns().end() && route != view.all_routes().end() &&
          route->second.points.size() >= 2) {
        const auto& pts = route->second.points;
        const QPointF world = ScreenToWorld(pos);
        localroute::Point branch = pts.front();
        double best_d2 = std::numeric_limits<double>::max();
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
          const localroute::Point pr = ProjectPointToSeg(
              right_press_world_, QPointF(pts[i].x, pts[i].y),
              QPointF(pts[i + 1].x, pts[i + 1].y));
          const double d2 = (right_press_world_.x() - pr.x) *
                                (right_press_world_.x() - pr.x) +
                            (right_press_world_.y() - pr.y) *
                                (right_press_world_.y() - pr.y);
          if (d2 < best_d2) {
            best_d2 = d2;
            branch = pr;
          }
        }
        wire_src_ = {true, conn->second.src, conn->second.sp, branch};
        drag_start_world_ = QPointF(branch.x, branch.y);
        drag_current_world_ = world;
        hover_pin_ = HitTestPin(pos, interaction_config_.port_hit_radius_px, true);
        drag_kind_ = DragKind::kWiring;
        setCursor(Qt::CrossCursor);
        update();
        return;
      }
    }
    drag_kind_ = DragKind::kNone;
    return;
  }
  last_mouse_pos_ = pos;

  if (drag_kind_ == DragKind::kResizeBlock) {
    UpdateBlockResize(pos, event->modifiers());
    return;
  }
  if (drag_kind_ == DragKind::kMoveSubsystemPort) {
    UpdateSubsystemPortMove(pos);
    return;
  }
  if (drag_kind_ == DragKind::kReattachEndpoint) {
    UpdateReattachEndpointDrag(pos);
    return;
  }
  if (drag_kind_ == DragKind::kDragDanglingEndpoint) {
    UpdateDragDanglingEndpoint(pos);
    return;
  }
  if (drag_kind_ == DragKind::kMoveVertex) {
    UpdateVertexDiagonalDrag(pos, event->modifiers());
    return;
  }
  if (drag_kind_ == DragKind::kMoveAnnotation) {
    const QPointF w = ScreenToWorld(pos);
    const double dx = w.x() - drag_start_world_.x();
    const double dy = w.y() - drag_start_world_.y();
    if (!drag_initial_annotations_.empty()) {
      for (CanvasAnnotation& a : canvas_model_.annotations()) {
        for (const auto& init : drag_initial_annotations_) {
          if (a.id == init.first) {
            a.rect = {init.second.l + dx, init.second.t + dy,
                      init.second.r + dx, init.second.b + dy};
            break;
          }
        }
      }
    } else {
      for (CanvasAnnotation& a : canvas_model_.annotations()) {
        if (a.id == active_annotation_id_) {
          a.rect = {annotation_drag_initial_rect_.l + dx,
                    annotation_drag_initial_rect_.t + dy,
                    annotation_drag_initial_rect_.r + dx,
                    annotation_drag_initial_rect_.b + dy};
          break;
        }
      }
    }
    update();
    return;
  }
  if (drag_kind_ == DragKind::kMoveArea) {
    const QPointF w = ScreenToWorld(pos);
    const double dx = w.x() - drag_start_world_.x();
    const double dy = w.y() - drag_start_world_.y();
    if (area_drag_duplicate_ && !area_dup_spawned_) {
      const QPointF delta_px = pos - WorldToScreen(drag_start_world_);
      const double threshold = QApplication::startDragDistance();
      if (delta_px.x() * delta_px.x() + delta_px.y() * delta_px.y() <
          threshold * threshold) {
        return;
      }
      BlockCopies copies;
      if (!PrepareBlockCopies(area_drag_block_ids_, &copies)) {
        CancelActiveDrag();
        return;
      }
      area_dup_spawned_ = true;
      pending_dup_cmd_ = EditPayload{};
      pending_dup_cmd_.kind = EditPayload::Kind::kAddItems;
      pending_dup_cmd_.before_annotations = canvas_model_.annotations();

      CanvasAnnotation new_area;
      for (const CanvasAnnotation& a : canvas_model_.annotations()) {
        if (a.id == active_annotation_id_) {
          new_area = a;
          break;
        }
      }
      new_area.id = next_annotation_id_++;
      for (auto& ac : new_area.connectors) ac.id = next_annotation_id_++;
      new_area.z_order = canvas_model_.NextZOrder();
      annotation_drag_initial_rect_ = new_area.rect;
      active_annotation_id_ = new_area.id;
      selected_area_id_ = new_area.id;
      canvas_model_.annotations().push_back(new_area);

      std::vector<std::pair<localroute::Id, localroute::Rect>> new_child_anns;
      for (const auto& ca : area_drag_ann_initial_) {
        for (const CanvasAnnotation& orig_a : pending_dup_cmd_.before_annotations) {
          if (orig_a.id == ca.first) {
            CanvasAnnotation copy_a = orig_a;
            copy_a.id = next_annotation_id_++;
            for (auto& ac : copy_a.connectors) ac.id = next_annotation_id_++;
            copy_a.z_order = canvas_model_.NextZOrder();
            new_child_anns.emplace_back(copy_a.id, copy_a.rect);
            canvas_model_.annotations().push_back(std::move(copy_a));
            break;
          }
        }
      }
      area_drag_ann_initial_ = std::move(new_child_anns);

      const auto& view = ActiveView();
      const auto& old_to_new = copies.ids;
      std::unordered_map<localroute::Id, localroute::Rect> new_blk_init;
      std::vector<localroute::Id> new_blk_ids;
      canvas::core::CopyNameBatch names(canvas_model_);
      for (localroute::Id old_bid : area_drag_block_ids_) {
        const auto bit = view.all_blocks().find(old_bid);
        if (bit == view.all_blocks().end()) continue;
        localroute::Block copy = bit->second;
        copy.id = old_to_new.at(old_bid);
        new_blk_init.emplace(copy.id, copy.rect);
        new_blk_ids.push_back(copy.id);
        add_drag_copy(old_bid, std::move(copy), pending_dup_cmd_, names);
      }
      std::unordered_set<localroute::Id> seen_conns;
      for (localroute::Id old_bid : area_drag_block_ids_) {
        for (localroute::Id cid : view.adjacent_conns(old_bid)) {
          if (!seen_conns.insert(cid).second) continue;
          const auto cit = view.all_conns().find(cid);
          if (cit == view.all_conns().end()) continue;
          const auto sit = old_to_new.find(cit->second.src);
          const auto dit = old_to_new.find(cit->second.dst);
          if (sit != old_to_new.end() && dit != old_to_new.end()) {
            const localroute::Conn nc{next_conn_id_++, sit->second,
                                      cit->second.sp, dit->second,
                                      cit->second.dp};
            pending_dup_cmd_.conns.push_back(nc);
            if (const CanvasSignalState* ov = canvas_model_.FindSignal(cid)) {
              CanvasSignalState cv = *ov;
              canvas_model_.EnsureSignal(nc.id) = cv;
              pending_dup_cmd_.signal_visuals.emplace_back(nc.id, cv);
            }
          }
        }
      }
      for (const localroute::Conn& nc : pending_dup_cmd_.conns) {
        AddConnectorIncremental(nc);
      }
      InstallCopiedPages(&copies);
      area_drag_block_ids_ = std::move(new_blk_ids);
      area_drag_block_initial_ = std::move(new_blk_init);
      area_drag_before_routes_.clear();
      pending_dup_cmd_.after_annotations = canvas_model_.annotations();
      has_pending_dup_cmd_ = true;
    }

    for (CanvasAnnotation& a : canvas_model_.annotations()) {
      if (a.id == active_annotation_id_) {
        a.rect = {annotation_drag_initial_rect_.l + dx,
                  annotation_drag_initial_rect_.t + dy,
                  annotation_drag_initial_rect_.r + dx,
                  annotation_drag_initial_rect_.b + dy};
        continue;
      }
      for (const auto& child : area_drag_ann_initial_) {
        if (a.id == child.first) {
          a.rect = {child.second.l + dx, child.second.t + dy,
                    child.second.r + dx, child.second.b + dy};
          break;
        }
      }
    }
    if ((area_drag_move_contents_ || area_dup_spawned_) &&
        !area_drag_block_initial_.empty()) {
      std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
      moves.reserve(area_drag_block_initial_.size());
      for (const auto& kv : area_drag_block_initial_) {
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
  if (drag_kind_ == DragKind::kMoveLabel) {
    const QPointF w = ScreenToWorld(pos);
    if (drag_seg_conn_id_ != 0) {
      if (CanvasSignalState* s = canvas_model_.FindSignal(drag_seg_conn_id_)) {
        const auto rit = ActiveView().all_routes().find(drag_seg_conn_id_);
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
          if (drag_duplicate_) {
            const std::size_t base_count =
                pending_dup_cmd_.signal_visuals.empty()
                    ? 0
                    : pending_dup_cmd_.signal_visuals.front()
                          .second.extra_labels.size();
            const std::string lbl =
                s->name.empty()
                    ? QString("sig%1").arg(drag_seg_conn_id_).toStdString()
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
    } else if (move_label_block_id_ != 0 &&
               ActiveView().all_blocks().count(move_label_block_id_)) {
      const localroute::Rect& r = ActiveView().block(move_label_block_id_).rect;
      if (CanvasBlockState* b = canvas_model_.FindBlock(move_label_block_id_)) {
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

  if (drag_kind_ == DragKind::kWiring) {
    drag_current_world_ = ScreenToWorld(pos);
    hover_branch_target_ = BranchTargetHit{};
    hover_busbar_target_ = BusbarAttachTarget{};
    dynamic_plus_block_id_ = 0;

    PinHit target =
        HitTestPin(pos, interaction_config_.port_hit_radius_px, true);
    if (ShouldSkipOppositeBusbarPin(wire_src_, target)) {
      target = PinHit{};
    }
    if (target.valid && (target.block_id != wire_src_.block_id ||
                         target.pin_id != wire_src_.pin_id)) {
      hover_pin_ = target;
      drag_current_world_ = QPointF(target.world_pos.x, target.world_pos.y);
      setCursor(Qt::CrossCursor);
    } else {
      hover_pin_ = PinHit{};
      hover_busbar_target_ = HitTestBusbarAttachTarget(pos, wire_src_);
      if (hover_busbar_target_.valid) {
        drag_current_world_ = QPointF(hover_busbar_target_.world_pos.x,
                                      hover_busbar_target_.world_pos.y);
        setCursor(canvas_cursors::ArrowPlusBoxCursor());
        update();
        return;
      }
      // Branch Gesture #3: reverse drag from an input port onto an existing
      // wire shows a solder-joint target preview.
      bool src_is_input = (wire_src_.pin_id == 0);
      if (!src_is_input && ActiveView().all_blocks().count(wire_src_.block_id)) {
        for (const auto& p : ActiveView().block(wire_src_.block_id).pins) {
          if (p.id == wire_src_.pin_id) {
            src_is_input = IsInputPinSide(ClassifyPinSide(p));
            break;
          }
        }
      }
      if (wire_src_.pin_id == 0 && target.valid &&
          target.block_id != wire_src_.block_id) {
        // Deferred left-input port accepts compatible output ports.
      }
      if (src_is_input) {
        hover_branch_target_ = FindBranchWireTarget(pos);
        if (hover_branch_target_.valid && IsBusbarBlock(wire_src_.block_id) &&
            IsBusbarBlock(hover_branch_target_.src_block)) {
          hover_branch_target_ = BranchTargetHit{};
        }
        if (hover_branch_target_.valid) {
          drag_current_world_ = QPointF(hover_branch_target_.point.x,
                                        hover_branch_target_.point.y);
        }
      } else {
        // Multi-input dynamic '+' left edge cursor & highlight.
        localroute::Id dyn_bid = 0;
        if (HitTestMultiInputDynamicEdge(pos, &dyn_bid, true) &&
            dyn_bid != wire_src_.block_id) {
          dynamic_plus_block_id_ = dyn_bid;
          setCursor(canvas_cursors::ArrowPlusBoxCursor());
        } else {
          setCursor(Qt::CrossCursor);
        }
      }
    }
    update();
    return;
  }

  if (drag_kind_ == DragKind::kRubberBand) {
    drag_current_world_ = ScreenToWorld(pos);
    UpdateRubberBandLiveSelection();
    update();
    return;
  }
  if (drag_kind_ == DragKind::kZoomBox ||
      drag_kind_ == DragKind::kCreateAreaBox) {
    drag_current_world_ = ScreenToWorld(pos);
    update();
    return;
  }

  if (drag_kind_ == DragKind::kMoveSegment) {
    UpdateOrthogonalSegmentDrag(pos, event->modifiers());
    return;
  }

  if (drag_kind_ == DragKind::kMoveBlocks && goto_tear_off_active_) {
    drag_current_world_ = ScreenToWorld(pos);
    update();
    return;
  }

  if (drag_kind_ == DragKind::kMoveBlocks && !drag_initial_rects_.empty()) {
    if ((ScreenToWorld(pos) - drag_start_world_).manhattanLength() * zoom_ > 3.0) {
      pressed_already_single_selected_block_ = false;
      pressed_single_block_id_ = 0;
    }
    if (ctrl_dup_armed_) {
      const QPointF delta_px = pos - ctrl_press_screen_;
      const double threshold = QApplication::startDragDistance();
      if (delta_px.x() * delta_px.x() + delta_px.y() * delta_px.y() <
          threshold * threshold) {
        return;
      }
      std::vector<localroute::Id> roots;
      roots.reserve(drag_initial_rects_.size());
      for (const auto& entry : drag_initial_rects_)
        roots.push_back(entry.first);
      BlockCopies copies;
      if (!PrepareBlockCopies(roots, &copies)) {
        CancelActiveDrag();
        return;
      }
      ctrl_dup_armed_ = false;
      dup_prev_selected_blocks_ = selected_blocks_;
      const auto& view = ActiveView();
      const auto& old_to_new = copies.ids;
      std::unordered_map<localroute::Id, localroute::Rect> new_initial;
      EditPayload dup_cmd;
      dup_cmd.kind = EditPayload::Kind::kAddItems;

      ClearAllSelectionSets();
      localroute::Id first_dup_blk = 0;
      canvas::core::CopyNameBatch names(canvas_model_);
      for (const auto& kv : drag_initial_rects_) {
        if (!view.all_blocks().count(kv.first)) continue;
        localroute::Block copy = view.block(kv.first);
        copy.id = old_to_new.at(kv.first);
        new_initial.emplace(copy.id, copy.rect);
        selected_blocks_.insert(copy.id);
        if (first_dup_blk == 0) first_dup_blk = copy.id;
        add_drag_copy(kv.first, std::move(copy), dup_cmd, names);
      }
      if (first_dup_blk != 0) SetReferenceBlock(first_dup_blk);
      std::unordered_set<localroute::Id> seen_dup_conns;
      const auto& all_conns = view.all_conns();
      for (const auto& kv : drag_initial_rects_) {
        for (localroute::Id cid : view.adjacent_conns(kv.first)) {
          if (!seen_dup_conns.insert(cid).second) continue;
          const auto cit = all_conns.find(cid);
          if (cit == all_conns.end()) continue;
          const localroute::Conn& c = cit->second;
          const auto sit = old_to_new.find(c.src);
          const auto dit = old_to_new.find(c.dst);
          if (sit != old_to_new.end() && dit != old_to_new.end()) {
            const localroute::Id new_cid = next_conn_id_++;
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
        AddConnectorIncremental(new_conn);
      }
      InstallCopiedPages(&copies);
      drag_initial_rects_ = std::move(new_initial);
      CaptureInternalDragRoutes();
      pending_dup_cmd_ = std::move(dup_cmd);
      has_pending_dup_cmd_ = true;
      current_block_count_ =
          static_cast<unsigned>(ActiveView().all_blocks().size());
      current_conn_count_ =
          static_cast<unsigned>(ActiveView().all_conns().size());
      emit SelectionChanged();
    }

    if (!ctrl_dup_armed_) {
      const QPointF delta_px = pos - WorldToScreen(drag_start_world_);
      const double threshold = QApplication::startDragDistance();
      if (delta_px.x() * delta_px.x() + delta_px.y() * delta_px.y() <
          threshold * threshold) {
        return;
      }
    }

    if (shift_at_press_ && !drag_duplicate_ && !shift_disconnect_performed_) {
      DisconnectBoundaryWiresForShift();
    }

    const QPointF world_pos = ScreenToWorld(pos);
    double dx = world_pos.x() - drag_start_world_.x();
    double dy = world_pos.y() - drag_start_world_.y();
    if (!shift_at_press_ && (event->modifiers() & Qt::ShiftModifier)) {
      if (axis_lock_ == 0) axis_lock_ = std::abs(dx) >= std::abs(dy) ? 1 : 2;
      if (axis_lock_ == 1) dy = 0.0;
      else dx = 0.0;
    } else {
      axis_lock_ = 0;
    }

    const bool skip_guides = (event->modifiers() & Qt::AltModifier) != 0;
    ComputeBlockDragSnapping(&dx, &dy, skip_guides);

    if (drag_initial_rects_.size() == 1) {
      const localroute::Rect& r0 = drag_initial_rects_.begin()->second;
      UpdateSplitAndPreconnectPreview({r0.l + dx, r0.t + dy, r0.r + dx, r0.b + dy});
    }

    std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
    std::vector<localroute::Id> moved_ids;
    moves.reserve(drag_initial_rects_.size());
    moved_ids.reserve(drag_initial_rects_.size());
    for (const auto& kv : drag_initial_rects_) {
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
      route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
      std::vector<localroute::Id> changed_ids = changed;
      changed_ids.insert(changed_ids.end(), restored.begin(), restored.end());
      UpdateRouteCacheForIds(changed_ids);
    } else if (mode_ == RouteMode::kAsync && async_router_) {
      async_router_->Move(moves, boundary);
      std::vector<localroute::Id> updated;
      RestoreInternalDragRoutes(dx, dy, &updated);
      const bool poll_ok = SafePollAsync(128, &updated);
      route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
      for (localroute::Id id : moved_ids) UpdateRouteBoundsFromBlock(id);
      if (!updated.empty()) UpdateRouteCacheForIds(updated);
      if (poll_ok && !async_timer_.isActive()) async_timer_.start();
    }
    SyncAttachedDanglingSignals();
    if (!drag_initial_annotations_.empty()) {
      for (CanvasAnnotation& a : canvas_model_.annotations()) {
        for (const auto& init : drag_initial_annotations_) {
          if (a.id == init.first) {
            a.rect = {init.second.l + dx, init.second.t + dy,
                      init.second.r + dx, init.second.b + dy};
            break;
          }
        }
      }
    }
    RecordRouteSample(route_time_ms_);
    InvalidateMinimapCache(true);
    SyncActionBarOverlay();
    update();
    emit StatusChanged();
    return;
  }

  // Idle hover detection (HUD short-circuit, Minimap short-circuit, then block, pin, Area edge, cursor).
  if (drag_kind_ == DragKind::kNone) {
    const localroute::Id prev_handle_block = ActiveResizeHandleBlock();
    last_mouse_pos_ = pos;
    if (hud_visible_) {
      const QRectF hud_rect = HudRect();
      if (hud_rect.contains(pos)) {
        const bool close_hov = HudCloseRect(hud_rect).contains(pos);
        bool need_update = (hud_close_hovered_ != close_hov);
        hud_close_hovered_ = close_hov;
        if (hover_block_id_ != 0 || hover_name_revealed_block_id_ != 0) {
          hover_block_id_ = 0;
          hover_name_revealed_block_id_ = 0;
          hover_name_timer_.stop();
          need_update = true;
        }
        if (dynamic_plus_block_id_ != 0) {
          dynamic_plus_block_id_ = 0;
          need_update = true;
        }
        if (hover_area_id_ != 0 || hover_area_edge_ != -1) {
          hover_area_id_ = 0;
          hover_area_edge_ = -1;
          need_update = true;
        }
        if (hover_pin_.valid) {
          hover_pin_ = PinHit{};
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
    if (hud_close_hovered_) {
      hud_close_hovered_ = false;
      update();
    }
    if (ShouldShowMinimap()) {
      const QRectF map_rect = MinimapRect();
      if (map_rect.contains(pos)) {
        const bool close_hov = MinimapCloseRect(map_rect).contains(pos);
        bool need_update = (minimap_close_hovered_ != close_hov);
        minimap_close_hovered_ = close_hov;
        if (hover_block_id_ != 0 || hover_name_revealed_block_id_ != 0) {
          hover_block_id_ = 0;
          hover_name_revealed_block_id_ = 0;
          hover_name_timer_.stop();
          need_update = true;
        }
        if (dynamic_plus_block_id_ != 0) {
          dynamic_plus_block_id_ = 0;
          need_update = true;
        }
        if (hover_area_id_ != 0 || hover_area_edge_ != -1) {
          hover_area_id_ = 0;
          hover_area_edge_ = -1;
          need_update = true;
        }
        if (hover_pin_.valid) {
          hover_pin_ = PinHit{};
          need_update = true;
        }
        if (need_update) {
          update();
        }
        setCursor(close_hov ? Qt::PointingHandCursor : Qt::ArrowCursor);
        return;
      }
    }
    if (minimap_close_hovered_) {
      minimap_close_hovered_ = false;
      update();
    }
    const localroute::Id hover_block = HitTestBlock(ScreenToWorld(pos));
    localroute::Id clean_hover =
        hover_block == std::numeric_limits<localroute::Id>::max() ? 0
                                                                  : hover_block;
    if (clean_hover == 0 && hover_block_id_ != 0) {
      localroute::Id rh_bid = 0;
      int rh_corner = 0;
      if (HitTestResizeHandle(pos, &rh_bid, &rh_corner) &&
          rh_bid == hover_block_id_) {
        clean_hover = hover_block_id_;
      }
    }
    if (hover_block_id_ != clean_hover) {
      hover_block_id_ = clean_hover;
      if (clean_hover == 0) {
        hover_name_timer_.stop();
        hover_name_revealed_block_id_ = 0;
      } else if (interaction_config_.block_name_hover_delay_ms <= 0) {
        hover_name_timer_.stop();
        hover_name_revealed_block_id_ = clean_hover;
      } else {
        hover_name_revealed_block_id_ = 0;
        hover_name_timer_.start(interaction_config_.block_name_hover_delay_ms);
      }
      if (selection_mode_ && clean_hover != 0) focused_block_id_ = clean_hover;
      update();
    } else if (ActiveResizeHandleBlock() != prev_handle_block) {
      update();
    }
    localroute::Id dyn_plus = 0;
    const PinHit p = HitTestPin(pos, interaction_config_.port_hit_radius_px,
                                click_connect_active_);
    if (!p.valid) {
      (void)HitTestMultiInputDynamicEdge(pos, &dyn_plus);
    }
    if (dynamic_plus_block_id_ != dyn_plus) {
      dynamic_plus_block_id_ = dyn_plus;
      update();
    }
    int edge = -1;
    const localroute::Id area_hover = HitTestAreaGrip(pos, &edge);
    if (hover_area_id_ != area_hover || hover_area_edge_ != edge) {
      hover_area_id_ = area_hover;
      hover_area_edge_ = edge;
      update();
    }
    const bool changed =
        (p.valid != hover_pin_.valid) ||
        (p.valid &&
         (p.block_id != hover_pin_.block_id || p.pin_id != hover_pin_.pin_id));
    if (changed) {
      hover_pin_ = p;
      update();
    }
    UpdateIdleCursor(pos, event->modifiers(), /*has_precomputed_hover=*/true,
                     clean_hover, &hover_pin_, area_hover, dyn_plus);
  }
}

void CanvasWidget::UpdateEdgeScrollTimer(const QPointF& screen_pos,
                                         Qt::KeyboardModifiers modifiers,
                                         Qt::MouseButtons buttons) {
  edge_scroll_pointer_pos_ = screen_pos;
  edge_scroll_modifiers_ = modifiers;
  edge_scroll_buttons_ = buttons;
  const bool drag_can_scroll = drag_kind_ == DragKind::kMoveBlocks ||
                               drag_kind_ == DragKind::kRubberBand ||
                               drag_kind_ == DragKind::kWiring ||
                               drag_kind_ == DragKind::kMoveSegment ||
                               drag_kind_ == DragKind::kReattachEndpoint ||
                               drag_kind_ == DragKind::kDragDanglingEndpoint ||
                               drag_kind_ == DragKind::kResizeBlock ||
                               drag_kind_ == DragKind::kMoveArea ||
                               drag_kind_ == DragKind::kMoveAnnotation ||
                               drag_kind_ == DragKind::kMoveVertex ||
                               drag_kind_ == DragKind::kMoveSubsystemPort ||
                               drag_kind_ == DragKind::kCreateAreaBox ||
                               drag_kind_ == DragKind::kZoomBox;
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
  const bool drag_can_scroll = drag_kind_ == DragKind::kMoveBlocks ||
                               drag_kind_ == DragKind::kRubberBand ||
                               drag_kind_ == DragKind::kWiring ||
                               drag_kind_ == DragKind::kMoveSegment ||
                               drag_kind_ == DragKind::kReattachEndpoint ||
                               drag_kind_ == DragKind::kDragDanglingEndpoint ||
                               drag_kind_ == DragKind::kResizeBlock ||
                               drag_kind_ == DragKind::kMoveArea ||
                               drag_kind_ == DragKind::kMoveAnnotation ||
                               drag_kind_ == DragKind::kMoveVertex ||
                               drag_kind_ == DragKind::kMoveSubsystemPort ||
                               drag_kind_ == DragKind::kCreateAreaBox ||
                               drag_kind_ == DragKind::kZoomBox;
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
  const QPointF pos = edge_scroll_pointer_pos_;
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
  QMouseEvent drag_update(QEvent::MouseMove, edge_scroll_pointer_pos_,
                          Qt::NoButton, edge_scroll_buttons_,
                          edge_scroll_modifiers_);
  mouseMoveEvent(&drag_update);
  update();
}

