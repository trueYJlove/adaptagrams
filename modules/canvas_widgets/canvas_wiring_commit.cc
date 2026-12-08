#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

#include "canvas_cursors.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas_geometry;

void CanvasWidget::CommitActiveDrag() {
  switch (drag_kind_) {
    case DragKind::kNone:
      return;
    case DragKind::kMoveBlocks:
      if (ctrl_dup_armed_) {
        ctrl_dup_armed_ = false;
        drag_kind_ = DragKind::kNone;
        active_guides_.clear();
        drag_initial_rects_.clear();
        drag_initial_routes_.clear();
        drag_duplicate_ = false;
        dup_prev_selected_blocks_.clear();
        setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
        update();
        return;
      }
      FinishBlockDrag();
      return;
    case DragKind::kMoveSegment:
      FinishSegmentDrag();
      return;
    case DragKind::kMoveVertex:
      FinishVertexDrag();
      return;
    case DragKind::kReattachEndpoint:
    case DragKind::kDragDanglingEndpoint:
      drag_kind_ = DragKind::kNone;
      drag_dangling_id_ = 0;
      drag_dangling_initial_points_.clear();
      compatible_port_targets_.clear();
      wire_src_ = PinHit{};
      hover_pin_ = PinHit{};
      hover_busbar_target_ = BusbarAttachTarget{};
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      update();
      return;
    case DragKind::kResizeBlock:
      FinishBlockResize();
      return;
    case DragKind::kMoveSubsystemPort:
      FinishSubsystemPortMove();
      return;
    case DragKind::kWiring:
      drag_kind_ = DragKind::kNone;
      wire_src_ = PinHit{};
      hover_pin_ = PinHit{};
      hover_branch_target_ = BranchTargetHit{};
      hover_busbar_target_ = BusbarAttachTarget{};
      dynamic_plus_block_id_ = 0;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      update();
      return;
    case DragKind::kRubberBand:
    case DragKind::kZoomBox:
    case DragKind::kCreateAreaBox:
      drag_kind_ = DragKind::kNone;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      update();
      return;
    case DragKind::kMoveArea: {
      drag_kind_ = DragKind::kNone;
      if (area_dup_spawned_) {
        for (auto& blk : pending_dup_cmd_.blocks) {
          const auto bit = ActiveView().all_blocks().find(blk.id);
          if (bit != ActiveView().all_blocks().end()) {
            blk.rect = bit->second.rect;
          }
        }
        EditPayload ann_cmd;
        ann_cmd.kind = EditPayload::Kind::kModifyAnnotations;
        ann_cmd.before_annotations = pending_dup_cmd_.before_annotations;
        ann_cmd.after_annotations = canvas_model_.annotations();
        pending_dup_cmd_.before_annotations.clear();
        pending_dup_cmd_.after_annotations.clear();
        undo_stack_->beginMacro(QStringLiteral("Duplicate Area"));
        PushEditPayload(std::move(pending_dup_cmd_),
                        QStringLiteral("Duplicate Area Contents"));
        PushEditPayload(std::move(ann_cmd), QStringLiteral("Duplicate Area"));
        undo_stack_->endMacro();
        pending_dup_cmd_ = EditPayload{};
        has_pending_dup_cmd_ = false;
      } else {
        EditPayload ann_cmd;
        ann_cmd.kind = EditPayload::Kind::kModifyAnnotations;
        ann_cmd.after_annotations = canvas_model_.annotations();
        ann_cmd.before_annotations = ann_cmd.after_annotations;
        bool ann_changed = false;
        for (CanvasAnnotation& a : ann_cmd.before_annotations) {
          if (a.id == active_annotation_id_) {
            ann_changed =
                ann_changed ||
                std::abs(a.rect.l - annotation_drag_initial_rect_.l) > 1e-6 ||
                std::abs(a.rect.t - annotation_drag_initial_rect_.t) > 1e-6;
            a.rect = annotation_drag_initial_rect_;
            continue;
          }
          for (const auto& ca : area_drag_ann_initial_) {
            if (a.id == ca.first) {
              a.rect = ca.second;
              break;
            }
          }
        }
        EditPayload move_cmd;
        move_cmd.kind = EditPayload::Kind::kMoveBlocks;
        move_cmd.before_routes = area_drag_before_routes_;
        const auto& view = ActiveView();
        for (const auto& kv : area_drag_block_initial_) {
          const auto bit = view.all_blocks().find(kv.first);
          if (bit == view.all_blocks().end()) continue;
          const localroute::Rect& after_r = bit->second.rect;
          if (std::abs(after_r.l - kv.second.l) > 1e-6 ||
              std::abs(after_r.t - kv.second.t) > 1e-6) {
            move_cmd.before_rects.push_back(kv);
            move_cmd.after_rects.emplace_back(kv.first, after_r);
          }
        }
        if (ann_changed || !move_cmd.after_rects.empty()) {
          const bool use_macro = ann_changed && !move_cmd.after_rects.empty();
          if (use_macro) undo_stack_->beginMacro(QStringLiteral("Move Area"));
          if (ann_changed) {
            PushEditPayload(std::move(ann_cmd), QStringLiteral("Move Area"));
          }
          if (!move_cmd.after_rects.empty()) {
            for (const auto& r : move_cmd.before_routes) {
              const auto it = view.all_routes().find(r.first);
              if (it != view.all_routes().end() &&
                  it->second.status != localroute::Status::kPending) {
                move_cmd.after_routes.emplace_back(r.first, it->second);
              }
            }
            PushEditPayload(std::move(move_cmd),
                            QStringLiteral("Move Area Contents"));
          }
          if (use_macro) undo_stack_->endMacro();
        }
      }
      area_dup_spawned_ = false;
      area_drag_duplicate_ = false;
      area_drag_move_contents_ = true;
      area_drag_block_ids_.clear();
      area_drag_block_initial_.clear();
      area_drag_ann_initial_.clear();
      area_drag_before_routes_.clear();
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      RefreshWorldBounds();
      RefreshAfterIncrementalEdit();
      return;
    }
    case DragKind::kMoveAnnotation: {
      drag_kind_ = DragKind::kNone;
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kModifyAnnotations;
      cmd.after_annotations = canvas_model_.annotations();
      bool changed = false;
      if (!drag_before_annotations_snapshot_.empty()) {
        cmd.before_annotations = drag_before_annotations_snapshot_;
        for (const auto& init : drag_initial_annotations_) {
          for (const CanvasAnnotation& a : cmd.after_annotations) {
            if (a.id == init.first &&
                (std::abs(a.rect.l - init.second.l) > 1e-6 ||
                 std::abs(a.rect.t - init.second.t) > 1e-6)) {
              changed = true;
              break;
            }
          }
          if (changed) break;
        }
      } else {
        cmd.before_annotations = cmd.after_annotations;
        for (CanvasAnnotation& a : cmd.before_annotations) {
          if (a.id == active_annotation_id_) {
            changed = std::abs(a.rect.l - annotation_drag_initial_rect_.l) > 1e-6 ||
                      std::abs(a.rect.t - annotation_drag_initial_rect_.t) > 1e-6;
            a.rect = annotation_drag_initial_rect_;
            break;
          }
        }
      }
      drag_initial_annotations_.clear();
      drag_before_annotations_snapshot_.clear();
      if (changed) {
        PushEditPayload(std::move(cmd), QStringLiteral("Move Annotation"));
      }
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      SyncActionBarOverlay();
      update();
      return;
    }
    case DragKind::kMoveLabel: {
      drag_kind_ = DragKind::kNone;
      if (drag_seg_conn_id_ != 0 && !pending_dup_cmd_.signal_visuals.empty()) {
        if (const CanvasSignalState* cur =
                canvas_model_.FindSignal(drag_seg_conn_id_)) {
          const CanvasSignalState& prev =
              pending_dup_cmd_.signal_visuals.front().second;
          if (cur->label_t != prev.label_t || cur->label_dx != prev.label_dx ||
              cur->label_dy != prev.label_dy ||
              cur->extra_labels != prev.extra_labels) {
            EditPayload cmd;
            cmd.kind = EditPayload::Kind::kModifyRoutes;
            cmd.signal_visuals = std::move(pending_dup_cmd_.signal_visuals);
            cmd.added_signal_visuals.emplace_back(drag_seg_conn_id_, *cur);
            PushEditPayload(std::move(cmd),
                            drag_duplicate_ ? QStringLiteral("Add Signal Label")
                                            : QStringLiteral("Move Signal Label"));
          }
        }
      } else if (pending_dup_cmd_.has_block_visual &&
                 pending_dup_cmd_.pin_block_id != 0) {
        if (const CanvasBlockState* cur =
                canvas_model_.FindBlock(pending_dup_cmd_.pin_block_id)) {
          if (cur->name_placement !=
              pending_dup_cmd_.old_block_visual.name_placement) {
            EditPayload cmd;
            cmd.kind = EditPayload::Kind::kFormatBlocks;
            cmd.block_visuals.emplace_back(pending_dup_cmd_.pin_block_id,
                                           pending_dup_cmd_.old_block_visual);
            cmd.after_block_visuals.emplace_back(pending_dup_cmd_.pin_block_id,
                                                 *cur);
            PushEditPayload(std::move(cmd), QStringLiteral("Move Block Label"));
          }
        }
      }
      pending_dup_cmd_ = EditPayload{};
      drag_duplicate_ = false;
      drag_seg_conn_id_ = 0;
      move_label_block_id_ = 0;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      update();
      return;
    }
    case DragKind::kPan:
      drag_kind_ = DragKind::kNone;
      pan_button_ = Qt::NoButton;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      return;
    case DragKind::kMinimapPan:
    case DragKind::kHudDrag:
    case DragKind::kRightPress:
      drag_kind_ = DragKind::kNone;
      setCursor(Qt::ArrowCursor);
      return;
  }
}

void CanvasWidget::CancelActiveDrag() {
  if (drag_kind_ == DragKind::kNone) return;
  const DragKind kind = drag_kind_;
  drag_kind_ = DragKind::kNone;
  edge_scroll_timer_.stop();
  active_guides_.clear();
  setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);

  switch (kind) {
    case DragKind::kNone:
    case DragKind::kPan:
      pan_button_ = Qt::NoButton;
      if (minimap_cache_dirty_ && !minimap_refresh_timer_.isActive()) {
        update();
      }
      return;
    case DragKind::kMinimapPan:
      if (minimap_cache_dirty_ && !minimap_refresh_timer_.isActive()) {
        update();
      }
      return;
    case DragKind::kHudDrag:
      hud_has_custom_pos_ = hud_drag_had_custom_pos_;
      hud_pos_ = hud_drag_start_pos_;
      update();
      return;
    case DragKind::kRightPress:
      return;
    case DragKind::kWiring:
    case DragKind::kReattachEndpoint:
    case DragKind::kDragDanglingEndpoint:
      drag_dangling_id_ = 0;
      drag_dangling_initial_points_.clear();
      compatible_port_targets_.clear();
      wire_src_ = PinHit{};
      hover_pin_ = PinHit{};
      hover_branch_target_ = BranchTargetHit{};
      hover_busbar_target_ = BusbarAttachTarget{};
      dynamic_plus_block_id_ = 0;
      update();
      return;
    case DragKind::kRubberBand:
      selected_blocks_ = std::move(marquee_base_blocks_);
      highlighted_conns_ = std::move(marquee_base_conns_);
      selected_dangling_ids_ = std::move(marquee_base_dangling_);
      selected_annotations_ = std::move(marquee_base_annotations_);
      selected_area_ids_ = std::move(marquee_base_areas_);
      selected_area_id_ = marquee_base_area_id_;
      reference_kind_ = marquee_base_ref_kind_;
      reference_block_id_ = marquee_base_ref_block_id_;
      reference_conn_id_ = marquee_base_ref_conn_id_;
      has_last_signal_click_ = marquee_base_has_last_sig_click_;
      last_signal_click_world_ = marquee_base_last_sig_click_world_;
      last_signal_click_conn_id_ = marquee_base_last_sig_click_conn_id_;
      marquee_enter_order_.clear();
      marquee_base_blocks_.clear();
      marquee_base_conns_.clear();
      marquee_base_dangling_.clear();
      marquee_base_annotations_.clear();
      marquee_base_areas_.clear();
      marquee_base_area_id_ = 0;
      marquee_base_ref_kind_ = ReferenceSelectionKind::kNone;
      marquee_base_ref_block_id_ = 0;
      marquee_base_ref_conn_id_ = 0;
      ReconcileReferenceSelection();
      SyncActionBarOverlay();
      update();
      emit SelectionChanged();
      return;
    case DragKind::kZoomBox:
    case DragKind::kCreateAreaBox:
      update();
      return;
    case DragKind::kMoveArea:
      if (area_dup_spawned_) {
        for (const auto& c : pending_dup_cmd_.conns) {
          RemoveConnectorIncremental(c.id);
        }
        for (const auto& b : pending_dup_cmd_.blocks) {
          RemoveBlockIncremental(b.id);
        }
        canvas_model_.annotations() = pending_dup_cmd_.before_annotations;
        pending_dup_cmd_ = EditPayload{};
        has_pending_dup_cmd_ = false;
        area_dup_spawned_ = false;
        area_drag_duplicate_ = false;
        area_drag_move_contents_ = true;
        area_drag_block_ids_.clear();
        area_drag_block_initial_.clear();
        area_drag_ann_initial_.clear();
        area_drag_before_routes_.clear();
        selected_blocks_.clear();
        selected_area_id_ = 0;
        active_annotation_id_ = 0;
        RefreshAfterIncrementalEdit();
        return;
      }
      for (CanvasAnnotation& a : canvas_model_.annotations()) {
        if (a.id == active_annotation_id_) {
          a.rect = annotation_drag_initial_rect_;
          continue;
        }
        for (const auto& init_ann : area_drag_ann_initial_) {
          if (a.id == init_ann.first) {
            a.rect = init_ann.second;
            break;
          }
        }
      }
      if (!area_drag_block_initial_.empty()) {
        std::vector<std::pair<localroute::Id, localroute::Rect>> restore_moves;
        const auto& view_blocks = ActiveView().all_blocks();
        for (const auto& kv : area_drag_block_initial_) {
          if (view_blocks.count(kv.first)) restore_moves.push_back(kv);
        }
        ApplyBlockMovesDelta(restore_moves);
        RestoreRoutesBatch(area_drag_before_routes_);
        if (mode_ == RouteMode::kAsync && async_router_) {
          async_router_->Settle();
        }
      }
      area_drag_block_ids_.clear();
      area_drag_block_initial_.clear();
      area_drag_ann_initial_.clear();
      area_drag_before_routes_.clear();
      area_drag_duplicate_ = false;
      area_drag_move_contents_ = true;
      RefreshAfterIncrementalEdit();
      return;
    case DragKind::kMoveAnnotation:
      if (!drag_before_annotations_snapshot_.empty()) {
        canvas_model_.annotations() = drag_before_annotations_snapshot_;
      } else {
        for (CanvasAnnotation& a : canvas_model_.annotations()) {
          if (a.id == active_annotation_id_) {
            a.rect = annotation_drag_initial_rect_;
            break;
          }
        }
      }
      alt_ann_connector_active_ = false;
      alt_ann_connector_id_ = 0;
      drag_initial_annotations_.clear();
      drag_before_annotations_snapshot_.clear();
      SyncActionBarOverlay();
      update();
      return;
    case DragKind::kMoveLabel:
      for (const auto& sv : pending_dup_cmd_.signal_visuals) {
        canvas_model_.EnsureSignal(sv.first) = sv.second;
      }
      if (pending_dup_cmd_.has_block_visual &&
          pending_dup_cmd_.pin_block_id != 0) {
        canvas_model_.EnsureBlock(pending_dup_cmd_.pin_block_id,
                                  pending_dup_cmd_.old_block_visual.name) =
            pending_dup_cmd_.old_block_visual;
      }
      pending_dup_cmd_ = EditPayload{};
      drag_duplicate_ = false;
      drag_seg_conn_id_ = 0;
      move_label_block_id_ = 0;
      update();
      return;
    case DragKind::kMoveSubsystemPort: {
      const auto& blocks = ActiveView().all_blocks();
      const auto bit = blocks.find(move_port_block_id_);
      if (bit != blocks.end()) {
        if (mode_ == RouteMode::kSync && sync_router_) {
          (void)sync_router_->UpdateBlockPins(
              move_port_block_id_, bit->second.rect, move_port_old_pins_);
          const auto ch = sync_router_->RerouteAffected({move_port_block_id_});
          UpdateRouteCacheForIds(ch);
        } else if (mode_ == RouteMode::kAsync && async_router_) {
          (void)async_router_->UpdateBlockPins(
              move_port_block_id_, bit->second.rect, move_port_old_pins_);
          async_router_->Settle();
          std::vector<localroute::Id> changed;
          SafePollAsync(512, &changed);
          UpdateRouteCacheForIds(changed);
          EnsureAsyncTimerRunning();
        }
      }
      RefreshAfterIncrementalEdit();
      return;
    }
    case DragKind::kMoveSegment:
    case DragKind::kMoveVertex:
      RestoreRoutesBatch(seg_drag_before_routes_);
      seg_drag_before_routes_.clear();
      RefreshAfterIncrementalEdit();
      return;
    case DragKind::kResizeBlock: {
      if (mode_ == RouteMode::kSync && sync_router_) {
        (void)sync_router_->UpdateBlockPins(
            resize_block_id_, resize_initial_rect_, resize_initial_pins_);
        const auto changed =
            sync_router_->RerouteAffected({resize_block_id_});
        UpdateRouteCacheForIds(changed);
      } else if (mode_ == RouteMode::kAsync && async_router_) {
        (void)async_router_->UpdateBlockPins(
            resize_block_id_, resize_initial_rect_, resize_initial_pins_);
        async_router_->Settle();
      }
      RestoreRoutesBatch(resize_before_routes_);
      resize_before_routes_.clear();
      resize_initial_pins_.clear();
      RefreshWorldBounds();
      RefreshAfterIncrementalEdit();
      return;
    }
    case DragKind::kMoveBlocks: {
      goto_tear_off_active_ = false;
      goto_tear_off_source_id_ = 0;
      if (ctrl_dup_armed_) {
        ctrl_dup_armed_ = false;
        drag_initial_rects_.clear();
        drag_initial_routes_.clear();
        drag_initial_annotations_.clear();
        drag_before_annotations_snapshot_.clear();
        drag_duplicate_ = false;
        dup_prev_selected_blocks_.clear();
        update();
        return;
      }
      pressed_already_single_selected_block_ = false;
      pressed_single_block_id_ = 0;
      if (has_pending_dup_cmd_) {
        has_pending_dup_cmd_ = false;
        for (const auto& c : pending_dup_cmd_.conns) {
          RemoveConnectorIncremental(c.id);
        }
        for (const auto& b : pending_dup_cmd_.blocks) {
          RemoveBlockIncremental(b.id);
        }
        pending_dup_cmd_ = EditPayload{};
        drag_initial_rects_.clear();
        drag_initial_routes_.clear();
        drag_initial_annotations_.clear();
        drag_before_annotations_snapshot_.clear();
        drag_duplicate_ = false;
        selected_blocks_ = std::move(dup_prev_selected_blocks_);
        dup_prev_selected_blocks_.clear();
        highlighted_conns_.clear();
        RefreshAfterIncrementalEdit();
        return;
      }
      if (!drag_before_annotations_snapshot_.empty()) {
        canvas_model_.annotations() = drag_before_annotations_snapshot_;
      }
      drag_initial_annotations_.clear();
      drag_before_annotations_snapshot_.clear();
      std::vector<std::pair<localroute::Id, localroute::Rect>> restore_moves;
      restore_moves.reserve(drag_initial_rects_.size());
      const auto& view = ActiveView();
      for (const auto& kv : drag_initial_rects_) {
        if (view.all_blocks().count(kv.first)) restore_moves.push_back(kv);
      }
      drag_initial_rects_.clear();
      split_preview_ = SplitTargetPreview{};
      preconnect_preview_ = PreconnectPreview{};
      ApplyBlockMovesDelta(restore_moves);
      for (const auto& visual : shift_signal_visuals_) {
        canvas_model_.EnsureSignal(visual.first) = visual.second;
      }
      for (const localroute::Conn& conn : shift_disconnected_conns_) {
        const auto saved = std::find_if(
            drag_initial_routes_.begin(), drag_initial_routes_.end(),
            [&](const auto& route) { return route.first == conn.id; });
        AddConnectorIncremental(conn, saved == drag_initial_routes_.end()
                                          ? nullptr
                                          : &saved->second);
      }
      for (const CanvasDanglingSignal& dangling : shift_dangling_signals_) {
        canvas_model_.RemoveDanglingSignal(dangling.id);
      }
      RestoreRoutesBatch(drag_initial_routes_);
      if (mode_ == RouteMode::kAsync && async_router_) {
        async_router_->Settle();
      }
      drag_initial_routes_.clear();
      shift_disconnected_conns_.clear();
      shift_signal_visuals_.clear();
      shift_dangling_signals_.clear();
      shift_disconnect_performed_ = false;
      drag_duplicate_ = false;
      RefreshAfterIncrementalEdit();
      return;
    }
  }
}

void CanvasWidget::OpenBusElementPicker(localroute::Id block_id,
                                        const QPoint& screen_pos) {
  if (GuardSimulationEditLocked()) return;
  if (!bus_element_picker_) return;
  const auto& view = ActiveView();
  if (!view.all_blocks().count(block_id)) return;
  QStringList candidates;
  auto add_candidate = [&candidates](const QString& name) {
    const QString trimmed = name.trimmed();
    if (!trimmed.isEmpty() && !candidates.contains(trimmed)) {
      candidates.append(trimmed);
    }
  };
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto cit = view.all_conns().find(cid);
    if (cit == view.all_conns().end() || cit->second.dst != block_id) continue;
    if (const CanvasSignalState* sig = canvas_model_.FindSignal(cid)) {
      for (const auto& leaf : sig->bus_leaf_values) {
        add_candidate(QString::fromUtf8(leaf.first.data(),
                                        static_cast<int>(leaf.first.size())));
      }
      if (!sig->name.empty()) {
        add_candidate(QString::fromUtf8(sig->name.data(),
                                        static_cast<int>(sig->name.size())));
      }
    }
    const auto src_conns = view.adjacent_conns(cit->second.src);
    for (localroute::Id scid : src_conns) {
      const auto scit = view.all_conns().find(scid);
      if (scit != view.all_conns().end() &&
          scit->second.dst == cit->second.src) {
        if (const CanvasSignalState* in_sig = canvas_model_.FindSignal(scid)) {
          if (!in_sig->name.empty()) {
            add_candidate(QString::fromUtf8(
                in_sig->name.data(), static_cast<int>(in_sig->name.size())));
          }
        }
      }
    }
  }
  if (const CanvasBlockState* vis = canvas_model_.FindBlock(block_id)) {
    for (const PortElementLabel& pl : vis->port_labels) {
      if (!pl.element_name.empty()) {
        add_candidate(QString::fromUtf8(
            pl.element_name.data(), static_cast<int>(pl.element_name.size())));
      }
    }
  }
  const QStringList fallback{QStringLiteral("sig1"), QStringLiteral("sig2"),
                             QStringLiteral("velocity"),
                             QStringLiteral("position"),
                             QStringLiteral("status")};
  for (const QString& fb : fallback) {
    add_candidate(fb);
  }
  bus_element_picker_->OpenForBlock(block_id, candidates, screen_pos, rect());
}

void CanvasWidget::AddBusSelectorOutputPin(localroute::Id block_id,
                                           const QString& signal_name) {
  if (GuardSimulationEditLocked()) return;
  const QString trimmed = signal_name.trimmed();
  if (trimmed.isEmpty()) return;
  const auto& view = ActiveView();
  const auto bit = view.all_blocks().find(block_id);
  if (bit == view.all_blocks().end()) return;

  const localroute::Block old_blk = bit->second;
  CanvasBlockState* vis = canvas_model_.FindBlock(block_id);
  CanvasBlockState old_vis;
  if (vis) old_vis = *vis;

  std::vector<localroute::Pin> other_pins;
  std::vector<localroute::Pin> right_pins;
  localroute::Id max_right_id = 199;
  for (const localroute::Pin& p : old_blk.pins) {
    if (p.dirs & localroute::kRight) {
      right_pins.push_back(p);
      max_right_id = std::max(max_right_id, p.id);
    } else {
      other_pins.push_back(p);
    }
  }
  const localroute::Id new_pin_id = max_right_id + 1;
  right_pins.push_back(localroute::Pin{new_pin_id, 1.0, 0.5, localroute::kRight});

  localroute::Rect new_rect = old_blk.rect;
  const double need_h =
      std::max(40.0, static_cast<double>(right_pins.size()) * 20.0 + 16.0);
  if (new_rect.b - new_rect.t < need_h) {
    const double cy = (new_rect.t + new_rect.b) * 0.5;
    new_rect.t = cy - need_h * 0.5;
    new_rect.b = cy + need_h * 0.5;
  }

  const int rcnt = static_cast<int>(right_pins.size());
  for (int i = 0; i < rcnt; ++i) {
    right_pins[static_cast<std::size_t>(i)].y =
        (static_cast<double>(i) + 0.5) / static_cast<double>(rcnt);
  }
  std::vector<localroute::Pin> new_pins = std::move(other_pins);
  new_pins.insert(new_pins.end(), right_pins.begin(), right_pins.end());

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kUpdatePins;
  cmd.pin_block_id = block_id;
  cmd.old_rect = old_blk.rect;
  cmd.new_rect = new_rect;
  cmd.old_pins = old_blk.pins;
  cmd.new_pins = new_pins;
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    if (const auto rit = view.all_routes().find(cid);
        rit != view.all_routes().end()) {
      cmd.before_routes.emplace_back(cid, rit->second);
    }
  }

  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(block_id, new_rect,
                                        std::move(new_pins));
    const auto changed = sync_router_->RerouteAffected({block_id});
    UpdateRouteCacheForIds(changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    const auto surviving =
        async_router_->UpdateBlockPins(block_id, new_rect, std::move(new_pins));
    UpdateRouteCacheForIds(surviving);
  }

  if (vis) {
    const QByteArray utf8 = trimmed.toUtf8();
    PortElementLabel lbl;
    lbl.pin_id = new_pin_id;
    lbl.element_name =
        std::string(utf8.constData(), static_cast<std::size_t>(utf8.size()));
    lbl.expanded = true;
    vis->port_labels.push_back(std::move(lbl));
    if (vis->main_parameter.empty()) {
      vis->main_parameter = trimmed.toStdString();
    } else {
      vis->main_parameter += "," + trimmed.toStdString();
    }
    cmd.old_block_visual = std::move(old_vis);
    cmd.new_block_visual = *vis;
    cmd.has_block_visual = true;
  }

  for (const auto& route : cmd.before_routes) {
    if (const auto cur = ActiveView().all_routes().find(route.first);
        cur != ActiveView().all_routes().end()) {
      cmd.after_routes.emplace_back(route.first, cur->second);
    }
  }
  PushEditPayload(std::move(cmd), QStringLiteral("Add Bus Output Element"));
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

localroute::Id CanvasWidget::CreatePairedFromForGoto(
    localroute::Id source_block_id, QPointF world_center) {
  if (GuardSimulationEditLocked()) return 0;
  const CanvasBlockState* src = canvas_model_.FindBlock(source_block_id);
  if (!src || (src->shape != BlockShape::kGoto &&
               src->shape != BlockShape::kFrom)) {
    return 0;
  }
  const bool make_from = (src->shape == BlockShape::kGoto);
  BlockTemplate paired;
  paired.name = make_from ? QStringLiteral("From") : QStringLiteral("Goto");
  paired.block_name = paired.name;
  paired.type_id = make_from ? QStringLiteral("builtin.routing.from")
                           : QStringLiteral("builtin.routing.goto");
  paired.width = 76.0;
  paired.height = 28.0;
  paired.left_pins = make_from ? 0 : 1;
  paired.right_pins = make_from ? 1 : 0;
  paired.shape = make_from ? BlockShape::kFrom : BlockShape::kGoto;
  paired.kind = make_from ? BlockKind::kFrom : BlockKind::kGoto;
  const std::string tag =
      !src->tag.empty() ? src->tag
                        : (src->main_parameter.empty() ? std::string("A")
                                                       : src->main_parameter);
  paired.main_parameter =
      QString::fromUtf8(tag.data(), static_cast<int>(tag.size()));
  return AddBlockFromTemplate(paired, world_center);
}
