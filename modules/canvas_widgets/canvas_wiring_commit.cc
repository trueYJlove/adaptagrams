// Active drag commit and cancel transitions for wiring and block drags.
// Dispatches CommitActiveDrag() and CancelActiveDrag() across DragKind modes.
// See docs/guide/14_canvas_widgets_and_app.md

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>
#include <utility>

#include "canvas_cursors.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas_geometry;

void CanvasWidget::ApplyLabelEdit(const EditPayload::LabelEdit& edit,
                                  bool is_redo) {
  if (const auto* change = std::get_if<EditPayload::BlockLabelChange>(&edit)) {
    if (auto* block = canvas_model_.FindBlock(change->id)) {
      block->name_placement = is_redo ? change->after : change->before;
    }
  } else if (const auto* move =
                 std::get_if<EditPayload::SignalLabelChange>(&edit)) {
    if (auto* signal = canvas_model_.FindSignal(move->id)) {
      (is_redo ? move->after : move->before).Apply(signal);
    }
  } else if (const auto* copy =
                 std::get_if<EditPayload::ExtraLabelChange>(&edit)) {
    if (auto* signal = canvas_model_.FindSignal(copy->id)) {
      signal->extra_labels = is_redo ? copy->after : copy->before;
    }
  }
}

void CanvasWidget::FinishLabelDrag(bool commit) {
  drag_kind_ = DragKind::kNone;
  setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
  auto edit = std::exchange(label_drag_, EditPayload::LabelEdit{});
  if (!commit) {
    ApplyLabelEdit(edit, /*is_redo=*/false);
    update();
    return;
  }

  QString text;
  if (auto* change = std::get_if<EditPayload::BlockLabelChange>(&edit)) {
    if (const auto* block = canvas_model_.FindBlock(change->id);
        block && block->name_placement != change->before) {
      change->after = block->name_placement;
      text = QStringLiteral("Move Block Label");
    }
  } else if (auto* move = std::get_if<EditPayload::SignalLabelChange>(&edit)) {
    if (const auto* signal = canvas_model_.FindSignal(move->id)) {
      move->after = EditPayload::SignalLabelPose::Read(*signal);
      if (!(move->before == move->after)) {
        text = QStringLiteral("Move Signal Label");
      }
    }
  } else if (auto* copy = std::get_if<EditPayload::ExtraLabelChange>(&edit)) {
    if (const auto* signal = canvas_model_.FindSignal(copy->id);
        signal && signal->extra_labels != copy->before) {
      copy->after = signal->extra_labels;
      text = QStringLiteral("Add Signal Label");
    }
  }
  if (!text.isEmpty()) {
    EditPayload cmd;
    cmd.kind = EditPayload::Kind::kEditLabels;
    cmd.label_edit = std::move(edit);
    PushEditPayload(std::move(cmd), text);
  }
  update();
}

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
      ClearReattachPreview();
      return;
    case DragKind::kDragDanglingEndpoint:
      drag_kind_ = DragKind::kNone;
      drag_dangling_id_ = 0;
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
        ann_cmd.before_annotations.swap(pending_dup_cmd_.before_annotations);
        ann_cmd.after_annotations = canvas_model_.annotations();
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
    case DragKind::kLinkAnnotation:
      // Only a real left-button release can supply the destination.
      CancelActiveDrag();
      return;
    case DragKind::kMoveAnnotation: {
      drag_kind_ = DragKind::kNone;
      const auto& notes = canvas_model_.annotations();
      const auto moved = [](const localroute::Rect& a,
                            const localroute::Rect& b) {
        return std::abs(a.l - b.l) > 1e-6 || std::abs(a.t - b.t) > 1e-6;
      };
      if (drag_before_annotations_snapshot_.empty()) {
        for (const auto& note : notes) {
          if (note.id != active_annotation_id_) continue;
          if (undo_stack_ && moved(note.rect, annotation_drag_initial_rect_)) {
            undo_stack_->push(new AnnotationMoveCommand(
                this, note.id, annotation_drag_initial_rect_, note.rect));
            emit StatusChanged();
          }
          break;
        }
      } else {
        const bool changed = std::any_of(
            drag_initial_annotations_.begin(), drag_initial_annotations_.end(),
            [&](const auto& init) {
              return std::any_of(notes.begin(), notes.end(),
                                 [&](const auto& note) {
                                   return note.id == init.first &&
                                          moved(note.rect, init.second);
                                 });
            });
        if (changed) {
          EditPayload cmd;
          cmd.kind = EditPayload::Kind::kModifyAnnotations;
          cmd.before_annotations = std::move(drag_before_annotations_snapshot_);
          cmd.after_annotations = notes;
          PushEditPayload(std::move(cmd), QStringLiteral("Move Annotation"));
        }
      }
      drag_initial_annotations_.clear();
      drag_before_annotations_snapshot_.clear();
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      SyncActionBarOverlay();
      update();
      return;
    }
    case DragKind::kMoveLabel:
      FinishLabelDrag(/*commit=*/true);
      return;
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
    case DragKind::kReattachEndpoint:
      ClearReattachPreview();
      return;
    case DragKind::kWiring:
    case DragKind::kDragDanglingEndpoint:
      drag_dangling_id_ = 0;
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
        DetachPages(pending_dup_cmd_);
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
    case DragKind::kLinkAnnotation:
      annotation_link_ = {};
      drag_button_ = Qt::NoButton;
      update();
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
      drag_initial_annotations_.clear();
      drag_before_annotations_snapshot_.clear();
      SyncActionBarOverlay();
      update();
      return;
    case DragKind::kMoveLabel:
      FinishLabelDrag(/*commit=*/false);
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
      RestoreRoutesBatch(seg_drag_before_routes_);
      seg_drag_before_routes_.clear();
      RefreshAfterIncrementalEdit();
      return;
    case DragKind::kMoveVertex:
      CancelVertexDrag();
      RefreshAfterIncrementalEdit();
      return;
    case DragKind::kResizeBlock: {
      if (mode_ == RouteMode::kSync && sync_router_) {
        (void)sync_router_->UpdateBlockPins(
            resize_block_id_, resize_initial_rect_, resize_initial_pins_);
        const auto changed = sync_router_->RerouteAffected({resize_block_id_});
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
        DetachPages(pending_dup_cmd_);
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
