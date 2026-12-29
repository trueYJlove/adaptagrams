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

using namespace canvas::core;

using namespace canvas_geometry;

// 提交、取消、撤销与重做共用同一套字段级写回逻辑，
// 避免标签拖动回放时用旧快照覆盖块或信号的并发属性修改。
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
  interaction_.pointer.drag_kind = DragKind::kNone;
  setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                               : Qt::ArrowCursor);
  auto edit_opt = TakeGesture<EditPayload::LabelEdit>();
  if (!edit_opt) {
    update();
    return;
  }
  auto edit = std::move(*edit_opt);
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
    PushEditPayload(EditPayload::MakeLabelEdit(std::move(edit)), text);
  }
  update();
}

// 在 Undo/Redo/Delete/切页/保存打断活动手势时调用，确保原子收口且不撕裂撤销栈。
void CanvasWidget::CommitActiveDrag() {
  switch (interaction_.pointer.drag_kind) {
    case DragKind::kNone:
      return;
    case DragKind::kMoveBlocks:
      // 尚未越过 startDragDistance() 阈值，未真正复制图元，仅清理预备态。
      if (interaction_.block_drag.ctrl_dup_armed) {
        interaction_.block_drag.ctrl_dup_armed = false;
        interaction_.pointer.drag_kind = DragKind::kNone;
        interaction_.block_drag.active_guides.clear();
        interaction_.block_drag.initial_rects.clear();
        interaction_.block_drag.initial_routes.clear();
        interaction_.block_drag.duplicate = false;
        interaction_.block_drag.dup_prev_selected_blocks.clear();
        setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                                     : Qt::ArrowCursor);
        update();
        return;
      }
      FinishBlockDrag();
      return;
    case DragKind::kMoveSegment:
      FinishSegmentDrag(/*allow_click=*/false);
      return;
    case DragKind::kMoveVertex:
      FinishVertexDrag();
      return;
    // 未完成的连线/改接手势在外部打断时不能提交，仅清理预览状态。
    case DragKind::kReattachEndpoint:
      ClearReattachPreview();
      return;
    case DragKind::kDragDanglingEndpoint:
      interaction_.pointer.drag_kind = DragKind::kNone;
      interaction_.wiring.drag_dangling_id = 0;
      interaction_.wiring.compatible_port_targets.clear();
      interaction_.wiring.wire_src = PinHit{};
      interaction_.wiring.hover_pin = PinHit{};
      interaction_.wiring.hover_busbar_target = BusbarAttachTarget{};
      setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                                   : Qt::ArrowCursor);
      update();
      return;
    case DragKind::kResizeBlock:
      FinishBlockResize();
      return;
    case DragKind::kMoveSubsystemPort:
      FinishSubsystemPortMove();
      return;
    case DragKind::kWiring:
      interaction_.pointer.drag_kind = DragKind::kNone;
      interaction_.wiring.wire_src = PinHit{};
      interaction_.wiring.hover_pin = PinHit{};
      interaction_.wiring.hover_branch_target = BranchTargetHit{};
      interaction_.wiring.hover_busbar_target = BusbarAttachTarget{};
      interaction_.wiring.dynamic_plus_block_id = 0;
      setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                                   : Qt::ArrowCursor);
      update();
      return;
    case DragKind::kRubberBand:
      active_gesture_.emplace<std::monostate>();
      interaction_.pointer.drag_kind = DragKind::kNone;
      setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                                   : Qt::ArrowCursor);
      update();
      return;
    case DragKind::kZoomBox:
    case DragKind::kCreateAreaBox:
      interaction_.pointer.drag_kind = DragKind::kNone;
      setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                                   : Qt::ArrowCursor);
      update();
      return;
    case DragKind::kMoveArea: {
      interaction_.pointer.drag_kind = DragKind::kNone;
      const auto area = TakeGesture<AreaDragSession>();
      // 复制态必须打包为单一撤销宏；普通移动仅在容器与子块均位移时才建宏。
      if (area && area->dup_spawned) {
        for (auto& blk : interaction_.block_drag.pending_dup_cmd.blocks) {
          const auto bit = ActiveView().all_blocks().find(blk.id);
          if (bit != ActiveView().all_blocks().end()) {
            blk.rect = bit->second.rect;
          }
        }
        EditPayload ann_cmd;
        ann_cmd.kind = EditPayload::Kind::kModifyAnnotations;
        ann_cmd.before_annotations.swap(
            interaction_.block_drag.pending_dup_cmd.before_annotations);
        ann_cmd.after_annotations = canvas_model_.annotations();
        scene_.pages.undo_stack->beginMacro(QStringLiteral("Duplicate Area"));
        PushEditPayload(std::move(interaction_.block_drag.pending_dup_cmd),
                        QStringLiteral("Duplicate Area Contents"));
        PushEditPayload(std::move(ann_cmd), QStringLiteral("Duplicate Area"));
        scene_.pages.undo_stack->endMacro();
        interaction_.block_drag.pending_dup_cmd = EditPayload{};
        interaction_.block_drag.has_pending_dup_cmd = false;
      } else if (area) {
        EditPayload ann_cmd;
        ann_cmd.kind = EditPayload::Kind::kModifyAnnotations;
        ann_cmd.after_annotations = canvas_model_.annotations();
        ann_cmd.before_annotations = ann_cmd.after_annotations;
        bool ann_changed = false;
        for (CanvasAnnotation& a : ann_cmd.before_annotations) {
          if (a.id == area->area_id) {
            ann_changed = ann_changed ||
                          std::abs(a.rect.l - area->initial_rect.l) > 1e-6 ||
                          std::abs(a.rect.t - area->initial_rect.t) > 1e-6;
            a.rect = area->initial_rect;
            continue;
          }
          for (const auto& ca : area->ann_initial) {
            if (a.id == ca.first) {
              a.rect = ca.second;
              break;
            }
          }
        }
        EditPayload move_cmd;
        move_cmd.kind = EditPayload::Kind::kMoveBlocks;
        move_cmd.before_routes = area->before_routes;
        const auto& view = ActiveView();
        for (const auto& kv : area->block_initial) {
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
          if (use_macro)
            scene_.pages.undo_stack->beginMacro(QStringLiteral("Move Area"));
          if (ann_changed) {
            PushEditPayload(std::move(ann_cmd), QStringLiteral("Move Area"));
          }
          if (!move_cmd.after_rects.empty()) {
            // 跳过 kPending 路线，避免把尚未收敛的中间态固化进撤销快照。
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
          if (use_macro) scene_.pages.undo_stack->endMacro();
        }
      }
      setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                                   : Qt::ArrowCursor);
      RefreshWorldBounds();
      RefreshAfterIncrementalEdit();
      return;
    }
    case DragKind::kLinkAnnotation:
      // Only a real left-button release can supply the destination.
      CancelActiveDrag();
      return;
    case DragKind::kMoveAnnotation: {
      interaction_.pointer.drag_kind = DragKind::kNone;
      const auto moved_note = TakeGesture<AnnotationMoveSession>();
      const auto& notes = canvas_model_.annotations();
      const auto moved = [](const localroute::Rect& a,
                            const localroute::Rect& b) {
        return std::abs(a.l - b.l) > 1e-6 || std::abs(a.t - b.t) > 1e-6;
      };
      // 单条注释移动走字段级 AnnotationMoveDelta，避免撤销时回退后续文字修改；
      // 多选成组移动沿用 kModifyAnnotations 整体快照。
      if (interaction_.block_drag.before_annotations_snapshot.empty() &&
          moved_note) {
        for (const auto& note : notes) {
          if (note.id != moved_note->id) continue;
          if (scene_.pages.undo_stack &&
              moved(note.rect, moved_note->initial_rect)) {
            scene_.pages.undo_stack->push(new CanvasEditCommand(
                this,
                EditPayload::MakeAnnotationDelta(
                    EditPayload::AnnotationMoveDelta{
                        note.id, moved_note->initial_rect, note.rect}),
                QStringLiteral("Move Annotation"),
                /*already_applied=*/false));
            emit StatusChanged();
          }
          break;
        }
      } else {
        const bool changed = std::any_of(
            interaction_.block_drag.initial_annotations.begin(),
            interaction_.block_drag.initial_annotations.end(),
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
          cmd.before_annotations =
              std::move(interaction_.block_drag.before_annotations_snapshot);
          cmd.after_annotations = notes;
          PushEditPayload(std::move(cmd), QStringLiteral("Move Annotation"));
        }
      }
      interaction_.block_drag.initial_annotations.clear();
      interaction_.block_drag.before_annotations_snapshot.clear();
      setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                                   : Qt::ArrowCursor);
      SyncActionBarOverlay();
      update();
      return;
    }
    case DragKind::kMoveLabel:
      FinishLabelDrag(/*commit=*/true);
      return;
    case DragKind::kPan:
      interaction_.pointer.drag_kind = DragKind::kNone;
      interaction_.pointer.pan_button = Qt::NoButton;
      setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                                   : Qt::ArrowCursor);
      return;
    case DragKind::kMinimapPan:
    case DragKind::kHudDrag:
    case DragKind::kRightPress:
      interaction_.pointer.drag_kind = DragKind::kNone;
      active_gesture_.emplace<std::monostate>();
      setCursor(Qt::ArrowCursor);
      return;
  }
}

// 由 Esc、失焦或切换画布锁触发：无损恢复拖拽前的几何、路线与选区，
// 且严禁向 QUndoStack 压入任何撤销记录。
void CanvasWidget::CancelActiveDrag() {
  if (interaction_.pointer.drag_kind == DragKind::kNone) return;
  const DragKind kind = interaction_.pointer.drag_kind;
  interaction_.pointer.drag_kind = DragKind::kNone;
  edge_scroll_timer_.stop();
  interaction_.block_drag.active_guides.clear();
  setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                               : Qt::ArrowCursor);

  switch (kind) {
    case DragKind::kNone:
    case DragKind::kPan:
      interaction_.pointer.pan_button = Qt::NoButton;
      if (render_state_.minimap.dirty && !minimap_refresh_timer_.isActive()) {
        update();
      }
      return;
    case DragKind::kMinimapPan:
      if (render_state_.minimap.dirty && !minimap_refresh_timer_.isActive()) {
        update();
      }
      return;
    case DragKind::kHudDrag:
      if (const auto hud = TakeGesture<HudDragSession>()) {
        scene_.visual.hud_has_custom_pos = hud->had_custom_pos;
        scene_.visual.hud_pos = hud->start_pos;
      }
      update();
      return;
    case DragKind::kRightPress:
      return;
    // 未完成的连线/改接手势在外部打断时不能提交，仅清理预览状态。
    case DragKind::kReattachEndpoint:
      ClearReattachPreview();
      return;
    case DragKind::kWiring:
    case DragKind::kDragDanglingEndpoint:
      interaction_.wiring.drag_dangling_id = 0;
      interaction_.wiring.compatible_port_targets.clear();
      interaction_.wiring.wire_src = PinHit{};
      interaction_.wiring.hover_pin = PinHit{};
      interaction_.wiring.hover_branch_target = BranchTargetHit{};
      interaction_.wiring.hover_busbar_target = BusbarAttachTarget{};
      interaction_.wiring.dynamic_plus_block_id = 0;
      update();
      return;
    // 完整恢复框选前的选区与参考对象，再执行校验并向外发出 SelectionChanged。
    case DragKind::kRubberBand:
      if (auto marquee = TakeGesture<MarqueeSession>()) {
        interaction_.selection.blocks = std::move(marquee->base_blocks);
        interaction_.selection.highlighted_conns =
            std::move(marquee->base_conns);
        interaction_.selection.dangling_ids = std::move(marquee->base_dangling);
        interaction_.selection.annotations =
            std::move(marquee->base_annotations);
        interaction_.selection.area_ids = std::move(marquee->base_areas);
        interaction_.selection.selected_area_id = marquee->base_area_id;
        interaction_.selection.reference_kind = marquee->base_ref_kind;
        interaction_.selection.reference_block_id = marquee->base_ref_block_id;
        interaction_.selection.reference_conn_id = marquee->base_ref_conn_id;
        interaction_.selection.has_last_signal_click =
            marquee->base_has_last_sig_click;
        interaction_.selection.last_signal_click_world =
            marquee->base_last_sig_click_world;
        interaction_.selection.last_signal_click_conn_id =
            marquee->base_last_sig_click_conn_id;
      }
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
      if (auto area = TakeGesture<AreaDragSession>()) {
        // 必须先 DetachPages 再移除连接与块，防止复制的子系统子页泄漏成孤儿页。
        if (area->dup_spawned) {
          DetachPages(interaction_.block_drag.pending_dup_cmd);
          for (const auto& c : interaction_.block_drag.pending_dup_cmd.conns) {
            RemoveConnectorIncremental(c.id);
          }
          for (const auto& b : interaction_.block_drag.pending_dup_cmd.blocks) {
            RemoveBlockIncremental(b.id);
          }
          canvas_model_.annotations() =
              interaction_.block_drag.pending_dup_cmd.before_annotations;
          interaction_.block_drag.pending_dup_cmd = EditPayload{};
          interaction_.block_drag.has_pending_dup_cmd = false;
          interaction_.selection.blocks.clear();
          interaction_.selection.selected_area_id = 0;
          RefreshAfterIncrementalEdit();
          return;
        }
        for (CanvasAnnotation& a : canvas_model_.annotations()) {
          if (a.id == area->area_id) {
            a.rect = area->initial_rect;
            continue;
          }
          for (const auto& init_ann : area->ann_initial) {
            if (a.id == init_ann.first) {
              a.rect = init_ann.second;
              break;
            }
          }
        }
        if (!area->block_initial.empty()) {
          std::vector<std::pair<localroute::Id, localroute::Rect>>
              restore_moves;
          const auto& view_blocks = ActiveView().all_blocks();
          for (const auto& kv : area->block_initial) {
            if (view_blocks.count(kv.first)) restore_moves.push_back(kv);
          }
          ApplyBlockMovesDelta(restore_moves);
          RestoreRoutesBatch(area->before_routes);
          if (mode_ == RouteMode::kAsync && async_router_) {
            async_router_->Settle();
          }
        }
      }
      RefreshAfterIncrementalEdit();
      return;
    case DragKind::kLinkAnnotation:
      active_gesture_.emplace<std::monostate>();
      interaction_.pointer.drag_button = Qt::NoButton;
      update();
      return;
    case DragKind::kMoveAnnotation: {
      const auto moved_note = TakeGesture<AnnotationMoveSession>();
      if (!interaction_.block_drag.before_annotations_snapshot.empty()) {
        canvas_model_.annotations() =
            interaction_.block_drag.before_annotations_snapshot;
      } else if (moved_note) {
        for (CanvasAnnotation& a : canvas_model_.annotations()) {
          if (a.id == moved_note->id) {
            a.rect = moved_note->initial_rect;
            break;
          }
        }
      }
      interaction_.block_drag.initial_annotations.clear();
      interaction_.block_drag.before_annotations_snapshot.clear();
      SyncActionBarOverlay();
      update();
      return;
    }
    case DragKind::kMoveLabel:
      FinishLabelDrag(/*commit=*/false);
      return;
    case DragKind::kMoveSubsystemPort:
      CancelSubsystemPortMove();
      return;
    case DragKind::kMoveSegment:
      interaction_.pointer.drag_button = Qt::NoButton;
      RestoreSegmentPreview();
      active_gesture_.emplace<std::monostate>();
      RefreshAfterIncrementalEdit();
      return;
    case DragKind::kMoveVertex:
      CancelVertexDrag();
      RefreshAfterIncrementalEdit();
      return;
    // 缩放回滚必须同步恢复 initial_pins（如母线滑动引脚）后再还原旧路线。
    case DragKind::kResizeBlock: {
      if (const auto rs = TakeGesture<ResizeBlockSession>()) {
        if (mode_ == RouteMode::kSync && sync_router_) {
          (void)sync_router_->UpdateBlockPins(rs->block_id, rs->initial_rect,
                                              rs->initial_pins);
          const auto changed = sync_router_->RerouteAffected({rs->block_id});
          UpdateRouteCacheForIds(changed);
        } else if (mode_ == RouteMode::kAsync && async_router_) {
          (void)async_router_->UpdateBlockPins(rs->block_id, rs->initial_rect,
                                               rs->initial_pins);
          async_router_->Settle();
        }
        RestoreRoutesBatch(rs->before_routes);
      }
      RefreshWorldBounds();
      RefreshAfterIncrementalEdit();
      return;
    }
    case DragKind::kMoveBlocks: {
      interaction_.selection.goto_tear_off_active = false;
      interaction_.selection.goto_tear_off_source_id = 0;
      // 尚未越过 startDragDistance() 阈值，未真正复制图元，仅清理预备态。
      if (interaction_.block_drag.ctrl_dup_armed) {
        interaction_.block_drag.ctrl_dup_armed = false;
        interaction_.block_drag.initial_rects.clear();
        interaction_.block_drag.initial_routes.clear();
        interaction_.block_drag.initial_annotations.clear();
        interaction_.block_drag.before_annotations_snapshot.clear();
        interaction_.block_drag.duplicate = false;
        interaction_.block_drag.dup_prev_selected_blocks.clear();
        update();
        return;
      }
      interaction_.selection.pressed_already_single_selected_block = false;
      interaction_.selection.pressed_single_block_id = 0;
      // 与 Area 复制回滚同理：先 DetachPages 再删连接和块，避免孤儿页泄漏。
      if (interaction_.block_drag.has_pending_dup_cmd) {
        interaction_.block_drag.has_pending_dup_cmd = false;
        DetachPages(interaction_.block_drag.pending_dup_cmd);
        for (const auto& c : interaction_.block_drag.pending_dup_cmd.conns) {
          RemoveConnectorIncremental(c.id);
        }
        for (const auto& b : interaction_.block_drag.pending_dup_cmd.blocks) {
          RemoveBlockIncremental(b.id);
        }
        interaction_.block_drag.pending_dup_cmd = EditPayload{};
        interaction_.block_drag.initial_rects.clear();
        interaction_.block_drag.initial_routes.clear();
        interaction_.block_drag.initial_annotations.clear();
        interaction_.block_drag.before_annotations_snapshot.clear();
        interaction_.block_drag.duplicate = false;
        interaction_.selection.blocks =
            std::move(interaction_.block_drag.dup_prev_selected_blocks);
        interaction_.block_drag.dup_prev_selected_blocks.clear();
        interaction_.selection.highlighted_conns.clear();
        RefreshAfterIncrementalEdit();
        return;
      }
      if (!interaction_.block_drag.before_annotations_snapshot.empty()) {
        canvas_model_.annotations() =
            interaction_.block_drag.before_annotations_snapshot;
      }
      interaction_.block_drag.initial_annotations.clear();
      interaction_.block_drag.before_annotations_snapshot.clear();
      std::vector<std::pair<localroute::Id, localroute::Rect>> restore_moves;
      restore_moves.reserve(interaction_.block_drag.initial_rects.size());
      const auto& view = ActiveView();
      for (const auto& kv : interaction_.block_drag.initial_rects) {
        if (view.all_blocks().count(kv.first)) restore_moves.push_back(kv);
      }
      interaction_.block_drag.initial_rects.clear();
      interaction_.block_drag.split_preview = SplitTargetPreview{};
      interaction_.block_drag.preconnect_preview = PreconnectPreview{};
      // Shift 断线回滚顺序：先还原块位，再恢复信号属性与原连线，
      // 最后删除临时悬空线、还原其余路线并驱动异步收口。
      ApplyBlockMovesDelta(restore_moves);
      for (const auto& visual : interaction_.block_drag.shift_signal_visuals) {
        canvas_model_.EnsureSignal(visual.first) = visual.second;
      }
      for (const localroute::Conn& conn :
           interaction_.block_drag.shift_disconnected_conns) {
        const auto saved = std::find_if(
            interaction_.block_drag.initial_routes.begin(),
            interaction_.block_drag.initial_routes.end(),
            [&](const auto& route) { return route.first == conn.id; });
        AddConnectorIncremental(
            conn, saved == interaction_.block_drag.initial_routes.end()
                      ? nullptr
                      : &saved->second);
      }
      for (const CanvasDanglingSignal& dangling :
           interaction_.block_drag.shift_dangling_signals) {
        canvas_model_.RemoveDanglingSignal(dangling.id);
      }
      RestoreRoutesBatch(interaction_.block_drag.initial_routes);
      if (mode_ == RouteMode::kAsync && async_router_) {
        async_router_->Settle();
      }
      interaction_.block_drag.initial_routes.clear();
      interaction_.block_drag.shift_disconnected_conns.clear();
      interaction_.block_drag.shift_signal_visuals.clear();
      interaction_.block_drag.shift_dangling_signals.clear();
      interaction_.block_drag.shift_disconnect_performed = false;
      interaction_.block_drag.duplicate = false;
      RefreshAfterIncrementalEdit();
      return;
    }
  }
}
