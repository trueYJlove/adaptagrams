#include <QContextMenuEvent>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QFocusEvent>
#include <QKeyEvent>
#include <QMimeData>
#include <QMouseEvent>
#include <QWheelEvent>
#include <algorithm>

#include "canvas_widget.h"

void CanvasWidget::StepSmokeDrag(const std::vector<localroute::Id>& ids,
                                 double dx, double dy) {
  if (ids.empty()) return;
  const auto& view = ActiveView();
  std::vector<std::pair<localroute::Id, localroute::Rect>> before;
  std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
  before.reserve(ids.size());
  moves.reserve(ids.size());
  for (localroute::Id id : ids) {
    const localroute::Rect r = view.block(id).rect;
    before.emplace_back(id, r);
    moves.push_back({id, {r.l + dx, r.t + dy, r.r + dx, r.b + dy}});
  }
  QElapsedTimer timer;
  timer.start();
  ApplyBlockMovesDelta(moves);
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kMoveBlocks;
  cmd.before_rects = std::move(before);
  cmd.after_rects = std::move(moves);
  PushEditPayload(std::move(cmd), QStringLiteral("Smoke Drag"));
  emit StatusChanged();
}

bool CanvasWidget::StepSmokeSegmentDrag(localroute::Id conn_id,
                                        std::size_t seg_index,
                                        double new_coord) {
  QElapsedTimer timer;
  timer.start();
  bool ok = false;
  std::vector<localroute::Id> changed;
  if (mode_ == RouteMode::kSync && sync_router_) {
    ok =
        sync_router_->MoveRouteSegment(conn_id, seg_index, new_coord, &changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    ok = async_router_->MoveRouteSegment(conn_id, seg_index, new_coord,
                                         &changed);
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  if (ok) {
    UpdateRouteCacheForIds(
        changed.empty() ? std::vector<localroute::Id>{conn_id} : changed);
    update();
    emit StatusChanged();
  }
  return ok;
}

std::vector<localroute::Id> CanvasWidget::StepSmokeAutoRoute(
    const std::vector<localroute::Id>& conn_ids) {
  QElapsedTimer timer;
  timer.start();
  std::vector<localroute::Id> changed;
  if (mode_ == RouteMode::kSync && sync_router_) {
    changed = sync_router_->AutoRouteConnectors(conn_ids);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    changed = async_router_->AutoRouteConnectors(conn_ids);
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  UpdateRouteCacheForIds(changed);
  update();
  emit StatusChanged();
  return changed;
}

double CanvasWidget::StepSmokeUndo(bool* ok_out) {
  QElapsedTimer timer;
  timer.start();
  const bool ok = Undo();
  const double ms = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  if (ok_out) *ok_out = ok;
  return ms;
}

double CanvasWidget::StepSmokeRedo(bool* ok_out) {
  QElapsedTimer timer;
  timer.start();
  const bool ok = Redo();
  const double ms = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  if (ok_out) *ok_out = ok;
  return ms;
}

void CanvasWidget::StepSmokeSelectBlocks(
    const std::vector<localroute::Id>& ids) {
  ClearAllSelectionSets();
  const auto& view = ActiveView();
  for (localroute::Id id : ids) {
    if (view.all_blocks().count(id)) {
      selected_blocks_.insert(id);
      if (reference_kind_ == ReferenceSelectionKind::kNone) {
        SetReferenceBlock(id);
      }
    }
  }
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit SelectionChanged();
}

void CanvasWidget::StepSmokeSelectConns(
    const std::vector<localroute::Id>& ids) {
  ClearAllSelectionSets();
  const auto& view = ActiveView();
  for (localroute::Id id : ids) {
    if (view.all_conns().count(id)) {
      highlighted_conns_.insert(id);
      if (reference_kind_ == ReferenceSelectionKind::kNone) {
        SetReferenceConn(id);
      }
    }
  }
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit SelectionChanged();
}

void CanvasWidget::StepSmokeSetZoomKeepingCenter(double target_zoom) {
  pending_initial_center_ = false;
  CancelCameraAnimation();
  const double clamped = std::clamp(target_zoom,
                                    interaction_config_.minimum_zoom,
                                    interaction_config_.maximum_zoom);
  const QPointF anchor(width() * 0.5, height() * 0.5);
  const double safe_cur = std::max(zoom_, 1e-6);
  ZoomAt(anchor, clamped / safe_cur);
}

void CanvasWidget::StepSmokeMousePress(QPointF world_pos,
                                       Qt::MouseButton button,
                                       Qt::KeyboardModifiers mods) {
  const QPointF screen_pos = WorldToScreen(world_pos);
  smoke_pressed_buttons_ |= button;
  QMouseEvent ev(QEvent::MouseButtonPress, screen_pos, button,
                 smoke_pressed_buttons_, mods);
  mousePressEvent(&ev);
}

void CanvasWidget::StepSmokeMouseMove(QPointF world_pos,
                                      Qt::KeyboardModifiers mods) {
  const QPointF screen_pos = WorldToScreen(world_pos);
  QMouseEvent ev(QEvent::MouseMove, screen_pos, Qt::NoButton,
                 smoke_pressed_buttons_, mods);
  mouseMoveEvent(&ev);
}

void CanvasWidget::StepSmokeMouseRelease(QPointF world_pos,
                                         Qt::MouseButton button,
                                         Qt::KeyboardModifiers mods) {
  const QPointF screen_pos = WorldToScreen(world_pos);
  smoke_pressed_buttons_ &= ~button;
  QMouseEvent ev(QEvent::MouseButtonRelease, screen_pos, button,
                 smoke_pressed_buttons_, mods);
  mouseReleaseEvent(&ev);
}

void CanvasWidget::StepSmokeKeyPress(int key, Qt::KeyboardModifiers mods) {
  QKeyEvent ev(QEvent::KeyPress, key, mods);
  keyPressEvent(&ev);
}

void CanvasWidget::StepSmokeKeyRelease(int key, Qt::KeyboardModifiers mods) {
  QKeyEvent ev(QEvent::KeyRelease, key, mods);
  keyReleaseEvent(&ev);
}

void CanvasWidget::StepSmokeWheel(QPointF screen_pos, int vertical_delta,
                                  Qt::KeyboardModifiers mods) {
  const QPoint global_pos = mapToGlobal(screen_pos.toPoint());
  QWheelEvent ev(screen_pos, global_pos, QPoint(), QPoint(0, vertical_delta),
                 Qt::NoButton, mods, Qt::NoScrollPhase, false);
  wheelEvent(&ev);
}

void CanvasWidget::StepSmokeEdgeScrollTick() { OnEdgeScrollTick(); }

void CanvasWidget::StepSmokeDoubleClick(QPointF world_pos,
                                        Qt::KeyboardModifiers mods) {
  const QPointF screen_pos = WorldToScreen(world_pos);
  QMouseEvent ev(QEvent::MouseButtonDblClick, screen_pos, Qt::LeftButton,
                 Qt::LeftButton, mods);
  mouseDoubleClickEvent(&ev);
}

bool CanvasWidget::StepSmokeDropMime(QPointF world_pos, const QMimeData* mime) {
  const QPoint drop_pt = WorldToScreen(world_pos).toPoint();
  QDragEnterEvent enter_ev(drop_pt, Qt::CopyAction, mime, Qt::LeftButton,
                           Qt::NoModifier);
  dragEnterEvent(&enter_ev);
  if (!enter_ev.isAccepted()) {
    return false;
  }
  QDropEvent drop_ev(drop_pt, Qt::CopyAction, mime, Qt::LeftButton,
                     Qt::NoModifier);
  dropEvent(&drop_ev);
  return drop_ev.isAccepted();
}

QPointF CanvasWidget::StepSmokeScreenToWorld(QPointF screen_pos) const {
  return ScreenToWorld(screen_pos);
}

void CanvasWidget::StepSmokeFocusOut() {
  QFocusEvent ev(QEvent::FocusOut);
  focusOutEvent(&ev);
  smoke_pressed_buttons_ = Qt::NoButton;
}

void CanvasWidget::StepSmokeContextMenu(QPointF world_pos) {
  const QPoint screen_pt = WorldToScreen(world_pos).toPoint();
  QContextMenuEvent ev(QContextMenuEvent::Mouse, screen_pt,
                       mapToGlobal(screen_pt));
  contextMenuEvent(&ev);
  if (drag_kind_ == DragKind::kNone) {
    smoke_pressed_buttons_ = Qt::NoButton;
  }
}

void CanvasWidget::StepSmokeActionBarCommand(const QString& action_id) {
  HandleActionBarCommand(action_id, QPoint());
}

bool CanvasWidget::StepSmokeHitTestWire(QPointF world_pos,
                                        localroute::Id* out_conn_id) const {
  return HitTestWire(WorldToScreen(world_pos), out_conn_id);
}

localroute::Rect CanvasWidget::StepSmokeCachedRouteBounds(
    localroute::Id conn_id) const {
  const auto it = route_cache_index_.find(conn_id);
  if (it == route_cache_index_.end() || it->second >= route_cache_.size()) {
    return {0, 0, 0, 0};
  }
  return route_cache_[it->second].bounds;
}

bool CanvasWidget::StepSmokeHealFirst() {
  if (canvas_model_.healing_pairs().empty()) return false;
  return HealSignalPair(canvas_model_.healing_pairs().front().id);
}

void CanvasWidget::StepSmokeStartFormatPainter(localroute::Id source_block_id) {
  StartFormatPainter(source_block_id);
}

void CanvasWidget::StepSmokeStartTrace(localroute::Id conn_id, bool to_source) {
  StartSignalTrace(conn_id, to_source);
}

std::size_t CanvasWidget::StepSmokeAreaCount() const {
  std::size_t cnt = 0;
  for (const CanvasAnnotation& a : canvas_model_.annotations()) {
    if (a.kind == CanvasAnnotationKind::kArea) ++cnt;
  }
  return cnt;
}

void CanvasWidget::StepSmokeTriggerHoverNameTimeout() {
  hover_name_timer_.stop();
  if (drag_kind_ == DragKind::kNone && hover_block_id_ != 0) {
    hover_name_revealed_block_id_ = hover_block_id_;
    update();
  }
}
