// Friend-peer helper implementations for driving CanvasWidget in UI tests.
// Translates smoke-test actions into synthetic mouse, key, and zoom operations.
// See docs/guide/15_testing_and_benchmarks.md

#include "canvas_test_peer.h"

#include <QContextMenuEvent>
#include <QDragEnterEvent>
#include <QDropEvent>
#include <QElapsedTimer>
#include <QFocusEvent>
#include <QKeyEvent>
#include <QMimeData>
#include <QMouseEvent>
#include <QWheelEvent>
#include <algorithm>

using namespace canvas::core;

void CanvasTestPeer::StepSmokeDrag(CanvasWidget* w,
                                   const std::vector<localroute::Id>& ids,
                                   double dx, double dy) {
  if (ids.empty()) return;
  const auto& view = w->ActiveView();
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
  w->ApplyBlockMovesDelta(moves);
  w->render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  w->RecordRouteSample(w->render_state_.metrics.route_time_ms);

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kMoveBlocks;
  cmd.before_rects = std::move(before);
  cmd.after_rects = std::move(moves);
  w->PushEditPayload(std::move(cmd), QStringLiteral("Smoke Drag"));
  emit w->StatusChanged();
}

bool CanvasTestPeer::StepSmokeSegmentDrag(CanvasWidget* w,
                                          localroute::Id conn_id,
                                          std::size_t seg_index,
                                          double new_coord) {
  QElapsedTimer timer;
  timer.start();
  bool ok = false;
  std::vector<localroute::Id> changed;
  if (w->mode_ == CanvasWidget::RouteMode::kSync && w->sync_router_) {
    ok = w->sync_router_->MoveRouteSegment(conn_id, seg_index, new_coord,
                                           &changed);
  } else if (w->mode_ == CanvasWidget::RouteMode::kAsync && w->async_router_) {
    ok = w->async_router_->MoveRouteSegment(conn_id, seg_index, new_coord,
                                            &changed);
  }
  w->render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  w->RecordRouteSample(w->render_state_.metrics.route_time_ms);
  if (ok) {
    w->UpdateRouteCacheForIds(
        changed.empty() ? std::vector<localroute::Id>{conn_id} : changed);
    w->update();
    emit w->StatusChanged();
  }
  return ok;
}

std::vector<localroute::Id> CanvasTestPeer::StepSmokeAutoRoute(
    CanvasWidget* w, const std::vector<localroute::Id>& conn_ids) {
  QElapsedTimer timer;
  timer.start();
  std::vector<localroute::Id> changed;
  if (w->mode_ == CanvasWidget::RouteMode::kSync && w->sync_router_) {
    changed = w->sync_router_->AutoRouteConnectors(conn_ids);
  } else if (w->mode_ == CanvasWidget::RouteMode::kAsync && w->async_router_) {
    changed = w->async_router_->AutoRouteConnectors(conn_ids);
  }
  w->render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  w->RecordRouteSample(w->render_state_.metrics.route_time_ms);
  w->UpdateRouteCacheForIds(changed);
  w->update();
  emit w->StatusChanged();
  return changed;
}

double CanvasTestPeer::StepSmokeUndo(CanvasWidget* w, bool* ok_out) {
  QElapsedTimer timer;
  timer.start();
  const bool ok = w->Undo();
  const double ms = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  if (ok_out) *ok_out = ok;
  return ms;
}

double CanvasTestPeer::StepSmokeRedo(CanvasWidget* w, bool* ok_out) {
  QElapsedTimer timer;
  timer.start();
  const bool ok = w->Redo();
  const double ms = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  if (ok_out) *ok_out = ok;
  return ms;
}

void CanvasTestPeer::StepSmokeSelectBlocks(
    CanvasWidget* w, const std::vector<localroute::Id>& ids) {
  w->ClearAllSelectionSets();
  const auto& view = w->ActiveView();
  for (localroute::Id id : ids) {
    if (view.all_blocks().count(id)) {
      w->interaction_.selection.blocks.insert(id);
      if (w->interaction_.selection.reference_kind ==
          CanvasWidget::ReferenceSelectionKind::kNone) {
        w->SetReferenceBlock(id);
      }
    }
  }
  w->UpdateViewportPriority();
  w->SyncActionBarOverlay();
  w->update();
  emit w->SelectionChanged();
}

void CanvasTestPeer::StepSmokeSelectConns(
    CanvasWidget* w, const std::vector<localroute::Id>& ids) {
  w->ClearAllSelectionSets();
  const auto& view = w->ActiveView();
  for (localroute::Id id : ids) {
    if (view.all_conns().count(id)) {
      w->interaction_.selection.highlighted_conns.insert(id);
      if (w->interaction_.selection.reference_kind ==
          CanvasWidget::ReferenceSelectionKind::kNone) {
        w->SetReferenceConn(id);
      }
    }
  }
  w->UpdateViewportPriority();
  w->SyncActionBarOverlay();
  w->update();
  emit w->SelectionChanged();
}

void CanvasTestPeer::StepSmokeSetZoomKeepingCenter(CanvasWidget* w,
                                                   double target_zoom) {
  w->pending_initial_center_ = false;
  w->CancelCameraAnimation();
  const double clamped =
      std::clamp(target_zoom, w->interaction_config_.minimum_zoom,
                 w->interaction_config_.maximum_zoom);
  const QPointF anchor(w->width() * 0.5, w->height() * 0.5);
  const double safe_cur = std::max(w->zoom_, 1e-6);
  w->ZoomAt(anchor, clamped / safe_cur);
}

void CanvasTestPeer::StepSmokeMousePress(CanvasWidget* w, QPointF world_pos,
                                         Qt::MouseButton button,
                                         Qt::KeyboardModifiers mods) {
  const QPointF screen_pos = w->WorldToScreen(world_pos);
  w->interaction_.pointer.tracked_mouse_buttons |= button;
  QMouseEvent ev(QEvent::MouseButtonPress, screen_pos, button,
                 w->interaction_.pointer.tracked_mouse_buttons, mods);
  w->mousePressEvent(&ev);
}

void CanvasTestPeer::StepSmokeMouseMove(CanvasWidget* w, QPointF world_pos,
                                        Qt::KeyboardModifiers mods) {
  const QPointF screen_pos = w->WorldToScreen(world_pos);
  QMouseEvent ev(QEvent::MouseMove, screen_pos, Qt::NoButton,
                 w->interaction_.pointer.tracked_mouse_buttons, mods);
  w->mouseMoveEvent(&ev);
}

void CanvasTestPeer::StepSmokeMouseRelease(CanvasWidget* w, QPointF world_pos,
                                           Qt::MouseButton button,
                                           Qt::KeyboardModifiers mods) {
  const QPointF screen_pos = w->WorldToScreen(world_pos);
  w->interaction_.pointer.tracked_mouse_buttons &= ~button;
  QMouseEvent ev(QEvent::MouseButtonRelease, screen_pos, button,
                 w->interaction_.pointer.tracked_mouse_buttons, mods);
  w->mouseReleaseEvent(&ev);
}

void CanvasTestPeer::StepSmokeKeyPress(CanvasWidget* w, int key,
                                       Qt::KeyboardModifiers mods) {
  QKeyEvent ev(QEvent::KeyPress, key, mods);
  w->keyPressEvent(&ev);
}

void CanvasTestPeer::StepSmokeKeyRelease(CanvasWidget* w, int key,
                                         Qt::KeyboardModifiers mods) {
  QKeyEvent ev(QEvent::KeyRelease, key, mods);
  w->keyReleaseEvent(&ev);
}

void CanvasTestPeer::StepSmokeWheel(CanvasWidget* w, QPointF screen_pos,
                                    int vertical_delta,
                                    Qt::KeyboardModifiers mods) {
  const QPoint global_pos = w->mapToGlobal(screen_pos.toPoint());
  QWheelEvent ev(screen_pos, global_pos, QPoint(), QPoint(0, vertical_delta),
                 Qt::NoButton, mods, Qt::NoScrollPhase, false);
  w->wheelEvent(&ev);
}

void CanvasTestPeer::StepSmokeEdgeScrollTick(CanvasWidget* w) {
  w->OnEdgeScrollTick();
}

void CanvasTestPeer::StepSmokeDoubleClick(CanvasWidget* w, QPointF world_pos,
                                          Qt::KeyboardModifiers mods) {
  const QPointF screen_pos = w->WorldToScreen(world_pos);
  QMouseEvent ev(QEvent::MouseButtonDblClick, screen_pos, Qt::LeftButton,
                 Qt::LeftButton, mods);
  w->mouseDoubleClickEvent(&ev);
}

bool CanvasTestPeer::StepSmokeDropMime(CanvasWidget* w, QPointF world_pos,
                                       const QMimeData* mime) {
  const QPoint drop_pt = w->WorldToScreen(world_pos).toPoint();
  QDragEnterEvent enter_ev(drop_pt, Qt::CopyAction, mime, Qt::LeftButton,
                           Qt::NoModifier);
  w->dragEnterEvent(&enter_ev);
  if (!enter_ev.isAccepted()) {
    return false;
  }
  QDropEvent drop_ev(drop_pt, Qt::CopyAction, mime, Qt::LeftButton,
                     Qt::NoModifier);
  w->dropEvent(&drop_ev);
  return drop_ev.isAccepted();
}

QPointF CanvasTestPeer::StepSmokeScreenToWorld(const CanvasWidget* w,
                                               QPointF screen_pos) {
  return w->ScreenToWorld(screen_pos);
}

void CanvasTestPeer::StepSmokeFocusOut(CanvasWidget* w) {
  QFocusEvent ev(QEvent::FocusOut);
  w->focusOutEvent(&ev);
  w->interaction_.pointer.tracked_mouse_buttons = Qt::NoButton;
}

void CanvasTestPeer::StepSmokeContextMenu(CanvasWidget* w, QPointF world_pos) {
  const QPoint screen_pt = w->WorldToScreen(world_pos).toPoint();
  QContextMenuEvent ev(QContextMenuEvent::Mouse, screen_pt,
                       w->mapToGlobal(screen_pt));
  w->contextMenuEvent(&ev);
  if (w->interaction_.pointer.drag_kind == CanvasWidget::DragKind::kNone) {
    w->interaction_.pointer.tracked_mouse_buttons = Qt::NoButton;
  }
}

void CanvasTestPeer::StepSmokeActionBarCommand(CanvasWidget* w,
                                               const QString& action_id) {
  w->HandleActionBarCommand(action_id, QPoint());
}

bool CanvasTestPeer::StepSmokeHitTestWire(const CanvasWidget* w,
                                          QPointF world_pos,
                                          localroute::Id* out_conn_id) {
  return w->HitTestWire(w->WorldToScreen(world_pos), out_conn_id);
}

localroute::Rect CanvasTestPeer::StepSmokeCachedRouteBounds(
    const CanvasWidget* w, localroute::Id conn_id) {
  const auto it = w->scene_.routing.route_cache_index.find(conn_id);
  if (it == w->scene_.routing.route_cache_index.end() ||
      it->second >= w->scene_.routing.route_cache.size()) {
    return {0, 0, 0, 0};
  }
  return w->scene_.routing.route_cache[it->second].bounds;
}

bool CanvasTestPeer::StepSmokeHealFirst(CanvasWidget* w) {
  if (w->canvas_model_.healing_pairs().empty()) return false;
  return w->HealSignalPair(w->canvas_model_.healing_pairs().front().id);
}

void CanvasTestPeer::StepSmokeStartFormatPainter(
    CanvasWidget* w, localroute::Id source_block_id) {
  w->StartFormatPainter(source_block_id);
}

void CanvasTestPeer::StepSmokeStartTrace(CanvasWidget* w,
                                         localroute::Id conn_id,
                                         bool to_source) {
  w->StartSignalTrace(conn_id, to_source);
}

std::size_t CanvasTestPeer::StepSmokeAreaCount(const CanvasWidget* w) {
  std::size_t cnt = 0;
  for (const CanvasAnnotation& a : w->canvas_model_.annotations()) {
    if (a.kind == CanvasAnnotationKind::kArea) ++cnt;
  }
  return cnt;
}

void CanvasTestPeer::StepSmokeTriggerHoverNameTimeout(CanvasWidget* w) {
  w->hover_name_timer_.stop();
  if (w->interaction_.pointer.drag_kind == CanvasWidget::DragKind::kNone &&
      w->interaction_.selection.hover_block_id != 0) {
    w->interaction_.selection.hover_name_revealed_block_id =
        w->interaction_.selection.hover_block_id;
    w->update();
  }
}
