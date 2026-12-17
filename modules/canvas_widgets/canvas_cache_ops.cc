// Route cache maintenance, pin-connection indexing, and latency sampling.
// Keeps cached polylines, net lookups, and P99 routing metrics synchronized.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <QBuffer>
#include <QClipboard>
#include <QDateTime>
#include <QDebug>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QScreen>
#include <QtGlobal>
#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <utility>

#include "canvas/core/interaction_config.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas_geometry;

void CanvasWidget::FillCachedRouteEntry(
    const localroute::Conn& c,
    const std::unordered_map<localroute::Id, localroute::Block>& blocks,
    const std::unordered_map<localroute::Id, localroute::Route>& routes,
    CachedRoute* entry) {
  const auto rit = routes.find(c.id);
  if (rit == routes.end() ||
      rit->second.status == localroute::Status::kPending ||
      rit->second.points.empty()) {
    entry->status = localroute::Status::kPending;
    const auto src_it = blocks.find(c.src);
    const auto dst_it = blocks.find(c.dst);
    if (src_it != blocks.end() && dst_it != blocks.end()) {
      entry->bounds = localroute::Box(PinPos(src_it->second, c.sp),
                                      PinPos(dst_it->second, c.dp));
    } else {
      entry->bounds = localroute::Rect{0.0, 0.0, 0.0, 0.0};
    }
  } else {
    entry->status = rit->second.status;
    entry->bounds = PointsBounds(rit->second.points);
  }
}

void CanvasWidget::AddPinConnectionRef(localroute::Id block_id,
                                       localroute::Id pin_id) {
  connected_pins_by_block_[block_id].push_back(pin_id);
}

void CanvasWidget::RemovePinConnectionRef(localroute::Id block_id,
                                          localroute::Id pin_id) {
  const auto it = connected_pins_by_block_.find(block_id);
  if (it == connected_pins_by_block_.end()) return;
  auto& pins = it->second;
  const auto pit = std::find(pins.begin(), pins.end(), pin_id);
  if (pit != pins.end()) {
    *pit = pins.back();
    pins.pop_back();
  }
  if (pins.empty()) connected_pins_by_block_.erase(it);
}

void CanvasWidget::AddRouteCacheEntry(localroute::Id conn_id) {
  InvalidateConnectionNetCache();
  render_state_.backdrop.Invalidate();
  if (route_cache_index_.count(conn_id)) {
    UpdateRouteCacheForIds({conn_id});
    return;
  }
  const auto& view = ActiveView();
  const auto cit = view.all_conns().find(conn_id);
  if (cit == view.all_conns().end()) return;
  CachedRoute entry;
  entry.id = conn_id;
  entry.src = cit->second.src;
  entry.sp = cit->second.sp;
  entry.dst = cit->second.dst;
  entry.dp = cit->second.dp;
  FillCachedRouteEntry(cit->second, view.all_blocks(), view.all_routes(),
                       &entry);
  AddPinConnectionRef(entry.src, entry.sp);
  AddPinConnectionRef(entry.dst, entry.dp);
  ++status_counts_[static_cast<std::size_t>(entry.status)];
  route_cache_index_.emplace(conn_id, route_cache_.size());
  route_cache_.push_back(entry);
  route_spatial_index_.Upsert(conn_id, entry.bounds);
}

void CanvasWidget::RemoveRouteCacheEntry(localroute::Id conn_id) {
  InvalidateConnectionNetCache();
  render_state_.backdrop.Invalidate();
  const auto it = route_cache_index_.find(conn_id);
  if (it == route_cache_index_.end()) return;
  const std::size_t idx = it->second;
  const CachedRoute removed = route_cache_[idx];
  RemovePinConnectionRef(removed.src, removed.sp);
  RemovePinConnectionRef(removed.dst, removed.dp);
  --status_counts_[static_cast<std::size_t>(removed.status)];
  route_spatial_index_.Remove(conn_id);
  const std::size_t last = route_cache_.size() - 1;
  if (idx != last) {
    route_cache_[idx] = route_cache_[last];
    route_cache_index_[route_cache_[idx].id] = idx;
  }
  route_cache_.pop_back();
  route_cache_index_.erase(it);
}

void CanvasWidget::InvalidateConnectionNetCache() {
  conn_net_ids_dirty_ = true;
}

const std::unordered_map<localroute::Id, std::uint64_t>&
CanvasWidget::CachedConnectionNetIds() const {
  const auto& all_conns = ActiveView().all_conns();
  const std::size_t conn_count = all_conns.size();
  const std::size_t signal_count = canvas_model_.signal_states().size();
  if (conn_net_ids_dirty_ || conn_count != conn_net_ids_conn_count_ ||
      signal_count != conn_net_ids_signal_count_) {
    conn_net_ids_cache_ =
        canvas::core::BuildConnectionNetIds(all_conns, &canvas_model_);
    conn_net_ids_conn_count_ = conn_count;
    conn_net_ids_signal_count_ = signal_count;
    conn_net_ids_dirty_ = false;
  }
  return conn_net_ids_cache_;
}

void CanvasWidget::RebuildRouteCache() {
  InvalidateConnectionNetCache();
  render_state_.backdrop.Invalidate();
  const auto& view = ActiveView();
  const auto& conns = view.all_conns();
  const auto& routes = view.all_routes();
  const auto& blocks = view.all_blocks();

  route_cache_.clear();
  route_cache_.reserve(conns.size());
  route_cache_index_.clear();
  route_cache_index_.reserve(conns.size());
  route_spatial_index_.Clear(256.0);
  route_spatial_index_.Reserve(conns.size());
  connected_pins_by_block_.clear();
  connected_pins_by_block_.reserve(blocks.size());
  status_counts_.fill(0);

  for (const auto& kv : conns) {
    CachedRoute entry;
    entry.id = kv.second.id;
    entry.src = kv.second.src;
    entry.sp = kv.second.sp;
    entry.dst = kv.second.dst;
    entry.dp = kv.second.dp;
    FillCachedRouteEntry(kv.second, blocks, routes, &entry);
    AddPinConnectionRef(entry.src, entry.sp);
    AddPinConnectionRef(entry.dst, entry.dp);
    ++status_counts_[static_cast<std::size_t>(entry.status)];
    route_cache_index_.emplace(kv.second.id, route_cache_.size());
    route_cache_.push_back(entry);
    route_spatial_index_.Upsert(entry.id, entry.bounds);
  }
  InvalidateMinimapCache(false);
}

void CanvasWidget::UpdateRouteCacheForIds(
    const std::vector<localroute::Id>& ids) {
  const auto& view = ActiveView();
  const auto& routes = view.all_routes();
  const auto& conns = view.all_conns();
  const auto& blocks = view.all_blocks();

  for (localroute::Id id : ids) {
    const auto idx_it = route_cache_index_.find(id);
    if (idx_it == route_cache_index_.end()) continue;
    const auto cit = conns.find(id);
    if (cit == conns.end()) continue;
    CachedRoute& entry = route_cache_[idx_it->second];
    --status_counts_[static_cast<std::size_t>(entry.status)];
    FillCachedRouteEntry(cit->second, blocks, routes, &entry);
    ++status_counts_[static_cast<std::size_t>(entry.status)];
    route_spatial_index_.Upsert(id, entry.bounds);
  }
  render_state_.backdrop.InvalidateUnlessOnlyDynamicConns(ids);
}

void CanvasWidget::UpdateRouteBoundsFromBlock(localroute::Id block_id) {
  const auto& view = ActiveView();
  const auto& conns = view.all_conns();
  const auto& blocks = view.all_blocks();
  const auto& routes = view.all_routes();
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto idx_it = route_cache_index_.find(cid);
    if (idx_it == route_cache_index_.end()) continue;
    const auto cit = conns.find(cid);
    if (cit == conns.end()) continue;
    CachedRoute& entry = route_cache_[idx_it->second];
    --status_counts_[static_cast<std::size_t>(entry.status)];
    FillCachedRouteEntry(cit->second, blocks, routes, &entry);
    ++status_counts_[static_cast<std::size_t>(entry.status)];
    route_spatial_index_.Upsert(cid, entry.bounds);
  }
}

void CanvasWidget::RecordRouteSample(double ms) {
  render_state_.metrics.route_samples_ms.push_back(ms);
  if (render_state_.metrics.route_samples_ms.size() > 100)
    render_state_.metrics.route_samples_ms.pop_front();
}

double CanvasWidget::RouteP99Ms() const {
  if (render_state_.metrics.route_samples_ms.empty()) return 0.0;
  std::vector<double> tmp(render_state_.metrics.route_samples_ms.begin(),
                          render_state_.metrics.route_samples_ms.end());
  std::sort(tmp.begin(), tmp.end());
  const std::size_t idx =
      static_cast<std::size_t>(std::ceil(0.99 * tmp.size())) - 1;
  return tmp[std::min(idx, tmp.size() - 1)];
}

void CanvasWidget::UpdateViewportPriority() {
  if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Prioritize(WorldViewportRect(), std::vector<localroute::Id>(
                                                       selected_blocks_.begin(),
                                                       selected_blocks_.end()));
  }
}

void CanvasWidget::OnAsyncTick() {
  if (mode_ != RouteMode::kAsync || !async_router_) return;
  // PendingCount tracks raw solves, not a potentially large nudge tail.
  // Keep the drag budget small and drain background updates at idle speed.
  const std::size_t batch_size =
      drag_kind_ == DragKind::kMoveBlocks ? 128 : 512;
  std::vector<localroute::Id> updated;
  QElapsedTimer timer;
  timer.start();
  std::size_t n = 0;
  if (!SafePollAsync(batch_size, &updated, &n)) {
    emit StatusChanged();
    return;
  }
  const double poll_ms = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  if (n > 0 || !updated.empty()) {
    if (drag_kind_ != DragKind::kMoveBlocks) {
      render_state_.metrics.route_time_ms = poll_ms;
      RecordRouteSample(poll_ms);
    }
    UpdateRouteCacheForIds(updated);
    if (ActiveView().all_conns().size() <=
        interaction_config_.minimap_wire_limit) {
      InvalidateMinimapCache(true);
    }
    update();
    emit StatusChanged();
  }
  if (!async_router_->NeedsPoll() && drag_kind_ != DragKind::kMoveBlocks) {
    async_timer_.stop();
    emit StatusChanged();
  }
}
