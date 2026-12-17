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
  scene_.routing.connected_pins_by_block[block_id].push_back(pin_id);
}

void CanvasWidget::RemovePinConnectionRef(localroute::Id block_id,
                                          localroute::Id pin_id) {
  const auto it = scene_.routing.connected_pins_by_block.find(block_id);
  if (it == scene_.routing.connected_pins_by_block.end()) return;
  auto& pins = it->second;
  const auto pit = std::find(pins.begin(), pins.end(), pin_id);
  if (pit != pins.end()) {
    *pit = pins.back();
    pins.pop_back();
  }
  if (pins.empty()) scene_.routing.connected_pins_by_block.erase(it);
}

void CanvasWidget::AddRouteCacheEntry(localroute::Id conn_id) {
  InvalidateConnectionNetCache();
  render_state_.backdrop.Invalidate();
  if (scene_.routing.route_cache_index.count(conn_id)) {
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
  ++scene_.routing.status_counts[static_cast<std::size_t>(entry.status)];
  scene_.routing.route_cache_index.emplace(conn_id,
                                           scene_.routing.route_cache.size());
  scene_.routing.route_cache.push_back(entry);
  scene_.routing.route_spatial_index.Upsert(conn_id, entry.bounds);
}

void CanvasWidget::RemoveRouteCacheEntry(localroute::Id conn_id) {
  InvalidateConnectionNetCache();
  render_state_.backdrop.Invalidate();
  const auto it = scene_.routing.route_cache_index.find(conn_id);
  if (it == scene_.routing.route_cache_index.end()) return;
  const std::size_t idx = it->second;
  const CachedRoute removed = scene_.routing.route_cache[idx];
  RemovePinConnectionRef(removed.src, removed.sp);
  RemovePinConnectionRef(removed.dst, removed.dp);
  --scene_.routing.status_counts[static_cast<std::size_t>(removed.status)];
  scene_.routing.route_spatial_index.Remove(conn_id);
  const std::size_t last = scene_.routing.route_cache.size() - 1;
  if (idx != last) {
    scene_.routing.route_cache[idx] = scene_.routing.route_cache[last];
    scene_.routing.route_cache_index[scene_.routing.route_cache[idx].id] = idx;
  }
  scene_.routing.route_cache.pop_back();
  scene_.routing.route_cache_index.erase(it);
}

void CanvasWidget::InvalidateConnectionNetCache() {
  scene_.routing.conn_net_ids_dirty = true;
}

const std::unordered_map<localroute::Id, std::uint64_t>&
CanvasWidget::CachedConnectionNetIds() const {
  const auto& all_conns = ActiveView().all_conns();
  const std::size_t conn_count = all_conns.size();
  const std::size_t signal_count = canvas_model_.signal_states().size();
  if (scene_.routing.conn_net_ids_dirty ||
      conn_count != scene_.routing.conn_net_ids_conn_count ||
      signal_count != scene_.routing.conn_net_ids_signal_count) {
    scene_.routing.conn_net_ids_cache =
        canvas::core::BuildConnectionNetIds(all_conns, &canvas_model_);
    scene_.routing.conn_net_ids_conn_count = conn_count;
    scene_.routing.conn_net_ids_signal_count = signal_count;
    scene_.routing.conn_net_ids_dirty = false;
  }
  return scene_.routing.conn_net_ids_cache;
}

void CanvasWidget::RebuildRouteCache() {
  InvalidateConnectionNetCache();
  render_state_.backdrop.Invalidate();
  const auto& view = ActiveView();
  const auto& conns = view.all_conns();
  const auto& routes = view.all_routes();
  const auto& blocks = view.all_blocks();

  scene_.routing.route_cache.clear();
  scene_.routing.route_cache.reserve(conns.size());
  scene_.routing.route_cache_index.clear();
  scene_.routing.route_cache_index.reserve(conns.size());
  scene_.routing.route_spatial_index.Clear(256.0);
  scene_.routing.route_spatial_index.Reserve(conns.size());
  scene_.routing.connected_pins_by_block.clear();
  scene_.routing.connected_pins_by_block.reserve(blocks.size());
  scene_.routing.status_counts.fill(0);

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
    ++scene_.routing.status_counts[static_cast<std::size_t>(entry.status)];
    scene_.routing.route_cache_index.emplace(kv.second.id,
                                             scene_.routing.route_cache.size());
    scene_.routing.route_cache.push_back(entry);
    scene_.routing.route_spatial_index.Upsert(entry.id, entry.bounds);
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
    const auto idx_it = scene_.routing.route_cache_index.find(id);
    if (idx_it == scene_.routing.route_cache_index.end()) continue;
    const auto cit = conns.find(id);
    if (cit == conns.end()) continue;
    CachedRoute& entry = scene_.routing.route_cache[idx_it->second];
    --scene_.routing.status_counts[static_cast<std::size_t>(entry.status)];
    FillCachedRouteEntry(cit->second, blocks, routes, &entry);
    ++scene_.routing.status_counts[static_cast<std::size_t>(entry.status)];
    scene_.routing.route_spatial_index.Upsert(id, entry.bounds);
  }
  render_state_.backdrop.InvalidateUnlessOnlyDynamicConns(ids);
}

void CanvasWidget::UpdateRouteBoundsFromBlock(localroute::Id block_id) {
  const auto& view = ActiveView();
  const auto& conns = view.all_conns();
  const auto& blocks = view.all_blocks();
  const auto& routes = view.all_routes();
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto idx_it = scene_.routing.route_cache_index.find(cid);
    if (idx_it == scene_.routing.route_cache_index.end()) continue;
    const auto cit = conns.find(cid);
    if (cit == conns.end()) continue;
    CachedRoute& entry = scene_.routing.route_cache[idx_it->second];
    --scene_.routing.status_counts[static_cast<std::size_t>(entry.status)];
    FillCachedRouteEntry(cit->second, blocks, routes, &entry);
    ++scene_.routing.status_counts[static_cast<std::size_t>(entry.status)];
    scene_.routing.route_spatial_index.Upsert(cid, entry.bounds);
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
    async_router_->Prioritize(
        WorldViewportRect(),
        std::vector<localroute::Id>(interaction_.selection.blocks.begin(),
                                    interaction_.selection.blocks.end()));
  }
}

void CanvasWidget::OnAsyncTick() {
  if (mode_ != RouteMode::kAsync || !async_router_) return;
  // PendingCount tracks raw solves, not a potentially large nudge tail.
  // Keep the drag budget small and drain background updates at idle speed.
  const std::size_t batch_size =
      interaction_.pointer.drag_kind == DragKind::kMoveBlocks ? 128 : 512;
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
    if (interaction_.pointer.drag_kind != DragKind::kMoveBlocks) {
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
  if (!async_router_->NeedsPoll() &&
      interaction_.pointer.drag_kind != DragKind::kMoveBlocks) {
    async_timer_.stop();
    emit StatusChanged();
  }
}
