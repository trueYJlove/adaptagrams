#include "canvas_widget.h"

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

#include "canvas_geometry.h"
#include "interaction_config.h"

using namespace canvas_geometry;

using canvas_widget_detail::MakeDemoConfig;

void CanvasWidget::DeleteSelection() {
  DeleteSelectionInternal(/*generate_dangling_and_healing=*/true);
}

void CanvasWidget::DeleteSelectionInternal(bool generate_dangling_and_healing,
                                           bool prune_busbar_pins) {
  if (GuardCanvasLocked()) return;
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  if (selected_blocks_.empty() && highlighted_conns_.empty() &&
      selected_dangling_ids_.empty() && selected_area_id_ == 0 &&
      selected_area_ids_.empty() && selected_annotations_.empty()) {
    return;
  }
  std::unordered_set<localroute::Id> anns_to_delete = selected_area_ids_;
  if (selected_area_id_ != 0) anns_to_delete.insert(selected_area_id_);
  for (localroute::Id aid : selected_annotations_) {
    anns_to_delete.insert(aid);
  }

  if (!anns_to_delete.empty() && selected_blocks_.empty() &&
      highlighted_conns_.empty() && selected_dangling_ids_.empty()) {
    EditPayload cmd;
    cmd.kind = EditPayload::Kind::kModifyAnnotations;
    cmd.before_annotations = canvas_model_.annotations();
    auto& anns = canvas_model_.annotations();
    anns.erase(std::remove_if(anns.begin(), anns.end(),
                              [&](const CanvasAnnotation& a) {
                                return anns_to_delete.count(a.id) != 0;
                              }),
               anns.end());
    selected_area_id_ = 0;
    selected_area_ids_.clear();
    selected_annotations_.clear();
    cmd.after_annotations = anns;
    PushEditPayload(std::move(cmd), QStringLiteral("Delete Annotation"));
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  const auto& view = ActiveView();
  const std::vector<localroute::Id> to_del_blocks(selected_blocks_.begin(),
                                                  selected_blocks_.end());
  const std::vector<localroute::Id> to_del_conns(highlighted_conns_.begin(),
                                                 highlighted_conns_.end());
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kDeleteItems;
  std::unordered_set<localroute::Id> seen_conns;
  auto record_conn = [&](localroute::Id cid) {
    if (seen_conns.insert(cid).second && view.all_conns().count(cid)) {
      cmd.conns.push_back(view.all_conns().at(cid));
      if (const CanvasSignalState* visual = canvas_model_.FindSignal(cid)) {
        cmd.signal_visuals.emplace_back(cid, *visual);
      }
      if (const auto rit = view.all_routes().find(cid);
          rit != view.all_routes().end()) {
        cmd.before_routes.emplace_back(cid, rit->second);
      }
    }
  };
  for (localroute::Id bid : to_del_blocks) {
    if (!view.all_blocks().count(bid)) continue;
    cmd.blocks.push_back(view.block(bid));
    if (const CanvasBlockState* visual = canvas_model_.FindBlock(bid)) {
      cmd.block_visuals.emplace_back(bid, *visual);
    }
    for (localroute::Id cid : view.adjacent_conns(bid)) record_conn(cid);
  }
  for (localroute::Id cid : to_del_conns) record_conn(cid);

  std::unordered_set<localroute::Id> explicitly_deleted_conns(
      to_del_conns.begin(), to_del_conns.end());
  std::unordered_set<localroute::Id> deleted_blocks(to_del_blocks.begin(),
                                                    to_del_blocks.end());
  canvas_model_.ClearHealingPrompts();
  if (generate_dangling_and_healing) {
    for (const localroute::Conn& conn : cmd.conns) {
      const bool source_deleted = deleted_blocks.count(conn.src) != 0;
      const bool destination_deleted = deleted_blocks.count(conn.dst) != 0;
      if (source_deleted == destination_deleted ||
          explicitly_deleted_conns.count(conn.id)) {
        continue;
      }
      const bool attached_is_source = !source_deleted;
      CanvasDanglingSignal dangling =
          MakeDanglingSignal(conn, attached_is_source, true);
      cmd.dangling_signals.push_back(dangling);
      canvas_model_.AddDanglingSignal(std::move(dangling));
    }
    if (to_del_blocks.size() == 1) {
      CreateHealingPairsForDeletedBlock(to_del_blocks.front(), cmd.conns, &cmd);
    }
  }

  std::vector<localroute::Id> removed_dangling_ids;
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    if (selected_dangling_ids_.count(d.id) ||
        deleted_blocks.count(d.attached_block_id)) {
      cmd.removed_dangling_signals.push_back(d);
      removed_dangling_ids.push_back(d.id);
    }
  }
  for (localroute::Id did : removed_dangling_ids) {
    canvas_model_.RemoveDanglingSignal(did);
  }
  selected_blocks_.clear();
  highlighted_conns_.clear();
  selected_dangling_ids_.clear();
  has_last_signal_click_ = false;
  last_signal_click_conn_id_ = 0;

  ReconcileReferenceSelection();
  if (deleted_blocks.count(focused_block_id_)) focused_block_id_ = 0;
  if (deleted_blocks.count(hover_block_id_)) hover_block_id_ = 0;
  if (hover_pin_.valid && deleted_blocks.count(hover_pin_.block_id)) {
    hover_pin_ = PinHit{};
  }
  if (click_connect_active_ &&
      (deleted_blocks.count(click_connect_src_.block_id) ||
       (click_connect_dangling_id_ != 0 &&
        std::find(removed_dangling_ids.begin(), removed_dangling_ids.end(),
                  click_connect_dangling_id_) != removed_dangling_ids.end()))) {
    CancelPortClickConnect();
  }
  if (seen_conns.count(bp_highlight_conn_id_)) {
    bp_highlight_conn_id_ = 0;
  }
  active_healing_id_ = 0;
  if (trace_state_.active) {
    bool trace_affected = seen_conns.count(trace_state_.anchor_conn) != 0;
    if (!trace_affected) {
      for (localroute::Id bid : deleted_blocks) {
        if (trace_state_.traced_blocks.count(bid)) {
          trace_affected = true;
          break;
        }
      }
    }
    if (!trace_affected) {
      for (localroute::Id cid : seen_conns) {
        if (trace_state_.traced_conns.count(cid) ||
            trace_state_.custom_conns.count(cid) ||
            std::find(trace_state_.candidate_conns.begin(),
                      trace_state_.candidate_conns.end(),
                      cid) != trace_state_.candidate_conns.end()) {
          trace_affected = true;
          break;
        }
      }
    }
    if (trace_affected) {
      ClearSignalTrace();
    }
  }

  std::vector<std::pair<localroute::Id, localroute::Id>> cleanup_nets;
  std::vector<std::pair<localroute::Id, localroute::Id>> busbar_pin_candidates;
  for (const localroute::Conn& c : cmd.conns) {
    cleanup_nets.emplace_back(c.src, c.sp);
    if (prune_busbar_pins) {
      if (deleted_blocks.count(c.src) == 0 && IsBusbarBlock(c.src)) {
        busbar_pin_candidates.emplace_back(c.src, c.sp);
      }
      if (deleted_blocks.count(c.dst) == 0 && IsBusbarBlock(c.dst)) {
        busbar_pin_candidates.emplace_back(c.dst, c.dp);
      }
    }
  }
  if (prune_busbar_pins) {
    for (const CanvasDanglingSignal& d : cmd.removed_dangling_signals) {
      if (!d.is_branch_anchor &&
          deleted_blocks.count(d.attached_block_id) == 0 &&
          IsBusbarBlock(d.attached_block_id)) {
        busbar_pin_candidates.emplace_back(d.attached_block_id,
                                           d.attached_pin_id);
      }
    }
  }

  QElapsedTimer timer;
  timer.start();
  for (localroute::Id bid : to_del_blocks) RemoveBlockIncremental(bid);
  for (localroute::Id cid : to_del_conns) {
    if (ActiveView().all_conns().count(cid)) RemoveConnectorIncremental(cid);
  }
  for (const auto& net : cleanup_nets) {
    CleanupDegenerateSolderJoints(net.first, net.second);
  }
  if (!anns_to_delete.empty()) {
    cmd.before_annotations = canvas_model_.annotations();
    auto& anns = canvas_model_.annotations();
    anns.erase(std::remove_if(anns.begin(), anns.end(),
                              [&](const CanvasAnnotation& a) {
                                return anns_to_delete.count(a.id) != 0;
                              }),
               anns.end());
    selected_area_id_ = 0;
    selected_area_ids_.clear();
    selected_annotations_.clear();
    cmd.after_annotations = anns;
  }
  RefreshViewmarksValidity();
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  const bool deleted_blocks_any = !cmd.blocks.empty();
  const bool has_delete_payload =
      !cmd.blocks.empty() || !cmd.conns.empty() ||
      !cmd.dangling_signals.empty() || !cmd.removed_dangling_signals.empty() ||
      !cmd.before_annotations.empty();
  if (has_delete_payload) {
    if (prune_busbar_pins && !busbar_pin_candidates.empty()) {
      undo_stack_->beginMacro(QStringLiteral("Delete Selection"));
      PushEditPayload(std::move(cmd), QStringLiteral("Delete Selection"));
      PruneOrphanBusbarPins(busbar_pin_candidates, true);
      undo_stack_->endMacro();
    } else {
      PushEditPayload(std::move(cmd), QStringLiteral("Delete Selection"));
    }
  } else if (prune_busbar_pins && !busbar_pin_candidates.empty()) {
    PruneOrphanBusbarPins(busbar_pin_candidates, false);
  }
  RefreshAfterIncrementalEdit();
  if (deleted_blocks_any) {
    emit HierarchyChanged();
  }
}

void CanvasWidget::ClearBlockWires(localroute::Id block_id) {
  if (GuardCanvasLocked()) return;
  const auto& view = ActiveView();
  if (!view.all_blocks().count(block_id)) return;
  const std::vector<localroute::Id> conns = view.adjacent_conns(block_id);
  if (conns.empty()) return;
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kDeleteItems;
  std::vector<std::pair<localroute::Id, localroute::Id>> busbar_pin_candidates;
  for (localroute::Id cid : conns) {
    if (view.all_conns().count(cid)) {
      const auto& c = view.all_conns().at(cid);
      cmd.conns.push_back(c);
      if (IsBusbarBlock(c.src)) busbar_pin_candidates.emplace_back(c.src, c.sp);
      if (IsBusbarBlock(c.dst)) busbar_pin_candidates.emplace_back(c.dst, c.dp);
      if (const CanvasSignalState* visual = canvas_model_.FindSignal(cid)) {
        cmd.signal_visuals.emplace_back(cid, *visual);
      }
      if (const auto rit = view.all_routes().find(cid);
          rit != view.all_routes().end()) {
        cmd.before_routes.emplace_back(cid, rit->second);
      }
    }
  }
  for (localroute::Id cid : conns) highlighted_conns_.erase(cid);
  QElapsedTimer timer;
  timer.start();
  for (localroute::Id cid : conns) RemoveConnectorIncremental(cid);
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  if (!busbar_pin_candidates.empty()) {
    undo_stack_->beginMacro(QStringLiteral("Clear Block Wires"));
    PushEditPayload(std::move(cmd), QStringLiteral("Clear Block Wires"));
    PruneOrphanBusbarPins(busbar_pin_candidates, true);
    undo_stack_->endMacro();
  } else {
    PushEditPayload(std::move(cmd), QStringLiteral("Clear Block Wires"));
  }
  RefreshAfterIncrementalEdit();
}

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
  if (conn_net_ids_dirty_ ||
      conn_count != conn_net_ids_conn_count_ ||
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
  route_samples_ms_.push_back(ms);
  if (route_samples_ms_.size() > 100) route_samples_ms_.pop_front();
}

double CanvasWidget::RouteP99Ms() const {
  if (route_samples_ms_.empty()) return 0.0;
  std::vector<double> tmp(route_samples_ms_.begin(), route_samples_ms_.end());
  std::sort(tmp.begin(), tmp.end());
  const std::size_t idx =
      static_cast<std::size_t>(std::ceil(0.99 * tmp.size())) - 1;
  return tmp[std::min(idx, tmp.size() - 1)];
}

void CanvasWidget::UpdateViewportPriority() {
  if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Prioritize(WorldViewportRect(),
                              std::vector<localroute::Id>(
                                  selected_blocks_.begin(),
                                  selected_blocks_.end()));
  }
}

void CanvasWidget::OnAsyncTick() {
  if (mode_ != RouteMode::kAsync || !async_router_) return;
  const std::size_t batch_size = (drag_kind_ == DragKind::kMoveBlocks ||
                                  async_router_->PendingCount() <= 256)
                                     ? 128
                                     : 512;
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
      route_time_ms_ = poll_ms;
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
