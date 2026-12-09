#include "localroute/async_local_router.h"

#include <algorithm>
#include <atomic>
#include <future>
#include <thread>
#include <unordered_set>
#include <utility>

namespace localroute {

AsyncLocalRouter::AsyncLocalRouter(LocalOrthogonalRouter initial)
    : model_(std::move(initial)) {
  LocalOrthogonalRouter snapshot = model_.Clone();
  snapshot.dirty_.clear();
  worker_ = std::thread(
      [this, s = std::move(snapshot)]() mutable { Run(std::move(s)); });
}

AsyncLocalRouter::~AsyncLocalRouter() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stopped_ = true;
  }
  wake_.notify_one();
  worker_.join();
}

void AsyncLocalRouter::Refresh() {
  ++generation_;
  wake_.notify_one();
}

void AsyncLocalRouter::FlushCoalescedEditsLocked() {
  if (edits_.empty()) {
    return;
  }
  PendingOp op;
  op.kind = PendingOp::Kind::kMoveBatch;
  op.moves.reserve(edits_.size());
  for (const auto& kv : edits_) {
    op.moves.push_back(kv);
  }
  pending_ops_.push_back(std::move(op));
  edits_.clear();
}

void AsyncLocalRouter::ClearFullWaveIfIdleLocked() {
  if (pending_.empty()) {
    full_wave_pending_ = false;
  }
}

void AsyncLocalRouter::EraseConnStateLocked(Id cid) {
  pending_.erase(cid);
  gesture_.erase(cid);
  priority_.erase(cid);
  nudged_.erase(cid);
  dirty_for_nudge_.erase(cid);
  dirty_priority_for_nudge_.erase(cid);
}

void AsyncLocalRouter::ClearConnOverrideStateLocked(Id cid) {
  pending_.erase(cid);
  gesture_.erase(cid);
  nudged_.erase(cid);
  dirty_for_nudge_.erase(cid);
  dirty_priority_for_nudge_.erase(cid);
}

void AsyncLocalRouter::EnqueuePendingConnLocked(Id cid) {
  pending_.insert(cid);
  nudged_.erase(cid);
  if (priority_.count(cid)) {
    priority_nudged_ = false;
  }
}

void AsyncLocalRouter::PushSetRouteOpLocked(Id cid, Route route,
                                            bool is_tight) {
  PendingOp op;
  op.kind = PendingOp::Kind::kSetRoute;
  op.id = cid;
  op.route = std::move(route);
  op.is_tight = is_tight;
  pending_ops_.push_back(std::move(op));
}

void AsyncLocalRouter::StartAll() {
  std::set<Id> all;
  for (const auto& entry : model_.conns_) {
    model_.Mark(entry.first);
    all.insert(entry.first);
  }
  model_.dirty_.clear();
  std::lock_guard<std::mutex> lock(mutex_);
  pending_.merge(all);
  if (!pending_.empty()) {
    full_wave_pending_ = true;
  }
  nudged_.clear();
  priority_nudged_ = false;
  dirty_for_nudge_.clear();
  dirty_priority_for_nudge_.clear();
  Refresh();
}

void AsyncLocalRouter::StartDirty() {
  if (model_.dirty_.empty()) {
    return;
  }
  auto affected = std::move(model_.dirty_);
  model_.dirty_.clear();
  std::lock_guard<std::mutex> lock(mutex_);
  for (Id id : affected) {
    if (priority_.count(id)) {
      priority_nudged_ = false;
      break;
    }
  }
  pending_.merge(affected);
  Refresh();
}

void AsyncLocalRouter::AddBlock(Block block) {
  Block copy = block;
  model_.AddBlock(std::move(block));
  auto affected = std::move(model_.dirty_);
  model_.dirty_.clear();
  std::lock_guard<std::mutex> lock(mutex_);
  FlushCoalescedEditsLocked();
  PendingOp op;
  op.kind = PendingOp::Kind::kAddBlock;
  op.id = copy.id;
  op.block = std::move(copy);
  pending_ops_.push_back(std::move(op));
  if (!affected.empty()) {
    for (Id id : affected) {
      nudged_.erase(id);
      if (priority_.count(id)) {
        priority_nudged_ = false;
      }
    }
    pending_.merge(affected);
  }
  Refresh();
}

void AsyncLocalRouter::RemoveBlock(Id id) {
  (void)model_.blocks_.at(id);
  const std::vector<Id> removed_conns = model_.adjacent_conns(id);
  model_.RemoveBlock(id);
  std::lock_guard<std::mutex> lock(mutex_);
  FlushCoalescedEditsLocked();
  PendingOp op;
  op.kind = PendingOp::Kind::kRemoveBlock;
  op.id = id;
  pending_ops_.push_back(std::move(op));
  for (Id cid : removed_conns) {
    EraseConnStateLocked(cid);
  }
  ClearFullWaveIfIdleLocked();
  Refresh();
}

void AsyncLocalRouter::AddConnector(Conn conn) {
  model_.AddConnector(conn);
  model_.MarkConnector(conn.id);
  model_.dirty_.erase(conn.id);
  std::lock_guard<std::mutex> lock(mutex_);
  FlushCoalescedEditsLocked();
  PendingOp op;
  op.kind = PendingOp::Kind::kAddConnector;
  op.id = conn.id;
  op.conn = conn;
  pending_ops_.push_back(std::move(op));
  EnqueuePendingConnLocked(conn.id);
  Refresh();
}

void AsyncLocalRouter::RemoveConnector(Id id) {
  model_.RemoveConnector(id);
  std::lock_guard<std::mutex> lock(mutex_);
  FlushCoalescedEditsLocked();
  PendingOp op;
  op.kind = PendingOp::Kind::kRemoveConnector;
  op.id = id;
  pending_ops_.push_back(std::move(op));
  EraseConnStateLocked(id);
  ClearFullWaveIfIdleLocked();
  Refresh();
}

std::vector<Id> AsyncLocalRouter::UpdateBlockPins(Id block_id, Rect new_rect,
                                                  std::vector<Pin> new_pins) {
  const std::vector<Id> old_adj = model_.adjacent_conns(block_id);
  std::vector<Pin> pins_copy = new_pins;
  std::vector<Id> surviving =
      model_.UpdateBlockPins(block_id, new_rect, std::move(new_pins));
  auto extra_dirty = std::move(model_.dirty_);
  model_.dirty_.clear();

  std::vector<Id> removed_conns;
  for (Id cid : old_adj) {
    if (!model_.conns_.count(cid)) {
      removed_conns.push_back(cid);
    }
  }

  std::lock_guard<std::mutex> lock(mutex_);
  FlushCoalescedEditsLocked();
  PendingOp op;
  op.kind = PendingOp::Kind::kUpdateBlockPins;
  op.id = block_id;
  op.rect = new_rect;
  op.pins = std::move(pins_copy);
  pending_ops_.push_back(std::move(op));

  for (Id cid : removed_conns) {
    EraseConnStateLocked(cid);
  }
  for (Id cid : surviving) {
    EnqueuePendingConnLocked(cid);
  }
  for (Id cid : extra_dirty) {
    EnqueuePendingConnLocked(cid);
  }
  ClearFullWaveIfIdleLocked();
  Refresh();
  return surviving;
}

void AsyncLocalRouter::RestoreRoute(Id conn_id, Route route) {
  model_.RestoreRoute(conn_id, std::move(route));
  Route copy = model_.route(conn_id);
  const bool is_pending = (copy.status == Status::kPending);
  model_.dirty_.erase(conn_id);
  std::lock_guard<std::mutex> lock(mutex_);
  FlushCoalescedEditsLocked();
  ClearConnOverrideStateLocked(conn_id);
  if (is_pending) {
    if (priority_.count(conn_id)) {
      priority_nudged_ = false;
    }
    pending_.insert(conn_id);
  } else {
    ClearFullWaveIfIdleLocked();
  }
  PushSetRouteOpLocked(conn_id, std::move(copy),
                       model_.tight_nudged_conns_.count(conn_id) > 0);
  Refresh();
}

void AsyncLocalRouter::Move(const std::vector<std::pair<Id, Rect>>& moves) {
  if (moves.empty()) {
    return;
  }
  std::set<Id> affected;
  for (const auto& move : moves) {
    const auto adjacent = model_.adjacent_.find(move.first);
    if (adjacent != model_.adjacent_.end()) {
      affected.insert(adjacent->second.begin(), adjacent->second.end());
    }
  }
  Move(moves, std::vector<Id>(affected.begin(), affected.end()));
}

void AsyncLocalRouter::Move(const std::vector<std::pair<Id, Rect>>& moves,
                            const std::vector<Id>& connectors_to_reroute) {
  if (moves.empty()) {
    return;
  }
  model_.MoveBlocksBatch(moves);
  model_.dirty_.clear();
  std::set<Id> affected;
  for (Id cid : connectors_to_reroute) {
    if (model_.conns_.count(cid) != 0) {
      affected.insert(cid);
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& m : moves) {
    edits_[m.first] = m.second;
  }
  gesture_.insert(affected.begin(), affected.end());
  for (Id id : affected) {
    nudged_.erase(id);
    if (priority_.count(id)) {
      priority_nudged_ = false;
    }
  }
  pending_.merge(affected);
  Refresh();
}

void AsyncLocalRouter::ApplyLayoutBatch(
    const std::vector<std::pair<Id, Rect>>& moves,
    const std::vector<std::pair<Id, Route>>& routes) {
  ApplyLayoutBatch(moves, {}, routes);
}

void AsyncLocalRouter::ApplyPinAndMoveBatchToModel(
    const std::vector<std::pair<Id, Rect>>& moves,
    const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates,
    std::vector<std::pair<Id, Rect>>* rect_after_pins_out,
    std::vector<std::pair<Id, std::vector<Pin>>>* live_pin_updates_out,
    std::vector<std::pair<Id, Rect>>* live_moves_out,
    std::vector<Id>* removed_conns_out) {
  std::unordered_map<Id, Rect> move_map;
  move_map.reserve(moves.size());
  for (const auto& m : moves) {
    move_map[m.first] = m.second;
  }

  for (const auto& pu : pin_updates) {
    const auto bit = model_.blocks_.find(pu.first);
    if (bit == model_.blocks_.end()) {
      continue;
    }
    const std::vector<Id> old_adj = model_.adjacent_conns(pu.first);
    const auto mit = move_map.find(pu.first);
    const Rect target_rect =
        (mit != move_map.end()) ? mit->second : bit->second.rect;
    std::vector<Pin> pins_copy = pu.second;
    (void)model_.UpdateBlockPins(pu.first, target_rect, std::move(pins_copy));
    for (Id cid : old_adj) {
      if (!model_.conns_.count(cid)) {
        removed_conns_out->push_back(cid);
      }
    }
    live_pin_updates_out->emplace_back(pu.first, pu.second);
    rect_after_pins_out->emplace_back(pu.first, target_rect);
  }

  live_moves_out->reserve(moves.size());
  for (const auto& m : moves) {
    if (model_.blocks_.count(m.first)) {
      live_moves_out->push_back(m);
    }
  }
  if (!live_moves_out->empty()) {
    model_.MoveBlocksBatch(*live_moves_out);
  }
}

void AsyncLocalRouter::CommitBatchOpsLocked(
    std::vector<std::pair<Id, Rect>>& rect_after_pins,
    std::vector<std::pair<Id, std::vector<Pin>>>& live_pin_updates,
    std::vector<std::pair<Id, Rect>>& live_moves,
    const std::vector<Id>& removed_conns,
    const std::set<Id>& extra_dirty) {
  FlushCoalescedEditsLocked();
  for (std::size_t i = 0; i < live_pin_updates.size(); ++i) {
    PendingOp op;
    op.kind = PendingOp::Kind::kUpdateBlockPins;
    op.id = live_pin_updates[i].first;
    op.rect = rect_after_pins[i].second;
    op.pins = std::move(live_pin_updates[i].second);
    pending_ops_.push_back(std::move(op));
  }
  if (!live_moves.empty()) {
    PendingOp op;
    op.kind = PendingOp::Kind::kMoveBatch;
    op.moves = std::move(live_moves);
    pending_ops_.push_back(std::move(op));
  }
  for (Id cid : removed_conns) {
    EraseConnStateLocked(cid);
  }
  for (Id cid : extra_dirty) {
    if (model_.conns_.count(cid)) {
      EnqueuePendingConnLocked(cid);
    }
  }
}

void AsyncLocalRouter::ApplyLayoutBatch(
    const std::vector<std::pair<Id, Rect>>& moves,
    const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates,
    const std::vector<std::pair<Id, Route>>& routes) {
  std::vector<std::pair<Id, Rect>> rect_after_pins;
  std::vector<std::pair<Id, std::vector<Pin>>> live_pin_updates;
  std::vector<std::pair<Id, Rect>> live_moves;
  std::vector<Id> removed_conns;
  ApplyPinAndMoveBatchToModel(moves, pin_updates, &rect_after_pins,
                              &live_pin_updates, &live_moves, &removed_conns);

  std::vector<std::pair<Id, Route>> restored;
  restored.reserve(routes.size());
  for (const auto& kv : routes) {
    if (!model_.conns_.count(kv.first)) {
      continue;
    }
    model_.RestoreRoute(kv.first, kv.second);
    model_.dirty_.erase(kv.first);
    restored.emplace_back(kv.first, model_.route(kv.first));
  }
  auto extra_dirty = std::move(model_.dirty_);
  model_.dirty_.clear();

  if (live_pin_updates.empty() && live_moves.empty() && restored.empty() &&
      removed_conns.empty() && extra_dirty.empty()) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  CommitBatchOpsLocked(rect_after_pins, live_pin_updates, live_moves,
                       removed_conns, extra_dirty);
  for (auto& kv : restored) {
    const Id cid = kv.first;
    Route& copy = kv.second;
    ClearConnOverrideStateLocked(cid);
    if (copy.status == Status::kPending) {
      if (priority_.count(cid)) {
        priority_nudged_ = false;
      }
      pending_.insert(cid);
    }
    PushSetRouteOpLocked(cid, std::move(copy),
                         model_.tight_nudged_conns_.count(cid) > 0);
  }
  ClearFullWaveIfIdleLocked();
  Refresh();
}

std::vector<Id> AsyncLocalRouter::ApplyLayeredLayoutAndFallback(
    const std::vector<std::pair<Id, Rect>>& moves,
    const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates,
    const std::vector<std::pair<Id, std::vector<Point>>>& layered_routes,
    const std::vector<Id>& fallback_conns, RouteMethod applied_method,
    const std::unordered_map<Id, RouteMethod>* per_conn_methods) {
  std::vector<std::pair<Id, Rect>> rect_after_pins;
  std::vector<std::pair<Id, std::vector<Pin>>> live_pin_updates;
  std::vector<std::pair<Id, Rect>> live_moves;
  std::vector<Id> removed_conns;
  ApplyPinAndMoveBatchToModel(moves, pin_updates, &rect_after_pins,
                              &live_pin_updates, &live_moves, &removed_conns);

  // 1. Validate & publish corridor routes directly on model_ (zero Clone()).
  const std::vector<Id> rejected = model_.ApplyLayeredRoutesBatch(
      layered_routes, applied_method, per_conn_methods);
  std::unordered_set<Id> rejected_set(rejected.begin(), rejected.end());

  std::unordered_set<Id> finalized_set;
  finalized_set.reserve(layered_routes.size() + fallback_conns.size());
  for (const auto& kv : layered_routes) {
    if (model_.conns_.count(kv.first) && !rejected_set.count(kv.first)) {
      finalized_set.insert(kv.first);
    }
  }

  // 2. Fallback routing only on non-layered + rejected connections.
  std::vector<Id> all_fallback;
  all_fallback.reserve(fallback_conns.size() + rejected.size());
  for (Id cid : fallback_conns) {
    if (model_.conns_.count(cid)) {
      all_fallback.push_back(cid);
    }
  }
  for (Id cid : rejected) {
    if (model_.conns_.count(cid)) {
      all_fallback.push_back(cid);
    }
  }
  std::sort(all_fallback.begin(), all_fallback.end());
  all_fallback.erase(std::unique(all_fallback.begin(), all_fallback.end()),
                     all_fallback.end());
  if (!all_fallback.empty()) {
    const std::vector<Id> fb_changed = model_.AutoRouteConnectors(all_fallback);
    finalized_set.insert(all_fallback.begin(), all_fallback.end());
    finalized_set.insert(fb_changed.begin(), fb_changed.end());
  }
  for (Id cid : finalized_set) {
    model_.dirty_.erase(cid);
  }
  auto extra_dirty = std::move(model_.dirty_);
  model_.dirty_.clear();

  std::vector<Id> finalized_ids(finalized_set.begin(), finalized_set.end());
  std::sort(finalized_ids.begin(), finalized_ids.end());

  std::lock_guard<std::mutex> lock(mutex_);
  CommitBatchOpsLocked(rect_after_pins, live_pin_updates, live_moves,
                       removed_conns, extra_dirty);
  for (Id cid : finalized_ids) {
    ClearConnOverrideStateLocked(cid);
    const auto rit = model_.routes_.find(cid);
    if (rit != model_.routes_.end()) {
      PushSetRouteOpLocked(cid, rit->second,
                           model_.tight_nudged_conns_.count(cid) > 0);
    }
  }
  ClearFullWaveIfIdleLocked();
  Refresh();
  return finalized_ids;
}

void AsyncLocalRouter::Prioritize(Rect viewport,
                                  const std::vector<Id>& selection) {
  auto visible = model_.index_.Query(viewport);
  visible.insert(visible.end(), selection.begin(), selection.end());
  std::set<Id> ids;
  for (Id id : visible) {
    const auto it = model_.adjacent_.find(id);
    if (it != model_.adjacent_.end()) {
      ids.insert(it->second.begin(), it->second.end());
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (ids != priority_) {
    bool pending_pri_changed = false;
    for (Id pid : pending_) {
      if ((priority_.count(pid) != 0) != (ids.count(pid) != 0)) {
        pending_pri_changed = true;
        break;
      }
    }
    for (auto it = dirty_priority_for_nudge_.begin();
         it != dirty_priority_for_nudge_.end();) {
      if (ids.count(*it) == 0) {
        it = dirty_priority_for_nudge_.erase(it);
      } else {
        ++it;
      }
    }
    priority_ = std::move(ids);
    if (pending_pri_changed || !dirty_priority_for_nudge_.empty()) {
      priority_nudged_ = false;
    }
    if (pending_pri_changed) {
      Refresh();
    }
  }
}

void AsyncLocalRouter::Settle() {
  if (gesture_.empty()) {
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (model_.cfg_.settle_nudge) {
    for (Id id : gesture_) {
      model_.Mark(id);
      if (priority_.count(id)) {
        priority_nudged_ = false;
      }
    }
    nudged_.insert(gesture_.begin(), gesture_.end());
    pending_.merge(gesture_);
    gesture_.clear();
    model_.dirty_.clear();
    Refresh();
  } else {
    gesture_.clear();
    model_.dirty_.clear();
  }
}

bool AsyncLocalRouter::MoveRouteSegment(Id conn_id, std::size_t seg_index,
                                        double new_coord,
                                        std::vector<Id>* changed_out) {
  std::vector<Id> changed;
  if (!model_.MoveRouteSegment(conn_id, seg_index, new_coord, &changed)) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  FlushCoalescedEditsLocked();
  for (Id cid : changed) {
    ClearConnOverrideStateLocked(cid);
    PushSetRouteOpLocked(cid, model_.route(cid),
                         model_.tight_nudged_conns_.count(cid) > 0);
  }
  ClearFullWaveIfIdleLocked();
  Refresh();
  if (changed_out) {
    *changed_out = std::move(changed);
  }
  return true;
}

std::vector<Id> AsyncLocalRouter::AutoRouteConnectors(
    const std::vector<Id>& conn_ids) {
  const std::vector<Id> changed = model_.AutoRouteConnectors(conn_ids);
  if (changed.empty()) {
    return {};
  }
  std::lock_guard<std::mutex> lock(mutex_);
  FlushCoalescedEditsLocked();
  for (Id cid : changed) {
    ClearConnOverrideStateLocked(cid);
    const auto rit = model_.routes_.find(cid);
    if (rit != model_.routes_.end()) {
      PushSetRouteOpLocked(cid, rit->second,
                           model_.tight_nudged_conns_.count(cid) > 0);
    }
  }
  ClearFullWaveIfIdleLocked();
  Refresh();
  return changed;
}

void AsyncLocalRouter::set_enable_channel_nudging(bool enabled) {
  model_.set_enable_channel_nudging(enabled);
  std::lock_guard<std::mutex> lock(mutex_);
  has_nudging_update_ = true;
  pending_enable_channel_nudging_ = enabled;
  dirty_for_nudge_.clear();
  dirty_priority_for_nudge_.clear();
  Refresh();
}

void AsyncLocalRouter::set_stub_lengths(double pin_stub, double min_dst_stub) {
  model_.set_stub_lengths(pin_stub, min_dst_stub);
  std::lock_guard<std::mutex> lock(mutex_);
  has_stub_update_ = true;
  pending_pin_stub_ = pin_stub;
  pending_min_dst_stub_ = min_dst_stub;
  Refresh();
}

void AsyncLocalRouter::SetEquipotentialNetIds(
    std::unordered_map<Id, std::uint64_t> net_ids) {
  model_.SetEquipotentialNetIds(net_ids);
  std::lock_guard<std::mutex> lock(mutex_);
  has_net_ids_update_ = true;
  pending_equipotential_net_ids_ = std::move(net_ids);
  Refresh();
}

std::size_t AsyncLocalRouter::Poll(std::size_t max_results,
                                   std::vector<Id>* updated_ids) {
  std::deque<std::pair<Id, Route>> batch;
  std::vector<bool> batch_is_pri;
  bool wave_finished = false;
  bool run_full_graph_nudge = false;
  bool priority_wave_finished = false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (failure_) {
      std::exception_ptr ex = std::exchange(failure_, nullptr);
      dirty_for_nudge_.clear();
      dirty_priority_for_nudge_.clear();
      std::rethrow_exception(ex);
    }
    if (ready_generation_ != generation_) {
      return 0;
    }
    batch_is_pri.reserve(std::min(max_results, ready_.size()));
    while (!ready_.empty() && batch.size() < max_results) {
      const Id cid = ready_.front().first;
      pending_.erase(cid);
      nudged_.erase(cid);
      batch_is_pri.push_back(priority_.count(cid) != 0);
      batch.push_back(std::move(ready_.front()));
      ready_.pop_front();
    }
    wave_finished = pending_.empty() && ready_.empty();
    if (wave_finished) {
      run_full_graph_nudge = full_wave_pending_;
      full_wave_pending_ = false;
    }
    if (!wave_finished && !priority_nudged_ && !priority_.empty() &&
        !batch.empty()) {
      bool any_pri_pending = false;
      for (Id pid : priority_) {
        if (pending_.count(pid)) {
          any_pri_pending = true;
          break;
        }
      }
      if (!any_pri_pending) {
        priority_wave_finished = true;
        priority_nudged_ = true;
      }
    }
  }
  wake_.notify_one();
  const std::size_t updated_prefix_size = updated_ids ? updated_ids->size() : 0;
  const bool track_nudge = model_.cfg_.enable_channel_nudging;
  for (std::size_t i = 0; i < batch.size(); ++i) {
    auto& entry = batch[i];
    if (updated_ids) {
      updated_ids->push_back(entry.first);
    }
    if (track_nudge) {
      dirty_for_nudge_.insert(entry.first);
      if (batch_is_pri[i]) {
        dirty_priority_for_nudge_.insert(entry.first);
      }
    }
    model_.Publish(entry.first, std::move(entry.second));
  }
  std::vector<Id> nudged;
  if (wave_finished) {
    if (track_nudge && !dirty_for_nudge_.empty()) {
      const std::vector<Id> seeds(dirty_for_nudge_.begin(),
                                  dirty_for_nudge_.end());
      dirty_for_nudge_.clear();
      dirty_priority_for_nudge_.clear();
      nudged = model_.ApplyChannelNudging(seeds, run_full_graph_nudge);
      if (updated_ids) {
        updated_ids->insert(updated_ids->end(), nudged.begin(), nudged.end());
      }
    } else {
      dirty_for_nudge_.clear();
      dirty_priority_for_nudge_.clear();
    }
  } else if (priority_wave_finished && track_nudge &&
             !dirty_priority_for_nudge_.empty()) {
    const std::vector<Id> pri_seeds(dirty_priority_for_nudge_.begin(),
                                    dirty_priority_for_nudge_.end());
    dirty_priority_for_nudge_.clear();
    nudged = model_.ApplyChannelNudging(pri_seeds, /*full_graph=*/false);
    if (updated_ids) {
      updated_ids->insert(updated_ids->end(), nudged.begin(), nudged.end());
    }
  }
  if (updated_ids && updated_ids->size() > updated_prefix_size + 1) {
    std::unordered_set<Id> seen;
    seen.reserve(updated_ids->size() - updated_prefix_size);
    std::size_t write = updated_prefix_size;
    for (std::size_t i = updated_prefix_size; i < updated_ids->size(); ++i) {
      const Id cid = (*updated_ids)[i];
      if (seen.insert(cid).second) {
        (*updated_ids)[write++] = cid;
      }
    }
    updated_ids->resize(write);
  }
  if (!nudged.empty() || wave_finished) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!nudged.empty()) {
      FlushCoalescedEditsLocked();
      for (Id cid : nudged) {
        const auto rit = model_.routes_.find(cid);
        if (rit != model_.routes_.end()) {
          PushSetRouteOpLocked(cid, rit->second,
                               model_.tight_nudged_conns_.count(cid) > 0);
        }
      }
    }
    if (wave_finished && !pending_ops_.empty()) {
      Refresh();
    }
  }
  return batch.size();
}

std::size_t AsyncLocalRouter::PendingCount() {
  std::lock_guard<std::mutex> lock(mutex_);
  return pending_.size();
}

bool AsyncLocalRouter::NeedsPoll() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (failure_ || !pending_.empty() || !ready_.empty() ||
      ready_generation_ != generation_ || !pending_ops_.empty() ||
      !edits_.empty()) {
    return true;
  }
  if (model_.cfg_.enable_channel_nudging &&
      (!dirty_for_nudge_.empty() || !dirty_priority_for_nudge_.empty())) {
    return true;
  }
  return false;
}

void AsyncLocalRouter::Run(LocalOrthogonalRouter snapshot) {
  try {
    std::size_t version = 0;
    std::unordered_map<Id, Route> prior_routes;
    std::set<Id> discarded_ids;
    for (;;) {
      std::vector<std::pair<Id, bool>> ids;
      std::deque<PendingOp> ops;
      std::vector<Id> revert_ids;
      bool apply_nudging = false;
      bool target_nudging = true;
      bool apply_stubs = false;
      double target_pin_stub = 0.0;
      double target_min_dst_stub = 0.0;
      bool apply_net_ids = false;
      std::unordered_map<Id, std::uint64_t> target_net_ids;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        wake_.wait(lock, [&] { return stopped_ || version != generation_; });
        if (stopped_) {
          return;
        }
        revert_ids.reserve(ready_.size() + discarded_ids.size());
        for (const auto& entry : ready_) {
          revert_ids.push_back(entry.first);
        }
        for (Id id : discarded_ids) {
          revert_ids.push_back(id);
        }
        discarded_ids.clear();
        version = generation_;
        FlushCoalescedEditsLocked();
        ops.swap(pending_ops_);
        if (has_nudging_update_) {
          apply_nudging = true;
          target_nudging = pending_enable_channel_nudging_;
          has_nudging_update_ = false;
        }
        if (has_stub_update_) {
          apply_stubs = true;
          target_pin_stub = pending_pin_stub_;
          target_min_dst_stub = pending_min_dst_stub_;
          has_stub_update_ = false;
        }
        if (has_net_ids_update_) {
          apply_net_ids = true;
          target_net_ids = pending_equipotential_net_ids_;
          has_net_ids_update_ = false;
        }
        for (Id id : priority_) {
          if (pending_.count(id)) {
            ids.emplace_back(id, nudged_.count(id) != 0);
          }
        }
        for (Id id : pending_) {
          if (!priority_.count(id)) {
            ids.emplace_back(id, nudged_.count(id) != 0);
          }
        }
        ready_.clear();
        ready_generation_ = version;
      }
      try {
      for (Id id : revert_ids) {
        const auto pit = prior_routes.find(id);
        if (pit != prior_routes.end() && snapshot.conns_.count(id)) {
          snapshot.Publish(id, std::move(pit->second));
        }
      }
      prior_routes.clear();
      if (apply_nudging) {
        snapshot.set_enable_channel_nudging(target_nudging);
      }
      if (apply_stubs) {
        snapshot.set_stub_lengths(target_pin_stub, target_min_dst_stub);
      }
      if (apply_net_ids) {
        snapshot.SetEquipotentialNetIds(std::move(target_net_ids));
      }
      for (auto& op : ops) {
        switch (op.kind) {
          case PendingOp::Kind::kMoveBatch: {
            std::vector<std::pair<Id, Rect>> live_moves;
            live_moves.reserve(op.moves.size());
            for (const auto& m : op.moves) {
              if (snapshot.blocks_.count(m.first)) {
                live_moves.push_back(m);
              }
            }
            if (!live_moves.empty()) {
              snapshot.MoveBlocksBatch(live_moves);
              snapshot.dirty_.clear();
            }
            break;
          }
          case PendingOp::Kind::kAddBlock:
            snapshot.AddBlock(std::move(op.block));
            snapshot.dirty_.clear();
            break;
          case PendingOp::Kind::kRemoveBlock:
            if (snapshot.blocks_.count(op.id)) {
              snapshot.RemoveBlock(op.id);
            }
            break;
          case PendingOp::Kind::kAddConnector:
            if (snapshot.blocks_.count(op.conn.src) &&
                snapshot.blocks_.count(op.conn.dst) &&
                !snapshot.conns_.count(op.conn.id)) {
              snapshot.AddConnector(op.conn);
            }
            break;
          case PendingOp::Kind::kRemoveConnector:
            if (snapshot.conns_.count(op.id)) {
              snapshot.RemoveConnector(op.id);
            }
            break;
          case PendingOp::Kind::kUpdateBlockPins:
            if (snapshot.blocks_.count(op.id)) {
              snapshot.UpdateBlockPins(op.id, op.rect, std::move(op.pins));
              snapshot.dirty_.clear();
            }
            break;
          case PendingOp::Kind::kSetRoute:
            if (snapshot.conns_.count(op.id)) {
              snapshot.Publish(op.id, std::move(op.route),
                               /*keep_tight=*/op.is_tight);
              if (op.is_tight) {
                snapshot.tight_nudged_conns_.insert(op.id);
              } else {
                snapshot.tight_nudged_conns_.erase(op.id);
              }
            }
            break;
        }
      }
      constexpr std::size_t kChunkSize = 64;
      const std::size_t max_workers = std::min<std::size_t>(
          8u, std::max<std::size_t>(1u, std::thread::hardware_concurrency()));
      if (ids.size() >= kChunkSize && max_workers > 1) {
        for (std::size_t chunk_start = 0; chunk_start < ids.size();) {
          {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait(lock, [&] {
              return stopped_ || version != generation_ || ready_.size() < 128;
            });
            if (stopped_ || version != generation_) {
              break;
            }
          }
          std::vector<std::pair<Id, bool>> chunk;
          chunk.reserve(std::min(kChunkSize, ids.size() - chunk_start));
          while (chunk_start < ids.size() && chunk.size() < kChunkSize) {
            const auto& item = ids[chunk_start++];
            if (!snapshot.conns_.count(item.first)) {
              continue;
            }
            if (!prior_routes.count(item.first)) {
              const auto rit = snapshot.routes_.find(item.first);
              if (rit != snapshot.routes_.end()) {
                prior_routes.emplace(item.first, rit->second);
              } else {
                prior_routes.emplace(item.first, Route{});
              }
            }
            chunk.push_back(item);
          }
          if (chunk.empty()) {
            continue;
          }
          std::vector<Route> solved(chunk.size());
          const std::size_t worker_count = std::min(max_workers, chunk.size());
          if (worker_count > 1) {
            std::atomic<std::size_t> next_idx{0};
            const LocalOrthogonalRouter& const_snap = snapshot;
            auto work = [&] {
              for (;;) {
                const std::size_t idx =
                    next_idx.fetch_add(1, std::memory_order_relaxed);
                if (idx >= chunk.size()) {
                  return;
                }
                const auto& entry = chunk[idx];
                solved[idx] = const_snap.SolveOne(
                    const_snap.conns_.at(entry.first), entry.second);
              }
            };
            std::vector<std::future<void>> workers;
            workers.reserve(worker_count - 1);
            for (std::size_t w = 1; w < worker_count; ++w) {
              workers.push_back(std::async(std::launch::async, work));
            }
            std::exception_ptr first_exc;
            try {
              work();
            } catch (...) {
              first_exc = std::current_exception();
            }
            for (auto& wf : workers) {
              try {
                wf.get();
              } catch (...) {
                if (!first_exc) {
                  first_exc = std::current_exception();
                }
              }
            }
            if (first_exc) {
              std::rethrow_exception(first_exc);
            }
          } else {
            for (std::size_t i = 0; i < chunk.size(); ++i) {
              solved[i] = snapshot.SolveOne(snapshot.conns_.at(chunk[i].first),
                                            chunk[i].second);
            }
          }
          for (std::size_t i = 0; i < chunk.size(); ++i) {
            snapshot.Publish(chunk[i].first, solved[i]);
          }
          std::lock_guard<std::mutex> lock(mutex_);
          if (version == generation_) {
            for (std::size_t i = 0; i < chunk.size(); ++i) {
              ready_.emplace_back(chunk[i].first, std::move(solved[i]));
            }
          } else {
            for (std::size_t i = 0; i < chunk.size(); ++i) {
              discarded_ids.insert(chunk[i].first);
            }
            break;
          }
        }
      } else {
        for (const auto& item : ids) {
          {
            std::unique_lock<std::mutex> lock(mutex_);
            wake_.wait(lock, [&] {
              return stopped_ || version != generation_ || ready_.size() < 128;
            });
            if (stopped_ || version != generation_) {
              break;
            }
          }
          const Id id = item.first;
          if (!snapshot.conns_.count(id)) {
            continue;
          }
          if (!prior_routes.count(id)) {
            const auto rit = snapshot.routes_.find(id);
            if (rit != snapshot.routes_.end()) {
              prior_routes.emplace(id, rit->second);
            } else {
              prior_routes.emplace(id, Route{});
            }
          }
          Route route = snapshot.SolveOne(snapshot.conns_.at(id), item.second);
          snapshot.Publish(id, route);
          std::lock_guard<std::mutex> lock(mutex_);
          if (version == generation_) {
            ready_.emplace_back(id, std::move(route));
          } else {
            discarded_ids.insert(id);
          }
        }
      }
      } catch (...) {
        std::lock_guard<std::mutex> lock(mutex_);
        failure_ = std::current_exception();
        if (version == generation_) {
          pending_.clear();
          ready_.clear();
          nudged_.clear();
          full_wave_pending_ = false;
        }
      }
    }
  } catch (...) {
    std::lock_guard<std::mutex> lock(mutex_);
    failure_ = std::current_exception();
  }
}

}  // namespace localroute
