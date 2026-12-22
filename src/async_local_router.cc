// AsyncLocalRouter worker loop, coalesced FIFO edit flushing, generation-based
// stale-result discarding, and chunked parallel route solving.
// See docs/guide/07_async_router_and_threading.md

#include "localroute/async_local_router.h"

#include <algorithm>
#include <thread>
#include <unordered_set>
#include <utility>

#include "parallel_for.h"

namespace localroute {

// Dual-copy isolation: |model_| is mutated and read exclusively on the owner
// thread, while the background worker owns a cloned |snapshot| updated only
// via ordered |pending_ops_| deltas.
AsyncLocalRouter::AsyncLocalRouter(LocalOrthogonalRouter initial)
    : model_(std::move(initial)),
      nudging_enabled_(model_.cfg_.enable_channel_nudging) {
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
  SyncNeedsPollLocked();
  wake_.notify_one();
}

bool AsyncLocalRouter::ComputeNeedsPollLocked() const {
  if (failure_ || !pending_.empty() || !ready_.empty() ||
      ready_generation_ != generation_ || !pending_ops_.empty() ||
      !edits_.empty()) {
    return true;
  }
  return nudging_enabled_ && !dirty_for_nudge_.empty();
}

void AsyncLocalRouter::SyncNeedsPollLocked() {
  pending_count_.store(pending_.size(), std::memory_order_release);
  needs_poll_.store(ComputeNeedsPollLocked(), std::memory_order_release);
}

// Flushes coalesced block-move |edits_| into |pending_ops_| before any
// structural/route mutation so the worker replays deltas in strict FIFO order.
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
}

void AsyncLocalRouter::ClearConnOverrideStateLocked(Id cid) {
  pending_.erase(cid);
  gesture_.erase(cid);
  nudged_.erase(cid);
  dirty_for_nudge_.erase(cid);
}

void AsyncLocalRouter::EnqueuePendingConnLocked(Id cid) {
  pending_.insert(cid);
  nudged_.erase(cid);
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
  dirty_for_nudge_.clear();
  Refresh();
}

void AsyncLocalRouter::StartDirty() {
  if (model_.dirty_.empty()) {
    return;
  }
  auto affected = std::move(model_.dirty_);
  model_.dirty_.clear();
  std::lock_guard<std::mutex> lock(mutex_);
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
  }
  pending_.merge(affected);
  Refresh();
}

void AsyncLocalRouter::ApplyLayoutBatch(
    const std::vector<std::pair<Id, Rect>>& moves,
    const std::vector<std::pair<Id, Route>>& routes) {
  ApplyLayoutBatch(moves, {}, routes);
}

// Both entry points commit through the same owner-thread transaction.
// Only the asynchronous wrapper consumes the recorded FIFO deltas.
struct LocalOrthogonalRouter::LayoutDelta {
  explicit LayoutDelta(LocalOrthogonalRouter& model) : model_(model) {}

  void ApplyGeometry(
      const std::vector<std::pair<Id, Rect>>& moves,
      const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates);
  std::vector<Id> Apply(
      const std::vector<std::pair<Id, Rect>>& moves,
      const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates,
      const std::vector<std::pair<Id, std::vector<Point>>>& layered_routes,
      const std::vector<Id>& fallback_conns, RouteMethod applied_method,
      const std::unordered_map<Id, RouteMethod>* per_conn_methods,
      const std::vector<Id>& require_valid);

  LocalOrthogonalRouter& model_;
  std::vector<std::pair<Id, Rect>> rect_after_pins;
  std::vector<std::pair<Id, std::vector<Pin>>> live_pin_updates;
  std::vector<std::pair<Id, Rect>> live_moves;
  std::vector<Id> removed_conns;
};

void LocalOrthogonalRouter::LayoutDelta::ApplyGeometry(
    const std::vector<std::pair<Id, Rect>>& moves,
    const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates) {
  // Updating one pin can remove connectors from both endpoints. Reject the
  // entire batch before touching the model, its index, or the worker queue.
  // As in the replay path, references to already deleted blocks are ignored.
  model_.CheckLayoutUpdates(moves, pin_updates);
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
        removed_conns.push_back(cid);
      }
    }
    live_pin_updates.emplace_back(pu.first, pu.second);
    rect_after_pins.emplace_back(pu.first, target_rect);
  }

  live_moves.reserve(moves.size());
  for (const auto& m : moves) {
    if (model_.blocks_.count(m.first)) {
      live_moves.push_back(m);
    }
  }
  if (!live_moves.empty()) {
    model_.MoveBlocksBatch(live_moves);
  }
}

void AsyncLocalRouter::CommitBatchOpsLocked(
    std::vector<std::pair<Id, Rect>>& rect_after_pins,
    std::vector<std::pair<Id, std::vector<Pin>>>& live_pin_updates,
    std::vector<std::pair<Id, Rect>>& live_moves,
    const std::vector<Id>& removed_conns, const std::set<Id>& extra_dirty) {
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
  LocalOrthogonalRouter::LayoutDelta delta(model_);
  delta.ApplyGeometry(moves, pin_updates);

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

  if (delta.live_pin_updates.empty() && delta.live_moves.empty() &&
      restored.empty() && delta.removed_conns.empty() && extra_dirty.empty()) {
    return;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  CommitBatchOpsLocked(delta.rect_after_pins, delta.live_pin_updates,
                       delta.live_moves, delta.removed_conns, extra_dirty);
  for (auto& kv : restored) {
    const Id cid = kv.first;
    Route& copy = kv.second;
    ClearConnOverrideStateLocked(cid);
    if (copy.status == Status::kPending) {
      pending_.insert(cid);
    }
    PushSetRouteOpLocked(cid, std::move(copy),
                         model_.tight_nudged_conns_.count(cid) > 0);
  }
  ClearFullWaveIfIdleLocked();
  Refresh();
}

// ApplyLayeredLayoutAndFallback can call a user-supplied solver after moves,
// pin deletions and corridor publication. Journal only those edits, never the
// whole spatial index or the worker snapshot. AutoRouteConnectors handles its
// own fallback targets, including callers that invoke it without a layout.
class LocalOrthogonalRouter::LayoutCheckpoint {
 public:
  explicit LayoutCheckpoint(LocalOrthogonalRouter& model) : model_(model) {}

  void SaveBlock(Id id, bool changing_pins) {
    const auto it = model_.blocks_.find(id);
    if (it == model_.blocks_.end()) return;
    blocks_.try_emplace(id, it->second);
    for (Id cid : model_.adjacent_conns(id)) {
      SaveConnector(cid);
      if (changing_pins) {
        const auto& c = model_.conns_.at(cid);
        // Removing pins also unlinks connectors on the opposite block.
        adjacent_.try_emplace(c.src, model_.adjacent_.at(c.src));
        adjacent_.try_emplace(c.dst, model_.adjacent_.at(c.dst));
      }
    }
  }

  void SaveConnector(Id id) {
    const auto it = model_.conns_.find(id);
    if (it == model_.conns_.end() || !conns_.emplace(*it).second) return;
    if (const auto r = model_.routes_.find(id); r != model_.routes_.end()) {
      routes_.emplace(*r);
    }
    if (const auto n = model_.equipotential_net_ids_.find(id);
        n != model_.equipotential_net_ids_.end()) {
      net_ids_.emplace(*n);
    }
    if (model_.dirty_.count(id)) dirty_.insert(id);
    if (model_.tight_nudged_conns_.count(id)) tight_.insert(id);
  }

  void Restore() {
    for (auto& [id, block] : blocks_) {
      model_.index_.Update(id, block.rect);
      model_.blocks_.at(id) = std::move(block);
    }
    for (auto& [id, ids] : adjacent_) {
      model_.adjacent_.at(id) = std::move(ids);
    }
    for (const auto& item : conns_) {
      model_.routes_.erase(item.first);
      model_.dirty_.erase(item.first);
      model_.tight_nudged_conns_.erase(item.first);
    }
    model_.conns_.merge(conns_);
    model_.routes_.merge(routes_);
    model_.equipotential_net_ids_.merge(net_ids_);
    model_.dirty_.merge(dirty_);
    model_.tight_nudged_conns_.merge(tight_);
  }

 private:
  LocalOrthogonalRouter& model_;
  decltype(model_.blocks_) blocks_;
  decltype(model_.adjacent_) adjacent_;
  decltype(model_.conns_) conns_;
  decltype(model_.routes_) routes_;
  decltype(model_.equipotential_net_ids_) net_ids_;
  decltype(model_.dirty_) dirty_;
  decltype(model_.tight_nudged_conns_) tight_;
};

std::vector<Id> LocalOrthogonalRouter::LayoutDelta::Apply(
    const std::vector<std::pair<Id, Rect>>& moves,
    const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates,
    const std::vector<std::pair<Id, std::vector<Point>>>& layered_routes,
    const std::vector<Id>& fallback_conns, RouteMethod applied_method,
    const std::unordered_map<Id, RouteMethod>* per_conn_methods,
    const std::vector<Id>& require_valid) {
  LayoutCheckpoint checkpoint(model_);
  for (const auto& update : pin_updates) {
    checkpoint.SaveBlock(update.first, /*changing_pins=*/true);
  }
  for (const auto& move : moves) {
    checkpoint.SaveBlock(move.first, /*changing_pins=*/false);
  }
  for (const auto& route : layered_routes) {
    checkpoint.SaveConnector(route.first);
  }
  // The fallback solver rolls back its own exceptions, but a successful
  // solve can still fail the postcondition. Save even non-adjacent targets.
  if (!require_valid.empty()) {
    for (Id cid : fallback_conns) checkpoint.SaveConnector(cid);
  }
  ApplyGeometry(moves, pin_updates);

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
    std::vector<Id> fb_changed;
    try {
      fb_changed = model_.AutoRouteConnectors(all_fallback);
    } catch (...) {
      checkpoint.Restore();
      throw;
    }
    finalized_set.insert(all_fallback.begin(), all_fallback.end());
    finalized_set.insert(fb_changed.begin(), fb_changed.end());
  }
  for (Id cid : require_valid) {
    const auto it = model_.routes_.find(cid);
    if (!finalized_set.count(cid) || it == model_.routes_.end() ||
        it->second.status != Status::kValid) {
      checkpoint.Restore();
      return {};
    }
  }
  for (Id cid : finalized_set) model_.dirty_.erase(cid);
  std::vector<Id> ids(finalized_set.begin(), finalized_set.end());
  std::sort(ids.begin(), ids.end());
  return ids;
}

std::vector<Id> LocalOrthogonalRouter::ApplyLayeredLayoutAndFallback(
    const std::vector<std::pair<Id, Rect>>& moves,
    const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates,
    const std::vector<std::pair<Id, std::vector<Point>>>& layered_routes,
    const std::vector<Id>& fallback_conns, RouteMethod applied_method,
    const std::unordered_map<Id, RouteMethod>* per_conn_methods,
    const std::vector<Id>& require_valid) {
  return LayoutDelta(*this).Apply(moves, pin_updates, layered_routes,
                                  fallback_conns, applied_method,
                                  per_conn_methods, require_valid);
}

std::vector<Id> AsyncLocalRouter::ApplyLayeredLayoutAndFallback(
    const std::vector<std::pair<Id, Rect>>& moves,
    const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates,
    const std::vector<std::pair<Id, std::vector<Point>>>& layered_routes,
    const std::vector<Id>& fallback_conns, RouteMethod applied_method,
    const std::unordered_map<Id, RouteMethod>* per_conn_methods,
    const std::vector<Id>& require_valid) {
  LocalOrthogonalRouter::LayoutDelta delta(model_);
  auto finalized_ids =
      delta.Apply(moves, pin_updates, layered_routes, fallback_conns,
                  applied_method, per_conn_methods, require_valid);
  if (!require_valid.empty() && finalized_ids.empty()) return {};
  auto extra_dirty = std::move(model_.dirty_);
  model_.dirty_.clear();

  std::lock_guard<std::mutex> lock(mutex_);
  CommitBatchOpsLocked(delta.rect_after_pins, delta.live_pin_updates,
                       delta.live_moves, delta.removed_conns, extra_dirty);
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
    priority_ = std::move(ids);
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
  nudging_enabled_ = enabled;
  dirty_for_nudge_.clear();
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
  FlushCoalescedEditsLocked();
  if (!pending_ops_.empty() &&
      pending_ops_.back().kind == PendingOp::Kind::kSetEquipotentialNetIds) {
    pending_ops_.back().net_ids = std::move(net_ids);
  } else {
    PendingOp op;
    op.kind = PendingOp::Kind::kSetEquipotentialNetIds;
    op.net_ids = std::move(net_ids);
    pending_ops_.push_back(std::move(op));
  }
  Refresh();
}

AsyncLocalRouter::RouteState AsyncLocalRouter::Capture(
    const LocalOrthogonalRouter& router, Id id) {
  const auto route = router.routes_.find(id);
  return {route == router.routes_.end() ? Route{} : route->second,
          router.tight_nudged_conns_.count(id) != 0};
}

void AsyncLocalRouter::Install(LocalOrthogonalRouter* router, Id id,
                               RouteState state) {
  router->Publish(id, std::move(state.route), state.tight);
  if (state.tight) {
    router->tight_nudged_conns_.insert(id);
  } else {
    router->tight_nudged_conns_.erase(id);
  }
}

void AsyncLocalRouter::RollBack(LocalOrthogonalRouter* router,
                                std::deque<ReadyRoute>* unconsumed) {
  while (!unconsumed->empty()) {
    auto& entry = unconsumed->back();
    Install(router, entry.id, std::move(entry.previous));
    unconsumed->pop_back();
  }
}

std::size_t AsyncLocalRouter::Poll(std::size_t max_results,
                                   std::vector<Id>* updated_ids) {
  std::deque<ReadyRoute> batch;
  std::size_t solved = 0;
  {
    // During generation setup the worker may still be ordering a large
    // pending set. The owner's next tick can pick up the same results.
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock.owns_lock()) return 0;
    if (failure_) {
      std::exception_ptr failure = std::exchange(failure_, nullptr);
      SyncNeedsPollLocked();
      std::rethrow_exception(failure);
    }
    if (ready_generation_ != generation_) return 0;
    while (!ready_.empty() && batch.size() < max_results) {
      const auto& entry = ready_.front();
      if (entry.raw) {
        ++solved;
        pending_.erase(entry.id);
        nudged_.erase(entry.id);
        if (model_.cfg_.enable_channel_nudging) {
          dirty_for_nudge_.insert(entry.id);
        }
      }
      batch.push_back(std::move(ready_.front()));
      ready_.pop_front();
    }
    if (!batch.empty() && pending_.empty() && ready_.empty()) {
      full_wave_pending_ = false;
      retired_seeds_.swap(dirty_for_nudge_);
    }
    SyncNeedsPollLocked();
  }
  if (!batch.empty()) wake_.notify_one();
  for (auto& entry : batch) {
    if (updated_ids) updated_ids->push_back(entry.id);
    Install(&model_, entry.id, std::move(entry.next));
  }
  return solved;
}

std::size_t AsyncLocalRouter::PendingCount() {
  return pending_count_.load(std::memory_order_acquire);
}

bool AsyncLocalRouter::NeedsPoll() {
  return needs_poll_.load(std::memory_order_acquire);
}

// The last chunk stays private until nudging completes. Earlier raw routes
// have already been accepted, so each changed route has exactly one before
// image. Publish adjustments before the last raw result to preserve existing
// PendingCount() users and early viewport separation, even with Poll(1).
bool AsyncLocalRouter::FinishNudge(LocalOrthogonalRouter* snapshot,
                                   std::size_t version, bool priority,
                                   std::deque<ReadyRoute>* staged) {
  std::vector<Id> seeds;
  bool full = false;
  {
    std::unique_lock<std::mutex> lock(mutex_);
    wake_.wait(lock, [&] {
      return stopped_ || version != generation_ || ready_.empty();
    });
    if (stopped_ || version != generation_) return false;
    full = !priority && full_wave_pending_;
    if (staged->empty() && dirty_for_nudge_.empty()) return true;
    if (!full) {
      for (Id id : dirty_for_nudge_) {
        if (!priority || priority_.count(id)) seeds.push_back(id);
      }
    }
  }
  std::unordered_set<Id> raw;
  for (const auto& entry : *staged) {
    raw.insert(entry.id);
    seeds.push_back(entry.id);
  }
  // Local nudging may only move seed routes; full-graph detours can change
  // any route. Save geometry and tightness, not a clone of the whole model.
  std::unordered_map<Id, RouteState> prior;
  if (full) {
    prior.reserve(snapshot->routes_.size());
    for (const auto& kv : snapshot->routes_) {
      if (stopped_) return false;
      if (!raw.count(kv.first))
        prior.emplace(kv.first, Capture(*snapshot, kv.first));
    }
  } else {
    for (Id id : seeds) {
      if (!raw.count(id)) prior.emplace(id, Capture(*snapshot, id));
    }
  }

  std::vector<Id> changed;
  try {
    // Shutdown discards this entire snapshot. A generation change alone
    // must still complete and roll back all changed routes for the next wave.
    changed = snapshot->ApplyChannelNudging(seeds, full, false, &stopped_);
    if (stopped_) return false;
  } catch (...) {
    // A user-supplied solver may throw in a full-wave detour.
    for (auto& kv : prior) Install(snapshot, kv.first, std::move(kv.second));
    throw;
  }
  for (auto& entry : *staged) entry.next = Capture(*snapshot, entry.id);
  for (auto it = changed.rbegin(); it != changed.rend(); ++it) {
    if (raw.count(*it)) continue;
    staged->push_front(
        {*it, Capture(*snapshot, *it), std::move(prior.at(*it)), false});
  }
  std::set<Id> retired;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopped_ || version != generation_) return false;
    if (staged->empty()) {
      // A deletion can cancel the last solve while leaving a nudge-only tail.
      full_wave_pending_ = false;
      retired.swap(dirty_for_nudge_);
    }
    ready_.swap(*staged);
    SyncNeedsPollLocked();
  }
  return true;
}

void AsyncLocalRouter::SolveWave(LocalOrthogonalRouter* snapshot,
                                 std::size_t version,
                                 const std::vector<std::pair<Id, bool>>& ids,
                                 std::size_t priority_count) {
  constexpr std::size_t kChunk = 64;
  const std::size_t workers = std::min<std::size_t>(
      8u, std::max<std::size_t>(1u, std::thread::hardware_concurrency()));
  const bool nudge = snapshot->cfg_.enable_channel_nudging;
  const bool parallel = ids.size() >= kChunk && workers > 1;
  const std::size_t chunk_size = parallel ? kChunk : 1;
  std::deque<ReadyRoute> staged;
  if (ids.empty()) {
    if (nudge && !FinishNudge(snapshot, version, false, &staged)) {
      RollBack(snapshot, &staged);
    }
    return;
  }
  for (std::size_t first = 0; first < ids.size();) {
    {
      std::unique_lock<std::mutex> lock(mutex_);
      wake_.wait(lock, [&] {
        return stopped_ || version != generation_ || ready_.size() < 128;
      });
      if (stopped_ || version != generation_) return;
    }
    const bool priority =
        nudge && first < priority_count && priority_count < ids.size();
    const auto end =
        std::min(first + chunk_size, priority ? priority_count : ids.size());
    std::vector<Route> solved(end - first);
    const LocalOrthogonalRouter& source = *snapshot;
    const auto solve = [&](std::size_t i) {
      const auto& item = ids[first + i];
      solved[i] = source.SolveOne(source.conns_.at(item.first), item.second);
    };
    if (parallel) {
      ParallelForIndex(solved.size(), workers, solve);
    } else {
      solve(0);
    }
    try {
      for (std::size_t i = 0; i < solved.size(); ++i) {
        const Id id = ids[first + i].first;
        auto previous = Capture(source, id);
        snapshot->Publish(id, std::move(solved[i]));
        staged.push_back({id, Capture(source, id), std::move(previous), true});
      }
      first = end;
      if (nudge && (end == ids.size() || (priority && end == priority_count))) {
        if (FinishNudge(snapshot, version, priority, &staged)) continue;
      } else {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!stopped_ && version == generation_) {
          while (!staged.empty()) {
            ready_.push_back(std::move(staged.front()));
            staged.pop_front();
          }
          SyncNeedsPollLocked();
          continue;
        }
      }
    } catch (...) {
      RollBack(snapshot, &staged);
      throw;
    }
    RollBack(snapshot, &staged);
    return;
  }
}

void AsyncLocalRouter::Run(LocalOrthogonalRouter snapshot) {
  try {
    std::size_t version = 0;
    for (;;) {
      std::vector<std::pair<Id, bool>> ids;
      std::deque<PendingOp> ops;
      std::deque<ReadyRoute> stale;
      std::set<Id> retired;
      std::size_t priority_count = 0;
      bool apply_nudging = false;
      bool target_nudging = true;
      bool apply_stubs = false;
      double target_pin_stub = 0.0;
      double target_min_dst_stub = 0.0;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        wake_.wait(lock, [&] { return stopped_ || version != generation_; });
        if (stopped_) {
          return;
        }
        stale.swap(ready_);
        retired.swap(retired_seeds_);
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
        ids.reserve(pending_.size());
        for (Id id : priority_) {
          if (pending_.count(id)) {
            ids.emplace_back(id, nudged_.count(id) != 0);
          }
        }
        priority_count = ids.size();
        for (Id id : pending_) {
          if (!priority_.count(id)) {
            ids.emplace_back(id, nudged_.count(id) != 0);
          }
        }
        ready_generation_ = version;
        SyncNeedsPollLocked();
      }
      try {
        RollBack(&snapshot, &stale);
        retired.clear();
        if (apply_nudging) {
          snapshot.set_enable_channel_nudging(target_nudging);
        }
        if (apply_stubs) {
          snapshot.set_stub_lengths(target_pin_stub, target_min_dst_stub);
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
                Install(&snapshot, op.id, {std::move(op.route), op.is_tight});
              }
              break;
            case PendingOp::Kind::kSetEquipotentialNetIds:
              snapshot.SetEquipotentialNetIds(std::move(op.net_ids));
              break;
          }
        }
        SolveWave(&snapshot, version, ids, priority_count);
      } catch (...) {
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (version == generation_) {
            failure_ = std::current_exception();
            pending_.clear();
            stale.swap(ready_);
            nudged_.clear();
            retired.swap(dirty_for_nudge_);
            full_wave_pending_ = false;
            SyncNeedsPollLocked();
          }
        }
        RollBack(&snapshot, &stale);
      }
    }
  } catch (...) {
    std::lock_guard<std::mutex> lock(mutex_);
    failure_ = std::current_exception();
    SyncNeedsPollLocked();
  }
}

}  // namespace localroute
