// Asynchronous double-buffered wrapper around LocalOrthogonalRouter with a
// FIFO delta queue, viewport prioritization, and non-blocking result polling.
// See docs/guide/07_async_router_and_threading.md

#ifndef LOCALROUTE_INCLUDE_LOCALROUTE_ASYNC_LOCAL_ROUTER_H_
#define LOCALROUTE_INCLUDE_LOCALROUTE_ASYNC_LOCAL_ROUTER_H_

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <exception>
#include <mutex>
#include <set>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include "localroute/local_orthogonal_router.h"

namespace localroute {

// 双副本状态隔离：Owner 线程独占 model_ 负责编辑与轮询，后台 Worker 独占
// Clone() 私有副本且永不触碰展示态；通过严格 FIFO 增量队列同步块/线/引脚变更、
// 位移合并与路线覆写。析构时仅在安全检查点停止线程，不强制打断外部求解器。
class AsyncLocalRouter {
 public:
  explicit AsyncLocalRouter(LocalOrthogonalRouter initial);
  ~AsyncLocalRouter();

  AsyncLocalRouter(const AsyncLocalRouter&) = delete;
  AsyncLocalRouter& operator=(const AsyncLocalRouter&) = delete;

  void StartAll();
  void StartDirty();
  void AddBlock(Block block);
  void RemoveBlock(Id id);
  void AddConnector(Conn conn);
  void RemoveConnector(Id id);
  std::vector<Id> UpdateBlockPins(Id block_id, Rect new_rect,
                                  std::vector<Pin> new_pins);
  void RestoreRoute(Id conn_id, Route route);
  // 高频拖动位移会先合并到 edits_，并在任何拓扑操作入队前按 FIFO 刷入。
  // 双参重载仅重算 connectors_to_reroute，使框选多块移动时内部连线保持刚性。
  void Move(const std::vector<std::pair<Id, Rect>>& moves);
  void Move(const std::vector<std::pair<Id, Rect>>& moves,
            const std::vector<Id>& connectors_to_reroute);
  void ApplyLayoutBatch(const std::vector<std::pair<Id, Rect>>& moves,
                        const std::vector<std::pair<Id, Route>>& routes);
  void ApplyLayoutBatch(
      const std::vector<std::pair<Id, Rect>>& moves,
      const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates,
      const std::vector<std::pair<Id, Route>>& routes);
  // Clone-free layered layout commit: updates pins, moves blocks, validates and
  // publishes layered corridor routes, routes only fallback_conns + rejected
  // edges via AutoRouteConnectors on model_, then enqueues the ordered delta
  // sequence under a single lock. Returns all finalized connector IDs.
  // If any require_valid ID is missing from the finalized set or not Valid,
  // roll back the entire layout and return no IDs before queue publication.
  std::vector<Id> ApplyLayeredLayoutAndFallback(
      const std::vector<std::pair<Id, Rect>>& moves,
      const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates,
      const std::vector<std::pair<Id, std::vector<Point>>>& layered_routes,
      const std::vector<Id>& fallback_conns,
      RouteMethod applied_method = RouteMethod::kLayered,
      const std::unordered_map<Id, RouteMethod>* per_conn_methods = nullptr,
      const std::vector<Id>& require_valid = {});
  // 视口优先调度：仅在待算集合内连线的优先级真正变化时才递增代际重排。
  void Prioritize(Rect viewport, const std::vector<Id>& selection = {});
  // 当 gesture_ 为空或关闭 settle_nudge 时为空操作，避免松手触发无效换代。
  void Settle();
  bool MoveRouteSegment(Id conn_id, std::size_t seg_index, double new_coord,
                        std::vector<Id>* changed_out = nullptr);
  std::vector<Id> AutoRouteConnectors(const std::vector<Id>& conn_ids);
  void set_enable_channel_nudging(bool enabled);
  void set_stub_lengths(double pin_stub, double min_dst_stub);
  void SetEquipotentialNetIds(std::unordered_map<Id, std::uint64_t> net_ids);
  // At most max_results updates, including background channel adjustments.
  // Returns newly solved routes only. A nudge-only batch can return zero and
  // append IDs: use NeedsPoll() rather than the return value to stop polling.
  std::size_t Poll(std::size_t max_results = 64,
                   std::vector<Id>* updated_ids = nullptr);
  std::size_t PendingCount();
  // 必须以 NeedsPoll() 作为停止轮询判据（而非 PendingCount() 或 Poll() 返回
  // 值），以防遗漏尾部分轨差量或后台异常一次性重抛。
  bool NeedsPoll();
  const LocalOrthogonalRouter& view() const { return model_; }

 private:
  struct PendingOp {
    enum class Kind {
      kMoveBatch,
      kAddBlock,
      kRemoveBlock,
      kAddConnector,
      kRemoveConnector,
      kUpdateBlockPins,
      kSetRoute,
      kSetEquipotentialNetIds,
    };
    Kind kind = Kind::kMoveBatch;
    Id id = 0;
    Rect rect{};
    Block block;
    Conn conn{};
    std::vector<Pin> pins;
    std::vector<std::pair<Id, Rect>> moves;
    Route route;
    std::unordered_map<Id, std::uint64_t> net_ids;
    bool is_tight = false;
  };

  struct RouteState {
    Route route;
    bool tight = false;
  };
  struct ReadyRoute {
    Id id;
    RouteState next;
    RouteState previous;  // Undo only the unconsumed suffix on cancellation.
    bool raw;
  };
  static RouteState Capture(const LocalOrthogonalRouter& router, Id id);
  static void Install(LocalOrthogonalRouter* router, Id id, RouteState state);
  static void RollBack(LocalOrthogonalRouter* router,
                       std::deque<ReadyRoute>* unconsumed);
  bool FinishNudge(LocalOrthogonalRouter* snapshot, std::size_t version,
                   bool priority, std::deque<ReadyRoute>* staged);
  void SolveWave(LocalOrthogonalRouter* snapshot, std::size_t version,
                 const std::vector<std::pair<Id, bool>>& ids,
                 std::size_t priority_count);
  void Run(LocalOrthogonalRouter snapshot);
  void Refresh();  // Must be called with mutex_ held.
  bool ComputeNeedsPollLocked() const;
  void SyncNeedsPollLocked();
  void FlushCoalescedEditsLocked();  // Must be called with mutex_ held.
  void ClearFullWaveIfIdleLocked();  // Must be called with mutex_ held.
  void EraseConnStateLocked(Id cid);
  void ClearConnOverrideStateLocked(Id cid);
  void EnqueuePendingConnLocked(Id cid);
  void PushSetRouteOpLocked(Id cid, Route route, bool is_tight = false);
  void CommitBatchOpsLocked(
      std::vector<std::pair<Id, Rect>>& rect_after_pins,
      std::vector<std::pair<Id, std::vector<Pin>>>& live_pin_updates,
      std::vector<std::pair<Id, Rect>>& live_moves,
      const std::vector<Id>& removed_conns, const std::set<Id>& extra_dirty);

  LocalOrthogonalRouter model_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::set<Id> pending_;
  std::set<Id> gesture_;
  std::set<Id> priority_;
  std::set<Id> nudged_;
  std::unordered_map<Id, Rect> edits_;
  std::deque<PendingOp> pending_ops_;
  std::deque<ReadyRoute> ready_;
  // The owner swaps the completed seed set out in O(1); the worker frees it.
  std::set<Id> retired_seeds_;
  std::size_t generation_ = 0;
  std::size_t ready_generation_ = 0;
  // Only shutdown interrupts an in-flight nudge on the private snapshot.
  std::atomic<bool> stopped_{false};
  bool has_nudging_update_ = false;
  bool pending_enable_channel_nudging_ = true;
  bool has_stub_update_ = false;
  double pending_pin_stub_ = 0.0;
  double pending_min_dst_stub_ = 0.0;
  bool full_wave_pending_ = false;
  bool nudging_enabled_ = true;
  std::atomic<bool> needs_poll_{false};
  std::atomic<std::size_t> pending_count_{0};
  std::set<Id> dirty_for_nudge_;
  std::exception_ptr failure_;
  std::thread worker_;
};

}  // namespace localroute

#endif  // LOCALROUTE_INCLUDE_LOCALROUTE_ASYNC_LOCAL_ROUTER_H_
