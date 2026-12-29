// Stateful orthogonal routing model managing blocks, connectors, spatial index,
// synchronous/parallel routing, validation, and segment editing.
// See docs/guide/05_routing_astar_solver.md

#ifndef LOCALROUTE_INCLUDE_LOCALROUTE_LOCAL_ORTHOGONAL_ROUTER_H_
#define LOCALROUTE_INCLUDE_LOCALROUTE_LOCAL_ORTHOGONAL_ROUTER_H_

#include <atomic>
#include <cstddef>
#include <memory>
#include <set>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "localroute/spatial_grid_index.h"

namespace localroute {

// Synchronous API: the caller must not access this model concurrently with a
// mutation or batch operation.
class LocalOrthogonalRouter {
 public:
  explicit LocalOrthogonalRouter(
      Config cfg = {}, std::shared_ptr<const LocalRouteSolver> solver = {});

  void AddBlock(Block block);
  void RemoveBlock(Id id);
  void AddConnector(Conn conn);
  void RemoveConnector(Id id);
  // Read-only preflight of rectangles, grid coverage and pins. Throws on
  // invalid geometry; like layout replay, skips blocks no longer present.
  void CheckLayoutUpdates(
      const std::vector<std::pair<Id, Rect>>& moves,
      const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates) const;
  void MoveBlocksBatch(const std::vector<std::pair<Id, Rect>>& moves);
  void MoveBlock(Id id, double dx, double dy);
  // 最小扰动原则（移模块压线，线不动）：仅重算关联连线，非关联线保持静止。
  // settled=false 用于实时拖拽帧（跳过重型硬避让绕行）；
  // settled=true 用于松手收口（允许不可分簇硬避让绕行）。
  std::vector<Id> RerouteAffected(const std::vector<Id>& moved,
                                  bool settled = false);
  std::vector<Id> RerouteConnectors(const std::vector<Id>& conn_ids,
                                    bool settled = false);
  // 异常安全：若求解器或后续分轨绕行抛错，整批回滚至调用前路线与紧缩状态；
  // reset_user_modified=true 时同时清除手调锁并重算全部连线。
  void RouteAllParallel(unsigned threads = 0, bool reset_user_modified = false);
  // Validates each candidate layered polyline against global obstacle buffers
  // and pin clearances. Passing routes are published as Status::kValid with
  // |per_conn_methods| override when present, otherwise |applied_method|
  // (default RouteMethod::kLayered, user_modified = false); rejected connector
  // IDs are returned for fallback routing without publishing partial invalid
  // paths.
  std::vector<Id> ApplyLayeredRoutesBatch(
      const std::vector<std::pair<Id, std::vector<Point>>>& routes,
      RouteMethod applied_method = RouteMethod::kLayered,
      const std::unordered_map<Id, RouteMethod>* per_conn_methods = nullptr);
  // Commits a candidate layout and returns all finalized connector IDs.
  // If any require_valid ID is not finalized as Valid, restores the previous
  // state and returns no IDs. No full graph clone is needed.
  std::vector<Id> ApplyLayeredLayoutAndFallback(
      const std::vector<std::pair<Id, Rect>>& moves,
      const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates,
      const std::vector<std::pair<Id, std::vector<Point>>>& layered_routes,
      const std::vector<Id>& fallback_conns,
      RouteMethod applied_method = RouteMethod::kLayered,
      const std::unordered_map<Id, RouteMethod>* per_conn_methods = nullptr,
      const std::vector<Id>& require_valid = {});
  void RouteConnector(Id id);
  void MarkConnector(Id id);
  // 无损端口更新：移除失效引脚上的连线；保留引脚上的连线保持原 conn_id 与
  // user_modified 锁定状态，仅标记为待重算。
  std::vector<Id> UpdateBlockPins(Id block_id, Rect new_rect,
                                  std::vector<Pin> new_pins);
  // Restores a route snapshot (e.g. for Undo/Redo). Precondition: conn_id
  // exists in the router. If route.status == Status::kValid and route.points
  // has fewer than 2 points or its endpoints do not align with the current
  // source/destination PinPosition within 1e-6, it is downgraded to
  // Status::kPending and marked dirty. Restoring Status::kPending also marks
  // conn_id dirty.
  void RestoreRoute(Id conn_id, Route route);
  // 手调线段并锁定 user_modified=true；同源共享主干会随拖联动以维持焊点。
  // 绝不触发 ChannelNudger（不扰动周边他线），对 Status::kPending 直接拒绝。
  bool MoveRouteSegment(Id conn_id, std::size_t seg_index, double new_coord,
                        std::vector<Id>* changed_out = nullptr);
  // 显式整理选中连线：清除 user_modified、跳过 kReuse，启用邻线拥挤软避让与
  // 局部通道分轨。
  std::vector<Id> AutoRouteConnectors(const std::vector<Id>& conn_ids);
  // 视口级只读焊点查询：单参按 (src, sp) 分组（不将 + 字交叉判为焊点）；
  // 双参按自定义等势网 ID 分组（同网 + 字交汇记为焊点，跨网交叉绝不产生）。
  std::vector<Point> ComputeSolderJoints(const std::vector<Id>& conn_ids) const;
  std::vector<Point> ComputeSolderJoints(
      const std::vector<Id>& conn_ids,
      const std::unordered_map<Id, std::uint64_t>* conn_net_ids) const;
  LocalOrthogonalRouter Clone() const { return *this; }
  std::vector<Point> Preview(Id id) const;
  void set_enable_channel_nudging(bool enabled);
  void set_stub_lengths(double pin_stub, double min_dst_stub);
  void SetEquipotentialNetIds(std::unordered_map<Id, std::uint64_t> net_ids);
  const std::unordered_map<Id, std::uint64_t>& equipotential_net_ids() const {
    return equipotential_net_ids_;
  }

  const Config& config() const { return cfg_; }
  std::vector<Id> QueryBlocks(Rect area) const { return index_.Query(area); }
  const std::unordered_map<Id, Block>& all_blocks() const { return blocks_; }
  const std::unordered_map<Id, Conn>& all_conns() const { return conns_; }
  const std::unordered_map<Id, Route>& all_routes() const { return routes_; }
  const std::vector<Id>& adjacent_conns(Id block_id) const {
    static const std::vector<Id> kEmpty;
    const auto it = adjacent_.find(block_id);
    return it == adjacent_.end() ? kEmpty : it->second;
  }
  const Route& route(Id id) const { return routes_.at(id); }
  const Block& block(Id id) const { return blocks_.at(id); }
  const char* solver_name() const { return solver_->name(); }

  void ExportRegionToSvg(const std::string& path, Rect viewport,
                         const std::vector<Id>& highlight = {}) const;

 private:
  Route SolveOne(
      const Conn& conn, bool settled, bool force_auto_route = false,
      const std::vector<OccupiedSegment>* hard_avoid = nullptr) const;
  void Mark(Id id);
  void Publish(Id id, Route route, bool keep_tight = false);
  bool ValidateAndSimplifyRoute(const Conn& conn, std::vector<Point>* points,
                                double third_party_clearance = -1.0) const;
  bool ValidateNudgedMiddleSegment(const Conn& conn,
                                   const std::vector<Point>& points,
                                   std::size_t seg_index,
                                   double third_party_clearance = -1.0) const;
  std::vector<Id> ApplyChannelNudging(const std::vector<Id>& mutable_conns,
                                      bool full_graph,
                                      bool allow_detour = false,
                                      const std::atomic<bool>* stop = nullptr);

  class LayoutCheckpoint;
  struct LayoutDelta;
  friend class AsyncLocalRouter;
  friend class ChannelNudger;

  Config cfg_;
  SpatialGridIndex index_;
  std::shared_ptr<const LocalRouteSolver> solver_;
  std::unordered_map<Id, Block> blocks_;
  std::unordered_map<Id, Conn> conns_;
  std::unordered_map<Id, std::vector<Id>> adjacent_;
  std::unordered_map<Id, Route> routes_;
  std::unordered_map<Id, std::uint64_t> equipotential_net_ids_;
  std::unordered_set<Id> tight_nudged_conns_;
  std::set<Id> dirty_;
};

}  // namespace localroute

#endif  // LOCALROUTE_INCLUDE_LOCALROUTE_LOCAL_ORTHOGONAL_ROUTER_H_
