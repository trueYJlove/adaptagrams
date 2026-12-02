#ifndef LOCALROUTE_CANVAS_CORE_PRESERVE_ALIGNMENT_SOLVER_H_
#define LOCALROUTE_CANVAS_CORE_PRESERVE_ALIGNMENT_SOLVER_H_

#include <functional>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "canvas/core/canvas_model.h"
#include "localroute/local_route_solver.h"

namespace canvas::core {

struct PreserveAlignmentConfig {
  bool enabled = true;
  int max_chain_depth = 6;
  double collinear_tol_world = 1.5;
};

struct PreserveAlignmentChain {
  std::unordered_map<localroute::Id, localroute::Rect> initial_peer_rects;
  std::unordered_set<localroute::Id> chain_conns;
  std::vector<localroute::Id> topo_order;
  // true = horizontal chain propagating dy; false = vertical chain propagating dx.
  std::unordered_map<localroute::Id, bool> follow_y_axis;
};

/// Recursive BFS solver for straight-line alignment preservation along
/// unbranched, non-physical chains of 1-2 port blocks anchored to a >= 3-port
/// block (or along an explicit axis).
class PreserveAlignmentSolver {
 public:
  using AdjacencyLookup =
      std::function<const std::vector<localroute::Id>&(localroute::Id)>;

  static PreserveAlignmentChain ComputeChain(
      localroute::Id primary_id,
      const std::unordered_map<localroute::Id, localroute::Block>& blocks,
      const std::unordered_map<localroute::Id, localroute::Conn>& conns,
      const std::unordered_map<localroute::Id, localroute::Route>& routes,
      const CanvasModel& model,
      const std::unordered_set<localroute::Id>& excluded_ids,
      const PreserveAlignmentConfig& cfg = PreserveAlignmentConfig{},
      AdjacencyLookup adj_lookup = nullptr);

  /// Continues BFS expansion from an already-latched 1-2 port peer block along
  /// a fixed axis when a wire straightens dynamically mid-drag.
  static void ExpandFromPeer(
      localroute::Id seed_peer_id, bool horizontal_axis, int start_depth,
      const std::unordered_map<localroute::Id, localroute::Block>& blocks,
      const std::unordered_map<localroute::Id, localroute::Conn>& conns,
      const std::unordered_map<localroute::Id, localroute::Route>& routes,
      const CanvasModel& model,
      const std::unordered_set<localroute::Id>& excluded_ids,
      const PreserveAlignmentConfig& cfg, PreserveAlignmentChain* chain,
      AdjacencyLookup adj_lookup = nullptr);

  static std::vector<std::pair<localroute::Id, localroute::Rect>> ComputeMoves(
      double dx, double dy, const PreserveAlignmentChain& chain);
};

}  // namespace canvas::core

#endif  // LOCALROUTE_CANVAS_CORE_PRESERVE_ALIGNMENT_SOLVER_H_
