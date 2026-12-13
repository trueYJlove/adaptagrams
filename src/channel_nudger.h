// Post-routing channel nudger interface for separating overlapping orthogonal
// middle segments belonging to distinct nets.
// See docs/guide/06_channel_nudger.md

#ifndef LOCALROUTE_SRC_CHANNEL_NUDGER_H_
#define LOCALROUTE_SRC_CHANNEL_NUDGER_H_

#include <atomic>
#include <cstddef>
#include <unordered_set>
#include <vector>

#include "localroute/local_route_solver.h"

namespace localroute {

class LocalOrthogonalRouter;

// Separates overlapping middle segments of independent electrical nets within
// local channel clearance bounds without modifying terminal pins or exit legs.
// In incremental mode (full_graph == false), only routes listed in
// mutable_conns may move; neighboring routes serve strictly as fixed anchors.
class ChannelNudger {
 public:
  // Only pass stop for a disposable worker snapshot. Shutdown may return
  // between clusters, leaving partial edits on that private copy.
  static std::vector<Id> Nudge(
      LocalOrthogonalRouter* router, const std::vector<Id>& mutable_conns,
      bool full_graph, std::vector<std::vector<Id>>* unseparable_out = nullptr,
      std::unordered_set<Id>* tight_committed_out = nullptr,
      const std::atomic<bool>* stop = nullptr,
      std::size_t max_unseparable = 32);
};

}  // namespace localroute

#endif  // LOCALROUTE_SRC_CHANNEL_NUDGER_H_
