// Shared 2D pose and quarter-turn/mirroring coordinate transform helpers
// used across the L0 layered, electrical, hybrid, and busbar layout engines.
// See docs/guide/08_layered_auto_arrange.md

#ifndef LOCALROUTE_SRC_LAYOUT_COMMON_INTERNAL_H_
#define LOCALROUTE_SRC_LAYOUT_COMMON_INTERNAL_H_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <utility>

#include "localroute/local_route_solver.h"

namespace localroute {

inline int NormalizeQuarterTurns(int quarter_turns) {
  return ((quarter_turns % 4) + 4) % 4;
}

inline std::pair<double, double> DirUnitVector(unsigned dir) {
  switch (dir) {
    case kRight:
      return {1.0, 0.0};
    case kLeft:
      return {-1.0, 0.0};
    case kDown:
      return {0.0, 1.0};
    case kUp:
    default:
      return {0.0, -1.0};
  }
}

struct IdPairHash {
  std::size_t operator()(const std::pair<Id, Id>& p) const noexcept {
    return std::hash<std::uint64_t>{}(
        (static_cast<std::uint64_t>(p.first) << 32) |
        static_cast<std::uint64_t>(p.second));
  }
};

}  // namespace localroute

#endif  // LOCALROUTE_SRC_LAYOUT_COMMON_INTERNAL_H_
