// Shared quarter-turn normalization, cardinal direction unit vectors, and
// Id-pair hashing helpers used across L0 layered/electrical/SLD engines.
// See docs/guide/08_layered_auto_arrange.md

#ifndef LOCALROUTE_SRC_LAYOUT_COMMON_INTERNAL_H_
#define LOCALROUTE_SRC_LAYOUT_COMMON_INTERNAL_H_

#include <cstddef>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <utility>

#include "localroute/layered_layout.h"

namespace localroute {
namespace layout_detail {

// Optional whole-graph gate for electrical and mixed-domain candidates.
void GatePhysicalPlacement(const std::unordered_map<Id, Block>& blocks,
                           const std::unordered_map<Id, Conn>& conns,
                           const std::unordered_map<Id, BlockLayoutHint>& hints,
                           const std::unordered_map<Id, Block>& placed_blocks,
                           const std::unordered_map<Id, Rect>& placed_rects,
                           LayoutResult* result);

}  // namespace layout_detail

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
