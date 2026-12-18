// Shared quarter-turn normalization, cardinal direction unit vectors, and
// Id-pair hashing helpers used across L0 layered/electrical/SLD engines.
// See docs/guide/08_layered_auto_arrange.md

#ifndef LOCALROUTE_SRC_LAYOUT_COMMON_INTERNAL_H_
#define LOCALROUTE_SRC_LAYOUT_COMMON_INTERNAL_H_

#include <algorithm>
#include <cmath>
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

constexpr double kAreaTitleHeight = 24.0;

inline bool IsFiniteValidRect(const Rect& r) {
  return std::isfinite(r.l) && std::isfinite(r.t) && std::isfinite(r.r) &&
         std::isfinite(r.b) && r.l <= r.r && r.t <= r.b;
}

inline void ExpandBoundingRect(Rect* bbox, bool* has_bbox, const Rect& r) {
  if (!bbox || !has_bbox || !IsFiniteValidRect(r)) {
    return;
  }
  if (!*has_bbox) {
    *bbox = r;
    *has_bbox = true;
  } else {
    bbox->l = std::min(bbox->l, r.l);
    bbox->t = std::min(bbox->t, r.t);
    bbox->r = std::max(bbox->r, r.r);
    bbox->b = std::max(bbox->b, r.b);
  }
}

inline Rect ExpandAreaRect(const Rect& inner, double area_pad) {
  return Rect{inner.l - area_pad, inner.t - area_pad - kAreaTitleHeight,
              inner.r + area_pad, inner.b + area_pad};
}

inline Rect PadBlockWithLabels(const Rect& r, const BlockLayoutHint& h) {
  return Rect{r.l - std::max(0.0, h.label_left_pad),
              r.t - std::max(0.0, h.label_top_pad),
              r.r + std::max(0.0, h.label_right_pad),
              r.b + std::max(0.0, h.label_bottom_pad)};
}

inline double FiniteOr(double v, double fallback) {
  return std::isfinite(v) ? v : fallback;
}

inline double SanitizeNonNeg(double v) {
  return (std::isfinite(v) && v > 0.0) ? v : 0.0;
}

inline std::pair<double, double> SafeRectDims(const Rect& r) {
  const double raw_w = r.r - r.l;
  const double raw_h = r.b - r.t;
  return {std::max(1.0, std::isfinite(raw_w) ? raw_w : 1.0),
          std::max(1.0, std::isfinite(raw_h) ? raw_h : 1.0)};
}

inline BlockLayoutHint HintOrDefault(
    const std::unordered_map<Id, BlockLayoutHint>& hints, Id bid) {
  const auto it = hints.find(bid);
  return (it != hints.end()) ? it->second : BlockLayoutHint{};
}

inline bool StrictBoxesOverlap(const Rect& a, const Rect& b, double pad = 0.0) {
  return a.r + pad > b.l && b.r + pad > a.l && a.b + pad > b.t &&
         b.b + pad > a.t;
}

}  // namespace localroute

#endif  // LOCALROUTE_SRC_LAYOUT_COMMON_INTERNAL_H_
