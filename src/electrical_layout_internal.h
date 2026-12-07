#ifndef LOCALROUTE_SRC_ELECTRICAL_LAYOUT_INTERNAL_H_
#define LOCALROUTE_SRC_ELECTRICAL_LAYOUT_INTERNAL_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "geometry_utils.h"
#include "localroute/electrical_layout.h"

namespace localroute {
namespace electrical_detail {

constexpr double kGeomEps = 1e-6;
constexpr double kPlanarEps = 1e-4;
constexpr double kQuantScale = 1e4;
constexpr double kMinStaggerSeg = 1e-3;
constexpr std::size_t kMaxSteinerTerminals = 64;

inline bool OrderedDoubleLess(double a, double b) {
  const bool fa = std::isfinite(a);
  const bool fb = std::isfinite(b);
  if (fa != fb) {
    return fa;  // Finite values always precede NaN / Inf.
  }
  if (!fa) {
    return false;
  }
  return a < b;
}

inline double QuantizeCoord(double v) {
  if (!std::isfinite(v)) {
    return v;
  }
  const double q = std::round(v * kQuantScale) / kQuantScale;
  return (q == 0.0) ? 0.0 : q;
}

inline Point QuantizePoint(Point p) {
  return {QuantizeCoord(p.x), QuantizeCoord(p.y)};
}

inline bool IsNonElectricalPhysicalDomain(LayoutPhysicalDomain domain) {
  return domain == LayoutPhysicalDomain::kMechanical ||
         domain == LayoutPhysicalDomain::kThermal ||
         domain == LayoutPhysicalDomain::kTwoPhase;
}

inline double SnapVal(double v, double grid) {
  if (grid <= 0.0 || !std::isfinite(v)) {
    return v;
  }
  return std::round(v / grid) * grid;
}

inline double SnapValOutward(double v, double grid, bool upward) {
  if (grid <= 0.0 || !std::isfinite(v)) {
    return v;
  }
  return upward ? (std::floor(v / grid) * grid)
                : (std::ceil(v / grid) * grid);
}

inline const Pin* FindPinPtr(const Block& b, Id pin_id) {
  for (const Pin& p : b.pins) {
    if (p.id == pin_id) {
      return &p;
    }
  }
  return nullptr;
}

inline unsigned PrimaryPinDir(unsigned dirs) {
  if (dirs & kRight) {
    return kRight;
  }
  if (dirs & kLeft) {
    return kLeft;
  }
  if (dirs & kDown) {
    return kDown;
  }
  return kUp;
}

inline Point StepFromPin(Point p, unsigned dir, double dist) {
  switch (dir) {
    case kRight:
      return {p.x + dist, p.y};
    case kLeft:
      return {p.x - dist, p.y};
    case kDown:
      return {p.x, p.y + dist};
    case kUp:
      return {p.x, p.y - dist};
    default:
      return p;
  }
}

inline bool FinitePt(Point p) {
  return std::isfinite(p.x) && std::isfinite(p.y) &&
         std::max(std::abs(p.x), std::abs(p.y)) <= 5e7;
}

inline bool CoaxialOrtho(unsigned d1, unsigned d2) {
  if (d1 == 0 || d2 == 0) {
    return false;
  }
  return ((d1 & (kLeft | kRight)) && (d2 & (kLeft | kRight))) ||
         ((d1 & (kUp | kDown)) && (d2 & (kUp | kDown)));
}

inline void SimplifyOrthoPoints(std::vector<Point>* pts) {
  auto& p = *pts;
  std::size_t count = 0;
  for (const Point v : p) {
    if (count >= 1 && v == p[count - 1]) {
      continue;
    }
    while (count >= 2 && CoaxialOrtho(OrthoDir(p[count - 2], p[count - 1]),
                                      OrthoDir(p[count - 1], v))) {
      --count;
    }
    if (count >= 1 && v == p[count - 1]) {
      continue;
    }
    p[count++] = v;
  }
  p.resize(count);
}

inline bool OrthoSegmentsTouchOrOverlap(Point a0, Point a1, Point b0, Point b1,
                                        double eps = kGeomEps) {
  const bool a_horiz = std::abs(a0.y - a1.y) <= eps;
  const bool a_vert = std::abs(a0.x - a1.x) <= eps;
  const bool b_horiz = std::abs(b0.y - b1.y) <= eps;
  const bool b_vert = std::abs(b0.x - b1.x) <= eps;

  if (a_horiz && b_horiz) {
    if (std::abs(a0.y - b0.y) > eps) {
      return false;
    }
    const double ax0 = std::min(a0.x, a1.x);
    const double ax1 = std::max(a0.x, a1.x);
    const double bx0 = std::min(b0.x, b1.x);
    const double bx1 = std::max(b0.x, b1.x);
    return std::max(ax0, bx0) <= std::min(ax1, bx1) + eps;
  }
  if (a_vert && b_vert) {
    if (std::abs(a0.x - b0.x) > eps) {
      return false;
    }
    const double ay0 = std::min(a0.y, a1.y);
    const double ay1 = std::max(a0.y, a1.y);
    const double by0 = std::min(b0.y, b1.y);
    const double by1 = std::max(b0.y, b1.y);
    return std::max(ay0, by0) <= std::min(ay1, by1) + eps;
  }
  if (a_horiz && b_vert) {
    const double hx0 = std::min(a0.x, a1.x);
    const double hx1 = std::max(a0.x, a1.x);
    const double hy = 0.5 * (a0.y + a1.y);
    const double vx = 0.5 * (b0.x + b1.x);
    const double vy0 = std::min(b0.y, b1.y);
    const double vy1 = std::max(b0.y, b1.y);
    return vx >= hx0 - eps && vx <= hx1 + eps && hy >= vy0 - eps &&
           hy <= vy1 + eps;
  }
  if (a_vert && b_horiz) {
    return OrthoSegmentsTouchOrOverlap(b0, b1, a0, a1, eps);
  }
  return false;
}

inline bool CanExitBlock(Point end, Point next, Rect own, Rect buffered) {
  return !buffered.Inside(next) &&
         (own.Inside(end) || !Crosses(end, next, own));
}

std::vector<Pin> ApplyPhysicalPose(const std::vector<Pin>& pins,
                                   bool orig_flipped, int orig_qt,
                                   bool target_flipped, int target_qt);

void PlaceSparsePivotStressTrackB(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<EquipotentialNet>& nets, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects, Rect orig_bbox, bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out);

void RouteElectricalNetsAndValidate(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<Id>& target_conn_ids,
    const LayoutConfig& cfg,
    const std::vector<EquipotentialNet>* precomputed_nets,
    std::vector<std::pair<Id, std::vector<Point>>>* routes_out,
    std::unordered_set<Id>* fallback_set);

}  // namespace electrical_detail
}  // namespace localroute

#endif  // LOCALROUTE_SRC_ELECTRICAL_LAYOUT_INTERNAL_H_
