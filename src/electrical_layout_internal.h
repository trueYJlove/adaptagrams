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

using localroute::CanExitBlock;
using localroute::CoaxialOrtho;
using localroute::FindPinPtr;
using localroute::FinitePt;
using localroute::kGeomEps;
using localroute::OrderedDoubleLess;
using localroute::OrthoSegmentsTouchOrOverlap;
using localroute::PrimaryPinDir;
using localroute::SimplifyOrthoPoints;
using localroute::SnapVal;
using localroute::SnapValOutward;
using localroute::StepFromPin;

constexpr double kPlanarEps = 1e-4;
constexpr double kQuantScale = 1e4;
constexpr double kMinStaggerSeg = 1e-3;
constexpr std::size_t kMaxSteinerTerminals = 64;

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

std::vector<Pin> ApplyPhysicalPose(const std::vector<Pin>& pins,
                                   bool orig_flipped, int orig_qt,
                                   bool target_flipped, int target_qt);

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
