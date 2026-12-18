// Internal contracts and constants shared across electrical placement
// tracks, post-placement refinement, Steiner trees, and net routing.
// See docs/guide/09_electrical_and_hybrid_layout.md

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
#include "layout_common_internal.h"
#include "localroute/electrical_layout.h"

namespace localroute {
namespace electrical_detail {

constexpr double kPlanarEps = 1e-4;
constexpr double kQuantScale = 1e4;
constexpr double kMinStaggerSeg = 1e-3;
constexpr std::size_t kMaxSteinerTerminals = 64;

inline double ComputeElectricalStubDist(const LayoutConfig& cfg) {
  const double obs_buf = std::max(0.0, cfg.obstacle_buffer);
  return std::max({cfg.corridor_end_clearance, obs_buf + 4.0,
                   cfg.grid_snap > 0.0 ? cfg.grid_snap : 5.0});
}

struct SizePairHash {
  std::size_t operator()(
      const std::pair<std::size_t, std::size_t>& p) const noexcept {
    return (p.first * 1315423911ULL) ^ (p.second + 0x9e3779b9ULL);
  }
};

std::unordered_map<std::pair<std::size_t, std::size_t>, double, SizePairHash>
BuildPairMaxLabelWidth(const std::unordered_map<Id, Conn>& conns,
                       const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
                       const std::unordered_map<Id, std::size_t>& id_to_idx);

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

struct RawSegment {
  Point a;
  Point b;
};

struct PlanarOrthoGraph {
  std::vector<Point> vertices;
  std::vector<std::pair<std::size_t, std::size_t>> edges;
  std::vector<std::vector<std::size_t>> adj;
};

std::vector<Pin> ApplyPhysicalPose(const std::vector<Pin>& pins,
                                   bool orig_flipped, int orig_qt,
                                   bool target_flipped, int target_qt);

std::vector<std::pair<Id, Rect>> ComputeElectricalAreaRects(
    const std::vector<std::pair<Id, Rect>>& movable_rects,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, Id>& area_parent_map, const LayoutConfig& cfg);

// Track A ladder/spine placement (electrical_track_a_ladder.cc).
bool TryPlaceLadderTrackA(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<EquipotentialNet>& nets, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects, Rect orig_bbox, bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out);

// Track B sparse pivot stress + DC potential anchoring
// (electrical_track_b_pivot.cc).
void PlaceSparsePivotStressTrackB(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<EquipotentialNet>& nets, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects, Rect orig_bbox, bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out);

// Post-placement hub port reassignment, 8-state orientation & pin corridor
// alignment (electrical_post_placement.cc).
void ReassignHubPhysicalPorts(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, Rect>& final_rects,
    std::unordered_map<Id, Block>* working_blocks, LayoutResult* result);

void OptimizePhysicalOrientations(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg, const std::vector<Rect>& locked_rects,
    std::unordered_map<Id, Block>* working_blocks,
    std::unordered_map<Id, Rect>* final_rects,
    std::vector<std::pair<Id, Rect>>* placed_blocks, LayoutResult* result);

void AlignLocalPinCorridors(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& working_blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::vector<EquipotentialNet>& nets, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects,
    std::unordered_map<Id, Rect>* final_rects,
    std::vector<std::pair<Id, Rect>>* placed_blocks);

void ReconcilePostPlacementOverlaps(
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg, const std::vector<Rect>& locked_rects,
    std::unordered_map<Id, Rect>* final_rects,
    std::vector<std::pair<Id, Rect>>* placed_blocks);

// Planar orthogonal Steiner graph helpers (electrical_steiner_net.cc).
PlanarOrthoGraph PlanarizeSegments(
    const std::vector<RawSegment>& raw,
    const std::vector<Point>& required_vertices = {});

std::vector<Point> FindShortestSteinerPath(const PlanarOrthoGraph& g,
                                           Point start, Point goal);

std::vector<Point> StitchPinToSteinerSpine(Point pin_a, Point a_exit,
                                           const std::vector<Point>& spine,
                                           Point b_exit, Point pin_b);

void RouteElectricalNetsAndValidate(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<Id>& target_conn_ids, const LayoutConfig& cfg,
    const std::vector<EquipotentialNet>* precomputed_nets,
    std::vector<std::pair<Id, std::vector<Point>>>* routes_out,
    std::unordered_set<Id>* fallback_set);

}  // namespace electrical_detail
}  // namespace localroute

#endif  // LOCALROUTE_SRC_ELECTRICAL_LAYOUT_INTERNAL_H_
