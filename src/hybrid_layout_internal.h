// Shared context and stage interfaces for the hybrid dual-zone layout
// coordinator (upper physical plant + lower signal control + corridor).
// See docs/guide/09_electrical_and_hybrid_layout.md

#ifndef LOCALROUTE_HYBRID_LAYOUT_INTERNAL_H_
#define LOCALROUTE_HYBRID_LAYOUT_INTERNAL_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "electrical_placement_solvers.h"
#include "geometry_utils.h"
#include "layout_common_internal.h"
#include "localroute/electrical_layout.h"
#include "localroute/spatial_grid_index.h"

namespace localroute {
namespace hybrid_detail {

inline double SanitizeNonNeg(double v, double fallback = 0.0) {
  return std::isfinite(v) ? std::max(0.0, v) : fallback;
}

inline double SanitizePos(double v, double fallback) {
  return (std::isfinite(v) && v > 0.0) ? v : fallback;
}

inline double SnapOutward(double v, double grid, bool negative_dir) {
  if (!std::isfinite(grid) || !(grid > 0.0) || !std::isfinite(v)) {
    return v;
  }
  return negative_dir ? (std::floor(v / grid + 1e-9) * grid)
                      : (std::ceil(v / grid - 1e-9) * grid);
}

inline Rect MakePaddedBox(const Rect& r, const BlockLayoutHint& h, double buf) {
  return electrical_detail::MakeLabelPaddedRect(r, h, SanitizeNonNeg(buf));
}

inline Rect UnwrapPaddedRect(const Rect& padded, const BlockLayoutHint& h,
                             double buf) {
  const double lp = SanitizeNonNeg(h.label_left_pad);
  const double rp = SanitizeNonNeg(h.label_right_pad);
  const double tp = SanitizeNonNeg(h.label_top_pad);
  const double bp = SanitizeNonNeg(h.label_bottom_pad);
  const double b = SanitizeNonNeg(buf);
  return {padded.l + lp + b, padded.t + tp + b, padded.r - rp - b,
          padded.b - bp - b};
}

inline bool PaddedBoxesOverlap(const Rect& a, const Rect& b) {
  return StrictBoxesOverlap(a, b, -1e-6);
}

double ComputeTerminalBuf(const SpatialGridIndex& index,
                          const std::unordered_map<Id, Rect>& rects,
                          const Conn& c, Point pin_pt, double base_buffer);

bool ValidateAndSimplifyHybridRoute(const SpatialGridIndex& index,
                                    const std::unordered_map<Id, Block>& blocks,
                                    const std::unordered_map<Id, Rect>& rects,
                                    const Conn& c, double base_buffer,
                                    std::vector<Point>* points);

std::size_t ComputePeakIntervalTracks(
    std::vector<std::pair<double, double>>* intervals, double track_step);

struct HybridLayoutParams {
  double safe_grid_snap = 0.0;
  double obs_buf = 8.0;
  double safe_corridor_end = 14.0;
  double safe_wire_step = 12.0;
  double safe_row_gap = 32.0;
  double safe_comp_gap = 64.0;
  double safe_area_pad = 24.0;
  double stub_dist = 14.0;
  double track_step = 12.0;
  double track_pitch = 12.0;
};

struct HybridLayoutContext {
  HybridLayoutContext(
      const std::unordered_map<Id, Block>& in_blocks,
      const std::unordered_map<Id, Conn>& in_conns,
      const std::unordered_map<Id, BlockLayoutHint>& in_hints,
      const LayoutConfig& in_cfg,
      const std::unordered_map<Id, EdgeLayoutHint>& in_edge_hints,
      const std::unordered_map<Id, Id>& in_area_parent_map,
      const HybridLayoutParams& in_params)
      : blocks(in_blocks),
        conns(in_conns),
        hints(in_hints),
        cfg(in_cfg),
        edge_hints(in_edge_hints),
        area_parent_map(in_area_parent_map),
        params(in_params) {}

  const std::unordered_map<Id, Block>& blocks;
  const std::unordered_map<Id, Conn>& conns;
  const std::unordered_map<Id, BlockLayoutHint>& hints;
  const LayoutConfig& cfg;
  const std::unordered_map<Id, EdgeLayoutHint>& edge_hints;
  const std::unordered_map<Id, Id>& area_parent_map;
  HybridLayoutParams params;

  // Stage 1: domain partition
  std::unordered_set<Id> phys_block_set;
  std::unordered_set<Id> ctrl_block_set;
  std::unordered_map<Id, Conn> phys_conns;
  std::unordered_map<Id, Conn> ctrl_conns;
  std::vector<Id> cross_conn_ids;

  // Stage 2: upper physical zone & cross-domain anchor analysis
  std::vector<Rect> locked_ctrl_padded;
  LayoutResult phys_res;
  std::unordered_map<Id, Block> working_blocks;
  std::unordered_map<Id, Rect> final_rects;
  std::vector<Rect> upper_padded_obstacles;
  Rect phys_padded_bbox{};
  bool has_phys_bbox = false;
  bool has_phys_busbar = false;
  Point phys_center{0.0, 0.0};

  double sense_x_sum = 0.0;
  std::size_t sense_cnt = 0;
  double drive_x_sum = 0.0;
  std::size_t drive_cnt = 0;
  std::unordered_map<Id, std::size_t> ctrl_in_deg;
  std::unordered_map<Id, std::size_t> ctrl_out_to_ctrl;
  std::unordered_map<Id, std::vector<Id>> ctrl_out_to_phys;
  std::unordered_set<Id> sense_ctrl_nodes;
  std::unordered_set<Id> drive_ctrl_nodes;
  std::unordered_set<Id> loop_drive_nodes;
  bool has_closed_loop_path = false;

  // Stage 3: open-loop excitation docking & RTL switch
  std::unordered_set<Id> docked_ctrl_set;
  std::vector<std::pair<Id, Rect>> docked_rects;
  std::vector<std::pair<Id, bool>> docked_flipped_states;
  std::vector<std::pair<Id, std::vector<Pin>>> docked_updated_pins;
  LayoutConfig ctrl_cfg;
  double upper_pad_b = 0.0;
  bool has_upper_b = false;
  Rect upper_escape_bbox{};
  bool has_upper_escape_bbox = false;

  // Stage 4: lower control zone
  std::unordered_set<Id> rem_ctrl_set;
  std::unordered_map<Id, Conn> rem_ctrl_conns;
  LayoutResult ctrl_res;
  std::vector<std::pair<Id, Rect>> shifted_ctrl_rects;
  std::vector<std::pair<Id, std::vector<Point>>> shifted_ctrl_routes;
  std::vector<std::pair<Id, Rect>> shifted_ctrl_areas;
  double corridor_lo_y = 0.0;
  double corridor_hi_y = 0.0;

  BlockLayoutHint GetHint(Id bid) const { return HintOrDefault(hints, bid); }

  EdgeLayoutHint GetEdgeHint(Id cid) const {
    const auto it = edge_hints.find(cid);
    return (it != edge_hints.end()) ? it->second : EdgeLayoutHint{};
  }
};

// Stage 4 entry (implemented in hybrid_layout_control_zone.cc).
// Returns false when layout was aborted due to budget exhaustion.
bool ArrangeControlLowerZone(HybridLayoutContext* ctx, std::size_t spare_nodes);

// Stage 5 entry (implemented in hybrid_layout_corridor.cc).
void RouteHybridCorridorAndFinalize(HybridLayoutContext* ctx,
                                    LayoutResult* result);

inline void ApplyUpdatedPins(
    HybridLayoutContext* ctx,
    const std::vector<std::pair<Id, std::vector<Pin>>>& updated_pins) {
  for (const auto& pu : updated_pins) {
    auto it = ctx->working_blocks.find(pu.first);
    if (it != ctx->working_blocks.end()) {
      it->second.pins = pu.second;
    }
  }
}

}  // namespace hybrid_detail
}  // namespace localroute

#endif  // LOCALROUTE_HYBRID_LAYOUT_INTERNAL_H_
