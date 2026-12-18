// Shared types, scale thresholds, and stage declarations for Track C
// busbar SLD layout (ring grid, substation bay, provincial grid, and pins).
// See docs/guide/10_busbar_sld_layout.md

#ifndef LOCALROUTE_SRC_BUSBAR_SLD_INTERNAL_H_
#define LOCALROUTE_SRC_BUSBAR_SLD_INTERNAL_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "geometry_utils.h"
#include "layout_common_internal.h"
#include "localroute/electrical_layout.h"

namespace localroute {
namespace sld_detail {

constexpr std::size_t kTrackCExactGridMaxNodes = 400;

using localroute::FiniteOr;
using localroute::OrderedDoubleLess;

inline Rect SanitizeRect(Rect r) {
  const double l = FiniteOr(r.l, 0.0);
  const double t = FiniteOr(r.t, 0.0);
  const double w = std::max(1.0, FiniteOr(r.r - l, 1.0));
  const double h = std::max(1.0, FiniteOr(r.b - t, 1.0));
  return {l, t, l + w, t + h};
}

inline Rect MakeBusbarRect(double cx, double cy, const Rect& orig_r, bool vert,
                           double min_span = 56.0) {
  const double thick =
      std::clamp(std::min(orig_r.r - orig_r.l, orig_r.b - orig_r.t), 4.0, 24.0);
  const double span =
      std::max(min_span, std::max(orig_r.r - orig_r.l, orig_r.b - orig_r.t));
  const double w = vert ? thick : span;
  const double h = vert ? span : thick;
  return {cx - 0.5 * w, cy - 0.5 * h, cx + 0.5 * w, cy + 0.5 * h};
}

inline double SnapCoord(double v, double grid) {
  return std::isfinite(v) ? localroute::SnapVal(v, grid) : 0.0;
}

inline unsigned PrimaryDir(unsigned dirs) {
  return localroute::PrimaryPinDir(dirs);
}

using localroute::DirUnitVector;
using localroute::IdPairHash;
using localroute::NormalizeQuarterTurns;

struct IncidentEdge {
  Id cid = 0;
  Id peer = 0;
  Id my_pin = 0;
  Id peer_pin = 0;
  int phase_index = -1;
};

struct PinSlot {
  Id pin_id = 0;
  double t_ideal = 0.0;
  double t_final = 0.0;
  bool is_positive_side = false;  // false: kUp/kLeft, true: kDown/kRight
  bool is_local_aligned = false;
  int phase = -1;
  Id peer_block = 0;
};

struct BayTapFeeder {
  Id anchor_block = 0;
  Id first_feeder_block = 0;
  std::vector<Id> members;
  double tap_slot_pos = 0.0;
};

struct SubstationBay {
  std::vector<Id> series_blocks;  // ordered from bus_top -> bus_bot
  std::vector<BayTapFeeder> tap_feeders;
  bool is_bus_coupler = false;
  int breaker_count = 0;
  int isolation_count = 0;
};

struct MeasuredRadialTree {
  double width_along_parent = 0.0;
  double depth = 0.0;
  double ox = 0.0;
  double oy = 1.0;
};

struct RadialSubtreeOptions {
  double stub_gap = 16.0;
  double item_gap = 16.0;
  double pin_space = 0.0;
  double min_span_floor = 32.0;
  double grid = 0.0;
  bool compute_parent_half = false;
  bool enforce_d1_pin_space = false;
  bool respect_allow_busbar_resize = false;
  bool snap_coords = false;
};

MeasuredRadialTree LayoutRadialSubtree(
    Id root_anchor, const std::vector<Id>& members, double ox, double oy,
    bool place_only, double ax, double ay, const RadialSubtreeOptions& opts,
    const std::unordered_set<Id>& busbar_set,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncidentEdge>>& adj,
    const LayoutConfig& cfg, std::unordered_map<Id, bool>* bus_vertical,
    std::unordered_map<Id, Rect>* final_rects,
    std::unordered_map<Id, Block>* working_blocks,
    std::unordered_map<Id, int>* chosen_qts);

struct SubstationBusRadial {
  Id first_node = 0;
  std::vector<Id> members;
};

struct SubstationBayCluster {
  Id bus_top = 0;
  Id bus_bot = 0;
  std::vector<SubstationBay> bays;
  std::vector<SubstationBusRadial> top_bus_radials;
  std::vector<SubstationBusRadial> bot_bus_radials;
};

void EnforceBoundedMinSpacing1D(std::vector<double>* pos, double spacing,
                                double lo, double hi);

bool IsQuarterTurnAllowed(const BlockLayoutHint& h, int cand_qt,
                          const LayoutConfig& cfg);

int ResolveAllowedQuarterTurn(const BlockLayoutHint& h, int target_qt,
                              const LayoutConfig& cfg);

bool IsBusbarVerticalAtQt(const Block& orig_blk, const BlockLayoutHint& h,
                          int target_qt);

int ChooseBusbarQuarterTurn(const Block& orig_blk, const BlockLayoutHint& h,
                            bool prefer_vertical, const LayoutConfig& cfg);

int ChooseBestQuarterTurns(
    const Block& orig_blk, const BlockLayoutHint& hint,
    const std::vector<std::pair<Id, std::pair<double, double>>>& pin_targets,
    int fallback_qt, const LayoutConfig& cfg);

void ApplyBlockOrientation(Id bid, int target_qt,
                           const std::unordered_map<Id, Block>& orig_blocks,
                           const std::unordered_map<Id, BlockLayoutHint>& hints,
                           const LayoutConfig& cfg,
                           std::unordered_map<Id, Block>* working_blocks,
                           std::unordered_map<Id, int>* chosen_qts);

std::pair<double, double> OrientedDims(
    Id bid, int target_qt, const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg);

void SolveBusbarResizingAndPins(
    Id bus_id, int target_qt, const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncidentEdge>>& adj,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, Block>& working_blocks,
    const LayoutConfig& cfg, Rect* bus_rect_inout,
    std::vector<Pin>* bus_pins_out, bool allow_expand_override = true,
    bool clamp_unaligned_face = true);

bool HasPaddedRectOverlap(const std::vector<Id>& comp_nodes,
                          const std::unordered_map<Id, Rect>& final_rects,
                          double pad);

Rect ResolveComponentOverlapsAndReprojectBuses(
    const std::vector<Id>& comp_nodes, const std::vector<Id>& comp_buses,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncidentEdge>>& adj,
    const std::unordered_map<Id, int>& chosen_qts,
    const std::unordered_map<Id, bool>& bus_vertical, const LayoutConfig& cfg,
    double obs_buf, std::unordered_map<Id, Rect>* final_rects,
    std::unordered_map<Id, Block>* working_blocks,
    const std::function<bool(Id)>& clamp_face_fn = nullptr,
    const std::function<void()>& post_vpsc_fn = nullptr,
    const std::function<void()>& post_reproject_fn = nullptr);

bool TryLayoutSubstationBayMode2(
    const std::vector<Id>& comp_nodes, const std::vector<Id>& comp_buses,
    const std::unordered_set<Id>& busbar_set,
    const std::unordered_map<Id, std::vector<Id>>& uniq_nbrs,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncidentEdge>>& adj,
    const LayoutConfig& cfg, double origin_x, double origin_y,
    std::unordered_map<Id, Rect>* final_rects,
    std::unordered_map<Id, Block>* working_blocks,
    std::unordered_map<Id, int>* chosen_qts, Rect* comp_bbox_out,
    const std::unordered_map<Id, std::size_t>* external_deg = nullptr,
    const std::unordered_map<Id, std::pair<double, double>>* external_peer_dir =
        nullptr,
    std::unordered_set<Id>* mode2_main_rails_out = nullptr);

bool LayoutSingleComponent(
    const std::vector<Id>& comp_nodes, const std::unordered_set<Id>& busbar_set,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncidentEdge>>& adj,
    const LayoutConfig& cfg, double origin_x, double origin_y,
    std::unordered_map<Id, Rect>* final_rects,
    std::unordered_map<Id, Block>* working_blocks,
    std::unordered_map<Id, int>* chosen_qts, Rect* comp_bbox_out,
    const std::unordered_map<Id, std::size_t>* external_deg = nullptr,
    std::unordered_set<Id>* mode2_main_rails_out = nullptr,
    const std::unordered_map<Id, std::pair<double, double>>* external_peer_dir =
        nullptr);

}  // namespace sld_detail
}  // namespace localroute

#endif  // LOCALROUTE_SRC_BUSBAR_SLD_INTERNAL_H_
