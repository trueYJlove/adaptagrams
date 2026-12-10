// Internal data structures and stage contracts shared across layered
// layering, crossing reduction/placement, and orthogonal corridor routing.
// See docs/guide/08_layered_auto_arrange.md

#ifndef LOCALROUTE_SRC_LAYERED_LAYOUT_INTERNAL_H_
#define LOCALROUTE_SRC_LAYERED_LAYOUT_INTERNAL_H_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

#include "localroute/layered_layout.h"

namespace localroute {
namespace layered_detail {

// Classifies a pin's effective vertical side (-1 North, 0 E/W, +1 South).
inline int ClassifyNorthSouthSide(unsigned dirs, double pin_y) {
  const bool has_ns = (dirs & (kUp | kDown)) != 0;
  const bool has_ew = (dirs & (kLeft | kRight)) != 0;
  if (!has_ns) {
    return 0;
  }
  if (!has_ew) {
    return ((dirs & kUp) != 0 && ((dirs & kDown) == 0 || pin_y <= 0.5)) ? -1
                                                                        : 1;
  }
  if ((dirs & kUp) != 0 && pin_y <= 0.05) {
    return -1;
  }
  if ((dirs & kDown) != 0 && pin_y >= 0.95) {
    return 1;
  }
  return 0;
}

struct NorthSouthClearanceParams {
  double obs_clear = 0.0;
  double min_stub = 8.0;
  double pref_stub = 16.0;
  double ns_port_pad = 16.0;
};

// Shared vertical clearance thresholds ensuring layering N/S padding >=
// post-BK lead-out stub requirements >= router turn-range viability.
inline NorthSouthClearanceParams ComputeNorthSouthClearanceParams(
    const LayoutConfig& cfg) {
  NorthSouthClearanceParams p;
  p.obs_clear = std::max(0.0, cfg.obstacle_buffer);
  p.pref_stub = std::max({16.0, cfg.corridor_end_clearance, p.obs_clear + 8.0});
  p.min_stub = std::max(
      8.0, std::min(p.pref_stub, p.obs_clear > 0.0 ? p.obs_clear : 8.0));
  p.ns_port_pad = std::max(p.pref_stub, p.min_stub + p.obs_clear);
  return p;
}

struct SubNode {
  Id orig_id = 0;
  double width = 0.0;
  double height = 0.0;
  bool pin_to_left_boundary = false;
  bool pin_to_right_boundary = false;
  bool is_flipped = false;
  bool has_self_loop = false;
  bool is_state_or_delay = false;
  bool allow_auto_flip = true;
  bool is_supernode = false;
  bool has_orig_pos = false;
  double orig_center_y = 0.0;
  double min_content_width = 0.0;
  double label_top_pad = 0.0;
  double label_bottom_pad = 0.0;
  double label_left_pad = 0.0;
  double label_right_pad = 0.0;
};

struct SubEdge {
  Id orig_id = 0;
  std::size_t src_idx = 0;
  std::size_t dst_idx = 0;
  Id src_pin_id = 0;
  Id dst_pin_id = 0;
  double src_pin_x = 1.0;
  double dst_pin_x = 0.0;
  double src_pin_y = 0.5;
  double dst_pin_y = 0.5;
  unsigned src_dirs = 0;
  unsigned dst_dirs = 0;
  std::uint64_t net_key = 0;
  double label_width = 0.0;
  double label_height = 0.0;
};

struct LocalEdge {
  Id orig_id = 0;
  std::size_t u = 0;
  std::size_t v = 0;
  Id src_pin_id = 0;
  Id dst_pin_id = 0;
  double u_pin_x = 1.0;
  double v_pin_x = 0.0;
  double u_pin_y = 0.5;
  double v_pin_y = 0.5;
  unsigned u_dirs = 0;
  unsigned v_dirs = 0;
  std::uint64_t net_key = 0;
  double label_width = 0.0;
  int fb_score = 0;
  bool reversed = false;
  bool is_feedback_chain_internal = false;
  bool is_feedback_turnaround = false;
};

struct LayeredNode {
  bool is_dummy = false;
  std::size_t local_node_idx = 0;  // valid if !is_dummy
  Id tie_id = 0;
  bool is_feedback = false;
  bool is_feedback_chain = false;
  bool has_orig_pos = false;
  double orig_center_y = 0.0;
  std::uint64_t dummy_net_key = 0;
  std::size_t layer = 0;
  std::size_t order = 0;
  double width = 0.0;
  double height = 0.0;
  double top_ext = 0.0;
  double bot_ext = 0.0;
  double left_pad = 0.0;
  double right_pad = 0.0;
  double x = 0.0;
  double y = 0.0;
  double occ_t = 0.0;
  double occ_b = 0.0;
  double occ_h = 0.0;
};

struct SegEdge {
  std::size_t left_lnode = 0;
  std::size_t right_lnode = 0;
  double left_pin_x = 1.0;
  double right_pin_x = 0.0;
  double left_pin_y = 0.5;
  double right_pin_y = 0.5;
  int left_ns_side = 0;   // -1 North, 0 E/W, +1 South
  int right_ns_side = 0;  // -1 North, 0 E/W, +1 South
  bool is_feedback_seg = false;
  std::uint64_t net_key = 0;
  double label_width = 0.0;
};

struct LayerDummySlot {
  std::size_t dummy_id = 0;
  std::size_t layer = 0;
  std::uint64_t net_key = 0;
  double y_rel = 0.0;  // Dummy center Y relative to subgraph (before dx/dy).
  double height = 18.0;
};

struct GlobalBusRouteInfo {
  std::uint64_t net_key = 0;
  Id src_block = 0;
  Id src_pin = 0;
  std::size_t src_layer = 0;
  double bus_y_rel = 0.0;  // Horizontal bus track Y relative to subgraph.
  bool route_top = true;
  std::vector<Id> edge_ids;
};

struct RoutedEdgePlan {
  Id conn_id = 0;
  Id src_block = 0;
  Id src_pin = 0;
  Id dst_block = 0;
  Id dst_pin = 0;
  std::uint64_t net_key = 0;
  std::size_t src_layer = 0;
  std::size_t dst_layer = 0;
  bool is_global_bus = false;
  bool is_reverse_corridor = false;
  std::vector<std::size_t> dummy_slot_indices;
};

struct ComponentRoutePlan {
  // Block IDs belonging to each column (excluding Area supernodes).
  std::vector<std::vector<Id>> layer_real_blocks;
  // Area supernode IDs in each column (used for column bounds/bands only).
  std::vector<std::vector<Id>> layer_supernode_areas;
  std::vector<LayerDummySlot> dummies;
  std::vector<GlobalBusRouteInfo> global_buses;
  std::vector<RoutedEdgePlan> edges;
  // Final world transform from SubLayoutOutput coordinates to world space.
  double offset_x = 0.0;
  double offset_y = 0.0;
};

struct ComponentLayeringResult {
  bool skipped_due_to_budget = false;
  std::vector<LocalEdge> cedges;
  std::vector<std::size_t> layer;
  std::size_t max_layer = 0;
  std::size_t num_layers = 0;
  std::vector<bool> is_feedback_node;
  std::vector<bool> is_feedback_chain_node;
  std::vector<std::size_t> flipped_local_indices;
  std::vector<std::uint64_t> global_bus_order;
  std::unordered_map<std::uint64_t, std::size_t> global_bus_set_map;
  std::vector<LayeredNode> lnodes;
  std::vector<std::vector<std::size_t>> layers;
  std::vector<SegEdge> seg_edges;
  std::vector<std::vector<std::size_t>> edge_dummy_lnodes;
  std::size_t feedback_edges_reversed = 0;
  std::size_t dummy_node_count = 0;
  std::size_t global_bus_net_count = 0;
};

// Horizontally mirrors block pins matching canvas::core::TransformBlockPins:
// pin.x = 1.0 - pin.x, kLeft <-> kRight swapped, kUp/kDown/pin.y/id preserved.
std::vector<Pin> FlipBlockPinsHorizontal(const std::vector<Pin>& pins);

// Runs Delay-aware semantic FAS, conservative clockwise pure-feedback chain
// detection + horizontal pin mirroring, Network Simplex (N <= 2000) or reverse-
// topological right-push (N > 2000) layering, global bus detection, and shared
// NetKey dummy insertion for a single connected component.
ComponentLayeringResult RunComponentLayering(
    const std::vector<SubNode>& nodes, const std::vector<SubEdge>& edges,
    const std::vector<std::size_t>& comp_node_indices,
    const std::vector<std::size_t>& comp_edge_indices, const LayoutConfig& cfg,
    std::size_t used_budget_nodes, std::size_t budget_limit,
    bool emit_route_plans);

// Runs North/South port proxy preprocessing, hyperedge-span crossing reduction
// with orig_center_y tie-breaking, and 2020 errata size- & port-aware
// Brandes-Kopf 4-way vertical coordinate assignment for a layered component.
void RunComponentOrderingAndPlacement(const LayoutConfig& cfg,
                                      std::size_t real_node_count,
                                      int max_sweeps, double row_gap,
                                      ComponentLayeringResult* layered,
                                      std::size_t* crossings_before_out,
                                      std::size_t* crossings_after_out);

// Routes all eligible standard DAG edges inside finalized post-snap columns
// using O(E log E) interval graph coloring per corridor net_key, plus
// peripheral bus tracks for high-fanout global nets and adjacent reversed
// feedback corridor segments.
void RouteLayeredCorridors(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, Rect>& final_area_rects,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::vector<ComponentRoutePlan>& plans,
    const std::vector<Id>& non_layered_conn_ids, const LayoutConfig& cfg,
    std::vector<std::pair<Id, std::vector<Point>>>* layered_routes_out,
    std::vector<Id>* fallback_out);

}  // namespace layered_detail
}  // namespace localroute

#endif  // LOCALROUTE_SRC_LAYERED_LAYOUT_INTERNAL_H_
