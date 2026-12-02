#ifndef LOCALROUTE_SRC_LAYERED_LAYOUT_INTERNAL_H_
#define LOCALROUTE_SRC_LAYERED_LAYOUT_INTERNAL_H_

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "localroute/layered_layout.h"

namespace localroute {
namespace layered_detail {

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
  double src_pin_y = 0.5;
  double dst_pin_y = 0.5;
  unsigned src_dirs = 0;
  unsigned dst_dirs = 0;
  std::uint64_t net_key = 0;
  double label_width = 0.0;
  double label_height = 0.0;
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
  std::vector<std::size_t> dummy_slot_indices;  // Indices into ComponentRoutePlan::dummies.
};

struct ComponentRoutePlan {
  // Block IDs belonging to each column (excluding Area supernodes).
  std::vector<std::vector<Id>> layer_real_blocks;
  std::vector<LayerDummySlot> dummies;
  std::vector<GlobalBusRouteInfo> global_buses;
  std::vector<RoutedEdgePlan> edges;
  // Final world transform from SubLayoutOutput coordinates to world space.
  double offset_x = 0.0;
  double offset_y = 0.0;
};

// Routes all eligible standard DAG edges inside finalized post-snap columns
// using O(E log E) interval graph coloring per corridor net_key, plus
// peripheral bus tracks for high-fanout global nets. Non-eligible or geometrically
// tight edges are pushed into fallback_out.
void RouteLayeredCorridors(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::vector<ComponentRoutePlan>& plans,
    const std::vector<Id>& non_layered_conn_ids,
    const LayoutConfig& cfg,
    std::vector<std::pair<Id, std::vector<Point>>>* layered_routes_out,
    std::vector<Id>* fallback_out);

}  // namespace layered_detail
}  // namespace localroute

#endif  // LOCALROUTE_SRC_LAYERED_LAYOUT_INTERNAL_H_
