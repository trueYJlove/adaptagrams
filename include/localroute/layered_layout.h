#ifndef LOCALROUTE_INCLUDE_LOCALROUTE_LAYERED_LAYOUT_H_
#define LOCALROUTE_INCLUDE_LOCALROUTE_LAYERED_LAYOUT_H_

#include <cstddef>
#include <unordered_map>
#include <utility>
#include <vector>

#include "localroute/local_route_solver.h"

namespace localroute {

struct BlockLayoutHint {
  bool pin_to_left_boundary = false;
  bool pin_to_right_boundary = false;
  bool is_flipped = false;
  bool locked = false;
  Id area_id = 0;
  double label_top_pad = 0.0;
  double label_bottom_pad = 0.0;
  double label_left_pad = 0.0;
  double label_right_pad = 0.0;
};

struct LayoutConfig {
  double base_col_gap = 60.0;
  double wire_channel_step = 12.0;
  double max_col_gap = 180.0;
  double row_gap = 32.0;
  double dummy_track_height = 18.0;
  double self_loop_headroom = 24.0;
  double component_gap = 64.0;
  double area_padding = 24.0;
  double grid_snap = 5.0;
  int max_crossing_sweeps = 12;
  std::size_t max_total_nodes_budget = 6000;
  bool pull_sources_right = true;
  bool align_sinks_right = false;
  bool respect_areas = true;
  bool align_ports_straight = true;
};

struct LayoutResult {
  bool skipped_due_to_budget = false;
  std::vector<std::pair<Id, Rect>> block_rects;
  std::vector<std::pair<Id, Rect>> area_rects;
  std::size_t layer_count = 0;
  std::size_t feedback_edges_reversed = 0;
  std::size_t crossings_before = 0;
  std::size_t crossings_after = 0;
  double elapsed_ms = 0.0;
};

LayoutResult ComputeLayeredLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg = {});

}  // namespace localroute

#endif  // LOCALROUTE_INCLUDE_LOCALROUTE_LAYERED_LAYOUT_H_
