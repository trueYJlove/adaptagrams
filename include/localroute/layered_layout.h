// Public API, configuration, and result types for the L0 Sugiyama layered
// auto-arrange engine (pure-signal flow graphs and partial-layout resolution).
// See docs/guide/08_layered_auto_arrange.md

#ifndef LOCALROUTE_INCLUDE_LOCALROUTE_LAYERED_LAYOUT_H_
#define LOCALROUTE_INCLUDE_LOCALROUTE_LAYERED_LAYOUT_H_

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

#include "localroute/local_route_solver.h"

namespace localroute {

enum class LayoutPhysicalDomain {
  kNone = 0,
  kElectrical,
  kMechanical,
  kThermal,
  kTwoPhase,
};

enum class ElectricalRole {
  kAuto = 0,
  kGroundRef,         // Explicit ground/reference node
  kPowerRail,         // Power rail/positive bus
  kSource,            // Independent or controlled source
  kIsolationBarrier,  // Transformer/optocoupler isolation barrier
  kThreePhaseBundle,  // Three-phase component (A/B/C order-preserving)
  kSensor,            // Voltage/current sensor
  kLoad,              // Terminal load element
  kBusbar,            // Explicit linear busbar (resizable + sliding pins)
  kTransmissionLine,  // Series transmission line / feeder segment
  kBreakerSwitch,     // Circuit breaker / disconnector / bay switch
  kFaultBranch,       // Shunt fault or grounding branch
};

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

  // V3 extensions (all default-initialized for full V2 compatibility).
  Id parent_area_id = 0;
  bool is_state_or_delay = false;
  bool allow_auto_flip = true;
  bool has_orig_pos = false;
  double orig_center_y = 0.0;
  double min_content_width = 0.0;

  // Physical / electrical layout extensions (Phase E0-E2).
  bool is_physical = false;
  LayoutPhysicalDomain physical_domain = LayoutPhysicalDomain::kNone;
  LayoutPhysicalDomain secondary_physical_domain = LayoutPhysicalDomain::kNone;
  ElectricalRole electrical_role = ElectricalRole::kAuto;
  int quarter_turns = 0;  // Current 0..3 clockwise 90-degree rotation state.
  std::uint8_t allowed_orientations_mask =
      0x01;  // bit[0..3]=0/90/180/270, bit[4..7]=flipped+0/90/180/270
  bool orientation_locked = false;
  bool allow_port_side_reassign = false;

  // Busbar / Power-Grid SLD extensions (Phase S0-S3).
  bool is_busbar = false;
  bool allow_busbar_resize = true;
  bool allow_busbar_pin_slide = true;
  double min_busbar_span = 56.0;
  double busbar_pin_spacing = 24.0;
  double voltage_level_kv = 0.0;
  Id substation_group_id = 0;
};

struct EdgeLayoutHint {
  double label_width = 0.0;
  double label_height = 0.0;
  bool is_physical = false;
  LayoutPhysicalDomain physical_domain = LayoutPhysicalDomain::kNone;
  int phase_index = -1;  // Three-phase index: 0=A, 1=B, 2=C, -1=none.
};

struct LayoutConfig {
  double base_col_gap = 60.0;
  double wire_channel_step = 12.0;
  double max_col_gap = 360.0;
  double row_gap = 32.0;
  double dummy_track_height = 18.0;
  double self_loop_headroom = 24.0;
  double component_gap = 64.0;
  double area_padding = 24.0;
  double grid_snap = 5.0;
  int max_crossing_sweeps = 12;
  std::size_t max_total_nodes_budget = 60000;
  bool pull_sources_right = true;
  bool align_sinks_right = false;
  bool respect_areas = true;
  bool align_ports_straight = true;

  // V3 extensions.
  double corridor_end_clearance = 14.0;
  double obstacle_buffer = 8.0;
  bool enable_shared_net_dummies = true;
  std::size_t global_net_fanout_threshold = 15;
  bool enable_layered_channel_routing = true;
  bool enable_network_simplex_layering = true;
  bool enable_port_aware_bk = true;
  bool auto_flip_feedback = true;
  bool preserve_mental_map_ties = true;
  bool enable_quality_gate = false;
  bool resize_to_fit_content = false;
  int max_area_nesting_depth = 3;
  // Target width/height aspect ratio for 2D shelf packing when a subgraph has
  // multiple disconnected components (> 2). Set <= 0.0 to stack in a single
  // vertical column.
  double target_component_aspect_ratio = 1.6;

  // Electrical / hybrid layout extensions (Phase E0-E2).
  bool flow_right_to_left = false;
  bool enable_electrical_layout = true;
  bool auto_rotate_physical_components = false;
  std::size_t rail_fanout_threshold = 6;
  std::size_t ladder_max_blocks = 120;

  // Busbar / Power-Grid SLD extensions (Phase S0-S3).
  bool enable_busbar_sld_layout = true;
  std::size_t sld_exact_grid_max_buses = 80;
  double sld_busbar_end_margin = 16.0;
  double sld_busbar_pin_spacing = 24.0;
};

struct LayoutQualityMetrics {
  std::size_t overlapping_block_pairs = 0;
  std::size_t estimated_crossings = 0;
  std::size_t estimated_bends = 0;
  double total_wire_length = 0.0;
};

struct LayoutResult {
  bool skipped_due_to_budget = false;
  bool skipped_by_quality_gate = false;
  std::vector<std::pair<Id, Rect>> block_rects;
  std::vector<std::pair<Id, bool>> block_flipped_states;
  std::vector<std::pair<Id, std::vector<Pin>>> block_updated_pins;
  std::vector<std::pair<Id, Rect>> area_rects;
  std::vector<std::pair<Id, std::vector<Point>>> layered_routes;
  std::vector<Id> fallback_route_conns;
  LayoutQualityMetrics quality_before;
  LayoutQualityMetrics quality_after;
  std::size_t layer_count = 0;
  std::size_t feedback_edges_reversed = 0;
  std::size_t crossings_before = 0;
  std::size_t crossings_after = 0;
  std::size_t dummy_node_count = 0;
  std::size_t global_bus_net_count = 0;
  double elapsed_ms = 0.0;
  std::vector<std::pair<Id, int>> block_quarter_turns;
  RouteMethod primary_route_method = RouteMethod::kLayered;
  std::unordered_map<Id, RouteMethod> route_methods;
};

// Runs the full L0 Sugiyama pipeline (FAS -> layering -> crossing reduction
// -> Brandes-Kopf Y placement -> corridor routing). Mirrors coordinates when
// cfg.flow_right_to_left is set so RTL reuses the exact LTR solver.
LayoutResult ComputeLayeredLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg = {},
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints = {},
    const std::unordered_map<Id, Id>& area_parent_map = {});

// Resolves collisions between an already-arranged movable block set and
// strictly immovable fixed obstacles using a 2-tier strategy:
// - Tier 1: Nearest collision-free rigid translation preserving column
//   alignment (returns true and translates layered_routes by the same delta).
// - Tier 2: Dense-canvas per-block obstacle avoidance keeping fixed_obstacles
//   stationary and allowing blocks to leap across narrow unplaceable gaps
//   (clears layered_routes for connector fallback and returns false).
bool ResolvePartialLayoutAgainstFixedObstacles(
    std::vector<std::pair<Id, Rect>>* block_rects,
    std::vector<std::pair<Id, std::vector<Point>>>* layered_routes,
    const std::vector<Rect>& fixed_obstacles,
    const LayoutConfig& cfg = {});

}  // namespace localroute

#endif  // LOCALROUTE_INCLUDE_LOCALROUTE_LAYERED_LAYOUT_H_
