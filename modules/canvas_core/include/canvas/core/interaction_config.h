// Declares InteractionConfig toggles, snapping tolerances, and crossing styles.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#ifndef LOCALROUTE_MODULES_CANVAS_CORE_INCLUDE_CANVAS_CORE_INTERACTION_CONFIG_H_
#define LOCALROUTE_MODULES_CANVAS_CORE_INCLUDE_CANVAS_CORE_INTERACTION_CONFIG_H_

#include <cstddef>

#include "canvas/core/theme_config.h"
#include "localroute/layered_layout.h"
#include "localroute/local_route_solver.h"

namespace canvas::core {

enum class MarqueeSelectionPolicy { kIntersection, kContainment };
enum class CrossStyle { kTunnel, kHop, kNone };
enum class MinimapMode { kAuto = 0, kAlways = 1, kOff = 2 };

struct InteractionConfig {
  static constexpr std::size_t kUndoStackLimit = 101;

  // Calibration #2: marquee block/wire selection policy switch.
  MarqueeSelectionPolicy block_selection =
      MarqueeSelectionPolicy::kIntersection;
  MarqueeSelectionPolicy wire_selection = MarqueeSelectionPolicy::kIntersection;

  // Calibration #5: hit regions, lead-out, dynamic edge & pre-connect tolerances.
  double port_hit_radius_px = ThemeTokens::kPortHitRadiusPx;
  double narrow_block_hit_outset_px = ThemeTokens::kNarrowBlockHitOutsetPx;
  double resize_handle_px = ThemeTokens::kResizeHandlePx;
  double minimum_block_size_px = ThemeTokens::kMinimumBlockSizePx;
  double minimum_lead_out_world_px = ThemeTokens::kLeadOutWorldPx;
  double preferred_pin_stub_world_px = 20.0;
  double minimum_destination_stub_world_px = 16.0;
  double dangling_endpoint_radius_px = ThemeTokens::kDanglingEndpointRadiusPx;
  double preconnect_tolerance_px = ThemeTokens::kPreconnectTolerancePx;
  double dynamic_edge_band_px = ThemeTokens::kDynamicEdgeBandPx;
  double wire_segment_hit_px = ThemeTokens::kWireSegmentHitPx;
  double wire_vertex_hit_px = ThemeTokens::kWireVertexHitPx;
  double line_endpoint_handle_radius_px =
      ThemeTokens::kLineEndpointHandleRadiusPx;

  // Calibration #6: 4-tier snapping tolerances, grid step, merge & hysteresis.
  double port_alignment_tolerance_px = 5.0;
  double smart_guide_tolerance_px = 6.0;
  double equal_spacing_tolerance_px = 6.0;
  double collinear_merge_tolerance_px = 5.0;
  double implicit_grid_world_px = ThemeTokens::kImplicitGridWorldPx;
  double snap_hysteresis_px = ThemeTokens::kSnapHysteresisPx;

  // Calibration #7: Action Bar hover expand/exit timing.
  int action_bar_expand_delay_ms = ThemeTokens::kActionBarExpandDelayMs;
  int action_bar_exit_grace_ms = ThemeTokens::kActionBarExitGraceMs;

  // Shared by JSON loading, programmatic updates and direct canvas binding.
  const char* InvalidRoutingOrTimingField() const {
    if (!localroute::Config::IsValidStubLength(preferred_pin_stub_world_px)) {
      return "preferred_pin_stub_world_px";
    }
    if (!localroute::Config::IsValidStubLength(
            minimum_destination_stub_world_px)) {
      return "minimum_destination_stub_world_px";
    }
    if (action_bar_expand_delay_ms < 0) return "action_bar_expand_delay_ms";
    if (action_bar_exit_grace_ms < 0) return "action_bar_exit_grace_ms";
    return nullptr;
  }

  // Calibration #8: mutually exclusive wheel mode & Space navigation.
  bool scroll_wheel_controls_zoom = true;
  double wheel_zoom_step = ThemeTokens::kWheelZoomStep;
  double wheel_pan_step_px = ThemeTokens::kWheelPanStepPx;
  double minimum_zoom = ThemeTokens::kMinimumZoom;
  double maximum_zoom = ThemeTokens::kMaximumZoom;
  double fit_padding_fraction = ThemeTokens::kFitPaddingFraction;
  double fit_padding_min_px = ThemeTokens::kFitPaddingMinPx;
  int minimap_delay_ms = ThemeTokens::kMinimapDelayMs;
  int fit_animation_ms = ThemeTokens::kFitAnimationMs;
  MinimapMode minimap_mode = MinimapMode::kAuto;
  std::size_t minimap_wire_limit = 3000;
  double minimap_width_px = ThemeTokens::kMinimapWidthPx;
  double minimap_height_px = ThemeTokens::kMinimapHeightPx;
  double keyboard_pan_step_px = ThemeTokens::kKeyboardPanStepPx;
  double keyboard_pan_page_fraction = ThemeTokens::kKeyboardPanPageFraction;
  double keyboard_nudge_world_px = ThemeTokens::kKeyboardNudgeWorldPx;
  double keyboard_nudge_shift_multiplier =
      ThemeTokens::kKeyboardNudgeShiftMultiplier;

  // Calibration #10: crossing mode and clipping geometry (never white masks).
  CrossStyle cross_style = CrossStyle::kTunnel;
  double tunnel_fade_length_px = ThemeTokens::kTunnelFadeLengthPx;
  double tunnel_half_gap_px = 3.0;
  bool crossing_vertical_under_horizontal = true;
  // Applied exclusively to CrossStyle::kHop (kTunnel uses adaptive fade clip).
  double hop_corner_clearance_px = ThemeTokens::kHopCornerClearancePx;
  double line_hop_radius_px = ThemeTokens::kLineHopRadiusPx;

  // Calibration #12: repeated paste world offset and 60 Hz edge scroll curve.
  double repeated_paste_offset_x_world_px =
      ThemeTokens::kRepeatedPasteOffsetXWorldPx;
  double repeated_paste_offset_y_world_px =
      ThemeTokens::kRepeatedPasteOffsetYWorldPx;
  int edge_scroll_interval_ms = ThemeTokens::kEdgeScrollIntervalMs;
  double edge_scroll_band_px = ThemeTokens::kEdgeScrollBandPx;
  double edge_scroll_min_px_per_frame = ThemeTokens::kEdgeScrollMinPxPerFrame;
  double edge_scroll_max_px_per_frame = ThemeTokens::kEdgeScrollMaxPxPerFrame;

  // Interaction & overlay behavior switches.
  bool edit_key_parameter_on_add = true;
  int block_name_hover_delay_ms = 250;
  int port_value_refresh_interval_ms = 1000;
  std::size_t auto_layout_max_undo_snapshots = 3;

  static localroute::LayoutConfig DefaultAutoLayoutConfig() {
    localroute::LayoutConfig cfg;
    cfg.corridor_end_clearance = 16.0;
    return cfg;
  }

  // Layered auto-arrange configuration.
  localroute::LayoutConfig auto_layout = DefaultAutoLayoutConfig();
};

}  // namespace canvas::core

#endif  // LOCALROUTE_MODULES_CANVAS_CORE_INCLUDE_CANVAS_CORE_INTERACTION_CONFIG_H_
