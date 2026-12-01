#ifndef LOCALROUTE_QT_DEMO_INTERACTION_CONFIG_H_
#define LOCALROUTE_QT_DEMO_INTERACTION_CONFIG_H_

#include <cstddef>

#include "theme_tokens.h"

enum class MarqueeSelectionPolicy { kIntersection, kContainment };
enum class CrossStyle { kTunnel, kHop, kNone };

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
  double preferred_pin_stub_world_px = 14.0;
  double minimum_destination_stub_world_px = 10.0;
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
};

#endif  // LOCALROUTE_QT_DEMO_INTERACTION_CONFIG_H_
