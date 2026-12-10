// Declares ThemeTokens, SampleTimePalette, and ThemeConfig color palettes.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#ifndef LOCALROUTE_MODULES_CANVAS_CORE_INCLUDE_CANVAS_CORE_THEME_CONFIG_H_
#define LOCALROUTE_MODULES_CANVAS_CORE_INCLUDE_CANVAS_CORE_THEME_CONFIG_H_

#include <cstdint>
#include <string>

namespace canvas::core {

// Modern light editor theme reference design tokens. All factory defaults live
// here with Calibration #1-#12 indices; runtime overrides are loaded via
// ConfigService into ThemeConfig.
struct ThemeTokens {
  // Calibration #1: selection outline, glow, reference brackets, focus & handles.
  static constexpr std::uint32_t kSelection = 0xFF3399FF;
  static constexpr std::uint32_t kReference = 0xFF0072BD;
  static constexpr std::uint32_t kSelectionGlow = 0x383399FF;
  static constexpr double kSelectionOutlinePx = 2.5;
  static constexpr double kSelectionGlowPx = 5.0;
  static constexpr double kReferenceArmPx = 4.8;
  static constexpr double kReferenceOutsetPx = 7.5;
  static constexpr double kFocusOutlinePx = 1.5;
  static constexpr double kResizeHandlePx = 6.0;
  static constexpr double kMultiBoxOutsetPx = 4.0;

  // Calibration #2: marquee selection rectangle color, fill & outline width.
  static constexpr std::uint32_t kMarqueeFill = 0x333399FF;
  static constexpr std::uint32_t kMarqueeBorder = 0xFF66A3FF;
  static constexpr std::uint32_t kSelectedBlockName = 0xFF1E88E5;
  static constexpr double kMarqueeOutlinePx = 1.0;

  // Calibration #3: clamped world-space border and signal line widths.
  static constexpr double kBlockBorderWorldPx = 1.0;
  static constexpr double kScalarWireWorldPx = 1.0;
  static constexpr double kWideWireWorldPx = 2.5;
  static constexpr double kWideWireFloorPx = 2.0;
  static constexpr double kControlWireWorldPx = 1.2;

  // Calibration #4: text/icon LOD thresholds and Content Preview geometry.
  static constexpr double kTextLodScreenPx = 4.5;
  static constexpr double kIconLodZoom = 0.25;
  static constexpr double kContentPreviewMinBlockWidthPx = 60.0;
  static constexpr double kContentPreviewMinBlockHeightPx = 40.0;
  static constexpr double kContentPreviewMinScreenPx = 36.0;
  static constexpr double kContentPreviewInsetPx = 8.0;

  // Calibration #5: port hit radius, lead-out, dangling, pre-connect & arrows.
  static constexpr double kPortHitRadiusPx = 8.0;
  static constexpr double kNarrowBlockHitOutsetPx = 4.0;
  static constexpr double kMinimumBlockSizePx = 5.0;
  static constexpr double kLeadOutWorldPx = 12.0;
  static constexpr double kDanglingEndpointRadiusPx = 5.0;
  static constexpr double kPreconnectTolerancePx = 10.0;
  static constexpr double kInputArrowLengthPx = 8.0;
  static constexpr double kInputArrowWidthPx = 8.8;
  static constexpr double kMuxBarWorldWidthPx = 5.0;
  static constexpr double kArrowTipInsetPx = 0.6;
  static constexpr double kDynamicEdgeBandPx = 6.0;
  static constexpr double kWireSegmentHitPx = 5.0;
  static constexpr double kWireVertexHitPx = 6.0;
  static constexpr double kLineEndpointHandleRadiusPx = 4.5;

  // Calibration #6: Smart Guides, implicit alignment grid & hysteresis.
  static constexpr std::uint32_t kSmartGuide = 0xFF4DA6FF;
  static constexpr double kSmartGuideWidthPx = 1.0;
  static constexpr double kImplicitGridWorldPx = 5.0;
  static constexpr double kSnapHysteresisPx = 2.0;

  // Calibration #7: Action Bar (...) placement, hover expand & exit grace.
  static constexpr double kActionBarOffsetPx = 8.0;
  static constexpr double kActionBarCompactWidthPx = 30.0;
  static constexpr double kActionBarExpandedWidthPx = 186.0;
  static constexpr double kActionBarHeightPx = 26.0;
  static constexpr int kActionBarExpandDelayMs = 220;
  static constexpr int kActionBarExitGraceMs = 200;

  // Calibration #8: Space/Minimap timing, fit padding and wheel zoom step.
  static constexpr int kMinimapDelayMs = 250;
  static constexpr double kFitPaddingFraction = 0.05;
  static constexpr double kFitPaddingMinPx = 24.0;
  static constexpr double kWheelZoomStep = 1.15;
  static constexpr double kWheelPanStepPx = 40.0;
  static constexpr int kFitAnimationMs = 0;
  static constexpr double kMinimumZoom = 0.10;
  static constexpr double kMaximumZoom = 10.0;
  static constexpr double kMinimapWidthPx = 220.0;
  static constexpr double kMinimapHeightPx = 150.0;
  static constexpr double kKeyboardPanStepPx = 32.0;
  static constexpr double kKeyboardPanPageFraction = 0.8;
  static constexpr double kKeyboardNudgeWorldPx = 1.0;
  static constexpr double kKeyboardNudgeShiftMultiplier = 10.0;

  // Calibration #9: Commented Out / Through veil & /* */ badge dimensions.
  static constexpr std::uint32_t kCommentVeil = 0x8CC8CDD4;
  static constexpr std::uint32_t kCommentThroughLine = 0xFF6B7280;
  static constexpr double kCommentBadgePx = 13.0;

  // Calibration #10: continuous fade Tunnel (grad_pin) and Line Hop (hop).
  static constexpr double kTunnelFadeLengthPx = 7.0;
  static constexpr double kHopCornerClearancePx = 8.0;
  static constexpr double kLineHopRadiusPx = 6.0;

  // Calibration #11: bus pixel geometry, physical domains & sample time colors.
  static constexpr double kVirtualBusOffsetPx = 2.0;
  static constexpr double kNonvirtualBusWidthPx = 2.6;
  static constexpr double kArrayBusOffsetPx = 1.6;
  static constexpr std::uint32_t kVirtualBus = 0xFF111111;
  static constexpr std::uint32_t kNonvirtualBus = 0xFF111111;
  static constexpr std::uint32_t kArrayBus = 0xFF111111;
  static constexpr std::uint32_t kDomainElectrical = 0xFF0072BD;
  static constexpr std::uint32_t kDomainMechanical = 0xFF2E9E47;
  static constexpr std::uint32_t kDomainThermal = 0xFFE58B2A;
  static constexpr std::uint32_t kDomainTwoPhase = 0xFF69BFE8;
  static constexpr std::uint32_t kSampleContinuous = 0xFF000000;
  static constexpr std::uint32_t kSampleFixedMinor = 0xFF7D7D7D;
  static constexpr std::uint32_t kSampleAsynchronous = 0xFFC05CFB;
  static constexpr std::uint32_t kSampleInitTermReset = 0xFFCB845D;
  static constexpr std::uint32_t kSampleConstant = 0xFFD1048B;
  static constexpr std::uint32_t kSampleMultirate = 0xFF8B6606;
  static constexpr std::uint32_t kSampleUnion = 0xFF674C06;

  // Calibration #12: repeated paste world offset & 60 Hz edge scroll curve.
  static constexpr double kRepeatedPasteOffsetXWorldPx = 20.0;
  static constexpr double kRepeatedPasteOffsetYWorldPx = 20.0;
  static constexpr int kEdgeScrollIntervalMs = 16;
  static constexpr double kEdgeScrollBandPx = 32.0;
  static constexpr double kEdgeScrollMinPxPerFrame = 4.0;
  static constexpr double kEdgeScrollMaxPxPerFrame = 24.0;

  // Core light-theme surface & state colors.
  static constexpr std::uint32_t kCanvasBackground = 0xFFFFFFFF;
  static constexpr std::uint32_t kTraceDimVeil = 0x40808080;
  static constexpr std::uint32_t kBlockFill = 0xFFFFFFFF;
  static constexpr std::uint32_t kBlockBorder = 0xFF000000;
  static constexpr std::uint32_t kDanglingSignal = 0xFFD93025;
  static constexpr std::uint32_t kAssociatedElement = 0xFF8E44AD;
  static constexpr std::uint32_t kAssociatedGlow = 0x409B51E0;
  static constexpr std::uint32_t kAreaFill = 0xFFF2F4F7;
  static constexpr std::uint32_t kAreaGrip = 0xFF8C96A3;
  static constexpr std::uint32_t kMarkupFill = 0xFFE6F2FF;
  static constexpr std::uint32_t kTracePath = 0xFFF7D154;
  static constexpr std::uint32_t kTraceCandidate = 0xFF1F8CEB;
  static constexpr std::uint32_t kTraceCustom = 0xFFE53935;
  static constexpr std::uint32_t kPortPreview = 0xFF5EB3F6;
  static constexpr std::uint32_t kBreakpointHitArrow = 0xFF2E9E47;
  static constexpr std::uint32_t kEditTimeError = 0xFFD93025;
  static constexpr std::uint32_t kEditTimeWarning = 0xFFE69228;
};

struct SampleTimePalette {
  std::uint32_t continuous = ThemeTokens::kSampleContinuous;
  std::uint32_t fixed_minor = ThemeTokens::kSampleFixedMinor;
  std::uint32_t discrete_1 = 0xFFCF1725;
  std::uint32_t discrete_2 = 0xFF107C41;
  std::uint32_t discrete_3 = 0xFF0072BD;
  std::uint32_t discrete_4 = 0xFF39A2A2;
  std::uint32_t discrete_5 = 0xFF006699;
  std::uint32_t asynchronous = ThemeTokens::kSampleAsynchronous;
  std::uint32_t init_term_reset = ThemeTokens::kSampleInitTermReset;
  std::uint32_t constant = ThemeTokens::kSampleConstant;
  std::uint32_t multirate = ThemeTokens::kSampleMultirate;
  std::uint32_t union_rate = ThemeTokens::kSampleUnion;
  std::uint32_t triggered = 0xFF008272;

  static SampleTimePalette Classic() { return SampleTimePalette{}; }

  static SampleTimePalette ColorBlindAccessible() {
    SampleTimePalette p;
    p.discrete_1 = 0xFFD55E00;
    p.discrete_2 = 0xFF009E73;
    p.discrete_3 = 0xFF0072B2;
    p.discrete_4 = 0xFF56B4E9;
    p.discrete_5 = 0xFFCC79A7;
    p.asynchronous = 0xFFE69F00;
    p.init_term_reset = 0xFF882255;
    p.constant = 0xFF999933;
    p.multirate = 0xFFAA4499;
    p.union_rate = 0xFF44AA99;
    p.triggered = 0xFF332288;
    return p;
  }

  static SampleTimePalette ForPreset(const std::string& preset_name) {
    if (preset_name == "color_blind_accessible") {
      return ColorBlindAccessible();
    }
    return Classic();
  }
};

inline std::uint32_t ResolveSampleTimeColor(const std::string& sample_time,
                                            const SampleTimePalette& palette) {
  if (sample_time == "Cont") return palette.continuous;
  if (sample_time == "FiM") return palette.fixed_minor;
  if (sample_time == "D1") return palette.discrete_1;
  if (sample_time == "D2") return palette.discrete_2;
  if (sample_time == "D3") return palette.discrete_3;
  if (sample_time == "D4") return palette.discrete_4;
  if (sample_time == "D5") return palette.discrete_5;
  if (!sample_time.empty() && sample_time[0] == 'A') {
    return palette.asynchronous;
  }
  if (sample_time == "IE" || sample_time == "TE" || sample_time == "RE") {
    return palette.init_term_reset;
  }
  if (sample_time == "Inf") return palette.constant;
  if (!sample_time.empty() && sample_time[0] == 'M') {
    return palette.multirate;
  }
  if (!sample_time.empty() && sample_time[0] == 'U') {
    return palette.union_rate;
  }
  if (sample_time == "T" || sample_time == "Trig") {
    return palette.triggered;
  }
  return palette.discrete_1;
}

struct ThemeConfig {
  bool modern_theme_enabled = true;
  double shadow_lod_min_zoom = 0.35;
  int content_preview_max_depth = 2;

  // Colors
  std::uint32_t selection = ThemeTokens::kSelection;
  std::uint32_t reference = ThemeTokens::kReference;
  std::uint32_t selection_glow = ThemeTokens::kSelectionGlow;
  std::uint32_t marquee_fill = ThemeTokens::kMarqueeFill;
  std::uint32_t marquee_border = ThemeTokens::kMarqueeBorder;
  std::uint32_t selected_block_name = ThemeTokens::kSelectedBlockName;
  std::uint32_t smart_guide = ThemeTokens::kSmartGuide;
  std::uint32_t comment_veil = ThemeTokens::kCommentVeil;
  std::uint32_t comment_through_line = ThemeTokens::kCommentThroughLine;
  std::uint32_t virtual_bus = ThemeTokens::kVirtualBus;
  std::uint32_t nonvirtual_bus = ThemeTokens::kNonvirtualBus;
  std::uint32_t array_bus = ThemeTokens::kArrayBus;
  std::uint32_t domain_electrical = ThemeTokens::kDomainElectrical;
  std::uint32_t domain_mechanical = ThemeTokens::kDomainMechanical;
  std::uint32_t domain_thermal = ThemeTokens::kDomainThermal;
  std::uint32_t domain_two_phase = ThemeTokens::kDomainTwoPhase;
  std::uint32_t sample_continuous = ThemeTokens::kSampleContinuous;
  std::uint32_t sample_fixed_minor = ThemeTokens::kSampleFixedMinor;
  std::uint32_t sample_asynchronous = ThemeTokens::kSampleAsynchronous;
  std::uint32_t sample_init_term_reset = ThemeTokens::kSampleInitTermReset;
  std::uint32_t sample_constant = ThemeTokens::kSampleConstant;
  std::uint32_t sample_multirate = ThemeTokens::kSampleMultirate;
  std::uint32_t sample_union = ThemeTokens::kSampleUnion;
  std::uint32_t canvas_background = ThemeTokens::kCanvasBackground;
  std::uint32_t trace_dim_veil = ThemeTokens::kTraceDimVeil;
  std::uint32_t block_fill = ThemeTokens::kBlockFill;
  std::uint32_t block_border = ThemeTokens::kBlockBorder;
  std::uint32_t dangling_signal = ThemeTokens::kDanglingSignal;
  std::uint32_t associated_element = ThemeTokens::kAssociatedElement;
  std::uint32_t associated_glow = ThemeTokens::kAssociatedGlow;
  std::uint32_t area_fill = ThemeTokens::kAreaFill;
  std::uint32_t area_grip = ThemeTokens::kAreaGrip;
  std::uint32_t markup_fill = ThemeTokens::kMarkupFill;
  std::uint32_t trace_path = ThemeTokens::kTracePath;
  std::uint32_t trace_candidate = ThemeTokens::kTraceCandidate;
  std::uint32_t trace_custom = ThemeTokens::kTraceCustom;
  std::uint32_t port_preview = ThemeTokens::kPortPreview;
  std::uint32_t breakpoint_hit_arrow = ThemeTokens::kBreakpointHitArrow;
  std::uint32_t edit_time_error = ThemeTokens::kEditTimeError;
  std::uint32_t edit_time_warning = ThemeTokens::kEditTimeWarning;

  // Dimensions & LOD
  double selection_outline_px = ThemeTokens::kSelectionOutlinePx;
  double selection_glow_px = ThemeTokens::kSelectionGlowPx;
  double reference_arm_px = ThemeTokens::kReferenceArmPx;
  double reference_outset_px = ThemeTokens::kReferenceOutsetPx;
  double focus_outline_px = ThemeTokens::kFocusOutlinePx;
  double resize_handle_px = ThemeTokens::kResizeHandlePx;
  double multi_box_outset_px = ThemeTokens::kMultiBoxOutsetPx;
  double marquee_outline_px = ThemeTokens::kMarqueeOutlinePx;
  double block_border_world_px = ThemeTokens::kBlockBorderWorldPx;
  double scalar_wire_world_px = ThemeTokens::kScalarWireWorldPx;
  double wide_wire_world_px = ThemeTokens::kWideWireWorldPx;
  double wide_wire_floor_px = ThemeTokens::kWideWireFloorPx;
  double control_wire_world_px = ThemeTokens::kControlWireWorldPx;
  double text_lod_screen_px = ThemeTokens::kTextLodScreenPx;
  double icon_lod_zoom = ThemeTokens::kIconLodZoom;
  double content_preview_min_block_width_px =
      ThemeTokens::kContentPreviewMinBlockWidthPx;
  double content_preview_min_block_height_px =
      ThemeTokens::kContentPreviewMinBlockHeightPx;
  double content_preview_min_screen_px = ThemeTokens::kContentPreviewMinScreenPx;
  double content_preview_inset_px = ThemeTokens::kContentPreviewInsetPx;
  double input_arrow_length_px = ThemeTokens::kInputArrowLengthPx;
  double input_arrow_width_px = ThemeTokens::kInputArrowWidthPx;
  double mux_bar_world_width_px = ThemeTokens::kMuxBarWorldWidthPx;
  double arrow_tip_inset_px = ThemeTokens::kArrowTipInsetPx;
  double smart_guide_width_px = ThemeTokens::kSmartGuideWidthPx;
  double comment_badge_px = ThemeTokens::kCommentBadgePx;
  double virtual_bus_offset_px = ThemeTokens::kVirtualBusOffsetPx;
  double nonvirtual_bus_width_px = ThemeTokens::kNonvirtualBusWidthPx;
  double array_bus_offset_px = ThemeTokens::kArrayBusOffsetPx;

  std::string sample_time_preset = "classic";
  SampleTimePalette sample_time_palette = SampleTimePalette::Classic();
};

// Enforces the hard 5x5 world-px minimum block dimension floor across all
// creation, resize, match-size, and load paths.
inline void ClampBlockDimensions(
    double* width, double* height,
    double min_size_px = ThemeTokens::kMinimumBlockSizePx) {
  const double floor_px = min_size_px > ThemeTokens::kMinimumBlockSizePx
                              ? min_size_px
                              : ThemeTokens::kMinimumBlockSizePx;
  if (width && *width < floor_px) *width = floor_px;
  if (height && *height < floor_px) *height = floor_px;
}

}  // namespace canvas::core

#endif  // LOCALROUTE_MODULES_CANVAS_CORE_INCLUDE_CANVAS_CORE_THEME_CONFIG_H_
