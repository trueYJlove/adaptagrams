#ifndef LOCALROUTE_QT_DEMO_THEME_TOKENS_H_
#define LOCALROUTE_QT_DEMO_THEME_TOKENS_H_

#include <cstdint>

// Simulink R2023b-R2025b light editor theme (EditorModernTheme = "on")
// reference design tokens. All [工程参考值] visual constants live here with
// explicit Calibration #1-#12 indices matching docs/simulink_canvas_ui_spec.md.
struct ThemeTokens {
  // Calibration #1: selection outline, glow, reference brackets, focus & handles.
  static constexpr std::uint32_t kSelection = 0xFF3399FF;
  static constexpr std::uint32_t kReference = 0xFF0072BD;
  static constexpr std::uint32_t kSelectionGlow = 0x383399FF;  // rgba(51,153,255,0.22)
  static constexpr double kSelectionOutlinePx = 2.0;
  static constexpr double kSelectionGlowPx = 5.0;
  static constexpr double kReferenceArmPx = 6.0;
  static constexpr double kReferenceOutsetPx = 4.0;
  static constexpr double kFocusOutlinePx = 1.5;
  static constexpr double kResizeHandlePx = 6.0;
  static constexpr double kMultiBoxOutsetPx = 4.0;

  // Calibration #2: marquee selection rectangle color, fill & outline width.
  static constexpr std::uint32_t kMarqueeFill = 0x1A3399FF;  // rgba(51,153,255,0.10)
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
  static constexpr double kMaximumZoom = 8.0;
  static constexpr double kMinimapWidthPx = 220.0;
  static constexpr double kMinimapHeightPx = 150.0;
  static constexpr double kKeyboardPanStepPx = 32.0;
  static constexpr double kKeyboardPanPageFraction = 0.8;
  static constexpr double kKeyboardNudgeWorldPx = 1.0;
  static constexpr double kKeyboardNudgeShiftMultiplier = 10.0;

  // Calibration #9: Commented Out / Through veil & /* */ badge dimensions.
  static constexpr std::uint32_t kCommentVeil = 0x8CC8CDD4;  // rgba(200,205,212,0.55)
  static constexpr std::uint32_t kCommentThroughLine = 0xFF6B7280;
  static constexpr double kCommentBadgePx = 13.0;

  // Calibration #10: geometry-clipped Tunnel (grad_pin) and Line Hop (hop).
  static constexpr double kTunnelGapRadiusPx = 5.5;
  static constexpr double kTunnelFadeLengthPx = 7.0;
  static constexpr double kTunnelCornerClearancePx = 8.0;
  static constexpr double kLineHopRadiusPx = 6.0;

  // Calibration #11: bus pixel geometry, Simscape domains & sample time palette.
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

  // Calibration #12: repeated paste offset & 60 Hz edge scroll curve.
  static constexpr double kRepeatedPasteOffsetXPx = 20.0;
  static constexpr double kRepeatedPasteOffsetYPx = 20.0;
  static constexpr int kEdgeScrollIntervalMs = 16;
  static constexpr double kEdgeScrollBandPx = 32.0;
  static constexpr double kEdgeScrollMinPxPerFrame = 4.0;
  static constexpr double kEdgeScrollMaxPxPerFrame = 24.0;

  // Core light-theme surface & state colors (Simulink R2023b-R2025b).
  static constexpr std::uint32_t kCanvasBackground = 0xFFFFFFFF;
  static constexpr std::uint32_t kTraceDimVeil = 0x40808080;  // rgba(128,128,128,0.25)
  static constexpr std::uint32_t kBlockFill = 0xFFFFFFFF;
  static constexpr std::uint32_t kBlockBorder = 0xFF000000;
  static constexpr std::uint32_t kDanglingSignal = 0xFFD93025;
  static constexpr std::uint32_t kAssociatedElement = 0xFF8E44AD;
  static constexpr std::uint32_t kAssociatedGlow = 0x409B51E0;
  static constexpr std::uint32_t kPreserveAlignment = 0xFF2E9E47;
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

#endif  // LOCALROUTE_QT_DEMO_THEME_TOKENS_H_
