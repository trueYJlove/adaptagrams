// Declares TunnelDecomposition and math for tunnel wire-crossing fade spans.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#ifndef LOCALROUTE_CANVAS_RENDER_TUNNEL_CROSSING_MATH_H_
#define LOCALROUTE_CANVAS_RENDER_TUNNEL_CROSSING_MATH_H_

#include <utility>
#include <vector>

namespace canvas::render {

struct TunnelFadeSpan {
  double start = 0.0;
  double end = 0.0;
  int alpha_start = 255;
  int alpha_end = 0;
};

struct TunnelDecomposition {
  std::vector<std::pair<double, double>> solid_spans;
  std::vector<TunnelFadeSpan> fade_spans;
};

/// Evaluates piecewise-linear tunnel alpha(p) = min_i alpha_i(p) across all
/// crossings, returning strictly 0 inside [c - half_gap, c + half_gap].
int EvaluateTunnelAlpha(double p, const std::vector<double>& crossings,
                        double half_gap, double fade_len);

/// Decomposes [seg_start, seg_end] into opaque solid spans and transparent-gap
/// feather ramps (never emitting an opaque background mask).
TunnelDecomposition ComputeTunnelCrossings(double seg_start, double seg_end,
                                           std::vector<double> crossings,
                                           double half_gap, double fade_len);

}  // namespace canvas::render

#endif  // LOCALROUTE_CANVAS_RENDER_TUNNEL_CROSSING_MATH_H_
