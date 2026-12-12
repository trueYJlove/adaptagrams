// Implements ComputeTunnelCrossings splitting under-pass segments into fades.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#include "canvas/render/tunnel_crossing_math.h"

#include <algorithm>
#include <cmath>

namespace canvas::render {
namespace {

int SingleCrossingAlpha(double dist, double half_gap, double fade_len) {
  if (dist <= half_gap) {
    return 0;
  }
  if (fade_len <= 1e-9 || dist >= half_gap + fade_len) {
    return 255;
  }
  const double t = (dist - half_gap) / fade_len;
  return std::clamp(static_cast<int>(std::lround(t * 255.0)), 0, 255);
}

}  // namespace

int EvaluateTunnelAlpha(double p, const std::vector<double>& crossings,
                        double half_gap, double fade_len) {
  const double safe_h = std::max(0.0, half_gap);
  const double safe_f = std::max(0.0, fade_len);
  int alpha = 255;
  for (double c : crossings) {
    const int a = SingleCrossingAlpha(std::abs(p - c), safe_h, safe_f);
    if (a < alpha) {
      alpha = a;
      if (alpha == 0) {
        break;
      }
    }
  }
  return alpha;
}

TunnelDecomposition ComputeTunnelCrossings(double seg_start, double seg_end,
                                           std::vector<double> crossings,
                                           double half_gap, double fade_len) {
  TunnelDecomposition out;
  if (seg_end < seg_start) {
    std::swap(seg_start, seg_end);
  }
  if (seg_end - seg_start <= 1e-6) {
    return out;
  }

  const double safe_h = std::max(0.0, half_gap);
  // SingleCrossingAlpha treats these lengths as an abrupt cut. Do not
  // interpolate a zero-alpha gap boundary across the adjacent solid span.
  const double safe_f = fade_len > 1e-9 ? fade_len : 0.0;
  if (crossings.empty() || (safe_h == 0.0 && safe_f == 0.0)) {
    out.solid_spans.emplace_back(seg_start, seg_end);
    return out;
  }
  std::sort(crossings.begin(), crossings.end());
  crossings.erase(std::unique(crossings.begin(), crossings.end()),
                  crossings.end());

  auto solid = [&](double a, double b) {
    if (b <= a) return;
    if (!out.solid_spans.empty() && out.solid_spans.back().second == a) {
      out.solid_spans.back().second = b;
    } else {
      out.solid_spans.emplace_back(a, b);
    }
  };

  // Alpha increases monotonically with distance to the nearest crossing.
  // Split at neighbor midpoints so each cell has only two ramps and one gap.
  double left = seg_start;
  for (std::size_t i = 0; i < crossings.size() && left < seg_end; ++i) {
    const double c = crossings[i];
    const double right = i + 1 == crossings.size()
                             ? seg_end
                             : std::min(seg_end, 0.5 * (c + crossings[i + 1]));
    if (right <= left) continue;
    auto ramp = [&](double a, double b) {
      a = std::max(a, left);
      b = std::min(b, right);
      if (b <= a) return;
      out.fade_spans.push_back(
          {a, b, SingleCrossingAlpha(std::abs(a - c), safe_h, safe_f),
           SingleCrossingAlpha(std::abs(b - c), safe_h, safe_f)});
    };
    const double gap_start = c - safe_h;
    const double gap_end = c + safe_h;
    solid(left, std::min(right, gap_start - safe_f));
    ramp(gap_start - safe_f, gap_start);
    ramp(gap_end, gap_end + safe_f);
    solid(std::max(left, gap_end + safe_f), right);
    left = right;
  }
  return out;
}

}  // namespace canvas::render
