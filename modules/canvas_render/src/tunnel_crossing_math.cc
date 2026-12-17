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

std::uint8_t SubsegmentFlatCaps(std::uint8_t orig_fc, double orig0,
                                double orig1, double s0, double s1,
                                bool flat_interior) {
  std::uint8_t fc = 0;
  if (((orig_fc & 1) && std::abs(s0 - orig0) <= 1e-6) ||
      (flat_interior && s0 > orig0 + 1e-6)) {
    fc |= 1;
  }
  if (((orig_fc & 2) && std::abs(s1 - orig1) <= 1e-6) ||
      (flat_interior && s1 < orig1 - 1e-6)) {
    fc |= 2;
  }
  return fc;
}

std::optional<VisibleSignalSegment> ClipSignalSegment(
    const localroute::Rect& vp, localroute::Point p0, localroute::Point p1,
    std::uint8_t flat_caps) {
  using Axis = VisibleSignalSegment::Axis;
  const bool vertical = std::abs(p0.x - p1.x) <= 1e-6;
  if (!vertical && std::abs(p0.y - p1.y) > 1e-6) {
    if (!localroute::Box(p0, p1).Intersects(vp)) return std::nullopt;
    return VisibleSignalSegment{Axis::kDiagonal, p0, p1, flat_caps};
  }
  const double fixed = vertical ? p0.x : p0.y;
  if (fixed < (vertical ? vp.l : vp.t) || fixed > (vertical ? vp.r : vp.b)) {
    return std::nullopt;
  }
  const double a = vertical ? p0.y : p0.x;
  const double b = vertical ? p1.y : p1.x;
  const double lo = std::min(a, b);
  const double hi = std::max(a, b);
  const double start = std::max(lo, vertical ? vp.t : vp.l);
  const double end = std::min(hi, vertical ? vp.b : vp.r);
  if (!(start < end)) return std::nullopt;
  const auto caps = SubsegmentFlatCaps(flat_caps, lo, hi, start, end);
  if (vertical) {
    return VisibleSignalSegment{
        Axis::kVertical, {fixed, start}, {fixed, end}, caps};
  }
  return VisibleSignalSegment{
      Axis::kHorizontal, {start, fixed}, {end, fixed}, caps};
}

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
    if (b - a <= 1e-9) return;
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
      if (b - a <= 1e-9) return;
      const int alpha_a = SingleCrossingAlpha(std::abs(a - c), safe_h, safe_f);
      const int alpha_b = SingleCrossingAlpha(std::abs(b - c), safe_h, safe_f);
      if (alpha_a == 0 && alpha_b == 0) return;
      out.fade_spans.push_back({a, b, alpha_a, alpha_b});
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
