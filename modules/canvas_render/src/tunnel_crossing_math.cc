// Implements ComputeTunnelCrossings splitting under-pass segments into fades.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#include "canvas/render/tunnel_crossing_math.h"

#include <algorithm>
#include <cmath>

namespace canvas::render {
namespace {

int SingleCrossingAlpha(double dist, double half_gap, double fade_len) {
  if (dist <= half_gap + 1e-9) {
    return 0;
  }
  if (fade_len <= 1e-9 || dist >= half_gap + fade_len - 1e-9) {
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
  const double safe_f = std::max(0.0, fade_len);
  if (crossings.empty() || (safe_h <= 1e-6 && safe_f <= 1e-6)) {
    out.solid_spans.emplace_back(seg_start, seg_end);
    return out;
  }

  std::sort(crossings.begin(), crossings.end());
  crossings.erase(
      std::unique(crossings.begin(), crossings.end(),
                  [](double a, double b) { return std::abs(a - b) <= 1e-6; }),
      crossings.end());

  const double total_half = safe_h + safe_f;
  std::vector<double> active;
  active.reserve(crossings.size());
  for (double c : crossings) {
    if (c + total_half > seg_start + 1e-6 &&
        c - total_half < seg_end - 1e-6) {
      active.push_back(c);
    }
  }
  if (active.empty()) {
    out.solid_spans.emplace_back(seg_start, seg_end);
    return out;
  }

  std::vector<double> breaks;
  breaks.reserve(active.size() * 5 + 2);
  breaks.push_back(seg_start);
  breaks.push_back(seg_end);

  auto add_break = [&](double x) {
    if (x > seg_start + 1e-6 && x < seg_end - 1e-6) {
      breaks.push_back(x);
    }
  };
  for (std::size_t i = 0; i < active.size(); ++i) {
    const double c = active[i];
    add_break(c - total_half);
    add_break(c - safe_h);
    add_break(c + safe_h);
    add_break(c + total_half);
    if (i + 1 < active.size() &&
        active[i + 1] - total_half < c + total_half - 1e-6) {
      add_break(0.5 * (c + active[i + 1]));
    }
  }

  std::sort(breaks.begin(), breaks.end());
  breaks.erase(
      std::unique(breaks.begin(), breaks.end(),
                  [](double a, double b) { return std::abs(a - b) <= 1e-6; }),
      breaks.end());

  for (std::size_t i = 0; i + 1 < breaks.size(); ++i) {
    const double a = breaks[i];
    const double b = breaks[i + 1];
    if (b - a <= 1e-6) {
      continue;
    }
    const int alpha_a = EvaluateTunnelAlpha(a, active, safe_h, safe_f);
    const int alpha_b = EvaluateTunnelAlpha(b, active, safe_h, safe_f);
    const int alpha_mid =
        EvaluateTunnelAlpha(0.5 * (a + b), active, safe_h, safe_f);
    if (alpha_a == 0 && alpha_b == 0 && alpha_mid == 0) {
      continue;
    }
    if (alpha_a == 255 && alpha_b == 255) {
      if (!out.solid_spans.empty() &&
          std::abs(out.solid_spans.back().second - a) <= 1e-6) {
        out.solid_spans.back().second = b;
      } else {
        out.solid_spans.emplace_back(a, b);
      }
      continue;
    }
    out.fade_spans.push_back({a, b, alpha_a, alpha_b});
  }

  return out;
}

}  // namespace canvas::render
