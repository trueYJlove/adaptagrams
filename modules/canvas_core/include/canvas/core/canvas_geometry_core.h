// Pure geometry helpers for pin IDs, port rotation, hit math, and wire anchors.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#ifndef LOCALROUTE_CANVAS_CORE_CANVAS_GEOMETRY_CORE_H_
#define LOCALROUTE_CANVAS_CORE_CANVAS_GEOMETRY_CORE_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "localroute/local_route_solver.h"

namespace canvas::core {

enum class PinSide { kLeft = 0, kRight = 1, kTop = 2, kBottom = 3 };

inline double CrispCoord(double v) { return std::floor(v) + 0.5; }

inline localroute::Point PinPos(const localroute::Block& block,
                                localroute::Id pin_id) {
  for (const auto& pin : block.pins) {
    if (pin.id == pin_id) {
      return {
          pin.x == 1.0 ? block.rect.r
                       : block.rect.l + pin.x * (block.rect.r - block.rect.l),
          pin.y == 1.0 ? block.rect.b
                       : block.rect.t + pin.y * (block.rect.b - block.rect.t)};
    }
  }
  return {(block.rect.l + block.rect.r) * 0.5,
          (block.rect.t + block.rect.b) * 0.5};
}

inline localroute::Point PinPosInRect(const localroute::Rect& rect,
                                      const localroute::Pin& pin) {
  return {pin.x == 1.0 ? rect.r : rect.l + pin.x * (rect.r - rect.l),
          pin.y == 1.0 ? rect.b : rect.t + pin.y * (rect.b - rect.t)};
}

inline localroute::Rect PointsBounds(
    const std::vector<localroute::Point>& points) {
  if (points.empty()) {
    return {0, 0, 0, 0};
  }
  double left = points.front().x;
  double right = left;
  double top = points.front().y;
  double bottom = top;
  for (const auto& point : points) {
    left = std::min(left, point.x);
    right = std::max(right, point.x);
    top = std::min(top, point.y);
    bottom = std::max(bottom, point.y);
  }
  return {left, top, right, bottom};
}

inline PinSide ClassifyPinSide(const localroute::Pin& pin) {
  if (pin.dirs & localroute::kLeft) return PinSide::kLeft;
  if (pin.dirs & localroute::kRight) return PinSide::kRight;
  if (pin.dirs & localroute::kUp) return PinSide::kTop;
  if (pin.dirs & localroute::kDown) return PinSide::kBottom;
  if (pin.x <= 0.1) return PinSide::kLeft;
  if (pin.x >= 0.9) return PinSide::kRight;
  return pin.y <= 0.5 ? PinSide::kTop : PinSide::kBottom;
}

inline localroute::Point PinOutwardNormal(PinSide side) {
  switch (side) {
    case PinSide::kLeft:
      return {-1.0, 0.0};
    case PinSide::kRight:
      return {1.0, 0.0};
    case PinSide::kTop:
      return {0.0, -1.0};
    case PinSide::kBottom:
      return {0.0, 1.0};
  }
  return {1.0, 0.0};
}

inline bool IsInputPinSide(PinSide side) {
  return side == PinSide::kLeft || side == PinSide::kTop;
}

// Stable side-encoded pin ID bases (100/200/300/400) for up to 100 pins per
// side; indices >= kStandardPinIdCapacity spill into kOverflowPinIdBase with
// kOverflowPinSideStride spacing to keep IDs deterministic across saves.
inline constexpr int kLeftPinIdBase = 100;
inline constexpr int kRightPinIdBase = 200;
inline constexpr int kTopPinIdBase = 300;
inline constexpr int kBottomPinIdBase = 400;
inline constexpr int kStandardPinIdCapacity = 100;
inline constexpr int kOverflowPinIdBase = 10000;
inline constexpr int kOverflowPinSideStride = 1000;

inline std::vector<localroute::Pin> BuildPinsForCounts(int left, int right,
                                                       int top, int bottom) {
  left = std::max(0, left);
  right = std::max(0, right);
  top = std::max(0, top);
  bottom = std::max(0, bottom);
  auto make_pin_id = [](int side_idx, int base, int i) -> localroute::Id {
    return i < kStandardPinIdCapacity
               ? static_cast<localroute::Id>(base + i)
               : static_cast<localroute::Id>(kOverflowPinIdBase +
                                             side_idx * kOverflowPinSideStride +
                                             i);
  };
  std::vector<localroute::Pin> pins;
  pins.reserve(static_cast<std::size_t>(left + right + top + bottom));
  for (int i = 0; i < left; ++i) {
    const double fraction = (2.0 * i + 1.0) / (2.0 * left);
    pins.push_back(
        {make_pin_id(0, kLeftPinIdBase, i), 0.0, fraction, localroute::kLeft});
  }
  for (int i = 0; i < right; ++i) {
    const double fraction = (2.0 * i + 1.0) / (2.0 * right);
    pins.push_back({make_pin_id(1, kRightPinIdBase, i), 1.0, fraction,
                    localroute::kRight});
  }
  for (int i = 0; i < top; ++i) {
    const double fraction = (2.0 * i + 1.0) / (2.0 * top);
    pins.push_back(
        {make_pin_id(2, kTopPinIdBase, i), fraction, 0.0, localroute::kUp});
  }
  for (int i = 0; i < bottom; ++i) {
    const double fraction = (2.0 * i + 1.0) / (2.0 * bottom);
    pins.push_back({make_pin_id(3, kBottomPinIdBase, i), fraction, 1.0,
                    localroute::kDown});
  }
  return pins;
}

inline double PointToSegmentDistSq(localroute::Point point, localroute::Point a,
                                   localroute::Point b) {
  const double vx = b.x - a.x;
  const double vy = b.y - a.y;
  const double length_sq = vx * vx + vy * vy;
  if (length_sq <= 1e-9) {
    const double dx = point.x - a.x;
    const double dy = point.y - a.y;
    return dx * dx + dy * dy;
  }
  const double t = std::clamp(
      ((point.x - a.x) * vx + (point.y - a.y) * vy) / length_sq, 0.0, 1.0);
  const double dx = point.x - (a.x + t * vx);
  const double dy = point.y - (a.y + t * vy);
  return dx * dx + dy * dy;
}

inline localroute::Point ProjectPointToSegment(localroute::Point point,
                                               localroute::Point a,
                                               localroute::Point b) {
  const double vx = b.x - a.x;
  const double vy = b.y - a.y;
  const double length_sq = vx * vx + vy * vy;
  if (length_sq <= 1e-9) {
    return a;
  }
  const double t = std::clamp(
      ((point.x - a.x) * vx + (point.y - a.y) * vy) / length_sq, 0.0, 1.0);
  return {a.x + t * vx, a.y + t * vy};
}

inline bool SegmentIntersectsRect(localroute::Point a, localroute::Point b,
                                  const localroute::Rect& rect) {
  if (std::max(a.x, b.x) < rect.l || std::min(a.x, b.x) > rect.r ||
      std::max(a.y, b.y) < rect.t || std::min(a.y, b.y) > rect.b) {
    return false;
  }
  if (std::abs(a.x - b.x) <= 1e-9 || std::abs(a.y - b.y) <= 1e-9) {
    return true;
  }
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  double t0 = 0.0;
  double t1 = 1.0;
  auto clip = [&](double p, double q) {
    if (std::abs(p) <= 1e-12) return q >= 0.0;
    const double t = q / p;
    if (p < 0.0) {
      if (t > t1) return false;
      if (t > t0) t0 = t;
    } else {
      if (t < t0) return false;
      if (t < t1) t1 = t;
    }
    return true;
  };
  return clip(-dx, a.x - rect.l) && clip(dx, rect.r - a.x) &&
         clip(-dy, a.y - rect.t) && clip(dy, rect.b - a.y) && t0 <= t1;
}

inline void SimplifyPolyline(std::vector<localroute::Point>* pts,
                             double tol = 1e-5) {
  if (!pts || pts->size() < 2) {
    return;
  }
  std::vector<localroute::Point> dedup;
  dedup.reserve(pts->size());
  for (const localroute::Point& p : *pts) {
    if (dedup.empty() || std::abs(p.x - dedup.back().x) > tol ||
        std::abs(p.y - dedup.back().y) > tol) {
      dedup.push_back(p);
    }
  }
  if (dedup.size() < 3) {
    *pts = std::move(dedup);
    return;
  }
  std::vector<localroute::Point> out;
  out.reserve(dedup.size());
  out.push_back(dedup.front());
  for (std::size_t i = 1; i + 1 < dedup.size(); ++i) {
    const localroute::Point& a = out.back();
    const localroute::Point& b = dedup[i];
    const localroute::Point& c = dedup[i + 1];
    const bool col_x = std::abs(a.x - b.x) <= tol && std::abs(b.x - c.x) <= tol;
    const bool col_y = std::abs(a.y - b.y) <= tol && std::abs(b.y - c.y) <= tol;
    if (col_x || col_y) {
      continue;
    }
    out.push_back(b);
  }
  out.push_back(dedup.back());
  *pts = std::move(out);
}

inline double ComputeCommonPrefixLength(const std::vector<localroute::Point>& a,
                                        const std::vector<localroute::Point>& b,
                                        double tol = 1e-2) {
  if (a.size() < 2 || b.size() < 2) {
    return 0.0;
  }
  if (std::hypot(a.front().x - b.front().x, a.front().y - b.front().y) > tol) {
    return 0.0;
  }
  std::size_t ia = 0;
  std::size_t ib = 0;
  double oa = 0.0;
  double ob = 0.0;
  double common = 0.0;
  auto advance_valid = [](const std::vector<localroute::Point>& pts,
                          std::size_t* idx, double* off, double* seg_len,
                          double* ux, double* uy) -> bool {
    while (*idx + 1 < pts.size()) {
      const double dx = pts[*idx + 1].x - pts[*idx].x;
      const double dy = pts[*idx + 1].y - pts[*idx].y;
      const double len = std::hypot(dx, dy);
      if (len <= 1e-6 || *off >= len - 1e-6) {
        ++(*idx);
        *off = 0.0;
        continue;
      }
      *seg_len = len;
      *ux = dx / len;
      *uy = dy / len;
      return true;
    }
    return false;
  };
  while (true) {
    double la = 0.0, uxa = 0.0, uya = 0.0;
    double lb = 0.0, uxb = 0.0, uyb = 0.0;
    if (!advance_valid(a, &ia, &oa, &la, &uxa, &uya) ||
        !advance_valid(b, &ib, &ob, &lb, &uxb, &uyb)) {
      break;
    }
    if (uxa * uxb + uya * uyb < 1.0 - 1e-3) {
      break;
    }
    const localroute::Point cur_a{a[ia].x + oa * uxa, a[ia].y + oa * uya};
    const localroute::Point cur_b{b[ib].x + ob * uxb, b[ib].y + ob * uyb};
    if (std::hypot(cur_a.x - cur_b.x, cur_a.y - cur_b.y) > tol) {
      break;
    }
    const double ra = la - oa;
    const double rb = lb - ob;
    const double step = std::min(ra, rb);
    common += step;
    oa += step;
    ob += step;
    if (oa >= la - 1e-6) {
      ++ia;
      oa = 0.0;
    }
    if (ob >= lb - 1e-6) {
      ++ib;
      ob = 0.0;
    }
  }
  return common;
}

inline void SplitPolylineAtArcLength(
    const std::vector<localroute::Point>& pts, double s_cut,
    std::vector<localroute::Point>* out_prefix,
    std::vector<localroute::Point>* out_suffix) {
  if (out_prefix) out_prefix->clear();
  if (out_suffix) out_suffix->clear();
  if (pts.size() < 2) {
    return;
  }
  auto push_unique = [](std::vector<localroute::Point>* dst,
                        const localroute::Point& p) {
    if (!dst) return;
    if (dst->empty() ||
        std::hypot(dst->back().x - p.x, dst->back().y - p.y) > 1e-6) {
      dst->push_back(p);
    }
  };
  double s_acc = 0.0;
  bool split_done = false;
  if (s_cut <= 1e-6) {
    split_done = true;
    for (const localroute::Point& p : pts) {
      push_unique(out_suffix, p);
    }
    return;
  }
  push_unique(out_prefix, pts.front());
  for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
    const localroute::Point& p0 = pts[i];
    const localroute::Point& p1 = pts[i + 1];
    const double seg_len = std::hypot(p1.x - p0.x, p1.y - p0.y);
    if (seg_len <= 1e-6) continue;
    if (!split_done && s_acc + seg_len >= s_cut - 1e-6) {
      const double t = std::clamp((s_cut - s_acc) / seg_len, 0.0, 1.0);
      const localroute::Point split_pt{p0.x + (p1.x - p0.x) * t,
                                       p0.y + (p1.y - p0.y) * t};
      push_unique(out_prefix, split_pt);
      push_unique(out_suffix, split_pt);
      push_unique(out_suffix, p1);
      split_done = true;
    } else if (!split_done) {
      push_unique(out_prefix, p1);
    } else {
      push_unique(out_suffix, p1);
    }
    s_acc += seg_len;
  }
}

enum class PortRotationMode {
  kDefault = 0,   // Renumbers / orders ports cleanly per side (L->R, T->B).
  kPhysical = 1,  // Rigidly rotates physical pin coordinates without reorder.
};

inline std::vector<localroute::Pin> TransformBlockPins(
    const std::vector<localroute::Pin>& pins, bool clockwise,
    bool flip_horizontal, PortRotationMode mode) {
  auto rotate_dirs = [clockwise](unsigned dirs) {
    unsigned result = 0;
    if (clockwise) {
      if (dirs & localroute::kUp) result |= localroute::kRight;
      if (dirs & localroute::kRight) result |= localroute::kDown;
      if (dirs & localroute::kDown) result |= localroute::kLeft;
      if (dirs & localroute::kLeft) result |= localroute::kUp;
    } else {
      if (dirs & localroute::kUp) result |= localroute::kLeft;
      if (dirs & localroute::kLeft) result |= localroute::kDown;
      if (dirs & localroute::kDown) result |= localroute::kRight;
      if (dirs & localroute::kRight) result |= localroute::kUp;
    }
    return result;
  };

  std::vector<localroute::Pin> transformed = pins;
  for (localroute::Pin& pin : transformed) {
    if (flip_horizontal) {
      pin.x = 1.0 - pin.x;
      const bool left = (pin.dirs & localroute::kLeft) != 0;
      const bool right = (pin.dirs & localroute::kRight) != 0;
      pin.dirs &= ~(localroute::kLeft | localroute::kRight);
      if (left) pin.dirs |= localroute::kRight;
      if (right) pin.dirs |= localroute::kLeft;
    } else if (clockwise) {
      const double x = pin.x;
      pin.x = 1.0 - pin.y;
      pin.y = x;
      pin.dirs = rotate_dirs(pin.dirs);
    } else {
      const double x = pin.x;
      pin.x = pin.y;
      pin.y = 1.0 - x;
      pin.dirs = rotate_dirs(pin.dirs);
    }
  }

  if (mode == PortRotationMode::kPhysical || flip_horizontal) {
    return transformed;
  }

  // Default Port Rotation re-orders pins per resulting edge in canonical
  // increasing ID order (top-to-bottom on Left/Right, left-to-right on
  // Top/Bottom).
  std::vector<std::size_t> side_indices[4];
  for (std::size_t i = 0; i < transformed.size(); ++i) {
    const PinSide side = ClassifyPinSide(transformed[i]);
    side_indices[static_cast<int>(side)].push_back(i);
  }
  for (int s = 0; s < 4; ++s) {
    auto& idxs = side_indices[s];
    if (idxs.size() <= 1) {
      continue;
    }
    std::stable_sort(idxs.begin(), idxs.end(),
                     [&](std::size_t ia, std::size_t ib) {
                       return transformed[ia].id < transformed[ib].id;
                     });
    const int n = static_cast<int>(idxs.size());
    for (int k = 0; k < n; ++k) {
      const double frac = (2.0 * k + 1.0) / (2.0 * n);
      localroute::Pin& p = transformed[idxs[static_cast<std::size_t>(k)]];
      if (s == static_cast<int>(PinSide::kLeft) ||
          s == static_cast<int>(PinSide::kRight)) {
        p.y = frac;
      } else {
        p.x = frac;
      }
    }
  }
  return transformed;
}

struct SignalDimensionAnchor {
  localroute::Point point;
  bool is_vertical = false;
  bool is_target_end = false;
};

inline std::vector<SignalDimensionAnchor> ComputeSignalDimensionAnchors(
    const std::vector<localroute::Point>& points, double inv_zoom) {
  std::vector<SignalDimensionAnchor> anchors;
  if (points.size() < 2) {
    return anchors;
  }
  double total_len = 0.0;
  for (std::size_t i = 0; i + 1 < points.size(); ++i) {
    total_len += std::hypot(points[i + 1].x - points[i].x,
                            points[i + 1].y - points[i].y);
  }
  if (total_len < 1e-3) {
    return anchors;
  }

  auto point_at_distance = [&](double target_dist, bool from_end) {
    double rem = target_dist;
    const std::size_t n = points.size();
    for (std::size_t step = 0; step + 1 < n; ++step) {
      const std::size_t i = from_end ? (n - 1 - step) : step;
      const std::size_t j = from_end ? (n - 2 - step) : (step + 1);
      const double dx = points[j].x - points[i].x;
      const double dy = points[j].y - points[i].y;
      const double seg_len = std::hypot(dx, dy);
      if (seg_len < 1e-6) {
        continue;
      }
      if (rem <= seg_len || step + 2 == n) {
        const double t = std::clamp(rem / seg_len, 0.0, 1.0);
        const double px = points[i].x + dx * t;
        const double py = points[i].y + dy * t;
        const bool is_vertical = std::abs(dx) < std::abs(dy);
        return SignalDimensionAnchor{
            localroute::Point{px, py + (is_vertical ? 0.0 : -6.0 * inv_zoom)},
            is_vertical, from_end};
      }
      rem -= seg_len;
    }
    return SignalDimensionAnchor{points.front(), false, from_end};
  };

  const double src_inset = std::min(16.0 * inv_zoom, total_len * 0.28);
  anchors.push_back(point_at_distance(src_inset, false));
  if (total_len >= 48.0 * inv_zoom) {
    const double dst_inset = std::min(22.0 * inv_zoom, total_len * 0.30);
    anchors.push_back(point_at_distance(dst_inset, true));
  }
  return anchors;
}

inline std::vector<localroute::Point> ComputeSignalDimensionLabelPoints(
    const std::vector<localroute::Point>& points, double inv_zoom) {
  std::vector<localroute::Point> pts;
  for (const SignalDimensionAnchor& a :
       ComputeSignalDimensionAnchors(points, inv_zoom)) {
    pts.push_back(a.point);
  }
  return pts;
}

}  // namespace canvas::core

#endif  // LOCALROUTE_CANVAS_CORE_CANVAS_GEOMETRY_CORE_H_
