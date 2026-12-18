// Shared orthogonal geometry predicates, buffer/stub helpers, polyline
// simplification, and generic route validation templates.
// See docs/guide/05_routing_astar_solver.md

#ifndef LOCALROUTE_SRC_GEOMETRY_UTILS_H_
#define LOCALROUTE_SRC_GEOMETRY_UTILS_H_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <stdexcept>
#include <tuple>
#include <vector>

#include "localroute/local_route_solver.h"

namespace localroute {

constexpr double kMinStubObstacleClearance = 2.0;
constexpr double kGeomEps = 1e-6;
constexpr double kMaxWorldCoord = 5e7;
constexpr double kMaxWireMatchEps = 1.5;
constexpr double kWireMatchNudgeRatio = 0.25;
constexpr double kDefaultSpatialGridCellSize = 256.0;

inline bool OrderedDoubleLess(double a, double b) {
  const bool fa = std::isfinite(a);
  const bool fb = std::isfinite(b);
  if (fa != fb) {
    return fa;
  }
  if (!fa) {
    return false;
  }
  return a < b;
}

inline bool FinitePt(Point p) {
  return std::isfinite(p.x) && std::isfinite(p.y) &&
         std::max(std::abs(p.x), std::abs(p.y)) <= kMaxWorldCoord;
}

inline bool FiniteRect(const Rect& r) {
  return std::isfinite(r.l) && std::isfinite(r.t) && std::isfinite(r.r) &&
         std::isfinite(r.b) && r.l <= r.r && r.t <= r.b &&
         std::max({std::abs(r.l), std::abs(r.r), std::abs(r.t),
                   std::abs(r.b)}) <= kMaxWorldCoord;
}

inline const Pin* FindPinPtr(const Block& b, Id pin_id) {
  for (const Pin& p : b.pins) {
    if (p.id == pin_id) {
      return &p;
    }
  }
  return nullptr;
}

inline const Pin& FindPinOrThrow(const Block& b, Id pin_id) {
  if (const Pin* p = FindPinPtr(b, pin_id)) {
    return *p;
  }
  throw std::invalid_argument("unknown pin");
}

inline void CheckBlockBox(Rect a) {
  if (!(a.l < a.r && a.t < a.b &&
        std::max({std::abs(a.l), std::abs(a.r), std::abs(a.t),
                  std::abs(a.b)}) <= 1e7)) {
    throw std::invalid_argument("invalid block rectangle");
  }
}

inline unsigned PrimaryPinDir(unsigned dirs) {
  if (dirs & kRight) return kRight;
  if (dirs & kLeft) return kLeft;
  if (dirs & kDown) return kDown;
  return kUp;
}

inline double SnapVal(double v, double grid) {
  if (!std::isfinite(grid) || !(grid > 0.0) || !std::isfinite(v)) {
    return v;
  }
  return std::round(v / grid) * grid;
}

inline double SnapValOutward(double v, double grid, bool upward) {
  if (!std::isfinite(grid) || !(grid > 0.0) || !std::isfinite(v)) {
    return v;
  }
  return upward ? (std::floor(v / grid) * grid) : (std::ceil(v / grid) * grid);
}

inline Point StepFromPin(Point p, unsigned dir, double dist) {
  switch (dir) {
    case kRight:
      return {p.x + dist, p.y};
    case kLeft:
      return {p.x - dist, p.y};
    case kDown:
      return {p.x, p.y + dist};
    case kUp:
      return {p.x, p.y - dist};
    default:
      return p;
  }
}

inline bool CoaxialOrtho(unsigned d1, unsigned d2) {
  if (d1 == 0 || d2 == 0) {
    return false;
  }
  return ((d1 & (kLeft | kRight)) && (d2 & (kLeft | kRight))) ||
         ((d1 & (kUp | kDown)) && (d2 & (kUp | kDown)));
}

inline Rect RouteBounds(const std::vector<Point>& points) {
  if (points.empty()) {
    return {};
  }
  Rect bounds = Box(points.front(), points.front());
  for (const Point& point : points) {
    bounds.l = std::min(bounds.l, point.x);
    bounds.t = std::min(bounds.t, point.y);
    bounds.r = std::max(bounds.r, point.x);
    bounds.b = std::max(bounds.b, point.y);
  }
  return bounds;
}

inline double RectPointGap(Rect r, Point p) {
  const double dx = std::max({r.l - p.x, p.x - r.r, 0.0});
  const double dy = std::max({r.t - p.y, p.y - r.b, 0.0});
  return std::max(dx, dy);
}

inline double FrontGap(Rect r, Point p, unsigned dirs) {
  double best = std::numeric_limits<double>::infinity();
  if ((dirs & kLeft) && r.r <= p.x && r.t < p.y && p.y < r.b) {
    best = std::min(best, p.x - r.r);
  }
  if ((dirs & kRight) && r.l >= p.x && r.t < p.y && p.y < r.b) {
    best = std::min(best, r.l - p.x);
  }
  if ((dirs & kUp) && r.b <= p.y && r.l < p.x && p.x < r.r) {
    best = std::min(best, p.y - r.b);
  }
  if ((dirs & kDown) && r.t >= p.y && r.l < p.x && p.x < r.r) {
    best = std::min(best, r.t - p.y);
  }
  return best;
}

inline double PinchedBuffer(double gap, double base_buffer) {
  if (gap >= 2.0 * base_buffer) {
    return base_buffer;
  }
  return std::clamp(gap * 0.5 - 0.5, 0.0, base_buffer);
}

inline double EffectiveObstacleBuffer(Rect obs_rect, Point a, Point b,
                                      double base_buffer) {
  const double g =
      std::min(RectPointGap(obs_rect, a), RectPointGap(obs_rect, b));
  return PinchedBuffer(g, base_buffer);
}

inline double EffectiveMinDstStub(double base_min_dst_stub, double facing_gap,
                                  double src_buf, double dst_buf) {
  if (base_min_dst_stub <= 0.0) {
    return 0.0;
  }
  if (std::isfinite(facing_gap) && facing_gap > 0.0 &&
      facing_gap < base_min_dst_stub + src_buf) {
    const double avail_stub = std::max(0.0, facing_gap - src_buf);
    return std::min(base_min_dst_stub, std::min(avail_stub, dst_buf));
  }
  return base_min_dst_stub;
}

inline double FacingBlockGap(Rect src_rect, unsigned src_dirs, Rect dst_rect,
                             unsigned dst_dirs, double ortho_pad) {
  double best = std::numeric_limits<double>::infinity();
  const bool y_overlap = src_rect.t - ortho_pad < dst_rect.b &&
                         dst_rect.t - ortho_pad < src_rect.b;
  if (y_overlap) {
    if ((src_dirs & kRight) && (dst_dirs & kLeft) && dst_rect.l > src_rect.r) {
      best = std::min(best, dst_rect.l - src_rect.r);
    }
    if ((src_dirs & kLeft) && (dst_dirs & kRight) && src_rect.l > dst_rect.r) {
      best = std::min(best, src_rect.l - dst_rect.r);
    }
  }
  const bool x_overlap = src_rect.l - ortho_pad < dst_rect.r &&
                         dst_rect.l - ortho_pad < src_rect.r;
  if (x_overlap) {
    if ((src_dirs & kDown) && (dst_dirs & kUp) && dst_rect.t > src_rect.b) {
      best = std::min(best, dst_rect.t - src_rect.b);
    }
    if ((src_dirs & kUp) && (dst_dirs & kDown) && src_rect.t > dst_rect.b) {
      best = std::min(best, src_rect.t - dst_rect.b);
    }
  }
  return std::isfinite(best) ? best : 0.0;
}

inline constexpr double kMinPinchedBuf = 2.0;

struct FacingTerminalTuning {
  double facing_gap = 0.0;
  double src_buf = 0.0;
  double dst_buf = 0.0;
  double eff_min_dst_stub = 0.0;
  bool pinched = false;
};

inline FacingTerminalTuning ComputeFacingTerminalTuning(
    const Config& cfg, Id src_id, Rect src_rect, unsigned sp_dirs, Id dst_id,
    Rect dst_rect, unsigned dp_dirs, double base_src_buf, double base_dst_buf) {
  FacingTerminalTuning res;
  res.src_buf = base_src_buf;
  res.dst_buf = base_dst_buf;
  if (src_id != dst_id) {
    res.facing_gap =
        FacingBlockGap(src_rect, sp_dirs, dst_rect, dp_dirs, cfg.buffer);
  }
  const double min_pinch_gap = std::min(2.0 * kMinPinchedBuf, cfg.buffer);
  if (cfg.min_dst_stub > 0.0 && res.facing_gap > min_pinch_gap &&
      res.facing_gap < 2.0 * cfg.buffer) {
    const double p = PinchedBuffer(res.facing_gap, cfg.buffer);
    if (p < res.src_buf || p < res.dst_buf) {
      res.src_buf = std::min(res.src_buf, p);
      res.dst_buf = std::min(res.dst_buf, p);
      res.pinched = true;
    }
  }
  res.eff_min_dst_stub = EffectiveMinDstStub(cfg.min_dst_stub, res.facing_gap,
                                             res.src_buf, res.dst_buf);
  return res;
}

inline double StubAwareObstacleBuffer(Rect r, Point a, Point b,
                                      unsigned dst_dirs, double base,
                                      double min_stub) {
  const double buf = EffectiveObstacleBuffer(r, a, b, base);
  if (min_stub <= 0.0) {
    return buf;
  }
  const double fg = FrontGap(r, b, dst_dirs);
  if (fg >= min_stub + base) {
    return buf;
  }
  const double room = fg - min_stub;
  const double max_safe = std::max(0.0, std::min(fg, RectPointGap(r, a)) - 0.5);
  return room < kMinStubObstacleClearance
             ? std::min(std::max(buf, kMinStubObstacleClearance), max_safe)
             : std::min(buf, room);
}

inline Point PinPosition(Rect a, const Pin& p) {
  return {p.x == 1.0 ? a.r : a.l + p.x * (a.r - a.l),
          p.y == 1.0 ? a.b : a.t + p.y * (a.b - a.t)};
}

inline unsigned OrthoDir(Point a, Point b) {
  if (a == b) {
    return 0;
  }
  if (a.x == b.x) {
    return a.y < b.y ? kDown : kUp;
  }
  if (a.y == b.y) {
    return a.x < b.x ? kRight : kLeft;
  }
  return 0;
}

inline bool Crosses(Point a, Point b, Rect r) {
  const Rect s = Box(a, b);
  return s.r > r.l && s.l < r.r && s.b > r.t && s.t < r.b;
}

inline void SimplifyOrthoPoints(std::vector<Point>* pts) {
  auto& p = *pts;
  std::size_t count = 0;
  for (const Point v : p) {
    if (count >= 1 && v == p[count - 1]) {
      continue;
    }
    while (count >= 2 && CoaxialOrtho(OrthoDir(p[count - 2], p[count - 1]),
                                      OrthoDir(p[count - 1], v))) {
      --count;
    }
    if (count >= 1 && v == p[count - 1]) {
      continue;
    }
    p[count++] = v;
  }
  p.resize(count);
}

inline std::vector<Point> SimplifyOrtho(std::vector<Point> pts) {
  SimplifyOrthoPoints(&pts);
  return pts;
}

inline bool OrthoSegmentsTouchOrOverlap(Point a0, Point a1, Point b0, Point b1,
                                        double eps = kGeomEps) {
  const bool a_h = std::abs(a0.y - a1.y) <= eps;
  const bool a_v = std::abs(a0.x - a1.x) <= eps;
  const bool b_h = std::abs(b0.y - b1.y) <= eps;
  const bool b_v = std::abs(b0.x - b1.x) <= eps;

  if (a_h && b_h) {
    if (std::abs(a0.y - b0.y) > eps) {
      return false;
    }
    return std::max(std::min(a0.x, a1.x), std::min(b0.x, b1.x)) <=
           std::min(std::max(a0.x, a1.x), std::max(b0.x, b1.x)) + eps;
  }
  if (a_v && b_v) {
    if (std::abs(a0.x - b0.x) > eps) {
      return false;
    }
    return std::max(std::min(a0.y, a1.y), std::min(b0.y, b1.y)) <=
           std::min(std::max(a0.y, a1.y), std::max(b0.y, b1.y)) + eps;
  }
  if (a_h && b_v) {
    const double hx0 = std::min(a0.x, a1.x);
    const double hx1 = std::max(a0.x, a1.x);
    const double hy = 0.5 * (a0.y + a1.y);
    const double vx = 0.5 * (b0.x + b1.x);
    const double vy0 = std::min(b0.y, b1.y);
    const double vy1 = std::max(b0.y, b1.y);
    return vx >= hx0 - eps && vx <= hx1 + eps && hy >= vy0 - eps &&
           hy <= vy1 + eps;
  }
  if (a_v && b_h) {
    return OrthoSegmentsTouchOrOverlap(b0, b1, a0, a1, eps);
  }
  return false;
}

inline bool OrthoSegmentsCollinearOverlap(Point a0, Point a1, Point b0,
                                          Point b1, double match_eps = kGeomEps,
                                          double min_overlap = kGeomEps,
                                          double axis_eps = kGeomEps) {
  const bool a_h = std::abs(a0.y - a1.y) <= axis_eps;
  const bool a_v = std::abs(a0.x - a1.x) <= axis_eps;
  const bool b_h = std::abs(b0.y - b1.y) <= axis_eps;
  const bool b_v = std::abs(b0.x - b1.x) <= axis_eps;
  if (a_h && b_h) {
    if (std::abs(a0.y - b0.y) > match_eps) {
      return false;
    }
    const double lo = std::max(std::min(a0.x, a1.x), std::min(b0.x, b1.x));
    const double hi = std::min(std::max(a0.x, a1.x), std::max(b0.x, b1.x));
    return hi > lo + min_overlap;
  }
  if (a_v && b_v) {
    if (std::abs(a0.x - b0.x) > match_eps) {
      return false;
    }
    const double lo = std::max(std::min(a0.y, a1.y), std::min(b0.y, b1.y));
    const double hi = std::min(std::max(a0.y, a1.y), std::max(b0.y, b1.y));
    return hi > lo + min_overlap;
  }
  return false;
}

// A full check on long, simplified open paths must not turn endpoint
// reuse into a quadratic scan. Keep horizontal segments active at both
// endpoints. A vertical query can skip at most its two neighbors before
// finding a conflict. Parallel segments may not share even one point.
inline bool SweepOrthoSelfContact(const std::vector<Point>& points) {
  enum Kind { kOpen, kVertical, kClose };
  struct Event {
    double x;
    Kind kind;
    double lo;
    double hi;
    std::size_t segment;
  };
  std::vector<Event> events;
  events.reserve(2 * points.size());
  for (std::size_t i = 1; i < points.size(); ++i) {
    const Rect box = Box(points[i - 1], points[i]);
    if (box.l == box.r) {
      events.push_back({box.l, kVertical, box.t, box.b, i});
    } else {
      events.push_back({box.l, kOpen, box.t, box.t, i});
      events.push_back({box.r, kClose, box.t, box.t, i});
    }
  }
  std::sort(events.begin(), events.end(), [](const Event& a, const Event& b) {
    return std::tie(a.x, a.kind, a.lo) < std::tie(b.x, b.kind, b.lo);
  });
  std::map<double, std::size_t> active;
  const Event* previous_vertical = nullptr;
  for (const auto& e : events) {
    if (e.kind == kOpen) {
      if (!active.emplace(e.lo, e.segment).second) {
        return true;
      }
    } else if (e.kind == kClose) {
      active.erase(e.lo);
    } else {
      if (previous_vertical && previous_vertical->x == e.x &&
          previous_vertical->hi >= e.lo) {
        return true;
      }
      previous_vertical = &e;
      for (auto it = active.lower_bound(e.lo);
           it != active.end() && it->first <= e.hi; ++it) {
        if (it->second + 1 != e.segment && e.segment + 1 != it->second) {
          return true;
        }
      }
    }
  }
  return false;
}

// On an orthogonal polyline a closed segment is exactly its bounding box.
// Visit only pairs involving a changed segment (indexed by its end point).
// Non-neighbors may not even touch, except at a closed route's shared pin.
inline bool HasOrthoSelfContact(const std::vector<Point>& points,
                                std::size_t first, std::size_t last) {
  constexpr std::size_t kDirectLimit = 128;
  if (points.size() > kDirectLimit && first == 1 && last + 1 == points.size() &&
      !(points.front() == points.back())) {
    return SweepOrthoSelfContact(points);
  }
  for (std::size_t i = 1; i <= last; ++i) {
    const std::size_t end = i < first ? last + 1 : points.size();
    const Rect segment = Box(points[i - 1], points[i]);
    for (std::size_t j = std::max(first, i + 2); j < end; ++j) {
      if (!segment.Intersects(Box(points[j - 1], points[j]))) {
        continue;
      }
      if (i == 1 && j + 1 == points.size() && points.front() == points.back() &&
          !OrthoSegmentsCollinearOverlap(points[i - 1], points[i],
                                         points[j - 1], points[j])) {
        continue;
      }
      return true;
    }
  }
  return false;
}

inline bool CanExitBlock(Point end, Point next, Rect own, Rect buffered) {
  return !buffered.Inside(next) &&
         (own.Inside(end) || !Crosses(end, next, own));
}

template <typename ForEachCandidateFn>
inline double ComputeTerminalBufGeneric(ForEachCandidateFn&& for_each_candidate,
                                        Id src_id, Id dst_id, Point pin_pt,
                                        double base_buffer) {
  double buf = base_buffer;
  for_each_candidate(Box(pin_pt, pin_pt).Pad(2.0 * base_buffer),
                     [&](Id id, const Rect& r) {
                       if (id == src_id || id == dst_id || r.Inside(pin_pt)) {
                         return true;
                       }
                       const double g = RectPointGap(r, pin_pt);
                       if (g < 2.0 * base_buffer) {
                         buf = std::min(buf, PinchedBuffer(g, base_buffer));
                       }
                       return true;
                     });
  return buf;
}

// Generic stateless orthogonal polyline validator and simplifier parameterized
// by a candidate-obstacle enumerator. Unlike
// LocalOrthogonalRouter::ValidateAndSimplifyRoute(), this template does not
// enforce eff_min_dst_stub, StubAwareObstacleBuffer, or third_party_clearance,
// and does not perform ValidateNudgedMiddleSegment() single-segment checks.
template <typename ForEachCandidateFn>
inline bool ValidateAndSimplifyOrthoRoute(
    ForEachCandidateFn&& for_each_candidate, Id src_id, Id dst_id,
    unsigned src_dirs, unsigned dst_dirs, const Rect& src_rect,
    const Rect& dst_rect, Point a, Point b, double src_buf, double dst_buf,
    const Rect& aa, const Rect& bb, double base_buffer,
    std::vector<Point>* points) {
  if (!points) {
    return false;
  }
  const double obs_buf = std::max(0.0, base_buffer);
  auto& p = *points;
  if (!std::all_of(p.begin(), p.end(), FinitePt)) {
    return false;
  }
  SimplifyOrthoPoints(&p);

  if (p.size() < 2 || !(p.front() == a && p.back() == b) ||
      !(OrthoDir(a, p[1]) & src_dirs) ||
      !(OrthoDir(b, p[p.size() - 2]) & dst_dirs)) {
    return false;
  }

  for (std::size_t j = 1; j < p.size(); ++j) {
    if (!OrthoDir(p[j - 1], p[j])) {
      return false;
    }
  }
  if (p.size() >= 4 &&
      (p.front() == p.back() || HasOrthoSelfContact(p, 1, p.size() - 1))) {
    return false;
  }
  for (std::size_t j = 1; j < p.size(); ++j) {
    const Point u = p[j - 1];
    const Point v = p[j];
    const bool ok =
        for_each_candidate(Box(u, v).Pad(obs_buf), [&](Id id, const Rect& raw) {
          double buf = 0.0;
          if (id == src_id) {
            buf = src_buf;
          } else if (id == dst_id) {
            buf = dst_buf;
          } else {
            buf = EffectiveObstacleBuffer(raw, a, b, obs_buf);
          }
          const Rect rect = raw.Pad(buf);
          if (!Crosses(u, v, rect)) {
            return true;
          }
          if ((id == src_id && j == 1 && CanExitBlock(u, v, src_rect, aa)) ||
              (id == dst_id && j + 1 == p.size() &&
               CanExitBlock(v, u, dst_rect, bb))) {
            return true;
          }
          return false;
        });
    if (!ok) {
      return false;
    }
  }
  return true;
}

}  // namespace localroute

#endif  // LOCALROUTE_SRC_GEOMETRY_UTILS_H_
