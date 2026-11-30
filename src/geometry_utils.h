#ifndef LOCALROUTE_SRC_GEOMETRY_UTILS_H_
#define LOCALROUTE_SRC_GEOMETRY_UTILS_H_

#include <algorithm>
#include <limits>

#include "localroute/local_route_solver.h"

namespace localroute {

constexpr double kMinStubObstacleClearance = 2.0;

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

}  // namespace localroute

#endif  // LOCALROUTE_SRC_GEOMETRY_UTILS_H_
