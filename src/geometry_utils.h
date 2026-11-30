#ifndef LOCALROUTE_SRC_GEOMETRY_UTILS_H_
#define LOCALROUTE_SRC_GEOMETRY_UTILS_H_

#include <algorithm>

#include "localroute/local_route_solver.h"

namespace localroute {

inline double RectPointGap(Rect r, Point p) {
  const double dx = std::max({r.l - p.x, p.x - r.r, 0.0});
  const double dy = std::max({r.t - p.y, p.y - r.b, 0.0});
  return std::max(dx, dy);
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

}  // namespace localroute

#endif  // LOCALROUTE_SRC_GEOMETRY_UTILS_H_
