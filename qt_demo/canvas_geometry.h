#ifndef LOCALROUTE_QT_DEMO_CANVAS_GEOMETRY_H_
#define LOCALROUTE_QT_DEMO_CANVAS_GEOMETRY_H_

#include <QPointF>
#include <QPolygonF>
#include <QRectF>
#include <algorithm>
#include <cmath>
#include <vector>

#include "localroute/local_route_solver.h"

namespace canvas_geometry {

enum class PinSide { kLeft = 0, kRight = 1, kTop = 2, kBottom = 3 };

inline double CrispCoord(double v) { return std::floor(v) + 0.5; }

inline QRectF CrispRect(const QRectF& r) {
  return QRectF(CrispCoord(r.left()), CrispCoord(r.top()),
                std::max(1.0, std::round(r.width())),
                std::max(1.0, std::round(r.height())));
}

inline QPolygonF GainTrianglePolygon(const QRectF& rect) {
  // Gain triangle points right (input on left base, output at apex).
  return QPolygonF({QPointF(rect.left(), rect.top()),
                    QPointF(rect.right(), rect.center().y()),
                    QPointF(rect.left(), rect.bottom())});
}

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

inline std::vector<localroute::Pin> BuildPinsForCounts(int left, int right,
                                                       int top, int bottom) {
  left = std::max(0, left);
  right = std::max(0, right);
  top = std::max(0, top);
  bottom = std::max(0, bottom);
  auto make_pin_id = [](int side_idx, int base, int i) -> localroute::Id {
    return i < 100 ? static_cast<localroute::Id>(base + i)
                   : static_cast<localroute::Id>(10000 + side_idx * 1000 + i);
  };
  std::vector<localroute::Pin> pins;
  pins.reserve(static_cast<std::size_t>(left + right + top + bottom));
  for (int i = 0; i < left; ++i) {
    const double fraction = (2.0 * i + 1.0) / (2.0 * left);
    pins.push_back({make_pin_id(0, 100, i), 0.0, fraction, localroute::kLeft});
  }
  for (int i = 0; i < right; ++i) {
    const double fraction = (2.0 * i + 1.0) / (2.0 * right);
    pins.push_back(
        {make_pin_id(1, 200, i), 1.0, fraction, localroute::kRight});
  }
  for (int i = 0; i < top; ++i) {
    const double fraction = (2.0 * i + 1.0) / (2.0 * top);
    pins.push_back({make_pin_id(2, 300, i), fraction, 0.0, localroute::kUp});
  }
  for (int i = 0; i < bottom; ++i) {
    const double fraction = (2.0 * i + 1.0) / (2.0 * bottom);
    pins.push_back({make_pin_id(3, 400, i), fraction, 1.0, localroute::kDown});
  }
  return pins;
}

inline double PointToSegDistSq(QPointF point, QPointF a, QPointF b) {
  const double vx = b.x() - a.x();
  const double vy = b.y() - a.y();
  const double length_sq = vx * vx + vy * vy;
  if (length_sq <= 1e-9) {
    const double dx = point.x() - a.x();
    const double dy = point.y() - a.y();
    return dx * dx + dy * dy;
  }
  const double t = std::clamp(
      ((point.x() - a.x()) * vx + (point.y() - a.y()) * vy) / length_sq, 0.0,
      1.0);
  const double dx = point.x() - (a.x() + t * vx);
  const double dy = point.y() - (a.y() + t * vy);
  return dx * dx + dy * dy;
}

inline localroute::Point ProjectPointToSeg(QPointF point, QPointF a, QPointF b) {
  const double vx = b.x() - a.x();
  const double vy = b.y() - a.y();
  const double length_sq = vx * vx + vy * vy;
  if (length_sq <= 1e-9) {
    return {a.x(), a.y()};
  }
  const double t = std::clamp(
      ((point.x() - a.x()) * vx + (point.y() - a.y()) * vy) / length_sq, 0.0,
      1.0);
  return {a.x() + t * vx, a.y() + t * vy};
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
    const bool col_x =
        std::abs(a.x - b.x) <= tol && std::abs(b.x - c.x) <= tol;
    const bool col_y =
        std::abs(a.y - b.y) <= tol && std::abs(b.y - c.y) <= tol;
    if (col_x || col_y) {
      continue;
    }
    out.push_back(b);
  }
  out.push_back(dedup.back());
  *pts = std::move(out);
}

}  // namespace canvas_geometry

#endif  // LOCALROUTE_QT_DEMO_CANVAS_GEOMETRY_H_
