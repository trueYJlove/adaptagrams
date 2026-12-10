// Qt geometry wrappers over canvas_core geometric primitives.
// Re-exports core pin/polyline helpers and adds CrispRect and GainTriangle.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_CANVAS_GEOMETRY_H_
#define LOCALROUTE_CANVAS_WIDGETS_CANVAS_GEOMETRY_H_

#include <QPointF>
#include <QPolygonF>
#include <QRectF>
#include <algorithm>
#include <cmath>

#include "canvas/core/canvas_geometry_core.h"

namespace canvas_geometry {

using canvas::core::BuildPinsForCounts;
using canvas::core::ClassifyPinSide;
using canvas::core::CrispCoord;
using canvas::core::IsInputPinSide;
using canvas::core::PinOutwardNormal;
using canvas::core::PinPos;
using canvas::core::PinSide;
using canvas::core::PointsBounds;
using canvas::core::PortRotationMode;
using canvas::core::SegmentIntersectsRect;
using canvas::core::SimplifyPolyline;
using canvas::core::TransformBlockPins;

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

inline double PointToSegDistSq(QPointF point, QPointF a, QPointF b) {
  return canvas::core::PointToSegmentDistSq({point.x(), point.y()},
                                            {a.x(), a.y()}, {b.x(), b.y()});
}

inline localroute::Point ProjectPointToSeg(QPointF point, QPointF a,
                                           QPointF b) {
  return canvas::core::ProjectPointToSegment({point.x(), point.y()},
                                             {a.x(), a.y()}, {b.x(), b.y()});
}

}  // namespace canvas_geometry

#endif  // LOCALROUTE_CANVAS_WIDGETS_CANVAS_GEOMETRY_H_
