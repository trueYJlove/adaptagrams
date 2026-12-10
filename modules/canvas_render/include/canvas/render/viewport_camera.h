// Declares ViewportCamera mapping world coordinates to logical screen pixels.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#ifndef LOCALROUTE_CANVAS_RENDER_VIEWPORT_CAMERA_H_
#define LOCALROUTE_CANVAS_RENDER_VIEWPORT_CAMERA_H_

#include <QPointF>
#include <QRectF>

#include "localroute/local_route_solver.h"

namespace canvas::render {

/// Viewport transform mapping world coordinates <-> logical screen pixels.
// Maps world coordinates to logical screen px (screen = world * zoom + pan)
// while keeping HiDPI DPR decoupled and preserving anchor points during zoom.
class ViewportCamera {
 public:
  void SetViewport(double width_px, double height_px, double dpr = 1.0);
  void SetZoom(double zoom, double min_zoom = 0.05, double max_zoom = 10.0);
  void SetPan(double pan_x, double pan_y);

  QPointF WorldToScreen(localroute::Point world) const;
  QPointF WorldToScreen(const QPointF& world) const;
  QRectF WorldToScreen(const localroute::Rect& world) const;
  QPointF ScreenToWorld(const QPointF& screen) const;
  localroute::Rect VisibleWorldRect() const;

  void SetZoomAtAnchor(double new_zoom, const QPointF& screen_anchor,
                       double min_zoom = 0.05, double max_zoom = 10.0);
  void FitRect(const localroute::Rect& bounds, double padding_fraction,
               double min_padding_px, double min_zoom = 0.05,
               double max_zoom = 10.0);
  void Reset100KeepingCenter();
  void PanByScreenDelta(double dx_px, double dy_px);

  double zoom() const { return zoom_; }
  double pan_x() const { return pan_x_; }
  double pan_y() const { return pan_y_; }
  double viewport_width() const { return viewport_width_; }
  double viewport_height() const { return viewport_height_; }
  double dpr() const { return dpr_; }

 private:
  double zoom_ = 1.0;
  double pan_x_ = 0.0;
  double pan_y_ = 0.0;
  double viewport_width_ = 1280.0;
  double viewport_height_ = 720.0;
  double dpr_ = 1.0;
};

}  // namespace canvas::render

#endif  // LOCALROUTE_CANVAS_RENDER_VIEWPORT_CAMERA_H_
