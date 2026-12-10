// Implements ViewportCamera zoom-at-anchor, fit-rect, and pan transforms.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#include "canvas/render/viewport_camera.h"

#include <algorithm>
#include <cmath>

namespace canvas::render {

void ViewportCamera::SetViewport(double width_px, double height_px,
                                 double dpr) {
  viewport_width_ = std::max(1.0, width_px);
  viewport_height_ = std::max(1.0, height_px);
  dpr_ = std::max(1.0, dpr);
}

void ViewportCamera::SetZoom(double zoom, double min_zoom, double max_zoom) {
  zoom_ = std::clamp(zoom, min_zoom, max_zoom);
}

void ViewportCamera::SetPan(double pan_x, double pan_y) {
  pan_x_ = pan_x;
  pan_y_ = pan_y;
}

QPointF ViewportCamera::WorldToScreen(localroute::Point world) const {
  return QPointF(world.x * zoom_ + pan_x_, world.y * zoom_ + pan_y_);
}

QPointF ViewportCamera::WorldToScreen(const QPointF& world) const {
  return QPointF(world.x() * zoom_ + pan_x_, world.y() * zoom_ + pan_y_);
}

QRectF ViewportCamera::WorldToScreen(const localroute::Rect& world) const {
  const QPointF tl = WorldToScreen(localroute::Point{world.l, world.t});
  const QPointF br = WorldToScreen(localroute::Point{world.r, world.b});
  return QRectF(tl, br);
}

QPointF ViewportCamera::ScreenToWorld(const QPointF& screen) const {
  const double safe_z = std::max(zoom_, 1e-6);
  return QPointF((screen.x() - pan_x_) / safe_z,
                 (screen.y() - pan_y_) / safe_z);
}

localroute::Rect ViewportCamera::VisibleWorldRect() const {
  const QPointF tl = ScreenToWorld(QPointF(0.0, 0.0));
  const QPointF br =
      ScreenToWorld(QPointF(viewport_width_, viewport_height_));
  return {std::min(tl.x(), br.x()), std::min(tl.y(), br.y()),
          std::max(tl.x(), br.x()), std::max(tl.y(), br.y())};
}

void ViewportCamera::SetZoomAtAnchor(double new_zoom,
                                     const QPointF& screen_anchor,
                                     double min_zoom, double max_zoom) {
  const QPointF world_anchor = ScreenToWorld(screen_anchor);
  zoom_ = std::clamp(new_zoom, min_zoom, max_zoom);
  pan_x_ = screen_anchor.x() - world_anchor.x() * zoom_;
  pan_y_ = screen_anchor.y() - world_anchor.y() * zoom_;
}

void ViewportCamera::FitRect(const localroute::Rect& bounds,
                             double padding_fraction, double min_padding_px,
                             double min_zoom, double max_zoom) {
  const double w = std::max(1.0, bounds.r - bounds.l);
  const double h = std::max(1.0, bounds.b - bounds.t);
  const double pad_x =
      std::max(min_padding_px, viewport_width_ * std::clamp(padding_fraction, 0.0, 0.45));
  const double pad_y =
      std::max(min_padding_px, viewport_height_ * std::clamp(padding_fraction, 0.0, 0.45));
  const double avail_w = std::max(16.0, viewport_width_ - 2.0 * pad_x);
  const double avail_h = std::max(16.0, viewport_height_ - 2.0 * pad_y);
  const double fit_zoom = std::min(avail_w / w, avail_h / h);
  zoom_ = std::clamp(fit_zoom, min_zoom, max_zoom);
  const double world_cx = (bounds.l + bounds.r) * 0.5;
  const double world_cy = (bounds.t + bounds.b) * 0.5;
  pan_x_ = viewport_width_ * 0.5 - world_cx * zoom_;
  pan_y_ = viewport_height_ * 0.5 - world_cy * zoom_;
}

void ViewportCamera::Reset100KeepingCenter() {
  const QPointF world_center =
      ScreenToWorld(QPointF(viewport_width_ * 0.5, viewport_height_ * 0.5));
  zoom_ = 1.0;
  pan_x_ = viewport_width_ * 0.5 - world_center.x();
  pan_y_ = viewport_height_ * 0.5 - world_center.y();
}

void ViewportCamera::PanByScreenDelta(double dx_px, double dy_px) {
  pan_x_ += dx_px;
  pan_y_ += dy_px;
}

}  // namespace canvas::render
