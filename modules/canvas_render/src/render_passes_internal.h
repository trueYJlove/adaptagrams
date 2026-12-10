// Internal color conversion and geometry helpers shared across render passes.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#ifndef LOCALROUTE_CANVAS_RENDER_SRC_RENDER_PASSES_INTERNAL_H_
#define LOCALROUTE_CANVAS_RENDER_SRC_RENDER_PASSES_INTERNAL_H_

#include <QColor>
#include <QPainter>
#include <cstdint>

#include "canvas/render/render_passes.h"

namespace canvas::render::detail {

inline QColor Rgba(std::uint32_t rgba) {
  return QColor::fromRgba(static_cast<QRgb>(rgba));
}

inline QColor DomainColor(core::PhysicalDomain domain, bool enabled,
                          const core::ThemeConfig& theme) {
  return ResolveDomainColor(domain, enabled, theme);
}

inline void ApplyCameraTransform(QPainter& painter,
                                 const ViewportCamera& camera) {
  painter.translate(camera.pan_x(), camera.pan_y());
  painter.scale(camera.zoom(), camera.zoom());
}

}  // namespace canvas::render::detail

#endif  // LOCALROUTE_CANVAS_RENDER_SRC_RENDER_PASSES_INTERNAL_H_
