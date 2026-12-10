// Internal cosmetic pen, text, and physical-symbol helpers for symbol painters.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#ifndef LOCALROUTE_CANVAS_RENDER_SRC_BLOCK_SYMBOL_PAINTER_INTERNAL_H_
#define LOCALROUTE_CANVAS_RENDER_SRC_BLOCK_SYMBOL_PAINTER_INTERNAL_H_

#include <QColor>
#include <QFont>
#include <QPainter>
#include <QPen>
#include <QRectF>
#include <QString>
#include <QTransform>
#include <algorithm>
#include <cmath>

#include "canvas/core/canvas_model.h"
#include "canvas/core/theme_config.h"
#include "canvas/render/render_passes.h"

namespace canvas::render::detail {

inline QPen MakeCosmeticPen(const QColor& col, double width,
                            Qt::PenStyle style = Qt::SolidLine,
                            Qt::PenCapStyle cap = Qt::RoundCap,
                            Qt::PenJoinStyle join = Qt::RoundJoin) {
  QPen pen(col, width, style, cap, join);
  pen.setMiterLimit(4.0);
  pen.setCosmetic(true);
  return pen;
}

inline void DrawCrispFaceText(QPainter& painter, const QRectF& world_rect,
                              int flags, const QString& text,
                              const QFont& base_font) {
  const QTransform& xf = painter.worldTransform();
  const bool pure_uniform_scale = std::abs(xf.m12()) <= 1e-6 &&
                                  std::abs(xf.m21()) <= 1e-6 &&
                                  xf.m11() > 1e-3 && xf.m22() > 1e-3;
  const double base_pt =
      base_font.pointSizeF() > 0.0 ? base_font.pointSizeF() : 9.0;
  if (!pure_uniform_scale) {
    painter.save();
    painter.setRenderHint(QPainter::TextAntialiasing, true);
    painter.setFont(
        MakeCanvasFont(base_font.family(), base_pt, base_font.weight()));
    painter.drawText(world_rect, flags, text);
    painter.restore();
    return;
  }
  const QRectF scr = xf.mapRect(world_rect);
  painter.save();
  painter.resetTransform();
  painter.setRenderHint(QPainter::TextAntialiasing, true);
  painter.setFont(MakeCanvasFont(base_font.family(),
                                 std::max(1.0, base_pt * xf.m11()),
                                 base_font.weight()));
  painter.drawText(scr, flags, text);
  painter.restore();
}

void DrawPhysicalComponentSymbol(QPainter& painter,
                                 const core::CanvasBlockState& visual,
                                 const QRectF& rect, const QColor& fg,
                                 const QFont& body_font,
                                 const core::ThemeConfig& theme);

}  // namespace canvas::render::detail

#endif  // LOCALROUTE_CANVAS_RENDER_SRC_BLOCK_SYMBOL_PAINTER_INTERNAL_H_
