// Declares vector block-face symbol painting and thumbnail rendering helpers.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#ifndef LOCALROUTE_CANVAS_RENDER_BLOCK_SYMBOL_PAINTER_H_
#define LOCALROUTE_CANVAS_RENDER_BLOCK_SYMBOL_PAINTER_H_

#include <QColor>
#include <QFont>
#include <QImage>
#include <QPainter>
#include <QRectF>

#include "canvas/core/block_registry.h"
#include "canvas/core/canvas_model.h"
#include "canvas/core/theme_config.h"

namespace canvas::render {

/// Resolves the busbar stroke/node color from explicit foreground override,
/// nominal voltage level (kV), or default deep slate (#0f172a).
QColor ResolveBusbarColor(const core::CanvasBlockState* visual,
                          const core::ThemeConfig& theme);

/// Draws an explicit linear busbar (4.5 px heavy bar + SLD '///' end slashes)
/// in either horizontal or vertical orientation matching `rect`.
void DrawBusbarShape(QPainter& painter, const QRectF& rect,
                     const core::CanvasBlockState* visual,
                     const core::ThemeConfig& theme,
                     bool halo_stroke_only = false);

/// Returns true for power-grid symbols whose IEEE/IEC single-line glyph
/// replaces the outer rectangular box.
bool IsBorderlessPowerGridSymbol(const std::string& type_id);

/// Renders crisp, resolution-independent vector iconography and formatted face
/// parameters for semantic block kinds (Scope, UnitDelay, PhysicalComponent,
/// DataStore, Constant, Obstacle, etc.). Qt5::Gui only.
void DrawBlockVectorSymbol(QPainter& painter,
                           const core::CanvasBlockState& visual,
                           const QRectF& rect, const QColor& fg,
                           const QFont& body_font, bool is_obstacle,
                           const core::ThemeConfig& theme);

/// Renders a high-DPI preview image of a BlockDescriptor for palettes and
/// insert dialogs without depending on QtWidgets.
QImage RenderBlockDescriptorIconImage(const core::BlockDescriptor& desc,
                                      int logical_w, int logical_h,
                                      double dpr = 2.0);

}  // namespace canvas::render

#endif  // LOCALROUTE_CANVAS_RENDER_BLOCK_SYMBOL_PAINTER_H_
