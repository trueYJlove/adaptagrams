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
