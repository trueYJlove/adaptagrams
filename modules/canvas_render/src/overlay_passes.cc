// Implements GridBackgroundPass, AreaPass, InteractionPreview, ScreenOverlay.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#include <QColor>
#include <QFont>
#include <QFontMetricsF>
#include <QPainter>
#include <QPen>
#include <QPointF>
#include <QRectF>
#include <QString>
#include <algorithm>
#include <string>

#include "canvas/render/render_passes.h"
#include "render_passes_internal.h"

namespace canvas::render {

using detail::ApplyCameraTransform;
using detail::Rgba;

void GridBackgroundPass::Render(QPainter& painter,
                                const RenderSceneSnapshot& scene,
                                RenderFrameScratch& /*scratch*/,
                                RenderCacheManager& /*cache*/) const {
  const QRectF bg_rect(0.0, 0.0, scene.camera.viewport_width(),
                       scene.camera.viewport_height());
  painter.fillRect(bg_rect, Rgba(scene.theme.canvas_background));
}

void AreaPass::Render(QPainter& painter, const RenderSceneSnapshot& scene,
                      RenderFrameScratch& /*scratch*/,
                      RenderCacheManager& /*cache*/) const {
  if (!scene.model || scene.model->annotations().empty()) {
    return;
  }
  ApplyCameraTransform(painter, scene.camera);
  const localroute::Rect vp = scene.camera.VisibleWorldRect();
  for (const core::CanvasAnnotation& ann : scene.model->annotations()) {
    if (ann.kind != core::CanvasAnnotationKind::kArea) {
      continue;
    }
    if (ann.rect.r < vp.l || ann.rect.l > vp.r || ann.rect.b < vp.t ||
        ann.rect.t > vp.b) {
      continue;
    }
    const QColor fill =
        ann.color != 0 ? Rgba(ann.color) : Rgba(scene.theme.area_fill);
    const QRectF r(ann.rect.l, ann.rect.t, ann.rect.r - ann.rect.l,
                   ann.rect.b - ann.rect.t);
    painter.setPen(QPen(fill.darker(118), 1.0));
    painter.setBrush(fill);
    painter.drawRect(r);

    const double bar_h = std::min(22.0, r.height() * 0.35);
    if (bar_h >= 8.0) {
      QColor header = fill.darker(108);
      header.setAlpha(220);
      painter.fillRect(QRectF(r.left(), r.top(), r.width(), bar_h), header);
    }
    if (!ann.text.empty() && scene.camera.zoom() >= 0.25) {
      painter.setPen(Rgba(scene.theme.block_border));
      painter.drawText(r.adjusted(8.0, 2.0, -8.0, -2.0),
                       Qt::AlignLeft | Qt::AlignTop,
                       QString::fromUtf8(ann.text.data(),
                                         static_cast<int>(ann.text.size())));
    }
  }
}

void InteractionPreviewPass::Render(QPainter& painter,
                                    const RenderSceneSnapshot& scene,
                                    RenderFrameScratch& /*scratch*/,
                                    RenderCacheManager& /*cache*/) const {
  if (!scene.tool_overlay_callback) {
    return;
  }
  ApplyCameraTransform(painter, scene.camera);
  scene.tool_overlay_callback(painter);
}

void ScreenOverlayPass::Render(QPainter& painter,
                               const RenderSceneSnapshot& scene,
                               RenderFrameScratch& /*scratch*/,
                               RenderCacheManager& /*cache*/) const {
  if (scene.simulation_visual_preview_enabled && scene.model && scene.routes) {
    QFont vf(QStringLiteral("Consolas"), 8);
    painter.setFont(vf);
    const QFontMetricsF fm(vf);
    for (const auto& kv : *scene.routes) {
      const core::CanvasSignalState* sig = scene.model->FindSignal(kv.first);
      if (!sig || !sig->simulation_value_visible ||
          kv.second.points.size() < 2) {
        continue;
      }
      const auto& pts = kv.second.points;
      const localroute::Point& mid = pts[pts.size() / 2];
      const QPointF sp = scene.camera.WorldToScreen(mid);
      const std::string text_str =
          core::PortValueStateDisplayText(sig->value_state, sig->value_text);
      const QString text =
          QString::fromUtf8(text_str.data(), static_cast<int>(text_str.size()));
      const double w = std::max(54.0, fm.horizontalAdvance(text) + 14.0);
      const QRectF bubble(sp.x() + 6.0, sp.y() + 6.0, w, 20.0);
      const bool muted = core::PortValueStateIsMuted(sig->value_state);
      QFont row_font = vf;
      row_font.setItalic(muted);
      painter.setFont(row_font);
      painter.setPen(QPen(QColor(148, 163, 184), 1.0));
      painter.setBrush(QColor(255, 255, 255, 245));
      painter.drawRoundedRect(bubble, 4.0, 4.0);
      painter.setPen(muted ? QColor(100, 116, 139) : QColor(30, 41, 59));
      painter.drawText(bubble.adjusted(6.0, 0.0, -6.0, 0.0),
                       Qt::AlignVCenter | Qt::AlignLeft, text);
    }
  }
  if (!scene.selection || !scene.blocks ||
      scene.selection->selected_blocks().empty()) {
    return;
  }
  const bool draw_ref_brackets =
      scene.selection->SelectionCount() >= 2 &&
      scene.selection->reference_kind() == core::ReferenceSelectionKind::kBlock;
  const double zoom = scene.camera.zoom();
  const double sel_outline_w = ComputeBlockSelectionOutlineWidthPx(zoom);
  const double ref_outset =
      std::max(scene.theme.reference_outset_px, sel_outline_w + 4.0);
  for (localroute::Id id : scene.selection->selected_blocks()) {
    const auto bit = scene.blocks->find(id);
    if (bit == scene.blocks->end()) {
      continue;
    }
    const QRectF sr = scene.camera.WorldToScreen(bit->second.rect);
    DrawBlockSelectionFrame(
        painter, sr, zoom, scene.theme.block_border_world_px,
        Rgba(scene.theme.selection), Rgba(scene.theme.selection_glow), true);

    if (draw_ref_brackets && id == scene.selection->reference_block_id()) {
      const QRectF outer =
          ComputeSnappedBlockFrame(sr, zoom, scene.theme.block_border_world_px)
              .border_outer;
      const QRectF rr =
          outer.adjusted(-ref_outset, -ref_outset, ref_outset, ref_outset);
      const double arm = scene.theme.reference_arm_px;
      QPen ref_pen(Rgba(scene.theme.selection), 1.5, Qt::SolidLine,
                   Qt::SquareCap);
      ref_pen.setCosmetic(true);
      painter.setPen(ref_pen);
      painter.drawLine(rr.topLeft(), rr.topLeft() + QPointF(arm, 0.0));
      painter.drawLine(rr.topLeft(), rr.topLeft() + QPointF(0.0, arm));
      painter.drawLine(rr.topRight(), rr.topRight() + QPointF(-arm, 0.0));
      painter.drawLine(rr.topRight(), rr.topRight() + QPointF(0.0, arm));
      painter.drawLine(rr.bottomLeft(), rr.bottomLeft() + QPointF(arm, 0.0));
      painter.drawLine(rr.bottomLeft(), rr.bottomLeft() + QPointF(0.0, -arm));
      painter.drawLine(rr.bottomRight(), rr.bottomRight() + QPointF(-arm, 0.0));
      painter.drawLine(rr.bottomRight(), rr.bottomRight() + QPointF(0.0, -arm));
    }
  }
}

}  // namespace canvas::render
