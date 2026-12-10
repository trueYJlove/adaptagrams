// Implements BlockAndAnnotationPass for blocks, ports, badges, and notes.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#include <QBrush>
#include <QColor>
#include <QFont>
#include <QFontMetricsF>
#include <QImage>
#include <QPainter>
#include <QPen>
#include <QPointF>
#include <QPolygonF>
#include <QRectF>
#include <QString>
#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <vector>

#include "canvas/core/canvas_geometry_core.h"
#include "canvas/render/block_symbol_painter.h"
#include "canvas/render/render_passes.h"
#include "render_passes_internal.h"

namespace canvas::render {
namespace {

using detail::ApplyCameraTransform;
using detail::DomainColor;
using detail::Rgba;

void DrawBlockShapeOutline(QPainter& painter, core::BlockShape shape,
                           const QRectF& r,
                           const core::CanvasBlockState* visual = nullptr,
                           bool shadow_only = false) {
  auto draw_unrotated = [&](const QRectF& lr) {
    switch (shape) {
      case core::BlockShape::kPill: {
        const double rad = std::min(lr.width(), lr.height()) * 0.48;
        painter.drawRoundedRect(lr, rad, rad);
        break;
      }
      case core::BlockShape::kGainTriangle: {
        const QPolygonF tri({QPointF(lr.left(), lr.top()),
                             QPointF(lr.right(), lr.center().y()),
                             QPointF(lr.left(), lr.bottom())});
        painter.drawPolygon(tri);
        break;
      }
      case core::BlockShape::kSumCircle: {
        const double d = std::min(lr.width(), lr.height());
        painter.drawEllipse(
            QRectF(lr.center().x() - d * 0.5, lr.center().y() - d * 0.5, d, d));
        break;
      }
      case core::BlockShape::kSubsystem:
      case core::BlockShape::kModelReference: {
        painter.drawRect(lr);
        if (!shadow_only && lr.width() > 14.0 && lr.height() > 14.0) {
          painter.drawRect(lr.adjusted(4.0, 4.0, -4.0, -4.0));
        }
        break;
      }
      case core::BlockShape::kInBusElement:
      case core::BlockShape::kOutBusElement:
      case core::BlockShape::kGoto:
      case core::BlockShape::kFrom:
      case core::BlockShape::kNarrowBar:
      case core::BlockShape::kBusbar:
      case core::BlockShape::kSumRect:
      case core::BlockShape::kStandardRect:
        painter.drawRect(lr);
        break;
    }
  };
  if (shape == core::BlockShape::kBusbar || !visual) {
    draw_unrotated(r);
    return;
  }
  const int turns = (visual->quarter_turns % 4 + 4) % 4;
  const bool flipped = visual->flipped;
  if (turns == 0 && !flipped) {
    draw_unrotated(r);
    return;
  }
  painter.save();
  painter.translate(r.center());
  painter.rotate(turns * 90.0);
  if (flipped) {
    painter.scale(-1.0, 1.0);
  }
  const bool odd_turn = (turns % 2) != 0;
  const double local_w = odd_turn ? r.height() : r.width();
  const double local_h = odd_turn ? r.width() : r.height();
  draw_unrotated(QRectF(-local_w * 0.5, -local_h * 0.5, local_w, local_h));
  painter.restore();
}

}  // namespace

void BlockAndAnnotationPass::Render(QPainter& painter,
                                    const RenderSceneSnapshot& scene,
                                    RenderFrameScratch& /*scratch*/,
                                    RenderCacheManager& cache) const {
  ApplyCameraTransform(painter, scene.camera);
  const localroute::Rect vp = scene.camera.VisibleWorldRect();
  const double zoom = scene.camera.zoom();

  if (scene.blocks) {
    std::unordered_set<std::uint64_t> connected_pins;
    if (scene.conns) {
      connected_pins.reserve(scene.conns->size() * 2);
      for (const auto& ckv : *scene.conns) {
        const localroute::Conn& c = ckv.second;
        connected_pins.insert((static_cast<std::uint64_t>(c.src) << 32) |
                              static_cast<std::uint64_t>(c.sp));
        connected_pins.insert((static_cast<std::uint64_t>(c.dst) << 32) |
                              static_cast<std::uint64_t>(c.dp));
      }
    }
    for (const auto& kv : *scene.blocks) {
      const localroute::Block& block = kv.second;
      if (block.rect.r < vp.l - 12.0 || block.rect.l > vp.r + 12.0 ||
          block.rect.b < vp.t - 12.0 || block.rect.t > vp.b + 12.0) {
        continue;
      }
      const core::CanvasBlockState* visual =
          scene.model ? scene.model->FindBlock(block.id) : nullptr;
      const core::BlockShape shape =
          visual ? visual->shape : core::BlockShape::kStandardRect;
      const QRectF rect(block.rect.l, block.rect.t, block.rect.r - block.rect.l,
                        block.rect.b - block.rect.t);

      // Screen-constant soft drop shadow (7-layer spread, LOD & theme gated).
      const bool is_busbar =
          shape == core::BlockShape::kBusbar ||
          (visual && visual->kind == core::BlockKind::kBusbar);
      const bool borderless_power =
          visual && IsBorderlessPowerGridSymbol(visual->type_id);
      const bool draw_shadow = scene.theme.modern_theme_enabled &&
                               zoom >= scene.theme.shadow_lod_min_zoom &&
                               (!visual || visual->shadow_enabled);
      if (draw_shadow && shape != core::BlockShape::kNarrowBar && !is_busbar &&
          !borderless_power) {
        const double inv_zoom = 1.0 / std::max(zoom, 0.05);
        const double sh_scale = ComputeSoftShadowScale(zoom);
        const double dx = kSoftShadowOffsetXPx * sh_scale * inv_zoom;
        const double dy = kSoftShadowOffsetYPx * sh_scale * inv_zoom;
        const bool accent = visual && visual->show_shadow_accent;
        const QColor custom_base = (visual && visual->shadow_color != 0)
                                       ? Rgba(visual->shadow_color)
                                       : QColor(0, 0, 0, accent ? 24 : 12);
        painter.save();
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.setPen(Qt::NoPen);
        for (std::size_t li = 0; li < kSoftShadowLayers.size(); ++li) {
          const SoftShadowLayer& layer = kSoftShadowLayers[li];
          const double sp = layer.spread_px * sh_scale * inv_zoom;
          QColor layer_col = custom_base;
          if (!(visual && visual->shadow_color != 0)) {
            layer_col.setAlpha(accent ? layer.accent_alpha
                                      : layer.normal_alpha);
          } else {
            const double scale = static_cast<double>(li + 1) /
                                 static_cast<double>(kSoftShadowLayers.size());
            layer_col.setAlpha(std::max(
                2, static_cast<int>(
                       std::lround(custom_base.alpha() * 0.45 * scale))));
          }
          painter.setBrush(layer_col);
          DrawBlockShapeOutline(
              painter, shape,
              rect.translated(dx, dy).adjusted(-sp, -sp, sp, sp), visual, true);
        }
        painter.restore();
      }

      const QColor fill = (visual && visual->fill_color != 0)
                              ? Rgba(visual->fill_color)
                              : Rgba(scene.theme.block_fill);
      const bool is_phys =
          visual && (visual->domain != core::PhysicalDomain::kNone ||
                     visual->kind == core::BlockKind::kPhysicalComponent ||
                     visual->kind == core::BlockKind::kBusbar);
      QColor border = (visual && visual->foreground_color != 0)
                          ? Rgba(visual->foreground_color)
                          : Rgba(scene.theme.block_border);
      if (visual && visual->foreground_color == 0 && is_phys &&
          visual->domain != core::PhysicalDomain::kNone) {
        border = DomainColor(visual->domain,
                             scene.physical_domains_color_enabled, scene.theme);
      }
      const double border_w = ComputeBlockBorderScreenWidthPx(
          zoom, scene.theme.block_border_world_px);
      const bool round_shape = shape == core::BlockShape::kPill ||
                               shape == core::BlockShape::kGainTriangle ||
                               shape == core::BlockShape::kSumCircle ||
                               shape == core::BlockShape::kInBusElement ||
                               shape == core::BlockShape::kOutBusElement;
      painter.setRenderHint(QPainter::Antialiasing, round_shape || zoom < 1.0);
      const bool multi_domain =
          is_phys && scene.physical_domains_color_enabled &&
          (!visual || visual->foreground_color == 0) &&
          visual->domain != core::PhysicalDomain::kNone &&
          visual->secondary_domain != core::PhysicalDomain::kNone &&
          visual->secondary_domain != visual->domain;
      const bool is_signal_bus_bar =
          shape == core::BlockShape::kNarrowBar && visual &&
          (visual->kind == core::BlockKind::kBusCreator ||
           visual->kind == core::BlockKind::kBusSelector);
      const bool is_solid_narrow_bar =
          shape == core::BlockShape::kNarrowBar && !is_signal_bus_bar;
      const bool use_snapped_rect =
          zoom >= 1.0 && !is_busbar && !borderless_power &&
          (IsAxisAlignedRectBlockShape(shape) || is_solid_narrow_bar);
      if (use_snapped_rect) {
        const QRectF sr = scene.camera.WorldToScreen(block.rect);
        if (is_solid_narrow_bar) {
          const QColor bar_accent = (visual && visual->foreground_color != 0)
                                        ? Rgba(visual->foreground_color)
                                        : border;
          DrawSnappedRectBlockBorder(
              painter, sr, zoom, scene.theme.block_border_world_px,
              QBrush(bar_accent), bar_accent, bar_accent);
        } else {
          const QColor left_col =
              multi_domain ? DomainColor(visual->domain, true, scene.theme)
                           : border;
          const QColor right_col =
              multi_domain
                  ? DomainColor(visual->secondary_domain, true, scene.theme)
                  : border;
          DrawSnappedRectBlockBorder(painter, sr, zoom,
                                     scene.theme.block_border_world_px,
                                     QBrush(fill), left_col, right_col);
          if ((shape == core::BlockShape::kSubsystem ||
               shape == core::BlockShape::kModelReference) &&
              rect.width() > 14.0 && rect.height() > 14.0) {
            QPen inner_pen(border, std::max(0.7, border_w * 0.75));
            inner_pen.setCosmetic(true);
            painter.setPen(inner_pen);
            painter.setBrush(Qt::NoBrush);
            painter.drawRect(rect.adjusted(4.0, 4.0, -4.0, -4.0));
          }
        }
      } else if (multi_domain) {
        painter.setPen(Qt::NoPen);
        painter.setBrush(fill);
        DrawBlockShapeOutline(painter, shape, rect, visual, false);
        const double mid_x = rect.center().x();
        painter.save();
        painter.setClipRect(QRectF(rect.left() - 2.0, rect.top() - 2.0,
                                   mid_x - rect.left() + 2.0,
                                   rect.height() + 4.0));
        QPen left_pen(DomainColor(visual->domain, true, scene.theme), border_w);
        left_pen.setCosmetic(true);
        left_pen.setJoinStyle(Qt::MiterJoin);
        painter.setPen(left_pen);
        painter.setBrush(Qt::NoBrush);
        DrawBlockShapeOutline(painter, shape, rect, visual, false);
        painter.restore();

        painter.save();
        painter.setClipRect(QRectF(mid_x, rect.top() - 2.0,
                                   rect.right() - mid_x + 2.0,
                                   rect.height() + 4.0));
        QPen right_pen(DomainColor(visual->secondary_domain, true, scene.theme),
                       border_w);
        right_pen.setCosmetic(true);
        right_pen.setJoinStyle(Qt::MiterJoin);
        painter.setPen(right_pen);
        painter.setBrush(Qt::NoBrush);
        DrawBlockShapeOutline(painter, shape, rect, visual, false);
        painter.restore();
      } else if (is_busbar) {
        painter.save();
        DrawBusbarShape(painter, rect, visual, scene.theme, false);
        painter.restore();
      } else if (borderless_power) {
        // Borderless IEEE/IEC power-grid symbols paint their own stroke/fill.
      } else if (shape == core::BlockShape::kNarrowBar) {
        const QColor base_bar_accent =
            (visual && visual->foreground_color != 0)
                ? Rgba(visual->foreground_color)
                : (is_signal_bus_bar ? Rgba(scene.theme.reference) : border);
        const QColor bar_accent =
            is_signal_bus_bar ? base_bar_accent
                              : ApplyBlockBorderZoomFade(base_bar_accent, zoom);
        if (is_signal_bus_bar) {
          const QRectF bar = rect;
          const QColor bar_fill = (visual && visual->fill_color != 0)
                                      ? Rgba(visual->fill_color)
                                      : QColor(239, 246, 255);
          QPen bus_pen(bar_accent, 1.5, Qt::SolidLine, Qt::SquareCap,
                       Qt::MiterJoin);
          bus_pen.setCosmetic(true);
          painter.setPen(bus_pen);
          painter.setBrush(bar_fill);
          painter.drawRect(bar);
          QPen spine_pen(bar_accent, 1.0, Qt::SolidLine, Qt::FlatCap);
          spine_pen.setCosmetic(true);
          painter.setPen(spine_pen);
          painter.drawLine(QPointF(bar.center().x(), bar.top() + 2.5),
                           QPointF(bar.center().x(), bar.bottom() - 2.5));
        } else {
          painter.setPen(Qt::NoPen);
          painter.setBrush(bar_accent);
          painter.drawRect(rect);
        }
      } else {
        const QColor stroked_border =
            !is_phys ? ApplyBlockBorderZoomFade(border, zoom) : border;
        QPen border_pen(stroked_border, border_w);
        border_pen.setCosmetic(true);
        border_pen.setJoinStyle(Qt::MiterJoin);
        painter.setPen(border_pen);
        painter.setBrush(QBrush(fill));
        DrawBlockShapeOutline(painter, shape, rect, visual, false);
      }

      if (visual &&
          (!visual->content_preview.empty() ||
           !visual->content_preview_wires.empty()) &&
          core::ShouldRenderContentPreview(
              *visual, rect.width(), rect.height(), zoom, scene.nesting_depth,
              scene.theme.modern_theme_enabled, scene.theme)) {
        const QImage& preview =
            cache.GetOrBuildPreview(block.id, *visual, scene.theme);
        painter.drawImage(rect.adjusted(6.0, 6.0, -6.0, -6.0), preview);
      }

      if (visual && zoom >= 0.25 && shape != core::BlockShape::kNarrowBar &&
          !is_busbar) {
        const QString font_family =
            visual->font_family.empty()
                ? QString()
                : QString::fromUtf8(visual->font_family.c_str());
        const double base_pt = visual->font_size > 0
                                   ? static_cast<double>(visual->font_size)
                                   : 10.0;
        const QFont face_font = MakeCanvasFont(font_family, base_pt);
        painter.setFont(face_font);
        const bool is_obstacle = block.pins.empty() && !is_busbar;
        const bool special_vector =
            visual->kind == core::BlockKind::kScope ||
            visual->kind == core::BlockKind::kUnitDelay ||
            visual->kind == core::BlockKind::kPhysicalComponent ||
            visual->kind == core::BlockKind::kDataStoreRead ||
            visual->kind == core::BlockKind::kDataStoreWrite ||
            visual->kind == core::BlockKind::kObstacle ||
            visual->type_id == "builtin.sources.step" ||
            visual->type_id == "builtin.sources.pulse" || is_obstacle;
        if (special_vector) {
          painter.save();
          painter.setRenderHint(QPainter::Antialiasing, true);
          DrawBlockVectorSymbol(painter, *visual, rect, border, face_font,
                                is_obstacle, scene.theme);
          painter.restore();
        } else if (!visual->main_parameter.empty() &&
                   zoom * base_pt >= scene.theme.text_lod_screen_px) {
          const QFont screen_font =
              MakeCanvasFont(font_family, std::max(1.0, base_pt * zoom));
          const QString text = FormatBlockFaceParameter(
              *visual, screen_font, std::max(0.0, (rect.width() - 8.0) * zoom));
          const QRectF scr_text_r = scene.camera.WorldToScreen(
              localroute::Rect{rect.left() + 2.0, rect.top() + 1.0,
                               rect.right() - 2.0, rect.bottom() - 1.0});
          painter.save();
          painter.resetTransform();
          painter.setRenderHint(QPainter::TextAntialiasing, true);
          painter.setFont(screen_font);
          painter.setPen(Rgba(scene.theme.block_border));
          painter.drawText(scr_text_r, Qt::AlignCenter, text);
          painter.restore();
        }
      }

      // Draw physical conserving ports & busbar solder dots after internal
      // vector symbols so lead stubs never overwrite unconnected port squares.
      if (is_phys && zoom >= scene.theme.icon_lod_zoom) {
        const int turns = visual ? ((visual->quarter_turns % 4) + 4) % 4 : 0;
        const bool vert_bus = (rect.height() > rect.width() + 1e-6) ||
                              (std::abs(rect.height() - rect.width()) <= 1e-6 &&
                               (turns % 2) != 0);
        for (const localroute::Pin& pin : block.pins) {
          const std::uint64_t pk =
              (static_cast<std::uint64_t>(block.id) << 32) |
              static_cast<std::uint64_t>(pin.id);
          const double px = block.rect.l + pin.x * rect.width();
          const double py = block.rect.t + pin.y * rect.height();
          if (connected_pins.count(pk)) {
            if (is_busbar) {
              const QPointF center_pt = vert_bus
                                            ? QPointF(rect.center().x(), py)
                                            : QPointF(px, rect.center().y());
              const QColor bus_col = ResolveBusbarColor(visual, scene.theme);
              const QColor stem_col = ApplyBlockBorderZoomFade(bus_col, zoom);
              painter.save();
              painter.setRenderHint(QPainter::Antialiasing, true);
              QPen stem_pen(stem_col,
                            ComputePhysicalWireScreenWidthPx(zoom, 1.4),
                            Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
              stem_pen.setCosmetic(true);
              painter.setPen(stem_pen);
              painter.drawLine(QPointF(px, py), center_pt);
              painter.setPen(Qt::NoPen);
              painter.setBrush(stem_col);
              painter.drawEllipse(center_pt, 3.0, 3.0);
              painter.restore();
            }
            continue;
          }
          if (is_busbar) {
            continue;
          }
          const auto ps_it = visual->physical_signal_pins.find(pin.id);
          const bool is_phys_sig =
              ps_it != visual->physical_signal_pins.end() && ps_it->second;
          const core::PhysicalDomain pin_domain = (multi_domain && pin.x > 0.5)
                                                      ? visual->secondary_domain
                                                      : visual->domain;
          const QColor pin_col =
              (visual && visual->foreground_color != 0)
                  ? Rgba(visual->foreground_color)
                  : DomainColor(pin_domain,
                                scene.physical_domains_color_enabled,
                                scene.theme);
          QPen p_pen(pin_col, 1.2);
          p_pen.setCosmetic(true);
          painter.setPen(p_pen);
          painter.setBrush(fill);
          if (is_phys_sig) {
            const core::PinSide side = core::ClassifyPinSide(pin);
            const localroute::Point outward = core::PinOutwardNormal(side);
            const double tx = -outward.y;
            const double ty = outward.x;
            const double s = 3.2 / std::max(zoom, 0.25);
            const QPolygonF tri({
                QPointF(px + tx * s, py + ty * s),
                QPointF(px + outward.x * s * 1.35, py + outward.y * s * 1.35),
                QPointF(px - tx * s, py - ty * s),
            });
            painter.drawPolygon(tri);
          } else {
            const double h = 2.8 / std::max(zoom, 0.25);
            painter.drawRect(QRectF(px - h, py - h, 2.0 * h, 2.0 * h));
          }
        }
      }

      const bool is_selected =
          scene.selection && scene.selection->IsBlockSelected(block.id);
      const bool is_hovered = (block.id == scene.hovered_block_id);
      if (scene.model && visual &&
          scene.model->BlockShouldShowName(block.id, is_hovered, is_selected) &&
          zoom * 9.0 >= scene.theme.text_lod_screen_px) {
        const QString name_family =
            visual->font_family.empty()
                ? QString()
                : QString::fromUtf8(visual->font_family.c_str());
        const QFont screen_font =
            MakeCanvasFont(name_family, std::max(1.0, 9.0 * zoom));
        const QFontMetricsF nfm(screen_font);
        const QString name_str = QString::fromUtf8(
            visual->name.data(), static_cast<int>(visual->name.size()));
        const QRectF scr_blk = scene.camera.WorldToScreen(block.rect);
        const double tw =
            std::max(12.0 * zoom, nfm.horizontalAdvance(name_str)) +
            8.0 * std::clamp(zoom, 0.5, 2.5);
        const double th = std::max(12.0 * zoom, nfm.height()) +
                          4.0 * std::clamp(zoom, 0.5, 2.5);
        QRectF scr_name;
        int align = Qt::AlignCenter;
        const core::NamePlacement eff_placement =
            core::ResolveEffectiveNamePlacement(visual->name_placement,
                                                block.pins);
        switch (eff_placement) {
          case core::NamePlacement::kAbove:
            scr_name = QRectF(scr_blk.center().x() - tw * 0.5,
                              scr_blk.top() - th - 2.0 * zoom, tw, th);
            break;
          case core::NamePlacement::kBelow:
            if (core::ShouldOffsetBelowLabelFromDownPin(visual->name_placement,
                                                        block.pins)) {
              scr_name = QRectF(scr_blk.center().x() + 6.0 * zoom,
                                scr_blk.bottom() + 2.0 * zoom, tw, th);
              align = Qt::AlignLeft | Qt::AlignVCenter;
            } else {
              scr_name = QRectF(scr_blk.center().x() - tw * 0.5,
                                scr_blk.bottom() + 2.0 * zoom, tw, th);
            }
            break;
          case core::NamePlacement::kLeft:
            scr_name = QRectF(scr_blk.left() - tw - 4.0 * zoom,
                              scr_blk.center().y() - th * 0.5, tw, th);
            align = Qt::AlignRight | Qt::AlignVCenter;
            break;
          case core::NamePlacement::kRight:
            scr_name = QRectF(scr_blk.right() + 4.0 * zoom,
                              scr_blk.center().y() - th * 0.5, tw, th);
            align = Qt::AlignLeft | Qt::AlignVCenter;
            break;
        }
        painter.save();
        painter.resetTransform();
        painter.setRenderHint(QPainter::TextAntialiasing, true);
        painter.setFont(screen_font);
        painter.setPen((is_selected || is_hovered)
                           ? Rgba(scene.theme.selected_block_name)
                           : Rgba(scene.theme.block_border));
        painter.drawText(scr_name, align, name_str);
        painter.restore();
      }
    }
  }

  if (scene.model && zoom >= 0.25) {
    for (const core::CanvasAnnotation& ann : scene.model->annotations()) {
      if (ann.kind == core::CanvasAnnotationKind::kArea) {
        continue;
      }
      if (ann.rect.r < vp.l || ann.rect.l > vp.r || ann.rect.b < vp.t ||
          ann.rect.t > vp.b) {
        continue;
      }
      const QRectF r(ann.rect.l, ann.rect.t, ann.rect.r - ann.rect.l,
                     ann.rect.b - ann.rect.t);
      if (ann.kind == core::CanvasAnnotationKind::kMarkup) {
        painter.setPen(QPen(QColor(147, 197, 253), 1.0));
        painter.setBrush(Rgba(scene.theme.markup_fill));
        painter.drawRoundedRect(r, 4.0, 4.0);
      } else {
        painter.setPen(Qt::NoPen);
        painter.setBrush(QColor(255, 255, 255, 230));
        painter.drawRect(r);
      }
      if (!ann.text.empty()) {
        painter.setPen(Rgba(scene.theme.block_border));
        painter.drawText(r.adjusted(4.0, 2.0, -4.0, -2.0),
                         Qt::AlignLeft | Qt::AlignTop | Qt::TextWordWrap,
                         QString::fromUtf8(ann.text.data(),
                                           static_cast<int>(ann.text.size())));
      }
    }
  }
}

}  // namespace canvas::render
