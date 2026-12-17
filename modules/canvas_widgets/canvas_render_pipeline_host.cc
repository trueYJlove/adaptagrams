// CanvasWidget paintEvent entry point and RenderPipeline host wiring.
// Coordinates layered rendering passes, trace overlays, and annotations.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QFontMetricsF>
#include <QPainter>
#include <QPainterPath>
#include <QPixmapCache>
#include <QPolygonF>
#include <QTextDocument>
#include <QtGlobal>
#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

#include "canvas/render/block_symbol_painter.h"
#include "canvas/render/render_passes.h"
#include "canvas_geometry.h"
#include "canvas_render_helpers.h"
#include "canvas_widget.h"

using namespace canvas::core;

using namespace canvas_geometry;

namespace canvas_render_internal {

void DrawWireArrow(QPainter& painter, const QPointF& tip_world,
                   const QPointF& tip_screen, double dx, double dy,
                   double eff_len, double eff_half_w, double tip_inset_world,
                   double tip_inset_px, double zoom, bool is_halo,
                   const QColor& color, bool is_ref) {
  auto set_style = [&]() {
    painter.setRenderHint(QPainter::Antialiasing, true);
    if (is_halo) {
      painter.setPen(
          canvas::render::MakeSelectedArrowHaloPen(color, zoom, is_ref));
      painter.setBrush(Qt::NoBrush);
    } else {
      painter.setPen(Qt::NoPen);
      painter.setBrush(color);
    }
  };
  if (std::abs(dy) <= 1e-6 || std::abs(dx) <= 1e-6) {
    const double len_s = eff_len * zoom;
    const double hw_s = eff_half_w * zoom;
    QPolygonF tri_s;
    if (std::abs(dy) <= 1e-6) {
      const double cy = static_cast<double>(std::lround(tip_screen.y())) + 0.5;
      const double tx = tip_screen.x() - dx * tip_inset_px;
      const double bx = tx - dx * len_s;
      tri_s << QPointF(tx, cy) << QPointF(bx, cy + hw_s)
            << QPointF(bx, cy - hw_s);
    } else {
      const double cx = static_cast<double>(std::lround(tip_screen.x())) + 0.5;
      const double ty = tip_screen.y() - dy * tip_inset_px;
      const double by = ty - dy * len_s;
      tri_s << QPointF(cx, ty) << QPointF(cx + hw_s, by)
            << QPointF(cx - hw_s, by);
    }
    painter.save();
    painter.resetTransform();
    set_style();
    painter.drawPolygon(tri_s);
    painter.restore();
    return;
  }
  const double tx = tip_world.x() - dx * tip_inset_world;
  const double ty = tip_world.y() - dy * tip_inset_world;
  const double bx = tx - dx * eff_len;
  const double by = ty - dy * eff_len;
  const double px = -dy * eff_half_w;
  const double py = dx * eff_half_w;
  const QPointF tri[3] = {
      QPointF(tx, ty),
      QPointF(bx + px, by + py),
      QPointF(bx - px, by - py),
  };
  set_style();
  painter.drawPolygon(tri, 3);
}

void DrawRoundHaloBatch(QPainter& painter, const QColor& halo, int width,
                        const QVector<QRect>& halos,
                        const QVector<QPoint>& caps) {
  if (caps.isEmpty()) return;
  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, false);
  painter.setPen(Qt::NoPen);
  painter.setBrush(halo);
  painter.drawRects(halos);
  const int half = width / 2;
  const int scale = std::max(1, qRound(painter.deviceTransform().m11()));
  const QString key = QStringLiteral("halo_disk_%1_%2_%3")
                          .arg(halo.rgba(), 0, 16)
                          .arg(width)
                          .arg(scale);
  QPixmap disk;
  if (!QPixmapCache::find(key, &disk)) {
    disk = QPixmap(width * scale, width * scale);
    disk.setDevicePixelRatio(scale);
    disk.fill(Qt::transparent);
    QPainter dp(&disk);
    dp.setRenderHint(QPainter::Antialiasing, true);
    dp.setPen(Qt::NoPen);
    dp.setBrush(halo);
    dp.drawEllipse(QRectF(0, 0, width, width));
    dp.end();
    QPixmapCache::insert(key, disk);
  }
  for (QPoint center : caps)
    painter.drawPixmap(center - QPoint(half, half), disk);
  painter.restore();
}

void DrawBlockShape(QPainter* painter, BlockShape shape, const QRectF& rect,
                    const CanvasBlockState* visual, const ThemeConfig& theme,
                    bool halo_stroke_only, bool shadow_only, double zoom) {
  switch (shape) {
    case BlockShape::kPill: {
      const double rad = std::min(rect.height(), rect.width()) * 0.5;
      painter->drawRoundedRect(rect, rad, rad);
      break;
    }
    case BlockShape::kGainTriangle:
      painter->drawPolygon(GainTrianglePolygon(rect));
      break;
    case BlockShape::kSumCircle: {
      const double d = std::min(rect.width(), rect.height());
      painter->drawEllipse(QRectF(rect.center().x() - d * 0.5,
                                  rect.center().y() - d * 0.5, d, d));
      break;
    }
    case BlockShape::kNarrowBar: {
      if (halo_stroke_only) {
        painter->drawRect(rect);
        break;
      }
      painter->save();
      const bool is_signal_bus_bar =
          visual && (visual->kind == BlockKind::kBusCreator ||
                     visual->kind == BlockKind::kBusSelector);
      const QColor base_bar_accent =
          (visual && visual->foreground_color != 0)
              ? TokenColor(visual->foreground_color)
              : (is_signal_bus_bar ? TokenColor(theme.reference)
                                   : TokenColor(theme.block_border));
      const QColor bar_accent =
          is_signal_bus_bar
              ? base_bar_accent
              : canvas::render::ApplyBlockBorderZoomFade(base_bar_accent, zoom);
      if (is_signal_bus_bar) {
        const QRectF bar = rect;
        const QColor bar_fill = (visual && visual->fill_color != 0)
                                    ? TokenColor(visual->fill_color)
                                    : QColor(239, 246, 255);
        QPen bus_pen(bar_accent, 1.5, Qt::SolidLine, Qt::SquareCap,
                     Qt::MiterJoin);
        bus_pen.setCosmetic(true);
        painter->setPen(bus_pen);
        painter->setBrush(bar_fill);
        painter->drawRect(bar);
        QPen spine_pen(bar_accent, 1.0, Qt::SolidLine, Qt::FlatCap);
        spine_pen.setCosmetic(true);
        painter->setPen(spine_pen);
        painter->drawLine(QPointF(bar.center().x(), bar.top() + 2.5),
                          QPointF(bar.center().x(), bar.bottom() - 2.5));
      } else {
        painter->setPen(Qt::NoPen);
        painter->setBrush(bar_accent);
        painter->drawRect(rect);
      }
      painter->restore();
      break;
    }
    case BlockShape::kBusbar:
      canvas::render::DrawBusbarShape(*painter, rect, visual, theme,
                                      halo_stroke_only);
      break;
    case BlockShape::kModelReference: {
      painter->drawRect(rect);
      if (!shadow_only) {
        const QRectF inner = rect.adjusted(3.0, 3.0, -3.0, -3.0);
        if (inner.width() > 6.0 && inner.height() > 6.0) {
          painter->save();
          QPen inner_pen(painter->pen().color(),
                         std::max(0.7, painter->pen().widthF() * 0.75));
          inner_pen.setCosmetic(painter->pen().isCosmetic());
          painter->setPen(inner_pen);
          painter->setBrush(Qt::NoBrush);
          painter->drawRect(inner);
          painter->restore();
        }
      }
      break;
    }
    case BlockShape::kInBusElement:
    case BlockShape::kOutBusElement: {
      const double rad = visual && visual->bus_compact_notation ? 6.0 : 2.0;
      painter->drawRoundedRect(rect, rad, rad);
      if (!shadow_only) {
        const QColor tab_color = visual ? TokenColor(visual->bus_port_color)
                                        : TokenColor(theme.reference);
        const double tab_w = 6.0;
        const QRectF tab =
            shape == BlockShape::kInBusElement
                ? QRectF(rect.left(), rect.top(), tab_w, rect.height())
                : QRectF(rect.right() - tab_w, rect.top(), tab_w,
                         rect.height());
        painter->save();
        painter->setPen(Qt::NoPen);
        painter->setBrush(tab_color);
        painter->drawRect(tab);
        painter->restore();
      }
      break;
    }
    case BlockShape::kSubsystem:
    case BlockShape::kGoto:
    case BlockShape::kFrom:
    case BlockShape::kStandardRect:
    case BlockShape::kSumRect:
      painter->drawRect(rect);
      break;
  }
}

void DrawOrientedBlockShape(QPainter* painter, BlockShape shape,
                            const QRectF& rect, const CanvasBlockState* visual,
                            bool crisp_1px, const ThemeConfig& theme,
                            bool halo_stroke_only, bool shadow_only,
                            double zoom) {
  if (shape == BlockShape::kBusbar) {
    DrawBlockShape(painter, shape, rect, visual, theme, halo_stroke_only,
                   shadow_only, zoom);
    return;
  }
  const int turns = visual ? (visual->quarter_turns % 4 + 4) % 4 : 0;
  const bool flipped = visual && visual->flipped;
  if (turns == 0 && !flipped) {
    const QRectF target =
        (!shadow_only && crisp_1px && shape != BlockShape::kGainTriangle &&
         shape != BlockShape::kSumCircle && shape != BlockShape::kPill &&
         shape != BlockShape::kNarrowBar && shape != BlockShape::kBusbar)
            ? CrispRect(rect)
            : rect;
    DrawBlockShape(painter, shape, target, visual, theme, halo_stroke_only,
                   shadow_only, zoom);
    return;
  }
  painter->save();
  painter->translate(rect.center());
  painter->rotate(turns * 90.0);
  if (flipped) {
    painter->scale(-1.0, 1.0);
  }
  const bool odd_turn = turns % 2 != 0;
  const double local_w = odd_turn ? rect.height() : rect.width();
  const double local_h = odd_turn ? rect.width() : rect.height();
  DrawBlockShape(painter, shape,
                 QRectF(-local_w * 0.5, -local_h * 0.5, local_w, local_h),
                 visual, theme, halo_stroke_only, shadow_only, zoom);
  painter->restore();
}

QPixmap BuildContentPreviewPixmap(const CanvasBlockState& state, double dpr,
                                  const ThemeConfig& theme) {
  const double safe_dpr = std::max(1.0, dpr);
  QPixmap pixmap(static_cast<int>(std::ceil(112.0 * safe_dpr)),
                 static_cast<int>(std::ceil(64.0 * safe_dpr)));
  pixmap.setDevicePixelRatio(safe_dpr);
  pixmap.fill(Qt::transparent);
  QPainter painter(&pixmap);
  painter.setRenderHint(QPainter::Antialiasing, true);
  if (!state.content_preview_wires.empty()) {
    painter.setPen(QPen(QColor(80, 90, 105), 1.0));
    for (const auto& w : state.content_preview_wires) {
      painter.drawLine(QPointF(w.first.x * 112.0, w.first.y * 64.0),
                       QPointF(w.second.x * 112.0, w.second.y * 64.0));
    }
  } else {
    painter.setPen(QPen(QColor(90, 100, 115), 1.0));
    painter.drawLine(QPointF(6.0, 32.0), QPointF(106.0, 32.0));
  }
  painter.setPen(QPen(QColor(45, 55, 70), 1.1));
  painter.setBrush(QColor(255, 255, 255, 235));
  if (state.content_preview.empty()) {
    painter.drawRect(QRectF(20.0, 18.0, 24.0, 28.0));
    painter.drawRect(QRectF(68.0, 18.0, 24.0, 28.0));
  } else {
    for (const PreviewBlock& node : state.content_preview) {
      const QRectF r(node.x * 112.0, node.y * 64.0,
                     std::max(4.0, node.width * 112.0),
                     std::max(4.0, node.height * 64.0));
      DrawBlockShape(&painter, node.shape, r, nullptr, theme);
    }
  }
  return pixmap;
}

localroute::Point RoutePointAtFraction(
    const std::vector<localroute::Point>& points, double frac) {
  if (points.empty()) return {0.0, 0.0};
  if (points.size() == 1) return points.front();
  double total = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) {
    total += std::hypot(points[i].x - points[i - 1].x,
                        points[i].y - points[i - 1].y);
  }
  double target = total * std::clamp(frac, 0.05, 0.95);
  for (std::size_t i = 1; i < points.size(); ++i) {
    const double dx = points[i].x - points[i - 1].x;
    const double dy = points[i].y - points[i - 1].y;
    const double len = std::hypot(dx, dy);
    if (target <= len && len > 1e-9) {
      const double t = target / len;
      return {points[i - 1].x + dx * t, points[i - 1].y + dy * t};
    }
    target -= len;
  }
  return points.back();
}

CanvasSignalState ResolveRenderSignal(const CanvasModel& model,
                                      localroute::Id cid,
                                      bool compilation_preview) {
  CanvasSignalState out;
  if (const CanvasSignalState* s = model.FindSignal(cid)) {
    out = *s;
  }
  if (compilation_preview) {
    out.compiler_preview_state = true;
  }
  return out;
}

QColor SourceBlockFgColor(
    const CanvasModel& model,
    const std::unordered_map<localroute::Id, localroute::Conn>& all_conns,
    localroute::Id cid) {
  const auto cit = all_conns.find(cid);
  if (cit == all_conns.end()) return QColor();
  const CanvasBlockState* src_vis = model.FindBlock(cit->second.src);
  if (src_vis && src_vis->foreground_color != 0) {
    return TokenColor(src_vis->foreground_color);
  }
  return QColor();
}

bool IsCompiledCustomWire(
    const CanvasModel& model,
    const std::unordered_map<localroute::Id, localroute::Conn>& all_conns,
    localroute::Id cid, bool /*compilation_preview*/) {
  const CanvasSignalState* s = model.FindSignal(cid);
  if (s && (s->is_diagonal_manual || s->type != SignalType::kScalar)) {
    return true;
  }
  return SourceBlockFgColor(model, all_conns, cid).isValid();
}

}  // namespace canvas_render_internal

void CanvasWidget::InitRenderPipeline() {
  render_pipeline_.ClearPasses();
  render_pipeline_.AddPass(
      std::make_unique<canvas::render::GridBackgroundPass>());

  auto apply_world = [](QPainter& p,
                        const canvas::render::RenderSceneSnapshot& scene) {
    p.translate(scene.camera.pan_x(), scene.camera.pan_y());
    p.scale(scene.camera.zoom(), scene.camera.zoom());
  };

  render_pipeline_.AddPass(std::make_unique<canvas::render::CallbackRenderPass>(
      "CanvasAreaPass", 1,
      [this, apply_world](QPainter& p,
                          const canvas::render::RenderSceneSnapshot& scene) {
        if (canvas_locked_) {
          p.save();
          p.fillRect(rect(), QColor(148, 163, 184, 38));
          p.restore();
        }
        apply_world(p, scene);
        DrawLayer1Areas(&p, scene.camera.VisibleWorldRect());
      }));
  render_pipeline_.AddPass(std::make_unique<canvas::render::CallbackRenderPass>(
      "CanvasSignalPass", 2,
      [this, apply_world](QPainter& p,
                          const canvas::render::RenderSceneSnapshot& scene) {
        apply_world(p, scene);
        DrawLayer2Signals(&p, scene.camera.VisibleWorldRect());
      }));
  render_pipeline_.AddPass(std::make_unique<canvas::render::CallbackRenderPass>(
      "CanvasBlockPass", 3,
      [this, apply_world](QPainter& p,
                          const canvas::render::RenderSceneSnapshot& scene) {
        apply_world(p, scene);
        const localroute::Rect vp = scene.camera.VisibleWorldRect();
        DrawLayer3BlocksAndAnnotations(&p, vp);
        DrawTraceModeOverlay(&p, vp);
      }));
  render_pipeline_.AddPass(std::make_unique<canvas::render::CallbackRenderPass>(
      "CanvasPreviewPass", 4,
      [this, apply_world](QPainter& p,
                          const canvas::render::RenderSceneSnapshot& scene) {
        if (render_state_.backdrop.IsStaticPass()) return;
        apply_world(p, scene);
        DrawLayer4Previews(&p);
      }));
  render_pipeline_.AddPass(std::make_unique<canvas::render::CallbackRenderPass>(
      "CanvasScreenOverlayPass", 5,
      [this](QPainter& p, const canvas::render::RenderSceneSnapshot&) {
        if (render_state_.backdrop.IsStaticPass()) return;
        DrawLayer5ScreenOverlays(&p);
        if (scene_.visual.hud_visible) {
          DrawHud(&p);
        }
      }));
}

void CanvasWidget::DrawTraceModeOverlay(QPainter* painter,
                                        const localroute::Rect& vp) {
  if (!trace_state_.active) {
    return;
  }
  using canvas_render_internal::DrawOrientedBlockShape;
  using canvas_render_internal::TokenColor;

  painter->save();
  painter->resetTransform();
  painter->fillRect(rect(), TokenColor(theme_config_.trace_dim_veil));
  painter->restore();

  const auto& view = ActiveView();
  const auto& routes = view.all_routes();
  const auto& blocks = view.all_blocks();
  const double inv_zoom = 1.0 / std::max(zoom_, 0.05);

  auto draw_traced_wire_set = [&](const std::unordered_set<localroute::Id>& set,
                                  const QColor& band_col, double band_px) {
    if (set.empty()) return;
    painter->save();
    painter->setRenderHint(QPainter::Antialiasing, true);
    QPen band_pen(band_col, band_px * inv_zoom, Qt::SolidLine, Qt::RoundCap,
                  Qt::RoundJoin);
    QPen core_pen(TokenColor(theme_config_.block_border), 1.4);
    core_pen.setCosmetic(true);
    for (localroute::Id cid : set) {
      const auto rit = routes.find(cid);
      if (rit == routes.end() || rit->second.points.size() < 2) continue;
      QPolygonF poly;
      poly.reserve(static_cast<int>(rit->second.points.size()));
      for (const auto& pt : rit->second.points) poly << QPointF(pt.x, pt.y);
      painter->setPen(band_pen);
      painter->drawPolyline(poly);
      painter->setPen(core_pen);
      painter->drawPolyline(poly);
    }
    painter->restore();
  };

  draw_traced_wire_set(trace_state_.traced_conns,
                       TokenColor(theme_config_.trace_path), 5.0);
  draw_traced_wire_set(trace_state_.custom_conns,
                       TokenColor(theme_config_.trace_custom), 5.0);
  if (!trace_state_.candidate_conns.empty()) {
    painter->save();
    painter->setRenderHint(QPainter::Antialiasing, true);
    for (int i = 0; i < static_cast<int>(trace_state_.candidate_conns.size());
         ++i) {
      const localroute::Id cid =
          trace_state_.candidate_conns[static_cast<std::size_t>(i)];
      const auto rit = routes.find(cid);
      if (rit == routes.end() || rit->second.points.size() < 2) continue;
      QColor c = TokenColor(theme_config_.trace_candidate);
      if (i == trace_state_.active_candidate_idx) c = c.lighter(115);
      QPen band_pen(
          c, (i == trace_state_.active_candidate_idx ? 6.0 : 4.0) * inv_zoom,
          Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
      QPen core_pen(TokenColor(theme_config_.block_border), 1.4);
      core_pen.setCosmetic(true);
      QPolygonF poly;
      for (const auto& pt : rit->second.points) poly << QPointF(pt.x, pt.y);
      painter->setPen(band_pen);
      painter->drawPolyline(poly);
      painter->setPen(core_pen);
      painter->drawPolyline(poly);
    }
    painter->restore();
  }

  if (!trace_state_.traced_blocks.empty()) {
    painter->save();
    painter->setRenderHint(QPainter::Antialiasing, true);
    const double bw = canvas::render::ComputeBlockBorderScreenWidthPx(
        zoom_, theme_config_.block_border_world_px);
    for (localroute::Id bid : trace_state_.traced_blocks) {
      const auto bit = blocks.find(bid);
      if (bit == blocks.end() || !bit->second.rect.Intersects(vp)) continue;
      const localroute::Rect& br = bit->second.rect;
      const QRectF r(br.l, br.t, br.r - br.l, br.b - br.t);
      const CanvasBlockState* visual = canvas_model_.FindBlock(bid);
      const BlockShape shape =
          visual ? visual->shape : BlockShape::kStandardRect;
      const bool borderless_power =
          visual &&
          canvas::render::IsBorderlessPowerGridSymbol(visual->type_id);
      painter->setPen(
          QPen(TokenColor(theme_config_.trace_path), 4.0 * inv_zoom));
      painter->setBrush(Qt::NoBrush);
      if (borderless_power) {
        painter->drawRoundedRect(r.adjusted(-2.0, -2.0, 2.0, 2.0), 4.0, 4.0);
        const QColor sym_fg =
            (visual->foreground_color != 0)
                ? TokenColor(visual->foreground_color)
                : canvas_render_internal::DomainColor(
                      visual->domain,
                      scene_.visual.physical_domains_color_enabled,
                      theme_config_);
        const QFont body_font(
            !visual->font_family.empty()
                ? QString::fromUtf8(visual->font_family.c_str())
                : QStringLiteral("Arial"),
            visual->font_size > 0 ? visual->font_size : 10);
        canvas::render::DrawBlockVectorSymbol(*painter, *visual, r, sym_fg,
                                              body_font, false, theme_config_);
      } else {
        DrawOrientedBlockShape(painter, shape, r.adjusted(-2.0, -2.0, 2.0, 2.0),
                               visual, false, theme_config_, true);
        QPen tr_border_pen(TokenColor(theme_config_.block_border), bw);
        tr_border_pen.setCosmetic(true);
        tr_border_pen.setJoinStyle(Qt::MiterJoin);
        painter->setPen(tr_border_pen);
        painter->setBrush(visual && visual->fill_color != 0
                              ? QBrush(TokenColor(visual->fill_color))
                              : QBrush(TokenColor(theme_config_.block_fill)));
        DrawOrientedBlockShape(painter, shape, r, visual, false, theme_config_,
                               false);
      }
      if (visual && !visual->name.empty() &&
          zoom_ * 10.0 >= theme_config_.text_lod_screen_px) {
        painter->setPen(TokenColor(theme_config_.block_border));
        painter->drawText(r.adjusted(4.0, 2.0, -4.0, -2.0), Qt::AlignCenter,
                          QString::fromUtf8(visual->name.c_str()));
      }
    }
    painter->restore();
  }
}

void CanvasWidget::DrawLayer3Annotations(QPainter* painter,
                                         const localroute::Rect& vp) {
  using canvas_render_internal::TokenColor;
  const auto& view = ActiveView();
  const double inv_zoom = 1.0 / std::max(zoom_, 0.05);
  std::vector<const CanvasAnnotation*> annotations;
  for (const CanvasAnnotation& a : canvas_model_.annotations()) {
    if (a.kind != CanvasAnnotationKind::kArea && a.rect.Intersects(vp)) {
      annotations.push_back(&a);
    }
  }
  if (annotations.empty()) {
    return;
  }
  std::stable_sort(annotations.begin(), annotations.end(),
                   [](const CanvasAnnotation* a, const CanvasAnnotation* b) {
                     return a->z_order < b->z_order;
                   });
  for (const CanvasAnnotation* annotation : annotations) {
    for (const canvas::core::AnnotationConnector& conn :
         annotation->connectors) {
      localroute::Point target_pt = conn.fallback_point;
      if (conn.target_block_id != 0) {
        if (const auto bit = view.all_blocks().find(conn.target_block_id);
            bit != view.all_blocks().end()) {
          target_pt = {(bit->second.rect.l + bit->second.rect.r) * 0.5,
                       (bit->second.rect.t + bit->second.rect.b) * 0.5};
        }
      } else if (conn.target_area_id != 0) {
        for (const CanvasAnnotation& area_a : canvas_model_.annotations()) {
          if (area_a.id == conn.target_area_id) {
            target_pt = {(area_a.rect.l + area_a.rect.r) * 0.5,
                         (area_a.rect.t + area_a.rect.b) * 0.5};
            break;
          }
        }
      }
      const double ax =
          std::clamp(target_pt.x, annotation->rect.l, annotation->rect.r);
      const double ay =
          std::clamp(target_pt.y, annotation->rect.t, annotation->rect.b);
      painter->save();
      QPen cpen(QColor(100, 116, 139), 1.2, Qt::DashLine);
      cpen.setCosmetic(true);
      painter->setPen(cpen);
      painter->drawLine(QPointF(ax, ay), QPointF(target_pt.x, target_pt.y));
      painter->setPen(Qt::NoPen);
      painter->setBrush(QColor(100, 116, 139));
      painter->drawEllipse(QPointF(target_pt.x, target_pt.y), 2.8 * inv_zoom,
                           2.8 * inv_zoom);
      painter->restore();
    }

    painter->save();
    QFont af(annotation->font_family.empty()
                 ? QStringLiteral("Arial")
                 : QString::fromUtf8(annotation->font_family.c_str()),
             annotation->font_size > 0 ? annotation->font_size : 10);
    if (!annotation->link_url.empty()) {
      af.setUnderline(true);
    }
    painter->setFont(af);
    const QRectF r(annotation->rect.l, annotation->rect.t,
                   annotation->rect.r - annotation->rect.l,
                   annotation->rect.b - annotation->rect.t);
    const QColor accent = annotation->color == 0
                              ? TokenColor(theme_config_.reference)
                              : TokenColor(annotation->color);
    const std::string rendered_raw =
        annotation->tex_enabled
            ? canvas::core::ExpandTeXSymbols(annotation->text)
            : annotation->text;
    const QString display_text = QString::fromUtf8(rendered_raw.c_str());

    auto draw_ann_body = [&]() {
      const QRectF text_rect = r.adjusted(6.0, 4.0, -6.0, -4.0);
      if (annotation->rich_text_html) {
        QTextDocument doc;
        doc.setDefaultFont(af);
        doc.setHtml(display_text);
        doc.setTextWidth(std::max(16.0, text_rect.width()));
        painter->save();
        painter->translate(text_rect.topLeft());
        painter->setClipRect(
            QRectF(0.0, 0.0, text_rect.width(), text_rect.height()));
        doc.drawContents(painter);
        painter->restore();
      } else {
        painter->setPen(!annotation->link_url.empty() ? QColor(3, 105, 161)
                                                      : QColor(30, 41, 59));
        painter->drawText(text_rect,
                          Qt::AlignLeft | Qt::AlignTop | Qt::TextWordWrap,
                          display_text);
      }
    };

    if (annotation->kind == CanvasAnnotationKind::kMarkup) {
      painter->setPen(QPen(accent, std::max(1.0, inv_zoom)));
      painter->setBrush(TokenColor(theme_config_.markup_fill));
      painter->drawRoundedRect(r, 3.0, 3.0);
      draw_ann_body();
    } else if (annotation->kind == CanvasAnnotationKind::kNote) {
      painter->setPen(QPen(QColor(148, 163, 184), std::max(1.0, inv_zoom)));
      painter->setBrush(QColor(255, 254, 240));
      painter->drawRect(r);
      draw_ann_body();
    } else {
      painter->setPen(
          QPen(QColor(140, 148, 158), std::max(1.0, inv_zoom), Qt::DashLine));
      painter->setBrush(QColor(245, 247, 250));
      painter->drawRect(r);
      painter->setPen(QColor(100, 109, 120));
      painter->drawText(r, Qt::AlignCenter, display_text);
    }
    if (!IsMarqueeBackdropPass()) {
      DrawAnnotationSelectionOutline(painter, *annotation);
    }
    painter->restore();
  }
}

namespace {

// At overview zoom thousands of separate stroker calls dominate a frame.
// Snap ordinary orthogonal strokes to device pixels just once, batch their
// rectangular bodies and reuse one antialiased disk for round joins/caps.
// The input is already split and trimmed by BuildHighlightedBranchPlan.
void DrawOverviewHalos(
    QPainter& painter, const CanvasModel& model, double zoom,
    const QColor& halo, const QPen& core,
    std::vector<canvas::render::HighlightedBranchEntry>* entries,
    QVector<QRect>* cores) {
  const qreal dpr =
      painter.device() ? painter.device()->devicePixelRatioF() : 1.0;
  if (entries->size() <= 256 || halo.alpha() != 255 ||
      core.color().alpha() != 255 || core.widthF() != 1.0 ||
      painter.deviceTransform().type() > QTransform::TxScale ||
      !qFuzzyCompare(dpr, qreal(qRound(dpr)))) {
    return;
  }
  // A physical core may have a different color and width. Keep its original
  // paint order relative to ordinary cores, even where nets cross.
  for (const auto& entry : *entries) {
    const CanvasSignalState* sig = model.FindSignal(entry.conn_id);
    if (sig && sig->type == SignalType::kPhysical) return;
  }

  const int width = canvas::render::ComputeSelectedWireHaloWidthPx(zoom, false);
  const int half = width / 2;
  const QTransform screen = painter.worldTransform();
  QVector<QRect> halos;
  QVector<QPoint> caps;
  auto batch = [&](const canvas::render::HighlightedBranchEntry& entry) {
    if (entry.is_ref_emphasized || entry.points.size() < 2) return false;
    const auto& points = entry.points;
    for (std::size_t i = 1; i < points.size(); ++i) {
      if (points[i].x != points[i - 1].x && points[i].y != points[i - 1].y)
        return false;
    }
    auto pixel = [&](localroute::Point pt) {
      const QPointF p = screen.map(QPointF(pt.x, pt.y));
      return QPoint(static_cast<int>(std::floor(p.x())),
                    static_cast<int>(std::floor(p.y())));
    };
    const int previous_count = cores->size();
    QPoint a = pixel(points.front());
    caps.append(a);
    for (std::size_t i = 1; i < points.size(); ++i) {
      const QPoint b = pixel(points[i]);
      if (a == b) continue;
      const QRect body(QPoint(std::min(a.x(), b.x()), std::min(a.y(), b.y())),
                       QPoint(std::max(a.x(), b.x()), std::max(a.y(), b.y())));
      cores->append(body);
      halos.append(a.x() == b.x() ? body.adjusted(-half, 0, half, 0)
                                  : body.adjusted(0, -half, 0, half));
      caps.append(b);
      a = b;
    }
    if (cores->size() == previous_count) cores->append(QRect(a, a));
    return true;
  };
  entries->erase(std::remove_if(entries->begin(), entries->end(), batch),
                 entries->end());
  if (caps.isEmpty()) return;
  painter.save();
  painter.resetTransform();
  canvas_render_internal::DrawRoundHaloBatch(painter, halo, width, halos, caps);
  painter.restore();
}

}  // namespace

canvas::render::HighlightedBranchPlan CanvasWidget::BuildSelectionBranchPlan(
    const std::vector<localroute::Id>& routed_cids,
    const localroute::LocalOrthogonalRouter& view) const {
  const bool no_other_sel = interaction_.selection.blocks.empty() &&
                            interaction_.selection.dangling_ids.empty() &&
                            interaction_.selection.annotations.empty() &&
                            interaction_.selection.area_ids.empty() &&
                            interaction_.selection.selected_area_id == 0;
  const localroute::Id ref_cid =
      (interaction_.selection.reference_kind == ReferenceSelectionKind::kConn)
          ? interaction_.selection.reference_conn_id
          : 0;
  return canvas::render::BuildHighlightedBranchPlan(
      routed_cids, view.all_conns(), view.all_routes(),
      CachedConnectionNetIds(), no_other_sel,
      no_other_sel && AreHighlightedConnsSingleNet(), IsMultiSelectionActive(),
      ref_cid);
}

void CanvasWidget::DrawAnnotationSelectionOutline(
    QPainter* painter, const CanvasAnnotation& annotation) const {
  if (interaction_.selection.annotations.count(annotation.id) == 0) return;
  QPen sel_pen(canvas_render_internal::TokenColor(theme_config_.selection),
               2.0);
  sel_pen.setCosmetic(true);
  painter->setPen(sel_pen);
  painter->setBrush(Qt::NoBrush);
  const QRectF ar(annotation.rect.l, annotation.rect.t,
                  annotation.rect.r - annotation.rect.l,
                  annotation.rect.b - annotation.rect.t);
  if (annotation.kind == CanvasAnnotationKind::kMarkup) {
    painter->drawRoundedRect(ar, 3.0, 3.0);
  } else {
    painter->drawRect(ar);
  }
}

void CanvasWidget::DrawRubberBandHighlightOverlay(
    QPainter& painter, const localroute::LocalOrthogonalRouter& view) {
  if (interaction_.selection.highlighted_conns.empty()) return;
  const auto& routes = view.all_routes();
  const auto& all_conns = view.all_conns();
  const QColor sel_col =
      canvas_render_internal::TokenColor(theme_config_.selection);
  const QColor core_col =
      canvas_render_internal::TokenColor(theme_config_.block_border);
  QPen core_pen(core_col, theme_config_.scalar_wire_world_px, Qt::SolidLine,
                Qt::FlatCap, Qt::RoundJoin);
  core_pen.setCosmetic(true);

  const bool draw_rb_arrows = zoom_ >= 0.35;
  const double rb_arrow_len = std::max(
      2.0,
      std::min(theme_config_.input_arrow_length_px,
               interaction_config_.minimum_destination_stub_world_px - 2.0));
  const double rb_arrow_hw = theme_config_.input_arrow_width_px * 0.5;
  struct RbArrow {
    localroute::Point tip;
    double ux = 1.0;
    double uy = 0.0;
    double eff_len = 8.0;
    double eff_hw = 4.4;
    QColor core_color;
    bool is_ref = false;
  };
  std::vector<RbArrow> rb_arrows;

  auto trim_tail = [](std::vector<localroute::Point>* pts, std::size_t last_j,
                      double last_len, double ux, double uy, double trim_dist) {
    if (last_len <= trim_dist + 1e-6) {
      pts->resize(last_j);
    } else {
      pts->resize(last_j + 1);
      pts->back() = {pts->back().x - ux * trim_dist,
                     pts->back().y - uy * trim_dist};
    }
  };
  auto make_path = [](const std::vector<localroute::Point>& pts) {
    QPainterPath hp;
    hp.moveTo(pts.front().x, pts.front().y);
    for (std::size_t i = 1; i < pts.size(); ++i) hp.lineTo(pts[i].x, pts[i].y);
    return hp;
  };

  std::vector<localroute::Id> rb_routed_cids;
  rb_routed_cids.reserve(interaction_.selection.highlighted_conns.size());
  for (localroute::Id cid : interaction_.selection.highlighted_conns) {
    const auto rit = routes.find(cid);
    if (rit != routes.end() &&
        rit->second.status != localroute::Status::kPending &&
        rit->second.points.size() >= 2) {
      rb_routed_cids.push_back(cid);
    }
  }
  canvas::render::HighlightedBranchPlan rb_plan =
      BuildSelectionBranchPlan(rb_routed_cids, view);

  painter.setRenderHint(QPainter::Antialiasing, true);
  for (localroute::Id cid : interaction_.selection.highlighted_conns) {
    const auto rit = routes.find(cid);
    if (rit == routes.end() ||
        rit->second.status != localroute::Status::kPending ||
        rit->second.points.size() < 2) {
      continue;
    }
    painter.setPen(canvas::render::MakeSelectedWireHaloPen(
        sel_col, zoom_, IsReferenceConnEnhanced(cid)));
    painter.setBrush(Qt::NoBrush);
    painter.drawPath(make_path(rit->second.points));
  }

  QVector<QRect> overview_cores;
  if (!draw_rb_arrows) {
    DrawOverviewHalos(painter, canvas_model_, zoom_, sel_col, core_pen,
                      &rb_plan.entries, &overview_cores);
  }
  struct PreparedCore {
    std::vector<localroute::Point> pts;
    SignalType sig_type = SignalType::kScalar;
    PhysicalDomain domain = PhysicalDomain::kNone;
  };
  std::vector<PreparedCore> prepared_cores;
  prepared_cores.reserve(rb_plan.entries.size());

  for (const auto& entry : rb_plan.entries) {
    const auto& pts = entry.points;
    if (pts.size() < 2) continue;
    const bool is_ref = entry.is_ref_emphasized;
    const CanvasSignalState sig = canvas_render_internal::ResolveRenderSignal(
        canvas_model_, entry.conn_id,
        scene_.visual.compilation_preview_enabled);
    const bool has_arrow =
        draw_rb_arrows && entry.emit_arrow && sig.type != SignalType::kPhysical;
    std::vector<localroute::Point> halo_pts = pts;
    std::vector<localroute::Point> core_pts = pts;
    if (has_arrow) {
      std::size_t last_j = pts.size();
      double last_len = 0.0, ux = 1.0, uy = 0.0;
      if (canvas_render_internal::FindLastNonZeroSegment(pts, &last_j,
                                                         &last_len, &ux, &uy)) {
        const canvas::render::AdaptiveArrowGeometry ag =
            canvas::render::ComputeAdaptiveArrowGeometry(
                rb_arrow_len, rb_arrow_hw, 0.0, zoom_, last_len, true);
        const QColor src_fg = canvas_render_internal::SourceBlockFgColor(
            canvas_model_, all_conns, entry.conn_id);
        rb_arrows.push_back({pts.back(), ux, uy, ag.eff_len, ag.eff_half_w,
                             src_fg.isValid() ? src_fg : core_col, is_ref});
        trim_tail(&halo_pts, last_j, last_len, ux, uy, ag.wire_trim);
        const double core_trim =
            std::min(std::max(0.0, last_len - 0.5), 0.5 * ag.eff_len);
        trim_tail(&core_pts, last_j, last_len, ux, uy, core_trim);
      }
    }
    if (halo_pts.size() >= 2) {
      QPen p_halo =
          canvas::render::MakeSelectedWireHaloPen(sel_col, zoom_, is_ref);
      if (sig.type == SignalType::kPhysical) {
        p_halo.setWidthF(canvas::render::ComputeSelectedPhysicalWireHaloWidthPx(
            zoom_, is_ref));
      }
      if (has_arrow) p_halo.setCapStyle(Qt::FlatCap);
      painter.setPen(p_halo);
      painter.setBrush(Qt::NoBrush);
      painter.drawPath(make_path(halo_pts));
    }
    prepared_cores.push_back({std::move(core_pts), sig.type, sig.domain});
  }

  for (const RbArrow& ah : rb_arrows) {
    const QPointF tip_w(ah.tip.x, ah.tip.y);
    canvas_render_internal::DrawWireArrow(
        painter, tip_w, WorldToScreen(tip_w), ah.ux, ah.uy, ah.eff_len,
        ah.eff_hw, 0.0, 0.0, zoom_, true, sel_col, ah.is_ref);
  }
  painter.setRenderHint(QPainter::Antialiasing, false);
  if (!overview_cores.isEmpty()) {
    painter.save();
    painter.resetTransform();
    painter.setPen(Qt::NoPen);
    painter.setBrush(core_col);
    painter.drawRects(overview_cores);
    painter.restore();
  }
  for (const auto& pc : prepared_cores) {
    if (pc.sig_type == SignalType::kPhysical) {
      const QColor p_col = canvas_render_internal::DomainColor(
          pc.domain, scene_.visual.physical_domains_color_enabled,
          theme_config_);
      QPen phys_core_pen(
          p_col, canvas::render::ComputePhysicalWireScreenWidthPx(zoom_),
          Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
      phys_core_pen.setCosmetic(true);
      painter.save();
      painter.setRenderHint(QPainter::Antialiasing, true);
      painter.setPen(phys_core_pen);
      painter.setBrush(Qt::NoBrush);
      painter.drawPath(make_path(pc.pts));
      painter.restore();
    } else if (pc.pts.size() >= 2) {
      QPolygonF poly;
      poly.reserve(static_cast<int>(pc.pts.size()));
      for (const auto& pt : pc.pts) poly << QPointF(pt.x, pt.y);
      painter.setPen(core_pen);
      painter.drawPolyline(poly);
    }
  }
  for (const RbArrow& ah : rb_arrows) {
    const QPointF tip_w(ah.tip.x, ah.tip.y);
    canvas_render_internal::DrawWireArrow(
        painter, tip_w, WorldToScreen(tip_w), ah.ux, ah.uy, ah.eff_len,
        ah.eff_hw, 0.0, 0.0, zoom_, false, ah.core_color, ah.is_ref);
  }
}

void CanvasWidget::paintEvent(QPaintEvent* /*event*/) {
  QElapsedTimer paint_timer;
  paint_timer.start();

  const qint64 now_ms = render_state_.metrics.fps_clock.elapsed();
  render_state_.metrics.frame_timestamps_ms.push_back(now_ms);
  while (render_state_.metrics.frame_timestamps_ms.size() > 1 &&
         now_ms - render_state_.metrics.frame_timestamps_ms.front() > 1000) {
    render_state_.metrics.frame_timestamps_ms.pop_front();
  }
  if (render_state_.metrics.frame_timestamps_ms.size() >= 2) {
    const qint64 span_ms =
        now_ms - render_state_.metrics.frame_timestamps_ms.front();
    render_state_.metrics.current_fps =
        span_ms > 0
            ? static_cast<double>(
                  render_state_.metrics.frame_timestamps_ms.size() - 1) *
                  1000.0 / static_cast<double>(span_ms)
            : 0.0;
  }

  render_state_.signal_scratch.badge_hit_rects.clear();
  SyncCameraState();

  canvas::render::RenderSceneSnapshot scene;
  const auto& view = ActiveView();
  scene.camera = camera_;
  scene.canvas_background = theme_config_.canvas_background;

  using Backdrop = canvas_widget_detail::SceneBackdropCache;
  auto& backdrop = render_state_.backdrop;
  const bool static_overlay_drag =
      (interaction_.pointer.drag_kind == DragKind::kZoomBox ||
       interaction_.pointer.drag_kind == DragKind::kCreateAreaBox ||
       (interaction_.pointer.drag_kind == DragKind::kRubberBand &&
        (render_state_.metrics.visible_block_count +
             render_state_.metrics.visible_conn_count >
         512))) &&
      !async_timer_.isActive();
  const auto* seg_session = Gesture<SegmentDragSession>();
  const bool dense_viewport =
      (backdrop.valid && backdrop.mode == Backdrop::Mode::kActiveMove) ||
      (render_state_.metrics.visible_block_count +
           render_state_.metrics.visible_conn_count >
       512);
  const bool can_cache_block_move =
      interaction_.pointer.drag_kind == DragKind::kMoveBlocks &&
      !interaction_.selection.blocks.empty() &&
      !interaction_.block_drag.duplicate &&
      !interaction_.block_drag.shift_disconnect_performed &&
      interaction_.block_drag.initial_annotations.empty() &&
      !trace_state_.active && dense_viewport &&
      std::none_of(canvas_model_.annotations().begin(),
                   canvas_model_.annotations().end(), [&](const auto& ann) {
                     return std::any_of(
                         ann.connectors.begin(), ann.connectors.end(),
                         [&](const auto& conn) {
                           return conn.target_block_id != 0 &&
                                  interaction_.selection.blocks.count(
                                      conn.target_block_id) != 0;
                         });
                   });
  const bool can_cache_seg_move =
      interaction_.pointer.drag_kind == DragKind::kMoveSegment &&
      !trace_state_.active && dense_viewport && seg_session != nullptr;

  const Backdrop::Mode target_mode =
      static_overlay_drag ? Backdrop::Mode::kStaticOverlay
                          : ((can_cache_block_move || can_cache_seg_move)
                                 ? Backdrop::Mode::kActiveMove
                                 : Backdrop::Mode::kNone);

  QPainter painter(this);
  if (target_mode == Backdrop::Mode::kNone) {
    if (backdrop.valid || !backdrop.pixmap.isNull()) {
      backdrop.Release();
    }
    render_pipeline_.RenderFrame(painter, scene);
  } else {
    const double dpr = std::max(1.0, devicePixelRatioF());
    bool need_rebuild =
        !backdrop.MatchesViewport(target_mode, size(), dpr, zoom_, pan_offset_);
    if (!need_rebuild && target_mode == Backdrop::Mode::kActiveMove) {
      if (can_cache_block_move) {
        need_rebuild = backdrop.dynamic_blocks != interaction_.selection.blocks;
      } else if (can_cache_seg_move) {
        need_rebuild = !backdrop.dynamic_blocks.empty();
        for (const auto& kv : seg_session->candidates) {
          if (backdrop.dynamic_conns.count(kv.first) == 0) {
            need_rebuild = true;
            break;
          }
        }
      }
    }
    if (need_rebuild) {
      backdrop.dynamic_blocks.clear();
      backdrop.dynamic_conns.clear();
      if (target_mode == Backdrop::Mode::kActiveMove) {
        if (can_cache_block_move) {
          backdrop.dynamic_blocks = interaction_.selection.blocks;
          for (localroute::Id bid : interaction_.selection.blocks) {
            for (localroute::Id cid : view.adjacent_conns(bid)) {
              backdrop.dynamic_conns.insert(cid);
            }
          }
        } else if (can_cache_seg_move) {
          for (const auto& kv : seg_session->candidates) {
            backdrop.dynamic_conns.insert(kv.first);
          }
        }
        backdrop.dynamic_conns.insert(
            interaction_.selection.highlighted_conns.begin(),
            interaction_.selection.highlighted_conns.end());
      }
      const int pw = std::max(1, static_cast<int>(std::lround(width() * dpr)));
      const int ph = std::max(1, static_cast<int>(std::lround(height() * dpr)));
      if (backdrop.pixmap.size() != QSize(pw, ph) ||
          std::abs(backdrop.pixmap.devicePixelRatioF() - dpr) > 1e-4) {
        backdrop.pixmap = QPixmap(pw, ph);
        backdrop.pixmap.setDevicePixelRatio(dpr);
      }
      backdrop.mode = target_mode;
      backdrop.pass = Backdrop::Pass::kStaticOnly;
      QPainter bp(&backdrop.pixmap);
      render_pipeline_.RenderFrame(bp, scene);
      bp.end();
      backdrop.pass = Backdrop::Pass::kAll;
      backdrop.zoom = zoom_;
      backdrop.pan = pan_offset_;
      backdrop.logical_size = size();
      backdrop.dpr = dpr;
      backdrop.cached_visible_blocks =
          render_state_.metrics.visible_block_count;
      backdrop.cached_visible_conns = render_state_.metrics.visible_conn_count;
      backdrop.valid = true;
    }

    painter.drawPixmap(0, 0, backdrop.pixmap);
    painter.save();
    painter.translate(scene.camera.pan_x(), scene.camera.pan_y());
    painter.scale(scene.camera.zoom(), scene.camera.zoom());
    if (target_mode == Backdrop::Mode::kActiveMove) {
      backdrop.pass = Backdrop::Pass::kDynamicOnly;
      const localroute::Rect vp = scene.camera.VisibleWorldRect();
      DrawLayer2Signals(&painter, vp);
      DrawLayer3BlocksAndAnnotations(&painter, vp);
      backdrop.pass = Backdrop::Pass::kAll;
    } else if (interaction_.pointer.drag_kind == DragKind::kRubberBand) {
      // Live hit highlight overlay on large (>512) graphs without rebuilding
      // the full backdrop each frame.
      DrawRubberBandHighlightOverlay(painter, view);
      DrawDanglingSignals(&painter);
      // At overview zoom blocks use a solid tint, not screen-space outlines.
      // This belongs to the live layer so expansion and shrink match release.
      if (zoom_ < 0.15 && !interaction_.selection.blocks.empty()) {
        QVector<QRectF> blocks;
        for (localroute::Id id : interaction_.selection.blocks) {
          const auto it = view.all_blocks().find(id);
          if (it == view.all_blocks().end()) continue;
          const auto& r = it->second.rect;
          blocks.append(QRectF(r.l, r.t, r.r - r.l, r.b - r.t));
        }
        painter.save();
        painter.setRenderHint(QPainter::Antialiasing, false);
        painter.setPen(Qt::NoPen);
        painter.setBrush(
            canvas_render_internal::TokenColor(theme_config_.selection));
        painter.drawRects(blocks);
        painter.restore();
      }
      for (const CanvasAnnotation& a : canvas_model_.annotations()) {
        DrawAnnotationSelectionOutline(&painter, a);
      }
    }
    DrawLayer4Previews(&painter);
    painter.restore();
    DrawLayer5ScreenOverlays(&painter);
    if (scene_.visual.hud_visible) {
      DrawHud(&painter);
    }
  }
  render_state_.metrics.paint_time_ms =
      static_cast<double>(paint_timer.nsecsElapsed()) / 1e6;
}

void CanvasWidget::DrawLayer1Areas(QPainter* painter,
                                   const localroute::Rect& vp) {
  using canvas_render_internal::TokenColor;
  std::vector<const CanvasAnnotation*> areas;
  for (const CanvasAnnotation& annotation : canvas_model_.annotations()) {
    if (annotation.kind == CanvasAnnotationKind::kArea &&
        annotation.rect.Intersects(vp)) {
      areas.push_back(&annotation);
    }
  }
  if (areas.empty()) {
    return;
  }
  std::stable_sort(areas.begin(), areas.end(),
                   [](const CanvasAnnotation* a, const CanvasAnnotation* b) {
                     return a->z_order < b->z_order;
                   });
  const double bw = std::max(1.0, 1.0 / std::max(zoom_, 0.05));
  for (const CanvasAnnotation* area : areas) {
    painter->save();
    const QRectF r(area->rect.l, area->rect.t, area->rect.r - area->rect.l,
                   area->rect.b - area->rect.t);
    const QColor fill = area->color == 0 ? TokenColor(theme_config_.area_fill)
                                         : TokenColor(area->color);
    painter->setPen(QPen(QColor(203, 213, 225), bw));
    painter->setBrush(fill);
    painter->drawRoundedRect(r, 3.0, 3.0);

    const bool hovered_edge =
        interaction_.selection.hover_area_id == area->id ||
        interaction_.selection.selected_area_id == area->id;
    if (hovered_edge && zoom_ >= theme_config_.icon_lod_zoom) {
      const double bar_h = 6.0 / std::max(zoom_, 0.05);
      painter->fillRect(QRectF(r.left(), r.top(), r.width(), bar_h),
                        TokenColor(theme_config_.area_grip));
    }

    if (zoom_ * 11.0 >= theme_config_.text_lod_screen_px &&
        !area->text.empty()) {
      QFont f(area->font_family.empty()
                  ? QStringLiteral("Arial")
                  : QString::fromUtf8(area->font_family.c_str()),
              area->font_size > 0 ? area->font_size : 10);
      f.setBold(true);
      painter->setFont(f);
      painter->setPen(QColor(51, 65, 85));
      painter->drawText(QRectF(r.left() + 8.0, r.top() + 6.0,
                               std::max(10.0, r.width() - 16.0), 20.0),
                        Qt::AlignLeft | Qt::AlignVCenter,
                        QString::fromUtf8(area->text.c_str()));
    }
    painter->restore();
  }
}
