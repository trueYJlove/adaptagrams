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

namespace {

void DrawPreviewArrowhead(QPainter& p, const QPointF& tip, double ux, double uy,
                          double len, double half_w, const QColor& color) {
  const double bx = tip.x() - ux * len;
  const double by = tip.y() - uy * len;
  const double nx = -uy * half_w;
  const double ny = ux * half_w;
  const QPointF tri[3] = {tip, QPointF(bx + nx, by + ny),
                          QPointF(bx - nx, by - ny)};
  p.save();
  p.setPen(Qt::NoPen);
  p.setBrush(color);
  p.drawPolygon(tri, 3);
  p.restore();
}

bool IsPreviewSegmentStart(
    const localroute::Point& pt,
    const std::vector<std::pair<localroute::Point, localroute::Point>>& wires,
    std::size_t self_idx) {
  for (std::size_t j = 0; j < wires.size(); ++j) {
    if (j == self_idx) continue;
    if (std::hypot(wires[j].first.x - pt.x, wires[j].first.y - pt.y) <= 1e-3) {
      return true;
    }
  }
  return false;
}

bool PointNearPreviewBlock(const localroute::Point& pt,
                           const std::vector<PreviewBlock>& blocks) {
  constexpr double kTol = 0.035;
  for (const PreviewBlock& b : blocks) {
    if (pt.x >= b.x - kTol && pt.x <= b.x + b.width + kTol &&
        pt.y >= b.y - kTol && pt.y <= b.y + b.height + kTol) {
      return true;
    }
  }
  return false;
}

}  // namespace

QPixmap BuildContentPreviewPixmap(const CanvasBlockState& state, int logical_w,
                                  int logical_h, double dpr,
                                  const ThemeConfig& theme) {
  const int w = std::clamp(logical_w, 48, 512);
  const int h = std::clamp(logical_h, 32, 512);
  const double safe_dpr = std::max(1.0, dpr);
  const double dw = static_cast<double>(w);
  const double dh = static_cast<double>(h);
  QPixmap pixmap(static_cast<int>(std::ceil(dw * safe_dpr)),
                 static_cast<int>(std::ceil(dh * safe_dpr)));
  pixmap.setDevicePixelRatio(safe_dpr);
  pixmap.fill(Qt::transparent);
  QPainter painter(&pixmap);
  painter.setRenderHint(QPainter::Antialiasing, true);

  const double stroke_w = std::clamp(std::min(dw, dh) * 0.012, 0.9, 1.3);
  const double arrow_len = std::clamp(std::min(dw, dh) * 0.065, 3.8, 7.2);
  const double arrow_hw = arrow_len * 0.56;
  const QColor wire_col(110, 118, 129);
  const QColor node_outline(105, 113, 124);
  const QColor node_fill(255, 255, 255, 250);

  if (!state.content_preview_wires.empty()) {
    painter.setPen(
        QPen(wire_col, stroke_w, Qt::SolidLine, Qt::FlatCap, Qt::MiterJoin));
    for (std::size_t i = 0; i < state.content_preview_wires.size(); ++i) {
      const auto& seg = state.content_preview_wires[i];
      const QPointF p0(seg.first.x * dw, seg.first.y * dh);
      const QPointF p1(seg.second.x * dw, seg.second.y * dh);
      const double dx = p1.x() - p0.x();
      const double dy = p1.y() - p0.y();
      const double len = std::hypot(dx, dy);
      if (len <= 1e-4) continue;
      const double ux = dx / len;
      const double uy = dy / len;
      const bool needs_arrow =
          !state.content_preview.empty() &&
          !IsPreviewSegmentStart(seg.second, state.content_preview_wires, i) &&
          PointNearPreviewBlock(seg.second, state.content_preview) &&
          len > arrow_len * 1.1;
      if (needs_arrow) {
        const QPointF trimmed(p1.x() - ux * arrow_len * 0.85,
                              p1.y() - uy * arrow_len * 0.85);
        painter.drawLine(p0, trimmed);
        DrawPreviewArrowhead(painter, p1, ux, uy, arrow_len, arrow_hw,
                             wire_col);
      } else {
        painter.drawLine(p0, p1);
      }
    }
  } else {
    painter.setPen(
        QPen(wire_col, stroke_w, Qt::SolidLine, Qt::FlatCap, Qt::MiterJoin));
    const double mid_y = dh * 0.5;
    const double x_left = dw * 0.36;
    const double x_right = dw * 0.64;
    painter.drawLine(QPointF(x_left, mid_y),
                     QPointF(x_right - arrow_len * 0.85, mid_y));
    DrawPreviewArrowhead(painter, QPointF(x_right, mid_y), 1.0, 0.0, arrow_len,
                         arrow_hw, wire_col);
  }

  painter.setPen(
      QPen(node_outline, stroke_w, Qt::SolidLine, Qt::FlatCap, Qt::MiterJoin));
  painter.setBrush(node_fill);
  if (state.content_preview.empty()) {
    painter.drawRect(QRectF(dw * 0.16, dh * 0.30, dw * 0.20, dh * 0.40));
    painter.drawRect(QRectF(dw * 0.64, dh * 0.30, dw * 0.20, dh * 0.40));
  } else {
    for (const PreviewBlock& node : state.content_preview) {
      const QRectF r(node.x * dw, node.y * dh, std::max(3.5, node.width * dw),
                     std::max(3.5, node.height * dh));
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
                                      localroute::Id cid) {
  CanvasSignalState out;
  if (const CanvasSignalState* s = model.FindSignal(cid)) {
    out = *s;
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
    localroute::Id cid) {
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

namespace {

enum class TraceWirePass { kHaloOnly, kCoreOnly };

void DrawSnappedTraceWire(QPainter& painter,
                          const std::vector<localroute::Point>& pts,
                          const QTransform& world_to_screen, double zoom,
                          bool is_physical, bool is_active_candidate,
                          const QColor& band_col, const QColor& core_col,
                          TraceWirePass pass) {
  if (pts.size() < 2) return;
  using canvas_render_internal::DrawWireArrow;
  using canvas_render_internal::FindLastNonZeroSegment;

  bool has_arrow = false;
  std::size_t last_j = pts.size() - 1;
  double last_len = 0.0;
  double ux = 1.0;
  double uy = 0.0;
  canvas::render::AdaptiveArrowGeometry ag;
  if (!is_physical &&
      FindLastNonZeroSegment(pts, &last_j, &last_len, &ux, &uy)) {
    const double base_arrow_len = 8.0;
    const double base_arrow_hw = 4.4;
    ag = canvas::render::ComputeAdaptiveArrowGeometry(
        base_arrow_len, base_arrow_hw, 0.0, zoom, last_len, true);
    has_arrow = (zoom * ag.eff_len >= 2.0);
  }

  const int halo_w =
      canvas::render::ComputeTraceWireHaloWidthPx(zoom, is_active_candidate);
  const double eff_halo_w =
      is_physical ? canvas::render::ComputeSelectedPhysicalWireHaloWidthPx(
                        zoom, is_active_candidate)
                  : static_cast<double>(halo_w);
  const double phys_core_w =
      canvas::render::ComputePhysicalWireScreenWidthPx(zoom);

  QVector<QPointF> halo_pts;
  halo_pts.reserve(static_cast<int>(pts.size()));
  QVector<QPoint> core_int_pts;
  core_int_pts.reserve(static_cast<int>(pts.size()));
  for (std::size_t i = 0; i < pts.size(); ++i) {
    const QPointF sp = world_to_screen.map(QPointF(pts[i].x, pts[i].y));
    const long rx = std::lround(sp.x());
    const long ry = std::lround(sp.y());
    halo_pts.push_back(
        QPointF(static_cast<double>(rx) + 0.5, static_cast<double>(ry) + 0.5));
    core_int_pts.push_back(QPoint(static_cast<int>(rx), static_cast<int>(ry)));
  }

  // Trim final halo vertex back to arrow base so halo never protrudes past tip.
  QPointF tip_world(pts.back().x, pts.back().y);
  QPointF tip_screen = world_to_screen.map(tip_world);
  QVector<QPointF> trimmed_halo = halo_pts;
  if (has_arrow && trimmed_halo.size() >= 2) {
    const double trim_s = ag.wire_trim * zoom;
    const QPointF& last_p = trimmed_halo.back();
    const QPointF trimmed_end(last_p.x() - ux * trim_s,
                              last_p.y() - uy * trim_s);
    trimmed_halo.back() = trimmed_end;
  }

  if (pass == TraceWirePass::kHaloOnly) {
    // 1) Screen-space symmetric halo pass.
    painter.save();
    painter.resetTransform();
    if (has_arrow && trimmed_halo.size() >= 2) {
      // Draw earlier segments with RoundCap/RoundJoin and final trimmed segment
      // with FlatCap so bends stay rounded and the arrow base stays flush.
      painter.setRenderHint(QPainter::Antialiasing, true);
      if (trimmed_halo.size() >= 3) {
        QPolygonF prefix;
        prefix.reserve(trimmed_halo.size() - 1);
        for (int i = 0; i < trimmed_halo.size() - 1; ++i) {
          prefix << trimmed_halo[i];
        }
        painter.setPen(QPen(band_col, eff_halo_w, Qt::SolidLine, Qt::RoundCap,
                            Qt::RoundJoin));
        painter.drawPolyline(prefix);
      }
      painter.setPen(QPen(band_col, eff_halo_w, Qt::SolidLine, Qt::FlatCap,
                          Qt::RoundJoin));
      painter.drawLine(trimmed_halo[trimmed_halo.size() - 2],
                       trimmed_halo.back());
    } else {
      painter.setRenderHint(QPainter::Antialiasing, true);
      painter.setPen(QPen(band_col, eff_halo_w, Qt::SolidLine, Qt::RoundCap,
                          Qt::RoundJoin));
      QPolygonF poly;
      poly.reserve(halo_pts.size());
      for (const QPointF& p : halo_pts) poly << p;
      painter.drawPolyline(poly);
    }
    painter.restore();

    if (has_arrow) {
      DrawWireArrow(painter, tip_world, tip_screen, ux, uy, ag.eff_len,
                    ag.eff_half_w, ag.tip_inset_world, ag.tip_inset_px, zoom,
                    /*is_halo=*/true, band_col, is_active_candidate);
    }
    return;
  }

  // 2) Screen-space centered core pass (exact 1 px fillRect for orthogonal
  //    signal wires guarantees strictly symmetric halo margins on both sides).
  painter.save();
  painter.resetTransform();
  if (is_physical) {
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setPen(QPen(core_col, phys_core_w, Qt::SolidLine, Qt::RoundCap,
                        Qt::RoundJoin));
    QPolygonF poly;
    poly.reserve(halo_pts.size());
    for (const QPointF& p : halo_pts) poly << p;
    painter.drawPolyline(poly);
  } else {
    QVector<QPoint> core_pts = core_int_pts;
    if (has_arrow && core_pts.size() >= 2) {
      const double trim_s = ag.wire_trim * zoom;
      const QPoint& prev = core_pts[core_pts.size() - 2];
      const QPoint& last = core_pts.back();
      const int tx = static_cast<int>(std::lround(last.x() - ux * trim_s));
      const int ty = static_cast<int>(std::lround(last.y() - uy * trim_s));
      if (std::abs(uy) <= 1e-6) {
        core_pts.back() = QPoint(tx, prev.y());
      } else if (std::abs(ux) <= 1e-6) {
        core_pts.back() = QPoint(prev.x(), ty);
      } else {
        core_pts.back() = QPoint(tx, ty);
      }
    }
    painter.setRenderHint(QPainter::Antialiasing, false);
    painter.setPen(Qt::NoPen);
    painter.setBrush(core_col);
    for (int i = 0; i + 1 < core_pts.size(); ++i) {
      const QPoint& a = core_pts[i];
      const QPoint& b = core_pts[i + 1];
      if (a.y() == b.y()) {
        const int x0 = std::min(a.x(), b.x());
        const int x1 = std::max(a.x(), b.x());
        painter.fillRect(QRect(x0, a.y(), x1 - x0 + 1, 1), core_col);
      } else if (a.x() == b.x()) {
        const int y0 = std::min(a.y(), b.y());
        const int y1 = std::max(a.y(), b.y());
        painter.fillRect(QRect(a.x(), y0, 1, y1 - y0 + 1), core_col);
      } else {
        painter.setRenderHint(QPainter::Antialiasing, true);
        painter.setPen(
            QPen(core_col, 1.0, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
        painter.drawLine(QPointF(a.x() + 0.5, a.y() + 0.5),
                         QPointF(b.x() + 0.5, b.y() + 0.5));
        painter.setRenderHint(QPainter::Antialiasing, false);
        painter.setPen(Qt::NoPen);
      }
    }
  }
  painter.restore();

  if (has_arrow) {
    DrawWireArrow(painter, tip_world, tip_screen, ux, uy, ag.eff_len,
                  ag.eff_half_w, ag.tip_inset_world, ag.tip_inset_px, zoom,
                  /*is_halo=*/false, core_col, is_active_candidate);
  }
}

QBrush ResolveTracedBlockFill(const CanvasBlockState* visual, BlockShape shape,
                              const QRectF& target_rect,
                              const ThemeConfig& theme) {
  if (visual && visual->fill_color != 0) {
    return QBrush(canvas_render_internal::TokenColor(visual->fill_color));
  }
  if (shape == BlockShape::kSubsystem) {
    return canvas::render::MakeSubsystemFillBrush(target_rect);
  }
  return QBrush(canvas_render_internal::TokenColor(theme.block_fill));
}

}  // namespace

void CanvasWidget::DrawTraceModeOverlay(QPainter* painter,
                                        const localroute::Rect& vp) {
  if (!trace_state_.active) {
    return;
  }
  using canvas_render_internal::DrawOrientedBlockShape;
  using canvas_render_internal::ResolveRenderSignal;
  using canvas_render_internal::TokenColor;

  painter->save();
  painter->resetTransform();
  painter->fillRect(rect(), TokenColor(theme_config_.trace_dim_veil));
  painter->restore();

  const auto& view = ActiveView();
  const auto& routes = view.all_routes();
  const auto& blocks = view.all_blocks();
  const double inv_zoom = 1.0 / std::max(zoom_, 0.05);
  const QTransform w2s = painter->transform();
  const QColor core_col = TokenColor(theme_config_.block_border);
  const QColor trace_col = TokenColor(theme_config_.trace_path);

  auto draw_all_trace_wires = [&](TraceWirePass pass) {
    auto draw_set = [&](const std::unordered_set<localroute::Id>& set,
                        const QColor& band_col) {
      for (localroute::Id cid : set) {
        const auto rit = routes.find(cid);
        if (rit == routes.end() || rit->second.points.size() < 2) continue;
        const bool is_phys = ResolveRenderSignal(canvas_model_, cid).type ==
                             SignalType::kPhysical;
        DrawSnappedTraceWire(*painter, rit->second.points, w2s, zoom_, is_phys,
                             false, band_col, core_col, pass);
      }
    };
    draw_set(trace_state_.traced_conns, trace_col);
    draw_set(trace_state_.custom_conns, TokenColor(theme_config_.trace_custom));
    for (int i = 0; i < static_cast<int>(trace_state_.candidate_conns.size());
         ++i) {
      const localroute::Id cid =
          trace_state_.candidate_conns[static_cast<std::size_t>(i)];
      const auto rit = routes.find(cid);
      if (rit == routes.end() || rit->second.points.size() < 2) continue;
      const bool is_active = (i == trace_state_.active_candidate_idx);
      QColor c = TokenColor(theme_config_.trace_candidate);
      if (is_active) c = c.lighter(115);
      const bool is_phys =
          ResolveRenderSignal(canvas_model_, cid).type == SignalType::kPhysical;
      DrawSnappedTraceWire(*painter, rit->second.points, w2s, zoom_, is_phys,
                           is_active, c, core_col, pass);
    }
  };

  // Pass 1: wire halos under traced blocks so opaque block bodies clip any
  // inward round-cap halo bleed.
  draw_all_trace_wires(TraceWirePass::kHaloOnly);

  // Pass 2: traced blocks (zero-gap halo + opaque body/border + real inner
  // graphics/preview/ports).
  const double bw = canvas::render::ComputeBlockBorderScreenWidthPx(
      zoom_, theme_config_.block_border_world_px);
  const double ow = canvas::render::ComputeBlockSelectionOutlineWidthPx(zoom_);
  for (localroute::Id bid : trace_state_.traced_blocks) {
    const auto bit = blocks.find(bid);
    if (bit == blocks.end() || !bit->second.rect.Intersects(vp)) continue;
    const localroute::Rect& br = bit->second.rect;
    const QRectF r(br.l, br.t, br.r - br.l, br.b - br.t);
    const CanvasBlockState* visual = canvas_model_.FindBlock(bid);
    const BlockShape shape = visual ? visual->shape : BlockShape::kStandardRect;
    const bool is_busbar = shape == BlockShape::kBusbar ||
                           (visual && visual->kind == BlockKind::kBusbar);
    const bool is_obstacle = bit->second.pins.empty() && !is_busbar;
    const bool borderless_power =
        visual && canvas::render::IsBorderlessPowerGridSymbol(visual->type_id);
    const QColor fg = (visual && visual->foreground_color != 0)
                          ? TokenColor(visual->foreground_color)
                          : core_col;

    painter->save();
    if (borderless_power) {
      painter->setRenderHint(QPainter::Antialiasing, true);
      const double pad_w = (2.0 + 0.5 * ow) * inv_zoom;
      QPen halo_pen(trace_col, ow);
      halo_pen.setCosmetic(true);
      painter->setPen(halo_pen);
      painter->setBrush(Qt::NoBrush);
      painter->drawRoundedRect(r.adjusted(-pad_w, -pad_w, pad_w, pad_w),
                               4.0 * inv_zoom, 4.0 * inv_zoom);
      const QColor sym_fg =
          (visual->foreground_color != 0)
              ? TokenColor(visual->foreground_color)
              : canvas_render_internal::DomainColor(
                    visual->domain,
                    scene_.visual.physical_domains_color_enabled,
                    theme_config_);
      const QFont body_font(!visual->font_family.empty()
                                ? QString::fromUtf8(visual->font_family.c_str())
                                : QStringLiteral("Arial"),
                            visual->font_size > 0 ? visual->font_size : 10);
      canvas::render::DrawBlockVectorSymbol(*painter, *visual, r, sym_fg,
                                            body_font, false, theme_config_);
      painter->restore();
      continue;
    }

    const bool use_snapped_rect =
        zoom_ >= 1.0 && canvas::render::IsAxisAlignedRectBlockShape(shape);
    if (use_snapped_rect) {
      const QRectF screen_rect =
          QRectF(WorldToScreen(r.topLeft()), WorldToScreen(r.bottomRight()))
              .normalized();
      canvas::render::DrawBlockSelectionFrame(
          *painter, screen_rect, zoom_, theme_config_.block_border_world_px,
          trace_col, QColor(), /*draw_glow=*/false);
      const QBrush snapped_fill =
          ResolveTracedBlockFill(visual, shape, screen_rect, theme_config_);
      canvas::render::DrawSnappedRectBlockBorder(
          *painter, screen_rect, zoom_, theme_config_.block_border_world_px,
          snapped_fill, fg, fg);
      if (shape == BlockShape::kModelReference) {
        const QRectF inner = r.adjusted(3.0, 3.0, -3.0, -3.0);
        if (inner.width() > 6.0 && inner.height() > 6.0) {
          QPen inner_pen(fg, std::max(0.7, bw * 0.75));
          inner_pen.setCosmetic(true);
          painter->setPen(inner_pen);
          painter->setBrush(Qt::NoBrush);
          painter->drawRect(inner);
        }
      }
    } else {
      const bool round_shape = shape == BlockShape::kPill ||
                               shape == BlockShape::kGainTriangle ||
                               shape == BlockShape::kSumCircle ||
                               shape == BlockShape::kInBusElement ||
                               shape == BlockShape::kOutBusElement;
      painter->setRenderHint(QPainter::Antialiasing, true);
      QPen halo_pen(trace_col, bw + 2.0 * ow, Qt::SolidLine, Qt::RoundCap,
                    round_shape ? Qt::RoundJoin : Qt::MiterJoin);
      halo_pen.setCosmetic(true);
      painter->setPen(halo_pen);
      painter->setBrush(Qt::NoBrush);
      DrawOrientedBlockShape(painter, shape, r, visual, false, theme_config_,
                             true, false, zoom_);
      QPen tr_border_pen(fg, bw);
      tr_border_pen.setCosmetic(true);
      tr_border_pen.setJoinStyle(round_shape ? Qt::RoundJoin : Qt::MiterJoin);
      painter->setPen(tr_border_pen);
      painter->setBrush(
          ResolveTracedBlockFill(visual, shape, r, theme_config_));
      DrawOrientedBlockShape(painter, shape, r, visual, false, theme_config_,
                             false, false, zoom_);
    }

    DrawBlockInnerGraphics(painter, bit->second, visual, shape, r, fg,
                           is_obstacle);
    DrawBlockSubsystemPreviewAndPorts(painter, bid, bit->second, visual, shape,
                                      r);
    painter->restore();
  }

  // Pass 3: wire cores and solid arrowheads above traced block borders so
  // incoming arrow tips are never chopped off by yellow block outlines.
  draw_all_trace_wires(TraceWirePass::kCoreOnly);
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
        canvas_model_, entry.conn_id);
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
