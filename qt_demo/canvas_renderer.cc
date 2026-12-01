#include <QFontMetricsF>
#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>
#include <QTextDocument>
#include <QVector>
#include <QtGlobal>
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

#include "canvas/render/render_passes.h"
#include "canvas/render/tunnel_crossing_math.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas_geometry;

namespace {

QColor TokenColor(std::uint32_t rgba) {
  return QColor::fromRgba(static_cast<QRgb>(rgba));
}

QColor DomainColor(PhysicalDomain domain, bool domain_colors_enabled,
                   const ThemeConfig& theme) {
  if (!domain_colors_enabled) {
    return TokenColor(theme.block_border);
  }
  switch (domain) {
    case PhysicalDomain::kElectrical:
      return TokenColor(theme.domain_electrical);
    case PhysicalDomain::kMechanical:
      return TokenColor(theme.domain_mechanical);
    case PhysicalDomain::kThermal:
      return TokenColor(theme.domain_thermal);
    case PhysicalDomain::kTwoPhase:
      return TokenColor(theme.domain_two_phase);
    case PhysicalDomain::kNone:
      return TokenColor(theme.block_border);
  }
  return TokenColor(theme.block_border);
}

QColor SampleTimeBadgeColor(const std::string& sample_time,
                            const ThemeConfig& theme) {
  return TokenColor(
      canvas::core::ResolveSampleTimeColor(sample_time, theme.sample_time_palette));
}

void DrawBlockShape(QPainter* painter, BlockShape shape, const QRectF& rect,
                    const CanvasBlockState* visual, const ThemeConfig& theme) {
  switch (shape) {
    case BlockShape::kPill: {
      const double rad = std::min(rect.height(), rect.width()) * 0.5;
      painter->drawRoundedRect(rect, rad, rad);
      break;
    }
    case BlockShape::kGainTriangle:
      painter->drawPolygon(GainTrianglePolygon(rect));
      break;
    case BlockShape::kSumCircle:
      painter->drawEllipse(rect);
      break;
    case BlockShape::kNarrowBar: {
      painter->save();
      painter->setPen(Qt::NoPen);
      painter->setBrush(visual && visual->foreground_color != 0
                            ? TokenColor(visual->foreground_color)
                            : TokenColor(theme.block_border));
      painter->drawRect(
          QRectF(rect.center().x() - theme.mux_bar_world_width_px * 0.5,
                 rect.top(), theme.mux_bar_world_width_px, rect.height()));
      painter->restore();
      break;
    }
    case BlockShape::kModelReference: {
      painter->drawRect(rect);
      const QRectF inner = rect.adjusted(3.0, 3.0, -3.0, -3.0);
      if (inner.width() > 6.0 && inner.height() > 6.0) {
        painter->save();
        QPen inner_pen(painter->pen().color(),
                       std::max(0.7, painter->pen().widthF() * 0.75));
        painter->setPen(inner_pen);
        painter->setBrush(Qt::NoBrush);
        painter->drawRect(inner);
        painter->restore();
      }
      break;
    }
    case BlockShape::kInBusElement:
    case BlockShape::kOutBusElement: {
      const double rad = visual && visual->bus_compact_notation ? 6.0 : 2.0;
      painter->drawRoundedRect(rect, rad, rad);
      const QColor tab_color =
          visual ? TokenColor(visual->bus_port_color)
                 : TokenColor(theme.reference);
      const double tab_w = 6.0;
      const QRectF tab = shape == BlockShape::kInBusElement
                             ? QRectF(rect.left(), rect.top(), tab_w, rect.height())
                             : QRectF(rect.right() - tab_w, rect.top(), tab_w,
                                      rect.height());
      painter->save();
      painter->setPen(Qt::NoPen);
      painter->setBrush(tab_color);
      painter->drawRect(tab);
      painter->restore();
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
                            const QRectF& rect,
                            const CanvasBlockState* visual, bool crisp_1px,
                            const ThemeConfig& theme) {
  const int turns = visual ? (visual->quarter_turns % 4 + 4) % 4 : 0;
  const bool flipped = visual && visual->flipped;
  if (turns == 0 && !flipped) {
    const QRectF target =
        (crisp_1px && shape != BlockShape::kGainTriangle &&
         shape != BlockShape::kSumCircle && shape != BlockShape::kPill &&
         shape != BlockShape::kNarrowBar)
            ? CrispRect(rect)
            : rect;
    DrawBlockShape(painter, shape, target, visual, theme);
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
  DrawBlockShape(
      painter, shape,
      QRectF(-local_w * 0.5, -local_h * 0.5, local_w, local_h), visual, theme);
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

}  // namespace

void CanvasWidget::paintEvent(QPaintEvent* /*event*/) {
  QElapsedTimer paint_timer;
  paint_timer.start();

  const qint64 now_ms = fps_clock_.elapsed();
  frame_timestamps_ms_.push_back(now_ms);
  while (frame_timestamps_ms_.size() > 1 &&
         now_ms - frame_timestamps_ms_.front() > 1000) {
    frame_timestamps_ms_.pop_front();
  }
  if (frame_timestamps_ms_.size() >= 2) {
    const qint64 span_ms = now_ms - frame_timestamps_ms_.front();
    current_fps_ = span_ms > 0
                       ? static_cast<double>(frame_timestamps_ms_.size() - 1) *
                             1000.0 / static_cast<double>(span_ms)
                       : 0.0;
  }

  badge_hit_rects_.clear();

  QPainter painter(this);
  // Layer 0: pure white background (+ dim gray veil during Signal Trace mode).
  painter.fillRect(rect(), TokenColor(theme_config_.canvas_background));

  const localroute::Rect vp = WorldViewportRect();
  painter.save();
  painter.translate(pan_offset_);
  painter.scale(zoom_, zoom_);

  // Layer 1: Areas always live beneath signals and blocks.
  DrawLayer1Areas(&painter, vp);

  // Layer 2: Signals, crossings, solder joints, arrows, labels & badges.
  DrawLayer2Signals(&painter, vp);

  // Layer 3: Blocks, ports, previews, names & non-area annotations.
  DrawLayer3BlocksAndAnnotations(&painter, vp);

  // Trace mode dim veil over non-traced canvas regions, then re-emphasis pass.
  if (trace_state_.active) {
    painter.save();
    painter.resetTransform();
    painter.fillRect(rect(), TokenColor(theme_config_.trace_dim_veil));
    painter.restore();

    const auto& view = ActiveView();
    const auto& routes = view.all_routes();
    const auto& blocks = view.all_blocks();
    const double inv_zoom = 1.0 / std::max(zoom_, 0.05);

    auto draw_traced_wire_set = [&](const std::unordered_set<localroute::Id>& set,
                                    const QColor& band_col, double band_px) {
      if (set.empty()) return;
      painter.save();
      painter.setRenderHint(QPainter::Antialiasing, true);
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
        painter.setPen(band_pen);
        painter.drawPolyline(poly);
        painter.setPen(core_pen);
        painter.drawPolyline(poly);
      }
      painter.restore();
    };

    draw_traced_wire_set(trace_state_.traced_conns,
                         TokenColor(theme_config_.trace_path), 5.0);
    draw_traced_wire_set(trace_state_.custom_conns,
                         TokenColor(theme_config_.trace_custom), 5.0);
    if (!trace_state_.candidate_conns.empty()) {
      painter.save();
      painter.setRenderHint(QPainter::Antialiasing, true);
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
        painter.setPen(band_pen);
        painter.drawPolyline(poly);
        painter.setPen(core_pen);
        painter.drawPolyline(poly);
      }
      painter.restore();
    }

    if (!trace_state_.traced_blocks.empty()) {
      painter.save();
      painter.setRenderHint(QPainter::Antialiasing, true);
      const double bw = std::max(theme_config_.block_border_world_px, inv_zoom);
      for (localroute::Id bid : trace_state_.traced_blocks) {
        const auto bit = blocks.find(bid);
        if (bit == blocks.end() || !bit->second.rect.Intersects(vp)) continue;
        const localroute::Rect& br = bit->second.rect;
        const QRectF r(br.l, br.t, br.r - br.l, br.b - br.t);
        const CanvasBlockState* visual = canvas_model_.FindBlock(bid);
        const BlockShape shape =
            visual ? visual->shape : BlockShape::kStandardRect;
        painter.setPen(QPen(TokenColor(theme_config_.trace_path), 4.0 * inv_zoom));
        painter.setBrush(Qt::NoBrush);
        DrawOrientedBlockShape(&painter, shape, r.adjusted(-2.0, -2.0, 2.0, 2.0),
                               visual, false, theme_config_);
        painter.setPen(QPen(TokenColor(theme_config_.block_border), bw));
        painter.setBrush(visual && visual->fill_color != 0
                             ? QBrush(TokenColor(visual->fill_color))
                             : QBrush(TokenColor(theme_config_.block_fill)));
        DrawOrientedBlockShape(&painter, shape, r, visual, false, theme_config_);
        if (visual && !visual->name.empty() &&
            zoom_ * 10.0 >= theme_config_.text_lod_screen_px) {
          painter.setPen(TokenColor(theme_config_.block_border));
          painter.drawText(r.adjusted(4.0, 2.0, -4.0, -2.0), Qt::AlignCenter,
                           QString::fromUtf8(visual->name.c_str()));
        }
      }
      painter.restore();
    }
  }

  // Layer 4: Live wiring previews, split/preconnect previews & Smart Guides.
  DrawLayer4Previews(&painter);
  painter.restore();

  // Layer 5: Pure screen-space selection, brackets, handles & overlays.
  DrawLayer5ScreenOverlays(&painter);

  paint_time_ms_ = static_cast<double>(paint_timer.nsecsElapsed()) / 1e6;
  if (hud_visible_) {
    DrawHud(&painter);
  }
}

void CanvasWidget::DrawLayer1Areas(QPainter* painter,
                                   const localroute::Rect& vp) {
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

    // Gray drag grip bar along edge on hover or selection.
    const bool hovered_edge = hover_area_id_ == area->id ||
                              selected_area_id_ == area->id;
    if (hovered_edge && zoom_ >= theme_config_.icon_lod_zoom) {
      const double bar_h = 6.0 / std::max(zoom_, 0.05);
      painter->fillRect(QRectF(r.left(), r.top(), r.width(), bar_h),
                        TokenColor(theme_config_.area_grip));
    }

    if (zoom_ * 11.0 >= theme_config_.text_lod_screen_px && !area->text.empty()) {
      QFont f(area->font_family.empty()
                  ? QStringLiteral("Arial")
                  : QString::fromUtf8(area->font_family.c_str()),
              area->font_size > 0 ? area->font_size : 10);
      f.setBold(true);
      painter->setFont(f);
      painter->setPen(QColor(51, 65, 85));
      painter->drawText(
          QRectF(r.left() + 8.0, r.top() + 6.0, std::max(10.0, r.width() - 16.0),
                 20.0),
          Qt::AlignLeft | Qt::AlignVCenter,
          QString::fromUtf8(area->text.c_str()));
    }
    painter->restore();
  }
}

void CanvasWidget::DrawLayer2Signals(QPainter* painter,
                                     const localroute::Rect& vp) {
  const bool high_detail = zoom_ >= 0.35;
  const bool low_detail = zoom_ < 0.15;
  const bool crisp_1px = std::abs(zoom_ - 1.0) < 1e-4 &&
                         devicePixelRatioF() <= 1.01;
  const double inv_zoom = 1.0 / std::max(zoom_, 0.05);

  painter->setRenderHint(QPainter::Antialiasing, false);
  QPen valid_pen(TokenColor(theme_config_.block_border),
                 theme_config_.scalar_wire_world_px);
  valid_pen.setCapStyle(Qt::FlatCap);
  valid_pen.setJoinStyle(Qt::MiterJoin);
  valid_pen.setCosmetic(true);
  QPen pending_pen(
      low_detail ? QColor(115, 134, 158, 140) : QColor(115, 134, 158), 1.2,
      low_detail ? Qt::SolidLine : Qt::DashLine);
  pending_pen.setCosmetic(true);
  QPen display_pen =
      highlight_fallback_ ? QPen(QColor(230, 126, 34), 1.5) : valid_pen;
  display_pen.setCosmetic(true);
  QPen warn_pen(TokenColor(theme_config_.dangling_signal), 1.8, Qt::DashLine);
  warn_pen.setCapStyle(Qt::FlatCap);
  warn_pen.setJoinStyle(Qt::MiterJoin);
  warn_pen.setCosmetic(true);
  QPen hi_valid_pen(TokenColor(theme_config_.reference), 2.2);
  hi_valid_pen.setCosmetic(true);
  QPen hi_pending_pen(TokenColor(theme_config_.reference), 1.8, Qt::DashLine);
  hi_pending_pen.setCosmetic(true);
  QPen hi_display_pen =
      highlight_fallback_ ? QPen(QColor(230, 126, 34), 2.2) : hi_valid_pen;
  hi_display_pen.setCosmetic(true);
  QPen hi_warn_pen(TokenColor(theme_config_.dangling_signal), 2.4, Qt::DashLine);
  hi_warn_pen.setCosmetic(true);

  const auto& view = ActiveView();
  const auto& routes = view.all_routes();
  const auto& all_blocks = view.all_blocks();
  const auto& all_conns = view.all_conns();

  // Trace mode under-bands (5px yellow/blue/red under signals).
  if (trace_state_.active) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    auto draw_trace_band = [&](const std::unordered_set<localroute::Id>& set,
                               const QColor& col) {
      if (set.empty()) return;
      QPen p(col, 5.0 * inv_zoom, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
      painter->setPen(p);
      for (localroute::Id cid : set) {
        const auto rit = routes.find(cid);
        if (rit == routes.end() || rit->second.points.size() < 2) continue;
        QPolygonF poly;
        for (const auto& pt : rit->second.points) {
          poly << QPointF(pt.x, pt.y);
        }
        painter->drawPolyline(poly);
      }
    };
    draw_trace_band(trace_state_.traced_conns, TokenColor(theme_config_.trace_path));
    draw_trace_band(trace_state_.custom_conns,
                    TokenColor(theme_config_.trace_custom));
    for (int i = 0; i < static_cast<int>(trace_state_.candidate_conns.size());
         ++i) {
      const localroute::Id cid =
          trace_state_.candidate_conns[static_cast<std::size_t>(i)];
      const auto rit = routes.find(cid);
      if (rit == routes.end() || rit->second.points.size() < 2) continue;
      QColor c = TokenColor(theme_config_.trace_candidate);
      if (i == trace_state_.active_candidate_idx) {
        c = c.lighter(115);
      }
      painter->setPen(QPen(c, (i == trace_state_.active_candidate_idx ? 6.0 : 4.0) * inv_zoom,
                           Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      QPolygonF poly;
      for (const auto& pt : rit->second.points) {
        poly << QPointF(pt.x, pt.y);
      }
      painter->drawPolyline(poly);
    }
    painter->setRenderHint(QPainter::Antialiasing, false);
  }

  // Preserve Alignment green highlight band under linked wires.
  if (!preserve_align_conns_.empty()) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    QPen pa_pen(TokenColor(theme_config_.preserve_alignment), 2.5 * inv_zoom,
                Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
    painter->setPen(pa_pen);
    for (localroute::Id cid : preserve_align_conns_) {
      const auto rit = routes.find(cid);
      if (rit == routes.end() || rit->second.points.size() < 2) continue;
      QPolygonF poly;
      for (const auto& pt : rit->second.points) {
        poly << QPointF(pt.x, pt.y);
      }
      painter->drawPolyline(poly);
    }
    painter->setRenderHint(QPainter::Antialiasing, false);
  }

  const bool draw_solder = zoom_ >= 0.25;
  const bool draw_crossings =
      zoom_ >= 0.4 && interaction_config_.cross_style != CrossStyle::kNone;
  const bool draw_arrows = high_detail;

  render_valid_segs_.clear();
  render_pending_segs_.clear();
  render_display_segs_.clear();
  render_warn_segs_.clear();
  render_hi_valid_segs_.clear();
  render_hi_pending_segs_.clear();
  render_hi_display_segs_.clear();
  render_hi_warn_segs_.clear();
  QVector<QLineF>& valid_segs = render_valid_segs_;
  QVector<QLineF>& pending_segs = render_pending_segs_;
  QVector<QLineF>& display_segs = render_display_segs_;
  QVector<QLineF>& warn_segs = render_warn_segs_;
  QVector<QLineF>& hi_valid_segs = render_hi_valid_segs_;
  QVector<QLineF>& hi_pending_segs = render_hi_pending_segs_;
  QVector<QLineF>& hi_display_segs = render_hi_display_segs_;
  QVector<QLineF>& hi_warn_segs = render_hi_warn_segs_;
  std::vector<localroute::Id> visible_conn_ids;
  if (draw_solder) {
    visible_conn_ids.reserve(512);
  }
  vis_h_.clear();
  vis_v_.clear();
  for (auto& caps : gap_fades_) {
    caps.clear();
  }
  std::array<std::vector<QPainterPath>, 6> hop_paths;
  std::size_t total_gap_fades = 0;
  std::size_t total_hops = 0;
  if (draw_crossings) {
    vis_h_.reserve(1024);
    vis_v_.reserve(1024);
  }
  arrows_.clear();
  if (draw_arrows) {
    arrows_.reserve(512);
  }
  std::vector<localroute::Id> top_highlight;
  top_highlight.reserve(highlighted_conns_.size());

  const double arrow_len = std::max(
      2.0, std::min(theme_config_.input_arrow_length_px,
                    interaction_config_.minimum_destination_stub_world_px - 2.0));

  auto snap_ortho_pt = [&](localroute::Point p) {
    if (!crisp_1px) return p;
    return localroute::Point{CrispCoord(p.x), CrispCoord(p.y)};
  };

  auto resolve_render_signal = [&](localroute::Id cid) -> CanvasSignalState {
    CanvasSignalState out;
    if (const CanvasSignalState* s = canvas_model_.FindSignal(cid)) {
      out = *s;
    }
    if (compilation_visual_preview_enabled_) {
      constexpr std::array<PhysicalDomain, 4> kDomains = {
          PhysicalDomain::kElectrical, PhysicalDomain::kMechanical,
          PhysicalDomain::kThermal, PhysicalDomain::kTwoPhase};
      constexpr std::array<const char*, 7> kSampleTimes = {
          "Cont", "D1", "FiM", "Inf", "A1", "U#", "N/A"};
      if (out.type == SignalType::kScalar && out.domain == PhysicalDomain::kNone &&
          out.sample_time.empty() && !out.logged && !out.test_point &&
          out.breakpoint == BreakpointState::kNone) {
        out.type = static_cast<SignalType>(cid % 8);
        if (out.type == SignalType::kPhysical) {
          out.domain = kDomains[cid % kDomains.size()];
        }
        out.logged = (cid % 5 == 0);
        out.test_point = (cid % 7 == 0);
        out.breakpoint =
            (cid % 11 == 0)
                ? BreakpointState::kEnabled
                : ((cid % 11 == 1) ? BreakpointState::kDisabled
                                   : BreakpointState::kNone);
        out.sample_time = kSampleTimes[cid % kSampleTimes.size()];
      }
      out.compiler_preview_state = true;
    }
    return out;
  };

  auto source_fg_color = [&](localroute::Id cid) -> QColor {
    const auto cit = all_conns.find(cid);
    if (cit == all_conns.end()) return QColor();
    const CanvasBlockState* src_vis = canvas_model_.FindBlock(cit->second.src);
    if (src_vis && src_vis->foreground_color != 0) {
      return TokenColor(src_vis->foreground_color);
    }
    return QColor();
  };

  auto is_compiled_custom_wire = [&](localroute::Id cid) -> bool {
    const CanvasSignalState s = resolve_render_signal(cid);
    if (s.is_diagonal_manual) return true;
    if (source_fg_color(cid).isValid()) return true;
    if (!compilation_visual_preview_enabled_) return false;
    return s.type != SignalType::kScalar;
  };

  auto record_arrow = [&](int bucket, localroute::Id conn_id,
                          const std::vector<localroute::Point>& pts) {
    if (!draw_arrows || pts.size() < 2) {
      return;
    }
    const CanvasSignalState signal = resolve_render_signal(conn_id);
    if (compilation_visual_preview_enabled_ &&
        signal.type == SignalType::kPhysical) {
      return;
    }
    const localroute::Point tip = pts.back();
    if (tip.x < vp.l - 12.0 || tip.x > vp.r + 12.0 || tip.y < vp.t - 12.0 ||
        tip.y > vp.b + 12.0) {
      return;
    }
    for (std::size_t k = pts.size() - 1; k > 0; --k) {
      const double dx = tip.x - pts[k - 1].x;
      const double dy = tip.y - pts[k - 1].y;
      const double len = std::hypot(dx, dy);
      if (len > 1e-6) {
        arrows_.push_back({conn_id, tip.x, tip.y, dx / len, dy / len, bucket});
        return;
      }
    }
  };

  auto append_clipped = [&](QVector<QLineF>* dst, localroute::Point p0,
                            localroute::Point p1) {
    p0 = snap_ortho_pt(p0);
    p1 = snap_ortho_pt(p1);
    if (std::abs(p0.x - p1.x) <= 1e-6) {
      if (p0.x < vp.l || p0.x > vp.r) return;
      const double y0 = std::clamp(std::min(p0.y, p1.y), vp.t, vp.b);
      const double y1 = std::clamp(std::max(p0.y, p1.y), vp.t, vp.b);
      if (y0 < y1) dst->append(QLineF(p0.x, y0, p0.x, y1));
    } else if (std::abs(p0.y - p1.y) <= 1e-6) {
      if (p0.y < vp.t || p0.y > vp.b) return;
      const double x0 = std::clamp(std::min(p0.x, p1.x), vp.l, vp.r);
      const double x1 = std::clamp(std::max(p0.x, p1.x), vp.l, vp.r);
      if (x0 < x1) dst->append(QLineF(x0, p0.y, x1, p0.y));
    } else if (localroute::Box(p0, p1).Intersects(vp)) {
      dst->append(QLineF(p0.x, p0.y, p1.x, p1.y));
    }
  };

  auto bucket_lines = [&](int bucket) -> QVector<QLineF>* {
    switch (bucket) {
      case 0:
        return &valid_segs;
      case 1:
        return &display_segs;
      case 2:
        return &hi_valid_segs;
      case 3:
        return &hi_display_segs;
      case 4:
        return &warn_segs;
      default:
        return &hi_warn_segs;
    }
  };

  const bool cut_vertical =
      interaction_config_.crossing_vertical_under_horizontal;
  auto append_crossing_candidate = [&](int bucket, const localroute::Conn& conn,
                                       localroute::Point p0,
                                       localroute::Point p1) {
    p0 = snap_ortho_pt(p0);
    p1 = snap_ortho_pt(p1);
    QVector<QLineF>* dst = bucket_lines(bucket);
    if (std::abs(p0.x - p1.x) <= 1e-6) {
      if (p0.x < vp.l || p0.x > vp.r) return;
      const double y0 = std::clamp(std::min(p0.y, p1.y), vp.t, vp.b);
      const double y1 = std::clamp(std::max(p0.y, p1.y), vp.t, vp.b);
      if (y0 < y1) {
        if (!cut_vertical) dst->append(QLineF(p0.x, y0, p0.x, y1));
        vis_v_.push_back({p0.x, y0, y1, conn.src, conn.sp, bucket});
      }
    } else if (std::abs(p0.y - p1.y) <= 1e-6) {
      if (p0.y < vp.t || p0.y > vp.b) return;
      const double x0 = std::clamp(std::min(p0.x, p1.x), vp.l, vp.r);
      const double x1 = std::clamp(std::max(p0.x, p1.x), vp.l, vp.r);
      if (x0 < x1) {
        if (cut_vertical) dst->append(QLineF(x0, p0.y, x1, p0.y));
        vis_h_.push_back({x0, x1, p0.y, conn.src, conn.sp, bucket});
      }
    } else if (localroute::Box(p0, p1).Intersects(vp)) {
      dst->append(QLineF(p0.x, p0.y, p1.x, p1.y));
    }
  };

  auto emit_route_segments = [&](int bucket, const localroute::Conn& conn,
                                 const std::vector<localroute::Point>& pts) {
    for (std::size_t j = 1; j < pts.size(); ++j) {
      const localroute::Point p0 = pts[j - 1];
      const localroute::Point p1 = pts[j];
      if (draw_crossings) {
        append_crossing_candidate(bucket, conn, p0, p1);
      } else {
        append_clipped(bucket_lines(bucket), p0, p1);
      }
    }
  };

  auto append_pending_wire = [&](localroute::Id cid, int arrow_bucket,
                                 QVector<QLineF>* dst) {
    const auto cit = all_conns.find(cid);
    if (cit == all_conns.end()) return;
    const auto& c = cit->second;
    const auto bit_src = all_blocks.find(c.src);
    const auto bit_dst = all_blocks.find(c.dst);
    if (bit_src == all_blocks.end() || bit_dst == all_blocks.end()) return;
    const localroute::Point a = PinPos(bit_src->second, c.sp);
    const localroute::Point b = PinPos(bit_dst->second, c.dp);
    if (draw_arrows && b.x >= vp.l - 12.0 && b.x <= vp.r + 12.0 &&
        b.y >= vp.t - 12.0 && b.y <= vp.b + 12.0) {
      localroute::Point in_dir{1.0, 0.0};
      if (a.x == b.x) {
        in_dir = {0.0, b.y >= a.y ? 1.0 : -1.0};
      } else if (a.y == b.y) {
        in_dir = {b.x >= a.x ? 1.0 : -1.0, 0.0};
      } else {
        in_dir = {0.0, b.y >= a.y ? 1.0 : -1.0};
      }
      arrows_.push_back({cid, b.x, b.y, in_dir.x, in_dir.y, arrow_bucket});
    }
    if (a.x == b.x || a.y == b.y) {
      append_clipped(dst, a, b);
    } else {
      const localroute::Point corner{b.x, a.y};
      append_clipped(dst, a, corner);
      append_clipped(dst, corner, b);
    }
  };

  std::size_t drawn_conns = 0;
  for (const auto& entry : route_cache_) {
    if (highlighted_conns_.count(entry.id)) {
      top_highlight.push_back(entry.id);
      if (draw_solder && entry.bounds.Intersects(vp)) {
        visible_conn_ids.push_back(entry.id);
      }
      continue;
    }
    if (!entry.bounds.Intersects(vp)) {
      continue;
    }
    ++drawn_conns;
    if (draw_solder) {
      visible_conn_ids.push_back(entry.id);
    }
    if (entry.status == localroute::Status::kPending) {
      append_pending_wire(entry.id, 6, &pending_segs);
    } else {
      const auto rit = routes.find(entry.id);
      if (rit == routes.end() || rit->second.points.size() < 2) {
        continue;
      }
      const auto& pts = rit->second.points;
      const int bucket =
          (rit->second.status == localroute::Status::kValid)
              ? 0
              : ((rit->second.user_modified &&
                  rit->second.status == localroute::Status::kDisplayOnly)
                     ? 4
                     : 1);
      record_arrow(bucket, entry.id, pts);
      const auto cit = all_conns.find(entry.id);
      if (cit == all_conns.end()) continue;
      const bool drawn_custom_later =
          !low_detail && is_compiled_custom_wire(entry.id) &&
          rit->second.status == localroute::Status::kValid;
      if (drawn_custom_later) {
        if (draw_crossings) {
          for (std::size_t j = 1; j < pts.size(); ++j) {
            const localroute::Point p0 = snap_ortho_pt(pts[j - 1]);
            const localroute::Point p1 = snap_ortho_pt(pts[j]);
            if (cut_vertical && std::abs(p0.y - p1.y) <= 1e-6 &&
                p0.y >= vp.t && p0.y <= vp.b) {
              const double x0 = std::clamp(std::min(p0.x, p1.x), vp.l, vp.r);
              const double x1 = std::clamp(std::max(p0.x, p1.x), vp.l, vp.r);
              if (x0 < x1) {
                vis_h_.push_back(
                    {x0, x1, p0.y, cit->second.src, cit->second.sp, bucket});
              }
            } else if (!cut_vertical && std::abs(p0.x - p1.x) <= 1e-6 &&
                       p0.x >= vp.l && p0.x <= vp.r) {
              const double y0 = std::clamp(std::min(p0.y, p1.y), vp.t, vp.b);
              const double y1 = std::clamp(std::max(p0.y, p1.y), vp.t, vp.b);
              if (y0 < y1) {
                vis_v_.push_back(
                    {p0.x, y0, y1, cit->second.src, cit->second.sp, bucket});
              }
            }
          }
        }
        continue;
      }
      emit_route_segments(bucket, cit->second, pts);
    }
  }

  for (localroute::Id cid : top_highlight) {
    ++drawn_conns;
    const auto rit = routes.find(cid);
    if (rit == routes.end() ||
        rit->second.status == localroute::Status::kPending ||
        rit->second.points.empty()) {
      append_pending_wire(cid, 2, &hi_pending_segs);
    } else {
      const auto& pts = rit->second.points;
      const int bucket =
          (rit->second.status == localroute::Status::kValid)
              ? 2
              : ((rit->second.user_modified &&
                  rit->second.status == localroute::Status::kDisplayOnly)
                     ? 5
                     : 3);
      record_arrow(bucket, cid, pts);
      const auto cit = all_conns.find(cid);
      if (cit == all_conns.end()) continue;
      const bool drawn_custom_later =
          !low_detail && is_compiled_custom_wire(cid) &&
          rit->second.status == localroute::Status::kValid;
      if (drawn_custom_later) {
        if (draw_crossings) {
          for (std::size_t j = 1; j < pts.size(); ++j) {
            const localroute::Point p0 = snap_ortho_pt(pts[j - 1]);
            const localroute::Point p1 = snap_ortho_pt(pts[j]);
            if (cut_vertical && std::abs(p0.y - p1.y) <= 1e-6 &&
                p0.y >= vp.t && p0.y <= vp.b) {
              const double x0 = std::clamp(std::min(p0.x, p1.x), vp.l, vp.r);
              const double x1 = std::clamp(std::max(p0.x, p1.x), vp.l, vp.r);
              if (x0 < x1) {
                vis_h_.push_back(
                    {x0, x1, p0.y, cit->second.src, cit->second.sp, bucket});
              }
            } else if (!cut_vertical && std::abs(p0.x - p1.x) <= 1e-6 &&
                       p0.x >= vp.l && p0.x <= vp.r) {
              const double y0 = std::clamp(std::min(p0.y, p1.y), vp.t, vp.b);
              const double y1 = std::clamp(std::max(p0.y, p1.y), vp.t, vp.b);
              if (y0 < y1) {
                vis_v_.push_back(
                    {p0.x, y0, y1, cit->second.src, cit->second.sp, bucket});
              }
            }
          }
        }
        continue;
      }
      emit_route_segments(bucket, cit->second, pts);
    }
  }

  // Compute solder joints once for visible wires (used for rendering AND
  // Tunnel/Hop proximity degradation per spec §3.3).
  std::vector<localroute::Id> normal_vis_conn_ids;
  std::vector<localroute::Id> hi_vis_conn_ids;
  std::vector<localroute::Point> normal_solder_joints;
  std::vector<localroute::Point> hi_solder_joints;
  if (draw_solder && !visible_conn_ids.empty()) {
    if (highlighted_conns_.empty()) {
      normal_vis_conn_ids = visible_conn_ids;
    } else {
      std::unordered_set<std::uint64_t> hi_nets;
      for (localroute::Id cid : visible_conn_ids) {
        if (highlighted_conns_.count(cid)) {
          const auto cit = all_conns.find(cid);
          if (cit == all_conns.end()) continue;
          const auto& c = cit->second;
          hi_nets.insert((static_cast<std::uint64_t>(c.src) << 32) |
                         static_cast<std::uint64_t>(c.sp));
        }
      }
      if (hi_nets.empty()) {
        normal_vis_conn_ids = visible_conn_ids;
      } else {
        normal_vis_conn_ids.reserve(visible_conn_ids.size());
        hi_vis_conn_ids.reserve(highlighted_conns_.size());
        for (localroute::Id cid : visible_conn_ids) {
          const auto cit = all_conns.find(cid);
          if (cit == all_conns.end()) continue;
          const auto& c = cit->second;
          const std::uint64_t net_key =
              (static_cast<std::uint64_t>(c.src) << 32) |
              static_cast<std::uint64_t>(c.sp);
          if (hi_nets.count(net_key)) {
            hi_vis_conn_ids.push_back(cid);
          } else {
            normal_vis_conn_ids.push_back(cid);
          }
        }
      }
    }
    if (!normal_vis_conn_ids.empty()) {
      normal_solder_joints = view.ComputeSolderJoints(normal_vis_conn_ids);
    }
    if (!hi_vis_conn_ids.empty()) {
      hi_solder_joints = view.ComputeSolderJoints(hi_vis_conn_ids);
    }
  }

  auto near_solder_joint = [&](double x, double y, double tol_w) {
    const double tol_sq = tol_w * tol_w;
    for (const auto& pt : normal_solder_joints) {
      const double dx = pt.x - x;
      const double dy = pt.y - y;
      if (dx * dx + dy * dy <= tol_sq) return true;
    }
    for (const auto& pt : hi_solder_joints) {
      const double dx = pt.x - x;
      const double dy = pt.y - y;
      if (dx * dx + dy * dy <= tol_sq) return true;
    }
    return false;
  };

  auto is_hi_bucket = [](int bucket) {
    return bucket == 2 || bucket == 3 || bucket == 5;
  };
  if (draw_crossings && !vis_v_.empty() && !vis_h_.empty()) {
    const double fade_len = std::clamp(
        interaction_config_.tunnel_fade_length_px * inv_zoom, 3.5, 11.0);
    const double half_gap = interaction_config_.tunnel_half_gap_px * inv_zoom;
    const double corner_clear =
        interaction_config_.hop_corner_clearance_px * inv_zoom;
    constexpr int kBuckets = 64;
    const double vp_span_x = std::max(1.0, vp.r - vp.l);
    const double vp_span_y = std::max(1.0, vp.b - vp.t);
    const double inv_bucket_w = static_cast<double>(kBuckets) / vp_span_x;
    const double inv_bucket_h = static_cast<double>(kBuckets) / vp_span_y;
    auto x_bucket_of = [&](double x) {
      return std::clamp(static_cast<int>((x - vp.l) * inv_bucket_w), 0,
                        kBuckets - 1);
    };
    auto y_bucket_of = [&](double y) {
      return std::clamp(static_cast<int>((y - vp.t) * inv_bucket_h), 0,
                        kBuckets - 1);
    };

    const bool is_hop = interaction_config_.cross_style == CrossStyle::kHop;
    std::array<std::vector<localroute::Point>, kBuckets> solder_x_buckets;
    std::array<std::vector<localroute::Point>, kBuckets> solder_y_buckets;
    std::array<std::vector<localroute::Rect>, kBuckets> hop_block_x_buckets;
    std::array<std::vector<localroute::Rect>, kBuckets> hop_block_y_buckets;
    if (is_hop) {
      auto bin_solder = [&](const std::vector<localroute::Point>& pts) {
        for (const auto& pt : pts) {
          const int bx0 = x_bucket_of(pt.x - corner_clear);
          const int bx1 = x_bucket_of(pt.x + corner_clear);
          for (int b = bx0; b <= bx1; ++b) {
            solder_x_buckets[static_cast<std::size_t>(b)].push_back(pt);
          }
          const int by0 = y_bucket_of(pt.y - corner_clear);
          const int by1 = y_bucket_of(pt.y + corner_clear);
          for (int b = by0; b <= by1; ++b) {
            solder_y_buckets[static_cast<std::size_t>(b)].push_back(pt);
          }
        }
      };
      bin_solder(normal_solder_joints);
      bin_solder(hi_solder_joints);
      const double hop_pad = interaction_config_.line_hop_radius_px * inv_zoom + 2.0;
      const std::vector<localroute::Id> vp_blocks = view.QueryBlocks(vp);
      for (localroute::Id bid : vp_blocks) {
        const localroute::Rect& br = all_blocks.at(bid).rect;
        const int bx0 = x_bucket_of(br.l - hop_pad);
        const int bx1 = x_bucket_of(br.r + hop_pad);
        for (int b = bx0; b <= bx1; ++b) {
          hop_block_x_buckets[static_cast<std::size_t>(b)].push_back(br);
        }
        const int by0 = y_bucket_of(br.t - hop_pad);
        const int by1 = y_bucket_of(br.b + hop_pad);
        for (int b = by0; b <= by1; ++b) {
          hop_block_y_buckets[static_cast<std::size_t>(b)].push_back(br);
        }
      }
    }
    auto near_solder_fast = [&](const auto& buckets, int bidx, double x,
                                double y, double tol_w) {
      const double tol_sq = tol_w * tol_w;
      for (const auto& pt : buckets[static_cast<std::size_t>(bidx)]) {
        const double dx = pt.x - x;
        const double dy = pt.y - y;
        if (dx * dx + dy * dy <= tol_sq) return true;
      }
      return false;
    };
    auto has_block_in_rect_x = [&](const localroute::Rect& r) {
      const int b0 = x_bucket_of(r.l);
      const int b1 = x_bucket_of(r.r);
      for (int b = b0; b <= b1; ++b) {
        for (const auto& br : hop_block_x_buckets[static_cast<std::size_t>(b)]) {
          if (br.Intersects(r)) return true;
        }
      }
      return false;
    };
    auto has_block_in_rect_y = [&](const localroute::Rect& r) {
      const int b0 = y_bucket_of(r.t);
      const int b1 = y_bucket_of(r.b);
      for (int b = b0; b <= b1; ++b) {
        for (const auto& br : hop_block_y_buckets[static_cast<std::size_t>(b)]) {
          if (br.Intersects(r)) return true;
        }
      }
      return false;
    };

    if (cut_vertical) {
      std::sort(vis_h_.begin(), vis_h_.end(),
                [](const VisHSeg& a, const VisHSeg& b) { return a.y < b.y; });
      std::array<std::vector<std::size_t>, kBuckets> h_buckets;
      for (std::size_t hi = 0; hi < vis_h_.size(); ++hi) {
        const int b0 = x_bucket_of(vis_h_[hi].x0);
        const int b1 = x_bucket_of(vis_h_[hi].x1);
        for (int b = b0; b <= b1; ++b) {
          h_buckets[static_cast<std::size_t>(b)].push_back(hi);
        }
      }
      for (const VisVSeg& v : vis_v_) {
        QVector<QLineF>* dst = bucket_lines(v.bucket);
        if (v.y1 - v.y0 <= 1e-3) {
          dst->append(QLineF(v.x, v.y0, v.x, v.y1));
          continue;
        }
        const int bx = x_bucket_of(v.x);
        const auto& h_list = h_buckets[static_cast<std::size_t>(bx)];
        if (h_list.empty()) {
          dst->append(QLineF(v.x, v.y0, v.x, v.y1));
          continue;
        }
        const bool v_hi = is_hi_bucket(v.bucket);
        cross_ys_.clear();
        const auto it0 = std::upper_bound(
            h_list.begin(), h_list.end(), v.y0 + 1e-3,
            [&](double val, std::size_t hi) { return val < vis_h_[hi].y; });
        for (auto it = it0; it != h_list.end(); ++it) {
          const VisHSeg& h = vis_h_[*it];
          if (h.y >= v.y1 - 1e-3) break;
          if (h.src == v.src && h.sp == v.sp) continue;
          if (v_hi && !is_hi_bucket(h.bucket)) continue;
          if (h.x0 + 1e-3 < v.x && v.x < h.x1 - 1e-3) {
            if ((h.y - v.y0) < corner_clear || (v.y1 - h.y) < corner_clear ||
                (v.x - h.x0) < corner_clear || (h.x1 - v.x) < corner_clear ||
                (is_hop &&
                 near_solder_fast(solder_x_buckets, bx, v.x, h.y, corner_clear))) {
              if (is_hop) continue;
            }
            cross_ys_.push_back(h.y);
          }
        }
        if (cross_ys_.empty()) {
          dst->append(QLineF(v.x, v.y0, v.x, v.y1));
          continue;
        }
        if (is_hop) {
          std::size_t write = 0;
          for (double cy : cross_ys_) {
            if (write == 0 || cy - cross_ys_[write - 1] > 1e-3) {
              cross_ys_[write++] = cy;
            }
          }
          cross_ys_.resize(write);
          double cur_y = v.y0;
          for (double cy : cross_ys_) {
            const double radius =
                std::min(interaction_config_.line_hop_radius_px * inv_zoom,
                         (v.y1 - v.y0) * 0.4);
            const double gap_start = std::max(cur_y, cy - radius);
            const double gap_end = std::min(v.y1, cy + radius);
            if (gap_end > gap_start + 1e-6) {
              const localroute::Rect right_box{v.x, gap_start,
                                               v.x + radius + 1.0, gap_end};
              const localroute::Rect left_box{v.x - radius - 1.0, gap_start,
                                              v.x, gap_end};
              const bool right_blocked = has_block_in_rect_x(right_box);
              const bool left_blocked = has_block_in_rect_x(left_box);
              if (right_blocked && left_blocked) continue;
              if (gap_start > cur_y + 1e-6) {
                dst->append(QLineF(v.x, cur_y, v.x, gap_start));
              }
              const double dir = right_blocked ? -1.0 : 1.0;
              QPainterPath hop;
              hop.moveTo(v.x, gap_start);
              hop.quadTo(v.x + dir * radius * 1.35, (gap_start + gap_end) * 0.5,
                         v.x, gap_end);
              hop_paths[v.bucket].push_back(std::move(hop));
              ++total_hops;
              cur_y = gap_end;
            }
          }
          if (v.y1 > cur_y + 1e-6) {
            dst->append(QLineF(v.x, cur_y, v.x, v.y1));
          }
        } else {
          const canvas::render::TunnelDecomposition decomp =
              canvas::render::ComputeTunnelCrossings(
                  v.y0, v.y1, cross_ys_, half_gap, fade_len);
          for (const auto& sp : decomp.solid_spans) {
            dst->append(QLineF(v.x, sp.first, v.x, sp.second));
          }
          for (const canvas::render::TunnelFadeSpan& f : decomp.fade_spans) {
            gap_fades_[v.bucket].push_back(
                {v.x, f.start, v.x, f.end, f.alpha_start, f.alpha_end});
            ++total_gap_fades;
          }
        }
      }
    } else {
      // Bidirectional symmetric Y-bucketing when horizontal wires yield to vertical wires.
      std::sort(vis_v_.begin(), vis_v_.end(),
                [](const VisVSeg& a, const VisVSeg& b) { return a.x < b.x; });
      std::array<std::vector<std::size_t>, kBuckets> v_buckets;
      for (std::size_t vi = 0; vi < vis_v_.size(); ++vi) {
        const int b0 = y_bucket_of(vis_v_[vi].y0);
        const int b1 = y_bucket_of(vis_v_[vi].y1);
        for (int b = b0; b <= b1; ++b) {
          v_buckets[static_cast<std::size_t>(b)].push_back(vi);
        }
      }
      for (const VisHSeg& h : vis_h_) {
        QVector<QLineF>* dst = bucket_lines(h.bucket);
        if (h.x1 - h.x0 <= 1e-3) {
          dst->append(QLineF(h.x0, h.y, h.x1, h.y));
          continue;
        }
        const int by = y_bucket_of(h.y);
        const auto& v_list = v_buckets[static_cast<std::size_t>(by)];
        if (v_list.empty()) {
          dst->append(QLineF(h.x0, h.y, h.x1, h.y));
          continue;
        }
        const bool h_hi = is_hi_bucket(h.bucket);
        cross_ys_.clear();
        const auto it0 = std::upper_bound(
            v_list.begin(), v_list.end(), h.x0 + 1e-3,
            [&](double val, std::size_t vi) { return val < vis_v_[vi].x; });
        for (auto it = it0; it != v_list.end(); ++it) {
          const VisVSeg& v = vis_v_[*it];
          if (v.x >= h.x1 - 1e-3) break;
          if (h.src == v.src && h.sp == v.sp) continue;
          if (h_hi && !is_hi_bucket(v.bucket)) continue;
          if (v.y0 + 1e-3 < h.y && h.y < v.y1 - 1e-3) {
            if (is_hop &&
                ((v.x - h.x0) < corner_clear || (h.x1 - v.x) < corner_clear ||
                 (h.y - v.y0) < corner_clear || (v.y1 - h.y) < corner_clear ||
                 near_solder_fast(solder_y_buckets, by, v.x, h.y, corner_clear))) {
              continue;
            }
            cross_ys_.push_back(v.x);
          }
        }
        if (cross_ys_.empty()) {
          dst->append(QLineF(h.x0, h.y, h.x1, h.y));
          continue;
        }
        if (is_hop) {
          std::size_t write = 0;
          for (double cx : cross_ys_) {
            if (write == 0 || cx - cross_ys_[write - 1] > 1e-3) {
              cross_ys_[write++] = cx;
            }
          }
          cross_ys_.resize(write);
          double cur_x = h.x0;
          for (double cx : cross_ys_) {
            const double radius =
                std::min(interaction_config_.line_hop_radius_px * inv_zoom,
                         (h.x1 - h.x0) * 0.4);
            const double gap_start = std::max(cur_x, cx - radius);
            const double gap_end = std::min(h.x1, cx + radius);
            if (gap_end > gap_start + 1e-6) {
              const localroute::Rect top_box{gap_start, h.y - radius - 1.0,
                                             gap_end, h.y};
              const localroute::Rect bot_box{gap_start, h.y, gap_end,
                                             h.y + radius + 1.0};
              const bool top_blocked = has_block_in_rect_y(top_box);
              const bool bot_blocked = has_block_in_rect_y(bot_box);
              if (top_blocked && bot_blocked) continue;
              if (gap_start > cur_x + 1e-6) {
                dst->append(QLineF(cur_x, h.y, gap_start, h.y));
              }
              const double dir = top_blocked ? 1.0 : -1.0;
              QPainterPath hop;
              hop.moveTo(gap_start, h.y);
              hop.quadTo((gap_start + gap_end) * 0.5, h.y + dir * radius * 1.35,
                         gap_end, h.y);
              hop_paths[h.bucket].push_back(std::move(hop));
              ++total_hops;
              cur_x = gap_end;
            }
          }
          if (h.x1 > cur_x + 1e-6) {
            dst->append(QLineF(cur_x, h.y, h.x1, h.y));
          }
        } else {
          const canvas::render::TunnelDecomposition decomp =
              canvas::render::ComputeTunnelCrossings(
                  h.x0, h.x1, cross_ys_, half_gap, fade_len);
          for (const auto& sp : decomp.solid_spans) {
            dst->append(QLineF(sp.first, h.y, sp.second, h.y));
          }
          for (const canvas::render::TunnelFadeSpan& f : decomp.fade_spans) {
            gap_fades_[h.bucket].push_back(
                {f.start, h.y, f.end, h.y, f.alpha_start, f.alpha_end});
            ++total_gap_fades;
          }
        }
      }
    }
    (void)near_solder_joint;
  } else if (draw_crossings) {
    for (const VisVSeg& v : vis_v_) {
      if (!cut_vertical) continue;
      bucket_lines(v.bucket)->append(QLineF(v.x, v.y0, v.x, v.y1));
    }
    for (const VisHSeg& h : vis_h_) {
      if (cut_vertical) continue;
      bucket_lines(h.bucket)->append(QLineF(h.x0, h.y, h.x1, h.y));
    }
  }
  last_total_gap_fades_ = total_gap_fades;
  last_hop_count_ = total_hops;

  auto draw_bucket_gap_fades = [&](int bucket, const QPen& line_pen) {
    const auto& caps = gap_fades_[bucket];
    if (caps.empty()) return;
    const QColor base_color = line_pen.color();
    QPen fade_pen(line_pen);
    fade_pen.setStyle(Qt::SolidLine);
    fade_pen.setCapStyle(Qt::FlatCap);
    if (total_gap_fades <= 300) {
      QColor c_start = base_color;
      QColor c_end = base_color;
      for (const GapFadeCap& cap : caps) {
        c_start.setAlpha(cap.start_alpha);
        c_end.setAlpha(cap.end_alpha);
        QLinearGradient grad(cap.x0, cap.y0, cap.x1, cap.y1);
        grad.setColorAt(0.0, c_start);
        grad.setColorAt(1.0, c_end);
        fade_pen.setBrush(grad);
        painter->setPen(fade_pen);
        painter->drawLine(QLineF(cap.x0, cap.y0, cap.x1, cap.y1));
      }
    } else {
      constexpr std::array<qreal, 3> kTierFracs = {0.75, 0.42, 0.14};
      constexpr std::array<int, 4> kAlphaReps = {255, 192, 128, 64};
      for (auto& grp : gap_tiers_) {
        for (auto& tier : grp) tier.clear();
      }
      for (const GapFadeCap& cap : caps) {
        const int peak = std::max(cap.start_alpha, cap.end_alpha);
        const bool forward_drop = cap.start_alpha >= cap.end_alpha;
        const int grp = (peak >= 224) ? 0
                        : ((peak >= 160) ? 1 : ((peak >= 96) ? 2 : 3));
        const double sx0 = forward_drop ? cap.x0 : cap.x1;
        const double sy0 = forward_drop ? cap.y0 : cap.y1;
        const double sx1 = forward_drop ? cap.x1 : cap.x0;
        const double sy1 = forward_drop ? cap.y1 : cap.y0;
        const double dx = (sx1 - sx0) / 3.0;
        const double dy = (sy1 - sy0) / 3.0;
        gap_tiers_[grp][0].emplace_back(sx0, sy0, sx0 + dx, sy0 + dy);
        gap_tiers_[grp][1].emplace_back(sx0 + dx, sy0 + dy, sx0 + 2.0 * dx,
                                        sy0 + 2.0 * dy);
        gap_tiers_[grp][2].emplace_back(sx0 + 2.0 * dx, sy0 + 2.0 * dy, sx1,
                                        sy1);
      }
      for (std::size_t g = 0; g < 4; ++g) {
        for (std::size_t i = 0; i < 3; ++i) {
          if (gap_tiers_[g][i].empty()) continue;
          QColor c = base_color;
          c.setAlphaF((kAlphaReps[g] / 255.0) * kTierFracs[i]);
          fade_pen.setColor(c);
          painter->setPen(fade_pen);
          painter->drawLines(gap_tiers_[g][i].data(),
                             static_cast<int>(gap_tiers_[g][i].size()));
        }
      }
    }
  };

  auto draw_arrows_filtered = [&](bool highlighted_only) {
    if (!draw_arrows || arrows_.empty()) return;
    bool has_any = false;
    for (const ArrowHead& ah : arrows_) {
      const CanvasSignalState* signal = canvas_model_.FindSignal(ah.conn_id);
      if (is_hi_bucket(ah.bucket) == highlighted_only &&
          !(compilation_visual_preview_enabled_ && signal &&
            signal->type == SignalType::kPhysical)) {
        has_any = true;
        break;
      }
    }
    if (!has_any) return;
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setPen(Qt::NoPen);
    const double a_half_w = theme_config_.input_arrow_width_px * 0.5;
    const double tip_inset =
        highlighted_only ? 0.0
                         : std::min(theme_config_.arrow_tip_inset_px * inv_zoom, 1.2);
    for (const ArrowHead& ah : arrows_) {
      if (is_hi_bucket(ah.bucket) != highlighted_only) continue;
      const CanvasSignalState* signal = canvas_model_.FindSignal(ah.conn_id);
      if (compilation_visual_preview_enabled_ && signal &&
          signal->type == SignalType::kPhysical) {
        continue;
      }
      switch (ah.bucket) {
        case 0: {
          const QColor src_fg = source_fg_color(ah.conn_id);
          painter->setBrush(src_fg.isValid() ? src_fg : QColor(0, 0, 0));
          break;
        }
        case 1:
          painter->setBrush(highlight_fallback_ ? QColor(230, 126, 34)
                                                : QColor(0, 0, 0));
          break;
        case 2:
        case 3:
          painter->setBrush(TokenColor(theme_config_.reference));
          break;
        case 6:
          painter->setBrush(QColor(115, 134, 158));
          break;
        default:
          painter->setBrush(TokenColor(theme_config_.dangling_signal));
          break;
      }
      const double tx = ah.x - ah.dx * tip_inset;
      const double ty = ah.y - ah.dy * tip_inset;
      const double bx = tx - ah.dx * arrow_len;
      const double by = ty - ah.dy * arrow_len;
      const double px = -ah.dy * a_half_w;
      const double py = ah.dx * a_half_w;
      const QPointF tri[3] = {
          QPointF(tx, ty),
          QPointF(bx + px, by + py),
          QPointF(bx - px, by - py),
      };
      painter->drawPolygon(tri, 3);
    }
  };

  if (draw_crossings && (!gap_fades_[0].empty() || !gap_fades_[1].empty() ||
                         !gap_fades_[4].empty())) {
    draw_bucket_gap_fades(0, valid_pen);
    draw_bucket_gap_fades(1, display_pen);
    draw_bucket_gap_fades(4, warn_pen);
  }
  if (!valid_segs.isEmpty()) {
    painter->setPen(valid_pen);
    painter->drawLines(valid_segs);
  }
  if (!pending_segs.isEmpty()) {
    painter->setPen(pending_pen);
    painter->drawLines(pending_segs);
  }
  if (!display_segs.isEmpty()) {
    painter->setPen(display_pen);
    painter->drawLines(display_segs);
  }
  if (!warn_segs.isEmpty()) {
    painter->setPen(warn_pen);
    painter->drawLines(warn_segs);
  }

  auto draw_hops = [&](int bucket, const QPen& pen) {
    if (hop_paths[static_cast<std::size_t>(bucket)].empty()) return;
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setPen(pen);
    painter->setBrush(Qt::NoBrush);
    for (const QPainterPath& path :
         hop_paths[static_cast<std::size_t>(bucket)]) {
      painter->drawPath(path);
    }
    painter->setRenderHint(QPainter::Antialiasing, false);
  };
  draw_hops(0, valid_pen);
  draw_hops(1, display_pen);
  draw_hops(2, hi_valid_pen);
  draw_hops(3, hi_display_pen);
  draw_hops(4, warn_pen);
  draw_hops(5, hi_warn_pen);

  // Compiled signal styles, physical domain wires, signal names & micro-badges.
  if (!low_detail) {
    auto append_offset_route = [&](QVector<QLineF>* lines,
                                   const std::vector<localroute::Point>& points,
                                   double offset) {
      for (std::size_t i = 1; i < points.size(); ++i) {
        localroute::Point a = points[i - 1];
        localroute::Point b = points[i];
        if (std::abs(a.y - b.y) <= 1e-6) {
          a.y += offset;
          b.y += offset;
        } else if (std::abs(a.x - b.x) <= 1e-6) {
          a.x += offset;
          b.x += offset;
        }
        append_clipped(lines, a, b);
      }
    };

    for (const CachedRoute& cached : route_cache_) {
      if (!cached.bounds.Intersects(vp)) continue;
      const auto route_it = routes.find(cached.id);
      if (route_it == routes.end() || route_it->second.points.size() < 2) {
        continue;
      }
      const CanvasSignalState* raw_state = canvas_model_.FindSignal(cached.id);
      const QColor src_fg = source_fg_color(cached.id);
      if (!raw_state && !compilation_visual_preview_enabled_ &&
          !src_fg.isValid()) {
        continue;
      }
      const CanvasSignalState resolved = resolve_render_signal(cached.id);
      const CanvasSignalState* state = &resolved;

      const bool selected = highlighted_conns_.count(cached.id) != 0;
      const bool custom_style = is_compiled_custom_wire(cached.id);
      const QColor default_col =
          src_fg.isValid() ? src_fg : TokenColor(theme_config_.block_border);
      const QColor base_col =
          selected ? TokenColor(theme_config_.reference)
                   : (bp_highlight_conn_id_ == cached.id
                          ? TokenColor(theme_config_.associated_element)
                          : default_col);

      if (custom_style && route_it->second.status == localroute::Status::kValid) {
        QColor color = base_col;
        Qt::PenStyle style = Qt::SolidLine;
        double width = theme_config_.scalar_wire_world_px;
        switch (state->type) {
          case SignalType::kScalar:
            break;
          case SignalType::kWide:
            width = wide_lines_preview_enabled_
                        ? std::max(theme_config_.wide_wire_floor_px,
                                   theme_config_.wide_wire_world_px * zoom_)
                        : theme_config_.scalar_wire_world_px;
            break;
          case SignalType::kControl:
            style = Qt::DashDotLine;
            width = theme_config_.control_wire_world_px;
            break;
          case SignalType::kVariableSize:
            style = Qt::DashLine;
            width = theme_config_.wide_wire_world_px;
            break;
          case SignalType::kVirtualBus:
          case SignalType::kNonvirtualBus:
          case SignalType::kArrayBus:
            break;
          case SignalType::kPhysical:
            color = selected
                        ? TokenColor(theme_config_.reference)
                        : DomainColor(state->domain,
                                      physical_domains_color_enabled_,
                                      theme_config_);
            width = 1.6;
            break;
        }
        QPen signal_pen(color, selected ? 2.2 : width, style);
        signal_pen.setCapStyle(Qt::FlatCap);
        signal_pen.setJoinStyle(Qt::MiterJoin);
        signal_pen.setCosmetic(true);
        painter->setRenderHint(QPainter::Antialiasing,
                               state->is_diagonal_manual);
        painter->setPen(signal_pen);

        QVector<QLineF> signal_lines;
        signal_lines.reserve(static_cast<int>(route_it->second.points.size()));
        const auto& points = route_it->second.points;
        if (state->type == SignalType::kVirtualBus) {
          const double offset = theme_config_.virtual_bus_offset_px * inv_zoom;
          append_offset_route(&signal_lines, points, -offset);
          painter->drawLines(signal_lines);
          signal_lines.clear();
          append_offset_route(&signal_lines, points, 0.0);
          QPen mid_dash(color, width, Qt::DashLine);
          mid_dash.setCosmetic(true);
          painter->setPen(mid_dash);
          painter->drawLines(signal_lines);
          signal_lines.clear();
          append_offset_route(&signal_lines, points, offset);
          painter->setPen(signal_pen);
          painter->drawLines(signal_lines);
        } else if (state->type == SignalType::kNonvirtualBus) {
          const double offset = 1.2 * inv_zoom;
          QPen rail_pen(color, 1.3);
          rail_pen.setCapStyle(Qt::FlatCap);
          rail_pen.setCosmetic(true);
          painter->setPen(rail_pen);
          append_offset_route(&signal_lines, points, -offset);
          painter->drawLines(signal_lines);
          signal_lines.clear();
          append_offset_route(&signal_lines, points, offset);
          painter->drawLines(signal_lines);
        } else if (state->type == SignalType::kArrayBus) {
          const double offset = theme_config_.array_bus_offset_px * inv_zoom;
          append_offset_route(&signal_lines, points, -offset);
          painter->drawLines(signal_lines);
          signal_lines.clear();
          append_offset_route(&signal_lines, points, offset);
          painter->drawLines(signal_lines);
        } else {
          append_offset_route(&signal_lines, points, 0.0);
          painter->drawLines(signal_lines);
        }
      }

      if (!high_detail) continue;

      const auto& points = route_it->second.points;
      const localroute::Point mid = RoutePointAtFraction(points, state->label_t);
      painter->setRenderHint(QPainter::Antialiasing, true);

      // Logging & TestPoint micro-badges (clickable, drawn in screen space).
      if (compilation_visual_preview_enabled_ && log_testpoint_overlay_enabled_ &&
          (state->logged || state->test_point)) {
        const QPointF sp_mid = WorldToScreen(QPointF(mid.x, mid.y));
        const double sz = 10.0;
        const QRectF badge_s(sp_mid.x() - sz * 0.5, sp_mid.y() - sz - 3.0, sz,
                             sz);
        painter->save();
        painter->resetTransform();
        painter->setPen(QPen(Qt::white, 0.9));
        painter->setBrush(state->logged ? TokenColor(theme_config_.reference)
                                        : QColor(71, 85, 105));
        painter->drawEllipse(badge_s);
        painter->setPen(Qt::white);
        QFont bf(QStringLiteral("Arial"));
        bf.setPixelSize(7);
        painter->setFont(bf);
        painter->drawText(
            badge_s, Qt::AlignCenter,
            state->logged && state->test_point
                ? QStringLiteral("LT")
                : (state->logged ? QStringLiteral("L") : QStringLiteral("T")));
        painter->restore();
        badge_hit_rects_.push_back(
            {state->logged ? BadgeHitRect::Kind::kLogging
                           : BadgeHitRect::Kind::kTestPoint,
             cached.id, badge_s});
      }

      // Breakpoint badge (Enabled / Disabled / Invalid / Hit Green Arrow).
      if (compilation_visual_preview_enabled_ &&
          state->breakpoint != BreakpointState::kNone) {
        const double r = 4.2 * inv_zoom;
        const localroute::Point bp_pt = RoutePointAtFraction(points, 0.32);
        if (bp_highlight_conn_id_ == cached.id) {
          painter->setPen(
              QPen(TokenColor(theme_config_.associated_element), 2.0 * inv_zoom));
          painter->setBrush(Qt::NoBrush);
          painter->drawEllipse(QPointF(bp_pt.x, bp_pt.y), r * 1.6, r * 1.6);
        }
        if (state->breakpoint == BreakpointState::kEnabled) {
          painter->setPen(QPen(Qt::white, 1.0 * inv_zoom));
          painter->setBrush(TokenColor(theme_config_.dangling_signal));
          painter->drawEllipse(QPointF(bp_pt.x, bp_pt.y), r, r);
        } else if (state->breakpoint == BreakpointState::kDisabled) {
          painter->setPen(QPen(QColor(120, 128, 138), 1.4 * inv_zoom));
          painter->setBrush(Qt::white);
          painter->drawEllipse(QPointF(bp_pt.x, bp_pt.y), r, r);
        } else {
          painter->setPen(
              QPen(TokenColor(theme_config_.edit_time_warning), 1.6 * inv_zoom));
          painter->drawLine(QPointF(bp_pt.x - r, bp_pt.y - r),
                            QPointF(bp_pt.x + r, bp_pt.y + r));
          painter->drawLine(QPointF(bp_pt.x + r, bp_pt.y - r),
                            QPointF(bp_pt.x - r, bp_pt.y + r));
        }
        if (state->breakpoint_hit) {
          const QPolygonF hit_arrow({
              QPointF(bp_pt.x - 10.0 * inv_zoom, bp_pt.y - 4.0 * inv_zoom),
              QPointF(bp_pt.x - 3.0 * inv_zoom, bp_pt.y),
              QPointF(bp_pt.x - 10.0 * inv_zoom, bp_pt.y + 4.0 * inv_zoom),
          });
          painter->setPen(Qt::NoPen);
          painter->setBrush(TokenColor(theme_config_.breakpoint_hit_arrow));
          painter->drawPolygon(hit_arrow);
        }
        badge_hit_rects_.push_back(
            {BadgeHitRect::Kind::kBreakpoint, cached.id,
             QRectF(WorldToScreen(QPointF(bp_pt.x - r * 1.5, bp_pt.y - r * 1.5)),
                    WorldToScreen(QPointF(bp_pt.x + r * 1.5, bp_pt.y + r * 1.5)))
                 .normalized()});
      }

      // Sample Time rounded badge (drawn in screen space).
      if (compilation_visual_preview_enabled_ &&
          sample_time_text_preview_enabled_ && !state->sample_time.empty()) {
        const localroute::Point st_pt = RoutePointAtFraction(points, 0.72);
        const QPointF sp_st = WorldToScreen(QPointF(st_pt.x, st_pt.y));
        const double bw = 30.0;
        const double bh = 12.0;
        const QRectF badge_s(sp_st.x() - bw * 0.5, sp_st.y() - bh - 3.0, bw,
                             bh);
        painter->save();
        painter->resetTransform();
        painter->setPen(Qt::NoPen);
        painter->setBrush(
            SampleTimeBadgeColor(state->sample_time, theme_config_));
        painter->drawRoundedRect(badge_s, 2.0, 2.0);
        painter->setPen(Qt::white);
        QFont sf(QStringLiteral("Arial"));
        sf.setPixelSize(8);
        painter->setFont(sf);
        painter->drawText(badge_s, Qt::AlignCenter,
                          QString::fromUtf8(state->sample_time.c_str()));
        painter->restore();
      }

      // Signal name + copied extra labels (with LOD threshold).
      if (state->visible_name && !state->name.empty() &&
          zoom_ * 10.0 >= theme_config_.text_lod_screen_px) {
        QFont lf(QStringLiteral("Arial"), 9);
        painter->setFont(lf);
        painter->setPen(base_col);
        const QPointF lbl_pos(mid.x + state->label_dx * inv_zoom,
                              mid.y + state->label_dy * inv_zoom);
        painter->drawText(lbl_pos, QString::fromUtf8(state->name.c_str()));
        for (const auto& extra : state->extra_labels) {
          const localroute::Point ep = RoutePointAtFraction(points, extra.second);
          painter->drawText(
              QPointF(ep.x + 4.0 * inv_zoom, ep.y - 6.0 * inv_zoom),
              QString::fromUtf8(extra.first.c_str()));
        }
      }
    }
  }

  draw_arrows_filtered(false);
  if (draw_solder && !normal_solder_joints.empty()) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setPen(Qt::NoPen);
    painter->setBrush(TokenColor(theme_config_.block_border));
    const double dot_r = zoom_ < 0.5 ? 2.0 * inv_zoom : 3.0 / std::clamp(zoom_, 0.4, 1.5);
    for (const localroute::Point pt : normal_solder_joints) {
      painter->drawEllipse(QPointF(pt.x, pt.y), dot_r, dot_r);
    }
  }

  // Highlighted / selected wires
  painter->setRenderHint(QPainter::Antialiasing, high_detail);
  if (draw_crossings && (!gap_fades_[2].empty() || !gap_fades_[3].empty() ||
                         !gap_fades_[5].empty())) {
    draw_bucket_gap_fades(2, hi_valid_pen);
    draw_bucket_gap_fades(3, hi_display_pen);
    draw_bucket_gap_fades(5, hi_warn_pen);
  }
  if (!hi_valid_segs.isEmpty()) {
    painter->setPen(hi_valid_pen);
    painter->drawLines(hi_valid_segs);
  }
  if (!hi_pending_segs.isEmpty()) {
    painter->setPen(hi_pending_pen);
    painter->drawLines(hi_pending_segs);
  }
  if (!hi_display_segs.isEmpty()) {
    painter->setPen(hi_display_pen);
    painter->drawLines(hi_display_segs);
  }
  if (!hi_warn_segs.isEmpty()) {
    painter->setPen(hi_warn_pen);
    painter->drawLines(hi_warn_segs);
  }
  draw_arrows_filtered(true);
  if (draw_solder && !hi_solder_joints.empty()) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setPen(Qt::NoPen);
    painter->setBrush(TokenColor(theme_config_.reference));
    const double dot_r = zoom_ < 0.5 ? 2.0 * inv_zoom : 3.2 / std::clamp(zoom_, 0.4, 1.5);
    for (const localroute::Point pt : hi_solder_joints) {
      painter->drawEllipse(QPointF(pt.x, pt.y), dot_r, dot_r);
    }
  }
  visible_conn_count_ = drawn_conns;

  // Unconnected / Dangling red dashed lines & output red hollow chevron '>'.
  active_healing_id_ = 0;
  for (const CanvasDanglingSignal& dangling : canvas_model_.dangling_signals()) {
    if (dangling.points.size() < 2) continue;
    std::vector<localroute::Point> points = dangling.points;
    if (!dangling.is_branch_anchor) {
      const auto attached = all_blocks.find(dangling.attached_block_id);
      if (attached != all_blocks.end()) {
        const localroute::Point pin =
            PinPos(attached->second, dangling.attached_pin_id);
        const localroute::Point anchor =
            dangling.attached_at_start ? points.front() : points.back();
        const double dx_shift = pin.x - anchor.x;
        const double dy_shift = pin.y - anchor.y;
        if (std::abs(dx_shift) > 1e-6 || std::abs(dy_shift) > 1e-6) {
          for (localroute::Point& pt : points) {
            pt.x += dx_shift;
            pt.y += dy_shift;
          }
        }
      }
    }
    const bool selected = selected_dangling_ids_.count(dangling.id) != 0;
    QPolygonF path;
    path.reserve(static_cast<int>(points.size()));
    for (const localroute::Point& pt : points) {
      path << QPointF(pt.x, pt.y);
    }
    QPen dangling_pen(
        selected ? TokenColor(theme_config_.reference)
                 : TokenColor(theme_config_.dangling_signal),
        selected ? 2.0 : theme_config_.scalar_wire_world_px, Qt::DashLine,
        Qt::FlatCap, Qt::MiterJoin);
    dangling_pen.setCosmetic(true);
    painter->setRenderHint(QPainter::Antialiasing, false);
    painter->setPen(dangling_pen);
    painter->setBrush(Qt::NoBrush);
    painter->drawPolyline(path);

    const localroute::Point free_end =
        dangling.attached_at_start ? points.back() : points.front();
    const localroute::Point prev_pt =
        dangling.attached_at_start ? points[points.size() - 2] : points[1];
    double dx = free_end.x - prev_pt.x;
    double dy = free_end.y - prev_pt.y;
    const double len = std::hypot(dx, dy);
    if (len > 1e-6) {
      dx /= len;
      dy /= len;
    } else {
      dx = 1.0;
      dy = 0.0;
    }
    const double cs = 5.0 * std::clamp(inv_zoom, 0.7, 1.3);
    const double tx = -dy;
    const double ty = dx;
    const QPointF red_chev[3] = {
        QPointF(free_end.x - dx * cs + tx * cs,
                free_end.y - dy * cs + ty * cs),
        QPointF(free_end.x, free_end.y),
        QPointF(free_end.x - dx * cs - tx * cs,
                free_end.y - dy * cs - ty * cs),
    };
    painter->setRenderHint(QPainter::Antialiasing, true);
    QPen chev_pen(selected ? TokenColor(theme_config_.reference)
                           : TokenColor(theme_config_.dangling_signal),
                  selected ? 2.0 : 1.4, Qt::SolidLine, Qt::RoundCap,
                  Qt::MiterJoin);
    chev_pen.setCosmetic(true);
    painter->setPen(chev_pen);
    painter->drawPolyline(red_chev, 3);
    if (selected) {
      const double hr = interaction_config_.line_endpoint_handle_radius_px *
                        std::clamp(inv_zoom, 0.7, 1.3);
      QPen h_pen(TokenColor(theme_config_.reference), 1.6);
      h_pen.setCosmetic(true);
      painter->setPen(h_pen);
      painter->setBrush(Qt::white);
      painter->drawEllipse(QPointF(free_end.x, free_end.y), hr, hr);
    }
  }
  if (!canvas_model_.healing_pairs().empty()) {
    active_healing_id_ = canvas_model_.healing_pairs().front().id;
  }
}

void CanvasWidget::DrawLayer3BlocksAndAnnotations(QPainter* painter,
                                                  const localroute::Rect& vp) {
  const auto& view = ActiveView();
  const bool high_detail = zoom_ >= 0.35;
  const bool mid_detail = zoom_ >= 0.15 && zoom_ < 0.35;
  const bool low_detail = zoom_ < 0.15;
  const bool crisp_1px = std::abs(zoom_ - 1.0) < 1e-4 &&
                         devicePixelRatioF() <= 1.01;
  const double inv_zoom = 1.0 / std::max(zoom_, 0.05);

  const std::vector<localroute::Id> raw_vis_ids = view.QueryBlocks(vp);
  std::vector<std::pair<std::uint64_t, localroute::Id>> sort_keys;
  sort_keys.reserve(raw_vis_ids.size());
  for (localroute::Id id : raw_vis_ids) {
    const CanvasBlockState* s = canvas_model_.FindBlock(id);
    sort_keys.emplace_back(s ? s->z_order : 0, id);
  }
  std::stable_sort(sort_keys.begin(), sort_keys.end());
  std::vector<localroute::Id> vis_ids;
  vis_ids.reserve(sort_keys.size());
  for (const auto& kv : sort_keys) vis_ids.push_back(kv.second);
  visible_block_count_ = vis_ids.size();

  const double border_width =
      std::max(theme_config_.block_border_world_px, inv_zoom);
  const QBrush block_brush(TokenColor(theme_config_.block_fill));
  const QBrush obs_brush(QColor(255, 243, 232));
  const QBrush low_block_brush(QColor(186, 200, 218));
  const QFont default_body_font(QStringLiteral("Arial"), 10);
  const QFont default_name_font(QStringLiteral("Arial"), 9);
  const QFontMetricsF default_name_fm(default_name_font);
  const QFont sample_badge_font(QStringLiteral("Arial"), 7);
  const QFont diag_badge_font(QStringLiteral("Arial"), 7, QFont::Bold);
  const QFont comment_badge_font(QStringLiteral("Consolas"), 8, QFont::Bold);
  const double chev_scale = 1.0 / std::clamp(zoom_, 0.65, 1.0);
  const double chev_len = 5.5 * chev_scale;
  const double chev_half_w = 5.5 * chev_scale;

  QPen port_chev_pen(TokenColor(theme_config_.block_border),
                     std::max(1.3, 2.2 * zoom_), Qt::SolidLine, Qt::RoundCap,
                     Qt::MiterJoin);
  port_chev_pen.setMiterLimit(4.0);
  port_chev_pen.setCosmetic(true);
  QPen hot_chev_pen(QColor(0, 158, 96), std::max(1.8, 2.8 * zoom_),
                    Qt::SolidLine, Qt::RoundCap, Qt::MiterJoin);
  hot_chev_pen.setMiterLimit(4.0);
  hot_chev_pen.setCosmetic(true);

  if (low_detail) {
    painter->setRenderHint(QPainter::Antialiasing, false);
    QVector<QRectF> run_rects;
    run_rects.reserve(static_cast<int>(vis_ids.size()));
    bool run_selected = false;
    painter->setPen(Qt::NoPen);
    for (localroute::Id id : vis_ids) {
      const auto& b = view.block(id);
      const QRectF r(b.rect.l, b.rect.t, b.rect.r - b.rect.l,
                     b.rect.b - b.rect.t);
      const bool selected = selected_blocks_.count(id) != 0;
      if (!run_rects.isEmpty() && selected != run_selected) {
        painter->setBrush(run_selected
                              ? QBrush(TokenColor(theme_config_.selection))
                              : low_block_brush);
        painter->drawRects(run_rects);
        run_rects.clear();
      }
      run_selected = selected;
      run_rects.append(r);
    }
    if (!run_rects.isEmpty()) {
      painter->setBrush(run_selected
                            ? QBrush(TokenColor(theme_config_.selection))
                            : low_block_brush);
      painter->drawRects(run_rects);
    }
    return;
  }

  for (localroute::Id id : vis_ids) {
    painter->save();
    const localroute::Block& block = view.block(id);
    const CanvasBlockState* visual = canvas_model_.FindBlock(id);
    if (!sample_time_filter_.empty() && visual &&
        !visual->sample_time.empty() &&
        sample_time_filter_.count(visual->sample_time) == 0) {
      painter->setOpacity(0.28);
    }
    const BlockShape shape =
        visual ? visual->shape : BlockShape::kStandardRect;
    const bool selected = selected_blocks_.count(id) != 0;
    const bool hovered = (id == hover_name_revealed_block_id_);
    const bool is_obstacle = block.pins.empty();
    const QRectF rect(block.rect.l, block.rect.t, block.rect.r - block.rect.l,
                      block.rect.b - block.rect.t);

    QColor fg = visual && visual->foreground_color != 0
                    ? TokenColor(visual->foreground_color)
                    : (is_obstacle ? QColor(180, 95, 40)
                                   : TokenColor(theme_config_.block_border));
    if (compilation_visual_preview_enabled_ && physical_domains_color_enabled_ &&
        visual && visual->domain != PhysicalDomain::kNone) {
      fg = DomainColor(visual->domain, true, theme_config_);
    }
    QPen border_pen(fg, border_width);
    border_pen.setJoinStyle(Qt::MiterJoin);
    const QBrush fill_brush =
        visual && visual->fill_color != 0
            ? QBrush(TokenColor(visual->fill_color))
            : (is_obstacle ? obs_brush : block_brush);

    if (mid_detail) {
      painter->setRenderHint(QPainter::Antialiasing, false);
      painter->setPen(border_pen);
      painter->setBrush(fill_brush);
      DrawOrientedBlockShape(painter, shape, rect, visual, false, theme_config_);
      painter->restore();
      continue;
    }

    // 1) Draw unconnected port '>' BEFORE block rectangle so the opaque block
    //    fill cleanly clips the inward half.
    const auto connected_it = connected_pins_by_block_.find(id);
    const std::vector<localroute::Id>* connected_pins =
        connected_it == connected_pins_by_block_.end()
            ? nullptr
            : &connected_it->second;
    const bool is_phys_block =
        visual && (visual->domain != PhysicalDomain::kNone ||
                   visual->kind == BlockKind::kPhysicalComponent);
    const bool physical_domain =
        compilation_visual_preview_enabled_ && is_phys_block;
    const bool multi_domain =
        physical_domain && physical_domains_color_enabled_ &&
        visual->domain != PhysicalDomain::kNone &&
        visual->secondary_domain != PhysicalDomain::kNone &&
        visual->secondary_domain != visual->domain;

    painter->setRenderHint(QPainter::Antialiasing, true);
    for (const localroute::Pin& pin : block.pins) {
      const bool connected =
          connected_pins &&
          std::find(connected_pins->begin(), connected_pins->end(), pin.id) !=
              connected_pins->end();
      if (connected &&
          !(is_phys_block && !physical_domains_color_enabled_)) {
        continue;
      }
      const localroute::Point point = PinPos(block, pin.id);
      const bool hot =
          (hover_pin_.valid && hover_pin_.block_id == id &&
           hover_pin_.pin_id == pin.id) ||
          ((drag_kind_ == DragKind::kWiring || click_connect_active_) &&
           wire_src_.block_id == id && wire_src_.pin_id == pin.id);
      if (is_phys_block &&
          (compilation_visual_preview_enabled_ ||
           !physical_domains_color_enabled_)) {
        const double half = 3.2 * chev_scale;
        const auto ps_it = visual->physical_signal_pins.find(pin.id);
        const bool is_phys_sig =
            ps_it != visual->physical_signal_pins.end() && ps_it->second;
        const PhysicalDomain pin_dom =
            (multi_domain && pin.x > 0.5) ? visual->secondary_domain
                                          : visual->domain;
        QPen physical_pen(
            DomainColor(pin_dom, physical_domains_color_enabled_, theme_config_),
            std::max(1.2, 1.6 * zoom_));
        physical_pen.setCosmetic(true);
        painter->setPen(physical_pen);
        painter->setBrush(fill_brush);
        if (is_phys_sig) {
          const PinSide side = ClassifyPinSide(pin);
          const localroute::Point outward = PinOutwardNormal(side);
          const double tx = -outward.y;
          const double ty = outward.x;
          const QPolygonF tri({
              QPointF(point.x + tx * half, point.y + ty * half),
              QPointF(point.x + outward.x * half * 1.35,
                      point.y + outward.y * half * 1.35),
              QPointF(point.x - tx * half, point.y - ty * half),
          });
          painter->drawPolygon(tri);
        } else if (!physical_domains_color_enabled_) {
          painter->drawEllipse(QPointF(point.x, point.y), half, half);
        } else {
          painter->setBrush(Qt::NoBrush);
          painter->drawRect(
              QRectF(point.x - half, point.y - half, 2.0 * half, 2.0 * half));
        }
        continue;
      }
      const PinSide side = ClassifyPinSide(pin);
      const localroute::Point outward = PinOutwardNormal(side);
      const double tx = -outward.y;
      const double ty = outward.x;
      const bool is_input = IsInputPinSide(side);
      QPointF chevron[3];
      if (is_input) {
        chevron[0] =
            QPointF(point.x + outward.x * chev_len + tx * chev_half_w,
                    point.y + outward.y * chev_len + ty * chev_half_w);
        chevron[1] = QPointF(point.x, point.y);
        chevron[2] =
            QPointF(point.x + outward.x * chev_len - tx * chev_half_w,
                    point.y + outward.y * chev_len - ty * chev_half_w);
      } else {
        chevron[0] =
            QPointF(point.x + tx * chev_half_w, point.y + ty * chev_half_w);
        chevron[1] = QPointF(point.x + outward.x * chev_len,
                             point.y + outward.y * chev_len);
        chevron[2] =
            QPointF(point.x - tx * chev_half_w, point.y - ty * chev_half_w);
      }
      painter->setBrush(Qt::NoBrush);
      painter->setPen(hot ? hot_chev_pen : port_chev_pen);
      painter->drawPolyline(chevron, 3);
    }

    // 2) Subtle modern light-theme drop shadow (2-pass soft spread, LOD & theme gated).
    if (modern_theme_enabled_ && zoom_ >= theme_config_.shadow_lod_min_zoom &&
        visual && visual->shadow_enabled && shape != BlockShape::kNarrowBar) {
      painter->setPen(Qt::NoPen);
      const int base_alpha = visual->show_shadow_accent ? 36 : 16;
      painter->setBrush(QColor(0, 0, 0, base_alpha));
      DrawOrientedBlockShape(painter, shape, rect.translated(2.0, 3.0), visual,
                             false, theme_config_);
      painter->setBrush(QColor(0, 0, 0, base_alpha + 10));
      DrawOrientedBlockShape(painter, shape, rect.translated(1.0, 1.5), visual,
                             false, theme_config_);
    }

    // 3) Block body & border (crisp 1px at zoom=1.0 for rect shapes).
    const bool round_shape =
        shape == BlockShape::kPill || shape == BlockShape::kGainTriangle ||
        shape == BlockShape::kSumCircle ||
        (visual && (visual->quarter_turns % 4) != 0);
    painter->setRenderHint(QPainter::Antialiasing,
                           round_shape || !crisp_1px);
    if (multi_domain) {
      painter->setPen(Qt::NoPen);
      painter->setBrush(fill_brush);
      DrawOrientedBlockShape(painter, shape, rect, visual, crisp_1px,
                             theme_config_);
      const double mid_x = rect.center().x();
      painter->save();
      painter->setClipRect(QRectF(rect.left() - 2.0, rect.top() - 2.0,
                                  mid_x - rect.left() + 2.0,
                                  rect.height() + 4.0));
      QPen left_pen(DomainColor(visual->domain, true, theme_config_),
                    border_width);
      left_pen.setJoinStyle(Qt::MiterJoin);
      painter->setPen(left_pen);
      painter->setBrush(Qt::NoBrush);
      DrawOrientedBlockShape(painter, shape, rect, visual, crisp_1px,
                             theme_config_);
      painter->restore();

      painter->save();
      painter->setClipRect(QRectF(mid_x, rect.top() - 2.0,
                                  rect.right() - mid_x + 2.0,
                                  rect.height() + 4.0));
      QPen right_pen(
          DomainColor(visual->secondary_domain, true, theme_config_),
          border_width);
      right_pen.setJoinStyle(Qt::MiterJoin);
      painter->setPen(right_pen);
      painter->setBrush(Qt::NoBrush);
      DrawOrientedBlockShape(painter, shape, rect, visual, crisp_1px,
                             theme_config_);
      painter->restore();
    } else {
      painter->setPen(border_pen);
      painter->setBrush(fill_brush);
      DrawOrientedBlockShape(painter, shape, rect, visual, crisp_1px,
                             theme_config_);
    }

    // 4) Shape-specific inner graphics & labels (LOD guarded).
    painter->setRenderHint(QPainter::Antialiasing, true);
    QFont body_font(
        visual && !visual->font_family.empty()
            ? QString::fromUtf8(visual->font_family.c_str())
            : QStringLiteral("Arial"),
        visual && visual->font_size > 0 ? visual->font_size : 10);
    painter->setFont(body_font);
    const bool text_visible =
        zoom_ * body_font.pointSizeF() >= theme_config_.text_lod_screen_px;

    if (visual && text_visible) {
      painter->setPen(fg);
      if (shape == BlockShape::kPill) {
        const QString port_num =
            visual->main_parameter.empty()
                ? QStringLiteral("1")
                : QString::fromUtf8(visual->main_parameter.c_str());
        painter->drawText(rect, Qt::AlignCenter, port_num);
      } else if (shape == BlockShape::kGainTriangle) {
        QRectF text_rect = rect;
        const int turns = (visual->quarter_turns % 4 + 4) % 4;
        if (turns == 0 && !visual->flipped) {
          text_rect = QRectF(rect.left() + rect.width() * 0.08, rect.top(),
                             rect.width() * 0.56, rect.height());
        } else if (turns == 2 || (turns == 0 && visual->flipped)) {
          text_rect = QRectF(rect.left() + rect.width() * 0.36, rect.top(),
                             rect.width() * 0.56, rect.height());
        }
        QString param;
        if (visual->main_parameter.empty()) {
          param = QStringLiteral("K");
        } else {
          param = canvas::render::FormatBlockFaceParameter(
              *visual, body_font, std::max(0.0, text_rect.width() - 4.0));
        }
        painter->drawText(text_rect, Qt::AlignCenter, param);
      } else if (shape == BlockShape::kSumCircle || shape == BlockShape::kSumRect) {
        std::string signs = visual->main_parameter;
        std::string filtered;
        for (char ch : signs) {
          if (ch == '+' || ch == '-') filtered.push_back(ch);
        }
        std::vector<const localroute::Pin*> input_pins;
        for (const localroute::Pin& p : block.pins) {
          if (IsInputPinSide(ClassifyPinSide(p))) input_pins.push_back(&p);
        }
        for (std::size_t idx = 0; idx < input_pins.size(); ++idx) {
          const localroute::Point pp = PinPos(block, input_pins[idx]->id);
          const localroute::Point n =
              PinOutwardNormal(ClassifyPinSide(*input_pins[idx]));
          const QChar ch =
              idx < filtered.size() ? QChar(filtered[idx]) : QChar('+');
          const double inset = 9.0;
          const QPointF sp(pp.x - n.x * inset, pp.y - n.y * inset);
          painter->drawText(QRectF(sp.x() - 7.0, sp.y() - 7.0, 14.0, 14.0),
                            Qt::AlignCenter, QString(ch));
        }
      } else if (shape == BlockShape::kGoto || shape == BlockShape::kFrom) {
        const QString raw_tag = QString::fromUtf8(
            visual->tag.empty() ? visual->main_parameter.c_str()
                                : visual->tag.c_str());
        const QString bracketed = QString("[%1]").arg(raw_tag);
        const QFontMetricsF fm(body_font);
        const double avail_w = std::max(0.0, rect.width() - 8.0);
        const QString drawn_tag =
            (fm.horizontalAdvance(bracketed) > avail_w &&
             !visual->overflow_placeholder.empty())
                ? QString::fromUtf8(visual->overflow_placeholder.data(),
                                    static_cast<int>(
                                        visual->overflow_placeholder.size()))
                : bracketed;
        painter->drawText(rect.adjusted(4, 2, -4, -2), Qt::AlignCenter,
                          drawn_tag);
      } else if (shape == BlockShape::kInBusElement ||
                 shape == BlockShape::kOutBusElement) {
        QString port_part = QStringLiteral("Bus");
        QString elem_part = QStringLiteral("sig");
        if (!visual->port_labels.empty()) {
          port_part = QString::fromUtf8(visual->port_labels.front().port_name.c_str());
          elem_part =
              QString::fromUtf8(visual->port_labels.front().element_name.c_str());
        } else if (!visual->main_parameter.empty()) {
          const QString full =
              QString::fromUtf8(visual->main_parameter.c_str());
          const int dot = full.indexOf('.');
          if (dot > 0) {
            port_part = full.left(dot);
            elem_part = full.mid(dot + 1);
          } else {
            elem_part = full;
          }
        }
        const QString text = visual->bus_compact_notation
                                 ? elem_part
                                 : QString("%1.%2").arg(port_part, elem_part);
        const QRectF text_rect =
            shape == BlockShape::kInBusElement
                ? rect.adjusted(9.0, 2.0, -4.0, -2.0)
                : rect.adjusted(4.0, 2.0, -9.0, -2.0);
        const QString elided =
            QFontMetricsF(body_font).elidedText(text, Qt::ElideRight,
                                                text_rect.width());
        painter->drawText(text_rect, Qt::AlignCenter, elided);
      } else if (shape == BlockShape::kSubsystem ||
                 shape == BlockShape::kModelReference) {
        // Inward port labels along all 4 sides with elision.
        QFont pf = body_font;
        pf.setPointSize(std::max(7, body_font.pointSize() - 1));
        painter->setFont(pf);
        const QFontMetricsF fm(pf);
        for (const localroute::Pin& pin : block.pins) {
          const localroute::Point point = PinPos(block, pin.id);
          const PinSide side = ClassifyPinSide(pin);
          QString label;
          const auto label_it = std::find_if(
              visual->port_labels.begin(), visual->port_labels.end(),
              [&](const PortElementLabel& v) { return v.pin_id == pin.id; });
          if (label_it != visual->port_labels.end() &&
              !label_it->port_name.empty()) {
            label = QString::fromUtf8(label_it->port_name.c_str());
          } else {
            label = side == PinSide::kLeft || side == PinSide::kTop
                        ? QString("In%1").arg(pin.id % 100 + 1)
                        : QString("Out%1").arg(pin.id % 100 + 1);
          }
          const QString elided =
              fm.elidedText(label, Qt::ElideRight, std::max(14.0, rect.width() * 0.42));
          if (side == PinSide::kLeft) {
            painter->drawText(QRectF(point.x + 4.0, point.y - 7.0,
                                     rect.width() * 0.44, 14.0),
                              Qt::AlignLeft | Qt::AlignVCenter, elided);
          } else if (side == PinSide::kRight) {
            painter->drawText(QRectF(point.x - rect.width() * 0.44 - 4.0,
                                     point.y - 7.0, rect.width() * 0.44, 14.0),
                              Qt::AlignRight | Qt::AlignVCenter, elided);
          } else if (side == PinSide::kTop) {
            painter->drawText(QRectF(point.x - 18.0, point.y + 3.0, 36.0, 14.0),
                              Qt::AlignHCenter | Qt::AlignTop, elided);
          } else {
            painter->drawText(QRectF(point.x - 18.0, point.y - 16.0, 36.0, 14.0),
                              Qt::AlignHCenter | Qt::AlignBottom, elided);
          }
        }
        painter->setFont(body_font);
      } else if (shape == BlockShape::kStandardRect &&
                 !visual->main_parameter.empty()) {
        const QString text = canvas::render::FormatBlockFaceParameter(
            *visual, body_font, std::max(0.0, rect.width() - 8.0));
        painter->drawText(rect.adjusted(4.0, 2.0, -4.0, -2.0), Qt::AlignCenter,
                          text);
      }
    }

    // 5) Subsystem Content Preview (7 suppression rules + offscreen HiDPI QPixmap cache).
    if (visual &&
        canvas::core::ShouldRenderContentPreview(
            *visual, rect.width(), rect.height(), zoom_,
            static_cast<int>(navigation_stack_.size()), modern_theme_enabled_,
            theme_config_)) {
      const double dpr = std::max(1.0, devicePixelRatioF());
      auto preview_it = content_preview_cache_.find(id);
      if (preview_it == content_preview_cache_.end() ||
          std::abs(preview_it->second.dpr - dpr) > 1e-3 ||
          preview_it->second.version != content_preview_version_) {
        ContentPreviewEntry entry{
            BuildContentPreviewPixmap(*visual, dpr, theme_config_), dpr,
            content_preview_version_};
        preview_it =
            content_preview_cache_.insert_or_assign(id, std::move(entry)).first;
      }
      const double inset = theme_config_.content_preview_inset_px;
      const QRectF preview_rect =
          rect.adjusted(inset + 14.0, inset + 4.0, -(inset + 14.0), -inset - 4.0);
      if (preview_rect.width() > 6.0 && preview_rect.height() > 6.0) {
        painter->save();
        painter->setClipRect(preview_rect);
        painter->setOpacity(0.75);
        painter->drawPixmap(preview_rect, preview_it->second.pixmap,
                            QRectF(preview_it->second.pixmap.rect()));
        painter->restore();
      }
    }

    // 5b) Subsystem 4-mode Port Labels inside block edges.
    if (shape == BlockShape::kSubsystem &&
        (!visual || visual->port_label_mode != PortLabelMode::kNone) &&
        zoom_ >= 0.35) {
      const PortLabelMode pl_mode =
          visual ? visual->port_label_mode : PortLabelMode::kFromPortIcon;
      QFont port_lbl_font = painter->font();
      port_lbl_font.setPointSize(8);
      painter->setFont(port_lbl_font);
      painter->setPen(QColor(51, 65, 85));
      int in_ord = 0;
      int out_ord = 0;
      for (const localroute::Pin& p : block.pins) {
        const bool is_in = IsInputPinSide(ClassifyPinSide(p));
        const int ord = is_in ? ++in_ord : ++out_ord;
        QString pl_text;
        const canvas::core::PortElementLabel* custom_lbl = nullptr;
        if (visual) {
          for (const auto& entry : visual->port_labels) {
            if (entry.pin_id == p.id) {
              custom_lbl = &entry;
              break;
            }
          }
        }
        if (pl_mode == PortLabelMode::kSignalName) {
          for (localroute::Id cid : view.adjacent_conns(id)) {
            const auto cit = view.all_conns().find(cid);
            if (cit == view.all_conns().end()) continue;
            if ((cit->second.src == id && cit->second.sp == p.id) ||
                (cit->second.dst == id && cit->second.dp == p.id)) {
              if (const CanvasSignalState* sig = canvas_model_.FindSignal(cid);
                  sig && !sig->name.empty()) {
                pl_text = QString::fromUtf8(sig->name.c_str());
              }
              break;
            }
          }
        }
        if (pl_text.isEmpty() && custom_lbl) {
          if (pl_mode == PortLabelMode::kFromPortBlockName &&
              !custom_lbl->port_name.empty()) {
            pl_text = QString::fromUtf8(custom_lbl->port_name.c_str());
          } else if (!custom_lbl->element_name.empty()) {
            pl_text = QString::fromUtf8(custom_lbl->element_name.c_str());
          } else if (!custom_lbl->port_name.empty()) {
            pl_text = QString::fromUtf8(custom_lbl->port_name.c_str());
          }
        }
        if (pl_text.isEmpty()) {
          if (pl_mode == PortLabelMode::kFromPortIcon) {
            pl_text = QString::number(ord);
          } else {
            pl_text = QString("%1%2").arg(is_in ? "In" : "Out").arg(ord);
          }
        }
        const localroute::Point pp = PinPos(block, p.id);
        if (p.dirs & localroute::kLeft) {
          painter->drawText(QRectF(rect.left() + 4.0, pp.y - 8.0,
                                   std::max(16.0, rect.width() * 0.45), 16.0),
                            Qt::AlignLeft | Qt::AlignVCenter, pl_text);
        } else if (p.dirs & localroute::kRight) {
          painter->drawText(
              QRectF(rect.right() - std::max(16.0, rect.width() * 0.45) - 4.0,
                     pp.y - 8.0, std::max(16.0, rect.width() * 0.45), 16.0),
              Qt::AlignRight | Qt::AlignVCenter, pl_text);
        } else if (p.dirs & localroute::kUp) {
          painter->drawText(QRectF(pp.x - 24.0, rect.top() + 3.0, 48.0, 14.0),
                            Qt::AlignCenter, pl_text);
        } else {
          painter->drawText(
              QRectF(pp.x - 24.0, rect.bottom() - 17.0, 48.0, 14.0),
              Qt::AlignCenter, pl_text);
        }
      }
    }

    // 6) Commented Out / Commented Through veil + /* */ badge.
    if (visual && (visual->commented_out || visual->commented_through)) {
      painter->fillRect(rect, TokenColor(theme_config_.comment_veil));
      if (visual->commented_through) {
        QPen through_pen(TokenColor(theme_config_.comment_through_line),
                         std::max(1.2, 1.5 * inv_zoom), Qt::DashLine);
        painter->setPen(through_pen);
        painter->drawLine(QPointF(rect.left(), rect.center().y()),
                          QPointF(rect.right(), rect.center().y()));
      }
      painter->setFont(comment_badge_font);
      painter->setPen(QColor(51, 65, 85));
      painter->drawText(
          QRectF(rect.left() + 2.0, rect.top() + 1.0, 28.0,
                 theme_config_.comment_badge_px),
          Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("/* */"));
    }

    // 7) Auto-Hide Block Name (HideAutomaticName lifecycle, 4-side support).
    if (canvas_model_.BlockShouldShowName(id, hovered, selected) &&
        zoom_ * 11.0 >= theme_config_.text_lod_screen_px) {
      const bool custom_font = visual && !visual->font_family.empty();
      if (custom_font) {
        QFont nf = body_font;
        nf.setPointSize(9);
        painter->setFont(nf);
      } else {
        painter->setFont(default_name_font);
      }
      painter->setPen(TokenColor(theme_config_.block_border));
      const QString name_text = QString::fromUtf8(visual->name.c_str());
      const double adv =
          custom_font ? QFontMetricsF(painter->font()).horizontalAdvance(name_text)
                      : default_name_fm.horizontalAdvance(name_text);
      const double fh =
          custom_font ? QFontMetricsF(painter->font()).height()
                      : default_name_fm.height();
      const double tw = std::max(12.0, adv) + 8.0;
      const double th = std::max(12.0, fh) + 4.0;
      const double cx = rect.center().x();
      const double cy = rect.center().y();
      QRectF name_rect;
      int align = Qt::AlignCenter;
      switch (visual->name_placement) {
        case NamePlacement::kAbove:
          name_rect = QRectF(cx - tw * 0.5, rect.top() - th - 2.0, tw, th);
          break;
        case NamePlacement::kBelow:
          name_rect = QRectF(cx - tw * 0.5, rect.bottom() + 2.0, tw, th);
          break;
        case NamePlacement::kLeft:
          name_rect = QRectF(rect.left() - tw - 4.0, cy - th * 0.5, tw, th);
          align = Qt::AlignRight | Qt::AlignVCenter;
          break;
        case NamePlacement::kRight:
          name_rect = QRectF(rect.right() + 4.0, cy - th * 0.5, tw, th);
          align = Qt::AlignLeft | Qt::AlignVCenter;
          break;
      }
      painter->drawText(name_rect, align, name_text);
    }

    // 8) Block Sample Time / Edit-Time Diagnostics badges.
    if (visual && compilation_visual_preview_enabled_ &&
        sample_time_text_preview_enabled_ && !visual->sample_time.empty()) {
      const QRectF badge(rect.right() - 26.0, rect.top() - 12.0, 26.0, 11.0);
      painter->setPen(Qt::NoPen);
      painter->setBrush(
          SampleTimeBadgeColor(visual->sample_time, theme_config_));
      painter->drawRoundedRect(badge, 2.0, 2.0);
      painter->setPen(Qt::white);
      painter->setFont(sample_badge_font);
      painter->drawText(badge, Qt::AlignCenter,
                        QString::fromUtf8(visual->sample_time.c_str()));
    }
    const bool preview_warning =
        compilation_visual_preview_enabled_ && (id % 13 == 0);
    const bool has_diag_err = visual && visual->edit_time_error;
    const bool has_diag_warn =
        (visual && visual->edit_time_warning) || preview_warning;
    if (edit_time_diagnostics_enabled_ &&
        !(visual && visual->edit_time_suppressed) &&
        (has_diag_err || has_diag_warn)) {
      const QColor badge_color =
          has_diag_err ? TokenColor(theme_config_.edit_time_error)
                       : TokenColor(theme_config_.edit_time_warning);
      // Subtle highlight outline around violating block
      painter->setPen(QPen(badge_color, 1.8 * inv_zoom));
      painter->setBrush(Qt::NoBrush);
      painter->drawRect(rect.adjusted(-1.5, -1.5, 1.5, 1.5));

      const QRectF icon_r(rect.right() - 12.0, rect.top() + 2.0, 11.0, 11.0);
      painter->setPen(Qt::NoPen);
      painter->setBrush(badge_color);
      if (has_diag_err) {
        painter->drawEllipse(icon_r);
      } else {
        const QPointF tri[] = {
            QPointF(icon_r.center().x(), icon_r.top()),
            QPointF(icon_r.right(), icon_r.bottom()),
            QPointF(icon_r.left(), icon_r.bottom())};
        painter->drawPolygon(tri, 3);
      }
      painter->setPen(Qt::white);
      painter->setFont(diag_badge_font);
      painter->drawText(icon_r, Qt::AlignCenter, QStringLiteral("!"));
      badge_hit_rects_.push_back(
          {BadgeHitRect::Kind::kEditTime, id,
           QRectF(WorldToScreen(icon_r.topLeft()),
                  WorldToScreen(icon_r.bottomRight()))
               .normalized()});
    }

    // 9) Hot connected pin dot on hover / active wiring.
    for (const localroute::Pin& pin : block.pins) {
      const bool connected =
          connected_pins &&
          std::find(connected_pins->begin(), connected_pins->end(), pin.id) !=
              connected_pins->end();
      if (!connected) continue;
      const bool hot =
          (hover_pin_.valid && hover_pin_.block_id == id &&
           hover_pin_.pin_id == pin.id) ||
          ((drag_kind_ == DragKind::kWiring || click_connect_active_) &&
           wire_src_.block_id == id && wire_src_.pin_id == pin.id);
      if (hot) {
        const localroute::Point point = PinPos(block, pin.id);
        painter->setPen(QPen(Qt::white, 1.4 * inv_zoom));
        painter->setBrush(QColor(0, 158, 96));
        const double radius = 4.2 * chev_scale;
        painter->drawEllipse(QPointF(point.x, point.y), radius, radius);
      }
    }
    painter->restore();
  }

  // Non-Area Annotations (Markup / Note / Image), viewport-culled & sorted by
  // z_order.
  std::vector<const CanvasAnnotation*> annotations;
  for (const CanvasAnnotation& a : canvas_model_.annotations()) {
    if (a.kind != CanvasAnnotationKind::kArea && a.rect.Intersects(vp)) {
      annotations.push_back(&a);
    }
  }
  std::stable_sort(annotations.begin(), annotations.end(),
                   [](const CanvasAnnotation* a, const CanvasAnnotation* b) {
                     return a->z_order < b->z_order;
                   });
  for (const CanvasAnnotation* annotation : annotations) {
    // Annotation leader connectors following target block / area centers.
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
      const double ax = std::clamp(target_pt.x, annotation->rect.l,
                                   annotation->rect.r);
      const double ay = std::clamp(target_pt.y, annotation->rect.t,
                                   annotation->rect.b);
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
        painter->setClipRect(QRectF(0.0, 0.0, text_rect.width(),
                                    text_rect.height()));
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
      painter->setPen(QPen(QColor(140, 148, 158), std::max(1.0, inv_zoom),
                           Qt::DashLine));
      painter->setBrush(QColor(245, 247, 250));
      painter->drawRect(r);
      painter->setPen(QColor(100, 109, 120));
      painter->drawText(r, Qt::AlignCenter, display_text);
    }
    painter->restore();
  }
}

void CanvasWidget::DrawLayer4Previews(QPainter* painter) {
  const double inv_zoom = 1.0 / std::max(zoom_, 0.05);
  const auto& all_blocks = ActiveView().all_blocks();

  // Smart Guides (edge/centerline & equal-spacing guides).
  if (!active_guides_.empty()) {
    painter->setRenderHint(QPainter::Antialiasing, false);
    QPen guide_pen(TokenColor(theme_config_.smart_guide),
                   theme_config_.smart_guide_width_px, Qt::DashLine);
    guide_pen.setCosmetic(true);
    painter->setPen(guide_pen);
    for (const SmartGuideLine& g : active_guides_) {
      if (g.is_vertical) {
        painter->drawLine(QPointF(g.coord, g.span0), QPointF(g.coord, g.span1));
      } else {
        painter->drawLine(QPointF(g.span0, g.coord), QPointF(g.span1, g.coord));
      }
      if (g.is_equal_spacing) {
        const double tick = 4.0 * inv_zoom;
        if (g.is_vertical) {
          painter->drawLine(QPointF(g.coord - tick, g.span0),
                            QPointF(g.coord + tick, g.span0));
          painter->drawLine(QPointF(g.coord - tick, g.span1),
                            QPointF(g.coord + tick, g.span1));
        } else {
          painter->drawLine(QPointF(g.span0, g.coord - tick),
                            QPointF(g.span0, g.coord + tick));
          painter->drawLine(QPointF(g.span1, g.coord - tick),
                            QPointF(g.span1, g.coord + tick));
        }
      }
    }
  }

  // Compatible port blue '>' indicators during click-to-connect OR when a
  // single signal wire is selected (Branch Gesture #4).
  std::vector<PinHit> active_compat_targets;
  PinHit active_compat_src;
  if (click_connect_active_) {
    active_compat_targets = compatible_port_targets_;
    active_compat_src = click_connect_src_;
  } else if (highlighted_conns_.size() == 1 && drag_kind_ == DragKind::kNone) {
    const auto& all_conns = ActiveView().all_conns();
    const auto cit = all_conns.find(*highlighted_conns_.begin());
    if (cit != all_conns.end() && all_blocks.count(cit->second.src)) {
      active_compat_src = {
          true, cit->second.src, cit->second.sp,
          PinPos(all_blocks.at(cit->second.src), cit->second.sp)};
      active_compat_targets = CollectCompatiblePortTargets(active_compat_src);
    }
  }
  if (!active_compat_targets.empty()) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    QPen compat_pen(TokenColor(theme_config_.reference), 2.2, Qt::SolidLine,
                    Qt::RoundCap, Qt::MiterJoin);
    compat_pen.setCosmetic(true);
    painter->setPen(compat_pen);
    painter->setBrush(Qt::NoBrush);
    const double cs = 6.0 * inv_zoom;
    for (const PinHit& hit : active_compat_targets) {
      const auto bit = all_blocks.find(hit.block_id);
      if (bit == all_blocks.end()) continue;
      for (const localroute::Pin& p : bit->second.pins) {
        if (p.id != hit.pin_id) continue;
        const PinSide side = ClassifyPinSide(p);
        const localroute::Point out = PinOutwardNormal(side);
        const double tx = -out.y;
        const double ty = out.x;
        const bool is_in = IsInputPinSide(side);
        QPointF chev[3];
        if (is_in) {
          chev[0] = QPointF(hit.world_pos.x + out.x * cs + tx * cs,
                            hit.world_pos.y + out.y * cs + ty * cs);
          chev[1] = QPointF(hit.world_pos.x, hit.world_pos.y);
          chev[2] = QPointF(hit.world_pos.x + out.x * cs - tx * cs,
                            hit.world_pos.y + out.y * cs - ty * cs);
        } else {
          chev[0] = QPointF(hit.world_pos.x + tx * cs, hit.world_pos.y + ty * cs);
          chev[1] = QPointF(hit.world_pos.x + out.x * cs,
                            hit.world_pos.y + out.y * cs);
          chev[2] = QPointF(hit.world_pos.x - tx * cs, hit.world_pos.y - ty * cs);
        }
        painter->drawPolyline(chev, 3);
      }
    }
    if (click_connect_active_ && hover_pin_.valid &&
        ArePinsCompatible(active_compat_src, hover_pin_)) {
      QPen prev_pen(TokenColor(theme_config_.port_preview), 2.0, Qt::SolidLine);
      prev_pen.setCosmetic(true);
      painter->setPen(prev_pen);
      const QPointF p0(active_compat_src.world_pos.x,
                       active_compat_src.world_pos.y);
      const QPointF p1(hover_pin_.world_pos.x, hover_pin_.world_pos.y);
      const QPointF mid((p0.x() + p1.x()) * 0.5, p0.y());
      const QPointF mid2((p0.x() + p1.x()) * 0.5, p1.y());
      painter->drawLine(p0, mid);
      painter->drawLine(mid, mid2);
      painter->drawLine(mid2, p1);
    }
  }

  // Interactive drag wiring / endpoint reattach preview.
  if (drag_kind_ == DragKind::kWiring ||
      drag_kind_ == DragKind::kReattachEndpoint) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    const bool compat_ok =
        !hover_pin_.valid || ArePinsCompatible(wire_src_, hover_pin_);
    QColor col = hover_pin_.valid
                     ? (compat_ok ? QColor(0, 168, 107)
                                  : TokenColor(theme_config_.dangling_signal))
                     : TokenColor(theme_config_.port_preview);
    QPen wire_pen(col, 2.0,
                  compat_ok ? Qt::SolidLine : Qt::DashLine);
    wire_pen.setCosmetic(true);
    painter->setPen(wire_pen);
    const QPointF mid((drag_start_world_.x() + drag_current_world_.x()) * 0.5,
                      drag_start_world_.y());
    const QPointF mid2((drag_start_world_.x() + drag_current_world_.x()) * 0.5,
                       drag_current_world_.y());
    painter->drawLine(drag_start_world_, mid);
    painter->drawLine(mid, mid2);
    painter->drawLine(mid2, drag_current_world_);

    if (hover_branch_target_.valid) {
      painter->setPen(QPen(Qt::white, 1.5 * inv_zoom));
      painter->setBrush(TokenColor(theme_config_.reference));
      painter->drawEllipse(QPointF(hover_branch_target_.point.x,
                                   hover_branch_target_.point.y),
                           4.5 * inv_zoom, 4.5 * inv_zoom);
    }
  }

  // Near-block preconnect preview (light blue bridge).
  if (preconnect_preview_.active) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    QPen pre_pen(TokenColor(theme_config_.port_preview), 2.2, Qt::DashLine);
    pre_pen.setCosmetic(true);
    painter->setPen(pre_pen);
    painter->drawLine(
        QPointF(preconnect_preview_.p_moving.x, preconnect_preview_.p_moving.y),
        QPointF(preconnect_preview_.p_peer.x, preconnect_preview_.p_peer.y));
  }

  // Multi-input dynamic '+' block highlight + new port number preview.
  if (dynamic_plus_block_id_ != 0 && all_blocks.count(dynamic_plus_block_id_)) {
    const localroute::Rect& r = all_blocks.at(dynamic_plus_block_id_).rect;
    QPen dp_pen(TokenColor(theme_config_.reference), 2.2);
    dp_pen.setCosmetic(true);
    painter->setPen(dp_pen);
    painter->setBrush(QColor(51, 153, 255, 25));
    painter->drawRect(QRectF(r.l, r.t, r.r - r.l, r.b - r.t));
  }

  // Drag-and-drop ghost preview.
  if (has_drop_ghost_) {
    const double gw =
        drop_ghost_tmpl_.shape == BlockShape::kNarrowBar
            ? theme_config_.mux_bar_world_width_px
            : std::max(drop_ghost_tmpl_.width,
                       std::max(drop_ghost_tmpl_.top_pins,
                                drop_ghost_tmpl_.bottom_pins) *
                               24.0 +
                           20.0);
    const double gh = std::max(
        drop_ghost_tmpl_.height,
        std::max(drop_ghost_tmpl_.left_pins, drop_ghost_tmpl_.right_pins) *
                20.0 +
            16.0);
    const QRectF ghost(drop_ghost_world_.x() - gw * 0.5,
                       drop_ghost_world_.y() - gh * 0.5, gw, gh);
    QPen g_pen(TokenColor(theme_config_.reference), 1.6, Qt::DashLine);
    g_pen.setCosmetic(true);
    painter->setPen(g_pen);
    painter->setBrush(QColor(51, 153, 255, 36));
    painter->drawRoundedRect(ghost, 3.0, 3.0);
  }
}

void CanvasWidget::DrawLayer5ScreenOverlays(QPainter* painter) {
  const auto& view = ActiveView();
  const auto& all_blocks = view.all_blocks();
  const auto& routes = view.all_routes();

  painter->save();
  painter->resetTransform();
  painter->setRenderHint(QPainter::Antialiasing, true);

  auto screen_rect_for_block = [&](localroute::Id id) {
    const auto it = all_blocks.find(id);
    if (it == all_blocks.end()) return QRectF{};
    const QPointF tl = WorldToScreen(QPointF(it->second.rect.l, it->second.rect.t));
    const QPointF br = WorldToScreen(QPointF(it->second.rect.r, it->second.rect.b));
    return QRectF(tl, br).normalized();
  };

  // 1) Associated blocks highlight (Goto/From/BusElement sharing tag).
  if (selected_blocks_.size() == 1) {
    const localroute::Id sel = *selected_blocks_.begin();
    const CanvasBlockState* sel_vis = canvas_model_.FindBlock(sel);
    if (sel_vis && !sel_vis->tag.empty() &&
        (sel_vis->shape == BlockShape::kGoto ||
         sel_vis->shape == BlockShape::kFrom ||
         sel_vis->shape == BlockShape::kInBusElement ||
         sel_vis->shape == BlockShape::kOutBusElement)) {
      for (const auto& kv : canvas_model_.blocks()) {
        if (kv.first == sel || kv.second.tag != sel_vis->tag) continue;
        const QRectF sr = screen_rect_for_block(kv.first);
        if (sr.isEmpty()) continue;
        painter->setPen(QPen(TokenColor(theme_config_.associated_glow), 6.0));
        painter->setBrush(Qt::NoBrush);
        painter->drawRect(sr);
        painter->setPen(QPen(TokenColor(theme_config_.associated_element), 2.0));
        painter->drawRect(sr);
      }
    }
  }

  // 2) Preserve Alignment green block outlines & Breakpoint-hit upstream blocks.
  for (const auto& kv : preserve_align_blocks_) {
    const QRectF sr = screen_rect_for_block(kv.first);
    if (sr.isEmpty()) continue;
    painter->setPen(QPen(TokenColor(theme_config_.preserve_alignment), 2.5));
    painter->setBrush(Qt::NoBrush);
    painter->drawRect(sr.adjusted(-2.0, -2.0, 2.0, 2.0));
  }

  // 3) Selection glow + crisp blue outline + multi-select group bounding box.
  const QColor selection_color = TokenColor(theme_config_.selection);
  std::vector<localroute::Id> selected_ids(selected_blocks_.begin(),
                                           selected_blocks_.end());
  std::sort(selected_ids.begin(), selected_ids.end());
  QRectF selection_bounds;
  bool have_selection_bounds = false;
  for (localroute::Id id : selected_ids) {
    const QRectF block_rect = screen_rect_for_block(id);
    if (block_rect.isEmpty()) continue;
    selection_bounds =
        have_selection_bounds ? selection_bounds.united(block_rect) : block_rect;
    have_selection_bounds = true;
    painter->setPen(QPen(TokenColor(theme_config_.selection_glow),
                         theme_config_.selection_glow_px));
    painter->setBrush(Qt::NoBrush);
    painter->drawRect(block_rect.adjusted(-1.0, -1.0, 1.0, 1.0));
    painter->setPen(QPen(selection_color, theme_config_.selection_outline_px));
    painter->drawRect(block_rect);
  }
  if (selected_ids.size() > 1 && have_selection_bounds) {
    painter->setPen(QPen(selection_color, 1.0));
    painter->setBrush(Qt::NoBrush);
    painter->drawRect(selection_bounds.adjusted(
        -theme_config_.multi_box_outset_px, -theme_config_.multi_box_outset_px,
        theme_config_.multi_box_outset_px, theme_config_.multi_box_outset_px));
  }

  // 4) Reference Object blue corner brackets.
  const QRectF reference_rect = screen_rect_for_block(reference_block_id_);
  if (!reference_rect.isEmpty() &&
      selected_blocks_.count(reference_block_id_) != 0) {
    const QRectF r = reference_rect.adjusted(
        -theme_config_.reference_outset_px, -theme_config_.reference_outset_px,
        theme_config_.reference_outset_px, theme_config_.reference_outset_px);
    const double arm = theme_config_.reference_arm_px;
    painter->setPen(QPen(TokenColor(theme_config_.reference), 2.0,
                         Qt::SolidLine, Qt::SquareCap));
    painter->drawLine(r.topLeft(), r.topLeft() + QPointF(arm, 0.0));
    painter->drawLine(r.topLeft(), r.topLeft() + QPointF(0.0, arm));
    painter->drawLine(r.topRight(), r.topRight() + QPointF(-arm, 0.0));
    painter->drawLine(r.topRight(), r.topRight() + QPointF(0.0, arm));
    painter->drawLine(r.bottomLeft(), r.bottomLeft() + QPointF(arm, 0.0));
    painter->drawLine(r.bottomLeft(), r.bottomLeft() + QPointF(0.0, -arm));
    painter->drawLine(r.bottomRight(), r.bottomRight() + QPointF(-arm, 0.0));
    painter->drawLine(r.bottomRight(), r.bottomRight() + QPointF(0.0, -arm));
  }

  // 5) Keyboard Selection Mode ('M') blue dashed focus rectangle.
  if (selection_mode_ && focused_block_id_ != 0 &&
      all_blocks.count(focused_block_id_)) {
    const QRectF focus =
        screen_rect_for_block(focused_block_id_).adjusted(-3.0, -3.0, 3.0, 3.0);
    QPen focus_pen(TokenColor(theme_config_.reference),
                   theme_config_.focus_outline_px, Qt::DashLine);
    painter->setPen(focus_pen);
    painter->setBrush(Qt::NoBrush);
    painter->drawRect(focus);
  }

  // 6) Corner Resize Handles (ONLY on hovered block or single selection).
  if (!selection_mode_ && zoom_ >= theme_config_.icon_lod_zoom) {
    localroute::Id handle_block = 0;
    if (hover_block_id_ != 0 && all_blocks.count(hover_block_id_)) {
      handle_block = hover_block_id_;
    } else if (selected_blocks_.size() == 1 &&
               all_blocks.count(*selected_blocks_.begin())) {
      handle_block = *selected_blocks_.begin();
    }
    if (handle_block != 0) {
      const QRectF r = screen_rect_for_block(handle_block);
      const double handle = interaction_config_.resize_handle_px;
      painter->setPen(QPen(TokenColor(theme_config_.reference), 1.2));
      painter->setBrush(Qt::white);
      for (const QPointF& corner :
           {r.topLeft(), r.topRight(), r.bottomLeft(), r.bottomRight()}) {
        painter->drawRect(QRectF(corner.x() - handle * 0.5,
                                 corner.y() - handle * 0.5, handle, handle));
      }
    }
  }

  // 7) Selected wire endpoint blue reattach handles.
  if (zoom_ >= theme_config_.icon_lod_zoom) {
    const double r_ep = interaction_config_.line_endpoint_handle_radius_px;
    for (localroute::Id id : highlighted_conns_) {
      const auto route_it = routes.find(id);
      if (route_it == routes.end() || route_it->second.points.size() < 2) {
        continue;
      }
      painter->setPen(QPen(TokenColor(theme_config_.reference), 2.0));
      painter->setBrush(Qt::white);
      for (const localroute::Point point :
           {route_it->second.points.front(), route_it->second.points.back()}) {
        const QPointF screen = WorldToScreen(QPointF(point.x, point.y));
        painter->drawEllipse(screen, r_ep, r_ep);
      }
    }
  }

  // 8) Marquee / ZoomBox / CreateArea rubber-band (Pure Screen Crispness).
  if (drag_kind_ == DragKind::kRubberBand ||
      drag_kind_ == DragKind::kZoomBox ||
      drag_kind_ == DragKind::kCreateAreaBox) {
    const QPointF p0 = WorldToScreen(drag_start_world_);
    const QPointF p1 = WorldToScreen(drag_current_world_);
    const QRectF rb = QRectF(p0, p1).normalized();
    const QColor border = drag_kind_ == DragKind::kCreateAreaBox
                              ? TokenColor(theme_config_.area_grip)
                              : TokenColor(theme_config_.selection);
    painter->setPen(QPen(border, theme_config_.marquee_outline_px));
    painter->setBrush(TokenColor(theme_config_.marquee_fill));
    painter->drawRect(rb);
  }

  // 9) EmptyBoxCue floating prompt (Create Subsystem | Create Area).
  if (has_empty_box_cue_) {
    const QPointF tl = WorldToScreen(
        QPointF(empty_box_world_rect_.l, empty_box_world_rect_.t));
    const double x = std::clamp(tl.x(), 8.0, std::max(8.0, width() - 232.0));
    const double y =
        std::clamp(tl.y() - 42.0, 8.0, std::max(8.0, height() - 42.0));
    empty_box_cue_screen_rect_ = QRectF(x, y, 224.0, 32.0);
    painter->setPen(QPen(QColor(137, 180, 230), 1.0));
    painter->setBrush(QColor(255, 255, 255, 248));
    painter->drawRoundedRect(empty_box_cue_screen_rect_, 5.0, 5.0);
    painter->setPen(QColor(0, 114, 189));
    painter->setFont(QFont(QStringLiteral("Arial"), 9));
    painter->drawText(empty_box_cue_screen_rect_.adjusted(8.0, 0.0, -112.0, 0.0),
                      Qt::AlignCenter, QStringLiteral("Create Subsystem"));
    painter->setPen(QPen(QColor(203, 213, 225), 1.0));
    painter->drawLine(empty_box_cue_screen_rect_.center().x(), y + 6.0,
                      empty_box_cue_screen_rect_.center().x(), y + 26.0);
    painter->setPen(QColor(0, 114, 189));
    painter->drawText(empty_box_cue_screen_rect_.adjusted(112.0, 0.0, -4.0, 0.0),
                      Qt::AlignCenter, QStringLiteral("Create Area"));
  } else {
    empty_box_cue_screen_rect_ = QRectF();
  }

  // 10) Signal Line Healing clickable floating pill.
  if (active_healing_id_ != 0) {
    const auto it = std::find_if(
        canvas_model_.healing_pairs().begin(),
        canvas_model_.healing_pairs().end(),
        [&](const HealingPair& hp) { return hp.id == active_healing_id_; });
    if (it != canvas_model_.healing_pairs().end()) {
      const QPointF sp = WorldToScreen(
          QPointF(it->gap_center.x, it->gap_center.y));
      const double x =
          std::clamp(sp.x() - 78.0, 8.0, std::max(8.0, width() - 166.0));
      const double y =
          std::clamp(sp.y() - 36.0, 8.0, std::max(8.0, height() - 38.0));
      healing_prompt_screen_rect_ = QRectF(x, y, 158.0, 28.0);
      painter->setPen(QPen(QColor(217, 119, 6), 1.1));
      painter->setBrush(QColor(255, 251, 235, 248));
      painter->drawRoundedRect(healing_prompt_screen_rect_, 5.0, 5.0);
      painter->setPen(QColor(146, 64, 14));
      painter->setFont(QFont(QStringLiteral("Arial"), 9, QFont::DemiBold));
      painter->drawText(healing_prompt_screen_rect_.adjusted(16.0, 0.0, 0.0, 0.0),
                        Qt::AlignCenter,
                        QStringLiteral("Signal Line Healing"));
      const QPointF p0(x + 12.0, y + 7.0);
      const QPointF p1(x + 8.0, y + 14.0);
      const QPointF p2(x + 13.0, y + 14.0);
      const QPointF p3(x + 9.0, y + 21.0);
      const QPointF bolt[4] = {p0, p1, p2, p3};
      painter->setPen(QPen(QColor(217, 119, 6), 1.6, Qt::SolidLine, Qt::RoundCap,
                           Qt::RoundJoin));
      painter->drawPolyline(bolt, 4);
    }
  } else {
    healing_prompt_screen_rect_ = QRectF();
  }

  // 11) Port Value Labels (Pure Screen cards, 14 states + bus leaf filter).
  if (simulation_visual_preview_enabled_) {
    QFont vf(QStringLiteral("Consolas"), 8);
    const QFontMetricsF vfm(vf);
    for (const CachedRoute& cached : route_cache_) {
      const CanvasSignalState* sig = canvas_model_.FindSignal(cached.id);
      if (!sig || !sig->simulation_value_visible) continue;
      const auto rit = routes.find(cached.id);
      if (rit == routes.end() || rit->second.points.size() < 2) continue;
      const localroute::Point wp = RoutePointAtFraction(rit->second.points, 0.5);
      const QPointF sp = WorldToScreen(QPointF(wp.x, wp.y));
      if (!rect().adjusted(-80, -40, 80, 40).contains(sp.toPoint())) continue;

      const std::string display_str = canvas::core::PortValueStateDisplayText(
          sig->value_state, sig->value_text);
      const QString text = QString::fromUtf8(
          display_str.data(), static_cast<int>(display_str.size()));
      const bool muted = canvas::core::PortValueStateIsMuted(sig->value_state);
      const bool blue_pill =
          sig->value_state == PortValueState::kAction ||
          sig->value_state == PortValueState::kFunctionCall ||
          sig->value_state == PortValueState::kClickToAddSignals;

      std::vector<std::pair<std::string, std::string>> shown_leaves;
      for (const auto& leaf : sig->bus_leaf_values) {
        if (!sig->show_only_selected_leaves ||
            sig->selected_bus_leaves.count(leaf.first)) {
          shown_leaves.push_back(leaf);
        }
      }

      QString bus_line1;
      QString bus_line2;
      double w = std::max(sig->value_state == PortValueState::kEmpty ? 28.0 : 64.0,
                          vfm.horizontalAdvance(text) + 16.0);
      bool show_bus_rows = false;
      if (!sig->bus_leaf_values.empty()) {
        if (shown_leaves.empty() && sig->show_only_selected_leaves) {
          bus_line1 = QStringLiteral("click to add signals");
          w = std::max(72.0, vfm.horizontalAdvance(bus_line1) + 16.0);
        } else if (!shown_leaves.empty()) {
          show_bus_rows = true;
          bus_line1 = QString::fromUtf8(shown_leaves.front().first.c_str()) +
                      ": " +
                      QString::fromUtf8(shown_leaves.front().second.c_str());
          bus_line2 =
              shown_leaves.size() > 1
                  ? QString("+%1 more bus elements")
                        .arg(shown_leaves.size() - 1)
                  : QStringLiteral("1 bus element");
          w = std::max({72.0, vfm.horizontalAdvance(bus_line1) + 16.0,
                        vfm.horizontalAdvance(bus_line2) + 16.0});
        }
      }
      const double h = show_bus_rows ? 38.0 : 22.0;
      const QRectF bubble(sp.x() + 8.0, sp.y() + 6.0, w, h);
      painter->setPen(
          QPen(blue_pill ? QColor(59, 130, 246) : QColor(148, 163, 184), 1.0));
      painter->setBrush(QColor(255, 255, 255, 246));
      painter->drawRoundedRect(bubble, 4.0, 4.0);
      QFont row_font = vf;
      row_font.setItalic(muted);
      painter->setFont(row_font);
      painter->setPen(muted ? QColor(100, 116, 139)
                            : (blue_pill ? QColor(29, 78, 216)
                                         : QColor(30, 41, 59)));
      if (!show_bus_rows) {
        painter->drawText(
            bubble.adjusted(6, 0, -6, 0), Qt::AlignVCenter | Qt::AlignLeft,
            bus_line1.isEmpty() ? text : bus_line1);
      } else {
        painter->drawText(bubble.adjusted(6, 3, -6, -18),
                          Qt::AlignVCenter | Qt::AlignLeft, bus_line1);
        painter->setPen(QColor(0, 114, 189));
        painter->drawText(bubble.adjusted(6, 18, -6, -2),
                          Qt::AlignVCenter | Qt::AlignLeft, bus_line2);
      }
      badge_hit_rects_.push_back(
          {BadgeHitRect::Kind::kPortValue, cached.id, bubble});
    }
  }

  // 12) Miniature Map (Space hold >= 250ms when overflowing, demo shortcut).
  if (minimap_visible_ && ContentsExceedViewport()) {
    const QRectF map_rect = MinimapRect();
    minimap_screen_rect_ = map_rect;
    painter->setPen(QPen(QColor(148, 163, 184), 1.0));
    painter->setBrush(QColor(255, 255, 255, 248));
    painter->drawRoundedRect(map_rect, 6.0, 6.0);
    const QRectF raw_inner = map_rect.adjusted(8.0, 8.0, -8.0, -8.0);
    const localroute::Rect bounds = world_bounds_;
    const double bw = std::max(1.0, bounds.r - bounds.l);
    const double bh = std::max(1.0, bounds.b - bounds.t);
    const double scale =
        std::min(raw_inner.width() / bw, raw_inner.height() / bh);
    const QRectF inner(raw_inner.center().x() - bw * scale * 0.5,
                       raw_inner.center().y() - bh * scale * 0.5, bw * scale,
                       bh * scale);
    painter->save();
    painter->setClipRect(raw_inner);
    auto map_point = [&](double x, double y) {
      return QPointF(inner.left() + (x - bounds.l) * scale,
                     inner.top() + (y - bounds.t) * scale);
    };
    painter->setPen(Qt::NoPen);
    painter->setBrush(QColor(100, 116, 139, 175));
    minimap_block_rects_.clear();
    minimap_block_rects_.reserve(static_cast<int>(all_blocks.size()));
    for (const auto& entry : all_blocks) {
      minimap_block_rects_.append(
          QRectF(map_point(entry.second.rect.l, entry.second.rect.t),
                 map_point(entry.second.rect.r, entry.second.rect.b))
              .normalized());
    }
    if (!minimap_block_rects_.isEmpty()) {
      painter->drawRects(minimap_block_rects_);
    }
    const localroute::Rect viewport = WorldViewportRect();
    const QRectF view_rect(map_point(viewport.l, viewport.t),
                           map_point(viewport.r, viewport.b));
    painter->setPen(QPen(TokenColor(theme_config_.selection), 1.5));
    painter->setBrush(QColor(51, 153, 255, 28));
    painter->drawRect(view_rect.normalized());
    painter->restore();
    painter->setPen(QColor(71, 85, 105));
    painter->setFont(QFont(QStringLiteral("Arial"), 8));
    painter->drawText(map_rect.adjusted(0.0, 0.0, -8.0, -3.0),
                      Qt::AlignRight | Qt::AlignBottom,
                      QStringLiteral("Miniature Map"));
  } else {
    minimap_screen_rect_ = QRectF();
  }

  painter->restore();
}

void CanvasWidget::DrawHud(QPainter* painter) {
  painter->save();
  painter->setRenderHint(QPainter::Antialiasing, true);

  const double hud_x = std::max(12.0, width() - 432.0);
  const QRectF hud_rect(hud_x, 12.0, 420.0, 152.0);
  painter->setPen(QPen(QColor(45, 58, 76, 180), 1.0));
  painter->setBrush(QColor(18, 24, 34, 210));
  painter->drawRoundedRect(hud_rect, 8.0, 8.0);

  QFont f(QStringLiteral("Consolas"), 9);
  if (!f.exactMatch()) {
    f = QFont(QStringLiteral("Monospace"), 9);
  }
  painter->setFont(f);
  painter->setPen(QColor(235, 242, 250));

  const char* mode_str = (mode_ == RouteMode::kAsync) ? "Async" : "Sync";
  const char* nudge_str = channel_nudging_ ? "ON" : "OFF";
  const int zoom_pct = static_cast<int>(std::lround(zoom_ * 100.0));
  const QString lines[6] = {
      QString("Scale       : %1 blocks / %2 conns")
          .arg(current_block_count_)
          .arg(current_conn_count_),
      QString("Mode        : %1 | Nudge: %2").arg(mode_str).arg(nudge_str),
      QString("FPS / Zoom  : %1 fps | %2% (%3x)")
          .arg(current_fps_, 0, 'f', 1)
          .arg(zoom_pct)
          .arg(zoom_, 0, 'f', 2),
      QString("Route Time  : %1 ms (P99: %2 ms)")
          .arg(route_time_ms_, 0, 'f', 3)
          .arg(RouteP99Ms(), 0, 'f', 3),
      QString("Paint Time  : %1 ms (Vis: %2 blks / %3 conns)")
          .arg(paint_time_ms_, 0, 'f', 3)
          .arg(visible_block_count_)
          .arg(visible_conn_count_),
      QString("Route Status: Valid %1 | Pending %2 | Display %3")
          .arg(status_counts_[static_cast<std::size_t>(
              localroute::Status::kValid)])
          .arg(status_counts_[static_cast<std::size_t>(
              localroute::Status::kPending)])
          .arg(status_counts_[static_cast<std::size_t>(
                   localroute::Status::kDisplayOnly)] +
               status_counts_[static_cast<std::size_t>(
                   localroute::Status::kFailed)]),
  };

  int y = 34;
  const int text_x = static_cast<int>(hud_rect.left()) + 12;
  for (const QString& line : lines) {
    painter->drawText(text_x, y, line);
    y += 22;
  }
  painter->restore();
}
