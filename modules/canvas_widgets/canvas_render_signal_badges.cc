// Layer 2 signal rendering: arrows, badges, labels, and deferred custom wires.
// Paints signal metadata overlays, breakpoints, and port-value indicators.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QPolygonF>
#include <QVector>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "canvas/render/render_passes.h"
#include "canvas_geometry.h"
#include "canvas_render_helpers.h"
#include "canvas_widget.h"

using namespace canvas_geometry;
using namespace canvas_render_internal;

void CanvasWidget::DrawLayer2Signals(QPainter* painter,
                                     const localroute::Rect& vp) {
  Layer2RenderState st;
  st.high_detail = zoom_ >= 0.35;
  st.low_detail = zoom_ < 0.15;
  st.crisp_1px = std::abs(zoom_ - 1.0) < 1e-4 && devicePixelRatioF() <= 1.01;
  st.inv_zoom = 1.0 / std::max(zoom_, 0.05);
  st.draw_solder = zoom_ >= 0.25;
  st.draw_crossings =
      zoom_ >= 0.4 && interaction_config_.cross_style != CrossStyle::kNone;
  st.draw_arrows = st.high_detail;
  st.arrow_len = std::max(
      2.0, std::min(theme_config_.input_arrow_length_px,
                    interaction_config_.minimum_destination_stub_world_px - 2.0));

  painter->setRenderHint(QPainter::Antialiasing, false);
  const QColor wire_base_color = TokenColor(theme_config_.block_border);
  const QColor faded_wire_color =
      canvas::render::ApplyBlockBorderZoomFade(wire_base_color, zoom_);
  QPen valid_pen(wire_base_color, theme_config_.scalar_wire_world_px);
  valid_pen.setCapStyle(Qt::FlatCap);
  valid_pen.setJoinStyle(Qt::MiterJoin);
  valid_pen.setCosmetic(true);
  QPen faded_valid_pen(faded_wire_color, theme_config_.scalar_wire_world_px);
  faded_valid_pen.setCapStyle(Qt::FlatCap);
  faded_valid_pen.setJoinStyle(Qt::MiterJoin);
  faded_valid_pen.setCosmetic(true);
  QPen pending_pen(
      st.low_detail ? QColor(115, 134, 158, 140) : QColor(115, 134, 158), 1.2,
      st.low_detail ? Qt::SolidLine : Qt::DashLine);
  pending_pen.setCosmetic(true);
  QPen display_pen =
      highlight_fallback_ ? QPen(QColor(230, 126, 34), 1.5) : valid_pen;
  display_pen.setCosmetic(true);
  QPen faded_display_pen =
      highlight_fallback_
          ? QPen(canvas::render::ApplyBlockBorderZoomFade(QColor(230, 126, 34),
                                                          zoom_),
                 1.5)
          : faded_valid_pen;
  faded_display_pen.setCosmetic(true);
  QPen warn_pen(TokenColor(theme_config_.dangling_signal), 1.8, Qt::DashLine);
  warn_pen.setCapStyle(Qt::FlatCap);
  warn_pen.setJoinStyle(Qt::MiterJoin);
  warn_pen.setCosmetic(true);
  QPen faded_warn_pen(
      canvas::render::ApplyBlockBorderZoomFade(
          TokenColor(theme_config_.dangling_signal), zoom_),
      1.8, Qt::DashLine);
  faded_warn_pen.setCapStyle(Qt::FlatCap);
  faded_warn_pen.setJoinStyle(Qt::MiterJoin);
  faded_warn_pen.setCosmetic(true);
  const QColor sel_color = TokenColor(theme_config_.selection);
  const int hi_halo_w =
      canvas::render::ComputeSelectedWireHaloWidthPx(zoom_, false);
  const int ref_hi_halo_w =
      canvas::render::ComputeSelectedWireHaloWidthPx(zoom_, true);
  QPen hi_valid_pen =
      canvas::render::MakeSelectedWireHaloPen(sel_color, zoom_, false);
  QPen hi_pending_pen(sel_color, static_cast<double>(hi_halo_w), Qt::DashLine,
                      Qt::FlatCap, Qt::RoundJoin);
  hi_pending_pen.setCosmetic(true);
  QPen hi_display_pen =
      highlight_fallback_
          ? canvas::render::MakeSelectedWireHaloPen(QColor(230, 126, 34), zoom_,
                                                    false)
          : hi_valid_pen;
  QPen hi_warn_pen(sel_color, static_cast<double>(hi_halo_w), Qt::DashLine,
                   Qt::FlatCap, Qt::RoundJoin);
  hi_warn_pen.setCosmetic(true);

  QPen ref_hi_valid_pen =
      canvas::render::MakeSelectedWireHaloPen(sel_color, zoom_, true);
  QPen ref_hi_pending_pen(sel_color, static_cast<double>(ref_hi_halo_w),
                          Qt::DashLine, Qt::FlatCap, Qt::RoundJoin);
  ref_hi_pending_pen.setCosmetic(true);
  QPen ref_hi_display_pen =
      highlight_fallback_
          ? canvas::render::MakeSelectedWireHaloPen(QColor(230, 126, 34), zoom_,
                                                    true)
          : ref_hi_valid_pen;
  QPen ref_hi_warn_pen(sel_color, static_cast<double>(ref_hi_halo_w),
                       Qt::DashLine, Qt::FlatCap, Qt::RoundJoin);
  ref_hi_warn_pen.setCosmetic(true);

  auto draw_crisp_ortho_segs =
      [&](const QVector<QLineF>& segs, const QColor& col, int width_px,
          bool extend_caps,
          const std::vector<std::uint8_t>* flat_caps = nullptr) {
    if (segs.isEmpty()) return;
    const int half = std::max(0, (width_px - 1) / 2);
    const bool has_fc =
        flat_caps && static_cast<int>(flat_caps->size()) == segs.size();
    painter->save();
    painter->resetTransform();
    painter->setRenderHint(QPainter::Antialiasing, false);
    painter->setPen(Qt::NoPen);
    painter->setBrush(col);
    QVector<QLineF> diag_round_lines;
    QVector<QLineF> diag_flat_lines;
    for (int i = 0; i < segs.size(); ++i) {
      const QLineF& seg = segs[i];
      const std::uint8_t fc =
          has_fc ? (*flat_caps)[static_cast<std::size_t>(i)] : 0;
      const int cap_min = (extend_caps && !(fc & 1)) ? half : 0;
      const int cap_max = (extend_caps && !(fc & 2)) ? half : 0;
      const QPointF p0 = WorldToScreen(seg.p1());
      const QPointF p1 = WorldToScreen(seg.p2());
      if (std::abs(p0.y() - p1.y()) <= 0.5) {
        const int iy = static_cast<int>(std::lround((p0.y() + p1.y()) * 0.5));
        const int x0 = static_cast<int>(std::lround(std::min(p0.x(), p1.x())));
        const int x1 = static_cast<int>(std::lround(std::max(p0.x(), p1.x())));
        painter->fillRect(QRect(x0 - cap_min, iy - half,
                                (x1 - x0) + 1 + cap_min + cap_max, width_px),
                          col);
      } else if (std::abs(p0.x() - p1.x()) <= 0.5) {
        const int ix = static_cast<int>(std::lround((p0.x() + p1.x()) * 0.5));
        const int y0 = static_cast<int>(std::lround(std::min(p0.y(), p1.y())));
        const int y1 = static_cast<int>(std::lround(std::max(p0.y(), p1.y())));
        painter->fillRect(QRect(ix - half, y0 - cap_min, width_px,
                                (y1 - y0) + 1 + cap_min + cap_max),
                          col);
      } else if (extend_caps && fc != 0) {
        const double dx = p1.x() - p0.x();
        const double dy = p1.y() - p0.y();
        const double len = std::hypot(dx, dy);
        if (len > 1e-6) {
          const double ux = dx / len;
          const double uy = dy / len;
          const QPointF q0 =
              (fc & 1) ? p0 : QPointF(p0.x() - ux * half, p0.y() - uy * half);
          const QPointF q1 =
              (fc & 2) ? p1 : QPointF(p1.x() + ux * half, p1.y() + uy * half);
          diag_flat_lines.append(QLineF(q0, q1));
        }
      } else if (fc == 0) {
        diag_round_lines.append(QLineF(p0, p1));
      } else {
        diag_flat_lines.append(QLineF(p0, p1));
      }
    }
    if (!diag_round_lines.isEmpty()) {
      painter->setRenderHint(QPainter::Antialiasing, true);
      QPen dp(col, static_cast<double>(width_px), Qt::SolidLine,
              Qt::RoundCap, Qt::RoundJoin);
      painter->setPen(dp);
      painter->setBrush(Qt::NoBrush);
      painter->drawLines(diag_round_lines);
    }
    if (!diag_flat_lines.isEmpty()) {
      painter->setRenderHint(QPainter::Antialiasing, true);
      QPen dp(col, static_cast<double>(width_px), Qt::SolidLine,
              Qt::FlatCap, Qt::RoundJoin);
      painter->setPen(dp);
      painter->setBrush(Qt::NoBrush);
      painter->drawLines(diag_flat_lines);
    }
    painter->restore();
  };

  auto draw_round_halo_segs =
      [&](const QVector<QLineF>& segs, const QColor& col, int width_px,
          const std::vector<std::uint8_t>* flat_caps = nullptr) {
    if (segs.isEmpty()) return;
    const bool has_fc =
        flat_caps && static_cast<int>(flat_caps->size()) == segs.size();
    const double wf = static_cast<double>(width_px);
    const double r = wf * 0.5;
    // Use the same round-cap raster as the live marquee. Keep translucent
    // colors, partial-pixel scales, diagonal strokes and flat ends exact.
    const qreal dpr = painter->device()->devicePixelRatioF();
    const bool batch = !st.high_detail && segs.size() > 256 &&
                       col.alpha() == 255 &&
                       qFuzzyCompare(dpr, qreal(qRound(dpr)));
    QVector<QRect> halos;
    QVector<QPoint> caps;
    QVector<QLineF> round_lines;
    round_lines.reserve(segs.size());
    QVector<QLineF> flat_lines;
    QVector<QPointF> cap_centers;
    for (int i = 0; i < segs.size(); ++i) {
      const QLineF& seg = segs[i];
      const std::uint8_t fc =
          has_fc ? (*flat_caps)[static_cast<std::size_t>(i)] : 0;
      const QPointF p0 = WorldToScreen(seg.p1());
      const QPointF p1 = WorldToScreen(seg.p2());
      QPointF q0;
      QPointF q1;
      if (std::abs(p0.y() - p1.y()) <= 0.5) {
        const double cy =
            static_cast<double>(std::lround((p0.y() + p1.y()) * 0.5)) + 0.5;
        const double x0 =
            static_cast<double>(std::lround(std::min(p0.x(), p1.x()))) + 0.5;
        const double x1 =
            static_cast<double>(std::lround(std::max(p0.x(), p1.x()))) + 0.5;
        q0 = QPointF(x0, cy);
        q1 = QPointF(x1, cy);
      } else if (std::abs(p0.x() - p1.x()) <= 0.5) {
        const double cx =
            static_cast<double>(std::lround((p0.x() + p1.x()) * 0.5)) + 0.5;
        const double y0 =
            static_cast<double>(std::lround(std::min(p0.y(), p1.y()))) + 0.5;
        const double y1 =
            static_cast<double>(std::lround(std::max(p0.y(), p1.y()))) + 0.5;
        q0 = QPointF(cx, y0);
        q1 = QPointF(cx, y1);
      } else {
        q0 = p0;
        q1 = p1;
      }
      if (batch && fc == 0 && (q0.x() == q1.x() || q0.y() == q1.y())) {
        // q0 and q1 are sorted and snapped to pixel centers above.
        const QPoint a = (q0 - QPointF(0.5, 0.5)).toPoint();
        const QPoint b = (q1 - QPointF(0.5, 0.5)).toPoint();
        const int half = width_px / 2;
        const QRect body(a, b);
        halos.append(a.x() == b.x() ? body.adjusted(-half, 0, half, 0)
                                    : body.adjusted(0, -half, 0, half));
        caps.append(a);
        caps.append(b);
      } else if (fc == 0) {
        round_lines.append(QLineF(q0, q1));
      } else {
        flat_lines.append(QLineF(q0, q1));
        if (!(fc & 1)) cap_centers.append(q0);
        if (!(fc & 2)) cap_centers.append(q1);
      }
    }
    painter->save();
    painter->resetTransform();
    painter->setRenderHint(QPainter::Antialiasing, true);
    DrawRoundHaloBatch(*painter, col, width_px, halos, caps);
    if (!round_lines.isEmpty()) {
      QPen rp(col, wf, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
      painter->setPen(rp);
      painter->setBrush(Qt::NoBrush);
      painter->drawLines(round_lines);
    }
    if (!flat_lines.isEmpty()) {
      QPen fp(col, wf, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
      painter->setPen(fp);
      painter->setBrush(Qt::NoBrush);
      painter->drawLines(flat_lines);
    }
    if (!cap_centers.isEmpty()) {
      painter->setPen(Qt::NoPen);
      painter->setBrush(col);
      for (const QPointF& c : cap_centers) {
        painter->drawEllipse(c, r, r);
      }
    }
    painter->restore();
  };

  DrawLayer2SignalsWires(painter, vp, &st);
  ResolveLayer2CrossingsAndGapFades(vp, &st);

  const auto& view = ActiveView();
  const auto& routes = view.all_routes();
  const auto& all_conns = view.all_conns();
  const double inv_zoom = st.inv_zoom;
  auto is_hi_bucket = [](int bucket) {
    return bucket == 2 || bucket == 3 || bucket == 5 || bucket == 6 ||
           bucket == 7 || bucket == 8;
  };

  enum class ArrowPass { kNormalFill, kHighlightHalo, kHighlightCore };
  auto draw_arrows_phase = [&](ArrowPass phase) {
    if (!st.draw_arrows || arrows_.empty()) return;
    const bool highlighted_only = (phase != ArrowPass::kNormalFill);
    bool has_any = false;
    for (const ArrowHead& ah : arrows_) {
      const CanvasSignalState* signal = canvas_model_.FindSignal(ah.conn_id);
      if (is_hi_bucket(ah.bucket) == highlighted_only &&
          !(signal && signal->type == SignalType::kPhysical)) {
        has_any = true;
        break;
      }
    }
    if (!has_any) return;
    const double a_half_w = theme_config_.input_arrow_width_px * 0.5;
    const double base_tip_inset_px =
        highlighted_only ? 0.0 : theme_config_.arrow_tip_inset_px;
    auto resolve_core_color = [&](const ArrowHead& ah) -> QColor {
      QColor col;
      switch (ah.bucket) {
        case 0:
        case 2:
        case 6: {
          const QColor src_fg =
              SourceBlockFgColor(canvas_model_, all_conns, ah.conn_id);
          col = src_fg.isValid() ? src_fg : wire_base_color;
          break;
        }
        case 1:
        case 3:
        case 7:
          col = highlight_fallback_ ? QColor(230, 126, 34) : wire_base_color;
          break;
        case 9:
          col = QColor(115, 134, 158);
          break;
        default:
          col = TokenColor(theme_config_.dangling_signal);
          break;
      }
      return highlighted_only
                 ? col
                 : canvas::render::ApplyBlockBorderZoomFade(col, zoom_);
    };

    if (phase == ArrowPass::kHighlightCore) {
      for (const ArrowHead& ah : arrows_) {
        if (!is_hi_bucket(ah.bucket)) continue;
        const CanvasSignalState* signal = canvas_model_.FindSignal(ah.conn_id);
        if (signal && signal->type == SignalType::kPhysical) continue;
        const canvas::render::AdaptiveArrowGeometry ag =
            canvas::render::ComputeAdaptiveArrowGeometry(
                st.arrow_len, a_half_w, base_tip_inset_px, zoom_, ah.stub_len,
                true);
        if (ah.stub_len <= ag.eff_len * 0.5 + 1e-6) continue;
        const double bridge_back = std::min(ag.eff_len, ah.stub_len);
        const QPointF b0(ah.x - ah.dx * bridge_back,
                         ah.y - ah.dy * bridge_back);
        const QPointF b1(ah.x - ah.dx * (ag.eff_len * 0.5),
                         ah.y - ah.dy * (ag.eff_len * 0.5));
        const QColor core_col = resolve_core_color(ah);
        if (std::abs(ah.dx) <= 1e-6 || std::abs(ah.dy) <= 1e-6) {
          QVector<QLineF> bridge_seg;
          bridge_seg.append(QLineF(b0, b1));
          draw_crisp_ortho_segs(bridge_seg, core_col, 1, false);
        } else {
          painter->setRenderHint(QPainter::Antialiasing, true);
          QPen bridge_pen(core_col, 1.0, Qt::SolidLine, Qt::RoundCap,
                          Qt::RoundJoin);
          bridge_pen.setCosmetic(true);
          painter->setPen(bridge_pen);
          painter->drawLine(b0, b1);
        }
      }
    }

    painter->setRenderHint(QPainter::Antialiasing, true);
    for (const ArrowHead& ah : arrows_) {
      if (is_hi_bucket(ah.bucket) != highlighted_only) continue;
      const CanvasSignalState* signal = canvas_model_.FindSignal(ah.conn_id);
      if (signal && signal->type == SignalType::kPhysical) {
        continue;
      }
      const canvas::render::AdaptiveArrowGeometry ag =
          canvas::render::ComputeAdaptiveArrowGeometry(
              st.arrow_len, a_half_w, base_tip_inset_px, zoom_, ah.stub_len,
              highlighted_only);
      const double len_s = ag.eff_len * zoom_;
      const double half_w_s = ag.eff_half_w * zoom_;
      const bool is_ortho =
          std::abs(ah.dy) <= 1e-6 || std::abs(ah.dx) <= 1e-6;
      if (is_ortho) {
        const QPointF screen_tip = WorldToScreen(QPointF(ah.x, ah.y));
        QPointF tri_s[3];
        if (std::abs(ah.dy) <= 1e-6) {
          const double cy =
              static_cast<double>(std::lround(screen_tip.y())) + 0.5;
          const double tx = screen_tip.x() - ah.dx * ag.tip_inset_px;
          const double bx = tx - ah.dx * len_s;
          tri_s[0] = QPointF(tx, cy);
          tri_s[1] = QPointF(bx, cy + half_w_s);
          tri_s[2] = QPointF(bx, cy - half_w_s);
        } else {
          const double cx =
              static_cast<double>(std::lround(screen_tip.x())) + 0.5;
          const double ty = screen_tip.y() - ah.dy * ag.tip_inset_px;
          const double by = ty - ah.dy * len_s;
          tri_s[0] = QPointF(cx, ty);
          tri_s[1] = QPointF(cx + half_w_s, by);
          tri_s[2] = QPointF(cx - half_w_s, by);
        }
        painter->save();
        painter->resetTransform();
        painter->setRenderHint(QPainter::Antialiasing, true);
        if (phase == ArrowPass::kHighlightHalo) {
          painter->setPen(canvas::render::MakeSelectedArrowHaloPen(
              sel_color, zoom_, ah.is_reference));
          painter->setBrush(Qt::NoBrush);
        } else {
          painter->setPen(Qt::NoPen);
          painter->setBrush(resolve_core_color(ah));
        }
        painter->drawPolygon(tri_s, 3);
        painter->restore();
        continue;
      }
      const double tx = ah.x - ah.dx * ag.tip_inset_world;
      const double ty = ah.y - ah.dy * ag.tip_inset_world;
      const double bx = tx - ah.dx * ag.eff_len;
      const double by = ty - ah.dy * ag.eff_len;
      const double px = -ah.dy * ag.eff_half_w;
      const double py = ah.dx * ag.eff_half_w;
      const QPointF tri[3] = {
          QPointF(tx, ty),
          QPointF(bx + px, by + py),
          QPointF(bx - px, by - py),
      };
      if (phase == ArrowPass::kHighlightHalo) {
        painter->setPen(canvas::render::MakeSelectedArrowHaloPen(
            sel_color, zoom_, ah.is_reference));
        painter->setBrush(Qt::NoBrush);
      } else {
        painter->setPen(Qt::NoPen);
        painter->setBrush(resolve_core_color(ah));
      }
      painter->drawPolygon(tri, 3);
    }
  };

  if (st.draw_crossings &&
      (!gap_fades_[0].empty() || !gap_fades_[1].empty() ||
       !gap_fades_[4].empty())) {
    DrawBucketGapFades(painter, 0, faded_valid_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 1, faded_display_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 4, faded_warn_pen, st.total_gap_fades);
  }
  if (!render_valid_segs_.isEmpty()) {
    draw_crisp_ortho_segs(render_valid_segs_, faded_wire_color, 1, false);
  }
  if (!render_pending_segs_.isEmpty()) {
    painter->setPen(pending_pen);
    painter->drawLines(render_pending_segs_);
  }
  if (!render_display_segs_.isEmpty()) {
    if (highlight_fallback_) {
      painter->setPen(faded_display_pen);
      painter->drawLines(render_display_segs_);
    } else {
      draw_crisp_ortho_segs(render_display_segs_, faded_wire_color, 1, false);
    }
  }
  if (!render_warn_segs_.isEmpty()) {
    painter->setPen(faded_warn_pen);
    painter->drawLines(render_warn_segs_);
  }

  auto draw_hops = [&](int bucket, const QPen& pen) {
    if (st.hop_paths[static_cast<std::size_t>(bucket)].empty()) return;
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setPen(pen);
    painter->setBrush(Qt::NoBrush);
    for (const QPainterPath& path :
         st.hop_paths[static_cast<std::size_t>(bucket)]) {
      painter->drawPath(path);
    }
    painter->setRenderHint(QPainter::Antialiasing, false);
  };
  draw_hops(0, faded_valid_pen);
  draw_hops(1, faded_display_pen);
  draw_hops(4, faded_warn_pen);

  struct DeferredCustomWire {
    std::vector<localroute::Point> points;
    bool is_ref_trunk = false;
    bool has_arrow = false;
    CanvasSignalState state;
    QColor orig_col;
  };
  std::vector<DeferredCustomWire> deferred_selected_custom;

  auto draw_custom_wire_pass =
      [&](const std::vector<localroute::Point>& points, bool selected,
          bool is_ref_trunk, bool has_arrow, const CanvasSignalState& state,
          const QColor& orig_col, bool halo_pass_only, bool core_pass_only) {
    QColor color = orig_col;
    Qt::PenStyle style = Qt::SolidLine;
    double width = theme_config_.scalar_wire_world_px;
    switch (state.type) {
      case SignalType::kScalar:
        break;
      case SignalType::kWide:
        width = wide_lines_preview_enabled_
                    ? std::clamp(theme_config_.wide_wire_world_px *
                                     std::sqrt(std::max(zoom_, 0.25)),
                                 theme_config_.wide_wire_floor_px, 5.0)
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
        color = DomainColor(state.domain, physical_domains_color_enabled_,
                            theme_config_);
        width = canvas::render::ComputePhysicalWireScreenWidthPx(zoom_);
        break;
    }
    if (!selected) {
      color = canvas::render::ApplyBlockBorderZoomFade(color, zoom_);
    }
    double points_last_len = 0.0;
    if (has_arrow && points.size() >= 2) {
      for (std::size_t k = points.size() - 1; k > 0; --k) {
        const double d = std::hypot(points.back().x - points[k - 1].x,
                                    points.back().y - points[k - 1].y);
        if (d > 1e-6) {
          points_last_len = d;
          break;
        }
      }
    }
    const canvas::render::AdaptiveArrowGeometry custom_ag =
        canvas::render::ComputeAdaptiveArrowGeometry(
            st.arrow_len, theme_config_.input_arrow_width_px * 0.5,
            theme_config_.arrow_tip_inset_px, zoom_, points_last_len, selected);
    const double selected_halo_trim = custom_ag.wire_trim;
    const double selected_core_arrow_trim =
        std::min(std::max(0.0, points_last_len - 0.5), 0.5 * custom_ag.eff_len);
    const double unselected_arrow_trim = custom_ag.wire_trim;
    const bool wide_or_multi_rail =
        state.type == SignalType::kWide ||
        state.type == SignalType::kVirtualBus ||
        state.type == SignalType::kNonvirtualBus ||
        state.type == SignalType::kArrayBus;
    const double multi_rail_arrow_trim = std::min(
        std::max(0.0, points_last_len - 0.5),
        selected ? (0.85 * custom_ag.eff_len)
                 : (custom_ag.tip_inset_world + 0.85 * custom_ag.eff_len));
    auto snap_ortho_pt = [&](localroute::Point p) { return p; };
    auto append_offset_route = [&](QVector<QLineF>* lines,
                                   const std::vector<localroute::Point>& pts,
                                   double offset,
                                   std::vector<std::uint8_t>* out_fc = nullptr,
                                   double trim_len = 0.0) {
      std::size_t last_j = pts.size();
      double last_len = 0.0;
      double last_ux = 1.0;
      double last_uy = 0.0;
      if (trim_len > 1e-6 && pts.size() >= 2) {
        for (std::size_t k = pts.size() - 1; k > 0; --k) {
          const double dx = pts.back().x - pts[k - 1].x;
          const double dy = pts.back().y - pts[k - 1].y;
          const double len = std::hypot(dx, dy);
          if (len > 1e-6) {
            last_j = k;
            last_len = len;
            last_ux = dx / len;
            last_uy = dy / len;
            break;
          }
        }
      }
      const bool do_trim = (trim_len > 1e-6) && last_j < pts.size();
      for (std::size_t i = 1; i < pts.size(); ++i) {
        if (do_trim && i > last_j) break;
        localroute::Point a = snap_ortho_pt(pts[i - 1]);
        localroute::Point b_raw = pts[i];
        std::uint8_t seg_fc = 0;
        if (do_trim && i == last_j) {
          if (last_len <= trim_len + 1e-6) continue;
          b_raw = {pts.back().x - last_ux * trim_len,
                   pts.back().y - last_uy * trim_len};
          if (std::abs(a.y - b_raw.y) <= 1e-6) {
            seg_fc = (last_ux > 0.0) ? 2 : 1;
          } else if (std::abs(a.x - b_raw.x) <= 1e-6) {
            seg_fc = (last_uy > 0.0) ? 2 : 1;
          } else {
            seg_fc = 2;
          }
        }
        localroute::Point b = snap_ortho_pt(b_raw);
        if (std::abs(a.y - b.y) <= 1e-6) {
          a.y += offset;
          b.y += offset;
        } else if (std::abs(a.x - b.x) <= 1e-6) {
          a.x += offset;
          b.x += offset;
        }
        if (std::abs(a.x - b.x) <= 1e-6) {
          if (a.x < vp.l || a.x > vp.r) continue;
          const double min_y = std::min(a.y, b.y);
          const double max_y = std::max(a.y, b.y);
          const double y0 = std::clamp(min_y, vp.t, vp.b);
          const double y1 = std::clamp(max_y, vp.t, vp.b);
          if (y0 < y1) {
            lines->append(QLineF(a.x, y0, a.x, y1));
            if (out_fc) {
              std::uint8_t fc = 0;
              if ((seg_fc & 1) && std::abs(y0 - min_y) <= 1e-6) fc |= 1;
              if ((seg_fc & 2) && std::abs(y1 - max_y) <= 1e-6) fc |= 2;
              out_fc->push_back(fc);
            }
          }
        } else if (std::abs(a.y - b.y) <= 1e-6) {
          if (a.y < vp.t || a.y > vp.b) continue;
          const double min_x = std::min(a.x, b.x);
          const double max_x = std::max(a.x, b.x);
          const double x0 = std::clamp(min_x, vp.l, vp.r);
          const double x1 = std::clamp(max_x, vp.l, vp.r);
          if (x0 < x1) {
            lines->append(QLineF(x0, a.y, x1, a.y));
            if (out_fc) {
              std::uint8_t fc = 0;
              if ((seg_fc & 1) && std::abs(x0 - min_x) <= 1e-6) fc |= 1;
              if ((seg_fc & 2) && std::abs(x1 - max_x) <= 1e-6) fc |= 2;
              out_fc->push_back(fc);
            }
          }
        } else if (localroute::Box(a, b).Intersects(vp)) {
          lines->append(QLineF(a.x, a.y, b.x, b.y));
          if (out_fc) out_fc->push_back(seg_fc);
        }
      }
    };
    auto draw_custom_geometry = [&](const QPen& base_pen, bool halo_override) {
      QVector<QLineF> signal_lines;
      signal_lines.reserve(static_cast<int>(points.size()));
      if (halo_override) {
        if (has_arrow && points.size() >= 2) {
          std::vector<localroute::Point> trimmed_pts = points;
          std::size_t last_j = trimmed_pts.size();
          double last_len = 0.0;
          double last_ux = 1.0;
          double last_uy = 0.0;
          for (std::size_t k = trimmed_pts.size() - 1; k > 0; --k) {
            const double dx = trimmed_pts.back().x - trimmed_pts[k - 1].x;
            const double dy = trimmed_pts.back().y - trimmed_pts[k - 1].y;
            const double len = std::hypot(dx, dy);
            if (len > 1e-6) {
              last_j = k;
              last_len = len;
              last_ux = dx / len;
              last_uy = dy / len;
              break;
            }
          }
          if (last_j < trimmed_pts.size()) {
            if (last_len <= selected_halo_trim + 1e-6) {
              trimmed_pts.resize(last_j);
            } else {
              trimmed_pts.resize(last_j + 1);
              trimmed_pts.back() = {
                  points.back().x - last_ux * selected_halo_trim,
                  points.back().y - last_uy * selected_halo_trim};
            }
          }
          if (trimmed_pts.size() >= 2) {
            auto screen_center = [&](localroute::Point pt) {
              const QPointF sp = WorldToScreen(QPointF(pt.x, pt.y));
              return QPointF(static_cast<double>(std::lround(sp.x())) + 0.5,
                             static_cast<double>(std::lround(sp.y())) + 0.5);
            };
            QPainterPath hp;
            const QPointF s0 = screen_center(trimmed_pts.front());
            hp.moveTo(s0);
            for (std::size_t i = 1; i < trimmed_pts.size(); ++i) {
              hp.lineTo(screen_center(trimmed_pts[i]));
            }
            painter->save();
            painter->resetTransform();
            painter->setRenderHint(QPainter::Antialiasing, true);
            QPen path_pen = base_pen;
            path_pen.setCapStyle(Qt::FlatCap);
            path_pen.setJoinStyle(Qt::RoundJoin);
            painter->setPen(path_pen);
            painter->setBrush(Qt::NoBrush);
            painter->drawPath(hp);
            const double r = base_pen.widthF() * 0.5;
            painter->setPen(Qt::NoPen);
            painter->setBrush(base_pen.color());
            painter->drawEllipse(s0, r, r);
            painter->restore();
          }
          return;
        }
        QVector<QLineF> halo_lines;
        halo_lines.reserve(static_cast<int>(points.size()));
        append_offset_route(&halo_lines, points, 0.0);
        draw_round_halo_segs(halo_lines, base_pen.color(),
                             static_cast<int>(std::lround(base_pen.widthF())));
        return;
      }
      const double core_trim =
          has_arrow
              ? (wide_or_multi_rail
                     ? multi_rail_arrow_trim
                     : (selected ? selected_core_arrow_trim
                                 : unselected_arrow_trim))
              : 0.0;
      if (state.type == SignalType::kVirtualBus) {
        const double offset = theme_config_.virtual_bus_offset_px * inv_zoom;
        append_offset_route(&signal_lines, points, -offset, nullptr, core_trim);
        painter->setPen(base_pen);
        painter->drawLines(signal_lines);
        signal_lines.clear();
        append_offset_route(&signal_lines, points, 0.0, nullptr, core_trim);
        QPen mid_dash(color, width, Qt::DashLine);
        mid_dash.setCosmetic(true);
        painter->setPen(mid_dash);
        painter->drawLines(signal_lines);
        signal_lines.clear();
        append_offset_route(&signal_lines, points, offset, nullptr, core_trim);
        painter->setPen(base_pen);
        painter->drawLines(signal_lines);
      } else if (state.type == SignalType::kNonvirtualBus) {
        const double offset = 1.2 * inv_zoom;
        QPen rail_pen(color, 1.3);
        rail_pen.setCapStyle(Qt::FlatCap);
        rail_pen.setCosmetic(true);
        painter->setPen(rail_pen);
        append_offset_route(&signal_lines, points, -offset, nullptr, core_trim);
        painter->drawLines(signal_lines);
        signal_lines.clear();
        append_offset_route(&signal_lines, points, offset, nullptr, core_trim);
        painter->drawLines(signal_lines);
      } else if (state.type == SignalType::kArrayBus) {
        const double offset = theme_config_.array_bus_offset_px * inv_zoom;
        painter->setPen(base_pen);
        append_offset_route(&signal_lines, points, -offset, nullptr, core_trim);
        painter->drawLines(signal_lines);
        signal_lines.clear();
        append_offset_route(&signal_lines, points, offset, nullptr, core_trim);
        painter->drawLines(signal_lines);
      } else {
        painter->setPen(base_pen);
        append_offset_route(&signal_lines, points, 0.0, nullptr, core_trim);
        painter->drawLines(signal_lines);
      }
    };
    const int cust_halo_w =
        canvas::render::ComputeSelectedWireHaloWidthPx(zoom_, is_ref_trunk);
    const bool use_crisp_1px_ortho =
        state.type == SignalType::kScalar &&
        !state.is_diagonal_manual && style == Qt::SolidLine;
    if (state.type == SignalType::kPhysical) {
      if (points.size() >= 2) {
        QPainterPath path;
        path.moveTo(points.front().x, points.front().y);
        for (std::size_t i = 1; i < points.size(); ++i) {
          path.lineTo(points[i].x, points[i].y);
        }
        painter->save();
        painter->setRenderHint(QPainter::Antialiasing, true);
        painter->setBrush(Qt::NoBrush);
        if (selected && halo_pass_only) {
          const double phys_halo_w =
              canvas::render::ComputeSelectedPhysicalWireHaloWidthPx(
                  zoom_, is_ref_trunk);
          QPen phys_halo_pen(sel_color, phys_halo_w, Qt::SolidLine,
                             Qt::RoundCap, Qt::RoundJoin);
          phys_halo_pen.setCosmetic(true);
          painter->setPen(phys_halo_pen);
          painter->drawPath(path);
        }
        if (core_pass_only) {
          QPen phys_core_pen(color, width, style, Qt::RoundCap, Qt::RoundJoin);
          phys_core_pen.setCosmetic(true);
          painter->setPen(phys_core_pen);
          painter->drawPath(path);
        }
        painter->restore();
      }
    } else if (use_crisp_1px_ortho) {
      QVector<QLineF> signal_lines;
      signal_lines.reserve(static_cast<int>(points.size()));
      std::vector<std::uint8_t> seg_fc;
      seg_fc.reserve(points.size());
      const double crisp_trim =
          has_arrow ? (selected ? selected_halo_trim : unselected_arrow_trim)
                    : 0.0;
      append_offset_route(&signal_lines, points, 0.0, &seg_fc, crisp_trim);
      if (selected && halo_pass_only) {
        draw_round_halo_segs(signal_lines, sel_color, cust_halo_w, &seg_fc);
      }
      if (core_pass_only) {
        draw_crisp_ortho_segs(signal_lines, color, 1, false);
      }
    } else {
      if (selected && halo_pass_only) {
        QPen halo_pen = canvas::render::MakeSelectedWireHaloPen(
            sel_color, zoom_, is_ref_trunk);
        painter->setRenderHint(QPainter::Antialiasing, true);
        draw_custom_geometry(halo_pen, true);
      }
      if (core_pass_only) {
        QPen core_pen(color, width, style);
        core_pen.setCapStyle(Qt::FlatCap);
        core_pen.setJoinStyle(Qt::RoundJoin);
        core_pen.setCosmetic(true);
        painter->setRenderHint(QPainter::Antialiasing,
                               state.is_diagonal_manual);
        draw_custom_geometry(core_pen, false);
      }
    }
  };

  // Compiled signal styles, physical domain wires, signal names & micro-badges.
  if (!st.low_detail) {
    for (const auto& trunk_entry : st.branch_parent_overlay_trunks) {
      const localroute::Id cid = trunk_entry.conn_id;
      const auto& trunk_pts = trunk_entry.points;
      if (trunk_pts.size() < 2) continue;
      const auto route_it = routes.find(cid);
      if (route_it == routes.end() ||
          route_it->second.status != localroute::Status::kValid) {
        continue;
      }
      const QColor src_fg = SourceBlockFgColor(canvas_model_, all_conns, cid);
      const QColor default_col =
          src_fg.isValid() ? src_fg : TokenColor(theme_config_.block_border);
      const QColor orig_col =
          bp_highlight_conn_id_ == cid
              ? TokenColor(theme_config_.associated_element)
              : default_col;
      const CanvasSignalState state = ResolveRenderSignal(
          canvas_model_, cid, compilation_visual_preview_enabled_);
      deferred_selected_custom.push_back({trunk_pts, trunk_entry.is_ref_trunk,
                                          /*has_arrow=*/false, state,
                                          orig_col});
    }

    for (localroute::Id cid : st.visible_overlay_conns) {
      const auto route_it = routes.find(cid);
      if (route_it == routes.end() || route_it->second.points.size() < 2) {
        continue;
      }
      const CanvasSignalState* raw_state = canvas_model_.FindSignal(cid);
      const QColor src_fg =
          SourceBlockFgColor(canvas_model_, all_conns, cid);
      if (!raw_state && !compilation_visual_preview_enabled_ &&
          !src_fg.isValid()) {
        continue;
      }
      const CanvasSignalState state = ResolveRenderSignal(
          canvas_model_, cid, compilation_visual_preview_enabled_);

      const bool selected =
          !IsMarqueeBackdropPass() && highlighted_conns_.count(cid) != 0;
      const bool custom_style = IsCompiledCustomWire(
          canvas_model_, all_conns, cid,
          compilation_visual_preview_enabled_);
      const QColor default_col =
          src_fg.isValid() ? src_fg : TokenColor(theme_config_.block_border);
      const QColor orig_col =
          bp_highlight_conn_id_ == cid
              ? TokenColor(theme_config_.associated_element)
              : default_col;
      const QColor label_col = selected ? sel_color : orig_col;

      if (custom_style && route_it->second.status == localroute::Status::kValid) {
        const auto tail_it = selected
                                 ? st.branch_tail_overlay_routes.find(cid)
                                 : st.branch_tail_overlay_routes.end();
        const auto trim_it = selected ? st.trimmed_hi_routes.find(cid)
                                      : st.trimmed_hi_routes.end();
        const bool is_split_tail =
            selected && tail_it != st.branch_tail_overlay_routes.end() &&
            tail_it->second.size() >= 2;
        const auto& points =
            is_split_tail
                ? tail_it->second
                : ((selected && trim_it != st.trimmed_hi_routes.end() &&
                    trim_it->second.size() >= 2)
                       ? trim_it->second
                       : route_it->second.points);
        const bool is_ref_trunk =
            is_split_tail ? false : IsReferenceConnEnhanced(cid);
        const bool has_arrow =
            st.draw_arrows && state.type != SignalType::kPhysical;
        if (selected) {
          deferred_selected_custom.push_back(
              {points, is_ref_trunk, has_arrow, state, orig_col});
        } else {
          draw_custom_wire_pass(points, /*selected=*/false, is_ref_trunk,
                                has_arrow, state, orig_col, false, true);
        }
      }

      if (!st.high_detail) continue;

      const auto& points = route_it->second.points;
      const localroute::Point mid = RoutePointAtFraction(points, state.label_t);
      painter->setRenderHint(QPainter::Antialiasing, true);

      if (log_testpoint_overlay_enabled_ && (state.logged || state.test_point)) {
        const QPointF sp_mid = WorldToScreen(QPointF(mid.x, mid.y));
        const double sz = 10.0;
        const QRectF badge_s(sp_mid.x() - sz * 0.5, sp_mid.y() - sz - 3.0, sz,
                             sz);
        painter->save();
        painter->resetTransform();
        painter->setPen(QPen(Qt::white, 0.9));
        painter->setBrush(state.logged ? TokenColor(theme_config_.reference)
                                       : QColor(71, 85, 105));
        painter->drawEllipse(badge_s);
        painter->setPen(Qt::white);
        QFont bf(QStringLiteral("Arial"));
        bf.setPixelSize(7);
        painter->setFont(bf);
        painter->drawText(
            badge_s, Qt::AlignCenter,
            state.logged && state.test_point
                ? QStringLiteral("LT")
                : (state.logged ? QStringLiteral("L") : QStringLiteral("T")));
        painter->restore();
        badge_hit_rects_.push_back(
            {state.logged ? BadgeHitRect::Kind::kLogging
                          : BadgeHitRect::Kind::kTestPoint,
             cid, badge_s});
      }

      if (state.breakpoint != BreakpointState::kNone) {
        const double r = 4.2 * inv_zoom;
        const localroute::Point bp_pt = RoutePointAtFraction(points, 0.32);
        if (bp_highlight_conn_id_ == cid) {
          painter->setPen(
              QPen(TokenColor(theme_config_.associated_element), 2.0 * inv_zoom));
          painter->setBrush(Qt::NoBrush);
          painter->drawEllipse(QPointF(bp_pt.x, bp_pt.y), r * 1.6, r * 1.6);
        }
        if (state.breakpoint == BreakpointState::kEnabled) {
          painter->setPen(QPen(Qt::white, 1.0 * inv_zoom));
          painter->setBrush(TokenColor(theme_config_.dangling_signal));
          painter->drawEllipse(QPointF(bp_pt.x, bp_pt.y), r, r);
        } else if (state.breakpoint == BreakpointState::kDisabled) {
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
        if (state.breakpoint_hit) {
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
            {BadgeHitRect::Kind::kBreakpoint, cid,
             QRectF(WorldToScreen(QPointF(bp_pt.x - r * 1.5, bp_pt.y - r * 1.5)),
                    WorldToScreen(QPointF(bp_pt.x + r * 1.5, bp_pt.y + r * 1.5)))
                 .normalized()});
      }

      if (compilation_visual_preview_enabled_ &&
          sample_time_text_preview_enabled_ && !state.sample_time.empty()) {
        const localroute::Point st_pt = RoutePointAtFraction(points, 0.72);
        const QPointF sp_st = WorldToScreen(QPointF(st_pt.x, st_pt.y));
        const double bw = 30.0;
        const double bh = 12.0;
        const QRectF badge_s(sp_st.x() - bw * 0.5, sp_st.y() - bh - 3.0, bw,
                             bh);
        painter->save();
        painter->resetTransform();
        painter->setPen(Qt::NoPen);
        painter->setBrush(SampleTimeBadgeColor(state.sample_time, theme_config_));
        painter->drawRoundedRect(badge_s, 2.0, 2.0);
        painter->setPen(Qt::white);
        QFont sf(QStringLiteral("Arial"));
        sf.setPixelSize(8);
        painter->setFont(sf);
        painter->drawText(badge_s, Qt::AlignCenter,
                          QString::fromUtf8(state.sample_time.c_str()));
        painter->restore();
      }

      if (state.visible_name && !state.name.empty() &&
          zoom_ * 10.0 >= theme_config_.text_lod_screen_px) {
        QFont lf(QStringLiteral("Arial"), 9);
        painter->setFont(lf);
        painter->setPen(label_col);
        const auto eff_off =
            canvas::core::ResolveEffectiveSignalLabelOffset(state, points);
        const QPointF lbl_pos(mid.x + eff_off.first * inv_zoom,
                              mid.y + eff_off.second * inv_zoom);
        painter->drawText(lbl_pos, QString::fromUtf8(state.name.c_str()));
        for (const auto& extra : state.extra_labels) {
          const localroute::Point ep =
              RoutePointAtFraction(points, extra.second);
          painter->drawText(
              QPointF(ep.x + 4.0 * inv_zoom, ep.y - 6.0 * inv_zoom),
              QString::fromUtf8(extra.first.c_str()));
        }
      }

      if (canvas_model_.show_signal_dimensions() && state.signal_dimension > 1 &&
          zoom_ * 9.0 >= theme_config_.text_lod_screen_px) {
        const auto dim_pts =
            canvas::core::ComputeSignalDimensionAnchors(points, inv_zoom);
        if (!dim_pts.empty()) {
          const QString dim_text = QString::number(state.signal_dimension);
          const double pw =
              std::max(12.0, static_cast<double>(dim_text.size()) * 6.5 + 5.0);
          constexpr double kPh = 12.0;
          QFont df(QStringLiteral("Arial"));
          df.setPixelSize(9);
          for (const canvas::core::SignalDimensionAnchor& dp : dim_pts) {
            const QPointF sp = WorldToScreen(QPointF(dp.point.x, dp.point.y));
            const double bx = dp.is_vertical ? (sp.x() + 4.0) : (sp.x() - pw * 0.5);
            const double by = dp.is_vertical
                                  ? (sp.y() - kPh * 0.5)
                                  : (dp.is_target_end ? (sp.y() - kPh - 5.0)
                                                      : (sp.y() - kPh * 0.5 - 2.0));
            const QRectF badge_s(bx, by, pw, kPh);
            painter->save();
            painter->resetTransform();
            painter->setPen(QPen(QColor(148, 163, 184, 190), 0.9));
            painter->setBrush(QColor(248, 250, 252, 232));
            painter->drawRoundedRect(badge_s, 2.5, 2.5);
            painter->setFont(df);
            painter->setPen(TokenColor(theme_config_.block_border));
            painter->drawText(badge_s, Qt::AlignCenter, dim_text);
            painter->restore();
          }
        }
      }
    }
  }

  draw_arrows_phase(ArrowPass::kNormalFill);
  if (st.draw_solder && !st.normal_solder_joints.empty()) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setPen(Qt::NoPen);
    painter->setBrush(faded_wire_color);
    const double dot_r =
        zoom_ < 0.5 ? 2.0 * inv_zoom : 3.0 / std::clamp(zoom_, 0.4, 1.5);
    for (const localroute::Point pt : st.normal_solder_joints) {
      painter->drawEllipse(QPointF(pt.x, pt.y), dot_r, dot_r);
    }
  }

  // Two-pass highlighted signal rendering:
  // Pass 1: ALL outer blue halos (wires + custom wires + arrowheads + solder).
  // Pass 2: ALL inner cores & arrowhead fills on top so cores enter cleanly.
  painter->setRenderHint(QPainter::Antialiasing, false);
  if (st.draw_crossings &&
      (!gap_fades_[2].empty() || !gap_fades_[3].empty() ||
       !gap_fades_[5].empty() || !gap_fades_[6].empty() ||
       !gap_fades_[7].empty() || !gap_fades_[8].empty())) {
    DrawBucketGapFades(painter, 2, hi_valid_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 3, hi_display_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 5, hi_warn_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 6, ref_hi_valid_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 7, ref_hi_display_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 8, ref_hi_warn_pen, st.total_gap_fades);
  }
  draw_round_halo_segs(render_hi_valid_segs_, sel_color, hi_halo_w,
                       &render_seg_flat_caps_[2]);
  if (!render_hi_pending_segs_.isEmpty()) {
    painter->setPen(hi_pending_pen);
    painter->drawLines(render_hi_pending_segs_);
  }
  draw_round_halo_segs(
      render_hi_display_segs_,
      highlight_fallback_ ? QColor(230, 126, 34) : sel_color, hi_halo_w,
      &render_seg_flat_caps_[3]);
  if (!render_hi_warn_segs_.isEmpty()) {
    painter->setPen(hi_warn_pen);
    painter->drawLines(render_hi_warn_segs_);
  }
  draw_hops(2, hi_valid_pen);
  draw_hops(3, hi_display_pen);
  draw_hops(5, hi_warn_pen);

  draw_round_halo_segs(render_ref_hi_valid_segs_, sel_color, ref_hi_halo_w,
                       &render_seg_flat_caps_[6]);
  if (!render_ref_hi_pending_segs_.isEmpty()) {
    painter->setPen(ref_hi_pending_pen);
    painter->drawLines(render_ref_hi_pending_segs_);
  }
  draw_round_halo_segs(
      render_ref_hi_display_segs_,
      highlight_fallback_ ? QColor(230, 126, 34) : sel_color, ref_hi_halo_w,
      &render_seg_flat_caps_[7]);
  if (!render_ref_hi_warn_segs_.isEmpty()) {
    painter->setPen(ref_hi_warn_pen);
    painter->drawLines(render_ref_hi_warn_segs_);
  }
  draw_hops(6, ref_hi_valid_pen);
  draw_hops(7, ref_hi_display_pen);
  draw_hops(8, ref_hi_warn_pen);

  for (const DeferredCustomWire& cw : deferred_selected_custom) {
    draw_custom_wire_pass(cw.points, /*selected=*/true, cw.is_ref_trunk,
                          cw.has_arrow, cw.state, cw.orig_col, true, false);
  }
  draw_arrows_phase(ArrowPass::kHighlightHalo);

  const double hi_dot_r =
      zoom_ < 0.5 ? 2.0 * inv_zoom : 3.0 / std::clamp(zoom_, 0.4, 1.5);
  const double hi_halo_r = hi_dot_r + 1.5 * inv_zoom;
  if (st.draw_solder && !st.hi_solder_joints.empty()) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setPen(Qt::NoPen);
    painter->setBrush(sel_color);
    for (const localroute::Point pt : st.hi_solder_joints) {
      painter->drawEllipse(QPointF(pt.x, pt.y), hi_halo_r, hi_halo_r);
    }
  }

  // Pass 2: pixel-aligned pure 1.0px cores centered inside all highlighted halos.
  painter->setRenderHint(QPainter::Antialiasing, false);
  if (st.draw_crossings &&
      (!gap_fades_[2].empty() || !gap_fades_[3].empty() ||
       !gap_fades_[5].empty() || !gap_fades_[6].empty() ||
       !gap_fades_[7].empty() || !gap_fades_[8].empty())) {
    DrawBucketGapFades(painter, 2, valid_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 3, display_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 5, warn_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 6, valid_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 7, display_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 8, warn_pen, st.total_gap_fades);
  }
  const QColor core_black = TokenColor(theme_config_.block_border);
  draw_crisp_ortho_segs(render_hi_valid_segs_, core_black, 1, false);
  if (!render_hi_pending_segs_.isEmpty()) {
    painter->setPen(pending_pen);
    painter->drawLines(render_hi_pending_segs_);
  }
  draw_crisp_ortho_segs(
      render_hi_display_segs_,
      highlight_fallback_ ? QColor(230, 126, 34) : core_black,
      highlight_fallback_ ? 2 : 1, false);
  if (!render_hi_warn_segs_.isEmpty()) {
    painter->setPen(warn_pen);
    painter->drawLines(render_hi_warn_segs_);
  }
  draw_crisp_ortho_segs(render_ref_hi_valid_segs_, core_black, 1, false);
  if (!render_ref_hi_pending_segs_.isEmpty()) {
    painter->setPen(pending_pen);
    painter->drawLines(render_ref_hi_pending_segs_);
  }
  draw_crisp_ortho_segs(
      render_ref_hi_display_segs_,
      highlight_fallback_ ? QColor(230, 126, 34) : core_black,
      highlight_fallback_ ? 2 : 1, false);
  if (!render_ref_hi_warn_segs_.isEmpty()) {
    painter->setPen(warn_pen);
    painter->drawLines(render_ref_hi_warn_segs_);
  }
  draw_hops(2, valid_pen);
  draw_hops(3, display_pen);
  draw_hops(5, warn_pen);
  draw_hops(6, valid_pen);
  draw_hops(7, display_pen);
  draw_hops(8, warn_pen);

  for (const DeferredCustomWire& cw : deferred_selected_custom) {
    draw_custom_wire_pass(cw.points, /*selected=*/true, cw.is_ref_trunk,
                          cw.has_arrow, cw.state, cw.orig_col, false, true);
  }
  draw_arrows_phase(ArrowPass::kHighlightCore);

  if (st.draw_solder && !st.hi_solder_joints.empty()) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setPen(Qt::NoPen);
    painter->setBrush(TokenColor(theme_config_.block_border));
    for (const localroute::Point pt : st.hi_solder_joints) {
      painter->drawEllipse(QPointF(pt.x, pt.y), hi_dot_r, hi_dot_r);
    }
  }
  visible_conn_count_ = st.drawn_conns;

  if (!IsMarqueeBackdropPass()) DrawDanglingSignals(painter);
}

void CanvasWidget::DrawDanglingSignals(QPainter* painter) {
  const auto& all_blocks = ActiveView().all_blocks();
  const double inv_zoom = 1.0 / std::max(zoom_, 0.05);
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
    for (const localroute::Point& pt : points) path << QPointF(pt.x, pt.y);
    const QColor dang_col =
        selected ? TokenColor(theme_config_.reference)
                 : canvas::render::ApplyBlockBorderZoomFade(
                       TokenColor(theme_config_.dangling_signal), zoom_);
    QPen dangling_pen(
        dang_col,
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
        QPointF(free_end.x - dx * cs + tx * cs, free_end.y - dy * cs + ty * cs),
        QPointF(free_end.x, free_end.y),
        QPointF(free_end.x - dx * cs - tx * cs, free_end.y - dy * cs - ty * cs),
    };
    painter->setRenderHint(QPainter::Antialiasing, true);
    QPen chev_pen(dang_col, selected ? 2.0 : 1.4, Qt::SolidLine, Qt::RoundCap,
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
