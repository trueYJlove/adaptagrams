#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QPolygonF>
#include <QVector>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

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
  QPen valid_pen(TokenColor(theme_config_.block_border),
                 theme_config_.scalar_wire_world_px);
  valid_pen.setCapStyle(Qt::FlatCap);
  valid_pen.setJoinStyle(Qt::MiterJoin);
  valid_pen.setCosmetic(true);
  QPen pending_pen(
      st.low_detail ? QColor(115, 134, 158, 140) : QColor(115, 134, 158), 1.2,
      st.low_detail ? Qt::SolidLine : Qt::DashLine);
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
  QPen hi_warn_pen(TokenColor(theme_config_.dangling_signal), 2.4,
                   Qt::DashLine);
  hi_warn_pen.setCosmetic(true);

  DrawLayer2SignalsWires(painter, vp, &st);
  ResolveLayer2CrossingsAndGapFades(vp, &st);

  const auto& view = ActiveView();
  const auto& routes = view.all_routes();
  const auto& all_blocks = view.all_blocks();
  const auto& all_conns = view.all_conns();
  const double inv_zoom = st.inv_zoom;
  auto is_hi_bucket = [](int bucket) {
    return bucket == 2 || bucket == 3 || bucket == 5;
  };

  auto draw_arrows_filtered = [&](bool highlighted_only) {
    if (!st.draw_arrows || arrows_.empty()) return;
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
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setPen(Qt::NoPen);
    const double a_half_w = theme_config_.input_arrow_width_px * 0.5;
    const double tip_inset =
        highlighted_only
            ? 0.0
            : std::min(theme_config_.arrow_tip_inset_px * inv_zoom, 1.2);
    for (const ArrowHead& ah : arrows_) {
      if (is_hi_bucket(ah.bucket) != highlighted_only) continue;
      const CanvasSignalState* signal = canvas_model_.FindSignal(ah.conn_id);
      if (signal && signal->type == SignalType::kPhysical) {
        continue;
      }
      switch (ah.bucket) {
        case 0: {
          const QColor src_fg =
              SourceBlockFgColor(canvas_model_, all_conns, ah.conn_id);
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
      const double bx = tx - ah.dx * st.arrow_len;
      const double by = ty - ah.dy * st.arrow_len;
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

  if (st.draw_crossings &&
      (!gap_fades_[0].empty() || !gap_fades_[1].empty() ||
       !gap_fades_[4].empty())) {
    DrawBucketGapFades(painter, 0, valid_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 1, display_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 4, warn_pen, st.total_gap_fades);
  }
  if (!render_valid_segs_.isEmpty()) {
    painter->setPen(valid_pen);
    painter->drawLines(render_valid_segs_);
  }
  if (!render_pending_segs_.isEmpty()) {
    painter->setPen(pending_pen);
    painter->drawLines(render_pending_segs_);
  }
  if (!render_display_segs_.isEmpty()) {
    painter->setPen(display_pen);
    painter->drawLines(render_display_segs_);
  }
  if (!render_warn_segs_.isEmpty()) {
    painter->setPen(warn_pen);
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
  draw_hops(0, valid_pen);
  draw_hops(1, display_pen);
  draw_hops(4, warn_pen);

  // Compiled signal styles, physical domain wires, signal names & micro-badges.
  if (!st.low_detail) {
    auto snap_ortho_pt = [&](localroute::Point p) {
      if (!st.crisp_1px) return p;
      return localroute::Point{CrispCoord(p.x), CrispCoord(p.y)};
    };
    auto append_offset_route = [&](QVector<QLineF>* lines,
                                   const std::vector<localroute::Point>& points,
                                   double offset) {
      for (std::size_t i = 1; i < points.size(); ++i) {
        localroute::Point a = snap_ortho_pt(points[i - 1]);
        localroute::Point b = snap_ortho_pt(points[i]);
        if (std::abs(a.y - b.y) <= 1e-6) {
          a.y += offset;
          b.y += offset;
        } else if (std::abs(a.x - b.x) <= 1e-6) {
          a.x += offset;
          b.x += offset;
        }
        if (std::abs(a.x - b.x) <= 1e-6) {
          if (a.x < vp.l || a.x > vp.r) continue;
          const double y0 = std::clamp(std::min(a.y, b.y), vp.t, vp.b);
          const double y1 = std::clamp(std::max(a.y, b.y), vp.t, vp.b);
          if (y0 < y1) lines->append(QLineF(a.x, y0, a.x, y1));
        } else if (std::abs(a.y - b.y) <= 1e-6) {
          if (a.y < vp.t || a.y > vp.b) continue;
          const double x0 = std::clamp(std::min(a.x, b.x), vp.l, vp.r);
          const double x1 = std::clamp(std::max(a.x, b.x), vp.l, vp.r);
          if (x0 < x1) lines->append(QLineF(x0, a.y, x1, a.y));
        } else if (localroute::Box(a, b).Intersects(vp)) {
          lines->append(QLineF(a.x, a.y, b.x, b.y));
        }
      }
    };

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

      const bool selected = highlighted_conns_.count(cid) != 0;
      const bool custom_style = IsCompiledCustomWire(
          canvas_model_, all_conns, cid,
          compilation_visual_preview_enabled_);
      const QColor default_col =
          src_fg.isValid() ? src_fg : TokenColor(theme_config_.block_border);
      const QColor base_col =
          selected ? TokenColor(theme_config_.reference)
                   : (bp_highlight_conn_id_ == cid
                          ? TokenColor(theme_config_.associated_element)
                          : default_col);

      if (custom_style && route_it->second.status == localroute::Status::kValid) {
        QColor color = base_col;
        Qt::PenStyle style = Qt::SolidLine;
        double width = theme_config_.scalar_wire_world_px;
        switch (state.type) {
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
                        : DomainColor(state.domain,
                                      physical_domains_color_enabled_,
                                      theme_config_);
            width = 1.6;
            break;
        }
        const double draw_w =
            (state.type == SignalType::kVirtualBus ||
             state.type == SignalType::kNonvirtualBus ||
             state.type == SignalType::kArrayBus)
                ? (selected ? 1.3 : width)
                : (selected ? 2.2 : width);
        QPen signal_pen(color, draw_w, style);
        signal_pen.setCapStyle(Qt::FlatCap);
        signal_pen.setJoinStyle(Qt::MiterJoin);
        signal_pen.setCosmetic(true);
        painter->setRenderHint(QPainter::Antialiasing,
                               state.is_diagonal_manual);
        painter->setPen(signal_pen);

        QVector<QLineF> signal_lines;
        const auto trim_it = selected ? st.trimmed_hi_routes.find(cid)
                                      : st.trimmed_hi_routes.end();
        const auto& points =
            (selected && trim_it != st.trimmed_hi_routes.end() &&
             trim_it->second.size() >= 2)
                ? trim_it->second
                : route_it->second.points;
        signal_lines.reserve(static_cast<int>(points.size()));
        if (state.type == SignalType::kVirtualBus) {
          const double offset = theme_config_.virtual_bus_offset_px * inv_zoom;
          append_offset_route(&signal_lines, points, -offset);
          painter->drawLines(signal_lines);
          signal_lines.clear();
          append_offset_route(&signal_lines, points, 0.0);
          QPen mid_dash(color, draw_w, Qt::DashLine);
          mid_dash.setCosmetic(true);
          painter->setPen(mid_dash);
          painter->drawLines(signal_lines);
          signal_lines.clear();
          append_offset_route(&signal_lines, points, offset);
          painter->setPen(signal_pen);
          painter->drawLines(signal_lines);
        } else if (state.type == SignalType::kNonvirtualBus) {
          const double offset = 1.2 * inv_zoom;
          QPen rail_pen(color, selected ? 1.5 : 1.3);
          rail_pen.setCapStyle(Qt::FlatCap);
          rail_pen.setCosmetic(true);
          painter->setPen(rail_pen);
          append_offset_route(&signal_lines, points, -offset);
          painter->drawLines(signal_lines);
          signal_lines.clear();
          append_offset_route(&signal_lines, points, offset);
          painter->drawLines(signal_lines);
        } else if (state.type == SignalType::kArrayBus) {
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
        painter->setPen(base_col);
        const QPointF lbl_pos(mid.x + state.label_dx * inv_zoom,
                              mid.y + state.label_dy * inv_zoom);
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

  draw_arrows_filtered(false);
  if (st.draw_solder && !st.normal_solder_joints.empty()) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setPen(Qt::NoPen);
    painter->setBrush(TokenColor(theme_config_.block_border));
    const double dot_r =
        zoom_ < 0.5 ? 2.0 * inv_zoom : 3.0 / std::clamp(zoom_, 0.4, 1.5);
    for (const localroute::Point pt : st.normal_solder_joints) {
      painter->drawEllipse(QPointF(pt.x, pt.y), dot_r, dot_r);
    }
  }

  painter->setRenderHint(QPainter::Antialiasing, st.high_detail);
  if (st.draw_crossings &&
      (!gap_fades_[2].empty() || !gap_fades_[3].empty() ||
       !gap_fades_[5].empty())) {
    DrawBucketGapFades(painter, 2, hi_valid_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 3, hi_display_pen, st.total_gap_fades);
    DrawBucketGapFades(painter, 5, hi_warn_pen, st.total_gap_fades);
  }
  if (!render_hi_valid_segs_.isEmpty()) {
    painter->setPen(hi_valid_pen);
    painter->drawLines(render_hi_valid_segs_);
  }
  if (!render_hi_pending_segs_.isEmpty()) {
    painter->setPen(hi_pending_pen);
    painter->drawLines(render_hi_pending_segs_);
  }
  if (!render_hi_display_segs_.isEmpty()) {
    painter->setPen(hi_display_pen);
    painter->drawLines(render_hi_display_segs_);
  }
  if (!render_hi_warn_segs_.isEmpty()) {
    painter->setPen(hi_warn_pen);
    painter->drawLines(render_hi_warn_segs_);
  }
  draw_hops(2, hi_valid_pen);
  draw_hops(3, hi_display_pen);
  draw_hops(5, hi_warn_pen);
  draw_arrows_filtered(true);
  if (st.draw_solder && !st.hi_solder_joints.empty()) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setPen(Qt::NoPen);
    painter->setBrush(TokenColor(theme_config_.reference));
    const double dot_r =
        zoom_ < 0.5 ? 2.0 * inv_zoom : 3.2 / std::clamp(zoom_, 0.4, 1.5);
    for (const localroute::Point pt : st.hi_solder_joints) {
      painter->drawEllipse(QPointF(pt.x, pt.y), dot_r, dot_r);
    }
  }
  visible_conn_count_ = st.drawn_conns;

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
        QPointF(free_end.x - dx * cs + tx * cs, free_end.y - dy * cs + ty * cs),
        QPointF(free_end.x, free_end.y),
        QPointF(free_end.x - dx * cs - tx * cs, free_end.y - dy * cs - ty * cs),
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
