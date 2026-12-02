#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>
#include <QVector>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_set>
#include <vector>

#include "canvas_geometry.h"
#include "canvas_render_helpers.h"
#include "canvas_widget.h"

using namespace canvas_geometry;
using namespace canvas_render_internal;

void CanvasWidget::DrawLayer2SignalsWires(QPainter* painter,
                                          const localroute::Rect& vp,
                                          Layer2RenderState* st) {
  const auto& view = ActiveView();
  const auto& routes = view.all_routes();
  const auto& all_blocks = view.all_blocks();
  const auto& all_conns = view.all_conns();
  const double inv_zoom = st->inv_zoom;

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
        for (const auto& pt : rit->second.points) poly << QPointF(pt.x, pt.y);
        painter->drawPolyline(poly);
      }
    };
    draw_trace_band(trace_state_.traced_conns,
                    TokenColor(theme_config_.trace_path));
    draw_trace_band(trace_state_.custom_conns,
                    TokenColor(theme_config_.trace_custom));
    for (int i = 0; i < static_cast<int>(trace_state_.candidate_conns.size());
         ++i) {
      const localroute::Id cid =
          trace_state_.candidate_conns[static_cast<std::size_t>(i)];
      const auto rit = routes.find(cid);
      if (rit == routes.end() || rit->second.points.size() < 2) continue;
      QColor c = TokenColor(theme_config_.trace_candidate);
      if (i == trace_state_.active_candidate_idx) c = c.lighter(115);
      painter->setPen(
          QPen(c, (i == trace_state_.active_candidate_idx ? 6.0 : 4.0) * inv_zoom,
               Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
      QPolygonF poly;
      for (const auto& pt : rit->second.points) poly << QPointF(pt.x, pt.y);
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
      for (const auto& pt : rit->second.points) poly << QPointF(pt.x, pt.y);
      painter->drawPolyline(poly);
    }
    painter->setRenderHint(QPainter::Antialiasing, false);
  }

  render_valid_segs_.clear();
  render_pending_segs_.clear();
  render_display_segs_.clear();
  render_warn_segs_.clear();
  render_hi_valid_segs_.clear();
  render_hi_pending_segs_.clear();
  render_hi_display_segs_.clear();
  render_hi_warn_segs_.clear();

  std::vector<localroute::Id> visible_conn_ids;
  if (st->draw_solder) {
    visible_conn_ids.reserve(512);
  }
  vis_h_.clear();
  vis_v_.clear();
  for (auto& caps : gap_fades_) {
    caps.clear();
  }
  if (st->draw_crossings) {
    vis_h_.reserve(1024);
    vis_v_.reserve(1024);
  }
  arrows_.clear();
  if (st->draw_arrows) {
    arrows_.reserve(512);
  }
  std::vector<localroute::Id> top_highlight;
  top_highlight.reserve(highlighted_conns_.size());

  auto snap_ortho_pt = [&](localroute::Point p) {
    if (!st->crisp_1px) return p;
    return localroute::Point{CrispCoord(p.x), CrispCoord(p.y)};
  };

  auto record_arrow = [&](int bucket, localroute::Id conn_id,
                          const std::vector<localroute::Point>& pts) {
    if (!st->draw_arrows || pts.size() < 2) return;
    const CanvasSignalState signal = ResolveRenderSignal(
        canvas_model_, conn_id, compilation_visual_preview_enabled_);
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
        return &render_valid_segs_;
      case 1:
        return &render_display_segs_;
      case 2:
        return &render_hi_valid_segs_;
      case 3:
        return &render_hi_display_segs_;
      case 4:
        return &render_warn_segs_;
      default:
        return &render_hi_warn_segs_;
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

  auto collect_custom_crossing = [&](int bucket, const localroute::Conn& conn,
                                     const std::vector<localroute::Point>& pts) {
    if (!st->draw_crossings) return;
    for (std::size_t j = 1; j < pts.size(); ++j) {
      const localroute::Point p0 = snap_ortho_pt(pts[j - 1]);
      const localroute::Point p1 = snap_ortho_pt(pts[j]);
      if (cut_vertical && std::abs(p0.y - p1.y) <= 1e-6 &&
          p0.y >= vp.t && p0.y <= vp.b) {
        const double x0 = std::clamp(std::min(p0.x, p1.x), vp.l, vp.r);
        const double x1 = std::clamp(std::max(p0.x, p1.x), vp.l, vp.r);
        if (x0 < x1) vis_h_.push_back({x0, x1, p0.y, conn.src, conn.sp, bucket});
      } else if (!cut_vertical && std::abs(p0.x - p1.x) <= 1e-6 &&
                 p0.x >= vp.l && p0.x <= vp.r) {
        const double y0 = std::clamp(std::min(p0.y, p1.y), vp.t, vp.b);
        const double y1 = std::clamp(std::max(p0.y, p1.y), vp.t, vp.b);
        if (y0 < y1) vis_v_.push_back({p0.x, y0, y1, conn.src, conn.sp, bucket});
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
    if (st->draw_arrows && b.x >= vp.l - 12.0 && b.x <= vp.r + 12.0 &&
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

  auto process_routed_conn = [&](localroute::Id cid, int valid_bucket,
                                 int warn_bucket, int fallback_bucket) {
    const auto rit = routes.find(cid);
    if (rit == routes.end() || rit->second.points.size() < 2) return;
    const auto& pts = rit->second.points;
    const int bucket =
        (rit->second.status == localroute::Status::kValid)
            ? valid_bucket
            : ((rit->second.user_modified &&
                rit->second.status == localroute::Status::kDisplayOnly)
                   ? warn_bucket
                   : fallback_bucket);
    if (st->low_detail) {
      const double min_seg_world = 0.75 * inv_zoom;
      QVector<QLineF>* dst = bucket_lines(bucket);
      for (std::size_t j = 1; j < pts.size(); ++j) {
        if (std::abs(pts[j].x - pts[j - 1].x) +
                std::abs(pts[j].y - pts[j - 1].y) <
            min_seg_world) {
          continue;
        }
        append_clipped(dst, pts[j - 1], pts[j]);
      }
      return;
    }
    record_arrow(bucket, cid, pts);
    const auto cit = all_conns.find(cid);
    if (cit == all_conns.end()) return;
    const bool drawn_custom_later =
        IsCompiledCustomWire(canvas_model_, all_conns, cid,
                             compilation_visual_preview_enabled_) &&
        rit->second.status == localroute::Status::kValid;
    if (drawn_custom_later) {
      collect_custom_crossing(bucket, cit->second, pts);
      return;
    }
    for (std::size_t j = 1; j < pts.size(); ++j) {
      if (st->draw_crossings) {
        append_crossing_candidate(bucket, cit->second, pts[j - 1], pts[j]);
      } else {
        append_clipped(bucket_lines(bucket), pts[j - 1], pts[j]);
      }
    }
  };

  auto maybe_record_overlay = [&](localroute::Id cid) {
    if (st->low_detail) return;
    if (compilation_visual_preview_enabled_) {
      st->visible_overlay_conns.push_back(cid);
      return;
    }
    if (SourceBlockFgColor(canvas_model_, all_conns, cid).isValid()) {
      st->visible_overlay_conns.push_back(cid);
      return;
    }
    if (const CanvasSignalState* raw = canvas_model_.FindSignal(cid)) {
      if (raw->is_diagonal_manual || raw->type != SignalType::kScalar ||
          (raw->visible_name && !raw->name.empty())) {
        st->visible_overlay_conns.push_back(cid);
      }
    }
  };

  auto handle_normal_entry = [&](const CachedRoute& entry) {
    if (!entry.bounds.Intersects(vp)) return;
    if (st->low_detail && (entry.bounds.r - entry.bounds.l) < 0.5 * inv_zoom &&
        (entry.bounds.b - entry.bounds.t) < 0.5 * inv_zoom) {
      return;
    }
    ++st->drawn_conns;
    if (st->draw_solder) visible_conn_ids.push_back(entry.id);
    if (entry.status == localroute::Status::kPending) {
      append_pending_wire(entry.id, 6, &render_pending_segs_);
    } else {
      process_routed_conn(entry.id, 0, 4, 1);
      maybe_record_overlay(entry.id);
    }
  };

  if (route_cache_.size() > 1024 && zoom_ >= 0.20) {
    const std::vector<localroute::Id> spatial_cids = route_spatial_index_.Query(vp);
    for (localroute::Id cid : spatial_cids) {
      if (highlighted_conns_.count(cid)) continue;
      const auto idx_it = route_cache_index_.find(cid);
      if (idx_it == route_cache_index_.end()) continue;
      handle_normal_entry(route_cache_[idx_it->second]);
    }
    for (localroute::Id cid : highlighted_conns_) {
      const auto idx_it = route_cache_index_.find(cid);
      if (idx_it == route_cache_index_.end()) continue;
      top_highlight.push_back(cid);
      if (st->draw_solder && route_cache_[idx_it->second].bounds.Intersects(vp)) {
        visible_conn_ids.push_back(cid);
      }
    }
  } else {
    for (const auto& entry : route_cache_) {
      if (highlighted_conns_.count(entry.id)) {
        top_highlight.push_back(entry.id);
        if (st->draw_solder && entry.bounds.Intersects(vp)) {
          visible_conn_ids.push_back(entry.id);
        }
        continue;
      }
      handle_normal_entry(entry);
    }
  }

  for (localroute::Id cid : top_highlight) {
    ++st->drawn_conns;
    const auto rit = routes.find(cid);
    if (rit == routes.end() ||
        rit->second.status == localroute::Status::kPending ||
        rit->second.points.empty()) {
      append_pending_wire(cid, 2, &render_hi_pending_segs_);
    } else {
      process_routed_conn(cid, 2, 5, 3);
      maybe_record_overlay(cid);
    }
  }

  if (st->draw_solder && !visible_conn_ids.empty()) {
    std::vector<localroute::Id> normal_vis_conn_ids;
    std::vector<localroute::Id> hi_vis_conn_ids;
    if (highlighted_conns_.empty()) {
      normal_vis_conn_ids = std::move(visible_conn_ids);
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
        normal_vis_conn_ids = std::move(visible_conn_ids);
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
      st->normal_solder_joints = view.ComputeSolderJoints(normal_vis_conn_ids);
    }
    if (!hi_vis_conn_ids.empty()) {
      st->hi_solder_joints = view.ComputeSolderJoints(hi_vis_conn_ids);
    }
  }
}
