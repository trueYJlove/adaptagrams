#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>
#include <QVector>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <utility>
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

  render_valid_segs_.clear();
  render_pending_segs_.clear();
  render_display_segs_.clear();
  render_warn_segs_.clear();
  render_hi_valid_segs_.clear();
  render_hi_pending_segs_.clear();
  render_hi_display_segs_.clear();
  render_hi_warn_segs_.clear();
  render_ref_hi_valid_segs_.clear();
  render_ref_hi_pending_segs_.clear();
  render_ref_hi_display_segs_.clear();
  render_ref_hi_warn_segs_.clear();
  for (auto& fcs : render_seg_flat_caps_) {
    fcs.clear();
  }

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

  std::unordered_map<localroute::Id, std::uint64_t> conn_net_ids;
  if (!st->low_detail &&
      (st->draw_crossings || st->draw_solder || !highlighted_conns_.empty())) {
    conn_net_ids = canvas::core::BuildConnectionNetIds(all_conns, &canvas_model_);
  }
  auto net_key_of = [&](const localroute::Conn& c) -> std::uint64_t {
    const auto nit = conn_net_ids.find(c.id);
    if (nit != conn_net_ids.end()) return nit->second;
    return (static_cast<std::uint64_t>(c.src) << 32) |
           static_cast<std::uint64_t>(c.sp);
  };

  auto snap_ortho_pt = [&](localroute::Point p) { return p; };

  auto record_arrow = [&](int bucket, localroute::Id conn_id,
                          const std::vector<localroute::Point>& pts) {
    if (!st->draw_arrows || pts.size() < 2) return;
    const CanvasSignalState signal = ResolveRenderSignal(
        canvas_model_, conn_id, compilation_visual_preview_enabled_);
    if (signal.type == SignalType::kPhysical) {
      return;
    }
    const localroute::Point tip = pts.back();
    if (tip.x < vp.l - 12.0 || tip.x > vp.r + 12.0 || tip.y < vp.t - 12.0 ||
        tip.y > vp.b + 12.0) {
      return;
    }
    const bool is_ref = (bucket == 6 || bucket == 7 || bucket == 8);
    for (std::size_t k = pts.size() - 1; k > 0; --k) {
      const double dx = tip.x - pts[k - 1].x;
      const double dy = tip.y - pts[k - 1].y;
      const double len = std::hypot(dx, dy);
      if (len > 1e-6) {
        arrows_.push_back(
            {conn_id, tip.x, tip.y, dx / len, dy / len, bucket, is_ref, len});
        return;
      }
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
      case 5:
        return &render_hi_warn_segs_;
      case 6:
        return &render_ref_hi_valid_segs_;
      case 7:
        return &render_ref_hi_display_segs_;
      default:
        return &render_ref_hi_warn_segs_;
    }
  };

  auto append_clipped = [&](QVector<QLineF>* dst, localroute::Point p0,
                            localroute::Point p1,
                            std::vector<std::uint8_t>* dst_flat_caps = nullptr,
                            std::uint8_t flat_caps = 0) {
    p0 = snap_ortho_pt(p0);
    p1 = snap_ortho_pt(p1);
    if (std::abs(p0.x - p1.x) <= 1e-6) {
      if (p0.x < vp.l || p0.x > vp.r) return;
      const double min_y = std::min(p0.y, p1.y);
      const double max_y = std::max(p0.y, p1.y);
      const double y0 = std::clamp(min_y, vp.t, vp.b);
      const double y1 = std::clamp(max_y, vp.t, vp.b);
      if (y0 < y1) {
        dst->append(QLineF(p0.x, y0, p0.x, y1));
        if (dst_flat_caps) {
          std::uint8_t out_fc = 0;
          if ((flat_caps & 1) && std::abs(y0 - min_y) <= 1e-6) out_fc |= 1;
          if ((flat_caps & 2) && std::abs(y1 - max_y) <= 1e-6) out_fc |= 2;
          dst_flat_caps->push_back(out_fc);
        }
      }
    } else if (std::abs(p0.y - p1.y) <= 1e-6) {
      if (p0.y < vp.t || p0.y > vp.b) return;
      const double min_x = std::min(p0.x, p1.x);
      const double max_x = std::max(p0.x, p1.x);
      const double x0 = std::clamp(min_x, vp.l, vp.r);
      const double x1 = std::clamp(max_x, vp.l, vp.r);
      if (x0 < x1) {
        dst->append(QLineF(x0, p0.y, x1, p0.y));
        if (dst_flat_caps) {
          std::uint8_t out_fc = 0;
          if ((flat_caps & 1) && std::abs(x0 - min_x) <= 1e-6) out_fc |= 1;
          if ((flat_caps & 2) && std::abs(x1 - max_x) <= 1e-6) out_fc |= 2;
          dst_flat_caps->push_back(out_fc);
        }
      }
    } else if (localroute::Box(p0, p1).Intersects(vp)) {
      dst->append(QLineF(p0.x, p0.y, p1.x, p1.y));
      if (dst_flat_caps) {
        dst_flat_caps->push_back(flat_caps);
      }
    }
  };

  const bool cut_vertical =
      interaction_config_.crossing_vertical_under_horizontal;
  auto append_crossing_candidate = [&](int bucket, const localroute::Conn& conn,
                                       localroute::Point p0,
                                       localroute::Point p1,
                                       std::uint8_t flat_caps = 0) {
    p0 = snap_ortho_pt(p0);
    p1 = snap_ortho_pt(p1);
    QVector<QLineF>* dst = bucket_lines(bucket);
    auto& dst_fc = render_seg_flat_caps_[static_cast<std::size_t>(bucket)];
    if (std::abs(p0.x - p1.x) <= 1e-6) {
      if (p0.x < vp.l || p0.x > vp.r) return;
      const double min_y = std::min(p0.y, p1.y);
      const double max_y = std::max(p0.y, p1.y);
      const double y0 = std::clamp(min_y, vp.t, vp.b);
      const double y1 = std::clamp(max_y, vp.t, vp.b);
      if (y0 < y1) {
        std::uint8_t out_fc = 0;
        if ((flat_caps & 1) && std::abs(y0 - min_y) <= 1e-6) out_fc |= 1;
        if ((flat_caps & 2) && std::abs(y1 - max_y) <= 1e-6) out_fc |= 2;
        if (!cut_vertical) {
          dst->append(QLineF(p0.x, y0, p0.x, y1));
          dst_fc.push_back(out_fc);
        }
        vis_v_.push_back({p0.x, y0, y1, conn.src, conn.sp, net_key_of(conn),
                          bucket, out_fc});
      }
    } else if (std::abs(p0.y - p1.y) <= 1e-6) {
      if (p0.y < vp.t || p0.y > vp.b) return;
      const double min_x = std::min(p0.x, p1.x);
      const double max_x = std::max(p0.x, p1.x);
      const double x0 = std::clamp(min_x, vp.l, vp.r);
      const double x1 = std::clamp(max_x, vp.l, vp.r);
      if (x0 < x1) {
        std::uint8_t out_fc = 0;
        if ((flat_caps & 1) && std::abs(x0 - min_x) <= 1e-6) out_fc |= 1;
        if ((flat_caps & 2) && std::abs(x1 - max_x) <= 1e-6) out_fc |= 2;
        if (cut_vertical) {
          dst->append(QLineF(x0, p0.y, x1, p0.y));
          dst_fc.push_back(out_fc);
        }
        vis_h_.push_back({x0, x1, p0.y, conn.src, conn.sp, net_key_of(conn),
                          bucket, out_fc});
      }
    } else if (localroute::Box(p0, p1).Intersects(vp)) {
      dst->append(QLineF(p0.x, p0.y, p1.x, p1.y));
      dst_fc.push_back(flat_caps);
    }
  };

  auto collect_custom_crossing = [&](int bucket, const localroute::Conn& conn,
                                     const std::vector<localroute::Point>& pts) {
    if (!st->draw_crossings) return;
    const std::uint64_t nk = net_key_of(conn);
    for (std::size_t j = 1; j < pts.size(); ++j) {
      const localroute::Point p0 = snap_ortho_pt(pts[j - 1]);
      const localroute::Point p1 = snap_ortho_pt(pts[j]);
      if (cut_vertical && std::abs(p0.y - p1.y) <= 1e-6 &&
          p0.y >= vp.t && p0.y <= vp.b) {
        const double x0 = std::clamp(std::min(p0.x, p1.x), vp.l, vp.r);
        const double x1 = std::clamp(std::max(p0.x, p1.x), vp.l, vp.r);
        if (x0 < x1) vis_h_.push_back({x0, x1, p0.y, conn.src, conn.sp, nk, bucket});
      } else if (!cut_vertical && std::abs(p0.x - p1.x) <= 1e-6 &&
                 p0.x >= vp.l && p0.x <= vp.r) {
        const double y0 = std::clamp(std::min(p0.y, p1.y), vp.t, vp.b);
        const double y1 = std::clamp(std::max(p0.y, p1.y), vp.t, vp.b);
        if (y0 < y1) vis_v_.push_back({p0.x, y0, y1, conn.src, conn.sp, nk, bucket});
      }
    }
  };

  const double unselected_tip_inset_px =
      std::min(theme_config_.arrow_tip_inset_px, 1.2 * zoom_);
  const double unselected_arrow_trim =
      unselected_tip_inset_px * inv_zoom + 0.5 * st->arrow_len;

  auto append_pending_wire = [&](localroute::Id cid, int arrow_bucket,
                                 QVector<QLineF>* dst, bool is_ref) {
    const auto cit = all_conns.find(cid);
    if (cit == all_conns.end()) return;
    const auto& c = cit->second;
    const auto bit_src = all_blocks.find(c.src);
    const auto bit_dst = all_blocks.find(c.dst);
    if (bit_src == all_blocks.end() || bit_dst == all_blocks.end()) return;
    const localroute::Point a = PinPos(bit_src->second, c.sp);
    const localroute::Point b = PinPos(bit_dst->second, c.dp);
    const CanvasSignalState pending_sig = ResolveRenderSignal(
        canvas_model_, cid, compilation_visual_preview_enabled_);
    const bool has_pending_arrow =
        st->draw_arrows && pending_sig.type != SignalType::kPhysical;
    const localroute::Point last_start =
        (a.x == b.x || a.y == b.y) ? a : localroute::Point{b.x, a.y};
    const double last_len = std::hypot(b.x - last_start.x, b.y - last_start.y);
    if (has_pending_arrow && b.x >= vp.l - 12.0 && b.x <= vp.r + 12.0 &&
        b.y >= vp.t - 12.0 && b.y <= vp.b + 12.0) {
      localroute::Point in_dir{1.0, 0.0};
      if (a.x == b.x) {
        in_dir = {0.0, b.y >= a.y ? 1.0 : -1.0};
      } else if (a.y == b.y) {
        in_dir = {b.x >= a.x ? 1.0 : -1.0, 0.0};
      } else {
        in_dir = {0.0, b.y >= a.y ? 1.0 : -1.0};
      }
      arrows_.push_back({cid, b.x, b.y, in_dir.x, in_dir.y, arrow_bucket,
                         is_ref, last_len});
    }
    const bool is_pending_hi = (arrow_bucket == 2 || arrow_bucket == 6);
    const double pending_trim_len =
        is_pending_hi ? st->arrow_len : unselected_arrow_trim;
    auto trimmed_end = [&](localroute::Point p0, localroute::Point p1,
                           bool* emit_seg) -> localroute::Point {
      *emit_seg = true;
      if (!has_pending_arrow) return p1;
      const double dx = p1.x - p0.x;
      const double dy = p1.y - p0.y;
      const double seg_len = std::hypot(dx, dy);
      if (seg_len <= pending_trim_len + 1e-6) {
        *emit_seg = false;
        return p1;
      }
      return {p1.x - (dx / seg_len) * pending_trim_len,
              p1.y - (dy / seg_len) * pending_trim_len};
    };
    if (a.x == b.x || a.y == b.y) {
      bool emit_seg = true;
      const localroute::Point b_end = trimmed_end(a, b, &emit_seg);
      if (emit_seg) append_clipped(dst, a, b_end);
    } else {
      const localroute::Point corner{b.x, a.y};
      append_clipped(dst, a, corner);
      bool emit_seg = true;
      const localroute::Point b_end = trimmed_end(corner, b, &emit_seg);
      if (emit_seg) append_clipped(dst, corner, b_end);
    }
  };

  auto process_routed_conn = [&](localroute::Id cid, int valid_bucket,
                                 int warn_bucket, int fallback_bucket,
                                 const std::vector<localroute::Point>* override_pts =
                                     nullptr,
                                 bool emit_arrow = true) {
    const auto rit = routes.find(cid);
    if (rit == routes.end()) return;
    const auto& pts = (override_pts && override_pts->size() >= 2)
                          ? *override_pts
                          : rit->second.points;
    if (pts.size() < 2) return;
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
    if (emit_arrow) record_arrow(bucket, cid, pts);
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
    const bool is_hi =
        bucket == 2 || bucket == 3 || bucket == 5 || bucket == 6 ||
        bucket == 7 || bucket == 8;
    const bool is_phys =
        ResolveRenderSignal(canvas_model_, cid,
                            compilation_visual_preview_enabled_)
            .type == SignalType::kPhysical;
    const bool trim_arrow_end =
        emit_arrow && st->draw_arrows && !st->low_detail && !is_phys;
    const double trim_len = is_hi ? st->arrow_len : unselected_arrow_trim;
    std::size_t last_j = pts.size();
    double last_len = 0.0;
    double last_ux = 1.0;
    double last_uy = 0.0;
    if (trim_arrow_end) {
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
    const bool do_trim = trim_arrow_end && last_j < pts.size();
    auto& bucket_fc = render_seg_flat_caps_[static_cast<std::size_t>(bucket)];
    for (std::size_t j = 1; j < pts.size(); ++j) {
      if (do_trim && j > last_j) break;
      const localroute::Point p0 = pts[j - 1];
      localroute::Point p1 = pts[j];
      std::uint8_t seg_fc = 0;
      if (do_trim && j == last_j) {
        if (last_len <= trim_len + 1e-6) continue;
        p1 = {pts.back().x - last_ux * trim_len,
              pts.back().y - last_uy * trim_len};
        if (std::abs(p0.y - p1.y) <= 1e-6) {
          seg_fc = (last_ux > 0.0) ? 2 : 1;
        } else if (std::abs(p0.x - p1.x) <= 1e-6) {
          seg_fc = (last_uy > 0.0) ? 2 : 1;
        } else {
          seg_fc = 2;
        }
      }
      if (st->draw_crossings) {
        append_crossing_candidate(bucket, cit->second, p0, p1, seg_fc);
      } else {
        append_clipped(bucket_lines(bucket), p0, p1, &bucket_fc, seg_fc);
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
          raw->logged || raw->test_point ||
          raw->breakpoint != BreakpointState::kNone ||
          !raw->sample_time.empty() ||
          (canvas_model_.show_signal_dimensions() &&
           raw->signal_dimension > 1) ||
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
      append_pending_wire(entry.id, 9, &render_pending_segs_, false);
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

  last_trimmed_hi_conns_.clear();
  st->trimmed_hi_routes.clear();
  std::unordered_map<std::uint64_t,
                     std::vector<const std::vector<localroute::Point>*>>
      unselected_by_net;
  if (!top_highlight.empty() && !st->low_detail) {
    std::unordered_set<std::uint64_t> hi_net_keys;
    for (localroute::Id cid : top_highlight) {
      const auto cit = all_conns.find(cid);
      if (cit != all_conns.end()) {
        hi_net_keys.insert(net_key_of(cit->second));
      }
    }
    for (const auto& ckv : all_conns) {
      if (highlighted_conns_.count(ckv.first)) continue;
      const std::uint64_t nk = net_key_of(ckv.second);
      if (!hi_net_keys.count(nk)) continue;
      const auto rit = routes.find(ckv.first);
      if (rit != routes.end() && rit->second.points.size() >= 2 &&
          rit->second.status != localroute::Status::kPending) {
        unselected_by_net[nk].push_back(&rit->second.points);
      }
    }
  }

  auto trim_highlighted_route =
      [](const std::vector<localroute::Point>& pts,
         const std::vector<const std::vector<localroute::Point>*>& un_sibs,
         std::vector<localroute::Point>* out_trimmed) -> bool {
    if (pts.size() < 2 || un_sibs.empty()) return false;
    std::vector<double> cum_len(pts.size(), 0.0);
    for (std::size_t i = 1; i < pts.size(); ++i) {
      cum_len[i] = cum_len[i - 1] +
                   std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    }
    const double total_len = cum_len.back();
    if (total_len <= 1e-4) return false;
    std::vector<std::pair<double, double>> intervals;
    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
      const localroute::Point& a = pts[i];
      const localroute::Point& b = pts[i + 1];
      const double seg_len = cum_len[i + 1] - cum_len[i];
      if (seg_len <= 1e-6) continue;
      const bool a_h = std::abs(a.y - b.y) <= 1e-3;
      const bool a_v = std::abs(a.x - b.x) <= 1e-3;
      if (!a_h && !a_v) continue;
      for (const auto* sib_pts : un_sibs) {
        for (std::size_t j = 0; j + 1 < sib_pts->size(); ++j) {
          const localroute::Point& c = (*sib_pts)[j];
          const localroute::Point& d = (*sib_pts)[j + 1];
          if (a_h && std::abs(c.y - d.y) <= 1e-3 &&
              std::abs(a.y - c.y) <= 1e-2) {
            const double lo =
                std::max(std::min(a.x, b.x), std::min(c.x, d.x));
            const double hi =
                std::min(std::max(a.x, b.x), std::max(c.x, d.x));
            if (hi > lo + 1e-4) {
              const double s0 = cum_len[i] + std::abs(lo - a.x);
              const double s1 = cum_len[i] + std::abs(hi - a.x);
              intervals.emplace_back(std::min(s0, s1), std::max(s0, s1));
            }
          } else if (a_v && std::abs(c.x - d.x) <= 1e-3 &&
                     std::abs(a.x - c.x) <= 1e-2) {
            const double lo =
                std::max(std::min(a.y, b.y), std::min(c.y, d.y));
            const double hi =
                std::min(std::max(a.y, b.y), std::max(c.y, d.y));
            if (hi > lo + 1e-4) {
              const double s0 = cum_len[i] + std::abs(lo - a.y);
              const double s1 = cum_len[i] + std::abs(hi - a.y);
              intervals.emplace_back(std::min(s0, s1), std::max(s0, s1));
            }
          }
        }
      }
    }
    if (intervals.empty()) return false;
    std::sort(intervals.begin(), intervals.end());
    double s_cut = 0.0;
    if (intervals.front().first <= 1e-2) {
      s_cut = intervals.front().second;
      for (std::size_t k = 1; k < intervals.size(); ++k) {
        if (intervals[k].first <= s_cut + 1e-2) {
          s_cut = std::max(s_cut, intervals[k].second);
        } else {
          break;
        }
      }
    }
    if (s_cut <= 1e-3 || s_cut >= total_len - 1e-3) return false;
    out_trimmed->clear();
    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
      if (cum_len[i + 1] <= s_cut + 1e-6) continue;
      if (out_trimmed->empty()) {
        if (cum_len[i] < s_cut - 1e-6) {
          const double seg_len = cum_len[i + 1] - cum_len[i];
          const double t = (s_cut - cum_len[i]) / std::max(1e-9, seg_len);
          out_trimmed->push_back({pts[i].x + (pts[i + 1].x - pts[i].x) * t,
                                  pts[i].y + (pts[i + 1].y - pts[i].y) * t});
        } else {
          out_trimmed->push_back(pts[i]);
        }
      }
      out_trimmed->push_back(pts[i + 1]);
    }
    return out_trimmed->size() >= 2;
  };

  std::vector<std::pair<std::uint64_t, std::vector<localroute::Id>>>
      hi_routed_by_net;
  std::unordered_map<std::uint64_t, std::size_t> hi_net_slot;
  for (localroute::Id cid : top_highlight) {
    ++st->drawn_conns;
    const bool is_ref = IsReferenceConnEnhanced(cid);
    const auto rit = routes.find(cid);
    if (rit == routes.end() ||
        rit->second.status == localroute::Status::kPending ||
        rit->second.points.empty()) {
      append_pending_wire(
          cid, is_ref ? 6 : 2,
          is_ref ? &render_ref_hi_pending_segs_ : &render_hi_pending_segs_,
          is_ref);
      continue;
    }
    const auto cit = all_conns.find(cid);
    if (!unselected_by_net.empty() && cit != all_conns.end()) {
      const auto uit = unselected_by_net.find(net_key_of(cit->second));
      if (uit != unselected_by_net.end()) {
        std::vector<localroute::Point> trimmed;
        if (trim_highlighted_route(rit->second.points, uit->second,
                                   &trimmed)) {
          st->trimmed_hi_routes.emplace(cid, std::move(trimmed));
          last_trimmed_hi_conns_.insert(cid);
        }
      }
    }
    const std::uint64_t nk =
        cit != all_conns.end() ? net_key_of(cit->second)
                               : static_cast<std::uint64_t>(cid);
    const auto sit = hi_net_slot.find(nk);
    if (sit == hi_net_slot.end()) {
      hi_net_slot.emplace(nk, hi_routed_by_net.size());
      hi_routed_by_net.push_back({nk, {cid}});
    } else {
      hi_routed_by_net[sit->second].second.push_back(cid);
    }
  }

  auto effective_hi_pts = [&](localroute::Id cid)
      -> const std::vector<localroute::Point>* {
    const auto tit = st->trimmed_hi_routes.find(cid);
    if (tit != st->trimmed_hi_routes.end() && tit->second.size() >= 2) {
      return &tit->second;
    }
    const auto rit = routes.find(cid);
    if (rit != routes.end() && rit->second.points.size() >= 2) {
      return &rit->second.points;
    }
    return nullptr;
  };

  for (const auto& net_group : hi_routed_by_net) {
    const auto& net_cids = net_group.second;
    if (net_cids.size() >= 2) {
      const auto* pts0 = effective_hi_pts(net_cids.front());
      double s_split = pts0 ? std::numeric_limits<double>::max() : 0.0;
      if (pts0) {
        for (std::size_t idx = 1; idx < net_cids.size(); ++idx) {
          const auto* ptsi = effective_hi_pts(net_cids[idx]);
          if (!ptsi) {
            s_split = 0.0;
            break;
          }
          s_split = std::min(
              s_split, canvas::core::ComputeCommonPrefixLength(*pts0, *ptsi));
          if (s_split <= 1e-2) break;
        }
      }
      if (pts0 && s_split > 1e-2 &&
          s_split < std::numeric_limits<double>::max()) {
        std::vector<localroute::Point> parent_prefix;
        canvas::core::SplitPolylineAtArcLength(*pts0, s_split, &parent_prefix,
                                               nullptr);
        if (parent_prefix.size() >= 2) {
          const bool only_this_branch_net =
              selected_blocks_.empty() && selected_dangling_ids_.empty() &&
              selected_annotations_.empty() && selected_area_ids_.empty() &&
              selected_area_id_ == 0 && hi_routed_by_net.size() == 1 &&
              net_cids.size() == highlighted_conns_.size();
          const bool ref_in_this_net =
              (reference_kind_ == ReferenceSelectionKind::kConn &&
               reference_conn_id_ != 0 &&
               std::find(net_cids.begin(), net_cids.end(),
                         reference_conn_id_) != net_cids.end());
          const bool emphasize_parent_trunk =
              only_this_branch_net || ref_in_this_net;
          if (emphasize_parent_trunk) {
            process_routed_conn(net_cids.front(), 6, 8, 7, &parent_prefix,
                                false);
          } else {
            process_routed_conn(net_cids.front(), 2, 5, 3, &parent_prefix,
                                false);
          }
          if (IsCompiledCustomWire(canvas_model_, all_conns, net_cids.front(),
                                   compilation_visual_preview_enabled_)) {
            st->branch_parent_overlay_trunks.push_back(
                {net_cids.front(), std::move(parent_prefix),
                 emphasize_parent_trunk});
          }
        }
        for (localroute::Id cid : net_cids) {
          const auto* eff = effective_hi_pts(cid);
          if (!eff) continue;
          std::vector<localroute::Point> child_suffix;
          canvas::core::SplitPolylineAtArcLength(*eff, s_split, nullptr,
                                                 &child_suffix);
          if (child_suffix.size() >= 2) {
            process_routed_conn(cid, 2, 5, 3, &child_suffix, true);
            st->branch_tail_overlay_routes.emplace(cid,
                                                   std::move(child_suffix));
            maybe_record_overlay(cid);
          }
        }
        continue;
      }
    }
    for (localroute::Id cid : net_cids) {
      const bool is_ref = IsReferenceConnEnhanced(cid);
      const auto tit = st->trimmed_hi_routes.find(cid);
      const std::vector<localroute::Point>* trimmed_ptr =
          (tit != st->trimmed_hi_routes.end() && tit->second.size() >= 2)
              ? &tit->second
              : nullptr;
      process_routed_conn(cid, is_ref ? 6 : 2, is_ref ? 8 : 5, is_ref ? 7 : 3,
                          trimmed_ptr, true);
      maybe_record_overlay(cid);
    }
  }

  if (st->draw_solder && !visible_conn_ids.empty()) {
    std::vector<localroute::Point> all_joints =
        view.ComputeSolderJoints(visible_conn_ids, &conn_net_ids);
    if (highlighted_conns_.empty()) {
      st->normal_solder_joints = std::move(all_joints);
    } else {
      auto joint_covered_upstream_by_highlight =
          [&](const localroute::Point& jp) -> bool {
        for (localroute::Id cid : top_highlight) {
          const auto trim_it = st->trimmed_hi_routes.find(cid);
          const std::vector<localroute::Point>* pts_ptr = nullptr;
          if (trim_it != st->trimmed_hi_routes.end() &&
              trim_it->second.size() >= 2) {
            pts_ptr = &trim_it->second;
          } else {
            const auto rit = routes.find(cid);
            if (rit != routes.end() && rit->second.points.size() >= 2) {
              pts_ptr = &rit->second.points;
            }
          }
          if (!pts_ptr) continue;
          const auto& pts = *pts_ptr;
          double s = 0.0;
          for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            const localroute::Point& a = pts[i];
            const localroute::Point& b = pts[i + 1];
            const double seg_len = std::hypot(b.x - a.x, b.y - a.y);
            if (seg_len <= 1e-6) continue;
            if (std::abs(a.y - b.y) <= 1e-3 &&
                std::abs(jp.y - a.y) <= 1e-2 &&
                jp.x >= std::min(a.x, b.x) - 1e-2 &&
                jp.x <= std::max(a.x, b.x) + 1e-2) {
              if (s + std::abs(jp.x - a.x) > 1e-2) return true;
            } else if (std::abs(a.x - b.x) <= 1e-3 &&
                       std::abs(jp.x - a.x) <= 1e-2 &&
                       jp.y >= std::min(a.y, b.y) - 1e-2 &&
                       jp.y <= std::max(a.y, b.y) + 1e-2) {
              if (s + std::abs(jp.y - a.y) > 1e-2) return true;
            }
            s += seg_len;
          }
        }
        return false;
      };
      st->normal_solder_joints.reserve(all_joints.size());
      st->hi_solder_joints.reserve(all_joints.size());
      for (const localroute::Point& jp : all_joints) {
        if (joint_covered_upstream_by_highlight(jp)) {
          st->hi_solder_joints.push_back(jp);
        } else {
          st->normal_solder_joints.push_back(jp);
        }
      }
    }
  }
}
