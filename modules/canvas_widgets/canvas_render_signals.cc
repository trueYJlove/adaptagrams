// Layer 2 orthogonal signal wire path construction and stroke painting.
// Batches standard signal polylines by style and physical domain color.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>
#include <QVector>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "canvas/render/render_passes.h"
#include "canvas/render/tunnel_crossing_math.h"
#include "canvas_geometry.h"
#include "canvas_render_helpers.h"
#include "canvas_widget.h"

using namespace canvas_geometry;
using namespace canvas_render_internal;

namespace canvas_render_internal {
namespace {
constexpr double kAxisTolerance = 1e-3;
constexpr double kJointTolerance = 1e-2;

struct HighlightStroke {
  localroute::Point a, b;
  double prefix;

  bool Horizontal() const { return std::abs(a.y - b.y) <= kAxisTolerance; }
  bool Vertical() const { return std::abs(a.x - b.x) <= kAxisTolerance; }

  // Keep the original horizontal-first rule even for tiny segments that
  // meet both axis tolerances. The trimmed start itself belongs to the parent.
  bool Covers(localroute::Point p) const {
    if (Horizontal() && std::abs(p.y - a.y) <= kJointTolerance &&
        p.x >= std::min(a.x, b.x) - kJointTolerance &&
        p.x <= std::max(a.x, b.x) + kJointTolerance) {
      return prefix + std::abs(p.x - a.x) > kJointTolerance;
    }
    return Vertical() && std::abs(p.x - a.x) <= kJointTolerance &&
           p.y >= std::min(a.y, b.y) - kJointTolerance &&
           p.y <= std::max(a.y, b.y) + kJointTolerance &&
           prefix + std::abs(p.y - a.y) > kJointTolerance;
  }
};

// Sweep a band of uncolored joints, ordered along the stroke. Each joint
// enters and leaves the set at most once per axis, even on a shared trunk.
// Failed candidates are confined to the tiny start neighborhood; the router
// already deduplicates joints within 1e-3 in both coordinates.
void MarkCoveredJoints(const std::vector<localroute::Point>& joints,
                       const std::vector<HighlightStroke>& strokes,
                       bool vertical, std::vector<std::uint8_t>& covered) {
  auto line = [vertical](localroute::Point p) { return vertical ? p.x : p.y; };
  auto along = [vertical](localroute::Point p) { return vertical ? p.y : p.x; };
  std::vector<std::size_t> order;
  order.reserve(joints.size());
  for (std::size_t i = 0; i < joints.size(); ++i) {
    if (!covered[i]) order.push_back(i);
  }
  if (order.empty()) return;
  std::vector<const HighlightStroke*> sweep;
  sweep.reserve(strokes.size());
  for (const auto& s : strokes) {
    if (vertical ? s.Vertical() : s.Horizontal()) sweep.push_back(&s);
  }
  if (sweep.empty()) return;
  std::sort(order.begin(), order.end(),
            [&](auto i, auto j) { return line(joints[i]) < line(joints[j]); });
  std::sort(sweep.begin(), sweep.end(), [&](const auto* a, const auto* b) {
    return line(a->a) < line(b->a);
  });
  std::set<std::pair<double, std::size_t>> active;
  std::size_t first = 0;
  std::size_t end = 0;
  for (const auto* s : sweep) {
    const double axis = line(s->a);
    // Compare differences, not rounded axis +/- tolerance keys.
    while (end < order.size() &&
           line(joints[order[end]]) - axis <= kJointTolerance) {
      const auto i = order[end++];
      active.emplace(along(joints[i]), i);
    }
    while (first < end && axis - line(joints[order[first]]) > kJointTolerance) {
      const auto i = order[first++];
      if (!covered[i]) active.erase({along(joints[i]), i});
    }
    const double lo = std::min(along(s->a), along(s->b)) - kJointTolerance;
    const double hi = std::max(along(s->a), along(s->b)) + kJointTolerance;
    auto it = active.lower_bound({lo, 0});
    while (it != active.end() && it->first <= hi) {
      if (s->Covers(joints[it->second])) {
        covered[it->second] = 1;
        it = active.erase(it);
      } else {
        ++it;
      }
    }
    if (active.empty() && end == order.size()) break;
  }
}
}  // namespace

std::vector<std::uint8_t> HighlightedJointMask(
    const std::vector<localroute::Point>& joints,
    const std::vector<localroute::Id>& highlighted,
    const std::unordered_map<localroute::Id, localroute::Route>& routes,
    const std::unordered_map<localroute::Id, std::vector<localroute::Point>>&
        trimmed) {
  std::vector<std::uint8_t> covered(joints.size());
  if (joints.empty()) return covered;
  std::vector<HighlightStroke> strokes;
  strokes.reserve(highlighted.size());
  for (const auto cid : highlighted) {
    const auto trim = trimmed.find(cid);
    const std::vector<localroute::Point>* points;
    if (trim != trimmed.end() && trim->second.size() >= 2) {
      points = &trim->second;
    } else {
      const auto route = routes.find(cid);
      if (route == routes.end()) continue;
      points = &route->second.points;
    }
    double prefix = 0;
    for (std::size_t i = 1; i < points->size(); ++i) {
      const auto a = (*points)[i - 1];
      const auto b = (*points)[i];
      const double length = std::hypot(b.x - a.x, b.y - a.y);
      if (length <= 1e-6) continue;
      strokes.push_back({a, b, prefix});
      prefix += length;
    }
  }

  // Avoid sorting and tree allocation for small selections or few joints.
  constexpr std::size_t kDirectLimit = 16;
  if (joints.size() <= kDirectLimit || strokes.size() <= kDirectLimit) {
    for (std::size_t i = 0; i < joints.size(); ++i) {
      covered[i] =
          std::any_of(strokes.begin(), strokes.end(),
                      [&](const auto& s) { return s.Covers(joints[i]); });
    }
  } else {
    MarkCoveredJoints(joints, strokes, false, covered);
    MarkCoveredJoints(joints, strokes, true, covered);
  }
  return covered;
}
}  // namespace canvas_render_internal

// Wires and crossing fragments share the same style and flat-cap bucket.
QVector<QLineF>* CanvasWidget::SignalBucketLines(int bucket) {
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
}

void CanvasWidget::DrawLayer2SignalsWires(QPainter* painter,
                                          const localroute::Rect& vp,
                                          Layer2RenderState* st) {
  const auto& view = ActiveView();
  const auto& routes = view.all_routes();
  const auto& all_blocks = view.all_blocks();
  const auto& all_conns = view.all_conns();
  const double inv_zoom = st->inv_zoom;
  // A cached marquee backdrop must not contain the first live selection.
  static const std::unordered_set<localroute::Id> kNoHighlights;
  const auto& highlighted =
      IsMarqueeBackdropPass() ? kNoHighlights : highlighted_conns_;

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
  top_highlight.reserve(highlighted.size());

  static const std::unordered_map<localroute::Id, std::uint64_t> kEmptyNetIds;
  const bool need_net_ids =
      !st->low_detail &&
      (st->draw_crossings || st->draw_solder || !highlighted.empty());
  const std::unordered_map<localroute::Id, std::uint64_t>& conn_net_ids =
      need_net_ids ? CachedConnectionNetIds() : kEmptyNetIds;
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

  auto append_clipped = [&](QVector<QLineF>* dst, localroute::Point p0,
                            localroute::Point p1,
                            std::vector<std::uint8_t>* dst_flat_caps = nullptr,
                            std::uint8_t flat_caps = 0) {
    const auto seg = canvas::render::ClipSignalSegment(
        vp, snap_ortho_pt(p0), snap_ortho_pt(p1), flat_caps);
    if (!seg) return;
    dst->append(QLineF(seg->start.x, seg->start.y, seg->end.x, seg->end.y));
    if (dst_flat_caps) dst_flat_caps->push_back(seg->flat_caps);
  };

  const bool cut_vertical =
      interaction_config_.crossing_vertical_under_horizontal;
  auto append_crossing_candidate =
      [&](int bucket, const localroute::Conn& conn, localroute::Point p0,
          localroute::Point p1, std::uint8_t flat_caps = 0) {
        using Axis = canvas::render::VisibleSignalSegment::Axis;
        const auto seg = canvas::render::ClipSignalSegment(
            vp, snap_ortho_pt(p0), snap_ortho_pt(p1), flat_caps);
        if (!seg) return;
        const auto& a = seg->start;
        const auto& b = seg->end;
        if (seg->axis != (cut_vertical ? Axis::kVertical : Axis::kHorizontal)) {
          SignalBucketLines(bucket)->append(QLineF(a.x, a.y, b.x, b.y));
          render_seg_flat_caps_[static_cast<std::size_t>(bucket)].push_back(
              seg->flat_caps);
        }
        if (seg->axis == Axis::kVertical) {
          vis_v_.push_back(
              {a.x, a.y, b.y, net_key_of(conn), bucket, seg->flat_caps});
        } else if (seg->axis == Axis::kHorizontal) {
          vis_h_.push_back(
              {a.x, b.x, a.y, net_key_of(conn), bucket, seg->flat_caps});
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
        if (x0 < x1) vis_h_.push_back({x0, x1, p0.y, nk, bucket});
      } else if (!cut_vertical && std::abs(p0.x - p1.x) <= 1e-6 &&
                 p0.x >= vp.l && p0.x <= vp.r) {
        const double y0 = std::clamp(std::min(p0.y, p1.y), vp.t, vp.b);
        const double y1 = std::clamp(std::max(p0.y, p1.y), vp.t, vp.b);
        if (y0 < y1) vis_v_.push_back({p0.x, y0, y1, nk, bucket});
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
      QVector<QLineF>* dst = SignalBucketLines(bucket);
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
    const double trim_len =
        trim_arrow_end
            ? canvas::render::ComputeAdaptiveArrowGeometry(
                  st->arrow_len, theme_config_.input_arrow_width_px * 0.5,
                  theme_config_.arrow_tip_inset_px, zoom_, last_len, is_hi)
                  .wire_trim
            : 0.0;
    const bool do_trim = trim_arrow_end && last_j < pts.size() &&
                         trim_len > 1e-6;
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
        append_clipped(SignalBucketLines(bucket), p0, p1, &bucket_fc, seg_fc);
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

  if (route_cache_.size() > 256 && zoom_ >= 0.20) {
    const std::vector<localroute::Id> spatial_cids = route_spatial_index_.Query(vp);
    for (localroute::Id cid : spatial_cids) {
      if (highlighted.count(cid)) continue;
      const auto idx_it = route_cache_index_.find(cid);
      if (idx_it == route_cache_index_.end()) continue;
      handle_normal_entry(route_cache_[idx_it->second]);
    }
    for (localroute::Id cid : highlighted) {
      const auto idx_it = route_cache_index_.find(cid);
      if (idx_it == route_cache_index_.end()) continue;
      top_highlight.push_back(cid);
      if (st->draw_solder && route_cache_[idx_it->second].bounds.Intersects(vp)) {
        visible_conn_ids.push_back(cid);
      }
    }
  } else {
    for (const auto& entry : route_cache_) {
      if (highlighted.count(entry.id)) {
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
  std::vector<localroute::Id> hi_routed_cids;
  hi_routed_cids.reserve(top_highlight.size());
  for (localroute::Id cid : top_highlight) {
    ++st->drawn_conns;
    const bool is_ref = IsReferenceConnEnhanced(cid);
    const auto rit = routes.find(cid);
    if (rit == routes.end() ||
        rit->second.status == localroute::Status::kPending ||
        rit->second.points.size() < 2) {
      append_pending_wire(
          cid, is_ref ? 6 : 2,
          is_ref ? &render_ref_hi_pending_segs_ : &render_hi_pending_segs_,
          is_ref);
      continue;
    }
    hi_routed_cids.push_back(cid);
  }

  const bool no_other_sel =
      selected_blocks_.empty() && selected_dangling_ids_.empty() &&
      selected_annotations_.empty() && selected_area_ids_.empty() &&
      selected_area_id_ == 0;
  const localroute::Id sel_ref_cid =
      (reference_kind_ == ReferenceSelectionKind::kConn) ? reference_conn_id_
                                                         : 0;
  canvas::render::HighlightedBranchPlan branch_plan =
      canvas::render::BuildHighlightedBranchPlan(
          hi_routed_cids, all_conns, routes, conn_net_ids, no_other_sel,
          no_other_sel && AreHighlightedConnsSingleNet(),
          IsMultiSelectionActive(), sel_ref_cid);
  st->trimmed_hi_routes = std::move(branch_plan.trimmed_routes);
  for (const auto& kv : st->trimmed_hi_routes) {
    last_trimmed_hi_conns_.insert(kv.first);
  }
  for (canvas::render::HighlightedBranchEntry& entry : branch_plan.entries) {
    if (entry.is_parent_trunk) {
      if (entry.is_ref_emphasized) {
        process_routed_conn(entry.conn_id, 6, 8, 7, &entry.points, false);
      } else {
        process_routed_conn(entry.conn_id, 2, 5, 3, &entry.points, false);
      }
      if (IsCompiledCustomWire(canvas_model_, all_conns, entry.conn_id,
                               compilation_visual_preview_enabled_)) {
        st->branch_parent_overlay_trunks.push_back(
            {entry.conn_id, std::move(entry.points), entry.is_ref_emphasized});
      }
    } else if (entry.is_branch_tail) {
      process_routed_conn(entry.conn_id, 2, 5, 3, &entry.points, true);
      st->branch_tail_overlay_routes.emplace(entry.conn_id,
                                             std::move(entry.points));
      maybe_record_overlay(entry.conn_id);
    } else {
      const bool is_ref = entry.is_ref_emphasized;
      const auto tit = st->trimmed_hi_routes.find(entry.conn_id);
      const std::vector<localroute::Point>* trimmed_ptr =
          (tit != st->trimmed_hi_routes.end() && tit->second.size() >= 2)
              ? &tit->second
              : (entry.is_trimmed ? &entry.points : nullptr);
      process_routed_conn(entry.conn_id, is_ref ? 6 : 2, is_ref ? 8 : 5,
                          is_ref ? 7 : 3, trimmed_ptr, true);
      maybe_record_overlay(entry.conn_id);
    }
  }

  if (st->draw_solder && !visible_conn_ids.empty()) {
    std::vector<localroute::Point> all_joints =
        view.ComputeSolderJoints(visible_conn_ids, &conn_net_ids);
    if (highlighted.empty()) {
      st->normal_solder_joints = std::move(all_joints);
    } else {
      const auto covered = HighlightedJointMask(all_joints, top_highlight,
                                                routes, st->trimmed_hi_routes);
      st->normal_solder_joints.reserve(all_joints.size());
      st->hi_solder_joints.reserve(all_joints.size());
      for (std::size_t i = 0; i < all_joints.size(); ++i) {
        const auto jp = all_joints[i];
        if (covered[i]) {
          st->hi_solder_joints.push_back(jp);
        } else {
          st->normal_solder_joints.push_back(jp);
        }
      }
    }
  }
}
