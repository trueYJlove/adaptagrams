// Layer 2 signal crossing resolution, hop arcs, and gap-fade rendering.
// Computes segment intersections and paints bucketed gap-fade end caps.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QLinearGradient>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

#include "canvas/render/tunnel_crossing_math.h"
#include "canvas_render_helpers.h"
#include "canvas_widget.h"

using namespace canvas::core;

// X/Y 双向空间分桶求交：按网络键排除同网交叉与真实焊点，单选交叉仍保断口；
// 可见交点数超阈值时切换多档透明度 drawLines 高速批绘以稳住大场景帧率。
void CanvasWidget::ResolveLayer2CrossingsAndGapFades(
    const localroute::Rect& vp, Layer2RenderState* st) {
  const auto& view = ActiveView();
  const auto& all_blocks = view.all_blocks();
  const double inv_zoom = st->inv_zoom;
  const bool cut_vertical =
      interaction_config_.crossing_vertical_under_horizontal;

  auto& sig = render_state_.signal_scratch;
  auto& vis_h = sig.vis_h;
  auto& vis_v = sig.vis_v;
  auto& gap_fades = sig.gap_fades;
  auto& cross_ys = sig.cross_ys;
  auto append_bucket_seg = [&](int bucket, const QLineF& seg,
                               std::uint8_t flat_caps = 0) {
    SignalBucketLines(bucket)->append(seg);
    sig.seg_flat_caps[static_cast<std::size_t>(bucket)].push_back(flat_caps);
  };
  using canvas::render::SubsegmentFlatCaps;
  std::size_t total_gap_fades = 0;
  std::size_t total_hops = 0;

  if (st->draw_crossings && !vis_v.empty() && !vis_h.empty()) {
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
    if (!st->normal_solder_joints.empty() || !st->hi_solder_joints.empty()) {
      const double solder_pad = is_hop ? corner_clear : std::max(1.5, half_gap);
      auto bin_solder = [&](const std::vector<localroute::Point>& pts) {
        for (const auto& pt : pts) {
          const int bx0 = x_bucket_of(pt.x - solder_pad);
          const int bx1 = x_bucket_of(pt.x + solder_pad);
          for (int b = bx0; b <= bx1; ++b) {
            solder_x_buckets[static_cast<std::size_t>(b)].push_back(pt);
          }
          const int by0 = y_bucket_of(pt.y - solder_pad);
          const int by1 = y_bucket_of(pt.y + solder_pad);
          for (int b = by0; b <= by1; ++b) {
            solder_y_buckets[static_cast<std::size_t>(b)].push_back(pt);
          }
        }
      };
      bin_solder(st->normal_solder_joints);
      bin_solder(st->hi_solder_joints);
    }
    if (is_hop) {
      const double hop_pad =
          interaction_config_.line_hop_radius_px * inv_zoom + 2.0;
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
      std::sort(vis_h.begin(), vis_h.end(),
                [](const VisHSeg& a, const VisHSeg& b) { return a.y < b.y; });
      std::array<std::vector<std::size_t>, kBuckets> h_buckets;
      for (std::size_t hi = 0; hi < vis_h.size(); ++hi) {
        const int b0 = x_bucket_of(vis_h[hi].x0);
        const int b1 = x_bucket_of(vis_h[hi].x1);
        for (int b = b0; b <= b1; ++b) {
          h_buckets[static_cast<std::size_t>(b)].push_back(hi);
        }
      }
      for (const VisVSeg& v : vis_v) {
        if (v.y1 - v.y0 <= 1e-3) {
          append_bucket_seg(v.bucket, QLineF(v.x, v.y0, v.x, v.y1), v.flat_caps);
          continue;
        }
        const int bx = x_bucket_of(v.x);
        const auto& h_list = h_buckets[static_cast<std::size_t>(bx)];
        if (h_list.empty()) {
          append_bucket_seg(v.bucket, QLineF(v.x, v.y0, v.x, v.y1),
                            v.flat_caps);
          continue;
        }
        cross_ys.clear();
        const auto it0 = std::upper_bound(
            h_list.begin(), h_list.end(), v.y0 + 1e-3,
            [&](double val, std::size_t hi) { return val < vis_h[hi].y; });
        for (auto it = it0; it != h_list.end(); ++it) {
          const VisHSeg& h = vis_h[*it];
          if (h.y >= v.y1 - 1e-3) break;
          const bool same_physical_net =
              (h.net_key == v.net_key) &&
              ((h.net_key & 0x8000000000000000ULL) != 0);
          if (same_physical_net) continue;
          if (h.x0 + 1e-3 < v.x && v.x < h.x1 - 1e-3) {
            if (is_hop) {
              if ((h.y - v.y0) < corner_clear || (v.y1 - h.y) < corner_clear ||
                  (v.x - h.x0) < corner_clear || (h.x1 - v.x) < corner_clear ||
                  near_solder_fast(solder_x_buckets, bx, v.x, h.y,
                                   corner_clear)) {
                continue;
              }
            } else if (near_solder_fast(solder_x_buckets, bx, v.x, h.y, 1.5)) {
              continue;
            }
            cross_ys.push_back(h.y);
          }
        }
        if (cross_ys.empty()) {
          append_bucket_seg(v.bucket, QLineF(v.x, v.y0, v.x, v.y1),
                            v.flat_caps);
          continue;
        }
        if (is_hop) {
          std::size_t write = 0;
          for (double cy : cross_ys) {
            if (write == 0 || cy - cross_ys[write - 1] > 1e-3) {
              cross_ys[write++] = cy;
            }
          }
          cross_ys.resize(write);
          double cur_y = v.y0;
          for (double cy : cross_ys) {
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
                append_bucket_seg(v.bucket, QLineF(v.x, cur_y, v.x, gap_start),
                                  SubsegmentFlatCaps(v.flat_caps, v.y0, v.y1,
                                                     cur_y, gap_start));
              }
              const double dir = right_blocked ? -1.0 : 1.0;
              QPainterPath hop;
              hop.moveTo(v.x, gap_start);
              hop.quadTo(v.x + dir * radius * 1.35, (gap_start + gap_end) * 0.5,
                         v.x, gap_end);
              st->hop_paths[v.bucket].push_back(std::move(hop));
              ++total_hops;
              cur_y = gap_end;
            }
          }
          if (v.y1 > cur_y + 1e-6) {
            append_bucket_seg(
                v.bucket, QLineF(v.x, cur_y, v.x, v.y1),
                SubsegmentFlatCaps(v.flat_caps, v.y0, v.y1, cur_y, v.y1));
          }
        } else {
          const canvas::render::TunnelDecomposition decomp =
              canvas::render::ComputeTunnelCrossings(v.y0, v.y1, cross_ys,
                                                     half_gap, fade_len);
          for (const auto& sp : decomp.solid_spans) {
            append_bucket_seg(v.bucket, QLineF(v.x, sp.first, v.x, sp.second),
                              SubsegmentFlatCaps(v.flat_caps, v.y0, v.y1,
                                                 sp.first, sp.second, true));
          }
          for (const canvas::render::TunnelFadeSpan& f : decomp.fade_spans) {
            gap_fades[v.bucket].push_back(
                {v.x, f.start, v.x, f.end, f.alpha_start, f.alpha_end});
            ++total_gap_fades;
          }
        }
      }
    } else {
      std::sort(vis_v.begin(), vis_v.end(),
                [](const VisVSeg& a, const VisVSeg& b) { return a.x < b.x; });
      std::array<std::vector<std::size_t>, kBuckets> v_buckets;
      for (std::size_t vi = 0; vi < vis_v.size(); ++vi) {
        const int b0 = y_bucket_of(vis_v[vi].y0);
        const int b1 = y_bucket_of(vis_v[vi].y1);
        for (int b = b0; b <= b1; ++b) {
          v_buckets[static_cast<std::size_t>(b)].push_back(vi);
        }
      }
      for (const VisHSeg& h : vis_h) {
        if (h.x1 - h.x0 <= 1e-3) {
          append_bucket_seg(h.bucket, QLineF(h.x0, h.y, h.x1, h.y), h.flat_caps);
          continue;
        }
        const int by = y_bucket_of(h.y);
        const auto& v_list = v_buckets[static_cast<std::size_t>(by)];
        if (v_list.empty()) {
          append_bucket_seg(h.bucket, QLineF(h.x0, h.y, h.x1, h.y),
                            h.flat_caps);
          continue;
        }
        cross_ys.clear();
        const auto it0 = std::upper_bound(
            v_list.begin(), v_list.end(), h.x0 + 1e-3,
            [&](double val, std::size_t vi) { return val < vis_v[vi].x; });
        for (auto it = it0; it != v_list.end(); ++it) {
          const VisVSeg& v = vis_v[*it];
          if (v.x >= h.x1 - 1e-3) break;
          const bool same_physical_net =
              (h.net_key == v.net_key) &&
              ((h.net_key & 0x8000000000000000ULL) != 0);
          if (same_physical_net) continue;
          if (v.y0 + 1e-3 < h.y && h.y < v.y1 - 1e-3) {
            if (is_hop) {
              if ((v.x - h.x0) < corner_clear || (h.x1 - v.x) < corner_clear ||
                  (h.y - v.y0) < corner_clear || (v.y1 - h.y) < corner_clear ||
                  near_solder_fast(solder_y_buckets, by, v.x, h.y,
                                   corner_clear)) {
                continue;
              }
            } else if (near_solder_fast(solder_y_buckets, by, v.x, h.y, 1.5)) {
              continue;
            }
            cross_ys.push_back(v.x);
          }
        }
        if (cross_ys.empty()) {
          append_bucket_seg(h.bucket, QLineF(h.x0, h.y, h.x1, h.y),
                            h.flat_caps);
          continue;
        }
        if (is_hop) {
          std::size_t write = 0;
          for (double cx : cross_ys) {
            if (write == 0 || cx - cross_ys[write - 1] > 1e-3) {
              cross_ys[write++] = cx;
            }
          }
          cross_ys.resize(write);
          double cur_x = h.x0;
          for (double cx : cross_ys) {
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
                append_bucket_seg(h.bucket, QLineF(cur_x, h.y, gap_start, h.y),
                                  SubsegmentFlatCaps(h.flat_caps, h.x0, h.x1,
                                                     cur_x, gap_start));
              }
              const double dir = top_blocked ? 1.0 : -1.0;
              QPainterPath hop;
              hop.moveTo(gap_start, h.y);
              hop.quadTo((gap_start + gap_end) * 0.5,
                         h.y + dir * radius * 1.35, gap_end, h.y);
              st->hop_paths[h.bucket].push_back(std::move(hop));
              ++total_hops;
              cur_x = gap_end;
            }
          }
          if (h.x1 > cur_x + 1e-6) {
            append_bucket_seg(
                h.bucket, QLineF(cur_x, h.y, h.x1, h.y),
                SubsegmentFlatCaps(h.flat_caps, h.x0, h.x1, cur_x, h.x1));
          }
        } else {
          const canvas::render::TunnelDecomposition decomp =
              canvas::render::ComputeTunnelCrossings(h.x0, h.x1, cross_ys,
                                                     half_gap, fade_len);
          for (const auto& sp : decomp.solid_spans) {
            append_bucket_seg(h.bucket, QLineF(sp.first, h.y, sp.second, h.y),
                              SubsegmentFlatCaps(h.flat_caps, h.x0, h.x1,
                                                 sp.first, sp.second, true));
          }
          for (const canvas::render::TunnelFadeSpan& f : decomp.fade_spans) {
            gap_fades[h.bucket].push_back(
                {f.start, h.y, f.end, h.y, f.alpha_start, f.alpha_end});
            ++total_gap_fades;
          }
        }
      }
    }
  } else if (st->draw_crossings) {
    for (const VisVSeg& v : vis_v) {
      if (!cut_vertical) continue;
      append_bucket_seg(v.bucket, QLineF(v.x, v.y0, v.x, v.y1), v.flat_caps);
    }
    for (const VisHSeg& h : vis_h) {
      if (cut_vertical) continue;
      append_bucket_seg(h.bucket, QLineF(h.x0, h.y, h.x1, h.y), h.flat_caps);
    }
  }
  st->total_gap_fades = total_gap_fades;
  sig.last_total_gap_fades = total_gap_fades;
  sig.last_hop_count = total_hops;
}

// 1 px 控制线的 Tunnel 渐隐过渡段按屏幕整数像素网格对齐，
// 消除非整数缩放（如 134%）下交叉处可能出现的 1 px 错位。
void CanvasWidget::DrawBucketGapFades(QPainter* painter, int bucket,
                                        const QPen& line_pen,
                                        std::size_t total_gap_fades) {
  const auto& caps = render_state_.signal_scratch.gap_fades[bucket];
  if (caps.empty()) return;
  const QColor base_color = line_pen.color();
  const double pen_w = line_pen.widthF();
  const bool crisp_1px = (pen_w <= 1.05);
  painter->save();
  painter->resetTransform();

  auto draw_screen_fade_seg = [&](QPointF w0, QPointF w1, const QColor& c0,
                                  const QColor& c1, bool use_grad) {
    const QPointF p0 = WorldToScreen(w0);
    const QPointF p1 = WorldToScreen(w1);
    if (std::abs(p0.x() - p1.x()) <= 0.5) {
      const int ix = static_cast<int>(std::lround((p0.x() + p1.x()) * 0.5));
      const int y0 = static_cast<int>(std::lround(p0.y()));
      const int y1 = static_cast<int>(std::lround(p1.y()));
      const int ya = std::min(y0, y1);
      const int yb = std::max(y0, y1);
      if (crisp_1px) {
        painter->setRenderHint(QPainter::Antialiasing, false);
        if (use_grad) {
          QLinearGradient grad(
              static_cast<double>(ix) + 0.5, static_cast<double>(y0) + 0.5,
              static_cast<double>(ix) + 0.5, static_cast<double>(y1) + 0.5);
          grad.setColorAt(0.0, c0);
          grad.setColorAt(1.0, c1);
          painter->fillRect(QRect(ix, ya, 1, (yb - ya) + 1), QBrush(grad));
        } else {
          painter->fillRect(QRect(ix, ya, 1, (yb - ya) + 1), c0);
        }
      } else {
        const double cx = static_cast<double>(ix) + 0.5;
        const double sy0 = static_cast<double>(y0) + 0.5;
        const double sy1 = static_cast<double>(y1) + 0.5;
        painter->setRenderHint(QPainter::Antialiasing, true);
        if (use_grad) {
          QLinearGradient grad(cx, sy0, cx, sy1);
          grad.setColorAt(0.0, c0);
          grad.setColorAt(1.0, c1);
          QPen sp(QBrush(grad), pen_w, Qt::SolidLine, Qt::FlatCap,
                  Qt::RoundJoin);
          painter->setPen(sp);
        } else {
          QPen sp(c0, pen_w, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
          painter->setPen(sp);
        }
        painter->drawLine(QPointF(cx, sy0), QPointF(cx, sy1));
      }
    } else if (std::abs(p0.y() - p1.y()) <= 0.5) {
      const int iy = static_cast<int>(std::lround((p0.y() + p1.y()) * 0.5));
      const int x0 = static_cast<int>(std::lround(p0.x()));
      const int x1 = static_cast<int>(std::lround(p1.x()));
      const int xa = std::min(x0, x1);
      const int xb = std::max(x0, x1);
      if (crisp_1px) {
        painter->setRenderHint(QPainter::Antialiasing, false);
        if (use_grad) {
          QLinearGradient grad(
              static_cast<double>(x0) + 0.5, static_cast<double>(iy) + 0.5,
              static_cast<double>(x1) + 0.5, static_cast<double>(iy) + 0.5);
          grad.setColorAt(0.0, c0);
          grad.setColorAt(1.0, c1);
          painter->fillRect(QRect(xa, iy, (xb - xa) + 1, 1), QBrush(grad));
        } else {
          painter->fillRect(QRect(xa, iy, (xb - xa) + 1, 1), c0);
        }
      } else {
        const double cy = static_cast<double>(iy) + 0.5;
        const double sx0 = static_cast<double>(x0) + 0.5;
        const double sx1 = static_cast<double>(x1) + 0.5;
        painter->setRenderHint(QPainter::Antialiasing, true);
        if (use_grad) {
          QLinearGradient grad(sx0, cy, sx1, cy);
          grad.setColorAt(0.0, c0);
          grad.setColorAt(1.0, c1);
          QPen sp(QBrush(grad), pen_w, Qt::SolidLine, Qt::FlatCap,
                  Qt::RoundJoin);
          painter->setPen(sp);
        } else {
          QPen sp(c0, pen_w, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
          painter->setPen(sp);
        }
        painter->drawLine(QPointF(sx0, cy), QPointF(sx1, cy));
      }
    } else {
      painter->setRenderHint(QPainter::Antialiasing, true);
      if (use_grad) {
        QLinearGradient grad(p0, p1);
        grad.setColorAt(0.0, c0);
        grad.setColorAt(1.0, c1);
        QPen sp(QBrush(grad), pen_w, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
        painter->setPen(sp);
      } else {
        QPen sp(c0, pen_w, Qt::SolidLine, Qt::FlatCap, Qt::RoundJoin);
        painter->setPen(sp);
      }
      painter->drawLine(p0, p1);
    }
  };

  if (total_gap_fades <= 300) {
    QColor c_start = base_color;
    QColor c_end = base_color;
    const int base_a = base_color.alpha();
    for (const GapFadeCap& cap : caps) {
      c_start.setAlpha((base_a * cap.start_alpha + 127) / 255);
      c_end.setAlpha((base_a * cap.end_alpha + 127) / 255);
      draw_screen_fade_seg(QPointF(cap.x0, cap.y0), QPointF(cap.x1, cap.y1),
                           c_start, c_end, true);
    }
  } else {
    constexpr std::array<qreal, 3> kTierFracs = {0.75, 0.42, 0.14};
    constexpr std::array<int, 4> kAlphaReps = {255, 192, 128, 64};
    auto& gap_tiers = render_state_.signal_scratch.gap_tiers;
    for (auto& grp : gap_tiers) {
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
      gap_tiers[grp][0].emplace_back(sx0, sy0, sx0 + dx, sy0 + dy);
      gap_tiers[grp][1].emplace_back(sx0 + dx, sy0 + dy, sx0 + 2.0 * dx,
                                     sy0 + 2.0 * dy);
      gap_tiers[grp][2].emplace_back(sx0 + 2.0 * dx, sy0 + 2.0 * dy, sx1, sy1);
    }
    for (std::size_t g = 0; g < 4; ++g) {
      for (std::size_t i = 0; i < 3; ++i) {
        if (gap_tiers[g][i].empty()) continue;
        QColor c = base_color;
        c.setAlphaF(base_color.alphaF() * (kAlphaReps[g] / 255.0) * kTierFracs[i]);
        for (const QLineF& l : gap_tiers[g][i]) {
          draw_screen_fade_seg(l.p1(), l.p2(), c, c, false);
        }
      }
    }
  }
  painter->restore();
}
