// Implementations of 1D/2D VPSC overlap removal, 2D component shelf packing,
// PivotMDS spectral initialization, and sparse pivot stress optimization.
// See docs/guide/09_electrical_and_hybrid_layout.md

#include "electrical_placement_solvers.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <queue>
#include <set>
#include <vector>

#include "geometry_utils.h"

namespace localroute {
namespace electrical_detail {
std::pair<bool, bool> BuildQuadraticOrthonormalBasis(
    const std::vector<double>& xs,
    std::vector<double>* b1_out,
    std::vector<double>* b2_out) {
  const std::size_t m = xs.size();
  b1_out->assign(m, 0.0);
  b2_out->assign(m, 0.0);
  if (m <= 1) {
    return {false, false};
  }
  const double inv_m = 1.0 / static_cast<double>(m);
  double mean_x = 0.0;
  for (double x : xs) mean_x += x;
  mean_x *= inv_m;

  double n1 = 0.0;
  for (std::size_t i = 0; i < m; ++i) {
    (*b1_out)[i] = xs[i] - mean_x;
    n1 += (*b1_out)[i] * (*b1_out)[i];
  }
  n1 = std::sqrt(n1);
  const bool has_b1 = (n1 > 1e-9 && std::isfinite(n1));
  if (has_b1) {
    for (double& v : *b1_out) v /= n1;
  }

  bool has_b2 = false;
  if (has_b1) {
    double mean_b2 = 0.0;
    for (std::size_t i = 0; i < m; ++i) {
      (*b2_out)[i] = (*b1_out)[i] * (*b1_out)[i];
      mean_b2 += (*b2_out)[i];
    }
    mean_b2 *= inv_m;
    double dot_12 = 0.0;
    for (std::size_t i = 0; i < m; ++i) {
      (*b2_out)[i] -= mean_b2;
      dot_12 += (*b2_out)[i] * (*b1_out)[i];
    }
    double n2 = 0.0;
    for (std::size_t i = 0; i < m; ++i) {
      (*b2_out)[i] -= dot_12 * (*b1_out)[i];
      n2 += (*b2_out)[i] * (*b2_out)[i];
    }
    n2 = std::sqrt(n2);
    if (n2 > 1e-9 && std::isfinite(n2)) {
      for (double& v : *b2_out) v /= n2;
      has_b2 = true;
    }
  }
  return {has_b1, has_b2};
}

double OrthogonalResidualFraction(const std::vector<double>& y,
                                  const std::vector<double>& b1,
                                  const std::vector<double>& b2,
                                  bool has_b1, bool has_b2,
                                  std::vector<double>* res_out) {
  const std::size_t m = y.size();
  *res_out = y;
  double mean_y = 0.0;
  for (double v : y) {
    mean_y += v;
  }
  mean_y /= static_cast<double>(std::max<std::size_t>(1, m));
  double tot_var = 0.0;
  for (std::size_t i = 0; i < m; ++i) {
    (*res_out)[i] -= mean_y;
    tot_var += (*res_out)[i] * (*res_out)[i];
  }
  if (has_b1) {
    double dot = 0.0;
    for (std::size_t i = 0; i < m; ++i) {
      dot += (*res_out)[i] * b1[i];
    }
    for (std::size_t i = 0; i < m; ++i) {
      (*res_out)[i] -= dot * b1[i];
    }
  }
  if (has_b2) {
    double dot = 0.0;
    for (std::size_t i = 0; i < m; ++i) {
      dot += (*res_out)[i] * b2[i];
    }
    for (std::size_t i = 0; i < m; ++i) {
      (*res_out)[i] -= dot * b2[i];
    }
  }
  double res_var = 0.0;
  for (double v : *res_out) {
    res_var += v * v;
  }
  if (!(tot_var > 1e-12) || !std::isfinite(tot_var) || !std::isfinite(res_var)) {
    return 0.0;
  }
  return res_var / tot_var;
}

std::vector<double> Solve1DVpsc(const std::vector<double>& target_x,
                                const std::vector<double>& w,
                                double gap) {
  const std::size_t m = target_x.size();
  std::vector<double> x(m, 0.0);
  if (m == 0) {
    return x;
  }
  if (m == 1) {
    x[0] = target_x[0];
    return x;
  }
  std::vector<double> offset(m, 0.0);
  for (std::size_t i = 1; i < m; ++i) {
    offset[i] = offset[i - 1] + 0.5 * (w[i - 1] + w[i]) + gap;
  }
  struct PavaBlock {
    std::size_t count = 0;
    double sum_tz = 0.0;
    double avg() const { return sum_tz / static_cast<double>(count); }
  };
  std::vector<PavaBlock> blocks;
  blocks.reserve(m);
  for (std::size_t i = 0; i < m; ++i) {
    const double tz = target_x[i] - offset[i];
    blocks.push_back({1, tz});
    while (blocks.size() >= 2) {
      const PavaBlock& back = blocks[blocks.size() - 1];
      PavaBlock& prev = blocks[blocks.size() - 2];
      if (prev.avg() <= back.avg()) {
        break;
      }
      prev.count += back.count;
      prev.sum_tz += back.sum_tz;
      blocks.pop_back();
    }
  }
  std::size_t idx = 0;
  for (const PavaBlock& blk : blocks) {
    const double z_val = blk.avg();
    for (std::size_t k = 0; k < blk.count; ++k, ++idx) {
      x[idx] = z_val + offset[idx];
    }
  }
  return x;
}

double ComputeVpscPadGap(const LayoutConfig& cfg) {
  const double obs_buf = std::isfinite(cfg.obstacle_buffer)
                             ? std::max(0.0, cfg.obstacle_buffer)
                             : 0.0;
  const double corr_end = std::isfinite(cfg.corridor_end_clearance)
                              ? std::max(0.0, cfg.corridor_end_clearance)
                              : 0.0;
  const double grid_snap =
      (std::isfinite(cfg.grid_snap) && cfg.grid_snap > 0.0) ? cfg.grid_snap
                                                            : 0.0;
  return std::max({2.0 * obs_buf + 4.0, corr_end + obs_buf + 4.0,
                   grid_snap > 0.0 ? 2.0 * grid_snap : 8.0, 12.0});
}

Rect MakeLabelPaddedRect(const Rect& r, const BlockLayoutHint& h,
                         double half_gap) {
  const double lp =
      std::isfinite(h.label_left_pad) ? std::max(0.0, h.label_left_pad) : 0.0;
  const double rp =
      std::isfinite(h.label_right_pad) ? std::max(0.0, h.label_right_pad) : 0.0;
  const double tp =
      std::isfinite(h.label_top_pad) ? std::max(0.0, h.label_top_pad) : 0.0;
  const double bp = std::isfinite(h.label_bottom_pad)
                        ? std::max(0.0, h.label_bottom_pad)
                        : 0.0;
  return {r.l - lp - half_gap, r.t - tp - half_gap, r.r + rp + half_gap,
          r.b + bp + half_gap};
}

bool ComputeRectsBBox(const std::vector<std::pair<Id, Rect>>& rects, Rect* out) {
  if (rects.empty() || !out) {
    return false;
  }
  Rect bbox = rects.front().second;
  for (const auto& kv : rects) {
    bbox.l = std::min(bbox.l, kv.second.l);
    bbox.t = std::min(bbox.t, kv.second.t);
    bbox.r = std::max(bbox.r, kv.second.r);
    bbox.b = std::max(bbox.b, kv.second.b);
  }
  *out = bbox;
  return true;
}

void RecenterPlacedBlocks(std::vector<std::pair<Id, Rect>>* placed,
                          Rect orig_bbox, bool has_orig_bbox, double grid_snap,
                          std::unordered_map<Id, Rect>* mirror_rects) {
  Rect new_bbox{};
  if (!has_orig_bbox || !placed || !ComputeRectsBBox(*placed, &new_bbox)) {
    return;
  }
  const double dx = SnapVal(
      0.5 * (orig_bbox.l + orig_bbox.r) - 0.5 * (new_bbox.l + new_bbox.r),
      grid_snap);
  const double dy = SnapVal(
      0.5 * (orig_bbox.t + orig_bbox.b) - 0.5 * (new_bbox.t + new_bbox.b),
      grid_snap);
  if (std::isfinite(dx) && std::isfinite(dy)) {
    for (auto& kv : *placed) {
      kv.second.l += dx;
      kv.second.r += dx;
      kv.second.t += dy;
      kv.second.b += dy;
      if (mirror_rects) {
        (*mirror_rects)[kv.first] = kv.second;
      }
    }
  }
}

void PackComponentBoxes2DShelf(
    const std::vector<ShelfBox2D>& boxes, double max_row_w, double comp_gap,
    double grid_snap, bool wrap_before_place,
    std::vector<ShelfPlacement2D>* placements_out, double* max_w_out,
    double* bottom_out) {
  placements_out->clear();
  placements_out->reserve(boxes.size());
  double shelf_x = 0.0;
  double shelf_y = 0.0;
  double row_max_h = 0.0;
  double max_w = 0.0;
  auto maybe_snap = [&](double v) {
    return (grid_snap > 0.0) ? SnapVal(v, grid_snap) : v;
  };
  for (const ShelfBox2D& b : boxes) {
    if (wrap_before_place && shelf_x > 0.0 && shelf_x + b.w > max_row_w) {
      shelf_x = 0.0;
      shelf_y = maybe_snap(shelf_y + row_max_h + comp_gap);
      row_max_h = 0.0;
    }
    placements_out->push_back({b.index, shelf_x, shelf_y});
    shelf_x = maybe_snap(shelf_x + b.w + comp_gap);
    max_w = std::max(max_w, shelf_x - comp_gap);
    row_max_h = std::max(row_max_h, b.h);
    if (!wrap_before_place && shelf_x > max_row_w) {
      shelf_x = 0.0;
      shelf_y = maybe_snap(shelf_y + row_max_h + comp_gap);
      row_max_h = 0.0;
    }
  }
  if (max_w_out) *max_w_out = max_w;
  if (bottom_out) {
    *bottom_out = boxes.empty() ? 0.0 : (shelf_y + row_max_h);
  }
}

// Alternating X/Y 1D VPSC passes remove all box overlaps while preserving
// relative ordering and respecting padded corridor clearance.
void RemoveOverlapsVpsc2D(std::vector<std::pair<Id, Rect>>* placed_blocks,
                          const std::unordered_map<Id, BlockLayoutHint>& hints,
                          const LayoutConfig& cfg,
                          bool preserve_unmoved_axes) {
  if (!placed_blocks || placed_blocks->size() <= 1) {
    return;
  }
  const std::size_t n = placed_blocks->size();
  const double grid_snap =
      (std::isfinite(cfg.grid_snap) && cfg.grid_snap > 0.0) ? cfg.grid_snap
                                                            : 0.0;
  const double half_gap = 0.5 * ComputeVpscPadGap(cfg);

  struct NodeBox {
    Id id = 0;
    double cx = 0.0;
    double cy = 0.0;
    double w = 0.0;
    double h = 0.0;
    double l_ext = 0.0;
    double r_ext = 0.0;
    double t_ext = 0.0;
    double b_ext = 0.0;

    double Pl() const { return cx - 0.5 * w - l_ext; }
    double Pr() const { return cx + 0.5 * w + r_ext; }
    double Pt() const { return cy - 0.5 * h - t_ext; }
    double Pb() const { return cy + 0.5 * h + b_ext; }
  };

  std::vector<NodeBox> boxes(n);
  std::vector<double> orig_cx(n, 0.0);
  std::vector<double> orig_cy(n, 0.0);
  double max_box_pad_w = 0.0;
  double max_box_pad_h = 0.0;

  for (std::size_t i = 0; i < n; ++i) {
    const Id bid = (*placed_blocks)[i].first;
    const Rect& r = (*placed_blocks)[i].second;
    const auto hit = hints.find(bid);
    const BlockLayoutHint h_val =
        (hit != hints.end()) ? hit->second : BlockLayoutHint{};
    NodeBox& nb = boxes[i];
    nb.id = bid;
    const double raw_w = r.r - r.l;
    const double raw_h = r.b - r.t;
    nb.w = std::max(1.0, std::isfinite(raw_w) ? raw_w : 1.0);
    nb.h = std::max(1.0, std::isfinite(raw_h) ? raw_h : 1.0);
    nb.cx = (std::isfinite(r.l) && std::isfinite(r.r))
                ? (std::isfinite(raw_w) ? (r.l + 0.5 * raw_w)
                                        : (0.5 * r.l + 0.5 * r.r))
                : 0.0;
    nb.cy = (std::isfinite(r.t) && std::isfinite(r.b))
                ? (std::isfinite(raw_h) ? (r.t + 0.5 * raw_h)
                                        : (0.5 * r.t + 0.5 * r.b))
                : 0.0;
    const double lp = std::isfinite(h_val.label_left_pad) ? h_val.label_left_pad : 0.0;
    const double rp = std::isfinite(h_val.label_right_pad) ? h_val.label_right_pad : 0.0;
    const double tp = std::isfinite(h_val.label_top_pad) ? h_val.label_top_pad : 0.0;
    const double bp = std::isfinite(h_val.label_bottom_pad) ? h_val.label_bottom_pad : 0.0;
    nb.l_ext = std::max(0.0, lp) + half_gap;
    nb.r_ext = std::max(0.0, rp) + half_gap;
    nb.t_ext = std::max(0.0, tp) + half_gap;
    nb.b_ext = std::max(0.0, bp) + half_gap;

    orig_cx[i] = nb.cx;
    orig_cy[i] = nb.cy;
    max_box_pad_w = std::max(max_box_pad_w, nb.w + nb.l_ext + nb.r_ext);
    max_box_pad_h = std::max(max_box_pad_h, nb.h + nb.t_ext + nb.b_ext);
  }

  auto should_push_x = [&](std::size_t u, std::size_t v, double u_l, double u_r,
                           double u_t, double u_b, double v_l, double v_r,
                           double v_t, double v_b) {
    const double span_x = std::max(1.0, 0.5 * ((u_r - u_l) + (v_r - v_l)));
    const double span_y = std::max(1.0, 0.5 * ((u_b - u_t) + (v_b - v_t)));
    const double orig_nx = std::abs(orig_cx[u] - orig_cx[v]) / span_x;
    const double orig_ny = std::abs(orig_cy[u] - orig_cy[v]) / span_y;
    if (std::abs(orig_nx - orig_ny) > 1e-6) {
      return orig_nx > orig_ny;
    }
    const double ov_x = std::min(u_r, v_r) - std::max(u_l, v_l);
    const double ov_y = std::min(u_b, v_b) - std::max(u_t, v_t);
    return ov_x <= ov_y + 1e-9;
  };

  std::vector<std::size_t> order(n);
  for (std::size_t i = 0; i < n; ++i) {
    order[i] = i;
  }
  std::vector<std::size_t> active_ov;

  // Unified O(N log N) scanline sweep parameterized by axis (X vs Y) and stage
  // (continuous center sweep vs post-snap outward grid guard sweep).
  auto run_axis_sweep = [&](bool y_axis, bool guard_mode, bool force_all) -> bool {
    bool moved = false;
    auto pmin = [&](std::size_t i) -> double {
      if (guard_mode) {
        const Rect& r = (*placed_blocks)[i].second;
        return y_axis ? (r.t - boxes[i].t_ext) : (r.l - boxes[i].l_ext);
      }
      return y_axis ? boxes[i].Pt() : boxes[i].Pl();
    };
    auto pmax = [&](std::size_t i) -> double {
      if (guard_mode) {
        const Rect& r = (*placed_blocks)[i].second;
        return y_axis ? (r.b + boxes[i].b_ext) : (r.r + boxes[i].r_ext);
      }
      return y_axis ? boxes[i].Pb() : boxes[i].Pr();
    };
    auto cmin = [&](std::size_t i) -> double {
      if (guard_mode) {
        const Rect& r = (*placed_blocks)[i].second;
        return y_axis ? (r.l - boxes[i].l_ext) : (r.t - boxes[i].t_ext);
      }
      return y_axis ? boxes[i].Pl() : boxes[i].Pt();
    };
    auto cmax = [&](std::size_t i) -> double {
      if (guard_mode) {
        const Rect& r = (*placed_blocks)[i].second;
        return y_axis ? (r.r + boxes[i].r_ext) : (r.b + boxes[i].b_ext);
      }
      return y_axis ? boxes[i].Pr() : boxes[i].Pb();
    };

    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
      const double pa = pmin(a);
      const double pb = pmin(b);
      if (OrderedDoubleLess(pa, pb)) return true;
      if (OrderedDoubleLess(pb, pa)) return false;
      return boxes[a].id < boxes[b].id;
    });

    struct EndEv {
      double end = 0.0;
      std::size_t idx = 0;
      bool operator>(const EndEv& o) const {
        if (OrderedDoubleLess(o.end, end)) return true;
        if (OrderedDoubleLess(end, o.end)) return false;
        return idx > o.idx;
      }
    };
    struct CrossKeyLess {
      bool operator()(const std::pair<double, std::size_t>& a,
                      const std::pair<double, std::size_t>& b) const {
        if (OrderedDoubleLess(a.first, b.first)) return true;
        if (OrderedDoubleLess(b.first, a.first)) return false;
        return a.second < b.second;
      }
    };
    std::priority_queue<EndEv, std::vector<EndEv>, std::greater<EndEv>> expire;
    std::set<std::pair<double, std::size_t>, CrossKeyLess> active_by_cross;
    std::vector<bool> is_active(n, false);
    const double max_cross_pad = y_axis ? max_box_pad_w : max_box_pad_h;

    for (std::size_t u : order) {
      const double up0 = pmin(u);
      const double up1 = pmax(u);
      const double uc0 = cmin(u);
      const double uc1 = cmax(u);
      while (!expire.empty() && expire.top().end <= up0 + 1e-6) {
        const std::size_t v = expire.top().idx;
        expire.pop();
        if (is_active[v]) {
          active_by_cross.erase({cmin(v), v});
          is_active[v] = false;
        }
      }
      active_ov.clear();
      for (auto it = active_by_cross.lower_bound(
               {uc0 - max_cross_pad - 1e-6, std::size_t{0}});
           it != active_by_cross.end() && it->first < uc1 - 1e-6; ++it) {
        const std::size_t v = it->second;
        if (cmax(v) > uc0 + 1e-6 && cmin(v) < uc1 - 1e-6 &&
            (!guard_mode ? (pmax(v) > up0 + 1e-6) : true)) {
          active_ov.push_back(v);
        }
      }

      double req_p = up0;
      const double pad_p_u =
          guard_mode ? ((y_axis ? boxes[u].h + boxes[u].t_ext + boxes[u].b_ext
                                : boxes[u].w + boxes[u].l_ext + boxes[u].r_ext))
                     : (up1 - up0);
      bool changed = true;
      std::size_t fp_iter = 0;
      while (changed && fp_iter <= active_ov.size()) {
        changed = false;
        ++fp_iter;
        for (std::size_t v : active_ov) {
          const double vp0 = pmin(v);
          const double vp1 = pmax(v);
          if (vp0 < req_p + pad_p_u - 1e-6 && vp1 > req_p + 1e-6) {
            if (!force_all) {
              const double vc0 = cmin(v);
              const double vc1 = cmax(v);
              const bool push_x =
                  y_axis ? should_push_x(u, v, uc0, uc1, req_p, req_p + pad_p_u,
                                         vc0, vc1, vp0, vp1)
                         : should_push_x(u, v, req_p, req_p + pad_p_u, uc0, uc1,
                                         vp0, vp1, vc0, vc1);
              if (y_axis ? push_x : !push_x) {
                continue;
              }
            }
            double next_p = vp1 + (guard_mode ? 1e-3 : 0.5);
            if (guard_mode && grid_snap > 0.0) {
              const double min_ext = y_axis ? boxes[u].t_ext : boxes[u].l_ext;
              const double req_coord = vp1 + min_ext;
              double snapped =
                  std::ceil(req_coord / grid_snap - 1e-9) * grid_snap;
              if (snapped - min_ext < vp1 - 1e-6) {
                snapped += grid_snap;
              }
              next_p = snapped - min_ext;
            }
            if (next_p > req_p + 1e-6) {
              req_p = next_p;
              changed = true;
            }
          }
        }
      }

      if (req_p > up0 + 1e-6) {
        moved = true;
        if (guard_mode) {
          Rect& ru = (*placed_blocks)[u].second;
          if (y_axis) {
            const double nt = req_p + boxes[u].t_ext;
            ru.t = nt;
            ru.b = nt + boxes[u].h;
          } else {
            const double nl = req_p + boxes[u].l_ext;
            ru.l = nl;
            ru.r = nl + boxes[u].w;
          }
        } else {
          if (y_axis) {
            boxes[u].cy += (req_p - up0);
          } else {
            boxes[u].cx += (req_p - up0);
          }
        }
      }
      active_by_cross.insert({uc0, u});
      is_active[u] = true;
      expire.push({pmax(u), u});
    }
    return moved;
  };

  for (int pass = 0; pass < 8; ++pass) {
    const bool mx = preserve_unmoved_axes
                        ? run_axis_sweep(false, false, true)
                        : run_axis_sweep((pass % 2) != 0, false, false);
    const bool my = preserve_unmoved_axes
                        ? run_axis_sweep(true, false, true)
                        : run_axis_sweep((pass % 2) == 0, false, false);
    if (!mx && !my) {
      break;
    }
  }

  // Snap outward (never inward) to grid_snap (optionally only on axes moved by
  // overlap removal so pre-aligned pin collinearity is preserved in Track A).
  for (std::size_t i = 0; i < n; ++i) {
    const bool snap_x =
        !preserve_unmoved_axes || std::abs(boxes[i].cx - orig_cx[i]) > 1e-6;
    const bool snap_y =
        !preserve_unmoved_axes || std::abs(boxes[i].cy - orig_cy[i]) > 1e-6;
    const Rect& orig_r = (*placed_blocks)[i].second;
    double nl = 0.0;
    double nt = 0.0;
    if (!snap_x && std::isfinite(orig_r.l) && std::isfinite(orig_r.r)) {
      nl = orig_r.l;
    } else {
      const double raw_nl = boxes[i].cx - 0.5 * boxes[i].w;
      nl = (snap_x && cfg.grid_snap > 0.0 && std::isfinite(raw_nl))
               ? std::ceil(raw_nl / cfg.grid_snap - 1e-9) * cfg.grid_snap
               : raw_nl;
    }
    if (!snap_y && std::isfinite(orig_r.t) && std::isfinite(orig_r.b)) {
      nt = orig_r.t;
    } else {
      const double raw_nt = boxes[i].cy - 0.5 * boxes[i].h;
      nt = (snap_y && cfg.grid_snap > 0.0 && std::isfinite(raw_nt))
               ? std::ceil(raw_nt / cfg.grid_snap - 1e-9) * cfg.grid_snap
               : raw_nt;
    }
    if (!std::isfinite(nl)) nl = 0.0;
    if (!std::isfinite(nt)) nt = 0.0;
    (*placed_blocks)[i].second = {nl, nt, nl + boxes[i].w, nt + boxes[i].h};
  }

  if (preserve_unmoved_axes) {
    for (int guard_pass = 0; guard_pass < 8; ++guard_pass) {
      if (!run_axis_sweep(false, true, true)) {
        break;
      }
    }
  } else {
    for (int guard_pass = 0; guard_pass < 6; ++guard_pass) {
      const bool gx = run_axis_sweep(false, true, false);
      const bool gy = run_axis_sweep(true, true, false);
      if (!gx && !gy) {
        break;
      }
    }
    for (int guard_pass = 0; guard_pass < 4; ++guard_pass) {
      if (!run_axis_sweep(false, true, true)) {
        break;
      }
    }
  }
}

void ComputePivotMdsInit(
    const std::vector<std::size_t>& comp,
    const std::vector<int>& local_idx,
    const std::vector<std::vector<std::size_t>>& adj,
    std::size_t first_pivot,
    std::size_t max_pivots,
    double ideal_len,
    bool avoid_quadratic_bow,
    PivotMdsProblem* prob_out,
    std::vector<double>* cx_out,
    std::vector<double>* cy_out) {
  const std::size_t m = comp.size();
  prob_out->pivots.clear();
  prob_out->piv_dist.clear();
  cx_out->assign(m, 0.0);
  cy_out->assign(m, 0.0);
  if (m == 0) {
    return;
  }
  if (m == 1) {
    prob_out->pivots.push_back(0);
    prob_out->piv_dist.assign(1, std::vector<int>(1, 0));
    return;
  }

  const std::size_t k = std::min(m, std::max<std::size_t>(1, max_pivots));
  prob_out->pivots.reserve(k);
  prob_out->piv_dist.assign(k, std::vector<int>(m, 0));
  std::vector<int> min_piv_dist(m, std::numeric_limits<int>::max());
  std::vector<std::size_t> bfs_q(m);

  std::size_t cur_piv = (first_pivot < m) ? first_pivot : 0;
  for (std::size_t pi = 0; pi < k; ++pi) {
    prob_out->pivots.push_back(cur_piv);
    std::vector<int>& dists = prob_out->piv_dist[pi];
    std::fill(dists.begin(), dists.end(), -1);
    std::size_t qh = 0, qt = 0;
    dists[cur_piv] = 0;
    bfs_q[qt++] = cur_piv;
    while (qh < qt) {
      const std::size_t lu = bfs_q[qh++];
      const int du = dists[lu] + 1;
      for (std::size_t gv : adj[comp[lu]]) {
        const int lv = local_idx[gv];
        if (lv >= 0 && dists[static_cast<std::size_t>(lv)] < 0) {
          dists[static_cast<std::size_t>(lv)] = du;
          bfs_q[qt++] = static_cast<std::size_t>(lv);
        }
      }
    }
    std::size_t next_piv = 0;
    int best_d = -1;
    for (std::size_t i = 0; i < m; ++i) {
      if (dists[i] >= 0 && dists[i] < min_piv_dist[i]) {
        min_piv_dist[i] = dists[i];
      }
      if (min_piv_dist[i] > best_d) {
        best_d = min_piv_dist[i];
        next_piv = i;
      }
    }
    cur_piv = next_piv;
  }

  std::vector<double> col_mean(k, 0.0);
  std::vector<double> row_mean(m, 0.0);
  double grand_mean = 0.0;
  std::vector<double> d2(m * k, 0.0);
  for (std::size_t i = 0; i < m; ++i) {
    for (std::size_t p = 0; p < k; ++p) {
      const double d =
          static_cast<double>(std::max(0, prob_out->piv_dist[p][i])) * ideal_len;
      const double val = d * d;
      d2[i * k + p] = val;
      row_mean[i] += val;
      col_mean[p] += val;
      grand_mean += val;
    }
  }
  for (std::size_t i = 0; i < m; ++i) {
    row_mean[i] /= static_cast<double>(k);
  }
  for (std::size_t p = 0; p < k; ++p) {
    col_mean[p] /= static_cast<double>(m);
  }
  grand_mean /= static_cast<double>(m * k);

  for (std::size_t i = 0; i < m; ++i) {
    for (std::size_t p = 0; p < k; ++p) {
      d2[i * k + p] =
          -0.5 * (d2[i * k + p] - row_mean[i] - col_mean[p] + grand_mean);
    }
  }

  std::vector<double> gram(k * k, 0.0);
  for (std::size_t i = 0; i < m; ++i) {
    const double* row = &d2[i * k];
    for (std::size_t a = 0; a < k; ++a) {
      const double ra = row[a];
      for (std::size_t b = a; b < k; ++b) {
        gram[a * k + b] += ra * row[b];
      }
    }
  }
  for (std::size_t a = 0; a < k; ++a) {
    for (std::size_t b = 0; b < a; ++b) {
      gram[a * k + b] = gram[b * k + a];
    }
  }

  auto power_vec = [&](std::vector<double>& v,
                       const std::vector<const std::vector<double>*>& orths) {
    for (std::size_t p = 0; p < k; ++p) {
      v[p] = 1.0 / std::sqrt(static_cast<double>(k)) +
             0.01 * static_cast<double>(p + 1);
    }
    for (int it = 0; it < 20; ++it) {
      for (const std::vector<double>* orth : orths) {
        double dot = 0.0;
        for (std::size_t p = 0; p < k; ++p) dot += v[p] * (*orth)[p];
        for (std::size_t p = 0; p < k; ++p) v[p] -= dot * (*orth)[p];
      }
      std::vector<double> nxt(k, 0.0);
      for (std::size_t a = 0; a < k; ++a) {
        double s = 0.0;
        for (std::size_t b = 0; b < k; ++b) s += gram[a * k + b] * v[b];
        nxt[a] = s;
      }
      for (const std::vector<double>* orth : orths) {
        double dot = 0.0;
        for (std::size_t p = 0; p < k; ++p) dot += nxt[p] * (*orth)[p];
        for (std::size_t p = 0; p < k; ++p) nxt[p] -= dot * (*orth)[p];
      }
      double norm = 0.0;
      for (double xv : nxt) norm += xv * xv;
      norm = std::sqrt(norm);
      if (!(norm > 1e-12) || !std::isfinite(norm)) {
        break;
      }
      for (std::size_t p = 0; p < k; ++p) {
        v[p] = nxt[p] / norm;
      }
    }
  };

  std::vector<double> e0(k, 0.0), e1(k, 0.0);
  power_vec(e0, {});
  power_vec(e1, {&e0});

  auto project_axis = [&](const std::vector<double>& ev,
                          std::vector<double>* out) {
    out->resize(m);
    for (std::size_t i = 0; i < m; ++i) {
      double acc = 0.0;
      for (std::size_t p = 0; p < k; ++p) {
        acc += d2[i * k + p] * ev[p];
      }
      (*out)[i] = std::isfinite(acc) ? acc : 0.0;
    }
  };

  project_axis(e0, cx_out);
  project_axis(e1, cy_out);

  if (avoid_quadratic_bow && m >= 6 && k >= 3) {
    std::vector<double> e2(k, 0.0);
    power_vec(e2, {&e0, &e1});
    std::vector<double> cand2;
    project_axis(e2, &cand2);

    // Orthonormalize {1, cx, cx^2} over the m nodes and discard quadratic U-bow.
    std::vector<double> b1, b2;
    const auto [has_b1, has_b2] =
        BuildQuadraticOrthonormalBasis(*cx_out, &b1, &b2);

    std::vector<double> res1, res2;
    const double frac1 =
        OrthogonalResidualFraction(*cy_out, b1, b2, has_b1, has_b2, &res1);
    const double frac2 =
        OrthogonalResidualFraction(cand2, b1, b2, has_b1, has_b2, &res2);
    double cand1_sq = 0.0, cand2_sq = 0.0;
    for (double v : *cy_out) cand1_sq += v * v;
    for (double v : cand2) cand2_sq += v * v;
    if (cand2_sq > 1e-6 * cand1_sq && frac2 > frac1) {
      *cy_out = std::move(res2);
    } else if (frac1 > 1e-6) {
      *cy_out = std::move(res1);
    }
  }

  // Degenerate/collinear spectral projection guard.
  double var_x = 0.0, var_y = 0.0;
  for (std::size_t i = 0; i < m; ++i) {
    var_x += (*cx_out)[i] * (*cx_out)[i];
    var_y += (*cy_out)[i] * (*cy_out)[i];
  }
  const double var_eps = 1e-3 * ideal_len * ideal_len;
  if (var_x < var_eps || var_y < var_eps) {
    const double inv_m = 1.0 / static_cast<double>(m);
    for (std::size_t i = 0; i < m; ++i) {
      const double ang =
          2.0 * 3.14159265358979323846 * static_cast<double>(i) * inv_m;
      if (var_x < var_eps) {
        (*cx_out)[i] += 0.5 * ideal_len * std::cos(ang);
      }
      if (var_y < var_eps) {
        (*cy_out)[i] += 0.5 * ideal_len * std::sin(ang);
      }
    }
  }
}

void RunPivotStressIterations(
    const std::vector<std::size_t>& comp,
    const std::vector<int>& local_idx,
    const std::vector<std::vector<std::size_t>>& adj,
    const PivotMdsProblem& prob,
    double ideal_len,
    int iters,
    std::vector<double>* cx_inout,
    std::vector<double>* cy_inout,
    const PivotStressBandConstraints* bands) {
  const std::size_t m = comp.size();
  if (m <= 1 || iters <= 0) {
    return;
  }
  auto& cx = *cx_inout;
  auto& cy = *cy_inout;
  const std::size_t k = prob.pivots.size();
  const double w_edge = 1.0 / std::max(1.0, ideal_len * ideal_len);
  const double inter_scale =
      (bands && bands->band_of) ? bands->inter_band_weight_scale : 1.0;
  const bool clamp_y = (bands && bands->y_min && bands->y_max &&
                        bands->y_min->size() == m && bands->y_max->size() == m);

  std::vector<double> nx(m), ny(m);
  for (int iter = 0; iter < iters; ++iter) {
    for (std::size_t i = 0; i < m; ++i) {
      double sum_w = 0.0;
      double acc_x = 0.0;
      double acc_y = 0.0;

      for (std::size_t gv : adj[comp[i]]) {
        const std::size_t j = static_cast<std::size_t>(local_idx[gv]);
        const double dx = cx[i] - cx[j];
        const double dy = cy[i] - cy[j];
        const double d2 = dx * dx + dy * dy;
        const double dist = std::isfinite(d2) ? std::sqrt(d2) : 0.0;
        const double ux =
            (dist > 1e-6) ? (dx / dist) : ((i < j) ? -1.0 : 1.0);
        const double uy = (dist > 1e-6) ? (dy / dist) : 0.0;
        const double w =
            (bands && bands->band_of &&
             (*bands->band_of)[i] != (*bands->band_of)[j])
                ? (inter_scale * w_edge)
                : w_edge;
        sum_w += w;
        acc_x += w * (cx[j] + ideal_len * ux);
        acc_y += w * (cy[j] + ideal_len * uy);
      }

      for (std::size_t p = 0; p < k; ++p) {
        const std::size_t pj = prob.pivots[p];
        if (pj == i || prob.piv_dist[p][i] <= 0) {
          continue;
        }
        const double target_d =
            static_cast<double>(prob.piv_dist[p][i]) * ideal_len;
        const double w = 1.0 / std::max(1.0, target_d * target_d);
        const double dx = cx[i] - cx[pj];
        const double dy = cy[i] - cy[pj];
        const double d2 = dx * dx + dy * dy;
        const double dist = std::isfinite(d2) ? std::sqrt(d2) : 0.0;
        const double ux =
            (dist > 1e-6) ? (dx / dist) : ((i < pj) ? -1.0 : 1.0);
        const double uy = (dist > 1e-6) ? (dy / dist) : 0.0;
        sum_w += w;
        acc_x += w * (cx[pj] + target_d * ux);
        acc_y += w * (cy[pj] + target_d * uy);
      }

      double tx = cx[i];
      double ty = cy[i];
      if (sum_w > 1e-12) {
        const double cand_x = acc_x / sum_w;
        const double cand_y = acc_y / sum_w;
        if (std::isfinite(cand_x)) tx = cand_x;
        if (std::isfinite(cand_y)) ty = cand_y;
      }
      if (clamp_y) {
        const double lo = (*bands->y_min)[i];
        const double hi = (*bands->y_max)[i];
        ty = (lo <= hi) ? std::clamp(ty, lo, hi) : (0.5 * (lo + hi));
      }
      nx[i] = tx;
      ny[i] = ty;
    }
    cx.swap(nx);
    cy.swap(ny);
  }
}

}  // namespace electrical_detail
}  // namespace localroute
