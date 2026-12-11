// Top-level Track C SLD dispatcher and Mode 3 provincial-grid hierarchical
// placer for large power networks exceeding exact-grid scale limits.
// See docs/guide/10_busbar_sld_layout.md

#include "busbar_sld_layout.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "busbar_sld_internal.h"
#include "electrical_placement_solvers.h"
#include "localroute/spatial_grid_index.h"

namespace localroute {
namespace sld_detail {
namespace {

void FinalizeSldOutputs(const std::vector<Id>& movable_ids,
                        const std::unordered_set<Id>& busbar_set,
                        const std::unordered_map<Id, BlockLayoutHint>& hints,
                        const std::unordered_map<Id, int>& chosen_qts,
                        std::vector<std::pair<Id, Rect>>& placed,
                        std::unordered_map<Id, Rect>& candidate_rects,
                        std::unordered_map<Id, Block>& candidate_blocks,
                        std::vector<std::pair<Id, Rect>>* placed_blocks_out,
                        std::unordered_map<Id, Rect>* final_rects_out,
                        std::unordered_map<Id, Block>* working_blocks_out,
                        LayoutResult* result_out) {
  for (Id bid : movable_ids) {
    const auto hit = hints.find(bid);
    const int orig_qt = (hit != hints.end())
                            ? (NormalizeQuarterTurns(hit->second.quarter_turns))
                            : 0;
    const auto qit = chosen_qts.find(bid);
    const int new_qt = (qit != chosen_qts.end()) ? qit->second : orig_qt;
    const bool is_bus = (busbar_set.count(bid) != 0);
    if (new_qt != orig_qt) {
      result_out->block_quarter_turns.emplace_back(bid, new_qt);
    }
    if (is_bus || new_qt != orig_qt) {
      result_out->block_updated_pins.emplace_back(
          bid, candidate_blocks.at(bid).pins);
    }
  }
  *placed_blocks_out = std::move(placed);
  *final_rects_out = std::move(candidate_rects);
  *working_blocks_out = std::move(candidate_blocks);
}

struct SuperEdge {
  std::size_t u = 0;
  std::size_t v = 0;
  std::size_t weight = 1;
};

struct GridAssignment {
  std::vector<std::vector<std::size_t>> rows;
  std::vector<std::size_t> row_band;
  std::vector<std::size_t> row_of;
  std::vector<std::size_t> pos_in_row;
};

// General L2 supernode layout: quadratic-bow-free Dig-CoLa voltage-constrained
// PivotMDS + Projected Stress Majorization, edge-span-optimal grid folding,
// 2-pass cross-row barycenter 1D-VPSC with uniform column slots,
// channel-density adaptive corridor spacing, and 2D shelf packing for
// disconnected islands.
std::vector<std::pair<Id, Rect>> PlaceSupernodesDigColaAndRows(
    std::size_t K, const std::vector<double>& sw, const std::vector<double>& sh,
    const std::vector<long long>& cluster_kv,
    const std::vector<double>& orig_cx, const std::vector<double>& orig_cy,
    const std::vector<SuperEdge>& super_edges, const LayoutConfig& cfg,
    double obs_buf, double grid) {
  std::vector<std::pair<Id, Rect>> super_placed(K);
  for (std::size_t ci = 0; ci < K; ++ci) {
    super_placed[ci] = {static_cast<Id>(ci + 1), {0.0, 0.0, sw[ci], sh[ci]}};
  }
  if (K == 0) {
    return super_placed;
  }

  std::vector<std::vector<std::size_t>> super_adj(K);
  for (const SuperEdge& ep : super_edges) {
    if (ep.u < K && ep.v < K && ep.u != ep.v) {
      super_adj[ep.u].push_back(ep.v);
      super_adj[ep.v].push_back(ep.u);
    }
  }

  const double base_gap = FiniteOr(cfg.component_gap, 48.0);
  const double col_gap = std::max({base_gap, 80.0, 2.0 * obs_buf + 48.0});
  const double row_gap = std::max({base_gap, 80.0, 2.0 * obs_buf + 48.0});
  const double tier_gap = std::max(row_gap * 1.4, 110.0);
  const double target_ratio = std::clamp(cfg.target_component_aspect_ratio > 0.0
                                             ? cfg.target_component_aspect_ratio
                                             : 1.6,
                                         1.2, 2.0);

  std::vector<bool> vis(K, false);
  std::vector<std::vector<std::size_t>> comps;
  for (std::size_t seed = 0; seed < K; ++seed) {
    if (vis[seed]) continue;
    std::vector<std::size_t> comp;
    std::queue<std::size_t> q;
    vis[seed] = true;
    q.push(seed);
    while (!q.empty()) {
      const std::size_t u = q.front();
      q.pop();
      comp.push_back(u);
      for (std::size_t v : super_adj[u]) {
        if (!vis[v]) {
          vis[v] = true;
          q.push(v);
        }
      }
    }
    std::sort(comp.begin(), comp.end());
    comps.push_back(std::move(comp));
  }
  std::sort(
      comps.begin(), comps.end(),
      [](const std::vector<std::size_t>& a, const std::vector<std::size_t>& b) {
        if (a.size() != b.size()) return a.size() > b.size();
        return a.front() < b.front();
      });

  struct CompBox {
    std::vector<std::size_t> members;
    std::vector<Rect> rects;
    Rect bbox{};
  };
  std::vector<CompBox> laid_comps;
  laid_comps.reserve(comps.size());
  std::vector<int> local_idx(K, -1);

  for (const auto& comp : comps) {
    const std::size_t m = comp.size();
    CompBox cbox;
    cbox.members = comp;
    cbox.rects.resize(m);
    if (m == 1) {
      const std::size_t g = comp[0];
      cbox.rects[0] = {0.0, 0.0, sw[g], sh[g]};
      cbox.bbox = cbox.rects[0];
      laid_comps.push_back(std::move(cbox));
      continue;
    }

    for (std::size_t i = 0; i < m; ++i) {
      local_idx[comp[i]] = static_cast<int>(i);
    }

    std::vector<long long> tiers;
    for (std::size_t i = 0; i < m; ++i) {
      const long long kv = cluster_kv[comp[i]];
      if (kv > 0) tiers.push_back(kv);
    }
    std::sort(tiers.begin(), tiers.end(), std::greater<long long>());
    tiers.erase(std::unique(tiers.begin(), tiers.end()), tiers.end());

    const bool multi_tier = (tiers.size() >= 2);
    bool has_zero_tier = false;
    std::vector<std::size_t> band_of(m, 0);
    if (multi_tier) {
      for (std::size_t i = 0; i < m; ++i) {
        const long long kv = cluster_kv[comp[i]];
        if (kv > 0) {
          for (std::size_t ti = 0; ti < tiers.size(); ++ti) {
            if (tiers[ti] == kv) {
              band_of[i] = ti;
              break;
            }
          }
        } else {
          band_of[i] = tiers.size();
          has_zero_tier = true;
        }
      }
    }
    const std::size_t num_bands =
        multi_tier ? (tiers.size() + (has_zero_tier ? 1u : 0u)) : 1u;

    double sum_w = 0.0, sum_h = 0.0, total_area = 0.0, max_sw = 40.0;
    for (std::size_t i = 0; i < m; ++i) {
      const std::size_t g = comp[i];
      sum_w += sw[g];
      sum_h += sh[g];
      max_sw = std::max(max_sw, sw[g]);
      total_area += (sw[g] + col_gap) * (sh[g] + row_gap);
    }
    const double avg_w = sum_w / static_cast<double>(m);
    const double avg_h = sum_h / static_cast<double>(m);
    const double slot_w = (max_sw <= 1.6 * avg_w) ? max_sw : avg_w;
    const double target_W = std::max(
        avg_w + col_gap, std::sqrt(std::max(1.0, total_area) * target_ratio));
    const double ideal_len = 0.5 * ((avg_w + col_gap) + (avg_h + row_gap));

    std::vector<double> band_top(num_bands, -1e12);
    std::vector<double> band_bot(num_bands, 1e12);
    if (multi_tier) {
      std::vector<double> b_sum_w(num_bands, 0.0);
      std::vector<double> b_sum_h(num_bands, 0.0);
      std::vector<std::size_t> b_cnt(num_bands, 0);
      for (std::size_t i = 0; i < m; ++i) {
        const std::size_t b = band_of[i];
        const std::size_t g = comp[i];
        b_sum_w[b] += sw[g] + col_gap;
        b_sum_h[b] += sh[g];
        ++b_cnt[b];
      }
      double y_cursor = 0.0;
      for (std::size_t b = 0; b < num_bands; ++b) {
        if (b_cnt[b] == 0) {
          band_top[b] = y_cursor;
          band_bot[b] = y_cursor;
          continue;
        }
        const double b_avg_h = b_sum_h[b] / static_cast<double>(b_cnt[b]);
        const double r_est =
            std::max(1.0, std::ceil(b_sum_w[b] / std::max(1.0, target_W)));
        const double bh = r_est * (b_avg_h + row_gap) - row_gap;
        band_top[b] = y_cursor;
        band_bot[b] = y_cursor + std::max(b_avg_h, bh);
        y_cursor = band_bot[b] + tier_gap;
      }
    }

    std::size_t first_piv = 0;
    for (std::size_t i = 1; i < m; ++i) {
      if (band_of[i] < band_of[first_piv]) first_piv = i;
    }

    electrical_detail::PivotMdsProblem prob;
    std::vector<double> cx, cy;
    electrical_detail::ComputePivotMdsInit(
        comp, local_idx, super_adj, first_piv, std::min<std::size_t>(m, 50u),
        ideal_len, /*avoid_quadratic_bow=*/true, &prob, &cx, &cy);

    double min_cx = cx[0], max_cx = cx[0], min_cy = cy[0], max_cy = cy[0];
    for (std::size_t i = 1; i < m; ++i) {
      min_cx = std::min(min_cx, cx[i]);
      max_cx = std::max(max_cx, cx[i]);
      min_cy = std::min(min_cy, cy[i]);
      max_cy = std::max(max_cy, cy[i]);
    }
    if (max_cx - min_cx < 1e-3 * ideal_len) {
      for (std::size_t i = 0; i < m; ++i) {
        const double ang = 2.0 * 3.14159265358979323846 *
                           static_cast<double>(i) / static_cast<double>(m);
        cx[i] = 0.5 * target_W * std::cos(ang);
      }
      min_cx = -0.5 * target_W;
      max_cx = 0.5 * target_W;
    }

    double mean_ox = 0.0, mean_oy = 0.0;
    for (std::size_t i = 0; i < m; ++i) {
      mean_ox += orig_cx[comp[i]];
      mean_oy += orig_cy[comp[i]];
    }
    mean_ox /= static_cast<double>(m);
    mean_oy /= static_cast<double>(m);

    const double cx_mid = 0.5 * (min_cx + max_cx);
    const double cx_scale = target_W / std::max(1.0, max_cx - min_cx);
    double dot_x = 0.0;
    for (std::size_t i = 0; i < m; ++i) {
      cx[i] = (cx[i] - cx_mid) * cx_scale;
      dot_x += cx[i] * (orig_cx[comp[i]] - mean_ox);
    }
    if (dot_x < 0.0) {
      for (double& vx : cx) vx = -vx;
    }

    const double cy_mid = 0.5 * (min_cy + max_cy);
    const double cy_span = std::max(1.0, max_cy - min_cy);
    {
      double dot_y_orig = 0.0;
      for (std::size_t i = 0; i < m; ++i) {
        dot_y_orig += (cy[i] - cy_mid) * (orig_cy[comp[i]] - mean_oy);
      }
      if (dot_y_orig < 0.0) {
        for (std::size_t i = 0; i < m; ++i) {
          cy[i] = 2.0 * cy_mid - cy[i];
        }
      }
    }
    const std::vector<double> cy_free = cy;
    std::vector<double> y_min(m, -1e12), y_max(m, 1e12);
    if (multi_tier) {
      for (std::size_t i = 0; i < m; ++i) {
        const std::size_t b = band_of[i];
        const double b_mid = 0.5 * (band_top[b] + band_bot[b]);
        const double b_h = std::max(0.0, band_bot[b] - band_top[b]);
        const double norm_e1 = (cy[i] - cy_mid) / cy_span;
        cy[i] = b_mid + 0.25 * b_h * norm_e1;
        const double half_h = 0.5 * sh[comp[i]];
        const double lo = band_top[b] + half_h;
        const double hi = band_bot[b] - half_h;
        if (lo <= hi) {
          y_min[i] = lo;
          y_max[i] = hi;
        } else {
          y_min[i] = b_mid;
          y_max[i] = b_mid;
        }
      }
    } else {
      const double y_scale = target_W / (target_ratio * cy_span);
      for (std::size_t i = 0; i < m; ++i) {
        cy[i] = (cy[i] - cy_mid) * y_scale;
      }
    }

    const int stress_iters = (m > 1000) ? 12 : 25;
    electrical_detail::PivotStressBandConstraints bands;
    bands.band_of = multi_tier ? &band_of : nullptr;
    bands.inter_band_weight_scale = 1.5;
    bands.y_min = multi_tier ? &y_min : nullptr;
    bands.y_max = multi_tier ? &y_max : nullptr;
    electrical_detail::RunPivotStressIterations(
        comp, local_idx, super_adj, prob, ideal_len, stress_iters, &cx, &cy,
        multi_tier ? &bands : nullptr);

    {
      double s_min_x = cx[0], s_max_x = cx[0];
      for (std::size_t i = 1; i < m; ++i) {
        s_min_x = std::min(s_min_x, cx[i]);
        s_max_x = std::max(s_max_x, cx[i]);
      }
      if (s_max_x - s_min_x > 1e-6) {
        const double s_mid = 0.5 * (s_min_x + s_max_x);
        const double s_scale = target_W / (s_max_x - s_min_x);
        for (double& vx : cx) vx = (vx - s_mid) * s_scale;
      }
    }

    // Collect component-internal weighted edges & sorted per-band node lists.
    struct LocalEdge {
      std::size_t u = 0;
      std::size_t v = 0;
      std::size_t w = 1;
    };
    std::vector<LocalEdge> comp_edges;
    std::vector<std::vector<LocalEdge>> comp_adj(m);
    double total_edge_weight = 0.0;
    for (const SuperEdge& se : super_edges) {
      const int lu = local_idx[se.u];
      const int lv = local_idx[se.v];
      if (lu >= 0 && lv >= 0 && lu != lv) {
        const std::size_t a = static_cast<std::size_t>(lu);
        const std::size_t b = static_cast<std::size_t>(lv);
        comp_edges.push_back({a, b, se.weight});
        comp_adj[a].push_back({a, b, se.weight});
        comp_adj[b].push_back({b, a, se.weight});
        total_edge_weight += static_cast<double>(se.weight);
      }
    }

    std::vector<std::vector<std::size_t>> band_x_order(num_bands);
    for (std::size_t i = 0; i < m; ++i) {
      band_x_order[band_of[i]].push_back(i);
    }
    for (std::size_t b = 0; b < num_bands; ++b) {
      std::sort(band_x_order[b].begin(), band_x_order[b].end(),
                [&](std::size_t a, std::size_t c_idx) {
                  if (OrderedDoubleLess(cx[a], cx[c_idx])) return true;
                  if (OrderedDoubleLess(cx[c_idx], cx[a])) return false;
                  return comp[a] < comp[c_idx];
                });
    }

    auto detrend_and_standardize_band =
        [&](std::vector<double>* vec, const std::vector<std::size_t>& b_nodes) {
          const std::size_t bn = b_nodes.size();
          if (bn <= 1) {
            if (bn == 1) (*vec)[b_nodes[0]] = 0.0;
            return;
          }
          std::vector<double> xs(bn), ys(bn);
          double mean_v = 0.0;
          for (std::size_t k_idx = 0; k_idx < bn; ++k_idx) {
            const std::size_t u = b_nodes[k_idx];
            xs[k_idx] = cx[u];
            ys[k_idx] = (*vec)[u];
            mean_v += ys[k_idx];
          }
          mean_v /= static_cast<double>(bn);
          std::vector<double> b1, b2, res;
          const auto [has_b1, has_b2] =
              electrical_detail::BuildQuadraticOrthonormalBasis(xs, &b1, &b2);
          const double frac = electrical_detail::OrthogonalResidualFraction(
              ys, b1, b2, has_b1, has_b2, &res);
          std::vector<double> vc(bn);
          for (std::size_t k_idx = 0; k_idx < bn; ++k_idx) {
            vc[k_idx] = ys[k_idx] - mean_v;
          }
          const std::vector<double>& chosen = (frac > 1e-6) ? res : vc;
          double max_abs = 0.0;
          for (double v : chosen) max_abs = std::max(max_abs, std::abs(v));
          const double inv_max = (max_abs > 1e-9) ? (1.0 / max_abs) : 0.0;
          for (std::size_t k_idx = 0; k_idx < bn; ++k_idx) {
            (*vec)[b_nodes[k_idx]] =
                (inv_max > 0.0) ? (chosen[k_idx] * inv_max) : 0.0;
          }
        };

    // Intra-band vertical coordinate detrended of linear/quadratic cx modes.
    std::vector<double> eta(m, 0.0);
    if (!multi_tier) {
      eta = cy;
      detrend_and_standardize_band(&eta, band_x_order[0]);
    } else {
      eta = cy_free;
      for (std::size_t b = 0; b < num_bands; ++b) {
        detrend_and_standardize_band(&eta, band_x_order[b]);
      }
      std::vector<double> raw_pull(m, 0.0);
      for (std::size_t i = 0; i < m; ++i) {
        double has_up = 0.0;
        double has_dn = 0.0;
        for (const LocalEdge& le : comp_adj[i]) {
          if (band_of[le.v] < band_of[i]) has_up = 1.0;
          if (band_of[le.v] > band_of[i]) has_dn = 1.0;
        }
        raw_pull[i] = has_dn - has_up;
      }
      std::vector<double> c_pull(m, 0.0);
      for (std::size_t b = 0; b < num_bands; ++b) {
        const auto& b_nodes = band_x_order[b];
        if (b_nodes.empty()) continue;
        double mean_p = 0.0;
        for (std::size_t u : b_nodes) mean_p += raw_pull[u];
        mean_p /= static_cast<double>(b_nodes.size());
        for (std::size_t u : b_nodes) c_pull[u] = raw_pull[u] - mean_p;
      }
      for (std::size_t i = 0; i < m; ++i) {
        eta[i] = 0.55 * eta[i] + 0.85 * c_pull[i];
      }
      for (std::size_t b = 0; b < num_bands; ++b) {
        detrend_and_standardize_band(&eta, band_x_order[b]);
      }
      std::vector<double> next_eta = eta;
      for (int it = 0; it < 6; ++it) {
        for (std::size_t i = 0; i < m; ++i) {
          double acc = 0.0;
          double wsum = 0.0;
          for (const LocalEdge& le : comp_adj[i]) {
            const std::size_t j = le.v;
            const double w = static_cast<double>(le.w);
            if (band_of[j] == band_of[i] ||
                (std::abs(c_pull[i]) <= 0.15 && std::abs(c_pull[j]) <= 0.15)) {
              acc += w * eta[j];
              wsum += w;
            }
          }
          next_eta[i] =
              (wsum > 0.0)
                  ? (0.45 * eta[i] + 0.55 * (acc / wsum) + 0.40 * c_pull[i])
                  : (eta[i] + 0.40 * c_pull[i]);
        }
        eta = next_eta;
        for (std::size_t b = 0; b < num_bands; ++b) {
          detrend_and_standardize_band(&eta, band_x_order[b]);
        }
      }
    }

    auto build_grid_for_cols = [&](std::size_t cols) -> GridAssignment {
      GridAssignment ga;
      ga.row_of.assign(m, 0);
      ga.pos_in_row.assign(m, 0);
      for (std::size_t b = 0; b < num_bands; ++b) {
        const auto& x_nodes = band_x_order[b];
        const std::size_t M = x_nodes.size();
        if (M == 0) continue;
        const std::size_t R = std::max<std::size_t>(
            1u, (M + cols - 1u) / std::max<std::size_t>(1u, cols));
        const std::size_t C_b = (M + R - 1u) / R;
        const std::size_t base_b = M / C_b;
        const std::size_t rem_b = M % C_b;
        const std::size_t start_full = (C_b - rem_b) / 2u;

        std::vector<std::vector<std::size_t>> band_rows(R);
        std::size_t cur_pos = 0;
        for (std::size_t c = 0; c < C_b; ++c) {
          const std::size_t sz =
              base_b + ((c >= start_full && c < start_full + rem_b) ? 1u : 0u);
          std::vector<std::size_t> col_bucket(x_nodes.begin() + cur_pos,
                                              x_nodes.begin() + cur_pos + sz);
          cur_pos += sz;
          std::sort(col_bucket.begin(), col_bucket.end(),
                    [&](std::size_t a, std::size_t c_idx) {
                      if (OrderedDoubleLess(eta[a], eta[c_idx])) return true;
                      if (OrderedDoubleLess(eta[c_idx], eta[a])) return false;
                      return comp[a] < comp[c_idx];
                    });
          for (std::size_t r = 0; r < sz; ++r) {
            band_rows[r].push_back(col_bucket[r]);
          }
        }

        for (std::size_t r = 0; r < R; ++r) {
          if (band_rows[r].empty()) continue;
          const std::size_t r_idx = ga.rows.size();
          for (std::size_t t = 0; t < band_rows[r].size(); ++t) {
            ga.row_of[band_rows[r][t]] = r_idx;
            ga.pos_in_row[band_rows[r][t]] = t;
          }
          ga.rows.push_back(std::move(band_rows[r]));
          ga.row_band.push_back(b);
        }
      }

      // 3-pass global intra-band 2-opt after all bands populate
      // row_of/pos_in_row.
      if (!comp_edges.empty() && !ga.rows.empty()) {
        auto edge_pen = [&](double dr, double dc) -> double {
          double pen = dr + dc;
          if (dc > 1.5) {
            const double ex = dc - 1.0;
            pen += (dr > 0.5 ? 2.5 : 1.5) * ex * ex;
          }
          return pen;
        };
        auto col_x_at = [&](std::size_t row_idx, std::size_t pos) -> double {
          return static_cast<double>(pos) -
                 0.5 * static_cast<double>(ga.rows[row_idx].size() - 1u);
        };
        auto node_cost = [&](std::size_t node,
                             std::size_t other_skip) -> double {
          const std::size_t ru = ga.row_of[node];
          const double cu = col_x_at(ru, ga.pos_in_row[node]);
          double s = 0.0;
          for (const LocalEdge& le : comp_adj[node]) {
            if (le.v == other_skip) continue;
            const std::size_t rv = ga.row_of[le.v];
            const double cv = col_x_at(rv, ga.pos_in_row[le.v]);
            s += static_cast<double>(le.w) *
                 edge_pen(std::abs(static_cast<double>(ru) -
                                   static_cast<double>(rv)),
                          std::abs(cu - cv));
          }
          return s;
        };
        const std::size_t nr = ga.rows.size();
        for (int pass = 0; pass < 3; ++pass) {
          for (std::size_t r0 = 0; r0 + 1 < nr; ++r0) {
            const std::size_t r1 = r0 + 1;
            if (ga.row_band[r0] != ga.row_band[r1]) continue;
            const std::size_t s0 = ga.rows[r0].size();
            const std::size_t s1 = ga.rows[r1].size();
            for (std::size_t p0 = 0; p0 < s0; ++p0) {
              std::size_t p_center = 0;
              if (s0 > 1 && s1 > 1) {
                p_center = static_cast<std::size_t>(
                    std::llround(static_cast<double>(p0 * (s1 - 1u)) /
                                 static_cast<double>(s0 - 1u)));
              }
              const std::size_t p1_lo = (p_center >= 2u) ? (p_center - 2u) : 0u;
              const std::size_t p1_hi = std::min(s1 - 1u, p_center + 2u);
              for (std::size_t p1 = p1_lo; p1 <= p1_hi; ++p1) {
                const std::size_t u = ga.rows[r0][p0];
                const std::size_t v = ga.rows[r1][p1];
                const double before = node_cost(u, v) + node_cost(v, u);
                std::swap(ga.rows[r0][p0], ga.rows[r1][p1]);
                std::swap(ga.row_of[u], ga.row_of[v]);
                std::swap(ga.pos_in_row[u], ga.pos_in_row[v]);
                const double after = node_cost(u, v) + node_cost(v, u);
                if (after >= before - 1e-9) {
                  std::swap(ga.rows[r0][p0], ga.rows[r1][p1]);
                  std::swap(ga.row_of[u], ga.row_of[v]);
                  std::swap(ga.pos_in_row[u], ga.pos_in_row[v]);
                }
              }
            }
          }
          for (std::size_t r = 0; r < nr; ++r) {
            const std::size_t sr = ga.rows[r].size();
            for (std::size_t p = 0; p + 1 < sr; ++p) {
              const std::size_t u = ga.rows[r][p];
              const std::size_t v = ga.rows[r][p + 1u];
              const double before = node_cost(u, v) + node_cost(v, u);
              std::swap(ga.rows[r][p], ga.rows[r][p + 1u]);
              std::swap(ga.pos_in_row[u], ga.pos_in_row[v]);
              const double after = node_cost(u, v) + node_cost(v, u);
              if (after >= before - 1e-9) {
                std::swap(ga.rows[r][p], ga.rows[r][p + 1u]);
                std::swap(ga.pos_in_row[u], ga.pos_in_row[v]);
              }
            }
          }
          for (std::size_t r0 = nr; r0-- > 1;) {
            const std::size_t r_hi = r0;
            const std::size_t r_lo = r0 - 1;
            if (ga.row_band[r_lo] != ga.row_band[r_hi]) continue;
            const std::size_t s0 = ga.rows[r_lo].size();
            const std::size_t s1 = ga.rows[r_hi].size();
            for (std::size_t p0 = 0; p0 < s0; ++p0) {
              std::size_t p_center = 0;
              if (s0 > 1 && s1 > 1) {
                p_center = static_cast<std::size_t>(
                    std::llround(static_cast<double>(p0 * (s1 - 1u)) /
                                 static_cast<double>(s0 - 1u)));
              }
              const std::size_t p1_lo = (p_center >= 2u) ? (p_center - 2u) : 0u;
              const std::size_t p1_hi = std::min(s1 - 1u, p_center + 2u);
              for (std::size_t p1 = p1_lo; p1 <= p1_hi; ++p1) {
                const std::size_t u = ga.rows[r_lo][p0];
                const std::size_t v = ga.rows[r_hi][p1];
                const double before = node_cost(u, v) + node_cost(v, u);
                std::swap(ga.rows[r_lo][p0], ga.rows[r_hi][p1]);
                std::swap(ga.row_of[u], ga.row_of[v]);
                std::swap(ga.pos_in_row[u], ga.pos_in_row[v]);
                const double after = node_cost(u, v) + node_cost(v, u);
                if (after >= before - 1e-9) {
                  std::swap(ga.rows[r_lo][p0], ga.rows[r_hi][p1]);
                  std::swap(ga.row_of[u], ga.row_of[v]);
                  std::swap(ga.pos_in_row[u], ga.pos_in_row[v]);
                }
              }
            }
          }
        }
      }
      return ga;
    };

    // Edge-span-aware selection of column count C within balanced aspect
    // bounds.
    const double slot_pitch_x = slot_w + col_gap;
    const double pitch_y = avg_h + row_gap;
    const std::size_t c_area = std::clamp<std::size_t>(
        static_cast<std::size_t>(
            std::llround(target_W / std::max(1.0, slot_pitch_x))),
        1u, m);
    const std::size_t c_lo = std::max<std::size_t>(1u, c_area / 2u);
    const std::size_t c_hi =
        std::min<std::size_t>(m, std::max<std::size_t>(c_area * 2u + 4u, 4u));
    const std::size_t c_step =
        (c_hi - c_lo > 36u) ? ((c_hi - c_lo) / 36u + 1u) : 1u;

    GridAssignment best_ga;
    bool has_aspect_ok = false;
    double best_score = std::numeric_limits<double>::infinity();
    std::size_t best_eff_cols = c_area;

    auto try_cols = [&](std::size_t cand_c) {
      GridAssignment ga = build_grid_for_cols(cand_c);
      std::size_t max_row_len = 1;
      for (const auto& r : ga.rows) {
        max_row_len = std::max(max_row_len, r.size());
      }
      const double est_W =
          static_cast<double>(max_row_len) * slot_pitch_x - col_gap;
      const double est_H =
          static_cast<double>(ga.rows.size()) * pitch_y - row_gap +
          (num_bands > 1
               ? static_cast<double>(num_bands - 1u) * (tier_gap - row_gap)
               : 0.0);
      const double est_aspect = est_W / std::max(1.0, est_H);
      const bool aspect_ok = (est_aspect >= 0.55 && est_aspect <= 2.05);

      std::vector<double> col_coord(m, 0.0);
      for (std::size_t r = 0; r < ga.rows.size(); ++r) {
        const double half = 0.5 * static_cast<double>(ga.rows[r].size() - 1u);
        for (std::size_t t = 0; t < ga.rows[r].size(); ++t) {
          col_coord[ga.rows[r][t]] = static_cast<double>(t) - half;
        }
      }
      double e_cost = 0.0;
      for (const LocalEdge& ce : comp_edges) {
        const double dr = std::abs(static_cast<double>(ga.row_of[ce.u]) -
                                   static_cast<double>(ga.row_of[ce.v]));
        const double dc = std::abs(col_coord[ce.u] - col_coord[ce.v]);
        double pen = dr + dc;
        if (dc > 1.5) {
          const double ex = dc - 1.0;
          pen += (dr > 0.5 ? 2.5 : 1.5) * ex * ex;
        }
        e_cost += static_cast<double>(ce.w) * pen;
      }
      const double aspect_pen =
          0.08 * std::max(1.0, total_edge_weight) *
          std::abs(std::log(std::max(0.1, est_aspect) / target_ratio));
      const double score = e_cost + aspect_pen;

      if (aspect_ok && !has_aspect_ok) {
        has_aspect_ok = true;
        best_score = score;
        best_eff_cols = max_row_len;
        best_ga = std::move(ga);
      } else if ((aspect_ok == has_aspect_ok) &&
                 (score < best_score - 1e-6 ||
                  (std::abs(score - best_score) <= 1e-6 &&
                   max_row_len < best_eff_cols))) {
        best_score = score;
        best_eff_cols = max_row_len;
        best_ga = std::move(ga);
      }
    };

    for (std::size_t c = c_lo; c <= c_hi; c += c_step) {
      try_cols(c);
    }
    if (c_step > 1u && c_area >= c_lo && c_area <= c_hi) {
      try_cols(c_area);
    }
    if (best_ga.rows.empty()) {
      best_ga = build_grid_for_cols(c_area);
      best_eff_cols = 1;
      for (const auto& r : best_ga.rows) {
        best_eff_cols = std::max(best_eff_cols, r.size());
      }
    }

    auto& all_rows = best_ga.rows;
    auto& row_band = best_ga.row_band;
    auto& row_of = best_ga.row_of;
    auto& pos_in_row = best_ga.pos_in_row;
    const std::size_t n_rows = all_rows.size();
    const std::size_t C = std::max<std::size_t>(1u, best_eff_cols);
    const double comp_W =
        std::max(avg_w + col_gap,
                 static_cast<double>(C) * slot_w +
                     static_cast<double>(C > 0 ? C - 1u : 0u) * col_gap);

    // Rescale cx into the selected C-column coordinate frame.
    {
      double f_min_x = cx[0], f_max_x = cx[0];
      for (std::size_t i = 1; i < m; ++i) {
        f_min_x = std::min(f_min_x, cx[i]);
        f_max_x = std::max(f_max_x, cx[i]);
      }
      const double lat_span =
          (C > 1u) ? (static_cast<double>(C - 1u) * slot_pitch_x) : 0.0;
      const double f_mid = 0.5 * (f_min_x + f_max_x);
      if (lat_span > 0.0 && f_max_x - f_min_x > 1e-6) {
        const double sc = lat_span / (f_max_x - f_min_x);
        for (double& vx : cx) vx = (vx - f_mid) * sc;
      } else {
        for (double& vx : cx) vx = 0.0;
      }
    }

    // 2-pass cross-row alignment: discrete column lattice for uniform nodes,
    // or width-guarded 1D-VPSC fallback when heterogeneous giant nodes exist.
    std::vector<double> placed_x = cx;
    double eff_col_gap = col_gap;
    if (max_sw <= 1.6 * avg_w) {
      std::vector<double> col_center(C, 0.0);
      for (std::size_t c = 0; c < C; ++c) {
        col_center[c] =
            (static_cast<double>(c) - 0.5 * static_cast<double>(C - 1u)) *
            slot_pitch_x;
      }
      for (std::size_t r_idx = 0; r_idx < n_rows; ++r_idx) {
        const auto& r_vec = all_rows[r_idx];
        const std::size_t k = r_vec.size();
        const std::size_t off = (C >= k) ? ((C - k) / 2u) : 0u;
        for (std::size_t t = 0; t < k; ++t) {
          const std::size_t col_idx = std::min(C - 1u, t + off);
          placed_x[r_vec[t]] = col_center[col_idx];
        }
      }
      const std::size_t max_col_step = std::max<std::size_t>(
          1u,
          static_cast<std::size_t>(std::floor(0.25 * static_cast<double>(C))) +
              1u);
      auto align_row_lattice = [&](std::size_t r_idx) {
        auto& r_vec = all_rows[r_idx];
        const std::size_t k = r_vec.size();
        if (k == 0) return;
        if (k >= C) {
          for (std::size_t t = 0; t < k; ++t) {
            placed_x[r_vec[t]] = col_center[std::min(C - 1u, t)];
          }
          return;
        }
        std::vector<std::pair<double, std::size_t>> keyed;
        keyed.reserve(k);
        for (std::size_t li : r_vec) {
          double sum_nb = 0.0;
          std::size_t cnt_nb = 0;
          for (std::size_t gv : super_adj[comp[li]]) {
            const std::size_t lj = static_cast<std::size_t>(local_idx[gv]);
            if (row_of[lj] != r_idx) {
              sum_nb += placed_x[lj];
              ++cnt_nb;
            }
          }
          const double tx = (cnt_nb > 0)
                                ? (0.30 * cx[li] + 0.70 * (sum_nb / cnt_nb))
                                : cx[li];
          keyed.emplace_back(tx, li);
        }
        std::sort(keyed.begin(), keyed.end(),
                  [&](const std::pair<double, std::size_t>& a,
                      const std::pair<double, std::size_t>& b) {
                    if (OrderedDoubleLess(a.first, b.first)) return true;
                    if (OrderedDoubleLess(b.first, a.first)) return false;
                    return comp[a.second] < comp[b.second];
                  });
        for (std::size_t t = 0; t < k; ++t) {
          r_vec[t] = keyed[t].second;
          pos_in_row[r_vec[t]] = t;
        }
        if (k == 1) {
          placed_x[r_vec[0]] =
              std::clamp(keyed[0].first, col_center.front(), col_center.back());
          return;
        }
        // Bounded-step monotonic DP to assign k < C items cleanly onto C slots.
        constexpr double kInf = 1e30;
        std::vector<double> dp(k * C, kInf);
        std::vector<int> parent(k * C, -1);
        for (std::size_t c = 0; c <= C - k; ++c) {
          dp[c] = std::abs(col_center[c] - keyed[0].first);
        }
        for (std::size_t t = 1; t < k; ++t) {
          const std::size_t c_hi = C - (k - t);
          for (std::size_t c = t; c <= c_hi; ++c) {
            const std::size_t prev_lo = (c > max_col_step)
                                            ? std::max(t - 1u, c - max_col_step)
                                            : (t - 1u);
            double best_prev = kInf;
            int best_p = -1;
            for (std::size_t pc = prev_lo; pc < c; ++pc) {
              const double cand = dp[(t - 1u) * C + pc];
              if (cand < best_prev) {
                best_prev = cand;
                best_p = static_cast<int>(pc);
              }
            }
            if (best_p >= 0) {
              dp[t * C + c] =
                  best_prev + std::abs(col_center[c] - keyed[t].first);
              parent[t * C + c] = best_p;
            }
          }
        }
        std::size_t cur_c = k - 1u;
        double best_end = kInf;
        for (std::size_t c = k - 1u; c < C; ++c) {
          if (dp[(k - 1u) * C + c] < best_end) {
            best_end = dp[(k - 1u) * C + c];
            cur_c = c;
          }
        }
        std::vector<std::size_t> chosen(k, 0);
        for (std::size_t t = k; t-- > 0;) {
          chosen[t] = cur_c;
          if (t > 0) {
            const int p = parent[t * C + cur_c];
            cur_c = (p >= 0) ? static_cast<std::size_t>(p) : (t - 1u);
          }
        }
        for (std::size_t t = 0; t < k; ++t) {
          placed_x[r_vec[t]] = col_center[chosen[t]];
        }
      };
      for (int pass = 0; pass < 2; ++pass) {
        for (std::size_t r = 0; r < n_rows; ++r) align_row_lattice(r);
        for (std::size_t r = n_rows; r-- > 0;) align_row_lattice(r);
      }

      // Adaptive vertical column spacing when multi-row vertical trunks bundle.
      if (n_rows >= 3 && C >= 2) {
        std::vector<std::vector<int>> col_delta(C, std::vector<int>(n_rows, 0));
        for (const LocalEdge& ce : comp_edges) {
          const std::size_t ru = row_of[ce.u];
          const std::size_t rv = row_of[ce.v];
          const std::size_t r_lo = std::min(ru, rv);
          const std::size_t r_hi = std::max(ru, rv);
          if (r_hi - r_lo >= 2u &&
              std::abs(placed_x[ce.u] - placed_x[ce.v]) <= 0.6 * slot_pitch_x) {
            const double mid_px = 0.5 * (placed_x[ce.u] + placed_x[ce.v]);
            const double raw_col = mid_px / std::max(1.0, slot_pitch_x) +
                                   0.5 * static_cast<double>(C - 1u);
            const std::size_t c_idx = static_cast<std::size_t>(
                std::clamp<long long>(std::llround(raw_col), 0LL,
                                      static_cast<long long>(C - 1u)));
            col_delta[c_idx][r_lo] += static_cast<int>(ce.w);
            col_delta[c_idx][r_hi] -= static_cast<int>(ce.w);
          }
        }
        int max_v_cut = 0;
        for (std::size_t c = 0; c < C; ++c) {
          int cur_v = 0;
          for (std::size_t r = 0; r < n_rows; ++r) {
            cur_v += col_delta[c][r];
            max_v_cut = std::max(max_v_cut, cur_v);
          }
        }
        if (max_v_cut > 2) {
          eff_col_gap = SnapCoord(
              std::min(160.0,
                       col_gap + static_cast<double>(max_v_cut - 2) * 14.0),
              grid);
          const double x_expand =
              (slot_w + eff_col_gap) / std::max(1.0, slot_pitch_x);
          for (double& x_val : placed_x) x_val *= x_expand;
        }
      }
    } else {
      auto align_row_vpsc = [&](std::size_t r_idx) {
        auto& r_vec = all_rows[r_idx];
        std::vector<std::pair<double, std::size_t>> keyed;
        keyed.reserve(r_vec.size());
        for (std::size_t li : r_vec) {
          double sum_nb = 0.0;
          std::size_t cnt_nb = 0;
          for (std::size_t gv : super_adj[comp[li]]) {
            const std::size_t lj = static_cast<std::size_t>(local_idx[gv]);
            if (row_of[lj] != r_idx) {
              sum_nb += placed_x[lj];
              ++cnt_nb;
            }
          }
          const double tx = (cnt_nb > 0)
                                ? (0.35 * cx[li] + 0.65 * (sum_nb / cnt_nb))
                                : cx[li];
          keyed.emplace_back(tx, li);
        }
        std::sort(keyed.begin(), keyed.end(),
                  [&](const std::pair<double, std::size_t>& a,
                      const std::pair<double, std::size_t>& b) {
                    if (OrderedDoubleLess(a.first, b.first)) return true;
                    if (OrderedDoubleLess(b.first, a.first)) return false;
                    return comp[a.second] < comp[b.second];
                  });
        std::vector<double> tx_vec(keyed.size()), w_vec(keyed.size());
        for (std::size_t t = 0; t < keyed.size(); ++t) {
          r_vec[t] = keyed[t].second;
          pos_in_row[r_vec[t]] = t;
          tx_vec[t] = keyed[t].first;
          w_vec[t] = std::max(sw[comp[keyed[t].second]], slot_w);
        }
        std::vector<double> sol_x =
            electrical_detail::Solve1DVpsc(tx_vec, w_vec, col_gap);

        if (r_vec.size() >= 2) {
          for (int shrink = 0; shrink < 3; ++shrink) {
            double max_adj_gap = 0.0;
            for (std::size_t t = 0; t + 1 < sol_x.size(); ++t) {
              const double gl = sol_x[t] + 0.5 * sw[comp[r_vec[t]]];
              const double gr = sol_x[t + 1] - 0.5 * sw[comp[r_vec[t + 1]]];
              max_adj_gap = std::max(max_adj_gap, gr - gl);
            }
            if (max_adj_gap <= 0.30 * comp_W) break;
            double tx_mean = 0.0;
            for (double v : tx_vec) tx_mean += v;
            tx_mean /= static_cast<double>(tx_vec.size());
            for (double& v : tx_vec) v = 0.5 * (v + tx_mean);
            sol_x = electrical_detail::Solve1DVpsc(tx_vec, w_vec, col_gap);
          }
        }
        if (!sol_x.empty()) {
          const double comp_half_W = 0.5 * comp_W;
          const double row_l = sol_x.front() - 0.5 * w_vec.front();
          const double row_r = sol_x.back() + 0.5 * w_vec.back();
          double shift = 0.0;
          if (row_r - row_l >= 2.0 * comp_half_W - 1e-6) {
            shift = -0.5 * (row_l + row_r);
          } else if (row_l < -comp_half_W) {
            shift = -comp_half_W - row_l;
          } else if (row_r > comp_half_W) {
            shift = comp_half_W - row_r;
          }
          if (std::abs(shift) > 1e-6) {
            for (double& x_val : sol_x) x_val += shift;
          }
        }
        for (std::size_t t = 0; t < r_vec.size(); ++t) {
          placed_x[r_vec[t]] = sol_x[t];
        }
      };
      for (int pass = 0; pass < 2; ++pass) {
        for (std::size_t r = 0; r < n_rows; ++r) align_row_vpsc(r);
        for (std::size_t r = n_rows; r-- > 0;) align_row_vpsc(r);
      }
    }

    // Channel-density adaptive corridor spacing via 1D interval sweep.
    std::vector<double> base_step_y(n_rows > 0 ? n_rows - 1u : 0u, row_gap);
    std::vector<double> step_y(n_rows > 0 ? n_rows - 1u : 0u, row_gap);
    if (n_rows >= 2) {
      struct CorrInterval {
        double lo = 0.0;
        double hi = 0.0;
        int w = 1;
      };
      std::vector<std::vector<CorrInterval>> corr_ivs(n_rows - 1u);
      for (const LocalEdge& ce : comp_edges) {
        const std::size_t ru = row_of[ce.u];
        const std::size_t rv = row_of[ce.v];
        const double xu = placed_x[ce.u];
        const double xv = placed_x[ce.v];
        if (ru == rv) {
          const std::size_t pu = pos_in_row[ce.u];
          const std::size_t pv = pos_in_row[ce.v];
          if ((pu > pv ? pu - pv : pv - pu) >= 2u) {
            const std::size_t rc = std::min(ru, n_rows - 2u);
            corr_ivs[rc].push_back(
                {std::min(xu, xv), std::max(xu, xv), static_cast<int>(ce.w)});
          }
        } else if (std::abs(xu - xv) > 20.0) {
          const std::size_t r_lo = std::min(ru, rv);
          const std::size_t r_hi = std::max(ru, rv);
          std::size_t rc = (r_lo + r_hi - 1u) / 2u;
          if (row_band[r_lo] != row_band[r_hi]) {
            const double mid_r = 0.5 * static_cast<double>(r_lo + r_hi - 1u);
            double best_dist = std::numeric_limits<double>::infinity();
            for (std::size_t r = r_lo; r < r_hi; ++r) {
              if (row_band[r] != row_band[r + 1u]) {
                const double d = std::abs(static_cast<double>(r) - mid_r);
                if (d < best_dist) {
                  best_dist = d;
                  rc = r;
                }
              }
            }
          }
          corr_ivs[rc].push_back(
              {std::min(xu, xv), std::max(xu, xv), static_cast<int>(ce.w)});
        }
      }

      std::vector<double> row_max_h_vec(n_rows, 0.0);
      double est_min_l = std::numeric_limits<double>::max();
      double est_max_r = std::numeric_limits<double>::lowest();
      for (std::size_t r = 0; r < n_rows; ++r) {
        for (std::size_t li : all_rows[r]) {
          row_max_h_vec[r] = std::max(row_max_h_vec[r], sh[comp[li]]);
          est_min_l = std::min(est_min_l, placed_x[li] - 0.5 * sw[comp[li]]);
          est_max_r = std::max(est_max_r, placed_x[li] + 0.5 * sw[comp[li]]);
        }
      }
      const double est_comp_w = std::max(1.0, est_max_r - est_min_l);

      double base_total_h = 0.0;
      double cand_total_h = 0.0;
      for (std::size_t r = 0; r < n_rows; ++r) {
        base_total_h += row_max_h_vec[r];
        cand_total_h += row_max_h_vec[r];
      }
      for (std::size_t r = 0; r + 1 < n_rows; ++r) {
        const double bstep =
            (row_band[r + 1] != row_band[r]) ? tier_gap : row_gap;
        base_step_y[r] = bstep;
        struct CutEv {
          double x = 0.0;
          int delta = 0;
        };
        std::vector<CutEv> evs;
        evs.reserve(corr_ivs[r].size() * 2u);
        for (const CorrInterval& iv : corr_ivs[r]) {
          if (iv.hi > iv.lo + 1e-6) {
            evs.push_back({iv.lo, iv.w});
            evs.push_back({iv.hi, -iv.w});
          }
        }
        std::sort(evs.begin(), evs.end(), [](const CutEv& a, const CutEv& b) {
          if (OrderedDoubleLess(a.x, b.x)) return true;
          if (OrderedDoubleLess(b.x, a.x)) return false;
          return a.delta < b.delta;
        });
        int cur_cut = 0;
        int max_cut = 0;
        for (const CutEv& ev : evs) {
          cur_cut += ev.delta;
          max_cut = std::max(max_cut, cur_cut);
        }
        double cstep = bstep;
        if (max_cut > 2) {
          cstep =
              std::min(240.0, bstep + static_cast<double>(max_cut - 2) * 14.0);
        }
        step_y[r] = cstep;
        base_total_h += bstep;
        cand_total_h += cstep;
      }
      if (est_comp_w / std::max(1.0, cand_total_h) < 0.55) {
        const double max_h = est_comp_w / 0.55;
        const double extra_need = std::max(0.0, cand_total_h - base_total_h);
        const double extra_avail = std::max(0.0, max_h - base_total_h);
        const double scale =
            (extra_need > 1e-6) ? std::min(1.0, extra_avail / extra_need) : 1.0;
        for (std::size_t r = 0; r + 1 < n_rows; ++r) {
          step_y[r] = base_step_y[r] + scale * (step_y[r] - base_step_y[r]);
        }
      }
      for (std::size_t r = 0; r + 1 < n_rows; ++r) {
        step_y[r] = SnapCoord(step_y[r], grid);
      }
    }

    // Stack rows top-to-bottom with grid snapping and strict >= eff_col_gap.
    double cur_y = 0.0;
    Rect cb{std::numeric_limits<double>::max(),
            std::numeric_limits<double>::max(),
            std::numeric_limits<double>::lowest(),
            std::numeric_limits<double>::lowest()};
    for (std::size_t r = 0; r < n_rows; ++r) {
      const auto& r_vec = all_rows[r];
      double max_h = 0.0;
      for (std::size_t li : r_vec) max_h = std::max(max_h, sh[comp[li]]);
      const double row_t = SnapCoord(cur_y, grid);
      const double row_cy = row_t + 0.5 * max_h;
      double prev_r = -std::numeric_limits<double>::infinity();
      for (std::size_t t = 0; t < r_vec.size(); ++t) {
        const std::size_t li = r_vec[t];
        const std::size_t g = comp[li];
        double l = SnapCoord(placed_x[li] - 0.5 * sw[g], grid);
        if (t > 0 && l < prev_r + eff_col_gap - 1e-6) {
          const double req = prev_r + eff_col_gap;
          if (grid > 0.0 && std::isfinite(grid)) {
            l = std::ceil(req / grid - 1e-9) * grid;
          } else {
            l = req;
          }
        }
        const double top = SnapCoord(row_cy - 0.5 * sh[g], grid);
        const Rect rr{l, top, l + sw[g], top + sh[g]};
        cbox.rects[li] = rr;
        prev_r = rr.r;
        cb.l = std::min(cb.l, rr.l);
        cb.t = std::min(cb.t, rr.t);
        cb.r = std::max(cb.r, rr.r);
        cb.b = std::max(cb.b, rr.b);
      }
      if (r + 1 < n_rows) {
        cur_y = SnapCoord(row_t + max_h + step_y[r], grid);
      }
    }
    cbox.bbox = cb;
    for (std::size_t i = 0; i < m; ++i) local_idx[comp[i]] = -1;
    laid_comps.push_back(std::move(cbox));
  }

  // Pack all connected components via 2D shelf packing.
  double total_comp_area = 0.0;
  for (const auto& cb : laid_comps) {
    total_comp_area += ((cb.bbox.r - cb.bbox.l) + tier_gap) *
                       ((cb.bbox.b - cb.bbox.t) + tier_gap);
  }
  const double shelf_max_w =
      std::max(400.0, std::sqrt(std::max(1.0, total_comp_area) * target_ratio));
  std::vector<electrical_detail::ShelfBox2D> shelf_boxes;
  shelf_boxes.reserve(laid_comps.size());
  for (std::size_t ci = 0; ci < laid_comps.size(); ++ci) {
    const Rect& b = laid_comps[ci].bbox;
    shelf_boxes.push_back({ci, b.r - b.l, b.b - b.t});
  }
  std::vector<electrical_detail::ShelfPlacement2D> shelf_placements;
  electrical_detail::PackComponentBoxes2DShelf(
      shelf_boxes, shelf_max_w, tier_gap, grid, /*wrap_before_place=*/true,
      &shelf_placements);
  for (const auto& sp : shelf_placements) {
    const auto& cb = laid_comps[sp.index];
    const double dx = SnapCoord(sp.x - cb.bbox.l, grid);
    const double dy = SnapCoord(sp.y - cb.bbox.t, grid);
    for (std::size_t i = 0; i < cb.members.size(); ++i) {
      const std::size_t g = cb.members[i];
      const Rect& r = cb.rects[i];
      super_placed[g] = {static_cast<Id>(g + 1),
                         {r.l + dx, r.t + dy, r.r + dx, r.b + dy}};
    }
  }
  return super_placed;
}

// Mode 3 (Provincial Grid): partitions large busbar networks into substation
// clusters, embeds the inter-cluster super-graph, then runs local SLD layout.
bool LayoutProvincialGridMode3(
    const std::vector<Id>& movable_ids,
    const std::unordered_set<Id>& busbar_set,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::unordered_map<Id, std::vector<IncidentEdge>>& adj,
    const LayoutConfig& cfg, const std::vector<Rect>& locked_rects,
    Rect orig_bbox, bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out,
    std::unordered_map<Id, Rect>* final_rects_out,
    std::unordered_map<Id, Block>* working_blocks_out,
    LayoutResult* result_out) {
  (void)conns;
  (void)edge_hints;
  if (movable_ids.empty() || busbar_set.empty()) {
    return false;
  }

  auto get_hint = [&](Id bid) -> BlockLayoutHint {
    const auto it = hints.find(bid);
    return (it != hints.end()) ? it->second : BlockLayoutHint{};
  };
  auto voltage_bucket = [&](Id bid) -> long long {
    const double kv = get_hint(bid).voltage_level_kv;
    if (!std::isfinite(kv) || kv <= 0.0) return 0;
    const double clamped_kv = std::min(kv, 1e12);
    return static_cast<long long>(std::llround(clamped_kv * 10.0));
  };
  auto is_busbar = [&](Id bid) -> bool { return busbar_set.count(bid) != 0; };
  auto is_radial_leaf_role = [&](Id bid) -> bool {
    const ElectricalRole r = get_hint(bid).electrical_role;
    return r == ElectricalRole::kSource || r == ElectricalRole::kLoad ||
           r == ElectricalRole::kFaultBranch || r == ElectricalRole::kGroundRef;
  };
  auto degree_of = [&](Id bid) -> std::size_t {
    const auto it = adj.find(bid);
    return (it != adj.end()) ? it->second.size() : 0;
  };

  const double grid = (cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap))
                          ? cfg.grid_snap
                          : 5.0;
  const double obs_buf = std::max(0.0, FiniteOr(cfg.obstacle_buffer, 8.0));

  constexpr std::size_t kTargetClusterNodes = 32;
  constexpr std::size_t kMaxClusterNodes = 40;
  const std::size_t kMaxClusterBuses = std::max<std::size_t>(
      1, std::min<std::size_t>(cfg.sld_exact_grid_max_buses, 12));

  // L1 Multi-Level Coarsening.
  std::vector<std::vector<Id>> clusters;
  std::vector<Id> cluster_group_id;
  std::unordered_map<Id, std::size_t> node_to_cluster;
  node_to_cluster.reserve(movable_ids.size());

  std::unordered_map<Id, std::vector<Id>> group_members;
  std::vector<Id> ungrouped_ids;
  ungrouped_ids.reserve(movable_ids.size());

  for (Id bid : movable_ids) {
    const BlockLayoutHint h = get_hint(bid);
    if (h.substation_group_id != 0) {
      group_members[h.substation_group_id].push_back(bid);
    } else {
      ungrouped_ids.push_back(bid);
    }
  }

  std::vector<Id> sorted_groups;
  sorted_groups.reserve(group_members.size());
  for (const auto& kv : group_members) sorted_groups.push_back(kv.first);
  std::sort(sorted_groups.begin(), sorted_groups.end());

  auto emit_cluster = [&](std::vector<Id>&& c_nodes, Id gid) {
    if (c_nodes.empty()) return;
    std::sort(c_nodes.begin(), c_nodes.end());
    c_nodes.erase(std::unique(c_nodes.begin(), c_nodes.end()), c_nodes.end());
    const std::size_t cid = clusters.size();
    for (Id bid : c_nodes) node_to_cluster[bid] = cid;
    clusters.push_back(std::move(c_nodes));
    cluster_group_id.push_back(gid);
  };

  for (Id gid : sorted_groups) {
    std::vector<Id>& gnodes = group_members[gid];
    std::sort(gnodes.begin(), gnodes.end());
    std::size_t g_buses = 0;
    for (Id bid : gnodes) {
      if (is_busbar(bid)) ++g_buses;
    }
    if (gnodes.size() <= kMaxClusterNodes && g_buses <= kMaxClusterBuses) {
      emit_cluster(std::move(gnodes), gid);
      continue;
    }
    std::unordered_set<Id> gset(gnodes.begin(), gnodes.end());
    std::unordered_set<Id> gvis;
    gvis.reserve(gnodes.size());
    for (Id seed : gnodes) {
      if (gvis.count(seed)) continue;
      std::vector<Id> chunk;
      std::size_t chunk_buses = 0;
      std::queue<Id> q;
      std::unordered_set<Id> in_queue;
      q.push(seed);
      in_queue.insert(seed);
      while (!q.empty()) {
        const Id u = q.front();
        q.pop();
        if (gvis.count(u)) continue;
        const std::size_t add_bus = is_busbar(u) ? 1 : 0;
        if (!chunk.empty() && (chunk.size() >= kTargetClusterNodes ||
                               chunk_buses + add_bus > kMaxClusterBuses)) {
          break;
        }
        gvis.insert(u);
        chunk.push_back(u);
        chunk_buses += add_bus;
        if (const auto ait = adj.find(u); ait != adj.end()) {
          std::vector<Id> nbrs;
          nbrs.reserve(ait->second.size());
          for (const IncidentEdge& ie : ait->second) {
            if (gset.count(ie.peer) && !gvis.count(ie.peer) &&
                !in_queue.count(ie.peer)) {
              nbrs.push_back(ie.peer);
            }
          }
          std::sort(nbrs.begin(), nbrs.end());
          for (Id v : nbrs) {
            if (in_queue.insert(v).second) q.push(v);
          }
        }
      }
      emit_cluster(std::move(chunk), gid);
    }
  }

  if (!ungrouped_ids.empty()) {
    std::unordered_set<Id> ungrouped_set(ungrouped_ids.begin(),
                                         ungrouped_ids.end());
    std::sort(ungrouped_ids.begin(), ungrouped_ids.end(), [&](Id a, Id b) {
      const int ba = is_busbar(a) ? 1 : 0;
      const int bb = is_busbar(b) ? 1 : 0;
      if (ba != bb) return ba > bb;
      const long long va = voltage_bucket(a);
      const long long vb = voltage_bucket(b);
      if (va != vb) return va > vb;
      const std::size_t da = degree_of(a);
      const std::size_t db = degree_of(b);
      if (da != db) return da > db;
      return a < b;
    });

    std::unordered_set<Id> assigned;
    assigned.reserve(ungrouped_ids.size());

    struct FrontierCand {
      int score = 0;
      std::size_t deg = 0;
      Id bid = 0;
      bool operator<(const FrontierCand& o) const {
        if (score != o.score) return score < o.score;
        if (deg != o.deg) return deg > o.deg;
        return bid > o.bid;
      }
    };

    for (Id seed : ungrouped_ids) {
      if (assigned.count(seed)) continue;
      std::vector<Id> chunk;
      std::size_t chunk_buses = 0;
      const long long seed_v = voltage_bucket(seed);

      assigned.insert(seed);
      chunk.push_back(seed);
      if (is_busbar(seed)) ++chunk_buses;

      std::priority_queue<FrontierCand> pq;
      auto push_neighbors = [&](Id u) {
        const auto ait = adj.find(u);
        if (ait == adj.end()) return;
        const long long u_v = voltage_bucket(u);
        const bool u_tline =
            (get_hint(u).electrical_role == ElectricalRole::kTransmissionLine);
        for (const IncidentEdge& ie : ait->second) {
          const Id v = ie.peer;
          if (!ungrouped_set.count(v) || assigned.count(v)) continue;
          const long long v_v = voltage_bucket(v);
          const bool v_tline = (get_hint(v).electrical_role ==
                                ElectricalRole::kTransmissionLine);
          const bool same_non_zero_v =
              (v_v > 0 && (v_v == u_v || v_v == seed_v));
          int score = 1;
          if (same_non_zero_v && !u_tline && !v_tline)
            score = 4;
          else if (is_radial_leaf_role(v) && degree_of(v) <= 2)
            score = 3;
          else if (same_non_zero_v)
            score = 2;
          pq.push({score, degree_of(v), v});
        }
      };
      push_neighbors(seed);

      while (!pq.empty()) {
        const FrontierCand top = pq.top();
        pq.pop();
        if (assigned.count(top.bid)) continue;
        const std::size_t add_bus = is_busbar(top.bid) ? 1 : 0;
        const bool is_leaf =
            (degree_of(top.bid) <= 2 && !is_busbar(top.bid) && top.score >= 3);
        if (chunk.size() >= kMaxClusterNodes) break;
        if (chunk.size() >= kTargetClusterNodes && !is_leaf) continue;
        if (chunk_buses + add_bus > kMaxClusterBuses) continue;
        assigned.insert(top.bid);
        chunk.push_back(top.bid);
        chunk_buses += add_bus;
        push_neighbors(top.bid);
      }

      emit_cluster(std::move(chunk), 0);
    }
  }

  // Merge tiny orphan non-busbar clusters strictly within same
  // substation_group_id.
  {
    std::vector<std::size_t> cluster_bus_counts(clusters.size(), 0);
    std::vector<bool> cluster_dead(clusters.size(), false);
    for (std::size_t ci = 0; ci < clusters.size(); ++ci) {
      std::size_t bc = 0;
      for (Id bid : clusters[ci]) {
        if (is_busbar(bid)) ++bc;
      }
      cluster_bus_counts[ci] = bc;
    }

    for (std::size_t ci = 0; ci < clusters.size(); ++ci) {
      if (cluster_dead[ci] || cluster_bus_counts[ci] > 0 ||
          clusters[ci].size() > 2) {
        continue;
      }
      std::size_t best_target = clusters.size();
      int best_aff = -1;
      for (Id u : clusters[ci]) {
        const long long u_v = voltage_bucket(u);
        const auto ait = adj.find(u);
        if (ait == adj.end()) continue;
        for (const IncidentEdge& ie : ait->second) {
          const auto nit = node_to_cluster.find(ie.peer);
          if (nit == node_to_cluster.end()) continue;
          const std::size_t cj = nit->second;
          if (cj == ci || cluster_dead[cj]) continue;
          if (cluster_group_id[cj] != cluster_group_id[ci]) continue;
          if (clusters[cj].size() + clusters[ci].size() > kMaxClusterNodes)
            continue;
          int aff = (voltage_bucket(ie.peer) == u_v && u_v > 0) ? 2 : 1;
          if (get_hint(u).electrical_role !=
              ElectricalRole::kTransmissionLine) {
            aff += 1;
          }
          if (aff > best_aff || (aff == best_aff && cj < best_target)) {
            best_aff = aff;
            best_target = cj;
          }
        }
      }
      if (best_target < clusters.size()) {
        for (Id u : clusters[ci]) {
          node_to_cluster[u] = best_target;
          clusters[best_target].push_back(u);
        }
        clusters[ci].clear();
        cluster_dead[ci] = true;
      }
    }

    std::vector<std::vector<Id>> compacted;
    std::vector<Id> compacted_groups;
    compacted.reserve(clusters.size());
    compacted_groups.reserve(clusters.size());
    for (std::size_t ci = 0; ci < clusters.size(); ++ci) {
      if (!clusters[ci].empty()) {
        std::sort(clusters[ci].begin(), clusters[ci].end());
        compacted.push_back(std::move(clusters[ci]));
        compacted_groups.push_back(cluster_group_id[ci]);
      }
    }
    clusters = std::move(compacted);
    cluster_group_id = std::move(compacted_groups);
    node_to_cluster.clear();
    for (std::size_t ci = 0; ci < clusters.size(); ++ci) {
      for (Id bid : clusters[ci]) node_to_cluster[bid] = ci;
    }
  }

  std::unordered_map<Id, std::size_t> cross_deg;
  cross_deg.reserve(movable_ids.size());
  for (Id bid : movable_ids) {
    const std::size_t ci = node_to_cluster.at(bid);
    std::size_t cd = 0;
    if (const auto ait = adj.find(bid); ait != adj.end()) {
      for (const IncidentEdge& ie : ait->second) {
        const auto pit = node_to_cluster.find(ie.peer);
        if (pit != node_to_cluster.end() && pit->second != ci) ++cd;
      }
    }
    if (cd > 0) cross_deg[bid] = cd;
  }

  std::unordered_map<Id, Rect> candidate_rects;
  candidate_rects.reserve(blocks.size());
  for (const auto& kv : blocks) {
    candidate_rects.emplace(kv.first, SanitizeRect(kv.second.rect));
  }
  std::unordered_map<Id, Block> candidate_blocks = blocks;
  std::unordered_map<Id, int> chosen_qts;
  std::unordered_set<Id> mode2_main_rails;

  auto reproject_affected_busbars =
      [&](const std::vector<Id>& moved_ids,
          const std::unordered_map<Id, std::vector<IncidentEdge>>& use_adj) {
        if (moved_ids.empty()) return;
        std::vector<Id> affected_buses;
        affected_buses.reserve(moved_ids.size());
        for (Id bid : moved_ids) {
          if (is_busbar(bid)) affected_buses.push_back(bid);
          if (const auto ait = use_adj.find(bid); ait != use_adj.end()) {
            for (const IncidentEdge& ie : ait->second) {
              if (is_busbar(ie.peer)) affected_buses.push_back(ie.peer);
            }
          }
        }
        if (affected_buses.empty()) return;
        std::sort(affected_buses.begin(), affected_buses.end());
        affected_buses.erase(
            std::unique(affected_buses.begin(), affected_buses.end()),
            affected_buses.end());
        for (Id bid : affected_buses) {
          const BlockLayoutHint h = get_hint(bid);
          const int orig_qt = NormalizeQuarterTurns(h.quarter_turns);
          const int qt = chosen_qts.count(bid) ? chosen_qts.at(bid) : orig_qt;
          Rect br = candidate_rects.at(bid);
          std::vector<Pin> updated_pins;
          const bool clamp_face = (mode2_main_rails.count(bid) == 0);
          SolveBusbarResizingAndPins(
              bid, qt, blocks, hints, use_adj, candidate_rects,
              candidate_blocks, cfg, &br, &updated_pins,
              /*allow_expand_override=*/false, clamp_face);
          candidate_rects[bid] = br;
          candidate_blocks[bid].pins = std::move(updated_pins);
        }
      };

  const std::size_t K = clusters.size();
  std::vector<Rect> cluster_local_bbox(K);
  std::vector<bool> cluster_is_single_bus_comp(K, false);
  const double sub_gap = std::max(40.0, 2.0 * obs_buf + 20.0);
  LayoutConfig local_cfg = cfg;
  local_cfg.sld_exact_grid_max_buses =
      std::max(cfg.sld_exact_grid_max_buses, kMaxClusterBuses);

  auto layout_one_cluster =
      [&](std::size_t ci,
          const std::unordered_map<Id, std::pair<double, double>>* peer_dir) {
        const std::vector<Id>& c_nodes = clusters[ci];
        std::unordered_set<Id> c_set(c_nodes.begin(), c_nodes.end());
        std::unordered_set<Id> c_buses;
        std::unordered_map<Id, std::vector<IncidentEdge>> local_adj;
        local_adj.reserve(c_nodes.size());

        for (Id bid : c_nodes) {
          if (is_busbar(bid)) c_buses.insert(bid);
          if (const auto ait = adj.find(bid); ait != adj.end()) {
            std::vector<IncidentEdge>& out_edges = local_adj[bid];
            for (const IncidentEdge& ie : ait->second) {
              if (c_set.count(ie.peer)) out_edges.push_back(ie);
            }
          }
        }

        std::unordered_set<Id> vis;
        vis.reserve(c_nodes.size());
        double cur_x = 0.0;
        std::size_t sub_count = 0;
        bool single_has_bus = false;
        for (Id seed : c_nodes) {
          if (!vis.insert(seed).second) continue;
          ++sub_count;
          std::vector<Id> sub_comp;
          std::queue<Id> q;
          q.push(seed);
          while (!q.empty()) {
            const Id u = q.front();
            q.pop();
            sub_comp.push_back(u);
            if (const auto ait = local_adj.find(u); ait != local_adj.end()) {
              for (const IncidentEdge& ie : ait->second) {
                if (vis.insert(ie.peer).second) q.push(ie.peer);
              }
            }
          }
          std::sort(sub_comp.begin(), sub_comp.end());

          bool has_sub_bus = false;
          for (Id bid : sub_comp) {
            if (c_buses.count(bid)) {
              has_sub_bus = true;
              break;
            }
          }
          if (sub_count == 1 && has_sub_bus) single_has_bus = true;

          Rect sub_bbox{};
          bool laid_out = false;
          if (has_sub_bus) {
            laid_out = LayoutSingleComponent(
                sub_comp, c_buses, blocks, hints, local_adj, local_cfg, cur_x,
                0.0, &candidate_rects, &candidate_blocks, &chosen_qts,
                &sub_bbox, &cross_deg, &mode2_main_rails, peer_dir);
          }
          if (!laid_out) {
            const std::size_t cols = std::max<std::size_t>(
                1, static_cast<std::size_t>(std::ceil(
                       std::sqrt(static_cast<double>(sub_comp.size())))));
            const double cell_gap = std::max(32.0, 2.0 * obs_buf + 16.0);
            double sx = cur_x;
            double sy = 0.0;
            double row_h = 0.0;
            std::vector<std::pair<Id, Rect>> sub_placed;
            sub_placed.reserve(sub_comp.size());
            for (std::size_t idx = 0; idx < sub_comp.size(); ++idx) {
              const Id bid = sub_comp[idx];
              const Rect& rr = candidate_rects.at(bid);
              const double w = std::max(1.0, rr.r - rr.l);
              const double ht = std::max(1.0, rr.b - rr.t);
              if (idx > 0 && (idx % cols) == 0) {
                sx = cur_x;
                sy = SnapCoord(sy + row_h + cell_gap, grid);
                row_h = 0.0;
              }
              const Rect placed_r{sx, sy, sx + w, sy + ht};
              candidate_rects[bid] = placed_r;
              sub_placed.emplace_back(bid, placed_r);
              sx = SnapCoord(sx + w + cell_gap, grid);
              row_h = std::max(row_h, ht);
            }
            electrical_detail::RemoveOverlapsVpsc2D(
                &sub_placed, hints, cfg, /*preserve_unmoved_axes=*/false);
            sub_bbox = sub_placed.front().second;
            for (const auto& kv : sub_placed) {
              candidate_rects[kv.first] = kv.second;
              sub_bbox.l = std::min(sub_bbox.l, kv.second.l);
              sub_bbox.t = std::min(sub_bbox.t, kv.second.t);
              sub_bbox.r = std::max(sub_bbox.r, kv.second.r);
              sub_bbox.b = std::max(sub_bbox.b, kv.second.b);
            }
            if (has_sub_bus) reproject_affected_busbars(sub_comp, local_adj);
          }

          const double dx = SnapCoord(cur_x - sub_bbox.l, grid);
          const double dy = SnapCoord(0.0 - sub_bbox.t, grid);
          for (Id bid : sub_comp) {
            Rect& r = candidate_rects[bid];
            r.l += dx;
            r.r += dx;
            r.t += dy;
            r.b += dy;
          }
          cur_x = SnapCoord(cur_x + (sub_bbox.r - sub_bbox.l) + sub_gap, grid);
        }
        cluster_is_single_bus_comp[ci] = (sub_count == 1 && single_has_bus);

        bool busbar_expanded = false;
        for (Id bid : c_buses) {
          if (!cross_deg.count(bid)) continue;
          const BlockLayoutHint h = get_hint(bid);
          if (!h.allow_busbar_resize || !h.allow_busbar_pin_slide) continue;
          const int orig_qt = NormalizeQuarterTurns(h.quarter_turns);
          const int qt = chosen_qts.count(bid) ? chosen_qts.at(bid) : orig_qt;
          const bool vert = IsBusbarVerticalAtQt(blocks.at(bid), h, qt);
          Rect& r = candidate_rects[bid];
          const double cur_span = vert ? (r.b - r.t) : (r.r - r.l);
          const double min_span =
              std::max(24.0, FiniteOr(h.min_busbar_span, 56.0));
          const double pin_sp = std::max(
              8.0, std::max(FiniteOr(h.busbar_pin_spacing, 24.0),
                            FiniteOr(cfg.sld_busbar_pin_spacing, 24.0)));
          const double req_span = std::max(
              min_span, static_cast<double>(degree_of(bid) + 1) * pin_sp);
          if (req_span > cur_span + 1.0) {
            const double cx = 0.5 * (r.l + r.r);
            const double cy = 0.5 * (r.t + r.b);
            const double half_thick = 0.5 * (vert ? (r.r - r.l) : (r.b - r.t));
            const double half_span = 0.5 * req_span;
            if (vert) {
              r = {cx - half_thick, cy - half_span, cx + half_thick,
                   cy + half_span};
            } else {
              r = {cx - half_span, cy - half_thick, cx + half_span,
                   cy + half_thick};
            }
            busbar_expanded = true;
          }
        }
        if (busbar_expanded && c_nodes.size() > 1) {
          std::vector<std::pair<Id, Rect>> c_placed;
          c_placed.reserve(c_nodes.size());
          for (Id bid : c_nodes)
            c_placed.emplace_back(bid, candidate_rects.at(bid));
          electrical_detail::RemoveOverlapsVpsc2D(
              &c_placed, hints, cfg, /*preserve_unmoved_axes=*/false);
          std::vector<Id> moved_in_cluster;
          for (const auto& kv : c_placed) {
            const Rect& prev = candidate_rects.at(kv.first);
            if (std::abs(kv.second.l - prev.l) > 1e-6 ||
                std::abs(kv.second.t - prev.t) > 1e-6 ||
                std::abs(kv.second.r - prev.r) > 1e-6 ||
                std::abs(kv.second.b - prev.b) > 1e-6) {
              moved_in_cluster.push_back(kv.first);
            }
            candidate_rects[kv.first] = kv.second;
          }
          reproject_affected_busbars(moved_in_cluster, local_adj);
        }

        Rect cb{std::numeric_limits<double>::max(),
                std::numeric_limits<double>::max(),
                std::numeric_limits<double>::lowest(),
                std::numeric_limits<double>::lowest()};
        for (Id bid : c_nodes) {
          const Rect& r = candidate_rects.at(bid);
          const BlockLayoutHint h = get_hint(bid);
          cb.l = std::min(cb.l,
                          r.l - std::max(0.0, FiniteOr(h.label_left_pad, 0.0)));
          cb.t = std::min(cb.t,
                          r.t - std::max(0.0, FiniteOr(h.label_top_pad, 0.0)));
          cb.r = std::max(
              cb.r, r.r + std::max(0.0, FiniteOr(h.label_right_pad, 0.0)));
          cb.b = std::max(
              cb.b, r.b + std::max(0.0, FiniteOr(h.label_bottom_pad, 0.0)));
        }
        cluster_local_bbox[ci] = cb;
      };

  // L3 pass 1 (pre-L2): measure exact station boxes.
  for (std::size_t ci = 0; ci < K; ++ci) {
    layout_one_cluster(ci, nullptr);
  }

  // L2 Macro Unfolding.
  std::vector<double> sw(K, 40.0), sh(K, 40.0), orig_cx(K, 0.0),
      orig_cy(K, 0.0);
  std::vector<long long> cluster_kv(K, 0);
  for (std::size_t ci = 0; ci < K; ++ci) {
    const Rect& cb = cluster_local_bbox[ci];
    sw[ci] = std::max(40.0, cb.r - cb.l);
    sh[ci] = std::max(40.0, cb.b - cb.t);
    double sum_ox = 0.0, sum_oy = 0.0;
    std::unordered_map<long long, std::size_t> bus_freq;
    std::unordered_map<long long, std::size_t> any_freq;
    for (Id bid : clusters[ci]) {
      const Rect orig_r = SanitizeRect(blocks.at(bid).rect);
      sum_ox += 0.5 * (orig_r.l + orig_r.r);
      sum_oy += 0.5 * (orig_r.t + orig_r.b);
      const long long vb = voltage_bucket(bid);
      if (vb > 0) {
        ++any_freq[vb];
        if (is_busbar(bid)) ++bus_freq[vb];
      }
    }
    const double inv_cnt = 1.0 / static_cast<double>(std::max<std::size_t>(
                                     1, clusters[ci].size()));
    orig_cx[ci] = sum_ox * inv_cnt;
    orig_cy[ci] = sum_oy * inv_cnt;
    const auto& pick_from = bus_freq.empty() ? any_freq : bus_freq;
    long long best_kv = 0;
    std::size_t best_cnt = 0;
    for (const auto& kv : pick_from) {
      if (kv.second > best_cnt ||
          (kv.second == best_cnt && kv.first > best_kv)) {
        best_cnt = kv.second;
        best_kv = kv.first;
      }
    }
    cluster_kv[ci] = best_kv;
  }

  std::vector<std::pair<std::size_t, std::size_t>> raw_super_pairs;
  for (Id u : movable_ids) {
    const std::size_t cu = node_to_cluster.at(u);
    const auto ait = adj.find(u);
    if (ait == adj.end()) continue;
    for (const IncidentEdge& ie : ait->second) {
      const auto pit = node_to_cluster.find(ie.peer);
      if (pit == node_to_cluster.end()) continue;
      const std::size_t cv = pit->second;
      if (cu < cv) raw_super_pairs.emplace_back(cu, cv);
    }
  }
  std::sort(raw_super_pairs.begin(), raw_super_pairs.end());
  std::vector<SuperEdge> super_edges;
  for (std::size_t i = 0; i < raw_super_pairs.size();) {
    std::size_t j = i + 1;
    while (j < raw_super_pairs.size() &&
           raw_super_pairs[j] == raw_super_pairs[i]) {
      ++j;
    }
    super_edges.push_back(
        {raw_super_pairs[i].first, raw_super_pairs[i].second, j - i});
    i = j;
  }

  const std::vector<std::pair<Id, Rect>> super_placed =
      PlaceSupernodesDigColaAndRows(K, sw, sh, cluster_kv, orig_cx, orig_cy,
                                    super_edges, cfg, obs_buf, grid);

  // Post-L2 Mode 2 refinement: align rail top/bottom polarity & flank target-X
  // ordering using macro inter-station vectors, preserving cluster centers.
  {
    std::vector<double> scx(K, 0.0), scy(K, 0.0);
    for (const auto& kv : super_placed) {
      const std::size_t ci = static_cast<std::size_t>(kv.first - 1);
      if (ci < K) {
        scx[ci] = 0.5 * (kv.second.l + kv.second.r);
        scy[ci] = 0.5 * (kv.second.t + kv.second.b);
      }
    }
    std::unordered_map<Id, std::pair<double, double>> external_peer_dir;
    std::vector<bool> cluster_has_cross(K, false);
    for (Id u : movable_ids) {
      const std::size_t cu = node_to_cluster.at(u);
      const auto ait = adj.find(u);
      if (ait == adj.end()) continue;
      double sum_dx = 0.0, sum_dy = 0.0;
      bool has_ext = false;
      for (const IncidentEdge& ie : ait->second) {
        const auto pit = node_to_cluster.find(ie.peer);
        if (pit != node_to_cluster.end() && pit->second != cu) {
          sum_dx += scx[pit->second] - scx[cu];
          sum_dy += scy[pit->second] - scy[cu];
          has_ext = true;
        }
      }
      if (has_ext) {
        external_peer_dir.emplace(u, std::make_pair(sum_dx, sum_dy));
        cluster_has_cross[cu] = true;
      }
    }
    for (std::size_t ci = 0; ci < K; ++ci) {
      if (cluster_is_single_bus_comp[ci] && cluster_has_cross[ci]) {
        layout_one_cluster(ci, &external_peer_dir);
      }
    }
  }

  for (const auto& kv : super_placed) {
    const std::size_t ci = static_cast<std::size_t>(kv.first - 1);
    if (ci >= K) continue;
    const Rect& sbox = kv.second;
    const Rect& lbox = cluster_local_bbox[ci];
    const double dx =
        SnapCoord(0.5 * (sbox.l + sbox.r) - 0.5 * (lbox.l + lbox.r), grid);
    const double dy =
        SnapCoord(0.5 * (sbox.t + sbox.b) - 0.5 * (lbox.t + lbox.b), grid);
    if (!std::isfinite(dx) || !std::isfinite(dy)) continue;
    for (Id bid : clusters[ci]) {
      Rect& r = candidate_rects[bid];
      r.l += dx;
      r.r += dx;
      r.t += dy;
      r.b += dy;
    }
  }

  std::vector<Id> cross_buses;
  for (Id bid : busbar_set) {
    if (cross_deg.count(bid)) cross_buses.push_back(bid);
  }
  std::sort(cross_buses.begin(), cross_buses.end());
  reproject_affected_busbars(cross_buses, adj);

  std::vector<std::pair<Id, Rect>> placed;
  placed.reserve(movable_ids.size());
  for (Id bid : movable_ids) {
    placed.emplace_back(bid, candidate_rects.at(bid));
  }

  const double half_guard_pad = 0.5 * std::max(1.0, obs_buf);
  std::unordered_map<Id, Rect> guard_boxes;
  guard_boxes.reserve(placed.size());
  SpatialGridIndex check_idx(kDefaultSpatialGridCellSize);
  for (const auto& kv : placed) {
    const Rect gb = electrical_detail::MakeLabelPaddedRect(
        kv.second, get_hint(kv.first), half_guard_pad);
    guard_boxes.emplace(kv.first, gb);
    check_idx.Insert(kv.first, gb, /*allow_overflow=*/true);
  }
  bool any_global_overlap = false;
  for (const auto& kv : placed) {
    const Rect& ga = guard_boxes.at(kv.first);
    for (Id peer : check_idx.Query(ga)) {
      if (peer <= kv.first) continue;
      const Rect& gb = guard_boxes.at(peer);
      if (ga.r > gb.l + 1e-6 && ga.l < gb.r - 1e-6 && ga.b > gb.t + 1e-6 &&
          ga.t < gb.b - 1e-6) {
        any_global_overlap = true;
        break;
      }
    }
    if (any_global_overlap) break;
  }
  if (any_global_overlap) {
    std::unordered_map<Id, Rect> pre_vpsc_rects;
    pre_vpsc_rects.reserve(placed.size());
    for (const auto& kv : placed) pre_vpsc_rects.emplace(kv.first, kv.second);
    electrical_detail::RemoveOverlapsVpsc2D(&placed, hints, cfg,
                                            /*preserve_unmoved_axes=*/false);
    std::vector<Id> moved_global = cross_buses;
    for (const auto& kv : placed) {
      const Rect& prev = pre_vpsc_rects.at(kv.first);
      if (std::abs(kv.second.l - prev.l) > 1e-6 ||
          std::abs(kv.second.t - prev.t) > 1e-6 ||
          std::abs(kv.second.r - prev.r) > 1e-6 ||
          std::abs(kv.second.b - prev.b) > 1e-6) {
        moved_global.push_back(kv.first);
      }
      candidate_rects[kv.first] = kv.second;
    }
    reproject_affected_busbars(moved_global, adj);
  }

  if (has_orig_bbox && locked_rects.empty()) {
    electrical_detail::RecenterPlacedBlocks(&placed, orig_bbox, has_orig_bbox,
                                            grid, &candidate_rects);
  }

  if (!locked_rects.empty()) {
    bool hits_locked = false;
    for (const auto& kv : placed) {
      const Rect padded = kv.second.Pad(obs_buf);
      for (const Rect& lr : locked_rects) {
        const Rect lp = lr.Pad(obs_buf);
        if (padded.r > lp.l + 1e-6 && padded.l < lp.r - 1e-6 &&
            padded.b > lp.t + 1e-6 && padded.t < lp.b - 1e-6) {
          hits_locked = true;
          break;
        }
      }
      if (hits_locked) break;
    }
    if (hits_locked) {
      std::unordered_map<Id, Rect> pre_lock_rects;
      pre_lock_rects.reserve(placed.size());
      for (const auto& kv : placed) pre_lock_rects.emplace(kv.first, kv.second);
      (void)ResolvePartialLayoutAgainstFixedObstacles(&placed, nullptr,
                                                      locked_rects, cfg);
      std::vector<Id> moved_by_lock;
      for (const auto& kv : placed) {
        const Rect& prev = pre_lock_rects.at(kv.first);
        if (std::abs(kv.second.l - prev.l) > 1e-6 ||
            std::abs(kv.second.t - prev.t) > 1e-6 ||
            std::abs(kv.second.r - prev.r) > 1e-6 ||
            std::abs(kv.second.b - prev.b) > 1e-6) {
          moved_by_lock.push_back(kv.first);
        }
        candidate_rects[kv.first] = kv.second;
      }
      reproject_affected_busbars(moved_by_lock, adj);
    }
  }

  FinalizeSldOutputs(movable_ids, busbar_set, hints, chosen_qts, placed,
                     candidate_rects, candidate_blocks, placed_blocks_out,
                     final_rects_out, working_blocks_out, result_out);
  return true;
}

}  // namespace

bool TryPlaceBusbarSldTrackC(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<EquipotentialNet>& /*nets*/, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects, Rect orig_bbox, bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out,
    std::unordered_map<Id, Rect>* final_rects_out,
    std::unordered_map<Id, Block>* working_blocks_out,
    LayoutResult* result_out) {
  if (movable_ids.empty()) {
    return false;
  }
  std::unordered_set<Id> movable_set(movable_ids.begin(), movable_ids.end());
  std::unordered_set<Id> busbar_set;
  for (Id bid : movable_ids) {
    const auto hit = hints.find(bid);
    if (hit != hints.end() &&
        (hit->second.is_busbar ||
         hit->second.electrical_role == ElectricalRole::kBusbar)) {
      busbar_set.insert(bid);
    }
  }
  if (busbar_set.empty()) {
    return false;
  }

  // Scale gate: networks with N_bus > 80 (default sld_exact_grid_max_buses)
  // or movable > 400 (kTrackCExactGridMaxNodes) bypass exact grid layout and
  // dispatch to Mode 3 hierarchical provincial-grid placement.
  const bool use_mode3 = (busbar_set.size() > cfg.sld_exact_grid_max_buses) ||
                         (movable_ids.size() > kTrackCExactGridMaxNodes);

  std::unordered_map<Id, std::vector<IncidentEdge>> adj;
  std::vector<Id> sorted_conn_ids;
  sorted_conn_ids.reserve(conns.size());
  for (const auto& kv : conns) sorted_conn_ids.push_back(kv.first);
  std::sort(sorted_conn_ids.begin(), sorted_conn_ids.end());

  for (Id cid : sorted_conn_ids) {
    const Conn& c = conns.at(cid);
    if (!movable_set.count(c.src) || !movable_set.count(c.dst) ||
        c.src == c.dst) {
      continue;
    }
    int ph = -1;
    if (const auto ehit = edge_hints.find(cid); ehit != edge_hints.end()) {
      ph = ehit->second.phase_index;
    }
    adj[c.src].push_back({cid, c.dst, c.sp, c.dp, ph});
    adj[c.dst].push_back({cid, c.src, c.dp, c.sp, ph});
  }

  if (use_mode3) {
    return LayoutProvincialGridMode3(
        movable_ids, busbar_set, blocks, conns, hints, edge_hints, adj, cfg,
        locked_rects, orig_bbox, has_orig_bbox, placed_blocks_out,
        final_rects_out, working_blocks_out, result_out);
  }

  std::unordered_set<Id> visited;
  std::vector<std::vector<Id>> components;
  for (Id bid : movable_ids) {
    if (!visited.insert(bid).second) continue;
    std::vector<Id> comp;
    std::queue<Id> q;
    q.push(bid);
    while (!q.empty()) {
      const Id u = q.front();
      q.pop();
      comp.push_back(u);
      if (const auto ait = adj.find(u); ait != adj.end()) {
        for (const IncidentEdge& ie : ait->second) {
          if (visited.insert(ie.peer).second) q.push(ie.peer);
        }
      }
    }
    std::sort(comp.begin(), comp.end());
    components.push_back(std::move(comp));
  }

  std::unordered_map<Id, Rect> candidate_rects;
  candidate_rects.reserve(blocks.size());
  for (const auto& kv : blocks) {
    candidate_rects.emplace(kv.first, SanitizeRect(kv.second.rect));
  }
  std::unordered_map<Id, Block> candidate_blocks = blocks;
  std::unordered_map<Id, int> chosen_qts;

  const double grid = (cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap))
                          ? cfg.grid_snap
                          : 5.0;
  const double comp_gap = std::max(64.0, FiniteOr(cfg.component_gap, 64.0));
  const double wrap_w = 1600.0;

  std::vector<Rect> comp_bboxes(components.size());
  std::vector<electrical_detail::ShelfBox2D> shelf_boxes;
  shelf_boxes.reserve(components.size());
  for (std::size_t ci = 0; ci < components.size(); ++ci) {
    const auto& comp = components[ci];
    const bool has_comp_bus =
        std::any_of(comp.begin(), comp.end(),
                    [&](Id bid) { return busbar_set.count(bid) != 0; });
    Rect c_bbox{};
    if (has_comp_bus) {
      if (!LayoutSingleComponent(comp, busbar_set, blocks, hints, adj, cfg, 0.0,
                                 0.0, &candidate_rects, &candidate_blocks,
                                 &chosen_qts, &c_bbox)) {
        return false;
      }
    } else {
      c_bbox = candidate_rects[comp.front()];
      for (Id bid : comp) {
        const Rect& r = candidate_rects[bid];
        c_bbox.l = std::min(c_bbox.l, r.l);
        c_bbox.t = std::min(c_bbox.t, r.t);
        c_bbox.r = std::max(c_bbox.r, r.r);
        c_bbox.b = std::max(c_bbox.b, r.b);
      }
    }
    comp_bboxes[ci] = c_bbox;
    shelf_boxes.push_back({ci, c_bbox.r - c_bbox.l, c_bbox.b - c_bbox.t});
  }

  std::vector<electrical_detail::ShelfPlacement2D> placements;
  electrical_detail::PackComponentBoxes2DShelf(
      shelf_boxes, wrap_w, comp_gap, grid, /*wrap_before_place=*/false,
      &placements);
  for (const auto& sp : placements) {
    const Rect& orig_c = comp_bboxes[sp.index];
    const double dx = SnapCoord(sp.x - orig_c.l, grid);
    const double dy = SnapCoord(sp.y - orig_c.t, grid);
    for (Id bid : components[sp.index]) {
      Rect& r = candidate_rects[bid];
      r.l += dx;
      r.r += dx;
      r.t += dy;
      r.b += dy;
    }
  }

  std::vector<std::pair<Id, Rect>> placed;
  placed.reserve(movable_ids.size());
  for (Id bid : movable_ids) placed.emplace_back(bid, candidate_rects.at(bid));

  electrical_detail::RecenterPlacedBlocks(&placed, orig_bbox, has_orig_bbox,
                                          grid, &candidate_rects);

  if (!locked_rects.empty()) {
    (void)ResolvePartialLayoutAgainstFixedObstacles(&placed, nullptr,
                                                    locked_rects, cfg);
    for (const auto& kv : placed) candidate_rects[kv.first] = kv.second;
  }

  FinalizeSldOutputs(movable_ids, busbar_set, hints, chosen_qts, placed,
                     candidate_rects, candidate_blocks, placed_blocks_out,
                     final_rects_out, working_blocks_out, result_out);
  return true;
}

MeasuredRadialTree LayoutRadialSubtree(
    Id root_anchor, const std::vector<Id>& members, double ox, double oy,
    bool place_only, double ax, double ay, const RadialSubtreeOptions& opts,
    const std::unordered_set<Id>& busbar_set,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncidentEdge>>& adj,
    const LayoutConfig& cfg, std::unordered_map<Id, bool>* bus_vertical,
    std::unordered_map<Id, Rect>* final_rects,
    std::unordered_map<Id, Block>* working_blocks,
    std::unordered_map<Id, int>* chosen_qts) {
  MeasuredRadialTree m_out;
  m_out.ox = ox;
  m_out.oy = oy;
  const bool along_y = (std::abs(oy) > std::abs(ox));
  const double dir_sign = along_y ? oy : ox;
  const int axis_qt = along_y ? 1 : 0;

  std::unordered_set<Id> member_set(members.begin(), members.end());
  std::unordered_map<Id, int> depth_of;
  depth_of[root_anchor] = 0;
  std::queue<Id> bq;
  bq.push(root_anchor);
  std::vector<Id> bfs_nodes;
  while (!bq.empty()) {
    const Id u = bq.front();
    bq.pop();
    const auto ait = adj.find(u);
    if (ait == adj.end()) continue;
    std::vector<IncidentEdge> inc = ait->second;
    std::sort(inc.begin(), inc.end(),
              [](const IncidentEdge& x, const IncidentEdge& y) {
                const int kx = (x.phase_index < 0)
                                   ? std::numeric_limits<int>::max()
                                   : x.phase_index;
                const int ky = (y.phase_index < 0)
                                   ? std::numeric_limits<int>::max()
                                   : y.phase_index;
                if (kx != ky) return kx < ky;
                if (x.peer != y.peer) return x.peer < y.peer;
                return x.cid < y.cid;
              });
    for (const IncidentEdge& ie : inc) {
      if (!member_set.count(ie.peer)) continue;
      if (!depth_of.count(ie.peer)) {
        depth_of[ie.peer] = depth_of[u] + 1;
        bfs_nodes.push_back(ie.peer);
        bq.push(ie.peer);
      }
    }
  }

  int max_d = 0;
  for (Id bid : bfs_nodes) max_d = std::max(max_d, depth_of[bid]);
  std::vector<std::vector<Id>> layers(static_cast<std::size_t>(max_d + 1));
  for (Id bid : bfs_nodes) {
    layers[static_cast<std::size_t>(depth_of[bid])].push_back(bid);
  }

  std::unordered_map<Id, int> node_qt;
  for (Id bid : bfs_nodes) {
    const auto hit = hints.find(bid);
    const BlockLayoutHint h =
        (hit != hints.end()) ? hit->second : BlockLayoutHint{};
    if (busbar_set.count(bid)) {
      const int qt =
          ChooseBusbarQuarterTurn(orig_blocks.at(bid), h, !along_y, cfg);
      node_qt[bid] = qt;
      (*bus_vertical)[bid] = IsBusbarVerticalAtQt(orig_blocks.at(bid), h, qt);
      continue;
    }
    const ElectricalRole role = h.electrical_role;
    if (role == ElectricalRole::kSource || role == ElectricalRole::kLoad ||
        role == ElectricalRole::kGroundRef ||
        role == ElectricalRole::kFaultBranch) {
      std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
      if (const auto ait = adj.find(bid); ait != adj.end()) {
        for (const IncidentEdge& ie : ait->second) {
          pin_t.emplace_back(ie.my_pin, std::make_pair(-ox, -oy));
        }
      }
      node_qt[bid] =
          ChooseBestQuarterTurns(orig_blocks.at(bid), h, pin_t, 0, cfg);
    } else {
      std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
      const int my_d = depth_of[bid];
      if (const auto ait = adj.find(bid); ait != adj.end()) {
        for (const IncidentEdge& ie : ait->second) {
          const int pd =
              depth_of.count(ie.peer) ? depth_of[ie.peer] : (my_d - 1);
          const double sgn = (pd < my_d) ? -1.0 : 1.0;
          pin_t.emplace_back(ie.my_pin, std::make_pair(sgn * ox, sgn * oy));
        }
      }
      node_qt[bid] =
          ChooseBestQuarterTurns(orig_blocks.at(bid), h, pin_t, axis_qt, cfg);
    }
  }

  double max_cross_span = 0.0;
  double cur_dist = opts.stub_gap;
  if (opts.compute_parent_half) {
    const bool root_is_bus = (busbar_set.count(root_anchor) != 0);
    const bool parallel_to_parent =
        root_is_bus && (along_y == (*bus_vertical)[root_anchor]);
    double parent_half = 4.0;
    if (!root_is_bus) {
      const Rect pr = SanitizeRect(orig_blocks.at(root_anchor).rect);
      parent_half = 0.5 * std::max(pr.r - pr.l, pr.b - pr.t) + 4.0;
    } else if (parallel_to_parent) {
      parent_half = 44.0;
    }
    cur_dist += parent_half;
  }

  std::unordered_map<Id, std::pair<double, double>> local_center;
  const double step_gap = std::max(opts.item_gap, 16.0);
  for (int d = 1; d <= max_d; ++d) {
    const auto& row = layers[static_cast<std::size_t>(d)];
    if (row.empty()) continue;
    double total_cross = 0.0;
    double max_along = 0.0;
    std::vector<std::pair<double, double>> item_dims;
    item_dims.reserve(row.size());
    for (Id bid : row) {
      const auto dwh = OrientedDims(bid, node_qt[bid], orig_blocks, hints, cfg);
      double cross_dim = along_y ? dwh.first : dwh.second;
      if (busbar_set.count(bid) != 0) {
        const auto hit = hints.find(bid);
        const bool can_resize =
            !opts.respect_allow_busbar_resize || (hit == hints.end()) ||
            hit->second.allow_busbar_resize;
        if (can_resize) {
          const double min_span =
              (hit != hints.end())
                  ? std::max(56.0, FiniteOr(hit->second.min_busbar_span, 56.0))
                  : 56.0;
          cross_dim = std::min(cross_dim, min_span);
        }
      }
      const double along_dim = along_y ? dwh.second : dwh.first;
      item_dims.emplace_back(cross_dim, along_dim);
      max_along = std::max(max_along, along_dim);
    }
    for (std::size_t i = 0; i < row.size(); ++i) {
      total_cross += item_dims[i].first;
      if (i + 1 < row.size()) total_cross += step_gap;
    }
    if (opts.enforce_d1_pin_space && d == 1 && row.size() > 1) {
      double needed = 0.0;
      for (std::size_t i = 1; i < row.size(); ++i) {
        needed += std::max(
            opts.pin_space,
            0.5 * (item_dims[i - 1].first + item_dims[i].first) + step_gap);
      }
      total_cross = std::max(
          total_cross,
          needed + 0.5 * (item_dims.front().first + item_dims.back().first));
    }
    max_cross_span = std::max(max_cross_span, total_cross);

    const double c_along = cur_dist + 0.5 * max_along;
    double c_cursor = -0.5 * total_cross;
    for (std::size_t i = 0; i < row.size(); ++i) {
      const Id bid = row[i];
      const double cw = item_dims[i].first;
      double cross_center = c_cursor + 0.5 * cw;
      if (row.size() == 1) {
        cross_center = 0.0;
      } else if (opts.enforce_d1_pin_space && d == 1 && i > 0) {
        const double prev_c =
            local_center[row[i - 1]].first * (along_y ? 1.0 : 0.0) +
            local_center[row[i - 1]].second * (along_y ? 0.0 : 1.0);
        const double min_c =
            prev_c +
            std::max(opts.pin_space,
                     0.5 * (item_dims[i - 1].first + cw) + step_gap);
        cross_center = std::max(cross_center, min_c);
      }
      if (opts.enforce_d1_pin_space && d == 1) {
        m_out.entry_branch_offsets.push_back(cross_center);
      }
      const double lx = along_y ? cross_center : (dir_sign * c_along);
      const double ly = along_y ? (dir_sign * c_along) : cross_center;
      local_center[bid] = {lx, ly};
      c_cursor = cross_center + 0.5 * cw + step_gap;
    }
    if (opts.enforce_d1_pin_space && d == 1 && row.size() > 1) {
      const double min_c = along_y ? local_center[row.front()].first
                                   : local_center[row.front()].second;
      const double max_c = along_y ? local_center[row.back()].first
                                   : local_center[row.back()].second;
      const double shift = -0.5 * (min_c + max_c);
      for (std::size_t i = 0; i < row.size(); ++i) {
        if (along_y)
          local_center[row[i]].first += shift;
        else
          local_center[row[i]].second += shift;
        m_out.entry_branch_offsets[i] += shift;
      }
      max_cross_span = std::max(
          max_cross_span, (max_c - min_c) + 0.5 * (item_dims.front().first +
                                                   item_dims.back().first));
    }

    cur_dist += max_along + opts.stub_gap;
  }

  m_out.width_along_parent = std::max(opts.min_span_floor, max_cross_span);
  m_out.depth = cur_dist;

  if (place_only) {
    for (Id bid : bfs_nodes) {
      const int qt = node_qt[bid];
      ApplyBlockOrientation(bid, qt, orig_blocks, hints, cfg, working_blocks,
                            chosen_qts);
      const auto dwh = OrientedDims(bid, qt, orig_blocks, hints, cfg);
      const auto lc = local_center[bid];
      const double cx =
          opts.snap_coords ? SnapCoord(ax + lc.first, opts.grid)
                           : (ax + lc.first);
      const double cy =
          opts.snap_coords ? SnapCoord(ay + lc.second, opts.grid)
                           : (ay + lc.second);
      (*final_rects)[bid] = {cx - 0.5 * dwh.first, cy - 0.5 * dwh.second,
                             cx + 0.5 * dwh.first, cy + 0.5 * dwh.second};
    }
  }
  return m_out;
}

}  // namespace sld_detail
}  // namespace localroute
