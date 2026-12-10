// Track B electrical placer: series chain contraction, sparse PivotMDS
// stress embedding, DC potential Y anchoring, and 2D VPSC overlap removal.
// See docs/guide/09_electrical_and_hybrid_layout.md

#include "electrical_layout_internal.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "electrical_placement_solvers.h"

namespace localroute {
namespace electrical_detail {
namespace {

void BalanceEmbeddingAspectRatio(
    const std::vector<std::size_t>& comp, const std::vector<int>& local_idx,
    const std::vector<std::vector<std::size_t>>& adj,
    const electrical_detail::PivotMdsProblem& prob, double ideal_len,
    double target_ar, std::vector<double>* cx, std::vector<double>* cy) {
  const std::size_t m = comp.size();
  if (m < 4 || !cx || !cy || cx->size() != m || cy->size() != m) {
    return;
  }
  double mean_x = 0.0;
  double mean_y = 0.0;
  for (std::size_t i = 0; i < m; ++i) {
    mean_x += (*cx)[i];
    mean_y += (*cy)[i];
  }
  mean_x /= static_cast<double>(m);
  mean_y /= static_cast<double>(m);

  double cxx = 0.0;
  double cyy = 0.0;
  double cxy = 0.0;
  for (std::size_t i = 0; i < m; ++i) {
    const double dx = (*cx)[i] - mean_x;
    const double dy = (*cy)[i] - mean_y;
    cxx += dx * dx;
    cyy += dy * dy;
    cxy += dx * dy;
  }
  const double theta = 0.5 * std::atan2(2.0 * cxy, cxx - cyy);
  const double ex = std::cos(theta);
  const double ey = std::sin(theta);

  std::vector<double> u(m, 0.0);
  std::vector<double> v(m, 0.0);
  double min_u = std::numeric_limits<double>::max();
  double max_u = std::numeric_limits<double>::lowest();
  double min_v = std::numeric_limits<double>::max();
  double max_v = std::numeric_limits<double>::lowest();
  for (std::size_t i = 0; i < m; ++i) {
    const double dx = (*cx)[i] - mean_x;
    const double dy = (*cy)[i] - mean_y;
    u[i] = dx * ex + dy * ey;
    v[i] = -dx * ey + dy * ex;
    min_u = std::min(min_u, u[i]);
    max_u = std::max(max_u, u[i]);
    min_v = std::min(min_v, v[i]);
    max_v = std::max(max_v, v[i]);
  }
  double span_u = max_u - min_u;
  double span_v = max_v - min_v;
  if (span_u < span_v) {
    std::swap(u, v);
    std::swap(span_u, span_v);
  }
  const double cur_ar = span_u / std::max(1.0, span_v);
  const double safe_target = (target_ar > 0.2) ? target_ar : 1.6;
  if (cur_ar <= safe_target * 1.15) {
    for (std::size_t i = 0; i < m; ++i) {
      (*cx)[i] = mean_x + u[i];
      (*cy)[i] = mean_y + v[i];
    }
    return;
  }

  // Softly pull extreme major-axis outlier tails inward beyond the 90th
  // percentile radius before applying bounded aspect-ratio scaling.
  std::vector<double> abs_u(m);
  for (std::size_t i = 0; i < m; ++i) {
    abs_u[i] = std::abs(u[i]);
  }
  const std::size_t p90_idx = std::min(m - 1, (m * 9u) / 10u);
  std::nth_element(abs_u.begin(), abs_u.begin() + p90_idx, abs_u.end());
  const double r90 = std::max(1.0, abs_u[p90_idx]);
  min_u = std::numeric_limits<double>::max();
  max_u = std::numeric_limits<double>::lowest();
  for (std::size_t i = 0; i < m; ++i) {
    if (std::abs(u[i]) > r90) {
      const double sign = (u[i] >= 0.0) ? 1.0 : -1.0;
      u[i] = sign * (r90 + 0.55 * (std::abs(u[i]) - r90));
    }
    min_u = std::min(min_u, u[i]);
    max_u = std::max(max_u, u[i]);
  }
  span_u = max_u - min_u;
  const double ar2 = span_u / std::max(1.0, span_v);
  if (ar2 > safe_target * 1.05) {
    const double su = std::clamp(std::sqrt(safe_target / ar2), 0.65, 1.0);
    const double sv = std::clamp(1.0 / su, 1.0, 1.45);
    for (std::size_t i = 0; i < m; ++i) {
      u[i] *= su;
      v[i] *= sv;
    }
  }
  for (std::size_t i = 0; i < m; ++i) {
    (*cx)[i] = mean_x + u[i];
    (*cy)[i] = mean_y + v[i];
  }

  // Brief local smoothing to preserve neighborhood spacing without re-stretching.
  electrical_detail::RunPivotStressIterations(
      comp, local_idx, adj, prob, ideal_len, 6, cx, cy, nullptr);
  double min_x = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double min_y = std::numeric_limits<double>::max();
  double max_y = std::numeric_limits<double>::lowest();
  for (std::size_t i = 0; i < m; ++i) {
    min_x = std::min(min_x, (*cx)[i]);
    max_x = std::max(max_x, (*cx)[i]);
    min_y = std::min(min_y, (*cy)[i]);
    max_y = std::max(max_y, (*cy)[i]);
  }
  const double post_ar = (max_x - min_x) / std::max(1.0, max_y - min_y);
  if (post_ar > safe_target * 1.15) {
    const double mx = 0.5 * (min_x + max_x);
    const double my = 0.5 * (min_y + max_y);
    const double su = std::clamp(std::sqrt(safe_target / post_ar), 0.72, 1.0);
    const double sv = std::clamp(1.0 / su, 1.0, 1.38);
    for (std::size_t i = 0; i < m; ++i) {
      (*cx)[i] = mx + ((*cx)[i] - mx) * su;
      (*cy)[i] = my + ((*cy)[i] - my) * sv;
    }
  }
}

struct ContractedChain {
  std::size_t hub_u = 0;
  std::size_t hub_v = 0;
  std::vector<std::size_t> nodes;  // ordered from hub_u -> hub_v
};

struct TrackBContractionState {
  bool use_contraction = false;
  std::vector<bool> is_chain_node;
  std::vector<std::size_t> active_nodes;
  std::vector<std::vector<std::size_t>> active_adj;
  std::map<std::pair<std::size_t, std::size_t>, std::vector<ContractedChain>>
      bundles;
  std::vector<std::size_t> hub_wire_deg;
  std::vector<double> max_incident_chain_span;
  double ideal_len = 0.0;
};

// Contracts degree-2 series chains between hubs into virtual edges before
// PivotMDS so long branches do not collapse or distort hub stress distances.
TrackBContractionState BuildTrackBChainContraction(
    std::size_t n, const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::size_t>& id_to_idx,
    const std::unordered_set<Id>& rail_conn_ids,
    const std::vector<std::vector<std::size_t>>& adj,
    const LayoutConfig& cfg) {
  auto get_hint = [&](Id bid) -> BlockLayoutHint {
    const auto it = hints.find(bid);
    return (it != hints.end()) ? it->second : BlockLayoutHint{};
  };

  TrackBContractionState st;
  std::vector<std::size_t> inc_conn_cnt(n, 0);
  std::vector<bool> has_rail_conn(n, false);
  for (const auto& kv : conns) {
    const Conn& c = kv.second;
    const bool is_rail = rail_conn_ids.count(kv.first) > 0;
    const auto ita = id_to_idx.find(c.src);
    if (ita != id_to_idx.end()) {
      ++inc_conn_cnt[ita->second];
      if (is_rail) has_rail_conn[ita->second] = true;
    }
    const auto itb = id_to_idx.find(c.dst);
    if (itb != id_to_idx.end()) {
      ++inc_conn_cnt[itb->second];
      if (is_rail) has_rail_conn[itb->second] = true;
    }
  }

  // Only allow compact/slender 2-port devices (not large substation boxes)
  // to contract into branch chains so 2-pin substations remain hubs.
  st.is_chain_node.assign(n, false);
  for (std::size_t i = 0; i < n; ++i) {
    const Id bid = movable_ids[i];
    const BlockLayoutHint h = get_hint(bid);
    const Rect& r = blocks.at(bid).rect;
    const double rw =
        std::max(1.0, std::isfinite(r.r - r.l) ? (r.r - r.l) : 1.0);
    const double rh =
        std::max(1.0, std::isfinite(r.b - r.t) ? (r.b - r.t) : 1.0);
    const bool is_compact_two_port = (std::min(rw, rh) < 64.0);
    if (adj[i].size() == 2 && inc_conn_cnt[i] <= 2 && !has_rail_conn[i] &&
        blocks.at(bid).pins.size() <= 2 && is_compact_two_port && !h.locked &&
        !h.is_busbar && !h.allow_port_side_reassign &&
        h.electrical_role != ElectricalRole::kSource &&
        h.electrical_role != ElectricalRole::kGroundRef &&
        h.electrical_role != ElectricalRole::kPowerRail) {
      st.is_chain_node[i] = true;
    }
  }

  std::vector<ContractedChain> chains;
  std::vector<bool> chain_visited(n, false);
  for (std::size_t hu = 0; hu < n; ++hu) {
    if (st.is_chain_node[hu]) continue;
    for (std::size_t first_v : adj[hu]) {
      if (!st.is_chain_node[first_v] || chain_visited[first_v]) continue;
      std::vector<std::size_t> path;
      std::size_t prev = hu;
      std::size_t cur = first_v;
      bool valid_chain = true;
      while (cur < n && st.is_chain_node[cur]) {
        if (chain_visited[cur]) {
          valid_chain = false;
          break;
        }
        chain_visited[cur] = true;
        path.push_back(cur);
        const auto& nb = adj[cur];
        if (nb.size() != 2) {
          valid_chain = false;
          break;
        }
        const std::size_t nxt = (nb[0] == prev) ? nb[1] : nb[0];
        prev = cur;
        cur = nxt;
      }
      if (!valid_chain || cur == hu || st.is_chain_node[cur] || path.empty()) {
        for (std::size_t cn : path) {
          st.is_chain_node[cn] = false;
        }
        continue;
      }
      std::size_t a_hub = hu;
      std::size_t b_hub = cur;
      if (a_hub > b_hub) {
        std::swap(a_hub, b_hub);
        std::reverse(path.begin(), path.end());
      }
      chains.push_back({a_hub, b_hub, std::move(path)});
    }
  }
  for (std::size_t i = 0; i < n; ++i) {
    if (st.is_chain_node[i] && !chain_visited[i]) {
      st.is_chain_node[i] = false;
    }
  }

  std::size_t non_chain_cnt = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (!st.is_chain_node[i]) ++non_chain_cnt;
  }
  st.use_contraction = (non_chain_cnt >= 4 && chains.size() >= 8);
  if (!st.use_contraction) {
    std::fill(st.is_chain_node.begin(), st.is_chain_node.end(), false);
    chains.clear();
  }

  st.active_nodes.reserve(st.use_contraction ? non_chain_cnt : n);
  st.active_adj.resize(n);
  for (std::size_t i = 0; i < n; ++i) {
    if (!st.is_chain_node[i]) {
      st.active_nodes.push_back(i);
      for (std::size_t v : adj[i]) {
        if (!st.is_chain_node[v]) {
          st.active_adj[i].push_back(v);
        }
      }
    }
  }

  st.hub_wire_deg.assign(n, 0);
  st.max_incident_chain_span.assign(n, 0.0);
  double chain_span_sum = 0.0;
  if (st.use_contraction) {
    for (std::size_t u : st.active_nodes) {
      st.hub_wire_deg[u] = inc_conn_cnt[u];
    }
    for (ContractedChain& ch : chains) {
      st.active_adj[ch.hub_u].push_back(ch.hub_v);
      st.active_adj[ch.hub_v].push_back(ch.hub_u);
      double cspan = 0.0;
      for (std::size_t cn : ch.nodes) {
        const Rect& r = blocks.at(movable_ids[cn]).rect;
        const double rw =
            std::max(1.0, std::isfinite(r.r - r.l) ? (r.r - r.l) : 1.0);
        const double rh =
            std::max(1.0, std::isfinite(r.b - r.t) ? (r.b - r.t) : 1.0);
        cspan += std::max(rw, rh);
      }
      chain_span_sum += cspan;
      st.max_incident_chain_span[ch.hub_u] =
          std::max(st.max_incident_chain_span[ch.hub_u], cspan);
      st.max_incident_chain_span[ch.hub_v] =
          std::max(st.max_incident_chain_span[ch.hub_v], cspan);
      st.bundles[{ch.hub_u, ch.hub_v}].push_back(std::move(ch));
    }
    for (auto& bkv : st.bundles) {
      std::sort(bkv.second.begin(), bkv.second.end(),
                [](const ContractedChain& a, const ContractedChain& b) {
                  return a.nodes.front() < b.nodes.front();
                });
    }
  }
  for (std::size_t u : st.active_nodes) {
    std::sort(st.active_adj[u].begin(), st.active_adj[u].end());
    st.active_adj[u].erase(
        std::unique(st.active_adj[u].begin(), st.active_adj[u].end()),
        st.active_adj[u].end());
  }

  double span_sum = 0.0;
  for (std::size_t u : st.active_nodes) {
    const Rect& r = blocks.at(movable_ids[u]).rect;
    const double rw =
        std::max(1.0, std::isfinite(r.r - r.l) ? (r.r - r.l) : 1.0);
    const double rh =
        std::max(1.0, std::isfinite(r.b - r.t) ? (r.b - r.t) : 1.0);
    span_sum += std::max(rw, rh);
  }
  const double avg_span =
      span_sum /
      static_cast<double>(std::max<std::size_t>(1, st.active_nodes.size()));
  const double obs_buf = std::max(0.0, cfg.obstacle_buffer);
  st.ideal_len = avg_span + std::max(cfg.base_col_gap, 2.0 * obs_buf + 28.0);
  if (st.use_contraction && !st.bundles.empty()) {
    const double avg_chain_span =
        chain_span_sum /
        static_cast<double>(std::max<std::size_t>(1, chains.size()));
    const double avg_mult =
        static_cast<double>(chains.size()) /
        static_cast<double>(std::max<std::size_t>(1, st.bundles.size()));
    const double corridor_gap =
        std::max(cfg.base_col_gap, 2.0 * obs_buf + 48.0);
    st.ideal_len = avg_span + avg_chain_span + 2.0 * corridor_gap +
                   16.0 * std::max(0.0, avg_mult - 1.0);
  }
  return st;
}

void ExpandTrackBContractedChains(
    std::size_t n, const TrackBContractionState& st,
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::size_t>& id_to_idx,
    const LayoutConfig& cfg, std::vector<std::pair<Id, Rect>>* placed) {
  if (!st.use_contraction || !placed) {
    return;
  }
  auto get_hint = [&](Id bid) -> BlockLayoutHint {
    const auto it = hints.find(bid);
    return (it != hints.end()) ? it->second : BlockLayoutHint{};
  };

  std::unordered_map<Id, BlockLayoutHint> hub_hints;
  hub_hints.reserve(st.active_nodes.size());
  for (std::size_t u : st.active_nodes) {
    const Id bid = movable_ids[u];
    BlockLayoutHint hh = get_hint(bid);
    const double c_pad =
        std::clamp(26.0 + 3.0 * static_cast<double>(st.hub_wire_deg[u]) +
                       0.35 * st.max_incident_chain_span[u],
                   32.0, 115.0);
    hh.label_left_pad = std::max(hh.label_left_pad, c_pad);
    hh.label_right_pad = std::max(hh.label_right_pad, c_pad);
    hh.label_top_pad = std::max(hh.label_top_pad, c_pad);
    hh.label_bottom_pad = std::max(hh.label_bottom_pad, c_pad);
    hub_hints.emplace(bid, std::move(hh));
  }
  RemoveOverlapsVpsc2D(placed, hub_hints, cfg);

  std::vector<double> hub_cx(n, 0.0);
  std::vector<double> hub_cy(n, 0.0);
  for (const auto& kv : *placed) {
    const auto it = id_to_idx.find(kv.first);
    if (it != id_to_idx.end()) {
      const Rect& r = kv.second;
      hub_cx[it->second] = r.l + 0.5 * (r.r - r.l);
      hub_cy[it->second] = r.t + 0.5 * (r.b - r.t);
    }
  }
  for (const auto& bkv : st.bundles) {
    const std::size_t hu = bkv.first.first;
    const std::size_t hv = bkv.first.second;
    const auto& bchains = bkv.second;
    const double dx = hub_cx[hv] - hub_cx[hu];
    const double dy = hub_cy[hv] - hub_cy[hu];
    const double dist = std::hypot(dx, dy);
    double tx = 1.0;
    double ty = 0.0;
    if (dist > 1e-6 && std::isfinite(dist)) {
      tx = dx / dist;
      ty = dy / dist;
    }
    const double nx = -ty;
    const double ny = tx;
    double max_cross_thick = 44.0;
    for (const ContractedChain& ch : bchains) {
      for (std::size_t cn : ch.nodes) {
        const Rect& orig = blocks.at(movable_ids[cn]).rect;
        const double rw =
            std::max(1.0, std::isfinite(orig.r - orig.l) ? (orig.r - orig.l) : 1.0);
        const double rh =
            std::max(1.0, std::isfinite(orig.b - orig.t) ? (orig.b - orig.t) : 1.0);
        max_cross_thick = std::max(max_cross_thick, std::min(rw, rh) + 26.0);
      }
    }
    const std::size_t c_cnt = bchains.size();
    for (std::size_t r = 0; r < c_cnt; ++r) {
      const double lat =
          (static_cast<double>(r) - 0.5 * static_cast<double>(c_cnt - 1)) *
          max_cross_thick;
      const auto& cnodes = bchains[r].nodes;
      const std::size_t k_cnt = cnodes.size();
      for (std::size_t j = 0; j < k_cnt; ++j) {
        const std::size_t cn = cnodes[j];
        const Id bid = movable_ids[cn];
        const Rect& orig = blocks.at(bid).rect;
        const double rw =
            std::max(1.0, std::isfinite(orig.r - orig.l) ? (orig.r - orig.l) : 1.0);
        const double rh =
            std::max(1.0, std::isfinite(orig.b - orig.t) ? (orig.b - orig.t) : 1.0);
        const double t =
            static_cast<double>(j + 1u) / static_cast<double>(k_cnt + 1u);
        const double cx_p = hub_cx[hu] + t * dx + lat * nx;
        const double cy_p = hub_cy[hu] + t * dy + lat * ny;
        const double nl = SnapVal(cx_p - 0.5 * rw, cfg.grid_snap);
        const double nt = SnapVal(cy_p - 0.5 * rh, cfg.grid_snap);
        if (std::isfinite(nl) && std::isfinite(nt)) {
          placed->emplace_back(bid, Rect{nl, nt, nl + rw, nt + rh});
        } else {
          placed->emplace_back(bid, Rect{0.0, 0.0, rw, rh});
        }
      }
    }
  }
}

}  // namespace

// Track B: Sparse Pivot Stress + Electrical-Only DC Potential Y Soft Anchoring
// + 2D VPSC Overlap Removal.
void PlaceSparsePivotStressTrackB(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<EquipotentialNet>& nets, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects, Rect orig_bbox, bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out) {
  const std::size_t n = movable_ids.size();
  auto get_hint = [&](Id bid) -> BlockLayoutHint {
    const auto it = hints.find(bid);
    return (it != hints.end()) ? it->second : BlockLayoutHint{};
  };

  std::unordered_map<Id, std::size_t> id_to_idx;
  id_to_idx.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    id_to_idx.emplace(movable_ids[i], i);
  }

  std::vector<std::vector<std::size_t>> adj(n);
  auto add_edge = [&](Id a, Id b) {
    if (a == b) return;
    const auto ita = id_to_idx.find(a);
    const auto itb = id_to_idx.find(b);
    if (ita == id_to_idx.end() || itb == id_to_idx.end()) return;
    adj[ita->second].push_back(itb->second);
    adj[itb->second].push_back(ita->second);
  };

  std::unordered_set<Id> rail_conn_ids;
  for (const EquipotentialNet& net : nets) {
    if (net.is_rail) {
      rail_conn_ids.insert(net.conn_ids.begin(), net.conn_ids.end());
      continue;
    }
    if (net.terminals.size() >= 2) {
      std::vector<Id> uniq_blks;
      uniq_blks.reserve(net.terminals.size());
      for (const TerminalRef& tr : net.terminals) {
        if (id_to_idx.count(tr.block_id)) {
          uniq_blks.push_back(tr.block_id);
        }
      }
      std::sort(uniq_blks.begin(), uniq_blks.end());
      uniq_blks.erase(std::unique(uniq_blks.begin(), uniq_blks.end()),
                      uniq_blks.end());
      if (uniq_blks.size() >= 3 && uniq_blks.size() <= 8) {
        for (std::size_t i = 0; i < uniq_blks.size(); ++i) {
          for (std::size_t j = i + 1; j < uniq_blks.size(); ++j) {
            add_edge(uniq_blks[i], uniq_blks[j]);
          }
        }
      } else if (uniq_blks.size() >= 2) {
        const Id anchor_blk = uniq_blks.front();
        for (std::size_t i = 1; i < uniq_blks.size(); ++i) {
          add_edge(anchor_blk, uniq_blks[i]);
        }
      }
    }
  }
  for (const auto& kv : conns) {
    if (!rail_conn_ids.count(kv.first)) {
      add_edge(kv.second.src, kv.second.dst);
    }
  }
  for (auto& nbrs : adj) {
    std::sort(nbrs.begin(), nbrs.end());
    nbrs.erase(std::unique(nbrs.begin(), nbrs.end()), nbrs.end());
  }

  struct PinEdge {
    std::size_t nbr = 0;
    double dx = 0.0;
    double dy = 0.0;
  };
  std::vector<std::vector<PinEdge>> pin_edges(n);
  auto pin_unit_vec = [](unsigned dir, double* ux, double* uy) {
    switch (dir) {
      case kRight: *ux = 1.0; *uy = 0.0; break;
      case kLeft: *ux = -1.0; *uy = 0.0; break;
      case kDown: *ux = 0.0; *uy = 1.0; break;
      case kUp: *ux = 0.0; *uy = -1.0; break;
      default: *ux = 0.0; *uy = 0.0; break;
    }
  };
  std::vector<const Conn*> sorted_conns;
  sorted_conns.reserve(conns.size());
  for (const auto& kv : conns) {
    if (!rail_conn_ids.count(kv.first)) {
      sorted_conns.push_back(&kv.second);
    }
  }
  std::sort(sorted_conns.begin(), sorted_conns.end(),
            [](const Conn* a, const Conn* b) { return a->id < b->id; });
  for (const Conn* c_ptr : sorted_conns) {
    const Conn& c = *c_ptr;
    if (c.src == c.dst) continue;
    const auto ita = id_to_idx.find(c.src);
    const auto itb = id_to_idx.find(c.dst);
    if (ita == id_to_idx.end() || itb == id_to_idx.end()) continue;
    const Pin* sp = FindPinPtr(blocks.at(c.src), c.sp);
    const Pin* dp = FindPinPtr(blocks.at(c.dst), c.dp);
    const bool src_pin_fixed =
        !cfg.auto_rotate_physical_components || get_hint(c.src).orientation_locked;
    const bool dst_pin_fixed =
        !cfg.auto_rotate_physical_components || get_hint(c.dst).orientation_locked;
    if (sp && src_pin_fixed) {
      double ux = 0.0, uy = 0.0;
      pin_unit_vec(PrimaryPinDir(sp->dirs), &ux, &uy);
      pin_edges[ita->second].push_back({itb->second, ux, uy});
    }
    if (dp && dst_pin_fixed) {
      double ux = 0.0, uy = 0.0;
      pin_unit_vec(PrimaryPinDir(dp->dirs), &ux, &uy);
      pin_edges[itb->second].push_back({ita->second, ux, uy});
    }
  }

  const TrackBContractionState cstate =
      BuildTrackBChainContraction(n, movable_ids, blocks, conns, hints,
                                  id_to_idx, rail_conn_ids, adj, cfg);
  const bool use_contraction = cstate.use_contraction;
  const auto& active_nodes = cstate.active_nodes;
  const auto& active_adj = cstate.active_adj;
  const double ideal_len = cstate.ideal_len;

  std::vector<double> pos_x(n, 0.0);
  std::vector<double> pos_y(n, 0.0);
  std::vector<bool> vis(n, false);
  std::vector<int> local_idx(n, -1);
  std::vector<std::vector<std::size_t>> components;

  for (std::size_t seed : active_nodes) {
    if (vis[seed]) continue;
    std::vector<std::size_t> comp;
    std::queue<std::size_t> q;
    vis[seed] = true;
    q.push(seed);
    while (!q.empty()) {
      const std::size_t u = q.front();
      q.pop();
      comp.push_back(u);
      for (std::size_t v : active_adj[u]) {
        if (!vis[v]) {
          vis[v] = true;
          q.push(v);
        }
      }
    }
    std::sort(comp.begin(), comp.end());
    const std::size_t m = comp.size();
    for (std::size_t i = 0; i < m; ++i) {
      local_idx[comp[i]] = static_cast<int>(i);
    }

    if (m == 1) {
      pos_x[comp[0]] = 0.0;
      pos_y[comp[0]] = 0.0;
    } else if (m == 2) {
      pos_x[comp[0]] = -0.5 * ideal_len;
      pos_y[comp[0]] = 0.0;
      pos_x[comp[1]] = 0.5 * ideal_len;
      pos_y[comp[1]] = 0.0;
    } else {
      const std::size_t max_pivots =
          (m > 1000) ? 16 : (use_contraction ? std::min<std::size_t>(m, 40) : 50);
      std::size_t first_piv = 0;
      bool comp_has_reassign_hub = false;
      for (std::size_t i = 0; i < m; ++i) {
        const BlockLayoutHint h = get_hint(movable_ids[comp[i]]);
        if (h.allow_port_side_reassign) {
          comp_has_reassign_hub = true;
        }
        if (first_piv == 0 &&
            h.physical_domain == LayoutPhysicalDomain::kElectrical &&
            h.electrical_role == ElectricalRole::kSource) {
          first_piv = i;
        }
      }

      electrical_detail::PivotMdsProblem prob;
      std::vector<double> cx, cy;
      electrical_detail::ComputePivotMdsInit(
          comp, local_idx, active_adj, first_piv, max_pivots, ideal_len,
          /*avoid_quadratic_bow=*/use_contraction, &prob, &cx, &cy);

      // Normalize PivotMDS embedding scale before Stress Majorization.
      double edge_len_sum = 0.0;
      std::size_t edge_cnt = 0;
      for (std::size_t i = 0; i < m; ++i) {
        for (std::size_t gv : active_adj[comp[i]]) {
          const std::size_t j = static_cast<std::size_t>(local_idx[gv]);
          if (i < j) {
            const double d2 = (cx[i] - cx[j]) * (cx[i] - cx[j]) +
                              (cy[i] - cy[j]) * (cy[i] - cy[j]);
            if (std::isfinite(d2) && d2 > 1e-12) {
              edge_len_sum += std::sqrt(d2);
              ++edge_cnt;
            }
          }
        }
      }
      if (edge_cnt > 0 && edge_len_sum > 1e-6) {
        const double avg_e = edge_len_sum / static_cast<double>(edge_cnt);
        const double scale = ideal_len / avg_e;
        if (std::isfinite(scale) && scale > 0.0) {
          for (std::size_t i = 0; i < m; ++i) {
            cx[i] *= scale;
            cy[i] *= scale;
          }
        }
      }

      const int stress_iters =
          (m > 1000) ? 8 : (use_contraction ? 28 : 20);
      electrical_detail::RunPivotStressIterations(
          comp, local_idx, active_adj, prob, ideal_len, stress_iters, &cx, &cy,
          nullptr);

      if (use_contraction || comp_has_reassign_hub || m >= 16) {
        const double target_ar =
            (cfg.target_component_aspect_ratio > 0.0)
                ? cfg.target_component_aspect_ratio
                : 1.6;
        BalanceEmbeddingAspectRatio(comp, local_idx, active_adj, prob,
                                    ideal_len, target_ar, &cx, &cy);
      }

      // Rigid 8-symmetry port-facing alignment on the component embedding
      // (skipped when multi-port hubs will reassign their ports directly).
      if (!comp_has_reassign_hub) {
        double mean_x = 0.0, mean_y = 0.0;
        double orig_mx = 0.0, orig_my = 0.0;
        std::vector<double> ox(m, 0.0), oy(m, 0.0);
        for (std::size_t i = 0; i < m; ++i) {
          mean_x += cx[i];
          mean_y += cy[i];
          const Rect& r = blocks.at(movable_ids[comp[i]]).rect;
          ox[i] = 0.5 * (r.l + r.r);
          oy[i] = 0.5 * (r.t + r.b);
          orig_mx += ox[i];
          orig_my += oy[i];
        }
        mean_x /= static_cast<double>(m);
        mean_y /= static_cast<double>(m);
        orig_mx /= static_cast<double>(m);
        orig_my /= static_cast<double>(m);

        auto apply_sym = [](double dx, double dy, bool flip_x, int rot,
                            double* tx, double* ty) {
          const double fx = flip_x ? -dx : dx;
          const double fy = dy;
          switch (rot) {
            case 0: *tx = fx; *ty = fy; break;
            case 1: *tx = -fy; *ty = fx; break;
            case 2: *tx = -fx; *ty = -fy; break;
            default: *tx = fy; *ty = -fx; break;
          }
        };

        std::vector<double> tx(m), ty(m);
        bool best_flip = false;
        int best_rot = 0;
        double best_score = -1e30;
        const double mm_norm =
            std::max(1.0, ideal_len * ideal_len * static_cast<double>(m));

        for (int f = 0; f < 2; ++f) {
          const bool flip_x = (f == 1);
          for (int rot = 0; rot < 4; ++rot) {
            double mm_corr = 0.0;
            for (std::size_t i = 0; i < m; ++i) {
              apply_sym(cx[i] - mean_x, cy[i] - mean_y, flip_x, rot, &tx[i],
                        &ty[i]);
              mm_corr += tx[i] * (ox[i] - orig_mx) + ty[i] * (oy[i] - orig_my);
            }
            double port_score = 0.0;
            for (std::size_t i = 0; i < m; ++i) {
              for (const PinEdge& pe : pin_edges[comp[i]]) {
                const int lj = local_idx[pe.nbr];
                if (lj < 0) continue;
                const double vx = tx[static_cast<std::size_t>(lj)] - tx[i];
                const double vy = ty[static_cast<std::size_t>(lj)] - ty[i];
                const double len = std::sqrt(vx * vx + vy * vy);
                if (len > 1e-6 && std::isfinite(len)) {
                  const double proj = (pe.dx * vx + pe.dy * vy) / len;
                  if (std::abs(proj) >= 0.25) {
                    port_score += proj;
                  }
                }
              }
            }
            const double total_score = port_score + 0.05 * (mm_corr / mm_norm);
            if (total_score > best_score) {
              best_score = total_score;
              best_flip = flip_x;
              best_rot = rot;
            }
          }
        }

        for (std::size_t i = 0; i < m; ++i) {
          double rx = 0.0, ry = 0.0;
          apply_sym(cx[i] - mean_x, cy[i] - mean_y, best_flip, best_rot, &rx,
                    &ry);
          cx[i] = mean_x + rx;
          cy[i] = mean_y + ry;
        }
      }

      for (std::size_t i = 0; i < m; ++i) {
        pos_x[comp[i]] = cx[i];
        pos_y[comp[i]] = cy[i];
      }
    }

    for (std::size_t g_idx : comp) {
      local_idx[g_idx] = -1;
    }
    components.push_back(std::move(comp));
  }

  // 3. Electrical-Only DC Potential Y-Axis Soft Anchoring.
  std::vector<bool> is_elec_node(n, false);
  bool has_any_elec = false;
  for (std::size_t i = 0; i < n; ++i) {
    const BlockLayoutHint h = get_hint(movable_ids[i]);
    if (SupportsElectricalPotentialAnchoring(h.physical_domain) &&
        !IsNonElectricalPhysicalDomain(h.secondary_physical_domain)) {
      is_elec_node[i] = true;
      has_any_elec = true;
    }
  }
  for (const auto& kv : conns) {
    const auto ehit = edge_hints.find(kv.first);
    if (ehit == edge_hints.end()) continue;
    if (SupportsElectricalPotentialAnchoring(ehit->second.physical_domain)) {
      const auto ia = id_to_idx.find(kv.second.src);
      const auto ib = id_to_idx.find(kv.second.dst);
      if (ia != id_to_idx.end()) {
        const BlockLayoutHint hs = get_hint(kv.second.src);
        if (!IsNonElectricalPhysicalDomain(hs.physical_domain) &&
            !IsNonElectricalPhysicalDomain(hs.secondary_physical_domain)) {
          is_elec_node[ia->second] = true;
          has_any_elec = true;
        }
      }
      if (ib != id_to_idx.end()) {
        const BlockLayoutHint hd = get_hint(kv.second.dst);
        if (!IsNonElectricalPhysicalDomain(hd.physical_domain) &&
            !IsNonElectricalPhysicalDomain(hd.secondary_physical_domain)) {
          is_elec_node[ib->second] = true;
          has_any_elec = true;
        }
      }
    }
  }

  if (has_any_elec) {
    struct CondEdge {
      std::size_t to = 0;
      double g = 0.0;
    };
    std::vector<std::vector<CondEdge>> cond_adj(n);
    std::vector<double> anchor_g(n, 1e-3);
    std::vector<double> anchor_gv(n, 1e-3 * 0.5);

    auto add_cond = [&](std::size_t u, std::size_t v, double g) {
      if (u == v || !is_elec_node[u] || !is_elec_node[v]) return;
      cond_adj[u].push_back({v, g});
      cond_adj[v].push_back({u, g});
    };

    for (const auto& kv : conns) {
      if (rail_conn_ids.count(kv.first)) continue;
      const auto ia = id_to_idx.find(kv.second.src);
      const auto ib = id_to_idx.find(kv.second.dst);
      if (ia != id_to_idx.end() && ib != id_to_idx.end()) {
        add_cond(ia->second, ib->second, 1.0);
      }
    }

    std::vector<std::size_t> barrier_nodes;
    for (std::size_t i = 0; i < n; ++i) {
      if (!is_elec_node[i]) continue;
      const BlockLayoutHint h = get_hint(movable_ids[i]);
      if (h.electrical_role == ElectricalRole::kIsolationBarrier) {
        barrier_nodes.push_back(i);
        for (std::size_t a = 0; a < adj[i].size(); ++a) {
          for (std::size_t b = a + 1; b < adj[i].size(); ++b) {
            add_cond(adj[i][a], adj[i][b], 1e-3);
          }
        }
      }
      if (h.electrical_role == ElectricalRole::kPowerRail ||
          h.electrical_role == ElectricalRole::kSource) {
        anchor_g[i] += 2.0;
        anchor_gv[i] += 2.0 * 1.0;
      } else if (h.electrical_role == ElectricalRole::kGroundRef) {
        anchor_g[i] += 2.0;
        anchor_gv[i] += 2.0 * 0.0;
      }
    }
    for (std::size_t bi = 1; bi < barrier_nodes.size(); ++bi) {
      add_cond(barrier_nodes[0], barrier_nodes[bi], 1e-3);
    }

    for (const EquipotentialNet& net : nets) {
      if (!net.is_rail || !SupportsElectricalPotentialAnchoring(net.domain)) {
        continue;
      }
      if (!net.is_power_rail && !net.is_ground_rail) continue;
      const double target_v = net.is_power_rail ? 1.0 : 0.0;
      for (const TerminalRef& tr : net.terminals) {
        const auto it = id_to_idx.find(tr.block_id);
        if (it != id_to_idx.end() && is_elec_node[it->second]) {
          anchor_g[it->second] += 2.0;
          anchor_gv[it->second] += 2.0 * target_v;
        }
      }
    }

    std::vector<double> potential(n, 0.5);
    for (int iter = 0; iter < 30; ++iter) {
      for (std::size_t i = 0; i < n; ++i) {
        if (!is_elec_node[i]) continue;
        double num = anchor_gv[i];
        double den = anchor_g[i];
        for (const CondEdge& ce : cond_adj[i]) {
          num += ce.g * potential[ce.to];
          den += ce.g;
        }
        const double v = (den > 1e-12) ? (num / den) : 0.5;
        potential[i] = std::isfinite(v) ? std::clamp(v, 0.0, 1.0) : 0.5;
      }
    }

    for (const auto& comp : components) {
      double min_v = 1.0, max_v = 0.0;
      double min_y = std::numeric_limits<double>::max();
      double max_y = std::numeric_limits<double>::lowest();
      std::size_t elec_cnt = 0;
      for (std::size_t u : comp) {
        min_y = std::min(min_y, pos_y[u]);
        max_y = std::max(max_y, pos_y[u]);
        if (is_elec_node[u]) {
          min_v = std::min(min_v, potential[u]);
          max_v = std::max(max_v, potential[u]);
          ++elec_cnt;
        }
      }
      if (elec_cnt == 0 || (max_v - min_v) <= 1e-3) continue;
      const double y_span = std::max(
          max_y - min_y,
          ideal_len * static_cast<double>(
                          std::max<std::size_t>(2, comp.size() / 2)));
      const double y_mid = 0.5 * (min_y + max_y);
      const double v_mid = 0.5 * (min_v + max_v);
      double corr_y = 0.0;
      for (std::size_t u : comp) {
        if (is_elec_node[u]) {
          corr_y += (pos_y[u] - y_mid) * (potential[u] - v_mid);
        }
      }
      if (corr_y > 1e-6) {
        for (std::size_t u : comp) {
          pos_y[u] = 2.0 * y_mid - pos_y[u];
        }
      }
      const double y_top = y_mid - 0.5 * y_span;
      const double y_bot = y_mid + 0.5 * y_span;
      for (std::size_t u : comp) {
        if (!is_elec_node[u]) continue;
        const double v_norm =
            std::clamp((potential[u] - min_v) / (max_v - min_v), 0.0, 1.0);
        const double y_target = y_bot - v_norm * (y_bot - y_top);
        pos_y[u] = 0.65 * pos_y[u] + 0.35 * y_target;
      }
    }
  }

  // 4. Pack disconnected components cleanly into 2D shelves, then run 2D VPSC.
  struct CompBox {
    std::size_t idx = 0;
    double l = 0.0;
    double t = 0.0;
    double w = 0.0;
    double h = 0.0;
    int rail_band = 0;
  };
  std::vector<CompBox> cboxes(components.size());
  std::vector<std::size_t> top_rail_comps;
  std::vector<std::size_t> main_comps;
  std::vector<std::size_t> bot_rail_comps;
  double total_area = 0.0;
  for (std::size_t ci = 0; ci < components.size(); ++ci) {
    double cl = std::numeric_limits<double>::max();
    double ct = std::numeric_limits<double>::max();
    double cr = std::numeric_limits<double>::lowest();
    double cb = std::numeric_limits<double>::lowest();
    for (std::size_t u : components[ci]) {
      const Rect& r = blocks.at(movable_ids[u]).rect;
      const double raw_w = r.r - r.l;
      const double raw_ht = r.b - r.t;
      const double w = std::max(1.0, std::isfinite(raw_w) ? raw_w : 1.0);
      const double ht = std::max(1.0, std::isfinite(raw_ht) ? raw_ht : 1.0);
      cl = std::min(cl, pos_x[u] - 0.5 * w);
      cr = std::max(cr, pos_x[u] + 0.5 * w);
      ct = std::min(ct, pos_y[u] - 0.5 * ht);
      cb = std::max(cb, pos_y[u] + 0.5 * ht);
    }
    const double cw = std::max(1.0, cr - cl);
    const double ch = std::max(1.0, cb - ct);
    int band = 0;
    if (components[ci].size() == 1) {
      const std::size_t u = components[ci][0];
      if (is_elec_node[u]) {
        const ElectricalRole role = get_hint(movable_ids[u]).electrical_role;
        if (role == ElectricalRole::kPowerRail) {
          band = -1;
        } else if (role == ElectricalRole::kGroundRef) {
          band = 1;
        }
      }
    }
    cboxes[ci] = {ci, cl, ct, cw, ch, band};
    if (band < 0) {
      top_rail_comps.push_back(ci);
    } else if (band > 0) {
      bot_rail_comps.push_back(ci);
    } else {
      main_comps.push_back(ci);
      total_area += (cw + cfg.component_gap) * (ch + cfg.component_gap);
    }
  }
  if (main_comps.empty() && (!top_rail_comps.empty() || !bot_rail_comps.empty())) {
    total_area = std::max(1.0, total_area);
  }

  const double comp_gap = std::max(cfg.component_gap, 48.0);
  const double target_ratio = (cfg.target_component_aspect_ratio > 0.0)
                                  ? cfg.target_component_aspect_ratio
                                  : 1.6;
  const double shelf_max_w =
      std::max(400.0, std::sqrt(std::max(1.0, total_area) * target_ratio));

  std::vector<std::pair<Id, Rect>> placed;
  placed.reserve(n);
  auto place_comp_at = [&](const CompBox& cb, double dst_x, double dst_y) {
    const double off_x = dst_x - cb.l;
    const double off_y = dst_y - cb.t;
    for (std::size_t u : components[cb.idx]) {
      const Id bid = movable_ids[u];
      const Rect& orig = blocks.at(bid).rect;
      const double raw_w = orig.r - orig.l;
      const double raw_ht = orig.b - orig.t;
      const double w = std::max(1.0, std::isfinite(raw_w) ? raw_w : 1.0);
      const double ht = std::max(1.0, std::isfinite(raw_ht) ? raw_ht : 1.0);
      const double nl = pos_x[u] + off_x - 0.5 * w;
      const double nt = pos_y[u] + off_y - 0.5 * ht;
      if (std::isfinite(nl) && std::isfinite(nt)) {
        placed.emplace_back(bid, Rect{nl, nt, nl + w, nt + ht});
      } else {
        placed.emplace_back(bid, Rect{0.0, 0.0, w, ht});
      }
    }
  };

  std::vector<electrical_detail::ShelfBox2D> main_shelf_boxes;
  main_shelf_boxes.reserve(main_comps.size());
  for (std::size_t ci : main_comps) {
    main_shelf_boxes.push_back({ci, cboxes[ci].w, cboxes[ci].h});
  }
  std::vector<electrical_detail::ShelfPlacement2D> shelf_placements;
  double main_max_w = 0.0;
  double main_bottom = 0.0;
  electrical_detail::PackComponentBoxes2DShelf(
      main_shelf_boxes, shelf_max_w, comp_gap, /*grid_snap=*/0.0,
      /*wrap_before_place=*/true, &shelf_placements, &main_max_w, &main_bottom);
  for (const auto& sp : shelf_placements) {
    place_comp_at(cboxes[sp.index], sp.x, sp.y);
  }

  if (!top_rail_comps.empty()) {
    double row_w = 0.0;
    double top_h = 0.0;
    for (std::size_t i = 0; i < top_rail_comps.size(); ++i) {
      row_w += cboxes[top_rail_comps[i]].w + (i > 0 ? comp_gap : 0.0);
      top_h = std::max(top_h, cboxes[top_rail_comps[i]].h);
    }
    double rx = std::max(0.0, 0.5 * (main_max_w - row_w));
    const double ry = -(top_h + comp_gap);
    for (std::size_t ci : top_rail_comps) {
      place_comp_at(cboxes[ci], rx, ry);
      rx += cboxes[ci].w + comp_gap;
    }
  }
  if (!bot_rail_comps.empty()) {
    double row_w = 0.0;
    for (std::size_t i = 0; i < bot_rail_comps.size(); ++i) {
      row_w += cboxes[bot_rail_comps[i]].w + (i > 0 ? comp_gap : 0.0);
    }
    double rx = std::max(0.0, 0.5 * (main_max_w - row_w));
    const double ry = main_bottom + comp_gap;
    for (std::size_t ci : bot_rail_comps) {
      place_comp_at(cboxes[ci], rx, ry);
      rx += cboxes[ci].w + comp_gap;
    }
  }

  // Re-expand contracted series chains along hub-to-hub segments and finish
  // with 2D VPSC overlap removal to enforce obstacle clearance.
  ExpandTrackBContractedChains(n, cstate, movable_ids, blocks, hints, id_to_idx,
                               cfg, &placed);

  RemoveOverlapsVpsc2D(&placed, hints, cfg);

  electrical_detail::RecenterPlacedBlocks(&placed, orig_bbox, has_orig_bbox,
                                          cfg.grid_snap);

  if (!locked_rects.empty()) {
    (void)ResolvePartialLayoutAgainstFixedObstacles(&placed, nullptr,
                                                    locked_rects, cfg);
  }
  *placed_blocks_out = std::move(placed);
}

}  // namespace electrical_detail
}  // namespace localroute
