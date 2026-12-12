// Stage 3-4 of the layered layout pipeline: barycenter crossing reduction,
// iterative Brandes-Kopf Y placement, and fixed-obstacle overlap resolution.
// See docs/guide/08_layered_auto_arrange.md

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "layered_layout_internal.h"

namespace localroute {
namespace layered_detail {
namespace {

double QuantizeSortKey(double v, double scale) {
  if (!std::isfinite(v)) {
    return 0.0;
  }
  return std::floor(v * scale + 0.5);
}

class FenwickTree {
 public:
  explicit FenwickTree(std::size_t n) : bit_(n + 1, 0) {}

  void Add(std::size_t idx_1based, std::size_t delta) {
    for (std::size_t i = idx_1based; i < bit_.size(); i += i & (~i + 1)) {
      bit_[i] += delta;
    }
  }

  std::size_t Query(std::size_t idx_1based) const {
    std::size_t sum = 0;
    for (std::size_t i = idx_1based; i > 0; i -= i & (~i + 1)) {
      sum += bit_[i];
    }
    return sum;
  }

 private:
  std::vector<std::size_t> bit_;
};

// Maps E/W/N/S port positions into a collision-free virtual Y sort key on
// [~ -0.45 .. +0.45] around the node center order, keeping North ports above
// E/W ports and South ports below E/W ports, with distinct North/South X
// positions strictly separated.
double ComputePortOrderBias(int ns_side, double pin_x, double pin_y,
                            bool exiting_to_right) {
  if (ns_side < 0) {
    const double x_key = exiting_to_right ? (1.0 - pin_x) : pin_x;
    return -0.25 - 0.2 * std::clamp(x_key, 0.0, 1.0);
  }
  if (ns_side > 0) {
    const double x_key = exiting_to_right ? (1.0 - pin_x) : pin_x;
    return 0.25 + 0.2 * std::clamp(x_key, 0.0, 1.0);
  }
  return 0.2 * (std::clamp(pin_y, 0.0, 1.0) - 0.5);
}

double ComputePortLocalSortKey(int ns_side, double pin_x, double pin_y,
                               bool exiting_to_right) {
  if (ns_side < 0) {
    const double x_key = exiting_to_right ? (1.0 - pin_x) : pin_x;
    return -1.0 - std::clamp(x_key, 0.0, 1.0);
  }
  if (ns_side > 0) {
    const double x_key = exiting_to_right ? (1.0 - pin_x) : pin_x;
    return 2.0 + std::clamp(x_key, 0.0, 1.0);
  }
  return std::clamp(pin_y, 0.0, 1.0);
}

// Computes Brandes-Walter-Zink (2020 errata Alg. 3a + Alg. 3b) + Ruegg (GD
// 2015) port-aware horizontal/vertical alignment for one of the 4 passes.
std::vector<double> RunBrandesKopfPass(
    const std::vector<LayeredNode>& lnodes,
    const std::vector<std::vector<std::size_t>>& layers,
    const std::vector<SegEdge>& seg_edges,
    const std::vector<std::vector<std::size_t>>& in_segs,
    const std::vector<std::vector<std::size_t>>& out_segs,
    const std::vector<bool>& type1_conflict, double row_gap,
    bool align_from_left, bool dir_down, bool prefer_top_bias) {
  const std::size_t n = lnodes.size();
  const std::size_t num_layers = layers.size();
  std::vector<double> occ_t_out(n, 0.0);
  if (n == 0 || num_layers == 0) {
    return occ_t_out;
  }

  // Pass-local ordering (reversed within each layer when !dir_down).
  std::vector<std::vector<std::size_t>> pass_layers(num_layers);
  std::vector<std::size_t> pass_order(n, 0);
  for (std::size_t l = 0; l < num_layers; ++l) {
    const auto& src = layers[l];
    pass_layers[l].resize(src.size());
    for (std::size_t i = 0; i < src.size(); ++i) {
      const std::size_t nid = dir_down ? src[i] : src[src.size() - 1 - i];
      pass_layers[l][i] = nid;
      pass_order[nid] = i;
    }
  }

  auto real_port_off = [&](std::size_t nid, double pin_y) -> double {
    const LayeredNode& ln = lnodes[nid];
    return ln.is_dummy ? (ln.occ_h * 0.5) : (ln.top_ext + pin_y * ln.height);
  };
  auto pass_port_off = [&](std::size_t nid, double pin_y) -> double {
    const double roff = real_port_off(nid, pin_y);
    return dir_down ? roff : (lnodes[nid].occ_h - roff);
  };

  // Phase 1: Vertical Alignment (Alg. 2) with Ruegg inner_shift.
  std::vector<std::size_t> root(n);
  std::vector<std::size_t> align(n);
  std::vector<double> inner_shift(n, 0.0);
  for (std::size_t i = 0; i < n; ++i) {
    root[i] = i;
    align[i] = i;
  }

  auto is_alignable_edge = [&](std::size_t si) -> bool {
    if (type1_conflict[si]) {
      return false;
    }
    const SegEdge& se = seg_edges[si];
    if (se.left_ns_side != 0 || se.right_ns_side != 0) {
      return false;
    }
    if (lnodes[se.left_lnode].is_feedback !=
        lnodes[se.right_lnode].is_feedback) {
      return false;
    }
    return true;
  };

  if (align_from_left) {
    for (std::size_t l = 1; l < num_layers; ++l) {
      int r_prev = -1;
      for (std::size_t idx = 0; idx < pass_layers[l].size(); ++idx) {
        const std::size_t v = pass_layers[l][idx];
        std::vector<std::pair<std::size_t, std::size_t>>
            cands;  // (nbr_ord, si)
        for (std::size_t si : in_segs[v]) {
          if (is_alignable_edge(si)) {
            cands.emplace_back(pass_order[seg_edges[si].left_lnode], si);
          }
        }
        if (cands.empty()) {
          continue;
        }
        std::sort(cands.begin(), cands.end(),
                  [&](const auto& a, const auto& b) {
                    if (a.first != b.first) {
                      return a.first < b.first;
                    }
                    const SegEdge& sa = seg_edges[a.second];
                    const SegEdge& sb = seg_edges[b.second];
                    const double ya = dir_down ? sa.left_pin_y : -sa.left_pin_y;
                    const double yb = dir_down ? sb.left_pin_y : -sb.left_pin_y;
                    if (ya != yb) {
                      return ya < yb;
                    }
                    return a.second < b.second;
                  });
        const std::size_t d = cands.size();
        const std::size_t m0 = (d - 1) / 2;
        const std::size_t m1 = d / 2;
        std::size_t pick[2] = {m0, m1};
        std::size_t pick_cnt = (m0 == m1) ? 1 : 2;
        if (prefer_top_bias && pick_cnt == 2 && !dir_down) {
          std::swap(pick[0], pick[1]);
        }
        for (std::size_t pi = 0; pi < pick_cnt; ++pi) {
          if (align[v] != v) {
            break;
          }
          const std::size_t si = cands[pick[pi]].second;
          const SegEdge& se = seg_edges[si];
          const std::size_t u = se.left_lnode;
          const int u_ord = static_cast<int>(pass_order[u]);
          if (u_ord > r_prev) {
            align[u] = v;
            root[v] = root[u];
            align[v] = root[v];
            inner_shift[v] = inner_shift[u] + pass_port_off(u, se.left_pin_y) -
                             pass_port_off(v, se.right_pin_y);
            r_prev = u_ord;
          }
        }
      }
    }
  } else {
    for (std::size_t l_plus = num_layers; l_plus > 1; --l_plus) {
      const std::size_t l = l_plus - 2;
      int r_prev = -1;
      for (std::size_t idx = 0; idx < pass_layers[l].size(); ++idx) {
        const std::size_t u = pass_layers[l][idx];
        std::vector<std::pair<std::size_t, std::size_t>> cands;
        for (std::size_t si : out_segs[u]) {
          if (is_alignable_edge(si)) {
            cands.emplace_back(pass_order[seg_edges[si].right_lnode], si);
          }
        }
        if (cands.empty()) {
          continue;
        }
        std::sort(
            cands.begin(), cands.end(), [&](const auto& a, const auto& b) {
              if (a.first != b.first) {
                return a.first < b.first;
              }
              const SegEdge& sa = seg_edges[a.second];
              const SegEdge& sb = seg_edges[b.second];
              const double ya = dir_down ? sa.right_pin_y : -sa.right_pin_y;
              const double yb = dir_down ? sb.right_pin_y : -sb.right_pin_y;
              if (ya != yb) {
                return ya < yb;
              }
              return a.second < b.second;
            });
        const std::size_t d = cands.size();
        std::vector<std::size_t> order_picks;
        // Multi-fanout highest-target bias avoids 4-way cross branches and
        // preserves main trunk alignment in upper passes.
        if (!lnodes[u].is_dummy && d >= 2) {
          if (dir_down) {
            order_picks.push_back(0);
            order_picks.push_back(d / 2);
          } else {
            order_picks.push_back(d - 1);
            order_picks.push_back((d - 1) / 2);
          }
        } else {
          const std::size_t m0 = (d - 1) / 2;
          const std::size_t m1 = d / 2;
          order_picks.push_back(m0);
          if (m1 != m0) {
            order_picks.push_back(m1);
          }
        }
        for (std::size_t pi : order_picks) {
          if (align[u] != u) {
            break;
          }
          const std::size_t si = cands[pi].second;
          const SegEdge& se = seg_edges[si];
          const std::size_t v = se.right_lnode;
          const int v_ord = static_cast<int>(pass_order[v]);
          if (v_ord > r_prev) {
            align[v] = u;
            root[u] = root[v];
            align[u] = root[u];
            inner_shift[u] = inner_shift[v] + pass_port_off(v, se.right_pin_y) -
                             pass_port_off(u, se.left_pin_y);
            r_prev = v_ord;
          }
        }
      }
    }
  }

  // Phase 2: Brandes-Walter-Zink (2020 errata) Alg. 3a + Alg. 3b.
  std::vector<std::size_t> sink(n);
  for (std::size_t i = 0; i < n; ++i) {
    sink[i] = i;
  }
  std::vector<double> y_root(n, 0.0);
  std::vector<bool> placed(n, false);
  std::vector<bool> active_dfs(n, false);

  struct ClassEdge {
    std::size_t from_class = 0;
    std::size_t to_class = 0;
    double cap = 0.0;
  };
  std::vector<ClassEdge> class_edges;

  std::vector<bool> initial_root(n, true);
  struct PlaceFrame {
    std::size_t v = 0;
    std::size_t cur_w = 0;
  };
  // Explicit iterative DFS stack avoids call-stack overflow on deep 10k+ node
  // chains that would exhaust the default OS thread stack if written
  // recursively.
  std::vector<PlaceFrame> place_stack;
  place_stack.reserve(1024);

  auto place_block_iter = [&](std::size_t start_v) {
    if (placed[start_v]) {
      return;
    }
    place_stack.push_back({start_v, start_v});
    while (!place_stack.empty()) {
      PlaceFrame& top = place_stack.back();
      const std::size_t v = top.v;
      if (!placed[v]) {
        placed[v] = true;
        active_dfs[v] = true;
        y_root[v] = 0.0;
        initial_root[v] = true;
      }

      const std::size_t w = top.cur_w;
      const std::size_t l = lnodes[w].layer;
      const std::size_t idx = pass_order[w];
      if (idx > 0) {
        const std::size_t p = pass_layers[l][idx - 1];
        const std::size_t u = root[p];
        if (!placed[u]) {
          place_stack.push_back({u, u});
          continue;
        }
        if (!active_dfs[u]) {
          if (sink[v] == v) {
            sink[v] = sink[u];
          }
          if (sink[v] == sink[u]) {
            const double req = y_root[u] + inner_shift[p] + lnodes[p].occ_h +
                               row_gap - inner_shift[w];
            y_root[v] = initial_root[v] ? req : std::max(y_root[v], req);
            initial_root[v] = false;
          }
        }
      }

      const std::size_t next_w = align[w];
      if (next_w == v) {
        active_dfs[v] = false;
        place_stack.pop_back();
      } else {
        top.cur_w = next_w;
      }
    }
  };

  for (std::size_t i = 0; i < n; ++i) {
    if (root[i] == i && !placed[i]) {
      place_block_iter(i);
    }
  }

  // Collect all inter-class separation constraints C_u -> C_v.
  for (std::size_t l = 0; l < num_layers; ++l) {
    for (std::size_t idx = 1; idx < pass_layers[l].size(); ++idx) {
      const std::size_t p = pass_layers[l][idx - 1];
      const std::size_t w = pass_layers[l][idx];
      const std::size_t u = root[p];
      const std::size_t v = root[w];
      const std::size_t c_u = sink[u];
      const std::size_t c_v = sink[v];
      if (c_u != c_v) {
        const double cap =
            (y_root[v] + inner_shift[w]) -
            (y_root[u] + inner_shift[p] + lnodes[p].occ_h + row_gap);
        class_edges.push_back({c_u, c_v, cap});
      }
    }
  }

  // Alg. 3b: Propagate class shifts in reverse topological order from sink
  // classes (out_deg == 0 -> shift = 0.0).
  constexpr double kInf = 1e18;
  std::vector<double> shift(n, kInf);
  std::vector<std::size_t> class_out_deg(n, 0);
  std::vector<std::vector<std::pair<std::size_t, double>>> rev_class_adj(n);
  for (const ClassEdge& ce : class_edges) {
    ++class_out_deg[ce.from_class];
    rev_class_adj[ce.to_class].emplace_back(ce.from_class, ce.cap);
  }

  std::queue<std::size_t> cq;
  std::vector<bool> class_done(n, false);
  for (std::size_t i = 0; i < n; ++i) {
    if (root[i] == i && sink[i] == i && class_out_deg[i] == 0) {
      shift[i] = 0.0;
      class_done[i] = true;
      cq.push(i);
    }
  }
  while (!cq.empty()) {
    const std::size_t c_v = cq.front();
    cq.pop();
    for (const auto& inc : rev_class_adj[c_v]) {
      const std::size_t c_u = inc.first;
      shift[c_u] = std::min(shift[c_u], shift[c_v] + inc.second);
      if (--class_out_deg[c_u] == 0 && !class_done[c_u]) {
        class_done[c_u] = true;
        cq.push(c_u);
      }
    }
  }
  for (std::size_t i = 0; i < n; ++i) {
    if (shift[i] > kInf * 0.5) {
      shift[i] = 0.0;
    }
  }
  // Bounded relaxation in case residual crossings created a class cycle.
  if (!class_edges.empty()) {
    for (int it = 0; it < 6; ++it) {
      bool changed = false;
      for (const ClassEdge& ce : class_edges) {
        const double cand = shift[ce.to_class] + ce.cap;
        if (cand + 1e-6 < shift[ce.from_class]) {
          shift[ce.from_class] = cand;
          changed = true;
        }
      }
      if (!changed) {
        break;
      }
    }
  }

  std::vector<double> y_pass(n, 0.0);
  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t r = root[i];
    const std::size_t c = sink[r];
    y_pass[i] = y_root[r] + shift[c] + inner_shift[i];
  }

  // Layerwise monotone safety verification in pass order.
  for (std::size_t l = 0; l < num_layers; ++l) {
    for (std::size_t idx = 1; idx < pass_layers[l].size(); ++idx) {
      const std::size_t p = pass_layers[l][idx - 1];
      const std::size_t w = pass_layers[l][idx];
      const double min_w = y_pass[p] + lnodes[p].occ_h + row_gap;
      if (y_pass[w] < min_w) {
        y_pass[w] = min_w;
      }
    }
  }

  for (std::size_t i = 0; i < n; ++i) {
    occ_t_out[i] = dir_down ? y_pass[i] : -(y_pass[i] + lnodes[i].occ_h);
  }
  return occ_t_out;
}

// The four BK passes can pick slightly different medians for adjacent ports.
// Translate only a small, free group of already aligned real nodes. The dummy
// lanes are anchors: a long connection can be straightened at its last turn
// without moving its other turns or any shared trunk.
void AlignShortJogs(ComponentLayeringResult* graph, double row_gap,
                    const std::vector<std::vector<std::size_t>>& incoming,
                    const std::vector<std::vector<std::size_t>>& outgoing) {
  constexpr double kMaxJog = 5.0;
  constexpr double kEps = 1e-7;
  constexpr std::size_t kMaxGroup = 8;
  constexpr std::size_t kMaxDegree = 12;
  auto& nodes = graph->lnodes;
  const auto& edges = graph->seg_edges;
  // Keep the component envelope stable so shelf packing cannot shift unrelated
  // components. Each node moves at most once. Group size and degree caps keep
  // both tentative searches per segment bounded (linear overall).
  std::vector<bool> moved(nodes.size(), false);
  double top = std::numeric_limits<double>::max();
  double bottom = std::numeric_limits<double>::lowest();
  for (const auto& n : nodes) {
    top = std::min(top, n.occ_t);
    bottom = std::max(bottom, n.occ_b);
  }
  auto offset = [&](const SegEdge& edge) {
    auto pin_y = [](const LayeredNode& n, double port) {
      return n.is_dummy ? n.occ_t + n.occ_h * 0.5 : n.y + port * n.height;
    };
    return pin_y(nodes[edge.right_lnode], edge.right_pin_y) -
           pin_y(nodes[edge.left_lnode], edge.left_pin_y);
  };
  auto try_move = [&](std::size_t first, std::size_t anchor, double delta) {
    std::array<std::size_t, kMaxGroup> group{first};
    std::size_t count = 1;
    for (std::size_t j = 0; j < count; ++j) {
      const std::size_t id = group[j];
      const auto& n = nodes[id];
      if (id == anchor || n.is_dummy || n.is_feedback || moved[id] ||
          n.occ_t <= top || n.occ_b >= bottom || n.occ_t + delta < top ||
          n.occ_b + delta > bottom ||
          incoming[id].size() + outgoing[id].size() > kMaxDegree) {
        return false;
      }
      const auto& column = graph->layers[n.layer];
      if (n.order > 0 &&
          n.occ_t + delta < nodes[column[n.order - 1]].occ_b + row_gap) {
        return false;
      }
      if (n.order + 1 < column.size()) {
        const auto& next = nodes[column[n.order + 1]];
        if (n.occ_b + delta + row_gap + (next.is_feedback ? 12.0 : 0.0) >
            next.occ_t) {
          return false;
        }
      }
      for (const auto* side : {&incoming[id], &outgoing[id]}) {
        for (std::size_t si : *side) {
          const auto& e = edges[si];
          if (e.left_ns_side || e.right_ns_side) return false;
          const bool left = e.left_lnode == id;
          const auto other = left ? e.right_lnode : e.left_lnode;
          const double dy = left ? offset(e) : -offset(e);
          if (std::abs(dy) <= kEps) {
            // Carry only centreline chains, never an off-centre multiport
            // constraint or a dummy lane. Reject the entire move on conflict.
            if (e.left_pin_y != 0.5 || e.right_pin_y != 0.5) return false;
            const auto end = group.begin() + count;
            if (std::find(group.begin(), end, other) != end) continue;
            if (count == kMaxGroup) return false;
            group[count++] = other;
          } else if (std::abs(dy - delta) > kEps &&
                     (std::abs(dy - delta) <= kMaxJog ||
                      dy * (dy - delta) < 0)) {
            return false;
          }
        }
      }
    }
    for (std::size_t j = 0; j < count; ++j) {
      auto& n = nodes[group[j]];
      n.occ_t += delta;
      n.occ_b += delta;
      n.y += delta;
      moved[group[j]] = true;
    }
    return true;
  };
  for (const auto& e : edges) {
    if (e.left_ns_side || e.right_ns_side || e.is_feedback_seg ||
        (nodes[e.left_lnode].is_dummy && nodes[e.right_lnode].is_dummy))
      continue;
    const double dy = offset(e);
    if (std::abs(dy) <= kEps || std::abs(dy) > kMaxJog + kEps) continue;
    if (!try_move(e.left_lnode, e.right_lnode, dy)) {
      try_move(e.right_lnode, e.left_lnode, -dy);
    }
  }
}

}  // namespace

void RunComponentOrderingAndPlacement(
    const LayoutConfig& cfg, std::size_t real_node_count, int max_sweeps,
    double row_gap, bool refine_short_jogs, ComponentLayeringResult* layered,
    std::size_t* crossings_before_out, std::size_t* crossings_after_out) {
  auto& lnodes = layered->lnodes;
  auto& layers = layered->layers;
  const auto& seg_edges = layered->seg_edges;
  const std::size_t num_layers = layered->num_layers;
  if (num_layers == 0 || lnodes.empty()) {
    return;
  }

  std::vector<std::vector<std::size_t>> layer_edges(
      num_layers > 0 ? num_layers - 1 : 0);
  std::vector<std::vector<std::size_t>> in_segs(lnodes.size());
  std::vector<std::vector<std::size_t>> out_segs(lnodes.size());
  for (std::size_t si = 0; si < seg_edges.size(); ++si) {
    const SegEdge& se = seg_edges[si];
    const std::size_t ll = lnodes[se.left_lnode].layer;
    if (ll + 1 < num_layers) {
      layer_edges[ll].push_back(si);
    }
    out_segs[se.left_lnode].push_back(si);
    in_segs[se.right_lnode].push_back(si);
  }

  auto refresh_orders = [&](std::size_t l) {
    for (std::size_t i = 0; i < layers[l].size(); ++i) {
      lnodes[layers[l][i]].order = i;
    }
  };

  auto tie_break_less = [&](std::size_t a, std::size_t b) -> bool {
    const LayeredNode& na = lnodes[a];
    const LayeredNode& nb = lnodes[b];
    if (na.is_feedback != nb.is_feedback) {
      return !na.is_feedback;
    }
    if (na.is_dummy != nb.is_dummy) {
      return !na.is_dummy;
    }
    if (cfg.preserve_mental_map_ties) {
      if (na.has_orig_pos != nb.has_orig_pos) {
        return na.has_orig_pos;
      }
      if (na.has_orig_pos) {
        const double qa = QuantizeSortKey(na.orig_center_y, 1e3);
        const double qb = QuantizeSortKey(nb.orig_center_y, 1e3);
        if (qa != qb) {
          return qa < qb;
        }
      }
    }
    if (na.tie_id != nb.tie_id) {
      return na.tie_id < nb.tie_id;
    }
    return a < b;
  };

  for (std::size_t l = 0; l < num_layers; ++l) {
    std::sort(layers[l].begin(), layers[l].end(), tie_break_less);
    refresh_orders(l);
  }

  // Hyperedge-span approximate O(E log E) Fenwick-tree crossing count using
  // unique NetKey median span endpoints + North/South collision-free port keys.
  auto count_bipartite_crossings = [&](std::size_t l) -> std::size_t {
    if (l >= layer_edges.size() || layer_edges[l].size() < 2) {
      return 0;
    }
    std::vector<
        std::tuple<std::size_t, double, std::uint64_t, std::size_t, double>>
        raw;
    raw.reserve(layer_edges[l].size());
    for (std::size_t si : layer_edges[l]) {
      const SegEdge& se = seg_edges[si];
      const double lp = ComputePortLocalSortKey(se.left_ns_side, se.left_pin_x,
                                                se.left_pin_y, true);
      const double rp = ComputePortLocalSortKey(
          se.right_ns_side, se.right_pin_x, se.right_pin_y, false);
      raw.emplace_back(lnodes[se.left_lnode].order, lp, se.net_key,
                       lnodes[se.right_lnode].order, rp);
    }
    std::sort(raw.begin(), raw.end());

    struct CrossItem {
      std::size_t l_ord = 0;
      double l_pin = 0.5;
      std::size_t r_ord = 0;
      double r_pin = 0.5;
    };
    std::vector<CrossItem> items;
    items.reserve(raw.size());

    std::size_t idx = 0;
    while (idx < raw.size()) {
      const std::size_t l_ord = std::get<0>(raw[idx]);
      const double l_port = std::get<1>(raw[idx]);
      const std::uint64_t nk = std::get<2>(raw[idx]);
      std::size_t end = idx + 1;
      while (end < raw.size() && std::get<0>(raw[end]) == l_ord &&
             std::get<1>(raw[end]) == l_port && std::get<2>(raw[end]) == nk) {
        ++end;
      }
      const std::size_t mid = idx + (end - idx) / 2;
      items.push_back(
          {l_ord, l_port, std::get<3>(raw[mid]), std::get<4>(raw[mid])});
      idx = end;
    }

    if (items.size() < 2) {
      return 0;
    }

    std::vector<std::pair<std::size_t, double>> right_keys;
    right_keys.reserve(items.size());
    for (const auto& it : items) {
      right_keys.emplace_back(it.r_ord, it.r_pin);
    }
    std::sort(right_keys.begin(), right_keys.end());
    right_keys.erase(std::unique(right_keys.begin(), right_keys.end()),
                     right_keys.end());

    FenwickTree bit(right_keys.size());
    std::size_t total_inserted = 0;
    std::size_t crossings = 0;
    for (const auto& it : items) {
      const auto rk = std::make_pair(it.r_ord, it.r_pin);
      const std::size_t rank =
          static_cast<std::size_t>(
              std::lower_bound(right_keys.begin(), right_keys.end(), rk) -
              right_keys.begin()) +
          1;
      crossings += total_inserted - bit.Query(rank);
      bit.Add(rank, 1);
      ++total_inserted;
    }
    return crossings;
  };

  auto total_crossings = [&]() -> std::size_t {
    std::size_t sum = 0;
    for (std::size_t l = 0; l < layer_edges.size(); ++l) {
      sum += count_bipartite_crossings(l);
    }
    return sum;
  };

  auto crossings_around = [&](std::size_t l) -> std::size_t {
    std::size_t sum = 0;
    if (l > 0) {
      sum += count_bipartite_crossings(l - 1);
    }
    if (l < layer_edges.size()) {
      sum += count_bipartite_crossings(l);
    }
    return sum;
  };

  const std::size_t initial_crossings = total_crossings();
  *crossings_before_out += initial_crossings;
  std::size_t best_crossings = initial_crossings;
  std::vector<std::vector<std::size_t>> best_layers = layers;

  for (int sweep = 0; sweep < max_sweeps; ++sweep) {
    bool improved = false;
    const bool left_to_right = (sweep % 2 == 0);
    if (left_to_right) {
      for (std::size_t l = 1; l < num_layers; ++l) {
        std::vector<std::pair<double, std::size_t>> keys;
        keys.reserve(layers[l].size());
        for (std::size_t lid : layers[l]) {
          const auto& inc = in_segs[lid];
          double val = static_cast<double>(lnodes[lid].order);
          if (!inc.empty()) {
            double sum = 0.0;
            for (std::size_t si : inc) {
              const SegEdge& se = seg_edges[si];
              sum += static_cast<double>(lnodes[se.left_lnode].order) +
                     ComputePortOrderBias(se.left_ns_side, se.left_pin_x,
                                          se.left_pin_y, true);
            }
            val = sum / static_cast<double>(inc.size());
          }
          keys.emplace_back(QuantizeSortKey(val, 1e6), lid);
        }
        std::sort(keys.begin(), keys.end(), [&](const auto& a, const auto& b) {
          const LayeredNode& na = lnodes[a.second];
          const LayeredNode& nb = lnodes[b.second];
          if (na.is_feedback != nb.is_feedback) {
            return !na.is_feedback;
          }
          if (a.first != b.first) {
            return a.first < b.first;
          }
          return tie_break_less(a.second, b.second);
        });
        for (std::size_t i = 0; i < keys.size(); ++i) {
          layers[l][i] = keys[i].second;
        }
        refresh_orders(l);
      }
    } else {
      for (std::size_t l_plus = num_layers; l_plus > 1; --l_plus) {
        const std::size_t l = l_plus - 2;
        std::vector<std::pair<double, std::size_t>> keys;
        keys.reserve(layers[l].size());
        for (std::size_t lid : layers[l]) {
          const auto& out_s = out_segs[lid];
          double val = static_cast<double>(lnodes[lid].order);
          if (!out_s.empty()) {
            double sum = 0.0;
            for (std::size_t si : out_s) {
              const SegEdge& se = seg_edges[si];
              sum += static_cast<double>(lnodes[se.right_lnode].order) +
                     ComputePortOrderBias(se.right_ns_side, se.right_pin_x,
                                          se.right_pin_y, false);
            }
            val = sum / static_cast<double>(out_s.size());
          }
          keys.emplace_back(QuantizeSortKey(val, 1e6), lid);
        }
        std::sort(keys.begin(), keys.end(), [&](const auto& a, const auto& b) {
          const LayeredNode& na = lnodes[a.second];
          const LayeredNode& nb = lnodes[b.second];
          if (na.is_feedback != nb.is_feedback) {
            return !na.is_feedback;
          }
          if (a.first != b.first) {
            return a.first < b.first;
          }
          return tie_break_less(a.second, b.second);
        });
        for (std::size_t i = 0; i < keys.size(); ++i) {
          layers[l][i] = keys[i].second;
        }
        refresh_orders(l);
      }
    }

    // Restrict pairwise adjacent-swap refinement to N <= 2000 real nodes to
    // prevent quadratic sweep overhead on large-scale diagrams.
    if (real_node_count <= 2000) {
      for (std::size_t l = 0; l < num_layers; ++l) {
        if (layers[l].size() < 2 || layers[l].size() > 128) {
          continue;
        }
        std::size_t cur_c = crossings_around(l);
        for (std::size_t i = 0; i + 1 < layers[l].size(); ++i) {
          if (lnodes[layers[l][i]].is_feedback !=
              lnodes[layers[l][i + 1]].is_feedback) {
            continue;
          }
          std::swap(layers[l][i], layers[l][i + 1]);
          lnodes[layers[l][i]].order = i;
          lnodes[layers[l][i + 1]].order = i + 1;
          const std::size_t new_c = crossings_around(l);
          if (new_c < cur_c) {
            cur_c = new_c;
            improved = true;
          } else {
            std::swap(layers[l][i], layers[l][i + 1]);
            lnodes[layers[l][i]].order = i;
            lnodes[layers[l][i + 1]].order = i + 1;
          }
        }
      }
    }

    const std::size_t cur_total = total_crossings();
    if (cur_total < best_crossings) {
      best_crossings = cur_total;
      best_layers = layers;
      improved = true;
    }
    if (!improved && sweep >= 1) {
      break;
    }
  }

  layers = std::move(best_layers);
  for (std::size_t l = 0; l < num_layers; ++l) {
    refresh_orders(l);
  }
  *crossings_after_out += best_crossings;

  // Step 4a: Vertical Y assignment.
  if (cfg.enable_port_aware_bk && cfg.align_ports_straight && num_layers > 1) {
    // Detect Type-1 conflicts in O(E log E): non-inner segments crossing inner
    // (dummy->dummy) segments in the same corridor c = [0..num_layers-2].
    std::vector<bool> type1_conflict(seg_edges.size(), false);
    for (std::size_t c = 0; c < layer_edges.size(); ++c) {
      struct InnerOrd {
        std::size_t br = 0;
        std::size_t bl = 0;
      };
      std::vector<InnerOrd> inners;
      for (std::size_t si : layer_edges[c]) {
        const SegEdge& se = seg_edges[si];
        if (lnodes[se.left_lnode].is_dummy && lnodes[se.right_lnode].is_dummy) {
          inners.push_back(
              {lnodes[se.right_lnode].order, lnodes[se.left_lnode].order});
        }
      }
      if (inners.empty()) {
        continue;
      }
      std::sort(inners.begin(), inners.end(),
                [](const InnerOrd& a, const InnerOrd& b) {
                  if (a.br != b.br) {
                    return a.br < b.br;
                  }
                  return a.bl < b.bl;
                });
      const std::size_t m = inners.size();
      std::vector<std::size_t> brs(m);
      std::vector<std::size_t> pref_max_bl(m);
      std::vector<std::size_t> suff_min_bl(m);
      std::size_t cur_max = 0;
      for (std::size_t i = 0; i < m; ++i) {
        brs[i] = inners[i].br;
        cur_max = std::max(cur_max, inners[i].bl);
        pref_max_bl[i] = cur_max;
      }
      std::size_t cur_min = std::numeric_limits<std::size_t>::max();
      for (std::size_t i = m; i > 0; --i) {
        cur_min = std::min(cur_min, inners[i - 1].bl);
        suff_min_bl[i - 1] = cur_min;
      }

      for (std::size_t si : layer_edges[c]) {
        const SegEdge& sa = seg_edges[si];
        if (lnodes[sa.left_lnode].is_dummy && lnodes[sa.right_lnode].is_dummy) {
          continue;
        }
        const std::size_t al = lnodes[sa.left_lnode].order;
        const std::size_t ar = lnodes[sa.right_lnode].order;
        const auto it_lo = std::lower_bound(brs.begin(), brs.end(), ar);
        if (it_lo != brs.begin()) {
          const std::size_t idx_lo =
              static_cast<std::size_t>(it_lo - brs.begin()) - 1;
          if (pref_max_bl[idx_lo] > al) {
            type1_conflict[si] = true;
            continue;
          }
        }
        const auto it_hi = std::upper_bound(brs.begin(), brs.end(), ar);
        if (it_hi != brs.end()) {
          const std::size_t idx_hi =
              static_cast<std::size_t>(it_hi - brs.begin());
          if (suff_min_bl[idx_hi] < al) {
            type1_conflict[si] = true;
          }
        }
      }
    }

    const std::array<std::vector<double>, 4> passes = {{
        RunBrandesKopfPass(lnodes, layers, seg_edges, in_segs, out_segs,
                           type1_conflict, row_gap, true, true, true),
        RunBrandesKopfPass(lnodes, layers, seg_edges, in_segs, out_segs,
                           type1_conflict, row_gap, false, true, true),
        RunBrandesKopfPass(lnodes, layers, seg_edges, in_segs, out_segs,
                           type1_conflict, row_gap, true, false, false),
        RunBrandesKopfPass(lnodes, layers, seg_edges, in_segs, out_segs,
                           type1_conflict, row_gap, false, false, false),
    }};

    double min_t[4] = {};
    double max_b[4] = {};
    double span[4] = {};
    std::size_t min_span_idx = 0;
    for (std::size_t p = 0; p < 4; ++p) {
      double lo = std::numeric_limits<double>::max();
      double hi = std::numeric_limits<double>::lowest();
      for (std::size_t i = 0; i < lnodes.size(); ++i) {
        lo = std::min(lo, passes[p][i]);
        hi = std::max(hi, passes[p][i] + lnodes[i].occ_h);
      }
      min_t[p] = lo;
      max_b[p] = hi;
      span[p] = hi - lo;
      if (span[p] < span[min_span_idx]) {
        min_span_idx = p;
      }
    }

    double shift_p[4] = {};
    shift_p[0] = min_t[min_span_idx] - min_t[0];
    shift_p[1] = min_t[min_span_idx] - min_t[1];
    shift_p[2] = max_b[min_span_idx] - max_b[2];
    shift_p[3] = max_b[min_span_idx] - max_b[3];

    for (std::size_t i = 0; i < lnodes.size(); ++i) {
      std::array<double, 4> vals = {
          passes[0][i] + shift_p[0],
          passes[1][i] + shift_p[1],
          passes[2][i] + shift_p[2],
          passes[3][i] + shift_p[3],
      };
      std::sort(vals.begin(), vals.end());
      lnodes[i].occ_t = 0.5 * (vals[1] + vals[2]);
    }

    // Final non-overlap verification & feedback-band extra separation.
    for (std::size_t l = 0; l < num_layers; ++l) {
      for (std::size_t idx = 0; idx < layers[l].size(); ++idx) {
        LayeredNode& ln = lnodes[layers[l][idx]];
        if (idx > 0) {
          const LayeredNode& prev = lnodes[layers[l][idx - 1]];
          double req = prev.occ_b + row_gap;
          if (!prev.is_feedback && ln.is_feedback) {
            req += 12.0;
          }
          if (ln.occ_t < req) {
            ln.occ_t = req;
          }
        }
        ln.occ_b = ln.occ_t + ln.occ_h;
        ln.y = ln.occ_t + ln.top_ext;
      }
    }

    // Post-BK N/S vertical lead-out clearance pass (O(V + E)):
    // When a non-dummy block fed via an N/S adjacent edge has no E->W
    // incoming edge anchoring its Y, ensure at least `ns_stub` vertical
    // lead-out room and propagate layer non-overlap constraints.
    const double ns_stub = ComputeNorthSouthClearanceParams(cfg).pref_stub;
    for (std::size_t l = 0; l < num_layers; ++l) {
      double min_occ_t = 0.0;
      for (std::size_t idx = 0; idx < layers[l].size(); ++idx) {
        const std::size_t nid = layers[l][idx];
        LayeredNode& ln = lnodes[nid];
        if (idx > 0 && ln.occ_t < min_occ_t) {
          ln.occ_t = min_occ_t;
        }
        ln.occ_b = ln.occ_t + ln.occ_h;
        ln.y = ln.occ_t + ln.top_ext;

        if (!ln.is_dummy && !ln.is_feedback && !in_segs[nid].empty()) {
          bool has_ew_in = false;
          for (std::size_t si : in_segs[nid]) {
            const SegEdge& se = seg_edges[si];
            if (!se.is_feedback_seg && se.left_ns_side == 0 &&
                se.right_ns_side == 0) {
              has_ew_in = true;
              break;
            }
          }
          bool has_ew_out = false;
          for (std::size_t si : out_segs[nid]) {
            const SegEdge& se = seg_edges[si];
            if (!se.is_feedback_seg && se.left_ns_side == 0 &&
                se.right_ns_side == 0) {
              has_ew_out = true;
              break;
            }
          }
          if (!has_ew_in) {
            double shift_down = 0.0;
            double shift_up = 0.0;
            for (std::size_t si : in_segs[nid]) {
              const SegEdge& se = seg_edges[si];
              if (se.is_feedback_seg) {
                continue;
              }
              const LayeredNode& src = lnodes[se.left_lnode];
              if (se.left_ns_side > 0 && se.right_ns_side == 0) {
                const double src_top = src.y;
                const double src_bot = src.y + src.height;
                const double dst_y = ln.y + ln.height * se.right_pin_y;
                if (!has_ew_out ||
                    (dst_y > src_top - ns_stub && dst_y < src_bot + ns_stub)) {
                  shift_down =
                      std::max(shift_down, (src_bot + ns_stub) - dst_y);
                }
              } else if (se.left_ns_side < 0 && se.right_ns_side == 0) {
                const double src_top = src.y;
                const double src_bot = src.y + src.height;
                const double dst_y = ln.y + ln.height * se.right_pin_y;
                if (dst_y > src_top - ns_stub && dst_y < src_bot + ns_stub) {
                  shift_up = std::max(shift_up, dst_y - (src_top - ns_stub));
                }
              } else if (se.left_ns_side == 0 && se.right_ns_side < 0) {
                const double src_y = src.y + src.height * se.left_pin_y;
                const double dst_top = ln.y;
                if (dst_top > src_y - ns_stub && dst_top < src_y + ns_stub) {
                  shift_down =
                      std::max(shift_down, (src_y + ns_stub) - dst_top);
                }
              } else if (se.left_ns_side == 0 && se.right_ns_side > 0) {
                const double src_y = src.y + src.height * se.left_pin_y;
                const double dst_bot = ln.y + ln.height;
                if (dst_bot > src_y - ns_stub && dst_bot < src_y + ns_stub) {
                  shift_up = std::max(shift_up, dst_bot - (src_y - ns_stub));
                }
              }
            }
            if (shift_down > 0.0 && shift_up > 0.0) {
              // Bidirectional N/S pull conflicts: leave Y unchanged for
              // corridor routing.
            } else if (shift_down > 0.0) {
              ln.occ_t += shift_down;
            } else if (shift_up > 0.0) {
              const double avail =
                  idx > 0 ? std::max(0.0, ln.occ_t - min_occ_t) : shift_up;
              ln.occ_t -= std::min(shift_up, avail);
            }
            ln.occ_b = ln.occ_t + ln.occ_h;
            ln.y = ln.occ_t + ln.top_ext;
          }
        }

        const double gap_to_next =
            (idx + 1 < layers[l].size() && !ln.is_feedback &&
             lnodes[layers[l][idx + 1]].is_feedback)
                ? (row_gap + 12.0)
                : row_gap;
        min_occ_t = ln.occ_b + gap_to_next;
      }
    }
  } else {
    // Fallback local relaxation mode (when enable_port_aware_bk == false).
    for (std::size_t l = 0; l < num_layers; ++l) {
      double y_cur = 0.0;
      for (std::size_t lid : layers[l]) {
        LayeredNode& ln = lnodes[lid];
        ln.occ_t = y_cur;
        ln.occ_b = y_cur + ln.occ_h;
        ln.y = ln.occ_t + ln.top_ext;
        y_cur = ln.occ_b + row_gap;
      }
    }

    if (cfg.align_ports_straight && num_layers > 1) {
      auto relax_layer = [&](std::size_t l, bool use_incoming) {
        const auto& vec = layers[l];
        std::vector<double> cands;
        for (std::size_t idx = 0; idx < vec.size(); ++idx) {
          LayeredNode& ln = lnodes[vec[idx]];
          cands.clear();
          const auto& segs =
              use_incoming ? in_segs[vec[idx]] : out_segs[vec[idx]];
          for (std::size_t si : segs) {
            const SegEdge& se = seg_edges[si];
            if (se.left_ns_side != 0 || se.right_ns_side != 0) {
              continue;
            }
            const std::size_t nbr_id =
                use_incoming ? se.left_lnode : se.right_lnode;
            const double nbr_rel_y =
                use_incoming ? se.left_pin_y : se.right_pin_y;
            const double my_rel_y =
                use_incoming ? se.right_pin_y : se.left_pin_y;
            const LayeredNode& nbr = lnodes[nbr_id];
            const double nbr_world_y = nbr.is_dummy
                                           ? (nbr.occ_t + nbr.occ_h * 0.5)
                                           : (nbr.y + nbr_rel_y * nbr.height);
            const double my_offset = ln.is_dummy
                                         ? (ln.occ_h * 0.5)
                                         : (ln.top_ext + my_rel_y * ln.height);
            cands.push_back(nbr_world_y - my_offset);
          }
          if (cands.empty()) {
            continue;
          }
          std::nth_element(cands.begin(), cands.begin() + cands.size() / 2,
                           cands.end());
          double desired_t = cands[cands.size() / 2];
          if (ln.is_feedback) {
            desired_t += 4.0;
          }
          const double min_t =
              (idx == 0) ? -1e6 : (lnodes[vec[idx - 1]].occ_b + row_gap);
          const double max_t =
              (idx + 1 == vec.size())
                  ? 1e6
                  : (lnodes[vec[idx + 1]].occ_t - row_gap - ln.occ_h);
          if (min_t <= max_t) {
            const double clamped_t = std::clamp(desired_t, min_t, max_t);
            ln.occ_t = clamped_t;
            ln.occ_b = clamped_t + ln.occ_h;
            ln.y = ln.occ_t + ln.top_ext;
          }
        }
      };

      for (int pass = 0; pass < 3; ++pass) {
        if (pass % 2 == 0) {
          for (std::size_t l = 1; l < num_layers; ++l) {
            relax_layer(l, true);
          }
        } else {
          for (std::size_t l_plus = num_layers; l_plus > 1; --l_plus) {
            relax_layer(l_plus - 2, false);
          }
        }
      }
    }
  }

  // Align connected pure feedback-chain nodes (all nodes is_feedback,
  // horizontal E->W feedback edges across distinct layers) onto a shared pin Y
  // axis without re-snapping block tops or introducing overlaps with
  // forward/area blocks.
  if (cfg.align_ports_straight && lnodes.size() >= 2) {
    const std::size_t n_nodes = lnodes.size();
    std::vector<std::size_t> pos_in_layer(n_nodes, 0);
    for (std::size_t l = 0; l < num_layers; ++l) {
      for (std::size_t idx = 0; idx < layers[l].size(); ++idx) {
        pos_in_layer[layers[l][idx]] = idx;
      }
    }
    std::vector<std::vector<std::size_t>> fb_adj(n_nodes);
    std::vector<double> min_rel_y(n_nodes, 1.0);
    std::vector<double> max_rel_y(n_nodes, 0.0);
    std::vector<bool> has_rel_y(n_nodes, false);
    for (const SegEdge& se : seg_edges) {
      const LayeredNode& lu = lnodes[se.left_lnode];
      const LayeredNode& lv = lnodes[se.right_lnode];
      if (!lu.is_feedback || !lv.is_feedback || se.left_ns_side != 0 ||
          se.right_ns_side != 0 || lu.layer == lv.layer) {
        continue;
      }
      fb_adj[se.left_lnode].push_back(se.right_lnode);
      fb_adj[se.right_lnode].push_back(se.left_lnode);
      auto record_pin = [&](std::size_t nid, double py) {
        const double clamped = std::clamp(py, 0.0, 1.0);
        if (!has_rel_y[nid]) {
          has_rel_y[nid] = true;
          min_rel_y[nid] = clamped;
          max_rel_y[nid] = clamped;
        } else {
          min_rel_y[nid] = std::min(min_rel_y[nid], clamped);
          max_rel_y[nid] = std::max(max_rel_y[nid], clamped);
        }
      };
      record_pin(se.left_lnode, se.left_pin_y);
      record_pin(se.right_lnode, se.right_pin_y);
    }

    struct FbChain {
      double min_occ_t = 0.0;
      std::size_t min_nid = 0;
      std::vector<std::size_t> members;
    };
    std::vector<FbChain> chains;
    std::vector<bool> visited(n_nodes, false);
    std::queue<std::size_t> q;
    for (std::size_t start = 0; start < n_nodes; ++start) {
      if (visited[start] || fb_adj[start].empty()) {
        continue;
      }
      visited[start] = true;
      q.push(start);
      std::vector<std::size_t> members;
      while (!q.empty()) {
        const std::size_t u = q.front();
        q.pop();
        members.push_back(u);
        for (std::size_t v : fb_adj[u]) {
          if (!visited[v]) {
            visited[v] = true;
            q.push(v);
          }
        }
      }
      if (members.size() < 2) {
        continue;
      }
      bool ok = true;
      std::unordered_set<std::size_t> seen_layers;
      double min_t = std::numeric_limits<double>::max();
      std::size_t min_id = members.front();
      for (std::size_t nid : members) {
        const LayeredNode& ln = lnodes[nid];
        if (!seen_layers.insert(ln.layer).second) {
          ok = false;
          break;
        }
        if (!ln.is_dummy &&
            (!has_rel_y[nid] || (max_rel_y[nid] - min_rel_y[nid]) > 1e-3)) {
          ok = false;
          break;
        }
        min_t = std::min(min_t, ln.occ_t);
        min_id = std::min(min_id, nid);
      }
      if (ok) {
        std::sort(members.begin(), members.end());
        chains.push_back({min_t, min_id, std::move(members)});
      }
    }

    std::sort(chains.begin(), chains.end(),
              [](const FbChain& a, const FbChain& b) {
                if (a.min_occ_t != b.min_occ_t) {
                  return a.min_occ_t < b.min_occ_t;
                }
                return a.min_nid < b.min_nid;
              });

    auto pin_off_from_occ_t = [&](std::size_t nid) -> double {
      const LayeredNode& ln = lnodes[nid];
      if (ln.is_dummy) {
        return 0.5 * ln.occ_h;
      }
      return ln.top_ext + min_rel_y[nid] * ln.height;
    };

    for (const FbChain& ch : chains) {
      double chain_pin_y = std::numeric_limits<double>::lowest();
      for (std::size_t nid : ch.members) {
        chain_pin_y =
            std::max(chain_pin_y, lnodes[nid].occ_t + pin_off_from_occ_t(nid));
      }
      bool safe = std::isfinite(chain_pin_y);
      if (!safe) {
        continue;
      }
      for (std::size_t nid : ch.members) {
        const LayeredNode& ln = lnodes[nid];
        const double new_occ_t = chain_pin_y - pin_off_from_occ_t(nid);
        const double new_occ_b = new_occ_t + ln.occ_h;
        const std::size_t l = ln.layer;
        const std::size_t idx = pos_in_layer[nid];
        if (idx > 0 &&
            new_occ_t < lnodes[layers[l][idx - 1]].occ_b + row_gap - 1e-6) {
          safe = false;
          break;
        }
        if (idx + 1 < layers[l].size() &&
            new_occ_b + row_gap > lnodes[layers[l][idx + 1]].occ_t + 1e-6) {
          for (std::size_t j = idx + 1; j < layers[l].size(); ++j) {
            if (!lnodes[layers[l][j]].is_feedback) {
              safe = false;
              break;
            }
          }
          if (!safe) {
            break;
          }
        }
      }
      if (!safe) {
        continue;
      }
      for (std::size_t nid : ch.members) {
        LayeredNode& ln = lnodes[nid];
        const double new_occ_t = chain_pin_y - pin_off_from_occ_t(nid);
        ln.occ_t = new_occ_t;
        ln.occ_b = new_occ_t + ln.occ_h;
        ln.y = ln.occ_t + ln.top_ext;
      }
      for (std::size_t nid : ch.members) {
        const std::size_t l = lnodes[nid].layer;
        const std::size_t idx = pos_in_layer[nid];
        for (std::size_t j = idx + 1; j < layers[l].size(); ++j) {
          LayeredNode& cur = lnodes[layers[l][j]];
          const LayeredNode& prev = lnodes[layers[l][j - 1]];
          const double req = prev.occ_b + row_gap;
          if (cur.occ_t < req) {
            cur.occ_t = req;
            cur.occ_b = cur.occ_t + cur.occ_h;
            cur.y = cur.occ_t + cur.top_ext;
          }
        }
      }
    }
  }

  if (refine_short_jogs && cfg.align_ports_straight &&
      cfg.enable_port_aware_bk && cfg.enable_layered_channel_routing &&
      layered->global_bus_order.empty()) {
    AlignShortJogs(layered, row_gap, in_segs, out_segs);
  }
}

}  // namespace layered_detail

bool ResolvePartialLayoutAgainstFixedObstacles(
    std::vector<std::pair<Id, Rect>>* block_rects,
    std::vector<std::pair<Id, std::vector<Point>>>* layered_routes,
    const std::vector<Rect>& fixed_obstacles, const LayoutConfig& cfg) {
  if (!block_rects || block_rects->empty() || fixed_obstacles.empty()) {
    return true;
  }

  auto snap_v = [&](double v) -> double {
    if (!(cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap))) {
      return v;
    }
    return std::round(v / cfg.grid_snap) * cfg.grid_snap;
  };

  auto overlaps_fixed = [&](double dx, double dy) -> bool {
    for (const auto& kv : *block_rects) {
      const Rect shifted{kv.second.l + dx, kv.second.t + dy, kv.second.r + dx,
                         kv.second.b + dy};
      for (const Rect& obs : fixed_obstacles) {
        if (shifted.Intersects(obs)) {
          return true;
        }
      }
    }
    return false;
  };

  if (!overlaps_fixed(0.0, 0.0)) {
    return true;
  }

  Rect group_box = block_rects->front().second;
  for (const auto& kv : *block_rects) {
    group_box.l = std::min(group_box.l, kv.second.l);
    group_box.t = std::min(group_box.t, kv.second.t);
    group_box.r = std::max(group_box.r, kv.second.r);
    group_box.b = std::max(group_box.b, kv.second.b);
  }
  const double group_w = std::max(1.0, group_box.r - group_box.l);
  const double group_h = std::max(1.0, group_box.b - group_box.t);

  std::vector<Rect> hit_obs;
  Rect hit_union{};
  for (const Rect& obs : fixed_obstacles) {
    if (obs.Intersects(group_box)) {
      if (hit_obs.empty()) {
        hit_union = obs;
      } else {
        hit_union.l = std::min(hit_union.l, obs.l);
        hit_union.t = std::min(hit_union.t, obs.t);
        hit_union.r = std::max(hit_union.r, obs.r);
        hit_union.b = std::max(hit_union.b, obs.b);
      }
      hit_obs.push_back(obs);
    }
  }
  if (hit_obs.empty()) {
    hit_union = fixed_obstacles.front();
    for (const Rect& obs : fixed_obstacles) {
      hit_union.l = std::min(hit_union.l, obs.l);
      hit_union.t = std::min(hit_union.t, obs.t);
      hit_union.r = std::max(hit_union.r, obs.r);
      hit_union.b = std::max(hit_union.b, obs.b);
    }
  }

  const double v_pad = std::max(8.0, cfg.row_gap);
  const double h_pad = std::max(8.0, cfg.base_col_gap);

  struct ShiftCand {
    double dx = 0.0;
    double dy = 0.0;
    int prio = 0;
  };
  std::vector<ShiftCand> cands;
  cands.reserve(96);

  // Cardinal and diagonal union clearances first.
  const double dy_down = snap_v((hit_union.b + v_pad) - group_box.t);
  const double dx_right = snap_v((hit_union.r + h_pad) - group_box.l);
  const double dy_up = snap_v((hit_union.t - v_pad) - group_box.b);
  const double dx_left = snap_v((hit_union.l - h_pad) - group_box.r);
  cands.push_back({0.0, dy_down, 0});
  cands.push_back({dx_right, 0.0, 1});
  cands.push_back({0.0, dy_up, 2});
  cands.push_back({dx_left, 0.0, 3});
  cands.push_back({dx_right, dy_down, 4});
  cands.push_back({dx_left, dy_down, 5});
  cands.push_back({dx_right, dy_up, 6});
  cands.push_back({dx_left, dy_up, 7});

  // Sort hitting obstacles deterministically before capping at 16 candidates.
  std::sort(hit_obs.begin(), hit_obs.end(), [](const Rect& a, const Rect& b) {
    if (a.l != b.l) return a.l < b.l;
    if (a.t != b.t) return a.t < b.t;
    if (a.r != b.r) return a.r < b.r;
    return a.b < b.b;
  });

  // Individual hitting obstacle jump shifts (covers thin walls / single hits).
  const std::size_t max_hit_cands = std::min<std::size_t>(hit_obs.size(), 16);
  for (std::size_t hi = 0; hi < max_hit_cands; ++hi) {
    const Rect& obs = hit_obs[hi];
    cands.push_back({0.0, snap_v((obs.b + v_pad) - group_box.t), 8});
    cands.push_back({snap_v((obs.r + h_pad) - group_box.l), 0.0, 9});
    cands.push_back({0.0, snap_v((obs.t - v_pad) - group_box.b), 10});
    cands.push_back({snap_v((obs.l - h_pad) - group_box.r), 0.0, 11});
  }

  // Concentric multi-direction search rings around original centroid.
  const double ring_x = std::max(24.0, cfg.base_col_gap * 0.5);
  const double ring_y = std::max(20.0, cfg.row_gap);
  for (int ring = 1; ring <= 6; ++ring) {
    const double rx = snap_v(static_cast<double>(ring) * ring_x);
    const double ry = snap_v(static_cast<double>(ring) * ring_y);
    cands.push_back({0.0, ry, 12});
    cands.push_back({rx, 0.0, 13});
    cands.push_back({0.0, -ry, 14});
    cands.push_back({-rx, 0.0, 15});
    cands.push_back({rx, ry, 16});
    cands.push_back({-rx, ry, 17});
    cands.push_back({rx, -ry, 18});
    cands.push_back({-rx, -ry, 19});
  }

  std::sort(cands.begin(), cands.end(),
            [](const ShiftCand& a, const ShiftCand& b) {
              const double da =
                  layered_detail::QuantizeSortKey(std::hypot(a.dx, a.dy), 1e3);
              const double db =
                  layered_detail::QuantizeSortKey(std::hypot(b.dx, b.dy), 1e3);
              if (da != db) {
                return da < db;
              }
              return a.prio < b.prio;
            });

  // Bound Tier 1 to local reach so dense surrounding cages escalate to Tier 2.
  const double max_local_dist = std::max(
      {320.0, group_w * 1.35 + h_pad + 80.0, group_h * 1.35 + v_pad + 80.0});
  const double max_local_dist_sq = max_local_dist * max_local_dist;

  for (const ShiftCand& c : cands) {
    if (c.dx * c.dx + c.dy * c.dy > max_local_dist_sq) {
      break;
    }
    if (!overlaps_fixed(c.dx, c.dy)) {
      for (auto& kv : *block_rects) {
        kv.second.l += c.dx;
        kv.second.r += c.dx;
        kv.second.t += c.dy;
        kv.second.b += c.dy;
      }
      if (layered_routes) {
        for (auto& rkv : *layered_routes) {
          for (Point& pt : rkv.second) {
            pt.x += c.dx;
            pt.y += c.dy;
          }
        }
      }
      return true;
    }
  }

  // Tier 2: Fixed-obstacle per-block avoidance (keeps fixed_obstacles strictly
  // immutable and allows blocks to leap past narrow unplaceable gaps).
  if (layered_routes) {
    layered_routes->clear();
  }
  std::vector<std::size_t> order(block_rects->size());
  for (std::size_t i = 0; i < block_rects->size(); ++i) {
    order[i] = i;
  }
  std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
    const Rect& ra = (*block_rects)[a].second;
    const Rect& rb = (*block_rects)[b].second;
    const double qat = layered_detail::QuantizeSortKey(ra.t, 1e3);
    const double qbt = layered_detail::QuantizeSortKey(rb.t, 1e3);
    if (qat != qbt) {
      return qat < qbt;
    }
    const double qal = layered_detail::QuantizeSortKey(ra.l, 1e3);
    const double qbl = layered_detail::QuantizeSortKey(rb.l, 1e3);
    if (qal != qbl) {
      return qal < qbl;
    }
    return (*block_rects)[a].first < (*block_rects)[b].first;
  });

  std::vector<Rect> placed_rects;
  placed_rects.reserve(block_rects->size());
  auto collides_all = [&](const Rect& r, double margin) -> bool {
    const Rect pr{r.l - margin, r.t - margin, r.r + margin, r.b + margin};
    for (const Rect& obs : fixed_obstacles) {
      if (pr.Intersects(obs)) {
        return true;
      }
    }
    for (const Rect& pl : placed_rects) {
      if (pr.Intersects(pl)) {
        return true;
      }
    }
    return false;
  };

  const double local_step_x = std::max(16.0, h_pad * 0.5);
  const double local_step_y = std::max(16.0, v_pad * 0.75);

  for (std::size_t idx : order) {
    Rect& cur = (*block_rects)[idx].second;
    if (!collides_all(cur, 0.0)) {
      placed_rects.push_back(cur);
      continue;
    }
    const double bw = cur.r - cur.l;
    const double bh = cur.b - cur.t;

    struct PosCand {
      double l = 0.0;
      double t = 0.0;
      double qdist = 0.0;
      double qt = 0.0;
      double ql = 0.0;
    };
    std::vector<PosCand> pcands;
    pcands.reserve(256);

    auto add_pos = [&](double nl, double nt) {
      const double snl = snap_v(nl);
      const double snt = snap_v(nt);
      const double dx = snl - cur.l;
      const double dy = snt - cur.t;
      pcands.push_back(
          {snl, snt, layered_detail::QuantizeSortKey(std::hypot(dx, dy), 1e3),
           layered_detail::QuantizeSortKey(snt, 1e3),
           layered_detail::QuantizeSortKey(snl, 1e3)});
    };

    const double gap_pad = std::max(8.0, cfg.obstacle_buffer);
    auto add_obstacle_jumps = [&](const Rect& obs) {
      add_pos(cur.l, obs.b + gap_pad);
      add_pos(cur.l, obs.t - gap_pad - bh);
      add_pos(obs.r + gap_pad, cur.t);
      add_pos(obs.l - gap_pad - bw, cur.t);
      add_pos(obs.r + gap_pad, obs.b + gap_pad);
      add_pos(obs.l - gap_pad - bw, obs.b + gap_pad);
      add_pos(obs.r + gap_pad, obs.t - gap_pad - bh);
      add_pos(obs.l - gap_pad - bw, obs.t - gap_pad - bh);
    };
    for (const Rect& obs : fixed_obstacles) {
      add_obstacle_jumps(obs);
    }
    for (const Rect& pl : placed_rects) {
      add_obstacle_jumps(pl);
    }
    for (int ring = 1; ring <= 10; ++ring) {
      const double rx = static_cast<double>(ring) * local_step_x;
      const double ry = static_cast<double>(ring) * local_step_y;
      for (int dx_i = -1; dx_i <= 1; ++dx_i) {
        for (int dy_i = -1; dy_i <= 1; ++dy_i) {
          if (dx_i == 0 && dy_i == 0) {
            continue;
          }
          add_pos(cur.l + static_cast<double>(dx_i) * rx,
                  cur.t + static_cast<double>(dy_i) * ry);
        }
      }
    }

    std::sort(
        pcands.begin(), pcands.end(), [](const PosCand& a, const PosCand& b) {
          return std::tie(a.qdist, a.qt, a.ql) < std::tie(b.qdist, b.qt, b.ql);
        });

    bool placed = false;
    for (const double margin : {4.0, 0.0}) {
      for (const PosCand& pc : pcands) {
        const Rect trial{pc.l, pc.t, pc.l + bw, pc.t + bh};
        if (!collides_all(trial, margin)) {
          cur = trial;
          placed = true;
          break;
        }
      }
      if (placed) {
        break;
      }
    }
    if (!placed) {
      // Deterministic outside fallback past global union if completely dense.
      double max_b = cur.b;
      for (const Rect& obs : fixed_obstacles) max_b = std::max(max_b, obs.b);
      for (const Rect& pl : placed_rects) max_b = std::max(max_b, pl.b);
      const double nt =
          (cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap))
              ? std::ceil((max_b + gap_pad) / cfg.grid_snap) * cfg.grid_snap
              : (max_b + gap_pad);
      cur = {cur.l, nt, cur.l + bw, nt + bh};
    }
    placed_rects.push_back(cur);
  }
  return false;
}

}  // namespace localroute
