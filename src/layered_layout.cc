#include "localroute/layered_layout.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <tuple>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "layered_layout_internal.h"

namespace localroute {
namespace {

using layered_detail::ComponentRoutePlan;
using layered_detail::GlobalBusRouteInfo;
using layered_detail::LayerDummySlot;
using layered_detail::RoutedEdgePlan;
using layered_detail::RouteLayeredCorridors;
using layered_detail::SubEdge;
using layered_detail::SubNode;

struct SubLayoutOutput {
  bool skipped_due_to_budget = false;
  std::vector<Rect> node_rects;
  std::vector<ComponentRoutePlan> comp_plans;
  std::size_t layer_count = 0;
  std::size_t feedback_edges_reversed = 0;
  std::size_t crossings_before = 0;
  std::size_t crossings_after = 0;
  std::size_t dummy_node_count = 0;
  std::size_t global_bus_net_count = 0;
  double bbox_l = 0.0;
  double bbox_t = 0.0;
  double bbox_r = 0.0;
  double bbox_b = 0.0;
};

double SnapValue(double v, double step) {
  if (!(step > 0.0 && std::isfinite(step))) {
    return v;
  }
  return std::round(v / step) * step;
}

double ClampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(v, hi));
}

double FindPinRelY(const Block& b, Id pin_id, unsigned* dirs_out = nullptr) {
  for (const Pin& p : b.pins) {
    if (p.id == pin_id) {
      if (dirs_out) {
        *dirs_out = p.dirs;
      }
      return ClampVal(p.y, 0.0, 1.0);
    }
  }
  if (dirs_out) {
    *dirs_out = 0;
  }
  return 0.5;
}

std::uint64_t MakeNetKey(Id src_block, Id src_pin) {
  return (static_cast<std::uint64_t>(src_block) << 32) | src_pin;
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

// Tarjan SCC on active edges of a subset of component nodes.
void ComputeSccs(std::size_t n,
                 const std::vector<std::vector<std::size_t>>& adj,
                 std::vector<int>* comp_id_out, int* comp_count_out) {
  std::vector<int> index(n, -1);
  std::vector<int> low(n, 0);
  std::vector<bool> on_stack(n, false);
  std::vector<std::size_t> stack;
  stack.reserve(n);
  comp_id_out->assign(n, -1);
  int cur_index = 0;
  int scc_count = 0;

  struct Frame {
    std::size_t v = 0;
    std::size_t edge_pos = 0;
  };
  std::vector<Frame> call_stack;
  call_stack.reserve(n);

  for (std::size_t start = 0; start < n; ++start) {
    if (index[start] != -1) {
      continue;
    }
    index[start] = low[start] = cur_index++;
    stack.push_back(start);
    on_stack[start] = true;
    call_stack.push_back({start, 0});

    while (!call_stack.empty()) {
      Frame& top = call_stack.back();
      const std::size_t v = top.v;
      if (top.edge_pos < adj[v].size()) {
        const std::size_t w = adj[v][top.edge_pos++];
        if (index[w] == -1) {
          index[w] = low[w] = cur_index++;
          stack.push_back(w);
          on_stack[w] = true;
          call_stack.push_back({w, 0});
        } else if (on_stack[w]) {
          low[v] = std::min(low[v], index[w]);
        }
      } else {
        if (low[v] == index[v]) {
          for (;;) {
            const std::size_t w = stack.back();
            stack.pop_back();
            on_stack[w] = false;
            (*comp_id_out)[w] = scc_count;
            if (w == v) {
              break;
            }
          }
          ++scc_count;
        }
        call_stack.pop_back();
        if (!call_stack.empty()) {
          const std::size_t parent = call_stack.back().v;
          low[parent] = std::min(low[parent], low[v]);
        }
      }
    }
  }
  *comp_count_out = scc_count;
}

bool IsReachable(std::size_t start, std::size_t target,
                 const std::vector<std::vector<std::size_t>>& adj) {
  if (start == target) {
    return true;
  }
  std::vector<bool> vis(adj.size(), false);
  std::vector<std::size_t> q;
  q.push_back(start);
  vis[start] = true;
  for (std::size_t head = 0; head < q.size(); ++head) {
    const std::size_t u = q[head];
    for (std::size_t v : adj[u]) {
      if (v == target) {
        return true;
      }
      if (!vis[v]) {
        vis[v] = true;
        q.push_back(v);
      }
    }
  }
  return false;
}

std::size_t SweepMaxConcurrentTracks(
    std::vector<std::pair<double, double>>& intervals) {
  if (intervals.empty()) {
    return 0;
  }
  std::sort(intervals.begin(), intervals.end(),
            [](const auto& a, const auto& b) {
              if (a.first != b.first) {
                return a.first < b.first;
              }
              return a.second < b.second;
            });
  std::priority_queue<double, std::vector<double>, std::greater<double>>
      active_ends;
  std::size_t peak = 0;
  constexpr double kEps = 1.0;
  for (const auto& iv : intervals) {
    while (!active_ends.empty() && active_ends.top() + kEps < iv.first) {
      active_ends.pop();
    }
    active_ends.push(iv.second);
    peak = std::max(peak, active_ends.size());
  }
  return peak;
}

SubLayoutOutput LayoutSubgraph(const std::vector<SubNode>& nodes,
                               const std::vector<SubEdge>& edges,
                               const LayoutConfig& cfg,
                               std::size_t budget_limit,
                               bool emit_route_plans) {
  SubLayoutOutput out;
  const std::size_t n = nodes.size();
  out.node_rects.resize(n);
  if (n == 0) {
    return out;
  }

  // 1. Weakly connected components (WCC).
  std::vector<std::vector<std::size_t>> undir_adj(n);
  std::vector<std::vector<std::size_t>> node_edges(n);
  for (std::size_t ei = 0; ei < edges.size(); ++ei) {
    const auto& e = edges[ei];
    undir_adj[e.src_idx].push_back(e.dst_idx);
    undir_adj[e.dst_idx].push_back(e.src_idx);
    node_edges[e.src_idx].push_back(ei);
    node_edges[e.dst_idx].push_back(ei);
  }

  std::vector<bool> vis(n, false);
  struct Component {
    std::vector<std::size_t> node_indices;
    std::vector<std::size_t> edge_indices;
    Id min_orig_id = 0;
  };
  std::vector<Component> multi_comps;
  std::vector<std::size_t> isolated_nodes;

  for (std::size_t i = 0; i < n; ++i) {
    if (vis[i]) {
      continue;
    }
    std::vector<std::size_t> comp_nodes;
    std::queue<std::size_t> q;
    q.push(i);
    vis[i] = true;
    while (!q.empty()) {
      const std::size_t u = q.front();
      q.pop();
      comp_nodes.push_back(u);
      for (std::size_t v : undir_adj[u]) {
        if (!vis[v]) {
          vis[v] = true;
          q.push(v);
        }
      }
    }
    std::sort(comp_nodes.begin(), comp_nodes.end(),
              [&](std::size_t a, std::size_t b) {
                return nodes[a].orig_id < nodes[b].orig_id;
              });
    if (comp_nodes.size() == 1 && node_edges[comp_nodes[0]].empty()) {
      isolated_nodes.push_back(comp_nodes[0]);
      continue;
    }
    Component comp;
    comp.min_orig_id = nodes[comp_nodes[0]].orig_id;
    comp.node_indices = std::move(comp_nodes);
    std::unordered_set<std::size_t> edge_set;
    for (std::size_t u : comp.node_indices) {
      for (std::size_t ei : node_edges[u]) {
        if (edge_set.insert(ei).second) {
          comp.edge_indices.push_back(ei);
        }
      }
    }
    std::sort(comp.edge_indices.begin(), comp.edge_indices.end(),
              [&](std::size_t a, std::size_t b) {
                return edges[a].orig_id < edges[b].orig_id;
              });
    multi_comps.push_back(std::move(comp));
  }

  std::sort(multi_comps.begin(), multi_comps.end(),
            [](const Component& a, const Component& b) {
              if (a.node_indices.size() != b.node_indices.size()) {
                return a.node_indices.size() > b.node_indices.size();
              }
              return a.min_orig_id < b.min_orig_id;
            });
  std::sort(isolated_nodes.begin(), isolated_nodes.end(),
            [&](std::size_t a, std::size_t b) {
              return nodes[a].orig_id < nodes[b].orig_id;
            });

  const double obs_buf = std::max(0.0, cfg.obstacle_buffer);
  const double row_gap =
      cfg.enable_layered_channel_routing
          ? std::max(std::max(4.0, cfg.row_gap), 2.0 * obs_buf + 4.0)
          : std::max(4.0, cfg.row_gap);
  const double base_col_gap = std::max(10.0, cfg.base_col_gap);
  const double max_col_gap = std::max(base_col_gap, cfg.max_col_gap);
  const double wire_step = std::max(0.0, cfg.wire_channel_step);
  const double dummy_h =
      cfg.enable_layered_channel_routing
          ? std::max(cfg.dummy_track_height, 2.0 * obs_buf + 2.0)
          : std::max(4.0, cfg.dummy_track_height);
  const double self_loop_pad = std::max(0.0, cfg.self_loop_headroom);
  const double comp_gap = std::max(8.0, cfg.component_gap);
  const double end_clear =
      std::max(0.0, cfg.corridor_end_clearance) +
      (cfg.grid_snap > 0.0 ? cfg.grid_snap : 0.0);

  std::size_t used_budget_nodes = n;
  double cursor_y = 0.0;
  bool has_placed = false;
  double global_l = 0.0;
  double global_t = 0.0;
  double global_r = 0.0;
  double global_b = 0.0;

  auto accumulate_bbox = [&](double l, double t, double r, double b) {
    if (!has_placed) {
      has_placed = true;
      global_l = l;
      global_t = t;
      global_r = r;
      global_b = b;
    } else {
      global_l = std::min(global_l, l);
      global_t = std::min(global_t, t);
      global_r = std::max(global_r, r);
      global_b = std::max(global_b, b);
    }
  };

  for (const Component& comp : multi_comps) {
    const std::size_t cn = comp.node_indices.size();
    const std::size_t ce = comp.edge_indices.size();
    const int max_sweeps =
        cn > 2000 ? std::min(4, std::max(1, cfg.max_crossing_sweeps))
                  : std::max(1, cfg.max_crossing_sweeps);
    std::unordered_map<std::size_t, std::size_t> local_idx;
    local_idx.reserve(cn);
    for (std::size_t i = 0; i < cn; ++i) {
      local_idx.emplace(comp.node_indices[i], i);
    }

    struct LocalEdge {
      Id orig_id = 0;
      std::size_t u = 0;
      std::size_t v = 0;
      Id src_pin_id = 0;
      Id dst_pin_id = 0;
      double u_pin_y = 0.5;
      double v_pin_y = 0.5;
      unsigned u_dirs = 0;
      unsigned v_dirs = 0;
      std::uint64_t net_key = 0;
      double label_width = 0.0;
      int fb_score = 0;
      bool reversed = false;
    };
    std::vector<LocalEdge> cedges;
    cedges.reserve(ce);
    std::vector<int> orig_in_deg(cn, 0);
    std::vector<int> orig_out_deg(cn, 0);
    for (std::size_t ei : comp.edge_indices) {
      const SubEdge& se = edges[ei];
      const std::size_t lu = local_idx.at(se.src_idx);
      const std::size_t lv = local_idx.at(se.dst_idx);
      const SubNode& nu = nodes[se.src_idx];
      const SubNode& nv = nodes[se.dst_idx];
      int score = 0;
      const bool src_left_only =
          ((se.src_dirs & kLeft) != 0) && ((se.src_dirs & kRight) == 0);
      const bool dst_right_only =
          ((se.dst_dirs & kRight) != 0) && ((se.dst_dirs & kLeft) == 0);
      if (src_left_only || dst_right_only) {
        score += 4;
      }
      if (nu.is_flipped || nv.is_flipped) {
        score += 3;
      }
      if (nv.pin_to_left_boundary) {
        score += 2;
      }
      cedges.push_back({se.orig_id, lu, lv, se.src_pin_id, se.dst_pin_id,
                        se.src_pin_y, se.dst_pin_y, se.src_dirs, se.dst_dirs,
                        se.net_key, se.label_width, score, false});
      ++orig_out_deg[lu];
      ++orig_in_deg[lv];
    }

    auto build_active_adj = [&](std::vector<std::vector<std::size_t>>* adj_out) {
      adj_out->assign(cn, {});
      for (const LocalEdge& e : cedges) {
        const std::size_t a = e.reversed ? e.v : e.u;
        const std::size_t b = e.reversed ? e.u : e.v;
        (*adj_out)[a].push_back(b);
      }
    };

    // Step 1: Pin-direction-aware Feedback Arc Set.
    std::vector<std::vector<std::size_t>> active_adj;
    build_active_adj(&active_adj);
    std::vector<int> scc_id;
    int scc_count = 0;
    ComputeSccs(cn, active_adj, &scc_id, &scc_count);

    auto has_nontrivial_scc = [&]() {
      std::vector<int> counts(static_cast<std::size_t>(scc_count), 0);
      for (int id : scc_id) {
        if (++counts[static_cast<std::size_t>(id)] > 1) {
          return true;
        }
      }
      return false;
    };

    if (has_nontrivial_scc()) {
      std::vector<std::size_t> scored_order;
      for (std::size_t i = 0; i < cedges.size(); ++i) {
        if (cedges[i].fb_score > 0 &&
            scc_id[cedges[i].u] == scc_id[cedges[i].v]) {
          scored_order.push_back(i);
        }
      }
      std::sort(scored_order.begin(), scored_order.end(),
                [&](std::size_t a, std::size_t b) {
                  const LocalEdge& ea = cedges[a];
                  const LocalEdge& eb = cedges[b];
                  if (ea.fb_score != eb.fb_score) {
                    return ea.fb_score > eb.fb_score;
                  }
                  const int deg_a = orig_out_deg[ea.v] - orig_in_deg[ea.v];
                  const int deg_b = orig_out_deg[eb.v] - orig_in_deg[eb.v];
                  if (deg_a != deg_b) {
                    return deg_a < deg_b;
                  }
                  return ea.orig_id < eb.orig_id;
                });

      for (std::size_t ei : scored_order) {
        LocalEdge& e = cedges[ei];
        if (e.reversed || scc_id[e.u] != scc_id[e.v]) {
          continue;
        }
        build_active_adj(&active_adj);
        auto& out_u = active_adj[e.u];
        auto it = std::find(out_u.begin(), out_u.end(), e.v);
        if (it != out_u.end()) {
          out_u.erase(it);
        }
        if (IsReachable(e.v, e.u, active_adj)) {
          e.reversed = true;
          build_active_adj(&active_adj);
          ComputeSccs(cn, active_adj, &scc_id, &scc_count);
          if (!has_nontrivial_scc()) {
            break;
          }
        }
      }
    }

    if (has_nontrivial_scc()) {
      build_active_adj(&active_adj);
      std::vector<std::vector<std::size_t>> out_edge_ids(cn);
      for (std::size_t i = 0; i < cedges.size(); ++i) {
        const std::size_t a = cedges[i].reversed ? cedges[i].v : cedges[i].u;
        out_edge_ids[a].push_back(i);
      }
      for (auto& vec : out_edge_ids) {
        std::sort(vec.begin(), vec.end(), [&](std::size_t a, std::size_t b) {
          if (cedges[a].fb_score != cedges[b].fb_score) {
            return cedges[a].fb_score < cedges[b].fb_score;
          }
          return cedges[a].orig_id < cedges[b].orig_id;
        });
      }

      std::vector<int> cur_in(cn, 0);
      std::vector<int> cur_out(cn, 0);
      for (const LocalEdge& e : cedges) {
        const std::size_t a = e.reversed ? e.v : e.u;
        const std::size_t b = e.reversed ? e.u : e.v;
        ++cur_out[a];
        ++cur_in[b];
      }
      std::vector<std::size_t> dfs_seeds(cn);
      for (std::size_t i = 0; i < cn; ++i) {
        dfs_seeds[i] = i;
      }
      std::sort(dfs_seeds.begin(), dfs_seeds.end(),
                [&](std::size_t a, std::size_t b) {
                  const SubNode& na = nodes[comp.node_indices[a]];
                  const SubNode& nb = nodes[comp.node_indices[b]];
                  if (na.pin_to_left_boundary != nb.pin_to_left_boundary) {
                    return na.pin_to_left_boundary > nb.pin_to_left_boundary;
                  }
                  const bool zero_a = (cur_in[a] == 0);
                  const bool zero_b = (cur_in[b] == 0);
                  if (zero_a != zero_b) {
                    return zero_a > zero_b;
                  }
                  const int bal_a = cur_out[a] - cur_in[a];
                  const int bal_b = cur_out[b] - cur_in[b];
                  if (bal_a != bal_b) {
                    return bal_a > bal_b;
                  }
                  return na.orig_id < nb.orig_id;
                });

      std::vector<int> color(cn, 0);
      struct DfsFrame {
        std::size_t u = 0;
        std::size_t pos = 0;
      };
      std::vector<DfsFrame> stack;
      stack.reserve(cn);
      for (std::size_t seed : dfs_seeds) {
        if (color[seed] != 0) {
          continue;
        }
        color[seed] = 1;
        stack.push_back({seed, 0});
        while (!stack.empty()) {
          DfsFrame& top = stack.back();
          const std::size_t u = top.u;
          if (top.pos < out_edge_ids[u].size()) {
            const std::size_t ei = out_edge_ids[u][top.pos++];
            LocalEdge& e = cedges[ei];
            const std::size_t v = e.reversed ? e.u : e.v;
            if (color[v] == 1) {
              e.reversed = !e.reversed;
            } else if (color[v] == 0) {
              color[v] = 1;
              stack.push_back({v, 0});
            }
          } else {
            color[u] = 2;
            stack.pop_back();
          }
        }
      }
    }

    std::vector<bool> node_has_forward_edge(cn, false);
    std::vector<bool> node_has_reversed_edge(cn, false);
    for (const LocalEdge& e : cedges) {
      if (e.reversed) {
        ++out.feedback_edges_reversed;
        node_has_reversed_edge[e.u] = true;
        node_has_reversed_edge[e.v] = true;
      } else {
        node_has_forward_edge[e.u] = true;
        node_has_forward_edge[e.v] = true;
      }
    }
    std::vector<bool> is_feedback_node(cn, false);
    for (std::size_t i = 0; i < cn; ++i) {
      const bool all_rev = node_has_reversed_edge[i] && !node_has_forward_edge[i];
      const bool flipped_rev =
          nodes[comp.node_indices[i]].is_flipped && node_has_reversed_edge[i];
      is_feedback_node[i] = all_rev || flipped_rev;
    }

    // Step 2: Topological sort, longest-path layering, source pull.
    std::vector<std::vector<std::size_t>> dag_out(cn);
    std::vector<std::vector<std::size_t>> dag_in(cn);
    std::vector<int> in_deg(cn, 0);
    for (std::size_t i = 0; i < cedges.size(); ++i) {
      const std::size_t a = cedges[i].reversed ? cedges[i].v : cedges[i].u;
      const std::size_t b = cedges[i].reversed ? cedges[i].u : cedges[i].v;
      dag_out[a].push_back(b);
      dag_in[b].push_back(a);
      ++in_deg[b];
    }

    auto cmp_orig = [&](std::size_t a, std::size_t b) {
      return nodes[comp.node_indices[a]].orig_id >
             nodes[comp.node_indices[b]].orig_id;
    };
    std::priority_queue<std::size_t, std::vector<std::size_t>, decltype(cmp_orig)>
        topo_pq(cmp_orig);
    for (std::size_t i = 0; i < cn; ++i) {
      if (in_deg[i] == 0) {
        topo_pq.push(i);
      }
    }
    std::vector<std::size_t> topo;
    topo.reserve(cn);
    while (!topo_pq.empty()) {
      const std::size_t u = topo_pq.top();
      topo_pq.pop();
      topo.push_back(u);
      for (std::size_t v : dag_out[u]) {
        if (--in_deg[v] == 0) {
          topo_pq.push(v);
        }
      }
    }

    std::vector<std::size_t> layer(cn, 0);
    for (std::size_t u : topo) {
      for (std::size_t v : dag_out[u]) {
        layer[v] = std::max(layer[v], layer[u] + 1);
      }
    }
    for (std::size_t i = 0; i < cn; ++i) {
      if (nodes[comp.node_indices[i]].pin_to_left_boundary &&
          dag_in[i].empty()) {
        layer[i] = 0;
      }
    }
    if (cfg.pull_sources_right) {
      for (auto it = topo.rbegin(); it != topo.rend(); ++it) {
        const std::size_t u = *it;
        if (!dag_in[u].empty() || dag_out[u].empty() ||
            nodes[comp.node_indices[u]].pin_to_left_boundary) {
          continue;
        }
        std::size_t min_succ = std::numeric_limits<std::size_t>::max();
        for (std::size_t v : dag_out[u]) {
          min_succ = std::min(min_succ, layer[v]);
        }
        if (min_succ > 0 && min_succ != std::numeric_limits<std::size_t>::max()) {
          layer[u] = min_succ - 1;
        }
      }
    }

    std::size_t max_layer = 0;
    for (std::size_t l : layer) {
      max_layer = std::max(max_layer, l);
    }
    if (cfg.align_sinks_right) {
      for (std::size_t i = 0; i < cn; ++i) {
        if (nodes[comp.node_indices[i]].pin_to_right_boundary &&
            dag_out[i].empty()) {
          layer[i] = max_layer;
        }
      }
    }

    // Step 2b: Detect high-fanout global peripheral bus nets & shared NetKey
    // dummy chains.
    std::unordered_set<std::uint64_t> global_bus_nets;
    std::vector<std::uint64_t> global_bus_order;
    if (emit_route_plans && cfg.enable_layered_channel_routing &&
        cfg.global_net_fanout_threshold > 0) {
      struct NetStats {
        std::size_t src = 0;
        std::size_t src_layer = 0;
        std::size_t max_dst_layer = 0;
        std::unordered_set<std::size_t> dst_nodes;
        std::vector<std::size_t> edge_indices;
      };
      std::unordered_map<std::uint64_t, NetStats> net_stats;
      std::vector<std::uint64_t> net_keys_ordered;
      for (std::size_t ei = 0; ei < cedges.size(); ++ei) {
        const LocalEdge& e = cedges[ei];
        if (e.reversed || layer[e.v] <= layer[e.u] ||
            (e.u_dirs & kRight) == 0 || (e.v_dirs & kLeft) == 0) {
          continue;
        }
        auto it = net_stats.find(e.net_key);
        if (it == net_stats.end()) {
          net_keys_ordered.push_back(e.net_key);
          it = net_stats.emplace(e.net_key, NetStats{}).first;
          it->second.src = e.u;
          it->second.src_layer = layer[e.u];
          it->second.max_dst_layer = layer[e.v];
        } else {
          it->second.max_dst_layer =
              std::max(it->second.max_dst_layer, layer[e.v]);
        }
        it->second.dst_nodes.insert(e.v);
        it->second.edge_indices.push_back(ei);
      }
      for (std::uint64_t nk : net_keys_ordered) {
        const NetStats& st = net_stats.at(nk);
        if (st.dst_nodes.size() >= cfg.global_net_fanout_threshold &&
            st.max_dst_layer > st.src_layer + 3) {
          global_bus_nets.insert(nk);
          global_bus_order.push_back(nk);
        }
      }
      out.global_bus_net_count += global_bus_nets.size();
    }

    // Group non-global-bus forward edges by net_key when shared NetKey dummies
    // are enabled, so each multi-layer net creates at most 1 dummy per layer.
    struct SharedNetSpan {
      std::size_t src_node = 0;
      std::size_t src_layer = 0;
      double src_pin_y = 0.5;
      std::size_t max_dst_layer = 0;
      Id min_edge_id = 0;
      std::vector<std::size_t> direct_edge_indices;  // span <= 1
      std::vector<std::size_t> long_edge_indices;    // span > 1
    };
    std::unordered_map<std::uint64_t, SharedNetSpan> shared_nets;
    std::vector<std::uint64_t> shared_net_keys;
    std::size_t comp_dummies = 0;

    if (cfg.enable_shared_net_dummies) {
      for (std::size_t ei = 0; ei < cedges.size(); ++ei) {
        const LocalEdge& e = cedges[ei];
        if (global_bus_nets.count(e.net_key)) {
          continue;
        }
        if (e.reversed) {
          const std::size_t l0 = layer[e.v];
          const std::size_t l1 = layer[e.u];
          if (l1 > l0 + 1) {
            comp_dummies += (l1 - l0 - 1);
          }
          continue;
        }
        auto it = shared_nets.find(e.net_key);
        if (it == shared_nets.end()) {
          shared_net_keys.push_back(e.net_key);
          it = shared_nets.emplace(e.net_key, SharedNetSpan{}).first;
          it->second.src_node = e.u;
          it->second.src_layer = layer[e.u];
          it->second.src_pin_y = e.u_pin_y;
          it->second.max_dst_layer = layer[e.v];
          it->second.min_edge_id = e.orig_id;
        } else {
          it->second.max_dst_layer =
              std::max(it->second.max_dst_layer, layer[e.v]);
          it->second.min_edge_id = std::min(it->second.min_edge_id, e.orig_id);
        }
        if (layer[e.v] > layer[e.u] + 1) {
          it->second.long_edge_indices.push_back(ei);
        } else {
          it->second.direct_edge_indices.push_back(ei);
        }
      }
      for (std::uint64_t nk : shared_net_keys) {
        const SharedNetSpan& sp = shared_nets.at(nk);
        if (!sp.long_edge_indices.empty() &&
            sp.max_dst_layer > sp.src_layer + 1) {
          comp_dummies += (sp.max_dst_layer - sp.src_layer - 1);
        }
      }
    } else {
      for (const LocalEdge& e : cedges) {
        if (global_bus_nets.count(e.net_key)) {
          continue;
        }
        const std::size_t a = e.reversed ? e.v : e.u;
        const std::size_t b = e.reversed ? e.u : e.v;
        if (layer[b] > layer[a] + 1) {
          comp_dummies += (layer[b] - layer[a] - 1);
        }
      }
    }

    if (used_budget_nodes + comp_dummies > budget_limit) {
      out.skipped_due_to_budget = true;
      return out;
    }
    used_budget_nodes += comp_dummies;
    out.dummy_node_count += comp_dummies;

    const std::size_t num_layers = max_layer + 1;
    out.layer_count = std::max(out.layer_count, num_layers);

    struct LayeredNode {
      bool is_dummy = false;
      std::size_t local_node_idx = 0;  // valid if !is_dummy
      Id tie_id = 0;
      bool is_feedback = false;
      std::uint64_t dummy_net_key = 0;
      std::size_t layer = 0;
      std::size_t order = 0;
      double width = 0.0;
      double height = 0.0;
      double top_ext = 0.0;
      double bot_ext = 0.0;
      double left_pad = 0.0;
      double right_pad = 0.0;
      double x = 0.0;
      double y = 0.0;
      double occ_t = 0.0;
      double occ_b = 0.0;
      double occ_h = 0.0;
    };
    struct SegEdge {
      std::size_t left_lnode = 0;
      std::size_t right_lnode = 0;
      double left_pin_y = 0.5;
      double right_pin_y = 0.5;
      std::uint64_t net_key = 0;
      double label_width = 0.0;
    };

    std::vector<LayeredNode> lnodes;
    lnodes.reserve(cn + comp_dummies);
    std::vector<std::vector<std::size_t>> layers(num_layers);

    for (std::size_t i = 0; i < cn; ++i) {
      const SubNode& sn = nodes[comp.node_indices[i]];
      LayeredNode ln;
      ln.is_dummy = false;
      ln.local_node_idx = i;
      ln.tie_id = sn.orig_id;
      ln.is_feedback = is_feedback_node[i];
      ln.layer = layer[i];
      ln.width = sn.width;
      ln.height = sn.height;
      ln.top_ext =
          sn.label_top_pad + (sn.has_self_loop ? self_loop_pad : 0.0);
      ln.bot_ext = sn.label_bottom_pad;
      ln.left_pad = sn.label_left_pad;
      ln.right_pad = sn.label_right_pad;
      ln.occ_h = ln.height + ln.top_ext + ln.bot_ext;
      const std::size_t id = lnodes.size();
      lnodes.push_back(ln);
      layers[ln.layer].push_back(id);
    }

    std::vector<SegEdge> seg_edges;
    seg_edges.reserve(ce + comp_dummies);
    // Per cedges[ei], stores dummy lnode indices [l0+1 .. l1-1].
    std::vector<std::vector<std::size_t>> edge_dummy_lnodes(cedges.size());

    if (cfg.enable_shared_net_dummies) {
      // 1) Shared NetKey forward dummy chains.
      for (std::uint64_t nk : shared_net_keys) {
        const SharedNetSpan& sp = shared_nets.at(nk);
        for (std::size_t ei : sp.direct_edge_indices) {
          const LocalEdge& e = cedges[ei];
          seg_edges.push_back(
              {e.u, e.v, e.u_pin_y, e.v_pin_y, e.net_key, e.label_width});
        }
        if (sp.long_edge_indices.empty() ||
            sp.max_dst_layer <= sp.src_layer + 1) {
          continue;
        }
        std::vector<std::size_t> chain_dummies;
        chain_dummies.reserve(sp.max_dst_layer - sp.src_layer - 1);
        std::size_t prev_lnode = sp.src_node;
        double prev_pin_y = sp.src_pin_y;
        for (std::size_t ml = sp.src_layer + 1; ml < sp.max_dst_layer; ++ml) {
          LayeredNode d;
          d.is_dummy = true;
          d.tie_id = sp.min_edge_id;
          d.is_feedback = false;
          d.dummy_net_key = nk;
          d.layer = ml;
          d.occ_h = dummy_h;
          const std::size_t d_id = lnodes.size();
          lnodes.push_back(d);
          layers[ml].push_back(d_id);
          chain_dummies.push_back(d_id);
          seg_edges.push_back({prev_lnode, d_id, prev_pin_y, 0.5, nk, 0.0});
          prev_lnode = d_id;
          prev_pin_y = 0.5;
        }
        for (std::size_t ei : sp.long_edge_indices) {
          const LocalEdge& e = cedges[ei];
          const std::size_t l0 = layer[e.u];
          const std::size_t l1 = layer[e.v];
          const std::size_t count = l1 - l0 - 1;
          edge_dummy_lnodes[ei].assign(chain_dummies.begin(),
                                       chain_dummies.begin() + count);
          const std::size_t last_d = chain_dummies[count - 1];
          seg_edges.push_back(
              {last_d, e.v, 0.5, e.v_pin_y, e.net_key, e.label_width});
        }
      }
      // 2) Reversed feedback edges still split individually so FAS layout stays
      //    symmetric with V2 until V3-B reverse layering lands.
      for (std::size_t ei = 0; ei < cedges.size(); ++ei) {
        const LocalEdge& e = cedges[ei];
        if (!e.reversed) {
          continue;
        }
        const std::size_t left_node = e.v;
        const std::size_t right_node = e.u;
        const double left_pin_y = e.v_pin_y;
        const double right_pin_y = e.u_pin_y;
        const std::size_t l0 = layer[left_node];
        const std::size_t l1 = layer[right_node];
        if (l1 <= l0 + 1) {
          seg_edges.push_back({left_node, right_node, left_pin_y, right_pin_y,
                               e.net_key, e.label_width});
        } else {
          std::size_t prev_lnode = left_node;
          double prev_pin_y = left_pin_y;
          for (std::size_t ml = l0 + 1; ml < l1; ++ml) {
            LayeredNode d;
            d.is_dummy = true;
            d.tie_id = e.orig_id;
            d.is_feedback = true;
            d.dummy_net_key = e.net_key;
            d.layer = ml;
            d.occ_h = dummy_h;
            const std::size_t d_id = lnodes.size();
            lnodes.push_back(d);
            layers[ml].push_back(d_id);
            seg_edges.push_back(
                {prev_lnode, d_id, prev_pin_y, 0.5, e.net_key, 0.0});
            prev_lnode = d_id;
            prev_pin_y = 0.5;
          }
          seg_edges.push_back({prev_lnode, right_node, 0.5, right_pin_y,
                               e.net_key, e.label_width});
        }
      }
    } else {
      for (std::size_t ei = 0; ei < cedges.size(); ++ei) {
        const LocalEdge& e = cedges[ei];
        if (global_bus_nets.count(e.net_key)) {
          continue;
        }
        const std::size_t left_node = e.reversed ? e.v : e.u;
        const std::size_t right_node = e.reversed ? e.u : e.v;
        const double left_pin_y = e.reversed ? e.v_pin_y : e.u_pin_y;
        const double right_pin_y = e.reversed ? e.u_pin_y : e.v_pin_y;
        const std::size_t l0 = layer[left_node];
        const std::size_t l1 = layer[right_node];
        if (l1 <= l0 + 1) {
          seg_edges.push_back({left_node, right_node, left_pin_y, right_pin_y,
                               e.net_key, e.label_width});
        } else {
          std::size_t prev_lnode = left_node;
          double prev_pin_y = left_pin_y;
          for (std::size_t ml = l0 + 1; ml < l1; ++ml) {
            LayeredNode d;
            d.is_dummy = true;
            d.tie_id = e.orig_id;
            d.is_feedback = e.reversed;
            d.dummy_net_key = e.net_key;
            d.layer = ml;
            d.occ_h = dummy_h;
            const std::size_t d_id = lnodes.size();
            lnodes.push_back(d);
            layers[ml].push_back(d_id);
            if (!e.reversed) {
              edge_dummy_lnodes[ei].push_back(d_id);
            }
            seg_edges.push_back(
                {prev_lnode, d_id, prev_pin_y, 0.5, e.net_key, 0.0});
            prev_lnode = d_id;
            prev_pin_y = 0.5;
          }
          seg_edges.push_back({prev_lnode, right_node, 0.5, right_pin_y,
                               e.net_key, e.label_width});
        }
      }
    }

    std::vector<std::vector<std::size_t>> layer_edges(
        num_layers > 0 ? num_layers - 1 : 0);
    std::vector<std::vector<std::size_t>> in_segs(lnodes.size());
    std::vector<std::vector<std::size_t>> out_segs(lnodes.size());
    for (std::size_t si = 0; si < seg_edges.size(); ++si) {
      const auto& se = seg_edges[si];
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
    for (std::size_t l = 0; l < num_layers; ++l) {
      std::sort(layers[l].begin(), layers[l].end(),
                [&](std::size_t a, std::size_t b) {
                  const LayeredNode& na = lnodes[a];
                  const LayeredNode& nb = lnodes[b];
                  if (na.is_feedback != nb.is_feedback) {
                    return !na.is_feedback;
                  }
                  if (na.is_dummy != nb.is_dummy) {
                    return !na.is_dummy;
                  }
                  if (na.tie_id != nb.tie_id) {
                    return na.tie_id < nb.tie_id;
                  }
                  return a < b;
                });
      refresh_orders(l);
    }

    // Step 3: Port-aware O(E log E) Fenwick-tree crossing minimization.
    auto count_bipartite_crossings = [&](std::size_t l) -> std::size_t {
      if (l >= layer_edges.size() || layer_edges[l].size() < 2) {
        return 0;
      }
      struct CrossItem {
        std::size_t l_ord = 0;
        double l_pin = 0.5;
        std::size_t r_ord = 0;
        double r_pin = 0.5;
      };
      std::vector<CrossItem> items;
      items.reserve(layer_edges[l].size());
      for (std::size_t si : layer_edges[l]) {
        const SegEdge& se = seg_edges[si];
        items.push_back({lnodes[se.left_lnode].order, se.left_pin_y,
                         lnodes[se.right_lnode].order, se.right_pin_y});
      }
      std::vector<std::pair<std::size_t, double>> right_keys;
      right_keys.reserve(items.size());
      for (const auto& it : items) {
        right_keys.emplace_back(it.r_ord, it.r_pin);
      }
      std::sort(right_keys.begin(), right_keys.end());
      right_keys.erase(std::unique(right_keys.begin(), right_keys.end()),
                       right_keys.end());

      std::sort(items.begin(), items.end(),
                [](const CrossItem& a, const CrossItem& b) {
                  if (a.l_ord != b.l_ord) {
                    return a.l_ord < b.l_ord;
                  }
                  if (a.l_pin != b.l_pin) {
                    return a.l_pin < b.l_pin;
                  }
                  if (a.r_ord != b.r_ord) {
                    return a.r_ord < b.r_ord;
                  }
                  return a.r_pin < b.r_pin;
                });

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
    out.crossings_before += initial_crossings;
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
                       0.4 * (se.left_pin_y - 0.5);
              }
              val = sum / static_cast<double>(inc.size());
            }
            keys.emplace_back(val, lid);
          }
          std::sort(keys.begin(), keys.end(),
                    [&](const auto& a, const auto& b) {
                      if (std::abs(a.first - b.first) > 1e-9) {
                        return a.first < b.first;
                      }
                      const LayeredNode& na = lnodes[a.second];
                      const LayeredNode& nb = lnodes[b.second];
                      if (na.is_feedback != nb.is_feedback) {
                        return !na.is_feedback;
                      }
                      if (na.tie_id != nb.tie_id) {
                        return na.tie_id < nb.tie_id;
                      }
                      return a.second < b.second;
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
                       0.4 * (se.right_pin_y - 0.5);
              }
              val = sum / static_cast<double>(out_s.size());
            }
            keys.emplace_back(val, lid);
          }
          std::sort(keys.begin(), keys.end(),
                    [&](const auto& a, const auto& b) {
                      if (std::abs(a.first - b.first) > 1e-9) {
                        return a.first < b.first;
                      }
                      const LayeredNode& na = lnodes[a.second];
                      const LayeredNode& nb = lnodes[b.second];
                      if (na.is_feedback != nb.is_feedback) {
                        return !na.is_feedback;
                      }
                      if (na.tie_id != nb.tie_id) {
                        return na.tie_id < nb.tie_id;
                      }
                      return a.second < b.second;
                    });
          for (std::size_t i = 0; i < keys.size(); ++i) {
            layers[l][i] = keys[i].second;
          }
          refresh_orders(l);
        }
      }

      if (cn <= 2000) {
        for (std::size_t l = 0; l < num_layers; ++l) {
          if (layers[l].size() < 2 || layers[l].size() > 128) {
            continue;
          }
          std::size_t cur_c = crossings_around(l);
          for (std::size_t i = 0; i + 1 < layers[l].size(); ++i) {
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
    out.crossings_after += best_crossings;

    // Step 4a: Vertical Y assignment & port-straightening relaxation FIRST so
    // Step 4b can measure true max concurrent vertical tracks T_max(L).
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
            const std::size_t nbr_id =
                use_incoming ? se.left_lnode : se.right_lnode;
            const double nbr_rel_y = use_incoming ? se.left_pin_y : se.right_pin_y;
            const double my_rel_y = use_incoming ? se.right_pin_y : se.left_pin_y;
            const LayeredNode& nbr = lnodes[nbr_id];
            const double nbr_world_y =
                nbr.is_dummy ? (nbr.occ_t + nbr.occ_h * 0.5)
                             : (nbr.y + nbr_rel_y * nbr.height);
            const double my_offset =
                ln.is_dummy ? (ln.occ_h * 0.5)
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
            const double clamped_t = ClampVal(desired_t, min_t, max_t);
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

    // Step 4b: Dynamic corridor width by T_max(L) + edge label width + end
    // clearance.
    std::vector<double> col_w(num_layers, 0.0);
    for (std::size_t l = 0; l < num_layers; ++l) {
      for (std::size_t lid : layers[l]) {
        const LayeredNode& ln = lnodes[lid];
        if (!ln.is_dummy) {
          col_w[l] = std::max(col_w[l], ln.width + ln.left_pad + ln.right_pad);
        }
      }
    }

    std::vector<double> col_x(num_layers, 0.0);
    for (std::size_t l = 0; l + 1 < num_layers; ++l) {
      std::unordered_map<std::uint64_t, std::pair<double, double>> net_spans;
      double max_label_w = 0.0;
      for (std::size_t si : layer_edges[l]) {
        const SegEdge& se = seg_edges[si];
        max_label_w = std::max(max_label_w, se.label_width);
        const LayeredNode& ln_u = lnodes[se.left_lnode];
        const LayeredNode& ln_v = lnodes[se.right_lnode];
        const double uy = ln_u.is_dummy ? (ln_u.occ_t + ln_u.occ_h * 0.5)
                                        : (ln_u.y + se.left_pin_y * ln_u.height);
        const double vy = ln_v.is_dummy ? (ln_v.occ_t + ln_v.occ_h * 0.5)
                                        : (ln_v.y + se.right_pin_y * ln_v.height);
        const double lo = std::min(uy, vy);
        const double hi = std::max(uy, vy);
        if (hi - lo < 0.5) {
          continue;
        }
        auto it = net_spans.find(se.net_key);
        if (it == net_spans.end()) {
          net_spans.emplace(se.net_key, std::make_pair(lo, hi));
        } else {
          it->second.first = std::min(it->second.first, lo);
          it->second.second = std::max(it->second.second, hi);
        }
      }
      std::vector<std::pair<double, double>> intervals;
      intervals.reserve(net_spans.size());
      for (const auto& kv : net_spans) {
        intervals.push_back(kv.second);
      }
      const std::size_t t_max = SweepMaxConcurrentTracks(intervals);
      // Include global bus drops/taps touching this corridor if any.
      const double track_space =
          static_cast<double>(std::max<std::size_t>(1, t_max)) * wire_step;
      const double clear_needed =
          2.0 * end_clear + track_space + max_label_w;
      const double step_ref =
          base_col_gap +
          static_cast<double>(t_max > 0 ? t_max - 1 : 0) * wire_step +
          max_label_w;
      double gap = std::max({base_col_gap, clear_needed, step_ref});
      if (gap > max_col_gap && t_max > 1) {
        const double compact_step = std::max(4.0, wire_step * 0.5);
        const double compact_needed =
            2.0 * end_clear + static_cast<double>(t_max) * compact_step +
            max_label_w;
        gap = std::max(max_col_gap, compact_needed);
      }
      col_x[l + 1] = col_x[l] + col_w[l] + gap;
    }

    for (std::size_t l = 0; l < num_layers; ++l) {
      for (std::size_t lid : layers[l]) {
        LayeredNode& ln = lnodes[lid];
        if (!ln.is_dummy) {
          const double padded_w = ln.width + ln.left_pad + ln.right_pad;
          const double padded_l = col_x[l] + (col_w[l] - padded_w) * 0.5;
          ln.x = padded_l + ln.left_pad;
        } else {
          ln.x = col_x[l] + col_w[l] * 0.5;
        }
      }
    }

    // Reserve top/bottom peripheral bus tracks outside component real nodes.
    double comp_l = std::numeric_limits<double>::max();
    double comp_t = std::numeric_limits<double>::max();
    double comp_r = std::numeric_limits<double>::lowest();
    double comp_b = std::numeric_limits<double>::lowest();
    for (std::size_t i = 0; i < lnodes.size(); ++i) {
      const LayeredNode& ln = lnodes[i];
      if (!ln.is_dummy) {
        comp_l = std::min(comp_l, ln.x - ln.left_pad);
        comp_r = std::max(comp_r, ln.x + ln.width + ln.right_pad);
      }
      comp_t = std::min(comp_t, ln.occ_t);
      comp_b = std::max(comp_b, ln.occ_b);
    }
    if (comp_l == std::numeric_limits<double>::max()) {
      comp_l = 0.0;
      comp_r = 0.0;
    }

    const double bus_step = std::max(8.0, wire_step);
    const double bus_margin = std::max(obs_buf + 8.0, row_gap * 0.5);
    double top_bus_cursor = comp_t - bus_margin;
    double bot_bus_cursor = comp_b + bus_margin;
    std::vector<GlobalBusRouteInfo> gbus_infos;
    if (!global_bus_order.empty()) {
      gbus_infos.reserve(global_bus_order.size());
      for (std::size_t gi = 0; gi < global_bus_order.size(); ++gi) {
        const std::uint64_t nk = global_bus_order[gi];
        GlobalBusRouteInfo info;
        info.net_key = nk;
        info.route_top = (gi % 2 == 0);
        if (info.route_top) {
          info.bus_y_rel = top_bus_cursor;
          comp_t = std::min(comp_t, info.bus_y_rel - bus_step);
          top_bus_cursor -= bus_step;
        } else {
          info.bus_y_rel = bot_bus_cursor;
          comp_b = std::max(comp_b, info.bus_y_rel + bus_step);
          bot_bus_cursor += bus_step;
        }
        gbus_infos.push_back(std::move(info));
      }
    }

    const double dx = -comp_l;
    const double dy = cursor_y - comp_t;
    for (std::size_t i = 0; i < cn; ++i) {
      const LayeredNode& ln = lnodes[i];
      const std::size_t sub_idx = comp.node_indices[ln.local_node_idx];
      const double l = ln.x + dx;
      const double t = ln.y + dy;
      out.node_rects[sub_idx] = {l, t, l + ln.width, t + ln.height};
    }

    if (emit_route_plans) {
      ComponentRoutePlan cplan;
      cplan.layer_real_blocks.resize(num_layers);
      for (std::size_t l = 0; l < num_layers; ++l) {
        for (std::size_t lid : layers[l]) {
          const LayeredNode& ln = lnodes[lid];
          if (!ln.is_dummy) {
            cplan.layer_real_blocks[l].push_back(
                nodes[comp.node_indices[ln.local_node_idx]].orig_id);
          }
        }
      }

      std::unordered_map<std::size_t, std::size_t> dummy_slot_by_lnode;
      for (std::size_t l = 0; l < num_layers; ++l) {
        for (std::size_t lid : layers[l]) {
          const LayeredNode& ln = lnodes[lid];
          if (!ln.is_dummy) {
            continue;
          }
          LayerDummySlot slot;
          slot.dummy_id = cplan.dummies.size();
          slot.layer = ln.layer;
          slot.net_key = ln.dummy_net_key;
          slot.y_rel = ln.occ_t + ln.occ_h * 0.5 + dy;
          slot.height = ln.occ_h;
          dummy_slot_by_lnode.emplace(lid, slot.dummy_id);
          cplan.dummies.push_back(slot);
        }
      }

      std::unordered_map<std::uint64_t, GlobalBusRouteInfo*> gbus_by_net;
      cplan.global_buses = std::move(gbus_infos);
      for (GlobalBusRouteInfo& gb : cplan.global_buses) {
        gb.bus_y_rel += dy;
        gbus_by_net.emplace(gb.net_key, &gb);
      }

      cplan.edges.reserve(cedges.size());
      for (std::size_t ei = 0; ei < cedges.size(); ++ei) {
        const LocalEdge& e = cedges[ei];
        if (e.reversed) {
          continue;  // Feedback reversed edges fall back cleanly in V3-A.
        }
        RoutedEdgePlan ep;
        ep.conn_id = e.orig_id;
        ep.src_block = nodes[comp.node_indices[e.u]].orig_id;
        ep.src_pin = e.src_pin_id;
        ep.dst_block = nodes[comp.node_indices[e.v]].orig_id;
        ep.dst_pin = e.dst_pin_id;
        ep.net_key = e.net_key;
        ep.src_layer = layer[e.u];
        ep.dst_layer = layer[e.v];
        const auto git = gbus_by_net.find(e.net_key);
        if (git != gbus_by_net.end() && ep.dst_layer > ep.src_layer + 0 &&
            (e.u_dirs & kRight) != 0 && (e.v_dirs & kLeft) != 0) {
          ep.is_global_bus = true;
          git->second->src_block = ep.src_block;
          git->second->src_pin = ep.src_pin;
          git->second->src_layer = ep.src_layer;
          git->second->edge_ids.push_back(ep.conn_id);
        } else {
          for (std::size_t dlid : edge_dummy_lnodes[ei]) {
            const auto dit = dummy_slot_by_lnode.find(dlid);
            if (dit != dummy_slot_by_lnode.end()) {
              ep.dummy_slot_indices.push_back(dit->second);
            }
          }
        }
        cplan.edges.push_back(std::move(ep));
      }
      out.comp_plans.push_back(std::move(cplan));
    }

    accumulate_bbox(0.0, cursor_y, comp_r - comp_l,
                    cursor_y + (comp_b - comp_t));
    cursor_y += (comp_b - comp_t) + comp_gap;
  }

  // Pack isolated nodes neatly in rows at the bottom.
  if (!isolated_nodes.empty()) {
    const std::size_t k = isolated_nodes.size();
    const std::size_t cols =
        std::max<std::size_t>(1, static_cast<std::size_t>(std::ceil(std::sqrt(
                                     static_cast<double>(k)))));
    double row_x = 0.0;
    double row_y = cursor_y;
    double row_max_h = 0.0;
    for (std::size_t idx = 0; idx < k; ++idx) {
      if (idx > 0 && idx % cols == 0) {
        row_x = 0.0;
        row_y += row_max_h + row_gap;
        row_max_h = 0.0;
      }
      const std::size_t sub_idx = isolated_nodes[idx];
      const SubNode& sn = nodes[sub_idx];
      const double top_ext =
          sn.label_top_pad + (sn.has_self_loop ? self_loop_pad : 0.0);
      const double occ_w = sn.width + sn.label_left_pad + sn.label_right_pad;
      const double occ_h = sn.height + top_ext + sn.label_bottom_pad;
      const double l = row_x + sn.label_left_pad;
      const double t = row_y + top_ext;
      out.node_rects[sub_idx] = {l, t, l + sn.width, t + sn.height};
      accumulate_bbox(row_x, row_y, row_x + occ_w, row_y + occ_h);
      row_x += occ_w + base_col_gap;
      row_max_h = std::max(row_max_h, occ_h);
    }
    out.layer_count = std::max<std::size_t>(out.layer_count, 1);
  }

  if (has_placed) {
    out.bbox_l = global_l;
    out.bbox_t = global_t;
    out.bbox_r = global_r;
    out.bbox_b = global_b;
  }
  return out;
}

}  // namespace

LayoutResult ComputeLayeredLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints) {
  const auto t_start = std::chrono::steady_clock::now();
  LayoutResult result;
  if (blocks.empty()) {
    return result;
  }

  std::vector<Id> all_ids;
  all_ids.reserve(blocks.size());
  for (const auto& entry : blocks) {
    all_ids.push_back(entry.first);
  }
  std::sort(all_ids.begin(), all_ids.end());

  auto get_hint = [&](Id id) -> BlockLayoutHint {
    const auto it = hints.find(id);
    return it == hints.end() ? BlockLayoutHint{} : it->second;
  };
  auto get_edge_hint = [&](Id cid) -> EdgeLayoutHint {
    const auto it = edge_hints.find(cid);
    return it == edge_hints.end() ? EdgeLayoutHint{} : it->second;
  };

  std::vector<Id> movable_ids;
  std::vector<Rect> locked_rects;
  std::unordered_set<Id> movable_set;
  movable_ids.reserve(all_ids.size());
  movable_set.reserve(all_ids.size());

  bool has_orig_bbox = false;
  Rect orig_bbox{};
  for (Id id : all_ids) {
    const BlockLayoutHint h = get_hint(id);
    const Rect& r = blocks.at(id).rect;
    if (h.locked) {
      locked_rects.push_back(r);
      continue;
    }
    movable_ids.push_back(id);
    movable_set.insert(id);
    if (!has_orig_bbox) {
      has_orig_bbox = true;
      orig_bbox = r;
    } else {
      orig_bbox.l = std::min(orig_bbox.l, r.l);
      orig_bbox.t = std::min(orig_bbox.t, r.t);
      orig_bbox.r = std::max(orig_bbox.r, r.r);
      orig_bbox.b = std::max(orig_bbox.b, r.b);
    }
  }

  if (movable_ids.empty()) {
    result.elapsed_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t_start)
                            .count();
    return result;
  }

  std::unordered_map<Id, bool> has_self_loop;
  std::vector<Id> conn_ids;
  conn_ids.reserve(conns.size());
  for (const auto& entry : conns) {
    conn_ids.push_back(entry.first);
  }
  std::sort(conn_ids.begin(), conn_ids.end());

  struct CleanConn {
    Id id = 0;
    Id src = 0;
    Id dst = 0;
    Id sp = 0;
    Id dp = 0;
    double src_pin_y = 0.5;
    double dst_pin_y = 0.5;
    unsigned src_dirs = 0;
    unsigned dst_dirs = 0;
    std::uint64_t net_key = 0;
    double label_width = 0.0;
    double label_height = 0.0;
  };
  std::vector<CleanConn> clean_conns;
  clean_conns.reserve(conn_ids.size());
  std::vector<Id> non_layered_conns;

  for (Id cid : conn_ids) {
    const Conn& c = conns.at(cid);
    if (!movable_set.count(c.src) || !movable_set.count(c.dst)) {
      non_layered_conns.push_back(cid);
      continue;
    }
    if (c.src == c.dst) {
      has_self_loop[c.src] = true;
      non_layered_conns.push_back(cid);
      continue;
    }
    unsigned sdirs = 0;
    unsigned ddirs = 0;
    const double sy = FindPinRelY(blocks.at(c.src), c.sp, &sdirs);
    const double dy = FindPinRelY(blocks.at(c.dst), c.dp, &ddirs);
    const EdgeLayoutHint eh = get_edge_hint(cid);
    clean_conns.push_back({cid, c.src, c.dst, c.sp, c.dp, sy, dy, sdirs, ddirs,
                           MakeNetKey(c.src, c.sp), eh.label_width,
                           eh.label_height});
  }

  // Group by Area when respect_areas is enabled.
  std::unordered_map<Id, std::vector<Id>> area_members;
  std::vector<Id> area_ids;
  if (cfg.respect_areas) {
    for (Id id : movable_ids) {
      const Id aid = get_hint(id).area_id;
      if (aid != 0) {
        if (!area_members.count(aid)) {
          area_ids.push_back(aid);
        }
        area_members[aid].push_back(id);
      }
    }
    std::sort(area_ids.begin(), area_ids.end());
  }

  std::vector<std::pair<Id, Rect>> placed_blocks;
  std::vector<std::pair<Id, Rect>> placed_areas;
  placed_blocks.reserve(movable_ids.size());
  placed_areas.reserve(area_ids.size());

  constexpr double kAreaTitleHeight = 24.0;
  const double area_pad = std::max(4.0, cfg.area_padding);
  std::size_t remaining_budget =
      std::max<std::size_t>(movable_ids.size(), cfg.max_total_nodes_budget);

  std::vector<ComponentRoutePlan> all_route_plans;

  if (cfg.respect_areas && !area_ids.empty()) {
    struct InnerAreaLayout {
      Id area_id = 0;
      std::vector<Id> block_ids;
      std::vector<Rect> rel_rects;
      Rect rel_area_box{};
      std::unordered_map<Id, std::size_t> local_pos;
      double inner_offset_x = 0.0;
      double inner_offset_y = 0.0;
      std::vector<ComponentRoutePlan> comp_plans;
    };
    std::unordered_map<Id, InnerAreaLayout> inner_layouts;
    for (Id aid : area_ids) {
      InnerAreaLayout inner;
      inner.area_id = aid;
      inner.block_ids = area_members.at(aid);
      std::vector<SubNode> snodes;
      snodes.reserve(inner.block_ids.size());
      for (std::size_t i = 0; i < inner.block_ids.size(); ++i) {
        const Id bid = inner.block_ids[i];
        inner.local_pos.emplace(bid, i);
        const Block& blk = blocks.at(bid);
        const BlockLayoutHint h = get_hint(bid);
        snodes.push_back({bid, blk.rect.r - blk.rect.l, blk.rect.b - blk.rect.t,
                          h.pin_to_left_boundary, h.pin_to_right_boundary,
                          h.is_flipped, has_self_loop[bid], h.is_state_or_delay,
                          h.allow_auto_flip, h.has_orig_pos, h.orig_center_y,
                          h.min_content_width, h.label_top_pad,
                          h.label_bottom_pad, h.label_left_pad,
                          h.label_right_pad});
      }
      std::vector<SubEdge> sedges;
      for (const CleanConn& cc : clean_conns) {
        const auto sit = inner.local_pos.find(cc.src);
        const auto dit = inner.local_pos.find(cc.dst);
        if (sit != inner.local_pos.end() && dit != inner.local_pos.end()) {
          sedges.push_back({cc.id, sit->second, dit->second, cc.sp, cc.dp,
                            cc.src_pin_y, cc.dst_pin_y, cc.src_dirs,
                            cc.dst_dirs, cc.net_key, cc.label_width,
                            cc.label_height});
        }
      }
      SubLayoutOutput sub_out = LayoutSubgraph(
          snodes, sedges, cfg, remaining_budget, /*emit_route_plans=*/true);
      if (sub_out.skipped_due_to_budget) {
        result.skipped_due_to_budget = true;
        result.elapsed_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - t_start)
                                .count();
        return result;
      }
      result.feedback_edges_reversed += sub_out.feedback_edges_reversed;
      result.crossings_before += sub_out.crossings_before;
      result.crossings_after += sub_out.crossings_after;
      result.dummy_node_count += sub_out.dummy_node_count;
      result.global_bus_net_count += sub_out.global_bus_net_count;
      result.layer_count = std::max(result.layer_count, sub_out.layer_count);

      const double origin_x = area_pad - sub_out.bbox_l;
      const double origin_y = area_pad + kAreaTitleHeight - sub_out.bbox_t;
      inner.inner_offset_x = origin_x;
      inner.inner_offset_y = origin_y;
      inner.rel_rects.reserve(sub_out.node_rects.size());
      for (const Rect& r : sub_out.node_rects) {
        inner.rel_rects.push_back(
            {r.l + origin_x, r.t + origin_y, r.r + origin_x, r.b + origin_y});
      }
      const double aw = (sub_out.bbox_r - sub_out.bbox_l) + 2.0 * area_pad;
      const double ah =
          (sub_out.bbox_b - sub_out.bbox_t) + 2.0 * area_pad + kAreaTitleHeight;
      inner.rel_area_box = {0.0, 0.0, aw, ah};
      inner.comp_plans = std::move(sub_out.comp_plans);
      inner_layouts.emplace(aid, std::move(inner));
    }

    // Build top-level super-graph combining Areas + free movable blocks.
    std::vector<SubNode> top_nodes;
    struct TopMapping {
      bool is_area = false;
      Id id = 0;
    };
    std::vector<TopMapping> top_map;
    std::unordered_map<Id, std::size_t> block_to_top;

    for (Id aid : area_ids) {
      const auto& inner = inner_layouts.at(aid);
      const std::size_t tidx = top_nodes.size();
      top_map.push_back({true, aid});
      top_nodes.push_back({aid, inner.rel_area_box.r, inner.rel_area_box.b,
                           false, false, false, false, false, false, false, 0.0,
                           0.0, 0.0, 0.0, 0.0, 0.0});
      for (Id bid : inner.block_ids) {
        block_to_top.emplace(bid, tidx);
      }
    }
    for (Id bid : movable_ids) {
      const BlockLayoutHint h = get_hint(bid);
      if (h.area_id != 0) {
        continue;
      }
      const std::size_t tidx = top_nodes.size();
      top_map.push_back({false, bid});
      const Block& blk = blocks.at(bid);
      top_nodes.push_back({bid, blk.rect.r - blk.rect.l,
                           blk.rect.b - blk.rect.t, h.pin_to_left_boundary,
                           h.pin_to_right_boundary, h.is_flipped,
                           has_self_loop[bid], h.is_state_or_delay,
                           h.allow_auto_flip, h.has_orig_pos, h.orig_center_y,
                           h.min_content_width, h.label_top_pad,
                           h.label_bottom_pad, h.label_left_pad,
                           h.label_right_pad});
      block_to_top.emplace(bid, tidx);
    }

    std::vector<SubEdge> top_edges;
    for (const CleanConn& cc : clean_conns) {
      const std::size_t u = block_to_top.at(cc.src);
      const std::size_t v = block_to_top.at(cc.dst);
      if (u == v) {
        continue;
      }
      // Cross-Area edges fall back cleanly in V3-A.
      if (top_map[u].is_area || top_map[v].is_area) {
        non_layered_conns.push_back(cc.id);
      }
      double sy = cc.src_pin_y;
      if (top_map[u].is_area) {
        const auto& inner = inner_layouts.at(top_map[u].id);
        const Rect& r = inner.rel_rects[inner.local_pos.at(cc.src)];
        const double py = r.t + sy * (r.b - r.t);
        sy = ClampVal(py / std::max(1.0, inner.rel_area_box.b), 0.0, 1.0);
      }
      double dy = cc.dst_pin_y;
      if (top_map[v].is_area) {
        const auto& inner = inner_layouts.at(top_map[v].id);
        const Rect& r = inner.rel_rects[inner.local_pos.at(cc.dst)];
        const double py = r.t + dy * (r.b - r.t);
        dy = ClampVal(py / std::max(1.0, inner.rel_area_box.b), 0.0, 1.0);
      }
      top_edges.push_back({cc.id, u, v, cc.sp, cc.dp, sy, dy, cc.src_dirs,
                           cc.dst_dirs, cc.net_key, cc.label_width,
                           cc.label_height});
    }

    SubLayoutOutput top_out = LayoutSubgraph(
        top_nodes, top_edges, cfg, remaining_budget, /*emit_route_plans=*/true);
    if (top_out.skipped_due_to_budget) {
      result.skipped_due_to_budget = true;
      result.elapsed_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t_start)
                              .count();
      return result;
    }
    result.feedback_edges_reversed += top_out.feedback_edges_reversed;
    result.crossings_before += top_out.crossings_before;
    result.crossings_after += top_out.crossings_after;
    result.dummy_node_count += top_out.dummy_node_count;
    result.global_bus_net_count += top_out.global_bus_net_count;
    result.layer_count = std::max(result.layer_count, top_out.layer_count);

    for (std::size_t i = 0; i < top_map.size(); ++i) {
      const Rect& r = top_out.node_rects[i];
      if (top_map[i].is_area) {
        const Id aid = top_map[i].id;
        auto& inner = inner_layouts.at(aid);
        placed_areas.emplace_back(aid, r);
        for (std::size_t j = 0; j < inner.block_ids.size(); ++j) {
          const Rect& rr = inner.rel_rects[j];
          placed_blocks.emplace_back(
              inner.block_ids[j],
              Rect{r.l + rr.l, r.t + rr.t, r.l + rr.r, r.t + rr.b});
        }
        for (ComponentRoutePlan& cplan : inner.comp_plans) {
          cplan.offset_x = r.l + inner.inner_offset_x;
          cplan.offset_y = r.t + inner.inner_offset_y;
          all_route_plans.push_back(std::move(cplan));
        }
      } else {
        placed_blocks.emplace_back(top_map[i].id, r);
      }
    }

    // For top-level free-block edges, strip Area-supernode edges from top plans.
    for (ComponentRoutePlan& tplan : top_out.comp_plans) {
      ComponentRoutePlan free_plan;
      free_plan.layer_real_blocks.resize(tplan.layer_real_blocks.size());
      std::unordered_set<Id> area_id_set(area_ids.begin(), area_ids.end());
      std::unordered_set<Id> free_set;
      for (std::size_t l = 0; l < tplan.layer_real_blocks.size(); ++l) {
        for (Id nid : tplan.layer_real_blocks[l]) {
          if (!area_id_set.count(nid)) {
            free_plan.layer_real_blocks[l].push_back(nid);
            free_set.insert(nid);
          }
        }
      }
      free_plan.dummies = std::move(tplan.dummies);
      free_plan.global_buses = std::move(tplan.global_buses);
      for (RoutedEdgePlan& ep : tplan.edges) {
        if (free_set.count(ep.src_block) && free_set.count(ep.dst_block)) {
          free_plan.edges.push_back(std::move(ep));
        } else {
          non_layered_conns.push_back(ep.conn_id);
        }
      }
      if (!free_plan.edges.empty()) {
        all_route_plans.push_back(std::move(free_plan));
      }
    }
  } else {
    std::vector<SubNode> snodes;
    snodes.reserve(movable_ids.size());
    std::unordered_map<Id, std::size_t> id_to_idx;
    id_to_idx.reserve(movable_ids.size());
    for (std::size_t i = 0; i < movable_ids.size(); ++i) {
      const Id bid = movable_ids[i];
      id_to_idx.emplace(bid, i);
      const Block& blk = blocks.at(bid);
      const BlockLayoutHint h = get_hint(bid);
      snodes.push_back({bid, blk.rect.r - blk.rect.l, blk.rect.b - blk.rect.t,
                        h.pin_to_left_boundary, h.pin_to_right_boundary,
                        h.is_flipped, has_self_loop[bid], h.is_state_or_delay,
                        h.allow_auto_flip, h.has_orig_pos, h.orig_center_y,
                        h.min_content_width, h.label_top_pad,
                        h.label_bottom_pad, h.label_left_pad,
                        h.label_right_pad});
    }
    std::vector<SubEdge> sedges;
    sedges.reserve(clean_conns.size());
    for (const CleanConn& cc : clean_conns) {
      sedges.push_back({cc.id, id_to_idx.at(cc.src), id_to_idx.at(cc.dst),
                        cc.sp, cc.dp, cc.src_pin_y, cc.dst_pin_y, cc.src_dirs,
                        cc.dst_dirs, cc.net_key, cc.label_width,
                        cc.label_height});
    }
    SubLayoutOutput sub_out = LayoutSubgraph(
        snodes, sedges, cfg, remaining_budget, /*emit_route_plans=*/true);
    if (sub_out.skipped_due_to_budget) {
      result.skipped_due_to_budget = true;
      result.elapsed_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t_start)
                              .count();
      return result;
    }
    result.feedback_edges_reversed = sub_out.feedback_edges_reversed;
    result.crossings_before = sub_out.crossings_before;
    result.crossings_after = sub_out.crossings_after;
    result.dummy_node_count = sub_out.dummy_node_count;
    result.global_bus_net_count = sub_out.global_bus_net_count;
    result.layer_count = sub_out.layer_count;
    for (std::size_t i = 0; i < movable_ids.size(); ++i) {
      placed_blocks.emplace_back(movable_ids[i], sub_out.node_rects[i]);
    }
    all_route_plans = std::move(sub_out.comp_plans);
  }

  // Grid snap individual block origins while preserving exact width & height.
  if (cfg.grid_snap > 0.0) {
    for (auto& kv : placed_blocks) {
      const double w = kv.second.r - kv.second.l;
      const double h = kv.second.b - kv.second.t;
      const double nl = SnapValue(kv.second.l, cfg.grid_snap);
      const double nt = SnapValue(kv.second.t, cfg.grid_snap);
      kv.second = {nl, nt, nl + w, nt + h};
    }
    if (!placed_areas.empty()) {
      std::unordered_map<Id, Rect> snapped_by_block;
      snapped_by_block.reserve(placed_blocks.size());
      for (const auto& kv : placed_blocks) {
        snapped_by_block.emplace(kv.first, kv.second);
      }
      for (auto& akv : placed_areas) {
        const auto& members = area_members.at(akv.first);
        double al = std::numeric_limits<double>::max();
        double at = std::numeric_limits<double>::max();
        double ar = std::numeric_limits<double>::lowest();
        double ab = std::numeric_limits<double>::lowest();
        for (Id bid : members) {
          const Rect& br = snapped_by_block.at(bid);
          const BlockLayoutHint bh = get_hint(bid);
          const double top_ext =
              bh.label_top_pad +
              (has_self_loop[bid] ? std::max(0.0, cfg.self_loop_headroom)
                                  : 0.0);
          al = std::min(al, br.l - bh.label_left_pad);
          ar = std::max(ar, br.r + bh.label_right_pad);
          at = std::min(at, br.t - top_ext);
          ab = std::max(ab, br.b + bh.label_bottom_pad);
        }
        akv.second = {al - area_pad, at - area_pad - kAreaTitleHeight,
                      ar + area_pad, ab + area_pad};
      }
    }
  }

  // Anchor centroid back to original movable bounding box center.
  Rect new_bbox{};
  bool has_new_bbox = false;
  for (const auto& kv : placed_blocks) {
    if (!has_new_bbox) {
      has_new_bbox = true;
      new_bbox = kv.second;
    } else {
      new_bbox.l = std::min(new_bbox.l, kv.second.l);
      new_bbox.t = std::min(new_bbox.t, kv.second.t);
      new_bbox.r = std::max(new_bbox.r, kv.second.r);
      new_bbox.b = std::max(new_bbox.b, kv.second.b);
    }
  }
  double total_shift_x = 0.0;
  double total_shift_y = 0.0;
  if (has_orig_bbox && has_new_bbox) {
    const double orig_cx = (orig_bbox.l + orig_bbox.r) * 0.5;
    const double orig_cy = (orig_bbox.t + orig_bbox.b) * 0.5;
    const double new_cx = (new_bbox.l + new_bbox.r) * 0.5;
    const double new_cy = (new_bbox.t + new_bbox.b) * 0.5;
    const double shift_x = SnapValue(orig_cx - new_cx, cfg.grid_snap);
    const double shift_y = SnapValue(orig_cy - new_cy, cfg.grid_snap);
    total_shift_x += shift_x;
    total_shift_y += shift_y;
    for (auto& kv : placed_blocks) {
      kv.second.l += shift_x;
      kv.second.r += shift_x;
      kv.second.t += shift_y;
      kv.second.b += shift_y;
    }
    for (auto& kv : placed_areas) {
      kv.second.l += shift_x;
      kv.second.r += shift_x;
      kv.second.t += shift_y;
      kv.second.b += shift_y;
    }
  }

  // Push movable layout clear of locked blocks (Down -> Right -> Up -> Left).
  if (!locked_rects.empty()) {
    auto overlaps_locked = [&](double dx, double dy) -> bool {
      for (const auto& kv : placed_blocks) {
        const Rect shifted{kv.second.l + dx, kv.second.t + dy,
                           kv.second.r + dx, kv.second.b + dy};
        for (const Rect& lr : locked_rects) {
          if (shifted.Intersects(lr)) {
            return true;
          }
        }
      }
      for (const auto& kv : placed_areas) {
        const Rect shifted{kv.second.l + dx, kv.second.t + dy,
                           kv.second.r + dx, kv.second.b + dy};
        for (const Rect& lr : locked_rects) {
          if (shifted.Intersects(lr)) {
            return true;
          }
        }
      }
      return false;
    };

    if (overlaps_locked(0.0, 0.0)) {
      Rect group_box = placed_blocks.front().second;
      for (const auto& kv : placed_blocks) {
        group_box.l = std::min(group_box.l, kv.second.l);
        group_box.t = std::min(group_box.t, kv.second.t);
        group_box.r = std::max(group_box.r, kv.second.r);
        group_box.b = std::max(group_box.b, kv.second.b);
      }
      for (const auto& kv : placed_areas) {
        group_box.l = std::min(group_box.l, kv.second.l);
        group_box.t = std::min(group_box.t, kv.second.t);
        group_box.r = std::max(group_box.r, kv.second.r);
        group_box.b = std::max(group_box.b, kv.second.b);
      }
      Rect lock_union = locked_rects.front();
      for (const Rect& lr : locked_rects) {
        lock_union.l = std::min(lock_union.l, lr.l);
        lock_union.t = std::min(lock_union.t, lr.t);
        lock_union.r = std::max(lock_union.r, lr.r);
        lock_union.b = std::max(lock_union.b, lr.b);
      }
      const double v_pad = std::max(8.0, cfg.row_gap);
      const double h_pad = std::max(8.0, cfg.base_col_gap);
      const std::pair<double, double> candidates[4] = {
          {0.0, SnapValue((lock_union.b + v_pad) - group_box.t, cfg.grid_snap)},
          {SnapValue((lock_union.r + h_pad) - group_box.l, cfg.grid_snap), 0.0},
          {0.0, SnapValue((lock_union.t - v_pad) - group_box.b, cfg.grid_snap)},
          {SnapValue((lock_union.l - h_pad) - group_box.r, cfg.grid_snap), 0.0},
      };
      for (const auto& cand : candidates) {
        if (!overlaps_locked(cand.first, cand.second)) {
          total_shift_x += cand.first;
          total_shift_y += cand.second;
          for (auto& kv : placed_blocks) {
            kv.second.l += cand.first;
            kv.second.r += cand.first;
            kv.second.t += cand.second;
            kv.second.b += cand.second;
          }
          for (auto& kv : placed_areas) {
            kv.second.l += cand.first;
            kv.second.r += cand.first;
            kv.second.t += cand.second;
            kv.second.b += cand.second;
          }
          break;
        }
      }
    }
  }

  for (ComponentRoutePlan& cplan : all_route_plans) {
    cplan.offset_x += total_shift_x;
    cplan.offset_y += total_shift_y;
  }

  std::unordered_map<Id, Rect> final_rect_map;
  final_rect_map.reserve(blocks.size());
  for (const auto& entry : blocks) {
    final_rect_map.emplace(entry.first, entry.second.rect);
  }
  for (const auto& kv : placed_blocks) {
    final_rect_map[kv.first] = kv.second;
  }

  RouteLayeredCorridors(blocks, final_rect_map, hints, all_route_plans,
                        non_layered_conns, cfg, &result.layered_routes,
                        &result.fallback_route_conns);

  std::sort(placed_blocks.begin(), placed_blocks.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
  std::sort(placed_areas.begin(), placed_areas.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result.block_rects = std::move(placed_blocks);
  result.area_rects = std::move(placed_areas);
  result.elapsed_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t_start)
                          .count();
  return result;
}

}  // namespace localroute
