// Mode 1 busbar SLD engine: Tarjan BCC ring/mesh core extraction,
// orthogonal grid embedding, radial feeder placement, and busbar sizing.
// See docs/guide/10_busbar_sld_layout.md

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "busbar_sld_internal.h"
#include "busbar_sld_layout.h"

namespace localroute {
namespace sld_detail {
namespace {

struct ChainSegment {
  Id a = 0;
  Id b = 0;
  std::vector<Id> chain_blocks;  // ordered from a -> b (empty if direct)
  std::vector<Id> conn_ids;      // length == chain_blocks.size() + 1
  Id a_pin = 0;
  Id b_pin = 0;
  Id first_chain_in_pin = 0;
  Id last_chain_out_pin = 0;
  bool is_bus_chain = false;
  bool in_core = false;
  bool on_principal_cycle = false;
};

}  // namespace

bool LayoutSingleComponent(
    const std::vector<Id>& comp_nodes, const std::unordered_set<Id>& busbar_set,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncidentEdge>>& adj,
    const LayoutConfig& cfg, double origin_x, double origin_y,
    std::unordered_map<Id, Rect>* final_rects,
    std::unordered_map<Id, Block>* working_blocks,
    std::unordered_map<Id, int>* chosen_qts, Rect* comp_bbox_out,
    const std::unordered_map<Id, std::size_t>* external_deg,
    std::unordered_set<Id>* mode2_main_rails_out,
    const std::unordered_map<Id, std::pair<double, double>>*
        external_peer_dir) {
  std::unordered_set<Id> comp_set(comp_nodes.begin(), comp_nodes.end());
  std::vector<Id> comp_buses;
  for (Id bid : comp_nodes) {
    if (busbar_set.count(bid)) {
      comp_buses.push_back(bid);
    }
  }
  std::sort(comp_buses.begin(), comp_buses.end());
  if (comp_buses.empty()) {
    return false;
  }
  if (comp_buses.size() > cfg.sld_exact_grid_max_buses ||
      comp_nodes.size() > kTrackCExactGridMaxNodes) {
    return false;
  }

  std::unordered_map<Id, std::vector<Id>> uniq_nbrs;
  for (Id u : comp_nodes) {
    std::vector<Id> nbrs;
    if (const auto ait = adj.find(u); ait != adj.end()) {
      for (const IncidentEdge& ie : ait->second) {
        if (comp_set.count(ie.peer) && ie.peer != u) {
          nbrs.push_back(ie.peer);
        }
      }
    }
    std::sort(nbrs.begin(), nbrs.end());
    nbrs.erase(std::unique(nbrs.begin(), nbrs.end()), nbrs.end());
    uniq_nbrs.emplace(u, std::move(nbrs));
  }

  // Stage C0.0 + C1 Mode 2: Double-busbar / 3-of-2 substation bay layout.
  if (TryLayoutSubstationBayMode2(comp_nodes, comp_buses, busbar_set, uniq_nbrs,
                                  orig_blocks, hints, adj, cfg, origin_x,
                                  origin_y, final_rects, working_blocks,
                                  chosen_qts, comp_bbox_out, external_deg,
                                  external_peer_dir, mode2_main_rails_out)) {
    return true;
  }

  const double grid = (cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap))
                          ? cfg.grid_snap
                          : 5.0;
  const double corridor_end =
      std::max(0.0, FiniteOr(cfg.corridor_end_clearance, 14.0));
  const double obs_buf = std::max(0.0, FiniteOr(cfg.obstacle_buffer, 7.0));
  const double stub_gap = std::max(36.0, corridor_end + 22.0);
  const double item_gap = std::max(14.0, 2.0 * obs_buf);
  const double pin_space =
      std::max(24.0, FiniteOr(cfg.sld_busbar_pin_spacing, 24.0));

  // Stage C0.1: Identify series chain nodes (degree 2 unique neighbors,
  // non-busbar).
  auto is_series_chain_node = [&](Id u) -> bool {
    if (busbar_set.count(u)) return false;
    const auto nit = uniq_nbrs.find(u);
    if (nit == uniq_nbrs.end() || nit->second.size() != 2) return false;
    const auto ait = adj.find(u);
    if (ait == adj.end() || ait->second.size() != 2) return false;
    return true;
  };

  std::vector<Id> graph_nodes;
  for (Id u : comp_nodes) {
    if (!is_series_chain_node(u)) {
      graph_nodes.push_back(u);
    }
  }
  std::sort(graph_nodes.begin(), graph_nodes.end());
  std::unordered_set<Id> graph_node_set(graph_nodes.begin(), graph_nodes.end());
  if (graph_nodes.empty()) {
    return false;
  }

  std::vector<ChainSegment> chains;
  std::unordered_set<Id> visited_conns;
  std::unordered_map<Id, std::vector<std::size_t>> cnode_chains;

  for (Id u : graph_nodes) {
    const auto ait = adj.find(u);
    if (ait == adj.end()) continue;
    std::vector<IncidentEdge> sorted_inc = ait->second;
    std::sort(sorted_inc.begin(), sorted_inc.end(),
              [](const IncidentEdge& x, const IncidentEdge& y) {
                if (x.peer != y.peer) return x.peer < y.peer;
                return x.cid < y.cid;
              });
    for (const IncidentEdge& first_e : sorted_inc) {
      if (!comp_set.count(first_e.peer) || visited_conns.count(first_e.cid)) {
        continue;
      }
      ChainSegment seg;
      seg.a = u;
      seg.a_pin = first_e.my_pin;
      seg.conn_ids.push_back(first_e.cid);
      visited_conns.insert(first_e.cid);

      Id cur = first_e.peer;
      Id prev = u;
      Id last_pin_on_cur = first_e.peer_pin;
      bool first_hop = true;
      while (!graph_node_set.count(cur)) {
        if (first_hop) {
          seg.first_chain_in_pin = last_pin_on_cur;
          first_hop = false;
        }
        seg.chain_blocks.push_back(cur);
        const auto& c_edges = adj.at(cur);
        IncidentEdge next_e{};
        bool found = false;
        for (const IncidentEdge& cand : c_edges) {
          if (cand.peer != prev && !visited_conns.count(cand.cid)) {
            next_e = cand;
            found = true;
            break;
          }
        }
        if (!found) break;
        if (c_edges.size() == 2) {
          seg.last_chain_out_pin = next_e.my_pin;
        }
        visited_conns.insert(next_e.cid);
        seg.conn_ids.push_back(next_e.cid);
        prev = cur;
        cur = next_e.peer;
        last_pin_on_cur = next_e.peer_pin;
      }
      if (!graph_node_set.count(cur)) continue;
      if (seg.chain_blocks.size() == 1) {
        const auto& c_edges = adj.at(seg.chain_blocks.front());
        for (const IncidentEdge& cand : c_edges) {
          if (cand.cid == seg.conn_ids.back()) {
            seg.last_chain_out_pin = cand.my_pin;
          }
        }
      }
      seg.b = cur;
      seg.b_pin = last_pin_on_cur;
      if (seg.a == seg.b && seg.chain_blocks.empty()) continue;
      seg.is_bus_chain = (seg.a != seg.b && busbar_set.count(seg.a) &&
                          busbar_set.count(seg.b));
      const std::size_t idx = chains.size();
      chains.push_back(std::move(seg));
      cnode_chains[u].push_back(idx);
      if (cur != u) cnode_chains[cur].push_back(idx);
    }
  }

  // Mode 1 (Ring Grid): extract biconnected components with >= 2 busbars as
  // the orthogonal mesh/ring core, leaving single-bus branches as radials.
  // Stage C0.2: Tarjan Biconnected Components on graph_nodes.
  std::unordered_map<Id, int> dfn, low;
  int timer = 0;
  std::vector<std::size_t> edge_stack;
  std::vector<std::vector<std::size_t>> bccs;

  auto dfs_tarjan = [&](auto& self, Id u, std::size_t parent_eid) -> void {
    dfn[u] = low[u] = ++timer;
    const auto it = cnode_chains.find(u);
    if (it == cnode_chains.end()) return;
    for (std::size_t eid : it->second) {
      if (eid == parent_eid) continue;
      const ChainSegment& cs = chains[eid];
      const Id v = (cs.a == u) ? cs.b : cs.a;
      if (v == u) continue;
      if (!dfn.count(v)) {
        edge_stack.push_back(eid);
        self(self, v, eid);
        low[u] = std::min(low[u], low[v]);
        if (low[v] >= dfn[u]) {
          std::vector<std::size_t> comp_edges;
          while (!edge_stack.empty()) {
            const std::size_t top_e = edge_stack.back();
            edge_stack.pop_back();
            comp_edges.push_back(top_e);
            if (top_e == eid) break;
          }
          bccs.push_back(std::move(comp_edges));
        }
      } else if (dfn[v] < dfn[u]) {
        edge_stack.push_back(eid);
        low[u] = std::min(low[u], dfn[v]);
      }
    }
  };
  for (Id u : graph_nodes) {
    if (!dfn.count(u)) {
      dfs_tarjan(dfs_tarjan, u, std::numeric_limits<std::size_t>::max());
    }
  }

  std::unordered_set<Id> core_node_set;
  std::vector<Id> core_nodes;
  for (const auto& comp_edges : bccs) {
    if (comp_edges.size() < 2) continue;
    std::unordered_set<Id> bcc_buses;
    std::unordered_set<Id> bcc_nodes;
    for (std::size_t eid : comp_edges) {
      const Id ca = chains[eid].a;
      const Id cb = chains[eid].b;
      bcc_nodes.insert(ca);
      bcc_nodes.insert(cb);
      if (busbar_set.count(ca)) bcc_buses.insert(ca);
      if (busbar_set.count(cb)) bcc_buses.insert(cb);
    }
    if (bcc_buses.size() >= 2) {
      for (std::size_t eid : comp_edges) chains[eid].in_core = true;
      for (Id nid : bcc_nodes) {
        if (core_node_set.insert(nid).second) core_nodes.push_back(nid);
      }
    }
  }
  std::sort(core_nodes.begin(), core_nodes.end());

  bool is_tree_spine = false;
  std::vector<Id> tree_spine_path;
  if (core_nodes.empty()) {
    is_tree_spine = true;
    if (comp_buses.size() == 1) {
      core_nodes.push_back(comp_buses.front());
      core_node_set.insert(comp_buses.front());
      tree_spine_path = core_nodes;
    } else {
      auto bfs_farthest_bus =
          [&](Id start, std::unordered_map<Id, Id>* parent_node,
              std::unordered_map<Id, std::size_t>* parent_eid) -> Id {
        std::unordered_map<Id, std::pair<int, int>> dist;
        dist[start] = {busbar_set.count(start) ? 1 : 0, 0};
        std::queue<Id> q;
        q.push(start);
        Id best = start;
        std::pair<int, int> best_d = dist[start];
        while (!q.empty()) {
          const Id u = q.front();
          q.pop();
          const auto du = dist[u];
          const auto it = cnode_chains.find(u);
          if (it == cnode_chains.end()) continue;
          for (std::size_t eid : it->second) {
            const ChainSegment& cs = chains[eid];
            const Id v = (cs.a == u) ? cs.b : cs.a;
            if (v == u || dist.count(v)) continue;
            const std::pair<int, int> dv{
                du.first + (busbar_set.count(v) ? 1 : 0), du.second + 1};
            dist[v] = dv;
            if (parent_node) (*parent_node)[v] = u;
            if (parent_eid) (*parent_eid)[v] = eid;
            q.push(v);
            if (busbar_set.count(v)) {
              if (dv.first > best_d.first ||
                  (dv.first == best_d.first &&
                   (dv.second > best_d.second ||
                    (dv.second == best_d.second && v < best)))) {
                best = v;
                best_d = dv;
              }
            }
          }
        }
        return best;
      };
      const Id u_far = bfs_farthest_bus(comp_buses.front(), nullptr, nullptr);
      std::unordered_map<Id, Id> parent_node;
      std::unordered_map<Id, std::size_t> parent_eid;
      const Id v_far = bfs_farthest_bus(u_far, &parent_node, &parent_eid);
      std::vector<Id> rev_nodes;
      std::vector<std::size_t> rev_eids;
      Id cur = v_far;
      rev_nodes.push_back(cur);
      while (cur != u_far) {
        const auto pnit = parent_node.find(cur);
        const auto peit = parent_eid.find(cur);
        if (pnit == parent_node.end() || peit == parent_eid.end()) break;
        rev_eids.push_back(peit->second);
        cur = pnit->second;
        rev_nodes.push_back(cur);
      }
      std::reverse(rev_nodes.begin(), rev_nodes.end());
      for (std::size_t eid : rev_eids) {
        chains[eid].in_core = true;
        chains[eid].on_principal_cycle = true;
      }
      for (Id nid : rev_nodes) {
        if (core_node_set.insert(nid).second) core_nodes.push_back(nid);
      }
      tree_spine_path = std::move(rev_nodes);
    }
    std::sort(core_nodes.begin(), core_nodes.end());
  }

  // Stage C0.3: Assign radial subtrees to their root core node.
  std::unordered_set<Id> core_block_set(core_node_set.begin(),
                                        core_node_set.end());
  for (const ChainSegment& cs : chains) {
    if (cs.in_core) {
      core_block_set.insert(cs.a);
      core_block_set.insert(cs.b);
      for (Id cb : cs.chain_blocks) core_block_set.insert(cb);
    }
  }

  struct RadialTree {
    Id root_bus = 0;
    std::size_t entry_chain = 0;
    Id first_node = 0;
    std::vector<Id> members;
    std::vector<std::size_t> internal_chains;
    bool has_fault_or_breaker = false;
    bool has_source_bus = false;
  };
  std::vector<RadialTree> radial_trees;
  std::unordered_map<Id, std::vector<std::size_t>> bus_radial_trees;
  std::unordered_set<std::size_t> assigned_radial_chains;

  auto collect_radial = [&](Id root_bus, std::size_t start_eid) {
    RadialTree rt;
    rt.root_bus = root_bus;
    rt.entry_chain = start_eid;
    std::unordered_set<Id> seen_nodes;
    std::queue<Id> q;

    auto add_chain = [&](std::size_t eid) {
      if (assigned_radial_chains.insert(eid).second) {
        rt.internal_chains.push_back(eid);
        for (Id cb : chains[eid].chain_blocks) {
          if (seen_nodes.insert(cb).second && !core_block_set.count(cb)) {
            rt.members.push_back(cb);
          }
        }
      }
    };

    const ChainSegment& s0 = chains[start_eid];
    const Id v0 = (s0.a == root_bus) ? s0.b : s0.a;
    rt.first_node = !s0.chain_blocks.empty()
                        ? ((s0.a == root_bus) ? s0.chain_blocks.front()
                                              : s0.chain_blocks.back())
                        : v0;
    add_chain(start_eid);
    if (!core_block_set.count(v0)) {
      seen_nodes.insert(v0);
      rt.members.push_back(v0);
      q.push(v0);
    }
    while (!q.empty()) {
      const Id cur = q.front();
      q.pop();
      const auto it = cnode_chains.find(cur);
      if (it == cnode_chains.end()) continue;
      for (std::size_t eid : it->second) {
        if (chains[eid].in_core || assigned_radial_chains.count(eid)) continue;
        const Id nxt = (chains[eid].a == cur) ? chains[eid].b : chains[eid].a;
        if (core_block_set.count(nxt) && nxt != root_bus) continue;
        add_chain(eid);
        if (!core_block_set.count(nxt) && seen_nodes.insert(nxt).second) {
          rt.members.push_back(nxt);
          q.push(nxt);
        }
      }
    }
    for (Id m : rt.members) {
      if (busbar_set.count(m)) rt.has_source_bus = true;
      const auto hit = hints.find(m);
      if (hit != hints.end() &&
          (hit->second.electrical_role == ElectricalRole::kFaultBranch ||
           hit->second.electrical_role == ElectricalRole::kBreakerSwitch ||
           hit->second.electrical_role == ElectricalRole::kGroundRef ||
           hit->second.electrical_role == ElectricalRole::kSource)) {
        if (hit->second.electrical_role == ElectricalRole::kSource) {
          rt.has_source_bus = true;
        } else {
          rt.has_fault_or_breaker = true;
        }
      }
    }
    if (!rt.members.empty()) {
      const std::size_t rt_idx = radial_trees.size();
      radial_trees.push_back(std::move(rt));
      bus_radial_trees[root_bus].push_back(rt_idx);
    }
  };

  for (Id rb : core_nodes) {
    const auto it = cnode_chains.find(rb);
    if (it == cnode_chains.end()) continue;
    for (std::size_t eid : it->second) {
      if (chains[eid].in_core || assigned_radial_chains.count(eid)) continue;
      collect_radial(rb, eid);
    }
  }
  for (Id rb : core_nodes) {
    auto& vec = bus_radial_trees[rb];
    std::sort(vec.begin(), vec.end(), [&](std::size_t i, std::size_t j) {
      const RadialTree& a = radial_trees[i];
      const RadialTree& b = radial_trees[j];
      if (a.has_fault_or_breaker != b.has_fault_or_breaker) {
        return !a.has_fault_or_breaker;
      }
      if (a.members.size() != b.members.size()) {
        return a.members.size() < b.members.size();
      }
      return a.first_node < b.first_node;
    });
  }

  // Stage C1 Mode 1: Orthogonal grid layout for core nodes.
  std::unordered_map<Id, std::vector<std::size_t>> core_adj;
  for (std::size_t eid = 0; eid < chains.size(); ++eid) {
    if (!chains[eid].in_core) continue;
    if (core_node_set.count(chains[eid].a) &&
        core_node_set.count(chains[eid].b)) {
      core_adj[chains[eid].a].push_back(eid);
      core_adj[chains[eid].b].push_back(eid);
    }
  }
  for (auto& kv : core_adj) {
    const Id u = kv.first;
    std::sort(kv.second.begin(), kv.second.end(),
              [&](std::size_t ea, std::size_t eb) {
                const Id va = (chains[ea].a == u) ? chains[ea].b : chains[ea].a;
                const Id vb = (chains[eb].a == u) ? chains[eb].b : chains[eb].a;
                if (va != vb) return va < vb;
                return ea < eb;
              });
  }

  std::vector<Id> cycle;
  if (!is_tree_spine) {
    std::vector<Id> best_cycle;
    bool all_deg2 = true;
    for (Id b : core_nodes) {
      if (core_adj[b].size() != 2) {
        all_deg2 = false;
        break;
      }
    }
    if (all_deg2 && core_nodes.size() >= 3) {
      Id cur = core_nodes.front();
      Id prev = 0;
      for (std::size_t step = 0; step < core_nodes.size(); ++step) {
        best_cycle.push_back(cur);
        Id nxt = 0;
        for (std::size_t eid : core_adj[cur]) {
          const Id cand =
              (chains[eid].a == cur) ? chains[eid].b : chains[eid].a;
          if (cand != prev) {
            nxt = cand;
            break;
          }
        }
        if (nxt == 0 || nxt == best_cycle.front()) break;
        prev = cur;
        cur = nxt;
      }
    } else if (core_nodes.size() == 2) {
      best_cycle = core_nodes;
    } else {
      std::unordered_set<Id> in_path;
      std::vector<Id> cur_path;
      int steps_budget = 6000;
      auto dfs_cyc = [&](auto& self, Id start, Id u, Id prev_u) -> void {
        if (steps_budget <= 0) return;
        --steps_budget;
        for (std::size_t eid : core_adj[u]) {
          const Id v = (chains[eid].a == u) ? chains[eid].b : chains[eid].a;
          if (v == prev_u) continue;
          if (v == start && cur_path.size() >= 3) {
            if (cur_path.size() > best_cycle.size()) best_cycle = cur_path;
            continue;
          }
          if (v > start && !in_path.count(v)) {
            in_path.insert(v);
            cur_path.push_back(v);
            self(self, start, v, u);
            cur_path.pop_back();
            in_path.erase(v);
          }
        }
      };
      for (Id s : core_nodes) {
        if (core_adj[s].size() < 2) continue;
        in_path.clear();
        in_path.insert(s);
        cur_path = {s};
        dfs_cyc(dfs_cyc, s, s, 0);
        if (best_cycle.size() == core_nodes.size()) break;
      }
    }
    cycle = std::move(best_cycle);
  } else {
    cycle = tree_spine_path;
  }
  if (cycle.empty()) {
    cycle = core_nodes;
  }

  auto bus_radial_weight = [&](Id bid) -> std::pair<std::size_t, std::size_t> {
    const auto it = bus_radial_trees.find(bid);
    if (it == bus_radial_trees.end()) return {0, 0};
    std::size_t tree_cnt = it->second.size();
    std::size_t block_cnt = 0;
    for (std::size_t rt_idx : it->second) {
      block_cnt += radial_trees[rt_idx].members.size();
    }
    return {tree_cnt, block_cnt};
  };

  if (!is_tree_spine && cycle.size() >= 2) {
    std::size_t anchor_idx = 0;
    for (std::size_t i = 1; i < cycle.size(); ++i) {
      const bool ba = (busbar_set.count(cycle[anchor_idx]) != 0);
      const bool bb = (busbar_set.count(cycle[i]) != 0);
      if (bb != ba) {
        if (bb) anchor_idx = i;
        continue;
      }
      const auto wa = bus_radial_weight(cycle[anchor_idx]);
      const auto wb = bus_radial_weight(cycle[i]);
      if (wb.first != wa.first) {
        if (wb.first > wa.first) anchor_idx = i;
      } else if (wb.second != wa.second) {
        if (wb.second > wa.second) anchor_idx = i;
      } else if (cycle[i] < cycle[anchor_idx]) {
        anchor_idx = i;
      }
    }
    std::rotate(cycle.begin(),
                cycle.begin() + static_cast<std::ptrdiff_t>(anchor_idx),
                cycle.end());
    if (cycle.size() >= 3) {
      const Id left_arm = cycle[1];
      const Id right_arm = cycle.back();
      const auto wl = bus_radial_weight(left_arm);
      const auto wr = bus_radial_weight(right_arm);
      bool reverse_dir = false;
      if (wr.second < wl.second) {
        reverse_dir = true;
      } else if (wr.second == wl.second && right_arm < left_arm) {
        reverse_dir = true;
      }
      if (reverse_dir) {
        std::reverse(cycle.begin() + 1, cycle.end());
      }
    }
    for (std::size_t i = 0; i < cycle.size(); ++i) {
      const Id u = cycle[i];
      const Id v = cycle[(i + 1) % cycle.size()];
      for (std::size_t eid : core_adj[u]) {
        const Id other = (chains[eid].a == u) ? chains[eid].b : chains[eid].a;
        if (other == v) chains[eid].on_principal_cycle = true;
      }
    }
  }

  struct GridCoord {
    double gx = 0.0;
    double gy = 0.0;
    bool is_top_row = false;
    bool is_bottom_hub = false;
    bool is_left_col = false;
    bool is_right_col = false;
  };
  std::unordered_map<Id, GridCoord> bus_grid;
  const std::size_t m = cycle.size();
  double max_gx = 0.0;
  double max_gy = 0.0;

  if (is_tree_spine) {
    for (std::size_t i = 0; i < m; ++i) {
      bus_grid[cycle[i]] = {
          static_cast<double>(i), 0.0, true, false, i == 0, i + 1 == m};
    }
    max_gx = (m > 0) ? static_cast<double>(m - 1) : 0.0;
    max_gy = 0.0;
  } else if (m == 1) {
    bus_grid[cycle[0]] = {0.0, 0.0, true, false, false, false};
  } else if (m == 2) {
    bus_grid[cycle[0]] = {0.0, 0.0, false, false, true, false};
    bus_grid[cycle[1]] = {1.0, 0.0, false, false, false, true};
    max_gx = 1.0;
  } else if (m == 3) {
    bus_grid[cycle[1]] = {0.0, 0.0, true, false, true, false};
    bus_grid[cycle[2]] = {2.0, 0.0, true, false, false, true};
    bus_grid[cycle[0]] = {1.0, 1.0, false, true, false, false};
    max_gx = 2.0;
    max_gy = 1.0;
  } else if (m == 4) {
    bus_grid[cycle[0]] = {0.0, 1.0, false, true, true, false};
    bus_grid[cycle[1]] = {0.0, 0.0, true, false, true, false};
    bus_grid[cycle[2]] = {1.0, 0.0, true, false, false, true};
    bus_grid[cycle[3]] = {1.0, 1.0, false, false, false, true};
    max_gx = 1.0;
    max_gy = 1.0;
  } else {
    const std::size_t rem = m - 1;
    std::size_t col_len = std::max<std::size_t>(1, (rem - 3) / 2);
    if ((rem - 2 * col_len) < 3) {
      col_len = (rem >= 3) ? ((rem - 3) / 2) : 0;
    }
    const std::size_t top_len = rem - 2 * col_len;
    max_gx = static_cast<double>(top_len - 1);
    max_gy = static_cast<double>(col_len + 1);

    bus_grid[cycle[0]] = {0.5 * max_gx, max_gy, false, true, false, false};
    for (std::size_t i = 1; i <= col_len; ++i) {
      bus_grid[cycle[i]] = {
          0.0, static_cast<double>(col_len + 1 - i), false, false, true, false};
    }
    for (std::size_t j = 0; j < top_len; ++j) {
      bus_grid[cycle[col_len + 1 + j]] = {
          static_cast<double>(j), 0.0, true, false, j == 0, j + 1 == top_len};
    }
    for (std::size_t i = 0; i < col_len; ++i) {
      bus_grid[cycle[col_len + 1 + top_len + i]] = {
          max_gx, static_cast<double>(1 + i), false, false, false, true};
    }
  }

  for (Id bid : core_nodes) {
    if (bus_grid.count(bid)) continue;
    double sx = 0.0, sy = 0.0;
    int cnt = 0;
    for (std::size_t eid : core_adj[bid]) {
      const Id nbr = (chains[eid].a == bid) ? chains[eid].b : chains[eid].a;
      if (const auto git = bus_grid.find(nbr); git != bus_grid.end()) {
        sx += git->second.gx;
        sy += git->second.gy;
        ++cnt;
      }
    }
    const double base_gx = (cnt > 0) ? std::round(sx / cnt) : (0.5 * max_gx);
    double base_gy = (cnt > 0) ? std::round(sy / cnt) : 1.0;
    if (base_gy == 0.0 && max_gy >= 1.0) base_gy = 1.0;
    double cand_gx = base_gx;
    for (int step = 0; step < 32; ++step) {
      bool taken = false;
      for (const auto& kv : bus_grid) {
        if (std::abs(kv.second.gx - cand_gx) < 0.25 &&
            std::abs(kv.second.gy - base_gy) < 0.25) {
          taken = true;
          break;
        }
      }
      if (!taken) break;
      cand_gx = base_gx + ((step % 2 == 0) ? 0.5 * (step / 2 + 1)
                                           : -0.5 * (step / 2 + 1));
    }
    bus_grid[bid] = {cand_gx, base_gy, false, false, false, false};
  }
  double min_assigned_gx = 0.0;
  for (const auto& kv : bus_grid) {
    min_assigned_gx = std::min(min_assigned_gx, kv.second.gx);
  }
  if (min_assigned_gx < 0.0) {
    const double shift_gx = std::ceil(-min_assigned_gx);
    for (auto& kv : bus_grid) kv.second.gx += shift_gx;
  }
  for (const auto& kv : bus_grid) {
    max_gx = std::max(max_gx, std::ceil(kv.second.gx));
    max_gy = std::max(max_gy, std::ceil(kv.second.gy));
  }

  // Stage C2: Global Busbar Orientation.
  std::unordered_map<Id, bool> bus_vertical;
  std::unordered_map<Id, int> core_bus_qt;
  for (Id bid : core_nodes) {
    if (!busbar_set.count(bid)) {
      bus_vertical[bid] = false;
      continue;
    }
    const auto hit = hints.find(bid);
    const BlockLayoutHint h =
        (hit != hints.end()) ? hit->second : BlockLayoutHint{};
    const Block& orig_blk = orig_blocks.at(bid);
    const GridCoord& gc = bus_grid.at(bid);
    double wh = 0.0;
    double wv = 0.0;
    for (std::size_t eid : core_adj[bid]) {
      const Id nbr = (chains[eid].a == bid) ? chains[eid].b : chains[eid].a;
      const auto nit = bus_grid.find(nbr);
      if (nit == bus_grid.end()) continue;
      const double dgx = std::abs(nit->second.gx - gc.gx);
      const double dgy = std::abs(nit->second.gy - gc.gy);
      const double weight = 1.0;
      if (dgx > dgy)
        wh += weight;
      else
        wv += weight;
    }
    if (!is_tree_spine && max_gx >= 1.5 && gc.is_top_row && !gc.is_bottom_hub) {
      if (const auto rit = bus_radial_trees.find(bid);
          rit != bus_radial_trees.end()) {
        for (std::size_t ridx : rit->second) {
          if (radial_trees[ridx].has_source_bus) wh += 1.0;
        }
      }
    }
    const bool prefer_vert = (wh > wv);
    const int qt = ChooseBusbarQuarterTurn(orig_blk, h, prefer_vert, cfg);
    core_bus_qt[bid] = qt;
    bus_vertical[bid] = IsBusbarVerticalAtQt(orig_blk, h, qt);
  }

  struct MeasuredRadialTree {
    double width_along_parent = 0.0;
    double depth = 0.0;
    double ox = 0.0;
    double oy = 1.0;
    std::vector<double> entry_branch_offsets;
  };
  std::vector<MeasuredRadialTree> radial_dims(radial_trees.size());

  double ring_cgx = 0.0, ring_cgy = 0.0;
  for (Id bid : cycle) {
    ring_cgx += bus_grid[bid].gx;
    ring_cgy += bus_grid[bid].gy;
  }
  if (!cycle.empty()) {
    ring_cgx /= static_cast<double>(cycle.size());
    ring_cgy /= static_cast<double>(cycle.size());
  }

  auto choose_radial_dir =
      [&](Id bid, std::size_t rt_idx) -> std::pair<double, double> {
    const GridCoord& gc = bus_grid[bid];
    const bool vert = bus_vertical[bid];
    if (is_tree_spine) {
      const RadialTree& rt = radial_trees[rt_idx];
      if (cycle.size() <= 1) {
        if (vert) {
          return rt.has_source_bus ? std::make_pair(-1.0, 0.0)
                                   : std::make_pair(1.0, 0.0);
        }
        return rt.has_source_bus ? std::make_pair(0.0, -1.0)
                                 : std::make_pair(0.0, 1.0);
      }
      if (gc.is_left_col && !gc.is_right_col) return {-1.0, 0.0};
      if (gc.is_right_col && !gc.is_left_col) return {1.0, 0.0};
      return {0.0, 1.0};
    }
    if (gc.is_top_row && !gc.is_bottom_hub) {
      if (vert) {
        if (gc.is_left_col && !gc.is_right_col) return {-1.0, 0.0};
        if (gc.is_right_col && !gc.is_left_col) return {1.0, 0.0};
      }
      return {0.0, -1.0};
    }
    if (gc.is_bottom_hub) return {0.0, 1.0};
    if (vert) {
      return (gc.gx < ring_cgx) ? std::make_pair(-1.0, 0.0)
                                : std::make_pair(1.0, 0.0);
    }
    return (gc.gy >= ring_cgy) ? std::make_pair(0.0, 1.0)
                               : std::make_pair(0.0, -1.0);
  };

  auto layout_radial_subtree = [&](const RadialTree& rt, double ox, double oy,
                                   bool place_only, double ax,
                                   double ay) -> MeasuredRadialTree {
    MeasuredRadialTree m_out;
    m_out.ox = ox;
    m_out.oy = oy;
    const bool along_y = (std::abs(oy) > std::abs(ox));
    const double dir_sign = along_y ? oy : ox;
    const int axis_qt = along_y ? 1 : 0;

    std::unordered_map<Id, int> depth_of;
    std::unordered_set<Id> member_set(rt.members.begin(), rt.members.end());
    depth_of[rt.root_bus] = 0;
    std::queue<Id> bq;
    bq.push(rt.root_bus);
    std::vector<Id> bfs_nodes;
    while (!bq.empty()) {
      const Id u = bq.front();
      bq.pop();
      const auto ait = adj.find(u);
      if (ait == adj.end()) continue;
      std::vector<IncidentEdge> inc = ait->second;
      std::sort(inc.begin(), inc.end(),
                [&](const IncidentEdge& x, const IncidentEdge& y) {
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
      const ElectricalRole role = h.electrical_role;
      if (busbar_set.count(bid)) {
        const int qt =
            ChooseBusbarQuarterTurn(orig_blocks.at(bid), h, !along_y, cfg);
        node_qt[bid] = qt;
        bus_vertical[bid] = IsBusbarVerticalAtQt(orig_blocks.at(bid), h, qt);
        continue;
      }
      if (role == ElectricalRole::kSource || role == ElectricalRole::kLoad ||
          role == ElectricalRole::kGroundRef ||
          role == ElectricalRole::kFaultBranch) {
        const auto ait = adj.find(bid);
        std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
        if (ait != adj.end()) {
          for (const IncidentEdge& ie : ait->second) {
            pin_t.emplace_back(ie.my_pin, std::make_pair(-ox, -oy));
          }
        }
        node_qt[bid] =
            ChooseBestQuarterTurns(orig_blocks.at(bid), h, pin_t, 0, cfg);
      } else {
        const auto& inc = adj.at(bid);
        std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
        const int my_d = depth_of[bid];
        for (const IncidentEdge& ie : inc) {
          const int pd =
              depth_of.count(ie.peer) ? depth_of[ie.peer] : (my_d - 1);
          const double sgn = (pd < my_d) ? -1.0 : 1.0;
          pin_t.emplace_back(ie.my_pin, std::make_pair(sgn * ox, sgn * oy));
        }
        node_qt[bid] =
            ChooseBestQuarterTurns(orig_blocks.at(bid), h, pin_t, axis_qt, cfg);
      }
    }

    double max_cross_span = 0.0;
    const bool root_is_bus = (busbar_set.count(rt.root_bus) != 0);
    const bool parallel_to_parent =
        root_is_bus && (along_y == bus_vertical[rt.root_bus]);
    double parent_half = 4.0;
    if (!root_is_bus) {
      const Rect pr = SanitizeRect(orig_blocks.at(rt.root_bus).rect);
      parent_half = 0.5 * std::max(pr.r - pr.l, pr.b - pr.t) + 4.0;
    } else if (parallel_to_parent) {
      parent_half = 44.0;
    }
    double cur_dist = stub_gap + parent_half;
    std::unordered_map<Id, std::pair<double, double>> local_center;

    for (int d = 1; d <= max_d; ++d) {
      const auto& row = layers[static_cast<std::size_t>(d)];
      if (row.empty()) continue;
      double total_cross = 0.0;
      double max_along = 0.0;
      std::vector<std::pair<double, double>> item_dims;
      item_dims.reserve(row.size());
      for (Id bid : row) {
        const auto dwh =
            OrientedDims(bid, node_qt[bid], orig_blocks, hints, cfg);
        double cross_dim = along_y ? dwh.first : dwh.second;
        if (busbar_set.count(bid) != 0) {
          const auto hit = hints.find(bid);
          const double min_span =
              (hit != hints.end())
                  ? std::max(56.0, FiniteOr(hit->second.min_busbar_span, 56.0))
                  : 56.0;
          cross_dim = std::min(cross_dim, min_span);
        }
        const double along_dim = along_y ? dwh.second : dwh.first;
        item_dims.emplace_back(cross_dim, along_dim);
        max_along = std::max(max_along, along_dim);
      }
      const double step_gap = std::max(item_gap, 16.0);
      for (std::size_t i = 0; i < row.size(); ++i) {
        total_cross += item_dims[i].first;
        if (i + 1 < row.size()) total_cross += step_gap;
      }
      if (d == 1 && row.size() > 1) {
        double needed = 0.0;
        for (std::size_t i = 1; i < row.size(); ++i) {
          needed += std::max(
              pin_space,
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
        } else if (d == 1 && i > 0) {
          const double prev_c =
              local_center[row[i - 1]].first * (along_y ? 1.0 : 0.0) +
              local_center[row[i - 1]].second * (along_y ? 0.0 : 1.0);
          const double min_c =
              prev_c + std::max(pin_space,
                                0.5 * (item_dims[i - 1].first + cw) + step_gap);
          cross_center = std::max(cross_center, min_c);
        }
        if (d == 1) m_out.entry_branch_offsets.push_back(cross_center);
        const double lx = along_y ? cross_center : (dir_sign * c_along);
        const double ly = along_y ? (dir_sign * c_along) : cross_center;
        local_center[bid] = {lx, ly};
        c_cursor = cross_center + 0.5 * cw + step_gap;
      }
      if (d == 1 && row.size() > 1) {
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

      cur_dist += max_along + stub_gap;
    }

    m_out.width_along_parent = std::max(32.0, max_cross_span);
    m_out.depth = cur_dist;

    if (place_only) {
      for (Id bid : bfs_nodes) {
        const int qt = node_qt[bid];
        ApplyBlockOrientation(bid, qt, orig_blocks, hints, cfg, working_blocks,
                              chosen_qts);
        const auto dwh = OrientedDims(bid, qt, orig_blocks, hints, cfg);
        const auto lc = local_center[bid];
        const double cx = ax + lc.first;
        const double cy = ay + lc.second;
        (*final_rects)[bid] = {cx - 0.5 * dwh.first, cy - 0.5 * dwh.second,
                               cx + 0.5 * dwh.first, cy + 0.5 * dwh.second};
      }
    }
    return m_out;
  };

  for (std::size_t i = 0; i < radial_trees.size(); ++i) {
    const auto dir = choose_radial_dir(radial_trees[i].root_bus, i);
    radial_dims[i] = layout_radial_subtree(radial_trees[i], dir.first,
                                           dir.second, false, 0.0, 0.0);
  }

  const std::size_t n_cols = static_cast<std::size_t>(std::round(max_gx)) + 1;
  const std::size_t n_rows = static_cast<std::size_t>(std::round(max_gy)) + 1;
  std::vector<double> col_x(n_cols, 0.0);
  std::vector<double> row_y(n_rows, 0.0);

  auto chain_span_along = [&](const ChainSegment& cs, bool horiz) -> double {
    double sum = 0.0;
    for (Id cb : cs.chain_blocks) {
      const auto dwh = OrientedDims(cb, horiz ? 0 : 1, orig_blocks, hints, cfg);
      sum += (horiz ? dwh.first : dwh.second) + stub_gap;
    }
    return sum;
  };

  std::unordered_map<std::pair<Id, Id>, std::vector<std::size_t>, IdPairHash>
      parallel_core_lanes;
  for (std::size_t eid = 0; eid < chains.size(); ++eid) {
    const ChainSegment& cs = chains[eid];
    if (!cs.in_core || cs.chain_blocks.empty()) continue;
    const auto key = (cs.a <= cs.b) ? std::make_pair(cs.a, cs.b)
                                    : std::make_pair(cs.b, cs.a);
    parallel_core_lanes[key].push_back(eid);
  }

  struct ParallelChainCorridor {
    bool active = false;
    double shift_sign = 0.0;
    double inward_reach = 0.0;
    double lane_total_shift = 0.0;
  };
  auto compute_parallel_chain_corridor =
      [&](std::size_t eid, bool is_horiz,
          bool is_vert) -> ParallelChainCorridor {
    const ChainSegment& cs = chains[eid];
    const auto gait = bus_grid.find(cs.a);
    const auto gbit = bus_grid.find(cs.b);
    if (gait == bus_grid.end() || gbit == bus_grid.end()) return {};
    const GridCoord& ga = gait->second;
    const GridCoord& gb = gbit->second;
    const auto key = (cs.a <= cs.b) ? std::make_pair(cs.a, cs.b)
                                    : std::make_pair(cs.b, cs.a);
    const auto& lane_list = parallel_core_lanes.at(key);
    std::size_t lane_idx = 0;
    for (std::size_t li = 0; li < lane_list.size(); ++li) {
      if (lane_list[li] == eid) {
        lane_idx = li;
        break;
      }
    }

    if (is_horiz) {
      const bool a_horz_bus =
          (busbar_set.count(cs.a) != 0 && !bus_vertical[cs.a]);
      const bool b_horz_bus =
          (busbar_set.count(cs.b) != 0 && !bus_vertical[cs.b]);
      if (!a_horz_bus && !b_horz_bus) return {};

      double shift_sign = -1.0;
      if (!is_tree_spine && max_gy >= 0.5) {
        if (ga.gy < 0.5 && gb.gy < 0.5) {
          shift_sign = 1.0;
        } else if (ga.gy > max_gy - 0.5 && gb.gy > max_gy - 0.5) {
          shift_sign = -1.0;
        } else {
          shift_sign = (ga.gy <= ring_cgy) ? 1.0 : -1.0;
        }
      }
      double max_cross_dim = 14.0;
      for (std::size_t le : lane_list) {
        for (Id mb : chains[le].chain_blocks) {
          const auto dwh = OrientedDims(mb, 0, orig_blocks, hints, cfg);
          max_cross_dim = std::max(max_cross_dim, dwh.second);
        }
      }
      const double base_offset =
          SnapCoord(std::max(40.0, 0.5 * max_cross_dim + 28.0), grid);
      const double lane_step = std::max(pin_space, max_cross_dim + item_gap);
      const double inward_reach =
          base_offset + static_cast<double>(lane_list.size() - 1) * lane_step +
          0.5 * max_cross_dim;
      const double lane_total_shift =
          SnapCoord(shift_sign * (base_offset +
                                  static_cast<double>(lane_idx) * lane_step),
                    grid);
      return {true, shift_sign, inward_reach, lane_total_shift};
    }

    if (is_vert) {
      const bool a_vert_bus =
          (busbar_set.count(cs.a) != 0 && bus_vertical[cs.a]);
      const bool b_vert_bus =
          (busbar_set.count(cs.b) != 0 && bus_vertical[cs.b]);
      if (!a_vert_bus || !b_vert_bus) return {};

      double shift_sign = 1.0;
      if (!is_tree_spine && max_gx >= 0.5) {
        if (ga.gx < 0.5 && gb.gx < 0.5) {
          shift_sign = 1.0;
        } else if (ga.gx > max_gx - 0.5 && gb.gx > max_gx - 0.5) {
          shift_sign = -1.0;
        } else {
          shift_sign = (ga.gx <= ring_cgx) ? 1.0 : -1.0;
        }
      }
      double max_cross_dim = 14.0;
      for (std::size_t le : lane_list) {
        for (Id mb : chains[le].chain_blocks) {
          const auto hit = hints.find(mb);
          const int cand_qt = (hit != hints.end()) ? ResolveAllowedQuarterTurn(
                                                         hit->second, 1, cfg)
                                                   : 1;
          const auto dwh = OrientedDims(mb, cand_qt, orig_blocks, hints, cfg);
          max_cross_dim = std::max(max_cross_dim, dwh.first);
        }
      }
      const double base_offset =
          SnapCoord(std::max(40.0, 0.5 * max_cross_dim + 28.0), grid);
      const double lane_step = std::max(pin_space, max_cross_dim + item_gap);
      const double inward_reach =
          base_offset + static_cast<double>(lane_list.size() - 1) * lane_step +
          0.5 * max_cross_dim;
      const double lane_total_shift =
          SnapCoord(shift_sign * (base_offset +
                                  static_cast<double>(lane_idx) * lane_step),
                    grid);
      return {true, shift_sign, inward_reach, lane_total_shift};
    }

    return {};
  };

  double min_col_span = 180.0;
  for (const ChainSegment& cs : chains) {
    if (!cs.in_core) continue;
    const auto ga = bus_grid.find(cs.a);
    const auto gb = bus_grid.find(cs.b);
    if (ga == bus_grid.end() || gb == bus_grid.end()) continue;
    if (std::abs(ga->second.gy - gb->second.gy) < 0.25 &&
        std::abs(ga->second.gx - gb->second.gx) > 0.5) {
      const double per_unit = (chain_span_along(cs, true) + stub_gap + 40.0) /
                              std::abs(ga->second.gx - gb->second.gx);
      min_col_span = std::max(min_col_span, per_unit);
    }
  }
  if (!cycle.empty()) {
    const Id bot_bus = cycle[0];
    double bot_total_w = 0.0;
    if (const auto rtit = bus_radial_trees.find(bot_bus);
        rtit != bus_radial_trees.end()) {
      for (std::size_t k = 0; k < rtit->second.size(); ++k) {
        bot_total_w += radial_dims[rtit->second[k]].width_along_parent;
        if (k + 1 < rtit->second.size()) bot_total_w += 36.0;
      }
    }
    if (n_cols >= 2) {
      min_col_span =
          std::max(min_col_span,
                   (bot_total_w + 180.0) / static_cast<double>(n_cols - 1));
    }
  }
  {
    std::vector<double> col_inward_right(n_cols, 0.0);
    std::vector<double> col_inward_left(n_cols, 0.0);
    for (std::size_t eid = 0; eid < chains.size(); ++eid) {
      const ChainSegment& cs = chains[eid];
      if (!cs.in_core || cs.chain_blocks.empty()) continue;
      const auto ga = bus_grid.find(cs.a);
      const auto gb = bus_grid.find(cs.b);
      if (ga == bus_grid.end() || gb == bus_grid.end()) continue;
      if (std::abs(ga->second.gx - gb->second.gx) >= 0.25 ||
          std::abs(ga->second.gy - gb->second.gy) <= 0.5) {
        continue;
      }
      const ParallelChainCorridor corridor =
          compute_parallel_chain_corridor(eid, false, true);
      if (!corridor.active) continue;
      const std::size_t c = static_cast<std::size_t>(
          std::clamp<int>(static_cast<int>(std::round(ga->second.gx)), 0,
                          static_cast<int>(n_cols) - 1));
      if (corridor.shift_sign > 0.0) {
        col_inward_right[c] =
            std::max(col_inward_right[c], corridor.inward_reach);
      } else {
        col_inward_left[c] =
            std::max(col_inward_left[c], corridor.inward_reach);
      }
    }
    for (std::size_t c = 0; c + 1 < n_cols; ++c) {
      if (col_inward_right[c] > 0.0 || col_inward_left[c + 1] > 0.0) {
        min_col_span = std::max(
            min_col_span, col_inward_right[c] + col_inward_left[c + 1] + 96.0);
      }
    }
  }
  min_col_span = SnapCoord(min_col_span, grid);
  for (std::size_t c = 0; c < n_cols; ++c) {
    col_x[c] = origin_x + static_cast<double>(c) * min_col_span;
  }

  double row_step_top_mid = 160.0;
  double row_step_mid_bot = 170.0;
  for (const ChainSegment& cs : chains) {
    if (!cs.in_core) continue;
    const auto ga = bus_grid.find(cs.a);
    const auto gb = bus_grid.find(cs.b);
    if (ga == bus_grid.end() || gb == bus_grid.end()) continue;
    if (std::abs(ga->second.gx - gb->second.gx) < 0.25 &&
        std::abs(ga->second.gy - gb->second.gy) > 0.5) {
      double extra_vert_end = 0.0;
      if (busbar_set.count(cs.a) && bus_vertical[cs.a]) extra_vert_end += 36.0;
      if (busbar_set.count(cs.b) && bus_vertical[cs.b]) extra_vert_end += 36.0;
      const double req =
          chain_span_along(cs, false) + stub_gap + 56.0 + extra_vert_end;
      if (std::min(ga->second.gy, gb->second.gy) < 0.5) {
        row_step_top_mid = std::max(row_step_top_mid, req);
      } else {
        row_step_mid_bot = std::max(row_step_mid_bot, req);
      }
    }
  }
  for (Id bid : core_nodes) {
    const GridCoord& gc = bus_grid[bid];
    if (gc.is_top_row || gc.is_bottom_hub) continue;
    if (const auto rtit = bus_radial_trees.find(bid);
        rtit != bus_radial_trees.end()) {
      for (std::size_t ridx : rtit->second) {
        if (radial_dims[ridx].oy > 0.5) {
          row_step_mid_bot =
              std::max(row_step_mid_bot, radial_dims[ridx].depth + 48.0);
        }
      }
    }
  }
  {
    std::vector<double> row_inward_down(n_rows, 0.0);
    std::vector<double> row_inward_up(n_rows, 0.0);
    for (std::size_t eid = 0; eid < chains.size(); ++eid) {
      const ChainSegment& cs = chains[eid];
      if (!cs.in_core || cs.chain_blocks.empty()) continue;
      const auto ga = bus_grid.find(cs.a);
      const auto gb = bus_grid.find(cs.b);
      if (ga == bus_grid.end() || gb == bus_grid.end()) continue;
      if (std::abs(ga->second.gy - gb->second.gy) >= 0.25 ||
          std::abs(ga->second.gx - gb->second.gx) <= 0.5) {
        continue;
      }
      const ParallelChainCorridor corridor =
          compute_parallel_chain_corridor(eid, true, false);
      if (!corridor.active) continue;
      const std::size_t r = static_cast<std::size_t>(
          std::clamp<int>(static_cast<int>(std::round(ga->second.gy)), 0,
                          static_cast<int>(n_rows) - 1));
      if (corridor.shift_sign > 0.0) {
        row_inward_down[r] =
            std::max(row_inward_down[r], corridor.inward_reach);
      } else {
        row_inward_up[r] = std::max(row_inward_up[r], corridor.inward_reach);
      }
    }
    for (std::size_t r = 0; r + 1 < n_rows; ++r) {
      if (row_inward_down[r] > 0.0 || row_inward_up[r + 1] > 0.0) {
        const double need_gap =
            row_inward_down[r] + row_inward_up[r + 1] + 106.0;
        if (r == 0) {
          row_step_top_mid = std::max(row_step_top_mid, need_gap);
        } else {
          row_step_mid_bot = std::max(row_step_mid_bot, need_gap);
        }
      }
    }
  }
  row_step_top_mid = SnapCoord(row_step_top_mid, grid);
  row_step_mid_bot = SnapCoord(row_step_mid_bot, grid);
  for (std::size_t r = 0; r < n_rows; ++r) {
    if (r == 0)
      row_y[0] = origin_y;
    else if (r == 1)
      row_y[1] = row_y[0] + row_step_top_mid;
    else
      row_y[r] = row_y[r - 1] + row_step_mid_bot;
  }

  auto map_grid_x = [&](double gx) -> double {
    if (n_cols <= 1) return origin_x + gx * min_col_span;
    const double clamped = std::clamp(gx, 0.0, static_cast<double>(n_cols - 1));
    const std::size_t lo = static_cast<std::size_t>(std::floor(clamped));
    const std::size_t hi = std::min(lo + 1, n_cols - 1);
    const double frac = clamped - static_cast<double>(lo);
    return col_x[lo] + frac * (col_x[hi] - col_x[lo]);
  };
  auto map_grid_y = [&](double gy) -> double {
    if (n_rows <= 1) return origin_y + gy * row_step_top_mid;
    const double clamped = std::clamp(gy, 0.0, static_cast<double>(n_rows - 1));
    const std::size_t lo = static_cast<std::size_t>(std::floor(clamped));
    const std::size_t hi = std::min(lo + 1, n_rows - 1);
    const double frac = clamped - static_cast<double>(lo);
    return row_y[lo] + frac * (row_y[hi] - row_y[lo]);
  };

  std::unordered_map<Id, Point> bus_center;
  const double side_col_inward_shift = 40.0;
  const bool apply_side_inward_shift =
      (!is_tree_spine && max_gy >= 1.5 && n_cols >= 3);
  for (Id bid : core_nodes) {
    const GridCoord& gc = bus_grid[bid];
    double x = map_grid_x(gc.gx);
    const double y = map_grid_y(gc.gy);
    if (apply_side_inward_shift && !gc.is_top_row && !gc.is_bottom_hub) {
      if (gc.is_left_col)
        x += side_col_inward_shift;
      else if (gc.is_right_col)
        x -= side_col_inward_shift;
    }
    bus_center[bid] = {SnapCoord(x, grid), SnapCoord(y, grid)};
  }

  for (Id bid : core_nodes) {
    const Point c = bus_center[bid];
    if (busbar_set.count(bid)) {
      const int qt = core_bus_qt.at(bid);
      ApplyBlockOrientation(bid, qt, orig_blocks, hints, cfg, working_blocks,
                            chosen_qts);
      const Rect orig_r = SanitizeRect(orig_blocks.at(bid).rect);
      const double thick = std::clamp(
          std::min(orig_r.r - orig_r.l, orig_r.b - orig_r.t), 4.0, 24.0);
      const double span =
          std::max(56.0, std::max(orig_r.r - orig_r.l, orig_r.b - orig_r.t));
      if (!bus_vertical[bid]) {
        (*final_rects)[bid] = {c.x - 0.5 * span, c.y - 0.5 * thick,
                               c.x + 0.5 * span, c.y + 0.5 * thick};
      } else {
        (*final_rects)[bid] = {c.x - 0.5 * thick, c.y - 0.5 * span,
                               c.x + 0.5 * thick, c.y + 0.5 * span};
      }
    } else {
      std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
      if (const auto ait = adj.find(bid); ait != adj.end()) {
        for (const IncidentEdge& ie : ait->second) {
          if (const auto nit = bus_center.find(ie.peer);
              nit != bus_center.end()) {
            pin_t.emplace_back(ie.my_pin, std::make_pair(nit->second.x - c.x,
                                                         nit->second.y - c.y));
          } else if (const auto rtit = bus_radial_trees.find(bid);
                     rtit != bus_radial_trees.end()) {
            for (std::size_t ridx : rtit->second) {
              const auto& mems = radial_trees[ridx].members;
              if (std::find(mems.begin(), mems.end(), ie.peer) != mems.end()) {
                pin_t.emplace_back(
                    ie.my_pin, std::make_pair(radial_dims[ridx].ox * 100.0,
                                              radial_dims[ridx].oy * 100.0));
                break;
              }
            }
          }
        }
      }
      const auto hit = hints.find(bid);
      const BlockLayoutHint h =
          (hit != hints.end()) ? hit->second : BlockLayoutHint{};
      const int qt =
          ChooseBestQuarterTurns(orig_blocks.at(bid), h, pin_t,
                                 NormalizeQuarterTurns(h.quarter_turns), cfg);
      ApplyBlockOrientation(bid, qt, orig_blocks, hints, cfg, working_blocks,
                            chosen_qts);
      const auto dwh = OrientedDims(bid, qt, orig_blocks, hints, cfg);
      (*final_rects)[bid] = {c.x - 0.5 * dwh.first, c.y - 0.5 * dwh.second,
                             c.x + 0.5 * dwh.first, c.y + 0.5 * dwh.second};
    }
  }

  for (std::size_t eid = 0; eid < chains.size(); ++eid) {
    const ChainSegment& cs = chains[eid];
    if (!cs.in_core || cs.chain_blocks.empty()) continue;
    const auto cait = bus_center.find(cs.a);
    const auto cbit = bus_center.find(cs.b);
    const auto gait = bus_grid.find(cs.a);
    const auto gbit = bus_grid.find(cs.b);
    if (cait == bus_center.end() || cbit == bus_center.end() ||
        gait == bus_grid.end() || gbit == bus_grid.end()) {
      continue;
    }
    const Point ca = cait->second;
    const Point cb = cbit->second;
    const GridCoord& ga = gait->second;
    const GridCoord& gb = gbit->second;
    const bool horiz = (std::abs(ga.gy - gb.gy) < 0.25 &&
                        std::abs(cb.x - ca.x) >= std::abs(cb.y - ca.y));
    const bool is_vert_col = (!horiz && std::abs(ga.gx - gb.gx) < 0.25 &&
                              std::abs(ga.gy - gb.gy) > 0.5);
    const ParallelChainCorridor corridor =
        compute_parallel_chain_corridor(eid, horiz, is_vert_col);

    const auto key = (cs.a <= cs.b) ? std::make_pair(cs.a, cs.b)
                                    : std::make_pair(cs.b, cs.a);
    const auto& lane_list = parallel_core_lanes[key];
    double lane_off = 0.0;
    if (lane_list.size() > 1) {
      std::size_t lane_idx = 0;
      for (std::size_t li = 0; li < lane_list.size(); ++li) {
        if (lane_list[li] == eid) {
          lane_idx = li;
          break;
        }
      }
      double max_cross_dim = 24.0;
      for (std::size_t le : lane_list) {
        for (Id mb : chains[le].chain_blocks) {
          const auto hit = hints.find(mb);
          const int cand_qt =
              horiz ? 0
                    : ((hit != hints.end())
                           ? ResolveAllowedQuarterTurn(hit->second, 1, cfg)
                           : 1);
          const auto dwh = OrientedDims(mb, cand_qt, orig_blocks, hints, cfg);
          max_cross_dim =
              std::max(max_cross_dim, horiz ? dwh.second : dwh.first);
        }
      }
      const double lane_step = std::max(pin_space, max_cross_dim + item_gap);
      lane_off = SnapCoord((static_cast<double>(lane_idx) -
                            0.5 * static_cast<double>(lane_list.size() - 1)) *
                               lane_step,
                           grid);
    }

    const std::size_t k = cs.chain_blocks.size();
    if (horiz) {
      const double y_axis = SnapCoord(
          0.5 * (ca.y + cb.y) +
              (corridor.active ? corridor.lane_total_shift : lane_off),
          grid);
      const double x0 = ca.x;
      const double x1 = cb.x;
      for (std::size_t i = 0; i < k; ++i) {
        const Id mbid = cs.chain_blocks[i];
        const double cx = SnapCoord(
            x0 + (static_cast<double>(i + 1) / static_cast<double>(k + 1)) *
                     (x1 - x0),
            grid);
        std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
        const auto ait = adj.find(mbid);
        if (ait != adj.end()) {
          const Id prev_b = (i == 0) ? cs.a : cs.chain_blocks[i - 1];
          const Id next_b = (i + 1 == k) ? cs.b : cs.chain_blocks[i + 1];
          const double sgn_dir = (x1 >= x0) ? 1.0 : -1.0;
          for (const IncidentEdge& ie : ait->second) {
            if (ie.peer == prev_b)
              pin_t.emplace_back(ie.my_pin, std::make_pair(-sgn_dir, 0.0));
            else if (ie.peer == next_b)
              pin_t.emplace_back(ie.my_pin, std::make_pair(sgn_dir, 0.0));
          }
        }
        const auto hit = hints.find(mbid);
        const int qt = ChooseBestQuarterTurns(
            orig_blocks.at(mbid),
            (hit != hints.end()) ? hit->second : BlockLayoutHint{}, pin_t, 0,
            cfg);
        ApplyBlockOrientation(mbid, qt, orig_blocks, hints, cfg, working_blocks,
                              chosen_qts);
        const auto dwh = OrientedDims(mbid, qt, orig_blocks, hints, cfg);
        (*final_rects)[mbid] = {cx - 0.5 * dwh.first, y_axis - 0.5 * dwh.second,
                                cx + 0.5 * dwh.first,
                                y_axis + 0.5 * dwh.second};
      }
    } else {
      const double x_axis =
          (!ga.is_top_row && !ga.is_bottom_hub)
              ? ca.x
              : ((!gb.is_top_row && !gb.is_bottom_hub) ? cb.x
                                                       : 0.5 * (ca.x + cb.x));
      double x_drop = x_axis;
      if (apply_side_inward_shift && (ga.is_bottom_hub || gb.is_bottom_hub) &&
          !(ga.is_bottom_hub && gb.is_bottom_hub)) {
        const GridCoord& col_g = ga.is_bottom_hub ? gb : ga;
        if (col_g.gy > 0.5 && col_g.gy < max_gy - 0.5) {
          if (col_g.is_left_col)
            x_drop = x_axis + 28.0;
          else if (col_g.is_right_col)
            x_drop = x_axis - 28.0;
        }
      }
      x_drop = SnapCoord(corridor.active ? (x_axis + corridor.lane_total_shift)
                                         : (x_drop + lane_off),
                         grid);
      const double y0 = ca.y;
      const double y1 = cb.y;
      for (std::size_t i = 0; i < k; ++i) {
        const Id mbid = cs.chain_blocks[i];
        const double cy = SnapCoord(
            y0 + (static_cast<double>(i + 1) / static_cast<double>(k + 1)) *
                     (y1 - y0),
            grid);
        std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
        const auto ait = adj.find(mbid);
        if (ait != adj.end()) {
          const Id prev_b = (i == 0) ? cs.a : cs.chain_blocks[i - 1];
          const Id next_b = (i + 1 == k) ? cs.b : cs.chain_blocks[i + 1];
          const double sgn_dir = (y1 >= y0) ? 1.0 : -1.0;
          for (const IncidentEdge& ie : ait->second) {
            if (ie.peer == prev_b)
              pin_t.emplace_back(ie.my_pin, std::make_pair(0.0, -sgn_dir));
            else if (ie.peer == next_b)
              pin_t.emplace_back(ie.my_pin, std::make_pair(0.0, sgn_dir));
          }
        }
        const auto hit = hints.find(mbid);
        const int qt = ChooseBestQuarterTurns(
            orig_blocks.at(mbid),
            (hit != hints.end()) ? hit->second : BlockLayoutHint{}, pin_t, 1,
            cfg);
        ApplyBlockOrientation(mbid, qt, orig_blocks, hints, cfg, working_blocks,
                              chosen_qts);
        const auto dwh = OrientedDims(mbid, qt, orig_blocks, hints, cfg);
        (*final_rects)[mbid] = {x_drop - 0.5 * dwh.first, cy - 0.5 * dwh.second,
                                x_drop + 0.5 * dwh.first,
                                cy + 0.5 * dwh.second};
      }
    }
  }

  // Stage C2b: Radial subtrees.
  for (Id bid : core_nodes) {
    const auto rtit = bus_radial_trees.find(bid);
    if (rtit == bus_radial_trees.end() || rtit->second.empty()) continue;
    const auto& rlist = rtit->second;
    const Point bc = bus_center[bid];
    const GridCoord& gc = bus_grid[bid];
    const bool vert_bus = bus_vertical[bid];

    double total_along = 0.0;
    const double subtree_gap = 36.0;
    for (std::size_t i = 0; i < rlist.size(); ++i) {
      total_along += radial_dims[rlist[i]].width_along_parent;
      if (i + 1 < rlist.size()) total_along += subtree_gap;
    }

    double cursor = -0.5 * total_along;
    if (apply_side_inward_shift && !gc.is_top_row && !gc.is_bottom_hub &&
        rlist.size() == 1 && !vert_bus && busbar_set.count(bid) != 0) {
      cursor = (gc.is_left_col ? -28.0 : 28.0) -
               0.5 * radial_dims[rlist[0]].width_along_parent;
    }
    for (std::size_t i = 0; i < rlist.size(); ++i) {
      const std::size_t rt_idx = rlist[i];
      const MeasuredRadialTree& md = radial_dims[rt_idx];
      const double sub_mid = cursor + 0.5 * md.width_along_parent;
      double ax = bc.x;
      double ay = bc.y;
      if (std::abs(md.oy) > std::abs(md.ox))
        ax += SnapCoord(sub_mid, grid);
      else
        ay += SnapCoord(sub_mid, grid);
      (void)layout_radial_subtree(radial_trees[rt_idx], md.ox, md.oy, true, ax,
                                  ay);
      cursor += md.width_along_parent + subtree_gap;
    }
  }

  // Stage C3: Busbar adaptive resizing & sliding pins.
  std::vector<Id> all_comp_buses = comp_buses;
  std::sort(all_comp_buses.begin(), all_comp_buses.end(), [&](Id a, Id b) {
    const bool ca = core_node_set.count(a) != 0;
    const bool cb = core_node_set.count(b) != 0;
    if (ca != cb) return !ca;
    return a < b;
  });

  for (Id bid : all_comp_buses) {
    const int qt = chosen_qts->count(bid) ? chosen_qts->at(bid)
                                          : (bus_vertical[bid] ? 1 : 0);
    Rect br = final_rects->at(bid);
    std::vector<Pin> updated_pins;
    SolveBusbarResizingAndPins(bid, qt, orig_blocks, hints, adj, *final_rects,
                               *working_blocks, cfg, &br, &updated_pins,
                               /*allow_expand_override=*/true);
    (*final_rects)[bid] = br;
    (*working_blocks)[bid].pins = std::move(updated_pins);
  }

  *comp_bbox_out = ResolveComponentOverlapsAndReprojectBuses(
      comp_nodes, all_comp_buses, orig_blocks, hints, adj, *chosen_qts,
      bus_vertical, cfg, obs_buf, final_rects, working_blocks);
  return true;
}

}  // namespace sld_detail
}  // namespace localroute
