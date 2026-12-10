// Stage 1-2 of the layered layout pipeline: delay-aware FAS, conservative
// pure-feedback chain detection, and Network Simplex / heuristic layering.
// See docs/guide/08_layered_auto_arrange.md

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "layered_layout_internal.h"

namespace localroute {
namespace layered_detail {
namespace {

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

void ApplyFlipToNodeEdges(std::size_t flipped_lu,
                          std::vector<LocalEdge>* cedges) {
  auto mirror_dirs = [](unsigned dirs) -> unsigned {
    const bool has_l = (dirs & kLeft) != 0;
    const bool has_r = (dirs & kRight) != 0;
    dirs &= ~(kLeft | kRight);
    if (has_l) {
      dirs |= kRight;
    }
    if (has_r) {
      dirs |= kLeft;
    }
    return dirs;
  };
  for (LocalEdge& e : *cedges) {
    if (e.u == flipped_lu) {
      e.u_pin_x = 1.0 - e.u_pin_x;
      e.u_dirs = mirror_dirs(e.u_dirs);
    }
    if (e.v == flipped_lu) {
      e.v_pin_x = 1.0 - e.v_pin_x;
      e.v_dirs = mirror_dirs(e.v_dirs);
    }
  }
}

struct PureFeedbackChain {
  std::vector<std::size_t> chain_nodes;
  std::vector<std::size_t> internal_edges;
  std::size_t entry_edge = 0;  // u_src -> f_0
  std::size_t exit_edge = 0;   // f_{k-1} -> u_dst
  std::size_t u_src = 0;
  std::size_t u_dst = 0;
  int score = 0;
};

// Detects unambiguous simple degree-(1,1) feedback chains inside each SCC.
// Removing an accepted chain C must leave the entire SCC remainder strictly
// acyclic; any coupled multi-loop SCC where removing C still leaves another
// cycle conservatively yields zero accepted chains.
void DetectPureFeedbackChains(
    std::size_t cn, const std::vector<SubNode>& nodes,
    const std::vector<std::size_t>& comp_node_indices,
    const std::vector<int>& orig_in_deg, const std::vector<int>& orig_out_deg,
    std::vector<LocalEdge>* cedges,
    std::vector<bool>* is_feedback_chain_node_out,
    std::vector<bool>* is_feedback_node_out,
    std::vector<std::size_t>* flipped_local_indices_out) {
  std::vector<std::vector<std::size_t>> orig_adj(cn);
  std::vector<std::vector<std::size_t>> out_edge_ids(cn);
  std::vector<std::vector<std::size_t>> in_edge_ids(cn);
  for (std::size_t ei = 0; ei < cedges->size(); ++ei) {
    const LocalEdge& e = (*cedges)[ei];
    orig_adj[e.u].push_back(e.v);
    out_edge_ids[e.u].push_back(ei);
    in_edge_ids[e.v].push_back(ei);
  }

  std::vector<int> scc_id;
  int scc_count = 0;
  ComputeSccs(cn, orig_adj, &scc_id, &scc_count);

  std::vector<std::vector<std::size_t>> scc_members(
      static_cast<std::size_t>(scc_count));
  for (std::size_t i = 0; i < cn; ++i) {
    scc_members[static_cast<std::size_t>(scc_id[i])].push_back(i);
  }

  for (int sc = 0; sc < scc_count; ++sc) {
    const auto& members = scc_members[static_cast<std::size_t>(sc)];
    if (members.size() < 2) {
      continue;
    }

    std::unordered_set<std::size_t> scc_set(members.begin(), members.end());
    std::unordered_set<std::size_t> entry_anchors;
    std::unordered_set<std::size_t> exit_anchors;
    for (std::size_t u : members) {
      const SubNode& sn = nodes[comp_node_indices[u]];
      if (sn.pin_to_left_boundary) {
        entry_anchors.insert(u);
      }
      if (sn.pin_to_right_boundary) {
        exit_anchors.insert(u);
      }
    }
    for (const LocalEdge& e : *cedges) {
      const bool u_in = scc_set.count(e.u) != 0;
      const bool v_in = scc_set.count(e.v) != 0;
      if (!u_in && v_in) {
        entry_anchors.insert(e.v);
      } else if (u_in && !v_in) {
        exit_anchors.insert(e.u);
      }
    }

    auto is_simple_chain_member = [&](std::size_t u) -> bool {
      const SubNode& sn = nodes[comp_node_indices[u]];
      return orig_in_deg[u] == 1 && orig_out_deg[u] == 1 &&
             sn.allow_auto_flip && !sn.pin_to_left_boundary &&
             !sn.pin_to_right_boundary;
    };

    // Enumerate maximal simple degree-(1,1) chains strictly inside S.
    std::vector<PureFeedbackChain> candidates;
    std::unordered_set<std::size_t> visited_chain_nodes;
    for (std::size_t start : members) {
      if (!is_simple_chain_member(start) || visited_chain_nodes.count(start)) {
        continue;
      }
      const LocalEdge& in_e = (*cedges)[in_edge_ids[start][0]];
      const std::size_t prev_u = in_e.u;
      if (!scc_set.count(prev_u)) {
        continue;
      }
      // Only start from head of maximal chain (prev_u is not chain-eligible).
      if (is_simple_chain_member(prev_u) && prev_u != start) {
        continue;
      }

      PureFeedbackChain cand;
      cand.u_src = prev_u;
      cand.entry_edge = in_edge_ids[start][0];
      std::size_t cur = start;
      bool valid_walk = true;
      std::unordered_set<std::size_t> local_seen;
      while (cur != prev_u) {
        if (!local_seen.insert(cur).second) {
          valid_walk = false;
          break;
        }
        cand.chain_nodes.push_back(cur);
        visited_chain_nodes.insert(cur);
        const std::size_t next_ei = out_edge_ids[cur][0];
        const std::size_t nxt = (*cedges)[next_ei].v;
        if (!scc_set.count(nxt)) {
          valid_walk = false;
          break;
        }
        if (is_simple_chain_member(nxt)) {
          cand.internal_edges.push_back(next_ei);
          cur = nxt;
        } else {
          cand.exit_edge = next_ei;
          cand.u_dst = nxt;
          break;
        }
      }
      if (!valid_walk || cand.chain_nodes.empty() || cand.u_src == cand.u_dst) {
        continue;
      }

      // Conservative Unambiguity Gate: removing C must make S \ C strictly
      // Strict acyclicity gate: only accept C when S \ C has zero remaining
      // cycles so coupled multi-loop SCCs never get split into unstable bands.
      // acyclic AND u_dst must reach u_src in S \ C.
      std::unordered_set<std::size_t> c_set(cand.chain_nodes.begin(),
                                            cand.chain_nodes.end());
      std::unordered_map<std::size_t, std::size_t> rem_idx;
      std::vector<std::size_t> rem_nodes;
      rem_nodes.reserve(members.size() - c_set.size());
      for (std::size_t u : members) {
        if (!c_set.count(u)) {
          rem_idx.emplace(u, rem_nodes.size());
          rem_nodes.push_back(u);
        }
      }
      const std::size_t rn = rem_nodes.size();
      if (rn < 2) {
        continue;
      }
      std::vector<std::vector<std::size_t>> rem_adj(rn);
      std::vector<int> rem_in(rn, 0);
      for (std::size_t u : rem_nodes) {
        const std::size_t ru = rem_idx.at(u);
        for (std::size_t ei : out_edge_ids[u]) {
          const std::size_t v = (*cedges)[ei].v;
          const auto vit = rem_idx.find(v);
          if (vit != rem_idx.end()) {
            rem_adj[ru].push_back(vit->second);
            ++rem_in[vit->second];
          }
        }
      }
      std::queue<std::size_t> kq;
      for (std::size_t i = 0; i < rn; ++i) {
        if (rem_in[i] == 0) {
          kq.push(i);
        }
      }
      std::size_t topo_cnt = 0;
      while (!kq.empty()) {
        const std::size_t u = kq.front();
        kq.pop();
        ++topo_cnt;
        for (std::size_t v : rem_adj[u]) {
          if (--rem_in[v] == 0) {
            kq.push(v);
          }
        }
      }
      if (topo_cnt != rn) {
        continue;  // Another cycle still exists in S \ C -> coupled SCC!
      }
      if (!IsReachable(rem_idx.at(cand.u_dst), rem_idx.at(cand.u_src),
                       rem_adj)) {
        continue;
      }

      // Direction & semantic scoring so forward branches are never flipped.
      const bool src_is_entry = entry_anchors.count(cand.u_src) != 0;
      const bool dst_is_entry = entry_anchors.count(cand.u_dst) != 0;
      const bool src_is_exit = exit_anchors.count(cand.u_src) != 0;
      const bool dst_is_exit = exit_anchors.count(cand.u_dst) != 0;
      if ((src_is_entry && dst_is_exit) ||
          (src_is_entry && !dst_is_entry && !src_is_exit) ||
          (dst_is_exit && !src_is_exit && !dst_is_entry)) {
        continue;  // This is clearly part of the forward entry->exit trunk.
      }

      int sc_val = 0;
      if (dst_is_entry) {
        sc_val += 100;
      }
      if (src_is_exit) {
        sc_val += 100;
      }
      for (std::size_t fn : cand.chain_nodes) {
        const SubNode& fsn = nodes[comp_node_indices[fn]];
        if (fsn.is_state_or_delay) {
          sc_val += 10;
        }
        if (fsn.is_flipped) {
          sc_val += 6;
        }
      }
      sc_val = std::max(sc_val, sc_val + (*cedges)[cand.entry_edge].fb_score +
                                    (*cedges)[cand.exit_edge].fb_score);
      if (sc_val <= 0) {
        continue;
      }
      cand.score = sc_val;
      candidates.push_back(std::move(cand));
    }

    if (candidates.empty()) {
      continue;
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const PureFeedbackChain& a, const PureFeedbackChain& b) {
                if (a.score != b.score) {
                  return a.score > b.score;
                }
                if (a.chain_nodes.size() != b.chain_nodes.size()) {
                  return a.chain_nodes.size() < b.chain_nodes.size();
                }
                return a.chain_nodes.front() < b.chain_nodes.front();
              });
    if (candidates.size() >= 2 && candidates[0].score == candidates[1].score) {
      continue;  // Ambiguous tie -> conservative no-flip.
    }

    const PureFeedbackChain& chosen = candidates.front();
    (*cedges)[chosen.entry_edge].reversed = true;
    (*cedges)[chosen.entry_edge].is_feedback_turnaround = true;
    (*cedges)[chosen.exit_edge].reversed = true;
    (*cedges)[chosen.exit_edge].is_feedback_turnaround = true;
    for (std::size_t iei : chosen.internal_edges) {
      (*cedges)[iei].reversed = true;
      (*cedges)[iei].is_feedback_chain_internal = true;
    }
    for (std::size_t fn : chosen.chain_nodes) {
      (*is_feedback_chain_node_out)[fn] = true;
      (*is_feedback_node_out)[fn] = true;
      const SubNode& fsn = nodes[comp_node_indices[fn]];
      if (!fsn.is_flipped) {
        flipped_local_indices_out->push_back(fn);
        ApplyFlipToNodeEdges(fn, cedges);
      }
    }
  }
}

struct NetworkSimplexEdge {
  std::size_t u = 0;
  std::size_t v = 0;
  std::int64_t weight = 1;
  bool in_tree = false;
  std::int64_t cut_value = 0;
};

// Gansner et al. (1993) Network Simplex minimum-edge-length layering on the
// forward DAG. Returns feasible 0-based layer indices for [0..dag_n-1].
void ComputeNetworkSimplexLayers(
    std::size_t dag_n, const std::vector<std::vector<std::size_t>>& dag_out,
    const std::vector<std::vector<std::size_t>>& dag_in,
    const std::vector<bool>& left_pinned, bool pull_sources_right,
    std::vector<std::size_t>* dag_layer_out) {
  dag_layer_out->assign(dag_n, 0);
  if (dag_n <= 1) {
    return;
  }

  // Collapse parallel DAG edges cleanly and anchor sources via super-source.
  const std::size_t anchor = dag_n;
  const std::size_t total_n = dag_n + 1;
  std::vector<NetworkSimplexEdge> edges;
  edges.reserve(dag_n * 2);

  std::unordered_map<std::uint64_t, std::size_t> edge_idx;
  for (std::size_t u = 0; u < dag_n; ++u) {
    for (std::size_t v : dag_out[u]) {
      const std::uint64_t key =
          (static_cast<std::uint64_t>(u) << 32) | static_cast<std::uint64_t>(v);
      const auto it = edge_idx.find(key);
      if (it == edge_idx.end()) {
        edge_idx.emplace(key, edges.size());
        edges.push_back({u, v, 1, false, 0});
      } else {
        ++edges[it->second].weight;
      }
    }
  }
  for (std::size_t u = 0; u < dag_n; ++u) {
    if (dag_in[u].empty()) {
      const std::int64_t w =
          left_pinned[u] ? 10000 : (pull_sources_right ? 0 : 1);
      edges.push_back({anchor, u, w, false, 0});
    }
  }

  std::vector<std::vector<std::size_t>> out_edges(total_n);
  std::vector<std::vector<std::size_t>> in_edges(total_n);
  for (std::size_t ei = 0; ei < edges.size(); ++ei) {
    out_edges[edges[ei].u].push_back(ei);
    in_edges[edges[ei].v].push_back(ei);
  }

  // Initial feasible rank by topological longest path from anchor.
  std::vector<int> indeg(total_n, 0);
  for (const NetworkSimplexEdge& e : edges) {
    ++indeg[e.v];
  }
  std::vector<std::int64_t> rank(total_n, 1);
  rank[anchor] = 0;
  std::queue<std::size_t> tq;
  for (std::size_t i = 0; i < total_n; ++i) {
    if (indeg[i] == 0) {
      tq.push(i);
    }
  }
  while (!tq.empty()) {
    const std::size_t u = tq.front();
    tq.pop();
    for (std::size_t ei : out_edges[u]) {
      const std::size_t v = edges[ei].v;
      rank[v] = std::max(rank[v], rank[u] + 1);
      if (--indeg[v] == 0) {
        tq.push(v);
      }
    }
  }

  // Build initial tight spanning tree rooted at anchor.
  std::vector<bool> in_tree_node(total_n, false);
  std::vector<std::size_t> tree_edge_list;
  tree_edge_list.reserve(total_n - 1);
  in_tree_node[anchor] = true;
  std::size_t tree_nodes = 1;

  auto expand_tight = [&]() {
    std::queue<std::size_t> bfs;
    for (std::size_t i = 0; i < total_n; ++i) {
      if (in_tree_node[i]) {
        bfs.push(i);
      }
    }
    while (!bfs.empty()) {
      const std::size_t x = bfs.front();
      bfs.pop();
      for (std::size_t ei : out_edges[x]) {
        const std::size_t y = edges[ei].v;
        if (!in_tree_node[y] && rank[y] - rank[x] == 1) {
          in_tree_node[y] = true;
          edges[ei].in_tree = true;
          tree_edge_list.push_back(ei);
          ++tree_nodes;
          bfs.push(y);
        }
      }
      for (std::size_t ei : in_edges[x]) {
        const std::size_t y = edges[ei].u;
        if (!in_tree_node[y] && rank[x] - rank[y] == 1) {
          in_tree_node[y] = true;
          edges[ei].in_tree = true;
          tree_edge_list.push_back(ei);
          ++tree_nodes;
          bfs.push(y);
        }
      }
    }
  };

  expand_tight();
  while (tree_nodes < total_n) {
    bool found = false;
    bool best_leaves_tree = false;
    std::int64_t best_slack = std::numeric_limits<std::int64_t>::max();
    for (const NetworkSimplexEdge& e : edges) {
      const bool u_in = in_tree_node[e.u];
      const bool v_in = in_tree_node[e.v];
      if (u_in == v_in) {
        continue;
      }
      const std::int64_t slack = rank[e.v] - rank[e.u] - 1;
      if (!found || slack < best_slack) {
        found = true;
        best_slack = slack;
        best_leaves_tree = u_in;
      }
    }
    if (!found) {
      break;
    }
    if (best_slack != 0) {
      const std::int64_t delta = best_leaves_tree ? best_slack : -best_slack;
      for (std::size_t i = 0; i < total_n; ++i) {
        if (in_tree_node[i]) {
          rank[i] += delta;
        }
      }
    }
    expand_tight();
  }

  // Compute net node weight: w_out - w_in.
  std::vector<std::int64_t> net_out(total_n, 0);
  for (const NetworkSimplexEdge& e : edges) {
    net_out[e.u] += e.weight;
    net_out[e.v] -= e.weight;
  }

  // Simplex pivots with DFS low/lim subtree queries and iteration safety cap.
  std::vector<std::size_t> parent(total_n, total_n);
  std::vector<std::size_t> parent_edge(total_n, edges.size());
  std::vector<std::size_t> low(total_n, 0);
  std::vector<std::size_t> lim(total_n, 0);
  std::vector<std::int64_t> f_out(total_n, 0);
  std::vector<std::vector<std::pair<std::size_t, std::size_t>>> tree_adj(
      total_n);

  const std::size_t max_iters =
      std::min<std::size_t>(std::max<std::size_t>(64, 4 * dag_n), 4000);
  std::size_t zero_delta_streak = 0;

  for (std::size_t iter = 0; iter < max_iters; ++iter) {
    for (auto& adj : tree_adj) {
      adj.clear();
    }
    for (std::size_t ei : tree_edge_list) {
      const NetworkSimplexEdge& e = edges[ei];
      tree_adj[e.u].emplace_back(e.v, ei);
      tree_adj[e.v].emplace_back(e.u, ei);
    }

    // Iterative post-order traversal from anchor to assign low/lim & cut vals.
    struct SimplexSubtreeDfsFrame {
      std::size_t node = 0;
      std::size_t pos = 0;
    };
    std::vector<SimplexSubtreeDfsFrame> stack;
    stack.reserve(total_n);
    std::fill(parent.begin(), parent.end(), total_n);
    std::fill(parent_edge.begin(), parent_edge.end(), edges.size());
    std::size_t timer = 1;
    low[anchor] = 1;
    stack.push_back({anchor, 0});

    while (!stack.empty()) {
      SimplexSubtreeDfsFrame& top = stack.back();
      const std::size_t u = top.node;
      if (top.pos < tree_adj[u].size()) {
        const std::size_t v = tree_adj[u][top.pos].first;
        const std::size_t ei = tree_adj[u][top.pos].second;
        ++top.pos;
        if (v == parent[u]) {
          continue;
        }
        parent[v] = u;
        parent_edge[v] = ei;
        low[v] = timer;
        stack.push_back({v, 0});
      } else {
        lim[u] = timer++;
        std::int64_t sub_sum = net_out[u];
        for (const auto& ch : tree_adj[u]) {
          const std::size_t v = ch.first;
          if (parent[v] == u) {
            sub_sum += f_out[v];
          }
        }
        f_out[u] = sub_sum;
        if (u != anchor && parent_edge[u] < edges.size()) {
          const std::size_t pe = parent_edge[u];
          const bool child_to_parent = (edges[pe].u == u);
          edges[pe].cut_value = child_to_parent ? f_out[u] : -f_out[u];
        }
        stack.pop_back();
      }
    }

    // Pick tree edge with most negative cut value.
    std::size_t leave_idx = edges.size();
    std::size_t leave_tree_pos = tree_edge_list.size();
    std::size_t leave_child = total_n;
    std::int64_t best_cut = 0;
    for (std::size_t ti = 0; ti < tree_edge_list.size(); ++ti) {
      const std::size_t ei = tree_edge_list[ti];
      if (edges[ei].cut_value < best_cut) {
        best_cut = edges[ei].cut_value;
        leave_idx = ei;
        leave_tree_pos = ti;
      }
    }
    if (leave_idx == edges.size()) {
      break;
    }

    const NetworkSimplexEdge& le = edges[leave_idx];
    leave_child = (parent[le.u] == le.v) ? le.u : le.v;
    const std::size_t sub_lo = low[leave_child];
    const std::size_t sub_hi = lim[leave_child];
    auto in_subtree = [&](std::size_t x) -> bool {
      return lim[x] >= sub_lo && lim[x] <= sub_hi;
    };

    // If edge goes parent -> child, loosen by shifting subtree +delta;
    // blocking edges leave subtree (u in S, v not in S).
    // If edge goes child -> parent, loosen by shifting subtree -delta;
    // blocking edges enter subtree (u not in S, v in S).
    const bool shift_subtree_plus = (edges[leave_idx].v == leave_child);

    std::size_t enter_idx = edges.size();
    std::int64_t min_delta = std::numeric_limits<std::int64_t>::max();
    for (std::size_t ei = 0; ei < edges.size(); ++ei) {
      const NetworkSimplexEdge& e = edges[ei];
      if (e.in_tree) {
        continue;
      }
      const bool u_in = in_subtree(e.u);
      const bool v_in = in_subtree(e.v);
      const bool valid_cross =
          shift_subtree_plus ? (u_in && !v_in) : (!u_in && v_in);
      if (!valid_cross) {
        continue;
      }
      const std::int64_t slack = rank[e.v] - rank[e.u] - 1;
      if (slack < min_delta) {
        min_delta = slack;
        enter_idx = ei;
        if (min_delta == 0) {
          break;
        }
      }
    }
    if (enter_idx == edges.size()) {
      break;
    }

    if (min_delta == 0) {
      ++zero_delta_streak;
      if (zero_delta_streak > std::min<std::size_t>(dag_n, 32)) {
        break;
      }
    } else {
      zero_delta_streak = 0;
      const std::int64_t signed_delta =
          shift_subtree_plus ? min_delta : -min_delta;
      for (std::size_t i = 0; i < total_n; ++i) {
        if (in_subtree(i)) {
          rank[i] += signed_delta;
        }
      }
    }

    edges[leave_idx].in_tree = false;
    edges[enter_idx].in_tree = true;
    tree_edge_list[leave_tree_pos] = enter_idx;
  }

  std::int64_t min_real_rank = std::numeric_limits<std::int64_t>::max();
  for (std::size_t u = 0; u < dag_n; ++u) {
    min_real_rank = std::min(min_real_rank, rank[u]);
  }
  for (std::size_t u = 0; u < dag_n; ++u) {
    (*dag_layer_out)[u] = static_cast<std::size_t>(rank[u] - min_real_rank);
  }
}

}  // namespace

std::vector<Pin> FlipBlockPinsHorizontal(const std::vector<Pin>& pins) {
  std::vector<Pin> flipped = pins;
  for (Pin& p : flipped) {
    p.x = 1.0 - p.x;
    const bool has_l = (p.dirs & kLeft) != 0;
    const bool has_r = (p.dirs & kRight) != 0;
    p.dirs &= ~(kLeft | kRight);
    if (has_l) {
      p.dirs |= kRight;
    }
    if (has_r) {
      p.dirs |= kLeft;
    }
  }
  return flipped;
}

ComponentLayeringResult RunComponentLayering(
    const std::vector<SubNode>& nodes, const std::vector<SubEdge>& edges,
    const std::vector<std::size_t>& comp_node_indices,
    const std::vector<std::size_t>& comp_edge_indices, const LayoutConfig& cfg,
    std::size_t used_budget_nodes, std::size_t budget_limit,
    bool emit_route_plans) {
  ComponentLayeringResult res;
  const std::size_t cn = comp_node_indices.size();
  const std::size_t ce = comp_edge_indices.size();
  const double dummy_h =
      cfg.enable_layered_channel_routing
          ? std::max(cfg.dummy_track_height,
                     2.0 * std::max(0.0, cfg.obstacle_buffer) + 2.0)
          : std::max(4.0, cfg.dummy_track_height);
  const double self_loop_pad = std::max(0.0, cfg.self_loop_headroom);

  std::unordered_map<std::size_t, std::size_t> local_idx;
  local_idx.reserve(cn);
  for (std::size_t i = 0; i < cn; ++i) {
    local_idx.emplace(comp_node_indices[i], i);
  }

  res.cedges.reserve(ce);
  std::vector<int> orig_in_deg(cn, 0);
  std::vector<int> orig_out_deg(cn, 0);
  for (std::size_t ei : comp_edge_indices) {
    const SubEdge& se = edges[ei];
    const std::size_t lu = local_idx.at(se.src_idx);
    const std::size_t lv = local_idx.at(se.dst_idx);
    const SubNode& nu = nodes[se.src_idx];
    const SubNode& nv = nodes[se.dst_idx];
    int score = 0;
    if (nu.is_state_or_delay || nv.is_state_or_delay) {
      score += 6;
    }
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
    res.cedges.push_back({se.orig_id, lu, lv, se.src_pin_id, se.dst_pin_id,
                          se.src_pin_x, se.dst_pin_x, se.src_pin_y,
                          se.dst_pin_y, se.src_dirs, se.dst_dirs, se.net_key,
                          se.label_width, score, false, false, false});
    ++orig_out_deg[lu];
    ++orig_in_deg[lv];
  }

  res.is_feedback_chain_node.assign(cn, false);
  res.is_feedback_node.assign(cn, false);

  // Step 1a: Conservative pure feedback chain detection & auto-flip.
  if (cfg.auto_flip_feedback) {
    DetectPureFeedbackChains(cn, nodes, comp_node_indices, orig_in_deg,
                             orig_out_deg, &res.cedges,
                             &res.is_feedback_chain_node, &res.is_feedback_node,
                             &res.flipped_local_indices);
  }

  // Step 1b: Delay/pin-direction-aware Feedback Arc Set on remaining active
  // (non-feedback-chain) edges.
  auto build_remaining_active_adj =
      [&](std::vector<std::vector<std::size_t>>* adj_out) {
        adj_out->assign(cn, {});
        for (const LocalEdge& e : res.cedges) {
          if (e.is_feedback_chain_internal || e.is_feedback_turnaround) {
            continue;
          }
          const std::size_t a = e.reversed ? e.v : e.u;
          const std::size_t b = e.reversed ? e.u : e.v;
          (*adj_out)[a].push_back(b);
        }
      };

  std::vector<std::vector<std::size_t>> active_adj;
  build_remaining_active_adj(&active_adj);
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
    for (std::size_t i = 0; i < res.cedges.size(); ++i) {
      const LocalEdge& e = res.cedges[i];
      if (!e.is_feedback_chain_internal && !e.is_feedback_turnaround &&
          e.fb_score > 0 && scc_id[e.u] == scc_id[e.v]) {
        scored_order.push_back(i);
      }
    }
    std::sort(scored_order.begin(), scored_order.end(),
              [&](std::size_t a, std::size_t b) {
                const LocalEdge& ea = res.cedges[a];
                const LocalEdge& eb = res.cedges[b];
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
      LocalEdge& e = res.cedges[ei];
      if (e.reversed || scc_id[e.u] != scc_id[e.v]) {
        continue;
      }
      build_remaining_active_adj(&active_adj);
      auto& out_u = active_adj[e.u];
      auto it = std::find(out_u.begin(), out_u.end(), e.v);
      if (it != out_u.end()) {
        out_u.erase(it);
      }
      if (IsReachable(e.v, e.u, active_adj)) {
        e.reversed = true;
        build_remaining_active_adj(&active_adj);
        ComputeSccs(cn, active_adj, &scc_id, &scc_count);
        if (!has_nontrivial_scc()) {
          break;
        }
      }
    }
  }

  if (has_nontrivial_scc()) {
    std::vector<std::vector<std::size_t>> out_edge_ids(cn);
    for (std::size_t i = 0; i < res.cedges.size(); ++i) {
      const LocalEdge& e = res.cedges[i];
      if (e.is_feedback_chain_internal || e.is_feedback_turnaround) {
        continue;
      }
      const std::size_t a = e.reversed ? e.v : e.u;
      out_edge_ids[a].push_back(i);
    }
    for (auto& vec : out_edge_ids) {
      std::sort(vec.begin(), vec.end(), [&](std::size_t a, std::size_t b) {
        if (res.cedges[a].fb_score != res.cedges[b].fb_score) {
          return res.cedges[a].fb_score < res.cedges[b].fb_score;
        }
        return res.cedges[a].orig_id < res.cedges[b].orig_id;
      });
    }

    std::vector<int> cur_in(cn, 0);
    std::vector<int> cur_out(cn, 0);
    for (const LocalEdge& e : res.cedges) {
      if (e.is_feedback_chain_internal || e.is_feedback_turnaround) {
        continue;
      }
      const std::size_t a = e.reversed ? e.v : e.u;
      const std::size_t b = e.reversed ? e.u : e.v;
      ++cur_out[a];
      ++cur_in[b];
    }
    std::vector<std::size_t> dfs_seeds;
    dfs_seeds.reserve(cn);
    for (std::size_t i = 0; i < cn; ++i) {
      if (!res.is_feedback_chain_node[i]) {
        dfs_seeds.push_back(i);
      }
    }
    std::sort(dfs_seeds.begin(), dfs_seeds.end(),
              [&](std::size_t a, std::size_t b) {
                const SubNode& na = nodes[comp_node_indices[a]];
                const SubNode& nb = nodes[comp_node_indices[b]];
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
    struct FasCycleDfsFrame {
      std::size_t u = 0;
      std::size_t pos = 0;
    };
    std::vector<FasCycleDfsFrame> stack;
    stack.reserve(cn);
    for (std::size_t seed : dfs_seeds) {
      if (color[seed] != 0) {
        continue;
      }
      color[seed] = 1;
      stack.push_back({seed, 0});
      while (!stack.empty()) {
        FasCycleDfsFrame& top = stack.back();
        const std::size_t u = top.u;
        if (top.pos < out_edge_ids[u].size()) {
          const std::size_t ei = out_edge_ids[u][top.pos++];
          LocalEdge& e = res.cedges[ei];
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
  for (const LocalEdge& e : res.cedges) {
    if (e.reversed) {
      ++res.feedback_edges_reversed;
      node_has_reversed_edge[e.u] = true;
      node_has_reversed_edge[e.v] = true;
    } else {
      node_has_forward_edge[e.u] = true;
      node_has_forward_edge[e.v] = true;
    }
  }
  for (std::size_t i = 0; i < cn; ++i) {
    const bool all_rev = node_has_reversed_edge[i] && !node_has_forward_edge[i];
    const bool flipped_rev =
        nodes[comp_node_indices[i]].is_flipped && node_has_reversed_edge[i];
    if (all_rev || flipped_rev) {
      res.is_feedback_node[i] = true;
    }
  }

  // Step 2: Forward DAG Layering (Network Simplex for N <= 2000; longest-path
  // + reverse-topological multi-pass right-push for N > 2000).
  std::vector<std::size_t> active_nodes;
  std::vector<std::size_t> local_to_dag(
      cn, std::numeric_limits<std::size_t>::max());
  active_nodes.reserve(cn);
  for (std::size_t i = 0; i < cn; ++i) {
    if (!res.is_feedback_chain_node[i]) {
      local_to_dag[i] = active_nodes.size();
      active_nodes.push_back(i);
    }
  }
  const std::size_t dag_n = active_nodes.size();
  std::vector<std::vector<std::size_t>> dag_out(dag_n);
  std::vector<std::vector<std::size_t>> dag_in(dag_n);
  std::vector<int> in_deg(dag_n, 0);
  for (const LocalEdge& e : res.cedges) {
    if (e.is_feedback_chain_internal || e.is_feedback_turnaround) {
      continue;
    }
    const std::size_t a = e.reversed ? e.v : e.u;
    const std::size_t b = e.reversed ? e.u : e.v;
    const std::size_t da = local_to_dag[a];
    const std::size_t db = local_to_dag[b];
    if (da >= dag_n || db >= dag_n) {
      continue;
    }
    dag_out[da].push_back(db);
    dag_in[db].push_back(da);
    ++in_deg[db];
  }

  std::vector<std::size_t> dag_layer(dag_n, 0);
  std::vector<bool> left_pinned(dag_n, false);
  for (std::size_t d = 0; d < dag_n; ++d) {
    left_pinned[d] =
        nodes[comp_node_indices[active_nodes[d]]].pin_to_left_boundary;
  }

  // Cap exact Network Simplex at N <= 2000 active DAG nodes; larger graphs
  // fall back to O(V + E) longest-path + reverse-topological right-push to
  // keep interactive auto-arrange latency bounded.
  if (cfg.enable_network_simplex_layering && dag_n <= 2000 && dag_n > 1) {
    ComputeNetworkSimplexLayers(dag_n, dag_out, dag_in, left_pinned,
                                cfg.pull_sources_right, &dag_layer);
  } else if (dag_n > 0) {
    auto cmp_orig = [&](std::size_t a, std::size_t b) {
      return nodes[comp_node_indices[active_nodes[a]]].orig_id >
             nodes[comp_node_indices[active_nodes[b]]].orig_id;
    };
    std::priority_queue<std::size_t, std::vector<std::size_t>,
                        decltype(cmp_orig)>
        topo_pq(cmp_orig);
    for (std::size_t i = 0; i < dag_n; ++i) {
      if (in_deg[i] == 0) {
        topo_pq.push(i);
      }
    }
    std::vector<std::size_t> topo;
    topo.reserve(dag_n);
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
    for (std::size_t u : topo) {
      for (std::size_t v : dag_out[u]) {
        dag_layer[v] = std::max(dag_layer[v], dag_layer[u] + 1);
      }
    }
    for (std::size_t i = 0; i < dag_n; ++i) {
      if (left_pinned[i] && dag_in[i].empty()) {
        dag_layer[i] = 0;
      }
    }
    // Reverse-topological right-push heuristic: compacts multi-stage
    // auxiliary chains right toward their downstream consumers in O(k(V+E)).
    if (cfg.pull_sources_right) {
      for (int pass = 0; pass < 4; ++pass) {
        bool moved = false;
        for (auto it = topo.rbegin(); it != topo.rend(); ++it) {
          const std::size_t u = *it;
          if (left_pinned[u] || dag_out[u].empty()) {
            continue;
          }
          if (!dag_in[u].empty() && dag_in[u].size() > dag_out[u].size()) {
            continue;
          }
          std::size_t min_succ = std::numeric_limits<std::size_t>::max();
          for (std::size_t v : dag_out[u]) {
            min_succ = std::min(min_succ, dag_layer[v]);
          }
          if (min_succ > 0 &&
              min_succ != std::numeric_limits<std::size_t>::max() &&
              min_succ - 1 > dag_layer[u]) {
            dag_layer[u] = min_succ - 1;
            moved = true;
          }
        }
        if (!moved) {
          break;
        }
      }
    }
  }

  res.layer.assign(cn, 0);
  for (std::size_t d = 0; d < dag_n; ++d) {
    res.layer[active_nodes[d]] = dag_layer[d];
  }

  res.max_layer = 0;
  for (std::size_t d = 0; d < dag_n; ++d) {
    res.max_layer = std::max(res.max_layer, dag_layer[d]);
  }
  if (cfg.align_sinks_right) {
    for (std::size_t d = 0; d < dag_n; ++d) {
      const std::size_t orig_li = active_nodes[d];
      if (nodes[comp_node_indices[orig_li]].pin_to_right_boundary &&
          dag_out[d].empty()) {
        res.layer[orig_li] = res.max_layer;
      }
    }
  }

  // Step 2a-bis: Assign right-to-left layers for accepted pure feedback chains
  // cleanly beneath the forward backbone [u_dst .. u_src].
  if (cfg.auto_flip_feedback) {
    std::vector<bool> fb_placed(cn, false);
    std::unordered_map<std::size_t, std::size_t> chain_entry_of;
    std::unordered_map<std::size_t, std::size_t> chain_exit_of;
    std::unordered_map<std::size_t, std::size_t> chain_next_edge;
    for (std::size_t ei = 0; ei < res.cedges.size(); ++ei) {
      const LocalEdge& e = res.cedges[ei];
      if (e.is_feedback_turnaround) {
        if (res.is_feedback_chain_node[e.v] &&
            !res.is_feedback_chain_node[e.u]) {
          chain_entry_of[e.v] = ei;
        } else if (res.is_feedback_chain_node[e.u] &&
                   !res.is_feedback_chain_node[e.v]) {
          chain_exit_of[e.u] = ei;
        }
      } else if (e.is_feedback_chain_internal) {
        chain_next_edge[e.u] = ei;
      }
    }
    for (std::size_t i = 0; i < cn; ++i) {
      if (!res.is_feedback_chain_node[i] || fb_placed[i] ||
          !chain_entry_of.count(i)) {
        continue;
      }
      const LocalEdge& ent = res.cedges[chain_entry_of.at(i)];
      const std::size_t u_src = ent.u;
      std::vector<std::size_t> chain_nodes;
      std::unordered_set<std::size_t> in_cur_chain;
      std::size_t cur = i;
      while (cur != cn && !fb_placed[cur] && in_cur_chain.insert(cur).second) {
        chain_nodes.push_back(cur);
        const auto nit = chain_next_edge.find(cur);
        if (nit == chain_next_edge.end()) {
          break;
        }
        cur = res.cedges[nit->second].v;
      }
      const std::size_t last = chain_nodes.back();
      if (!chain_exit_of.count(last)) {
        for (std::size_t cni : chain_nodes) {
          fb_placed[cni] = true;
        }
        continue;
      }
      const std::size_t u_dst = res.cedges[chain_exit_of.at(last)].v;
      std::size_t l_src = res.layer[u_src];
      const std::size_t l_dst = res.layer[u_dst];
      const std::size_t k = chain_nodes.size();
      std::size_t span = (l_src > l_dst) ? (l_src - l_dst) : 0;
      if (k > span + 1) {
        const std::size_t shift = k - (span + 1);
        for (std::size_t ni = 0; ni < cn; ++ni) {
          if ((!res.is_feedback_chain_node[ni] || fb_placed[ni]) &&
              res.layer[ni] >= l_src) {
            res.layer[ni] += shift;
          }
        }
        l_src += shift;
        span = l_src - l_dst;
      }
      if (k <= span) {
        for (std::size_t ci = 0; ci < k; ++ci) {
          res.layer[chain_nodes[ci]] = l_src - 1 - ci;
        }
      } else {
        for (std::size_t ci = 0; ci < k; ++ci) {
          res.layer[chain_nodes[ci]] = (l_src >= ci) ? (l_src - ci) : 0;
        }
      }
      for (std::size_t cni : chain_nodes) {
        fb_placed[cni] = true;
      }
    }
  }

  res.max_layer = 0;
  for (std::size_t l : res.layer) {
    res.max_layer = std::max(res.max_layer, l);
  }
  res.num_layers = res.max_layer + 1;

  // Step 2b: Detect high-fanout global peripheral bus nets & shared NetKey
  // dummy chains (excluding feedback chain edges).
  if (emit_route_plans && cfg.enable_layered_channel_routing &&
      cfg.global_net_fanout_threshold > 0) {
    struct NetStats {
      std::size_t src = 0;
      std::size_t src_layer = 0;
      std::size_t max_dst_layer = 0;
      std::unordered_set<std::size_t> dst_nodes;
    };
    std::unordered_map<std::uint64_t, NetStats> net_stats;
    std::vector<std::uint64_t> net_keys_ordered;
    for (const LocalEdge& e : res.cedges) {
      if (e.reversed || e.is_feedback_chain_internal ||
          e.is_feedback_turnaround || res.layer[e.v] <= res.layer[e.u] ||
          nodes[comp_node_indices[e.u]].is_supernode ||
          nodes[comp_node_indices[e.v]].is_supernode ||
          (e.u_dirs & kRight) == 0 || (e.v_dirs & kLeft) == 0) {
        continue;
      }
      auto it = net_stats.find(e.net_key);
      if (it == net_stats.end()) {
        net_keys_ordered.push_back(e.net_key);
        it = net_stats.emplace(e.net_key, NetStats{}).first;
        it->second.src = e.u;
        it->second.src_layer = res.layer[e.u];
        it->second.max_dst_layer = res.layer[e.v];
      } else {
        it->second.max_dst_layer =
            std::max(it->second.max_dst_layer, res.layer[e.v]);
      }
      it->second.dst_nodes.insert(e.v);
    }
    for (std::uint64_t nk : net_keys_ordered) {
      const NetStats& st = net_stats.at(nk);
      if (st.dst_nodes.size() >= cfg.global_net_fanout_threshold &&
          st.max_dst_layer > st.src_layer + 3) {
        res.global_bus_set_map.emplace(nk, 1);
        res.global_bus_order.push_back(nk);
      }
    }
    res.global_bus_net_count = res.global_bus_set_map.size();
  }

  struct SharedNetSpan {
    std::size_t src_node = 0;
    std::size_t src_layer = 0;
    double src_pin_x = 1.0;
    double src_pin_y = 0.5;
    int src_ns_side = 0;
    std::size_t max_dst_layer = 0;
    Id min_edge_id = 0;
    std::vector<std::size_t> direct_edge_indices;
    std::vector<std::size_t> long_edge_indices;
  };
  std::unordered_map<std::uint64_t, SharedNetSpan> shared_nets;
  std::vector<std::uint64_t> shared_net_keys;
  std::size_t comp_dummies = 0;

  if (cfg.enable_shared_net_dummies) {
    for (std::size_t ei = 0; ei < res.cedges.size(); ++ei) {
      const LocalEdge& e = res.cedges[ei];
      if (e.is_feedback_chain_internal || e.is_feedback_turnaround ||
          res.global_bus_set_map.count(e.net_key)) {
        continue;
      }
      if (e.reversed) {
        const std::size_t l0 = res.layer[e.v];
        const std::size_t l1 = res.layer[e.u];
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
        it->second.src_layer = res.layer[e.u];
        it->second.src_pin_x = e.u_pin_x;
        it->second.src_pin_y = e.u_pin_y;
        it->second.src_ns_side = ClassifyNorthSouthSide(e.u_dirs, e.u_pin_y);
        it->second.max_dst_layer = res.layer[e.v];
        it->second.min_edge_id = e.orig_id;
      } else {
        it->second.max_dst_layer =
            std::max(it->second.max_dst_layer, res.layer[e.v]);
        it->second.min_edge_id = std::min(it->second.min_edge_id, e.orig_id);
      }
      if (res.layer[e.v] > res.layer[e.u] + 1) {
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
    for (const LocalEdge& e : res.cedges) {
      if (e.is_feedback_chain_internal || e.is_feedback_turnaround ||
          res.global_bus_set_map.count(e.net_key)) {
        continue;
      }
      const std::size_t a = e.reversed ? e.v : e.u;
      const std::size_t b = e.reversed ? e.u : e.v;
      if (res.layer[b] > res.layer[a] + 1) {
        comp_dummies += (res.layer[b] - res.layer[a] - 1);
      }
    }
  }

  if (used_budget_nodes + comp_dummies > budget_limit) {
    res.skipped_due_to_budget = true;
    return res;
  }
  res.dummy_node_count = comp_dummies;

  std::vector<bool> has_north_pin(cn, false);
  std::vector<bool> has_south_pin(cn, false);
  for (const LocalEdge& e : res.cedges) {
    const int su = ClassifyNorthSouthSide(e.u_dirs, e.u_pin_y);
    if (su < 0) {
      has_north_pin[e.u] = true;
    } else if (su > 0) {
      has_south_pin[e.u] = true;
    }
    const int sv = ClassifyNorthSouthSide(e.v_dirs, e.v_pin_y);
    if (sv < 0) {
      has_north_pin[e.v] = true;
    } else if (sv > 0) {
      has_south_pin[e.v] = true;
    }
  }
  const double ns_port_pad = ComputeNorthSouthClearanceParams(cfg).ns_port_pad;

  res.lnodes.reserve(cn + comp_dummies);
  res.layers.resize(res.num_layers);

  for (std::size_t i = 0; i < cn; ++i) {
    const SubNode& sn = nodes[comp_node_indices[i]];
    LayeredNode ln;
    ln.is_dummy = false;
    ln.local_node_idx = i;
    ln.tie_id = sn.orig_id;
    ln.is_feedback = res.is_feedback_node[i];
    ln.is_feedback_chain = res.is_feedback_chain_node[i];
    ln.has_orig_pos = sn.has_orig_pos;
    ln.orig_center_y = sn.orig_center_y;
    ln.layer = res.layer[i];
    ln.width = sn.width;
    ln.height = sn.height;
    ln.top_ext = sn.label_top_pad + (sn.has_self_loop ? self_loop_pad : 0.0);
    ln.bot_ext = sn.label_bottom_pad;
    if (has_north_pin[i]) {
      ln.top_ext = std::max(ln.top_ext, ns_port_pad);
    }
    if (has_south_pin[i]) {
      ln.bot_ext = std::max(ln.bot_ext, ns_port_pad);
    }
    ln.left_pad = sn.label_left_pad;
    ln.right_pad = sn.label_right_pad;
    ln.occ_h = ln.height + ln.top_ext + ln.bot_ext;
    const std::size_t id = res.lnodes.size();
    res.lnodes.push_back(ln);
    res.layers[ln.layer].push_back(id);
  }

  res.seg_edges.reserve(ce + comp_dummies);
  res.edge_dummy_lnodes.resize(res.cedges.size());

  if (cfg.enable_shared_net_dummies) {
    for (std::uint64_t nk : shared_net_keys) {
      const SharedNetSpan& sp = shared_nets.at(nk);
      for (std::size_t ei : sp.direct_edge_indices) {
        const LocalEdge& e = res.cedges[ei];
        res.seg_edges.push_back({e.u, e.v, e.u_pin_x, e.v_pin_x, e.u_pin_y,
                                 e.v_pin_y,
                                 ClassifyNorthSouthSide(e.u_dirs, e.u_pin_y),
                                 ClassifyNorthSouthSide(e.v_dirs, e.v_pin_y),
                                 false, e.net_key, e.label_width});
      }
      if (sp.long_edge_indices.empty() ||
          sp.max_dst_layer <= sp.src_layer + 1) {
        continue;
      }
      std::vector<std::size_t> chain_dummies;
      chain_dummies.reserve(sp.max_dst_layer - sp.src_layer - 1);
      std::size_t prev_lnode = sp.src_node;
      double prev_pin_x = sp.src_pin_x;
      double prev_pin_y = sp.src_pin_y;
      int prev_ns = sp.src_ns_side;
      for (std::size_t ml = sp.src_layer + 1; ml < sp.max_dst_layer; ++ml) {
        LayeredNode d;
        d.is_dummy = true;
        d.tie_id = sp.min_edge_id;
        d.is_feedback = false;
        d.dummy_net_key = nk;
        d.layer = ml;
        d.occ_h = dummy_h;
        const std::size_t d_id = res.lnodes.size();
        res.lnodes.push_back(d);
        res.layers[ml].push_back(d_id);
        chain_dummies.push_back(d_id);
        res.seg_edges.push_back({prev_lnode, d_id, prev_pin_x, 0.5, prev_pin_y,
                                 0.5, prev_ns, 0, false, nk, 0.0});
        prev_lnode = d_id;
        prev_pin_x = 0.5;
        prev_pin_y = 0.5;
        prev_ns = 0;
      }
      for (std::size_t ei : sp.long_edge_indices) {
        const LocalEdge& e = res.cedges[ei];
        const std::size_t l0 = res.layer[e.u];
        const std::size_t l1 = res.layer[e.v];
        const std::size_t count = l1 - l0 - 1;
        res.edge_dummy_lnodes[ei].assign(chain_dummies.begin(),
                                         chain_dummies.begin() + count);
        const std::size_t last_d = chain_dummies[count - 1];
        res.seg_edges.push_back({last_d, e.v, 0.5, e.v_pin_x, 0.5, e.v_pin_y, 0,
                                 ClassifyNorthSouthSide(e.v_dirs, e.v_pin_y),
                                 false, e.net_key, e.label_width});
      }
    }
    for (std::size_t ei = 0; ei < res.cedges.size(); ++ei) {
      const LocalEdge& e = res.cedges[ei];
      if (!e.reversed || e.is_feedback_turnaround ||
          res.global_bus_set_map.count(e.net_key)) {
        continue;
      }
      if (e.is_feedback_chain_internal) {
        if (res.layer[e.u] == res.layer[e.v] + 1) {
          res.seg_edges.push_back({e.v, e.u, e.v_pin_x, e.u_pin_x, e.v_pin_y,
                                   e.u_pin_y,
                                   ClassifyNorthSouthSide(e.v_dirs, e.v_pin_y),
                                   ClassifyNorthSouthSide(e.u_dirs, e.u_pin_y),
                                   true, e.net_key, e.label_width});
        }
        continue;
      }
      const std::size_t left_node = e.v;
      const std::size_t right_node = e.u;
      const std::size_t l0 = res.layer[left_node];
      const std::size_t l1 = res.layer[right_node];
      if (l1 <= l0 + 1) {
        res.seg_edges.push_back({left_node, right_node, e.v_pin_x, e.u_pin_x,
                                 e.v_pin_y, e.u_pin_y,
                                 ClassifyNorthSouthSide(e.v_dirs, e.v_pin_y),
                                 ClassifyNorthSouthSide(e.u_dirs, e.u_pin_y),
                                 true, e.net_key, e.label_width});
      } else {
        std::size_t prev_lnode = left_node;
        double prev_pin_x = e.v_pin_x;
        double prev_pin_y = e.v_pin_y;
        int prev_ns = ClassifyNorthSouthSide(e.v_dirs, e.v_pin_y);
        for (std::size_t ml = l0 + 1; ml < l1; ++ml) {
          LayeredNode d;
          d.is_dummy = true;
          d.tie_id = e.orig_id;
          d.is_feedback = true;
          d.dummy_net_key = e.net_key;
          d.layer = ml;
          d.occ_h = dummy_h;
          const std::size_t d_id = res.lnodes.size();
          res.lnodes.push_back(d);
          res.layers[ml].push_back(d_id);
          res.seg_edges.push_back({prev_lnode, d_id, prev_pin_x, 0.5,
                                   prev_pin_y, 0.5, prev_ns, 0, true, e.net_key,
                                   0.0});
          prev_lnode = d_id;
          prev_pin_x = 0.5;
          prev_pin_y = 0.5;
          prev_ns = 0;
        }
        res.seg_edges.push_back({prev_lnode, right_node, 0.5, e.u_pin_x, 0.5,
                                 e.u_pin_y, 0,
                                 ClassifyNorthSouthSide(e.u_dirs, e.u_pin_y),
                                 true, e.net_key, e.label_width});
      }
    }
  } else {
    for (std::size_t ei = 0; ei < res.cedges.size(); ++ei) {
      const LocalEdge& e = res.cedges[ei];
      if (e.is_feedback_turnaround || res.global_bus_set_map.count(e.net_key)) {
        continue;
      }
      if (e.is_feedback_chain_internal) {
        if (res.layer[e.u] == res.layer[e.v] + 1) {
          res.seg_edges.push_back({e.v, e.u, e.v_pin_x, e.u_pin_x, e.v_pin_y,
                                   e.u_pin_y,
                                   ClassifyNorthSouthSide(e.v_dirs, e.v_pin_y),
                                   ClassifyNorthSouthSide(e.u_dirs, e.u_pin_y),
                                   true, e.net_key, e.label_width});
        }
        continue;
      }
      const std::size_t left_node = e.reversed ? e.v : e.u;
      const std::size_t right_node = e.reversed ? e.u : e.v;
      const double left_pin_x = e.reversed ? e.v_pin_x : e.u_pin_x;
      const double right_pin_x = e.reversed ? e.u_pin_x : e.v_pin_x;
      const double left_pin_y = e.reversed ? e.v_pin_y : e.u_pin_y;
      const double right_pin_y = e.reversed ? e.u_pin_y : e.v_pin_y;
      const int left_ns =
          ClassifyNorthSouthSide(e.reversed ? e.v_dirs : e.u_dirs, left_pin_y);
      const int right_ns =
          ClassifyNorthSouthSide(e.reversed ? e.u_dirs : e.v_dirs, right_pin_y);
      const std::size_t l0 = res.layer[left_node];
      const std::size_t l1 = res.layer[right_node];
      if (l1 <= l0 + 1) {
        res.seg_edges.push_back({left_node, right_node, left_pin_x, right_pin_x,
                                 left_pin_y, right_pin_y, left_ns, right_ns,
                                 e.reversed, e.net_key, e.label_width});
      } else {
        std::size_t prev_lnode = left_node;
        double prev_pin_x = left_pin_x;
        double prev_pin_y = left_pin_y;
        int prev_ns = left_ns;
        for (std::size_t ml = l0 + 1; ml < l1; ++ml) {
          LayeredNode d;
          d.is_dummy = true;
          d.tie_id = e.orig_id;
          d.is_feedback = e.reversed;
          d.dummy_net_key = e.net_key;
          d.layer = ml;
          d.occ_h = dummy_h;
          const std::size_t d_id = res.lnodes.size();
          res.lnodes.push_back(d);
          res.layers[ml].push_back(d_id);
          if (!e.reversed) {
            res.edge_dummy_lnodes[ei].push_back(d_id);
          }
          res.seg_edges.push_back({prev_lnode, d_id, prev_pin_x, 0.5,
                                   prev_pin_y, 0.5, prev_ns, 0, e.reversed,
                                   e.net_key, 0.0});
          prev_lnode = d_id;
          prev_pin_x = 0.5;
          prev_pin_y = 0.5;
          prev_ns = 0;
        }
        res.seg_edges.push_back({prev_lnode, right_node, 0.5, right_pin_x, 0.5,
                                 right_pin_y, 0, right_ns, e.reversed,
                                 e.net_key, e.label_width});
      }
    }
  }

  return res;
}

}  // namespace layered_detail
}  // namespace localroute
