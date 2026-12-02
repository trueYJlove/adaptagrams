#include "localroute/layered_layout.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "layered_layout_internal.h"

namespace localroute {
namespace {

using layered_detail::ComponentLayeringResult;
using layered_detail::ComponentRoutePlan;
using layered_detail::FlipBlockPinsHorizontal;
using layered_detail::GlobalBusRouteInfo;
using layered_detail::LayerDummySlot;
using layered_detail::LayeredNode;
using layered_detail::LocalEdge;
using layered_detail::RoutedEdgePlan;
using layered_detail::RouteLayeredCorridors;
using layered_detail::RunComponentLayering;
using layered_detail::RunComponentOrderingAndPlacement;
using layered_detail::SegEdge;
using layered_detail::SubEdge;
using layered_detail::SubNode;

struct SubLayoutOutput {
  bool skipped_due_to_budget = false;
  std::vector<Rect> node_rects;
  std::vector<Id> flipped_orig_ids;
  std::vector<Id> unrouted_conn_ids;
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

void FindPinRelPos(const Block& b, Id pin_id, double* x_out, double* y_out,
                   unsigned* dirs_out) {
  for (const Pin& p : b.pins) {
    if (p.id == pin_id) {
      if (x_out) {
        *x_out = ClampVal(p.x, 0.0, 1.0);
      }
      if (y_out) {
        *y_out = ClampVal(p.y, 0.0, 1.0);
      }
      if (dirs_out) {
        *dirs_out = p.dirs;
      }
      return;
    }
  }
  if (x_out) {
    *x_out = 0.5;
  }
  if (y_out) {
    *y_out = 0.5;
  }
  if (dirs_out) {
    *dirs_out = 0;
  }
}

std::uint64_t MakeNetKey(Id src_block, Id src_pin) {
  return (static_cast<std::uint64_t>(src_block) << 32) | src_pin;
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
    const int max_sweeps =
        cn > 2000 ? std::min(4, std::max(1, cfg.max_crossing_sweeps))
                  : std::max(1, cfg.max_crossing_sweeps);

    ComponentLayeringResult layered = RunComponentLayering(
        nodes, edges, comp.node_indices, comp.edge_indices, cfg,
        used_budget_nodes, budget_limit, emit_route_plans);
    if (layered.skipped_due_to_budget) {
      out.skipped_due_to_budget = true;
      return out;
    }
    used_budget_nodes += layered.dummy_node_count;
    out.dummy_node_count += layered.dummy_node_count;
    out.feedback_edges_reversed += layered.feedback_edges_reversed;
    out.global_bus_net_count += layered.global_bus_net_count;
    out.layer_count = std::max(out.layer_count, layered.num_layers);

    for (std::size_t fl : layered.flipped_local_indices) {
      out.flipped_orig_ids.push_back(nodes[comp.node_indices[fl]].orig_id);
    }

    RunComponentOrderingAndPlacement(cfg, cn, max_sweeps, row_gap, &layered,
                                     &out.crossings_before,
                                     &out.crossings_after);

    const std::size_t num_layers = layered.num_layers;
    auto& lnodes = layered.lnodes;
    const auto& layers = layered.layers;
    const auto& seg_edges = layered.seg_edges;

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

    std::vector<std::vector<std::size_t>> corridor_segs(
        num_layers > 0 ? num_layers - 1 : 0);
    for (std::size_t si = 0; si < seg_edges.size(); ++si) {
      const std::size_t ll = lnodes[seg_edges[si].left_lnode].layer;
      if (ll < corridor_segs.size()) {
        corridor_segs[ll].push_back(si);
      }
    }

    std::vector<double> col_x(num_layers, 0.0);
    for (std::size_t l = 0; l + 1 < num_layers; ++l) {
      std::unordered_map<std::uint64_t, std::pair<double, double>> net_spans;
      double max_label_w = 0.0;
      for (std::size_t si : corridor_segs[l]) {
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
      col_x[l + 1] = SnapValue(col_x[l] + col_w[l] + gap, cfg.grid_snap);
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
    if (!layered.global_bus_order.empty()) {
      gbus_infos.reserve(layered.global_bus_order.size());
      for (std::size_t gi = 0; gi < layered.global_bus_order.size(); ++gi) {
        GlobalBusRouteInfo info;
        info.net_key = layered.global_bus_order[gi];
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

    const double dx = SnapValue(-comp_l, cfg.grid_snap);
    const double dy = SnapValue(cursor_y - comp_t, cfg.grid_snap);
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

      cplan.edges.reserve(layered.cedges.size());
      for (std::size_t ei = 0; ei < layered.cedges.size(); ++ei) {
        const LocalEdge& e = layered.cedges[ei];
        if (e.is_feedback_turnaround) {
          out.unrouted_conn_ids.push_back(e.orig_id);
          continue;  // Clockwise U-turns go to fallback AutoRouteConnectors.
        }
        if (e.is_feedback_chain_internal) {
          if (layered.layer[e.u] == layered.layer[e.v] + 1) {
            RoutedEdgePlan ep;
            ep.conn_id = e.orig_id;
            ep.src_block = nodes[comp.node_indices[e.u]].orig_id;
            ep.src_pin = e.src_pin_id;
            ep.dst_block = nodes[comp.node_indices[e.v]].orig_id;
            ep.dst_pin = e.dst_pin_id;
            ep.net_key = e.net_key;
            ep.src_layer = layered.layer[e.u];
            ep.dst_layer = layered.layer[e.v];
            ep.is_reverse_corridor = true;
            cplan.edges.push_back(std::move(ep));
          } else {
            out.unrouted_conn_ids.push_back(e.orig_id);
          }
          continue;
        }
        if (e.reversed) {
          out.unrouted_conn_ids.push_back(e.orig_id);
          continue;
        }
        RoutedEdgePlan ep;
        ep.conn_id = e.orig_id;
        ep.src_block = nodes[comp.node_indices[e.u]].orig_id;
        ep.src_pin = e.src_pin_id;
        ep.dst_block = nodes[comp.node_indices[e.v]].orig_id;
        ep.dst_pin = e.dst_pin_id;
        ep.net_key = e.net_key;
        ep.src_layer = layered.layer[e.u];
        ep.dst_layer = layered.layer[e.v];
        const auto git = gbus_by_net.find(e.net_key);
        if (git != gbus_by_net.end() && ep.dst_layer > ep.src_layer &&
            (e.u_dirs & kRight) != 0 && (e.v_dirs & kLeft) != 0) {
          ep.is_global_bus = true;
          git->second->src_block = ep.src_block;
          git->second->src_pin = ep.src_pin;
          git->second->src_layer = ep.src_layer;
          git->second->edge_ids.push_back(ep.conn_id);
        } else {
          for (std::size_t dlid : layered.edge_dummy_lnodes[ei]) {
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

    accumulate_bbox(comp_l + dx, comp_t + dy, comp_r + dx, comp_b + dy);
    cursor_y = SnapValue(comp_b + dy + comp_gap, cfg.grid_snap);
  }

  // Pack isolated nodes neatly in rows at the bottom.
  if (!isolated_nodes.empty()) {
    const std::size_t k = isolated_nodes.size();
    const std::size_t cols = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::ceil(std::sqrt(static_cast<double>(k)))));
    double row_x = 0.0;
    double row_y = cursor_y;
    double row_max_h = 0.0;
    for (std::size_t idx = 0; idx < k; ++idx) {
      if (idx > 0 && idx % cols == 0) {
        row_x = 0.0;
        row_y = SnapValue(row_y + row_max_h + row_gap, cfg.grid_snap);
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
    double src_pin_x = 1.0;
    double dst_pin_x = 0.0;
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
    double sx = 1.0;
    double sy = 0.5;
    double dx_pin = 0.0;
    double dy_pin = 0.5;
    unsigned sdirs = 0;
    unsigned ddirs = 0;
    FindPinRelPos(blocks.at(c.src), c.sp, &sx, &sy, &sdirs);
    FindPinRelPos(blocks.at(c.dst), c.dp, &dx_pin, &dy_pin, &ddirs);
    const EdgeLayoutHint eh = get_edge_hint(cid);
    clean_conns.push_back({cid, c.src, c.dst, c.sp, c.dp, sx, dx_pin, sy,
                           dy_pin, sdirs, ddirs, MakeNetKey(c.src, c.sp),
                           eh.label_width, eh.label_height});
  }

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
  std::vector<Id> flipped_ids;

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
                            cc.src_pin_x, cc.dst_pin_x, cc.src_pin_y,
                            cc.dst_pin_y, cc.src_dirs, cc.dst_dirs, cc.net_key,
                            cc.label_width, cc.label_height});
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
      flipped_ids.insert(flipped_ids.end(), sub_out.flipped_orig_ids.begin(),
                         sub_out.flipped_orig_ids.end());
      non_layered_conns.insert(non_layered_conns.end(),
                               sub_out.unrouted_conn_ids.begin(),
                               sub_out.unrouted_conn_ids.end());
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
      top_edges.push_back({cc.id, u, v, cc.sp, cc.dp, cc.src_pin_x,
                           cc.dst_pin_x, sy, dy, cc.src_dirs, cc.dst_dirs,
                           cc.net_key, cc.label_width, cc.label_height});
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
    flipped_ids.insert(flipped_ids.end(), top_out.flipped_orig_ids.begin(),
                       top_out.flipped_orig_ids.end());
    non_layered_conns.insert(non_layered_conns.end(),
                             top_out.unrouted_conn_ids.begin(),
                             top_out.unrouted_conn_ids.end());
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
                        cc.sp, cc.dp, cc.src_pin_x, cc.dst_pin_x, cc.src_pin_y,
                        cc.dst_pin_y, cc.src_dirs, cc.dst_dirs, cc.net_key,
                        cc.label_width, cc.label_height});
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
    flipped_ids = std::move(sub_out.flipped_orig_ids);
    non_layered_conns.insert(non_layered_conns.end(),
                             sub_out.unrouted_conn_ids.begin(),
                             sub_out.unrouted_conn_ids.end());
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

  // Grid snap column X; snap individual block Y only when BK port-straightening
  // is disabled so heterogeneous-height port alignments stay exact to < 1e-6.
  if (cfg.grid_snap > 0.0) {
    const bool preserve_exact_y =
        cfg.enable_port_aware_bk && cfg.align_ports_straight;
    for (auto& kv : placed_blocks) {
      const double w = kv.second.r - kv.second.l;
      const double h = kv.second.b - kv.second.t;
      const double nl = SnapValue(kv.second.l, cfg.grid_snap);
      const double nt =
          preserve_exact_y ? kv.second.t : SnapValue(kv.second.t, cfg.grid_snap);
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

  const std::unordered_map<Id, Block>* routing_blocks = &blocks;
  std::unordered_map<Id, Block> updated_blocks_copy;
  if (!flipped_ids.empty()) {
    std::sort(flipped_ids.begin(), flipped_ids.end());
    flipped_ids.erase(std::unique(flipped_ids.begin(), flipped_ids.end()),
                      flipped_ids.end());
    updated_blocks_copy = blocks;
    for (Id fid : flipped_ids) {
      auto bit = updated_blocks_copy.find(fid);
      if (bit == updated_blocks_copy.end()) {
        continue;
      }
      bit->second.pins = FlipBlockPinsHorizontal(bit->second.pins);
      result.block_flipped_states.emplace_back(fid, true);
      result.block_updated_pins.emplace_back(fid, bit->second.pins);
    }
    routing_blocks = &updated_blocks_copy;
  }

  RouteLayeredCorridors(*routing_blocks, final_rect_map, hints, all_route_plans,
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
