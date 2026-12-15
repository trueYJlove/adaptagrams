// Top-level orchestrator for the L0 layered auto-arrange engine: component
// decomposition, RTL mirroring, hierarchical areas, and quality gating.
// See docs/guide/08_layered_auto_arrange.md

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

#include "geometry_utils.h"
#include "layered_layout_internal.h"
#include "layout_common_internal.h"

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

SubNode MakeBlockSubNode(Id bid, double width, double height,
                         const BlockLayoutHint& h, bool has_self_loop) {
  SubNode sn;
  sn.orig_id = bid;
  sn.width = width;
  sn.height = height;
  sn.pin_to_left_boundary = h.pin_to_left_boundary;
  sn.pin_to_right_boundary = h.pin_to_right_boundary;
  sn.is_flipped = h.is_flipped;
  sn.has_self_loop = has_self_loop;
  sn.is_state_or_delay = h.is_state_or_delay;
  sn.allow_auto_flip = h.allow_auto_flip;
  sn.is_supernode = false;
  sn.has_orig_pos = h.has_orig_pos;
  sn.orig_center_y = h.orig_center_y;
  sn.label_top_pad = h.label_top_pad;
  sn.label_bottom_pad = h.label_bottom_pad;
  sn.label_left_pad = h.label_left_pad;
  sn.label_right_pad = h.label_right_pad;
  return sn;
}

SubNode MakeAreaSubNode(Id aid, double rel_w, double rel_h, bool has_orig_pos,
                        double orig_center_y) {
  SubNode sn;
  sn.orig_id = aid;
  sn.width = rel_w;
  sn.height = rel_h;
  sn.allow_auto_flip = false;
  sn.is_supernode = true;
  sn.has_orig_pos = has_orig_pos;
  sn.orig_center_y = orig_center_y;
  return sn;
}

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
                               bool refine_short_jogs) {
  SubLayoutOutput out;
  const std::size_t n = nodes.size();
  if (n > budget_limit) {
    out.skipped_due_to_budget = true;
    return out;
  }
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
  const double end_clear = std::max(0.0, cfg.corridor_end_clearance) +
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

  struct BuiltComponent {
    std::vector<std::pair<std::size_t, Rect>> local_rects;
    double width = 0.0;
    double height = 0.0;
    ComponentRoutePlan plan;
  };
  std::vector<BuiltComponent> built_comps;
  built_comps.reserve(multi_comps.size());

  for (const Component& comp : multi_comps) {
    const std::size_t cn = comp.node_indices.size();
    const int max_sweeps =
        cn > 2000 ? std::min(4, std::max(1, cfg.max_crossing_sweeps))
                  : std::max(1, cfg.max_crossing_sweeps);

    ComponentLayeringResult layered =
        RunComponentLayering(nodes, edges, comp.node_indices, comp.edge_indices,
                             cfg, used_budget_nodes, budget_limit);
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

    RunComponentOrderingAndPlacement(
        cfg, cn, max_sweeps, row_gap, refine_short_jogs, &layered,
        &out.crossings_before, &out.crossings_after);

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
        const double uy = ln_u.is_dummy
                              ? (ln_u.occ_t + ln_u.occ_h * 0.5)
                              : (ln_u.y + se.left_pin_y * ln_u.height);
        const double vy = ln_v.is_dummy
                              ? (ln_v.occ_t + ln_v.occ_h * 0.5)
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
      const double clear_needed = 2.0 * end_clear + track_space + max_label_w;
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
      col_x[l + 1] = SnapVal(col_x[l] + col_w[l] + gap, cfg.grid_snap);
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
        if (gi % 2 == 0) {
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

    const double norm_dx = -comp_l;
    const double norm_dy = -comp_t;
    BuiltComponent bc;
    bc.width = std::max(0.0, comp_r - comp_l);
    bc.height = std::max(0.0, comp_b - comp_t);
    bc.local_rects.reserve(cn);
    for (std::size_t i = 0; i < cn; ++i) {
      const LayeredNode& ln = lnodes[i];
      const std::size_t sub_idx = comp.node_indices[ln.local_node_idx];
      const double l = ln.x + norm_dx;
      const double t = ln.y + norm_dy;
      bc.local_rects.emplace_back(sub_idx,
                                  Rect{l, t, l + ln.width, t + ln.height});
    }

    // Capture the route plan before packing the connected components.
    {
      ComponentRoutePlan& cplan = bc.plan;
      cplan.layer_real_blocks.resize(num_layers);
      cplan.layer_supernode_areas.resize(num_layers);
      for (std::size_t l = 0; l < num_layers; ++l) {
        for (std::size_t lid : layers[l]) {
          const LayeredNode& ln = lnodes[lid];
          if (!ln.is_dummy) {
            const SubNode& sn = nodes[comp.node_indices[ln.local_node_idx]];
            if (sn.is_supernode) {
              cplan.layer_supernode_areas[l].push_back(sn.orig_id);
            } else {
              cplan.layer_real_blocks[l].push_back(sn.orig_id);
            }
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
          slot.layer = ln.layer;
          slot.y_rel = ln.occ_t + ln.occ_h * 0.5 + norm_dy;
          slot.height = ln.occ_h;
          dummy_slot_by_lnode.emplace(lid, cplan.dummies.size());
          cplan.dummies.push_back(slot);
        }
      }

      cplan.global_buses = std::move(gbus_infos);
      for (GlobalBusRouteInfo& gb : cplan.global_buses) {
        gb.bus_y_rel += norm_dy;
      }

      cplan.edges.reserve(layered.cedges.size());
      for (std::size_t ei = 0; ei < layered.cedges.size(); ++ei) {
        const LocalEdge& e = layered.cedges[ei];
        if (nodes[comp.node_indices[e.u]].is_supernode ||
            nodes[comp.node_indices[e.v]].is_supernode) {
          out.unrouted_conn_ids.push_back(e.orig_id);
          continue;
        }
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
        if (layered.global_bus_set_map.count(e.net_key) &&
            ep.dst_layer > ep.src_layer && (e.u_dirs & kRight) != 0 &&
            (e.v_dirs & kLeft) != 0) {
          ep.is_global_bus = true;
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
    }

    built_comps.push_back(std::move(bc));
  }

  if (!built_comps.empty()) {
    bool use_2d_pack =
        (built_comps.size() > 2) && (cfg.target_component_aspect_ratio > 0.0);
    double max_comp_w = 0.0;
    double total_stack_h = 0.0;
    double total_cell_area = 0.0;
    for (std::size_t bi = 0; bi < built_comps.size(); ++bi) {
      const BuiltComponent& bc = built_comps[bi];
      max_comp_w = std::max(max_comp_w, bc.width);
      total_stack_h += bc.height + (bi > 0 ? comp_gap : 0.0);
      total_cell_area += (bc.width + comp_gap) * (bc.height + comp_gap);
    }
    if (use_2d_pack &&
        total_stack_h <= max_comp_w / cfg.target_component_aspect_ratio) {
      use_2d_pack = false;
    }

    const double target_row_w =
        use_2d_pack
            ? std::max(max_comp_w, std::sqrt(total_cell_area *
                                             cfg.target_component_aspect_ratio))
            : 0.0;

    double row_x = 0.0;
    double row_h = 0.0;
    for (BuiltComponent& bc : built_comps) {
      if (use_2d_pack && row_x > 0.0 &&
          row_x + bc.width > target_row_w * 1.12) {
        row_x = 0.0;
        cursor_y = SnapVal(cursor_y + row_h + comp_gap, cfg.grid_snap);
        row_h = 0.0;
      }
      const double dx = use_2d_pack ? SnapVal(row_x, cfg.grid_snap) : 0.0;
      const double dy = SnapVal(cursor_y, cfg.grid_snap);
      for (const auto& lr : bc.local_rects) {
        out.node_rects[lr.first] = {lr.second.l + dx, lr.second.t + dy,
                                    lr.second.r + dx, lr.second.b + dy};
      }
      for (LayerDummySlot& slot : bc.plan.dummies) {
        slot.y_rel += dy;
      }
      for (GlobalBusRouteInfo& gb : bc.plan.global_buses) {
        gb.bus_y_rel += dy;
      }
      out.comp_plans.push_back(std::move(bc.plan));
      accumulate_bbox(dx, dy, dx + bc.width, dy + bc.height);
      if (use_2d_pack) {
        row_x = dx + bc.width + comp_gap;
        row_h = std::max(row_h, bc.height);
      } else {
        cursor_y = SnapVal(dy + bc.height + comp_gap, cfg.grid_snap);
      }
    }
    if (use_2d_pack && row_h > 0.0) {
      cursor_y = SnapVal(cursor_y + row_h + comp_gap, cfg.grid_snap);
    }
  }

  // Pack isolated nodes neatly in rows at the bottom.
  if (!isolated_nodes.empty()) {
    const std::size_t k = isolated_nodes.size();
    const std::size_t cols = std::max<std::size_t>(
        1,
        static_cast<std::size_t>(std::ceil(std::sqrt(static_cast<double>(k)))));
    double row_x = 0.0;
    double row_y = cursor_y;
    double row_max_h = 0.0;
    for (std::size_t idx = 0; idx < k; ++idx) {
      if (idx > 0 && idx % cols == 0) {
        row_x = 0.0;
        row_y = SnapVal(row_y + row_max_h + row_gap, cfg.grid_snap);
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

// One budget for the entire request, not one per component or Area. Each
// block and Area proxy occurs in exactly one of the bottom-up subgraphs.
class LayoutPass {
 public:
  LayoutPass(const LayoutConfig& cfg, bool refine_short_jogs)
      : cfg_(cfg),
        remaining_(cfg.max_total_nodes_budget),
        refine_short_jogs_(refine_short_jogs) {}

  SubLayoutOutput Run(const std::vector<SubNode>& nodes,
                      const std::vector<SubEdge>& edges) {
    SubLayoutOutput out =
        LayoutSubgraph(nodes, edges, cfg_, remaining_, refine_short_jogs_);
    if (!out.skipped_due_to_budget) {
      remaining_ -= nodes.size() + out.dummy_node_count;
    }
    return out;
  }

 private:
  const LayoutConfig& cfg_;
  std::size_t remaining_;
  const bool refine_short_jogs_;
};

void MergeSubgraphStats(const SubLayoutOutput& sub, LayoutResult* result,
                        std::vector<Id>* flipped, std::vector<Id>* unrouted) {
  flipped->insert(flipped->end(), sub.flipped_orig_ids.begin(),
                  sub.flipped_orig_ids.end());
  unrouted->insert(unrouted->end(), sub.unrouted_conn_ids.begin(),
                   sub.unrouted_conn_ids.end());
  result->feedback_edges_reversed += sub.feedback_edges_reversed;
  result->crossings_before += sub.crossings_before;
  result->crossings_after += sub.crossings_after;
  result->dummy_node_count += sub.dummy_node_count;
  result->global_bus_net_count += sub.global_bus_net_count;
  result->layer_count = std::max(result->layer_count, sub.layer_count);
}

LayoutResult BudgetExceeded(std::chrono::steady_clock::time_point start) {
  // Never expose partial results from an earlier component or Area.
  LayoutResult skipped;
  skipped.skipped_due_to_budget = true;
  skipped.elapsed_ms = std::chrono::duration<double, std::milli>(
                           std::chrono::steady_clock::now() - start)
                           .count();
  return skipped;
}

std::size_t CountOverlappingBlockPairsSweep(
    const std::vector<std::pair<Id, Rect>>& rects) {
  if (rects.size() < 2) {
    return 0;
  }
  std::vector<std::size_t> idx(rects.size());
  for (std::size_t i = 0; i < rects.size(); ++i) {
    idx[i] = i;
  }
  std::sort(idx.begin(), idx.end(), [&](std::size_t a, std::size_t b) {
    if (rects[a].second.l != rects[b].second.l) {
      return rects[a].second.l < rects[b].second.l;
    }
    return rects[a].second.t < rects[b].second.t;
  });
  std::size_t overlaps = 0;
  for (std::size_t i = 0; i < idx.size(); ++i) {
    const Rect& ra = rects[idx[i]].second;
    for (std::size_t j = i + 1; j < idx.size(); ++j) {
      const Rect& rb = rects[idx[j]].second;
      if (rb.l >= ra.r) {
        break;
      }
      if (ra.Intersects(rb)) {
        ++overlaps;
      }
    }
  }
  return overlaps;
}

bool SegmentsProperlyCross2D(Point a, Point b, Point c, Point d) {
  auto orient = [](Point p, Point q, Point r) -> double {
    return (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
  };
  const double o1 = orient(a, b, c);
  const double o2 = orient(a, b, d);
  const double o3 = orient(c, d, a);
  const double o4 = orient(c, d, b);
  return ((o1 > 1e-6 && o2 < -1e-6) || (o1 < -1e-6 && o2 > 1e-6)) &&
         ((o3 > 1e-6 && o4 < -1e-6) || (o3 < -1e-6 && o4 > 1e-6));
}

LayoutResult ComputeLayeredLayoutRtl(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::unordered_map<Id, Id>& area_parent_map) {
  auto norm_zero = [](double v) -> double { return (v == 0.0) ? 0.0 : v; };
  auto mirror_rect = [&](const Rect& r) -> Rect {
    if (!std::isfinite(r.l) || !std::isfinite(r.r)) {
      return r;
    }
    return Rect{norm_zero(-r.r), r.t, norm_zero(-r.l), r.b};
  };

  std::unordered_map<Id, Block> m_blocks;
  std::unordered_map<Id, BlockLayoutHint> m_hints;
  std::unordered_map<Id, bool> want_flip_for_rtl;
  std::unordered_map<Id, BlockLayoutHint> orig_hints;
  m_blocks.reserve(blocks.size());
  m_hints.reserve(blocks.size());
  want_flip_for_rtl.reserve(blocks.size());
  orig_hints.reserve(blocks.size());

  for (const auto& entry : blocks) {
    const Id id = entry.first;
    const Block& b = entry.second;
    const auto hit = hints.find(id);
    const BlockLayoutHint h =
        (hit != hints.end()) ? hit->second : BlockLayoutHint{};
    orig_hints.emplace(id, h);

    const int norm_qt = NormalizeQuarterTurns(h.quarter_turns);
    const bool can_rtl_flip = !h.locked && h.allow_auto_flip &&
                              !h.is_physical && !h.pin_to_left_boundary &&
                              !h.pin_to_right_boundary && (norm_qt == 0);
    const bool want_flip = can_rtl_flip && !h.is_flipped;
    want_flip_for_rtl.emplace(id, want_flip);

    Block mb = b;
    mb.rect = mirror_rect(b.rect);
    if (!want_flip) {
      mb.pins = FlipBlockPinsHorizontal(b.pins);
    }

    BlockLayoutHint mh = h;
    mh.is_flipped = false;
    mh.allow_auto_flip = can_rtl_flip;
    std::swap(mh.label_left_pad, mh.label_right_pad);
    std::swap(mh.pin_to_left_boundary, mh.pin_to_right_boundary);

    m_blocks.emplace(id, std::move(mb));
    m_hints.emplace(id, std::move(mh));
  }

  LayoutConfig m_cfg = cfg;
  m_cfg.flow_right_to_left = false;
  LayoutResult res = ComputeLayeredLayout(m_blocks, conns, m_hints, m_cfg,
                                          edge_hints, area_parent_map);
  if (res.skipped_due_to_budget || res.skipped_by_quality_gate) {
    return res;
  }

  for (auto& kv : res.block_rects) {
    kv.second = mirror_rect(kv.second);
  }
  for (auto& akv : res.area_rects) {
    akv.second = mirror_rect(akv.second);
  }
  for (auto& rkv : res.layered_routes) {
    for (Point& pt : rkv.second) {
      if (std::isfinite(pt.x)) {
        pt.x = norm_zero(-pt.x);
      }
    }
  }

  std::unordered_set<Id> inner_flipped;
  inner_flipped.reserve(res.block_flipped_states.size());
  for (const auto& fs : res.block_flipped_states) {
    if (fs.second) {
      inner_flipped.insert(fs.first);
    }
  }
  res.block_flipped_states.clear();
  res.block_updated_pins.clear();

  std::vector<Id> sorted_ids;
  sorted_ids.reserve(blocks.size());
  for (const auto& entry : blocks) {
    sorted_ids.push_back(entry.first);
  }
  std::sort(sorted_ids.begin(), sorted_ids.end());

  for (Id id : sorted_ids) {
    const bool want_f = want_flip_for_rtl.at(id);
    const bool inner_f = inner_flipped.count(id) > 0;
    if (want_f != inner_f) {
      const BlockLayoutHint& oh = orig_hints.at(id);
      res.block_flipped_states.emplace_back(id, !oh.is_flipped);
      res.block_updated_pins.emplace_back(
          id, FlipBlockPinsHorizontal(blocks.at(id).pins));
    }
  }
  return res;
}

struct PreSeg {
  Id src;
  Id dst;
  Point a;
  Point b;
};

std::size_t CountChordCrossings(const std::vector<PreSeg>& segs) {
  std::size_t count = 0;
  for (std::size_t i = 0; i < segs.size(); ++i) {
    const auto& u = segs[i];
    for (std::size_t j = i + 1; j < segs.size(); ++j) {
      const auto& v = segs[j];
      if (u.src == v.src || u.src == v.dst || u.dst == v.src ||
          u.dst == v.dst) {
        continue;
      }
      if (SegmentsProperlyCross2D(u.a, u.b, v.a, v.b)) ++count;
    }
  }
  return count;
}

bool RejectIfInsufficientGain(bool count_crossings, LayoutResult* result) {
  const auto score = [count_crossings](const LayoutQualityMetrics& m) {
    const double crossings =
        count_crossings ? static_cast<double>(m.estimated_crossings) : 0.0;
    return crossings * 200.0 + static_cast<double>(m.estimated_bends) * 30.0 +
           m.total_wire_length * 0.1;
  };
  const auto& before = result->quality_before;
  const auto& after = result->quality_after;
  const bool added_overlap =
      after.overlapping_block_pairs > before.overlapping_block_pairs;
  const bool too_little_gain = before.overlapping_block_pairs == 0 &&
                               score(after) >= score(before) * 0.95;
  if (!added_overlap && !too_little_gain) return false;
  result->skipped_by_quality_gate = true;
  result->block_rects.clear();
  result->area_rects.clear();
  result->layered_routes.clear();
  result->fallback_route_conns.clear();
  result->block_flipped_states.clear();
  result->block_updated_pins.clear();
  result->block_quarter_turns.clear();
  result->route_methods.clear();
  return true;
}

bool EvaluatePostLayoutQualityAndGate(
    const std::unordered_set<Id>& clean_conn_set,
    const std::unordered_map<Id, Conn>& conns,
    const std::vector<std::pair<Id, Rect>>& placed_blocks,
    const std::vector<Rect>& locked_rects,
    const std::unordered_map<Id, Rect>& final_rect_map, const LayoutConfig& cfg,
    bool has_before_crossings, std::chrono::steady_clock::time_point t_start,
    LayoutResult* result_ptr) {
  LayoutResult& result = *result_ptr;
  result.quality_after.overlapping_block_pairs =
      CountOverlappingBlockPairsSweep(placed_blocks);
  for (const auto& mkv : placed_blocks) {
    for (const Rect& lr : locked_rects) {
      if (mkv.second.Intersects(lr)) {
        ++result.quality_after.overlapping_block_pairs;
      }
    }
  }
  result.quality_after.estimated_crossings = result.crossings_after;
  for (const auto& rkv : result.layered_routes) {
    if (!clean_conn_set.count(rkv.first)) {
      continue;
    }
    const auto& pts = rkv.second;
    if (pts.size() > 2) {
      result.quality_after.estimated_bends += (pts.size() - 2);
    }
    for (std::size_t pi = 1; pi < pts.size(); ++pi) {
      result.quality_after.total_wire_length +=
          std::abs(pts[pi].x - pts[pi - 1].x) +
          std::abs(pts[pi].y - pts[pi - 1].y);
    }
  }
  for (Id fcid : result.fallback_route_conns) {
    if (!clean_conn_set.count(fcid)) {
      continue;
    }
    const auto cit = conns.find(fcid);
    if (cit == conns.end()) {
      continue;
    }
    const auto rit_s = final_rect_map.find(cit->second.src);
    const auto rit_d = final_rect_map.find(cit->second.dst);
    if (rit_s == final_rect_map.end() || rit_d == final_rect_map.end()) {
      continue;
    }
    const Rect& sr = rit_s->second;
    const Rect& dr = rit_d->second;
    result.quality_after.estimated_bends += 2;
    result.quality_after.total_wire_length +=
        std::abs((sr.l + sr.r) * 0.5 - (dr.l + dr.r) * 0.5) +
        std::abs((sr.t + sr.b) * 0.5 - (dr.t + dr.b) * 0.5);
  }

  if (!cfg.enable_quality_gate ||
      !RejectIfInsufficientGain(has_before_crossings, &result)) {
    return false;
  }
  result.elapsed_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t_start)
                          .count();
  return true;
}

}  // namespace

void layout_detail::GatePhysicalPlacement(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, Block>& placed_blocks,
    const std::unordered_map<Id, Rect>& placed_rects, LayoutResult* result) {
  if (result->block_rects.empty()) return;
  std::vector<Id> ids;
  ids.reserve(conns.size());
  for (const auto& kv : conns) ids.push_back(kv.first);
  std::sort(ids.begin(), ids.end());
  const bool count_crossings = ids.size() <= 400;

  // Use the same pin-to-pin estimates on both sides. An electrical net has
  // no preferred left-to-right direction, and a fallback has no polyline yet.
  const auto measure = [&](bool placed) {
    LayoutQualityMetrics metrics;
    const auto& model = placed ? placed_blocks : blocks;
    std::vector<std::pair<Id, Rect>> movable;
    std::vector<Rect> locked;
    const auto rect = [&](Id id) {
      return placed ? placed_rects.at(id) : blocks.at(id).rect;
    };
    for (const auto& kv : blocks) {
      const auto it = hints.find(kv.first);
      if (it != hints.end() && it->second.locked) {
        locked.push_back(kv.second.rect);
      } else {
        movable.emplace_back(kv.first, rect(kv.first));
      }
    }
    metrics.overlapping_block_pairs = CountOverlappingBlockPairsSweep(movable);
    for (const auto& kv : movable) {
      for (const auto& r : locked) {
        if (kv.second.Intersects(r)) ++metrics.overlapping_block_pairs;
      }
    }
    std::vector<PreSeg> segments;
    for (Id id : ids) {
      const auto& c = conns.at(id);
      if (c.src == c.dst || !model.count(c.src) || !model.count(c.dst)) {
        continue;
      }
      const auto* sp = FindPinPtr(model.at(c.src), c.sp);
      const auto* dp = FindPinPtr(model.at(c.dst), c.dp);
      if (!sp || !dp) continue;
      const Point a = PinPosition(rect(c.src), *sp);
      const Point b = PinPosition(rect(c.dst), *dp);
      const double dx = std::abs(a.x - b.x);
      const double dy = std::abs(a.y - b.y);
      metrics.total_wire_length += dx + dy;
      if (dx > 0.5 && dy > 0.5) metrics.estimated_bends += 2;
      if (count_crossings) segments.push_back({c.src, c.dst, a, b});
    }
    metrics.estimated_crossings = CountChordCrossings(segments);
    return metrics;
  };
  result->quality_before = measure(false);
  result->quality_after = measure(true);
  RejectIfInsufficientGain(count_crossings, result);
}

// Entrypoint for L0 pure-signal layered layout. Handles RTL mirroring,
// hierarchical area recursion, component shelf packing, and quality gating.
LayoutResult ComputeLayeredLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::unordered_map<Id, Id>& area_parent_map) {
  if (cfg.flow_right_to_left) {
    return ComputeLayeredLayoutRtl(blocks, conns, hints, cfg, edge_hints,
                                   area_parent_map);
  }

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
  auto effective_size = [&](const Block& blk, const BlockLayoutHint& h) {
    double bw = blk.rect.r - blk.rect.l;
    double bh = blk.rect.b - blk.rect.t;
    if (cfg.resize_to_fit_content && h.min_content_width > 0.0) {
      bw = std::max(bw, h.min_content_width);
    }
    bw = std::max(5.0, bw);
    bh = std::max(5.0, bh);
    return std::make_pair(bw, bh);
  };

  std::vector<Id> movable_ids;
  std::vector<Rect> locked_rects;
  std::unordered_set<Id> movable_set;
  std::vector<std::pair<Id, Rect>> orig_movable_rects;
  movable_ids.reserve(all_ids.size());
  movable_set.reserve(all_ids.size());
  orig_movable_rects.reserve(all_ids.size());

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
    orig_movable_rects.emplace_back(id, r);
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

  if (movable_ids.size() > cfg.max_total_nodes_budget) {
    return BudgetExceeded(t_start);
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
                           eh.label_width});
  }

  // Build baseline quality metrics before arranging.
  const bool has_before_crossings = (clean_conns.size() <= 400);
  {
    result.quality_before.overlapping_block_pairs =
        CountOverlappingBlockPairsSweep(orig_movable_rects);
    for (const auto& mkv : orig_movable_rects) {
      for (const Rect& lr : locked_rects) {
        if (mkv.second.Intersects(lr)) {
          ++result.quality_before.overlapping_block_pairs;
        }
      }
    }
    std::vector<PreSeg> pre_segs;
    if (has_before_crossings) {
      pre_segs.reserve(clean_conns.size());
    }
    for (const CleanConn& cc : clean_conns) {
      const Block& sb = blocks.at(cc.src);
      const Block& db = blocks.at(cc.dst);
      Point a{(sb.rect.l + sb.rect.r) * 0.5,
              sb.rect.t + cc.src_pin_y * (sb.rect.b - sb.rect.t)};
      for (const Pin& p : sb.pins) {
        if (p.id == cc.sp) {
          a = PinPosition(sb.rect, p);
          break;
        }
      }
      Point b{(db.rect.l + db.rect.r) * 0.5,
              db.rect.t + cc.dst_pin_y * (db.rect.b - db.rect.t)};
      for (const Pin& p : db.pins) {
        if (p.id == cc.dp) {
          b = PinPosition(db.rect, p);
          break;
        }
      }
      result.quality_before.total_wire_length +=
          std::abs(a.x - b.x) + std::abs(a.y - b.y);
      if (b.x < a.x - 0.5) {
        result.quality_before.estimated_bends += 2;
      } else if (std::abs(a.y - b.y) > 0.5 && std::abs(a.x - b.x) > 0.5) {
        result.quality_before.estimated_bends += 2;
      }
      if (has_before_crossings) {
        pre_segs.push_back({cc.src, cc.dst, a, b});
      }
    }
    result.quality_before.estimated_crossings = CountChordCrossings(pre_segs);
  }

  // Gather Area ownership + finite-depth nested Area forest (max depth <= 3).
  std::unordered_map<Id, std::vector<Id>> area_direct_members;
  std::unordered_map<Id, Id> eff_area_parent = area_parent_map;
  std::unordered_set<Id> active_area_set;
  const int max_nesting_depth = std::clamp(cfg.max_area_nesting_depth, 1, 3);

  if (cfg.respect_areas) {
    for (Id id : movable_ids) {
      const BlockLayoutHint h = get_hint(id);
      if (h.area_id != 0) {
        area_direct_members[h.area_id].push_back(id);
        active_area_set.insert(h.area_id);
        if (h.parent_area_id != 0 && !eff_area_parent.count(h.area_id)) {
          eff_area_parent.emplace(h.area_id, h.parent_area_id);
        }
      }
    }
    // Include ancestor Areas along parent chain with strict cycle protection.
    std::vector<Id> seed_areas(active_area_set.begin(), active_area_set.end());
    std::sort(seed_areas.begin(), seed_areas.end());
    for (Id aid : seed_areas) {
      std::unordered_set<Id> vis;
      vis.insert(aid);
      Id cur = aid;
      for (;;) {
        const auto pit = eff_area_parent.find(cur);
        if (pit == eff_area_parent.end() || pit->second == 0 ||
            pit->second == cur || vis.count(pit->second)) {
          if (pit != eff_area_parent.end() &&
              (pit->second == cur || vis.count(pit->second))) {
            eff_area_parent[cur] = 0;
          }
          break;
        }
        cur = pit->second;
        vis.insert(cur);
        active_area_set.insert(cur);
      }
    }
  }

  std::vector<Id> area_ids(active_area_set.begin(), active_area_set.end());
  std::sort(area_ids.begin(), area_ids.end());

  std::unordered_map<Id, int> area_depth;
  std::unordered_map<Id, std::vector<Id>> area_children;
  if (!area_ids.empty()) {
    const std::unordered_map<Id, Id> orig_area_parent = eff_area_parent;
    std::vector<Id> excess_areas;
    for (Id aid : area_ids) {
      std::vector<Id> chain;
      std::unordered_set<Id> chain_vis;
      Id cur = aid;
      while (cur != 0 && chain_vis.insert(cur).second) {
        chain.push_back(cur);
        const auto pit = orig_area_parent.find(cur);
        cur = (pit != orig_area_parent.end()) ? pit->second : 0;
      }
      // Enforce max_nesting_depth levels (root at depth
      // 0..max_nesting_depth-1).
      if (static_cast<int>(chain.size()) > max_nesting_depth) {
        const Id keep_aid =
            chain[chain.size() - static_cast<std::size_t>(max_nesting_depth)];
        // The retained ancestor can have no direct members yet. Detach
        // the source before inserting that key can rehash the map.
        auto source = area_direct_members.extract(aid);
        if (!source.empty()) {
          const auto& members = source.mapped();
          auto& dst = area_direct_members[keep_aid];
          dst.insert(dst.end(), members.begin(), members.end());
        }
        excess_areas.push_back(aid);
      }
    }
    for (Id excess_aid : excess_areas) {
      active_area_set.erase(excess_aid);
      eff_area_parent.erase(excess_aid);
    }
    area_ids.assign(active_area_set.begin(), active_area_set.end());
    std::sort(area_ids.begin(), area_ids.end());
    for (Id aid : area_ids) {
      int d = 0;
      Id cur = aid;
      while (true) {
        const auto pit = eff_area_parent.find(cur);
        if (pit == eff_area_parent.end() || pit->second == 0) {
          break;
        }
        cur = pit->second;
        ++d;
      }
      area_depth[aid] = d;
      const auto pit = eff_area_parent.find(aid);
      if (pit != eff_area_parent.end() && pit->second != 0) {
        area_children[pit->second].push_back(aid);
      }
    }
    for (auto& kv : area_children) {
      std::sort(kv.second.begin(), kv.second.end());
    }
  }

  std::vector<std::pair<Id, Rect>> placed_blocks;
  std::vector<std::pair<Id, Rect>> placed_areas;
  placed_blocks.reserve(movable_ids.size());
  placed_areas.reserve(area_ids.size());

  constexpr double kAreaTitleHeight = 24.0;
  const double area_pad = std::max(4.0, cfg.area_padding);
  // Refine only unconstrained control diagrams. Do not perturb Area packing,
  // fixed-obstacle handling or physical layouts that reuse this solver.
  const bool refine_short_jogs =
      locked_rects.empty() && area_ids.empty() &&
      std::none_of(hints.begin(), hints.end(),
                   [](const auto& entry) {
                     return entry.second.is_physical || entry.second.is_busbar;
                   }) &&
      std::none_of(edge_hints.begin(), edge_hints.end(),
                   [](const auto& entry) { return entry.second.is_physical; });
  LayoutPass pass(cfg, refine_short_jogs);

  std::vector<ComponentRoutePlan> all_route_plans;
  std::vector<Id> flipped_ids;
  int deepest_area_level = 0;
  for (const auto& kv : area_depth) {
    deepest_area_level = std::max(deepest_area_level, kv.second);
  }

  if (cfg.respect_areas && !area_ids.empty()) {
    struct InnerAreaLayout {
      std::vector<Id> direct_block_ids;
      std::vector<Rect> direct_block_rel_rects;
      std::vector<Id> child_area_ids;
      std::vector<Point> child_area_rel_origins;
      Rect rel_area_box{};
      bool has_orig_pos = false;
      double orig_center_y = 0.0;
      // Relative rect of every leaf descendant block inside this Area's (0,0)
      // box.
      std::unordered_map<Id, Rect> leaf_rel_rects;
      double inner_offset_y = 0.0;
      std::vector<ComponentRoutePlan> comp_plans;
    };
    std::unordered_map<Id, InnerAreaLayout> inner_layouts;

    // Bottom-up pass from deepest nested Areas to roots (depth = 0).
    for (int d = deepest_area_level; d >= 0; --d) {
      for (Id aid : area_ids) {
        if (area_depth.at(aid) != d) {
          continue;
        }
        InnerAreaLayout inner;
        if (const auto dmit = area_direct_members.find(aid);
            dmit != area_direct_members.end()) {
          inner.direct_block_ids = dmit->second;
          std::sort(inner.direct_block_ids.begin(),
                    inner.direct_block_ids.end());
        }
        if (const auto cit = area_children.find(aid);
            cit != area_children.end()) {
          inner.child_area_ids = cit->second;
        }

        std::vector<SubNode> snodes;
        std::vector<bool> is_child_area_node;
        std::unordered_map<Id, std::size_t> descendant_block_to_local;
        snodes.reserve(inner.direct_block_ids.size() +
                       inner.child_area_ids.size());
        is_child_area_node.reserve(inner.direct_block_ids.size() +
                                   inner.child_area_ids.size());

        double orig_y_sum = 0.0;
        std::size_t orig_y_cnt = 0;
        for (Id bid : inner.direct_block_ids) {
          const std::size_t lidx = snodes.size();
          descendant_block_to_local.emplace(bid, lidx);
          const BlockLayoutHint h = get_hint(bid);
          const auto sz = effective_size(blocks.at(bid), h);
          const SubNode sn =
              MakeBlockSubNode(bid, sz.first, sz.second, h, has_self_loop[bid]);
          snodes.push_back(sn);
          is_child_area_node.push_back(false);
          if (sn.has_orig_pos) {
            orig_y_sum += sn.orig_center_y;
            ++orig_y_cnt;
          }
        }
        for (Id cid : inner.child_area_ids) {
          const std::size_t lidx = snodes.size();
          const InnerAreaLayout& ch = inner_layouts.at(cid);
          snodes.push_back(MakeAreaSubNode(cid, ch.rel_area_box.r,
                                           ch.rel_area_box.b, ch.has_orig_pos,
                                           ch.orig_center_y));
          is_child_area_node.push_back(true);
          if (ch.has_orig_pos) {
            orig_y_sum += ch.orig_center_y;
            ++orig_y_cnt;
          }
          for (const auto& lkv : ch.leaf_rel_rects) {
            descendant_block_to_local.emplace(lkv.first, lidx);
          }
        }
        if (orig_y_cnt > 0) {
          inner.has_orig_pos = true;
          inner.orig_center_y = orig_y_sum / static_cast<double>(orig_y_cnt);
        }

        std::vector<SubEdge> sedges;
        for (const CleanConn& cc : clean_conns) {
          const auto sit = descendant_block_to_local.find(cc.src);
          const auto dit = descendant_block_to_local.find(cc.dst);
          if (sit == descendant_block_to_local.end() ||
              dit == descendant_block_to_local.end() ||
              sit->second == dit->second) {
            continue;
          }
          if (is_child_area_node[sit->second] ||
              is_child_area_node[dit->second]) {
            non_layered_conns.push_back(cc.id);
          }
          double sy = cc.src_pin_y;
          if (is_child_area_node[sit->second]) {
            const Id ch_aid =
                inner.child_area_ids[sit->second -
                                     inner.direct_block_ids.size()];
            const auto& ch = inner_layouts.at(ch_aid);
            const Rect& r = ch.leaf_rel_rects.at(cc.src);
            const double py = r.t + sy * (r.b - r.t);
            sy = std::clamp(py / std::max(1.0, ch.rel_area_box.b), 0.0, 1.0);
          }
          double dy = cc.dst_pin_y;
          if (is_child_area_node[dit->second]) {
            const Id ch_aid =
                inner.child_area_ids[dit->second -
                                     inner.direct_block_ids.size()];
            const auto& ch = inner_layouts.at(ch_aid);
            const Rect& r = ch.leaf_rel_rects.at(cc.dst);
            const double py = r.t + dy * (r.b - r.t);
            dy = std::clamp(py / std::max(1.0, ch.rel_area_box.b), 0.0, 1.0);
          }
          sedges.push_back({cc.id, sit->second, dit->second, cc.sp, cc.dp,
                            cc.src_pin_x, cc.dst_pin_x, sy, dy, cc.src_dirs,
                            cc.dst_dirs, cc.net_key, cc.label_width});
        }

        SubLayoutOutput sub_out = pass.Run(snodes, sedges);
        if (sub_out.skipped_due_to_budget) {
          return BudgetExceeded(t_start);
        }
        MergeSubgraphStats(sub_out, &result, &flipped_ids, &non_layered_conns);

        const double origin_x = area_pad - sub_out.bbox_l;
        const double origin_y = area_pad + kAreaTitleHeight - sub_out.bbox_t;
        inner.inner_offset_y = origin_y;

        const std::size_t ndir = inner.direct_block_ids.size();
        inner.direct_block_rel_rects.reserve(ndir);
        for (std::size_t i = 0; i < ndir; ++i) {
          const Rect& r = sub_out.node_rects[i];
          const Rect rel{r.l + origin_x, r.t + origin_y, r.r + origin_x,
                         r.b + origin_y};
          inner.direct_block_rel_rects.push_back(rel);
          inner.leaf_rel_rects.emplace(inner.direct_block_ids[i], rel);
        }
        inner.child_area_rel_origins.reserve(inner.child_area_ids.size());
        for (std::size_t ci = 0; ci < inner.child_area_ids.size(); ++ci) {
          const Id ch_aid = inner.child_area_ids[ci];
          const Rect& r = sub_out.node_rects[ndir + ci];
          const Point ch_orig{r.l + origin_x, r.t + origin_y};
          inner.child_area_rel_origins.push_back(ch_orig);
          const auto& ch = inner_layouts.at(ch_aid);
          for (const auto& lkv : ch.leaf_rel_rects) {
            inner.leaf_rel_rects.emplace(
                lkv.first,
                Rect{ch_orig.x + lkv.second.l, ch_orig.y + lkv.second.t,
                     ch_orig.x + lkv.second.r, ch_orig.y + lkv.second.b});
          }
        }

        const double aw = (sub_out.bbox_r - sub_out.bbox_l) + 2.0 * area_pad;
        const double ah = (sub_out.bbox_b - sub_out.bbox_t) + 2.0 * area_pad +
                          kAreaTitleHeight;
        inner.rel_area_box = {0.0, 0.0, std::max(40.0, aw), std::max(40.0, ah)};

        // Keep only direct leaf-to-leaf route plans inside this Area; supernode
        // plans were already routed to sub_out.unrouted_conn_ids in
        // LayoutSubgraph.
        for (ComponentRoutePlan& cplan : sub_out.comp_plans) {
          if (!cplan.edges.empty()) {
            inner.comp_plans.push_back(std::move(cplan));
          }
        }

        inner_layouts.emplace(aid, std::move(inner));
      }
    }

    // Top-level supergraph over root Areas (depth == 0) + free movable blocks.
    std::vector<SubNode> top_nodes;
    struct TopMapping {
      bool is_area = false;
      Id id = 0;
    };
    std::vector<TopMapping> top_map;
    std::unordered_map<Id, std::size_t> block_to_top;

    for (Id aid : area_ids) {
      if (area_depth.at(aid) != 0) {
        continue;
      }
      const auto& inner = inner_layouts.at(aid);
      const std::size_t tidx = top_nodes.size();
      top_map.push_back({true, aid});
      top_nodes.push_back(
          MakeAreaSubNode(aid, inner.rel_area_box.r, inner.rel_area_box.b,
                          inner.has_orig_pos, inner.orig_center_y));
      for (const auto& lkv : inner.leaf_rel_rects) {
        block_to_top.emplace(lkv.first, tidx);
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
      const auto sz = effective_size(blk, h);
      top_nodes.push_back(
          MakeBlockSubNode(bid, sz.first, sz.second, h, has_self_loop[bid]));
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
        const Rect& r = inner.leaf_rel_rects.at(cc.src);
        const double py = r.t + sy * (r.b - r.t);
        sy = ClampVal(py / std::max(1.0, inner.rel_area_box.b), 0.0, 1.0);
      }
      double dy = cc.dst_pin_y;
      if (top_map[v].is_area) {
        const auto& inner = inner_layouts.at(top_map[v].id);
        const Rect& r = inner.leaf_rel_rects.at(cc.dst);
        const double py = r.t + dy * (r.b - r.t);
        dy = ClampVal(py / std::max(1.0, inner.rel_area_box.b), 0.0, 1.0);
      }
      top_edges.push_back({cc.id, u, v, cc.sp, cc.dp, cc.src_pin_x,
                           cc.dst_pin_x, sy, dy, cc.src_dirs, cc.dst_dirs,
                           cc.net_key, cc.label_width});
    }

    SubLayoutOutput top_out = pass.Run(top_nodes, top_edges);
    if (top_out.skipped_due_to_budget) {
      return BudgetExceeded(t_start);
    }
    MergeSubgraphStats(top_out, &result, &flipped_ids, &non_layered_conns);

    // Propagate final world origins top-down across nested Areas.
    auto emit_area_tree = [&](auto& self, Id aid, Point world_origin) -> void {
      auto& inner = inner_layouts.at(aid);
      placed_areas.emplace_back(aid,
                                Rect{world_origin.x, world_origin.y,
                                     world_origin.x + inner.rel_area_box.r,
                                     world_origin.y + inner.rel_area_box.b});
      for (std::size_t j = 0; j < inner.direct_block_ids.size(); ++j) {
        const Rect& rr = inner.direct_block_rel_rects[j];
        placed_blocks.emplace_back(
            inner.direct_block_ids[j],
            Rect{world_origin.x + rr.l, world_origin.y + rr.t,
                 world_origin.x + rr.r, world_origin.y + rr.b});
      }
      for (ComponentRoutePlan& cplan : inner.comp_plans) {
        cplan.offset_y = world_origin.y + inner.inner_offset_y;
        all_route_plans.push_back(std::move(cplan));
      }
      for (std::size_t ci = 0; ci < inner.child_area_ids.size(); ++ci) {
        const Point& ch_rel = inner.child_area_rel_origins[ci];
        self(self, inner.child_area_ids[ci],
             Point{world_origin.x + ch_rel.x, world_origin.y + ch_rel.y});
      }
    };

    for (std::size_t i = 0; i < top_map.size(); ++i) {
      const Rect& r = top_out.node_rects[i];
      if (top_map[i].is_area) {
        emit_area_tree(emit_area_tree, top_map[i].id, Point{r.l, r.t});
      } else {
        placed_blocks.emplace_back(top_map[i].id, r);
      }
    }

    for (ComponentRoutePlan& tplan : top_out.comp_plans) {
      if (!tplan.edges.empty()) {
        all_route_plans.push_back(std::move(tplan));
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
      const BlockLayoutHint h = get_hint(bid);
      const auto sz = effective_size(blocks.at(bid), h);
      snodes.push_back(
          MakeBlockSubNode(bid, sz.first, sz.second, h, has_self_loop[bid]));
    }
    std::vector<SubEdge> sedges;
    sedges.reserve(clean_conns.size());
    for (const CleanConn& cc : clean_conns) {
      sedges.push_back({cc.id, id_to_idx.at(cc.src), id_to_idx.at(cc.dst),
                        cc.sp, cc.dp, cc.src_pin_x, cc.dst_pin_x, cc.src_pin_y,
                        cc.dst_pin_y, cc.src_dirs, cc.dst_dirs, cc.net_key,
                        cc.label_width});
    }
    SubLayoutOutput sub_out = pass.Run(snodes, sedges);
    if (sub_out.skipped_due_to_budget) {
      return BudgetExceeded(t_start);
    }
    MergeSubgraphStats(sub_out, &result, &flipped_ids, &non_layered_conns);

    for (std::size_t i = 0; i < movable_ids.size(); ++i) {
      placed_blocks.emplace_back(movable_ids[i], sub_out.node_rects[i]);
    }
    all_route_plans = std::move(sub_out.comp_plans);
  }

  auto recompute_placed_areas = [&]() {
    if (placed_areas.empty()) {
      return;
    }
    std::unordered_map<Id, Rect> box_by_block;
    box_by_block.reserve(placed_blocks.size());
    for (const auto& kv : placed_blocks) {
      box_by_block.emplace(kv.first, kv.second);
    }
    std::unordered_map<Id, Rect> recomputed_areas;
    for (int d = deepest_area_level; d >= 0; --d) {
      for (const auto& akv : placed_areas) {
        if (area_depth.at(akv.first) != d) {
          continue;
        }
        double al = std::numeric_limits<double>::max();
        double at = std::numeric_limits<double>::max();
        double ar = std::numeric_limits<double>::lowest();
        double ab = std::numeric_limits<double>::lowest();
        if (const auto dmit = area_direct_members.find(akv.first);
            dmit != area_direct_members.end()) {
          for (Id bid : dmit->second) {
            const Rect& br = box_by_block.at(bid);
            const BlockLayoutHint bh = get_hint(bid);
            const double top_ext =
                bh.label_top_pad + (has_self_loop[bid]
                                        ? std::max(0.0, cfg.self_loop_headroom)
                                        : 0.0);
            al = std::min(al, br.l - bh.label_left_pad);
            ar = std::max(ar, br.r + bh.label_right_pad);
            at = std::min(at, br.t - top_ext);
            ab = std::max(ab, br.b + bh.label_bottom_pad);
          }
        }
        if (const auto cit = area_children.find(akv.first);
            cit != area_children.end()) {
          for (Id cid : cit->second) {
            const Rect& cr = recomputed_areas.at(cid);
            al = std::min(al, cr.l);
            ar = std::max(ar, cr.r);
            at = std::min(at, cr.t);
            ab = std::max(ab, cr.b);
          }
        }
        if (al <= ar && at <= ab) {
          recomputed_areas.emplace(
              akv.first, Rect{al - area_pad, at - area_pad - kAreaTitleHeight,
                              ar + area_pad, ab + area_pad});
        } else {
          recomputed_areas.emplace(akv.first, akv.second);
        }
      }
    }
    for (auto& akv : placed_areas) {
      akv.second = recomputed_areas.at(akv.first);
    }
  };

  // Grid snap column X; snap individual block Y only when BK port-straightening
  // is disabled, then recompute nested Area boxes cleanly bottom-up.
  if (cfg.grid_snap > 0.0) {
    const bool preserve_exact_y =
        cfg.enable_port_aware_bk && cfg.align_ports_straight;
    for (auto& kv : placed_blocks) {
      const double w = kv.second.r - kv.second.l;
      const double h = kv.second.b - kv.second.t;
      const double nl = SnapVal(kv.second.l, cfg.grid_snap);
      const double nt =
          preserve_exact_y ? kv.second.t : SnapVal(kv.second.t, cfg.grid_snap);
      kv.second = {nl, nt, nl + w, nt + h};
    }
    recompute_placed_areas();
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
  double total_shift_y = 0.0;
  if (has_orig_bbox && has_new_bbox) {
    const double orig_cx = (orig_bbox.l + orig_bbox.r) * 0.5;
    const double orig_cy = (orig_bbox.t + orig_bbox.b) * 0.5;
    const double new_cx = (new_bbox.l + new_bbox.r) * 0.5;
    const double new_cy = (new_bbox.t + new_bbox.b) * 0.5;
    const double shift_x = SnapVal(orig_cx - new_cx, cfg.grid_snap);
    const double shift_y = SnapVal(orig_cy - new_cy, cfg.grid_snap);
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

  // Push movable layout clear of locked blocks via 2-tier fixed-obstacle
  // solver.
  if (!locked_rects.empty()) {
    const Rect prev_first = placed_blocks.front().second;
    const bool tier1_ok = ResolvePartialLayoutAgainstFixedObstacles(
        &placed_blocks, nullptr, locked_rects, cfg);
    if (tier1_ok) {
      const double lock_dx = placed_blocks.front().second.l - prev_first.l;
      const double lock_dy = placed_blocks.front().second.t - prev_first.t;
      total_shift_y += lock_dy;
      for (auto& kv : placed_areas) {
        kv.second.l += lock_dx;
        kv.second.r += lock_dx;
        kv.second.t += lock_dy;
        kv.second.b += lock_dy;
      }
    } else {
      all_route_plans.clear();
      for (const CleanConn& cc : clean_conns) {
        non_layered_conns.push_back(cc.id);
      }
      recompute_placed_areas();
    }
  }

  for (ComponentRoutePlan& cplan : all_route_plans) {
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

  std::unordered_map<Id, Rect> final_area_rect_map;
  final_area_rect_map.reserve(placed_areas.size());
  for (const auto& akv : placed_areas) {
    final_area_rect_map.emplace(akv.first, akv.second);
  }

  RouteLayeredCorridors(*routing_blocks, final_rect_map, final_area_rect_map,
                        hints, all_route_plans, non_layered_conns, cfg,
                        &result.layered_routes, &result.fallback_route_conns);

  std::unordered_set<Id> clean_conn_set;
  clean_conn_set.reserve(clean_conns.size());
  for (const CleanConn& cc : clean_conns) {
    clean_conn_set.insert(cc.id);
  }
  if (EvaluatePostLayoutQualityAndGate(
          clean_conn_set, conns, placed_blocks, locked_rects, final_rect_map,
          cfg, has_before_crossings, t_start, &result)) {
    return result;
  }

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
