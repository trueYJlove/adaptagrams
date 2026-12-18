// Lower-zone signal control layout for hybrid diagrams: per-component
// anchor alignment, RTL flow selection, row packing, and obstacle clearance.
// See docs/guide/09_electrical_and_hybrid_layout.md

#include "hybrid_layout_internal.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace localroute {
namespace hybrid_detail {
namespace {

struct CompPlacementInfo {
  std::vector<Id> nodes;
  std::vector<std::pair<Id, Rect>> local_rects;
  std::vector<std::pair<Id, std::vector<Point>>> local_routes;
  std::unordered_map<Id, Rect> rect_map;
  double pad_l = 0.0;
  double pad_t = 0.0;
  double pad_r = 0.0;
  double pad_b = 0.0;
  double mean_anchor_x = 0.0;
  double mean_anchor_y = 0.0;
  double min_anchor_x = 0.0;
  double max_anchor_x = 0.0;
  double mean_local_cross_x = 0.0;
  std::size_t local_cross_cnt = 0;
  bool has_anchor = false;
  bool all_phys_left = false;
  bool all_phys_right = false;
};

struct RemainingControlSubgraph {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  std::unordered_map<Id, Id> areas;
};

RemainingControlSubgraph CollectRemainingControlSubgraph(
    HybridLayoutContext* ctx) {
  RemainingControlSubgraph rem;
  std::unordered_set<Id> collected_areas;
  for (Id cid : ctx->ctrl_block_set) {
    if (!ctx->docked_ctrl_set.count(cid)) {
      ctx->rem_ctrl_set.insert(cid);
      rem.blocks.emplace(cid, ctx->blocks.at(cid));
      const BlockLayoutHint ch = ctx->GetHint(cid);
      rem.hints.emplace(cid, ch);
      Id cur_a = ch.area_id;
      std::unordered_set<Id> seen_a;
      while (cur_a != 0 && seen_a.insert(cur_a).second &&
             collected_areas.insert(cur_a).second) {
        const auto ait = ctx->area_parent_map.find(cur_a);
        if (ait == ctx->area_parent_map.end() || ait->second == 0 ||
            ait->second == cur_a) {
          break;
        }
        rem.areas.emplace(cur_a, ait->second);
        cur_a = ait->second;
      }
    }
  }
  for (const auto& kv : ctx->ctrl_conns) {
    if (ctx->rem_ctrl_set.count(kv.second.src) &&
        ctx->rem_ctrl_set.count(kv.second.dst)) {
      ctx->rem_ctrl_conns.emplace(kv.first, kv.second);
      const auto ehit = ctx->edge_hints.find(kv.first);
      if (ehit != ctx->edge_hints.end()) {
        rem.edge_hints.emplace(kv.first, ehit->second);
      }
    }
  }
  return rem;
}

std::vector<std::vector<Id>> PartitionControlWeakComponents(
    const RemainingControlSubgraph& rem,
    const std::unordered_map<Id, Conn>& rem_ctrl_conns,
    std::vector<Id>* out_rem_ids) {
  std::vector<Id> rem_ids;
  rem_ids.reserve(rem.blocks.size());
  for (const auto& kv : rem.blocks) {
    rem_ids.push_back(kv.first);
  }
  std::sort(rem_ids.begin(), rem_ids.end());

  std::unordered_map<Id, std::vector<Id>> rem_undir_adj;
  for (const auto& kv : rem_ctrl_conns) {
    rem_undir_adj[kv.second.src].push_back(kv.second.dst);
    rem_undir_adj[kv.second.dst].push_back(kv.second.src);
  }
  for (auto& kv : rem_undir_adj) {
    std::sort(kv.second.begin(), kv.second.end());
    kv.second.erase(std::unique(kv.second.begin(), kv.second.end()),
                    kv.second.end());
  }

  std::unordered_set<Id> comp_vis;
  comp_vis.reserve(rem_ids.size());
  std::vector<std::vector<Id>> ctrl_comps;
  for (Id seed : rem_ids) {
    if (!comp_vis.insert(seed).second) {
      continue;
    }
    std::vector<Id> comp;
    comp.push_back(seed);
    for (std::size_t qh = 0; qh < comp.size(); ++qh) {
      const auto ait = rem_undir_adj.find(comp[qh]);
      if (ait == rem_undir_adj.end()) {
        continue;
      }
      for (Id nxt : ait->second) {
        if (comp_vis.insert(nxt).second) {
          comp.push_back(nxt);
        }
      }
    }
    std::sort(comp.begin(), comp.end());
    ctrl_comps.push_back(std::move(comp));
  }
  if (out_rem_ids) {
    *out_rem_ids = std::move(rem_ids);
  }
  return ctrl_comps;
}

bool LayoutSingleControlComponent(HybridLayoutContext* ctx,
                                  const RemainingControlSubgraph& rem,
                                  const std::vector<Id>& comp,
                                  CompPlacementInfo* out_ci) {
  const double obs_buf = ctx->params.obs_buf;
  CompPlacementInfo ci;
  ci.nodes = comp;
  std::unordered_set<Id> comp_set(comp.begin(), comp.end());

  double comp_sense_x = 0.0;
  double comp_sense_y = 0.0;
  std::size_t comp_sense_cnt = 0;
  double comp_drive_x = 0.0;
  double comp_drive_y = 0.0;
  std::size_t comp_drive_cnt = 0;
  double comp_anchor_x = 0.0;
  double comp_anchor_y = 0.0;
  std::size_t comp_anchor_cnt = 0;
  double comp_min_ax = std::numeric_limits<double>::max();
  double comp_max_ax = std::numeric_limits<double>::lowest();
  bool all_left = true;
  bool all_right = true;

  for (Id cid : ctx->cross_conn_ids) {
    const Conn& c = ctx->conns.at(cid);
    const bool s_phys = ctx->phys_block_set.count(c.src) > 0;
    const bool d_phys = ctx->phys_block_set.count(c.dst) > 0;
    const bool s_in = comp_set.count(c.src) > 0;
    const bool d_in = comp_set.count(c.dst) > 0;
    if (!((s_phys && d_in) || (s_in && d_phys))) {
      continue;
    }
    const Id phys_id = s_phys ? c.src : c.dst;
    const Id phys_pin_id = s_phys ? c.sp : c.dp;
    const auto wbit = ctx->working_blocks.find(phys_id);
    const auto frit = ctx->final_rects.find(phys_id);
    if (wbit == ctx->working_blocks.end() || frit == ctx->final_rects.end()) {
      continue;
    }
    const Pin* pp = FindPinPtr(wbit->second, phys_pin_id);
    if (!pp) {
      continue;
    }
    const Point pt = PinPosition(frit->second, *pp);
    const unsigned pdir = PrimaryPinDir(pp->dirs);
    if (!FinitePt(pt)) {
      continue;
    }
    if (pdir != kLeft) {
      all_left = false;
    }
    if (pdir != kRight) {
      all_right = false;
    }
    comp_anchor_x += pt.x;
    comp_anchor_y += pt.y;
    ++comp_anchor_cnt;
    comp_min_ax = std::min(comp_min_ax, pt.x);
    comp_max_ax = std::max(comp_max_ax, pt.x);
    if (s_phys) {
      comp_sense_x += pt.x;
      comp_sense_y += pt.y;
      ++comp_sense_cnt;
    } else {
      comp_drive_x += pt.x;
      comp_drive_y += pt.y;
      ++comp_drive_cnt;
    }
  }

  LayoutConfig comp_cfg = ctx->ctrl_cfg;
  comp_cfg.flow_right_to_left = false;
  if (comp_anchor_cnt > 0) {
    ci.has_anchor = true;
    ci.mean_anchor_x = comp_anchor_x / static_cast<double>(comp_anchor_cnt);
    ci.mean_anchor_y = comp_anchor_y / static_cast<double>(comp_anchor_cnt);
    ci.min_anchor_x = comp_min_ax;
    ci.max_anchor_x = comp_max_ax;
    ci.all_phys_left = all_left;
    ci.all_phys_right = all_right;
    if (comp_sense_cnt > 0 && comp_drive_cnt > 0) {
      const double msx = comp_sense_x / static_cast<double>(comp_sense_cnt);
      const double msy = comp_sense_y / static_cast<double>(comp_sense_cnt);
      const double mdx = comp_drive_x / static_cast<double>(comp_drive_cnt);
      const double mdy = comp_drive_y / static_cast<double>(comp_drive_cnt);
      // Apply the same 20px hysteresis per control component so localized
      // closed loops mirror to RTL without jittering nearly aligned anchors.
      if (std::abs(msx - mdx) > 20.0) {
        comp_cfg.flow_right_to_left = (msx > mdx + 20.0);
      } else if (all_left) {
        comp_cfg.flow_right_to_left = (msy > mdy + 1.0);
      } else if (all_right) {
        comp_cfg.flow_right_to_left = (mdy > msy + 1.0);
      }
    }
  }

  std::unordered_map<Id, Block> sub_blocks;
  std::unordered_map<Id, BlockLayoutHint> sub_hints;
  std::unordered_map<Id, Conn> sub_conns;
  std::unordered_map<Id, EdgeLayoutHint> sub_edge_hints;
  for (Id bid : comp) {
    sub_blocks.emplace(bid, rem.blocks.at(bid));
    sub_hints.emplace(bid, rem.hints.at(bid));
  }
  for (const auto& kv : ctx->rem_ctrl_conns) {
    if (comp_set.count(kv.second.src) && comp_set.count(kv.second.dst)) {
      sub_conns.emplace(kv.first, kv.second);
      const auto ehit = rem.edge_hints.find(kv.first);
      if (ehit != rem.edge_hints.end()) {
        sub_edge_hints.emplace(kv.first, ehit->second);
      }
    }
  }

  LayoutResult sub_res = ComputeLayeredLayout(sub_blocks, sub_conns, sub_hints,
                                              comp_cfg, sub_edge_hints, {});
  if (sub_res.skipped_due_to_budget) {
    return false;
  }

  ctx->ctrl_res.layer_count =
      std::max(ctx->ctrl_res.layer_count, sub_res.layer_count);
  ctx->ctrl_res.feedback_edges_reversed += sub_res.feedback_edges_reversed;
  ctx->ctrl_res.crossings_before += sub_res.crossings_before;
  ctx->ctrl_res.crossings_after += sub_res.crossings_after;
  ctx->ctrl_res.dummy_node_count += sub_res.dummy_node_count;
  ctx->ctrl_res.global_bus_net_count += sub_res.global_bus_net_count;
  ctx->ctrl_res.block_flipped_states.insert(
      ctx->ctrl_res.block_flipped_states.end(),
      sub_res.block_flipped_states.begin(), sub_res.block_flipped_states.end());
  ctx->ctrl_res.block_quarter_turns.insert(
      ctx->ctrl_res.block_quarter_turns.end(),
      sub_res.block_quarter_turns.begin(), sub_res.block_quarter_turns.end());
  ctx->ctrl_res.block_updated_pins.insert(
      ctx->ctrl_res.block_updated_pins.end(),
      sub_res.block_updated_pins.begin(), sub_res.block_updated_pins.end());
  ctx->ctrl_res.fallback_route_conns.insert(
      ctx->ctrl_res.fallback_route_conns.end(),
      sub_res.fallback_route_conns.begin(), sub_res.fallback_route_conns.end());

  for (const auto& pu : sub_res.block_updated_pins) {
    auto it = ctx->working_blocks.find(pu.first);
    if (it != ctx->working_blocks.end()) {
      it->second.pins = pu.second;
    }
  }

  if (!sub_res.block_rects.empty()) {
    ci.local_rects = std::move(sub_res.block_rects);
    ci.local_routes = std::move(sub_res.layered_routes);
  } else {
    for (Id bid : comp) {
      ci.local_rects.emplace_back(bid, sub_blocks.at(bid).rect);
    }
  }
  ci.pad_l = std::numeric_limits<double>::max();
  ci.pad_t = std::numeric_limits<double>::max();
  ci.pad_r = std::numeric_limits<double>::lowest();
  ci.pad_b = std::numeric_limits<double>::lowest();
  for (const auto& kv : ci.local_rects) {
    ci.rect_map.emplace(kv.first, kv.second);
    const Rect pbox = MakePaddedBox(kv.second, ctx->GetHint(kv.first), obs_buf);
    if (FiniteRect(pbox)) {
      ci.pad_l = std::min(ci.pad_l, pbox.l);
      ci.pad_t = std::min(ci.pad_t, pbox.t);
      ci.pad_r = std::max(ci.pad_r, pbox.r);
      ci.pad_b = std::max(ci.pad_b, pbox.b);
    }
  }

  double lcx_sum = 0.0;
  std::size_t lcx_cnt = 0;
  for (Id cid : ctx->cross_conn_ids) {
    const Conn& c = ctx->conns.at(cid);
    const bool s_phys = ctx->phys_block_set.count(c.src) > 0;
    const bool d_phys = ctx->phys_block_set.count(c.dst) > 0;
    const bool s_in = comp_set.count(c.src) > 0;
    const bool d_in = comp_set.count(c.dst) > 0;
    if (!((s_phys && d_in) || (s_in && d_phys))) {
      continue;
    }
    const Id cid_blk = s_in ? c.src : c.dst;
    const Id cid_pin = s_in ? c.sp : c.dp;
    const auto wbit = ctx->working_blocks.find(cid_blk);
    const auto rit = ci.rect_map.find(cid_blk);
    if (wbit != ctx->working_blocks.end() && rit != ci.rect_map.end()) {
      if (const Pin* cp = FindPinPtr(wbit->second, cid_pin)) {
        const Point pt = PinPosition(rit->second, *cp);
        if (std::isfinite(pt.x)) {
          lcx_sum += pt.x;
          ++lcx_cnt;
        }
      }
    }
  }
  if (lcx_cnt > 0) {
    ci.mean_local_cross_x = lcx_sum / static_cast<double>(lcx_cnt);
    ci.local_cross_cnt = lcx_cnt;
  }
  *out_ci = std::move(ci);
  return true;
}

void PackMultiComponentControlRows(
    HybridLayoutContext* ctx,
    const std::vector<CompPlacementInfo>& comp_infos) {
  const double safe_grid_snap = ctx->params.safe_grid_snap;
  const double obs_buf = ctx->params.obs_buf;
  const double safe_row_gap = ctx->params.safe_row_gap;
  const double stub_dist = ctx->params.stub_dist;
  const double track_step = ctx->params.track_step;
  const double track_pitch = ctx->params.track_pitch;

  // Split into row0 (primary lower tier) and row1 (outer-wrapping tier for
  // high/interior physical anchors like circuit breakers in a busbar ring).
  std::vector<std::size_t> row0_idxs;
  std::vector<std::size_t> row1_idxs;
  for (std::size_t i = 0; i < comp_infos.size(); ++i) {
    const auto& ci = comp_infos[i];
    bool push_row1 = false;
    if (ci.has_anchor && ci.mean_anchor_y < ctx->upper_pad_b - 80.0) {
      for (std::size_t j = 0; j < comp_infos.size(); ++j) {
        if (j == i) {
          continue;
        }
        const auto& cj = comp_infos[j];
        if (cj.has_anchor && cj.mean_anchor_y > ci.mean_anchor_y + 40.0 &&
            std::abs(cj.mean_anchor_x - ci.mean_anchor_x) < 120.0) {
          push_row1 = true;
          break;
        }
      }
    }
    if (push_row1) {
      row1_idxs.push_back(i);
    } else {
      row0_idxs.push_back(i);
    }
  }
  if (row0_idxs.empty()) {
    row0_idxs = std::move(row1_idxs);
    row1_idxs.clear();
  }

  const double comp_gap_x = std::max(ctx->params.safe_comp_gap, 48.0);
  auto pack_row_horiz = [&](std::vector<std::size_t>* row_vec, bool is_row1,
                            double row0_mid_x, bool has_row0_mid,
                            std::vector<double>* out_dx_by_comp) {
    auto& rv = *row_vec;
    std::sort(rv.begin(), rv.end(), [&](std::size_t ia, std::size_t ib) {
      const auto& a = comp_infos[ia];
      const auto& b = comp_infos[ib];
      if (a.has_anchor != b.has_anchor) {
        return a.has_anchor;
      }
      if (a.has_anchor) {
        if (OrderedDoubleLess(a.mean_anchor_x, b.mean_anchor_x)) {
          return true;
        }
        if (OrderedDoubleLess(b.mean_anchor_x, a.mean_anchor_x)) {
          return false;
        }
      }
      return a.nodes.front() < b.nodes.front();
    });
    const std::size_t k = rv.size();
    if (k == 0) {
      return;
    }
    std::vector<double> pad_w(k, 0.0);
    std::vector<double> ideal_l(k, 0.0);
    for (std::size_t p = 0; p < k; ++p) {
      const auto& comp = comp_infos[rv[p]];
      pad_w[p] = std::max(1.0, comp.pad_r - comp.pad_l);
      if (is_row1 && k == 1 && has_row0_mid) {
        ideal_l[p] = row0_mid_x - 0.5 * pad_w[p];
      } else if (!comp.has_anchor) {
        ideal_l[p] = (p == 0) ? comp.pad_l
                              : (ideal_l[p - 1] + pad_w[p - 1] + comp_gap_x);
      } else if (!is_row1 && comp.all_phys_left) {
        ideal_l[p] = (comp.min_anchor_x - stub_dist) - pad_w[p];
      } else if (!is_row1 && comp.all_phys_right) {
        ideal_l[p] = comp.max_anchor_x + stub_dist;
      } else if (comp.local_cross_cnt > 0) {
        ideal_l[p] =
            comp.pad_l + (comp.mean_anchor_x - comp.mean_local_cross_x);
      } else {
        ideal_l[p] = comp.mean_anchor_x - 0.5 * pad_w[p];
      }
    }
    std::vector<double> placed_l(k, 0.0);
    placed_l[0] = ideal_l[0];
    bool any_pushed = false;
    for (std::size_t p = 1; p < k; ++p) {
      const double req = placed_l[p - 1] + pad_w[p - 1] + comp_gap_x;
      if (req > ideal_l[p] + 1e-6) {
        placed_l[p] = req;
        any_pushed = true;
      } else {
        placed_l[p] = ideal_l[p];
      }
    }
    if (any_pushed && k >= 2) {
      double sum_push = 0.0;
      for (std::size_t p = 0; p < k; ++p) {
        sum_push += placed_l[p] - ideal_l[p];
      }
      const double avg_push = sum_push / static_cast<double>(k);
      for (std::size_t p = 0; p < k; ++p) {
        placed_l[p] -= avg_push;
      }
    }
    double prev_pad_r = std::numeric_limits<double>::lowest();
    for (std::size_t p = 0; p < k; ++p) {
      const auto& comp = comp_infos[rv[p]];
      double dx = SnapVal(placed_l[p] - comp.pad_l, safe_grid_snap);
      if (!std::isfinite(dx)) {
        dx = 0.0;
      }
      if (p > 0 && comp.pad_l + dx < prev_pad_r + comp_gap_x - 1e-6) {
        const double req_l =
            SnapOutward(prev_pad_r + comp_gap_x, safe_grid_snap, false);
        dx = req_l - comp.pad_l;
      }
      (*out_dx_by_comp)[rv[p]] = dx;
      prev_pad_r = comp.pad_l + dx + pad_w[p];
    }
  };

  std::vector<double> comp_dx(comp_infos.size(), 0.0);
  std::vector<double> comp_dy(comp_infos.size(), 0.0);
  pack_row_horiz(&row0_idxs, false, 0.0, false, &comp_dx);

  std::unordered_set<Id> row0_node_set;
  for (std::size_t ci : row0_idxs) {
    row0_node_set.insert(comp_infos[ci].nodes.begin(),
                         comp_infos[ci].nodes.end());
  }
  std::unordered_map<Id, std::size_t> node_to_comp;
  for (std::size_t ci = 0; ci < comp_infos.size(); ++ci) {
    for (Id bid : comp_infos[ci].nodes) {
      node_to_comp.emplace(bid, ci);
    }
  }

  std::vector<std::pair<double, double>> post_shift_intervals;
  for (Id cid : ctx->cross_conn_ids) {
    const Conn& c = ctx->conns.at(cid);
    const bool s_phys = ctx->phys_block_set.count(c.src) > 0;
    const bool d_phys = ctx->phys_block_set.count(c.dst) > 0;
    const bool s_r0 = row0_node_set.count(c.src) > 0;
    const bool d_r0 = row0_node_set.count(c.dst) > 0;
    if (!((s_phys && d_r0) || (s_r0 && d_phys))) {
      continue;
    }
    const auto s_wb = ctx->working_blocks.find(c.src);
    const auto d_wb = ctx->working_blocks.find(c.dst);
    if (s_wb == ctx->working_blocks.end() ||
        d_wb == ctx->working_blocks.end()) {
      continue;
    }
    const Pin* sp = FindPinPtr(s_wb->second, c.sp);
    const Pin* dp = FindPinPtr(d_wb->second, c.dp);
    if (!sp || !dp) {
      continue;
    }
    auto rect_with_dx = [&](Id bid, Rect* out_r) -> bool {
      if (row0_node_set.count(bid)) {
        const std::size_t ci = node_to_comp.at(bid);
        const Rect& r0 = comp_infos[ci].rect_map.at(bid);
        *out_r = {r0.l + comp_dx[ci], r0.t, r0.r + comp_dx[ci], r0.b};
        return true;
      }
      const auto fit = ctx->final_rects.find(bid);
      if (fit == ctx->final_rects.end()) {
        return false;
      }
      *out_r = fit->second;
      return true;
    };
    Rect sr{};
    Rect dr{};
    if (!rect_with_dx(c.src, &sr) || !rect_with_dx(c.dst, &dr)) {
      continue;
    }
    const Point ae =
        StepFromPin(PinPosition(sr, *sp), PrimaryPinDir(sp->dirs), stub_dist);
    const Point be =
        StepFromPin(PinPosition(dr, *dp), PrimaryPinDir(dp->dirs), stub_dist);
    if (std::isfinite(ae.x) && std::isfinite(be.x)) {
      post_shift_intervals.emplace_back(std::min(ae.x, be.x),
                                        std::max(ae.x, be.x));
    }
  }

  const std::size_t peak_tracks =
      ComputePeakIntervalTracks(&post_shift_intervals, track_step);
  const double corridor_h = std::max(
      {safe_row_gap,
       2.0 * stub_dist + 2.0 * obs_buf +
           static_cast<double>(peak_tracks + 1) * track_pitch,
       48.0});
  const double row0_top =
      SnapOutward(ctx->upper_pad_b + corridor_h, safe_grid_snap, false);

  double row0_pad_l = std::numeric_limits<double>::max();
  double row0_pad_r = std::numeric_limits<double>::lowest();
  double row0_pad_b = row0_top;
  for (std::size_t ci : row0_idxs) {
    const auto& comp = comp_infos[ci];
    double dy = SnapOutward(row0_top - comp.pad_t, safe_grid_snap, false);
    if (!std::isfinite(dy)) {
      dy = 0.0;
    }
    comp_dy[ci] = dy;
    row0_pad_l = std::min(row0_pad_l, comp.pad_l + comp_dx[ci]);
    row0_pad_r = std::max(row0_pad_r, comp.pad_r + comp_dx[ci]);
    row0_pad_b = std::max(row0_pad_b, comp.pad_b + dy);
  }

  if (!row1_idxs.empty()) {
    const bool has_row0_mid =
        (row0_pad_l <= row0_pad_r) && std::isfinite(row0_pad_l);
    const double row0_mid_x =
        has_row0_mid ? 0.5 * (row0_pad_l + row0_pad_r) : 0.0;
    pack_row_horiz(&row1_idxs, true, row0_mid_x, has_row0_mid, &comp_dx);
    const double tier_gap_y =
        std::max({safe_row_gap, 2.0 * stub_dist + 2.0 * obs_buf, 48.0});
    const double row1_top =
        SnapOutward(row0_pad_b + tier_gap_y, safe_grid_snap, false);
    for (std::size_t ci : row1_idxs) {
      const auto& comp = comp_infos[ci];
      double dy = SnapOutward(row1_top - comp.pad_t, safe_grid_snap, false);
      if (!std::isfinite(dy)) {
        dy = 0.0;
      }
      comp_dy[ci] = dy;
    }
  }

  for (std::size_t ci = 0; ci < comp_infos.size(); ++ci) {
    const auto& comp = comp_infos[ci];
    const double dx = comp_dx[ci];
    const double dy = comp_dy[ci];
    for (const auto& kv : comp.local_rects) {
      const Rect sr{kv.second.l + dx, kv.second.t + dy,
                    kv.second.r + dx, kv.second.b + dy};
      ctx->shifted_ctrl_rects.emplace_back(kv.first, sr);
      ctx->final_rects[kv.first] = sr;
    }
    for (const auto& rkv : comp.local_routes) {
      std::vector<Point> pts = rkv.second;
      for (Point& pt : pts) {
        pt.x += dx;
        pt.y += dy;
      }
      ctx->shifted_ctrl_routes.emplace_back(rkv.first, std::move(pts));
    }
  }
}

bool LayoutSingleRegionControlZone(HybridLayoutContext* ctx,
                                   const RemainingControlSubgraph& rem) {
  const double safe_grid_snap = ctx->params.safe_grid_snap;
  const double obs_buf = ctx->params.obs_buf;
  const double safe_row_gap = ctx->params.safe_row_gap;
  const double stub_dist = ctx->params.stub_dist;
  const double track_step = ctx->params.track_step;
  const double track_pitch = ctx->params.track_pitch;

  ctx->ctrl_res = ComputeLayeredLayout(rem.blocks, ctx->rem_ctrl_conns,
                                       rem.hints, ctx->ctrl_cfg,
                                       rem.edge_hints, rem.areas);
  if (ctx->ctrl_res.skipped_due_to_budget) {
    return false;
  }

  for (const auto& pu : ctx->ctrl_res.block_updated_pins) {
    auto it = ctx->working_blocks.find(pu.first);
    if (it != ctx->working_blocks.end()) {
      it->second.pins = pu.second;
    }
  }

  std::unordered_map<Id, Rect> local_ctrl_rects;
  for (const auto& kv : rem.blocks) {
    local_ctrl_rects.emplace(kv.first, kv.second.rect);
  }
  for (const auto& kv : ctx->ctrl_res.block_rects) {
    local_ctrl_rects[kv.first] = kv.second;
  }
  ctx->shifted_ctrl_rects = ctx->ctrl_res.block_rects;
  ctx->shifted_ctrl_routes = ctx->ctrl_res.layered_routes;
  ctx->shifted_ctrl_areas = ctx->ctrl_res.area_rects;

  // Compute cross-domain anchor alignment deltas between phys anchors and
  // their connected remaining control pins using safe .find() lookups.
  double phys_anchor_x_sum = 0.0;
  double ctrl_anchor_x_sum = 0.0;
  std::size_t cross_pair_cnt = 0;

  for (Id cid : ctx->cross_conn_ids) {
    const Conn& c = ctx->conns.at(cid);
    const bool s_phys = ctx->phys_block_set.count(c.src) > 0;
    const bool d_phys = ctx->phys_block_set.count(c.dst) > 0;
    const bool s_rem = ctx->rem_ctrl_set.count(c.src) > 0;
    const bool d_rem = ctx->rem_ctrl_set.count(c.dst) > 0;
    const auto s_wb = ctx->working_blocks.find(c.src);
    const auto d_wb = ctx->working_blocks.find(c.dst);
    if (s_wb == ctx->working_blocks.end() ||
        d_wb == ctx->working_blocks.end()) {
      continue;
    }
    if (s_phys && d_rem) {
      const auto p_it = ctx->final_rects.find(c.src);
      const auto c_it = local_ctrl_rects.find(c.dst);
      const Pin* sp = FindPinPtr(s_wb->second, c.sp);
      const Pin* dp = FindPinPtr(d_wb->second, c.dp);
      if (sp && dp && p_it != ctx->final_rects.end() &&
          c_it != local_ctrl_rects.end()) {
        const Point pa = PinPosition(p_it->second, *sp);
        const Point pb = PinPosition(c_it->second, *dp);
        if (std::isfinite(pa.x) && std::isfinite(pb.x)) {
          phys_anchor_x_sum += pa.x;
          ctrl_anchor_x_sum += pb.x;
          ++cross_pair_cnt;
        }
      }
    } else if (s_rem && d_phys) {
      const auto p_it = ctx->final_rects.find(c.dst);
      const auto c_it = local_ctrl_rects.find(c.src);
      const Pin* sp = FindPinPtr(s_wb->second, c.sp);
      const Pin* dp = FindPinPtr(d_wb->second, c.dp);
      if (sp && dp && p_it != ctx->final_rects.end() &&
          c_it != local_ctrl_rects.end()) {
        const Point pa = PinPosition(p_it->second, *dp);
        const Point pb = PinPosition(c_it->second, *sp);
        if (std::isfinite(pa.x) && std::isfinite(pb.x)) {
          phys_anchor_x_sum += pa.x;
          ctrl_anchor_x_sum += pb.x;
          ++cross_pair_cnt;
        }
      }
    }
  }

  double ctrl_pad_t = std::numeric_limits<double>::max();
  bool has_ctrl_movable = false;
  for (const auto& kv : ctx->shifted_ctrl_rects) {
    const Rect pbox = MakePaddedBox(kv.second, ctx->GetHint(kv.first), obs_buf);
    if (FiniteRect(pbox)) {
      ctrl_pad_t = std::min(ctrl_pad_t, pbox.t);
      has_ctrl_movable = true;
    }
  }
  for (const auto& akv : ctx->shifted_ctrl_areas) {
    if (FiniteRect(akv.second)) {
      ctrl_pad_t = std::min(ctrl_pad_t, akv.second.t);
    }
  }

  if (has_ctrl_movable) {
    double shift_x = 0.0;
    if (cross_pair_cnt > 0) {
      const double mx_phys =
          phys_anchor_x_sum / static_cast<double>(cross_pair_cnt);
      const double mx_ctrl =
          ctrl_anchor_x_sum / static_cast<double>(cross_pair_cnt);
      const double raw_dx = mx_phys - mx_ctrl;
      if (std::isfinite(raw_dx)) {
        shift_x = SnapVal(raw_dx, safe_grid_snap);
      }
    }

    // Compute exact post-shift_x horizontal exit intervals and pack them
    // using actual track_step so corridor height matches Step 5 demand.
    std::vector<std::pair<double, double>> post_shift_intervals;
    for (Id cid : ctx->cross_conn_ids) {
      const Conn& c = ctx->conns.at(cid);
      const bool s_phys = ctx->phys_block_set.count(c.src) > 0;
      const bool d_phys = ctx->phys_block_set.count(c.dst) > 0;
      const bool s_rem = ctx->rem_ctrl_set.count(c.src) > 0;
      const bool d_rem = ctx->rem_ctrl_set.count(c.dst) > 0;
      if (!((s_phys && d_rem) || (s_rem && d_phys))) {
        continue;
      }
      const auto s_wb = ctx->working_blocks.find(c.src);
      const auto d_wb = ctx->working_blocks.find(c.dst);
      if (s_wb == ctx->working_blocks.end() ||
          d_wb == ctx->working_blocks.end()) {
        continue;
      }
      const Pin* sp = FindPinPtr(s_wb->second, c.sp);
      const Pin* dp = FindPinPtr(d_wb->second, c.dp);
      if (!sp || !dp) {
        continue;
      }
      Rect sr{};
      Rect dr{};
      if (s_rem) {
        const auto cit = local_ctrl_rects.find(c.src);
        if (cit == local_ctrl_rects.end()) {
          continue;
        }
        sr = {cit->second.l + shift_x, cit->second.t,
              cit->second.r + shift_x, cit->second.b};
      } else {
        const auto fit = ctx->final_rects.find(c.src);
        if (fit == ctx->final_rects.end()) {
          continue;
        }
        sr = fit->second;
      }
      if (d_rem) {
        const auto cit = local_ctrl_rects.find(c.dst);
        if (cit == local_ctrl_rects.end()) {
          continue;
        }
        dr = {cit->second.l + shift_x, cit->second.t,
              cit->second.r + shift_x, cit->second.b};
      } else {
        const auto fit = ctx->final_rects.find(c.dst);
        if (fit == ctx->final_rects.end()) {
          continue;
        }
        dr = fit->second;
      }
      const Point ae = StepFromPin(PinPosition(sr, *sp),
                                   PrimaryPinDir(sp->dirs), stub_dist);
      const Point be = StepFromPin(PinPosition(dr, *dp),
                                   PrimaryPinDir(dp->dirs), stub_dist);
      if (std::isfinite(ae.x) && std::isfinite(be.x)) {
        post_shift_intervals.emplace_back(std::min(ae.x, be.x),
                                          std::max(ae.x, be.x));
      }
    }

    const std::size_t peak_tracks =
        ComputePeakIntervalTracks(&post_shift_intervals, track_step);
    const double corridor_h = std::max(
        {safe_row_gap,
         2.0 * stub_dist + 2.0 * obs_buf +
             static_cast<double>(peak_tracks + 1) * track_pitch,
         48.0});

    const double target_ctrl_top = ctx->upper_pad_b + corridor_h;
    double shift_y =
        SnapOutward(target_ctrl_top - ctrl_pad_t, safe_grid_snap, false);
    if (!std::isfinite(shift_y)) {
      shift_y = 0.0;
    }

    for (auto& kv : ctx->shifted_ctrl_rects) {
      kv.second.l += shift_x;
      kv.second.r += shift_x;
      kv.second.t += shift_y;
      kv.second.b += shift_y;
      ctx->final_rects[kv.first] = kv.second;
    }
    for (auto& akv : ctx->shifted_ctrl_areas) {
      akv.second.l += shift_x;
      akv.second.r += shift_x;
      akv.second.t += shift_y;
      akv.second.b += shift_y;
    }
    for (auto& rkv : ctx->shifted_ctrl_routes) {
      for (Point& pt : rkv.second) {
        pt.x += shift_x;
        pt.y += shift_y;
      }
    }
  }
  return true;
}

void ResolveControlZoneFixedObstacles(
    HybridLayoutContext* ctx,
    const std::unordered_map<Id, Id>& rem_ctrl_areas) {
  const double obs_buf = ctx->params.obs_buf;
  const double safe_area_pad = ctx->params.safe_area_pad;

  std::vector<Rect> fixed_obs_padded = ctx->locked_ctrl_padded;
  fixed_obs_padded.insert(fixed_obs_padded.end(),
                          ctx->upper_padded_obstacles.begin(),
                          ctx->upper_padded_obstacles.end());
  for (const auto& kv : ctx->docked_rects) {
    const Rect dp = MakePaddedBox(kv.second, ctx->GetHint(kv.first), obs_buf);
    if (FiniteRect(dp)) {
      fixed_obs_padded.push_back(dp);
    }
  }
  if (ctx->shifted_ctrl_rects.empty() || fixed_obs_padded.empty()) {
    return;
  }

  bool any_hit = false;
  for (const auto& kv : ctx->shifted_ctrl_rects) {
    const Rect pb = MakePaddedBox(kv.second, ctx->GetHint(kv.first), obs_buf);
    for (const Rect& fo : fixed_obs_padded) {
      if (PaddedBoxesOverlap(pb, fo)) {
        any_hit = true;
        break;
      }
    }
    if (any_hit) {
      break;
    }
  }
  if (!any_hit) {
    return;
  }

  std::vector<std::pair<Id, Rect>> padded_ctrl;
  padded_ctrl.reserve(ctx->shifted_ctrl_rects.size());
  for (const auto& kv : ctx->shifted_ctrl_rects) {
    padded_ctrl.emplace_back(
        kv.first, MakePaddedBox(kv.second, ctx->GetHint(kv.first), obs_buf));
  }
  const Rect prev_first_pad = padded_ctrl.front().second;
  const bool ctrl_tier1 = ResolvePartialLayoutAgainstFixedObstacles(
      &padded_ctrl, &ctx->shifted_ctrl_routes, fixed_obs_padded, ctx->cfg);
  std::unordered_map<Id, Rect> updated_ctrl;
  updated_ctrl.reserve(padded_ctrl.size());
  for (const auto& kv : padded_ctrl) {
    const Rect unwrapped =
        UnwrapPaddedRect(kv.second, ctx->GetHint(kv.first), obs_buf);
    updated_ctrl[kv.first] = unwrapped;
    ctx->final_rects[kv.first] = unwrapped;
  }
  for (auto& kv : ctx->shifted_ctrl_rects) {
    const auto uit = updated_ctrl.find(kv.first);
    if (uit != updated_ctrl.end()) {
      kv.second = uit->second;
    }
  }
  if (ctrl_tier1) {
    const double fix_dx = padded_ctrl.front().second.l - prev_first_pad.l;
    const double fix_dy = padded_ctrl.front().second.t - prev_first_pad.t;
    for (auto& akv : ctx->shifted_ctrl_areas) {
      akv.second.l += fix_dx;
      akv.second.r += fix_dx;
      akv.second.t += fix_dy;
      akv.second.b += fix_dy;
    }
  } else {
    ctx->shifted_ctrl_routes.clear();
    // Recompute lower area bounds bottom-up after Tier-2 per-block move.
    std::unordered_map<Id, Rect> area_bbox;
    for (Id cid : ctx->rem_ctrl_set) {
      const Id aid = ctx->GetHint(cid).area_id;
      if (aid == 0) {
        continue;
      }
      const auto frit = ctx->final_rects.find(cid);
      if (frit == ctx->final_rects.end() || !FiniteRect(frit->second)) {
        continue;
      }
      const Rect r = frit->second;
      auto abit = area_bbox.find(aid);
      if (abit == area_bbox.end()) {
        area_bbox.emplace(aid, r);
      } else {
        abit->second.l = std::min(abit->second.l, r.l);
        abit->second.t = std::min(abit->second.t, r.t);
        abit->second.r = std::max(abit->second.r, r.r);
        abit->second.b = std::max(abit->second.b, r.b);
      }
    }
    for (int depth = 0; depth < 4; ++depth) {
      for (const auto& akv : rem_ctrl_areas) {
        const auto cit = area_bbox.find(akv.first);
        if (cit == area_bbox.end()) {
          continue;
        }
        const Rect padded_c = cit->second.Pad(safe_area_pad);
        auto pit = area_bbox.find(akv.second);
        if (pit == area_bbox.end()) {
          area_bbox.emplace(akv.second, padded_c);
        } else {
          pit->second.l = std::min(pit->second.l, padded_c.l);
          pit->second.t = std::min(pit->second.t, padded_c.t);
          pit->second.r = std::max(pit->second.r, padded_c.r);
          pit->second.b = std::max(pit->second.b, padded_c.b);
        }
      }
    }
    for (auto& akv : ctx->shifted_ctrl_areas) {
      const auto abit = area_bbox.find(akv.first);
      if (abit != area_bbox.end()) {
        akv.second = abit->second.Pad(safe_area_pad);
      }
    }
  }
}

}  // namespace

bool ArrangeControlLowerZone(HybridLayoutContext* ctx,
                             std::size_t spare_nodes) {
  RemainingControlSubgraph rem = CollectRemainingControlSubgraph(ctx);
  ctx->corridor_lo_y = ctx->upper_pad_b;
  ctx->corridor_hi_y = ctx->upper_pad_b;
  if (rem.blocks.empty()) {
    return true;
  }

  std::vector<Id> rem_ids;
  const std::vector<std::vector<Id>> ctrl_comps =
      PartitionControlWeakComponents(rem, ctx->rem_ctrl_conns, &rem_ids);

  bool eligible_multi_comp = (ctrl_comps.size() >= 2 && rem.areas.empty());
  if (eligible_multi_comp) {
    for (Id bid : rem_ids) {
      const BlockLayoutHint ch = ctx->GetHint(bid);
      if (ch.locked || ch.area_id != 0) {
        eligible_multi_comp = false;
        break;
      }
    }
  }

  if (eligible_multi_comp) {
    std::vector<CompPlacementInfo> comp_infos;
    comp_infos.reserve(ctrl_comps.size());
    for (const std::vector<Id>& comp : ctrl_comps) {
      // Each independent component is unlocked and has no Area proxies.
      // A previous component's virtual vertices consume our shared spare.
      const std::size_t rem_spare =
          spare_nodes > ctx->ctrl_res.dummy_node_count
              ? spare_nodes - ctx->ctrl_res.dummy_node_count
              : 0;
      ctx->ctrl_cfg.max_total_nodes_budget = comp.size() + rem_spare;
      CompPlacementInfo ci;
      if (!LayoutSingleControlComponent(ctx, rem, comp, &ci)) {
        return false;
      }
      comp_infos.push_back(std::move(ci));
    }
    PackMultiComponentControlRows(ctx, comp_infos);
  } else {
    ctx->ctrl_cfg.max_total_nodes_budget = spare_nodes;
    for (const auto& kv : rem.hints) {
      if (!kv.second.locked) ++ctx->ctrl_cfg.max_total_nodes_budget;
    }
    if (!LayoutSingleRegionControlZone(ctx, rem)) {
      return false;
    }
  }

  ResolveControlZoneFixedObstacles(ctx, rem.areas);

  // Derive final corridor bounds after all lower shifts & obstacle resolution.
  const double obs_buf = ctx->params.obs_buf;
  const double stub_dist = ctx->params.stub_dist;
  double final_ctrl_pad_t = std::numeric_limits<double>::max();
  bool has_final_ctrl = false;
  for (const auto& kv : ctx->shifted_ctrl_rects) {
    const Rect pbox = MakePaddedBox(kv.second, ctx->GetHint(kv.first), obs_buf);
    if (FiniteRect(pbox)) {
      final_ctrl_pad_t = std::min(final_ctrl_pad_t, pbox.t);
      has_final_ctrl = true;
    }
  }
  if (has_final_ctrl) {
    ctx->corridor_lo_y = ctx->upper_pad_b + stub_dist;
    ctx->corridor_hi_y = final_ctrl_pad_t - stub_dist;
  }
  return true;
}

}  // namespace hybrid_detail
}  // namespace localroute
