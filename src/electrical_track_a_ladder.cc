// Track A electrical placer: power-electronics ladder and return-rail spine
// alignment for compact physical topologies with a dominant ground/return net.
// See docs/guide/09_electrical_and_hybrid_layout.md

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "electrical_layout_internal.h"
#include "electrical_placement_solvers.h"

namespace localroute {
namespace electrical_detail {

// Track A: Power Electronics Ladder / Spine Alignment.
bool TryPlaceLadderTrackA(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<EquipotentialNet>& nets, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects, Rect orig_bbox, bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out) {
  // Track A targets compact power-electronics ladders; tiny or oversized
  // subgraphs fall through to Track B sparse PivotMDS + VPSC2D.
  if (movable_ids.size() < 3 || movable_ids.size() > cfg.ladder_max_blocks) {
    return false;
  }

  auto get_hint = [&](Id bid) -> BlockLayoutHint {
    const auto it = hints.find(bid);
    return (it != hints.end()) ? it->second : BlockLayoutHint{};
  };

  std::unordered_map<Id, std::size_t> id_to_idx;
  id_to_idx.reserve(movable_ids.size());
  for (std::size_t i = 0; i < movable_ids.size(); ++i) {
    id_to_idx.emplace(movable_ids[i], i);
  }

  // Locate return / ground rail net.
  std::size_t return_rail_idx = nets.size();
  std::size_t best_rail_size = 0;
  for (std::size_t ni = 0; ni < nets.size(); ++ni) {
    if (!nets[ni].is_rail) {
      continue;
    }
    if (nets[ni].is_ground_rail) {
      return_rail_idx = ni;
      break;
    }
    if (!nets[ni].is_power_rail && nets[ni].terminals.size() > best_rail_size) {
      best_rail_size = nets[ni].terminals.size();
      return_rail_idx = ni;
    }
  }
  if (return_rail_idx >= nets.size()) {
    return false;
  }

  const std::size_t n = movable_ids.size();
  std::vector<bool> touches_return(n, false);
  std::vector<bool> touches_power(n, false);
  std::vector<bool> is_rail_ref(n, false);
  std::vector<bool> is_source_blk(n, false);
  for (std::size_t i = 0; i < n; ++i) {
    const BlockLayoutHint h = get_hint(movable_ids[i]);
    if (h.electrical_role == ElectricalRole::kIsolationBarrier) {
      return false;
    }
    if (h.electrical_role == ElectricalRole::kGroundRef ||
        h.electrical_role == ElectricalRole::kPowerRail) {
      is_rail_ref[i] = true;
    }
    if (h.electrical_role == ElectricalRole::kSource) {
      is_source_blk[i] = true;
    }
  }

  std::vector<std::vector<std::size_t>> blk_nonrail_nets(n);
  std::vector<std::vector<std::size_t>> net_blks(nets.size());
  for (std::size_t ni = 0; ni < nets.size(); ++ni) {
    std::vector<std::size_t> seen_b;
    for (const TerminalRef& tr : nets[ni].terminals) {
      const auto it = id_to_idx.find(tr.block_id);
      if (it == id_to_idx.end()) {
        continue;
      }
      seen_b.push_back(it->second);
    }
    std::sort(seen_b.begin(), seen_b.end());
    seen_b.erase(std::unique(seen_b.begin(), seen_b.end()), seen_b.end());
    net_blks[ni] = seen_b;
    if (ni == return_rail_idx) {
      for (std::size_t b : seen_b) {
        touches_return[b] = true;
      }
    } else if (nets[ni].is_power_rail) {
      for (std::size_t b : seen_b) {
        touches_power[b] = true;
      }
    } else if (!nets[ni].is_rail) {
      for (std::size_t b : seen_b) {
        blk_nonrail_nets[b].push_back(ni);
      }
    }
  }

  std::size_t power_bridge_cnt = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (touches_power[i] && !is_source_blk[i] && !is_rail_ref[i]) {
      ++power_bridge_cnt;
    }
  }
  if (power_bridge_cnt >= 2) {
    return false;
  }

  auto is_vertical_shunt_source = [&](std::size_t idx) -> bool {
    if (!is_source_blk[idx] || is_rail_ref[idx] || !touches_return[idx] ||
        blk_nonrail_nets[idx].size() != 1) {
      return false;
    }
    const Id bid = movable_ids[idx];
    const auto bit = blocks.find(bid);
    if (bit == blocks.end()) {
      return false;
    }
    bool saw_phys_pin = false;
    auto check_net_pins = [&](std::size_t ni) -> bool {
      for (const TerminalRef& tr : nets[ni].terminals) {
        if (tr.block_id != bid) {
          continue;
        }
        const Pin* p = FindPinPtr(bit->second, tr.pin_id);
        if (!p) {
          return false;
        }
        if ((p->dirs & (kLeft | kRight)) != 0 ||
            (p->dirs & (kUp | kDown)) == 0) {
          return false;
        }
        saw_phys_pin = true;
      }
      return true;
    };
    return check_net_pins(blk_nonrail_nets[idx][0]) &&
           check_net_pins(return_rail_idx) && saw_phys_pin;
  };

  std::vector<bool> is_shunt(n, false);
  std::size_t shunt_cnt = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (!is_source_blk[i] && !is_rail_ref[i] && touches_return[i] &&
        blk_nonrail_nets[i].size() == 1) {
      is_shunt[i] = true;
      ++shunt_cnt;
    }
  }
  std::vector<std::size_t> vert_source_shunts;
  for (std::size_t i = 0; i < n; ++i) {
    if (!is_shunt[i] && is_vertical_shunt_source(i)) {
      vert_source_shunts.push_back(i);
    }
  }
  if (!vert_source_shunts.empty()) {
    std::size_t rem_non_shunt = 0;
    for (std::size_t i = 0; i < n; ++i) {
      if (!is_shunt[i] && !is_rail_ref[i] &&
          std::find(vert_source_shunts.begin(), vert_source_shunts.end(), i) ==
              vert_source_shunts.end()) {
        ++rem_non_shunt;
      }
    }
    if (rem_non_shunt >= 2) {
      for (std::size_t idx : vert_source_shunts) {
        is_shunt[idx] = true;
        ++shunt_cnt;
      }
    }
  }
  if (shunt_cnt == 0) {
    return false;
  }

  std::vector<std::vector<std::size_t>> spine_adj(n);
  for (std::size_t ni = 0; ni < nets.size(); ++ni) {
    if (nets[ni].is_rail) {
      continue;
    }
    const auto& members = net_blks[ni];
    for (std::size_t a = 0; a < members.size(); ++a) {
      const std::size_t u = members[a];
      if (is_shunt[u] || is_rail_ref[u]) {
        continue;
      }
      for (std::size_t b = a + 1; b < members.size(); ++b) {
        const std::size_t v = members[b];
        if (is_shunt[v] || is_rail_ref[v]) {
          continue;
        }
        spine_adj[u].push_back(v);
        spine_adj[v].push_back(u);
      }
    }
  }
  for (auto& nbrs : spine_adj) {
    std::sort(nbrs.begin(), nbrs.end());
    nbrs.erase(std::unique(nbrs.begin(), nbrs.end()), nbrs.end());
  }

  std::vector<std::size_t> seeds;
  for (std::size_t i = 0; i < n; ++i) {
    if (is_source_blk[i] && !is_shunt[i]) {
      seeds.push_back(i);
    }
  }
  if (seeds.empty()) {
    std::vector<bool> attached_to_source_shunt(n, false);
    for (std::size_t i = 0; i < n; ++i) {
      if (!is_source_blk[i] || !is_shunt[i] || blk_nonrail_nets[i].empty()) {
        continue;
      }
      const std::size_t net_idx = blk_nonrail_nets[i][0];
      for (std::size_t m_idx : net_blks[net_idx]) {
        if (!is_shunt[m_idx] && !is_rail_ref[m_idx]) {
          attached_to_source_shunt[m_idx] = true;
        }
      }
    }
    for (std::size_t i = 0; i < n; ++i) {
      if (attached_to_source_shunt[i] && spine_adj[i].size() <= 1) {
        seeds.push_back(i);
      }
    }
    if (seeds.empty()) {
      for (std::size_t i = 0; i < n; ++i) {
        if (attached_to_source_shunt[i]) {
          seeds.push_back(i);
        }
      }
    }
  }
  if (seeds.empty()) {
    for (std::size_t i = 0; i < n; ++i) {
      if (!is_shunt[i] && !is_rail_ref[i] && spine_adj[i].size() == 1) {
        seeds.push_back(i);
      }
    }
  }
  if (seeds.empty()) {
    for (std::size_t i = 0; i < n; ++i) {
      if (!is_shunt[i] && !is_rail_ref[i] && !spine_adj[i].empty()) {
        seeds.push_back(i);
      }
    }
  }
  if (seeds.empty()) {
    return false;
  }

  std::vector<std::size_t> best_spine;
  std::vector<std::size_t> cur_path;
  std::vector<bool> on_path(n, false);
  std::size_t dfs_steps = 0;
  constexpr std::size_t kMaxDfsSteps = 8000;

  auto dfs_longest = [&](auto& self, std::size_t u) -> void {
    if (++dfs_steps > kMaxDfsSteps) {
      return;
    }
    on_path[u] = true;
    cur_path.push_back(u);
    if (cur_path.size() > best_spine.size()) {
      best_spine = cur_path;
    }
    for (std::size_t v : spine_adj[u]) {
      if (!on_path[v]) {
        self(self, v);
      }
    }
    cur_path.pop_back();
    on_path[u] = false;
  };

  for (std::size_t s : seeds) {
    dfs_longest(dfs_longest, s);
    if (dfs_steps > kMaxDfsSteps) {
      break;
    }
  }
  if (best_spine.size() < 2) {
    return false;
  }

  const std::size_t m = best_spine.size();
  auto find_shared_net = [&](std::size_t u, std::size_t v) -> std::size_t {
    for (std::size_t nu : blk_nonrail_nets[u]) {
      for (std::size_t nv : blk_nonrail_nets[v]) {
        if (nu == nv) {
          return nu;
        }
      }
    }
    return nets.size();
  };

  std::unordered_map<std::size_t, std::size_t> net_to_slot;
  const std::size_t kHeadSlot = m;
  for (std::size_t i = 0; i + 1 < m; ++i) {
    const std::size_t snet = find_shared_net(best_spine[i], best_spine[i + 1]);
    if (snet < nets.size()) {
      net_to_slot[snet] = i;
    }
  }
  for (std::size_t nu : blk_nonrail_nets[best_spine.back()]) {
    if (!net_to_slot.count(nu)) {
      net_to_slot[nu] = m - 1;
    }
  }
  for (std::size_t nu : blk_nonrail_nets[best_spine.front()]) {
    if (!net_to_slot.count(nu)) {
      net_to_slot[nu] = kHeadSlot;
    }
  }

  std::vector<std::vector<std::size_t>> slot_shunts(m);
  std::vector<std::size_t> head_shunts;
  std::size_t attached_shunt_cnt = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (!is_shunt[i] || blk_nonrail_nets[i].empty()) {
      continue;
    }
    const auto sit = net_to_slot.find(blk_nonrail_nets[i][0]);
    if (sit != net_to_slot.end()) {
      if (sit->second == kHeadSlot) {
        head_shunts.push_back(i);
      } else {
        slot_shunts[sit->second].push_back(i);
      }
      ++attached_shunt_cnt;
    }
  }
  if (attached_shunt_cnt == 0) {
    return false;
  }

  std::size_t covered_cnt = m + attached_shunt_cnt;
  for (std::size_t i = 0; i < n; ++i) {
    if (is_rail_ref[i]) {
      ++covered_cnt;
    }
  }
  if (covered_cnt * 100 < n * 65) {
    return false;
  }

  auto shunt_role_rank = [&](std::size_t idx) -> int {
    if (is_source_blk[idx]) {
      return 0;
    }
    const Id bid = movable_ids[idx];
    const BlockLayoutHint h = get_hint(bid);
    if (h.electrical_role == ElectricalRole::kLoad) {
      return 3;
    }
    if (h.electrical_role == ElectricalRole::kSensor) {
      return 1;
    }
    const auto bit = blocks.find(bid);
    if (bit != blocks.end() && bit->second.pins.size() > 2) {
      return 1;
    }
    return 2;
  };
  auto sort_shunt_list = [&](std::vector<std::size_t>& sl) {
    std::sort(sl.begin(), sl.end(), [&](std::size_t a, std::size_t b) -> bool {
      const int ra_rank = shunt_role_rank(a);
      const int rb_rank = shunt_role_rank(b);
      if (ra_rank != rb_rank) {
        return ra_rank < rb_rank;
      }
      const Rect& ra = blocks.at(movable_ids[a]).rect;
      const Rect& rb = blocks.at(movable_ids[b]).rect;
      const double xa = 0.5 * (ra.l + ra.r);
      const double xb = 0.5 * (rb.l + rb.r);
      if (OrderedDoubleLess(xa, xb)) return true;
      if (OrderedDoubleLess(xb, xa)) return false;
      return movable_ids[a] < movable_ids[b];
    });
  };
  sort_shunt_list(head_shunts);
  for (auto& sl : slot_shunts) {
    sort_shunt_list(sl);
  }

  const double obs_buf = std::max(0.0, cfg.obstacle_buffer);
  const double series_gap =
      std::max(std::min(cfg.base_col_gap, 36.0), 2.0 * obs_buf + 20.0);
  const double spine_shunt_gap = std::max(2.0 * obs_buf + 12.0, 24.0);
  const double shunt_gap =
      std::max(cfg.wire_channel_step + 16.0, 2.0 * obs_buf + 20.0);
  const double row_gap = std::max(cfg.row_gap, 2.0 * obs_buf + 32.0);
  const double stub_dist =
      std::max({cfg.corridor_end_clearance, obs_buf + 4.0,
                cfg.grid_snap > 0.0 ? cfg.grid_snap : 5.0});
  const double track_step = std::max(8.0, cfg.wire_channel_step);

  auto spine_pin_y_offset = [&](Id bid, double ht) -> double {
    const auto bit = blocks.find(bid);
    if (bit == blocks.end()) {
      return 0.5 * ht;
    }
    double sum_y = 0.0;
    std::size_t cnt = 0;
    for (const Pin& p : bit->second.pins) {
      const unsigned pdir = PrimaryPinDir(p.dirs);
      if (pdir == kLeft || pdir == kRight) {
        sum_y += p.y * ht;
        ++cnt;
      }
    }
    return cnt > 0 ? (sum_y / static_cast<double>(cnt)) : (0.5 * ht);
  };

  double max_spine_above = 0.0;
  double max_spine_below = 0.0;
  for (std::size_t u : best_spine) {
    const Id bid = movable_ids[u];
    const Rect& r = blocks.at(bid).rect;
    const BlockLayoutHint h = get_hint(bid);
    const double raw_bh = r.b - r.t;
    const double bh = std::max(1.0, std::isfinite(raw_bh) ? raw_bh : 1.0);
    const double py_off = spine_pin_y_offset(bid, bh);
    max_spine_above = std::max(max_spine_above, py_off + h.label_top_pad);
    max_spine_below =
        std::max(max_spine_below, (bh - py_off) + h.label_bottom_pad);
  }
  const double spine_axis_y = SnapVal(max_spine_above, cfg.grid_snap);
  double max_shunt_top_pad = 0.0;
  for (std::size_t su : head_shunts) {
    max_shunt_top_pad =
        std::max(max_shunt_top_pad, get_hint(movable_ids[su]).label_top_pad);
  }
  for (const auto& sl : slot_shunts) {
    for (std::size_t su : sl) {
      max_shunt_top_pad =
          std::max(max_shunt_top_pad, get_hint(movable_ids[su]).label_top_pad);
    }
  }
  const double shunt_row_top =
      SnapVal(spine_axis_y + max_spine_below + row_gap + max_shunt_top_pad,
              cfg.grid_snap);

  std::vector<std::pair<Id, Rect>> placed;
  placed.reserve(n);
  std::vector<bool> is_placed(n, false);
  double cursor_x = 0.0;
  double max_shunt_bottom = shunt_row_top;
  double max_shunt_raw_bottom = shunt_row_top;
  double max_shunt_bottom_pad = 0.0;
  bool has_anchor_shunt_pin_x = false;
  double anchor_shunt_pin_x = 0.0;
  auto record_return_pin_x = [&](std::size_t idx, const Rect& r) {
    if (!touches_return[idx]) {
      return;
    }
    const Id bid = movable_ids[idx];
    for (const TerminalRef& tr : nets[return_rail_idx].terminals) {
      if (tr.block_id == bid) {
        if (const Pin* rp = FindPinPtr(blocks.at(bid), tr.pin_id)) {
          const double px = PinPosition(r, *rp).x;
          if (!has_anchor_shunt_pin_x || px < anchor_shunt_pin_x) {
            anchor_shunt_pin_x = px;
            has_anchor_shunt_pin_x = true;
          }
          break;
        }
      }
    }
  };

  auto place_shunt_group = [&](const std::vector<std::size_t>& group,
                               double trail_gap) {
    if (group.empty()) {
      return;
    }
    double sx = cursor_x;
    for (std::size_t si = 0; si < group.size(); ++si) {
      const std::size_t su = group[si];
      const Id sbid = movable_ids[su];
      const Rect& sorig = blocks.at(sbid).rect;
      const BlockLayoutHint sh = get_hint(sbid);
      const double raw_sw = sorig.r - sorig.l;
      const double raw_sht = sorig.b - sorig.t;
      const double sw = std::max(1.0, std::isfinite(raw_sw) ? raw_sw : 1.0);
      const double sht = std::max(1.0, std::isfinite(raw_sht) ? raw_sht : 1.0);
      const double snl = SnapVal(sx + sh.label_left_pad, cfg.grid_snap);
      const double snt = shunt_row_top;
      const Rect srect{snl, snt, snl + sw, snt + sht};
      placed.emplace_back(sbid, srect);
      is_placed[su] = true;
      record_return_pin_x(su, srect);
      max_shunt_bottom =
          std::max(max_shunt_bottom, snt + sht + sh.label_bottom_pad);
      max_shunt_raw_bottom = std::max(max_shunt_raw_bottom, snt + sht);
      max_shunt_bottom_pad =
          std::max(max_shunt_bottom_pad, sh.label_bottom_pad);
      sx = snl + sw + sh.label_right_pad + shunt_gap;
    }
    cursor_x = sx - shunt_gap + trail_gap;
  };

  place_shunt_group(head_shunts, spine_shunt_gap);

  for (std::size_t i = 0; i < m; ++i) {
    const std::size_t u = best_spine[i];
    const Id bid = movable_ids[u];
    const Rect& orig = blocks.at(bid).rect;
    const BlockLayoutHint h = get_hint(bid);
    const double raw_w = orig.r - orig.l;
    const double raw_ht = orig.b - orig.t;
    const double w = std::max(1.0, std::isfinite(raw_w) ? raw_w : 1.0);
    const double ht = std::max(1.0, std::isfinite(raw_ht) ? raw_ht : 1.0);
    const double nl = SnapVal(cursor_x + h.label_left_pad, cfg.grid_snap);
    const double py_off = spine_pin_y_offset(bid, ht);
    const double nt = spine_axis_y - py_off;
    const Rect spine_rect{nl, nt, nl + w, nt + ht};
    placed.emplace_back(bid, spine_rect);
    is_placed[u] = true;
    record_return_pin_x(u, spine_rect);
    double edge_label_gap = 0.0;
    if (i + 1 < m) {
      const Id next_bid = movable_ids[best_spine[i + 1]];
      for (const auto& ckv : conns) {
        const Conn& c = ckv.second;
        if ((c.src == bid && c.dst == next_bid) ||
            (c.src == next_bid && c.dst == bid)) {
          const auto ehit = edge_hints.find(c.id);
          if (ehit != edge_hints.end() &&
              std::isfinite(ehit->second.label_width) &&
              ehit->second.label_width > 0.0) {
            edge_label_gap =
                std::max(edge_label_gap, ehit->second.label_width + 32.0);
          }
        }
      }
    }
    const double next_gap = std::max(
        slot_shunts[i].empty() ? series_gap : spine_shunt_gap, edge_label_gap);
    cursor_x = nl + w + h.label_right_pad + next_gap;

    const double trail_gap = (i + 1 < m) ? spine_shunt_gap : series_gap;
    place_shunt_group(slot_shunts[i], trail_gap);
  }

  double extra_x = 0.0;
  const double top_drop = std::max(0.0, shunt_row_top - spine_axis_y);
  const double bottom_drop =
      std::max(top_drop, max_shunt_bottom_pad + stub_dist + obs_buf);
  const double sym_bus_y =
      SnapValOutward(max_shunt_raw_bottom + bottom_drop, cfg.grid_snap, false);
  const double extra_top =
      std::max(max_shunt_bottom + 2.0 * stub_dist + track_step,
               sym_bus_y + stub_dist + obs_buf);
  for (std::size_t i = 0; i < n; ++i) {
    if (is_placed[i]) {
      continue;
    }
    const Id bid = movable_ids[i];
    const Rect& orig = blocks.at(bid).rect;
    const BlockLayoutHint h = get_hint(bid);
    const double raw_w = orig.r - orig.l;
    const double raw_ht = orig.b - orig.t;
    const double w = std::max(1.0, std::isfinite(raw_w) ? raw_w : 1.0);
    const double ht = std::max(1.0, std::isfinite(raw_ht) ? raw_ht : 1.0);
    double nl = SnapVal(extra_x + h.label_left_pad, cfg.grid_snap);
    if (h.electrical_role == ElectricalRole::kGroundRef &&
        has_anchor_shunt_pin_x) {
      double gnd_pin_x_off = 0.5 * w;
      const auto bit = blocks.find(bid);
      if (bit != blocks.end() && !bit->second.pins.empty()) {
        gnd_pin_x_off = bit->second.pins.front().x * w;
      }
      const double aligned_nl = anchor_shunt_pin_x - gnd_pin_x_off;
      if (aligned_nl >= extra_x + h.label_left_pad - 1e-6) {
        nl = aligned_nl;
      }
    }
    const double nt = SnapVal(extra_top + h.label_top_pad, cfg.grid_snap);
    placed.emplace_back(bid, Rect{nl, nt, nl + w, nt + ht});
    extra_x = nl + w + h.label_right_pad + series_gap;
  }

  RemoveOverlapsVpsc2D(&placed, hints, cfg, true);

  electrical_detail::RecenterPlacedBlocks(&placed, orig_bbox, has_orig_bbox,
                                          cfg.grid_snap);

  if (!locked_rects.empty()) {
    (void)ResolvePartialLayoutAgainstFixedObstacles(&placed, nullptr,
                                                    locked_rects, cfg);
  }
  *placed_blocks_out = std::move(placed);
  return true;
}

}  // namespace electrical_detail
}  // namespace localroute
