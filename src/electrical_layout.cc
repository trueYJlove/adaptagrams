#include "localroute/electrical_layout.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "busbar_sld_layout.h"
#include "electrical_layout_internal.h"
#include "electrical_placement_solvers.h"
#include "geometry_utils.h"
#include "localroute/spatial_grid_index.h"

namespace localroute {
namespace {

using electrical_detail::FindPinPtr;
using electrical_detail::IsNonElectricalPhysicalDomain;
using electrical_detail::OrderedDoubleLess;
using electrical_detail::PrimaryPinDir;
using electrical_detail::RemoveOverlapsVpsc2D;
using electrical_detail::SnapVal;
using electrical_detail::SnapValOutward;

std::vector<Pin> ApplyPhysicalPose(const std::vector<Pin>& pins,
                                   bool orig_flipped, int orig_qt,
                                   bool target_flipped, int target_qt) {
  const int norm_orig = ((orig_qt % 4) + 4) % 4;
  const int norm_target = ((target_qt % 4) + 4) % 4;
  if (orig_flipped == target_flipped && norm_orig == norm_target) {
    return pins;
  }
  std::vector<Pin> cur = pins;
  const int undo_cw = (4 - norm_orig) % 4;
  for (int t = 0; t < undo_cw; ++t) {
    cur = TransformPhysicalBlockPins(cur, /*clockwise=*/true, false);
  }
  if (orig_flipped) {
    cur = TransformPhysicalBlockPins(cur, false, /*flip_horizontal=*/true);
  }
  if (target_flipped) {
    cur = TransformPhysicalBlockPins(cur, false, /*flip_horizontal=*/true);
  }
  for (int t = 0; t < norm_target; ++t) {
    cur = TransformPhysicalBlockPins(cur, /*clockwise=*/true, false);
  }
  return cur;
}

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

void ReassignHubPhysicalPorts(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, Rect>& final_rects,
    std::unordered_map<Id, Block>* working_blocks,
    LayoutResult* result) {
  if (!working_blocks || !result || movable_ids.empty()) {
    return;
  }
  auto get_hint = [&](Id bid) -> BlockLayoutHint {
    const auto it = hints.find(bid);
    return (it != hints.end()) ? it->second : BlockLayoutHint{};
  };

  std::unordered_map<Id, std::vector<const Conn*>> inc;
  for (const auto& kv : conns) {
    const Conn& c = kv.second;
    if (c.src == c.dst) continue;
    inc[c.src].push_back(&c);
    inc[c.dst].push_back(&c);
  }

  for (Id bid : movable_ids) {
    const BlockLayoutHint h = get_hint(bid);
    if (h.locked || !h.allow_port_side_reassign) {
      continue;
    }
    auto bit = working_blocks->find(bid);
    auto rit = final_rects.find(bid);
    if (bit == working_blocks->end() || rit == final_rects.end() ||
        bit->second.pins.empty()) {
      continue;
    }
    const Rect& self_r = rit->second;
    const double self_cx = self_r.l + 0.5 * (self_r.r - self_r.l);
    const double self_cy = self_r.t + 0.5 * (self_r.b - self_r.t);
    const double self_w = std::max(1.0, self_r.r - self_r.l);
    const double self_h = std::max(1.0, self_r.b - self_r.t);

    std::unordered_map<Id, std::pair<double, double>> peer_sum;
    std::unordered_map<Id, std::size_t> peer_cnt;
    const auto cit = inc.find(bid);
    if (cit != inc.end()) {
      for (const Conn* c : cit->second) {
        const bool is_src = (c->src == bid);
        const Id pid = is_src ? c->sp : c->dp;
        const Id peer_id = is_src ? c->dst : c->src;
        const auto prit = final_rects.find(peer_id);
        if (prit == final_rects.end()) continue;
        const Rect& pr = prit->second;
        const double pcx = pr.l + 0.5 * (pr.r - pr.l);
        const double pcy = pr.t + 0.5 * (pr.b - pr.t);
        auto& acc = peer_sum[pid];
        acc.first += pcx;
        acc.second += pcy;
        ++peer_cnt[pid];
      }
    }

    const std::size_t cap_lr = std::max<std::size_t>(
        2u, static_cast<std::size_t>(std::floor(self_h / 18.0)));
    const std::size_t cap_tb = std::max<std::size_t>(
        2u, static_cast<std::size_t>(std::floor(self_w / 18.0)));
    const std::array<std::size_t, 4> cap_by_side = {cap_lr, cap_lr, cap_tb,
                                                    cap_tb};

    struct SideEntry {
      std::size_t pin_idx = 0;
      double peer_along = 0.0;
      Id pin_id = 0;
    };
    std::array<std::vector<SideEntry>, 4> by_side;
    std::vector<Pin> next_pins = bit->second.pins;

    // Order pins deterministically before greedy capacity-aware assignment.
    std::vector<std::size_t> pin_order(next_pins.size());
    for (std::size_t i = 0; i < next_pins.size(); ++i) {
      pin_order[i] = i;
    }
    std::sort(pin_order.begin(), pin_order.end(),
              [&](std::size_t a, std::size_t b) {
                return next_pins[a].id < next_pins[b].id;
              });

    auto orig_side_of = [](const Pin& p) -> int {
      if (p.dirs & kLeft) return 0;
      if (p.dirs & kRight) return 1;
      if (p.dirs & kUp) return 2;
      if (p.dirs & kDown) return 3;
      const double dl = p.x;
      const double dr = 1.0 - p.x;
      const double dt = p.y;
      const double db = 1.0 - p.y;
      const double m = std::min({dl, dr, dt, db});
      if (m == dl) return 0;
      if (m == dr) return 1;
      return (m == dt) ? 2 : 3;
    };

    for (std::size_t pi : pin_order) {
      const Pin& p = next_pins[pi];
      const auto cnt_it = peer_cnt.find(p.id);
      if (cnt_it == peer_cnt.end() || cnt_it->second == 0) {
        const int s = orig_side_of(p);
        const double along = (s < 2) ? (self_r.t + p.y * self_h)
                                     : (self_r.l + p.x * self_w);
        by_side[static_cast<std::size_t>(s)].push_back({pi, along, p.id});
        continue;
      }
      const auto& acc = peer_sum.at(p.id);
      const double px = acc.first / static_cast<double>(cnt_it->second);
      const double py = acc.second / static_cast<double>(cnt_it->second);
      const double dx = px - self_cx;
      const double dy = py - self_cy;
      const std::array<double, 4> side_score = {
          -dx / self_w,  // 0: Left
          dx / self_w,   // 1: Right
          -dy / self_h,  // 2: Up
          dy / self_h,   // 3: Down
      };
      std::array<int, 4> ranked = {0, 1, 2, 3};
      std::sort(ranked.begin(), ranked.end(), [&](int sa, int sb) {
        if (OrderedDoubleLess(side_score[static_cast<std::size_t>(sb)],
                              side_score[static_cast<std::size_t>(sa)])) {
          return true;
        }
        if (OrderedDoubleLess(side_score[static_cast<std::size_t>(sa)],
                              side_score[static_cast<std::size_t>(sb)])) {
          return false;
        }
        return sa < sb;
      });
      int chosen = ranked[0];
      for (int cand : ranked) {
        const std::size_t sc = static_cast<std::size_t>(cand);
        if (by_side[sc].size() < cap_by_side[sc]) {
          chosen = cand;
          break;
        }
      }
      const double along = (chosen < 2) ? py : px;
      by_side[static_cast<std::size_t>(chosen)].push_back({pi, along, p.id});
    }

    for (int side = 0; side < 4; ++side) {
      auto& vec = by_side[static_cast<std::size_t>(side)];
      if (vec.empty()) continue;
      std::sort(vec.begin(), vec.end(),
                [](const SideEntry& a, const SideEntry& b) {
                  if (OrderedDoubleLess(a.peer_along, b.peer_along)) return true;
                  if (OrderedDoubleLess(b.peer_along, a.peer_along)) return false;
                  return a.pin_id < b.pin_id;
                });
      const std::size_t m = vec.size();
      const double edge_len = (side < 2) ? self_h : self_w;
      for (std::size_t k = 0; k < m; ++k) {
        double frac = 0.5;
        if (m == 1) {
          frac = 0.5;
        } else if (m <= 4) {
          frac = static_cast<double>(k + 1) / static_cast<double>(m + 1);
        } else {
          const double margin =
              std::clamp(18.0 / std::max(edge_len, 1.0), 0.12, 0.20);
          frac = margin + (1.0 - 2.0 * margin) * static_cast<double>(k) /
                              static_cast<double>(m - 1);
        }
        Pin& np = next_pins[vec[k].pin_idx];
        switch (side) {
          case 0:
            np.x = 0.0;
            np.y = frac;
            np.dirs = kLeft;
            break;
          case 1:
            np.x = 1.0;
            np.y = frac;
            np.dirs = kRight;
            break;
          case 2:
            np.x = frac;
            np.y = 0.0;
            np.dirs = kUp;
            break;
          default:
            np.x = frac;
            np.y = 1.0;
            np.dirs = kDown;
            break;
        }
      }
    }

    bool any_changed = false;
    for (std::size_t i = 0; i < next_pins.size(); ++i) {
      const Pin& op = bit->second.pins[i];
      const Pin& np = next_pins[i];
      if (op.dirs != np.dirs || std::abs(op.x - np.x) > 1e-6 ||
          std::abs(op.y - np.y) > 1e-6) {
        any_changed = true;
        break;
      }
    }
    if (any_changed) {
      bit->second.pins = next_pins;
      result->block_updated_pins.emplace_back(bid, std::move(next_pins));
    }
  }
}

// Track A: Power Electronics Ladder / Spine Alignment.
bool TryPlaceLadderTrackA(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::vector<EquipotentialNet>& nets, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects, Rect orig_bbox, bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out) {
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
    if (!nets[ni].is_power_rail &&
        nets[ni].terminals.size() > best_rail_size) {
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
    std::sort(sl.begin(), sl.end(),
              [&](std::size_t a, std::size_t b) -> bool {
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
  const double shunt_gap = std::max(cfg.wire_channel_step + 16.0,
                                    2.0 * obs_buf + 20.0);
  const double row_gap = std::max(cfg.row_gap, 2.0 * obs_buf + 32.0);
  const double stub_dist = std::max(
      {cfg.corridor_end_clearance, obs_buf + 4.0,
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
  const double shunt_row_top = SnapVal(
      spine_axis_y + max_spine_below + row_gap + max_shunt_top_pad,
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
      const double sht =
          std::max(1.0, std::isfinite(raw_sht) ? raw_sht : 1.0);
      const double snl = SnapVal(sx + sh.label_left_pad, cfg.grid_snap);
      const double snt = shunt_row_top;
      const Rect srect{snl, snt, snl + sw, snt + sht};
      placed.emplace_back(sbid, srect);
      is_placed[su] = true;
      record_return_pin_x(su, srect);
      max_shunt_bottom =
          std::max(max_shunt_bottom, snt + sht + sh.label_bottom_pad);
      max_shunt_raw_bottom = std::max(max_shunt_raw_bottom, snt + sht);
      max_shunt_bottom_pad = std::max(max_shunt_bottom_pad, sh.label_bottom_pad);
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
    const double next_gap =
        slot_shunts[i].empty() ? series_gap : spine_shunt_gap;
    cursor_x = nl + w + h.label_right_pad + next_gap;

    const double trail_gap =
        (i + 1 < m) ? spine_shunt_gap : series_gap;
    place_shunt_group(slot_shunts[i], trail_gap);
  }

  double extra_x = 0.0;
  const double top_drop = std::max(0.0, shunt_row_top - spine_axis_y);
  const double bottom_drop =
      std::max(top_drop, max_shunt_bottom_pad + stub_dist + obs_buf);
  const double sym_bus_y =
      SnapValOutward(max_shunt_raw_bottom + bottom_drop, cfg.grid_snap, false);
  const double extra_top = std::max(max_shunt_bottom + 2.0 * stub_dist + track_step,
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

  Rect new_bbox{};
  bool has_new_bbox = false;
  for (const auto& kv : placed) {
    if (!has_new_bbox) {
      new_bbox = kv.second;
      has_new_bbox = true;
    } else {
      new_bbox.l = std::min(new_bbox.l, kv.second.l);
      new_bbox.t = std::min(new_bbox.t, kv.second.t);
      new_bbox.r = std::max(new_bbox.r, kv.second.r);
      new_bbox.b = std::max(new_bbox.b, kv.second.b);
    }
  }
  if (has_orig_bbox && has_new_bbox) {
    const double dx = SnapVal(
        0.5 * (orig_bbox.l + orig_bbox.r) - 0.5 * (new_bbox.l + new_bbox.r),
        cfg.grid_snap);
    const double dy = SnapVal(
        0.5 * (orig_bbox.t + orig_bbox.b) - 0.5 * (new_bbox.t + new_bbox.b),
        cfg.grid_snap);
    if (std::isfinite(dx) && std::isfinite(dy)) {
      for (auto& kv : placed) {
        kv.second.l += dx;
        kv.second.r += dx;
        kv.second.t += dy;
        kv.second.b += dy;
      }
    }
  }

  if (!locked_rects.empty()) {
    (void)ResolvePartialLayoutAgainstFixedObstacles(&placed, nullptr,
                                                    locked_rects, cfg);
  }
  *placed_blocks_out = std::move(placed);
  return true;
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
  for (const auto& kv : conns) {
    if (rail_conn_ids.count(kv.first)) continue;
    const Conn& c = kv.second;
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

  double shelf_x = 0.0;
  double shelf_y = 0.0;
  double row_max_h = 0.0;
  double main_max_w = 0.0;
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

  for (std::size_t ci : main_comps) {
    const CompBox& cb = cboxes[ci];
    if (shelf_x > 0.0 && shelf_x + cb.w > shelf_max_w) {
      shelf_x = 0.0;
      shelf_y += row_max_h + comp_gap;
      row_max_h = 0.0;
    }
    place_comp_at(cb, shelf_x, shelf_y);
    shelf_x += cb.w + comp_gap;
    main_max_w = std::max(main_max_w, shelf_x - comp_gap);
    row_max_h = std::max(row_max_h, cb.h);
  }
  const double main_bottom = (main_comps.empty()) ? 0.0 : (shelf_y + row_max_h);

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

  ExpandTrackBContractedChains(n, cstate, movable_ids, blocks, hints, id_to_idx,
                               cfg, &placed);

  RemoveOverlapsVpsc2D(&placed, hints, cfg);

  Rect new_bbox{};
  bool has_new_bbox = false;
  for (const auto& kv : placed) {
    if (!has_new_bbox) {
      new_bbox = kv.second;
      has_new_bbox = true;
    } else {
      new_bbox.l = std::min(new_bbox.l, kv.second.l);
      new_bbox.t = std::min(new_bbox.t, kv.second.t);
      new_bbox.r = std::max(new_bbox.r, kv.second.r);
      new_bbox.b = std::max(new_bbox.b, kv.second.b);
    }
  }
  if (has_orig_bbox && has_new_bbox) {
    const double dx = SnapVal(
        0.5 * (orig_bbox.l + orig_bbox.r) - 0.5 * (new_bbox.l + new_bbox.r),
        cfg.grid_snap);
    const double dy = SnapVal(
        0.5 * (orig_bbox.t + orig_bbox.b) - 0.5 * (new_bbox.t + new_bbox.b),
        cfg.grid_snap);
    if (std::isfinite(dx) && std::isfinite(dy)) {
      for (auto& kv : placed) {
        kv.second.l += dx;
        kv.second.r += dx;
        kv.second.t += dy;
        kv.second.b += dy;
      }
    }
  }

  if (!locked_rects.empty()) {
    (void)ResolvePartialLayoutAgainstFixedObstacles(&placed, nullptr,
                                                    locked_rects, cfg);
  }
  *placed_blocks_out = std::move(placed);
}

// Protected 8-state discrete orientation coordinate descent.
void OptimizePhysicalOrientations(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg, const std::vector<Rect>& locked_rects,
    std::unordered_map<Id, Block>* working_blocks,
    std::unordered_map<Id, Rect>* final_rects,
    std::vector<std::pair<Id, Rect>>* placed_blocks, LayoutResult* result) {
  if (!cfg.auto_rotate_physical_components || movable_ids.empty()) {
    return;
  }

  auto get_hint = [&](Id bid) -> BlockLayoutHint {
    const auto it = hints.find(bid);
    return (it != hints.end()) ? it->second : BlockLayoutHint{};
  };

  std::vector<Id> eligible;
  eligible.reserve(movable_ids.size());
  for (Id bid : movable_ids) {
    const BlockLayoutHint h = get_hint(bid);
    if (!h.locked && !h.orientation_locked && !h.allow_port_side_reassign &&
        h.is_physical && h.allowed_orientations_mask != 0) {
      eligible.push_back(bid);
    }
  }
  if (eligible.empty()) {
    return;
  }

  struct OrigPose {
    bool flipped = false;
    int qt = 0;
    std::vector<Pin> pins;
    Rect rect;
  };
  std::unordered_map<Id, OrigPose> orig_poses;
  orig_poses.reserve(eligible.size());
  for (Id bid : eligible) {
    const BlockLayoutHint h = get_hint(bid);
    const Block& blk = working_blocks->at(bid);
    orig_poses.emplace(
        bid, OrigPose{h.is_flipped, ((h.quarter_turns % 4) + 4) % 4, blk.pins,
                      final_rects->at(bid)});
  }

  std::unordered_map<Id, std::vector<const Conn*>> inc_conns;
  for (const auto& kv : conns) {
    const Conn& c = kv.second;
    if (c.src == c.dst) continue;
    if (orig_poses.count(c.src)) inc_conns[c.src].push_back(&c);
    if (orig_poses.count(c.dst)) inc_conns[c.dst].push_back(&c);
  }

  std::unordered_map<Id, std::pair<bool, int>> cur_pose;
  for (Id bid : eligible) {
    const OrigPose& op = orig_poses.at(bid);
    cur_pose[bid] = {op.flipped, op.qt};
  }

  auto evaluate_cost = [&](Id bid, const std::vector<Pin>& cand_pins,
                           Rect cand_rect, bool cand_flipped, int cand_qt,
                           const OrigPose& op) -> double {
    double hpwl = 0.0;
    double uturn = 0.0;
    const auto cit = inc_conns.find(bid);
    if (cit != inc_conns.end()) {
      for (const Conn* c : cit->second) {
        const bool is_src = (c->src == bid);
        const Id other_id = is_src ? c->dst : c->src;
        const Id self_pin_id = is_src ? c->sp : c->dp;
        const Id other_pin_id = is_src ? c->dp : c->sp;
        const auto oit = working_blocks->find(other_id);
        const auto orit = final_rects->find(other_id);
        if (oit == working_blocks->end() || orit == final_rects->end()) {
          continue;
        }
        const Pin* self_pin = nullptr;
        for (const Pin& p : cand_pins) {
          if (p.id == self_pin_id) {
            self_pin = &p;
            break;
          }
        }
        const Pin* other_pin = FindPinPtr(oit->second, other_pin_id);
        if (!self_pin || !other_pin) continue;
        const Point pa = PinPosition(cand_rect, *self_pin);
        const Point pb = PinPosition(orit->second, *other_pin);
        const double dx = pb.x - pa.x;
        const double dy = pb.y - pa.y;
        hpwl += std::abs(dx) + std::abs(dy);

        const unsigned sd = PrimaryPinDir(self_pin->dirs);
        if ((sd == kRight && dx < -1.0) || (sd == kLeft && dx > 1.0) ||
            (sd == kDown && dy < -1.0) || (sd == kUp && dy > 1.0)) {
          uturn += 1.0;
        }
      }
    }
    const double orient_pen =
        (cand_flipped == op.flipped && cand_qt == op.qt) ? 0.0 : 2.0;
    return hpwl + 40.0 * uturn + orient_pen;
  };

  bool any_aspect_changed = false;
  for (int pass = 0; pass < 2; ++pass) {
    bool improved = false;
    for (Id bid : eligible) {
      const BlockLayoutHint h = get_hint(bid);
      const OrigPose& op = orig_poses.at(bid);
      const Rect base_r = final_rects->at(bid);
      const double cx = 0.5 * (base_r.l + base_r.r);
      const double cy = 0.5 * (base_r.t + base_r.b);
      const double orig_w = op.rect.r - op.rect.l;
      const double orig_h = op.rect.b - op.rect.t;

      int best_qt = cur_pose[bid].second;
      bool best_flipped = cur_pose[bid].first;
      double best_cost = std::numeric_limits<double>::infinity();
      std::vector<Pin> best_pins = working_blocks->at(bid).pins;
      Rect best_rect = base_r;

      for (int s = 0; s < 8; ++s) {
        if ((h.allowed_orientations_mask & static_cast<std::uint8_t>(1u << s)) ==
            0) {
          continue;
        }
        const bool cand_flipped = (s >= 4);
        const int cand_qt = s % 4;
        const bool swap_wh = (((cand_qt ^ op.qt) & 1) != 0);
        const double cw = swap_wh ? orig_h : orig_w;
        const double ch = swap_wh ? orig_w : orig_h;
        const Rect cand_rect{cx - 0.5 * cw, cy - 0.5 * ch, cx + 0.5 * cw,
                             cy + 0.5 * ch};
        const std::vector<Pin> cand_pins = ApplyPhysicalPose(
            op.pins, op.flipped, op.qt, cand_flipped, cand_qt);
        const double cost = evaluate_cost(bid, cand_pins, cand_rect,
                                          cand_flipped, cand_qt, op);
        if (cost + 1e-6 < best_cost) {
          best_cost = cost;
          best_qt = cand_qt;
          best_flipped = cand_flipped;
          best_pins = cand_pins;
          best_rect = cand_rect;
        }
      }

      if (best_qt != cur_pose[bid].second ||
          best_flipped != cur_pose[bid].first) {
        improved = true;
        if ((((best_qt ^ cur_pose[bid].second) & 1) != 0)) {
          any_aspect_changed = true;
        }
        cur_pose[bid] = {best_flipped, best_qt};
        (*working_blocks)[bid].pins = std::move(best_pins);
        (*final_rects)[bid] = best_rect;
      }
    }
    if (!improved) {
      break;
    }
  }

  for (auto& kv : *placed_blocks) {
    const auto rit = final_rects->find(kv.first);
    if (rit != final_rects->end()) {
      kv.second = rit->second;
    }
  }
  if (any_aspect_changed) {
    RemoveOverlapsVpsc2D(placed_blocks, hints, cfg,
                         /*preserve_unmoved_axes=*/true);
    if (!locked_rects.empty()) {
      (void)ResolvePartialLayoutAgainstFixedObstacles(placed_blocks, nullptr,
                                                      locked_rects, cfg);
    }
    for (const auto& kv : *placed_blocks) {
      (*final_rects)[kv.first] = kv.second;
    }
  }

  for (Id bid : eligible) {
    const OrigPose& op = orig_poses.at(bid);
    const auto [final_flipped, final_qt] = cur_pose.at(bid);
    if (final_qt != op.qt || final_flipped != op.flipped) {
      if (final_qt != op.qt) {
        result->block_quarter_turns.emplace_back(bid, final_qt);
      }
      if (final_flipped != op.flipped) {
        result->block_flipped_states.emplace_back(bid, final_flipped);
      }
      result->block_updated_pins.emplace_back(bid, working_blocks->at(bid).pins);
    }
  }
}

void AlignLocalPinCorridors(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& working_blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::vector<EquipotentialNet>& nets, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects,
    std::unordered_map<Id, Rect>* final_rects,
    std::vector<std::pair<Id, Rect>>* placed_blocks) {
  if (!final_rects || !placed_blocks || movable_ids.empty()) {
    return;
  }

  auto get_hint = [&](Id bid) -> BlockLayoutHint {
    const auto it = hints.find(bid);
    return (it != hints.end()) ? it->second : BlockLayoutHint{};
  };

  const double obs_buf = std::max(0.0, cfg.obstacle_buffer);
  const double stub_dist =
      std::max({cfg.corridor_end_clearance, obs_buf + 4.0,
                cfg.grid_snap > 0.0 ? cfg.grid_snap : 5.0});
  const double grid_snap = cfg.grid_snap;
  const double corr_end =
      std::isfinite(cfg.corridor_end_clearance) ? cfg.corridor_end_clearance : 0.0;
  const double pad_gap = std::max(
      {2.0 * obs_buf + 4.0, corr_end + obs_buf + 4.0,
       grid_snap > 0.0 ? 2.0 * grid_snap : 8.0, 12.0});
  const double half_gap = 0.5 * pad_gap;

  auto padded_rect = [&](Id bid, Rect r) -> Rect {
    const BlockLayoutHint h = get_hint(bid);
    const double lp =
        std::isfinite(h.label_left_pad) ? std::max(0.0, h.label_left_pad) : 0.0;
    const double rp =
        std::isfinite(h.label_right_pad) ? std::max(0.0, h.label_right_pad) : 0.0;
    const double tp =
        std::isfinite(h.label_top_pad) ? std::max(0.0, h.label_top_pad) : 0.0;
    const double bp =
        std::isfinite(h.label_bottom_pad) ? std::max(0.0, h.label_bottom_pad) : 0.0;
    return {r.l - lp - half_gap, r.t - tp - half_gap, r.r + rp + half_gap,
            r.b + bp + half_gap};
  };

  std::unordered_set<Id> movable_set(movable_ids.begin(), movable_ids.end());
  SpatialGridIndex grid(256.0);
  for (const auto& kv : *final_rects) {
    grid.Insert(kv.first, padded_rect(kv.first, kv.second),
                /*allow_overflow=*/true);
  }

  auto is_cand_free = [&](Id bid, Rect cand_raw) -> bool {
    if (!std::isfinite(cand_raw.l) || !std::isfinite(cand_raw.t) ||
        !std::isfinite(cand_raw.r) || !std::isfinite(cand_raw.b) ||
        !(cand_raw.l < cand_raw.r) || !(cand_raw.t < cand_raw.b)) {
      return false;
    }
    const Rect cand_pad = padded_rect(bid, cand_raw);
    for (const Rect& lr : locked_rects) {
      if (cand_pad.Intersects(lr)) {
        return false;
      }
    }
    for (Id peer : grid.Query(cand_pad)) {
      if (peer == bid) continue;
      if (padded_rect(peer, final_rects->at(peer)).Intersects(cand_pad)) {
        return false;
      }
    }
    return true;
  };

  auto is_seg_clear = [&](Point a, Point b, Id ignore_u, Id ignore_v) -> bool {
    const Rect q = Box(a, b).Pad(obs_buf + 1.0);
    for (Id peer : grid.Query(q)) {
      if (peer == ignore_u || peer == ignore_v) continue;
      if (Crosses(a, b, final_rects->at(peer).Pad(obs_buf))) {
        return false;
      }
    }
    return true;
  };

  auto make_aligned_rect_y = [](Rect base, const Pin& p,
                                double target_y) -> Rect {
    const double bh = base.b - base.t;
    const double py = PinPosition(base, p).y;
    double nt = base.t + (target_y - py);
    Rect cand{base.l, nt, base.r, nt + bh};
    for (int iter = 0; iter < 2; ++iter) {
      const double err = target_y - PinPosition(cand, p).y;
      if (err == 0.0) break;
      nt += err;
      cand.t = nt;
      cand.b = nt + bh;
    }
    return cand;
  };

  auto make_aligned_rect_x = [](Rect base, const Pin& p,
                                double target_x) -> Rect {
    const double bw = base.r - base.l;
    const double px = PinPosition(base, p).x;
    double nl = base.l + (target_x - px);
    Rect cand{nl, base.t, nl + bw, base.b};
    for (int iter = 0; iter < 2; ++iter) {
      const double err = target_x - PinPosition(cand, p).x;
      if (err == 0.0) break;
      nl += err;
      cand.l = nl;
      cand.r = nl + bw;
    }
    return cand;
  };

  auto commit_rect = [&](Id bid, Rect new_r) {
    (*final_rects)[bid] = new_r;
    grid.Remove(bid);
    grid.Insert(bid, padded_rect(bid, new_r), /*allow_overflow=*/true);
  };

  // Record true total incident edge count across all connectors and simple
  // 2-terminal non-rail physical connections.
  struct SimpleLink {
    Id self_pin = 0;
    Id peer_id = 0;
    Id peer_pin = 0;
  };
  std::unordered_map<Id, std::size_t> total_inc_cnt;
  for (const auto& kv : conns) {
    const Conn& c = kv.second;
    if (c.src == c.dst) continue;
    ++total_inc_cnt[c.src];
    ++total_inc_cnt[c.dst];
  }

  std::unordered_map<Id, std::vector<SimpleLink>> simple_links;
  for (const EquipotentialNet& net : nets) {
    if (net.is_rail || net.terminals.size() != 2 || net.conn_ids.size() != 1) {
      continue;
    }
    const Conn& c = conns.at(net.conn_ids.front());
    if (c.src == c.dst) continue;
    if (!working_blocks.count(c.src) || !working_blocks.count(c.dst)) continue;
    simple_links[c.src].push_back({c.sp, c.dst, c.dp});
    simple_links[c.dst].push_back({c.dp, c.src, c.sp});
  }

  bool any_moved = false;

  // Pass 1: 2-pin series line/component local corridor alignment.
  for (Id bid : movable_ids) {
    const BlockLayoutHint h = get_hint(bid);
    if (h.locked || h.is_busbar || h.allow_port_side_reassign) {
      continue;
    }
    const auto bit = working_blocks.find(bid);
    const auto rit = final_rects->find(bid);
    const auto lit = simple_links.find(bid);
    const auto tit = total_inc_cnt.find(bid);
    if (bit == working_blocks.end() || rit == final_rects->end() ||
        lit == simple_links.end() || tit == total_inc_cnt.end()) {
      continue;
    }
    const Block& self_blk = bit->second;
    const Rect orig_r = rit->second;
    const double w = orig_r.r - orig_r.l;
    const double ht = orig_r.b - orig_r.t;
    if (self_blk.pins.size() != 2 || std::min(w, ht) >= 64.0 ||
        tit->second != 2 || lit->second.size() != 2) {
      continue;
    }

    const SimpleLink& lk0 = lit->second[0];
    const SimpleLink& lk1 = lit->second[1];
    if (lk0.self_pin == lk1.self_pin || lk0.peer_id == lk1.peer_id) {
      continue;
    }
    const Pin* sp0 = FindPinPtr(self_blk, lk0.self_pin);
    const Pin* sp1 = FindPinPtr(self_blk, lk1.self_pin);
    const auto u_blk_it = working_blocks.find(lk0.peer_id);
    const auto v_blk_it = working_blocks.find(lk1.peer_id);
    const auto u_rect_it = final_rects->find(lk0.peer_id);
    const auto v_rect_it = final_rects->find(lk1.peer_id);
    if (!sp0 || !sp1 || u_blk_it == working_blocks.end() ||
        v_blk_it == working_blocks.end() || u_rect_it == final_rects->end() ||
        v_rect_it == final_rects->end()) {
      continue;
    }
    const Pin* up_pin = FindPinPtr(u_blk_it->second, lk0.peer_pin);
    const Pin* vp_pin = FindPinPtr(v_blk_it->second, lk1.peer_pin);
    if (!up_pin || !vp_pin) {
      continue;
    }

    const unsigned sd0 = PrimaryPinDir(sp0->dirs);
    const unsigned sd1 = PrimaryPinDir(sp1->dirs);
    const unsigned du = PrimaryPinDir(up_pin->dirs);
    const unsigned dv = PrimaryPinDir(vp_pin->dirs);
    const Point pu = PinPosition(u_rect_it->second, *up_pin);
    const Point pv = PinPosition(v_rect_it->second, *vp_pin);

    const bool self_horiz =
        ((sd0 == kLeft && sd1 == kRight) || (sd0 == kRight && sd1 == kLeft));
    const bool self_vert =
        ((sd0 == kUp && sd1 == kDown) || (sd0 == kDown && sd1 == kUp));
    if (!self_horiz && !self_vert) {
      continue;
    }

    const std::size_t deg_u =
        total_inc_cnt.count(lk0.peer_id) ? total_inc_cnt.at(lk0.peer_id) : 0;
    const std::size_t deg_v =
        total_inc_cnt.count(lk1.peer_id) ? total_inc_cnt.at(lk1.peer_id) : 0;
    const bool u_is_leaf = (deg_u == 1) && movable_set.count(lk0.peer_id) > 0;
    const bool v_is_leaf = (deg_v == 1) && movable_set.count(lk1.peer_id) > 0;

    // 1A. Straight-through horizontal (R <-> L) or vertical (D <-> U) corridor.
    const bool lr_straight =
        self_horiz && ((du == kRight && dv == kLeft && pv.x > pu.x + w) ||
                       (du == kLeft && dv == kRight && pu.x > pv.x + w));
    const bool ud_straight =
        self_vert && ((du == kDown && dv == kUp && pv.y > pu.y + ht) ||
                      (du == kUp && dv == kDown && pu.y > pv.y + ht));

    if (lr_straight) {
      const bool u_on_left = (du == kRight);
      const Pin* left_self = u_on_left ? sp0 : sp1;
      const Pin* right_self = u_on_left ? sp1 : sp0;
      if (PrimaryPinDir(left_self->dirs) != kLeft ||
          PrimaryPinDir(right_self->dirs) != kRight) {
        continue;
      }
      const double left_pin_x = u_on_left ? pu.x : pv.x;
      const double right_pin_x = u_on_left ? pv.x : pu.x;
      double target_l = orig_r.l;
      const double min_l = left_pin_x + stub_dist;
      const double max_l = right_pin_x - w - stub_dist;
      if (min_l <= max_l) {
        target_l = std::clamp(orig_r.l, min_l, max_l);
      }

      std::vector<double> cand_ys;
      if (std::abs(pu.y - pv.y) <= 1e-3) {
        cand_ys.push_back(0.5 * (pu.y + pv.y));
      } else if (u_is_leaf != v_is_leaf) {
        const double hub_y = u_is_leaf ? pv.y : pu.y;
        const double leaf_y = u_is_leaf ? pu.y : pv.y;
        cand_ys = {hub_y, leaf_y, 0.5 * (pu.y + pv.y)};
      } else {
        const double dy_u = std::abs(PinPosition(orig_r, *sp0).y - pu.y);
        const double dy_v = std::abs(PinPosition(orig_r, *sp1).y - pv.y);
        if (dy_u <= dy_v) {
          cand_ys = {pu.y, pv.y, 0.5 * (pu.y + pv.y)};
        } else {
          cand_ys = {pv.y, pu.y, 0.5 * (pu.y + pv.y)};
        }
      }

      Rect base_x{target_l, orig_r.t, target_l + w, orig_r.b};
      Rect chosen{};
      bool found = false;
      int best_straight_clear = -1;
      for (double ty : cand_ys) {
        const Rect cand = make_aligned_rect_y(base_x, *left_self, ty);
        if (!is_cand_free(bid, cand)) continue;
        const Point pl_new = PinPosition(cand, *left_self);
        const Point pr_new = PinPosition(cand, *right_self);
        const Id left_peer = u_on_left ? lk0.peer_id : lk1.peer_id;
        const Id right_peer = u_on_left ? lk1.peer_id : lk0.peer_id;
        const Point left_pu = u_on_left ? pu : pv;
        const Point right_pv = u_on_left ? pv : pu;
        int straight_clear = 0;
        if (std::abs(pl_new.y - left_pu.y) <= 1e-6 &&
            is_seg_clear(pl_new, left_pu, bid, left_peer)) {
          ++straight_clear;
        }
        if (std::abs(pr_new.y - right_pv.y) <= 1e-6 &&
            is_seg_clear(pr_new, right_pv, bid, right_peer)) {
          ++straight_clear;
        }
        if (!found || straight_clear > best_straight_clear) {
          chosen = cand;
          found = true;
          best_straight_clear = straight_clear;
          if (best_straight_clear == 2) break;
        }
      }
      if (found && (best_straight_clear > 0 ||
                    std::abs(chosen.l - orig_r.l) > 1e-6 ||
                    std::abs(chosen.t - orig_r.t) > 1e-6)) {
        if (std::abs(chosen.l - orig_r.l) > 1e-9 ||
            std::abs(chosen.t - orig_r.t) > 1e-9) {
          commit_rect(bid, chosen);
          any_moved = true;
        }
      }
      continue;
    }

    if (ud_straight) {
      const bool u_on_top = (du == kDown);
      const Pin* top_self = u_on_top ? sp0 : sp1;
      const Pin* bot_self = u_on_top ? sp1 : sp0;
      if (PrimaryPinDir(top_self->dirs) != kUp ||
          PrimaryPinDir(bot_self->dirs) != kDown) {
        continue;
      }
      const double top_pin_y = u_on_top ? pu.y : pv.y;
      const double bot_pin_y = u_on_top ? pv.y : pu.y;
      double target_t = orig_r.t;
      const double min_t = top_pin_y + stub_dist;
      const double max_t = bot_pin_y - ht - stub_dist;
      if (min_t <= max_t) {
        target_t = std::clamp(orig_r.t, min_t, max_t);
      }

      std::vector<double> cand_xs;
      if (std::abs(pu.x - pv.x) <= 1e-3) {
        cand_xs.push_back(0.5 * (pu.x + pv.x));
      } else if (u_is_leaf != v_is_leaf) {
        const double hub_x = u_is_leaf ? pv.x : pu.x;
        const double leaf_x = u_is_leaf ? pu.x : pv.x;
        cand_xs = {hub_x, leaf_x, 0.5 * (pu.x + pv.x)};
      } else {
        const double dx_u = std::abs(PinPosition(orig_r, *sp0).x - pu.x);
        const double dx_v = std::abs(PinPosition(orig_r, *sp1).x - pv.x);
        if (dx_u <= dx_v) {
          cand_xs = {pu.x, pv.x, 0.5 * (pu.x + pv.x)};
        } else {
          cand_xs = {pv.x, pu.x, 0.5 * (pu.x + pv.x)};
        }
      }

      Rect base_y{orig_r.l, target_t, orig_r.r, target_t + ht};
      Rect chosen{};
      bool found = false;
      int best_straight_clear = -1;
      for (double tx : cand_xs) {
        const Rect cand = make_aligned_rect_x(base_y, *top_self, tx);
        if (!is_cand_free(bid, cand)) continue;
        const Point pt_new = PinPosition(cand, *top_self);
        const Point pb_new = PinPosition(cand, *bot_self);
        const Id top_peer = u_on_top ? lk0.peer_id : lk1.peer_id;
        const Id bot_peer = u_on_top ? lk1.peer_id : lk0.peer_id;
        const Point top_pu = u_on_top ? pu : pv;
        const Point bot_pv = u_on_top ? pv : pu;
        int straight_clear = 0;
        if (std::abs(pt_new.x - top_pu.x) <= 1e-6 &&
            is_seg_clear(pt_new, top_pu, bid, top_peer)) {
          ++straight_clear;
        }
        if (std::abs(pb_new.x - bot_pv.x) <= 1e-6 &&
            is_seg_clear(pb_new, bot_pv, bid, bot_peer)) {
          ++straight_clear;
        }
        if (!found || straight_clear > best_straight_clear) {
          chosen = cand;
          found = true;
          best_straight_clear = straight_clear;
          if (best_straight_clear == 2) break;
        }
      }
      if (found && (std::abs(chosen.l - orig_r.l) > 1e-9 ||
                    std::abs(chosen.t - orig_r.t) > 1e-9)) {
        commit_rect(bid, chosen);
        any_moved = true;
      }
      continue;
    }

    // 1B. Outward L-corner alignment (e.g. u.R -> vertical line -> v.U):
    // align the line onto the target axis outside the source pin so the
    // corridor converges from a 3-bend C-hook to a 1-bend L + 0-bend straight.
    const bool hv_pair =
        ((du & (kLeft | kRight)) != 0 && (dv & (kUp | kDown)) != 0);
    const bool vh_pair =
        ((dv & (kLeft | kRight)) != 0 && (du & (kUp | kDown)) != 0);
    if (!hv_pair && !vh_pair) {
      continue;
    }
    const bool u_is_h = hv_pair;
    const unsigned h_dir = u_is_h ? du : dv;
    const unsigned v_dir = u_is_h ? dv : du;
    const Point ph = u_is_h ? pu : pv;
    const Point pv_end = u_is_h ? pv : pu;
    const Pin* self_to_h = u_is_h ? sp0 : sp1;
    const Pin* self_to_v = u_is_h ? sp1 : sp0;
    const Id h_peer_id = u_is_h ? lk0.peer_id : lk1.peer_id;
    const Id v_peer_id = u_is_h ? lk1.peer_id : lk0.peer_id;

    const bool h_outward =
        (h_dir == kRight && pv_end.x >= ph.x + stub_dist) ||
        (h_dir == kLeft && pv_end.x <= ph.x - stub_dist);
    const bool v_outward =
        (v_dir == kUp && pv_end.y >= ph.y + stub_dist) ||
        (v_dir == kDown && pv_end.y <= ph.y - stub_dist);
    if (!h_outward || !v_outward) {
      continue;
    }

    if (self_vert) {
      const unsigned expect_to_h = (v_dir == kUp) ? kUp : kDown;
      const unsigned expect_to_v = (v_dir == kUp) ? kDown : kUp;
      if (PrimaryPinDir(self_to_h->dirs) != expect_to_h ||
          PrimaryPinDir(self_to_v->dirs) != expect_to_v) {
        continue;
      }
      const double min_t = (v_dir == kUp) ? (ph.y + stub_dist)
                                          : (pv_end.y + stub_dist);
      const double max_t = (v_dir == kUp) ? (pv_end.y - ht - stub_dist)
                                          : (ph.y - ht - stub_dist);
      const double relaxed_min_t =
          (v_dir == kUp) ? (ph.y + obs_buf + 2.0) : (pv_end.y + obs_buf + 2.0);
      const double relaxed_max_t =
          (v_dir == kUp) ? (pv_end.y - ht - obs_buf - 2.0)
                         : (ph.y - ht - obs_buf - 2.0);
      std::vector<double> cand_ts;
      if (min_t <= max_t) {
        cand_ts.push_back(std::clamp(orig_r.t, min_t, max_t));
        cand_ts.push_back(0.5 * (min_t + max_t));
      } else if (relaxed_min_t <= relaxed_max_t) {
        cand_ts.push_back(std::clamp(orig_r.t, relaxed_min_t, relaxed_max_t));
        cand_ts.push_back(0.5 * (relaxed_min_t + relaxed_max_t));
      }
      for (double ct : cand_ts) {
        Rect cand = make_aligned_rect_x(
            Rect{orig_r.l, ct, orig_r.r, ct + ht}, *self_to_v, pv_end.x);
        if (!is_cand_free(bid, cand)) continue;
        const Point p_self_v = PinPosition(cand, *self_to_v);
        const Point p_self_h = PinPosition(cand, *self_to_h);
        const Point corner{pv_end.x, ph.y};
        if (is_seg_clear(p_self_v, pv_end, bid, v_peer_id) &&
            is_seg_clear(ph, corner, bid, h_peer_id) &&
            is_seg_clear(corner, p_self_h, bid, h_peer_id)) {
          if (std::abs(cand.l - orig_r.l) > 1e-9 ||
              std::abs(cand.t - orig_r.t) > 1e-9) {
            commit_rect(bid, cand);
            any_moved = true;
          }
          break;
        }
      }
    } else if (self_horiz) {
      const unsigned expect_to_v = (h_dir == kRight) ? kRight : kLeft;
      const unsigned expect_to_h = (h_dir == kRight) ? kLeft : kRight;
      if (PrimaryPinDir(self_to_h->dirs) != expect_to_h ||
          PrimaryPinDir(self_to_v->dirs) != expect_to_v) {
        continue;
      }
      const double min_l = (h_dir == kRight) ? (ph.x + stub_dist)
                                             : (pv_end.x + stub_dist);
      const double max_l = (h_dir == kRight) ? (pv_end.x - w - stub_dist)
                                             : (ph.x - w - stub_dist);
      const double relaxed_min_l =
          (h_dir == kRight) ? (ph.x + obs_buf + 2.0)
                            : (pv_end.x + obs_buf + 2.0);
      const double relaxed_max_l =
          (h_dir == kRight) ? (pv_end.x - w - obs_buf - 2.0)
                            : (ph.x - w - obs_buf - 2.0);
      std::vector<double> cand_ls;
      if (min_l <= max_l) {
        cand_ls.push_back(std::clamp(orig_r.l, min_l, max_l));
        cand_ls.push_back(0.5 * (min_l + max_l));
      } else if (relaxed_min_l <= relaxed_max_l) {
        cand_ls.push_back(std::clamp(orig_r.l, relaxed_min_l, relaxed_max_l));
        cand_ls.push_back(0.5 * (relaxed_min_l + relaxed_max_l));
      }
      for (double cl : cand_ls) {
        Rect cand = make_aligned_rect_y(
            Rect{cl, orig_r.t, cl + w, orig_r.b}, *self_to_h, ph.y);
        if (!is_cand_free(bid, cand)) continue;
        const Point p_self_h = PinPosition(cand, *self_to_h);
        const Point p_self_v = PinPosition(cand, *self_to_v);
        const Point corner{pv_end.x, ph.y};
        if (is_seg_clear(p_self_h, ph, bid, h_peer_id) &&
            is_seg_clear(p_self_v, corner, bid, v_peer_id) &&
            is_seg_clear(corner, pv_end, bid, v_peer_id)) {
          if (std::abs(cand.l - orig_r.l) > 1e-9 ||
              std::abs(cand.t - orig_r.t) > 1e-9) {
            commit_rect(bid, cand);
            any_moved = true;
          }
          break;
        }
      }
    }
  }

  // Pass 2: Degree-1 leaf station single-axis snap to its neighbor's pin axis.
  for (Id bid : movable_ids) {
    const BlockLayoutHint h = get_hint(bid);
    if (h.locked || h.is_busbar) {
      continue;
    }
    const auto bit = working_blocks.find(bid);
    const auto rit = final_rects->find(bid);
    const auto lit = simple_links.find(bid);
    const auto tit = total_inc_cnt.find(bid);
    if (bit == working_blocks.end() || rit == final_rects->end() ||
        lit == simple_links.end() || tit == total_inc_cnt.end()) {
      continue;
    }
    if (tit->second != 1 || lit->second.size() != 1) {
      continue;
    }
    const SimpleLink& lk = lit->second.front();
    const Pin* self_pin = FindPinPtr(bit->second, lk.self_pin);
    const auto pbit = working_blocks.find(lk.peer_id);
    const auto prit = final_rects->find(lk.peer_id);
    if (!self_pin || pbit == working_blocks.end() || prit == final_rects->end()) {
      continue;
    }
    const Pin* peer_pin = FindPinPtr(pbit->second, lk.peer_pin);
    if (!peer_pin) {
      continue;
    }

    const Rect orig_r = rit->second;
    const Point pa = PinPosition(orig_r, *self_pin);
    const Point pb = PinPosition(prit->second, *peer_pin);
    const unsigned sd = PrimaryPinDir(self_pin->dirs);
    const unsigned pd = PrimaryPinDir(peer_pin->dirs);

    const bool h_opposing =
        (sd == kRight && pd == kLeft && pb.x > pa.x) ||
        (sd == kLeft && pd == kRight && pb.x < pa.x);
    const bool v_opposing =
        (sd == kDown && pd == kUp && pb.y > pa.y) ||
        (sd == kUp && pd == kDown && pb.y < pa.y);

    if (h_opposing && std::abs(pa.y - pb.y) > 1e-9) {
      const Rect cand = make_aligned_rect_y(orig_r, *self_pin, pb.y);
      const Point pa_new = PinPosition(cand, *self_pin);
      if (is_cand_free(bid, cand) &&
          is_seg_clear(pa_new, pb, bid, lk.peer_id)) {
        commit_rect(bid, cand);
        any_moved = true;
      }
    } else if (v_opposing && std::abs(pa.x - pb.x) > 1e-9) {
      const Rect cand = make_aligned_rect_x(orig_r, *self_pin, pb.x);
      const Point pa_new = PinPosition(cand, *self_pin);
      if (is_cand_free(bid, cand) &&
          is_seg_clear(pa_new, pb, bid, lk.peer_id)) {
        commit_rect(bid, cand);
        any_moved = true;
      }
    }
  }

  if (!any_moved) {
    return;
  }

  for (auto& kv : *placed_blocks) {
    const auto rit = final_rects->find(kv.first);
    if (rit != final_rects->end()) {
      kv.second = rit->second;
    }
  }
  RemoveOverlapsVpsc2D(placed_blocks, hints, cfg,
                       /*preserve_unmoved_axes=*/true);
  if (!locked_rects.empty()) {
    (void)ResolvePartialLayoutAgainstFixedObstacles(placed_blocks, nullptr,
                                                    locked_rects, cfg);
  }
  for (const auto& kv : *placed_blocks) {
    (*final_rects)[kv.first] = kv.second;
  }
}

}  // namespace

bool SupportsElectricalPotentialAnchoring(LayoutPhysicalDomain domain) {
  return domain == LayoutPhysicalDomain::kElectrical;
}

std::vector<Pin> TransformPhysicalBlockPins(const std::vector<Pin>& pins,
                                            bool clockwise,
                                            bool flip_horizontal) {
  auto rotate_dirs = [clockwise](unsigned dirs) -> unsigned {
    unsigned result = 0;
    if (clockwise) {
      if (dirs & kUp) result |= kRight;
      if (dirs & kRight) result |= kDown;
      if (dirs & kDown) result |= kLeft;
      if (dirs & kLeft) result |= kUp;
    } else {
      if (dirs & kUp) result |= kLeft;
      if (dirs & kLeft) result |= kDown;
      if (dirs & kDown) result |= kRight;
      if (dirs & kRight) result |= kUp;
    }
    return result;
  };

  std::vector<Pin> transformed = pins;
  for (Pin& pin : transformed) {
    if (flip_horizontal) {
      pin.x = 1.0 - pin.x;
      const bool left = (pin.dirs & kLeft) != 0;
      const bool right = (pin.dirs & kRight) != 0;
      pin.dirs &= ~(kLeft | kRight);
      if (left) pin.dirs |= kRight;
      if (right) pin.dirs |= kLeft;
    } else if (clockwise) {
      const double x = pin.x;
      pin.x = 1.0 - pin.y;
      pin.y = x;
      pin.dirs = rotate_dirs(pin.dirs);
    } else {
      const double x = pin.x;
      pin.x = pin.y;
      pin.y = 1.0 - x;
      pin.dirs = rotate_dirs(pin.dirs);
    }
  }
  return transformed;
}

LayoutResult ComputeElectricalLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::unordered_map<Id, Id>& /*area_parent_map*/) {
  const auto t_start = std::chrono::steady_clock::now();
  LayoutResult result;
  result.primary_route_method = RouteMethod::kElectrical;

  if (blocks.empty()) {
    return result;
  }

  auto get_hint = [&](Id bid) -> BlockLayoutHint {
    const auto it = hints.find(bid);
    return (it != hints.end()) ? it->second : BlockLayoutHint{};
  };

  std::vector<Id> all_block_ids;
  all_block_ids.reserve(blocks.size());
  for (const auto& kv : blocks) {
    all_block_ids.push_back(kv.first);
  }
  std::sort(all_block_ids.begin(), all_block_ids.end());

  std::vector<Id> movable_ids;
  std::vector<Rect> locked_rects;
  Rect orig_bbox{};
  bool has_orig_bbox = false;

  for (Id bid : all_block_ids) {
    const Block& b = blocks.at(bid);
    const BlockLayoutHint h = get_hint(bid);
    if (h.locked) {
      locked_rects.push_back(b.rect);
      continue;
    }
    movable_ids.push_back(bid);
    if (!has_orig_bbox) {
      orig_bbox = b.rect;
      has_orig_bbox = true;
    } else {
      orig_bbox.l = std::min(orig_bbox.l, b.rect.l);
      orig_bbox.t = std::min(orig_bbox.t, b.rect.t);
      orig_bbox.r = std::max(orig_bbox.r, b.rect.r);
      orig_bbox.b = std::max(orig_bbox.b, b.rect.b);
    }
  }

  const std::vector<EquipotentialNet> nets =
      BuildEquipotentialNets(blocks, conns, hints, edge_hints, cfg);

  std::vector<std::pair<Id, Rect>> placed_blocks;
  std::unordered_map<Id, Rect> final_rects;
  final_rects.reserve(blocks.size());
  for (const auto& kv : blocks) {
    final_rects.emplace(kv.first, kv.second.rect);
  }
  const std::unordered_map<Id, Block>* routing_blocks = &blocks;
  std::unordered_map<Id, Block> working_blocks_storage;

  bool used_track_c = false;
  bool used_track_a = false;
  if (!movable_ids.empty() && cfg.enable_busbar_sld_layout) {
    bool has_explicit_busbar = false;
    for (Id bid : movable_ids) {
      const BlockLayoutHint h = get_hint(bid);
      if (h.is_busbar || h.electrical_role == ElectricalRole::kBusbar) {
        has_explicit_busbar = true;
        break;
      }
    }
    if (has_explicit_busbar) {
      used_track_c = sld_detail::TryPlaceBusbarSldTrackC(
          movable_ids, blocks, conns, hints, edge_hints, nets, cfg,
          locked_rects, orig_bbox, has_orig_bbox, &placed_blocks, &final_rects,
          &working_blocks_storage, &result);
      if (used_track_c) {
        routing_blocks = &working_blocks_storage;
      }
    }
  }

  if (!used_track_c && !movable_ids.empty()) {
    used_track_a = TryPlaceLadderTrackA(
        movable_ids, blocks, hints, nets, cfg, locked_rects, orig_bbox,
        has_orig_bbox, &placed_blocks);
    if (!used_track_a) {
      PlaceSparsePivotStressTrackB(
          movable_ids, blocks, conns, hints, edge_hints, nets, cfg,
          locked_rects, orig_bbox, has_orig_bbox, &placed_blocks);
    }
    for (const auto& kv : placed_blocks) {
      final_rects[kv.first] = kv.second;
    }
  }

  if (!used_track_c && !movable_ids.empty()) {
    working_blocks_storage = blocks;
    ReassignHubPhysicalPorts(movable_ids, conns, hints, final_rects,
                             &working_blocks_storage, &result);
    if (cfg.auto_rotate_physical_components) {
      OptimizePhysicalOrientations(movable_ids, conns, hints, cfg, locked_rects,
                                   &working_blocks_storage, &final_rects,
                                   &placed_blocks, &result);
    }
    if (!used_track_a) {
      AlignLocalPinCorridors(movable_ids, working_blocks_storage, conns, hints,
                             nets, cfg, locked_rects, &final_rects,
                             &placed_blocks);
    }
    routing_blocks = &working_blocks_storage;
  }

  std::vector<Id> all_conn_ids;
  all_conn_ids.reserve(conns.size());
  for (const auto& kv : conns) {
    all_conn_ids.push_back(kv.first);
  }
  std::sort(all_conn_ids.begin(), all_conn_ids.end());

  std::unordered_set<Id> fallback_set;
  electrical_detail::RouteElectricalNetsAndValidate(
      *routing_blocks, conns, final_rects, hints, edge_hints, all_conn_ids, cfg,
      &nets, &result.layered_routes, &fallback_set);

  std::sort(placed_blocks.begin(), placed_blocks.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
  result.block_rects = std::move(placed_blocks);

  std::sort(result.layered_routes.begin(), result.layered_routes.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result.fallback_route_conns.assign(fallback_set.begin(), fallback_set.end());
  std::sort(result.fallback_route_conns.begin(),
            result.fallback_route_conns.end());
  result.layer_count = 1;
  result.elapsed_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t_start)
                          .count();
  return result;
}

LayoutResult ComputeAutoLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::unordered_map<Id, Id>& area_parent_map) {
  if (!cfg.enable_electrical_layout) {
    return ComputeLayeredLayout(blocks, conns, hints, cfg, edge_hints,
                                area_parent_map);
  }

  const std::size_t total_edges = conns.size();
  std::size_t phys_edges = 0;
  for (const auto& kv : conns) {
    const auto ehit = edge_hints.find(kv.first);
    if (ehit != edge_hints.end() && ehit->second.is_physical) {
      ++phys_edges;
    }
  }

  const double r_phys = static_cast<double>(phys_edges) /
                        static_cast<double>(std::max<std::size_t>(1, total_edges));
  if (r_phys == 0.0) {
    return ComputeLayeredLayout(blocks, conns, hints, cfg, edge_hints,
                                area_parent_map);
  }
  if (total_edges > 0 && phys_edges == total_edges) {
    return ComputeElectricalLayout(blocks, conns, hints, cfg, edge_hints,
                                   area_parent_map);
  }
  return ComputeHybridLayout(blocks, conns, hints, cfg, edge_hints,
                             area_parent_map);
}

namespace electrical_detail {

std::vector<Pin> ApplyPhysicalPose(const std::vector<Pin>& pins,
                                   bool orig_flipped, int orig_qt,
                                   bool target_flipped, int target_qt) {
  return localroute::ApplyPhysicalPose(pins, orig_flipped, orig_qt,
                                         target_flipped, target_qt);
}

void PlaceSparsePivotStressTrackB(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<EquipotentialNet>& nets, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects, Rect orig_bbox, bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out) {
  localroute::PlaceSparsePivotStressTrackB(
      movable_ids, blocks, conns, hints, edge_hints, nets, cfg, locked_rects,
      orig_bbox, has_orig_bbox, placed_blocks_out);
}

}  // namespace electrical_detail

}  // namespace localroute
