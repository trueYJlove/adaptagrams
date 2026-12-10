#include "busbar_sld_internal.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "busbar_sld_layout.h"
#include "electrical_layout_internal.h"
#include "electrical_placement_solvers.h"
#include "geometry_utils.h"

namespace localroute {
namespace sld_detail {
namespace {

// 1D deterministic minimum-spacing solver preserving cluster centroid.
void EnforceMinSpacing1D(std::vector<double>* pos, double spacing) {
  if (!pos || pos->size() <= 1 || !std::isfinite(spacing) || spacing <= 0.0) {
    return;
  }
  double fallback = 0.0;
  for (double v : *pos) {
    if (std::isfinite(v)) {
      fallback = v;
      break;
    }
  }
  for (double& v : *pos) {
    if (!std::isfinite(v)) {
      v = fallback;
    } else {
      fallback = v;
    }
  }
  *pos = electrical_detail::Solve1DVpsc(
      *pos, std::vector<double>(pos->size(), 0.0), spacing);
}

void EnforceBoundedMinSpacing1D(std::vector<double>* pos, double spacing,
                                double lo, double hi) {
  if (!pos || pos->empty()) {
    return;
  }
  double clean_lo = FiniteOr(lo, 0.0);
  double clean_hi = FiniteOr(hi, clean_lo);
  if (clean_lo > clean_hi) {
    const double mid = 0.5 * (clean_lo + clean_hi);
    clean_lo = mid;
    clean_hi = mid;
  }
  const std::size_t n = pos->size();
  if (n == 1) {
    (*pos)[0] = std::clamp(FiniteOr((*pos)[0], 0.5 * (clean_lo + clean_hi)),
                           clean_lo, clean_hi);
    return;
  }
  const double avail = clean_hi - clean_lo;
  const double safe_spacing =
      (std::isfinite(spacing) && spacing > 0.0) ? spacing : 1.0;
  if (static_cast<double>(n - 1) * safe_spacing >= avail - 1e-9) {
    for (std::size_t i = 0; i < n; ++i) {
      (*pos)[i] = clean_lo + avail * static_cast<double>(i) /
                                 static_cast<double>(n - 1);
    }
    return;
  }
  EnforceMinSpacing1D(pos, safe_spacing);
  if (pos->front() < clean_lo) {
    (*pos)[0] = std::max((*pos)[0], clean_lo);
    for (std::size_t i = 1; i < n; ++i) {
      (*pos)[i] = std::max((*pos)[i], (*pos)[i - 1] + safe_spacing);
    }
  }
  if (pos->back() > clean_hi) {
    (*pos)[n - 1] = std::min((*pos)[n - 1], clean_hi);
    for (std::size_t i = n - 1; i > 0; --i) {
      (*pos)[i - 1] = std::min((*pos)[i - 1], (*pos)[i] - safe_spacing);
    }
  }
}

void OrderRadialsAlongMainRail(
    bool is_top,
    const std::unordered_map<Id, std::size_t>* external_deg,
    const std::unordered_map<Id, std::pair<double, double>>* external_peer_dir,
    std::vector<SubstationBusRadial>* rad_out,
    int prefer_center_side = 0,
    int* out_flank_bias = nullptr) {
  if (out_flank_bias) *out_flank_bias = 0;
  if (!rad_out || rad_out->size() <= 1 || !external_deg ||
      external_deg->empty()) {
    return;
  }

  std::vector<SubstationBusRadial> ext_rads;
  std::vector<SubstationBusRadial> loc_rads;
  ext_rads.reserve(rad_out->size());
  loc_rads.reserve(rad_out->size());
  for (SubstationBusRadial& r : *rad_out) {
    bool is_ext = false;
    for (Id mid : r.members) {
      if (external_deg->count(mid) != 0) {
        is_ext = true;
        break;
      }
    }
    if (is_ext) {
      ext_rads.push_back(std::move(r));
    } else {
      loc_rads.push_back(std::move(r));
    }
  }
  if (ext_rads.empty()) {
    *rad_out = std::move(loc_rads);
    return;
  }

  if (!external_peer_dir || external_peer_dir->empty()) {
    if (loc_rads.empty()) {
      *rad_out = std::move(ext_rads);
      return;
    }
    std::vector<SubstationBusRadial> reordered;
    reordered.reserve(ext_rads.size() + loc_rads.size());
    const std::size_t left_ext = (ext_rads.size() + 1u) / 2u;
    for (std::size_t i = 0; i < left_ext; ++i) {
      reordered.push_back(std::move(ext_rads[i]));
    }
    for (auto& lr : loc_rads) {
      reordered.push_back(std::move(lr));
    }
    for (std::size_t i = left_ext; i < ext_rads.size(); ++i) {
      reordered.push_back(std::move(ext_rads[i]));
    }
    *rad_out = std::move(reordered);
    return;
  }

  struct FlankItem {
    SubstationBusRadial rad;
    double dx = 0.0;
    double dy = 0.0;
    bool opposite_side = false;
  };
  std::vector<FlankItem> left_flank;
  std::vector<FlankItem> right_flank;
  std::vector<FlankItem> center_ext;

  for (SubstationBusRadial& r : ext_rads) {
    double sum_dx = 0.0;
    double sum_dy = 0.0;
    for (Id mid : r.members) {
      const auto pit = external_peer_dir->find(mid);
      if (pit != external_peer_dir->end()) {
        sum_dx += pit->second.first;
        sum_dy += pit->second.second;
      }
    }
    const bool opp = (is_top && sum_dy > 1.0) || (!is_top && sum_dy < -1.0);
    FlankItem fi{std::move(r), sum_dx, sum_dy, opp};
    if (sum_dx < -1.0) {
      left_flank.push_back(std::move(fi));
    } else if (sum_dx > 1.0) {
      right_flank.push_back(std::move(fi));
    } else {
      center_ext.push_back(std::move(fi));
    }
  }

  for (FlankItem& ci : center_ext) {
    bool put_left = (left_flank.size() <= right_flank.size());
    if (prefer_center_side < 0 && left_flank.size() <= right_flank.size() + 1) {
      put_left = true;
    } else if (prefer_center_side > 0 &&
               right_flank.size() <= left_flank.size() + 1) {
      put_left = false;
    }
    if (put_left) {
      left_flank.push_back(std::move(ci));
    } else {
      right_flank.push_back(std::move(ci));
    }
  }
  if (out_flank_bias) {
    *out_flank_bias = (left_flank.size() > right_flank.size())
                          ? -1
                          : ((right_flank.size() > left_flank.size()) ? 1 : 0);
  }

  // Opposite-side vertical connections go to the outermost corners of their
  // flank so they enter inter-station vertical channels directly without
  // crossing local feeders or sibling same-side lines.
  std::sort(left_flank.begin(), left_flank.end(),
            [](const FlankItem& a, const FlankItem& b) {
              if (a.opposite_side != b.opposite_side) return a.opposite_side;
              if (OrderedDoubleLess(a.dx, b.dx)) return true;
              if (OrderedDoubleLess(b.dx, a.dx)) return false;
              return a.rad.first_node < b.rad.first_node;
            });
  std::sort(right_flank.begin(), right_flank.end(),
            [](const FlankItem& a, const FlankItem& b) {
              if (a.opposite_side != b.opposite_side) return !a.opposite_side;
              if (OrderedDoubleLess(a.dx, b.dx)) return true;
              if (OrderedDoubleLess(b.dx, a.dx)) return false;
              return a.rad.first_node < b.rad.first_node;
            });

  std::vector<SubstationBusRadial> reordered;
  reordered.reserve(left_flank.size() + loc_rads.size() + right_flank.size());
  for (auto& fi : left_flank) reordered.push_back(std::move(fi.rad));
  for (auto& lr : loc_rads) reordered.push_back(std::move(lr));
  for (auto& fi : right_flank) reordered.push_back(std::move(fi.rad));
  *rad_out = std::move(reordered);
}

bool TryDetectSubstationBayCluster(
    const std::vector<Id>& comp_nodes,
    const std::vector<Id>& comp_buses,
    const std::unordered_set<Id>& busbar_set,
    const std::unordered_map<Id, std::vector<Id>>& uniq_nbrs,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncidentEdge>>& adj,
    const LayoutConfig& cfg,
    const std::unordered_map<Id, std::size_t>* external_deg,
    const std::unordered_map<Id, std::pair<double, double>>* external_peer_dir,
    SubstationBayCluster* out_cluster) {
  if (comp_buses.size() < 2) {
    return false;
  }
  std::unordered_set<Id> comp_set(comp_nodes.begin(), comp_nodes.end());
  std::unordered_map<Id, int> b_dfn, b_low;
  int b_timer = 0;
  struct UndirPair {
    Id u = 0;
    Id v = 0;
  };
  std::vector<UndirPair> b_stack;
  std::vector<std::vector<UndirPair>> b_bccs;

  std::vector<Id> sorted_nodes = comp_nodes;
  std::sort(sorted_nodes.begin(), sorted_nodes.end());
  auto tarjan_orig = [&](auto& self, Id u, Id parent) -> void {
    b_dfn[u] = b_low[u] = ++b_timer;
    for (Id v : uniq_nbrs.at(u)) {
      if (v == parent) continue;
      if (!b_dfn.count(v)) {
        b_stack.push_back({u, v});
        self(self, v, u);
        b_low[u] = std::min(b_low[u], b_low[v]);
        if (b_low[v] >= b_dfn[u]) {
          std::vector<UndirPair> comp_e;
          while (!b_stack.empty()) {
            UndirPair top = b_stack.back();
            b_stack.pop_back();
            comp_e.push_back(top);
            if ((top.u == u && top.v == v) || (top.u == v && top.v == u)) {
              break;
            }
          }
          b_bccs.push_back(std::move(comp_e));
        }
      } else if (b_dfn[v] < b_dfn[u]) {
        b_stack.push_back({u, v});
        b_low[u] = std::min(b_low[u], b_dfn[v]);
      }
    }
  };
  for (Id u : sorted_nodes) {
    if (!b_dfn.count(u)) {
      tarjan_orig(tarjan_orig, u, 0);
    }
  }

  int multi_bus_bcc_count = 0;
  std::vector<UndirPair> main_bcc_edges;
  std::unordered_set<Id> main_bcc_buses;
  for (const auto& ce : b_bccs) {
    if (ce.size() < 2) continue;
    std::unordered_set<Id> buses;
    for (const UndirPair& e : ce) {
      if (busbar_set.count(e.u)) buses.insert(e.u);
      if (busbar_set.count(e.v)) buses.insert(e.v);
    }
    if (buses.size() >= 2) {
      ++multi_bus_bcc_count;
      main_bcc_edges = ce;
      main_bcc_buses = std::move(buses);
    }
  }
  if (multi_bus_bcc_count != 1 || main_bcc_buses.size() != 2) {
    return false;
  }

  std::vector<Id> pair_buses(main_bcc_buses.begin(), main_bcc_buses.end());
  std::sort(pair_buses.begin(), pair_buses.end());
  const Id bus_a = pair_buses[0];
  const Id bus_b = pair_buses[1];

  const auto hait = hints.find(bus_a);
  const auto hbit = hints.find(bus_b);
  const double kv_a =
      (hait != hints.end() && std::isfinite(hait->second.voltage_level_kv))
          ? hait->second.voltage_level_kv
          : 0.0;
  const double kv_b =
      (hbit != hints.end() && std::isfinite(hbit->second.voltage_level_kv))
          ? hbit->second.voltage_level_kv
          : 0.0;
  if (kv_a > 0.0 && kv_b > 0.0 &&
      std::abs(kv_a - kv_b) > 1e-3 * std::max(kv_a, kv_b) + 1e-3) {
    return false;
  }

  std::unordered_map<Id, std::vector<Id>> bcc_adj;
  std::unordered_set<Id> bcc_verts;
  for (const UndirPair& e : main_bcc_edges) {
    bcc_adj[e.u].push_back(e.v);
    bcc_adj[e.v].push_back(e.u);
    bcc_verts.insert(e.u);
    bcc_verts.insert(e.v);
  }
  for (auto& kv : bcc_adj) {
    std::sort(kv.second.begin(), kv.second.end());
    kv.second.erase(std::unique(kv.second.begin(), kv.second.end()),
                    kv.second.end());
    if (!busbar_set.count(kv.first) && kv.second.size() != 2) {
      return false;
    }
  }

  std::vector<SubstationBay> bays;
  std::unordered_set<Id> used_bay_starts;
  int bays_with_breaker = 0;
  bool any_bay_has_isolation = false;
  for (Id start_node : bcc_adj[bus_a]) {
    if (start_node == bus_b || used_bay_starts.count(start_node)) {
      return false;
    }
    SubstationBay bay;
    Id prev = bus_a;
    Id cur = start_node;
    std::unordered_set<Id> seen_in_bay{bus_a};
    bool bay_has_isolation = false;
    while (cur != bus_b) {
      if (!seen_in_bay.insert(cur).second || busbar_set.count(cur)) {
        return false;
      }
      bay.series_blocks.push_back(cur);
      const auto hit = hints.find(cur);
      if (hit != hints.end()) {
        const ElectricalRole role = hit->second.electrical_role;
        if (role == ElectricalRole::kTransmissionLine ||
            role == ElectricalRole::kSource ||
            role == ElectricalRole::kLoad ||
            role == ElectricalRole::kGroundRef ||
            role == ElectricalRole::kFaultBranch) {
          return false;
        }
        if (role == ElectricalRole::kIsolationBarrier) {
          bay_has_isolation = true;
          ++bay.isolation_count;
        }
        if (role == ElectricalRole::kBreakerSwitch) {
          ++bay.breaker_count;
        }
      }
      const auto& bn = bcc_adj.at(cur);
      Id nxt = 0;
      for (Id cand : bn) {
        if (cand != prev) {
          nxt = cand;
          break;
        }
      }
      if (nxt == 0) {
        return false;
      }
      prev = cur;
      cur = nxt;
    }
    if (bay.series_blocks.empty() || bay.series_blocks.size() > 7 ||
        (bay_has_isolation && bay.breaker_count == 0)) {
      return false;
    }
    used_bay_starts.insert(start_node);
    if (bay.breaker_count > 0) {
      ++bays_with_breaker;
    }
    if (bay_has_isolation) {
      any_bay_has_isolation = true;
    }
    bays.push_back(std::move(bay));
  }

  if (bays.size() < 2 || bays_with_breaker < 2) {
    return false;
  }
  if (any_bay_has_isolation) {
    const bool explicit_same_kv =
        (kv_a > 0.0 && kv_b > 0.0 &&
         std::abs(kv_a - kv_b) <= 1e-3 * std::max(kv_a, kv_b) + 1e-3);
    const std::uint32_t grp_a =
        (hait != hints.end()) ? hait->second.substation_group_id : 0u;
    const std::uint32_t grp_b =
        (hbit != hints.end()) ? hbit->second.substation_group_id : 0u;
    const bool same_explicit_group = (grp_a != 0u && grp_a == grp_b);
    if (!explicit_same_kv && !same_explicit_group) {
      return false;
    }
  }

  std::unordered_set<Id> claimed = bcc_verts;
  auto collect_feeder_bfs = [&](Id root_anchor, Id first_peer,
                                std::vector<Id>* members_out) -> bool {
    if (!claimed.insert(first_peer).second) {
      return false;
    }
    std::queue<Id> q;
    q.push(first_peer);
    members_out->push_back(first_peer);
    while (!q.empty()) {
      const Id u = q.front();
      q.pop();
      const auto ait = adj.find(u);
      if (ait == adj.end()) continue;
      std::vector<IncidentEdge> inc = ait->second;
      std::sort(inc.begin(), inc.end(),
                [](const IncidentEdge& x, const IncidentEdge& y) {
                  if (x.peer != y.peer) return x.peer < y.peer;
                  return x.cid < y.cid;
                });
      for (const IncidentEdge& ie : inc) {
        if (ie.peer == root_anchor) continue;
        if (bcc_verts.count(ie.peer)) {
          return false;
        }
        if (claimed.insert(ie.peer).second) {
          members_out->push_back(ie.peer);
          q.push(ie.peer);
        }
      }
    }
    return !members_out->empty();
  };

  for (SubstationBay& bay : bays) {
    const std::size_t L = bay.series_blocks.size();
    for (std::size_t s_idx = 0; s_idx < L; ++s_idx) {
      const Id sb = bay.series_blocks[s_idx];
      const Id prev_in_bay =
          (s_idx == 0) ? bus_a : bay.series_blocks[s_idx - 1];
      const Id next_in_bay =
          (s_idx + 1 == L) ? bus_b : bay.series_blocks[s_idx + 1];
      Id pin_prev = 0;
      Id pin_next = 0;
      const auto ait = adj.find(sb);
      if (ait == adj.end()) continue;
      for (const IncidentEdge& ie : ait->second) {
        if (ie.peer == prev_in_bay) pin_prev = ie.my_pin;
        if (ie.peer == next_in_bay) pin_next = ie.my_pin;
      }
      std::vector<IncidentEdge> inc = ait->second;
      std::sort(inc.begin(), inc.end(),
                [](const IncidentEdge& x, const IncidentEdge& y) {
                  if (x.peer != y.peer) return x.peer < y.peer;
                  return x.cid < y.cid;
                });
      for (const IncidentEdge& ie : inc) {
        if (bcc_verts.count(ie.peer) || claimed.count(ie.peer)) continue;
        BayTapFeeder tf;
        tf.anchor_block = sb;
        tf.first_feeder_block = ie.peer;
        if (ie.my_pin != 0 && ie.my_pin == pin_next) {
          tf.tap_slot_pos = static_cast<double>(s_idx) + 0.5;
        } else if (ie.my_pin != 0 && ie.my_pin == pin_prev) {
          tf.tap_slot_pos = static_cast<double>(s_idx) - 0.5;
        } else {
          tf.tap_slot_pos = static_cast<double>(s_idx);
        }
        if (!collect_feeder_bfs(sb, ie.peer, &tf.members)) {
          return false;
        }
        bay.tap_feeders.push_back(std::move(tf));
      }
    }
    std::sort(bay.tap_feeders.begin(), bay.tap_feeders.end(),
              [](const BayTapFeeder& x, const BayTapFeeder& y) {
                if (OrderedDoubleLess(x.tap_slot_pos, y.tap_slot_pos)) return true;
                if (OrderedDoubleLess(y.tap_slot_pos, x.tap_slot_pos)) return false;
                return x.first_feeder_block < y.first_feeder_block;
              });
    if (bay.tap_feeders.empty() && bay.breaker_count >= 1) {
      bay.is_bus_coupler = true;
    }
  }

  auto collect_bus_radials =
      [&](Id bus_id, std::vector<SubstationBusRadial>* rad_out) -> bool {
    const auto ait = adj.find(bus_id);
    if (ait == adj.end()) return true;
    std::vector<IncidentEdge> inc = ait->second;
    std::sort(inc.begin(), inc.end(),
              [](const IncidentEdge& x, const IncidentEdge& y) {
                if (x.peer != y.peer) return x.peer < y.peer;
                return x.cid < y.cid;
              });
    for (const IncidentEdge& ie : inc) {
      if (bcc_verts.count(ie.peer) || claimed.count(ie.peer)) continue;
      SubstationBusRadial br;
      br.first_node = ie.peer;
      if (!collect_feeder_bfs(bus_id, ie.peer, &br.members)) {
        return false;
      }
      rad_out->push_back(std::move(br));
    }
    std::sort(rad_out->begin(), rad_out->end(),
              [](const SubstationBusRadial& a, const SubstationBusRadial& b) {
                return a.first_node < b.first_node;
              });
    return true;
  };

  std::vector<SubstationBusRadial> rads_a;
  std::vector<SubstationBusRadial> rads_b;
  if (!collect_bus_radials(bus_a, &rads_a) ||
      !collect_bus_radials(bus_b, &rads_b)) {
    return false;
  }
  if (claimed.size() != comp_set.size()) {
    return false;
  }

  std::vector<SubstationBay> feeder_bays;
  std::vector<SubstationBay> coupler_bays;
  for (SubstationBay& b : bays) {
    if (b.is_bus_coupler) {
      coupler_bays.push_back(std::move(b));
    } else {
      feeder_bays.push_back(std::move(b));
    }
  }
  if (feeder_bays.empty()) {
    for (const SubstationBay& cb : coupler_bays) {
      if (cb.breaker_count < 1 ||
          (cb.breaker_count + cb.isolation_count) !=
              static_cast<int>(cb.series_blocks.size()) ||
          cb.series_blocks.size() > 3) {
        return false;
      }
    }
  }

  auto rail_can_be_horizontal = [&](Id rail_id) -> bool {
    const auto rhit = hints.find(rail_id);
    const BlockLayoutHint rh =
        (rhit != hints.end()) ? rhit->second : BlockLayoutHint{};
    const int qt = ChooseBusbarQuarterTurn(
        orig_blocks.at(rail_id), rh, /*prefer_vertical=*/false, cfg);
    return !IsBusbarVerticalAtQt(orig_blocks.at(rail_id), rh, qt);
  };
  if (!rail_can_be_horizontal(bus_a) || !rail_can_be_horizontal(bus_b)) {
    return false;
  }

  auto bay_less = [](const SubstationBay& x, const SubstationBay& y) {
    if (x.series_blocks.front() != y.series_blocks.front()) {
      return x.series_blocks.front() < y.series_blocks.front();
    }
    return x.series_blocks.size() < y.series_blocks.size();
  };
  std::sort(feeder_bays.begin(), feeder_bays.end(), bay_less);
  std::sort(coupler_bays.begin(), coupler_bays.end(), bay_less);

  SubstationBayCluster cluster;
  cluster.bus_top = bus_a;
  cluster.bus_bot = bus_b;
  const std::size_t mid_ins = feeder_bays.size() / 2;
  cluster.bays.reserve(feeder_bays.size() + coupler_bays.size());
  for (std::size_t i = 0; i < mid_ins; ++i) {
    cluster.bays.push_back(std::move(feeder_bays[i]));
  }
  for (auto& cb : coupler_bays) {
    cluster.bays.push_back(std::move(cb));
  }
  for (std::size_t i = mid_ins; i < feeder_bays.size(); ++i) {
    cluster.bays.push_back(std::move(feeder_bays[i]));
  }
  cluster.top_bus_radials = std::move(rads_a);
  cluster.bot_bus_radials = std::move(rads_b);

  // Swap bus_top / bus_bot polarity when all intra-station blocks allow full
  // 4-way orientation and cross-cluster connections pull bus_a below bus_b.
  if (external_peer_dir && !external_peer_dir->empty()) {
    bool can_swap_rails = cfg.auto_rotate_physical_components;
    for (Id bid : comp_nodes) {
      if (bid == bus_a || bid == bus_b) continue;
      const auto hit = hints.find(bid);
      const BlockLayoutHint h =
          (hit != hints.end()) ? hit->second : BlockLayoutHint{};
      if (h.locked || h.orientation_locked ||
          (!busbar_set.count(bid) &&
           (h.allowed_orientations_mask & 0x0Fu) != 0x0Fu)) {
        can_swap_rails = false;
        break;
      }
    }
    if (can_swap_rails) {
      auto rail_pull_y = [&](Id rail_id,
                             const std::vector<SubstationBusRadial>& rads) {
        double py = 0.0;
        if (const auto pit = external_peer_dir->find(rail_id);
            pit != external_peer_dir->end()) {
          py += pit->second.second;
        }
        for (const SubstationBusRadial& r : rads) {
          for (Id mid : r.members) {
            if (const auto mpit = external_peer_dir->find(mid);
                mpit != external_peer_dir->end()) {
              py += mpit->second.second;
            }
          }
        }
        return py;
      };
      const double pull_a = rail_pull_y(bus_a, cluster.top_bus_radials);
      const double pull_b = rail_pull_y(bus_b, cluster.bot_bus_radials);
      if (pull_a - pull_b > 10.0) {
        cluster.bus_top = bus_b;
        cluster.bus_bot = bus_a;
        std::swap(cluster.top_bus_radials, cluster.bot_bus_radials);
        for (SubstationBay& bay : cluster.bays) {
          std::reverse(bay.series_blocks.begin(), bay.series_blocks.end());
          const std::size_t L = bay.series_blocks.size();
          if (L > 0) {
            for (BayTapFeeder& tf : bay.tap_feeders) {
              tf.tap_slot_pos =
                  static_cast<double>(L - 1u) - tf.tap_slot_pos;
            }
            std::sort(bay.tap_feeders.begin(), bay.tap_feeders.end(),
                      [](const BayTapFeeder& x, const BayTapFeeder& y) {
                        if (OrderedDoubleLess(x.tap_slot_pos, y.tap_slot_pos)) {
                          return true;
                        }
                        if (OrderedDoubleLess(y.tap_slot_pos, x.tap_slot_pos)) {
                          return false;
                        }
                        return x.first_feeder_block < y.first_feeder_block;
                      });
          }
        }
      }
    }
  }

  int top_flank_bias = 0;
  OrderRadialsAlongMainRail(true, external_deg, external_peer_dir,
                            &cluster.top_bus_radials, /*prefer_center_side=*/0,
                            &top_flank_bias);
  int bot_center_pref = -top_flank_bias;
  if (bot_center_pref == 0 && external_peer_dir) {
    if (const auto pit = external_peer_dir->find(cluster.bus_top);
        pit != external_peer_dir->end()) {
      if (pit->second.first > 1.0) {
        bot_center_pref = 1;
      } else if (pit->second.first < -1.0) {
        bot_center_pref = -1;
      }
    }
  }
  OrderRadialsAlongMainRail(false, external_deg, external_peer_dir,
                            &cluster.bot_bus_radials, bot_center_pref, nullptr);

  *out_cluster = std::move(cluster);
  return true;
}

}  // namespace

bool IsQuarterTurnAllowed(const BlockLayoutHint& h, int cand_qt,
                          const LayoutConfig& cfg) {
  const int orig_qt = NormalizeQuarterTurns(h.quarter_turns);
  const int norm_cand = NormalizeQuarterTurns(cand_qt);
  if (norm_cand == orig_qt) {
    return true;
  }
  if (!cfg.auto_rotate_physical_components || h.orientation_locked) {
    return false;
  }
  const std::uint8_t bit = static_cast<std::uint8_t>(
      1u << ((h.is_flipped ? 4 : 0) + norm_cand));
  return (h.allowed_orientations_mask & bit) != 0;
}

int ResolveAllowedQuarterTurn(const BlockLayoutHint& h, int target_qt,
                              const LayoutConfig& cfg) {
  const int orig_qt = NormalizeQuarterTurns(h.quarter_turns);
  const int norm_qt = NormalizeQuarterTurns(target_qt);
  return IsQuarterTurnAllowed(h, norm_qt, cfg) ? norm_qt : orig_qt;
}

bool IsBusbarVerticalAtQt(const Block& orig_blk, const BlockLayoutHint& h,
                          int target_qt) {
  const Rect orig_r = SanitizeRect(orig_blk.rect);
  const bool orig_rect_vert = (orig_r.b - orig_r.t) > (orig_r.r - orig_r.l);
  const int orig_qt = NormalizeQuarterTurns(h.quarter_turns);
  const int norm_qt = NormalizeQuarterTurns(target_qt);
  const bool swap_wh = (((norm_qt ^ orig_qt) & 1) != 0);
  return swap_wh ? !orig_rect_vert : orig_rect_vert;
}

int ChooseBusbarQuarterTurn(const Block& orig_blk, const BlockLayoutHint& h,
                            bool prefer_vertical, const LayoutConfig& cfg) {
  const int orig_qt = NormalizeQuarterTurns(h.quarter_turns);
  if (IsBusbarVerticalAtQt(orig_blk, h, orig_qt) == prefer_vertical) {
    return orig_qt;
  }
  const int preferred_order[4] = {
      prefer_vertical ? 1 : 0, prefer_vertical ? 3 : 2,
      prefer_vertical ? 0 : 1, prefer_vertical ? 2 : 3};
  for (int cand : preferred_order) {
    if (IsBusbarVerticalAtQt(orig_blk, h, cand) == prefer_vertical &&
        IsQuarterTurnAllowed(h, cand, cfg)) {
      return cand;
    }
  }
  return orig_qt;
}

int ChooseBestQuarterTurns(
    const Block& orig_blk, const BlockLayoutHint& hint,
    const std::vector<std::pair<Id, std::pair<double, double>>>& pin_targets,
    int fallback_qt, const LayoutConfig& cfg) {
  const int orig_qt = NormalizeQuarterTurns(hint.quarter_turns);
  if (!cfg.auto_rotate_physical_components || hint.orientation_locked) {
    return orig_qt;
  }

  int best_qt = orig_qt;
  double best_score = -std::numeric_limits<double>::infinity();
  for (int cand = 0; cand < 4; ++cand) {
    if (!IsQuarterTurnAllowed(hint, cand, cfg)) {
      continue;
    }
    const std::vector<Pin> cand_pins = electrical_detail::ApplyPhysicalPose(
        orig_blk.pins, hint.is_flipped, orig_qt, hint.is_flipped, cand);
    double score = 0.0;
    for (const auto& pt : pin_targets) {
      const double len = std::hypot(pt.second.first, pt.second.second);
      if (len <= 1e-6) {
        continue;
      }
      const double tx = pt.second.first / len;
      const double ty = pt.second.second / len;
      for (const Pin& p : cand_pins) {
        if (p.id == pt.first) {
          const auto uv = DirUnitVector(PrimaryDir(p.dirs));
          score += uv.first * tx + uv.second * ty;
          break;
        }
      }
    }
    if (cand == fallback_qt) {
      score += 1e-4;
    } else if (cand == orig_qt) {
      score += 5e-5;
    }
    if (score > best_score + 1e-9) {
      best_score = score;
      best_qt = cand;
    }
  }
  return best_qt;
}

void ApplyBlockOrientation(
    Id bid, int target_qt,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg,
    std::unordered_map<Id, Block>* working_blocks,
    std::unordered_map<Id, int>* chosen_qts) {
  const auto bit = orig_blocks.find(bid);
  if (bit == orig_blocks.end()) return;
  const auto hit = hints.find(bid);
  const BlockLayoutHint h = (hit != hints.end()) ? hit->second : BlockLayoutHint{};
  const int orig_qt = NormalizeQuarterTurns(h.quarter_turns);
  const int norm_qt = ResolveAllowedQuarterTurn(h, target_qt, cfg);
  (*chosen_qts)[bid] = norm_qt;
  (*working_blocks)[bid].pins = electrical_detail::ApplyPhysicalPose(
      bit->second.pins, h.is_flipped, orig_qt, h.is_flipped, norm_qt);
}

std::pair<double, double> OrientedDims(
    Id bid, int target_qt,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg) {
  const Rect r = SanitizeRect(orig_blocks.at(bid).rect);
  const double rw = r.r - r.l;
  const double rh = r.b - r.t;
  const auto hit = hints.find(bid);
  const BlockLayoutHint h = (hit != hints.end()) ? hit->second : BlockLayoutHint{};
  const int orig_qt = NormalizeQuarterTurns(h.quarter_turns);
  const int norm_qt = ResolveAllowedQuarterTurn(h, target_qt, cfg);
  const bool swap_wh = (((norm_qt ^ orig_qt) & 1) != 0);
  return swap_wh ? std::make_pair(rh, rw) : std::make_pair(rw, rh);
}

void SolveBusbarResizingAndPins(
    Id bus_id,
    int target_qt,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncidentEdge>>& adj,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, Block>& working_blocks,
    const LayoutConfig& cfg,
    Rect* bus_rect_inout,
    std::vector<Pin>* bus_pins_out,
    bool allow_expand_override,
    bool clamp_unaligned_face) {
  const auto bit = orig_blocks.find(bus_id);
  if (bit == orig_blocks.end()) return;
  const Block& orig_blk = bit->second;
  const auto hit = hints.find(bus_id);
  const BlockLayoutHint h = (hit != hints.end()) ? hit->second : BlockLayoutHint{};
  const int orig_qt = NormalizeQuarterTurns(h.quarter_turns);
  const int norm_qt = ResolveAllowedQuarterTurn(h, target_qt, cfg);
  const bool vert = IsBusbarVerticalAtQt(orig_blk, h, norm_qt);
  const bool horz = !vert;

  const Rect orig_r = SanitizeRect(orig_blk.rect);
  const double thickness = std::clamp(
      std::min(orig_r.r - orig_r.l, orig_r.b - orig_r.t), 4.0, 24.0);
  const double intrinsic_span =
      std::max(1.0, std::max(orig_r.r - orig_r.l, orig_r.b - orig_r.t));
  const Rect cur_r = SanitizeRect(*bus_rect_inout);
  const double b_cx = 0.5 * (cur_r.l + cur_r.r);
  const double b_cy = 0.5 * (cur_r.t + cur_r.b);
  const double min_span = std::max(24.0, FiniteOr(h.min_busbar_span, 56.0));
  const double end_margin =
      std::max(8.0, FiniteOr(cfg.sld_busbar_end_margin, 16.0));
  const bool can_resize = h.allow_busbar_resize && allow_expand_override;

  *bus_pins_out = electrical_detail::ApplyPhysicalPose(
      orig_blk.pins, h.is_flipped, orig_qt, h.is_flipped, norm_qt);

  if (!h.allow_busbar_pin_slide) {
    double keep_span = intrinsic_span;
    if (!allow_expand_override) {
      keep_span = std::max(
          1.0, horz ? (cur_r.r - cur_r.l) : (cur_r.b - cur_r.t));
    } else if (can_resize) {
      keep_span = std::max(min_span, intrinsic_span);
    }
    if (horz) {
      *bus_rect_inout = {b_cx - 0.5 * keep_span, b_cy - 0.5 * thickness,
                         b_cx + 0.5 * keep_span, b_cy + 0.5 * thickness};
    } else {
      *bus_rect_inout = {b_cx - 0.5 * thickness, b_cy - 0.5 * keep_span,
                         b_cx + 0.5 * thickness, b_cy + 0.5 * keep_span};
    }
    return;
  }

  std::unordered_map<Id, std::vector<const IncidentEdge*>> pin_edges;
  if (const auto ait = adj.find(bus_id); ait != adj.end()) {
    for (const IncidentEdge& ie : ait->second) {
      if (ie.my_pin != 0) {
        pin_edges[ie.my_pin].push_back(&ie);
      }
    }
  }

  enum class ExitFace { kSide0, kSide1, kEndMin, kEndMax };
  struct ResolvedSlot {
    PinSlot slot;
    ExitFace face = ExitFace::kSide0;
  };
  std::vector<PinSlot> side0_slots;
  std::vector<PinSlot> side1_slots;
  std::unordered_map<Id, ResolvedSlot> resolved_by_pin;
  bool has_end_min = false;
  bool has_end_max = false;

  const double spacing = std::max(
      8.0, std::max(FiniteOr(h.busbar_pin_spacing, 24.0),
                    FiniteOr(cfg.sld_busbar_pin_spacing, 24.0)));

  for (const Pin& p : *bus_pins_out) {
    const auto pe_it = pin_edges.find(p.id);
    if (pe_it == pin_edges.end() || pe_it->second.empty()) {
      continue;
    }
    double sum_t = 0.0;
    double sum_perp = 0.0;
    double sum_peer_y = 0.0;
    int valid_peers = 0;
    int min_phase = -1;
    Id first_peer = 0;
    unsigned single_peer_dirs = 0;
    double single_peer_cx = 0.0;
    double single_peer_cy = 0.0;
    bool single_peer_is_vert_bus = false;
    for (const IncidentEdge* ie : pe_it->second) {
      const auto rpit = final_rects.find(ie->peer);
      const auto wpit = working_blocks.find(ie->peer);
      if (rpit == final_rects.end() || wpit == working_blocks.end()) {
        continue;
      }
      Point peer_pt{0.5 * (rpit->second.l + rpit->second.r),
                    0.5 * (rpit->second.t + rpit->second.b)};
      unsigned peer_dirs = 0;
      for (const Pin& pp : wpit->second.pins) {
        if (pp.id == ie->peer_pin) {
          peer_pt = PinPosition(rpit->second, pp);
          peer_dirs = pp.dirs;
          break;
        }
      }
      double target_t = horz ? peer_pt.x : peer_pt.y;
      if (peer_dirs != 0) {
        const unsigned pdir = PrimaryDir(peer_dirs);
        const bool aligned_face = horz ? ((pdir & (kUp | kDown)) != 0)
                                       : ((pdir & (kLeft | kRight)) != 0);
        const bool collinear_peer =
            horz ? (std::abs(peer_pt.y - b_cy) <= thickness + 12.0 &&
                    std::abs(peer_pt.x - b_cx) > 0.5 * min_span)
                 : (std::abs(peer_pt.x - b_cx) <= thickness + 12.0 &&
                    std::abs(peer_pt.y - b_cy) > 0.5 * min_span);
        if (clamp_unaligned_face && (!aligned_face || collinear_peer)) {
          const double b_axis = horz ? b_cx : b_cy;
          const double delta = target_t - b_axis;
          const double compact_off = std::min(std::abs(delta), spacing);
          target_t = b_axis + (delta >= 0.0 ? compact_off : -compact_off);
        }
      }
      sum_t += target_t;
      sum_perp += horz ? peer_pt.y : peer_pt.x;
      sum_peer_y += peer_pt.y;
      single_peer_dirs = peer_dirs;
      single_peer_cx = 0.5 * (rpit->second.l + rpit->second.r);
      single_peer_cy = 0.5 * (rpit->second.t + rpit->second.b);
      {
        const auto phit = hints.find(ie->peer);
        const bool peer_bus =
            (phit != hints.end() &&
             (phit->second.is_busbar ||
              phit->second.electrical_role == ElectricalRole::kBusbar));
        const bool peer_tall = (rpit->second.b - rpit->second.t) >
                               (rpit->second.r - rpit->second.l) + 1.0;
        single_peer_is_vert_bus = peer_bus && peer_tall;
      }
      if (first_peer == 0 || ie->peer < first_peer) {
        first_peer = ie->peer;
      }
      if (ie->phase_index >= 0 &&
          (min_phase < 0 || ie->phase_index < min_phase)) {
        min_phase = ie->phase_index;
      }
      ++valid_peers;
    }
    if (valid_peers == 0) {
      continue;
    }
    PinSlot slot;
    slot.pin_id = p.id;
    slot.t_ideal = sum_t / static_cast<double>(valid_peers);
    slot.t_final = slot.t_ideal;
    slot.phase = min_phase;
    slot.peer_block = first_peer;
    const double avg_perp = sum_perp / static_cast<double>(valid_peers);
    const double avg_peer_y = sum_peer_y / static_cast<double>(valid_peers);
    const double b_perp = horz ? b_cy : b_cx;
    const unsigned pdir = PrimaryDir(single_peer_dirs);
    const bool perp_face = horz ? ((pdir & (kUp | kDown)) != 0)
                                : ((pdir & (kLeft | kRight)) != 0);
    slot.is_local_aligned =
        (valid_peers == 1 && perp_face &&
         std::abs(avg_perp - b_perp) <= std::max(120.0, 2.5 * spacing));

    if (!horz && valid_peers == 1) {
      const bool aligned_perp = (std::abs(avg_perp - b_cx) <= 1e-3);
      const bool stacked_vert_bus =
          single_peer_is_vert_bus && (std::abs(single_peer_cx - b_cx) <= 1e-3);
      if (aligned_perp) {
        if (avg_peer_y < b_cy && (single_peer_dirs & kDown) && !has_end_min) {
          has_end_min = true;
          resolved_by_pin[p.id] = {slot, ExitFace::kEndMin};
          continue;
        }
        if (avg_peer_y > b_cy && (single_peer_dirs & kUp) && !has_end_max) {
          has_end_max = true;
          resolved_by_pin[p.id] = {slot, ExitFace::kEndMax};
          continue;
        }
      }
      if (stacked_vert_bus) {
        if (single_peer_cy < b_cy && !has_end_min) {
          has_end_min = true;
          resolved_by_pin[p.id] = {slot, ExitFace::kEndMin};
          continue;
        }
        if (single_peer_cy > b_cy && !has_end_max) {
          has_end_max = true;
          resolved_by_pin[p.id] = {slot, ExitFace::kEndMax};
          continue;
        }
      }
    }

    slot.is_positive_side = horz ? (avg_perp > b_cy) : (avg_perp > b_cx);
    if (slot.is_positive_side) {
      side1_slots.push_back(slot);
    } else {
      side0_slots.push_back(slot);
    }
  }

  auto slot_less = [](const PinSlot& a, const PinSlot& b) {
    if (OrderedDoubleLess(a.t_ideal, b.t_ideal)) return true;
    if (OrderedDoubleLess(b.t_ideal, a.t_ideal)) return false;
    const int pa =
        (a.phase < 0) ? std::numeric_limits<int>::max() : a.phase;
    const int pb =
        (b.phase < 0) ? std::numeric_limits<int>::max() : b.phase;
    if (pa != pb) return pa < pb;
    if (a.peer_block != b.peer_block) return a.peer_block < b.peer_block;
    return a.pin_id < b.pin_id;
  };

  double span_min = (horz ? b_cx : b_cy) - 0.5 * min_span;
  double span_max = (horz ? b_cx : b_cy) + 0.5 * min_span;

  if (!can_resize) {
    const double fixed_span = h.allow_busbar_resize
                                  ? std::max(1.0, horz ? (cur_r.r - cur_r.l)
                                                       : (cur_r.b - cur_r.t))
                                  : intrinsic_span;
    const double mid = horz ? b_cx : b_cy;
    span_min = mid - 0.5 * fixed_span;
    span_max = mid + 0.5 * fixed_span;
    double inner_lo = span_min + end_margin;
    double inner_hi = span_max - end_margin;
    if (inner_lo > inner_hi) {
      inner_lo = span_min + 0.1 * fixed_span;
      inner_hi = span_max - 0.1 * fixed_span;
    }
    auto project_bounded = [&](std::vector<PinSlot>* slots) {
      if (slots->empty()) return;
      std::sort(slots->begin(), slots->end(), slot_less);

      std::vector<std::size_t> anchors;
      std::vector<std::size_t> flex;
      anchors.reserve(slots->size());
      flex.reserve(slots->size());
      for (std::size_t i = 0; i < slots->size(); ++i) {
        if ((*slots)[i].is_local_aligned) {
          anchors.push_back(i);
        } else {
          flex.push_back(i);
        }
      }
      if (!anchors.empty() && !flex.empty()) {
        bool anchors_valid = true;
        for (std::size_t m = 0; m < anchors.size(); ++m) {
          const double t = (*slots)[anchors[m]].t_ideal;
          if (t < inner_lo - 1e-6 || t > inner_hi + 1e-6) {
            anchors_valid = false;
            break;
          }
          if (m > 0 &&
              t - (*slots)[anchors[m - 1]].t_ideal < spacing - 1e-6) {
            anchors_valid = false;
            break;
          }
        }
        if (anchors_valid) {
          const std::size_t G = anchors.size() + 1u;
          std::vector<std::pair<double, double>> gaps(G);
          gaps[0] = {inner_lo, (*slots)[anchors[0]].t_ideal - spacing};
          for (std::size_t m = 1; m < anchors.size(); ++m) {
            gaps[m] = {(*slots)[anchors[m - 1]].t_ideal + spacing,
                       (*slots)[anchors[m]].t_ideal - spacing};
          }
          gaps[G - 1] = {(*slots)[anchors.back()].t_ideal + spacing, inner_hi};
          std::vector<std::size_t> caps(G, 0u);
          for (std::size_t g = 0; g < G; ++g) {
            const double lo = gaps[g].first;
            const double hi = gaps[g].second;
            if (hi >= lo - 1e-6) {
              caps[g] = static_cast<std::size_t>(
                            std::floor(std::max(0.0, hi - lo + 1e-6) / spacing)) +
                        1u;
            }
          }
          std::vector<std::vector<std::size_t>> assigned(G);
          bool all_fit = true;
          for (std::size_t fi : flex) {
            const double t = (*slots)[fi].t_ideal;
            std::size_t best_g = G;
            double best_dist = std::numeric_limits<double>::max();
            for (std::size_t g = 0; g < G; ++g) {
              if (assigned[g].size() >= caps[g]) continue;
              const double clamped =
                  std::clamp(t, gaps[g].first, gaps[g].second);
              const double dist = std::abs(t - clamped);
              if (best_g == G || OrderedDoubleLess(dist, best_dist)) {
                best_dist = dist;
                best_g = g;
              }
            }
            if (best_g == G) {
              all_fit = false;
              break;
            }
            assigned[best_g].push_back(fi);
          }
          if (all_fit) {
            for (std::size_t ai : anchors) {
              (*slots)[ai].t_final = (*slots)[ai].t_ideal;
            }
            for (std::size_t g = 0; g < G; ++g) {
              auto& bucket = assigned[g];
              if (bucket.empty()) continue;
              std::sort(bucket.begin(), bucket.end(),
                        [&](std::size_t ia, std::size_t ib) {
                          return slot_less((*slots)[ia], (*slots)[ib]);
                        });
              std::vector<double> g_coords;
              g_coords.reserve(bucket.size());
              for (std::size_t idx : bucket) {
                g_coords.push_back((*slots)[idx].t_ideal);
              }
              EnforceBoundedMinSpacing1D(&g_coords, spacing, gaps[g].first,
                                         gaps[g].second);
              for (std::size_t p = 0; p < bucket.size(); ++p) {
                (*slots)[bucket[p]].t_final = g_coords[p];
              }
            }
            return;
          }
        }
      }

      std::vector<double> coords;
      coords.reserve(slots->size());
      for (const PinSlot& s : *slots) {
        coords.push_back(s.t_ideal);
      }
      EnforceBoundedMinSpacing1D(&coords, spacing, inner_lo, inner_hi);
      for (std::size_t i = 0; i < slots->size(); ++i) {
        (*slots)[i].t_final = coords[i];
      }
    };
    project_bounded(&side0_slots);
    project_bounded(&side1_slots);
  } else {
    auto project_unbounded = [&](std::vector<PinSlot>* slots) {
      if (slots->empty()) return;
      std::sort(slots->begin(), slots->end(), slot_less);
      if (slots->size() > 1) {
        std::vector<double> coords;
        coords.reserve(slots->size());
        for (const PinSlot& s : *slots) {
          coords.push_back(s.t_ideal);
        }
        EnforceMinSpacing1D(&coords, spacing);
        for (std::size_t i = 0; i < slots->size(); ++i) {
          (*slots)[i].t_final = coords[i];
        }
      }
    };
    project_unbounded(&side0_slots);
    project_unbounded(&side1_slots);
  }

  bool has_slots = false;
  double min_t = std::numeric_limits<double>::max();
  double max_t = std::numeric_limits<double>::lowest();
  for (const PinSlot& s : side0_slots) {
    resolved_by_pin[s.pin_id] = {s, ExitFace::kSide0};
    min_t = std::min(min_t, s.t_final);
    max_t = std::max(max_t, s.t_final);
    has_slots = true;
  }
  for (const PinSlot& s : side1_slots) {
    resolved_by_pin[s.pin_id] = {s, ExitFace::kSide1};
    min_t = std::min(min_t, s.t_final);
    max_t = std::max(max_t, s.t_final);
    has_slots = true;
  }

  if (can_resize && has_slots) {
    span_min = min_t - end_margin;
    span_max = max_t + end_margin;
    if (span_max - span_min < min_span) {
      const double mid = 0.5 * (span_min + span_max);
      span_min = mid - 0.5 * min_span;
      span_max = mid + 0.5 * min_span;
    }
  }
  const double span = std::max(1.0, span_max - span_min);
  if (horz) {
    *bus_rect_inout = {span_min, b_cy - 0.5 * thickness, span_max,
                       b_cy + 0.5 * thickness};
  } else {
    *bus_rect_inout = {b_cx - 0.5 * thickness, span_min,
                       b_cx + 0.5 * thickness, span_max};
  }

  for (Pin& p : *bus_pins_out) {
    const auto sit = resolved_by_pin.find(p.id);
    if (sit == resolved_by_pin.end()) {
      continue;
    }
    const ResolvedSlot& rsl = sit->second;
    if (rsl.face == ExitFace::kEndMin) {
      p.x = 0.5;
      p.y = 0.0;
      p.dirs = kUp;
      continue;
    }
    if (rsl.face == ExitFace::kEndMax) {
      p.x = 0.5;
      p.y = 1.0;
      p.dirs = kDown;
      continue;
    }
    const double norm_t =
        std::clamp((rsl.slot.t_final - span_min) / span, 0.0, 1.0);
    if (horz) {
      p.x = norm_t;
      p.y = rsl.slot.is_positive_side ? 1.0 : 0.0;
      p.dirs = rsl.slot.is_positive_side ? kDown : kUp;
    } else {
      p.y = norm_t;
      p.x = rsl.slot.is_positive_side ? 1.0 : 0.0;
      p.dirs = rsl.slot.is_positive_side ? kRight : kLeft;
    }
  }
}

bool TryLayoutSubstationBayMode2(
    const std::vector<Id>& comp_nodes,
    const std::vector<Id>& comp_buses,
    const std::unordered_set<Id>& busbar_set,
    const std::unordered_map<Id, std::vector<Id>>& uniq_nbrs,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncidentEdge>>& adj,
    const LayoutConfig& cfg,
    double origin_x,
    double origin_y,
    std::unordered_map<Id, Rect>* final_rects,
    std::unordered_map<Id, Block>* working_blocks,
    std::unordered_map<Id, int>* chosen_qts,
    Rect* comp_bbox_out,
    const std::unordered_map<Id, std::size_t>* external_deg,
    const std::unordered_map<Id, std::pair<double, double>>* external_peer_dir,
    std::unordered_set<Id>* mode2_main_rails_out) {
  SubstationBayCluster sub_cluster;
  if (!TryDetectSubstationBayCluster(
          comp_nodes, comp_buses, busbar_set, uniq_nbrs, orig_blocks, hints, adj,
          cfg, external_deg, external_peer_dir, &sub_cluster)) {
    return false;
  }

  const double grid = (cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap))
                          ? cfg.grid_snap
                          : 5.0;
  const double corridor_end =
      std::max(0.0, FiniteOr(cfg.corridor_end_clearance, 14.0));
  const double obs_buf = std::max(0.0, FiniteOr(cfg.obstacle_buffer, 7.0));
  const double stub_gap = std::max(36.0, corridor_end + 22.0);
  const double item_gap = std::max(14.0, 2.0 * obs_buf);

  if (mode2_main_rails_out) {
    mode2_main_rails_out->insert(sub_cluster.bus_top);
    mode2_main_rails_out->insert(sub_cluster.bus_bot);
  }
  std::unordered_map<Id, bool> bus_vertical;
  for (Id bid : comp_buses) {
    const auto hit = hints.find(bid);
    const BlockLayoutHint h =
        (hit != hints.end()) ? hit->second : BlockLayoutHint{};
    bus_vertical[bid] =
        IsBusbarVerticalAtQt(orig_blocks.at(bid), h,
                             NormalizeQuarterTurns(h.quarter_turns));
  }
  auto orient_main_rail = [&](Id rail_id) {
    const auto hit = hints.find(rail_id);
    const BlockLayoutHint h =
        (hit != hints.end()) ? hit->second : BlockLayoutHint{};
    const int qt = ChooseBusbarQuarterTurn(
        orig_blocks.at(rail_id), h, /*prefer_vertical=*/false, cfg);
    ApplyBlockOrientation(rail_id, qt, orig_blocks, hints, cfg, working_blocks,
                          chosen_qts);
    bus_vertical[rail_id] =
        IsBusbarVerticalAtQt(orig_blocks.at(rail_id), h, qt);
  };
  orient_main_rail(sub_cluster.bus_top);
  orient_main_rail(sub_cluster.bus_bot);

  struct MeasuredSubTree {
    double depth = 0.0;
    double cross_span = 0.0;
    double ox = 1.0;
    double oy = 0.0;
  };
  auto layout_sub_tree = [&](Id root_anchor,
                             const std::vector<Id>& members,
                             double ox, double oy, bool place_only,
                             double ax, double ay) -> MeasuredSubTree {
    MeasuredSubTree m_out;
    m_out.ox = ox;
    m_out.oy = oy;
    const bool along_y = (std::abs(oy) > std::abs(ox));
    const double dir_sign = along_y ? oy : ox;
    const int axis_qt = along_y ? 1 : 0;

    std::unordered_set<Id> member_set(members.begin(), members.end());
    std::unordered_map<Id, int> depth_of;
    depth_of[root_anchor] = 0;
    std::queue<Id> q;
    q.push(root_anchor);
    std::vector<Id> bfs_nodes;
    while (!q.empty()) {
      const Id u = q.front();
      q.pop();
      const auto ait = adj.find(u);
      if (ait == adj.end()) continue;
      std::vector<IncidentEdge> inc = ait->second;
      std::sort(inc.begin(), inc.end(),
                [](const IncidentEdge& x, const IncidentEdge& y) {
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
          q.push(ie.peer);
        }
      }
    }
    int max_d = 0;
    for (Id bid : bfs_nodes) {
      max_d = std::max(max_d, depth_of[bid]);
    }
    std::vector<std::vector<Id>> layers(static_cast<std::size_t>(max_d + 1));
    for (Id bid : bfs_nodes) {
      layers[static_cast<std::size_t>(depth_of[bid])].push_back(bid);
    }

    std::unordered_map<Id, int> node_qt;
    for (Id bid : bfs_nodes) {
      const auto hit = hints.find(bid);
      const BlockLayoutHint h =
          (hit != hints.end()) ? hit->second : BlockLayoutHint{};
      if (busbar_set.count(bid)) {
        const int qt =
            ChooseBusbarQuarterTurn(orig_blocks.at(bid), h, !along_y, cfg);
        node_qt[bid] = qt;
        bus_vertical[bid] =
            IsBusbarVerticalAtQt(orig_blocks.at(bid), h, qt);
        continue;
      }
      const ElectricalRole role = h.electrical_role;
      if (role == ElectricalRole::kSource || role == ElectricalRole::kLoad ||
          role == ElectricalRole::kGroundRef ||
          role == ElectricalRole::kFaultBranch) {
        std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
        if (const auto ait = adj.find(bid); ait != adj.end()) {
          for (const IncidentEdge& ie : ait->second) {
            pin_t.emplace_back(ie.my_pin, std::make_pair(-ox, -oy));
          }
        }
        node_qt[bid] =
            ChooseBestQuarterTurns(orig_blocks.at(bid), h, pin_t, 0, cfg);
      } else {
        std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
        const int my_d = depth_of[bid];
        if (const auto ait = adj.find(bid); ait != adj.end()) {
          for (const IncidentEdge& ie : ait->second) {
            const int pd =
                depth_of.count(ie.peer) ? depth_of[ie.peer] : (my_d - 1);
            const double sgn = (pd < my_d) ? -1.0 : 1.0;
            pin_t.emplace_back(ie.my_pin,
                               std::make_pair(sgn * ox, sgn * oy));
          }
        }
        node_qt[bid] = ChooseBestQuarterTurns(orig_blocks.at(bid), h, pin_t,
                                              axis_qt, cfg);
      }
    }

    double max_cross_span = 0.0;
    double cur_dist = stub_gap;
    std::unordered_map<Id, std::pair<double, double>> local_center;
    const double step_gap = std::max(item_gap, 16.0);
    for (int d = 1; d <= max_d; ++d) {
      const auto& row = layers[static_cast<std::size_t>(d)];
      if (row.empty()) continue;
      std::vector<std::pair<double, double>> item_dims;
      item_dims.reserve(row.size());
      double total_cross = 0.0;
      double max_along = 0.0;
      for (Id bid : row) {
        const auto dwh =
            OrientedDims(bid, node_qt[bid], orig_blocks, hints, cfg);
        double cross_dim = along_y ? dwh.first : dwh.second;
        if (busbar_set.count(bid) != 0) {
          const auto bhit = hints.find(bid);
          const bool can_resize_sub =
              (bhit == hints.end()) ? true : bhit->second.allow_busbar_resize;
          if (can_resize_sub) {
            const double min_sp =
                (bhit != hints.end())
                    ? std::max(56.0, FiniteOr(bhit->second.min_busbar_span, 56.0))
                    : 56.0;
            cross_dim = std::min(cross_dim, min_sp);
          }
        }
        const double along_dim = along_y ? dwh.second : dwh.first;
        item_dims.emplace_back(cross_dim, along_dim);
        max_along = std::max(max_along, along_dim);
      }
      for (std::size_t i = 0; i < row.size(); ++i) {
        total_cross += item_dims[i].first;
        if (i + 1 < row.size()) total_cross += step_gap;
      }
      max_cross_span = std::max(max_cross_span, total_cross);
      const double c_along = cur_dist + 0.5 * max_along;
      double cursor = -0.5 * total_cross;
      for (std::size_t i = 0; i < row.size(); ++i) {
        const double cw = item_dims[i].first;
        const double cc = (row.size() == 1) ? 0.0 : (cursor + 0.5 * cw);
        local_center[row[i]] = along_y
                                   ? std::make_pair(cc, dir_sign * c_along)
                                   : std::make_pair(dir_sign * c_along, cc);
        cursor += cw + step_gap;
      }
      cur_dist += max_along + stub_gap;
    }
    m_out.cross_span = std::max(28.0, max_cross_span);
    m_out.depth = cur_dist;

    if (place_only) {
      for (Id bid : bfs_nodes) {
        const int qt = node_qt[bid];
        ApplyBlockOrientation(bid, qt, orig_blocks, hints, cfg,
                              working_blocks, chosen_qts);
        const auto dwh = OrientedDims(bid, qt, orig_blocks, hints, cfg);
        const auto lc = local_center[bid];
        const double cx = SnapCoord(ax + lc.first, grid);
        const double cy = SnapCoord(ay + lc.second, grid);
        (*final_rects)[bid] = {cx - 0.5 * dwh.first, cy - 0.5 * dwh.second,
                               cx + 0.5 * dwh.first, cy + 0.5 * dwh.second};
      }
    }
    return m_out;
  };

  const std::size_t B = sub_cluster.bays.size();
  std::vector<std::vector<int>> series_qts(B);
  std::vector<std::vector<std::pair<double, double>>> series_dims(B);
  std::vector<std::vector<MeasuredSubTree>> tap_measures(B);
  std::vector<double> col_w(B, 28.0);
  std::vector<double> feeder_depth(B, 0.0);
  double rail_height = 180.0;

  for (std::size_t k = 0; k < B; ++k) {
    const SubstationBay& bay = sub_cluster.bays[k];
    const std::size_t L = bay.series_blocks.size();
    series_qts[k].resize(L, 1);
    series_dims[k].resize(L);
    double max_sb_h = 28.0;
    for (std::size_t i = 0; i < L; ++i) {
      const Id mbid = bay.series_blocks[i];
      const Id prev_b =
          (i == 0) ? sub_cluster.bus_top : bay.series_blocks[i - 1];
      const Id next_b =
          (i + 1 == L) ? sub_cluster.bus_bot : bay.series_blocks[i + 1];
      std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
      if (const auto ait = adj.find(mbid); ait != adj.end()) {
        for (const IncidentEdge& ie : ait->second) {
          if (ie.peer == prev_b) {
            pin_t.emplace_back(ie.my_pin, std::make_pair(0.0, -1.0));
          } else if (ie.peer == next_b) {
            pin_t.emplace_back(ie.my_pin, std::make_pair(0.0, 1.0));
          } else {
            pin_t.emplace_back(ie.my_pin, std::make_pair(1.0, 0.0));
          }
        }
      }
      const auto hit = hints.find(mbid);
      const BlockLayoutHint h =
          (hit != hints.end()) ? hit->second : BlockLayoutHint{};
      const int qt = ChooseBestQuarterTurns(orig_blocks.at(mbid), h, pin_t,
                                            /*fallback_qt=*/1, cfg);
      series_qts[k][i] = qt;
      const auto dwh = OrientedDims(mbid, qt, orig_blocks, hints, cfg);
      series_dims[k][i] = dwh;
      col_w[k] = std::max(col_w[k], dwh.first);
      max_sb_h = std::max(max_sb_h, dwh.second);
    }

    double max_tf_h = 0.0;
    double sum_tf_h = 0.0;
    tap_measures[k].reserve(bay.tap_feeders.size());
    for (const BayTapFeeder& tf : bay.tap_feeders) {
      const MeasuredSubTree md =
          layout_sub_tree(tf.anchor_block, tf.members, 1.0, 0.0, false, 0.0,
                          0.0);
      feeder_depth[k] = std::max(feeder_depth[k], md.depth);
      max_tf_h = std::max(max_tf_h, md.cross_span);
      sum_tf_h += md.cross_span;
      tap_measures[k].push_back(md);
    }
    const double step_k =
        std::max({max_sb_h + stub_gap, max_tf_h + item_gap + 16.0, 80.0});
    const double multi_tap_req_h =
        bay.tap_feeders.empty()
            ? 0.0
            : (sum_tf_h +
               static_cast<double>(bay.tap_feeders.size() + 1) * item_gap +
               2.0 * stub_gap);
    const double bay_req_h =
        std::max(static_cast<double>(L + 1) * step_k, multi_tap_req_h);
    rail_height = std::max(rail_height, bay_req_h);
  }
  rail_height = SnapCoord(rail_height, grid);

  std::vector<MeasuredSubTree> top_rad_measures;
  top_rad_measures.reserve(sub_cluster.top_bus_radials.size());
  for (const SubstationBusRadial& br : sub_cluster.top_bus_radials) {
    top_rad_measures.push_back(layout_sub_tree(
        sub_cluster.bus_top, br.members, 0.0, -1.0, false, 0.0, 0.0));
  }
  std::vector<MeasuredSubTree> bot_rad_measures;
  bot_rad_measures.reserve(sub_cluster.bot_bus_radials.size());
  for (const SubstationBusRadial& br : sub_cluster.bot_bus_radials) {
    bot_rad_measures.push_back(layout_sub_tree(
        sub_cluster.bus_bot, br.members, 0.0, 1.0, false, 0.0, 0.0));
  }

  bool has_tap_feeders = false;
  for (const SubstationBay& bay : sub_cluster.bays) {
    if (!bay.tap_feeders.empty()) {
      has_tap_feeders = true;
      break;
    }
  }
  double bay_pitch = has_tap_feeders ? 120.0 : 90.0;
  const double inter_bay_gap = std::max(44.0, stub_gap);
  for (std::size_t k = 0; k + 1 < B; ++k) {
    const double req = 0.5 * col_w[k] + feeder_depth[k] + inter_bay_gap +
                       0.5 * col_w[k + 1];
    bay_pitch = std::max(bay_pitch, req);
  }
  bay_pitch = SnapCoord(bay_pitch, grid);

  std::vector<double> col_x(B, 0.0);
  for (std::size_t k = 0; k < B; ++k) {
    col_x[k] = SnapCoord(origin_x + static_cast<double>(k) * bay_pitch, grid);
  }
  const double y_top = SnapCoord(origin_y, grid);
  const double y_bot = SnapCoord(origin_y + rail_height, grid);

  for (std::size_t k = 0; k < B; ++k) {
    const SubstationBay& bay = sub_cluster.bays[k];
    const std::size_t L = bay.series_blocks.size();
    std::vector<double> y_series(L, y_top);
    for (std::size_t i = 0; i < L; ++i) {
      const Id mbid = bay.series_blocks[i];
      const int qt = series_qts[k][i];
      ApplyBlockOrientation(mbid, qt, orig_blocks, hints, cfg, working_blocks,
                            chosen_qts);
      const auto dwh = series_dims[k][i];
      const double cy = SnapCoord(
          y_top + (static_cast<double>(i + 1) / static_cast<double>(L + 1)) *
                      rail_height,
          grid);
      y_series[i] = cy;
      (*final_rects)[mbid] = {col_x[k] - 0.5 * dwh.first,
                              cy - 0.5 * dwh.second,
                              col_x[k] + 0.5 * dwh.first,
                              cy + 0.5 * dwh.second};
    }

    std::vector<double> tap_ys(bay.tap_feeders.size(), 0.0);
    for (std::size_t ti = 0; ti < bay.tap_feeders.size(); ++ti) {
      const double slot_pos = bay.tap_feeders[ti].tap_slot_pos;
      double raw_y = 0.5 * (y_top + y_bot);
      if (slot_pos < 0.0) {
        const double t = std::clamp(slot_pos + 1.0, 0.0, 1.0);
        raw_y = y_top + t * (y_series[0] - y_top);
      } else if (slot_pos > static_cast<double>(L - 1)) {
        const double t =
            std::clamp(slot_pos - static_cast<double>(L - 1), 0.0, 1.0);
        raw_y = y_series[L - 1] + t * (y_bot - y_series[L - 1]);
      } else {
        const std::size_t lo = static_cast<std::size_t>(
            std::clamp(std::floor(slot_pos), 0.0, static_cast<double>(L - 1)));
        const std::size_t hi = static_cast<std::size_t>(
            std::clamp(std::ceil(slot_pos), 0.0, static_cast<double>(L - 1)));
        const double frac =
            std::clamp(slot_pos - static_cast<double>(lo), 0.0, 1.0);
        raw_y = y_series[lo] + frac * (y_series[hi] - y_series[lo]);
      }
      tap_ys[ti] = SnapCoord(raw_y, grid);
    }
    if (!tap_ys.empty()) {
      double max_half_tf = 14.0;
      double min_sep = item_gap;
      for (const MeasuredSubTree& md : tap_measures[k]) {
        max_half_tf = std::max(max_half_tf, 0.5 * md.cross_span);
        min_sep = std::max(min_sep, md.cross_span + item_gap);
      }
      const double clearance = max_half_tf + std::max(item_gap, 16.0);
      EnforceBoundedMinSpacing1D(&tap_ys, min_sep, y_top + clearance,
                                 y_bot - clearance);
    }

    for (std::size_t ti = 0; ti < bay.tap_feeders.size(); ++ti) {
      const BayTapFeeder& tf = bay.tap_feeders[ti];
      const double anchor_right = final_rects->at(tf.anchor_block).r;
      (void)layout_sub_tree(tf.anchor_block, tf.members, 1.0, 0.0, true,
                            anchor_right, SnapCoord(tap_ys[ti], grid));
    }
  }

  const double mid_x =
      SnapCoord(0.5 * (col_x.front() + col_x.back()), grid);
  const double flank_step = SnapCoord(std::max(70.0, 0.5 * bay_pitch), grid);
  auto is_ext_radial = [&](const SubstationBusRadial& r) -> bool {
    if (!external_deg || external_deg->empty()) return false;
    for (Id mid : r.members) {
      if (external_deg->count(mid) != 0) return true;
    }
    return false;
  };
  double min_placed_rad_x = col_x.front();
  double max_placed_rad_x = col_x.back();
  bool has_placed_rad = false;
  auto place_bus_radials =
      [&](Id rail_id, double rail_y, double dir_oy,
          const std::vector<SubstationBusRadial>& rads,
          const std::vector<MeasuredSubTree>& measures) {
        if (rads.empty()) return;
        const std::size_t R = rads.size();
        const double r_gap = std::max(36.0, item_gap);
        std::vector<double> rad_x(R, mid_x);

        std::size_t left_cnt = 0;
        while (left_cnt < R && is_ext_radial(rads[left_cnt])) {
          ++left_cnt;
        }
        std::size_t right_start = R;
        while (right_start > left_cnt && is_ext_radial(rads[right_start - 1])) {
          --right_start;
        }
        const std::size_t right_cnt = R - right_start;
        const std::size_t loc_cnt =
            (right_start > left_cnt) ? (right_start - left_cnt) : 0;

        if (loc_cnt > 0) {
          bool overflow_to_left = false;
          if (loc_cnt > B && left_cnt == 0 && external_peer_dir) {
            if (const auto pit = external_peer_dir->find(rail_id);
                pit != external_peer_dir->end() && pit->second.first > 1.0) {
              overflow_to_left = true;
            }
          }
          const std::size_t align_n = std::min(loc_cnt, B);
          const std::size_t start_col = (B - align_n) / 2;
          const std::size_t extra_left = overflow_to_left ? (loc_cnt - B) : 0u;
          for (std::size_t j = 0; j < align_n; ++j) {
            rad_x[left_cnt + extra_left + j] = col_x[start_col + j];
          }
          double cursor_r = col_x.back();
          double prev_half_r =
              (start_col + align_n == B)
                  ? 0.5 * measures[left_cnt + extra_left + align_n - 1]
                              .cross_span
                  : 0.0;
          if (loc_cnt > B && !overflow_to_left) {
            prev_half_r = 0.5 * measures[left_cnt + B - 1].cross_span;
            for (std::size_t j = B; j < loc_cnt; ++j) {
              const std::size_t idx = left_cnt + j;
              const double step = std::max(
                  flank_step,
                  prev_half_r + 0.5 * measures[idx].cross_span + r_gap);
              cursor_r = SnapCoord(cursor_r + step, grid);
              rad_x[idx] = cursor_r;
              prev_half_r = 0.5 * measures[idx].cross_span;
            }
          }
          double cursor_l = col_x.front();
          double prev_half_l =
              (start_col == 0)
                  ? 0.5 * measures[left_cnt + extra_left].cross_span
                  : 0.0;
          if (overflow_to_left) {
            for (std::size_t rev = 0; rev < extra_left; ++rev) {
              const std::size_t idx = left_cnt + extra_left - 1u - rev;
              const double step = std::max(
                  flank_step,
                  prev_half_l + 0.5 * measures[idx].cross_span + r_gap);
              cursor_l = SnapCoord(cursor_l - step, grid);
              rad_x[idx] = cursor_l;
              prev_half_l = 0.5 * measures[idx].cross_span;
            }
          }
          for (std::size_t rev = 0; rev < left_cnt; ++rev) {
            const std::size_t idx = left_cnt - 1 - rev;
            const double step = std::max(
                flank_step,
                prev_half_l + 0.5 * measures[idx].cross_span + r_gap);
            cursor_l = SnapCoord(cursor_l - step, grid);
            rad_x[idx] = cursor_l;
            prev_half_l = 0.5 * measures[idx].cross_span;
          }
          for (std::size_t idx = right_start; idx < R; ++idx) {
            const double step = std::max(
                flank_step,
                prev_half_r + 0.5 * measures[idx].cross_span + r_gap);
            cursor_r = SnapCoord(cursor_r + step, grid);
            rad_x[idx] = cursor_r;
            prev_half_r = 0.5 * measures[idx].cross_span;
          }
          (void)right_cnt;
        } else {
          if (R <= B) {
            const std::size_t start_col = (B - R) / 2;
            for (std::size_t i = 0; i < R; ++i) {
              rad_x[i] = col_x[start_col + i];
            }
          } else {
            const std::size_t extra = R - B;
            const std::size_t left_extra = extra / 2;
            for (std::size_t i = 0; i < B; ++i) {
              rad_x[left_extra + i] = col_x[i];
            }
            double cursor_l = col_x.front();
            double prev_half_l = 0.5 * measures[left_extra].cross_span;
            for (std::size_t rev = 0; rev < left_extra; ++rev) {
              const std::size_t idx = left_extra - 1 - rev;
              const double step = std::max(
                  flank_step,
                  prev_half_l + 0.5 * measures[idx].cross_span + r_gap);
              cursor_l = SnapCoord(cursor_l - step, grid);
              rad_x[idx] = cursor_l;
              prev_half_l = 0.5 * measures[idx].cross_span;
            }
            double cursor_r = col_x.back();
            double prev_half_r =
                0.5 * measures[left_extra + B - 1].cross_span;
            for (std::size_t idx = left_extra + B; idx < R; ++idx) {
              const double step = std::max(
                  flank_step,
                  prev_half_r + 0.5 * measures[idx].cross_span + r_gap);
              cursor_r = SnapCoord(cursor_r + step, grid);
              rad_x[idx] = cursor_r;
              prev_half_r = 0.5 * measures[idx].cross_span;
            }
          }
        }

        bool spacing_ok = true;
        for (std::size_t i = 0; i + 1 < R; ++i) {
          const double min_sep =
              0.5 * measures[i].cross_span +
              0.5 * measures[i + 1].cross_span + r_gap - 1e-6;
          if (rad_x[i + 1] - rad_x[i] < min_sep) {
            spacing_ok = false;
            break;
          }
        }
        if (!spacing_ok) {
          double total_w = 0.0;
          for (std::size_t i = 0; i < R; ++i) {
            total_w += measures[i].cross_span;
            if (i + 1 < R) total_w += r_gap;
          }
          double cursor = -0.5 * total_w;
          for (std::size_t i = 0; i < R; ++i) {
            rad_x[i] =
                SnapCoord(mid_x + cursor + 0.5 * measures[i].cross_span, grid);
            cursor += measures[i].cross_span + r_gap;
          }
        }

        for (std::size_t i = 0; i < R; ++i) {
          (void)layout_sub_tree(rail_id, rads[i].members, 0.0, dir_oy, true,
                                rad_x[i], rail_y);
          if (!has_placed_rad) {
            min_placed_rad_x = rad_x[i];
            max_placed_rad_x = rad_x[i];
            has_placed_rad = true;
          } else {
            min_placed_rad_x = std::min(min_placed_rad_x, rad_x[i]);
            max_placed_rad_x = std::max(max_placed_rad_x, rad_x[i]);
          }
        }
      };
  place_bus_radials(sub_cluster.bus_top, y_top, -1.0,
                    sub_cluster.top_bus_radials, top_rad_measures);
  place_bus_radials(sub_cluster.bus_bot, y_bot, 1.0,
                    sub_cluster.bot_bus_radials, bot_rad_measures);

  auto init_rail_rect = [&](Id rail_id, double rail_y) {
    const Rect orig_r = SanitizeRect(orig_blocks.at(rail_id).rect);
    const double thick =
        std::clamp(std::min(orig_r.r - orig_r.l, orig_r.b - orig_r.t), 4.0,
                   24.0);
    const double span = std::max(
        56.0, std::max(orig_r.r - orig_r.l, orig_r.b - orig_r.t));
    (*final_rects)[rail_id] = {mid_x - 0.5 * span, rail_y - 0.5 * thick,
                               mid_x + 0.5 * span, rail_y + 0.5 * thick};
  };
  init_rail_rect(sub_cluster.bus_top, y_top);
  init_rail_rect(sub_cluster.bus_bot, y_bot);

  std::vector<Id> sub_comp_buses = comp_buses;
  std::sort(sub_comp_buses.begin(), sub_comp_buses.end(), [&](Id a, Id b) {
    const bool ma = (a == sub_cluster.bus_top || a == sub_cluster.bus_bot);
    const bool mb = (b == sub_cluster.bus_top || b == sub_cluster.bus_bot);
    if (ma != mb) return !ma;
    return a < b;
  });
  for (Id bid : sub_comp_buses) {
    const int qt = chosen_qts->count(bid) ? chosen_qts->at(bid)
                                          : (bus_vertical[bid] ? 1 : 0);
    Rect br = final_rects->at(bid);
    std::vector<Pin> updated_pins;
    const bool is_main_rail =
        (bid == sub_cluster.bus_top || bid == sub_cluster.bus_bot);
    SolveBusbarResizingAndPins(bid, qt, orig_blocks, hints, adj, *final_rects,
                               *working_blocks, cfg, &br, &updated_pins,
                               /*allow_expand_override=*/true,
                               /*clamp_unaligned_face=*/!is_main_rail);
    (*final_rects)[bid] = br;
    (*working_blocks)[bid].pins = std::move(updated_pins);
  }

  auto reserve_incoming_flank_span = [&](Id rail_id) {
    if (!external_deg || !external_deg->count(rail_id) ||
        bus_vertical[rail_id]) {
      return;
    }
    const auto hit = hints.find(rail_id);
    const bool allow_resize =
        (hit == hints.end()) ? true : hit->second.allow_busbar_resize;
    const bool allow_slide =
        (hit == hints.end()) ? true : hit->second.allow_busbar_pin_slide;
    if (!allow_resize || !allow_slide) {
      return;
    }
    const double cfg_pin_sp = FiniteOr(cfg.sld_busbar_pin_spacing, 24.0);
    const double hint_pin_sp =
        (hit != hints.end()) ? FiniteOr(hit->second.busbar_pin_spacing, 24.0)
                             : 24.0;
    const double pin_sp = std::max(8.0, std::max(hint_pin_sp, cfg_pin_sp));
    const double end_margin = std::clamp(0.75 * pin_sp, 12.0, 24.0);
    double peer_dx = 0.0;
    if (external_peer_dir) {
      if (const auto pit = external_peer_dir->find(rail_id);
          pit != external_peer_dir->end()) {
        peer_dx = pit->second.first;
      }
    }
    Rect& br = (*final_rects)[rail_id];
    const double old_l = br.l;
    const double old_w = std::max(1.0, br.r - br.l);
    double new_l = br.l;
    double new_r = br.r;
    if (peer_dx <= 1.0) {
      const double flank_l = std::min(col_x.front(), min_placed_rad_x);
      const double want_l =
          (min_placed_rad_x < col_x.front() - 1.0)
              ? (flank_l - pin_sp - end_margin)
              : (col_x.front() - flank_step - pin_sp - end_margin);
      new_l = std::min(new_l, want_l);
    } else {
      const double flank_r = std::max(col_x.back(), max_placed_rad_x);
      const double want_r =
          (max_placed_rad_x > col_x.back() + 1.0)
              ? (flank_r + pin_sp + end_margin)
              : (col_x.back() + flank_step + pin_sp + end_margin);
      new_r = std::max(new_r, want_r);
    }
    if (new_l >= br.l - 1e-6 && new_r <= br.r + 1e-6) {
      return;
    }
    br.l = new_l;
    br.r = new_r;
    const double new_w = std::max(1.0, br.r - br.l);
    for (Pin& p : (*working_blocks)[rail_id].pins) {
      const double world_x = old_l + p.x * old_w;
      p.x = std::clamp((world_x - br.l) / new_w, 0.0, 1.0);
    }
  };
  reserve_incoming_flank_span(sub_cluster.bus_top);
  reserve_incoming_flank_span(sub_cluster.bus_bot);

  auto equalize_parallel_main_rails = [&]() {
    const auto htop = hints.find(sub_cluster.bus_top);
    const auto hbot = hints.find(sub_cluster.bus_bot);
    const bool resize_top =
        (htop == hints.end()) ? true : htop->second.allow_busbar_resize;
    const bool resize_bot =
        (hbot == hints.end()) ? true : hbot->second.allow_busbar_resize;
    const bool slide_top =
        (htop == hints.end()) ? true : htop->second.allow_busbar_pin_slide;
    const bool slide_bot =
        (hbot == hints.end()) ? true : hbot->second.allow_busbar_pin_slide;
    if (!resize_top || !resize_bot || !slide_top || !slide_bot ||
        bus_vertical[sub_cluster.bus_top] ||
        bus_vertical[sub_cluster.bus_bot]) {
      return;
    }
    Rect& rt = (*final_rects)[sub_cluster.bus_top];
    Rect& rb = (*final_rects)[sub_cluster.bus_bot];
    const double old_lt = rt.l;
    const double old_wt = std::max(1.0, rt.r - rt.l);
    const double old_lb = rb.l;
    const double old_wb = std::max(1.0, rb.r - rb.l);
    double common_l = std::min(rt.l, rb.l);
    double common_r = std::max(rt.r, rb.r);
    if (external_deg && !external_deg->empty()) {
      const double left_ext = mid_x - common_l;
      const double right_ext = common_r - mid_x;
      if (std::abs(left_ext - right_ext) <= 2.5 * flank_step) {
        const double half_sym = std::max(left_ext, right_ext);
        common_l = mid_x - half_sym;
        common_r = mid_x + half_sym;
      }
    }
    const double common_w = std::max(1.0, common_r - common_l);
    rt.l = common_l;
    rt.r = common_r;
    rb.l = common_l;
    rb.r = common_r;
    for (Pin& p : (*working_blocks)[sub_cluster.bus_top].pins) {
      const double world_x = old_lt + p.x * old_wt;
      p.x = std::clamp((world_x - common_l) / common_w, 0.0, 1.0);
    }
    for (Pin& p : (*working_blocks)[sub_cluster.bus_bot].pins) {
      const double world_x = old_lb + p.x * old_wb;
      p.x = std::clamp((world_x - common_l) / common_w, 0.0, 1.0);
    }
  };
  equalize_parallel_main_rails();

  *comp_bbox_out = ResolveComponentOverlapsAndReprojectBuses(
      comp_nodes, sub_comp_buses, orig_blocks, hints, adj, *chosen_qts,
      bus_vertical, cfg, obs_buf, final_rects, working_blocks,
      [&](Id bid) {
        return !(bid == sub_cluster.bus_top || bid == sub_cluster.bus_bot);
      },
      [&]() {
        for (const SubstationBay& bay : sub_cluster.bays) {
          if (bay.series_blocks.size() <= 1) continue;
          double sum_cx = 0.0;
          for (Id sb : bay.series_blocks) {
            const Rect& r = final_rects->at(sb);
            sum_cx += 0.5 * (r.l + r.r);
          }
          const double target_cx = SnapCoord(
              sum_cx / static_cast<double>(bay.series_blocks.size()), grid);
          std::vector<std::pair<Id, Rect>> saved;
          saved.reserve(bay.series_blocks.size());
          for (Id sb : bay.series_blocks) {
            Rect r = final_rects->at(sb);
            saved.emplace_back(sb, r);
            const double w = r.r - r.l;
            (*final_rects)[sb] = {target_cx - 0.5 * w, r.t,
                                  target_cx + 0.5 * w, r.b};
          }
          if (HasPaddedRectOverlap(comp_nodes, *final_rects,
                                   std::max(4.0, obs_buf))) {
            for (const auto& kv : saved) {
              (*final_rects)[kv.first] = kv.second;
            }
          }
        }
      },
      [&]() {
        const Rect saved_rt = final_rects->at(sub_cluster.bus_top);
        const Rect saved_rb = final_rects->at(sub_cluster.bus_bot);
        const auto saved_pt = (*working_blocks)[sub_cluster.bus_top].pins;
        const auto saved_pb = (*working_blocks)[sub_cluster.bus_bot].pins;
        equalize_parallel_main_rails();
        if (HasPaddedRectOverlap(comp_nodes, *final_rects,
                                 std::max(4.0, obs_buf))) {
          (*final_rects)[sub_cluster.bus_top] = saved_rt;
          (*final_rects)[sub_cluster.bus_bot] = saved_rb;
          (*working_blocks)[sub_cluster.bus_top].pins = saved_pt;
          (*working_blocks)[sub_cluster.bus_bot].pins = saved_pb;
        }
      });
  return true;
}

bool HasPaddedRectOverlap(const std::vector<Id>& comp_nodes,
                          const std::unordered_map<Id, Rect>& final_rects,
                          double pad) {
  for (std::size_t i = 0; i < comp_nodes.size(); ++i) {
    const Rect& a = final_rects.at(comp_nodes[i]);
    for (std::size_t j = i + 1; j < comp_nodes.size(); ++j) {
      const Rect& b = final_rects.at(comp_nodes[j]);
      if (a.r + pad > b.l && a.l - pad < b.r && a.b + pad > b.t &&
          a.t - pad < b.b) {
        return true;
      }
    }
  }
  return false;
}

Rect ResolveComponentOverlapsAndReprojectBuses(
    const std::vector<Id>& comp_nodes,
    const std::vector<Id>& comp_buses,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncidentEdge>>& adj,
    const std::unordered_map<Id, int>& chosen_qts,
    const std::unordered_map<Id, bool>& bus_vertical,
    const LayoutConfig& cfg, double obs_buf,
    std::unordered_map<Id, Rect>* final_rects,
    std::unordered_map<Id, Block>* working_blocks,
    const std::function<bool(Id)>& clamp_face_fn,
    const std::function<void()>& post_vpsc_fn,
    const std::function<void()>& post_reproject_fn) {
  const double pad = std::max(4.0, obs_buf);
  for (int pass = 0; pass < 2; ++pass) {
    if (!HasPaddedRectOverlap(comp_nodes, *final_rects, pad)) {
      break;
    }
    std::vector<std::pair<Id, Rect>> comp_placed;
    comp_placed.reserve(comp_nodes.size());
    for (Id bid : comp_nodes) {
      comp_placed.emplace_back(bid, final_rects->at(bid));
    }
    electrical_detail::RemoveOverlapsVpsc2D(&comp_placed, hints, cfg,
                                            pass == 0);
    for (const auto& kv : comp_placed) {
      (*final_rects)[kv.first] = kv.second;
    }
    if (post_vpsc_fn) {
      post_vpsc_fn();
    }
    for (Id bid : comp_buses) {
      const auto qit = chosen_qts.find(bid);
      const auto vit = bus_vertical.find(bid);
      const int qt = (qit != chosen_qts.end())
                         ? qit->second
                         : ((vit != bus_vertical.end() && vit->second) ? 1 : 0);
      Rect br = final_rects->at(bid);
      std::vector<Pin> updated_pins;
      const bool clamp_face = clamp_face_fn ? clamp_face_fn(bid) : true;
      SolveBusbarResizingAndPins(bid, qt, orig_blocks, hints, adj,
                                 *final_rects, *working_blocks, cfg, &br,
                                 &updated_pins,
                                 /*allow_expand_override=*/false, clamp_face);
      (*final_rects)[bid] = br;
      (*working_blocks)[bid].pins = std::move(updated_pins);
    }
    if (post_reproject_fn) {
      post_reproject_fn();
    }
  }

  Rect bbox = final_rects->at(comp_nodes.front());
  for (Id bid : comp_nodes) {
    const Rect& r = final_rects->at(bid);
    bbox.l = std::min(bbox.l, r.l);
    bbox.t = std::min(bbox.t, r.t);
    bbox.r = std::max(bbox.r, r.r);
    bbox.b = std::max(bbox.b, r.b);
  }
  return bbox;
}

}  // namespace sld_detail
}  // namespace localroute
