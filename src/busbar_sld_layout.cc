#include "busbar_sld_layout.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <queue>
#include <stack>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "geometry_utils.h"

namespace localroute {
namespace sld_detail {
namespace {

bool OrderedDoubleLess(double a, double b) {
  const bool fa = std::isfinite(a);
  const bool fb = std::isfinite(b);
  if (fa != fb) {
    return fa;
  }
  if (!fa) {
    return false;
  }
  return a < b;
}

double FiniteOr(double v, double fallback) {
  return std::isfinite(v) ? v : fallback;
}

Rect SanitizeRect(Rect r) {
  const double l = FiniteOr(r.l, 0.0);
  const double t = FiniteOr(r.t, 0.0);
  const double w = std::max(1.0, FiniteOr(r.r - l, 1.0));
  const double h = std::max(1.0, FiniteOr(r.b - t, 1.0));
  return {l, t, l + w, t + h};
}

double SnapCoord(double v, double grid) {
  if (!std::isfinite(v)) {
    return 0.0;
  }
  if (grid <= 0.0 || !std::isfinite(grid)) {
    return v;
  }
  return std::round(v / grid) * grid;
}

unsigned PrimaryDir(unsigned dirs) {
  if (dirs & kRight) return kRight;
  if (dirs & kLeft) return kLeft;
  if (dirs & kDown) return kDown;
  return kUp;
}

std::pair<double, double> DirUnitVector(unsigned dir) {
  switch (dir) {
    case kRight:
      return {1.0, 0.0};
    case kLeft:
      return {-1.0, 0.0};
    case kDown:
      return {0.0, 1.0};
    case kUp:
    default:
      return {0.0, -1.0};
  }
}

struct IncEdge {
  Id cid = 0;
  Id peer = 0;
  Id my_pin = 0;
  Id peer_pin = 0;
  int phase_index = -1;
};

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

struct RadialNodePlacement {
  Id bid = 0;
  double rel_x = 0.0;  // relative to attachment anchor along axis u
  double rel_y = 0.0;  // relative to attachment anchor along out_dir
  int target_qt = 0;
  double w = 0.0;
  double h = 0.0;
};

struct PinSlot {
  Id pin_id = 0;
  double t_ideal = 0.0;
  double t_final = 0.0;
  bool side_pos = false;  // false: kUp/kLeft, true: kDown/kRight
  int phase = -1;
  Id peer_block = 0;
};

// Rotates a non-busbar block's dimensions & pins to best align its connected
// pins toward each neighbor center direction `(dx, dy)`.
int ChooseBestQuarterTurns(
    const Block& orig_blk, const BlockLayoutHint& hint,
    const std::vector<std::pair<Id, std::pair<double, double>>>& pin_targets,
    int fallback_qt) {
  const int orig_qt = ((hint.quarter_turns % 4) + 4) % 4;
  if (hint.orientation_locked) {
    return orig_qt;
  }
  const std::uint8_t mask =
      (hint.allowed_orientations_mask != 0) ? hint.allowed_orientations_mask
                                            : static_cast<std::uint8_t>(0x0Fu);
  const std::uint8_t base_shift = hint.is_flipped ? 4 : 0;

  int best_qt = orig_qt;
  double best_score = -std::numeric_limits<double>::infinity();
  for (int cand = 0; cand < 4; ++cand) {
    const std::uint8_t bit = static_cast<std::uint8_t>(1u << (base_shift + cand));
    const std::uint8_t any_bit = static_cast<std::uint8_t>(1u << cand);
    if ((mask & bit) == 0 && (mask & any_bit) == 0) {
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
    std::unordered_map<Id, Block>* working_blocks,
    std::unordered_map<Id, int>* chosen_qts) {
  const auto bit = orig_blocks.find(bid);
  if (bit == orig_blocks.end()) return;
  const auto hit = hints.find(bid);
  const BlockLayoutHint h = (hit != hints.end()) ? hit->second : BlockLayoutHint{};
  const int orig_qt = ((h.quarter_turns % 4) + 4) % 4;
  const int norm_qt = h.orientation_locked ? orig_qt : (((target_qt % 4) + 4) % 4);
  (*chosen_qts)[bid] = norm_qt;
  (*working_blocks)[bid].pins = electrical_detail::ApplyPhysicalPose(
      bit->second.pins, h.is_flipped, orig_qt, h.is_flipped, norm_qt);
}

std::pair<double, double> OrientedDims(
    Id bid, int target_qt,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints) {
  const Rect r = SanitizeRect(orig_blocks.at(bid).rect);
  const double rw = r.r - r.l;
  const double rh = r.b - r.t;
  const auto hit = hints.find(bid);
  const int orig_qt =
      (hit != hints.end()) ? (((hit->second.quarter_turns % 4) + 4) % 4) : 0;
  const int norm_qt =
      (hit != hints.end() && hit->second.orientation_locked)
          ? orig_qt
          : (((target_qt % 4) + 4) % 4);
  const bool swap_wh = (((norm_qt ^ orig_qt) & 1) != 0);
  return swap_wh ? std::make_pair(rh, rw) : std::make_pair(rw, rh);
}

// 1D deterministic minimum-spacing solver preserving cluster centroid.
void EnforceMinSpacing1D(std::vector<double>* pos, double spacing) {
  if (!pos || pos->size() <= 1 || spacing <= 0.0) {
    return;
  }
  const std::size_t n = pos->size();
  struct Cluster {
    double sum = 0.0;
    double weight = 0.0;
    std::size_t count = 0;
    double start() const {
      const double c = sum / weight;
      return c - 0.5 * static_cast<double>(count - 1);
    }
  };
  // Normalize coordinates by dividing by spacing so adjacent targets need >= 1.0.
  std::vector<Cluster> st;
  st.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    Cluster cur{(*pos)[i] / spacing, 1.0, 1};
    while (!st.empty()) {
      const Cluster& prev = st.back();
      const double prev_last = prev.start() + static_cast<double>(prev.count - 1);
      const double cur_first = cur.start();
      if (prev_last + 1.0 <= cur_first + 1e-9) {
        break;
      }
      // Shift target reference cleanly before merging so indices remain ordered.
      const double shifted_cur_sum =
          cur.sum - static_cast<double>(prev.count) * cur.weight;
      cur.sum = prev.sum + shifted_cur_sum;
      cur.weight += prev.weight;
      cur.count += prev.count;
      st.pop_back();
    }
    st.push_back(cur);
  }
  std::size_t idx = 0;
  for (const Cluster& cl : st) {
    const double s0 = cl.start();
    for (std::size_t k = 0; k < cl.count; ++k) {
      (*pos)[idx++] = (s0 + static_cast<double>(k)) * spacing;
    }
  }
}

void SolveBusbarResizingAndPins(
    Id bus_id,
    int target_qt,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncEdge>>& adj,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, Block>& working_blocks,
    const LayoutConfig& cfg,
    Rect* bus_rect_inout,
    std::vector<Pin>* bus_pins_out) {
  const auto bit = orig_blocks.find(bus_id);
  if (bit == orig_blocks.end()) return;
  const Block& orig_blk = bit->second;
  const auto hit = hints.find(bus_id);
  const BlockLayoutHint h = (hit != hints.end()) ? hit->second : BlockLayoutHint{};
  const bool horz = (target_qt % 2 == 0);

  const Rect orig_r = SanitizeRect(orig_blk.rect);
  const double thickness = std::clamp(
      std::min(orig_r.r - orig_r.l, orig_r.b - orig_r.t), 4.0, 24.0);
  const Rect cur_r = SanitizeRect(*bus_rect_inout);
  const double b_cx = 0.5 * (cur_r.l + cur_r.r);
  const double b_cy = 0.5 * (cur_r.t + cur_r.b);

  // Collect all connected pins on this busbar and compute ideal projection + side.
  std::unordered_map<Id, std::vector<const IncEdge*>> pin_edges;
  if (const auto ait = adj.find(bus_id); ait != adj.end()) {
    for (const IncEdge& ie : ait->second) {
      if (ie.my_pin != 0) {
        pin_edges[ie.my_pin].push_back(&ie);
      }
    }
  }

  std::vector<PinSlot> side0_slots;  // kUp or kLeft
  std::vector<PinSlot> side1_slots;  // kDown or kRight
  std::unordered_map<Id, Pin> existing_pins;
  for (const Pin& p : orig_blk.pins) {
    existing_pins[p.id] = p;
  }

  const double spacing = std::max(
      8.0, std::max(FiniteOr(h.busbar_pin_spacing, 24.0),
                    FiniteOr(cfg.sld_busbar_pin_spacing, 24.0)));

  for (const Pin& p : orig_blk.pins) {
    const auto pe_it = pin_edges.find(p.id);
    if (pe_it == pin_edges.end() || pe_it->second.empty()) {
      continue;
    }
    double sum_t = 0.0;
    double sum_perp = 0.0;
    int valid_peers = 0;
    int min_phase = -1;
    Id first_peer = 0;
    for (const IncEdge* ie : pe_it->second) {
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
        if (!aligned_face) {
          const double b_axis = horz ? b_cx : b_cy;
          const double delta = target_t - b_axis;
          const double compact_off = std::min(std::abs(delta), spacing);
          target_t = b_axis + (delta >= 0.0 ? compact_off : -compact_off);
        }
      }
      sum_t += target_t;
      sum_perp += horz ? peer_pt.y : peer_pt.x;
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
    slot.side_pos = horz ? (avg_perp > b_cy) : (avg_perp > b_cx);
    if (slot.side_pos) {
      side1_slots.push_back(slot);
    } else {
      side0_slots.push_back(slot);
    }
  }
  auto slot_less = [](const PinSlot& a, const PinSlot& b) {
    if (OrderedDoubleLess(a.t_ideal, b.t_ideal)) return true;
    if (OrderedDoubleLess(b.t_ideal, a.t_ideal)) return false;
    if (a.phase != b.phase) return a.phase < b.phase;
    if (a.peer_block != b.peer_block) return a.peer_block < b.peer_block;
    return a.pin_id < b.pin_id;
  };
  auto project_side = [&](std::vector<PinSlot>* slots) {
    if (slots->empty()) return;
    std::sort(slots->begin(), slots->end(), slot_less);
    if (slots->size() > 1 && h.allow_busbar_pin_slide) {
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
  project_side(&side0_slots);
  project_side(&side1_slots);

  std::unordered_map<Id, PinSlot> resolved_by_pin;
  bool has_slots = false;
  double min_t = std::numeric_limits<double>::max();
  double max_t = std::numeric_limits<double>::lowest();
  for (const PinSlot& s : side0_slots) {
    resolved_by_pin[s.pin_id] = s;
    min_t = std::min(min_t, s.t_final);
    max_t = std::max(max_t, s.t_final);
    has_slots = true;
  }
  for (const PinSlot& s : side1_slots) {
    resolved_by_pin[s.pin_id] = s;
    min_t = std::min(min_t, s.t_final);
    max_t = std::max(max_t, s.t_final);
    has_slots = true;
  }

  const double min_span = std::max(24.0, FiniteOr(h.min_busbar_span, 56.0));
  const double end_margin =
      std::max(8.0, FiniteOr(cfg.sld_busbar_end_margin, 16.0));
  double span_min = (horz ? b_cx : b_cy) - 0.5 * min_span;
  double span_max = (horz ? b_cx : b_cy) + 0.5 * min_span;

  if (!h.allow_busbar_resize) {
    const double cur_span = std::max(
        min_span, horz ? (orig_r.r - orig_r.l) : (orig_r.b - orig_r.t));
    const double mid = horz ? b_cx : b_cy;
    span_min = mid - 0.5 * cur_span;
    span_max = mid + 0.5 * cur_span;
  } else if (has_slots) {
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

  *bus_pins_out = orig_blk.pins;
  for (Pin& p : *bus_pins_out) {
    const auto sit = resolved_by_pin.find(p.id);
    if (sit == resolved_by_pin.end()) {
      continue;
    }
    const PinSlot& sl = sit->second;
    const double norm_t = std::clamp((sl.t_final - span_min) / span, 0.0, 1.0);
    if (horz) {
      p.x = norm_t;
      p.y = sl.side_pos ? 1.0 : 0.0;
      p.dirs = sl.side_pos ? kDown : kUp;
    } else {
      p.y = norm_t;
      p.x = sl.side_pos ? 1.0 : 0.0;
      p.dirs = sl.side_pos ? kRight : kLeft;
    }
  }
}

bool LayoutSingleComponent(
    const std::vector<Id>& comp_nodes,
    const std::unordered_set<Id>& busbar_set,
    const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncEdge>>& adj,
    const LayoutConfig& cfg,
    double origin_x,
    double origin_y,
    std::unordered_map<Id, Rect>* final_rects,
    std::unordered_map<Id, Block>* working_blocks,
    std::unordered_map<Id, int>* chosen_qts,
    Rect* comp_bbox_out) {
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
      comp_nodes.size() > 400) {
    return false;
  }

  // Stage C0.1: Identify series chain nodes (degree 2 unique neighbors, non-busbar).
  std::unordered_map<Id, std::vector<Id>> uniq_nbrs;
  for (Id u : comp_nodes) {
    std::vector<Id> nbrs;
    if (const auto ait = adj.find(u); ait != adj.end()) {
      for (const IncEdge& ie : ait->second) {
        if (comp_set.count(ie.peer) && ie.peer != u) {
          nbrs.push_back(ie.peer);
        }
      }
    }
    std::sort(nbrs.begin(), nbrs.end());
    nbrs.erase(std::unique(nbrs.begin(), nbrs.end()), nbrs.end());
    uniq_nbrs.emplace(u, std::move(nbrs));
  }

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
  // Guard: if a disconnected cycle had no degree!=2 non-busbar, graph_nodes contains buses.
  if (graph_nodes.empty()) {
    return false;
  }

  // Contract series edges between graph_nodes.
  std::vector<ChainSegment> chains;
  std::unordered_set<Id> visited_conns;
  std::unordered_map<Id, std::vector<std::size_t>> cnode_chains;

  for (Id u : graph_nodes) {
    const auto ait = adj.find(u);
    if (ait == adj.end()) continue;
    std::vector<IncEdge> sorted_inc = ait->second;
    std::sort(sorted_inc.begin(), sorted_inc.end(),
              [](const IncEdge& x, const IncEdge& y) {
                if (x.peer != y.peer) return x.peer < y.peer;
                return x.cid < y.cid;
              });
    for (const IncEdge& first_e : sorted_inc) {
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
        IncEdge next_e{};
        bool found = false;
        for (const IncEdge& cand : c_edges) {
          if (cand.peer != prev && !visited_conns.count(cand.cid)) {
            next_e = cand;
            found = true;
            break;
          }
        }
        if (!found) {
          break;
        }
        if (c_edges.size() == 2) {
          seg.last_chain_out_pin = next_e.my_pin;
        }
        visited_conns.insert(next_e.cid);
        seg.conn_ids.push_back(next_e.cid);
        prev = cur;
        cur = next_e.peer;
        last_pin_on_cur = next_e.peer_pin;
      }
      if (!graph_node_set.count(cur)) {
        continue;
      }
      if (seg.chain_blocks.size() == 1) {
        const auto& c_edges = adj.at(seg.chain_blocks.front());
        for (const IncEdge& cand : c_edges) {
          if (cand.cid == seg.conn_ids.back()) {
            seg.last_chain_out_pin = cand.my_pin;
          }
        }
      }
      seg.b = cur;
      seg.b_pin = last_pin_on_cur;
      if (seg.a == seg.b) {
        continue;
      }
      seg.is_bus_chain = (busbar_set.count(seg.a) && busbar_set.count(seg.b));
      const std::size_t idx = chains.size();
      chains.push_back(std::move(seg));
      cnode_chains[u].push_back(idx);
      cnode_chains[cur].push_back(idx);
    }
  }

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

  // Classify core ring edges/buses: BCCs containing >= 2 distinct busbars
  // and >= 2 contracted edges (cycles spanning >= 2 busbars).
  std::unordered_set<Id> core_bus_set;
  std::vector<Id> core_buses;
  for (const auto& comp_edges : bccs) {
    if (comp_edges.size() < 2) continue;
    std::unordered_set<Id> bcc_buses;
    for (std::size_t eid : comp_edges) {
      if (busbar_set.count(chains[eid].a)) bcc_buses.insert(chains[eid].a);
      if (busbar_set.count(chains[eid].b)) bcc_buses.insert(chains[eid].b);
    }
    if (bcc_buses.size() >= 2) {
      for (std::size_t eid : comp_edges) {
        chains[eid].in_core = true;
      }
      for (Id bid : bcc_buses) {
        if (core_bus_set.insert(bid).second) {
          core_buses.push_back(bid);
        }
      }
    }
  }
  std::sort(core_buses.begin(), core_buses.end());

  bool is_tree_spine = false;
  if (core_buses.empty()) {
    // Acyclic busbar tree fallback: find longest bus-to-bus path as trunk.
    is_tree_spine = true;
    core_buses = comp_buses;
    for (Id bid : core_buses) core_bus_set.insert(bid);
  }

  // Stage C0.3: Assign radial subtrees to their root busbar.
  std::unordered_set<Id> core_block_set(core_bus_set.begin(), core_bus_set.end());
  for (const ChainSegment& cs : chains) {
    if (cs.in_core) {
      core_block_set.insert(cs.a);
      core_block_set.insert(cs.b);
      for (Id cb : cs.chain_blocks) {
        core_block_set.insert(cb);
      }
    }
  }

  // Map every non-core block (both chain blocks and graph nodes) to a RadialTree
  // rooted at a core node (busbar) or trunk busbar.
  struct RadialTree {
    Id root_bus = 0;
    std::size_t entry_chain = 0;
    Id first_node = 0;  // block attached directly to root_bus (start of chain or node)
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
        if (core_block_set.count(nxt) && nxt != root_bus) {
          continue;
        }
        add_chain(eid);
        if (!core_block_set.count(nxt) && seen_nodes.insert(nxt).second) {
          rt.members.push_back(nxt);
          q.push(nxt);
        }
      }
    }
    for (Id m : rt.members) {
      if (busbar_set.count(m)) {
        rt.has_source_bus = true;
      }
      const auto hit = hints.find(m);
      if (hit != hints.end() &&
          (hit->second.electrical_role == ElectricalRole::kFaultBranch ||
           hit->second.electrical_role == ElectricalRole::kBreakerSwitch ||
           hit->second.electrical_role == ElectricalRole::kGroundRef)) {
        rt.has_fault_or_breaker = true;
      }
    }
    if (!rt.members.empty()) {
      const std::size_t rt_idx = radial_trees.size();
      radial_trees.push_back(std::move(rt));
      bus_radial_trees[root_bus].push_back(rt_idx);
    }
  };

  for (Id rb : core_buses) {
    const auto it = cnode_chains.find(rb);
    if (it == cnode_chains.end()) continue;
    for (std::size_t eid : it->second) {
      if (chains[eid].in_core || assigned_radial_chains.count(eid)) continue;
      collect_radial(rb, eid);
    }
  }
  for (Id rb : core_buses) {
    auto& vec = bus_radial_trees[rb];
    std::sort(vec.begin(), vec.end(), [&](std::size_t i, std::size_t j) {
      const RadialTree& a = radial_trees[i];
      const RadialTree& b = radial_trees[j];
      if (a.has_fault_or_breaker != b.has_fault_or_breaker) {
        return !a.has_fault_or_breaker;  // generator/branch left, fault right
      }
      if (a.members.size() != b.members.size()) {
        return a.members.size() < b.members.size();
      }
      return a.first_node < b.first_node;
    });
  }

  // Stage C1 Mode 1: Orthogonal grid layout for core buses.
  // Build core-only adjacency over core_buses.
  std::unordered_map<Id, std::vector<std::size_t>> core_adj;
  for (std::size_t eid = 0; eid < chains.size(); ++eid) {
    if (!chains[eid].in_core) continue;
    if (core_bus_set.count(chains[eid].a) && core_bus_set.count(chains[eid].b)) {
      core_adj[chains[eid].a].push_back(eid);
      core_adj[chains[eid].b].push_back(eid);
    }
  }
  for (auto& kv : core_adj) {
    const Id u = kv.first;
    std::sort(kv.second.begin(), kv.second.end(), [&](std::size_t ea, std::size_t eb) {
      const Id va = (chains[ea].a == u) ? chains[ea].b : chains[ea].a;
      const Id vb = (chains[eb].a == u) ? chains[eb].b : chains[eb].a;
      if (va != vb) return va < vb;
      return ea < eb;
    });
  }

  std::vector<Id> cycle;
  if (!is_tree_spine) {
    // Extract principal cycle (longest simple cycle on core_buses, bounded DFS).
    std::vector<Id> best_cycle;
    bool all_deg2 = true;
    for (Id b : core_buses) {
      if (core_adj[b].size() != 2) {
        all_deg2 = false;
        break;
      }
    }
    if (all_deg2 && core_buses.size() >= 3) {
      Id cur = core_buses.front();
      Id prev = 0;
      for (std::size_t step = 0; step < core_buses.size(); ++step) {
        best_cycle.push_back(cur);
        Id nxt = 0;
        for (std::size_t eid : core_adj[cur]) {
          const Id cand = (chains[eid].a == cur) ? chains[eid].b : chains[eid].a;
          if (cand != prev) {
            nxt = cand;
            break;
          }
        }
        if (nxt == 0 || nxt == best_cycle.front()) break;
        prev = cur;
        cur = nxt;
      }
    } else if (core_buses.size() == 2) {
      best_cycle = core_buses;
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
            if (cur_path.size() > best_cycle.size()) {
              best_cycle = cur_path;
            }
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
      for (Id s : core_buses) {
        if (core_adj[s].size() < 2) continue;
        in_path.clear();
        in_path.insert(s);
        cur_path = {s};
        dfs_cyc(dfs_cyc, s, s, 0);
        if (best_cycle.size() == core_buses.size()) break;
      }
    }
    cycle = std::move(best_cycle);
  }
  if (cycle.empty()) {
    cycle = core_buses;
  }

  // Pick bottom hub anchor bus on cycle (highest radial attachment count/complexity).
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

  std::size_t anchor_idx = 0;
  for (std::size_t i = 1; i < cycle.size(); ++i) {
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
  std::rotate(cycle.begin(), cycle.begin() + static_cast<std::ptrdiff_t>(anchor_idx),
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

  // Mark cycle edges on `chains`.
  std::unordered_set<Id> cycle_set(cycle.begin(), cycle.end());
  for (std::size_t i = 0; i < cycle.size(); ++i) {
    const Id u = cycle[i];
    const Id v = cycle[(i + 1) % cycle.size()];
    for (std::size_t eid : core_adj[u]) {
      const Id other = (chains[eid].a == u) ? chains[eid].b : chains[eid].a;
      if (other == v) {
        chains[eid].on_principal_cycle = true;
      }
    }
  }

  // Assign continuous orthogonal grid coordinates `(gx, gy)` to cycle buses.
  // For m >= 5:
  // - top trunk row `gy = 0` holds `top_len >= 3` buses (gx = 0 .. top_len - 1);
  // - left/right columns descend symmetrically (`col_len` per side);
  // - bottom hub `cycle[0]` sits centered at `gx = 0.5 * (top_len - 1)`, `gy = col_len + 1`.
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
  std::size_t top_len = 1;
  std::size_t col_len = 0;

  if (m == 1) {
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
    bus_grid[cycle[1]] = {0.0, 0.0, true, false, true, false};
    bus_grid[cycle[2]] = {2.0, 0.0, true, false, false, true};
    bus_grid[cycle[3]] = {2.0, 1.0, false, false, false, true};
    bus_grid[cycle[0]] = {1.0, 2.0, false, true, false, false};
    max_gx = 2.0;
    max_gy = 2.0;
  } else {
    const std::size_t rem = m - 1;
    col_len = std::max<std::size_t>(1, (rem - 3) / 2);
    if ((rem - 2 * col_len) < 3) {
      col_len = (rem >= 3) ? ((rem - 3) / 2) : 0;
    }
    top_len = rem - 2 * col_len;
    max_gx = static_cast<double>(top_len - 1);
    max_gy = static_cast<double>(col_len + 1);

    // Bottom hub centered.
    bus_grid[cycle[0]] = {0.5 * max_gx, max_gy, false, true, false, false};
    // Left column going up (cycle[1 .. col_len]).
    for (std::size_t i = 1; i <= col_len; ++i) {
      bus_grid[cycle[i]] = {0.0, static_cast<double>(col_len + 1 - i),
                            false, false, true, false};
    }
    // Top row left-to-right (cycle[col_len + 1 .. col_len + top_len]).
    for (std::size_t j = 0; j < top_len; ++j) {
      const bool corner_l = (j == 0);
      const bool corner_r = (j + 1 == top_len);
      bus_grid[cycle[col_len + 1 + j]] = {
          static_cast<double>(j), 0.0, true, false, corner_l, corner_r};
    }
    // Right column going down (cycle[col_len + 1 + top_len .. m - 1]).
    for (std::size_t i = 0; i < col_len; ++i) {
      bus_grid[cycle[col_len + 1 + top_len + i]] = {
          max_gx, static_cast<double>(1 + i), false, false, false, true};
    }
  }

  // Place any additional core buses not on the principal cycle.
  for (Id bid : core_buses) {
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
    if (base_gy == 0.0) base_gy = 1.0;
    // Nudge if already occupied.
    double cand_gx = base_gx;
    for (int step = 0; step < 16; ++step) {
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

  // Stage C2: Global Busbar Orientation (qt=1 Vertical vs qt=0 Horizontal).
  std::unordered_map<Id, bool> bus_vertical;
  for (Id bid : core_buses) {
    const auto hit = hints.find(bid);
    if (hit != hints.end() && hit->second.orientation_locked) {
      bus_vertical[bid] = (((hit->second.quarter_turns % 4) + 4) % 4) % 2 != 0;
      continue;
    }
    const GridCoord& gc = bus_grid.at(bid);
    double wh = 0.0;
    double wv = 0.0;
    for (std::size_t eid : core_adj[bid]) {
      const Id nbr = (chains[eid].a == bid) ? chains[eid].b : chains[eid].a;
      const auto nit = bus_grid.find(nbr);
      if (nit == bus_grid.end()) continue;
      const double dgx = std::abs(nit->second.gx - gc.gx);
      const double dgy = std::abs(nit->second.gy - gc.gy);
      const double weight = (gc.is_top_row && nit->second.is_top_row) ? 1.5 : 1.0;
      if (dgx > dgy) {
        wh += weight;
      } else {
        wv += weight;
      }
    }
    // Check if radial trees carry a continuation busbar wing on a top corner.
    if (gc.is_top_row && !gc.is_bottom_hub) {
      if (const auto rit = bus_radial_trees.find(bid);
          rit != bus_radial_trees.end()) {
        for (std::size_t ridx : rit->second) {
          if (radial_trees[ridx].has_source_bus) {
            wh += 1.0;  // outer generator wing continues top horizontal trunk
          }
        }
      }
    }
    bus_vertical[bid] = (wh > wv);
  }

  // Measure horizontal & vertical space required between grid columns and rows.
  const double grid = (cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap))
                          ? cfg.grid_snap
                          : 5.0;
  const double stub_gap = std::max(36.0, cfg.corridor_end_clearance + 22.0);
  const double item_gap = std::max(14.0, 2.0 * cfg.obstacle_buffer);
  const double pin_space = std::max(
      24.0, FiniteOr(cfg.sld_busbar_pin_spacing, 24.0));

  // Pre-measure each radial tree's extent along its attachment axis and depth.
  struct MeasuredRadialTree {
    double width_along_parent = 0.0;
    double depth = 0.0;
    // Outward unit vector `(ox, oy)` in world space.
    double ox = 0.0;
    double oy = 1.0;
    // Per-parallel branch columns at entry if root has multiple phase branches.
    std::vector<double> entry_branch_offsets;
  };
  std::vector<MeasuredRadialTree> radial_dims(radial_trees.size());

  // Compute ring geometric centroid in grid coords.
  double ring_cgx = 0.0, ring_cgy = 0.0;
  for (Id bid : cycle) {
    ring_cgx += bus_grid[bid].gx;
    ring_cgy += bus_grid[bid].gy;
  }
  if (!cycle.empty()) {
    ring_cgx /= static_cast<double>(cycle.size());
    ring_cgy /= static_cast<double>(cycle.size());
  }

  // Choose preferred outward direction `(ox, oy)` for each busbar's radial trees.
  auto choose_radial_dir = [&](Id bid, std::size_t /*rt_idx*/) -> std::pair<double, double> {
    const GridCoord& gc = bus_grid[bid];
    const bool vert = bus_vertical[bid];
    if (is_tree_spine) {
      return vert ? std::make_pair(0.0, 1.0) : std::make_pair(0.0, 1.0);
    }
    if (gc.is_top_row && !gc.is_bottom_hub) {
      if (gc.is_left_col && !gc.is_right_col) return {-1.0, 0.0};
      if (gc.is_right_col && !gc.is_left_col) return {1.0, 0.0};
      return {0.0, -1.0};
    }
    if (gc.is_bottom_hub) {
      return {0.0, 1.0};
    }
    if (vert) {
      return (gc.gx < ring_cgx) ? std::make_pair(-1.0, 0.0)
                                : std::make_pair(1.0, 0.0);
    }
    return (gc.gy >= ring_cgy) ? std::make_pair(0.0, 1.0)
                               : std::make_pair(0.0, -1.0);
  };

  // Recursive radial subtree measurement & placement relative to `(0, 0)`.
  auto layout_radial_subtree = [&](const RadialTree& rt, double ox, double oy,
                                   bool place_only, double ax, double ay) -> MeasuredRadialTree {
    MeasuredRadialTree m_out;
    m_out.ox = ox;
    m_out.oy = oy;
    const bool along_y = (std::abs(oy) > std::abs(ox));
    const double dir_sign = along_y ? oy : ox;
    const int axis_qt = along_y ? 1 : 0;

    // Identify children attached directly to `rt.root_bus`.
    // In a chain like `Bus4 -> T1 -> Bus1 -> SM_1`, `rt.members` starts at `T1`.
    // In a parallel fault like `Bus4 -> Fault_A/B/C -> R -> GND`, `rt.root_bus`
    // has 1 `RadialTree` per edge OR if they converge at `R`, Tarjan kept them in ONE `RadialTree`!
    // Check all `internal_chains` touching `rt.root_bus`:
    std::vector<std::size_t> root_chains;
    for (std::size_t eid : rt.internal_chains) {
      if (chains[eid].a == rt.root_bus || chains[eid].b == rt.root_bus) {
        root_chains.push_back(eid);
      }
    }
    // Order root_chains deterministically by phase_index (if available) then peer id.
    auto chain_phase = [&](std::size_t eid) -> int {
      const ChainSegment& cs = chains[eid];
      const Id c_id = (cs.a == rt.root_bus) ? cs.conn_ids.front()
                                            : cs.conn_ids.back();
      const auto ait = adj.find(rt.root_bus);
      if (ait != adj.end()) {
        for (const IncEdge& ie : ait->second) {
          if (ie.cid == c_id) return ie.phase_index;
        }
      }
      return -1;
    };
    auto chain_first_block = [&](std::size_t eid) -> Id {
      const ChainSegment& cs = chains[eid];
      if (!cs.chain_blocks.empty()) {
        return (cs.a == rt.root_bus) ? cs.chain_blocks.front()
                                     : cs.chain_blocks.back();
      }
      return (cs.a == rt.root_bus) ? cs.b : cs.a;
    };
    std::sort(root_chains.begin(), root_chains.end(),
              [&](std::size_t ea, std::size_t eb) {
                const int pa = chain_phase(ea);
                const int pb = chain_phase(eb);
                if (pa != pb) {
                  if (pa < 0) return false;
                  if (pb < 0) return true;
                  return pa < pb;
                }
                return chain_first_block(ea) < chain_first_block(eb);
              });

    // Topological BFS distance from `rt.root_bus` inside this radial subtree.
    std::unordered_map<Id, int> depth_of;
    std::unordered_map<Id, std::vector<Id>> children_of;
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
      std::vector<IncEdge> inc = ait->second;
      std::sort(inc.begin(), inc.end(), [&](const IncEdge& x, const IncEdge& y) {
        if (x.phase_index != y.phase_index) {
          if (x.phase_index < 0) return false;
          if (y.phase_index < 0) return true;
          return x.phase_index < y.phase_index;
        }
        if (x.peer != y.peer) return x.peer < y.peer;
        return x.cid < y.cid;
      });
      for (const IncEdge& ie : inc) {
        if (!member_set.count(ie.peer)) continue;
        if (!depth_of.count(ie.peer)) {
          depth_of[ie.peer] = depth_of[u] + 1;
          children_of[u].push_back(ie.peer);
          bfs_nodes.push_back(ie.peer);
          bq.push(ie.peer);
        }
      }
    }

    // Group `bfs_nodes` by topological layer `d >= 1`.
    int max_d = 0;
    for (Id bid : bfs_nodes) {
      max_d = std::max(max_d, depth_of[bid]);
    }
    std::vector<std::vector<Id>> layers(static_cast<std::size_t>(max_d + 1));
    for (Id bid : bfs_nodes) {
      layers[static_cast<std::size_t>(depth_of[bid])].push_back(bid);
    }

    // Determine target orientation for each node in radial subtree.
    std::unordered_map<Id, int> node_qt;
    for (Id bid : bfs_nodes) {
      const auto hit = hints.find(bid);
      const ElectricalRole role =
          (hit != hints.end()) ? hit->second.electrical_role
                               : ElectricalRole::kAuto;
      if (busbar_set.count(bid)) {
        // Sub-busbar perpendicular to radial ray (like Bus1 horizontal on vertical ray,
        // Bus2/Bus3 vertical on horizontal ray).
        node_qt[bid] = along_y ? 0 : 1;
        bus_vertical[bid] = !along_y;
        continue;
      }
      if (role == ElectricalRole::kSource || role == ElectricalRole::kLoad ||
          role == ElectricalRole::kGroundRef ||
          role == ElectricalRole::kFaultBranch) {
        // Terminal element: align its active port directly opposite `(ox, oy)`.
        const auto ait = adj.find(bid);
        std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
        if (ait != adj.end()) {
          for (const IncEdge& ie : ait->second) {
            pin_t.emplace_back(ie.my_pin, std::make_pair(-ox, -oy));
          }
        }
        node_qt[bid] =
            ChooseBestQuarterTurns(orig_blocks.at(bid),
                                   (hit != hints.end()) ? hit->second : BlockLayoutHint{},
                                   pin_t, 0);
      } else {
        // Pass-through 2-terminal element (Transformer, Line, Breaker, Resistor).
        const auto& inc = adj.at(bid);
        std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
        const int my_d = depth_of[bid];
        for (const IncEdge& ie : inc) {
          const int pd = depth_of.count(ie.peer) ? depth_of[ie.peer] : (my_d - 1);
          const double sgn = (pd < my_d) ? -1.0 : 1.0;
          pin_t.emplace_back(ie.my_pin, std::make_pair(sgn * ox, sgn * oy));
        }
        node_qt[bid] =
            ChooseBestQuarterTurns(orig_blocks.at(bid),
                                   (hit != hints.end()) ? hit->second : BlockLayoutHint{},
                                   pin_t, axis_qt);
      }
    }

    // Measure & lay out each layer centered at `cross = 0`, stepping along `(ox, oy)`.
    double max_cross_span = 0.0;
    const bool parallel_to_parent =
        (busbar_set.count(rt.root_bus) != 0) &&
        (along_y == bus_vertical[rt.root_bus]);
    double cur_dist = stub_gap + (parallel_to_parent ? 44.0 : 4.0);
    std::vector<double> layer_cross_width(static_cast<std::size_t>(max_d + 1), 0.0);
    std::unordered_map<Id, std::pair<double, double>> local_center;

    for (int d = 1; d <= max_d; ++d) {
      const auto& row = layers[static_cast<std::size_t>(d)];
      if (row.empty()) continue;
      double total_cross = 0.0;
      double max_along = 0.0;
      std::vector<std::pair<double, double>> item_dims;
      item_dims.reserve(row.size());
      for (Id bid : row) {
        const auto dwh = OrientedDims(bid, node_qt[bid], orig_blocks, hints);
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
        if (i + 1 < row.size()) {
          total_cross += step_gap;
        }
      }
      // Enforce minimum pin separation when connecting multiple layer-1 branches directly to busbar.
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
      layer_cross_width[static_cast<std::size_t>(d)] = total_cross;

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
              prev_c +
              std::max(pin_space, 0.5 * (item_dims[i - 1].first + cw) + step_gap);
          cross_center = std::max(cross_center, min_c);
        }
        if (d == 1) {
          m_out.entry_branch_offsets.push_back(cross_center);
        }
        const double lx = along_y ? cross_center : (dir_sign * c_along);
        const double ly = along_y ? (dir_sign * c_along) : cross_center;
        local_center[bid] = {lx, ly};
        c_cursor = cross_center + 0.5 * cw + step_gap;
      }
      // Recenter layer 1 around 0 if adjusted by pin spacing.
      if (d == 1 && row.size() > 1) {
        const double min_c = along_y ? local_center[row.front()].first
                                     : local_center[row.front()].second;
        const double max_c = along_y ? local_center[row.back()].first
                                     : local_center[row.back()].second;
        const double shift = -0.5 * (min_c + max_c);
        for (std::size_t i = 0; i < row.size(); ++i) {
          if (along_y) local_center[row[i]].first += shift;
          else local_center[row[i]].second += shift;
          m_out.entry_branch_offsets[i] += shift;
        }
        max_cross_span = std::max(
            max_cross_span,
            (max_c - min_c) + 0.5 * (item_dims.front().first + item_dims.back().first));
      }

      cur_dist += max_along + stub_gap;
    }

    m_out.width_along_parent = std::max(32.0, max_cross_span);
    m_out.depth = cur_dist;

    if (place_only) {
      for (Id bid : bfs_nodes) {
        const int qt = node_qt[bid];
        ApplyBlockOrientation(bid, qt, orig_blocks, hints, working_blocks, chosen_qts);
        const auto dwh = OrientedDims(bid, qt, orig_blocks, hints);
        const auto lc = local_center[bid];
        const double cx = ax + lc.first;
        const double cy = ay + lc.second;
        (*final_rects)[bid] = {cx - 0.5 * dwh.first, cy - 0.5 * dwh.second,
                               cx + 0.5 * dwh.first, cy + 0.5 * dwh.second};
      }
    }
    return m_out;
  };

  // Pre-measure every radial tree & store direction.
  for (std::size_t i = 0; i < radial_trees.size(); ++i) {
    const auto dir = choose_radial_dir(radial_trees[i].root_bus, i);
    radial_dims[i] =
        layout_radial_subtree(radial_trees[i], dir.first, dir.second, false, 0.0, 0.0);
  }

  // Compute grid column X coordinates (`col_x[0..n_cols-1]`) & row Y coordinates.
  const std::size_t n_cols = static_cast<std::size_t>(std::round(max_gx)) + 1;
  const std::size_t n_rows = static_cast<std::size_t>(std::round(max_gy)) + 1;
  std::vector<double> col_x(n_cols, 0.0);
  std::vector<double> row_y(n_rows, 0.0);

  auto chain_span_along = [&](const ChainSegment& cs, bool horiz) -> double {
    double sum = 0.0;
    for (Id cb : cs.chain_blocks) {
      const auto dwh = OrientedDims(cb, horiz ? 0 : 1, orig_blocks, hints);
      sum += (horiz ? dwh.first : dwh.second) + stub_gap;
    }
    return sum;
  };

  // Column spacing: accommodate horizontal trunk chains AND bottom hub radial footprint.
  double min_col_span = 180.0;
  for (const ChainSegment& cs : chains) {
    if (!cs.in_core) continue;
    const auto ga = bus_grid.find(cs.a);
    const auto gb = bus_grid.find(cs.b);
    if (ga == bus_grid.end() || gb == bus_grid.end()) continue;
    if (std::abs(ga->second.gy - gb->second.gy) < 0.25 &&
        std::abs(ga->second.gx - gb->second.gx) > 0.5) {
      const double per_unit =
          (chain_span_along(cs, true) + stub_gap + 40.0) /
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
          std::max(min_col_span, (bot_total_w + 180.0) / static_cast<double>(n_cols - 1));
    }
  }
  min_col_span = SnapCoord(min_col_span, grid);
  for (std::size_t c = 0; c < n_cols; ++c) {
    col_x[c] = origin_x + static_cast<double>(c) * min_col_span;
  }

  // Row spacing: accommodate vertical chains & vertical radial subtrees.
  double row_step_top_mid = 160.0;
  double row_step_mid_bot = 170.0;
  for (const ChainSegment& cs : chains) {
    if (!cs.in_core) continue;
    const auto ga = bus_grid.find(cs.a);
    const auto gb = bus_grid.find(cs.b);
    if (ga == bus_grid.end() || gb == bus_grid.end()) continue;
    if (std::abs(ga->second.gx - gb->second.gx) < 0.25 &&
        std::abs(ga->second.gy - gb->second.gy) > 0.5) {
      const double req = chain_span_along(cs, false) + stub_gap + 56.0;
      if (std::min(ga->second.gy, gb->second.gy) < 0.5) {
        row_step_top_mid = std::max(row_step_top_mid, req);
      } else {
        row_step_mid_bot = std::max(row_step_mid_bot, req);
      }
    }
  }
  for (Id bid : core_buses) {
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
  row_step_top_mid = SnapCoord(row_step_top_mid, grid);
  row_step_mid_bot = SnapCoord(row_step_mid_bot, grid);
  for (std::size_t r = 0; r < n_rows; ++r) {
    if (r == 0) row_y[0] = origin_y;
    else if (r == 1) row_y[1] = row_y[0] + row_step_top_mid;
    else row_y[r] = row_y[r - 1] + row_step_mid_bot;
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

  // Compute busbar center coordinates, offsetting left/right column feeders
  // slightly inward so top-down drops clear outer wing loads cleanly with 0 bends.
  std::unordered_map<Id, Point> bus_center;
  const double side_col_inward_shift = 40.0;
  for (Id bid : core_buses) {
    const GridCoord& gc = bus_grid[bid];
    double x = map_grid_x(gc.gx);
    const double y = map_grid_y(gc.gy);
    if (!gc.is_top_row && !gc.is_bottom_hub && n_cols >= 2) {
      if (gc.is_left_col) x += side_col_inward_shift;
      else if (gc.is_right_col) x -= side_col_inward_shift;
    }
    bus_center[bid] = {SnapCoord(x, grid), SnapCoord(y, grid)};
  }

  // Place core busbars at initial default span (resizing happens in Stage C3).
  for (Id bid : core_buses) {
    const int qt = bus_vertical[bid] ? 1 : 0;
    ApplyBlockOrientation(bid, qt, orig_blocks, hints, working_blocks, chosen_qts);
    const Rect orig_r = SanitizeRect(orig_blocks.at(bid).rect);
    const double thick =
        std::clamp(std::min(orig_r.r - orig_r.l, orig_r.b - orig_r.t), 4.0, 24.0);
    const double span = std::max(
        56.0, std::max(orig_r.r - orig_r.l, orig_r.b - orig_r.t));
    const Point c = bus_center[bid];
    if (qt % 2 == 0) {
      (*final_rects)[bid] = {c.x - 0.5 * span, c.y - 0.5 * thick,
                             c.x + 0.5 * span, c.y + 0.5 * thick};
    } else {
      (*final_rects)[bid] = {c.x - 0.5 * thick, c.y - 0.5 * span,
                             c.x + 0.5 * thick, c.y + 0.5 * span};
    }
  }

  // Place intermediate chain blocks along core BusChainEdges.
  for (const ChainSegment& cs : chains) {
    if (!cs.in_core || cs.chain_blocks.empty()) continue;
    const Point ca = bus_center[cs.a];
    const Point cb = bus_center[cs.b];
    const auto& ga = bus_grid[cs.a];
    const auto& gb = bus_grid[cs.b];
    const bool horiz = (std::abs(ga.gy - gb.gy) < 0.25 &&
                        std::abs(cb.x - ca.x) >= std::abs(cb.y - ca.y));

    const std::size_t k = cs.chain_blocks.size();
    if (horiz) {
      const double y_axis = 0.5 * (ca.y + cb.y);
      const double x0 = ca.x;
      const double x1 = cb.x;
      for (std::size_t i = 0; i < k; ++i) {
        const Id mbid = cs.chain_blocks[i];
        const double cx =
            SnapCoord(x0 + (static_cast<double>(i + 1) / static_cast<double>(k + 1)) *
                               (x1 - x0),
                      grid);
        std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
        const auto ait = adj.find(mbid);
        if (ait != adj.end()) {
          const Id prev_b = (i == 0) ? cs.a : cs.chain_blocks[i - 1];
          const Id next_b = (i + 1 == k) ? cs.b : cs.chain_blocks[i + 1];
          const double sgn_dir = (x1 >= x0) ? 1.0 : -1.0;
          for (const IncEdge& ie : ait->second) {
            if (ie.peer == prev_b) pin_t.emplace_back(ie.my_pin, std::make_pair(-sgn_dir, 0.0));
            else if (ie.peer == next_b) pin_t.emplace_back(ie.my_pin, std::make_pair(sgn_dir, 0.0));
          }
        }
        const auto hit = hints.find(mbid);
        const int qt = ChooseBestQuarterTurns(
            orig_blocks.at(mbid),
            (hit != hints.end()) ? hit->second : BlockLayoutHint{}, pin_t, 0);
        ApplyBlockOrientation(mbid, qt, orig_blocks, hints, working_blocks, chosen_qts);
        const auto dwh = OrientedDims(mbid, qt, orig_blocks, hints);
        (*final_rects)[mbid] = {cx - 0.5 * dwh.first, y_axis - 0.5 * dwh.second,
                                cx + 0.5 * dwh.first, y_axis + 0.5 * dwh.second};
      }
    } else {
      // Vertical column chain: align vertically with the horizontal column busbar!
      const double x_axis =
          (!ga.is_top_row && !ga.is_bottom_hub)
              ? ca.x
              : ((!gb.is_top_row && !gb.is_bottom_hub) ? cb.x
                                                       : 0.5 * (ca.x + cb.x));
      // When descending from side column busbar (e.g. Bus5 -> Line4_5 -> Bus4),
      // shift Line4_5 inward slightly so Bus5's outer load has full clearance.
      double x_drop = x_axis;
      if ((ga.is_bottom_hub || gb.is_bottom_hub) &&
          !(ga.is_bottom_hub && gb.is_bottom_hub)) {
        const GridCoord& col_g = ga.is_bottom_hub ? gb : ga;
        if (col_g.is_left_col) x_drop = x_axis + 28.0;
        else if (col_g.is_right_col) x_drop = x_axis - 28.0;
      }
      x_drop = SnapCoord(x_drop, grid);
      const double y0 = ca.y;
      const double y1 = cb.y;
      for (std::size_t i = 0; i < k; ++i) {
        const Id mbid = cs.chain_blocks[i];
        const double cy =
            SnapCoord(y0 + (static_cast<double>(i + 1) / static_cast<double>(k + 1)) *
                               (y1 - y0),
                      grid);
        std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
        const auto ait = adj.find(mbid);
        if (ait != adj.end()) {
          const Id prev_b = (i == 0) ? cs.a : cs.chain_blocks[i - 1];
          const Id next_b = (i + 1 == k) ? cs.b : cs.chain_blocks[i + 1];
          const double sgn_dir = (y1 >= y0) ? 1.0 : -1.0;
          for (const IncEdge& ie : ait->second) {
            if (ie.peer == prev_b) pin_t.emplace_back(ie.my_pin, std::make_pair(0.0, -sgn_dir));
            else if (ie.peer == next_b) pin_t.emplace_back(ie.my_pin, std::make_pair(0.0, sgn_dir));
          }
        }
        const auto hit = hints.find(mbid);
        const int qt = ChooseBestQuarterTurns(
            orig_blocks.at(mbid),
            (hit != hints.end()) ? hit->second : BlockLayoutHint{}, pin_t, 1);
        ApplyBlockOrientation(mbid, qt, orig_blocks, hints, working_blocks, chosen_qts);
        const auto dwh = OrientedDims(mbid, qt, orig_blocks, hints);
        (*final_rects)[mbid] = {x_drop - 0.5 * dwh.first, cy - 0.5 * dwh.second,
                                x_drop + 0.5 * dwh.first, cy + 0.5 * dwh.second};
      }
    }
  }

  // Stage C2b: Place all radial subtrees on the outward side of their parent core bus.
  for (Id bid : core_buses) {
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
    // Offset side-column outward loads outward away from the inner feeder column.
    if (!gc.is_top_row && !gc.is_bottom_hub && rlist.size() == 1 && !vert_bus) {
      cursor = (gc.is_left_col ? -28.0 : 28.0) -
               0.5 * radial_dims[rlist[0]].width_along_parent;
    }
    for (std::size_t i = 0; i < rlist.size(); ++i) {
      const std::size_t rt_idx = rlist[i];
      const MeasuredRadialTree& md = radial_dims[rt_idx];
      const double sub_mid = cursor + 0.5 * md.width_along_parent;
      double ax = bc.x;
      double ay = bc.y;
      if (std::abs(md.oy) > std::abs(md.ox)) {
        ax += SnapCoord(sub_mid, grid);
      } else {
        ay += SnapCoord(sub_mid, grid);
      }
      (void)layout_radial_subtree(radial_trees[rt_idx], md.ox, md.oy, true, ax, ay);
      cursor += md.width_along_parent + subtree_gap;
    }
  }

  // Collect all busbars in this component (core + radial sub-busbars) and
  // execute Stage C3 adaptive resizing + sliding pin normalization.
  std::vector<Id> all_comp_buses = comp_buses;
  // Process core buses after sub-busbars so sub-busbar pin world positions are fixed first.
  std::sort(all_comp_buses.begin(), all_comp_buses.end(), [&](Id a, Id b) {
    const bool ca = core_bus_set.count(a) != 0;
    const bool cb = core_bus_set.count(b) != 0;
    if (ca != cb) return !ca;
    return a < b;
  });

  for (Id bid : all_comp_buses) {
    const int qt = chosen_qts->count(bid) ? chosen_qts->at(bid)
                                          : (bus_vertical[bid] ? 1 : 0);
    Rect br = final_rects->at(bid);
    std::vector<Pin> updated_pins;
    SolveBusbarResizingAndPins(bid, qt, orig_blocks, hints, adj, *final_rects,
                               *working_blocks, cfg, &br, &updated_pins);
    (*final_rects)[bid] = br;
    (*working_blocks)[bid].pins = std::move(updated_pins);
  }

  // Final overlap safety check within component.
  auto rects_overlap_padded = [&](const Rect& a, const Rect& b) -> bool {
    const double pad = std::max(4.0, cfg.obstacle_buffer);
    return a.r + pad > b.l && a.l - pad < b.r &&
           a.b + pad > b.t && a.t - pad < b.b;
  };
  bool any_overlap = false;
  for (std::size_t i = 0; i < comp_nodes.size() && !any_overlap; ++i) {
    const Rect& ra = final_rects->at(comp_nodes[i]);
    for (std::size_t j = i + 1; j < comp_nodes.size(); ++j) {
      if (rects_overlap_padded(ra, final_rects->at(comp_nodes[j]))) {
        any_overlap = true;
        break;
      }
    }
  }
  if (any_overlap) {
    std::vector<std::pair<Id, Rect>> comp_placed;
    comp_placed.reserve(comp_nodes.size());
    for (Id bid : comp_nodes) {
      comp_placed.emplace_back(bid, final_rects->at(bid));
    }
    electrical_detail::RemoveOverlapsVpsc2D(&comp_placed, hints, cfg, true);
    for (const auto& kv : comp_placed) {
      (*final_rects)[kv.first] = kv.second;
    }
    // Re-project busbar pins after VPSC so ports stay cleanly aligned.
    for (Id bid : all_comp_buses) {
      const int qt = chosen_qts->count(bid) ? chosen_qts->at(bid)
                                            : (bus_vertical[bid] ? 1 : 0);
      Rect br = final_rects->at(bid);
      std::vector<Pin> updated_pins;
      SolveBusbarResizingAndPins(bid, qt, orig_blocks, hints, adj, *final_rects,
                                 *working_blocks, cfg, &br, &updated_pins);
      (*final_rects)[bid] = br;
      (*working_blocks)[bid].pins = std::move(updated_pins);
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
  *comp_bbox_out = bbox;
  return true;
}

}  // namespace

bool TryPlaceBusbarSldTrackC(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<EquipotentialNet>& /*nets*/,
    const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects,
    Rect orig_bbox,
    bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out,
    std::unordered_map<Id, Rect>* final_rects_out,
    std::unordered_map<Id, Block>* working_blocks_out,
    LayoutResult* result_out) {
  if (movable_ids.empty()) {
    return false;
  }
  std::unordered_set<Id> movable_set(movable_ids.begin(), movable_ids.end());
  std::unordered_set<Id> busbar_set;
  for (Id bid : movable_ids) {
    const auto hit = hints.find(bid);
    if (hit != hints.end() &&
        (hit->second.is_busbar ||
         hit->second.electrical_role == ElectricalRole::kBusbar)) {
      busbar_set.insert(bid);
    }
  }
  if (busbar_set.empty() ||
      busbar_set.size() > cfg.sld_exact_grid_max_buses ||
      movable_ids.size() > 400) {
    return false;
  }

  // Build undirected adjacency over movable blocks.
  std::unordered_map<Id, std::vector<IncEdge>> adj;
  std::vector<Id> sorted_conn_ids;
  sorted_conn_ids.reserve(conns.size());
  for (const auto& kv : conns) {
    sorted_conn_ids.push_back(kv.first);
  }
  std::sort(sorted_conn_ids.begin(), sorted_conn_ids.end());

  for (Id cid : sorted_conn_ids) {
    const Conn& c = conns.at(cid);
    if (!movable_set.count(c.src) || !movable_set.count(c.dst) ||
        c.src == c.dst) {
      continue;
    }
    int ph = -1;
    if (const auto ehit = edge_hints.find(cid); ehit != edge_hints.end()) {
      ph = ehit->second.phase_index;
    }
    adj[c.src].push_back({cid, c.dst, c.sp, c.dp, ph});
    adj[c.dst].push_back({cid, c.src, c.dp, c.sp, ph});
  }

  // Partition movable_ids into connected components.
  std::unordered_set<Id> visited;
  std::vector<std::vector<Id>> components;
  for (Id bid : movable_ids) {
    if (!visited.insert(bid).second) continue;
    std::vector<Id> comp;
    std::queue<Id> q;
    q.push(bid);
    while (!q.empty()) {
      const Id u = q.front();
      q.pop();
      comp.push_back(u);
      if (const auto ait = adj.find(u); ait != adj.end()) {
        for (const IncEdge& ie : ait->second) {
          if (visited.insert(ie.peer).second) {
            q.push(ie.peer);
          }
        }
      }
    }
    std::sort(comp.begin(), comp.end());
    components.push_back(std::move(comp));
  }

  std::unordered_map<Id, Rect> candidate_rects;
  candidate_rects.reserve(blocks.size());
  for (const auto& kv : blocks) {
    candidate_rects.emplace(kv.first, SanitizeRect(kv.second.rect));
  }
  std::unordered_map<Id, Block> candidate_blocks = blocks;
  std::unordered_map<Id, int> chosen_qts;

  double cursor_x = 0.0;
  double cursor_y = 0.0;
  double row_max_h = 0.0;
  const double comp_gap = std::max(64.0, cfg.component_gap);
  const double wrap_w = 1600.0;

  for (const auto& comp : components) {
    bool has_comp_bus = false;
    for (Id bid : comp) {
      if (busbar_set.count(bid)) {
        has_comp_bus = true;
        break;
      }
    }
    Rect c_bbox{};
    if (has_comp_bus) {
      if (!LayoutSingleComponent(comp, busbar_set, blocks, hints, adj, cfg,
                                 cursor_x, cursor_y, &candidate_rects,
                                 &candidate_blocks, &chosen_qts, &c_bbox)) {
        return false;
      }
      // Shift component so its top-left aligns cleanly at (cursor_x, cursor_y).
      const double dx = cursor_x - c_bbox.l;
      const double dy = cursor_y - c_bbox.t;
      for (Id bid : comp) {
        Rect& r = candidate_rects[bid];
        r.l += dx;
        r.r += dx;
        r.t += dy;
        r.b += dy;
      }
      const double cw = c_bbox.r - c_bbox.l;
      const double ch = c_bbox.b - c_bbox.t;
      cursor_x += cw + comp_gap;
      row_max_h = std::max(row_max_h, ch);
      if (cursor_x > wrap_w) {
        cursor_x = 0.0;
        cursor_y += row_max_h + comp_gap;
        row_max_h = 0.0;
      }
    } else {
      // Non-busbar disconnected mini-component: stack neatly with original relative geometry.
      Rect orig_c = candidate_rects[comp.front()];
      for (Id bid : comp) {
        const Rect& r = candidate_rects[bid];
        orig_c.l = std::min(orig_c.l, r.l);
        orig_c.t = std::min(orig_c.t, r.t);
        orig_c.r = std::max(orig_c.r, r.r);
        orig_c.b = std::max(orig_c.b, r.b);
      }
      const double dx = cursor_x - orig_c.l;
      const double dy = cursor_y - orig_c.t;
      for (Id bid : comp) {
        Rect& r = candidate_rects[bid];
        r.l += dx;
        r.r += dx;
        r.t += dy;
        r.b += dy;
      }
      cursor_x += (orig_c.r - orig_c.l) + comp_gap;
      row_max_h = std::max(row_max_h, orig_c.b - orig_c.t);
    }
  }

  std::vector<std::pair<Id, Rect>> placed;
  placed.reserve(movable_ids.size());
  for (Id bid : movable_ids) {
    placed.emplace_back(bid, candidate_rects.at(bid));
  }

  // Re-center around original bounding box centroid so View doesn't jump wildly.
  if (has_orig_bbox && !placed.empty()) {
    Rect new_bbox = placed.front().second;
    for (const auto& kv : placed) {
      new_bbox.l = std::min(new_bbox.l, kv.second.l);
      new_bbox.t = std::min(new_bbox.t, kv.second.t);
      new_bbox.r = std::max(new_bbox.r, kv.second.r);
      new_bbox.b = std::max(new_bbox.b, kv.second.b);
    }
    const double dx = SnapCoord(
        0.5 * (orig_bbox.l + orig_bbox.r) - 0.5 * (new_bbox.l + new_bbox.r),
        cfg.grid_snap);
    const double dy = SnapCoord(
        0.5 * (orig_bbox.t + orig_bbox.b) - 0.5 * (new_bbox.t + new_bbox.b),
        cfg.grid_snap);
    if (std::isfinite(dx) && std::isfinite(dy)) {
      for (auto& kv : placed) {
        kv.second.l += dx;
        kv.second.r += dx;
        kv.second.t += dy;
        kv.second.b += dy;
        candidate_rects[kv.first] = kv.second;
      }
    }
  }

  if (!locked_rects.empty()) {
    (void)ResolvePartialLayoutAgainstFixedObstacles(&placed, nullptr,
                                                    locked_rects, cfg);
    for (const auto& kv : placed) {
      candidate_rects[kv.first] = kv.second;
    }
  }

  // Emit quarter_turns and updated pins cleanly for all changed or busbar blocks.
  for (Id bid : movable_ids) {
    const auto hit = hints.find(bid);
    const int orig_qt =
        (hit != hints.end()) ? (((hit->second.quarter_turns % 4) + 4) % 4) : 0;
    const auto qit = chosen_qts.find(bid);
    const int new_qt = (qit != chosen_qts.end()) ? qit->second : orig_qt;
    const bool is_bus = (busbar_set.count(bid) != 0);
    if (new_qt != orig_qt) {
      result_out->block_quarter_turns.emplace_back(bid, new_qt);
    }
    if (is_bus || new_qt != orig_qt) {
      result_out->block_updated_pins.emplace_back(bid,
                                                  candidate_blocks.at(bid).pins);
    }
  }

  *placed_blocks_out = std::move(placed);
  *final_rects_out = std::move(candidate_rects);
  *working_blocks_out = std::move(candidate_blocks);
  return true;
}

}  // namespace sld_detail
}  // namespace localroute
