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
#include "localroute/spatial_grid_index.h"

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

struct BayTapFeeder {
  Id anchor_block = 0;
  Id first_feeder_block = 0;
  std::vector<Id> members;
  double tap_slot_pos = 0.0;
};

struct SubstationBay {
  std::vector<Id> series_blocks;  // ordered from bus_top -> bus_bot
  std::vector<BayTapFeeder> tap_feeders;
  bool is_bus_coupler = false;
  int breaker_count = 0;
};

struct SubstationBusRadial {
  Id first_node = 0;
  std::vector<Id> members;
};

struct SubstationBayCluster {
  Id bus_top = 0;
  Id bus_bot = 0;
  std::vector<SubstationBay> bays;
  std::vector<SubstationBusRadial> top_bus_radials;
  std::vector<SubstationBusRadial> bot_bus_radials;
};

constexpr std::size_t kTrackCExactGridMaxNodes = 400;

bool IsQuarterTurnAllowed(const BlockLayoutHint& h, int cand_qt,
                          const LayoutConfig& cfg) {
  const int orig_qt = ((h.quarter_turns % 4) + 4) % 4;
  const int norm_cand = ((cand_qt % 4) + 4) % 4;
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
  const int orig_qt = ((h.quarter_turns % 4) + 4) % 4;
  const int norm_qt = ((target_qt % 4) + 4) % 4;
  return IsQuarterTurnAllowed(h, norm_qt, cfg) ? norm_qt : orig_qt;
}

bool IsBusbarVerticalAtQt(const Block& orig_blk, const BlockLayoutHint& h,
                          int target_qt) {
  const Rect orig_r = SanitizeRect(orig_blk.rect);
  const bool orig_rect_vert = (orig_r.b - orig_r.t) > (orig_r.r - orig_r.l);
  const int orig_qt = ((h.quarter_turns % 4) + 4) % 4;
  const int norm_qt = ((target_qt % 4) + 4) % 4;
  const bool swap_wh = (((norm_qt ^ orig_qt) & 1) != 0);
  return swap_wh ? !orig_rect_vert : orig_rect_vert;
}

int ChooseBusbarQuarterTurn(const Block& orig_blk, const BlockLayoutHint& h,
                            bool prefer_vertical, const LayoutConfig& cfg) {
  const int orig_qt = ((h.quarter_turns % 4) + 4) % 4;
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

// Rotates a non-busbar block's dimensions & pins to best align its connected
// pins toward each neighbor center direction `(dx, dy)`.
int ChooseBestQuarterTurns(
    const Block& orig_blk, const BlockLayoutHint& hint,
    const std::vector<std::pair<Id, std::pair<double, double>>>& pin_targets,
    int fallback_qt, const LayoutConfig& cfg) {
  const int orig_qt = ((hint.quarter_turns % 4) + 4) % 4;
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
  const int orig_qt = ((h.quarter_turns % 4) + 4) % 4;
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
  const int orig_qt = ((h.quarter_turns % 4) + 4) % 4;
  const int norm_qt = ResolveAllowedQuarterTurn(h, target_qt, cfg);
  const bool swap_wh = (((norm_qt ^ orig_qt) & 1) != 0);
  return swap_wh ? std::make_pair(rh, rw) : std::make_pair(rw, rh);
}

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
  const std::size_t n = pos->size();
  struct Cluster {
    double sum = 0.0;
    double weight = 0.0;
    std::size_t count = 0;
    double start() const { return sum / weight; }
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
    std::vector<Pin>* bus_pins_out,
    bool allow_expand_override = true,
    bool clamp_unaligned_face = true) {
  const auto bit = orig_blocks.find(bus_id);
  if (bit == orig_blocks.end()) return;
  const Block& orig_blk = bit->second;
  const auto hit = hints.find(bus_id);
  const BlockLayoutHint h = (hit != hints.end()) ? hit->second : BlockLayoutHint{};
  const int orig_qt = ((h.quarter_turns % 4) + 4) % 4;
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

  // Collect all connected pins on this busbar and compute ideal projection + side.
  std::unordered_map<Id, std::vector<const IncEdge*>> pin_edges;
  if (const auto ait = adj.find(bus_id); ait != adj.end()) {
    for (const IncEdge& ie : ait->second) {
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
  std::vector<PinSlot> side0_slots;  // kUp or kLeft
  std::vector<PinSlot> side1_slots;  // kDown or kRight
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
        if (clamp_unaligned_face && !aligned_face) {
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

    // For a vertical busbar, allow a collinear top/bottom feeder to exit straight
    // from the corresponding end cap with zero bends.
    if (!horz && valid_peers == 1 && std::abs(avg_perp - b_cx) <= 1e-3) {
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
      p.y = rsl.slot.side_pos ? 1.0 : 0.0;
      p.dirs = rsl.slot.side_pos ? kDown : kUp;
    } else {
      p.y = norm_t;
      p.x = rsl.slot.side_pos ? 1.0 : 0.0;
      p.dirs = rsl.slot.side_pos ? kRight : kLeft;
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
      comp_nodes.size() > kTrackCExactGridMaxNodes) {
    return false;
  }

  // Build sorted unique-neighbor map once for both Stage C0 bay detection and
  // series-chain contraction.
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

  // Stage C0.0 + C1 Mode 2: Detect double-busbar / 3-of-2 substation bay
  // structures and solve with parallel dual-rail bay alignment when applicable.
  auto try_detect_substation_bay_cluster =
      [&](SubstationBayCluster* out_cluster) -> bool {
    if (comp_buses.size() < 2) {
      return false;
    }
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

    // Guard voltage-level compatibility when both busbars carry voltage metadata.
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

    // Build BCC-internal adjacency; require every non-busbar vertex inside the
    // main BCC to be a degree-2 internal bay switch/series element.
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

    // Trace every vertex-disjoint bay path from bus_a to bus_b.
    std::vector<SubstationBay> bays;
    std::unordered_set<Id> used_bay_starts;
    int bays_with_breaker = 0;
    for (Id start_node : bcc_adj[bus_a]) {
      if (start_node == bus_b || used_bay_starts.count(start_node)) {
        return false;
      }
      SubstationBay bay;
      Id prev = bus_a;
      Id cur = start_node;
      std::unordered_set<Id> seen_in_bay{bus_a};
      while (cur != bus_b) {
        if (!seen_in_bay.insert(cur).second || busbar_set.count(cur)) {
          return false;
        }
        bay.series_blocks.push_back(cur);
        const auto hit = hints.find(cur);
        if (hit != hints.end()) {
          const ElectricalRole role = hit->second.electrical_role;
          if (role == ElectricalRole::kTransmissionLine ||
              role == ElectricalRole::kIsolationBarrier ||
              role == ElectricalRole::kSource ||
              role == ElectricalRole::kLoad ||
              role == ElectricalRole::kGroundRef ||
              role == ElectricalRole::kFaultBranch) {
            return false;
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
      if (bay.series_blocks.empty() || bay.series_blocks.size() > 7) {
        return false;
      }
      used_bay_starts.insert(start_node);
      if (bay.breaker_count > 0) {
        ++bays_with_breaker;
      }
      bays.push_back(std::move(bay));
    }

    if (bays.size() < 2 || bays_with_breaker < 2) {
      return false;
    }

    // Collect tap feeder subtrees anchored along each bay's series blocks and
    // any external radial subtrees anchored directly on bus_a / bus_b.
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
        std::vector<IncEdge> inc = ait->second;
        std::sort(inc.begin(), inc.end(),
                  [](const IncEdge& x, const IncEdge& y) {
                    if (x.peer != y.peer) return x.peer < y.peer;
                    return x.cid < y.cid;
                  });
        for (const IncEdge& ie : inc) {
          if (ie.peer == root_anchor) continue;
          if (bcc_verts.count(ie.peer)) {
            // Do not allow feeder tree to loop back to another bay/busbar in core.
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
        for (const IncEdge& ie : ait->second) {
          if (ie.peer == prev_in_bay) pin_prev = ie.my_pin;
          if (ie.peer == next_in_bay) pin_next = ie.my_pin;
        }
        std::vector<IncEdge> inc = ait->second;
        std::sort(inc.begin(), inc.end(),
                  [](const IncEdge& x, const IncEdge& y) {
                    if (x.peer != y.peer) return x.peer < y.peer;
                    return x.cid < y.cid;
                  });
        for (const IncEdge& ie : inc) {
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
                  if (OrderedDoubleLess(x.tap_slot_pos, y.tap_slot_pos)) {
                    return true;
                  }
                  if (OrderedDoubleLess(y.tap_slot_pos, x.tap_slot_pos)) {
                    return false;
                  }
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
      std::vector<IncEdge> inc = ait->second;
      std::sort(inc.begin(), inc.end(),
                [](const IncEdge& x, const IncEdge& y) {
                  if (x.peer != y.peer) return x.peer < y.peer;
                  return x.cid < y.cid;
                });
      for (const IncEdge& ie : inc) {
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

    SubstationBayCluster cluster;
    cluster.bus_top = bus_a;
    cluster.bus_bot = bus_b;
    if (!collect_bus_radials(bus_a, &cluster.top_bus_radials) ||
        !collect_bus_radials(bus_b, &cluster.bot_bus_radials)) {
      return false;
    }
    if (claimed.size() != comp_set.size()) {
      return false;
    }

    // Order feeder bays deterministically and center any bus-coupler bays.
    std::vector<SubstationBay> feeder_bays;
    std::vector<SubstationBay> coupler_bays;
    for (SubstationBay& b : bays) {
      if (b.is_bus_coupler) {
        coupler_bays.push_back(std::move(b));
      } else {
        feeder_bays.push_back(std::move(b));
      }
    }
    // Require either at least one feeder bay with T-taps, or strictly pure
    // switch-only coupler bays (all members kBreakerSwitch, <= 3 per bay).
    if (feeder_bays.empty()) {
      for (const SubstationBay& cb : coupler_bays) {
        if (cb.breaker_count != static_cast<int>(cb.series_blocks.size()) ||
            cb.series_blocks.size() > 3) {
          return false;
        }
      }
    }

    // Both main busbars must be allowed to orient horizontally; otherwise fall
    // back to Mode 1 rather than forcing a vertical main rail across horizontal tracks.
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

    *out_cluster = std::move(cluster);
    return true;
  };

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

  SubstationBayCluster sub_cluster;
  if (try_detect_substation_bay_cluster(&sub_cluster)) {
    std::unordered_map<Id, bool> bus_vertical;
    for (Id bid : comp_buses) {
      const auto hit = hints.find(bid);
      const BlockLayoutHint h =
          (hit != hints.end()) ? hit->second : BlockLayoutHint{};
      bus_vertical[bid] =
          IsBusbarVerticalAtQt(orig_blocks.at(bid), h,
                               ((h.quarter_turns % 4) + 4) % 4);
    }
    auto orient_main_rail = [&](Id rail_id) {
      const auto hit = hints.find(rail_id);
      const BlockLayoutHint h =
          (hit != hints.end()) ? hit->second : BlockLayoutHint{};
      const int qt = ChooseBusbarQuarterTurn(
          orig_blocks.at(rail_id), h, /*prefer_vertical=*/false, cfg);
      ApplyBlockOrientation(rail_id, qt, orig_blocks, hints, cfg,
                            working_blocks, chosen_qts);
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
        std::vector<IncEdge> inc = ait->second;
        std::sort(inc.begin(), inc.end(),
                  [](const IncEdge& x, const IncEdge& y) {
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
        for (const IncEdge& ie : inc) {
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
            for (const IncEdge& ie : ait->second) {
              pin_t.emplace_back(ie.my_pin, std::make_pair(-ox, -oy));
            }
          }
          node_qt[bid] =
              ChooseBestQuarterTurns(orig_blocks.at(bid), h, pin_t, 0, cfg);
        } else {
          std::vector<std::pair<Id, std::pair<double, double>>> pin_t;
          const int my_d = depth_of[bid];
          if (const auto ait = adj.find(bid); ait != adj.end()) {
            for (const IncEdge& ie : ait->second) {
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

    // Determine orientations & dimensions for every bay's series blocks, plus
    // measure every tap feeder and direct rail radial subtree.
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
          for (const IncEdge& ie : ait->second) {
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

    // Compute uniform horizontal bay pitch and rail vertical coordinates.
    double bay_pitch = 120.0;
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

    // Place series bay columns & horizontal tap feeders.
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

      // Compute raw tap Y targets (including bus-adjacent slots < 0 or > L-1),
      // then enforce bounded spacing strictly between y_top and y_bot.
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

    // Place direct top/bottom main-bus radial subtrees centered symmetrically.
    const double mid_x =
        SnapCoord(0.5 * (col_x.front() + col_x.back()), grid);
    auto place_bus_radials =
        [&](Id rail_id, double rail_y, double dir_oy,
            const std::vector<SubstationBusRadial>& rads,
            const std::vector<MeasuredSubTree>& measures) {
          if (rads.empty()) return;
          double total_w = 0.0;
          const double r_gap = std::max(36.0, item_gap);
          for (std::size_t i = 0; i < rads.size(); ++i) {
            total_w += measures[i].cross_span;
            if (i + 1 < rads.size()) total_w += r_gap;
          }
          double cursor = -0.5 * total_w;
          for (std::size_t i = 0; i < rads.size(); ++i) {
            const double ax =
                SnapCoord(mid_x + cursor + 0.5 * measures[i].cross_span, grid);
            (void)layout_sub_tree(rail_id, rads[i].members, 0.0, dir_oy, true,
                                  ax, rail_y);
            cursor += measures[i].cross_span + r_gap;
          }
        };
    place_bus_radials(sub_cluster.bus_top, y_top, -1.0,
                      sub_cluster.top_bus_radials, top_rad_measures);
    place_bus_radials(sub_cluster.bus_bot, y_bot, 1.0,
                      sub_cluster.bot_bus_radials, bot_rad_measures);

    // Initialize horizontal main busbars before Stage C3 resizing.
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

    // Execute Stage C3 on any feeder sub-busbars first, then on bus_top / bus_bot.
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

    // Enforce strictly parallel equal-length left/right bounds across the two
    // horizontal main substation busbars when both allow resizing & pin slide.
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
      const double common_l = std::min(rt.l, rb.l);
      const double common_r = std::max(rt.r, rb.r);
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

    // Two-pass overlap safety guard, re-converging bay collinearity & equal
    // main-rail bounds when VPSC moves blocks without introducing new overlap.
    auto rects_overlap_padded = [&](const Rect& a, const Rect& b) -> bool {
      const double pad = std::max(4.0, obs_buf);
      return a.r + pad > b.l && a.l - pad < b.r &&
             a.b + pad > b.t && a.t - pad < b.b;
    };
    auto has_any_comp_overlap = [&]() -> bool {
      for (std::size_t i = 0; i < comp_nodes.size(); ++i) {
        const Rect& ra = final_rects->at(comp_nodes[i]);
        for (std::size_t j = i + 1; j < comp_nodes.size(); ++j) {
          if (rects_overlap_padded(ra, final_rects->at(comp_nodes[j]))) {
            return true;
          }
        }
      }
      return false;
    };
    for (int pass = 0; pass < 2; ++pass) {
      if (!has_any_comp_overlap()) {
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
      // Attempt to restore column X collinearity inside each bay if overlap-free.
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
        if (has_any_comp_overlap()) {
          for (const auto& kv : saved) {
            (*final_rects)[kv.first] = kv.second;
          }
        }
      }
      for (Id bid : sub_comp_buses) {
        const int qt = chosen_qts->count(bid) ? chosen_qts->at(bid)
                                              : (bus_vertical[bid] ? 1 : 0);
        Rect br = final_rects->at(bid);
        std::vector<Pin> updated_pins;
        const bool is_main_rail =
            (bid == sub_cluster.bus_top || bid == sub_cluster.bus_bot);
        SolveBusbarResizingAndPins(bid, qt, orig_blocks, hints, adj,
                                   *final_rects, *working_blocks, cfg, &br,
                                   &updated_pins,
                                   /*allow_expand_override=*/false,
                                   /*clamp_unaligned_face=*/!is_main_rail);
        (*final_rects)[bid] = br;
        (*working_blocks)[bid].pins = std::move(updated_pins);
      }
      const Rect saved_rt = final_rects->at(sub_cluster.bus_top);
      const Rect saved_rb = final_rects->at(sub_cluster.bus_bot);
      const auto saved_pt = (*working_blocks)[sub_cluster.bus_top].pins;
      const auto saved_pb = (*working_blocks)[sub_cluster.bus_bot].pins;
      equalize_parallel_main_rails();
      if (has_any_comp_overlap()) {
        (*final_rects)[sub_cluster.bus_top] = saved_rt;
        (*final_rects)[sub_cluster.bus_bot] = saved_rb;
        (*working_blocks)[sub_cluster.bus_top].pins = saved_pt;
        (*working_blocks)[sub_cluster.bus_bot].pins = saved_pb;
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

  // Stage C0.1: Identify series chain nodes (degree 2 unique neighbors, non-busbar).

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
      if (seg.a == seg.b && seg.chain_blocks.empty()) {
        continue;
      }
      seg.is_bus_chain =
          (seg.a != seg.b && busbar_set.count(seg.a) && busbar_set.count(seg.b));
      const std::size_t idx = chains.size();
      chains.push_back(std::move(seg));
      cnode_chains[u].push_back(idx);
      if (cur != u) {
        cnode_chains[cur].push_back(idx);
      }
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

  // Classify core ring edges and core graph nodes (busbars + non-busbar hubs):
  // BCCs containing >= 2 distinct busbars and >= 2 contracted edges.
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
      for (std::size_t eid : comp_edges) {
        chains[eid].in_core = true;
      }
      for (Id nid : bcc_nodes) {
        if (core_node_set.insert(nid).second) {
          core_nodes.push_back(nid);
        }
      }
    }
  }
  std::sort(core_nodes.begin(), core_nodes.end());

  bool is_tree_spine = false;
  std::vector<Id> tree_spine_path;
  if (core_nodes.empty()) {
    // Acyclic busbar tree fallback: extract longest bus-to-bus diameter path
    // over graph_nodes and mark its chain edges as core spine.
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
        if (pnit == parent_node.end() || peit == parent_eid.end()) {
          break;
        }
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
        if (core_node_set.insert(nid).second) {
          core_nodes.push_back(nid);
        }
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
      for (Id cb : cs.chain_blocks) {
        core_block_set.insert(cb);
      }
    }
  }

  // Map every non-core block (both chain blocks and graph nodes) to a RadialTree
  // rooted at a core node (busbar, trunk busbar, or non-busbar core hub).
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
        return !a.has_fault_or_breaker;  // generator/branch left, fault right
      }
      if (a.members.size() != b.members.size()) {
        return a.members.size() < b.members.size();
      }
      return a.first_node < b.first_node;
    });
  }

  // Stage C1 Mode 1: Orthogonal grid layout for core nodes (busbars + core hubs).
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
    std::sort(kv.second.begin(), kv.second.end(), [&](std::size_t ea, std::size_t eb) {
      const Id va = (chains[ea].a == u) ? chains[ea].b : chains[ea].a;
      const Id vb = (chains[eb].a == u) ? chains[eb].b : chains[eb].a;
      if (va != vb) return va < vb;
      return ea < eb;
    });
  }

  std::vector<Id> cycle;
  if (!is_tree_spine) {
    // Extract principal cycle (longest simple cycle on core_nodes, bounded DFS).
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

  // Pick bottom hub anchor node on cycle (preferring explicit busbars with
  // highest radial attachment count/complexity) when laying out a cycle.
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

    // Mark cycle edges on `chains`.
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
  }

  // Assign continuous orthogonal grid coordinates `(gx, gy)` to cycle / spine nodes.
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

  if (is_tree_spine) {
    for (std::size_t i = 0; i < m; ++i) {
      const bool left_end = (i == 0);
      const bool right_end = (i + 1 == m);
      bus_grid[cycle[i]] = {static_cast<double>(i), 0.0, true, false,
                            left_end, right_end};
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
    // Symmetric 2 x 2 rectangle:
    // cycle[1] (0,0) -- cycle[2] (1,0)
    //    |                  |
    // cycle[0] (0,1) -- cycle[3] (1,1)
    bus_grid[cycle[0]] = {0.0, 1.0, false, true, true, false};
    bus_grid[cycle[1]] = {0.0, 0.0, true, false, true, false};
    bus_grid[cycle[2]] = {1.0, 0.0, true, false, false, true};
    bus_grid[cycle[3]] = {1.0, 1.0, false, false, false, true};
    max_gx = 1.0;
    max_gy = 1.0;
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

  // Place any additional core nodes not on the principal cycle/spine.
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
    // Nudge if already occupied.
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
    for (auto& kv : bus_grid) {
      kv.second.gx += shift_gx;
    }
  }
  for (const auto& kv : bus_grid) {
    max_gx = std::max(max_gx, std::ceil(kv.second.gx));
    max_gy = std::max(max_gy, std::ceil(kv.second.gy));
  }

  // Stage C2: Global Busbar Orientation honoring orientation_locked,
  // allowed_orientations_mask, and cfg.auto_rotate_physical_components.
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
      const double weight =
          (gc.is_top_row && nit->second.is_top_row) ? 1.5 : 1.0;
      if (dgx > dgy) {
        wh += weight;
      } else {
        wv += weight;
      }
    }
    // Check if radial trees carry a continuation busbar wing on a top corner.
    if (!is_tree_spine && gc.is_top_row && !gc.is_bottom_hub) {
      if (const auto rit = bus_radial_trees.find(bid);
          rit != bus_radial_trees.end()) {
        for (std::size_t ridx : rit->second) {
          if (radial_trees[ridx].has_source_bus) {
            wh += 1.0;  // outer generator wing continues top horizontal trunk
          }
        }
      }
    }
    const bool prefer_vert = (wh > wv);
    const int qt = ChooseBusbarQuarterTurn(orig_blk, h, prefer_vert, cfg);
    core_bus_qt[bid] = qt;
    bus_vertical[bid] = IsBusbarVerticalAtQt(orig_blk, h, qt);
  }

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

  // Choose preferred outward direction `(ox, oy)` for each node's radial trees.
  auto choose_radial_dir = [&](Id bid, std::size_t rt_idx) -> std::pair<double, double> {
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
        const int kx = (x.phase_index < 0) ? std::numeric_limits<int>::max()
                                           : x.phase_index;
        const int ky = (y.phase_index < 0) ? std::numeric_limits<int>::max()
                                           : y.phase_index;
        if (kx != ky) return kx < ky;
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
      const BlockLayoutHint h =
          (hit != hints.end()) ? hit->second : BlockLayoutHint{};
      const ElectricalRole role = h.electrical_role;
      if (busbar_set.count(bid)) {
        // Sub-busbar perpendicular to radial ray (subject to orientation locks/mask).
        const int qt = ChooseBusbarQuarterTurn(orig_blocks.at(bid), h, !along_y, cfg);
        node_qt[bid] = qt;
        bus_vertical[bid] = IsBusbarVerticalAtQt(orig_blocks.at(bid), h, qt);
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
            ChooseBestQuarterTurns(orig_blocks.at(bid), h, pin_t, 0, cfg);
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
            ChooseBestQuarterTurns(orig_blocks.at(bid), h, pin_t, axis_qt, cfg);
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
      const auto dwh =
          OrientedDims(cb, horiz ? 0 : 1, orig_blocks, hints, cfg);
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

  // Compute core node center coordinates, offsetting side-column feeders
  // slightly inward on >= 3-column multi-row rings so top-down drops clear
  // outer wing loads cleanly with 0 bends.
  std::unordered_map<Id, Point> bus_center;
  const double side_col_inward_shift = 40.0;
  const bool apply_side_inward_shift =
      (!is_tree_spine && max_gy >= 1.5 && n_cols >= 3);
  for (Id bid : core_nodes) {
    const GridCoord& gc = bus_grid[bid];
    double x = map_grid_x(gc.gx);
    const double y = map_grid_y(gc.gy);
    if (apply_side_inward_shift && !gc.is_top_row && !gc.is_bottom_hub) {
      if (gc.is_left_col) x += side_col_inward_shift;
      else if (gc.is_right_col) x -= side_col_inward_shift;
    }
    bus_center[bid] = {SnapCoord(x, grid), SnapCoord(y, grid)};
  }

  // Place core nodes: explicit busbars at initial default span (resizing happens
  // in Stage C3) and non-busbar core hubs at fixed oriented dimensions.
  for (Id bid : core_nodes) {
    const Point c = bus_center[bid];
    if (busbar_set.count(bid)) {
      const int qt = core_bus_qt.at(bid);
      ApplyBlockOrientation(bid, qt, orig_blocks, hints, cfg, working_blocks,
                            chosen_qts);
      const Rect orig_r = SanitizeRect(orig_blocks.at(bid).rect);
      const double thick =
          std::clamp(std::min(orig_r.r - orig_r.l, orig_r.b - orig_r.t), 4.0, 24.0);
      const double span = std::max(
          56.0, std::max(orig_r.r - orig_r.l, orig_r.b - orig_r.t));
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
        for (const IncEdge& ie : ait->second) {
          if (const auto nit = bus_center.find(ie.peer);
              nit != bus_center.end()) {
            pin_t.emplace_back(ie.my_pin,
                               std::make_pair(nit->second.x - c.x,
                                              nit->second.y - c.y));
          }
        }
      }
      const auto hit = hints.find(bid);
      const BlockLayoutHint h =
          (hit != hints.end()) ? hit->second : BlockLayoutHint{};
      const int qt =
          ChooseBestQuarterTurns(orig_blocks.at(bid), h, pin_t,
                                 ((h.quarter_turns % 4) + 4) % 4, cfg);
      ApplyBlockOrientation(bid, qt, orig_blocks, hints, cfg, working_blocks,
                            chosen_qts);
      const auto dwh = OrientedDims(bid, qt, orig_blocks, hints, cfg);
      (*final_rects)[bid] = {c.x - 0.5 * dwh.first, c.y - 0.5 * dwh.second,
                             c.x + 0.5 * dwh.first, c.y + 0.5 * dwh.second};
    }
  }

  // Group parallel core chains connecting the same unordered endpoint pair so
  // multi-circuit lines stagger across separate parallel lanes cleanly.
  struct IdPairHash {
    std::size_t operator()(const std::pair<Id, Id>& p) const noexcept {
      return std::hash<Id>{}(p.first) * 1315423911u ^ std::hash<Id>{}(p.second);
    }
  };
  std::unordered_map<std::pair<Id, Id>, std::vector<std::size_t>, IdPairHash>
      parallel_core_lanes;
  for (std::size_t eid = 0; eid < chains.size(); ++eid) {
    const ChainSegment& cs = chains[eid];
    if (!cs.in_core || cs.chain_blocks.empty()) continue;
    const auto key =
        (cs.a <= cs.b) ? std::make_pair(cs.a, cs.b) : std::make_pair(cs.b, cs.a);
    parallel_core_lanes[key].push_back(eid);
  }

  // Place intermediate chain blocks along core BusChainEdges.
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

    const auto key =
        (cs.a <= cs.b) ? std::make_pair(cs.a, cs.b) : std::make_pair(cs.b, cs.a);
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
          max_cross_dim = std::max(max_cross_dim, horiz ? dwh.second : dwh.first);
        }
      }
      const double lane_step = std::max(pin_space, max_cross_dim + item_gap);
      lane_off = SnapCoord(
          (static_cast<double>(lane_idx) -
           0.5 * static_cast<double>(lane_list.size() - 1)) *
              lane_step,
          grid);
    }

    const std::size_t k = cs.chain_blocks.size();
    if (horiz) {
      const double y_axis = SnapCoord(0.5 * (ca.y + cb.y) + lane_off, grid);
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
            (hit != hints.end()) ? hit->second : BlockLayoutHint{}, pin_t, 0,
            cfg);
        ApplyBlockOrientation(mbid, qt, orig_blocks, hints, cfg, working_blocks,
                              chosen_qts);
        const auto dwh = OrientedDims(mbid, qt, orig_blocks, hints, cfg);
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
      // When descending from side column middle busbar (e.g. Bus5 -> Line4_5 -> Bus4),
      // shift Line4_5 inward slightly so Bus5's outer load has full clearance.
      double x_drop = x_axis;
      if (apply_side_inward_shift &&
          (ga.is_bottom_hub || gb.is_bottom_hub) &&
          !(ga.is_bottom_hub && gb.is_bottom_hub)) {
        const GridCoord& col_g = ga.is_bottom_hub ? gb : ga;
        if (col_g.gy > 0.5 && col_g.gy < max_gy - 0.5) {
          if (col_g.is_left_col) x_drop = x_axis + 28.0;
          else if (col_g.is_right_col) x_drop = x_axis - 28.0;
        }
      }
      x_drop = SnapCoord(x_drop + lane_off, grid);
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
            (hit != hints.end()) ? hit->second : BlockLayoutHint{}, pin_t, 1,
            cfg);
        ApplyBlockOrientation(mbid, qt, orig_blocks, hints, cfg, working_blocks,
                              chosen_qts);
        const auto dwh = OrientedDims(mbid, qt, orig_blocks, hints, cfg);
        (*final_rects)[mbid] = {x_drop - 0.5 * dwh.first, cy - 0.5 * dwh.second,
                                x_drop + 0.5 * dwh.first, cy + 0.5 * dwh.second};
      }
    }
  }

  // Stage C2b: Place all radial subtrees on the outward side of their parent core node.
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
    // Offset side-column outward loads outward away from the inner feeder column.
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

  // Final overlap safety check within component (up to 2 VPSC passes so
  // busbar expansion itself cannot introduce residual overlap).
  auto rects_overlap_padded = [&](const Rect& a, const Rect& b) -> bool {
    const double pad = std::max(4.0, obs_buf);
    return a.r + pad > b.l && a.l - pad < b.r &&
           a.b + pad > b.t && a.t - pad < b.b;
  };
  for (int pass = 0; pass < 2; ++pass) {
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
    if (!any_overlap) {
      break;
    }
    std::vector<std::pair<Id, Rect>> comp_placed;
    comp_placed.reserve(comp_nodes.size());
    for (Id bid : comp_nodes) {
      comp_placed.emplace_back(bid, final_rects->at(bid));
    }
    electrical_detail::RemoveOverlapsVpsc2D(&comp_placed, hints, cfg,
                                            /*preserve_unmoved_axes=*/pass == 0);
    for (const auto& kv : comp_placed) {
      (*final_rects)[kv.first] = kv.second;
    }
    // Re-project busbar pins after VPSC without growing busbar rects so ports
    // stay aligned while preserving zero overlap.
    for (Id bid : all_comp_buses) {
      const int qt = chosen_qts->count(bid) ? chosen_qts->at(bid)
                                            : (bus_vertical[bid] ? 1 : 0);
      Rect br = final_rects->at(bid);
      std::vector<Pin> updated_pins;
      SolveBusbarResizingAndPins(bid, qt, orig_blocks, hints, adj, *final_rects,
                                 *working_blocks, cfg, &br, &updated_pins,
                                 /*allow_expand_override=*/false);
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

bool LayoutProvincialGridMode3(
    const std::vector<Id>& movable_ids,
    const std::unordered_set<Id>& busbar_set,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::unordered_map<Id, std::vector<IncEdge>>& adj,
    const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects,
    Rect orig_bbox,
    bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out,
    std::unordered_map<Id, Rect>* final_rects_out,
    std::unordered_map<Id, Block>* working_blocks_out,
    LayoutResult* result_out) {
  (void)conns;
  (void)edge_hints;
  if (movable_ids.empty() || busbar_set.empty()) {
    return false;
  }

  auto get_hint = [&](Id bid) -> BlockLayoutHint {
    const auto it = hints.find(bid);
    return (it != hints.end()) ? it->second : BlockLayoutHint{};
  };
  auto voltage_bucket = [&](Id bid) -> long long {
    const double kv = get_hint(bid).voltage_level_kv;
    if (!std::isfinite(kv) || kv <= 0.0) {
      return 0;
    }
    const double clamped_kv = std::min(kv, 1e12);
    return static_cast<long long>(std::llround(clamped_kv * 10.0));
  };
  auto is_busbar = [&](Id bid) -> bool {
    return busbar_set.count(bid) != 0;
  };
  auto is_radial_leaf_role = [&](Id bid) -> bool {
    const ElectricalRole r = get_hint(bid).electrical_role;
    return r == ElectricalRole::kSource || r == ElectricalRole::kLoad ||
           r == ElectricalRole::kFaultBranch || r == ElectricalRole::kGroundRef;
  };
  auto degree_of = [&](Id bid) -> std::size_t {
    const auto it = adj.find(bid);
    return (it != adj.end()) ? it->second.size() : 0;
  };

  const double grid = (cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap))
                          ? cfg.grid_snap
                          : 5.0;
  const double obs_buf = std::max(0.0, FiniteOr(cfg.obstacle_buffer, 8.0));

  constexpr std::size_t kTargetClusterNodes = 32;
  constexpr std::size_t kMaxClusterNodes = 40;
  const std::size_t kMaxClusterBuses = std::max<std::size_t>(
      1, std::min<std::size_t>(cfg.sld_exact_grid_max_buses, 12));

  // L1 Multi-Level Coarsening:
  // Priority 1: explicit substation_group_id (splitting deterministically if
  // oversized).
  // Priority 2: voltage_level_kv + greedy affinity community clustering.
  std::vector<std::vector<Id>> clusters;
  std::vector<Id> cluster_group_id;
  std::unordered_map<Id, std::size_t> node_to_cluster;
  node_to_cluster.reserve(movable_ids.size());

  std::unordered_map<Id, std::vector<Id>> group_members;
  std::vector<Id> ungrouped_ids;
  ungrouped_ids.reserve(movable_ids.size());

  for (Id bid : movable_ids) {
    const BlockLayoutHint h = get_hint(bid);
    if (h.substation_group_id != 0) {
      group_members[h.substation_group_id].push_back(bid);
    } else {
      ungrouped_ids.push_back(bid);
    }
  }

  std::vector<Id> sorted_groups;
  sorted_groups.reserve(group_members.size());
  for (const auto& kv : group_members) {
    sorted_groups.push_back(kv.first);
  }
  std::sort(sorted_groups.begin(), sorted_groups.end());

  auto emit_cluster = [&](std::vector<Id>&& c_nodes, Id gid) {
    if (c_nodes.empty()) {
      return;
    }
    std::sort(c_nodes.begin(), c_nodes.end());
    c_nodes.erase(std::unique(c_nodes.begin(), c_nodes.end()), c_nodes.end());
    const std::size_t cid = clusters.size();
    for (Id bid : c_nodes) {
      node_to_cluster[bid] = cid;
    }
    clusters.push_back(std::move(c_nodes));
    cluster_group_id.push_back(gid);
  };

  for (Id gid : sorted_groups) {
    std::vector<Id>& gnodes = group_members[gid];
    std::sort(gnodes.begin(), gnodes.end());
    std::size_t g_buses = 0;
    for (Id bid : gnodes) {
      if (is_busbar(bid)) {
        ++g_buses;
      }
    }
    if (gnodes.size() <= kMaxClusterNodes && g_buses <= kMaxClusterBuses) {
      emit_cluster(std::move(gnodes), gid);
      continue;
    }
    std::unordered_set<Id> gset(gnodes.begin(), gnodes.end());
    std::unordered_set<Id> gvis;
    gvis.reserve(gnodes.size());
    for (Id seed : gnodes) {
      if (gvis.count(seed)) {
        continue;
      }
      std::vector<Id> chunk;
      std::size_t chunk_buses = 0;
      std::queue<Id> q;
      std::unordered_set<Id> in_queue;
      q.push(seed);
      in_queue.insert(seed);
      while (!q.empty()) {
        const Id u = q.front();
        q.pop();
        if (gvis.count(u)) {
          continue;
        }
        const std::size_t add_bus = is_busbar(u) ? 1 : 0;
        if (!chunk.empty() && (chunk.size() >= kTargetClusterNodes ||
                               chunk_buses + add_bus > kMaxClusterBuses)) {
          break;
        }
        gvis.insert(u);
        chunk.push_back(u);
        chunk_buses += add_bus;
        if (const auto ait = adj.find(u); ait != adj.end()) {
          std::vector<Id> nbrs;
          nbrs.reserve(ait->second.size());
          for (const IncEdge& ie : ait->second) {
            if (gset.count(ie.peer) && !gvis.count(ie.peer) &&
                !in_queue.count(ie.peer)) {
              nbrs.push_back(ie.peer);
            }
          }
          std::sort(nbrs.begin(), nbrs.end());
          for (Id v : nbrs) {
            if (in_queue.insert(v).second) {
              q.push(v);
            }
          }
        }
      }
      emit_cluster(std::move(chunk), gid);
    }
  }

  if (!ungrouped_ids.empty()) {
    std::unordered_set<Id> ungrouped_set(ungrouped_ids.begin(),
                                         ungrouped_ids.end());
    std::sort(ungrouped_ids.begin(), ungrouped_ids.end(), [&](Id a, Id b) {
      const int ba = is_busbar(a) ? 1 : 0;
      const int bb = is_busbar(b) ? 1 : 0;
      if (ba != bb) return ba > bb;
      const long long va = voltage_bucket(a);
      const long long vb = voltage_bucket(b);
      if (va != vb) return va > vb;
      const std::size_t da = degree_of(a);
      const std::size_t db = degree_of(b);
      if (da != db) return da > db;
      return a < b;
    });

    std::unordered_set<Id> assigned;
    assigned.reserve(ungrouped_ids.size());

    struct FrontierCand {
      int score = 0;
      std::size_t deg = 0;
      Id bid = 0;
      bool operator<(const FrontierCand& o) const {
        if (score != o.score) return score < o.score;
        if (deg != o.deg) return deg > o.deg;
        return bid > o.bid;
      }
    };

    for (Id seed : ungrouped_ids) {
      if (assigned.count(seed)) {
        continue;
      }
      std::vector<Id> chunk;
      std::size_t chunk_buses = 0;
      const long long seed_v = voltage_bucket(seed);

      assigned.insert(seed);
      chunk.push_back(seed);
      if (is_busbar(seed)) {
        ++chunk_buses;
      }

      std::priority_queue<FrontierCand> pq;
      auto push_neighbors = [&](Id u) {
        const auto ait = adj.find(u);
        if (ait == adj.end()) {
          return;
        }
        const long long u_v = voltage_bucket(u);
        const bool u_tline =
            (get_hint(u).electrical_role == ElectricalRole::kTransmissionLine);
        for (const IncEdge& ie : ait->second) {
          const Id v = ie.peer;
          if (!ungrouped_set.count(v) || assigned.count(v)) {
            continue;
          }
          const long long v_v = voltage_bucket(v);
          const bool v_tline =
              (get_hint(v).electrical_role == ElectricalRole::kTransmissionLine);
          const bool same_non_zero_v = (v_v > 0 && (v_v == u_v || v_v == seed_v));
          int score = 1;
          if (same_non_zero_v && !u_tline && !v_tline) {
            score = 4;
          } else if (is_radial_leaf_role(v) && degree_of(v) <= 2) {
            score = 3;
          } else if (same_non_zero_v) {
            score = 2;
          }
          pq.push({score, degree_of(v), v});
        }
      };
      push_neighbors(seed);

      while (!pq.empty()) {
        const FrontierCand top = pq.top();
        pq.pop();
        if (assigned.count(top.bid)) {
          continue;
        }
        const std::size_t add_bus = is_busbar(top.bid) ? 1 : 0;
        const bool is_leaf =
            (degree_of(top.bid) <= 2 && !is_busbar(top.bid) && top.score >= 3);
        if (chunk.size() >= kMaxClusterNodes) {
          break;
        }
        if (chunk.size() >= kTargetClusterNodes && !is_leaf) {
          continue;
        }
        if (chunk_buses + add_bus > kMaxClusterBuses) {
          continue;
        }
        assigned.insert(top.bid);
        chunk.push_back(top.bid);
        chunk_buses += add_bus;
        push_neighbors(top.bid);
      }

      emit_cluster(std::move(chunk), 0);
    }
  }

  // Merge tiny orphan non-busbar clusters (<= 2 nodes) strictly within the
  // same substation_group_id (explicit stations stay isolated per group_id,
  // ungrouped fragments only merge into ungrouped clusters).
  {
    std::vector<std::size_t> cluster_bus_counts(clusters.size(), 0);
    std::vector<bool> cluster_dead(clusters.size(), false);
    for (std::size_t ci = 0; ci < clusters.size(); ++ci) {
      std::size_t bc = 0;
      for (Id bid : clusters[ci]) {
        if (is_busbar(bid)) {
          ++bc;
        }
      }
      cluster_bus_counts[ci] = bc;
    }

    for (std::size_t ci = 0; ci < clusters.size(); ++ci) {
      if (cluster_dead[ci] || cluster_bus_counts[ci] > 0 ||
          clusters[ci].size() > 2) {
        continue;
      }
      std::size_t best_target = clusters.size();
      int best_aff = -1;
      for (Id u : clusters[ci]) {
        const long long u_v = voltage_bucket(u);
        const auto ait = adj.find(u);
        if (ait == adj.end()) {
          continue;
        }
        for (const IncEdge& ie : ait->second) {
          const auto nit = node_to_cluster.find(ie.peer);
          if (nit == node_to_cluster.end()) {
            continue;
          }
          const std::size_t cj = nit->second;
          if (cj == ci || cluster_dead[cj]) {
            continue;
          }
          if (cluster_group_id[cj] != cluster_group_id[ci]) {
            continue;
          }
          if (clusters[cj].size() + clusters[ci].size() > kMaxClusterNodes) {
            continue;
          }
          int aff = (voltage_bucket(ie.peer) == u_v && u_v > 0) ? 2 : 1;
          if (get_hint(u).electrical_role != ElectricalRole::kTransmissionLine) {
            aff += 1;
          }
          if (aff > best_aff || (aff == best_aff && cj < best_target)) {
            best_aff = aff;
            best_target = cj;
          }
        }
      }
      if (best_target < clusters.size()) {
        for (Id u : clusters[ci]) {
          node_to_cluster[u] = best_target;
          clusters[best_target].push_back(u);
        }
        clusters[ci].clear();
        cluster_dead[ci] = true;
      }
    }

    std::vector<std::vector<Id>> compacted;
    std::vector<Id> compacted_groups;
    compacted.reserve(clusters.size());
    compacted_groups.reserve(clusters.size());
    for (std::size_t ci = 0; ci < clusters.size(); ++ci) {
      if (!clusters[ci].empty()) {
        std::sort(clusters[ci].begin(), clusters[ci].end());
        compacted.push_back(std::move(clusters[ci]));
        compacted_groups.push_back(cluster_group_id[ci]);
      }
    }
    clusters = std::move(compacted);
    cluster_group_id = std::move(compacted_groups);
    node_to_cluster.clear();
    for (std::size_t ci = 0; ci < clusters.size(); ++ci) {
      for (Id bid : clusters[ci]) {
        node_to_cluster[bid] = ci;
      }
    }
  }

  // Count cross-cluster incident edges per block in O(E).
  std::unordered_map<Id, std::size_t> cross_deg;
  cross_deg.reserve(movable_ids.size());
  for (Id bid : movable_ids) {
    const std::size_t ci = node_to_cluster.at(bid);
    std::size_t cd = 0;
    if (const auto ait = adj.find(bid); ait != adj.end()) {
      for (const IncEdge& ie : ait->second) {
        const auto pit = node_to_cluster.find(ie.peer);
        if (pit != node_to_cluster.end() && pit->second != ci) {
          ++cd;
        }
      }
    }
    if (cd > 0) {
      cross_deg[bid] = cd;
    }
  }

  std::unordered_map<Id, Rect> candidate_rects;
  candidate_rects.reserve(blocks.size());
  for (const auto& kv : blocks) {
    candidate_rects.emplace(kv.first, SanitizeRect(kv.second.rect));
  }
  std::unordered_map<Id, Block> candidate_blocks = blocks;
  std::unordered_map<Id, int> chosen_qts;

  // Helper to re-project pins on all busbars displaced or adjacent to displaced
  // blocks without growing busbar bodies after any VPSC / fixed-obstacle move.
  auto reproject_affected_busbars =
      [&](const std::vector<Id>& moved_ids,
          const std::unordered_map<Id, std::vector<IncEdge>>& use_adj) {
        if (moved_ids.empty()) {
          return;
        }
        std::vector<Id> affected_buses;
        affected_buses.reserve(moved_ids.size());
        for (Id bid : moved_ids) {
          if (is_busbar(bid)) {
            affected_buses.push_back(bid);
          }
          if (const auto ait = use_adj.find(bid); ait != use_adj.end()) {
            for (const IncEdge& ie : ait->second) {
              if (is_busbar(ie.peer)) {
                affected_buses.push_back(ie.peer);
              }
            }
          }
        }
        if (affected_buses.empty()) {
          return;
        }
        std::sort(affected_buses.begin(), affected_buses.end());
        affected_buses.erase(
            std::unique(affected_buses.begin(), affected_buses.end()),
            affected_buses.end());
        for (Id bid : affected_buses) {
          const BlockLayoutHint h = get_hint(bid);
          const int orig_qt = ((h.quarter_turns % 4) + 4) % 4;
          const int qt = chosen_qts.count(bid) ? chosen_qts.at(bid) : orig_qt;
          Rect br = candidate_rects.at(bid);
          std::vector<Pin> updated_pins;
          SolveBusbarResizingAndPins(bid, qt, blocks, hints, use_adj,
                                     candidate_rects, candidate_blocks, cfg,
                                     &br, &updated_pins,
                                     /*allow_expand_override=*/false);
          candidate_rects[bid] = br;
          candidate_blocks[bid].pins = std::move(updated_pins);
        }
      };

  // L3 Intra-Region Fine Layout (bottom-up per cluster so L2 sees exact boxes).
  const std::size_t K = clusters.size();
  std::vector<Rect> cluster_local_bbox(K);
  const double sub_gap = std::max(40.0, 2.0 * obs_buf + 20.0);
  LayoutConfig local_cfg = cfg;
  local_cfg.sld_exact_grid_max_buses =
      std::max(cfg.sld_exact_grid_max_buses, kMaxClusterBuses);

  for (std::size_t ci = 0; ci < K; ++ci) {
    const std::vector<Id>& c_nodes = clusters[ci];
    std::unordered_set<Id> c_set(c_nodes.begin(), c_nodes.end());
    std::unordered_set<Id> c_buses;
    std::unordered_map<Id, std::vector<IncEdge>> local_adj;
    local_adj.reserve(c_nodes.size());

    for (Id bid : c_nodes) {
      if (is_busbar(bid)) {
        c_buses.insert(bid);
      }
      if (const auto ait = adj.find(bid); ait != adj.end()) {
        std::vector<IncEdge>& out_edges = local_adj[bid];
        for (const IncEdge& ie : ait->second) {
          if (c_set.count(ie.peer)) {
            out_edges.push_back(ie);
          }
        }
      }
    }

    // Intra-cluster connected components.
    std::unordered_set<Id> vis;
    vis.reserve(c_nodes.size());
    double cur_x = 0.0;
    for (Id seed : c_nodes) {
      if (!vis.insert(seed).second) {
        continue;
      }
      std::vector<Id> sub_comp;
      std::queue<Id> q;
      q.push(seed);
      while (!q.empty()) {
        const Id u = q.front();
        q.pop();
        sub_comp.push_back(u);
        if (const auto ait = local_adj.find(u); ait != local_adj.end()) {
          for (const IncEdge& ie : ait->second) {
            if (vis.insert(ie.peer).second) {
              q.push(ie.peer);
            }
          }
        }
      }
      std::sort(sub_comp.begin(), sub_comp.end());

      bool has_sub_bus = false;
      for (Id bid : sub_comp) {
        if (c_buses.count(bid)) {
          has_sub_bus = true;
          break;
        }
      }

      Rect sub_bbox{};
      bool laid_out = false;
      if (has_sub_bus) {
        laid_out = LayoutSingleComponent(
            sub_comp, c_buses, blocks, hints, local_adj, local_cfg, cur_x, 0.0,
            &candidate_rects, &candidate_blocks, &chosen_qts, &sub_bbox);
      }
      if (!laid_out) {
        const std::size_t cols = std::max<std::size_t>(
            1, static_cast<std::size_t>(std::ceil(
                   std::sqrt(static_cast<double>(sub_comp.size())))));
        const double cell_gap = std::max(32.0, 2.0 * obs_buf + 16.0);
        double sx = cur_x;
        double sy = 0.0;
        double row_h = 0.0;
        std::vector<std::pair<Id, Rect>> sub_placed;
        sub_placed.reserve(sub_comp.size());
        for (std::size_t idx = 0; idx < sub_comp.size(); ++idx) {
          const Id bid = sub_comp[idx];
          const Rect& rr = candidate_rects.at(bid);
          const double w = std::max(1.0, rr.r - rr.l);
          const double ht = std::max(1.0, rr.b - rr.t);
          if (idx > 0 && (idx % cols) == 0) {
            sx = cur_x;
            sy = SnapCoord(sy + row_h + cell_gap, grid);
            row_h = 0.0;
          }
          const Rect placed_r{sx, sy, sx + w, sy + ht};
          candidate_rects[bid] = placed_r;
          sub_placed.emplace_back(bid, placed_r);
          sx = SnapCoord(sx + w + cell_gap, grid);
          row_h = std::max(row_h, ht);
        }
        electrical_detail::RemoveOverlapsVpsc2D(&sub_placed, hints, cfg,
                                                /*preserve_unmoved_axes=*/false);
        sub_bbox = sub_placed.front().second;
        for (const auto& kv : sub_placed) {
          candidate_rects[kv.first] = kv.second;
          sub_bbox.l = std::min(sub_bbox.l, kv.second.l);
          sub_bbox.t = std::min(sub_bbox.t, kv.second.t);
          sub_bbox.r = std::max(sub_bbox.r, kv.second.r);
          sub_bbox.b = std::max(sub_bbox.b, kv.second.b);
        }
        if (has_sub_bus) {
          reproject_affected_busbars(sub_comp, local_adj);
        }
      }

      const double dx = SnapCoord(cur_x - sub_bbox.l, grid);
      const double dy = SnapCoord(0.0 - sub_bbox.t, grid);
      for (Id bid : sub_comp) {
        Rect& r = candidate_rects[bid];
        r.l += dx;
        r.r += dx;
        r.t += dy;
        r.b += dy;
      }
      cur_x = SnapCoord(cur_x + (sub_bbox.r - sub_bbox.l) + sub_gap, grid);
    }

    // Reserve busbar span for cross-cluster tie lines before measuring cluster
    // bbox, and do one quick cluster-local VPSC check if any busbar grew.
    bool busbar_expanded = false;
    for (Id bid : c_buses) {
      if (!cross_deg.count(bid)) {
        continue;
      }
      const BlockLayoutHint h = get_hint(bid);
      if (!h.allow_busbar_resize || !h.allow_busbar_pin_slide) {
        continue;
      }
      const int orig_qt = ((h.quarter_turns % 4) + 4) % 4;
      const int qt = chosen_qts.count(bid) ? chosen_qts.at(bid) : orig_qt;
      const bool vert = IsBusbarVerticalAtQt(blocks.at(bid), h, qt);
      Rect& r = candidate_rects[bid];
      const double cur_span = vert ? (r.b - r.t) : (r.r - r.l);
      const double min_span = std::max(24.0, FiniteOr(h.min_busbar_span, 56.0));
      const double pin_sp = std::max(
          8.0, std::max(FiniteOr(h.busbar_pin_spacing, 24.0),
                        FiniteOr(cfg.sld_busbar_pin_spacing, 24.0)));
      const double req_span = std::max(
          min_span, static_cast<double>(degree_of(bid) + 1) * pin_sp);
      if (req_span > cur_span + 1.0) {
        const double cx = 0.5 * (r.l + r.r);
        const double cy = 0.5 * (r.t + r.b);
        const double half_thick = 0.5 * (vert ? (r.r - r.l) : (r.b - r.t));
        const double half_span = 0.5 * req_span;
        if (vert) {
          r = {cx - half_thick, cy - half_span, cx + half_thick, cy + half_span};
        } else {
          r = {cx - half_span, cy - half_thick, cx + half_span, cy + half_thick};
        }
        busbar_expanded = true;
      }
    }
    if (busbar_expanded && c_nodes.size() > 1) {
      std::vector<std::pair<Id, Rect>> c_placed;
      c_placed.reserve(c_nodes.size());
      for (Id bid : c_nodes) {
        c_placed.emplace_back(bid, candidate_rects.at(bid));
      }
      electrical_detail::RemoveOverlapsVpsc2D(&c_placed, hints, cfg,
                                              /*preserve_unmoved_axes=*/false);
      std::vector<Id> moved_in_cluster;
      for (const auto& kv : c_placed) {
        const Rect& prev = candidate_rects.at(kv.first);
        if (std::abs(kv.second.l - prev.l) > 1e-6 ||
            std::abs(kv.second.t - prev.t) > 1e-6 ||
            std::abs(kv.second.r - prev.r) > 1e-6 ||
            std::abs(kv.second.b - prev.b) > 1e-6) {
          moved_in_cluster.push_back(kv.first);
        }
        candidate_rects[kv.first] = kv.second;
      }
      reproject_affected_busbars(moved_in_cluster, local_adj);
    }

    Rect cb{std::numeric_limits<double>::max(),
            std::numeric_limits<double>::max(),
            std::numeric_limits<double>::lowest(),
            std::numeric_limits<double>::lowest()};
    for (Id bid : c_nodes) {
      const Rect& r = candidate_rects.at(bid);
      const BlockLayoutHint h = get_hint(bid);
      const double lp = std::max(0.0, FiniteOr(h.label_left_pad, 0.0));
      const double rp = std::max(0.0, FiniteOr(h.label_right_pad, 0.0));
      const double tp = std::max(0.0, FiniteOr(h.label_top_pad, 0.0));
      const double bp = std::max(0.0, FiniteOr(h.label_bottom_pad, 0.0));
      cb.l = std::min(cb.l, r.l - lp);
      cb.t = std::min(cb.t, r.t - tp);
      cb.r = std::max(cb.r, r.r + rp);
      cb.b = std::max(cb.b, r.b + bp);
    }
    cluster_local_bbox[ci] = cb;
  }

  // L2 Macro Unfolding: build supernode graph and run Track B Sparse Pivot Stress.
  std::vector<Id> super_ids;
  super_ids.reserve(K);
  std::unordered_map<Id, Block> super_blocks;
  std::unordered_map<Id, BlockLayoutHint> super_hints;
  super_blocks.reserve(K);
  super_hints.reserve(K);

  const double region_pad = std::max(36.0, 2.0 * obs_buf + 20.0);
  for (std::size_t ci = 0; ci < K; ++ci) {
    const Id sid = static_cast<Id>(ci + 1);
    const Rect& cb = cluster_local_bbox[ci];
    const double cw = std::max(40.0, cb.r - cb.l) + region_pad;
    const double ch = std::max(40.0, cb.b - cb.t) + region_pad;
    super_ids.push_back(sid);
    super_blocks.emplace(
        sid, Block{sid,
                   {0.0, 0.0, cw, ch},
                   {{1, 0.0, 0.5, kLeft},
                    {2, 1.0, 0.5, kRight},
                    {3, 0.5, 0.0, kUp},
                    {4, 0.5, 1.0, kDown}}});
    BlockLayoutHint sh;
    sh.is_physical = true;
    sh.physical_domain = LayoutPhysicalDomain::kElectrical;
    sh.electrical_role = ElectricalRole::kAuto;
    sh.orientation_locked = true;
    super_hints.emplace(sid, sh);
  }

  std::vector<std::pair<std::size_t, std::size_t>> super_pairs;
  for (Id u : movable_ids) {
    const std::size_t cu = node_to_cluster.at(u);
    const auto ait = adj.find(u);
    if (ait == adj.end()) {
      continue;
    }
    for (const IncEdge& ie : ait->second) {
      const auto pit = node_to_cluster.find(ie.peer);
      if (pit == node_to_cluster.end()) {
        continue;
      }
      const std::size_t cv = pit->second;
      if (cu < cv) {
        super_pairs.emplace_back(cu, cv);
      }
    }
  }
  std::sort(super_pairs.begin(), super_pairs.end());
  super_pairs.erase(std::unique(super_pairs.begin(), super_pairs.end()),
                    super_pairs.end());

  std::unordered_map<Id, Conn> super_conns;
  std::unordered_map<Id, EdgeLayoutHint> super_edge_hints;
  std::vector<EquipotentialNet> super_nets;
  super_conns.reserve(super_pairs.size());
  super_edge_hints.reserve(super_pairs.size());
  super_nets.reserve(super_pairs.size());

  for (std::size_t ei = 0; ei < super_pairs.size(); ++ei) {
    const Id scid = static_cast<Id>(ei + 1);
    const Id sa = static_cast<Id>(super_pairs[ei].first + 1);
    const Id sb = static_cast<Id>(super_pairs[ei].second + 1);
    super_conns.emplace(scid, Conn{scid, sa, 2, sb, 1});
    super_edge_hints.emplace(
        scid,
        EdgeLayoutHint{0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1});
    EquipotentialNet net;
    net.domain = LayoutPhysicalDomain::kElectrical;
    net.conn_ids.push_back(scid);
    net.terminals.push_back({sa, 2});
    net.terminals.push_back({sb, 1});
    super_nets.push_back(std::move(net));
  }

  LayoutConfig super_cfg = cfg;
  super_cfg.auto_rotate_physical_components = false;
  super_cfg.component_gap = std::max(FiniteOr(cfg.component_gap, 48.0), 64.0);
  std::vector<std::pair<Id, Rect>> super_placed;
  electrical_detail::PlaceSparsePivotStressTrackB(
      super_ids, super_blocks, super_conns, super_hints, super_edge_hints,
      super_nets, super_cfg, locked_rects, orig_bbox, has_orig_bbox,
      &super_placed);

  // Translate each cluster cleanly into its supernode box.
  for (const auto& kv : super_placed) {
    const std::size_t ci = static_cast<std::size_t>(kv.first - 1);
    if (ci >= K) {
      continue;
    }
    const Rect& sbox = kv.second;
    const Rect& lbox = cluster_local_bbox[ci];
    const double dx = SnapCoord(
        0.5 * (sbox.l + sbox.r) - 0.5 * (lbox.l + lbox.r), grid);
    const double dy = SnapCoord(
        0.5 * (sbox.t + sbox.b) - 0.5 * (lbox.t + lbox.b), grid);
    if (!std::isfinite(dx) || !std::isfinite(dy)) {
      continue;
    }
    for (Id bid : clusters[ci]) {
      Rect& r = candidate_rects[bid];
      r.l += dx;
      r.r += dx;
      r.t += dy;
      r.b += dy;
    }
  }

  // Re-project pins on cross-cluster busbars using global peer positions
  // without expanding into neighboring regions.
  std::vector<Id> cross_buses;
  for (Id bid : busbar_set) {
    if (cross_deg.count(bid)) {
      cross_buses.push_back(bid);
    }
  }
  std::sort(cross_buses.begin(), cross_buses.end());
  reproject_affected_busbars(cross_buses, adj);

  std::vector<std::pair<Id, Rect>> placed;
  placed.reserve(movable_ids.size());
  for (Id bid : movable_ids) {
    placed.emplace_back(bid, candidate_rects.at(bid));
  }

  // Global O(N) overlap guard via SpatialGridIndex (using padded guard boxes
  // covering obs_buf + label_*_pad); only invoke global VPSC if needed.
  const double half_guard_pad = 0.5 * std::max(1.0, obs_buf);
  auto make_guard_box = [&](Id bid, const Rect& r) -> Rect {
    const BlockLayoutHint h = get_hint(bid);
    const double lp = std::max(0.0, FiniteOr(h.label_left_pad, 0.0));
    const double rp = std::max(0.0, FiniteOr(h.label_right_pad, 0.0));
    const double tp = std::max(0.0, FiniteOr(h.label_top_pad, 0.0));
    const double bp = std::max(0.0, FiniteOr(h.label_bottom_pad, 0.0));
    return {r.l - lp - half_guard_pad, r.t - tp - half_guard_pad,
            r.r + rp + half_guard_pad, r.b + bp + half_guard_pad};
  };

  std::unordered_map<Id, Rect> guard_boxes;
  guard_boxes.reserve(placed.size());
  SpatialGridIndex check_idx(256.0);
  for (const auto& kv : placed) {
    const Rect gb = make_guard_box(kv.first, kv.second);
    guard_boxes.emplace(kv.first, gb);
    check_idx.Insert(kv.first, gb, /*allow_overflow=*/true);
  }
  bool any_global_overlap = false;
  for (const auto& kv : placed) {
    const Rect& ga = guard_boxes.at(kv.first);
    for (Id peer : check_idx.Query(ga)) {
      if (peer <= kv.first) {
        continue;
      }
      const Rect& gb = guard_boxes.at(peer);
      if (ga.r > gb.l + 1e-6 && ga.l < gb.r - 1e-6 &&
          ga.b > gb.t + 1e-6 && ga.t < gb.b - 1e-6) {
        any_global_overlap = true;
        break;
      }
    }
    if (any_global_overlap) {
      break;
    }
  }
  if (any_global_overlap) {
    std::unordered_map<Id, Rect> pre_vpsc_rects;
    pre_vpsc_rects.reserve(placed.size());
    for (const auto& kv : placed) {
      pre_vpsc_rects.emplace(kv.first, kv.second);
    }
    electrical_detail::RemoveOverlapsVpsc2D(&placed, hints, cfg,
                                            /*preserve_unmoved_axes=*/false);
    std::vector<Id> moved_global = cross_buses;
    for (const auto& kv : placed) {
      const Rect& prev = pre_vpsc_rects.at(kv.first);
      if (std::abs(kv.second.l - prev.l) > 1e-6 ||
          std::abs(kv.second.t - prev.t) > 1e-6 ||
          std::abs(kv.second.r - prev.r) > 1e-6 ||
          std::abs(kv.second.b - prev.b) > 1e-6) {
        moved_global.push_back(kv.first);
      }
      candidate_rects[kv.first] = kv.second;
    }
    reproject_affected_busbars(moved_global, adj);
  }

  if (has_orig_bbox && locked_rects.empty() && !placed.empty()) {
    Rect new_bbox = placed.front().second;
    for (const auto& kv : placed) {
      new_bbox.l = std::min(new_bbox.l, kv.second.l);
      new_bbox.t = std::min(new_bbox.t, kv.second.t);
      new_bbox.r = std::max(new_bbox.r, kv.second.r);
      new_bbox.b = std::max(new_bbox.b, kv.second.b);
    }
    const double dx = SnapCoord(
        0.5 * (orig_bbox.l + orig_bbox.r) - 0.5 * (new_bbox.l + new_bbox.r),
        grid);
    const double dy = SnapCoord(
        0.5 * (orig_bbox.t + orig_bbox.b) - 0.5 * (new_bbox.t + new_bbox.b),
        grid);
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
    bool hits_locked = false;
    for (const auto& kv : placed) {
      const Rect padded = kv.second.Pad(obs_buf);
      for (const Rect& lr : locked_rects) {
        const Rect lp = lr.Pad(obs_buf);
        if (padded.r > lp.l + 1e-6 && padded.l < lp.r - 1e-6 &&
            padded.b > lp.t + 1e-6 && padded.t < lp.b - 1e-6) {
          hits_locked = true;
          break;
        }
      }
      if (hits_locked) {
        break;
      }
    }
    if (hits_locked) {
      std::unordered_map<Id, Rect> pre_lock_rects;
      pre_lock_rects.reserve(placed.size());
      for (const auto& kv : placed) {
        pre_lock_rects.emplace(kv.first, kv.second);
      }
      (void)ResolvePartialLayoutAgainstFixedObstacles(&placed, nullptr,
                                                      locked_rects, cfg);
      std::vector<Id> moved_by_lock;
      for (const auto& kv : placed) {
        const Rect& prev = pre_lock_rects.at(kv.first);
        if (std::abs(kv.second.l - prev.l) > 1e-6 ||
            std::abs(kv.second.t - prev.t) > 1e-6 ||
            std::abs(kv.second.r - prev.r) > 1e-6 ||
            std::abs(kv.second.b - prev.b) > 1e-6) {
          moved_by_lock.push_back(kv.first);
        }
        candidate_rects[kv.first] = kv.second;
      }
      reproject_affected_busbars(moved_by_lock, adj);
    }
  }

  for (Id bid : movable_ids) {
    const BlockLayoutHint h = get_hint(bid);
    const int orig_qt = ((h.quarter_turns % 4) + 4) % 4;
    const auto qit = chosen_qts.find(bid);
    const int new_qt = (qit != chosen_qts.end()) ? qit->second : orig_qt;
    const bool is_bus = (busbar_set.count(bid) != 0);
    if (new_qt != orig_qt) {
      result_out->block_quarter_turns.emplace_back(bid, new_qt);
    }
    if (is_bus || new_qt != orig_qt) {
      result_out->block_updated_pins.emplace_back(
          bid, candidate_blocks.at(bid).pins);
    }
  }

  *placed_blocks_out = std::move(placed);
  *final_rects_out = std::move(candidate_rects);
  *working_blocks_out = std::move(candidate_blocks);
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
  if (busbar_set.empty()) {
    return false;
  }

  const bool use_mode3 =
      (busbar_set.size() > cfg.sld_exact_grid_max_buses) ||
      (movable_ids.size() > kTrackCExactGridMaxNodes);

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

  if (use_mode3) {
    return LayoutProvincialGridMode3(
        movable_ids, busbar_set, blocks, conns, hints, edge_hints, adj, cfg,
        locked_rects, orig_bbox, has_orig_bbox, placed_blocks_out,
        final_rects_out, working_blocks_out, result_out);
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
  const double grid = (cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap))
                          ? cfg.grid_snap
                          : 5.0;
  const double comp_gap = std::max(64.0, FiniteOr(cfg.component_gap, 64.0));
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
      const double dx = SnapCoord(cursor_x - c_bbox.l, grid);
      const double dy = SnapCoord(cursor_y - c_bbox.t, grid);
      for (Id bid : comp) {
        Rect& r = candidate_rects[bid];
        r.l += dx;
        r.r += dx;
        r.t += dy;
        r.b += dy;
      }
      const double cw = c_bbox.r - c_bbox.l;
      const double ch = c_bbox.b - c_bbox.t;
      cursor_x = SnapCoord(cursor_x + cw + comp_gap, grid);
      row_max_h = std::max(row_max_h, ch);
      if (cursor_x > wrap_w) {
        cursor_x = 0.0;
        cursor_y = SnapCoord(cursor_y + row_max_h + comp_gap, grid);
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
      const double dx = SnapCoord(cursor_x - orig_c.l, grid);
      const double dy = SnapCoord(cursor_y - orig_c.t, grid);
      for (Id bid : comp) {
        Rect& r = candidate_rects[bid];
        r.l += dx;
        r.r += dx;
        r.t += dy;
        r.b += dy;
      }
      const double cw = orig_c.r - orig_c.l;
      const double ch = orig_c.b - orig_c.t;
      cursor_x = SnapCoord(cursor_x + cw + comp_gap, grid);
      row_max_h = std::max(row_max_h, ch);
      if (cursor_x > wrap_w) {
        cursor_x = 0.0;
        cursor_y = SnapCoord(cursor_y + row_max_h + comp_gap, grid);
        row_max_h = 0.0;
      }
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
        grid);
    const double dy = SnapCoord(
        0.5 * (orig_bbox.t + orig_bbox.b) - 0.5 * (new_bbox.t + new_bbox.b),
        grid);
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
