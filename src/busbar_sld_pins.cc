// Stage C3 busbar orientation, dynamic span resizing, and 1D pin slot
// distribution with local-aligned anchor preservation for straight drop-ins.
// See docs/guide/10_busbar_sld_layout.md

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <utility>
#include <vector>

#include "busbar_sld_internal.h"
#include "electrical_layout_internal.h"
#include "electrical_placement_solvers.h"

namespace localroute {
namespace sld_detail {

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
      (*pos)[i] = clean_lo +
                  avail * static_cast<double>(i) / static_cast<double>(n - 1);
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
  const std::uint8_t bit =
      static_cast<std::uint8_t>(1u << ((h.is_flipped ? 4 : 0) + norm_cand));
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
      prefer_vertical ? 1 : 0, prefer_vertical ? 3 : 2, prefer_vertical ? 0 : 1,
      prefer_vertical ? 2 : 3};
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

void ApplyBlockOrientation(Id bid, int target_qt,
                           const std::unordered_map<Id, Block>& orig_blocks,
                           const std::unordered_map<Id, BlockLayoutHint>& hints,
                           const LayoutConfig& cfg,
                           std::unordered_map<Id, Block>* working_blocks,
                           std::unordered_map<Id, int>* chosen_qts) {
  const auto bit = orig_blocks.find(bid);
  if (bit == orig_blocks.end()) return;
  const auto hit = hints.find(bid);
  const BlockLayoutHint h =
      (hit != hints.end()) ? hit->second : BlockLayoutHint{};
  const int orig_qt = NormalizeQuarterTurns(h.quarter_turns);
  const int norm_qt = ResolveAllowedQuarterTurn(h, target_qt, cfg);
  (*chosen_qts)[bid] = norm_qt;
  (*working_blocks)[bid].pins = electrical_detail::ApplyPhysicalPose(
      bit->second.pins, h.is_flipped, orig_qt, h.is_flipped, norm_qt);
}

std::pair<double, double> OrientedDims(
    Id bid, int target_qt, const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg) {
  const Rect r = SanitizeRect(orig_blocks.at(bid).rect);
  const double rw = r.r - r.l;
  const double rh = r.b - r.t;
  const auto hit = hints.find(bid);
  const BlockLayoutHint h =
      (hit != hints.end()) ? hit->second : BlockLayoutHint{};
  const int orig_qt = NormalizeQuarterTurns(h.quarter_turns);
  const int norm_qt = ResolveAllowedQuarterTurn(h, target_qt, cfg);
  const bool swap_wh = (((norm_qt ^ orig_qt) & 1) != 0);
  return swap_wh ? std::make_pair(rh, rw) : std::make_pair(rw, rh);
}

// Stage C3: computes dynamic busbar length and distributes pins along both
// faces while preserving local-aligned anchors for straight orthogonal drops.
void SolveBusbarResizingAndPins(
    Id bus_id, int target_qt, const std::unordered_map<Id, Block>& orig_blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, std::vector<IncidentEdge>>& adj,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, Block>& working_blocks,
    const LayoutConfig& cfg, Rect* bus_rect_inout,
    std::vector<Pin>* bus_pins_out, bool allow_expand_override,
    bool clamp_unaligned_face) {
  const auto bit = orig_blocks.find(bus_id);
  if (bit == orig_blocks.end()) return;
  const Block& orig_blk = bit->second;
  const auto hit = hints.find(bus_id);
  const BlockLayoutHint h =
      (hit != hints.end()) ? hit->second : BlockLayoutHint{};
  const int orig_qt = NormalizeQuarterTurns(h.quarter_turns);
  const int norm_qt = ResolveAllowedQuarterTurn(h, target_qt, cfg);
  const bool vert = IsBusbarVerticalAtQt(orig_blk, h, norm_qt);
  const bool horz = !vert;

  const Rect orig_r = SanitizeRect(orig_blk.rect);
  const double thickness =
      std::clamp(std::min(orig_r.r - orig_r.l, orig_r.b - orig_r.t), 4.0, 24.0);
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
      keep_span =
          std::max(1.0, horz ? (cur_r.r - cur_r.l) : (cur_r.b - cur_r.t));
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

  const double spacing =
      std::max(8.0, std::max(FiniteOr(h.busbar_pin_spacing, 24.0),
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
    const bool perp_face =
        horz ? ((pdir & (kUp | kDown)) != 0) : ((pdir & (kLeft | kRight)) != 0);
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
    const int pa = (a.phase < 0) ? std::numeric_limits<int>::max() : a.phase;
    const int pb = (b.phase < 0) ? std::numeric_limits<int>::max() : b.phase;
    if (pa != pb) return pa < pb;
    if (a.peer_block != b.peer_block) return a.peer_block < b.peer_block;
    return a.pin_id < b.pin_id;
  };

  double span_min = (horz ? b_cx : b_cy) - 0.5 * min_span;
  double span_max = (horz ? b_cx : b_cy) + 0.5 * min_span;

  if (!can_resize) {
    const double fixed_span =
        h.allow_busbar_resize
            ? std::max(1.0, horz ? (cur_r.r - cur_r.l) : (cur_r.b - cur_r.t))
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
      // Local-aligned anchor preservation: keep pins already aligned with peer
      // blocks fixed at t_ideal when valid, and pack non-aligned flex pins into
      // the remaining inter-anchor gaps to avoid unnecessary jogs.
      if (!anchors.empty() && !flex.empty()) {
        bool anchors_valid = true;
        for (std::size_t m = 0; m < anchors.size(); ++m) {
          const double t = (*slots)[anchors[m]].t_ideal;
          if (t < inner_lo - 1e-6 || t > inner_hi + 1e-6) {
            anchors_valid = false;
            break;
          }
          if (m > 0 && t - (*slots)[anchors[m - 1]].t_ideal < spacing - 1e-6) {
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
              caps[g] = static_cast<std::size_t>(std::floor(
                            std::max(0.0, hi - lo + 1e-6) / spacing)) +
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
    *bus_rect_inout = {b_cx - 0.5 * thickness, span_min, b_cx + 0.5 * thickness,
                       span_max};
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

}  // namespace sld_detail
}  // namespace localroute
