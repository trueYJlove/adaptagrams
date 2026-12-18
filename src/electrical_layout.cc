// Top-level electrical layout pipeline (Track C -> Track A -> Track B) and
// ComputeAutoLayout 3-way dispatch across layered, electrical, and hybrid.
// See docs/guide/09_electrical_and_hybrid_layout.md

#include "localroute/electrical_layout.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "busbar_sld_layout.h"
#include "electrical_layout_internal.h"
#include "layout_common_internal.h"

namespace localroute {
namespace {

std::vector<Pin> ApplyPhysicalPose(const std::vector<Pin>& pins,
                                   bool orig_flipped, int orig_qt,
                                   bool target_flipped, int target_qt) {
  const int norm_orig = NormalizeQuarterTurns(orig_qt);
  const int norm_target = NormalizeQuarterTurns(target_qt);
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
    const std::unordered_map<Id, Id>& area_parent_map) {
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

  if (movable_ids.size() > cfg.max_total_nodes_budget) {
    result.skipped_due_to_budget = true;
    result.elapsed_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t_start)
                            .count();
    return result;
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
    // Placement track priority: Track C (busbar SLD) > Track A (compact power
    // electronics ladder) > Track B (general chain contraction +
    // PivotMDS/VPSC).
    used_track_a = electrical_detail::TryPlaceLadderTrackA(
        movable_ids, blocks, conns, hints, edge_hints, nets, cfg, locked_rects,
        orig_bbox, has_orig_bbox, &placed_blocks);
    if (!used_track_a) {
      electrical_detail::PlaceSparsePivotStressTrackB(
          movable_ids, blocks, conns, hints, edge_hints, nets, cfg,
          locked_rects, orig_bbox, has_orig_bbox, &placed_blocks);
    }
    for (const auto& kv : placed_blocks) {
      final_rects[kv.first] = kv.second;
    }
  }

  if (!used_track_c && !movable_ids.empty()) {
    working_blocks_storage = blocks;
    electrical_detail::ReassignHubPhysicalPorts(
        movable_ids, conns, hints, final_rects, &working_blocks_storage,
        &result);
    if (cfg.auto_rotate_physical_components) {
      electrical_detail::OptimizePhysicalOrientations(
          movable_ids, conns, hints, cfg, locked_rects, &working_blocks_storage,
          &final_rects, &placed_blocks, &result);
    }
    if (!used_track_a) {
      electrical_detail::AlignLocalPinCorridors(
          movable_ids, working_blocks_storage, conns, hints, nets, cfg,
          locked_rects, &final_rects, &placed_blocks);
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

  if (cfg.respect_areas && !result.block_rects.empty()) {
    constexpr double kAreaTitleHeight = 24.0;
    const double area_pad = std::max(4.0, cfg.area_padding);
    const int max_depth = std::clamp(cfg.max_area_nesting_depth, 1, 8);
    auto is_finite_rect = [](const Rect& r) -> bool {
      return std::isfinite(r.l) && std::isfinite(r.t) && std::isfinite(r.r) &&
             std::isfinite(r.b) && r.l <= r.r && r.t <= r.b;
    };
    auto expand_box = [](std::unordered_map<Id, Rect>* map, Id aid,
                         const Rect& box) {
      auto it = map->find(aid);
      if (it == map->end()) {
        map->emplace(aid, box);
      } else {
        it->second.l = std::min(it->second.l, box.l);
        it->second.t = std::min(it->second.t, box.t);
        it->second.r = std::max(it->second.r, box.r);
        it->second.b = std::max(it->second.b, box.b);
      }
    };

    std::unordered_map<Id, std::vector<Id>> area_direct_members;
    std::unordered_set<Id> active_areas;
    for (const auto& kv : result.block_rects) {
      const BlockLayoutHint h = get_hint(kv.first);
      if (h.area_id == 0 || !is_finite_rect(kv.second)) {
        continue;
      }
      area_direct_members[h.area_id].push_back(kv.first);
      active_areas.insert(h.area_id);
    }

    if (!active_areas.empty()) {
      std::vector<Id> seeds(active_areas.begin(), active_areas.end());
      std::unordered_map<Id, Id> effective_parent;
      std::unordered_map<Id, std::vector<Id>> area_children;
      for (Id aid : seeds) {
        Id cur = aid;
        std::unordered_set<Id> seen{cur};
        for (int hop = 1; hop < max_depth; ++hop) {
          const auto pit = area_parent_map.find(cur);
          if (pit == area_parent_map.end() || pit->second == 0 ||
              !seen.insert(pit->second).second) {
            break;
          }
          effective_parent[cur] = pit->second;
          active_areas.insert(pit->second);
          cur = pit->second;
        }
      }

      std::unordered_map<Id, int> depth_of;
      int max_seen_depth = 0;
      for (Id aid : active_areas) {
        int d = 0;
        Id cur = aid;
        for (auto pit = effective_parent.find(cur);
             pit != effective_parent.end(); pit = effective_parent.find(cur)) {
          cur = pit->second;
          ++d;
        }
        depth_of[aid] = d;
        max_seen_depth = std::max(max_seen_depth, d);
        if (const auto pit = effective_parent.find(aid);
            pit != effective_parent.end()) {
          area_children[pit->second].push_back(aid);
        }
      }

      std::unordered_map<Id, Rect> computed_areas;
      for (int d = max_seen_depth; d >= 0; --d) {
        for (Id aid : active_areas) {
          if (depth_of[aid] != d) {
            continue;
          }
          std::unordered_map<Id, Rect> inner_box;
          if (const auto mit = area_direct_members.find(aid);
              mit != area_direct_members.end()) {
            for (Id bid : mit->second) {
              const auto r_it = final_rects.find(bid);
              if (r_it == final_rects.end() || !is_finite_rect(r_it->second)) {
                continue;
              }
              const BlockLayoutHint bh = get_hint(bid);
              const Rect padded_blk{
                  r_it->second.l - std::max(0.0, bh.label_left_pad),
                  r_it->second.t - std::max(0.0, bh.label_top_pad),
                  r_it->second.r + std::max(0.0, bh.label_right_pad),
                  r_it->second.b + std::max(0.0, bh.label_bottom_pad)};
              expand_box(&inner_box, aid, padded_blk);
            }
          }
          if (const auto cit = area_children.find(aid);
              cit != area_children.end()) {
            for (Id cid : cit->second) {
              const auto c_it = computed_areas.find(cid);
              if (c_it != computed_areas.end()) {
                expand_box(&inner_box, aid, c_it->second);
              }
            }
          }
          if (const auto ib = inner_box.find(aid); ib != inner_box.end()) {
            computed_areas.emplace(
                aid, Rect{ib->second.l - area_pad,
                          ib->second.t - area_pad - kAreaTitleHeight,
                          ib->second.r + area_pad, ib->second.b + area_pad});
          }
        }
      }

      result.area_rects.reserve(computed_areas.size());
      for (const auto& akv : computed_areas) {
        result.area_rects.emplace_back(akv.first, akv.second);
      }
      std::sort(result.area_rects.begin(), result.area_rects.end(),
                [](const auto& a, const auto& b) { return a.first < b.first; });
    }
  }

  std::sort(result.layered_routes.begin(), result.layered_routes.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result.fallback_route_conns.assign(fallback_set.begin(), fallback_set.end());
  std::sort(result.fallback_route_conns.begin(),
            result.fallback_route_conns.end());
  result.layer_count = 1;
  if (cfg.enable_quality_gate) {
    layout_detail::GatePhysicalPlacement(blocks, conns, hints, *routing_blocks,
                                         final_rects, &result);
  }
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

  // 3-way dispatch by physical edge ratio r_phys: 0 -> pure-signal layered
  // layout (zero regression), 1 -> pure-physical electrical layout, and
  // (0, 1) -> hybrid dual-zone coordinator.
  const double r_phys =
      static_cast<double>(phys_edges) /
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

}  // namespace electrical_detail

}  // namespace localroute
