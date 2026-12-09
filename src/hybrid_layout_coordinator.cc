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

#include "geometry_utils.h"
#include "localroute/spatial_grid_index.h"

namespace localroute {
namespace {

double SanitizeNonNeg(double v, double fb = 0.0) {
  return std::isfinite(v) ? std::max(0.0, v) : fb;
}

double SanitizePos(double v, double fb) {
  return (std::isfinite(v) && v > 0.0) ? v : fb;
}

double SnapOutward(double v, double grid, bool negative_dir) {
  if (!std::isfinite(grid) || !(grid > 0.0) || !std::isfinite(v)) {
    return v;
  }
  return negative_dir ? (std::floor(v / grid + 1e-9) * grid)
                      : (std::ceil(v / grid - 1e-9) * grid);
}

double ComputeTerminalBuf(const SpatialGridIndex& index,
                          const std::unordered_map<Id, Rect>& rects,
                          const Conn& c, Point pin_pt, double base_buffer) {
  return ComputeTerminalBufGeneric(
      [&](Rect box, auto&& fn) {
        for (Id id : index.Query(box)) {
          if (!fn(id, rects.at(id))) {
            return false;
          }
        }
        return true;
      },
      c.src, c.dst, pin_pt, base_buffer);
}

bool ValidateAndSimplifyHybridRoute(
    const SpatialGridIndex& index, const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Rect>& rects, const Conn& c,
    double base_buffer, std::vector<Point>* points) {
  if (!points) {
    return false;
  }
  const auto sit = blocks.find(c.src);
  const auto dit = blocks.find(c.dst);
  const auto srit = rects.find(c.src);
  const auto drit = rects.find(c.dst);
  if (sit == blocks.end() || dit == blocks.end() || srit == rects.end() ||
      drit == rects.end()) {
    return false;
  }
  const Pin* sp = FindPinPtr(sit->second, c.sp);
  const Pin* dp = FindPinPtr(dit->second, c.dp);
  if (!sp || !dp) {
    return false;
  }
  const Rect& src_rect = srit->second;
  const Rect& dst_rect = drit->second;
  const Point a = PinPosition(src_rect, *sp);
  const Point b = PinPosition(dst_rect, *dp);
  const double obs_buf = std::max(0.0, base_buffer);
  const double src_buf = ComputeTerminalBuf(index, rects, c, a, obs_buf);
  const double dst_buf = ComputeTerminalBuf(index, rects, c, b, obs_buf);
  const Rect aa = src_rect.Pad(src_buf);
  const Rect bb = dst_rect.Pad(dst_buf);
  return ValidateAndSimplifyOrthoRoute(
      [&](Rect box, auto&& fn) {
        for (Id id : index.Query(box)) {
          if (!fn(id, rects.at(id))) {
            return false;
          }
        }
        return true;
      },
      c.src, c.dst, sp->dirs, dp->dirs, src_rect, dst_rect, a, b, src_buf,
      dst_buf, aa, bb, base_buffer, points);
}

Rect MakePaddedBox(const Rect& r, const BlockLayoutHint& h, double buf) {
  const double lp = SanitizeNonNeg(h.label_left_pad);
  const double rp = SanitizeNonNeg(h.label_right_pad);
  const double tp = SanitizeNonNeg(h.label_top_pad);
  const double bp = SanitizeNonNeg(h.label_bottom_pad);
  const double b = SanitizeNonNeg(buf);
  return {r.l - lp - b, r.t - tp - b, r.r + rp + b, r.b + bp + b};
}

Rect UnwrapPaddedRect(const Rect& padded, const BlockLayoutHint& h,
                      double buf) {
  const double lp = SanitizeNonNeg(h.label_left_pad);
  const double rp = SanitizeNonNeg(h.label_right_pad);
  const double tp = SanitizeNonNeg(h.label_top_pad);
  const double bp = SanitizeNonNeg(h.label_bottom_pad);
  const double b = SanitizeNonNeg(buf);
  return {padded.l + lp + b, padded.t + tp + b, padded.r - rp - b,
          padded.b - bp - b};
}

bool PaddedBoxesOverlap(const Rect& a, const Rect& b) {
  return a.l < b.r - 1e-6 && a.r > b.l + 1e-6 &&
         a.t < b.b - 1e-6 && a.b > b.t + 1e-6;
}

}  // namespace

LayoutResult ComputeHybridLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::unordered_map<Id, Id>& area_parent_map) {
  const auto t_start = std::chrono::steady_clock::now();
  LayoutResult result;
  result.primary_route_method = RouteMethod::kLayered;
  if (blocks.empty()) {
    return result;
  }

  auto get_hint = [&](Id bid) -> BlockLayoutHint {
    const auto it = hints.find(bid);
    return (it != hints.end()) ? it->second : BlockLayoutHint{};
  };
  auto get_edge_hint = [&](Id cid) -> EdgeLayoutHint {
    const auto it = edge_hints.find(cid);
    return (it != edge_hints.end()) ? it->second : EdgeLayoutHint{};
  };

  // 1. Partition blocks into physical subgraph G_phys and control subgraph
  // G_ctrl, and edges into E_phys, E_ctrl, and cross-domain E_cross.
  std::unordered_set<Id> phys_block_set;
  std::unordered_set<Id> ctrl_block_set;
  phys_block_set.reserve(blocks.size());
  ctrl_block_set.reserve(blocks.size());

  for (const auto& kv : blocks) {
    if (get_hint(kv.first).is_physical) {
      phys_block_set.insert(kv.first);
    }
  }
  for (const auto& kv : conns) {
    if (get_edge_hint(kv.first).is_physical) {
      if (blocks.count(kv.second.src)) {
        phys_block_set.insert(kv.second.src);
      }
      if (blocks.count(kv.second.dst)) {
        phys_block_set.insert(kv.second.dst);
      }
    }
  }
  for (const auto& kv : blocks) {
    if (!phys_block_set.count(kv.first)) {
      ctrl_block_set.insert(kv.first);
    }
  }

  if (ctrl_block_set.empty()) {
    LayoutResult res = ComputeElectricalLayout(blocks, conns, hints, cfg,
                                               edge_hints, area_parent_map);
    res.primary_route_method = RouteMethod::kElectrical;
    for (const auto& kv : res.layered_routes) {
      res.route_methods[kv.first] = get_edge_hint(kv.first).is_physical
                                        ? RouteMethod::kElectrical
                                        : RouteMethod::kLayered;
    }
    return res;
  }
  if (phys_block_set.empty()) {
    return ComputeLayeredLayout(blocks, conns, hints, cfg, edge_hints,
                                area_parent_map);
  }

  std::unordered_map<Id, Conn> phys_conns;
  std::unordered_map<Id, Conn> ctrl_conns;
  std::vector<Id> cross_conn_ids;
  for (const auto& kv : conns) {
    const Conn& c = kv.second;
    if (get_edge_hint(kv.first).is_physical) {
      if (phys_block_set.count(c.src) && phys_block_set.count(c.dst)) {
        phys_conns.emplace(kv.first, c);
      } else {
        cross_conn_ids.push_back(kv.first);
      }
    } else if (ctrl_block_set.count(c.src) && ctrl_block_set.count(c.dst)) {
      ctrl_conns.emplace(kv.first, c);
    } else {
      cross_conn_ids.push_back(kv.first);
    }
  }
  std::sort(cross_conn_ids.begin(), cross_conn_ids.end());

  // 2. Upper zone: arrange G_phys via ComputeElectricalLayout().
  std::unordered_map<Id, Block> phys_blocks;
  std::unordered_map<Id, BlockLayoutHint> phys_hints;
  std::unordered_map<Id, EdgeLayoutHint> phys_edge_hints;
  phys_blocks.reserve(phys_block_set.size());
  phys_hints.reserve(phys_block_set.size());
  for (Id id : phys_block_set) {
    phys_blocks.emplace(id, blocks.at(id));
    BlockLayoutHint h = get_hint(id);
    h.allow_auto_flip = false;
    phys_hints.emplace(id, h);
  }
  for (const auto& kv : phys_conns) {
    const auto ehit = edge_hints.find(kv.first);
    if (ehit != edge_hints.end()) {
      phys_edge_hints.emplace(kv.first, ehit->second);
    }
  }

  const double safe_grid_snap =
      (std::isfinite(cfg.grid_snap) && cfg.grid_snap > 0.0) ? cfg.grid_snap
                                                            : 0.0;
  const double obs_buf = SanitizeNonNeg(cfg.obstacle_buffer, 8.0);
  const double safe_corridor_end =
      SanitizeNonNeg(cfg.corridor_end_clearance, 14.0);
  const double safe_wire_step = SanitizePos(cfg.wire_channel_step, 12.0);
  const double safe_row_gap = SanitizePos(cfg.row_gap, 32.0);
  const double safe_comp_gap = SanitizePos(cfg.component_gap, 64.0);
  const double safe_area_pad = SanitizeNonNeg(cfg.area_padding, 24.0);

  // Pre-collect locked non-physical control blocks so upper physical layout
  // also steers clear of any locked control blocks sitting in the upper region.
  std::vector<Rect> locked_ctrl_padded;
  std::vector<Rect> locked_ctrl_raw;
  std::vector<Id> sorted_ctrl_ids(ctrl_block_set.begin(), ctrl_block_set.end());
  std::sort(sorted_ctrl_ids.begin(), sorted_ctrl_ids.end());
  for (Id cid : sorted_ctrl_ids) {
    const BlockLayoutHint h = get_hint(cid);
    if (h.locked) {
      const Rect& cr = blocks.at(cid).rect;
      if (FiniteRect(cr)) {
        locked_ctrl_raw.push_back(cr);
        const Rect cp = MakePaddedBox(cr, h, obs_buf);
        if (FiniteRect(cp)) {
          locked_ctrl_padded.push_back(cp);
        }
      }
    }
  }

  LayoutResult phys_res = ComputeElectricalLayout(
      phys_blocks, phys_conns, phys_hints, cfg, phys_edge_hints, {});
  if (phys_res.skipped_due_to_budget) {
    result.skipped_due_to_budget = true;
    result.elapsed_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t_start)
                            .count();
    return result;
  }

  std::unordered_map<Id, Block> working_blocks = blocks;
  for (const auto& pu : phys_res.block_updated_pins) {
    auto it = working_blocks.find(pu.first);
    if (it != working_blocks.end()) {
      it->second.pins = pu.second;
    }
  }

  std::unordered_map<Id, Rect> final_rects;
  final_rects.reserve(blocks.size());
  for (const auto& kv : blocks) {
    final_rects.emplace(kv.first, kv.second.rect);
  }
  for (const auto& kv : phys_res.block_rects) {
    final_rects[kv.first] = kv.second;
  }

  // Keep upper physical movable blocks clear of any locked control blocks.
  if (!locked_ctrl_padded.empty() && !phys_res.block_rects.empty()) {
    std::vector<std::pair<Id, Rect>> padded_phys;
    padded_phys.reserve(phys_res.block_rects.size());
    for (const auto& kv : phys_res.block_rects) {
      if (!get_hint(kv.first).locked) {
        padded_phys.emplace_back(
            kv.first, MakePaddedBox(kv.second, get_hint(kv.first), obs_buf));
      }
    }
    bool phys_hits_locked_ctrl = false;
    for (const auto& kv : padded_phys) {
      for (const Rect& lc : locked_ctrl_padded) {
        if (PaddedBoxesOverlap(kv.second, lc)) {
          phys_hits_locked_ctrl = true;
          break;
        }
      }
      if (phys_hits_locked_ctrl) {
        break;
      }
    }
    if (phys_hits_locked_ctrl && !padded_phys.empty()) {
      std::vector<Rect> phys_fixed = locked_ctrl_padded;
      std::vector<Id> sorted_phys_ids(phys_block_set.begin(),
                                      phys_block_set.end());
      std::sort(sorted_phys_ids.begin(), sorted_phys_ids.end());
      for (Id pid : sorted_phys_ids) {
        if (get_hint(pid).locked) {
          const Rect lpp =
              MakePaddedBox(final_rects.at(pid), get_hint(pid), obs_buf);
          if (FiniteRect(lpp)) {
            phys_fixed.push_back(lpp);
          }
        }
      }
      const bool phys_tier1 = ResolvePartialLayoutAgainstFixedObstacles(
          &padded_phys, &phys_res.layered_routes, phys_fixed, cfg);
      std::unordered_map<Id, Rect> updated_phys;
      updated_phys.reserve(padded_phys.size());
      for (const auto& kv : padded_phys) {
        const Rect unwrapped =
            UnwrapPaddedRect(kv.second, get_hint(kv.first), obs_buf);
        updated_phys[kv.first] = unwrapped;
        final_rects[kv.first] = unwrapped;
      }
      for (auto& kv : phys_res.block_rects) {
        const auto uit = updated_phys.find(kv.first);
        if (uit != updated_phys.end()) {
          kv.second = uit->second;
        }
      }
      if (!phys_tier1) {
        phys_res.layered_routes.clear();
        for (const auto& kv : phys_conns) {
          phys_res.fallback_route_conns.push_back(kv.first);
        }
      }
    }
  }

  std::vector<Rect> upper_padded_obstacles;
  upper_padded_obstacles.reserve(phys_block_set.size());
  Rect phys_padded_bbox{};
  bool has_phys_bbox = false;
  bool has_phys_busbar = false;
  for (Id pid : phys_block_set) {
    const BlockLayoutHint ph = get_hint(pid);
    if (ph.is_busbar || ph.electrical_role == ElectricalRole::kBusbar) {
      has_phys_busbar = true;
    }
    const Rect pbox = MakePaddedBox(final_rects.at(pid), ph, obs_buf);
    if (!FiniteRect(pbox)) {
      continue;
    }
    upper_padded_obstacles.push_back(pbox);
    if (!has_phys_bbox) {
      phys_padded_bbox = pbox;
      has_phys_bbox = true;
    } else {
      phys_padded_bbox.l = std::min(phys_padded_bbox.l, pbox.l);
      phys_padded_bbox.t = std::min(phys_padded_bbox.t, pbox.t);
      phys_padded_bbox.r = std::max(phys_padded_bbox.r, pbox.r);
      phys_padded_bbox.b = std::max(phys_padded_bbox.b, pbox.b);
    }
  }
  const Point phys_center =
      has_phys_bbox
          ? Point{0.5 * (phys_padded_bbox.l + phys_padded_bbox.r),
                  0.5 * (phys_padded_bbox.t + phys_padded_bbox.b)}
          : Point{0.0, 0.0};

  // Compute physical-zone anchor X statistics for sense (phys -> ctrl) and
  // drive (ctrl -> phys) cross-domain edges.
  double sense_x_sum = 0.0;
  std::size_t sense_cnt = 0;
  double drive_x_sum = 0.0;
  std::size_t drive_cnt = 0;
  std::unordered_map<Id, std::size_t> ctrl_in_deg;
  std::unordered_map<Id, std::size_t> ctrl_out_to_ctrl;
  std::unordered_map<Id, std::vector<Id>> ctrl_out_to_phys;
  std::unordered_set<Id> sense_ctrl_nodes;
  std::unordered_set<Id> drive_ctrl_nodes;

  for (Id cid : cross_conn_ids) {
    const Conn& c = conns.at(cid);
    const bool src_phys = phys_block_set.count(c.src) > 0;
    const bool dst_phys = phys_block_set.count(c.dst) > 0;
    const bool src_ctrl = ctrl_block_set.count(c.src) > 0;
    const bool dst_ctrl = ctrl_block_set.count(c.dst) > 0;

    if (src_phys && dst_ctrl) {
      const auto wbit = working_blocks.find(c.src);
      const auto frit = final_rects.find(c.src);
      if (wbit != working_blocks.end() && frit != final_rects.end()) {
        if (const Pin* sp = FindPinPtr(wbit->second, c.sp)) {
          const Point pt = PinPosition(frit->second, *sp);
          if (std::isfinite(pt.x)) {
            sense_x_sum += pt.x;
            ++sense_cnt;
          }
        }
      }
      ++ctrl_in_deg[c.dst];
      sense_ctrl_nodes.insert(c.dst);
    } else if (src_ctrl && dst_phys) {
      const auto wbit = working_blocks.find(c.dst);
      const auto frit = final_rects.find(c.dst);
      if (wbit != working_blocks.end() && frit != final_rects.end()) {
        if (const Pin* dp = FindPinPtr(wbit->second, c.dp)) {
          const Point pt = PinPosition(frit->second, *dp);
          if (std::isfinite(pt.x)) {
            drive_x_sum += pt.x;
            ++drive_cnt;
          }
        }
      }
      ctrl_out_to_phys[c.src].push_back(cid);
      drive_ctrl_nodes.insert(c.src);
    }
  }
  std::unordered_map<Id, std::vector<Id>> ctrl_adj;
  for (const auto& kv : ctrl_conns) {
    ++ctrl_in_deg[kv.second.dst];
    ++ctrl_out_to_ctrl[kv.second.src];
    ctrl_adj[kv.second.src].push_back(kv.second.dst);
  }

  // Verify directed reachability from sense-entry control nodes to
  // drive-exit control nodes inside G_ctrl so independent open-loop Scope +
  // Excitation pairs do not mis-trigger closed-loop RTL mirroring.
  std::unordered_set<Id> loop_drive_nodes;
  if (!sense_ctrl_nodes.empty() && !drive_ctrl_nodes.empty()) {
    std::vector<Id> bfs_q;
    std::unordered_set<Id> visited;
    bfs_q.reserve(ctrl_block_set.size());
    visited.reserve(ctrl_block_set.size());
    for (Id s : sense_ctrl_nodes) {
      if (drive_ctrl_nodes.count(s)) {
        loop_drive_nodes.insert(s);
      }
      if (visited.insert(s).second) {
        bfs_q.push_back(s);
      }
    }
    for (std::size_t qh = 0; qh < bfs_q.size(); ++qh) {
      const auto ait = ctrl_adj.find(bfs_q[qh]);
      if (ait == ctrl_adj.end()) {
        continue;
      }
      for (Id nxt : ait->second) {
        if (drive_ctrl_nodes.count(nxt)) {
          loop_drive_nodes.insert(nxt);
        }
        if (visited.insert(nxt).second) {
          bfs_q.push_back(nxt);
        }
      }
    }
  }
  const bool has_closed_loop_path = !loop_drive_nodes.empty();

  // 3. Independent open-loop excitation docking + Closed-loop RTL adaptive switch.
  std::unordered_set<Id> docked_ctrl_set;
  std::vector<std::pair<Id, Rect>> docked_rects;
  std::vector<std::pair<Id, bool>> docked_flipped_states;
  std::vector<std::pair<Id, std::vector<Pin>>> docked_updated_pins;
  if (drive_cnt > 0) {
    struct DockCand {
      Id bid = 0;
      Id first_cid = 0;
      double anchor_x = 0.0;
      double anchor_y = 0.0;
    };
    std::vector<DockCand> cands;
    for (const auto& kv : ctrl_out_to_phys) {
      const Id bid = kv.first;
      const BlockLayoutHint h = get_hint(bid);
      if (h.locked || h.area_id != 0 || ctrl_in_deg[bid] != 0 ||
          ctrl_out_to_ctrl[bid] != 0 || sense_ctrl_nodes.count(bid) != 0 ||
          kv.second.empty()) {
        continue;
      }
      const Conn& c0 = conns.at(kv.second.front());
      const auto wbit = working_blocks.find(c0.dst);
      const auto frit = final_rects.find(c0.dst);
      if (wbit == working_blocks.end() || frit == final_rects.end()) {
        continue;
      }
      const Pin* dp = FindPinPtr(wbit->second, c0.dp);
      const Rect& dr = frit->second;
      const Point anchor =
          dp ? PinPosition(dr, *dp)
             : Point{0.5 * (dr.l + dr.r), 0.5 * (dr.t + dr.b)};
      if (FinitePt(anchor)) {
        cands.push_back({bid, kv.second.front(), anchor.x, anchor.y});
      }
    }
    std::sort(cands.begin(), cands.end(),
              [](const DockCand& a, const DockCand& b) {
                if (OrderedDoubleLess(a.anchor_x, b.anchor_x)) {
                  return true;
                }
                if (OrderedDoubleLess(b.anchor_x, a.anchor_x)) {
                  return false;
                }
                if (OrderedDoubleLess(a.anchor_y, b.anchor_y)) {
                  return true;
                }
                if (OrderedDoubleLess(b.anchor_y, a.anchor_y)) {
                  return false;
                }
                return a.bid < b.bid;
              });

    const double stub_dist =
        std::max({safe_corridor_end, obs_buf + 4.0,
                  safe_grid_snap > 0.0 ? safe_grid_snap : 5.0});
    const double dock_gap_x = std::max({2.0 * obs_buf + 12.0,
                                        stub_dist + obs_buf + 8.0, 28.0});
    const double dock_gap_y = std::max(safe_row_gap, 2.0 * obs_buf + 24.0);
    std::vector<Rect> existing_padded = upper_padded_obstacles;
    existing_padded.insert(existing_padded.end(), locked_ctrl_padded.begin(),
                           locked_ctrl_padded.end());

    auto fits_cleanly = [&](const Rect& cand_pad, const Rect& cand_raw) -> bool {
      if (!FiniteRect(cand_pad)) {
        return false;
      }
      for (const Rect& ex : existing_padded) {
        if (PaddedBoxesOverlap(cand_pad, ex)) {
          return false;
        }
      }
      const Rect route_avoid = cand_raw.Pad(obs_buf);
      for (const auto& rkv : phys_res.layered_routes) {
        const auto& rpts = rkv.second;
        for (std::size_t si = 1; si < rpts.size(); ++si) {
          if (Crosses(rpts[si - 1], rpts[si], route_avoid)) {
            return false;
          }
        }
      }
      return true;
    };

    for (const DockCand& dc : cands) {
      const BlockLayoutHint bh = get_hint(dc.bid);
      const Rect& orig = blocks.at(dc.bid).rect;
      const double raw_w = orig.r - orig.l;
      const double raw_h = orig.b - orig.t;
      const double w =
          std::max(5.0, (std::isfinite(raw_w) && raw_w > 0.0) ? raw_w : 40.0);
      const double ht =
          std::max(5.0, (std::isfinite(raw_h) && raw_h > 0.0) ? raw_h : 30.0);
      const Conn& c0 = conns.at(dc.first_cid);
      const auto wbit = working_blocks.find(c0.dst);
      const auto frit = final_rects.find(c0.dst);
      if (wbit == working_blocks.end() || frit == final_rects.end()) {
        continue;
      }
      const Pin* dp = FindPinPtr(wbit->second, c0.dp);
      const unsigned target_dir = dp ? PrimaryPinDir(dp->dirs) : kLeft;
      const Rect& dr = frit->second;
      const BlockLayoutHint dh = get_hint(c0.dst);

      const double lpad_b = SanitizeNonNeg(bh.label_left_pad);
      const double rpad_b = SanitizeNonNeg(bh.label_right_pad);
      const double tpad_b = SanitizeNonNeg(bh.label_top_pad);
      const double bpad_b = SanitizeNonNeg(bh.label_bottom_pad);
      const double lpad_d = SanitizeNonNeg(dh.label_left_pad);
      const double rpad_d = SanitizeNonNeg(dh.label_right_pad);
      const double tpad_d = SanitizeNonNeg(dh.label_top_pad);
      const double bpad_d = SanitizeNonNeg(dh.label_bottom_pad);
      const double dock_gap_local =
          std::max({2.0 * obs_buf + 12.0, stub_dist + obs_buf + 8.0, 28.0});
      const Pin* sp = FindPinPtr(blocks.at(dc.bid), c0.sp);
      const double src_pin_y_off =
          (sp && std::isfinite(sp->y)) ? (sp->y * ht) : (0.5 * ht);

      auto make_left = [&]() -> Rect {
        const double nl = SnapOutward(dr.l - lpad_d - dock_gap_x - rpad_b - w,
                                      safe_grid_snap, true);
        const double nt = dc.anchor_y - src_pin_y_off;
        return {nl, nt, nl + w, nt + ht};
      };
      auto make_below = [&]() -> Rect {
        const double nl = SnapVal(dc.anchor_x - 0.5 * w, safe_grid_snap);
        const double nt = SnapOutward(dr.b + bpad_d + dock_gap_local + tpad_b,
                                      safe_grid_snap, false);
        return {nl, nt, nl + w, nt + ht};
      };
      auto make_above = [&]() -> Rect {
        const double nl = SnapVal(dc.anchor_x - 0.5 * w, safe_grid_snap);
        const double nt = SnapOutward(
            dr.t - tpad_d - dock_gap_local - bpad_b - ht, safe_grid_snap, true);
        return {nl, nt, nl + w, nt + ht};
      };
      auto make_right = [&]() -> Rect {
        const double nl = SnapOutward(dr.r + rpad_d + dock_gap_x + lpad_b,
                                      safe_grid_snap, false);
        const double nt = dc.anchor_y - src_pin_y_off;
        return {nl, nt, nl + w, nt + ht};
      };

      std::vector<Rect> local_cands;
      local_cands.reserve(4);
      if (has_phys_busbar && has_phys_bbox) {
        const double dx_out = dc.anchor_x - phys_center.x;
        const double dy_out = dc.anchor_y - phys_center.y;
        const Rect horiz_c = (dx_out >= 0.0) ? make_right() : make_left();
        const Rect vert_c = (dy_out >= 0.0) ? make_below() : make_above();
        if (target_dir == kUp) {
          local_cands.push_back(make_above());
        } else if (target_dir == kDown) {
          local_cands.push_back(make_below());
        } else if (target_dir == kRight) {
          local_cands.push_back(make_right());
        } else {
          local_cands.push_back(make_left());
        }
        if (std::abs(dy_out) >= std::abs(dx_out)) {
          local_cands.push_back(vert_c);
          local_cands.push_back(horiz_c);
        } else {
          local_cands.push_back(horiz_c);
          local_cands.push_back(vert_c);
        }
        local_cands.push_back(make_below());
      } else {
        if (target_dir == kDown) {
          local_cands.push_back(make_below());
        } else if (target_dir == kUp) {
          local_cands.push_back(make_above());
        } else if (target_dir == kRight) {
          local_cands.push_back(make_right());
        } else {
          local_cands.push_back(make_left());
        }
        if (target_dir != kLeft) {
          local_cands.push_back(make_left());
        }
        if (target_dir != kDown) {
          local_cands.push_back(make_below());
        }
      }

      const bool avoid_busbar_interior =
          has_phys_busbar && has_phys_bbox && phys_block_set.size() >= 3 &&
          (phys_padded_bbox.r - phys_padded_bbox.l) > 80.0 &&
          (phys_padded_bbox.b - phys_padded_bbox.t) > 80.0;
      const Rect interior_guard =
          avoid_busbar_interior
              ? Rect{phys_padded_bbox.l + 24.0, phys_padded_bbox.t + 24.0,
                     phys_padded_bbox.r - 24.0, phys_padded_bbox.b - 24.0}
              : Rect{};

      bool picked_local = false;
      Rect chosen{};
      Rect chosen_pad{};
      for (const Rect& cand : local_cands) {
        if (avoid_busbar_interior) {
          const Point cc{0.5 * (cand.l + cand.r), 0.5 * (cand.t + cand.b)};
          if (cc.x > interior_guard.l && cc.x < interior_guard.r &&
              cc.y > interior_guard.t && cc.y < interior_guard.b) {
            continue;
          }
        }
        const Rect cpad = MakePaddedBox(cand, bh, obs_buf);
        if (fits_cleanly(cpad, cand)) {
          chosen = cand;
          chosen_pad = cpad;
          picked_local = true;
          break;
        }
      }
      if (!picked_local) {
        // Fallback: dock below upper_zone aligned horizontally near target
        // pin X, pushing outward right on conflict.
        double nl2 = SnapVal(dc.anchor_x - 0.5 * w, safe_grid_snap);
        const double base_bottom =
            has_phys_bbox ? phys_padded_bbox.b : 0.0;
        const double nt2 = SnapOutward(
            base_bottom + dock_gap_y + tpad_b + obs_buf, safe_grid_snap, false);
        Rect rect2{nl2, nt2, nl2 + w, nt2 + ht};
        Rect pad2 = MakePaddedBox(rect2, bh, obs_buf);
        for (int guard = 0; guard < 16 && !fits_cleanly(pad2, rect2); ++guard) {
          double push_pl = pad2.l;
          for (const Rect& ex : existing_padded) {
            if (PaddedBoxesOverlap(pad2, ex)) {
              push_pl = std::max(push_pl, ex.r + 2.0);
            }
          }
          nl2 = SnapOutward(push_pl + lpad_b + obs_buf, safe_grid_snap, false);
          rect2 = {nl2, nt2, nl2 + w, nt2 + ht};
          pad2 = MakePaddedBox(rect2, bh, obs_buf);
        }
        if (!fits_cleanly(pad2, rect2)) {
          continue;
        }
        chosen = rect2;
        chosen_pad = pad2;
      }

      docked_ctrl_set.insert(dc.bid);
      docked_rects.emplace_back(dc.bid, chosen);
      final_rects[dc.bid] = chosen;
      existing_padded.push_back(chosen_pad);

      if (bh.allow_auto_flip && !bh.locked && !bh.is_physical &&
          ((bh.quarter_turns % 4) == 0) && sp != nullptr) {
        const unsigned sd = PrimaryPinDir(sp->dirs);
        const bool placed_right = (chosen.l >= dr.r - 1.0);
        const bool placed_left = (chosen.r <= dr.l + 1.0);
        if ((placed_right && sd == kRight) || (placed_left && sd == kLeft)) {
          auto& wb_pins = working_blocks.at(dc.bid).pins;
          for (Pin& p : wb_pins) {
            p.x = 1.0 - p.x;
            unsigned new_dirs = p.dirs & ~(kLeft | kRight);
            if (p.dirs & kLeft) {
              new_dirs |= kRight;
            }
            if (p.dirs & kRight) {
              new_dirs |= kLeft;
            }
            p.dirs = new_dirs;
          }
          docked_flipped_states.emplace_back(dc.bid, !bh.is_flipped);
          docked_updated_pins.emplace_back(dc.bid, wb_pins);
        }
      }
    }
  }

  LayoutConfig ctrl_cfg = cfg;
  if (sense_cnt > 0 && drive_cnt > 0 && has_closed_loop_path) {
    double loop_drive_x_sum = 0.0;
    std::size_t loop_drive_cnt = 0;
    for (Id cid : cross_conn_ids) {
      const Conn& c = conns.at(cid);
      if (!ctrl_block_set.count(c.src) || !phys_block_set.count(c.dst) ||
          docked_ctrl_set.count(c.src) || !loop_drive_nodes.count(c.src)) {
        continue;
      }
      const auto wbit = working_blocks.find(c.dst);
      const auto frit = final_rects.find(c.dst);
      if (wbit != working_blocks.end() && frit != final_rects.end()) {
        if (const Pin* dp = FindPinPtr(wbit->second, c.dp)) {
          const Point pt = PinPosition(frit->second, *dp);
          if (std::isfinite(pt.x)) {
            loop_drive_x_sum += pt.x;
            ++loop_drive_cnt;
          }
        }
      }
    }
    const double eff_drive_sum =
        loop_drive_cnt > 0 ? loop_drive_x_sum : drive_x_sum;
    const std::size_t eff_drive_cnt =
        loop_drive_cnt > 0 ? loop_drive_cnt : drive_cnt;
    const double mean_sense = sense_x_sum / static_cast<double>(sense_cnt);
    const double mean_drive =
        eff_drive_sum / static_cast<double>(eff_drive_cnt);
    if (std::isfinite(mean_sense) && std::isfinite(mean_drive) &&
        mean_sense > mean_drive + 20.0) {
      ctrl_cfg.flow_right_to_left = true;
    }
  }

  // Compute upper zone padded bounding box including docked excitations and
  // outer physical routes (`upper_escape_bbox` keeps perimeter escapes outside
  // docked excitations and exterior physical wires).
  double upper_pad_b = has_phys_bbox ? phys_padded_bbox.b : 0.0;
  bool has_upper_b = has_phys_bbox;
  Rect upper_escape_bbox = phys_padded_bbox;
  bool has_upper_escape_bbox = has_phys_bbox;
  auto expand_escape_bbox = [&](const Rect& r) {
    if (!FiniteRect(r)) {
      return;
    }
    if (!has_upper_escape_bbox) {
      upper_escape_bbox = r;
      has_upper_escape_bbox = true;
    } else {
      upper_escape_bbox.l = std::min(upper_escape_bbox.l, r.l);
      upper_escape_bbox.t = std::min(upper_escape_bbox.t, r.t);
      upper_escape_bbox.r = std::max(upper_escape_bbox.r, r.r);
      upper_escape_bbox.b = std::max(upper_escape_bbox.b, r.b);
    }
  };
  for (const auto& rkv : phys_res.layered_routes) {
    for (const Point& pt : rkv.second) {
      if (FinitePt(pt)) {
        const double py = pt.y + obs_buf;
        upper_pad_b = has_upper_b ? std::max(upper_pad_b, py) : py;
        has_upper_b = true;
        expand_escape_bbox(
            {pt.x - obs_buf, pt.y - obs_buf, pt.x + obs_buf, pt.y + obs_buf});
      }
    }
  }
  for (const auto& kv : docked_rects) {
    const Rect pbox =
        MakePaddedBox(kv.second, get_hint(kv.first), obs_buf);
    if (FiniteRect(pbox)) {
      upper_pad_b = has_upper_b ? std::max(upper_pad_b, pbox.b) : pbox.b;
      has_upper_b = true;
      expand_escape_bbox(pbox);
    }
  }

  // 4. Lower zone: arrange remaining control subgraph G_ctrl via V3 engine.
  std::unordered_map<Id, Block> rem_ctrl_blocks;
  std::unordered_map<Id, BlockLayoutHint> rem_ctrl_hints;
  std::unordered_map<Id, Conn> rem_ctrl_conns;
  std::unordered_map<Id, EdgeLayoutHint> rem_ctrl_edge_hints;
  std::unordered_map<Id, Id> rem_ctrl_areas;

  std::unordered_set<Id> rem_ctrl_set;
  std::unordered_set<Id> collected_areas;
  for (Id cid : ctrl_block_set) {
    if (!docked_ctrl_set.count(cid)) {
      rem_ctrl_set.insert(cid);
      rem_ctrl_blocks.emplace(cid, blocks.at(cid));
      const BlockLayoutHint ch = get_hint(cid);
      rem_ctrl_hints.emplace(cid, ch);
      Id cur_a = ch.area_id;
      std::unordered_set<Id> seen_a;
      while (cur_a != 0 && seen_a.insert(cur_a).second &&
             collected_areas.insert(cur_a).second) {
        const auto ait = area_parent_map.find(cur_a);
        if (ait == area_parent_map.end() || ait->second == 0 ||
            ait->second == cur_a) {
          break;
        }
        rem_ctrl_areas.emplace(cur_a, ait->second);
        cur_a = ait->second;
      }
    }
  }
  for (const auto& kv : ctrl_conns) {
    if (rem_ctrl_set.count(kv.second.src) &&
        rem_ctrl_set.count(kv.second.dst)) {
      rem_ctrl_conns.emplace(kv.first, kv.second);
      const auto ehit = edge_hints.find(kv.first);
      if (ehit != edge_hints.end()) {
        rem_ctrl_edge_hints.emplace(kv.first, ehit->second);
      }
    }
  }

  LayoutResult ctrl_res;
  std::vector<std::pair<Id, Rect>> shifted_ctrl_rects;
  std::vector<std::pair<Id, std::vector<Point>>> shifted_ctrl_routes;
  std::vector<std::pair<Id, Rect>> shifted_ctrl_areas;
  double corridor_lo_y = upper_pad_b;
  double corridor_hi_y = upper_pad_b;

  if (!rem_ctrl_blocks.empty()) {
    const double stub_dist =
        std::max({safe_corridor_end, obs_buf + 4.0,
                  safe_grid_snap > 0.0 ? safe_grid_snap : 5.0});
    const double track_step = std::max(8.0, safe_wire_step);
    const double track_pitch =
        (safe_grid_snap > 0.0)
            ? (std::ceil(track_step / safe_grid_snap - 1e-9) * safe_grid_snap)
            : track_step;

    // Partition remaining control subgraph into weakly connected components.
    std::vector<Id> rem_ids;
    rem_ids.reserve(rem_ctrl_blocks.size());
    for (const auto& kv : rem_ctrl_blocks) {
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

    bool eligible_multi_comp =
        (ctrl_comps.size() >= 2 && rem_ctrl_areas.empty());
    if (eligible_multi_comp) {
      for (Id bid : rem_ids) {
        const BlockLayoutHint ch = get_hint(bid);
        if (ch.locked || ch.area_id != 0) {
          eligible_multi_comp = false;
          break;
        }
      }
    }

    if (eligible_multi_comp) {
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

      std::vector<CompPlacementInfo> comp_infos;
      comp_infos.reserve(ctrl_comps.size());

      for (const std::vector<Id>& comp : ctrl_comps) {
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

        for (Id cid : cross_conn_ids) {
          const Conn& c = conns.at(cid);
          const bool s_phys = phys_block_set.count(c.src) > 0;
          const bool d_phys = phys_block_set.count(c.dst) > 0;
          const bool s_in = comp_set.count(c.src) > 0;
          const bool d_in = comp_set.count(c.dst) > 0;
          if (!((s_phys && d_in) || (s_in && d_phys))) {
            continue;
          }
          const Id phys_id = s_phys ? c.src : c.dst;
          const Id phys_pin_id = s_phys ? c.sp : c.dp;
          const auto wbit = working_blocks.find(phys_id);
          const auto frit = final_rects.find(phys_id);
          if (wbit == working_blocks.end() || frit == final_rects.end()) {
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

        LayoutConfig comp_cfg = ctrl_cfg;
        comp_cfg.enable_quality_gate = false;
        comp_cfg.flow_right_to_left = false;
        if (comp_anchor_cnt > 0) {
          ci.has_anchor = true;
          ci.mean_anchor_x =
              comp_anchor_x / static_cast<double>(comp_anchor_cnt);
          ci.mean_anchor_y =
              comp_anchor_y / static_cast<double>(comp_anchor_cnt);
          ci.min_anchor_x = comp_min_ax;
          ci.max_anchor_x = comp_max_ax;
          ci.all_phys_left = all_left;
          ci.all_phys_right = all_right;
          if (comp_sense_cnt > 0 && comp_drive_cnt > 0) {
            const double msx =
                comp_sense_x / static_cast<double>(comp_sense_cnt);
            const double msy =
                comp_sense_y / static_cast<double>(comp_sense_cnt);
            const double mdx =
                comp_drive_x / static_cast<double>(comp_drive_cnt);
            const double mdy =
                comp_drive_y / static_cast<double>(comp_drive_cnt);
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
          sub_blocks.emplace(bid, rem_ctrl_blocks.at(bid));
          sub_hints.emplace(bid, rem_ctrl_hints.at(bid));
        }
        for (const auto& kv : rem_ctrl_conns) {
          if (comp_set.count(kv.second.src) && comp_set.count(kv.second.dst)) {
            sub_conns.emplace(kv.first, kv.second);
            const auto ehit = rem_ctrl_edge_hints.find(kv.first);
            if (ehit != rem_ctrl_edge_hints.end()) {
              sub_edge_hints.emplace(kv.first, ehit->second);
            }
          }
        }

        LayoutResult sub_res = ComputeLayeredLayout(
            sub_blocks, sub_conns, sub_hints, comp_cfg, sub_edge_hints, {});
        if (sub_res.skipped_due_to_budget) {
          result.skipped_due_to_budget = true;
          result.elapsed_ms = std::chrono::duration<double, std::milli>(
                                  std::chrono::steady_clock::now() - t_start)
                                  .count();
          return result;
        }

        ctrl_res.layer_count =
            std::max(ctrl_res.layer_count, sub_res.layer_count);
        ctrl_res.feedback_edges_reversed += sub_res.feedback_edges_reversed;
        ctrl_res.crossings_before += sub_res.crossings_before;
        ctrl_res.crossings_after += sub_res.crossings_after;
        ctrl_res.dummy_node_count += sub_res.dummy_node_count;
        ctrl_res.global_bus_net_count += sub_res.global_bus_net_count;
        ctrl_res.block_flipped_states.insert(
            ctrl_res.block_flipped_states.end(),
            sub_res.block_flipped_states.begin(),
            sub_res.block_flipped_states.end());
        ctrl_res.block_quarter_turns.insert(
            ctrl_res.block_quarter_turns.end(),
            sub_res.block_quarter_turns.begin(),
            sub_res.block_quarter_turns.end());
        ctrl_res.block_updated_pins.insert(ctrl_res.block_updated_pins.end(),
                                           sub_res.block_updated_pins.begin(),
                                           sub_res.block_updated_pins.end());
        ctrl_res.fallback_route_conns.insert(
            ctrl_res.fallback_route_conns.end(),
            sub_res.fallback_route_conns.begin(),
            sub_res.fallback_route_conns.end());

        for (const auto& pu : sub_res.block_updated_pins) {
          auto it = working_blocks.find(pu.first);
          if (it != working_blocks.end()) {
            it->second.pins = pu.second;
          }
        }

        if (!sub_res.skipped_by_quality_gate && !sub_res.block_rects.empty()) {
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
          const Rect pbox = MakePaddedBox(kv.second, get_hint(kv.first), obs_buf);
          if (FiniteRect(pbox)) {
            ci.pad_l = std::min(ci.pad_l, pbox.l);
            ci.pad_t = std::min(ci.pad_t, pbox.t);
            ci.pad_r = std::max(ci.pad_r, pbox.r);
            ci.pad_b = std::max(ci.pad_b, pbox.b);
          }
        }

        double lcx_sum = 0.0;
        std::size_t lcx_cnt = 0;
        for (Id cid : cross_conn_ids) {
          const Conn& c = conns.at(cid);
          const bool s_phys = phys_block_set.count(c.src) > 0;
          const bool d_phys = phys_block_set.count(c.dst) > 0;
          const bool s_in = comp_set.count(c.src) > 0;
          const bool d_in = comp_set.count(c.dst) > 0;
          if (!((s_phys && d_in) || (s_in && d_phys))) {
            continue;
          }
          const Id cid_blk = s_in ? c.src : c.dst;
          const Id cid_pin = s_in ? c.sp : c.dp;
          const auto wbit = working_blocks.find(cid_blk);
          const auto rit = ci.rect_map.find(cid_blk);
          if (wbit != working_blocks.end() && rit != ci.rect_map.end()) {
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
        comp_infos.push_back(std::move(ci));
      }

      // Split into row0 (primary lower tier) and row1 (outer-wrapping tier for
      // high/interior physical anchors like circuit breakers in a busbar ring).
      std::vector<std::size_t> row0_idxs;
      std::vector<std::size_t> row1_idxs;
      for (std::size_t i = 0; i < comp_infos.size(); ++i) {
        const auto& ci = comp_infos[i];
        bool push_row1 = false;
        if (ci.has_anchor && ci.mean_anchor_y < upper_pad_b - 80.0) {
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

      const double comp_gap_x = std::max(safe_comp_gap, 48.0);
      auto pack_row_horiz = [&](std::vector<std::size_t>* row_vec,
                                bool is_row1, double row0_mid_x,
                                bool has_row0_mid,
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
            const double req_l = SnapOutward(prev_pad_r + comp_gap_x,
                                             safe_grid_snap, false);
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
      for (Id cid : cross_conn_ids) {
        const Conn& c = conns.at(cid);
        const bool s_phys = phys_block_set.count(c.src) > 0;
        const bool d_phys = phys_block_set.count(c.dst) > 0;
        const bool s_r0 = row0_node_set.count(c.src) > 0;
        const bool d_r0 = row0_node_set.count(c.dst) > 0;
        if (!((s_phys && d_r0) || (s_r0 && d_phys))) {
          continue;
        }
        const auto s_wb = working_blocks.find(c.src);
        const auto d_wb = working_blocks.find(c.dst);
        if (s_wb == working_blocks.end() || d_wb == working_blocks.end()) {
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
          const auto fit = final_rects.find(bid);
          if (fit == final_rects.end()) {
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

      std::size_t peak_tracks = post_shift_intervals.empty() ? 0 : 1;
      if (post_shift_intervals.size() > 1) {
        std::sort(post_shift_intervals.begin(), post_shift_intervals.end(),
                  [](const auto& a, const auto& b) {
                    if (OrderedDoubleLess(a.first, b.first)) {
                      return true;
                    }
                    if (OrderedDoubleLess(b.first, a.first)) {
                      return false;
                    }
                    return OrderedDoubleLess(a.second, b.second);
                  });
        std::vector<double> prelim_ends;
        for (const auto& iv : post_shift_intervals) {
          bool placed = false;
          for (double& te : prelim_ends) {
            if (te + track_step <= iv.first) {
              te = iv.second;
              placed = true;
              break;
            }
          }
          if (!placed) {
            prelim_ends.push_back(iv.second);
          }
        }
        peak_tracks = std::max<std::size_t>(peak_tracks, prelim_ends.size());
      }

      const double corridor_h = std::max(
          {safe_row_gap,
           2.0 * stub_dist + 2.0 * obs_buf +
               static_cast<double>(peak_tracks + 1) * track_pitch,
           48.0});
      const double row0_top =
          SnapOutward(upper_pad_b + corridor_h, safe_grid_snap, false);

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
          double dy =
              SnapOutward(row1_top - comp.pad_t, safe_grid_snap, false);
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
          shifted_ctrl_rects.emplace_back(kv.first, sr);
          final_rects[kv.first] = sr;
        }
        for (const auto& rkv : comp.local_routes) {
          std::vector<Point> pts = rkv.second;
          for (Point& pt : pts) {
            pt.x += dx;
            pt.y += dy;
          }
          shifted_ctrl_routes.emplace_back(rkv.first, std::move(pts));
        }
      }
    } else {
      ctrl_res = ComputeLayeredLayout(rem_ctrl_blocks, rem_ctrl_conns,
                                      rem_ctrl_hints, ctrl_cfg,
                                      rem_ctrl_edge_hints, rem_ctrl_areas);
      if (ctrl_res.skipped_due_to_budget) {
        result.skipped_due_to_budget = true;
        result.elapsed_ms = std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - t_start)
                                .count();
        return result;
      }

      for (const auto& pu : ctrl_res.block_updated_pins) {
        auto it = working_blocks.find(pu.first);
        if (it != working_blocks.end()) {
          it->second.pins = pu.second;
        }
      }

      std::unordered_map<Id, Rect> local_ctrl_rects;
      for (const auto& kv : rem_ctrl_blocks) {
        local_ctrl_rects.emplace(kv.first, kv.second.rect);
      }
      if (!ctrl_res.skipped_by_quality_gate) {
        for (const auto& kv : ctrl_res.block_rects) {
          local_ctrl_rects[kv.first] = kv.second;
        }
      } else {
        for (const auto& kv : rem_ctrl_blocks) {
          if (!get_hint(kv.first).locked) {
            shifted_ctrl_rects.emplace_back(kv.first, kv.second.rect);
          }
        }
      }
      if (!ctrl_res.skipped_by_quality_gate) {
        shifted_ctrl_rects = ctrl_res.block_rects;
        shifted_ctrl_routes = ctrl_res.layered_routes;
        shifted_ctrl_areas = ctrl_res.area_rects;
      }

      // Compute cross-domain anchor alignment deltas between phys anchors and
      // their connected remaining control pins using safe .find() lookups.
      double phys_anchor_x_sum = 0.0;
      double ctrl_anchor_x_sum = 0.0;
      std::size_t cross_pair_cnt = 0;

      for (Id cid : cross_conn_ids) {
        const Conn& c = conns.at(cid);
        const bool s_phys = phys_block_set.count(c.src) > 0;
        const bool d_phys = phys_block_set.count(c.dst) > 0;
        const bool s_rem = rem_ctrl_set.count(c.src) > 0;
        const bool d_rem = rem_ctrl_set.count(c.dst) > 0;
        const auto s_wb = working_blocks.find(c.src);
        const auto d_wb = working_blocks.find(c.dst);
        if (s_wb == working_blocks.end() || d_wb == working_blocks.end()) {
          continue;
        }
        if (s_phys && d_rem) {
          const auto p_it = final_rects.find(c.src);
          const auto c_it = local_ctrl_rects.find(c.dst);
          const Pin* sp = FindPinPtr(s_wb->second, c.sp);
          const Pin* dp = FindPinPtr(d_wb->second, c.dp);
          if (sp && dp && p_it != final_rects.end() &&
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
          const auto p_it = final_rects.find(c.dst);
          const auto c_it = local_ctrl_rects.find(c.src);
          const Pin* sp = FindPinPtr(s_wb->second, c.sp);
          const Pin* dp = FindPinPtr(d_wb->second, c.dp);
          if (sp && dp && p_it != final_rects.end() &&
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
      for (const auto& kv : shifted_ctrl_rects) {
        const Rect pbox = MakePaddedBox(kv.second, get_hint(kv.first), obs_buf);
        if (FiniteRect(pbox)) {
          ctrl_pad_t = std::min(ctrl_pad_t, pbox.t);
          has_ctrl_movable = true;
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
        for (Id cid : cross_conn_ids) {
          const Conn& c = conns.at(cid);
          const bool s_phys = phys_block_set.count(c.src) > 0;
          const bool d_phys = phys_block_set.count(c.dst) > 0;
          const bool s_rem = rem_ctrl_set.count(c.src) > 0;
          const bool d_rem = rem_ctrl_set.count(c.dst) > 0;
          if (!((s_phys && d_rem) || (s_rem && d_phys))) {
            continue;
          }
          const auto s_wb = working_blocks.find(c.src);
          const auto d_wb = working_blocks.find(c.dst);
          if (s_wb == working_blocks.end() || d_wb == working_blocks.end()) {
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
            const auto fit = final_rects.find(c.src);
            if (fit == final_rects.end()) {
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
            const auto fit = final_rects.find(c.dst);
            if (fit == final_rects.end()) {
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

        std::size_t peak_tracks = post_shift_intervals.empty() ? 0 : 1;
        if (post_shift_intervals.size() > 1) {
          std::sort(post_shift_intervals.begin(), post_shift_intervals.end(),
                    [](const auto& a, const auto& b) {
                      if (OrderedDoubleLess(a.first, b.first)) {
                        return true;
                      }
                      if (OrderedDoubleLess(b.first, a.first)) {
                        return false;
                      }
                      return OrderedDoubleLess(a.second, b.second);
                    });
          std::vector<double> prelim_ends;
          for (const auto& iv : post_shift_intervals) {
            bool placed = false;
            for (double& te : prelim_ends) {
              if (te + track_step <= iv.first) {
                te = iv.second;
                placed = true;
                break;
              }
            }
            if (!placed) {
              prelim_ends.push_back(iv.second);
            }
          }
          peak_tracks = std::max<std::size_t>(peak_tracks, prelim_ends.size());
        }

        const double corridor_h = std::max(
            {safe_row_gap,
             2.0 * stub_dist + 2.0 * obs_buf +
                 static_cast<double>(peak_tracks + 1) * track_pitch,
             48.0});

        const double target_ctrl_top = upper_pad_b + corridor_h;
        double shift_y =
            SnapOutward(target_ctrl_top - ctrl_pad_t, safe_grid_snap, false);
        if (!std::isfinite(shift_y)) {
          shift_y = 0.0;
        }

        for (auto& kv : shifted_ctrl_rects) {
          kv.second.l += shift_x;
          kv.second.r += shift_x;
          kv.second.t += shift_y;
          kv.second.b += shift_y;
          final_rects[kv.first] = kv.second;
        }
        for (auto& akv : shifted_ctrl_areas) {
          akv.second.l += shift_x;
          akv.second.r += shift_x;
          akv.second.t += shift_y;
          akv.second.b += shift_y;
        }
        for (auto& rkv : shifted_ctrl_routes) {
          for (Point& pt : rkv.second) {
            pt.x += shift_x;
            pt.y += shift_y;
          }
        }
      }
    }

    // Guard shifted control rects against padded locked control, physical, and
    // docked obstacles using unified MakePaddedBox padding on both sides.
    std::vector<Rect> fixed_obs_padded = locked_ctrl_padded;
    fixed_obs_padded.insert(fixed_obs_padded.end(),
                            upper_padded_obstacles.begin(),
                            upper_padded_obstacles.end());
    for (const auto& kv : docked_rects) {
      const Rect dp = MakePaddedBox(kv.second, get_hint(kv.first), obs_buf);
      if (FiniteRect(dp)) {
        fixed_obs_padded.push_back(dp);
      }
    }
    if (!shifted_ctrl_rects.empty() && !fixed_obs_padded.empty()) {
      bool any_hit = false;
      for (const auto& kv : shifted_ctrl_rects) {
        const Rect pb = MakePaddedBox(kv.second, get_hint(kv.first), obs_buf);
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
      if (any_hit) {
        std::vector<std::pair<Id, Rect>> padded_ctrl;
        padded_ctrl.reserve(shifted_ctrl_rects.size());
        for (const auto& kv : shifted_ctrl_rects) {
          padded_ctrl.emplace_back(
              kv.first, MakePaddedBox(kv.second, get_hint(kv.first), obs_buf));
        }
        const Rect prev_first_pad = padded_ctrl.front().second;
        const bool ctrl_tier1 = ResolvePartialLayoutAgainstFixedObstacles(
            &padded_ctrl, &shifted_ctrl_routes, fixed_obs_padded, cfg);
        std::unordered_map<Id, Rect> updated_ctrl;
        updated_ctrl.reserve(padded_ctrl.size());
        for (const auto& kv : padded_ctrl) {
          const Rect unwrapped =
              UnwrapPaddedRect(kv.second, get_hint(kv.first), obs_buf);
          updated_ctrl[kv.first] = unwrapped;
          final_rects[kv.first] = unwrapped;
        }
        for (auto& kv : shifted_ctrl_rects) {
          const auto uit = updated_ctrl.find(kv.first);
          if (uit != updated_ctrl.end()) {
            kv.second = uit->second;
          }
        }
        if (ctrl_tier1) {
          const double fix_dx = padded_ctrl.front().second.l - prev_first_pad.l;
          const double fix_dy = padded_ctrl.front().second.t - prev_first_pad.t;
          for (auto& akv : shifted_ctrl_areas) {
            akv.second.l += fix_dx;
            akv.second.r += fix_dx;
            akv.second.t += fix_dy;
            akv.second.b += fix_dy;
          }
        } else {
          shifted_ctrl_routes.clear();
          // Recompute lower area bounds bottom-up after Tier-2 per-block move.
          std::unordered_map<Id, Rect> area_bbox;
          for (Id cid : rem_ctrl_set) {
            const Id aid = get_hint(cid).area_id;
            if (aid == 0) {
              continue;
            }
            const auto frit = final_rects.find(cid);
            if (frit == final_rects.end() || !FiniteRect(frit->second)) {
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
          for (auto& akv : shifted_ctrl_areas) {
            const auto abit = area_bbox.find(akv.first);
            if (abit != area_bbox.end()) {
              akv.second = abit->second.Pad(safe_area_pad);
            }
          }
        }
      }
    }

    // Derive final corridor bounds after all lower shifts & obstacle resolution.
    double final_ctrl_pad_t = std::numeric_limits<double>::max();
    bool has_final_ctrl = false;
    for (const auto& kv : shifted_ctrl_rects) {
      const Rect pbox = MakePaddedBox(kv.second, get_hint(kv.first), obs_buf);
      if (FiniteRect(pbox)) {
        final_ctrl_pad_t = std::min(final_ctrl_pad_t, pbox.t);
        has_final_ctrl = true;
      }
    }
    if (has_final_ctrl) {
      corridor_lo_y = upper_pad_b + stub_dist;
      corridor_hi_y = final_ctrl_pad_t - stub_dist;
    }
  }

  // 5. Re-verify upper + lower routes and route cross-domain corridor edges
  // against the full unified final_rects obstacle set.
  SpatialGridIndex grid_index(256.0);
  for (const auto& kv : final_rects) {
    grid_index.Insert(kv.first, kv.second);
  }

  std::unordered_set<Id> fallback_set;
  for (Id fcid : phys_res.fallback_route_conns) {
    fallback_set.insert(fcid);
  }
  for (Id fcid : ctrl_res.fallback_route_conns) {
    fallback_set.insert(fcid);
  }

  std::vector<std::pair<Id, std::vector<Point>>> accepted_routes;
  accepted_routes.reserve(conns.size());

  for (auto& rkv : phys_res.layered_routes) {
    const auto cit = conns.find(rkv.first);
    if (cit == conns.end()) {
      continue;
    }
    if (ValidateAndSimplifyHybridRoute(grid_index, working_blocks, final_rects,
                                       cit->second, obs_buf, &rkv.second)) {
      result.route_methods[rkv.first] = RouteMethod::kElectrical;
      accepted_routes.push_back(std::move(rkv));
    } else {
      fallback_set.insert(rkv.first);
    }
  }

  std::unordered_set<Id> ctrl_routed_ids;
  for (auto& rkv : shifted_ctrl_routes) {
    const auto cit = conns.find(rkv.first);
    if (cit == conns.end()) {
      continue;
    }
    if (ValidateAndSimplifyHybridRoute(grid_index, working_blocks, final_rects,
                                       cit->second, obs_buf, &rkv.second)) {
      ctrl_routed_ids.insert(rkv.first);
      result.route_methods[rkv.first] = RouteMethod::kLayered;
      accepted_routes.push_back(std::move(rkv));
    } else {
      fallback_set.insert(rkv.first);
    }
  }
  for (const auto& kv : rem_ctrl_conns) {
    if (!ctrl_routed_ids.count(kv.first)) {
      fallback_set.insert(kv.first);
    }
  }
  for (const auto& kv : ctrl_conns) {
    if (!rem_ctrl_conns.count(kv.first) && !ctrl_routed_ids.count(kv.first)) {
      fallback_set.insert(kv.first);
    }
  }

  // Cross-domain corridor routing (greedy X-interval track allocation, no
  // clamping on track overflow, pairwise collinear overlap guard).
  {
    const double stub_dist =
        std::max({safe_corridor_end, obs_buf + 4.0,
                  safe_grid_snap > 0.0 ? safe_grid_snap : 5.0});
    const double track_step = std::max(8.0, safe_wire_step);
    const double track_pitch =
        (safe_grid_snap > 0.0)
            ? (std::ceil(track_step / safe_grid_snap - 1e-9) * safe_grid_snap)
            : track_step;

    struct CrossItem {
      Id cid = 0;
      double lo_x = 0.0;
      double hi_x = 0.0;
      double manhattan_len = 0.0;
      bool is_docked = false;
    };
    std::vector<CrossItem> cross_items;
    cross_items.reserve(cross_conn_ids.size());
    for (Id cid : cross_conn_ids) {
      const auto cit = conns.find(cid);
      if (cit == conns.end()) {
        fallback_set.insert(cid);
        continue;
      }
      const Conn& c = cit->second;
      const auto swb = working_blocks.find(c.src);
      const auto dwb = working_blocks.find(c.dst);
      const auto sfr = final_rects.find(c.src);
      const auto dfr = final_rects.find(c.dst);
      if (swb == working_blocks.end() || dwb == working_blocks.end() ||
          sfr == final_rects.end() || dfr == final_rects.end()) {
        fallback_set.insert(cid);
        continue;
      }
      const Pin* sp = FindPinPtr(swb->second, c.sp);
      const Pin* dp = FindPinPtr(dwb->second, c.dp);
      if (!sp || !dp) {
        fallback_set.insert(cid);
        continue;
      }
      const Point a = PinPosition(sfr->second, *sp);
      const Point b = PinPosition(dfr->second, *dp);
      const Point a_exit = StepFromPin(a, PrimaryPinDir(sp->dirs), stub_dist);
      const Point b_exit = StepFromPin(b, PrimaryPinDir(dp->dirs), stub_dist);
      if (!FinitePt(a_exit) || !FinitePt(b_exit)) {
        fallback_set.insert(cid);
        continue;
      }
      const bool docked =
          (docked_ctrl_set.count(c.src) > 0 || docked_ctrl_set.count(c.dst) > 0);
      const double mlen =
          std::abs(a_exit.x - b_exit.x) + std::abs(a_exit.y - b_exit.y);
      cross_items.push_back({cid, std::min(a_exit.x, b_exit.x),
                             std::max(a_exit.x, b_exit.x), mlen, docked});
    }
    const bool order_by_len = (cross_items.size() <= 16);
    std::sort(cross_items.begin(), cross_items.end(),
              [order_by_len](const CrossItem& a, const CrossItem& b) {
                if (a.is_docked != b.is_docked) {
                  return a.is_docked;
                }
                if (order_by_len) {
                  if (OrderedDoubleLess(a.manhattan_len, b.manhattan_len)) {
                    return true;
                  }
                  if (OrderedDoubleLess(b.manhattan_len, a.manhattan_len)) {
                    return false;
                  }
                }
                if (OrderedDoubleLess(a.lo_x, b.lo_x)) {
                  return true;
                }
                if (OrderedDoubleLess(b.lo_x, a.lo_x)) {
                  return false;
                }
                if (OrderedDoubleLess(a.hi_x, b.hi_x)) {
                  return true;
                }
                if (OrderedDoubleLess(b.hi_x, a.hi_x)) {
                  return false;
                }
                return a.cid < b.cid;
              });

    std::vector<double> track_ends;
    std::vector<std::vector<Point>> accepted_cross_wires;
    accepted_cross_wires.reserve(cross_items.size());

    auto conflicts_with_cross_wires =
        [&](const std::vector<Point>& pts) -> bool {
      auto hits_wire_segs = [&](const std::vector<Point>& other) -> bool {
        for (std::size_t i = 1; i < pts.size(); ++i) {
          for (std::size_t j = 1; j < other.size(); ++j) {
            if (OrthoSegmentsCollinearOverlap(pts[i - 1], pts[i],
                                              other[j - 1], other[j])) {
              return true;
            }
          }
        }
        return false;
      };
      for (const auto& prev : accepted_cross_wires) {
        if (hits_wire_segs(prev)) {
          return true;
        }
      }
      for (const auto& rkv : phys_res.layered_routes) {
        if (hits_wire_segs(rkv.second)) {
          return true;
        }
      }
      for (const auto& rkv : shifted_ctrl_routes) {
        if (hits_wire_segs(rkv.second)) {
          return true;
        }
      }
      return false;
    };

    auto count_proper_crossings = [&](const std::vector<Point>& pts) -> std::size_t {
      const std::size_t total_routes =
          accepted_cross_wires.size() + phys_res.layered_routes.size() +
          shifted_ctrl_routes.size();
      if (total_routes > 250) {
        return 0;
      }
      auto seg_cross = [](Point a0, Point a1, Point b0, Point b1) -> bool {
        const bool a_h = std::abs(a0.y - a1.y) <= kGeomEps;
        const bool a_v = std::abs(a0.x - a1.x) <= kGeomEps;
        const bool b_h = std::abs(b0.y - b1.y) <= kGeomEps;
        const bool b_v = std::abs(b0.x - b1.x) <= kGeomEps;
        if (a_h && b_v) {
          const double hx0 = std::min(a0.x, a1.x);
          const double hx1 = std::max(a0.x, a1.x);
          const double hy = 0.5 * (a0.y + a1.y);
          const double vx = 0.5 * (b0.x + b1.x);
          const double vy0 = std::min(b0.y, b1.y);
          const double vy1 = std::max(b0.y, b1.y);
          return vx > hx0 + kGeomEps && vx < hx1 - kGeomEps &&
                 hy > vy0 + kGeomEps && hy < vy1 - kGeomEps;
        }
        if (a_v && b_h) {
          const double hx0 = std::min(b0.x, b1.x);
          const double hx1 = std::max(b0.x, b1.x);
          const double hy = 0.5 * (b0.y + b1.y);
          const double vx = 0.5 * (a0.x + a1.x);
          const double vy0 = std::min(a0.y, a1.y);
          const double vy1 = std::max(a0.y, a1.y);
          return vx > hx0 + kGeomEps && vx < hx1 - kGeomEps &&
                 hy > vy0 + kGeomEps && hy < vy1 - kGeomEps;
        }
        return false;
      };
      auto count_against = [&](const std::vector<Point>& other) -> std::size_t {
        std::size_t c_cnt = 0;
        for (std::size_t i = 1; i < pts.size(); ++i) {
          for (std::size_t j = 1; j < other.size(); ++j) {
            if (seg_cross(pts[i - 1], pts[i], other[j - 1], other[j])) {
              ++c_cnt;
            }
          }
        }
        return c_cnt;
      };
      std::size_t sum = 0;
      for (const auto& prev : accepted_cross_wires) {
        sum += count_against(prev);
      }
      for (const auto& rkv : phys_res.layered_routes) {
        sum += count_against(rkv.second);
      }
      for (const auto& rkv : shifted_ctrl_routes) {
        sum += count_against(rkv.second);
      }
      return sum;
    };

    double lower_all_l = std::numeric_limits<double>::max();
    double lower_all_r = std::numeric_limits<double>::lowest();
    bool has_lower_all = false;
    for (const auto& kv : shifted_ctrl_rects) {
      const Rect pbox = MakePaddedBox(kv.second, get_hint(kv.first), obs_buf);
      if (FiniteRect(pbox)) {
        lower_all_l = std::min(lower_all_l, pbox.l);
        lower_all_r = std::max(lower_all_r, pbox.r);
        has_lower_all = true;
      }
    }

    double track_base_y = SnapOutward(corridor_lo_y, safe_grid_snap, false);
    if (!std::isfinite(track_base_y)) {
      track_base_y = corridor_lo_y;
    }
    std::size_t left_perim_idx = 0;
    std::size_t right_perim_idx = 0;
    std::size_t top_perim_idx = 0;

    for (const CrossItem& item : cross_items) {
      const Conn& c = conns.at(item.cid);
      const auto swb = working_blocks.find(c.src);
      const auto dwb = working_blocks.find(c.dst);
      const auto sfr = final_rects.find(c.src);
      const auto dfr = final_rects.find(c.dst);
      if (swb == working_blocks.end() || dwb == working_blocks.end() ||
          sfr == final_rects.end() || dfr == final_rects.end()) {
        fallback_set.insert(item.cid);
        continue;
      }
      const Pin* sp = FindPinPtr(swb->second, c.sp);
      const Pin* dp = FindPinPtr(dwb->second, c.dp);
      if (!sp || !dp) {
        fallback_set.insert(item.cid);
        continue;
      }
      const Point a = PinPosition(sfr->second, *sp);
      const Point b = PinPosition(dfr->second, *dp);
      const unsigned sd = PrimaryPinDir(sp->dirs);
      const unsigned dd = PrimaryPinDir(dp->dirs);
      const Point a_exit = StepFromPin(a, sd, stub_dist);
      const Point b_exit = StepFromPin(b, dd, stub_dist);
      const bool is_docked_edge = item.is_docked;

      struct CandRoute {
        std::vector<Point> pts;
        bool uses_track = false;
        std::size_t track_idx = 0;
        double track_hi_x = 0.0;
        bool uses_left_perim = false;
        bool uses_right_perim = false;
        bool uses_top_perim = false;
      };
      bool has_best = false;
      CandRoute best_cand;
      std::size_t best_crossings = std::numeric_limits<std::size_t>::max();
      double best_score = std::numeric_limits<double>::infinity();

      auto eval_cand = [&](CandRoute cand) {
        if (!ValidateAndSimplifyHybridRoute(grid_index, working_blocks,
                                            final_rects, c, obs_buf,
                                            &cand.pts) ||
            conflicts_with_cross_wires(cand.pts)) {
          return;
        }
        const std::size_t crossings = count_proper_crossings(cand.pts);
        const std::size_t bends =
            (cand.pts.size() >= 2) ? (cand.pts.size() - 2) : 0;
        double mlen = 0.0;
        for (std::size_t i = 1; i < cand.pts.size(); ++i) {
          mlen += std::abs(cand.pts[i].x - cand.pts[i - 1].x) +
                  std::abs(cand.pts[i].y - cand.pts[i - 1].y);
        }
        const double score = static_cast<double>(crossings) * 10000.0 +
                             static_cast<double>(bends) * 80.0 + mlen;
        if (!has_best || score < best_score - 1e-6) {
          has_best = true;
          best_crossings = crossings;
          best_score = score;
          best_cand = std::move(cand);
        }
      };

      // 1) Direct / non-corridor candidates.
      if (std::abs(a.y - b.y) <= kGeomEps &&
          ((sd == kRight && dd == kLeft && b.x > a.x) ||
           (sd == kLeft && dd == kRight && b.x < a.x))) {
        eval_cand({{a, b}});
      }
      if (std::abs(a.x - b.x) <= kGeomEps &&
          ((sd == kDown && dd == kUp && b.y > a.y) ||
           (sd == kUp && dd == kDown && b.y < a.y))) {
        eval_cand({{a, b}});
      }
      if ((sd & (kLeft | kRight)) && (dd & (kLeft | kRight))) {
        const double mid_x = 0.5 * (a_exit.x + b_exit.x);
        eval_cand(
            {{a, a_exit, {mid_x, a_exit.y}, {mid_x, b_exit.y}, b_exit, b}});
      }
      if ((sd & (kUp | kDown)) && (dd & (kUp | kDown))) {
        const double mid_y = 0.5 * (a_exit.y + b_exit.y);
        eval_cand(
            {{a, a_exit, {a_exit.x, mid_y}, {b_exit.x, mid_y}, b_exit, b}});
      }
      eval_cand({{a, a_exit, {b_exit.x, a_exit.y}, b_exit, b}});
      eval_cand({{a, a_exit, {a_exit.x, b_exit.y}, b_exit, b}});

      if (is_docked_edge) {
        if (!has_best) {
          const double union_t = std::min(sfr->second.t, dfr->second.t);
          const double union_b = std::max(sfr->second.b, dfr->second.b);
          for (int k = 0; k < 3; ++k) {
            const double off =
                obs_buf + stub_dist + static_cast<double>(k) * track_pitch;
            const double top_y =
                SnapOutward(union_t - off, safe_grid_snap, true);
            const double bot_y =
                SnapOutward(union_b + off, safe_grid_snap, false);
            eval_cand(
                {{a, a_exit, {a_exit.x, top_y}, {b_exit.x, top_y}, b_exit, b}});
            eval_cand(
                {{a, a_exit, {a_exit.x, bot_y}, {b_exit.x, bot_y}, b_exit, b}});
          }
        }
        if (has_best) {
          result.route_methods[item.cid] = RouteMethod::kLayered;
          accepted_cross_wires.push_back(best_cand.pts);
          accepted_routes.emplace_back(item.cid, std::move(best_cand.pts));
        } else {
          fallback_set.insert(item.cid);
        }
        continue;
      }

      // 2) Allocated corridor tracks strictly inside [corridor_lo_y, corridor_hi_y].
      if (!has_best || best_crossings > 0) {
        for (std::size_t t_idx = 0; t_idx <= track_ends.size(); ++t_idx) {
          const double track_y =
              track_base_y + static_cast<double>(t_idx) * track_pitch;
          if (!std::isfinite(track_y) ||
              corridor_hi_y < corridor_lo_y - kGeomEps ||
              track_y > corridor_hi_y + kGeomEps) {
            break;
          }
          if (t_idx < track_ends.size() &&
              track_ends[t_idx] + track_step > item.lo_x) {
            continue;
          }
          CandRoute cand;
          cand.pts = {a, a_exit, {a_exit.x, track_y}, {b_exit.x, track_y},
                      b_exit, b};
          cand.uses_track = true;
          cand.track_idx = t_idx;
          cand.track_hi_x = item.hi_x;
          eval_cand(std::move(cand));
          if (has_best && best_crossings == 0) {
            break;
          }
        }
      }

      // 3) Clean outer-flank & top-perimeter candidates to avoid avoidable wire
      // crossings or blocked upper physical interiors.
      if (!has_best || best_crossings > 0) {
        const bool phys_is_src = (phys_block_set.count(c.src) > 0);
        const Point phys_pt = phys_is_src ? a : b;
        const Point phys_exit = phys_is_src ? a_exit : b_exit;
        const unsigned phys_dir = phys_is_src ? sd : dd;
        const Point ctrl_pt = phys_is_src ? b : a;
        const Point ctrl_exit = phys_is_src ? b_exit : a_exit;

        const double band_y_lo = std::min(a_exit.y, b_exit.y) - obs_buf;
        const double band_y_hi = std::max(a_exit.y, b_exit.y) + obs_buf;
        double band_l = std::min(a_exit.x, b_exit.x);
        double band_r = std::max(a_exit.x, b_exit.x);
        for (const auto& rkv : final_rects) {
          if (rkv.first == c.src || rkv.first == c.dst) {
            continue;
          }
          const Rect pbox =
              MakePaddedBox(rkv.second, get_hint(rkv.first), obs_buf);
          if (!FiniteRect(pbox)) {
            continue;
          }
          if (pbox.b >= band_y_lo && pbox.t <= band_y_hi) {
            band_l = std::min(band_l, pbox.l);
            band_r = std::max(band_r, pbox.r);
          }
        }
        const double glob_base_l = std::min(
            {has_upper_escape_bbox ? upper_escape_bbox.l : band_l,
             has_lower_all ? lower_all_l : band_l, band_l});
        const double glob_base_r = std::max(
            {has_upper_escape_bbox ? upper_escape_bbox.r : band_r,
             has_lower_all ? lower_all_r : band_r, band_r});
        const double flank_l_band = SnapOutward(
            band_l - stub_dist -
                static_cast<double>(left_perim_idx) * track_pitch,
            safe_grid_snap, true);
        const double flank_l_glob = SnapOutward(
            glob_base_l - stub_dist -
                static_cast<double>(left_perim_idx) * track_pitch,
            safe_grid_snap, true);
        const double flank_r_band = SnapOutward(
            band_r + stub_dist +
                static_cast<double>(right_perim_idx) * track_pitch,
            safe_grid_snap, false);
        const double flank_r_glob = SnapOutward(
            glob_base_r + stub_dist +
                static_cast<double>(right_perim_idx) * track_pitch,
            safe_grid_snap, false);

        for (double fx : {flank_l_band, flank_l_glob}) {
          CandRoute cand;
          cand.pts = {a, a_exit, {fx, a_exit.y}, {fx, b_exit.y}, b_exit, b};
          cand.uses_left_perim = true;
          eval_cand(std::move(cand));
        }
        for (double fx : {flank_r_band, flank_r_glob}) {
          CandRoute cand;
          cand.pts = {a, a_exit, {fx, a_exit.y}, {fx, b_exit.y}, b_exit, b};
          cand.uses_right_perim = true;
          eval_cand(std::move(cand));
        }

        if (has_upper_escape_bbox) {
          const double perim_top_y = SnapOutward(
              upper_escape_bbox.t - stub_dist -
                  static_cast<double>(top_perim_idx) * track_pitch,
              safe_grid_snap, true);
          for (int side = 0; side < 2; ++side) {
            const bool is_left = (side == 0);
            const double fx = is_left ? flank_l_glob : flank_r_glob;
            CandRoute cand;
            cand.pts = {phys_pt,
                        phys_exit,
                        {phys_exit.x, perim_top_y},
                        {fx, perim_top_y},
                        {fx, ctrl_exit.y},
                        ctrl_exit,
                        ctrl_pt};
            if (!phys_is_src) {
              std::reverse(cand.pts.begin(), cand.pts.end());
            }
            cand.uses_top_perim = true;
            cand.uses_left_perim = is_left;
            cand.uses_right_perim = !is_left;
            eval_cand(std::move(cand));
          }
        }

        // Fallback: corridor-coupled perimeter escape when all tighter routes failed.
        if (!has_best && has_phys_busbar && has_upper_escape_bbox &&
            corridor_hi_y >= corridor_lo_y - kGeomEps) {
          const bool prefer_left = (phys_pt.x - upper_escape_bbox.l) <=
                                   (upper_escape_bbox.r - phys_pt.x);
          const double perim_x = prefer_left ? flank_l_glob : flank_r_glob;
          const double perim_top_y = SnapOutward(
              upper_escape_bbox.t - stub_dist -
                  static_cast<double>(top_perim_idx) * track_pitch,
              safe_grid_snap, true);

          for (std::size_t ti = 0; ti <= track_ends.size() && !has_best; ++ti) {
            const double ty =
                track_base_y + static_cast<double>(ti) * track_pitch;
            if (!std::isfinite(ty) || ty > corridor_hi_y + kGeomEps) {
              break;
            }
            std::vector<CandRoute> pcands;
            if (phys_dir == kUp) {
              CandRoute c0;
              c0.pts = {phys_pt,
                        phys_exit,
                        {phys_exit.x, perim_top_y},
                        {perim_x, perim_top_y},
                        {perim_x, ty},
                        {ctrl_exit.x, ty},
                        ctrl_exit,
                        ctrl_pt};
              c0.uses_top_perim = true;
              pcands.push_back(std::move(c0));
            } else {
              CandRoute c0;
              c0.pts = {phys_pt,
                        phys_exit,
                        {perim_x, phys_exit.y},
                        {perim_x, ty},
                        {ctrl_exit.x, ty},
                        ctrl_exit,
                        ctrl_pt};
              pcands.push_back(std::move(c0));
              CandRoute c1;
              c1.pts = {phys_pt,
                        phys_exit,
                        {phys_exit.x, perim_top_y},
                        {perim_x, perim_top_y},
                        {perim_x, ty},
                        {ctrl_exit.x, ty},
                        ctrl_exit,
                        ctrl_pt};
              c1.uses_top_perim = true;
              pcands.push_back(std::move(c1));
            }
            for (CandRoute& cand : pcands) {
              if (!phys_is_src) {
                std::reverse(cand.pts.begin(), cand.pts.end());
              }
              cand.uses_track = true;
              cand.track_idx = ti;
              cand.track_hi_x =
                  std::max({perim_x, ctrl_exit.x, item.hi_x});
              cand.uses_left_perim = prefer_left;
              cand.uses_right_perim = !prefer_left;
              eval_cand(std::move(cand));
              if (has_best) {
                break;
              }
            }
          }
        }
      }

      if (has_best) {
        if (best_cand.uses_left_perim) {
          ++left_perim_idx;
        }
        if (best_cand.uses_right_perim) {
          ++right_perim_idx;
        }
        if (best_cand.uses_top_perim) {
          ++top_perim_idx;
        }
        if (best_cand.uses_track) {
          if (best_cand.track_idx >= track_ends.size()) {
            track_ends.resize(best_cand.track_idx + 1,
                              std::numeric_limits<double>::lowest());
          }
          track_ends[best_cand.track_idx] = std::max(
              track_ends[best_cand.track_idx], best_cand.track_hi_x);
        }
        result.route_methods[item.cid] = RouteMethod::kLayered;
        accepted_cross_wires.push_back(best_cand.pts);
        accepted_routes.emplace_back(item.cid, std::move(best_cand.pts));
      } else {
        fallback_set.insert(item.cid);
      }
    }
  }

  // Merge outputs cleanly and sort deterministically.
  result.block_rects = phys_res.block_rects;
  result.block_rects.insert(result.block_rects.end(), docked_rects.begin(),
                            docked_rects.end());
  result.block_rects.insert(result.block_rects.end(),
                            shifted_ctrl_rects.begin(),
                            shifted_ctrl_rects.end());
  std::sort(result.block_rects.begin(), result.block_rects.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result.block_flipped_states = phys_res.block_flipped_states;
  result.block_flipped_states.insert(result.block_flipped_states.end(),
                                     docked_flipped_states.begin(),
                                     docked_flipped_states.end());
  result.block_flipped_states.insert(result.block_flipped_states.end(),
                                     ctrl_res.block_flipped_states.begin(),
                                     ctrl_res.block_flipped_states.end());
  std::sort(result.block_flipped_states.begin(),
            result.block_flipped_states.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result.block_quarter_turns = phys_res.block_quarter_turns;
  result.block_quarter_turns.insert(result.block_quarter_turns.end(),
                                    ctrl_res.block_quarter_turns.begin(),
                                    ctrl_res.block_quarter_turns.end());
  std::sort(result.block_quarter_turns.begin(),
            result.block_quarter_turns.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result.block_updated_pins = phys_res.block_updated_pins;
  result.block_updated_pins.insert(result.block_updated_pins.end(),
                                   docked_updated_pins.begin(),
                                   docked_updated_pins.end());
  result.block_updated_pins.insert(result.block_updated_pins.end(),
                                   ctrl_res.block_updated_pins.begin(),
                                   ctrl_res.block_updated_pins.end());
  std::sort(result.block_updated_pins.begin(), result.block_updated_pins.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result.area_rects = phys_res.area_rects;
  result.area_rects.insert(result.area_rects.end(), shifted_ctrl_areas.begin(),
                           shifted_ctrl_areas.end());
  std::sort(result.area_rects.begin(), result.area_rects.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result.layered_routes = std::move(accepted_routes);
  std::sort(result.layered_routes.begin(), result.layered_routes.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result.fallback_route_conns.assign(fallback_set.begin(), fallback_set.end());
  std::sort(result.fallback_route_conns.begin(),
            result.fallback_route_conns.end());
  result.layer_count = ctrl_res.layer_count;
  result.feedback_edges_reversed = ctrl_res.feedback_edges_reversed;
  result.crossings_before = ctrl_res.crossings_before;
  result.crossings_after = ctrl_res.crossings_after;
  result.dummy_node_count = ctrl_res.dummy_node_count;
  result.global_bus_net_count = ctrl_res.global_bus_net_count;
  result.elapsed_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t_start)
                          .count();
  return result;
}

}  // namespace localroute
