// Hybrid dual-zone layout coordinator: physical/control partitioning, upper
// plant placement, excitation docking, and closed-loop RTL resolution.
// See docs/guide/09_electrical_and_hybrid_layout.md

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "electrical_layout_internal.h"
#include "hybrid_layout_internal.h"
#include "layout_common_internal.h"

namespace localroute {
namespace hybrid_detail {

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

std::size_t ComputePeakIntervalTracks(
    std::vector<std::pair<double, double>>* intervals, double track_step) {
  if (!intervals || intervals->empty()) {
    return 0;
  }
  std::size_t peak_tracks = 1;
  if (intervals->size() > 1) {
    std::sort(intervals->begin(), intervals->end(),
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
    for (const auto& iv : *intervals) {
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
  return peak_tracks;
}

}  // namespace hybrid_detail

namespace {

using hybrid_detail::HybridLayoutContext;
using hybrid_detail::HybridLayoutParams;
using hybrid_detail::MakePaddedBox;
using hybrid_detail::PaddedBoxesOverlap;
using hybrid_detail::SanitizeNonNeg;
using hybrid_detail::SanitizePos;
using hybrid_detail::SnapOutward;
using hybrid_detail::UnwrapPaddedRect;

HybridLayoutParams BuildHybridLayoutParams(const LayoutConfig& cfg) {
  HybridLayoutParams p;
  p.safe_grid_snap =
      (std::isfinite(cfg.grid_snap) && cfg.grid_snap > 0.0) ? cfg.grid_snap
                                                            : 0.0;
  p.obs_buf = SanitizeNonNeg(cfg.obstacle_buffer, 8.0);
  p.safe_corridor_end = SanitizeNonNeg(cfg.corridor_end_clearance, 14.0);
  p.safe_wire_step = SanitizePos(cfg.wire_channel_step, 12.0);
  p.safe_row_gap = SanitizePos(cfg.row_gap, 32.0);
  p.safe_comp_gap = SanitizePos(cfg.component_gap, 64.0);
  p.safe_area_pad = SanitizeNonNeg(cfg.area_padding, 24.0);
  p.stub_dist = std::max({p.safe_corridor_end, p.obs_buf + 4.0,
                          p.safe_grid_snap > 0.0 ? p.safe_grid_snap : 5.0});
  p.track_step = std::max(8.0, p.safe_wire_step);
  p.track_pitch =
      (p.safe_grid_snap > 0.0)
          ? (std::ceil(p.track_step / p.safe_grid_snap - 1e-9) *
             p.safe_grid_snap)
          : p.track_step;
  return p;
}

// Stage 1: Partition blocks into physical subgraph G_phys and control subgraph
// G_ctrl, and edges into E_phys, E_ctrl, and cross-domain E_cross.
void PartitionHybridSubgraphs(HybridLayoutContext* ctx) {
  ctx->phys_block_set.reserve(ctx->blocks.size());
  ctx->ctrl_block_set.reserve(ctx->blocks.size());

  for (const auto& kv : ctx->blocks) {
    if (ctx->GetHint(kv.first).is_physical) {
      ctx->phys_block_set.insert(kv.first);
    }
  }
  for (const auto& kv : ctx->conns) {
    if (ctx->GetEdgeHint(kv.first).is_physical) {
      if (ctx->blocks.count(kv.second.src)) {
        ctx->phys_block_set.insert(kv.second.src);
      }
      if (ctx->blocks.count(kv.second.dst)) {
        ctx->phys_block_set.insert(kv.second.dst);
      }
    }
  }
  for (const auto& kv : ctx->blocks) {
    if (!ctx->phys_block_set.count(kv.first)) {
      ctx->ctrl_block_set.insert(kv.first);
    }
  }
}

void PartitionHybridEdges(HybridLayoutContext* ctx) {
  for (const auto& kv : ctx->conns) {
    const Conn& c = kv.second;
    if (ctx->GetEdgeHint(kv.first).is_physical) {
      if (ctx->phys_block_set.count(c.src) &&
          ctx->phys_block_set.count(c.dst)) {
        ctx->phys_conns.emplace(kv.first, c);
      } else {
        ctx->cross_conn_ids.push_back(kv.first);
      }
    } else if (ctx->ctrl_block_set.count(c.src) &&
               ctx->ctrl_block_set.count(c.dst)) {
      ctx->ctrl_conns.emplace(kv.first, c);
    } else {
      ctx->cross_conn_ids.push_back(kv.first);
    }
  }
  std::sort(ctx->cross_conn_ids.begin(), ctx->cross_conn_ids.end());
}

// Stage 2a: Arrange upper physical subgraph G_phys via ComputeElectricalLayout
// and steer movable physical blocks clear of any locked control blocks.
bool ArrangePhysicalUpperZone(HybridLayoutContext* ctx) {
  const double obs_buf = ctx->params.obs_buf;

  std::unordered_map<Id, Block> phys_blocks;
  std::unordered_map<Id, BlockLayoutHint> phys_hints;
  std::unordered_map<Id, EdgeLayoutHint> phys_edge_hints;
  phys_blocks.reserve(ctx->phys_block_set.size());
  phys_hints.reserve(ctx->phys_block_set.size());
  for (Id id : ctx->phys_block_set) {
    phys_blocks.emplace(id, ctx->blocks.at(id));
    BlockLayoutHint h = ctx->GetHint(id);
    h.allow_auto_flip = false;
    phys_hints.emplace(id, h);
  }
  for (const auto& kv : ctx->phys_conns) {
    const auto ehit = ctx->edge_hints.find(kv.first);
    if (ehit != ctx->edge_hints.end()) {
      phys_edge_hints.emplace(kv.first, ehit->second);
    }
  }

  // Pre-collect locked non-physical control blocks so upper physical layout
  // also steers clear of any locked control blocks sitting in the upper region.
  std::vector<Id> sorted_ctrl_ids(ctx->ctrl_block_set.begin(),
                                  ctx->ctrl_block_set.end());
  std::sort(sorted_ctrl_ids.begin(), sorted_ctrl_ids.end());
  for (Id cid : sorted_ctrl_ids) {
    const BlockLayoutHint h = ctx->GetHint(cid);
    if (h.locked) {
      const Rect& cr = ctx->blocks.at(cid).rect;
      if (FiniteRect(cr)) {
        const Rect cp = MakePaddedBox(cr, h, obs_buf);
        if (FiniteRect(cp)) {
          ctx->locked_ctrl_padded.push_back(cp);
        }
      }
    }
  }

  // Quality is a property of the complete placement including the corridor.
  auto physical_cfg = ctx->cfg;
  physical_cfg.enable_quality_gate = false;
  ctx->phys_res = ComputeElectricalLayout(
      phys_blocks, ctx->phys_conns, phys_hints, physical_cfg, phys_edge_hints,
      ctx->area_parent_map);
  if (ctx->phys_res.skipped_due_to_budget) {
    return false;
  }

  ctx->working_blocks = ctx->blocks;
  for (const auto& pu : ctx->phys_res.block_updated_pins) {
    auto it = ctx->working_blocks.find(pu.first);
    if (it != ctx->working_blocks.end()) {
      it->second.pins = pu.second;
    }
  }

  ctx->final_rects.reserve(ctx->blocks.size());
  for (const auto& kv : ctx->blocks) {
    ctx->final_rects.emplace(kv.first, kv.second.rect);
  }
  for (const auto& kv : ctx->phys_res.block_rects) {
    ctx->final_rects[kv.first] = kv.second;
  }

  // Keep upper physical movable blocks clear of any locked control blocks.
  if (!ctx->locked_ctrl_padded.empty() && !ctx->phys_res.block_rects.empty()) {
    std::vector<std::pair<Id, Rect>> padded_phys;
    padded_phys.reserve(ctx->phys_res.block_rects.size());
    for (const auto& kv : ctx->phys_res.block_rects) {
      if (!ctx->GetHint(kv.first).locked) {
        padded_phys.emplace_back(
            kv.first, MakePaddedBox(kv.second, ctx->GetHint(kv.first), obs_buf));
      }
    }
    bool phys_hits_locked_ctrl = false;
    for (const auto& kv : padded_phys) {
      for (const Rect& lc : ctx->locked_ctrl_padded) {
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
      std::vector<Rect> phys_fixed = ctx->locked_ctrl_padded;
      std::vector<Id> sorted_phys_ids(ctx->phys_block_set.begin(),
                                      ctx->phys_block_set.end());
      std::sort(sorted_phys_ids.begin(), sorted_phys_ids.end());
      for (Id pid : sorted_phys_ids) {
        if (ctx->GetHint(pid).locked) {
          const Rect lpp = MakePaddedBox(ctx->final_rects.at(pid),
                                         ctx->GetHint(pid), obs_buf);
          if (FiniteRect(lpp)) {
            phys_fixed.push_back(lpp);
          }
        }
      }
      const bool phys_tier1 = ResolvePartialLayoutAgainstFixedObstacles(
          &padded_phys, &ctx->phys_res.layered_routes, phys_fixed, ctx->cfg);
      std::unordered_map<Id, Rect> updated_phys;
      updated_phys.reserve(padded_phys.size());
      for (const auto& kv : padded_phys) {
        const Rect unwrapped =
            UnwrapPaddedRect(kv.second, ctx->GetHint(kv.first), obs_buf);
        updated_phys[kv.first] = unwrapped;
        ctx->final_rects[kv.first] = unwrapped;
      }
      for (auto& kv : ctx->phys_res.block_rects) {
        const auto uit = updated_phys.find(kv.first);
        if (uit != updated_phys.end()) {
          kv.second = uit->second;
        }
      }
      if (!ctx->phys_res.area_rects.empty()) {
        std::unordered_map<Id, Rect> phys_final_rects;
        phys_final_rects.reserve(ctx->phys_block_set.size());
        for (Id pid : ctx->phys_block_set) {
          phys_final_rects.emplace(pid, ctx->final_rects.at(pid));
        }
        ctx->phys_res.area_rects =
            electrical_detail::ComputeElectricalAreaRects(
                ctx->phys_res.block_rects, phys_final_rects, ctx->hints,
                ctx->area_parent_map, ctx->cfg);
      }
      if (!phys_tier1) {
        ctx->phys_res.layered_routes.clear();
        for (const auto& kv : ctx->phys_conns) {
          ctx->phys_res.fallback_route_conns.push_back(kv.first);
        }
      }
    }
  }

  ctx->upper_padded_obstacles.reserve(ctx->phys_block_set.size());
  for (Id pid : ctx->phys_block_set) {
    const BlockLayoutHint ph = ctx->GetHint(pid);
    if (ph.is_busbar || ph.electrical_role == ElectricalRole::kBusbar) {
      ctx->has_phys_busbar = true;
    }
    const Rect pbox = MakePaddedBox(ctx->final_rects.at(pid), ph, obs_buf);
    if (!FiniteRect(pbox)) {
      continue;
    }
    ctx->upper_padded_obstacles.push_back(pbox);
    if (!ctx->has_phys_bbox) {
      ctx->phys_padded_bbox = pbox;
      ctx->has_phys_bbox = true;
    } else {
      ctx->phys_padded_bbox.l = std::min(ctx->phys_padded_bbox.l, pbox.l);
      ctx->phys_padded_bbox.t = std::min(ctx->phys_padded_bbox.t, pbox.t);
      ctx->phys_padded_bbox.r = std::max(ctx->phys_padded_bbox.r, pbox.r);
      ctx->phys_padded_bbox.b = std::max(ctx->phys_padded_bbox.b, pbox.b);
    }
  }
  ctx->phys_center =
      ctx->has_phys_bbox
          ? Point{0.5 * (ctx->phys_padded_bbox.l + ctx->phys_padded_bbox.r),
                  0.5 * (ctx->phys_padded_bbox.t + ctx->phys_padded_bbox.b)}
          : Point{0.0, 0.0};
  return true;
}

// Stage 2b: Compute physical-zone anchor X statistics for sense (phys -> ctrl)
// and drive (ctrl -> phys) cross-domain edges and detect directed closed loops.
void AnalyzeCrossDomainAnchorsAndLoop(HybridLayoutContext* ctx) {
  for (Id cid : ctx->cross_conn_ids) {
    const Conn& c = ctx->conns.at(cid);
    const bool src_phys = ctx->phys_block_set.count(c.src) > 0;
    const bool dst_phys = ctx->phys_block_set.count(c.dst) > 0;
    const bool src_ctrl = ctx->ctrl_block_set.count(c.src) > 0;
    const bool dst_ctrl = ctx->ctrl_block_set.count(c.dst) > 0;

    if (src_phys && dst_ctrl) {
      const auto wbit = ctx->working_blocks.find(c.src);
      const auto frit = ctx->final_rects.find(c.src);
      if (wbit != ctx->working_blocks.end() && frit != ctx->final_rects.end()) {
        if (const Pin* sp = FindPinPtr(wbit->second, c.sp)) {
          const Point pt = PinPosition(frit->second, *sp);
          if (std::isfinite(pt.x)) {
            ctx->sense_x_sum += pt.x;
            ++ctx->sense_cnt;
          }
        }
      }
      ++ctx->ctrl_in_deg[c.dst];
      ctx->sense_ctrl_nodes.insert(c.dst);
    } else if (src_ctrl && dst_phys) {
      const auto wbit = ctx->working_blocks.find(c.dst);
      const auto frit = ctx->final_rects.find(c.dst);
      if (wbit != ctx->working_blocks.end() && frit != ctx->final_rects.end()) {
        if (const Pin* dp = FindPinPtr(wbit->second, c.dp)) {
          const Point pt = PinPosition(frit->second, *dp);
          if (std::isfinite(pt.x)) {
            ctx->drive_x_sum += pt.x;
            ++ctx->drive_cnt;
          }
        }
      }
      ctx->ctrl_out_to_phys[c.src].push_back(cid);
      ctx->drive_ctrl_nodes.insert(c.src);
    }
  }

  std::unordered_map<Id, std::vector<Id>> ctrl_adj;
  for (const auto& kv : ctx->ctrl_conns) {
    ++ctx->ctrl_in_deg[kv.second.dst];
    ++ctx->ctrl_out_to_ctrl[kv.second.src];
    ctrl_adj[kv.second.src].push_back(kv.second.dst);
  }

  // Verify directed reachability from sense-entry control nodes to
  // drive-exit control nodes inside G_ctrl so independent open-loop Scope +
  // Excitation pairs do not mis-trigger closed-loop RTL mirroring.
  if (!ctx->sense_ctrl_nodes.empty() && !ctx->drive_ctrl_nodes.empty()) {
    std::vector<Id> bfs_q;
    std::unordered_set<Id> visited;
    bfs_q.reserve(ctx->ctrl_block_set.size());
    visited.reserve(ctx->ctrl_block_set.size());
    for (Id s : ctx->sense_ctrl_nodes) {
      if (ctx->drive_ctrl_nodes.count(s)) {
        ctx->loop_drive_nodes.insert(s);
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
        if (ctx->drive_ctrl_nodes.count(nxt)) {
          ctx->loop_drive_nodes.insert(nxt);
        }
        if (visited.insert(nxt).second) {
          bfs_q.push_back(nxt);
        }
      }
    }
  }
  ctx->has_closed_loop_path = !ctx->loop_drive_nodes.empty();
}

// Stage 3a: Dock independent open-loop excitation blocks beside their physical
// targets without colliding with upper obstacles or physical routes.
void DockOpenLoopExcitations(HybridLayoutContext* ctx) {
  if (ctx->drive_cnt == 0) {
    return;
  }

  const double obs_buf = ctx->params.obs_buf;
  const double safe_grid_snap = ctx->params.safe_grid_snap;
  const double stub_dist = ctx->params.stub_dist;

  struct DockCand {
    Id bid = 0;
    Id first_cid = 0;
    double anchor_x = 0.0;
    double anchor_y = 0.0;
  };
  std::vector<DockCand> cands;
  for (const auto& kv : ctx->ctrl_out_to_phys) {
    const Id bid = kv.first;
    const BlockLayoutHint h = ctx->GetHint(bid);
    if (h.locked || h.area_id != 0 || ctx->ctrl_in_deg[bid] != 0 ||
        ctx->ctrl_out_to_ctrl[bid] != 0 || ctx->sense_ctrl_nodes.count(bid) != 0 ||
        kv.second.empty()) {
      continue;
    }
    const Conn& c0 = ctx->conns.at(kv.second.front());
    const auto wbit = ctx->working_blocks.find(c0.dst);
    const auto frit = ctx->final_rects.find(c0.dst);
    if (wbit == ctx->working_blocks.end() || frit == ctx->final_rects.end()) {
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

  const double dock_gap_x =
      std::max({2.0 * obs_buf + 12.0, stub_dist + obs_buf + 8.0, 28.0});
  const double dock_gap_y =
      std::max(ctx->params.safe_row_gap, 2.0 * obs_buf + 24.0);
  std::vector<Rect> existing_padded = ctx->upper_padded_obstacles;
  existing_padded.insert(existing_padded.end(),
                         ctx->locked_ctrl_padded.begin(),
                         ctx->locked_ctrl_padded.end());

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
    for (const auto& rkv : ctx->phys_res.layered_routes) {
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
    const BlockLayoutHint bh = ctx->GetHint(dc.bid);
    const Rect& orig = ctx->blocks.at(dc.bid).rect;
    const double raw_w = orig.r - orig.l;
    const double raw_h = orig.b - orig.t;
    const double w =
        std::max(5.0, (std::isfinite(raw_w) && raw_w > 0.0) ? raw_w : 40.0);
    const double ht =
        std::max(5.0, (std::isfinite(raw_h) && raw_h > 0.0) ? raw_h : 30.0);
    const Conn& c0 = ctx->conns.at(dc.first_cid);
    const auto wbit = ctx->working_blocks.find(c0.dst);
    const auto frit = ctx->final_rects.find(c0.dst);
    if (wbit == ctx->working_blocks.end() || frit == ctx->final_rects.end()) {
      continue;
    }
    const Pin* dp = FindPinPtr(wbit->second, c0.dp);
    const unsigned target_dir = dp ? PrimaryPinDir(dp->dirs) : kLeft;
    const Rect& dr = frit->second;
    const BlockLayoutHint dh = ctx->GetHint(c0.dst);

    const double lpad_b = SanitizeNonNeg(bh.label_left_pad);
    const double rpad_b = SanitizeNonNeg(bh.label_right_pad);
    const double tpad_b = SanitizeNonNeg(bh.label_top_pad);
    const double bpad_b = SanitizeNonNeg(bh.label_bottom_pad);
    const double lpad_d = SanitizeNonNeg(dh.label_left_pad);
    const double rpad_d = SanitizeNonNeg(dh.label_right_pad);
    const double tpad_d = SanitizeNonNeg(dh.label_top_pad);
    const double bpad_d = SanitizeNonNeg(dh.label_bottom_pad);
    double edge_lbl_w = 0.0;
    if (const auto ehit = ctx->edge_hints.find(c0.id);
        ehit != ctx->edge_hints.end() &&
        std::isfinite(ehit->second.label_width) &&
        ehit->second.label_width > 0.0) {
      edge_lbl_w = ehit->second.label_width;
    }
    const double dock_gap_x_local =
        std::max(dock_gap_x, edge_lbl_w + std::max(28.0, 2.0 * obs_buf + 12.0));
    const double dock_gap_local =
        std::max({2.0 * obs_buf + 12.0, stub_dist + obs_buf + 8.0, 28.0});
    const Pin* sp = FindPinPtr(ctx->blocks.at(dc.bid), c0.sp);
    const unsigned src_dir = sp ? PrimaryPinDir(sp->dirs) : kRight;
    const bool src_is_horiz = (src_dir == kLeft || src_dir == kRight);
    const double src_pin_y_off =
        (sp && std::isfinite(sp->y)) ? (sp->y * ht) : (0.5 * ht);

    auto make_left = [&]() -> Rect {
      const double nl = SnapOutward(
          dr.l - lpad_d - dock_gap_x_local - rpad_b - w, safe_grid_snap, true);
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
      const double nl = SnapOutward(dr.r + rpad_d + dock_gap_x_local + lpad_b,
                                    safe_grid_snap, false);
      const double nt = dc.anchor_y - src_pin_y_off;
      return {nl, nt, nl + w, nt + ht};
    };
    auto make_l_dock = [&](bool place_right, bool place_above) -> Rect {
      const double side_clr = obs_buf + 8.0;
      const double nl =
          place_right ? SnapOutward(std::max(dc.anchor_x + dock_gap_x_local,
                                             dr.r + rpad_d + side_clr) +
                                        lpad_b,
                                    safe_grid_snap, false)
                      : SnapOutward(std::min(dc.anchor_x - dock_gap_x_local,
                                             dr.l - lpad_d - side_clr) -
                                        rpad_b - w,
                                    safe_grid_snap, true);
      const double nt =
          place_above
              ? SnapOutward(dr.t - tpad_d - dock_gap_local - src_pin_y_off,
                            safe_grid_snap, true)
              : SnapOutward(dr.b + bpad_d + dock_gap_local - src_pin_y_off,
                            safe_grid_snap, false);
      return {nl, nt, nl + w, nt + ht};
    };

    std::vector<Rect> local_cands;
    local_cands.reserve(6);
    if (ctx->has_phys_busbar && ctx->has_phys_bbox) {
      const double dx_out = dc.anchor_x - ctx->phys_center.x;
      const double dy_out = dc.anchor_y - ctx->phys_center.y;
      const Rect horiz_c = (dx_out >= 0.0) ? make_right() : make_left();
      const Rect vert_c = (dy_out >= 0.0) ? make_below() : make_above();
      if (target_dir == kUp || target_dir == kDown) {
        const bool above = (target_dir == kUp);
        if (src_is_horiz) {
          const bool prefer_right =
              bh.allow_auto_flip ? (dx_out >= 0.0) : (src_dir == kLeft);
          local_cands.push_back(make_l_dock(prefer_right, above));
          local_cands.push_back(make_l_dock(!prefer_right, above));
        }
        local_cands.push_back(above ? make_above() : make_below());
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
      if (target_dir == kDown || target_dir == kUp) {
        const bool above = (target_dir == kUp);
        if (src_is_horiz) {
          const bool prefer_right = (src_dir == kLeft);
          local_cands.push_back(make_l_dock(prefer_right, above));
          local_cands.push_back(make_l_dock(!prefer_right, above));
        }
        local_cands.push_back(above ? make_above() : make_below());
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
        ctx->has_phys_busbar && ctx->has_phys_bbox &&
        ctx->phys_block_set.size() >= 3 &&
        (ctx->phys_padded_bbox.r - ctx->phys_padded_bbox.l) > 80.0 &&
        (ctx->phys_padded_bbox.b - ctx->phys_padded_bbox.t) > 80.0;
    const Rect interior_guard =
        avoid_busbar_interior
            ? Rect{ctx->phys_padded_bbox.l + 24.0,
                   ctx->phys_padded_bbox.t + 24.0,
                   ctx->phys_padded_bbox.r - 24.0,
                   ctx->phys_padded_bbox.b - 24.0}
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
          ctx->has_phys_bbox ? ctx->phys_padded_bbox.b : 0.0;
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

    ctx->docked_ctrl_set.insert(dc.bid);
    ctx->docked_rects.emplace_back(dc.bid, chosen);
    ctx->final_rects[dc.bid] = chosen;
    existing_padded.push_back(chosen_pad);

    if (bh.allow_auto_flip && !bh.locked && !bh.is_physical &&
        ((bh.quarter_turns % 4) == 0) && sp != nullptr) {
      const unsigned sd = PrimaryPinDir(sp->dirs);
      const bool placed_right = (chosen.l >= dr.r - 1.0);
      const bool placed_left = (chosen.r <= dr.l + 1.0);
      if ((placed_right && sd == kRight) || (placed_left && sd == kLeft)) {
        auto& wb_pins = ctx->working_blocks.at(dc.bid).pins;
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
        ctx->docked_flipped_states.emplace_back(dc.bid, !bh.is_flipped);
        ctx->docked_updated_pins.emplace_back(dc.bid, wb_pins);
      }
    }
  }
}

// Stage 3b: Resolve closed-loop RTL mirroring flag for G_ctrl and compute the
// upper-zone escape bounding box including docked excitations & physical wires.
void ResolveClosedLoopRtlAndUpperBounds(HybridLayoutContext* ctx) {
  ctx->ctrl_cfg = ctx->cfg;
  if (ctx->sense_cnt > 0 && ctx->drive_cnt > 0 && ctx->has_closed_loop_path) {
    double loop_drive_x_sum = 0.0;
    std::size_t loop_drive_cnt = 0;
    for (Id cid : ctx->cross_conn_ids) {
      const Conn& c = ctx->conns.at(cid);
      if (!ctx->ctrl_block_set.count(c.src) ||
          !ctx->phys_block_set.count(c.dst) ||
          ctx->docked_ctrl_set.count(c.src) ||
          !ctx->loop_drive_nodes.count(c.src)) {
        continue;
      }
      const auto wbit = ctx->working_blocks.find(c.dst);
      const auto frit = ctx->final_rects.find(c.dst);
      if (wbit != ctx->working_blocks.end() && frit != ctx->final_rects.end()) {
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
        loop_drive_cnt > 0 ? loop_drive_x_sum : ctx->drive_x_sum;
    const std::size_t eff_drive_cnt =
        loop_drive_cnt > 0 ? loop_drive_cnt : ctx->drive_cnt;
    const double mean_sense =
        ctx->sense_x_sum / static_cast<double>(ctx->sense_cnt);
    const double mean_drive =
        eff_drive_sum / static_cast<double>(eff_drive_cnt);
    // Closed-loop RTL trigger: when physical sense taps sit > 20px right of
    // drive inputs, flip G_ctrl right-to-left so feedback flows naturally
    // without crossing back across the upper physical plant.
    if (std::isfinite(mean_sense) && std::isfinite(mean_drive) &&
        mean_sense > mean_drive + 20.0) {
      ctx->ctrl_cfg.flow_right_to_left = true;
    }
  }

  const double obs_buf = ctx->params.obs_buf;
  ctx->upper_pad_b = ctx->has_phys_bbox ? ctx->phys_padded_bbox.b : 0.0;
  ctx->has_upper_b = ctx->has_phys_bbox;
  ctx->upper_escape_bbox = ctx->phys_padded_bbox;
  ctx->has_upper_escape_bbox = ctx->has_phys_bbox;

  auto expand_escape_bbox = [&](const Rect& r) {
    if (!FiniteRect(r)) {
      return;
    }
    if (!ctx->has_upper_escape_bbox) {
      ctx->upper_escape_bbox = r;
      ctx->has_upper_escape_bbox = true;
    } else {
      ctx->upper_escape_bbox.l = std::min(ctx->upper_escape_bbox.l, r.l);
      ctx->upper_escape_bbox.t = std::min(ctx->upper_escape_bbox.t, r.t);
      ctx->upper_escape_bbox.r = std::max(ctx->upper_escape_bbox.r, r.r);
      ctx->upper_escape_bbox.b = std::max(ctx->upper_escape_bbox.b, r.b);
    }
  };
  for (const auto& rkv : ctx->phys_res.layered_routes) {
    for (const Point& pt : rkv.second) {
      if (FinitePt(pt)) {
        const double py = pt.y + obs_buf;
        ctx->upper_pad_b =
            ctx->has_upper_b ? std::max(ctx->upper_pad_b, py) : py;
        ctx->has_upper_b = true;
        expand_escape_bbox(
            {pt.x - obs_buf, pt.y - obs_buf, pt.x + obs_buf, pt.y + obs_buf});
      }
    }
  }
  for (const auto& kv : ctx->docked_rects) {
    const Rect pbox =
        MakePaddedBox(kv.second, ctx->GetHint(kv.first), obs_buf);
    if (FiniteRect(pbox)) {
      ctx->upper_pad_b =
          ctx->has_upper_b ? std::max(ctx->upper_pad_b, pbox.b) : pbox.b;
      ctx->has_upper_b = true;
      expand_escape_bbox(pbox);
    }
  }
  for (const auto& akv : ctx->phys_res.area_rects) {
    if (FiniteRect(akv.second)) {
      ctx->upper_pad_b = ctx->has_upper_b
                             ? std::max(ctx->upper_pad_b, akv.second.b)
                             : akv.second.b;
      ctx->has_upper_b = true;
      expand_escape_bbox(akv.second);
    }
  }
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

  HybridLayoutContext ctx{blocks, conns, hints, cfg, edge_hints,
                          area_parent_map, BuildHybridLayoutParams(cfg)};

  // Reserve all real nodes once, including later docked excitations. Only
  // the remaining slots may be spent on Area proxies and virtual nodes.
  std::size_t spare_nodes = cfg.max_total_nodes_budget;
  for (const auto& kv : blocks) {
    if (ctx.GetHint(kv.first).locked) continue;
    if (spare_nodes == 0) {
      result.skipped_due_to_budget = true;
      result.elapsed_ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - t_start)
                              .count();
      return result;
    }
    --spare_nodes;
  }

  // 1. Partition blocks into physical subgraph G_phys and control subgraph G_ctrl.
  PartitionHybridSubgraphs(&ctx);
  if (ctx.ctrl_block_set.empty()) {
    LayoutResult res = ComputeElectricalLayout(blocks, conns, hints, cfg,
                                               edge_hints, area_parent_map);
    res.primary_route_method = RouteMethod::kElectrical;
    for (const auto& kv : res.layered_routes) {
      res.route_methods[kv.first] = ctx.GetEdgeHint(kv.first).is_physical
                                        ? RouteMethod::kElectrical
                                        : RouteMethod::kLayered;
    }
    return res;
  }
  if (ctx.phys_block_set.empty()) {
    return ComputeLayeredLayout(blocks, conns, hints, cfg, edge_hints,
                                area_parent_map);
  }
  PartitionHybridEdges(&ctx);

  // 2. Upper zone: arrange G_phys via ComputeElectricalLayout().
  if (!ArrangePhysicalUpperZone(&ctx)) {
    result.skipped_due_to_budget = true;
    result.elapsed_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t_start)
                            .count();
    return result;
  }
  AnalyzeCrossDomainAnchorsAndLoop(&ctx);

  // 3. Independent open-loop excitation docking + Closed-loop RTL switch.
  DockOpenLoopExcitations(&ctx);
  ResolveClosedLoopRtlAndUpperBounds(&ctx);

  // 4. Lower zone: arrange remaining control subgraph G_ctrl via V3 engine.
  ctx.ctrl_cfg.enable_quality_gate = false;
  if (!hybrid_detail::ArrangeControlLowerZone(&ctx, spare_nodes)) {
    result.skipped_due_to_budget = true;
    result.elapsed_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t_start)
                            .count();
    return result;
  }

  // 5. Re-verify upper + lower routes, route cross-domain corridor, and merge.
  hybrid_detail::RouteHybridCorridorAndFinalize(&ctx, &result);
  if (cfg.enable_quality_gate) {
    layout_detail::GatePhysicalPlacement(
        blocks, conns, hints, ctx.working_blocks, ctx.final_rects, &result);
  }
  result.elapsed_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t_start)
                          .count();
  return result;
}

}  // namespace localroute
