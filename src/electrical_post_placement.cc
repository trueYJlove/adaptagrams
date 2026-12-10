// Post-placement physical refinement: hub port reassignment, 4-way
// component orientation optimization, and local pin corridor alignment.
// See docs/guide/09_electrical_and_hybrid_layout.md

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "electrical_layout_internal.h"
#include "electrical_placement_solvers.h"
#include "layout_common_internal.h"
#include "localroute/spatial_grid_index.h"

namespace localroute {
namespace electrical_detail {

void ReassignHubPhysicalPorts(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, Rect>& final_rects,
    std::unordered_map<Id, Block>* working_blocks, LayoutResult* result) {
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
  for (auto& kv : inc) {
    std::sort(kv.second.begin(), kv.second.end(),
              [](const Conn* a, const Conn* b) { return a->id < b->id; });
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
        const double along =
            (s < 2) ? (self_r.t + p.y * self_h) : (self_r.l + p.x * self_w);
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
                  if (OrderedDoubleLess(a.peer_along, b.peer_along))
                    return true;
                  if (OrderedDoubleLess(b.peer_along, a.peer_along))
                    return false;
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
        bid, OrigPose{h.is_flipped, NormalizeQuarterTurns(h.quarter_turns),
                      blk.pins, final_rects->at(bid)});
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
        if ((h.allowed_orientations_mask &
             static_cast<std::uint8_t>(1u << s)) == 0) {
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
        const double cost =
            evaluate_cost(bid, cand_pins, cand_rect, cand_flipped, cand_qt, op);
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
      result->block_updated_pins.emplace_back(bid,
                                              working_blocks->at(bid).pins);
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
  const double half_gap = 0.5 * electrical_detail::ComputeVpscPadGap(cfg);

  auto padded_rect = [&](Id bid, Rect r) -> Rect {
    return electrical_detail::MakeLabelPaddedRect(r, get_hint(bid), half_gap);
  };

  std::unordered_set<Id> movable_set(movable_ids.begin(), movable_ids.end());
  SpatialGridIndex grid(kDefaultSpatialGridCellSize);
  std::unordered_map<Id, Rect> grid_boxes;
  grid_boxes.reserve(final_rects->size() + locked_rects.size());
  std::vector<Rect> existing_locked;
  existing_locked.reserve(final_rects->size());
  Id max_grid_id = 0;
  for (const auto& kv : *final_rects) {
    max_grid_id = std::max(max_grid_id, kv.first);
    const Rect pr = padded_rect(kv.first, kv.second);
    if (!FiniteRect(kv.second) || !FiniteRect(pr)) {
      continue;
    }
    grid.Insert(kv.first, pr, /*allow_overflow=*/true);
    grid_boxes.emplace(kv.first, pr);
    if (!movable_set.count(kv.first)) {
      existing_locked.push_back(kv.second);
    }
  }
  if (!locked_rects.empty()) {
    std::vector<Rect> extra_locked;
    extra_locked.reserve(locked_rects.size());
    for (const Rect& lr : locked_rects) {
      if (FiniteRect(lr)) {
        extra_locked.push_back(lr);
      }
    }
    auto rect_less = [](const Rect& a, const Rect& b) {
      if (a.l != b.l) return OrderedDoubleLess(a.l, b.l);
      if (a.t != b.t) return OrderedDoubleLess(a.t, b.t);
      if (a.r != b.r) return OrderedDoubleLess(a.r, b.r);
      return OrderedDoubleLess(a.b, b.b);
    };
    std::sort(existing_locked.begin(), existing_locked.end(), rect_less);
    std::sort(extra_locked.begin(), extra_locked.end(), rect_less);
    Id next_sentinel_id = max_grid_id + 1u;
    std::size_t j = 0;
    for (const Rect& lr : extra_locked) {
      while (j < existing_locked.size() && rect_less(existing_locked[j], lr)) {
        ++j;
      }
      if (j < existing_locked.size() && existing_locked[j].l == lr.l &&
          existing_locked[j].t == lr.t && existing_locked[j].r == lr.r &&
          existing_locked[j].b == lr.b) {
        ++j;
        continue;
      }
      const Rect lpad = lr.Pad(half_gap);
      if (!FiniteRect(lpad)) {
        continue;
      }
      while (grid_boxes.count(next_sentinel_id) ||
             final_rects->count(next_sentinel_id)) {
        ++next_sentinel_id;
      }
      const Id sid = next_sentinel_id++;
      grid.Insert(sid, lpad, /*allow_overflow=*/true);
      grid_boxes.emplace(sid, lpad);
    }
  }

  auto is_cand_free = [&](Id bid, Rect cand_raw) -> bool {
    if (!FiniteRect(cand_raw) || !(cand_raw.l < cand_raw.r) ||
        !(cand_raw.t < cand_raw.b)) {
      return false;
    }
    const Rect cand_pad = padded_rect(bid, cand_raw);
    if (!FiniteRect(cand_pad)) {
      return false;
    }
    for (Id peer : grid.Query(cand_pad)) {
      if (peer == bid) continue;
      if (grid_boxes.at(peer).Intersects(cand_pad)) {
        return false;
      }
    }
    return true;
  };

  auto is_seg_clear = [&](Point a, Point b, Id ignore_u, Id ignore_v) -> bool {
    if (!FinitePt(a) || !FinitePt(b)) {
      return false;
    }
    const Rect q = Box(a, b).Pad(obs_buf + 1.0);
    if (!FiniteRect(q)) {
      return false;
    }
    for (Id peer : grid.Query(q)) {
      if (peer == ignore_u || peer == ignore_v) continue;
      const auto rit = final_rects->find(peer);
      const Rect obs = (rit != final_rects->end()) ? rit->second.Pad(obs_buf)
                                                   : grid_boxes.at(peer);
      if (Crosses(a, b, obs)) {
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
    if (grid_boxes.count(bid)) {
      grid.Remove(bid);
      grid_boxes.erase(bid);
    }
    const Rect pr = padded_rect(bid, new_r);
    if (FiniteRect(pr)) {
      grid.Insert(bid, pr, /*allow_overflow=*/true);
      grid_boxes.emplace(bid, pr);
    }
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
      if (found && best_straight_clear > 0 &&
          (std::abs(chosen.l - orig_r.l) > 1e-9 ||
           std::abs(chosen.t - orig_r.t) > 1e-9)) {
        commit_rect(bid, chosen);
        any_moved = true;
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
      if (found && best_straight_clear > 0 &&
          (std::abs(chosen.l - orig_r.l) > 1e-9 ||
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

    const bool h_outward = (h_dir == kRight && pv_end.x >= ph.x + stub_dist) ||
                           (h_dir == kLeft && pv_end.x <= ph.x - stub_dist);
    const bool v_outward = (v_dir == kUp && pv_end.y >= ph.y + stub_dist) ||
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
      const double min_t =
          (v_dir == kUp) ? (ph.y + stub_dist) : (pv_end.y + stub_dist);
      const double max_t = (v_dir == kUp) ? (pv_end.y - ht - stub_dist)
                                          : (ph.y - ht - stub_dist);
      const double relaxed_min_t =
          (v_dir == kUp) ? (ph.y + obs_buf + 2.0) : (pv_end.y + obs_buf + 2.0);
      const double relaxed_max_t = (v_dir == kUp)
                                       ? (pv_end.y - ht - obs_buf - 2.0)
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
        Rect cand = make_aligned_rect_x(Rect{orig_r.l, ct, orig_r.r, ct + ht},
                                        *self_to_v, pv_end.x);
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
      const double min_l =
          (h_dir == kRight) ? (ph.x + stub_dist) : (pv_end.x + stub_dist);
      const double max_l = (h_dir == kRight) ? (pv_end.x - w - stub_dist)
                                             : (ph.x - w - stub_dist);
      const double relaxed_min_l = (h_dir == kRight)
                                       ? (ph.x + obs_buf + 2.0)
                                       : (pv_end.x + obs_buf + 2.0);
      const double relaxed_max_l = (h_dir == kRight)
                                       ? (pv_end.x - w - obs_buf - 2.0)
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
        Rect cand = make_aligned_rect_y(Rect{cl, orig_r.t, cl + w, orig_r.b},
                                        *self_to_h, ph.y);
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
    if (!self_pin || pbit == working_blocks.end() ||
        prit == final_rects->end()) {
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

    const bool h_opposing = (sd == kRight && pd == kLeft && pb.x > pa.x) ||
                            (sd == kLeft && pd == kRight && pb.x < pa.x);
    const bool v_opposing = (sd == kDown && pd == kUp && pb.y > pa.y) ||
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

}  // namespace electrical_detail
}  // namespace localroute
