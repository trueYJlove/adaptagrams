#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas_geometry;

void CanvasWidget::ComputePreserveAlignmentBaseline(localroute::Id block_id) {
  preserve_align_blocks_.clear();
  preserve_align_conns_.clear();
  const auto& view = ActiveView();
  const auto bit = view.all_blocks().find(block_id);
  if (bit == view.all_blocks().end()) {
    return;
  }
  // R2024a+ Preserve Alignment activates for blocks with >= 3 total pins and
  // propagates straight-line alignment to directly connected 1-2 port blocks.
  if (bit->second.pins.size() < 3) {
    return;
  }
  const auto find_pin = [](const localroute::Block& b, localroute::Id pid)
      -> const localroute::Pin* {
    for (const auto& p : b.pins) {
      if (p.id == pid) return &p;
    }
    return nullptr;
  };
  const auto& all_conns = view.all_conns();
  const auto& all_blocks = view.all_blocks();
  const auto& all_routes = view.all_routes();
  const CanvasBlockState* self_vis = canvas_model_.FindBlock(block_id);
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto cit = all_conns.find(cid);
    if (cit == all_conns.end() || cit->second.src == cit->second.dst) continue;
    const localroute::Conn& c = cit->second;
    const CanvasSignalState* sig = canvas_model_.FindSignal(cid);
    if (sig && (sig->type == SignalType::kPhysical ||
                sig->domain != PhysicalDomain::kNone)) {
      continue;
    }
    // Exclude branched signals (>1 outgoing conn sharing the same (src, sp)).
    int branch_fanout = 0;
    for (localroute::Id scid : view.adjacent_conns(c.src)) {
      const auto scit = all_conns.find(scid);
      if (scit != all_conns.end() && scit->second.src == c.src &&
          scit->second.sp == c.sp) {
        ++branch_fanout;
        if (branch_fanout > 1) break;
      }
    }
    if (branch_fanout > 1) continue;

    const bool is_src = (c.src == block_id);
    const localroute::Id peer_id = is_src ? c.dst : c.src;
    if (drag_initial_rects_.count(peer_id)) continue;
    const auto pit = all_blocks.find(peer_id);
    if (pit == all_blocks.end()) continue;
    const localroute::Block& peer = pit->second;
    if (peer.pins.empty() || peer.pins.size() > 2) continue;
    const CanvasBlockState* peer_vis = canvas_model_.FindBlock(peer_id);
    if ((self_vis && self_vis->domain != PhysicalDomain::kNone) ||
        (peer_vis && peer_vis->domain != PhysicalDomain::kNone)) {
      continue;
    }

    const localroute::Pin* self_pin =
        find_pin(bit->second, is_src ? c.sp : c.dp);
    const localroute::Pin* peer_pin = find_pin(peer, is_src ? c.dp : c.sp);
    if (!self_pin || !peer_pin) continue;

    // Verify actual route is a short straight orthogonal segment.
    const auto rit = all_routes.find(cid);
    if (rit == all_routes.end() || rit->second.points.size() < 2) continue;
    const localroute::Point p_self =
        PinPos(bit->second, is_src ? c.sp : c.dp);
    const localroute::Point p_peer = PinPos(peer, is_src ? c.dp : c.sp);
    const bool horiz_pins =
        (self_pin->dirs & (localroute::kLeft | localroute::kRight)) &&
        (peer_pin->dirs & (localroute::kLeft | localroute::kRight));
    const bool vert_pins =
        (self_pin->dirs & (localroute::kUp | localroute::kDown)) &&
        (peer_pin->dirs & (localroute::kUp | localroute::kDown));
    const bool straight_h =
        horiz_pins && std::abs(p_self.y - p_peer.y) <= 1.5;
    const bool straight_v =
        vert_pins && std::abs(p_self.x - p_peer.x) <= 1.5;
    if (!straight_h && !straight_v) continue;

    bool route_collinear = true;
    for (const localroute::Point& pt : rit->second.points) {
      if (straight_h && std::abs(pt.y - p_self.y) > 1.5) {
        route_collinear = false;
        break;
      }
      if (straight_v && std::abs(pt.x - p_self.x) > 1.5) {
        route_collinear = false;
        break;
      }
    }
    if (!route_collinear) continue;

    preserve_align_blocks_.emplace(peer_id, peer.rect);
    preserve_align_conns_.insert(cid);
  }
}

void CanvasWidget::UpdatePreserveAlignmentMoves(
    double dx, double dy,
    std::vector<std::pair<localroute::Id, localroute::Rect>>* moves) {
  if (!moves || drag_initial_rects_.size() != 1 || space_pressed_) return;
  const auto& view = ActiveView();
  const localroute::Id primary_id = drag_initial_rects_.begin()->first;
  const auto primary_it = view.all_blocks().find(primary_id);
  const auto init_primary_it = drag_initial_rects_.find(primary_id);
  if (primary_it == view.all_blocks().end() ||
      init_primary_it == drag_initial_rects_.end()) {
    return;
  }
  const localroute::Block& primary_blk = primary_it->second;
  const localroute::Rect& init_primary_rect = init_primary_it->second;
  const localroute::Rect moved_primary_rect{
      init_primary_rect.l + dx, init_primary_rect.t + dy,
      init_primary_rect.r + dx, init_primary_rect.b + dy};
  const auto& all_conns = view.all_conns();
  const auto& all_blocks = view.all_blocks();
  const auto find_pin = [](const localroute::Block& b, localroute::Id pid)
      -> const localroute::Pin* {
    for (const auto& p : b.pins) {
      if (p.id == pid) return &p;
    }
    return nullptr;
  };

  // R2025a semantics: if a primary block (>= 3 pins) is dragged until a
  // previously bent 1-2 port wire straightens out, latch that peer for the
  // remainder of the drag so it stays straight.
  if (primary_blk.pins.size() >= 3 &&
      (std::abs(dx) > 1e-6 || std::abs(dy) > 1e-6)) {
    const CanvasBlockState* self_vis = canvas_model_.FindBlock(primary_id);
    for (localroute::Id cid : view.adjacent_conns(primary_id)) {
      if (preserve_align_conns_.count(cid)) continue;
      const auto cit = all_conns.find(cid);
      if (cit == all_conns.end() || cit->second.src == cit->second.dst) continue;
      const localroute::Conn& c = cit->second;
      const CanvasSignalState* sig = canvas_model_.FindSignal(cid);
      if (sig && (sig->type == SignalType::kPhysical ||
                  sig->domain != PhysicalDomain::kNone)) {
        continue;
      }
      int branch_fanout = 0;
      for (localroute::Id scid : view.adjacent_conns(c.src)) {
        const auto scit = all_conns.find(scid);
        if (scit != all_conns.end() && scit->second.src == c.src &&
            scit->second.sp == c.sp) {
          ++branch_fanout;
          if (branch_fanout > 1) break;
        }
      }
      if (branch_fanout > 1) continue;

      const bool is_src = (c.src == primary_id);
      const localroute::Id peer_id = is_src ? c.dst : c.src;
      if (drag_initial_rects_.count(peer_id)) continue;
      const auto pit = all_blocks.find(peer_id);
      if (pit == all_blocks.end()) continue;
      const localroute::Block& peer = pit->second;
      if (peer.pins.empty() || peer.pins.size() > 2) continue;
      const CanvasBlockState* peer_vis = canvas_model_.FindBlock(peer_id);
      if ((self_vis && self_vis->domain != PhysicalDomain::kNone) ||
          (peer_vis && peer_vis->domain != PhysicalDomain::kNone)) {
        continue;
      }
      const localroute::Pin* my_pin =
          find_pin(primary_blk, is_src ? c.sp : c.dp);
      const localroute::Pin* peer_pin = find_pin(peer, is_src ? c.dp : c.sp);
      if (!my_pin || !peer_pin) continue;

      const localroute::Point p_cur_primary =
          PinPos({primary_id, moved_primary_rect, primary_blk.pins},
                 is_src ? c.sp : c.dp);
      const localroute::Point p_cur_peer =
          PinPos(peer, is_src ? c.dp : c.sp);
      const bool straight_h =
          (my_pin->dirs & (localroute::kLeft | localroute::kRight)) &&
          (peer_pin->dirs & (localroute::kLeft | localroute::kRight)) &&
          std::abs(p_cur_primary.y - p_cur_peer.y) <= 1.5;
      const bool straight_v =
          (my_pin->dirs & (localroute::kUp | localroute::kDown)) &&
          (peer_pin->dirs & (localroute::kUp | localroute::kDown)) &&
          std::abs(p_cur_primary.x - p_cur_peer.x) <= 1.5;
      if (!straight_h && !straight_v) continue;

      preserve_align_blocks_.emplace(peer_id, peer.rect);
      preserve_align_conns_.insert(cid);
    }
  }

  if (preserve_align_blocks_.empty()) return;

  for (const auto& kv : preserve_align_blocks_) {
    const localroute::Id peer_id = kv.first;
    const auto pit = all_blocks.find(peer_id);
    if (pit == all_blocks.end()) continue;
    const localroute::Rect& init_peer_rect = kv.second;
    double peer_dx = 0.0;
    double peer_dy = 0.0;
    for (localroute::Id cid : preserve_align_conns_) {
      const auto cit = all_conns.find(cid);
      if (cit == all_conns.end()) continue;
      const localroute::Conn& c = cit->second;
      if (c.src != peer_id && c.dst != peer_id) continue;
      const bool primary_is_src = (c.src == primary_id);
      const localroute::Pin* my_pin =
          find_pin(primary_blk, primary_is_src ? c.sp : c.dp);
      const localroute::Pin* peer_pin =
          find_pin(pit->second, primary_is_src ? c.dp : c.sp);
      const localroute::Point p_cur_primary = PinPos(
          {primary_id, moved_primary_rect, primary_blk.pins},
          primary_is_src ? c.sp : c.dp);
      const localroute::Point p_init_peer =
          PinPos({peer_id, init_peer_rect, pit->second.pins},
                 primary_is_src ? c.dp : c.sp);
      const bool horiz_pins =
          my_pin && peer_pin &&
          (my_pin->dirs & (localroute::kLeft | localroute::kRight)) &&
          (peer_pin->dirs & (localroute::kLeft | localroute::kRight));
      const bool vert_pins =
          my_pin && peer_pin &&
          (my_pin->dirs & (localroute::kUp | localroute::kDown)) &&
          (peer_pin->dirs & (localroute::kUp | localroute::kDown));
      if (horiz_pins) {
        peer_dy = p_cur_primary.y - p_init_peer.y;
      } else if (vert_pins) {
        peer_dx = p_cur_primary.x - p_init_peer.x;
      }
    }
    const localroute::Rect next_r{init_peer_rect.l + peer_dx,
                                  init_peer_rect.t + peer_dy,
                                  init_peer_rect.r + peer_dx,
                                  init_peer_rect.b + peer_dy};
    moves->emplace_back(peer_id, next_r);
  }
}

void CanvasWidget::ComputeBlockDragSnapping(double* dx, double* dy,
                                            bool skip_guides,
                                            bool /*preserve_alignment*/) {
  active_guides_.clear();
  if (drag_initial_rects_.size() != 1) {
    has_snap_x_lock_ = false;
    has_snap_y_lock_ = false;
    return;
  }

  const auto& view = ActiveView();
  const localroute::Id bid = drag_initial_rects_.begin()->first;
  const localroute::Rect init_r = drag_initial_rects_.begin()->second;
  const localroute::Block& blk = view.block(bid);

  if (skip_guides) {
    // Tier 4 only? Holding Alt skips Tiers 1-3 (and lets user place smoothly).
    has_snap_x_lock_ = false;
    has_snap_y_lock_ = false;
    return;
  }

  const double raw_l = init_r.l + *dx;
  const double raw_t = init_r.t + *dy;
  const double bw = init_r.r - init_r.l;
  const double bh = init_r.b - init_r.t;
  const localroute::Rect raw_r{raw_l, raw_t, raw_l + bw, raw_t + bh};

  const double inv_zoom = 1.0 / std::max(zoom_, 0.25);
  const double hyst = interaction_config_.snap_hysteresis_px * inv_zoom;
  double best_dx = 0.0;
  double best_dy = 0.0;
  double best_dx_err = std::numeric_limits<double>::max();
  double best_dy_err = std::numeric_limits<double>::max();
  bool found_x = false;
  bool found_y = false;
  SmartGuideLine guide_x{};
  SmartGuideLine guide_y{};

  const auto find_pin = [](const localroute::Block& b,
                           localroute::Id pid) -> const localroute::Pin* {
    for (const auto& p : b.pins) {
      if (p.id == pid) return &p;
    }
    return nullptr;
  };
  const auto pin_at_rect = [](localroute::Rect r,
                              const localroute::Pin& p) -> localroute::Point {
    return {p.x == 1.0 ? r.r : r.l + p.x * (r.r - r.l),
            p.y == 1.0 ? r.b : r.t + p.y * (r.b - r.t)};
  };

  // Tier 1 (Highest): Connected port horizontal/vertical straight-line snap.
  const double port_tol =
      interaction_config_.port_alignment_tolerance_px * inv_zoom +
      (has_snap_x_lock_ || has_snap_y_lock_ ? hyst : 0.0);
  for (localroute::Id cid : view.adjacent_conns(bid)) {
    const auto cit = view.all_conns().find(cid);
    if (cit == view.all_conns().end() || cit->second.src == cit->second.dst) {
      continue;
    }
    const localroute::Conn& c = cit->second;
    const bool is_src = (c.src == bid);
    const localroute::Pin* my_pin = find_pin(blk, is_src ? c.sp : c.dp);
    const auto peer_it = view.all_blocks().find(is_src ? c.dst : c.src);
    if (peer_it == view.all_blocks().end()) continue;
    const localroute::Block& peer_blk = peer_it->second;
    const localroute::Pin* peer_pin =
        find_pin(peer_blk, is_src ? c.dp : c.sp);
    if (!my_pin || !peer_pin) continue;
    const localroute::Point my_pt = pin_at_rect(raw_r, *my_pin);
    const localroute::Point peer_pt = pin_at_rect(peer_blk.rect, *peer_pin);
    if ((my_pin->dirs & (localroute::kLeft | localroute::kRight)) &&
        (peer_pin->dirs & (localroute::kLeft | localroute::kRight))) {
      const double err = std::abs(my_pt.y - peer_pt.y);
      if (err <= port_tol && err < best_dy_err) {
        best_dy_err = err;
        best_dy = peer_pt.y - my_pt.y;
        found_y = true;
        guide_y = {false, peer_pt.y, std::min(my_pt.x, peer_pt.x) - 28.0,
                   std::max(my_pt.x, peer_pt.x) + 28.0, false};
      }
    }
    if ((my_pin->dirs & (localroute::kUp | localroute::kDown)) &&
        (peer_pin->dirs & (localroute::kUp | localroute::kDown))) {
      const double err = std::abs(my_pt.x - peer_pt.x);
      if (err <= port_tol && err < best_dx_err) {
        best_dx_err = err;
        best_dx = peer_pt.x - my_pt.x;
        found_x = true;
        guide_x = {true, peer_pt.x, std::min(my_pt.y, peer_pt.y) - 28.0,
                   std::max(my_pt.y, peer_pt.y) + 28.0, false};
      }
    }
  }

  // Tier 2: Nearby peer block outer edges & centerlines Smart Guides.
  const localroute::Rect query_box{raw_r.l - 420.0, raw_r.t - 420.0,
                                   raw_r.r + 420.0, raw_r.b + 420.0};
  const std::vector<localroute::Id> neighbors = view.QueryBlocks(query_box);
  const double guide_tol =
      interaction_config_.smart_guide_tolerance_px * inv_zoom;
  const double my_cx = (raw_r.l + raw_r.r) * 0.5;
  const double my_cy = (raw_r.t + raw_r.b) * 0.5;

  const bool tier1_found_x = found_x;
  const bool tier1_found_y = found_y;
  std::vector<localroute::Rect> peer_rects;
  peer_rects.reserve(neighbors.size());
  const auto& all_blocks = view.all_blocks();
  for (localroute::Id nid : neighbors) {
    if (nid == bid || preserve_align_blocks_.count(nid)) continue;
    const auto nit = all_blocks.find(nid);
    if (nit == all_blocks.end()) continue;
    const localroute::Rect& pr = nit->second.rect;
    peer_rects.push_back(pr);
    const double pr_cx = (pr.l + pr.r) * 0.5;
    const double pr_cy = (pr.t + pr.b) * 0.5;
    if (!tier1_found_x) {
      const double x_pairs[3][2] = {{raw_r.l, pr.l}, {my_cx, pr_cx}, {raw_r.r, pr.r}};
      for (int i = 0; i < 3; ++i) {
        const double err = std::abs(x_pairs[i][0] - x_pairs[i][1]);
        if (err <= guide_tol && err < best_dx_err) {
          best_dx_err = err;
          best_dx = x_pairs[i][1] - x_pairs[i][0];
          found_x = true;
          guide_x = {true, x_pairs[i][1], std::min(raw_r.t, pr.t) - 18.0,
                     std::max(raw_r.b, pr.b) + 18.0, false};
        }
      }
    }
    if (!tier1_found_y) {
      const double y_pairs[3][2] = {{raw_r.t, pr.t}, {my_cy, pr_cy}, {raw_r.b, pr.b}};
      for (int i = 0; i < 3; ++i) {
        const double err = std::abs(y_pairs[i][0] - y_pairs[i][1]);
        if (err <= guide_tol && err < best_dy_err) {
          best_dy_err = err;
          best_dy = y_pairs[i][1] - y_pairs[i][0];
          found_y = true;
          guide_y = {false, y_pairs[i][1], std::min(raw_r.l, pr.l) - 18.0,
                     std::max(raw_r.r, pr.r) + 18.0, false};
        }
      }
    }
  }

  // Tier 3: Equal-spacing guides across >= 3 blocks in row or column.
  const double eq_tol =
      interaction_config_.equal_spacing_tolerance_px * inv_zoom;
  if (!found_x && peer_rects.size() >= 2) {
    std::vector<localroute::Rect> row_peers;
    for (const auto& pr : peer_rects) {
      if (std::max(raw_r.t, pr.t) <= std::min(raw_r.b, pr.b) + 16.0) {
        row_peers.push_back(pr);
      }
    }
    if (row_peers.size() >= 2) {
      std::sort(row_peers.begin(), row_peers.end(),
                [](const localroute::Rect& a, const localroute::Rect& b) {
                  return a.l < b.l;
                });
      for (std::size_t i = 0; i + 1 < row_peers.size(); ++i) {
        const double gap = row_peers[i + 1].l - row_peers[i].r;
        if (gap <= 2.0) continue;
        // Case A: dragged block placed to the right of row_peers[i+1] at same gap
        const double target_l_right = row_peers[i + 1].r + gap;
        const double err_r = std::abs(raw_r.l - target_l_right);
        if (err_r <= eq_tol && err_r < best_dx_err) {
          best_dx_err = err_r;
          best_dx = target_l_right - raw_r.l;
          found_x = true;
          const double y_mid = (raw_r.t + raw_r.b) * 0.5;
          guide_x = {false, y_mid, row_peers[i].r, target_l_right, true};
        }
        // Case B: dragged block centered in middle between row_peers[i] & [i+1]
        const double mid_target_l =
            (row_peers[i].r + row_peers[i + 1].l - bw) * 0.5;
        const double err_m = std::abs(raw_r.l - mid_target_l);
        if (err_m <= eq_tol && err_m < best_dx_err &&
            row_peers[i + 1].l - row_peers[i].r > bw + 6.0) {
          best_dx_err = err_m;
          best_dx = mid_target_l - raw_r.l;
          found_x = true;
          const double y_mid = (raw_r.t + raw_r.b) * 0.5;
          guide_x = {false, y_mid, row_peers[i].r, row_peers[i + 1].l, true};
        }
      }
    }
  }
  if (!found_y && peer_rects.size() >= 2) {
    std::vector<localroute::Rect> col_peers;
    for (const auto& pr : peer_rects) {
      if (std::max(raw_r.l, pr.l) <= std::min(raw_r.r, pr.r) + 16.0) {
        col_peers.push_back(pr);
      }
    }
    if (col_peers.size() >= 2) {
      std::sort(col_peers.begin(), col_peers.end(),
                [](const localroute::Rect& a, const localroute::Rect& b) {
                  return a.t < b.t;
                });
      for (std::size_t i = 0; i + 1 < col_peers.size(); ++i) {
        const double gap = col_peers[i + 1].t - col_peers[i].b;
        if (gap <= 2.0) continue;
        const double target_t_below = col_peers[i + 1].b + gap;
        const double err_b = std::abs(raw_r.t - target_t_below);
        if (err_b <= eq_tol && err_b < best_dy_err) {
          best_dy_err = err_b;
          best_dy = target_t_below - raw_r.t;
          found_y = true;
          const double x_mid = (raw_r.l + raw_r.r) * 0.5;
          guide_y = {true, x_mid, col_peers[i].b, target_t_below, true};
        }
      }
    }
  }

  // Tier 4 (Fallback): Implicit logical grid (5px movement step).
  const double grid = interaction_config_.implicit_grid_world_px;
  if (found_x) {
    *dx += best_dx;
    has_snap_x_lock_ = true;
    active_guides_.push_back(guide_x);
  } else {
    has_snap_x_lock_ = false;
    if (grid > 0.0) {
      *dx = std::round(*dx / grid) * grid;
    }
  }
  if (found_y) {
    *dy += best_dy;
    has_snap_y_lock_ = true;
    active_guides_.push_back(guide_y);
  } else {
    has_snap_y_lock_ = false;
    if (grid > 0.0) {
      *dy = std::round(*dy / grid) * grid;
    }
  }
}

void CanvasWidget::UpdateSplitAndPreconnectPreview(
    const localroute::Rect& raw_rect) {
  split_preview_ = SplitTargetPreview{};
  preconnect_preview_ = PreconnectPreview{};
  if (drag_initial_rects_.size() != 1) return;
  const localroute::Id bid = drag_initial_rects_.begin()->first;
  const auto& view = ActiveView();
  const auto bit = view.all_blocks().find(bid);
  if (bit == view.all_blocks().end()) return;
  const localroute::Block& blk = bit->second;

  // 1) Block-on-wire split preview (requires unconnected block with >=1 in &
  //    >=1 out port and an orthogonal target segment).
  bool has_in = false;
  bool has_out = false;
  for (const localroute::Pin& p : blk.pins) {
    if (IsInputPinSide(ClassifyPinSide(p))) has_in = true;
    else has_out = true;
  }
  if (has_in && has_out && view.adjacent_conns(bid).empty()) {
    const auto& routes = view.all_routes();
    const auto& conns = view.all_conns();
    for (localroute::Id cid : route_spatial_index_.Query(raw_rect)) {
      const auto cit = conns.find(cid);
      if (cit == conns.end() || cit->second.src == cit->second.dst) continue;
      const auto rit = routes.find(cid);
      if (rit == routes.end() || rit->second.points.size() < 2) continue;
      const auto& pts = rit->second.points;
      for (std::size_t j = 0; j + 1 < pts.size(); ++j) {
        const localroute::Point& a = pts[j];
        const localroute::Point& b = pts[j + 1];
        const bool horiz = std::abs(a.y - b.y) <= 1e-4;
        const bool vert = std::abs(a.x - b.x) <= 1e-4;
        if (!horiz && !vert) continue;
        if (!SegmentIntersectsRect(a, b, raw_rect)) continue;
        split_preview_.active = true;
        split_preview_.conn_id = cid;
        split_preview_.seg_index = j;
        split_preview_.horizontal_flow = horiz;
        if (horiz) {
          split_preview_.target_turns = (b.x >= a.x) ? 0 : 2;
        } else {
          split_preview_.target_turns = (b.y >= a.y) ? 1 : 3;
        }
        return;
      }
    }
  }

  // 2) Near-block pre-connect preview (within preconnect_tolerance_px).
  const double tol =
      interaction_config_.preconnect_tolerance_px / std::max(zoom_, 0.25);
  const localroute::Rect search_r{raw_rect.l - tol - 16.0,
                                  raw_rect.t - tol - 16.0,
                                  raw_rect.r + tol + 16.0,
                                  raw_rect.b + tol + 16.0};
  const std::vector<localroute::Id> peers = view.QueryBlocks(search_r);
  const auto& all_blocks = view.all_blocks();
  const auto pin_at = [](const localroute::Rect& r, const localroute::Pin& p) {
    return localroute::Point{p.x == 1.0 ? r.r : r.l + p.x * (r.r - r.l),
                             p.y == 1.0 ? r.b : r.t + p.y * (r.b - r.t)};
  };
  double best_d2 = tol * tol;
  for (const localroute::Pin& mp : blk.pins) {
    if (IsPinConnected(bid, mp.id)) continue;
    const bool mp_in = IsInputPinSide(ClassifyPinSide(mp));
    const localroute::Point mpt = pin_at(raw_rect, mp);
    for (localroute::Id pid : peers) {
      if (pid == bid) continue;
      const auto pit = all_blocks.find(pid);
      if (pit == all_blocks.end()) continue;
      const localroute::Block& pblk = pit->second;
      for (const localroute::Pin& pp : pblk.pins) {
        if (IsPinConnected(pid, pp.id)) continue;
        const bool pp_in = IsInputPinSide(ClassifyPinSide(pp));
        if (mp_in == pp_in) continue;
        const localroute::Point ppt = pin_at(pblk.rect, pp);
        const double d2 = (mpt.x - ppt.x) * (mpt.x - ppt.x) +
                          (mpt.y - ppt.y) * (mpt.y - ppt.y);
        if (d2 <= best_d2) {
          best_d2 = d2;
          preconnect_preview_.active = true;
          preconnect_preview_.moving_pin_id = mp.id;
          preconnect_preview_.peer_block_id = pid;
          preconnect_preview_.peer_pin_id = pp.id;
          preconnect_preview_.moving_is_source = !mp_in;
          preconnect_preview_.p_moving = mpt;
          preconnect_preview_.p_peer = ppt;
        }
      }
    }
  }
}

bool CanvasWidget::CommitSplitOnWireIfActive(localroute::Id block_id,
                                              EditPayload* cmd) {
  if (!split_preview_.active || !cmd) return false;
  const auto& view = ActiveView();
  const auto cit = view.all_conns().find(split_preview_.conn_id);
  const auto bit = view.all_blocks().find(block_id);
  if (cit == view.all_conns().end() || bit == view.all_blocks().end()) {
    split_preview_ = SplitTargetPreview{};
    return false;
  }

  auto expected_dirs_for_turns = [](int turns, unsigned* in_dir,
                                    unsigned* out_dir) {
    switch (((turns % 4) + 4) % 4) {
      case 0:
        *in_dir = localroute::kLeft;
        *out_dir = localroute::kRight;
        break;
      case 1:
        *in_dir = localroute::kUp;
        *out_dir = localroute::kDown;
        break;
      case 2:
        *in_dir = localroute::kRight;
        *out_dir = localroute::kLeft;
        break;
      case 3:
      default:
        *in_dir = localroute::kDown;
        *out_dir = localroute::kUp;
        break;
    }
  };
  unsigned expected_in_dir = localroute::kLeft;
  unsigned expected_out_dir = localroute::kRight;
  expected_dirs_for_turns(split_preview_.target_turns, &expected_in_dir,
                          &expected_out_dir);

  localroute::Id in_pin = 0;
  localroute::Id out_pin = 0;
  localroute::Id fallback_in = 0;
  localroute::Id fallback_out = 0;
  int in_count = 0;
  int out_count = 0;
  for (const localroute::Pin& p : bit->second.pins) {
    if (IsInputPinSide(ClassifyPinSide(p))) {
      ++in_count;
      if (fallback_in == 0) fallback_in = p.id;
      if ((p.dirs & expected_in_dir) && in_pin == 0) in_pin = p.id;
    } else {
      ++out_count;
      if (fallback_out == 0) fallback_out = p.id;
      if ((p.dirs & expected_out_dir) && out_pin == 0) out_pin = p.id;
    }
  }
  if ((in_pin == 0 || out_pin == 0) && in_count == 1 && out_count == 1) {
    // Orient 1-in/1-out block to match target_turns along the split segment.
    const CanvasBlockState* vis = canvas_model_.FindBlock(block_id);
    const int cur_turns = vis ? (((vis->quarter_turns % 4) + 4) % 4) : 0;
    const int desired_turns = ((split_preview_.target_turns % 4) + 4) % 4;
    const int delta_turns = (desired_turns - cur_turns + 4) % 4;
    if (delta_turns != 0) {
      const localroute::Block old_blk = bit->second;
      std::vector<localroute::Pin> rot_pins = old_blk.pins;
      localroute::Rect rot_rect = old_blk.rect;
      if (delta_turns % 2 == 1) {
        const double cx = (old_blk.rect.l + old_blk.rect.r) * 0.5;
        const double cy = (old_blk.rect.t + old_blk.rect.b) * 0.5;
        const double w = old_blk.rect.b - old_blk.rect.t;
        const double h = old_blk.rect.r - old_blk.rect.l;
        rot_rect = {cx - w * 0.5, cy - h * 0.5, cx + w * 0.5, cy + h * 0.5};
      }
      auto rot_dirs_cw = [](unsigned dirs) {
        unsigned r = 0;
        if (dirs & localroute::kUp) r |= localroute::kRight;
        if (dirs & localroute::kRight) r |= localroute::kDown;
        if (dirs & localroute::kDown) r |= localroute::kLeft;
        if (dirs & localroute::kLeft) r |= localroute::kUp;
        return r;
      };
      for (localroute::Pin& pin : rot_pins) {
        for (int t = 0; t < delta_turns; ++t) {
          const double x = pin.x;
          pin.x = 1.0 - pin.y;
          pin.y = x;
          pin.dirs = rot_dirs_cw(pin.dirs);
        }
      }
      if (mode_ == RouteMode::kSync && sync_router_) {
        (void)sync_router_->UpdateBlockPins(block_id, rot_rect, rot_pins);
      } else if (mode_ == RouteMode::kAsync && async_router_) {
        (void)async_router_->UpdateBlockPins(block_id, rot_rect, rot_pins);
      }
      if (CanvasBlockState* mut_vis = canvas_model_.FindBlock(block_id)) {
        cmd->has_block_visual = true;
        cmd->old_block_visual = *mut_vis;
        mut_vis->quarter_turns = desired_turns;
        cmd->new_block_visual = *mut_vis;
      }
      cmd->pin_block_id = block_id;
      cmd->old_rect = old_blk.rect;
      cmd->new_rect = rot_rect;
      cmd->old_pins = old_blk.pins;
      cmd->new_pins = rot_pins;
      for (auto& ar : cmd->after_rects) {
        if (ar.first == block_id) ar.second = rot_rect;
      }
      in_pin = fallback_in;
      out_pin = fallback_out;
    }
  }
  if (in_pin == 0) in_pin = fallback_in;
  if (out_pin == 0) out_pin = fallback_out;
  if (in_pin == 0 || out_pin == 0) {
    split_preview_ = SplitTargetPreview{};
    return false;
  }

  const localroute::Conn orig = cit->second;
  if (const auto rit = view.all_routes().find(orig.id);
      rit != view.all_routes().end()) {
    cmd->before_routes.emplace_back(orig.id, rit->second);
  }
  if (const CanvasSignalState* vis = canvas_model_.FindSignal(orig.id)) {
    cmd->signal_visuals.emplace_back(orig.id, *vis);
  }
  cmd->conns.push_back(orig);
  RemoveConnectorIncremental(orig.id);

  const localroute::Conn c1{next_conn_id_++, orig.src, orig.sp, block_id,
                            in_pin};
  const localroute::Conn c2{next_conn_id_++, block_id, out_pin, orig.dst,
                            orig.dp};
  AddConnectorIncremental(c1);
  AddConnectorIncremental(c2);
  cmd->added_conns.push_back(c1);
  cmd->added_conns.push_back(c2);
  for (const localroute::Conn& added : {c1, c2}) {
    if (const CanvasSignalState* vis = canvas_model_.FindSignal(added.id)) {
      cmd->added_signal_visuals.emplace_back(added.id, *vis);
    }
    if (const auto rit = ActiveView().all_routes().find(added.id);
        rit != ActiveView().all_routes().end() &&
        rit->second.status != localroute::Status::kPending) {
      cmd->after_routes.emplace_back(added.id, rit->second);
    }
  }
  split_preview_ = SplitTargetPreview{};
  return true;
}

bool CanvasWidget::CommitPreconnectIfActive(localroute::Id block_id,
                                            EditPayload* cmd) {
  if (!preconnect_preview_.active || !cmd) return false;
  const localroute::Conn conn =
      preconnect_preview_.moving_is_source
          ? localroute::Conn{next_conn_id_++, block_id,
                             preconnect_preview_.moving_pin_id,
                             preconnect_preview_.peer_block_id,
                             preconnect_preview_.peer_pin_id}
          : localroute::Conn{next_conn_id_++, preconnect_preview_.peer_block_id,
                             preconnect_preview_.peer_pin_id, block_id,
                             preconnect_preview_.moving_pin_id};
  AddConnectorIncremental(conn);
  cmd->added_conns.push_back(conn);
  if (const CanvasSignalState* vis = canvas_model_.FindSignal(conn.id)) {
    cmd->added_signal_visuals.emplace_back(conn.id, *vis);
  }
  if (const auto rit = ActiveView().all_routes().find(conn.id);
      rit != ActiveView().all_routes().end() &&
      rit->second.status != localroute::Status::kPending) {
    cmd->after_routes.emplace_back(conn.id, rit->second);
  }
  preconnect_preview_ = PreconnectPreview{};
  return true;
}
