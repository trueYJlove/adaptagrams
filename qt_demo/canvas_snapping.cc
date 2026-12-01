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
  const auto& all_conns = view.all_conns();
  const auto& all_blocks = view.all_blocks();
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto cit = all_conns.find(cid);
    if (cit == all_conns.end() || cit->second.src == cit->second.dst) continue;
    const localroute::Conn& c = cit->second;
    const bool is_src = (c.src == block_id);
    const localroute::Id peer_id = is_src ? c.dst : c.src;
    if (drag_initial_rects_.count(peer_id)) continue;
    const auto pit = all_blocks.find(peer_id);
    if (pit == all_blocks.end()) continue;
    const localroute::Block& peer = pit->second;
    if (peer.pins.empty() || peer.pins.size() > 2) continue;
    // Check if the current route is straight (2 collinear points H or V).
    const localroute::Point p_self =
        PinPos(bit->second, is_src ? c.sp : c.dp);
    const localroute::Point p_peer = PinPos(peer, is_src ? c.dp : c.sp);
    const bool straight_h = std::abs(p_self.y - p_peer.y) <= 1.5;
    const bool straight_v = std::abs(p_self.x - p_peer.x) <= 1.5;
    if (!straight_h && !straight_v) continue;

    preserve_align_blocks_.emplace(peer_id, peer.rect);
    preserve_align_conns_.insert(cid);
  }
}

void CanvasWidget::UpdatePreserveAlignmentMoves(
    double dx, double dy,
    std::vector<std::pair<localroute::Id, localroute::Rect>>* moves) {
  if (preserve_align_blocks_.empty() || !moves) return;
  const auto& view = ActiveView();
  if (drag_initial_rects_.size() != 1) return;
  const localroute::Id primary_id = drag_initial_rects_.begin()->first;
  const localroute::Block& primary_blk = view.block(primary_id);
  const auto& all_conns = view.all_conns();

  for (const auto& kv : preserve_align_blocks_) {
    const localroute::Id peer_id = kv.first;
    const localroute::Rect& init_peer_rect = kv.second;
    double peer_dx = 0.0;
    double peer_dy = 0.0;
    for (localroute::Id cid : preserve_align_conns_) {
      const auto cit = all_conns.find(cid);
      if (cit == all_conns.end()) continue;
      const localroute::Conn& c = cit->second;
      if (c.src != peer_id && c.dst != peer_id) continue;
      const bool primary_is_src = (c.src == primary_id);
      const localroute::Point p_init_primary = PinPos(
          {primary_id, drag_initial_rects_.at(primary_id), primary_blk.pins},
          primary_is_src ? c.sp : c.dp);
      const localroute::Point p_init_peer =
          PinPos({peer_id, init_peer_rect, view.block(peer_id).pins},
                 primary_is_src ? c.dp : c.sp);
      if (std::abs(p_init_primary.y - p_init_peer.y) <= 1.5) {
        peer_dy = dy;
      } else if (std::abs(p_init_primary.x - p_init_peer.x) <= 1.5) {
        peer_dx = dx;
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

  const double hyst = interaction_config_.snap_hysteresis_px;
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
      interaction_config_.port_alignment_tolerance_px +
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
  const double guide_tol = interaction_config_.smart_guide_tolerance_px;
  const double my_cx = (raw_r.l + raw_r.r) * 0.5;
  const double my_cy = (raw_r.t + raw_r.b) * 0.5;

  std::vector<localroute::Rect> peer_rects;
  peer_rects.reserve(neighbors.size());
  for (localroute::Id nid : neighbors) {
    if (nid == bid || preserve_align_blocks_.count(nid)) continue;
    const localroute::Rect& pr = view.block(nid).rect;
    peer_rects.push_back(pr);
    const double pr_cx = (pr.l + pr.r) * 0.5;
    const double pr_cy = (pr.t + pr.b) * 0.5;
    if (!found_x) {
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
    if (!found_y) {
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
  const double eq_tol = interaction_config_.equal_spacing_tolerance_px;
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
    snapped_lock_x_ = *dx;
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
    snapped_lock_y_ = *dy;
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
  //    >=1 out port).
  bool has_in = false;
  bool has_out = false;
  for (const localroute::Pin& p : blk.pins) {
    if (IsInputPinSide(ClassifyPinSide(p))) has_in = true;
    else has_out = true;
  }
  if (has_in && has_out && view.adjacent_conns(bid).empty()) {
    const QPointF center((raw_rect.l + raw_rect.r) * 0.5,
                         (raw_rect.t + raw_rect.b) * 0.5);
    const auto& routes = view.all_routes();
    for (const auto& entry : route_cache_) {
      if (!entry.bounds.Intersects(raw_rect)) continue;
      const auto rit = routes.find(entry.id);
      if (rit == routes.end() || rit->second.points.size() < 2) continue;
      const auto& pts = rit->second.points;
      for (std::size_t j = 0; j + 1 < pts.size(); ++j) {
        const localroute::Point& a = pts[j];
        const localroute::Point& b = pts[j + 1];
        if (!SegmentIntersectsRect(a, b, raw_rect)) continue;
        const bool horiz = std::abs(a.y - b.y) <= 1e-4;
        split_preview_.active = true;
        split_preview_.conn_id = entry.id;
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
    (void)center;
  }

  // 2) Near-block pre-connect preview (within preconnect_tolerance_px).
  const double tol =
      interaction_config_.preconnect_tolerance_px / std::max(zoom_, 0.25);
  const localroute::Rect search_r{raw_rect.l - tol - 16.0,
                                  raw_rect.t - tol - 16.0,
                                  raw_rect.r + tol + 16.0,
                                  raw_rect.b + tol + 16.0};
  const std::vector<localroute::Id> peers = view.QueryBlocks(search_r);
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
      const localroute::Block& pblk = view.block(pid);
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

  localroute::Id in_pin = 0;
  localroute::Id out_pin = 0;
  for (const localroute::Pin& p : bit->second.pins) {
    if (IsInputPinSide(ClassifyPinSide(p)) && in_pin == 0) in_pin = p.id;
    if (!IsInputPinSide(ClassifyPinSide(p)) && out_pin == 0) out_pin = p.id;
  }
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
