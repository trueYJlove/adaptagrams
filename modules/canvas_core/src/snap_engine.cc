// Implements 4-tier smart-guide alignment and hysteresis axis locking.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#include "canvas/core/snap_engine.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_map>

#include "canvas/core/canvas_geometry_core.h"

namespace canvas::core {
namespace {

struct AxisCandidate {
  SnapPriority priority = SnapPriority::kNone;
  double err = std::numeric_limits<double>::max();
  double delta_adjust = 0.0;
  double coord = 0.0;
  double feature_offset = 0.0;
  double acquire_tol = 0.0;
  SnapGuideLine guide{};

  bool Valid() const { return priority != SnapPriority::kNone; }
};

bool IsBetterAxisCandidate(const AxisCandidate& cand,
                           const AxisCandidate& cur) {
  if (!cand.Valid()) {
    return false;
  }
  if (!cur.Valid()) {
    return true;
  }
  const int cp = static_cast<int>(cand.priority);
  const int bp = static_cast<int>(cur.priority);
  if (cp != bp) {
    return cp > bp;
  }
  return cand.err < cur.err - 1e-9;
}

const localroute::Pin* FindPin(const localroute::Block& block,
                               localroute::Id pin_id) {
  for (const localroute::Pin& p : block.pins) {
    if (p.id == pin_id) {
      return &p;
    }
  }
  return nullptr;
}

}  // namespace

SnapResult SnapEngine::ComputeSnap(
    const localroute::Block& moving_block, double raw_dx, double raw_dy,
    const std::vector<localroute::Block>& candidates, double zoom,
    const InteractionConfig& cfg, SnapState* state,
    const std::vector<localroute::Conn>& active_conns,
    bool enable_grid_snap) const {
  SnapResult result;
  result.dx = raw_dx;
  result.dy = raw_dy;

  const double inv_zoom = 1.0 / std::max(zoom, 0.15);
  const double port_tol = cfg.port_alignment_tolerance_px * inv_zoom;
  const double guide_tol = cfg.smart_guide_tolerance_px * inv_zoom;
  const double hyst_world = cfg.snap_hysteresis_px * inv_zoom;

  const localroute::Rect init_r = moving_block.rect;
  const localroute::Rect raw_r{init_r.l + raw_dx, init_r.t + raw_dy,
                               init_r.r + raw_dx, init_r.b + raw_dy};
  const double bw = raw_r.r - raw_r.l;
  const double bh = raw_r.b - raw_r.t;
  const double my_cx = raw_r.l + bw * 0.5;
  const double my_cy = raw_r.t + bh * 0.5;

  AxisCandidate best_x;
  AxisCandidate best_y;

  auto consider_x = [&](SnapPriority prio, double err, double adjust,
                        double target_x, double feat_off, double tol,
                        double span_min, double span_max) {
    AxisCandidate c;
    c.priority = prio;
    c.err = err;
    c.delta_adjust = adjust;
    c.coord = target_x;
    c.feature_offset = feat_off;
    c.acquire_tol = tol;
    c.guide = {true, target_x, span_min, span_max, prio};
    if (IsBetterAxisCandidate(c, best_x)) {
      best_x = c;
    }
  };

  auto consider_y = [&](SnapPriority prio, double err, double adjust,
                        double target_y, double feat_off, double tol,
                        double span_min, double span_max) {
    AxisCandidate c;
    c.priority = prio;
    c.err = err;
    c.delta_adjust = adjust;
    c.coord = target_y;
    c.feature_offset = feat_off;
    c.acquire_tol = tol;
    c.guide = {false, target_y, span_min, span_max, prio};
    if (IsBetterAxisCandidate(c, best_y)) {
      best_y = c;
    }
  };

  std::unordered_map<localroute::Id, const localroute::Block*> block_by_id;
  block_by_id.reserve(candidates.size());
  for (const localroute::Block& b : candidates) {
    if (b.id != moving_block.id) {
      block_by_id.emplace(b.id, &b);
    }
  }

  auto try_pin_pair = [&](const localroute::Pin& my_pin,
                          const localroute::Block& peer_blk,
                          const localroute::Pin& peer_pin) {
    const localroute::Point my_pt = PinPosInRect(raw_r, my_pin);
    const localroute::Point peer_pt = PinPosInRect(peer_blk.rect, peer_pin);
    const bool both_horiz =
        ((my_pin.dirs & (localroute::kLeft | localroute::kRight)) != 0) &&
        ((peer_pin.dirs & (localroute::kLeft | localroute::kRight)) != 0);
    const bool both_vert =
        ((my_pin.dirs & (localroute::kUp | localroute::kDown)) != 0) &&
        ((peer_pin.dirs & (localroute::kUp | localroute::kDown)) != 0);

    if (both_horiz) {
      const double err = std::abs(my_pt.y - peer_pt.y);
      if (err <= port_tol) {
        consider_y(SnapPriority::kPort, err, peer_pt.y - my_pt.y, peer_pt.y,
                   my_pt.y - raw_r.t, port_tol,
                   std::min(my_pt.x, peer_pt.x) - 24.0,
                   std::max(my_pt.x, peer_pt.x) + 24.0);
      }
    }
    if (both_vert) {
      const double err = std::abs(my_pt.x - peer_pt.x);
      if (err <= port_tol) {
        consider_x(SnapPriority::kPort, err, peer_pt.x - my_pt.x, peer_pt.x,
                   my_pt.x - raw_r.l, port_tol,
                   std::min(my_pt.y, peer_pt.y) - 24.0,
                   std::max(my_pt.y, peer_pt.y) + 24.0);
      }
    }
  };

  // Tier 4 (highest): connected or compatible port straight-line alignment.
  if (!active_conns.empty()) {
    for (const localroute::Conn& c : active_conns) {
      if (c.src == c.dst) {
        continue;
      }
      const bool is_src = (c.src == moving_block.id);
      const bool is_dst = (c.dst == moving_block.id);
      if (!is_src && !is_dst) {
        continue;
      }
      const localroute::Pin* my_pin =
          FindPin(moving_block, is_src ? c.sp : c.dp);
      const auto peer_it = block_by_id.find(is_src ? c.dst : c.src);
      if (!my_pin || peer_it == block_by_id.end()) {
        continue;
      }
      const localroute::Pin* peer_pin =
          FindPin(*peer_it->second, is_src ? c.dp : c.sp);
      if (!peer_pin) {
        continue;
      }
      try_pin_pair(*my_pin, *peer_it->second, *peer_pin);
    }
  } else {
    for (const localroute::Block& peer : candidates) {
      if (peer.id == moving_block.id) {
        continue;
      }
      for (const localroute::Pin& my_pin : moving_block.pins) {
        for (const localroute::Pin& peer_pin : peer.pins) {
          try_pin_pair(my_pin, peer, peer_pin);
        }
      }
    }
  }

  // Tier 3 (Centerlines) & Tier 2 (Outer Edges).
  for (const localroute::Block& peer : candidates) {
    if (peer.id == moving_block.id) {
      continue;
    }
    const localroute::Rect& pr = peer.rect;
    const double peer_cx = (pr.l + pr.r) * 0.5;
    const double peer_cy = (pr.t + pr.b) * 0.5;
    const double span_y0 = std::min(raw_r.t, pr.t) - 18.0;
    const double span_y1 = std::max(raw_r.b, pr.b) + 18.0;
    const double span_x0 = std::min(raw_r.l, pr.l) - 18.0;
    const double span_x1 = std::max(raw_r.r, pr.r) + 18.0;

    // Tier 3: center alignment.
    const double cx_err = std::abs(my_cx - peer_cx);
    if (cx_err <= guide_tol) {
      consider_x(SnapPriority::kCenter, cx_err, peer_cx - my_cx, peer_cx,
                 bw * 0.5, guide_tol, span_y0, span_y1);
    }
    const double cy_err = std::abs(my_cy - peer_cy);
    if (cy_err <= guide_tol) {
      consider_y(SnapPriority::kCenter, cy_err, peer_cy - my_cy, peer_cy,
                 bh * 0.5, guide_tol, span_x0, span_x1);
    }

    // Tier 2: outer edge alignment.
    const std::pair<double, double> x_edges[4] = {
        {raw_r.l, 0.0}, {raw_r.r, bw}, {raw_r.l, 0.0}, {raw_r.r, bw}};
    const double px_targets[4] = {pr.l, pr.r, pr.r, pr.l};
    for (int i = 0; i < 4; ++i) {
      const double err = std::abs(x_edges[i].first - px_targets[i]);
      if (err <= guide_tol) {
        consider_x(SnapPriority::kEdge, err, px_targets[i] - x_edges[i].first,
                   px_targets[i], x_edges[i].second, guide_tol, span_y0,
                   span_y1);
      }
    }

    const std::pair<double, double> y_edges[4] = {
        {raw_r.t, 0.0}, {raw_r.b, bh}, {raw_r.t, 0.0}, {raw_r.b, bh}};
    const double py_targets[4] = {pr.t, pr.b, pr.b, pr.t};
    for (int i = 0; i < 4; ++i) {
      const double err = std::abs(y_edges[i].first - py_targets[i]);
      if (err <= guide_tol) {
        consider_y(SnapPriority::kEdge, err, py_targets[i] - y_edges[i].first,
                   py_targets[i], y_edges[i].second, guide_tol, span_x0,
                   span_x1);
      }
    }
  }

  // Tier 1 (lowest): optional implicit world grid alignment.
  if (enable_grid_snap && cfg.implicit_grid_world_px > 0.0) {
    const double step = cfg.implicit_grid_world_px;
    const double gx = std::round(raw_r.l / step) * step;
    const double gx_err = std::abs(raw_r.l - gx);
    if (gx_err <= guide_tol) {
      consider_x(SnapPriority::kGrid, gx_err, gx - raw_r.l, gx, 0.0, guide_tol,
                 raw_r.t - 16.0, raw_r.b + 16.0);
    }
    const double gy = std::round(raw_r.t / step) * step;
    const double gy_err = std::abs(raw_r.t - gy);
    if (gy_err <= guide_tol) {
      consider_y(SnapPriority::kGrid, gy_err, gy - raw_r.t, gy, 0.0, guide_tol,
                 raw_r.l - 16.0, raw_r.r + 16.0);
    }
  }

  auto apply_hysteresis = [&](const SnapAxisLock* prev, AxisCandidate* best,
                              double base_pos, double raw_delta, double span0,
                              double span1, bool vertical) {
    if (!prev || !prev->locked) {
      return;
    }
    const double release_tol = std::max(prev->acquire_tol_world * 1.45,
                                        prev->acquire_tol_world + hyst_world);
    const double raw_feature = base_pos + prev->feature_offset;
    const double hold_err = std::abs(raw_feature - prev->coord);
    if (hold_err > release_tol) {
      return;
    }
    // Hold the active lock unless a strictly higher-priority target snaps.
    if (!best->Valid() ||
        static_cast<int>(best->priority) <= static_cast<int>(prev->priority)) {
      best->priority = prev->priority;
      best->err = hold_err;
      best->delta_adjust = prev->coord - raw_feature;
      best->coord = prev->coord;
      best->feature_offset = prev->feature_offset;
      best->acquire_tol = prev->acquire_tol_world;
      best->guide = {vertical, prev->coord, span0, span1, prev->priority};
      (void)raw_delta;
    }
  };

  if (state) {
    apply_hysteresis(&state->x_lock, &best_x, raw_r.l, raw_dx, raw_r.t - 18.0,
                     raw_r.b + 18.0, true);
    apply_hysteresis(&state->y_lock, &best_y, raw_r.t, raw_dy, raw_r.l - 18.0,
                     raw_r.r + 18.0, false);
  }

  if (best_x.Valid()) {
    result.dx = raw_dx + best_x.delta_adjust;
    result.x_priority = best_x.priority;
    result.guides.push_back(best_x.guide);
    if (state) {
      state->x_lock = {true, best_x.coord, best_x.priority,
                       best_x.feature_offset, best_x.acquire_tol};
    }
  } else if (state) {
    state->x_lock = SnapAxisLock{};
  }

  if (best_y.Valid()) {
    result.dy = raw_dy + best_y.delta_adjust;
    result.y_priority = best_y.priority;
    result.guides.push_back(best_y.guide);
    if (state) {
      state->y_lock = {true, best_y.coord, best_y.priority,
                       best_y.feature_offset, best_y.acquire_tol};
    }
  } else if (state) {
    state->y_lock = SnapAxisLock{};
  }

  return result;
}

}  // namespace canvas::core
