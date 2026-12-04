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

constexpr double kGeomEps = 1e-6;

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

double SnapVal(double v, double grid) {
  if (!(grid > 0.0) || !std::isfinite(v)) {
    return v;
  }
  return std::round(v / grid) * grid;
}

double SnapOutward(double v, double grid, bool negative_dir) {
  if (!(grid > 0.0) || !std::isfinite(v)) {
    return v;
  }
  return negative_dir ? (std::floor(v / grid + 1e-9) * grid)
                      : (std::ceil(v / grid - 1e-9) * grid);
}

bool FinitePt(Point p) {
  return std::isfinite(p.x) && std::isfinite(p.y) &&
         std::max(std::abs(p.x), std::abs(p.y)) <= 5e7;
}

bool FiniteRect(const Rect& r) {
  return std::isfinite(r.l) && std::isfinite(r.t) && std::isfinite(r.r) &&
         std::isfinite(r.b);
}

const Pin* FindPinPtr(const Block& b, Id pin_id) {
  for (const Pin& p : b.pins) {
    if (p.id == pin_id) {
      return &p;
    }
  }
  return nullptr;
}

unsigned PrimaryPinDir(unsigned dirs) {
  if (dirs & kRight) {
    return kRight;
  }
  if (dirs & kLeft) {
    return kLeft;
  }
  if (dirs & kDown) {
    return kDown;
  }
  return kUp;
}

Point StepFromPin(Point p, unsigned dir, double dist) {
  switch (dir) {
    case kRight:
      return {p.x + dist, p.y};
    case kLeft:
      return {p.x - dist, p.y};
    case kDown:
      return {p.x, p.y + dist};
    case kUp:
      return {p.x, p.y - dist};
    default:
      return p;
  }
}

bool CoaxialOrtho(unsigned d1, unsigned d2) {
  if (d1 == 0 || d2 == 0) {
    return false;
  }
  return ((d1 & (kLeft | kRight)) && (d2 & (kLeft | kRight))) ||
         ((d1 & (kUp | kDown)) && (d2 & (kUp | kDown)));
}

void SimplifyOrthoPoints(std::vector<Point>* pts) {
  auto& p = *pts;
  std::size_t count = 0;
  for (const Point v : p) {
    if (count >= 1 && v == p[count - 1]) {
      continue;
    }
    while (count >= 2 && CoaxialOrtho(OrthoDir(p[count - 2], p[count - 1]),
                                      OrthoDir(p[count - 1], v))) {
      --count;
    }
    if (count >= 1 && v == p[count - 1]) {
      continue;
    }
    p[count++] = v;
  }
  p.resize(count);
}

bool OrthoSegmentsTouchOrOverlap(Point a0, Point a1, Point b0, Point b1,
                                 double eps = kGeomEps) {
  const bool a_h = std::abs(a0.y - a1.y) <= eps;
  const bool a_v = std::abs(a0.x - a1.x) <= eps;
  const bool b_h = std::abs(b0.y - b1.y) <= eps;
  const bool b_v = std::abs(b0.x - b1.x) <= eps;

  if (a_h && b_h) {
    if (std::abs(a0.y - b0.y) > eps) {
      return false;
    }
    return std::max(std::min(a0.x, a1.x), std::min(b0.x, b1.x)) <=
           std::min(std::max(a0.x, a1.x), std::max(b0.x, b1.x)) + eps;
  }
  if (a_v && b_v) {
    if (std::abs(a0.x - b0.x) > eps) {
      return false;
    }
    return std::max(std::min(a0.y, a1.y), std::min(b0.y, b1.y)) <=
           std::min(std::max(a0.y, a1.y), std::max(b0.y, b1.y)) + eps;
  }
  if (a_h && b_v) {
    const double hx0 = std::min(a0.x, a1.x);
    const double hx1 = std::max(a0.x, a1.x);
    const double hy = 0.5 * (a0.y + a1.y);
    const double vx = 0.5 * (b0.x + b1.x);
    const double vy0 = std::min(b0.y, b1.y);
    const double vy1 = std::max(b0.y, b1.y);
    return vx >= hx0 - eps && vx <= hx1 + eps && hy >= vy0 - eps &&
           hy <= vy1 + eps;
  }
  if (a_v && b_h) {
    return OrthoSegmentsTouchOrOverlap(b0, b1, a0, a1, eps);
  }
  return false;
}

bool CanExitBlock(Point end, Point next, Rect own, Rect buffered) {
  return !buffered.Inside(next) &&
         (own.Inside(end) || !Crosses(end, next, own));
}

double ComputeTerminalBuf(const SpatialGridIndex& index,
                          const std::unordered_map<Id, Rect>& rects,
                          const Conn& c, Point pin_pt, double base_buffer) {
  double buf = base_buffer;
  for (Id id : index.Query(Box(pin_pt, pin_pt).Pad(2.0 * base_buffer))) {
    if (id == c.src || id == c.dst) {
      continue;
    }
    const Rect r = rects.at(id);
    if (r.Inside(pin_pt)) {
      continue;
    }
    const double g = RectPointGap(r, pin_pt);
    if (g < 2.0 * base_buffer) {
      buf = std::min(buf, PinchedBuffer(g, base_buffer));
    }
  }
  return buf;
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

  auto& p = *points;
  if (!std::all_of(p.begin(), p.end(), FinitePt)) {
    return false;
  }
  SimplifyOrthoPoints(&p);

  if (p.size() < 2 || !(p.front() == a && p.back() == b) ||
      !(OrthoDir(a, p[1]) & sp->dirs) ||
      !(OrthoDir(b, p[p.size() - 2]) & dp->dirs)) {
    return false;
  }

  for (std::size_t j = 1; j < p.size(); ++j) {
    const Point u = p[j - 1];
    const Point v = p[j];
    const unsigned dir = OrthoDir(u, v);
    if (!dir) {
      return false;
    }
    if (j + 1 < p.size()) {
      const unsigned next_dir = OrthoDir(v, p[j + 1]);
      if (!next_dir || CoaxialOrtho(dir, next_dir)) {
        return false;
      }
    }
    for (std::size_t k = j + 2; k < p.size(); ++k) {
      if (OrthoSegmentsTouchOrOverlap(u, v, p[k - 1], p[k])) {
        return false;
      }
    }
    for (Id id : index.Query(Box(u, v).Pad(obs_buf))) {
      const Rect raw = rects.at(id);
      double buf = 0.0;
      if (id == c.src) {
        buf = src_buf;
      } else if (id == c.dst) {
        buf = dst_buf;
      } else {
        buf = EffectiveObstacleBuffer(raw, a, b, obs_buf);
      }
      const Rect rect = raw.Pad(buf);
      if (!Crosses(u, v, rect)) {
        continue;
      }
      if ((id == c.src && j == 1 && CanExitBlock(u, v, src_rect, aa)) ||
          (id == c.dst && j + 1 == p.size() &&
           CanExitBlock(v, u, dst_rect, bb))) {
        continue;
      }
      return false;
    }
  }
  return true;
}

Rect MakePaddedBox(const Rect& r, const BlockLayoutHint& h, double buf) {
  const double lp = std::isfinite(h.label_left_pad) ? std::max(0.0, h.label_left_pad) : 0.0;
  const double rp = std::isfinite(h.label_right_pad) ? std::max(0.0, h.label_right_pad) : 0.0;
  const double tp = std::isfinite(h.label_top_pad) ? std::max(0.0, h.label_top_pad) : 0.0;
  const double bp = std::isfinite(h.label_bottom_pad) ? std::max(0.0, h.label_bottom_pad) : 0.0;
  return {r.l - lp - buf, r.t - tp - buf, r.r + rp + buf, r.b + bp + buf};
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

  LayoutResult phys_res = ComputeElectricalLayout(
      phys_blocks, phys_conns, phys_hints, cfg, phys_edge_hints, {});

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

  const double obs_buf = std::max(0.0, cfg.obstacle_buffer);
  const double half_obs = obs_buf + 4.0;
  std::vector<Rect> upper_padded_obstacles;
  upper_padded_obstacles.reserve(phys_block_set.size());
  Rect phys_padded_bbox{};
  bool has_phys_bbox = false;
  for (Id pid : phys_block_set) {
    const Rect pbox = MakePaddedBox(final_rects.at(pid), get_hint(pid), obs_buf);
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

  // Record locked non-physical blocks as obstacles for docking & lower checks.
  std::vector<Rect> locked_ctrl_padded;
  std::vector<Rect> locked_ctrl_raw;
  for (Id cid : ctrl_block_set) {
    const BlockLayoutHint h = get_hint(cid);
    if (h.locked) {
      locked_ctrl_raw.push_back(final_rects.at(cid));
      locked_ctrl_padded.push_back(
          MakePaddedBox(final_rects.at(cid), h, obs_buf));
    }
  }

  // Compute physical-zone anchor X statistics for sense (phys -> ctrl) and
  // drive (ctrl -> phys) cross-domain edges.
  double sense_x_sum = 0.0;
  std::size_t sense_cnt = 0;
  double drive_x_sum = 0.0;
  std::size_t drive_cnt = 0;
  std::unordered_map<Id, std::size_t> ctrl_in_deg;
  std::unordered_map<Id, std::size_t> ctrl_out_to_ctrl;
  std::unordered_map<Id, std::vector<Id>> ctrl_out_to_phys;

  for (Id cid : cross_conn_ids) {
    const Conn& c = conns.at(cid);
    const bool src_phys = phys_block_set.count(c.src) > 0;
    const bool dst_phys = phys_block_set.count(c.dst) > 0;
    const bool src_ctrl = ctrl_block_set.count(c.src) > 0;
    const bool dst_ctrl = ctrl_block_set.count(c.dst) > 0;

    if (src_phys && dst_ctrl) {
      if (const Pin* sp = FindPinPtr(working_blocks.at(c.src), c.sp)) {
        const Point pt = PinPosition(final_rects.at(c.src), *sp);
        if (std::isfinite(pt.x)) {
          sense_x_sum += pt.x;
          ++sense_cnt;
        }
      }
      ++ctrl_in_deg[c.dst];
    } else if (src_ctrl && dst_phys) {
      if (const Pin* dp = FindPinPtr(working_blocks.at(c.dst), c.dp)) {
        const Point pt = PinPosition(final_rects.at(c.dst), *dp);
        if (std::isfinite(pt.x)) {
          drive_x_sum += pt.x;
          ++drive_cnt;
        }
      }
      ctrl_out_to_phys[c.src].push_back(cid);
    }
  }
  for (const auto& kv : ctrl_conns) {
    ++ctrl_in_deg[kv.second.dst];
    ++ctrl_out_to_ctrl[kv.second.src];
  }

  // 3. Closed-loop RTL adaptive switch vs. pure open-loop excitation docking.
  LayoutConfig ctrl_cfg = cfg;
  if (sense_cnt > 0 && drive_cnt > 0) {
    const double mean_sense = sense_x_sum / static_cast<double>(sense_cnt);
    const double mean_drive = drive_x_sum / static_cast<double>(drive_cnt);
    if (std::isfinite(mean_sense) && std::isfinite(mean_drive) &&
        mean_sense > mean_drive + 20.0) {
      ctrl_cfg.flow_right_to_left = true;
    }
  }

  std::unordered_set<Id> docked_ctrl_set;
  std::vector<std::pair<Id, Rect>> docked_rects;
  if (sense_cnt == 0 && drive_cnt > 0) {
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
      if (h.locked || ctrl_in_deg[bid] != 0 || ctrl_out_to_ctrl[bid] != 0 ||
          kv.second.empty()) {
        continue;
      }
      const Conn& c0 = conns.at(kv.second.front());
      const Pin* dp = FindPinPtr(working_blocks.at(c0.dst), c0.dp);
      const Rect& dr = final_rects.at(c0.dst);
      const Point anchor =
          dp ? PinPosition(dr, *dp)
             : Point{0.5 * (dr.l + dr.r), 0.5 * (dr.t + dr.b)};
      cands.push_back({bid, kv.second.front(), anchor.x, anchor.y});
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
        std::max({cfg.corridor_end_clearance, obs_buf + 4.0,
                  cfg.grid_snap > 0.0 ? cfg.grid_snap : 5.0});
    const double dock_gap_x = std::max({2.0 * obs_buf + 12.0,
                                        stub_dist + obs_buf + 8.0, 28.0});
    const double dock_gap_y = std::max(cfg.row_gap, 2.0 * obs_buf + 24.0);
    std::vector<Rect> existing_padded = upper_padded_obstacles;
    existing_padded.insert(existing_padded.end(), locked_ctrl_padded.begin(),
                           locked_ctrl_padded.end());

    auto fits_cleanly = [&](const Rect& cand_pad) -> bool {
      for (const Rect& ex : existing_padded) {
        if (PaddedBoxesOverlap(cand_pad, ex)) {
          return false;
        }
      }
      return true;
    };

    for (const DockCand& dc : cands) {
      const BlockLayoutHint bh = get_hint(dc.bid);
      const Rect& orig = blocks.at(dc.bid).rect;
      const double raw_w = orig.r - orig.l;
      const double raw_h = orig.b - orig.t;
      const double w = std::max(5.0, std::isfinite(raw_w) ? raw_w : 40.0);
      const double ht = std::max(5.0, std::isfinite(raw_h) ? raw_h : 30.0);
      const Conn& c0 = conns.at(dc.first_cid);
      const Pin* dp = FindPinPtr(working_blocks.at(c0.dst), c0.dp);
      const unsigned target_dir = dp ? PrimaryPinDir(dp->dirs) : kLeft;
      const Rect& dr = final_rects.at(c0.dst);
      const BlockLayoutHint dh = get_hint(c0.dst);

      auto sanitize_pad = [](double v) -> double {
        return std::isfinite(v) ? std::max(0.0, v) : 0.0;
      };
      const double lpad_b = sanitize_pad(bh.label_left_pad);
      const double rpad_b = sanitize_pad(bh.label_right_pad);
      const double tpad_b = sanitize_pad(bh.label_top_pad);
      const double bpad_b = sanitize_pad(bh.label_bottom_pad);
      const double lpad_d = sanitize_pad(dh.label_left_pad);
      const double rpad_d = sanitize_pad(dh.label_right_pad);
      const double tpad_d = sanitize_pad(dh.label_top_pad);
      const double bpad_d = sanitize_pad(dh.label_bottom_pad);
      const double dock_gap_local =
          std::max({2.0 * obs_buf + 12.0, stub_dist + obs_buf + 8.0, 28.0});

      auto make_left = [&]() -> Rect {
        const double nl = SnapOutward(dr.l - lpad_d - dock_gap_x - rpad_b - w,
                                      cfg.grid_snap, true);
        const double nt = SnapVal(dc.anchor_y - 0.5 * ht, cfg.grid_snap);
        return {nl, nt, nl + w, nt + ht};
      };
      auto make_below = [&]() -> Rect {
        const double nl = SnapVal(dc.anchor_x - 0.5 * w, cfg.grid_snap);
        const double nt = SnapOutward(dr.b + bpad_d + dock_gap_local + tpad_b,
                                      cfg.grid_snap, false);
        return {nl, nt, nl + w, nt + ht};
      };
      auto make_above = [&]() -> Rect {
        const double nl = SnapVal(dc.anchor_x - 0.5 * w, cfg.grid_snap);
        const double nt = SnapOutward(
            dr.t - tpad_d - dock_gap_local - bpad_b - ht, cfg.grid_snap, true);
        return {nl, nt, nl + w, nt + ht};
      };
      auto make_right = [&]() -> Rect {
        const double nl = SnapOutward(dr.r + rpad_d + dock_gap_x + lpad_b,
                                      cfg.grid_snap, false);
        const double nt = SnapVal(dc.anchor_y - 0.5 * ht, cfg.grid_snap);
        return {nl, nt, nl + w, nt + ht};
      };

      std::vector<Rect> local_cands;
      local_cands.reserve(3);
      if (target_dir == kDown) {
        local_cands.push_back(make_below());
      } else if (target_dir == kUp) {
        local_cands.push_back(make_above());
      } else if (target_dir == kRight) {
        local_cands.push_back(make_right());
      } else {
        local_cands.push_back(make_left());
      }
      local_cands.push_back(make_left());
      local_cands.push_back(make_below());

      bool picked_local = false;
      Rect chosen{};
      Rect chosen_pad{};
      for (const Rect& cand : local_cands) {
        const Rect cpad = MakePaddedBox(cand, bh, obs_buf);
        if (fits_cleanly(cpad)) {
          chosen = cand;
          chosen_pad = cpad;
          picked_local = true;
          break;
        }
      }
      if (!picked_local) {
        // Fallback: dock below upper_zone aligned horizontally near target
        // pin X, pushing outward right on conflict.
        double nl2 = SnapVal(dc.anchor_x - 0.5 * w, cfg.grid_snap);
        const double base_bottom =
            has_phys_bbox ? phys_padded_bbox.b : 0.0;
        const double nt2 = SnapOutward(
            base_bottom + dock_gap_y + tpad_b + obs_buf, cfg.grid_snap, false);
        Rect rect2{nl2, nt2, nl2 + w, nt2 + ht};
        Rect pad2 = MakePaddedBox(rect2, bh, obs_buf);
        for (int guard = 0; guard < 16 && !fits_cleanly(pad2); ++guard) {
          double push_pl = pad2.l;
          for (const Rect& ex : existing_padded) {
            if (PaddedBoxesOverlap(pad2, ex)) {
              push_pl = std::max(push_pl, ex.r + 2.0);
            }
          }
          nl2 = SnapOutward(push_pl + lpad_b + obs_buf, cfg.grid_snap, false);
          rect2 = {nl2, nt2, nl2 + w, nt2 + ht};
          pad2 = MakePaddedBox(rect2, bh, obs_buf);
        }
        chosen = rect2;
        chosen_pad = pad2;
      }

      docked_ctrl_set.insert(dc.bid);
      docked_rects.emplace_back(dc.bid, chosen);
      final_rects[dc.bid] = chosen;
      existing_padded.push_back(chosen_pad);
    }
  }

  // Compute upper zone padded bounding box including docked excitations.
  double upper_pad_b = has_phys_bbox ? phys_padded_bbox.b : 0.0;
  for (const auto& kv : docked_rects) {
    const Rect pbox =
        MakePaddedBox(kv.second, get_hint(kv.first), obs_buf);
    upper_pad_b = std::max(upper_pad_b, pbox.b);
  }

  // 4. Lower zone: arrange remaining control subgraph G_ctrl via V3 engine.
  std::unordered_map<Id, Block> rem_ctrl_blocks;
  std::unordered_map<Id, BlockLayoutHint> rem_ctrl_hints;
  std::unordered_map<Id, Conn> rem_ctrl_conns;
  std::unordered_map<Id, EdgeLayoutHint> rem_ctrl_edge_hints;
  std::unordered_map<Id, Id> rem_ctrl_areas;

  std::unordered_set<Id> rem_ctrl_set;
  for (Id cid : ctrl_block_set) {
    if (!docked_ctrl_set.count(cid)) {
      rem_ctrl_set.insert(cid);
      rem_ctrl_blocks.emplace(cid, blocks.at(cid));
      rem_ctrl_hints.emplace(cid, get_hint(cid));
      const auto ait = area_parent_map.find(cid);
      if (ait != area_parent_map.end()) {
        rem_ctrl_areas.emplace(cid, ait->second);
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
    // their connected remaining control pins.
    double phys_anchor_x_sum = 0.0;
    double ctrl_anchor_x_sum = 0.0;
    std::size_t cross_pair_cnt = 0;
    std::vector<std::pair<double, double>> prelim_intervals;

    for (Id cid : cross_conn_ids) {
      const Conn& c = conns.at(cid);
      const bool s_phys = phys_block_set.count(c.src) > 0;
      const bool d_phys = phys_block_set.count(c.dst) > 0;
      const bool s_rem = rem_ctrl_set.count(c.src) > 0;
      const bool d_rem = rem_ctrl_set.count(c.dst) > 0;
      if (s_phys && d_rem) {
        const Pin* sp = FindPinPtr(working_blocks.at(c.src), c.sp);
        const Pin* dp = FindPinPtr(working_blocks.at(c.dst), c.dp);
        if (sp && dp) {
          const Point pa = PinPosition(final_rects.at(c.src), *sp);
          const Point pb = PinPosition(local_ctrl_rects.at(c.dst), *dp);
          if (std::isfinite(pa.x) && std::isfinite(pb.x)) {
            phys_anchor_x_sum += pa.x;
            ctrl_anchor_x_sum += pb.x;
            ++cross_pair_cnt;
            prelim_intervals.emplace_back(std::min(pa.x, pb.x),
                                          std::max(pa.x, pb.x));
          }
        }
      } else if (s_rem && d_phys) {
        const Pin* sp = FindPinPtr(working_blocks.at(c.src), c.sp);
        const Pin* dp = FindPinPtr(working_blocks.at(c.dst), c.dp);
        if (sp && dp) {
          const Point pa = PinPosition(final_rects.at(c.dst), *dp);
          const Point pb = PinPosition(local_ctrl_rects.at(c.src), *sp);
          if (std::isfinite(pa.x) && std::isfinite(pb.x)) {
            phys_anchor_x_sum += pa.x;
            ctrl_anchor_x_sum += pb.x;
            ++cross_pair_cnt;
            prelim_intervals.emplace_back(std::min(pa.x, pb.x),
                                          std::max(pa.x, pb.x));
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
      const double stub_dist =
          std::max({cfg.corridor_end_clearance, obs_buf + 4.0,
                    cfg.grid_snap > 0.0 ? cfg.grid_snap : 5.0});
      const double track_step = std::max(8.0, cfg.wire_channel_step);
      std::size_t peak_tracks = prelim_intervals.empty() ? 0 : 1;
      if (prelim_intervals.size() > 1) {
        std::sort(prelim_intervals.begin(), prelim_intervals.end());
        std::vector<double> track_ends;
        for (const auto& iv : prelim_intervals) {
          bool placed = false;
          for (double& te : track_ends) {
            if (te + 4.0 < iv.first) {
              te = iv.second;
              placed = true;
              break;
            }
          }
          if (!placed) {
            track_ends.push_back(iv.second);
          }
        }
        peak_tracks = std::max<std::size_t>(peak_tracks, track_ends.size());
      }

      const double corridor_h = std::max(
          {cfg.row_gap,
           2.0 * stub_dist + 2.0 * obs_buf +
               static_cast<double>(peak_tracks + 1) * track_step,
           48.0});

      double shift_x = 0.0;
      if (cross_pair_cnt > 0) {
        const double mx_phys =
            phys_anchor_x_sum / static_cast<double>(cross_pair_cnt);
        const double mx_ctrl =
            ctrl_anchor_x_sum / static_cast<double>(cross_pair_cnt);
        const double raw_dx = mx_phys - mx_ctrl;
        if (std::isfinite(raw_dx)) {
          shift_x = SnapVal(raw_dx, cfg.grid_snap);
        }
      }
      const double target_ctrl_top = upper_pad_b + corridor_h;
      double shift_y = SnapOutward(target_ctrl_top - ctrl_pad_t, cfg.grid_snap,
                                   false);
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

      corridor_lo_y = upper_pad_b + stub_dist;
      corridor_hi_y = (ctrl_pad_t + shift_y) - stub_dist;
    }

    // Also guard shifted control rects against any locked physical or
    // external locked control blocks that might sit inside the canvas.
    std::vector<Rect> fixed_obs = locked_ctrl_raw;
    for (Id pid : phys_block_set) {
      fixed_obs.push_back(final_rects.at(pid));
    }
    for (const auto& kv : docked_rects) {
      fixed_obs.push_back(kv.second);
    }
    if (!shifted_ctrl_rects.empty() && !fixed_obs.empty()) {
      bool any_hit = false;
      for (const auto& kv : shifted_ctrl_rects) {
        const Rect pb = MakePaddedBox(kv.second, get_hint(kv.first), half_obs);
        for (const Rect& fo : fixed_obs) {
          if (PaddedBoxesOverlap(pb, fo.Pad(half_obs))) {
            any_hit = true;
            break;
          }
        }
        if (any_hit) {
          break;
        }
      }
      if (any_hit) {
        if (!ResolvePartialLayoutAgainstFixedObstacles(
                &shifted_ctrl_rects, &shifted_ctrl_routes, fixed_obs, cfg)) {
          shifted_ctrl_routes.clear();
        }
        for (const auto& kv : shifted_ctrl_rects) {
          final_rects[kv.first] = kv.second;
        }
      }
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

  // Cross-domain corridor routing (greedy X-interval track allocation).
  {
    const double stub_dist =
        std::max({cfg.corridor_end_clearance, obs_buf + 4.0,
                  cfg.grid_snap > 0.0 ? cfg.grid_snap : 5.0});
    const double track_step = std::max(8.0, cfg.wire_channel_step);

    struct CrossItem {
      Id cid = 0;
      double lo_x = 0.0;
      double hi_x = 0.0;
    };
    std::vector<CrossItem> cross_items;
    cross_items.reserve(cross_conn_ids.size());
    for (Id cid : cross_conn_ids) {
      const Conn& c = conns.at(cid);
      const Pin* sp = FindPinPtr(working_blocks.at(c.src), c.sp);
      const Pin* dp = FindPinPtr(working_blocks.at(c.dst), c.dp);
      if (!sp || !dp) {
        fallback_set.insert(cid);
        continue;
      }
      const Point a = PinPosition(final_rects.at(c.src), *sp);
      const Point b = PinPosition(final_rects.at(c.dst), *dp);
      cross_items.push_back({cid, std::min(a.x, b.x), std::max(a.x, b.x)});
    }
    std::sort(cross_items.begin(), cross_items.end(),
              [](const CrossItem& a, const CrossItem& b) {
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
    for (const CrossItem& item : cross_items) {
      const Conn& c = conns.at(item.cid);
      const Pin* sp = FindPinPtr(working_blocks.at(c.src), c.sp);
      const Pin* dp = FindPinPtr(working_blocks.at(c.dst), c.dp);
      const Point a = PinPosition(final_rects.at(c.src), *sp);
      const Point b = PinPosition(final_rects.at(c.dst), *dp);
      const unsigned sd = PrimaryPinDir(sp->dirs);
      const unsigned dd = PrimaryPinDir(dp->dirs);
      const Point a_exit = StepFromPin(a, sd, stub_dist);
      const Point b_exit = StepFromPin(b, dd, stub_dist);

      std::size_t t_idx = 0;
      bool found_track = false;
      for (; t_idx < track_ends.size(); ++t_idx) {
        if (track_ends[t_idx] + track_step <= item.lo_x) {
          track_ends[t_idx] = item.hi_x;
          found_track = true;
          break;
        }
      }
      if (!found_track) {
        t_idx = track_ends.size();
        track_ends.push_back(item.hi_x);
      }

      double track_y =
          SnapVal(corridor_lo_y + static_cast<double>(t_idx) * track_step,
                  cfg.grid_snap);
      if (corridor_hi_y > corridor_lo_y) {
        track_y = std::clamp(track_y, corridor_lo_y, corridor_hi_y);
      }

      std::vector<std::vector<Point>> cands;
      if (std::abs(a.y - b.y) <= kGeomEps &&
          ((sd == kRight && dd == kLeft && b.x > a.x) ||
           (sd == kLeft && dd == kRight && b.x < a.x))) {
        cands.push_back({a, b});
      }
      if (std::abs(a.x - b.x) <= kGeomEps &&
          ((sd == kDown && dd == kUp && b.y > a.y) ||
           (sd == kUp && dd == kDown && b.y < a.y))) {
        cands.push_back({a, b});
      }
      if ((sd & (kLeft | kRight)) && (dd & (kLeft | kRight))) {
        const double mid_x = 0.5 * (a_exit.x + b_exit.x);
        cands.push_back(
            {a, a_exit, {mid_x, a_exit.y}, {mid_x, b_exit.y}, b_exit, b});
      }
      if ((sd & (kUp | kDown)) && (dd & (kUp | kDown))) {
        const double mid_y = 0.5 * (a_exit.y + b_exit.y);
        cands.push_back(
            {a, a_exit, {a_exit.x, mid_y}, {b_exit.x, mid_y}, b_exit, b});
      }
      cands.push_back({a, a_exit, {b_exit.x, a_exit.y}, b_exit, b});
      cands.push_back({a, a_exit, {a_exit.x, b_exit.y}, b_exit, b});
      cands.push_back(
          {a, a_exit, {a_exit.x, track_y}, {b_exit.x, track_y}, b_exit, b});

      bool accepted = false;
      for (std::vector<Point>& pts : cands) {
        if (ValidateAndSimplifyHybridRoute(grid_index, working_blocks,
                                           final_rects, c, obs_buf, &pts)) {
          result.route_methods[item.cid] = RouteMethod::kLayered;
          accepted_routes.emplace_back(item.cid, std::move(pts));
          accepted = true;
          break;
        }
      }
      if (!accepted) {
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
