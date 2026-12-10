// Physical net routing and validation: two-pin links, 3-phase bundles,
// power/ground rails, and multi-pin Steiner nets with obstacle avoidance.
// See docs/guide/09_electrical_and_hybrid_layout.md

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "electrical_layout_internal.h"
#include "layout_common_internal.h"

namespace localroute {
namespace {

using electrical_detail::CanExitBlock;
using electrical_detail::CoaxialOrtho;
using electrical_detail::FindPinPtr;
using electrical_detail::FinitePt;
using electrical_detail::IsNonElectricalPhysicalDomain;
using electrical_detail::kGeomEps;
using electrical_detail::kMaxSteinerTerminals;
using electrical_detail::kMinStaggerSeg;
using electrical_detail::kPlanarEps;
using electrical_detail::kQuantScale;
using electrical_detail::OrderedDoubleLess;
using electrical_detail::OrthoSegmentsTouchOrOverlap;
using electrical_detail::PrimaryPinDir;
using electrical_detail::QuantizeCoord;
using electrical_detail::QuantizePoint;
using electrical_detail::SimplifyOrthoPoints;
using electrical_detail::SnapVal;
using electrical_detail::SnapValOutward;
using electrical_detail::StepFromPin;

struct FlatRectGrid {
  struct Slot {
    std::uint64_t key = 0;
    std::uint32_t start = 0;
    std::uint32_t len = 0;
  };

  double cell = 96.0;
  std::vector<Id> ids;
  std::vector<Rect> rects;
  std::unordered_map<Id, std::size_t> id_to_idx;
  std::vector<std::uint32_t> cell_items;
  std::vector<Slot> slots;
  std::size_t mask = 0;
  std::vector<std::uint32_t> overflow;
  mutable std::vector<std::uint32_t> stamp;
  mutable std::uint32_t cur_stamp = 0;

  static std::uint64_t PackKey(int x, int y) {
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32) |
           static_cast<std::uint64_t>(static_cast<std::uint32_t>(y));
  }

  static std::size_t HashKey(std::uint64_t k) {
    k ^= k >> 30;
    k *= 0xbf58476d1ce4e5b9ULL;
    k ^= k >> 27;
    k *= 0x94d049bb133111ebULL;
    k ^= k >> 31;
    return static_cast<std::size_t>(k);
  }

  int CellCoord(double v) const {
    if (!std::isfinite(v)) {
      return 0;
    }
    const double scaled = std::floor(v / cell);
    if (!std::isfinite(scaled)) {
      return (v < 0.0) ? -1000000000 : 1000000000;
    }
    return static_cast<int>(std::clamp(scaled, -1e9, 1e9));
  }

  static bool IsFiniteRect(const Rect& a) {
    return std::isfinite(a.l) && std::isfinite(a.r) && std::isfinite(a.t) &&
           std::isfinite(a.b);
  }

  const Slot* FindCell(std::uint64_t key) const {
    if (slots.empty()) {
      return nullptr;
    }
    std::size_t pos = HashKey(key) & mask;
    while (slots[pos].len != 0) {
      if (slots[pos].key == key) {
        return &slots[pos];
      }
      pos = (pos + 1) & mask;
    }
    return nullptr;
  }

  FlatRectGrid(const std::unordered_map<Id, Rect>& final_rects,
               double cell_size = 96.0)
      : cell(cell_size) {
    const std::size_t n = final_rects.size();
    ids.reserve(n);
    rects.reserve(n);
    id_to_idx.reserve(n);
    stamp.assign(n, 0);

    std::vector<std::pair<std::uint64_t, std::uint32_t>> entries;
    entries.reserve(n * 2);

    for (const auto& kv : final_rects) {
      const std::uint32_t idx = static_cast<std::uint32_t>(ids.size());
      ids.push_back(kv.first);
      rects.push_back(kv.second);
      id_to_idx.emplace(kv.first, idx);
      const Rect& a = kv.second;
      if (!IsFiniteRect(a)) {
        overflow.push_back(idx);
        continue;
      }
      const int lx = CellCoord(a.l);
      const int rx = CellCoord(a.r);
      const int ty = CellCoord(a.t);
      const int by = CellCoord(a.b);
      const std::int64_t dx =
          static_cast<std::int64_t>(rx) - static_cast<std::int64_t>(lx) + 1;
      const std::int64_t dy =
          static_cast<std::int64_t>(by) - static_cast<std::int64_t>(ty) + 1;
      if (dx <= 0 || dy <= 0 || dx > 1024 || dy > 1024 || dx * dy > 1024) {
        overflow.push_back(idx);
        continue;
      }
      for (int y = ty; y <= by; ++y) {
        for (int x = lx; x <= rx; ++x) {
          entries.emplace_back(PackKey(x, y), idx);
        }
      }
    }

    if (entries.empty()) {
      return;
    }
    std::sort(entries.begin(), entries.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    cell_items.resize(entries.size());
    std::size_t unique_cells = 0;
    for (std::size_t i = 0; i < entries.size();) {
      const std::uint64_t key = entries[i].first;
      cell_items[i] = entries[i].second;
      ++i;
      while (i < entries.size() && entries[i].first == key) {
        cell_items[i] = entries[i].second;
        ++i;
      }
      ++unique_cells;
    }

    std::size_t cap = 16;
    while (cap < unique_cells * 2) {
      cap <<= 1;
    }
    slots.resize(cap);
    mask = cap - 1;
    for (std::size_t i = 0; i < entries.size();) {
      const std::uint64_t key = entries[i].first;
      const std::uint32_t start = static_cast<std::uint32_t>(i);
      ++i;
      while (i < entries.size() && entries[i].first == key) {
        ++i;
      }
      const std::uint32_t len = static_cast<std::uint32_t>(i) - start;
      std::size_t pos = HashKey(key) & mask;
      while (slots[pos].len != 0) {
        pos = (pos + 1) & mask;
      }
      slots[pos] = {key, start, len};
    }
  }

  template <class Fn>
  bool ForEachCandidate(Rect box, Fn&& fn) const {
    if (!IsFiniteRect(box)) {
      for (std::size_t i = 0; i < rects.size(); ++i) {
        if (rects[i].Intersects(box)) {
          if (!fn(i)) {
            return false;
          }
        }
      }
      return true;
    }
    const int lx = CellCoord(box.l);
    const int rx = CellCoord(box.r);
    const int ty = CellCoord(box.t);
    const int by = CellCoord(box.b);
    const std::int64_t dx =
        static_cast<std::int64_t>(rx) - static_cast<std::int64_t>(lx) + 1;
    const std::int64_t dy =
        static_cast<std::int64_t>(by) - static_cast<std::int64_t>(ty) + 1;
    const std::int64_t max_span =
        std::max<std::int64_t>(32, static_cast<std::int64_t>(ids.size()));
    if (dx <= 0 || dy <= 0 || dx > max_span || dy > max_span ||
        dx * dy > max_span) {
      for (std::size_t i = 0; i < rects.size(); ++i) {
        if (rects[i].Intersects(box)) {
          if (!fn(i)) {
            return false;
          }
        }
      }
      return true;
    }
    if (lx == rx && ty == by && overflow.empty()) {
      if (const Slot* s = FindCell(PackKey(lx, ty))) {
        const std::uint32_t end = s->start + s->len;
        for (std::uint32_t idx = s->start; idx < end; ++idx) {
          const std::uint32_t oi = cell_items[idx];
          if (rects[oi].Intersects(box)) {
            if (!fn(oi)) {
              return false;
            }
          }
        }
      }
      return true;
    }
    if (++cur_stamp == 0) {
      std::fill(stamp.begin(), stamp.end(), 0);
      cur_stamp = 1;
    }
    for (int y = ty; y <= by; ++y) {
      for (int x = lx; x <= rx; ++x) {
        const Slot* s = FindCell(PackKey(x, y));
        if (!s) {
          continue;
        }
        const std::uint32_t end = s->start + s->len;
        for (std::uint32_t idx = s->start; idx < end; ++idx) {
          const std::uint32_t oi = cell_items[idx];
          if (stamp[oi] == cur_stamp) {
            continue;
          }
          stamp[oi] = cur_stamp;
          if (rects[oi].Intersects(box)) {
            if (!fn(oi)) {
              return false;
            }
          }
        }
      }
    }
    for (std::uint32_t oi : overflow) {
      if (stamp[oi] == cur_stamp) {
        continue;
      }
      stamp[oi] = cur_stamp;
      if (rects[oi].Intersects(box)) {
        if (!fn(oi)) {
          return false;
        }
      }
    }
    return true;
  }
};

double ComputeTerminalBuf(const FlatRectGrid& grid, const Conn& c, Point pin_pt,
                          double base_buffer) {
  return ComputeTerminalBufGeneric(
      [&](Rect box, auto&& fn) {
        return grid.ForEachCandidate(box, [&](std::size_t oi) {
          return fn(grid.ids[oi], grid.rects[oi]);
        });
      },
      c.src, c.dst, pin_pt, base_buffer);
}

struct PreparedRouteContext {
  bool valid = false;
  Id src_id = 0;
  Id dst_id = 0;
  unsigned src_dirs = 0;
  unsigned dst_dirs = 0;
  Rect src_rect{};
  Rect dst_rect{};
  Point a{};
  Point b{};
  double src_buf = 0.0;
  double dst_buf = 0.0;
  Rect aa{};
  Rect bb{};
};

PreparedRouteContext PrepareRouteContext(
    const FlatRectGrid& grid, const std::unordered_map<Id, Block>& blocks,
    const Conn& c, double base_buffer) {
  PreparedRouteContext ctx;
  const auto sit = blocks.find(c.src);
  const auto dit = blocks.find(c.dst);
  const auto srit = grid.id_to_idx.find(c.src);
  const auto drit = grid.id_to_idx.find(c.dst);
  if (sit == blocks.end() || dit == blocks.end() ||
      srit == grid.id_to_idx.end() || drit == grid.id_to_idx.end()) {
    return ctx;
  }
  const Pin* sp = FindPinPtr(sit->second, c.sp);
  const Pin* dp = FindPinPtr(dit->second, c.dp);
  if (!sp || !dp) {
    return ctx;
  }
  ctx.valid = true;
  ctx.src_id = c.src;
  ctx.dst_id = c.dst;
  ctx.src_dirs = sp->dirs;
  ctx.dst_dirs = dp->dirs;
  ctx.src_rect = grid.rects[srit->second];
  ctx.dst_rect = grid.rects[drit->second];
  ctx.a = PinPosition(ctx.src_rect, *sp);
  ctx.b = PinPosition(ctx.dst_rect, *dp);
  const double obs_buf = std::max(0.0, base_buffer);
  ctx.src_buf = ComputeTerminalBuf(grid, c, ctx.a, obs_buf);
  ctx.dst_buf = ComputeTerminalBuf(grid, c, ctx.b, obs_buf);
  ctx.aa = ctx.src_rect.Pad(ctx.src_buf);
  ctx.bb = ctx.dst_rect.Pad(ctx.dst_buf);
  return ctx;
}

bool IsSegmentExternallyBlocked(const FlatRectGrid& grid,
                                const PreparedRouteContext& ctx, double obs_buf,
                                Point u, Point v) {
  return !grid.ForEachCandidate(Box(u, v).Pad(obs_buf), [&](std::size_t oi) {
    const Id id = grid.ids[oi];
    if (id == ctx.src_id || id == ctx.dst_id) {
      return true;
    }
    const Rect& raw = grid.rects[oi];
    const double buf = EffectiveObstacleBuffer(raw, ctx.a, ctx.b, obs_buf);
    return !Crosses(u, v, raw.Pad(buf));
  });
}

bool ValidateAndSimplifyPreparedRoute(const FlatRectGrid& grid,
                                      const PreparedRouteContext& ctx,
                                      double base_buffer,
                                      std::vector<Point>* points) {
  if (!ctx.valid) {
    return false;
  }
  return ValidateAndSimplifyOrthoRoute(
      [&](Rect box, auto&& fn) {
        return grid.ForEachCandidate(box, [&](std::size_t oi) {
          return fn(grid.ids[oi], grid.rects[oi]);
        });
      },
      ctx.src_id, ctx.dst_id, ctx.src_dirs, ctx.dst_dirs, ctx.src_rect,
      ctx.dst_rect, ctx.a, ctx.b, ctx.src_buf, ctx.dst_buf, ctx.aa, ctx.bb,
      base_buffer, points);
}

bool ValidateAndSimplifyElectricalRoute(
    const FlatRectGrid& grid, const std::unordered_map<Id, Block>& blocks,
    const Conn& c, double base_buffer, std::vector<Point>* points) {
  const PreparedRouteContext ctx =
      PrepareRouteContext(grid, blocks, c, base_buffer);
  return ValidateAndSimplifyPreparedRoute(grid, ctx, base_buffer, points);
}

}  // namespace

namespace electrical_detail {

struct AcceptedOrthoWireIndex {
  static constexpr std::size_t kExternalNetIdx =
      std::numeric_limits<std::size_t>::max();

  struct Seg {
    double fixed = 0.0;
    double lo = 0.0;
    double hi = 0.0;
    std::size_t net_idx = kExternalNetIdx;
  };

  std::unordered_map<std::int64_t, std::vector<Seg>> horiz_buckets;
  std::unordered_map<std::int64_t, std::vector<Seg>> vert_buckets;

  static std::int64_t BucketOf(double coord) {
    if (!std::isfinite(coord)) {
      return 0;
    }
    const double clamped = std::clamp(coord, -1e12, 1e12);
    return static_cast<std::int64_t>(std::llround(clamped));
  }

  bool HasNonEquipotentialCollinearOverlap(const std::vector<Point>& pts,
                                           std::size_t net_idx) const {
    for (std::size_t i = 1; i < pts.size(); ++i) {
      const Point a = pts[i - 1];
      const Point b = pts[i];
      if (!FinitePt(a) || !FinitePt(b)) continue;
      const double dx = std::abs(a.x - b.x);
      const double dy = std::abs(a.y - b.y);
      const bool horiz = (dy <= kGeomEps && dx > kMinStaggerSeg);
      const bool vert = (dx <= kGeomEps && dy > kMinStaggerSeg);
      if (!horiz && !vert) continue;

      const double fixed = horiz ? 0.5 * (a.y + b.y) : 0.5 * (a.x + b.x);
      const double lo = horiz ? std::min(a.x, b.x) : std::min(a.y, b.y);
      const double hi = horiz ? std::max(a.x, b.x) : std::max(a.y, b.y);
      const auto& map = horiz ? horiz_buckets : vert_buckets;
      const std::int64_t bk = BucketOf(fixed);
      for (std::int64_t d = -1; d <= 1; ++d) {
        const auto bit = map.find(bk + d);
        if (bit == map.end()) continue;
        for (const Seg& s : bit->second) {
          if (s.net_idx != kExternalNetIdx && s.net_idx == net_idx) {
            continue;
          }
          if (std::abs(s.fixed - fixed) <= 0.5 &&
              std::min(hi, s.hi) - std::max(lo, s.lo) > kMinStaggerSeg) {
            return true;
          }
        }
      }
    }
    return false;
  }

  void AddRoute(const std::vector<Point>& pts, std::size_t net_idx) {
    for (std::size_t i = 1; i < pts.size(); ++i) {
      const Point a = pts[i - 1];
      const Point b = pts[i];
      if (!FinitePt(a) || !FinitePt(b)) continue;
      const double dx = std::abs(a.x - b.x);
      const double dy = std::abs(a.y - b.y);
      if (dy <= kGeomEps && dx > kMinStaggerSeg) {
        const double fixed = 0.5 * (a.y + b.y);
        horiz_buckets[BucketOf(fixed)].push_back(
            {fixed, std::min(a.x, b.x), std::max(a.x, b.x), net_idx});
      } else if (dx <= kGeomEps && dy > kMinStaggerSeg) {
        const double fixed = 0.5 * (a.x + b.x);
        vert_buckets[BucketOf(fixed)].push_back(
            {fixed, std::min(a.y, b.y), std::max(a.y, b.y), net_idx});
      }
    }
  }
};

struct TwoPinRouteJob {
  Id cid = 0;
  std::size_t net_idx = AcceptedOrthoWireIndex::kExternalNetIdx;
};

void RouteTwoPinPhysicalEdges(
    const FlatRectGrid& grid_index, const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns, const LayoutConfig& cfg,
    double obs_buf, double stub_dist, std::vector<TwoPinRouteJob> jobs,
    AcceptedOrthoWireIndex* wire_index,
    std::vector<std::pair<Id, std::vector<Point>>>* routes_out,
    std::unordered_set<Id>* fallback_set) {
  if (jobs.empty()) {
    return;
  }
  std::sort(jobs.begin(), jobs.end(),
            [](const TwoPinRouteJob& a, const TwoPinRouteJob& b) {
              return a.cid < b.cid;
            });

  const double two_pin_step =
      std::max(8.0, cfg.grid_snap > 0.0 ? cfg.grid_snap * 2.0 : 8.0);
  std::vector<Point> pts_buf;
  pts_buf.reserve(6);

  struct PreparedTwoPin {
    TwoPinRouteJob job;
    PreparedRouteContext ctx;
    unsigned sd = 0;
    unsigned dd = 0;
    bool routed = false;
  };

  std::vector<PreparedTwoPin> preps;
  preps.reserve(jobs.size());
  for (const TwoPinRouteJob& job : jobs) {
    const Conn& c = conns.at(job.cid);
    PreparedRouteContext ctx =
        PrepareRouteContext(grid_index, blocks, c, obs_buf);
    if (!ctx.valid) {
      fallback_set->insert(job.cid);
      continue;
    }
    const unsigned sd = PrimaryPinDir(ctx.src_dirs);
    const unsigned dd = PrimaryPinDir(ctx.dst_dirs);
    preps.push_back({job, std::move(ctx), sd, dd, false});
  }

  auto try_accept = [&](PreparedTwoPin& p,
                        std::initializer_list<Point> list) -> bool {
    pts_buf.assign(list);
    if (!ValidateAndSimplifyPreparedRoute(grid_index, p.ctx, obs_buf,
                                          &pts_buf)) {
      return false;
    }
    if (wire_index->HasNonEquipotentialCollinearOverlap(pts_buf,
                                                        p.job.net_idx)) {
      return false;
    }
    wire_index->AddRoute(pts_buf, p.job.net_idx);
    routes_out->emplace_back(p.job.cid, std::move(pts_buf));
    p.routed = true;
    return true;
  };

  // Pass 1: 0-bend straight-line connections.
  for (PreparedTwoPin& p : preps) {
    const Point a = p.ctx.a;
    const Point b = p.ctx.b;
    const unsigned sd = p.sd;
    const unsigned dd = p.dd;
    if (a.y == b.y && ((sd == kRight && dd == kLeft && b.x > a.x) ||
                       (sd == kLeft && dd == kRight && b.x < a.x))) {
      (void)try_accept(p, {a, b});
    } else if (a.x == b.x && ((sd == kDown && dd == kUp && b.y > a.y) ||
                              (sd == kUp && dd == kDown && b.y < a.y))) {
      (void)try_accept(p, {a, b});
    }
  }

  // Pass 2: 1-bend L-shape connections.
  for (PreparedTwoPin& p : preps) {
    if (p.routed) continue;
    const Point a = p.ctx.a;
    const Point b = p.ctx.b;
    const unsigned sd = p.sd;
    const unsigned dd = p.dd;
    if ((sd & (kLeft | kRight)) && (dd & (kUp | kDown))) {
      const bool dx_fwd = (sd == kRight && (b.x - a.x) >= stub_dist) ||
                          (sd == kLeft && (a.x - b.x) >= stub_dist);
      const bool dy_fwd = (dd == kUp && (b.y - a.y) >= stub_dist) ||
                          (dd == kDown && (a.y - b.y) >= stub_dist);
      if (dx_fwd && dy_fwd) {
        (void)try_accept(p, {a, {b.x, a.y}, b});
      }
    } else if ((sd & (kUp | kDown)) && (dd & (kLeft | kRight))) {
      const bool dy_fwd = (sd == kDown && (b.y - a.y) >= stub_dist) ||
                          (sd == kUp && (a.y - b.y) >= stub_dist);
      const bool dx_fwd = (dd == kLeft && (b.x - a.x) >= stub_dist) ||
                          (dd == kRight && (a.x - b.x) >= stub_dist);
      if (dx_fwd && dy_fwd) {
        (void)try_accept(p, {a, {a.x, b.y}, b});
      }
    }
  }

  // Pass 3: Staggered multi-track routing for remaining 2-pin edges so
  // same-block same-side departures never share collinear segments.
  struct SideEndpoint {
    std::size_t prep_idx = 0;
    bool is_src = true;
    Id cid = 0;
    double along = 0.0;
    double peer_cross = 0.0;
  };
  struct SideKey {
    Id block_id = 0;
    unsigned dir = 0;
    bool operator<(const SideKey& o) const {
      if (block_id != o.block_id) return block_id < o.block_id;
      return dir < o.dir;
    }
  };
  std::map<SideKey, std::vector<SideEndpoint>> side_groups;
  for (std::size_t i = 0; i < preps.size(); ++i) {
    if (preps[i].routed) continue;
    const PreparedTwoPin& p = preps[i];
    const bool s_lr = (p.sd & (kLeft | kRight)) != 0;
    const bool d_lr = (p.dd & (kLeft | kRight)) != 0;
    side_groups[{p.ctx.src_id, p.sd}].push_back(
        {i, true, p.job.cid, s_lr ? p.ctx.a.y : p.ctx.a.x,
         s_lr ? (p.ctx.b.y - p.ctx.a.y) : (p.ctx.b.x - p.ctx.a.x)});
    side_groups[{p.ctx.dst_id, p.dd}].push_back(
        {i, false, p.job.cid, d_lr ? p.ctx.b.y : p.ctx.b.x,
         d_lr ? (p.ctx.a.y - p.ctx.b.y) : (p.ctx.a.x - p.ctx.b.x)});
  }

  std::vector<std::size_t> src_track(preps.size(), 0);
  std::vector<std::size_t> dst_track(preps.size(), 0);
  for (auto& gkv : side_groups) {
    auto& grp = gkv.second;
    if (grp.size() <= 1) continue;
    std::sort(grp.begin(), grp.end(),
              [](const SideEndpoint& a, const SideEndpoint& b) {
                if (OrderedDoubleLess(a.along, b.along)) return true;
                if (OrderedDoubleLess(b.along, a.along)) return false;
                if (a.cid != b.cid) return a.cid < b.cid;
                return a.is_src < b.is_src;
              });
    double flow_sum = 0.0;
    for (const SideEndpoint& ep : grp) {
      flow_sum += ep.peer_cross;
    }
    const bool reverse_tracks = (flow_sum > 0.0);
    const std::size_t m = grp.size();
    for (std::size_t r = 0; r < m; ++r) {
      const std::size_t track = reverse_tracks ? (m - 1u - r) : r;
      if (grp[r].is_src) {
        src_track[grp[r].prep_idx] = track;
      } else {
        dst_track[grp[r].prep_idx] = track;
      }
    }
  }

  for (std::size_t i = 0; i < preps.size(); ++i) {
    PreparedTwoPin& p = preps[i];
    if (p.routed) continue;
    const Point a = p.ctx.a;
    const Point b = p.ctx.b;
    const unsigned sd = p.sd;
    const unsigned dd = p.dd;
    const std::size_t base_ta = src_track[i];
    const std::size_t base_tb = dst_track[i];

    std::vector<std::size_t> track_deltas = {0, 1, 2, 3, 4};
    const std::size_t max_base = std::max(base_ta, base_tb);
    for (std::size_t low = 1; low <= max_base; ++low) {
      track_deltas.push_back(low);
    }

    for (std::size_t d_idx = 0; d_idx < track_deltas.size() && !p.routed;
         ++d_idx) {
      const std::size_t shift = track_deltas[d_idx];
      const std::size_t ta = (d_idx <= 4)
                                 ? (base_ta + shift)
                                 : ((base_ta >= shift) ? (base_ta - shift) : 0);
      const std::size_t tb = (d_idx <= 4)
                                 ? (base_tb + shift)
                                 : ((base_tb >= shift) ? (base_tb - shift) : 0);
      const Point a_exit = StepFromPin(
          a, sd, stub_dist + static_cast<double>(ta) * two_pin_step);
      const Point b_exit = StepFromPin(
          b, dd, stub_dist + static_cast<double>(tb) * two_pin_step);
      if (IsSegmentExternallyBlocked(grid_index, p.ctx, obs_buf, a, a_exit) ||
          IsSegmentExternallyBlocked(grid_index, p.ctx, obs_buf, b_exit, b)) {
        continue;
      }

      if (try_accept(p, {a, a_exit, {b_exit.x, a_exit.y}, b_exit, b})) {
        break;
      }
      if (try_accept(p, {a, a_exit, {a_exit.x, b_exit.y}, b_exit, b})) {
        break;
      }
      if ((sd & (kLeft | kRight)) && (dd & (kLeft | kRight))) {
        if (sd == dd) {
          const double outer_x = (sd == kRight) ? std::max(a_exit.x, b_exit.x)
                                                : std::min(a_exit.x, b_exit.x);
          if (try_accept(p, {a,
                             a_exit,
                             {outer_x, a_exit.y},
                             {outer_x, b_exit.y},
                             b_exit,
                             b})) {
            break;
          }
        } else {
          const double raw_mid_x = 0.5 * (a_exit.x + b_exit.x);
          const double dir_sign = ((ta + tb) % 2 == 0) ? 1.0 : -1.0;
          const double z_off =
              dir_sign * static_cast<double>(std::max(ta, tb)) * two_pin_step;
          for (double cand_mid_x :
               {raw_mid_x + z_off, raw_mid_x, raw_mid_x - z_off}) {
            if (try_accept(p, {a,
                               a_exit,
                               {cand_mid_x, a_exit.y},
                               {cand_mid_x, b_exit.y},
                               b_exit,
                               b})) {
              break;
            }
          }
        }
      } else if ((sd & (kUp | kDown)) && (dd & (kUp | kDown))) {
        if (sd == dd) {
          const double outer_y = (sd == kDown) ? std::max(a_exit.y, b_exit.y)
                                               : std::min(a_exit.y, b_exit.y);
          if (try_accept(p, {a,
                             a_exit,
                             {a_exit.x, outer_y},
                             {b_exit.x, outer_y},
                             b_exit,
                             b})) {
            break;
          }
        } else {
          const double raw_mid_y = 0.5 * (a_exit.y + b_exit.y);
          const double dir_sign = ((ta + tb) % 2 == 0) ? 1.0 : -1.0;
          const double z_off =
              dir_sign * static_cast<double>(std::max(ta, tb)) * two_pin_step;
          for (double cand_mid_y :
               {raw_mid_y + z_off, raw_mid_y, raw_mid_y - z_off}) {
            if (try_accept(p, {a,
                               a_exit,
                               {a_exit.x, cand_mid_y},
                               {b_exit.x, cand_mid_y},
                               b_exit,
                               b})) {
              break;
            }
          }
        }
      }
    }
    if (!p.routed) {
      fallback_set->insert(p.job.cid);
    }
  }
}

namespace {

void RouteThreePhaseBundles(
    const FlatRectGrid& grid_index, const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<EquipotentialNet>& nets,
    const std::vector<Id>& sorted_ids, const LayoutConfig& cfg, double obs_buf,
    double stub_dist, double track_step, std::vector<uint8_t>* covered,
    std::unordered_set<Id>* phase_handled, AcceptedOrthoWireIndex* wire_index,
    std::vector<std::pair<Id, std::vector<Point>>>* routes_out,
    std::unordered_set<Id>* fallback_set) {
  auto target_slot = [&](Id cid) -> std::ptrdiff_t {
    const auto it = std::lower_bound(sorted_ids.begin(), sorted_ids.end(), cid);
    if (it == sorted_ids.end() || *it != cid) {
      return -1;
    }
    return it - sorted_ids.begin();
  };
  bool any_phase_edge = false;
  for (const auto& ehkv : edge_hints) {
    if (ehkv.second.is_physical &&
        ehkv.second.physical_domain == LayoutPhysicalDomain::kElectrical &&
        ehkv.second.phase_index >= 0 && ehkv.second.phase_index <= 2) {
      any_phase_edge = true;
      break;
    }
  }
  if (any_phase_edge) {
    struct PhaseBundleEdge {
      Id cid = 0;
      std::size_t net_idx = AcceptedOrthoWireIndex::kExternalNetIdx;
      int phase = 0;
      Id src_blk = 0;
      Id dst_blk = 0;
      bool reversed = false;
      Point pa{};
      Point pb{};
      unsigned sd = 0;
      unsigned dd = 0;
    };
    std::unordered_map<std::pair<Id, Id>, std::vector<PhaseBundleEdge>,
                       IdPairHash>
        bundle_groups;
    for (std::size_t ni = 0; ni < nets.size(); ++ni) {
      const EquipotentialNet& net = nets[ni];
      if (net.is_rail || net.terminals.size() != 2 ||
          net.domain != LayoutPhysicalDomain::kElectrical) {
        continue;
      }
      for (Id cid : net.conn_ids) {
        const std::ptrdiff_t slot = target_slot(cid);
        if (slot < 0 || (*covered)[static_cast<std::size_t>(slot)]) {
          continue;
        }
        const auto ehit = edge_hints.find(cid);
        if (ehit == edge_hints.end() || !ehit->second.is_physical ||
            ehit->second.physical_domain != LayoutPhysicalDomain::kElectrical ||
            ehit->second.phase_index < 0 || ehit->second.phase_index > 2) {
          continue;
        }
        const Conn& c = conns.at(cid);
        const auto sbit = blocks.find(c.src);
        const auto dbit = blocks.find(c.dst);
        const auto srit = final_rects.find(c.src);
        const auto drit = final_rects.find(c.dst);
        if (sbit == blocks.end() || dbit == blocks.end() ||
            srit == final_rects.end() || drit == final_rects.end()) {
          continue;
        }
        const Pin* sp = FindPinPtr(sbit->second, c.sp);
        const Pin* dp = FindPinPtr(dbit->second, c.dp);
        if (!sp || !dp) {
          continue;
        }
        const Id u_id = std::min(c.src, c.dst);
        const Id v_id = std::max(c.src, c.dst);
        const bool rev = (c.src > c.dst);
        const Point a = PinPosition(srit->second, *sp);
        const Point b = PinPosition(drit->second, *dp);
        PhaseBundleEdge item;
        item.cid = cid;
        item.net_idx = ni;
        item.phase = ehit->second.phase_index;
        item.src_blk = u_id;
        item.dst_blk = v_id;
        item.reversed = rev;
        item.pa = rev ? b : a;
        item.pb = rev ? a : b;
        item.sd = PrimaryPinDir(rev ? dp->dirs : sp->dirs);
        item.dd = PrimaryPinDir(rev ? sp->dirs : dp->dirs);
        bundle_groups[{u_id, v_id}].push_back(item);
      }
    }

    std::vector<std::pair<Id, Id>> group_keys;
    group_keys.reserve(bundle_groups.size());
    for (const auto& kv : bundle_groups) {
      if (kv.second.size() >= 2) {
        group_keys.push_back(kv.first);
      }
    }
    std::sort(group_keys.begin(), group_keys.end());

    for (const auto& gkey : group_keys) {
      auto& group = bundle_groups.at(gkey);
      std::sort(group.begin(), group.end(),
                [](const PhaseBundleEdge& a, const PhaseBundleEdge& b) {
                  if (a.phase != b.phase) {
                    return a.phase < b.phase;
                  }
                  return a.cid < b.cid;
                });
      std::size_t distinct_phases = 1;
      for (std::size_t k = 1; k < group.size(); ++k) {
        if (group[k].phase != group[k - 1].phase) {
          ++distinct_phases;
        }
      }
      if (distinct_phases < 2) {
        continue;
      }

      for (const auto& item : group) {
        phase_handled->insert(item.cid);
        const std::ptrdiff_t slot = target_slot(item.cid);
        if (slot >= 0) {
          (*covered)[static_cast<std::size_t>(slot)] = 1;
        }
      }

      const std::size_t m = group.size();
      const unsigned ref_sd = group.front().sd;
      const unsigned ref_dd = group.front().dd;
      const bool same_dirs = std::all_of(
          group.begin(), group.end(), [&](const PhaseBundleEdge& e) {
            return e.sd == ref_sd && e.dd == ref_dd;
          });
      bool all_horiz_straight =
          same_dirs && ((ref_sd == kRight && ref_dd == kLeft) ||
                        (ref_sd == kLeft && ref_dd == kRight));
      bool all_vert_straight =
          same_dirs && ((ref_sd == kDown && ref_dd == kUp) ||
                        (ref_sd == kUp && ref_dd == kDown));
      double dx_sum = 0.0;
      double dy_sum = 0.0;
      double mid_x_sum = 0.0;
      double mid_y_sum = 0.0;
      double min_ae_x = std::numeric_limits<double>::max();
      double max_ae_x = std::numeric_limits<double>::lowest();
      double min_be_x = std::numeric_limits<double>::max();
      double max_be_x = std::numeric_limits<double>::lowest();
      double min_ae_y = std::numeric_limits<double>::max();
      double max_ae_y = std::numeric_limits<double>::lowest();
      double min_be_y = std::numeric_limits<double>::max();
      double max_be_y = std::numeric_limits<double>::lowest();
      for (const auto& item : group) {
        const Point ae = StepFromPin(item.pa, item.sd, stub_dist);
        const Point be = StepFromPin(item.pb, item.dd, stub_dist);
        min_ae_x = std::min(min_ae_x, ae.x);
        max_ae_x = std::max(max_ae_x, ae.x);
        min_be_x = std::min(min_be_x, be.x);
        max_be_x = std::max(max_be_x, be.x);
        min_ae_y = std::min(min_ae_y, ae.y);
        max_ae_y = std::max(max_ae_y, ae.y);
        min_be_y = std::min(min_be_y, be.y);
        max_be_y = std::max(max_be_y, be.y);
        dx_sum += (item.pb.x - item.pa.x);
        dy_sum += (item.pb.y - item.pa.y);
        mid_x_sum += 0.5 * (ae.x + be.x);
        mid_y_sum += 0.5 * (ae.y + be.y);
        if (std::abs(item.pa.y - item.pb.y) > kGeomEps ||
            (ref_sd == kRight && !(item.pb.x > item.pa.x)) ||
            (ref_sd == kLeft && !(item.pb.x < item.pa.x))) {
          all_horiz_straight = false;
        }
        if (std::abs(item.pa.x - item.pb.x) > kGeomEps ||
            (ref_sd == kDown && !(item.pb.y > item.pa.y)) ||
            (ref_sd == kUp && !(item.pb.y < item.pa.y))) {
          all_vert_straight = false;
        }
      }
      const double base_mid_x = mid_x_sum / static_cast<double>(m);
      const double base_mid_y = mid_y_sum / static_cast<double>(m);
      const double bundle_step =
          (cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap))
              ? (std::ceil(track_step / cfg.grid_snap - 1e-9) * cfg.grid_snap)
              : track_step;
      const double snapped_mid_x = SnapVal(base_mid_x, cfg.grid_snap);
      const double snapped_mid_y = SnapVal(base_mid_y, cfg.grid_snap);
      const double center_idx = std::floor(0.5 * static_cast<double>(m - 1));
      const double y_order_sign =
          (m >= 2 && group.back().pa.y < group.front().pa.y) ? -1.0 : 1.0;
      const double x_order_sign =
          (m >= 2 && group.back().pa.x < group.front().pa.x) ? -1.0 : 1.0;
      const double y_dst_order_sign =
          (m >= 2 && group.back().pb.y < group.front().pb.y) ? -1.0 : 1.0;
      const double x_dst_order_sign =
          (m >= 2 && group.back().pb.x < group.front().pb.x) ? -1.0 : 1.0;

      std::vector<std::vector<Point>> accepted_bundle_wires;
      accepted_bundle_wires.reserve(m);
      for (std::size_t k = 0; k < m; ++k) {
        const PhaseBundleEdge& item = group[k];
        const Conn& c = conns.at(item.cid);
        const PreparedRouteContext ctx =
            PrepareRouteContext(grid_index, blocks, c, obs_buf);
        if (!ctx.valid) {
          fallback_set->insert(item.cid);
          continue;
        }

        const Point ae = StepFromPin(item.pa, item.sd, stub_dist);
        const Point be = StepFromPin(item.pb, item.dd, stub_dist);
        const bool horiz_pair = (item.sd & (kLeft | kRight)) != 0 &&
                                (item.dd & (kLeft | kRight)) != 0;
        const bool vert_pair =
            (item.sd & (kUp | kDown)) != 0 && (item.dd & (kUp | kDown)) != 0;
        std::vector<Point> pts;
        if (all_horiz_straight || all_vert_straight) {
          pts = {item.pa, item.pb};
        } else if (horiz_pair || vert_pair) {
          const bool same_side = (item.sd == item.dd);
          const double out_dir =
              (item.sd == kRight || item.sd == kDown) ? 1.0 : -1.0;
          const double d_prim = horiz_pair ? dx_sum : dy_sum;
          const double d_cross = horiz_pair ? dy_sum : dx_sum;
          const double cross_order = horiz_pair ? y_order_sign : x_order_sign;
          double mid_prim = horiz_pair ? snapped_mid_x : snapped_mid_y;
          if (same_side) {
            const bool max_side = (item.sd == kRight || item.sd == kDown);
            const double raw_outer =
                horiz_pair ? (max_side ? std::max(max_ae_x, max_be_x)
                                       : std::min(min_ae_x, min_be_x))
                           : (max_side ? std::max(max_ae_y, max_be_y)
                                       : std::min(min_ae_y, min_be_y));
            double outer = raw_outer;
            if (cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap)) {
              outer =
                  (max_side ? std::ceil(raw_outer / cfg.grid_snap - 1e-9)
                            : std::floor(raw_outer / cfg.grid_snap + 1e-9)) *
                  cfg.grid_snap;
            }
            const std::size_t slot_k =
                (d_cross * cross_order >= 0.0) ? (m - 1 - k) : k;
            mid_prim =
                outer + out_dir * static_cast<double>(slot_k) * bundle_step;
          } else {
            const double travel = (d_prim >= 0.0) ? 1.0 : -1.0;
            const double step_offset =
                ((travel * d_cross * cross_order >= 0.0)
                     ? (center_idx - static_cast<double>(k))
                     : (static_cast<double>(k) - center_idx)) *
                bundle_step;
            mid_prim += step_offset;
          }
          if (horiz_pair) {
            pts = {item.pa,          ae, {mid_prim, ae.y},
                   {mid_prim, be.y}, be, item.pb};
          } else {
            pts = {item.pa,          ae, {ae.x, mid_prim},
                   {be.x, mid_prim}, be, item.pb};
          }
        } else {
          const bool src_horiz = (item.sd & (kLeft | kRight)) != 0;
          const bool fwd_x =
              src_horiz
                  ? ((item.sd == kRight && item.pb.x > item.pa.x + stub_dist) ||
                     (item.sd == kLeft && item.pb.x < item.pa.x - stub_dist))
                  : ((item.dd == kLeft && item.pa.x < item.pb.x - stub_dist) ||
                     (item.dd == kRight && item.pa.x > item.pb.x + stub_dist));
          const bool fwd_y =
              src_horiz
                  ? ((item.dd == kUp && item.pa.y < item.pb.y - stub_dist) ||
                     (item.dd == kDown && item.pa.y > item.pb.y + stub_dist))
                  : ((item.sd == kDown && item.pb.y > item.pa.y + stub_dist) ||
                     (item.sd == kUp && item.pb.y < item.pa.y - stub_dist));
          if (fwd_x && fwd_y) {
            const Point elbow = src_horiz ? Point{item.pb.x, item.pa.y}
                                          : Point{item.pa.x, item.pb.y};
            pts = {item.pa, elbow, item.pb};
          } else {
            const double d_a = src_horiz ? dy_sum : dx_sum;
            const double d_b = src_horiz ? dx_sum : dy_sum;
            const double ord_a = src_horiz ? y_order_sign : x_order_sign;
            const double ord_b =
                src_horiz ? x_dst_order_sign : y_dst_order_sign;
            const std::size_t idx_a = (d_a * ord_a >= 0.0) ? (m - 1 - k) : k;
            const std::size_t idx_b = (d_b * ord_b >= 0.0) ? k : (m - 1 - k);
            const Point ae_k = StepFromPin(
                item.pa, item.sd,
                stub_dist + static_cast<double>(idx_a) * bundle_step);
            const Point be_k = StepFromPin(
                item.pb, item.dd,
                stub_dist + static_cast<double>(idx_b) * bundle_step);
            const Point corner =
                src_horiz ? Point{ae_k.x, be_k.y} : Point{be_k.x, ae_k.y};
            pts = {item.pa, ae_k, corner, be_k, item.pb};
          }
        }

        if (item.reversed) {
          std::reverse(pts.begin(), pts.end());
        }

        bool clean =
            ValidateAndSimplifyPreparedRoute(grid_index, ctx, obs_buf, &pts);
        if (clean) {
          for (const auto& prev : accepted_bundle_wires) {
            for (std::size_t i = 1; i < pts.size() && clean; ++i) {
              for (std::size_t j = 1; j < prev.size(); ++j) {
                if (OrthoSegmentsTouchOrOverlap(pts[i - 1], pts[i], prev[j - 1],
                                                prev[j])) {
                  clean = false;
                  break;
                }
              }
            }
            if (!clean) {
              break;
            }
          }
        }
        if (clean) {
          accepted_bundle_wires.push_back(pts);
          wire_index->AddRoute(pts, item.net_idx);
          routes_out->emplace_back(item.cid, std::move(pts));
        } else {
          fallback_set->insert(item.cid);
        }
      }
    }
  }
}

void RoutePowerGroundRailNet(
    const FlatRectGrid& grid_index, const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::vector<EquipotentialNet>& nets, const EquipotentialNet& net,
    std::size_t net_idx, const std::vector<Id>& active_conns,
    const LayoutConfig& cfg, std::size_t phys_block_count, bool has_bbox,
    const Rect& global_bbox, double obs_buf, double stub_dist,
    double track_step, std::size_t* top_rail_idx, std::size_t* bot_rail_idx,
    AcceptedOrthoWireIndex* wire_index,
    std::vector<std::pair<Id, std::vector<Point>>>* routes_out,
    std::unordered_set<Id>* fallback_set) {
  double min_x = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double sum_y = 0.0;
  std::size_t valid_terms = 0;
  for (const TerminalRef& tr : net.terminals) {
    const auto bit = blocks.find(tr.block_id);
    const auto rit = final_rects.find(tr.block_id);
    if (bit == blocks.end() || rit == final_rects.end()) {
      continue;
    }
    const Pin* pin = FindPinPtr(bit->second, tr.pin_id);
    if (!pin) {
      continue;
    }
    const Point pt = PinPosition(rit->second, *pin);
    min_x = std::min(min_x, pt.x);
    max_x = std::max(max_x, pt.x);
    sum_y += pt.y;
    ++valid_terms;
  }

  if (net.terminals.size() > kMaxSteinerTerminals ||
      phys_block_count > cfg.ladder_max_blocks || !has_bbox ||
      valid_terms == 0 || (max_x - min_x) > 4000.0) {
    fallback_set->insert(active_conns.begin(), active_conns.end());
    return;
  }

  bool place_top = false;
  if (net.is_power_rail && !net.is_ground_rail) {
    place_top = true;
  } else if (net.is_ground_rail && !net.is_power_rail) {
    place_top = false;
  } else {
    const double avg_y = sum_y / static_cast<double>(valid_terms);
    const double mid_y = 0.5 * (global_bbox.t + global_bbox.b);
    place_top = avg_y < mid_y;
  }

  const std::size_t rail_slot =
      place_top ? (*top_rail_idx)++ : (*bot_rail_idx)++;
  const double bus_offset =
      stub_dist + obs_buf + track_step * static_cast<double>(rail_slot);
  const double raw_bus_y =
      place_top ? (global_bbox.t - bus_offset) : (global_bbox.b + bus_offset);
  double bus_y = SnapValOutward(raw_bus_y, cfg.grid_snap, place_top);
  if (!place_top) {
    double max_other_b = std::numeric_limits<double>::lowest();
    double min_gnd_t = std::numeric_limits<double>::max();
    bool has_other = false;
    bool has_gnd = false;
    for (const TerminalRef& tr : net.terminals) {
      const auto rit = final_rects.find(tr.block_id);
      if (rit == final_rects.end()) {
        continue;
      }
      const auto hit = hints.find(tr.block_id);
      const bool is_gnd =
          (hit != hints.end() &&
           hit->second.electrical_role == ElectricalRole::kGroundRef);
      const double tpad =
          (hit != hints.end()) ? hit->second.label_top_pad : 0.0;
      const double bpad =
          (hit != hints.end()) ? hit->second.label_bottom_pad : 0.0;
      if (is_gnd) {
        min_gnd_t = std::min(min_gnd_t, rit->second.t - tpad);
        has_gnd = true;
      } else {
        max_other_b = std::max(max_other_b, rit->second.b + bpad);
        has_other = true;
      }
    }
    const double corridor_lo = max_other_b + stub_dist;
    const double corridor_hi = min_gnd_t - stub_dist;
    if (has_gnd && has_other && corridor_lo <= corridor_hi) {
      const double inner_raw = 0.5 * (corridor_lo + corridor_hi);
      const double inner_y = std::clamp(SnapVal(inner_raw, cfg.grid_snap),
                                        corridor_lo, corridor_hi);
      const Rect bus_band{min_x - stub_dist, inner_y - obs_buf,
                          max_x + stub_dist, inner_y + obs_buf};
      const bool clear =
          grid_index.ForEachCandidate(bus_band, [&](std::size_t oi) {
            return !Crosses({bus_band.l, inner_y}, {bus_band.r, inner_y},
                            grid_index.rects[oi].Pad(obs_buf));
          });
      if (clear) {
        bus_y = inner_y;
      }
    }

    if (phys_block_count <= cfg.ladder_max_blocks) {
      std::unordered_set<Id> rail_blks;
      rail_blks.reserve(net.terminals.size());
      for (const TerminalRef& tr : net.terminals) {
        rail_blks.insert(tr.block_id);
      }
      std::unordered_map<Id, bool> has_horiz_phys;
      std::unordered_map<Id, std::vector<const EquipotentialNet*>>
          up_nonrail_nets;
      for (const EquipotentialNet& onet : nets) {
        if (onet.is_rail) {
          continue;
        }
        for (const TerminalRef& otr : onet.terminals) {
          if (!rail_blks.count(otr.block_id)) {
            continue;
          }
          const auto bit = blocks.find(otr.block_id);
          if (bit == blocks.end()) {
            continue;
          }
          const Pin* op = FindPinPtr(bit->second, otr.pin_id);
          if (!op) {
            continue;
          }
          const unsigned odir = PrimaryPinDir(op->dirs);
          if (odir == kLeft || odir == kRight) {
            has_horiz_phys[otr.block_id] = true;
          } else if (odir == kUp) {
            up_nonrail_nets[otr.block_id].push_back(&onet);
          }
        }
      }
      double min_shunt_top = std::numeric_limits<double>::max();
      double max_shunt_raw_b = std::numeric_limits<double>::lowest();
      double max_shunt_bot_pad = 0.0;
      bool has_shunts = false;
      double min_spine_y = std::numeric_limits<double>::max();
      double max_spine_y = std::numeric_limits<double>::lowest();
      double sum_spine_y = 0.0;
      std::size_t spine_cnt = 0;
      for (const TerminalRef& tr : net.terminals) {
        const auto hit = hints.find(tr.block_id);
        const bool is_gnd =
            (hit != hints.end() &&
             hit->second.electrical_role == ElectricalRole::kGroundRef);
        if (is_gnd || has_horiz_phys.count(tr.block_id)) {
          continue;
        }
        const auto unit_it = up_nonrail_nets.find(tr.block_id);
        if (unit_it == up_nonrail_nets.end() || unit_it->second.empty()) {
          continue;
        }
        const auto rit = final_rects.find(tr.block_id);
        if (rit == final_rects.end()) {
          continue;
        }
        has_shunts = true;
        min_shunt_top = std::min(min_shunt_top, rit->second.t);
        max_shunt_raw_b = std::max(max_shunt_raw_b, rit->second.b);
        if (hit != hints.end()) {
          max_shunt_bot_pad =
              std::max(max_shunt_bot_pad, hit->second.label_bottom_pad);
        }
        for (const EquipotentialNet* snet : unit_it->second) {
          for (const TerminalRef& str : snet->terminals) {
            if (str.block_id == tr.block_id) {
              continue;
            }
            const auto sbit = blocks.find(str.block_id);
            const auto srit = final_rects.find(str.block_id);
            if (sbit == blocks.end() || srit == final_rects.end()) {
              continue;
            }
            const Pin* sp = FindPinPtr(sbit->second, str.pin_id);
            if (!sp) {
              continue;
            }
            const unsigned sdir = PrimaryPinDir(sp->dirs);
            if (sdir == kLeft || sdir == kRight) {
              const double sy = PinPosition(srit->second, *sp).y;
              min_spine_y = std::min(min_spine_y, sy);
              max_spine_y = std::max(max_spine_y, sy);
              sum_spine_y += sy;
              ++spine_cnt;
            }
          }
        }
      }
      if (has_shunts && spine_cnt > 0 && (max_spine_y - min_spine_y) <= 10.0) {
        const double spine_axis_y =
            sum_spine_y / static_cast<double>(spine_cnt);
        if (min_shunt_top > spine_axis_y + 1.0) {
          const double top_drop = min_shunt_top - spine_axis_y;
          const double bottom_drop =
              std::max(top_drop, max_shunt_bot_pad + stub_dist + obs_buf);
          const double sym_bus_y =
              SnapValOutward(max_shunt_raw_b + bottom_drop +
                                 track_step * static_cast<double>(rail_slot),
                             cfg.grid_snap, false);
          if ((!has_gnd || sym_bus_y <= corridor_hi + 1e-6) &&
              sym_bus_y >= corridor_lo - 1e-6) {
            const Rect sym_band{min_x - stub_dist, sym_bus_y - obs_buf,
                                max_x + stub_dist, sym_bus_y + obs_buf};
            const bool sym_clear =
                grid_index.ForEachCandidate(sym_band, [&](std::size_t oi) {
                  return !Crosses({sym_band.l, sym_bus_y},
                                  {sym_band.r, sym_bus_y},
                                  grid_index.rects[oi].Pad(obs_buf));
                });
            if (sym_clear) {
              bus_y = sym_bus_y;
            }
          }
        }
      }
    }
  }

  for (Id cid : active_conns) {
    const Conn& c = conns.at(cid);
    const Block& sb = blocks.at(c.src);
    const Block& db = blocks.at(c.dst);
    const Rect& sr = final_rects.at(c.src);
    const Rect& dr = final_rects.at(c.dst);
    const Pin* sp = FindPinPtr(sb, c.sp);
    const Pin* dp = FindPinPtr(db, c.dp);
    if (!sp || !dp) {
      fallback_set->insert(cid);
      continue;
    }
    const Point a = PinPosition(sr, *sp);
    const Point b = PinPosition(dr, *dp);
    const Point a_exit = StepFromPin(a, PrimaryPinDir(sp->dirs), stub_dist);
    const Point b_exit = StepFromPin(b, PrimaryPinDir(dp->dirs), stub_dist);
    std::vector<Point> pts = {
        a, a_exit, {a_exit.x, bus_y}, {b_exit.x, bus_y}, b_exit, b};
    if (ValidateAndSimplifyElectricalRoute(grid_index, blocks, c, obs_buf,
                                           &pts)) {
      wire_index->AddRoute(pts, net_idx);
      routes_out->emplace_back(cid, std::move(pts));
    } else {
      fallback_set->insert(cid);
    }
  }
}

void RouteMultiPinSteinerNet(
    const FlatRectGrid& grid_index, const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, Rect>& final_rects,
    const EquipotentialNet& net, std::size_t net_idx,
    const std::vector<Id>& active_conns, const LayoutConfig& cfg,
    double obs_buf, double stub_dist, AcceptedOrthoWireIndex* wire_index,
    std::vector<std::pair<Id, std::vector<Point>>>* routes_out,
    std::unordered_set<Id>* fallback_set) {
  if (net.terminals.size() > kMaxSteinerTerminals) {
    fallback_set->insert(active_conns.begin(), active_conns.end());
    return;
  }

  {
    struct TapTerm {
      Point pt{};
      unsigned dir = 0;
    };
    std::vector<TapTerm> h_terms;
    std::vector<TapTerm> v_terms;
    bool valid_terms = true;
    for (const TerminalRef& tr : net.terminals) {
      const auto bit = blocks.find(tr.block_id);
      const auto rit = final_rects.find(tr.block_id);
      if (bit == blocks.end() || rit == final_rects.end()) {
        valid_terms = false;
        break;
      }
      const Pin* pin = FindPinPtr(bit->second, tr.pin_id);
      if (!pin) {
        valid_terms = false;
        break;
      }
      const Point pt = PinPosition(rit->second, *pin);
      const unsigned pdir = PrimaryPinDir(pin->dirs);
      if (pdir == kLeft || pdir == kRight) {
        h_terms.push_back({pt, pdir});
      } else if (pdir == kUp || pdir == kDown) {
        v_terms.push_back({pt, pdir});
      } else {
        valid_terms = false;
        break;
      }
    }
    if (valid_terms && !h_terms.empty() && !v_terms.empty()) {
      auto try_collinear_tap = [&](bool horiz_trunk) -> bool {
        const auto& trunk_terms = horiz_trunk ? h_terms : v_terms;
        const auto& tap_terms = horiz_trunk ? v_terms : h_terms;
        const double trunk_c =
            horiz_trunk ? trunk_terms.front().pt.y : trunk_terms.front().pt.x;
        for (const TapTerm& tt : trunk_terms) {
          const double c = horiz_trunk ? tt.pt.y : tt.pt.x;
          if (std::abs(c - trunk_c) > 1e-3) {
            return false;
          }
        }
        bool all_pos = true;
        bool all_neg = true;
        const unsigned dir_pos = horiz_trunk ? kUp : kLeft;
        const unsigned dir_neg = horiz_trunk ? kDown : kRight;
        for (const TapTerm& tp : tap_terms) {
          const double c = horiz_trunk ? tp.pt.y : tp.pt.x;
          if (!(c > trunk_c + 1e-3 && tp.dir == dir_pos)) {
            all_pos = false;
          }
          if (!(c < trunk_c - 1e-3 && tp.dir == dir_neg)) {
            all_neg = false;
          }
        }
        if (!all_pos && !all_neg) {
          return false;
        }
        std::vector<std::pair<Id, std::vector<Point>>> tap_routes;
        tap_routes.reserve(active_conns.size());
        for (Id cid : active_conns) {
          const Conn& c = conns.at(cid);
          const Pin* sp = FindPinPtr(blocks.at(c.src), c.sp);
          const Pin* dp = FindPinPtr(blocks.at(c.dst), c.dp);
          if (!sp || !dp) {
            return false;
          }
          const Point pa = PinPosition(final_rects.at(c.src), *sp);
          const Point pb = PinPosition(final_rects.at(c.dst), *dp);
          const unsigned sd = PrimaryPinDir(sp->dirs);
          const unsigned dd = PrimaryPinDir(dp->dirs);
          const bool s_trunk = horiz_trunk ? (sd == kLeft || sd == kRight)
                                           : (sd == kUp || sd == kDown);
          const bool d_trunk = horiz_trunk ? (dd == kLeft || dd == kRight)
                                           : (dd == kUp || dd == kDown);
          auto make_trunk_pt = [&](Point pt) -> Point {
            return horiz_trunk ? Point{pt.x, trunk_c} : Point{trunk_c, pt.y};
          };
          std::vector<Point> pts;
          if (s_trunk && d_trunk) {
            pts = {pa, pb};
          } else if (s_trunk && !d_trunk) {
            pts = {pa, make_trunk_pt(pb), pb};
          } else if (!s_trunk && d_trunk) {
            pts = {pa, make_trunk_pt(pa), pb};
          } else {
            pts = {pa, make_trunk_pt(pa), make_trunk_pt(pb), pb};
          }
          if (!ValidateAndSimplifyElectricalRoute(grid_index, blocks, c,
                                                  obs_buf, &pts)) {
            return false;
          }
          tap_routes.emplace_back(cid, std::move(pts));
        }
        for (auto& tr_route : tap_routes) {
          wire_index->AddRoute(tr_route.second, net_idx);
          routes_out->push_back(std::move(tr_route));
        }
        return true;
      };
      if (try_collinear_tap(true) || try_collinear_tap(false)) {
        return;
      }
    }
  }

  std::vector<Point> anchors;
  anchors.reserve(net.terminals.size());
  std::map<TerminalRef, Point> anchor_map;
  for (const TerminalRef& tr : net.terminals) {
    const auto bit = blocks.find(tr.block_id);
    const auto rit = final_rects.find(tr.block_id);
    if (bit == blocks.end() || rit == final_rects.end()) {
      continue;
    }
    const Pin* pin = FindPinPtr(bit->second, tr.pin_id);
    if (!pin) {
      continue;
    }
    const Point pt = PinPosition(rit->second, *pin);
    const Point anc =
        QuantizePoint(StepFromPin(pt, PrimaryPinDir(pin->dirs), stub_dist));
    anchor_map.emplace(tr, anc);
    anchors.push_back(anc);
  }

  const SteinerTreeResult steiner =
      BuildHvwRsmtWithStaggeredT(anchors, cfg.grid_snap);
  if (steiner.segments.empty()) {
    fallback_set->insert(active_conns.begin(), active_conns.end());
    return;
  }
  std::vector<RawSegment> raw_segs;
  raw_segs.reserve(steiner.segments.size());
  for (const SteinerSegment& seg : steiner.segments) {
    raw_segs.push_back({seg.a, seg.b});
  }
  const PlanarOrthoGraph tree_graph = PlanarizeSegments(raw_segs, anchors);

  for (Id cid : active_conns) {
    const Conn& c = conns.at(cid);
    const Block& sb = blocks.at(c.src);
    const Block& db = blocks.at(c.dst);
    const Rect& sr = final_rects.at(c.src);
    const Rect& dr = final_rects.at(c.dst);
    const Pin* sp = FindPinPtr(sb, c.sp);
    const Pin* dp = FindPinPtr(db, c.dp);
    const auto ait = anchor_map.find({c.src, c.sp});
    const auto bit_anc = anchor_map.find({c.dst, c.dp});
    if (!sp || !dp || ait == anchor_map.end() || bit_anc == anchor_map.end()) {
      fallback_set->insert(cid);
      continue;
    }
    const std::vector<Point> spine =
        FindShortestSteinerPath(tree_graph, ait->second, bit_anc->second);
    if (spine.empty()) {
      fallback_set->insert(cid);
      continue;
    }
    const Point pin_a = PinPosition(sr, *sp);
    const Point pin_b = PinPosition(dr, *dp);
    const Point a_exit = StepFromPin(pin_a, PrimaryPinDir(sp->dirs), stub_dist);
    const Point b_exit = StepFromPin(pin_b, PrimaryPinDir(dp->dirs), stub_dist);
    std::vector<Point> pts =
        StitchPinToSteinerSpine(pin_a, a_exit, spine, b_exit, pin_b);
    if (ValidateAndSimplifyElectricalRoute(grid_index, blocks, c, obs_buf,
                                           &pts)) {
      wire_index->AddRoute(pts, net_idx);
      routes_out->emplace_back(cid, std::move(pts));
    } else {
      fallback_set->insert(cid);
    }
  }
}

}  // namespace

void RouteElectricalNetsAndValidate(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<Id>& target_conn_ids, const LayoutConfig& cfg,
    const std::vector<EquipotentialNet>* precomputed_nets,
    std::vector<std::pair<Id, std::vector<Point>>>* routes_out,
    std::unordered_set<Id>* fallback_set) {
  if (target_conn_ids.empty()) {
    return;
  }

  const FlatRectGrid grid_index(final_rects, 96.0);

  std::vector<Id> sorted_targets;
  const std::vector<Id>* sorted_ptr = &target_conn_ids;
  if (!std::is_sorted(target_conn_ids.begin(), target_conn_ids.end())) {
    sorted_targets = target_conn_ids;
    std::sort(sorted_targets.begin(), sorted_targets.end());
    sorted_ptr = &sorted_targets;
  }
  const std::vector<Id>& sorted_ids = *sorted_ptr;
  auto target_slot = [&](Id cid) -> std::ptrdiff_t {
    const auto it = std::lower_bound(sorted_ids.begin(), sorted_ids.end(), cid);
    if (it == sorted_ids.end() || *it != cid) {
      return -1;
    }
    return it - sorted_ids.begin();
  };

  std::vector<uint8_t> covered(sorted_ids.size(), 0);
  std::vector<uint8_t> is_phys_blk(grid_index.ids.size(), 0);
  std::size_t valid_conn_count = 0;
  for (std::size_t ti = 0; ti < sorted_ids.size(); ++ti) {
    const Id cid = sorted_ids[ti];
    const auto cit = conns.find(cid);
    if (cit == conns.end()) {
      covered[ti] = 1;
      continue;
    }
    if (cit->second.src == cit->second.dst) {
      fallback_set->insert(cid);
      covered[ti] = 1;
      continue;
    }
    ++valid_conn_count;
    const auto sit = grid_index.id_to_idx.find(cit->second.src);
    if (sit != grid_index.id_to_idx.end()) {
      is_phys_blk[sit->second] = 1;
    }
    const auto dit = grid_index.id_to_idx.find(cit->second.dst);
    if (dit != grid_index.id_to_idx.end()) {
      is_phys_blk[dit->second] = 1;
    }
  }
  for (const auto& kv : hints) {
    if (kv.second.is_physical) {
      const auto rit = grid_index.id_to_idx.find(kv.first);
      if (rit != grid_index.id_to_idx.end()) {
        is_phys_blk[rit->second] = 1;
      }
    }
  }
  if (valid_conn_count == 0) {
    return;
  }
  std::size_t phys_block_count = 0;
  for (uint8_t flag : is_phys_blk) {
    phys_block_count += flag;
  }

  std::vector<EquipotentialNet> owned_nets;
  const std::vector<EquipotentialNet>* nets_ptr = precomputed_nets;
  if (!nets_ptr) {
    std::unordered_map<Id, Conn> sub_conns;
    sub_conns.reserve(valid_conn_count);
    for (std::size_t ti = 0; ti < sorted_ids.size(); ++ti) {
      if (!covered[ti]) {
        const Id cid = sorted_ids[ti];
        sub_conns.emplace(cid, conns.at(cid));
      }
    }
    owned_nets =
        BuildEquipotentialNets(blocks, sub_conns, hints, edge_hints, cfg);
    nets_ptr = &owned_nets;
  }
  const std::vector<EquipotentialNet>& nets = *nets_ptr;

  Rect global_bbox{};
  bool has_bbox = false;
  for (const auto& kv : final_rects) {
    const auto hit = hints.find(kv.first);
    const double top_pad =
        (hit != hints.end()) ? hit->second.label_top_pad : 0.0;
    const double bot_pad =
        (hit != hints.end()) ? hit->second.label_bottom_pad : 0.0;
    const Rect padded{kv.second.l, kv.second.t - top_pad, kv.second.r,
                      kv.second.b + bot_pad};
    if (!has_bbox) {
      global_bbox = padded;
      has_bbox = true;
    } else {
      global_bbox.l = std::min(global_bbox.l, padded.l);
      global_bbox.t = std::min(global_bbox.t, padded.t);
      global_bbox.r = std::max(global_bbox.r, padded.r);
      global_bbox.b = std::max(global_bbox.b, padded.b);
    }
  }

  const double obs_buf = std::max(0.0, cfg.obstacle_buffer);
  const double stub_dist =
      std::max({cfg.corridor_end_clearance, obs_buf + 4.0,
                cfg.grid_snap > 0.0 ? cfg.grid_snap : 5.0});
  const double track_step = std::max(8.0, cfg.wire_channel_step);

  routes_out->reserve(routes_out->size() + valid_conn_count);
  std::vector<Id> active_conns;
  std::vector<TwoPinRouteJob> two_pin_jobs;
  two_pin_jobs.reserve(valid_conn_count);
  AcceptedOrthoWireIndex wire_index;
  std::size_t top_rail_idx = 0;
  std::size_t bot_rail_idx = 0;

  // Phase E2: Detect & route 3-phase electrical wire bundles (phase_index
  // 0..2).
  std::unordered_set<Id> phase_handled;
  RouteThreePhaseBundles(grid_index, blocks, conns, final_rects, edge_hints,
                         nets, sorted_ids, cfg, obs_buf, stub_dist, track_step,
                         &covered, &phase_handled, &wire_index, routes_out,
                         fallback_set);

  for (std::size_t net_idx = 0; net_idx < nets.size(); ++net_idx) {
    const EquipotentialNet& net = nets[net_idx];
    active_conns.clear();
    for (Id cid : net.conn_ids) {
      if (phase_handled.count(cid)) {
        continue;
      }
      const std::ptrdiff_t slot = target_slot(cid);
      if (slot >= 0 && !covered[static_cast<std::size_t>(slot)]) {
        active_conns.push_back(cid);
        covered[static_cast<std::size_t>(slot)] = 1;
      }
    }
    if (active_conns.empty()) {
      continue;
    }

    if (net.is_rail) {
      RoutePowerGroundRailNet(
          grid_index, blocks, conns, final_rects, hints, nets, net, net_idx,
          active_conns, cfg, phys_block_count, has_bbox, global_bbox, obs_buf,
          stub_dist, track_step, &top_rail_idx, &bot_rail_idx, &wire_index,
          routes_out, fallback_set);
      continue;
    }

    if (net.terminals.size() >= 3) {
      RouteMultiPinSteinerNet(grid_index, blocks, conns, final_rects, net,
                              net_idx, active_conns, cfg, obs_buf, stub_dist,
                              &wire_index, routes_out, fallback_set);
      continue;
    }

    for (Id cid : active_conns) {
      two_pin_jobs.push_back({cid, net_idx});
    }
  }

  RouteTwoPinPhysicalEdges(grid_index, blocks, conns, cfg, obs_buf, stub_dist,
                           std::move(two_pin_jobs), &wire_index, routes_out,
                           fallback_set);

  for (std::size_t ti = 0; ti < sorted_ids.size(); ++ti) {
    if (!covered[ti]) {
      fallback_set->insert(sorted_ids[ti]);
    }
  }
}

}  // namespace electrical_detail

}  // namespace localroute
