#include "localroute/electrical_layout.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <queue>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "busbar_sld_layout.h"
#include "geometry_utils.h"

namespace localroute {
namespace {

constexpr double kGeomEps = 1e-6;
constexpr double kPlanarEps = 1e-4;
constexpr double kQuantScale = 1e4;
constexpr double kMinStaggerSeg = 1e-3;
constexpr std::size_t kMaxSteinerTerminals = 64;

bool OrderedDoubleLess(double a, double b) {
  const bool fa = std::isfinite(a);
  const bool fb = std::isfinite(b);
  if (fa != fb) {
    return fa;  // Finite values always precede NaN / Inf.
  }
  if (!fa) {
    return false;
  }
  return a < b;
}

double QuantizeCoord(double v) {
  if (!std::isfinite(v)) {
    return v;
  }
  const double q = std::round(v * kQuantScale) / kQuantScale;
  return (q == 0.0) ? 0.0 : q;
}

Point QuantizePoint(Point p) {
  return {QuantizeCoord(p.x), QuantizeCoord(p.y)};
}

bool IsNonElectricalPhysicalDomain(LayoutPhysicalDomain domain) {
  return domain == LayoutPhysicalDomain::kMechanical ||
         domain == LayoutPhysicalDomain::kThermal ||
         domain == LayoutPhysicalDomain::kTwoPhase;
}

double SnapVal(double v, double grid) {
  if (grid <= 0.0 || !std::isfinite(v)) {
    return v;
  }
  return std::round(v / grid) * grid;
}

double SnapValOutward(double v, double grid, bool upward) {
  if (grid <= 0.0 || !std::isfinite(v)) {
    return v;
  }
  return upward ? (std::floor(v / grid) * grid)
                : (std::ceil(v / grid) * grid);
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

bool FinitePt(Point p) {
  return std::isfinite(p.x) && std::isfinite(p.y) &&
         std::max(std::abs(p.x), std::abs(p.y)) <= 5e7;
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
  const bool a_horiz = std::abs(a0.y - a1.y) <= eps;
  const bool a_vert = std::abs(a0.x - a1.x) <= eps;
  const bool b_horiz = std::abs(b0.y - b1.y) <= eps;
  const bool b_vert = std::abs(b0.x - b1.x) <= eps;

  if (a_horiz && b_horiz) {
    if (std::abs(a0.y - b0.y) > eps) {
      return false;
    }
    const double ax0 = std::min(a0.x, a1.x);
    const double ax1 = std::max(a0.x, a1.x);
    const double bx0 = std::min(b0.x, b1.x);
    const double bx1 = std::max(b0.x, b1.x);
    return std::max(ax0, bx0) <= std::min(ax1, bx1) + eps;
  }
  if (a_vert && b_vert) {
    if (std::abs(a0.x - b0.x) > eps) {
      return false;
    }
    const double ay0 = std::min(a0.y, a1.y);
    const double ay1 = std::max(a0.y, a1.y);
    const double by0 = std::min(b0.y, b1.y);
    const double by1 = std::max(b0.y, b1.y);
    return std::max(ay0, by0) <= std::min(ay1, by1) + eps;
  }
  if (a_horiz && b_vert) {
    const double hx0 = std::min(a0.x, a1.x);
    const double hx1 = std::max(a0.x, a1.x);
    const double hy = 0.5 * (a0.y + a1.y);
    const double vx = 0.5 * (b0.x + b1.x);
    const double vy0 = std::min(b0.y, b1.y);
    const double vy1 = std::max(b0.y, b1.y);
    return vx >= hx0 - eps && vx <= hx1 + eps && hy >= vy0 - eps &&
           hy <= vy1 + eps;
  }
  if (a_vert && b_horiz) {
    return OrthoSegmentsTouchOrOverlap(b0, b1, a0, a1, eps);
  }
  return false;
}

bool CanExitBlock(Point end, Point next, Rect own, Rect buffered) {
  return !buffered.Inside(next) &&
         (own.Inside(end) || !Crosses(end, next, own));
}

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

double ComputeTerminalBuf(const FlatRectGrid& grid, const Conn& c,
                          Point pin_pt, double base_buffer) {
  double buf = base_buffer;
  grid.ForEachCandidate(Box(pin_pt, pin_pt).Pad(2.0 * base_buffer),
                        [&](std::size_t oi) {
                          const Id id = grid.ids[oi];
                          if (id == c.src || id == c.dst) {
                            return true;
                          }
                          const Rect& r = grid.rects[oi];
                          if (r.Inside(pin_pt)) {
                            return true;
                          }
                          const double g = RectPointGap(r, pin_pt);
                          if (g < 2.0 * base_buffer) {
                            buf = std::min(buf, PinchedBuffer(g, base_buffer));
                          }
                          return true;
                        });
  return buf;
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
                                const PreparedRouteContext& ctx,
                                double obs_buf, Point u, Point v) {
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
  if (!points || !ctx.valid) {
    return false;
  }
  const double obs_buf = std::max(0.0, base_buffer);
  auto& p = *points;
  if (!std::all_of(p.begin(), p.end(), FinitePt)) {
    return false;
  }
  SimplifyOrthoPoints(&p);

  if (p.size() < 2 || !(p.front() == ctx.a && p.back() == ctx.b) ||
      !(OrthoDir(ctx.a, p[1]) & ctx.src_dirs) ||
      !(OrthoDir(ctx.b, p[p.size() - 2]) & ctx.dst_dirs)) {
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
    const bool ok = grid.ForEachCandidate(Box(u, v).Pad(obs_buf), [&](std::size_t oi) {
      const Id id = grid.ids[oi];
      const Rect& raw = grid.rects[oi];
      double buf = 0.0;
      if (id == ctx.src_id) {
        buf = ctx.src_buf;
      } else if (id == ctx.dst_id) {
        buf = ctx.dst_buf;
      } else {
        buf = EffectiveObstacleBuffer(raw, ctx.a, ctx.b, obs_buf);
      }
      const Rect rect = raw.Pad(buf);
      if (!Crosses(u, v, rect)) {
        return true;
      }
      if ((id == ctx.src_id && j == 1 &&
           CanExitBlock(u, v, ctx.src_rect, ctx.aa)) ||
          (id == ctx.dst_id && j + 1 == p.size() &&
           CanExitBlock(v, u, ctx.dst_rect, ctx.bb))) {
        return true;
      }
      return false;
    });
    if (!ok) {
      return false;
    }
  }
  return true;
}

bool ValidateAndSimplifyElectricalRoute(
    const FlatRectGrid& grid, const std::unordered_map<Id, Block>& blocks,
    const Conn& c, double base_buffer, std::vector<Point>* points) {
  const PreparedRouteContext ctx =
      PrepareRouteContext(grid, blocks, c, base_buffer);
  return ValidateAndSimplifyPreparedRoute(grid, ctx, base_buffer, points);
}

struct DisjointSet {
  std::vector<std::size_t> parent;

  explicit DisjointSet(std::size_t n) : parent(n) {
    for (std::size_t i = 0; i < n; ++i) {
      parent[i] = i;
    }
  }

  std::size_t Find(std::size_t x) {
    std::size_t r = x;
    while (parent[r] != r) {
      r = parent[r];
    }
    while (parent[x] != r) {
      std::size_t nxt = parent[x];
      parent[x] = r;
      x = nxt;
    }
    return r;
  }

  void Unite(std::size_t a, std::size_t b) {
    std::size_t ra = Find(a);
    std::size_t rb = Find(b);
    if (ra == rb) {
      return;
    }
    if (rb < ra) {
      std::swap(ra, rb);
    }
    parent[rb] = ra;
  }
};

struct PointKey {
  std::int64_t x = 0;
  std::int64_t y = 0;
};

bool operator<(const PointKey& a, const PointKey& b) {
  if (a.x != b.x) {
    return a.x < b.x;
  }
  return a.y < b.y;
}

PointKey MakePointKey(Point p) {
  return {static_cast<std::int64_t>(std::llround(p.x * kQuantScale)),
          static_cast<std::int64_t>(std::llround(p.y * kQuantScale))};
}

bool SamePoint(Point a, Point b) {
  return std::abs(a.x - b.x) <= kPlanarEps && std::abs(a.y - b.y) <= kPlanarEps;
}

struct RawSegment {
  Point a;
  Point b;
};

void EmitLSegments(Point u, Point v, int shape, std::vector<RawSegment>* out) {
  if (SamePoint(u, v)) {
    return;
  }
  if (std::abs(u.x - v.x) <= kPlanarEps || std::abs(u.y - v.y) <= kPlanarEps) {
    out->push_back({u, v});
    return;
  }
  const Point corner = (shape == 0) ? Point{v.x, u.y} : Point{u.x, v.y};
  out->push_back({u, corner});
  out->push_back({corner, v});
}

double ComputeSharedOverlapAtNode(Point center,
                                  const std::vector<RawSegment>& incident) {
  double left_sum = 0.0, left_max = 0.0;
  double right_sum = 0.0, right_max = 0.0;
  double up_sum = 0.0, up_max = 0.0;
  double down_sum = 0.0, down_max = 0.0;

  for (const RawSegment& s : incident) {
    Point other = s.b;
    if (SamePoint(s.b, center)) {
      other = s.a;
    } else if (!SamePoint(s.a, center)) {
      continue;
    }
    if (std::abs(other.y - center.y) <= kPlanarEps) {
      const double dx = other.x - center.x;
      const double len = std::abs(dx);
      if (len <= kPlanarEps) {
        continue;
      }
      if (dx > 0.0) {
        right_sum += len;
        right_max = std::max(right_max, len);
      } else {
        left_sum += len;
        left_max = std::max(left_max, len);
      }
    } else if (std::abs(other.x - center.x) <= kPlanarEps) {
      const double dy = other.y - center.y;
      const double len = std::abs(dy);
      if (len <= kPlanarEps) {
        continue;
      }
      if (dy > 0.0) {
        down_sum += len;
        down_max = std::max(down_max, len);
      } else {
        up_sum += len;
        up_max = std::max(up_max, len);
      }
    }
  }
  return (left_sum - left_max) + (right_sum - right_max) + (up_sum - up_max) +
         (down_sum - down_max);
}

struct PlanarOrthoGraph {
  std::vector<Point> vertices;
  std::vector<std::pair<std::size_t, std::size_t>> edges;
  std::vector<std::vector<std::size_t>> adj;
};

PlanarOrthoGraph PlanarizeSegments(
    const std::vector<RawSegment>& raw,
    const std::vector<Point>& required_vertices = {}) {
  struct Interval {
    double fixed = 0.0;
    double lo = 0.0;
    double hi = 0.0;
  };
  std::vector<Interval> horiz;
  std::vector<Interval> vert;

  auto append_seg = [&](Point a_in, Point b_in) {
    const Point a = QuantizePoint(a_in);
    const Point b = QuantizePoint(b_in);
    if (!FinitePt(a) || !FinitePt(b) || SamePoint(a, b)) {
      return;
    }
    if (std::abs(a.y - b.y) <= kPlanarEps) {
      const double y = QuantizeCoord(0.5 * (a.y + b.y));
      const double x0 = std::min(a.x, b.x);
      const double x1 = std::max(a.x, b.x);
      if (x1 - x0 > kPlanarEps) {
        horiz.push_back({y, x0, x1});
      }
    } else if (std::abs(a.x - b.x) <= kPlanarEps) {
      const double x = QuantizeCoord(0.5 * (a.x + b.x));
      const double y0 = std::min(a.y, b.y);
      const double y1 = std::max(a.y, b.y);
      if (y1 - y0 > kPlanarEps) {
        vert.push_back({x, y0, y1});
      }
    }
  };

  for (const RawSegment& s : raw) {
    const Point qa = QuantizePoint(s.a);
    const Point qb = QuantizePoint(s.b);
    if (std::abs(qa.x - qb.x) <= kPlanarEps ||
        std::abs(qa.y - qb.y) <= kPlanarEps) {
      append_seg(qa, qb);
    } else {
      const Point mid{qb.x, qa.y};
      append_seg(qa, mid);
      append_seg(mid, qb);
    }
  }

  auto merge_intervals = [](std::vector<Interval>& list) {
    if (list.empty()) {
      return;
    }
    std::sort(list.begin(), list.end(),
              [](const Interval& a, const Interval& b) {
                if (OrderedDoubleLess(a.fixed, b.fixed)) {
                  return true;
                }
                if (OrderedDoubleLess(b.fixed, a.fixed)) {
                  return false;
                }
                if (OrderedDoubleLess(a.lo, b.lo)) {
                  return true;
                }
                if (OrderedDoubleLess(b.lo, a.lo)) {
                  return false;
                }
                return OrderedDoubleLess(a.hi, b.hi);
              });

    std::vector<Interval> merged;
    merged.reserve(list.size());
    std::size_t i = 0;
    while (i < list.size()) {
      const double cluster_fixed = list[i].fixed;
      std::size_t j = i + 1;
      while (j < list.size() &&
             std::abs(list[j].fixed - cluster_fixed) <= kPlanarEps) {
        list[j].fixed = cluster_fixed;
        ++j;
      }
      std::sort(list.begin() + static_cast<std::ptrdiff_t>(i),
                list.begin() + static_cast<std::ptrdiff_t>(j),
                [](const Interval& a, const Interval& b) {
                  if (OrderedDoubleLess(a.lo, b.lo)) {
                    return true;
                  }
                  if (OrderedDoubleLess(b.lo, a.lo)) {
                    return false;
                  }
                  return OrderedDoubleLess(a.hi, b.hi);
                });
      for (std::size_t k = i; k < j; ++k) {
        const Interval& iv = list[k];
        if (!merged.empty() && merged.back().fixed == cluster_fixed &&
            iv.lo <= merged.back().hi + kPlanarEps) {
          merged.back().hi = std::max(merged.back().hi, iv.hi);
        } else {
          merged.push_back(iv);
        }
      }
      i = j;
    }
    list = std::move(merged);
  };
  merge_intervals(horiz);
  merge_intervals(vert);

  std::vector<Point> req_yx;
  req_yx.reserve(required_vertices.size());
  for (const Point& rv : required_vertices) {
    if (FinitePt(rv)) {
      req_yx.push_back(QuantizePoint(rv));
    }
  }
  std::vector<Point> req_xy = req_yx;
  std::sort(req_yx.begin(), req_yx.end(), [](const Point& a, const Point& b) {
    if (OrderedDoubleLess(a.y, b.y)) {
      return true;
    }
    if (OrderedDoubleLess(b.y, a.y)) {
      return false;
    }
    return OrderedDoubleLess(a.x, b.x);
  });
  std::sort(req_xy.begin(), req_xy.end(), [](const Point& a, const Point& b) {
    if (OrderedDoubleLess(a.x, b.x)) {
      return true;
    }
    if (OrderedDoubleLess(b.x, a.x)) {
      return false;
    }
    return OrderedDoubleLess(a.y, b.y);
  });

  auto dedup_cuts = [](std::vector<double>* vals) {
    std::sort(vals->begin(), vals->end(), OrderedDoubleLess);
    std::vector<double> out;
    out.reserve(vals->size());
    for (double v : *vals) {
      if (out.empty() || v - out.back() > kPlanarEps) {
        out.push_back(v);
      }
    }
    *vals = std::move(out);
  };

  PlanarOrthoGraph g;
  std::map<PointKey, std::size_t> key_to_idx;
  auto get_vertex = [&](Point p_in) -> std::size_t {
    const Point p = QuantizePoint(p_in);
    const PointKey k = MakePointKey(p);
    auto it = key_to_idx.find(k);
    if (it != key_to_idx.end()) {
      return it->second;
    }
    const std::size_t idx = g.vertices.size();
    g.vertices.push_back(p);
    g.adj.emplace_back();
    key_to_idx.emplace(k, idx);
    return idx;
  };

  std::set<std::pair<std::size_t, std::size_t>> edge_set;
  auto add_edge = [&](Point p0, Point p1) {
    const Point q0 = QuantizePoint(p0);
    const Point q1 = QuantizePoint(p1);
    if (SamePoint(q0, q1)) {
      return;
    }
    const std::size_t u = get_vertex(q0);
    const std::size_t v = get_vertex(q1);
    if (u == v) {
      return;
    }
    const auto key = (u < v) ? std::make_pair(u, v) : std::make_pair(v, u);
    if (edge_set.insert(key).second) {
      g.edges.push_back(key);
      g.adj[u].push_back(v);
      g.adj[v].push_back(u);
    }
  };

  for (const Interval& h : horiz) {
    std::vector<double> cuts = {h.lo, h.hi};
    const double x_start = h.lo + kPlanarEps;
    const double x_end = h.hi - kPlanarEps;
    if (x_start < x_end) {
      auto vit = std::lower_bound(
          vert.begin(), vert.end(), x_start,
          [](const Interval& v, double target) {
            return OrderedDoubleLess(v.fixed, target);
          });
      for (; vit != vert.end() && vit->fixed <= x_end; ++vit) {
        if (h.fixed >= vit->lo - kPlanarEps &&
            h.fixed <= vit->hi + kPlanarEps) {
          cuts.push_back(vit->fixed);
        }
      }
      auto rit = std::lower_bound(
          req_yx.begin(), req_yx.end(), h.fixed - kPlanarEps,
          [](const Point& p, double target) {
            return OrderedDoubleLess(p.y, target);
          });
      for (; rit != req_yx.end() && rit->y <= h.fixed + kPlanarEps; ++rit) {
        if (rit->x > x_start && rit->x < x_end) {
          cuts.push_back(rit->x);
        }
      }
    }
    dedup_cuts(&cuts);
    for (std::size_t i = 1; i < cuts.size(); ++i) {
      add_edge({cuts[i - 1], h.fixed}, {cuts[i], h.fixed});
    }
  }

  for (const Interval& v : vert) {
    std::vector<double> cuts = {v.lo, v.hi};
    const double y_start = v.lo + kPlanarEps;
    const double y_end = v.hi - kPlanarEps;
    if (y_start < y_end) {
      auto hit = std::lower_bound(
          horiz.begin(), horiz.end(), y_start,
          [](const Interval& h, double target) {
            return OrderedDoubleLess(h.fixed, target);
          });
      for (; hit != horiz.end() && hit->fixed <= y_end; ++hit) {
        if (v.fixed >= hit->lo - kPlanarEps &&
            v.fixed <= hit->hi + kPlanarEps) {
          cuts.push_back(hit->fixed);
        }
      }
      auto rit = std::lower_bound(
          req_xy.begin(), req_xy.end(), v.fixed - kPlanarEps,
          [](const Point& p, double target) {
            return OrderedDoubleLess(p.x, target);
          });
      for (; rit != req_xy.end() && rit->x <= v.fixed + kPlanarEps; ++rit) {
        if (rit->y > y_start && rit->y < y_end) {
          cuts.push_back(rit->y);
        }
      }
    }
    dedup_cuts(&cuts);
    for (std::size_t i = 1; i < cuts.size(); ++i) {
      add_edge({v.fixed, cuts[i - 1]}, {v.fixed, cuts[i]});
    }
  }

  return g;
}

std::vector<Point> FindShortestSteinerPath(const PlanarOrthoGraph& g, Point start,
                                           Point goal) {
  if (g.vertices.empty()) {
    return {};
  }
  const Point qstart = QuantizePoint(start);
  const Point qgoal = QuantizePoint(goal);
  auto find_vertex = [&](Point target) -> std::size_t {
    std::size_t best_idx = 0;
    double best_d = std::numeric_limits<double>::max();
    for (std::size_t i = 0; i < g.vertices.size(); ++i) {
      const double d = std::abs(g.vertices[i].x - target.x) +
                       std::abs(g.vertices[i].y - target.y);
      if (d < best_d) {
        best_d = d;
        best_idx = i;
      }
    }
    return best_d <= 1e-3 ? best_idx : g.vertices.size();
  };

  const std::size_t s = find_vertex(qstart);
  const std::size_t t = find_vertex(qgoal);
  if (s >= g.vertices.size() || t >= g.vertices.size()) {
    return {};
  }
  if (s == t) {
    return {g.vertices[s]};
  }

  const std::size_t n = g.vertices.size();
  std::vector<double> dist(n, std::numeric_limits<double>::infinity());
  std::vector<std::size_t> parent(n, n);
  using QItem = std::pair<double, std::size_t>;
  std::priority_queue<QItem, std::vector<QItem>, std::greater<QItem>> pq;
  dist[s] = 0.0;
  pq.push({0.0, s});

  while (!pq.empty()) {
    const auto [d, u] = pq.top();
    pq.pop();
    if (d > dist[u] + 1e-9) {
      continue;
    }
    if (u == t) {
      break;
    }
    for (std::size_t v : g.adj[u]) {
      const double w = std::abs(g.vertices[u].x - g.vertices[v].x) +
                       std::abs(g.vertices[u].y - g.vertices[v].y);
      if (d + w + 1e-9 < dist[v]) {
        dist[v] = d + w;
        parent[v] = u;
        pq.push({dist[v], v});
      }
    }
  }
  if (!std::isfinite(dist[t])) {
    return {};
  }
  std::vector<Point> path;
  for (std::size_t cur = t; cur != n; cur = parent[cur]) {
    path.push_back(g.vertices[cur]);
    if (cur == s) {
      break;
    }
  }
  std::reverse(path.begin(), path.end());
  return path;
}

void AppendOrthoAligned(std::vector<Point>* pts, Point target) {
  if (!pts || pts->empty()) {
    return;
  }
  const Point prev = pts->back();
  if (prev == target) {
    return;
  }
  if (prev.x == target.x || prev.y == target.y) {
    pts->push_back(target);
    return;
  }
  pts->push_back({target.x, prev.y});
  pts->push_back(target);
}

std::vector<Point> StitchPinToSteinerSpine(Point pin_a, Point a_exit,
                                           const std::vector<Point>& spine,
                                           Point b_exit, Point pin_b) {
  if (spine.empty()) {
    return {};
  }
  std::vector<Point> pts;
  pts.reserve(spine.size() + 6);
  pts.push_back(pin_a);
  if (!(a_exit == pin_a)) {
    pts.push_back(a_exit);
  }
  if (spine.size() == 1) {
    AppendOrthoAligned(&pts, b_exit);
  } else {
    for (std::size_t i = 1; i + 1 < spine.size(); ++i) {
      AppendOrthoAligned(&pts, spine[i]);
    }
    AppendOrthoAligned(&pts, b_exit);
  }
  if (!(pin_b == pts.back())) {
    if (pts.back().x != pin_b.x && pts.back().y != pin_b.y) {
      return {};
    }
    pts.push_back(pin_b);
  }
  return pts;
}

bool TrySplitCrossJunction(const PlanarOrthoGraph& graph, std::size_t cross_v,
                           std::size_t west, std::size_t east,
                           std::size_t north, std::size_t south, double step,
                           std::vector<RawSegment>* next_segs_out) {
  const Point p = graph.vertices[cross_v];

  auto seg_conflicts = [&](Point s0, Point s1, std::size_t trunk_arm_nbr,
                           Point trunk_join_pt, std::size_t branch_nbr,
                           Point branch_join_pt) -> bool {
    for (const auto& e : graph.edges) {
      if ((e.first == cross_v && e.second == branch_nbr) ||
          (e.second == cross_v && e.first == branch_nbr)) {
        continue;
      }
      const Point e0 = graph.vertices[e.first];
      const Point e1 = graph.vertices[e.second];
      if (!OrthoSegmentsTouchOrOverlap(s0, s1, e0, e1, kPlanarEps)) {
        continue;
      }
      const bool is_trunk_arm =
          (e.first == cross_v && e.second == trunk_arm_nbr) ||
          (e.second == cross_v && e.first == trunk_arm_nbr);
      if (is_trunk_arm &&
          (SamePoint(s0, trunk_join_pt) || SamePoint(s1, trunk_join_pt)) &&
          !((std::abs(s0.y - s1.y) <= kPlanarEps &&
             std::abs(e0.y - e1.y) <= kPlanarEps) ||
            (std::abs(s0.x - s1.x) <= kPlanarEps &&
             std::abs(e0.x - e1.x) <= kPlanarEps))) {
        continue;
      }
      const bool touches_rejoin =
          (e.first == branch_nbr || e.second == branch_nbr) &&
          (SamePoint(s0, branch_join_pt) || SamePoint(s1, branch_join_pt));
      if (touches_rejoin) {
        continue;
      }
      return true;
    }
    return false;
  };

  auto try_horizontal_trunk = [&](std::size_t arm_nbr, double sign_x,
                                  std::size_t branch_nbr,
                                  double sign_y) -> bool {
    const Point p_arm = graph.vertices[arm_nbr];
    const Point p_br = graph.vertices[branch_nbr];
    const double arm_len = std::abs(p_arm.x - p.x);
    const double branch_len = std::abs(p_br.y - p.y);
    if (arm_len <= 2.0 * kMinStaggerSeg ||
        branch_len <= 2.0 * kMinStaggerSeg) {
      return false;
    }
    const double delta = std::min(step, 0.5 * arm_len);
    const double jog = std::min(step, 0.5 * branch_len);
    if (delta < kMinStaggerSeg || jog < kMinStaggerSeg) {
      return false;
    }
    const Point p_shifted = QuantizePoint({p.x + sign_x * delta, p.y});
    const double y_jog = QuantizeCoord(p.y + sign_y * jog);
    const Point corner = {p_shifted.x, y_jog};
    const Point rejoin = {p.x, y_jog};

    if (std::abs(p_shifted.x - p.x) < kMinStaggerSeg ||
        std::abs(p_arm.x - p_shifted.x) < kMinStaggerSeg ||
        std::abs(y_jog - p.y) < kMinStaggerSeg ||
        std::abs(p_br.y - y_jog) < kMinStaggerSeg) {
      return false;
    }
    if (seg_conflicts(p_shifted, corner, arm_nbr, p_shifted, branch_nbr,
                      rejoin) ||
        seg_conflicts(corner, rejoin, arm_nbr, p_shifted, branch_nbr, rejoin)) {
      return false;
    }
    next_segs_out->clear();
    next_segs_out->reserve(graph.edges.size() + 3);
    for (const auto& e : graph.edges) {
      if ((e.first == cross_v && e.second == branch_nbr) ||
          (e.second == cross_v && e.first == branch_nbr)) {
        continue;
      }
      next_segs_out->push_back(
          {graph.vertices[e.first], graph.vertices[e.second]});
    }
    next_segs_out->push_back({p_shifted, corner});
    next_segs_out->push_back({corner, rejoin});
    next_segs_out->push_back({rejoin, p_br});
    return true;
  };

  auto try_vertical_trunk = [&](std::size_t arm_nbr, double sign_y,
                                std::size_t branch_nbr,
                                double sign_x) -> bool {
    const Point p_arm = graph.vertices[arm_nbr];
    const Point p_br = graph.vertices[branch_nbr];
    const double arm_len = std::abs(p_arm.y - p.y);
    const double branch_len = std::abs(p_br.x - p.x);
    if (arm_len <= 2.0 * kMinStaggerSeg ||
        branch_len <= 2.0 * kMinStaggerSeg) {
      return false;
    }
    const double delta = std::min(step, 0.5 * arm_len);
    const double jog = std::min(step, 0.5 * branch_len);
    if (delta < kMinStaggerSeg || jog < kMinStaggerSeg) {
      return false;
    }
    const Point p_shifted = QuantizePoint({p.x, p.y + sign_y * delta});
    const double x_jog = QuantizeCoord(p.x + sign_x * jog);
    const Point corner = {x_jog, p_shifted.y};
    const Point rejoin = {x_jog, p.y};

    if (std::abs(p_shifted.y - p.y) < kMinStaggerSeg ||
        std::abs(p_arm.y - p_shifted.y) < kMinStaggerSeg ||
        std::abs(x_jog - p.x) < kMinStaggerSeg ||
        std::abs(p_br.x - x_jog) < kMinStaggerSeg) {
      return false;
    }
    if (seg_conflicts(p_shifted, corner, arm_nbr, p_shifted, branch_nbr,
                      rejoin) ||
        seg_conflicts(corner, rejoin, arm_nbr, p_shifted, branch_nbr, rejoin)) {
      return false;
    }
    next_segs_out->clear();
    next_segs_out->reserve(graph.edges.size() + 3);
    for (const auto& e : graph.edges) {
      if ((e.first == cross_v && e.second == branch_nbr) ||
          (e.second == cross_v && e.first == branch_nbr)) {
        continue;
      }
      next_segs_out->push_back(
          {graph.vertices[e.first], graph.vertices[e.second]});
    }
    next_segs_out->push_back({p_shifted, corner});
    next_segs_out->push_back({corner, rejoin});
    next_segs_out->push_back({rejoin, p_br});
    return true;
  };

  const double len_w = std::abs(p.x - graph.vertices[west].x);
  const double len_e = std::abs(graph.vertices[east].x - p.x);
  const double len_n = std::abs(p.y - graph.vertices[north].y);
  const double len_s = std::abs(graph.vertices[south].y - p.y);

  const std::pair<std::size_t, double> h_arms[2] = {
      len_e >= len_w ? std::make_pair(east, 1.0) : std::make_pair(west, -1.0),
      len_e >= len_w ? std::make_pair(west, -1.0) : std::make_pair(east, 1.0)};
  const std::pair<std::size_t, double> v_branches[2] = {
      len_s >= len_n ? std::make_pair(south, 1.0) : std::make_pair(north, -1.0),
      len_s >= len_n ? std::make_pair(north, -1.0)
                     : std::make_pair(south, 1.0)};

  for (const auto& ha : h_arms) {
    for (const auto& vb : v_branches) {
      if (try_horizontal_trunk(ha.first, ha.second, vb.first, vb.second)) {
        return true;
      }
    }
  }
  for (const auto& va : v_branches) {
    for (const auto& hb : h_arms) {
      if (try_vertical_trunk(va.first, va.second, hb.first, hb.second)) {
        return true;
      }
    }
  }
  return false;
}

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
    const double top_pad = (hit != hints.end()) ? hit->second.label_top_pad : 0.0;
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
  std::vector<Point> pts_buf;
  pts_buf.reserve(6);
  std::size_t top_rail_idx = 0;
  std::size_t bot_rail_idx = 0;

  // Phase E2: Detect & route 3-phase electrical wire bundles (phase_index 0..2)
  // connecting a shared block pair in strict phase order (A -> B -> C) along
  // parallel track_step-spaced channels.
  std::unordered_set<Id> phase_handled;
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
      int phase = 0;
      Id src_blk = 0;
      Id dst_blk = 0;
      bool reversed = false;
      Point pa{};
      Point pb{};
      unsigned sd = 0;
      unsigned dd = 0;
    };
    struct PairHash {
      std::size_t operator()(const std::pair<Id, Id>& p) const {
        return std::hash<std::uint64_t>{}(
            (static_cast<std::uint64_t>(p.first) << 32) |
            static_cast<std::uint64_t>(p.second));
      }
    };
    std::unordered_map<std::pair<Id, Id>, std::vector<PhaseBundleEdge>,
                       PairHash>
        bundle_groups;
    for (const EquipotentialNet& net : nets) {
      if (net.is_rail || net.terminals.size() != 2 ||
          net.domain != LayoutPhysicalDomain::kElectrical) {
        continue;
      }
      for (Id cid : net.conn_ids) {
        const std::ptrdiff_t slot = target_slot(cid);
        if (slot < 0 || covered[static_cast<std::size_t>(slot)]) {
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
        phase_handled.insert(item.cid);
        const std::ptrdiff_t slot = target_slot(item.cid);
        if (slot >= 0) {
          covered[static_cast<std::size_t>(slot)] = 1;
        }
      }

      const std::size_t m = group.size();
      const unsigned ref_sd = group.front().sd;
      const unsigned ref_dd = group.front().dd;
      const bool same_dirs = std::all_of(group.begin(), group.end(),
                                         [&](const PhaseBundleEdge& e) {
                                           return e.sd == ref_sd &&
                                                  e.dd == ref_dd;
                                         });
      bool all_horiz_straight =
          same_dirs &&
          ((ref_sd == kRight && ref_dd == kLeft) ||
           (ref_sd == kLeft && ref_dd == kRight));
      bool all_vert_straight =
          same_dirs &&
          ((ref_sd == kDown && ref_dd == kUp) ||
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
      const double center_idx =
          std::floor(0.5 * static_cast<double>(m - 1));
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
        const bool same_side_lr =
            (item.sd == item.dd) && (item.sd == kLeft || item.sd == kRight);
        const bool same_side_ud =
            (item.sd == item.dd) && (item.sd == kUp || item.sd == kDown);
        std::vector<Point> pts;
        if (all_horiz_straight || all_vert_straight) {
          pts = {item.pa, item.pb};
        } else if (same_side_lr) {
          const double out_dir = (item.sd == kRight) ? 1.0 : -1.0;
          const double raw_outer_x = (item.sd == kRight)
                                         ? std::max(max_ae_x, max_be_x)
                                         : std::min(min_ae_x, min_be_x);
          double outer_x = raw_outer_x;
          if (cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap)) {
            outer_x =
                (item.sd == kRight)
                    ? (std::ceil(raw_outer_x / cfg.grid_snap - 1e-9) *
                       cfg.grid_snap)
                    : (std::floor(raw_outer_x / cfg.grid_snap + 1e-9) *
                       cfg.grid_snap);
          }
          const std::size_t slot_k =
              (dy_sum * y_order_sign >= 0.0) ? (m - 1 - k) : k;
          const double mx =
              outer_x + out_dir * static_cast<double>(slot_k) * bundle_step;
          pts = {item.pa, ae, {mx, ae.y}, {mx, be.y}, be, item.pb};
        } else if ((item.sd & (kLeft | kRight)) &&
                   (item.dd & (kLeft | kRight))) {
          const double travel_x = (dx_sum >= 0.0) ? 1.0 : -1.0;
          const double step_offset =
              ((travel_x * dy_sum * y_order_sign >= 0.0)
                   ? (center_idx - static_cast<double>(k))
                   : (static_cast<double>(k) - center_idx)) *
              bundle_step;
          const double mx = snapped_mid_x + step_offset;
          pts = {item.pa, ae, {mx, ae.y}, {mx, be.y}, be, item.pb};
        } else if (same_side_ud) {
          const double out_dir = (item.sd == kDown) ? 1.0 : -1.0;
          const double raw_outer_y = (item.sd == kDown)
                                         ? std::max(max_ae_y, max_be_y)
                                         : std::min(min_ae_y, min_be_y);
          double outer_y = raw_outer_y;
          if (cfg.grid_snap > 0.0 && std::isfinite(cfg.grid_snap)) {
            outer_y =
                (item.sd == kDown)
                    ? (std::ceil(raw_outer_y / cfg.grid_snap - 1e-9) *
                       cfg.grid_snap)
                    : (std::floor(raw_outer_y / cfg.grid_snap + 1e-9) *
                       cfg.grid_snap);
          }
          const std::size_t slot_k =
              (dx_sum * x_order_sign >= 0.0) ? (m - 1 - k) : k;
          const double my =
              outer_y + out_dir * static_cast<double>(slot_k) * bundle_step;
          pts = {item.pa, ae, {ae.x, my}, {be.x, my}, be, item.pb};
        } else if ((item.sd & (kUp | kDown)) && (item.dd & (kUp | kDown))) {
          const double travel_y = (dy_sum >= 0.0) ? 1.0 : -1.0;
          const double step_offset =
              ((travel_y * dx_sum * x_order_sign >= 0.0)
                   ? (center_idx - static_cast<double>(k))
                   : (static_cast<double>(k) - center_idx)) *
              bundle_step;
          const double my = snapped_mid_y + step_offset;
          pts = {item.pa, ae, {ae.x, my}, {be.x, my}, be, item.pb};
        } else if (item.sd & (kLeft | kRight)) {
          const bool fwd_quad =
              ((item.sd == kRight && item.pb.x > item.pa.x + stub_dist) ||
               (item.sd == kLeft && item.pb.x < item.pa.x - stub_dist)) &&
              ((item.dd == kUp && item.pa.y < item.pb.y - stub_dist) ||
               (item.dd == kDown && item.pa.y > item.pb.y + stub_dist));
          if (fwd_quad) {
            pts = {item.pa, {item.pb.x, item.pa.y}, item.pb};
          } else {
            const std::size_t idx_a =
                (dy_sum * y_order_sign >= 0.0) ? (m - 1 - k) : k;
            const std::size_t idx_b =
                (dx_sum * x_dst_order_sign >= 0.0) ? k : (m - 1 - k);
            const Point ae_k = StepFromPin(
                item.pa, item.sd,
                stub_dist + static_cast<double>(idx_a) * bundle_step);
            const Point be_k = StepFromPin(
                item.pb, item.dd,
                stub_dist + static_cast<double>(idx_b) * bundle_step);
            pts = {item.pa, ae_k, {ae_k.x, be_k.y}, be_k, item.pb};
          }
        } else {
          const bool fwd_quad =
              ((item.sd == kDown && item.pb.y > item.pa.y + stub_dist) ||
               (item.sd == kUp && item.pb.y < item.pa.y - stub_dist)) &&
              ((item.dd == kLeft && item.pa.x < item.pb.x - stub_dist) ||
               (item.dd == kRight && item.pa.x > item.pb.x + stub_dist));
          if (fwd_quad) {
            pts = {item.pa, {item.pa.x, item.pb.y}, item.pb};
          } else {
            const std::size_t idx_a =
                (dx_sum * x_order_sign >= 0.0) ? (m - 1 - k) : k;
            const std::size_t idx_b =
                (dy_sum * y_dst_order_sign >= 0.0) ? k : (m - 1 - k);
            const Point ae_k = StepFromPin(
                item.pa, item.sd,
                stub_dist + static_cast<double>(idx_a) * bundle_step);
            const Point be_k = StepFromPin(
                item.pb, item.dd,
                stub_dist + static_cast<double>(idx_b) * bundle_step);
            pts = {item.pa, ae_k, {be_k.x, ae_k.y}, be_k, item.pb};
          }
        }

        if (item.reversed) {
          std::reverse(pts.begin(), pts.end());
        }

        bool clean = ValidateAndSimplifyPreparedRoute(grid_index, ctx, obs_buf,
                                                      &pts);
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
          routes_out->emplace_back(item.cid, std::move(pts));
        } else {
          fallback_set->insert(item.cid);
        }
      }
    }
  }

  for (const EquipotentialNet& net : nets) {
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
        continue;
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
          place_top ? top_rail_idx++ : bot_rail_idx++;
      const double bus_offset =
          stub_dist + obs_buf + track_step * static_cast<double>(rail_slot);
      const double raw_bus_y = place_top ? (global_bbox.t - bus_offset)
                                         : (global_bbox.b + bus_offset);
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
          const double inner_y =
              std::clamp(SnapVal(inner_raw, cfg.grid_snap), corridor_lo,
                         corridor_hi);
          const Rect bus_band{min_x - stub_dist, inner_y - obs_buf,
                              max_x + stub_dist, inner_y + obs_buf};
          const bool clear = grid_index.ForEachCandidate(
              bus_band, [&](std::size_t oi) {
                return !Crosses({bus_band.l, inner_y}, {bus_band.r, inner_y},
                                grid_index.rects[oi].Pad(obs_buf));
              });
          if (clear) {
            bus_y = inner_y;
          }
        }

        // Center vertical shunts symmetrically between the top series spine
        // axis and bottom return bus while strictly clearing bottom labels.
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
          if (has_shunts && spine_cnt > 0 &&
              (max_spine_y - min_spine_y) <= 10.0) {
            const double spine_axis_y =
                sum_spine_y / static_cast<double>(spine_cnt);
            if (min_shunt_top > spine_axis_y + 1.0) {
              const double top_drop = min_shunt_top - spine_axis_y;
              const double bottom_drop = std::max(
                  top_drop, max_shunt_bot_pad + stub_dist + obs_buf);
              const double sym_bus_y = SnapValOutward(
                  max_shunt_raw_b + bottom_drop +
                      track_step * static_cast<double>(rail_slot),
                  cfg.grid_snap, false);
              if ((!has_gnd || sym_bus_y <= corridor_hi + 1e-6) &&
                  sym_bus_y >= corridor_lo - 1e-6) {
                const Rect sym_band{min_x - stub_dist, sym_bus_y - obs_buf,
                                    max_x + stub_dist, sym_bus_y + obs_buf};
                const bool sym_clear = grid_index.ForEachCandidate(
                    sym_band, [&](std::size_t oi) {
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
          routes_out->emplace_back(cid, std::move(pts));
        } else {
          fallback_set->insert(cid);
        }
      }
      continue;
    }

    if (net.terminals.size() >= 3) {
      if (net.terminals.size() > kMaxSteinerTerminals) {
        fallback_set->insert(active_conns.begin(), active_conns.end());
        continue;
      }

      // Trunk-and-Tap fast path for top-spine + vertical shunt junctions:
      // when all horizontal terminals share exact y_trunk and all vertical
      // terminals sit on one side facing y_trunk, lay a straight horizontal
      // trunk along y_trunk with direct perpendicular taps (no Z-jog).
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
          const double y_trunk = h_terms.front().pt.y;
          bool h_collinear = true;
          for (const TapTerm& ht : h_terms) {
            if (std::abs(ht.pt.y - y_trunk) > 1e-3) {
              h_collinear = false;
              break;
            }
          }
          bool all_below_up = true;
          bool all_above_down = true;
          for (const TapTerm& vt : v_terms) {
            if (!(vt.pt.y > y_trunk + 1e-3 && vt.dir == kUp)) {
              all_below_up = false;
            }
            if (!(vt.pt.y < y_trunk - 1e-3 && vt.dir == kDown)) {
              all_above_down = false;
            }
          }
          if (h_collinear && (all_below_up || all_above_down)) {
            std::vector<std::pair<Id, std::vector<Point>>> tap_routes;
            tap_routes.reserve(active_conns.size());
            bool all_ok = true;
            for (Id cid : active_conns) {
              const Conn& c = conns.at(cid);
              const Pin* sp = FindPinPtr(blocks.at(c.src), c.sp);
              const Pin* dp = FindPinPtr(blocks.at(c.dst), c.dp);
              if (!sp || !dp) {
                all_ok = false;
                break;
              }
              const Point pa = PinPosition(final_rects.at(c.src), *sp);
              const Point pb = PinPosition(final_rects.at(c.dst), *dp);
              const unsigned sd = PrimaryPinDir(sp->dirs);
              const unsigned dd = PrimaryPinDir(dp->dirs);
              const bool s_h = (sd == kLeft || sd == kRight);
              const bool d_h = (dd == kLeft || dd == kRight);
              std::vector<Point> pts;
              if (s_h && d_h) {
                pts = {pa, pb};
              } else if (s_h && !d_h) {
                pts = {pa, {pb.x, y_trunk}, pb};
              } else if (!s_h && d_h) {
                pts = {pa, {pa.x, y_trunk}, pb};
              } else {
                pts = {pa, {pa.x, y_trunk}, {pb.x, y_trunk}, pb};
              }
              if (!ValidateAndSimplifyElectricalRoute(grid_index, blocks, c,
                                                      obs_buf, &pts)) {
                all_ok = false;
                break;
              }
              tap_routes.emplace_back(cid, std::move(pts));
            }
            if (all_ok) {
              for (auto& tr_route : tap_routes) {
                routes_out->push_back(std::move(tr_route));
              }
              continue;
            }
          }
          // Vertical Trunk-and-Tap fast path for vertical breaker bay spines
          // with single-sided horizontal T-tap feeders.
          const double x_trunk = v_terms.front().pt.x;
          bool v_collinear = true;
          for (const TapTerm& vt : v_terms) {
            if (std::abs(vt.pt.x - x_trunk) > 1e-3) {
              v_collinear = false;
              break;
            }
          }
          bool all_right_left = true;
          bool all_left_right = true;
          for (const TapTerm& ht : h_terms) {
            if (!(ht.pt.x > x_trunk + 1e-3 && ht.dir == kLeft)) {
              all_right_left = false;
            }
            if (!(ht.pt.x < x_trunk - 1e-3 && ht.dir == kRight)) {
              all_left_right = false;
            }
          }
          if (v_collinear && (all_right_left || all_left_right)) {
            std::vector<std::pair<Id, std::vector<Point>>> tap_routes;
            tap_routes.reserve(active_conns.size());
            bool all_ok = true;
            for (Id cid : active_conns) {
              const Conn& c = conns.at(cid);
              const Pin* sp = FindPinPtr(blocks.at(c.src), c.sp);
              const Pin* dp = FindPinPtr(blocks.at(c.dst), c.dp);
              if (!sp || !dp) {
                all_ok = false;
                break;
              }
              const Point pa = PinPosition(final_rects.at(c.src), *sp);
              const Point pb = PinPosition(final_rects.at(c.dst), *dp);
              const unsigned sd = PrimaryPinDir(sp->dirs);
              const unsigned dd = PrimaryPinDir(dp->dirs);
              const bool s_h = (sd == kLeft || sd == kRight);
              const bool d_h = (dd == kLeft || dd == kRight);
              std::vector<Point> pts;
              if (!s_h && !d_h) {
                pts = {pa, pb};
              } else if (!s_h && d_h) {
                pts = {pa, {x_trunk, pb.y}, pb};
              } else if (s_h && !d_h) {
                pts = {pa, {x_trunk, pa.y}, pb};
              } else {
                pts = {pa, {x_trunk, pa.y}, {x_trunk, pb.y}, pb};
              }
              if (!ValidateAndSimplifyElectricalRoute(grid_index, blocks, c,
                                                      obs_buf, &pts)) {
                all_ok = false;
                break;
              }
              tap_routes.emplace_back(cid, std::move(pts));
            }
            if (all_ok) {
              for (auto& tr_route : tap_routes) {
                routes_out->push_back(std::move(tr_route));
              }
              continue;
            }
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
        continue;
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
        if (!sp || !dp || ait == anchor_map.end() ||
            bit_anc == anchor_map.end()) {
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
        const Point a_exit =
            StepFromPin(pin_a, PrimaryPinDir(sp->dirs), stub_dist);
        const Point b_exit =
            StepFromPin(pin_b, PrimaryPinDir(dp->dirs), stub_dist);
        std::vector<Point> pts =
            StitchPinToSteinerSpine(pin_a, a_exit, spine, b_exit, pin_b);
        if (ValidateAndSimplifyElectricalRoute(grid_index, blocks, c, obs_buf,
                                               &pts)) {
          routes_out->emplace_back(cid, std::move(pts));
        } else {
          fallback_set->insert(cid);
        }
      }
      continue;
    }

    // 2-terminal non-rail physical net: try clean direct / L / Z routes reusing a
    // single PreparedRouteContext and point buffer per connection.
    for (Id cid : active_conns) {
      const Conn& c = conns.at(cid);
      const PreparedRouteContext ctx =
          PrepareRouteContext(grid_index, blocks, c, obs_buf);
      if (!ctx.valid) {
        fallback_set->insert(cid);
        continue;
      }
      const Point a = ctx.a;
      const Point b = ctx.b;
      const unsigned sd = PrimaryPinDir(ctx.src_dirs);
      const unsigned dd = PrimaryPinDir(ctx.dst_dirs);
      const Point a_exit = StepFromPin(a, sd, stub_dist);
      const Point b_exit = StepFromPin(b, dd, stub_dist);

      auto try_pts = [&](std::initializer_list<Point> list) -> bool {
        pts_buf.assign(list);
        if (ValidateAndSimplifyPreparedRoute(grid_index, ctx, obs_buf,
                                             &pts_buf)) {
          routes_out->emplace_back(cid, pts_buf);
          return true;
        }
        return false;
      };

      bool accepted = false;
      if (a.y == b.y && ((sd == kRight && dd == kLeft && b.x > a.x) ||
                         (sd == kLeft && dd == kRight && b.x < a.x))) {
        accepted = try_pts({a, b});
      }
      if (!accepted && a.x == b.x &&
          ((sd == kDown && dd == kUp && b.y > a.y) ||
           (sd == kUp && dd == kDown && b.y < a.y))) {
        accepted = try_pts({a, b});
      }
      // Prefer clean 1-bend L-shape when orthogonal pins face a forward quadrant.
      if (!accepted && (sd & (kLeft | kRight)) && (dd & (kUp | kDown))) {
        const bool dx_fwd = (sd == kRight && (b.x - a.x) >= stub_dist) ||
                            (sd == kLeft && (a.x - b.x) >= stub_dist);
        const bool dy_fwd = (dd == kUp && (b.y - a.y) >= stub_dist) ||
                            (dd == kDown && (a.y - b.y) >= stub_dist);
        if (dx_fwd && dy_fwd) {
          accepted = try_pts({a, {b.x, a.y}, b});
        }
      }
      if (!accepted && (sd & (kUp | kDown)) && (dd & (kLeft | kRight))) {
        const bool dy_fwd = (sd == kDown && (b.y - a.y) >= stub_dist) ||
                            (sd == kUp && (a.y - b.y) >= stub_dist);
        const bool dx_fwd = (dd == kLeft && (b.x - a.x) >= stub_dist) ||
                            (dd == kRight && (a.x - b.x) >= stub_dist);
        if (dx_fwd && dy_fwd) {
          accepted = try_pts({a, {a.x, b.y}, b});
        }
      }
      if (!accepted &&
          !IsSegmentExternallyBlocked(grid_index, ctx, obs_buf, a, a_exit) &&
          !IsSegmentExternallyBlocked(grid_index, ctx, obs_buf, b_exit, b)) {
        accepted = try_pts({a, a_exit, {b_exit.x, a_exit.y}, b_exit, b});
        if (!accepted) {
          accepted = try_pts({a, a_exit, {a_exit.x, b_exit.y}, b_exit, b});
        }
        if (!accepted && (sd & (kLeft | kRight)) && (dd & (kLeft | kRight))) {
          const double mid_x = 0.5 * (a_exit.x + b_exit.x);
          accepted = try_pts(
              {a, a_exit, {mid_x, a_exit.y}, {mid_x, b_exit.y}, b_exit, b});
        } else if (!accepted && (sd & (kUp | kDown)) && (dd & (kUp | kDown))) {
          const double mid_y = 0.5 * (a_exit.y + b_exit.y);
          accepted = try_pts(
              {a, a_exit, {a_exit.x, mid_y}, {b_exit.x, mid_y}, b_exit, b});
        }
      }
      if (!accepted) {
        fallback_set->insert(cid);
      }
    }
  }

  for (std::size_t ti = 0; ti < sorted_ids.size(); ++ti) {
    if (!covered[ti]) {
      fallback_set->insert(sorted_ids[ti]);
    }
  }
}

std::vector<Pin> ApplyPhysicalPose(const std::vector<Pin>& pins,
                                   bool orig_flipped, int orig_qt,
                                   bool target_flipped, int target_qt) {
  const int norm_orig = ((orig_qt % 4) + 4) % 4;
  const int norm_target = ((target_qt % 4) + 4) % 4;
  if (orig_flipped == target_flipped && norm_orig == norm_target) {
    return pins;
  }
  std::vector<Pin> cur = pins;
  // Undo original orientation: invert clockwise turns, then undo flip.
  const int undo_cw = (4 - norm_orig) % 4;
  for (int t = 0; t < undo_cw; ++t) {
    cur = TransformPhysicalBlockPins(cur, /*clockwise=*/true, false);
  }
  if (orig_flipped) {
    cur = TransformPhysicalBlockPins(cur, false, /*flip_horizontal=*/true);
  }
  // Apply target flip, then clockwise turns.
  if (target_flipped) {
    cur = TransformPhysicalBlockPins(cur, false, /*flip_horizontal=*/true);
  }
  for (int t = 0; t < norm_target; ++t) {
    cur = TransformPhysicalBlockPins(cur, /*clockwise=*/true, false);
  }
  return cur;
}

// Fast O(N log N) scanline 2D overlap removal (VPSC-style horizontal/vertical
// separation projection) accounting for label pads and obstacle clearance.
void RemoveOverlapsVpsc2D(std::vector<std::pair<Id, Rect>>* placed_blocks,
                          const std::unordered_map<Id, BlockLayoutHint>& hints,
                          const LayoutConfig& cfg,
                          bool preserve_unmoved_axes = false) {
  if (!placed_blocks || placed_blocks->size() <= 1) {
    return;
  }
  const std::size_t n = placed_blocks->size();
  const double obs_buf = std::max(0.0, cfg.obstacle_buffer);
  const double pad_gap = std::max({2.0 * obs_buf + 4.0,
                                   cfg.corridor_end_clearance + obs_buf + 4.0,
                                   cfg.grid_snap > 0.0 ? 2.0 * cfg.grid_snap : 8.0,
                                   12.0});
  const double half_gap = 0.5 * pad_gap;

  struct NodeBox {
    Id id = 0;
    double cx = 0.0;
    double cy = 0.0;
    double w = 0.0;
    double h = 0.0;
    double l_ext = 0.0;
    double r_ext = 0.0;
    double t_ext = 0.0;
    double b_ext = 0.0;

    double Pl() const { return cx - 0.5 * w - l_ext; }
    double Pr() const { return cx + 0.5 * w + r_ext; }
    double Pt() const { return cy - 0.5 * h - t_ext; }
    double Pb() const { return cy + 0.5 * h + b_ext; }
  };

  std::vector<NodeBox> boxes(n);
  for (std::size_t i = 0; i < n; ++i) {
    const Id bid = (*placed_blocks)[i].first;
    const Rect& r = (*placed_blocks)[i].second;
    const auto hit = hints.find(bid);
    const BlockLayoutHint h_val =
        (hit != hints.end()) ? hit->second : BlockLayoutHint{};
    NodeBox& nb = boxes[i];
    nb.id = bid;
    const double raw_w = r.r - r.l;
    const double raw_h = r.b - r.t;
    nb.w = std::max(1.0, std::isfinite(raw_w) ? raw_w : 1.0);
    nb.h = std::max(1.0, std::isfinite(raw_h) ? raw_h : 1.0);
    nb.cx = std::isfinite(r.l) && std::isfinite(r.r) ? 0.5 * (r.l + r.r) : 0.0;
    nb.cy = std::isfinite(r.t) && std::isfinite(r.b) ? 0.5 * (r.t + r.b) : 0.0;
    const double lp = std::isfinite(h_val.label_left_pad) ? h_val.label_left_pad : 0.0;
    const double rp = std::isfinite(h_val.label_right_pad) ? h_val.label_right_pad : 0.0;
    const double tp = std::isfinite(h_val.label_top_pad) ? h_val.label_top_pad : 0.0;
    const double bp = std::isfinite(h_val.label_bottom_pad) ? h_val.label_bottom_pad : 0.0;
    nb.l_ext = std::max(0.0, lp) + half_gap;
    nb.r_ext = std::max(0.0, rp) + half_gap;
    nb.t_ext = std::max(0.0, tp) + half_gap;
    nb.b_ext = std::max(0.0, bp) + half_gap;
  }

  std::vector<std::size_t> order(n);
  for (std::size_t i = 0; i < n; ++i) {
    order[i] = i;
  }

  auto sweep_x = [&]() -> bool {
    bool moved = false;
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
      const double la = boxes[a].Pl();
      const double lb = boxes[b].Pl();
      if (OrderedDoubleLess(la, lb)) {
        return true;
      }
      if (OrderedDoubleLess(lb, la)) {
        return false;
      }
      return boxes[a].id < boxes[b].id;
    });

    // Active indices keyed by Pt() in O(log N) for fast Y-window lookup.
    struct RightEv {
      double right = 0.0;
      std::size_t idx = 0;
      bool operator>(const RightEv& o) const {
        if (OrderedDoubleLess(o.right, right)) {
          return true;
        }
        if (OrderedDoubleLess(right, o.right)) {
          return false;
        }
        return idx > o.idx;
      }
    };
    std::priority_queue<RightEv, std::vector<RightEv>, std::greater<RightEv>>
        expire;
    std::set<std::pair<double, std::size_t>> active_by_top;
    std::vector<bool> is_active(n, false);

    for (std::size_t u : order) {
      const double ul = boxes[u].Pl();
      while (!expire.empty() && expire.top().right <= ul + 1e-6) {
        const std::size_t v = expire.top().idx;
        expire.pop();
        if (is_active[v]) {
          active_by_top.erase({boxes[v].Pt(), v});
          is_active[v] = false;
        }
      }
      const double ut = boxes[u].Pt();
      const double ub = boxes[u].Pb();
      auto it = active_by_top.lower_bound({ub - 1e-6, std::size_t{0}});
      std::size_t checked = 0;
      double min_new_pl = ul;
      while (it != active_by_top.begin() && checked < 24) {
        --it;
        ++checked;
        const std::size_t v = it->second;
        if (boxes[v].Pb() > ut + 1e-6 && boxes[v].Pt() < ub - 1e-6) {
          const double req_pl = boxes[v].Pr() + 0.5;
          if (req_pl > min_new_pl) {
            min_new_pl = req_pl;
          }
        }
      }
      if (min_new_pl > ul + 1e-6) {
        boxes[u].cx += (min_new_pl - ul);
        moved = true;
      }
      active_by_top.insert({boxes[u].Pt(), u});
      is_active[u] = true;
      expire.push({boxes[u].Pr(), u});
    }
    return moved;
  };

  auto sweep_y = [&]() -> bool {
    bool moved = false;
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
      const double ta = boxes[a].Pt();
      const double tb = boxes[b].Pt();
      if (OrderedDoubleLess(ta, tb)) {
        return true;
      }
      if (OrderedDoubleLess(tb, ta)) {
        return false;
      }
      return boxes[a].id < boxes[b].id;
    });

    struct BotEv {
      double bot = 0.0;
      std::size_t idx = 0;
      bool operator>(const BotEv& o) const {
        if (OrderedDoubleLess(o.bot, bot)) {
          return true;
        }
        if (OrderedDoubleLess(bot, o.bot)) {
          return false;
        }
        return idx > o.idx;
      }
    };
    std::priority_queue<BotEv, std::vector<BotEv>, std::greater<BotEv>> expire;
    std::set<std::pair<double, std::size_t>> active_by_left;
    std::vector<bool> is_active(n, false);

    for (std::size_t u : order) {
      const double ut = boxes[u].Pt();
      while (!expire.empty() && expire.top().bot <= ut + 1e-6) {
        const std::size_t v = expire.top().idx;
        expire.pop();
        if (is_active[v]) {
          active_by_left.erase({boxes[v].Pl(), v});
          is_active[v] = false;
        }
      }
      const double ul = boxes[u].Pl();
      const double ur = boxes[u].Pr();
      auto it = active_by_left.lower_bound({ur - 1e-6, std::size_t{0}});
      std::size_t checked = 0;
      double min_new_pt = ut;
      while (it != active_by_left.begin() && checked < 24) {
        --it;
        ++checked;
        const std::size_t v = it->second;
        if (boxes[v].Pr() > ul + 1e-6 && boxes[v].Pl() < ur - 1e-6) {
          const double req_pt = boxes[v].Pb() + 0.5;
          if (req_pt > min_new_pt) {
            min_new_pt = req_pt;
          }
        }
      }
      if (min_new_pt > ut + 1e-6) {
        boxes[u].cy += (min_new_pt - ut);
        moved = true;
      }
      active_by_left.insert({boxes[u].Pl(), u});
      is_active[u] = true;
      expire.push({boxes[u].Pb(), u});
    }
    return moved;
  };

  std::vector<double> orig_cx(n, 0.0);
  std::vector<double> orig_cy(n, 0.0);
  for (std::size_t i = 0; i < n; ++i) {
    orig_cx[i] = boxes[i].cx;
    orig_cy[i] = boxes[i].cy;
  }

  for (int pass = 0; pass < 8; ++pass) {
    const bool mx = sweep_x();
    const bool my = sweep_y();
    if (!mx && !my) {
      break;
    }
  }

  // Snap outward (never inward) to grid_snap (optionally only on axes moved by
  // overlap removal so pre-aligned pin collinearity is preserved in Track A).
  for (std::size_t i = 0; i < n; ++i) {
    const bool snap_x =
        !preserve_unmoved_axes || std::abs(boxes[i].cx - orig_cx[i]) > 1e-6;
    const bool snap_y =
        !preserve_unmoved_axes || std::abs(boxes[i].cy - orig_cy[i]) > 1e-6;
    const double raw_nl = boxes[i].cx - 0.5 * boxes[i].w;
    const double raw_nt = boxes[i].cy - 0.5 * boxes[i].h;
    double nl = (snap_x && cfg.grid_snap > 0.0 && std::isfinite(raw_nl))
                    ? std::ceil(raw_nl / cfg.grid_snap - 1e-9) * cfg.grid_snap
                    : raw_nl;
    double nt = (snap_y && cfg.grid_snap > 0.0 && std::isfinite(raw_nt))
                    ? std::ceil(raw_nt / cfg.grid_snap - 1e-9) * cfg.grid_snap
                    : raw_nt;
    if (!std::isfinite(nl)) {
      nl = 0.0;
    }
    if (!std::isfinite(nt)) {
      nt = 0.0;
    }
    (*placed_blocks)[i].second = {nl, nt, nl + boxes[i].w, nt + boxes[i].h};
  }

  // Exact O(N log N) sweep verification over full padded boxes (including
  // label_*_pad and 0.5*pad_gap on both X and Y) with fixed-point chain push.
  auto rect_of = [&](std::size_t idx) -> const Rect& {
    return (*placed_blocks)[idx].second;
  };
  double max_pad_h = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    max_pad_h = std::max(
        max_pad_h, boxes[i].h + boxes[i].t_ext + boxes[i].b_ext);
  }
  std::vector<std::size_t> y_ov;
  for (int guard_pass = 0; guard_pass < 8; ++guard_pass) {
    bool any_overlap = false;
    std::sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) {
      const double la = rect_of(a).l - boxes[a].l_ext;
      const double lb = rect_of(b).l - boxes[b].l_ext;
      if (OrderedDoubleLess(la, lb)) {
        return true;
      }
      if (OrderedDoubleLess(lb, la)) {
        return false;
      }
      return (*placed_blocks)[a].first < (*placed_blocks)[b].first;
    });
    struct ExpEv {
      double r = 0.0;
      std::size_t idx = 0;
      bool operator>(const ExpEv& o) const {
        if (OrderedDoubleLess(o.r, r)) {
          return true;
        }
        if (OrderedDoubleLess(r, o.r)) {
          return false;
        }
        return idx > o.idx;
      }
    };
    std::priority_queue<ExpEv, std::vector<ExpEv>, std::greater<ExpEv>> exp_q;
    std::set<std::pair<double, std::size_t>> active_by_top;
    std::vector<bool> is_active(n, false);
    for (std::size_t u : order) {
      Rect& ru = (*placed_blocks)[u].second;
      const double pl0 = ru.l - boxes[u].l_ext;
      const double pt0 = ru.t - boxes[u].t_ext;
      const double pb0 = ru.b + boxes[u].b_ext;
      while (!exp_q.empty() && exp_q.top().r <= pl0 + 1e-6) {
        const std::size_t rem = exp_q.top().idx;
        exp_q.pop();
        if (is_active[rem]) {
          active_by_top.erase({rect_of(rem).t - boxes[rem].t_ext, rem});
          is_active[rem] = false;
        }
      }
      y_ov.clear();
      for (auto it = active_by_top.lower_bound(
               {pt0 - max_pad_h - 1e-6, std::size_t{0}});
           it != active_by_top.end() && it->first < pb0 - 1e-6; ++it) {
        const std::size_t v = it->second;
        const Rect& rv = rect_of(v);
        if (rv.b + boxes[v].b_ext > pt0 + 1e-6 &&
            rv.t - boxes[v].t_ext < pb0 - 1e-6) {
          y_ov.push_back(v);
        }
      }
      double req_pl = pl0;
      const double pad_w_u = boxes[u].w + boxes[u].l_ext + boxes[u].r_ext;
      bool changed = true;
      std::size_t fp_iter = 0;
      while (changed && fp_iter <= y_ov.size()) {
        changed = false;
        ++fp_iter;
        for (std::size_t v : y_ov) {
          const Rect& rv = rect_of(v);
          const double vl = rv.l - boxes[v].l_ext;
          const double vr = rv.r + boxes[v].r_ext;
          if (vl < req_pl + pad_w_u - 1e-6 && vr > req_pl + 1e-6) {
            double next_pl = vr + 1e-3;
            if (cfg.grid_snap > 0.0) {
              const double req_l = vr + boxes[u].l_ext;
              double nl =
                  std::ceil(req_l / cfg.grid_snap - 1e-9) * cfg.grid_snap;
              if (nl - boxes[u].l_ext < vr - 1e-6) {
                nl += cfg.grid_snap;
              }
              next_pl = nl - boxes[u].l_ext;
            }
            if (next_pl > req_pl + 1e-6) {
              req_pl = next_pl;
              changed = true;
            }
          }
        }
      }
      if (req_pl > pl0 + 1e-6) {
        any_overlap = true;
        const double nl = req_pl + boxes[u].l_ext;
        ru.l = nl;
        ru.r = nl + boxes[u].w;
      }
      active_by_top.insert({pt0, u});
      is_active[u] = true;
      exp_q.push({ru.r + boxes[u].r_ext, u});
    }
    if (!any_overlap) {
      break;
    }
  }
}

// Track A: Power Electronics Ladder / Spine Alignment.
bool TryPlaceLadderTrackA(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::vector<EquipotentialNet>& nets, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects, Rect orig_bbox, bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out) {
  if (movable_ids.size() < 3 || movable_ids.size() > cfg.ladder_max_blocks) {
    return false;
  }

  auto get_hint = [&](Id bid) -> BlockLayoutHint {
    const auto it = hints.find(bid);
    return (it != hints.end()) ? it->second : BlockLayoutHint{};
  };

  std::unordered_map<Id, std::size_t> id_to_idx;
  id_to_idx.reserve(movable_ids.size());
  for (std::size_t i = 0; i < movable_ids.size(); ++i) {
    id_to_idx.emplace(movable_ids[i], i);
  }

  // Locate return / ground rail net.
  std::size_t return_rail_idx = nets.size();
  std::size_t best_rail_size = 0;
  for (std::size_t ni = 0; ni < nets.size(); ++ni) {
    if (!nets[ni].is_rail) {
      continue;
    }
    if (nets[ni].is_ground_rail) {
      return_rail_idx = ni;
      break;
    }
    if (!nets[ni].is_power_rail &&
        nets[ni].terminals.size() > best_rail_size) {
      best_rail_size = nets[ni].terminals.size();
      return_rail_idx = ni;
    }
  }
  if (return_rail_idx >= nets.size()) {
    return false;
  }

  const std::size_t n = movable_ids.size();
  std::vector<bool> touches_return(n, false);
  std::vector<bool> touches_power(n, false);
  std::vector<bool> is_rail_ref(n, false);
  std::vector<bool> is_source_blk(n, false);
  for (std::size_t i = 0; i < n; ++i) {
    const BlockLayoutHint h = get_hint(movable_ids[i]);
    if (h.electrical_role == ElectricalRole::kIsolationBarrier) {
      return false;  // Isolation multi-island topologies belong to Track B.
    }
    if (h.electrical_role == ElectricalRole::kGroundRef ||
        h.electrical_role == ElectricalRole::kPowerRail) {
      is_rail_ref[i] = true;
    }
    if (h.electrical_role == ElectricalRole::kSource) {
      is_source_blk[i] = true;
    }
  }

  std::vector<std::vector<std::size_t>> blk_nonrail_nets(n);
  std::vector<std::vector<std::size_t>> net_blks(nets.size());
  for (std::size_t ni = 0; ni < nets.size(); ++ni) {
    std::vector<std::size_t> seen_b;
    for (const TerminalRef& tr : nets[ni].terminals) {
      const auto it = id_to_idx.find(tr.block_id);
      if (it == id_to_idx.end()) {
        continue;
      }
      seen_b.push_back(it->second);
    }
    std::sort(seen_b.begin(), seen_b.end());
    seen_b.erase(std::unique(seen_b.begin(), seen_b.end()), seen_b.end());
    net_blks[ni] = seen_b;
    if (ni == return_rail_idx) {
      for (std::size_t b : seen_b) {
        touches_return[b] = true;
      }
    } else if (nets[ni].is_power_rail) {
      for (std::size_t b : seen_b) {
        touches_power[b] = true;
      }
    } else if (!nets[ni].is_rail) {
      for (std::size_t b : seen_b) {
        blk_nonrail_nets[b].push_back(ni);
      }
    }
  }

  // Symmetric bridges (e.g., H-bridge with >= 2 non-source switches tying to an
  // explicit power rail) should use Track B so bridge arms separate cleanly.
  std::size_t power_bridge_cnt = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (touches_power[i] && !is_source_blk[i] && !is_rail_ref[i]) {
      ++power_bridge_cnt;
    }
  }
  if (power_bridge_cnt >= 2) {
    return false;
  }

  // Shunt candidates: non-source, non-rail-ref blocks (plus vertical-only
  // shunt sources when at least two series spine blocks remain) with 1
  // non-rail net and touching the return rail.
  auto is_vertical_shunt_source = [&](std::size_t idx) -> bool {
    if (!is_source_blk[idx] || is_rail_ref[idx] || !touches_return[idx] ||
        blk_nonrail_nets[idx].size() != 1) {
      return false;
    }
    const Id bid = movable_ids[idx];
    const auto bit = blocks.find(bid);
    if (bit == blocks.end()) {
      return false;
    }
    bool saw_phys_pin = false;
    auto check_net_pins = [&](std::size_t ni) -> bool {
      for (const TerminalRef& tr : nets[ni].terminals) {
        if (tr.block_id != bid) {
          continue;
        }
        const Pin* p = FindPinPtr(bit->second, tr.pin_id);
        if (!p) {
          return false;
        }
        if ((p->dirs & (kLeft | kRight)) != 0 ||
            (p->dirs & (kUp | kDown)) == 0) {
          return false;
        }
        saw_phys_pin = true;
      }
      return true;
    };
    return check_net_pins(blk_nonrail_nets[idx][0]) &&
           check_net_pins(return_rail_idx) && saw_phys_pin;
  };

  std::vector<bool> is_shunt(n, false);
  std::size_t shunt_cnt = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (!is_source_blk[i] && !is_rail_ref[i] && touches_return[i] &&
        blk_nonrail_nets[i].size() == 1) {
      is_shunt[i] = true;
      ++shunt_cnt;
    }
  }
  std::vector<std::size_t> vert_source_shunts;
  for (std::size_t i = 0; i < n; ++i) {
    if (!is_shunt[i] && is_vertical_shunt_source(i)) {
      vert_source_shunts.push_back(i);
    }
  }
  if (!vert_source_shunts.empty()) {
    std::size_t rem_non_shunt = 0;
    for (std::size_t i = 0; i < n; ++i) {
      if (!is_shunt[i] && !is_rail_ref[i] &&
          std::find(vert_source_shunts.begin(), vert_source_shunts.end(), i) ==
              vert_source_shunts.end()) {
        ++rem_non_shunt;
      }
    }
    if (rem_non_shunt >= 2) {
      for (std::size_t idx : vert_source_shunts) {
        is_shunt[idx] = true;
        ++shunt_cnt;
      }
    }
  }
  if (shunt_cnt == 0) {
    return false;
  }

  // Build adjacency among series spine candidates (non-shunt, non-rail-ref).
  std::vector<std::vector<std::size_t>> spine_adj(n);
  for (std::size_t ni = 0; ni < nets.size(); ++ni) {
    if (nets[ni].is_rail) {
      continue;
    }
    const auto& members = net_blks[ni];
    for (std::size_t a = 0; a < members.size(); ++a) {
      const std::size_t u = members[a];
      if (is_shunt[u] || is_rail_ref[u]) {
        continue;
      }
      for (std::size_t b = a + 1; b < members.size(); ++b) {
        const std::size_t v = members[b];
        if (is_shunt[v] || is_rail_ref[v]) {
          continue;
        }
        spine_adj[u].push_back(v);
        spine_adj[v].push_back(u);
      }
    }
  }
  for (auto& nbrs : spine_adj) {
    std::sort(nbrs.begin(), nbrs.end());
    nbrs.erase(std::unique(nbrs.begin(), nbrs.end()), nbrs.end());
  }

  // Extract longest simple path from kSource (or spine node attached to a
  // vertical shunt source) or across leaves.
  std::vector<std::size_t> seeds;
  for (std::size_t i = 0; i < n; ++i) {
    if (is_source_blk[i] && !is_shunt[i]) {
      seeds.push_back(i);
    }
  }
  if (seeds.empty()) {
    std::vector<bool> attached_to_source_shunt(n, false);
    for (std::size_t i = 0; i < n; ++i) {
      if (!is_source_blk[i] || !is_shunt[i] || blk_nonrail_nets[i].empty()) {
        continue;
      }
      const std::size_t net_idx = blk_nonrail_nets[i][0];
      for (std::size_t m_idx : net_blks[net_idx]) {
        if (!is_shunt[m_idx] && !is_rail_ref[m_idx]) {
          attached_to_source_shunt[m_idx] = true;
        }
      }
    }
    for (std::size_t i = 0; i < n; ++i) {
      if (attached_to_source_shunt[i] && spine_adj[i].size() <= 1) {
        seeds.push_back(i);
      }
    }
    if (seeds.empty()) {
      for (std::size_t i = 0; i < n; ++i) {
        if (attached_to_source_shunt[i]) {
          seeds.push_back(i);
        }
      }
    }
  }
  if (seeds.empty()) {
    for (std::size_t i = 0; i < n; ++i) {
      if (!is_shunt[i] && !is_rail_ref[i] && spine_adj[i].size() == 1) {
        seeds.push_back(i);
      }
    }
  }
  if (seeds.empty()) {
    for (std::size_t i = 0; i < n; ++i) {
      if (!is_shunt[i] && !is_rail_ref[i] && !spine_adj[i].empty()) {
        seeds.push_back(i);
      }
    }
  }
  if (seeds.empty()) {
    return false;
  }

  std::vector<std::size_t> best_spine;
  std::vector<std::size_t> cur_path;
  std::vector<bool> on_path(n, false);
  std::size_t dfs_steps = 0;
  constexpr std::size_t kMaxDfsSteps = 8000;

  auto dfs_longest = [&](auto& self, std::size_t u) -> void {
    if (++dfs_steps > kMaxDfsSteps) {
      return;
    }
    on_path[u] = true;
    cur_path.push_back(u);
    if (cur_path.size() > best_spine.size()) {
      best_spine = cur_path;
    }
    for (std::size_t v : spine_adj[u]) {
      if (!on_path[v]) {
        self(self, v);
      }
    }
    cur_path.pop_back();
    on_path[u] = false;
  };

  for (std::size_t s : seeds) {
    dfs_longest(dfs_longest, s);
    if (dfs_steps > kMaxDfsSteps) {
      break;
    }
  }
  if (best_spine.size() < 2) {
    return false;
  }

  // Map consecutive spine edges to shared non-rail net indices, plus optional
  // head/tail output nets.
  const std::size_t m = best_spine.size();
  std::vector<bool> in_spine(n, false);
  for (std::size_t b : best_spine) {
    in_spine[b] = true;
  }

  auto find_shared_net = [&](std::size_t u, std::size_t v) -> std::size_t {
    for (std::size_t nu : blk_nonrail_nets[u]) {
      for (std::size_t nv : blk_nonrail_nets[v]) {
        if (nu == nv) {
          return nu;
        }
      }
    }
    return nets.size();
  };

  std::unordered_map<std::size_t, std::size_t> net_to_slot;
  const std::size_t kHeadSlot = m;
  for (std::size_t i = 0; i + 1 < m; ++i) {
    const std::size_t snet = find_shared_net(best_spine[i], best_spine[i + 1]);
    if (snet < nets.size()) {
      net_to_slot[snet] = i;  // Gap right of spine_blocks[i].
    }
  }
  // Tail output net attached to best_spine.back() (e.g. Boost output rail).
  for (std::size_t nu : blk_nonrail_nets[best_spine.back()]) {
    if (!net_to_slot.count(nu)) {
      net_to_slot[nu] = m - 1;  // Output slot right of spine_blocks.back().
    }
  }
  // Head net on best_spine.front() if distinct from spine edges -> dedicated
  // left-side head slot (strictly separate from gap 0).
  for (std::size_t nu : blk_nonrail_nets[best_spine.front()]) {
    if (!net_to_slot.count(nu)) {
      net_to_slot[nu] = kHeadSlot;
    }
  }

  std::vector<std::vector<std::size_t>> slot_shunts(m);
  std::vector<std::size_t> head_shunts;
  std::size_t attached_shunt_cnt = 0;
  for (std::size_t i = 0; i < n; ++i) {
    if (!is_shunt[i] || blk_nonrail_nets[i].empty()) {
      continue;
    }
    const auto sit = net_to_slot.find(blk_nonrail_nets[i][0]);
    if (sit != net_to_slot.end()) {
      if (sit->second == kHeadSlot) {
        head_shunts.push_back(i);
      } else {
        slot_shunts[sit->second].push_back(i);
      }
      ++attached_shunt_cnt;
    }
  }
  if (attached_shunt_cnt == 0) {
    return false;
  }

  // Coverage gate: at least 65% of movable blocks must belong to spine +
  // attached shunts + rail references.
  std::size_t covered_cnt = m + attached_shunt_cnt;
  for (std::size_t i = 0; i < n; ++i) {
    if (is_rail_ref[i]) {
      ++covered_cnt;
    }
  }
  if (covered_cnt * 100 < n * 65) {
    return false;
  }

  auto shunt_role_rank = [&](std::size_t idx) -> int {
    if (is_source_blk[idx]) {
      return 0;
    }
    const Id bid = movable_ids[idx];
    const BlockLayoutHint h = get_hint(bid);
    if (h.electrical_role == ElectricalRole::kLoad) {
      return 3;
    }
    if (h.electrical_role == ElectricalRole::kSensor) {
      return 1;
    }
    const auto bit = blocks.find(bid);
    if (bit != blocks.end() && bit->second.pins.size() > 2) {
      return 1;
    }
    return 2;
  };
  auto sort_shunt_list = [&](std::vector<std::size_t>& sl) {
    std::sort(sl.begin(), sl.end(),
              [&](std::size_t a, std::size_t b) -> bool {
      const int ra_rank = shunt_role_rank(a);
      const int rb_rank = shunt_role_rank(b);
      if (ra_rank != rb_rank) {
        return ra_rank < rb_rank;
      }
      const Rect& ra = blocks.at(movable_ids[a]).rect;
      const Rect& rb = blocks.at(movable_ids[b]).rect;
      const double xa = 0.5 * (ra.l + ra.r);
      const double xb = 0.5 * (rb.l + rb.r);
      if (OrderedDoubleLess(xa, xb)) {
        return true;
      }
      if (OrderedDoubleLess(xb, xa)) {
        return false;
      }
      return movable_ids[a] < movable_ids[b];
    });
  };
  sort_shunt_list(head_shunts);
  for (auto& sl : slot_shunts) {
    sort_shunt_list(sl);
  }

  // Compute clean non-overlapping coordinates: top horizontal spine + vertical
  // shunt drops below gaps/output + bottom return path.
  const double obs_buf = std::max(0.0, cfg.obstacle_buffer);
  const double series_gap =
      std::max(std::min(cfg.base_col_gap, 36.0), 2.0 * obs_buf + 20.0);
  const double spine_shunt_gap = std::max(2.0 * obs_buf + 12.0, 24.0);
  const double shunt_gap = std::max(cfg.wire_channel_step + 16.0,
                                    2.0 * obs_buf + 20.0);
  const double row_gap = std::max(cfg.row_gap, 2.0 * obs_buf + 32.0);
  const double stub_dist = std::max(
      {cfg.corridor_end_clearance, obs_buf + 4.0,
       cfg.grid_snap > 0.0 ? cfg.grid_snap : 5.0});
  const double track_step = std::max(8.0, cfg.wire_channel_step);

  // Align horizontal spine pins strictly along one common Y axis so mixed-
  // height series blocks (e.g. Current Sensor vs Inductor) connect cleanly.
  auto spine_pin_y_offset = [&](Id bid, double ht) -> double {
    const auto bit = blocks.find(bid);
    if (bit == blocks.end()) {
      return 0.5 * ht;
    }
    double sum_y = 0.0;
    std::size_t cnt = 0;
    for (const Pin& p : bit->second.pins) {
      const unsigned pdir = PrimaryPinDir(p.dirs);
      if (pdir == kLeft || pdir == kRight) {
        sum_y += p.y * ht;
        ++cnt;
      }
    }
    return cnt > 0 ? (sum_y / static_cast<double>(cnt)) : (0.5 * ht);
  };

  double max_spine_above = 0.0;
  double max_spine_below = 0.0;
  for (std::size_t u : best_spine) {
    const Id bid = movable_ids[u];
    const Rect& r = blocks.at(bid).rect;
    const BlockLayoutHint h = get_hint(bid);
    const double raw_bh = r.b - r.t;
    const double bh = std::max(1.0, std::isfinite(raw_bh) ? raw_bh : 1.0);
    const double py_off = spine_pin_y_offset(bid, bh);
    max_spine_above = std::max(max_spine_above, py_off + h.label_top_pad);
    max_spine_below =
        std::max(max_spine_below, (bh - py_off) + h.label_bottom_pad);
  }
  const double spine_axis_y = SnapVal(max_spine_above, cfg.grid_snap);
  double max_shunt_top_pad = 0.0;
  for (std::size_t su : head_shunts) {
    max_shunt_top_pad =
        std::max(max_shunt_top_pad, get_hint(movable_ids[su]).label_top_pad);
  }
  for (const auto& sl : slot_shunts) {
    for (std::size_t su : sl) {
      max_shunt_top_pad =
          std::max(max_shunt_top_pad, get_hint(movable_ids[su]).label_top_pad);
    }
  }
  const double shunt_row_top = SnapVal(
      spine_axis_y + max_spine_below + row_gap + max_shunt_top_pad,
      cfg.grid_snap);

  std::vector<std::pair<Id, Rect>> placed;
  placed.reserve(n);
  std::vector<bool> is_placed(n, false);
  double cursor_x = 0.0;
  double max_shunt_bottom = shunt_row_top;
  double max_shunt_raw_bottom = shunt_row_top;
  double max_shunt_bottom_pad = 0.0;
  bool has_anchor_shunt_pin_x = false;
  double anchor_shunt_pin_x = 0.0;
  auto record_return_pin_x = [&](std::size_t idx, const Rect& r) {
    if (!touches_return[idx]) {
      return;
    }
    const Id bid = movable_ids[idx];
    for (const TerminalRef& tr : nets[return_rail_idx].terminals) {
      if (tr.block_id == bid) {
        if (const Pin* rp = FindPinPtr(blocks.at(bid), tr.pin_id)) {
          const double px = PinPosition(r, *rp).x;
          if (!has_anchor_shunt_pin_x || px < anchor_shunt_pin_x) {
            anchor_shunt_pin_x = px;
            has_anchor_shunt_pin_x = true;
          }
          break;
        }
      }
    }
  };

  auto place_shunt_group = [&](const std::vector<std::size_t>& group,
                               double trail_gap) {
    if (group.empty()) {
      return;
    }
    double sx = cursor_x;
    for (std::size_t si = 0; si < group.size(); ++si) {
      const std::size_t su = group[si];
      const Id sbid = movable_ids[su];
      const Rect& sorig = blocks.at(sbid).rect;
      const BlockLayoutHint sh = get_hint(sbid);
      const double raw_sw = sorig.r - sorig.l;
      const double raw_sht = sorig.b - sorig.t;
      const double sw = std::max(1.0, std::isfinite(raw_sw) ? raw_sw : 1.0);
      const double sht =
          std::max(1.0, std::isfinite(raw_sht) ? raw_sht : 1.0);
      const double snl = SnapVal(sx + sh.label_left_pad, cfg.grid_snap);
      const double snt = shunt_row_top;
      const Rect srect{snl, snt, snl + sw, snt + sht};
      placed.emplace_back(sbid, srect);
      is_placed[su] = true;
      record_return_pin_x(su, srect);
      max_shunt_bottom =
          std::max(max_shunt_bottom, snt + sht + sh.label_bottom_pad);
      max_shunt_raw_bottom = std::max(max_shunt_raw_bottom, snt + sht);
      max_shunt_bottom_pad = std::max(max_shunt_bottom_pad, sh.label_bottom_pad);
      sx = snl + sw + sh.label_right_pad + shunt_gap;
    }
    cursor_x = sx - shunt_gap + trail_gap;
  };

  place_shunt_group(head_shunts, spine_shunt_gap);

  for (std::size_t i = 0; i < m; ++i) {
    const std::size_t u = best_spine[i];
    const Id bid = movable_ids[u];
    const Rect& orig = blocks.at(bid).rect;
    const BlockLayoutHint h = get_hint(bid);
    const double raw_w = orig.r - orig.l;
    const double raw_ht = orig.b - orig.t;
    const double w = std::max(1.0, std::isfinite(raw_w) ? raw_w : 1.0);
    const double ht = std::max(1.0, std::isfinite(raw_ht) ? raw_ht : 1.0);
    const double nl = SnapVal(cursor_x + h.label_left_pad, cfg.grid_snap);
    const double py_off = spine_pin_y_offset(bid, ht);
    const double nt = spine_axis_y - py_off;
    const Rect spine_rect{nl, nt, nl + w, nt + ht};
    placed.emplace_back(bid, spine_rect);
    is_placed[u] = true;
    record_return_pin_x(u, spine_rect);
    const double next_gap =
        slot_shunts[i].empty() ? series_gap : spine_shunt_gap;
    cursor_x = nl + w + h.label_right_pad + next_gap;

    const double trail_gap =
        (i + 1 < m) ? spine_shunt_gap : series_gap;
    place_shunt_group(slot_shunts[i], trail_gap);
  }

  // Place any remaining unplaced movable blocks (e.g. explicit ground/power ref
  // symbols or minor extra nodes) cleanly on the bottom row below shunts so
  // they never block the vertical drops and keep bottom bus clear.
  double extra_x = 0.0;
  const double top_drop = std::max(0.0, shunt_row_top - spine_axis_y);
  const double bottom_drop =
      std::max(top_drop, max_shunt_bottom_pad + stub_dist + obs_buf);
  const double sym_bus_y =
      SnapValOutward(max_shunt_raw_bottom + bottom_drop, cfg.grid_snap, false);
  const double extra_top = std::max(max_shunt_bottom + 2.0 * stub_dist + track_step,
                                    sym_bus_y + stub_dist + obs_buf);
  for (std::size_t i = 0; i < n; ++i) {
    if (is_placed[i]) {
      continue;
    }
    const Id bid = movable_ids[i];
    const Rect& orig = blocks.at(bid).rect;
    const BlockLayoutHint h = get_hint(bid);
    const double raw_w = orig.r - orig.l;
    const double raw_ht = orig.b - orig.t;
    const double w = std::max(1.0, std::isfinite(raw_w) ? raw_w : 1.0);
    const double ht = std::max(1.0, std::isfinite(raw_ht) ? raw_ht : 1.0);
    double nl = SnapVal(extra_x + h.label_left_pad, cfg.grid_snap);
    if (h.electrical_role == ElectricalRole::kGroundRef &&
        has_anchor_shunt_pin_x) {
      double gnd_pin_x_off = 0.5 * w;
      const auto bit = blocks.find(bid);
      if (bit != blocks.end() && !bit->second.pins.empty()) {
        gnd_pin_x_off = bit->second.pins.front().x * w;
      }
      const double aligned_nl = anchor_shunt_pin_x - gnd_pin_x_off;
      if (aligned_nl >= extra_x + h.label_left_pad - 1e-6) {
        nl = aligned_nl;
      }
    }
    const double nt = SnapVal(extra_top + h.label_top_pad, cfg.grid_snap);
    placed.emplace_back(bid, Rect{nl, nt, nl + w, nt + ht});
    extra_x = nl + w + h.label_right_pad + series_gap;
  }

  RemoveOverlapsVpsc2D(&placed, hints, cfg, true);

  // Re-center centroid to original movable bbox center.
  Rect new_bbox{};
  bool has_new_bbox = false;
  for (const auto& kv : placed) {
    if (!has_new_bbox) {
      new_bbox = kv.second;
      has_new_bbox = true;
    } else {
      new_bbox.l = std::min(new_bbox.l, kv.second.l);
      new_bbox.t = std::min(new_bbox.t, kv.second.t);
      new_bbox.r = std::max(new_bbox.r, kv.second.r);
      new_bbox.b = std::max(new_bbox.b, kv.second.b);
    }
  }
  if (has_orig_bbox && has_new_bbox) {
    const double dx = SnapVal(
        0.5 * (orig_bbox.l + orig_bbox.r) - 0.5 * (new_bbox.l + new_bbox.r),
        cfg.grid_snap);
    const double dy = SnapVal(
        0.5 * (orig_bbox.t + orig_bbox.b) - 0.5 * (new_bbox.t + new_bbox.b),
        cfg.grid_snap);
    if (std::isfinite(dx) && std::isfinite(dy)) {
      for (auto& kv : placed) {
        kv.second.l += dx;
        kv.second.r += dx;
        kv.second.t += dy;
        kv.second.b += dy;
      }
    }
  }

  if (!locked_rects.empty()) {
    (void)ResolvePartialLayoutAgainstFixedObstacles(&placed, nullptr,
                                                    locked_rects, cfg);
  }
  *placed_blocks_out = std::move(placed);
  return true;
}

// Track B: Sparse Pivot Stress + Electrical-Only DC Potential Y Soft Anchoring
// + 2D VPSC Overlap Removal.
void PlaceSparsePivotStressTrackB(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<EquipotentialNet>& nets, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects, Rect orig_bbox, bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out) {
  const std::size_t n = movable_ids.size();
  auto get_hint = [&](Id bid) -> BlockLayoutHint {
    const auto it = hints.find(bid);
    return (it != hints.end()) ? it->second : BlockLayoutHint{};
  };

  std::unordered_map<Id, std::size_t> id_to_idx;
  id_to_idx.reserve(n);
  for (std::size_t i = 0; i < n; ++i) {
    id_to_idx.emplace(movable_ids[i], i);
  }

  // 1. Rail-stripped undirected graph.
  std::vector<std::vector<std::size_t>> adj(n);
  auto add_edge = [&](Id a, Id b) {
    if (a == b) {
      return;
    }
    const auto ita = id_to_idx.find(a);
    const auto itb = id_to_idx.find(b);
    if (ita == id_to_idx.end() || itb == id_to_idx.end()) {
      return;
    }
    adj[ita->second].push_back(itb->second);
    adj[itb->second].push_back(ita->second);
  };

  std::unordered_set<Id> rail_conn_ids;
  for (const EquipotentialNet& net : nets) {
    if (net.is_rail) {
      rail_conn_ids.insert(net.conn_ids.begin(), net.conn_ids.end());
      continue;
    }
    if (net.terminals.size() >= 2) {
      std::vector<Id> uniq_blks;
      uniq_blks.reserve(net.terminals.size());
      for (const TerminalRef& tr : net.terminals) {
        if (id_to_idx.count(tr.block_id)) {
          uniq_blks.push_back(tr.block_id);
        }
      }
      std::sort(uniq_blks.begin(), uniq_blks.end());
      uniq_blks.erase(std::unique(uniq_blks.begin(), uniq_blks.end()),
                      uniq_blks.end());
      if (uniq_blks.size() >= 3 && uniq_blks.size() <= 8) {
        for (std::size_t i = 0; i < uniq_blks.size(); ++i) {
          for (std::size_t j = i + 1; j < uniq_blks.size(); ++j) {
            add_edge(uniq_blks[i], uniq_blks[j]);
          }
        }
      } else if (uniq_blks.size() >= 2) {
        const Id anchor_blk = uniq_blks.front();
        for (std::size_t i = 1; i < uniq_blks.size(); ++i) {
          add_edge(anchor_blk, uniq_blks[i]);
        }
      }
    }
  }
  for (const auto& kv : conns) {
    if (!rail_conn_ids.count(kv.first)) {
      add_edge(kv.second.src, kv.second.dst);
    }
  }
  for (auto& nbrs : adj) {
    std::sort(nbrs.begin(), nbrs.end());
    nbrs.erase(std::unique(nbrs.begin(), nbrs.end()), nbrs.end());
  }

  struct PinEdge {
    std::size_t nbr = 0;
    double dx = 0.0;
    double dy = 0.0;
  };
  std::vector<std::vector<PinEdge>> pin_edges(n);
  auto pin_unit_vec = [](unsigned dir, double* ux, double* uy) {
    switch (dir) {
      case kRight:
        *ux = 1.0;
        *uy = 0.0;
        break;
      case kLeft:
        *ux = -1.0;
        *uy = 0.0;
        break;
      case kDown:
        *ux = 0.0;
        *uy = 1.0;
        break;
      case kUp:
        *ux = 0.0;
        *uy = -1.0;
        break;
      default:
        *ux = 0.0;
        *uy = 0.0;
        break;
    }
  };
  for (const auto& kv : conns) {
    if (rail_conn_ids.count(kv.first)) {
      continue;
    }
    const Conn& c = kv.second;
    if (c.src == c.dst) {
      continue;
    }
    const auto ita = id_to_idx.find(c.src);
    const auto itb = id_to_idx.find(c.dst);
    if (ita == id_to_idx.end() || itb == id_to_idx.end()) {
      continue;
    }
    const Pin* sp = FindPinPtr(blocks.at(c.src), c.sp);
    const Pin* dp = FindPinPtr(blocks.at(c.dst), c.dp);
    const bool src_pin_fixed =
        !cfg.auto_rotate_physical_components || get_hint(c.src).orientation_locked;
    const bool dst_pin_fixed =
        !cfg.auto_rotate_physical_components || get_hint(c.dst).orientation_locked;
    if (sp && src_pin_fixed) {
      double ux = 0.0, uy = 0.0;
      pin_unit_vec(PrimaryPinDir(sp->dirs), &ux, &uy);
      pin_edges[ita->second].push_back({itb->second, ux, uy});
    }
    if (dp && dst_pin_fixed) {
      double ux = 0.0, uy = 0.0;
      pin_unit_vec(PrimaryPinDir(dp->dirs), &ux, &uy);
      pin_edges[itb->second].push_back({ita->second, ux, uy});
    }
  }

  // Estimate average block span for ideal geodesic edge length L.
  double span_sum = 0.0;
  for (Id bid : movable_ids) {
    const Rect& r = blocks.at(bid).rect;
    const double rw = std::max(1.0, std::isfinite(r.r - r.l) ? (r.r - r.l) : 1.0);
    const double rh = std::max(1.0, std::isfinite(r.b - r.t) ? (r.b - r.t) : 1.0);
    span_sum += std::max(rw, rh);
  }
  const double avg_span = span_sum / static_cast<double>(std::max<std::size_t>(1, n));
  const double obs_buf = std::max(0.0, cfg.obstacle_buffer);
  const double ideal_len =
      avg_span + std::max(cfg.base_col_gap, 2.0 * obs_buf + 28.0);

  // 2. Partition into connected components and run Sparse Pivot Stress on each.
  std::vector<double> pos_x(n, 0.0);
  std::vector<double> pos_y(n, 0.0);
  std::vector<bool> vis(n, false);
  std::vector<int> local_idx(n, -1);
  std::vector<std::vector<std::size_t>> components;

  for (std::size_t seed = 0; seed < n; ++seed) {
    if (vis[seed]) {
      continue;
    }
    std::vector<std::size_t> comp;
    std::queue<std::size_t> q;
    vis[seed] = true;
    q.push(seed);
    while (!q.empty()) {
      const std::size_t u = q.front();
      q.pop();
      comp.push_back(u);
      for (std::size_t v : adj[u]) {
        if (!vis[v]) {
          vis[v] = true;
          q.push(v);
        }
      }
    }
    std::sort(comp.begin(), comp.end());
    const std::size_t m = comp.size();
    for (std::size_t i = 0; i < m; ++i) {
      local_idx[comp[i]] = static_cast<int>(i);
    }

    if (m == 1) {
      pos_x[comp[0]] = 0.0;
      pos_y[comp[0]] = 0.0;
    } else if (m == 2) {
      pos_x[comp[0]] = -0.5 * ideal_len;
      pos_y[comp[0]] = 0.0;
      pos_x[comp[1]] = 0.5 * ideal_len;
      pos_y[comp[1]] = 0.0;
    } else {
      const std::size_t max_pivots = (m > 1000) ? 16 : 50;
      const std::size_t k = std::min(m, max_pivots);

      // Farthest-point pivot sampling with BFS hop distances.
      std::size_t first_piv = 0;
      for (std::size_t i = 0; i < m; ++i) {
        const BlockLayoutHint h = get_hint(movable_ids[comp[i]]);
        if (h.physical_domain == LayoutPhysicalDomain::kElectrical &&
            h.electrical_role == ElectricalRole::kSource) {
          first_piv = i;
          break;
        }
      }

      std::vector<std::size_t> pivots;
      pivots.reserve(k);
      std::vector<std::vector<int>> piv_dist(k, std::vector<int>(m, 0));
      std::vector<int> min_piv_dist(m, std::numeric_limits<int>::max());
      std::vector<std::size_t> bfs_q(m);

      std::size_t cur_piv = first_piv;
      for (std::size_t pi = 0; pi < k; ++pi) {
        pivots.push_back(cur_piv);
        std::vector<int>& dists = piv_dist[pi];
        std::fill(dists.begin(), dists.end(), -1);
        std::size_t qh = 0, qt = 0;
        dists[cur_piv] = 0;
        bfs_q[qt++] = cur_piv;
        while (qh < qt) {
          const std::size_t lu = bfs_q[qh++];
          const int du = dists[lu] + 1;
          for (std::size_t gv : adj[comp[lu]]) {
            const int lv = local_idx[gv];
            if (lv >= 0 && dists[static_cast<std::size_t>(lv)] < 0) {
              dists[static_cast<std::size_t>(lv)] = du;
              bfs_q[qt++] = static_cast<std::size_t>(lv);
            }
          }
        }
        std::size_t next_piv = 0;
        int best_d = -1;
        for (std::size_t i = 0; i < m; ++i) {
          if (dists[i] >= 0 && dists[i] < min_piv_dist[i]) {
            min_piv_dist[i] = dists[i];
          }
          if (min_piv_dist[i] > best_d) {
            best_d = min_piv_dist[i];
            next_piv = i;
          }
        }
        cur_piv = next_piv;
      }

      // PivotMDS double-centered spectral initialization.
      std::vector<double> cx(m, 0.0);
      std::vector<double> cy(m, 0.0);
      {
        std::vector<double> col_mean(k, 0.0);
        std::vector<double> row_mean(m, 0.0);
        double grand_mean = 0.0;
        std::vector<double> d2(m * k, 0.0);
        for (std::size_t i = 0; i < m; ++i) {
          for (std::size_t p = 0; p < k; ++p) {
            const double d =
                static_cast<double>(std::max(0, piv_dist[p][i])) * ideal_len;
            const double val = d * d;
            d2[i * k + p] = val;
            row_mean[i] += val;
            col_mean[p] += val;
            grand_mean += val;
          }
        }
        for (std::size_t i = 0; i < m; ++i) {
          row_mean[i] /= static_cast<double>(k);
        }
        for (std::size_t p = 0; p < k; ++p) {
          col_mean[p] /= static_cast<double>(m);
        }
        grand_mean /= static_cast<double>(m * k);

        for (std::size_t i = 0; i < m; ++i) {
          for (std::size_t p = 0; p < k; ++p) {
            d2[i * k + p] =
                -0.5 * (d2[i * k + p] - row_mean[i] - col_mean[p] + grand_mean);
          }
        }

        // Compute k x k Gram matrix M = C^T C.
        std::vector<double> gram(k * k, 0.0);
        for (std::size_t i = 0; i < m; ++i) {
          const double* row = &d2[i * k];
          for (std::size_t a = 0; a < k; ++a) {
            const double ra = row[a];
            for (std::size_t b = a; b < k; ++b) {
              gram[a * k + b] += ra * row[b];
            }
          }
        }
        for (std::size_t a = 0; a < k; ++a) {
          for (std::size_t b = 0; b < a; ++b) {
            gram[a * k + b] = gram[b * k + a];
          }
        }

        auto power_vec = [&](std::vector<double>& v,
                             const std::vector<double>* orth) {
          for (std::size_t p = 0; p < k; ++p) {
            v[p] = 1.0 / std::sqrt(static_cast<double>(k)) +
                   0.01 * static_cast<double>(p + 1);
          }
          for (int it = 0; it < 20; ++it) {
            if (orth) {
              double dot = 0.0;
              for (std::size_t p = 0; p < k; ++p) {
                dot += v[p] * (*orth)[p];
              }
              for (std::size_t p = 0; p < k; ++p) {
                v[p] -= dot * (*orth)[p];
              }
            }
            std::vector<double> nxt(k, 0.0);
            for (std::size_t a = 0; a < k; ++a) {
              double s = 0.0;
              for (std::size_t b = 0; b < k; ++b) {
                s += gram[a * k + b] * v[b];
              }
              nxt[a] = s;
            }
            if (orth) {
              double dot = 0.0;
              for (std::size_t p = 0; p < k; ++p) {
                dot += nxt[p] * (*orth)[p];
              }
              for (std::size_t p = 0; p < k; ++p) {
                nxt[p] -= dot * (*orth)[p];
              }
            }
            double norm = 0.0;
            for (double x : nxt) {
              norm += x * x;
            }
            norm = std::sqrt(norm);
            if (!(norm > 1e-12) || !std::isfinite(norm)) {
              break;
            }
            for (std::size_t p = 0; p < k; ++p) {
              v[p] = nxt[p] / norm;
            }
          }
        };

        std::vector<double> e0(k, 0.0), e1(k, 0.0);
        power_vec(e0, nullptr);
        power_vec(e1, &e0);

        for (std::size_t i = 0; i < m; ++i) {
          double vx = 0.0, vy = 0.0;
          for (std::size_t p = 0; p < k; ++p) {
            vx += d2[i * k + p] * e0[p];
            vy += d2[i * k + p] * e1[p];
          }
          cx[i] = std::isfinite(vx) ? vx : 0.0;
          cy[i] = std::isfinite(vy) ? vy : 0.0;
        }
      }

      // Guard against degenerate/collinear spectral projection.
      double var_x = 0.0, var_y = 0.0;
      for (std::size_t i = 0; i < m; ++i) {
        var_x += cx[i] * cx[i];
        var_y += cy[i] * cy[i];
      }
      if (var_x < 1e-3 * ideal_len * ideal_len ||
          var_y < 1e-3 * ideal_len * ideal_len) {
        const double inv_m = 1.0 / static_cast<double>(m);
        for (std::size_t i = 0; i < m; ++i) {
          const double ang =
              2.0 * 3.14159265358979323846 * static_cast<double>(i) * inv_m;
          if (var_x < 1e-3 * ideal_len * ideal_len) {
            cx[i] += 0.5 * ideal_len * std::cos(ang);
          }
          if (var_y < 1e-3 * ideal_len * ideal_len) {
            cy[i] += 0.5 * ideal_len * std::sin(ang);
          }
        }
      }

      // Normalize PivotMDS embedding scale before Stress Majorization.
      double edge_len_sum = 0.0;
      std::size_t edge_cnt = 0;
      for (std::size_t i = 0; i < m; ++i) {
        for (std::size_t gv : adj[comp[i]]) {
          const std::size_t j = static_cast<std::size_t>(local_idx[gv]);
          if (i < j) {
            const double d2 = (cx[i] - cx[j]) * (cx[i] - cx[j]) +
                              (cy[i] - cy[j]) * (cy[i] - cy[j]);
            if (std::isfinite(d2) && d2 > 1e-12) {
              edge_len_sum += std::sqrt(d2);
              ++edge_cnt;
            }
          }
        }
      }
      if (edge_cnt > 0 && edge_len_sum > 1e-6) {
        const double avg_e = edge_len_sum / static_cast<double>(edge_cnt);
        const double scale = ideal_len / avg_e;
        if (std::isfinite(scale) && scale > 0.0) {
          for (std::size_t i = 0; i < m; ++i) {
            cx[i] *= scale;
            cy[i] *= scale;
          }
        }
      }

      // Localized Pivot Stress Majorization (O(k * m) per pass).
      const int stress_iters = (m > 1000) ? 8 : 20;
      const double w_edge = 1.0 / std::max(1.0, ideal_len * ideal_len);
      std::vector<double> nx(m), ny(m);
      for (int iter = 0; iter < stress_iters; ++iter) {
        for (std::size_t i = 0; i < m; ++i) {
          double sum_w = 0.0;
          double acc_x = 0.0;
          double acc_y = 0.0;

          for (std::size_t gv : adj[comp[i]]) {
            const std::size_t j = static_cast<std::size_t>(local_idx[gv]);
            const double dx = cx[i] - cx[j];
            const double dy = cy[i] - cy[j];
            const double d2 = dx * dx + dy * dy;
            const double dist = std::isfinite(d2) ? std::sqrt(d2) : 0.0;
            const double ux = (dist > 1e-6) ? (dx / dist)
                                            : ((i < j) ? -1.0 : 1.0);
            const double uy = (dist > 1e-6) ? (dy / dist) : 0.0;
            sum_w += w_edge;
            acc_x += w_edge * (cx[j] + ideal_len * ux);
            acc_y += w_edge * (cy[j] + ideal_len * uy);
          }

          for (std::size_t p = 0; p < k; ++p) {
            const std::size_t pj = pivots[p];
            if (pj == i || piv_dist[p][i] <= 0) {
              continue;
            }
            const double target_d =
                static_cast<double>(piv_dist[p][i]) * ideal_len;
            const double w = 1.0 / std::max(1.0, target_d * target_d);
            const double dx = cx[i] - cx[pj];
            const double dy = cy[i] - cy[pj];
            const double d2 = dx * dx + dy * dy;
            const double dist = std::isfinite(d2) ? std::sqrt(d2) : 0.0;
            const double ux = (dist > 1e-6) ? (dx / dist)
                                            : ((i < pj) ? -1.0 : 1.0);
            const double uy = (dist > 1e-6) ? (dy / dist) : 0.0;
            sum_w += w;
            acc_x += w * (cx[pj] + target_d * ux);
            acc_y += w * (cy[pj] + target_d * uy);
          }

          if (sum_w > 1e-12) {
            const double tx = acc_x / sum_w;
            const double ty = acc_y / sum_w;
            nx[i] = std::isfinite(tx) ? tx : cx[i];
            ny[i] = std::isfinite(ty) ? ty : cy[i];
          } else {
            nx[i] = cx[i];
            ny[i] = cy[i];
          }
        }
        cx.swap(nx);
        cy.swap(ny);
      }

      // Rigid 8-symmetry port-facing alignment on the component embedding.
      {
        double mean_x = 0.0, mean_y = 0.0;
        double orig_mx = 0.0, orig_my = 0.0;
        std::vector<double> ox(m, 0.0), oy(m, 0.0);
        for (std::size_t i = 0; i < m; ++i) {
          mean_x += cx[i];
          mean_y += cy[i];
          const Rect& r = blocks.at(movable_ids[comp[i]]).rect;
          ox[i] = 0.5 * (r.l + r.r);
          oy[i] = 0.5 * (r.t + r.b);
          orig_mx += ox[i];
          orig_my += oy[i];
        }
        mean_x /= static_cast<double>(m);
        mean_y /= static_cast<double>(m);
        orig_mx /= static_cast<double>(m);
        orig_my /= static_cast<double>(m);

        auto apply_sym = [](double dx, double dy, bool flip_x, int rot,
                            double* tx, double* ty) {
          const double fx = flip_x ? -dx : dx;
          const double fy = dy;
          switch (rot) {
            case 0: *tx = fx; *ty = fy; break;
            case 1: *tx = -fy; *ty = fx; break;
            case 2: *tx = -fx; *ty = -fy; break;
            default: *tx = fy; *ty = -fx; break;
          }
        };

        std::vector<double> tx(m), ty(m);
        bool best_flip = false;
        int best_rot = 0;
        double best_score = -1e30;
        const double mm_norm =
            std::max(1.0, ideal_len * ideal_len * static_cast<double>(m));

        for (int f = 0; f < 2; ++f) {
          const bool flip_x = (f == 1);
          for (int rot = 0; rot < 4; ++rot) {
            double mm_corr = 0.0;
            for (std::size_t i = 0; i < m; ++i) {
              apply_sym(cx[i] - mean_x, cy[i] - mean_y, flip_x, rot, &tx[i],
                        &ty[i]);
              mm_corr += tx[i] * (ox[i] - orig_mx) + ty[i] * (oy[i] - orig_my);
            }
            double port_score = 0.0;
            for (std::size_t i = 0; i < m; ++i) {
              for (const PinEdge& pe : pin_edges[comp[i]]) {
                const int lj = local_idx[pe.nbr];
                if (lj < 0) {
                  continue;
                }
                const double vx = tx[static_cast<std::size_t>(lj)] - tx[i];
                const double vy = ty[static_cast<std::size_t>(lj)] - ty[i];
                const double len = std::sqrt(vx * vx + vy * vy);
                if (len > 1e-6 && std::isfinite(len)) {
                  const double proj = (pe.dx * vx + pe.dy * vy) / len;
                  if (std::abs(proj) >= 0.25) {
                    port_score += proj;
                  }
                }
              }
            }
            const double total_score = port_score + 0.05 * (mm_corr / mm_norm);
            if (total_score > best_score) {
              best_score = total_score;
              best_flip = flip_x;
              best_rot = rot;
            }
          }
        }

        for (std::size_t i = 0; i < m; ++i) {
          double rx = 0.0, ry = 0.0;
          apply_sym(cx[i] - mean_x, cy[i] - mean_y, best_flip, best_rot, &rx,
                    &ry);
          cx[i] = mean_x + rx;
          cy[i] = mean_y + ry;
        }
      }

      for (std::size_t i = 0; i < m; ++i) {
        pos_x[comp[i]] = cx[i];
        pos_y[comp[i]] = cy[i];
      }
    }

    for (std::size_t g_idx : comp) {
      local_idx[g_idx] = -1;
    }
    components.push_back(std::move(comp));
  }

  // 3. Electrical-Only DC Potential Y-Axis Soft Anchoring (Spec Section 4.3).
  // Strictly skips kMechanical / kThermal / kTwoPhase / kNone.
  std::vector<bool> is_elec_node(n, false);
  bool has_any_elec = false;
  for (std::size_t i = 0; i < n; ++i) {
    const BlockLayoutHint h = get_hint(movable_ids[i]);
    if (SupportsElectricalPotentialAnchoring(h.physical_domain) &&
        !IsNonElectricalPhysicalDomain(h.secondary_physical_domain)) {
      is_elec_node[i] = true;
      has_any_elec = true;
    }
  }
  for (const auto& kv : conns) {
    const auto ehit = edge_hints.find(kv.first);
    if (ehit == edge_hints.end()) {
      continue;
    }
    if (SupportsElectricalPotentialAnchoring(ehit->second.physical_domain)) {
      const auto ia = id_to_idx.find(kv.second.src);
      const auto ib = id_to_idx.find(kv.second.dst);
      if (ia != id_to_idx.end()) {
        const BlockLayoutHint hs = get_hint(kv.second.src);
        if (!IsNonElectricalPhysicalDomain(hs.physical_domain) &&
            !IsNonElectricalPhysicalDomain(hs.secondary_physical_domain)) {
          is_elec_node[ia->second] = true;
          has_any_elec = true;
        }
      }
      if (ib != id_to_idx.end()) {
        const BlockLayoutHint hd = get_hint(kv.second.dst);
        if (!IsNonElectricalPhysicalDomain(hd.physical_domain) &&
            !IsNonElectricalPhysicalDomain(hd.secondary_physical_domain)) {
          is_elec_node[ib->second] = true;
          has_any_elec = true;
        }
      }
    }
  }

  if (has_any_elec) {
    struct CondEdge {
      std::size_t to = 0;
      double g = 0.0;
    };
    std::vector<std::vector<CondEdge>> cond_adj(n);
    std::vector<double> anchor_g(n, 1e-3);  // Strict SPD regularization.
    std::vector<double> anchor_gv(n, 1e-3 * 0.5);

    auto add_cond = [&](std::size_t u, std::size_t v, double g) {
      if (u == v || !is_elec_node[u] || !is_elec_node[v]) {
        return;
      }
      cond_adj[u].push_back({v, g});
      cond_adj[v].push_back({u, g});
    };

    // Normal electrical edges: unit conductance.
    for (const auto& kv : conns) {
      if (rail_conn_ids.count(kv.first)) {
        continue;
      }
      const auto ia = id_to_idx.find(kv.second.src);
      const auto ib = id_to_idx.find(kv.second.dst);
      if (ia != id_to_idx.end() && ib != id_to_idx.end()) {
        add_cond(ia->second, ib->second, 1.0);
      }
    }

    // Cross-island virtual coupling bridges across kIsolationBarrier nodes.
    std::vector<std::size_t> barrier_nodes;
    for (std::size_t i = 0; i < n; ++i) {
      if (!is_elec_node[i]) {
        continue;
      }
      const BlockLayoutHint h = get_hint(movable_ids[i]);
      if (h.electrical_role == ElectricalRole::kIsolationBarrier) {
        barrier_nodes.push_back(i);
        for (std::size_t a = 0; a < adj[i].size(); ++a) {
          for (std::size_t b = a + 1; b < adj[i].size(); ++b) {
            add_cond(adj[i][a], adj[i][b], 1e-3);
          }
        }
      }
      if (h.electrical_role == ElectricalRole::kPowerRail ||
          h.electrical_role == ElectricalRole::kSource) {
        anchor_g[i] += 2.0;
        anchor_gv[i] += 2.0 * 1.0;
      } else if (h.electrical_role == ElectricalRole::kGroundRef) {
        anchor_g[i] += 2.0;
        anchor_gv[i] += 2.0 * 0.0;
      }
    }
    for (std::size_t bi = 1; bi < barrier_nodes.size(); ++bi) {
      add_cond(barrier_nodes[0], barrier_nodes[bi], 1e-3);
    }

    // Power / Ground rail boundary anchors.
    for (const EquipotentialNet& net : nets) {
      if (!net.is_rail || !SupportsElectricalPotentialAnchoring(net.domain)) {
        continue;
      }
      if (!net.is_power_rail && !net.is_ground_rail) {
        continue;
      }
      const double target_v = net.is_power_rail ? 1.0 : 0.0;
      for (const TerminalRef& tr : net.terminals) {
        const auto it = id_to_idx.find(tr.block_id);
        if (it != id_to_idx.end() && is_elec_node[it->second]) {
          anchor_g[it->second] += 2.0;
          anchor_gv[it->second] += 2.0 * target_v;
        }
      }
    }

    // Gauss-Seidel SPD solve (30 iterations -> O(V + E), guaranteed finite).
    std::vector<double> potential(n, 0.5);
    for (int iter = 0; iter < 30; ++iter) {
      for (std::size_t i = 0; i < n; ++i) {
        if (!is_elec_node[i]) {
          continue;
        }
        double num = anchor_gv[i];
        double den = anchor_g[i];
        for (const CondEdge& ce : cond_adj[i]) {
          num += ce.g * potential[ce.to];
          den += ce.g;
        }
        const double v = (den > 1e-12) ? (num / den) : 0.5;
        potential[i] = std::isfinite(v) ? std::clamp(v, 0.0, 1.0) : 0.5;
      }
    }

    // Apply ONLY as a gentle Y-axis soft bias per component (never X!).
    for (const auto& comp : components) {
      double min_v = 1.0, max_v = 0.0;
      double min_y = std::numeric_limits<double>::max();
      double max_y = std::numeric_limits<double>::lowest();
      std::size_t elec_cnt = 0;
      for (std::size_t u : comp) {
        min_y = std::min(min_y, pos_y[u]);
        max_y = std::max(max_y, pos_y[u]);
        if (is_elec_node[u]) {
          min_v = std::min(min_v, potential[u]);
          max_v = std::max(max_v, potential[u]);
          ++elec_cnt;
        }
      }
      if (elec_cnt == 0 || (max_v - min_v) <= 1e-3) {
        continue;
      }
      const double y_span = std::max(
          max_y - min_y,
          ideal_len * static_cast<double>(
                          std::max<std::size_t>(2, comp.size() / 2)));
      const double y_mid = 0.5 * (min_y + max_y);
      const double v_mid = 0.5 * (min_v + max_v);
      double corr_y = 0.0;
      for (std::size_t u : comp) {
        if (is_elec_node[u]) {
          corr_y += (pos_y[u] - y_mid) * (potential[u] - v_mid);
        }
      }
      if (corr_y > 1e-6) {
        for (std::size_t u : comp) {
          pos_y[u] = 2.0 * y_mid - pos_y[u];
        }
      }
      const double y_top = y_mid - 0.5 * y_span;
      const double y_bot = y_mid + 0.5 * y_span;
      for (std::size_t u : comp) {
        if (!is_elec_node[u]) {
          continue;
        }
        const double v_norm =
            std::clamp((potential[u] - min_v) / (max_v - min_v), 0.0, 1.0);
        const double y_target = y_bot - v_norm * (y_bot - y_top);
        pos_y[u] = 0.65 * pos_y[u] + 0.35 * y_target;
      }
    }
  }

  // 4. Pack disconnected components cleanly into 2D shelves, then run fast 2D
  // VPSC overlap removal.
  struct CompBox {
    std::size_t idx = 0;
    double l = 0.0;
    double t = 0.0;
    double w = 0.0;
    double h = 0.0;
    int rail_band = 0;  // -1 = top electrical power rail, 0 = main, +1 = bottom gnd.
  };
  std::vector<CompBox> cboxes(components.size());
  std::vector<std::size_t> top_rail_comps;
  std::vector<std::size_t> main_comps;
  std::vector<std::size_t> bot_rail_comps;
  double total_area = 0.0;
  for (std::size_t ci = 0; ci < components.size(); ++ci) {
    double cl = std::numeric_limits<double>::max();
    double ct = std::numeric_limits<double>::max();
    double cr = std::numeric_limits<double>::lowest();
    double cb = std::numeric_limits<double>::lowest();
    for (std::size_t u : components[ci]) {
      const Rect& r = blocks.at(movable_ids[u]).rect;
      const double raw_w = r.r - r.l;
      const double raw_ht = r.b - r.t;
      const double w = std::max(1.0, std::isfinite(raw_w) ? raw_w : 1.0);
      const double ht = std::max(1.0, std::isfinite(raw_ht) ? raw_ht : 1.0);
      cl = std::min(cl, pos_x[u] - 0.5 * w);
      cr = std::max(cr, pos_x[u] + 0.5 * w);
      ct = std::min(ct, pos_y[u] - 0.5 * ht);
      cb = std::max(cb, pos_y[u] + 0.5 * ht);
    }
    const double cw = std::max(1.0, cr - cl);
    const double ch = std::max(1.0, cb - ct);
    int band = 0;
    if (components[ci].size() == 1) {
      const std::size_t u = components[ci][0];
      if (is_elec_node[u]) {
        const ElectricalRole role = get_hint(movable_ids[u]).electrical_role;
        if (role == ElectricalRole::kPowerRail) {
          band = -1;
        } else if (role == ElectricalRole::kGroundRef) {
          band = 1;
        }
      }
    }
    cboxes[ci] = {ci, cl, ct, cw, ch, band};
    if (band < 0) {
      top_rail_comps.push_back(ci);
    } else if (band > 0) {
      bot_rail_comps.push_back(ci);
    } else {
      main_comps.push_back(ci);
      total_area += (cw + cfg.component_gap) * (ch + cfg.component_gap);
    }
  }
  if (main_comps.empty() && (!top_rail_comps.empty() || !bot_rail_comps.empty())) {
    total_area = std::max(1.0, total_area);
  }

  const double comp_gap = std::max(cfg.component_gap, 48.0);
  const double target_ratio = (cfg.target_component_aspect_ratio > 0.0)
                                  ? cfg.target_component_aspect_ratio
                                  : 1.6;
  const double shelf_max_w =
      std::max(400.0, std::sqrt(std::max(1.0, total_area) * target_ratio));

  double shelf_x = 0.0;
  double shelf_y = 0.0;
  double row_max_h = 0.0;
  double main_max_w = 0.0;
  std::vector<std::pair<Id, Rect>> placed;
  placed.reserve(n);

  auto place_comp_at = [&](const CompBox& cb, double dst_x, double dst_y) {
    const double off_x = dst_x - cb.l;
    const double off_y = dst_y - cb.t;
    for (std::size_t u : components[cb.idx]) {
      const Id bid = movable_ids[u];
      const Rect& orig = blocks.at(bid).rect;
      const double raw_w = orig.r - orig.l;
      const double raw_ht = orig.b - orig.t;
      const double w = std::max(1.0, std::isfinite(raw_w) ? raw_w : 1.0);
      const double ht = std::max(1.0, std::isfinite(raw_ht) ? raw_ht : 1.0);
      const double nl = pos_x[u] + off_x - 0.5 * w;
      const double nt = pos_y[u] + off_y - 0.5 * ht;
      if (std::isfinite(nl) && std::isfinite(nt)) {
        placed.emplace_back(bid, Rect{nl, nt, nl + w, nt + ht});
      } else {
        placed.emplace_back(bid, Rect{0.0, 0.0, w, ht});
      }
    }
  };

  for (std::size_t ci : main_comps) {
    const CompBox& cb = cboxes[ci];
    if (shelf_x > 0.0 && shelf_x + cb.w > shelf_max_w) {
      shelf_x = 0.0;
      shelf_y += row_max_h + comp_gap;
      row_max_h = 0.0;
    }
    place_comp_at(cb, shelf_x, shelf_y);
    shelf_x += cb.w + comp_gap;
    main_max_w = std::max(main_max_w, shelf_x - comp_gap);
    row_max_h = std::max(row_max_h, cb.h);
  }
  const double main_bottom = (main_comps.empty()) ? 0.0 : (shelf_y + row_max_h);

  if (!top_rail_comps.empty()) {
    double row_w = 0.0;
    double top_h = 0.0;
    for (std::size_t i = 0; i < top_rail_comps.size(); ++i) {
      row_w += cboxes[top_rail_comps[i]].w + (i > 0 ? comp_gap : 0.0);
      top_h = std::max(top_h, cboxes[top_rail_comps[i]].h);
    }
    double rx = std::max(0.0, 0.5 * (main_max_w - row_w));
    const double ry = -(top_h + comp_gap);
    for (std::size_t ci : top_rail_comps) {
      place_comp_at(cboxes[ci], rx, ry);
      rx += cboxes[ci].w + comp_gap;
    }
  }
  if (!bot_rail_comps.empty()) {
    double row_w = 0.0;
    for (std::size_t i = 0; i < bot_rail_comps.size(); ++i) {
      row_w += cboxes[bot_rail_comps[i]].w + (i > 0 ? comp_gap : 0.0);
    }
    double rx = std::max(0.0, 0.5 * (main_max_w - row_w));
    const double ry = main_bottom + comp_gap;
    for (std::size_t ci : bot_rail_comps) {
      place_comp_at(cboxes[ci], rx, ry);
      rx += cboxes[ci].w + comp_gap;
    }
  }

  RemoveOverlapsVpsc2D(&placed, hints, cfg);

  // Re-center movable centroid to original bbox center.
  Rect new_bbox{};
  bool has_new_bbox = false;
  for (const auto& kv : placed) {
    if (!has_new_bbox) {
      new_bbox = kv.second;
      has_new_bbox = true;
    } else {
      new_bbox.l = std::min(new_bbox.l, kv.second.l);
      new_bbox.t = std::min(new_bbox.t, kv.second.t);
      new_bbox.r = std::max(new_bbox.r, kv.second.r);
      new_bbox.b = std::max(new_bbox.b, kv.second.b);
    }
  }
  if (has_orig_bbox && has_new_bbox) {
    const double dx = SnapVal(
        0.5 * (orig_bbox.l + orig_bbox.r) - 0.5 * (new_bbox.l + new_bbox.r),
        cfg.grid_snap);
    const double dy = SnapVal(
        0.5 * (orig_bbox.t + orig_bbox.b) - 0.5 * (new_bbox.t + new_bbox.b),
        cfg.grid_snap);
    if (std::isfinite(dx) && std::isfinite(dy)) {
      for (auto& kv : placed) {
        kv.second.l += dx;
        kv.second.r += dx;
        kv.second.t += dy;
        kv.second.b += dy;
      }
    }
  }

  if (!locked_rects.empty()) {
    (void)ResolvePartialLayoutAgainstFixedObstacles(&placed, nullptr,
                                                    locked_rects, cfg);
  }
  *placed_blocks_out = std::move(placed);
}

// Protected 8-state discrete orientation coordinate descent (Phase E1).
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
    if (!h.locked && !h.orientation_locked && h.is_physical &&
        h.allowed_orientations_mask != 0) {
      eligible.push_back(bid);
    }
  }
  if (eligible.empty()) {
    return;
  }

  // Save original pins, rects, and pose states.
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
        bid, OrigPose{h.is_flipped, ((h.quarter_turns % 4) + 4) % 4, blk.pins,
                      final_rects->at(bid)});
  }

  // Build incident connection list per block.
  std::unordered_map<Id, std::vector<const Conn*>> inc_conns;
  for (const auto& kv : conns) {
    const Conn& c = kv.second;
    if (c.src == c.dst) {
      continue;
    }
    if (orig_poses.count(c.src)) {
      inc_conns[c.src].push_back(&c);
    }
    if (orig_poses.count(c.dst)) {
      inc_conns[c.dst].push_back(&c);
    }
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
        if (!self_pin || !other_pin) {
          continue;
        }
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
        if ((h.allowed_orientations_mask & static_cast<std::uint8_t>(1u << s)) ==
            0) {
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
        const double cost = evaluate_cost(bid, cand_pins, cand_rect,
                                          cand_flipped, cand_qt, op);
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
    RemoveOverlapsVpsc2D(placed_blocks, hints, cfg);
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
      result->block_updated_pins.emplace_back(bid, working_blocks->at(bid).pins);
    }
  }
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

std::vector<EquipotentialNet> BuildEquipotentialNets(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const LayoutConfig& cfg) {
  std::vector<Id> sorted_conn_ids;
  sorted_conn_ids.reserve(conns.size());
  for (const auto& kv : conns) {
    sorted_conn_ids.push_back(kv.first);
  }
  std::sort(sorted_conn_ids.begin(), sorted_conn_ids.end());

  std::vector<Id> phys_conns;
  std::vector<TerminalRef> all_terms;
  for (Id cid : sorted_conn_ids) {
    const auto ehit = edge_hints.find(cid);
    if (ehit == edge_hints.end() || !ehit->second.is_physical) {
      continue;
    }
    const Conn& c = conns.at(cid);
    const auto sit = blocks.find(c.src);
    const auto dit = blocks.find(c.dst);
    if (sit == blocks.end() || dit == blocks.end()) {
      continue;
    }
    if (!FindPinPtr(sit->second, c.sp) || !FindPinPtr(dit->second, c.dp)) {
      continue;
    }
    phys_conns.push_back(cid);
    all_terms.push_back({c.src, c.sp});
    all_terms.push_back({c.dst, c.dp});
  }
  if (phys_conns.empty()) {
    return {};
  }

  std::sort(all_terms.begin(), all_terms.end());
  all_terms.erase(std::unique(all_terms.begin(), all_terms.end()),
                  all_terms.end());

  auto term_index = [&](const TerminalRef& tr) -> std::size_t {
    const auto it = std::lower_bound(all_terms.begin(), all_terms.end(), tr);
    return static_cast<std::size_t>(it - all_terms.begin());
  };

  DisjointSet dsu(all_terms.size());
  for (Id cid : phys_conns) {
    const Conn& c = conns.at(cid);
    dsu.Unite(term_index({c.src, c.sp}), term_index({c.dst, c.dp}));
  }

  std::unordered_map<std::size_t, EquipotentialNet> net_by_root;
  for (std::size_t i = 0; i < all_terms.size(); ++i) {
    const std::size_t root = dsu.Find(i);
    net_by_root[root].terminals.push_back(all_terms[i]);
  }
  for (Id cid : phys_conns) {
    const Conn& c = conns.at(cid);
    const std::size_t root = dsu.Find(term_index({c.src, c.sp}));
    net_by_root[root].conn_ids.push_back(cid);
  }

  std::vector<EquipotentialNet> nets;
  nets.reserve(net_by_root.size());
  for (auto& kv : net_by_root) {
    EquipotentialNet& net = kv.second;
    std::sort(net.terminals.begin(), net.terminals.end());
    std::sort(net.conn_ids.begin(), net.conn_ids.end());

    LayoutPhysicalDomain edge_non_elec = LayoutPhysicalDomain::kNone;
    bool has_edge_elec = false;
    for (Id cid : net.conn_ids) {
      const auto ehit = edge_hints.find(cid);
      if (ehit == edge_hints.end()) {
        continue;
      }
      const LayoutPhysicalDomain d = ehit->second.physical_domain;
      if (IsNonElectricalPhysicalDomain(d) &&
          edge_non_elec == LayoutPhysicalDomain::kNone) {
        edge_non_elec = d;
      } else if (d == LayoutPhysicalDomain::kElectrical) {
        has_edge_elec = true;
      }
    }

    LayoutPhysicalDomain blk_non_elec = LayoutPhysicalDomain::kNone;
    bool has_blk_elec = false;
    for (const TerminalRef& tr : net.terminals) {
      const auto bhit = hints.find(tr.block_id);
      if (bhit == hints.end()) {
        continue;
      }
      const LayoutPhysicalDomain d1 = bhit->second.physical_domain;
      const LayoutPhysicalDomain d2 = bhit->second.secondary_physical_domain;
      if (IsNonElectricalPhysicalDomain(d1) &&
          blk_non_elec == LayoutPhysicalDomain::kNone) {
        blk_non_elec = d1;
      } else if (IsNonElectricalPhysicalDomain(d2) &&
                 blk_non_elec == LayoutPhysicalDomain::kNone) {
        blk_non_elec = d2;
      }
      if (d1 == LayoutPhysicalDomain::kElectrical &&
          !IsNonElectricalPhysicalDomain(d2)) {
        has_blk_elec = true;
      }
    }

    if (edge_non_elec != LayoutPhysicalDomain::kNone) {
      net.domain = edge_non_elec;
    } else if (blk_non_elec != LayoutPhysicalDomain::kNone) {
      net.domain = blk_non_elec;
    } else if (has_edge_elec || has_blk_elec) {
      net.domain = LayoutPhysicalDomain::kElectrical;
    }

    if (SupportsElectricalPotentialAnchoring(net.domain)) {
      for (const TerminalRef& tr : net.terminals) {
        const auto bhit = hints.find(tr.block_id);
        if (bhit == hints.end()) {
          continue;
        }
        if (bhit->second.electrical_role == ElectricalRole::kGroundRef) {
          net.is_rail = true;
          net.is_ground_rail = true;
        } else if (bhit->second.electrical_role == ElectricalRole::kPowerRail) {
          net.is_rail = true;
          net.is_power_rail = true;
        }
      }
      const std::size_t rail_thresh =
          std::max<std::size_t>(2, cfg.rail_fanout_threshold);
      if (net.terminals.size() >= rail_thresh) {
        net.is_rail = true;
      }
    }

    nets.push_back(std::move(net));
  }

  std::sort(nets.begin(), nets.end(),
            [](const EquipotentialNet& a, const EquipotentialNet& b) {
              if (!a.terminals.empty() && !b.terminals.empty() &&
                  !(a.terminals.front() == b.terminals.front())) {
                return a.terminals.front() < b.terminals.front();
              }
              if (!a.conn_ids.empty() && !b.conn_ids.empty()) {
                return a.conn_ids.front() < b.conn_ids.front();
              }
              return a.terminals.size() < b.terminals.size();
            });
  for (std::size_t i = 0; i < nets.size(); ++i) {
    nets[i].net_id = static_cast<Id>(i + 1);
  }
  return nets;
}

SteinerTreeResult BuildHvwRsmtWithStaggeredT(
    const std::vector<Point>& terminals, double grid_snap) {
  SteinerTreeResult result;
  std::vector<Point> pts;
  pts.reserve(terminals.size());
  for (const Point& p : terminals) {
    if (!FinitePt(p)) {
      continue;
    }
    const Point qp = QuantizePoint(p);
    bool dup = false;
    for (const Point& q : pts) {
      if (SamePoint(qp, q)) {
        dup = true;
        break;
      }
    }
    if (!dup) {
      pts.push_back(qp);
    }
  }
  if (pts.size() <= 1 || pts.size() > kMaxSteinerTerminals) {
    return result;
  }

  std::vector<RawSegment> raw_segs;
  if (pts.size() == 2) {
    EmitLSegments(pts[0], pts[1], 0, &raw_segs);
  } else {
    const std::size_t n = pts.size();
    std::vector<bool> in_mst(n, false);
    std::vector<double> min_dist(n, std::numeric_limits<double>::infinity());
    std::vector<std::size_t> mst_parent(n, n);
    min_dist[0] = 0.0;

    std::vector<std::vector<std::size_t>> tree_adj(n);
    for (std::size_t iter = 0; iter < n; ++iter) {
      std::size_t u = n;
      double best = std::numeric_limits<double>::infinity();
      for (std::size_t i = 0; i < n; ++i) {
        if (!in_mst[i] && min_dist[i] < best) {
          best = min_dist[i];
          u = i;
        }
      }
      if (u == n) {
        break;
      }
      in_mst[u] = true;
      if (mst_parent[u] < n) {
        tree_adj[mst_parent[u]].push_back(u);
        tree_adj[u].push_back(mst_parent[u]);
      }
      for (std::size_t v = 0; v < n; ++v) {
        if (in_mst[v]) {
          continue;
        }
        const double d =
            std::abs(pts[u].x - pts[v].x) + std::abs(pts[u].y - pts[v].y);
        if (d + 1e-9 < min_dist[v]) {
          min_dist[v] = d;
          mst_parent[v] = u;
        }
      }
    }

    std::size_t root = 0;
    for (std::size_t i = 1; i < n; ++i) {
      if (tree_adj[i].size() > tree_adj[root].size()) {
        root = i;
      }
    }

    std::vector<std::size_t> parent(n, n);
    std::vector<std::vector<std::size_t>> children(n);
    std::vector<std::size_t> bfs_order;
    bfs_order.reserve(n);
    {
      std::vector<bool> vis(n, false);
      std::queue<std::size_t> q;
      q.push(root);
      vis[root] = true;
      while (!q.empty()) {
        const std::size_t u = q.front();
        q.pop();
        bfs_order.push_back(u);
        for (std::size_t v : tree_adj[u]) {
          if (!vis[v]) {
            vis[v] = true;
            parent[v] = u;
            children[u].push_back(v);
            q.push(v);
          }
        }
      }
    }

    std::vector<std::array<double, 2>> dp(n, {0.0, 0.0});
    std::vector<std::array<std::vector<int>, 2>> best_child_shapes(n);

    for (std::size_t idx = bfs_order.size(); idx > 0; --idx) {
      const std::size_t u = bfs_order[idx - 1];
      const std::size_t d = children[u].size();
      const int num_parent_states = (u == root) ? 1 : 2;

      for (int ps = 0; ps < num_parent_states; ++ps) {
        std::vector<RawSegment> parent_seg;
        if (u != root) {
          EmitLSegments(pts[parent[u]], pts[u], ps, &parent_seg);
        }

        if (d == 0) {
          dp[u][ps] = 0.0;
          best_child_shapes[u][ps].clear();
          continue;
        }

        auto eval_combo = [&](const std::vector<int>& cs) -> double {
          double sum = 0.0;
          std::vector<RawSegment> inc = parent_seg;
          inc.reserve(parent_seg.size() + 2 * d);
          for (std::size_t ci = 0; ci < d; ++ci) {
            const std::size_t ch = children[u][ci];
            sum += dp[ch][cs[ci]];
            EmitLSegments(pts[u], pts[ch], cs[ci], &inc);
          }
          return sum + ComputeSharedOverlapAtNode(pts[u], inc);
        };

        std::vector<int> best_cs(d, 0);
        double best_score = -1.0;

        if (d <= 10) {
          const std::size_t total_masks = std::size_t{1} << d;
          std::vector<int> cur_cs(d, 0);
          for (std::size_t mask = 0; mask < total_masks; ++mask) {
            for (std::size_t ci = 0; ci < d; ++ci) {
              cur_cs[ci] = ((mask >> ci) & 1U) ? 1 : 0;
            }
            const double sc = eval_combo(cur_cs);
            if (sc > best_score + 1e-9) {
              best_score = sc;
              best_cs = cur_cs;
            }
          }
        } else {
          std::vector<int> cur_cs(d, 0);
          for (std::size_t ci = 0; ci < d; ++ci) {
            const std::size_t ch = children[u][ci];
            cur_cs[ci] = (dp[ch][1] > dp[ch][0]) ? 1 : 0;
          }
          best_score = eval_combo(cur_cs);
          bool improved = true;
          for (int pass = 0; pass < 4 && improved; ++pass) {
            improved = false;
            for (std::size_t ci = 0; ci < d; ++ci) {
              cur_cs[ci] = 1 - cur_cs[ci];
              const double sc = eval_combo(cur_cs);
              if (sc > best_score + 1e-9) {
                best_score = sc;
                improved = true;
              } else {
                cur_cs[ci] = 1 - cur_cs[ci];
              }
            }
          }
          best_cs = std::move(cur_cs);
        }

        dp[u][ps] = best_score;
        best_child_shapes[u][ps] = std::move(best_cs);
      }
    }

    std::vector<int> incoming_shape(n, 0);
    for (std::size_t u : bfs_order) {
      const int ps = (u == root) ? 0 : incoming_shape[u];
      const std::vector<int>& cs = best_child_shapes[u][ps];
      for (std::size_t ci = 0; ci < children[u].size(); ++ci) {
        const std::size_t ch = children[u][ci];
        const int shape = (ci < cs.size()) ? cs[ci] : 0;
        incoming_shape[ch] = shape;
        EmitLSegments(pts[u], pts[ch], shape, &raw_segs);
      }
    }
  }

  PlanarOrthoGraph graph = PlanarizeSegments(raw_segs, pts);
  const double step = (grid_snap > 0.0) ? grid_snap : 5.0;
  std::set<PointKey> skipped_crosses;

  for (int iter = 0; iter < 64; ++iter) {
    bool made_progress = false;
    bool found_candidate = false;
    for (std::size_t v = 0; v < graph.vertices.size(); ++v) {
      if (graph.adj[v].size() < 4) {
        continue;
      }
      const Point& c = graph.vertices[v];
      if (skipped_crosses.count(MakePointKey(c))) {
        continue;
      }
      std::size_t w_idx = graph.vertices.size();
      std::size_t e_idx = graph.vertices.size();
      std::size_t n_idx = graph.vertices.size();
      std::size_t s_idx = graph.vertices.size();
      for (std::size_t nbr : graph.adj[v]) {
        const unsigned dir = OrthoDir(c, graph.vertices[nbr]);
        if (dir == kLeft) {
          w_idx = nbr;
        } else if (dir == kRight) {
          e_idx = nbr;
        } else if (dir == kUp) {
          n_idx = nbr;
        } else if (dir == kDown) {
          s_idx = nbr;
        }
      }
      if (w_idx >= graph.vertices.size() || e_idx >= graph.vertices.size() ||
          n_idx >= graph.vertices.size() || s_idx >= graph.vertices.size()) {
        continue;
      }
      found_candidate = true;
      std::vector<RawSegment> next_segs;
      if (TrySplitCrossJunction(graph, v, w_idx, e_idx, n_idx, s_idx, step,
                                &next_segs)) {
        graph = PlanarizeSegments(next_segs, pts);
        ++result.staggered_junction_count;
        made_progress = true;
        break;
      }
      skipped_crosses.insert(MakePointKey(c));
    }
    if (!found_candidate && !made_progress) {
      break;
    }
  }

  result.segments.reserve(graph.edges.size());
  for (const auto& e : graph.edges) {
    result.segments.push_back(
        {graph.vertices[e.first], graph.vertices[e.second]});
  }
  for (std::size_t v = 0; v < graph.vertices.size(); ++v) {
    if (graph.adj[v].size() == 3) {
      result.steiner_points.push_back(graph.vertices[v]);
    }
  }
  return result;
}

LayoutResult ComputeElectricalLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::unordered_map<Id, Id>& /*area_parent_map*/) {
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
    const bool used_track_a = TryPlaceLadderTrackA(
        movable_ids, blocks, hints, nets, cfg, locked_rects, orig_bbox,
        has_orig_bbox, &placed_blocks);
    if (!used_track_a) {
      PlaceSparsePivotStressTrackB(
          movable_ids, blocks, conns, hints, edge_hints, nets, cfg,
          locked_rects, orig_bbox, has_orig_bbox, &placed_blocks);
    }
    for (const auto& kv : placed_blocks) {
      final_rects[kv.first] = kv.second;
    }
  }

  if (!used_track_c && cfg.auto_rotate_physical_components &&
      !movable_ids.empty()) {
    working_blocks_storage = blocks;
    OptimizePhysicalOrientations(movable_ids, conns, hints, cfg, locked_rects,
                                 &working_blocks_storage, &final_rects,
                                 &placed_blocks, &result);
    routing_blocks = &working_blocks_storage;
  }

  std::vector<Id> all_conn_ids;
  all_conn_ids.reserve(conns.size());
  for (const auto& kv : conns) {
    all_conn_ids.push_back(kv.first);
  }
  std::sort(all_conn_ids.begin(), all_conn_ids.end());

  std::unordered_set<Id> fallback_set;
  RouteElectricalNetsAndValidate(*routing_blocks, conns, final_rects, hints,
                                 edge_hints, all_conn_ids, cfg, &nets,
                                 &result.layered_routes, &fallback_set);

  std::sort(placed_blocks.begin(), placed_blocks.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
  result.block_rects = std::move(placed_blocks);

  std::sort(result.layered_routes.begin(), result.layered_routes.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result.fallback_route_conns.assign(fallback_set.begin(), fallback_set.end());
  std::sort(result.fallback_route_conns.begin(),
            result.fallback_route_conns.end());
  result.layer_count = 1;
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

  const double r_phys = static_cast<double>(phys_edges) /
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

void RemoveOverlapsVpsc2D(std::vector<std::pair<Id, Rect>>* placed_blocks,
                          const std::unordered_map<Id, BlockLayoutHint>& hints,
                          const LayoutConfig& cfg,
                          bool preserve_unmoved_axes) {
  localroute::RemoveOverlapsVpsc2D(placed_blocks, hints, cfg,
                                   preserve_unmoved_axes);
}

void PlaceSparsePivotStressTrackB(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<EquipotentialNet>& nets, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects, Rect orig_bbox, bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out) {
  localroute::PlaceSparsePivotStressTrackB(
      movable_ids, blocks, conns, hints, edge_hints, nets, cfg, locked_rects,
      orig_bbox, has_orig_bbox, placed_blocks_out);
}

}  // namespace electrical_detail

}  // namespace localroute
