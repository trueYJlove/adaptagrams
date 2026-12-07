#include "electrical_layout_internal.h"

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
                if (OrderedDoubleLess(a.fixed, b.fixed)) return true;
                if (OrderedDoubleLess(b.fixed, a.fixed)) return false;
                if (OrderedDoubleLess(a.lo, b.lo)) return true;
                if (OrderedDoubleLess(b.lo, a.lo)) return false;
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
                  if (OrderedDoubleLess(a.lo, b.lo)) return true;
                  if (OrderedDoubleLess(b.lo, a.lo)) return false;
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
    if (OrderedDoubleLess(a.y, b.y)) return true;
    if (OrderedDoubleLess(b.y, a.y)) return false;
    return OrderedDoubleLess(a.x, b.x);
  });
  std::sort(req_xy.begin(), req_xy.end(), [](const Point& a, const Point& b) {
    if (OrderedDoubleLess(a.x, b.x)) return true;
    if (OrderedDoubleLess(b.x, a.x)) return false;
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

  auto try_arm_split = [&](bool horiz_trunk, std::size_t arm_nbr,
                           double sign_arm, std::size_t branch_nbr,
                           double sign_br) -> bool {
    const Point p_arm = graph.vertices[arm_nbr];
    const Point p_br = graph.vertices[branch_nbr];
    const double arm_len =
        horiz_trunk ? std::abs(p_arm.x - p.x) : std::abs(p_arm.y - p.y);
    const double branch_len =
        horiz_trunk ? std::abs(p_br.y - p.y) : std::abs(p_br.x - p.x);
    if (arm_len <= 2.0 * kMinStaggerSeg ||
        branch_len <= 2.0 * kMinStaggerSeg) {
      return false;
    }
    const double delta = std::min(step, 0.5 * arm_len);
    const double jog = std::min(step, 0.5 * branch_len);
    if (delta < kMinStaggerSeg || jog < kMinStaggerSeg) {
      return false;
    }
    Point p_shifted{}, corner{}, rejoin{};
    if (horiz_trunk) {
      p_shifted = QuantizePoint({p.x + sign_arm * delta, p.y});
      const double y_jog = QuantizeCoord(p.y + sign_br * jog);
      corner = {p_shifted.x, y_jog};
      rejoin = {p.x, y_jog};
      if (std::abs(p_shifted.x - p.x) < kMinStaggerSeg ||
          std::abs(p_arm.x - p_shifted.x) < kMinStaggerSeg ||
          std::abs(y_jog - p.y) < kMinStaggerSeg ||
          std::abs(p_br.y - y_jog) < kMinStaggerSeg) {
        return false;
      }
    } else {
      p_shifted = QuantizePoint({p.x, p.y + sign_arm * delta});
      const double x_jog = QuantizeCoord(p.x + sign_br * jog);
      corner = {x_jog, p_shifted.y};
      rejoin = {x_jog, p.y};
      if (std::abs(p_shifted.y - p.y) < kMinStaggerSeg ||
          std::abs(p_arm.y - p_shifted.y) < kMinStaggerSeg ||
          std::abs(x_jog - p.x) < kMinStaggerSeg ||
          std::abs(p_br.x - x_jog) < kMinStaggerSeg) {
        return false;
      }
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
      if (try_arm_split(true, ha.first, ha.second, vb.first, vb.second)) {
        return true;
      }
    }
  }
  for (const auto& va : v_branches) {
    for (const auto& hb : h_arms) {
      if (try_arm_split(false, va.first, va.second, hb.first, hb.second)) {
        return true;
      }
    }
  }
  return false;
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
    const FlatRectGrid& grid_index,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const LayoutConfig& cfg, double obs_buf, double stub_dist,
    std::vector<TwoPinRouteJob> jobs,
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
    PreparedRouteContext ctx = PrepareRouteContext(grid_index, blocks, c, obs_buf);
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
      const std::size_t ta =
          (d_idx <= 4) ? (base_ta + shift)
                       : ((base_ta >= shift) ? (base_ta - shift) : 0);
      const std::size_t tb =
          (d_idx <= 4) ? (base_tb + shift)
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
          const double outer_x =
              (sd == kRight) ? std::max(a_exit.x, b_exit.x)
                             : std::min(a_exit.x, b_exit.x);
          if (try_accept(
                  p, {a, a_exit, {outer_x, a_exit.y}, {outer_x, b_exit.y},
                      b_exit, b})) {
            break;
          }
        } else {
          const double raw_mid_x = 0.5 * (a_exit.x + b_exit.x);
          const double dir_sign = ((ta + tb) % 2 == 0) ? 1.0 : -1.0;
          const double z_off =
              dir_sign * static_cast<double>(std::max(ta, tb)) * two_pin_step;
          for (double cand_mid_x : {raw_mid_x + z_off, raw_mid_x,
                                    raw_mid_x - z_off}) {
            if (try_accept(p, {a, a_exit, {cand_mid_x, a_exit.y},
                               {cand_mid_x, b_exit.y}, b_exit, b})) {
              break;
            }
          }
        }
      } else if ((sd & (kUp | kDown)) && (dd & (kUp | kDown))) {
        if (sd == dd) {
          const double outer_y =
              (sd == kDown) ? std::max(a_exit.y, b_exit.y)
                            : std::min(a_exit.y, b_exit.y);
          if (try_accept(
                  p, {a, a_exit, {a_exit.x, outer_y}, {b_exit.x, outer_y},
                      b_exit, b})) {
            break;
          }
        } else {
          const double raw_mid_y = 0.5 * (a_exit.y + b_exit.y);
          const double dir_sign = ((ta + tb) % 2 == 0) ? 1.0 : -1.0;
          const double z_off =
              dir_sign * static_cast<double>(std::max(ta, tb)) * two_pin_step;
          for (double cand_mid_y : {raw_mid_y + z_off, raw_mid_y,
                                    raw_mid_y - z_off}) {
            if (try_accept(p, {a, a_exit, {a_exit.x, cand_mid_y},
                               {b_exit.x, cand_mid_y}, b_exit, b})) {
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
  std::vector<TwoPinRouteJob> two_pin_jobs;
  two_pin_jobs.reserve(valid_conn_count);
  AcceptedOrthoWireIndex wire_index;
  std::size_t top_rail_idx = 0;
  std::size_t bot_rail_idx = 0;

  // Phase E2: Detect & route 3-phase electrical wire bundles (phase_index 0..2).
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
          wire_index.AddRoute(pts, AcceptedOrthoWireIndex::kExternalNetIdx);
          routes_out->emplace_back(item.cid, std::move(pts));
        } else {
          fallback_set->insert(item.cid);
        }
      }
    }
  }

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
          wire_index.AddRoute(pts, net_idx);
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
                wire_index.AddRoute(tr_route.second, net_idx);
                routes_out->push_back(std::move(tr_route));
              }
              continue;
            }
          }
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
                wire_index.AddRoute(tr_route.second, net_idx);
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
          wire_index.AddRoute(pts, net_idx);
          routes_out->emplace_back(cid, std::move(pts));
        } else {
          fallback_set->insert(cid);
        }
      }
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

}  // namespace localroute
