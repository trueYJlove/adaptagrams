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

#include "geometry_utils.h"
#include "localroute/spatial_grid_index.h"

namespace localroute {
namespace {

constexpr double kGeomEps = 1e-6;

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
    if (count >= 1 && std::abs(v.x - p[count - 1].x) <= kGeomEps &&
        std::abs(v.y - p[count - 1].y) <= kGeomEps) {
      continue;
    }
    while (count >= 2 && CoaxialOrtho(OrthoDir(p[count - 2], p[count - 1]),
                                      OrthoDir(p[count - 1], v))) {
      --count;
    }
    if (count >= 1 && std::abs(v.x - p[count - 1].x) <= kGeomEps &&
        std::abs(v.y - p[count - 1].y) <= kGeomEps) {
      continue;
    }
    p[count++] = v;
  }
  p.resize(count);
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

// Equivalent obstacle/clearance validation to
// LocalOrthogonalRouter::ValidateAndSimplifyRoute for pre-commit checking.
bool ValidateAndSimplifyElectricalRoute(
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
    if (!OrthoDir(u, v)) {
      return false;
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
  return {static_cast<std::int64_t>(std::llround(p.x * 1e4)),
          static_cast<std::int64_t>(std::llround(p.y * 1e4))};
}

bool SamePoint(Point a, Point b) {
  return std::abs(a.x - b.x) <= 1e-4 && std::abs(a.y - b.y) <= 1e-4;
}

struct RawSegment {
  Point a;
  Point b;
};

void EmitLSegments(Point u, Point v, int shape, std::vector<RawSegment>* out) {
  if (SamePoint(u, v)) {
    return;
  }
  if (std::abs(u.x - v.x) <= 1e-4 || std::abs(u.y - v.y) <= 1e-4) {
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
    // Only consider segments originating at |center|.
    Point other = s.b;
    if (SamePoint(s.b, center)) {
      other = s.a;
    } else if (!SamePoint(s.a, center)) {
      continue;
    }
    if (std::abs(other.y - center.y) <= 1e-4) {
      const double dx = other.x - center.x;
      const double len = std::abs(dx);
      if (len <= 1e-4) {
        continue;
      }
      if (dx > 0.0) {
        right_sum += len;
        right_max = std::max(right_max, len);
      } else {
        left_sum += len;
        left_max = std::max(left_max, len);
      }
    } else if (std::abs(other.x - center.x) <= 1e-4) {
      const double dy = other.y - center.y;
      const double len = std::abs(dy);
      if (len <= 1e-4) {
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

// Splits all horizontal/vertical segments at mutual intersections and merges
// collinear overlapping intervals to produce a canonical planar graph, ensuring
// all |required_vertices| along any segment remain explicit graph vertices.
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
  std::vector<double> all_x;
  std::vector<double> all_y;

  auto append_seg = [&](Point a, Point b) {
    if (SamePoint(a, b)) {
      return;
    }
    if (std::abs(a.y - b.y) <= 1e-4) {
      const double y = 0.5 * (a.y + b.y);
      const double x0 = std::min(a.x, b.x);
      const double x1 = std::max(a.x, b.x);
      if (x1 - x0 > 1e-4) {
        horiz.push_back({y, x0, x1});
        all_y.push_back(y);
        all_x.push_back(x0);
        all_x.push_back(x1);
      }
    } else if (std::abs(a.x - b.x) <= 1e-4) {
      const double x = 0.5 * (a.x + b.x);
      const double y0 = std::min(a.y, b.y);
      const double y1 = std::max(a.y, b.y);
      if (y1 - y0 > 1e-4) {
        vert.push_back({x, y0, y1});
        all_x.push_back(x);
        all_y.push_back(y0);
        all_y.push_back(y1);
      }
    }
  };

  for (const RawSegment& s : raw) {
    if (std::abs(s.a.x - s.b.x) <= 1e-4 || std::abs(s.a.y - s.b.y) <= 1e-4) {
      append_seg(s.a, s.b);
    } else {
      const Point mid{s.b.x, s.a.y};
      append_seg(s.a, mid);
      append_seg(mid, s.b);
    }
  }

  auto dedup_coords = [](std::vector<double>* vals) {
    std::sort(vals->begin(), vals->end());
    std::vector<double> out;
    for (double v : *vals) {
      if (out.empty() || v - out.back() > 1e-4) {
        out.push_back(v);
      }
    }
    *vals = std::move(out);
  };
  dedup_coords(&all_x);
  dedup_coords(&all_y);

  auto merge_intervals = [](std::vector<Interval>& list) {
    if (list.empty()) {
      return;
    }
    std::sort(list.begin(), list.end(),
              [](const Interval& a, const Interval& b) {
                if (std::abs(a.fixed - b.fixed) > 1e-4) {
                  return a.fixed < b.fixed;
                }
                if (a.lo != b.lo) {
                  return a.lo < b.lo;
                }
                return a.hi < b.hi;
              });
    std::vector<Interval> merged;
    for (const Interval& iv : list) {
      if (!merged.empty() && std::abs(merged.back().fixed - iv.fixed) <= 1e-4 &&
          iv.lo <= merged.back().hi + 1e-4) {
        merged.back().hi = std::max(merged.back().hi, iv.hi);
      } else {
        merged.push_back(iv);
      }
    }
    list = std::move(merged);
  };
  merge_intervals(horiz);
  merge_intervals(vert);

  PlanarOrthoGraph g;
  std::map<PointKey, std::size_t> key_to_idx;
  auto get_vertex = [&](Point p) -> std::size_t {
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
    if (SamePoint(p0, p1)) {
      return;
    }
    const std::size_t u = get_vertex(p0);
    const std::size_t v = get_vertex(p1);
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
    for (double x : all_x) {
      if (x > h.lo + 1e-4 && x < h.hi - 1e-4) {
        // Split at x values that have a vertical segment touching y=h.fixed.
        bool touches = false;
        for (const Interval& v : vert) {
          if (std::abs(v.fixed - x) <= 1e-4 && h.fixed >= v.lo - 1e-4 &&
              h.fixed <= v.hi + 1e-4) {
            touches = true;
            break;
          }
        }
        if (touches) {
          cuts.push_back(x);
        }
      }
    }
    for (const Point& rv : required_vertices) {
      if (std::abs(rv.y - h.fixed) <= 1e-4 && rv.x > h.lo + 1e-4 &&
          rv.x < h.hi - 1e-4) {
        cuts.push_back(rv.x);
      }
    }
    dedup_coords(&cuts);
    for (std::size_t i = 1; i < cuts.size(); ++i) {
      add_edge({cuts[i - 1], h.fixed}, {cuts[i], h.fixed});
    }
  }

  for (const Interval& v : vert) {
    std::vector<double> cuts = {v.lo, v.hi};
    for (double y : all_y) {
      if (y > v.lo + 1e-4 && y < v.hi - 1e-4) {
        bool touches = false;
        for (const Interval& h : horiz) {
          if (std::abs(h.fixed - y) <= 1e-4 && v.fixed >= h.lo - 1e-4 &&
              v.fixed <= h.hi + 1e-4) {
            touches = true;
            break;
          }
        }
        if (touches) {
          cuts.push_back(y);
        }
      }
    }
    for (const Point& rv : required_vertices) {
      if (std::abs(rv.x - v.fixed) <= 1e-4 && rv.y > v.lo + 1e-4 &&
          rv.y < v.hi - 1e-4) {
        cuts.push_back(rv.y);
      }
    }
    dedup_coords(&cuts);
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

  const std::size_t s = find_vertex(start);
  const std::size_t t = find_vertex(goal);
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

void RouteElectricalNetsAndValidate(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<Id>& target_conn_ids, const LayoutConfig& cfg,
    std::vector<std::pair<Id, std::vector<Point>>>* routes_out,
    std::unordered_set<Id>* fallback_set) {
  if (target_conn_ids.empty()) {
    return;
  }

  std::unordered_map<Id, Conn> sub_conns;
  sub_conns.reserve(target_conn_ids.size());
  for (Id cid : target_conn_ids) {
    const auto cit = conns.find(cid);
    if (cit == conns.end()) {
      continue;
    }
    if (cit->second.src == cit->second.dst) {
      fallback_set->insert(cid);
      continue;
    }
    sub_conns.emplace(cid, cit->second);
  }
  if (sub_conns.empty()) {
    return;
  }

  std::unordered_map<Id, Block> placed_blocks = blocks;
  for (auto& kv : placed_blocks) {
    const auto rit = final_rects.find(kv.first);
    if (rit != final_rects.end()) {
      kv.second.rect = rit->second;
    }
  }

  const std::vector<EquipotentialNet> nets =
      BuildEquipotentialNets(placed_blocks, sub_conns, hints, edge_hints, cfg);

  SpatialGridIndex grid_index(256.0);
  for (const auto& kv : final_rects) {
    grid_index.Insert(kv.first, kv.second);
  }

  Rect global_bbox{};
  bool has_bbox = false;
  for (const auto& kv : final_rects) {
    if (!has_bbox) {
      global_bbox = kv.second;
      has_bbox = true;
    } else {
      global_bbox.l = std::min(global_bbox.l, kv.second.l);
      global_bbox.t = std::min(global_bbox.t, kv.second.t);
      global_bbox.r = std::max(global_bbox.r, kv.second.r);
      global_bbox.b = std::max(global_bbox.b, kv.second.b);
    }
  }

  const double obs_buf = std::max(0.0, cfg.obstacle_buffer);
  const double stub_dist =
      std::max({cfg.corridor_end_clearance, obs_buf + 4.0,
                cfg.grid_snap > 0.0 ? cfg.grid_snap : 5.0});
  const double track_step = std::max(8.0, cfg.wire_channel_step);

  std::unordered_set<Id> covered_conns;
  std::size_t top_rail_idx = 0;
  std::size_t bot_rail_idx = 0;

  for (const EquipotentialNet& net : nets) {
    for (Id cid : net.conn_ids) {
      covered_conns.insert(cid);
    }

    if (net.is_rail) {
      double min_x = std::numeric_limits<double>::max();
      double max_x = std::numeric_limits<double>::lowest();
      double sum_y = 0.0;
      std::size_t valid_terms = 0;
      for (const TerminalRef& tr : net.terminals) {
        const auto bit = placed_blocks.find(tr.block_id);
        if (bit == placed_blocks.end()) {
          continue;
        }
        const Pin* pin = FindPinPtr(bit->second, tr.pin_id);
        if (!pin) {
          continue;
        }
        const Point pt = PinPosition(bit->second.rect, *pin);
        min_x = std::min(min_x, pt.x);
        max_x = std::max(max_x, pt.x);
        sum_y += pt.y;
        ++valid_terms;
      }

      if (net.terminals.size() > 64 || blocks.size() > cfg.ladder_max_blocks ||
          !has_bbox || valid_terms == 0 || (max_x - min_x) > 4000.0) {
        fallback_set->insert(net.conn_ids.begin(), net.conn_ids.end());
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

      const double bus_offset =
          stub_dist + obs_buf +
          track_step * static_cast<double>(place_top ? top_rail_idx++
                                                     : bot_rail_idx++);
      const double bus_y =
          place_top ? (global_bbox.t - bus_offset)
                    : (global_bbox.b + bus_offset);

      for (Id cid : net.conn_ids) {
        const Conn& c = sub_conns.at(cid);
        const Block& sb = placed_blocks.at(c.src);
        const Block& db = placed_blocks.at(c.dst);
        const Pin* sp = FindPinPtr(sb, c.sp);
        const Pin* dp = FindPinPtr(db, c.dp);
        if (!sp || !dp) {
          fallback_set->insert(cid);
          continue;
        }
        const Point a = PinPosition(sb.rect, *sp);
        const Point b = PinPosition(db.rect, *dp);
        const Point a_exit = StepFromPin(a, PrimaryPinDir(sp->dirs), stub_dist);
        const Point b_exit = StepFromPin(b, PrimaryPinDir(dp->dirs), stub_dist);
        std::vector<Point> pts = {
            a, a_exit, {a_exit.x, bus_y}, {b_exit.x, bus_y}, b_exit, b};
        if (ValidateAndSimplifyElectricalRoute(grid_index, placed_blocks,
                                               final_rects, c, obs_buf, &pts)) {
          routes_out->emplace_back(cid, std::move(pts));
        } else {
          fallback_set->insert(cid);
        }
      }
      continue;
    }

    if (net.terminals.size() >= 3) {
      std::vector<Point> anchors;
      anchors.reserve(net.terminals.size());
      std::map<TerminalRef, Point> anchor_map;
      for (const TerminalRef& tr : net.terminals) {
        const auto bit = placed_blocks.find(tr.block_id);
        if (bit == placed_blocks.end()) {
          continue;
        }
        const Pin* pin = FindPinPtr(bit->second, tr.pin_id);
        if (!pin) {
          continue;
        }
        const Point pt = PinPosition(bit->second.rect, *pin);
        const Point anc = StepFromPin(pt, PrimaryPinDir(pin->dirs), stub_dist);
        anchor_map.emplace(tr, anc);
        anchors.push_back(anc);
      }

      const SteinerTreeResult steiner =
          BuildHvwRsmtWithStaggeredT(anchors, cfg.grid_snap);
      std::vector<RawSegment> raw_segs;
      raw_segs.reserve(steiner.segments.size());
      for (const SteinerSegment& seg : steiner.segments) {
        raw_segs.push_back({seg.a, seg.b});
      }
      const PlanarOrthoGraph tree_graph = PlanarizeSegments(raw_segs, anchors);

      for (Id cid : net.conn_ids) {
        const Conn& c = sub_conns.at(cid);
        const Block& sb = placed_blocks.at(c.src);
        const Block& db = placed_blocks.at(c.dst);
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
        std::vector<Point> pts;
        pts.reserve(spine.size() + 2);
        pts.push_back(PinPosition(sb.rect, *sp));
        pts.insert(pts.end(), spine.begin(), spine.end());
        pts.push_back(PinPosition(db.rect, *dp));
        if (ValidateAndSimplifyElectricalRoute(grid_index, placed_blocks,
                                               final_rects, c, obs_buf, &pts)) {
          routes_out->emplace_back(cid, std::move(pts));
        } else {
          fallback_set->insert(cid);
        }
      }
      continue;
    }

    // 2-terminal non-rail physical net: try clean stub-aware L/Z routes.
    for (Id cid : net.conn_ids) {
      const Conn& c = sub_conns.at(cid);
      const Block& sb = placed_blocks.at(c.src);
      const Block& db = placed_blocks.at(c.dst);
      const Pin* sp = FindPinPtr(sb, c.sp);
      const Pin* dp = FindPinPtr(db, c.dp);
      if (!sp || !dp) {
        fallback_set->insert(cid);
        continue;
      }
      const Point a = PinPosition(sb.rect, *sp);
      const Point b = PinPosition(db.rect, *dp);
      const unsigned sd = PrimaryPinDir(sp->dirs);
      const unsigned dd = PrimaryPinDir(dp->dirs);
      const Point a_exit = StepFromPin(a, sd, stub_dist);
      const Point b_exit = StepFromPin(b, dd, stub_dist);

      std::vector<std::vector<Point>> candidates;
      if (std::abs(a.y - b.y) <= kGeomEps &&
          ((sd == kRight && dd == kLeft && b.x > a.x) ||
           (sd == kLeft && dd == kRight && b.x < a.x))) {
        candidates.push_back({a, b});
      }
      if (std::abs(a.x - b.x) <= kGeomEps &&
          ((sd == kDown && dd == kUp && b.y > a.y) ||
           (sd == kUp && dd == kDown && b.y < a.y))) {
        candidates.push_back({a, b});
      }
      candidates.push_back({a, a_exit, {b_exit.x, a_exit.y}, b_exit, b});
      candidates.push_back({a, a_exit, {a_exit.x, b_exit.y}, b_exit, b});
      if ((sd & (kLeft | kRight)) && (dd & (kLeft | kRight))) {
        const double mid_x = 0.5 * (a_exit.x + b_exit.x);
        candidates.push_back(
            {a, a_exit, {mid_x, a_exit.y}, {mid_x, b_exit.y}, b_exit, b});
      } else if ((sd & (kUp | kDown)) && (dd & (kUp | kDown))) {
        const double mid_y = 0.5 * (a_exit.y + b_exit.y);
        candidates.push_back(
            {a, a_exit, {a_exit.x, mid_y}, {b_exit.x, mid_y}, b_exit, b});
      }

      bool accepted = false;
      for (std::vector<Point> pts : candidates) {
        if (ValidateAndSimplifyElectricalRoute(grid_index, placed_blocks,
                                               final_rects, c, obs_buf, &pts)) {
          routes_out->emplace_back(cid, std::move(pts));
          accepted = true;
          break;
        }
      }
      if (!accepted) {
        fallback_set->insert(cid);
      }
    }
  }

  for (Id cid : target_conn_ids) {
    if (!covered_conns.count(cid)) {
      fallback_set->insert(cid);
    }
  }
}

}  // namespace

bool SupportsElectricalPotentialAnchoring(LayoutPhysicalDomain domain) {
  return domain == LayoutPhysicalDomain::kElectrical;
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

    // Infer domain with strict non-electrical priority from edges first.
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

    if (edge_non_elec != LayoutPhysicalDomain::kNone) {
      net.domain = edge_non_elec;
    } else if (has_edge_elec) {
      net.domain = LayoutPhysicalDomain::kElectrical;
    } else {
      LayoutPhysicalDomain blk_non_elec = LayoutPhysicalDomain::kNone;
      bool has_blk_elec = false;
      for (const TerminalRef& tr : net.terminals) {
        const auto bhit = hints.find(tr.block_id);
        if (bhit == hints.end()) {
          continue;
        }
        const LayoutPhysicalDomain d = bhit->second.physical_domain;
        if (IsNonElectricalPhysicalDomain(d) &&
            blk_non_elec == LayoutPhysicalDomain::kNone) {
          blk_non_elec = d;
        } else if (d == LayoutPhysicalDomain::kElectrical) {
          has_blk_elec = true;
        }
      }
      if (blk_non_elec != LayoutPhysicalDomain::kNone) {
        net.domain = blk_non_elec;
      } else if (has_blk_elec) {
        net.domain = LayoutPhysicalDomain::kElectrical;
      }
    }

    // Rail heuristics only apply when domain is not non-electrical.
    if (!IsNonElectricalPhysicalDomain(net.domain)) {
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
    bool dup = false;
    for (const Point& q : pts) {
      if (SamePoint(p, q)) {
        dup = true;
        break;
      }
    }
    if (!dup) {
      pts.push_back(p);
    }
  }
  if (pts.size() <= 1) {
    return result;
  }

  std::vector<RawSegment> raw_segs;
  if (pts.size() == 2) {
    EmitLSegments(pts[0], pts[1], 0, &raw_segs);
  } else {
    // 1. Prim's Rectilinear MST on unique terminals.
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

    // Root the MST at vertex 0 (or highest degree with smallest index).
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

    // 2. Ho-Vijayan-Wong (1990) L-shape DP (shape 0 = HV, shape 1 = VH).
    // dp[u][ps] = max overlap in subtree(u) when edge (parent[u] -> u) uses
    // shape |ps|. For root, index 0 stores the unconditional optimum.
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
          // Greedy initialization + coordinate descent for very high fanout.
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

    // Reconstruct chosen L-shapes top-down.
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

  // 3. Planarize & split any degree >= 4 cross junctions into staggered 3-way
  // T-junctions.
  PlanarOrthoGraph graph = PlanarizeSegments(raw_segs, pts);
  const double step = (grid_snap > 0.0) ? grid_snap : 5.0;

  for (int iter = 0; iter < 64; ++iter) {
    std::size_t cross_v = graph.vertices.size();
    std::size_t west = cross_v, east = cross_v, north = cross_v, south = cross_v;
    for (std::size_t v = 0; v < graph.vertices.size(); ++v) {
      if (graph.adj[v].size() < 4) {
        continue;
      }
      const Point& c = graph.vertices[v];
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
      if (w_idx < graph.vertices.size() && e_idx < graph.vertices.size() &&
          n_idx < graph.vertices.size() && s_idx < graph.vertices.size()) {
        cross_v = v;
        west = w_idx;
        east = e_idx;
        north = n_idx;
        south = s_idx;
        break;
      }
    }
    if (cross_v >= graph.vertices.size()) {
      break;
    }

    const Point p = graph.vertices[cross_v];
    const Point p_w = graph.vertices[west];
    const Point p_e = graph.vertices[east];
    const Point p_n = graph.vertices[north];
    const Point p_s = graph.vertices[south];

    const double len_w = std::abs(p.x - p_w.x);
    const double len_e = std::abs(p_e.x - p.x);
    const double len_n = std::abs(p.y - p_n.y);
    const double len_s = std::abs(p_s.y - p.y);

    std::vector<RawSegment> next_segs;
    next_segs.reserve(graph.edges.size() + 3);

    if (std::max(len_w, len_e) > 1e-4) {
      // Shift south branch along the longer horizontal arm to form two 3-way
      // T-junctions.
      const bool use_east = len_e >= len_w;
      const double arm_len = use_east ? len_e : len_w;
      const double delta =
          (use_east ? 1.0 : -1.0) * std::min(step, 0.5 * arm_len);
      const Point p_shifted{p.x + delta, p.y};
      const double jog_len = std::min(step, 0.5 * len_s);
      const double y_jog = p.y + jog_len;

      for (const auto& e : graph.edges) {
        if ((e.first == cross_v && e.second == south) ||
            (e.second == cross_v && e.first == south)) {
          continue;
        }
        next_segs.push_back({graph.vertices[e.first], graph.vertices[e.second]});
      }
      next_segs.push_back({p_shifted, {p_shifted.x, y_jog}});
      next_segs.push_back({{p_shifted.x, y_jog}, {p.x, y_jog}});
      next_segs.push_back({{p.x, y_jog}, p_s});
    } else {
      const bool use_south = len_s >= len_n;
      const double arm_len = use_south ? len_s : len_n;
      const double delta =
          (use_south ? 1.0 : -1.0) * std::min(step, 0.5 * arm_len);
      const Point p_shifted{p.x, p.y + delta};
      const double jog_len = std::min(step, 0.5 * len_e);
      const double x_jog = p.x + jog_len;

      for (const auto& e : graph.edges) {
        if ((e.first == cross_v && e.second == east) ||
            (e.second == cross_v && e.first == east)) {
          continue;
        }
        next_segs.push_back({graph.vertices[e.first], graph.vertices[e.second]});
      }
      next_segs.push_back({p_shifted, {x_jog, p_shifted.y}});
      next_segs.push_back({{x_jog, p_shifted.y}, {x_jog, p.y}});
      next_segs.push_back({{x_jog, p.y}, p_e});
    }

    graph = PlanarizeSegments(next_segs, pts);
    ++result.staggered_junction_count;
  }

  result.segments.reserve(graph.edges.size());
  for (const auto& e : graph.edges) {
    result.segments.push_back({graph.vertices[e.first], graph.vertices[e.second]});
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

  if (movable_ids.empty()) {
    result.elapsed_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t_start)
                            .count();
    return result;
  }

  // 1. Build Rail-stripped undirected adjacency for safe Phase E0 placement.
  const std::vector<EquipotentialNet> nets =
      BuildEquipotentialNets(blocks, conns, hints, edge_hints, cfg);

  std::unordered_map<Id, std::size_t> id_to_idx;
  id_to_idx.reserve(movable_ids.size());
  for (std::size_t i = 0; i < movable_ids.size(); ++i) {
    id_to_idx.emplace(movable_ids[i], i);
  }

  std::vector<std::vector<std::size_t>> adj(movable_ids.size());
  auto add_undirected = [&](Id a, Id b) {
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
      const Id anchor_blk = net.terminals.front().block_id;
      for (std::size_t i = 1; i < net.terminals.size(); ++i) {
        add_undirected(anchor_blk, net.terminals[i].block_id);
      }
    }
  }
  for (const auto& kv : conns) {
    if (!rail_conn_ids.count(kv.first)) {
      add_undirected(kv.second.src, kv.second.dst);
    }
  }
  for (auto& nbrs : adj) {
    std::sort(nbrs.begin(), nbrs.end());
    nbrs.erase(std::unique(nbrs.begin(), nbrs.end()), nbrs.end());
  }

  // 2. Partition into connected components & place each component column-wise.
  std::vector<bool> vis(movable_ids.size(), false);
  std::vector<std::pair<Id, Rect>> placed_blocks;
  placed_blocks.reserve(movable_ids.size());

  const double obs_buf = std::max(0.0, cfg.obstacle_buffer);
  const double col_gap = std::max(cfg.base_col_gap, 2.0 * obs_buf + 24.0);
  const double row_gap = std::max(cfg.row_gap, 2.0 * obs_buf + 16.0);
  const double comp_gap = std::max(cfg.component_gap, 48.0);
  double cursor_comp_y = 0.0;

  for (std::size_t seed = 0; seed < movable_ids.size(); ++seed) {
    if (vis[seed]) {
      continue;
    }
    std::vector<std::size_t> comp_nodes;
    std::queue<std::size_t> q;
    vis[seed] = true;
    q.push(seed);
    while (!q.empty()) {
      const std::size_t u = q.front();
      q.pop();
      comp_nodes.push_back(u);
      for (std::size_t v : adj[u]) {
        if (!vis[v]) {
          vis[v] = true;
          q.push(v);
        }
      }
    }

    // Prefer an electrical source as BFS root when available.
    std::size_t bfs_root = comp_nodes.front();
    for (std::size_t u : comp_nodes) {
      const BlockLayoutHint h = get_hint(movable_ids[u]);
      if (h.physical_domain == LayoutPhysicalDomain::kElectrical &&
          h.electrical_role == ElectricalRole::kSource) {
        bfs_root = u;
        break;
      }
    }

    std::unordered_map<std::size_t, std::size_t> depth;
    std::queue<std::size_t> dq;
    depth[bfs_root] = 0;
    dq.push(bfs_root);
    std::size_t max_depth = 0;
    while (!dq.empty()) {
      const std::size_t u = dq.front();
      dq.pop();
      const std::size_t du = depth[u];
      max_depth = std::max(max_depth, du);
      for (std::size_t v : adj[u]) {
        if (!depth.count(v)) {
          depth[v] = du + 1;
          dq.push(v);
        }
      }
    }

    std::vector<std::vector<std::size_t>> cols(max_depth + 1);
    for (std::size_t u : comp_nodes) {
      cols[depth[u]].push_back(u);
    }

    std::vector<double> col_widths(cols.size(), 0.0);
    std::vector<double> col_heights(cols.size(), 0.0);
    double max_col_h = 0.0;

    for (std::size_t c = 0; c < cols.size(); ++c) {
      std::sort(cols[c].begin(), cols[c].end(), [&](std::size_t a, std::size_t b) {
        const Rect& ra = blocks.at(movable_ids[a]).rect;
        const Rect& rb = blocks.at(movable_ids[b]).rect;
        const double ya = 0.5 * (ra.t + ra.b);
        const double yb = 0.5 * (rb.t + rb.b);
        if (std::abs(ya - yb) > 1e-6) {
          return ya < yb;
        }
        return movable_ids[a] < movable_ids[b];
      });
      double total_h = 0.0;
      for (std::size_t idx = 0; idx < cols[c].size(); ++idx) {
        const Id bid = movable_ids[cols[c][idx]];
        const Rect& r = blocks.at(bid).rect;
        const BlockLayoutHint h = get_hint(bid);
        const double eff_w =
            (r.r - r.l) + h.label_left_pad + h.label_right_pad;
        const double eff_h =
            (r.b - r.t) + h.label_top_pad + h.label_bottom_pad;
        col_widths[c] = std::max(col_widths[c], eff_w);
        total_h += eff_h;
        if (idx + 1 < cols[c].size()) {
          total_h += row_gap;
        }
      }
      col_heights[c] = total_h;
      max_col_h = std::max(max_col_h, total_h);
    }

    double cursor_x = 0.0;
    for (std::size_t c = 0; c < cols.size(); ++c) {
      double cursor_y = cursor_comp_y + 0.5 * (max_col_h - col_heights[c]);
      for (std::size_t u : cols[c]) {
        const Id bid = movable_ids[u];
        const Rect& orig = blocks.at(bid).rect;
        const BlockLayoutHint h = get_hint(bid);
        const double w = orig.r - orig.l;
        const double ht = orig.b - orig.t;
        const double nl = SnapVal(
            cursor_x + h.label_left_pad + 0.5 * (col_widths[c] - w - h.label_left_pad - h.label_right_pad),
            cfg.grid_snap);
        const double nt = SnapVal(cursor_y + h.label_top_pad, cfg.grid_snap);
        placed_blocks.emplace_back(bid, Rect{nl, nt, nl + w, nt + ht});
        cursor_y += ht + h.label_top_pad + h.label_bottom_pad + row_gap;
      }
      cursor_x += col_widths[c] + col_gap;
    }

    cursor_comp_y += max_col_h + comp_gap;
  }

  // Re-center centroid to original movable bounding box center.
  Rect new_bbox{};
  bool has_new_bbox = false;
  for (const auto& kv : placed_blocks) {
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
    for (auto& kv : placed_blocks) {
      kv.second.l += dx;
      kv.second.r += dx;
      kv.second.t += dy;
      kv.second.b += dy;
    }
  }

  if (!locked_rects.empty()) {
    (void)ResolvePartialLayoutAgainstFixedObstacles(&placed_blocks, nullptr,
                                                    locked_rects, cfg);
  }

  std::unordered_map<Id, Rect> final_rects;
  final_rects.reserve(blocks.size());
  for (const auto& kv : blocks) {
    final_rects.emplace(kv.first, kv.second.rect);
  }
  for (const auto& kv : placed_blocks) {
    final_rects[kv.first] = kv.second;
  }

  std::vector<Id> all_conn_ids;
  all_conn_ids.reserve(conns.size());
  for (const auto& kv : conns) {
    all_conn_ids.push_back(kv.first);
  }
  std::sort(all_conn_ids.begin(), all_conn_ids.end());

  std::unordered_set<Id> fallback_set;
  RouteElectricalNetsAndValidate(blocks, conns, final_rects, hints, edge_hints,
                                 all_conn_ids, cfg, &result.layered_routes,
                                 &fallback_set);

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

LayoutResult ComputeHybridLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::unordered_map<Id, Id>& area_parent_map) {
  // Phase E0 safe transition: preserve existing V3 layered placement & control
  // routing so mixed canvases are never disrupted, and validate any physical
  // edges through undirected Rail/HVW-RSMT routing or safe router fallback.
  LayoutResult result = ComputeLayeredLayout(blocks, conns, hints, cfg,
                                             edge_hints, area_parent_map);
  result.primary_route_method = RouteMethod::kLayered;

  std::vector<Id> phys_conns;
  for (const auto& kv : conns) {
    const auto ehit = edge_hints.find(kv.first);
    if (ehit != edge_hints.end() && ehit->second.is_physical) {
      phys_conns.push_back(kv.first);
    }
  }
  if (phys_conns.empty()) {
    return result;
  }
  std::sort(phys_conns.begin(), phys_conns.end());
  std::unordered_set<Id> phys_set(phys_conns.begin(), phys_conns.end());

  std::unordered_map<Id, Rect> final_rects;
  final_rects.reserve(blocks.size());
  for (const auto& kv : blocks) {
    final_rects.emplace(kv.first, kv.second.rect);
  }
  for (const auto& kv : result.block_rects) {
    final_rects[kv.first] = kv.second;
  }

  // Strip directed layered routes for physical edges before undirected routing.
  std::vector<std::pair<Id, std::vector<Point>>> kept_routes;
  kept_routes.reserve(result.layered_routes.size());
  for (auto& kv : result.layered_routes) {
    if (!phys_set.count(kv.first)) {
      kept_routes.push_back(std::move(kv));
    }
  }

  std::unordered_set<Id> fallback_set;
  for (Id cid : result.fallback_route_conns) {
    if (!phys_set.count(cid)) {
      fallback_set.insert(cid);
    }
  }

  RouteElectricalNetsAndValidate(blocks, conns, final_rects, hints, edge_hints,
                                 phys_conns, cfg, &kept_routes, &fallback_set);

  std::sort(kept_routes.begin(), kept_routes.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });
  result.layered_routes = std::move(kept_routes);

  result.fallback_route_conns.assign(fallback_set.begin(), fallback_set.end());
  std::sort(result.fallback_route_conns.begin(),
            result.fallback_route_conns.end());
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

}  // namespace localroute
