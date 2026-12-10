// Planar orthogonal Rectilinear Steiner Minimum Tree (RSMT) builder with
// staggered T-junctions and pin-to-spine stitching for multi-pin nets.
// See docs/guide/09_electrical_and_hybrid_layout.md

#include "electrical_layout_internal.h"

#include <algorithm>
#include <array>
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

namespace localroute {
namespace {

using electrical_detail::FindPinPtr;
using electrical_detail::FinitePt;
using electrical_detail::IsNonElectricalPhysicalDomain;
using electrical_detail::kGeomEps;
using electrical_detail::kMaxSteinerTerminals;
using electrical_detail::kMinStaggerSeg;
using electrical_detail::kPlanarEps;
using electrical_detail::kQuantScale;
using electrical_detail::OrderedDoubleLess;
using electrical_detail::PlanarOrthoGraph;
using electrical_detail::QuantizeCoord;
using electrical_detail::QuantizePoint;
using electrical_detail::RawSegment;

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

PlanarOrthoGraph PlanarizeSegments(
    const std::vector<RawSegment>& raw,
    const std::vector<Point>& required_vertices) {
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
  // Guard against super-linear Steiner construction on giant nets (> 64 pins);
  // callers fall back to direct rail/trunk routing when empty.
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

  PlanarOrthoGraph graph = electrical_detail::PlanarizeSegments(raw_segs, pts);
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
        graph = electrical_detail::PlanarizeSegments(next_segs, pts);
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
