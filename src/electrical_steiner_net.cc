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

using electrical_detail::IsNonElectricalPhysicalDomain;
using electrical_detail::kMaxSteinerTerminals;
using electrical_detail::kMinStaggerSeg;
using electrical_detail::kPlanarEps;
using electrical_detail::kQuantScale;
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

  // 确定性按较小根索引合并，确保等势网归属与编号不随哈希遍历顺序漂移。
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

// 统计从 center 出发的四个正交方向上的冗余共线重叠总长（sum - max），
// 供 HVW 动态规划最大化共享线段长度、压低斯坦纳树总线长。
double ComputeSharedOverlapAtNode(Point center,
                                  const std::vector<RawSegment>& incident) {
  // Indices: 0=right, 1=left, 2=down, 3=up.
  double sum[4]{};
  double mx[4]{};
  auto record = [&](int idx, double len) {
    sum[idx] += len;
    mx[idx] = std::max(mx[idx], len);
  };
  for (const RawSegment& s : incident) {
    Point other = s.b;
    if (SamePoint(s.b, center)) {
      other = s.a;
    } else if (!SamePoint(s.a, center)) {
      continue;
    }
    const double dx = other.x - center.x;
    const double dy = other.y - center.y;
    if (std::abs(dy) <= kPlanarEps) {
      const double len = std::abs(dx);
      if (len > kPlanarEps) record(dx > 0.0 ? 0 : 1, len);
    } else if (std::abs(dx) <= kPlanarEps) {
      const double len = std::abs(dy);
      if (len > kPlanarEps) record(dy > 0.0 ? 2 : 3, len);
    }
  }
  double overlap = 0.0;
  for (int i = 0; i < 4; ++i) {
    overlap += sum[i] - mx[i];
  }
  return overlap;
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

// 将度数 >= 4 的十字交汇点错位拆分为两个清晰的 3 路 T 节点，
// 消除原理图中“十字交叉是否电气相连”的视觉歧义。
// 优先从较长的干线/支线臂切分，避开短臂无法容纳 kMinStaggerSeg 的情况。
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
      // 放行新折线在 trunk_join_pt 处垂直接入干线臂（共线重叠仍视为冲突）。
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
      // 放行错位支线在 branch_join_pt 处重新接回原支线顶点。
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
    auto mk = [&](double trunk_c, double br_c) -> Point {
      return horiz_trunk ? Point{trunk_c, br_c} : Point{br_c, trunk_c};
    };
    const double p_trunk = horiz_trunk ? p.x : p.y;
    const double p_br_c = horiz_trunk ? p.y : p.x;
    const double arm_c = horiz_trunk ? p_arm.x : p_arm.y;
    const double br_end_c = horiz_trunk ? p_br.y : p_br.x;
    const double shifted_c = QuantizeCoord(p_trunk + sign_arm * delta);
    const double jog_c = QuantizeCoord(p_br_c + sign_br * jog);
    if (std::abs(shifted_c - p_trunk) < kMinStaggerSeg ||
        std::abs(arm_c - shifted_c) < kMinStaggerSeg ||
        std::abs(jog_c - p_br_c) < kMinStaggerSeg ||
        std::abs(br_end_c - jog_c) < kMinStaggerSeg) {
      return false;
    }
    const Point p_shifted = mk(shifted_c, p_br_c);
    const Point corner = mk(shifted_c, jog_c);
    const Point rejoin = mk(p_trunk, jog_c);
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

// 将原始正交/L 型线段集合平面化为无向正交图，共分 4 个阶段：
// 1) 量化坐标并将非正交斜段拆分为 L 型；2) 共线区间聚类合并；
// 3) 按垂直交点与 required_vertices 切分；4) 去重构建邻接表。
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

  // 阶段 1：量化端点并分离水平/垂直原始区间。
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

  // 阶段 2：按固定轴聚类并合并重叠/相邻的共线区间。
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

  // 阶段 3 & 4：用正交交点及必保终端顶点切分区间，去重后写入无向平面图。
  auto split_intervals = [&](const std::vector<Interval>& prim,
                             const std::vector<Interval>& ortho,
                             const std::vector<Point>& req, bool is_horiz) {
    for (const Interval& iv : prim) {
      std::vector<double> cuts = {iv.lo, iv.hi};
      const double start = iv.lo + kPlanarEps;
      const double end = iv.hi - kPlanarEps;
      if (start < end) {
        auto oit = std::lower_bound(ortho.begin(), ortho.end(), start,
                                    [](const Interval& o, double target) {
                                      return OrderedDoubleLess(o.fixed, target);
                                    });
        for (; oit != ortho.end() && oit->fixed <= end; ++oit) {
          if (iv.fixed >= oit->lo - kPlanarEps &&
              iv.fixed <= oit->hi + kPlanarEps) {
            cuts.push_back(oit->fixed);
          }
        }
        auto rit = std::lower_bound(
            req.begin(), req.end(), iv.fixed - kPlanarEps,
            [is_horiz](const Point& p, double target) {
              return OrderedDoubleLess(is_horiz ? p.y : p.x, target);
            });
        for (; rit != req.end() &&
               (is_horiz ? rit->y : rit->x) <= iv.fixed + kPlanarEps;
             ++rit) {
          const double coord = is_horiz ? rit->x : rit->y;
          if (coord > start && coord < end) {
            cuts.push_back(coord);
          }
        }
      }
      dedup_cuts(&cuts);
      for (std::size_t i = 1; i < cuts.size(); ++i) {
        const Point a = is_horiz ? Point{cuts[i - 1], iv.fixed}
                                 : Point{iv.fixed, cuts[i - 1]};
        const Point b =
            is_horiz ? Point{cuts[i], iv.fixed} : Point{iv.fixed, cuts[i]};
        add_edge(a, b);
      }
    }
  };
  split_intervals(horiz, vert, req_yx, true);
  split_intervals(vert, horiz, req_xy, false);

  return g;
}

// 在平面化正交图上执行曼哈顿权 Dijkstra；1e-3 容差仅用于匹配量化顶点。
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

// 不变量：首尾严格保留未量化的真实引脚坐标 pin_a/pin_b（禁止网格吸附），
// 若末段无法正交直连则返回空向量，触发上层回退到常规避障路由器。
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
  // 阶段 1：按连接 ID 升序收集物理边，保证后续并查集与网表编号完全确定。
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

  // 阶段 2：按 (block_id, pin_id) 执行并查集，将同节点物理边聚合为等势网。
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

    // 阶段 3：物理域归属裁决——非电气域优先于电气域，
    // 防止机电/电热等双域桥接元件把机械轴或热端口误拉向电气地轨。
    if (edge_non_elec != LayoutPhysicalDomain::kNone) {
      net.domain = edge_non_elec;
    } else if (blk_non_elec != LayoutPhysicalDomain::kNone) {
      net.domain = blk_non_elec;
    } else if (has_edge_elec || has_blk_elec) {
      net.domain = LayoutPhysicalDomain::kElectrical;
    }

    // 阶段 4：严格仅对 kElectrical 域识别电源/地轨与高扇出母线。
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
  // 阶段 1：去重并用 kMaxSteinerTerminals 护栏防止超大网触发超线性开销；
  // 返回空结果时由调用方回退至直母线或常规避障路由。
  if (pts.size() <= 1 || pts.size() > kMaxSteinerTerminals) {
    return result;
  }

  std::vector<RawSegment> raw_segs;
  if (pts.size() == 2) {
    EmitLSegments(pts[0], pts[1], 0, &raw_segs);
  } else {
    // 阶段 2：基于曼哈顿距离构建 Prim 最小生成树（MST）。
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

    // 阶段 3：选最大度数节点为根，自底向上执行 HVW（1990）L 型动态规划；
    // d <= 10 枚举全组合求精确最优，d > 10 降级为 4 轮坐标下降防指数爆炸。
    std::vector<std::array<double, 2>> dp(n, {0.0, 0.0});
    std::vector<std::array<std::vector<int>, 2>> best_child_shapes(n);

    for (std::size_t idx = bfs_order.size(); idx > 0; --idx) {
      const std::size_t u = bfs_order[idx - 1];
      const std::size_t d = children[u].size();
      const int num_parent_states = (u == root) ? 1 : 2;

      for (int ps = 0; ps < num_parent_states; ++ps) {
        if (d == 0) {
          dp[u][ps] = 0.0;
          best_child_shapes[u][ps].clear();
          continue;
        }
        std::vector<RawSegment> parent_seg;
        if (u != root) {
          EmitLSegments(pts[parent[u]], pts[u], ps, &parent_seg);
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

    // 阶段 4：自顶向下按最优父子态还原每条 MST 边的 L 型折线段。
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

  // 阶段 5：平面化后迭代拆分度数 >= 4 的十字交汇点为错位 3 路 T 节点；
  // skipped_crosses 记录受空间限制无法拆分的坐标，防止反复空转死循环。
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
