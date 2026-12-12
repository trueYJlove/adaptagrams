// T-junction and branch solder-joint detection across same-net or
// equipotential orthogonal routes.
// See docs/guide/05_routing_astar_solver.md

#include <algorithm>
#include <cmath>
#include <functional>
#include <iterator>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "geometry_utils.h"
#include "localroute/local_orthogonal_router.h"

namespace localroute {
namespace {
constexpr double kEps = 1e-3;

struct PointHash {
  std::size_t operator()(Point p) const {
    const std::hash<double> hash;
    return hash(p.x) ^ (hash(p.y) << 1);
  }
};

bool ByPosition(Point a, Point b) { return a.x != b.x ? a.x < b.x : a.y < b.y; }

// The closest active y must be either the lower bound or its predecessor.
// Use differences (not a rounded y +/- epsilon key) at tolerance boundaries.
bool NearY(const std::multiset<double>& active, double y) {
  const auto at = active.lower_bound(y);
  return (at != active.end() && *at - y <= kEps) ||
         (at != active.begin() && y - *std::prev(at) <= kEps);
}

// Sweep only this net's terminals: a different net's pin must not mask a joint.
// Keep duplicate y values until the last such terminal leaves the x window.
void AppendNonTerminals(const std::unordered_set<Point, PointHash>& candidates,
                        std::vector<Point>* terminals,
                        std::vector<Point>* joints) {
  if (candidates.empty()) return;
  std::vector<Point> ordered(candidates.begin(), candidates.end());
  std::sort(ordered.begin(), ordered.end(), ByPosition);
  std::sort(terminals->begin(), terminals->end(), ByPosition);
  std::multiset<double> active;
  std::size_t first = 0;
  std::size_t end = 0;
  for (Point p : ordered) {
    while (end < terminals->size() && (*terminals)[end].x - p.x <= kEps) {
      active.insert((*terminals)[end++].y);
    }
    while (first < end && p.x - (*terminals)[first].x > kEps) {
      active.erase(active.find((*terminals)[first++].y));
    }
    if (!NearY(active, p.y)) joints->push_back(p);
  }
}
}  // namespace

std::vector<Point> LocalOrthogonalRouter::ComputeSolderJoints(
    const std::vector<Id>& conn_ids) const {
  return ComputeSolderJoints(conn_ids, nullptr);
}

std::vector<Point> LocalOrthogonalRouter::ComputeSolderJoints(
    const std::vector<Id>& conn_ids,
    const std::unordered_map<Id, std::uint64_t>* conn_net_ids) const {
  if (conn_ids.size() < 2) {
    return {};
  }
  std::vector<Id> unique_ids = conn_ids;
  std::sort(unique_ids.begin(), unique_ids.end());
  unique_ids.erase(std::unique(unique_ids.begin(), unique_ids.end()),
                   unique_ids.end());

  struct NetConn {
    std::uint64_t key = 0;
    Id cid = 0;
    const std::vector<Point>* pts = nullptr;
  };
  std::vector<NetConn> valid_conns;
  valid_conns.reserve(unique_ids.size());
  for (Id cid : unique_ids) {
    const auto cit = conns_.find(cid);
    const auto rit = routes_.find(cid);
    if (cit == conns_.end() || rit == routes_.end() ||
        rit->second.status != Status::kValid || rit->second.points.size() < 2) {
      continue;
    }
    const Conn& c = cit->second;
    std::uint64_t key = (static_cast<std::uint64_t>(c.src) << 32) | c.sp;
    if (conn_net_ids) {
      const auto nit = conn_net_ids->find(cid);
      if (nit != conn_net_ids->end()) {
        key = nit->second;
      }
    }
    valid_conns.push_back({key, cid, &rit->second.points});
  }
  if (valid_conns.size() < 2) {
    return {};
  }
  std::sort(valid_conns.begin(), valid_conns.end(),
            [](const NetConn& a, const NetConn& b) {
              return a.key != b.key ? a.key < b.key : a.cid < b.cid;
            });

  struct HorizSeg {
    double y = 0.0;
    double x0 = 0.0;
    double x1 = 0.0;
    std::size_t idx = 0;
  };
  struct VertSeg {
    double x = 0.0;
    double y0 = 0.0;
    double y1 = 0.0;
    std::size_t idx = 0;
  };
  struct WireGeom {
    const std::vector<Point>* pts = nullptr;
    std::vector<HorizSeg> h_segs;
    std::vector<VertSeg> v_segs;
  };

  auto near_pt = [](Point a, Point b) {
    return std::abs(a.x - b.x) <= kEps && std::abs(a.y - b.y) <= kEps;
  };
  auto is_terminal = [&](const std::vector<Point>& pts, Point p) {
    return near_pt(p, pts.front()) || near_pt(p, pts.back());
  };

  auto out_dir_horiz = [&](const WireGeom& wg, const HorizSeg& s, double px,
                           unsigned away_dir) -> unsigned {
    if (s.x0 + kEps < px && px < s.x1 - kEps) {
      return away_dir;
    }
    const auto& pts = *wg.pts;
    const Point p{px, s.y};
    std::size_t v_idx = s.idx;
    std::size_t inside_idx = s.idx + 1;
    if (near_pt(pts[s.idx + 1], p)) {
      v_idx = s.idx + 1;
      inside_idx = s.idx;
    }
    if (v_idx == 0 || v_idx + 1 == pts.size()) {
      return 0;
    }
    const std::size_t other_idx =
        (inside_idx == v_idx + 1) ? (v_idx - 1) : (v_idx + 1);
    return OrthoDir(pts[v_idx], pts[other_idx]);
  };

  auto out_dir_vert = [&](const WireGeom& wg, const VertSeg& s, double py,
                          unsigned away_dir) -> unsigned {
    if (s.y0 + kEps < py && py < s.y1 - kEps) {
      return away_dir;
    }
    const auto& pts = *wg.pts;
    const Point p{s.x, py};
    std::size_t v_idx = s.idx;
    std::size_t inside_idx = s.idx + 1;
    if (near_pt(pts[s.idx + 1], p)) {
      v_idx = s.idx + 1;
      inside_idx = s.idx;
    }
    if (v_idx == 0 || v_idx + 1 == pts.size()) {
      return 0;
    }
    const std::size_t other_idx =
        (inside_idx == v_idx + 1) ? (v_idx - 1) : (v_idx + 1);
    return OrthoDir(pts[v_idx], pts[other_idx]);
  };

  std::vector<Point> raw_joints;
  std::vector<WireGeom> wires;
  for (std::size_t g_start = 0; g_start < valid_conns.size();) {
    const std::uint64_t group_key = valid_conns[g_start].key;
    std::size_t g_end = g_start + 1;
    while (g_end < valid_conns.size() && valid_conns[g_end].key == group_key) {
      ++g_end;
    }
    if (g_end - g_start < 2) {
      g_start = g_end;
      continue;
    }

    wires.clear();
    wires.reserve(g_end - g_start);
    for (std::size_t k = g_start; k < g_end; ++k) {
      WireGeom wg;
      wg.pts = valid_conns[k].pts;
      const auto& pts = *wg.pts;
      for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
        const Point& p0 = pts[i];
        const Point& p1 = pts[i + 1];
        if (std::abs(p0.y - p1.y) <= kEps && std::abs(p0.x - p1.x) > kEps) {
          wg.h_segs.push_back({0.5 * (p0.y + p1.y), std::min(p0.x, p1.x),
                               std::max(p0.x, p1.x), i});
        } else if (std::abs(p0.x - p1.x) <= kEps &&
                   std::abs(p0.y - p1.y) > kEps) {
          wg.v_segs.push_back({0.5 * (p0.x + p1.x), std::min(p0.y, p1.y),
                               std::max(p0.y, p1.y), i});
        }
      }
      wires.push_back(std::move(wg));
    }

    std::vector<Point> group_terminals;
    group_terminals.reserve(wires.size() * 2);
    for (const WireGeom& wg : wires) {
      if (wg.pts && wg.pts->size() >= 2) {
        group_terminals.push_back(wg.pts->front());
        group_terminals.push_back(wg.pts->back());
      }
    }

    // Collapse *exact* repetitions before terminal lookup. Approximate
    // equality is not transitive, so defer epsilon dedup to sorted output.
    std::unordered_set<Point, PointHash> candidates;
    auto push_joint = [&](Point p) { candidates.insert(p); };

    for (std::size_t i = 0; i < wires.size(); ++i) {
      for (std::size_t j = i + 1; j < wires.size(); ++j) {
        const WireGeom& wi = wires[i];
        const WireGeom& wj = wires[j];

        // 1. T-junctions: interior vertex of one wire strictly inside a
        //    segment of the other wire.
        auto check_vertices = [&](const WireGeom& src_w,
                                  const WireGeom& seg_w) {
          const auto& pts = *src_w.pts;
          for (std::size_t k = 1; k + 1 < pts.size(); ++k) {
            const Point p = pts[k];
            if (is_terminal(*seg_w.pts, p)) {
              continue;
            }
            bool hit = false;
            for (const auto& h : seg_w.h_segs) {
              if (std::abs(p.y - h.y) <= kEps && h.x0 + kEps < p.x &&
                  p.x < h.x1 - kEps) {
                hit = true;
                break;
              }
            }
            if (!hit) {
              for (const auto& v : seg_w.v_segs) {
                if (std::abs(p.x - v.x) <= kEps && v.y0 + kEps < p.y &&
                    p.y < v.y1 - kEps) {
                  hit = true;
                  break;
                }
              }
            }
            if (hit) {
              push_joint(p);
            }
          }
        };
        check_vertices(wi, wj);
        check_vertices(wj, wi);

        // 2. Shared collinear segment divergence endpoints.
        for (const auto& h1 : wi.h_segs) {
          for (const auto& h2 : wj.h_segs) {
            if (std::abs(h1.y - h2.y) > kEps) {
              continue;
            }
            const double ox0 = std::max(h1.x0, h2.x0);
            const double ox1 = std::min(h1.x1, h2.x1);
            if (ox1 - ox0 <= kEps) {
              continue;
            }
            const double my = 0.5 * (h1.y + h2.y);
            const unsigned d1_l = out_dir_horiz(wi, h1, ox0, kLeft);
            const unsigned d2_l = out_dir_horiz(wj, h2, ox0, kLeft);
            if (d1_l && d2_l && d1_l != d2_l) {
              push_joint({ox0, my});
            }
            const unsigned d1_r = out_dir_horiz(wi, h1, ox1, kRight);
            const unsigned d2_r = out_dir_horiz(wj, h2, ox1, kRight);
            if (d1_r && d2_r && d1_r != d2_r) {
              push_joint({ox1, my});
            }
          }
        }
        for (const auto& v1 : wi.v_segs) {
          for (const auto& v2 : wj.v_segs) {
            if (std::abs(v1.x - v2.x) > kEps) {
              continue;
            }
            const double oy0 = std::max(v1.y0, v2.y0);
            const double oy1 = std::min(v1.y1, v2.y1);
            if (oy1 - oy0 <= kEps) {
              continue;
            }
            const double mx = 0.5 * (v1.x + v2.x);
            const unsigned d1_u = out_dir_vert(wi, v1, oy0, kUp);
            const unsigned d2_u = out_dir_vert(wj, v2, oy0, kUp);
            if (d1_u && d2_u && d1_u != d2_u) {
              push_joint({mx, oy0});
            }
            const unsigned d1_d = out_dir_vert(wi, v1, oy1, kDown);
            const unsigned d2_d = out_dir_vert(wj, v2, oy1, kDown);
            if (d1_d && d2_d && d1_d != d2_d) {
              push_joint({mx, oy1});
            }
          }
        }

        // 3. Same-net orthogonal interior crossings.
        auto check_crossings = [&](const WireGeom& hw, const WireGeom& vw) {
          for (const auto& h : hw.h_segs) {
            for (const auto& v : vw.v_segs) {
              if (h.x0 + kEps < v.x && v.x < h.x1 - kEps && v.y0 + kEps < h.y &&
                  h.y < v.y1 - kEps) {
                const Point cross{v.x, h.y};
                if (!is_terminal(*hw.pts, cross) &&
                    !is_terminal(*vw.pts, cross)) {
                  push_joint(cross);
                }
              }
            }
          }
        };
        check_crossings(wi, wj);
        check_crossings(wj, wi);
      }
    }
    AppendNonTerminals(candidates, &group_terminals, &raw_joints);
    g_start = g_end;
  }

  if (raw_joints.empty()) {
    return {};
  }
  std::sort(raw_joints.begin(), raw_joints.end(), ByPosition);
  std::vector<Point> out;
  out.reserve(raw_joints.size());
  std::multiset<double> active;
  std::size_t first = 0;
  for (Point p : raw_joints) {
    while (first < out.size() && p.x - out[first].x > kEps) {
      active.erase(active.find(out[first++].y));
    }
    if (!NearY(active, p.y)) {
      out.push_back(p);
      active.insert(p.y);
    }
  }
  return out;
}

}  // namespace localroute
