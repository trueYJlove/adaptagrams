// T-junction and branch solder-joint detection across same-net or
// equipotential orthogonal routes.
// See docs/guide/05_routing_astar_solver.md

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <iterator>
#include <map>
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

using Candidates = std::unordered_set<Point, PointHash>;

// A segment is oriented from lo to hi regardless of route traversal. At either
// end remember the direction in which the wire leaves the shared interval.
struct Segment {
  double lo;
  double hi;
  double line;
  Id wire;
  unsigned at_lo;
  unsigned at_hi;
  bool reversed;
};

struct Vertex {
  Point point;
  Id wire;
};

// The same axis swap maps a world point back to (along, line).
Point Position(bool vertical, double along, double line) {
  return vertical ? Point{line, along} : Point{along, line};
}

// Bounded direct scans avoid allocating sweep events on ordinary small nets.
// Cut over on segment count (not wire count); even one long polyline can
// contain many active intervals.
constexpr std::size_t kDirectLimit = 32;

bool StrictlyInside(const Segment& s, double q) {
  return s.lo + kEps < q && q < s.hi - kEps;
}

// q is the start of a non-degenerate overlap, so it cannot be within eps
// of s.hi. Outside the strict interior, take the direction at the original
// second vertex if it is near q, otherwise at the original first vertex.
unsigned Departure(const Segment& s, double q, unsigned away) {
  if (StrictlyInside(s, q)) return away;
  return s.reversed && q - s.lo > kEps ? s.at_hi : s.at_lo;
}

// Keep one bucket per *exact* line. Overlaid trunks in a bucket can answer
// "is there another wire?" without walking all of their owners. Duplicate
// segments of one wire are not a joint, and expire independently.
using ActiveLines = std::map<double, std::multiset<Id>>;

void Update(ActiveLines& active, double line, Id wire, bool enter) {
  if (enter) {
    active[line].insert(wire);
  } else {
    const auto it = active.find(line);
    it->second.erase(it->second.find(wire));
    if (it->second.empty()) active.erase(it);
  }
}

bool HasOther(const std::multiset<Id>& owners, Id wire) {
  return *owners.begin() != wire || *owners.rbegin() != wire;
}

// Do not form rounded line +/- eps keys, or quantize distinct lines together.
template <class Visit>
void VisitNearby(const ActiveLines& active, double line, Id wire, Visit visit) {
  auto it = active.lower_bound(line);
  while (it != active.begin() && line - std::prev(it)->first <= kEps) --it;
  for (; it != active.end() && it->first - line <= kEps; ++it) {
    if (HasOther(it->second, wire)) visit(it->first);
  }
}

// Sweep the strict interiors of parallel segments. Query each interior
// vertex in both orientations (T), and each orthogonal segment just once (+).
// Terminals are filtered for the whole net by AppendNonTerminals.
void FindInteriorJoints(const std::vector<Segment>& segments,
                        const std::vector<Segment>& perpendicular,
                        const std::vector<Vertex>& vertices, bool vertical,
                        bool detect_crossings, Candidates& joints) {
  if (segments.empty()) return;
  if (segments.size() <= kDirectLimit) {
    for (const auto& s : segments) {
      for (const auto& v : vertices) {
        const auto q = Position(vertical, v.point.x, v.point.y);
        if (s.wire != v.wire && std::abs(q.y - s.line) <= kEps &&
            StrictlyInside(s, q.x)) {
          joints.insert(v.point);
        }
      }
      if (!vertical && detect_crossings) {
        for (const auto& t : perpendicular) {
          if (s.wire != t.wire && StrictlyInside(s, t.line) &&
              StrictlyInside(t, s.line)) {
            joints.insert({t.line, s.line});
          }
        }
      }
    }
    return;
  }
  // A query at either endpoint of the open interval must miss the segment.
  enum Kind { kLeave, kVertex, kCross, kEnter };
  struct Event {
    double at;
    double low;
    double high;
    Id wire;
    Kind kind;
  };
  std::vector<Event> events;
  events.reserve(2 * segments.size() + vertices.size() +
                 (!vertical && detect_crossings ? perpendicular.size() : 0));
  for (const Segment& s : segments) {
    if (s.lo + kEps >= s.hi - kEps) continue;
    events.push_back({s.lo + kEps, s.line, s.line, s.wire, kEnter});
    events.push_back({s.hi - kEps, s.line, s.line, s.wire, kLeave});
  }
  for (const auto& v : vertices) {
    const auto q = Position(vertical, v.point.x, v.point.y);
    events.push_back({q.x, q.y, q.y, v.wire, kVertex});
  }
  if (!vertical && detect_crossings) {
    for (const Segment& s : perpendicular)
      events.push_back({s.line, s.lo + kEps, s.hi - kEps, s.wire, kCross});
  }
  std::sort(events.begin(), events.end(), [](const Event& a, const Event& b) {
    return a.at != b.at ? a.at < b.at : a.kind < b.kind;
  });
  ActiveLines active;
  for (const auto& e : events) {
    if (e.kind == kVertex) {
      VisitNearby(active, e.low, e.wire, [&](double) {
        joints.insert(Position(vertical, e.at, e.low));
      });
    } else if (e.kind == kCross) {
      for (auto it = active.upper_bound(e.low);
           it != active.end() && it->first < e.high; ++it) {
        if (HasOther(it->second, e.wire)) joints.insert({e.at, it->first});
      }
    } else {
      Update(active, e.low, e.wire, e.kind == kEnter);
    }
  }
}

// The start of an overlap is the later start q. Sweep the mirrored segments
// too, to find the other end of each overlap. At q, every earlier segment t
// with t.hi - q > eps contributes just one departure direction; equal starts
// see each other. Group by direction AND line, never by approximate equality.
void FindDivergences(std::vector<Segment>& segments, bool vertical, bool mirror,
                     Candidates& joints) {
  if (segments.size() < 2) return;
  if (mirror) {
    for (auto& s : segments) {
      s = {-s.hi, -s.lo, s.line, s.wire, s.at_hi, s.at_lo, !s.reversed};
    }
  }
  const unsigned away =
      vertical ? (mirror ? kDown : kUp) : (mirror ? kRight : kLeft);
  auto record = [&](const Segment& s, double line) {
    joints.insert(
        Position(vertical, mirror ? -s.lo : s.lo, (s.line + line) * 0.5));
  };
  if (segments.size() <= kDirectLimit) {
    for (const auto& s : segments) {
      if (!s.at_lo) continue;
      for (const auto& t : segments) {
        if (s.wire == t.wire || s.lo < t.lo || t.hi - s.lo <= kEps ||
            std::abs(s.line - t.line) > kEps)
          continue;
        const unsigned dir = Departure(t, s.lo, away);
        if (dir && dir != s.at_lo) record(s, t.line);
      }
    }
    return;
  }
  std::vector<double> starts;
  for (const auto& s : segments) {
    if (s.at_lo != 0) starts.push_back(s.lo);
  }
  if (starts.empty()) return;
  std::sort(starts.begin(), starts.end());
  starts.erase(std::unique(starts.begin(), starts.end()), starts.end());
  struct Event {
    std::size_t step;
    const Segment* segment;
    unsigned direction;  // 0 is a query.
    bool enter;
  };
  std::vector<Event> events;
  events.reserve(4 * segments.size());
  for (const auto& s : segments) {
    const auto begin = std::lower_bound(starts.begin(), starts.end(), s.lo);
    if (s.at_lo)
      events.push_back({std::size_t(begin - starts.begin()), &s, 0, false});
    // Use the original strict inequalities. At a tolerance boundary,
    // (b - q > eps) and (q < b - eps) can disagree after rounding.
    const auto end = std::partition_point(
        begin, starts.end(), [&](double q) { return s.hi - q > kEps; });
    if (begin == end) continue;
    const auto inner_begin = std::upper_bound(begin, end, s.lo + kEps);
    const auto inner_end = std::lower_bound(inner_begin, end, s.hi - kEps);
    const auto near_end = std::partition_point(
        begin, end, [&](double q) { return q - s.lo <= kEps; });
    // These are exactly the breakpoints of Departure on [begin,end).
    // The three comparisons may disagree on their boundary by one ULP.
    std::array cuts{begin, inner_begin, near_end, inner_end, end};
    std::sort(cuts.begin() + 1, cuts.end() - 1);
    for (std::size_t i = 1; i < cuts.size(); ++i) {
      const auto from = cuts[i - 1];
      const auto to = cuts[i];
      if (from >= to) continue;
      const unsigned dir = Departure(s, *from, away);
      if (!dir) continue;
      events.push_back({std::size_t(from - starts.begin()), &s, dir, true});
      events.push_back({std::size_t(to - starts.begin()), &s, dir, false});
    }
  }
  // Apply both insertions and removals before any query at this step.
  std::sort(events.begin(), events.end(), [](const Event& a, const Event& b) {
    return a.step != b.step ? a.step < b.step : a.direction > b.direction;
  });
  std::array<ActiveLines, kRight + 1> active;
  for (const auto& e : events) {
    const auto& s = *e.segment;
    if (e.direction) {
      Update(active[e.direction], s.line, s.wire, e.enter);
      continue;
    }
    for (unsigned dir : {kLeft, kRight, kUp, kDown}) {
      if (dir == s.at_lo) continue;
      VisitNearby(active[dir], s.line, s.wire,
                  [&](double line) { record(s, line); });
    }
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
    bool is_custom = false;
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
    bool is_custom = false;
    std::uint64_t key = (static_cast<std::uint64_t>(c.src) << 32) | c.sp;
    if (conn_net_ids) {
      const auto nit = conn_net_ids->find(cid);
      if (nit != conn_net_ids->end()) {
        is_custom = true;
        key = nit->second;
      }
    }
    valid_conns.push_back({is_custom, key, cid, &rit->second.points});
  }
  if (valid_conns.size() < 2) {
    return {};
  }
  std::sort(valid_conns.begin(), valid_conns.end(),
            [](const NetConn& a, const NetConn& b) {
              if (a.is_custom != b.is_custom) return a.is_custom < b.is_custom;
              return a.key != b.key ? a.key < b.key : a.cid < b.cid;
            });

  std::vector<Point> raw_joints;
  std::vector<Segment> horizontal, vertical;
  std::vector<Vertex> vertices;
  for (std::size_t g_start = 0; g_start < valid_conns.size();) {
    const bool group_is_custom = valid_conns[g_start].is_custom;
    const std::uint64_t group_key = valid_conns[g_start].key;
    std::size_t g_end = g_start + 1;
    while (g_end < valid_conns.size() &&
           valid_conns[g_end].is_custom == group_is_custom &&
           valid_conns[g_end].key == group_key) {
      ++g_end;
    }
    if (g_end - g_start < 2) {
      g_start = g_end;
      continue;
    }

    horizontal.clear();
    vertical.clear();
    vertices.clear();
    std::vector<Point> group_terminals;
    group_terminals.reserve(2 * (g_end - g_start));
    for (std::size_t k = g_start; k < g_end; ++k) {
      const auto& pts = *valid_conns[k].pts;
      const Id wire = valid_conns[k].cid;
      group_terminals.push_back(pts.front());
      group_terminals.push_back(pts.back());
      for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
        const auto a = pts[i];
        const auto b = pts[i + 1];
        if (i) vertices.push_back({a, wire});
        const bool dx = std::abs(a.x - b.x) > kEps;
        const bool dy = std::abs(a.y - b.y) > kEps;
        if (dx == dy) continue;
        auto add = [&](std::vector<Segment>& segments, double start, double end,
                       double line) {
          unsigned first = i ? OrthoDir(a, pts[i - 1]) : 0;
          unsigned last = i + 2 < pts.size() ? OrthoDir(b, pts[i + 2]) : 0;
          if (start > end) std::swap(first, last);
          segments.push_back({std::min(start, end), std::max(start, end), line,
                              wire, first, last, start > end});
        };
        if (dx)
          add(horizontal, a.x, b.x, 0.5 * (a.y + b.y));
        else
          add(vertical, a.y, b.y, 0.5 * (a.x + b.x));
      }
    }

    Candidates candidates;
    // Control-flow nets grouped by (src, sp) are directed branch trees: a '+'
    // crossing between sibling branches is NOT a solder junction. Keep '+'
    // junction semantics only for explicit custom/equipotential nets.
    const bool detect_crossings = group_is_custom;
    FindInteriorJoints(horizontal, vertical, vertices, false, detect_crossings,
                       candidates);
    FindInteriorJoints(vertical, horizontal, vertices, true, detect_crossings,
                       candidates);
    for (bool mirror : {false, true}) {
      FindDivergences(horizontal, false, mirror, candidates);
      FindDivergences(vertical, true, mirror, candidates);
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
