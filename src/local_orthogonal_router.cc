// Implementation of LocalOrthogonalRouter: mutation tracking, A* dispatch,
// channel nudging integration, and stub/clearance-aware route validation.
// See docs/guide/05_routing_astar_solver.md

#include "localroute/local_orthogonal_router.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <set>
#include <stdexcept>
#include <tuple>
#include <utility>

#include "channel_nudger.h"
#include "geometry_utils.h"
#include "parallel_for.h"

namespace localroute {
namespace {

using Clock = std::chrono::steady_clock;

struct Stopwatch {
  double* total;
  Clock::time_point start;

  explicit Stopwatch(double* out)
      : total(out), start(out ? Clock::now() : Clock::time_point()) {}

  ~Stopwatch() {
    if (total) {
      *total += std::chrono::duration<double, std::milli>(Clock::now() - start)
                    .count();
    }
  }
};

std::vector<Point> Elbow(Point a, Point b, bool horizontal) {
  if (a == b) {
    return {a};
  }
  if (a.x == b.x || a.y == b.y) {
    return {a, b};
  }
  return {a, horizontal ? Point{b.x, a.y} : Point{a.x, b.y}, b};
}

std::set<Id> ValidatePins(const std::vector<Pin>& pins) {
  std::set<Id> seen;
  for (const auto& p : pins) {
    if (!p.id || p.id == 2147483647u ||
        !(p.x >= 0.0 && p.x <= 1.0 && p.y >= 0.0 && p.y <= 1.0) || !p.dirs ||
        (p.dirs & ~15u) || !seen.insert(p.id).second) {
      throw std::invalid_argument("invalid pin");
    }
  }
  return seen;
}

std::vector<Point> CompactFallback(Point a, Point b, const Pin& sp,
                                   const Pin& dp) {
  if (a == b) {
    return {a, b};
  }
  const unsigned sd = PrimaryPinDir(sp.dirs);
  const unsigned dd = PrimaryPinDir(dp.dirs);
  if (a.x == b.x || a.y == b.y) {
    return {a, b};
  }
  if ((sd & (kLeft | kRight)) && (dd & (kLeft | kRight))) {
    const double mid_x = (a.x + b.x) * 0.5;
    return SimplifyOrtho({a, {mid_x, a.y}, {mid_x, b.y}, b});
  }
  if ((sd & (kUp | kDown)) && (dd & (kUp | kDown))) {
    const double mid_y = (a.y + b.y) * 0.5;
    return SimplifyOrtho({a, {a.x, mid_y}, {b.x, mid_y}, b});
  }
  return Elbow(a, b, (sd & (kLeft | kRight)) != 0);
}

double ComputeTerminalBufferFromIndex(
    const SpatialGridIndex& index, const std::unordered_map<Id, Block>& blocks,
    const Conn& c, Point pin_pt, double base_buffer) {
  return ComputeTerminalBufGeneric(
      [&](Rect box, auto&& fn) {
        for (Id id : index.Query(box)) {
          if (!fn(id, blocks.at(id).rect)) {
            return false;
          }
        }
        return true;
      },
      c.src, c.dst, pin_pt, base_buffer);
}

std::vector<Point> MakeOuterLoopFallback(Point a, Point b, const Block& src,
                                         const Block& dst, const Pin& sp,
                                         const Pin& dp, const Config& cfg) {
  if (a == b) {
    return {a, b};
  }
  const unsigned sd = PrimaryPinDir(sp.dirs);
  const unsigned dd = PrimaryPinDir(dp.dirs);

  // Close/flush forward-facing aligned terminals connect directly in 2 points
  // when strictly collinear; sub-millipixel offsets remain strictly orthogonal.
  auto try_flush_z = [&](double a_perp, double b_perp, double a_axis,
                         double b_axis, bool horiz) -> std::vector<Point> {
    if (std::abs(a_perp - b_perp) > 1e-3) {
      return {};
    }
    const unsigned pos_dir = horiz ? kRight : kDown;
    const unsigned neg_dir = horiz ? kLeft : kUp;
    const bool aligned =
        (sd == pos_dir && dd == neg_dir && b_axis >= a_axis - 1e-6) ||
        (sd == neg_dir && dd == pos_dir && b_axis <= a_axis + 1e-6);
    if (!aligned) {
      return {};
    }
    if (a_perp == b_perp) {
      return {a, b};
    }
    const double mid = 0.5 * (a_axis + b_axis);
    return horiz ? SimplifyOrtho({a, {mid, a.y}, {mid, b.y}, b})
                 : SimplifyOrtho({a, {a.x, mid}, {b.x, mid}, b});
  };
  if (auto flush = try_flush_z(a.y, b.y, a.x, b.x, true); !flush.empty()) {
    return flush;
  }
  if (auto flush = try_flush_z(a.x, b.x, a.y, b.y, false); !flush.empty()) {
    return flush;
  }

  // Only emit the 5-segment outer loop when src and dst actually overlap or
  // touch within buffer clearance; otherwise keep a compact L/Z fallback.
  if (!src.rect.Pad(cfg.buffer).Intersects(dst.rect.Pad(cfg.buffer))) {
    return CompactFallback(a, b, sp, dp);
  }

  const Rect u{
      std::min(src.rect.l, dst.rect.l), std::min(src.rect.t, dst.rect.t),
      std::max(src.rect.r, dst.rect.r), std::max(src.rect.b, dst.rect.b)};
  const double margin = std::max(cfg.buffer * 2.5, 20.0);

  const bool src_horiz = (sd & (kLeft | kRight)) != 0;
  const bool dst_horiz = (dd & (kLeft | kRight)) != 0;
  auto outer_x = [&](unsigned dir) {
    return (dir == kRight) ? (u.r + margin) : (u.l - margin);
  };
  auto outer_y = [&](unsigned dir) {
    return (dir == kDown) ? (u.b + margin) : (u.t - margin);
  };

  if (src_horiz == dst_horiz) {
    auto pick_rail = [&](double lo, double hi, double p0, double p1) {
      const double mid = 0.5 * (p0 + p1);
      return (std::abs(mid - lo) <= std::abs(hi - mid)) ? lo : hi;
    };
    if (src_horiz) {
      const double x_out = outer_x(sd);
      const double x_in = outer_x(dd);
      const double y_rail = pick_rail(u.t - margin, u.b + margin, a.y, b.y);
      return SimplifyOrtho(
          {a, {x_out, a.y}, {x_out, y_rail}, {x_in, y_rail}, {x_in, b.y}, b});
    }
    const double y_out = outer_y(sd);
    const double y_in = outer_y(dd);
    const double x_rail = pick_rail(u.l - margin, u.r + margin, a.x, b.x);
    return SimplifyOrtho(
        {a, {a.x, y_out}, {x_rail, y_out}, {x_rail, y_in}, {b.x, y_in}, b});
  }
  if (src_horiz) {
    const double x_out = outer_x(sd);
    const double y_in = outer_y(dd);
    return SimplifyOrtho({a, {x_out, a.y}, {x_out, y_in}, {b.x, y_in}, b});
  }
  const double y_out = outer_y(sd);
  const double x_in = outer_x(dd);
  return SimplifyOrtho({a, {a.x, y_out}, {x_in, y_out}, {x_in, b.y}, b});
}

bool RouteOverlapsOccupied(const std::vector<Point>& pts,
                           const std::vector<OccupiedSegment>& occupied,
                           double match_eps) {
  for (std::size_t j = 1; j < pts.size(); ++j) {
    for (const auto& occ : occupied) {
      if (OrthoSegmentsCollinearOverlap(pts[j - 1], pts[j], occ.u, occ.v,
                                        match_eps, 1e-3)) {
        return true;
      }
    }
  }
  return false;
}

bool SameNet(Id a_id, const Conn& a, Id b_id, const Conn& b,
             const std::unordered_map<Id, std::uint64_t>* net_ids) {
  if (net_ids && !net_ids->empty()) {
    const auto ia = net_ids->find(a_id);
    const auto ib = net_ids->find(b_id);
    if (ia != net_ids->end() && ib != net_ids->end()) {
      return ia->second == ib->second;
    }
    if (ia != net_ids->end() || ib != net_ids->end()) {
      return false;
    }
  }
  return a.src == b.src && a.sp == b.sp;
}

std::vector<OccupiedSegment> CollectOccupiedForBlocks(
    const Conn& target, const std::vector<Id>& block_ids,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, std::vector<Id>>& adjacent,
    const std::unordered_map<Id, Route>& routes, std::size_t max_segments,
    const std::unordered_map<Id, std::uint64_t>* net_ids = nullptr) {
  std::vector<Id> cand_conns;
  cand_conns.reserve(block_ids.size() * 4);
  for (Id bid : block_ids) {
    const auto ait = adjacent.find(bid);
    if (ait != adjacent.end()) {
      cand_conns.insert(cand_conns.end(), ait->second.begin(),
                        ait->second.end());
    }
  }
  std::sort(cand_conns.begin(), cand_conns.end());
  cand_conns.erase(std::unique(cand_conns.begin(), cand_conns.end()),
                   cand_conns.end());

  std::vector<OccupiedSegment> out;
  out.reserve(std::min<std::size_t>(max_segments, cand_conns.size() * 3));
  for (Id cid : cand_conns) {
    if (cid == target.id) {
      continue;
    }
    const auto cit = conns.find(cid);
    if (cit == conns.end()) {
      continue;
    }
    const Conn& other = cit->second;
    if (SameNet(target.id, target, cid, other, net_ids)) {
      continue;
    }
    const auto rit = routes.find(cid);
    if (rit == routes.end() || rit->second.status != Status::kValid ||
        rit->second.points.size() < 2) {
      continue;
    }
    const auto& pts = rit->second.points;
    for (std::size_t j = 1; j < pts.size(); ++j) {
      if (pts[j - 1] == pts[j]) {
        continue;
      }
      out.push_back({pts[j - 1], pts[j], other.src, other.sp});
      if (out.size() >= max_segments) {
        return out;
      }
    }
  }
  return out;
}

bool DstStubOk(const std::vector<Point>& p, double min_dst_stub) {
  if (min_dst_stub <= 0.0 || p.size() <= 2) {
    return true;
  }
  const Point& u = p[p.size() - 2];
  const Point& v = p.back();
  return std::abs(v.x - u.x) + std::abs(v.y - u.y) >= min_dst_stub - 1e-6;
}

}  // namespace

LocalOrthogonalRouter::LocalOrthogonalRouter(
    Config cfg, std::shared_ptr<const LocalRouteSolver> solver)
    : cfg_(cfg),
      index_(cfg.cell),
      solver_(solver ? std::move(solver) : LazyHananAStarSolver()) {
  if (!(cfg.cell >= 1.0 && cfg.padding > 0.0 && cfg.padding <= 1e5 &&
        cfg.buffer >= 0.0 && cfg.buffer <= 1e4 &&
        Config::IsValidStubLength(cfg.pin_stub) &&
        Config::IsValidStubLength(cfg.min_dst_stub) &&
        std::isfinite(cfg.tight_clearance) && cfg.tight_clearance >= 0.0 &&
        std::isfinite(cfg.min_track_gap) && cfg.min_track_gap > 0.0 &&
        cfg.penalty > 0.0 && std::isfinite(cfg.penalty) &&
        cfg.nudge_distance > 0.0 && std::isfinite(cfg.nudge_distance) &&
        std::isfinite(cfg.max_nudge_distance) &&
        cfg.max_nudge_distance >= cfg.nudge_distance &&
        cfg.wire_overlap_penalty >= 0.0 &&
        std::isfinite(cfg.wire_overlap_penalty) && cfg.budget >= 2 &&
        cfg.retries <= 8)) {
    throw std::invalid_argument("invalid local router config");
  }
}

void LocalOrthogonalRouter::AddBlock(Block block) {
  CheckBlockBox(block.rect);
  (void)ValidatePins(block.pins);
  index_.Insert(block.id, block.rect);
  const Id id = block.id;
  blocks_.emplace(id, std::move(block));
}

void LocalOrthogonalRouter::AddConnector(Conn conn) {
  (void)FindPinOrThrow(blocks_.at(conn.src), conn.sp);
  (void)FindPinOrThrow(blocks_.at(conn.dst), conn.dp);
  if (!conns_.emplace(conn.id, conn).second) {
    throw std::invalid_argument("duplicate connector");
  }
  adjacent_[conn.src].push_back(conn.id);
  if (conn.src != conn.dst) {
    adjacent_[conn.dst].push_back(conn.id);
  }
}

void LocalOrthogonalRouter::RemoveConnector(Id id) {
  const Conn c = conns_.at(id);
  auto unlink = [&](Id k) {
    auto& v = adjacent_.at(k);
    v.erase(std::find(v.begin(), v.end(), id));
  };
  unlink(c.src);
  if (c.src != c.dst) {
    unlink(c.dst);
  }
  routes_.erase(id);
  dirty_.erase(id);
  equipotential_net_ids_.erase(id);
  tight_nudged_conns_.erase(id);
  conns_.erase(id);
}

void LocalOrthogonalRouter::RemoveBlock(Id id) {
  (void)blocks_.at(id);
  const auto ids = adjacent_[id];
  for (Id c : ids) {
    RemoveConnector(c);
  }
  adjacent_.erase(id);
  index_.Remove(id);
  blocks_.erase(id);
}

void LocalOrthogonalRouter::CheckLayoutUpdates(
    const std::vector<std::pair<Id, Rect>>& moves,
    const std::vector<std::pair<Id, std::vector<Pin>>>& pin_updates) const {
  for (const auto& move : moves) {
    if (blocks_.count(move.first)) {
      CheckBlockBox(move.second);
      index_.Check(move.second);
    }
  }
  for (const auto& update : pin_updates) {
    if (blocks_.count(update.first)) {
      (void)ValidatePins(update.second);
    }
  }
}

void LocalOrthogonalRouter::MoveBlocksBatch(
    const std::vector<std::pair<Id, Rect>>& moves) {
  for (const auto& m : moves) {
    (void)blocks_.at(m.first);
    CheckBlockBox(m.second);
    index_.Check(m.second);
  }
  for (const auto& m : moves) {
    index_.Update(m.first, m.second);
    blocks_.at(m.first).rect = m.second;
  }
  for (const auto& m : moves) {
    const auto it = adjacent_.find(m.first);
    if (it != adjacent_.end()) {
      for (Id id : it->second) {
        Mark(id);
      }
    }
  }
}

void LocalOrthogonalRouter::MoveBlock(Id id, double dx, double dy) {
  const Rect a = block(id).rect;
  MoveBlocksBatch({{id, {a.l + dx, a.t + dy, a.r + dx, a.b + dy}}});
}

void LocalOrthogonalRouter::set_enable_channel_nudging(bool enabled) {
  cfg_.enable_channel_nudging = enabled;
}

void LocalOrthogonalRouter::set_stub_lengths(double pin_stub,
                                             double min_dst_stub) {
  if (!Config::IsValidStubLength(pin_stub) ||
      !Config::IsValidStubLength(min_dst_stub)) {
    throw std::invalid_argument("stub lengths must be in [0, 10000]");
  }
  cfg_.pin_stub = pin_stub;
  cfg_.min_dst_stub = min_dst_stub;
}

void LocalOrthogonalRouter::SetEquipotentialNetIds(
    std::unordered_map<Id, std::uint64_t> net_ids) {
  equipotential_net_ids_ = std::move(net_ids);
}

std::vector<Id> LocalOrthogonalRouter::ApplyChannelNudging(
    const std::vector<Id>& mutable_conns, bool full_graph, bool allow_detour,
    const std::atomic<bool>* stop) {
  const bool do_detour = full_graph || allow_detour;
  const std::size_t max_clusters =
      full_graph ? (blocks_.size() <= 256 ? 32 : 8) : 4;
  std::vector<std::vector<Id>> clusters;
  std::unordered_set<Id> tight_committed;
  std::vector<Id> changed = ChannelNudger::Nudge(
      this, mutable_conns, full_graph, do_detour ? &clusters : nullptr,
      &tight_committed, stop, max_clusters);
  if (stop && *stop) return {};
  for (Id cid : changed) {
    if (!tight_committed.count(cid)) {
      tight_nudged_conns_.erase(cid);
    }
  }
  for (Id cid : tight_committed) {
    tight_nudged_conns_.insert(cid);
  }
  if (!do_detour || clusters.empty()) {
    return changed;
  }

  auto route_metrics = [](const std::vector<Point>& pts, double* len_out,
                          std::size_t* bends_out) {
    double len = 0.0;
    for (std::size_t j = 1; j < pts.size(); ++j) {
      len +=
          std::abs(pts[j].x - pts[j - 1].x) + std::abs(pts[j].y - pts[j - 1].y);
    }
    *len_out = len;
    *bends_out = pts.size() >= 2 ? pts.size() - 2 : 0;
  };

  std::vector<Id> renudge_seeds;
  const std::size_t max_cands_per_cluster =
      (full_graph && blocks_.size() <= 256) ? 4 : 2;
  for (std::size_t ci = 0; ci < clusters.size(); ++ci) {
    const std::vector<Id>& cluster = clusters[ci];
    if (ci >= max_clusters) {
      renudge_seeds.insert(renudge_seeds.end(), cluster.begin(), cluster.end());
      continue;
    }
    bool has_best = false;
    Id best_cid = 0;
    double best_score = 0.0;
    Route best_route;

    std::size_t tried = 0;
    for (Id cid : cluster) {
      if (stop && *stop) return {};
      if (tried >= max_cands_per_cluster) {
        break;
      }
      const auto rit_orig = routes_.find(cid);
      if (rit_orig == routes_.end() || rit_orig->second.user_modified ||
          rit_orig->second.status != Status::kValid) {
        continue;
      }
      ++tried;
      double orig_len = 0.0;
      std::size_t orig_bends = 0;
      route_metrics(rit_orig->second.points, &orig_len, &orig_bends);

      std::vector<OccupiedSegment> cluster_occ;
      const Rect route_box = RouteBounds(rit_orig->second.points);
      const bool box_init = !rit_orig->second.points.empty();
      const Conn& target = conns_.at(cid);
      for (Id other_cid : cluster) {
        if (other_cid == cid) {
          continue;
        }
        const auto cit = conns_.find(other_cid);
        if (cit == conns_.end() || SameNet(cid, target, other_cid, cit->second,
                                           &equipotential_net_ids_)) {
          continue;
        }
        const auto rit = routes_.find(other_cid);
        if (rit == routes_.end() || rit->second.status != Status::kValid ||
            rit->second.points.size() < 2) {
          continue;
        }
        const Conn& other = cit->second;
        const auto& pts = rit->second.points;
        for (std::size_t j = 1; j < pts.size(); ++j) {
          if (!(pts[j - 1] == pts[j])) {
            cluster_occ.push_back({pts[j - 1], pts[j], other.src, other.sp});
          }
        }
      }
      if (cluster_occ.empty()) {
        continue;
      }

      std::vector<OccupiedSegment> full_occ = cluster_occ;
      if (box_init) {
        const std::vector<Id> nearby_blocks =
            index_.Query(route_box.Pad(cfg_.nudge_distance + cfg_.buffer));
        const std::vector<OccupiedSegment> neighbor_occ =
            CollectOccupiedForBlocks(target, nearby_blocks, conns_, adjacent_,
                                     routes_, 16, &equipotential_net_ids_);
        full_occ.insert(full_occ.end(), neighbor_occ.begin(),
                        neighbor_occ.end());
      }

      double best_detour_len = 0.0;
      std::size_t best_detour_bends = 0;
      auto try_detour = [&](const std::vector<OccupiedSegment>& occ) -> Route {
        Route r = SolveOne(target, /*settled=*/false,
                           /*force_auto_route=*/false, &occ);
        if (r.status != Status::kValid) {
          return {};
        }
        route_metrics(r.points, &best_detour_len, &best_detour_bends);
        if (best_detour_len > 2.0 * orig_len + 400.0) {
          return {};
        }
        return r;
      };

      Route r = try_detour(full_occ);
      if (stop && *stop) return {};
      if (r.status != Status::kValid && full_occ.size() > cluster_occ.size()) {
        r = try_detour(cluster_occ);
      }
      if (r.status != Status::kValid) {
        continue;
      }
      const double score =
          best_detour_len +
          static_cast<double>(best_detour_bends) * cfg_.penalty;
      if (!has_best || score < best_score - 1e-6 ||
          (std::abs(score - best_score) <= 1e-6 && cid < best_cid)) {
        has_best = true;
        best_cid = cid;
        best_score = score;
        best_route = std::move(r);
      }
    }

    if (has_best) {
      Publish(best_cid, std::move(best_route));
      changed.push_back(best_cid);
    }
    renudge_seeds.insert(renudge_seeds.end(), cluster.begin(), cluster.end());
  }

  if (!renudge_seeds.empty()) {
    std::sort(renudge_seeds.begin(), renudge_seeds.end());
    renudge_seeds.erase(std::unique(renudge_seeds.begin(), renudge_seeds.end()),
                        renudge_seeds.end());
    std::unordered_set<Id> renudge_tight;
    std::vector<Id> renudged =
        ChannelNudger::Nudge(this, renudge_seeds, /*full_graph=*/false, nullptr,
                             &renudge_tight, stop);
    for (Id cid : renudged) {
      if (!renudge_tight.count(cid)) {
        tight_nudged_conns_.erase(cid);
      }
    }
    for (Id cid : renudge_tight) {
      tight_nudged_conns_.insert(cid);
    }
    changed.insert(changed.end(), renudged.begin(), renudged.end());
  }
  std::sort(changed.begin(), changed.end());
  changed.erase(std::unique(changed.begin(), changed.end()), changed.end());
  return changed;
}

// Full router-aware polyline validation and simplification. Extends the generic
// ValidateAndSimplifyOrthoRoute() template in geometry_utils.h with facing-pin
// eff_min_dst_stub checks, StubAwareObstacleBuffer(), and optional
// third_party_clearance relaxation (used when committing tight-corridor
// nudges).
bool LocalOrthogonalRouter::ValidateAndSimplifyRoute(
    const Conn& c, std::vector<Point>* points,
    double third_party_clearance) const {
  if (!points) {
    return false;
  }
  const auto& src = blocks_.at(c.src);
  const auto& dst = blocks_.at(c.dst);
  const Pin sp = FindPinOrThrow(src, c.sp);
  const Pin dp = FindPinOrThrow(dst, c.dp);
  const Point a = PinPosition(src.rect, sp);
  const Point b = PinPosition(dst.rect, dp);
  const double base_src_buf =
      ComputeTerminalBufferFromIndex(index_, blocks_, c, a, cfg_.buffer);
  const double base_dst_buf =
      ComputeTerminalBufferFromIndex(index_, blocks_, c, b, cfg_.buffer);
  const FacingTerminalTuning tuning = ComputeFacingTerminalTuning(
      cfg_, c.src, src.rect, sp.dirs, c.dst, dst.rect, dp.dirs, base_src_buf,
      base_dst_buf);
  const double src_buf = tuning.src_buf;
  const double dst_buf = tuning.dst_buf;
  const double eff_min_dst_stub = tuning.eff_min_dst_stub;
  const Rect aa = src.rect.Pad(src_buf);
  const Rect bb = dst.rect.Pad(dst_buf);

  auto& p = *points;
  if (!std::all_of(p.begin(), p.end(), FinitePt)) {
    return false;
  }
  SimplifyOrthoPoints(&p);

  if (p.size() < 2 || !(p.front() == a && p.back() == b) ||
      !(OrthoDir(a, p[1]) & sp.dirs) ||
      !(OrthoDir(b, p[p.size() - 2]) & dp.dirs) ||
      !DstStubOk(p, eff_min_dst_stub) ||
      HasOrthoSelfContact(p, 1, p.size() - 1)) {
    return false;
  }
  const double query_pad =
      eff_min_dst_stub > 0.0 ? std::max(cfg_.buffer, kMinStubObstacleClearance)
                             : cfg_.buffer;
  for (size_t j = 1; j < p.size(); ++j) {
    const Point u = p[j - 1];
    const Point v = p[j];
    if (!OrthoDir(u, v)) {
      return false;
    }
    for (Id id : index_.Query(Box(u, v).Pad(query_pad))) {
      const Rect raw = blocks_.at(id).rect;
      double buf = 0.0;
      if (id == c.src) {
        buf = src_buf;
      } else if (id == c.dst) {
        buf = dst_buf;
      } else {
        buf = StubAwareObstacleBuffer(raw, a, b, dp.dirs, cfg_.buffer,
                                      eff_min_dst_stub);
        if (third_party_clearance >= 0.0) {
          buf = std::min(buf, third_party_clearance);
        }
      }
      const Rect rect = raw.Pad(buf);
      if (!Crosses(u, v, rect)) {
        continue;
      }
      if ((id == c.src && j == 1 && CanExitBlock(u, v, src.rect, aa)) ||
          (id == c.dst && j + 1 == p.size() &&
           CanExitBlock(v, u, dst.rect, bb))) {
        continue;
      }
      return false;
    }
  }
  return true;
}

// Only the moved middle segment and its two incident legs can create
// self-contact. Compare them against the whole wire in linear time, but
// retain the three-segment bound on spatial queries.
bool LocalOrthogonalRouter::ValidateNudgedMiddleSegment(
    const Conn& c, const std::vector<Point>& p, std::size_t seg_index,
    double third_party_clearance) const {
  if (p.size() < 4 || seg_index < 1 || seg_index + 2 >= p.size()) {
    return false;
  }
  const auto& src = blocks_.at(c.src);
  const auto& dst = blocks_.at(c.dst);
  const Pin sp = FindPinOrThrow(src, c.sp);
  const Pin dp = FindPinOrThrow(dst, c.dp);
  const Point a = PinPosition(src.rect, sp);
  const Point b = PinPosition(dst.rect, dp);
  if (!(p.front() == a && p.back() == b)) {
    return false;
  }
  if (seg_index == 1 && !(OrthoDir(a, p[1]) & sp.dirs)) {
    return false;
  }
  if (seg_index + 2 == p.size() - 1 &&
      !(OrthoDir(b, p[p.size() - 2]) & dp.dirs)) {
    return false;
  }
  for (std::size_t j = seg_index; j <= seg_index + 2; ++j) {
    if (!OrthoDir(p[j - 1], p[j])) {
      return false;
    }
  }

  if (HasOrthoSelfContact(p, seg_index, seg_index + 2)) {
    return false;
  }

  bool has_src_buf = false;
  double src_buf = cfg_.buffer;
  Rect aa = src.rect;
  auto get_src_buf = [&]() {
    if (!has_src_buf) {
      src_buf =
          ComputeTerminalBufferFromIndex(index_, blocks_, c, a, cfg_.buffer);
      if (cfg_.min_dst_stub > 0.0) {
        src_buf =
            ComputeFacingTerminalTuning(cfg_, c.src, src.rect, sp.dirs, c.dst,
                                        dst.rect, dp.dirs, src_buf, cfg_.buffer)
                .src_buf;
      }
      aa = src.rect.Pad(src_buf);
      has_src_buf = true;
    }
    return src_buf;
  };
  bool has_dst_buf = false;
  double dst_buf = cfg_.buffer;
  Rect bb = dst.rect;
  auto get_dst_buf = [&]() {
    if (!has_dst_buf) {
      dst_buf =
          ComputeTerminalBufferFromIndex(index_, blocks_, c, b, cfg_.buffer);
      if (cfg_.min_dst_stub > 0.0) {
        dst_buf =
            ComputeFacingTerminalTuning(cfg_, c.src, src.rect, sp.dirs, c.dst,
                                        dst.rect, dp.dirs, cfg_.buffer, dst_buf)
                .dst_buf;
      }
      bb = dst.rect.Pad(dst_buf);
      has_dst_buf = true;
    }
    return dst_buf;
  };

  const double eff_min_dst_stub =
      cfg_.min_dst_stub > 0.0
          ? ComputeFacingTerminalTuning(cfg_, c.src, src.rect, sp.dirs, c.dst,
                                        dst.rect, dp.dirs, get_src_buf(),
                                        get_dst_buf())
                .eff_min_dst_stub
          : 0.0;
  if (seg_index + 2 == p.size() - 1 && !DstStubOk(p, eff_min_dst_stub)) {
    return false;
  }
  const double query_pad =
      eff_min_dst_stub > 0.0 ? std::max(cfg_.buffer, kMinStubObstacleClearance)
                             : cfg_.buffer;
  for (std::size_t j = seg_index; j <= seg_index + 2; ++j) {
    const Point u = p[j - 1];
    const Point v = p[j];
    const std::vector<Id> ids = index_.Query(Box(u, v).Pad(query_pad));
    for (Id id : ids) {
      const Rect raw = blocks_.at(id).rect;
      double buf = 0.0;
      if (id == c.src) {
        buf = get_src_buf();
      } else if (id == c.dst) {
        buf = get_dst_buf();
      } else {
        buf = StubAwareObstacleBuffer(raw, a, b, dp.dirs, cfg_.buffer,
                                      eff_min_dst_stub);
        if (third_party_clearance >= 0.0) {
          buf = std::min(buf, third_party_clearance);
        }
      }
      const Rect rect = raw.Pad(buf);
      if (!Crosses(u, v, rect)) {
        continue;
      }
      if ((id == c.src && j == 1 && CanExitBlock(u, v, src.rect, aa)) ||
          (id == c.dst && j + 1 == p.size() &&
           CanExitBlock(v, u, dst.rect, bb))) {
        continue;
      }
      return false;
    }
  }
  return true;
}

std::vector<Point> LocalOrthogonalRouter::Preview(Id id) const {
  const auto& c = conns_.at(id);
  const auto& a = blocks_.at(c.src);
  const auto& b = blocks_.at(c.dst);
  return Elbow(PinPosition(a.rect, FindPinOrThrow(a, c.sp)),
               PinPosition(b.rect, FindPinOrThrow(b, c.dp)), true);
}

void LocalOrthogonalRouter::Mark(Id id) {
  dirty_.insert(id);
  routes_[id].status = Status::kPending;
}

void LocalOrthogonalRouter::Publish(Id id, Route route, bool keep_tight) {
  const bool preserve_tight =
      keep_tight ||
      (route.status == Status::kValid && route.method == RouteMethod::kReuse &&
       tight_nudged_conns_.count(id) > 0);
  if (!preserve_tight || route.status != Status::kValid) {
    tight_nudged_conns_.erase(id);
  }
  routes_[id] = std::move(route);
  dirty_.erase(id);
}

// 局部单线多级求解管线：
// 1) 前置重合/埋入检测与窄缝 PinchedBuffer/FrontGap 动态收缩；
// 2) 第零优先级保留手调路径，随后依次试整线平移、Simple L/Z 与端点修补；
// 3) 局部窗口迭代补障调用求解器并经全局 SpatialGridIndex 复验；
// 4) 失败或超预算时返回确定性兜底折线并保持 kDisplayOnly（绝不伪装 Valid）。
Route LocalOrthogonalRouter::SolveOne(
    const Conn& c, bool settled, bool force_auto_route,
    const std::vector<OccupiedSegment>* hard_avoid) const {
  const auto& src = blocks_.at(c.src);
  const auto& dst = blocks_.at(c.dst);
  const Pin sp = FindPinOrThrow(src, c.sp);
  const Pin dp = FindPinOrThrow(dst, c.dp);
  const Point a = PinPosition(src.rect, sp);
  const Point b = PinPosition(dst.rect, dp);
  Route out;
  if (a == b) {
    out.outcome = Outcome::kCoincidentPins;
    return out;
  }
  auto set_display_fallback = [&] {
    out.points = MakeOuterLoopFallback(a, b, src, dst, sp, dp, cfg_);
    out.status = Status::kDisplayOnly;
  };
  Profile* profile = cfg_.profile ? &out.profile : nullptr;
  auto query = [&](Rect rect) {
    Stopwatch clock(profile ? &profile->query_ms : nullptr);
    return index_.Query(rect);
  };
  double src_buf = cfg_.buffer;
  double dst_buf = cfg_.buffer;
  bool any_pin_pinched = false;
  std::array<double, 4> min_dst_front_gap{
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::infinity()};
  // 仅当起止引脚严格埋入第三方块本体矩形内时才判定无法出线；
  // 处于 2*buffer 窄缝内则交由 PinchedBuffer 与 FrontGap 收缩缓冲后正常绕障。
  auto inspect_terminal = [&](Point pt, Id own_id, double* out_buf,
                              bool is_dst) {
    const double q_pad =
        is_dst ? std::max(2.0 * cfg_.buffer, cfg_.min_dst_stub + cfg_.buffer)
               : 2.0 * cfg_.buffer;
    for (Id id : query(Box(pt, pt).Pad(q_pad))) {
      if (id == own_id) {
        continue;
      }
      const Rect r = blocks_.at(id).rect;
      if (r.Inside(pt)) {
        return true;
      }
      if (id != c.src && id != c.dst) {
        const double g = RectPointGap(r, pt);
        if (g < 2.0 * cfg_.buffer) {
          any_pin_pinched = true;
          *out_buf = std::min(*out_buf, PinchedBuffer(g, cfg_.buffer));
        }
        if (is_dst && cfg_.min_dst_stub > 0.0) {
          constexpr std::array<unsigned, 4> kDirs{kUp, kDown, kLeft, kRight};
          for (std::size_t di = 0; di < 4; ++di) {
            if (dp.dirs & kDirs[di]) {
              min_dst_front_gap[di] =
                  std::min(min_dst_front_gap[di], FrontGap(r, pt, kDirs[di]));
            }
          }
        }
      }
    }
    return false;
  };
  if (inspect_terminal(a, c.src, &src_buf, false) ||
      inspect_terminal(b, c.dst, &dst_buf, true)) {
    out.outcome = Outcome::kBuriedPin;
    set_display_fallback();
    return out;
  }
  const FacingTerminalTuning tuning =
      ComputeFacingTerminalTuning(cfg_, c.src, src.rect, sp.dirs, c.dst,
                                  dst.rect, dp.dirs, src_buf, dst_buf);
  src_buf = tuning.src_buf;
  dst_buf = tuning.dst_buf;
  const double eff_min_dst_stub = tuning.eff_min_dst_stub;
  if (tuning.pinched) {
    any_pin_pinched = true;
  }
  unsigned blocked_dst_dirs = 0;
  if (eff_min_dst_stub > 0.0) {
    constexpr std::array<unsigned, 4> kDirs{kUp, kDown, kLeft, kRight};
    for (std::size_t di = 0; di < 4; ++di) {
      if ((dp.dirs & kDirs[di]) && std::isfinite(min_dst_front_gap[di])) {
        if (min_dst_front_gap[di] < eff_min_dst_stub + cfg_.buffer) {
          any_pin_pinched = true;
        }
        if (min_dst_front_gap[di] <
            eff_min_dst_stub + kMinStubObstacleClearance) {
          blocked_dst_dirs |= kDirs[di];
        }
      }
    }
  }
  const bool dst_front_blocked = eff_min_dst_stub > 0.0 && dp.dirs != 0 &&
                                 (blocked_dst_dirs & dp.dirs) == dp.dirs;
  const Rect aa = src.rect.Pad(src_buf);
  const Rect bb = dst.rect.Pad(dst_buf);

  const double query_pad =
      eff_min_dst_stub > 0.0 ? std::max(cfg_.buffer, kMinStubObstacleClearance)
                             : cfg_.buffer;
  auto accept = [&](std::vector<Point> p, RouteMethod method,
                    double reuse_clearance = -1.0,
                    std::set<Id>* retry_obstacles = nullptr) {
    Stopwatch clock(profile ? &profile->validation_ms : nullptr);
    auto invalid = [&] {
      out.outcome = Outcome::kInvalidCandidate;
      if (profile && method == RouteMethod::kNative) {
        ++profile->invalid_attempts;
      }
      return false;
    };
    if (!std::all_of(p.begin(), p.end(), FinitePt)) {
      return invalid();
    }
    // The same shape contract applies to endpoint reuse and external solvers.
    SimplifyOrthoPoints(&p);
    if (p.size() < 2 || !(p.front() == a && p.back() == b) ||
        !(OrthoDir(a, p[1]) & sp.dirs) ||
        !(OrthoDir(b, p[p.size() - 2]) & dp.dirs) ||
        !DstStubOk(p, eff_min_dst_stub) ||
        HasOrthoSelfContact(p, 1, p.size() - 1)) {
      return invalid();
    }
    bool ok = true;
    for (size_t j = 1; j < p.size(); ++j) {
      const Point u = p[j - 1];
      const Point v = p[j];
      if (!OrthoDir(u, v)) {
        return invalid();
      }
      for (Id id : index_.Query(Box(u, v).Pad(query_pad))) {
        const Rect raw = blocks_.at(id).rect;
        double buf = cfg_.buffer;
        if (any_pin_pinched) {
          buf = (id == c.src)
                    ? src_buf
                    : (id == c.dst ? dst_buf
                                   : StubAwareObstacleBuffer(raw, a, b, dp.dirs,
                                                             cfg_.buffer,
                                                             eff_min_dst_stub));
        }
        if (id != c.src && id != c.dst && reuse_clearance >= 0.0) {
          buf = std::min(buf, reuse_clearance);
        }
        const Rect rect = raw.Pad(buf);
        if (!Crosses(u, v, rect)) {
          continue;
        }
        if ((id == c.src && j == 1 && CanExitBlock(u, v, src.rect, aa)) ||
            (id == c.dst && j + 1 == p.size() &&
             CanExitBlock(v, u, dst.rect, bb))) {
          continue;
        }
        if (!retry_obstacles) {
          return false;
        }
        retry_obstacles->insert(id);
        ok = false;
      }
    }
    if (!ok) {
      out.outcome = Outcome::kCollision;
      if (profile) {
        ++profile->collision_attempts;
      }
      return false;
    }
    out.status = Status::kValid;
    out.outcome = Outcome::kNone;
    out.method = method;
    out.points = std::move(p);
    return true;
  };

  const auto old_it = routes_.find(c.id);
  const bool has_old = old_it != routes_.end() &&
                       old_it->second.points.size() >= 2 &&
                       old_it->second.method != RouteMethod::kNone;

  auto accept_reuse = [&](std::vector<Point> cand) {
    const double clearance =
        tight_nudged_conns_.count(c.id) ? cfg_.tight_clearance : -1.0;
    return accept(std::move(cand), RouteMethod::kReuse, clearance);
  };

  auto try_translation_reuse = [&](bool preserve_user_mod) {
    if (!has_old) {
      return false;
    }
    const auto& p = old_it->second.points;
    const double dx = a.x - p.front().x;
    const double dy = a.y - p.front().y;
    constexpr double kTransEps = 1e-6;
    if (std::abs(dx - (b.x - p.back().x)) <= kTransEps &&
        std::abs(dy - (b.y - p.back().y)) <= kTransEps) {
      auto moved = p;
      for (auto& v : moved) {
        v = {v.x + dx, v.y + dy};
      }
      moved.front() = a;
      moved.back() = b;
      if (moved.size() >= 3) {
        const unsigned d_start = OrthoDir(p[0], p[1]);
        if (d_start & (kLeft | kRight)) {
          moved[1].y = a.y;
        } else if (d_start & (kUp | kDown)) {
          moved[1].x = a.x;
        }
        const unsigned d_end = OrthoDir(p[p.size() - 2], p.back());
        if (d_end & (kLeft | kRight)) {
          moved[moved.size() - 2].y = b.y;
        } else if (d_end & (kUp | kDown)) {
          moved[moved.size() - 2].x = b.x;
        }
      }
      if (accept_reuse(std::move(moved))) {
        out.user_modified = preserve_user_mod;
        return true;
      }
    }
    return false;
  };

  auto try_endpoint_patch_reuse = [&](bool preserve_user_mod) {
    if (!has_old) {
      return false;
    }
    const auto& p = old_it->second.points;
    if (p.size() < 3) {
      return false;
    }
    std::vector<Point> patch;
    if (p.size() == 3) {
      if (p[0].y == p[1].y && p[1].x == p[2].x) {
        patch = {a, {b.x, a.y}, b};
      } else if (p[0].x == p[1].x && p[1].y == p[2].y) {
        patch = {a, {a.x, b.y}, b};
      }
    }
    if (patch.empty()) {
      auto repair = [&](Point end, Point old_end, Point bend) {
        return end == old_end ? bend
                              : (old_end.y == bend.y ? Point{bend.x, end.y}
                                                     : Point{end.x, bend.y});
      };
      const Point first = repair(a, p.front(), p[1]);
      const Point last = repair(b, p.back(), p[p.size() - 2]);
      patch = {a, first};
      if (p.size() == 3) {
        patch.push_back(p[1]);
      } else {
        patch.insert(patch.end(), p.begin() + 2, p.end() - 2);
      }
      patch.push_back(last);
      patch.push_back(b);
    }
    if (accept_reuse(std::move(patch))) {
      out.user_modified = preserve_user_mod;
      return true;
    }
    return false;
  };

  // Minimum disturbance: respect hand-edited segments ahead of Simple L/Z.
  if (!hard_avoid && !force_auto_route && has_old &&
      old_it->second.user_modified) {
    if (try_translation_reuse(true) || try_endpoint_patch_reuse(true)) {
      return out;
    }
  }

  const double wire_match_eps =
      std::min(kMaxWireMatchEps, cfg_.nudge_distance * kWireMatchNudgeRatio);
  std::vector<OccupiedSegment> precollected_occupied;
  if (force_auto_route && cfg_.wire_overlap_penalty > 0.0) {
    const std::vector<Id> nearby_blocks =
        query(Box(a, b).Pad(cfg_.padding + cfg_.buffer));
    precollected_occupied =
        CollectOccupiedForBlocks(c, nearby_blocks, conns_, adjacent_, routes_,
                                 128, &equipotential_net_ids_);
  }
  auto accept_simple = [&](std::vector<Point> p) {
    if (hard_avoid && !hard_avoid->empty() &&
        RouteOverlapsOccupied(p, *hard_avoid, wire_match_eps)) {
      return false;
    }
    if (force_auto_route && !precollected_occupied.empty() &&
        RouteOverlapsOccupied(p, precollected_occupied, wire_match_eps)) {
      return false;
    }
    return accept(std::move(p), RouteMethod::kSimple);
  };

  if (dst_front_blocked) {
    if ((a.x == b.x || a.y == b.y) && accept_simple({a, b})) {
      return out;
    }
    out.outcome = Outcome::kBuriedPin;
    set_display_fallback();
    return out;
  }

  if (cfg_.fast_paths &&
      (force_auto_route || !(settled && cfg_.settle_nudge))) {
    // 1. Whole-polyline translation reuse.
    if (!hard_avoid && !force_auto_route && try_translation_reuse(false)) {
      return out;
    }
    // 2. Clean 2/3-segment L and Z Simple candidates (eliminates stale hooks).
    if (accept_simple(Elbow(a, b, true)) ||
        (a.x != b.x && a.y != b.y && accept_simple(Elbow(a, b, false)))) {
      return out;
    }
    const bool use_pin_stub = cfg_.pin_stub > cfg_.buffer + 1e-6;
    const Rect aa_stub =
        use_pin_stub ? src.rect.Pad(std::max(src_buf, cfg_.pin_stub)) : Rect{};
    const Rect bb_stub =
        use_pin_stub ? dst.rect.Pad(std::max(dst_buf, cfg_.pin_stub)) : Rect{};
    const bool use_dst_stub = eff_min_dst_stub > 0.0;
    const Rect bb_dst_stub =
        use_dst_stub ? dst.rect.Pad(std::max(dst_buf, eff_min_dst_stub))
                     : Rect{};
    auto try_simple_z = [&](double mid, double aa_lo, double aa_hi,
                            double bb_lo, double bb_hi, double aa_stub_lo,
                            double aa_stub_hi, double bb_stub_lo,
                            double bb_stub_hi, double dst_stub_lo,
                            double dst_stub_hi, bool horiz_first) {
      double tried[6];
      int tried_n = 0;
      auto try_coord = [&](double c_val) {
        for (int i = 0; i < tried_n; ++i) {
          if (std::abs(tried[i] - c_val) < 1e-6) {
            return false;
          }
        }
        tried[tried_n++] = c_val;
        return horiz_first ? accept_simple({a, {c_val, a.y}, {c_val, b.y}, b})
                           : accept_simple({a, {a.x, c_val}, {b.x, c_val}, b});
      };
      if (try_coord(mid)) {
        return true;
      }
      if (use_pin_stub) {
        if (try_coord(std::clamp(mid, aa_stub_lo, aa_stub_hi)) ||
            try_coord(std::clamp(mid, bb_stub_lo, bb_stub_hi))) {
          return true;
        }
      }
      if (use_dst_stub) {
        if (try_coord(std::clamp(mid, dst_stub_lo, dst_stub_hi))) {
          return true;
        }
      }
      return try_coord(std::clamp(mid, aa_lo, aa_hi)) ||
             try_coord(std::clamp(mid, bb_lo, bb_hi));
    };
    if (a.y != b.y && (sp.dirs & (kLeft | kRight)) &&
        (dp.dirs & (kLeft | kRight))) {
      if (try_simple_z((a.x + b.x) * 0.5, aa.l, aa.r, bb.l, bb.r, aa_stub.l,
                       aa_stub.r, bb_stub.l, bb_stub.r, bb_dst_stub.l,
                       bb_dst_stub.r, true)) {
        return out;
      }
    }
    if (a.x != b.x && (sp.dirs & (kUp | kDown)) && (dp.dirs & (kUp | kDown))) {
      if (try_simple_z((a.y + b.y) * 0.5, aa.t, aa.b, bb.t, bb.b, aa_stub.t,
                       aa_stub.b, bb_stub.t, bb_stub.b, bb_dst_stub.t,
                       bb_dst_stub.b, false)) {
        return out;
      }
    }
    // 3. Fallback: patch endpoints onto previous middle segments when Simple is
    //    blocked by obstacles.
    if (!hard_avoid && !force_auto_route && try_endpoint_patch_reuse(false)) {
      return out;
    }
  }

  // 阶段 3：仅原生求解进入扩窗重试；跨轮保留全部已命中碰撞障碍 ID，
  // 防止截断窗口在重复障碍集上做无效倍增扩张。
  std::set<Id> required{c.src, c.dst};
  const Rect bounds = Box(a, b);
  std::vector<Id> prev_obs_ids;
  bool last_was_collision = false;
  for (unsigned attempt = 0;
       attempt <= cfg_.retries && required.size() <= cfg_.budget; ++attempt) {
    std::vector<const Block*> obs;
    std::vector<Id> ids;
    bool window_capped = false;
    {
      Stopwatch clock(profile ? &profile->query_ms : nullptr);
      ids = index_.Query(bounds.Pad(
          std::ldexp(cfg_.padding, attempt) +
          (any_pin_pinched
               ? std::max(2.0 * cfg_.buffer, cfg_.min_dst_stub + cfg_.buffer)
               : cfg_.buffer)));
      ids.insert(ids.end(), required.begin(), required.end());
      std::sort(ids.begin(), ids.end());
      ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
      if (ids.size() > cfg_.budget) {
        window_capped = true;
        const double vx = b.x - a.x;
        const double vy = b.y - a.y;
        const double den = vx * vx + vy * vy;
        auto priority = [&](Id id) {
          const Rect r = blocks_.at(id).rect;
          const double x = (r.l + r.r) * 0.5 - a.x;
          const double y = (r.t + r.b) * 0.5 - a.y;
          const double k =
              den > 1e-12 ? std::clamp((x * vx + y * vy) / den, 0.0, 1.0) : 0.0;
          return std::make_tuple(!required.count(id),
                                 std::hypot(x - k * vx, y - k * vy), id);
        };
        std::vector<std::tuple<bool, double, Id>> keys;
        keys.reserve(ids.size());
        for (Id id : ids) {
          keys.push_back(priority(id));
        }
        std::nth_element(keys.begin(), keys.begin() + cfg_.budget, keys.end());
        ids.clear();
        for (unsigned i = 0; i < cfg_.budget; ++i) {
          ids.push_back(std::get<2>(keys[i]));
        }
        std::sort(ids.begin(), ids.end());
      }
      if (attempt > 0 && !last_was_collision && ids == prev_obs_ids) {
        break;
      }
      if (window_capped && profile) {
        ++profile->capped_attempts;
      }
      obs.reserve(ids.size());
      for (Id id : ids) {
        obs.push_back(&blocks_.at(id));
      }
    }
    out.window =
        std::max<unsigned>(out.window, static_cast<unsigned>(obs.size()));
    out.retries = attempt;
    ++out.calls;

    const std::vector<OccupiedSegment>* occ_ptr = nullptr;
    bool occ_hard = false;
    if (hard_avoid && !hard_avoid->empty()) {
      occ_ptr = hard_avoid;
      occ_hard = true;
    } else if (force_auto_route && cfg_.wire_overlap_penalty > 0.0) {
      occ_ptr =
          precollected_occupied.empty() ? nullptr : &precollected_occupied;
    }

    if (accept(solver_->Solve({cfg_, c, obs, settled && cfg_.settle_nudge,
                               profile, occ_ptr, occ_hard}),
               RouteMethod::kNative, /*reuse_clearance=*/-1.0, &required)) {
      return out;
    }
    last_was_collision = (out.outcome == Outcome::kCollision);
    if (occ_hard && (!last_was_collision || attempt >= 1)) {
      break;
    }
    if (!last_was_collision && window_capped && attempt >= 1) {
      break;
    }
    prev_obs_ids = std::move(ids);
  }
  if (required.size() > cfg_.budget) {
    out.outcome = Outcome::kObstacleBudget;
  }
  set_display_fallback();
  return out;
}

std::vector<Id> LocalOrthogonalRouter::RerouteAffected(
    const std::vector<Id>& moved, bool settled) {
  auto ids = dirty_;
  for (Id id : moved) {
    (void)blocks_.at(id);
    const auto it = adjacent_.find(id);
    if (it != adjacent_.end()) {
      ids.insert(it->second.begin(), it->second.end());
    }
  }
  for (Id id : ids) {
    Publish(id, SolveOne(conns_.at(id), settled, /*force_auto_route=*/false));
  }
  if (cfg_.enable_channel_nudging && !ids.empty()) {
    (void)ApplyChannelNudging({ids.begin(), ids.end()}, false, settled);
  }
  return {ids.begin(), ids.end()};
}

std::vector<Id> LocalOrthogonalRouter::RerouteConnectors(
    const std::vector<Id>& conn_ids, bool settled) {
  std::set<Id> ids(conn_ids.begin(), conn_ids.end());
  for (Id id : ids) {
    const auto it = conns_.find(id);
    if (it == conns_.end()) {
      throw std::out_of_range("unknown connector id");
    }
  }
  for (Id id : ids) {
    Publish(id, SolveOne(conns_.at(id), settled,
                         /*force_auto_route=*/false));
  }
  if (cfg_.enable_channel_nudging && !ids.empty()) {
    (void)ApplyChannelNudging({ids.begin(), ids.end()}, false, settled);
  }
  return {ids.begin(), ids.end()};
}

void LocalOrthogonalRouter::RouteConnector(Id id) {
  Publish(id, SolveOne(conns_.at(id), false, /*force_auto_route=*/false));
  if (cfg_.enable_channel_nudging) {
    (void)ApplyChannelNudging({id}, false);
  }
}

void LocalOrthogonalRouter::MarkConnector(Id id) {
  (void)conns_.at(id);
  Mark(id);
}

std::vector<Id> LocalOrthogonalRouter::UpdateBlockPins(
    Id block_id, Rect new_rect, std::vector<Pin> new_pins) {
  (void)blocks_.at(block_id);
  CheckBlockBox(new_rect);
  index_.Check(new_rect);
  const std::set<Id> seen = ValidatePins(new_pins);

  index_.Update(block_id, new_rect);
  Block& blk = blocks_.at(block_id);
  blk.rect = new_rect;
  blk.pins = std::move(new_pins);

  std::vector<Id> adj;
  if (const auto ait = adjacent_.find(block_id); ait != adjacent_.end()) {
    adj = ait->second;
  }
  std::vector<Id> surviving;
  surviving.reserve(adj.size());
  for (Id cid : adj) {
    const auto cit = conns_.find(cid);
    if (cit == conns_.end()) {
      continue;
    }
    const Conn& c = cit->second;
    if ((c.src == block_id && !seen.count(c.sp)) ||
        (c.dst == block_id && !seen.count(c.dp))) {
      RemoveConnector(cid);
    } else {
      Mark(cid);
      surviving.push_back(cid);
    }
  }
  std::sort(surviving.begin(), surviving.end());
  surviving.erase(std::unique(surviving.begin(), surviving.end()),
                  surviving.end());
  return surviving;
}

void LocalOrthogonalRouter::RestoreRoute(Id conn_id, Route route) {
  const Conn& c = conns_.at(conn_id);
  if (route.status == Status::kValid) {
    const auto& src = blocks_.at(c.src);
    const auto& dst = blocks_.at(c.dst);
    const Point a = PinPosition(src.rect, FindPinOrThrow(src, c.sp));
    const Point b = PinPosition(dst.rect, FindPinOrThrow(dst, c.dp));
    constexpr double kEndpointEps = 1e-6;
    const bool aligned =
        route.points.size() >= 2 &&
        std::abs(route.points.front().x - a.x) <= kEndpointEps &&
        std::abs(route.points.front().y - a.y) <= kEndpointEps &&
        std::abs(route.points.back().x - b.x) <= kEndpointEps &&
        std::abs(route.points.back().y - b.y) <= kEndpointEps;
    if (!aligned) {
      route.status = Status::kPending;
    }
  }
  const bool mark_dirty = (route.status == Status::kPending);
  Publish(conn_id, std::move(route));
  if (mark_dirty) {
    dirty_.insert(conn_id);
  }
}

// 显式整理入口：无论是否跨越并行阈值，均先基于清空旧几何的统一快照完成
// 全部 SolveOne，再在主线程按有序 changed 列表统一发布与分轨，避免拥塞跳变。
std::vector<Id> LocalOrthogonalRouter::AutoRouteConnectors(
    const std::vector<Id>& conn_ids) {
  std::set<Id> targets;
  for (Id cid : conn_ids) {
    if (conns_.count(cid)) {
      targets.insert(cid);
    }
  }
  if (targets.empty()) {
    return {};
  }
  // Exclude every target's old geometry from congestion scoring, including
  // across the parallel threshold. Keep the extracted nodes until the entire
  // solve and any detour pass succeed; rollback must restore missing entries,
  // pending work and tight-clearance flags, not just polyline coordinates.
  const std::vector<Id> changed(targets.begin(), targets.end());
  std::vector<Route> results(changed.size());
  struct Previous {
    decltype(routes_)::node_type route;
    decltype(dirty_)::node_type dirty;
    decltype(tight_nudged_conns_)::node_type tight;
  };
  std::vector<Previous> previous;
  previous.reserve(changed.size());
  for (Id id : changed) {
    previous.push_back({routes_.extract(id), dirty_.extract(id),
                        tight_nudged_conns_.extract(id)});
  }
  try {
    ParallelForIndex(
        changed.size(), changed.size() < 64 ? 1 : 0, [&](std::size_t i) {
          results[i] = SolveOne(std::as_const(conns_).at(changed[i]),
                                /*settled=*/true, /*force_auto_route=*/true);
        });
    for (std::size_t i = 0; i < changed.size(); ++i) {
      Publish(changed[i], std::move(results[i]));
    }
    if (cfg_.enable_channel_nudging) {
      const auto nudged = ApplyChannelNudging(changed, false, true);
      targets.insert(nudged.begin(), nudged.end());
    }
    return {targets.begin(), targets.end()};
  } catch (...) {
    for (std::size_t i = 0; i < changed.size(); ++i) {
      const Id id = changed[i];
      routes_.erase(id);
      tight_nudged_conns_.erase(id);
      routes_.insert(std::move(previous[i].route));
      dirty_.insert(std::move(previous[i].dirty));
      tight_nudged_conns_.insert(std::move(previous[i].tight));
    }
    throw;
  }
}

// 分层/电气候选折线正式提交门：逐条经全局障碍与端口直入段复验，
// 通过才以 kValid 发布，拒收 ID 交回调用方兜底，绝不发布半残无效路径。
std::vector<Id> LocalOrthogonalRouter::ApplyLayeredRoutesBatch(
    const std::vector<std::pair<Id, std::vector<Point>>>& routes,
    RouteMethod applied_method,
    const std::unordered_map<Id, RouteMethod>* per_conn_methods) {
  std::vector<Id> rejected;
  for (const auto& entry : routes) {
    const Id cid = entry.first;
    const auto cit = conns_.find(cid);
    if (cit == conns_.end()) {
      continue;
    }
    std::vector<Point> pts = entry.second;
    if (ValidateAndSimplifyRoute(cit->second, &pts)) {
      RouteMethod method = applied_method;
      if (per_conn_methods) {
        if (const auto mit = per_conn_methods->find(cid);
            mit != per_conn_methods->end()) {
          method = mit->second;
        }
      }
      Route r;
      r.status = Status::kValid;
      r.points = std::move(pts);
      r.outcome = Outcome::kNone;
      r.method = method;
      r.user_modified = false;
      Publish(cid, std::move(r));
    } else {
      rejected.push_back(cid);
    }
  }
  std::sort(rejected.begin(), rejected.end());
  rejected.erase(std::unique(rejected.begin(), rejected.end()), rejected.end());
  return rejected;
}

// 全图并行求解批次：无论保留还是重置手调位，均将旧路由表保留至分轨完成；
// 若中途抛错则整批回滚至调用前状态，保证可安全重试。
void LocalOrthogonalRouter::RouteAllParallel(unsigned threads,
                                             bool reset_user_modified) {
  std::vector<Id> ids;
  ids.reserve(conns_.size());
  for (const auto& entry : conns_) {
    ids.push_back(entry.first);
  }
  if (ids.empty()) {
    return;
  }
  std::sort(ids.begin(), ids.end());
  std::vector<Route> result(ids.size());
  auto solve = [&] {
    ParallelForIndex(ids.size(), threads, [&](std::size_t i) {
      result[i] = SolveOne(std::as_const(conns_).at(ids[i]), false);
    });
  };

  // Normal solves can read the old routes, including hand-edited segments.
  // A reset must solve against an empty route table. In both cases the old
  // tables remain intact until every hard detour in the nudge pass succeeds.
  if (!reset_user_modified) solve();
  decltype(routes_) previous_routes;
  decltype(dirty_) previous_dirty;
  decltype(tight_nudged_conns_) previous_tight;
  previous_routes.swap(routes_);
  previous_dirty.swap(dirty_);
  previous_tight.swap(tight_nudged_conns_);
  try {
    if (reset_user_modified) {
      solve();
    } else {
      // Publish preserves tight clearance only on valid reused routes.
      tight_nudged_conns_ = previous_tight;
    }
    routes_.reserve(ids.size());
    for (std::size_t i = 0; i < ids.size(); ++i) {
      Publish(ids[i], std::move(result[i]));
    }
    if (cfg_.enable_channel_nudging) {
      (void)ApplyChannelNudging({}, true);
    }
  } catch (...) {
    routes_.swap(previous_routes);
    dirty_.swap(previous_dirty);
    tight_nudged_conns_.swap(previous_tight);
    throw;
  }
}

}  // namespace localroute
