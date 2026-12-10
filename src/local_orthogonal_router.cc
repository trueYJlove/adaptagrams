#include "localroute/local_orthogonal_router.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <future>
#include <locale>
#include <set>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <utility>

#include "channel_nudger.h"
#include "geometry_utils.h"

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

const Pin& FindPin(const Block& b, Id id) {
  if (const Pin* p = FindPinPtr(b, id)) {
    return *p;
  }
  throw std::invalid_argument("unknown pin");
}

void CheckBox(Rect a) {
  if (!(a.l < a.r && a.t < a.b &&
        std::max({std::abs(a.l), std::abs(a.r), std::abs(a.t),
                  std::abs(a.b)}) <= 1e7)) {
    throw std::invalid_argument("invalid block rectangle");
  }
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

std::vector<Point> SimplifyOrtho(std::vector<Point> pts) {
  SimplifyOrthoPoints(&pts);
  return pts;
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
  const bool flush_h =
      std::abs(a.y - b.y) <= 1e-3 &&
      ((sd == kRight && dd == kLeft && b.x >= a.x - 1e-6) ||
       (sd == kLeft && dd == kRight && b.x <= a.x + 1e-6));
  if (flush_h) {
    if (a.y == b.y) return {a, b};
    const double mid_x = 0.5 * (a.x + b.x);
    return SimplifyOrtho({a, {mid_x, a.y}, {mid_x, b.y}, b});
  }
  const bool flush_v =
      std::abs(a.x - b.x) <= 1e-3 &&
      ((sd == kDown && dd == kUp && b.y >= a.y - 1e-6) ||
       (sd == kUp && dd == kDown && b.y <= a.y + 1e-6));
  if (flush_v) {
    if (a.x == b.x) return {a, b};
    const double mid_y = 0.5 * (a.y + b.y);
    return SimplifyOrtho({a, {a.x, mid_y}, {b.x, mid_y}, b});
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

  if (src_horiz && dst_horiz) {
    const double x_out = outer_x(sd);
    const double x_in = outer_x(dd);
    const double y_top = u.t - margin;
    const double y_bot = u.b + margin;
    const double y_mid = (a.y + b.y) * 0.5;
    const double y_rail =
        (std::abs(y_mid - y_top) <= std::abs(y_bot - y_mid)) ? y_top : y_bot;
    return SimplifyOrtho(
        {a, {x_out, a.y}, {x_out, y_rail}, {x_in, y_rail}, {x_in, b.y}, b});
  }
  if (!src_horiz && !dst_horiz) {
    const double y_out = outer_y(sd);
    const double y_in = outer_y(dd);
    const double x_left = u.l - margin;
    const double x_right = u.r + margin;
    const double x_mid = (a.x + b.x) * 0.5;
    const double x_rail =
        (std::abs(x_mid - x_left) <= std::abs(x_right - x_mid)) ? x_left
                                                                : x_right;
    return SimplifyOrtho(
        {a, {a.x, y_out}, {x_rail, y_out}, {x_rail, y_in}, {b.x, y_in}, b});
  }
  if (src_horiz && !dst_horiz) {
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
        cfg.buffer >= 0.0 && cfg.buffer <= 1e4 && std::isfinite(cfg.pin_stub) &&
        cfg.pin_stub >= 0.0 && cfg.pin_stub <= 1e4 &&
        std::isfinite(cfg.min_dst_stub) && cfg.min_dst_stub >= 0.0 &&
        cfg.min_dst_stub <= 1e4 && std::isfinite(cfg.tight_clearance) &&
        cfg.tight_clearance >= 0.0 && std::isfinite(cfg.min_track_gap) &&
        cfg.min_track_gap > 0.0 && cfg.penalty > 0.0 &&
        std::isfinite(cfg.penalty) && cfg.nudge_distance > 0.0 &&
        std::isfinite(cfg.nudge_distance) &&
        std::isfinite(cfg.max_nudge_distance) &&
        cfg.max_nudge_distance >= cfg.nudge_distance &&
        cfg.wire_overlap_penalty >= 0.0 &&
        std::isfinite(cfg.wire_overlap_penalty) && cfg.budget >= 2 &&
        cfg.retries <= 8)) {
    throw std::invalid_argument("invalid local router config");
  }
}

void LocalOrthogonalRouter::AddBlock(Block block) {
  CheckBox(block.rect);
  (void)ValidatePins(block.pins);
  index_.Insert(block.id, block.rect);
  const Id id = block.id;
  blocks_.emplace(id, std::move(block));
}

void LocalOrthogonalRouter::AddConnector(Conn conn) {
  (void)FindPin(blocks_.at(conn.src), conn.sp);
  (void)FindPin(blocks_.at(conn.dst), conn.dp);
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

void LocalOrthogonalRouter::MoveBlocksBatch(
    const std::vector<std::pair<Id, Rect>>& moves) {
  for (const auto& m : moves) {
    (void)blocks_.at(m.first);
    CheckBox(m.second);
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
  if (!std::isfinite(pin_stub) || pin_stub < 0.0 ||
      !std::isfinite(min_dst_stub) || min_dst_stub < 0.0) {
    throw std::invalid_argument(
        "pin_stub and min_dst_stub must be finite and >= 0");
  }
  cfg_.pin_stub = pin_stub;
  cfg_.min_dst_stub = min_dst_stub;
}

void LocalOrthogonalRouter::SetEquipotentialNetIds(
    std::unordered_map<Id, std::uint64_t> net_ids) {
  equipotential_net_ids_ = std::move(net_ids);
}

std::vector<Id> LocalOrthogonalRouter::ApplyChannelNudging(
    const std::vector<Id>& mutable_conns, bool full_graph, bool allow_detour) {
  const bool do_detour = full_graph || allow_detour;
  const std::size_t max_clusters =
      full_graph ? (blocks_.size() <= 256 ? 32 : 8) : 4;
  std::vector<std::vector<Id>> clusters;
  std::unordered_set<Id> tight_committed;
  std::vector<Id> changed = ChannelNudger::Nudge(
      this, mutable_conns, full_graph, do_detour ? &clusters : nullptr,
      &tight_committed, max_clusters);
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
      Rect route_box;
      bool box_init = false;
      for (const Point& pt : rit_orig->second.points) {
        if (!box_init) {
          route_box = {pt.x, pt.y, pt.x, pt.y};
          box_init = true;
        } else {
          route_box.l = std::min(route_box.l, pt.x);
          route_box.t = std::min(route_box.t, pt.y);
          route_box.r = std::max(route_box.r, pt.x);
          route_box.b = std::max(route_box.b, pt.y);
        }
      }
      const Conn& target = conns_.at(cid);
      for (Id other_cid : cluster) {
        if (other_cid == cid) {
          continue;
        }
        const auto cit = conns_.find(other_cid);
        if (cit == conns_.end() ||
            SameNet(cid, target, other_cid, cit->second,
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

      auto try_detour = [&](const std::vector<OccupiedSegment>& occ) -> Route {
        Route r = SolveOne(target, /*settled=*/false,
                           /*force_auto_route=*/false,
                           /*allow_congestion=*/false, &occ);
        if (r.status != Status::kValid) {
          return {};
        }
        double new_len = 0.0;
        std::size_t new_bends = 0;
        route_metrics(r.points, &new_len, &new_bends);
        if (new_len > 2.0 * orig_len + 400.0) {
          return {};
        }
        return r;
      };

      Route r = try_detour(full_occ);
      if (r.status != Status::kValid && full_occ.size() > cluster_occ.size()) {
        r = try_detour(cluster_occ);
      }
      if (r.status != Status::kValid) {
        continue;
      }
      double new_len = 0.0;
      std::size_t new_bends = 0;
      route_metrics(r.points, &new_len, &new_bends);
      const double score =
          new_len + static_cast<double>(new_bends) * cfg_.penalty;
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
    std::vector<Id> renudged = ChannelNudger::Nudge(
        this, renudge_seeds, /*full_graph=*/false, nullptr, &renudge_tight);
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

bool LocalOrthogonalRouter::ValidateAndSimplifyRoute(
    const Conn& c, std::vector<Point>* points,
    double third_party_clearance) const {
  if (!points) {
    return false;
  }
  const auto& src = blocks_.at(c.src);
  const auto& dst = blocks_.at(c.dst);
  const Pin sp = FindPin(src, c.sp);
  const Pin dp = FindPin(dst, c.dp);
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
      !DstStubOk(p, eff_min_dst_stub)) {
    return false;
  }
  const double query_pad =
      eff_min_dst_stub > 0.0
          ? std::max(cfg_.buffer, kMinStubObstacleClearance)
          : cfg_.buffer;
  for (size_t j = 1; j < p.size(); ++j) {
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
    for (size_t k = j + 2; k < p.size(); ++k) {
      if (j == 1 && k + 1 == p.size() && a == b) {
        if (OrthoSegmentsCollinearOverlap(u, v, p[k - 1], p[k])) {
          return false;
        }
        continue;
      }
      if (OrthoSegmentsTouchOrOverlap(u, v, p[k - 1], p[k], 0.0)) {
        return false;
      }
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

bool LocalOrthogonalRouter::ValidateNudgedMiddleSegment(
    const Conn& c, const std::vector<Point>& p, std::size_t seg_index,
    double third_party_clearance) const {
  if (p.size() < 4 || seg_index < 1 || seg_index + 2 >= p.size()) {
    return false;
  }
  const auto& src = blocks_.at(c.src);
  const auto& dst = blocks_.at(c.dst);
  const Pin sp = FindPin(src, c.sp);
  const Pin dp = FindPin(dst, c.dp);
  const Point a = PinPosition(src.rect, sp);
  const Point b = PinPosition(dst.rect, dp);
  if (!(p.front() == a && p.back() == b)) {
    return false;
  }
  if (seg_index == 1 && !(OrthoDir(a, p[1]) & sp.dirs)) {
    return false;
  }
  if (seg_index + 2 == p.size() - 1 && !(OrthoDir(b, p[p.size() - 2]) & dp.dirs)) {
    return false;
  }
  for (std::size_t j = seg_index; j <= seg_index + 2; ++j) {
    if (!OrthoDir(p[j - 1], p[j])) {
      return false;
    }
  }

  bool has_src_buf = false;
  double src_buf = cfg_.buffer;
  Rect aa = src.rect;
  auto get_src_buf = [&]() {
    if (!has_src_buf) {
      src_buf =
          ComputeTerminalBufferFromIndex(index_, blocks_, c, a, cfg_.buffer);
      if (cfg_.min_dst_stub > 0.0) {
        src_buf = ComputeFacingTerminalTuning(cfg_, c.src, src.rect, sp.dirs,
                                              c.dst, dst.rect, dp.dirs, src_buf,
                                              cfg_.buffer)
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
        dst_buf = ComputeFacingTerminalTuning(cfg_, c.src, src.rect, sp.dirs,
                                              c.dst, dst.rect, dp.dirs,
                                              cfg_.buffer, dst_buf)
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
      eff_min_dst_stub > 0.0
          ? std::max(cfg_.buffer, kMinStubObstacleClearance)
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
  return Elbow(PinPosition(a.rect, FindPin(a, c.sp)),
               PinPosition(b.rect, FindPin(b, c.dp)), true);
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

Route LocalOrthogonalRouter::SolveOne(
    const Conn& c, bool settled, bool force_auto_route, bool allow_congestion,
    const std::vector<OccupiedSegment>* hard_avoid) const {
  const auto& src = blocks_.at(c.src);
  const auto& dst = blocks_.at(c.dst);
  const Pin sp = FindPin(src, c.sp);
  const Pin dp = FindPin(dst, c.dp);
  const Point a = PinPosition(src.rect, sp);
  const Point b = PinPosition(dst.rect, dp);
  Route out;
  if (a == b) {
    out.outcome = Outcome::kCoincidentPins;
    return out;
  }
  out.points = MakeOuterLoopFallback(a, b, src, dst, sp, dp, cfg_);
  out.status = Status::kDisplayOnly;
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
  // Only a terminal buried inside another block's solid body has no legal exit;
  // narrow buffer gaps are handled dynamically via shrunk obstacle buffers.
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
    return out;
  }
  const FacingTerminalTuning tuning = ComputeFacingTerminalTuning(
      cfg_, c.src, src.rect, sp.dirs, c.dst, dst.rect, dp.dirs, src_buf,
      dst_buf);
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

  std::set<Id> required{c.src, c.dst};
  const double query_pad =
      eff_min_dst_stub > 0.0 ? std::max(cfg_.buffer, kMinStubObstacleClearance)
                             : cfg_.buffer;
  auto accept = [&](std::vector<Point> p, RouteMethod method,
                    double reuse_clearance = -1.0) {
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
    // Merge redundant collinear points and 180-degree fold-backs before
    // checking the terminal exits.
    if (method != RouteMethod::kNative) {
      SimplifyOrthoPoints(&p);
    } else {
      p.erase(std::unique(p.begin(), p.end()), p.end());
    }
    if (p.size() < 2 || !(p.front() == a && p.back() == b) ||
        !(OrthoDir(a, p[1]) & sp.dirs) ||
        !(OrthoDir(b, p[p.size() - 2]) & dp.dirs) ||
        !DstStubOk(p, eff_min_dst_stub)) {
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
                                   : StubAwareObstacleBuffer(
                                         raw, a, b, dp.dirs, cfg_.buffer,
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
        if (method != RouteMethod::kNative) {
          return false;
        }
        required.insert(id);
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

  const double wire_match_eps = std::min(1.5, cfg_.nudge_distance * 0.25);
  std::vector<OccupiedSegment> precollected_occupied;
  if (force_auto_route && cfg_.wire_overlap_penalty > 0.0) {
    const std::vector<Id> nearby_blocks =
        query(Box(a, b).Pad(cfg_.padding + cfg_.buffer));
    precollected_occupied = CollectOccupiedForBlocks(
        c, nearby_blocks, conns_, adjacent_, routes_, 128,
        &equipotential_net_ids_);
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
    std::vector<OccupiedSegment> local_occupied;
    if (hard_avoid && !hard_avoid->empty()) {
      occ_ptr = hard_avoid;
      occ_hard = true;
    } else if (force_auto_route && cfg_.wire_overlap_penalty > 0.0) {
      occ_ptr =
          precollected_occupied.empty() ? nullptr : &precollected_occupied;
    } else if (allow_congestion && cfg_.wire_overlap_penalty > 0.0 &&
               obs.size() <= 60) {
      std::vector<Id> obs_ids;
      obs_ids.reserve(obs.size());
      for (const Block* b_obs : obs) {
        obs_ids.push_back(b_obs->id);
      }
      local_occupied = CollectOccupiedForBlocks(
          c, obs_ids, conns_, adjacent_, routes_, 128, &equipotential_net_ids_);
      if (!local_occupied.empty()) {
        occ_ptr = &local_occupied;
      }
    }

    if (accept(solver_->Solve({cfg_, c, obs, settled && cfg_.settle_nudge,
                               profile, occ_ptr, occ_hard}),
               RouteMethod::kNative)) {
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
    Publish(id, SolveOne(conns_.at(id), settled, /*force_auto_route=*/false,
                         /*allow_congestion=*/false));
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
                         /*force_auto_route=*/false,
                         /*allow_congestion=*/false));
  }
  if (cfg_.enable_channel_nudging && !ids.empty()) {
    (void)ApplyChannelNudging({ids.begin(), ids.end()}, false, settled);
  }
  return {ids.begin(), ids.end()};
}

void LocalOrthogonalRouter::RouteConnector(Id id) {
  Publish(id, SolveOne(conns_.at(id), false, /*force_auto_route=*/false,
                       /*allow_congestion=*/false));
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
  CheckBox(new_rect);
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
    const Point a = PinPosition(src.rect, FindPin(src, c.sp));
    const Point b = PinPosition(dst.rect, FindPin(dst, c.dp));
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

bool LocalOrthogonalRouter::MoveRouteSegment(Id conn_id, std::size_t seg_index,
                                             double new_coord,
                                             std::vector<Id>* changed_out) {
  if (!std::isfinite(new_coord) || std::abs(new_coord) > 5e7) {
    return false;
  }
  const auto cit = conns_.find(conn_id);
  const auto rit = routes_.find(conn_id);
  if (cit == conns_.end() || rit == routes_.end() ||
      rit->second.status == Status::kPending || rit->second.points.size() < 2) {
    return false;
  }
  const Conn base_conn = cit->second;
  const std::vector<Point>& base_pts = rit->second.points;
  if (seg_index + 1 >= base_pts.size()) {
    return false;
  }
  const Point base_u = base_pts[seg_index];
  const Point base_v = base_pts[seg_index + 1];
  const unsigned base_dir = OrthoDir(base_u, base_v);
  if (!base_dir) {
    return false;
  }
  const bool base_is_vert = (base_dir & (kUp | kDown)) != 0;
  const double old_coord = base_is_vert ? base_u.x : base_u.y;
  const double base_k0 = std::min(base_is_vert ? base_u.y : base_u.x,
                                  base_is_vert ? base_v.y : base_v.x);
  const double base_k1 = std::max(base_is_vert ? base_u.y : base_u.x,
                                  base_is_vert ? base_v.y : base_v.x);
  const double base_split_coord = 0.5 * (base_k0 + base_k1);
  enum class EndKind { kNotEnd, kFirstSeg, kLastSeg };
  auto classify_end = [](std::size_t idx, std::size_t pts_size) {
    if (pts_size <= 2) {
      return EndKind::kNotEnd;
    }
    if (idx == 0) {
      return EndKind::kFirstSeg;
    }
    if (idx + 2 == pts_size) {
      return EndKind::kLastSeg;
    }
    return EndKind::kNotEnd;
  };
  const EndKind base_end_kind = classify_end(seg_index, base_pts.size());

  // Collect same-(src, sp) fan-out siblings sharing a collinear overlapping
  // segment so shared trunks move together and keep solder joints intact.
  struct SiblingSeg {
    Id cid = 0;
    std::size_t seg_idx = 0;
    EndKind end_kind = EndKind::kNotEnd;
    double ov_k0 = 0.0;
    double ov_k1 = 0.0;
  };
  std::vector<SiblingSeg> siblings;
  if (const auto ait = adjacent_.find(base_conn.src); ait != adjacent_.end()) {
    for (Id sib_id : ait->second) {
      if (sib_id == conn_id) {
        continue;
      }
      const auto scit = conns_.find(sib_id);
      const auto srit = routes_.find(sib_id);
      if (scit == conns_.end() || srit == routes_.end() ||
          scit->second.src != base_conn.src ||
          scit->second.sp != base_conn.sp ||
          srit->second.status == Status::kPending ||
          srit->second.points.size() < 2) {
        continue;
      }
      const auto& spts = srit->second.points;
      bool found_seg = false;
      std::size_t best_j = 0;
      bool best_mid = false;
      double best_ov = 0.0;
      double best_ov_k0 = 0.0;
      double best_ov_k1 = 0.0;
      for (std::size_t j = 0; j + 1 < spts.size(); ++j) {
        const unsigned sdir = OrthoDir(spts[j], spts[j + 1]);
        if (!sdir) {
          continue;
        }
        const bool s_vert = (sdir & (kUp | kDown)) != 0;
        if (s_vert != base_is_vert) {
          continue;
        }
        const double sc = s_vert ? spts[j].x : spts[j].y;
        if (std::abs(sc - old_coord) > 1e-3) {
          continue;
        }
        const double sk0 = std::min(s_vert ? spts[j].y : spts[j].x,
                                    s_vert ? spts[j + 1].y : spts[j + 1].x);
        const double sk1 = std::max(s_vert ? spts[j].y : spts[j].x,
                                    s_vert ? spts[j + 1].y : spts[j + 1].x);
        const double ov_k0 = std::max(base_k0, sk0);
        const double ov_k1 = std::min(base_k1, sk1);
        const double ov = ov_k1 - ov_k0;
        if (ov > 1e-3) {
          const bool is_mid =
              (spts.size() >= 4 && j >= 1 && j + 2 < spts.size());
          if (!found_seg || (is_mid && !best_mid) ||
              (is_mid == best_mid && ov > best_ov)) {
            found_seg = true;
            best_j = j;
            best_mid = is_mid;
            best_ov = ov;
            best_ov_k0 = ov_k0;
            best_ov_k1 = ov_k1;
          }
        }
      }
      if (found_seg) {
        siblings.push_back({sib_id, best_j, classify_end(best_j, spts.size()),
                            best_ov_k0, best_ov_k1});
      }
    }
  }

  auto apply_move_one = [&](Id target_cid, std::size_t target_seg_idx,
                            bool has_split_override,
                            double split_override) -> bool {
    const auto t_cit = conns_.find(target_cid);
    const auto t_rit = routes_.find(target_cid);
    if (t_cit == conns_.end() || t_rit == routes_.end() ||
        t_rit->second.points.size() < 2) {
      return false;
    }
    const Conn& conn = t_cit->second;
    const auto& src = blocks_.at(conn.src);
    const auto& dst = blocks_.at(conn.dst);
    const Pin sp = FindPin(src, conn.sp);
    const Pin dp = FindPin(dst, conn.dp);
    const Point a = PinPosition(src.rect, sp);
    const Point b = PinPosition(dst.rect, dp);
    const std::vector<Point>& old_pts = t_rit->second.points;
    if (target_seg_idx + 1 >= old_pts.size()) {
      return false;
    }
    const Point u = old_pts[target_seg_idx];
    const Point v = old_pts[target_seg_idx + 1];
    const unsigned dir = OrthoDir(u, v);
    if (!dir) {
      return false;
    }
    const bool is_vert = (dir & (kUp | kDown)) != 0;
    std::vector<Point> cand;

    if (old_pts.size() >= 4 && target_seg_idx >= 1 &&
        target_seg_idx + 2 < old_pts.size()) {
      cand = old_pts;
      if (is_vert) {
        cand[target_seg_idx].x = new_coord;
        cand[target_seg_idx + 1].x = new_coord;
      } else {
        cand[target_seg_idx].y = new_coord;
        cand[target_seg_idx + 1].y = new_coord;
      }
    } else if (old_pts.size() == 2) {
      if (is_vert) {
        if (std::abs(new_coord - a.x) <= 1e-6) {
          cand = {a, b};
        } else {
          const unsigned need_dir = (new_coord > a.x) ? kRight : kLeft;
          if ((sp.dirs & need_dir) && (dp.dirs & need_dir)) {
            cand = {a, {new_coord, a.y}, {new_coord, b.y}, b};
          } else {
            const double span = std::abs(b.y - a.y);
            double y_exit = a.y;
            double y_enter = b.y;
            if (b.y > a.y + 4.0 && (sp.dirs & kDown) && (dp.dirs & kUp)) {
              const double stub = std::min(20.0, std::max(2.0, span * 0.25));
              y_exit = a.y + stub;
              y_enter = b.y - stub;
            } else if (a.y > b.y + 4.0 && (sp.dirs & kUp) &&
                       (dp.dirs & kDown)) {
              const double stub = std::min(20.0, std::max(2.0, span * 0.25));
              y_exit = a.y - stub;
              y_enter = b.y + stub;
            } else {
              const double stub = std::max(cfg_.buffer + 4.0, 12.0);
              y_exit =
                  a.y + ((sp.dirs & kUp) && !(sp.dirs & kDown) ? -stub : stub);
              y_enter =
                  b.y + ((dp.dirs & kDown) && !(dp.dirs & kUp) ? stub : -stub);
            }
            cand = {a,
                    {a.x, y_exit},
                    {new_coord, y_exit},
                    {new_coord, y_enter},
                    {b.x, y_enter},
                    b};
          }
        }
      } else {
        if (std::abs(new_coord - a.y) <= 1e-6) {
          cand = {a, b};
        } else {
          const unsigned need_dir = (new_coord > a.y) ? kDown : kUp;
          if ((sp.dirs & need_dir) && (dp.dirs & need_dir)) {
            cand = {a, {a.x, new_coord}, {b.x, new_coord}, b};
          } else {
            const double span = std::abs(b.x - a.x);
            double x_exit = a.x;
            double x_enter = b.x;
            if (b.x > a.x + 4.0 && (sp.dirs & kRight) && (dp.dirs & kLeft)) {
              const double stub = std::min(20.0, std::max(2.0, span * 0.25));
              x_exit = a.x + stub;
              x_enter = b.x - stub;
            } else if (a.x > b.x + 4.0 && (sp.dirs & kLeft) &&
                       (dp.dirs & kRight)) {
              const double stub = std::min(20.0, std::max(2.0, span * 0.25));
              x_exit = a.x - stub;
              x_enter = b.x + stub;
            } else {
              const double stub = std::max(cfg_.buffer + 4.0, 12.0);
              x_exit = a.x + ((sp.dirs & kLeft) && !(sp.dirs & kRight) ? -stub
                                                                       : stub);
              x_enter =
                  b.x +
                  ((dp.dirs & kRight) && !(dp.dirs & kLeft) ? stub : -stub);
            }
            cand = {a,
                    {x_exit, a.y},
                    {x_exit, new_coord},
                    {x_enter, new_coord},
                    {x_enter, b.y},
                    b};
          }
        }
      }
    } else if (target_seg_idx == 0) {
      cand.push_back(old_pts.front());
      if (is_vert) {
        const double split_y =
            has_split_override ? split_override : 0.5 * (u.y + v.y);
        cand.push_back({u.x, split_y});
        cand.push_back({new_coord, split_y});
        cand.push_back({new_coord, v.y});
      } else {
        const double split_x =
            has_split_override ? split_override : 0.5 * (u.x + v.x);
        cand.push_back({split_x, u.y});
        cand.push_back({split_x, new_coord});
        cand.push_back({v.x, new_coord});
      }
      for (std::size_t k = 2; k < old_pts.size(); ++k) {
        cand.push_back(old_pts[k]);
      }
    } else {
      for (std::size_t k = 0; k + 2 < old_pts.size(); ++k) {
        cand.push_back(old_pts[k]);
      }
      if (is_vert) {
        const double split_y =
            has_split_override ? split_override : 0.5 * (u.y + v.y);
        cand.push_back({new_coord, u.y});
        cand.push_back({new_coord, split_y});
        cand.push_back({v.x, split_y});
      } else {
        const double split_x =
            has_split_override ? split_override : 0.5 * (u.x + v.x);
        cand.push_back({u.x, new_coord});
        cand.push_back({split_x, new_coord});
        cand.push_back({split_x, v.y});
      }
      cand.push_back(old_pts.back());
    }

    cand = SimplifyOrtho(std::move(cand));
    if (cand.size() < 2) {
      return false;
    }
    for (std::size_t j = 1; j < cand.size(); ++j) {
      if (!OrthoDir(cand[j - 1], cand[j])) {
        return false;
      }
    }

    Route updated = t_rit->second;
    updated.method = RouteMethod::kReuse;
    updated.user_modified = true;
    updated.outcome = Outcome::kNone;
    std::vector<Point> validated = cand;
    const bool was_tight = tight_nudged_conns_.count(target_cid) > 0;
    bool keep_tight = false;
    if (ValidateAndSimplifyRoute(conn, &validated)) {
      updated.points = std::move(validated);
      updated.status = Status::kValid;
    } else if (was_tight && ((validated = cand),
                             ValidateAndSimplifyRoute(conn, &validated,
                                                      cfg_.tight_clearance))) {
      updated.points = std::move(validated);
      updated.status = Status::kValid;
      keep_tight = true;
    } else {
      updated.points = std::move(cand);
      updated.status = Status::kDisplayOnly;
    }
    Publish(target_cid, std::move(updated), keep_tight);
    return true;
  };

  if (!apply_move_one(conn_id, seg_index, false, 0.0)) {
    return false;
  }
  if (changed_out) {
    changed_out->clear();
    changed_out->push_back(conn_id);
  }
  for (const SiblingSeg& sib : siblings) {
    const bool share_split = (base_end_kind != EndKind::kNotEnd) &&
                             (base_end_kind == sib.end_kind) &&
                             (sib.ov_k1 > sib.ov_k0 + 1e-3);
    double clamped_split = base_split_coord;
    if (share_split) {
      const double margin = std::min(1.0, 0.25 * (sib.ov_k1 - sib.ov_k0));
      clamped_split =
          std::clamp(base_split_coord, sib.ov_k0 + margin, sib.ov_k1 - margin);
    }
    if (apply_move_one(sib.cid, sib.seg_idx, share_split, clamped_split) &&
        changed_out) {
      changed_out->push_back(sib.cid);
    }
  }
  return true;
}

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
  for (Id cid : targets) {
    auto rit = routes_.find(cid);
    if (rit != routes_.end()) {
      rit->second.user_modified = false;
      rit->second.status = Status::kPending;
      rit->second.points.clear();
    }
    tight_nudged_conns_.erase(cid);
  }
  const std::vector<Id> changed(targets.begin(), targets.end());
  if (changed.size() >= 64) {
    std::vector<Route> results(changed.size());
    std::atomic<size_t> next{0};
    auto work = [&] {
      for (;;) {
        const size_t i = next.fetch_add(1, std::memory_order_relaxed);
        if (i >= changed.size()) {
          return;
        }
        results[i] = SolveOne(std::as_const(conns_).at(changed[i]),
                              /*settled=*/true, /*force_auto_route=*/true,
                              /*allow_congestion=*/true);
      }
    };
    const unsigned threads = std::max(1u, std::thread::hardware_concurrency());
    const size_t worker_count = std::min<size_t>(threads, changed.size());
    std::vector<std::future<void>> workers;
    workers.reserve(worker_count > 1 ? worker_count - 1 : 0);
    for (size_t i = 1; i < worker_count; ++i) {
      workers.push_back(std::async(std::launch::async, work));
    }
    work();
    for (auto& w : workers) {
      w.get();
    }
    for (size_t i = 0; i < changed.size(); ++i) {
      Publish(changed[i], std::move(results[i]));
    }
  } else {
    std::vector<Route> results;
    results.reserve(changed.size());
    for (Id cid : changed) {
      results.push_back(SolveOne(conns_.at(cid), /*settled=*/true,
                                 /*force_auto_route=*/true,
                                 /*allow_congestion=*/true));
    }
    for (size_t i = 0; i < changed.size(); ++i) {
      Publish(changed[i], std::move(results[i]));
    }
  }
  if (cfg_.enable_channel_nudging) {
    const std::vector<Id> nudged = ApplyChannelNudging(changed, false, true);
    targets.insert(nudged.begin(), nudged.end());
  }
  return {targets.begin(), targets.end()};
}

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

  constexpr double kEps = 1e-3;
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

    auto push_joint = [&](Point p) {
      for (const Point& term : group_terminals) {
        if (near_pt(p, term)) {
          return;
        }
      }
      raw_joints.push_back(p);
    };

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
    g_start = g_end;
  }

  if (raw_joints.empty()) {
    return {};
  }
  std::sort(raw_joints.begin(), raw_joints.end(), [](Point a, Point b) {
    return a.x != b.x ? a.x < b.x : a.y < b.y;
  });
  std::vector<Point> out;
  out.reserve(raw_joints.size());
  for (const Point p : raw_joints) {
    bool dup = false;
    for (std::size_t k = out.size(); k > 0; --k) {
      const Point& prev = out[k - 1];
      if (p.x - prev.x > kEps) {
        break;
      }
      if (std::abs(p.y - prev.y) <= kEps) {
        dup = true;
        break;
      }
    }
    if (!dup) {
      out.push_back(p);
    }
  }
  return out;
}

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

void LocalOrthogonalRouter::RouteAllParallel(unsigned threads,
                                             bool reset_user_modified) {
  if (reset_user_modified) {
    tight_nudged_conns_.clear();
    dirty_.clear();
    for (auto& entry : routes_) {
      entry.second.points.clear();
      entry.second.method = RouteMethod::kNone;
      entry.second.status = Status::kPending;
      entry.second.user_modified = false;
    }
  }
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
  std::atomic<size_t> next{0};
  auto work = [&] {
    for (;;) {
      const size_t i = next.fetch_add(1, std::memory_order_relaxed);
      if (i >= ids.size()) {
        return;
      }
      result[i] = SolveOne(std::as_const(conns_).at(ids[i]), false);
    }
  };
  if (!threads) {
    threads = std::max(1u, std::thread::hardware_concurrency());
  }
  std::vector<std::future<void>> workers;
  for (size_t i = 1; i < std::min<size_t>(threads, ids.size()); ++i) {
    workers.push_back(std::async(std::launch::async, work));
  }
  work();
  for (auto& w : workers) {
    w.get();
  }
  for (size_t i = 0; i < ids.size(); ++i) {
    Publish(ids[i], std::move(result[i]));
  }
  if (cfg_.enable_channel_nudging) {
    (void)ApplyChannelNudging({}, true);
  }
}

void LocalOrthogonalRouter::ExportRegionToSvg(
    const std::string& path, Rect viewport,
    const std::vector<Id>& highlight) const {
  CheckBox(viewport);
  std::ofstream f(std::filesystem::u8path(path));
  f.exceptions(std::ios::badbit | std::ios::failbit);
  f.imbue(std::locale::classic());
  f.precision(15);
  f << "<svg xmlns='http://www.w3.org/2000/svg' viewBox='" << viewport.l << ' '
    << viewport.t << ' ' << viewport.r - viewport.l << ' '
    << viewport.b - viewport.t << "'>\n";
  for (Id id : index_.Query(viewport)) {
    const auto& b = blocks_.at(id);
    const Rect r = b.rect;
    f << "<rect x='" << r.l << "' y='" << r.t << "' width='" << r.r - r.l
      << "' height='" << r.b - r.t << "' fill='lightgray'/>\n";
    for (const auto& pin : b.pins) {
      const Point p = PinPosition(r, pin);
      f << "<circle cx='" << p.x << "' cy='" << p.y << "' r='3'/>\n";
    }
  }
  const std::set<Id> hi(highlight.begin(), highlight.end());
  std::vector<Id> route_ids;
  route_ids.reserve(routes_.size());
  for (const auto& entry : routes_) {
    route_ids.push_back(entry.first);
  }
  std::sort(route_ids.begin(), route_ids.end());
  for (Id rid : route_ids) {
    const auto& entry = *routes_.find(rid);
    const auto p = entry.second.status == Status::kPending
                       ? Preview(entry.first)
                       : entry.second.points;
    bool visible = false;
    for (size_t i = 1; i < p.size(); ++i) {
      visible |= Box(p[i - 1], p[i]).Intersects(viewport);
    }
    if (!visible) {
      continue;
    }
    f << "<polyline data-id='" << entry.first << "' fill='none' stroke='"
      << (entry.second.status != Status::kValid ? "red"
          : hi.count(entry.first)               ? "blue"
                                                : "#667")
      << (entry.second.status == Status::kPending ? "' stroke-dasharray='4 3"
                                                  : "")
      << "' points='";
    for (const Point pt : p) {
      f << pt.x << ',' << pt.y << ' ';
    }
    f << "'/>\n";
  }
  f << "</svg>\n";
}

}  // namespace localroute
