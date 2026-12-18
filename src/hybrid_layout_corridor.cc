// Cross-domain corridor routing and finalization for hybrid diagrams:
// sense/drive routing between zones and intra-domain wire reverification.
// See docs/guide/09_electrical_and_hybrid_layout.md

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <unordered_set>
#include <utility>
#include <vector>

#include "hybrid_layout_internal.h"
#include "layout_common_internal.h"

namespace localroute {
namespace hybrid_detail {
namespace {

struct CrossItem {
  Id cid = 0;
  double lo_x = 0.0;
  double hi_x = 0.0;
  double manhattan_len = 0.0;
  bool is_docked = false;
};

struct CandRoute {
  std::vector<Point> pts;
  bool uses_track = false;
  std::size_t track_idx = 0;
  double track_hi_x = 0.0;
  bool uses_left_perim = false;
  bool uses_right_perim = false;
  bool uses_top_perim = false;
};

struct CorridorRoutingState {
  const HybridLayoutContext* ctx = nullptr;
  const SpatialGridIndex* grid_index = nullptr;
  double lower_all_l = std::numeric_limits<double>::max();
  double lower_all_r = std::numeric_limits<double>::lowest();
  bool has_lower_all = false;
  double track_base_y = 0.0;
  std::size_t left_perim_idx = 0;
  std::size_t right_perim_idx = 0;
  std::size_t top_perim_idx = 0;
  std::vector<double> track_ends;
  std::vector<std::vector<Point>> accepted_cross_wires;
};

bool OrthoSegProperlyCrosses(Point a0, Point a1, Point b0, Point b1) {
  const bool a_h = std::abs(a0.y - a1.y) <= kGeomEps;
  const bool a_v = std::abs(a0.x - a1.x) <= kGeomEps;
  const bool b_h = std::abs(b0.y - b1.y) <= kGeomEps;
  const bool b_v = std::abs(b0.x - b1.x) <= kGeomEps;
  if (a_h && b_v) {
    const double hx0 = std::min(a0.x, a1.x);
    const double hx1 = std::max(a0.x, a1.x);
    const double hy = 0.5 * (a0.y + a1.y);
    const double vx = 0.5 * (b0.x + b1.x);
    const double vy0 = std::min(b0.y, b1.y);
    const double vy1 = std::max(b0.y, b1.y);
    return vx > hx0 + kGeomEps && vx < hx1 - kGeomEps && hy > vy0 + kGeomEps &&
           hy < vy1 - kGeomEps;
  }
  if (a_v && b_h) {
    const double hx0 = std::min(b0.x, b1.x);
    const double hx1 = std::max(b0.x, b1.x);
    const double hy = 0.5 * (b0.y + b1.y);
    const double vx = 0.5 * (a0.x + a1.x);
    const double vy0 = std::min(a0.y, a1.y);
    const double vy1 = std::max(a0.y, a1.y);
    return vx > hx0 + kGeomEps && vx < hx1 - kGeomEps && hy > vy0 + kGeomEps &&
           hy < vy1 - kGeomEps;
  }
  return false;
}

bool ConflictsWithExistingWires(const CorridorRoutingState& st,
                                const std::vector<Point>& pts) {
  auto hits_wire_segs = [&](const std::vector<Point>& other) -> bool {
    for (std::size_t i = 1; i < pts.size(); ++i) {
      for (std::size_t j = 1; j < other.size(); ++j) {
        if (OrthoSegmentsCollinearOverlap(pts[i - 1], pts[i], other[j - 1],
                                          other[j])) {
          return true;
        }
      }
    }
    return false;
  };
  for (const auto& prev : st.accepted_cross_wires) {
    if (hits_wire_segs(prev)) {
      return true;
    }
  }
  for (const auto& rkv : st.ctx->phys_res.layered_routes) {
    if (hits_wire_segs(rkv.second)) {
      return true;
    }
  }
  for (const auto& rkv : st.ctx->shifted_ctrl_routes) {
    if (hits_wire_segs(rkv.second)) {
      return true;
    }
  }
  return false;
}

std::size_t CountProperCrossings(const CorridorRoutingState& st,
                                 const std::vector<Point>& pts) {
  const std::size_t total_routes = st.accepted_cross_wires.size() +
                                   st.ctx->phys_res.layered_routes.size() +
                                   st.ctx->shifted_ctrl_routes.size();
  if (total_routes > 250) {
    return 0;
  }
  auto count_against = [&](const std::vector<Point>& other) -> std::size_t {
    std::size_t c_cnt = 0;
    for (std::size_t i = 1; i < pts.size(); ++i) {
      for (std::size_t j = 1; j < other.size(); ++j) {
        if (OrthoSegProperlyCrosses(pts[i - 1], pts[i], other[j - 1],
                                    other[j])) {
          ++c_cnt;
        }
      }
    }
    return c_cnt;
  };
  std::size_t sum = 0;
  for (const auto& prev : st.accepted_cross_wires) {
    sum += count_against(prev);
  }
  for (const auto& rkv : st.ctx->phys_res.layered_routes) {
    sum += count_against(rkv.second);
  }
  for (const auto& rkv : st.ctx->shifted_ctrl_routes) {
    sum += count_against(rkv.second);
  }
  return sum;
}

void ReverifyIntraDomainRoutes(
    HybridLayoutContext* ctx, const SpatialGridIndex& grid_index,
    std::unordered_set<Id>* fallback_set,
    std::vector<std::pair<Id, std::vector<Point>>>* accepted_routes,
    LayoutResult* result) {
  const double obs_buf = ctx->params.obs_buf;

  for (Id fcid : ctx->phys_res.fallback_route_conns) {
    fallback_set->insert(fcid);
  }
  for (Id fcid : ctx->ctrl_res.fallback_route_conns) {
    fallback_set->insert(fcid);
  }

  for (auto& rkv : ctx->phys_res.layered_routes) {
    const auto cit = ctx->conns.find(rkv.first);
    if (cit == ctx->conns.end()) {
      continue;
    }
    if (ValidateAndSimplifyHybridRoute(grid_index, ctx->working_blocks,
                                       ctx->final_rects, cit->second, obs_buf,
                                       &rkv.second)) {
      result->route_methods[rkv.first] = RouteMethod::kElectrical;
      accepted_routes->push_back(std::move(rkv));
    } else {
      fallback_set->insert(rkv.first);
    }
  }

  std::unordered_set<Id> ctrl_routed_ids;
  for (auto& rkv : ctx->shifted_ctrl_routes) {
    const auto cit = ctx->conns.find(rkv.first);
    if (cit == ctx->conns.end()) {
      continue;
    }
    if (ValidateAndSimplifyHybridRoute(grid_index, ctx->working_blocks,
                                       ctx->final_rects, cit->second, obs_buf,
                                       &rkv.second)) {
      ctrl_routed_ids.insert(rkv.first);
      result->route_methods[rkv.first] = RouteMethod::kLayered;
      accepted_routes->push_back(std::move(rkv));
    } else {
      fallback_set->insert(rkv.first);
    }
  }
  for (const auto& kv : ctx->rem_ctrl_conns) {
    if (!ctrl_routed_ids.count(kv.first)) {
      fallback_set->insert(kv.first);
    }
  }
  for (const auto& kv : ctx->ctrl_conns) {
    if (!ctx->rem_ctrl_conns.count(kv.first) &&
        !ctrl_routed_ids.count(kv.first)) {
      fallback_set->insert(kv.first);
    }
  }
}

std::vector<CrossItem> CollectAndSortCrossDomainItems(
    const HybridLayoutContext& ctx, std::unordered_set<Id>* fallback_set) {
  const double stub_dist = ctx.params.stub_dist;
  std::vector<CrossItem> cross_items;
  cross_items.reserve(ctx.cross_conn_ids.size());

  for (Id cid : ctx.cross_conn_ids) {
    const auto cit = ctx.conns.find(cid);
    if (cit == ctx.conns.end()) {
      fallback_set->insert(cid);
      continue;
    }
    const Conn& c = cit->second;
    const auto swb = ctx.working_blocks.find(c.src);
    const auto dwb = ctx.working_blocks.find(c.dst);
    const auto sfr = ctx.final_rects.find(c.src);
    const auto dfr = ctx.final_rects.find(c.dst);
    if (swb == ctx.working_blocks.end() || dwb == ctx.working_blocks.end() ||
        sfr == ctx.final_rects.end() || dfr == ctx.final_rects.end()) {
      fallback_set->insert(cid);
      continue;
    }
    const Pin* sp = FindPinPtr(swb->second, c.sp);
    const Pin* dp = FindPinPtr(dwb->second, c.dp);
    if (!sp || !dp) {
      fallback_set->insert(cid);
      continue;
    }
    const Point a = PinPosition(sfr->second, *sp);
    const Point b = PinPosition(dfr->second, *dp);
    const Point a_exit = StepFromPin(a, PrimaryPinDir(sp->dirs), stub_dist);
    const Point b_exit = StepFromPin(b, PrimaryPinDir(dp->dirs), stub_dist);
    if (!FinitePt(a_exit) || !FinitePt(b_exit)) {
      fallback_set->insert(cid);
      continue;
    }
    const bool docked = (ctx.docked_ctrl_set.count(c.src) > 0 ||
                         ctx.docked_ctrl_set.count(c.dst) > 0);
    const double mlen =
        std::abs(a_exit.x - b_exit.x) + std::abs(a_exit.y - b_exit.y);
    cross_items.push_back({cid, std::min(a_exit.x, b_exit.x),
                           std::max(a_exit.x, b_exit.x), mlen, docked});
  }

  const bool order_by_len = (cross_items.size() <= 16);
  std::sort(cross_items.begin(), cross_items.end(),
            [order_by_len](const CrossItem& a, const CrossItem& b) {
              if (a.is_docked != b.is_docked) {
                return a.is_docked;
              }
              if (order_by_len) {
                if (OrderedDoubleLess(a.manhattan_len, b.manhattan_len)) {
                  return true;
                }
                if (OrderedDoubleLess(b.manhattan_len, a.manhattan_len)) {
                  return false;
                }
              }
              if (OrderedDoubleLess(a.lo_x, b.lo_x)) {
                return true;
              }
              if (OrderedDoubleLess(b.lo_x, a.lo_x)) {
                return false;
              }
              if (OrderedDoubleLess(a.hi_x, b.hi_x)) {
                return true;
              }
              if (OrderedDoubleLess(b.hi_x, a.hi_x)) {
                return false;
              }
              return a.cid < b.cid;
            });
  return cross_items;
}

void RouteSingleCrossDomainEdge(
    const CrossItem& item, CorridorRoutingState* st,
    std::unordered_set<Id>* fallback_set,
    std::vector<std::pair<Id, std::vector<Point>>>* accepted_routes,
    LayoutResult* result) {
  const HybridLayoutContext& ctx = *st->ctx;
  const double safe_grid_snap = ctx.params.safe_grid_snap;
  const double obs_buf = ctx.params.obs_buf;
  const double stub_dist = ctx.params.stub_dist;
  const double track_step = ctx.params.track_step;
  const double track_pitch = ctx.params.track_pitch;

  const Conn& c = ctx.conns.at(item.cid);
  const auto swb = ctx.working_blocks.find(c.src);
  const auto dwb = ctx.working_blocks.find(c.dst);
  const auto sfr = ctx.final_rects.find(c.src);
  const auto dfr = ctx.final_rects.find(c.dst);
  if (swb == ctx.working_blocks.end() || dwb == ctx.working_blocks.end() ||
      sfr == ctx.final_rects.end() || dfr == ctx.final_rects.end()) {
    fallback_set->insert(item.cid);
    return;
  }
  const Pin* sp = FindPinPtr(swb->second, c.sp);
  const Pin* dp = FindPinPtr(dwb->second, c.dp);
  if (!sp || !dp) {
    fallback_set->insert(item.cid);
    return;
  }
  const Point a = PinPosition(sfr->second, *sp);
  const Point b = PinPosition(dfr->second, *dp);
  const unsigned sd = PrimaryPinDir(sp->dirs);
  const unsigned dd = PrimaryPinDir(dp->dirs);
  const Point a_exit = StepFromPin(a, sd, stub_dist);
  const Point b_exit = StepFromPin(b, dd, stub_dist);

  bool has_best = false;
  CandRoute best_cand;
  std::size_t best_crossings = std::numeric_limits<std::size_t>::max();
  double best_score = std::numeric_limits<double>::infinity();

  auto eval_cand = [&](CandRoute cand) {
    if (!ValidateAndSimplifyHybridRoute(*st->grid_index, ctx.working_blocks,
                                        ctx.final_rects, c, obs_buf,
                                        &cand.pts) ||
        ConflictsWithExistingWires(*st, cand.pts)) {
      return;
    }
    const std::size_t crossings = CountProperCrossings(*st, cand.pts);
    const std::size_t bends =
        (cand.pts.size() >= 2) ? (cand.pts.size() - 2) : 0;
    double mlen = 0.0;
    for (std::size_t i = 1; i < cand.pts.size(); ++i) {
      mlen += std::abs(cand.pts[i].x - cand.pts[i - 1].x) +
              std::abs(cand.pts[i].y - cand.pts[i - 1].y);
    }
    const double score = static_cast<double>(crossings) * 10000.0 +
                         static_cast<double>(bends) * 80.0 + mlen;
    if (!has_best || score < best_score - 1e-6) {
      has_best = true;
      best_crossings = crossings;
      best_score = score;
      best_cand = std::move(cand);
    }
  };

  // 1) Direct / non-corridor candidates.
  if (std::abs(a.y - b.y) <= kGeomEps &&
      ((sd == kRight && dd == kLeft && b.x > a.x) ||
       (sd == kLeft && dd == kRight && b.x < a.x))) {
    eval_cand({{a, b}});
  }
  if (std::abs(a.x - b.x) <= kGeomEps &&
      ((sd == kDown && dd == kUp && b.y > a.y) ||
       (sd == kUp && dd == kDown && b.y < a.y))) {
    eval_cand({{a, b}});
  }
  if ((sd & (kLeft | kRight)) && (dd & (kLeft | kRight))) {
    const double mid_x = 0.5 * (a_exit.x + b_exit.x);
    eval_cand({{a, a_exit, {mid_x, a_exit.y}, {mid_x, b_exit.y}, b_exit, b}});
  }
  if ((sd & (kUp | kDown)) && (dd & (kUp | kDown))) {
    const double mid_y = 0.5 * (a_exit.y + b_exit.y);
    eval_cand({{a, a_exit, {a_exit.x, mid_y}, {b_exit.x, mid_y}, b_exit, b}});
  }
  eval_cand({{a, a_exit, {b_exit.x, a_exit.y}, b_exit, b}});
  eval_cand({{a, a_exit, {a_exit.x, b_exit.y}, b_exit, b}});

  if (item.is_docked) {
    if (!has_best) {
      const double union_t = std::min(sfr->second.t, dfr->second.t);
      const double union_b = std::max(sfr->second.b, dfr->second.b);
      for (int k = 0; k < 3; ++k) {
        const double off =
            obs_buf + stub_dist + static_cast<double>(k) * track_pitch;
        const double top_y = SnapOutward(union_t - off, safe_grid_snap, true);
        const double bot_y = SnapOutward(union_b + off, safe_grid_snap, false);
        eval_cand(
            {{a, a_exit, {a_exit.x, top_y}, {b_exit.x, top_y}, b_exit, b}});
        eval_cand(
            {{a, a_exit, {a_exit.x, bot_y}, {b_exit.x, bot_y}, b_exit, b}});
      }
    }
    if (has_best) {
      result->route_methods[item.cid] = RouteMethod::kLayered;
      st->accepted_cross_wires.push_back(best_cand.pts);
      accepted_routes->emplace_back(item.cid, std::move(best_cand.pts));
    } else {
      fallback_set->insert(item.cid);
    }
    return;
  }

  // 2) Allocated corridor tracks strictly inside [corridor_lo_y,
  // corridor_hi_y].
  if (!has_best || best_crossings > 0) {
    for (std::size_t t_idx = 0; t_idx <= st->track_ends.size(); ++t_idx) {
      const double track_y =
          st->track_base_y + static_cast<double>(t_idx) * track_pitch;
      if (!std::isfinite(track_y) ||
          ctx.corridor_hi_y < ctx.corridor_lo_y - kGeomEps ||
          track_y > ctx.corridor_hi_y + kGeomEps) {
        break;
      }
      if (t_idx < st->track_ends.size() &&
          st->track_ends[t_idx] + track_step > item.lo_x) {
        continue;
      }
      CandRoute cand;
      cand.pts = {a,      a_exit, {a_exit.x, track_y}, {b_exit.x, track_y},
                  b_exit, b};
      cand.uses_track = true;
      cand.track_idx = t_idx;
      cand.track_hi_x = item.hi_x;
      eval_cand(std::move(cand));
      if (has_best && best_crossings == 0) {
        break;
      }
    }
  }

  // 3) Clean outer-flank & top-perimeter candidates to avoid avoidable wire
  // crossings or blocked upper physical interiors.
  if (!has_best || best_crossings > 0) {
    const bool phys_is_src = (ctx.phys_block_set.count(c.src) > 0);
    const Point phys_pt = phys_is_src ? a : b;
    const Point phys_exit = phys_is_src ? a_exit : b_exit;
    const unsigned phys_dir = phys_is_src ? sd : dd;
    const Point ctrl_pt = phys_is_src ? b : a;
    const Point ctrl_exit = phys_is_src ? b_exit : a_exit;

    const double band_y_lo = std::min(a_exit.y, b_exit.y) - obs_buf;
    const double band_y_hi = std::max(a_exit.y, b_exit.y) + obs_buf;
    double band_l = std::min(a_exit.x, b_exit.x);
    double band_r = std::max(a_exit.x, b_exit.x);
    for (const auto& rkv : ctx.final_rects) {
      if (rkv.first == c.src || rkv.first == c.dst) {
        continue;
      }
      const Rect pbox =
          MakePaddedBox(rkv.second, ctx.GetHint(rkv.first), obs_buf);
      if (!FiniteRect(pbox)) {
        continue;
      }
      if (pbox.b >= band_y_lo && pbox.t <= band_y_hi) {
        band_l = std::min(band_l, pbox.l);
        band_r = std::max(band_r, pbox.r);
      }
    }
    const double glob_base_l =
        std::min({ctx.has_upper_escape_bbox ? ctx.upper_escape_bbox.l : band_l,
                  st->has_lower_all ? st->lower_all_l : band_l, band_l});
    const double glob_base_r =
        std::max({ctx.has_upper_escape_bbox ? ctx.upper_escape_bbox.r : band_r,
                  st->has_lower_all ? st->lower_all_r : band_r, band_r});
    const double flank_l_band =
        SnapOutward(band_l - stub_dist -
                        static_cast<double>(st->left_perim_idx) * track_pitch,
                    safe_grid_snap, true);
    const double flank_l_glob =
        SnapOutward(glob_base_l - stub_dist -
                        static_cast<double>(st->left_perim_idx) * track_pitch,
                    safe_grid_snap, true);
    const double flank_r_band =
        SnapOutward(band_r + stub_dist +
                        static_cast<double>(st->right_perim_idx) * track_pitch,
                    safe_grid_snap, false);
    const double flank_r_glob =
        SnapOutward(glob_base_r + stub_dist +
                        static_cast<double>(st->right_perim_idx) * track_pitch,
                    safe_grid_snap, false);

    auto try_flank = [&](double fx, bool is_left) {
      auto run_cand = [&](std::vector<Point> pts) {
        CandRoute cand;
        cand.pts = std::move(pts);
        cand.uses_left_perim = is_left;
        cand.uses_right_perim = !is_left;
        eval_cand(std::move(cand));
      };
      run_cand({a, a_exit, {fx, a_exit.y}, {fx, b_exit.y}, b_exit, b});

      auto collect_y_jogs = [&](const Point& ep) {
        std::vector<double> jogs;
        const double x_lo = std::min(fx, ep.x);
        const double x_hi = std::max(fx, ep.x);
        double occ_t = std::numeric_limits<double>::infinity();
        double occ_b = -std::numeric_limits<double>::infinity();
        for (const auto& rkv : ctx.final_rects) {
          if (rkv.first == c.src || rkv.first == c.dst) {
            continue;
          }
          const Rect pbox =
              MakePaddedBox(rkv.second, ctx.GetHint(rkv.first), obs_buf);
          if (!FiniteRect(pbox)) {
            continue;
          }
          if (pbox.t <= ep.y + 1.0 && pbox.b >= ep.y - 1.0 &&
              pbox.r >= x_lo - 1.0 && pbox.l <= x_hi + 1.0) {
            occ_t = std::min(occ_t, pbox.t);
            occ_b = std::max(occ_b, pbox.b);
          }
        }
        if (std::isfinite(occ_t) && std::isfinite(occ_b)) {
          jogs.push_back(SnapOutward(occ_t - 6.0, safe_grid_snap, true));
          jogs.push_back(SnapOutward(occ_b + 6.0, safe_grid_snap, false));
          jogs.push_back(SnapOutward(occ_t - stub_dist, safe_grid_snap, true));
          jogs.push_back(SnapOutward(occ_b + stub_dist, safe_grid_snap, false));
        }
        return jogs;
      };
      for (double yj : collect_y_jogs(b_exit)) {
        run_cand(
            {a, a_exit, {fx, a_exit.y}, {fx, yj}, {b_exit.x, yj}, b_exit, b});
      }
      for (double yj : collect_y_jogs(a_exit)) {
        run_cand(
            {a, a_exit, {a_exit.x, yj}, {fx, yj}, {fx, b_exit.y}, b_exit, b});
      }
    };
    for (double fx : {flank_l_band, flank_l_glob}) {
      try_flank(fx, true);
    }
    for (double fx : {flank_r_band, flank_r_glob}) {
      try_flank(fx, false);
    }

    if (ctx.has_upper_escape_bbox) {
      const double perim_top_y =
          SnapOutward(ctx.upper_escape_bbox.t - stub_dist -
                          static_cast<double>(st->top_perim_idx) * track_pitch,
                      safe_grid_snap, true);
      for (int side = 0; side < 2; ++side) {
        const bool is_left = (side == 0);
        const double fx = is_left ? flank_l_glob : flank_r_glob;
        CandRoute cand;
        cand.pts = {phys_pt,
                    phys_exit,
                    {phys_exit.x, perim_top_y},
                    {fx, perim_top_y},
                    {fx, ctrl_exit.y},
                    ctrl_exit,
                    ctrl_pt};
        if (!phys_is_src) {
          std::reverse(cand.pts.begin(), cand.pts.end());
        }
        cand.uses_top_perim = true;
        cand.uses_left_perim = is_left;
        cand.uses_right_perim = !is_left;
        eval_cand(std::move(cand));
      }
    }

    // Fallback: corridor-coupled perimeter escape when all tighter routes
    // failed.
    if (!has_best && ctx.has_phys_busbar && ctx.has_upper_escape_bbox &&
        ctx.corridor_hi_y >= ctx.corridor_lo_y - kGeomEps) {
      const bool prefer_left = (phys_pt.x - ctx.upper_escape_bbox.l) <=
                               (ctx.upper_escape_bbox.r - phys_pt.x);
      const double perim_x = prefer_left ? flank_l_glob : flank_r_glob;
      const double perim_top_y =
          SnapOutward(ctx.upper_escape_bbox.t - stub_dist -
                          static_cast<double>(st->top_perim_idx) * track_pitch,
                      safe_grid_snap, true);

      for (std::size_t ti = 0; ti <= st->track_ends.size() && !has_best; ++ti) {
        const double ty =
            st->track_base_y + static_cast<double>(ti) * track_pitch;
        if (!std::isfinite(ty) || ty > ctx.corridor_hi_y + kGeomEps) {
          break;
        }
        std::vector<CandRoute> pcands;
        if (phys_dir == kUp) {
          CandRoute c0;
          c0.pts = {phys_pt,
                    phys_exit,
                    {phys_exit.x, perim_top_y},
                    {perim_x, perim_top_y},
                    {perim_x, ty},
                    {ctrl_exit.x, ty},
                    ctrl_exit,
                    ctrl_pt};
          c0.uses_top_perim = true;
          pcands.push_back(std::move(c0));
        } else {
          CandRoute c0;
          c0.pts = {phys_pt,       phys_exit,         {perim_x, phys_exit.y},
                    {perim_x, ty}, {ctrl_exit.x, ty}, ctrl_exit,
                    ctrl_pt};
          pcands.push_back(std::move(c0));
          CandRoute c1;
          c1.pts = {phys_pt,
                    phys_exit,
                    {phys_exit.x, perim_top_y},
                    {perim_x, perim_top_y},
                    {perim_x, ty},
                    {ctrl_exit.x, ty},
                    ctrl_exit,
                    ctrl_pt};
          c1.uses_top_perim = true;
          pcands.push_back(std::move(c1));
        }
        for (CandRoute& cand : pcands) {
          if (!phys_is_src) {
            std::reverse(cand.pts.begin(), cand.pts.end());
          }
          cand.uses_track = true;
          cand.track_idx = ti;
          cand.track_hi_x = std::max({perim_x, ctrl_exit.x, item.hi_x});
          cand.uses_left_perim = prefer_left;
          cand.uses_right_perim = !prefer_left;
          eval_cand(std::move(cand));
          if (has_best) {
            break;
          }
        }
      }
    }
  }

  if (has_best) {
    if (best_cand.uses_left_perim) {
      ++st->left_perim_idx;
    }
    if (best_cand.uses_right_perim) {
      ++st->right_perim_idx;
    }
    if (best_cand.uses_top_perim) {
      ++st->top_perim_idx;
    }
    if (best_cand.uses_track) {
      if (best_cand.track_idx >= st->track_ends.size()) {
        st->track_ends.resize(best_cand.track_idx + 1,
                              std::numeric_limits<double>::lowest());
      }
      st->track_ends[best_cand.track_idx] =
          std::max(st->track_ends[best_cand.track_idx], best_cand.track_hi_x);
    }
    result->route_methods[item.cid] = RouteMethod::kLayered;
    st->accepted_cross_wires.push_back(best_cand.pts);
    accepted_routes->emplace_back(item.cid, std::move(best_cand.pts));
  } else {
    fallback_set->insert(item.cid);
  }
}

void RouteCrossDomainCorridorEdges(
    const HybridLayoutContext& ctx, const SpatialGridIndex& grid_index,
    std::unordered_set<Id>* fallback_set,
    std::vector<std::pair<Id, std::vector<Point>>>* accepted_routes,
    LayoutResult* result) {
  const std::vector<CrossItem> cross_items =
      CollectAndSortCrossDomainItems(ctx, fallback_set);

  CorridorRoutingState st;
  st.ctx = &ctx;
  st.grid_index = &grid_index;
  st.accepted_cross_wires.reserve(cross_items.size());

  const double obs_buf = ctx.params.obs_buf;
  for (const auto& kv : ctx.shifted_ctrl_rects) {
    const Rect pbox = MakePaddedBox(kv.second, ctx.GetHint(kv.first), obs_buf);
    if (FiniteRect(pbox)) {
      st.lower_all_l = std::min(st.lower_all_l, pbox.l);
      st.lower_all_r = std::max(st.lower_all_r, pbox.r);
      st.has_lower_all = true;
    }
  }
  st.track_base_y =
      SnapOutward(ctx.corridor_lo_y, ctx.params.safe_grid_snap, false);
  if (!std::isfinite(st.track_base_y)) {
    st.track_base_y = ctx.corridor_lo_y;
  }

  for (const CrossItem& item : cross_items) {
    RouteSingleCrossDomainEdge(item, &st, fallback_set, accepted_routes,
                               result);
  }
}

void MergeAndSortHybridResult(
    HybridLayoutContext* ctx,
    std::vector<std::pair<Id, std::vector<Point>>>* accepted_routes,
    const std::unordered_set<Id>& fallback_set, LayoutResult* result) {
  result->block_rects = ctx->phys_res.block_rects;
  result->block_rects.insert(result->block_rects.end(),
                             ctx->docked_rects.begin(),
                             ctx->docked_rects.end());
  result->block_rects.insert(result->block_rects.end(),
                             ctx->shifted_ctrl_rects.begin(),
                             ctx->shifted_ctrl_rects.end());
  std::sort(result->block_rects.begin(), result->block_rects.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result->block_flipped_states = ctx->phys_res.block_flipped_states;
  result->block_flipped_states.insert(result->block_flipped_states.end(),
                                      ctx->docked_flipped_states.begin(),
                                      ctx->docked_flipped_states.end());
  result->block_flipped_states.insert(
      result->block_flipped_states.end(),
      ctx->ctrl_res.block_flipped_states.begin(),
      ctx->ctrl_res.block_flipped_states.end());
  std::sort(result->block_flipped_states.begin(),
            result->block_flipped_states.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result->block_quarter_turns = ctx->phys_res.block_quarter_turns;
  result->block_quarter_turns.insert(result->block_quarter_turns.end(),
                                     ctx->ctrl_res.block_quarter_turns.begin(),
                                     ctx->ctrl_res.block_quarter_turns.end());
  std::sort(result->block_quarter_turns.begin(),
            result->block_quarter_turns.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result->block_updated_pins = ctx->phys_res.block_updated_pins;
  result->block_updated_pins.insert(result->block_updated_pins.end(),
                                    ctx->docked_updated_pins.begin(),
                                    ctx->docked_updated_pins.end());
  result->block_updated_pins.insert(result->block_updated_pins.end(),
                                    ctx->ctrl_res.block_updated_pins.begin(),
                                    ctx->ctrl_res.block_updated_pins.end());
  std::sort(result->block_updated_pins.begin(),
            result->block_updated_pins.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  {
    std::unordered_map<Id, Rect> merged_areas;
    merged_areas.reserve(ctx->phys_res.area_rects.size() +
                         ctx->shifted_ctrl_areas.size());
    auto insert_area_box = [&](Id aid, const Rect& box) {
      if (!IsFiniteValidRect(box)) {
        return;
      }
      auto it = merged_areas.find(aid);
      if (it == merged_areas.end()) {
        merged_areas.emplace(aid, box);
      } else {
        bool has_box = true;
        ExpandBoundingRect(&it->second, &has_box, box);
      }
    };
    auto merge_area_list = [&](const std::vector<std::pair<Id, Rect>>& list) {
      for (const auto& akv : list) {
        insert_area_box(akv.first, akv.second);
      }
    };
    merge_area_list(ctx->phys_res.area_rects);
    merge_area_list(ctx->shifted_ctrl_areas);
    if (ctx->cfg.respect_areas && !ctx->docked_rects.empty()) {
      const double safe_area_pad = ctx->params.safe_area_pad;
      const int max_depth = std::clamp(ctx->cfg.max_area_nesting_depth, 1, 8);
      for (const auto& kv : ctx->docked_rects) {
        const BlockLayoutHint dh = ctx->GetHint(kv.first);
        if (dh.area_id == 0 || !IsFiniteValidRect(kv.second)) {
          continue;
        }
        Rect box =
            ExpandAreaRect(PadBlockWithLabels(kv.second, dh), safe_area_pad);
        insert_area_box(dh.area_id, box);
        Id cur = dh.area_id;
        std::unordered_set<Id> seen{cur};
        for (int hop = 1; hop < max_depth; ++hop) {
          const auto pit = ctx->area_parent_map.find(cur);
          if (pit == ctx->area_parent_map.end() || pit->second == 0 ||
              !seen.insert(pit->second).second) {
            break;
          }
          box = ExpandAreaRect(box, safe_area_pad);
          insert_area_box(pit->second, box);
          cur = pit->second;
        }
      }
    }
    result->area_rects.reserve(merged_areas.size());
    for (const auto& akv : merged_areas) {
      result->area_rects.emplace_back(akv.first, akv.second);
    }
    std::sort(result->area_rects.begin(), result->area_rects.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
  }

  result->layered_routes = std::move(*accepted_routes);
  std::sort(result->layered_routes.begin(), result->layered_routes.end(),
            [](const auto& a, const auto& b) { return a.first < b.first; });

  result->fallback_route_conns.assign(fallback_set.begin(), fallback_set.end());
  std::sort(result->fallback_route_conns.begin(),
            result->fallback_route_conns.end());
  result->layer_count = ctx->ctrl_res.layer_count;
  result->feedback_edges_reversed = ctx->ctrl_res.feedback_edges_reversed;
  result->crossings_before = ctx->ctrl_res.crossings_before;
  result->crossings_after = ctx->ctrl_res.crossings_after;
  result->dummy_node_count = ctx->ctrl_res.dummy_node_count;
  result->global_bus_net_count = ctx->ctrl_res.global_bus_net_count;
}

void RecenterHybridResult(HybridLayoutContext* ctx, LayoutResult* result) {
  if (!ctx || !result || result->block_rects.empty()) {
    return;
  }
  for (const auto& kv : ctx->blocks) {
    if (ctx->GetHint(kv.first).locked) {
      return;
    }
  }

  Rect orig_bbox{};
  Rect new_bbox{};
  bool has_orig = false;
  bool has_new = false;
  for (const auto& kv : result->block_rects) {
    const auto bit = ctx->blocks.find(kv.first);
    if (bit != ctx->blocks.end()) {
      ExpandBoundingRect(&orig_bbox, &has_orig, bit->second.rect);
    }
    ExpandBoundingRect(&new_bbox, &has_new, kv.second);
  }
  if (!has_orig || !has_new) {
    return;
  }

  const double raw_dx =
      0.5 * (orig_bbox.l + orig_bbox.r) - 0.5 * (new_bbox.l + new_bbox.r);
  const double raw_dy =
      0.5 * (orig_bbox.t + orig_bbox.b) - 0.5 * (new_bbox.t + new_bbox.b);
  const double dx = SnapVal(raw_dx, ctx->cfg.grid_snap);
  const double dy = SnapVal(raw_dy, ctx->cfg.grid_snap);
  if (!std::isfinite(dx) || !std::isfinite(dy) ||
      (std::abs(dx) <= 1e-9 && std::abs(dy) <= 1e-9)) {
    return;
  }

  for (auto& kv : result->block_rects) {
    kv.second.l += dx;
    kv.second.r += dx;
    kv.second.t += dy;
    kv.second.b += dy;
    ctx->final_rects[kv.first] = kv.second;
  }
  for (auto& akv : result->area_rects) {
    akv.second.l += dx;
    akv.second.r += dx;
    akv.second.t += dy;
    akv.second.b += dy;
  }
  for (auto& rkv : result->layered_routes) {
    for (Point& pt : rkv.second) {
      pt.x += dx;
      pt.y += dy;
    }
  }
}

}  // namespace

void RouteHybridCorridorAndFinalize(HybridLayoutContext* ctx,
                                    LayoutResult* result) {
  SpatialGridIndex grid_index(kDefaultSpatialGridCellSize);
  for (const auto& kv : ctx->final_rects) {
    grid_index.Insert(kv.first, kv.second);
  }

  std::unordered_set<Id> fallback_set;
  std::vector<std::pair<Id, std::vector<Point>>> accepted_routes;
  accepted_routes.reserve(ctx->conns.size());

  ReverifyIntraDomainRoutes(ctx, grid_index, &fallback_set, &accepted_routes,
                            result);
  RouteCrossDomainCorridorEdges(*ctx, grid_index, &fallback_set,
                                &accepted_routes, result);
  MergeAndSortHybridResult(ctx, &accepted_routes, fallback_set, result);
  RecenterHybridResult(ctx, result);
}

}  // namespace hybrid_detail
}  // namespace localroute
