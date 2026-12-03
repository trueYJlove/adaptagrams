#include "layered_layout_internal.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "geometry_utils.h"

namespace localroute {
namespace layered_detail {
namespace {

const Pin* FindBlockPin(const Block& b, Id pin_id) {
  for (const Pin& p : b.pins) {
    if (p.id == pin_id) {
      return &p;
    }
  }
  return nullptr;
}

struct NetSpanItem {
  std::uint64_t net_key = 0;
  double y_min = 0.0;
  double y_max = 0.0;
};

// O(K log K) interval graph coloring per unique net_key in a single corridor.
// Returns assigned track index [0, num_tracks - 1] per net_key, and total
// concurrent track count.
std::unordered_map<std::uint64_t, std::size_t> AssignCorridorTracks(
    std::vector<NetSpanItem>& items, std::size_t* num_tracks_out) {
  std::unordered_map<std::uint64_t, std::size_t> track_by_net;
  *num_tracks_out = 0;
  if (items.empty()) {
    return track_by_net;
  }
  std::sort(items.begin(), items.end(),
            [](const NetSpanItem& a, const NetSpanItem& b) {
              if (a.y_min != b.y_min) {
                return a.y_min < b.y_min;
              }
              if (a.y_max != b.y_max) {
                return a.y_max < b.y_max;
              }
              return a.net_key < b.net_key;
            });

  // Min-heap of (end_y, track_idx).
  using ActiveTrack = std::pair<double, std::size_t>;
  std::priority_queue<ActiveTrack, std::vector<ActiveTrack>,
                      std::greater<ActiveTrack>>
      active;
  std::priority_queue<std::size_t, std::vector<std::size_t>,
                      std::greater<std::size_t>>
      free_tracks;
  std::size_t next_track = 0;
  constexpr double kTrackEps = 1.0;

  for (const NetSpanItem& item : items) {
    while (!active.empty() && active.top().first + kTrackEps < item.y_min) {
      free_tracks.push(active.top().second);
      active.pop();
    }
    std::size_t t = 0;
    if (!free_tracks.empty()) {
      t = free_tracks.top();
      free_tracks.pop();
    } else {
      t = next_track++;
    }
    track_by_net.emplace(item.net_key, t);
    active.emplace(item.y_max, t);
  }
  *num_tracks_out = next_track;
  return track_by_net;
}

double TrackXCoordinate(double corridor_l, double corridor_r,
                        std::size_t track_idx, std::size_t num_tracks,
                        double end_clear) {
  const double lo = corridor_l + end_clear;
  const double hi = corridor_r - end_clear;
  if (hi <= lo) {
    return (corridor_l + corridor_r) * 0.5;
  }
  if (num_tracks <= 1) {
    return (lo + hi) * 0.5;
  }
  const double step = (hi - lo) / static_cast<double>(num_tracks + 1);
  return lo + step * static_cast<double>(track_idx + 1);
}

void AppendOrthoPoint(std::vector<Point>* pts, Point next) {
  if (!pts) {
    return;
  }
  if (!pts->empty() && pts->back() == next) {
    return;
  }
  if (pts->size() >= 2) {
    const Point& a = (*pts)[pts->size() - 2];
    const Point& b = pts->back();
    const bool col_x = (a.x == b.x && b.x == next.x);
    const bool col_y = (a.y == b.y && b.y == next.y);
    if (col_x || col_y) {
      pts->back() = next;
      return;
    }
  }
  pts->push_back(next);
}

}  // namespace

void RouteLayeredCorridors(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Rect>& final_rects,
    const std::unordered_map<Id, Rect>& final_area_rects,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::vector<ComponentRoutePlan>& plans,
    const std::vector<Id>& non_layered_conn_ids,
    const LayoutConfig& cfg,
    std::vector<std::pair<Id, std::vector<Point>>>* layered_routes_out,
    std::vector<Id>* fallback_out) {
  layered_routes_out->clear();
  fallback_out->clear();

  std::unordered_set<Id> fallback_set(non_layered_conn_ids.begin(),
                                      non_layered_conn_ids.end());

  if (!cfg.enable_layered_channel_routing) {
    for (const ComponentRoutePlan& plan : plans) {
      for (const RoutedEdgePlan& ep : plan.edges) {
        fallback_set.insert(ep.conn_id);
      }
    }
    fallback_out->assign(fallback_set.begin(), fallback_set.end());
    std::sort(fallback_out->begin(), fallback_out->end());
    return;
  }

  const double obs_buf = std::max(0.0, cfg.obstacle_buffer);
  const double end_clear =
      std::max({4.0, cfg.corridor_end_clearance, obs_buf});
  constexpr double kStraightEps = 0.5;

  for (const ComponentRoutePlan& plan : plans) {
    const std::size_t num_layers = plan.layer_real_blocks.size();
    if (num_layers == 0 || plan.edges.empty()) {
      continue;
    }

    // 1. Compute finalized column bounds from actual post-snap real blocks.
    std::vector<double> col_l(num_layers, std::numeric_limits<double>::max());
    std::vector<double> col_r(num_layers, std::numeric_limits<double>::lowest());
    std::vector<bool> col_has_real(num_layers, false);
    // Keep Y intervals of real blocks per column to verify dummy pass-through
    // tracks stay clear of real blocks by obstacle_buffer.
    struct BlockYBand {
      double t = 0.0;
      double b = 0.0;
    };
    std::vector<std::vector<BlockYBand>> col_bands(num_layers);

    for (std::size_t l = 0; l < num_layers; ++l) {
      for (Id bid : plan.layer_real_blocks[l]) {
        const auto rit = final_rects.find(bid);
        if (rit == final_rects.end()) {
          continue;
        }
        const Rect& r = rit->second;
        col_has_real[l] = true;
        col_l[l] = std::min(col_l[l], r.l);
        col_r[l] = std::max(col_r[l], r.r);
        col_bands[l].push_back({r.t, r.b});
      }
      if (l < plan.layer_supernode_areas.size()) {
        for (Id aid : plan.layer_supernode_areas[l]) {
          const auto ait = final_area_rects.find(aid);
          if (ait == final_area_rects.end()) {
            continue;
          }
          const Rect& r = ait->second;
          col_has_real[l] = true;
          col_l[l] = std::min(col_l[l], r.l);
          col_r[l] = std::max(col_r[l], r.r);
          col_bands[l].push_back({r.t, r.b});
        }
      }
      std::sort(col_bands[l].begin(), col_bands[l].end(),
                [](const BlockYBand& a, const BlockYBand& b) {
                  return a.t < b.t;
                });
    }

    // 2. Finalize dummy pass-through track Y coordinates and validate vertical
    //    clearance against snapped real blocks in that column.
    std::vector<double> dummy_y(plan.dummies.size(), 0.0);
    std::vector<bool> dummy_ok(plan.dummies.size(), true);
    for (std::size_t di = 0; di < plan.dummies.size(); ++di) {
      const LayerDummySlot& slot = plan.dummies[di];
      const double desired_y = slot.y_rel + plan.offset_y;
      const std::size_t ml = slot.layer;
      if (ml >= num_layers) {
        dummy_ok[di] = false;
        continue;
      }
      const auto& bands = col_bands[ml];
      if (bands.empty()) {
        dummy_y[di] = desired_y;
        continue;
      }
      // Check first if desired_y is already inside any safe gap; otherwise
      // pick the nearest safe gap within slot.height.
      double safe_y = desired_y;
      bool inside_safe = false;
      double best_cand = desired_y;
      double best_dist = std::numeric_limits<double>::infinity();
      for (std::size_t bi = 0; bi <= bands.size(); ++bi) {
        const double gap_top =
            (bi == 0) ? -std::numeric_limits<double>::infinity()
                      : (bands[bi - 1].b + obs_buf);
        const double gap_bot =
            (bi == bands.size()) ? std::numeric_limits<double>::infinity()
                                 : (bands[bi].t - obs_buf);
        if (gap_top <= gap_bot) {
          if (desired_y >= gap_top && desired_y <= gap_bot) {
            safe_y = desired_y;
            inside_safe = true;
            break;
          }
          const double cand = std::clamp(desired_y, gap_top, gap_bot);
          const double dist = std::abs(cand - desired_y);
          if (dist < best_dist) {
            best_dist = dist;
            best_cand = cand;
          }
        }
      }
      if (!inside_safe && best_dist <= slot.height) {
        safe_y = best_cand;
        inside_safe = true;
      }
      dummy_y[di] = safe_y;
      dummy_ok[di] = inside_safe;
    }

    // 3. Map global bus nets by net_key.
    std::unordered_map<std::uint64_t, const GlobalBusRouteInfo*> global_bus_map;
    for (const GlobalBusRouteInfo& gbus : plan.global_buses) {
      global_bus_map.emplace(gbus.net_key, &gbus);
    }

    // 4. Filter geometrically eligible edges and collect per-corridor Y spans.
    struct PreparedEdge {
      const RoutedEdgePlan* plan = nullptr;
      Point a;
      Point b;
      double y_bus = 0.0;
    };
    std::vector<PreparedEdge> prepared;
    prepared.reserve(plan.edges.size());

    const std::size_t num_corridors = num_layers > 1 ? num_layers - 1 : 0;
    std::vector<std::unordered_map<std::uint64_t, std::pair<double, double>>>
        corridor_net_spans(num_corridors);

    auto record_span = [&](std::size_t c_idx, std::uint64_t net_key, double y0,
                           double y1) {
      if (c_idx >= num_corridors) {
        return;
      }
      const double lo = std::min(y0, y1);
      const double hi = std::max(y0, y1);
      auto& map = corridor_net_spans[c_idx];
      auto it = map.find(net_key);
      if (it == map.end()) {
        map.emplace(net_key, std::make_pair(lo, hi));
      } else {
        it->second.first = std::min(it->second.first, lo);
        it->second.second = std::max(it->second.second, hi);
      }
    };

    for (const RoutedEdgePlan& ep : plan.edges) {
      const auto src_bit = blocks.find(ep.src_block);
      const auto dst_bit = blocks.find(ep.dst_block);
      const auto src_rit = final_rects.find(ep.src_block);
      const auto dst_rit = final_rects.find(ep.dst_block);
      if (src_bit == blocks.end() || dst_bit == blocks.end() ||
          src_rit == final_rects.end() || dst_rit == final_rects.end()) {
        fallback_set.insert(ep.conn_id);
        continue;
      }
      const auto src_hint_it = hints.find(ep.src_block);
      const auto dst_hint_it = hints.find(ep.dst_block);
      if ((src_hint_it != hints.end() && src_hint_it->second.locked) ||
          (dst_hint_it != hints.end() && dst_hint_it->second.locked)) {
        fallback_set.insert(ep.conn_id);
        continue;
      }
      const Pin* sp = FindBlockPin(src_bit->second, ep.src_pin);
      const Pin* dp = FindBlockPin(dst_bit->second, ep.dst_pin);
      if (!sp || !dp) {
        fallback_set.insert(ep.conn_id);
        continue;
      }

      if (ep.is_reverse_corridor) {
        if ((sp->dirs & kLeft) == 0 || (dp->dirs & kRight) == 0 ||
            ep.src_layer != ep.dst_layer + 1 || ep.src_layer >= num_layers) {
          fallback_set.insert(ep.conn_id);
          continue;
        }
        const std::size_t c_idx = ep.dst_layer;
        if (!col_has_real[c_idx] || !col_has_real[c_idx + 1] ||
            col_l[c_idx + 1] - col_r[c_idx] < 2.0 * end_clear) {
          fallback_set.insert(ep.conn_id);
          continue;
        }
        const Point a = PinPosition(src_rit->second, *sp);
        const Point b = PinPosition(dst_rit->second, *dp);
        if (std::abs(a.y - b.y) >= kStraightEps) {
          record_span(c_idx, ep.net_key, a.y, b.y);
        }
        prepared.push_back({&ep, a, b, 0.0});
        continue;
      }

      if ((sp->dirs & kRight) == 0 || (dp->dirs & kLeft) == 0 ||
          ep.dst_layer <= ep.src_layer || ep.dst_layer >= num_layers) {
        fallback_set.insert(ep.conn_id);
        continue;
      }
      bool dummies_valid = true;
      for (std::size_t di : ep.dummy_slot_indices) {
        if (di >= dummy_ok.size() || !dummy_ok[di]) {
          dummies_valid = false;
          break;
        }
      }
      if (!dummies_valid) {
        fallback_set.insert(ep.conn_id);
        continue;
      }

      // Verify every traversed corridor has strictly enough room for both end
      // clearances.
      bool corridor_room_ok = true;
      if (ep.is_global_bus) {
        if (!col_has_real[ep.src_layer] || !col_has_real[ep.src_layer + 1] ||
            col_l[ep.src_layer + 1] - col_r[ep.src_layer] < 2.0 * end_clear ||
            !col_has_real[ep.dst_layer - 1] || !col_has_real[ep.dst_layer] ||
            col_l[ep.dst_layer] - col_r[ep.dst_layer - 1] < 2.0 * end_clear) {
          corridor_room_ok = false;
        }
      } else {
        for (std::size_t ml = ep.src_layer; ml < ep.dst_layer; ++ml) {
          if (!col_has_real[ml] || !col_has_real[ml + 1] ||
              col_l[ml + 1] - col_r[ml] < 2.0 * end_clear) {
            corridor_room_ok = false;
            break;
          }
        }
      }
      if (!corridor_room_ok) {
        fallback_set.insert(ep.conn_id);
        continue;
      }

      const Point a = PinPosition(src_rit->second, *sp);
      const Point b = PinPosition(dst_rit->second, *dp);

      double y_bus = 0.0;
      if (ep.is_global_bus) {
        const auto git = global_bus_map.find(ep.net_key);
        if (git == global_bus_map.end()) {
          fallback_set.insert(ep.conn_id);
          continue;
        }
        y_bus = git->second->bus_y_rel + plan.offset_y;
        record_span(ep.src_layer, ep.net_key, a.y, y_bus);
        record_span(ep.dst_layer - 1, ep.net_key, y_bus, b.y);
      } else if (ep.dummy_slot_indices.empty()) {
        if (std::abs(a.y - b.y) >= kStraightEps) {
          record_span(ep.src_layer, ep.net_key, a.y, b.y);
        }
      } else {
        double prev_y = a.y;
        std::size_t cur_layer = ep.src_layer;
        for (std::size_t di : ep.dummy_slot_indices) {
          const double next_y = dummy_y[di];
          record_span(cur_layer, ep.net_key, prev_y, next_y);
          prev_y = next_y;
          ++cur_layer;
        }
        record_span(cur_layer, ep.net_key, prev_y, b.y);
      }

      prepared.push_back({&ep, a, b, y_bus});
    }

    // 5. Assign non-overlapping vertical X tracks in every corridor.
    std::vector<std::unordered_map<std::uint64_t, double>> corridor_track_x(
        num_corridors);
    for (std::size_t c = 0; c < num_corridors; ++c) {
      if (corridor_net_spans[c].empty()) {
        continue;
      }
      std::vector<NetSpanItem> items;
      items.reserve(corridor_net_spans[c].size());
      for (const auto& kv : corridor_net_spans[c]) {
        items.push_back({kv.first, kv.second.first, kv.second.second});
      }
      std::size_t num_tracks = 0;
      const auto tracks = AssignCorridorTracks(items, &num_tracks);
      const double cl = col_r[c];
      const double cr = col_l[c + 1];
      for (const auto& kv : tracks) {
        corridor_track_x[c].emplace(
            kv.first,
            TrackXCoordinate(cl, cr, kv.second, num_tracks, end_clear));
      }
    }

    // 6. Stitch exact orthogonal polylines with PinPosition() endpoints.
    for (const PreparedEdge& pe : prepared) {
      const RoutedEdgePlan& ep = *pe.plan;
      std::vector<Point> pts;
      pts.reserve(6 + ep.dummy_slot_indices.size() * 2);
      pts.push_back(pe.a);

      if (ep.is_reverse_corridor) {
        const std::size_t c_idx = ep.dst_layer;
        if (std::abs(pe.a.y - pe.b.y) < kStraightEps) {
          if (pe.a.y == pe.b.y) {
            AppendOrthoPoint(&pts, pe.b);
          } else {
            const double xm = (col_r[c_idx] + col_l[c_idx + 1]) * 0.5;
            AppendOrthoPoint(&pts, {xm, pe.a.y});
            AppendOrthoPoint(&pts, {xm, pe.b.y});
            AppendOrthoPoint(&pts, pe.b);
          }
        } else {
          const auto it = corridor_track_x[c_idx].find(ep.net_key);
          if (it == corridor_track_x[c_idx].end()) {
            fallback_set.insert(ep.conn_id);
            continue;
          }
          const double xk = it->second;
          AppendOrthoPoint(&pts, {xk, pe.a.y});
          AppendOrthoPoint(&pts, {xk, pe.b.y});
          AppendOrthoPoint(&pts, pe.b);
        }
      } else if (ep.is_global_bus) {
        const auto it_src = corridor_track_x[ep.src_layer].find(ep.net_key);
        const auto it_dst =
            corridor_track_x[ep.dst_layer - 1].find(ep.net_key);
        if (it_src == corridor_track_x[ep.src_layer].end() ||
            it_dst == corridor_track_x[ep.dst_layer - 1].end()) {
          fallback_set.insert(ep.conn_id);
          continue;
        }
        const double x_src = it_src->second;
        const double x_dst = it_dst->second;
        AppendOrthoPoint(&pts, {x_src, pe.a.y});
        AppendOrthoPoint(&pts, {x_src, pe.y_bus});
        AppendOrthoPoint(&pts, {x_dst, pe.y_bus});
        AppendOrthoPoint(&pts, {x_dst, pe.b.y});
        AppendOrthoPoint(&pts, pe.b);
      } else if (ep.dummy_slot_indices.empty()) {
        if (std::abs(pe.a.y - pe.b.y) < kStraightEps) {
          // Exact horizontal straight line when pin Y coordinates align; if
          // slightly misaligned within epsilon, add a small corridor step so
          // ValidateAndSimplifyRoute receives strictly orthogonal segments.
          if (pe.a.y == pe.b.y) {
            AppendOrthoPoint(&pts, pe.b);
          } else {
            const double xm = (col_r[ep.src_layer] + col_l[ep.dst_layer]) * 0.5;
            AppendOrthoPoint(&pts, {xm, pe.a.y});
            AppendOrthoPoint(&pts, {xm, pe.b.y});
            AppendOrthoPoint(&pts, pe.b);
          }
        } else {
          const auto it = corridor_track_x[ep.src_layer].find(ep.net_key);
          if (it == corridor_track_x[ep.src_layer].end()) {
            fallback_set.insert(ep.conn_id);
            continue;
          }
          const double xk = it->second;
          AppendOrthoPoint(&pts, {xk, pe.a.y});
          AppendOrthoPoint(&pts, {xk, pe.b.y});
          AppendOrthoPoint(&pts, pe.b);
        }
      } else {
        double cur_y = pe.a.y;
        std::size_t cur_layer = ep.src_layer;
        bool ok = true;
        for (std::size_t di : ep.dummy_slot_indices) {
          const auto it = corridor_track_x[cur_layer].find(ep.net_key);
          if (it == corridor_track_x[cur_layer].end()) {
            ok = false;
            break;
          }
          const double xk = it->second;
          const double next_y = dummy_y[di];
          AppendOrthoPoint(&pts, {xk, cur_y});
          AppendOrthoPoint(&pts, {xk, next_y});
          cur_y = next_y;
          ++cur_layer;
        }
        if (ok) {
          const auto it_last = corridor_track_x[cur_layer].find(ep.net_key);
          if (it_last == corridor_track_x[cur_layer].end()) {
            ok = false;
          } else {
            const double x_last = it_last->second;
            AppendOrthoPoint(&pts, {x_last, cur_y});
            AppendOrthoPoint(&pts, {x_last, pe.b.y});
            AppendOrthoPoint(&pts, pe.b);
          }
        }
        if (!ok) {
          fallback_set.insert(ep.conn_id);
          continue;
        }
      }

      if (pts.size() >= 2 && pts.front() == pe.a && pts.back() == pe.b) {
        layered_routes_out->emplace_back(ep.conn_id, std::move(pts));
      } else {
        fallback_set.insert(ep.conn_id);
      }
    }
  }

  fallback_out->assign(fallback_set.begin(), fallback_set.end());
  std::sort(fallback_out->begin(), fallback_out->end());
}

}  // namespace layered_detail
}  // namespace localroute
