// Stage 5 of the layered layout pipeline: inter-column corridor track
// assignment (HCG vs interval coloring) and orthogonal channel routing.
// See docs/guide/08_layered_auto_arrange.md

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
#include "layered_layout_internal.h"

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
  std::vector<double> left_ys;
  std::vector<double> right_ys;
};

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

std::size_t CountSortedInRange(const std::vector<double>& sorted_v, double lo,
                               double hi) {
  if (sorted_v.empty() || lo > hi) {
    return 0;
  }
  const auto it_lo = std::lower_bound(sorted_v.begin(), sorted_v.end(), lo);
  const auto it_hi = std::upper_bound(sorted_v.begin(), sorted_v.end(), hi);
  return it_hi > it_lo ? static_cast<std::size_t>(it_hi - it_lo) : 0;
}

// Assigns non-overlapping X coordinates per unique net_key in one corridor.
// Partitions nets into Y-overlap clusters, uses direction-aware Horizontal
// Constraint Graph (HCG) + Kahn ordering for clusters with C <= 128 nets, and
// falls back to directional O(C log C) interval coloring for C > 128.
std::unordered_map<std::uint64_t, double> AssignCorridorTrackX(
    std::vector<NetSpanItem>& items, double corridor_l, double corridor_r,
    double end_clear) {
  std::unordered_map<std::uint64_t, double> track_x_by_net;
  if (items.empty()) {
    return track_x_by_net;
  }
  for (NetSpanItem& item : items) {
    std::sort(item.left_ys.begin(), item.left_ys.end());
    std::sort(item.right_ys.begin(), item.right_ys.end());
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

  constexpr double kTrackEps = 1.0;
  constexpr double kCrossEps = 1e-3;
  constexpr std::size_t kMaxHcgClusterSize = 128;
  constexpr double kMinHcgTrackSpacing = 4.0;

  auto dedup_sorted_eps = [&](std::vector<double>* v) {
    if (v->size() <= 1) {
      return;
    }
    std::size_t out = 1;
    for (std::size_t i = 1; i < v->size(); ++i) {
      if ((*v)[i] - (*v)[out - 1] > kCrossEps) {
        (*v)[out++] = (*v)[i];
      }
    }
    v->resize(out);
  };
  for (NetSpanItem& item : items) {
    dedup_sorted_eps(&item.left_ys);
    dedup_sorted_eps(&item.right_ys);
  }

  auto run_directional_interval_coloring =
      [&](std::size_t start, std::size_t end,
          std::vector<std::size_t>* track_of_out) -> std::size_t {
    const std::size_t c = end - start;
    double dir_score = 0.0;
    for (std::size_t i = start; i < end; ++i) {
      const NetSpanItem& item = items[i];
      if (!item.left_ys.empty() && !item.right_ys.empty()) {
        double l_sum = 0.0;
        double r_sum = 0.0;
        for (double v : item.left_ys) {
          l_sum += v;
        }
        for (double v : item.right_ys) {
          r_sum += v;
        }
        dir_score += (r_sum / static_cast<double>(item.right_ys.size())) -
                     (l_sum / static_cast<double>(item.left_ys.size()));
      }
    }

    track_of_out->assign(c, 0);
    std::size_t num_tracks = 0;
    if (dir_score > 0.0) {
      std::vector<std::size_t> order(c);
      for (std::size_t i = 0; i < c; ++i) {
        order[i] = i;
      }
      std::sort(order.begin(), order.end(),
                [&](std::size_t ia, std::size_t ib) {
                  const NetSpanItem& a = items[start + ia];
                  const NetSpanItem& b = items[start + ib];
                  if (a.y_max != b.y_max) {
                    return a.y_max > b.y_max;
                  }
                  if (a.y_min != b.y_min) {
                    return a.y_min > b.y_min;
                  }
                  return a.net_key < b.net_key;
                });
      using MaxActive = std::pair<double, std::size_t>;
      std::priority_queue<MaxActive> active;
      std::priority_queue<std::size_t, std::vector<std::size_t>,
                          std::greater<std::size_t>>
          free_tracks;
      for (std::size_t u : order) {
        const NetSpanItem& item = items[start + u];
        while (!active.empty() && active.top().first - kTrackEps > item.y_max) {
          free_tracks.push(active.top().second);
          active.pop();
        }
        std::size_t tr = 0;
        if (!free_tracks.empty()) {
          tr = free_tracks.top();
          free_tracks.pop();
        } else {
          tr = num_tracks++;
        }
        (*track_of_out)[u] = tr;
        active.emplace(item.y_min, tr);
      }
    } else {
      using MinActive = std::pair<double, std::size_t>;
      std::priority_queue<MinActive, std::vector<MinActive>,
                          std::greater<MinActive>>
          active;
      std::priority_queue<std::size_t, std::vector<std::size_t>,
                          std::greater<std::size_t>>
          free_tracks;
      for (std::size_t u = 0; u < c; ++u) {
        const NetSpanItem& item = items[start + u];
        while (!active.empty() && active.top().first + kTrackEps < item.y_min) {
          free_tracks.push(active.top().second);
          active.pop();
        }
        std::size_t tr = 0;
        if (!free_tracks.empty()) {
          tr = free_tracks.top();
          free_tracks.pop();
        } else {
          tr = num_tracks++;
        }
        (*track_of_out)[u] = tr;
        active.emplace(item.y_max, tr);
      }
    }
    return num_tracks;
  };

  std::size_t start = 0;
  while (start < items.size()) {
    double cluster_max_y = items[start].y_max;
    std::size_t end = start + 1;
    while (end < items.size() &&
           items[end].y_min <= cluster_max_y + kTrackEps) {
      cluster_max_y = std::max(cluster_max_y, items[end].y_max);
      ++end;
    }
    const std::size_t c = end - start;

    if (c == 1) {
      track_x_by_net.emplace(
          items[start].net_key,
          TrackXCoordinate(corridor_l, corridor_r, 0, 1, end_clear));
      start = end;
      continue;
    }

    // Use exact pairwise Horizontal Constraint Graph (HCG) + Kahn ordering for
    // small/medium overlap clusters (C <= 128); larger clusters skip O(C^2) HCG
    // construction and fall back to O(C log C) directional interval coloring.
    if (c <= kMaxHcgClusterSize) {
      struct HcgEdge {
        std::size_t node = 0;
        std::size_t weight = 0;
      };
      std::vector<std::vector<HcgEdge>> adj(c);
      std::vector<std::vector<HcgEdge>> preds(c);
      std::vector<std::size_t> in_deg(c, 0);
      std::vector<std::size_t> in_weight(c, 0);
      std::vector<std::size_t> out_weight(c, 0);

      for (std::size_t i = 0; i < c; ++i) {
        const NetSpanItem& a = items[start + i];
        for (std::size_t j = i + 1; j < c; ++j) {
          const NetSpanItem& b = items[start + j];
          if (b.y_min > a.y_max + kTrackEps) {
            break;
          }
          const std::size_t c_ab =
              CountSortedInRange(b.left_ys, a.y_min - kCrossEps,
                                 a.y_max + kCrossEps) +
              CountSortedInRange(a.right_ys, b.y_min - kCrossEps,
                                 b.y_max + kCrossEps);
          const std::size_t c_ba =
              CountSortedInRange(a.left_ys, b.y_min - kCrossEps,
                                 b.y_max + kCrossEps) +
              CountSortedInRange(b.right_ys, a.y_min - kCrossEps,
                                 a.y_max + kCrossEps);
          if (c_ab < c_ba) {
            const std::size_t w = c_ba - c_ab;
            adj[i].push_back({j, w});
            preds[j].push_back({i, w});
            ++in_deg[j];
            in_weight[j] += w;
            out_weight[i] += w;
          } else if (c_ba < c_ab) {
            const std::size_t w = c_ab - c_ba;
            adj[j].push_back({i, w});
            preds[i].push_back({j, w});
            ++in_deg[i];
            in_weight[i] += w;
            out_weight[j] += w;
          }
        }
      }

      std::vector<bool> placed(c, false);
      std::vector<std::size_t> topo_order;
      topo_order.reserve(c);
      for (std::size_t step = 0; step < c; ++step) {
        std::size_t best = c;
        for (std::size_t u = 0; u < c; ++u) {
          if (!placed[u] && in_deg[u] == 0) {
            best = u;
            break;  // items[start + u] already sorted by (y_min, y_max, key).
          }
        }
        if (best == c) {
          long long best_score = std::numeric_limits<long long>::lowest();
          for (std::size_t u = 0; u < c; ++u) {
            if (placed[u]) {
              continue;
            }
            const long long score = static_cast<long long>(out_weight[u]) -
                                    static_cast<long long>(in_weight[u]);
            if (best == c || score > best_score) {
              best = u;
              best_score = score;
            }
          }
        }
        placed[best] = true;
        topo_order.push_back(best);
        for (const HcgEdge& e : adj[best]) {
          if (!placed[e.node]) {
            if (in_deg[e.node] > 0) {
              --in_deg[e.node];
            }
            in_weight[e.node] = in_weight[e.node] >= e.weight
                                    ? in_weight[e.node] - e.weight
                                    : 0;
          }
        }
        for (const HcgEdge& pe : preds[best]) {
          if (!placed[pe.node]) {
            out_weight[pe.node] = out_weight[pe.node] >= pe.weight
                                      ? out_weight[pe.node] - pe.weight
                                      : 0;
          }
        }
      }

      std::vector<bool> has_track(c, false);
      std::vector<std::size_t> track_of(c, 0);
      std::vector<std::vector<std::pair<double, double>>> track_spans;
      for (std::size_t u : topo_order) {
        std::size_t min_tr = 0;
        for (const HcgEdge& pe : preds[u]) {
          if (has_track[pe.node]) {
            min_tr = std::max(min_tr, track_of[pe.node] + 1);
          }
        }
        const NetSpanItem& item = items[start + u];
        std::size_t chosen = min_tr;
        while (chosen < track_spans.size()) {
          bool conflict = false;
          for (const auto& sp : track_spans[chosen]) {
            if (!(sp.second + kTrackEps < item.y_min ||
                  item.y_max + kTrackEps < sp.first)) {
              conflict = true;
              break;
            }
          }
          if (!conflict) {
            break;
          }
          ++chosen;
        }
        if (chosen == track_spans.size()) {
          track_spans.emplace_back();
        }
        track_spans[chosen].emplace_back(item.y_min, item.y_max);
        has_track[u] = true;
        track_of[u] = chosen;
      }

      std::size_t num_tracks = track_spans.size();
      const double usable_w =
          (corridor_r - end_clear) - (corridor_l + end_clear);
      if (num_tracks > 2 && usable_w > 0.0 &&
          usable_w / static_cast<double>(num_tracks + 1) <
              kMinHcgTrackSpacing) {
        std::vector<std::size_t> compact_tracks;
        const std::size_t compact_num =
            run_directional_interval_coloring(start, end, &compact_tracks);
        if (compact_num < num_tracks) {
          track_of = std::move(compact_tracks);
          num_tracks = compact_num;
        }
      }
      for (std::size_t u = 0; u < c; ++u) {
        track_x_by_net.emplace(
            items[start + u].net_key,
            TrackXCoordinate(corridor_l, corridor_r, track_of[u], num_tracks,
                             end_clear));
      }
      start = end;
      continue;
    }

    // Large cluster (C > 128): directional O(C log C) interval coloring.
    std::vector<std::size_t> track_of;
    const std::size_t num_tracks =
        run_directional_interval_coloring(start, end, &track_of);
    for (std::size_t u = 0; u < c; ++u) {
      track_x_by_net.emplace(
          items[start + u].net_key,
          TrackXCoordinate(corridor_l, corridor_r, track_of[u], num_tracks,
                           end_clear));
    }
    start = end;
  }
  return track_x_by_net;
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
    const std::vector<Id>& non_layered_conn_ids, const LayoutConfig& cfg,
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
  const double end_clear = std::max({4.0, cfg.corridor_end_clearance, obs_buf});
  constexpr double kStraightEps = 0.5;

  for (const ComponentRoutePlan& plan : plans) {
    const std::size_t num_layers = plan.layer_real_blocks.size();
    if (num_layers == 0 || plan.edges.empty()) {
      continue;
    }

    // 1. Compute finalized column bounds from actual post-snap real blocks.
    std::vector<double> col_l(num_layers, std::numeric_limits<double>::max());
    std::vector<double> col_r(num_layers,
                              std::numeric_limits<double>::lowest());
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
      std::sort(
          col_bands[l].begin(), col_bands[l].end(),
          [](const BlockYBand& a, const BlockYBand& b) { return a.t < b.t; });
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
        const double gap_top = (bi == 0)
                                   ? -std::numeric_limits<double>::infinity()
                                   : (bands[bi - 1].b + obs_buf);
        const double gap_bot = (bi == bands.size())
                                   ? std::numeric_limits<double>::infinity()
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

    // 4. Filter geometrically eligible edges (including adjacent E->N/S and
    //    N/S->W edges) and collect per-corridor Y spans with directional Ys.
    enum class EdgeMode {
      kForward,
      kReverseCorridor,
      kAdjacentEastToNs,
      kAdjacentNsToWest,
    };
    struct PreparedEdge {
      const RoutedEdgePlan* plan = nullptr;
      EdgeMode mode = EdgeMode::kForward;
      Point a;
      Point b;
      double y_bus = 0.0;
      double ns_turn_y = 0.0;
      double ns_y_lo = 0.0;
      double ns_y_hi = 0.0;
      std::size_t ns_col_idx = 0;
      int ns_gap_slot = 0;
      int ns_side = 0;
      double ns_pin_x = 0.0;
      bool ns_direct_l = false;
      bool ns_shared_gap = false;
      bool dropped = false;
    };
    std::vector<PreparedEdge> prepared;
    prepared.reserve(plan.edges.size());

    const std::size_t num_corridors = num_layers > 1 ? num_layers - 1 : 0;
    struct CorridorNetSpan {
      double y_min = 0.0;
      double y_max = 0.0;
      std::vector<double> left_ys;
      std::vector<double> right_ys;
    };
    std::vector<std::unordered_map<std::uint64_t, CorridorNetSpan>>
        corridor_net_spans(num_corridors);
    std::vector<std::unordered_map<std::uint64_t, std::size_t>>
        corridor_net_edge_count(num_corridors);

    auto record_span = [&](std::size_t c_idx, std::uint64_t net_key,
                           double left_y, double right_y) {
      if (c_idx >= num_corridors) {
        return;
      }
      const double lo = std::min(left_y, right_y);
      const double hi = std::max(left_y, right_y);
      auto& map = corridor_net_spans[c_idx];
      auto it = map.find(net_key);
      if (it == map.end()) {
        CorridorNetSpan sp;
        sp.y_min = lo;
        sp.y_max = hi;
        sp.left_ys.push_back(left_y);
        sp.right_ys.push_back(right_y);
        map.emplace(net_key, std::move(sp));
      } else {
        it->second.y_min = std::min(it->second.y_min, lo);
        it->second.y_max = std::max(it->second.y_max, hi);
        it->second.left_ys.push_back(left_y);
        it->second.right_ys.push_back(right_y);
      }
    };

    const NorthSouthClearanceParams ns_params =
        ComputeNorthSouthClearanceParams(cfg);
    auto compute_ns_turn_range =
        [&](std::size_t col_idx, const Rect& block_rect, int ns_side,
            double* y_lo_out, double* y_hi_out, double* pref_y_out,
            int* gap_slot_out) -> bool {
      if (col_idx >= num_layers) {
        return false;
      }
      const double obs_clear = ns_params.obs_clear;
      const double pref_stub = ns_params.pref_stub;
      const double min_stub = ns_params.min_stub;

      std::size_t self_idx = col_bands[col_idx].size();
      for (std::size_t bi = 0; bi < col_bands[col_idx].size(); ++bi) {
        const BlockYBand& band = col_bands[col_idx][bi];
        if (std::abs(band.t - block_rect.t) < 1e-3 &&
            std::abs(band.b - block_rect.b) < 1e-3) {
          self_idx = bi;
          break;
        }
      }
      if (self_idx == col_bands[col_idx].size()) {
        return false;
      }

      if (ns_side < 0) {
        bool has_above = false;
        double above_b = -1e18;
        for (std::size_t bi = 0; bi < col_bands[col_idx].size(); ++bi) {
          if (bi == self_idx) {
            continue;
          }
          const BlockYBand& band = col_bands[col_idx][bi];
          if (band.t < block_rect.t + 1e-3) {
            has_above = true;
            above_b = std::max(above_b, band.b);
          }
        }
        const double y_hi = block_rect.t - min_stub;
        const double y_lo = has_above ? (above_b + obs_clear) : -1e18;
        if (y_hi < y_lo) {
          return false;
        }
        double pref_y = block_rect.t - pref_stub;
        if (pref_y < y_lo) {
          pref_y = 0.5 * (y_lo + y_hi);
        }
        pref_y = std::min(pref_y, y_hi);
        *y_lo_out = y_lo;
        *y_hi_out = y_hi;
        *pref_y_out = pref_y;
        *gap_slot_out = static_cast<int>(self_idx);
        return true;
      }

      bool has_below = false;
      double below_t = 1e18;
      for (std::size_t bi = 0; bi < col_bands[col_idx].size(); ++bi) {
        if (bi == self_idx) {
          continue;
        }
        const BlockYBand& band = col_bands[col_idx][bi];
        if (band.b > block_rect.b - 1e-3) {
          has_below = true;
          below_t = std::min(below_t, band.t);
        }
      }
      const double y_lo = block_rect.b + min_stub;
      const double y_hi = has_below ? (below_t - obs_clear) : 1e18;
      if (y_hi < y_lo) {
        return false;
      }
      double pref_y = block_rect.b + pref_stub;
      if (pref_y > y_hi) {
        pref_y = 0.5 * (y_lo + y_hi);
      }
      pref_y = std::max(pref_y, y_lo);
      *y_lo_out = y_lo;
      *y_hi_out = y_hi;
      *pref_y_out = pref_y;
      *gap_slot_out = static_cast<int>(self_idx + 1);
      return true;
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
        ++corridor_net_edge_count[c_idx][ep.net_key];
        prepared.push_back({&ep, EdgeMode::kReverseCorridor, a, b, 0.0, 0.0,
                            0.0, 0.0, 0, 0, 0, 0.0, false, false, false});
        continue;
      }

      const int dst_ns_side = ClassifyNorthSouthSide(dp->dirs, dp->y);
      if (!ep.is_global_bus && ep.dummy_slot_indices.empty() &&
          ep.dst_layer == ep.src_layer + 1 && ep.dst_layer < num_layers &&
          (sp->dirs & kRight) != 0 && (dp->dirs & kLeft) == 0 &&
          dst_ns_side != 0) {
        const std::size_t c_idx = ep.src_layer;
        if (!col_has_real[c_idx] || !col_has_real[c_idx + 1] ||
            col_l[c_idx + 1] - col_r[c_idx] < 2.0 * end_clear) {
          fallback_set.insert(ep.conn_id);
          continue;
        }
        const Point a = PinPosition(src_rit->second, *sp);
        const Point b = PinPosition(dst_rit->second, *dp);
        double y_lo = 0.0;
        double y_hi = 0.0;
        double pref_y = 0.0;
        int gap_slot = 0;
        if (a.x > b.x ||
            !compute_ns_turn_range(ep.dst_layer, dst_rit->second, dst_ns_side,
                                   &y_lo, &y_hi, &pref_y, &gap_slot)) {
          fallback_set.insert(ep.conn_id);
          continue;
        }
        ++corridor_net_edge_count[c_idx][ep.net_key];
        prepared.push_back({&ep, EdgeMode::kAdjacentEastToNs, a, b, 0.0, pref_y,
                            y_lo, y_hi, ep.dst_layer, gap_slot, dst_ns_side,
                            b.x, false, false, false});
        continue;
      }

      const int src_ns_side = ClassifyNorthSouthSide(sp->dirs, sp->y);
      if (!ep.is_global_bus && ep.dummy_slot_indices.empty() &&
          ep.dst_layer == ep.src_layer + 1 && ep.dst_layer < num_layers &&
          (sp->dirs & kRight) == 0 && src_ns_side != 0 &&
          (dp->dirs & kLeft) != 0) {
        const std::size_t c_idx = ep.src_layer;
        if (!col_has_real[c_idx] || !col_has_real[c_idx + 1] ||
            col_l[c_idx + 1] - col_r[c_idx] < 2.0 * end_clear) {
          fallback_set.insert(ep.conn_id);
          continue;
        }
        const Point a = PinPosition(src_rit->second, *sp);
        const Point b = PinPosition(dst_rit->second, *dp);
        double y_lo = 0.0;
        double y_hi = 0.0;
        double pref_y = 0.0;
        int gap_slot = 0;
        if (a.x > b.x ||
            !compute_ns_turn_range(ep.src_layer, src_rit->second, src_ns_side,
                                   &y_lo, &y_hi, &pref_y, &gap_slot)) {
          fallback_set.insert(ep.conn_id);
          continue;
        }
        ++corridor_net_edge_count[c_idx][ep.net_key];
        prepared.push_back({&ep, EdgeMode::kAdjacentNsToWest, a, b, 0.0, pref_y,
                            y_lo, y_hi, ep.src_layer, gap_slot, src_ns_side,
                            a.x, false, false, false});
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
        ++corridor_net_edge_count[ep.src_layer][ep.net_key];
        ++corridor_net_edge_count[ep.dst_layer - 1][ep.net_key];
      } else {
        for (std::size_t ml = ep.src_layer; ml < ep.dst_layer; ++ml) {
          ++corridor_net_edge_count[ml][ep.net_key];
        }
      }

      prepared.push_back({&ep, EdgeMode::kForward, a, b, y_bus, 0.0, 0.0, 0.0,
                          0, 0, 0, 0.0, false, false, false});
    }

    // Separate horizontal turn Ys when multiple distinct net_keys share the
    // same vertical inter-block gap in a column (e.g. dual N/S pins on one
    // block or facing S and N ports across adjacent blocks in the same column).
    {
      struct GapNetGroup {
        std::uint64_t net_key = 0;
        int ns_side = 0;
        EdgeMode mode = EdgeMode::kAdjacentEastToNs;
        double pin_x = 0.0;
        double y_lo = -1e18;
        double y_hi = 1e18;
        double pref_y = 0.0;
        std::vector<std::size_t> edge_indices;
      };
      std::unordered_map<std::uint64_t, std::vector<std::size_t>> by_gap;
      for (std::size_t pi = 0; pi < prepared.size(); ++pi) {
        const PreparedEdge& pe = prepared[pi];
        if (pe.mode != EdgeMode::kAdjacentEastToNs &&
            pe.mode != EdgeMode::kAdjacentNsToWest) {
          continue;
        }
        const std::uint64_t gkey =
            (static_cast<std::uint64_t>(pe.ns_col_idx) << 32) |
            static_cast<std::uint32_t>(pe.ns_gap_slot);
        by_gap[gkey].push_back(pi);
      }

      constexpr double kMinNsHorizGap = 4.0;
      const double pref_step =
          std::max(6.0, std::min(12.0, cfg.wire_channel_step));
      for (auto& gkv : by_gap) {
        const std::vector<std::size_t>& e_list = gkv.second;
        if (e_list.size() < 2) {
          continue;
        }
        std::unordered_map<std::uint64_t, std::size_t> net_to_idx;
        std::vector<GapNetGroup> groups;
        for (std::size_t pi : e_list) {
          const PreparedEdge& pe = prepared[pi];
          auto it = net_to_idx.find(pe.plan->net_key);
          if (it == net_to_idx.end()) {
            const std::size_t idx = groups.size();
            net_to_idx.emplace(pe.plan->net_key, idx);
            groups.push_back({pe.plan->net_key,
                              pe.ns_side,
                              pe.mode,
                              pe.ns_pin_x,
                              pe.ns_y_lo,
                              pe.ns_y_hi,
                              pe.ns_turn_y,
                              {pi}});
          } else {
            GapNetGroup& g = groups[it->second];
            g.y_lo = std::max(g.y_lo, pe.ns_y_lo);
            g.y_hi = std::min(g.y_hi, pe.ns_y_hi);
            g.edge_indices.push_back(pi);
          }
        }
        if (groups.size() < 2) {
          continue;
        }

        double gap_y_lo = -1e18;
        double gap_y_hi = 1e18;
        for (const GapNetGroup& g : groups) {
          gap_y_lo = std::max(gap_y_lo, g.y_lo);
          gap_y_hi = std::min(gap_y_hi, g.y_hi);
        }
        const std::size_t g_cnt = groups.size();
        const bool lo_bounded = gap_y_lo > -1e17;
        const bool hi_bounded = gap_y_hi < 1e17;
        if (lo_bounded && hi_bounded &&
            gap_y_hi - gap_y_lo + 1e-6 <
                static_cast<double>(g_cnt - 1) * kMinNsHorizGap) {
          for (std::size_t pi : e_list) {
            PreparedEdge& pe = prepared[pi];
            pe.dropped = true;
            fallback_set.insert(pe.plan->conn_id);
            auto cnt_it = corridor_net_edge_count[pe.plan->src_layer].find(
                pe.plan->net_key);
            if (cnt_it != corridor_net_edge_count[pe.plan->src_layer].end() &&
                cnt_it->second > 0) {
              --cnt_it->second;
            }
          }
          continue;
        }

        // Order distinct nets top-to-bottom to avoid stem crossings:
        // upper block's South ports (+1) sit above lower block's North ports
        // (-1); within the same side, E->N and S->W sort descending by pin_x,
        // while N->W and E->S sort ascending by pin_x.
        std::sort(
            groups.begin(), groups.end(),
            [](const GapNetGroup& a, const GapNetGroup& b) {
              if (a.ns_side != b.ns_side) {
                return a.ns_side > b.ns_side;
              }
              if (a.mode != b.mode) {
                return static_cast<int>(a.mode) < static_cast<int>(b.mode);
              }
              const bool desc_x =
                  (a.mode == EdgeMode::kAdjacentEastToNs && a.ns_side < 0) ||
                  (a.mode == EdgeMode::kAdjacentNsToWest && a.ns_side > 0);
              const long long qa = std::llround(a.pin_x * 1e3);
              const long long qb = std::llround(b.pin_x * 1e3);
              if (qa != qb) {
                return desc_x ? (qa > qb) : (qa < qb);
              }
              return a.net_key < b.net_key;
            });

        bool has_south = false;
        bool has_north = false;
        double min_south_pref = 1e18;
        double max_north_pref = -1e18;
        for (const GapNetGroup& g : groups) {
          if (g.ns_side > 0) {
            has_south = true;
            min_south_pref = std::min(min_south_pref, g.pref_y);
          } else {
            has_north = true;
            max_north_pref = std::max(max_north_pref, g.pref_y);
          }
        }

        double step = pref_step;
        double start_y = 0.0;
        if (lo_bounded && hi_bounded) {
          const double avail = std::max(0.0, gap_y_hi - gap_y_lo);
          step = std::min(pref_step, avail / static_cast<double>(g_cnt - 1));
          const double span = step * static_cast<double>(g_cnt - 1);
          const double max_start = std::max(gap_y_lo, gap_y_hi - span);
          if (has_south && !has_north) {
            start_y = std::clamp(min_south_pref, gap_y_lo, max_start);
          } else if (has_north && !has_south) {
            start_y = std::clamp(max_north_pref - span, gap_y_lo, max_start);
          } else {
            start_y = 0.5 * (gap_y_lo + gap_y_hi) - 0.5 * span;
          }
        } else if (!lo_bounded) {
          const double anchor =
              has_north ? max_north_pref : std::min(min_south_pref, gap_y_hi);
          const double top_limit =
              hi_bounded ? std::min(anchor, gap_y_hi) : anchor;
          start_y = top_limit - step * static_cast<double>(g_cnt - 1);
        } else {
          const double anchor =
              has_south ? min_south_pref : std::max(max_north_pref, gap_y_lo);
          start_y = std::max(anchor, gap_y_lo);
        }

        for (std::size_t gi = 0; gi < g_cnt; ++gi) {
          const double y_k = start_y + static_cast<double>(gi) * step;
          for (std::size_t pi : groups[gi].edge_indices) {
            prepared[pi].ns_turn_y = y_k;
            prepared[pi].ns_shared_gap = true;
          }
        }
      }
    }

    for (PreparedEdge& pe : prepared) {
      if (pe.dropped) {
        continue;
      }
      const RoutedEdgePlan& ep = *pe.plan;
      if (pe.mode == EdgeMode::kReverseCorridor) {
        const std::size_t c_idx = ep.dst_layer;
        if (std::abs(pe.a.y - pe.b.y) >= kStraightEps) {
          record_span(c_idx, ep.net_key, pe.b.y, pe.a.y);
        }
      } else if (pe.mode == EdgeMode::kAdjacentEastToNs) {
        const std::size_t net_cnt =
            corridor_net_edge_count[ep.src_layer][ep.net_key];
        if (!pe.ns_shared_gap && net_cnt <= 1 && pe.a.y >= pe.ns_y_lo &&
            pe.a.y <= pe.ns_y_hi) {
          pe.ns_direct_l = true;
        } else if (std::abs(pe.a.y - pe.ns_turn_y) >= kStraightEps) {
          record_span(ep.src_layer, ep.net_key, pe.a.y, pe.ns_turn_y);
        }
      } else if (pe.mode == EdgeMode::kAdjacentNsToWest) {
        const std::size_t net_cnt =
            corridor_net_edge_count[ep.src_layer][ep.net_key];
        if (!pe.ns_shared_gap && net_cnt <= 1 && pe.b.y >= pe.ns_y_lo &&
            pe.b.y <= pe.ns_y_hi) {
          pe.ns_direct_l = true;
        } else if (std::abs(pe.ns_turn_y - pe.b.y) >= kStraightEps) {
          record_span(ep.src_layer, ep.net_key, pe.ns_turn_y, pe.b.y);
        }
      } else if (ep.is_global_bus) {
        record_span(ep.src_layer, ep.net_key, pe.a.y, pe.y_bus);
        record_span(ep.dst_layer - 1, ep.net_key, pe.y_bus, pe.b.y);
      } else if (ep.dummy_slot_indices.empty()) {
        if (std::abs(pe.a.y - pe.b.y) >= kStraightEps) {
          record_span(ep.src_layer, ep.net_key, pe.a.y, pe.b.y);
        }
      } else {
        double prev_y = pe.a.y;
        std::size_t cur_layer = ep.src_layer;
        for (std::size_t di : ep.dummy_slot_indices) {
          const double next_y = dummy_y[di];
          record_span(cur_layer, ep.net_key, prev_y, next_y);
          prev_y = next_y;
          ++cur_layer;
        }
        record_span(cur_layer, ep.net_key, prev_y, pe.b.y);
      }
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
      for (auto& kv : corridor_net_spans[c]) {
        NetSpanItem item;
        item.net_key = kv.first;
        item.y_min = kv.second.y_min;
        item.y_max = kv.second.y_max;
        item.left_ys = std::move(kv.second.left_ys);
        item.right_ys = std::move(kv.second.right_ys);
        items.push_back(std::move(item));
      }
      corridor_track_x[c] =
          AssignCorridorTrackX(items, col_r[c], col_l[c + 1], end_clear);
    }

    auto pick_corridor_jog_x = [&](std::size_t c_idx,
                                   std::uint64_t net_key) -> double {
      const auto it = corridor_track_x[c_idx].find(net_key);
      if (it != corridor_track_x[c_idx].end()) {
        return it->second;
      }
      return (col_r[c_idx] + col_l[c_idx + 1]) * 0.5;
    };

    // 6. Stitch exact orthogonal polylines with PinPosition() endpoints.
    for (const PreparedEdge& pe : prepared) {
      if (pe.dropped) {
        continue;
      }
      const RoutedEdgePlan& ep = *pe.plan;
      std::vector<Point> pts;
      pts.reserve(6 + ep.dummy_slot_indices.size() * 2);
      pts.push_back(pe.a);

      if (pe.mode == EdgeMode::kReverseCorridor) {
        const std::size_t c_idx = ep.dst_layer;
        if (std::abs(pe.a.y - pe.b.y) < kStraightEps) {
          if (pe.a.y == pe.b.y) {
            AppendOrthoPoint(&pts, pe.b);
          } else {
            const double xm = pick_corridor_jog_x(c_idx, ep.net_key);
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
      } else if (pe.mode == EdgeMode::kAdjacentEastToNs) {
        if (pe.ns_direct_l) {
          AppendOrthoPoint(&pts, {pe.b.x, pe.a.y});
          AppendOrthoPoint(&pts, pe.b);
        } else if (std::abs(pe.a.y - pe.ns_turn_y) < kStraightEps) {
          if (pe.a.y == pe.ns_turn_y) {
            AppendOrthoPoint(&pts, {pe.b.x, pe.ns_turn_y});
            AppendOrthoPoint(&pts, pe.b);
          } else {
            const double xm = pick_corridor_jog_x(ep.src_layer, ep.net_key);
            AppendOrthoPoint(&pts, {xm, pe.a.y});
            AppendOrthoPoint(&pts, {xm, pe.ns_turn_y});
            AppendOrthoPoint(&pts, {pe.b.x, pe.ns_turn_y});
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
          AppendOrthoPoint(&pts, {xk, pe.ns_turn_y});
          AppendOrthoPoint(&pts, {pe.b.x, pe.ns_turn_y});
          AppendOrthoPoint(&pts, pe.b);
        }
      } else if (pe.mode == EdgeMode::kAdjacentNsToWest) {
        if (pe.ns_direct_l) {
          AppendOrthoPoint(&pts, {pe.a.x, pe.b.y});
          AppendOrthoPoint(&pts, pe.b);
        } else if (std::abs(pe.ns_turn_y - pe.b.y) < kStraightEps) {
          AppendOrthoPoint(&pts, {pe.a.x, pe.ns_turn_y});
          if (pe.ns_turn_y != pe.b.y) {
            const double xm = pick_corridor_jog_x(ep.src_layer, ep.net_key);
            AppendOrthoPoint(&pts, {xm, pe.ns_turn_y});
            AppendOrthoPoint(&pts, {xm, pe.b.y});
          }
          AppendOrthoPoint(&pts, pe.b);
        } else {
          const auto it = corridor_track_x[ep.src_layer].find(ep.net_key);
          if (it == corridor_track_x[ep.src_layer].end()) {
            fallback_set.insert(ep.conn_id);
            continue;
          }
          const double xk = it->second;
          AppendOrthoPoint(&pts, {pe.a.x, pe.ns_turn_y});
          AppendOrthoPoint(&pts, {xk, pe.ns_turn_y});
          AppendOrthoPoint(&pts, {xk, pe.b.y});
          AppendOrthoPoint(&pts, pe.b);
        }
      } else if (ep.is_global_bus) {
        const auto it_src = corridor_track_x[ep.src_layer].find(ep.net_key);
        const auto it_dst = corridor_track_x[ep.dst_layer - 1].find(ep.net_key);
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
            const double xm = pick_corridor_jog_x(ep.src_layer, ep.net_key);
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
