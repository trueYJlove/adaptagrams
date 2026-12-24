// Large-scale L0 routing benchmark harness (sync, async, and provincial grid).
// Reports p50/p95/p99 latency, fallback counts, and optional SVG diagnostics.
// See docs/guide/15_testing_and_benchmarks.md

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <numeric>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "localroute/async_local_router.h"
#include "localroute/electrical_layout.h"
#include "localroute/spatial_grid_index.h"
#include "localroute/topology_generator.h"
#include "provincial_grid_fixture.h"

namespace localroute {
namespace {

using Clock = std::chrono::steady_clock;

double ElapsedMs(Clock::time_point t) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}

void PrintRow(const std::string& mode, unsigned n, const std::string& scene,
              unsigned threads, std::vector<double> v,
              const std::vector<const Route*>& routes,
              unsigned unexpected = 0) {
  unsigned valid = 0;
  unsigned display = 0;
  unsigned failed = 0;
  unsigned calls = 0;
  unsigned retries = 0;
  unsigned peak = 0;
  std::vector<unsigned> windows;
  bool known = !routes.empty();
  Profile total;
  unsigned reused = 0;
  unsigned simple = 0;
  unsigned pending = 0;
  std::array<unsigned, 6> reasons{};
  for (const Route* r : routes) {
    if (!r) {
      known = false;
      break;
    }
    reused += r->method == RouteMethod::kReuse && r->status == Status::kValid;
    simple += r->method == RouteMethod::kSimple && r->status == Status::kValid;
    pending += r->status == Status::kPending;
    ++reasons[static_cast<unsigned>(r->outcome)];
    const auto& p = r->profile;
    total.query_ms += p.query_ms;
    total.setup_ms += p.setup_ms;
    total.graph_ms += p.graph_ms;
    total.search_ms += p.search_ms;
    total.validation_ms += p.validation_ms;
    total.native_other_ms += p.native_other_ms;
    total.invalid_attempts += p.invalid_attempts;
    total.collision_attempts += p.collision_attempts;
    total.capped_attempts += p.capped_attempts;
    valid += r->status == Status::kValid;
    display += r->status == Status::kDisplayOnly;
    failed += r->status == Status::kFailed;
    calls += r->calls;
    retries += r->retries;
    peak = std::max(peak, r->window);
    windows.push_back(r->window);
  }
  std::sort(v.begin(), v.end());
  std::sort(windows.begin(), windows.end());
  auto percentile = [&](double p) {
    return v[static_cast<size_t>(std::ceil(p * v.size())) - 1];
  };
  std::cout << mode << ',' << n << ',' << scene << ',' << threads << ','
            << v.size() << ',';
  if (v.empty()) {
    std::cout << "NA,NA,NA,NA,NA,";
  } else {
    std::cout << std::accumulate(v.begin(), v.end(), 0.0) / v.size() << ','
              << percentile(0.5) << ',' << percentile(0.95) << ','
              << percentile(0.99) << ',' << v.back() << ',';
  }
  if (known) {
    std::cout << valid << ',' << display << ',' << failed << ',' << calls << ','
              << retries << ','
              << (windows.empty() ? 0
                                  : windows[static_cast<size_t>(std::ceil(
                                                0.99 * windows.size())) -
                                            1])
              << ',' << peak << ',' << unexpected << ',' << reused << ','
              << simple << ',' << pending << ',' << total.query_ms << ','
              << total.setup_ms << ',' << total.graph_ms << ','
              << total.search_ms << ',' << total.validation_ms << ','
              << total.native_other_ms << ',' << total.invalid_attempts << ','
              << total.collision_attempts << ',' << total.capped_attempts << ','
              << reasons[1] << ',' << reasons[2] << ',' << reasons[3] << ','
              << reasons[4] << ',' << reasons[5];
  } else {
    for (int i = 0; i < 25; ++i) {
      std::cout << (i ? ",NA" : "NA");
    }
  }
  std::cout << std::endl;
}

// Keep the standard ten-column fixture, but do not wrap into the next
// row twice when the small synthetic grid has fewer than ten columns.
std::vector<Id> DragGroup(const Topology& top, unsigned count) {
  const unsigned width = std::min(10u, top.side);
  std::vector<Id> ids;
  for (unsigned i = 0; i < count; ++i) {
    const Id id = (i / width) * top.side + i % width;
    if (id >= top.blocks.size() || (!ids.empty() && id <= ids.back())) {
      throw std::runtime_error("invalid benchmark drag group");
    }
    ids.push_back(id);
  }
  return ids;
}

void RunAsyncBench(const Topology& top, unsigned n) {
  auto now = Clock::now();
  LocalOrthogonalRouter initial;
  for (const auto& b : top.blocks) {
    initial.AddBlock(b);
  }
  for (const auto& c : top.conns) {
    initial.AddConnector(c);
  }
  AsyncLocalRouter router(std::move(initial));
  router.Prioritize(top.blocks.front().rect.Pad(512));
  router.StartAll();
  std::vector<const Route*> routes;
  PrintRow("async_owner", n, "first_interactive_proxy", 1, {ElapsedMs(now)},
           routes);
  std::vector<double> poll_times;
  auto wait = [&] {
    const auto limit = Clock::now() + std::chrono::minutes(5);
    while (router.NeedsPoll()) {
      if (Clock::now() > limit) {
        throw std::runtime_error("async benchmark timeout");
      }
      std::vector<Id> updated;
      const auto tick = Clock::now();
      const auto solved = router.Poll(128, &updated);
      poll_times.push_back(ElapsedMs(tick));
      if (updated.size() > 128 || solved > updated.size()) {
        throw std::runtime_error("async poll exceeded update budget");
      }
      if (solved == 0 && updated.empty()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
  };
  wait();
  const double cold = ElapsedMs(now);
  for (const auto& c : top.conns) {
    routes.push_back(&router.view().route(c.id));
  }
  PrintRow("async_owner", n, "async_full", 1, {cold}, routes);
  PrintRow("async_owner", n, "cold_poll", 1, poll_times, routes);
  for (unsigned count : {1u, 20u}) {
    const auto ids =
        count == 1 ? std::vector<Id>{n / 2} : DragGroup(top, count);
    std::vector<double> samples;
    for (unsigned frame = 0; frame < 100; ++frame) {
      std::vector<std::pair<Id, Rect>> moves;
      for (Id id : ids) {
        const Rect b = top.blocks[id].rect;
        const double d = static_cast<double>(frame % 10) * 2.0;
        moves.push_back({id, {b.l + d, b.t + d, b.r + d, b.b + d}});
      }
      now = Clock::now();
      router.Move(moves);
      router.Poll();
      samples.push_back(ElapsedMs(now));
      std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    poll_times.clear();
    now = Clock::now();
    router.Settle();
    wait();
    const double settled = ElapsedMs(now);
    PrintRow("async_owner", n, count == 1 ? "owner_A_proxy" : "owner_B20_proxy",
             1, samples, {});
    PrintRow("async_owner", n, count == 1 ? "settled_A" : "settled_B20", 1,
             {settled}, {});
    PrintRow("async_owner", n, count == 1 ? "settle_poll_A" : "settle_poll_B20",
             1, poll_times, {});
  }
}

int RunProvincialGridBench(unsigned target_nodes) {
  if (target_nodes < 20) {
    return 2;
  }
  auto fx = test_fixture::BuildProvincialGridFixture(target_nodes);
  const unsigned subs = fx.subs;
  auto& blocks = fx.blocks;
  auto& conns = fx.conns;
  auto& hints = fx.hints;
  auto& edge_hints = fx.edge_hints;

  LayoutConfig cfg;
  cfg.enable_electrical_layout = true;
  cfg.enable_busbar_sld_layout = true;
  cfg.auto_rotate_physical_components = true;
  const auto t0 = Clock::now();
  const LayoutResult res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, edge_hints);
  const double elapsed_ms = ElapsedMs(t0);

  std::unordered_map<Id, Rect> rmap;
  rmap.reserve(res.block_rects.size());
  SpatialGridIndex idx(256.0);
  unsigned non_finite = 0;
  for (const auto& kv : res.block_rects) {
    const Rect& r = kv.second;
    if (!std::isfinite(r.l) || !std::isfinite(r.t) || !std::isfinite(r.r) ||
        !std::isfinite(r.b) || !(r.l < r.r) || !(r.t < r.b)) {
      ++non_finite;
    }
    rmap[kv.first] = r;
    idx.Insert(kv.first, r, /*allow_overflow=*/true);
  }
  unsigned overlaps = 0;
  for (const auto& kv : res.block_rects) {
    const Rect& a = kv.second;
    for (Id peer : idx.Query(a.Pad(1.0))) {
      if (peer <= kv.first) {
        continue;
      }
      const Rect& b = rmap.at(peer);
      if (a.r > b.l + 1e-6 && a.l < b.r - 1e-6 &&
          a.b > b.t + 1e-6 && a.t < b.b - 1e-6) {
        ++overlaps;
      }
    }
  }

  unsigned bad_routes = 0;
  for (const auto& rkv : res.layered_routes) {
    const std::vector<Point>& pts = rkv.second;
    if (pts.size() < 2) {
      ++bad_routes;
      continue;
    }
    for (std::size_t i = 0; i < pts.size(); ++i) {
      if (!std::isfinite(pts[i].x) || !std::isfinite(pts[i].y)) {
        ++bad_routes;
        break;
      }
      if (i > 0) {
        const double dx = std::abs(pts[i].x - pts[i - 1].x);
        const double dy = std::abs(pts[i].y - pts[i - 1].y);
        if (!((dx <= 1e-6 && dy > 1e-6) || (dy <= 1e-6 && dx > 1e-6) ||
              (dx <= 1e-6 && dy <= 1e-6))) {
          ++bad_routes;
          break;
        }
      }
    }
  }

  unsigned bad_pins = 0;
  for (const auto& pkv : res.block_updated_pins) {
    for (const Pin& p : pkv.second) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
          p.x < -1e-6 || p.x > 1.0 + 1e-6 ||
          p.y < -1e-6 || p.y > 1.0 + 1e-6 || p.dirs == 0) {
        ++bad_pins;
      }
    }
  }

  const double routed_ratio =
      static_cast<double>(res.layered_routes.size()) /
      static_cast<double>(std::max<std::size_t>(1, conns.size()));

  std::cout << "provincial_grid," << blocks.size() << ",buses=" << (subs * 2u)
            << ",conns=" << conns.size() << ",elapsed_ms=" << elapsed_ms
            << ",routed=" << res.layered_routes.size()
            << ",fallback=" << res.fallback_route_conns.size()
            << ",routed_ratio=" << routed_ratio
            << ",overlaps=" << overlaps << ",non_finite=" << non_finite
            << ",bad_routes=" << bad_routes << ",bad_pins=" << bad_pins
            << "\n";

  if (res.block_rects.size() != blocks.size() || non_finite > 0 ||
      overlaps > 0 || bad_routes > 0 || bad_pins > 0 ||
      routed_ratio < 0.40) {
    return 1;
  }
#if defined(NDEBUG) || defined(__OPTIMIZE__)
  if (target_nodes <= 5000u && elapsed_ms >= 400.0) {
    return 1;
  }
#endif
  return 0;
}

}  // namespace
}  // namespace localroute

// CLI contract: bench_large_scale [N] [mode] [svg_out_dir].
// Exercises single-block drag (A), batch drag (B20/B50), and dense drag (C).
int main(int argc, char** argv) {
  using namespace localroute;
  if (argc >= 2 && std::string(argv[1]) == "provincial_grid") {
    if (argc >= 3) {
      return RunProvincialGridBench(
          static_cast<unsigned>(std::stoul(argv[2])));
    }
    const int r3 = RunProvincialGridBench(3000u);
    const int r5 = RunProvincialGridBench(5000u);
    return (r3 != 0) ? r3 : r5;
  }
  if (argc < 3) {
    return 2;
  }
  const std::string mode = argv[1];
  const unsigned n = std::stoul(argv[2]);
  if (n < 64 || n > 10000) {
    return 2;
  }
  const Topology top = GenerateTopology(n);
  if (mode == "async") {
    RunAsyncBench(top, n);
    return 0;
  }
  if (mode != "local1" && mode != "local4" && mode != "profile4" &&
      mode != "legacy4") {
    return 2;
  }
  const unsigned threads = mode == "local1" ? 1 : 4;
  auto start = Clock::now();
  Config cfg;
  cfg.profile = mode == "profile4" || mode == "legacy4";
  cfg.fast_paths = mode != "legacy4";
  LocalOrthogonalRouter r(cfg);
  std::vector<std::vector<Id>> adj(n);
  for (const auto& b : top.blocks) {
    r.AddBlock(b);
  }
  for (const auto& c : top.conns) {
    r.AddConnector(c);
    adj[c.src].push_back(c.id);
    adj[c.dst].push_back(c.id);
  }
  r.RouteAllParallel(threads);
  const double cold = ElapsedMs(start);
  std::vector<const Route*> all;
  for (const auto& c : top.conns) {
    all.push_back(&r.route(c.id));
  }
  PrintRow(r.solver_name(), n, "D_cold", threads, {cold}, all);
  if (cfg.profile && argc > 3) {
    std::ofstream out(std::string(argv[3]) + "/" + mode + "-" +
                      std::to_string(n) + "-lines.csv");
    if (!out) {
      throw std::runtime_error("cannot write line profile");
    }
    out << "id,span,window,status,method,outcome,calls,retries,query_ms,"
           "setup_ms,graph_ms,search_ms,validation_ms,other_ms,"
           "invalid_attempts,collision_attempts,capped_attempts\n";
    for (const auto& c : top.conns) {
      const Rect& a = r.block(c.src).rect;
      const Rect& b = r.block(c.dst).rect;
      const Route& q = r.route(c.id);
      const Profile& p = q.profile;
      out << c.id << ','
          << (std::abs(a.l + a.r - b.l - b.r) +
              std::abs(a.t + a.b - b.t - b.b)) *
                 0.5
          << ',' << q.window << ',' << static_cast<unsigned>(q.status) << ','
          << static_cast<unsigned>(q.method) << ','
          << static_cast<unsigned>(q.outcome) << ',' << q.calls << ','
          << q.retries << ',' << p.query_ms << ',' << p.setup_ms << ','
          << p.graph_ms << ',' << p.search_ms << ',' << p.validation_ms << ','
          << p.native_other_ms << ',' << p.invalid_attempts << ','
          << p.collision_attempts << ',' << p.capped_attempts << '\n';
    }
  }
  if (mode == "legacy4" || mode == "profile4") {
    return 0;
  }
  const Rect mid = r.block(n / 2).rect;
  // The tiny horizontal drag stays within this fixture's clearances.
  // Derive expected IDs from the input topology, not the router's index.
  const std::set<Id> expected_drag(adj[n / 2].begin(), adj[n / 2].end());
  unsigned unexpected_drag = 0;
  std::vector<double> d_frames;
  std::vector<Route> d_stats;
  for (int i = 0; i < 10; ++i) {
    start = Clock::now();
    r.MoveBlock(n / 2, i % 2 ? 2 : -2, 0);
    const auto changed = r.RerouteAffected({n / 2});
    d_frames.push_back(ElapsedMs(start));
    if (!std::equal(changed.begin(), changed.end(), expected_drag.begin(),
                    expected_drag.end())) {
      ++unexpected_drag;
    }
    for (Id id : changed) {
      d_stats.push_back(r.route(id));
    }
  }
  std::vector<const Route*> d_refs;
  for (const auto& q : d_stats) {
    d_refs.push_back(&q);
  }
  PrintRow(r.solver_name(), n, "D_drag", 1, d_frames, d_refs, unexpected_drag);
  if (unexpected_drag) return 1;
  if (threads == 1) {
    return 0;
  }
  r.MoveBlocksBatch({{n / 2, mid}});
  r.RerouteAffected({n / 2});
  std::vector<Id> selected;
  std::mt19937 rng(42);
  for (unsigned deg = 2; deg <= 8 && selected.size() < 10; ++deg) {
    for (unsigned offset = 0, base = rng() % n;
         offset < n && selected.size() < 10; ++offset) {
      const Id id = (base + offset) % n;
      if (adj[id].size() == deg) {
        selected.push_back(id);
        if (deg != 4 || selected.size() >= 5) {
          break;
        }
      }
    }
  }
  for (Id id = 0; id < n && selected.size() < 10; ++id) {
    if (adj[id].size() >= 2 && adj[id].size() <= 8 &&
        std::find(selected.begin(), selected.end(), id) == selected.end()) {
      selected.push_back(id);
    }
  }
  if (selected.size() != 10) {
    return 3;
  }
  auto run = [&](const std::string& scene, const std::vector<Id>& ids,
                 unsigned frames, std::vector<double>* times,
                 std::vector<Route>* stats, unsigned* unexpected) {
    std::vector<Rect> initial;
    std::set<Id> expected;
    for (Id id : ids) {
      initial.push_back(r.block(id).rect);
      expected.insert(adj[id].begin(), adj[id].end());
    }
    for (unsigned i = 0; i < frames; ++i) {
      const double dx =
          scene == "C" ? (1 + i) * 2.0 : static_cast<double>(i % 10) * 2.0;
      const double dy = scene == "C" ? 49.0 : static_cast<double>(i / 10) * 3.0;
      std::vector<std::pair<Id, Rect>> moves;
      for (size_t j = 0; j < ids.size(); ++j) {
        const Rect b = initial[j];
        moves.push_back({ids[j], {b.l + dx, b.t + dy, b.r + dx, b.b + dy}});
      }
      const auto tick = Clock::now();
      r.MoveBlocksBatch(moves);
      const auto changed = r.RerouteAffected(ids);
      times->push_back(ElapsedMs(tick));
      if (changed.size() != expected.size() ||
          !std::equal(changed.begin(), changed.end(), expected.begin())) {
        ++(*unexpected);
      }
      for (Id id : changed) {
        Route q = r.route(id);
        q.points.clear();
        stats->push_back(std::move(q));
      }
      if (scene == "C" && n == 10000 && i + 1 == frames && argc > 3) {
        const Rect v = initial.front().Pad(310);
        r.ExportRegionToSvg(std::string(argv[3]) + "/drag_after_lazy_astar.svg",
                            v, changed);
      }
    }
    std::vector<std::pair<Id, Rect>> restore;
    for (size_t j = 0; j < ids.size(); ++j) {
      restore.push_back({ids[j], initial[j]});
    }
    r.MoveBlocksBatch(restore);
    r.RerouteAffected(ids);
  };

  for (const char* scene_cstr : {"A", "B20", "B50", "C"}) {
    const std::string scene(scene_cstr);
    std::vector<double> times;
    std::vector<Route> stats;
    unsigned extra = 0;
    if (scene == "A") {
      for (Id id : selected) {
        run(scene, {id}, 20, &times, &stats, &extra);
      }
    } else if (scene == "C") {
      const Id id =
          static_cast<Id>(std::max_element(adj.begin(), adj.end(),
                                           [](const auto& a, const auto& b) {
                                             return a.size() < b.size();
                                           }) -
                          adj.begin());
      if (n == 10000 && argc > 3) {
        r.ExportRegionToSvg(std::string(argv[3]) + "/drag_before.svg",
                            r.block(id).rect.Pad(310));
      }
      run(scene, {id}, 200, &times, &stats, &extra);
    } else {
      const unsigned count = scene == "B20" ? 20 : 50;
      run(scene, DragGroup(top, count), 200, &times, &stats, &extra);
    }
    std::vector<const Route*> refs;
    for (const auto& q : stats) {
      refs.push_back(&q);
    }
    PrintRow(r.solver_name(), n, scene, 1, times, refs, extra);
    if (extra) {
      return 1;
    }
  }
  return 0;
}
