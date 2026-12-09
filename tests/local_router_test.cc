#include <array>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <map>
#include <memory>
#include <queue>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "../src/busbar_sld_layout.h"
#include "../src/channel_nudger.h"
#include "../src/electrical_placement_solvers.h"
#include "../src/geometry_utils.h"
#include "localroute/async_local_router.h"
#include "localroute/electrical_layout.h"
#include "localroute/layered_layout.h"
#include "topology_generator.h"

namespace localroute {
namespace {

#define CHECK(x)                                                           \
  do {                                                                     \
    if (!(x)) {                                                            \
      throw std::runtime_error(#x " at line " + std::to_string(__LINE__)); \
    }                                                                      \
  } while (0)

Block MakeBlock(Id id, Rect r) {
  return {id, r, {{1, 1.0, 0.5, kRight}, {2, 0.0, 0.5, kLeft}}};
}

void AddPair(LocalOrthogonalRouter* r) {
  r->AddBlock(MakeBlock(1, {0, 0, 40, 40}));
  r->AddBlock(MakeBlock(2, {200, 0, 240, 40}));
  r->AddConnector({1, 1, 1, 2, 2});
}

class SpySolver final : public LocalRouteSolver {
 public:
  const char* name() const override { return "spy"; }

  std::vector<Point> Solve(const Request& r) const override {
    seen_.push_back(r.conn.id);
    nudge_ = r.nudge;
    return inner_->Solve(r);
  }

  std::vector<Id>& seen() const { return seen_; }
  bool nudge() const { return nudge_; }

 private:
  std::shared_ptr<const LocalRouteSolver> inner_ = LazyHananAStarSolver();
  mutable std::vector<Id> seen_;
  mutable bool nudge_ = false;
};

void TestGrid() {
  SpatialGridIndex g(100);
  g.Insert(99999, {-30, -30, -20, -20});
  g.Update(99999, {-15, -15, -10, -10});
  CHECK(g.Query({-30, -30, -20, -20}).empty());
  CHECK(g.Query({-10, -10, -10, -10}) == std::vector<Id>{99999});
  g.Remove(99999);
  std::mt19937 rng(42);
  std::vector<Rect> v;
  for (Id i = 0; i < 10000; ++i) {
    const double x = static_cast<int>(rng() % 8000) - 4000;
    const double y = static_cast<int>(rng() % 8000) - 4000;
    v.push_back({x, y, x + 50, y + 60});
    g.Insert(i, v.back());
  }
  for (Id i = 0; i < 10000; i += 2) {
    v[i] = v[i].Pad(40);
    g.Update(i, v[i]);
  }
  for (Id i = 0; i < 10000; i += 3) {
    g.Remove(i);
  }
  for (int j = 0; j < 100; ++j) {
    const double x = static_cast<int>(rng() % 8000) - 4000;
    const double y = static_cast<int>(rng() % 8000) - 4000;
    const Rect q{x, y, x + 350, y + 400};
    std::vector<Id> want;
    for (Id i = 0; i < 10000; ++i) {
      if (i % 3 && v[i].Intersects(q)) {
        want.push_back(i);
      }
    }
    CHECK(g.Query(q) == want);
  }
}

void TestDirty() {
  auto s = std::make_shared<SpySolver>();
  Config cfg;
  cfg.settle_nudge = true;
  cfg.fast_paths = false;
  LocalOrthogonalRouter r(cfg, s);
  AddPair(&r);
  r.AddBlock(MakeBlock(3, {100, 80, 140, 120}));
  r.AddBlock(MakeBlock(4, {300, 80, 340, 120}));
  r.AddConnector({2, 3, 1, 4, 2});
  r.RouteAllParallel(1);
  const auto old1 = r.route(1).points;
  CHECK(r.route(1).status == Status::kValid && old1.size() >= 2);
  s->seen().clear();
  r.MoveBlocksBatch({{3, {100, 5, 140, 45}}});
  CHECK(r.route(1).status == Status::kValid);
  CHECK(r.route(2).status == Status::kPending);
  CHECK(r.RerouteAffected({3, 3}) == std::vector<Id>{2});
  CHECK(s->seen() == std::vector<Id>{2});
  CHECK(r.route(1).points == old1);
  s->seen().clear();
  r.RerouteAffected({3}, true);
  CHECK(s->nudge() && s->seen() == std::vector<Id>{2});
  r.RemoveBlock(3);
  r.MoveBlock(4, 0, 5);
  CHECK(r.RerouteAffected({4}).empty());
}

void TestAvoid() {
  Config cfg;
  cfg.fast_paths = false;
  LocalOrthogonalRouter r(cfg);
  AddPair(&r);
  r.AddBlock(MakeBlock(3, {100, -10, 140, 50}));
  r.AddBlock(MakeBlock(4, {220, 120, 260, 160}));
  r.AddConnector({2, 1, 1, 4, 2});
  r.RouteAllParallel(1);
  for (Id id : {1u, 2u}) {
    const auto a = r.route(id);
    CHECK(a.status == Status::kValid);
    CHECK(a.points.size() >= 4);
    CHECK(a.points[1].x > a.points[0].x);
    CHECK(a.points[a.points.size() - 2].x < a.points.back().x);
    for (size_t j = 1; j < a.points.size(); ++j) {
      const Rect seg = Box(a.points[j - 1], a.points[j]);
      CHECK(seg.l == seg.r || seg.t == seg.b);
      CHECK(!(seg.l < 148 && seg.r > 92 && seg.t < 58 && seg.b > -18));
    }
  }
}

class WallSolver final : public LocalRouteSolver {
 public:
  const char* name() const override { return "wall-test"; }
  std::vector<Point> Solve(const Request& q) const override {
    for (const Block* o : q.obstacles) {
      if (o->id == 9) {
        return {{40, 20},   {45, 20},  {45, -80},
                {195, -80}, {195, 20}, {200, 20}};
      }
    }
    return {{40, 20}, {200, 20}};
  }
};

void TestExpansion() {
  Config cfg;
  cfg.buffer = 4;
  cfg.padding = 10;
  cfg.fast_paths = false;
  cfg.budget = 3;
  auto s = std::make_shared<WallSolver>();
  LocalOrthogonalRouter r(cfg, s);
  AddPair(&r);
  r.AddBlock(MakeBlock(8, {75, 26, 85, 34}));
  r.AddBlock(MakeBlock(9, {110, -65, 125, 35}));
  r.RouteAllParallel(1);
  const auto a = r.route(1);
  CHECK(a.status == Status::kValid);
  CHECK(a.retries == 1 && a.calls == 2 && a.window == 3);
  cfg.budget = 2;
  LocalOrthogonalRouter limited(cfg, s);
  AddPair(&limited);
  limited.AddBlock(MakeBlock(9, {110, -65, 125, 35}));
  limited.RouteAllParallel(1);
  CHECK(limited.route(1).status == Status::kDisplayOnly);
}

void TestOverlap() {
  LocalOrthogonalRouter r;
  AddPair(&r);
  r.MoveBlocksBatch({{2, {0, 0, 40, 40}}});
  r.RouteAllParallel(1);
  CHECK(r.route(1).status != Status::kValid);
  r.MoveBlocksBatch({{2, {40, 0, 80, 40}}});
  r.RouteAllParallel(1);
  CHECK(r.route(1).status == Status::kFailed);
  r.MoveBlocksBatch({{2, {200, 0, 240, 40}}});
  r.AddBlock(MakeBlock(3, {30, 10, 65, 30}));
  r.RouteAllParallel(1);
  CHECK(r.route(1).status == Status::kDisplayOnly && r.route(1).calls == 0);

  // Close forward flush Right -> Left aligned blocks: 2-point short direct.
  {
    LocalOrthogonalRouter flush;
    flush.AddBlock(MakeBlock(1, {0.0, 0.0, 40.0, 40.0}));
    flush.AddBlock(MakeBlock(2, {44.0, 0.0, 84.0, 40.0}));
    flush.AddConnector({1, 1, 1, 2, 2});
    flush.RouteAllParallel(1);
    const Route& rt = flush.route(1);
    CHECK(rt.status == Status::kDisplayOnly);
    CHECK(rt.points.size() == 2);
    CHECK((rt.points[0] == Point{40.0, 20.0}));
    CHECK((rt.points[1] == Point{44.0, 20.0}));
  }

  // Overlapping Right -> Left reversed blocks: outer-loop fallback.
  {
    LocalOrthogonalRouter ov;
    const Rect r1{100.0, 0.0, 180.0, 60.0};
    const Rect r2{110.0, 10.0, 190.0, 70.0};
    ov.AddBlock(MakeBlock(1, r1));
    ov.AddBlock(MakeBlock(2, r2));
    ov.AddConnector({1, 1, 1, 2, 2});
    ov.RouteAllParallel(1);
    const Route& rt = ov.route(1);
    CHECK(rt.status == Status::kDisplayOnly);
    CHECK(rt.points.size() == 6);
    // First leg exits strictly right, last leg enters from left going right.
    CHECK(rt.points[0].y == rt.points[1].y);
    CHECK(rt.points[1].x > rt.points[0].x);
    CHECK(rt.points[4].y == rt.points[5].y);
    CHECK(rt.points[4].x < rt.points[5].x);
    // Horizontal cross-rail lies strictly outside the union bounding box U.
    const double u_top = std::min(r1.t, r2.t);
    const double u_bot = std::max(r1.b, r2.b);
    CHECK(rt.points[2].y == rt.points[3].y);
    CHECK(rt.points[2].y < u_top || rt.points[2].y > u_bot);
  }

  // Non-overlapping far blocks with a buried pin must NOT trigger a full-span
  // outer loop; must remain a compact L/Z inside Box(a, b).
  {
    LocalOrthogonalRouter sep;
    sep.AddBlock(MakeBlock(1, {0.0, 0.0, 80.0, 50.0}));
    sep.AddBlock(MakeBlock(2, {400.0, 120.0, 480.0, 170.0}));
    sep.AddBlock(MakeBlock(3, {70.0, 0.0, 110.0, 50.0}));  // Buries pin (80,25)
    sep.AddConnector({1, 1, 1, 2, 2});
    sep.RouteAllParallel(1);
    const Route& rt = sep.route(1);
    CHECK(rt.status == Status::kDisplayOnly);
    CHECK(rt.outcome == Outcome::kBuriedPin);
    CHECK(rt.points.size() <= 4);
    for (const Point p : rt.points) {
      CHECK(p.x >= 80.0 && p.x <= 400.0);
      CHECK(p.y >= 25.0 && p.y <= 145.0);
    }
  }
}

void TestParallel() {
  LocalOrthogonalRouter r;
  for (Id i = 0; i < 500; ++i) {
    const double x = (i % 25) * 160.0;
    const double y = (i / 25) * 90.0;
    r.AddBlock(MakeBlock(i, {x, y, x + 70, y + 40}));
    if (i % 25) {
      r.AddConnector({i, i - 1, 1, i, 2});
    }
  }
  r.RouteAllParallel(1);
  std::vector<Route> ref(500);
  for (Id i = 1; i < 500; ++i) {
    if (i % 25) {
      ref[i] = r.route(i);
      CHECK(ref[i].status == Status::kValid);
    }
  }
  for (int rep = 0; rep < 4; ++rep) {
    r.RouteAllParallel(4);
    for (Id i = 1; i < 500; ++i) {
      if (i % 25) {
        const auto& q = r.route(i);
        CHECK(q.status == ref[i].status && q.points == ref[i].points);
      }
    }
  }
}

void TestFastReuseAndNoThirdPartyReroute() {
  auto s = std::make_shared<SpySolver>();
  LocalOrthogonalRouter r(Config{}, s);
  AddPair(&r);
  r.AddBlock(MakeBlock(3, {100, 80, 140, 120}));
  r.RouteAllParallel(1);
  CHECK(r.route(1).status == Status::kValid &&
        r.route(1).method == RouteMethod::kSimple);
  r.MoveBlocksBatch({{1, {0, 5, 40, 45}}, {2, {200, 5, 240, 45}}});
  CHECK(r.route(1).status == Status::kPending);
  CHECK(r.RerouteAffected({1, 2}) == std::vector<Id>{1});
  CHECK(r.route(1).method == RouteMethod::kReuse && s->seen().empty());
  const std::vector<Point> frozen_points = r.route(1).points;
  r.MoveBlock(3, 0, -80);
  CHECK(r.route(1).status == Status::kValid);
  CHECK(r.RerouteAffected({3}).empty());
  CHECK(r.route(1).points == frozen_points);
  CHECK(s->seen().empty());
  r.MoveBlock(1, 0, 2);
  CHECK(r.RerouteAffected({1}) == std::vector<Id>{1});
  CHECK(r.route(1).status == Status::kValid &&
        r.route(1).method == RouteMethod::kNative);
  CHECK(s->seen() == std::vector<Id>{1});
  r.MoveBlock(1, 0, 2);
  CHECK(r.RerouteAffected({1}) == std::vector<Id>{1});
  CHECK(r.route(1).status == Status::kValid &&
        r.route(1).method == RouteMethod::kReuse);
  CHECK(s->seen() == std::vector<Id>{1});
  r.RemoveConnector(1);
  CHECK(r.RerouteAffected({3}).empty());
}

class PausedSolver final : public LocalRouteSolver {
 public:
  explicit PausedSolver(std::shared_future<void> release)
      : release_(std::move(release)) {}

  const char* name() const override { return "paused"; }

  std::vector<Point> Solve(const Request& q) const override {
    if (++calls_ == 1) {
      entered_.set_value();
      release_.wait();
    }
    return inner_->Solve(q);
  }

  std::future<void> GetEnteredFuture() { return entered_.get_future(); }

 private:
  std::shared_ptr<const LocalRouteSolver> inner_ = LazyHananAStarSolver();
  mutable std::promise<void> entered_;
  std::shared_future<void> release_;
  mutable unsigned calls_ = 0;
};

void TestAsyncRouting() {
  using namespace std::chrono_literals;
  std::promise<void> release;
  auto s = std::make_shared<PausedSolver>(release.get_future().share());
  auto entered = s->GetEnteredFuture();
  Config cfg;
  cfg.fast_paths = false;
  LocalOrthogonalRouter r(cfg, s);
  AddPair(&r);
  AsyncLocalRouter router(std::move(r));
  router.StartAll();
  const auto first = entered.wait_for(5s);
  const auto pre = router.view().route(1).status;
  router.Move({{1, {0, 4, 40, 44}}});
  router.Move({{1, {0, 16, 40, 56}}});
  const auto before = router.Poll();
  const auto ghost = router.view().Preview(1).front();
  router.Settle();
  release.set_value();
  CHECK(first == std::future_status::ready && pre == Status::kPending &&
        before == 0 && (ghost == Point{40, 36}));
  const auto limit = std::chrono::steady_clock::now() + 5s;
  while (router.PendingCount() && std::chrono::steady_clock::now() < limit) {
    router.Poll();
    std::this_thread::sleep_for(1ms);
  }
  const auto& out = router.view().route(1);
  CHECK(router.PendingCount() == 0 && out.status == Status::kValid &&
        (out.points.front() == Point{40, 36}));
}

void TestBoundaryCases() {
  Config cfg;
  cfg.fast_paths = false;
  cfg.buffer = 8;

  {
    LocalOrthogonalRouter r(cfg);
    r.AddBlock(MakeBlock(1, {0, 0, 40, 40}));
    r.AddBlock(MakeBlock(2, {200, 0, 240, 40}));
    r.AddBlock(MakeBlock(3, {80, -20, 120, 60}));
    r.AddBlock(MakeBlock(4, {60, -100, 140, -36}));
    r.AddConnector({1, 1, 1, 2, 2});

    r.AddBlock(MakeBlock(10, {0, 200, 40, 240}));
    r.AddBlock(MakeBlock(11, {240, 320, 280, 360}));
    r.AddBlock(MakeBlock(12, {90, 120, 220, 260}));
    r.AddBlock(MakeBlock(13, {0, 320, 180, 380}));
    r.AddConnector({2, 10, 1, 11, 2});

    r.RouteAllParallel(1);
    CHECK(r.route(1).status == Status::kValid);
    CHECK(r.route(2).status == Status::kValid);
    bool passed_corridor_center = false;
    for (const auto& pt : r.route(2).points) {
      if (std::abs(pt.y - 290.0) < 1.0) {
        passed_corridor_center = true;
      }
    }
    CHECK(passed_corridor_center);
  }

  {
    LocalOrthogonalRouter r(cfg);
    r.AddBlock({1, {0, 100, 40, 140}, {{1, 1, 0.5, kRight}}});
    for (Id i = 0; i < 4; ++i) {
      const double y = 20.0 + i * 70.0;
      r.AddBlock(MakeBlock(10 + i, {220, y, 260, y + 40}));
      r.AddConnector({100 + i, 1, 1, 10 + i, 2});
    }
    r.AddBlock(MakeBlock(50, {110, 80, 150, 160}));
    r.RouteAllParallel(1);
    for (Id i = 0; i < 4; ++i) {
      CHECK(r.route(100 + i).status == Status::kValid);
    }
  }

  {
    LocalOrthogonalRouter r(cfg);
    r.AddBlock(MakeBlock(1, {0, 0, 40, 40}));
    r.AddBlock(MakeBlock(2, {260, 0, 300, 40}));
    r.AddBlock(MakeBlock(3, {70, -60, 100, 60}));
    r.AddBlock(MakeBlock(4, {-20, -60, 65, -25}));
    r.AddBlock(MakeBlock(5, {200, -10, 230, 100}));
    r.AddBlock(MakeBlock(6, {235, 65, 320, 100}));
    r.AddConnector({1, 1, 1, 2, 2});
    r.RouteAllParallel(1);
    CHECK(r.route(1).status == Status::kValid);
  }
}

bool SegmentsProperlyCross(Point a0, Point a1, Point b0, Point b1) {
  const bool a_vert = (a0.x == a1.x);
  const bool b_vert = (b0.x == b1.x);
  if (a_vert == b_vert) {
    return false;
  }
  const Point h0 = a_vert ? b0 : a0;
  const Point h1 = a_vert ? b1 : a1;
  const Point v0 = a_vert ? a0 : b0;
  const Point v1 = a_vert ? a1 : b1;
  const double hx_min = std::min(h0.x, h1.x);
  const double hx_max = std::max(h0.x, h1.x);
  const double vy_min = std::min(v0.y, v1.y);
  const double vy_max = std::max(v0.y, v1.y);
  return v0.x > hx_min + 1e-6 && v0.x < hx_max - 1e-6 && h0.y > vy_min + 1e-6 &&
         h0.y < vy_max - 1e-6;
}

void TestChannelNudgingParallelBundle() {
  Config cfg;
  cfg.nudge_distance = 6.0;
  cfg.enable_channel_nudging = true;
  LocalOrthogonalRouter r(cfg);

  std::vector<Pin> b1_pins;
  std::vector<Pin> b2_pins;
  for (Id i = 0; i < 10; ++i) {
    const double y = static_cast<double>(i + 1) / 11.0;
    b1_pins.push_back({100 + i, 1.0, y, kRight});
    b2_pins.push_back({200 + i, 0.0, y, kLeft});
  }
  r.AddBlock({1, {0.0, 0.0, 80.0, 260.0}, b1_pins});
  r.AddBlock({2, {340.0, 60.0, 420.0, 320.0}, b2_pins});
  for (Id i = 0; i < 10; ++i) {
    r.AddConnector({100 + i, 1, 100 + i, 2, 200 + i});
  }

  r.RouteAllParallel(1);

  std::vector<double> mid_xs;
  for (Id i = 0; i < 10; ++i) {
    const Route& rt = r.route(100 + i);
    CHECK(rt.status == Status::kValid);
    CHECK(rt.points.size() == 4);
    mid_xs.push_back(rt.points[1].x);
  }
  std::sort(mid_xs.begin(), mid_xs.end());
  for (std::size_t i = 1; i < mid_xs.size(); ++i) {
    CHECK(mid_xs[i] - mid_xs[i - 1] >= 4.0);
  }
  for (Id i = 0; i < 10; ++i) {
    const auto& pa = r.route(100 + i).points;
    for (Id j = i + 1; j < 10; ++j) {
      const auto& pb = r.route(100 + j).points;
      for (std::size_t sa = 1; sa < pa.size(); ++sa) {
        for (std::size_t sb = 1; sb < pb.size(); ++sb) {
          CHECK(!SegmentsProperlyCross(pa[sa - 1], pa[sa], pb[sb - 1], pb[sb]));
        }
      }
    }
  }
}

void TestChannelNudgingCascadeAndNoHook() {
  Config cfg;
  cfg.nudge_distance = 6.0;
  cfg.enable_channel_nudging = true;
  LocalOrthogonalRouter r(cfg);

  // Start B9 to the right of B10 so its initial route wraps around with >= 4
  // bends (6+ points), then drag B9 back to the left column to ensure Simple
  // snaps the hook away immediately.
  r.AddBlock({9, {300.0, 0.0, 390.0, 50.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({3, {0.0, 80.0, 90.0, 130.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({8, {0.0, 160.0, 90.0, 210.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({10,
              {270.0, 150.0, 360.0, 230.0},
              {{1, 0.0, 0.33, kLeft}, {2, 0.0, 0.67, kLeft}}});
  r.AddBlock({11, {270.0, 240.0, 360.0, 290.0}, {{1, 0.0, 0.5, kLeft}}});
  r.AddBlock({12, {270.0, 320.0, 360.0, 370.0}, {{1, 0.0, 0.5, kLeft}}});

  r.AddConnector({1, 9, 1, 10, 1});
  r.AddConnector({2, 3, 1, 10, 2});
  r.AddConnector({3, 8, 1, 11, 1});
  r.AddConnector({4, 8, 1, 12, 1});  // Shares NetKey(8, 1) with conn 3.

  r.RouteAllParallel(1);
  CHECK(r.route(1).status == Status::kValid);
  CHECK(r.route(1).points.size() >= 6);  // Wrapped around from right side.
  const std::vector<Point> frozen_b3_initial = r.route(2).points;
  const std::vector<Point> frozen_b8_initial = r.route(3).points;

  // Drag B9 left into the source column: Simple Z must eliminate the stale
  // hook (<= 4 points) and ChannelNudger must separate B9 without moving
  // non-adjacent routes B3/B8.
  r.MoveBlock(9, -300.0, 0.0);
  CHECK(r.RerouteAffected({9}) == std::vector<Id>{1});
  CHECK(r.route(2).points == frozen_b3_initial);
  CHECK(r.route(3).points == frozen_b8_initial);

  for (Id cid : {1u, 2u, 3u, 4u}) {
    const Route& rt = r.route(cid);
    CHECK(rt.status == Status::kValid);
    CHECK(rt.points.size() <= 4);  // At most 2 bends (no 4-bend hook).
  }

  // Same-source fan-out (3 and 4) must keep sharing their middle trunk.
  CHECK(std::abs(r.route(3).points[1].x - r.route(4).points[1].x) < 1e-6);

  // Three distinct nets (B9, B3, B8) must be separated >= 4px without crossing.
  std::vector<double> xs{r.route(1).points[1].x, r.route(2).points[1].x,
                         r.route(3).points[1].x};
  std::sort(xs.begin(), xs.end());
  CHECK(xs[1] - xs[0] >= 4.0);
  CHECK(xs[2] - xs[1] >= 4.0);

  for (Id a : {1u, 2u, 3u}) {
    const auto& pa = r.route(a).points;
    for (Id b : {1u, 2u, 3u}) {
      if (a >= b) {
        continue;
      }
      const auto& pb = r.route(b).points;
      for (std::size_t sa = 1; sa < pa.size(); ++sa) {
        for (std::size_t sb = 1; sb < pb.size(); ++sb) {
          CHECK(!SegmentsProperlyCross(pa[sa - 1], pa[sa], pb[sb - 1], pb[sb]));
        }
      }
    }
  }

  // Drag B3 continuously rightward near/across B9->B10's vertical segment:
  // B9->B10 and B8->B11 must remain bit-for-bit stationary while B3->B10
  // keeps >= 4px separation from overlapping vertical segments.
  const std::vector<Point> frozen_b9 = r.route(1).points;
  const std::vector<Point> frozen_b8 = r.route(3).points;
  const double b9_mid_x = frozen_b9[1].x;
  const double b9_min_y = std::min(frozen_b9[1].y, frozen_b9[2].y);
  const double b9_max_y = std::max(frozen_b9[1].y, frozen_b9[2].y);
  for (int step = 0; step < 12; ++step) {
    r.MoveBlock(3, 10.0, 0.0);
    CHECK(r.RerouteAffected({3}) == std::vector<Id>{2});
    CHECK(r.route(1).points == frozen_b9);
    CHECK(r.route(3).points == frozen_b8);
    const Route& b3_rt = r.route(2);
    CHECK(b3_rt.status == Status::kValid);
    for (std::size_t j = 1; j < b3_rt.points.size(); ++j) {
      const Point u = b3_rt.points[j - 1];
      const Point v = b3_rt.points[j];
      if (std::abs(u.x - v.x) <= 1e-6) {
        const double ymin = std::min(u.y, v.y);
        const double ymax = std::max(u.y, v.y);
        if (ymin < b9_max_y - 1e-3 && b9_min_y < ymax - 1e-3) {
          CHECK(std::abs(u.x - b9_mid_x) >= 4.0);
        }
      }
    }
  }
}

void TestNarrowGapAvoidance() {
  Config cfg;
  cfg.buffer = 8.0;
  cfg.fast_paths = false;
  LocalOrthogonalRouter r(cfg);

  // B9 and B8 leave only a 5px narrow gap (< buffer = 8px) right next to B9's
  // output pin, while B3 blocks the upper-right corridor; B9 -> B10 must shrink
  // the nearby buffer dynamically, escape cleanly without body intersection or
  // full-screen outer loop, and route Status::kValid around B8 and B3.
  const Rect b9_rect{0.0, 0.0, 90.0, 40.0};
  const Rect b8_rect{95.0, 0.0, 175.0, 90.0};  // 5px horizontal gap from B9
  const Rect b3_rect{0.0, 45.0, 90.0, 95.0};   // 5px vertical gap below B9
  const Rect b10_rect{240.0, 20.0, 320.0, 80.0};

  r.AddBlock({9, b9_rect, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({8, b8_rect, {}});
  r.AddBlock({3, b3_rect, {}});
  r.AddBlock({10, b10_rect, {{1, 0.0, 0.5, kLeft}}});
  r.AddConnector({1, 9, 1, 10, 1});

  r.RouteAllParallel(1);
  const Route& rt = r.route(1);
  CHECK(rt.status == Status::kValid);
  CHECK(rt.points.size() >= 4);
  CHECK(rt.points[1].x > rt.points[0].x && rt.points[1].x < b8_rect.l);
  for (std::size_t j = 1; j < rt.points.size(); ++j) {
    const Rect seg = Box(rt.points[j - 1], rt.points[j]);
    CHECK(seg.l == seg.r || seg.t == seg.b);
    CHECK(!(seg.r > b8_rect.l && seg.l < b8_rect.r && seg.b > b8_rect.t &&
            seg.t < b8_rect.b));
    CHECK(!(seg.r > b3_rect.l && seg.l < b3_rect.r && seg.b > b3_rect.t &&
            seg.t < b3_rect.b));
  }
}

void TestSolderJointDetection() {
  Config cfg;
  cfg.enable_channel_nudging = true;
  LocalOrthogonalRouter r(cfg);

  // Block 1 (right pin at (80, 70)) fans out to Blocks 2, 3, and 4.
  r.AddBlock({1, {0.0, 40.0, 80.0, 100.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({2, {280.0, -40.0, 360.0, 20.0}, {{2, 0.0, 0.5, kLeft}}});
  r.AddBlock({3, {280.0, 40.0, 360.0, 100.0}, {{2, 0.0, 0.5, kLeft}}});
  r.AddBlock({4, {280.0, 120.0, 360.0, 180.0}, {{2, 0.0, 0.5, kLeft}}});

  // Unrelated crossing net: Block 5 -> Block 6 vertical at x = 120 crosses y
  // = 70.
  r.AddBlock({5, {95.0, -100.0, 145.0, -50.0}, {{3, 0.5, 1.0, kDown}}});
  r.AddBlock({6, {95.0, 200.0, 145.0, 250.0}, {{4, 0.5, 0.0, kUp}}});

  r.AddConnector({1, 1, 1, 2, 2});
  r.AddConnector({2, 1, 1, 3, 2});
  r.AddConnector({3, 1, 1, 4, 2});
  r.AddConnector({4, 5, 3, 6, 4});

  r.RouteAllParallel(1);
  for (Id cid : {1u, 2u, 3u, 4u}) {
    CHECK(r.route(cid).status == Status::kValid);
  }

  // All 3 fan-out branches plus crossing net -> exactly 1 solder joint at
  // (180, 70); the different-net orthogonal crossing at (120, 70) must NOT
  // produce a solder joint.
  const std::vector<Point> joints_all = r.ComputeSolderJoints({1, 2, 3, 4});
  CHECK(joints_all.size() == 1);
  CHECK(std::abs(joints_all[0].x - 180.0) <= 1e-3);
  CHECK(std::abs(joints_all[0].y - 70.0) <= 1e-3);

  // Even without the straight middle wire, shared trunk divergence of 1 & 3
  // still detects the solder joint at (180, 70).
  const std::vector<Point> joints_split = r.ComputeSolderJoints({1, 3});
  CHECK(joints_split.size() == 1);
  CHECK(std::abs(joints_split[0].x - 180.0) <= 1e-3);
  CHECK(std::abs(joints_split[0].y - 70.0) <= 1e-3);

  // Different-net crossing alone produces zero solder joints.
  CHECK(r.ComputeSolderJoints({2, 4}).empty());
}

void TestManualSegmentDragAndPreserve() {
  Config cfg;
  cfg.nudge_distance = 6.0;
  cfg.enable_channel_nudging = true;
  LocalOrthogonalRouter r(cfg);

  // Conn 1: Z-route from (80, 30) to (280, 110), default vertical mid at x=180.
  r.AddBlock({1, {0.0, 0.0, 80.0, 60.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({2, {280.0, 80.0, 360.0, 140.0}, {{2, 0.0, 0.5, kLeft}}});
  r.AddConnector({1, 1, 1, 2, 2});

  // Conn 2: 2-point horizontal wire (80, 230) -> (280, 230).
  r.AddBlock({3, {0.0, 200.0, 80.0, 260.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({4, {280.0, 200.0, 360.0, 260.0}, {{2, 0.0, 0.5, kLeft}}});
  r.AddConnector({2, 3, 1, 4, 2});

  // Conn 3: independent wire whose midpoint can overlap x = 210 to test
  // nudging.
  r.AddBlock({5, {40.0, 70.0, 120.0, 110.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({6, {280.0, 0.0, 360.0, 40.0}, {{2, 0.0, 0.5, kLeft}}});
  r.AddConnector({3, 5, 1, 6, 2});

  r.RouteAllParallel(1);
  CHECK(r.route(1).status == Status::kValid && !r.route(1).user_modified);
  CHECK(r.route(2).status == Status::kValid && r.route(2).points.size() == 2);

  // Drag conn 1's middle vertical segment (seg 1) to x = 210.
  CHECK(r.MoveRouteSegment(1, 1, 210.0));
  CHECK(r.route(1).status == Status::kValid);
  CHECK(r.route(1).user_modified);
  CHECK(r.route(1).method == RouteMethod::kReuse);
  CHECK(std::abs(r.route(1).points[1].x - 210.0) <= 1e-6);
  CHECK(std::abs(r.route(1).points[2].x - 210.0) <= 1e-6);

  // Move Block 1 slightly (even on release settled=true): hand-adjusted middle
  // segment at x = 210 must be preserved ahead of Simple L/Z.
  r.MoveBlock(1, 0.0, 10.0);
  r.RerouteAffected({1}, true);
  CHECK(r.route(1).status == Status::kValid);
  CHECK(r.route(1).user_modified);
  CHECK(std::abs(r.route(1).points[1].x - 210.0) <= 1e-6);
  CHECK(std::abs(r.route(1).points[2].x - 210.0) <= 1e-6);

  // Move Block 5 so conn 3's midpoint lands at x = 210: ChannelNudger must
  // treat conn 1 as a fixed anchor and move conn 3 away, leaving conn 1 at x =
  // 210.
  r.MoveBlock(5, 20.0, 0.0);  // B5 right becomes 140, mid(140, 280) = 210.
  r.RerouteAffected({5}, false);
  CHECK(std::abs(r.route(1).points[1].x - 210.0) <= 1e-6);
  CHECK(r.route(3).status == Status::kValid);
  CHECK(std::abs(r.route(3).points[1].x - 210.0) >= 4.0);

  // Drag 2-point direct conn 2 vertically to y = 175: inserts orthogonal Z/U.
  CHECK(r.MoveRouteSegment(2, 0, 175.0));
  CHECK(r.route(2).status == Status::kValid);
  CHECK(r.route(2).user_modified);
  CHECK(r.route(2).points.size() >= 4);
  bool has_horiz_175 = false;
  for (std::size_t j = 1; j < r.route(2).points.size(); ++j) {
    if (std::abs(r.route(2).points[j - 1].y - 175.0) <= 1e-6 &&
        std::abs(r.route(2).points[j].y - 175.0) <= 1e-6) {
      has_horiz_175 = true;
    }
  }
  CHECK(has_horiz_175);

  // Auto-route conn 2 clears user_modified and restores straight 2-point line.
  r.AutoRouteConnectors({2});
  CHECK(!r.route(2).user_modified);
  CHECK(r.route(2).status == Status::kValid);
  CHECK(r.route(2).points.size() == 2);

  // If an obstacle blocks the locked segment x = 210 and Block 1 moves,
  // fallback to normal routing clears user_modified and avoids the obstacle.
  r.AddBlock({9, {195.0, 20.0, 225.0, 130.0}, {}});
  r.MoveBlock(1, 0.0, -5.0);
  r.RerouteAffected({1}, false);
  CHECK(r.route(1).status == Status::kValid);
  CHECK(!r.route(1).user_modified);
}

void TestAutoRouteSelectedLines() {
  Config cfg;
  cfg.nudge_distance = 6.0;
  cfg.enable_channel_nudging = true;
  LocalOrthogonalRouter r(cfg);

  r.AddBlock({1, {0.0, 0.0, 80.0, 50.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({2, {280.0, 80.0, 360.0, 130.0}, {{2, 0.0, 0.5, kLeft}}});
  r.AddBlock({3, {0.0, 70.0, 80.0, 120.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({4, {280.0, 140.0, 360.0, 190.0}, {{2, 0.0, 0.5, kLeft}}});
  // Obstacle in the middle corridor (x in [150, 210], y in [-10, 200]).
  const Rect obs{150.0, -10.0, 210.0, 200.0};
  r.AddBlock({5, obs, {}});

  r.AddConnector({1, 1, 1, 2, 2});
  r.AddConnector({2, 3, 1, 4, 2});
  r.RouteAllParallel(1);

  // Force both wires through the obstacle via manual segment drag ->
  // DisplayOnly.
  CHECK(r.MoveRouteSegment(1, 1, 180.0));
  CHECK(r.MoveRouteSegment(2, 1, 180.0));
  CHECK(r.route(1).user_modified && r.route(1).status == Status::kDisplayOnly);
  CHECK(r.route(2).user_modified && r.route(2).status == Status::kDisplayOnly);

  // Auto-route selected wires via AsyncLocalRouter to also verify async parity.
  AsyncLocalRouter async_router(std::move(r));
  const std::vector<Id> updated = async_router.AutoRouteConnectors({1, 2});
  CHECK(updated.size() >= 2);
  for (Id cid : {1u, 2u}) {
    const Route& rt = async_router.view().route(cid);
    CHECK(!rt.user_modified);
    CHECK(rt.status == Status::kValid);
    for (std::size_t j = 1; j < rt.points.size(); ++j) {
      const Rect seg = Box(rt.points[j - 1], rt.points[j]);
      CHECK(
          !(seg.r > obs.l && seg.l < obs.r && seg.b > obs.t && seg.t < obs.b));
    }
  }
}

void TestWireCongestionSoftPenalty() {
  Config cfg;
  cfg.buffer = 5.0;
  cfg.penalty = 50.0;
  cfg.wire_overlap_penalty = 25.0;
  auto solver = LazyHananAStarSolver();

  // Symmetric dual narrow-slit corridor layout:
  // src pin at (60, 120), dst pin at (300, 120); center obstacle blocks y=120.
  // Upper narrow slit: b_upper.b + buf = 105, b_center.t - buf = 105 -> track
  // at y = 105 (detour |105 - 120| = 15, total +30).
  // Lower narrow slit: b_center.b + buf = 138, b_lower.t - buf = 138 -> track
  // at y = 138 (detour |138 - 120| = 18, total +36).
  const Block b_src{1, {0.0, 90.0, 60.0, 150.0}, {{1, 1.0, 0.5, kRight}}};
  const Block b_dst{2, {300.0, 90.0, 360.0, 150.0}, {{2, 0.0, 0.5, kLeft}}};
  const Block b_upper{10, {110.0, 40.0, 230.0, 100.0}, {}};
  const Block b_center{11, {110.0, 110.0, 230.0, 133.0}, {}};
  const Block b_lower{12, {110.0, 143.0, 230.0, 200.0}, {}};
  const std::vector<const Block*> obs{&b_src, &b_dst, &b_upper, &b_center,
                                      &b_lower};
  const Conn conn{1, 1, 1, 2, 2};

  auto mean_mid_y = [](const std::vector<Point>& pts) {
    for (std::size_t j = 1; j < pts.size(); ++j) {
      if (std::abs(pts[j - 1].y - pts[j].y) <= 1e-6 &&
          std::min(pts[j - 1].x, pts[j].x) <= 120.0 &&
          std::max(pts[j - 1].x, pts[j].x) >= 220.0) {
        return pts[j].y;
      }
    }
    return 120.0;
  };

  // 1. Baseline (no occupied wires): picks slightly shorter upper corridor.
  const std::vector<Point> base_pts =
      solver->Solve({cfg, conn, obs, false, nullptr, nullptr});
  CHECK(base_pts.size() >= 4);
  CHECK(mean_mid_y(base_pts) < 110.0);

  // 2. Different-source wire occupies upper corridor (y = 105): penalty (25) >
  //    extra detour (6), so solver switches to free lower corridor (y > 135).
  const std::vector<OccupiedSegment> other_net_occ{
      {{90.0, 105.0}, {250.0, 105.0}, 99, 1}};
  const std::vector<Point> detour_pts =
      solver->Solve({cfg, conn, obs, false, nullptr, &other_net_occ});
  CHECK(detour_pts.size() >= 4);
  CHECK(mean_mid_y(detour_pts) > 135.0);

  // 3. Same-source fan-out wire (NetKey {1, 1}) occupies upper corridor: NO
  //    penalty is charged, so solver continues sharing the upper corridor.
  const std::vector<OccupiedSegment> same_net_occ{
      {{90.0, 105.0}, {250.0, 105.0}, 1, 1}};
  const std::vector<Point> shared_pts =
      solver->Solve({cfg, conn, obs, false, nullptr, &same_net_occ});
  CHECK(shared_pts.size() >= 4);
  CHECK(mean_mid_y(shared_pts) < 110.0);
}

void TestUpdateBlockPinsPreservesValidWires() {
  Config cfg;
  cfg.buffer = 6.0;
  LocalOrthogonalRouter r(cfg);
  r.AddBlock({1,
              {0.0, 0.0, 80.0, 80.0},
              {{1, 1.0, 0.3, kRight}, {2, 1.0, 0.7, kRight}}});
  r.AddBlock({2,
              {280.0, 40.0, 360.0, 120.0},
              {{10, 0.0, 0.3, kLeft}, {11, 0.0, 0.7, kLeft}}});
  r.AddConnector({1, 1, 1, 2, 10});
  r.AddConnector({2, 1, 2, 2, 11});
  r.RouteAllParallel(1);

  CHECK(r.MoveRouteSegment(1, 1, 220.0));
  CHECK(r.route(1).user_modified);

  const std::vector<Id> surviving =
      r.UpdateBlockPins(1, {0.0, 0.0, 80.0, 80.0}, {{1, 1.0, 0.4, kRight}});
  CHECK(surviving == std::vector<Id>{1});
  CHECK(!r.all_conns().count(2));
  CHECK(r.all_conns().count(1));
  CHECK(r.route(1).user_modified);

  (void)r.RerouteAffected({1});
  CHECK(r.route(1).status == Status::kValid);
  CHECK(r.route(1).user_modified);
  CHECK(r.route(1).points.size() >= 4);
  CHECK(std::abs(r.route(1).points[1].x - 220.0) <= 1e-6);
}

void TestAsyncIncrementalTopoFifoOrder() {
  Config cfg;
  cfg.buffer = 6.0;
  LocalOrthogonalRouter initial(cfg);
  initial.AddBlock({1, {0.0, 0.0, 80.0, 60.0}, {{1, 1.0, 0.5, kRight}}});
  initial.AddBlock({2, {240.0, 20.0, 320.0, 80.0}, {{2, 0.0, 0.5, kLeft}}});
  initial.AddConnector({1, 1, 1, 2, 2});

  AsyncLocalRouter async_router(std::move(initial));
  async_router.StartAll();
  // Interleave Move -> AddBlock -> AddConnector -> Move -> UpdateBlockPins ->
  // RemoveBlock strictly in order while the worker thread runs.
  async_router.Move({{1, {0.0, 40.0, 80.0, 100.0}}});
  async_router.AddBlock(
      {3, {0.0, 160.0, 80.0, 220.0}, {{1, 1.0, 0.5, kRight}}});
  async_router.AddBlock(
      {4, {240.0, 200.0, 320.0, 260.0}, {{2, 0.0, 0.5, kLeft}}});
  async_router.AddConnector({2, 3, 1, 4, 2});
  async_router.Move({{3, {20.0, 180.0, 100.0, 240.0}}});
  (void)async_router.UpdateBlockPins(
      1, {0.0, 50.0, 80.0, 110.0},
      {{1, 1.0, 0.5, kRight}, {9, 0.0, 0.5, kLeft}});
  async_router.RemoveBlock(2);

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (async_router.PendingCount() > 0) {
    CHECK(std::chrono::steady_clock::now() < deadline);
    if (!async_router.Poll(32)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  async_router.Poll(32);

  const auto& v = async_router.view();
  CHECK(!v.all_blocks().count(2));
  CHECK(!v.all_conns().count(1));
  CHECK(v.all_blocks().count(1) && std::abs(v.block(1).rect.t - 50.0) <= 1e-6);
  CHECK(v.all_blocks().count(3) && std::abs(v.block(3).rect.l - 20.0) <= 1e-6);
  CHECK(v.all_conns().count(2));
  CHECK(v.route(2).status == Status::kValid);
  CHECK(std::abs(v.route(2).points.front().x - 100.0) <= 1e-6);
}

void TestAsyncSelectiveMoveKeepsInternalRouteRigid() {
  Config cfg;
  cfg.buffer = 6.0;
  LocalOrthogonalRouter initial(cfg);
  initial.AddBlock({1, {0.0, 0.0, 80.0, 60.0}, {{11, 1.0, 0.5, kRight}}});
  initial.AddBlock({2,
                    {240.0, 0.0, 320.0, 60.0},
                    {{21, 0.0, 0.5, kLeft}, {22, 1.0, 0.5, kRight}}});
  initial.AddBlock({3, {520.0, 100.0, 600.0, 160.0}, {{31, 0.0, 0.5, kLeft}}});
  initial.AddConnector({1, 1, 11, 2, 21});
  initial.AddConnector({2, 2, 22, 3, 31});
  initial.RouteAllParallel(1);
  const Route internal_before = initial.route(1);
  CHECK(internal_before.status == Status::kValid);
  CHECK(initial.route(2).status == Status::kValid);

  AsyncLocalRouter router(std::move(initial));
  router.Move({{1, {0.0, 50.0, 80.0, 110.0}}, {2, {240.0, 50.0, 320.0, 110.0}}},
              {2});
  Route translated_internal = internal_before;
  for (Point& point : translated_internal.points) {
    point.y += 50.0;
  }
  router.RestoreRoute(1, translated_internal);
  router.Settle();

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (router.NeedsPoll() && std::chrono::steady_clock::now() < deadline) {
    router.Poll(32);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  CHECK(!router.NeedsPoll());
  const Route& internal_after = router.view().route(1);
  CHECK(internal_after.status == Status::kValid);
  CHECK(internal_after.points.size() == translated_internal.points.size());
  for (std::size_t i = 0; i < internal_after.points.size(); ++i) {
    CHECK(internal_after.points[i] == translated_internal.points[i]);
  }
  CHECK(internal_after.calls == internal_before.calls);
  CHECK(router.view().route(2).status == Status::kValid);
}

void TestAsyncViewportPriorityNudge() {
  Config cfg;
  cfg.buffer = 6.0;
  cfg.nudge_distance = 8.0;
  cfg.enable_channel_nudging = true;
  LocalOrthogonalRouter initial(cfg);

  // Two visible parallel stacked routes inside viewport [0, 500]^2 with
  // overlapping vertical spans [45, 145] and [85, 185].
  initial.AddBlock({1, {0.0, 20.0, 80.0, 70.0}, {{1, 1.0, 0.5, kRight}}});
  initial.AddBlock({2, {320.0, 120.0, 400.0, 170.0}, {{2, 0.0, 0.5, kLeft}}});
  initial.AddBlock({3, {0.0, 60.0, 80.0, 110.0}, {{1, 1.0, 0.5, kRight}}});
  initial.AddBlock({4, {320.0, 160.0, 400.0, 210.0}, {{2, 0.0, 0.5, kLeft}}});
  initial.AddConnector({1, 1, 1, 2, 2});
  initial.AddConnector({2, 3, 1, 4, 2});

  // 250 offscreen blocks/wires far away so StartAll() spans multiple batches.
  Id next_bid = 100;
  Id next_cid = 100;
  for (int i = 0; i < 250; ++i) {
    const double y = static_cast<double>(i) * 120.0;
    const Id s = next_bid++;
    const Id d = next_bid++;
    initial.AddBlock(
        {s, {4000.0, y, 4080.0, y + 50.0}, {{1, 1.0, 0.5, kRight}}});
    initial.AddBlock(
        {d, {4300.0, y + 40.0, 4380.0, y + 90.0}, {{2, 0.0, 0.5, kLeft}}});
    initial.AddConnector({next_cid++, s, 1, d, 2});
  }

  AsyncLocalRouter async_router(std::move(initial));
  async_router.Prioritize({-50.0, -50.0, 500.0, 400.0});
  async_router.StartAll();

  bool verified_early_nudge = false;
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (async_router.PendingCount() > 0) {
    CHECK(std::chrono::steady_clock::now() < deadline);
    if (!async_router.Poll(8)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
      continue;
    }
    const auto& v = async_router.view();
    if (v.route(1).status == Status::kValid &&
        v.route(2).status == Status::kValid &&
        async_router.PendingCount() > 0) {
      CHECK(v.route(1).points.size() >= 4);
      CHECK(v.route(2).points.size() >= 4);
      const double gap =
          std::abs(v.route(1).points[1].x - v.route(2).points[1].x);
      CHECK(gap >= 4.0);
      verified_early_nudge = true;
      break;
    }
  }
  CHECK(verified_early_nudge);
}

void TestSharedTrunkSegmentDragNoNeighborPush() {
  Config cfg;
  cfg.buffer = 6.0;
  cfg.nudge_distance = 8.0;
  LocalOrthogonalRouter r(cfg);
  // Same-source fan-out from block 8 pin 200 to blocks 11 and 12 (conns 3 & 4).
  r.AddBlock({8, {0.0, 80.0, 90.0, 130.0}, {{200, 1.0, 0.5, kRight}}});
  r.AddBlock({11, {270.0, 160.0, 360.0, 210.0}, {{100, 0.0, 0.5, kLeft}}});
  r.AddBlock({12, {270.0, 240.0, 360.0, 290.0}, {{100, 0.0, 0.5, kLeft}}});
  r.AddConnector({3, 8, 200, 11, 100});
  r.AddConnector({4, 8, 200, 12, 100});

  // Unrelated nearby wire within nudge_distance of target x=210.
  r.AddBlock({20, {0.0, 0.0, 90.0, 50.0}, {{200, 1.0, 0.5, kRight}}});
  r.AddBlock({21, {334.0, 120.0, 424.0, 170.0}, {{100, 0.0, 0.5, kLeft}}});
  r.AddConnector({99, 20, 200, 21, 100});

  r.RouteAllParallel(1);
  CHECK(r.route(3).status == Status::kValid && r.route(3).points.size() == 4);
  CHECK(r.route(4).status == Status::kValid && r.route(4).points.size() == 4);
  CHECK(std::abs(r.route(3).points[1].x - r.route(4).points[1].x) <= 1e-6);
  CHECK(r.route(99).status == Status::kValid);
  const std::vector<Point> neighbor_before = r.route(99).points;

  // Move conn 3's trunk segment to x = 210 (right next to neighbor conn 99 at
  // x = 212): BOTH conn 3 and conn 4 follow together, solder joint remains,
  // and neighbor conn 99 MUST NOT move!
  std::vector<Id> changed;
  CHECK(r.MoveRouteSegment(3, 1, 210.0, &changed));
  CHECK(changed.size() == 2);
  CHECK(std::abs(r.route(3).points[1].x - 210.0) <= 1e-6);
  CHECK(std::abs(r.route(4).points[1].x - 210.0) <= 1e-6);
  CHECK(r.route(3).user_modified && r.route(4).user_modified);
  CHECK(!r.ComputeSolderJoints({3, 4}).empty());
  CHECK(r.route(99).points == neighbor_before);

  // Verify parity through AsyncLocalRouter::MoveRouteSegment.
  AsyncLocalRouter async_router(std::move(r));
  std::vector<Id> async_changed;
  CHECK(async_router.MoveRouteSegment(3, 1, 215.0, &async_changed));
  CHECK(async_changed.size() == 2);
  CHECK(std::abs(async_router.view().route(3).points[1].x - 215.0) <= 1e-6);
  CHECK(std::abs(async_router.view().route(4).points[1].x - 215.0) <= 1e-6);
  CHECK(async_router.view().route(99).points == neighbor_before);
}

void TestChannelNudgingElasticSpacing() {
  Config bad_cfg;
  bad_cfg.nudge_distance = 12.0;
  bad_cfg.max_nudge_distance = 8.0;
  bool threw = false;
  try {
    LocalOrthogonalRouter bad_router(bad_cfg);
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw);

  const Config cfg;
  CHECK(cfg.nudge_distance == 12.0);
  CHECK(cfg.max_nudge_distance == 36.0);

  auto run_bundle = [&](double b2_left) {
    LocalOrthogonalRouter r(cfg);
    std::vector<Pin> b1_pins;
    std::vector<Pin> b2_pins;
    for (Id i = 0; i < 10; ++i) {
      const double y = static_cast<double>(i + 1) / 11.0;
      b1_pins.push_back({100 + i, 1.0, y, kRight});
      b2_pins.push_back({200 + i, 0.0, y, kLeft});
    }
    r.AddBlock({1, {0.0, 0.0, 80.0, 260.0}, b1_pins});
    r.AddBlock({2, {b2_left, 60.0, b2_left + 80.0, 320.0}, b2_pins});
    for (Id i = 0; i < 10; ++i) {
      r.AddConnector({100 + i, 1, 100 + i, 2, 200 + i});
    }
    r.RouteAllParallel(1);

    std::vector<double> mid_xs;
    mid_xs.reserve(10);
    for (Id i = 0; i < 10; ++i) {
      const Route& rt = r.route(100 + i);
      CHECK(rt.status == Status::kValid);
      CHECK(rt.points.size() == 4);
      mid_xs.push_back(rt.points[1].x);
    }
    for (Id i = 0; i < 10; ++i) {
      const auto& pa = r.route(100 + i).points;
      for (Id j = i + 1; j < 10; ++j) {
        const auto& pb = r.route(100 + j).points;
        for (std::size_t sa = 1; sa < pa.size(); ++sa) {
          for (std::size_t sb = 1; sb < pb.size(); ++sb) {
            CHECK(
                !SegmentsProperlyCross(pa[sa - 1], pa[sa], pb[sb - 1], pb[sb]));
          }
        }
      }
    }
    std::sort(mid_xs.begin(), mid_xs.end());
    std::vector<double> gaps;
    for (std::size_t i = 1; i < mid_xs.size(); ++i) {
      gaps.push_back(mid_xs[i] - mid_xs[i - 1]);
    }
    return gaps;
  };

  // Narrow corridor (80 px gap -> avail ~63.9 < 9*10): compressed cleanly.
  const std::vector<double> narrow_gaps = run_bundle(160.0);
  const double narrow_min =
      *std::min_element(narrow_gaps.begin(), narrow_gaps.end());
  const double narrow_max =
      *std::max_element(narrow_gaps.begin(), narrow_gaps.end());
  CHECK(narrow_min > 4.0);
  CHECK(narrow_max < cfg.nudge_distance);

  // Mid-wide corridor (600 px gap -> avail ~583.9, step ~29.2): elastically
  // expands > nudge_distance and < max_nudge_distance.
  const std::vector<double> mid_gaps = run_bundle(680.0);
  const double mid_min = *std::min_element(mid_gaps.begin(), mid_gaps.end());
  const double mid_max = *std::max_element(mid_gaps.begin(), mid_gaps.end());
  CHECK(mid_min > cfg.nudge_distance + 1.0);
  CHECK(mid_max < cfg.max_nudge_distance);
  CHECK(mid_min > narrow_max);

  // Extra-wide corridor (800 px gap -> avail ~783.9): elastically expands
  // strictly to max_nudge_distance (36 px) with 0 overlaps and 0 crossings.
  const std::vector<double> wide_gaps = run_bundle(880.0);
  const double wide_min = *std::min_element(wide_gaps.begin(), wide_gaps.end());
  const double wide_max = *std::max_element(wide_gaps.begin(), wide_gaps.end());
  CHECK(std::abs(wide_min - cfg.max_nudge_distance) <= 1e-3);
  CHECK(std::abs(wide_max - cfg.max_nudge_distance) <= 1e-3);
  CHECK(wide_min > mid_max);
}

class FixedMultiSegSolver final : public LocalRouteSolver {
 public:
  const char* name() const override { return "FixedMultiSegSolver"; }
  std::vector<Point> Solve(const Request& r) const override {
    if (r.conn.id == 1) {
      return {{40.0, 20.0},  {108.0, 20.0},  {108.0, 60.0},
              {120.0, 60.0}, {120.0, 120.0}, {200.0, 120.0}};
    }
    return inner_->Solve(r);
  }

 private:
  std::shared_ptr<const LocalRouteSolver> inner_ = LazyHananAStarSolver();
};

void TestRouteStateMachineAndNudgeShrink() {
  // 1. DisplayOnly + kReuse followed by AutoRouteConnectors & RemoveConnector.
  {
    Config cfg;
    cfg.buffer = 6.0;
    LocalOrthogonalRouter r(cfg);
    r.AddBlock({1, {0.0, 20.0, 60.0, 60.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {300.0, 20.0, 360.0, 60.0}, {{2, 0.0, 0.5, kLeft}}});
    r.AddBlock({3, {160.0, 10.0, 200.0, 70.0}, {}});
    r.AddConnector({1, 1, 1, 2, 2});
    r.RouteAllParallel(1);
    CHECK(r.route(1).status == Status::kValid);
    CHECK(r.route(1).points.size() >= 6);

    CHECK(r.MoveRouteSegment(1, 2, 40.0));
    CHECK(r.route(1).status == Status::kDisplayOnly);
    CHECK(r.route(1).method == RouteMethod::kReuse);

    const std::vector<Id> auto_changed = r.AutoRouteConnectors({1});
    CHECK(!auto_changed.empty());
    CHECK(r.route(1).status == Status::kValid);

    CHECK(r.MoveRouteSegment(1, 2, 40.0));
    CHECK(r.route(1).status == Status::kDisplayOnly);
    r.RemoveConnector(1);
    CHECK(r.all_conns().empty());
  }

  // 2. MarkConnector -> RouteConnector / RerouteAffected.
  {
    Config cfg;
    cfg.buffer = 6.0;
    LocalOrthogonalRouter r(cfg);
    r.AddBlock({1, {0.0, 0.0, 60.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {200.0, 40.0, 260.0, 80.0}, {{2, 0.0, 0.5, kLeft}}});
    r.AddConnector({1, 1, 1, 2, 2});
    r.RouteAllParallel(1);
    CHECK(r.route(1).status == Status::kValid);

    r.MarkConnector(1);
    CHECK(r.route(1).status == Status::kPending);
    r.RouteConnector(1);
    CHECK(r.route(1).status == Status::kValid);

    r.MarkConnector(1);
    (void)r.RerouteAffected({});
    CHECK(r.route(1).status == Status::kValid);
  }

  // 3. Segment count shrink via ChannelNudger removes stale middle segment.
  {
    Config cfg;
    cfg.buffer = 4.0;
    cfg.nudge_distance = 12.0;
    cfg.fast_paths = false;
    cfg.enable_channel_nudging = false;
    LocalOrthogonalRouter r(cfg, std::make_shared<FixedMultiSegSolver>());
    r.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {200.0, 100.0, 240.0, 140.0}, {{2, 0.0, 0.5, kLeft}}});
    r.AddBlock({3, {0.0, -60.0, 40.0, -20.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({4, {200.0, 160.0, 240.0, 200.0}, {{2, 0.0, 0.5, kLeft}}});
    r.AddConnector({1, 1, 1, 2, 2});
    r.AddConnector({2, 3, 1, 4, 2});

    r.RouteConnector(1);
    CHECK(r.route(1).status == Status::kValid);
    CHECK(r.route(1).points.size() == 6);

    Route anchor;
    anchor.status = Status::kValid;
    anchor.method = RouteMethod::kReuse;
    anchor.user_modified = true;
    anchor.points = {
        {40.0, -40.0}, {120.0, -40.0}, {120.0, 180.0}, {200.0, 180.0}};
    r.RestoreRoute(2, std::move(anchor));

    r.set_enable_channel_nudging(true);
    r.RouteConnector(1);
    CHECK(r.route(1).status == Status::kValid);
    CHECK(r.route(1).points.size() == 4);
    CHECK(std::abs(r.route(1).points[1].x - 109.0) <= 1e-6);

    r.AddBlock({99, {122.0, 80.0, 140.0, 100.0}, {}});
    CHECK(r.route(1).status == Status::kValid);

    r.RemoveConnector(1);
    CHECK(!r.all_conns().count(1));
  }
}

void TestAsyncRestorePendingRouteConverges() {
  Config cfg;
  cfg.buffer = 6.0;
  LocalOrthogonalRouter initial(cfg);
  initial.AddBlock({1, {0.0, 0.0, 80.0, 60.0}, {{1, 1.0, 0.5, kRight}}});
  initial.AddBlock({2, {240.0, 40.0, 320.0, 100.0}, {{2, 0.0, 0.5, kLeft}}});

  AsyncLocalRouter ar(std::move(initial));
  ar.AddConnector({1, 1, 1, 2, 2});
  CHECK(ar.PendingCount() == 1);
  const Route pending_snap = ar.view().route(1);
  CHECK(pending_snap.status == Status::kPending);

  const std::vector<Id> changed = ar.AutoRouteConnectors({1});
  CHECK(changed.size() == 1);
  CHECK(ar.view().route(1).status == Status::kValid);
  CHECK(ar.PendingCount() == 0);

  ar.RestoreRoute(1, pending_snap);
  CHECK(ar.view().route(1).status == Status::kPending);
  CHECK(ar.PendingCount() > 0);

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while (ar.PendingCount() > 0) {
    CHECK(std::chrono::steady_clock::now() < deadline);
    if (!ar.Poll(64)) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
  }
  ar.Poll(64);
  CHECK(ar.view().route(1).status == Status::kValid);
  CHECK(ar.view().route(1).points.size() >= 4);
}

void TestAsyncLargeBatchZeroDisturbance() {
  const Topology top = GenerateTopology(1000);
  Config cfg;
  cfg.enable_channel_nudging = true;
  LocalOrthogonalRouter initial(cfg);
  for (const auto& b : top.blocks) {
    initial.AddBlock(b);
  }
  for (const auto& c : top.conns) {
    initial.AddConnector(c);
  }

  // Remote hub block with 257 connectors (> 256) placed far away from the
  // 1000-block topology.
  const Id hub_id = 20000;
  std::vector<Pin> hub_pins;
  hub_pins.reserve(257);
  for (Id p = 1; p <= 257; ++p) {
    hub_pins.push_back({p, 1.0, static_cast<double>(p) / 258.0, kRight});
  }
  initial.AddBlock({hub_id, {30000.0, 0.0, 30100.0, 2600.0}, hub_pins});
  for (Id i = 0; i < 257; ++i) {
    const Id leaf_id = 20001 + i;
    const double y = static_cast<double>(i) * 20.0;
    initial.AddBlock(
        {leaf_id, {30300.0, y, 30380.0, y + 12.0}, {{1, 0.0, 0.5, kLeft}}});
    initial.AddConnector({50000 + i, hub_id, i + 1, leaf_id, 1});
  }

  AsyncLocalRouter ar(std::move(initial));
  ar.StartAll();
  auto drain = [&]() {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (ar.PendingCount() > 0) {
      CHECK(std::chrono::steady_clock::now() < deadline);
      if (!ar.Poll(256)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
    ar.Poll(256);
  };
  drain();

  std::vector<std::vector<Point>> saved_points;
  saved_points.reserve(top.conns.size());
  for (const auto& c : top.conns) {
    saved_points.push_back(ar.view().route(c.id).points);
  }

  // Move the 257-connector hub; must stay in incremental full_graph = false
  // mode and leave all 2,000 original topology routes completely untouched.
  ar.Move({{hub_id, {30000.0, 20.0, 30100.0, 2620.0}}});
  drain();

  for (std::size_t i = 0; i < top.conns.size(); ++i) {
    CHECK(ar.view().route(top.conns[i].id).points == saved_points[i]);
  }
}

void TestAsyncNudgeSyncBackAndPriorityRace() {
  auto drain = [](AsyncLocalRouter* ar) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (ar->PendingCount() > 0) {
      CHECK(std::chrono::steady_clock::now() < deadline);
      if (!ar->Poll(64)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
    }
    ar->Poll(64);
  };

  // Part A: after async nudging & deleting wire 2, translating wire 1 keeps
  // its nudged track instead of snapping back to the raw midline (x = 200).
  {
    Config cfg;
    cfg.buffer = 6.0;
    cfg.nudge_distance = 12.0;
    cfg.enable_channel_nudging = true;
    LocalOrthogonalRouter initial(cfg);
    initial.AddBlock({1, {0.0, 0.0, 80.0, 50.0}, {{1, 1.0, 0.5, kRight}}});
    initial.AddBlock({2, {320.0, 100.0, 400.0, 150.0}, {{2, 0.0, 0.5, kLeft}}});
    initial.AddBlock({3, {0.0, 70.0, 80.0, 120.0}, {{1, 1.0, 0.5, kRight}}});
    initial.AddBlock({4, {320.0, 170.0, 400.0, 220.0}, {{2, 0.0, 0.5, kLeft}}});
    initial.AddConnector({1, 1, 1, 2, 2});
    initial.AddConnector({2, 3, 1, 4, 2});

    AsyncLocalRouter ar(std::move(initial));
    ar.StartAll();
    drain(&ar);

    CHECK(ar.view().route(1).status == Status::kValid);
    CHECK(ar.view().route(2).status == Status::kValid);
    CHECK(ar.view().route(1).points.size() == 4);
    const double nudged_x1 = ar.view().route(1).points[1].x;
    CHECK(std::abs(nudged_x1 - 200.0) > 1.0);

    ar.RemoveConnector(2);
    ar.Move({{1, {0.0, 10.0, 80.0, 60.0}}, {2, {320.0, 110.0, 400.0, 160.0}}});
    drain(&ar);

    CHECK(ar.view().route(1).status == Status::kValid);
    CHECK(ar.view().route(1).points.size() == 4);
    CHECK(std::abs(ar.view().route(1).points[1].x - nudged_x1) <= 1e-6);
  }

  // Part B: priority_wave_finished sync-back followed immediately by Move,
  // RemoveConnector, AddConnector (same ID & new ID) must never clobber new
  // edits with stale nudged routes.
  {
    Config cfg;
    cfg.buffer = 6.0;
    cfg.nudge_distance = 12.0;
    cfg.enable_channel_nudging = true;
    LocalOrthogonalRouter initial(cfg);
    initial.AddBlock({1, {0.0, 0.0, 80.0, 50.0}, {{1, 1.0, 0.5, kRight}}});
    initial.AddBlock({2, {320.0, 100.0, 400.0, 150.0}, {{2, 0.0, 0.5, kLeft}}});
    initial.AddBlock({3, {0.0, 70.0, 80.0, 120.0}, {{1, 1.0, 0.5, kRight}}});
    initial.AddBlock({4, {320.0, 170.0, 400.0, 220.0}, {{2, 0.0, 0.5, kLeft}}});
    initial.AddConnector({1, 1, 1, 2, 2});
    initial.AddConnector({2, 3, 1, 4, 2});

    Id next_bid = 100;
    Id next_cid = 100;
    for (int i = 0; i < 300; ++i) {
      const double y = static_cast<double>(i) * 120.0;
      const Id s = next_bid++;
      const Id d = next_bid++;
      initial.AddBlock(
          {s, {5000.0, y, 5080.0, y + 50.0}, {{1, 1.0, 0.5, kRight}}});
      initial.AddBlock(
          {d, {5300.0, y + 40.0, 5380.0, y + 90.0}, {{2, 0.0, 0.5, kLeft}}});
      initial.AddConnector({next_cid++, s, 1, d, 2});
    }

    AsyncLocalRouter ar(std::move(initial));
    ar.Prioritize({-50.0, -50.0, 450.0, 350.0});
    ar.StartAll();

    bool triggered_pri_nudge = false;
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (ar.PendingCount() > 0) {
      CHECK(std::chrono::steady_clock::now() < deadline);
      if (!ar.Poll(2)) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        continue;
      }
      const auto& v = ar.view();
      if (v.route(1).status == Status::kValid &&
          v.route(2).status == Status::kValid && ar.PendingCount() > 0) {
        const double gap =
            std::abs(v.route(1).points[1].x - v.route(2).points[1].x);
        CHECK(gap >= 4.0);
        triggered_pri_nudge = true;
        break;
      }
    }
    CHECK(triggered_pri_nudge);

    ar.Move({{1, {0.0, 15.0, 80.0, 65.0}}});
    ar.RemoveConnector(2);
    ar.AddBlock({5, {320.0, 260.0, 400.0, 310.0}, {{2, 0.0, 0.5, kLeft}}});
    ar.AddConnector({2, 3, 1, 5, 2});
    ar.AddConnector({9999, 1, 1, 5, 2});
    drain(&ar);

    const auto& v = ar.view();
    CHECK(v.route(1).status == Status::kValid);
    CHECK(std::abs(v.route(1).points.front().y - 40.0) <= 1e-6);
    CHECK(v.route(2).status == Status::kValid);
    CHECK(std::abs(v.route(2).points.back().y - 285.0) <= 1e-6);
    CHECK(v.route(9999).status == Status::kValid);
    CHECK(std::abs(v.route(9999).points.front().y - 40.0) <= 1e-6);
    CHECK(std::abs(v.route(9999).points.back().y - 285.0) <= 1e-6);
  }
}

void TestSameBlockSelfLoopWithBuffer() {
  Config cfg;
  cfg.buffer = 8.0;
  LocalOrthogonalRouter r(cfg);
  const Rect blk{0.0, 0.0, 100.0, 60.0};
  r.AddBlock({1,
              blk,
              {{1, 1.0, 0.5, kRight},
               {2, 0.0, 0.5, kLeft},
               {3, 1.0, 0.25, kRight},
               {4, 1.0, 0.75, kRight}}});
  r.AddConnector({1, 1, 1, 1, 2});
  r.AddConnector({2, 1, 3, 1, 4});
  r.RouteAllParallel(1);

  for (Id cid : {Id{1}, Id{2}}) {
    const Route& rt = r.route(cid);
    CHECK(rt.status == Status::kValid);
    CHECK(rt.points.size() >= 4);
    for (std::size_t i = 1; i < rt.points.size(); ++i) {
      const Point& u = rt.points[i - 1];
      const Point& v = rt.points[i];
      CHECK(u.x == v.x || u.y == v.y);
      CHECK(!(u == v));
      const Rect s = Box(u, v);
      CHECK(!(s.r > blk.l && s.l < blk.r && s.b > blk.t && s.t < blk.b));
    }
  }
  CHECK(r.route(1).points[1].x > blk.r);
  CHECK(r.route(1).points[r.route(1).points.size() - 2].x < blk.l);
}

void TestExportRegionToSvgUtf8Path() {
  LocalOrthogonalRouter r;
  r.AddBlock({1, {0.0, 0.0, 80.0, 60.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({2, {200.0, 0.0, 280.0, 60.0}, {{2, 0.0, 0.5, kLeft}}});
  r.AddConnector({1, 1, 1, 2, 2});
  r.RouteAllParallel(1);

  const std::filesystem::path target =
      std::filesystem::current_path() /
      std::filesystem::u8path(
          "localroute_\xE6\xB5\x8B\xE8\xAF\x95_\xF0\x9F\x94\x8C.svg");
  std::filesystem::remove(target);
  r.ExportRegionToSvg(target.u8string(), {-20.0, -20.0, 300.0, 100.0});
  CHECK(std::filesystem::exists(target));
  {
    std::ifstream ifs(target);
    CHECK(ifs.is_open());
    const std::string content((std::istreambuf_iterator<char>(ifs)),
                              std::istreambuf_iterator<char>());
    CHECK(content.find("<svg") != std::string::npos);
    CHECK(content.find("</svg>") != std::string::npos);
  }
  std::filesystem::remove(target);
}

void TestRestoreRouteEndpointValidation() {
  // 1. Sync router downgrades misaligned or short kValid routes to kPending.
  {
    LocalOrthogonalRouter r;
    AddPair(&r);
    r.RouteAllParallel(1);
    CHECK(r.route(1).status == Status::kValid);
    const Route saved = r.route(1);

    r.MoveBlock(1, 0.0, 20.0);
    r.RestoreRoute(1, saved);
    CHECK(r.route(1).status == Status::kPending);

    const std::vector<Id> rerouted = r.RerouteAffected({});
    CHECK(rerouted == std::vector<Id>{1});
    CHECK(r.route(1).status == Status::kValid);
    CHECK(std::abs(r.route(1).points.front().y - 40.0) <= 1e-6);

    Route short_valid = saved;
    short_valid.points = {{40.0, 40.0}};
    r.RestoreRoute(1, std::move(short_valid));
    CHECK(r.route(1).status == Status::kPending);
  }

  // 2. Async router re-queues downgraded kValid snapshots and converges.
  {
    LocalOrthogonalRouter initial;
    AddPair(&initial);
    initial.RouteAllParallel(1);
    const Route saved = initial.route(1);

    AsyncLocalRouter ar(std::move(initial));
    ar.Move({{1, {0.0, 20.0, 40.0, 60.0}}});
    auto drain = [&]() {
      const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (ar.PendingCount() > 0) {
        CHECK(std::chrono::steady_clock::now() < deadline);
        if (!ar.Poll(32)) {
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }
      ar.Poll(32);
    };
    drain();
    CHECK(ar.view().route(1).status == Status::kValid);

    ar.RestoreRoute(1, saved);
    CHECK(ar.view().route(1).status == Status::kPending);
    CHECK(ar.PendingCount() > 0);
    drain();
    CHECK(ar.view().route(1).status == Status::kValid);
    CHECK(std::abs(ar.view().route(1).points.front().y - 40.0) <= 1e-6);
  }
}

void TestSpatialGridCrossRegionDuplicateCheck() {
  SpatialGridIndex g(100.0);
  const Rect small_rect{0.0, 0.0, 50.0, 50.0};
  const Rect large_rect{0.0, 0.0, 4000.0, 4000.0};

  auto expect_dup = [&](auto fn) {
    bool threw = false;
    try {
      fn();
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    CHECK(threw);
  };

  // boxes_ -> boxes_ and boxes_ -> overflow_
  g.Insert(1, small_rect, false);
  expect_dup([&] { g.Insert(1, small_rect, false); });
  expect_dup([&] { g.Insert(1, large_rect, true); });

  // overflow_ -> overflow_ and overflow_ -> boxes_
  g.Insert(2, large_rect, true);
  expect_dup([&] { g.Insert(2, large_rect, true); });
  expect_dup([&] { g.Insert(2, small_rect, false); });

  g.Remove(1);
  g.Remove(2);
  g.Insert(1, large_rect, true);
  g.Insert(2, small_rect, false);
  CHECK(g.Query({10.0, 10.0, 20.0, 20.0}) == std::vector<Id>({1, 2}));
}

void TestNarrowGapThirdPartyMonotonic() {
  for (double g : {4.0, 7.9, 8.0, 10.0, 15.9, 16.0}) {
    Config cfg;
    cfg.buffer = 8.0;
    cfg.fast_paths = false;
    LocalOrthogonalRouter r(cfg);

    const Rect src_rect{0.0, 0.0, 90.0, 40.0};
    const Rect obs_front{90.0 + g, 0.0, 170.0 + g, 90.0};
    const Rect obs_below{0.0, 45.0, 90.0, 95.0};
    const Rect dst_rect{240.0, 20.0, 320.0, 80.0};

    r.AddBlock({1, src_rect, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({2, obs_front, {}});
    r.AddBlock({3, obs_below, {}});
    r.AddBlock({4, dst_rect, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({1, 1, 1, 4, 1});

    r.RouteAllParallel(1);
    const Route& rt = r.route(1);
    CHECK(rt.status == Status::kValid);
    CHECK(rt.points.size() >= 4);
    CHECK((rt.points.front() == Point{90.0, 20.0}));
    CHECK((rt.points.back() == Point{240.0, 50.0}));
    CHECK(rt.points[1].y == rt.points[0].y);
    CHECK(rt.points[1].x > rt.points[0].x);
    CHECK(rt.points[1].x < obs_front.l);
    CHECK(rt.points[rt.points.size() - 2].y == rt.points.back().y);
    CHECK(rt.points[rt.points.size() - 2].x < rt.points.back().x);
    for (std::size_t j = 1; j < rt.points.size(); ++j) {
      const Point u = rt.points[j - 1];
      const Point v = rt.points[j];
      CHECK(u.x == v.x || u.y == v.y);
      CHECK(!(u == v));
      const Rect seg = Box(u, v);
      CHECK(!(seg.r > obs_front.l && seg.l < obs_front.r &&
              seg.b > obs_front.t && seg.t < obs_front.b));
      CHECK(!(seg.r > obs_below.l && seg.l < obs_below.r &&
              seg.b > obs_below.t && seg.t < obs_below.b));
    }
  }
}

void TestManualLPatchNoFoldBack() {
  Config cfg;
  cfg.fast_paths = true;
  LocalOrthogonalRouter r(cfg);
  r.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({2, {140.0, 100.0, 180.0, 140.0}, {{1, 0.5, 0.0, kUp}}});
  r.AddConnector({1, 1, 1, 2, 1});
  r.RouteAllParallel(1);

  Route manual;
  manual.status = Status::kValid;
  manual.method = RouteMethod::kReuse;
  manual.user_modified = true;
  manual.points = {{40.0, 20.0}, {160.0, 20.0}, {160.0, 100.0}};
  r.RestoreRoute(1, std::move(manual));

  r.MoveBlock(1, 0.0, 20.0);
  const std::vector<Id> changed = r.RerouteAffected({1});
  CHECK(changed == std::vector<Id>{1});
  const Route& rt = r.route(1);
  CHECK(rt.status == Status::kValid);
  CHECK(rt.user_modified);
  CHECK(rt.method == RouteMethod::kReuse);
  CHECK(rt.points.size() >= 3);
  CHECK((rt.points.front() == Point{40.0, 40.0}));
  CHECK((rt.points.back() == Point{160.0, 100.0}));
  for (std::size_t j = 1; j < rt.points.size(); ++j) {
    const Point u = rt.points[j - 1];
    const Point v = rt.points[j];
    CHECK(u.x == v.x || u.y == v.y);
    CHECK(!(u == v));
    if (j >= 2) {
      const Point p0 = rt.points[j - 2];
      const bool prev_h = (p0.y == u.y);
      const bool cur_h = (u.y == v.y);
      CHECK(prev_h != cur_h);
    }
  }
}

void CheckRouteStrictOrthoAndNoFoldBack(const Route& rt) {
  CHECK(rt.points.size() >= 2);
  for (std::size_t j = 1; j < rt.points.size(); ++j) {
    const Point u = rt.points[j - 1];
    const Point v = rt.points[j];
    CHECK(u.x == v.x || u.y == v.y);
    CHECK(!(u == v));
    if (j >= 2) {
      const Point p0 = rt.points[j - 2];
      const bool prev_h = (p0.y == u.y);
      const bool cur_h = (u.y == v.y);
      CHECK(prev_h != cur_h);
    }
  }
}

void TestMoveSegmentRejectsPending() {
  // Sync rejection + > 5e7 guard.
  {
    LocalOrthogonalRouter r;
    r.AddBlock(MakeBlock(1, {0.0, 0.0, 40.0, 40.0}));
    r.AddBlock(MakeBlock(2, {200.0, 0.0, 240.0, 40.0}));
    r.AddBlock(MakeBlock(3, {200.0, 80.0, 240.0, 120.0}));
    r.AddConnector({1, 1, 1, 2, 2});
    r.AddConnector({2, 1, 1, 3, 2});
    r.RouteAllParallel(1);

    const Route r1_before = r.route(1);
    const Route r2_before = r.route(2);
    CHECK(r1_before.status == Status::kValid);
    CHECK(r2_before.status == Status::kValid);

    r.MoveBlocksBatch({{2, {200.0, 40.0, 240.0, 80.0}}});
    CHECK(r.route(1).status == Status::kPending);

    std::vector<Id> changed{999};
    CHECK(!r.MoveRouteSegment(1, 0, 30.0, &changed));
    CHECK(r.route(1).status == Status::kPending);
    CHECK(r.route(1).points == r1_before.points);
    CHECK(!r.route(1).user_modified);

    CHECK(!r.MoveRouteSegment(2, 1, 1e8));
    CHECK(r.route(2).points == r2_before.points);
    CHECK(!r.route(2).user_modified);
  }

  // Async rejection on kPending.
  {
    using namespace std::chrono_literals;
    LocalOrthogonalRouter init;
    init.AddBlock(MakeBlock(1, {0.0, 0.0, 40.0, 40.0}));
    init.AddBlock(MakeBlock(2, {200.0, 0.0, 240.0, 40.0}));
    init.AddConnector({1, 1, 1, 2, 2});
    init.RouteAllParallel(1);

    AsyncLocalRouter ar(std::move(init));
    const Route before = ar.view().route(1);
    ar.Move({{2, {200.0, 40.0, 240.0, 80.0}}});
    CHECK(ar.view().route(1).status == Status::kPending);
    CHECK(!ar.MoveRouteSegment(1, 0, 30.0));
    CHECK(ar.view().route(1).status == Status::kPending);
    CHECK(ar.view().route(1).points == before.points);
    CHECK(!ar.view().route(1).user_modified);

    const auto limit = std::chrono::steady_clock::now() + 5s;
    while (ar.NeedsPoll() && std::chrono::steady_clock::now() < limit) {
      ar.Poll();
      std::this_thread::sleep_for(1ms);
    }
    CHECK(!ar.NeedsPoll());
  }
}

void TestManualDragEdgeCases() {
  // (a) Unequal-length shared-trunk end-segment drag clamps split within
  //     common overlap so sibling does not fold back past its own bend.
  {
    LocalOrthogonalRouter r;
    r.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {240.0, 100.0, 280.0, 140.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddBlock({3, {140.0, 160.0, 180.0, 200.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({1, 1, 1, 2, 1});
    r.AddConnector({2, 1, 1, 3, 1});
    r.RouteAllParallel(1);

    Route rt1;
    rt1.status = Status::kValid;
    rt1.method = RouteMethod::kReuse;
    rt1.points = {{40.0, 20.0}, {200.0, 20.0}, {200.0, 120.0}, {240.0, 120.0}};
    r.RestoreRoute(1, rt1);

    Route rt2;
    rt2.status = Status::kValid;
    rt2.method = RouteMethod::kReuse;
    rt2.points = {{40.0, 20.0}, {100.0, 20.0}, {100.0, 180.0}, {140.0, 180.0}};
    r.RestoreRoute(2, rt2);

    std::vector<Id> changed;
    CHECK(r.MoveRouteSegment(1, 0, 60.0, &changed));
    CHECK(changed.size() == 2);
    CHECK(r.route(1).status == Status::kValid);
    CHECK(r.route(2).status == Status::kValid);
    CheckRouteStrictOrthoAndNoFoldBack(r.route(1));
    CheckRouteStrictOrthoAndNoFoldBack(r.route(2));
    CHECK((r.route(2).points.front() == Point{40.0, 20.0}));
    CHECK((r.route(2).points.back() == Point{140.0, 180.0}));
  }

  // (b) 2-pt straight wire dragged toward forbidden exit side uses stub branch
  //     and exits strictly along allowed directions without crossing blocks.
  {
    LocalOrthogonalRouter r;
    r.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 0.5, 1.0, kDown | kLeft}}});
    r.AddBlock({2, {0.0, 140.0, 40.0, 180.0}, {{1, 0.5, 0.0, kUp | kLeft}}});
    r.AddConnector({1, 1, 1, 2, 1});
    r.RouteAllParallel(1);
    CHECK(r.route(1).points.size() == 2);

    CHECK(r.MoveRouteSegment(1, 0, 80.0));
    const Route& rt = r.route(1);
    CHECK(rt.status == Status::kValid);
    CHECK(rt.user_modified);
    CHECK(rt.points.size() >= 4);
    CHECK((rt.points.front() == Point{20.0, 40.0}));
    CHECK((rt.points.back() == Point{20.0, 140.0}));
    CHECK(rt.points[1].x == 20.0 && rt.points[1].y > 40.0);
    CHECK(rt.points[rt.points.size() - 2].x == 20.0 &&
          rt.points[rt.points.size() - 2].y < 140.0);
    CheckRouteStrictOrthoAndNoFoldBack(rt);
  }

  // (c) Fractional rigid translation reuse for 2-pt, 3-pt, and >=4-pt routes.
  {
    LocalOrthogonalRouter r;
    // Pair A: 2-pt manual route
    r.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {200.0, 0.0, 240.0, 40.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({1, 1, 1, 2, 1});
    // Pair B: 3-pt manual route
    r.AddBlock({3, {0.0, 200.0, 40.0, 240.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({4, {140.0, 300.0, 180.0, 340.0}, {{1, 0.5, 0.0, kUp}}});
    r.AddConnector({2, 3, 1, 4, 1});
    // Pair C: 4-pt manual route
    r.AddBlock({5, {0.0, 500.0, 40.0, 540.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({6, {200.0, 580.0, 240.0, 620.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({3, 5, 1, 6, 1});
    r.RouteAllParallel(1);

    Route m2;
    m2.status = Status::kValid;
    m2.points = {{40.0, 20.0}, {200.0, 20.0}};
    m2.method = RouteMethod::kReuse;
    m2.user_modified = true;
    r.RestoreRoute(1, m2);

    Route m3;
    m3.status = Status::kValid;
    m3.points = {{40.0, 220.0}, {160.0, 220.0}, {160.0, 300.0}};
    m3.method = RouteMethod::kReuse;
    m3.user_modified = true;
    r.RestoreRoute(2, m3);

    Route m4;
    m4.status = Status::kValid;
    m4.points = {{40.0, 520.0}, {137.0, 520.0}, {137.0, 600.0}, {200.0, 600.0}};
    m4.method = RouteMethod::kReuse;
    m4.user_modified = true;
    r.RestoreRoute(3, m4);

    const double dx = 0.1 + 0.2;
    const double dy = 0.1 + 0.6;
    const double eps = 1e-8;
    r.MoveBlocksBatch({
        {1, {dx, dy, 40.0 + dx, 40.0 + dy}},
        {2, {200.0 + dx, dy, 240.0 + dx, 40.0 + dy}},
        {3, {dx, 200.0 + dy, 40.0 + dx, 240.0 + dy}},
        {4,
         {140.0 + dx + eps, 300.0 + dy - eps, 180.0 + dx + eps,
          340.0 + dy - eps}},
        {5, {dx, 500.0 + dy, 40.0 + dx, 540.0 + dy}},
        {6,
         {200.0 + dx + eps, 580.0 + dy - eps, 240.0 + dx + eps,
          620.0 + dy - eps}},
    });
    r.RerouteAffected({1, 2, 3, 4, 5, 6});

    for (Id cid : {1u, 2u, 3u}) {
      const Route& rt = r.route(cid);
      CHECK(rt.status == Status::kValid);
      CHECK(rt.user_modified);
      CHECK(rt.method == RouteMethod::kReuse);
      CheckRouteStrictOrthoAndNoFoldBack(rt);
    }
    CHECK((r.route(1).points.front() == Point{40.0 + dx, 20.0 + dy}));
    CHECK((r.route(1).points.back() == Point{200.0 + dx, 20.0 + dy}));
    CHECK((r.route(2).points.front() == Point{40.0 + dx, 220.0 + dy}));
    CHECK((r.route(2).points.back() ==
           Point{160.0 + dx + eps, 300.0 + dy - eps}));
    CHECK(r.route(2).points.size() == 3);
    CHECK((r.route(3).points.front() == Point{40.0 + dx, 520.0 + dy}));
    CHECK((r.route(3).points.back() ==
           Point{200.0 + dx + eps, 600.0 + dy - eps}));
    CHECK(r.route(3).points.size() == 4);
    CHECK(std::abs(r.route(3).points[1].x - (137.0 + dx)) <= 1e-6);
    CHECK(std::abs(r.route(3).points[2].x - (137.0 + dx)) <= 1e-6);
  }
}

class DiagonalBadSolver final : public LocalRouteSolver {
 public:
  const char* name() const override { return "diagonal-bad"; }
  std::vector<Point> Solve(const Request&) const override {
    return {{40.0, 20.0}, {80.0, 30.0}, {160.0, 10.0}, {200.0, 20.0}};
  }
};

void TestGeometryDefenseCases() {
  // (a) Near-aligned horizontal (dy=5e-4) and vertical (dx=5e-4) close flush
  //     fallback must remain strictly orthogonal.
  {
    LocalOrthogonalRouter r;
    r.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {42.0, 0.0005, 82.0, 40.0005}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({1, 1, 1, 2, 1});

    r.AddBlock({3, {200.0, 0.0, 240.0, 40.0}, {{1, 0.5, 1.0, kDown}}});
    r.AddBlock({4, {200.0005, 42.0, 240.0005, 82.0}, {{1, 0.5, 0.0, kUp}}});
    r.AddConnector({2, 3, 1, 4, 1});

    r.RouteAllParallel(1);
    for (Id cid : {1u, 2u}) {
      const Route& rt = r.route(cid);
      CHECK(rt.status == Status::kDisplayOnly);
      CheckRouteStrictOrthoAndNoFoldBack(rt);
    }
  }

  // (b) Direct LazyHananAStarSolver call with > kMaxGridStates coordinates
  //     safely returns empty path without overflow/crash; router degrades.
  {
    Config cfg;
    cfg.budget = 2000;
    cfg.fast_paths = false;
    LocalOrthogonalRouter r(cfg);
    r.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock(
        {2, {20000.0, 20000.0, 20040.0, 20040.0}, {{1, 0.0, 0.5, kLeft}}});
    std::vector<Block> blocks;
    blocks.push_back(r.block(1));
    blocks.push_back(r.block(2));
    for (Id i = 0; i < 600; ++i) {
      const double x = 100.0 + static_cast<double>(i) * 30.0;
      const double y = 100.0 + static_cast<double>(i) * 30.0;
      Block obs{10 + i, {x, y, x + 12.0, y + 12.0}, {}};
      r.AddBlock(obs);
      blocks.push_back(obs);
    }
    std::vector<const Block*> obs_ptrs;
    obs_ptrs.reserve(blocks.size());
    for (const Block& b : blocks) {
      obs_ptrs.push_back(&b);
    }
    const Conn c{1, 1, 1, 2, 1};
    const std::vector<Point> pts = LazyHananAStarSolver()->Solve(
        {cfg, c, obs_ptrs, false, nullptr, nullptr});
    CHECK(pts.empty());
    r.AddConnector(c);
    r.RouteAllParallel(1);
    CHECK(r.route(1).status != Status::kFailed);
    CheckRouteStrictOrthoAndNoFoldBack(r.route(1));
  }

  // (c) Diagonal segments from external solver are never merged as 0 == 0.
  {
    Config cfg;
    cfg.fast_paths = false;
    LocalOrthogonalRouter r(cfg, std::make_shared<DiagonalBadSolver>());
    AddPair(&r);
    r.RouteAllParallel(1);
    CHECK(r.route(1).status == Status::kDisplayOnly);
    CHECK(r.route(1).outcome == Outcome::kInvalidCandidate);
  }
}

void TestChannelNudgingHorizontalAxis() {
  Config cfg;
  cfg.nudge_distance = 8.0;
  cfg.enable_channel_nudging = true;
  LocalOrthogonalRouter r(cfg);

  std::vector<Pin> top_pins;
  std::vector<Pin> bot_pins;
  for (Id i = 0; i < 6; ++i) {
    const double x = static_cast<double>(i + 1) / 7.0;
    top_pins.push_back({100 + i, x, 1.0, kDown});
    bot_pins.push_back({200 + i, x, 0.0, kUp});
  }
  r.AddBlock({1, {0.0, 0.0, 220.0, 60.0}, top_pins});
  r.AddBlock({2, {60.0, 240.0, 280.0, 300.0}, bot_pins});
  for (Id i = 0; i < 6; ++i) {
    r.AddConnector({1 + i, 1, 100 + i, 2, 200 + i});
  }
  r.RouteAllParallel(1);

  std::vector<double> mid_ys;
  for (Id i = 0; i < 6; ++i) {
    const Route& rt = r.route(1 + i);
    CHECK(rt.status == Status::kValid);
    CHECK(rt.points.size() == 4);
    mid_ys.push_back(rt.points[1].y);
  }
  std::sort(mid_ys.begin(), mid_ys.end());
  for (std::size_t i = 1; i < mid_ys.size(); ++i) {
    CHECK(mid_ys[i] - mid_ys[i - 1] >= 7.5);
  }
  for (Id i = 1; i <= 6; ++i) {
    const auto& pa = r.route(i).points;
    for (Id j = i + 1; j <= 6; ++j) {
      const auto& pb = r.route(j).points;
      for (std::size_t sa = 1; sa < pa.size(); ++sa) {
        for (std::size_t sb = 1; sb < pb.size(); ++sb) {
          CHECK(!SegmentsProperlyCross(pa[sa - 1], pa[sa], pb[sb - 1], pb[sb]));
        }
      }
    }
  }
}

void TestChannelNudgingMultiClusterSimplify() {
  Config cfg;
  cfg.nudge_distance = 12.0;
  cfg.max_nudge_distance = 36.0;
  cfg.enable_channel_nudging = true;
  LocalOrthogonalRouter r(cfg);

  r.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({2, {200.0, 150.0, 240.0, 190.0}, {{1, 0.0, 0.5, kLeft}}});
  r.AddConnector({1, 1, 1, 2, 1});

  r.AddBlock({3, {0.0, -20.0, 40.0, 20.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({4, {200.0, 50.0, 240.0, 90.0}, {{1, 0.0, 0.5, kLeft}}});
  r.AddConnector({2, 3, 1, 4, 1});

  r.AddBlock({5, {0.0, 100.0, 40.0, 140.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({6, {200.0, 160.0, 240.0, 200.0}, {{1, 0.0, 0.5, kLeft}}});
  r.AddConnector({3, 5, 1, 6, 1});

  r.RouteAllParallel(1);

  // Route 1 has two vertical segments in cluster 1 ([20,65] and [55,100])
  // that coalesce via ValidateAndSimplifyRoute into one segment, shifting
  // the index of the second-cluster segment ([130,170]).
  Route rt1;
  rt1.status = Status::kValid;
  rt1.method = RouteMethod::kNative;
  rt1.points = {{40.0, 20.0},     {100.0, 20.0},    {100.0, 65.0},
                {100.0001, 65.0}, {100.0001, 55.0}, {100.0001, 100.0},
                {120.0, 100.0},   {120.0, 130.0},   {100.0, 130.0},
                {100.0, 170.0},   {200.0, 170.0}};
  r.RestoreRoute(1, rt1);

  Route rt2;
  rt2.status = Status::kValid;
  rt2.method = RouteMethod::kReuse;
  rt2.user_modified = true;
  rt2.points = {{40.0, 0.0}, {100.0, 0.0}, {100.0, 70.0}, {200.0, 70.0}};
  r.RestoreRoute(2, rt2);

  Route rt3;
  rt3.status = Status::kValid;
  rt3.method = RouteMethod::kReuse;
  rt3.user_modified = true;
  rt3.points = {{40.0, 120.0}, {100.0, 120.0}, {100.0, 180.0}, {200.0, 180.0}};
  r.RestoreRoute(3, rt3);

  ChannelNudger::Nudge(&r, {1}, false);
  const Route& out1 = r.route(1);
  CHECK(out1.status == Status::kValid);
  CHECK((out1.points.front() == Point{40.0, 20.0}));
  CHECK((out1.points.back() == Point{200.0, 170.0}));
  CheckRouteStrictOrthoAndNoFoldBack(out1);
}

void TestChannelNudgingRollbackSafety() {
  // (a) Balanced path: A (conn 1), B (conn 2), C (conn 3) share x=120..122.
  //     Round 0 balanced places A at <120 (hits obs_left) and B near 120 (A's
  //     old track). A must stay at x=120; B & C must avoid x=120 by >= 12px.
  {
    Config cfg;
    cfg.buffer = 8.0;
    cfg.nudge_distance = 12.0;
    cfg.max_nudge_distance = 36.0;
    cfg.enable_channel_nudging = true;
    LocalOrthogonalRouter r(cfg);

    r.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {200.0, 80.0, 240.0, 120.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({1, 1, 1, 2, 1});

    r.AddBlock({3, {0.0, 15.0, 40.0, 55.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({4, {200.0, 65.0, 240.0, 105.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({2, 3, 1, 4, 1});

    r.AddBlock({5, {0.0, 17.0, 40.0, 57.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({6, {200.0, 63.0, 240.0, 103.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({3, 5, 1, 6, 1});

    // Obstacle touches A's bottom leg (y=100) for x < 119 without entering
    // ComputeGroupFreeBounds's [20, 100] open interval.
    r.AddBlock({10, {80.0, 107.99995, 111.0, 130.0}, {}});
    // Obstacle touches A's top leg (y=20) for x > 121.
    r.AddBlock({11, {129.0, -10.0, 160.0, 12.00005}, {}});

    r.RouteAllParallel(1);
    Route a_orig;
    a_orig.status = Status::kValid;
    a_orig.points = {
        {40.0, 20.0}, {120.0, 20.0}, {120.0, 100.0}, {200.0, 100.0}};
    a_orig.method = RouteMethod::kSimple;
    Route b_orig = a_orig;
    b_orig.points = {{40.0, 35.0}, {121.0, 35.0}, {121.0, 85.0}, {200.0, 85.0}};
    Route c_orig = a_orig;
    c_orig.points = {{40.0, 37.0}, {122.0, 37.0}, {122.0, 83.0}, {200.0, 83.0}};

    r.RestoreRoute(1, a_orig);
    r.RestoreRoute(2, b_orig);
    r.RestoreRoute(3, c_orig);

    const std::vector<Id> changed = ChannelNudger::Nudge(&r, {1, 2, 3}, false);
    CHECK(r.route(1).points == a_orig.points);
    CHECK(std::find(changed.begin(), changed.end(), 1u) == changed.end());
    CHECK(std::abs(r.route(2).points[1].x - 120.0) >= 12.0 - 1e-4);
    CHECK(std::abs(r.route(3).points[1].x - 120.0) >= 12.0 - 1e-4);
    CHECK(std::abs(r.route(2).points[1].x - r.route(3).points[1].x) >=
          12.0 - 1e-4);
  }

  // (b) Per-group PickNearestFreeTrack path: F fixed at 132, A at 121
  //     (Round 0 moves A to 144, rejected by obs_right), B at 129 (Round 0
  //     puts B at 120 -> 1px from A's old track 121!). Round 1 fixes A at 121
  //     and moves B away from both A and F (>= 12px).
  {
    Config cfg;
    cfg.buffer = 8.0;
    cfg.nudge_distance = 12.0;
    cfg.max_nudge_distance = 36.0;
    cfg.enable_channel_nudging = true;
    LocalOrthogonalRouter r(cfg);

    r.AddBlock({1, {0.0, -30.0, 40.0, 10.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {200.0, 130.0, 240.0, 170.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({1, 1, 1, 2, 1});

    r.AddBlock({3, {0.0, 15.0, 40.0, 55.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({4, {200.0, 80.0, 240.0, 120.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({2, 3, 1, 4, 1});

    r.AddBlock({5, {0.0, 75.0, 40.0, 115.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({6, {200.0, 20.0, 240.0, 60.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({3, 5, 1, 6, 1});

    // Obstacles reject A when nudged left (< 119) on y=150 or right (> 121) on
    // y=-10, without straddling x=121.
    r.AddBlock({10, {80.0, 157.99995, 111.0, 180.0}, {}});
    r.AddBlock({11, {129.5, -40.0, 160.0, -17.99995}, {}});

    r.RouteAllParallel(1);
    Route a_orig;
    a_orig.status = Status::kValid;
    a_orig.points = {
        {40.0, -10.0}, {121.0, -10.0}, {121.0, 150.0}, {200.0, 150.0}};
    a_orig.method = RouteMethod::kSimple;
    Route b_orig;
    b_orig.status = Status::kValid;
    b_orig.points = {
        {40.0, 35.0}, {129.0, 35.0}, {129.0, 100.0}, {200.0, 100.0}};
    b_orig.method = RouteMethod::kSimple;
    Route f_fixed;
    f_fixed.status = Status::kValid;
    f_fixed.points = {
        {40.0, 95.0}, {132.0, 95.0}, {132.0, 40.0}, {200.0, 40.0}};
    f_fixed.method = RouteMethod::kReuse;
    f_fixed.user_modified = true;
    r.RestoreRoute(1, a_orig);
    r.RestoreRoute(2, b_orig);
    r.RestoreRoute(3, f_fixed);

    const std::vector<Id> changed = ChannelNudger::Nudge(&r, {1, 2}, false);
    CHECK(r.route(1).points == a_orig.points);
    CHECK(r.route(3).points == f_fixed.points);
    CHECK(std::find(changed.begin(), changed.end(), 1u) == changed.end());
    CHECK(std::find(changed.begin(), changed.end(), 2u) != changed.end());
    CHECK(std::abs(r.route(2).points[1].x - 121.0) >= 12.0 - 1e-4);
    CHECK(std::abs(r.route(2).points[1].x - 132.0) >= 12.0 - 1e-4);
  }
}

void TestChannelNudgingLargeBatchAndBandBoundary() {
  // (a) >= 260 active lines near a fixed anchor still observe the fixed anchor.
  {
    Config cfg;
    cfg.nudge_distance = 12.0;
    cfg.max_nudge_distance = 36.0;
    cfg.enable_channel_nudging = true;
    LocalOrthogonalRouter r(cfg);

    std::vector<Id> mut_ids;
    for (Id i = 1; i <= 260; ++i) {
      const double y0 = static_cast<double>(i - 1) * 200.0;
      const Id sb = 2 * i - 1;
      const Id db = 2 * i;
      r.AddBlock({sb, {0.0, y0, 40.0, y0 + 40.0}, {{1, 1.0, 0.5, kRight}}});
      r.AddBlock(
          {db, {200.0, y0 + 80.0, 240.0, y0 + 120.0}, {{1, 0.0, 0.5, kLeft}}});
      r.AddConnector({i, sb, 1, db, 1});
      mut_ids.push_back(i);
    }
    const double y_last = 259.0 * 200.0;
    r.AddBlock({601,
                {0.0, y_last + 10.0, 40.0, y_last + 50.0},
                {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({602,
                {200.0, y_last + 70.0, 240.0, y_last + 110.0},
                {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({261, 601, 1, 602, 1});
    r.RouteAllParallel(1);

    Route fixed_rt;
    fixed_rt.status = Status::kValid;
    fixed_rt.points = {{40.0, y_last + 30.0},
                       {120.0, y_last + 30.0},
                       {120.0, y_last + 90.0},
                       {200.0, y_last + 90.0}};
    fixed_rt.method = RouteMethod::kReuse;
    fixed_rt.user_modified = true;
    Route mut_last;
    mut_last.status = Status::kValid;
    mut_last.points = {{40.0, y_last + 20.0},
                       {122.0, y_last + 20.0},
                       {122.0, y_last + 100.0},
                       {200.0, y_last + 100.0}};
    mut_last.method = RouteMethod::kSimple;
    r.RestoreRoute(261, fixed_rt);
    r.RestoreRoute(260, mut_last);

    ChannelNudger::Nudge(&r, mut_ids, false);
    CHECK(r.route(261).points == fixed_rt.points);
    CHECK(std::abs(r.route(260).points[1].x - 120.0) >= 12.0 - 1e-4);
  }

  // (b) Mutable segment just beyond max_band_span boundary still separates
  //     from adjacent fixed track within band_gap.
  {
    Config cfg;
    cfg.nudge_distance = 12.0;
    cfg.max_nudge_distance = 36.0;  // max_band_span = 39.6, band_gap = 18.5
    cfg.enable_channel_nudging = true;
    LocalOrthogonalRouter r(cfg);

    const double fixed_xs[4] = {100.0, 113.0, 126.0, 139.0};
    for (int i = 0; i < 4; ++i) {
      const Id sb = static_cast<Id>(10 + i * 2);
      const Id db = static_cast<Id>(11 + i * 2);
      const Id cid = static_cast<Id>(1 + i);
      const double y_off = static_cast<double>(i) * 5.0;
      r.AddBlock(
          {sb, {0.0, y_off, 40.0, y_off + 20.0}, {{1, 1.0, 0.5, kRight}}});
      r.AddBlock({db,
                  {200.0, 120.0 + y_off, 240.0, 140.0 + y_off},
                  {{1, 0.0, 0.5, kLeft}}});
      r.AddConnector({cid, sb, 1, db, 1});
    }
    r.AddBlock({30, {0.0, 25.0, 40.0, 45.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({31, {200.0, 145.0, 240.0, 165.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({5, 30, 1, 31, 1});
    r.RouteAllParallel(1);

    for (int i = 0; i < 4; ++i) {
      const double y_off = static_cast<double>(i) * 5.0;
      Route f;
      f.status = Status::kValid;
      f.points = {{40.0, y_off + 10.0},
                  {fixed_xs[i], y_off + 10.0},
                  {fixed_xs[i], 130.0 + y_off},
                  {200.0, 130.0 + y_off}};
      f.method = RouteMethod::kReuse;
      f.user_modified = true;
      r.RestoreRoute(static_cast<Id>(1 + i), f);
    }
    Route m;
    m.status = Status::kValid;
    m.points = {{40.0, 35.0}, {145.0, 35.0}, {145.0, 155.0}, {200.0, 155.0}};
    m.method = RouteMethod::kSimple;
    r.RestoreRoute(5, m);

    ChannelNudger::Nudge(&r, {5}, false);
    CHECK(r.route(5).status == Status::kValid);
    CHECK(std::abs(r.route(5).points[1].x - 139.0) >= 12.0 - 1e-4);
  }

  // (c) Obstacle straddling group.coord0 collapses corridor cleanly without
  //     pushing routes into the obstacle (both pure-mutable and
  //     fixed-conflict).
  {
    Config cfg;
    cfg.buffer = 8.0;
    cfg.nudge_distance = 12.0;
    cfg.enable_channel_nudging = true;
    LocalOrthogonalRouter r(cfg);

    r.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {200.0, 80.0, 240.0, 120.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({1, 1, 1, 2, 1});

    r.AddBlock({3, {0.0, 10.0, 40.0, 50.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({4, {200.0, 70.0, 240.0, 110.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({2, 3, 1, 4, 1});

    r.RouteAllParallel(1);
    Route rt1;
    rt1.status = Status::kValid;
    rt1.points = {{40.0, 20.0}, {120.0, 20.0}, {120.0, 100.0}, {200.0, 100.0}};
    rt1.method = RouteMethod::kSimple;
    Route rt2;
    rt2.status = Status::kValid;
    rt2.points = {{40.0, 30.0}, {120.0, 30.0}, {120.0, 90.0}, {200.0, 90.0}};
    rt2.method = RouteMethod::kSimple;
    r.RestoreRoute(1, rt1);
    r.RestoreRoute(2, rt2);

    // Add straddling obstacle AFTER routes are placed at x = 120.0 so
    // obs.Pad(8.0) covers [107, 133], strictly straddling group.coord0 = 120.0.
    const Rect obs_rect{115.0, 50.0, 125.0, 70.0};
    r.AddBlock({10, obs_rect, {}});

    const std::vector<Id> changed_balanced =
        ChannelNudger::Nudge(&r, {1, 2}, false);
    CHECK(changed_balanced.empty());
    CHECK(r.route(1).points == rt1.points);
    CHECK(r.route(2).points == rt2.points);

    // Fixed-conflict path against straddling obstacle also collapses safely.
    r.AddBlock({5, {0.0, 15.0, 40.0, 55.0}, {{1, 1.0, 0.5, kRight}}});
    r.AddBlock({6, {200.0, 75.0, 240.0, 115.0}, {{1, 0.0, 0.5, kLeft}}});
    r.AddConnector({3, 5, 1, 6, 1});
    Route rt3;
    rt3.status = Status::kValid;
    rt3.points = {{40.0, 35.0}, {124.0, 35.0}, {124.0, 95.0}, {200.0, 95.0}};
    rt3.method = RouteMethod::kReuse;
    rt3.user_modified = true;
    r.RestoreRoute(3, rt3);
    const std::vector<Id> changed_fixed = ChannelNudger::Nudge(&r, {1}, false);
    CHECK(changed_fixed.empty());
    CHECK(r.route(1).points == rt1.points);
    CHECK(r.route(3).points == rt3.points);
  }
}

void TestChannelNudgingBalancedCrossingSafety() {
  Config cfg;
  cfg.buffer = 8.0;
  cfg.nudge_distance = 12.0;
  cfg.max_nudge_distance = 36.0;
  cfg.enable_channel_nudging = true;
  LocalOrthogonalRouter r(cfg);

  r.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({2, {260.0, 80.0, 300.0, 120.0}, {{1, 0.0, 0.5, kLeft}}});
  r.AddConnector({1, 1, 1, 2, 1});
  r.AddBlock({3, {0.0, 40.0, 40.0, 80.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({4, {260.0, 120.0, 300.0, 160.0}, {{1, 0.0, 0.5, kLeft}}});
  r.AddConnector({2, 3, 1, 4, 1});
  r.AddBlock({5, {200.0, 10.0, 240.0, 50.0}, {{1, 0.0, 0.5, kLeft}}});
  r.AddBlock({6, {200.0, 50.0, 240.0, 90.0}, {{1, 0.0, 0.5, kLeft}}});
  r.AddConnector({3, 5, 1, 6, 1});
  r.RouteAllParallel(1);

  Route a;
  a.status = Status::kValid;
  a.method = RouteMethod::kSimple;
  a.points = {{40.0, 20.0}, {140.0, 20.0}, {140.0, 100.0}, {260.0, 100.0}};
  Route b;
  b.status = Status::kValid;
  b.method = RouteMethod::kSimple;
  b.points = {{40.0, 60.0}, {142.0, 60.0}, {142.0, 140.0}, {260.0, 140.0}};
  Route fixed;
  fixed.status = Status::kValid;
  fixed.method = RouteMethod::kReuse;
  fixed.user_modified = true;
  fixed.points = {{200.0, 30.0}, {145.0, 30.0}, {145.0, 70.0}, {200.0, 70.0}};
  r.RestoreRoute(1, a);
  r.RestoreRoute(2, b);
  r.RestoreRoute(3, fixed);
  const Route fixed_before = r.route(3);

  auto count_crossings = [](const Route& lhs, const Route& rhs) {
    int crossings = 0;
    for (std::size_t i = 1; i < lhs.points.size(); ++i) {
      for (std::size_t j = 1; j < rhs.points.size(); ++j) {
        if (SegmentsProperlyCross(lhs.points[i - 1], lhs.points[i],
                                  rhs.points[j - 1], rhs.points[j])) {
          ++crossings;
        }
      }
    }
    return crossings;
  };
  auto routes_cross = [&](const Route& lhs, const Route& rhs) {
    return count_crossings(lhs, rhs) > 0;
  };
  CHECK(r.route(1).status == Status::kValid);
  CHECK(r.route(2).status == Status::kValid);
  CHECK(r.route(3).status == Status::kValid);
  CHECK(!routes_cross(r.route(1), r.route(3)));
  CHECK(!routes_cross(r.route(2), r.route(3)));

  const std::vector<Id> changed = ChannelNudger::Nudge(&r, {1, 2}, false);
  CHECK(!changed.empty());
  CHECK(r.route(3).points == fixed_before.points);
  CHECK(!routes_cross(r.route(1), r.route(3)));
  CHECK(!routes_cross(r.route(2), r.route(3)));
  CHECK(!routes_cross(r.route(1), r.route(2)));

  LocalOrthogonalRouter preexisting_crossing(cfg);
  preexisting_crossing.AddBlock(
      {1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
  preexisting_crossing.AddBlock(
      {2, {260.0, 80.0, 300.0, 120.0}, {{1, 0.0, 0.5, kLeft}}});
  preexisting_crossing.AddConnector({1, 1, 1, 2, 1});
  preexisting_crossing.AddBlock(
      {3, {0.0, 40.0, 40.0, 80.0}, {{1, 1.0, 0.5, kRight}}});
  preexisting_crossing.AddBlock(
      {4, {260.0, 120.0, 300.0, 160.0}, {{1, 0.0, 0.5, kLeft}}});
  preexisting_crossing.AddConnector({2, 3, 1, 4, 1});
  preexisting_crossing.AddBlock(
      {5, {200.0, 10.0, 240.0, 50.0}, {{1, 0.0, 0.5, kLeft}}});
  preexisting_crossing.AddBlock(
      {6, {200.0, 50.0, 240.0, 90.0}, {{1, 0.0, 0.5, kLeft}}});
  preexisting_crossing.AddConnector({3, 5, 1, 6, 1});
  preexisting_crossing.RouteAllParallel(1);
  Route a_crossing = a;
  a_crossing.user_modified = false;
  Route b_crossing = b;
  b_crossing.user_modified = false;
  Route fixed_crossing = fixed;
  fixed_crossing.user_modified = true;
  fixed_crossing.points = {
      {200.0, 30.0}, {100.0, 30.0}, {100.0, 70.0}, {200.0, 70.0}};
  preexisting_crossing.RestoreRoute(1, a_crossing);
  preexisting_crossing.RestoreRoute(2, b_crossing);
  preexisting_crossing.RestoreRoute(3, fixed_crossing);
  const int original_crossings_1 = count_crossings(
      preexisting_crossing.route(1), preexisting_crossing.route(3));
  const int original_crossings_2 = count_crossings(
      preexisting_crossing.route(2), preexisting_crossing.route(3));
  CHECK(original_crossings_1 > 0);
  CHECK(original_crossings_2 > 0);
  const std::vector<Id> balanced =
      ChannelNudger::Nudge(&preexisting_crossing, {1, 2}, false);
  CHECK(!balanced.empty());
  CHECK(count_crossings(preexisting_crossing.route(1),
                        preexisting_crossing.route(3)) <= original_crossings_1);
  CHECK(count_crossings(preexisting_crossing.route(2),
                        preexisting_crossing.route(3)) <= original_crossings_2);
}

class CountDownSolver final : public LocalRouteSolver {
 public:
  CountDownSolver(int target_call, std::promise<void> done)
      : target_call_(target_call), done_(std::move(done)) {}
  const char* name() const override { return "countdown"; }
  std::vector<Point> Solve(const Request& q) const override {
    std::vector<Point> res = inner_->Solve(q);
    if (++calls_ == target_call_) {
      done_.set_value();
    }
    return res;
  }

 private:
  std::shared_ptr<const LocalRouteSolver> inner_ = LazyHananAStarSolver();
  int target_call_ = 0;
  mutable std::promise<void> done_;
  mutable std::atomic<int> calls_{0};
};

void TestAsyncStaleReadyKeepsManualRoute() {
  using namespace std::chrono_literals;
  std::promise<void> solved_move1;
  auto solved_fut = solved_move1.get_future();
  auto solver = std::make_shared<CountDownSolver>(1, std::move(solved_move1));

  Config cfg;
  cfg.fast_paths = false;
  cfg.enable_channel_nudging = false;
  LocalOrthogonalRouter init(cfg, solver);
  init.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
  init.AddBlock({2, {200.0, 0.0, 240.0, 40.0}, {{1, 0.0, 0.5, kLeft}}});
  init.AddBlock({3, {100.0, 70.0, 189.0, 150.0}, {}});
  init.AddConnector({1, 1, 1, 2, 1});
  init.RouteAllParallel(1);

  // Establish accepted user_modified route M clear of obstacle 3.
  CHECK(init.MoveRouteSegment(1, 0, 55.0));
  const Route manual_m = init.route(1);
  CHECK(manual_m.status == Status::kValid);
  CHECK(manual_m.user_modified);

  AsyncLocalRouter ar(std::move(init));
  // Move block 2 onto y=120 so patched route collides with obstacle 3 and
  // worker produces a non-manual route into ready_. Do NOT call Poll().
  ar.Move({{2, {200.0, 100.0, 240.0, 140.0}}});
  CHECK(solved_fut.wait_for(5s) == std::future_status::ready);
  std::this_thread::sleep_for(30ms);

  // Move block 2 back to original position before polling ready_.
  ar.Move({{2, {200.0, 0.0, 240.0, 40.0}}});
  ar.Settle();

  const auto limit = std::chrono::steady_clock::now() + 5s;
  while (ar.NeedsPoll() && std::chrono::steady_clock::now() < limit) {
    ar.Poll();
    std::this_thread::sleep_for(1ms);
  }
  CHECK(!ar.NeedsPoll());
  CHECK(ar.view().route(1).status == Status::kValid);
  CHECK(ar.view().route(1).user_modified);
  CHECK(ar.view().route(1).points == manual_m.points);
}

class PausedIdSolver final : public LocalRouteSolver {
 public:
  PausedIdSolver(Id target_id, std::shared_future<void> release)
      : target_id_(target_id), release_(std::move(release)) {}
  const char* name() const override { return "paused-id"; }
  std::vector<Point> Solve(const Request& q) const override {
    if (q.conn.id == target_id_ && !entered_once_.exchange(true)) {
      entered_.set_value();
      release_.wait();
    }
    return inner_->Solve(q);
  }
  std::future<void> GetEnteredFuture() { return entered_.get_future(); }

 private:
  Id target_id_ = 0;
  std::shared_ptr<const LocalRouteSolver> inner_ = LazyHananAStarSolver();
  mutable std::promise<void> entered_;
  mutable std::atomic<bool> entered_once_{false};
  std::shared_future<void> release_;
};

void TestAsyncTailNudgeNoStall() {
  using namespace std::chrono_literals;
  std::promise<void> release3;
  auto solver =
      std::make_shared<PausedIdSolver>(3, release3.get_future().share());
  auto entered3 = solver->GetEnteredFuture();

  Config cfg;
  cfg.fast_paths = false;
  cfg.nudge_distance = 12.0;
  cfg.enable_channel_nudging = true;
  LocalOrthogonalRouter init(cfg, solver);

  // Conn 1 & 2 from distinct sources with overlapping middle segment at x=120.
  init.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
  init.AddBlock({2, {200.0, 80.0, 240.0, 120.0}, {{1, 0.0, 0.5, kLeft}}});
  init.AddConnector({1, 1, 1, 2, 1});

  init.AddBlock({3, {0.0, 10.0, 40.0, 50.0}, {{1, 1.0, 0.5, kRight}}});
  init.AddBlock({4, {200.0, 70.0, 240.0, 110.0}, {{1, 0.0, 0.5, kLeft}}});
  init.AddConnector({2, 3, 1, 4, 1});

  // Conn 3 pauses inside solver.
  init.AddBlock({5, {0.0, 300.0, 40.0, 340.0}, {{1, 1.0, 0.5, kRight}}});
  init.AddBlock({6, {200.0, 300.0, 240.0, 340.0}, {{1, 0.0, 0.5, kLeft}}});
  init.AddConnector({3, 5, 1, 6, 1});

  AsyncLocalRouter ar(std::move(init));
  ar.StartAll();
  CHECK(entered3.wait_for(5s) == std::future_status::ready);

  // Poll until conn 1 & 2 are published while conn 3 is still pending/solving.
  const auto limit1 = std::chrono::steady_clock::now() + 5s;
  while ((ar.view().route(1).status != Status::kValid ||
          ar.view().route(2).status != Status::kValid) &&
         std::chrono::steady_clock::now() < limit1) {
    ar.Poll(64);
    std::this_thread::sleep_for(1ms);
  }
  CHECK(ar.view().route(1).status == Status::kValid);
  CHECK(ar.view().route(2).status == Status::kValid);
  CHECK(ar.PendingCount() == 1);

  // Remove conn 3 while worker is blocked solving conn 3 on old generation.
  ar.RemoveConnector(3);
  std::vector<Id> upd;
  const std::size_t n_imm = ar.Poll(64, &upd);
  CHECK(n_imm == 0);
  CHECK(upd.empty());
  CHECK(ar.PendingCount() == 0);
  CHECK(ar.NeedsPoll());

  // Unblock worker and poll until NeedsPoll() converges to false.
  release3.set_value();
  bool saw_tail_nudge_with_zero_routes = false;
  const auto limit2 = std::chrono::steady_clock::now() + 5s;
  while (ar.NeedsPoll() && std::chrono::steady_clock::now() < limit2) {
    std::vector<Id> tick_upd;
    const std::size_t n = ar.Poll(64, &tick_upd);
    if (n == 0 && !tick_upd.empty()) {
      saw_tail_nudge_with_zero_routes = true;
      CHECK(std::find(tick_upd.begin(), tick_upd.end(), 1u) != tick_upd.end());
      CHECK(std::find(tick_upd.begin(), tick_upd.end(), 2u) != tick_upd.end());
    }
    std::this_thread::sleep_for(1ms);
  }
  CHECK(!ar.NeedsPoll());
  CHECK(saw_tail_nudge_with_zero_routes);
  CHECK(ar.view().route(1).points.size() >= 4);
  CHECK(ar.view().route(2).points.size() >= 4);
  CHECK(std::abs(ar.view().route(1).points[1].x -
                 ar.view().route(2).points[1].x) >= cfg.nudge_distance - 1e-4);

  std::vector<Id> after_upd;
  CHECK(ar.Poll(64, &after_upd) == 0);
  CHECK(after_upd.empty());
}

class ThrowingSolver final : public LocalRouteSolver {
 public:
  const char* name() const override { return "throwing"; }
  std::vector<Point> Solve(const Request&) const override {
    throw std::runtime_error("simulated solver boom");
  }
};

void TestAsyncRemovePinAndException() {
  using namespace std::chrono_literals;
  // (a) Remove referenced pin while pending/solving.
  {
    std::promise<void> release;
    auto solver =
        std::make_shared<PausedIdSolver>(1, release.get_future().share());
    auto entered = solver->GetEnteredFuture();

    Config cfg;
    cfg.fast_paths = false;
    LocalOrthogonalRouter init(cfg, solver);
    init.AddBlock(MakeBlock(1, {0.0, 0.0, 40.0, 40.0}));
    init.AddBlock(MakeBlock(2, {200.0, 0.0, 240.0, 40.0}));
    init.AddConnector({1, 1, 1, 2, 2});

    AsyncLocalRouter ar(std::move(init));
    ar.StartAll();
    CHECK(entered.wait_for(5s) == std::future_status::ready);

    const std::vector<Id> surviving = ar.UpdateBlockPins(
        2, {200.0, 0.0, 240.0, 40.0}, {{1, 1.0, 0.5, kRight}});
    CHECK(surviving.empty());
    CHECK(!ar.view().all_conns().count(1));

    release.set_value();
    const auto limit = std::chrono::steady_clock::now() + 5s;
    while (ar.NeedsPoll() && std::chrono::steady_clock::now() < limit) {
      ar.Poll();
      std::this_thread::sleep_for(1ms);
    }
    CHECK(!ar.NeedsPoll());
    CHECK(ar.view().all_conns().empty());
  }

  // (b) Worker exception propagates cleanly from Poll() and destructs safely.
  {
    Config cfg;
    cfg.fast_paths = false;
    LocalOrthogonalRouter init(cfg, std::make_shared<ThrowingSolver>());
    AddPair(&init);
    AsyncLocalRouter ar(std::move(init));
    ar.StartAll();

    bool caught = false;
    const auto limit = std::chrono::steady_clock::now() + 5s;
    while (!caught && std::chrono::steady_clock::now() < limit) {
      try {
        ar.Poll();
      } catch (const std::runtime_error& e) {
        CHECK(std::string(e.what()) == "simulated solver boom");
        CHECK(!ar.NeedsPoll());
        caught = true;
        break;
      }
      std::this_thread::sleep_for(1ms);
    }
    CHECK(caught);
    CHECK(!ar.NeedsPoll());
  }
}

void TestAutoRouteKeepsNeighborsUntouched() {
  Config cfg;
  cfg.enable_channel_nudging = true;
  LocalOrthogonalRouter r(cfg);
  r.AddBlock({1, {0.0, 0.0, 80.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({2, {240.0, 20.0, 320.0, 60.0}, {{1, 0.0, 0.5, kLeft}}});
  r.AddBlock({3, {0.0, 60.0, 80.0, 100.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({4, {240.0, 80.0, 320.0, 120.0}, {{1, 0.0, 0.5, kLeft}}});
  r.AddBlock({5, {0.0, 120.0, 80.0, 160.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({6, {240.0, 140.0, 320.0, 180.0}, {{1, 0.0, 0.5, kLeft}}});
  r.AddConnector({1, 1, 1, 2, 1});
  r.AddConnector({2, 3, 1, 4, 1});
  r.AddConnector({3, 5, 1, 6, 1});
  r.RouteAllParallel(1);
  CHECK(r.route(1).status == Status::kValid);
  CHECK(r.route(2).status == Status::kValid);
  CHECK(r.route(3).status == Status::kValid);

  CHECK(r.MoveRouteSegment(1, 1, 140.0));
  CHECK(r.MoveRouteSegment(3, 1, 150.0));
  const Route neighbor2_before = r.route(2);
  const Route neighbor3_before = r.route(3);
  CHECK(!neighbor2_before.user_modified);
  CHECK(neighbor3_before.user_modified);

  const std::vector<Id> changed = r.AutoRouteConnectors({1});
  CHECK(std::find(changed.begin(), changed.end(), Id{1}) != changed.end());
  CHECK(std::find(changed.begin(), changed.end(), Id{2}) == changed.end());
  CHECK(std::find(changed.begin(), changed.end(), Id{3}) == changed.end());

  const Route& target_after = r.route(1);
  const Route& neighbor2_after = r.route(2);
  const Route& neighbor3_after = r.route(3);
  CHECK(target_after.status == Status::kValid);
  CHECK(!target_after.user_modified);
  CHECK(neighbor2_after.user_modified == neighbor2_before.user_modified);
  CHECK(neighbor2_after.points.size() == neighbor2_before.points.size());
  for (std::size_t i = 0; i < neighbor2_before.points.size(); ++i) {
    CHECK(std::abs(neighbor2_after.points[i].x - neighbor2_before.points[i].x) <
          1e-9);
    CHECK(std::abs(neighbor2_after.points[i].y - neighbor2_before.points[i].y) <
          1e-9);
  }
  CHECK(neighbor3_after.user_modified == neighbor3_before.user_modified);
  CHECK(neighbor3_after.points.size() == neighbor3_before.points.size());
  for (std::size_t i = 0; i < neighbor3_before.points.size(); ++i) {
    CHECK(std::abs(neighbor3_after.points[i].x - neighbor3_before.points[i].x) <
          1e-9);
    CHECK(std::abs(neighbor3_after.points[i].y - neighbor3_before.points[i].y) <
          1e-9);
  }
}

void TestPinStubLeadInAndGracefulFallback() {
  // 1. Default Config{} keeps pin_stub=0.0; explicit pin_stub=14.0 enforces
  //    >= 14px straight wrap-around lead-in/lead-out stubs at both terminals.
  {
    Config def_cfg;
    CHECK(std::abs(def_cfg.buffer - 8.0) < 1e-9);
    CHECK(std::abs(def_cfg.pin_stub - 0.0) < 1e-9);

    Config stub_cfg = def_cfg;
    stub_cfg.pin_stub = 14.0;
    LocalOrthogonalRouter r(stub_cfg);
    r.AddBlock({1,
                {0.0, 0.0, 160.0, 90.0},
                {{100, 0.0, 0.3, kLeft}, {101, 0.0, 0.7, kLeft}}});
    r.AddBlock({2,
                {20.0, 175.0, 180.0, 265.0},
                {{200, 1.0, 0.3, kRight}, {201, 1.0, 0.7, kRight}}});
    r.AddConnector({1, 2, 200, 1, 100});
    r.AddConnector({2, 2, 201, 1, 101});
    r.RouteAllParallel(1);

    for (Id cid : {Id{1}, Id{2}}) {
      const Route& rt = r.route(cid);
      CHECK(rt.status == Status::kValid);
      CHECK(rt.points.size() >= 4);
      const double start_stub = std::abs(rt.points[1].x - rt.points[0].x);
      const double end_stub =
          std::abs(rt.points.back().x - rt.points[rt.points.size() - 2].x);
      CHECK(start_stub >= 14.0 - 1e-6);
      CHECK(end_stub >= 14.0 - 1e-6);
    }
  }

  // 2. Tight 20px corridor between facing blocks (< 2 * pin_stub = 28px):
  //    gracefully falls back to buffer=8.0 inside the corridor without
  //    degrading to DisplayOnly or wrapping around.
  {
    Config stub_cfg;
    stub_cfg.pin_stub = 14.0;
    LocalOrthogonalRouter r(stub_cfg);
    r.AddBlock({1, {0.0, 0.0, 100.0, 60.0}, {{200, 1.0, 0.3, kRight}}});
    r.AddBlock({2, {120.0, 0.0, 220.0, 60.0}, {{100, 0.0, 0.7, kLeft}}});
    r.AddConnector({1, 1, 200, 2, 100});
    r.RouteAllParallel(1);
    const Route& rt = r.route(1);
    CHECK(rt.status == Status::kValid);
    CHECK(rt.points.size() == 4);
    CHECK(rt.points[1].x > 100.0 && rt.points[1].x < 120.0);
  }

  // 3. Third-party obstacle at x=160..189 leaves 11px before dst (x=200),
  //    shorter than pin_stub=14.0 -> pinched/shortened stub still routes
  //    cleanly as kValid.
  {
    Config stub_cfg;
    stub_cfg.pin_stub = 14.0;
    LocalOrthogonalRouter r(stub_cfg);
    r.AddBlock({1, {0.0, 0.0, 80.0, 60.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {200.0, 0.0, 280.0, 60.0}, {{100, 0.0, 0.5, kLeft}}});
    r.AddBlock({3, {160.0, -30.0, 189.0, 90.0}, {}});
    r.AddConnector({1, 1, 200, 2, 100});
    r.RouteAllParallel(1);
    const Route& rt = r.route(1);
    CHECK(rt.status == Status::kValid);
  }

  // 4. Default Config{} (pin_stub = 0.0) hugs buffer = 8.0, and negative
  //    pin_stub throws invalid_argument.
  {
    LocalOrthogonalRouter r(Config{});
    r.AddBlock({1, {0.0, 0.0, 100.0, 60.0}, {{100, 0.0, 0.5, kLeft}}});
    r.AddBlock({2, {20.0, 120.0, 120.0, 180.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddConnector({1, 2, 200, 1, 100});
    r.RouteAllParallel(1);
    const Route& rt = r.route(1);
    CHECK(rt.status == Status::kValid);
    CHECK(std::abs(rt.points.back().x - rt.points[rt.points.size() - 2].x) <=
          8.0 + 1e-6);

    Config bad_cfg;
    bad_cfg.pin_stub = -1.0;
    bool threw = false;
    try {
      LocalOrthogonalRouter bad(bad_cfg);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    CHECK(threw);
  }
}

void TestMinDstStubArrowClearance() {
  // 1. min_dst_stub = 10.0 enforces >= 10px final entry segment when gap >= 12
  //    (10 + kMinStubObstacleClearance = 2) and rejects front corridor <= 11.
  {
    Config cfg;
    cfg.min_dst_stub = 10.0;
    for (double g : {30.0, 18.0, 14.0, 12.5}) {
      LocalOrthogonalRouter r(cfg);
      r.AddBlock({1, {0.0, 0.0, 90.0, 50.0}, {{200, 1.0, 0.5, kRight}}});
      r.AddBlock({2, {300.0, 100.0, 390.0, 180.0}, {{100, 0.0, 0.5, kLeft}}});
      r.AddBlock({3, {200.0, 110.0, 300.0 - g, 170.0}, {}});
      r.AddConnector({1, 1, 200, 2, 100});
      r.RouteAllParallel(1);
      const Route& rt = r.route(1);
      CHECK(rt.status == Status::kValid);
      CHECK(rt.points.size() >= 3);
      const Point& u = rt.points[rt.points.size() - 2];
      const Point& v = rt.points.back();
      CHECK(std::abs(v.x - u.x) + std::abs(v.y - u.y) >= 10.0 - 1e-6);
    }

    for (double g : {11.0, 8.0}) {
      LocalOrthogonalRouter r(cfg);
      r.AddBlock({1, {0.0, 0.0, 90.0, 50.0}, {{200, 1.0, 0.5, kRight}}});
      r.AddBlock({2, {300.0, 100.0, 390.0, 180.0}, {{100, 0.0, 0.5, kLeft}}});
      r.AddBlock({3, {200.0, 110.0, 300.0 - g, 170.0}, {}});
      r.AddConnector({1, 1, 200, 2, 100});
      r.RouteAllParallel(1);
      CHECK(r.route(1).status != Status::kValid);
    }
  }

  // 2. Default Config{} (min_dst_stub == 0.0) preserves legacy g = 8 behavior.
  {
    LocalOrthogonalRouter r(Config{});
    r.AddBlock({1, {0.0, 0.0, 90.0, 50.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {300.0, 100.0, 390.0, 180.0}, {{100, 0.0, 0.5, kLeft}}});
    r.AddBlock({3, {200.0, 110.0, 292.0, 170.0}, {}});
    r.AddConnector({1, 1, 200, 2, 100});
    r.RouteAllParallel(1);
    CHECK(r.route(1).status == Status::kValid);
  }

  // 3. Direct aligned 2-point straight wire (8px apart) stays kValid even
  //    with min_dst_stub = 10.0.
  {
    Config cfg;
    cfg.min_dst_stub = 10.0;
    LocalOrthogonalRouter r(cfg);
    r.AddBlock({1, {0.0, 0.0, 100.0, 60.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {108.0, 0.0, 208.0, 60.0}, {{100, 0.0, 0.5, kLeft}}});
    r.AddConnector({1, 1, 200, 2, 100});
    r.RouteAllParallel(1);
    const Route& rt = r.route(1);
    CHECK(rt.status == Status::kValid);
    CHECK(rt.points.size() == 2);
  }

  // 4. Negative min_dst_stub throws invalid_argument.
  {
    Config bad;
    bad.min_dst_stub = -1.0;
    bool threw = false;
    try {
      LocalOrthogonalRouter r(bad);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    CHECK(threw);
  }

  // 5. Interactive shrinking from g = 20 down to g = 8 transitions
  //    monotonically from kValid to non-kValid around g = 12.
  {
    Config cfg;
    cfg.min_dst_stub = 10.0;
    LocalOrthogonalRouter r(cfg);
    r.AddBlock({1, {0.0, 0.0, 90.0, 50.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {300.0, 100.0, 390.0, 180.0}, {{100, 0.0, 0.5, kLeft}}});
    r.AddBlock({3, {200.0, 110.0, 280.0, 170.0}, {}});
    r.AddConnector({1, 1, 200, 2, 100});
    r.RouteAllParallel(1);
    CHECK(r.route(1).status == Status::kValid);

    bool seen_invalid = false;
    double first_invalid_gap = -1.0;
    for (int step = 1; step <= 12; ++step) {
      r.MoveBlock(2, -1.0, 0.0);
      r.RerouteAffected({2});
      const double g = 20.0 - static_cast<double>(step);
      const bool valid = r.route(1).status == Status::kValid;
      if (!seen_invalid) {
        if (!valid) {
          seen_invalid = true;
          first_invalid_gap = g;
        }
      } else {
        CHECK(!valid);
      }
    }
    CHECK(seen_invalid);
    CHECK(first_invalid_gap >= 10.5 && first_invalid_gap <= 12.5);
  }

  // 5. Multi-direction destination pin (kLeft | kUp) with an obstacle 1.5px in
  //    front of kLeft must not let StubAwareObstacleBuffer bloat and bury b,
  //    allowing clean entry via kUp.
  {
    Config cfg;
    cfg.min_dst_stub = 10.0;
    LocalOrthogonalRouter r(cfg);
    r.AddBlock({1, {240.0, -60.0, 320.0, 0.0}, {{200, 0.5, 1.0, kDown}}});
    r.AddBlock(
        {2, {240.0, 80.0, 320.0, 140.0}, {{100, 0.0, 0.0, kLeft | kUp}}});
    r.AddBlock({3, {180.0, 75.0, 238.5, 130.0}, {}});
    r.AddConnector({1, 1, 200, 2, 100});
    r.RouteAllParallel(1);
    CHECK(r.route(1).status == Status::kValid);
  }

  // 6. Direct aligned 2-point straight wire stays kValid even when a
  //    third-party obstacle behind src reduces opposite FrontGap below
  //    min_dst_stub + 2.0.
  {
    Config cfg;
    cfg.min_dst_stub = 10.0;
    LocalOrthogonalRouter r(cfg);
    r.AddBlock({1, {199.0, 0.0, 202.0, 60.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {210.0, 0.0, 290.0, 60.0}, {{100, 0.0, 0.5, kLeft}}});
    r.AddBlock({3, {180.0, 0.0, 198.5, 60.0}, {}});
    r.AddConnector({1, 1, 200, 2, 100});
    r.RouteAllParallel(1);
    const Route& rt = r.route(1);
    CHECK(rt.status == Status::kValid);
    CHECK(rt.points.size() == 2);
  }

  // 7. Batch 4 stub lengths (min_dst_stub = 16.0, pin_stub = 20.0):
  //    normal gap produces >= 16.0 destination stub, and narrow facing gaps
  //    (< 20.0) degrade smoothly within the available corridor without detouring.
  {
    Config cfg;
    cfg.pin_stub = 20.0;
    cfg.min_dst_stub = 16.0;
    {
      LocalOrthogonalRouter r(cfg);
      r.AddBlock({1, {0.0, 0.0, 80.0, 50.0}, {{200, 1.0, 0.5, kRight}}});
      r.AddBlock({2, {120.0, 30.0, 200.0, 80.0}, {{100, 0.0, 0.5, kLeft}}});
      r.AddConnector({1, 1, 200, 2, 100});
      r.RouteAllParallel(1);
      const Route& rt = r.route(1);
      CHECK(rt.status == Status::kValid);
      CHECK(rt.points.size() >= 3);
      const Point& u = rt.points[rt.points.size() - 2];
      const Point& v = rt.points.back();
      CHECK(std::abs(v.x - u.x) + std::abs(v.y - u.y) >= 16.0 - 1e-6);
    }
    for (double gap : {18.0, 14.0, 10.0}) {
      LocalOrthogonalRouter r(cfg);
      r.AddBlock({1, {0.0, 0.0, 80.0, 50.0}, {{200, 1.0, 0.5, kRight}}});
      r.AddBlock(
          {2, {80.0 + gap, 25.0, 160.0 + gap, 75.0}, {{100, 0.0, 0.5, kLeft}}});
      r.AddConnector({1, 1, 200, 2, 100});
      r.RouteAllParallel(1);
      const Route& rt = r.route(1);
      CHECK(rt.status == Status::kValid);
      CHECK(rt.points.size() == 4);
      for (const Point& pt : rt.points) {
        CHECK(pt.x >= 80.0 - 1e-6 && pt.x <= 80.0 + gap + 1e-6);
      }
    }
  }

  // Stacked left-column third-party block + facing right multi-pin block
  // (facing_gap = 14.0 < min_dst_stub + 2.0): SolveOne must compute
  // eff_min_dst_stub BEFORE evaluating dst_front_blocked, avoiding false kBuriedPin.
  {
    Config cfg;
    cfg.buffer = 8.0;
    cfg.pin_stub = 20.0;
    cfg.min_dst_stub = 16.0;
    LocalOrthogonalRouter r(cfg);
    r.AddBlock({1, {0.0, 0.0, 80.0, 50.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({3, {0.0, 60.0, 80.0, 110.0}, {}});
    r.AddBlock({2,
                {94.0, 10.0, 174.0, 110.0},
                {{100, 0.0, 0.15, kLeft}, {101, 0.0, 0.75, kLeft}}});
    r.AddConnector({1, 1, 200, 2, 101});
    r.RouteAllParallel(1);
    const Route& rt = r.route(1);
    CHECK(rt.status == Status::kValid);
    CHECK(rt.outcome != Outcome::kBuriedPin);
    CHECK(rt.points.size() == 4);
    for (const Point& pt : rt.points) {
      CHECK(pt.x >= 80.0 - 1e-6 && pt.x <= 94.0 + 1e-6);
    }
  }

  // Orthogonally offset blocks (dx = 12, dy = 150): FacingBlockGap returns 0.0
  // (no ortho overlap), so full buffer = 8.0 and min_dst_stub = 16.0 are kept.
  {
    Config cfg;
    cfg.buffer = 8.0;
    cfg.pin_stub = 20.0;
    cfg.min_dst_stub = 16.0;
    const Rect src_rect{0.0, 0.0, 80.0, 50.0};
    const Rect dst_rect{92.0, 150.0, 172.0, 200.0};
    CHECK(FacingBlockGap(src_rect, kRight, dst_rect, kLeft, cfg.buffer) == 0.0);

    LocalOrthogonalRouter r(cfg);
    r.AddBlock({1, src_rect, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({2, dst_rect, {{100, 0.0, 0.5, kLeft}}});
    r.AddConnector({1, 1, 200, 2, 100});
    r.RouteAllParallel(1);
    const Route& rt = r.route(1);
    CHECK(rt.status == Status::kValid);
    CHECK(rt.points.size() >= 4);
    const std::size_t n = rt.points.size();
    const double dst_stub = std::abs(rt.points[n - 1].x - rt.points[n - 2].x);
    CHECK(dst_stub >= 16.0 - 1e-6);
    // Route keeps full buffer = 8.0 clearance when entering around src/dst.
    const double src_stub = std::abs(rt.points[1].x - rt.points[0].x);
    CHECK(src_stub >= cfg.buffer - 1e-6);
  }

  // Smooth pinching continuity across facing_gap = 9.5 vs 10.0: neither jumps
  // to an outer loop detour and both stay cleanly inside [80, 80 + gap].
  for (double gap : {9.5, 10.0}) {
    Config cfg;
    cfg.buffer = 8.0;
    cfg.pin_stub = 20.0;
    cfg.min_dst_stub = 16.0;
    LocalOrthogonalRouter r(cfg);
    r.AddBlock({1, {0.0, 0.0, 80.0, 50.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock(
        {2, {80.0 + gap, 25.0, 160.0 + gap, 75.0}, {{100, 0.0, 0.5, kLeft}}});
    r.AddConnector({1, 1, 200, 2, 100});
    r.RouteAllParallel(1);
    const Route& rt = r.route(1);
    CHECK(rt.status == Status::kValid);
    CHECK(rt.points.size() == 4);
    for (const Point& pt : rt.points) {
      CHECK(pt.x >= 80.0 - 1e-6 && pt.x <= 80.0 + gap + 1e-6);
    }
  }

  // Runtime set_stub_lengths on LocalOrthogonalRouter & AsyncLocalRouter.
  {
    Config cfg;
    cfg.buffer = 8.0;
    LocalOrthogonalRouter sync_r(cfg);
    CHECK(sync_r.config().pin_stub == 0.0);
    CHECK(sync_r.config().min_dst_stub == 0.0);
    sync_r.set_stub_lengths(20.0, 16.0);
    CHECK(sync_r.config().pin_stub == 20.0);
    CHECK(sync_r.config().min_dst_stub == 16.0);
    bool threw_invalid_stub = false;
    try {
      sync_r.set_stub_lengths(-5.0, -2.0);
    } catch (const std::invalid_argument&) {
      threw_invalid_stub = true;
    }
    CHECK(threw_invalid_stub);
    CHECK(sync_r.config().pin_stub == 20.0);
    CHECK(sync_r.config().min_dst_stub == 16.0);

    AsyncLocalRouter async_r{LocalOrthogonalRouter{cfg}};
    async_r.AddBlock({1, {0.0, 0.0, 80.0, 50.0}, {{200, 1.0, 0.5, kRight}}});
    async_r.AddBlock({2, {106.0, 80.0, 186.0, 130.0}, {{100, 0.0, 0.5, kLeft}}});
    async_r.AddConnector({1, 1, 200, 2, 100});
    async_r.StartAll();
    while (async_r.NeedsPoll()) {
      async_r.Poll(64);
    }
    const Route rt0 = async_r.view().route(1);
    CHECK(rt0.status == Status::kValid);
    const std::size_t n0 = rt0.points.size();
    CHECK(n0 >= 3 && std::abs(rt0.points[n0 - 1].x - rt0.points[n0 - 2].x) < 15.0);

    async_r.set_stub_lengths(20.0, 16.0);
    async_r.RemoveConnector(1);
    async_r.AddConnector({1, 1, 200, 2, 100});
    while (async_r.NeedsPoll()) {
      async_r.Poll(64);
    }
    const Route& rt = async_r.view().route(1);
    CHECK(rt.status == Status::kValid);
    const std::size_t n = rt.points.size();
    CHECK(n >= 3 &&
          std::abs(rt.points[n - 1].x - rt.points[n - 2].x) >= 16.0 - 1e-6);
  }

  // MakeOuterLoopFallback flush_h / flush_v near-collinear sub-millipixel guard:
  // must simplify to a clean 2-point non-coincident segment (zero duplicate vertices).
  {
    Config cfg;
    cfg.buffer = 8.0;
    {
      LocalOrthogonalRouter r(cfg);
      r.AddBlock({1, {0.0, 0.0, 60.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
      r.AddBlock({2, {60.0, 0.0005, 120.0, 40.0005}, {{1, 0.0, 0.5, kLeft}}});
      r.AddConnector({1, 1, 1, 2, 1});
      r.RouteAllParallel(1);
      const Route& rt = r.route(1);
      CHECK(rt.status == Status::kDisplayOnly);
      CHECK(rt.points.size() == 2);
      CHECK(std::hypot(rt.points[1].x - rt.points[0].x,
                       rt.points[1].y - rt.points[0].y) > 1e-4);
    }
    {
      LocalOrthogonalRouter r(cfg);
      r.AddBlock({1, {0.0, 0.0, 60.0, 40.0}, {{1, 0.5, 1.0, kDown}}});
      r.AddBlock({2, {0.0005, 40.0, 60.0005, 80.0}, {{1, 0.5, 0.0, kUp}}});
      r.AddConnector({1, 1, 1, 2, 1});
      r.RouteAllParallel(1);
      const Route& rt = r.route(1);
      CHECK(rt.status == Status::kDisplayOnly);
      CHECK(rt.points.size() == 2);
      CHECK(std::hypot(rt.points[1].x - rt.points[0].x,
                       rt.points[1].y - rt.points[0].y) > 1e-4);
    }
  }
}

void TestTightCorridorNudgeAndDetour() {
  auto add_cascade = [](LocalOrthogonalRouter* r) {
    r->AddBlock({9, {0.0, 0.0, 90.0, 50.0}, {{200, 1.0, 0.5, kRight}}});
    r->AddBlock({3, {0.0, 80.0, 90.0, 130.0}, {{200, 1.0, 0.5, kRight}}});
    r->AddBlock({8, {0.0, 160.0, 90.0, 210.0}, {{200, 1.0, 0.5, kRight}}});
    r->AddBlock({10,
                 {270.0, 150.0, 360.0, 230.0},
                 {{100, 0.0, 0.33, kLeft}, {101, 0.0, 0.67, kLeft}}});
    r->AddBlock({11, {270.0, 240.0, 360.0, 290.0}, {{100, 0.0, 0.5, kLeft}}});
    r->AddBlock({12, {270.0, 320.0, 360.0, 370.0}, {{100, 0.0, 0.5, kLeft}}});
    r->AddConnector({1, 9, 200, 10, 100});
    r->AddConnector({2, 3, 200, 10, 101});
    r->AddConnector({3, 8, 200, 11, 100});
    r->AddConnector({4, 8, 200, 12, 100});
  };

  auto check_no_overlap_and_min_gap = [](const char* label, const Route& r1,
                                         const Route& r2, double min_vert_gap) {
    if (r1.status != Status::kValid || r2.status != Status::kValid) {
      throw std::runtime_error(std::string(label) + ": invalid status");
    }
    for (std::size_t i = 1; i < r1.points.size(); ++i) {
      const Point a0 = r1.points[i - 1];
      const Point a1 = r1.points[i];
      for (std::size_t j = 1; j < r2.points.size(); ++j) {
        const Point b0 = r2.points[j - 1];
        const Point b1 = r2.points[j];
        if (a0.x == a1.x && b0.x == b1.x) {
          const double y0 =
              std::max(std::min(a0.y, a1.y), std::min(b0.y, b1.y));
          const double y1 =
              std::min(std::max(a0.y, a1.y), std::max(b0.y, b1.y));
          if (y1 - y0 > 1e-3 && std::abs(a0.x - b0.x) < min_vert_gap - 1e-6) {
            throw std::runtime_error(
                std::string(label) +
                ": vert gap=" + std::to_string(std::abs(a0.x - b0.x)) + " < " +
                std::to_string(min_vert_gap) + " (x1=" + std::to_string(a0.x) +
                ", x2=" + std::to_string(b0.x) + ", y=[" + std::to_string(y0) +
                "," + std::to_string(y1) + "])");
          }
        } else if (a0.y == a1.y && b0.y == b1.y) {
          const double x0 =
              std::max(std::min(a0.x, a1.x), std::min(b0.x, b1.x));
          const double x1 =
              std::min(std::max(a0.x, a1.x), std::max(b0.x, b1.x));
          if (x1 - x0 > 1e-3 && std::abs(a0.y - b0.y) <= 1e-3) {
            throw std::runtime_error(std::string(label) + ": horiz overlap");
          }
        }
      }
    }
  };

  Config cfg;
  cfg.min_dst_stub = 10.0;

  // (a) B10 at (378, 234, 468, 314) -> g = 18 corridor beside B11:
  //     tight-clearance nudging separates conn 1 & 2 with >= 4px vertical gap.
  {
    LocalOrthogonalRouter r(cfg);
    add_cascade(&r);
    r.MoveBlocksBatch({{10, {378.0, 234.0, 468.0, 314.0}}});
    r.RouteAllParallel(1);
    check_no_overlap_and_min_gap("a_cold", r.route(1), r.route(2), 4.0);
  }
  {
    LocalOrthogonalRouter r(cfg);
    add_cascade(&r);
    r.RouteAllParallel(1);
    r.MoveBlocksBatch({{10, {378.0, 234.0, 468.0, 314.0}}});
    r.RerouteAffected({10});
    check_no_overlap_and_min_gap("a_inc", r.route(1), r.route(2), 4.0);
  }

  // (b) B10 at (374, 234, 464, 314) -> g = 14 corridor beside B11:
  //     cannot fit two 4px-spaced wires inside g=14 with min_dst_stub=10,
  //     so one wire detours cleanly with zero collinear overlap.
  {
    LocalOrthogonalRouter r(cfg);
    add_cascade(&r);
    r.MoveBlocksBatch({{10, {374.0, 234.0, 464.0, 314.0}}});
    r.RouteAllParallel(1);
    check_no_overlap_and_min_gap("b_cold", r.route(1), r.route(2), 1.0);
  }
  {
    LocalOrthogonalRouter r(cfg);
    add_cascade(&r);
    r.RouteAllParallel(1);
    r.MoveBlocksBatch({{10, {374.0, 234.0, 464.0, 314.0}}});
    r.RerouteAffected({10}, /*settled=*/true);
    check_no_overlap_and_min_gap("b_inc", r.route(1), r.route(2), 1.0);
  }

  // (c1) 3-wire unseparable cluster in an 18px corridor (tight width 5.95px):
  //      after Wire 3 detours left of B5 to reach B6 below, the remaining 2
  //      wires inside the corridor are re-nudged apart by >= 4.0px.
  {
    LocalOrthogonalRouter r(cfg);
    r.AddBlock({1, {0.0, 0.0, 90.0, 40.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {0.0, 60.0, 90.0, 100.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({3, {0.0, 120.0, 90.0, 160.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({4,
                {300.0, 220.0, 390.0, 310.0},
                {{100, 0.0, 0.33, kLeft}, {101, 0.0, 0.67, kLeft}}});
    r.AddBlock({6, {300.0, 340.0, 390.0, 380.0}, {{100, 0.0, 0.5, kLeft}}});
    r.AddBlock({5, {192.0, 200.0, 282.0, 320.0}, {}});
    r.AddConnector({1, 1, 200, 4, 100});
    r.AddConnector({2, 2, 200, 4, 101});
    r.AddConnector({3, 3, 200, 6, 100});
    r.RouteAllParallel(1);
    check_no_overlap_and_min_gap("c1_12", r.route(1), r.route(2), 4.0);
    check_no_overlap_and_min_gap("c1_13", r.route(1), r.route(3), 4.0);
    check_no_overlap_and_min_gap("c1_23", r.route(2), r.route(3), 4.0);
  }

  // (c2) 3 kLeft-only wires trapped in a 16px bottleneck (tight [286.05, 290]):
  //      graceful fallback separates them by ~0.99px instead of 0px overlap.
  {
    LocalOrthogonalRouter r(cfg);
    r.AddBlock({1, {0.0, 0.0, 90.0, 40.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {0.0, 60.0, 90.0, 100.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({3, {0.0, 120.0, 90.0, 160.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({4,
                {300.0, 220.0, 390.0, 310.0},
                {{100, 0.0, 0.25, kLeft},
                 {101, 0.0, 0.50, kLeft},
                 {102, 0.0, 0.75, kLeft}}});
    r.AddBlock({5, {194.0, 200.0, 284.0, 320.0}, {}});
    r.AddConnector({1, 1, 200, 4, 100});
    r.AddConnector({2, 2, 200, 4, 101});
    r.AddConnector({3, 3, 200, 4, 102});
    r.RouteAllParallel(1);
    check_no_overlap_and_min_gap("c2_12", r.route(1), r.route(2), 0.9);
    check_no_overlap_and_min_gap("c2_13", r.route(1), r.route(3), 0.9);
    check_no_overlap_and_min_gap("c2_23", r.route(2), r.route(3), 0.9);
  }

  // (d) Tight-nudged wire keeps kValid and user_modified on MoveRouteSegment
  //     and block translation reuse.
  {
    LocalOrthogonalRouter r(cfg);
    add_cascade(&r);
    r.MoveBlocksBatch({{10, {378.0, 234.0, 468.0, 314.0}}});
    r.RouteAllParallel(1);
    const Route& before = r.route(2);
    CHECK(before.status == Status::kValid && before.points.size() >= 4);
    const double mid_x = before.points[1].x;
    CHECK(mid_x < 367.0);
    CHECK(r.MoveRouteSegment(2, 1, mid_x + 0.5));
    CHECK(r.route(2).status == Status::kValid);
    CHECK(r.route(2).user_modified);
    // Shifting B3, B10, and B11 together preserves the tight hand-modified
    // route as kValid + user_modified via translation reuse.
    r.MoveBlocksBatch({{3, {0.0, 85.0, 90.0, 135.0}},
                       {10, {378.0, 239.0, 468.0, 319.0}},
                       {11, {270.0, 245.0, 360.0, 295.0}}});
    r.RerouteAffected({3, 10, 11});
    CHECK(r.route(2).status == Status::kValid);
    CHECK(r.route(2).user_modified);
  }

  // (e) Multiple distinct-net parallel wires genuinely overlapping in Y inside
  //     narrow corridors (gap = 18 / 22) with min_dst_stub = 16.0 and
  //     pin_stub = 20.0 must remain valid, separate, and free of reverse hooks.
  for (double gap : {18.0, 22.0}) {
    Config wide_stub_cfg;
    wide_stub_cfg.buffer = 8.0;
    wide_stub_cfg.pin_stub = 20.0;
    wide_stub_cfg.min_dst_stub = 16.0;
    LocalOrthogonalRouter r(wide_stub_cfg);
    // Both wires cross y in [65, 90] vertically inside [80, 80 + gap], while
    // src1/src2 both overlap dst in Y so FacingBlockGap evaluates symmetrically.
    r.AddBlock({1, {0.0, 0.0, 80.0, 40.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {0.0, 45.0, 80.0, 85.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({3,
                {80.0 + gap, 10.0, 160.0 + gap, 130.0},
                {{100, 0.0, 2.0 / 3.0, kLeft}, {101, 0.0, 0.875, kLeft}}});
    r.AddConnector({1, 1, 200, 3, 100});
    r.AddConnector({2, 2, 200, 3, 101});
    r.RouteAllParallel(1);
    check_no_overlap_and_min_gap(
        gap < 20.0 ? "narrow_2wire_18" : "narrow_2wire_22", r.route(1), r.route(2),
        gap >= 20.0 ? 4.0 : 0.5);
    for (Id cid : {Id{1}, Id{2}}) {
      const Route& rt = r.route(cid);
      CHECK(rt.status == Status::kValid);
      for (std::size_t k = 0; k < rt.points.size(); ++k) {
        CHECK(rt.points[k].x >= 80.0 - 1e-6 &&
              rt.points[k].x <= 80.0 + gap + 1e-6);
        if (k > 0) {
          // Every horizontal step moves forward from src -> dst (no reverse hook).
          CHECK(rt.points[k].x >= rt.points[k - 1].x - 1e-6);
        }
      }
    }
  }
}

void VerifyNoBlockOverlap(const std::vector<std::pair<Id, Rect>>& rects) {
  for (std::size_t i = 0; i < rects.size(); ++i) {
    const Rect& a = rects[i].second;
    CHECK(a.l < a.r && a.t < a.b);
    for (std::size_t j = i + 1; j < rects.size(); ++j) {
      const Rect& b = rects[j].second;
      const bool sep = a.r <= b.l + 1e-6 || b.r <= a.l + 1e-6 ||
                       a.b <= b.t + 1e-6 || b.b <= a.t + 1e-6;
      CHECK(sep);
    }
  }
}

std::unordered_map<Id, Rect> ToRectMap(
    const std::vector<std::pair<Id, Rect>>& rects) {
  std::unordered_map<Id, Rect> out;
  for (const auto& kv : rects) {
    out.emplace(kv.first, kv.second);
  }
  return out;
}

void TestLayeredLayoutFeedbackAndFlipped() {
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {500, 400, 560, 440}, {{1, 1.0, 0.5, kRight}}};  // Setpoint
  blocks[2] = {2, {50, 50, 100, 100}, {{1, 0.0, 0.25, kLeft}, {2, 0.0, 0.75, kLeft}, {3, 1.0, 0.5, kRight}}};  // Sum
  blocks[3] = {3, {300, 10, 380, 70}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};  // Controller
  blocks[4] = {4, {10, 300, 90, 360}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};  // Plant
  blocks[5] = {5, {220, 220, 300, 270}, {{1, 1.0, 0.5, kRight}, {2, 0.0, 0.5, kLeft}}};  // Flipped Sensor

  std::unordered_map<Id, Conn> conns;
  conns[10] = {10, 1, 1, 2, 1};
  conns[11] = {11, 2, 3, 3, 1};
  conns[12] = {12, 3, 2, 4, 1};
  conns[13] = {13, 4, 2, 5, 1};  // enters sensor right pin
  conns[14] = {14, 5, 2, 2, 2};  // leaves sensor left pin -> Sum bottom

  std::unordered_map<Id, BlockLayoutHint> hints;
  hints[1].pin_to_left_boundary = true;
  hints[5].is_flipped = true;

  const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints);
  CHECK(!res.skipped_due_to_budget);
  CHECK(res.block_rects.size() == 5);
  CHECK(res.feedback_edges_reversed >= 1);
  VerifyNoBlockOverlap(res.block_rects);

  const auto rmap = ToRectMap(res.block_rects);
  CHECK(rmap.at(1).r <= rmap.at(2).l);
  CHECK(rmap.at(2).r <= rmap.at(3).l);
  CHECK(rmap.at(3).r <= rmap.at(4).l);
  // Flipped feedback node should sit below the main forward chain.
  const double main_top = std::max({rmap.at(2).t, rmap.at(3).t, rmap.at(4).t});
  CHECK(rmap.at(5).t >= main_top);
}

void TestLayeredLayoutSourcePullAndLeftPin() {
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {0, 0, 60, 40}, {{1, 1.0, 0.5, kRight}}};  // Inport (left boundary)
  blocks[2] = {2, {0, 80, 60, 120}, {{1, 1.0, 0.5, kRight}}};  // Constant (should pull right)
  blocks[3] = {3, {120, 0, 180, 40}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[4] = {4, {240, 0, 300, 40}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[5] = {5, {360, 0, 420, 60}, {{1, 0.0, 0.3, kLeft}, {2, 0.0, 0.7, kLeft}, {3, 1.0, 0.5, kRight}}};

  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 1, 1, 3, 1};
  conns[2] = {2, 3, 2, 4, 1};
  conns[3] = {3, 4, 2, 5, 1};
  conns[4] = {4, 2, 1, 5, 2};  // Constant feeds deep layer block 5

  std::unordered_map<Id, BlockLayoutHint> hints;
  hints[1].pin_to_left_boundary = true;

  LayoutConfig cfg;
  cfg.pull_sources_right = true;
  const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints, cfg);
  VerifyNoBlockOverlap(res.block_rects);
  const auto rmap = ToRectMap(res.block_rects);
  // Block 1 stays at layer 0 (left of block 3); block 2 pulls right to layer of block 4.
  CHECK(rmap.at(1).r < rmap.at(3).l);
  CHECK(rmap.at(2).l > rmap.at(3).r);
  CHECK(std::abs(rmap.at(2).l - rmap.at(4).l) < 1e-3);
  CHECK(rmap.at(2).r < rmap.at(5).l);
}

void TestLayeredLayoutSelfLoopAndLocked() {
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {0, 0, 80, 50}, {{1, 1.0, 0.5, kRight}, {2, 0.0, 0.5, kLeft}}};
  blocks[2] = {2, {0, 100, 80, 150}, {{1, 0.0, 0.5, kLeft}}};
  blocks[3] = {3, {20, 20, 120, 80}, {}};  // Locked obstacle right in the middle

  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 1, 1, 1, 2};  // self-loop on block 1
  conns[2] = {2, 1, 1, 2, 1};

  std::unordered_map<Id, BlockLayoutHint> hints;
  hints[3].locked = true;
  hints[1].label_bottom_pad = 16.0;

  LayoutConfig cfg;
  cfg.self_loop_headroom = 24.0;
  const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints, cfg);
  CHECK(res.block_rects.size() == 2);  // Locked block excluded.
  VerifyNoBlockOverlap(res.block_rects);
  const Rect& locked_r = blocks[3].rect;
  for (const auto& kv : res.block_rects) {
    CHECK(!kv.second.Intersects(locked_r));
  }
}

void TestLayeredLayoutUniqueNetKeyCorridor() {
  auto measure_gap = [](bool distinct_nets) {
    std::unordered_map<Id, Block> blocks;
    std::vector<Pin> src_pins;
    std::vector<Pin> dst_pins;
    for (int i = 0; i < 8; ++i) {
      const double y = (static_cast<double>(i) + 0.5) / 8.0;
      src_pins.push_back({static_cast<Id>(10 + i), 1.0, y, kRight});
      dst_pins.push_back({static_cast<Id>(20 + i), 0.0, y, kLeft});
    }
    blocks[1] = {1, {0, 0, 80, 200}, src_pins};
    blocks[2] = {2, {200, 0, 280, 200}, dst_pins};
    std::unordered_map<Id, Conn> conns;
    for (int i = 0; i < 8; ++i) {
      const Id sp = distinct_nets ? static_cast<Id>(10 + i) : 10u;
      const Id dp = distinct_nets ? static_cast<Id>(20 + (7 - i))
                                  : static_cast<Id>(20 + i);
      conns[static_cast<Id>(100 + i)] = {
          static_cast<Id>(100 + i), 1, sp, 2, dp};
    }
    LayoutConfig cfg;
    cfg.base_col_gap = 60.0;
    cfg.wire_channel_step = 12.0;
    cfg.max_col_gap = 360.0;
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, {}, cfg);
    const auto rmap = ToRectMap(res.block_rects);
    return rmap.at(2).l - rmap.at(1).r;
  };
  const double shared_gap = measure_gap(false);
  const double distinct_gap = measure_gap(true);
  CHECK(shared_gap >= 60.0 && shared_gap < distinct_gap);
  // 8 distinct nets align 1 pair horizontally via port relaxation, leaving 7
  // concurrent vertical tracks (gap ~132 px, rounded to 130 px on 5 px grid).
  CHECK(distinct_gap >= 125.0);
}

void TestLayeredLayoutPortCrossingReduction() {
  std::unordered_map<Id, Block> blocks;
  // Multi-port block on left with pins top(0.2) and bottom(0.8),
  // connected to two blocks whose IDs are ordered opposite to ports.
  blocks[1] = {1,
               {0, 0, 80, 80},
               {{1, 1.0, 0.2, kRight}, {2, 1.0, 0.8, kRight}}};
  blocks[2] = {2, {200, 300, 280, 360}, {{1, 0.0, 0.5, kLeft}}};  // ID 2 wired to bottom port!
  blocks[3] = {3, {200, 10, 280, 70}, {{1, 0.0, 0.5, kLeft}}};    // ID 3 wired to top port!
  std::unordered_map<Id, Conn> conns;
  conns[10] = {10, 1, 1, 3, 1};
  conns[11] = {11, 1, 2, 2, 1};

  const LayoutResult res = ComputeLayeredLayout(blocks, conns, {});
  VerifyNoBlockOverlap(res.block_rects);
  CHECK(res.crossings_before >= 1);
  CHECK(res.crossings_after == 0);
  const auto rmap = ToRectMap(res.block_rects);
  // Block 3 (wired to top pin) must sit above Block 2 (wired to bottom pin).
  CHECK(rmap.at(3).b < rmap.at(2).t);
}

void TestLayeredLayoutAreaGroupingAndFallback() {
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {0, 0, 60, 40}, {{1, 1.0, 0.5, kRight}}};
  blocks[2] = {2, {300, 300, 360, 340}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[3] = {3, {10, 400, 70, 440}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[4] = {4, {400, 10, 460, 50}, {{1, 0.0, 0.5, kLeft}}};
  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 1, 1, 2, 1};
  conns[2] = {2, 2, 2, 3, 1};
  conns[3] = {3, 3, 2, 4, 1};

  std::unordered_map<Id, BlockLayoutHint> hints;
  hints[1].area_id = 50;
  hints[2].area_id = 50;
  hints[3].area_id = 51;
  hints[4].area_id = 51;

  LayoutConfig cfg;
  cfg.respect_areas = true;
  const LayoutResult grouped = ComputeLayeredLayout(blocks, conns, hints, cfg);
  VerifyNoBlockOverlap(grouped.block_rects);
  CHECK(grouped.area_rects.size() == 2);
  const auto rmap = ToRectMap(grouped.block_rects);
  const auto amap = ToRectMap(grouped.area_rects);
  CHECK(!amap.at(50).Intersects(amap.at(51)));
  for (Id bid : {1u, 2u}) {
    const Rect& br = rmap.at(bid);
    const Rect& ar = amap.at(50);
    CHECK(ar.l <= br.l && ar.t <= br.t && ar.r >= br.r && ar.b >= br.b);
  }
  for (Id bid : {3u, 4u}) {
    const Rect& br = rmap.at(bid);
    const Rect& ar = amap.at(51);
    CHECK(ar.l <= br.l && ar.t <= br.t && ar.r >= br.r && ar.b >= br.b);
  }

  cfg.respect_areas = false;
  const LayoutResult flat = ComputeLayeredLayout(blocks, conns, hints, cfg);
  CHECK(flat.area_rects.empty());
  VerifyNoBlockOverlap(flat.block_rects);
}

void TestLayeredLayoutDeterminismAndBudget() {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> pos_dist(0.0, 2000.0);
  const Id kCount = 500;
  for (Id i = 1; i <= kCount; ++i) {
    const double x = pos_dist(rng);
    const double y = pos_dist(rng);
    blocks[i] = {i,
                 {x, y, x + 80.0, y + 40.0},
                 {{1, 0.0, 0.35, kLeft},
                  {2, 0.0, 0.7, kLeft},
                  {3, 1.0, 0.5, kRight}}};
  }
  Id cid = 1;
  for (Id i = 1; i < kCount; ++i) {
    conns[cid++] = {cid, i, 3, i + 1, 1};
    if (i + 7 <= kCount && (i % 5 == 0)) {
      conns[cid++] = {cid, i, 3, i + 7, 2};
    }
    if (i > 12 && (i % 19 == 0)) {
      conns[cid++] = {cid, i, 3, i - 6, 2};  // periodic feedback edge
    }
  }

  LayoutConfig cfg;
  const LayoutResult r1 = ComputeLayeredLayout(blocks, conns, {}, cfg);
  const LayoutResult r2 = ComputeLayeredLayout(blocks, conns, {}, cfg);
  CHECK(!r1.skipped_due_to_budget);
  CHECK(r1.block_rects.size() == kCount);
  CHECK(r1.block_rects.size() == r2.block_rects.size());
  for (std::size_t i = 0; i < r1.block_rects.size(); ++i) {
    CHECK(r1.block_rects[i].first == r2.block_rects[i].first);
    CHECK(r1.block_rects[i].second.l == r2.block_rects[i].second.l);
    CHECK(r1.block_rects[i].second.t == r2.block_rects[i].second.t);
    CHECK(r1.block_rects[i].second.r == r2.block_rects[i].second.r);
    CHECK(r1.block_rects[i].second.b == r2.block_rects[i].second.b);
  }
  VerifyNoBlockOverlap(r1.block_rects);

  cfg.max_total_nodes_budget = 50;
  const LayoutResult budget_hit = ComputeLayeredLayout(blocks, conns, {}, cfg);
  CHECK(budget_hit.skipped_due_to_budget);
  CHECK(budget_hit.block_rects.empty());
}

void TestRouteAllResetAndAsyncLayoutBatch() {
  Config cfg;
  LocalOrthogonalRouter sync_r(cfg);
  sync_r.AddBlock({1, {0, 0, 80, 40}, {{1, 1.0, 0.5, kRight}}});
  sync_r.AddBlock({2, {200, 0, 280, 40}, {{1, 0.0, 0.5, kLeft}}});
  sync_r.AddConnector({1, 1, 1, 2, 1});
  sync_r.RouteAllParallel(1);
  Route manual = sync_r.route(1);
  manual.user_modified = true;
  manual.points = {{80, 20}, {140, 20}, {140, 90}, {200, 90}, {200, 20}};
  manual.points = {{80, 20}, {140, 20}, {140, 80}, {200, 80}, {200, 20}};
  // Restore valid orthogonal detour with user_modified = true.
  manual.points = {{80, 20}, {140, 20}, {140, 80}, {190, 80}, {190, 20}, {200, 20}};
  sync_r.RestoreRoute(1, manual);
  CHECK(sync_r.route(1).user_modified);

  // Default RouteAllParallel(1) preserves manual route; reset=true clears it cleanly.
  sync_r.RouteAllParallel(1, false);
  CHECK(sync_r.route(1).user_modified);
  sync_r.RouteAllParallel(1, true);
  CHECK(!sync_r.route(1).user_modified);
  CHECK(sync_r.route(1).status == Status::kValid);
  CHECK(sync_r.route(1).points.size() == 2);

  // AsyncLocalRouter::ApplyLayoutBatch atomically commits moves + routes.
  AsyncLocalRouter async_r(sync_r);
  LocalOrthogonalRouter scratch = async_r.view().Clone();
  std::vector<std::pair<Id, Rect>> new_moves = {
      {1, {0, 100, 80, 140}},
      {2, {220, 100, 300, 140}},
  };
  scratch.MoveBlocksBatch(new_moves);
  scratch.RouteAllParallel(1, true);
  std::vector<std::pair<Id, Route>> new_routes;
  for (const auto& kv : scratch.all_routes()) {
    new_routes.push_back(kv);
  }
  async_r.ApplyLayoutBatch(new_moves, new_routes);
  CHECK(async_r.view().block(1).rect.t == 100.0);
  CHECK(async_r.view().route(1).status == Status::kValid);
  CHECK(async_r.view().route(1).points.front().y == 120.0);
  // Worker must drain cleanly with zero unexpected kPending churn.
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  async_r.Poll(64);
  CHECK(async_r.view().route(1).status == Status::kValid);
  CHECK(async_r.view().route(1).points.front().y == 120.0);
}

void TestLayeredLayoutSharedNetDummiesAndGlobalBus() {
  // 2,000-block multi-layer graph with 3 high-fanout global nets (fanout >= 20,
  // span > 3 layers) plus multi-layer shared fanouts. Compare V2 per-edge
  // dummies vs V3-A shared NetKey dummies + peripheral bus bypass.
  const Id kBlocks = 2000;
  const std::size_t kLayers = 20;
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  blocks.reserve(kBlocks);

  std::vector<Pin> src_pins;
  src_pins.push_back({1, 1.0, 0.5, kRight});
  for (Id i = 1; i <= kBlocks; ++i) {
    blocks[i] = {i,
                 {0.0, 0.0, 70.0, 36.0},
                 {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  }

  Id cid = 1;
  // Chain forward edges across 20 layers (100 blocks per layer).
  for (std::size_t l = 0; l + 1 < kLayers; ++l) {
    for (std::size_t r = 0; r < 100; ++r) {
      const Id u = static_cast<Id>(l * 100 + r + 1);
      const Id v = static_cast<Id>((l + 1) * 100 + r + 1);
      conns[cid] = {cid, u, 2, v, 1};
      ++cid;
    }
  }
  // 3 global high-fanout nets from layer 0 to layer 10..19 (fanout = 25 each).
  for (int g = 0; g < 3; ++g) {
    const Id src = static_cast<Id>(1 + g);
    for (int k = 0; k < 25; ++k) {
      const std::size_t target_layer = 10 + static_cast<std::size_t>(k % 10);
      const Id dst = static_cast<Id>(target_layer * 100 + 10 + g * 20 + k % 15);
      conns[cid] = {cid, src, 2, dst, 1};
      ++cid;
    }
  }
  // Multi-layer non-global fanouts (fanout = 8, span > 3) to test shared dummies.
  for (int s = 0; s < 10; ++s) {
    const Id src = static_cast<Id>(20 + s);
    for (int k = 0; k < 8; ++k) {
      const std::size_t target_layer = 5 + static_cast<std::size_t>(k % 12);
      const Id dst = static_cast<Id>(target_layer * 100 + 40 + s + k);
      conns[cid] = {cid, src, 2, dst, 1};
      ++cid;
    }
  }

  LayoutConfig v2_cfg;
  v2_cfg.enable_shared_net_dummies = false;
  v2_cfg.global_net_fanout_threshold = 0;
  v2_cfg.max_total_nodes_budget = 60000;
  const LayoutResult v2_res = ComputeLayeredLayout(blocks, conns, {}, v2_cfg);
  CHECK(!v2_res.skipped_due_to_budget);

  LayoutConfig v3_cfg;
  v3_cfg.enable_shared_net_dummies = true;
  v3_cfg.global_net_fanout_threshold = 15;
  v3_cfg.max_total_nodes_budget = 60000;
  const LayoutResult v3_res = ComputeLayeredLayout(blocks, conns, {}, v3_cfg);
  CHECK(!v3_res.skipped_due_to_budget);
  CHECK(v3_res.global_bus_net_count >= 3);
  CHECK(v3_res.dummy_node_count * 100 <= v2_res.dummy_node_count * 70);
  VerifyNoBlockOverlap(v3_res.block_rects);
}

void TestLayeredLayoutCorridorRoutingZeroCollision() {
  std::unordered_map<Id, Block> blocks;
  // Multi-layer heterogeneous DAG with T-junction fanout & long skip edge.
  blocks[1] = {1, {200, 300, 280, 350}, {{10, 1.0, 0.3, kRight}, {11, 1.0, 0.7, kRight}}};
  blocks[2] = {2, {40, 20, 130, 85}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[3] = {3, {80, 120, 160, 175}, {{1, 0.0, 0.25, kLeft}, {2, 0.0, 0.75, kLeft}, {3, 1.0, 0.5, kRight}}};
  blocks[4] = {4, {10, 200, 110, 265}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[5] = {5, {300, 10, 390, 90}, {{1, 0.0, 0.25, kLeft}, {2, 0.0, 0.5, kLeft}, {3, 0.0, 0.75, kLeft}}};

  std::unordered_map<Id, Conn> conns;
  conns[101] = {101, 1, 10, 2, 1};
  conns[102] = {102, 1, 10, 3, 1};  // Shared fanout net (1, 10)
  conns[103] = {103, 1, 11, 3, 2};  // Distinct net in corridor 0
  conns[104] = {104, 2, 2, 5, 1};
  conns[105] = {105, 3, 3, 4, 1};
  conns[106] = {106, 4, 2, 5, 2};
  conns[107] = {107, 1, 11, 5, 3};  // Skip edge from layer 0 -> layer 3

  Config rcfg;
  rcfg.buffer = 8.0;
  rcfg.pin_stub = 14.0;
  rcfg.min_dst_stub = 10.0;
  rcfg.enable_channel_nudging = true;

  LayoutConfig lcfg;
  lcfg.corridor_end_clearance =
      std::max({rcfg.pin_stub, rcfg.min_dst_stub, rcfg.buffer});
  lcfg.obstacle_buffer = rcfg.buffer;

  const LayoutResult lres = ComputeLayeredLayout(blocks, conns, {}, lcfg);
  CHECK(!lres.skipped_due_to_budget);
  CHECK(lres.fallback_route_conns.empty());
  CHECK(lres.layered_routes.size() == conns.size());
  VerifyNoBlockOverlap(lres.block_rects);

  LocalOrthogonalRouter router(rcfg);
  for (const auto& entry : blocks) {
    router.AddBlock(entry.second);
  }
  for (const auto& entry : conns) {
    router.AddConnector(entry.second);
  }
  router.MoveBlocksBatch(lres.block_rects);
  const std::vector<Id> rejected =
      router.ApplyLayeredRoutesBatch(lres.layered_routes);
  CHECK(rejected.empty());

  for (const auto& entry : conns) {
    const Route& r = router.route(entry.first);
    CHECK(r.status == Status::kValid);
    CHECK(r.method == RouteMethod::kLayered);
    CHECK(!r.user_modified);
  }

  // Subsequent interactive drag of a block must incrementally reroute adjacent
  // kLayered routes cleanly.
  Rect b3 = router.block(3).rect;
  router.MoveBlocksBatch({{3, {b3.l, b3.t + 30.0, b3.r, b3.b + 30.0}}});
  const std::vector<Id> affected = router.RerouteAffected({3}, /*settled=*/true);
  CHECK(!affected.empty());
  CHECK(router.route(102).status == Status::kValid);
  CHECK(router.route(105).status == Status::kValid);
}

void TestLayeredLayoutScale10kCorridorSpeed() {
  constexpr Id kCount = 10000;
  constexpr std::size_t kCols = 50;
  constexpr std::size_t kRows = 200;
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  blocks.reserve(kCount);
  conns.reserve(20000);

  for (Id id = 1; id <= kCount; ++id) {
    const std::size_t c = (id - 1) / kRows;
    const std::size_t r = (id - 1) % kRows;
    const double x = static_cast<double>((c * 7 + r * 3) % kCols) * 180.0;
    const double y = static_cast<double>((r * 13 + c) % kRows) * 70.0;
    blocks.emplace(
        id,
        Block{id,
              {x, y, x + 76.0, y + 40.0},
              {{1, 0.0, 0.25, kLeft},
               {2, 0.0, 0.75, kLeft},
               {3, 1.0, 0.5, kRight}}});
  }

  Id cid = 1;
  for (std::size_t c = 0; c + 1 < kCols; ++c) {
    for (std::size_t r = 0; r < kRows; ++r) {
      const Id u = static_cast<Id>(c * kRows + r + 1);
      const Id v1 = static_cast<Id>((c + 1) * kRows + r + 1);
      const Id v2 = static_cast<Id>((c + 1) * kRows + ((r + 1) % kRows) + 1);
      conns.emplace(cid, Conn{cid, u, 3, v1, 1});
      ++cid;
      conns.emplace(cid, Conn{cid, u, 3, v2, 2});
      ++cid;
    }
  }
  // Add 3 high-fanout global clock nets.
  for (int g = 0; g < 3; ++g) {
    const Id src = static_cast<Id>(1 + g);
    for (int k = 0; k < 20; ++k) {
      const std::size_t c = 10 + static_cast<std::size_t>(k * 2);
      const Id dst = static_cast<Id>(c * kRows + 50 + g * 5);
      conns.emplace(cid, Conn{cid, src, 3, dst, 1});
      ++cid;
    }
  }

  Config rcfg;
  rcfg.buffer = 8.0;
  rcfg.pin_stub = 14.0;
  rcfg.min_dst_stub = 10.0;
  rcfg.enable_channel_nudging = true;

  LayoutConfig lcfg;
  lcfg.corridor_end_clearance = 14.0;
  lcfg.obstacle_buffer = 8.0;

  const auto t0 = std::chrono::steady_clock::now();
  const LayoutResult lres = ComputeLayeredLayout(blocks, conns, {}, lcfg);
  const auto t1 = std::chrono::steady_clock::now();
  CHECK(!lres.skipped_due_to_budget);

  LocalOrthogonalRouter router(rcfg);
  for (const auto& entry : blocks) {
    router.AddBlock(entry.second);
  }
  for (const auto& entry : conns) {
    router.AddConnector(entry.second);
  }
  const auto t2 = std::chrono::steady_clock::now();
  router.MoveBlocksBatch(lres.block_rects);
  const std::vector<Id> rejected =
      router.ApplyLayeredRoutesBatch(lres.layered_routes);
  std::vector<Id> fb = lres.fallback_route_conns;
  fb.insert(fb.end(), rejected.begin(), rejected.end());
  std::sort(fb.begin(), fb.end());
  fb.erase(std::unique(fb.begin(), fb.end()), fb.end());
  if (!fb.empty()) {
    router.AutoRouteConnectors(fb);
  }
  const auto t3 = std::chrono::steady_clock::now();

  const double layout_ms =
      std::chrono::duration<double, std::milli>(t1 - t0).count();
  const double apply_ms =
      std::chrono::duration<double, std::milli>(t3 - t2).count();
  std::cout << "  [10k V3-A] blocks=" << blocks.size()
            << " conns=" << conns.size()
            << " dummies=" << lres.dummy_node_count
            << " global_bus=" << lres.global_bus_net_count
            << " layered=" << lres.layered_routes.size()
            << " rejected=" << rejected.size()
            << " fallback=" << fb.size()
            << " layout_ms=" << layout_ms
            << " apply_ms=" << apply_ms
            << " total_ms=" << (layout_ms + apply_ms) << "\n";

  CHECK(rejected.size() * 20 <= lres.layered_routes.size() + 1);
  for (const auto& entry : conns) {
    CHECK(router.route(entry.first).status == Status::kValid);
  }
}

void TestAsyncLayeredLayoutZeroCloneAndUndo() {
  Config rcfg;
  rcfg.buffer = 8.0;
  rcfg.pin_stub = 14.0;
  rcfg.min_dst_stub = 10.0;
  rcfg.enable_channel_nudging = true;

  LocalOrthogonalRouter init(rcfg);
  init.AddBlock({1, {120, 200, 190, 240}, {{1, 1.0, 0.5, kRight}}});
  init.AddBlock({2, {20, 20, 90, 60}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}});
  init.AddBlock({3, {260, 40, 330, 80}, {{1, 0.0, 0.5, kLeft}}});
  init.AddConnector({10, 1, 1, 2, 1});
  init.AddConnector({11, 2, 2, 3, 1});
  init.RouteAllParallel(1);

  AsyncLocalRouter async_r(init);
  const LayoutResult lres = ComputeLayeredLayout(
      async_r.view().all_blocks(), async_r.view().all_conns(), {});
  CHECK(!lres.skipped_due_to_budget);

  // Test pin flip + move + route in 3-arg ApplyLayoutBatch and
  // ApplyLayeredLayoutAndFallback.
  const std::vector<Id> finalized = async_r.ApplyLayeredLayoutAndFallback(
      lres.block_rects, {}, lres.layered_routes, lres.fallback_route_conns);
  CHECK(finalized.size() == 2);
  CHECK(async_r.PendingCount() == 0);
  CHECK(async_r.view().route(10).status == Status::kValid);
  CHECK(async_r.view().route(10).method == RouteMethod::kLayered);
  CHECK(async_r.view().route(11).status == Status::kValid);
  CHECK(async_r.view().route(11).method == RouteMethod::kLayered);
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  async_r.Poll(64);
  CHECK(!async_r.NeedsPoll());

  // 3-arg ApplyLayoutBatch with horizontally flipped pins on block 2 must
  // validate matching flipped route endpoints cleanly with zero kPending churn.
  std::vector<Pin> flipped_pins = {
      {1, 1.0, 0.5, kRight},
      {2, 0.0, 0.5, kLeft},
  };
  Rect r1 = async_r.view().block(1).rect;
  Rect r2 = async_r.view().block(2).rect;
  Rect r3 = async_r.view().block(3).rect;
  // Place block 2 right of block 1 and left of block 3? Just verify direct
  // flipped endpoint alignment for conn 10 and 11 after pin update.
  std::vector<std::pair<Id, Rect>> custom_moves = {
      {1, {0, 0, 70, 40}},
      {2, {200, 0, 270, 40}},
      {3, {100, 0, 170, 40}},
  };
  Route r10;
  r10.status = Status::kValid;
  r10.points = {{70, 20}, {70, -20}, {270, -20}, {270, 20}};
  r10.points = {{70, 20}, {90, 20}, {90, -20}, {290, -20}, {290, 20}, {270, 20}};
  Route r11;
  r11.status = Status::kValid;
  r11.points = {{200, 20}, {190, 20}, {190, -40}, {85, -40}, {85, 20}, {100, 20}};
  async_r.ApplyLayoutBatch(
      custom_moves, {{2, flipped_pins}}, {{10, r10}, {11, r11}});
  CHECK(async_r.view().route(10).status == Status::kValid);
  CHECK(async_r.view().route(11).status == Status::kValid);
  std::this_thread::sleep_for(std::chrono::milliseconds(30));
  async_r.Poll(64);
  CHECK(async_r.view().route(10).status == Status::kValid);
  CHECK(async_r.view().route(11).status == Status::kValid);
  (void)r1;
  (void)r2;
  (void)r3;
}

void TestLayeredLayoutNetworkSimplexAuxChains() {
  // 1. N = 460 (< 2000 -> Network Simplex) with 16-layer trunk and 140
  //    3-stage auxiliary chains feeding deep layers.
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  Id next_bid = 1;
  Id next_cid = 1;

  const int kTrunkLen = 16;
  std::vector<Id> trunk_ids;
  for (int i = 0; i < kTrunkLen; ++i) {
    const Id bid = next_bid++;
    trunk_ids.push_back(bid);
    blocks[bid] = {bid, {0, 0, 70, 44}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    if (i > 0) {
      conns[next_cid] = {next_cid, trunk_ids[i - 1], 2, bid, 1};
      ++next_cid;
    }
  }
  hints[trunk_ids.front()].pin_to_left_boundary = true;

  // Add 148 * 3 = 444 aux chain blocks (total 460 blocks) feeding layers 11..15.
  for (int c = 0; c < 148; ++c) {
    const Id b0 = next_bid++;
    const Id b1 = next_bid++;
    const Id b2 = next_bid++;
    blocks[b0] = {b0, {0, 0, 60, 36}, {{2, 1.0, 0.5, kRight}}};
    blocks[b1] = {b1, {0, 0, 60, 36}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    blocks[b2] = {b2, {0, 0, 60, 36}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    const Id target_trunk = trunk_ids[11 + (c % 5)];
    conns[next_cid] = {next_cid, b0, 2, b1, 1};
    ++next_cid;
    conns[next_cid] = {next_cid, b1, 2, b2, 1};
    ++next_cid;
    conns[next_cid] = {next_cid, b2, 2, target_trunk, 1};
    ++next_cid;
  }
  CHECK(blocks.size() == 460);

  LayoutConfig cfg_lp;
  cfg_lp.enable_network_simplex_layering = false;
  const LayoutResult lp_res = ComputeLayeredLayout(blocks, conns, hints, cfg_lp);
  CHECK(!lp_res.skipped_due_to_budget);

  LayoutConfig cfg_ns;
  cfg_ns.enable_network_simplex_layering = true;
  const LayoutResult ns_res = ComputeLayeredLayout(blocks, conns, hints, cfg_ns);
  CHECK(!ns_res.skipped_due_to_budget);
  CHECK(ns_res.dummy_node_count * 2 <= lp_res.dummy_node_count);
  VerifyNoBlockOverlap(ns_res.block_rects);

  const auto rmap = ToRectMap(ns_res.block_rects);
  double min_x = rmap.at(trunk_ids.front()).l;
  for (const auto& kv : ns_res.block_rects) {
    min_x = std::min(min_x, kv.second.l);
  }
  // Left-pinned Inport remains strictly at column 0.
  CHECK(std::abs(rmap.at(trunk_ids.front()).l - min_x) < 25.0);

  // 2. N = 2200 (> 2000 -> reverse-topological right-push) auxiliary chain
  //    compaction verification.
  std::unordered_map<Id, Block> lg_blocks;
  std::unordered_map<Id, Conn> lg_conns;
  std::unordered_map<Id, BlockLayoutHint> lg_hints;
  Id lid = 1;
  Id lcid = 1;
  std::vector<Id> lg_trunk;
  for (int i = 0; i < 14; ++i) {
    const Id bid = lid++;
    lg_trunk.push_back(bid);
    lg_blocks[bid] = {bid, {0, 0, 70, 40}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    if (i > 0) {
      lg_conns[lcid] = {lcid, lg_trunk[i - 1], 2, bid, 1};
      ++lcid;
    }
  }
  lg_hints[lg_trunk.front()].pin_to_left_boundary = true;

  const Id aux0 = lid++;
  const Id aux1 = lid++;
  const Id aux2 = lid++;
  lg_blocks[aux0] = {aux0, {0, 0, 60, 36}, {{2, 1.0, 0.5, kRight}}};
  lg_blocks[aux1] = {aux1, {0, 0, 60, 36}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  lg_blocks[aux2] = {aux2, {0, 0, 60, 36}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  lg_conns[lcid] = {lcid, aux0, 2, aux1, 1};
  ++lcid;
  lg_conns[lcid] = {lcid, aux1, 2, aux2, 1};
  ++lcid;
  lg_conns[lcid] = {lcid, aux2, 2, lg_trunk[12], 1};
  ++lcid;

  while (lg_blocks.size() < 2200) {
    const Id aid = lid++;
    lg_blocks[aid] = {aid, {0, 0, 60, 36}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    lg_conns[lcid] = {lcid, aid, 2, lg_trunk[10 + (aid % 3)], 1};
    ++lcid;
  }
  const LayoutResult lg_res =
      ComputeLayeredLayout(lg_blocks, lg_conns, lg_hints);
  CHECK(!lg_res.skipped_due_to_budget);
  const auto lrmap = ToRectMap(lg_res.block_rects);
  CHECK(lrmap.at(aux0).l > lrmap.at(lg_trunk[4]).r);
  CHECK(lrmap.at(aux2).r < lrmap.at(lg_trunk[12]).l);
}

void TestLayeredLayoutBrandesKopfStraightTrunk() {
  // 1. 7-layer, 16-block heterogeneous-height cascade + side branches.
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  const double trunk_heights[7] = {36.0, 56.0, 42.0, 74.0, 40.0, 64.0, 48.0};
  const double trunk_widths[7] = {60.0, 80.0, 70.0, 96.0, 68.0, 84.0, 66.0};
  for (int i = 0; i < 7; ++i) {
    const Id bid = static_cast<Id>(i + 1);
    blocks[bid] = {bid,
                   {0, static_cast<double>(i) * 20.0, trunk_widths[i],
                    static_cast<double>(i) * 20.0 + trunk_heights[i]},
                   {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    if (i > 0) {
      conns[static_cast<Id>(i)] = {static_cast<Id>(i), bid - 1, 2, bid, 1};
    }
  }
  hints[1].pin_to_left_boundary = true;

  // 9 side branch gauges / constant inputs pushing local relaxation away from
  // main trunk while BK holds the trunk straight.
  Id next_bid = 8;
  Id next_cid = 20;
  for (int s = 0; s < 5; ++s) {
    const Id g = next_bid++;
    blocks[g] = {g, {0, 0, 70, 50}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    conns[next_cid] = {next_cid, static_cast<Id>(s + 1), 2, g, 1};
    ++next_cid;
  }
  // Extra 4 blocks fanning from layers 2..5 into right observer chain.
  const Id obs1 = next_bid++;
  const Id obs2 = next_bid++;
  const Id obs3 = next_bid++;
  const Id obs4 = next_bid++;
  blocks[obs1] = {obs1, {0, 0, 70, 52}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[obs2] = {obs2, {0, 0, 70, 52}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[obs3] = {obs3, {0, 0, 70, 52}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[obs4] = {obs4, {0, 0, 70, 52}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  conns[next_cid] = {next_cid, 2, 2, obs1, 1};
  ++next_cid;
  conns[next_cid] = {next_cid, obs1, 2, obs2, 1};
  ++next_cid;
  conns[next_cid] = {next_cid, obs2, 2, obs3, 1};
  ++next_cid;
  conns[next_cid] = {next_cid, obs3, 2, obs4, 1};
  ++next_cid;
  conns[next_cid] = {next_cid, 12, 2, obs4, 1};
  ++next_cid;
  CHECK(blocks.size() == 16);

  LayoutConfig cfg_local;
  cfg_local.enable_port_aware_bk = false;
  cfg_local.grid_snap = 0.0;
  const LayoutResult local_res =
      ComputeLayeredLayout(blocks, conns, hints, cfg_local);

  LayoutConfig cfg_bk;
  cfg_bk.enable_port_aware_bk = true;
  const LayoutResult bk_res = ComputeLayeredLayout(blocks, conns, hints, cfg_bk);
  VerifyNoBlockOverlap(bk_res.block_rects);

  std::unordered_map<Id, std::vector<Point>> bk_routes;
  for (const auto& kv : bk_res.layered_routes) {
    bk_routes.emplace(kv.first, kv.second);
  }
  // All 6 main trunk edges must be 100% horizontally straight.
  for (Id cid = 1; cid <= 6; ++cid) {
    CHECK(bk_routes.count(cid) == 1);
    const auto& pts = bk_routes.at(cid);
    CHECK(pts.size() == 2);
    CHECK(std::abs(pts.front().y - pts.back().y) < 0.5);
  }

  // Also test BK vs local bend reduction on multi-column heterogeneous chain.
  auto count_bends = [](const LayoutResult& lr,
                        const std::unordered_map<Id, Block>& bmap,
                        const std::unordered_map<Id, Conn>& cmap) {
    LocalOrthogonalRouter r(Config{});
    for (const auto& entry : bmap) r.AddBlock(entry.second);
    for (const auto& entry : cmap) r.AddConnector(entry.second);
    r.MoveBlocksBatch(lr.block_rects);
    const auto rej = r.ApplyLayeredRoutesBatch(lr.layered_routes);
    if (!rej.empty() || !lr.fallback_route_conns.empty()) {
      std::vector<Id> fb = rej;
      fb.insert(fb.end(), lr.fallback_route_conns.begin(),
                lr.fallback_route_conns.end());
      r.AutoRouteConnectors(fb);
    }
    std::size_t bends = 0;
    for (const auto& kv : r.all_routes()) {
      CHECK(kv.second.status == Status::kValid);
      if (kv.second.points.size() > 2) {
        bends += (kv.second.points.size() - 2);
      }
    }
    return bends;
  };

  // Deliberately offset initial block Y positions + labels with local jitter
  // to compare total bends cleanly on same graph topology.
  std::unordered_map<Id, Block> jitter_blocks;
  std::unordered_map<Id, Conn> jitter_conns;
  std::unordered_map<Id, BlockLayoutHint> jitter_hints;
  Id prev_j = 0;
  for (int i = 0; i < 7; ++i) {
    const Id bid = static_cast<Id>(i + 1);
    const double h = (i % 2 == 0) ? 36.0 : 88.0;
    const double pin_y = (i % 2 == 0) ? 0.5 : 0.25;
    jitter_blocks[bid] = {bid,
                          {0, 0, 72.0, h},
                          {{1, 0.0, pin_y, kLeft}, {2, 1.0, pin_y, kRight}}};
    if (prev_j != 0) {
      jitter_conns[static_cast<Id>(i)] = {static_cast<Id>(i), prev_j, 2, bid, 1};
    }
    prev_j = bid;
  }
  jitter_hints[1].pin_to_left_boundary = true;
  // Branch blocks forcing local vertical center misalignment when BK is off.
  for (int k = 0; k < 4; ++k) {
    const Id sb = static_cast<Id>(100 + k);
    jitter_blocks[sb] = {sb, {0, 0, 60.0, 90.0}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    jitter_conns[static_cast<Id>(100 + k)] = {
        static_cast<Id>(100 + k), static_cast<Id>(k + 1), 2, sb, 1};
    jitter_conns[static_cast<Id>(200 + k)] = {
        static_cast<Id>(200 + k), sb, 2, static_cast<Id>(k + 3), 1};
  }
  LayoutConfig cfg_loc_snap;
  cfg_loc_snap.enable_port_aware_bk = false;
  cfg_loc_snap.align_ports_straight = false;
  const LayoutResult loc_b_res =
      ComputeLayeredLayout(jitter_blocks, jitter_conns, jitter_hints, cfg_loc_snap);
  LayoutConfig cfg_bk_snap;
  cfg_bk_snap.enable_port_aware_bk = true;
  const LayoutResult bk_b_res =
      ComputeLayeredLayout(jitter_blocks, jitter_conns, jitter_hints, cfg_bk_snap);
  const std::size_t loc_bends =
      count_bends(loc_b_res, jitter_blocks, jitter_conns);
  const std::size_t bk_bends =
      count_bends(bk_b_res, jitter_blocks, jitter_conns);
  CHECK(bk_bends * 10 <= loc_bends * 7);

  // 2. Cross-class nested alignment adversarial test (targets BK 2002
  //    double-shift overlap bug): outer upper class, nested inner class,
  //    outer lower class across 5 layers.
  std::unordered_map<Id, Block> nested_blocks;
  std::unordered_map<Id, Conn> nested_conns;
  for (Id id = 1; id <= 12; ++id) {
    const double h = (id % 3 == 0) ? 110.0 : ((id % 2 == 0) ? 70.0 : 40.0);
    nested_blocks[id] = {id,
                         {0, 0, 70, h},
                         {{1, 0.0, 0.25, kLeft},
                          {2, 0.0, 0.75, kLeft},
                          {3, 1.0, 0.25, kRight},
                          {4, 1.0, 0.75, kRight}}};
  }
  Id nc = 1;
  nested_conns[nc++] = {1, 1, 3, 2, 1};
  nested_conns[nc++] = {2, 2, 3, 3, 1};
  nested_conns[nc++] = {3, 3, 3, 4, 1};
  nested_conns[nc++] = {4, 1, 4, 5, 1};
  nested_conns[nc++] = {5, 5, 3, 6, 1};
  nested_conns[nc++] = {6, 6, 3, 7, 1};
  nested_conns[nc++] = {7, 7, 3, 4, 2};
  nested_conns[nc++] = {8, 5, 4, 8, 1};
  nested_conns[nc++] = {9, 8, 3, 9, 1};
  nested_conns[nc++] = {10, 9, 3, 7, 2};
  nested_conns[nc++] = {11, 2, 4, 10, 1};
  nested_conns[nc++] = {12, 10, 3, 6, 2};
  nested_conns[nc++] = {13, 10, 4, 11, 1};
  nested_conns[nc++] = {14, 11, 3, 12, 1};
  nested_conns[nc++] = {15, 12, 3, 9, 2};

  const LayoutResult nres = ComputeLayeredLayout(nested_blocks, nested_conns, {});
  CHECK(!nres.skipped_due_to_budget);
  VerifyNoBlockOverlap(nres.block_rects);
  (void)local_res;
}

void TestLayeredLayoutFeedbackFlipAndCoupledGuard() {
  // 1. Classic 4-forward + 3-feedback closed loop:
  //    In(1) -> Sum(2) -> PID(3) -> Act(4) -> Plant(5) -> Out(6),
  //    Plant(5) -> Sensor(7) -> Filter[Delay](8) -> FbGain(9) -> Sum(2).
  std::unordered_map<Id, Block> blocks;
  for (Id id = 1; id <= 9; ++id) {
    blocks[id] = {id,
                  {0, 0, 70, 44},
                  {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  }
  blocks[2] = {2,
               {0, 0, 50, 50},
               {{1, 0.0, 0.3, kLeft}, {2, 0.0, 0.7, kLeft}, {3, 1.0, 0.5, kRight}}};
  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 1, 2, 2, 1};
  conns[2] = {2, 2, 3, 3, 1};
  conns[3] = {3, 3, 2, 4, 1};
  conns[4] = {4, 4, 2, 5, 1};
  conns[5] = {5, 5, 2, 6, 1};
  conns[6] = {6, 5, 2, 7, 1};
  conns[7] = {7, 7, 2, 8, 1};
  conns[8] = {8, 8, 2, 9, 1};
  conns[9] = {9, 9, 2, 2, 2};

  std::unordered_map<Id, BlockLayoutHint> v2_hints;
  v2_hints[1].pin_to_left_boundary = true;
  v2_hints[6].pin_to_right_boundary = true;

  LayoutConfig no_flip_cfg;
  no_flip_cfg.auto_flip_feedback = false;
  const LayoutResult unflipped =
      ComputeLayeredLayout(blocks, conns, v2_hints, no_flip_cfg);
  CHECK(unflipped.layer_count == 8);

  std::unordered_map<Id, BlockLayoutHint> hints = v2_hints;
  hints[8].is_state_or_delay = true;

  LayoutConfig flip_cfg;
  flip_cfg.auto_flip_feedback = true;
  const LayoutResult flipped =
      ComputeLayeredLayout(blocks, conns, hints, flip_cfg);
  CHECK(!flipped.skipped_due_to_budget);
  CHECK(flipped.layer_count == 6);
  CHECK(flipped.dummy_node_count == 0);
  VerifyNoBlockOverlap(flipped.block_rects);

  std::unordered_set<Id> flipped_set;
  for (const auto& kv : flipped.block_flipped_states) {
    CHECK(kv.second);
    flipped_set.insert(kv.first);
  }
  CHECK(flipped_set.size() == 3);
  CHECK(flipped_set.count(7) == 1);
  CHECK(flipped_set.count(8) == 1);
  CHECK(flipped_set.count(9) == 1);
  CHECK(flipped.block_updated_pins.size() == 3);
  for (const auto& pu : flipped.block_updated_pins) {
    CHECK(flipped_set.count(pu.first) == 1);
    for (const Pin& p : pu.second) {
      if (p.id == 1) {
        CHECK(std::abs(p.x - 1.0) < 1e-6);
        CHECK((p.dirs & kRight) != 0 && (p.dirs & kLeft) == 0);
      } else if (p.id == 2) {
        CHECK(std::abs(p.x - 0.0) < 1e-6);
        CHECK((p.dirs & kLeft) != 0 && (p.dirs & kRight) == 0);
      }
    }
  }

  const auto rmap = ToRectMap(flipped.block_rects);
  double fwd_max_b = 0.0;
  for (Id id = 1; id <= 6; ++id) {
    fwd_max_b = std::max(fwd_max_b, rmap.at(id).b);
  }
  CHECK(rmap.at(7).t >= fwd_max_b);
  CHECK(rmap.at(8).t >= fwd_max_b);
  CHECK(rmap.at(9).t >= fwd_max_b);
  CHECK(rmap.at(7).l > rmap.at(8).r);
  CHECK(rmap.at(8).l > rmap.at(9).r);

  // Commit flipped pins, moves, layered routes, and turnaround fallbacks into
  // router and assert 100% Status::kValid (zero kPending).
  LocalOrthogonalRouter router(Config{});
  for (const auto& entry : blocks) router.AddBlock(entry.second);
  for (const auto& entry : conns) router.AddConnector(entry.second);
  std::unordered_map<Id, Rect> rlookup = rmap;
  for (const auto& pu : flipped.block_updated_pins) {
    router.UpdateBlockPins(pu.first, rlookup.at(pu.first), pu.second);
  }
  router.MoveBlocksBatch(flipped.block_rects);
  const auto rej = router.ApplyLayeredRoutesBatch(flipped.layered_routes);
  std::vector<Id> fb = flipped.fallback_route_conns;
  fb.insert(fb.end(), rej.begin(), rej.end());
  if (!fb.empty()) {
    router.AutoRouteConnectors(fb);
  }
  for (const auto& kv : router.all_routes()) {
    CHECK(kv.second.status == Status::kValid);
    CHECK(kv.second.points.size() >= 2);
  }

  // 2. Coupled dual-loop shared-sensor adversarial graph: must conservatively
  //    NOT flip any block in the coupled SCC.
  std::unordered_map<Id, Block> c_blocks;
  for (Id id = 1; id <= 9; ++id) {
    c_blocks[id] = {id,
                    {0, 0, 70, 44},
                    {{1, 0.0, 0.3, kLeft}, {2, 0.0, 0.7, kLeft},
                     {3, 1.0, 0.3, kRight}, {4, 1.0, 0.7, kRight}}};
  }
  std::unordered_map<Id, Conn> c_conns;
  c_conns[1] = {1, 1, 3, 2, 1};
  c_conns[2] = {2, 2, 3, 3, 1};
  c_conns[3] = {3, 3, 3, 4, 1};
  c_conns[4] = {4, 4, 3, 5, 1};
  c_conns[5] = {5, 5, 3, 6, 1};
  // Loop 1: 5 -> SharedSensor(7) -> Gfb1(8) -> 4
  c_conns[6] = {6, 5, 4, 7, 1};
  c_conns[7] = {7, 7, 3, 8, 1};
  c_conns[8] = {8, 8, 3, 4, 2};
  // Loop 2 shares SharedSensor(7): 7 -> Gfb2(9) -> 2
  c_conns[9] = {9, 7, 4, 9, 1};
  c_conns[10] = {10, 9, 3, 2, 2};

  std::unordered_map<Id, BlockLayoutHint> c_hints;
  c_hints[1].pin_to_left_boundary = true;
  c_hints[6].pin_to_right_boundary = true;
  c_hints[8].is_state_or_delay = true;

  const LayoutResult coupled_res =
      ComputeLayeredLayout(c_blocks, c_conns, c_hints, flip_cfg);
  CHECK(!coupled_res.skipped_due_to_budget);
  CHECK(coupled_res.block_flipped_states.empty());
  VerifyNoBlockOverlap(coupled_res.block_rects);
}

void TestLayeredLayoutNorthSouthPortsAndMentalMap() {
  // 1. Dual North ports Trigger (x=0.25) + Enable (x=0.75) + E/W straight trunk.
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {0, 200, 60, 240}, {{1, 1.0, 0.5, kRight}}};  // W source
  blocks[2] = {2, {0, 0, 60, 40}, {{1, 1.0, 0.5, kRight}}};     // S1 -> Trigger
  blocks[3] = {3, {0, 60, 60, 100}, {{1, 1.0, 0.5, kRight}}};   // S2 -> Enable
  blocks[4] = {4,
               {160, 190, 260, 250},
               {{1, 0.0, 0.5, kLeft},
                {2, 0.25, 0.0, kUp},
                {3, 0.75, 0.0, kUp},
                {4, 1.0, 0.5, kRight}}};
  blocks[5] = {5, {320, 200, 380, 240}, {{1, 0.0, 0.5, kLeft}}};

  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 1, 1, 4, 1};  // W -> E/W west port
  conns[2] = {2, 2, 1, 4, 2};  // S1 -> Trigger (x=0.25, kUp)
  conns[3] = {3, 3, 1, 4, 3};  // S2 -> Enable (x=0.75, kUp)
  conns[4] = {4, 4, 4, 5, 1};  // E/W east port -> E

  const LayoutResult res = ComputeLayeredLayout(blocks, conns, {});
  CHECK(!res.skipped_due_to_budget);
  VerifyNoBlockOverlap(res.block_rects);
  const auto rmap = ToRectMap(res.block_rects);
  // Dual North sources order Enable(3, x=0.75) strictly above Trigger(2, x=0.25)
  // above W(1), without pulling block 4 up out of alignment with W(1)/E(5).
  CHECK(rmap.at(3).b < rmap.at(2).t);
  CHECK(rmap.at(2).b < rmap.at(1).t);
  const double pin_w_y = (rmap.at(1).t + rmap.at(1).b) * 0.5;
  const double pin_4_y = (rmap.at(4).t + rmap.at(4).b) * 0.5;
  const double pin_5_y = (rmap.at(5).t + rmap.at(5).b) * 0.5;
  CHECK(std::abs(pin_w_y - pin_4_y) < 0.5);
  CHECK(std::abs(pin_4_y - pin_5_y) < 0.5);

  // 2. Mental map orig_center_y tie-breaking preservation.
  std::unordered_map<Id, Block> tie_blocks;
  tie_blocks[1] = {1, {0, 200, 60, 240}, {{1, 1.0, 0.5, kRight}}};
  tie_blocks[2] = {2, {0, 40, 60, 80}, {{1, 1.0, 0.5, kRight}}};
  tie_blocks[3] = {3, {160, 100, 220, 160}, {{1, 0.0, 0.5, kLeft}}};
  std::unordered_map<Id, Conn> tie_conns;
  tie_conns[1] = {1, 1, 1, 3, 1};
  tie_conns[2] = {2, 2, 1, 3, 1};

  std::unordered_map<Id, BlockLayoutHint> tie_hints;
  tie_hints[1].has_orig_pos = true;
  tie_hints[1].orig_center_y = 220.0;
  tie_hints[2].has_orig_pos = true;
  tie_hints[2].orig_center_y = 60.0;

  LayoutConfig tie_cfg;
  tie_cfg.preserve_mental_map_ties = true;
  const LayoutResult tie_res =
      ComputeLayeredLayout(tie_blocks, tie_conns, tie_hints, tie_cfg);
  const auto tmap = ToRectMap(tie_res.block_rects);
  CHECK(tmap.at(2).t < tmap.at(1).t);  // Preserves 2 above 1 via orig_center_y.

  tie_hints[1].orig_center_y = 60.0;
  tie_hints[2].orig_center_y = 220.0;
  const LayoutResult tie_res_swapped =
      ComputeLayeredLayout(tie_blocks, tie_conns, tie_hints, tie_cfg);
  const auto smap = ToRectMap(tie_res_swapped.block_rects);
  CHECK(smap.at(1).t < smap.at(2).t);  // Flips to match swapped orig_center_y.
}

void TestLayeredLayoutFixedObstacleTwoTier() {
  // 1. Tier 1: Nearest rigid translation preserves column alignment & translates routes.
  std::vector<std::pair<Id, Rect>> tier1_rects = {
      {1, {0, 0, 60, 40}},
      {2, {120, 0, 180, 40}},
  };
  std::vector<std::pair<Id, std::vector<Point>>> tier1_routes = {
      {10, {{60, 20}, {120, 20}}},
  };
  std::vector<Rect> tier1_obs = {
      {40, -10, 140, 25},  // Closest escape is slightly downward (+57..60 dy).
  };
  LayoutConfig cfg;
  const bool t1 = ResolvePartialLayoutAgainstFixedObstacles(
      &tier1_rects, &tier1_routes, tier1_obs, cfg);
  CHECK(t1);
  CHECK(!tier1_rects[0].second.Intersects(tier1_obs[0]));
  CHECK(!tier1_rects[1].second.Intersects(tier1_obs[0]));
  CHECK(std::abs(tier1_rects[1].second.l - tier1_rects[0].second.r - 60.0) < 1e-6);
  CHECK(std::abs(tier1_routes[0].second.front().y -
                 tier1_rects[0].second.t - 20.0) < 1e-6);

  // 2. Tier 2: Dense surrounding fixed-obstacle cage blocks rigid translation,
  //    escalating to per-block avoidance while fixed obstacles remain immutable.
  std::vector<std::pair<Id, Rect>> tier2_rects = {
      {1, {0, 0, 80, 50}},
      {2, {160, 0, 240, 50}},
  };
  std::vector<std::pair<Id, std::vector<Point>>> tier2_routes = {
      {10, {{80, 25}, {160, 25}}},
  };
  // Dense barrier field with narrow 30px gaps (< block width) covering local
  // translation radius [-500..+750] x [-500..+550].
  std::vector<Rect> dense_obs;
  for (int x = -600; x <= 800; x += 110) {
    for (int y = -500; y <= 500; y += 80) {
      dense_obs.push_back({static_cast<double>(x), static_cast<double>(y),
                           static_cast<double>(x + 80),
                           static_cast<double>(y + 50)});
    }
  }
  const bool t2 = ResolvePartialLayoutAgainstFixedObstacles(
      &tier2_rects, &tier2_routes, dense_obs, cfg);
  CHECK(!t2);
  CHECK(tier2_routes.empty());
  VerifyNoBlockOverlap(tier2_rects);
  for (const auto& kv : tier2_rects) {
    for (const Rect& fo : dense_obs) {
      CHECK(!kv.second.Intersects(fo));
    }
  }
}

void TestLayeredLayoutNestedAreasAndEdgeLabels() {
  // 1. 3-level nested Area tree: Root(100) -> Mid(101) -> Leaf(102),
  //    plus a direct child inside Mid(101) and a free external block(5).
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {200, 200, 270, 240}, {{1, 1.0, 0.5, kRight}}};
  blocks[2] = {2, {0, 0, 70, 40}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[3] = {3, {300, 100, 370, 140}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[4] = {4, {400, 300, 470, 340}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[5] = {5, {600, 0, 670, 40}, {{1, 0.0, 0.5, kLeft}}};

  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 1, 1, 2, 1};
  conns[2] = {2, 2, 2, 3, 1};
  conns[3] = {3, 3, 2, 4, 1};
  conns[4] = {4, 4, 2, 5, 1};

  std::unordered_map<Id, BlockLayoutHint> hints;
  hints[1].area_id = 102;
  hints[1].parent_area_id = 101;
  hints[2].area_id = 102;
  hints[2].parent_area_id = 101;
  hints[3].area_id = 101;
  hints[3].parent_area_id = 100;
  hints[4].area_id = 100;

  std::unordered_map<Id, Id> area_parents = {{102, 101}, {101, 100}};

  LayoutConfig cfg;
  cfg.respect_areas = true;
  cfg.max_area_nesting_depth = 3;
  const LayoutResult res = ComputeLayeredLayout(
      blocks, conns, hints, cfg, /*edge_hints=*/{}, area_parents);
  CHECK(!res.skipped_due_to_budget);
  CHECK(res.block_rects.size() == 5);
  CHECK(res.area_rects.size() == 3);
  VerifyNoBlockOverlap(res.block_rects);

  const auto rmap = ToRectMap(res.block_rects);
  const auto amap = ToRectMap(res.area_rects);
  // Leaf Area 102 wraps 1, 2; Mid Area 101 wraps 102 + 3; Root 100 wraps 101 + 4;
  // free block 5 sits outside Root Area 100 cleanly.
  CHECK(amap.at(102).l <= rmap.at(1).l && amap.at(102).r >= rmap.at(1).r);
  CHECK(amap.at(102).t <= rmap.at(1).t && amap.at(102).b >= rmap.at(1).b);
  CHECK(amap.at(102).l <= rmap.at(2).l && amap.at(102).r >= rmap.at(2).r);
  CHECK(amap.at(101).l <= amap.at(102).l && amap.at(101).r >= amap.at(102).r);
  CHECK(amap.at(101).t <= amap.at(102).t && amap.at(101).b >= amap.at(102).b);
  CHECK(amap.at(101).l <= rmap.at(3).l && amap.at(101).r >= rmap.at(3).r);
  CHECK(amap.at(100).l <= amap.at(101).l && amap.at(100).r >= amap.at(101).r);
  CHECK(amap.at(100).t <= amap.at(101).t && amap.at(100).b >= amap.at(101).b);
  CHECK(amap.at(100).l <= rmap.at(4).l && amap.at(100).r >= rmap.at(4).r);
  CHECK(!amap.at(100).Intersects(rmap.at(5)));

  // 2. EdgeLayoutHint::label_width widening + optional resize_to_fit_content.
  std::unordered_map<Id, Block> eb;
  eb[1] = {1, {0, 0, 50, 40}, {{1, 1.0, 0.5, kRight}}};
  eb[2] = {2, {120, 0, 170, 40}, {{1, 0.0, 0.5, kLeft}}};
  std::unordered_map<Id, Conn> ec;
  ec[10] = {10, 1, 1, 2, 1};
  std::unordered_map<Id, BlockLayoutHint> eh_blk;
  eh_blk[1].min_content_width = 110.0;
  std::unordered_map<Id, EdgeLayoutHint> eh_edge;
  eh_edge[10].label_width = 120.0;

  LayoutConfig fit_off = cfg;
  fit_off.resize_to_fit_content = false;
  const LayoutResult r_off =
      ComputeLayeredLayout(eb, ec, eh_blk, fit_off, eh_edge);
  const auto m_off = ToRectMap(r_off.block_rects);
  CHECK(std::abs((m_off.at(1).r - m_off.at(1).l) - 50.0) < 1e-6);
  CHECK((m_off.at(2).l - m_off.at(1).r) >= 130.0);

  LayoutConfig fit_on = cfg;
  fit_on.resize_to_fit_content = true;
  const LayoutResult r_on =
      ComputeLayeredLayout(eb, ec, eh_blk, fit_on, eh_edge);
  const auto m_on = ToRectMap(r_on.block_rects);
  CHECK((m_on.at(1).r - m_on.at(1).l) >= 110.0);
  CHECK((m_on.at(2).l - m_on.at(1).r) >= 130.0);
}

void TestLayeredLayoutQualityGate() {
  // 1. Clean already-aligned 2-column layout -> quality gate skips (< 5% gain).
  std::unordered_map<Id, Block> clean_b;
  clean_b[1] = {1, {0, 0, 60, 40}, {{1, 1.0, 0.5, kRight}}};
  clean_b[2] = {2, {120, 0, 180, 40}, {{1, 0.0, 0.5, kLeft}}};
  std::unordered_map<Id, Conn> clean_c;
  clean_c[1] = {1, 1, 1, 2, 1};

  LayoutConfig gate_cfg;
  gate_cfg.enable_quality_gate = true;
  const LayoutResult gate_skip =
      ComputeLayeredLayout(clean_b, clean_c, {}, gate_cfg);
  CHECK(gate_skip.skipped_by_quality_gate);
  CHECK(gate_skip.block_rects.empty());

  // With gate disabled (default), layout executes normally.
  LayoutConfig default_cfg;
  CHECK(!default_cfg.enable_quality_gate);
  const LayoutResult no_gate =
      ComputeLayeredLayout(clean_b, clean_c, {}, default_cfg);
  CHECK(!no_gate.skipped_by_quality_gate);
  CHECK(no_gate.block_rects.size() == 2);

  // 2. Messy overlapping graph -> gate runs and resolves overlaps completely.
  std::unordered_map<Id, Block> messy_b;
  messy_b[1] = {1, {100, 10, 170, 50}, {{1, 1.0, 0.5, kRight}}};
  messy_b[2] = {2, {110, 20, 180, 60}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  messy_b[3] = {3, {120, 25, 190, 65}, {{1, 0.0, 0.5, kLeft}}};
  std::unordered_map<Id, Conn> messy_c;
  messy_c[1] = {1, 1, 1, 2, 1};
  messy_c[2] = {2, 2, 2, 3, 1};

  const LayoutResult gate_accept =
      ComputeLayeredLayout(messy_b, messy_c, {}, gate_cfg);
  CHECK(!gate_accept.skipped_by_quality_gate);
  CHECK(gate_accept.quality_before.overlapping_block_pairs > 0);
  CHECK(gate_accept.quality_after.overlapping_block_pairs == 0);
  VerifyNoBlockOverlap(gate_accept.block_rects);
}

void TestControlSystemTopologyWiringAndAutoArrange() {
  // Verify remainder handling (n = 25) and both interactive scale presets
  // (n = 1000 and n = 10000).
  for (const unsigned n : {25u, 1000u, 10000u}) {
    const ControlSystemTopology top = GenerateControlSystemTopology(n);
    CHECK(top.blocks.size() == n);
    CHECK(top.meta.size() == n);
    CHECK(top.side > 0);

    std::unordered_map<Id, Block> blocks;
    blocks.reserve(n);
    for (unsigned i = 0; i < n; ++i) {
      CHECK(top.blocks[i].id == static_cast<Id>(i));
      CHECK(top.meta[i].id == static_cast<Id>(i));
      blocks.emplace(top.blocks[i].id, top.blocks[i]);
    }

    // Zero initial block-block overlaps (checked via local grid / exact pair on
    // n <= 1000).
    if (n <= 1000u) {
      VerifyNoBlockOverlap(
          std::vector<std::pair<Id, Rect>>([&] {
            std::vector<std::pair<Id, Rect>> r;
            r.reserve(n);
            for (const Block& b : top.blocks) {
              r.emplace_back(b.id, b.rect);
            }
            return r;
          }()));
    }

    // Strict wiring rules: every input pin driven at most once; valid pin
    // directions; zero self-loops.
    std::unordered_set<uint64_t> driven_inputs;
    driven_inputs.reserve(top.conns.size() * 2);
    std::unordered_map<Id, Conn> conns;
    conns.reserve(top.conns.size());
    for (const Conn& c : top.conns) {
      CHECK(c.src != c.dst);
      const Block& sb = blocks.at(c.src);
      const Block& db = blocks.at(c.dst);
      bool found_sp = false;
      for (const Pin& p : sb.pins) {
        if (p.id == c.sp) {
          CHECK((p.dirs & kRight) != 0);
          found_sp = true;
          break;
        }
      }
      CHECK(found_sp);
      bool found_dp = false;
      for (const Pin& p : db.pins) {
        if (p.id == c.dp) {
          CHECK((p.dirs & kLeft) != 0);
          found_dp = true;
          break;
        }
      }
      CHECK(found_dp);
      const uint64_t dst_key = (static_cast<uint64_t>(c.dst) << 32) |
                               static_cast<uint64_t>(c.dp);
      CHECK(driven_inputs.insert(dst_key).second);
      conns.emplace(c.id, c);
    }

    if (n < 1000u) {
      continue;
    }

    std::unordered_map<Id, BlockLayoutHint> hints;
    hints.reserve(n / 10);
    unsigned delay_count = 0;
    for (const ControlBlockMeta& m : top.meta) {
      if (m.role == ControlBlockRole::kUnitDelay) {
        hints[m.id].is_state_or_delay = true;
        ++delay_count;
      } else if (m.role == ControlBlockRole::kInport) {
        hints[m.id].pin_to_left_boundary = true;
      } else if (m.role == ControlBlockRole::kOutport) {
        hints[m.id].pin_to_right_boundary = true;
      }
    }
    CHECK(delay_count == n / 20);

    LayoutConfig cfg;
    cfg.auto_flip_feedback = true;
    const auto t0 = std::chrono::steady_clock::now();
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints, cfg);
    const double ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0)
            .count();

    CHECK(!res.skipped_due_to_budget);
    CHECK(res.layered_routes.size() * 100 >= top.conns.size() * 80);
    CHECK(res.block_rects.size() == n);

    double min_l = std::numeric_limits<double>::max();
    double min_t = std::numeric_limits<double>::max();
    double max_r = std::numeric_limits<double>::lowest();
    double max_b = std::numeric_limits<double>::lowest();
    for (const auto& kv : res.block_rects) {
      min_l = std::min(min_l, kv.second.l);
      min_t = std::min(min_t, kv.second.t);
      max_r = std::max(max_r, kv.second.r);
      max_b = std::max(max_b, kv.second.b);
    }
    const double bbox_w = max_r - min_l;
    const double bbox_h = max_b - min_t;
    const double aspect = bbox_w / std::max(1.0, bbox_h);
    CHECK(aspect >= 1.0 && aspect <= 2.6);

    if (n == 1000u) {
      VerifyNoBlockOverlap(res.block_rects);
      LocalOrthogonalRouter router(Config{});
      for (const Block& b : top.blocks) router.AddBlock(b);
      for (const Conn& c : top.conns) router.AddConnector(c);
      const auto rmap = ToRectMap(res.block_rects);
      for (const auto& pu : res.block_updated_pins) {
        router.UpdateBlockPins(pu.first, rmap.at(pu.first), pu.second);
      }
      router.MoveBlocksBatch(res.block_rects);
      const auto rej = router.ApplyLayeredRoutesBatch(res.layered_routes);
      CHECK(rej.empty());
      std::vector<Id> fb = res.fallback_route_conns;
      fb.insert(fb.end(), rej.begin(), rej.end());
      if (!fb.empty()) {
        router.AutoRouteConnectors(fb);
      }
      CHECK(router.all_routes().size() == top.conns.size());
      for (const auto& rkv : router.all_routes()) {
        CHECK(rkv.second.status == Status::kValid);
        CHECK(rkv.second.points.size() >= 2);
      }
    }

    auto total_manhattan = [&](const std::unordered_map<Id, Rect>& rlookup) {
      double sum = 0.0;
      for (const Conn& c : top.conns) {
        const Rect& sr = rlookup.at(c.src);
        const Rect& dr = rlookup.at(c.dst);
        sum += std::abs((sr.l + sr.r) * 0.5 - (dr.l + dr.r) * 0.5) +
               std::abs((sr.t + sr.b) * 0.5 - (dr.t + dr.b) * 0.5);
      }
      return sum;
    };
    std::unordered_map<Id, Rect> init_rmap;
    init_rmap.reserve(n);
    for (const Block& b : top.blocks) {
      init_rmap.emplace(b.id, b.rect);
    }
    const double init_wire_len = total_manhattan(init_rmap);
    const double arr_wire_len = total_manhattan(ToRectMap(res.block_rects));
    CHECK(arr_wire_len < init_wire_len * 0.7);

    // Every closed-loop channel's 3-block feedback return (Sens/Z/Fb) should
    // flip cleanly without hitting budget truncation.
    unsigned flipped_true = 0;
    for (const auto& kv : res.block_flipped_states) {
      if (kv.second) {
        ++flipped_true;
      }
    }
    CHECK(flipped_true >= 3u * (n / 20));
    std::cout << "  ControlSystemTopology(" << n
              << "): conns=" << top.conns.size()
              << " dummies=" << res.dummy_node_count
              << " flipped=" << flipped_true
              << " bbox=" << bbox_w << "x" << bbox_h
              << " aspect=" << aspect
              << " wire_len=" << init_wire_len << "->" << arr_wire_len
              << " layout_ms=" << ms << "\n";
  }

  // Verify disabling target_component_aspect_ratio preserves vertical stack.
  {
    const ControlSystemTopology small = GenerateControlSystemTopology(240);
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    for (const Block& b : small.blocks) blocks.emplace(b.id, b);
    for (const Conn& c : small.conns) conns.emplace(c.id, c);
    LayoutConfig vert_cfg;
    vert_cfg.target_component_aspect_ratio = 0.0;
    const LayoutResult vres = ComputeLayeredLayout(blocks, conns, {}, vert_cfg);
    CHECK(!vres.skipped_due_to_budget);
    double min_l = std::numeric_limits<double>::max();
    double min_t = std::numeric_limits<double>::max();
    double max_r = std::numeric_limits<double>::lowest();
    double max_b = std::numeric_limits<double>::lowest();
    for (const auto& kv : vres.block_rects) {
      min_l = std::min(min_l, kv.second.l);
      min_t = std::min(min_t, kv.second.t);
      max_r = std::max(max_r, kv.second.r);
      max_b = std::max(max_b, kv.second.b);
    }
    CHECK((max_b - min_t) > (max_r - min_l));
  }
}

void TestLayeredLayoutDeepNestedAreaFlatten() {
  // 5-level nested Areas (A1 <- A2 <- A3 <- A4 <- A5) with default max depth 3,
  // plus depth=2 and depth=1 clamping. Must never lose blocks or throw.
  for (int max_depth : {3, 2, 1}) {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = MakeBlock(1, {0, 0, 50, 40});
    blocks[2] = MakeBlock(2, {100, 0, 150, 40});
    blocks[3] = MakeBlock(3, {200, 0, 250, 40});
    blocks[4] = MakeBlock(4, {300, 0, 350, 40});
    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 1, 1, 2, 2};
    conns[2] = {2, 2, 1, 3, 2};
    conns[3] = {3, 3, 1, 4, 2};

    std::unordered_map<Id, BlockLayoutHint> hints;
    hints[1].area_id = 1;
    hints[2].area_id = 5;  // inside deepest A5
    hints[3].area_id = 4;  // inside A4
    hints[4].area_id = 2;  // inside A2

    std::unordered_map<Id, Id> area_parent;
    area_parent[2] = 1;
    area_parent[3] = 2;
    area_parent[4] = 3;
    area_parent[5] = 4;

    LayoutConfig cfg;
    cfg.max_area_nesting_depth = max_depth;
    const LayoutResult res =
        ComputeLayeredLayout(blocks, conns, hints, cfg, {}, area_parent);
    CHECK(!res.skipped_due_to_budget);
    CHECK(res.block_rects.size() == 4);
    CHECK(res.area_rects.size() == static_cast<std::size_t>(max_depth));
    const auto rmap = ToRectMap(res.block_rects);
    for (Id bid : {Id{1}, Id{2}, Id{3}, Id{4}}) {
      CHECK(rmap.count(bid) == 1);
      CHECK(std::isfinite(rmap.at(bid).l) && rmap.at(bid).r > rmap.at(bid).l);
    }
  }

  // Cyclic area_parent_map cycle-breaking must be deterministic.
  {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = MakeBlock(1, {0, 0, 50, 40});
    blocks[2] = MakeBlock(2, {100, 0, 150, 40});
    std::unordered_map<Id, BlockLayoutHint> hints;
    hints[1].area_id = 10;
    hints[2].area_id = 20;
    std::unordered_map<Id, Id> cyclic_parent;
    cyclic_parent[10] = 20;
    cyclic_parent[20] = 10;
    const LayoutResult r1 =
        ComputeLayeredLayout(blocks, {}, hints, {}, {}, cyclic_parent);
    const LayoutResult r2 =
        ComputeLayeredLayout(blocks, {}, hints, {}, {}, cyclic_parent);
    CHECK(r1.area_rects.size() == 2 && r2.area_rects.size() == 2);
    for (std::size_t i = 0; i < r1.area_rects.size(); ++i) {
      CHECK(r1.area_rects[i].first == r2.area_rects[i].first &&
            r1.area_rects[i].second.l == r2.area_rects[i].second.l &&
            r1.area_rects[i].second.t == r2.area_rects[i].second.t &&
            r1.area_rects[i].second.r == r2.area_rects[i].second.r &&
            r1.area_rects[i].second.b == r2.area_rects[i].second.b);
    }
    CHECK(r1.block_rects.size() == r2.block_rects.size());
    for (std::size_t i = 0; i < r1.block_rects.size(); ++i) {
      CHECK(r1.block_rects[i].first == r2.block_rects[i].first &&
            r1.block_rects[i].second.l == r2.block_rects[i].second.l &&
            r1.block_rects[i].second.t == r2.block_rects[i].second.t &&
            r1.block_rects[i].second.r == r2.block_rects[i].second.r &&
            r1.block_rects[i].second.b == r2.block_rects[i].second.b);
    }
  }
}

void TestLayeredLayoutStrictWeakOrderingAndIdCollision() {
  // 1. Mix Area supernode + free blocks with preserve_mental_map_ties = true
  //    (formerly triggered B < A < C < B cycle) and test free block ID == Area ID
  //    in both top-level and parent/child Area scopes.
  {
    std::unordered_map<Id, Block> blocks;
    // Free blocks share IDs 1 and 2 with root Area 1 and child Area 2!
    blocks[1] = MakeBlock(1, {0, 100, 60, 140});
    blocks[2] = MakeBlock(2, {220, 50, 280, 90});
    blocks[3] = MakeBlock(3, {0, 200, 60, 240});
    blocks[4] = MakeBlock(4, {220, 220, 280, 260});
    blocks[5] = MakeBlock(5, {400, 220, 460, 260});

    std::unordered_map<Id, Conn> conns;
    conns[10] = {10, 1, 1, 2, 2};  // free 1 -> free 2
    conns[11] = {11, 3, 1, 4, 2};  // inside Area 1: direct 3 -> child Area 2 (blk 4)
    conns[12] = {12, 4, 1, 5, 2};  // inside Area 2: blk 4 -> blk 5

    std::unordered_map<Id, BlockLayoutHint> hints;
    hints[1].has_orig_pos = true;
    hints[1].orig_center_y = 120.0;
    hints[2].has_orig_pos = true;
    hints[2].orig_center_y = 70.0;
    hints[3].area_id = 1;
    hints[4].area_id = 2;
    hints[5].area_id = 2;

    std::unordered_map<Id, Id> area_parent;
    area_parent[2] = 1;

    LayoutConfig cfg;
    cfg.preserve_mental_map_ties = true;
    const LayoutResult res =
        ComputeLayeredLayout(blocks, conns, hints, cfg, {}, area_parent);
    CHECK(!res.skipped_due_to_budget);
    CHECK(res.block_rects.size() == 5);
    const std::unordered_set<Id> layered_set = [&]() {
      std::unordered_set<Id> s;
      for (const auto& kv : res.layered_routes) s.insert(kv.first);
      return s;
    }();
    // Free connection 10 (between blocks 1 and 2, colliding with Area IDs 1, 2)
    // and internal Area-2 connection 12 must route cleanly in layered corridors.
    CHECK(layered_set.count(10) == 1);
    CHECK(layered_set.count(12) == 1);
    // Cross-Area boundary connection 11 must fall back rather than misroute.
    CHECK(layered_set.count(11) == 0);
  }

  // 1b. Same-column narrow free blocks + wider Area supernode: corridor vertical
  //     track between columns must stay strictly right of the wide Area box.
  {
    std::unordered_map<Id, Block> blocks;
    // Left column (layer 0): narrow free block 1 and wide Area 10 (blocks 101->102).
    // Right column (layer 1): free blocks 2 and 3 connected from block 1 and Area 10.
    blocks[1] = MakeBlock(1, {0, 0, 40, 30});
    blocks[2] = MakeBlock(2, {200, 0, 240, 30});
    blocks[3] = MakeBlock(3, {200, 80, 240, 110});
    blocks[101] = MakeBlock(101, {0, 200, 60, 240});
    blocks[102] = MakeBlock(102, {120, 200, 180, 240});

    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 1, 1, 2, 2};      // free 1 -> free 2
    conns[2] = {2, 1, 1, 3, 2};      // free 1 -> free 3 (forces corridor drop)
    conns[3] = {3, 101, 1, 102, 2};  // inside Area 10
    conns[4] = {4, 102, 1, 3, 2};    // Area 10 -> free 3 (forces Area 10 in layer 0)

    std::unordered_map<Id, BlockLayoutHint> hints;
    hints[101].area_id = 10;
    hints[102].area_id = 10;

    const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints);
    CHECK(!res.skipped_due_to_budget);
    CHECK(res.area_rects.size() == 1);
    const Rect area_box = res.area_rects[0].second;
    for (const auto& rkv : res.layered_routes) {
      if (rkv.first == 2) {
        const auto& pts = rkv.second;
        for (std::size_t i = 1; i + 2 < pts.size(); ++i) {
          if (std::abs(pts[i].x - pts[i + 1].x) < 1e-6) {
            CHECK(pts[i].x >= area_box.r - 1e-6);
          }
        }
      }
    }
  }

  // 2. Large-coordinate fixed-obstacle avoidance with near-tie candidates &
  //    grid_snap >= 2*gap_pad bottom fallback zero-overlap.
  {
    std::vector<std::pair<Id, Rect>> mov = {
        {1, {1e7, 1e7, 1e7 + 60, 1e7 + 40}},
        {2, {1e7, 1e7 + 10, 1e7 + 60, 1e7 + 50}},
    };
    std::vector<Rect> fixed;
    for (int gx = -6; gx <= 6; ++gx) {
      for (int gy = -6; gy <= 6; ++gy) {
        fixed.push_back({1e7 + gx * 80.0 - 30.0, 1e7 + gy * 60.0 - 20.0,
                         1e7 + gx * 80.0 + 30.0, 1e7 + gy * 60.0 + 20.0});
      }
    }
    LayoutConfig cfg;
    cfg.grid_snap = 20.0;
    cfg.obstacle_buffer = 8.0;
    const bool tier1 = ResolvePartialLayoutAgainstFixedObstacles(
        &mov, nullptr, fixed, cfg);
    CHECK(!tier1);
    for (const auto& mkv : mov) {
      for (const Rect& obs : fixed) {
        CHECK(!mkv.second.Intersects(obs));
      }
    }
    CHECK(!mov[0].second.Intersects(mov[1].second));
  }
}

void TestLayeredLayoutSerialFeedbackAndEdgeCases() {
  // 1. Two serial pure feedback chains in one component (separate SCCs):
  //    place downstream chain (IDs 10..12) first, then upstream chain (20..22)
  //    triggers backbone right-shift; already-placed downstream chain must
  //    shift with backbone and remain enclosed in [b3.l .. b4.r].
  {
    std::unordered_map<Id, Block> blocks;
    // Forward backbone: 0 -> 1 -> 2 -> 3 -> 4 -> 5
    // Downstream feedback chain (smaller IDs, placed first): 4 -> 10 -> 11 -> 12 -> 3
    // Upstream feedback chain (larger IDs, placed second):  2 -> 20 -> 21 -> 22 -> 1
    for (Id id : {Id{0}, Id{1}, Id{2}, Id{3}, Id{4}, Id{5}, Id{10}, Id{11},
                  Id{12}, Id{20}, Id{21}, Id{22}}) {
      blocks[id] = MakeBlock(id, {0, 0, 50, 30});
    }
    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 0, 1, 1, 2};
    conns[2] = {2, 1, 1, 2, 2};
    conns[3] = {3, 2, 1, 3, 2};
    conns[4] = {4, 3, 1, 4, 2};
    conns[5] = {5, 4, 1, 5, 2};
    conns[6] = {6, 4, 1, 10, 2};
    conns[7] = {7, 10, 1, 11, 2};
    conns[8] = {8, 11, 1, 12, 2};
    conns[9] = {9, 12, 1, 3, 2};
    conns[10] = {10, 2, 1, 20, 2};
    conns[11] = {11, 20, 1, 21, 2};
    conns[12] = {12, 21, 1, 22, 2};
    conns[13] = {13, 22, 1, 1, 2};

    LayoutConfig cfg;
    cfg.auto_flip_feedback = true;
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, {}, cfg);
    CHECK(!res.skipped_due_to_budget);
    CHECK(res.block_flipped_states.size() == 6);
    const auto rmap = ToRectMap(res.block_rects);
    CHECK(rmap.at(0).r < rmap.at(1).l && rmap.at(1).r < rmap.at(2).l &&
          rmap.at(2).r < rmap.at(3).l && rmap.at(3).r < rmap.at(4).l &&
          rmap.at(4).r < rmap.at(5).l);
    // Downstream chain 10..12 must stay within [b3.l .. b4.r] after b3/b4 shift.
    CHECK(rmap.at(12).l >= rmap.at(3).l - 1e-3 &&
          rmap.at(10).r <= rmap.at(4).r + 1e-3);
    // Upstream chain 20..22 must stay within [b1.l .. b2.r].
    CHECK(rmap.at(22).l >= rmap.at(1).l - 1e-3 &&
          rmap.at(20).r <= rmap.at(2).r + 1e-3);
  }

  // 2. Cross-Area remaining_budget deduction must enforce budget globally.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    for (int a = 1; a <= 4; ++a) {
      for (int k = 1; k <= 3; ++k) {
        const Id bid = static_cast<Id>((a - 1) * 3 + k);
        blocks[bid] = MakeBlock(bid, {0, 0, 50, 30});
        hints[bid].area_id = static_cast<Id>(a);
      }
      const Id b1 = static_cast<Id>((a - 1) * 3 + 1);
      const Id b2 = b1 + 1;
      const Id b3 = b1 + 2;
      conns[b1 * 10] = {b1 * 10, b1, 1, b2, 2};
      conns[b1 * 10 + 1] = {b1 * 10 + 1, b2, 1, b3, 2};
    }
    LayoutConfig cfg;
    cfg.max_total_nodes_budget = 6;  // < 12 total nodes across 4 Areas
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints, cfg);
    CHECK(res.skipped_due_to_budget);
  }

  // 3. Tier 2 locked obstacle avoidance must recompute placed_areas bounds.
  {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = MakeBlock(1, {0, 0, 60, 40});
    blocks[2] = MakeBlock(2, {120, 0, 180, 40});
    // Dense locked cage enclosing the arranged centroid so Tier 1 escalates to Tier 2.
    Id lid = 100;
    std::unordered_map<Id, BlockLayoutHint> hints;
    hints[1].area_id = 1;
    hints[2].area_id = 1;
    for (int gx = -5; gx <= 5; ++gx) {
      for (int gy = -5; gy <= 5; ++gy) {
        blocks[lid] = {lid,
                       {gx * 85.0 - 35.0, gy * 65.0 - 25.0, gx * 85.0 + 35.0,
                        gy * 65.0 + 25.0},
                       {}};
        hints[lid].locked = true;
        ++lid;
      }
    }
    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 1, 1, 2, 2};
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints);
    CHECK(res.area_rects.size() == 1);
    const Rect ar = res.area_rects[0].second;
    const auto rmap = ToRectMap(res.block_rects);
    for (Id bid : {Id{1}, Id{2}}) {
      const Rect& br = rmap.at(bid);
      CHECK(ar.l <= br.l && ar.t <= br.t && ar.r >= br.r && ar.b >= br.b);
    }
  }
}

void TestAsyncLayoutBatchContracts() {
  // 1. UpdateBlockPins removing a pin inside ApplyLayoutBatch cleans state, and
  //    unmentioned dirty_ connectors still drain on the worker instead of stalling.
  {
    LocalOrthogonalRouter init;
    init.AddBlock({1, {0, 0, 60, 40}, {{1, 1.0, 0.5, kRight}, {2, 1.0, 0.8, kRight}}});
    init.AddBlock({2, {200, 0, 260, 40}, {{1, 0.0, 0.5, kLeft}}});
    init.AddBlock({3, {200, 120, 260, 160}, {{1, 0.0, 0.5, kLeft}}});
    init.AddConnector({10, 1, 1, 2, 1});
    init.AddConnector({11, 1, 2, 3, 1});
    init.RouteAllParallel();

    AsyncLocalRouter async(std::move(init));
    // Remove pin 2 on block 1 (kills conn 11) and move block 3 without restoring conn 10.
    std::vector<Pin> reduced_pins = {{1, 1.0, 0.5, kRight}};
    async.ApplyLayoutBatch({{3, {260, 160, 320, 200}}}, {{1, reduced_pins}}, {});
    CHECK(!async.view().all_conns().count(11));

    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (async.PendingCount() > 0 &&
           std::chrono::steady_clock::now() < deadline) {
      (void)async.Poll(64);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    (void)async.Poll(64);
    CHECK(async.PendingCount() == 0);
    CHECK(async.view().route(10).status == Status::kValid);
  }

  // 2. kSetRoute / AutoRouteConnectors preserves tight_nudged_conns_ on worker.
  {
    Config cfg;
    cfg.buffer = 10.0;
    cfg.tight_clearance = 2.0;
    cfg.nudge_distance = 10.0;
    cfg.min_track_gap = 2.0;
    LocalOrthogonalRouter init(cfg);
    // Corridor of height 20 between two obstacle blocks for 2 parallel lines.
    init.AddBlock({1, {0, 0, 40, 40}, {{1, 1.0, 0.5, kRight}}});
    init.AddBlock({2, {0, 50, 40, 90}, {{1, 1.0, 0.5, kRight}}});
    init.AddBlock({3, {260, 0, 300, 40}, {{1, 0.0, 0.5, kLeft}}});
    init.AddBlock({4, {260, 50, 300, 90}, {{1, 0.0, 0.5, kLeft}}});
    init.AddBlock({5, {100, -60, 180, 10}, {}});
    init.AddBlock({6, {100, 30, 180, 120}, {}});
    init.AddConnector({10, 1, 1, 3, 1});
    init.AddConnector({11, 2, 1, 4, 1});
    init.RouteAllParallel();

    AsyncLocalRouter async(std::move(init));
    (void)async.AutoRouteConnectors({10, 11});
    // Move an unrelated block and ensure worker finishes cleanly without exception.
    async.Move({{5, {100, -70, 180, 0}}});
    async.Settle();
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (async.PendingCount() > 0 &&
           std::chrono::steady_clock::now() < deadline) {
      (void)async.Poll(64);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    (void)async.Poll(64);
    CHECK(async.PendingCount() == 0);
  }
}

void TestLayeredLayoutCorridorHcgAndNsPorts() {
  auto count_proper_crossings = [](const std::vector<Point>& pa,
                                   const std::vector<Point>& pb) -> int {
    int cross = 0;
    constexpr double kEps = 1e-6;
    for (std::size_t i = 0; i + 1 < pa.size(); ++i) {
      const Point& a0 = pa[i];
      const Point& a1 = pa[i + 1];
      const bool a_h = std::abs(a0.y - a1.y) < kEps;
      const bool a_v = std::abs(a0.x - a1.x) < kEps;
      if (!a_h && !a_v) {
        continue;
      }
      for (std::size_t j = 0; j + 1 < pb.size(); ++j) {
        const Point& b0 = pb[j];
        const Point& b1 = pb[j + 1];
        const bool b_h = std::abs(b0.y - b1.y) < kEps;
        const bool b_v = std::abs(b0.x - b1.x) < kEps;
        if (a_h && b_v) {
          const double xlo = std::min(a0.x, a1.x);
          const double xhi = std::max(a0.x, a1.x);
          const double ylo = std::min(b0.y, b1.y);
          const double yhi = std::max(b0.y, b1.y);
          if (b0.x > xlo + kEps && b0.x < xhi - kEps &&
              a0.y > ylo + kEps && a0.y < yhi - kEps) {
            ++cross;
          }
        } else if (a_v && b_h) {
          const double ylo = std::min(a0.y, a1.y);
          const double yhi = std::max(a0.y, a1.y);
          const double xlo = std::min(b0.x, b1.x);
          const double xhi = std::max(b0.x, b1.x);
          if (a0.x > xlo + kEps && a0.x < xhi - kEps &&
              b0.y > ylo + kEps && b0.y < yhi - kEps) {
            ++cross;
          }
        }
      }
    }
    return cross;
  };

  auto to_route_map = [](const LayoutResult& res) {
    std::unordered_map<Id, std::vector<Point>> rmap;
    for (const auto& kv : res.layered_routes) {
      rmap.emplace(kv.first, kv.second);
    }
    return rmap;
  };

  auto verify_no_block_penetration = [](const LayoutResult& res) {
    constexpr double kEps = 0.5;
    for (const auto& rkv : res.layered_routes) {
      const auto& pts = rkv.second;
      CHECK(pts.size() >= 2);
      for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
        const Point& p0 = pts[i];
        const Point& p1 = pts[i + 1];
        const bool is_h = std::abs(p0.y - p1.y) < 1e-6;
        const bool is_v = std::abs(p0.x - p1.x) < 1e-6;
        CHECK(is_h || is_v);
        for (const auto& bkv : res.block_rects) {
          const Rect& r = bkv.second;
          if (is_h) {
            const double xlo = std::min(p0.x, p1.x);
            const double xhi = std::max(p0.x, p1.x);
            if (p0.y > r.t + kEps && p0.y < r.b - kEps &&
                xhi > r.l + kEps && xlo < r.r - kEps) {
              CHECK(false);
            }
          } else {
            const double ylo = std::min(p0.y, p1.y);
            const double yhi = std::max(p0.y, p1.y);
            if (p0.x > r.l + kEps && p0.x < r.r - kEps &&
                yhi > r.t + kEps && ylo < r.b - kEps) {
              CHECK(false);
            }
          }
        }
      }
    }
  };

  auto verify_no_distinct_net_collinear_overlap =
      [](const LayoutResult& res, const std::unordered_map<Id, Conn>& conns) {
        constexpr double kEps = 1e-3;
        for (std::size_t a = 0; a < res.layered_routes.size(); ++a) {
          const Conn& ca = conns.at(res.layered_routes[a].first);
          const auto& pa = res.layered_routes[a].second;
          for (std::size_t b = a + 1; b < res.layered_routes.size(); ++b) {
            const Conn& cb = conns.at(res.layered_routes[b].first);
            if (ca.src == cb.src && ca.sp == cb.sp) {
              continue;
            }
            const auto& pb = res.layered_routes[b].second;
            for (std::size_t i = 0; i + 1 < pa.size(); ++i) {
              const Point& a0 = pa[i];
              const Point& a1 = pa[i + 1];
              const bool ah = std::abs(a0.y - a1.y) < kEps;
              const bool av = std::abs(a0.x - a1.x) < kEps;
              for (std::size_t j = 0; j + 1 < pb.size(); ++j) {
                const Point& b0 = pb[j];
                const Point& b1 = pb[j + 1];
                const bool bh = std::abs(b0.y - b1.y) < kEps;
                const bool bv = std::abs(b0.x - b1.x) < kEps;
                if (ah && bh && std::abs(a0.y - b0.y) < kEps) {
                  const double ov =
                      std::min(std::max(a0.x, a1.x), std::max(b0.x, b1.x)) -
                      std::max(std::min(a0.x, a1.x), std::min(b0.x, b1.x));
                  CHECK(ov <= kEps);
                } else if (av && bv && std::abs(a0.x - b0.x) < kEps) {
                  const double ov =
                      std::min(std::max(a0.y, a1.y), std::max(b0.y, b1.y)) -
                      std::max(std::min(a0.y, a1.y), std::min(b0.y, b1.y));
                  CHECK(ov <= kEps);
                }
              }
            }
          }
        }
      };

  // Case 1: Overlapping downward & upward wire bundles (Mux 5-in + Demux 3-out).
  {
    std::unordered_map<Id, Block> blocks;
    for (Id i = 1; i <= 5; ++i) {
      blocks[i] = {i,
                   {0.0, static_cast<double>(i) * 55.0, 60.0,
                    static_cast<double>(i) * 55.0 + 36.0},
                   {{1, 1.0, 0.5, kRight}}};
    }
    blocks[6] = {6,
                 {180.0, 140.0, 190.0, 260.0},
                 {{1, 0.0, 0.1, kLeft},
                  {2, 0.0, 0.3, kLeft},
                  {3, 0.0, 0.5, kLeft},
                  {4, 0.0, 0.7, kLeft},
                  {5, 0.0, 0.9, kLeft},
                  {6, 1.0, 0.5, kRight}}};
    blocks[7] = {7,
                 {320.0, 160.0, 330.0, 240.0},
                 {{1, 0.0, 0.5, kLeft},
                  {2, 1.0, 0.2, kRight},
                  {3, 1.0, 0.5, kRight},
                  {4, 1.0, 0.8, kRight}}};
    for (Id i = 8; i <= 10; ++i) {
      const double y0 = 100.0 + static_cast<double>(i - 8) * 90.0;
      blocks[i] = {i,
                   {460.0, y0, 540.0, y0 + 36.0},
                   {{1, 0.0, 0.5, kLeft}}};
    }

    std::unordered_map<Id, Conn> conns;
    for (Id i = 1; i <= 5; ++i) {
      conns[i] = {i, i, 1, 6, i};
    }
    conns[6] = {6, 6, 6, 7, 1};
    conns[7] = {7, 7, 2, 8, 1};
    conns[8] = {8, 7, 3, 9, 1};
    conns[9] = {9, 7, 4, 10, 1};

    LayoutConfig cfg;
    cfg.base_col_gap = 90.0;
    cfg.row_gap = 28.0;
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, {}, cfg);
    CHECK(!res.skipped_due_to_budget);
    VerifyNoBlockOverlap(res.block_rects);
    const auto routes = to_route_map(res);
    for (Id cid = 1; cid <= 9; ++cid) {
      CHECK(routes.count(cid) == 1);
    }
    for (Id a = 1; a <= 5; ++a) {
      for (Id b = a + 1; b <= 5; ++b) {
        CHECK(count_proper_crossings(routes.at(a), routes.at(b)) == 0);
      }
    }
    for (Id a = 7; a <= 9; ++a) {
      for (Id b = a + 1; b <= 9; ++b) {
        CHECK(count_proper_crossings(routes.at(a), routes.at(b)) == 0);
      }
    }
  }

  // Case 2: Mixed E->W and E->N same-pin fanout shares a single vertical trunk X,
  // and rotated S->W block receives >= 16 px vertical lead-out with a 1-bend L.
  {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = {1, {0.0, 100.0, 70.0, 140.0}, {{1, 1.0, 0.5, kRight}}};
    blocks[2] = {2, {200.0, 20.0, 270.0, 60.0}, {{1, 0.0, 0.5, kLeft}}};
    blocks[3] = {3, {200.0, 120.0, 270.0, 160.0}, {{1, 0.0, 0.5, kLeft}}};
    blocks[4] = {4,
                 {200.0, 230.0, 240.0, 310.0},
                 {{1, 0.5, 0.0, kUp}, {2, 0.5, 1.0, kDown}}};
    blocks[5] = {5, {360.0, 295.0, 405.0, 335.0}, {{1, 0.0, 0.5, kLeft}}};

    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 1, 1, 2, 1};
    conns[2] = {2, 1, 1, 3, 1};
    conns[3] = {3, 1, 1, 4, 1};
    conns[4] = {4, 4, 2, 5, 1};

    LayoutConfig cfg;
    cfg.base_col_gap = 90.0;
    cfg.row_gap = 28.0;
    cfg.obstacle_buffer = 8.0;
    cfg.corridor_end_clearance = 10.0;
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, {}, cfg);
    CHECK(!res.skipped_due_to_budget);
    VerifyNoBlockOverlap(res.block_rects);

    const auto rmap = ToRectMap(res.block_rects);
    const auto routes = to_route_map(res);
    CHECK(routes.count(1) == 1);
    CHECK(routes.count(2) == 1);
    CHECK(routes.count(3) == 1);
    CHECK(routes.count(4) == 1);

    const double col1_l = std::min({rmap.at(2).l, rmap.at(3).l, rmap.at(4).l});
    std::vector<double> trunk_xs;
    for (Id cid : {Id{1}, Id{2}, Id{3}}) {
      const auto& pts = routes.at(cid);
      bool found_vert = false;
      for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
        if (std::abs(pts[i].x - pts[i + 1].x) < 1e-6 &&
            std::abs(pts[i].y - pts[i + 1].y) > 1.0 &&
            pts[i].x > rmap.at(1).r + 1.0 && pts[i].x < col1_l - 1.0) {
          trunk_xs.push_back(pts[i].x);
          found_vert = true;
          break;
        }
      }
      if (!found_vert) {
        // Aligned straight E->W wire (collinear across the shared trunk X).
        CHECK(pts.size() == 2);
        CHECK(std::abs(pts[0].y - pts[1].y) < 1e-6);
      }
    }
    CHECK(trunk_xs.size() >= 2);
    for (std::size_t i = 1; i < trunk_xs.size(); ++i) {
      CHECK(std::abs(trunk_xs[0] - trunk_xs[i]) < 1e-6);
    }

    const double b5_west_y = 0.5 * (rmap.at(5).t + rmap.at(5).b);
    CHECK(b5_west_y - rmap.at(4).b >= 16.0 - 1e-6);
    CHECK(routes.at(4).size() == 3);
    verify_no_block_penetration(res);
    verify_no_distinct_net_collinear_overlap(res, conns);
  }

  // Case 1b: Multi-fanout HCG stub deduplication (1-to-8 fanout net vs single
  // spanning net must count 1 left physical crossing instead of 8).
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    // Block 1 (high) -> Block 10 (lowest): single crossing net [40 -> 520].
    // Block 2 (y=90) -> Blocks 3..9 + Block 11 (y=130..450): 8-way fanout from one pin.
    blocks[1] = {1, {0.0, 20.0, 60.0, 50.0}, {{1, 1.0, 0.5, kRight}}};
    blocks[2] = {2, {0.0, 80.0, 60.0, 110.0}, {{1, 1.0, 0.5, kRight}}};
    for (Id i = 3; i <= 10; ++i) {
      const double y0 = 130.0 + static_cast<double>(i - 3) * 42.0;
      blocks[i] = {i, {200.0, y0, 260.0, y0 + 24.0}, {{1, 0.0, 0.5, kLeft}}};
      conns[i] = {i, 2, 1, i, 1};
    }
    blocks[11] = {11, {200.0, 500.0, 260.0, 530.0},
                  {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    blocks[10].pins.push_back({2, 1.0, 0.5, kRight});
    blocks[30] = {30,
                  {400.0, 440.0, 460.0, 530.0},
                  {{1, 0.0, 0.25, kLeft}, {2, 0.0, 0.75, kLeft}}};
    conns[1] = {1, 1, 1, 11, 1};
    conns[20] = {20, 10, 2, 30, 1};
    conns[21] = {21, 11, 2, 30, 2};

    for (const auto& kv : blocks) {
      BlockLayoutHint h;
      h.has_orig_pos = true;
      h.orig_center_y = 0.5 * (kv.second.rect.t + kv.second.rect.b);
      hints[kv.first] = h;
    }

    LayoutConfig cfg;
    cfg.base_col_gap = 90.0;
    cfg.row_gap = 20.0;
    cfg.max_crossing_sweeps = 0;
    cfg.preserve_mental_map_ties = true;
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints, cfg);
    CHECK(!res.skipped_due_to_budget);
    VerifyNoBlockOverlap(res.block_rects);
    verify_no_block_penetration(res);
    verify_no_distinct_net_collinear_overlap(res, conns);
    const auto routes = to_route_map(res);
    CHECK(routes.size() == conns.size());
    const auto find_vx = [&](Id cid) -> double {
      const auto& pts = routes.at(cid);
      for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
        if (std::abs(pts[i].x - pts[i + 1].x) < 1e-6 &&
            std::abs(pts[i].y - pts[i + 1].y) > 1.0) {
          return pts[i].x;
        }
      }
      return -1e18;
    };
    const double vx1 = find_vx(1);
    double vx2 = -1e18;
    for (Id i = 3; i <= 10; ++i) {
      const double vx = find_vx(i);
      if (vx > 0.0) {
        vx2 = vx;
        break;
      }
    }
    CHECK(vx1 > 0.0 && vx2 > 0.0);
    // Deduplicating left_ys avoids inflating 1 physical stub crossing into 8,
    // so Net 1 strictly wins track left of Net 2 (vx1 < vx2).
    CHECK(vx1 < vx2);

    std::vector<Point> unique_cross_pts;
    const auto& pa = routes.at(1);
    for (Id i = 3; i <= 10; ++i) {
      const auto& pb = routes.at(i);
      for (std::size_t ai = 0; ai + 1 < pa.size(); ++ai) {
        const Point& a0 = pa[ai];
        const Point& a1 = pa[ai + 1];
        const bool av = std::abs(a0.x - a1.x) < 1e-6;
        for (std::size_t bi = 0; bi + 1 < pb.size(); ++bi) {
          const Point& b0 = pb[bi];
          const Point& b1 = pb[bi + 1];
          const bool bh = std::abs(b0.y - b1.y) < 1e-6;
          if (av && bh) {
            const double xlo = std::min(b0.x, b1.x);
            const double xhi = std::max(b0.x, b1.x);
            const double ylo = std::min(a0.y, a1.y);
            const double yhi = std::max(a0.y, a1.y);
            if (a0.x > xlo + 1e-6 && a0.x < xhi - 1e-6 &&
                b0.y > ylo + 1e-6 && b0.y < yhi - 1e-6) {
              const Point cp{a0.x, b0.y};
              bool dup = false;
              for (const Point& ep : unique_cross_pts) {
                if (std::abs(ep.x - cp.x) < 1e-3 &&
                    std::abs(ep.y - cp.y) < 1e-3) {
                  dup = true;
                  break;
                }
              }
              if (!dup) {
                unique_cross_pts.push_back(cp);
              }
            }
          }
        }
      }
    }
    CHECK(unique_cross_pts.size() <= 1);
  }

  // Case 1c: HCG cycle-breaking path & narrow-corridor HCG track compression.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    // Construct overlapping opposing/cyclic left-right intervals in one corridor.
    for (Id i = 1; i <= 4; ++i) {
      const double y = static_cast<double>(i - 1) * 50.0;
      blocks[i] = {i, {0.0, y, 50.0, y + 30.0}, {{1, 1.0, 0.5, kRight}}};
      blocks[10 + i] = {
          10 + i, {200.0, y, 250.0, y + 30.0}, {{1, 0.0, 0.5, kLeft}}};
    }
    conns[1] = {1, 1, 1, 13, 1};
    conns[2] = {2, 2, 1, 11, 1};
    conns[3] = {3, 3, 1, 14, 1};
    conns[4] = {4, 4, 1, 12, 1};
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, {}, LayoutConfig{});
    CHECK(!res.skipped_due_to_budget);
    VerifyNoBlockOverlap(res.block_rects);
    verify_no_block_penetration(res);
    verify_no_distinct_net_collinear_overlap(res, conns);
  }
  {
    // Narrow corridor with a transitive HCG chain of 12 staggered blocks.
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    for (Id i = 1; i <= 12; ++i) {
      const double yl = static_cast<double>(i - 1) * 32.0;
      const double yr = static_cast<double>(i) * 32.0 + 16.0;
      blocks[i] = {i, {0.0, yl, 40.0, yl + 20.0}, {{1, 1.0, 0.5, kRight}}};
      blocks[20 + i] = {
          20 + i, {120.0, yr, 160.0, yr + 20.0}, {{1, 0.0, 0.5, kLeft}}};
      conns[i] = {i, i, 1, 20 + i, 1};
      hints[i].has_orig_pos = true;
      hints[i].orig_center_y = yl + 10.0;
      hints[20 + i].has_orig_pos = true;
      hints[20 + i].orig_center_y = yr + 10.0;
    }
    LayoutConfig cfg;
    cfg.base_col_gap = 20.0;
    cfg.max_col_gap = 28.0;
    cfg.corridor_end_clearance = 4.0;
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints, cfg);
    CHECK(!res.skipped_due_to_budget);
    VerifyNoBlockOverlap(res.block_rects);
    verify_no_block_penetration(res);
    verify_no_distinct_net_collinear_overlap(res, conns);
  }

  // Case 2b: E->S, N->W routing + distant S->W block must NOT be dragged down
  // across hundreds of pixels by the post-BK N/S clearance window.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    // E->S and N->W clean corridor routing.
    blocks[1] = {1, {0.0, 260.0, 60.0, 300.0}, {{1, 1.0, 0.5, kRight}}};
    blocks[2] = {2, {160.0, 120.0, 220.0, 180.0}, {{1, 0.5, 1.0, kDown}}};
    blocks[3] = {3, {0.0, 420.0, 60.0, 480.0}, {{1, 0.5, 0.0, kUp}}};
    blocks[4] = {4, {160.0, 340.0, 220.0, 380.0}, {{1, 0.0, 0.5, kLeft}}};
    conns[1] = {1, 1, 1, 2, 1};  // E -> S
    conns[2] = {2, 3, 1, 4, 1};  // N -> W
    for (const auto& kv : blocks) {
      hints[kv.first].has_orig_pos = true;
      hints[kv.first].orig_center_y = 0.5 * (kv.second.rect.t + kv.second.rect.b);
    }

    const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints, LayoutConfig{});
    CHECK(!res.skipped_due_to_budget);
    VerifyNoBlockOverlap(res.block_rects);
    verify_no_block_penetration(res);
    verify_no_distinct_net_collinear_overlap(res, conns);
    const auto routes = to_route_map(res);
    CHECK(routes.count(1) == 1);
    CHECK(routes.count(2) == 1);
  }
  {
    // Single connected component where Target 5 sits at top (anchored high by
    // E->W into 7) while South-source 6 sits far below tall block 10 (>= 350 px);
    // post-BK N/S window must NOT drag Target 5 down below Block 6.
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    blocks[10] = {10, {0.0, 0.0, 60.0, 320.0}, {{1, 1.0, 0.8, kRight}}};
    blocks[6] = {6, {0.0, 360.0, 60.0, 420.0}, {{1, 0.5, 1.0, kDown}}};
    blocks[5] = {5,
                 {160.0, 0.0, 220.0, 40.0},
                 {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    blocks[8] = {8,
                 {160.0, 240.0, 220.0, 280.0},
                 {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    blocks[7] = {7,
                 {320.0, 0.0, 380.0, 60.0},
                 {{1, 0.0, 0.25, kLeft}, {2, 0.0, 0.75, kLeft}}};
    conns[1] = {1, 10, 1, 8, 1};
    conns[2] = {2, 8, 2, 7, 2};
    conns[3] = {3, 6, 1, 5, 1};  // distant S -> W
    conns[4] = {4, 5, 2, 7, 1};  // E -> W anchor keeping 5 high
    for (const auto& kv : blocks) {
      hints[kv.first].has_orig_pos = true;
      hints[kv.first].orig_center_y = 0.5 * (kv.second.rect.t + kv.second.rect.b);
    }
    LayoutConfig cfg;
    cfg.max_crossing_sweeps = 0;
    cfg.preserve_mental_map_ties = true;
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints, cfg);
    CHECK(!res.skipped_due_to_budget);
    VerifyNoBlockOverlap(res.block_rects);
    verify_no_block_penetration(res);
    verify_no_distinct_net_collinear_overlap(res, conns);
    const auto rmap = ToRectMap(res.block_rects);
    CHECK(rmap.at(5).b < rmap.at(6).t);
  }

  // Case 2c: Dual same-side North/South ports share a gap without horizontal
  // collinear overlap, large obstacle_buffer=12 respects unified N/S padding,
  // and constrained tight multi-N/S gap falls back cleanly.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    // Block 1 has two South pins; Blocks 4, 5 are right-column destinations.
    blocks[1] = {1,
                 {0.0, 0.0, 80.0, 50.0},
                 {{1, 0.25, 1.0, kDown}, {2, 0.75, 1.0, kDown}}};
    blocks[2] = {2, {0.0, 120.0, 60.0, 160.0}, {{1, 1.0, 0.5, kRight}}};
    blocks[3] = {3, {0.0, 180.0, 60.0, 220.0}, {{1, 1.0, 0.5, kRight}}};
    // Block 6 has two North pins receiving E->N from Blocks 2 and 3.
    blocks[4] = {4, {200.0, 60.0, 260.0, 100.0}, {{1, 0.0, 0.5, kLeft}}};
    blocks[5] = {5, {200.0, 120.0, 260.0, 160.0}, {{1, 0.0, 0.5, kLeft}}};
    blocks[6] = {6,
                 {200.0, 240.0, 280.0, 290.0},
                 {{1, 0.25, 0.0, kUp}, {2, 0.75, 0.0, kUp}}};
    conns[1] = {1, 1, 1, 4, 1};
    conns[2] = {2, 1, 2, 5, 1};
    conns[3] = {3, 2, 1, 6, 1};
    conns[4] = {4, 3, 1, 6, 2};

    LayoutConfig cfg;
    cfg.base_col_gap = 80.0;
    cfg.obstacle_buffer = 12.0;
    cfg.corridor_end_clearance = 10.0;
    cfg.row_gap = 4.0;
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, {}, cfg);
    CHECK(!res.skipped_due_to_budget);
    VerifyNoBlockOverlap(res.block_rects);
    verify_no_block_penetration(res);
    verify_no_distinct_net_collinear_overlap(res, conns);
    const auto routes = to_route_map(res);
    CHECK(routes.size() == 4);
    CHECK(count_proper_crossings(routes.at(1), routes.at(2)) == 0);
    CHECK(count_proper_crossings(routes.at(3), routes.at(4)) == 0);
  }
  {
    // Bounded tight inter-block gap with 12 distinct South ports cannot fit
    // >= 4 px horizontal channel spacing and must fall back cleanly.
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    Block top_blk{1, {0.0, 0.0, 120.0, 40.0}, {}};
    for (Id p = 1; p <= 12; ++p) {
      top_blk.pins.push_back(
          {p, static_cast<double>(p) / 13.0, 1.0, kDown});
      blocks[10 + p] = {10 + p,
                        {220.0, 60.0 + static_cast<double>(p) * 32.0, 270.0,
                         84.0 + static_cast<double>(p) * 32.0},
                        {{1, 0.0, 0.5, kLeft}}};
      conns[p] = {p, 1, p, 10 + p, 1};
    }
    blocks[1] = std::move(top_blk);
    // Anchor Block 2 directly below Block 1 in column 0 by wiring it into
    // layer-1 Block 22 so pull_sources_right keeps it in column 0, bounding the
    // inter-block gap below Block 1 on both sides.
    blocks[2] = {2, {0.0, 200.0, 120.0, 240.0}, {{1, 1.0, 0.5, kRight}}};
    blocks[22].pins.push_back({2, 0.0, 0.75, kLeft});
    conns[99] = {99, 2, 1, 22, 2};
    for (const auto& kv : blocks) {
      hints[kv.first].has_orig_pos = true;
      hints[kv.first].orig_center_y = 0.5 * (kv.second.rect.t + kv.second.rect.b);
    }

    LayoutConfig cfg;
    cfg.row_gap = 4.0;
    cfg.corridor_end_clearance = 10.0;
    cfg.obstacle_buffer = 8.0;
    cfg.max_crossing_sweeps = 0;
    cfg.preserve_mental_map_ties = true;
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints, cfg);
    CHECK(!res.skipped_due_to_budget);
    VerifyNoBlockOverlap(res.block_rects);
    verify_no_block_penetration(res);
    verify_no_distinct_net_collinear_overlap(res, conns);
    CHECK(res.fallback_route_conns.size() >= 12);
  }

  // Case 3: Stress test with 160 overlapping edges in a single cluster
  // (exercises C > 128 directional O(C log C) fallback for downward, upward,
  // and mixed-direction clusters with full pairwise checks).
  auto run_large_cluster_stress = [&](int mode) {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    constexpr Id kCount = 160;
    for (Id i = 1; i <= kCount; ++i) {
      double y_left = 0.0;
      double y_right = 0.0;
      if (mode == 0) {
        y_left = static_cast<double>(i - 1) * 40.0;
        y_right = 8000.0 + static_cast<double>(i - 1) * 40.0;
      } else if (mode == 1) {
        y_left = 8000.0 + static_cast<double>(i - 1) * 40.0;
        y_right = static_cast<double>(i - 1) * 40.0;
      } else {
        if (i <= kCount / 2) {
          y_left = static_cast<double>(i - 1) * 40.0;
          y_right = 8000.0 + static_cast<double>(i - 1) * 40.0;
        } else {
          const Id j = i - kCount / 2;
          y_left = 8000.0 + static_cast<double>(j - 1) * 40.0;
          y_right = static_cast<double>(j - 1) * 40.0;
        }
      }
      blocks[i] = {i, {0.0, y_left, 50.0, y_left + 24.0}, {{1, 1.0, 0.5, kRight}}};
      blocks[kCount + i] = {kCount + i,
                            {260.0, y_right, 310.0, y_right + 24.0},
                            {{1, 0.0, 0.5, kLeft}}};
      conns[i] = {i, i, 1, kCount + i, 1};
      hints[i].has_orig_pos = true;
      hints[i].orig_center_y = y_left + 12.0;
      hints[kCount + i].has_orig_pos = true;
      hints[kCount + i].orig_center_y = y_right + 12.0;
    }

    LayoutConfig cfg;
    cfg.base_col_gap = 200.0;
    cfg.row_gap = 12.0;
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints, cfg);
    CHECK(!res.skipped_due_to_budget);
    VerifyNoBlockOverlap(res.block_rects);
    verify_no_block_penetration(res);
    verify_no_distinct_net_collinear_overlap(res, conns);
    const auto routes = to_route_map(res);
    CHECK(routes.size() == kCount);
    if (mode < 2) {
      for (Id i = 1; i <= kCount; ++i) {
        for (Id j = i + 1; j <= kCount; ++j) {
          CHECK(count_proper_crossings(routes.at(i), routes.at(j)) == 0);
        }
      }
    }
  };
  run_large_cluster_stress(0);  // Downward cluster (dir_score > 0).
  run_large_cluster_stress(1);  // Upward cluster (dir_score < 0).
  run_large_cluster_stress(2);  // Mixed-direction cluster.
}

std::unordered_map<Id, Rect> BuildFinalRectMap(
    const std::unordered_map<Id, Block>& blocks,
    const LayoutResult& res) {
  std::unordered_map<Id, Rect> final_rects;
  final_rects.reserve(blocks.size());
  for (const auto& kv : blocks) {
    final_rects.emplace(kv.first, kv.second.rect);
  }
  for (const auto& kv : res.block_rects) {
    final_rects[kv.first] = kv.second;
  }
  return final_rects;
}

void VerifyDisjointRoutesAndFallback(
    const LayoutResult& res, const std::unordered_map<Id, Conn>& conns) {
  std::set<Id> layered_ids;
  for (const auto& kv : res.layered_routes) {
    CHECK(layered_ids.insert(kv.first).second);
  }
  std::set<Id> fallback_ids;
  for (Id cid : res.fallback_route_conns) {
    CHECK(fallback_ids.insert(cid).second);
    CHECK(layered_ids.count(cid) == 0);
  }
  CHECK(layered_ids.size() + fallback_ids.size() == conns.size());
  for (const auto& kv : conns) {
    CHECK(layered_ids.count(kv.first) == 1 ||
          fallback_ids.count(kv.first) == 1);
  }
}

void VerifyElectricalRouteGeometry(
    const Conn& c, const std::vector<Point>& pts,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Rect>& rects) {
  CHECK(pts.size() >= 2);
  for (const Point& pt : pts) {
    CHECK(std::isfinite(pt.x) && std::isfinite(pt.y));
  }
  auto find_pin_in = [](const Block& b, Id pid) -> Pin {
    for (const Pin& p : b.pins) {
      if (p.id == pid) {
        return p;
      }
    }
    CHECK(false);
    return {};
  };
  auto pin_world = [](Rect r, Pin p) -> Point {
    return {p.x == 1.0 ? r.r : r.l + p.x * (r.r - r.l),
            p.y == 1.0 ? r.b : r.t + p.y * (r.b - r.t)};
  };
  const Pin sp = find_pin_in(blocks.at(c.src), c.sp);
  const Pin dp = find_pin_in(blocks.at(c.dst), c.dp);
  const Rect& sr = rects.at(c.src);
  const Rect& dr = rects.at(c.dst);
  const Point a = pin_world(sr, sp);
  const Point b = pin_world(dr, dp);
  CHECK(std::abs(pts.front().x - a.x) <= 1e-6 &&
        std::abs(pts.front().y - a.y) <= 1e-6);
  CHECK(std::abs(pts.back().x - b.x) <= 1e-6 &&
        std::abs(pts.back().y - b.y) <= 1e-6);

  auto ortho_dir = [](Point u, Point v) -> unsigned {
    if (u == v) {
      return 0;
    }
    if (u.x == v.x) {
      return u.y < v.y ? kDown : kUp;
    }
    if (u.y == v.y) {
      return u.x < v.x ? kRight : kLeft;
    }
    return 0;
  };
  auto coaxial = [](unsigned d1, unsigned d2) -> bool {
    return ((d1 & (kLeft | kRight)) && (d2 & (kLeft | kRight))) ||
           ((d1 & (kUp | kDown)) && (d2 & (kUp | kDown)));
  };
  auto segs_touch_or_overlap = [](Point a0, Point a1, Point b0,
                                  Point b1) -> bool {
    constexpr double kEps = 1e-6;
    const bool ah = std::abs(a0.y - a1.y) <= kEps;
    const bool av = std::abs(a0.x - a1.x) <= kEps;
    const bool bh = std::abs(b0.y - b1.y) <= kEps;
    const bool bv = std::abs(b0.x - b1.x) <= kEps;
    if (ah && bh) {
      if (std::abs(a0.y - b0.y) > kEps) {
        return false;
      }
      return std::max(std::min(a0.x, a1.x), std::min(b0.x, b1.x)) <=
             std::min(std::max(a0.x, a1.x), std::max(b0.x, b1.x)) + kEps;
    }
    if (av && bv) {
      if (std::abs(a0.x - b0.x) > kEps) {
        return false;
      }
      return std::max(std::min(a0.y, a1.y), std::min(b0.y, b1.y)) <=
             std::min(std::max(a0.y, a1.y), std::max(b0.y, b1.y)) + kEps;
    }
    if (ah && bv) {
      const double hx0 = std::min(a0.x, a1.x);
      const double hx1 = std::max(a0.x, a1.x);
      const double hy = 0.5 * (a0.y + a1.y);
      const double vx = 0.5 * (b0.x + b1.x);
      const double vy0 = std::min(b0.y, b1.y);
      const double vy1 = std::max(b0.y, b1.y);
      return vx >= hx0 - kEps && vx <= hx1 + kEps && hy >= vy0 - kEps &&
             hy <= vy1 + kEps;
    }
    if (av && bh) {
      const double hx0 = std::min(b0.x, b1.x);
      const double hx1 = std::max(b0.x, b1.x);
      const double hy = 0.5 * (b0.y + b1.y);
      const double vx = 0.5 * (a0.x + a1.x);
      const double vy0 = std::min(a0.y, a1.y);
      const double vy1 = std::max(a0.y, a1.y);
      return vx >= hx0 - kEps && vx <= hx1 + kEps && hy >= vy0 - kEps &&
             hy <= vy1 + kEps;
    }
    return false;
  };

  for (std::size_t j = 1; j < pts.size(); ++j) {
    const unsigned dir = ortho_dir(pts[j - 1], pts[j]);
    CHECK(dir != 0);
    if (j + 1 < pts.size()) {
      const unsigned ndir = ortho_dir(pts[j], pts[j + 1]);
      CHECK(ndir != 0);
      CHECK(!coaxial(dir, ndir));
    }
    for (std::size_t k = j + 2; k < pts.size(); ++k) {
      CHECK(!segs_touch_or_overlap(pts[j - 1], pts[j], pts[k - 1], pts[k]));
    }
    const Rect seg_box = Box(pts[j - 1], pts[j]);
    for (const auto& rkv : rects) {
      const Rect& r = rkv.second;
      const bool crosses = seg_box.r > r.l + 1e-6 && seg_box.l < r.r - 1e-6 &&
                           seg_box.b > r.t + 1e-6 && seg_box.t < r.b - 1e-6;
      if (crosses) {
        const bool own_src = (rkv.first == c.src && j == 1 && r.Inside(a));
        const bool own_dst =
            (rkv.first == c.dst && j + 1 == pts.size() && r.Inside(b));
        CHECK(own_src || own_dst);
      }
    }
  }
}

void TestElectricalAutoLayoutPureControlZeroRegression() {
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {200, 140, 260, 180}, {{1, 1.0, 0.5, kRight}}};
  blocks[2] = {2, {40, 20, 100, 60},
               {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[3] = {3, {360, 40, 420, 80},
               {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[4] = {4, {120, 220, 180, 260},
               {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};

  std::unordered_map<Id, Conn> conns;
  conns[10] = {10, 1, 1, 2, 1};
  conns[11] = {11, 2, 2, 3, 1};
  conns[12] = {12, 3, 2, 4, 1};
  conns[13] = {13, 4, 2, 2, 1};

  std::unordered_map<Id, BlockLayoutHint> hints;
  hints[4].is_state_or_delay = true;

  auto check_equal_layout = [&](const LayoutResult& a, const LayoutResult& b) {
    CHECK(a.primary_route_method == b.primary_route_method);
    CHECK(a.block_rects.size() == b.block_rects.size());
    for (std::size_t i = 0; i < b.block_rects.size(); ++i) {
      CHECK(a.block_rects[i].first == b.block_rects[i].first);
      CHECK(a.block_rects[i].second.l == b.block_rects[i].second.l);
      CHECK(a.block_rects[i].second.t == b.block_rects[i].second.t);
      CHECK(a.block_rects[i].second.r == b.block_rects[i].second.r);
      CHECK(a.block_rects[i].second.b == b.block_rects[i].second.b);
    }
    CHECK(a.block_flipped_states == b.block_flipped_states);
    CHECK(a.area_rects.size() == b.area_rects.size());
    CHECK(a.fallback_route_conns == b.fallback_route_conns);
    CHECK(a.layered_routes.size() == b.layered_routes.size());
    for (std::size_t i = 0; i < b.layered_routes.size(); ++i) {
      CHECK(a.layered_routes[i].first == b.layered_routes[i].first);
      CHECK(a.layered_routes[i].second == b.layered_routes[i].second);
    }
  };

  LayoutConfig cfg;
  const LayoutResult ref = ComputeLayeredLayout(blocks, conns, hints, cfg);
  const LayoutResult disp = ComputeAutoLayout(blocks, conns, hints, cfg);
  CHECK(disp.primary_route_method == RouteMethod::kLayered);
  check_equal_layout(disp, ref);

  // Disabling electrical layout must produce identical block rects and routes
  // to direct ComputeLayeredLayout even when physical hints are present.
  std::unordered_map<Id, EdgeLayoutHint> phys_edge_hints;
  for (const auto& kv : conns) {
    EdgeLayoutHint eh;
    eh.is_physical = true;
    eh.physical_domain = LayoutPhysicalDomain::kElectrical;
    phys_edge_hints.emplace(kv.first, eh);
  }
  LayoutConfig disabled_cfg = cfg;
  disabled_cfg.enable_electrical_layout = false;
  const LayoutResult disabled_ref = ComputeLayeredLayout(
      blocks, conns, hints, disabled_cfg, phys_edge_hints);
  const LayoutResult disabled_res = ComputeAutoLayout(
      blocks, conns, hints, disabled_cfg, phys_edge_hints);
  CHECK(disabled_res.primary_route_method == RouteMethod::kLayered);
  check_equal_layout(disabled_res, disabled_ref);
  check_equal_layout(disabled_res, ref);
}

void TestElectricalEquipotentialNetUnionFindAndRailDetection() {
  std::unordered_map<Id, Block> blocks;
  for (Id id = 1; id <= 8; ++id) {
    blocks[id] = {id,
                  {static_cast<double>(id * 80), 0.0,
                   static_cast<double>(id * 80 + 40), 40.0},
                  {{1, 0.0, 0.5, kLeft},
                   {2, 1.0, 0.5, kRight},
                   {3, 0.5, 1.0, kDown}}};
  }

  std::unordered_map<Id, BlockLayoutHint> hints;
  for (Id id = 1; id <= 8; ++id) {
    hints[id].is_physical = true;
    hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
  }
  hints[1].electrical_role = ElectricalRole::kPowerRail;
  hints[8].electrical_role = ElectricalRole::kGroundRef;

  std::unordered_map<Id, Conn> conns;
  conns[101] = {101, 1, 2, 2, 1};
  conns[102] = {102, 2, 1, 3, 1};
  conns[103] = {103, 8, 3, 4, 3};
  conns[104] = {104, 4, 3, 5, 3};
  conns[105] = {105, 6, 3, 7, 3};
  conns[106] = {106, 7, 3, 2, 3};
  conns[107] = {107, 2, 3, 3, 3};
  conns[108] = {108, 4, 2, 5, 1};

  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  for (const auto& kv : conns) {
    EdgeLayoutHint eh;
    eh.is_physical = true;
    eh.physical_domain = LayoutPhysicalDomain::kElectrical;
    edge_hints.emplace(kv.first, eh);
  }

  LayoutConfig cfg;
  cfg.rail_fanout_threshold = 4;
  const std::vector<EquipotentialNet> nets =
      BuildEquipotentialNets(blocks, conns, hints, edge_hints, cfg);
  CHECK(nets.size() == 4);

  bool saw_power = false;
  bool saw_ground = false;
  bool saw_fanout_rail = false;
  bool saw_normal = false;
  for (const EquipotentialNet& net : nets) {
    CHECK(net.domain == LayoutPhysicalDomain::kElectrical);
    if (net.is_power_rail) {
      saw_power = true;
      CHECK(net.is_rail);
      CHECK(net.terminals.size() == 3);
      CHECK(net.conn_ids.size() == 2);
    } else if (net.is_ground_rail) {
      saw_ground = true;
      CHECK(net.is_rail);
      CHECK(net.terminals.size() == 3);
      CHECK(net.conn_ids.size() == 2);
    } else if (net.is_rail) {
      saw_fanout_rail = true;
      CHECK(net.terminals.size() == 4);
      CHECK(net.conn_ids.size() == 3);
    } else {
      saw_normal = true;
      CHECK(net.terminals.size() == 2);
      CHECK(net.conn_ids.size() == 1);
    }
  }
  CHECK(saw_power && saw_ground && saw_fanout_rail && saw_normal);

  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.primary_route_method == RouteMethod::kElectrical);
  CHECK(res.block_rects.size() == blocks.size());
  VerifyNoBlockOverlap(res.block_rects);
  VerifyDisjointRoutesAndFallback(res, conns);
  CHECK(!res.layered_routes.empty());
  const auto final_rects = BuildFinalRectMap(blocks, res);
  for (const auto& kv : res.layered_routes) {
    VerifyElectricalRouteGeometry(conns.at(kv.first), kv.second, blocks,
                                  final_rects);
  }
}

void TestElectricalHvwRsmtStaggeredThreeWayTJunctions() {
  auto verify_staggered_tree = [](const std::vector<Point>& pts,
                                  double grid_snap,
                                  bool require_staggered) {
    const SteinerTreeResult tree = BuildHvwRsmtWithStaggeredT(pts, grid_snap);
    CHECK(!tree.segments.empty());
    if (require_staggered) {
      CHECK(tree.staggered_junction_count >= 1);
    }

    auto key_of = [](Point p) -> std::pair<std::int64_t, std::int64_t> {
      return {static_cast<std::int64_t>(std::llround(p.x * 1e4)),
              static_cast<std::int64_t>(std::llround(p.y * 1e4))};
    };
    std::map<std::pair<std::int64_t, std::int64_t>, std::size_t> deg;
    std::map<std::pair<std::int64_t, std::int64_t>,
             std::vector<std::pair<std::int64_t, std::int64_t>>>
        adj;
    for (const SteinerSegment& s : tree.segments) {
      const bool horiz = std::abs(s.a.y - s.b.y) <= 1e-4;
      const bool vert = std::abs(s.a.x - s.b.x) <= 1e-4;
      CHECK(horiz || vert);
      CHECK(std::abs(s.a.x - s.b.x) + std::abs(s.a.y - s.b.y) > 1e-4);
      const auto ka = key_of(s.a);
      const auto kb = key_of(s.b);
      deg[ka]++;
      deg[kb]++;
      adj[ka].push_back(kb);
      adj[kb].push_back(ka);
    }
    for (const auto& kv : deg) {
      CHECK(kv.second <= 3);
    }

    std::set<std::pair<std::int64_t, std::int64_t>> visited;
    std::queue<std::pair<std::int64_t, std::int64_t>> q;
    q.push(key_of(pts.front()));
    visited.insert(key_of(pts.front()));
    while (!q.empty()) {
      const auto u = q.front();
      q.pop();
      for (const auto& v : adj[u]) {
        if (visited.insert(v).second) {
          q.push(v);
        }
      }
    }
    for (const Point& p : pts) {
      CHECK(visited.count(key_of(p)) == 1);
    }
  };

  verify_staggered_tree(
      {{0.0, 50.0}, {100.0, 50.0}, {50.0, 0.0}, {50.0, 100.0}}, 5.0, true);
  verify_staggered_tree(
      {{0.0, 40.0}, {120.0, 40.0}, {60.0, 0.0}, {60.0, 100.0}, {160.0, 90.0}},
      5.0, false);

  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {0, 40, 40, 80}, {{1, 1.0, 0.5, kRight}}};
  blocks[2] = {2, {180, 40, 220, 80}, {{1, 0.0, 0.5, kLeft}}};
  blocks[3] = {3, {90, 0, 130, 30}, {{1, 0.5, 1.0, kDown}}};
  blocks[4] = {4, {90, 120, 130, 150}, {{1, 0.5, 0.0, kUp}}};
  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 1, 1, 2, 1};
  conns[2] = {2, 1, 1, 3, 1};
  conns[3] = {3, 1, 1, 4, 1};
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  for (Id id = 1; id <= 4; ++id) {
    hints[id].is_physical = true;
    hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
  }
  for (Id cid = 1; cid <= 3; ++cid) {
    edge_hints[cid].is_physical = true;
    edge_hints[cid].physical_domain = LayoutPhysicalDomain::kElectrical;
  }
  LayoutConfig cfg;
  cfg.rail_fanout_threshold = 10;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.primary_route_method == RouteMethod::kElectrical);
  VerifyNoBlockOverlap(res.block_rects);
  VerifyDisjointRoutesAndFallback(res, conns);
  CHECK(!res.layered_routes.empty());
  const auto final_rects = BuildFinalRectMap(blocks, res);
  for (const auto& kv : res.layered_routes) {
    VerifyElectricalRouteGeometry(conns.at(kv.first), kv.second, blocks,
                                  final_rects);
  }
}

void TestElectricalObstacleFallbackAndRouteMethodCommit() {
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {0, 0, 40, 40}, {{1, 1.0, 0.5, kRight}}};
  blocks[2] = {2, {140, 0, 180, 40}, {{1, 0.0, 0.5, kLeft}}};
  blocks[3] = {3, {0, 140, 40, 180}, {{1, 1.0, 0.5, kRight}}};
  blocks[4] = {4, {260, 140, 300, 180}, {{1, 0.0, 0.5, kLeft}}};
  blocks[5] = {5, {120, 120, 180, 200}, {{1, 0.0, 0.5, kLeft}}};

  std::unordered_map<Id, Conn> conns;
  conns[10] = {10, 1, 1, 2, 1};
  conns[11] = {11, 3, 1, 4, 1};

  std::unordered_map<Id, BlockLayoutHint> hints;
  for (Id id = 1; id <= 5; ++id) {
    hints[id].is_physical = true;
    hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
  }
  hints[3].locked = true;
  hints[4].locked = true;
  hints[5].locked = true;

  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  edge_hints[10].is_physical = true;
  edge_hints[10].physical_domain = LayoutPhysicalDomain::kElectrical;
  edge_hints[11].is_physical = true;
  edge_hints[11].physical_domain = LayoutPhysicalDomain::kElectrical;

  LayoutConfig cfg;
  cfg.obstacle_buffer = 8.0;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.primary_route_method == RouteMethod::kElectrical);
  VerifyDisjointRoutesAndFallback(res, conns);
  const auto final_rects = BuildFinalRectMap(blocks, res);

  bool conn10_in_layered = false;
  for (const auto& kv : res.layered_routes) {
    if (kv.first == 10) {
      conn10_in_layered = true;
    }
    CHECK(kv.first != 11);
    VerifyElectricalRouteGeometry(conns.at(kv.first), kv.second, blocks,
                                  final_rects);
  }
  CHECK(conn10_in_layered);
  CHECK(std::find(res.fallback_route_conns.begin(),
                  res.fallback_route_conns.end(),
                  11) != res.fallback_route_conns.end());

  // Sync router commit + fallback.
  {
    LocalOrthogonalRouter router;
    for (Id id = 1; id <= 5; ++id) {
      router.AddBlock(blocks.at(id));
    }
    router.AddConnector(conns.at(10));
    router.AddConnector(conns.at(11));
    router.MoveBlocksBatch(res.block_rects);
    const std::vector<Id> rejected = router.ApplyLayeredRoutesBatch(
        res.layered_routes, res.primary_route_method, &res.route_methods);
    CHECK(rejected.empty());
    (void)router.AutoRouteConnectors(res.fallback_route_conns);

    const Route& r10 = router.route(10);
    const Route& r11 = router.route(11);
    CHECK(r10.status == Status::kValid);
    CHECK(r10.method == RouteMethod::kElectrical);
    CHECK(r11.status == Status::kValid);
    CHECK(r11.method != RouteMethod::kElectrical);
    VerifyElectricalRouteGeometry(conns.at(10), r10.points, blocks, final_rects);
    VerifyElectricalRouteGeometry(conns.at(11), r11.points, blocks, final_rects);
  }

  // Async router commit + fallback.
  {
    LocalOrthogonalRouter initial;
    for (Id id = 1; id <= 5; ++id) {
      initial.AddBlock(blocks.at(id));
    }
    initial.AddConnector(conns.at(10));
    initial.AddConnector(conns.at(11));
    AsyncLocalRouter async_router(std::move(initial));
    const std::vector<Id> finalized = async_router.ApplyLayeredLayoutAndFallback(
        res.block_rects, res.block_updated_pins, res.layered_routes,
        res.fallback_route_conns, res.primary_route_method, &res.route_methods);
    CHECK(finalized.size() == 2);
    const Route& r10 = async_router.view().route(10);
    const Route& r11 = async_router.view().route(11);
    CHECK(r10.status == Status::kValid);
    CHECK(r10.method == RouteMethod::kElectrical);
    CHECK(r11.status == Status::kValid);
    CHECK(r11.method != RouteMethod::kElectrical);
    VerifyElectricalRouteGeometry(conns.at(10), r10.points, blocks, final_rects);
    VerifyElectricalRouteGeometry(conns.at(11), r11.points, blocks, final_rects);
  }
}

void TestElectricalMultiPhysicsDomainGuardrail() {
  CHECK(SupportsElectricalPotentialAnchoring(LayoutPhysicalDomain::kElectrical));
  CHECK(!SupportsElectricalPotentialAnchoring(LayoutPhysicalDomain::kNone));
  CHECK(!SupportsElectricalPotentialAnchoring(LayoutPhysicalDomain::kMechanical));
  CHECK(!SupportsElectricalPotentialAnchoring(LayoutPhysicalDomain::kThermal));
  CHECK(!SupportsElectricalPotentialAnchoring(LayoutPhysicalDomain::kTwoPhase));

  std::unordered_map<Id, Block> blocks;
  for (Id id = 1; id <= 6; ++id) {
    blocks[id] = {id,
                  {static_cast<double>(id * 70), 0.0,
                   static_cast<double>(id * 70 + 40), 40.0},
                  {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  }
  std::unordered_map<Id, BlockLayoutHint> hints;
  for (Id id = 1; id <= 6; ++id) {
    hints[id].is_physical = true;
    hints[id].physical_domain = LayoutPhysicalDomain::kMechanical;
  }
  hints[1].electrical_role = ElectricalRole::kGroundRef;
  hints[6].physical_domain = LayoutPhysicalDomain::kElectrical;
  hints[6].secondary_physical_domain = LayoutPhysicalDomain::kMechanical;

  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  for (Id id = 1; id <= 5; ++id) {
    const Id cid = 100 + id;
    conns[cid] = {cid, id, 2, id + 1, 1};
    EdgeLayoutHint eh;
    eh.is_physical = true;
    eh.physical_domain = LayoutPhysicalDomain::kMechanical;
    edge_hints.emplace(cid, eh);
  }
  conns[110] = {110, 1, 2, 3, 1};
  conns[111] = {111, 1, 2, 4, 1};
  edge_hints[110] = {0.0, 0.0, true, LayoutPhysicalDomain::kMechanical, -1};
  edge_hints[111] = {0.0, 0.0, true, LayoutPhysicalDomain::kMechanical, -1};

  LayoutConfig cfg;
  cfg.rail_fanout_threshold = 3;
  const std::vector<EquipotentialNet> nets =
      BuildEquipotentialNets(blocks, conns, hints, edge_hints, cfg);
  CHECK(!nets.empty());
  for (const EquipotentialNet& net : nets) {
    CHECK(net.domain == LayoutPhysicalDomain::kMechanical);
    CHECK(!SupportsElectricalPotentialAnchoring(net.domain));
    CHECK(!net.is_rail);
    CHECK(!net.is_ground_rail);
    CHECK(!net.is_power_rail);
  }

  // Dual-domain block connected via an unspecified-domain physical edge must
  // conservatively resolve to non-electrical and avoid electrical Rail logic.
  std::unordered_map<Id, Block> dual_blocks;
  dual_blocks[1] = {1, {0, 0, 40, 40}, {{1, 1.0, 0.5, kRight}}};
  dual_blocks[2] = {2, {120, 0, 160, 40}, {{1, 0.0, 0.5, kLeft}}};
  dual_blocks[3] = {3, {240, 0, 280, 40}, {{1, 0.0, 0.5, kLeft}}};
  std::unordered_map<Id, BlockLayoutHint> dual_hints;
  dual_hints[1].is_physical = true;
  dual_hints[1].physical_domain = LayoutPhysicalDomain::kElectrical;
  dual_hints[1].secondary_physical_domain = LayoutPhysicalDomain::kMechanical;
  dual_hints[1].electrical_role = ElectricalRole::kGroundRef;
  dual_hints[2].is_physical = true;
  dual_hints[2].physical_domain = LayoutPhysicalDomain::kElectrical;
  dual_hints[3].is_physical = true;
  dual_hints[3].physical_domain = LayoutPhysicalDomain::kElectrical;
  std::unordered_map<Id, Conn> dual_conns;
  dual_conns[1] = {1, 1, 1, 2, 1};
  dual_conns[2] = {2, 1, 1, 3, 1};
  std::unordered_map<Id, EdgeLayoutHint> dual_edge_hints;
  dual_edge_hints[1].is_physical = true;
  dual_edge_hints[2].is_physical = true;
  LayoutConfig dual_cfg;
  dual_cfg.rail_fanout_threshold = 3;
  const std::vector<EquipotentialNet> dual_nets = BuildEquipotentialNets(
      dual_blocks, dual_conns, dual_hints, dual_edge_hints, dual_cfg);
  CHECK(dual_nets.size() == 1);
  CHECK(dual_nets[0].domain == LayoutPhysicalDomain::kMechanical);
  CHECK(!dual_nets[0].is_rail);
}

void TestElectricalHybridLayoutPerEdgeRouteMethodAndNoPhysicalFlip() {
  // Mixed graph (0 < r_phys < 1): a 3-block control feedback cycle (1->2->3->1)
  // alongside a physical electrical pair (4 <-> 5).
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {0, 0, 40, 40},
               {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[2] = {2, {120, 0, 160, 40},
               {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[3] = {3, {60, 80, 100, 120},
               {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[4] = {4, {0, 200, 40, 240}, {{1, 1.0, 0.5, kRight}}};
  blocks[5] = {5, {140, 200, 180, 240}, {{1, 0.0, 0.5, kLeft}}};

  std::unordered_map<Id, Conn> conns;
  conns[10] = {10, 1, 2, 2, 1};
  conns[11] = {11, 2, 2, 3, 1};
  conns[12] = {12, 3, 2, 1, 1};
  conns[20] = {20, 4, 1, 5, 1};

  std::unordered_map<Id, BlockLayoutHint> hints;
  hints[3].is_state_or_delay = true;
  hints[4].is_physical = true;
  hints[4].physical_domain = LayoutPhysicalDomain::kElectrical;
  hints[4].allow_auto_flip = false;
  hints[5].is_physical = true;
  hints[5].physical_domain = LayoutPhysicalDomain::kElectrical;
  hints[5].allow_auto_flip = false;

  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  edge_hints[20].is_physical = true;
  edge_hints[20].physical_domain = LayoutPhysicalDomain::kElectrical;

  LayoutConfig cfg;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.primary_route_method == RouteMethod::kLayered);
  VerifyNoBlockOverlap(res.block_rects);
  VerifyDisjointRoutesAndFallback(res, conns);

  // Physical blocks must never be auto-flipped in hybrid layout.
  for (const auto& fs : res.block_flipped_states) {
    CHECK(fs.first != 4 && fs.first != 5);
  }
  CHECK(res.route_methods.count(20) == 1);
  CHECK(res.route_methods.at(20) == RouteMethod::kElectrical);

  const auto final_rects = BuildFinalRectMap(blocks, res);
  for (const auto& kv : res.layered_routes) {
    VerifyElectricalRouteGeometry(conns.at(kv.first), kv.second, blocks,
                                  final_rects);
  }

  // Sync commit preserves kLayered for control edges and kElectrical for
  // physical edges.
  {
    LocalOrthogonalRouter router;
    for (Id id = 1; id <= 5; ++id) {
      router.AddBlock(blocks.at(id));
    }
    for (const auto& kv : conns) {
      router.AddConnector(kv.second);
    }
    router.MoveBlocksBatch(res.block_rects);
    const std::vector<Id> rejected = router.ApplyLayeredRoutesBatch(
        res.layered_routes, res.primary_route_method, &res.route_methods);
    CHECK(rejected.empty());
    (void)router.AutoRouteConnectors(res.fallback_route_conns);

    CHECK(router.route(10).status == Status::kValid);
    CHECK(router.route(10).method == RouteMethod::kLayered);
    CHECK(router.route(20).status == Status::kValid);
    CHECK(router.route(20).method == RouteMethod::kElectrical);
    VerifyElectricalRouteGeometry(conns.at(20), router.route(20).points, blocks,
                                  final_rects);
  }

  // Async commit preserves per-edge RouteMethod as well.
  {
    LocalOrthogonalRouter initial;
    for (Id id = 1; id <= 5; ++id) {
      initial.AddBlock(blocks.at(id));
    }
    for (const auto& kv : conns) {
      initial.AddConnector(kv.second);
    }
    AsyncLocalRouter async_router(std::move(initial));
    const std::vector<Id> finalized = async_router.ApplyLayeredLayoutAndFallback(
        res.block_rects, res.block_updated_pins, res.layered_routes,
        res.fallback_route_conns, res.primary_route_method, &res.route_methods);
    CHECK(finalized.size() == conns.size());
    CHECK(async_router.view().route(10).method == RouteMethod::kLayered);
    CHECK(async_router.view().route(20).method == RouteMethod::kElectrical);
    VerifyElectricalRouteGeometry(
        conns.at(20), async_router.view().route(20).points, blocks, final_rects);
  }
}

void TestElectricalShortArmStaggeredTAndSelfIntersectionReject() {
  // 1) Short arms / tiny grid_snap must never drop edges or disconnect graph.
  auto check_connected_ortho = [](const std::vector<Point>& pts,
                                  double grid_snap) {
    const SteinerTreeResult tree = BuildHvwRsmtWithStaggeredT(pts, grid_snap);
    CHECK(!tree.segments.empty());
    auto key_of = [](Point p) -> std::pair<std::int64_t, std::int64_t> {
      return {static_cast<std::int64_t>(std::llround(p.x * 1e4)),
              static_cast<std::int64_t>(std::llround(p.y * 1e4))};
    };
    std::map<std::pair<std::int64_t, std::int64_t>,
             std::vector<std::pair<std::int64_t, std::int64_t>>>
        adj;
    for (const SteinerSegment& s : tree.segments) {
      const bool horiz = std::abs(s.a.y - s.b.y) <= 1e-4;
      const bool vert = std::abs(s.a.x - s.b.x) <= 1e-4;
      CHECK(horiz || vert);
      CHECK(std::abs(s.a.x - s.b.x) + std::abs(s.a.y - s.b.y) > 1e-4);
      const auto ka = key_of(s.a);
      const auto kb = key_of(s.b);
      adj[ka].push_back(kb);
      adj[kb].push_back(ka);
    }
    std::set<std::pair<std::int64_t, std::int64_t>> vis;
    std::queue<std::pair<std::int64_t, std::int64_t>> q;
    q.push(key_of(pts.front()));
    vis.insert(key_of(pts.front()));
    while (!q.empty()) {
      const auto u = q.front();
      q.pop();
      for (const auto& v : adj[u]) {
        if (vis.insert(v).second) {
          q.push(v);
        }
      }
    }
    for (const Point& p : pts) {
      CHECK(vis.count(key_of(p)) == 1);
    }
  };
  check_connected_ortho(
      {{49.9995, 50.0}, {50.0005, 50.0}, {50.0, 49.9995}, {50.0, 50.0005}},
      5.0);
  check_connected_ortho(
      {{0.0, 50.0}, {100.0, 50.0}, {50.0, 0.0}, {50.0, 100.0}}, 1e-4);
  check_connected_ortho(
      {{0.0, 50.0}, {100.0, 50.0}, {50.0, 0.0}, {50.0, 100.0}}, 0.001);

  // 2) Self-intersecting Rail candidate without block collision must be rejected
  // into fallback_route_conns and resolved cleanly by LocalOrthogonalRouter.
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {0, 60, 40, 100}, {{1, 1.0, 0.5, kRight}}};
  blocks[2] = {2, {64, 90, 104, 130}, {{1, 0.0, 0.5, kLeft}}};

  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 1, 1, 2, 1};

  std::unordered_map<Id, BlockLayoutHint> hints;
  hints[1].is_physical = true;
  hints[1].physical_domain = LayoutPhysicalDomain::kElectrical;
  hints[1].electrical_role = ElectricalRole::kGroundRef;
  hints[1].locked = true;
  hints[2].is_physical = true;
  hints[2].physical_domain = LayoutPhysicalDomain::kElectrical;
  hints[2].locked = true;

  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  edge_hints[1].is_physical = true;
  edge_hints[1].physical_domain = LayoutPhysicalDomain::kElectrical;

  LayoutConfig cfg;
  cfg.obstacle_buffer = 2.0;
  cfg.corridor_end_clearance = 20.0;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.primary_route_method == RouteMethod::kElectrical);
  CHECK(res.layered_routes.empty());
  CHECK(res.fallback_route_conns.size() == 1);
  CHECK(res.fallback_route_conns[0] == 1);

  Config rcfg;
  rcfg.buffer = 2.0;
  LocalOrthogonalRouter router(rcfg);
  router.AddBlock(blocks.at(1));
  router.AddBlock(blocks.at(2));
  router.AddConnector(conns.at(1));
  (void)router.AutoRouteConnectors(res.fallback_route_conns);
  CHECK(router.route(1).status == Status::kValid);
  std::unordered_map<Id, Rect> rects = {
      {1, blocks.at(1).rect}, {2, blocks.at(2).rect}};
  VerifyElectricalRouteGeometry(conns.at(1), router.route(1).points, blocks,
                                rects);
}

void TestElectricalAllLockedSelfLoopAndLargeFanoutFallback() {
  // 1) All-locked pure electrical graph must still produce valid routes and
  // fallback without silently dropping edges.
  {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = {1, {0, 0, 40, 40}, {{1, 1.0, 0.5, kRight}}};
    blocks[2] = {2, {140, 0, 180, 40},
                 {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 1, 1, 2, 1};
    // Same-block self-loop must cleanly land in fallback_route_conns.
    conns[2] = {2, 2, 2, 2, 1};
    std::unordered_map<Id, BlockLayoutHint> hints;
    hints[1].is_physical = true;
    hints[1].physical_domain = LayoutPhysicalDomain::kElectrical;
    hints[1].locked = true;
    hints[2].is_physical = true;
    hints[2].physical_domain = LayoutPhysicalDomain::kElectrical;
    hints[2].locked = true;
    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    edge_hints[1].is_physical = true;
    edge_hints[1].physical_domain = LayoutPhysicalDomain::kElectrical;
    edge_hints[2].is_physical = true;
    edge_hints[2].physical_domain = LayoutPhysicalDomain::kElectrical;

    const LayoutResult res =
        ComputeAutoLayout(blocks, conns, hints, {}, edge_hints);
    CHECK(res.primary_route_method == RouteMethod::kElectrical);
    CHECK(res.block_rects.empty());
    VerifyDisjointRoutesAndFallback(res, conns);
    CHECK(res.layered_routes.size() == 1);
    CHECK(res.layered_routes[0].first == 1);
    CHECK(res.fallback_route_conns.size() == 1);
    CHECK(res.fallback_route_conns[0] == 2);
    const auto final_rects = BuildFinalRectMap(blocks, res);
    VerifyElectricalRouteGeometry(conns.at(1), res.layered_routes[0].second,
                                  blocks, final_rects);
  }

  // 2) > 64-terminal net (both non-rail and rail) falls back safely and
  // BuildHvwRsmtWithStaggeredT guards > 64 terminals.
  {
    std::vector<Point> pts66;
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    for (Id i = 1; i <= 66; ++i) {
      pts66.push_back({static_cast<double>(i * 10), static_cast<double>(i)});
      blocks[i] = {i,
                   {static_cast<double>(i * 60), 0.0,
                    static_cast<double>(i * 60 + 30), 30.0},
                   {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
      hints[i].is_physical = true;
      hints[i].physical_domain = LayoutPhysicalDomain::kMechanical;
    }
    CHECK(BuildHvwRsmtWithStaggeredT(pts66, 5.0).segments.empty());

    for (Id i = 1; i <= 65; ++i) {
      conns[i] = {i, 1, 2, i + 1, 1};
      edge_hints[i].is_physical = true;
      edge_hints[i].physical_domain = LayoutPhysicalDomain::kMechanical;
    }
    LayoutConfig cfg;
    cfg.rail_fanout_threshold = 200;  // Force non-rail > 64 terminal path.
    const LayoutResult res =
        ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
    CHECK(res.primary_route_method == RouteMethod::kElectrical);
    VerifyDisjointRoutesAndFallback(res, conns);
    CHECK(res.layered_routes.empty());
    CHECK(res.fallback_route_conns.size() == 65);
  }
}

void TestElectricalThermalAndTwoPhaseDomainIsolation() {
  for (LayoutPhysicalDomain dom :
       {LayoutPhysicalDomain::kThermal, LayoutPhysicalDomain::kTwoPhase}) {
    std::unordered_map<Id, Block> blocks;
    for (Id id = 1; id <= 5; ++id) {
      blocks[id] = {id,
                    {static_cast<double>(id * 70), 0.0,
                     static_cast<double>(id * 70 + 40), 40.0},
                    {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    }
    std::unordered_map<Id, BlockLayoutHint> hints;
    for (Id id = 1; id <= 5; ++id) {
      hints[id].is_physical = true;
      hints[id].physical_domain = dom;
    }
    hints[1].electrical_role = ElectricalRole::kGroundRef;
    hints[2].electrical_role = ElectricalRole::kPowerRail;

    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    for (Id id = 1; id <= 4; ++id) {
      conns[id] = {id, 1, 2, id + 1, 1};
      edge_hints[id].is_physical = true;
      edge_hints[id].physical_domain = dom;
    }

    LayoutConfig cfg;
    cfg.rail_fanout_threshold = 3;
    const std::vector<EquipotentialNet> nets =
        BuildEquipotentialNets(blocks, conns, hints, edge_hints, cfg);
    CHECK(nets.size() == 1);
    CHECK(nets[0].domain == dom);
    CHECK(!SupportsElectricalPotentialAnchoring(nets[0].domain));
    CHECK(!nets[0].is_rail);
    CHECK(!nets[0].is_ground_rail);
    CHECK(!nets[0].is_power_rail);
  }
}

void TestElectricalPhaseE1BoostConverterLadder() {
  // Boost converter topology:
  // Top series spine: 1(Source) -> 2(Ammeter) -> 3(Inductor) -> 4(SeriesR) ->
  // 5(Diode) -> output node
  // Parallel shunt branches between spine nodes and bottom return rail:
  // 6(VoltmeterIn), 7(Switch), 8(Capacitor), 9(LoadR)
  // Plus explicit 10(GroundRef) tied to the return rail.
  std::unordered_map<Id, Block> blocks;
  auto make_series = [](Id id, double x, double y) -> Block {
    return {id,
            {x, y, x + 48.0, y + 32.0},
            {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  };
  auto make_shunt = [](Id id, double x, double y) -> Block {
    return {id,
            {x, y, x + 36.0, y + 48.0},
            {{1, 0.5, 0.0, kUp}, {2, 0.5, 1.0, kDown}}};
  };

  // Deliberately scramble initial positions so Track A must arrange them.
  blocks[1] = {1,
               {400.0, 260.0, 448.0, 300.0},
               {{1, 1.0, 0.5, kRight}, {2, 0.5, 1.0, kDown}}};
  blocks[2] = make_series(2, 20.0, 300.0);
  blocks[3] = make_series(3, 180.0, 20.0);
  blocks[4] = make_series(4, 320.0, 190.0);
  blocks[5] = make_series(5, 90.0, 140.0);
  blocks[6] = make_shunt(6, 500.0, 10.0);
  blocks[7] = make_shunt(7, 250.0, 20.0);
  blocks[8] = make_shunt(8, 30.0, 220.0);
  blocks[9] = make_shunt(9, 140.0, 280.0);
  blocks[10] = {10, {10.0, 10.0, 40.0, 34.0}, {{1, 0.5, 0.0, kUp}}};

  std::unordered_map<Id, BlockLayoutHint> hints;
  for (Id id = 1; id <= 10; ++id) {
    hints[id].is_physical = true;
    hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
  }
  hints[1].electrical_role = ElectricalRole::kSource;
  hints[10].electrical_role = ElectricalRole::kGroundRef;

  std::unordered_map<Id, Conn> conns;
  // Series spine connections.
  conns[1] = {1, 1, 1, 2, 1};  // Source -> Ammeter (N1)
  conns[2] = {2, 2, 2, 3, 1};  // Ammeter -> Inductor (N2)
  conns[3] = {3, 3, 2, 4, 1};  // Inductor -> SeriesR (N3)
  conns[4] = {4, 4, 2, 5, 1};  // SeriesR -> Diode (N4)
  // Shunts hanging from spine nodes.
  conns[5] = {5, 1, 1, 6, 1};  // N1 -> VoltmeterIn
  conns[6] = {6, 4, 2, 7, 1};  // N4 (pre-Diode switch node) -> Switch
  conns[7] = {7, 5, 2, 8, 1};  // N5 (post-Diode output) -> Capacitor
  conns[8] = {8, 5, 2, 9, 1};  // N5 (post-Diode output) -> LoadR
  // Bottom return rail connections tying all shunts, source return, and GND.
  conns[9] = {9, 1, 2, 10, 1};
  conns[10] = {10, 6, 2, 10, 1};
  conns[11] = {11, 7, 2, 10, 1};
  conns[12] = {12, 8, 2, 10, 1};
  conns[13] = {13, 9, 2, 10, 1};

  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  for (const auto& kv : conns) {
    edge_hints[kv.first].is_physical = true;
    edge_hints[kv.first].physical_domain = LayoutPhysicalDomain::kElectrical;
  }

  LayoutConfig cfg;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.primary_route_method == RouteMethod::kElectrical);
  CHECK(res.block_rects.size() == blocks.size());
  VerifyNoBlockOverlap(res.block_rects);
  VerifyDisjointRoutesAndFallback(res, conns);

  const auto final_rects = BuildFinalRectMap(blocks, res);
  auto center_x = [&](Id id) {
    const Rect& r = final_rects.at(id);
    return 0.5 * (r.l + r.r);
  };
  auto center_y = [&](Id id) {
    const Rect& r = final_rects.at(id);
    return 0.5 * (r.t + r.b);
  };

  // Top series spine must be horizontally ordered left-to-right (Source ->
  // Ammeter -> Inductor -> SeriesR -> Diode) and share a horizontal row.
  CHECK(center_x(1) < center_x(2));
  CHECK(center_x(2) < center_x(3));
  CHECK(center_x(3) < center_x(4));
  CHECK(center_x(4) < center_x(5));
  const double spine_y = center_y(1);
  for (Id id : {2u, 3u, 4u, 5u}) {
    CHECK(std::abs(center_y(id) - spine_y) <= 10.0);
  }

  // Shunt branches (6, 7, 8, 9) must sit strictly below the series spine and
  // horizontally aligned with their attachment slots along the spine.
  for (Id sid : {6u, 7u, 8u, 9u}) {
    CHECK(final_rects.at(sid).t > final_rects.at(1).b);
  }
  CHECK(center_x(6) > center_x(1) && center_x(6) < center_x(2));
  CHECK(center_x(7) > center_x(4) && center_x(7) < center_x(5));
  CHECK(center_x(8) > center_x(5) && center_x(9) > center_x(5));

  // Verify all layered routes satisfy strict geometry & zero block penetration,
  // and all 5 bottom return-rail routes appear on a shared flat bus with zero
  // 4-way cross junctions.
  std::size_t return_rail_cnt = 0;
  std::vector<double> return_bus_ys;
  for (const auto& kv : res.layered_routes) {
    VerifyElectricalRouteGeometry(conns.at(kv.first), kv.second, blocks,
                                  final_rects);
    if (kv.first >= 9 && kv.first <= 13) {
      ++return_rail_cnt;
      for (std::size_t i = 1; i < kv.second.size(); ++i) {
        if (std::abs(kv.second[i - 1].y - kv.second[i].y) <= 1e-6 &&
            std::abs(kv.second[i - 1].x - kv.second[i].x) > 1e-3) {
          return_bus_ys.push_back(kv.second[i].y);
        }
      }
    }
  }
  CHECK(return_rail_cnt == 5);
  CHECK(!return_bus_ys.empty());
  for (double y : return_bus_ys) {
    CHECK(std::abs(y - return_bus_ys.front()) <= 1e-6);
  }

  // Planarize all return-rail wire segments (collinear overlap merging +
  // perpendicular split) and verify zero 4-way cross junctions (degree <= 3).
  {
    auto qcoord = [](double v) -> double {
      return std::round(v * 100.0) / 100.0;
    };
    auto key_pt = [&](Point pt) -> std::pair<std::int64_t, std::int64_t> {
      return {static_cast<std::int64_t>(std::llround(pt.x * 100.0)),
              static_cast<std::int64_t>(std::llround(pt.y * 100.0))};
    };
    struct Seg2 {
      double fixed = 0.0;
      double lo = 0.0;
      double hi = 0.0;
    };
    std::vector<Seg2> horiz, vert;
    std::vector<double> xs, ys;
    for (const auto& kv : res.layered_routes) {
      if (kv.first < 9 || kv.first > 13) {
        continue;
      }
      for (std::size_t i = 1; i < kv.second.size(); ++i) {
        const Point a = kv.second[i - 1];
        const Point b = kv.second[i];
        xs.push_back(qcoord(a.x));
        xs.push_back(qcoord(b.x));
        ys.push_back(qcoord(a.y));
        ys.push_back(qcoord(b.y));
        if (std::abs(a.y - b.y) <= 1e-6 && std::abs(a.x - b.x) > 1e-3) {
          horiz.push_back(
              {qcoord(a.y), std::min(qcoord(a.x), qcoord(b.x)),
               std::max(qcoord(a.x), qcoord(b.x))});
        } else if (std::abs(a.x - b.x) <= 1e-6 &&
                   std::abs(a.y - b.y) > 1e-3) {
          vert.push_back(
              {qcoord(a.x), std::min(qcoord(a.y), qcoord(b.y)),
               std::max(qcoord(a.y), qcoord(b.y))});
        }
      }
    }
    std::sort(xs.begin(), xs.end());
    xs.erase(std::unique(xs.begin(), xs.end()), xs.end());
    std::sort(ys.begin(), ys.end());
    ys.erase(std::unique(ys.begin(), ys.end()), ys.end());

    std::map<std::pair<std::int64_t, std::int64_t>,
             std::set<std::pair<std::int64_t, std::int64_t>>>
        deg_map;
    for (const Seg2& s : horiz) {
      auto it0 = std::lower_bound(xs.begin(), xs.end(), s.lo - 1e-6);
      auto it1 = std::upper_bound(xs.begin(), xs.end(), s.hi + 1e-6);
      for (auto it = it0; it + 1 < it1; ++it) {
        if (*(it + 1) - *it <= 1e-4) {
          continue;
        }
        const auto ka = key_pt({*it, s.fixed});
        const auto kb = key_pt({*(it + 1), s.fixed});
        deg_map[ka].insert(kb);
        deg_map[kb].insert(ka);
      }
    }
    for (const Seg2& s : vert) {
      auto it0 = std::lower_bound(ys.begin(), ys.end(), s.lo - 1e-6);
      auto it1 = std::upper_bound(ys.begin(), ys.end(), s.hi + 1e-6);
      for (auto it = it0; it + 1 < it1; ++it) {
        if (*(it + 1) - *it <= 1e-4) {
          continue;
        }
        const auto ka = key_pt({s.fixed, *it});
        const auto kb = key_pt({s.fixed, *(it + 1)});
        deg_map[ka].insert(kb);
        deg_map[kb].insert(ka);
      }
    }
    CHECK(!deg_map.empty());
    for (const auto& kv : deg_map) {
      CHECK(kv.second.size() <= 3);
    }
  }

  // Commit through LocalOrthogonalRouter and verify 100% valid routes and
  // zero 4-way cross junctions in any multi-pin net.
  LocalOrthogonalRouter router;
  for (const auto& kv : blocks) {
    router.AddBlock(kv.second);
  }
  for (const auto& kv : conns) {
    router.AddConnector(kv.second);
  }
  router.MoveBlocksBatch(res.block_rects);
  const std::vector<Id> rejected = router.ApplyLayeredRoutesBatch(
      res.layered_routes, res.primary_route_method, &res.route_methods);
  std::vector<Id> fb = res.fallback_route_conns;
  fb.insert(fb.end(), rejected.begin(), rejected.end());
  if (!fb.empty()) {
    (void)router.AutoRouteConnectors(fb);
  }
  for (const auto& kv : conns) {
    const Route& r = router.route(kv.first);
    CHECK(r.status == Status::kValid);
    VerifyElectricalRouteGeometry(kv.second, r.points, blocks, final_rects);
  }

  // Sub-test: independent head-side net on best_spine.front() must get a
  // dedicated left-side head slot strictly left of spine_front (not gap 0).
  {
    std::unordered_map<Id, Block> hblocks;
    hblocks[1] = {1,
                  {200.0, 200.0, 248.0, 240.0},
                  {{1, 1.0, 0.5, kRight},
                   {2, 0.5, 1.0, kDown},
                   {3, 0.0, 0.5, kLeft}}};
    hblocks[2] = make_series(2, 20.0, 40.0);
    hblocks[3] = {3,
                  {40.0, 120.0, 88.0, 152.0},
                  {{1, 0.0, 0.5, kLeft}, {2, 0.5, 1.0, kDown}}};
    hblocks[4] = make_shunt(4, 300.0, 10.0);  // Head-side independent shunt.
    hblocks[5] = make_shunt(5, 360.0, 10.0);  // Spine gap shunt.
    hblocks[6] = {6, {10.0, 10.0, 40.0, 34.0}, {{1, 0.5, 0.0, kUp}}};

    std::unordered_map<Id, BlockLayoutHint> hhints;
    for (Id id = 1; id <= 6; ++id) {
      hhints[id].is_physical = true;
      hhints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
    }
    hhints[1].electrical_role = ElectricalRole::kSource;
    hhints[6].electrical_role = ElectricalRole::kGroundRef;

    std::unordered_map<Id, Conn> hconns;
    hconns[1] = {1, 1, 1, 2, 1};
    hconns[2] = {2, 2, 2, 3, 1};
    hconns[3] = {3, 1, 3, 4, 1};  // Head net on front spine left pin!
    hconns[4] = {4, 1, 1, 5, 1};  // Gap 0 shunt.
    hconns[5] = {5, 1, 2, 6, 1};
    hconns[6] = {6, 4, 2, 6, 1};
    hconns[7] = {7, 5, 2, 6, 1};
    hconns[8] = {8, 3, 2, 6, 1};

    std::unordered_map<Id, EdgeLayoutHint> hedg;
    for (const auto& kv : hconns) {
      hedg[kv.first] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    }

    const LayoutResult hres =
        ComputeAutoLayout(hblocks, hconns, hhints, {}, hedg);
    VerifyNoBlockOverlap(hres.block_rects);
    VerifyDisjointRoutesAndFallback(hres, hconns);
    const auto hr = BuildFinalRectMap(hblocks, hres);
    auto hcx = [&](Id id) {
      const Rect& r = hr.at(id);
      return 0.5 * (r.l + r.r);
    };
    CHECK(hcx(4) < hcx(1));
    CHECK(hcx(5) > hcx(1) && hcx(5) < hcx(2));
  }
}

void TestElectricalPhaseE1IsolationIslandAndHBridge() {
  // 1) Isolation barrier (flyback primary + secondary islands): zero NaN/Inf,
  // zero block overlaps, and 100% valid routes.
  {
    std::unordered_map<Id, Block> blocks;
    // Primary island: 1(Source) -- 2(Switch) -- 3(Transformer/IsolationBarrier)
    // Secondary island: 3(Transformer) -- 4(Diode) -- 5(LoadR)
    // Plus disconnected auxiliary island: 6(AuxSrc) -- 7(AuxLoad)
    for (Id id = 1; id <= 7; ++id) {
      blocks[id] = {id,
                    {0.0, 0.0, 44.0, 32.0},
                    {{1, 0.0, 0.5, kLeft},
                     {2, 1.0, 0.5, kRight},
                     {3, 0.5, 1.0, kDown}}};
    }
    std::unordered_map<Id, BlockLayoutHint> hints;
    for (Id id = 1; id <= 7; ++id) {
      hints[id].is_physical = true;
      hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
    }
    hints[1].electrical_role = ElectricalRole::kSource;
    hints[3].electrical_role = ElectricalRole::kIsolationBarrier;
    hints[6].electrical_role = ElectricalRole::kPowerRail;
    hints[7].electrical_role = ElectricalRole::kGroundRef;

    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 1, 2, 2, 1};
    conns[2] = {2, 2, 2, 3, 1};
    conns[3] = {3, 3, 2, 4, 1};
    conns[4] = {4, 4, 2, 5, 1};
    conns[5] = {5, 4, 3, 5, 3};
    conns[6] = {6, 6, 2, 7, 1};

    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    for (const auto& kv : conns) {
      edge_hints[kv.first].is_physical = true;
      edge_hints[kv.first].physical_domain = LayoutPhysicalDomain::kElectrical;
    }

    const LayoutResult res =
        ComputeAutoLayout(blocks, conns, hints, {}, edge_hints);
    CHECK(res.primary_route_method == RouteMethod::kElectrical);
    CHECK(res.block_rects.size() == blocks.size());
    for (const auto& kv : res.block_rects) {
      CHECK(std::isfinite(kv.second.l) && std::isfinite(kv.second.t) &&
            std::isfinite(kv.second.r) && std::isfinite(kv.second.b));
    }
    VerifyNoBlockOverlap(res.block_rects);
    VerifyDisjointRoutesAndFallback(res, conns);

    const auto final_rects = BuildFinalRectMap(blocks, res);
    LocalOrthogonalRouter router;
    for (const auto& kv : blocks) {
      router.AddBlock(kv.second);
    }
    for (const auto& kv : conns) {
      router.AddConnector(kv.second);
    }
    router.MoveBlocksBatch(res.block_rects);
    const std::vector<Id> rejected = router.ApplyLayeredRoutesBatch(
        res.layered_routes, res.primary_route_method, &res.route_methods);
    std::vector<Id> fb = res.fallback_route_conns;
    fb.insert(fb.end(), rejected.begin(), rejected.end());
    if (!fb.empty()) {
      (void)router.AutoRouteConnectors(fb);
    }
    for (const auto& kv : conns) {
      CHECK(router.route(kv.first).status == Status::kValid);
      VerifyElectricalRouteGeometry(kv.second, router.route(kv.first).points,
                                    blocks, final_rects);
    }
    auto fcy = [&](Id id) {
      const Rect& r = final_rects.at(id);
      return 0.5 * (r.t + r.b);
    };
    CHECK(fcy(6) < fcy(7));
  }

  // 2) Symmetric H-Bridge: must not collapse horizontally despite midpoints
  // having symmetric delta-V = 0 under unit conductance.
  {
    std::unordered_map<Id, Block> blocks;
    // 1=VCC, 2=GND, 3=Q1(left-high), 4=Q3(left-low), 5=Q2(right-high),
    // 6=Q4(right-low), 7=LoadR(between midpoints M1 and M2).
    for (Id id = 1; id <= 7; ++id) {
      blocks[id] = {id,
                    {10.0, 10.0, 50.0, 42.0},
                    {{1, 0.5, 0.0, kUp},
                     {2, 0.5, 1.0, kDown},
                     {3, 0.0, 0.5, kLeft},
                     {4, 1.0, 0.5, kRight}}};
    }
    std::unordered_map<Id, BlockLayoutHint> hints;
    for (Id id = 1; id <= 7; ++id) {
      hints[id].is_physical = true;
      hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
    }
    hints[1].electrical_role = ElectricalRole::kPowerRail;
    hints[2].electrical_role = ElectricalRole::kGroundRef;

    std::unordered_map<Id, Conn> conns;
    // Top VCC rail to Q1(3) and Q2(5).
    conns[1] = {1, 1, 2, 3, 1};
    conns[2] = {2, 1, 2, 5, 1};
    // Bottom GND rail from Q3(4) and Q4(6).
    conns[3] = {3, 4, 2, 2, 1};
    conns[4] = {4, 6, 2, 2, 1};
    // Left arm midpoint M1: Q1(3), Q3(4), LoadR(7) left pin.
    conns[5] = {5, 3, 2, 4, 1};
    conns[6] = {6, 3, 2, 7, 3};
    // Right arm midpoint M2: Q2(5), Q4(6), LoadR(7) right pin.
    conns[7] = {7, 5, 2, 6, 1};
    conns[8] = {8, 5, 2, 7, 4};

    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    for (const auto& kv : conns) {
      edge_hints[kv.first].is_physical = true;
      edge_hints[kv.first].physical_domain = LayoutPhysicalDomain::kElectrical;
    }

    const LayoutResult res =
        ComputeAutoLayout(blocks, conns, hints, {}, edge_hints);
    CHECK(res.primary_route_method == RouteMethod::kElectrical);
    CHECK(res.block_rects.size() == blocks.size());
    for (const auto& kv : res.block_rects) {
      CHECK(std::isfinite(kv.second.l) && std::isfinite(kv.second.t) &&
            std::isfinite(kv.second.r) && std::isfinite(kv.second.b));
    }
    VerifyNoBlockOverlap(res.block_rects);
    VerifyDisjointRoutesAndFallback(res, conns);

    const auto final_rects = BuildFinalRectMap(blocks, res);
    auto cx = [&](Id id) {
      const Rect& r = final_rects.at(id);
      return 0.5 * (r.l + r.r);
    };
    auto cy = [&](Id id) {
      const Rect& r = final_rects.at(id);
      return 0.5 * (r.t + r.b);
    };
    const double left_arm_x = 0.5 * (cx(3) + cx(4));
    const double right_arm_x = 0.5 * (cx(5) + cx(6));
    CHECK(std::abs(left_arm_x - right_arm_x) > 40.0);
    CHECK(cy(1) < cy(3) && cy(1) < cy(5));
    CHECK(cy(3) < cy(4) && cy(5) < cy(6));
    CHECK(cy(4) < cy(2) && cy(6) < cy(2));

    LocalOrthogonalRouter router;
    for (const auto& kv : blocks) {
      router.AddBlock(kv.second);
    }
    for (const auto& kv : conns) {
      router.AddConnector(kv.second);
    }
    router.MoveBlocksBatch(res.block_rects);
    const std::vector<Id> rejected = router.ApplyLayeredRoutesBatch(
        res.layered_routes, res.primary_route_method, &res.route_methods);
    std::vector<Id> fb = res.fallback_route_conns;
    fb.insert(fb.end(), rejected.begin(), rejected.end());
    if (!fb.empty()) {
      (void)router.AutoRouteConnectors(fb);
    }
    for (const auto& kv : conns) {
      CHECK(router.route(kv.first).status == Status::kValid);
      VerifyElectricalRouteGeometry(kv.second, router.route(kv.first).points,
                                    blocks, final_rects);
    }
  }
}

void TestElectricalPhaseE1Scale5kPivotStressPerformance() {
  constexpr Id kCount = 5000;
  constexpr Id kCols = 100;
  constexpr Id kRows = 50;
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  blocks.reserve(kCount);
  hints.reserve(kCount);
  conns.reserve(kCount * 2);
  edge_hints.reserve(kCount * 2);

  for (Id id = 1; id <= kCount; ++id) {
    const double x = static_cast<double>(((id - 1) % kCols) * 60);
    const double y = static_cast<double>(((id - 1) / kCols) * 50);
    blocks.emplace(id, Block{id,
                             {x, y, x + 36.0, y + 24.0},
                             {{1, 0.0, 0.5, kLeft},
                              {2, 1.0, 0.5, kRight},
                              {3, 0.5, 0.0, kUp},
                              {4, 0.5, 1.0, kDown}}});
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    if (id == 1) {
      h.electrical_role = ElectricalRole::kSource;
    } else if (id == kCount) {
      h.electrical_role = ElectricalRole::kGroundRef;
    }
    hints.emplace(id, h);
  }

  Id cid = 1;
  for (Id r = 0; r < kRows; ++r) {
    for (Id c = 0; c < kCols; ++c) {
      const Id u = r * kCols + c + 1;
      if (c + 1 < kCols) {
        const Id v = u + 1;
        conns.emplace(cid, Conn{cid, u, 2, v, 1});
        edge_hints.emplace(
            cid, EdgeLayoutHint{0.0, 0.0, true,
                                LayoutPhysicalDomain::kElectrical, -1});
        ++cid;
      }
      if (r + 1 < kRows && (c % 5 == 0)) {
        const Id v = u + kCols;
        conns.emplace(cid, Conn{cid, u, 4, v, 3});
        edge_hints.emplace(
            cid, EdgeLayoutHint{0.0, 0.0, true,
                                LayoutPhysicalDomain::kElectrical, -1});
        ++cid;
      }
    }
  }

  LayoutConfig cfg;
  cfg.ladder_max_blocks = 120;
  const auto t0 = std::chrono::steady_clock::now();
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  const auto t1 = std::chrono::steady_clock::now();
  const double elapsed_ms =
      std::chrono::duration<double, std::milli>(t1 - t0).count();

  std::cout << "  [5k Phase E1 Track B] blocks=" << blocks.size()
            << " conns=" << conns.size()
            << " layered=" << res.layered_routes.size()
            << " fallback=" << res.fallback_route_conns.size()
            << " elapsed_ms=" << elapsed_ms << "\n";

  CHECK(res.primary_route_method == RouteMethod::kElectrical);
  CHECK(res.block_rects.size() == kCount);
  for (const auto& kv : res.block_rects) {
    CHECK(std::isfinite(kv.second.l) && std::isfinite(kv.second.t) &&
          std::isfinite(kv.second.r) && std::isfinite(kv.second.b));
  }
  VerifyNoBlockOverlap(res.block_rects);
  VerifyDisjointRoutesAndFallback(res, conns);
#if defined(NDEBUG) || defined(__OPTIMIZE__)
  CHECK(elapsed_ms < 150.0);
#endif
}

void TestElectricalPhaseE1OrientationOptimization8State() {
  // Series chain (1 -> 2 -> 3) where block 2 starts rotated 180 deg (causing
  // U-turn port facing wrong way) and block 3 is locked against rotation.
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {0.0, 0.0, 48.0, 32.0}, {{1, 1.0, 0.5, kRight}}};
  // Block 2 starts with pin 1 on RIGHT (kRight) and pin 2 on LEFT (kLeft) ->
  // 180 deg backward relative to 1 -> 2 -> 3!
  blocks[2] = {2,
               {120.0, 0.0, 168.0, 32.0},
               {{1, 1.0, 0.5, kRight}, {2, 0.0, 0.5, kLeft}}};
  blocks[3] = {3,
               {240.0, 0.0, 288.0, 32.0},
               {{1, 1.0, 0.5, kRight}}};

  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 1, 1, 2, 1};
  conns[2] = {2, 2, 2, 3, 1};

  std::unordered_map<Id, BlockLayoutHint> hints;
  for (Id id = 1; id <= 3; ++id) {
    hints[id].is_physical = true;
    hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
  }
  hints[1].electrical_role = ElectricalRole::kSource;
  hints[1].orientation_locked = true;
  hints[2].orientation_locked = false;
  hints[2].allowed_orientations_mask = 0x0F;  // Allow 0/90/180/270 deg.
  hints[3].orientation_locked = true;

  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  edge_hints[1] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  edge_hints[2] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};

  // 1) Disabled by default: zero orientation or pin updates.
  {
    LayoutConfig cfg;
    cfg.auto_rotate_physical_components = false;
    const LayoutResult res =
        ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
    CHECK(res.block_quarter_turns.empty());
    CHECK(res.block_flipped_states.empty());
    CHECK(res.block_updated_pins.empty());
  }

  // 2) Enabled: block 2 rotates 180 deg (quarter_turns == 2), block 3 stays
  // untouched, updated pins match TransformPhysicalBlockPins 1:1, and both
  // Sync & Async routers commit cleanly.
  LayoutConfig cfg;
  cfg.auto_rotate_physical_components = true;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.primary_route_method == RouteMethod::kElectrical);
  VerifyNoBlockOverlap(res.block_rects);
  VerifyDisjointRoutesAndFallback(res, conns);

  bool saw_b2_rot = false;
  for (const auto& qt : res.block_quarter_turns) {
    CHECK(qt.first != 1 && qt.first != 3);
    if (qt.first == 2) {
      saw_b2_rot = true;
      CHECK(qt.second == 2);
    }
  }
  CHECK(saw_b2_rot);

  std::vector<Pin> expected_b2_pins =
      TransformPhysicalBlockPins(blocks[2].pins, true, false);
  expected_b2_pins = TransformPhysicalBlockPins(expected_b2_pins, true, false);
  bool saw_b2_pins = false;
  std::unordered_map<Id, Block> updated_blocks = blocks;
  for (const auto& pu : res.block_updated_pins) {
    if (pu.first == 2) {
      saw_b2_pins = true;
      CHECK(pu.second.size() == expected_b2_pins.size());
      for (std::size_t i = 0; i < expected_b2_pins.size(); ++i) {
        CHECK(pu.second[i].id == expected_b2_pins[i].id);
        CHECK(std::abs(pu.second[i].x - expected_b2_pins[i].x) <= 1e-9);
        CHECK(std::abs(pu.second[i].y - expected_b2_pins[i].y) <= 1e-9);
        CHECK(pu.second[i].dirs == expected_b2_pins[i].dirs);
      }
      updated_blocks[2].pins = pu.second;
    }
  }
  CHECK(saw_b2_pins);

  const auto final_rects = BuildFinalRectMap(blocks, res);
  for (const auto& kv : res.layered_routes) {
    VerifyElectricalRouteGeometry(conns.at(kv.first), kv.second, updated_blocks,
                                  final_rects);
  }

  // Sync & Async router commits.
  {
    LocalOrthogonalRouter initial;
    for (const auto& kv : blocks) {
      initial.AddBlock(kv.second);
    }
    for (const auto& kv : conns) {
      initial.AddConnector(kv.second);
    }
    AsyncLocalRouter async_router(std::move(initial));
    const std::vector<Id> finalized = async_router.ApplyLayeredLayoutAndFallback(
        res.block_rects, res.block_updated_pins, res.layered_routes,
        res.fallback_route_conns, res.primary_route_method, &res.route_methods);
    CHECK(finalized.size() == conns.size());
    for (const auto& kv : conns) {
      CHECK(async_router.view().route(kv.first).status == Status::kValid);
      VerifyElectricalRouteGeometry(
          kv.second, async_router.view().route(kv.first).points, updated_blocks,
          final_rects);
    }
  }

  // 3) Full 8-state (0xFF) with 90/270 deg w<->h swap + flipped combination on
  // an asymmetric multi-pin block, verifying zero overlap with tight neighbors
  // and exact PortRotationMode::kPhysical pin parity.
  {
    std::unordered_map<Id, Block> mblocks;
    mblocks[1] = {1,
                  {0.0, 80.0, 48.0, 120.0},
                  {{1, 0.5, 1.0, kDown}, {2, 1.0, 0.5, kRight}}};
    // Asymmetric w=60, h=24 starting horizontal; rotated 90/270 swaps w<->h!
    mblocks[2] = {2,
                  {100.0, 140.0, 160.0, 164.0},
                  {{1, 0.25, 0.0, kUp},
                   {2, 0.75, 1.0, kDown},
                   {3, 0.0, 0.3, kLeft}}};
    mblocks[3] = {3,
                  {210.0, 80.0, 258.0, 120.0},
                  {{1, 0.0, 0.5, kLeft}}};
    // Tight passive neighbor right beside block 2 to stress aspect-swap VPSC.
    mblocks[4] = {4,
                  {135.0, 130.0, 175.0, 170.0},
                  {{1, 0.5, 1.0, kDown}}};
    mblocks[5] = {5,
                  {135.0, 200.0, 175.0, 232.0},
                  {{1, 0.5, 0.0, kUp}}};

    std::unordered_map<Id, Conn> mconns;
    mconns[1] = {1, 1, 2, 2, 1};
    mconns[2] = {2, 2, 2, 3, 1};
    mconns[3] = {3, 2, 3, 4, 1};
    mconns[4] = {4, 4, 1, 5, 1};

    std::unordered_map<Id, BlockLayoutHint> mhints;
    for (Id id = 1; id <= 5; ++id) {
      mhints[id].is_physical = true;
      mhints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
      mhints[id].orientation_locked = (id != 2);
      mhints[id].allowed_orientations_mask =
          (id == 2) ? static_cast<std::uint8_t>(0xFFu)
                    : static_cast<std::uint8_t>(0x01u);
    }

    std::unordered_map<Id, EdgeLayoutHint> medg;
    for (const auto& kv : mconns) {
      medg[kv.first] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    }

    LayoutConfig mcfg;
    mcfg.auto_rotate_physical_components = true;
    mcfg.ladder_max_blocks = 2;
    const LayoutResult mres =
        ComputeAutoLayout(mblocks, mconns, mhints, mcfg, medg);
    VerifyNoBlockOverlap(mres.block_rects);
    VerifyDisjointRoutesAndFallback(mres, mconns);

    int qt2 = 0;
    bool fl2 = false;
    bool saw2 = false;
    for (const auto& kv : mres.block_quarter_turns) {
      if (kv.first == 2) {
        qt2 = ((kv.second % 4) + 4) % 4;
        saw2 = true;
      }
    }
    for (const auto& kv : mres.block_flipped_states) {
      if (kv.first == 2) {
        fl2 = kv.second;
        saw2 = true;
      }
    }
    CHECK(saw2);
    CHECK((qt2 & 1) == 1 || fl2);

    std::vector<Pin> exp = mblocks[2].pins;
    if (fl2) {
      exp = TransformPhysicalBlockPins(exp, false, true);
    }
    for (int t = 0; t < qt2; ++t) {
      exp = TransformPhysicalBlockPins(exp, true, false);
    }
    bool saw_pins = false;
    for (const auto& pu : mres.block_updated_pins) {
      if (pu.first == 2) {
        saw_pins = true;
        CHECK(pu.second.size() == exp.size());
        for (std::size_t i = 0; i < exp.size(); ++i) {
          CHECK(pu.second[i].id == exp[i].id);
          CHECK(std::abs(pu.second[i].x - exp[i].x) <= 1e-9);
          CHECK(std::abs(pu.second[i].y - exp[i].y) <= 1e-9);
          CHECK(pu.second[i].dirs == exp[i].dirs);
        }
      }
    }
    CHECK(saw_pins);
    if ((qt2 & 1) == 1) {
      const auto frects = BuildFinalRectMap(mblocks, mres);
      const Rect& r2 = frects.at(2);
      CHECK(std::abs((r2.r - r2.l) - 24.0) <= 1e-6);
      CHECK(std::abs((r2.b - r2.t) - 60.0) <= 1e-6);
    }
  }
}

void TestElectricalPhaseE1NonElectricalTrackBIsolation() {
  for (LayoutPhysicalDomain dom :
       {LayoutPhysicalDomain::kMechanical, LayoutPhysicalDomain::kThermal,
        LayoutPhysicalDomain::kTwoPhase}) {
    std::unordered_map<Id, Block> blocks;
    for (Id id = 1; id <= 8; ++id) {
      blocks[id] = {id,
                    {static_cast<double>(id * 30), 0.0,
                     static_cast<double>(id * 30 + 40), 30.0},
                    {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    }
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    for (Id id = 1; id <= 7; ++id) {
      conns[id] = {id, id, 2, id + 1, 1};
      edge_hints[id] = {0.0, 0.0, true, dom, -1};
    }

    std::unordered_map<Id, BlockLayoutHint> hints_plain;
    std::unordered_map<Id, BlockLayoutHint> hints_tagged;
    for (Id id = 1; id <= 8; ++id) {
      hints_plain[id].is_physical = true;
      hints_plain[id].physical_domain = dom;
      hints_tagged[id].is_physical = true;
      hints_tagged[id].physical_domain = dom;
    }
    hints_tagged[1].electrical_role = ElectricalRole::kPowerRail;
    hints_tagged[8].electrical_role = ElectricalRole::kGroundRef;

    LayoutConfig cfg;
    cfg.ladder_max_blocks = 2;  // Force Track B.
    const LayoutResult r_plain =
        ComputeAutoLayout(blocks, conns, hints_plain, cfg, edge_hints);
    const LayoutResult r_tagged =
        ComputeAutoLayout(blocks, conns, hints_tagged, cfg, edge_hints);
    VerifyNoBlockOverlap(r_plain.block_rects);
    CHECK(r_plain.block_rects.size() == r_tagged.block_rects.size());
    for (std::size_t i = 0; i < r_plain.block_rects.size(); ++i) {
      CHECK(r_plain.block_rects[i].first == r_tagged.block_rects[i].first);
      CHECK(r_plain.block_rects[i].second.l ==
            r_tagged.block_rects[i].second.l);
      CHECK(r_plain.block_rects[i].second.t ==
            r_tagged.block_rects[i].second.t);
      CHECK(r_plain.block_rects[i].second.r ==
            r_tagged.block_rects[i].second.r);
      CHECK(r_plain.block_rects[i].second.b ==
            r_tagged.block_rects[i].second.b);
    }
  }

  // Dual-domain (kElectrical + kThermal secondary) connected by kElectrical edge
  // must stay excluded from DC potential anchoring.
  {
    std::unordered_map<Id, Block> blocks;
    for (Id id = 1; id <= 6; ++id) {
      blocks[id] = {id,
                    {static_cast<double>(id * 30), 0.0,
                     static_cast<double>(id * 30 + 40), 30.0},
                    {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    }
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    for (Id id = 1; id <= 5; ++id) {
      conns[id] = {id, id, 2, id + 1, 1};
      edge_hints[id] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    }
    std::unordered_map<Id, BlockLayoutHint> h_plain;
    std::unordered_map<Id, BlockLayoutHint> h_tagged;
    for (Id id = 1; id <= 6; ++id) {
      h_plain[id].is_physical = true;
      h_plain[id].physical_domain = LayoutPhysicalDomain::kElectrical;
      h_plain[id].secondary_physical_domain = LayoutPhysicalDomain::kThermal;
      h_tagged[id] = h_plain[id];
    }
    h_tagged[1].electrical_role = ElectricalRole::kPowerRail;
    h_tagged[6].electrical_role = ElectricalRole::kGroundRef;

    LayoutConfig cfg;
    cfg.ladder_max_blocks = 2;
    const LayoutResult r_plain =
        ComputeAutoLayout(blocks, conns, h_plain, cfg, edge_hints);
    const LayoutResult r_tagged =
        ComputeAutoLayout(blocks, conns, h_tagged, cfg, edge_hints);
    VerifyNoBlockOverlap(r_plain.block_rects);
    CHECK(r_plain.block_rects.size() == r_tagged.block_rects.size());
    for (std::size_t i = 0; i < r_plain.block_rects.size(); ++i) {
      CHECK(r_plain.block_rects[i].first == r_tagged.block_rects[i].first);
      CHECK(r_plain.block_rects[i].second.l ==
            r_tagged.block_rects[i].second.l);
      CHECK(r_plain.block_rects[i].second.t ==
            r_tagged.block_rects[i].second.t);
      CHECK(r_plain.block_rects[i].second.r ==
            r_tagged.block_rects[i].second.r);
      CHECK(r_plain.block_rects[i].second.b ==
            r_tagged.block_rects[i].second.b);
    }
  }

  // Positive control: pure kElectrical domain MUST anchor PowerRail above
  // GroundRef via Y-axis soft bias.
  {
    std::unordered_map<Id, Block> blocks;
    for (Id id = 1; id <= 4; ++id) {
      blocks[id] = {id,
                    {static_cast<double>(id * 60), 0.0,
                     static_cast<double>(id * 60 + 40), 30.0},
                    {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    }
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    for (Id id = 1; id <= 3; ++id) {
      conns[id] = {id, id, 2, id + 1, 1};
      edge_hints[id] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    }
    std::unordered_map<Id, BlockLayoutHint> hints;
    for (Id id = 1; id <= 4; ++id) {
      hints[id].is_physical = true;
      hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
    }
    hints[1].electrical_role = ElectricalRole::kPowerRail;
    hints[4].electrical_role = ElectricalRole::kGroundRef;

    LayoutConfig cfg;
    cfg.ladder_max_blocks = 2;
    const LayoutResult res =
        ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
    const auto fr = BuildFinalRectMap(blocks, res);
    auto cy = [&](Id id) { return 0.5 * (fr.at(id).t + fr.at(id).b); };
    CHECK(cy(1) < cy(4));
  }
}

void TestElectricalPhaseE1PaddedOverlapAndLargeCoords() {
  // 1) Non-zero 4-way label_*_pad + obstacle_buffer + grid_snap > 0:
  // expanded padded bounding boxes must have strictly zero overlap.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    for (Id id = 1; id <= 12; ++id) {
      const double w = (id % 3 == 0) ? 90.0 : 40.0;
      const double h = (id % 4 == 0) ? 160.0 : 28.0;
      blocks[id] = {id,
                    {static_cast<double>((id % 3) * 10),
                     static_cast<double>((id / 3) * 10),
                     static_cast<double>((id % 3) * 10) + w,
                     static_cast<double>((id / 3) * 10) + h},
                    {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
      BlockLayoutHint hb;
      hb.is_physical = true;
      hb.physical_domain = LayoutPhysicalDomain::kElectrical;
      hb.label_left_pad = (id % 2 == 0) ? 14.0 : 6.0;
      hb.label_right_pad = 18.0;
      hb.label_top_pad = 12.0;
      hb.label_bottom_pad = (id % 3 == 0) ? 22.0 : 10.0;
      hints[id] = hb;
    }
    for (Id id = 1; id < 12; ++id) {
      conns[id] = {id, id, 2, id + 1, 1};
      edge_hints[id] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    }

    LayoutConfig cfg;
    cfg.ladder_max_blocks = 2;
    cfg.obstacle_buffer = 8.0;
    cfg.grid_snap = 5.0;
    const LayoutResult res =
        ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
    CHECK(res.block_rects.size() == 12);

    std::vector<std::pair<Id, Rect>> padded;
    padded.reserve(res.block_rects.size());
    for (const auto& kv : res.block_rects) {
      const BlockLayoutHint& hb = hints.at(kv.first);
      padded.emplace_back(
          kv.first, Rect{kv.second.l - hb.label_left_pad - cfg.obstacle_buffer,
                         kv.second.t - hb.label_top_pad - cfg.obstacle_buffer,
                         kv.second.r + hb.label_right_pad + cfg.obstacle_buffer,
                         kv.second.b + hb.label_bottom_pad +
                             cfg.obstacle_buffer});
    }
    VerifyNoBlockOverlap(padded);
  }

  // 2) Extreme +/-1e9 coordinates: finite rects, zero overflow/UB, zero overlap.
  {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = {1,
                 {-1e9, -1e9, -1e9 + 48.0, -1e9 + 32.0},
                 {{1, 1.0, 0.5, kRight}}};
    blocks[2] = {2,
                 {1e9, 1e9, 1e9 + 48.0, 1e9 + 32.0},
                 {{1, 0.0, 0.5, kLeft}}};
    blocks[3] = {3,
                 {-1e9 + 5.0, -1e9 + 5.0, -1e9 + 53.0, -1e9 + 37.0},
                 {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    blocks[4] = {4,
                 {1e9 - 5.0, 1e9 - 5.0, 1e9 + 43.0, 1e9 + 27.0},
                 {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 1, 1, 3, 1};
    conns[2] = {2, 3, 2, 4, 1};
    conns[3] = {3, 4, 2, 2, 1};
    std::unordered_map<Id, BlockLayoutHint> hints;
    for (Id id = 1; id <= 4; ++id) {
      hints[id].is_physical = true;
      hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
      hints[id].locked = (id == 1 || id == 2);
    }
    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    for (Id id = 1; id <= 3; ++id) {
      edge_hints[id] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    }
    LayoutConfig cfg;
    cfg.ladder_max_blocks = 1;
    const LayoutResult res =
        ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
    for (const auto& kv : res.block_rects) {
      CHECK(std::isfinite(kv.second.l) && std::isfinite(kv.second.t) &&
            std::isfinite(kv.second.r) && std::isfinite(kv.second.b));
    }
    VerifyDisjointRoutesAndFallback(res, conns);
    const auto fr = BuildFinalRectMap(blocks, res);
    std::vector<std::pair<Id, Rect>> all_rects(fr.begin(), fr.end());
    VerifyNoBlockOverlap(all_rects);
  }
}

void TestLayeredLayoutRtlMirrorAndLtrZeroRegression() {
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {0, 0, 48, 32}, {{1, 1.0, 0.5, kRight}}};
  blocks[2] = {2,
               {120, 40, 176, 80},
               {{1, 0.0, 0.5, kLeft},
                {2, 1.0, 0.5, kRight},
                {3, 0.5, 1.0, kDown}}};
  blocks[3] = {3,
               {240, 0, 296, 40},
               {{1, 0.0, 0.5, kLeft},
                {2, 1.0, 0.5, kRight},
                {3, 0.5, 1.0, kDown}}};
  blocks[4] = {4, {360, 0, 408, 32}, {{1, 0.0, 0.5, kLeft}}};
  blocks[5] = {5,
               {180, 140, 232, 176},
               {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};

  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 1, 1, 2, 1};
  conns[2] = {2, 2, 2, 3, 1};
  conns[3] = {3, 3, 2, 4, 1};
  conns[4] = {4, 3, 3, 5, 2};
  conns[5] = {5, 5, 1, 2, 3};

  std::unordered_map<Id, BlockLayoutHint> hints;
  hints[1].pin_to_left_boundary = true;
  hints[1].allow_auto_flip = false;
  hints[1].label_right_pad = 8.0;
  hints[2].area_id = 90;
  hints[3].area_id = 90;
  hints[4].pin_to_right_boundary = true;
  hints[4].allow_auto_flip = false;
  hints[4].label_left_pad = 10.0;
  hints[5].area_id = 90;
  hints[5].is_state_or_delay = true;

  std::unordered_map<Id, Id> area_parent;
  area_parent[90] = 91;

  // 1) LTR zero-regression determinism & geometry check.
  LayoutConfig ltr_cfg;
  ltr_cfg.flow_right_to_left = false;
  const LayoutResult ltr_a =
      ComputeLayeredLayout(blocks, conns, hints, ltr_cfg, {}, area_parent);
  const LayoutResult ltr_b =
      ComputeLayeredLayout(blocks, conns, hints, ltr_cfg, {}, area_parent);
  CHECK(ltr_a.block_rects.size() == ltr_b.block_rects.size());
  for (std::size_t i = 0; i < ltr_a.block_rects.size(); ++i) {
    CHECK(ltr_a.block_rects[i].first == ltr_b.block_rects[i].first);
    CHECK(ltr_a.block_rects[i].second.l == ltr_b.block_rects[i].second.l &&
          ltr_a.block_rects[i].second.t == ltr_b.block_rects[i].second.t &&
          ltr_a.block_rects[i].second.r == ltr_b.block_rects[i].second.r &&
          ltr_a.block_rects[i].second.b == ltr_b.block_rects[i].second.b);
  }
  CHECK(ltr_a.area_rects.size() == ltr_b.area_rects.size());
  CHECK(!ltr_a.area_rects.empty());
  for (std::size_t i = 0; i < ltr_a.area_rects.size(); ++i) {
    CHECK(ltr_a.area_rects[i].first == ltr_b.area_rects[i].first);
    CHECK(ltr_a.area_rects[i].second.l == ltr_b.area_rects[i].second.l &&
          ltr_a.area_rects[i].second.t == ltr_b.area_rects[i].second.t &&
          ltr_a.area_rects[i].second.r == ltr_b.area_rects[i].second.r &&
          ltr_a.area_rects[i].second.b == ltr_b.area_rects[i].second.b);
  }
  const auto ltr_rects = BuildFinalRectMap(blocks, ltr_a);
  auto ltr_cx = [&](Id id) {
    const Rect& r = ltr_rects.at(id);
    return 0.5 * (r.l + r.r);
  };
  CHECK(ltr_cx(1) < ltr_cx(2) && ltr_cx(2) < ltr_cx(3) &&
        ltr_cx(3) < ltr_cx(4));
  VerifyNoBlockOverlap(ltr_a.block_rects);
  VerifyDisjointRoutesAndFallback(ltr_a, conns);
  CHECK(ltr_a.layered_routes.size() == ltr_b.layered_routes.size());
  for (std::size_t i = 0; i < ltr_a.layered_routes.size(); ++i) {
    CHECK(ltr_a.layered_routes[i].first == ltr_b.layered_routes[i].first);
    CHECK(ltr_a.layered_routes[i].second == ltr_b.layered_routes[i].second);
  }
  CHECK(ltr_a.block_flipped_states == ltr_b.block_flipped_states);
  CHECK(ltr_a.block_updated_pins.size() == ltr_b.block_updated_pins.size());
  for (std::size_t i = 0; i < ltr_a.block_updated_pins.size(); ++i) {
    CHECK(ltr_a.block_updated_pins[i].first ==
          ltr_b.block_updated_pins[i].first);
    CHECK(ltr_a.block_updated_pins[i].second.size() ==
          ltr_b.block_updated_pins[i].second.size());
    for (std::size_t j = 0; j < ltr_a.block_updated_pins[i].second.size();
         ++j) {
      const auto& pa = ltr_a.block_updated_pins[i].second[j];
      const auto& pb = ltr_b.block_updated_pins[i].second[j];
      CHECK(pa.id == pb.id && pa.x == pb.x && pa.y == pb.y &&
            pa.dirs == pb.dirs);
    }
  }

  // 2) RTL right-to-left mirror check (including label_pad & area_rects).
  LayoutConfig rtl_cfg;
  rtl_cfg.flow_right_to_left = true;
  const LayoutResult rtl =
      ComputeLayeredLayout(blocks, conns, hints, rtl_cfg, {}, area_parent);
  CHECK(rtl.block_rects.size() == blocks.size());
  VerifyNoBlockOverlap(rtl.block_rects);
  VerifyDisjointRoutesAndFallback(rtl, conns);

  const auto final_rects = BuildFinalRectMap(blocks, rtl);
  {
    std::vector<std::pair<Id, Rect>> padded_rtl;
    for (const auto& kv : final_rects) {
      const auto hit = hints.find(kv.first);
      const BlockLayoutHint h =
          (hit != hints.end()) ? hit->second : BlockLayoutHint{};
      padded_rtl.emplace_back(
          kv.first,
          Rect{kv.second.l - h.label_left_pad - rtl_cfg.obstacle_buffer,
               kv.second.t - h.label_top_pad - rtl_cfg.obstacle_buffer,
               kv.second.r + h.label_right_pad + rtl_cfg.obstacle_buffer,
               kv.second.b + h.label_bottom_pad + rtl_cfg.obstacle_buffer});
    }
    VerifyNoBlockOverlap(padded_rtl);
  }
  CHECK(rtl.area_rects.size() == ltr_a.area_rects.size());
  {
    std::unordered_map<Id, Rect> rtl_area_map;
    for (const auto& akv : rtl.area_rects) {
      rtl_area_map[akv.first] = akv.second;
    }
    CHECK(rtl_area_map.count(90) == 1 && rtl_area_map.count(91) == 1);
    const Rect& a90 = rtl_area_map.at(90);
    for (Id mbid : {2u, 3u, 5u}) {
      const Rect& mr = final_rects.at(mbid);
      CHECK(a90.l <= mr.l && a90.r >= mr.r && a90.t <= mr.t && a90.b >= mr.b);
    }
  }
  auto cx = [&](Id id) {
    const Rect& r = final_rects.at(id);
    return 0.5 * (r.l + r.r);
  };
  CHECK(cx(1) > cx(2) && cx(2) > cx(3) && cx(3) > cx(4));

  // Verify boundary/unflippable blocks stayed unflipped while forward RTL
  // interior blocks flipped cleanly (and feedback block 5 obeys exact LTR/RTL
  // orientation duality), and all updated pins align with routes.
  std::unordered_map<Id, bool> flipped_map;
  for (const auto& fs : rtl.block_flipped_states) {
    flipped_map[fs.first] = fs.second;
    CHECK(fs.first != 1 && fs.first != 4);
  }
  CHECK(flipped_map.count(2) == 1 && flipped_map.at(2));
  CHECK(flipped_map.count(3) == 1 && flipped_map.at(3));
  bool ltr_flipped_5 = false;
  for (const auto& fs : ltr_a.block_flipped_states) {
    if (fs.first == 5 && fs.second) {
      ltr_flipped_5 = true;
    }
  }
  const bool rtl_flipped_5 =
      (flipped_map.count(5) > 0) && flipped_map.at(5);
  CHECK(rtl_flipped_5 == !ltr_flipped_5);

  // 3) Flat feedback loop with default allow_auto_flip == true on boundary
  // ports: Inport (left boundary flag) anchors at rightmost RTL entry, Outport
  // anchors leftmost, neither boundary block flips, forward blocks 2/3 flip,
  // and feedback block 5 keeps count(5) == 0.
  {
    auto b_hints = hints;
    b_hints[1].allow_auto_flip = true;
    b_hints[4].allow_auto_flip = true;
    b_hints[2].area_id = 0;
    b_hints[3].area_id = 0;
    b_hints[5].area_id = 0;
    const LayoutResult b_rtl =
        ComputeLayeredLayout(blocks, conns, b_hints, rtl_cfg, {}, {});
    const auto b_rects = BuildFinalRectMap(blocks, b_rtl);
    auto bcx = [&](Id id) {
      const Rect& r = b_rects.at(id);
      return 0.5 * (r.l + r.r);
    };
    CHECK(bcx(1) > bcx(2) && bcx(2) > bcx(3) && bcx(3) > bcx(4));
    std::unordered_map<Id, bool> b_rtl_flipped;
    for (const auto& fs : b_rtl.block_flipped_states) {
      b_rtl_flipped[fs.first] = fs.second;
      CHECK(fs.first != 1 && fs.first != 4);
    }
    CHECK(b_rtl_flipped.count(2) == 1 && b_rtl_flipped.at(2));
    CHECK(b_rtl_flipped.count(3) == 1 && b_rtl_flipped.at(3));
    CHECK(b_rtl_flipped.count(5) == 0);
    VerifyDisjointRoutesAndFallback(b_rtl, conns);
  }

  std::unordered_map<Id, Block> updated_blocks = blocks;
  for (const auto& pu : rtl.block_updated_pins) {
    updated_blocks[pu.first].pins = pu.second;
  }
  for (const auto& kv : rtl.layered_routes) {
    VerifyElectricalRouteGeometry(conns.at(kv.first), kv.second, updated_blocks,
                                  final_rects);
  }

  LocalOrthogonalRouter router;
  for (const auto& kv : blocks) {
    router.AddBlock(kv.second);
  }
  for (const auto& kv : conns) {
    router.AddConnector(kv.second);
  }
  router.MoveBlocksBatch(rtl.block_rects);
  for (const auto& pu : rtl.block_updated_pins) {
    (void)router.UpdateBlockPins(pu.first, final_rects.at(pu.first), pu.second);
  }
  const std::vector<Id> rejected =
      router.ApplyLayeredRoutesBatch(rtl.layered_routes);
  CHECK(rejected.empty());
  if (!rtl.fallback_route_conns.empty()) {
    (void)router.AutoRouteConnectors(rtl.fallback_route_conns);
  }
  for (const auto& kv : conns) {
    CHECK(router.route(kv.first).status == Status::kValid);
    VerifyElectricalRouteGeometry(kv.second, router.route(kv.first).points,
                                  updated_blocks, final_rects);
  }
}

void TestHybridLayoutClosedLoopRtlAndCorridor() {
  // Upper physical Boost-like stage with right-side sensor (block 5) and
  // left-side switch gate (block 2); lower directed PI/PWM control chain
  // (10 -> 11 -> 12).
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1,
               {0.0, 0.0, 48.0, 40.0},
               {{1, 1.0, 0.5, kRight}, {2, 0.5, 1.0, kDown}}};
  blocks[2] = {2,
               {80.0, 0.0, 128.0, 40.0},
               {{1, 0.0, 0.5, kLeft},
                {2, 1.0, 0.5, kRight},
                {3, 0.5, 1.0, kDown}}};  // Gate pin 3 (drive).
  blocks[3] = {3,
               {160.0, 0.0, 208.0, 40.0},
               {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[4] = {4,
               {240.0, 0.0, 288.0, 40.0},
               {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[5] = {5,
               {320.0, 0.0, 368.0, 40.0},
               {{1, 0.0, 0.5, kLeft}, {2, 0.5, 1.0, kDown}}};  // Sensor pin 2.
  blocks[6] = {6, {180.0, 80.0, 210.0, 104.0}, {{1, 0.5, 0.0, kUp}}};  // GND
  blocks[7] = {7,
               {200.0, 48.0, 232.0, 88.0},
               {{1, 0.5, 0.0, kUp}, {2, 0.5, 1.0, kDown}}};  // Shunt cap

  // Lower control blocks: 10 (Sum/Err) -> 11 (PI) -> 12 (PWM) -> gate of 2.
  blocks[10] = {10,
                {0.0, 260.0, 56.0, 296.0},
                {{1, 0.5, 0.0, kUp}, {2, 1.0, 0.5, kRight}}};
  blocks[11] = {11,
                {100.0, 260.0, 156.0, 296.0},
                {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[12] = {12,
                {200.0, 260.0, 256.0, 296.0},
                {{1, 0.0, 0.5, kLeft}, {2, 0.5, 0.0, kUp}}};

  std::unordered_map<Id, BlockLayoutHint> hints;
  for (Id id = 1; id <= 7; ++id) {
    hints[id].is_physical = true;
    hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
    hints[id].label_bottom_pad = 6.0;
    hints[id].label_top_pad = 4.0;
  }
  hints[1].electrical_role = ElectricalRole::kSource;
  hints[6].electrical_role = ElectricalRole::kGroundRef;
  for (Id id = 10; id <= 12; ++id) {
    hints[id].label_top_pad = 4.0;
    hints[id].label_bottom_pad = 4.0;
  }

  std::unordered_map<Id, Conn> conns;
  // Physical electrical connections (1..7).
  conns[1] = {1, 1, 1, 2, 1};
  conns[2] = {2, 2, 2, 3, 1};
  conns[3] = {3, 3, 2, 4, 1};
  conns[4] = {4, 4, 2, 5, 1};
  conns[5] = {5, 1, 2, 6, 1};
  conns[6] = {6, 3, 2, 7, 1};  // Spine node to shunt cap top.
  conns[7] = {7, 7, 2, 6, 1};  // Shunt cap bottom to GND.

  // Cross-domain & control edges (20..23).
  conns[20] = {20, 5, 2, 10, 1};   // Right-side sense (phys -> ctrl)
  conns[21] = {21, 10, 2, 11, 1};  // Control LTR/RTL
  conns[22] = {22, 11, 2, 12, 1};  // Control LTR/RTL
  conns[23] = {23, 12, 2, 2, 3};   // Left-side drive (ctrl -> phys)

  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  for (Id id = 1; id <= 7; ++id) {
    edge_hints[id] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  }
  for (Id id = 20; id <= 23; ++id) {
    edge_hints[id] = {0.0, 0.0, false, LayoutPhysicalDomain::kNone, -1};
  }

  LayoutConfig cfg;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.block_rects.size() == blocks.size());
  VerifyDisjointRoutesAndFallback(res, conns);

  const auto final_rects = BuildFinalRectMap(blocks, res);
  std::vector<std::pair<Id, Rect>> padded;
  for (const auto& kv : final_rects) {
    const auto hit = hints.find(kv.first);
    const BlockLayoutHint h = (hit != hints.end()) ? hit->second : BlockLayoutHint{};
    padded.emplace_back(
        kv.first, Rect{kv.second.l - h.label_left_pad - cfg.obstacle_buffer,
                       kv.second.t - h.label_top_pad - cfg.obstacle_buffer,
                       kv.second.r + h.label_right_pad + cfg.obstacle_buffer,
                       kv.second.b + h.label_bottom_pad + cfg.obstacle_buffer});
  }
  VerifyNoBlockOverlap(padded);

  // Strict vertical separation: all physical padded blocks strictly above all
  // control padded blocks.
  double max_phys_b = std::numeric_limits<double>::lowest();
  double min_ctrl_t = std::numeric_limits<double>::max();
  for (const auto& kv : padded) {
    if (kv.first <= 7) {
      max_phys_b = std::max(max_phys_b, kv.second.b);
    } else {
      min_ctrl_t = std::min(min_ctrl_t, kv.second.t);
    }
  }
  CHECK(max_phys_b < min_ctrl_t);

  // Adaptive RTL in lower control loop: sense block 10 must be right of
  // middle block 11, and 11 right of drive block 12.
  auto cx = [&](Id id) {
    const Rect& r = final_rects.at(id);
    return 0.5 * (r.l + r.r);
  };
  CHECK(cx(10) > cx(11) && cx(11) > cx(12));

  // Verify cross-domain Manhattan length is shorter than same-coordinate-frame
  // forced LTR alignment of {10, 11, 12} below the physical zone.
  std::unordered_map<Id, Block> ctrl_only_blocks;
  std::unordered_map<Id, BlockLayoutHint> ctrl_only_hints;
  std::unordered_map<Id, Conn> ctrl_only_conns;
  for (Id id : {10u, 11u, 12u}) {
    ctrl_only_blocks[id] = blocks.at(id);
    ctrl_only_hints[id] = hints.at(id);
  }
  ctrl_only_conns[21] = conns.at(21);
  ctrl_only_conns[22] = conns.at(22);
  LayoutConfig ltr_only_cfg = cfg;
  ltr_only_cfg.flow_right_to_left = false;
  const LayoutResult ltr_ctrl = ComputeLayeredLayout(
      ctrl_only_blocks, ctrl_only_conns, ctrl_only_hints, ltr_only_cfg);
  auto ltr_ctrl_rects = BuildFinalRectMap(ctrl_only_blocks, ltr_ctrl);
  auto ctrl_centroid = [&](const std::unordered_map<Id, Rect>& m) -> Point {
    double sx = 0.0;
    double sy = 0.0;
    for (Id id : {10u, 11u, 12u}) {
      const Rect& r = m.at(id);
      sx += 0.5 * (r.l + r.r);
      sy += 0.5 * (r.t + r.b);
    }
    return {sx / 3.0, sy / 3.0};
  };
  const Point rtl_c = ctrl_centroid(final_rects);
  const Point ltr_c = ctrl_centroid(ltr_ctrl_rects);
  for (Id id : {10u, 11u, 12u}) {
    Rect& r = ltr_ctrl_rects.at(id);
    r.l += rtl_c.x - ltr_c.x;
    r.r += rtl_c.x - ltr_c.x;
    r.t += rtl_c.y - ltr_c.y;
    r.b += rtl_c.y - ltr_c.y;
  }
  auto pin_center = [](const Block& blk, const Rect& r, Id pin_id) -> Point {
    for (const Pin& p : blk.pins) {
      if (p.id == pin_id) {
        return {r.l + p.x * (r.r - r.l), r.t + p.y * (r.b - r.t)};
      }
    }
    return {0.5 * (r.l + r.r), 0.5 * (r.t + r.b)};
  };
  std::unordered_map<Id, Block> updated_blocks = blocks;
  for (const auto& pu : res.block_updated_pins) {
    updated_blocks[pu.first].pins = pu.second;
  }
  auto dist_cross = [&](Id bid_a, Id pin_a, Id bid_b, Id pin_b,
                        const std::unordered_map<Id, Block>& bmap_b,
                        const std::unordered_map<Id, Rect>& rmap_b) -> double {
    const Point pa =
        pin_center(updated_blocks.at(bid_a), final_rects.at(bid_a), pin_a);
    const Point pb = pin_center(bmap_b.at(bid_b), rmap_b.at(bid_b), pin_b);
    return std::abs(pa.x - pb.x) + std::abs(pa.y - pb.y);
  };
  const double rtl_cross_len =
      dist_cross(5, 2, 10, 1, updated_blocks, final_rects) +
      dist_cross(2, 3, 12, 2, updated_blocks, final_rects);
  const double ltr_cross_len =
      dist_cross(5, 2, 10, 1, blocks, ltr_ctrl_rects) +
      dist_cross(2, 3, 12, 2, blocks, ltr_ctrl_rects);
  CHECK(rtl_cross_len < ltr_cross_len);

  // Per-edge RouteMethod marks & zero physical block flip.
  for (const auto& fs : res.block_flipped_states) {
    CHECK(!hints.at(fs.first).is_physical);
  }
  for (const auto& kv : res.layered_routes) {
    if (kv.first <= 7) {
      CHECK(res.route_methods.at(kv.first) == RouteMethod::kElectrical);
    } else {
      CHECK(res.route_methods.at(kv.first) == RouteMethod::kLayered);
    }
  }

  LocalOrthogonalRouter router;
  for (const auto& kv : blocks) {
    router.AddBlock(kv.second);
  }
  for (const auto& kv : conns) {
    router.AddConnector(kv.second);
  }
  router.MoveBlocksBatch(res.block_rects);
  for (const auto& pu : res.block_updated_pins) {
    (void)router.UpdateBlockPins(pu.first, final_rects.at(pu.first), pu.second);
  }
  const std::vector<Id> rejected = router.ApplyLayeredRoutesBatch(
      res.layered_routes, res.primary_route_method, &res.route_methods);
  CHECK(rejected.empty());
  std::vector<Id> fb = res.fallback_route_conns;
  if (!fb.empty()) {
    (void)router.AutoRouteConnectors(fb);
  }
  for (const auto& kv : conns) {
    const Route& r = router.route(kv.first);
    CHECK(r.status == Status::kValid);
    if (kv.first <= 7) {
      CHECK(r.method == RouteMethod::kElectrical);
    } else {
      CHECK(r.method == RouteMethod::kLayered);
    }
    VerifyElectricalRouteGeometry(kv.second, r.points, updated_blocks,
                                  final_rects);
  }
}

void TestHybridLayoutOpenLoopBoostExcitationDocking() {
  // Boost electrical power stage + two open-loop excitation blocks (Step -> 1,
  // Pulse -> gate of 2).
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1,
               {400.0, 200.0, 448.0, 240.0},
               {{1, 1.0, 0.5, kRight},
                {2, 0.5, 1.0, kDown},
                {3, 0.0, 0.5, kLeft}}};
  blocks[2] = {2,
               {100.0, 20.0, 148.0, 60.0},
               {{1, 0.0, 0.5, kLeft},
                {2, 1.0, 0.5, kRight},
                {3, 0.5, 1.0, kDown}}};
  blocks[3] = {3,
               {220.0, 80.0, 268.0, 112.0},
               {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[4] = {4,
               {320.0, 120.0, 356.0, 168.0},
               {{1, 0.5, 0.0, kUp}, {2, 0.5, 1.0, kDown}}};
  blocks[5] = {5, {10.0, 10.0, 40.0, 34.0}, {{1, 0.5, 0.0, kUp}}};

  // Scrambled open-loop Step (10) and Pulse (11) blocks far away initially.
  blocks[10] = {10, {900.0, 600.0, 944.0, 632.0}, {{1, 1.0, 0.5, kRight}}};
  blocks[11] = {11, {900.0, 700.0, 944.0, 732.0}, {{1, 0.5, 0.0, kUp}}};

  std::unordered_map<Id, BlockLayoutHint> hints;
  for (Id id = 1; id <= 5; ++id) {
    hints[id].is_physical = true;
    hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
  }
  hints[1].electrical_role = ElectricalRole::kSource;
  hints[5].electrical_role = ElectricalRole::kGroundRef;

  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 1, 1, 2, 1};
  conns[2] = {2, 2, 2, 3, 1};
  conns[3] = {3, 3, 2, 4, 1};
  conns[4] = {4, 1, 2, 5, 1};
  conns[5] = {5, 4, 2, 5, 1};
  // Open-loop control drive edges.
  conns[10] = {10, 10, 1, 1, 3};  // Step -> left port of Source
  conns[11] = {11, 11, 1, 2, 3};  // Pulse -> bottom gate port of Switch 2

  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  for (Id id = 1; id <= 5; ++id) {
    edge_hints[id] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  }
  edge_hints[10] = {0.0, 0.0, false, LayoutPhysicalDomain::kNone, -1};
  edge_hints[11] = {0.0, 0.0, false, LayoutPhysicalDomain::kNone, -1};

  LayoutConfig cfg;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.block_rects.size() == blocks.size());
  VerifyDisjointRoutesAndFallback(res, conns);

  const auto final_rects = BuildFinalRectMap(blocks, res);
  std::vector<std::pair<Id, Rect>> padded;
  for (const auto& kv : final_rects) {
    padded.emplace_back(
        kv.first,
        Rect{kv.second.l - cfg.obstacle_buffer, kv.second.t - cfg.obstacle_buffer,
             kv.second.r + cfg.obstacle_buffer,
             kv.second.b + cfg.obstacle_buffer});
  }
  VerifyNoBlockOverlap(padded);

  // Step 10 docks closely to the left of Source 1 (vertically aligned on pin
  // 1.3); Pulse 11 docks below Switch 2 aligned near gate pin 2.3; zero
  // physical block flip.
  const Rect& r1 = final_rects.at(1);
  const Rect& r2 = final_rects.at(2);
  const Rect& r10 = final_rects.at(10);
  const Rect& r11 = final_rects.at(11);
  CHECK(r10.r < r1.l);
  CHECK(r1.l - r10.r < 120.0);
  const double step_cy = 0.5 * (r10.t + r10.b);
  const double src_pin3_y = r1.t + 0.5 * (r1.b - r1.t);
  CHECK(std::abs(step_cy - src_pin3_y) < 25.0);
  CHECK(r11.t >= r2.b - 1e-6);
  CHECK(std::abs(0.5 * (r11.l + r11.r) - 0.5 * (r2.l + r2.r)) < 60.0);
  CHECK(std::hypot(0.5 * (r11.l + r11.r) - 0.5 * (r2.l + r2.r),
                   0.5 * (r11.t + r11.b) - 0.5 * (r2.t + r2.b)) < 260.0);
  for (const auto& fs : res.block_flipped_states) {
    CHECK(!hints.at(fs.first).is_physical);
  }

  std::unordered_map<Id, Block> updated_blocks = blocks;
  for (const auto& pu : res.block_updated_pins) {
    updated_blocks[pu.first].pins = pu.second;
  }
  LocalOrthogonalRouter router;
  for (const auto& kv : blocks) {
    router.AddBlock(kv.second);
  }
  for (const auto& kv : conns) {
    router.AddConnector(kv.second);
  }
  router.MoveBlocksBatch(res.block_rects);
  for (const auto& pu : res.block_updated_pins) {
    (void)router.UpdateBlockPins(pu.first, final_rects.at(pu.first), pu.second);
  }
  const std::vector<Id> rejected = router.ApplyLayeredRoutesBatch(
      res.layered_routes, res.primary_route_method, &res.route_methods);
  CHECK(rejected.empty());
  std::vector<Id> fb = res.fallback_route_conns;
  if (!fb.empty()) {
    (void)router.AutoRouteConnectors(fb);
  }
  for (const auto& kv : conns) {
    const Route& r = router.route(kv.first);
    CHECK(r.status == Status::kValid);
    VerifyElectricalRouteGeometry(kv.second, r.points, updated_blocks,
                                  final_rects);
  }
  const Route& r10_route = router.route(10);
  CHECK(r10_route.points.size() == 2);
  CHECK(std::abs(r10_route.points.front().y - r10_route.points.back().y) <=
        1e-3);
}

void TestElectricalThreePhaseBundleOrderPreserving() {
  auto segs_intersect = [](Point a0, Point a1, Point b0, Point b1) -> bool {
    const double eps = 1e-6;
    const bool ah = std::abs(a0.y - a1.y) <= eps;
    const bool bh = std::abs(b0.y - b1.y) <= eps;
    if (ah && bh) {
      if (std::abs(a0.y - b0.y) > eps) return false;
      return std::max(std::min(a0.x, a1.x), std::min(b0.x, b1.x)) <=
             std::min(std::max(a0.x, a1.x), std::max(b0.x, b1.x)) + eps;
    }
    if (!ah && !bh) {
      if (std::abs(a0.x - b0.x) > eps) return false;
      return std::max(std::min(a0.y, a1.y), std::min(b0.y, b1.y)) <=
             std::min(std::max(a0.y, a1.y), std::max(b0.y, b1.y)) + eps;
    }
    const Point ha0 = ah ? a0 : b0;
    const Point ha1 = ah ? a1 : b1;
    const Point va0 = ah ? b0 : a0;
    const Point va1 = ah ? b1 : a1;
    const double hy = 0.5 * (ha0.y + ha1.y);
    const double vx = 0.5 * (va0.x + va1.x);
    return vx >= std::min(ha0.x, ha1.x) - eps &&
           vx <= std::max(ha0.x, ha1.x) + eps &&
           hy >= std::min(va0.y, va1.y) - eps &&
           hy <= std::max(va0.y, va1.y) + eps;
  };

  auto extract_trunk_coord = [](const std::vector<Point>& pts,
                                bool vertical_trunk) -> double {
    for (std::size_t i = 1; i < pts.size(); ++i) {
      if (vertical_trunk) {
        if (std::abs(pts[i - 1].x - pts[i].x) <= 1e-6 &&
            std::abs(pts[i - 1].y - pts[i].y) > 1.0) {
          return pts[i].x;
        }
      } else {
        if (std::abs(pts[i - 1].y - pts[i].y) <= 1e-6 &&
            std::abs(pts[i - 1].x - pts[i].x) > 1.0) {
          return pts[i].y;
        }
      }
    }
    return 0.0;
  };

  auto run_bundle_case = [&](const Block& b1, const Block& b2,
                             bool expect_vertical_trunk,
                             bool expect_descending_trunk) {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = b1;
    blocks[2] = b2;
    std::unordered_map<Id, Conn> conns;
    conns[10] = {10, 1, 1, 2, 1};
    conns[11] = {11, 1, 2, 2, 2};
    conns[12] = {12, 1, 3, 2, 3};

    std::unordered_map<Id, BlockLayoutHint> hints;
    for (Id id : {1u, 2u}) {
      hints[id].is_physical = true;
      hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
      hints[id].electrical_role = ElectricalRole::kThreePhaseBundle;
      hints[id].locked = true;
    }
    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    edge_hints[10] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, 0};
    edge_hints[11] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, 1};
    edge_hints[12] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, 2};

    LayoutConfig cfg;
    cfg.wire_channel_step = 12.0;
    const LayoutResult res =
        ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
    CHECK(res.primary_route_method == RouteMethod::kElectrical);
    CHECK(res.fallback_route_conns.empty());
    CHECK(res.layered_routes.size() == 3);

    const auto final_rects = BuildFinalRectMap(blocks, res);
    LocalOrthogonalRouter router;
    router.AddBlock(blocks.at(1));
    router.AddBlock(blocks.at(2));
    for (const auto& kv : conns) {
      router.AddConnector(kv.second);
    }
    const std::vector<Id> rejected = router.ApplyLayeredRoutesBatch(
        res.layered_routes, res.primary_route_method, &res.route_methods);
    CHECK(rejected.empty());

    std::unordered_map<Id, std::vector<Point>> wire_map;
    for (Id cid : {10u, 11u, 12u}) {
      const Route& r = router.route(cid);
      CHECK(r.status == Status::kValid);
      CHECK(r.method == RouteMethod::kElectrical);
      VerifyElectricalRouteGeometry(conns.at(cid), r.points, blocks,
                                    final_rects);
      wire_map[cid] = r.points;
    }

    for (Id a_id : {10u, 11u}) {
      for (Id b_id : {11u, 12u}) {
        if (a_id >= b_id) continue;
        const auto& pa = wire_map.at(a_id);
        const auto& pb = wire_map.at(b_id);
        for (std::size_t i = 1; i < pa.size(); ++i) {
          for (std::size_t j = 1; j < pb.size(); ++j) {
            CHECK(!segs_intersect(pa[i - 1], pa[i], pb[j - 1], pb[j]));
          }
        }
      }
    }

    const double ta = extract_trunk_coord(wire_map.at(10), expect_vertical_trunk);
    const double tb = extract_trunk_coord(wire_map.at(11), expect_vertical_trunk);
    const double tc = extract_trunk_coord(wire_map.at(12), expect_vertical_trunk);
    if (expect_descending_trunk) {
      CHECK(ta > tb && tb > tc);
      CHECK(ta - tb >= cfg.wire_channel_step - 1e-6);
      CHECK(tb - tc >= cfg.wire_channel_step - 1e-6);
    } else {
      CHECK(ta < tb && tb < tc);
      CHECK(tb - ta >= cfg.wire_channel_step - 1e-6);
      CHECK(tc - tb >= cfg.wire_channel_step - 1e-6);
    }
  };

  // 1) Rightward + Down Z (kRight -> kLeft, dy > 0).
  run_bundle_case(
      {1,
       {0.0, 0.0, 60.0, 90.0},
       {{1, 1.0, 0.2, kRight}, {2, 1.0, 0.5, kRight}, {3, 1.0, 0.8, kRight}}},
      {2,
       {220.0, 80.0, 280.0, 170.0},
       {{1, 0.0, 0.2, kLeft}, {2, 0.0, 0.5, kLeft}, {3, 0.0, 0.8, kLeft}}},
      true, true);

  // 2) Rightward + Up Z (kRight -> kLeft, dy < 0).
  run_bundle_case(
      {1,
       {0.0, 80.0, 60.0, 170.0},
       {{1, 1.0, 0.2, kRight}, {2, 1.0, 0.5, kRight}, {3, 1.0, 0.8, kRight}}},
      {2,
       {220.0, 0.0, 280.0, 90.0},
       {{1, 0.0, 0.2, kLeft}, {2, 0.0, 0.5, kLeft}, {3, 0.0, 0.8, kLeft}}},
      true, false);

  // 3) Leftward + Down Z (dx < 0: src on right kLeft -> dst on left kRight).
  run_bundle_case(
      {1,
       {220.0, 0.0, 280.0, 90.0},
       {{1, 0.0, 0.2, kLeft}, {2, 0.0, 0.5, kLeft}, {3, 0.0, 0.8, kLeft}}},
      {2,
       {0.0, 80.0, 60.0, 170.0},
       {{1, 1.0, 0.2, kRight}, {2, 1.0, 0.5, kRight}, {3, 1.0, 0.8, kRight}}},
      true, false);

  // 4) Upward + Right Z (dy < 0: src below kUp -> dst above right kDown).
  run_bundle_case(
      {1,
       {0.0, 220.0, 90.0, 280.0},
       {{1, 0.2, 0.0, kUp}, {2, 0.5, 0.0, kUp}, {3, 0.8, 0.0, kUp}}},
      {2,
       {80.0, 0.0, 170.0, 60.0},
       {{1, 0.2, 1.0, kDown}, {2, 0.5, 1.0, kDown}, {3, 0.8, 1.0, kDown}}},
      false, false);

  // 5) Same-side C-shape (kRight -> kRight, folded U-turn order) places trunk
  // strictly outside both blocks in non-crossing nested order.
  run_bundle_case(
      {1,
       {0.0, 0.0, 60.0, 90.0},
       {{1, 1.0, 0.2, kRight}, {2, 1.0, 0.5, kRight}, {3, 1.0, 0.8, kRight}}},
      {2,
       {0.0, 150.0, 90.0, 240.0},
       {{1, 1.0, 0.8, kRight}, {2, 1.0, 0.5, kRight}, {3, 1.0, 0.2, kRight}}},
      true, true);
}

void TestAutoLayoutEndToEndNetlistInvariance() {
  auto verify_netlist_invariance =
      [](const std::unordered_map<Id, Block>& blocks,
         const std::unordered_map<Id, Conn>& conns,
         const std::unordered_map<Id, BlockLayoutHint>& hints,
         const LayoutConfig& cfg,
         const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
         bool expect_flip = false) {
        const std::vector<EquipotentialNet> pre_nets =
            BuildEquipotentialNets(blocks, conns, hints, edge_hints, cfg);
        const LayoutResult res =
            ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
        if (expect_flip) {
          CHECK(!res.block_flipped_states.empty());
        }

        std::unordered_map<Id, Block> post_blocks = blocks;
        for (const auto& kv : res.block_rects) {
          post_blocks[kv.first].rect = kv.second;
        }
        for (const auto& pu : res.block_updated_pins) {
          post_blocks[pu.first].pins = pu.second;
        }

        const std::vector<EquipotentialNet> post_nets =
            BuildEquipotentialNets(post_blocks, conns, hints, edge_hints, cfg);
        CHECK(pre_nets.size() == post_nets.size());
        for (std::size_t i = 0; i < pre_nets.size(); ++i) {
          CHECK(pre_nets[i].terminals == post_nets[i].terminals);
          CHECK(pre_nets[i].conn_ids == post_nets[i].conn_ids);
        }

        LocalOrthogonalRouter router;
        for (const auto& kv : blocks) {
          router.AddBlock(kv.second);
        }
        for (const auto& kv : conns) {
          router.AddConnector(kv.second);
        }
        router.MoveBlocksBatch(res.block_rects);
        for (const auto& pu : res.block_updated_pins) {
          (void)router.UpdateBlockPins(pu.first,
                                       post_blocks.at(pu.first).rect,
                                       pu.second);
        }
        const std::vector<Id> rejected = router.ApplyLayeredRoutesBatch(
            res.layered_routes, res.primary_route_method, &res.route_methods);
        std::vector<Id> fb = res.fallback_route_conns;
        fb.insert(fb.end(), rejected.begin(), rejected.end());
        if (!fb.empty()) {
          (void)router.AutoRouteConnectors(fb);
        }
        const auto post_rects = BuildFinalRectMap(blocks, res);
        const auto& committed_conns = router.all_conns();
        CHECK(committed_conns.size() == conns.size());
        for (const auto& kv : conns) {
          const Conn& orig_c = kv.second;
          const Conn& post_c = committed_conns.at(kv.first);
          CHECK(orig_c.src == post_c.src && orig_c.sp == post_c.sp &&
                orig_c.dst == post_c.dst && orig_c.dp == post_c.dp);
          const Route& r = router.route(kv.first);
          CHECK(r.status == Status::kValid);
          VerifyElectricalRouteGeometry(orig_c, r.points, post_blocks,
                                        post_rects);
        }
      };

  // 1) Pure control cycle.
  {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = {1, {0, 0, 40, 32}, {{1, 1.0, 0.5, kRight}}};
    blocks[2] = {2,
                 {80, 0, 120, 32},
                 {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    blocks[3] = {3,
                 {160, 0, 200, 32},
                 {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 1, 1, 2, 1};
    conns[2] = {2, 2, 2, 3, 1};
    conns[3] = {3, 3, 2, 1, 1};
    verify_netlist_invariance(blocks, conns, {}, {}, {});
  }

  // 2) Pure electrical multi-terminal + rail graph.
  {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = {1, {0, 0, 44, 32}, {{1, 1.0, 0.5, kRight}, {2, 0.5, 1.0, kDown}}};
    blocks[2] = {2, {100, 0, 144, 32}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    blocks[3] = {3, {200, 0, 244, 32}, {{1, 0.0, 0.5, kLeft}, {2, 0.5, 1.0, kDown}}};
    blocks[4] = {4, {100, 80, 144, 112}, {{1, 0.5, 0.0, kUp}, {2, 0.5, 1.0, kDown}}};
    blocks[5] = {5, {100, 160, 132, 184}, {{1, 0.5, 0.0, kUp}}};
    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 1, 1, 2, 1};
    conns[2] = {2, 2, 2, 3, 1};
    conns[3] = {3, 2, 2, 4, 1};
    conns[4] = {4, 1, 2, 5, 1};
    conns[5] = {5, 4, 2, 5, 1};
    conns[6] = {6, 3, 2, 5, 1};
    std::unordered_map<Id, BlockLayoutHint> hints;
    for (Id id = 1; id <= 5; ++id) {
      hints[id].is_physical = true;
      hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
    }
    hints[1].electrical_role = ElectricalRole::kSource;
    hints[5].electrical_role = ElectricalRole::kGroundRef;
    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    for (Id id = 1; id <= 6; ++id) {
      edge_hints[id] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    }
    verify_netlist_invariance(blocks, conns, hints, {}, edge_hints);
  }

  // 3) Hybrid closed-loop electrical + control graph starting LTR so auto RTL
  // flip triggers during ComputeAutoLayout.
  {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = {1, {0, 0, 44, 32}, {{1, 1.0, 0.5, kRight}, {2, 0.5, 1.0, kDown}}};
    blocks[2] = {2, {120, 0, 164, 32}, {{1, 0.0, 0.5, kLeft}, {2, 0.5, 1.0, kDown}}};
    blocks[10] = {10, {0, 140, 44, 172}, {{1, 0.5, 0.0, kUp}, {2, 1.0, 0.5, kRight}}};
    blocks[11] = {11, {120, 140, 164, 172}, {{1, 0.0, 0.5, kLeft}, {2, 0.5, 0.0, kUp}}};
    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 1, 1, 2, 1};
    conns[10] = {10, 2, 2, 10, 1};
    conns[11] = {11, 10, 2, 11, 1};
    conns[12] = {12, 11, 2, 1, 2};
    std::unordered_map<Id, BlockLayoutHint> hints;
    hints[1].is_physical = true;
    hints[1].physical_domain = LayoutPhysicalDomain::kElectrical;
    hints[2].is_physical = true;
    hints[2].physical_domain = LayoutPhysicalDomain::kElectrical;
    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    edge_hints[1] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    verify_netlist_invariance(blocks, conns, hints, {}, edge_hints, true);
  }
}

void TestHybridLayoutNestedAreaAndLockedBlocksAvoidance() {
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {0, 0, 50, 40}, {{1, 1.0, 0.5, kRight}, {2, 0.5, 1.0, kDown}}};
  blocks[2] = {2, {100, 0, 150, 40}, {{1, 0.0, 0.5, kLeft}, {2, 0.5, 1.0, kDown}}};
  blocks[10] = {10, {0, 0, 50, 36}, {{1, 0.5, 0.0, kUp}, {2, 1.0, 0.5, kRight}}};
  blocks[11] = {11, {90, 0, 140, 36}, {{1, 0.0, 0.5, kLeft}, {2, 0.5, 0.0, kUp}}};
  blocks[20] = {20, {95, -5, 155, 45}, {{1, 0.5, 1.0, kDown}}};
  blocks[21] = {21, {20, 150, 80, 195}, {{1, 1.0, 0.5, kRight}}};

  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 1, 1, 2, 1};
  conns[2] = {2, 2, 2, 10, 1};
  conns[3] = {3, 10, 2, 11, 1};
  conns[4] = {4, 11, 2, 1, 2};
  conns[5] = {5, 20, 1, 10, 1};
  conns[6] = {6, 21, 1, 11, 1};

  std::unordered_map<Id, BlockLayoutHint> hints;
  hints[1].is_physical = true;
  hints[1].physical_domain = LayoutPhysicalDomain::kElectrical;
  hints[1].label_bottom_pad = 8.0;
  hints[2].is_physical = true;
  hints[2].physical_domain = LayoutPhysicalDomain::kElectrical;
  hints[2].label_bottom_pad = 8.0;
  hints[10].area_id = 100;
  hints[10].label_top_pad = 6.0;
  hints[11].area_id = 100;
  hints[11].label_top_pad = 6.0;
  hints[20].locked = true;
  hints[20].label_bottom_pad = 6.0;
  hints[21].locked = true;
  hints[21].label_right_pad = 6.0;

  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  edge_hints[1] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};

  std::unordered_map<Id, Id> area_parent;
  area_parent[100] = 101;

  LayoutConfig cfg;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints, area_parent);
  VerifyDisjointRoutesAndFallback(res, conns);

  const auto final_rects = BuildFinalRectMap(blocks, res);
  CHECK(final_rects.at(20).l == 95.0 && final_rects.at(20).t == -5.0);
  CHECK(final_rects.at(21).l == 20.0 && final_rects.at(21).t == 150.0);

  std::vector<std::pair<Id, Rect>> padded;
  for (const auto& kv : final_rects) {
    const auto hit = hints.find(kv.first);
    const BlockLayoutHint h =
        (hit != hints.end()) ? hit->second : BlockLayoutHint{};
    padded.emplace_back(
        kv.first, Rect{kv.second.l - h.label_left_pad - cfg.obstacle_buffer,
                       kv.second.t - h.label_top_pad - cfg.obstacle_buffer,
                       kv.second.r + h.label_right_pad + cfg.obstacle_buffer,
                       kv.second.b + h.label_bottom_pad + cfg.obstacle_buffer});
  }
  VerifyNoBlockOverlap(padded);

  std::unordered_map<Id, Rect> areas;
  for (const auto& akv : res.area_rects) {
    areas[akv.first] = akv.second;
  }
  CHECK(areas.count(100) == 1 && areas.count(101) == 1);
  const Rect& a100 = areas.at(100);
  const Rect& a101 = areas.at(101);
  for (Id id : {10u, 11u}) {
    const Rect& r = final_rects.at(id);
    CHECK(a100.l <= r.l && a100.r >= r.r && a100.t <= r.t && a100.b >= r.b);
  }
  CHECK(a101.l <= a100.l && a101.r >= a100.r && a101.t <= a100.t &&
        a101.b >= a100.b);
}

void TestHybridLayoutDenseCrossDomainCorridorNoCollinearOverlap() {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;

  blocks[1] = {1,
               {0.0, 0.0, 200.0, 40.0},
               {{1, 0.1, 1.0, kDown},
                {2, 0.2, 1.0, kDown},
                {3, 0.3, 1.0, kDown},
                {4, 0.4, 1.0, kDown},
                {5, 0.5, 1.0, kDown},
                {6, 0.6, 1.0, kDown},
                {7, 0.7, 1.0, kDown},
                {8, 0.8, 1.0, kDown},
                {9, 1.0, 0.5, kRight}}};
  blocks[2] = {2, {260.0, 0.0, 310.0, 40.0}, {{1, 0.0, 0.5, kLeft}}};
  blocks[10] = {10,
                {0.0, 120.0, 200.0, 160.0},
                {{1, 0.9, 0.0, kUp},
                 {2, 0.8, 0.0, kUp},
                 {3, 0.7, 0.0, kUp},
                 {4, 0.6, 0.0, kUp},
                 {5, 0.5, 0.0, kUp},
                 {6, 0.4, 0.0, kUp},
                 {7, 0.3, 0.0, kUp},
                 {8, 0.2, 0.0, kUp}}};

  for (Id id : {1u, 2u}) {
    hints[id].is_physical = true;
    hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
    hints[id].locked = true;
  }
  hints[10].locked = true;

  conns[1] = {1, 1, 9, 2, 1};
  edge_hints[1] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  for (Id k = 1; k <= 8; ++k) {
    conns[100 + k] = {100 + k, 1, k, 10, k};
  }

  LayoutConfig cfg;
  cfg.row_gap = 28.0;
  cfg.wire_channel_step = 15.0;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  VerifyDisjointRoutesAndFallback(res, conns);

  auto collinear_overlap = [](Point a0, Point a1, Point b0, Point b1) -> bool {
    const double eps = 1e-6;
    const bool ah = std::abs(a0.y - a1.y) <= eps;
    const bool av = std::abs(a0.x - a1.x) <= eps;
    const bool bh = std::abs(b0.y - b1.y) <= eps;
    const bool bv = std::abs(b0.x - b1.x) <= eps;
    if (ah && bh && std::abs(a0.y - b0.y) <= eps) {
      return std::min(std::max(a0.x, a1.x), std::max(b0.x, b1.x)) >
             std::max(std::min(a0.x, a1.x), std::min(b0.x, b1.x)) + eps;
    }
    if (av && bv && std::abs(a0.x - b0.x) <= eps) {
      return std::min(std::max(a0.y, a1.y), std::max(b0.y, b1.y)) >
             std::max(std::min(a0.y, a1.y), std::min(b0.y, b1.y)) + eps;
    }
    return false;
  };
  std::vector<const std::vector<Point>*> cross_accepted;
  for (const auto& kv : res.layered_routes) {
    if (kv.first > 100) {
      cross_accepted.push_back(&kv.second);
    }
  }
  for (std::size_t i = 0; i < cross_accepted.size(); ++i) {
    for (std::size_t j = i + 1; j < cross_accepted.size(); ++j) {
      const auto& pa = *cross_accepted[i];
      const auto& pb = *cross_accepted[j];
      for (std::size_t si = 1; si < pa.size(); ++si) {
        for (std::size_t sj = 1; sj < pb.size(); ++sj) {
          CHECK(!collinear_overlap(pa[si - 1], pa[si], pb[sj - 1], pb[sj]));
        }
      }
    }
  }

  LocalOrthogonalRouter router;
  for (const auto& kv : blocks) {
    router.AddBlock(kv.second);
  }
  for (const auto& kv : conns) {
    router.AddConnector(kv.second);
  }
  const std::vector<Id> rejected = router.ApplyLayeredRoutesBatch(
      res.layered_routes, res.primary_route_method, &res.route_methods);
  CHECK(rejected.empty());
  if (!res.fallback_route_conns.empty()) {
    (void)router.AutoRouteConnectors(res.fallback_route_conns);
  }
  for (const auto& kv : conns) {
    CHECK(router.route(kv.first).status == Status::kValid);
  }
}

void TestElectricalBoostVerticalShuntSourceAndHybridDocking() {
  std::unordered_map<Id, Block> blocks;
  auto make_series = [](Id id, double x, double y) -> Block {
    return {id,
            {x, y, x + 64.0, y + 42.0},
            {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  };
  auto make_shunt = [](Id id, double x, double y) -> Block {
    return {id,
            {x, y, x + 48.0, y + 56.0},
            {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  };

  // Spine: 1(A), 2(L), 3(R_s), 4(D) — deliberately scrambled.
  blocks[1] = {1,
               {430.0, 310.0, 490.0, 356.0},
               {{100, 0.0, 0.5, kLeft},
                {200, 1.0, 0.5, kRight},
                {400, 0.5, 1.0, kDown}}};
  blocks[2] = make_series(2, 140.0, 220.0);
  blocks[3] = make_series(3, 560.0, 120.0);
  blocks[4] = make_series(4, 240.0, 60.0);
  // Shunts: 5(CVS), 6(V_in), 7(IGBT), 8(V_out), 9(C), 10(R_load).
  // Deliberately scramble V_out/C/R_load initial X: 640, 490, 210.
  blocks[5] = {5,
               {590.0, 340.0, 642.0, 396.0},
               {{100, 0.0, 0.5, kLeft},
                {300, 0.5, 0.0, kUp},
                {400, 0.5, 1.0, kDown}}};
  blocks[6] = {6,
               {80.0, 410.0, 128.0, 466.0},
               {{200, 1.0, 0.5, kRight},
                {300, 0.5, 0.0, kUp},
                {400, 0.5, 1.0, kDown}}};
  blocks[7] = {7,
               {330.0, 170.0, 386.0, 226.0},
               {{100, 0.0, 0.5, kLeft},
                {300, 0.5, 0.0, kUp},
                {400, 0.5, 1.0, kDown}}};
  blocks[8] = {8,
               {640.0, 440.0, 688.0, 496.0},
               {{200, 1.0, 0.5, kRight},
                {300, 0.5, 0.0, kUp},
                {400, 0.5, 1.0, kDown}}};
  blocks[9] = make_shunt(9, 490.0, 360.0);
  blocks[10] = make_shunt(10, 210.0, 220.0);
  blocks[11] = {11, {410.0, 40.0, 454.0, 76.0}, {{300, 0.5, 0.0, kUp}}};
  // Control excitations / closed-loop blocks.
  blocks[12] = {12, {30.0, 120.0, 86.0, 162.0}, {{200, 1.0, 0.5, kRight}}};
  blocks[13] = {13, {110.0, 520.0, 170.0, 562.0}, {{200, 1.0, 0.5, kRight}}};
  blocks[14] = {14,
                {600.0, 500.0, 648.0, 548.0},
                {{100, 0.0, 0.33, kLeft},
                 {101, 0.0, 0.67, kLeft},
                 {200, 1.0, 0.5, kRight}}};
  blocks[15] = {15,
                {260.0, 560.0, 308.0, 604.0},
                {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  blocks[16] = {16,
                {430.0, 490.0, 530.0, 550.0},
                {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};

  std::unordered_map<Id, BlockLayoutHint> hints;
  for (Id id = 1; id <= 11; ++id) {
    hints[id].is_physical = true;
    hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
  }
  hints[5].electrical_role = ElectricalRole::kSource;
  hints[6].electrical_role = ElectricalRole::kSensor;
  hints[8].electrical_role = ElectricalRole::kSensor;
  hints[10].electrical_role = ElectricalRole::kLoad;
  hints[11].electrical_role = ElectricalRole::kGroundRef;

  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 5, 300, 1, 100};
  conns[2] = {2, 6, 300, 1, 100};
  conns[3] = {3, 1, 200, 2, 100};
  conns[4] = {4, 2, 200, 3, 100};
  conns[5] = {5, 3, 200, 4, 100};
  conns[6] = {6, 3, 200, 7, 300};
  conns[7] = {7, 4, 200, 8, 300};
  conns[8] = {8, 4, 200, 9, 300};
  conns[9] = {9, 4, 200, 10, 300};
  conns[10] = {10, 5, 400, 11, 300};
  conns[11] = {11, 6, 400, 11, 300};
  conns[12] = {12, 7, 400, 11, 300};
  conns[13] = {13, 8, 400, 11, 300};
  conns[14] = {14, 9, 400, 11, 300};
  conns[15] = {15, 10, 400, 11, 300};
  conns[16] = {16, 12, 200, 5, 100};
  conns[17] = {17, 13, 200, 14, 100};
  conns[18] = {18, 8, 200, 14, 101};
  conns[19] = {19, 14, 200, 15, 100};
  conns[20] = {20, 15, 200, 16, 100};
  conns[21] = {21, 16, 200, 7, 100};

  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  for (Id id = 1; id <= 15; ++id) {
    edge_hints[id] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  }
  for (Id id = 16; id <= 21; ++id) {
    edge_hints[id] = {0.0, 0.0, false, LayoutPhysicalDomain::kNone, -1};
  }

  LayoutConfig cfg;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  VerifyNoBlockOverlap(res.block_rects);
  VerifyDisjointRoutesAndFallback(res, conns);

  const auto fr = BuildFinalRectMap(blocks, res);
  auto cx = [&](Id id) { return 0.5 * (fr.at(id).l + fr.at(id).r); };
  auto cy = [&](Id id) { return 0.5 * (fr.at(id).t + fr.at(id).b); };

  // Top spine horizontal order: A -> L -> R_s -> D.
  CHECK(cx(1) < cx(2) && cx(2) < cx(3) && cx(3) < cx(4));
  // Vertical shunt CVS(5) sits below spine and leftmost before V_in(6) and A(1).
  CHECK(fr.at(5).t > fr.at(1).b);
  CHECK(cx(5) < cx(6) && cx(6) < cx(1));
  // Independent Step(12) docks closely to the left of CVS(5).
  CHECK(fr.at(12).r < fr.at(5).l);
  CHECK(fr.at(5).l - fr.at(12).r < 120.0);
  CHECK(std::abs(cy(12) - cy(5)) < 25.0);
  // Lower closed-loop flips RTL: Sum(14) > PI(15) > PWM(16).
  CHECK(cx(14) > cx(15) && cx(15) > cx(16));
  // Strict vertical separation between physical stage and lower loop.
  CHECK(fr.at(11).b < fr.at(14).t);

  // Exact pin-axis collinearity & 2-point straight lines on spine edges.
  auto pin_y = [&](Id bid, Id pid) -> double {
    const Rect& r = fr.at(bid);
    for (const auto& p : blocks.at(bid).pins) {
      if (p.id == pid) return r.t + p.y * (r.b - r.t);
    }
    return 0.0;
  };
  auto pin_x = [&](Id bid, Id pid) -> double {
    const Rect& r = fr.at(bid);
    for (const auto& p : blocks.at(bid).pins) {
      if (p.id == pid) return r.l + p.x * (r.r - r.l);
    }
    return 0.0;
  };
  CHECK(std::abs(pin_y(1, 200) - pin_y(2, 100)) <= 1e-3);
  CHECK(std::abs(pin_y(2, 200) - pin_y(3, 100)) <= 1e-3);
  CHECK(std::abs(pin_y(3, 200) - pin_y(4, 100)) <= 1e-3);
  std::unordered_map<Id, std::vector<Point>> layered_pts;
  for (const auto& kv : res.layered_routes) {
    layered_pts[kv.first] = kv.second;
  }
  for (Id cid : {Id(3), Id(4), Id(5)}) {
    CHECK(layered_pts.at(cid).size() == 2);
  }
  // All physical routes commit kElectrical.
  for (Id cid = 1; cid <= 15; ++cid) {
    CHECK(res.route_methods.at(cid) == RouteMethod::kElectrical);
  }
  // Top input & output nets use Trunk-and-Tap: horizontal segment stays at
  // exact spine pin Y without downward Z-jogs.
  const double y_in_trunk = pin_y(1, 100);
  for (Id cid : {Id(1), Id(2)}) {
    const auto& pts = layered_pts.at(cid);
    for (std::size_t i = 1; i < pts.size(); ++i) {
      if (std::abs(pts[i - 1].y - pts[i].y) <= 1e-6 &&
          std::abs(pts[i - 1].x - pts[i].x) > 1.0) {
        CHECK(std::abs(pts[i].y - y_in_trunk) <= 1e-3);
      }
    }
  }
  const double y_out_trunk = pin_y(4, 200);
  for (Id cid : {Id(7), Id(8), Id(9)}) {
    const auto& pts = layered_pts.at(cid);
    for (std::size_t i = 1; i < pts.size(); ++i) {
      if (std::abs(pts[i - 1].y - pts[i].y) <= 1e-6 &&
          std::abs(pts[i - 1].x - pts[i].x) > 1.0) {
        CHECK(std::abs(pts[i].y - y_out_trunk) <= 1e-3);
      }
    }
  }
  // Semantic output shunt order: V_out(8) < C(9) < R_load(10).
  CHECK(cx(8) < cx(9) && cx(9) < cx(10));
  // GND(11) top pin X aligns with leftmost shunt CVS(5) bottom pin X.
  CHECK(std::abs(pin_x(11, 300) - pin_x(5, 400)) <= 1e-3);
}

void TestElectricalEquipotentialSolderJoints() {
  LocalOrthogonalRouter router;
  router.AddBlock({1, {0.0, 80.0, 50.0, 120.0}, {{100, 1.0, 0.5, kRight}}});
  router.AddBlock({2,
                   {125.0, 200.0, 175.0, 240.0},
                   {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}});
  router.AddBlock({3,
                   {225.0, 200.0, 275.0, 240.0},
                   {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}});
  router.AddBlock({4, {160.0, 20.0, 200.0, 60.0}, {{400, 0.5, 1.0, kDown}}});
  router.AddBlock({5, {160.0, 140.0, 200.0, 180.0}, {{300, 0.5, 0.0, kUp}}});
  router.AddBlock({6, {280.0, 300.0, 320.0, 340.0}, {{300, 0.5, 0.0, kUp}}});

  router.AddConnector({1, 2, 300, 1, 100});
  router.AddConnector({2, 3, 300, 1, 100});
  router.AddConnector({3, 4, 400, 5, 300});
  router.AddConnector({4, 2, 400, 6, 300});
  router.AddConnector({5, 3, 400, 6, 300});

  auto make_route = [](Status st, std::vector<Point> pts) {
    Route r;
    r.status = st;
    r.points = std::move(pts);
    return r;
  };
  router.RestoreRoute(
      1, make_route(Status::kValid,
                    {{150.0, 200.0}, {150.0, 100.0}, {50.0, 100.0}}));
  router.RestoreRoute(
      2, make_route(Status::kValid,
                    {{250.0, 200.0}, {250.0, 100.0}, {50.0, 100.0}}));
  router.RestoreRoute(
      3, make_route(Status::kValid, {{180.0, 60.0}, {180.0, 140.0}}));
  router.RestoreRoute(
      4, make_route(Status::kValid,
                    {{150.0, 240.0}, {150.0, 300.0}, {300.0, 300.0}}));
  router.RestoreRoute(
      5, make_route(Status::kValid,
                    {{250.0, 240.0}, {250.0, 300.0}, {300.0, 300.0}}));

  std::unordered_map<Id, std::uint64_t> net_ids;
  net_ids[1] = 0x8000000000000001ULL;
  net_ids[2] = 0x8000000000000001ULL;
  net_ids[3] = 0x8000000000000002ULL;
  net_ids[4] = 0x8000000000000003ULL;
  net_ids[5] = 0x8000000000000003ULL;

  const auto joints = router.ComputeSolderJoints({1, 2, 3, 4, 5}, &net_ids);
  auto has_joint_near = [&](double x, double y) -> bool {
    for (const auto& j : joints) {
      if (std::abs(j.x - x) < 1e-2 && std::abs(j.y - y) < 1e-2) {
        return true;
      }
    }
    return false;
  };
  CHECK(has_joint_near(150.0, 100.0));
  CHECK(has_joint_near(250.0, 300.0));
  // Shared net terminal endpoints must NOT receive spurious solder dots.
  CHECK(!has_joint_near(50.0, 100.0));
  CHECK(!has_joint_near(300.0, 300.0));
  // Distinct nets crossing at (180, 100) must NOT receive a solder dot.
  CHECK(!has_joint_near(180.0, 100.0));
}

void TestHybridDockingAvoidsPhysicalBusAndBfsReachableRtl() {
  std::unordered_map<Id, Block> blocks;
  // Physical island: 1(SeriesLeft), 2(SeriesRight), 3(CVS), 4(V_out), 5(GND).
  // Include an upper physical return bus across left corridor so Step(6) docking
  // respects phys_res.layered_routes obstacle buffer without crossing wires.
  blocks[1] = {1,
               {320.0, 140.0, 384.0, 182.0},
               {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  blocks[2] = {2,
               {480.0, 140.0, 544.0, 182.0},
               {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  blocks[3] = {3,
               {240.0, 260.0, 292.0, 316.0},
               {{100, 0.0, 0.5, kLeft},
                {300, 0.5, 0.0, kUp},
                {400, 0.5, 1.0, kDown}}};
  blocks[4] = {4,
               {560.0, 260.0, 610.0, 316.0},
               {{200, 1.0, 0.5, kRight},
                {300, 0.5, 0.0, kUp},
                {400, 0.5, 1.0, kDown}}};
  blocks[5] = {5, {244.0, 360.0, 288.0, 396.0}, {{300, 0.5, 0.0, kUp}}};
  // Independent excitation Step(6) -> CVS(3, pin 100).
  blocks[6] = {6, {40.0, 268.0, 96.0, 308.0}, {{200, 1.0, 0.5, kRight}}};
  // Multi-hop feedback loop from V_out(4, 200) -> Sum(7) -> PI(8) -> Comp(9) -> 3(100)
  // Wait: let's feed Comp(9) to a second switch block 10(kUp/kDown/kLeft).
  blocks[10] = {10,
                {410.0, 260.0, 466.0, 316.0},
                {{100, 0.0, 0.5, kLeft},
                 {300, 0.5, 0.0, kUp},
                 {400, 0.5, 1.0, kDown}}};
  blocks[7] = {7,
               {650.0, 500.0, 698.0, 548.0},
               {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  blocks[8] = {8,
               {470.0, 500.0, 526.0, 544.0},
               {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  blocks[9] = {9,
               {290.0, 500.0, 346.0, 544.0},
               {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  // Unrelated open-loop block 11 driving Sum(7) reference input.
  blocks[11] = {11, {730.0, 460.0, 786.0, 502.0}, {{200, 1.0, 0.5, kRight}}};

  std::unordered_map<Id, BlockLayoutHint> hints;
  for (Id id : {Id(1), Id(2), Id(3), Id(4), Id(5), Id(10)}) {
    hints[id].is_physical = true;
    hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
  }
  hints[3].electrical_role = ElectricalRole::kSource;
  hints[4].electrical_role = ElectricalRole::kSensor;
  hints[5].electrical_role = ElectricalRole::kGroundRef;

  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 3, 300, 1, 100};
  conns[2] = {2, 1, 200, 2, 100};
  conns[3] = {3, 1, 200, 10, 300};
  conns[4] = {4, 2, 200, 4, 300};
  conns[5] = {5, 3, 400, 5, 300};
  conns[6] = {6, 10, 400, 5, 300};
  conns[7] = {7, 4, 400, 5, 300};
  conns[8] = {8, 6, 200, 3, 100};
  conns[9] = {9, 4, 200, 7, 100};
  conns[10] = {10, 7, 200, 8, 100};
  conns[11] = {11, 8, 200, 9, 100};
  conns[12] = {12, 9, 200, 10, 100};
  conns[13] = {13, 11, 200, 7, 100};

  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  for (Id id = 1; id <= 7; ++id) {
    edge_hints[id] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  }
  for (Id id = 8; id <= 13; ++id) {
    edge_hints[id] = {0.0, 0.0, false, LayoutPhysicalDomain::kNone, -1};
  }

  LayoutConfig cfg;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  VerifyNoBlockOverlap(res.block_rects);
  VerifyDisjointRoutesAndFallback(res, conns);

  const auto fr = BuildFinalRectMap(blocks, res);
  auto cx = [&](Id id) { return 0.5 * (fr.at(id).l + fr.at(id).r); };
  // All multi-hop BFS-reachable feedback blocks 7 -> 8 -> 9 flip RTL cleanly.
  CHECK(cx(7) > cx(8) && cx(8) > cx(9));
  // Step(6) sits strictly left of CVS(3) without intersecting physical blocks.
  CHECK(fr.at(6).r < fr.at(3).l);
  CHECK(fr.at(5).b < fr.at(7).t);
}

void TestChannelNudgerPhysicalEquipotentialNetSharedBus() {
  Config cfg;
  cfg.enable_channel_nudging = true;
  cfg.nudge_distance = 12.0;
  cfg.max_nudge_distance = 36.0;
  LocalOrthogonalRouter router(cfg);
  // Two distinct source blocks (1, 2) feeding shared target block (3) bottom
  // rail, plus an unrelated control pair (4 -> 5) sharing the same channel Y.
  router.AddBlock({1, {80.0, 60.0, 120.0, 100.0}, {{400, 0.5, 1.0, kDown}}});
  router.AddBlock({2, {180.0, 60.0, 220.0, 100.0}, {{400, 0.5, 1.0, kDown}}});
  router.AddBlock({3, {280.0, 60.0, 320.0, 100.0}, {{400, 0.5, 1.0, kDown}}});
  router.AddBlock({4, {20.0, 80.0, 60.0, 120.0}, {{400, 0.5, 1.0, kDown}}});
  router.AddBlock({5, {340.0, 80.0, 380.0, 120.0}, {{400, 0.5, 1.0, kDown}}});

  router.AddConnector({1, 1, 400, 3, 400});
  router.AddConnector({2, 2, 400, 3, 400});
  router.AddConnector({3, 4, 400, 5, 400});

  auto make_route = [](Status st, std::vector<Point> pts) {
    Route r;
    r.status = st;
    r.points = std::move(pts);
    return r;
  };
  router.RestoreRoute(
      1, make_route(Status::kValid,
                    {{100.0, 100.0}, {100.0, 160.0}, {300.0, 160.0}, {300.0, 100.0}}));
  router.RestoreRoute(
      2, make_route(Status::kValid,
                    {{200.0, 100.0}, {200.0, 160.0}, {300.0, 160.0}, {300.0, 100.0}}));
  router.RestoreRoute(
      3, make_route(Status::kValid,
                    {{40.0, 120.0}, {40.0, 160.0}, {360.0, 160.0}, {360.0, 120.0}}));

  router.SetEquipotentialNetIds({{1, 0x8000000000000001ULL},
                                 {2, 0x8000000000000001ULL}});

  // Full-graph nudge: conn 1 and conn 2 belong to the same physical net so
  // they MUST remain collinear on a single shared bus while separating from 3.
  (void)ChannelNudger::Nudge(&router, {1, 2, 3}, true);
  CHECK(router.route(1).points.size() >= 4 && router.route(2).points.size() >= 4);
  const double bus_y1 = router.route(1).points[1].y;
  const double bus_y2 = router.route(2).points[1].y;
  const double sep_y3 = router.route(3).points[1].y;
  CHECK(std::abs(bus_y1 - bus_y2) <= 1e-6);
  CHECK(std::abs(sep_y3 - bus_y1) >= cfg.nudge_distance - 1.0);

  // Incremental drag of source 1: restore conn 1 to its collinear sibling conn 2
  // and verify incremental nudge keeps conn 1 & conn 2 unified on bus_y2.
  router.RestoreRoute(
      1, make_route(Status::kValid,
                    {{100.0, 100.0}, {100.0, bus_y2}, {300.0, bus_y2}, {300.0, 100.0}}));
  (void)ChannelNudger::Nudge(&router, {1}, false);
  CHECK(std::abs(router.route(1).points[1].y - bus_y2) <= 1e-6);

  // Async path regression: idle SetEquipotentialNetIds + StartAll + Move +
  // Settle must not self-deadlock and must keep conn 1 & conn 2 unified.
  {
    LocalOrthogonalRouter async_init(cfg);
    async_init.AddBlock({1, {80.0, 60.0, 120.0, 100.0}, {{400, 0.5, 1.0, kDown}}});
    async_init.AddBlock({2, {180.0, 60.0, 220.0, 100.0}, {{400, 0.5, 1.0, kDown}}});
    async_init.AddBlock({3, {280.0, 60.0, 320.0, 100.0}, {{400, 0.5, 1.0, kDown}}});
    async_init.AddBlock({4, {20.0, 60.0, 60.0, 100.0}, {{400, 0.5, 1.0, kDown}}});
    async_init.AddBlock({5, {340.0, 60.0, 380.0, 100.0}, {{400, 0.5, 1.0, kDown}}});
    async_init.AddConnector({1, 1, 400, 3, 400});
    async_init.AddConnector({2, 2, 400, 3, 400});
    async_init.AddConnector({3, 4, 400, 5, 400});
    async_init.RestoreRoute(
        1, make_route(Status::kValid,
                      {{100.0, 100.0}, {100.0, 116.0}, {300.0, 116.0}, {300.0, 100.0}}));
    async_init.RestoreRoute(
        2, make_route(Status::kValid,
                      {{200.0, 100.0}, {200.0, 116.0}, {300.0, 116.0}, {300.0, 100.0}}));
    async_init.RestoreRoute(
        3, make_route(Status::kValid,
                      {{40.0, 100.0}, {40.0, 116.0}, {360.0, 116.0}, {360.0, 100.0}}));

    AsyncLocalRouter async_router(std::move(async_init));
    async_router.SetEquipotentialNetIds({{1, 0x8000000000000001ULL},
                                         {2, 0x8000000000000001ULL}});
    async_router.StartAll();
    async_router.Settle();
    auto drain = [&]() {
      const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (async_router.NeedsPoll() &&
             std::chrono::steady_clock::now() < deadline) {
        async_router.Poll(32);
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
      }
      CHECK(!async_router.NeedsPoll());
    };
    drain();
    CHECK(async_router.view().equipotential_net_ids().size() == 2);
    CHECK(std::abs(async_router.view().route(1).points[1].y -
                   async_router.view().route(2).points[1].y) <= 1e-6);

    async_router.Move({{1, {82.0, 60.0, 122.0, 100.0}}});
    async_router.Settle();
    drain();
    CHECK(async_router.view().route(1).status == Status::kValid);
    CHECK(async_router.view().route(1).points.size() >= 4);
    CHECK(std::abs(async_router.view().route(1).points[1].y -
                   async_router.view().route(2).points[1].y) <= 1e-6);
  }
}

void TestElectricalBoostNoGndSymmetricShuntsAndLabelClearance() {
  std::unordered_map<Id, Block> blocks;
  auto make_series = [](Id id, double x, double y) -> Block {
    return {id,
            {x, y, x + 64.0, y + 42.0},
            {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  };
  auto make_shunt = [](Id id, double x, double y) -> Block {
    return {id,
            {x, y, x + 48.0, y + 56.0},
            {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  };

  blocks[1] = {1,
               {430.0, 310.0, 490.0, 356.0},
               {{100, 0.0, 0.5, kLeft},
                {200, 1.0, 0.5, kRight},
                {400, 0.5, 1.0, kDown}}};
  blocks[2] = make_series(2, 140.0, 220.0);
  blocks[3] = make_series(3, 560.0, 120.0);
  blocks[4] = make_series(4, 240.0, 60.0);
  blocks[5] = {5,
               {590.0, 340.0, 642.0, 396.0},
               {{100, 0.0, 0.5, kLeft},
                {300, 0.5, 0.0, kUp},
                {400, 0.5, 1.0, kDown}}};
  blocks[6] = {6,
               {80.0, 410.0, 128.0, 466.0},
               {{200, 1.0, 0.5, kRight},
                {300, 0.5, 0.0, kUp},
                {400, 0.5, 1.0, kDown}}};
  blocks[7] = {7,
               {330.0, 170.0, 386.0, 226.0},
               {{100, 0.0, 0.5, kLeft},
                {300, 0.5, 0.0, kUp},
                {400, 0.5, 1.0, kDown}}};
  blocks[8] = {8,
               {640.0, 440.0, 688.0, 496.0},
               {{200, 1.0, 0.5, kRight},
                {300, 0.5, 0.0, kUp},
                {400, 0.5, 1.0, kDown}}};
  blocks[9] = make_shunt(9, 490.0, 360.0);
  blocks[10] = make_shunt(10, 210.0, 220.0);

  std::unordered_map<Id, BlockLayoutHint> hints;
  for (Id id = 1; id <= 10; ++id) {
    hints[id].is_physical = true;
    hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
  }
  for (Id sh = 5; sh <= 10; ++sh) {
    hints[sh].label_bottom_pad = 18.0;
  }
  hints[5].electrical_role = ElectricalRole::kSource;
  hints[6].electrical_role = ElectricalRole::kSensor;
  hints[8].electrical_role = ElectricalRole::kSensor;
  hints[10].electrical_role = ElectricalRole::kLoad;

  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 5, 300, 1, 100};
  conns[2] = {2, 6, 300, 1, 100};
  conns[3] = {3, 1, 200, 2, 100};
  conns[4] = {4, 2, 200, 3, 100};
  conns[5] = {5, 3, 200, 4, 100};
  conns[6] = {6, 3, 200, 7, 300};
  conns[7] = {7, 4, 200, 8, 300};
  conns[8] = {8, 4, 200, 9, 300};
  conns[9] = {9, 4, 200, 10, 300};
  // 6 shunts chained directly on bottom pin 400 (no explicit GND block).
  conns[10] = {10, 5, 400, 6, 400};
  conns[11] = {11, 6, 400, 7, 400};
  conns[12] = {12, 7, 400, 8, 400};
  conns[13] = {13, 8, 400, 9, 400};
  conns[14] = {14, 9, 400, 10, 400};

  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  for (Id id = 1; id <= 14; ++id) {
    edge_hints[id] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  }

  LayoutConfig cfg;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.primary_route_method == RouteMethod::kElectrical);
  VerifyNoBlockOverlap(res.block_rects);
  VerifyDisjointRoutesAndFallback(res, conns);

  const auto fr = BuildFinalRectMap(blocks, res);
  std::unordered_map<Id, std::vector<Point>> layered_pts;
  for (const auto& kv : res.layered_routes) {
    layered_pts[kv.first] = kv.second;
  }

  double bus_y = 0.0;
  bool has_bus = false;
  for (Id cid = 10; cid <= 14; ++cid) {
    const auto& pts = layered_pts.at(cid);
    CHECK(pts.size() >= 3);
    for (std::size_t i = 1; i < pts.size(); ++i) {
      if (std::abs(pts[i - 1].y - pts[i].y) <= 1e-6 &&
          std::abs(pts[i - 1].x - pts[i].x) > 1.0) {
        if (!has_bus) {
          bus_y = pts[i].y;
          has_bus = true;
        } else {
          CHECK(std::abs(pts[i].y - bus_y) <= 1e-6);
        }
      }
    }
  }
  CHECK(has_bus);

  const double spine_axis_y =
      fr.at(1).t + 0.5 * (fr.at(1).b - fr.at(1).t);
  double min_shunt_top = std::numeric_limits<double>::max();
  double max_shunt_bottom = std::numeric_limits<double>::lowest();
  for (Id sh = 5; sh <= 10; ++sh) {
    min_shunt_top = std::min(min_shunt_top, fr.at(sh).t);
    max_shunt_bottom = std::max(max_shunt_bottom, fr.at(sh).b);
  }
  const double top_drop = min_shunt_top - spine_axis_y;
  const double bottom_drop = bus_y - max_shunt_bottom;
  CHECK(std::abs(bottom_drop - top_drop) <= cfg.grid_snap + 1e-3);
  CHECK(bus_y >= max_shunt_bottom + 18.0 + cfg.obstacle_buffer - 1e-6);

  // Verify 4 interior bottom-bus T-junction dots (6, 7, 8, 9) and clean
  // L-corners at outer terminals (5, 10).
  LocalOrthogonalRouter router;
  for (const auto& kv : blocks) router.AddBlock(kv.second);
  for (const auto& kv : conns) router.AddConnector(kv.second);
  router.MoveBlocksBatch(res.block_rects);
  (void)router.ApplyLayeredRoutesBatch(res.layered_routes,
                                       res.primary_route_method);
  std::vector<Id> all_cids;
  std::unordered_map<Id, std::uint64_t> phys_nets;
  for (Id cid = 1; cid <= 14; ++cid) {
    all_cids.push_back(cid);
    if (cid <= 2) phys_nets[cid] = 0x8000000000000001ULL;
    else if (cid <= 5) phys_nets[cid] = 0x8000000000000000ULL + cid;
    else if (cid == 6) phys_nets[cid] = 0x8000000000000005ULL;
    else if (cid <= 9) phys_nets[cid] = 0x8000000000000007ULL;
    else phys_nets[cid] = 0x800000000000000AULL;
  }
  const auto joints = router.ComputeSolderJoints(all_cids, &phys_nets);
  int bot_dots = 0;
  for (const Point& j : joints) {
    if (std::abs(j.y - bus_y) <= 1e-2) {
      ++bot_dots;
    }
  }
  CHECK(bot_dots == 4);
}

void TestLayeredLayoutFeedbackChainStraightAlignment() {
  // 1) Pure feedback chain of mixed-height blocks (36, 50, 42) beneath a
  // forward branch: horizontal feedback pin Y axes must unify onto one line
  // and produce 2-point horizontal straight routes with zero overlaps.
  {
    std::unordered_map<Id, Block> blocks;
    auto make_io = [](Id id, double x, double y, double w, double h) -> Block {
      return {id,
              {x, y, x + w, y + h},
              {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
    };
    blocks[1] = make_io(1, 0.0, 0.0, 56.0, 44.0);
    blocks[2] = make_io(2, 120.0, 0.0, 72.0, 68.0);
    blocks[3] = make_io(3, 240.0, 0.0, 56.0, 44.0);
    blocks[4] = make_io(4, 240.0, 200.0, 56.0, 36.0);
    blocks[5] = make_io(5, 120.0, 200.0, 60.0, 50.0);
    blocks[6] = make_io(6, 0.0, 200.0, 56.0, 42.0);

    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 1, 200, 2, 100};
    conns[2] = {2, 2, 200, 3, 100};
    conns[3] = {3, 3, 200, 4, 100};
    conns[4] = {4, 4, 200, 5, 100};
    conns[5] = {5, 5, 200, 6, 100};
    conns[6] = {6, 6, 200, 1, 100};

    LayoutConfig cfg;
    const LayoutResult res =
        ComputeLayeredLayout(blocks, conns, {}, cfg, {});
    CHECK(res.block_rects.size() == blocks.size());
    const auto final_rects = BuildFinalRectMap(blocks, res);
    std::vector<std::pair<Id, Rect>> padded;
    for (const auto& kv : final_rects) {
      padded.emplace_back(
          kv.first,
          Rect{kv.second.l - cfg.obstacle_buffer, kv.second.t - cfg.obstacle_buffer,
               kv.second.r + cfg.obstacle_buffer,
               kv.second.b + cfg.obstacle_buffer});
    }
    VerifyNoBlockOverlap(padded);

    const double cy4 = 0.5 * (final_rects.at(4).t + final_rects.at(4).b);
    const double cy5 = 0.5 * (final_rects.at(5).t + final_rects.at(5).b);
    const double cy6 = 0.5 * (final_rects.at(6).t + final_rects.at(6).b);
    CHECK(std::abs(cy4 - cy5) <= 1e-3);
    CHECK(std::abs(cy5 - cy6) <= 1e-3);

    std::unordered_map<Id, std::vector<Point>> routes_by_id;
    for (const auto& rkv : res.layered_routes) {
      routes_by_id[rkv.first] = rkv.second;
    }
    for (Id cid : {Id{4}, Id{5}}) {
      const auto rit = routes_by_id.find(cid);
      CHECK(rit != routes_by_id.end());
      CHECK(rit->second.size() == 2);
      CHECK(std::abs(rit->second.front().y - rit->second.back().y) <= 1e-3);
    }
  }

  // 2) Mismatched-height open-loop excitations on realistic Boost stage
  // (Step h=42 -> V_in_src h=52, Pulse h=42 -> IGBT h=52) must align exact pin Y
  // and emit 2-pt horizontal straight lines.
  {
    std::unordered_map<Id, Block> blocks;
    auto make_series = [](Id id, double x, double y) -> Block {
      return {id,
              {x, y, x + 64.0, y + 42.0},
              {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
    };
    auto make_shunt = [](Id id, double x, double y, double h) -> Block {
      return {id,
              {x, y, x + 48.0, y + h},
              {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
    };
    blocks[1] = {1,
                 {430.0, 310.0, 490.0, 356.0},
                 {{100, 0.0, 0.5, kLeft},
                  {200, 1.0, 0.5, kRight},
                  {400, 0.5, 1.0, kDown}}};
    blocks[2] = make_series(2, 140.0, 220.0);
    blocks[3] = make_series(3, 560.0, 120.0);
    blocks[4] = make_series(4, 240.0, 60.0);
    blocks[5] = {5,
                 {590.0, 340.0, 642.0, 392.0},
                 {{100, 0.0, 0.5, kLeft},
                  {300, 0.5, 0.0, kUp},
                  {400, 0.5, 1.0, kDown}}};
    blocks[6] = {6,
                 {80.0, 410.0, 128.0, 462.0},
                 {{200, 1.0, 0.5, kRight},
                  {300, 0.5, 0.0, kUp},
                  {400, 0.5, 1.0, kDown}}};
    blocks[7] = {7,
                 {330.0, 170.0, 386.0, 222.0},
                 {{100, 0.0, 0.5, kLeft},
                  {300, 0.5, 0.0, kUp},
                  {400, 0.5, 1.0, kDown}}};
    blocks[8] = {8,
                 {640.0, 440.0, 688.0, 492.0},
                 {{200, 1.0, 0.5, kRight},
                  {300, 0.5, 0.0, kUp},
                  {400, 0.5, 1.0, kDown}}};
    blocks[9] = make_shunt(9, 490.0, 360.0, 56.0);
    blocks[10] = make_shunt(10, 210.0, 220.0, 56.0);
    blocks[11] = {11, {20.0, 40.0, 72.0, 82.0}, {{200, 1.0, 0.5, kRight}}};
    blocks[12] = {12, {20.0, 520.0, 72.0, 562.0}, {{200, 1.0, 0.5, kRight}}};

    std::unordered_map<Id, BlockLayoutHint> hints;
    for (Id id = 1; id <= 10; ++id) {
      hints[id].is_physical = true;
      hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
    }
    for (Id sh = 5; sh <= 10; ++sh) {
      hints[sh].label_bottom_pad = 18.0;
    }
    hints[5].electrical_role = ElectricalRole::kSource;
    hints[6].electrical_role = ElectricalRole::kSensor;
    hints[8].electrical_role = ElectricalRole::kSensor;
    hints[10].electrical_role = ElectricalRole::kLoad;

    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 5, 300, 1, 100};
    conns[2] = {2, 6, 300, 1, 100};
    conns[3] = {3, 1, 200, 2, 100};
    conns[4] = {4, 2, 200, 3, 100};
    conns[5] = {5, 3, 200, 4, 100};
    conns[6] = {6, 3, 200, 7, 300};
    conns[7] = {7, 4, 200, 8, 300};
    conns[8] = {8, 4, 200, 9, 300};
    conns[9] = {9, 4, 200, 10, 300};
    conns[10] = {10, 5, 400, 6, 400};
    conns[11] = {11, 6, 400, 7, 400};
    conns[12] = {12, 7, 400, 8, 400};
    conns[13] = {13, 8, 400, 9, 400};
    conns[14] = {14, 9, 400, 10, 400};
    conns[20] = {20, 11, 200, 5, 100};  // Step -> V_in_src left pin
    conns[21] = {21, 12, 200, 7, 100};  // Pulse -> IGBT left pin

    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    for (Id id = 1; id <= 14; ++id) {
      edge_hints[id] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    }
    edge_hints[20] = {0.0, 0.0, false, LayoutPhysicalDomain::kNone, -1};
    edge_hints[21] = {0.0, 0.0, false, LayoutPhysicalDomain::kNone, -1};

    LayoutConfig cfg;
    const LayoutResult res =
        ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
    std::unordered_map<Id, std::vector<Point>> routes_by_id;
    for (const auto& rkv : res.layered_routes) {
      routes_by_id[rkv.first] = rkv.second;
    }
    for (Id cid : {Id{20}, Id{21}}) {
      const auto rit = routes_by_id.find(cid);
      CHECK(rit != routes_by_id.end());
      CHECK(rit->second.size() == 2);
      CHECK(std::abs(rit->second.front().y - rit->second.back().y) <= 1e-3);
    }
  }
}

void TestBusbarSldIeee9BusWithFault() {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;

  auto add_bus = [&](Id id, double cx, double cy, int n_pins, double kv) {
    std::vector<Pin> pins;
    for (int i = 0; i < n_pins; ++i) {
      const double frac =
          (n_pins == 1) ? 0.5 : (0.15 + 0.70 * i / (n_pins - 1));
      const bool top_side = (i % 2 == 0);
      pins.push_back({static_cast<Id>(1000 + i), frac, top_side ? 0.0 : 1.0,
                      top_side ? kUp : kDown});
    }
    blocks[id] = {id, {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0}, std::move(pins)};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.is_busbar = true;
    h.allow_busbar_resize = true;
    h.allow_busbar_pin_slide = true;
    h.min_busbar_span = 56.0;
    h.busbar_pin_spacing = 24.0;
    h.voltage_level_kv = kv;
    h.allowed_orientations_mask = 0x03;
    hints[id] = h;
  };
  auto add_dev = [&](Id id, double cx, double cy, double w, double h_px,
                     std::vector<Pin> pins, ElectricalRole role) {
    blocks[id] = {id,
                  {cx - 0.5 * w, cy - 0.5 * h_px, cx + 0.5 * w, cy + 0.5 * h_px},
                  std::move(pins)};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = role;
    h.orientation_locked = (role == ElectricalRole::kGroundRef);
    h.allowed_orientations_mask = h.orientation_locked ? 0x01 : 0x0F;
    hints[id] = h;
  };
  auto add_wire = [&](Id cid, Id src, Id sp, Id dst, Id dp, int phase = -1) {
    conns[cid] = {cid, src, sp, dst, dp};
    EdgeLayoutHint eh;
    eh.is_physical = true;
    eh.physical_domain = LayoutPhysicalDomain::kElectrical;
    eh.phase_index = phase;
    edge_hints[cid] = eh;
  };

  // Buses 1..9 in scrambled positions.
  add_bus(1, 480.0, 440.0, 2, 16.5);
  add_bus(2, 90.0, 110.0, 2, 18.0);
  add_bus(3, 690.0, 150.0, 2, 13.8);
  add_bus(4, 370.0, 290.0, 6, 230.0);
  add_bus(5, 150.0, 340.0, 3, 230.0);
  add_bus(6, 600.0, 390.0, 3, 230.0);
  add_bus(7, 220.0, 200.0, 3, 230.0);
  add_bus(8, 440.0, 90.0, 3, 230.0);
  add_bus(9, 560.0, 210.0, 3, 230.0);

  // Generators SM_1..3, Transformers T1..3, Loads 1..3, Lines 4_5..8_9, Fault_A/B/C + R + GND.
  add_dev(10, 610.0, 500.0, 40.0, 40.0, {{200, 1.0, 0.5, kRight}},
          ElectricalRole::kSource);
  add_dev(11, 50.0, 260.0, 40.0, 40.0, {{200, 1.0, 0.5, kRight}},
          ElectricalRole::kSource);
  add_dev(12, 760.0, 290.0, 40.0, 40.0, {{200, 1.0, 0.5, kRight}},
          ElectricalRole::kSource);
  add_dev(13, 420.0, 360.0, 44.0, 44.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kIsolationBarrier);
  add_dev(14, 150.0, 170.0, 44.0, 44.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kIsolationBarrier);
  add_dev(15, 620.0, 120.0, 44.0, 44.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kIsolationBarrier);
  add_dev(16, 70.0, 440.0, 32.0, 36.0, {{300, 0.5, 0.0, kUp}},
          ElectricalRole::kLoad);
  add_dev(17, 710.0, 450.0, 32.0, 36.0, {{300, 0.5, 0.0, kUp}},
          ElectricalRole::kLoad);
  add_dev(18, 380.0, 160.0, 32.0, 36.0, {{300, 0.5, 0.0, kUp}},
          ElectricalRole::kLoad);
  add_dev(19, 260.0, 390.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);
  add_dev(20, 510.0, 330.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);
  add_dev(21, 120.0, 250.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);
  add_dev(22, 650.0, 280.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);
  add_dev(23, 310.0, 110.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);
  add_dev(24, 500.0, 140.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);
  add_dev(25, 240.0, 470.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kBreakerSwitch);
  add_dev(26, 310.0, 500.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kBreakerSwitch);
  add_dev(27, 380.0, 470.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kBreakerSwitch);
  add_dev(28, 290.0, 560.0, 48.0, 56.0,
          {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}},
          ElectricalRole::kLoad);
  add_dev(29, 400.0, 580.0, 44.0, 36.0, {{300, 0.5, 0.0, kUp}},
          ElectricalRole::kGroundRef);

  add_wire(1, 10, 200, 1, 1000);
  add_wire(2, 1, 1001, 13, 100);
  add_wire(3, 13, 200, 4, 1000);
  add_wire(4, 11, 200, 2, 1000);
  add_wire(5, 2, 1001, 14, 100);
  add_wire(6, 14, 200, 7, 1000);
  add_wire(7, 12, 200, 3, 1000);
  add_wire(8, 3, 1001, 15, 100);
  add_wire(9, 15, 200, 9, 1000);
  add_wire(10, 4, 1001, 19, 100);
  add_wire(11, 19, 200, 5, 1000);
  add_wire(12, 4, 1002, 20, 100);
  add_wire(13, 20, 200, 6, 1000);
  add_wire(14, 5, 1001, 16, 300);
  add_wire(15, 6, 1001, 17, 300);
  add_wire(16, 5, 1002, 21, 100);
  add_wire(17, 21, 200, 7, 1001);
  add_wire(18, 6, 1002, 22, 100);
  add_wire(19, 22, 200, 9, 1001);
  add_wire(20, 7, 1002, 23, 100);
  add_wire(21, 23, 200, 8, 1000);
  add_wire(22, 8, 1001, 18, 300);
  add_wire(23, 8, 1002, 24, 100);
  add_wire(24, 24, 200, 9, 1002);
  add_wire(25, 4, 1003, 25, 100, 0);
  add_wire(26, 4, 1004, 26, 100, 1);
  add_wire(27, 4, 1005, 27, 100, 2);
  add_wire(28, 25, 200, 28, 300, 0);
  add_wire(29, 26, 200, 28, 300, 1);
  add_wire(30, 27, 200, 28, 300, 2);
  add_wire(31, 28, 400, 29, 300);

  LayoutConfig cfg;
  cfg.enable_busbar_sld_layout = true;
  cfg.auto_rotate_physical_components = true;
  const LayoutResult res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, edge_hints);

  std::cout << "  [IEEE 9-Bus Track C] elapsed_ms=" << res.elapsed_ms
            << " placed=" << res.block_rects.size()
            << " routes=" << res.layered_routes.size()
            << " fallback=" << res.fallback_route_conns.size() << "\n";

  CHECK(res.elapsed_ms < 5.0);
  CHECK(res.block_rects.size() == 29);
  CHECK(res.fallback_route_conns.empty());
  CHECK(res.layered_routes.size() == 31);

  std::unordered_map<Id, Rect> rect_by_id;
  for (const auto& kv : res.block_rects) {
    rect_by_id[kv.first] = kv.second;
  }
  // 1) Zero node overlaps.
  for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
    const Rect& a = res.block_rects[i].second;
    for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
      const Rect& b = res.block_rects[j].second;
      const bool sep =
          (a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
          (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0);
      CHECK(sep);
    }
  }

  // 2) Busbar orientations: top trunk buses (7, 8, 9, plus wing 2, 3) vertical;
  // lower ring buses (4, 5, 6, plus 1) horizontal.
  auto dims = [&](Id id) {
    const Rect& r = rect_by_id.at(id);
    return std::make_pair(r.r - r.l, r.b - r.t);
  };
  for (Id bid : {Id{2}, Id{3}, Id{7}, Id{8}, Id{9}}) {
    const auto wh = dims(bid);
    CHECK(wh.second > wh.first + 10.0);
  }
  for (Id bid : {Id{1}, Id{4}, Id{5}, Id{6}}) {
    const auto wh = dims(bid);
    CHECK(wh.first > wh.second + 10.0);
  }

  // 3) Top trunk alignment (Bus7 & Bus9 symmetric, and Bus7/Bus8/Bus9 all
  // straddle the horizontal top-trunk Y axis with straight trunk wires).
  auto center_y = [&](Id id) {
    const Rect& r = rect_by_id.at(id);
    return 0.5 * (r.t + r.b);
  };
  CHECK(std::abs(center_y(7) - center_y(9)) < 1e-3);
  std::unordered_map<Id, std::size_t> pt_counts;
  const std::vector<Point>* trunk_ref = nullptr;
  for (const auto& rkv : res.layered_routes) {
    pt_counts[rkv.first] = rkv.second.size();
    if (rkv.first == Id{20}) {
      trunk_ref = &rkv.second;
    }
  }
  CHECK(trunk_ref != nullptr && trunk_ref->size() == 2);
  const double y_trunk = (*trunk_ref)[0].y;
  CHECK(std::abs((*trunk_ref)[1].y - y_trunk) < 1e-3);
  for (Id cid : {Id{20}, Id{21}, Id{23}, Id{24}}) {
    for (const auto& rkv : res.layered_routes) {
      if (rkv.first == cid) {
        CHECK(rkv.second.size() == 2);
        CHECK(std::abs(rkv.second[0].y - y_trunk) < 1e-3);
        CHECK(std::abs(rkv.second[1].y - y_trunk) < 1e-3);
      }
    }
  }
  for (Id bid : {Id{7}, Id{8}, Id{9}}) {
    const Rect& r = rect_by_id.at(bid);
    CHECK(r.t <= y_trunk + 1e-3 && r.b >= y_trunk - 1e-3);
  }

  // 4) Bus4 dynamically expands beyond default 120px to carry 6 branches.
  CHECK(dims(4).first > 150.0);
  CHECK(res.block_updated_pins.size() >= 9);

  // 5) Main direct feeders exit with 0 bends (2 points):
  // T1/Line4_5/Line4_6/Fault_A/B/C/Load_1/Load_2/Line7_8/Line8_9/SM_1/2/3/T2/T3.
  std::size_t straight_count = 0;
  for (Id cid : {Id{1}, Id{2}, Id{3}, Id{4}, Id{5}, Id{6}, Id{7}, Id{8},
                 Id{9}, Id{10}, Id{11}, Id{12}, Id{13}, Id{14}, Id{15},
                 Id{20}, Id{21}, Id{23}, Id{24}, Id{25}, Id{26}, Id{27},
                 Id{31}}) {
    if (pt_counts[cid] == 2) {
      ++straight_count;
    }
  }
  CHECK(straight_count >= 18);
  // Key corner transitions and vertical Load_3 must have minimal bends:
  // Line5_7->Bus7 (cid 17) <= 1 bend, Line6_9->Bus9 (cid 19) <= 1 bend,
  // Bus8->Load_3 (cid 22) == 0 bends (2 points).
  CHECK(pt_counts[17] <= 3);
  CHECK(pt_counts[19] <= 3);
  CHECK(pt_counts[22] == 2);

  // Verify disabling Track C bypasses cleanly without failure.
  cfg.enable_busbar_sld_layout = false;
  const LayoutResult off_res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(off_res.block_rects.size() == 29);
}

void TestBusbarSldAcyclicTreeNetwork() {
  // Part A: Acyclic 4-busbar distribution tree (diameter Bus1-Bus2-Bus3 plus
  // radial sub-busbar Bus4 hanging off Bus2).
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;

  auto add_bus = [&](Id id, double cx, double cy, int n_pins) {
    std::vector<Pin> pins;
    for (int i = 0; i < n_pins; ++i) {
      const double frac =
          (n_pins == 1) ? 0.5 : (0.15 + 0.70 * i / (n_pins - 1));
      const bool top_side = (i % 2 == 0);
      pins.push_back({static_cast<Id>(1000 + i), frac, top_side ? 0.0 : 1.0,
                      top_side ? kUp : kDown});
    }
    blocks[id] = {id, {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0}, std::move(pins)};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.is_busbar = true;
    h.allow_busbar_resize = true;
    h.allow_busbar_pin_slide = true;
    h.allowed_orientations_mask = 0x03;
    hints[id] = h;
  };
  auto add_dev = [&](Id id, double cx, double cy, double w, double h_px,
                     std::vector<Pin> pins, ElectricalRole role) {
    blocks[id] = {id,
                  {cx - 0.5 * w, cy - 0.5 * h_px, cx + 0.5 * w, cy + 0.5 * h_px},
                  std::move(pins)};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = role;
    h.allowed_orientations_mask = 0x0F;
    hints[id] = h;
  };
  auto add_wire = [&](Id cid, Id src, Id sp, Id dst, Id dp) {
    conns[cid] = {cid, src, sp, dst, dp};
    EdgeLayoutHint eh;
    eh.is_physical = true;
    eh.physical_domain = LayoutPhysicalDomain::kElectrical;
    edge_hints[cid] = eh;
  };

  add_bus(1, 300.0, 220.0, 2);
  add_bus(2, 120.0, 90.0, 3);
  add_bus(3, 520.0, 140.0, 2);
  add_bus(4, 240.0, 420.0, 3);

  add_dev(10, 40.0, 40.0, 40.0, 40.0, {{200, 1.0, 0.5, kRight}},
          ElectricalRole::kSource);
  add_dev(11, 180.0, 340.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);
  add_dev(12, 410.0, 280.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);
  add_dev(13, 210.0, 250.0, 44.0, 44.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kIsolationBarrier);
  add_dev(14, 590.0, 210.0, 32.0, 36.0, {{300, 0.5, 0.0, kUp}},
          ElectricalRole::kLoad);
  add_dev(15, 110.0, 480.0, 32.0, 36.0, {{300, 0.5, 0.0, kUp}},
          ElectricalRole::kLoad);
  add_dev(16, 360.0, 490.0, 32.0, 36.0, {{300, 0.5, 0.0, kUp}},
          ElectricalRole::kLoad);

  add_wire(1, 10, 200, 1, 1000);
  add_wire(2, 1, 1001, 11, 100);
  add_wire(3, 11, 200, 2, 1000);
  add_wire(4, 2, 1001, 12, 100);
  add_wire(5, 12, 200, 3, 1000);
  add_wire(6, 3, 1001, 14, 300);
  add_wire(7, 2, 1002, 13, 100);
  add_wire(8, 13, 200, 4, 1000);
  add_wire(9, 4, 1001, 15, 300);
  add_wire(10, 4, 1002, 16, 300);

  LayoutConfig cfg;
  cfg.enable_busbar_sld_layout = true;
  cfg.auto_rotate_physical_components = true;
  const LayoutResult res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.elapsed_ms < 5.0);
  CHECK(res.block_rects.size() == blocks.size());
  CHECK(res.fallback_route_conns.empty());
  CHECK(res.layered_routes.size() == conns.size());

  std::unordered_map<Id, Rect> rect_by_id;
  for (const auto& kv : res.block_rects) {
    rect_by_id[kv.first] = kv.second;
  }
  for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
    const Rect& a = res.block_rects[i].second;
    for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
      const Rect& b = res.block_rects[j].second;
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
            (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0));
    }
  }
  auto cy = [&](Id id) {
    const Rect& r = rect_by_id.at(id);
    return 0.5 * (r.t + r.b);
  };
  auto cx = [&](Id id) {
    const Rect& r = rect_by_id.at(id);
    return 0.5 * (r.l + r.r);
  };
  CHECK(std::abs(cy(1) - cy(2)) < 1e-3);
  CHECK(std::abs(cy(2) - cy(3)) < 1e-3);
  CHECK(cy(4) > cy(2) + 40.0);
  CHECK(cy(15) > cy(4) + 20.0);
  CHECK(cy(16) > cy(4) + 20.0);

  // Part B: Single locked vertical busbar must orient radial source/load along
  // perpendicular horizontal normal {±1, 0} rather than {0, 1}.
  std::unordered_map<Id, Block> s_blocks;
  std::unordered_map<Id, Conn> s_conns;
  std::unordered_map<Id, BlockLayoutHint> s_hints;
  std::unordered_map<Id, EdgeLayoutHint> s_eh;
  s_blocks[1] = {1, {197.0, 140.0, 203.0, 260.0},
                 {{1000, 0.0, 0.3, kLeft}, {1001, 1.0, 0.7, kRight}}};
  BlockLayoutHint sh1;
  sh1.is_physical = true;
  sh1.physical_domain = LayoutPhysicalDomain::kElectrical;
  sh1.electrical_role = ElectricalRole::kBusbar;
  sh1.is_busbar = true;
  sh1.orientation_locked = true;
  sh1.allowed_orientations_mask = 0x01;
  s_hints[1] = sh1;
  s_blocks[2] = {2, {40.0, 300.0, 80.0, 340.0}, {{200, 1.0, 0.5, kRight}}};
  s_blocks[3] = {3, {40.0, 40.0, 72.0, 76.0}, {{300, 0.5, 0.0, kUp}}};
  BlockLayoutHint sh2;
  sh2.is_physical = true;
  sh2.physical_domain = LayoutPhysicalDomain::kElectrical;
  sh2.electrical_role = ElectricalRole::kSource;
  sh2.allowed_orientations_mask = 0x0F;
  s_hints[2] = sh2;
  BlockLayoutHint sh3 = sh2;
  sh3.electrical_role = ElectricalRole::kLoad;
  s_hints[3] = sh3;
  s_conns[1] = {1, 2, 200, 1, 1000};
  s_conns[2] = {2, 1, 1001, 3, 300};
  s_eh[1] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  s_eh[2] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  const LayoutResult sres =
      ComputeElectricalLayout(s_blocks, s_conns, s_hints, cfg, s_eh);
  CHECK(sres.block_rects.size() == 3);
  CHECK(sres.fallback_route_conns.empty());
  std::unordered_map<Id, Rect> sr;
  for (const auto& kv : sres.block_rects) sr[kv.first] = kv.second;
  CHECK((sr.at(1).b - sr.at(1).t) > (sr.at(1).r - sr.at(1).l) + 10.0);
  CHECK(0.5 * (sr.at(2).l + sr.at(2).r) < 0.5 * (sr.at(1).l + sr.at(1).r));
  CHECK(0.5 * (sr.at(3).l + sr.at(3).r) > 0.5 * (sr.at(1).l + sr.at(1).r));
  (void)cx;
}

void TestBusbarSldFourNodeCycleAndDoubleCircuit() {
  // Part A: Symmetric 4-bus rectangle + double-circuit between Bus1-Bus2 +
  // self-loop feeder on Bus3.
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;

  auto add_bus = [&](Id id, double cx, double cy, int n_pins) {
    std::vector<Pin> pins;
    for (int i = 0; i < n_pins; ++i) {
      const double frac =
          (n_pins == 1) ? 0.5 : (0.15 + 0.70 * i / (n_pins - 1));
      const bool top_side = (i % 2 == 0);
      pins.push_back({static_cast<Id>(1000 + i), frac, top_side ? 0.0 : 1.0,
                      top_side ? kUp : kDown});
    }
    blocks[id] = {id, {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0}, std::move(pins)};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.is_busbar = true;
    h.allow_busbar_resize = true;
    h.allow_busbar_pin_slide = true;
    h.allowed_orientations_mask = 0x03;
    hints[id] = h;
  };
  auto add_line = [&](Id id, double cx, double cy) {
    blocks[id] = {id,
                  {cx - 28.0, cy - 7.0, cx + 28.0, cy + 7.0},
                  {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kTransmissionLine;
    h.allowed_orientations_mask = 0x0F;
    hints[id] = h;
  };
  auto add_wire = [&](Id cid, Id src, Id sp, Id dst, Id dp) {
    conns[cid] = {cid, src, sp, dst, dp};
    EdgeLayoutHint eh;
    eh.is_physical = true;
    eh.physical_domain = LayoutPhysicalDomain::kElectrical;
    edge_hints[cid] = eh;
  };

  add_bus(1, 100.0, 80.0, 3);
  add_bus(2, 400.0, 90.0, 3);
  add_bus(3, 380.0, 310.0, 4);
  add_bus(4, 120.0, 300.0, 2);

  add_line(11, 200.0, 120.0);  // double circuit A: Bus1-Bus2
  add_line(12, 230.0, 160.0);  // double circuit B: Bus1-Bus2
  add_line(13, 390.0, 200.0);  // Bus2-Bus3
  add_line(14, 250.0, 290.0);  // Bus3-Bus4
  add_line(15, 90.0, 190.0);   // Bus4-Bus1
  add_line(16, 480.0, 340.0);  // Self-loop member 1 on Bus3
  add_line(17, 480.0, 390.0);  // Self-loop member 2 on Bus3

  add_wire(1, 1, 1000, 11, 100);
  add_wire(2, 11, 200, 2, 1000);
  add_wire(3, 1, 1001, 12, 100);
  add_wire(4, 12, 200, 2, 1001);
  add_wire(5, 2, 1002, 13, 100);
  add_wire(6, 13, 200, 3, 1000);
  add_wire(7, 3, 1001, 14, 100);
  add_wire(8, 14, 200, 4, 1000);
  add_wire(9, 4, 1001, 15, 100);
  add_wire(10, 15, 200, 1, 1002);
  add_wire(11, 3, 1002, 16, 100);
  add_wire(12, 16, 200, 17, 100);
  add_wire(13, 17, 200, 3, 1003);

  LayoutConfig cfg;
  cfg.enable_busbar_sld_layout = true;
  cfg.auto_rotate_physical_components = true;
  const LayoutResult res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.block_rects.size() == blocks.size());
  CHECK(res.layered_routes.size() == conns.size());
  std::unordered_map<Id, Rect> rmap;
  for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
  for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
    const Rect& a = res.block_rects[i].second;
    for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
      const Rect& b = res.block_rects[j].second;
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
            (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0));
    }
  }
  // Double-circuit lines 11 and 12 must occupy distinct parallel lanes.
  const Rect& d1 = rmap.at(11);
  const Rect& d2 = rmap.at(12);
  const double dist_dc = std::hypot(
      0.5 * (d1.l + d1.r) - 0.5 * (d2.l + d2.r),
      0.5 * (d1.t + d1.b) - 0.5 * (d2.t + d2.b));
  CHECK(dist_dc >= 20.0);

  // Part B: Core BCC containing a degree-3 non-busbar hub + radial load off hub.
  std::unordered_map<Id, Block> h_blocks;
  std::unordered_map<Id, Conn> h_conns;
  std::unordered_map<Id, BlockLayoutHint> h_hints;
  std::unordered_map<Id, EdgeLayoutHint> h_eh;
  auto h_bus = [&](Id id, double cx, double cy) {
    h_blocks[id] = {id, {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0},
                    {{1000, 0.25, 0.0, kUp}, {1001, 0.75, 1.0, kDown}}};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.is_busbar = true;
    h.allow_busbar_resize = true;
    h.allow_busbar_pin_slide = true;
    h.allowed_orientations_mask = 0x03;
    h_hints[id] = h;
  };
  h_bus(1, 200.0, 200.0);
  h_bus(2, 420.0, 220.0);
  h_bus(3, 310.0, 380.0);
  // Degree-3 non-busbar hub node (id=10, fixed 40x40).
  h_blocks[10] = {10, {290.0, 140.0, 330.0, 180.0},
                  {{100, 0.0, 0.5, kLeft},
                   {200, 1.0, 0.5, kRight},
                   {300, 0.5, 0.0, kUp}}};
  BlockLayoutHint hub_h;
  hub_h.is_physical = true;
  hub_h.physical_domain = LayoutPhysicalDomain::kElectrical;
  hub_h.allowed_orientations_mask = 0x0F;
  h_hints[10] = hub_h;
  h_blocks[11] = {11, {620.0, 520.0, 652.0, 556.0}, {{300, 0.5, 0.0, kUp}}};
  BlockLayoutHint load_h = hub_h;
  load_h.electrical_role = ElectricalRole::kLoad;
  h_hints[11] = load_h;

  auto h_wire = [&](Id cid, Id s, Id sp, Id d, Id dp) {
    h_conns[cid] = {cid, s, sp, d, dp};
    h_eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  };
  h_wire(1, 1, 1000, 10, 100);
  h_wire(2, 10, 200, 2, 1000);
  h_wire(3, 2, 1001, 3, 1000);
  h_wire(4, 3, 1001, 1, 1001);
  h_wire(5, 10, 300, 11, 300);

  const LayoutResult hres =
      ComputeElectricalLayout(h_blocks, h_conns, h_hints, cfg, h_eh);
  CHECK(hres.block_rects.size() == 5);
  CHECK(hres.fallback_route_conns.empty());
  std::unordered_map<Id, Rect> hr;
  for (const auto& kv : hres.block_rects) hr[kv.first] = kv.second;
  for (std::size_t i = 0; i < hres.block_rects.size(); ++i) {
    const Rect& a = hres.block_rects[i].second;
    for (std::size_t j = i + 1; j < hres.block_rects.size(); ++j) {
      const Rect& b = hres.block_rects[j].second;
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
            (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0));
    }
  }
  const Rect& hub_r = hr.at(10);
  CHECK(std::abs((hub_r.r - hub_r.l) - 40.0) < 1e-3);
  CHECK(std::abs((hub_r.b - hub_r.t) - 40.0) < 1e-3);
  const Rect& l11_r = hr.at(11);
  CHECK(std::hypot(0.5 * (l11_r.l + l11_r.r) - 0.5 * (hub_r.l + hub_r.r),
                   0.5 * (l11_r.t + l11_r.b) - 0.5 * (hub_r.t + hub_r.b)) <
        220.0);
}

void TestBusbarSldExceedsMaxBusesFallback() {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;

  for (Id id = 1; id <= 5; ++id) {
    blocks[id] = {id,
                  {100.0 * static_cast<double>(id), 100.0,
                   100.0 * static_cast<double>(id) + 120.0, 106.0},
                  {{1000, 0.25, 0.0, kUp}, {1001, 0.75, 1.0, kDown}}};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.is_busbar = true;
    h.allowed_orientations_mask = 0x03;
    hints[id] = h;
  }
  for (Id id = 1; id <= 5; ++id) {
    const Id nxt = (id % 5) + 1;
    conns[id] = {id, id, 1001, nxt, 1000};
    edge_hints[id] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  }

  LayoutConfig cfg;
  cfg.enable_busbar_sld_layout = true;
  cfg.sld_exact_grid_max_buses = 3;
  const LayoutResult res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.block_rects.size() == 5);
  for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
    const Rect& a = res.block_rects[i].second;
    CHECK(std::isfinite(a.l) && std::isfinite(a.t) &&
          std::isfinite(a.r) && std::isfinite(a.b));
    for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
      const Rect& b = res.block_rects[j].second;
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
            (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0));
    }
  }
}

void TestBusbarSldContractsResizeSlideLock() {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;

  // 4-bus cycle where:
  // - Bus1 (1): allow_busbar_resize = false, rotated horizontal->vertical,
  //   5 attached feeders + 1 unconnected idle pin 9999 at (0.25, 0.0, kUp).
  // - Bus2 (2): allow_busbar_pin_slide = false, fixed pin normalized positions.
  // - Bus3 (3): native vertical 6x120 with qt=0 and orientation_locked=true.
  // - Bus4 (4): horizontal with allowed_orientations_mask = 0x01 (no rotate).
  blocks[1] = {1,
               {40.0, 40.0, 160.0, 46.0},
               {{1000, 0.1, 0.0, kUp},
                {1001, 0.3, 1.0, kDown},
                {1002, 0.5, 0.0, kUp},
                {1003, 0.7, 1.0, kDown},
                {1004, 0.9, 0.0, kUp},
                {9999, 0.25, 0.0, kUp}}};
  {
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.is_busbar = true;
    h.allow_busbar_resize = false;
    h.allow_busbar_pin_slide = true;
    h.allowed_orientations_mask = 0x03;
    hints[1] = h;
  }
  blocks[2] = {2,
               {240.0, 40.0, 360.0, 46.0},
               {{1000, 0.2, 0.0, kUp},
                {1001, 0.8, 1.0, kDown},
                {9998, 0.5, 0.0, kUp}}};
  {
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.is_busbar = true;
    h.allow_busbar_resize = false;
    h.allow_busbar_pin_slide = false;
    h.allowed_orientations_mask = 0x03;
    hints[2] = h;
  }
  blocks[3] = {3,
               {397.0, 180.0, 403.0, 300.0},
               {{1000, 0.0, 0.25, kLeft}, {1001, 1.0, 0.75, kRight}}};
  {
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.is_busbar = true;
    h.orientation_locked = true;
    h.allowed_orientations_mask = 0x01;
    hints[3] = h;
  }
  blocks[4] = {4,
               {100.0, 220.0, 220.0, 226.0},
               {{1000, 0.25, 0.0, kUp}, {1001, 0.75, 1.0, kDown}}};
  {
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.is_busbar = true;
    h.allowed_orientations_mask = 0x01;
    hints[4] = h;
  }
  // Extra 3 radial loads off Bus1 so Bus1 gets rotated and has 5 connected feeders.
  for (Id lid = 20; lid <= 22; ++lid) {
    blocks[lid] = {lid, {20.0 * static_cast<double>(lid), 300.0,
                         20.0 * static_cast<double>(lid) + 32.0, 336.0},
                   {{300, 0.5, 0.0, kUp}}};
    BlockLayoutHint lh;
    lh.is_physical = true;
    lh.physical_domain = LayoutPhysicalDomain::kElectrical;
    lh.electrical_role = ElectricalRole::kLoad;
    lh.allowed_orientations_mask = 0x0F;
    hints[lid] = lh;
  }
  auto cw = [&](Id cid, Id s, Id sp, Id d, Id dp) {
    conns[cid] = {cid, s, sp, d, dp};
    edge_hints[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  };
  cw(1, 1, 1000, 2, 1000);
  cw(2, 2, 1001, 3, 1000);
  cw(3, 3, 1001, 4, 1000);
  cw(4, 4, 1001, 1, 1001);
  cw(5, 1, 1002, 20, 300);
  cw(6, 1, 1003, 21, 300);
  cw(7, 1, 1004, 22, 300);

  LayoutConfig cfg;
  cfg.enable_busbar_sld_layout = true;
  cfg.auto_rotate_physical_components = true;
  const LayoutResult res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(res.block_rects.size() == blocks.size());

  std::unordered_map<Id, Rect> rmap;
  for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
  std::unordered_map<Id, std::vector<Pin>> pmap;
  for (const auto& kv : res.block_updated_pins) pmap[kv.first] = kv.second;
  std::unordered_map<Id, int> qmap;
  for (const auto& kv : res.block_quarter_turns) qmap[kv.first] = kv.second;

  // Contract 1 & 5: Bus1 fixed intrinsic length = 120px and thickness = 6px.
  const Rect& b1r = rmap.at(1);
  const double b1_long = std::max(b1r.r - b1r.l, b1r.b - b1r.t);
  const double b1_thick = std::min(b1r.r - b1r.l, b1r.b - b1r.t);
  CHECK(std::abs(b1_long - 120.0) < 1e-3);
  CHECK(std::abs(b1_thick - 6.0) < 1e-3);
  const auto& b1_pins = pmap.at(1);
  // All Bus1 pins stay inside [0, 1] and unconnected pin 9999 matches qt pose.
  const int b1_qt = qmap.count(1) ? qmap.at(1) : 0;
  std::vector<Pin> posed_b1 = blocks.at(1).pins;
  for (int t = 0; t < b1_qt; ++t) {
    posed_b1 = TransformPhysicalBlockPins(posed_b1, true, false);
  }
  const Pin* idle_p = nullptr;
  for (const Pin& p : b1_pins) {
    CHECK(p.x >= -1e-6 && p.x <= 1.0 + 1e-6);
    CHECK(p.y >= -1e-6 && p.y <= 1.0 + 1e-6);
    if (p.id == 9999) idle_p = &p;
  }
  CHECK(idle_p != nullptr);
  CHECK(std::abs(idle_p->x - posed_b1.back().x) < 1e-6);
  CHECK(std::abs(idle_p->y - posed_b1.back().y) < 1e-6);
  CHECK(idle_p->dirs == posed_b1.back().dirs);

  // Contract 2: Bus2 allow_busbar_pin_slide=false keeps posed pin coordinates verbatim.
  const int b2_qt = qmap.count(2) ? qmap.at(2) : 0;
  std::vector<Pin> posed_b2 = blocks.at(2).pins;
  for (int t = 0; t < b2_qt; ++t) {
    posed_b2 = TransformPhysicalBlockPins(posed_b2, true, false);
  }
  const auto& b2_pins = pmap.at(2);
  CHECK(b2_pins.size() == posed_b2.size());
  for (std::size_t i = 0; i < b2_pins.size(); ++i) {
    CHECK(std::abs(b2_pins[i].x - posed_b2[i].x) < 1e-6);
    CHECK(std::abs(b2_pins[i].y - posed_b2[i].y) < 1e-6);
    CHECK(b2_pins[i].dirs == posed_b2[i].dirs);
  }

  // Contract 3: Native vertical locked Bus3 stays vertical; masked Bus4 stays horizontal.
  const Rect& b3r = rmap.at(3);
  CHECK((b3r.b - b3r.t) > (b3r.r - b3r.l) + 10.0);
  const Rect& b4r = rmap.at(4);
  CHECK((b4r.r - b4r.l) > (b4r.b - b4r.t) + 10.0);
  CHECK(qmap.count(3) == 0);
  CHECK(qmap.count(4) == 0);

  // Contract 4: auto_rotate_physical_components = false forbids all rotations.
  LayoutConfig no_rot = cfg;
  no_rot.auto_rotate_physical_components = false;
  const LayoutResult nres =
      ComputeElectricalLayout(blocks, conns, hints, no_rot, edge_hints);
  CHECK(nres.block_quarter_turns.empty());
}

void TestBusbarSldHybridControlLoop() {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;

  auto add_bus = [&](Id id, double cx, double cy) {
    blocks[id] = {id,
                  {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0},
                  {{1000, 0.2, 0.0, kUp},
                   {1001, 0.8, 1.0, kDown},
                   {2001, 0.5, 0.0, kUp}}};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.is_busbar = true;
    h.allow_busbar_resize = true;
    h.allow_busbar_pin_slide = true;
    h.allowed_orientations_mask = 0x03;
    hints[id] = h;
  };
  add_bus(1, 100.0, 100.0);
  add_bus(2, 320.0, 100.0);
  add_bus(3, 210.0, 260.0);

  // Control loop blocks reading Bus1:2001 and feeding back to Bus2:2001.
  blocks[50] = {50,
                {380.0, 420.0, 440.0, 460.0},
                {{10, 0.0, 0.5, kLeft}, {20, 1.0, 0.5, kRight}}};
  blocks[51] = {51,
                {160.0, 420.0, 220.0, 460.0},
                {{10, 0.0, 0.5, kLeft}, {20, 1.0, 0.5, kRight}}};
  hints[50] = BlockLayoutHint{};
  hints[51] = BlockLayoutHint{};

  auto add_pw = [&](Id cid, Id s, Id sp, Id d, Id dp) {
    conns[cid] = {cid, s, sp, d, dp};
    edge_hints[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  };
  add_pw(1, 1, 1001, 2, 1000);
  add_pw(2, 2, 1001, 3, 1000);
  add_pw(3, 3, 1001, 1, 1000);

  conns[10] = {10, 1, 2001, 50, 10};
  conns[11] = {11, 50, 20, 51, 10};
  conns[12] = {12, 51, 20, 2, 2001};

  LayoutConfig cfg;
  cfg.enable_electrical_layout = true;
  cfg.enable_busbar_sld_layout = true;
  cfg.auto_rotate_physical_components = true;

  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints, {});
  CHECK(res.block_rects.size() == blocks.size());
  CHECK(res.layered_routes.size() + res.fallback_route_conns.size() ==
        conns.size());
  CHECK(res.route_methods.size() == res.layered_routes.size());
  for (const auto& kv : res.layered_routes) {
    if (kv.first <= 3) {
      CHECK(res.route_methods.at(kv.first) == RouteMethod::kElectrical);
    } else {
      CHECK(res.route_methods.at(kv.first) == RouteMethod::kLayered);
    }
  }

  // Zero overlaps across physical and control blocks.
  for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
    const Rect& a = res.block_rects[i].second;
    for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
      const Rect& b = res.block_rects[j].second;
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
            (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0));
    }
  }
  // Busbar cross-domain control pin 2001 must stay rotated consistently with qt.
  std::unordered_map<Id, int> qmap;
  for (const auto& kv : res.block_quarter_turns) qmap[kv.first] = kv.second;
  std::unordered_map<Id, std::vector<Pin>> pmap;
  for (const auto& kv : res.block_updated_pins) pmap[kv.first] = kv.second;
  for (Id bid : {Id{1}, Id{2}, Id{3}}) {
    const int qt = qmap.count(bid) ? qmap.at(bid) : 0;
    std::vector<Pin> expected = blocks.at(bid).pins;
    for (int t = 0; t < qt; ++t) {
      expected = TransformPhysicalBlockPins(expected, true, false);
    }
    const Pin* ctrl_p = nullptr;
    for (const Pin& p : pmap.at(bid)) {
      if (p.id == 2001) ctrl_p = &p;
    }
    CHECK(ctrl_p != nullptr);
    CHECK(std::abs(ctrl_p->x - expected.back().x) < 1e-6);
    CHECK(std::abs(ctrl_p->y - expected.back().y) < 1e-6);
    CHECK(ctrl_p->dirs == expected.back().dirs);
  }
}

void TestBusbarSldSubstation32Bay() {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;

  auto add_bus = [&](Id id, double cx, double cy) {
    blocks[id] = {id,
                  {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0},
                  {{1000, 0.2, 1.0, kDown},
                   {1001, 0.5, 1.0, kDown},
                   {1002, 0.8, 1.0, kDown}}};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.is_busbar = true;
    h.allow_busbar_resize = true;
    h.allow_busbar_pin_slide = true;
    h.voltage_level_kv = 500.0;
    h.substation_group_id = 1;
    h.allowed_orientations_mask = 0x03;
    hints[id] = h;
  };
  auto add_dev = [&](Id id, double cx, double cy, double w, double h_px,
                     std::vector<Pin> pins, ElectricalRole role) {
    blocks[id] = {id,
                  {cx - 0.5 * w, cy - 0.5 * h_px, cx + 0.5 * w, cy + 0.5 * h_px},
                  std::move(pins)};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = role;
    h.allowed_orientations_mask = 0x0F;
    hints[id] = h;
  };
  auto add_wire = [&](Id cid, Id s, Id sp, Id d, Id dp) {
    conns[cid] = {cid, s, sp, d, dp};
    edge_hints[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  };

  add_bus(1, 240.0, 90.0);
  add_bus(2, 400.0, 440.0);

  // 3 complete 3/2 bays: Bus_I -> CB*1 -> CB*2 -> CB*3 -> Bus_II, plus 2 T-taps each.
  for (int b = 0; b < 3; ++b) {
    const Id cb1 = static_cast<Id>(11 + 3 * b);
    const Id cb2 = static_cast<Id>(12 + 3 * b);
    const Id cb3 = static_cast<Id>(13 + 3 * b);
    const double ox = 90.0 + 210.0 * static_cast<double>(b);
    add_dev(cb1, ox - 15.0, 170.0, 28.0, 28.0,
            {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
            ElectricalRole::kBreakerSwitch);
    add_dev(cb2, ox + 25.0, 260.0, 28.0, 28.0,
            {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
            ElectricalRole::kBreakerSwitch);
    add_dev(cb3, ox - 5.0, 350.0, 28.0, 28.0,
            {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
            ElectricalRole::kBreakerSwitch);

    const Id line = static_cast<Id>(31 + 2 * b);
    const Id xfmr = static_cast<Id>(32 + 2 * b);
    const Id load = static_cast<Id>(41 + 2 * b);
    const Id sg = static_cast<Id>(42 + 2 * b);
    add_dev(line, ox + 80.0, 200.0, 56.0, 14.0,
            {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
            ElectricalRole::kTransmissionLine);
    add_dev(load, ox + 150.0, 190.0, 32.0, 36.0, {{300, 0.5, 0.0, kUp}},
            ElectricalRole::kLoad);
    add_dev(xfmr, ox + 80.0, 320.0, 44.0, 44.0,
            {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
            ElectricalRole::kIsolationBarrier);
    add_dev(sg, ox + 150.0, 340.0, 40.0, 40.0, {{200, 1.0, 0.5, kRight}},
            ElectricalRole::kSource);

    const Id base_cid = static_cast<Id>(1 + 8 * b);
    const Id bus_pin = static_cast<Id>(1000 + b);
    add_wire(base_cid + 0, 1, bus_pin, cb1, 100);
    add_wire(base_cid + 1, cb1, 200, cb2, 100);
    add_wire(base_cid + 2, cb2, 200, cb3, 100);
    add_wire(base_cid + 3, cb3, 200, 2, bus_pin);
    add_wire(base_cid + 4, cb1, 200, line, 100);
    add_wire(base_cid + 5, line, 200, load, 300);
    add_wire(base_cid + 6, cb2, 200, xfmr, 100);
    add_wire(base_cid + 7, xfmr, 200, sg, 200);
  }

  LayoutConfig cfg;
  cfg.enable_busbar_sld_layout = true;
  cfg.auto_rotate_physical_components = true;
  const LayoutResult res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, edge_hints);
  std::cout << "  [Substation 3/2 Bay Track C] elapsed_ms=" << res.elapsed_ms
            << " placed=" << res.block_rects.size()
            << " routes=" << res.layered_routes.size()
            << " fallback=" << res.fallback_route_conns.size() << "\n";

  CHECK(res.elapsed_ms < 15.0);
  CHECK(res.block_rects.size() == 23);
  CHECK(res.fallback_route_conns.empty());
  CHECK(res.layered_routes.size() == 24);

  std::unordered_map<Id, Rect> rmap;
  for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
  for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
    const Rect& a = res.block_rects[i].second;
    for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
      const Rect& b = res.block_rects[j].second;
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
            (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0));
    }
  }

  // Parallel equal-length horizontal main busbars.
  const Rect& rt = rmap.at(1);
  const Rect& rb = rmap.at(2);
  CHECK((rt.r - rt.l) > 200.0 && (rb.r - rb.l) > 200.0);
  CHECK(std::abs((rt.b - rt.t) - 6.0) < 1e-6);
  CHECK(std::abs((rb.b - rb.t) - 6.0) < 1e-6);
  CHECK(std::abs(rt.l - rb.l) < 1e-6);
  CHECK(std::abs(rt.r - rb.r) < 1e-6);
  CHECK(rt.b < rb.t);

  // Collinear center X inside each bay (< 1e-6) and uniform bay pitch.
  auto cx = [&](Id id) {
    const Rect& r = rmap.at(id);
    return 0.5 * (r.l + r.r);
  };
  double bay_x[3]{};
  for (int b = 0; b < 3; ++b) {
    const Id cb1 = static_cast<Id>(11 + 3 * b);
    const Id cb2 = static_cast<Id>(12 + 3 * b);
    const Id cb3 = static_cast<Id>(13 + 3 * b);
    CHECK(std::abs(cx(cb1) - cx(cb2)) < 1e-6);
    CHECK(std::abs(cx(cb2) - cx(cb3)) < 1e-6);
    bay_x[b] = cx(cb1);
  }
  CHECK(bay_x[0] < bay_x[1] && bay_x[1] < bay_x[2]);
  CHECK(std::abs((bay_x[1] - bay_x[0]) - (bay_x[2] - bay_x[1])) < 1e-6);

  // Vertical bay trunk wires (cid 1..4, 9..12, 17..20) straight 2-pt vertical;
  // T-taps <= 3 pts, end feeder links == 2 pts.
  std::unordered_map<Id, std::size_t> pt_cnt;
  for (const auto& kv : res.layered_routes) pt_cnt[kv.first] = kv.second.size();
  for (int b = 0; b < 3; ++b) {
    const Id base = static_cast<Id>(1 + 8 * b);
    CHECK(pt_cnt.at(base + 0) == 2);
    CHECK(pt_cnt.at(base + 1) == 2);
    CHECK(pt_cnt.at(base + 2) == 2);
    CHECK(pt_cnt.at(base + 3) == 2);
    CHECK(pt_cnt.at(base + 4) <= 3);
    CHECK(pt_cnt.at(base + 5) == 2);
    CHECK(pt_cnt.at(base + 6) <= 3);
    CHECK(pt_cnt.at(base + 7) == 2);
  }
}

void TestBusbarSldDoubleBusbarWithCoupler() {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;

  auto add_bus = [&](Id id, double cx, double cy, int n_pins) {
    std::vector<Pin> pins;
    for (int i = 0; i < n_pins; ++i) {
      const double frac = 0.15 + 0.70 * i / std::max(1, n_pins - 1);
      pins.push_back({static_cast<Id>(1000 + i), frac, 0.5, kDown});
    }
    blocks[id] = {id, {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0}, std::move(pins)};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.is_busbar = true;
    h.allow_busbar_resize = true;
    h.allow_busbar_pin_slide = true;
    h.voltage_level_kv = 220.0;
    h.allowed_orientations_mask = 0x03;
    hints[id] = h;
  };
  auto add_dev = [&](Id id, double cx, double cy, double w, double h_px,
                     std::vector<Pin> pins, ElectricalRole role) {
    blocks[id] = {id,
                  {cx - 0.5 * w, cy - 0.5 * h_px, cx + 0.5 * w, cy + 0.5 * h_px},
                  std::move(pins)};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = role;
    h.allowed_orientations_mask = 0x0F;
    hints[id] = h;
  };
  auto add_wire = [&](Id cid, Id s, Id sp, Id d, Id dp) {
    conns[cid] = {cid, s, sp, d, dp};
    edge_hints[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  };

  add_bus(1, 300.0, 120.0, 4);
  add_bus(2, 220.0, 380.0, 4);

  // Bay 1 (feeder 1): Bus_I -- Disc1a(11) -- CB1(12) -- Disc1b(13) -- Bus_II + Line_1
  add_dev(11, 80.0, 180.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kBreakerSwitch);
  add_dev(12, 110.0, 250.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight},
           {300, 0.5, 0.0, kUp}},
          ElectricalRole::kBreakerSwitch);
  add_dev(13, 90.0, 320.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kBreakerSwitch);
  add_dev(31, 180.0, 250.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);
  add_dev(41, 250.0, 250.0, 32.0, 36.0, {{300, 0.5, 0.0, kUp}},
          ElectricalRole::kLoad);

  // Bay 2 (bus coupler centered between feeder bays): Bus_I -- CB_coupler(21) -- Bus_II
  add_dev(21, 520.0, 240.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kBreakerSwitch);

  // Bay 3 (feeder 2): Bus_I -- Disc2a(14) -- CB2(15) -- Disc2b(16) -- Bus_II + Line_2
  add_dev(14, 340.0, 170.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kBreakerSwitch);
  add_dev(15, 360.0, 260.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight},
           {300, 0.5, 0.0, kUp}},
          ElectricalRole::kBreakerSwitch);
  add_dev(16, 330.0, 330.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kBreakerSwitch);
  add_dev(32, 430.0, 260.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);
  add_dev(42, 490.0, 260.0, 32.0, 36.0, {{300, 0.5, 0.0, kUp}},
          ElectricalRole::kLoad);

  // Direct top PT on Bus_I (51) & bottom PT on Bus_II (52).
  add_dev(51, 160.0, 50.0, 24.0, 24.0, {{300, 0.5, 0.0, kUp}},
          ElectricalRole::kSensor);
  add_dev(52, 420.0, 440.0, 24.0, 24.0, {{300, 0.5, 0.0, kUp}},
          ElectricalRole::kSensor);

  add_wire(1, 1, 1000, 11, 100);
  add_wire(2, 11, 200, 12, 100);
  add_wire(3, 12, 200, 13, 100);
  add_wire(4, 13, 200, 2, 1000);
  add_wire(5, 12, 300, 31, 100);
  add_wire(6, 31, 200, 41, 300);

  add_wire(7, 1, 1001, 21, 100);
  add_wire(8, 21, 200, 2, 1001);

  add_wire(9, 1, 1002, 14, 100);
  add_wire(10, 14, 200, 15, 100);
  add_wire(11, 15, 200, 16, 100);
  add_wire(12, 16, 200, 2, 1002);
  add_wire(13, 15, 300, 32, 100);
  add_wire(14, 32, 200, 42, 300);

  add_wire(15, 1, 1003, 51, 300);
  add_wire(16, 2, 1003, 52, 300);

  LayoutConfig cfg;
  cfg.enable_busbar_sld_layout = true;
  cfg.auto_rotate_physical_components = true;
  const LayoutResult res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, edge_hints);
  std::cout << "  [Double-Bus + Coupler Track C] elapsed_ms=" << res.elapsed_ms
            << " placed=" << res.block_rects.size()
            << " routes=" << res.layered_routes.size()
            << " fallback=" << res.fallback_route_conns.size() << "\n";
  CHECK(res.elapsed_ms < 15.0);
  CHECK(res.block_rects.size() == blocks.size());
  CHECK(res.fallback_route_conns.empty());
  CHECK(res.layered_routes.size() == conns.size());

  std::unordered_map<Id, Rect> rmap;
  for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
  for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
    const Rect& a = res.block_rects[i].second;
    for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
      const Rect& b = res.block_rects[j].second;
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
            (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0));
    }
  }
  const Rect& rt = rmap.at(1);
  const Rect& rb = rmap.at(2);
  CHECK(std::abs(rt.l - rb.l) < 1e-6);
  CHECK(std::abs(rt.r - rb.r) < 1e-6);
  auto cx = [&](Id id) {
    const Rect& r = rmap.at(id);
    return 0.5 * (r.l + r.r);
  };
  auto cy = [&](Id id) {
    const Rect& r = rmap.at(id);
    return 0.5 * (r.t + r.b);
  };
  CHECK(std::abs(cx(11) - cx(12)) < 1e-6);
  CHECK(std::abs(cx(12) - cx(13)) < 1e-6);
  CHECK(std::abs(cx(14) - cx(15)) < 1e-6);
  CHECK(std::abs(cx(15) - cx(16)) < 1e-6);
  // Bus coupler (21) strictly centered between feeder bays (11 & 14).
  CHECK(std::abs(cx(21) - 0.5 * (cx(11) + cx(14))) < 1e-6);
  // Outer PT radials placed outside top/bottom rails respectively.
  CHECK(cy(51) < cy(1));
  CHECK(cy(52) > cy(2));

  // Verify vertical bay serial wires are 0-bend straight and T-taps <= 1 bend.
  std::unordered_map<Id, std::size_t> pt_cnt;
  for (const auto& kv : res.layered_routes) pt_cnt[kv.first] = kv.second.size();
  for (Id cid : {Id{1}, Id{2}, Id{3}, Id{4}, Id{7}, Id{8}, Id{9}, Id{10},
                 Id{11}, Id{12}, Id{15}, Id{16}}) {
    CHECK(pt_cnt.at(cid) == 2);
  }
  for (Id cid : {Id{5}, Id{6}, Id{13}, Id{14}}) {
    CHECK(pt_cnt.at(cid) <= 3);
  }
}

void TestBusbarSldMode2NegativeGuards() {
  // Guard A: Two busbars linked by dual parallel tie-lines carrying breakers +
  // transmission lines (non-switch roles) must NOT mis-trigger Mode 2.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    auto add_bus = [&](Id id, double cx, double cy) {
      blocks[id] = {id,
                    {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0},
                    {{1000, 0.25, 0.0, kUp}, {1001, 0.75, 1.0, kDown}}};
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = ElectricalRole::kBusbar;
      h.is_busbar = true;
      h.allowed_orientations_mask = 0x03;
      hints[id] = h;
    };
    auto add_dev = [&](Id id, double cx, double cy, double w, double h_px,
                       ElectricalRole role) {
      blocks[id] = {id,
                    {cx - 0.5 * w, cy - 0.5 * h_px, cx + 0.5 * w, cy + 0.5 * h_px},
                    {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = role;
      h.allowed_orientations_mask = 0x0F;
      hints[id] = h;
    };
    auto add_w = [&](Id cid, Id s, Id sp, Id d, Id dp) {
      conns[cid] = {cid, s, sp, d, dp};
      eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    add_bus(1, 100.0, 120.0);
    add_bus(2, 340.0, 140.0);
    add_dev(11, 180.0, 80.0, 28.0, 28.0, ElectricalRole::kBreakerSwitch);
    add_dev(12, 260.0, 80.0, 56.0, 14.0, ElectricalRole::kTransmissionLine);
    add_dev(21, 180.0, 200.0, 28.0, 28.0, ElectricalRole::kBreakerSwitch);
    add_dev(22, 260.0, 200.0, 56.0, 14.0, ElectricalRole::kTransmissionLine);
    add_w(1, 1, 1000, 11, 100);
    add_w(2, 11, 200, 12, 100);
    add_w(3, 12, 200, 2, 1000);
    add_w(4, 1, 1001, 21, 100);
    add_w(5, 21, 200, 22, 100);
    add_w(6, 22, 200, 2, 1001);

    LayoutConfig cfg;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res = ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 6);
    CHECK(res.layered_routes.size() == 6);
    for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
      const Rect& a = res.block_rects[i].second;
      for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
        const Rect& b = res.block_rects[j].second;
        CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
              (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0));
      }
    }
    // In Mode 1, dual horizontal tie-lines keep both main busbars vertical
    // rather than flattening them into parallel top/bottom horizontal rails.
    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    CHECK((rmap.at(1).b - rmap.at(1).t) > (rmap.at(1).r - rmap.at(1).l) + 10.0);
    CHECK((rmap.at(2).b - rmap.at(2).t) > (rmap.at(2).r - rmap.at(2).l) + 10.0);
  }

  // Guard B: Mismatched voltage levels (500kV vs 220kV) with breakers must NOT
  // enter Mode 2 equalized horizontal dual-rail mode.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    auto add_bus = [&](Id id, double cx, double cy, double kv) {
      blocks[id] = {id,
                    {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0},
                    {{1000, 0.25, 0.0, kUp}, {1001, 0.75, 1.0, kDown}}};
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = ElectricalRole::kBusbar;
      h.is_busbar = true;
      h.voltage_level_kv = kv;
      h.allowed_orientations_mask = 0x03;
      hints[id] = h;
    };
    add_bus(1, 100.0, 120.0, 500.0);
    add_bus(2, 340.0, 140.0, 220.0);
    for (Id bid : {Id{11}, Id{12}}) {
      blocks[bid] = {bid,
                     {200.0, 100.0 + 40.0 * static_cast<double>(bid - 11),
                      228.0, 128.0 + 40.0 * static_cast<double>(bid - 11)},
                     {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = ElectricalRole::kBreakerSwitch;
      h.allowed_orientations_mask = 0x0F;
      hints[bid] = h;
    }
    auto add_w = [&](Id cid, Id s, Id sp, Id d, Id dp) {
      conns[cid] = {cid, s, sp, d, dp};
      eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    add_w(1, 1, 1000, 11, 100);
    add_w(2, 11, 200, 2, 1000);
    add_w(3, 1, 1001, 12, 100);
    add_w(4, 12, 200, 2, 1001);

    LayoutConfig cfg;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res = ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 4);
    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    CHECK((rmap.at(1).b - rmap.at(1).t) > (rmap.at(1).r - rmap.at(1).l) + 10.0);
    CHECK((rmap.at(2).b - rmap.at(2).t) > (rmap.at(2).r - rmap.at(2).l) + 10.0);
  }
}

void TestBusbarSldMode2ContractsAndMultiTap() {
  // Part A: allow_busbar_pin_slide = false & allow_busbar_resize = false
  // contracts on a 2-bus 3/2 substation.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    auto add_bus = [&](Id id, double cx, double cy) {
      blocks[id] = {id,
                    {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0},
                    {{1000, 0.2, 1.0, kDown}, {1001, 0.8, 1.0, kDown}}};
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = ElectricalRole::kBusbar;
      h.is_busbar = true;
      h.allow_busbar_resize = false;
      h.allow_busbar_pin_slide = false;
      h.allowed_orientations_mask = 0x03;
      hints[id] = h;
    };
    auto add_dev = [&](Id id, double cx, double cy, double w, double h_px,
                       std::vector<Pin> pins, ElectricalRole role) {
      blocks[id] = {id,
                    {cx - 0.5 * w, cy - 0.5 * h_px, cx + 0.5 * w, cy + 0.5 * h_px},
                    std::move(pins)};
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = role;
      h.allowed_orientations_mask = 0x0F;
      hints[id] = h;
    };
    auto add_w = [&](Id cid, Id s, Id sp, Id d, Id dp) {
      conns[cid] = {cid, s, sp, d, dp};
      eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    add_bus(1, 200.0, 90.0);
    add_bus(2, 200.0, 420.0);
    for (int b = 0; b < 2; ++b) {
      const Id cb1 = static_cast<Id>(11 + 3 * b);
      const Id cb2 = static_cast<Id>(12 + 3 * b);
      const Id cb3 = static_cast<Id>(13 + 3 * b);
      add_dev(cb1, 100.0 + 180.0 * b, 170.0, 28.0, 28.0,
              {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
              ElectricalRole::kBreakerSwitch);
      add_dev(cb2, 100.0 + 180.0 * b, 260.0, 28.0, 28.0,
              {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
              ElectricalRole::kBreakerSwitch);
      add_dev(cb3, 100.0 + 180.0 * b, 350.0, 28.0, 28.0,
              {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
              ElectricalRole::kBreakerSwitch);
      const Id l = static_cast<Id>(31 + b);
      add_dev(l, 180.0 + 180.0 * b, 220.0, 32.0, 36.0, {{300, 0.5, 0.0, kUp}},
              ElectricalRole::kLoad);
      const Id base = static_cast<Id>(1 + 5 * b);
      const Id bp = static_cast<Id>(1000 + b);
      add_w(base + 0, 1, bp, cb1, 100);
      add_w(base + 1, cb1, 200, cb2, 100);
      add_w(base + 2, cb2, 200, cb3, 100);
      add_w(base + 3, cb3, 200, 2, bp);
      add_w(base + 4, cb1, 200, l, 300);
    }
    // Even if Bus_I started shorter/shifted, equalize must skip when pin_slide=false.
    blocks[1].rect = {140.0, 87.0, 260.0, 93.0};
    blocks[2].rect = {160.0, 417.0, 320.0, 423.0};

    LayoutConfig cfg;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res = ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == blocks.size());
    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    CHECK(std::abs((rmap.at(1).r - rmap.at(1).l) - 120.0) < 1e-6);
    CHECK(std::abs((rmap.at(2).r - rmap.at(2).l) - 160.0) < 1e-6);
    std::unordered_map<Id, std::vector<Pin>> pmap;
    for (const auto& kv : res.block_updated_pins) pmap[kv.first] = kv.second;
    for (Id bid : {Id{1}, Id{2}}) {
      CHECK(pmap.at(bid).size() == blocks.at(bid).pins.size());
      for (std::size_t pi = 0; pi < pmap.at(bid).size(); ++pi) {
        CHECK(std::abs(pmap.at(bid)[pi].x - blocks.at(bid).pins[pi].x) < 1e-6);
        CHECK(std::abs(pmap.at(bid)[pi].y - blocks.at(bid).pins[pi].y) < 1e-6);
        CHECK(pmap.at(bid)[pi].dirs == blocks.at(bid).pins[pi].dirs);
      }
    }
  }

  // Part B: Vertical-locked main busbar (6x120, orientation_locked = true)
  // must safely fall back to Mode 1 and preserve vertical orientation + 0 overlaps.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    blocks[1] = {1, {97.0, 60.0, 103.0, 180.0},
                 {{1000, 1.0, 0.25, kRight}, {1001, 1.0, 0.75, kRight}}};
    BlockLayoutHint h1;
    h1.is_physical = true;
    h1.physical_domain = LayoutPhysicalDomain::kElectrical;
    h1.electrical_role = ElectricalRole::kBusbar;
    h1.is_busbar = true;
    h1.orientation_locked = true;
    h1.allowed_orientations_mask = 0x01;
    hints[1] = h1;
    blocks[2] = {2, {340.0, 120.0, 460.0, 126.0},
                 {{1000, 0.25, 0.0, kUp}, {1001, 0.75, 1.0, kDown}}};
    BlockLayoutHint h2 = h1;
    h2.orientation_locked = false;
    h2.allowed_orientations_mask = 0x03;
    hints[2] = h2;

    for (Id bid : {Id{11}, Id{12}, Id{13}, Id{14}}) {
      blocks[bid] = {bid, {200.0, 100.0, 228.0, 128.0},
                     {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
      BlockLayoutHint hb;
      hb.is_physical = true;
      hb.physical_domain = LayoutPhysicalDomain::kElectrical;
      hb.electrical_role = ElectricalRole::kBreakerSwitch;
      hb.allowed_orientations_mask = 0x0F;
      hints[bid] = hb;
    }
    blocks[31] = {31, {280.0, 100.0, 312.0, 136.0}, {{300, 0.5, 0.0, kUp}}};
    BlockLayoutHint hl;
    hl.is_physical = true;
    hl.physical_domain = LayoutPhysicalDomain::kElectrical;
    hl.electrical_role = ElectricalRole::kLoad;
    hl.allowed_orientations_mask = 0x0F;
    hints[31] = hl;

    auto w = [&](Id cid, Id s, Id sp, Id d, Id dp) {
      conns[cid] = {cid, s, sp, d, dp};
      eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    w(1, 1, 1000, 11, 100);
    w(2, 11, 200, 12, 100);
    w(3, 12, 200, 2, 1000);
    w(4, 1, 1001, 13, 100);
    w(5, 13, 200, 14, 100);
    w(6, 14, 200, 2, 1001);
    w(7, 11, 200, 31, 300);

    LayoutConfig cfg;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res = ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 7);
    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    // Bus 1 stayed strictly vertical.
    CHECK((rmap.at(1).b - rmap.at(1).t) > (rmap.at(1).r - rmap.at(1).l) + 10.0);
    for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
      const Rect& a = res.block_rects[i].second;
      for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
        const Rect& b = res.block_rects[j].second;
        CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
              (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0));
      }
    }
  }

  // Part C: Single bay carrying 4 tap feeders (including bus-adjacent end taps)
  // must dynamically grow rail_height and stay strictly inside (y_top, y_bot).
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    auto add_bus = [&](Id id, double cy) {
      blocks[id] = {id, {40.0, cy - 3.0, 160.0, cy + 3.0},
                    {{1000, 0.25, 1.0, kDown}, {1001, 0.75, 1.0, kDown}}};
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = ElectricalRole::kBusbar;
      h.is_busbar = true;
      h.allowed_orientations_mask = 0x03;
      hints[id] = h;
    };
    auto add_dev = [&](Id id, double w, double h_px, std::vector<Pin> pins,
                       ElectricalRole role) {
      blocks[id] = {id, {200.0, 200.0, 200.0 + w, 200.0 + h_px}, std::move(pins)};
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = role;
      h.allowed_orientations_mask = 0x0F;
      hints[id] = h;
    };
    auto w = [&](Id cid, Id s, Id sp, Id d, Id dp) {
      conns[cid] = {cid, s, sp, d, dp};
      eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    add_bus(1, 100.0);
    add_bus(2, 400.0);
    // Bay 1 with 3 breakers and 4 tap feeders (including bus-adjacent pins).
    for (Id bid : {Id{11}, Id{12}, Id{13}}) {
      add_dev(bid, 28.0, 28.0, {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
              ElectricalRole::kBreakerSwitch);
    }
    for (Id lid : {Id{31}, Id{32}, Id{33}, Id{34}}) {
      add_dev(lid, 32.0, 36.0, {{300, 0.5, 0.0, kUp}}, ElectricalRole::kLoad);
    }
    // Bay 2 (standard bay with 1 tap) to qualify SubstationBayCluster.
    add_dev(14, 28.0, 28.0, {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
            ElectricalRole::kBreakerSwitch);
    add_dev(15, 28.0, 28.0, {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
            ElectricalRole::kBreakerSwitch);
    add_dev(35, 32.0, 36.0, {{300, 0.5, 0.0, kUp}}, ElectricalRole::kLoad);

    w(1, 1, 1000, 11, 100);
    w(2, 11, 200, 12, 100);
    w(3, 12, 200, 13, 100);
    w(4, 13, 200, 2, 1000);
    w(5, 11, 100, 31, 300);  // bus_top-adjacent slot (-0.5)
    w(6, 11, 200, 32, 300);  // CB11-CB12 midpoint (+0.5)
    w(7, 12, 200, 33, 300);  // CB12-CB13 midpoint (+1.5)
    w(8, 13, 200, 34, 300);  // bus_bot-adjacent slot (+2.5)
    w(9, 1, 1001, 14, 100);
    w(10, 14, 200, 15, 100);
    w(11, 15, 200, 2, 1001);
    w(12, 14, 200, 35, 300);

    LayoutConfig cfg;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res = ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 12);
    CHECK(res.fallback_route_conns.empty());
    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    const Rect& rt = rmap.at(1);
    const Rect& rb = rmap.at(2);
    for (Id lid : {Id{31}, Id{32}, Id{33}, Id{34}}) {
      const Rect& lr = rmap.at(lid);
      CHECK(lr.t > rt.b + 4.0);
      CHECK(lr.b < rb.t - 4.0);
    }
    for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
      const Rect& a = res.block_rects[i].second;
      for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
        const Rect& b = res.block_rects[j].second;
        CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
              (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0));
      }
    }
  }
}

void TestBusbarSldProvincialGrid3kAnd5kPerformance() {
  auto run_scale = [](unsigned target_nodes, double max_opt_ms) {
    const unsigned subs = std::max(1u, target_nodes / 20u);
    const unsigned n_blocks = subs * 20u;

    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> edge_hints;
    blocks.reserve(n_blocks);
    hints.reserve(n_blocks);
    conns.reserve(n_blocks * 2);
    edge_hints.reserve(n_blocks * 2);

    Id next_cid = 1;
    auto add_phys_wire = [&](Id a, Id ap, Id b, Id bp) {
      const Id cid = next_cid++;
      conns.emplace(cid, Conn{cid, a, ap, b, bp});
      edge_hints.emplace(
          cid, EdgeLayoutHint{0.0, 0.0, true, LayoutPhysicalDomain::kElectrical,
                              -1});
    };
    auto make_hint = [&](ElectricalRole role, double kv, Id sub_group,
                         bool is_bus = false) {
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = role;
      h.voltage_level_kv = kv;
      h.substation_group_id = sub_group;
      h.is_busbar = is_bus;
      if (is_bus) {
        h.allow_busbar_resize = true;
        h.allow_busbar_pin_slide = true;
        h.allowed_orientations_mask = 0x03;
      } else {
        h.orientation_locked = true;
      }
      return h;
    };

    std::vector<Id> bus_a_ids(subs);
    std::vector<Id> bus_b_ids(subs);
    std::vector<double> sub_kvs(subs, 110.0);

    for (unsigned s = 0; s < subs; ++s) {
      const Id base = static_cast<Id>(s * 20u + 1u);
      const unsigned tier_500 = subs / 5u;
      const unsigned tier_220 = (subs * 3u) / 5u;
      double kv = 110.0;
      Id group_id = 0;
      if (s < tier_500) {
        kv = 500.0;
        group_id = static_cast<Id>(500000u + s + 1u);
      } else if (s < tier_220) {
        kv = 220.0;
        group_id = static_cast<Id>(220000u + s + 1u);
      }
      sub_kvs[s] = kv;

      const double ox = static_cast<double>((s * 73u) % 2400);
      const double oy = static_cast<double>((s * 41u) % 1800);

      const Id b_a = base + 0;
      const Id b_b = base + 1;
      bus_a_ids[s] = b_a;
      bus_b_ids[s] = b_b;

      blocks.emplace(
          b_a, Block{b_a,
                     {ox, oy, ox + 140.0, oy + 6.0},
                     {{100, 0.15, 1.0, kDown},
                      {101, 0.35, 1.0, kDown},
                      {102, 0.55, 1.0, kDown},
                      {103, 0.75, 1.0, kDown},
                      {104, 0.10, 0.0, kUp},
                      {105, 0.22, 0.0, kUp},
                      {106, 0.34, 0.0, kUp},
                      {107, 0.46, 0.0, kUp},
                      {108, 0.58, 0.0, kUp},
                      {109, 0.70, 0.0, kUp},
                      {110, 0.82, 0.0, kUp},
                      {111, 0.92, 0.0, kUp}}});
      hints.emplace(b_a,
                    make_hint(ElectricalRole::kBusbar, kv, group_id, true));

      blocks.emplace(
          b_b, Block{b_b,
                     {ox + 15.0, oy + 12.0, ox + 155.0, oy + 18.0},
                     {{100, 0.15, 0.0, kUp},
                      {101, 0.35, 0.0, kUp},
                      {102, 0.55, 0.0, kUp},
                      {103, 0.75, 0.0, kUp},
                      {104, 0.10, 1.0, kDown},
                      {105, 0.22, 1.0, kDown},
                      {106, 0.34, 1.0, kDown},
                      {107, 0.46, 1.0, kDown},
                      {108, 0.58, 1.0, kDown},
                      {109, 0.70, 1.0, kDown},
                      {110, 0.82, 1.0, kDown},
                      {111, 0.92, 1.0, kDown}}});
      hints.emplace(b_b,
                    make_hint(ElectricalRole::kBusbar, kv, group_id, true));

      for (unsigned i = 2; i <= 9; ++i) {
        const Id id = base + i;
        blocks.emplace(id, Block{id,
                                 {ox + 10.0 * i, oy + 5.0 * i,
                                  ox + 10.0 * i + 26.0, oy + 5.0 * i + 26.0},
                                 {{1, 0.5, 0.0, kUp}, {2, 0.5, 1.0, kDown}}});
        const ElectricalRole role =
            (i % 4 == 3) ? ElectricalRole::kIsolationBarrier
                         : ElectricalRole::kBreakerSwitch;
        hints.emplace(id, make_hint(role, kv, group_id, false));
      }
      add_phys_wire(b_a, 100, base + 2, 1);
      add_phys_wire(base + 2, 2, base + 3, 1);
      add_phys_wire(base + 3, 2, b_b, 100);
      add_phys_wire(b_a, 101, base + 4, 1);
      add_phys_wire(base + 4, 2, base + 5, 1);
      add_phys_wire(base + 5, 2, b_b, 101);
      add_phys_wire(b_a, 102, base + 6, 1);
      add_phys_wire(base + 6, 2, base + 7, 1);
      add_phys_wire(base + 7, 2, b_b, 102);
      add_phys_wire(b_a, 103, base + 8, 1);
      add_phys_wire(base + 8, 2, base + 9, 1);
      add_phys_wire(base + 9, 2, b_b, 103);

      for (unsigned i = 10; i <= 15; ++i) {
        const Id id = base + i;
        const bool on_top = (i < 13);
        blocks.emplace(
            id, Block{id,
                      {ox + 8.0 * i, oy + 40.0, ox + 8.0 * i + 32.0, oy + 72.0},
                      {{1, 0.5, on_top ? 1.0 : 0.0, on_top ? kDown : kUp}}});
        const ElectricalRole role =
            (i == 10) ? ElectricalRole::kSource : ElectricalRole::kLoad;
        hints.emplace(id, make_hint(role, kv, group_id, false));
        const Id pin_on_bus = static_cast<Id>(104 + (on_top ? (i - 10) : (i - 13)));
        add_phys_wire(id, 1, on_top ? b_a : b_b, pin_on_bus);
      }

      for (unsigned i = 16; i <= 19; ++i) {
        const Id id = base + i;
        blocks.emplace(id, Block{id,
                                 {ox + 4.0 * i, oy + 20.0, ox + 4.0 * i + 36.0,
                                  oy + 40.0},
                                 {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}});
        const bool is_xfmr = (i == 18 && kv > 110.0);
        hints.emplace(id, make_hint(is_xfmr ? ElectricalRole::kIsolationBarrier
                                            : ElectricalRole::kTransmissionLine,
                                    kv, group_id, false));
      }
      add_phys_wire(b_a, 107, base + 16, 1);
      add_phys_wire(b_b, 107, base + 17, 1);
      add_phys_wire(b_a, 108, base + 18, 1);
      add_phys_wire(b_b, 108, base + 19, 1);
    }

    for (unsigned s = 0; s < subs; ++s) {
      const Id base = static_cast<Id>(s * 20u + 1u);
      const unsigned next_s = (s + 1u) % subs;
      add_phys_wire(base + 16, 2, bus_a_ids[next_s], 109);
      if (s + 3u < subs) {
        add_phys_wire(base + 17, 2, bus_b_ids[s + 3u], 109);
      }
      if (sub_kvs[s] > 110.0) {
        const unsigned down_s = (s * 2u + subs / 5u) % subs;
        if (down_s != s) {
          add_phys_wire(base + 18, 2, bus_a_ids[down_s], 110);
        }
        const unsigned side_s = (s + 7u) % subs;
        if (side_s != s) {
          add_phys_wire(base + 19, 2, bus_b_ids[side_s], 110);
        }
      } else {
        const unsigned next_110 = (s + 2u) % subs;
        if (next_110 != s) {
          add_phys_wire(base + 19, 2, bus_b_ids[next_110], 111);
        }
      }
    }

    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;

    const auto t0 = std::chrono::steady_clock::now();
    const LayoutResult res =
        ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
    const double elapsed_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0)
            .count();

    std::cout << "  [Phase S3 Provincial " << n_blocks
              << "] buses=" << (subs * 2u) << " conns=" << conns.size()
              << " routed=" << res.layered_routes.size()
              << " fallback=" << res.fallback_route_conns.size()
              << " elapsed_ms=" << elapsed_ms << "\n";

    CHECK(res.primary_route_method == RouteMethod::kElectrical);
    CHECK(res.block_rects.size() == n_blocks);
    CHECK(res.layered_routes.size() + res.fallback_route_conns.size() ==
          conns.size());
    CHECK(!res.block_updated_pins.empty());

    std::unordered_map<Id, Rect> rmap;
    rmap.reserve(n_blocks);
    SpatialGridIndex idx(256.0);
    for (const auto& kv : res.block_rects) {
      const Rect& r = kv.second;
      CHECK(std::isfinite(r.l) && std::isfinite(r.t) && std::isfinite(r.r) &&
            std::isfinite(r.b));
      CHECK(r.l < r.r && r.t < r.b);
      rmap.emplace(kv.first, r);
      idx.Insert(kv.first, r, /*allow_overflow=*/true);
    }
    for (const auto& kv : res.block_rects) {
      const Rect& a = kv.second;
      for (Id peer : idx.Query(a.Pad(1.0))) {
        if (peer <= kv.first) {
          continue;
        }
        const Rect& b = rmap.at(peer);
        CHECK((a.r <= b.l + 1e-6) || (b.r <= a.l + 1e-6) ||
              (a.b <= b.t + 1e-6) || (b.b <= a.t + 1e-6));
      }
    }
    for (const auto& rkv : res.layered_routes) {
      const std::vector<Point>& pts = rkv.second;
      CHECK(pts.size() >= 2);
      for (std::size_t i = 0; i < pts.size(); ++i) {
        CHECK(std::isfinite(pts[i].x) && std::isfinite(pts[i].y));
        if (i > 0) {
          const double dx = std::abs(pts[i].x - pts[i - 1].x);
          const double dy = std::abs(pts[i].y - pts[i - 1].y);
          CHECK((dx <= 1e-6 && dy > 1e-6) || (dy <= 1e-6 && dx > 1e-6) ||
                (dx <= 1e-6 && dy <= 1e-6));
        }
      }
    }
    for (const auto& pkv : res.block_updated_pins) {
      for (const Pin& p : pkv.second) {
        CHECK(std::isfinite(p.x) && std::isfinite(p.y));
        CHECK(p.x >= -1e-6 && p.x <= 1.0 + 1e-6);
        CHECK(p.y >= -1e-6 && p.y <= 1.0 + 1e-6);
        CHECK(p.dirs != 0);
      }
    }
    const double routed_ratio =
        static_cast<double>(res.layered_routes.size()) /
        static_cast<double>(std::max<std::size_t>(1, conns.size()));
    CHECK(routed_ratio >= 0.40);
    VerifyDisjointRoutesAndFallback(res, conns);
#if defined(NDEBUG) || defined(__OPTIMIZE__)
    CHECK(elapsed_ms < max_opt_ms);
#else
    (void)max_opt_ms;
#endif
  };

  run_scale(3000u, 320.0);
  run_scale(5000u, 400.0);

  // Edge contract regression under Mode 3:
  // 1) cfg.sld_exact_grid_max_buses == 0 with a locked obstacle must not crash
  //    or drop busbar layout/overlap guarantees;
  // 2) allow_busbar_pin_slide == false on a cross-cluster busbar preserves its
  //    span and normalized pin coordinates.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;

    auto add_bus = [&](Id id, double cx, double cy, Id sub_id, bool pin_slide,
                       bool orient_lock) {
      blocks[id] = {id,
                    {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0},
                    {{100, 0.2, 1.0, kDown},
                     {101, 0.5, 0.0, kUp},
                     {102, 0.8, 0.0, kUp}}};
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = ElectricalRole::kBusbar;
      h.voltage_level_kv = 220.0;
      h.substation_group_id = sub_id;
      h.is_busbar = true;
      h.allow_busbar_resize = true;
      h.allow_busbar_pin_slide = pin_slide;
      h.orientation_locked = orient_lock;
      h.allowed_orientations_mask = orient_lock ? 0x01 : 0x03;
      hints[id] = h;
    };
    add_bus(1, 0.0, 0.0, 10, false, true);
    add_bus(2, 300.0, 0.0, 20, true, false);
    add_bus(3, 600.0, 0.0, 30, true, false);

    blocks[10] = {10, {0.0, 40.0, 32.0, 72.0}, {{1, 0.5, 0.0, kUp}}};
    blocks[20] = {20, {300.0, 40.0, 332.0, 72.0}, {{1, 0.5, 0.0, kUp}}};
    blocks[30] = {30, {600.0, 40.0, 632.0, 72.0}, {{1, 0.5, 0.0, kUp}}};
    for (Id lid : {Id{10}, Id{20}, Id{30}}) {
      BlockLayoutHint lh;
      lh.is_physical = true;
      lh.physical_domain = LayoutPhysicalDomain::kElectrical;
      lh.electrical_role = ElectricalRole::kLoad;
      lh.substation_group_id = lid;
      lh.orientation_locked = true;
      hints[lid] = lh;
    }
    // Locked obstacle overlapping Bus2 center to exercise Tier 2 avoidance.
    blocks[99] = {99, {-20.0, -30.0, 80.0, 30.0}, {}};
    {
      BlockLayoutHint oh;
      oh.is_physical = true;
      oh.locked = true;
      hints[99] = oh;
    }

    Id next_cid = 1;
    auto w = [&](Id a, Id ap, Id b, Id bp) {
      conns[next_cid] = {next_cid, a, ap, b, bp};
      eh[next_cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
      ++next_cid;
    };
    w(1, 100, 10, 1);
    w(2, 100, 20, 1);
    w(3, 100, 30, 1);
    w(1, 101, 2, 101);
    w(2, 102, 3, 102);
    w(1, 102, 3, 101);

    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    cfg.sld_exact_grid_max_buses = 0;

    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 6);
    std::vector<std::pair<Id, Rect>> all_check = res.block_rects;
    all_check.emplace_back(Id{99}, blocks.at(99).rect);
    VerifyNoBlockOverlap(all_check);

    const auto rmap2 = ToRectMap(res.block_rects);
    const Rect& bus1_r = rmap2.at(1);
    CHECK(std::abs((bus1_r.r - bus1_r.l) - 120.0) < 1e-6);
    std::unordered_map<Id, std::vector<Pin>> pmap2;
    for (const auto& pkv : res.block_updated_pins) {
      pmap2[pkv.first] = pkv.second;
    }
    const auto& bus1_pins = pmap2.at(1);
    CHECK(bus1_pins.size() == 3);
    CHECK(std::abs(bus1_pins[0].x - 0.2) < 1e-6);
    CHECK(std::abs(bus1_pins[1].x - 0.5) < 1e-6);
    CHECK(std::abs(bus1_pins[2].x - 0.8) < 1e-6);
  }
}

void TestBusbarSldHybridExciterGovernorProtection() {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;

  auto add_bus = [&](Id id, double cx, double cy) {
    blocks[id] = {id,
                  {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0},
                  {{1000, 0.2, 0.0, kUp},
                   {1001, 0.8, 1.0, kDown},
                   {1002, 0.5, 0.0, kUp}}};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.voltage_level_kv = 220.0;
    h.is_busbar = true;
    h.allow_busbar_resize = true;
    h.allow_busbar_pin_slide = true;
    h.allowed_orientations_mask = 0x03;
    hints[id] = h;
  };
  // 4-busbar primary ring.
  add_bus(1, 100.0, 100.0);
  add_bus(2, 340.0, 100.0);
  add_bus(3, 340.0, 260.0);
  add_bus(4, 100.0, 260.0);

  // Sync Generator SG1 on Bus1: terminal 1 -> Bus1, plus sense/drive control
  // pins (2001/2002/2003).
  blocks[10] = {10,
                {20.0, 40.0, 68.0, 88.0},
                {{1, 0.5, 1.0, kDown},
                 {2001, 0.0, 0.3, kLeft},
                 {2002, 0.0, 0.7, kLeft},
                 {2003, 1.0, 0.5, kRight}}};
  {
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kSource;
    h.orientation_locked = true;
    hints[10] = h;
  }

  // Sync Generator SG2 on Bus3 with open-loop field reference block 120.
  blocks[11] = {11,
                {400.0, 240.0, 448.0, 288.0},
                {{1, 0.0, 0.5, kLeft}, {2001, 1.0, 0.5, kRight}}};
  hints[11] = hints[10];

  // Circuit breaker CB1 in ring branch Bus1 -> Bus2 with protection trip pin 2001.
  blocks[12] = {12,
                {200.0, 86.0, 236.0, 114.0},
                {{1, 0.0, 0.5, kLeft},
                 {2, 1.0, 0.5, kRight},
                 {2001, 0.5, 1.0, kDown}}};
  {
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBreakerSwitch;
    h.orientation_locked = true;
    hints[12] = h;
  }

  // Multi-block Exciter AVR closed loop: SG1(2001) -> 100(AVR Sum) -> 101(AVR PID) -> 102(Field Drive) -> SG1(2002).
  // Governor closed loop: SG1(2003) -> 103(Speed Sense) -> 104(Gov PID) -> 102(shared/gov sum) / separate 105 -> SG1.
  // Relay protection chain: Bus2(1002)->... let's connect SG1 sense/CB1 trip cleanly:
  // Protection loop: 110(CT Sensor, driven from Bus2 control measurement pin 1002? Use non-busbar measurement or CB1 sense->relay->trip CB1):
  // Let CB1 also have pin 2002 sense out -> 110(Relay OC) -> 111(Trip Logic) -> CB1(2001).
  blocks[12].pins.push_back({2002, 0.5, 0.0, kUp});
  auto add_ctrl = [&](Id id, double x, double y) {
    blocks[id] = {id,
                  {x, y, x + 56.0, y + 36.0},
                  {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    hints[id] = BlockLayoutHint{};
  };
  add_ctrl(100, 100.0, 420.0);  // AVR Sum
  add_ctrl(101, 200.0, 420.0);  // AVR PID
  add_ctrl(102, 300.0, 420.0);  // Field Exciter
  add_ctrl(103, 100.0, 500.0);  // Gov Filter
  add_ctrl(104, 200.0, 500.0);  // Gov Actuator
  add_ctrl(110, 320.0, 500.0);  // Overcurrent Relay
  add_ctrl(111, 420.0, 500.0);  // Trip Logic

  // Open-loop setpoint block 120 driving SG2(2001).
  blocks[120] = {120, {520.0, 250.0, 576.0, 286.0}, {{2, 1.0, 0.5, kRight}}};
  hints[120] = BlockLayoutHint{};

  Id cid = 1;
  auto add_pw = [&](Id a, Id ap, Id b, Id bp) {
    conns[cid] = {cid, a, ap, b, bp};
    edge_hints[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    ++cid;
  };
  auto add_cw = [&](Id a, Id ap, Id b, Id bp) {
    conns[cid] = {cid, a, ap, b, bp};
    edge_hints[cid] = {0.0, 0.0, false, LayoutPhysicalDomain::kNone, -1};
    ++cid;
  };

  // Physical ring + generators.
  add_pw(1, 1001, 12, 1);
  add_pw(12, 2, 2, 1000);
  add_pw(2, 1001, 3, 1000);
  add_pw(3, 1001, 4, 1000);
  add_pw(4, 1001, 1, 1000);
  add_pw(10, 1, 1, 1002);
  add_pw(11, 1, 3, 1002);

  const Id max_phys_cid = cid - 1;

  // AVR closed loop (3 blocks)
  add_cw(10, 2001, 100, 1);
  add_cw(100, 2, 101, 1);
  add_cw(101, 2, 102, 1);
  add_cw(102, 2, 10, 2002);

  // Governor loop (2 blocks)
  add_cw(10, 2003, 103, 1);
  add_cw(103, 2, 104, 1);

  // Relay protection closed loop on CB1
  add_cw(12, 2002, 110, 1);
  add_cw(110, 2, 111, 1);
  add_cw(111, 2, 12, 2001);

  // Open-loop setpoint excitation on SG2
  add_cw(120, 2, 11, 2001);

  LayoutConfig cfg;
  cfg.enable_electrical_layout = true;
  cfg.enable_busbar_sld_layout = true;
  cfg.auto_rotate_physical_components = true;

  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints, {});
  CHECK(res.block_rects.size() == blocks.size());
  VerifyNoBlockOverlap(res.block_rects);
  VerifyDisjointRoutesAndFallback(res, conns);

  const auto fr = BuildFinalRectMap(blocks, res);
  Rect bus_ring_bbox = fr.at(1);
  for (Id bid : {Id{1}, Id{2}, Id{3}, Id{4}, Id{10}, Id{11}, Id{12}}) {
    const Rect& r = fr.at(bid);
    bus_ring_bbox.l = std::min(bus_ring_bbox.l, r.l);
    bus_ring_bbox.t = std::min(bus_ring_bbox.t, r.t);
    bus_ring_bbox.r = std::max(bus_ring_bbox.r, r.r);
    bus_ring_bbox.b = std::max(bus_ring_bbox.b, r.b);
  }

  // Control loops (AVR, Governor, Protection) stay outside the primary busbar ring zone.
  for (Id ctrl_id :
       {Id{100}, Id{101}, Id{102}, Id{103}, Id{104}, Id{110}, Id{111}}) {
    const Rect& cr = fr.at(ctrl_id);
    CHECK(cr.t > bus_ring_bbox.b + cfg.obstacle_buffer);
  }

  // Open-loop setpoint block 120 must sit outside all busbar/ring overlap and close to SG2.
  const Rect& dock_r = fr.at(120);
  const Rect& sg2_r = fr.at(11);
  CHECK(!dock_r.Intersects(bus_ring_bbox) ||
        dock_r.l >= sg2_r.r + cfg.obstacle_buffer);

  // Physical vs Control route method split and full route/pin validation.
  CHECK(res.route_methods.size() == res.layered_routes.size());
  for (const auto& kv : res.layered_routes) {
    CHECK(kv.second.size() >= 2);
    for (std::size_t i = 0; i < kv.second.size(); ++i) {
      CHECK(std::isfinite(kv.second[i].x) && std::isfinite(kv.second[i].y));
      if (i > 0) {
        const double dx = std::abs(kv.second[i].x - kv.second[i - 1].x);
        const double dy = std::abs(kv.second[i].y - kv.second[i - 1].y);
        CHECK((dx <= 1e-6 && dy > 1e-6) || (dy <= 1e-6 && dx > 1e-6) ||
              (dx <= 1e-6 && dy <= 1e-6));
      }
    }
    if (kv.first <= max_phys_cid) {
      CHECK(res.route_methods.at(kv.first) == RouteMethod::kElectrical);
    } else {
      CHECK(res.route_methods.at(kv.first) == RouteMethod::kLayered);
    }
  }
  for (const auto& pkv : res.block_updated_pins) {
    for (const Pin& p : pkv.second) {
      CHECK(std::isfinite(p.x) && std::isfinite(p.y));
      CHECK(p.x >= -1e-6 && p.x <= 1.0 + 1e-6);
      CHECK(p.y >= -1e-6 && p.y <= 1.0 + 1e-6);
      CHECK(p.dirs != 0);
    }
  }

  auto route_manhattan_len = [](const std::vector<Point>& pts) -> double {
    double sum = 0.0;
    for (std::size_t i = 1; i < pts.size(); ++i) {
      sum += std::abs(pts[i].x - pts[i - 1].x) +
             std::abs(pts[i].y - pts[i - 1].y);
    }
    return sum;
  };
  auto count_all_crossings =
      [](const std::vector<std::pair<Id, std::vector<Point>>>& routes)
      -> std::size_t {
    auto seg_cross = [](Point a0, Point a1, Point b0, Point b1) -> bool {
      const double eps = 1e-6;
      const bool ah = std::abs(a0.y - a1.y) <= eps;
      const bool av = std::abs(a0.x - a1.x) <= eps;
      const bool bh = std::abs(b0.y - b1.y) <= eps;
      const bool bv = std::abs(b0.x - b1.x) <= eps;
      if (ah && bv) {
        const double hx0 = std::min(a0.x, a1.x);
        const double hx1 = std::max(a0.x, a1.x);
        const double hy = 0.5 * (a0.y + a1.y);
        const double vx = 0.5 * (b0.x + b1.x);
        const double vy0 = std::min(b0.y, b1.y);
        const double vy1 = std::max(b0.y, b1.y);
        return vx > hx0 + eps && vx < hx1 - eps &&
               hy > vy0 + eps && hy < vy1 - eps;
      }
      if (av && bh) {
        const double hx0 = std::min(b0.x, b1.x);
        const double hx1 = std::max(b0.x, b1.x);
        const double hy = 0.5 * (b0.y + b1.y);
        const double vx = 0.5 * (a0.x + a1.x);
        const double vy0 = std::min(a0.y, a1.y);
        const double vy1 = std::max(a0.y, a1.y);
        return vx > hx0 + eps && vx < hx1 - eps &&
               hy > vy0 + eps && hy < vy1 - eps;
      }
      return false;
    };
    std::size_t cnt = 0;
    for (std::size_t i = 0; i < routes.size(); ++i) {
      for (std::size_t j = i + 1; j < routes.size(); ++j) {
        const auto& pa = routes[i].second;
        const auto& pb = routes[j].second;
        for (std::size_t si = 1; si < pa.size(); ++si) {
          for (std::size_t sj = 1; sj < pb.size(); ++sj) {
            if (seg_cross(pa[si - 1], pa[si], pb[sj - 1], pb[sj])) {
              ++cnt;
            }
          }
        }
      }
    }
    return cnt;
  };

  // Part 1 extra checks: 4 corner busbars orient vertically; open-loop V_Ref
  // auto-flips to face SG2 directly with a 0-bend straight line.
  for (Id bid : {Id{1}, Id{2}, Id{3}, Id{4}}) {
    const Rect& br = fr.at(bid);
    CHECK((br.b - br.t) > (br.r - br.l) + 10.0);
  }
  {
    bool vref_flipped = false;
    for (const auto& fs : res.block_flipped_states) {
      if (fs.first == Id{120} && fs.second) {
        vref_flipped = true;
      }
    }
    CHECK(vref_flipped);
    Id vref_cid = 0;
    for (const auto& kv : conns) {
      if (kv.second.src == Id{120} && kv.second.dst == Id{11}) {
        vref_cid = kv.first;
        break;
      }
    }
    CHECK(vref_cid != 0);
    std::unordered_map<Id, std::vector<Point>> rmap;
    for (const auto& rkv : res.layered_routes) {
      rmap[rkv.first] = rkv.second;
    }
    CHECK(rmap.at(vref_cid).size() == 2);
    CHECK(route_manhattan_len(rmap.at(vref_cid)) < 120.0);
  }

  // Part 2: Full rotatable 15-block / 18-conn hybrid control model matching
  // unlocked SG1/CB1 + closed-loop Governor return + AVR + Protection + V_Ref.
  {
    auto blocks2 = blocks;
    auto conns2 = conns;
    auto hints2 = hints;
    auto eh2 = edge_hints;

    blocks2[10].pins = {{1, 0.5, 1.0, kDown},
                        {2001, 0.0, 0.3, kLeft},
                        {2002, 0.0, 0.7, kLeft},
                        {2003, 1.0, 0.25, kRight},
                        {2004, 1.0, 0.75, kRight}};
    hints2[10].orientation_locked = false;
    hints2[10].allowed_orientations_mask = 0x0Fu;
    hints2[11].orientation_locked = false;
    hints2[11].allowed_orientations_mask = 0x0Fu;
    hints2[12].orientation_locked = false;
    hints2[12].allowed_orientations_mask = 0x0Fu;

    const Id gov_ret_cid = 99;
    conns2[gov_ret_cid] = {gov_ret_cid, 104, 2, 10, 2004};
    eh2[gov_ret_cid] = {0.0, 0.0, false, LayoutPhysicalDomain::kNone, -1};

    LayoutResult res2 =
        ComputeAutoLayout(blocks2, conns2, hints2, cfg, eh2, {});
    CHECK(res2.block_rects.size() == blocks2.size());
    CHECK(res2.fallback_route_conns.empty());
    VerifyNoBlockOverlap(res2.block_rects);
    VerifyDisjointRoutesAndFallback(res2, conns2);

    const auto fr2 = BuildFinalRectMap(blocks2, res2);
    for (Id bid : {Id{1}, Id{2}, Id{3}, Id{4}}) {
      const Rect& br = fr2.at(bid);
      CHECK((br.b - br.t) > (br.r - br.l) + 10.0);
    }

    bool vref_flipped = false;
    for (const auto& fs : res2.block_flipped_states) {
      if (fs.first == Id{120} && fs.second) {
        vref_flipped = true;
      }
    }
    CHECK(vref_flipped);

    std::unordered_map<Id, std::vector<Point>> rmap2;
    for (const auto& rkv : res2.layered_routes) {
      rmap2[rkv.first] = rkv.second;
    }
    for (const auto& kv : conns2) {
      if (kv.first <= max_phys_cid) {
        CHECK(rmap2.at(kv.first).size() == 2);
      }
      if (kv.second.src == Id{120} && kv.second.dst == Id{11}) {
        CHECK(rmap2.at(kv.first).size() == 2);
        CHECK(route_manhattan_len(rmap2.at(kv.first)) < 120.0);
      }
    }
    CHECK(count_all_crossings(res2.layered_routes) <= 2);

    LocalOrthogonalRouter router2;
    for (const auto& kv : blocks2) {
      router2.AddBlock(kv.second);
    }
    for (const auto& kv : conns2) {
      router2.AddConnector(kv.second);
    }
    router2.MoveBlocksBatch(res2.block_rects);
    for (const auto& pu : res2.block_updated_pins) {
      (void)router2.UpdateBlockPins(pu.first, fr2.at(pu.first), pu.second);
    }
    const std::vector<Id> rejected2 = router2.ApplyLayeredRoutesBatch(
        res2.layered_routes, res2.primary_route_method, &res2.route_methods);
    CHECK(rejected2.empty());
    for (const auto& kv : conns2) {
      CHECK(router2.route(kv.first).status == Status::kValid);
    }

    // Part 3: With allow_auto_flip = false on V_Ref, route uses tight local
    // wrap-around instead of dropping into lower control corridor.
    hints2[120].allow_auto_flip = false;
    const LayoutResult res3 =
        ComputeAutoLayout(blocks2, conns2, hints2, cfg, eh2, {});
    VerifyNoBlockOverlap(res3.block_rects);
    VerifyDisjointRoutesAndFallback(res3, conns2);
    for (const auto& fs : res3.block_flipped_states) {
      CHECK(fs.first != Id{120});
    }
    const auto fr3 = BuildFinalRectMap(blocks2, res3);
    for (const auto& rkv : res3.layered_routes) {
      const Conn& c = conns2.at(rkv.first);
      if (c.src == Id{120} && c.dst == Id{11}) {
        double max_y = std::numeric_limits<double>::lowest();
        for (const Point& pt : rkv.second) {
          max_y = std::max(max_y, pt.y);
        }
        CHECK(route_manhattan_len(rkv.second) < 240.0);
        CHECK(max_y < fr3.at(11).b + 80.0);
      }
    }
  }
}

void TestVpscMinOverlapAxisAspectRatio() {
  // 100 wide 240x180 boxes packed into an approximately 1:1 overlapping grid.
  std::vector<std::pair<Id, Rect>> placed;
  placed.reserve(100);
  std::unordered_map<Id, BlockLayoutHint> hints;
  for (int r = 0; r < 10; ++r) {
    for (int c = 0; c < 10; ++c) {
      const Id id = static_cast<Id>(r * 10 + c + 1);
      const double x = static_cast<double>(c) * 180.0;
      const double y = static_cast<double>(r) * 140.0;
      placed.emplace_back(id, Rect{x, y, x + 240.0, y + 180.0});
    }
  }
  LayoutConfig cfg;
  cfg.component_gap = 24.0;
  cfg.grid_snap = 5.0;
  electrical_detail::RemoveOverlapsVpsc2D(&placed, hints, cfg,
                                          /*preserve_unmoved_axes=*/false);
  double min_l = std::numeric_limits<double>::max();
  double min_t = std::numeric_limits<double>::max();
  double max_r = std::numeric_limits<double>::lowest();
  double max_b = std::numeric_limits<double>::lowest();
  for (std::size_t i = 0; i < placed.size(); ++i) {
    const Rect& a = placed[i].second;
    min_l = std::min(min_l, a.l);
    min_t = std::min(min_t, a.t);
    max_r = std::max(max_r, a.r);
    max_b = std::max(max_b, a.b);
    for (std::size_t j = i + 1; j < placed.size(); ++j) {
      const Rect& b = placed[j].second;
      const bool sep = (a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
                       (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0);
      CHECK(sep);
    }
  }
  const double aspect = (max_r - min_l) / std::max(1.0, max_b - min_t);
  CHECK(aspect >= 0.45 && aspect <= 2.2);
}

void TestSolveOneCappedWindowEarlyExitAndPass3() {
  // Subcase A: Capped obstacle window (> cfg.budget=120) with kSimple blocked,
  // a >7000-state open obstacle field, and a heavily congested single entry
  // corridor into dst so Pass 1 (w=1.0) & Pass 2 (w=1.35) exhaust their pop
  // budgets before paying +50000 wire_overlap_penalty, requiring Pass 3
  // (w=2.5, wire_penalty_scale=0.0) to recover Status::kValid via kNative.
  {
    Config cfg;
    cfg.budget = 120;
    cfg.retries = 3;
    cfg.buffer = 3.0;
    cfg.padding = 120.0;
    cfg.wire_overlap_penalty = 50000.0;
    cfg.profile = true;
    LocalOrthogonalRouter router(cfg);
    router.AddBlock({1, {0.0, 200.0, 40.0, 240.0}, {{1, 1.0, 0.5, kRight}}});
    router.AddBlock({2,
                     {760.0, 200.0, 800.0, 240.0},
                     {{1, 0.0, 0.5, kLeft}, {2, 0.0, 0.5, kLeft}}});

    // Seal dst inside a 3-sided pocket whose sole entry corridor is y=220
    // (top wall b=216 + buf 3 = 219; bottom wall t=224 - buf 3 = 221).
    router.AddBlock({3, {650.0, 170.0, 830.0, 216.0}, {}});
    router.AddBlock({4, {650.0, 224.0, 830.0, 270.0}, {}});
    router.AddBlock({5, {812.0, 170.0, 830.0, 270.0}, {}});

    // Existing valid wire occupying the sole entry corridor along y=220.
    router.AddBlock({6, {610.0, 170.0, 634.0, 194.0}, {{1, 0.5, 1.0, kDown}}});
    router.AddConnector({2, 6, 1, 2, 2});
    Route occ_route;
    occ_route.status = Status::kValid;
    occ_route.method = RouteMethod::kNative;
    occ_route.points = {{622.0, 194.0}, {622.0, 220.0}, {760.0, 220.0}};
    router.RestoreRoute(2, occ_route);
    CHECK(router.route(2).status == Status::kValid);

    // 160 staggered obstacles inside Box(a, b).Pad(padding + buffer)
    // (y in [97..343]) so ids.size() > cfg.budget (window_capped = true),
    // kSimple is blocked, and the resulting Hanan grid has >7,000 free pops.
    Id obs_id = 10;
    for (int col = 0; col < 16; ++col) {
      for (int row = 0; row < 10; ++row) {
        const double x = 70.0 + static_cast<double>(col) * 33.0 +
                         static_cast<double>(row) * 0.7;
        const double y = 105.0 + static_cast<double>(row) * 23.0 +
                         static_cast<double>(col) * 0.5;
        router.AddBlock({obs_id++, {x, y, x + 8.0, y + 6.0}, {}});
      }
    }
    // Explicitly block the straight y=220 line so kSimple fails immediately.
    router.AddBlock({obs_id++, {300.0, 214.0, 316.0, 226.0}, {}});

    router.AddConnector({1, 1, 1, 2, 1});
    (void)router.AutoRouteConnectors({1});
    const Route& r = router.route(1);
    CHECK(r.status == Status::kValid);
    CHECK(r.method == RouteMethod::kNative);
    CHECK(r.calls >= 1 && r.calls <= 2);
    CHECK(r.profile.capped_attempts >= 1 && r.profile.capped_attempts <= r.calls);
    bool entered_corridor = false;
    for (std::size_t i = 0; i + 1 < r.points.size(); ++i) {
      const Point& u = r.points[i];
      const Point& v = r.points[i + 1];
      if (std::abs(u.y - 220.0) <= 1.5 && std::abs(v.y - 220.0) <= 1.5 &&
          std::min(u.x, v.x) <= 700.0 && std::max(u.x, v.x) >= 755.0) {
        entered_corridor = true;
        break;
      }
    }
    CHECK(entered_corridor);
  }

  // Subcase B: Capped obstacle window where target is completely walled off
  // must early-break instead of doing 4x capped-window retries.
  {
    Config cfg;
    cfg.budget = 120;
    cfg.retries = 3;
    cfg.profile = true;
    LocalOrthogonalRouter router(cfg);
    router.AddBlock({1, {0.0, 200.0, 40.0, 240.0}, {{1, 1.0, 0.5, kRight}}});
    router.AddBlock(
        {2, {1200.0, 200.0, 1240.0, 240.0}, {{1, 0.0, 0.5, kLeft}}});
    // Solid wall surrounding block 2 (within buffer clearance) plus >135 blocks.
    router.AddBlock({3, {1180.0, 170.0, 1260.0, 196.0}, {}});
    router.AddBlock({4, {1180.0, 244.0, 1260.0, 270.0}, {}});
    router.AddBlock({5, {1170.0, 170.0, 1196.0, 270.0}, {}});
    router.AddBlock({6, {1244.0, 170.0, 1270.0, 270.0}, {}});
    Id obs_id = 10;
    for (int col = 0; col < 15; ++col) {
      for (int row = 0; row < 10; ++row) {
        const double x = 80.0 + static_cast<double>(col) * 70.0;
        const double y = 20.0 + static_cast<double>(row) * 40.0;
        router.AddBlock({obs_id++, {x, y, x + 32.0, y + 22.0}, {}});
      }
    }
    router.AddConnector({1, 1, 1, 2, 1});
    (void)router.AutoRouteConnectors({1});
    const Route& r = router.route(1);
    CHECK(r.status == Status::kDisplayOnly);
    CHECK(r.calls <= 2);
    CHECK(r.profile.capped_attempts <= r.calls);
  }
}

void TestAutoRouteConnectorsParallelDeterministic() {
  Config cfg;
  LocalOrthogonalRouter r1(cfg);
  std::vector<Id> cids;
  cids.reserve(96);
  for (int i = 0; i < 96; ++i) {
    const double row_y = static_cast<double>(i) * 80.0;
    const Id src = static_cast<Id>(i * 3 + 1);
    const Id obs = static_cast<Id>(i * 3 + 2);
    const Id dst = static_cast<Id>(i * 3 + 3);
    r1.AddBlock({src, {0.0, row_y, 40.0, row_y + 40.0}, {{1, 1.0, 0.5, kRight}}});
    r1.AddBlock({obs, {120.0, row_y - 10.0, 160.0, row_y + 50.0}, {}});
    r1.AddBlock({dst, {260.0, row_y, 300.0, row_y + 40.0}, {{1, 0.0, 0.5, kLeft}}});
    const Id cid = static_cast<Id>(i + 1);
    r1.AddConnector({cid, src, 1, dst, 1});
    cids.push_back(cid);
  }
  LocalOrthogonalRouter r2 = r1.Clone();
  const std::vector<Id> u1 = r1.AutoRouteConnectors(cids);
  const std::vector<Id> u2 = r2.AutoRouteConnectors(cids);
  CHECK(u1.size() >= 96 && u1 == u2);
  for (Id cid : cids) {
    const Route& a = r1.route(cid);
    const Route& b = r2.route(cid);
    CHECK(a.status == Status::kValid);
    CHECK(a.points.size() >= 2);
    CHECK(a.points == b.points);
  }

  // Hot-state re-routing of >= 64 already-kValid connectors: stale old paths
  // inside the batch must be cleared before parallel SolveOne so they do not
  // act as phantom congestion obstacles, and output must stay deterministic.
  LocalOrthogonalRouter r_hot1 = r1.Clone();
  for (int i = 0; i < 96; ++i) {
    const Id cid = cids[static_cast<std::size_t>(i)];
    const double row_y = static_cast<double>(i) * 80.0;
    Route stale;
    stale.status = Status::kValid;
    stale.method = RouteMethod::kNative;
    stale.user_modified = true;
    // Flip stale route to the opposite detour side relative to cold-start so
    // any un-cleared batch wire would distort or repel parallel SolveOne.
    const double cold_mid_y =
        r1.route(cid).points.size() >= 3 ? r1.route(cid).points[2].y : row_y;
    const double stale_y =
        (cold_mid_y < row_y + 20.0) ? (row_y + 68.0) : (row_y - 28.0);
    stale.points = {{40.0, row_y + 20.0},
                    {80.0, row_y + 20.0},
                    {80.0, stale_y},
                    {210.0, stale_y},
                    {210.0, row_y + 20.0},
                    {260.0, row_y + 20.0}};
    r_hot1.RestoreRoute(cid, std::move(stale));
    CHECK(r_hot1.route(cid).status == Status::kValid);
  }
  LocalOrthogonalRouter r_hot2 = r_hot1.Clone();
  const std::vector<Id> uh1 = r_hot1.AutoRouteConnectors(cids);
  const std::vector<Id> uh2 = r_hot2.AutoRouteConnectors(cids);
  CHECK(uh1.size() >= 96 && uh1 == uh2);
  for (Id cid : cids) {
    const Route& cold = r1.route(cid);
    const Route& h1 = r_hot1.route(cid);
    const Route& h2 = r_hot2.route(cid);
    CHECK(h1.status == Status::kValid);
    CHECK(h1.points == h2.points);
    CHECK(h1.points == cold.points);
  }
}

void TestBusbarSldMode2IsolationBarrierAndMode3VoltageTiering() {
  // Subcase A: Same-voltage (220kV) double-busbar substation where bays mix
  // kBreakerSwitch and kIsolationBarrier must enter Mode 2 cleanly.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    auto add_bus = [&](Id id, double oy) {
      blocks[id] = {id,
                    {0.0, oy, 140.0, oy + 6.0},
                    {{100, 0.15, 1.0, kDown},
                     {101, 0.35, 1.0, kDown},
                     {102, 0.55, 1.0, kDown},
                     {103, 0.75, 1.0, kDown}}};
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = ElectricalRole::kBusbar;
      h.voltage_level_kv = 220.0;
      h.is_busbar = true;
      h.allow_busbar_resize = true;
      h.allow_busbar_pin_slide = true;
      h.allowed_orientations_mask = 0x03;
      hints[id] = h;
    };
    add_bus(1, 0.0);
    add_bus(2, 120.0);
    blocks[2].pins = {{100, 0.15, 0.0, kUp},
                      {101, 0.35, 0.0, kUp},
                      {102, 0.55, 0.0, kUp},
                      {103, 0.75, 0.0, kUp}};
    Id cid = 1;
    auto add_w = [&](Id a, Id ap, Id b, Id bp) {
      conns[cid] = {cid, a, ap, b, bp};
      eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
      ++cid;
    };
    for (int bay = 0; bay < 4; ++bay) {
      const Id cb = static_cast<Id>(10 + bay * 2);
      const Id iso = static_cast<Id>(11 + bay * 2);
      blocks[cb] = {cb,
                    {20.0 * bay, 30.0, 20.0 * bay + 26.0, 56.0},
                    {{1, 0.5, 0.0, kUp}, {2, 0.5, 1.0, kDown}}};
      blocks[iso] = {iso,
                     {20.0 * bay, 70.0, 20.0 * bay + 26.0, 96.0},
                     {{1, 0.5, 0.0, kUp}, {2, 0.5, 1.0, kDown}}};
      BlockLayoutHint hc;
      hc.is_physical = true;
      hc.physical_domain = LayoutPhysicalDomain::kElectrical;
      hc.electrical_role = ElectricalRole::kBreakerSwitch;
      hc.voltage_level_kv = 220.0;
      hc.orientation_locked = true;
      hints[cb] = hc;
      BlockLayoutHint hi = hc;
      hi.electrical_role =
          (bay % 2 == 0) ? ElectricalRole::kIsolationBarrier
                         : ElectricalRole::kBreakerSwitch;
      hints[iso] = hi;
      const Id bp = static_cast<Id>(100 + bay);
      add_w(1, bp, cb, 1);
      add_w(cb, 2, iso, 1);
      add_w(iso, 2, 2, bp);
    }
    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 10);
    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    const Rect& ba = rmap.at(1);
    const Rect& bb = rmap.at(2);
    CHECK((ba.r - ba.l) > (ba.b - ba.t) + 20.0);
    CHECK((bb.r - bb.l) > (bb.b - bb.t) + 20.0);
    CHECK(std::abs((ba.r - ba.l) - (bb.r - bb.l)) < 1e-3);
  }

  // Subcase A2 (Negative Guard): Unlabeled voltage (kv == 0.0) and group (0)
  // dual-circuit CB-XFMR-CB links containing kIsolationBarrier must NOT
  // falsely enter Mode 2 horizontal equal-length double-busbar layout.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    auto add_bus = [&](Id id, double cx, double cy) {
      blocks[id] = {id,
                    {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0},
                    {{1000, 0.25, 0.0, kUp}, {1001, 0.75, 1.0, kDown}}};
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = ElectricalRole::kBusbar;
      h.is_busbar = true;
      h.voltage_level_kv = 0.0;
      h.substation_group_id = 0u;
      h.allowed_orientations_mask = 0x03;
      hints[id] = h;
    };
    auto add_dev = [&](Id id, double cx, double cy, ElectricalRole role) {
      blocks[id] = {id,
                    {cx - 14.0, cy - 14.0, cx + 14.0, cy + 14.0},
                    {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = role;
      h.allowed_orientations_mask = 0x0F;
      hints[id] = h;
    };
    auto add_w = [&](Id cid, Id s, Id sp, Id d, Id dp) {
      conns[cid] = {cid, s, sp, d, dp};
      eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    add_bus(1, 100.0, 120.0);
    add_bus(2, 360.0, 140.0);
    // Bay 1 & Bay 2: CB -- XFMR(kIsolationBarrier) -- CB
    add_dev(11, 170.0, 80.0, ElectricalRole::kBreakerSwitch);
    add_dev(12, 230.0, 80.0, ElectricalRole::kIsolationBarrier);
    add_dev(13, 290.0, 80.0, ElectricalRole::kBreakerSwitch);
    add_dev(21, 170.0, 200.0, ElectricalRole::kBreakerSwitch);
    add_dev(22, 230.0, 200.0, ElectricalRole::kIsolationBarrier);
    add_dev(23, 290.0, 200.0, ElectricalRole::kBreakerSwitch);
    add_w(1, 1, 1000, 11, 100);
    add_w(2, 11, 200, 12, 100);
    add_w(3, 12, 200, 13, 100);
    add_w(4, 13, 200, 2, 1000);
    add_w(5, 1, 1001, 21, 100);
    add_w(6, 21, 200, 22, 100);
    add_w(7, 22, 200, 23, 100);
    add_w(8, 23, 200, 2, 1001);

    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 8);
    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    CHECK((rmap.at(1).b - rmap.at(1).t) > (rmap.at(1).r - rmap.at(1).l) + 10.0);
    CHECK((rmap.at(2).b - rmap.at(2).t) > (rmap.at(2).r - rmap.at(2).l) + 10.0);
  }

  // Subcase C: Mode 2 radial alignment & canonical kLoad orientation
  // (top loads rotate to qt == 2 pointing upward; bottom loads keep qt == 0;
  // radials share exact X with bay columns so opposite-side busbar pins align).
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    blocks[1] = {1,
                 {0.0, 40.0, 200.0, 46.0},
                 {{100, 0.15, 1.0, kDown},
                  {101, 0.35, 1.0, kDown},
                  {102, 0.55, 1.0, kDown},
                  {103, 0.75, 1.0, kDown},
                  {104, 0.25, 0.0, kUp},
                  {105, 0.65, 0.0, kUp}}};
    blocks[2] = {2,
                 {0.0, 180.0, 200.0, 186.0},
                 {{100, 0.15, 0.0, kUp},
                  {101, 0.35, 0.0, kUp},
                  {102, 0.55, 0.0, kUp},
                  {103, 0.75, 0.0, kUp},
                  {104, 0.25, 1.0, kDown},
                  {105, 0.65, 1.0, kDown}}};
    for (Id bid : {Id{1}, Id{2}}) {
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = ElectricalRole::kBusbar;
      h.voltage_level_kv = 220.0;
      h.is_busbar = true;
      h.allow_busbar_resize = true;
      h.allow_busbar_pin_slide = true;
      h.allowed_orientations_mask = 0x03;
      hints[bid] = h;
    }
    Id cid = 1;
    auto add_w = [&](Id a, Id ap, Id b, Id bp) {
      conns[cid] = {cid, a, ap, b, bp};
      eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
      ++cid;
    };
    for (int bay = 0; bay < 4; ++bay) {
      const Id cb = static_cast<Id>(10 + bay);
      blocks[cb] = {cb,
                    {30.0 * bay, 100.0, 30.0 * bay + 26.0, 126.0},
                    {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
      BlockLayoutHint hc;
      hc.is_physical = true;
      hc.physical_domain = LayoutPhysicalDomain::kElectrical;
      hc.electrical_role = ElectricalRole::kBreakerSwitch;
      hc.voltage_level_kv = 220.0;
      hc.allowed_orientations_mask = 0x0Fu;
      hints[cb] = hc;
      const Id bp = static_cast<Id>(100 + bay);
      add_w(1, bp, cb, 1);
      add_w(cb, 2, 2, bp);
    }
    for (int i = 0; i < 4; ++i) {
      const Id lid = static_cast<Id>(20 + i);
      const bool on_top = (i < 2);
      blocks[lid] = {lid,
                     {40.0 * i, on_top ? 0.0 : 210.0, 40.0 * i + 32.0,
                      on_top ? 36.0 : 246.0},
                     {{1, 0.5, 0.0, kUp}}};
      BlockLayoutHint lh;
      lh.is_physical = true;
      lh.physical_domain = LayoutPhysicalDomain::kElectrical;
      lh.electrical_role = ElectricalRole::kLoad;
      lh.voltage_level_kv = 220.0;
      lh.allowed_orientations_mask = 0x0Fu;
      hints[lid] = lh;
      add_w(lid, 1, on_top ? Id{1} : Id{2},
            static_cast<Id>(104 + (on_top ? i : (i - 2))));
    }
    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 10);
    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    std::unordered_map<Id, int> qt_map;
    for (const auto& kv : res.block_quarter_turns) qt_map[kv.first] = kv.second;
    // Top loads rotate 180 deg (qt == 2) so stem faces bus_top below.
    CHECK(qt_map[20] == 2);
    CHECK(qt_map[21] == 2);
    // Bottom loads keep canonical qt == 0 (missing from delta map).
    CHECK(!qt_map.count(22) || qt_map[22] == 0);
    CHECK(!qt_map.count(23) || qt_map[23] == 0);
    // Radials align to exact bay column center Xs.
    std::vector<double> bay_xs;
    for (int bay = 0; bay < 4; ++bay) {
      const Rect& r = rmap.at(static_cast<Id>(10 + bay));
      bay_xs.push_back(0.5 * (r.l + r.r));
    }
    for (Id lid : {Id{20}, Id{21}, Id{22}, Id{23}}) {
      const Rect& r = rmap.at(lid);
      const double lx = 0.5 * (r.l + r.r);
      bool matched_bay = false;
      for (double bx : bay_xs) {
        if (std::abs(lx - bx) < 1e-3) matched_bay = true;
      }
      CHECK(matched_bay);
    }
    // Busbar opposite-side pin Xs share exact bay coordinates.
    for (const auto& kv : res.block_updated_pins) {
      if (kv.first != 1 && kv.first != 2) continue;
      const Rect& br = rmap.at(kv.first);
      std::unordered_map<Id, double> pin_x;
      for (const Pin& p : kv.second) {
        pin_x[p.id] = br.l + p.x * (br.r - br.l);
      }
      CHECK(std::abs(pin_x.at(104) - pin_x.at(101)) < 1e-3);
      CHECK(std::abs(pin_x.at(105) - pin_x.at(102)) < 1e-3);
    }
  }

  // Subcase B: Multi-voltage Mode 3 grid (6x500kV, 12x220kV, 12x110kV = 30
  // substations) places 500kV above 220kV above 110kV with balanced aspect.
  {
    constexpr unsigned kSubs = 30;
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    Id cid = 1;
    auto add_w = [&](Id a, Id ap, Id b, Id bp) {
      conns[cid] = {cid, a, ap, b, bp};
      eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
      ++cid;
    };
    std::vector<Id> bus_a(kSubs);
    for (unsigned s = 0; s < kSubs; ++s) {
      const Id base = static_cast<Id>(s * 20u + 1u);
      const double kv = (s < 6u) ? 500.0 : (s < 18u ? 220.0 : 110.0);
      const Id gid = static_cast<Id>(
          (kv == 500.0 ? 500000u : (kv == 220.0 ? 220000u : 110000u)) + s + 1u);
      const double ox = static_cast<double>((s * 73u) % 900);
      const double oy = static_cast<double>((s * 41u) % 700);
      auto mk_hint = [&](ElectricalRole role, bool bus) {
        BlockLayoutHint h;
        h.is_physical = true;
        h.physical_domain = LayoutPhysicalDomain::kElectrical;
        h.electrical_role = role;
        h.voltage_level_kv = kv;
        h.substation_group_id = gid;
        h.is_busbar = bus;
        if (bus) {
          h.allow_busbar_resize = true;
          h.allow_busbar_pin_slide = true;
          h.allowed_orientations_mask = 0x03;
        } else {
          h.orientation_locked = true;
        }
        return h;
      };
      bus_a[s] = base;
      const Id bb = base + 1;
      blocks[base] = {base,
                      {ox, oy, ox + 140.0, oy + 6.0},
                      {{100, 0.2, 1.0, kDown},
                       {101, 0.5, 1.0, kDown},
                       {102, 0.8, 1.0, kDown},
                       {103, 0.3, 0.0, kUp},
                       {104, 0.7, 0.0, kUp}}};
      hints[base] = mk_hint(ElectricalRole::kBusbar, true);
      blocks[bb] = {bb,
                    {ox, oy + 40.0, ox + 140.0, oy + 46.0},
                    {{100, 0.2, 0.0, kUp},
                     {101, 0.5, 0.0, kUp},
                     {102, 0.8, 0.0, kUp},
                     {103, 0.5, 1.0, kDown}}};
      hints[bb] = mk_hint(ElectricalRole::kBusbar, true);
      for (unsigned i = 2; i <= 5; ++i) {
        const Id id = base + i;
        blocks[id] = {id,
                      {ox + 20.0 * i, oy + 15.0, ox + 20.0 * i + 26.0, oy + 41.0},
                      {{1, 0.5, 0.0, kUp}, {2, 0.5, 1.0, kDown}}};
        hints[id] = mk_hint((i % 2 == 1) ? ElectricalRole::kIsolationBarrier
                                         : ElectricalRole::kBreakerSwitch,
                            false);
      }
      add_w(base, 100, base + 2, 1);
      add_w(base + 2, 2, base + 3, 1);
      add_w(base + 3, 2, bb, 100);
      add_w(base, 101, base + 4, 1);
      add_w(base + 4, 2, base + 5, 1);
      add_w(base + 5, 2, bb, 101);
      for (unsigned i = 6; i <= 19; ++i) {
        const Id id = base + i;
        blocks[id] = {id,
                      {ox + 10.0 * i, oy + 60.0, ox + 10.0 * i + 28.0, oy + 88.0},
                      {{1, 0.5, 0.0, kUp}}};
        hints[id] = mk_hint(ElectricalRole::kLoad, false);
        add_w(id, 1, bb, 103);
      }
    }
    for (unsigned s = 0; s < 5; ++s) {
      add_w(bus_a[s], 103, bus_a[s + 1], 104);
    }
    for (unsigned s = 0; s < 6; ++s) {
      add_w(bus_a[s], 102, bus_a[6 + s * 2], 103);
      add_w(bus_a[s], 104, bus_a[6 + s * 2 + 1], 103);
    }
    for (unsigned s = 0; s < 12; ++s) {
      add_w(bus_a[6 + s], 102, bus_a[18 + s], 103);
    }
    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == kSubs * 20u);
    double sum_y500 = 0.0, sum_y220 = 0.0, sum_y110 = 0.0;
    std::size_t n500 = 0, n220 = 0, n110 = 0;
    double min_l = std::numeric_limits<double>::max();
    double min_t = std::numeric_limits<double>::max();
    double max_r = std::numeric_limits<double>::lowest();
    double max_b = std::numeric_limits<double>::lowest();
    for (const auto& kv : res.block_rects) {
      const Rect& r = kv.second;
      min_l = std::min(min_l, r.l);
      min_t = std::min(min_t, r.t);
      max_r = std::max(max_r, r.r);
      max_b = std::max(max_b, r.b);
      const unsigned s = static_cast<unsigned>((kv.first - 1u) / 20u);
      const double cy = 0.5 * (r.t + r.b);
      if (s < 6u) {
        sum_y500 += cy;
        ++n500;
      } else if (s < 18u) {
        sum_y220 += cy;
        ++n220;
      } else {
        sum_y110 += cy;
        ++n110;
      }
    }
    CHECK((sum_y500 / n500) < (sum_y220 / n220));
    CHECK((sum_y220 / n220) < (sum_y110 / n110));
    const double aspect = (max_r - min_l) / std::max(1.0, max_b - min_t);
    CHECK(aspect <= 2.2);
  }
}

void TestMode3GeneralTopologiesDigCola() {
  auto build_station = [](unsigned s, double kv, Id gid,
                          std::unordered_map<Id, Block>* blocks,
                          std::unordered_map<Id, Conn>* conns,
                          std::unordered_map<Id, BlockLayoutHint>* hints,
                          std::unordered_map<Id, EdgeLayoutHint>* eh,
                          Id* next_cid, std::vector<Id>* bus_a_out) {
    const Id base = static_cast<Id>(s * 20u + 1u);
    const double ox = static_cast<double>((s * 97u) % 1600);
    const double oy = static_cast<double>((s * 53u) % 1200);
    auto mk_hint = [&](ElectricalRole role, bool bus) {
      BlockLayoutHint h;
      h.is_physical = true;
      h.physical_domain = LayoutPhysicalDomain::kElectrical;
      h.electrical_role = role;
      h.voltage_level_kv = kv;
      h.substation_group_id = gid;
      h.is_busbar = bus;
      if (bus) {
        h.allow_busbar_resize = true;
        h.allow_busbar_pin_slide = true;
        h.allowed_orientations_mask = 0x03;
      } else {
        h.orientation_locked = true;
      }
      return h;
    };
    auto add_w = [&](Id a, Id ap, Id b, Id bp) {
      const Id cid = (*next_cid)++;
      (*conns)[cid] = {cid, a, ap, b, bp};
      (*eh)[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    (*bus_a_out)[s] = base;
    const Id bb = base + 1;
    (*blocks)[base] = {base,
                       {ox, oy, ox + 140.0, oy + 6.0},
                       {{100, 0.2, 1.0, kDown},
                        {101, 0.5, 1.0, kDown},
                        {102, 0.25, 0.0, kUp},
                        {103, 0.55, 0.0, kUp},
                        {104, 0.85, 0.0, kUp}}};
    (*hints)[base] = mk_hint(ElectricalRole::kBusbar, true);
    (*blocks)[bb] = {bb,
                     {ox, oy + 60.0, ox + 140.0, oy + 66.0},
                     {{100, 0.2, 0.0, kUp},
                      {101, 0.5, 0.0, kUp},
                      {102, 0.5, 1.0, kDown}}};
    (*hints)[bb] = mk_hint(ElectricalRole::kBusbar, true);
    for (unsigned i = 2; i <= 5; ++i) {
      const Id id = base + i;
      (*blocks)[id] = {id,
                       {ox + 20.0 * i, oy + 20.0, ox + 20.0 * i + 26.0, oy + 46.0},
                       {{1, 0.5, 0.0, kUp}, {2, 0.5, 1.0, kDown}}};
      (*hints)[id] = mk_hint((i % 2 == 1) ? ElectricalRole::kIsolationBarrier
                                          : ElectricalRole::kBreakerSwitch,
                             false);
    }
    add_w(base, 100, base + 2, 1);
    add_w(base + 2, 2, base + 3, 1);
    add_w(base + 3, 2, bb, 100);
    add_w(base, 101, base + 4, 1);
    add_w(base + 4, 2, base + 5, 1);
    add_w(base + 5, 2, bb, 101);
    for (unsigned i = 6; i <= 19; ++i) {
      const Id id = base + i;
      (*blocks)[id] = {id,
                       {ox + 10.0 * i, oy + 80.0, ox + 10.0 * i + 28.0, oy + 108.0},
                       {{1, 0.5, 0.0, kUp}}};
      (*hints)[id] = mk_hint(ElectricalRole::kLoad, false);
      add_w(id, 1, bb, 102);
    }
  };

  auto check_layout_invariants = [](const LayoutResult& res, unsigned n_subs) {
    CHECK(res.block_rects.size() == n_subs * 20u);
    SpatialGridIndex idx(256.0);
    double min_l = std::numeric_limits<double>::max();
    double min_t = std::numeric_limits<double>::max();
    double max_r = std::numeric_limits<double>::lowest();
    double max_b = std::numeric_limits<double>::lowest();
    std::vector<Rect> sub_boxes(
        n_subs, {std::numeric_limits<double>::max(),
                 std::numeric_limits<double>::max(),
                 std::numeric_limits<double>::lowest(),
                 std::numeric_limits<double>::lowest()});
    for (const auto& kv : res.block_rects) {
      const Rect& r = kv.second;
      CHECK(std::isfinite(r.l) && std::isfinite(r.t) && std::isfinite(r.r) &&
            std::isfinite(r.b) && r.l < r.r && r.t < r.b);
      min_l = std::min(min_l, r.l);
      min_t = std::min(min_t, r.t);
      max_r = std::max(max_r, r.r);
      max_b = std::max(max_b, r.b);
      idx.Insert(kv.first, r, /*allow_overflow=*/true);
      const unsigned s = static_cast<unsigned>((kv.first - 1u) / 20u);
      if (s < n_subs) {
        sub_boxes[s].l = std::min(sub_boxes[s].l, r.l);
        sub_boxes[s].t = std::min(sub_boxes[s].t, r.t);
        sub_boxes[s].r = std::max(sub_boxes[s].r, r.r);
        sub_boxes[s].b = std::max(sub_boxes[s].b, r.b);
      }
    }
    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    for (const auto& kv : res.block_rects) {
      const Rect& a = kv.second;
      for (Id peer : idx.Query(a.Pad(1.0))) {
        if (peer <= kv.first) continue;
        const Rect& b = rmap.at(peer);
        CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
              (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0));
      }
    }
    const double w = max_r - min_l;
    const double h = max_b - min_t;
    const double aspect = w / std::max(1.0, h);
    CHECK(aspect >= 0.45 && aspect <= 2.2);
    // Verify no giant horizontal split/hole within any single row.
    std::sort(sub_boxes.begin(), sub_boxes.end(), [](const Rect& a, const Rect& b) {
      const double ca = 0.5 * (a.t + a.b);
      const double cb = 0.5 * (b.t + b.b);
      if (std::abs(ca - cb) > 120.0) return ca < cb;
      return a.l < b.l;
    });
    double max_row_gap = 0.0;
    for (std::size_t i = 0; i + 1 < sub_boxes.size(); ++i) {
      const double ca = 0.5 * (sub_boxes[i].t + sub_boxes[i].b);
      const double cb = 0.5 * (sub_boxes[i + 1].t + sub_boxes[i + 1].b);
      if (std::abs(ca - cb) <= 120.0) {
        max_row_gap = std::max(max_row_gap, sub_boxes[i + 1].l - sub_boxes[i].r);
      }
    }
    CHECK(max_row_gap < 0.35 * w);
  };

  // Topology 1: Scrambled 3-tier grid with symmetric dual-row 500kV backbone
  // feeding two 220kV/110kV halves (tests butterfly-split immunity).
  {
    constexpr unsigned kSubs = 30;
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    Id cid = 1;
    std::vector<Id> bus_a(kSubs);
    for (unsigned s = 0; s < kSubs; ++s) {
      const double kv = (s < 6u) ? 500.0 : (s < 18u ? 220.0 : 110.0);
      const Id gid = static_cast<Id>(s + 1001u);
      build_station(s, kv, gid, &blocks, &conns, &hints, &eh, &cid, &bus_a);
    }
    auto link = [&](unsigned a, unsigned b) {
      const Id c = cid++;
      conns[c] = {c, bus_a[a], 103, bus_a[b], 104};
      eh[c] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    // 500kV 2x3 backbone: row 0 feeds 220kV top half, row 1 feeds bottom half.
    link(0, 1); link(1, 2); link(3, 4); link(4, 5);
    link(0, 3); link(1, 4); link(2, 5);
    for (unsigned c = 0; c < 3; ++c) {
      link(c, 6 + c);
      link(c, 9 + c);
      link(3 + c, 12 + c);
      link(3 + c, 15 + c);
    }
    for (unsigned i = 0; i < 12; ++i) {
      link(6 + i, 18 + i);
    }
    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    check_layout_invariants(res, kSubs);
    double y500 = 0.0, y220 = 0.0, y110 = 0.0;
    for (const auto& kv : res.block_rects) {
      const unsigned s = static_cast<unsigned>((kv.first - 1u) / 20u);
      const double cy = 0.5 * (kv.second.t + kv.second.b);
      if (s < 6u) y500 += cy;
      else if (s < 18u) y220 += cy;
      else y110 += cy;
    }
    CHECK((y500 / 6.0) < (y220 / 12.0));
    CHECK((y220 / 12.0) < (y110 / 12.0));
  }

  // Topology 2: Single-voltage 220kV 5x6 planar mesh (30 substations = 600 blocks).
  {
    constexpr unsigned kSubs = 30;
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    Id cid = 1;
    std::vector<Id> bus_a(kSubs);
    for (unsigned s = 0; s < kSubs; ++s) {
      build_station(s, 220.0, static_cast<Id>(s + 2001u), &blocks, &conns,
                    &hints, &eh, &cid, &bus_a);
    }
    auto link = [&](unsigned a, unsigned b) {
      const Id c = cid++;
      conns[c] = {c, bus_a[a], 103, bus_a[b], 104};
      eh[c] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    for (unsigned r = 0; r < 5; ++r) {
      for (unsigned c = 0; c < 6; ++c) {
        const unsigned s = r * 6 + c;
        if (c + 1 < 6) link(s, s + 1);
        if (r + 1 < 5) link(s, s + 6);
      }
    }
    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    check_layout_invariants(res, kSubs);
  }

  // Topology 3: Uneven multi-voltage hub-and-spoke tree (2x500kV -> 12x220kV -> 24x110kV).
  {
    constexpr unsigned kSubs = 38;
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    Id cid = 1;
    std::vector<Id> bus_a(kSubs);
    for (unsigned s = 0; s < kSubs; ++s) {
      const double kv = (s < 2u) ? 500.0 : (s < 14u ? 220.0 : 110.0);
      build_station(s, kv, static_cast<Id>(s + 3001u), &blocks, &conns, &hints,
                    &eh, &cid, &bus_a);
    }
    auto link = [&](unsigned a, unsigned b) {
      const Id c = cid++;
      conns[c] = {c, bus_a[a], 103, bus_a[b], 104};
      eh[c] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    link(0, 1);
    for (unsigned i = 0; i < 6; ++i) {
      link(0, 2 + i);
      link(1, 8 + i);
    }
    for (unsigned i = 0; i < 12; ++i) {
      link(2 + i, 14 + 2 * i);
      link(2 + i, 14 + 2 * i + 1);
    }
    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    check_layout_invariants(res, kSubs);
    double y500 = 0.0, y220 = 0.0, y110 = 0.0;
    for (const auto& kv : res.block_rects) {
      const unsigned s = static_cast<unsigned>((kv.first - 1u) / 20u);
      const double cy = 0.5 * (kv.second.t + kv.second.b);
      if (s < 2u) y500 += cy;
      else if (s < 14u) y220 += cy;
      else y110 += cy;
    }
    CHECK((y500 / 2.0) < (y220 / 12.0));
    CHECK((y220 / 12.0) < (y110 / 24.0));
  }

  // Topology 4: Disconnected multi-island grid (2 separate 12-station islands).
  {
    constexpr unsigned kSubs = 24;
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    Id cid = 1;
    std::vector<Id> bus_a(kSubs);
    for (unsigned s = 0; s < kSubs; ++s) {
      const double kv = ((s % 12u) < 4u) ? 500.0 : 220.0;
      build_station(s, kv, static_cast<Id>(s + 4001u), &blocks, &conns, &hints,
                    &eh, &cid, &bus_a);
    }
    auto link = [&](unsigned a, unsigned b) {
      const Id c = cid++;
      conns[c] = {c, bus_a[a], 103, bus_a[b], 104};
      eh[c] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    for (unsigned isl = 0; isl < 2; ++isl) {
      const unsigned off = isl * 12u;
      for (unsigned i = 0; i < 3; ++i) link(off + i, off + i + 1);
      for (unsigned i = 0; i < 4; ++i) {
        link(off + i, off + 4 + 2 * i);
        link(off + i, off + 4 + 2 * i + 1);
      }
    }
    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    check_layout_invariants(res, kSubs);
  }

  // Topology 5: Rectangular multi-voltage planar grid (2x8 @ 500kV + 2x8 @ 220kV = 32 stations).
  // Verifies straight vertical column alignment across rows and zero full-width wrap chords.
  {
    constexpr unsigned kRows500 = 2;
    constexpr unsigned kRows220 = 2;
    constexpr unsigned kCols = 8;
    constexpr unsigned kSubs = (kRows500 + kRows220) * kCols;
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    Id cid = 1;
    std::vector<Id> bus_a(kSubs);
    for (unsigned s = 0; s < kSubs; ++s) {
      const double kv = (s < kRows500 * kCols) ? 500.0 : 220.0;
      build_station(s, kv, static_cast<Id>(s + 5001u), &blocks, &conns, &hints,
                    &eh, &cid, &bus_a);
    }
    auto link = [&](unsigned a, unsigned b) {
      const Id c = cid++;
      conns[c] = {c, bus_a[a], 103, bus_a[b], 104};
      eh[c] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    for (unsigned r = 0; r < kRows500 + kRows220; ++r) {
      for (unsigned c = 0; c < kCols; ++c) {
        const unsigned s = r * kCols + c;
        if (c + 1 < kCols) link(s, s + 1);
        if (r + 1 < kRows500 + kRows220) link(s, s + kCols);
      }
    }
    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    check_layout_invariants(res, kSubs);

    double min_l = std::numeric_limits<double>::max();
    double max_r = std::numeric_limits<double>::lowest();
    std::vector<Rect> sub_boxes(
        kSubs, {std::numeric_limits<double>::max(),
                std::numeric_limits<double>::max(),
                std::numeric_limits<double>::lowest(),
                std::numeric_limits<double>::lowest()});
    for (const auto& kv : res.block_rects) {
      const Rect& r = kv.second;
      min_l = std::min(min_l, r.l);
      max_r = std::max(max_r, r.r);
      const unsigned s = static_cast<unsigned>((kv.first - 1u) / 20u);
      if (s < kSubs) {
        sub_boxes[s].l = std::min(sub_boxes[s].l, r.l);
        sub_boxes[s].t = std::min(sub_boxes[s].t, r.t);
        sub_boxes[s].r = std::max(sub_boxes[s].r, r.r);
        sub_boxes[s].b = std::max(sub_boxes[s].b, r.b);
      }
    }
    const double total_w = std::max(1.0, max_r - min_l);
    struct StPos {
      unsigned s = 0;
      double cx = 0.0;
      double cy = 0.0;
    };
    std::vector<StPos> pos;
    pos.reserve(kSubs);
    for (unsigned s = 0; s < kSubs; ++s) {
      pos.push_back({s, 0.5 * (sub_boxes[s].l + sub_boxes[s].r),
                     0.5 * (sub_boxes[s].t + sub_boxes[s].b)});
    }
    std::sort(pos.begin(), pos.end(), [](const StPos& a, const StPos& b) {
      if (a.cy != b.cy) return a.cy < b.cy;
      return a.s < b.s;
    });
    std::vector<std::vector<StPos>> rows(4);
    for (unsigned r = 0; r < 4; ++r) {
      rows[r].assign(pos.begin() + r * kCols, pos.begin() + (r + 1u) * kCols);
      std::sort(rows[r].begin(), rows[r].end(),
                [](const StPos& a, const StPos& b) {
                  if (a.cx != b.cx) return a.cx < b.cx;
                  return a.s < b.s;
                });
      if (r + 1 < 4) {
        CHECK(rows[r].front().cy + 100.0 <
              pos[(r + 1u) * kCols].cy);
      }
    }
    for (unsigned r = 0; r + 1 < 4; ++r) {
      for (unsigned c = 0; c < kCols; ++c) {
        CHECK(std::abs(rows[r][c].cx - rows[r + 1][c].cx) <= 40.0);
      }
    }
    for (unsigned r = 0; r < 4; ++r) {
      for (unsigned c = 0; c + 1 < kCols; ++c) {
        const unsigned a = r * kCols + c;
        const unsigned b = a + 1u;
        const double ax = 0.5 * (sub_boxes[a].l + sub_boxes[a].r);
        const double bx = 0.5 * (sub_boxes[b].l + sub_boxes[b].r);
        CHECK(std::abs(ax - bx) < 0.35 * total_w);
      }
    }
  }

  // Topology 6: Mode 2 main-busbar top/bottom polarity swap & target-X flank ordering.
  {
    constexpr unsigned kSubs = 5;
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    Id cid = 1;
    std::vector<Id> bus_a(kSubs);
    for (unsigned s = 0; s < kSubs; ++s) {
      const double kv = (s == 0u) ? 500.0 : ((s <= 2u) ? 220.0 : 110.0);
      build_station(s, kv, static_cast<Id>(s + 6001u), &blocks, &conns, &hints,
                    &eh, &cid, &bus_a);
    }
    // Unlock Station 0 intra-station components so rail polarity swap is legal.
    for (Id bid = 3; bid <= 20; ++bid) {
      hints[bid].orientation_locked = false;
      hints[bid].allowed_orientations_mask = 0x0Fu;
    }
    // Position Stations 1,3 left and Stations 2,4 right initially to orient X stably.
    for (Id bid = 21; bid <= 40; ++bid) {
      blocks[bid].rect.l -= 400.0;
      blocks[bid].rect.r -= 400.0;
    }
    for (Id bid = 61; bid <= 80; ++bid) {
      blocks[bid].rect.l -= 400.0;
      blocks[bid].rect.r -= 400.0;
    }
    for (Id bid = 41; bid <= 60; ++bid) {
      blocks[bid].rect.l += 800.0;
      blocks[bid].rect.r += 800.0;
    }
    for (Id bid = 81; bid <= 100; ++bid) {
      blocks[bid].rect.l += 800.0;
      blocks[bid].rect.r += 800.0;
    }
    // Add two external line radial blocks in Station 0 on bus_a (id=1) whose IDs
    // intentionally invert peer X order (rad_right=1001 < rad_left=1002).
    const Id rad_right = 1001;
    const Id rad_left = 1002;
    auto add_station0_rad = [&](Id rid) {
      blocks[rid] = {rid,
                     {40.0, 20.0, 64.0, 68.0},
                     {{1, 0.5, 0.0, kUp}, {2, 0.5, 1.0, kDown}}};
      BlockLayoutHint rh;
      rh.is_physical = true;
      rh.physical_domain = LayoutPhysicalDomain::kElectrical;
      rh.electrical_role = ElectricalRole::kTransmissionLine;
      rh.voltage_level_kv = 500.0;
      rh.substation_group_id = 6001u;
      rh.allowed_orientations_mask = 0x0Fu;
      hints[rid] = rh;
    };
    add_station0_rad(rad_right);
    add_station0_rad(rad_left);
    auto add_w = [&](Id a, Id ap, Id b, Id bp) {
      const Id c = cid++;
      conns[c] = {c, a, ap, b, bp};
      eh[c] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    add_w(bus_a[0], 103, rad_left, 1);
    add_w(bus_a[0], 104, rad_right, 1);
    add_w(rad_left, 2, bus_a[1], 103);
    add_w(rad_right, 2, bus_a[2], 103);
    add_w(bus_a[1], 104, bus_a[3], 103);
    add_w(bus_a[2], 104, bus_a[4], 103);

    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    cfg.sld_exact_grid_max_buses = 4;  // 10 busbars > 4 -> Track C Mode 3, while kMaxClusterBuses=4 keeps 2-bus stations intact.
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == blocks.size());

    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
      const Rect& a = res.block_rects[i].second;
      for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
        const Rect& b = res.block_rects[j].second;
        CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
              (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0));
      }
    }
    // Bus_A (id=1) pulls downward to 220kV Stations 1 & 2, so it swaps below Bus_B (id=2).
    CHECK(rmap.at(1).t > rmap.at(2).t);
    auto cx_of = [&](Id id) {
      const Rect& r = rmap.at(id);
      return 0.5 * (r.l + r.r);
    };
    const double diff_rads = cx_of(rad_left) - cx_of(rad_right);
    const double diff_peers = cx_of(bus_a[1]) - cx_of(bus_a[2]);
    CHECK(diff_rads * diff_peers > 0.0);
  }

  // Topology 7: Channel-density (max_cut) adaptive inter-row corridor expansion.
  {
    constexpr unsigned kCols = 8;
    constexpr unsigned kSubs = 3u * kCols;
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    Id cid = 1;
    std::vector<Id> bus_a(kSubs);
    for (unsigned s = 0; s < kSubs; ++s) {
      const unsigned r = s / kCols;
      const double kv = (r == 0u) ? 500.0 : ((r == 1u) ? 220.0 : 110.0);
      build_station(s, kv, static_cast<Id>(s + 7001u), &blocks, &conns, &hints,
                    &eh, &cid, &bus_a);
    }
    auto link = [&](unsigned a, unsigned b) {
      const Id c = cid++;
      conns[c] = {c, bus_a[a], 103, bus_a[b], 104};
      eh[c] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    };
    for (unsigned r = 0; r < 3; ++r) {
      for (unsigned c = 0; c + 1 < kCols; ++c) {
        link(r * kCols + c, r * kCols + c + 1u);
      }
    }
    for (unsigned c = 0; c < kCols; ++c) {
      link(c, kCols + c);
      link(kCols + c, 2u * kCols + c);
    }
    // Overlapping cross-column ties strictly between 500kV (row 0) and 220kV (row 1).
    link(0, kCols + 7u);
    link(1, kCols + 6u);
    link(2, kCols + 5u);
    link(3, kCols + 4u);
    link(0, kCols + 5u);
    link(2, kCols + 7u);

    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    check_layout_invariants(res, kSubs);

    Rect tier_box[3];
    for (int t = 0; t < 3; ++t) {
      tier_box[t] = {std::numeric_limits<double>::max(),
                     std::numeric_limits<double>::max(),
                     std::numeric_limits<double>::lowest(),
                     std::numeric_limits<double>::lowest()};
    }
    for (const auto& kv : res.block_rects) {
      const unsigned r = static_cast<unsigned>((kv.first - 1u) / 20u) / kCols;
      if (r < 3u) {
        tier_box[r].t = std::min(tier_box[r].t, kv.second.t);
        tier_box[r].b = std::max(tier_box[r].b, kv.second.b);
      }
    }
    const double gap_01 = tier_box[1].t - tier_box[0].b;
    const double gap_12 = tier_box[2].t - tier_box[1].b;
    CHECK(gap_01 > gap_12 + 20.0);
  }
}

void TestTrackBChainContractionAndHubPortReassign() {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> eh;

  // 12 multi-port physical hubs with initially misplaced left-only pins,
  // linked by single & double-circuit 2-port branches (>= 8 chains).
  constexpr unsigned kHubs = 12;
  for (unsigned h = 0; h < kHubs; ++h) {
    const Id hid = static_cast<Id>(h + 1u);
    const unsigned slot = (h * 5u + 3u) % kHubs;
    const double ox = static_cast<double>(slot % 4u) * 320.0;
    const double oy = static_cast<double>(slot / 4u) * 260.0;
    std::vector<Pin> pins;
    for (unsigned p = 0; p < 6u; ++p) {
      pins.push_back({static_cast<Id>(100u + p), 0.0,
                      0.10 + 0.16 * static_cast<double>(p), kLeft});
    }
    blocks[hid] = {hid, {ox, oy, ox + 140.0, oy + 100.0}, std::move(pins)};
    BlockLayoutHint lh;
    lh.is_physical = true;
    lh.physical_domain = LayoutPhysicalDomain::kElectrical;
    lh.orientation_locked = true;
    lh.allow_port_side_reassign = true;
    hints[hid] = lh;
  }

  std::vector<std::pair<unsigned, unsigned>> hub_links = {
      {0, 1}, {0, 1}, {1, 2}, {2, 3}, {3, 7}, {7, 11}, {11, 10}, {10, 9},
      {9, 8}, {8, 4}, {4, 0}, {4, 5}, {5, 6}, {6, 7},  {1, 5},   {5, 9},
      {2, 6}, {6, 10},
  };
  std::vector<unsigned> used_pins(kHubs, 0);
  Id next_bid = 100;
  Id next_cid = 1;
  std::vector<std::pair<Id, Id>> double_circuit_branches;
  for (std::size_t li = 0; li < hub_links.size(); ++li) {
    const unsigned a = hub_links[li].first;
    const unsigned b = hub_links[li].second;
    const Id br_id = next_bid++;
    blocks[br_id] = {br_id,
                     {0.0, 0.0, 68.0, 28.0},
                     {{100, 0.0, 0.5, kLeft}, {101, 1.0, 0.5, kRight}}};
    BlockLayoutHint bh;
    bh.is_physical = true;
    bh.physical_domain = LayoutPhysicalDomain::kElectrical;
    bh.electrical_role = ElectricalRole::kTransmissionLine;
    bh.allowed_orientations_mask = 0x0Fu;
    hints[br_id] = bh;
    if (li == 0) {
      double_circuit_branches.emplace_back(br_id, static_cast<Id>(br_id + 1u));
    }

    const Id pa = static_cast<Id>(100u + used_pins[a]++);
    const Id pb = static_cast<Id>(100u + used_pins[b]++);
    conns[next_cid] = {next_cid, static_cast<Id>(a + 1u), pa, br_id, 100};
    eh[next_cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    ++next_cid;
    conns[next_cid] = {next_cid, br_id, 101, static_cast<Id>(b + 1u), pb};
    eh[next_cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    ++next_cid;
  }

  LayoutConfig cfg;
  cfg.enable_electrical_layout = true;
  cfg.enable_busbar_sld_layout = true;
  cfg.auto_rotate_physical_components = true;
  const LayoutResult res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
  CHECK(res.block_rects.size() == blocks.size());
  CHECK(res.fallback_route_conns.empty());
  CHECK(!res.block_updated_pins.empty());

  std::unordered_map<Id, Rect> rmap;
  for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
  VerifyNoBlockOverlap(res.block_rects);

  // Double-circuit parallel branches (0 <-> 1) must be separated in the
  // corridor rather than collapsed on top of each other.
  const Rect& br0 = rmap.at(double_circuit_branches[0].first);
  const Rect& br1 = rmap.at(double_circuit_branches[0].second);
  const double br_sep = std::hypot(
      0.5 * (br0.l + br0.r) - 0.5 * (br1.l + br1.r),
      0.5 * (br0.t + br0.b) - 0.5 * (br1.t + br1.b));
  CHECK(br_sep >= 40.0);

  // Hubs must reassign pins onto multiple sides rather than keeping all pins on Left.
  std::size_t non_left_pins = 0;
  for (const auto& kv : res.block_updated_pins) {
    if (kv.first >= 1 && kv.first <= kHubs) {
      std::array<std::vector<double>, 4> side_coords;
      for (const Pin& p : kv.second) {
        if ((p.dirs & kLeft) == 0) ++non_left_pins;
        int side = 3;
        double coord = p.x;
        if (p.dirs & kLeft) {
          side = 0;
          coord = p.y;
        } else if (p.dirs & kRight) {
          side = 1;
          coord = p.y;
        } else if (p.dirs & kUp) {
          side = 2;
          coord = p.x;
        }
        CHECK(coord >= 0.12 - 1e-6 && coord <= 0.88 + 1e-6);
        side_coords[static_cast<std::size_t>(side)].push_back(coord);
      }
      for (const auto& sc : side_coords) {
        if (sc.size() == 2) {
          for (double c : sc) {
            CHECK(c >= 0.25 - 1e-6 && c <= 0.75 + 1e-6);
          }
        }
      }
    } else {
      for (const Pin& p : kv.second) {
        if ((p.dirs & kLeft) == 0) ++non_left_pins;
      }
    }
  }
  CHECK(non_left_pins >= 12);

  double min_l = std::numeric_limits<double>::max();
  double min_t = std::numeric_limits<double>::max();
  double max_r = std::numeric_limits<double>::lowest();
  double max_b = std::numeric_limits<double>::lowest();
  for (const auto& kv : res.block_rects) {
    min_l = std::min(min_l, kv.second.l);
    min_t = std::min(min_t, kv.second.t);
    max_r = std::max(max_r, kv.second.r);
    max_b = std::max(max_b, kv.second.b);
  }
  const double aspect = (max_r - min_l) / std::max(1.0, max_b - min_t);
  CHECK(aspect >= 0.45 && aspect <= 2.1);
}

void TestElectricalTrackBSubstationChainAndPinCollinearSnap() {
  // Part A: Track B grid with >= 8 2-port line chains, >= 4 hubs, a 150x110
  // 2-pin double-circuit terminal station (with allow_port_side_reassign),
  // a 150x110 2-pin station without reassign (geometric guard), a degree-1
  // leaf station, and a reassignable rotatable node (must not be re-rotated).
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;

    auto add_sub = [&](Id id, double ox, double oy, unsigned pin_cnt,
                       bool allow_reassign, bool orient_locked) {
      std::vector<Pin> pins;
      for (unsigned p = 0; p < pin_cnt; ++p) {
        pins.push_back({static_cast<Id>(100u + p), 0.0,
                        0.1 + 0.1 * static_cast<double>(p), kLeft});
      }
      blocks[id] = {id, {ox, oy, ox + 150.0, oy + 110.0}, std::move(pins)};
      BlockLayoutHint lh;
      lh.is_physical = true;
      lh.physical_domain = LayoutPhysicalDomain::kElectrical;
      lh.orientation_locked = orient_locked;
      lh.allow_port_side_reassign = allow_reassign;
      if (!orient_locked) {
        lh.allowed_orientations_mask = 0x0Fu;
      }
      hints[id] = lh;
    };

    // Hubs 1..6 (multi-pin substations)
    add_sub(1, 0.0, 0.0, 8, true, true);
    add_sub(2, 360.0, 0.0, 8, true, true);
    add_sub(3, 720.0, 0.0, 8, true, true);
    add_sub(4, 0.0, 300.0, 8, true, true);
    add_sub(5, 360.0, 300.0, 8, true, true);
    // Hub 6 has allow_port_side_reassign=true AND orientation_locked=false to
    // verify OptimizePhysicalOrientations skips it and does not duplicate pins.
    add_sub(6, 720.0, 300.0, 8, true, false);

    // 7: 150x110 2-pin double-circuit terminal station (substation box).
    add_sub(7, 0.0, 600.0, 2, true, true);
    // 8: 150x110 2-pin box with allow_port_side_reassign=false (must NOT be
    // contracted as a chain node due to min(w,h) >= 64.0 geometric guard).
    add_sub(8, 360.0, 600.0, 2, false, true);
    // 9: 150x110 degree-1 leaf station (for Pass 2 single-axis collinear snap).
    add_sub(9, 720.0, 600.0, 1, true, true);

    std::unordered_map<Id, unsigned> next_pin;
    for (Id id = 1; id <= 9; ++id) next_pin[id] = 100u;

    Id next_bid = 200;
    Id next_cid = 1;
    auto link_via_line = [&](Id u, Id v) -> Id {
      const Id br = next_bid++;
      blocks[br] = {br,
                    {0.0, 0.0, 56.0, 16.0},
                    {{100, 0.0, 0.5, kLeft}, {101, 1.0, 0.5, kRight}}};
      BlockLayoutHint bh;
      bh.is_physical = true;
      bh.physical_domain = LayoutPhysicalDomain::kElectrical;
      bh.electrical_role = ElectricalRole::kTransmissionLine;
      bh.allowed_orientations_mask = 0x0Fu;
      hints[br] = bh;

      const Id pu = next_pin[u]++;
      const Id pv = next_pin[v]++;
      const Id c1 = next_cid++;
      const Id c2 = next_cid++;
      conns[c1] = {c1, u, pu, br, 100};
      conns[c2] = {c2, br, 101, v, pv};
      eh[c1] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
      eh[c2] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
      return br;
    };

    // Hub mesh links (>= 8 chains)
    link_via_line(1, 2);
    link_via_line(2, 3);
    link_via_line(4, 5);
    link_via_line(5, 6);
    link_via_line(1, 4);
    link_via_line(2, 5);
    link_via_line(3, 6);
    link_via_line(1, 5);
    link_via_line(2, 6);
    // 2-pin substation box 8 bridging 4 <-> 5 (must remain a hub, not chain)
    link_via_line(4, 8);
    link_via_line(8, 5);
    // Double-circuit lines between 5 and 2-pin terminal station 7
    const Id dc_a = link_via_line(5, 7);
    const Id dc_b = link_via_line(5, 7);
    // Degree-1 leaf station 9 attached to hub 3
    const Id leaf_line = link_via_line(3, 9);

    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);

    CHECK(res.block_rects.size() == blocks.size());
    CHECK(res.fallback_route_conns.empty());
    VerifyNoBlockOverlap(res.block_rects);

    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;

    // 1. 2-pin terminal station 7 must keep 150x110 size and parallel double
    // circuits dc_a / dc_b must stay well-separated.
    const Rect& r7 = rmap.at(7);
    CHECK(std::abs((r7.r - r7.l) - 150.0) < 1e-6);
    CHECK(std::abs((r7.b - r7.t) - 110.0) < 1e-6);
    const Rect& ra = rmap.at(dc_a);
    const Rect& rb = rmap.at(dc_b);
    const double dc_sep = std::hypot(
        0.5 * (ra.l + ra.r) - 0.5 * (rb.l + rb.r),
        0.5 * (ra.t + ra.b) - 0.5 * (rb.t + rb.b));
    CHECK(dc_sep >= 24.0);

    // Both pins of terminal station 7 should be reassigned onto the same side
    // facing hub 5.
    std::vector<Pin> pins7;
    for (const auto& kv : res.block_updated_pins) {
      if (kv.first == 7) pins7 = kv.second;
    }
    CHECK(pins7.size() == 2);
    CHECK(pins7[0].dirs == pins7[1].dirs);

    // 1b. 150x110 2-pin box 8 (allow_port_side_reassign=false) must keep its
    // 150x110 size unrotated and remain a hub (not contracted/distorted).
    const Rect& r8 = rmap.at(8);
    CHECK(std::abs((r8.r - r8.l) - 150.0) < 1e-6);
    CHECK(std::abs((r8.b - r8.t) - 110.0) < 1e-6);
    for (const auto& kv : res.block_quarter_turns) {
      CHECK(kv.first != 8);
    }
    for (const auto& kv : res.block_flipped_states) {
      CHECK(kv.first != 8);
    }
    std::size_t edges_to_8 = 0;
    for (const auto& rkv : res.layered_routes) {
      const Conn& c = conns.at(rkv.first);
      if (c.src == 8 || c.dst == 8) {
        CHECK(rkv.second.size() >= 2);
        ++edges_to_8;
      }
    }
    CHECK(edges_to_8 == 2);

    // 2. Hub 6 (allow_port_side_reassign=true) must NOT be rotated by
    // OptimizePhysicalOrientations, and block_updated_pins has unique block IDs.
    for (const auto& kv : res.block_quarter_turns) {
      CHECK(kv.first != 6);
    }
    for (const auto& kv : res.block_flipped_states) {
      CHECK(kv.first != 6);
    }
    std::unordered_set<Id> seen_updated_ids;
    for (const auto& kv : res.block_updated_pins) {
      CHECK(seen_updated_ids.insert(kv.first).second);
    }

    // 3. Leaf station 9 <-> leaf_line <-> hub 3 corridor should converge to
    // 0-bend straight segments via AlignLocalPinCorridors.
    std::size_t straight_leaf_edges = 0;
    for (const auto& rkv : res.layered_routes) {
      const Conn& c = conns.at(rkv.first);
      if (c.src == leaf_line || c.dst == leaf_line) {
        CHECK(rkv.second.size() == 2);
        ++straight_leaf_edges;
      }
    }
    CHECK(straight_leaf_edges == 2);
  }

  // Part B: L-corner outward alignment (u.R -> vertical line -> v.U) must
  // converge from a 3-bend C-hook to a 1-bend L + 0-bend straight line.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;

    // Locked source u on left (pin R at (150, 100)), locked sink v below-right
    // (pin U at (380, 320)), and a misaligned vertical 2-pin line at x=240.
    blocks[1] = {1, {0.0, 45.0, 150.0, 155.0}, {{100, 1.0, 0.5, kRight}}};
    blocks[2] = {2, {305.0, 320.0, 455.0, 430.0}, {{100, 0.5, 0.0, kUp}}};
    blocks[3] = {3,
                 {240.0, 160.0, 272.0, 236.0},
                 {{100, 0.5, 0.0, kUp}, {101, 0.5, 1.0, kDown}}};
    for (Id id = 1; id <= 3; ++id) {
      BlockLayoutHint lh;
      lh.is_physical = true;
      lh.physical_domain = LayoutPhysicalDomain::kElectrical;
      lh.locked = (id != 3);
      lh.orientation_locked = true;
      hints[id] = lh;
    }
    conns[1] = {1, 1, 100, 3, 100};
    conns[2] = {2, 3, 101, 2, 100};
    eh[1] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    eh[2] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};

    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = false;
    cfg.auto_rotate_physical_components = false;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.fallback_route_conns.empty());
    std::unordered_map<Id, std::vector<Point>> routes_by_id;
    for (const auto& kv : res.layered_routes) routes_by_id[kv.first] = kv.second;
    CHECK(routes_by_id.at(1).size() == 3);  // 1-bend L
    CHECK(routes_by_id.at(2).size() == 2);  // 0-bend straight
  }

  // Part C: Non-finite / oversized / inverted locked obstacle rects must be
  // guarded safely without SpatialGrid exceptions.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    blocks[1] = {1, {0.0, 45.0, 150.0, 155.0}, {{100, 1.0, 0.5, kRight}}};
    blocks[2] = {2, {400.0, 45.0, 550.0, 155.0}, {{100, 0.0, 0.5, kLeft}}};
    blocks[3] = {3,
                 {200.0, 130.0, 256.0, 146.0},
                 {{100, 0.0, 0.5, kLeft}, {101, 1.0, 0.5, kRight}}};
    // Locked block with huge coordinate (> 5e7) should be filtered safely.
    blocks[4] = {4, {1e9, 1e9, 1e9 + 50.0, 1e9 + 50.0}, {}};
    for (Id id = 1; id <= 4; ++id) {
      BlockLayoutHint lh;
      lh.is_physical = true;
      lh.physical_domain = LayoutPhysicalDomain::kElectrical;
      lh.locked = (id == 4);
      lh.orientation_locked = true;
      hints[id] = lh;
    }
    conns[1] = {1, 1, 100, 3, 100};
    conns[2] = {2, 3, 101, 2, 100};
    eh[1] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    eh[2] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};

    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = false;
    cfg.auto_rotate_physical_components = false;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.fallback_route_conns.empty());
  }
}

void TestElectricalTwoPinSameSideStaggerNoCollinearOverlap() {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> eh;

  // One top hub with 3 bottom-side pins (kDown) fanning out to 3 distinct
  // target blocks (all locked) whose pins require horizontal jogs, plus 2
  // parallel right-side departures from block 10 to block 11.
  blocks[1] = {1,
               {200.0, 40.0, 360.0, 150.0},
               {{100, 0.25, 1.0, kDown},
                {101, 0.50, 1.0, kDown},
                {102, 0.75, 1.0, kDown}}};
  blocks[2] = {2, {20.0, 260.0, 100.0, 300.0}, {{100, 0.5, 0.0, kUp}}};
  blocks[3] = {3, {240.0, 290.0, 320.0, 330.0}, {{100, 0.5, 0.0, kUp}}};
  blocks[4] = {4, {460.0, 260.0, 540.0, 300.0}, {{100, 0.5, 0.0, kUp}}};

  blocks[10] = {10,
                {640.0, 80.0, 780.0, 190.0},
                {{100, 1.0, 0.3, kRight}, {101, 1.0, 0.7, kRight}}};
  blocks[11] = {11,
                {920.0, 110.0, 1060.0, 220.0},
                {{100, 0.0, 0.3, kLeft}, {101, 0.0, 0.7, kLeft}}};

  for (Id id : {Id{1}, Id{2}, Id{3}, Id{4}, Id{10}, Id{11}}) {
    BlockLayoutHint lh;
    lh.is_physical = true;
    lh.physical_domain = LayoutPhysicalDomain::kElectrical;
    lh.locked = true;
    lh.orientation_locked = true;
    hints[id] = lh;
  }

  conns[1] = {1, 1, 100, 2, 100};
  conns[2] = {2, 1, 101, 3, 100};
  conns[3] = {3, 1, 102, 4, 100};
  conns[4] = {4, 10, 100, 11, 100};
  conns[5] = {5, 10, 101, 11, 101};
  for (Id cid = 1; cid <= 5; ++cid) {
    eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  }

  LayoutConfig cfg;
  cfg.enable_electrical_layout = true;
  cfg.enable_busbar_sld_layout = false;
  cfg.auto_rotate_physical_components = false;
  const LayoutResult res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, eh);

  CHECK(res.fallback_route_conns.empty());
  CHECK(res.layered_routes.size() == 5);

  struct Seg {
    Id cid;
    bool horiz;
    double fixed;
    double lo;
    double hi;
  };
  std::vector<Seg> segs;
  for (const auto& rkv : res.layered_routes) {
    const auto& pts = rkv.second;
    CHECK(pts.size() >= 2);
    for (std::size_t i = 1; i < pts.size(); ++i) {
      const double dx = std::abs(pts[i].x - pts[i - 1].x);
      const double dy = std::abs(pts[i].y - pts[i - 1].y);
      if (dy <= 1e-6 && dx > 1e-3) {
        segs.push_back({rkv.first, true, 0.5 * (pts[i].y + pts[i - 1].y),
                        std::min(pts[i].x, pts[i - 1].x),
                        std::max(pts[i].x, pts[i - 1].x)});
      } else if (dx <= 1e-6 && dy > 1e-3) {
        segs.push_back({rkv.first, false, 0.5 * (pts[i].x + pts[i - 1].x),
                        std::min(pts[i].y, pts[i - 1].y),
                        std::max(pts[i].y, pts[i - 1].y)});
      } else {
        CHECK(false);
      }
    }
  }

  for (std::size_t i = 0; i < segs.size(); ++i) {
    for (std::size_t j = i + 1; j < segs.size(); ++j) {
      if (segs[i].cid == segs[j].cid || segs[i].horiz != segs[j].horiz) {
        continue;
      }
      const bool collinear_overlap =
          std::abs(segs[i].fixed - segs[j].fixed) <= 0.5 &&
          std::min(segs[i].hi, segs[j].hi) - std::max(segs[i].lo, segs[j].lo) >
              1e-3;
      CHECK(!collinear_overlap);
    }
  }

  // Positive check: two edges belonging to the SAME equipotential net (sharing
  // terminal 20.100) are allowed to share collinear trunk segments without being
  // rejected by AcceptedOrthoWireIndex.
  {
    std::unordered_map<Id, Block> net_blocks;
    std::unordered_map<Id, Conn> net_conns;
    std::unordered_map<Id, BlockLayoutHint> net_hints;
    std::unordered_map<Id, EdgeLayoutHint> net_eh;
    net_blocks[20] = {20, {0.0, 40.0, 120.0, 120.0}, {{100, 1.0, 0.5, kRight}}};
    net_blocks[21] = {21, {240.0, 40.0, 360.0, 120.0}, {{100, 0.0, 0.5, kLeft}}};
    net_blocks[22] = {22, {240.0, 180.0, 360.0, 260.0}, {{100, 0.0, 0.5, kLeft}}};
    for (Id id : {Id{20}, Id{21}, Id{22}}) {
      BlockLayoutHint lh;
      lh.is_physical = true;
      lh.physical_domain = LayoutPhysicalDomain::kElectrical;
      lh.locked = true;
      lh.orientation_locked = true;
      net_hints[id] = lh;
    }
    net_conns[1] = {1, 20, 100, 21, 100};
    net_conns[2] = {2, 20, 100, 22, 100};
    net_eh[1] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    net_eh[2] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
    const LayoutResult net_res =
        ComputeElectricalLayout(net_blocks, net_conns, net_hints, cfg, net_eh);
    CHECK(net_res.fallback_route_conns.empty());
    CHECK(net_res.layered_routes.size() == 2);
    const auto& r0 = net_res.layered_routes[0].second;
    const auto& r1 = net_res.layered_routes[1].second;
    bool found_shared_collinear = false;
    for (std::size_t i = 1; i < r0.size() && !found_shared_collinear; ++i) {
      const bool h0 = std::abs(r0[i - 1].y - r0[i].y) <= 1e-6;
      const bool v0 = std::abs(r0[i - 1].x - r0[i].x) <= 1e-6;
      for (std::size_t j = 1; j < r1.size(); ++j) {
        const bool h1 = std::abs(r1[j - 1].y - r1[j].y) <= 1e-6;
        const bool v1 = std::abs(r1[j - 1].x - r1[j].x) <= 1e-6;
        if (h0 && h1 && std::abs(r0[i - 1].y - r1[j - 1].y) <= 0.5 &&
            std::min(std::max(r0[i - 1].x, r0[i].x),
                     std::max(r1[j - 1].x, r1[j].x)) -
                    std::max(std::min(r0[i - 1].x, r0[i].x),
                             std::min(r1[j - 1].x, r1[j].x)) >
                1e-3) {
          found_shared_collinear = true;
          break;
        }
        if (v0 && v1 && std::abs(r0[i - 1].x - r1[j - 1].x) <= 0.5 &&
            std::min(std::max(r0[i - 1].y, r0[i].y),
                     std::max(r1[j - 1].y, r1[j].y)) -
                    std::max(std::min(r0[i - 1].y, r0[i].y),
                             std::min(r1[j - 1].y, r1[j].y)) >
                1e-3) {
          found_shared_collinear = true;
          break;
        }
      }
    }
    CHECK(found_shared_collinear);
  }
}

void TestChannelNudgerSubClusterTightFallback() {
  Config cfg;
  cfg.buffer = 10.0;
  cfg.tight_clearance = 2.0;
  cfg.nudge_distance = 12.0;
  cfg.min_track_gap = 6.0;
  LocalOrthogonalRouter r(cfg);
  // Three parallel vertical segments in one cluster:
  // wires 101 (x=121) & 102 (x=121.5) over Y=[20, 62] form close_count=2 < m=3,
  // while wire 103 (x=128) spans Y=[20, 150].
  r.AddBlock({1, {0, 0, 40, 40}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({2, {0, 2, 40, 42}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({3, {0, 0, 40, 40}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({4, {220, 40, 260, 80}, {{1, 0.0, 0.5, kLeft}}});
  r.AddBlock({5, {220, 42, 260, 82}, {{1, 0.0, 0.5, kLeft}}});
  r.AddBlock({6, {220, 130, 260, 170}, {{1, 0.0, 0.5, kLeft}}});
  // Narrow corridor in Y=[0, 80]: X=[110, 132] -> buffer=10 gives [120, 122]
  // (span 2.0 >= 0.5 yet < min_track_gap=6.0); tight=2 gives [112, 130] (span 18).
  // Lower obstacle blk 12 at Y=[100, 160] leaves span<=6 for the full m=3 union
  // even with tight=2, forcing the sub-cluster check on {101, 102}.
  r.AddBlock({10, {80, 0, 110, 80}, {}});
  r.AddBlock({12, {119, 100, 122, 160}, {}});
  r.AddBlock({13, {132, 0, 162, 160}, {}});
  r.AddConnector({101, 1, 1, 4, 1});
  r.AddConnector({102, 2, 1, 5, 1});
  r.AddConnector({103, 3, 1, 6, 1});
  r.RouteAllParallel(1);

  auto make_route = [](std::vector<Point> pts) {
    Route rt;
    rt.status = Status::kValid;
    rt.points = std::move(pts);
    return rt;
  };
  r.RestoreRoute(101, make_route({{40, 20}, {121, 20}, {121, 60}, {220, 60}}));
  r.RestoreRoute(102, make_route({{40, 22}, {121.5, 22}, {121.5, 62}, {220, 62}}));
  r.RestoreRoute(103, make_route({{40, 20}, {128, 20}, {128, 150}, {220, 150}}));

  std::vector<std::vector<Id>> unseparable;
  (void)ChannelNudger::Nudge(&r, {101, 102, 103}, false, &unseparable);
  // With tight_clearance fallback on the sub-cluster, {101, 102} must NOT be
  // emitted as an unseparable sub-cluster.
  CHECK(unseparable.empty());
}

}  // namespace

void TestAsyncMoveUnknownConnDoesNotLivelock() {
  Config cfg;
  LocalOrthogonalRouter base(cfg);
  base.AddBlock({1, {0, 0, 80, 40}, {{1, 1.0, 0.5, kRight}}});
  base.AddBlock({2, {200, 0, 280, 40}, {{2, 0.0, 0.5, kLeft}}});
  base.AddConnector({10, 1, 1, 2, 2});
  AsyncLocalRouter router(std::move(base));
  router.Settle();

  // Pass a nonexistent connector id alongside a valid block move.
  router.Move({{2, {220, 0, 300, 40}}}, {999999});
  router.Settle();
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (router.NeedsPoll() && std::chrono::steady_clock::now() < deadline) {
    router.Poll(64);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  CHECK(!router.NeedsPoll());
  CHECK(router.PendingCount() == 0);
}

void TestRtlLayeredLayoutSwapsBoundaryPinFlags() {
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {0, 0, 80, 40}, {{1, 1.0, 0.5, kRight}}};
  blocks[2] = {2, {120, 0, 200, 40}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[3] = {3, {240, 0, 320, 40}, {{1, 0.0, 0.5, kLeft}}};
  std::unordered_map<Id, Conn> conns;
  conns[1] = {1, 1, 1, 2, 1};
  conns[2] = {2, 2, 2, 3, 1};

  std::unordered_map<Id, BlockLayoutHint> hints;
  hints[1].pin_to_right_boundary = true;
  hints[3].pin_to_left_boundary = true;

  LayoutConfig cfg;
  cfg.flow_right_to_left = true;
  const LayoutResult res = ComputeLayeredLayout(blocks, conns, hints, cfg);
  CHECK(!res.skipped_due_to_budget && !res.skipped_by_quality_gate);
  Rect r1{}, r3{};
  bool found1 = false, found3 = false;
  for (const auto& kv : res.block_rects) {
    if (kv.first == 1) { r1 = kv.second; found1 = true; }
    if (kv.first == 3) { r3 = kv.second; found3 = true; }
  }
  CHECK(found1 && found3);
  CHECK(r1.l > r3.r);
}

void TestGenerateTopologySmallNNoDivideByZero() {
  for (unsigned n = 0; n <= 5; ++n) {
    const Topology t = GenerateTopology(n);
    CHECK(t.blocks.size() == n);
    if (n < 2) {
      CHECK(t.conns.empty());
    } else {
      for (const Conn& c : t.conns) {
        CHECK(c.src < n && c.dst < n && c.src != c.dst);
      }
    }
  }
}


void TestSpatialGridUpdateOverflowBucket() {
  SpatialGrid<Id> grid(10.0);
  // 500x500 with cell_size=10 spans 51x51 = 2601 > 1024 cells -> overflow_.
  grid.Insert(1, {0.0, 0.0, 500.0, 500.0}, /*allow_overflow=*/true);
  CHECK(grid.Query({10.0, 10.0, 20.0, 20.0}) == std::vector<Id>{1});

  // Update while staying in overflow_.
  grid.Update(1, {100.0, 100.0, 600.0, 600.0}, /*allow_overflow=*/true);
  CHECK(grid.Query({10.0, 10.0, 20.0, 20.0}).empty());
  CHECK(grid.Query({550.0, 550.0, 560.0, 560.0}) == std::vector<Id>{1});

  // Shrink back from overflow_ into regular grid cells.
  grid.Update(1, {200.0, 200.0, 240.0, 240.0}, /*allow_overflow=*/true);
  CHECK(grid.Query({550.0, 550.0, 560.0, 560.0}).empty());
  CHECK(grid.Query({210.0, 210.0, 220.0, 220.0}) == std::vector<Id>{1});

  // Grow from regular grid cells back into overflow_.
  grid.Update(1, {0.0, 0.0, 500.0, 500.0}, /*allow_overflow=*/true);
  CHECK(grid.Query({480.0, 480.0, 490.0, 490.0}) == std::vector<Id>{1});
}

void TestAutoRouteConnectorsSnapshotConsistencyAcrossThreshold() {
  // Build 64 identical independent rows; compare AutoRouteConnectors on the
  // first 2 rows (< 64 serial path) vs all 64 rows (>= 64 parallel path).
  Config cfg;
  LocalOrthogonalRouter r_small(cfg);
  std::vector<Id> all_cids;
  all_cids.reserve(64);
  for (int i = 0; i < 64; ++i) {
    const double y = static_cast<double>(i) * 100.0;
    const Id src = static_cast<Id>(i * 3 + 1);
    const Id obs = static_cast<Id>(i * 3 + 2);
    const Id dst = static_cast<Id>(i * 3 + 3);
    r_small.AddBlock({src, {0.0, y, 40.0, y + 40.0}, {{1, 1.0, 0.3, kRight}, {2, 1.0, 0.7, kRight}}});
    r_small.AddBlock({obs, {120.0, y - 10.0, 160.0, y + 50.0}, {}});
    r_small.AddBlock({dst, {260.0, y, 300.0, y + 40.0}, {{1, 0.0, 0.3, kLeft}, {2, 0.0, 0.7, kLeft}}});
    const Id cid = static_cast<Id>(i + 1);
    r_small.AddConnector({cid, src, (i % 2 == 0) ? 1u : 2u, dst, (i % 2 == 0) ? 1u : 2u});
    all_cids.push_back(cid);
  }
  LocalOrthogonalRouter r_large = r_small.Clone();
  std::vector<Id> small_cids(all_cids.begin(), all_cids.begin() + 10);
  r_small.AutoRouteConnectors(small_cids);
  r_large.AutoRouteConnectors(all_cids);
  for (Id cid : small_cids) {
    CHECK(r_small.route(cid).status == Status::kValid);
    CHECK(r_large.route(cid).status == Status::kValid);
    CHECK(r_small.route(cid).points == r_large.route(cid).points);
  }
}

void TestExportRegionToSvgDeterministicOrder() {
  Config cfg;
  LocalOrthogonalRouter r(cfg);
  r.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
  r.AddBlock({2, {200.0, 0.0, 240.0, 40.0}, {{1, 0.0, 0.5, kLeft}}});
  for (Id cid : {30u, 10u, 20u}) {
    r.AddConnector({cid, 1, 1, 2, 1});
  }
  r.AutoRouteConnectors({30u, 10u, 20u});
  const auto svg_path =
      std::filesystem::temp_directory_path() / "localroute_svg_det_test.svg";
  r.ExportRegionToSvg(svg_path.u8string(), {-50.0, -50.0, 300.0, 100.0}, {});
  std::string content;
  {
    std::ifstream ifs(svg_path);
    content.assign((std::istreambuf_iterator<char>(ifs)),
                   std::istreambuf_iterator<char>());
  }
  std::filesystem::remove(svg_path);
  const std::size_t p10 = content.find("data-id='10'");
  const std::size_t p20 = content.find("data-id='20'");
  const std::size_t p30 = content.find("data-id='30'");
  CHECK(p10 != std::string::npos && p20 != std::string::npos &&
        p30 != std::string::npos);
  CHECK(p10 < p20 && p20 < p30);
}


void TestAsyncWorkerExceptionConsumedAndRecovers() {
  struct FlakySolver final : public LocalRouteSolver {
    const char* name() const override { return "flaky"; }
    std::vector<Point> Solve(const Request& r) const override {
      if (calls_.fetch_add(1) == 0) {
        throw std::runtime_error("transient solver failure");
      }
      return inner_->Solve(r);
    }
    mutable std::atomic<int> calls_{0};
    std::shared_ptr<const LocalRouteSolver> inner_ =
        LazyHananAStarSolver();
  };

  Config cfg;
  cfg.fast_paths = false;
  auto solver = std::make_shared<FlakySolver>();
  LocalOrthogonalRouter base(cfg, solver);
  base.AddBlock({1, {0.0, 0.0, 40.0, 40.0}, {{1, 1.0, 0.5, kRight}}});
  base.AddBlock({2, {200.0, 0.0, 240.0, 40.0}, {{1, 0.0, 0.5, kLeft}}});
  base.AddConnector({10, 1, 1, 2, 1});
  AsyncLocalRouter router(std::move(base));

  // Trigger a wave that throws once inside the worker.
  router.Move({{2, {220.0, 0.0, 260.0, 40.0}}});
  bool caught = false;
  const auto deadline1 =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (std::chrono::steady_clock::now() < deadline1) {
    try {
      router.Poll(64);
    } catch (const std::runtime_error& e) {
      CHECK(std::string(e.what()) == "transient solver failure");
      caught = true;
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  CHECK(caught);

  // Exception must be consumed on first Poll: second Poll must not rethrow.
  router.Poll(64);
  CHECK(!router.NeedsPoll());

  // Worker must still be alive and handle a subsequent Move cleanly.
  router.Move({{2, {240.0, 0.0, 280.0, 40.0}}});
  const auto deadline2 =
      std::chrono::steady_clock::now() + std::chrono::seconds(2);
  while (router.NeedsPoll() && std::chrono::steady_clock::now() < deadline2) {
    router.Poll(64);
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  CHECK(!router.NeedsPoll());
  CHECK(router.view().route(10).status == Status::kValid);
}


void TestAsyncParallelColdStartValidAndDeterministic() {
  Topology top = GenerateTopology(60);  // 120 conns -> exercises chunked parallel path
  Config cfg;
  cfg.enable_channel_nudging = false;
  auto run_once = [&]() {
    LocalOrthogonalRouter base(cfg);
    for (const auto& b : top.blocks) base.AddBlock(b);
    for (const auto& c : top.conns) base.AddConnector(c);
    AsyncLocalRouter ar(std::move(base));
    ar.StartAll();
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (ar.NeedsPoll() && std::chrono::steady_clock::now() < deadline) {
      ar.Poll(128);
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    CHECK(!ar.NeedsPoll());
    std::vector<std::pair<Id, std::vector<Point>>> out;
    out.reserve(top.conns.size());
    for (const auto& c : top.conns) {
      const Route& r = ar.view().route(c.id);
      CHECK(r.status == Status::kValid);
      out.emplace_back(c.id, r.points);
    }
    return out;
  };
  const auto run1 = run_once();
  const auto run2 = run_once();
  CHECK(run1 == run2);
}

}  // namespace localroute

int main(int argc, char** argv) {
  const std::pair<std::string, void (*)()> kCases[] = {
      {"SpatialGridBasic", localroute::TestGrid},
      {"DirtyOnlyNoRerouteOnOverlap", localroute::TestDirty},
      {"LocalObstacleAvoidance", localroute::TestAvoid},
      {"AdaptiveWindowExpansion", localroute::TestExpansion},
      {"OverlappingBlocksFallback", localroute::TestOverlap},
      {"ParallelColdStartDeterminism", localroute::TestParallel},
      {"FastReuseAndNoThirdPartyReroute",
       localroute::TestFastReuseAndNoThirdPartyReroute},
      {"AsyncDiscardsStaleResults", localroute::TestAsyncRouting},
      {"LazyHananAStarBoundaryCases", localroute::TestBoundaryCases},
      {"ChannelNudgingParallelBundle",
       localroute::TestChannelNudgingParallelBundle},
      {"ChannelNudgingCascadeAndNoHook",
       localroute::TestChannelNudgingCascadeAndNoHook},
      {"NarrowGapObstacleAvoidance", localroute::TestNarrowGapAvoidance},
      {"SolderJointDetection", localroute::TestSolderJointDetection},
      {"ManualSegmentDragAndPreserve",
       localroute::TestManualSegmentDragAndPreserve},
      {"AutoRouteSelectedLines", localroute::TestAutoRouteSelectedLines},
      {"WireCongestionSoftPenalty", localroute::TestWireCongestionSoftPenalty},
      {"UpdateBlockPinsPreservesValidWires",
       localroute::TestUpdateBlockPinsPreservesValidWires},
      {"AsyncIncrementalTopoFifoOrder",
       localroute::TestAsyncIncrementalTopoFifoOrder},
      {"AsyncSelectiveMoveKeepsInternalRouteRigid",
       localroute::TestAsyncSelectiveMoveKeepsInternalRouteRigid},
      {"AsyncViewportPriorityNudge",
       localroute::TestAsyncViewportPriorityNudge},
      {"SharedTrunkSegmentDragNoNeighborPush",
       localroute::TestSharedTrunkSegmentDragNoNeighborPush},
      {"ChannelNudgingElasticSpacing",
       localroute::TestChannelNudgingElasticSpacing},
      {"RouteStateMachineAndNudgeShrink",
       localroute::TestRouteStateMachineAndNudgeShrink},
      {"AsyncRestorePendingRouteConverges",
       localroute::TestAsyncRestorePendingRouteConverges},
      {"AsyncLargeBatchZeroDisturbance",
       localroute::TestAsyncLargeBatchZeroDisturbance},
      {"AsyncNudgeSyncBackAndPriorityRace",
       localroute::TestAsyncNudgeSyncBackAndPriorityRace},
      {"SameBlockSelfLoopWithBuffer",
       localroute::TestSameBlockSelfLoopWithBuffer},
      {"ExportRegionToSvgUtf8Path", localroute::TestExportRegionToSvgUtf8Path},
      {"RestoreRouteEndpointValidation",
       localroute::TestRestoreRouteEndpointValidation},
      {"SpatialGridCrossRegionDuplicateCheck",
       localroute::TestSpatialGridCrossRegionDuplicateCheck},
      {"NarrowGapThirdPartyMonotonic",
       localroute::TestNarrowGapThirdPartyMonotonic},
      {"ManualLPatchNoFoldBack", localroute::TestManualLPatchNoFoldBack},
      {"MoveSegmentRejectsPending", localroute::TestMoveSegmentRejectsPending},
      {"ManualDragEdgeCases", localroute::TestManualDragEdgeCases},
      {"GeometryDefenseCases", localroute::TestGeometryDefenseCases},
      {"ChannelNudgingHorizontalAxis",
       localroute::TestChannelNudgingHorizontalAxis},
      {"ChannelNudgingMultiClusterSimplify",
       localroute::TestChannelNudgingMultiClusterSimplify},
      {"ChannelNudgingRollbackSafety",
       localroute::TestChannelNudgingRollbackSafety},
      {"ChannelNudgingBalancedCrossingSafety",
       localroute::TestChannelNudgingBalancedCrossingSafety},
      {"ChannelNudgingLargeBatchAndBandBoundary",
       localroute::TestChannelNudgingLargeBatchAndBandBoundary},
      {"AsyncStaleReadyKeepsManualRoute",
       localroute::TestAsyncStaleReadyKeepsManualRoute},
      {"AsyncTailNudgeNoStall", localroute::TestAsyncTailNudgeNoStall},
      {"AsyncRemovePinAndException",
       localroute::TestAsyncRemovePinAndException},
      {"AutoRouteKeepsNeighborsUntouched",
       localroute::TestAutoRouteKeepsNeighborsUntouched},
      {"PinStubLeadInAndGracefulFallback",
       localroute::TestPinStubLeadInAndGracefulFallback},
      {"MinDstStubArrowClearance", localroute::TestMinDstStubArrowClearance},
      {"TightCorridorNudgeAndDetour",
       localroute::TestTightCorridorNudgeAndDetour},
      {"LayeredLayoutFeedbackAndFlipped",
       localroute::TestLayeredLayoutFeedbackAndFlipped},
      {"LayeredLayoutSourcePullAndLeftPin",
       localroute::TestLayeredLayoutSourcePullAndLeftPin},
      {"LayeredLayoutSelfLoopAndLocked",
       localroute::TestLayeredLayoutSelfLoopAndLocked},
      {"LayeredLayoutUniqueNetKeyCorridor",
       localroute::TestLayeredLayoutUniqueNetKeyCorridor},
      {"LayeredLayoutPortCrossingReduction",
       localroute::TestLayeredLayoutPortCrossingReduction},
      {"LayeredLayoutAreaGroupingAndFallback",
       localroute::TestLayeredLayoutAreaGroupingAndFallback},
      {"LayeredLayoutDeterminismAndBudget",
       localroute::TestLayeredLayoutDeterminismAndBudget},
      {"RouteAllResetAndAsyncLayoutBatch",
       localroute::TestRouteAllResetAndAsyncLayoutBatch},
      {"LayeredLayoutSharedNetDummiesAndGlobalBus",
       localroute::TestLayeredLayoutSharedNetDummiesAndGlobalBus},
      {"LayeredLayoutCorridorRoutingZeroCollision",
       localroute::TestLayeredLayoutCorridorRoutingZeroCollision},
      {"LayeredLayoutScale10kCorridorSpeed",
       localroute::TestLayeredLayoutScale10kCorridorSpeed},
      {"AsyncLayeredLayoutZeroCloneAndUndo",
       localroute::TestAsyncLayeredLayoutZeroCloneAndUndo},
      {"LayeredLayoutNetworkSimplexAuxChains",
       localroute::TestLayeredLayoutNetworkSimplexAuxChains},
      {"LayeredLayoutBrandesKopfStraightTrunk",
       localroute::TestLayeredLayoutBrandesKopfStraightTrunk},
      {"LayeredLayoutFeedbackFlipAndCoupledGuard",
       localroute::TestLayeredLayoutFeedbackFlipAndCoupledGuard},
      {"LayeredLayoutNorthSouthPortsAndMentalMap",
       localroute::TestLayeredLayoutNorthSouthPortsAndMentalMap},
      {"LayeredLayoutFixedObstacleTwoTier",
       localroute::TestLayeredLayoutFixedObstacleTwoTier},
      {"LayeredLayoutNestedAreasAndEdgeLabels",
       localroute::TestLayeredLayoutNestedAreasAndEdgeLabels},
      {"LayeredLayoutQualityGate",
       localroute::TestLayeredLayoutQualityGate},
      {"ControlSystemTopologyWiringAndAutoArrange",
       localroute::TestControlSystemTopologyWiringAndAutoArrange},
      {"LayeredLayoutDeepNestedAreaFlatten",
       localroute::TestLayeredLayoutDeepNestedAreaFlatten},
      {"LayeredLayoutStrictWeakOrderingAndIdCollision",
       localroute::TestLayeredLayoutStrictWeakOrderingAndIdCollision},
      {"LayeredLayoutSerialFeedbackAndEdgeCases",
       localroute::TestLayeredLayoutSerialFeedbackAndEdgeCases},
      {"AsyncLayoutBatchContracts", localroute::TestAsyncLayoutBatchContracts},
      {"LayeredLayoutCorridorHcgAndNsPorts",
       localroute::TestLayeredLayoutCorridorHcgAndNsPorts},
      {"ElectricalAutoLayoutPureControlZeroRegression",
       localroute::TestElectricalAutoLayoutPureControlZeroRegression},
      {"ElectricalEquipotentialNetUnionFindAndRailDetection",
       localroute::TestElectricalEquipotentialNetUnionFindAndRailDetection},
      {"ElectricalHvwRsmtStaggeredThreeWayTJunctions",
       localroute::TestElectricalHvwRsmtStaggeredThreeWayTJunctions},
      {"ElectricalObstacleFallbackAndRouteMethodCommit",
       localroute::TestElectricalObstacleFallbackAndRouteMethodCommit},
      {"ElectricalMultiPhysicsDomainGuardrail",
       localroute::TestElectricalMultiPhysicsDomainGuardrail},
      {"ElectricalHybridLayoutPerEdgeRouteMethodAndNoPhysicalFlip",
       localroute::TestElectricalHybridLayoutPerEdgeRouteMethodAndNoPhysicalFlip},
      {"ElectricalShortArmStaggeredTAndSelfIntersectionReject",
       localroute::TestElectricalShortArmStaggeredTAndSelfIntersectionReject},
      {"ElectricalAllLockedSelfLoopAndLargeFanoutFallback",
       localroute::TestElectricalAllLockedSelfLoopAndLargeFanoutFallback},
      {"ElectricalThermalAndTwoPhaseDomainIsolation",
       localroute::TestElectricalThermalAndTwoPhaseDomainIsolation},
      {"ElectricalPhaseE1BoostConverterLadder",
       localroute::TestElectricalPhaseE1BoostConverterLadder},
      {"ElectricalPhaseE1IsolationIslandAndHBridge",
       localroute::TestElectricalPhaseE1IsolationIslandAndHBridge},
      {"ElectricalPhaseE1Scale5kPivotStressPerformance",
       localroute::TestElectricalPhaseE1Scale5kPivotStressPerformance},
      {"ElectricalPhaseE1OrientationOptimization8State",
       localroute::TestElectricalPhaseE1OrientationOptimization8State},
      {"ElectricalPhaseE1NonElectricalTrackBIsolation",
       localroute::TestElectricalPhaseE1NonElectricalTrackBIsolation},
      {"ElectricalPhaseE1PaddedOverlapAndLargeCoords",
       localroute::TestElectricalPhaseE1PaddedOverlapAndLargeCoords},
      {"LayeredLayoutRtlMirrorAndLtrZeroRegression",
       localroute::TestLayeredLayoutRtlMirrorAndLtrZeroRegression},
      {"HybridLayoutClosedLoopRtlAndCorridor",
       localroute::TestHybridLayoutClosedLoopRtlAndCorridor},
      {"HybridLayoutOpenLoopBoostExcitationDocking",
       localroute::TestHybridLayoutOpenLoopBoostExcitationDocking},
      {"ElectricalThreePhaseBundleOrderPreserving",
       localroute::TestElectricalThreePhaseBundleOrderPreserving},
      {"AutoLayoutEndToEndNetlistInvariance",
       localroute::TestAutoLayoutEndToEndNetlistInvariance},
      {"HybridLayoutNestedAreaAndLockedBlocksAvoidance",
       localroute::TestHybridLayoutNestedAreaAndLockedBlocksAvoidance},
      {"HybridLayoutDenseCrossDomainCorridorNoCollinearOverlap",
       localroute::TestHybridLayoutDenseCrossDomainCorridorNoCollinearOverlap},
      {"ElectricalBoostVerticalShuntSourceAndHybridDocking",
       localroute::TestElectricalBoostVerticalShuntSourceAndHybridDocking},
      {"ElectricalEquipotentialSolderJoints",
       localroute::TestElectricalEquipotentialSolderJoints},
      {"HybridDockingAvoidsPhysicalBusAndBfsReachableRtl",
       localroute::TestHybridDockingAvoidsPhysicalBusAndBfsReachableRtl},
      {"ChannelNudgerPhysicalEquipotentialNetSharedBus",
       localroute::TestChannelNudgerPhysicalEquipotentialNetSharedBus},
      {"ElectricalBoostNoGndSymmetricShuntsAndLabelClearance",
       localroute::TestElectricalBoostNoGndSymmetricShuntsAndLabelClearance},
      {"LayeredLayoutFeedbackChainStraightAlignment",
       localroute::TestLayeredLayoutFeedbackChainStraightAlignment},
      {"BusbarSldIeee9BusWithFault",
       localroute::TestBusbarSldIeee9BusWithFault},
      {"BusbarSldAcyclicTreeNetwork",
       localroute::TestBusbarSldAcyclicTreeNetwork},
      {"BusbarSldFourNodeCycleAndDoubleCircuit",
       localroute::TestBusbarSldFourNodeCycleAndDoubleCircuit},
      {"BusbarSldExceedsMaxBusesFallback",
       localroute::TestBusbarSldExceedsMaxBusesFallback},
      {"BusbarSldContractsResizeSlideLock",
       localroute::TestBusbarSldContractsResizeSlideLock},
      {"BusbarSldHybridControlLoop",
       localroute::TestBusbarSldHybridControlLoop},
      {"BusbarSldSubstation32Bay",
       localroute::TestBusbarSldSubstation32Bay},
      {"BusbarSldDoubleBusbarWithCoupler",
       localroute::TestBusbarSldDoubleBusbarWithCoupler},
      {"BusbarSldMode2NegativeGuards",
       localroute::TestBusbarSldMode2NegativeGuards},
      {"BusbarSldMode2ContractsAndMultiTap",
       localroute::TestBusbarSldMode2ContractsAndMultiTap},
      {"BusbarSldProvincialGrid3kAnd5kPerformance",
       localroute::TestBusbarSldProvincialGrid3kAnd5kPerformance},
      {"BusbarSldHybridExciterGovernorProtection",
       localroute::TestBusbarSldHybridExciterGovernorProtection},
      {"VpscMinOverlapAxisAspectRatio",
       localroute::TestVpscMinOverlapAxisAspectRatio},
      {"SolveOneCappedWindowEarlyExitAndPass3",
       localroute::TestSolveOneCappedWindowEarlyExitAndPass3},
      {"AutoRouteConnectorsParallelDeterministic",
       localroute::TestAutoRouteConnectorsParallelDeterministic},
      {"BusbarSldMode2IsolationBarrierAndMode3VoltageTiering",
       localroute::TestBusbarSldMode2IsolationBarrierAndMode3VoltageTiering},
      {"Mode3GeneralTopologiesDigCola",
       localroute::TestMode3GeneralTopologiesDigCola},
      {"TrackBChainContractionAndHubPortReassign",
       localroute::TestTrackBChainContractionAndHubPortReassign},
      {"ElectricalTrackBSubstationChainAndPinCollinearSnap",
       localroute::TestElectricalTrackBSubstationChainAndPinCollinearSnap},
      {"ElectricalTwoPinSameSideStaggerNoCollinearOverlap",
       localroute::TestElectricalTwoPinSameSideStaggerNoCollinearOverlap},
      {"ChannelNudgerSubClusterTightFallback",
       localroute::TestChannelNudgerSubClusterTightFallback},
      {"AsyncMoveUnknownConnDoesNotLivelock",
       localroute::TestAsyncMoveUnknownConnDoesNotLivelock},
      {"RtlLayeredLayoutSwapsBoundaryPinFlags",
       localroute::TestRtlLayeredLayoutSwapsBoundaryPinFlags},
      {"GenerateTopologySmallNNoDivideByZero",
       localroute::TestGenerateTopologySmallNNoDivideByZero},
      {"SpatialGridUpdateOverflowBucket",
       localroute::TestSpatialGridUpdateOverflowBucket},
      {"AutoRouteConnectorsSnapshotConsistencyAcrossThreshold",
       localroute::TestAutoRouteConnectorsSnapshotConsistencyAcrossThreshold},
      {"ExportRegionToSvgDeterministicOrder",
       localroute::TestExportRegionToSvgDeterministicOrder},
      {"AsyncWorkerExceptionConsumedAndRecovers",
       localroute::TestAsyncWorkerExceptionConsumedAndRecovers},
      {"AsyncParallelColdStartValidAndDeterministic",
       localroute::TestAsyncParallelColdStartValidAndDeterministic},
  };
  try {
    for (const auto& t : kCases) {
      if (argc == 1 || t.first == argv[1]) {
        t.second();
        std::cout << t.first << " PASS\n";
        if (argc > 1) {
          return 0;
        }
      }
    }
    return argc == 1 ? 0 : 2;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
