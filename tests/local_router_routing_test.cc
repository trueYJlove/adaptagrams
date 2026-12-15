// L0 local orthogonal routing, spatial grid, channel nudger, and async tests.
// Covers obstacle avoidance, adaptive windows, nudging, and async churn safety.
// See docs/guide/15_testing_and_benchmarks.md

#include <atomic>
#include <limits>

#include "local_router_test_helpers.h"

namespace localroute {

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

void TestAsyncLayoutValidationAtomicity() {
  using namespace std::chrono_literals;
  for (bool layered : {false, true}) {
    for (int bad = 0; bad <= 3; ++bad) {
      LocalOrthogonalRouter init;
      AddPair(&init);
      init.AddBlock(MakeBlock(3, {0, 100, 40, 140}));
      init.AddConnector({2, 3, 1, 2, 2});
      init.RouteAllParallel(1);
      const auto before = init.route(1).points;
      AsyncLocalRouter router(std::move(init));
      std::vector<std::pair<Id, std::vector<Pin>>> pins = {
          {1, {{1, 1.0, 0.75, kRight}}},
          {3, {{2, 0.0, 0.5, kLeft}}},  // Would delete connector 2.
          {2, {{2, 0.0, 0.5, kLeft}}}};
      std::vector<std::pair<Id, Rect>> moves{{1, {500, 0, 540, 40}}};
      if (bad < 3) {
        pins[bad].second.front().dirs = 0;
      } else {
        // Even a superseded move must be checked before any pin is applied.
        moves.insert(moves.begin(), {3, {100, 0, 30, 40}});
        moves.push_back({3, {0, 100, 40, 140}});
      }
      bool caught = false;
      try {
        if (layered) {
          router.ApplyLayeredLayoutAndFallback(moves, pins, {}, {1});
        } else {
          router.ApplyLayoutBatch(moves, pins, {});
        }
      } catch (const std::invalid_argument&) {
        caught = true;
      }
      CHECK(caught && !router.NeedsPoll());
      CHECK(router.view().block(1).pins.front().y == 0.5);
      CHECK(router.view().QueryBlocks({0, 0, 40, 40}) == std::vector<Id>{1});
      CHECK(router.view().all_conns().count(2));
      CHECK(router.view().route(1).points == before);
      router.StartAll();
      auto drain = [&]() {
        const auto end = std::chrono::steady_clock::now() + 5s;
        while (router.NeedsPoll() && std::chrono::steady_clock::now() < end) {
          router.Poll();
          std::this_thread::sleep_for(1ms);
        }
        CHECK(!router.NeedsPoll() && router.PendingCount() == 0);
        CHECK(router.view().route(1).status == Status::kValid);
        CHECK(router.view().route(2).status == Status::kValid);
      };
      drain();
      CHECK(router.view().route(1).points.front().y == 20);
      router.ApplyLayoutBatch({{1, {0, 10, 40, 50}}},
                              {{1, {{1, 1.0, 0.75, kRight}}}}, {});
      drain();
      CHECK(router.view().route(1).points.front().y == 40);
    }
  }
}

void TestAutoRouteExceptionRollback() {
  class SelectiveFailure final : public LocalRouteSolver {
   public:
    const char* name() const override { return "selective failure"; }
    std::vector<Point> Solve(const Request& request) const override {
      if (request.conn.id == fail_id) throw std::runtime_error("test failure");
      return LazyHananAStarSolver()->Solve(request);
    }
    Id fail_id = 0;
  };
  for (Id count : {1u, 63u, 64u, 65u}) {
    Config cfg;
    cfg.fast_paths = false;
    cfg.enable_channel_nudging = false;
    auto solver = std::make_shared<SelectiveFailure>();
    LocalOrthogonalRouter router(cfg, solver);
    AddPair(&router);
    std::vector<Id> ids;
    for (Id id = 1; id <= count; ++id) {
      if (id != 1) router.AddConnector({id, 1, 1, 2, 2});
      ids.push_back(id);
    }
    router.RouteAllParallel(1);
    for (Id id : ids) {
      Route route = router.route(id);
      route.user_modified = true;
      router.RestoreRoute(id, std::move(route));
    }
    router.MarkConnector(count);
    const auto before = router.all_routes();
    solver->fail_id = (count + 1) / 2;
    for (bool reset : {false, true}) {
      bool caught = false;
      try {
        if (reset) {
          router.RouteAllParallel(2, true);
        } else {
          router.AutoRouteConnectors(ids);
        }
      } catch (const std::runtime_error&) {
        caught = true;
      }
      CHECK(caught);
      for (Id id : ids) {
        const auto& current = router.route(id);
        CHECK(current.user_modified);
        CHECK(current.points == before.at(id).points);
        CHECK(current.status == before.at(id).status);
        CHECK(current.method == before.at(id).method);
      }
    }
    solver->fail_id = 0;
    CHECK(router.RerouteAffected({}) == std::vector<Id>{count});
    CHECK(router.AutoRouteConnectors(ids) == ids);
    for (Id id : ids) {
      CHECK(!router.route(id).user_modified);
      CHECK(router.route(id).status == Status::kValid);
    }
  }

  // The fallback solver runs after topology changes and layered publication.
  // A throw must also restore the model that those operations modified.
  Config cfg;
  cfg.fast_paths = false;
  auto solver = std::make_shared<SelectiveFailure>();
  LocalOrthogonalRouter init(cfg, solver);
  AddPair(&init);
  init.AddBlock(MakeBlock(3, {0, 100, 40, 140}));
  init.AddConnector({2, 3, 1, 2, 2});
  init.SetEquipotentialNetIds({{1, 9}, {2, 9}});
  init.RouteAllParallel(1);
  const auto before = init.all_routes();
  const auto adjacent = init.adjacent_conns(2);
  AsyncLocalRouter async(std::move(init));
  solver->fail_id = 1;
  bool caught = false;
  try {
    async.ApplyLayeredLayoutAndFallback({{1, {-400, 0, -360, 40}}}, {{3, {}}},
                                        {}, {1});
  } catch (const std::runtime_error&) {
    caught = true;
  }
  CHECK(caught && !async.NeedsPoll());
  CHECK(async.view().adjacent_conns(2) == adjacent);
  CHECK(async.view().QueryBlocks({0, 0, 40, 40}) == std::vector<Id>{1});
  CHECK(async.view().equipotential_net_ids().at(2) == 9);
  CHECK(async.view().all_conns().count(2));
  CHECK(async.view().route(2).points == before.at(2).points);
  CHECK(async.view().route(1).status == before.at(1).status);
  solver->fail_id = 0;
  CHECK(async.AutoRouteConnectors({2}) == std::vector<Id>{2});
}

void TestGridAndSegmentBoundaries() {
  SpatialGridIndex grid(1);
  const Rect large{0, 0, 100, 100};
  const Rect bad{1, 0, 0, 1};
  auto check_invalid = [&](const std::vector<Rect>& areas) {
    bool caught = false;
    try {
      (void)grid.QueryUnion(areas);
    } catch (const std::invalid_argument&) {
      caught = true;
    }
    CHECK(caught);
  };
  CHECK(grid.QueryUnion({}).empty());
  check_invalid({bad});
  check_invalid({large, bad});
  grid.Insert(1, large, true);
  grid.Insert(2, {20, 20, 21, 21});
  check_invalid({large, bad});
  check_invalid({bad, large});
  CHECK((grid.QueryUnion({large, {0, 0, 1, 1}}) == std::vector<Id>{1, 2}));
  LocalOrthogonalRouter router;
  AddPair(&router);
  router.RouteAllParallel(1);
  const auto points = router.route(1).points;
  CHECK(!router.MoveRouteSegment(1, points.size() - 1, 30));
  CHECK(
      !router.MoveRouteSegment(1, std::numeric_limits<std::size_t>::max(), 30));
  CHECK(router.route(1).points == points);
}

void TestStubLengthBounds() {
  LocalOrthogonalRouter router;
  router.set_stub_lengths(10000, 0);
  for (double bad : {-1.0, 10001.0, std::numeric_limits<double>::infinity(),
                     std::numeric_limits<double>::quiet_NaN()}) {
    for (bool source : {false, true}) {
      Config cfg;
      (source ? cfg.pin_stub : cfg.min_dst_stub) = bad;
      bool caught = false;
      try {
        router.set_stub_lengths(cfg.pin_stub, cfg.min_dst_stub);
      } catch (const std::invalid_argument&) {
        caught = true;
      }
      CHECK(caught);
      CHECK(router.config().pin_stub == 10000);
      CHECK(router.config().min_dst_stub == 0);
      caught = false;
      try {
        LocalOrthogonalRouter invalid(cfg);
      } catch (const std::invalid_argument&) {
        caught = true;
      }
      CHECK(caught);
    }
  }
}

void TestSpatialGridBasic() {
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

void TestDirtyOnlyNoRerouteOnOverlap() {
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

void TestLocalObstacleAvoidance() {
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

void TestAdaptiveWindowExpansion() {
  Config cfg;
  cfg.buffer = 4;
  cfg.padding = 10;
  cfg.fast_paths = false;
  cfg.budget = 3;
  cfg.profile = true;
  auto s = std::make_shared<WallSolver>();
  LocalOrthogonalRouter r(cfg, s);
  AddPair(&r);
  r.AddBlock(MakeBlock(8, {75, 26, 85, 34}));
  r.AddBlock(MakeBlock(9, {110, -65, 125, 35}));
  r.RouteAllParallel(1);
  const auto a = r.route(1);
  CHECK(a.status == Status::kValid);
  CHECK(a.retries == 1 && a.calls == 2 && a.window == 3);
  CHECK(a.profile.collision_attempts == 1 && a.profile.capped_attempts == 2);
  cfg.budget = 2;
  LocalOrthogonalRouter limited(cfg, s);
  AddPair(&limited);
  limited.AddBlock(MakeBlock(9, {110, -65, 125, 35}));
  limited.RouteAllParallel(1);
  const auto& fallback = limited.route(1);
  CHECK(fallback.status == Status::kDisplayOnly);
  CHECK(fallback.outcome == Outcome::kObstacleBudget);
  CHECK(fallback.calls == 1 && fallback.retries == 0 && fallback.window == 2);
  CHECK(fallback.profile.collision_attempts == 1);
  CHECK((fallback.points == std::vector<Point>{{40, 20}, {200, 20}}));
}

void TestOverlappingBlocksFallback() {
  LocalOrthogonalRouter r;
  AddPair(&r);
  r.MoveBlocksBatch({{2, {0, 0, 40, 40}}});
  r.RouteAllParallel(1);
  CHECK(r.route(1).status != Status::kValid);
  r.MoveBlocksBatch({{2, {40, 0, 80, 40}}});
  r.RouteAllParallel(1);
  CHECK(r.route(1).status == Status::kFailed);
  CHECK(r.route(1).outcome == Outcome::kCoincidentPins);
  CHECK(r.route(1).points.empty() && r.route(1).calls == 0);
  r.MoveBlocksBatch({{2, {200, 0, 240, 40}}});
  r.AddBlock(MakeBlock(3, {30, 10, 65, 30}));
  r.RouteAllParallel(1);
  CHECK(r.route(1).status == Status::kDisplayOnly && r.route(1).calls == 0);

  // A pin may be outside all obstacles but have no legal straight lead-in.
  {
    Config cfg;
    cfg.min_dst_stub = 16.0;
    LocalOrthogonalRouter blocked(cfg);
    AddPair(&blocked);
    blocked.AddBlock(MakeBlock(3, {180, 10, 196, 30}));
    blocked.RouteAllParallel(1);
    const auto& rt = blocked.route(1);
    CHECK(rt.status == Status::kDisplayOnly && rt.calls == 0);
    CHECK(rt.outcome == Outcome::kBuriedPin);
    CHECK((rt.points == std::vector<Point>{{40, 20}, {200, 20}}));
  }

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

void TestParallelColdStartDeterminism() {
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

void TestAsyncDiscardsStaleResults() {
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

void TestLazyHananAStarBoundaryCases() {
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

  // An abandoned worker copy must not start a new track pass. With no
  // shutdown the exact same raw bundle is separable in the normal order.
  auto raw = r.Clone();
  raw.set_enable_channel_nudging(false);
  raw.RouteAllParallel(1);
  raw.set_enable_channel_nudging(true);
  const auto before = raw.all_routes();
  const std::atomic<bool> stop{true};
  CHECK(ChannelNudger::Nudge(&raw, {}, true, nullptr, nullptr, &stop).empty());
  for (const auto& [id, wire] : before) {
    CHECK(raw.route(id).points == wire.points);
  }
  CHECK(!ChannelNudger::Nudge(&raw, {}, true).empty());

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

// Same geometry with and without extra, non-intersecting wires. Exercise both
// direct and indexed searches in both orientations and sweep directions.
static void CheckSolderContactBoundaries(bool transpose, bool reverse,
                                         int padding) {
  LocalOrthogonalRouter router;
  std::vector<Id> ids;
  std::unordered_map<Id, std::uint64_t> nets;
  auto add = [&](std::vector<Point> pts) {
    if (transpose) {
      for (auto& p : pts) std::swap(p.x, p.y);
    }
    if (reverse) std::reverse(pts.begin(), pts.end());
    const Id wire = static_cast<Id>(ids.size() + 1);
    const Id src = 2 * wire;
    auto terminal = [&](Id id, Point p) {
      router.AddBlock({id, {p.x, p.y, p.x + 1, p.y + 1}, {{1, 0, 0, kLeft}}});
    };
    terminal(src, pts.front());
    terminal(src + 1, pts.back());
    router.AddConnector({wire, src, 1, src + 1, 1});
    Route route;
    route.status = Status::kValid;
    route.points = std::move(pts);
    router.RestoreRoute(wire, std::move(route));
    ids.push_back(wire);
    nets[wire] = 42;
  };

  // Near-collinear starts leave in opposite directions. The joint is the
  // midpoint, not either endpoint. The two crossings at x=9 collapse to y=0.
  add({{0, -10}, {0, 0}, {20, 0}});
  add({{0, 10}, {0, 0.0006}, {20, 0.0006}});
  add({{9, -5}, {9, 5}});
  // An interior vertex strictly on another trunk; a self-crossing alone
  // cannot create a solder joint.
  add({{5, -5}, {5, 0}, {5, 5}});
  add({{30, 0}, {50, 0}, {50, 5}, {40, 5}, {40, -4}});
  // Strict interior: a crossing exactly at the epsilon cutoff is excluded.
  add({{60, 8}, {100, 8}});
  add({{60.001, 3}, {60.001, 13}});
  add({{60.00101, 3}, {60.00101, 13}});
  // 1 - 0.999 rounds above epsilon, even though 0.999 == 1 - epsilon.
  // The overlap and both endpoints survive; a rounded cutoff loses them.
  add({{0, -42}, {0, -40}, {1, -40}, {1, -42}});
  add({{0.999, -38}, {0.999, -40}, {2, -40}, {2, -38}});
  for (int i = 0; i < padding; ++i) {
    const double x = 200.0 + 4 * i;
    add({{x, 20}, {x + 1, 20}, {x + 1, 21}});
  }
  std::vector<Point> expected = {{0, 0.0003}, {0.999, -40}, {1, -40},
                                 {5, 0},      {9, 0},       {60.00101, 8}};
  if (transpose) {
    for (auto& p : expected) std::swap(p.x, p.y);
    std::sort(expected.begin(), expected.end(), [](Point a, Point b) {
      return a.x != b.x ? a.x < b.x : a.y < b.y;
    });
  }
  std::reverse(ids.begin(), ids.end());
  ids.push_back(2);
  CHECK(router.ComputeSolderJoints(ids, &nets) == expected);
  CHECK(router.ComputeSolderJoints(ids).empty());
}

void TestHighFanoutJointsAndTerminalTolerance() {
  for (bool transpose : {false, true})
    for (bool reverse : {false, true})
      for (int padding : {0, 40})
        CheckSolderContactBoundaries(transpose, reverse, padding);

  LocalOrthogonalRouter r;
  r.AddBlock({0, {-40, -20, 0, 20}, {{1, 1, 0.5, kRight}}});
  std::vector<Id> ids;
  auto add = [&](Id id, double x, double y) {
    r.AddBlock({id, {x - 5, y, x + 5, y + 10}, {{1, 0.5, 0, kUp}}});
    r.AddConnector({id, 0, 1, id, 1});
    Route route;
    route.status = Status::kValid;
    route.points = {{0, 0}, {x, 0}, {x, y}};
    r.RestoreRoute(id, route);
    ids.push_back(id);
  };
  for (Id id = 1; id <= 128; ++id) add(id, 40.0 * id, 80.0);
  auto expected = std::vector<Point>{};
  for (Id id = 1; id < 128; ++id) expected.push_back({40.0 * id, 0});
  std::reverse(ids.begin(), ids.end());
  ids.push_back(1);
  CHECK(r.ComputeSolderJoints(ids) == expected);

  // A terminal at a branch in both epsilon windows suppresses only its own
  // net. Duplicate terminal y values leave the active window independently.
  add(129, 40.0005, 0.0005);
  add(130, 80.0005, 0.0005);
  std::unordered_map<Id, std::uint64_t> nets{{129, 9000}, {130, 9001}};
  CHECK(r.ComputeSolderJoints(ids, &nets) == expected);
  expected.erase(expected.begin(), expected.begin() + 2);
  CHECK(r.ComputeSolderJoints(ids) == expected);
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

void TestAsyncBoundedNudgeAndStaleSuffix() {
  using namespace std::chrono_literals;
  const Topology top = GenerateTopology(144);
  auto build = [&] {
    LocalOrthogonalRouter r;
    for (const auto& b : top.blocks) r.AddBlock(b);
    for (const auto& c : top.conns) r.AddConnector(c);
    return r;
  };
  // No viewport: the same full-wave geometry must emerge at every budget.
  auto drain = [&](std::size_t budget, bool interrupt) {
    AsyncLocalRouter ar(build());
    ar.StartAll();
    const auto deadline = std::chrono::steady_clock::now() + 15s;
    std::size_t solved = 0;
    bool interrupted = false;
    Route manual;
    constexpr Id kOverride = 0;
    while (ar.NeedsPoll()) {
      CHECK(std::chrono::steady_clock::now() < deadline);
      std::vector<Id> updated{99999};
      const auto n = ar.Poll(budget, &updated);
      CHECK(updated.front() == 99999);
      CHECK(updated.size() <= budget + 1);
      CHECK(n <= updated.size() - 1);
      solved += n;
      if (n == 0 && updated.size() == 1) {
        std::this_thread::sleep_for(1ms);
      } else if (interrupt && !interrupted && n == 0) {
        // Cancel a partly accepted full-wave adjustment queue. This override
        // races with the unpublished suffix but must remain authoritative.
        manual = ar.view().route(kOverride);
        CHECK(manual.status == Status::kValid);
        manual.user_modified = true;
        ar.RestoreRoute(kOverride, manual);
        interrupted = true;
      }
    }
    CHECK(ar.PendingCount() == 0);
    CHECK(solved == top.conns.size());
    CHECK(interrupted == interrupt);
    if (interrupt) {
      CHECK(ar.view().route(kOverride).user_modified);
      CHECK(ar.view().route(kOverride).points == manual.points);
    }
    std::vector<std::vector<Point>> result;
    for (const auto& c : top.conns) {
      const auto& route = ar.view().route(c.id);
      CHECK(route.status == Status::kValid);
      CheckRouteStrictOrthoAndNoFoldBack(route);
      result.push_back(route.points);
    }
    return result;
  };
  const auto reference = drain(512, false);
  CHECK(drain(1, false) == reference);
  (void)drain(3, true);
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
  // A valid electrical candidate with a clear final bend can still be
  // rejected by the publishing router's stricter destination stub contract.
  {
    Config cfg;
    cfg.buffer = 4;
    cfg.min_dst_stub = 10;
    LocalOrthogonalRouter router(cfg);
    const Rect src{0, 0, 20, 20};
    const Rect dst{100, 100, 120, 120};
    router.AddBlock({1, src, {{1, 1, 0.5, kRight}}});
    router.AddBlock({2, dst, {{1, 0, 0.5, kLeft}}});
    router.AddConnector({1, 1, 1, 2, 1});
    for (const double stub : {10.0, 9.0, 11.0}) {
      std::vector<Point> path = {
          {20, 10}, {100 - stub, 10}, {100 - stub, 110}, {100, 110}};
      const auto visit = [&](Rect, auto&& check) {
        return check(1, src) && check(2, dst);
      };
      CHECK(ValidateAndSimplifyOrthoRoute(
          visit, 1, 2, kRight, kLeft, src, dst, {20, 10}, {100, 110},
          cfg.buffer, cfg.buffer, src.Pad(cfg.buffer), dst.Pad(cfg.buffer),
          cfg.buffer, &path));
      const auto rejected = router.ApplyLayeredRoutesBatch({{1, path}});
      if (stub < cfg.min_dst_stub) {
        CHECK(rejected == std::vector<Id>{1});
        CHECK(router.route(1).points.at(1).x == 90);  // last accepted, not 91
      } else {
        CHECK(rejected.empty());
        CHECK(router.route(1).points == path);
      }
    }
  }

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
  //    (< 20.0) degrade smoothly within the available corridor without
  //    detouring.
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
  // eff_min_dst_stub BEFORE evaluating dst_front_blocked, avoiding false
  // kBuriedPin.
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
    async_r.AddBlock(
        {2, {106.0, 80.0, 186.0, 130.0}, {{100, 0.0, 0.5, kLeft}}});
    async_r.AddConnector({1, 1, 200, 2, 100});
    async_r.StartAll();
    while (async_r.NeedsPoll()) {
      async_r.Poll(64);
    }
    const Route rt0 = async_r.view().route(1);
    CHECK(rt0.status == Status::kValid);
    const std::size_t n0 = rt0.points.size();
    CHECK(n0 >= 3 &&
          std::abs(rt0.points[n0 - 1].x - rt0.points[n0 - 2].x) < 15.0);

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

  // MakeOuterLoopFallback flush_h / flush_v near-collinear sub-millipixel
  // guard: must simplify to a clean 2-point non-coincident segment (zero
  // duplicate vertices).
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

static void AddTightCascade(LocalOrthogonalRouter* r) {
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
}

void TestFullRouteDetourRollback() {
  class DetourFailure final : public LocalRouteSolver {
   public:
    const char* name() const override { return "detour failure"; }
    std::vector<Point> Solve(const Request& request) const override {
      if (fail && request.occupied_hard) {
        throw std::runtime_error("detour failure");
      }
      return LazyHananAStarSolver()->Solve(request);
    }
    bool fail = false;
  };
  for (bool reset : {false, true}) {
    Config cfg;
    cfg.min_dst_stub = 10.0;
    auto solver = std::make_shared<DetourFailure>();
    LocalOrthogonalRouter router(cfg, solver);
    AddTightCascade(&router);
    router.MoveBlocksBatch({{10, {374.0, 234.0, 464.0, 314.0}}});
    router.RouteConnector(4);
    // Two pending routes, one never published, one valid automatic route
    // and an unrelated manual line. Only a late hard detour may throw.
    router.AddBlock(MakeBlock(20, {0, 500, 90, 550}));
    router.AddBlock(MakeBlock(21, {300, 500, 390, 550}));
    router.AddConnector({5, 20, 1, 21, 2});
    Route manual;
    manual.status = Status::kValid;
    manual.method = RouteMethod::kReuse;
    manual.user_modified = true;
    manual.points = {{90, 525},  {130, 525}, {130, 560},
                     {180, 560}, {180, 525}, {300, 525}};
    router.RestoreRoute(5, manual);
    const auto before = router.all_routes();
    CHECK(before.size() == 4 && !before.count(3));
    CHECK(before.at(4).status == Status::kValid);
    solver->fail = true;
    for (unsigned workers : {1u, 2u}) {
      bool caught = false;
      try {
        router.RouteAllParallel(workers, reset);
      } catch (const std::runtime_error& ex) {
        caught = std::string(ex.what()) == "detour failure";
      }
      CHECK(caught);
      CHECK(router.all_routes().size() == before.size());
      for (const auto& [id, old] : before) {
        const auto& current = router.route(id);
        CHECK(current.status == old.status && current.method == old.method);
        CHECK(current.points == old.points);
        CHECK(current.user_modified == old.user_modified);
      }
    }
    solver->fail = false;
    CHECK((router.RerouteAffected({}) == std::vector<Id>{1, 2}));
    router.RouteAllParallel(2, reset);
    CHECK(router.route(3).status == Status::kValid);
    CHECK(router.route(5).user_modified == !reset);

    // The first cascade already has tight-clearance routes. Make a second,
    // disjoint cascade fail a hard detour after the full batch is published.
    LocalOrthogonalRouter tight(cfg, solver);
    AddTightCascade(&tight);
    tight.MoveBlocksBatch({{10, {378.0, 234.0, 468.0, 314.0}}});
    tight.RouteAllParallel(1);
    const auto previous = tight.route(2).points;
    CHECK(previous.size() >= 4 && previous[1].x < 367.0);
    LocalOrthogonalRouter other(cfg);
    AddTightCascade(&other);
    other.MoveBlocksBatch({{10, {374.0, 234.0, 464.0, 314.0}}});
    for (const auto& entry : other.all_blocks()) {
      auto block = entry.second;
      block.id += 100;
      block.rect.t += 1000;
      block.rect.b += 1000;
      tight.AddBlock(std::move(block));
    }
    for (const auto& entry : other.all_conns()) {
      auto conn = entry.second;
      conn.id += 100;
      conn.src += 100;
      conn.dst += 100;
      tight.AddConnector(conn);
    }
    solver->fail = true;
    bool caught = false;
    try {
      tight.RouteAllParallel(2, reset);
    } catch (const std::runtime_error& ex) {
      caught = std::string(ex.what()) == "detour failure";
    }
    CHECK(caught && tight.all_routes().size() == 4);
    CHECK(tight.route(2).points == previous);
    CHECK(tight.MoveRouteSegment(2, 1, previous[1].x + 0.5));
    CHECK(tight.route(2).status == Status::kValid);
  }
}

void TestTightCorridorNudgeAndDetour() {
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
    AddTightCascade(&r);
    r.MoveBlocksBatch({{10, {378.0, 234.0, 468.0, 314.0}}});
    r.RouteAllParallel(1);
    check_no_overlap_and_min_gap("a_cold", r.route(1), r.route(2), 4.0);
  }
  {
    LocalOrthogonalRouter r(cfg);
    AddTightCascade(&r);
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
    AddTightCascade(&r);
    r.MoveBlocksBatch({{10, {374.0, 234.0, 464.0, 314.0}}});
    r.RouteAllParallel(1);
    check_no_overlap_and_min_gap("b_cold", r.route(1), r.route(2), 1.0);
  }
  {
    LocalOrthogonalRouter r(cfg);
    AddTightCascade(&r);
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
    AddTightCascade(&r);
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
    // src1/src2 both overlap dst in Y so FacingBlockGap evaluates
    // symmetrically.
    r.AddBlock({1, {0.0, 0.0, 80.0, 40.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({2, {0.0, 45.0, 80.0, 85.0}, {{200, 1.0, 0.5, kRight}}});
    r.AddBlock({3,
                {80.0 + gap, 10.0, 160.0 + gap, 130.0},
                {{100, 0.0, 2.0 / 3.0, kLeft}, {101, 0.0, 0.875, kLeft}}});
    r.AddConnector({1, 1, 200, 3, 100});
    r.AddConnector({2, 2, 200, 3, 101});
    r.RouteAllParallel(1);
    check_no_overlap_and_min_gap(
        gap < 20.0 ? "narrow_2wire_18" : "narrow_2wire_22", r.route(1),
        r.route(2), gap >= 20.0 ? 4.0 : 0.5);
    for (Id cid : {Id{1}, Id{2}}) {
      const Route& rt = r.route(cid);
      CHECK(rt.status == Status::kValid);
      for (std::size_t k = 0; k < rt.points.size(); ++k) {
        CHECK(rt.points[k].x >= 80.0 - 1e-6 &&
              rt.points[k].x <= 80.0 + gap + 1e-6);
        if (k > 0) {
          // Every horizontal step moves forward from src -> dst (no reverse
          // hook).
          CHECK(rt.points[k].x >= rt.points[k - 1].x - 1e-6);
        }
      }
    }
  }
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
    CHECK(r.profile.capped_attempts >= 1 &&
          r.profile.capped_attempts <= r.calls);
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
    // Solid wall surrounding block 2 (within buffer clearance) plus >135
    // blocks.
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
    r1.AddBlock(
        {src, {0.0, row_y, 40.0, row_y + 40.0}, {{1, 1.0, 0.5, kRight}}});
    r1.AddBlock({obs, {120.0, row_y - 10.0, 160.0, row_y + 50.0}, {}});
    r1.AddBlock(
        {dst, {260.0, row_y, 300.0, row_y + 40.0}, {{1, 0.0, 0.5, kLeft}}});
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
    stale.points = {{40.0, row_y + 20.0},  {80.0, row_y + 20.0},
                    {80.0, stale_y},       {210.0, stale_y},
                    {210.0, row_y + 20.0}, {260.0, row_y + 20.0}};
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
  // (span 2.0 >= 0.5 yet < min_track_gap=6.0); tight=2 gives [112, 130] (span
  // 18). Lower obstacle blk 12 at Y=[100, 160] leaves span<=6 for the full m=3
  // union even with tight=2, forcing the sub-cluster check on {101, 102}.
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
  r.RestoreRoute(102,
                 make_route({{40, 22}, {121.5, 22}, {121.5, 62}, {220, 62}}));
  r.RestoreRoute(103,
                 make_route({{40, 20}, {128, 20}, {128, 150}, {220, 150}}));

  std::vector<std::vector<Id>> unseparable;
  (void)ChannelNudger::Nudge(&r, {101, 102, 103}, false, &unseparable);
  // With tight_clearance fallback on the sub-cluster, {101, 102} must NOT be
  // emitted as an unseparable sub-cluster.
  CHECK(unseparable.empty());
}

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
    r_small.AddBlock({src,
                      {0.0, y, 40.0, y + 40.0},
                      {{1, 1.0, 0.3, kRight}, {2, 1.0, 0.7, kRight}}});
    r_small.AddBlock({obs, {120.0, y - 10.0, 160.0, y + 50.0}, {}});
    r_small.AddBlock({dst,
                      {260.0, y, 300.0, y + 40.0},
                      {{1, 0.0, 0.3, kLeft}, {2, 0.0, 0.7, kLeft}}});
    const Id cid = static_cast<Id>(i + 1);
    r_small.AddConnector(
        {cid, src, (i % 2 == 0) ? 1u : 2u, dst, (i % 2 == 0) ? 1u : 2u});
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
    std::shared_ptr<const LocalRouteSolver> inner_ = LazyHananAStarSolver();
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
  Topology top =
      GenerateTopology(60);  // 120 conns -> exercises chunked parallel path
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

void TestAsyncParallelChurnStressNoDeadlockOrCorrupt() {
  Config cfg;
  cfg.enable_channel_nudging = true;

  LocalOrthogonalRouter initial(cfg);
  Id next_cid = 1;
  for (Id b = 1; b <= 160; ++b) {
    const double col = static_cast<double>((b - 1) % 16);
    const double row = static_cast<double>((b - 1) / 16);
    const double x = col * 140.0;
    const double y = row * 90.0;
    initial.AddBlock({b,
                      {x, y, x + 50.0, y + 40.0},
                      {{1, 1.0, 0.3, kRight},
                       {2, 1.0, 0.7, kRight},
                       {3, 0.0, 0.3, kLeft},
                       {4, 0.0, 0.7, kLeft}}});
  }
  for (Id b = 1; b < 160; ++b) {
    if (b % 16 == 0) continue;
    initial.AddConnector({next_cid++, b, 1, b + 1, 3});
    initial.AddConnector({next_cid++, b, 2, b + 1, 4});
  }
  const Id initial_max_cid = next_cid - 1;
  CHECK(initial.all_conns().size() >= 256u);

  AsyncLocalRouter async(std::move(initial));
  async.StartAll();

  // Interleave 25 rapid mutations with continuous polling while >=64 parallel
  // wave runs.
  for (int step = 0; step < 25; ++step) {
    const Id move_bid = static_cast<Id>((step * 7) % 160 + 1);
    const Rect cur = async.view().all_blocks().at(move_bid).rect;
    const double dy = (step % 2 == 0) ? 12.0 : -12.0;
    async.Move({{move_bid, {cur.l, cur.t + dy, cur.r, cur.b + dy}}});

    if (step % 5 == 0) {
      async.Prioritize({0.0, 0.0, 900.0, 500.0}, {move_bid});
    }
    if (step % 4 == 1 && initial_max_cid > static_cast<Id>(step)) {
      const Id rm_cid = static_cast<Id>(step + 1);
      if (async.view().all_conns().count(rm_cid)) {
        async.RemoveConnector(rm_cid);
      }
    }
    if (step % 4 == 2) {
      const Id src_b = static_cast<Id>((step % 14) + 1);
      async.AddConnector({next_cid++, src_b, 1, src_b + 16, 3});
    }
    if (step == 12) {
      async.set_enable_channel_nudging(false);
    } else if (step == 18) {
      async.set_enable_channel_nudging(true);
    }
    async.Poll(32);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  async.Settle();

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(15);
  while (async.NeedsPoll()) {
    async.Poll(64);
    CHECK(std::chrono::steady_clock::now() < deadline);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  const auto& conns = async.view().all_conns();
  const auto& routes = async.view().all_routes();
  CHECK(!conns.empty());
  CHECK(routes.size() == conns.size());
  for (const auto& kv : conns) {
    const auto rit = routes.find(kv.first);
    CHECK(rit != routes.end());
    // This open-grid fixture should never fall back to a display-only or
    // failed route. A valid-looking polyline can still belong to an old wave.
    const auto& route = rit->second;
    CHECK(route.status == Status::kValid);
    CHECK(route.outcome == Outcome::kNone);
    CheckRouteStrictOrthoAndNoFoldBack(route);
    const auto check_endpoint = [&](Id bid, Id pid, Point actual) {
      const auto& block = async.view().all_blocks().at(bid);
      const auto pin =
          std::find_if(block.pins.begin(), block.pins.end(),
                       [pid](const Pin& p) { return p.id == pid; });
      CHECK(pin != block.pins.end());
      const auto& rect = block.rect;
      CHECK(std::abs(actual.x - (rect.l + pin->x * (rect.r - rect.l))) <= 1e-6);
      CHECK(std::abs(actual.y - (rect.t + pin->y * (rect.b - rect.t))) <= 1e-6);
    };
    check_endpoint(kv.second.src, kv.second.sp, route.points.front());
    check_endpoint(kv.second.dst, kv.second.dp, route.points.back());
  }
}

void TestAsyncParallelCancelAndRestartCleanRecovery() {
  Config cfg;
  cfg.enable_channel_nudging = false;

  LocalOrthogonalRouter initial(cfg);
  Id next_cid = 1;
  for (Id b = 1; b <= 120; ++b) {
    const double col = static_cast<double>((b - 1) % 12);
    const double row = static_cast<double>((b - 1) / 12);
    const double x = col * 140.0;
    const double y = row * 90.0;
    initial.AddBlock({b,
                      {x, y, x + 50.0, y + 40.0},
                      {{1, 1.0, 0.3, kRight},
                       {2, 1.0, 0.7, kRight},
                       {3, 0.0, 0.3, kLeft},
                       {4, 0.0, 0.7, kLeft}}});
  }
  for (Id b = 1; b < 120; ++b) {
    if (b % 12 == 0) continue;
    initial.AddConnector({next_cid++, b, 1, b + 1, 3});
    initial.AddConnector({next_cid++, b, 2, b + 1, 4});
  }
  CHECK(initial.all_conns().size() >= 200u);

  AsyncLocalRouter async(std::move(initial));
  for (int storm = 0; storm < 5; ++storm) {
    async.StartAll();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    const Id rm_bid = static_cast<Id>(120 - storm);
    if (async.view().all_blocks().count(rm_bid)) {
      async.RemoveBlock(rm_bid);
    }
    const Id mv_bid = static_cast<Id>(1 + storm);
    const Rect r = async.view().all_blocks().at(mv_bid).rect;
    async.Move({{mv_bid, {r.l + 10.0, r.t + 10.0, r.r + 10.0, r.b + 10.0}}});
    async.Poll(16);
  }
  async.StartAll();
  async.Settle();

  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(15);
  while (async.NeedsPoll()) {
    async.Poll(64);
    CHECK(std::chrono::steady_clock::now() < deadline);
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }

  const auto& conns = async.view().all_conns();
  const auto& routes = async.view().all_routes();
  CHECK(!conns.empty());
  CHECK(routes.size() == conns.size());
  for (const auto& rkv : routes) {
    CHECK(conns.count(rkv.first) == 1u);
    CHECK(rkv.second.status != Status::kPending);
    CheckRouteStrictOrthoAndNoFoldBack(rkv.second);
  }
}

namespace {

void CheckSimpleWire(const LocalOrthogonalRouter& router, Id id) {
  const Route& wire = router.route(id);
  CHECK(wire.status == Status::kValid);
  CheckRouteStrictOrthoAndNoFoldBack(wire);
  const auto& p = wire.points;
  for (std::size_t j = 1; j < p.size(); ++j) {
    for (std::size_t k = j + 2; k < p.size(); ++k) {
      CHECK(!OrthoSegmentsTouchOrOverlap(p[j - 1], p[j], p[k - 1], p[k], 0.0));
    }
  }
  CHECK(router.Clone().ApplyLayeredRoutesBatch({{id, p}}).empty());
}

}  // namespace

void TestNativeRouteKeepsEntryClear() {
  // An interior destination pin admits all four rays. Exercise every
  // nonempty mask, both with and without a distinct preferred stub.
  const Block src{1, {0, 0, 40, 40}, {{1, 1, 0.5, kRight}}};
  const Block obstacle{3, {80, 20, 110, 110}, {}};
  const Conn conn{1, 1, 1, 2, 1};
  for (unsigned dirs = 1; dirs <= (kUp | kDown | kLeft | kRight); ++dirs) {
    const Block dst{2, {200, 120, 220, 140}, {{1, 0.5, 0.5, dirs}}};
    const std::vector<const Block*> obstacles{&src, &dst, &obstacle};
    for (const double stub : {0.0, 20.0, 32.0}) {
      Config cfg;
      cfg.pin_stub = stub;
      cfg.min_dst_stub = 16;
      const Request request{cfg, conn, obstacles};
      const auto points = LazyHananAStarSolver()->Solve(request);
      CHECK(points.size() >= 2);
      CHECK((points.front() == Point{40, 20}));
      CHECK((points.back() == Point{210, 130}));
      const Point turn = points[points.size() - 2];
      CHECK((OrthoDir(points.back(), turn) & dirs) != 0);
      CHECK(std::abs(turn.x - 210) + std::abs(turn.y - 130) >= 16 - 1e-6);
      CHECK(points == LazyHananAStarSolver()->Solve(request));
    }
  }

  // The cheaper path used to cross its own final stub. The upper obstacle
  // forces a detour, not a display-only fallback. Also exercise the other axis.
  for (bool transpose : {false, true}) {
    for (bool nudge : {false, true}) {
      Config cfg;
      cfg.pin_stub = 20;
      cfg.min_dst_stub = 16;
      cfg.enable_channel_nudging = nudge;
      LocalOrthogonalRouter base(cfg);
      auto rect = [transpose](Rect r) {
        return transpose ? Rect{r.t, r.l, r.b, r.r} : r;
      };
      const Pin pin = transpose ? Pin{1, 0.5, 0, kUp} : Pin{1, 0, 0.5, kLeft};
      base.AddBlock({1, rect({201, 16, 247, 54}), {pin}});
      base.AddBlock({2, rect({163, 119, 202, 166}), {pin}});
      base.AddBlock({3, rect({101, 90, 149, 136}), {}});
      base.AddBlock({4, rect({101, 28, 135, 79}), {}});
      base.AddConnector({1, 1, 1, 2, 1});
      auto all = base.Clone();
      all.RouteAllParallel(1);
      CheckSimpleWire(all, 1);
      CHECK(all.route(1).method == RouteMethod::kNative);
      auto one = base.Clone();
      one.RouteConnector(1);
      CheckSimpleWire(one, 1);
      base.AutoRouteConnectors({1});
      CheckSimpleWire(base, 1);
    }
  }
}

void TestEndpointRepairAvoidsSelfContact() {
  for (Id moved : {1u, 2u}) {
    LocalOrthogonalRouter router;
    router.AddBlock({1, {0, -10, 10, 10}, {{1, 1, 0.5, kRight}}});
    router.AddBlock({2, {200, 140, 210, 160}, {{1, 0, 0.5, kLeft}}});
    router.AddConnector({1, 1, 1, 2, 1});
    const std::vector<Point> points = {{10, 0},  {100, 0},  {100, 90},
                                       {40, 90}, {40, 150}, {200, 150}};
    CHECK(router.ApplyLayeredRoutesBatch({{1, points}}).empty());
    CHECK(router.MoveRouteSegment(1, 2, 100));
    // First move preserves the adjusted segment. The second crosses it.
    router.MoveBlock(moved, 0, moved == 1 ? 10 : -10);
    router.RerouteAffected({moved}, true);
    CheckSimpleWire(router, 1);
    CHECK(router.route(1).user_modified);
    router.MoveBlock(moved, 0, moved == 1 ? 110 : -90);
    router.RerouteAffected({moved}, true);
    CheckSimpleWire(router, 1);
    CHECK(!router.route(1).user_modified);
  }
}

void TestNudgeAvoidsOwnReturnLeg() {
  // A free neighboring wire pushes x=100 across its own return leg in
  // full-graph mode, or onto it during a partial update.
  for (bool local : {false, true}) {
    LocalOrthogonalRouter router;
    router.AddBlock({1, {-10, -5, 0, 5}, {{1, 1, 0.5, kRight}}});
    router.AddBlock({2, {200, 45, 210, 55}, {{1, 0, 0.5, kLeft}}});
    router.AddBlock({3, {-15, 15, -5, 25}, {{1, 1, 0.5, kRight}}});
    router.AddBlock({4, {-15, 65, -5, 75}, {{1, 1, 0.5, kRight}}});
    router.AddConnector({1, 1, 1, 2, 1});
    router.AddConnector({2, 3, 1, 4, 1});
    const double back = local ? 111 : 108;
    const std::vector<Point> path = {{0, 0},     {100, 0},  {100, 100},
                                     {40, 100},  {40, 140}, {back, 140},
                                     {back, 50}, {200, 50}};
    const std::vector<Point> neighbor = {
        {-5, 20}, {99, 20}, {99, 70}, {-5, 70}};
    CHECK(router.ApplyLayeredRoutesBatch({{1, path}, {2, neighbor}}).empty());
    if (local) {
      router.RerouteConnectors({1}, true);
    } else {
      router.RouteAllParallel(1);
    }
    CheckSimpleWire(router, 1);
    CheckSimpleWire(router, 2);
  }
}

void TestLongWireSelfContact() {
  // Alternate axes, and compare with the pairwise predicate at exact contact
  // and just to either side of it. A tiny positive gap is still a gap.
  for (bool transpose : {false, true}) {
    for (double offset : {-1e-9, 0.0, 1e-9}) {
      std::vector<Point> p;
      for (int i = 0; i < 80; ++i) {
        p.push_back({double(i), double(i)});
        p.push_back({double(i + 1), double(i)});
      }
      p.push_back({80, offset});
      p.push_back({0.5, offset});
      if (transpose) {
        for (auto& point : p) {
          std::swap(point.x, point.y);
        }
      }
      bool expected = false;
      for (std::size_t j = 1; j < p.size(); ++j) {
        for (std::size_t k = j + 2; k < p.size(); ++k) {
          expected |=
              OrthoSegmentsTouchOrOverlap(p[j - 1], p[j], p[k - 1], p[k], 0);
        }
      }
      CHECK(expected == (offset >= 0));
      CHECK(HasOrthoSelfContact(p, 1, p.size() - 1) == expected);
    }
  }
}

void TestValidateRouteRejectsSelfIntersection() {
  Config cfg;
  cfg.buffer = 8.0;
  LocalOrthogonalRouter router(cfg);
  router.AddBlock(MakeBlock(1, {0.0, 0.0, 60.0, 40.0}));
  router.AddBlock(MakeBlock(2, {260.0, 0.0, 320.0, 40.0}));
  const Id c1 = 1;
  router.AddConnector({c1, 1, 1, 2, 2});

  // Pin positions: b1 pin 1 at (60, 20) exiting right, b2 pin 2 at (260, 20)
  // entering from left. Construct an orthogonal figure-8 / loop that crosses
  // itself at (150, 20) without hitting any obstacle.
  const std::vector<Point> self_crossing = {
      {60.0, 20.0},  {180.0, 20.0}, {180.0, -40.0}, {120.0, -40.0},
      {120.0, 60.0}, {220.0, 60.0}, {220.0, 20.0},  {260.0, 20.0},
  };
  const std::vector<Id> rejected_loop =
      router.ApplyLayeredRoutesBatch({{c1, self_crossing}});
  CHECK(rejected_loop.size() == 1u && rejected_loop[0] == c1);

  // A clean non-self-intersecting orthogonal route must still be accepted.
  const std::vector<Point> clean_route = {
      {60.0, 20.0},   {160.0, 20.0}, {160.0, -30.0},
      {220.0, -30.0}, {220.0, 20.0}, {260.0, 20.0},
  };
  const std::vector<Id> rejected_clean =
      router.ApplyLayeredRoutesBatch({{c1, clean_route}});
  CHECK(rejected_clean.empty());
  const auto& r = router.all_routes().at(c1);
  CHECK(r.status == Status::kValid);
  CheckRouteStrictOrthoAndNoFoldBack(r);
}

}  // namespace localroute
