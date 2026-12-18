// L0 electrical auto-layout, HVW-RSMT, and multi-physics domain test suite.
// Covers rail detection, staggered T-junctions, VPSC overlap removal, and
// scale.
// See docs/guide/15_testing_and_benchmarks.md

#include "local_router_test_helpers.h"

namespace localroute {

void TestWholeLayoutBudgetAndQualityGate() {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edges;
  LayoutConfig cfg;
  const auto run = [&] {
    return ComputeAutoLayout(blocks, conns, hints, cfg, edges);
  };
  const auto empty_candidate = [](const LayoutResult& r) {
    return r.block_rects.empty() && r.block_updated_pins.empty() &&
           r.block_quarter_turns.empty() && r.block_flipped_states.empty() &&
           r.area_rects.empty() && r.layered_routes.empty() &&
           r.fallback_route_conns.empty() && r.route_methods.empty();
  };
  for (Id i = 1; i <= 8; ++i) {
    const double x = i * 60.0;
    blocks[i] = {
        i, {x, 0, x + 40, 30}, {{1, 0, 0.5, kLeft}, {2, 1, 0.5, kRight}}};
    if (i != 1) conns[i - 1] = {i - 1, i - 1, 2, i, 1};
  }
  for (Id physical_edges : {Id{0}, Id{4}, Id{7}}) {
    edges.clear();
    hints.clear();
    for (Id i = 1; i <= physical_edges; ++i) {
      hints[i].is_physical = hints[i + 1].is_physical = true;
      hints[i].physical_domain = hints[i + 1].physical_domain =
          LayoutPhysicalDomain::kElectrical;
      edges[i] = {0, 0, true, LayoutPhysicalDomain::kElectrical, -1};
    }
    cfg.enable_quality_gate = false;
    for (std::size_t budget : {7u, 8u, 9u}) {
      cfg.max_total_nodes_budget = budget;
      const auto candidate = run();
      CHECK(candidate.skipped_due_to_budget == (budget < blocks.size()));
      if (budget < blocks.size()) {
        CHECK(empty_candidate(candidate));
      } else {
        CHECK(candidate.block_rects.size() == blocks.size());
        CHECK(!candidate.skipped_by_quality_gate);
      }
    }
    cfg.max_total_nodes_budget = 7;
    hints[8].locked = true;
    CHECK(!run().skipped_due_to_budget);
    hints[8].locked = false;

    cfg.max_total_nodes_budget = 64;
    cfg.enable_quality_gate = true;
    const auto skipped = run();
    CHECK(skipped.skipped_by_quality_gate && empty_candidate(skipped));
    CHECK(skipped.quality_before.total_wire_length == 140.0);
    CHECK(skipped.quality_after.total_wire_length > 140.0);
    const Rect old = blocks.at(2).rect;
    blocks.at(2).rect = blocks.at(1).rect;
    const auto separated = run();
    CHECK(!separated.skipped_by_quality_gate);
    CHECK(separated.quality_before.overlapping_block_pairs > 0);
    CHECK(separated.quality_after.overlapping_block_pairs == 0);
    CHECK(separated.block_rects.size() == blocks.size());
    blocks.at(2).rect = old;
  }

  // Two independent control components each require a dummy. Allocating a
  // fresh budget to each would let nine slots incorrectly accommodate ten.
  cfg.enable_quality_gate = false;
  edges.clear();
  hints.clear();
  edges[1] = {0, 0, true, LayoutPhysicalDomain::kElectrical, -1};
  hints[1].is_physical = hints[2].is_physical = true;
  conns[2] = {2, 3, 2, 5, 1};
  conns[5] = {5, 6, 2, 8, 1};
  cfg.max_total_nodes_budget = 10;
  const auto exact = run();
  CHECK(!exact.skipped_due_to_budget && exact.dummy_node_count == 2);
  --cfg.max_total_nodes_budget;
  const auto denied = run();
  CHECK(denied.skipped_due_to_budget && empty_candidate(denied));

  // The single-region path also pays for the control Area proxy.
  hints[3].area_id = hints[4].area_id = hints[5].area_id = 10;
  cfg.max_total_nodes_budget = 10;
  CHECK(run().skipped_due_to_budget);
  ++cfg.max_total_nodes_budget;
  const auto with_area = run();
  CHECK(!with_area.skipped_due_to_budget && with_area.area_rects.size() == 1);
  CHECK(with_area.dummy_node_count == 2);
}

void TestElectricalAutoLayoutPureControlZeroRegression() {
  std::unordered_map<Id, Block> blocks;
  blocks[1] = {1, {200, 140, 260, 180}, {{1, 1.0, 0.5, kRight}}};
  blocks[2] = {
      2, {40, 20, 100, 60}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[3] = {
      3, {360, 40, 420, 80}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[4] = {
      4, {120, 220, 180, 260}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};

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
  const LayoutResult disabled_ref =
      ComputeLayeredLayout(blocks, conns, hints, disabled_cfg, phys_edge_hints);
  const LayoutResult disabled_res =
      ComputeAutoLayout(blocks, conns, hints, disabled_cfg, phys_edge_hints);
  CHECK(disabled_res.primary_route_method == RouteMethod::kLayered);
  check_equal_layout(disabled_res, disabled_ref);
  check_equal_layout(disabled_res, ref);
}

void TestElectricalEquipotentialNetUnionFindAndRailDetection() {
  std::unordered_map<Id, Block> blocks;
  for (Id id = 1; id <= 8; ++id) {
    blocks[id] = {
        id,
        {static_cast<double>(id * 80), 0.0, static_cast<double>(id * 80 + 40),
         40.0},
        {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}, {3, 0.5, 1.0, kDown}}};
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
                                  double grid_snap, bool require_staggered) {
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
    VerifyElectricalRouteGeometry(conns.at(10), r10.points, blocks,
                                  final_rects);
    VerifyElectricalRouteGeometry(conns.at(11), r11.points, blocks,
                                  final_rects);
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
    const std::vector<Id> finalized =
        async_router.ApplyLayeredLayoutAndFallback(
            res.block_rects, res.block_updated_pins, res.layered_routes,
            res.fallback_route_conns, res.primary_route_method,
            &res.route_methods);
    CHECK(finalized.size() == 2);
    const Route& r10 = async_router.view().route(10);
    const Route& r11 = async_router.view().route(11);
    CHECK(r10.status == Status::kValid);
    CHECK(r10.method == RouteMethod::kElectrical);
    CHECK(r11.status == Status::kValid);
    CHECK(r11.method != RouteMethod::kElectrical);
    VerifyElectricalRouteGeometry(conns.at(10), r10.points, blocks,
                                  final_rects);
    VerifyElectricalRouteGeometry(conns.at(11), r11.points, blocks,
                                  final_rects);
  }
}

void TestElectricalMultiPhysicsDomainGuardrail() {
  CHECK(
      SupportsElectricalPotentialAnchoring(LayoutPhysicalDomain::kElectrical));
  CHECK(!SupportsElectricalPotentialAnchoring(LayoutPhysicalDomain::kNone));
  CHECK(
      !SupportsElectricalPotentialAnchoring(LayoutPhysicalDomain::kMechanical));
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
  blocks[1] = {
      1, {0, 0, 40, 40}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[2] = {
      2, {120, 0, 160, 40}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
  blocks[3] = {
      3, {60, 80, 100, 120}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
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
    const std::vector<Id> finalized =
        async_router.ApplyLayeredLayoutAndFallback(
            res.block_rects, res.block_updated_pins, res.layered_routes,
            res.fallback_route_conns, res.primary_route_method,
            &res.route_methods);
    CHECK(finalized.size() == conns.size());
    CHECK(async_router.view().route(10).method == RouteMethod::kLayered);
    CHECK(async_router.view().route(20).method == RouteMethod::kElectrical);
    VerifyElectricalRouteGeometry(conns.at(20),
                                  async_router.view().route(20).points, blocks,
                                  final_rects);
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

  // 2) Self-intersecting Rail candidate without block collision must be
  // rejected into fallback_route_conns and resolved cleanly by
  // LocalOrthogonalRouter.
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
  std::unordered_map<Id, Rect> rects = {{1, blocks.at(1).rect},
                                        {2, blocks.at(2).rect}};
  VerifyElectricalRouteGeometry(conns.at(1), router.route(1).points, blocks,
                                rects);
}

void TestElectricalAllLockedSelfLoopAndLargeFanoutFallback() {
  // 1) All-locked pure electrical graph must still produce valid routes and
  // fallback without silently dropping edges.
  {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = {1, {0, 0, 40, 40}, {{1, 1.0, 0.5, kRight}}};
    blocks[2] = {
        2, {140, 0, 180, 40}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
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
          horiz.push_back({qcoord(a.y), std::min(qcoord(a.x), qcoord(b.x)),
                           std::max(qcoord(a.x), qcoord(b.x))});
        } else if (std::abs(a.x - b.x) <= 1e-6 && std::abs(a.y - b.y) > 1e-3) {
          vert.push_back({qcoord(a.x), std::min(qcoord(a.y), qcoord(b.y)),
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
    hblocks[1] = {
        1,
        {200.0, 200.0, 248.0, 240.0},
        {{1, 1.0, 0.5, kRight}, {2, 0.5, 1.0, kDown}, {3, 0.0, 0.5, kLeft}}};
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
      blocks[id] = {
          id,
          {0.0, 0.0, 44.0, 32.0},
          {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}, {3, 0.5, 1.0, kDown}}};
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
  blocks[3] = {3, {240.0, 0.0, 288.0, 32.0}, {{1, 1.0, 0.5, kRight}}};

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
    const std::vector<Id> finalized =
        async_router.ApplyLayeredLayoutAndFallback(
            res.block_rects, res.block_updated_pins, res.layered_routes,
            res.fallback_route_conns, res.primary_route_method,
            &res.route_methods);
    CHECK(finalized.size() == conns.size());
    for (const auto& kv : conns) {
      CHECK(async_router.view().route(kv.first).status == Status::kValid);
      VerifyElectricalRouteGeometry(kv.second,
                                    async_router.view().route(kv.first).points,
                                    updated_blocks, final_rects);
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
    mblocks[2] = {
        2,
        {100.0, 140.0, 160.0, 164.0},
        {{1, 0.25, 0.0, kUp}, {2, 0.75, 1.0, kDown}, {3, 0.0, 0.3, kLeft}}};
    mblocks[3] = {3, {210.0, 80.0, 258.0, 120.0}, {{1, 0.0, 0.5, kLeft}}};
    // Tight passive neighbor right beside block 2 to stress aspect-swap VPSC.
    mblocks[4] = {4, {135.0, 130.0, 175.0, 170.0}, {{1, 0.5, 1.0, kDown}}};
    mblocks[5] = {5, {135.0, 200.0, 175.0, 232.0}, {{1, 0.5, 0.0, kUp}}};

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

  // Dual-domain (kElectrical + kThermal secondary) connected by kElectrical
  // edge must stay excluded from DC potential anchoring.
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
          kv.first,
          Rect{kv.second.l - hb.label_left_pad - cfg.obstacle_buffer,
               kv.second.t - hb.label_top_pad - cfg.obstacle_buffer,
               kv.second.r + hb.label_right_pad + cfg.obstacle_buffer,
               kv.second.b + hb.label_bottom_pad + cfg.obstacle_buffer});
    }
    VerifyNoBlockOverlap(padded);
  }

  // 2) Extreme +/-1e9 coordinates: finite rects, zero overflow/UB, zero
  // overlap.
  {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = {
        1, {-1e9, -1e9, -1e9 + 48.0, -1e9 + 32.0}, {{1, 1.0, 0.5, kRight}}};
    blocks[2] = {2, {1e9, 1e9, 1e9 + 48.0, 1e9 + 32.0}, {{1, 0.0, 0.5, kLeft}}};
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
  blocks[2] = {
      2,
      {120, 40, 176, 80},
      {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}, {3, 0.5, 1.0, kDown}}};
  blocks[3] = {
      3,
      {240, 0, 296, 40},
      {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}, {3, 0.5, 1.0, kDown}}};
  blocks[4] = {4, {360, 0, 408, 32}, {{1, 0.0, 0.5, kLeft}}};
  blocks[5] = {
      5, {180, 140, 232, 176}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};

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
  const bool rtl_flipped_5 = (flipped_map.count(5) > 0) && flipped_map.at(5);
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
  blocks[1] = {
      1, {0.0, 0.0, 48.0, 40.0}, {{1, 1.0, 0.5, kRight}, {2, 0.5, 1.0, kDown}}};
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
    const BlockLayoutHint h =
        (hit != hints.end()) ? hit->second : BlockLayoutHint{};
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
  const double ltr_cross_len = dist_cross(5, 2, 10, 1, blocks, ltr_ctrl_rects) +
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
  blocks[1] = {
      1,
      {400.0, 200.0, 448.0, 240.0},
      {{1, 1.0, 0.5, kRight}, {2, 0.5, 1.0, kDown}, {3, 0.0, 0.5, kLeft}}};
  blocks[2] = {
      2,
      {100.0, 20.0, 148.0, 60.0},
      {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}, {3, 0.5, 1.0, kDown}}};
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
    padded.emplace_back(kv.first, Rect{kv.second.l - cfg.obstacle_buffer,
                                       kv.second.t - cfg.obstacle_buffer,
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

    const double ta =
        extract_trunk_coord(wire_map.at(10), expect_vertical_trunk);
    const double tb =
        extract_trunk_coord(wire_map.at(11), expect_vertical_trunk);
    const double tc =
        extract_trunk_coord(wire_map.at(12), expect_vertical_trunk);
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
          (void)router.UpdateBlockPins(pu.first, post_blocks.at(pu.first).rect,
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
    blocks[2] = {
        2, {80, 0, 120, 32}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    blocks[3] = {
        3, {160, 0, 200, 32}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    std::unordered_map<Id, Conn> conns;
    conns[1] = {1, 1, 1, 2, 1};
    conns[2] = {2, 2, 2, 3, 1};
    conns[3] = {3, 3, 2, 1, 1};
    verify_netlist_invariance(blocks, conns, {}, {}, {});
  }

  // 2) Pure electrical multi-terminal + rail graph.
  {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = {
        1, {0, 0, 44, 32}, {{1, 1.0, 0.5, kRight}, {2, 0.5, 1.0, kDown}}};
    blocks[2] = {
        2, {100, 0, 144, 32}, {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
    blocks[3] = {
        3, {200, 0, 244, 32}, {{1, 0.0, 0.5, kLeft}, {2, 0.5, 1.0, kDown}}};
    blocks[4] = {
        4, {100, 80, 144, 112}, {{1, 0.5, 0.0, kUp}, {2, 0.5, 1.0, kDown}}};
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
    blocks[1] = {
        1, {0, 0, 44, 32}, {{1, 1.0, 0.5, kRight}, {2, 0.5, 1.0, kDown}}};
    blocks[2] = {
        2, {120, 0, 164, 32}, {{1, 0.0, 0.5, kLeft}, {2, 0.5, 1.0, kDown}}};
    blocks[10] = {
        10, {0, 140, 44, 172}, {{1, 0.5, 0.0, kUp}, {2, 1.0, 0.5, kRight}}};
    blocks[11] = {
        11, {120, 140, 164, 172}, {{1, 0.0, 0.5, kLeft}, {2, 0.5, 0.0, kUp}}};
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
  blocks[1] = {
      1, {0, 0, 50, 40}, {{1, 1.0, 0.5, kRight}, {2, 0.5, 1.0, kDown}}};
  blocks[2] = {
      2, {100, 0, 150, 40}, {{1, 0.0, 0.5, kLeft}, {2, 0.5, 1.0, kDown}}};
  blocks[10] = {
      10, {0, 0, 50, 36}, {{1, 0.5, 0.0, kUp}, {2, 1.0, 0.5, kRight}}};
  blocks[11] = {
      11, {90, 0, 140, 36}, {{1, 0.0, 0.5, kLeft}, {2, 0.5, 0.0, kUp}}};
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

namespace {

std::unordered_map<Id, Block> MakeBoostStageBlocks() {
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
  blocks[5] = {
      5,
      {590.0, 340.0, 642.0, 396.0},
      {{100, 0.0, 0.5, kLeft}, {300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  blocks[6] = {
      6,
      {80.0, 410.0, 128.0, 466.0},
      {{200, 1.0, 0.5, kRight}, {300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  blocks[7] = {
      7,
      {330.0, 170.0, 386.0, 226.0},
      {{100, 0.0, 0.5, kLeft}, {300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  blocks[8] = {
      8,
      {640.0, 440.0, 688.0, 496.0},
      {{200, 1.0, 0.5, kRight}, {300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  blocks[9] = make_shunt(9, 490.0, 360.0);
  blocks[10] = make_shunt(10, 210.0, 220.0);
  return blocks;
}

}  // namespace

void TestElectricalBoostVerticalShuntSourceAndHybridDocking() {
  auto blocks = MakeBoostStageBlocks();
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
  // Vertical shunt CVS(5) sits below spine and leftmost before V_in(6) and
  // A(1).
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
  // Include an upper physical return bus across left corridor so Step(6)
  // docking respects phys_res.layered_routes obstacle buffer without crossing
  // wires.
  blocks[1] = {1,
               {320.0, 140.0, 384.0, 182.0},
               {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  blocks[2] = {2,
               {480.0, 140.0, 544.0, 182.0},
               {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  blocks[3] = {
      3,
      {240.0, 260.0, 292.0, 316.0},
      {{100, 0.0, 0.5, kLeft}, {300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  blocks[4] = {
      4,
      {560.0, 260.0, 610.0, 316.0},
      {{200, 1.0, 0.5, kRight}, {300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  blocks[5] = {5, {244.0, 360.0, 288.0, 396.0}, {{300, 0.5, 0.0, kUp}}};
  // Independent excitation Step(6) -> CVS(3, pin 100).
  blocks[6] = {6, {40.0, 268.0, 96.0, 308.0}, {{200, 1.0, 0.5, kRight}}};
  // Multi-hop feedback loop from V_out(4, 200) -> Sum(7) -> PI(8) -> Comp(9) ->
  // 3(100) Wait: let's feed Comp(9) to a second switch block
  // 10(kUp/kDown/kLeft).
  blocks[10] = {
      10,
      {410.0, 260.0, 466.0, 316.0},
      {{100, 0.0, 0.5, kLeft}, {300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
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
      1, make_route(
             Status::kValid,
             {{100.0, 100.0}, {100.0, 160.0}, {300.0, 160.0}, {300.0, 100.0}}));
  router.RestoreRoute(
      2, make_route(
             Status::kValid,
             {{200.0, 100.0}, {200.0, 160.0}, {300.0, 160.0}, {300.0, 100.0}}));
  router.RestoreRoute(
      3, make_route(
             Status::kValid,
             {{40.0, 120.0}, {40.0, 160.0}, {360.0, 160.0}, {360.0, 120.0}}));

  router.SetEquipotentialNetIds(
      {{1, 0x8000000000000001ULL}, {2, 0x8000000000000001ULL}});

  // Full-graph nudge: conn 1 and conn 2 belong to the same physical net so
  // they MUST remain collinear on a single shared bus while separating from 3.
  (void)ChannelNudger::Nudge(&router, {1, 2, 3}, true);
  CHECK(router.route(1).points.size() >= 4 &&
        router.route(2).points.size() >= 4);
  const double bus_y1 = router.route(1).points[1].y;
  const double bus_y2 = router.route(2).points[1].y;
  const double sep_y3 = router.route(3).points[1].y;
  CHECK(std::abs(bus_y1 - bus_y2) <= 1e-6);
  CHECK(std::abs(sep_y3 - bus_y1) >= cfg.nudge_distance - 1.0);

  // Incremental drag of source 1: restore conn 1 to its collinear sibling conn
  // 2 and verify incremental nudge keeps conn 1 & conn 2 unified on bus_y2.
  router.RestoreRoute(1, make_route(Status::kValid, {{100.0, 100.0},
                                                     {100.0, bus_y2},
                                                     {300.0, bus_y2},
                                                     {300.0, 100.0}}));
  (void)ChannelNudger::Nudge(&router, {1}, false);
  CHECK(std::abs(router.route(1).points[1].y - bus_y2) <= 1e-6);

  // Async path regression: idle SetEquipotentialNetIds + StartAll + Move +
  // Settle must not self-deadlock and must keep conn 1 & conn 2 unified.
  {
    LocalOrthogonalRouter async_init(cfg);
    async_init.AddBlock(
        {1, {80.0, 60.0, 120.0, 100.0}, {{400, 0.5, 1.0, kDown}}});
    async_init.AddBlock(
        {2, {180.0, 60.0, 220.0, 100.0}, {{400, 0.5, 1.0, kDown}}});
    async_init.AddBlock(
        {3, {280.0, 60.0, 320.0, 100.0}, {{400, 0.5, 1.0, kDown}}});
    async_init.AddBlock(
        {4, {20.0, 60.0, 60.0, 100.0}, {{400, 0.5, 1.0, kDown}}});
    async_init.AddBlock(
        {5, {340.0, 60.0, 380.0, 100.0}, {{400, 0.5, 1.0, kDown}}});
    async_init.AddConnector({1, 1, 400, 3, 400});
    async_init.AddConnector({2, 2, 400, 3, 400});
    async_init.AddConnector({3, 4, 400, 5, 400});
    async_init.RestoreRoute(1, make_route(Status::kValid, {{100.0, 100.0},
                                                           {100.0, 116.0},
                                                           {300.0, 116.0},
                                                           {300.0, 100.0}}));
    async_init.RestoreRoute(2, make_route(Status::kValid, {{200.0, 100.0},
                                                           {200.0, 116.0},
                                                           {300.0, 116.0},
                                                           {300.0, 100.0}}));
    async_init.RestoreRoute(
        3, make_route(
               Status::kValid,
               {{40.0, 100.0}, {40.0, 116.0}, {360.0, 116.0}, {360.0, 100.0}}));

    AsyncLocalRouter async_router(std::move(async_init));
    async_router.SetEquipotentialNetIds(
        {{1, 0x8000000000000001ULL}, {2, 0x8000000000000001ULL}});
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
  auto blocks = MakeBoostStageBlocks();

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

  const double spine_axis_y = fr.at(1).t + 0.5 * (fr.at(1).b - fr.at(1).t);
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
    if (cid <= 2)
      phys_nets[cid] = 0x8000000000000001ULL;
    else if (cid <= 5)
      phys_nets[cid] = 0x8000000000000000ULL + cid;
    else if (cid == 6)
      phys_nets[cid] = 0x8000000000000005ULL;
    else if (cid <= 9)
      phys_nets[cid] = 0x8000000000000007ULL;
    else
      phys_nets[cid] = 0x800000000000000AULL;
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
    const LayoutResult res = ComputeLayeredLayout(blocks, conns, {}, cfg, {});
    CHECK(res.block_rects.size() == blocks.size());
    const auto final_rects = BuildFinalRectMap(blocks, res);
    std::vector<std::pair<Id, Rect>> padded;
    for (const auto& kv : final_rects) {
      padded.emplace_back(kv.first, Rect{kv.second.l - cfg.obstacle_buffer,
                                         kv.second.t - cfg.obstacle_buffer,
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
  // (Step h=42 -> V_in_src h=52, Pulse h=42 -> IGBT h=52) must align exact pin
  // Y and emit 2-pt horizontal straight lines.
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
    blocks[5] = {
        5,
        {590.0, 340.0, 642.0, 392.0},
        {{100, 0.0, 0.5, kLeft}, {300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
    blocks[6] = {6,
                 {80.0, 410.0, 128.0, 462.0},
                 {{200, 1.0, 0.5, kRight},
                  {300, 0.5, 0.0, kUp},
                  {400, 0.5, 1.0, kDown}}};
    blocks[7] = {
        7,
        {330.0, 170.0, 386.0, 222.0},
        {{100, 0.0, 0.5, kLeft}, {300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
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
      {0, 1},   {0, 1},  {1, 2}, {2, 3}, {3, 7}, {7, 11},
      {11, 10}, {10, 9}, {9, 8}, {8, 4}, {4, 0}, {4, 5},
      {5, 6},   {6, 7},  {1, 5}, {5, 9}, {2, 6}, {6, 10},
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
  const double br_sep =
      std::hypot(0.5 * (br0.l + br0.r) - 0.5 * (br1.l + br1.r),
                 0.5 * (br0.t + br0.b) - 0.5 * (br1.t + br1.b));
  CHECK(br_sep >= 40.0);

  // Hubs must reassign pins onto multiple sides rather than keeping all pins on
  // Left.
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
    const double dc_sep = std::hypot(0.5 * (ra.l + ra.r) - 0.5 * (rb.l + rb.r),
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
    // OptimizePhysicalOrientations, and block_updated_pins has unique block
    // IDs.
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
    for (const auto& kv : res.layered_routes)
      routes_by_id[kv.first] = kv.second;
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
  // terminal 20.100) are allowed to share collinear trunk segments without
  // being rejected by AcceptedOrthoWireIndex.
  {
    std::unordered_map<Id, Block> net_blocks;
    std::unordered_map<Id, Conn> net_conns;
    std::unordered_map<Id, BlockLayoutHint> net_hints;
    std::unordered_map<Id, EdgeLayoutHint> net_eh;
    net_blocks[20] = {20, {0.0, 40.0, 120.0, 120.0}, {{100, 1.0, 0.5, kRight}}};
    net_blocks[21] = {
        21, {240.0, 40.0, 360.0, 120.0}, {{100, 0.0, 0.5, kLeft}}};
    net_blocks[22] = {
        22, {240.0, 180.0, 360.0, 260.0}, {{100, 0.0, 0.5, kLeft}}};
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

void TestElectricalEdgeLabelWidthSpacing() {
  LayoutConfig cfg;
  cfg.enable_electrical_layout = true;
  cfg.auto_rotate_physical_components = false;

  // Part A: 2-node three-phase bundle with edge label_width hints.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;

    blocks[1] = {1,
                 {300.0, 20.0, 380.0, 120.0},
                 {{200, 1.0, 0.2, kRight},
                  {201, 1.0, 0.5, kRight},
                  {202, 1.0, 0.8, kRight}}};
    blocks[2] = {2,
                 {40.0, 180.0, 120.0, 280.0},
                 {{100, 0.0, 0.2, kLeft},
                  {101, 0.0, 0.5, kLeft},
                  {102, 0.0, 0.8, kLeft}}};
    BlockLayoutHint h_src;
    h_src.is_physical = true;
    h_src.physical_domain = LayoutPhysicalDomain::kElectrical;
    h_src.electrical_role = ElectricalRole::kSource;
    h_src.orientation_locked = true;
    hints[1] = h_src;

    BlockLayoutHint h_ld;
    h_ld.is_physical = true;
    h_ld.physical_domain = LayoutPhysicalDomain::kElectrical;
    h_ld.electrical_role = ElectricalRole::kLoad;
    h_ld.orientation_locked = true;
    hints[2] = h_ld;

    for (Id i = 0; i < 3; ++i) {
      const Id cid = static_cast<Id>(1u + i);
      conns[cid] = {cid, 1, static_cast<Id>(200u + i), 2,
                    static_cast<Id>(100u + i)};
      EdgeLayoutHint e;
      e.is_physical = true;
      e.physical_domain = LayoutPhysicalDomain::kElectrical;
      e.label_width = 56.0;
      e.label_height = 16.0;
      eh[cid] = e;
    }

    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 2);
    CHECK(res.fallback_route_conns.empty());
    VerifyNoBlockOverlap(res.block_rects);

    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    const Rect& r1 = rmap.at(1);
    const Rect& r2 = rmap.at(2);
    const double gap = r2.l - r1.r;
    CHECK(gap >= 56.0 + 24.0);
  }

  // Part B: Track A ladder with wide label_width on a series spine wire.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;

    blocks[1] = {1,
                 {0.0, 0.0, 56.0, 72.0},
                 {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
    blocks[2] = {2,
                 {100.0, 0.0, 176.0, 44.0},
                 {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
    blocks[3] = {3,
                 {200.0, 0.0, 276.0, 44.0},
                 {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
    blocks[4] = {4,
                 {300.0, 0.0, 356.0, 72.0},
                 {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
    blocks[5] = {5, {0.0, 160.0, 44.0, 44.0}, {{300, 0.5, 0.0, kUp}}};

    auto set_h = [&](Id id, ElectricalRole role) {
      BlockLayoutHint lh;
      lh.is_physical = true;
      lh.physical_domain = LayoutPhysicalDomain::kElectrical;
      lh.electrical_role = role;
      lh.orientation_locked = true;
      hints[id] = lh;
    };
    set_h(1, ElectricalRole::kSource);
    set_h(2, ElectricalRole::kAuto);
    set_h(3, ElectricalRole::kBreakerSwitch);
    set_h(4, ElectricalRole::kLoad);
    set_h(5, ElectricalRole::kGroundRef);

    auto add_w = [&](Id cid, Id sb, Id sp, Id db, Id dp, double lw) {
      conns[cid] = {cid, sb, sp, db, dp};
      EdgeLayoutHint e;
      e.is_physical = true;
      e.physical_domain = LayoutPhysicalDomain::kElectrical;
      e.label_width = lw;
      e.label_height = lw > 0.0 ? 16.0 : 0.0;
      eh[cid] = e;
    };
    add_w(1, 1, 300, 2, 100, 0.0);
    add_w(2, 2, 200, 3, 100, 72.0);
    add_w(3, 3, 200, 4, 300, 0.0);
    add_w(4, 1, 400, 5, 300, 0.0);
    add_w(5, 4, 400, 5, 300, 0.0);

    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 5);
    CHECK(res.fallback_route_conns.empty());
    VerifyNoBlockOverlap(res.block_rects);

    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    const double gap23 = rmap.at(3).l - rmap.at(2).r;
    CHECK(gap23 >= 72.0 + 24.0);
  }
}

void TestElectricalTrackBParallelTwinHorizontalSpread() {
  // General Track B non-ladder topology (two parallel vertical shunts sharing
  // the same upper/lower nets in a 3-way branch with a second source branch,
  // without any kIsolationBarrier) must place parallel twins side-by-side
  // horizontally rather than stacking them vertically via VPSC.
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> eh;

  blocks[1] = {1,
               {0.0, 0.0, 56.0, 72.0},
               {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  blocks[2] = {2,
               {0.0, 0.0, 76.0, 44.0},
               {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  blocks[3] = {3,
               {0.0, 0.0, 76.0, 44.0},
               {{100, 0.0, 0.5, kLeft},
                {200, 1.0, 0.3, kRight},
                {201, 1.0, 0.7, kRight}}};
  blocks[4] = {4,
               {0.0, 0.0, 56.0, 72.0},
               {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  blocks[5] = {5,
               {0.0, 0.0, 56.0, 72.0},
               {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  blocks[6] = {6,
               {0.0, 0.0, 76.0, 44.0},
               {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  blocks[7] = {7, {0.0, 0.0, 44.0, 44.0}, {{300, 0.5, 0.0, kUp}}};

  auto set_h = [&](Id id, ElectricalRole role) {
    BlockLayoutHint lh;
    lh.is_physical = true;
    lh.physical_domain = LayoutPhysicalDomain::kElectrical;
    lh.electrical_role = role;
    lh.orientation_locked = true;
    hints[id] = lh;
  };
  set_h(1, ElectricalRole::kSource);
  set_h(2, ElectricalRole::kAuto);
  set_h(3, ElectricalRole::kBreakerSwitch);
  set_h(4, ElectricalRole::kAuto);
  set_h(5, ElectricalRole::kLoad);
  set_h(6, ElectricalRole::kSensor);
  set_h(7, ElectricalRole::kGroundRef);

  auto add_w = [&](Id cid, Id sb, Id sp, Id db, Id dp) {
    conns[cid] = {cid, sb, sp, db, dp};
    eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  };
  // Force Track B via a 3-pin switch splitting to a sensor branch and a twin
  // shunt pair (4: C_flt, 5: R_ld) on the same (upper_net, gnd_net).
  add_w(1, 1, 300, 2, 100);
  add_w(2, 2, 200, 3, 100);
  add_w(3, 3, 200, 4, 300);
  add_w(4, 3, 200, 5, 300);
  add_w(5, 3, 201, 6, 100);
  add_w(6, 6, 200, 7, 300);
  add_w(7, 1, 400, 7, 300);
  add_w(8, 4, 400, 7, 300);
  add_w(9, 5, 400, 7, 300);

  LayoutConfig cfg;
  cfg.enable_electrical_layout = true;
  cfg.auto_rotate_physical_components = false;
  const LayoutResult res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
  CHECK(res.block_rects.size() == blocks.size());
  CHECK(res.fallback_route_conns.empty());
  VerifyNoBlockOverlap(res.block_rects);

  std::unordered_map<Id, Rect> rmap;
  for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
  const Rect& r_c = rmap.at(4);
  const Rect& r_r = rmap.at(5);
  const double cx_c = 0.5 * (r_c.l + r_c.r);
  const double cy_c = 0.5 * (r_c.t + r_c.b);
  const double cx_r = 0.5 * (r_r.l + r_r.r);
  const double cy_r = 0.5 * (r_r.t + r_r.b);
  CHECK(cx_c < cx_r);
  CHECK(r_r.l - r_c.r >= 20.0);
  CHECK(std::abs(cy_c - cy_r) <= 20.0);
}

void TestElectricalIsolatedConverterSegmentedLadder() {
  // General multi-component circuit: a labeled three-phase bundle alongside an
  // isolated DC-DC converter (kIsolationBarrier splitting primary & secondary
  // ground domains, with parallel vertical secondary shunts C_sec and R_sec).
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> eh;

  // Component 1: Three-phase source (1) -> Three-phase load (2)
  blocks[1] = {1,
               {420.0, 20.0, 500.0, 120.0},
               {{200, 1.0, 0.2, kRight},
                {201, 1.0, 0.5, kRight},
                {202, 1.0, 0.8, kRight}}};
  blocks[2] = {
      2,
      {80.0, 180.0, 160.0, 280.0},
      {{100, 0.0, 0.2, kLeft}, {101, 0.0, 0.5, kLeft}, {102, 0.0, 0.8, kLeft}}};

  // Component 2: Isolated converter (V_pri=3, R_pri=4, GND_pri=5, T1=6,
  // D_sec=7, C_sec=8, R_sec=9, GND_sec=10)
  blocks[3] = {3,
               {680.0, 240.0, 736.0, 312.0},
               {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  blocks[4] = {4,
               {220.0, 360.0, 296.0, 404.0},
               {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  blocks[5] = {5, {540.0, 430.0, 584.0, 474.0}, {{300, 0.5, 0.0, kUp}}};
  blocks[6] = {6,
               {380.0, 220.0, 464.0, 284.0},
               {{100, 0.0, 0.3, kLeft},
                {101, 0.0, 0.7, kLeft},
                {200, 1.0, 0.3, kRight},
                {201, 1.0, 0.7, kRight}}};
  blocks[7] = {7,
               {100.0, 440.0, 176.0, 484.0},
               {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  blocks[8] = {8,
               {760.0, 80.0, 816.0, 152.0},
               {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  blocks[9] = {9,
               {580.0, 40.0, 636.0, 112.0},
               {{300, 0.5, 0.0, kUp}, {400, 0.5, 1.0, kDown}}};
  blocks[10] = {10, {820.0, 400.0, 864.0, 444.0}, {{300, 0.5, 0.0, kUp}}};

  auto set_h = [&](Id id, ElectricalRole role) {
    BlockLayoutHint lh;
    lh.is_physical = true;
    lh.physical_domain = LayoutPhysicalDomain::kElectrical;
    lh.electrical_role = role;
    lh.orientation_locked = true;
    hints[id] = lh;
  };
  set_h(1, ElectricalRole::kSource);
  set_h(2, ElectricalRole::kLoad);
  set_h(3, ElectricalRole::kSource);
  set_h(4, ElectricalRole::kAuto);
  set_h(5, ElectricalRole::kGroundRef);
  set_h(6, ElectricalRole::kIsolationBarrier);
  set_h(7, ElectricalRole::kBreakerSwitch);
  set_h(8, ElectricalRole::kAuto);
  set_h(9, ElectricalRole::kLoad);
  set_h(10, ElectricalRole::kGroundRef);

  auto add_w = [&](Id cid, Id sb, Id sp, Id db, Id dp, double lw) {
    conns[cid] = {cid, sb, sp, db, dp};
    EdgeLayoutHint e;
    e.is_physical = true;
    e.physical_domain = LayoutPhysicalDomain::kElectrical;
    e.label_width = lw;
    e.label_height = lw > 0.0 ? 16.0 : 0.0;
    eh[cid] = e;
  };
  add_w(1, 1, 200, 2, 100, 56.0);
  add_w(2, 1, 201, 2, 101, 56.0);
  add_w(3, 1, 202, 2, 102, 56.0);
  add_w(4, 3, 300, 4, 100, 0.0);
  add_w(5, 4, 200, 6, 100, 0.0);
  add_w(6, 3, 400, 6, 101, 0.0);
  add_w(7, 3, 400, 5, 300, 0.0);
  add_w(8, 6, 200, 7, 100, 0.0);
  add_w(9, 7, 200, 8, 300, 0.0);
  add_w(10, 7, 200, 9, 300, 0.0);
  add_w(11, 6, 201, 10, 300, 0.0);
  add_w(12, 8, 400, 10, 300, 0.0);
  add_w(13, 9, 400, 10, 300, 0.0);

  LayoutConfig cfg;
  cfg.enable_electrical_layout = true;
  cfg.auto_rotate_physical_components = false;
  const LayoutResult res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
  CHECK(res.block_rects.size() == blocks.size());
  CHECK(res.fallback_route_conns.empty());
  VerifyNoBlockOverlap(res.block_rects);

  std::unordered_map<Id, Rect> rmap;
  for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
  auto cx = [&](Id id) { return 0.5 * (rmap.at(id).l + rmap.at(id).r); };
  auto cy = [&](Id id) { return 0.5 * (rmap.at(id).t + rmap.at(id).b); };

  // 1. Three-phase bundle clears label width.
  CHECK(rmap.at(2).l - rmap.at(1).r >= 56.0 + 24.0);

  // 2. Primary-left -> T1 -> Secondary-right segmented ladder ordering.
  CHECK(cx(3) < cx(4));
  CHECK(cx(4) < cx(6));
  CHECK(cx(6) < cx(7));
  CHECK(cx(7) < cx(8));
  CHECK(cx(8) < cx(9));

  // 3. Upper series trunk (R_pri, D_sec) stays horizontally aligned (no Track B
  // diagonal staircase distortion).
  CHECK(std::abs(cy(4) - cy(7)) <= 20.0);

  // 4. Parallel secondary shunts (C_sec, R_sec) sit side-by-side horizontally.
  CHECK(std::abs(cy(8) - cy(9)) <= 20.0);
  CHECK(rmap.at(9).l - rmap.at(8).r >= 20.0);

  // 5. Primary & secondary ground symbols sit beneath their respective domains.
  CHECK(cx(5) < cx(6));
  CHECK(cx(10) > cx(6));
  CHECK(rmap.at(5).t > rmap.at(6).b);
  CHECK(rmap.at(10).t > rmap.at(6).b);
}

void TestHybridLayoutCentroidRecenteringAndPhysicalAreas() {
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
  std::unordered_map<Id, Id> area_parent_map;

  // Control loop placed at the top (Area 10), physical plant at the bottom
  // (Area 20), matching the full-feature showcase geometry.
  blocks[1] = {1, {60, 80, 110, 110}, {{200, 1.0, 0.5, kRight}}};
  blocks[2] = {2,
               {200, 75, 260, 115},
               {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  blocks[3] = {3, {340, 80, 410, 115}, {{100, 0.0, 0.5, kLeft}}};
  blocks[12] = {12,
                {80, 326, 176, 378},
                {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  blocks[13] = {13,
                {250, 326, 342, 378},
                {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};

  conns[1] = {1, 1, 200, 2, 100};
  conns[2] = {2, 2, 200, 3, 100};
  conns[12] = {12, 12, 200, 13, 100};

  for (Id id : {Id{1}, Id{2}, Id{3}}) {
    hints[id].area_id = 10;
  }
  for (Id id : {Id{12}, Id{13}}) {
    hints[id].is_physical = true;
    hints[id].physical_domain = LayoutPhysicalDomain::kElectrical;
    hints[id].area_id = 20;
  }
  hints[13].secondary_physical_domain = LayoutPhysicalDomain::kMechanical;

  edge_hints[12] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};

  Rect orig_bbox = blocks.at(1).rect;
  for (const auto& kv : blocks) {
    orig_bbox.l = std::min(orig_bbox.l, kv.second.rect.l);
    orig_bbox.t = std::min(orig_bbox.t, kv.second.rect.t);
    orig_bbox.r = std::max(orig_bbox.r, kv.second.rect.r);
    orig_bbox.b = std::max(orig_bbox.b, kv.second.rect.b);
  }

  LayoutConfig cfg;
  cfg.enable_electrical_layout = true;
  cfg.respect_areas = true;
  const LayoutResult res =
      ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints, area_parent_map);
  CHECK(!res.skipped_due_to_budget);
  CHECK(!res.skipped_by_quality_gate);
  CHECK(res.block_rects.size() == blocks.size());
  VerifyNoBlockOverlap(res.block_rects);

  std::unordered_map<Id, Rect> rmap = BuildFinalRectMap(blocks, res);
  Rect new_bbox = rmap.at(1);
  for (const auto& kv : rmap) {
    new_bbox.l = std::min(new_bbox.l, kv.second.l);
    new_bbox.t = std::min(new_bbox.t, kv.second.t);
    new_bbox.r = std::max(new_bbox.r, kv.second.r);
    new_bbox.b = std::max(new_bbox.b, kv.second.b);
  }
  const double orig_cx = 0.5 * (orig_bbox.l + orig_bbox.r);
  const double orig_cy = 0.5 * (orig_bbox.t + orig_bbox.b);
  const double new_cx = 0.5 * (new_bbox.l + new_bbox.r);
  const double new_cy = 0.5 * (new_bbox.t + new_bbox.b);
  const double tol = std::max(1.0, cfg.grid_snap) + 1e-6;
  CHECK(std::abs(new_cx - orig_cx) <= tol);
  CHECK(std::abs(new_cy - orig_cy) <= tol);

  std::unordered_map<Id, Rect> amap;
  for (const auto& akv : res.area_rects) {
    amap[akv.first] = akv.second;
  }
  CHECK(amap.count(10) == 1 && amap.count(20) == 1);
  const Rect& a10 = amap.at(10);
  const Rect& a20 = amap.at(20);
  for (Id id : {Id{1}, Id{2}, Id{3}}) {
    const Rect& r = rmap.at(id);
    CHECK(a10.l <= r.l && a10.r >= r.r && a10.t <= r.t && a10.b >= r.b);
  }
  for (Id id : {Id{12}, Id{13}}) {
    const Rect& r = rmap.at(id);
    CHECK(a20.l <= r.l && a20.r >= r.r && a20.t <= r.t && a20.b >= r.b);
  }
  CHECK(!a10.Intersects(a20));
  VerifyDisjointRoutesAndFallback(res, conns);

  // Cyclic parent map across multiple seeds must terminate cleanly, and an
  // active physical Area must also enclose locked member blocks.
  std::unordered_map<Id, Block> phys_only_blocks;
  phys_only_blocks[101] = {101, {0, 0, 60, 40}, {{200, 1.0, 0.5, kRight}}};
  phys_only_blocks[102] = {102, {320, 40, 380, 80}, {{100, 0.0, 0.5, kLeft}}};
  std::unordered_map<Id, Conn> phys_only_conns;
  phys_only_conns[1] = {1, 101, 200, 102, 100};
  std::unordered_map<Id, BlockLayoutHint> phys_only_hints;
  phys_only_hints[101].is_physical = true;
  phys_only_hints[101].physical_domain = LayoutPhysicalDomain::kElectrical;
  phys_only_hints[101].area_id = 30;
  phys_only_hints[102].is_physical = true;
  phys_only_hints[102].physical_domain = LayoutPhysicalDomain::kElectrical;
  phys_only_hints[102].area_id = 30;
  phys_only_hints[102].locked = true;
  std::unordered_map<Id, EdgeLayoutHint> phys_only_eh;
  phys_only_eh[1] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  std::unordered_map<Id, Id> cyclic_parents{{30, 31}, {31, 30}};
  const LayoutResult cyc_res = ComputeElectricalLayout(
      phys_only_blocks, phys_only_conns, phys_only_hints, cfg, phys_only_eh,
      cyclic_parents);
  CHECK(cyc_res.block_rects.size() == 1);
  const auto cyc_rmap = BuildFinalRectMap(phys_only_blocks, cyc_res);
  bool found_area30 = false;
  for (const auto& akv : cyc_res.area_rects) {
    if (akv.first == 30) {
      found_area30 = true;
      const Rect& r101 = cyc_rmap.at(101);
      const Rect& r102 = cyc_rmap.at(102);
      CHECK(akv.second.l <= r101.l && akv.second.r >= r101.r &&
            akv.second.t <= r101.t && akv.second.b >= r101.b);
      CHECK(akv.second.l <= r102.l && akv.second.r >= r102.r &&
            akv.second.t <= r102.t && akv.second.b >= r102.b);
    }
  }
  CHECK(found_area30);
}

}  // namespace localroute
