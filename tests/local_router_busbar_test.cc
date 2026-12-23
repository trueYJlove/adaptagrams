// L0 busbar single-line diagram (SLD) and substation layout test suite.
// Verifies IEEE 9-bus, 32-bay substation, double-busbar, and 3k/5k grid cases.
// See docs/guide/15_testing_and_benchmarks.md

#include "local_router_test_helpers.h"
#include "provincial_grid_fixture.h"

namespace localroute {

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
    blocks[id] = {
        id, {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0}, std::move(pins)};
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
    blocks[id] = {
        id,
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

  // Generators SM_1..3, Transformers T1..3, Loads 1..3, Lines 4_5..8_9,
  // Fault_A/B/C + R + GND.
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

#if LOCALROUTE_ENABLE_PERF_ASSERT
  CHECK(res.elapsed_ms < 5.0);
#endif
  CHECK(res.block_rects.size() == 29);
  CHECK(res.fallback_route_conns.empty());
  CHECK(res.layered_routes.size() == 31);
  VerifyDisjointRoutesAndFallback(res, conns);
  VerifyAllElectricalRoutesGeometry(blocks, conns, res);

  std::unordered_map<Id, Rect> rect_by_id;
  for (const auto& kv : res.block_rects) {
    rect_by_id[kv.first] = kv.second;
  }
  // 1) Zero node overlaps.
  for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
    const Rect& a = res.block_rects[i].second;
    for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
      const Rect& b = res.block_rects[j].second;
      const bool sep = (a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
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
  for (Id cid : {Id{1},  Id{2},  Id{3},  Id{4},  Id{5},  Id{6},  Id{7},  Id{8},
                 Id{9},  Id{10}, Id{11}, Id{12}, Id{13}, Id{14}, Id{15}, Id{20},
                 Id{21}, Id{23}, Id{24}, Id{25}, Id{26}, Id{27}, Id{31}}) {
    if (pt_counts[cid] == 2) {
      ++straight_count;
    }
  }
  CHECK(straight_count >= 18);
  // Key corner transitions and vertical Load_3 must have minimal bends:
  // Line5_7->Bus7 (cid 17) <= 1 bend, Line6_9->Bus9 (cid 19) <= 1 bend,
  // Bus8->Load_3 (cid 22) exits Bus8's long edge cleanly (long-edge exit, <= 3
  // bends, 5 pts).
  CHECK(pt_counts[17] <= 3);
  CHECK(pt_counts[19] <= 3);
  CHECK(pt_counts[22] <= 5);

  // Verify disabling Track C bypasses cleanly without failure.
  cfg.enable_busbar_sld_layout = false;
  const LayoutResult off_res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(off_res.block_rects.size() == 29);
  VerifyDisjointRoutesAndFallback(off_res, conns);
  VerifyAllElectricalRoutesGeometry(blocks, conns, off_res);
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
    blocks[id] = {
        id, {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0}, std::move(pins)};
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
    blocks[id] = {
        id,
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
#if LOCALROUTE_ENABLE_PERF_ASSERT
  CHECK(res.elapsed_ms < 5.0);
#endif
  CHECK(res.block_rects.size() == blocks.size());
  CHECK(res.fallback_route_conns.empty());
  CHECK(res.layered_routes.size() == conns.size());
  VerifyDisjointRoutesAndFallback(res, conns);
  VerifyAllElectricalRoutesGeometry(blocks, conns, res);

  std::unordered_map<Id, Rect> rect_by_id;
  for (const auto& kv : res.block_rects) {
    rect_by_id[kv.first] = kv.second;
  }
  for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
    const Rect& a = res.block_rects[i].second;
    for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
      const Rect& b = res.block_rects[j].second;
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) || (a.b <= b.t - 1.0) ||
            (b.b <= a.t - 1.0));
    }
  }
  auto cy = [&](Id id) {
    const Rect& r = rect_by_id.at(id);
    return 0.5 * (r.t + r.b);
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
  s_blocks[1] = {1,
                 {197.0, 140.0, 203.0, 260.0},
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
  VerifyDisjointRoutesAndFallback(sres, s_conns);
  VerifyAllElectricalRoutesGeometry(s_blocks, s_conns, sres);
  std::unordered_map<Id, Rect> sr;
  for (const auto& kv : sres.block_rects) sr[kv.first] = kv.second;
  CHECK((sr.at(1).b - sr.at(1).t) > (sr.at(1).r - sr.at(1).l) + 10.0);
  CHECK(0.5 * (sr.at(2).l + sr.at(2).r) < 0.5 * (sr.at(1).l + sr.at(1).r));
  CHECK(0.5 * (sr.at(3).l + sr.at(3).r) > 0.5 * (sr.at(1).l + sr.at(1).r));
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
    blocks[id] = {
        id, {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0}, std::move(pins)};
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
  VerifyDisjointRoutesAndFallback(res, conns);
  VerifyAllElectricalRoutesGeometry(blocks, conns, res);
  std::unordered_map<Id, Rect> rmap;
  for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
  for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
    const Rect& a = res.block_rects[i].second;
    for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
      const Rect& b = res.block_rects[j].second;
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) || (a.b <= b.t - 1.0) ||
            (b.b <= a.t - 1.0));
    }
  }
  // Double-circuit lines 11 and 12 must occupy distinct parallel lanes.
  const Rect& d1 = rmap.at(11);
  const Rect& d2 = rmap.at(12);
  const double dist_dc = std::hypot(0.5 * (d1.l + d1.r) - 0.5 * (d2.l + d2.r),
                                    0.5 * (d1.t + d1.b) - 0.5 * (d2.t + d2.b));
  CHECK(dist_dc >= 20.0);

  // Part B: Core BCC containing a degree-3 non-busbar hub + radial load off
  // hub.
  std::unordered_map<Id, Block> h_blocks;
  std::unordered_map<Id, Conn> h_conns;
  std::unordered_map<Id, BlockLayoutHint> h_hints;
  std::unordered_map<Id, EdgeLayoutHint> h_eh;
  auto h_bus = [&](Id id, double cx, double cy) {
    h_blocks[id] = {id,
                    {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0},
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
  h_blocks[10] = {
      10,
      {290.0, 140.0, 330.0, 180.0},
      {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}, {300, 0.5, 0.0, kUp}}};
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
  VerifyDisjointRoutesAndFallback(hres, h_conns);
  VerifyAllElectricalRoutesGeometry(h_blocks, h_conns, hres);
  std::unordered_map<Id, Rect> hr;
  for (const auto& kv : hres.block_rects) hr[kv.first] = kv.second;
  for (std::size_t i = 0; i < hres.block_rects.size(); ++i) {
    const Rect& a = hres.block_rects[i].second;
    for (std::size_t j = i + 1; j < hres.block_rects.size(); ++j) {
      const Rect& b = hres.block_rects[j].second;
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) || (a.b <= b.t - 1.0) ||
            (b.b <= a.t - 1.0));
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
  VerifyDisjointRoutesAndFallback(res, conns);
  VerifyAllElectricalRoutesGeometry(blocks, conns, res);
  for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
    const Rect& a = res.block_rects[i].second;
    CHECK(std::isfinite(a.l) && std::isfinite(a.t) && std::isfinite(a.r) &&
          std::isfinite(a.b));
    for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
      const Rect& b = res.block_rects[j].second;
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) || (a.b <= b.t - 1.0) ||
            (b.b <= a.t - 1.0));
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
  blocks[2] = {
      2,
      {240.0, 40.0, 360.0, 46.0},
      {{1000, 0.2, 0.0, kUp}, {1001, 0.8, 1.0, kDown}, {9998, 0.5, 0.0, kUp}}};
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
  // Extra 3 radial loads off Bus1 so Bus1 gets rotated and has 5 connected
  // feeders.
  for (Id lid = 20; lid <= 22; ++lid) {
    blocks[lid] = {lid,
                   {20.0 * static_cast<double>(lid), 300.0,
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
  VerifyDisjointRoutesAndFallback(res, conns);
  VerifyAllElectricalRoutesGeometry(blocks, conns, res);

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

  // Contract 2: Bus2 allow_busbar_pin_slide=false keeps posed pin coordinates
  // verbatim.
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

  // Contract 3: Native vertical locked Bus3 stays vertical; masked Bus4 stays
  // horizontal.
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
  VerifyDisjointRoutesAndFallback(nres, conns);
  VerifyAllElectricalRoutesGeometry(blocks, conns, nres);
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
  VerifyDisjointRoutesAndFallback(res, conns);
  VerifyAllElectricalRoutesGeometry(blocks, conns, res);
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
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) || (a.b <= b.t - 1.0) ||
            (b.b <= a.t - 1.0));
    }
  }
  // Busbar cross-domain control pin 2001 must stay rotated consistently with
  // qt.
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
    blocks[id] = {
        id,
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

  // 3 complete 3/2 bays: Bus_I -> CB*1 -> CB*2 -> CB*3 -> Bus_II, plus 2 T-taps
  // each.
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

#if LOCALROUTE_ENABLE_PERF_ASSERT
  CHECK(res.elapsed_ms < 15.0);
#endif
  CHECK(res.block_rects.size() == 23);
  CHECK(res.fallback_route_conns.empty());
  CHECK(res.layered_routes.size() == 24);
  VerifyDisjointRoutesAndFallback(res, conns);
  VerifyAllElectricalRoutesGeometry(blocks, conns, res);

  std::unordered_map<Id, Rect> rmap;
  for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
  for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
    const Rect& a = res.block_rects[i].second;
    for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
      const Rect& b = res.block_rects[j].second;
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) || (a.b <= b.t - 1.0) ||
            (b.b <= a.t - 1.0));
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

  // A valid middle breaker and its feeder tap pin may both have ID zero.
  auto zero_blocks = blocks;
  auto zero_hints = hints;
  auto zero_conns = conns;
  zero_blocks[0] = blocks.at(12);
  zero_blocks.at(0).id = 0;
  zero_blocks.erase(12);
  zero_hints[0] = hints.at(12);
  zero_hints.erase(12);
  for (auto& pin : zero_blocks.at(0).pins) {
    if (pin.id == 200) pin.id = 0;
  }
  for (auto& kv : zero_conns) {
    auto& c = kv.second;
    if (c.src == 12) {
      c.src = 0;
      if (c.sp == 200) c.sp = 0;
    }
    if (c.dst == 12) c.dst = 0;
  }
  const auto zero =
      ComputeAutoLayout(zero_blocks, zero_conns, zero_hints, cfg, edge_hints);
  CHECK(zero.fallback_route_conns.empty());
  VerifyDisjointRoutesAndFallback(zero, zero_conns);
  VerifyAllElectricalRoutesGeometry(zero_blocks, zero_conns, zero);
  CHECK(zero.layered_routes == res.layered_routes);
  const auto zero_rects = ToRectMap(zero.block_rects);
  CHECK(zero_rects.at(0).l == rmap.at(12).l);
  CHECK(zero_rects.at(0).t == rmap.at(12).t);

  // A disconnected non-bus island needs internal separation before packing.
  for (Id id : {Id{51}, Id{52}}) {
    add_dev(id, 900.0, 250.0, 40.0, 40.0,
            {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
            ElectricalRole::kAuto);
  }
  add_wire(51, 51, 200, 52, 100);
  const auto packed = ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
  CHECK(packed.block_rects.size() == blocks.size());
  VerifyNoBlockOverlap(packed.block_rects);
  VerifyDisjointRoutesAndFallback(packed, conns);
  VerifyAllElectricalRoutesGeometry(blocks, conns, packed);
  const auto packed_rects = ToRectMap(packed.block_rects);
  for (const auto& kv : rmap) {
    CHECK(packed_rects.at(kv.first).l - packed_rects.at(1).l ==
          kv.second.l - rmap.at(1).l);
    CHECK(packed_rects.at(kv.first).t - packed_rects.at(1).t ==
          kv.second.t - rmap.at(1).t);
  }
  LocalOrthogonalRouter router;
  for (const auto& kv : blocks) router.AddBlock(kv.second);
  for (const auto& kv : conns) router.AddConnector(kv.second);
  const auto ids = router.ApplyLayeredLayoutAndFallback(
      packed.block_rects, packed.block_updated_pins, packed.layered_routes,
      packed.fallback_route_conns, packed.primary_route_method);
  CHECK(ids.size() == conns.size());
  for (Id id : ids) CHECK(router.route(id).status == Status::kValid);
}

void TestBusbarSldConstrainedExit() {
  // With one-sided clearance the path 1 -> 4 has two upward exits only
  // 14.5 units apart. Both terminal keep-out zones (8 each) must fit.
  const int widths[] = {120, 30, 45, 30, 120, 55, 65, 70, 120, 35, 60};
  const int heights[] = {8, 55, 55, 50, 8, 50, 35, 35, 8, 50, 55};
  const Id parents[] = {11, 1, 1, 1, 2, 2, 3, 6, 6, 6, 6};
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edges;
  for (Id id = 1; id <= 11; ++id) {
    const double x = (id % 6) * 175.0;
    const double y = (id / 6) * 120.0;
    auto& b = blocks[id];
    b.id = id;
    b.rect = {x, y, x + widths[id - 1], y + heights[id - 1]};
    b.pins = {{1, 0.0, 0.5, kLeft},
              {2, 1.0, 0.5, kRight},
              {3, 0.5, 0.0, kUp},
              {4, 0.5, 1.0, kDown}};
    auto& hint = hints[id];
    hint.is_physical = true;
    hint.physical_domain = LayoutPhysicalDomain::kElectrical;
    hint.allowed_orientations_mask = 0x0F;
    if (id == 1 || id == 5 || id == 9) {
      hint.is_busbar = true;
      hint.electrical_role = ElectricalRole::kBusbar;
      b.pins[0] = {1, 0.2, 1.0, kDown};
      b.pins[1] = {2, 0.8, 1.0, kDown};
    }
    const Id cid = id == 1 ? 11 : id - 1;
    conns[cid] = {cid, parents[id - 1], 2, id, 1};
    edges[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  }
  for (bool longer_stub : {false, true}) {
    LayoutConfig cfg;
    cfg.auto_rotate_physical_components = true;
    Config routing;
    if (longer_stub) {
      cfg.corridor_end_clearance = 16.0;
      routing.min_dst_stub = 16.0;
      routing.pin_stub = 20.0;
    }
    const auto result = ComputeAutoLayout(blocks, conns, hints, cfg, edges);
    VerifyNoBlockOverlap(result.block_rects);
    VerifyDisjointRoutesAndFallback(result, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, result);
    LocalOrthogonalRouter router(routing);
    for (const auto& kv : blocks) router.AddBlock(kv.second);
    for (const auto& kv : conns) router.AddConnector(kv.second);
    const auto ids = router.ApplyLayeredLayoutAndFallback(
        result.block_rects, result.block_updated_pins, result.layered_routes,
        result.fallback_route_conns, result.primary_route_method);
    CHECK(ids.size() == conns.size());
    for (Id id : ids) CHECK(router.route(id).status == Status::kValid);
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
    blocks[id] = {
        id, {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0}, std::move(pins)};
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
    blocks[id] = {
        id,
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

  // Bay 1 (feeder 1): Bus_I -- Disc1a(11) -- CB1(12) -- Disc1b(13) -- Bus_II +
  // Line_1
  add_dev(11, 80.0, 180.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kBreakerSwitch);
  add_dev(
      12, 110.0, 250.0, 28.0, 28.0,
      {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}, {300, 0.5, 0.0, kUp}},
      ElectricalRole::kBreakerSwitch);
  add_dev(13, 90.0, 320.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kBreakerSwitch);
  add_dev(31, 180.0, 250.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);
  add_dev(41, 250.0, 250.0, 32.0, 36.0, {{300, 0.5, 0.0, kUp}},
          ElectricalRole::kLoad);

  // Bay 2 (bus coupler centered between feeder bays): Bus_I -- CB_coupler(21)
  // -- Bus_II
  add_dev(21, 520.0, 240.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kBreakerSwitch);

  // Bay 3 (feeder 2): Bus_I -- Disc2a(14) -- CB2(15) -- Disc2b(16) -- Bus_II +
  // Line_2
  add_dev(14, 340.0, 170.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kBreakerSwitch);
  add_dev(
      15, 360.0, 260.0, 28.0, 28.0,
      {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}, {300, 0.5, 0.0, kUp}},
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
#if LOCALROUTE_ENABLE_PERF_ASSERT
  CHECK(res.elapsed_ms < 15.0);
#endif
  CHECK(res.block_rects.size() == blocks.size());
  CHECK(res.fallback_route_conns.empty());
  CHECK(res.layered_routes.size() == conns.size());
  VerifyDisjointRoutesAndFallback(res, conns);
  VerifyAllElectricalRoutesGeometry(blocks, conns, res);

  std::unordered_map<Id, Rect> rmap;
  for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
  for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
    const Rect& a = res.block_rects[i].second;
    for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
      const Rect& b = res.block_rects[j].second;
      CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) || (a.b <= b.t - 1.0) ||
            (b.b <= a.t - 1.0));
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
      blocks[id] = {
          id,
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
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 6);
    CHECK(res.layered_routes.size() == 6);
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);
    for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
      const Rect& a = res.block_rects[i].second;
      for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
        const Rect& b = res.block_rects[j].second;
        CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) || (a.b <= b.t - 1.0) ||
              (b.b <= a.t - 1.0));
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
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 4);
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);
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
      blocks[id] = {
          id,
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
    // Even if Bus_I started shorter/shifted, equalize must skip when
    // pin_slide=false.
    blocks[1].rect = {140.0, 87.0, 260.0, 93.0};
    blocks[2].rect = {160.0, 417.0, 320.0, 423.0};

    LayoutConfig cfg;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == blocks.size());
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);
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
  // must safely fall back to Mode 1 and preserve vertical orientation + 0
  // overlaps.
  {
    std::unordered_map<Id, Block> blocks;
    std::unordered_map<Id, Conn> conns;
    std::unordered_map<Id, BlockLayoutHint> hints;
    std::unordered_map<Id, EdgeLayoutHint> eh;
    blocks[1] = {1,
                 {97.0, 60.0, 103.0, 180.0},
                 {{1000, 1.0, 0.25, kRight}, {1001, 1.0, 0.75, kRight}}};
    BlockLayoutHint h1;
    h1.is_physical = true;
    h1.physical_domain = LayoutPhysicalDomain::kElectrical;
    h1.electrical_role = ElectricalRole::kBusbar;
    h1.is_busbar = true;
    h1.orientation_locked = true;
    h1.allowed_orientations_mask = 0x01;
    hints[1] = h1;
    blocks[2] = {2,
                 {340.0, 120.0, 460.0, 126.0},
                 {{1000, 0.25, 0.0, kUp}, {1001, 0.75, 1.0, kDown}}};
    BlockLayoutHint h2 = h1;
    h2.orientation_locked = false;
    h2.allowed_orientations_mask = 0x03;
    hints[2] = h2;

    for (Id bid : {Id{11}, Id{12}, Id{13}, Id{14}}) {
      blocks[bid] = {bid,
                     {200.0, 100.0, 228.0, 128.0},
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
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 7);
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);
    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    // Bus 1 stayed strictly vertical.
    CHECK((rmap.at(1).b - rmap.at(1).t) > (rmap.at(1).r - rmap.at(1).l) + 10.0);
    for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
      const Rect& a = res.block_rects[i].second;
      for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
        const Rect& b = res.block_rects[j].second;
        CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) || (a.b <= b.t - 1.0) ||
              (b.b <= a.t - 1.0));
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
      blocks[id] = {id,
                    {40.0, cy - 3.0, 160.0, cy + 3.0},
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
      blocks[id] = {
          id, {200.0, 200.0, 200.0 + w, 200.0 + h_px}, std::move(pins)};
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
      add_dev(bid, 28.0, 28.0,
              {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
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
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == 12);
    CHECK(res.fallback_route_conns.empty());
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);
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
        CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) || (a.b <= b.t - 1.0) ||
              (b.b <= a.t - 1.0));
      }
    }
  }
}

void TestBusbarSldProvincialGrid3kAnd5kPerformance() {
  auto run_scale = [](unsigned target_nodes, double max_opt_ms) {
    auto fx = test_fixture::BuildProvincialGridFixture(target_nodes);
    const unsigned subs = fx.subs;
    const unsigned n_blocks = fx.n_blocks;
    auto& blocks = fx.blocks;
    auto& conns = fx.conns;
    auto& hints = fx.hints;
    auto& edge_hints = fx.edge_hints;

    LayoutConfig cfg;
    cfg.enable_electrical_layout = true;
    cfg.enable_busbar_sld_layout = true;
    cfg.auto_rotate_physical_components = true;

    const auto t0 = std::chrono::steady_clock::now();
    const LayoutResult res =
        ComputeAutoLayout(blocks, conns, hints, cfg, edge_hints);
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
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
    CHECK(routed_ratio >= 0.85);
    std::size_t ungrouped_intra_fallbacks = 0;
    const unsigned tier_220 = (subs * 3u) / 5u;
    for (Id cid : res.fallback_route_conns) {
      const Conn& c = conns.at(cid);
      const unsigned sa = static_cast<unsigned>((c.src - 1u) / 20u);
      const unsigned sb = static_cast<unsigned>((c.dst - 1u) / 20u);
      if (sa == sb && sa >= tier_220) {
        ++ungrouped_intra_fallbacks;
      }
    }
    CHECK(ungrouped_intra_fallbacks <= 20u);
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);
#if LOCALROUTE_ENABLE_PERF_ASSERT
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
      blocks[id] = {
          id,
          {cx - 60.0, cy - 3.0, cx + 60.0, cy + 3.0},
          {{100, 0.2, 1.0, kDown}, {101, 0.5, 0.0, kUp}, {102, 0.8, 0.0, kUp}}};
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
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);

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

  // Circuit breaker CB1 in ring branch Bus1 -> Bus2 with protection trip pin
  // 2001.
  blocks[12] = {
      12,
      {200.0, 86.0, 236.0, 114.0},
      {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}, {2001, 0.5, 1.0, kDown}}};
  {
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBreakerSwitch;
    h.orientation_locked = true;
    hints[12] = h;
  }

  // Multi-block Exciter AVR closed loop: SG1(2001) -> 100(AVR Sum) -> 101(AVR
  // PID) -> 102(Field Drive) -> SG1(2002). Governor closed loop: SG1(2003) ->
  // 103(Speed Sense) -> 104(Gov PID) -> 102(shared/gov sum) / separate 105 ->
  // SG1. Relay protection chain: Bus2(1002)->... let's connect SG1 sense/CB1
  // trip cleanly: Protection loop: 110(CT Sensor, driven from Bus2 control
  // measurement pin 1002? Use non-busbar measurement or CB1 sense->relay->trip
  // CB1): Let CB1 also have pin 2002 sense out -> 110(Relay OC) -> 111(Trip
  // Logic) -> CB1(2001).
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
  VerifyAllElectricalRoutesGeometry(blocks, conns, res);

  const auto fr = BuildFinalRectMap(blocks, res);
  Rect bus_ring_bbox = fr.at(1);
  for (Id bid : {Id{1}, Id{2}, Id{3}, Id{4}, Id{10}, Id{11}, Id{12}}) {
    const Rect& r = fr.at(bid);
    bus_ring_bbox.l = std::min(bus_ring_bbox.l, r.l);
    bus_ring_bbox.t = std::min(bus_ring_bbox.t, r.t);
    bus_ring_bbox.r = std::max(bus_ring_bbox.r, r.r);
    bus_ring_bbox.b = std::max(bus_ring_bbox.b, r.b);
  }

  // Control loops (AVR, Governor, Protection) stay outside the primary busbar
  // ring zone.
  for (Id ctrl_id :
       {Id{100}, Id{101}, Id{102}, Id{103}, Id{104}, Id{110}, Id{111}}) {
    const Rect& cr = fr.at(ctrl_id);
    CHECK(cr.t > bus_ring_bbox.b + cfg.obstacle_buffer);
  }

  // Open-loop setpoint block 120 must sit outside all busbar/ring overlap and
  // close to SG2.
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
      sum +=
          std::abs(pts[i].x - pts[i - 1].x) + std::abs(pts[i].y - pts[i - 1].y);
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
        return vx > hx0 + eps && vx < hx1 - eps && hy > vy0 + eps &&
               hy < vy1 - eps;
      }
      if (av && bh) {
        const double hx0 = std::min(b0.x, b1.x);
        const double hx1 = std::max(b0.x, b1.x);
        const double hy = 0.5 * (b0.y + b1.y);
        const double vx = 0.5 * (a0.x + a1.x);
        const double vy0 = std::min(a0.y, a1.y);
        const double vy1 = std::max(a0.y, a1.y);
        return vx > hx0 + eps && vx < hx1 - eps && hy > vy0 + eps &&
               hy < vy1 - eps;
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
    CHECK((br.r - br.l) > (br.b - br.t) + 10.0);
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
    VerifyAllElectricalRoutesGeometry(blocks2, conns2, res2);

    const auto fr2 = BuildFinalRectMap(blocks2, res2);
    for (Id bid : {Id{1}, Id{2}, Id{3}, Id{4}}) {
      const Rect& br = fr2.at(bid);
      CHECK((br.r - br.l) > (br.b - br.t) + 10.0);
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
        CHECK(rmap2.at(kv.first).size() <= 5);
      }
      if ((kv.second.src == Id{11} && kv.second.dst == Id{3}) ||
          (kv.second.src == Id{3} && kv.second.dst == Id{11})) {
        CHECK(rmap2.at(kv.first).size() == 2);
        CHECK(fr2.at(11).b < fr2.at(3).t);
      }
      if (kv.second.src == Id{120} && kv.second.dst == Id{11}) {
        CHECK(rmap2.at(kv.first).size() <= 3);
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
    VerifyAllElectricalRoutesGeometry(blocks2, conns2, res3);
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

    // Part 4: Open-loop docked signal wire label_width widens horizontal dock
    // clearance so wire labels (e.g. "V_ref") never clip into docked blocks.
    auto eh4 = eh2;
    Id vref_cid4 = 0;
    for (const auto& kv : conns2) {
      if (kv.second.src == Id{120} && kv.second.dst == Id{11}) {
        vref_cid4 = kv.first;
        eh4[vref_cid4].label_width = 48.0;
        break;
      }
    }
    CHECK(vref_cid4 != 0);
    hints2[120].allow_auto_flip = true;
    const LayoutResult res4 =
        ComputeAutoLayout(blocks2, conns2, hints2, cfg, eh4, {});
    VerifyNoBlockOverlap(res4.block_rects);
    VerifyDisjointRoutesAndFallback(res4, conns2);
    VerifyAllElectricalRoutesGeometry(blocks2, conns2, res4);
    const auto fr4 = BuildFinalRectMap(blocks2, res4);
    const double sg2_cx4 = 0.5 * (fr4.at(11).l + fr4.at(11).r);
    const double horiz_gap4 = (fr4.at(120).l >= sg2_cx4)
                                  ? (fr4.at(120).l - sg2_cx4)
                                  : (sg2_cx4 - fr4.at(120).r);
    CHECK(horiz_gap4 >= 48.0 + 20.0);

    // Part 5: Explicit series lines on all 4 ring edges (Line_23/Line_34/
    // Line_14 + CB_1) place Line_34 at CB_1's Y level; Trip return must use
    // an obstacle-avoiding outer-flank Y-jog outside Field_Exc rather than
    // piercing through the control zone and physical ring interior.
    auto blocks5 = blocks2;
    auto conns5 = conns2;
    auto hints5 = hints2;
    auto eh5 = eh2;
    for (Id lid : {Id{13}, Id{14}, Id{15}}) {
      blocks5[lid] = {lid,
                      {250.0, 250.0, 298.0, 274.0},
                      {{1, 0.0, 0.5, kLeft}, {2, 1.0, 0.5, kRight}}};
      BlockLayoutHint lh;
      lh.is_physical = true;
      lh.physical_domain = LayoutPhysicalDomain::kElectrical;
      lh.orientation_locked = false;
      lh.allowed_orientations_mask = 0x0Fu;
      hints5[lid] = lh;
    }
    Id next_cid5 = 200;
    auto replace_bus_link = [&](Id ba, Id bb, Id line_id) {
      for (auto it = conns5.begin(); it != conns5.end(); ++it) {
        if ((it->second.src == ba && it->second.dst == bb) ||
            (it->second.src == bb && it->second.dst == ba)) {
          const Id old_id = it->first;
          const Id spa = (it->second.src == ba) ? it->second.sp : it->second.dp;
          const Id spb = (it->second.src == ba) ? it->second.dp : it->second.sp;
          conns5.erase(it);
          eh5.erase(old_id);
          const Id c1 = next_cid5++;
          const Id c2 = next_cid5++;
          conns5[c1] = {c1, ba, spa, line_id, 1};
          conns5[c2] = {c2, line_id, 2, bb, spb};
          eh5[c1] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
          eh5[c2] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
          break;
        }
      }
    };
    replace_bus_link(2, 3, 13);
    replace_bus_link(3, 4, 14);
    replace_bus_link(4, 1, 15);
    const LayoutResult res5 =
        ComputeAutoLayout(blocks5, conns5, hints5, cfg, eh5, {});
    CHECK(res5.fallback_route_conns.empty());
    VerifyNoBlockOverlap(res5.block_rects);
    VerifyDisjointRoutesAndFallback(res5, conns5);
    VerifyAllElectricalRoutesGeometry(blocks5, conns5, res5);
    const auto fr5 = BuildFinalRectMap(blocks5, res5);
    double trip_max_x = std::numeric_limits<double>::lowest();
    for (const auto& rkv : res5.layered_routes) {
      const Conn& c = conns5.at(rkv.first);
      if (c.src == Id{111} && c.dst == Id{12}) {
        for (const Point& pt : rkv.second) {
          trip_max_x = std::max(trip_max_x, pt.x);
        }
      }
    }
    CHECK(trip_max_x > fr5.at(102).r);
    CHECK(count_all_crossings(res5.layered_routes) <= 2);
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
      hi.electrical_role = (bay % 2 == 0) ? ElectricalRole::kIsolationBarrier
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
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);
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
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);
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
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);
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
        blocks[id] = {
            id,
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
        blocks[id] = {
            id,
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
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);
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
    (*blocks)[bb] = {
        bb,
        {ox, oy + 60.0, ox + 140.0, oy + 66.0},
        {{100, 0.2, 0.0, kUp}, {101, 0.5, 0.0, kUp}, {102, 0.5, 1.0, kDown}}};
    (*hints)[bb] = mk_hint(ElectricalRole::kBusbar, true);
    for (unsigned i = 2; i <= 5; ++i) {
      const Id id = base + i;
      (*blocks)[id] = {
          id,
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
      (*blocks)[id] = {
          id,
          {ox + 10.0 * i, oy + 80.0, ox + 10.0 * i + 28.0, oy + 108.0},
          {{1, 0.5, 0.0, kUp}}};
      (*hints)[id] = mk_hint(ElectricalRole::kLoad, false);
      add_w(id, 1, bb, 102);
    }
  };

  auto check_layout_invariants = [](const std::unordered_map<Id, Block>& blocks,
                                    const std::unordered_map<Id, Conn>& conns,
                                    const LayoutResult& res, unsigned n_subs) {
    CHECK(res.block_rects.size() == n_subs * 20u);
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);
    SpatialGridIndex idx(256.0);
    double min_l = std::numeric_limits<double>::max();
    double min_t = std::numeric_limits<double>::max();
    double max_r = std::numeric_limits<double>::lowest();
    double max_b = std::numeric_limits<double>::lowest();
    std::vector<Rect> sub_boxes(
        n_subs,
        {std::numeric_limits<double>::max(), std::numeric_limits<double>::max(),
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
        CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) || (a.b <= b.t - 1.0) ||
              (b.b <= a.t - 1.0));
      }
    }
    const double w = max_r - min_l;
    const double h = max_b - min_t;
    const double aspect = w / std::max(1.0, h);
    CHECK(aspect >= 0.45 && aspect <= 2.2);
    // Verify no giant horizontal split/hole within any single row.
    std::sort(sub_boxes.begin(), sub_boxes.end(),
              [](const Rect& a, const Rect& b) {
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
        max_row_gap =
            std::max(max_row_gap, sub_boxes[i + 1].l - sub_boxes[i].r);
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
    link(0, 1);
    link(1, 2);
    link(3, 4);
    link(4, 5);
    link(0, 3);
    link(1, 4);
    link(2, 5);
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
    check_layout_invariants(blocks, conns, res, kSubs);
    double y500 = 0.0, y220 = 0.0, y110 = 0.0;
    for (const auto& kv : res.block_rects) {
      const unsigned s = static_cast<unsigned>((kv.first - 1u) / 20u);
      const double cy = 0.5 * (kv.second.t + kv.second.b);
      if (s < 6u)
        y500 += cy;
      else if (s < 18u)
        y220 += cy;
      else
        y110 += cy;
    }
    CHECK((y500 / 6.0) < (y220 / 12.0));
    CHECK((y220 / 12.0) < (y110 / 12.0));
  }

  // Topology 2: Single-voltage 220kV 5x6 planar mesh (30 substations = 600
  // blocks).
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
    check_layout_invariants(blocks, conns, res, kSubs);
  }

  // Topology 3: Uneven multi-voltage hub-and-spoke tree (2x500kV -> 12x220kV ->
  // 24x110kV).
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
    check_layout_invariants(blocks, conns, res, kSubs);
    double y500 = 0.0, y220 = 0.0, y110 = 0.0;
    for (const auto& kv : res.block_rects) {
      const unsigned s = static_cast<unsigned>((kv.first - 1u) / 20u);
      const double cy = 0.5 * (kv.second.t + kv.second.b);
      if (s < 2u)
        y500 += cy;
      else if (s < 14u)
        y220 += cy;
      else
        y110 += cy;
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
    check_layout_invariants(blocks, conns, res, kSubs);
  }

  // Topology 5: Rectangular multi-voltage planar grid (2x8 @ 500kV + 2x8 @
  // 220kV = 32 stations). Verifies straight vertical column alignment across
  // rows and zero full-width wrap chords.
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
    check_layout_invariants(blocks, conns, res, kSubs);

    double min_l = std::numeric_limits<double>::max();
    double max_r = std::numeric_limits<double>::lowest();
    std::vector<Rect> sub_boxes(kSubs, {std::numeric_limits<double>::max(),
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
        CHECK(rows[r].front().cy + 100.0 < pos[(r + 1u) * kCols].cy);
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

  // Topology 6: Mode 2 main-busbar top/bottom polarity swap & target-X flank
  // ordering.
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
    // Position Stations 1,3 left and Stations 2,4 right initially to orient X
    // stably.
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
    // Add two external line radial blocks in Station 0 on bus_a (id=1) whose
    // IDs intentionally invert peer X order (rad_right=1001 < rad_left=1002).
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
    cfg.sld_exact_grid_max_buses =
        4;  // 10 busbars > 4 -> Track C Mode 3, while kMaxClusterBuses=4 keeps
            // 2-bus stations intact.
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
    CHECK(res.block_rects.size() == blocks.size());
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);

    std::unordered_map<Id, Rect> rmap;
    for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
    for (std::size_t i = 0; i < res.block_rects.size(); ++i) {
      const Rect& a = res.block_rects[i].second;
      for (std::size_t j = i + 1; j < res.block_rects.size(); ++j) {
        const Rect& b = res.block_rects[j].second;
        CHECK((a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) || (a.b <= b.t - 1.0) ||
              (b.b <= a.t - 1.0));
      }
    }
    // Bus_A (id=1) pulls downward to 220kV Stations 1 & 2, so it swaps below
    // Bus_B (id=2).
    CHECK(rmap.at(1).t > rmap.at(2).t);
    auto cx_of = [&](Id id) {
      const Rect& r = rmap.at(id);
      return 0.5 * (r.l + r.r);
    };
    const double diff_rads = cx_of(rad_left) - cx_of(rad_right);
    const double diff_peers = cx_of(bus_a[1]) - cx_of(bus_a[2]);
    CHECK(diff_rads * diff_peers > 0.0);
  }

  // Topology 7: Channel-density (max_cut) adaptive inter-row corridor
  // expansion.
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
    // Overlapping cross-column ties strictly between 500kV (row 0) and 220kV
    // (row 1).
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
    check_layout_invariants(blocks, conns, res, kSubs);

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

void TestBusbarSldLongEdgePinsOnly() {
  // Power-engineering SLD invariant: busbars must never attach branches to
  // axial end-caps (kEndMin/kEndMax). Every pin on a horizontal busbar must
  // exit via kUp/kDown, and every pin on a vertical busbar via kLeft/kRight.
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> eh;

  auto add_bus = [&](Id id, double cx, double cy, int n_pins, bool lock_vert) {
    std::vector<Pin> pins;
    for (int i = 0; i < n_pins; ++i) {
      const double frac = (n_pins == 1) ? 0.5 : (0.2 + 0.6 * i / (n_pins - 1));
      if (lock_vert) {
        pins.push_back({static_cast<Id>(1000 + i), 0.0, frac, kLeft});
      } else {
        pins.push_back({static_cast<Id>(1000 + i), frac, 0.0, kUp});
      }
    }
    const Rect r = lock_vert ? Rect{cx - 3.0, cy - 50.0, cx + 3.0, cy + 50.0}
                             : Rect{cx - 50.0, cy - 3.0, cx + 50.0, cy + 3.0};
    blocks[id] = {id, r, std::move(pins)};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = ElectricalRole::kBusbar;
    h.is_busbar = true;
    h.allow_busbar_resize = true;
    h.allow_busbar_pin_slide = true;
    h.orientation_locked = lock_vert;
    h.allowed_orientations_mask = lock_vert ? 0x01 : 0x03;
    hints[id] = h;
  };
  auto add_w = [&](Id cid, Id s, Id sp, Id d, Id dp) {
    conns[cid] = {cid, s, sp, d, dp};
    eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  };

  // Locked vertical 4-bus ring with vertical breaker & generator to stress
  // axial/collinear peers on vertical busbars.
  add_bus(1, 100.0, 220.0, 3, true);
  add_bus(2, 100.0, 40.0, 2, true);
  add_bus(3, 320.0, 40.0, 2, true);
  add_bus(4, 320.0, 220.0, 2, true);
  blocks[10] = {10, {80.0, 310.0, 120.0, 350.0}, {{300, 0.5, 0.0, kUp}}};
  BlockLayoutHint sg_h;
  sg_h.is_physical = true;
  sg_h.physical_domain = LayoutPhysicalDomain::kElectrical;
  sg_h.electrical_role = ElectricalRole::kSource;
  sg_h.allowed_orientations_mask = 0x0F;
  hints[10] = sg_h;
  blocks[11] = {11,
                {86.0, 115.0, 114.0, 145.0},
                {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}}};
  BlockLayoutHint cb_h;
  cb_h.is_physical = true;
  cb_h.physical_domain = LayoutPhysicalDomain::kElectrical;
  cb_h.electrical_role = ElectricalRole::kBreakerSwitch;
  cb_h.allowed_orientations_mask = 0x0F;
  hints[11] = cb_h;

  add_w(1, 2, 1000, 3, 1000);
  add_w(2, 3, 1001, 4, 1000);
  add_w(3, 4, 1001, 1, 1000);
  add_w(4, 2, 1001, 11, 100);
  add_w(5, 11, 200, 1, 1001);
  add_w(6, 1, 1002, 10, 300);

  LayoutConfig cfg;
  cfg.enable_busbar_sld_layout = true;
  cfg.auto_rotate_physical_components = true;
  const LayoutResult res =
      ComputeElectricalLayout(blocks, conns, hints, cfg, eh);
  CHECK(res.block_rects.size() == blocks.size());
  CHECK(res.fallback_route_conns.empty());
  VerifyNoBlockOverlap(res.block_rects);
  VerifyDisjointRoutesAndFallback(res, conns);
  VerifyAllElectricalRoutesGeometry(blocks, conns, res);

  std::unordered_map<Id, Rect> rmap;
  for (const auto& kv : res.block_rects) rmap[kv.first] = kv.second;
  for (const auto& kv : res.block_updated_pins) {
    if (kv.first > 4) continue;
    const Rect& br = rmap.at(kv.first);
    const bool horz = (br.r - br.l) >= (br.b - br.t);
    for (const Pin& p : kv.second) {
      if (horz) {
        CHECK(p.dirs == kUp || p.dirs == kDown);
      } else {
        CHECK(p.dirs == kLeft || p.dirs == kRight);
      }
    }
  }
  std::unordered_map<Id, std::vector<Point>> route_by_id;
  for (const auto& kv : res.layered_routes) route_by_id[kv.first] = kv.second;
  const double bus2_cx = 0.5 * (rmap.at(2).l + rmap.at(2).r);
  const double cb_cx = 0.5 * (rmap.at(11).l + rmap.at(11).r);
  CHECK(std::abs(cb_cx - bus2_cx) >= 30.0);
  CHECK(route_by_id.at(4).size() <= 3);
  CHECK(route_by_id.at(5).size() <= 3);

  // Part B: 4-bus ring with unlocked horizontal busbars and explicit series
  // devices on all four ring edges. Parallel horizontal chains must shift
  // inward into a perpendicular corridor so long-edge pins connect with <= 1
  // bend (<= 3 points) instead of 3-bend axial hooks.
  std::unordered_map<Id, Block> h_blocks;
  std::unordered_map<Id, Conn> h_conns;
  std::unordered_map<Id, BlockLayoutHint> h_hints;
  std::unordered_map<Id, EdgeLayoutHint> h_eh;

  add_bus(1, 130.0, 265.0, 3, false);
  add_bus(2, 390.0, 240.0, 3, false);
  add_bus(3, 395.0, 405.0, 3, false);
  add_bus(4, 125.0, 415.0, 3, false);
  h_blocks = blocks;
  h_hints = hints;
  h_blocks.erase(10);
  h_blocks.erase(11);
  h_hints.erase(10);
  h_hints.erase(11);
  // Restore 4 unlocked horizontal-capable busbars (overwrite Part A's).
  for (Id bid : {Id{1}, Id{2}, Id{3}, Id{4}}) {
    h_blocks[bid].rect =
        (bid == 1) ? Rect{80.0, 262.0, 180.0, 268.0}
                   : (bid == 2 ? Rect{340.0, 237.0, 440.0, 243.0}
                               : (bid == 3 ? Rect{345.0, 402.0, 445.0, 408.0}
                                           : Rect{75.0, 412.0, 175.0, 418.0}));
    h_blocks[bid].pins = {
        {1000, 0.2, 0.0, kUp}, {1001, 0.8, 1.0, kDown}, {1002, 0.5, 0.0, kUp}};
    h_hints[bid].orientation_locked = false;
    h_hints[bid].allowed_orientations_mask = 0x03;
  }

  auto add_dev = [&](Id id, double cx, double cy, double w, double h_px,
                     std::vector<Pin> pins, ElectricalRole role) {
    h_blocks[id] = {
        id,
        {cx - 0.5 * w, cy - 0.5 * h_px, cx + 0.5 * w, cy + 0.5 * h_px},
        std::move(pins)};
    BlockLayoutHint h;
    h.is_physical = true;
    h.physical_domain = LayoutPhysicalDomain::kElectrical;
    h.electrical_role = role;
    h.allowed_orientations_mask = 0x0F;
    h_hints[id] = h;
  };
  add_dev(10, 25.0, 325.0, 40.0, 40.0, {{200, 0.5, 1.0, kDown}},
          ElectricalRole::kSource);
  add_dev(11, 520.0, 395.0, 40.0, 40.0, {{200, 0.0, 0.5, kLeft}},
          ElectricalRole::kSource);
  add_dev(12, 265.0, 290.0, 28.0, 28.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kBreakerSwitch);
  add_dev(13, 390.0, 320.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);
  add_dev(14, 260.0, 410.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);
  add_dev(15, 130.0, 340.0, 56.0, 14.0,
          {{100, 0.0, 0.5, kLeft}, {200, 1.0, 0.5, kRight}},
          ElectricalRole::kTransmissionLine);

  auto add_hw = [&](Id cid, Id s, Id sp, Id d, Id dp) {
    h_conns[cid] = {cid, s, sp, d, dp};
    h_eh[cid] = {0.0, 0.0, true, LayoutPhysicalDomain::kElectrical, -1};
  };
  add_hw(1, 1, 1001, 12, 100);
  add_hw(2, 12, 200, 2, 1000);
  add_hw(3, 2, 1001, 13, 100);
  add_hw(4, 13, 200, 3, 1000);
  add_hw(5, 3, 1001, 14, 100);
  add_hw(6, 14, 200, 4, 1000);
  add_hw(7, 4, 1001, 15, 100);
  add_hw(8, 15, 200, 1, 1000);
  add_hw(9, 10, 200, 1, 1002);
  add_hw(10, 11, 200, 3, 1002);

  const LayoutResult hres =
      ComputeElectricalLayout(h_blocks, h_conns, h_hints, cfg, h_eh);
  CHECK(hres.block_rects.size() == h_blocks.size());
  CHECK(hres.fallback_route_conns.empty());
  VerifyNoBlockOverlap(hres.block_rects);
  VerifyDisjointRoutesAndFallback(hres, h_conns);
  VerifyAllElectricalRoutesGeometry(h_blocks, h_conns, hres);

  std::unordered_map<Id, Rect> hmap;
  for (const auto& kv : hres.block_rects) hmap[kv.first] = kv.second;
  for (Id bid : {Id{1}, Id{2}, Id{3}, Id{4}}) {
    const Rect& br = hmap.at(bid);
    CHECK((br.r - br.l) > (br.b - br.t) + 10.0);
  }
  for (const auto& kv : hres.block_updated_pins) {
    if (kv.first > 4) continue;
    for (const Pin& p : kv.second) {
      CHECK(p.dirs == kUp || p.dirs == kDown);
    }
  }
  auto center_y = [&](Id id) {
    const Rect& r = hmap.at(id);
    return 0.5 * (r.t + r.b);
  };
  const double cy_bus1 = center_y(1);
  const double cy_bus2 = center_y(2);
  const double cy_l23 = center_y(13);
  const double cy_l14 = center_y(15);
  const double cy_min = std::min(cy_bus1, cy_bus2);
  const double cy_max = std::max(cy_bus1, cy_bus2);
  CHECK(std::abs(cy_l23 - cy_bus2) >= 30.0);
  CHECK(cy_l23 > cy_min + 10.0 && cy_l23 < cy_max - 10.0);
  CHECK(std::abs(cy_l14 - cy_bus1) >= 30.0);
  CHECK(cy_l14 > cy_min + 10.0 && cy_l14 < cy_max - 10.0);

  std::unordered_map<Id, std::vector<Point>> hroutes;
  for (const auto& kv : hres.layered_routes) hroutes[kv.first] = kv.second;
  for (Id cid : {Id{3}, Id{4}, Id{7}, Id{8}}) {
    CHECK(hroutes.at(cid).size() <= 3);
  }
  for (Id cid : {Id{1}, Id{2}, Id{5}, Id{6}}) {
    CHECK(hroutes.at(cid).size() == 2);
  }
}

void TestBusbarSldFixedSpanClampToleranceNoUb() {
  auto make_and_run = [](double end_margin) {
    std::unordered_map<Id, Block> blocks;
    blocks[1] = {1,
                 {-100.0, -5.0, 100.0, 5.0},
                 {{1, 0.2, 1.0, kDown}, {2, 0.8, 1.0, kDown}}};
    blocks[2] = {2, {-40.0, 40.0, -20.0, 70.0}, {{1, 0.5, 0.0, kUp}}};
    blocks[3] = {3, {20.0, 40.0, 40.0, 70.0}, {{1, 0.0, 0.5, kLeft}}};
    std::unordered_map<Id, Conn> conns{{1, {1, 1, 1, 2, 1}},
                                       {2, {2, 1, 2, 3, 1}}};
    std::unordered_map<Id, BlockLayoutHint> hints;
    hints[1].is_physical = true;
    hints[1].physical_domain = LayoutPhysicalDomain::kElectrical;
    hints[1].is_busbar = true;
    hints[1].allow_busbar_resize = false;
    hints[1].busbar_pin_spacing = 24.0;
    hints[2].is_physical = true;
    hints[2].physical_domain = LayoutPhysicalDomain::kElectrical;
    hints[3].is_physical = true;
    hints[3].physical_domain = LayoutPhysicalDomain::kElectrical;
    std::unordered_map<Id, EdgeLayoutHint> ehints;
    ehints[1].is_physical = true;
    ehints[2].is_physical = true;
    LayoutConfig cfg;
    cfg.sld_busbar_end_margin = end_margin;
    cfg.sld_busbar_pin_spacing = 24.0;
    const LayoutResult res =
        ComputeElectricalLayout(blocks, conns, hints, cfg, ehints);
    VerifyDisjointRoutesAndFallback(res, conns);
    VerifyAllElectricalRoutesGeometry(blocks, conns, res);
    return res;
  };
  const LayoutResult r1 = make_and_run(16.0);
  double b1_l = 0.0;
  double b2_cx = 0.0;
  for (const auto& kv : r1.block_rects) {
    if (kv.first == 1) b1_l = kv.second.l;
    if (kv.first == 2) b2_cx = 0.5 * (kv.second.l + kv.second.r);
  }
  const double edge_margin = (b2_cx - b1_l) - 24.0 + 5e-7;
  const LayoutResult r2 = make_and_run(edge_margin);
  CHECK(r2.block_rects.size() == 3u);
  for (const auto& kv : r2.block_rects) {
    CHECK(std::isfinite(kv.second.l) && std::isfinite(kv.second.t) &&
          std::isfinite(kv.second.r) && std::isfinite(kv.second.b));
    CHECK(kv.second.l < kv.second.r && kv.second.t < kv.second.b);
  }
}

}  // namespace localroute
