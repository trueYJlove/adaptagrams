// Shared synthetic provincial power-grid topology generator for Track C
// benchmarks (`tests/bench_large_scale.cc`) and unit tests
// (`tests/local_router_busbar_test.cc`).
// See docs/guide/15_testing_and_benchmarks.md

#ifndef LOCALROUTE_TESTS_PROVINCIAL_GRID_FIXTURE_H_
#define LOCALROUTE_TESTS_PROVINCIAL_GRID_FIXTURE_H_

#include <algorithm>
#include <unordered_map>
#include <vector>

#include "localroute/electrical_layout.h"

namespace localroute {
namespace test_fixture {

struct ProvincialGridFixture {
  unsigned subs = 0;
  unsigned n_blocks = 0;
  std::unordered_map<Id, Block> blocks;
  std::unordered_map<Id, Conn> conns;
  std::unordered_map<Id, BlockLayoutHint> hints;
  std::unordered_map<Id, EdgeLayoutHint> edge_hints;
};

inline ProvincialGridFixture BuildProvincialGridFixture(unsigned target_nodes) {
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
    } else {
      kv = 110.0;  // Intentionally 0 to exercise L1 KV + greedy clustering.
    }
    sub_kvs[s] = kv;

    // Deliberately scrambled initial coordinates.
    const double ox = static_cast<double>((s * 73u) % 2400);
    const double oy = static_cast<double>(((s * 41u) % 1800));

    // Local indices 0..19 inside station:
    // 0, 1: Main busbars A, B (2 explicit busbars -> 300 @ 3k, 500 @ 5k)
    // 2..9: Breakers / isolation switches connecting A <-> B
    // 10..15: Sources / loads / transformers radial feeders
    // 16..19: Outgoing transmission line terminals for inter-substation links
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
    hints.emplace(b_a, make_hint(ElectricalRole::kBusbar, kv, group_id, true));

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
    hints.emplace(b_b, make_hint(ElectricalRole::kBusbar, kv, group_id, true));

    for (unsigned i = 2; i <= 9; ++i) {
      const Id id = base + i;
      blocks.emplace(id, Block{id,
                               {ox + 10.0 * i, oy + 5.0 * i, ox + 10.0 * i + 26.0,
                                oy + 5.0 * i + 26.0},
                               {{1, 0.5, 0.0, kUp}, {2, 0.5, 1.0, kDown}}});
      const ElectricalRole role =
          (i % 4 == 3) ? ElectricalRole::kIsolationBarrier
                       : ElectricalRole::kBreakerSwitch;
      hints.emplace(id, make_hint(role, kv, group_id, false));
    }
    // Two coupler/bay branches + two two-stage breaker bays connecting bus A <-> B.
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

    // Local generators and loads on Bus A & Bus B (indices 10..15).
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

    // 4 transmission line / step-down interface blocks (16..19).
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

  // Inter-substation backbone ring, regional mesh, and voltage-step ties.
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

  return ProvincialGridFixture{subs, n_blocks, std::move(blocks),
                               std::move(conns), std::move(hints),
                               std::move(edge_hints)};
}

}  // namespace test_fixture
}  // namespace localroute

#endif  // LOCALROUTE_TESTS_PROVINCIAL_GRID_FIXTURE_H_
