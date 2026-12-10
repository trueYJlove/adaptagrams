// Public API for L0 electrical schematic layout, hybrid dual-zone layout,
// Steiner tree routing, and the top-level r_phys ComputeAutoLayout router.
// See docs/guide/09_electrical_and_hybrid_layout.md

#ifndef LOCALROUTE_INCLUDE_LOCALROUTE_ELECTRICAL_LAYOUT_H_
#define LOCALROUTE_INCLUDE_LOCALROUTE_ELECTRICAL_LAYOUT_H_

#include <cstddef>
#include <unordered_map>
#include <vector>

#include "localroute/layered_layout.h"

namespace localroute {

struct TerminalRef {
  Id block_id = 0;
  Id pin_id = 0;
};

inline bool operator==(const TerminalRef& a, const TerminalRef& b) {
  return a.block_id == b.block_id && a.pin_id == b.pin_id;
}

inline bool operator<(const TerminalRef& a, const TerminalRef& b) {
  if (a.block_id != b.block_id) {
    return a.block_id < b.block_id;
  }
  return a.pin_id < b.pin_id;
}

struct EquipotentialNet {
  Id net_id = 0;
  std::vector<TerminalRef> terminals;
  std::vector<Id> conn_ids;
  LayoutPhysicalDomain domain = LayoutPhysicalDomain::kNone;
  bool is_rail = false;
  bool is_ground_rail = false;
  bool is_power_rail = false;
};

struct SteinerSegment {
  Point a;
  Point b;
};

struct SteinerTreeResult {
  std::vector<SteinerSegment> segments;
  std::vector<Point> steiner_points;
  std::size_t staggered_junction_count = 0;
};

// Returns true strictly for LayoutPhysicalDomain::kElectrical.
// DC potential Y-anchoring and electrical rail heuristics must never apply
// to kMechanical, kThermal, or kTwoPhase domains.
bool SupportsElectricalPotentialAnchoring(LayoutPhysicalDomain domain);

// Rigidly transforms physical block pins without reordering pin indices,
// matching canvas::core::TransformBlockPins(..., PortRotationMode::kPhysical).
std::vector<Pin> TransformPhysicalBlockPins(const std::vector<Pin>& pins,
                                            bool clockwise,
                                            bool flip_horizontal);

// Builds undirected equipotential hypernets from physical edges
// (EdgeLayoutHint::is_physical == true) using Union-Find over (block_id,
// pin_id) endpoints, and classifies electrical power/ground/high-fanout rails.
std::vector<EquipotentialNet> BuildEquipotentialNets(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const LayoutConfig& cfg = {});

// Builds a Rectilinear Steiner Minimum Tree using Prim's MST followed by
// Ho-Vijayan-Wong (1990) L-shape dynamic programming, then disambiguates all
// degree >= 4 cross junctions into staggered 3-way T-junctions.
SteinerTreeResult BuildHvwRsmtWithStaggeredT(
    const std::vector<Point>& terminals, double grid_snap = 5.0);

// Pure physical / electrical undirected layout & routing engine (Phase E0
// baseline). Output routes pass obstacle validation or fall back cleanly into
// fallback_route_conns.
LayoutResult ComputeElectricalLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg = {},
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints = {},
    const std::unordered_map<Id, Id>& area_parent_map = {});

// Mixed-domain hybrid layout coordinator (Phase E2): partitions upper G_phys
// (ComputeElectricalLayout) and lower G_ctrl (ComputeLayeredLayout), auto-flips
// closed-loop control RTL when sense anchors lie right of drive anchors,
// docks open-loop excitations cleanly, and routes cross-domain corridor edges
// with per-edge route_methods tracking and obstacle-safe fallback.
LayoutResult ComputeHybridLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg = {},
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints = {},
    const std::unordered_map<Id, Id>& area_parent_map = {});

// Top-level LayoutDispatcher: routes r_phys == 0 directly to
// ComputeLayeredLayout (zero regression), r_phys == 1 to
// ComputeElectricalLayout, and 0 < r_phys < 1 to ComputeHybridLayout.
LayoutResult ComputeAutoLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg = {},
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints = {},
    const std::unordered_map<Id, Id>& area_parent_map = {});

}  // namespace localroute

#endif  // LOCALROUTE_INCLUDE_LOCALROUTE_ELECTRICAL_LAYOUT_H_
