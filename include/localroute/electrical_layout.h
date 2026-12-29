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

// 严格仅对 LayoutPhysicalDomain::kElectrical 返回 true，确保直流电势 Y 轴
// 锚定与地轨启发式绝不作用于 kMechanical/kThermal/kTwoPhase，防止误拉机械点。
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

// 纯物理/电气无向图排版与布线主入口：Track C 母线 SLD 优先 -> Track A 梯形
// -> Track B PivotMDS+VPSC；候选折线经复验，失败边归入 fallback_route_conns。
LayoutResult ComputeElectricalLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg = {},
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints = {},
    const std::unordered_map<Id, Id>& area_parent_map = {});

// 混合域协同排版：上方 G_phys 走 ComputeElectricalLayout，下方 G_ctrl 走
// ComputeLayeredLayout；传感锚点在驱动右侧时自动切闭环 RTL 镜像，开环激励源
// 就近停靠，跨域走廊按边记录 route_methods 并安全回退；共享预算与质量门禁仅在
// 最终合并结果上统一判定，并按无锁质心回锚。
LayoutResult ComputeHybridLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg = {},
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints = {},
    const std::unordered_map<Id, Id>& area_parent_map = {});

// 顶层硬分流：r_phys==0 透传 ComputeLayeredLayout（控制图零回归），
// r_phys==1 走 ComputeElectricalLayout，0<r_phys<1 走 ComputeHybridLayout。
LayoutResult ComputeAutoLayout(
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const LayoutConfig& cfg = {},
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints = {},
    const std::unordered_map<Id, Id>& area_parent_map = {});

}  // namespace localroute

#endif  // LOCALROUTE_INCLUDE_LOCALROUTE_ELECTRICAL_LAYOUT_H_
