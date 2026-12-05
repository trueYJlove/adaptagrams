#ifndef LOCALROUTE_SRC_BUSBAR_SLD_LAYOUT_H_
#define LOCALROUTE_SRC_BUSBAR_SLD_LAYOUT_H_

#include <unordered_map>
#include <utility>
#include <vector>

#include "localroute/electrical_layout.h"

namespace localroute {

namespace electrical_detail {
std::vector<Pin> ApplyPhysicalPose(const std::vector<Pin>& pins,
                                   bool orig_flipped, int orig_qt,
                                   bool target_flipped, int target_qt);
void RemoveOverlapsVpsc2D(std::vector<std::pair<Id, Rect>>* placed_blocks,
                          const std::unordered_map<Id, BlockLayoutHint>& hints,
                          const LayoutConfig& cfg,
                          bool preserve_unmoved_axes = false);
void PlaceSparsePivotStressTrackB(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<EquipotentialNet>& nets, const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects, Rect orig_bbox, bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out);
}  // namespace electrical_detail

namespace sld_detail {

// Runs Track C (busbar-centric power-grid SLD layout engine: Stages C0-C3,
// including Stage C1 Modes 1-3) on a pure-physical subgraph containing at least
// one explicit busbar.
// Populates `placed_blocks_out`, `final_rects_out`, `working_blocks_out`, and
// updates `result_out->block_quarter_turns` / `block_updated_pins` so the caller
// can proceed directly to RouteElectricalNetsAndValidate.
// Returns false if Track C declines (e.g., no movable busbar), allowing
// ComputeElectricalLayout to fall back cleanly.
bool TryPlaceBusbarSldTrackC(
    const std::vector<Id>& movable_ids,
    const std::unordered_map<Id, Block>& blocks,
    const std::unordered_map<Id, Conn>& conns,
    const std::unordered_map<Id, BlockLayoutHint>& hints,
    const std::unordered_map<Id, EdgeLayoutHint>& edge_hints,
    const std::vector<EquipotentialNet>& nets,
    const LayoutConfig& cfg,
    const std::vector<Rect>& locked_rects,
    Rect orig_bbox,
    bool has_orig_bbox,
    std::vector<std::pair<Id, Rect>>* placed_blocks_out,
    std::unordered_map<Id, Rect>* final_rects_out,
    std::unordered_map<Id, Block>* working_blocks_out,
    LayoutResult* result_out);

}  // namespace sld_detail
}  // namespace localroute

#endif  // LOCALROUTE_SRC_BUSBAR_SLD_LAYOUT_H_
