#ifndef LOCALROUTE_SRC_ELECTRICAL_PLACEMENT_SOLVERS_H_
#define LOCALROUTE_SRC_ELECTRICAL_PLACEMENT_SOLVERS_H_

#include <cstddef>
#include <unordered_map>
#include <utility>
#include <vector>

#include "localroute/electrical_layout.h"

namespace localroute {
namespace electrical_detail {

struct PivotMdsProblem {
  std::vector<std::size_t> pivots;
  std::vector<std::vector<int>> piv_dist;
};

struct PivotStressBandConstraints {
  const std::vector<std::size_t>* band_of = nullptr;
  double inter_band_weight_scale = 1.0;
  const std::vector<double>* y_min = nullptr;
  const std::vector<double>* y_max = nullptr;
};

// Exact O(m) 1D-VPSC (Pool Adjacent Violators Algorithm) over sorted targets:
// minimizes sum_i (x[i] - target_x[i])^2 s.t.
// x[i+1] - x[i] >= 0.5 * (w[i] + w[i+1]) + gap.
std::vector<double> Solve1DVpsc(const std::vector<double>& target_x,
                                const std::vector<double>& w,
                                double gap);

// Fast O(N log N) scanline 2D overlap removal accounting for label pads,
// obstacle clearance, and outward grid snapping.
void RemoveOverlapsVpsc2D(std::vector<std::pair<Id, Rect>>* placed_blocks,
                          const std::unordered_map<Id, BlockLayoutHint>& hints,
                          const LayoutConfig& cfg,
                          bool preserve_unmoved_axes = false);

// Farthest-point pivot BFS + double-centered PivotMDS spectral initialization.
// When `avoid_quadratic_bow` is true, tests e1 vs e2 orthogonalized against
// {1, cx, cx^2} so wide rectangular grids do not fold into a U-shaped bow.
void ComputePivotMdsInit(
    const std::vector<std::size_t>& comp,
    const std::vector<int>& local_idx,
    const std::vector<std::vector<std::size_t>>& adj,
    std::size_t first_pivot,
    std::size_t max_pivots,
    double ideal_len,
    bool avoid_quadratic_bow,
    PivotMdsProblem* prob_out,
    std::vector<double>* cx_out,
    std::vector<double>* cy_out);

// Localized O(k * m) Pivot Stress Majorization with optional Dig-CoLa Y bands.
void RunPivotStressIterations(
    const std::vector<std::size_t>& comp,
    const std::vector<int>& local_idx,
    const std::vector<std::vector<std::size_t>>& adj,
    const PivotMdsProblem& prob,
    double ideal_len,
    int iters,
    std::vector<double>* cx_inout,
    std::vector<double>* cy_inout,
    const PivotStressBandConstraints* bands = nullptr);

}  // namespace electrical_detail
}  // namespace localroute

#endif  // LOCALROUTE_SRC_ELECTRICAL_PLACEMENT_SOLVERS_H_
