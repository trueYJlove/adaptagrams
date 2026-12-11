// Internal declarations for reusable electrical placement solvers: 1D/2D
// VPSC overlap removal, shelf packing, PivotMDS init, and stress iterations.
// See docs/guide/09_electrical_and_hybrid_layout.md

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

double ComputeVpscPadGap(const LayoutConfig& cfg);

Rect MakeLabelPaddedRect(const Rect& r, const BlockLayoutHint& h,
                         double half_gap);

bool ComputeRectsBBox(const std::vector<std::pair<Id, Rect>>& rects, Rect* out);

void RecenterPlacedBlocks(std::vector<std::pair<Id, Rect>>* placed,
                          Rect orig_bbox, bool has_orig_bbox, double grid_snap,
                          std::unordered_map<Id, Rect>* mirror_rects = nullptr);

struct ShelfBox2D {
  std::size_t index = 0;
  double w = 0.0;
  double h = 0.0;
};

struct ShelfPlacement2D {
  std::size_t index = 0;
  double x = 0.0;
  double y = 0.0;
};

void PackComponentBoxes2DShelf(
    const std::vector<ShelfBox2D>& boxes, double max_row_w, double comp_gap,
    double grid_snap, bool wrap_before_place,
    std::vector<ShelfPlacement2D>* placements_out, double* max_w_out = nullptr,
    double* bottom_out = nullptr);

// Fast O(N log N) scanline 2D overlap removal accounting for label pads,
// obstacle clearance, and outward grid snapping.
void RemoveOverlapsVpsc2D(std::vector<std::pair<Id, Rect>>* placed_blocks,
                          const std::unordered_map<Id, BlockLayoutHint>& hints,
                          const LayoutConfig& cfg,
                          bool preserve_unmoved_axes = false);

// Orthonormalizes {1, xs, xs^2} via Gram-Schmidt into linear (`b1_out`) and
// quadratic (`b2_out`) unit basis vectors. Returns {has_b1, has_b2}.
std::pair<bool, bool> BuildQuadraticOrthonormalBasis(
    const std::vector<double>& xs,
    std::vector<double>* b1_out,
    std::vector<double>* b2_out);

// Removes mean and projects out `b1`/`b2` from `y`, returning residual energy
// fraction (res_var / tot_var) and writing the residual to `res_out`.
double OrthogonalResidualFraction(const std::vector<double>& y,
                                  const std::vector<double>& b1,
                                  const std::vector<double>& b2,
                                  bool has_b1, bool has_b2,
                                  std::vector<double>* res_out);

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
