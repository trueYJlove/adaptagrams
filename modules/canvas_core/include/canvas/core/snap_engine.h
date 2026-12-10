// Declares SnapEngine, SnapState, and 4-tier smart-guide alignment types.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#ifndef LOCALROUTE_CANVAS_CORE_SNAP_ENGINE_H_
#define LOCALROUTE_CANVAS_CORE_SNAP_ENGINE_H_

#include <vector>

#include "canvas/core/interaction_config.h"
#include "localroute/local_route_solver.h"

namespace canvas::core {

enum class SnapPriority {
  kNone = 0,
  kGrid = 1,
  kEdge = 2,
  kCenter = 3,
  kPort = 4,
};

struct SnapGuideLine {
  bool vertical = false;
  double coord = 0.0;
  double span_min = 0.0;
  double span_max = 0.0;
  SnapPriority priority = SnapPriority::kNone;
};

struct SnapAxisLock {
  bool locked = false;
  double coord = 0.0;
  SnapPriority priority = SnapPriority::kNone;
  double feature_offset = 0.0;
  double acquire_tol_world = 0.0;
};

struct SnapState {
  SnapAxisLock x_lock;
  SnapAxisLock y_lock;

  void Reset() {
    x_lock = SnapAxisLock{};
    y_lock = SnapAxisLock{};
  }
};

struct SnapResult {
  double dx = 0.0;
  double dy = 0.0;
  std::vector<SnapGuideLine> guides;
  SnapPriority x_priority = SnapPriority::kNone;
  SnapPriority y_priority = SnapPriority::kNone;
};

/// 4-tier priority smart guide & port alignment solver with zoom-adaptive
/// tolerances and axis hysteresis locking.
// Resolves drag deltas under strict priority (kPort > kCenter > kEdge > kGrid)
// using zoom-scaled tolerances and per-axis hysteresis locks to avoid jitter.
class SnapEngine {
 public:
  SnapResult ComputeSnap(
      const localroute::Block& moving_block, double raw_dx, double raw_dy,
      const std::vector<localroute::Block>& candidates, double zoom,
      const InteractionConfig& cfg, SnapState* state = nullptr,
      const std::vector<localroute::Conn>& active_conns = {},
      bool enable_grid_snap = false) const;
};

}  // namespace canvas::core

#endif  // LOCALROUTE_CANVAS_CORE_SNAP_ENGINE_H_
