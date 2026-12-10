// Implements SpatialSceneIndex bounding-box upsert, removal, and rect queries.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#include "canvas/core/spatial_scene_index.h"

#include <algorithm>

namespace canvas::core {
namespace {

localroute::Rect NormalizeRect(const localroute::Rect& r) {
  return {std::min(r.l, r.r), std::min(r.t, r.b), std::max(r.l, r.r),
          std::max(r.t, r.b)};
}

}  // namespace

SpatialSceneIndex::SpatialSceneIndex(double cell_size)
    : cell_size_(cell_size > 0.0 ? cell_size : 256.0), grid_(cell_size_) {}

void SpatialSceneIndex::Clear(double cell_size) {
  if (cell_size > 0.0) {
    cell_size_ = cell_size;
  }
  grid_ = localroute::SpatialGrid<localroute::Id>(cell_size_);
  active_ids_.clear();
}

void SpatialSceneIndex::Reserve(std::size_t n) { active_ids_.reserve(n); }

void SpatialSceneIndex::Upsert(localroute::Id id,
                               const localroute::Rect& bounds) {
  if (active_ids_.count(id) != 0) {
    grid_.Remove(id);
  } else {
    active_ids_.insert(id);
  }
  grid_.Insert(id, NormalizeRect(bounds), /*allow_overflow=*/true);
}

bool SpatialSceneIndex::Remove(localroute::Id id) {
  if (!active_ids_.erase(id)) {
    return false;
  }
  grid_.Remove(id);
  return true;
}

std::vector<localroute::Id> SpatialSceneIndex::Query(
    const localroute::Rect& rect) const {
  return grid_.Query(NormalizeRect(rect));
}

}  // namespace canvas::core
