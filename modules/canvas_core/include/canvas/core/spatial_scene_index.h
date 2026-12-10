// Declares SpatialSceneIndex for fast axis-aligned block viewport/hit queries.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#ifndef LOCALROUTE_CANVAS_CORE_SPATIAL_SCENE_INDEX_H_
#define LOCALROUTE_CANVAS_CORE_SPATIAL_SCENE_INDEX_H_

#include <cstddef>
#include <unordered_set>
#include <vector>

#include "localroute/spatial_grid_index.h"

namespace canvas::core {

/// Safe AABB spatial index tracking active object IDs for O(1) upsert/remove
/// and spatial hit-test / viewport pruning without duplicate-insert exceptions.
class SpatialSceneIndex {
 public:
  explicit SpatialSceneIndex(double cell_size = 256.0);

  void Clear(double cell_size = 0.0);
  void Reserve(std::size_t n);
  void Upsert(localroute::Id id, const localroute::Rect& bounds);
  bool Remove(localroute::Id id);
  bool Contains(localroute::Id id) const { return active_ids_.count(id) != 0; }
  std::vector<localroute::Id> Query(const localroute::Rect& rect) const;

  std::size_t size() const { return active_ids_.size(); }
  double cell_size() const { return cell_size_; }

 private:
  double cell_size_ = 256.0;
  localroute::SpatialGrid<localroute::Id> grid_;
  std::unordered_set<localroute::Id> active_ids_;
};

}  // namespace canvas::core

#endif  // LOCALROUTE_CANVAS_CORE_SPATIAL_SCENE_INDEX_H_
