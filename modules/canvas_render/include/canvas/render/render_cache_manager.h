// Declares RenderFrameScratch and DPR-aware RenderCacheManager glyph/tile
// cache.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#ifndef LOCALROUTE_CANVAS_RENDER_RENDER_CACHE_MANAGER_H_
#define LOCALROUTE_CANVAS_RENDER_RENDER_CACHE_MANAGER_H_

#include <QImage>
#include <QLineF>
#include <QVector>
#include <cstddef>
#include <cstdint>
#include <list>
#include <unordered_map>
#include <vector>

#include "canvas/core/canvas_model.h"
#include "canvas/core/theme_config.h"
#include "localroute/local_route_solver.h"

namespace canvas::render {

struct RenderFrameScratch {
  std::vector<double> crossing_coords;

  void Clear() { crossing_coords.clear(); }
};

/// Offscreen image cache for subsystem/model content previews, keyed by
/// (block_id, cache_version, dpr) with bounded LRU eviction.
class RenderCacheManager {
 public:
  explicit RenderCacheManager(std::size_t max_entries = 256);

  void SetDpr(double dpr);
  void InvalidateAll();
  const QImage& GetOrBuildPreview(localroute::Id block_id,
                                  const core::CanvasBlockState& state,
                                  const core::ThemeConfig& theme);

  double dpr() const { return dpr_; }
  std::uint64_t cache_version() const { return cache_version_; }
  std::size_t size() const { return cache_.size(); }

 private:
  struct Entry {
    localroute::Id block_id = 0;
    std::uint64_t version = 0;
    double dpr = 1.0;
    QImage image;
  };

  std::size_t max_entries_ = 256;
  double dpr_ = 1.0;
  std::uint64_t cache_version_ = 1;
  std::list<Entry> lru_;
  std::unordered_map<localroute::Id, std::list<Entry>::iterator> cache_;
};

}  // namespace canvas::render

#endif  // LOCALROUTE_CANVAS_RENDER_RENDER_CACHE_MANAGER_H_
