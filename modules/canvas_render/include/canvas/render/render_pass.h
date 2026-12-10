// Declares RenderSceneSnapshot, IRenderPass, and the 6-layer RenderPipeline.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#ifndef LOCALROUTE_CANVAS_RENDER_RENDER_PASS_H_
#define LOCALROUTE_CANVAS_RENDER_RENDER_PASS_H_

#include <QImage>
#include <QPainter>
#include <cstddef>
#include <functional>
#include <memory>
#include <unordered_map>
#include <vector>

#include "canvas/core/canvas_model.h"
#include "canvas/core/interaction_config.h"
#include "canvas/core/selection_model.h"
#include "canvas/core/theme_config.h"
#include "canvas/render/render_cache_manager.h"
#include "canvas/render/viewport_camera.h"
#include "localroute/local_route_solver.h"

namespace canvas::render {

/// Read-only scene view passed to all IRenderPass stages during frame rendering.
struct RenderSceneSnapshot {
  const std::unordered_map<localroute::Id, localroute::Block>* blocks = nullptr;
  const std::unordered_map<localroute::Id, localroute::Conn>* conns = nullptr;
  const std::unordered_map<localroute::Id, localroute::Route>* routes = nullptr;
  const core::CanvasModel* model = nullptr;
  const core::SelectionModel* selection = nullptr;

  ViewportCamera camera;
  core::ThemeConfig theme;
  core::InteractionConfig interaction;

  localroute::Id hovered_block_id = 0;
  int nesting_depth = 0;
  bool physical_domains_color_enabled = false;
  bool compilation_visual_preview_enabled = false;
  bool simulation_visual_preview_enabled = false;
  std::function<void(QPainter&)> tool_overlay_callback;
};

/// Single ordered rendering stage inside the 6-layer canvas pipeline.
class IRenderPass {
 public:
  virtual ~IRenderPass() = default;
  virtual const char* Name() const = 0;
  virtual int LayerIndex() const = 0;
  virtual void Render(QPainter& painter, const RenderSceneSnapshot& scene,
                      RenderFrameScratch& scratch,
                      RenderCacheManager& cache) const = 0;
};

/// Modular 6-layer headless/windowed QPainter pipeline (Qt5::Gui only).
// Executes ordered IRenderPass stages with painter save/restore isolation,
// supporting both live viewport painting and headless RenderToImage snapshots.
class RenderPipeline {
 public:
  void AddDefaultPasses();
  void AddPass(std::unique_ptr<IRenderPass> pass);
  void ClearPasses();

  std::size_t PassCount() const { return passes_.size(); }

  void RenderFrame(QPainter& painter, const RenderSceneSnapshot& scene);
  QImage RenderToImage(const RenderSceneSnapshot& scene, int logical_w,
                       int logical_h, double dpr = 1.0);

  RenderCacheManager& cache_manager() { return cache_; }
  const RenderCacheManager& cache_manager() const { return cache_; }

 private:
  std::vector<std::unique_ptr<IRenderPass>> passes_;
  RenderFrameScratch scratch_;
  RenderCacheManager cache_;
};

}  // namespace canvas::render

#endif  // LOCALROUTE_CANVAS_RENDER_RENDER_PASS_H_
