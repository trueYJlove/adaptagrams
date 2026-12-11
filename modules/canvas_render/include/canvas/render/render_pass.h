// Declares RenderSceneSnapshot, IRenderPass, and the ordered RenderPipeline.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#ifndef LOCALROUTE_CANVAS_RENDER_RENDER_PASS_H_
#define LOCALROUTE_CANVAS_RENDER_RENDER_PASS_H_

#include <QPainter>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "canvas/core/theme_config.h"
#include "canvas/render/viewport_camera.h"

namespace canvas::render {

/// Lightweight per-frame camera and background state passed to IRenderPass.
struct RenderSceneSnapshot {
  ViewportCamera camera;
  std::uint32_t canvas_background = core::ThemeTokens::kCanvasBackground;
};

/// Single ordered rendering stage inside the canvas pipeline.
class IRenderPass {
 public:
  virtual ~IRenderPass() = default;
  virtual const char* Name() const = 0;
  virtual int LayerIndex() const = 0;
  virtual void Render(QPainter& painter,
                      const RenderSceneSnapshot& scene) const = 0;
};

/// Modular ordered QPainter pipeline (Qt5::Gui only).
/// Executes IRenderPass stages in LayerIndex order with save/restore isolation.
class RenderPipeline {
 public:
  void AddPass(std::unique_ptr<IRenderPass> pass);
  void ClearPasses();

  std::size_t PassCount() const { return passes_.size(); }

  void RenderFrame(QPainter& painter, const RenderSceneSnapshot& scene);

 private:
  std::vector<std::unique_ptr<IRenderPass>> passes_;
};

}  // namespace canvas::render

#endif  // LOCALROUTE_CANVAS_RENDER_RENDER_PASS_H_
