// Implements RenderPipeline pass registration, sorting, and GridBackgroundPass.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#include "canvas/render/render_pass.h"

#include <QColor>
#include <QRectF>
#include <algorithm>
#include <utility>

#include "canvas/render/render_passes.h"

namespace canvas::render {

void GridBackgroundPass::Render(QPainter& painter,
                                const RenderSceneSnapshot& scene) const {
  const std::uint32_t argb = scene.canvas_background;
  const QColor bg(static_cast<int>((argb >> 16) & 0xFFu),
                  static_cast<int>((argb >> 8) & 0xFFu),
                  static_cast<int>(argb & 0xFFu),
                  static_cast<int>((argb >> 24) & 0xFFu));
  const QRectF bg_rect(0.0, 0.0, scene.camera.viewport_width(),
                       scene.camera.viewport_height());
  painter.fillRect(bg_rect, bg);
}

void RenderPipeline::AddPass(std::unique_ptr<IRenderPass> pass) {
  if (!pass) {
    return;
  }
  passes_.push_back(std::move(pass));
  std::stable_sort(
      passes_.begin(), passes_.end(),
      [](const std::unique_ptr<IRenderPass>& a,
         const std::unique_ptr<IRenderPass>& b) {
        return a->LayerIndex() < b->LayerIndex();
      });
}

void RenderPipeline::ClearPasses() { passes_.clear(); }

void RenderPipeline::RenderFrame(QPainter& painter,
                                 const RenderSceneSnapshot& scene) {
  for (const std::unique_ptr<IRenderPass>& pass : passes_) {
    painter.save();
    pass->Render(painter, scene);
    painter.restore();
  }
}

}  // namespace canvas::render
