// Implements RenderPipeline pass registration, sorting, and offscreen
// rendering.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#include "canvas/render/render_pass.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "canvas/render/render_passes.h"

namespace canvas::render {

// Registers the 6 canonical canvas layers in deterministic back-to-front order:
// GridBackground -> Area -> SignalAndCrossing -> BlockAndAnnotation ->
// InteractionPreview -> ScreenOverlay.
void RenderPipeline::AddDefaultPasses() {
  ClearPasses();
  AddPass(std::make_unique<GridBackgroundPass>());
  AddPass(std::make_unique<AreaPass>());
  AddPass(std::make_unique<SignalAndCrossingPass>());
  AddPass(std::make_unique<BlockAndAnnotationPass>());
  AddPass(std::make_unique<InteractionPreviewPass>());
  AddPass(std::make_unique<ScreenOverlayPass>());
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
  cache_.SetDpr(scene.camera.dpr());
  scratch_.Clear();
  for (const std::unique_ptr<IRenderPass>& pass : passes_) {
    painter.save();
    pass->Render(painter, scene, scratch_, cache_);
    painter.restore();
  }
}

QImage RenderPipeline::RenderToImage(const RenderSceneSnapshot& scene,
                                     int logical_w, int logical_h, double dpr) {
  const int safe_w = std::max(1, logical_w);
  const int safe_h = std::max(1, logical_h);
  const double safe_dpr = std::max(1.0, dpr);
  QImage img(static_cast<int>(std::ceil(safe_w * safe_dpr)),
             static_cast<int>(std::ceil(safe_h * safe_dpr)),
             QImage::Format_ARGB32_Premultiplied);
  img.setDevicePixelRatio(safe_dpr);
  img.fill(Qt::transparent);

  RenderSceneSnapshot local = scene;
  local.camera.SetViewport(safe_w, safe_h, safe_dpr);

  QPainter painter(&img);
  RenderFrame(painter, local);
  painter.end();
  return img;
}

}  // namespace canvas::render
