#ifndef LOCALROUTE_CANVAS_RENDER_RENDER_PASSES_H_
#define LOCALROUTE_CANVAS_RENDER_RENDER_PASSES_H_

#include <QFont>
#include <QString>
#include <functional>
#include <utility>

#include "canvas/core/canvas_model.h"
#include "canvas/render/render_pass.h"

namespace canvas::render {

/// Formats block face main_parameter text, degrading to overflow_placeholder
/// (such as "-K-" or "-C-") when available width is exceeded.
QString FormatBlockFaceParameter(const core::CanvasBlockState& visual,
                                 const QFont& font, double available_width);

class GridBackgroundPass final : public IRenderPass {
 public:
  const char* Name() const override { return "GridBackgroundPass"; }
  int LayerIndex() const override { return 0; }
  void Render(QPainter& painter, const RenderSceneSnapshot& scene,
              RenderFrameScratch& scratch,
              RenderCacheManager& cache) const override;
};

class AreaPass final : public IRenderPass {
 public:
  const char* Name() const override { return "AreaPass"; }
  int LayerIndex() const override { return 1; }
  void Render(QPainter& painter, const RenderSceneSnapshot& scene,
              RenderFrameScratch& scratch,
              RenderCacheManager& cache) const override;
};

class SignalAndCrossingPass final : public IRenderPass {
 public:
  const char* Name() const override { return "SignalAndCrossingPass"; }
  int LayerIndex() const override { return 2; }
  void Render(QPainter& painter, const RenderSceneSnapshot& scene,
              RenderFrameScratch& scratch,
              RenderCacheManager& cache) const override;
};

class BlockAndAnnotationPass final : public IRenderPass {
 public:
  const char* Name() const override { return "BlockAndAnnotationPass"; }
  int LayerIndex() const override { return 3; }
  void Render(QPainter& painter, const RenderSceneSnapshot& scene,
              RenderFrameScratch& scratch,
              RenderCacheManager& cache) const override;
};

class InteractionPreviewPass final : public IRenderPass {
 public:
  const char* Name() const override { return "InteractionPreviewPass"; }
  int LayerIndex() const override { return 4; }
  void Render(QPainter& painter, const RenderSceneSnapshot& scene,
              RenderFrameScratch& scratch,
              RenderCacheManager& cache) const override;
};

class ScreenOverlayPass final : public IRenderPass {
 public:
  const char* Name() const override { return "ScreenOverlayPass"; }
  int LayerIndex() const override { return 5; }
  void Render(QPainter& painter, const RenderSceneSnapshot& scene,
              RenderFrameScratch& scratch,
              RenderCacheManager& cache) const override;
};

/// Lightweight host-delegated pass for progressive Strangler-Fig migration.
class CallbackRenderPass final : public IRenderPass {
 public:
  using RenderFn = std::function<void(QPainter&, const RenderSceneSnapshot&)>;

  CallbackRenderPass(const char* name, int layer_index, RenderFn fn)
      : name_(name), layer_index_(layer_index), fn_(std::move(fn)) {}

  const char* Name() const override { return name_; }
  int LayerIndex() const override { return layer_index_; }
  void Render(QPainter& painter, const RenderSceneSnapshot& scene,
              RenderFrameScratch& /*scratch*/,
              RenderCacheManager& /*cache*/) const override {
    if (fn_) {
      fn_(painter, scene);
    }
  }

 private:
  const char* name_ = "CallbackRenderPass";
  int layer_index_ = 0;
  RenderFn fn_;
};

}  // namespace canvas::render

#endif  // LOCALROUTE_CANVAS_RENDER_RENDER_PASSES_H_
