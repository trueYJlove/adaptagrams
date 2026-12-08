#ifndef LOCALROUTE_CANVAS_RENDER_RENDER_PASSES_H_
#define LOCALROUTE_CANVAS_RENDER_RENDER_PASSES_H_

#include <QColor>
#include <QFont>
#include <QPen>
#include <QString>
#include <array>
#include <functional>
#include <utility>

#include "canvas/core/canvas_model.h"
#include "canvas/render/render_pass.h"

namespace canvas::render {

/// Creates a proportional sans-serif canvas font with Qt::PreferNoHinting
/// and kerning enabled for uniform glyph advance across continuous zooms.
QFont MakeCanvasFont(const QString& family, double point_size_f,
                     int weight = QFont::Normal);

/// Computes smooth continuous cosmetic border width in screen px across all
/// zoom factors (clamped to [1.0, 2.0] px, never jumping discretely).
double ComputeBlockBorderScreenWidthPx(double zoom, double base_px = 1.0);

/// Computes odd-integer screen-space highlight halo width in [5, 9] px for
/// selected signal wires so a 1 px pure-black core always stays centered.
int ComputeSelectedWireHaloWidthPx(double zoom, bool is_reference);

/// Computes zoom-responsive cosmetic screen-space pen width for the outer
/// selection halo stroked around a selected arrowhead polygon (visible outer
/// margin is half the returned pen width, always >= wire side halo and
/// scaling smoothly with zoom so zoomed-in arrowheads stay well-wrapped).
double ComputeSelectedArrowHaloWidthPx(double zoom, bool is_reference);

/// Computes zoom-synchronized screen-space stroke width (px) for physical
/// conserving wires, electrical symbol internal leads, and busbar stems so
/// wires and component leads share identical thickness and scale proportionally
/// together across all zoom levels (with a 1.0 px visibility floor).
double ComputePhysicalWireScreenWidthPx(double zoom,
                                        double base_world_px = 1.4);

/// Computes zoom-synchronized screen-space selection halo width (px) for a
/// physical wire so its blue outer wrap stays balanced and is never swallowed
/// by the scaled physical wire core at high zoom.
double ComputeSelectedPhysicalWireHaloWidthPx(double zoom, bool is_reference,
                                              double base_world_px = 1.4);

/// Builds a cosmetic screen-space QPen for selected wire halos using
/// Qt::RoundCap and Qt::RoundJoin for smooth rounded bends.
QPen MakeSelectedWireHaloPen(const QColor& color, double zoom,
                             bool is_reference);

/// Builds a cosmetic screen-space QPen for selected arrowhead outer halos
/// using Qt::RoundCap and Qt::RoundJoin for rounded vertex wrapping.
QPen MakeSelectedArrowHaloPen(const QColor& color, double zoom,
                              bool is_reference);

struct SoftShadowLayer {
  double spread_px = 0.0;
  int normal_alpha = 0;
  int accent_alpha = 0;
};

/// 5 concentric screen-constant soft shadow spread rings around dx=2.0, dy=2.5 px.
inline constexpr std::array<SoftShadowLayer, 5> kSoftShadowLayers = {{
    {4.5, 4, 8},
    {3.5, 6, 12},
    {2.5, 8, 16},
    {1.5, 10, 20},
    {0.5, 12, 24},
}};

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
