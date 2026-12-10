// Declares concrete render passes, zoom-adaptive metrics, and domain colors.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#ifndef LOCALROUTE_CANVAS_RENDER_RENDER_PASSES_H_
#define LOCALROUTE_CANVAS_RENDER_RENDER_PASSES_H_

#include <QColor>
#include <QFont>
#include <QPen>
#include <QString>
#include <array>
#include <functional>
#include <unordered_map>
#include <utility>
#include <vector>

#include "canvas/core/canvas_model.h"
#include "canvas/core/theme_config.h"
#include "canvas/render/render_pass.h"

namespace canvas::render {

// Single source of truth for physical-domain accent colors shared across
// wires, terminals, and block symbols so domain palettes never diverge.
/// Resolves the stroke/accent color for a physical domain, returning `fallback`
/// when `enabled` is false or `domain` is `PhysicalDomain::kNone`.
QColor ResolveDomainColor(core::PhysicalDomain domain, bool enabled,
                          const core::ThemeConfig& theme,
                          const QColor& fallback);

/// Overload using `theme.block_border` as the fallback color.
QColor ResolveDomainColor(core::PhysicalDomain domain, bool enabled,
                          const core::ThemeConfig& theme);

/// Creates a proportional sans-serif canvas font with Qt::PreferNoHinting
/// and kerning enabled for uniform glyph advance across continuous zooms.
QFont MakeCanvasFont(const QString& family, double point_size_f,
                     int weight = QFont::Normal);

/// Computes smooth continuous cosmetic border width in screen px across all
/// zoom factors (clamped to [1.0, 4.0] px, never jumping discretely).
double ComputeBlockBorderScreenWidthPx(double zoom, double base_px = 1.0);

/// Computes smooth continuous opacity factor in [0.15, 1.0] for zoomed-out
/// views (1.0 at zoom >= 1.0, tapering continuously as zoom < 1.0) shared by
/// control block borders and unselected control/physical wires.
double ComputeBlockBorderOpacityFactor(double zoom);

/// Applies ComputeBlockBorderOpacityFactor(zoom) to a block border or wire
/// color.
QColor ApplyBlockBorderZoomFade(const QColor& border_color, double zoom);

/// Computes smooth continuous selection outline width in screen px across all
/// zoom factors (2.0 px at 100% up to 6.5 px at 1000%).
double ComputeBlockSelectionOutlineWidthPx(double zoom);

/// Computes smooth continuous selection outer glow width in screen px.
double ComputeBlockSelectionGlowWidthPx(double zoom);

/// Computes selection outline outset in screen px so the highlight hugs flush
/// outside the scaled black block border with zero gap and zero overlap.
double ComputeBlockSelectionOutsetPx(double zoom, double border_base_px = 1.0);

/// Computes multi-selection group bounding box outset in screen px, scaling
/// monotonically with block selection outline + glow so it never cuts across
/// enlarged single-block outlines.
double ComputeMultiBoxOutsetPx(double zoom, double base_outset_px,
                               double border_base_px = 1.0);

struct AdaptiveArrowGeometry {
  double eff_len = 8.0;
  double eff_half_w = 4.4;
  double tip_inset_px = 0.0;
  double tip_inset_world = 0.0;
  double wire_trim = 0.0;
};

/// Computes adaptive arrowhead geometry and wire end trim length so degenerate
/// short narrow-gap final segments shrink cleanly without crossing 90-deg bends
/// or dropping highlighted terminal segments.
AdaptiveArrowGeometry ComputeAdaptiveArrowGeometry(double base_arrow_len,
                                                   double base_arrow_half_w,
                                                   double tip_inset_px,
                                                   double zoom, double stub_len,
                                                   bool is_highlighted);

/// Trims an upstream shared parent prefix from a selected child route when an
/// unselected sibling shares that prefix. Returns true if out_trimmed changed.
bool TrimHighlightedRouteAgainstUnselected(
    const std::vector<localroute::Point>& pts,
    const std::vector<const std::vector<localroute::Point>*>& unselected_sibs,
    std::vector<localroute::Point>* out_trimmed);

struct HighlightedBranchEntry {
  localroute::Id conn_id = 0;
  std::vector<localroute::Point> points;
  bool is_ref_emphasized = false;
  bool is_parent_trunk = false;
  bool emit_arrow = true;
  bool is_trimmed = false;
  bool is_branch_tail = false;
};

struct HighlightedBranchPlan {
  std::vector<HighlightedBranchEntry> entries;
  std::unordered_map<localroute::Id, std::vector<localroute::Point>>
      trimmed_routes;
};

/// Shared single-truth planner for highlighted signal branch splitting,
/// upstream parent trunk trimming on partial child selection, and
/// reference-trunk emphasis across both live canvas and offscreen/rubber-band
/// pipelines.
HighlightedBranchPlan BuildHighlightedBranchPlan(
    const std::vector<localroute::Id>& routed_hi_cids,
    const std::unordered_map<localroute::Id, localroute::Conn>& all_conns,
    const std::unordered_map<localroute::Id, localroute::Route>& routes,
    const std::unordered_map<localroute::Id, std::uint64_t>& conn_net_ids,
    bool no_other_sel, bool all_selected_single_net, bool is_multi_selection,
    localroute::Id reference_conn_id);

/// Computes smooth continuous screen-space scale factor for block soft drop
/// shadows (1.0 at 100%, growing smoothly to 2.5 at 1000%, and gently
/// tapering below 100% so shadows remain visible and proportional at all
/// zooms).
double ComputeSoftShadowScale(double zoom);

struct SnappedBlockFrame {
  QRectF snapped_rect;
  QRectF border_outer;
  QRectF border_inner;
};

/// Returns whether the block shape uses an axis-aligned rectangular outline.
bool IsAxisAlignedRectBlockShape(core::BlockShape shape);

/// Computes integer-snapped screen-space frame and exact outer/inner border
/// rects shared by Layer 3 block borders and Layer 5 selection outlines.
SnappedBlockFrame ComputeSnappedBlockFrame(const QRectF& screen_rect,
                                           double zoom,
                                           double border_base_px = 1.0);

/// Draws an axis-aligned rectangular block fill and pure solid border in
/// screen coordinates with Antialiasing disabled (supports single-color or
/// left/right split multi-domain border).
void DrawSnappedRectBlockBorder(QPainter& painter, const QRectF& screen_rect,
                                double zoom, double border_base_px,
                                const QBrush& fill_brush,
                                const QColor& left_border_color,
                                const QColor& right_border_color);

/// Draws the per-block selection blue outline (and optional outer glow) as
/// 4 exact screen-space strips flush against border_outer with zero gap and
/// zero overlap onto the pure black border.
void DrawBlockSelectionFrame(QPainter& painter, const QRectF& screen_rect,
                             double zoom, double border_base_px,
                             const QColor& outline_color,
                             const QColor& glow_color, bool draw_glow);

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

inline constexpr double kSoftShadowOffsetXPx = 3.0;
inline constexpr double kSoftShadowOffsetYPx = 3.5;

/// 7 concentric screen-constant soft shadow spread rings around
/// (kSoftShadowOffsetXPx, kSoftShadowOffsetYPx).
inline constexpr std::array<SoftShadowLayer, 7> kSoftShadowLayers = {{
    {4.5, 5, 8},
    {3.6, 8, 12},
    {2.8, 12, 18},
    {2.0, 17, 24},
    {1.3, 22, 30},
    {0.6, 28, 38},
    {0.0, 34, 46},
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
