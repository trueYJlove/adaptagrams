// Shared render state structs and color/painter helpers for canvas painting.
// Declares BranchParentOverlayTrunk and Layer2RenderState.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_CANVAS_RENDER_HELPERS_H_
#define LOCALROUTE_CANVAS_WIDGETS_CANVAS_RENDER_HELPERS_H_

#include <QColor>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QRectF>
#include <QVector>
#include <array>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "canvas/render/render_passes.h"
#include "canvas_model.h"
#include "interaction_config.h"
#include "localroute/local_orthogonal_router.h"

namespace canvas_render_internal {

inline QColor TokenColor(std::uint32_t rgba) {
  return QColor::fromRgba(static_cast<QRgb>(rgba));
}

inline QColor DomainColor(PhysicalDomain domain, bool domain_colors_enabled,
                          const ThemeConfig& theme) {
  return canvas::render::ResolveDomainColor(domain, domain_colors_enabled,
                                            theme);
}

inline QColor SampleTimeBadgeColor(const std::string& sample_time,
                                   const ThemeConfig& theme) {
  return TokenColor(canvas::core::ResolveSampleTimeColor(
      sample_time, theme.sample_time_palette));
}

// Opaque, pixel-aligned orthogonal bodies with round caps at integer scale.
void DrawRoundHaloBatch(QPainter& painter, const QColor& halo, int width,
                        const QVector<QRect>& halos,
                        const QVector<QPoint>& caps);

void DrawBlockShape(QPainter* painter, BlockShape shape, const QRectF& rect,
                    const CanvasBlockState* visual, const ThemeConfig& theme,
                    bool halo_stroke_only = false, bool shadow_only = false,
                    double zoom = 1.0);

void DrawOrientedBlockShape(QPainter* painter, BlockShape shape,
                            const QRectF& rect, const CanvasBlockState* visual,
                            bool crisp_1px, const ThemeConfig& theme,
                            bool halo_stroke_only = false,
                            bool shadow_only = false, double zoom = 1.0);

QPixmap BuildContentPreviewPixmap(const CanvasBlockState& state, double dpr,
                                  const ThemeConfig& theme);

localroute::Point RoutePointAtFraction(
    const std::vector<localroute::Point>& points, double frac);

CanvasSignalState ResolveRenderSignal(const CanvasModel& model,
                                      localroute::Id cid,
                                      bool compilation_preview);

QColor SourceBlockFgColor(
    const CanvasModel& model,
    const std::unordered_map<localroute::Id, localroute::Conn>& all_conns,
    localroute::Id cid);

bool IsCompiledCustomWire(
    const CanvasModel& model,
    const std::unordered_map<localroute::Id, localroute::Conn>& all_conns,
    localroute::Id cid, bool compilation_preview);

// One flag per joint, in input order. Only highlighted geometry downstream
// of its (possibly trimmed) start owns the blue halo.
std::vector<std::uint8_t> HighlightedJointMask(
    const std::vector<localroute::Point>& joints,
    const std::vector<localroute::Id>& highlighted,
    const std::unordered_map<localroute::Id, localroute::Route>& routes,
    const std::unordered_map<localroute::Id, std::vector<localroute::Point>>&
        trimmed);

}  // namespace canvas_render_internal

struct BranchParentOverlayTrunk {
  localroute::Id conn_id = 0;
  std::vector<localroute::Point> points;
  bool is_ref_trunk = false;
};

struct Layer2RenderState {
  bool high_detail = false;
  bool low_detail = false;
  bool crisp_1px = false;
  double inv_zoom = 1.0;
  bool draw_solder = false;
  bool draw_crossings = false;
  bool draw_arrows = false;
  double arrow_len = 6.0;
  std::size_t drawn_conns = 0;
  std::size_t total_gap_fades = 0;
  std::array<std::vector<QPainterPath>, 9> hop_paths;
  std::vector<localroute::Point> normal_solder_joints;
  std::vector<localroute::Point> hi_solder_joints;
  std::vector<localroute::Id> visible_overlay_conns;
  std::unordered_map<localroute::Id, std::vector<localroute::Point>>
      trimmed_hi_routes;
  std::vector<BranchParentOverlayTrunk> branch_parent_overlay_trunks;
  std::unordered_map<localroute::Id, std::vector<localroute::Point>>
      branch_tail_overlay_routes;
};

#endif  // LOCALROUTE_CANVAS_WIDGETS_CANVAS_RENDER_HELPERS_H_
