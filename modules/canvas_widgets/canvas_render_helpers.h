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

#include "canvas/core/canvas_model.h"
#include "canvas/core/interaction_config.h"
#include "canvas/core/theme_config.h"
#include "canvas/render/render_passes.h"
#include "localroute/local_orthogonal_router.h"

namespace canvas_render_internal {

inline QColor TokenColor(std::uint32_t rgba) {
  return QColor::fromRgba(static_cast<QRgb>(rgba));
}

inline QColor DomainColor(canvas::core::PhysicalDomain domain,
                          bool domain_colors_enabled,
                          const canvas::core::ThemeConfig& theme) {
  return canvas::render::ResolveDomainColor(domain, domain_colors_enabled,
                                            theme);
}

inline QColor SampleTimeBadgeColor(const std::string& sample_time,
                                   const canvas::core::ThemeConfig& theme) {
  return TokenColor(canvas::core::ResolveSampleTimeColor(
      sample_time, theme.sample_time_palette));
}

// Opaque, pixel-aligned orthogonal bodies with round caps at integer scale.
void DrawRoundHaloBatch(QPainter& painter, const QColor& halo, int width,
                        const QVector<QRect>& halos,
                        const QVector<QPoint>& caps);

void DrawWireArrow(QPainter& painter, const QPointF& tip_world,
                   const QPointF& tip_screen, double dx, double dy,
                   double eff_len, double eff_half_w, double tip_inset_world,
                   double tip_inset_px, double zoom, bool is_halo,
                   const QColor& color, bool is_ref);

inline bool FindLastNonZeroSegment(const std::vector<localroute::Point>& pts,
                                   std::size_t* last_j, double* last_len,
                                   double* ux, double* uy) {
  for (std::size_t k = pts.size() - 1; k > 0; --k) {
    const double dx = pts.back().x - pts[k - 1].x;
    const double dy = pts.back().y - pts[k - 1].y;
    const double len = std::hypot(dx, dy);
    if (len > 1e-6) {
      *last_j = k;
      *last_len = len;
      *ux = dx / len;
      *uy = dy / len;
      return true;
    }
  }
  return false;
}

void DrawBlockShape(QPainter* painter, canvas::core::BlockShape shape,
                    const QRectF& rect,
                    const canvas::core::CanvasBlockState* visual,
                    const canvas::core::ThemeConfig& theme,
                    bool halo_stroke_only = false, bool shadow_only = false,
                    double zoom = 1.0);

void DrawOrientedBlockShape(QPainter* painter, canvas::core::BlockShape shape,
                            const QRectF& rect,
                            const canvas::core::CanvasBlockState* visual,
                            bool crisp_1px,
                            const canvas::core::ThemeConfig& theme,
                            bool halo_stroke_only = false,
                            bool shadow_only = false, double zoom = 1.0);

QPixmap BuildContentPreviewPixmap(const canvas::core::CanvasBlockState& state,
                                  double dpr,
                                  const canvas::core::ThemeConfig& theme);

localroute::Point RoutePointAtFraction(
    const std::vector<localroute::Point>& points, double frac);

canvas::core::CanvasSignalState ResolveRenderSignal(
    const canvas::core::CanvasModel& model, localroute::Id cid,
    bool compilation_preview);

QColor SourceBlockFgColor(
    const canvas::core::CanvasModel& model,
    const std::unordered_map<localroute::Id, localroute::Conn>& all_conns,
    localroute::Id cid);

bool IsCompiledCustomWire(
    const canvas::core::CanvasModel& model,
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
