#ifndef LOCALROUTE_QT_DEMO_CANVAS_RENDER_HELPERS_H_
#define LOCALROUTE_QT_DEMO_CANVAS_RENDER_HELPERS_H_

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

#include "canvas_model.h"
#include "interaction_config.h"
#include "localroute/local_orthogonal_router.h"

namespace canvas_render_internal {

inline QColor TokenColor(std::uint32_t rgba) {
  return QColor::fromRgba(static_cast<QRgb>(rgba));
}

inline QColor DomainColor(PhysicalDomain domain, bool domain_colors_enabled,
                          const ThemeConfig& theme) {
  if (!domain_colors_enabled) {
    return TokenColor(theme.block_border);
  }
  switch (domain) {
    case PhysicalDomain::kElectrical:
      return TokenColor(theme.domain_electrical);
    case PhysicalDomain::kMechanical:
      return TokenColor(theme.domain_mechanical);
    case PhysicalDomain::kThermal:
      return TokenColor(theme.domain_thermal);
    case PhysicalDomain::kTwoPhase:
      return TokenColor(theme.domain_two_phase);
    case PhysicalDomain::kNone:
      return TokenColor(theme.block_border);
  }
  return TokenColor(theme.block_border);
}

inline QColor SampleTimeBadgeColor(const std::string& sample_time,
                                   const ThemeConfig& theme) {
  return TokenColor(canvas::core::ResolveSampleTimeColor(
      sample_time, theme.sample_time_palette));
}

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

#endif  // LOCALROUTE_QT_DEMO_CANVAS_RENDER_HELPERS_H_
