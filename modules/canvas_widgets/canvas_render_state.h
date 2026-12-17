// Grouped render scratch buffers, minimap cache, and backdrop cache state for
// CanvasWidget. Keeps transient painting storage separate from document/session
// and interaction state. See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_CANVAS_RENDER_STATE_H_
#define LOCALROUTE_CANVAS_WIDGETS_CANVAS_RENDER_STATE_H_

#include <QElapsedTimer>
#include <QImage>
#include <QLineF>
#include <QPixmap>
#include <QPointF>
#include <QSize>
#include <QVector>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <unordered_set>
#include <vector>

#include "canvas_widget_types.h"
#include "localroute/local_orthogonal_router.h"

namespace canvas_widget_detail {

// Reusable per-frame signal bucketing, tunnel gap-fade, arrow, and badge hit
// storage used by CanvasWidget's Layer 2 / Layer 3 / Layer 5 paint passes.
struct SignalScratchBuffers {
  enum Bucket {
    kValid = 0,
    kDisplay = 1,
    kHiValid = 2,
    kHiDisplay = 3,
    kWarn = 4,
    kHiWarn = 5,
    kRefHiValid = 6,
    kRefHiDisplay = 7,
    kRefHiWarn = 8,
  };
  static constexpr std::size_t kBucketCount = 9;

  std::array<QVector<QLineF>, kBucketCount> bucket_lines;
  QVector<QLineF> pending_segs;
  QVector<QLineF> hi_pending_segs;
  QVector<QLineF> ref_hi_pending_segs;
  std::array<std::vector<std::uint8_t>, kBucketCount> seg_flat_caps;
  std::vector<VisHSeg> vis_h;
  std::vector<VisVSeg> vis_v;
  std::array<std::vector<GapFadeCap>, kBucketCount> gap_fades;
  std::vector<double> cross_ys;
  std::array<std::array<std::vector<QLineF>, 3>, 4> gap_tiers;
  std::vector<ArrowHead> arrows;
  std::vector<BadgeHitRect> badge_hit_rects;
  std::size_t last_total_gap_fades = 0;
  std::size_t last_hop_count = 0;

  QVector<QLineF>& Lines(int bucket) {
    const int clamped =
        std::clamp(bucket, 0, static_cast<int>(kBucketCount) - 1);
    return bucket_lines[static_cast<std::size_t>(clamped)];
  }

  void ClearFrameSegments() {
    for (auto& segs : bucket_lines) segs.clear();
    pending_segs.clear();
    hi_pending_segs.clear();
    ref_hi_pending_segs.clear();
    for (auto& fcs : seg_flat_caps) fcs.clear();
  }
};

// Offscreen rasterized bird's-eye minimap cache state.
struct MinimapCacheState {
  QImage image;
  bool dirty = true;
  QSize logical_size;
  double dpr = 1.0;
  localroute::Rect bounds{};
  std::size_t rebuild_count = 0;
};

// Generalized Layer 0-3 static backdrop cache shared by box/marquee overlays
// and active block/segment drags (isolating static scenery from dynamic
// subsets).
struct SceneBackdropCache {
  enum class Mode { kNone, kStaticOverlay, kActiveMove };
  enum class Pass { kAll, kStaticOnly, kDynamicOnly };

  QPixmap pixmap;
  Mode mode = Mode::kNone;
  Pass pass = Pass::kAll;
  double zoom = 0.0;
  QPointF pan;
  QSize logical_size;
  double dpr = 0.0;
  bool valid = false;
  std::size_t cached_visible_blocks = 0;
  std::size_t cached_visible_conns = 0;
  std::unordered_set<localroute::Id> dynamic_blocks;
  std::unordered_set<localroute::Id> dynamic_conns;

  void Invalidate() {
    valid = false;
    mode = Mode::kNone;
    pass = Pass::kAll;
  }

  void Release() {
    Invalidate();
    pixmap = QPixmap();
    dynamic_blocks.clear();
    dynamic_conns.clear();
  }

  bool MatchesViewport(Mode target_mode, QSize size, double target_dpr,
                       double target_zoom, const QPointF& target_pan) const {
    return valid && mode == target_mode && logical_size == size &&
           std::abs(dpr - target_dpr) <= 1e-4 &&
           std::abs(zoom - target_zoom) <= 1e-9 &&
           (pan - target_pan).manhattanLength() <= 1e-6;
  }

  bool IsStaticPass() const { return pass == Pass::kStaticOnly; }
  bool IsDynamicPass() const { return pass == Pass::kDynamicOnly; }
  bool IsActiveMoveStaticPass() const {
    return mode == Mode::kActiveMove && pass == Pass::kStaticOnly;
  }
  bool IsActiveMoveDynamicPass() const {
    return mode == Mode::kActiveMove && pass == Pass::kDynamicOnly;
  }

  void InvalidateUnlessOnlyDynamicConns(
      const std::vector<localroute::Id>& ids) {
    if (!valid || ids.empty()) return;
    if (mode != Mode::kActiveMove) {
      Invalidate();
      return;
    }
    for (localroute::Id id : ids) {
      if (dynamic_conns.count(id) == 0) {
        Invalidate();
        return;
      }
    }
  }
};

struct CameraAnimState {
  QElapsedTimer clock;
  bool active = false;
  double start_zoom = 1.0;
  double target_zoom = 1.0;
  QPointF start_pan;
  QPointF target_pan;
};

struct CanvasMetricsState {
  bool port_value_refresh_pending = false;
  int port_value_refresh_count = 0;
  QElapsedTimer fps_clock;
  std::deque<qint64> frame_timestamps_ms;
  std::deque<double> route_samples_ms;
  double route_time_ms = 0.0;
  double paint_time_ms = 0.0;
  double current_fps = 0.0;
  std::size_t visible_block_count = 0;
  std::size_t visible_conn_count = 0;
};

struct CanvasRenderState {
  SignalScratchBuffers signal_scratch;
  MinimapCacheState minimap;
  SceneBackdropCache backdrop;
  CameraAnimState camera_anim;
  CanvasMetricsState metrics;
};

}  // namespace canvas_widget_detail

#endif  // LOCALROUTE_CANVAS_WIDGETS_CANVAS_RENDER_STATE_H_
