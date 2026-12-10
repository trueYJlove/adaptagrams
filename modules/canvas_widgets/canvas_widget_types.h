// Internal value types, hit-test structs, and DragKind enum for CanvasWidget.
// Defines CanvasPageSnapshot, CachedRoute, NavHistoryEntry, and hit results.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_CANVAS_WIDGET_TYPES_H_
#define LOCALROUTE_CANVAS_WIDGETS_CANVAS_WIDGET_TYPES_H_

#include <QPixmap>
#include <QPointF>
#include <QRectF>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "canvas_model.h"
#include "interaction_config.h"
#include "localroute/local_orthogonal_router.h"

struct CanvasPageSnapshot {
  std::unique_ptr<localroute::LocalOrthogonalRouter> router;
  CanvasModel model;
  int mode = 1;  // 0 = kAsync, 1 = kSync
  double zoom = 1.0;
  QPointF pan_offset;
  std::string name;
  localroute::Id parent_subsystem_id = 0;
  localroute::Id next_block_id = 1;
  localroute::Id next_conn_id = 1;
  localroute::Id next_annotation_id = 1;
};

namespace canvas_widget_detail {

inline localroute::Config BuildRouterConfig(
    bool nudging, const InteractionConfig& interaction) {
  localroute::Config cfg;
  cfg.enable_channel_nudging = nudging;
  cfg.pin_stub = std::max(0.0, interaction.preferred_pin_stub_world_px);
  cfg.min_dst_stub =
      std::max(0.0, interaction.minimum_destination_stub_world_px);
  return cfg;
}

inline localroute::Config BuildRouterConfig(bool nudging) {
  return BuildRouterConfig(nudging, InteractionConfig{});
}

struct CachedRoute {
  localroute::Id id = 0;
  localroute::Id src = 0;
  localroute::Id sp = 0;
  localroute::Id dst = 0;
  localroute::Id dp = 0;
  localroute::Rect bounds{0, 0, 0, 0};
  localroute::Status status = localroute::Status::kPending;
};

struct NavHistoryEntry {
  std::vector<localroute::Id> stack;
  localroute::Id page_id = 0;
  double zoom = 1.0;
  QPointF pan_offset;
};

struct VisHSeg {
  double x0 = 0.0;
  double x1 = 0.0;
  double y = 0.0;
  localroute::Id src = 0;
  localroute::Id sp = 0;
  std::uint64_t net_key = 0;
  int bucket = 0;
  std::uint8_t flat_caps = 0;
};

struct VisVSeg {
  double x = 0.0;
  double y0 = 0.0;
  double y1 = 0.0;
  localroute::Id src = 0;
  localroute::Id sp = 0;
  std::uint64_t net_key = 0;
  int bucket = 0;
  std::uint8_t flat_caps = 0;
};

struct GapFadeCap {
  double x0 = 0.0;
  double y0 = 0.0;
  double x1 = 0.0;
  double y1 = 0.0;
  int start_alpha = 255;
  int end_alpha = 0;
};

struct ArrowHead {
  localroute::Id conn_id = 0;
  double x = 0.0;
  double y = 0.0;
  double dx = 0.0;
  double dy = 0.0;
  int bucket = 0;
  bool is_reference = false;
  double stub_len = 0.0;
};

struct PinHit {
  bool valid = false;
  localroute::Id block_id = 0;
  localroute::Id pin_id = 0;
  localroute::Point world_pos{0.0, 0.0};
};

struct BadgeHitRect {
  enum class Kind {
    kLogging,
    kTestPoint,
    kBreakpoint,
    kEditTime,
    kPortValue,
    kSampleTime
  };
  Kind kind = Kind::kLogging;
  localroute::Id object_id = 0;
  QRectF screen_rect;
};

enum class DragKind {
  kNone,
  kPan,
  kMoveBlocks,
  kRubberBand,
  kWiring,
  kMoveSegment,
  kMoveVertex,
  kReattachEndpoint,
  kDragDanglingEndpoint,
  kMinimapPan,
  kHudDrag,
  kResizeBlock,
  kRightPress,
  kMoveArea,
  kMoveAnnotation,
  kMoveLabel,
  kMoveSubsystemPort,
  kZoomBox,
  kCreateAreaBox,
};

struct DanglingTargetHit {
  localroute::Id dangling_id = 0;
  localroute::Point free_end{0.0, 0.0};
  bool is_output_free_end = true;
};

struct SmartGuideLine {
  bool is_vertical = false;
  double coord = 0.0;
  double span0 = 0.0;
  double span1 = 0.0;
  bool is_equal_spacing = false;
};

struct SplitTargetPreview {
  bool active = false;
  localroute::Id conn_id = 0;
  std::size_t seg_index = 0;
  bool horizontal_flow = true;
  int target_turns = 0;
};

struct PreconnectPreview {
  bool active = false;
  localroute::Id moving_pin_id = 0;
  localroute::Id peer_block_id = 0;
  localroute::Id peer_pin_id = 0;
  bool moving_is_source = true;
  localroute::Point p_moving;
  localroute::Point p_peer;
};

struct BranchTargetHit {
  bool valid = false;
  localroute::Id conn_id = 0;
  localroute::Id src_block = 0;
  localroute::Id src_pin = 0;
  localroute::Point point{0.0, 0.0};
};

struct BusbarAttachTarget {
  bool valid = false;
  localroute::Id block_id = 0;
  localroute::Point world_pos{0.0, 0.0};
  double norm_x = 0.5;
  double norm_y = 0.0;
  unsigned dirs = localroute::kUp;
};

struct ContentPreviewEntry {
  QPixmap pixmap;
  double dpr = 1.0;
  std::uint64_t version = 0;
};

}  // namespace canvas_widget_detail

#endif  // LOCALROUTE_CANVAS_WIDGETS_CANVAS_WIDGET_TYPES_H_
