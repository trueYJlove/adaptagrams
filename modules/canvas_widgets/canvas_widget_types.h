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
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "canvas/core/canvas_model.h"
#include "canvas/core/interaction_config.h"
#include "localroute/local_orthogonal_router.h"

struct CanvasPageSnapshot {
  std::unique_ptr<localroute::LocalOrthogonalRouter> router;
  canvas::core::CanvasModel model;
  int mode = 1;  // 0 = kAsync, 1 = kSync
  double zoom = 1.0;
  QPointF pan_offset;
  std::string name;
  localroute::Id parent_subsystem_id = 0;
  localroute::Id next_block_id = 1;
  localroute::Id next_conn_id = 1;
  localroute::Id next_annotation_id = 1;

  void UpdatePreview(canvas::core::CanvasBlockState* owner) const;
};

namespace canvas_widget_detail {

enum class ReferenceSelectionKind { kNone, kBlock, kConn };

struct MarqueeEntry {
  enum class Kind { kBlock, kConn } kind = Kind::kBlock;
  localroute::Id id = 0;
  bool operator==(const MarqueeEntry& other) const {
    return kind == other.kind && id == other.id;
  }
};

struct MarqueeSession {
  bool additive = false;
  std::vector<MarqueeEntry> enter_order;
  std::unordered_set<localroute::Id> base_blocks;
  std::unordered_set<localroute::Id> base_conns;
  std::unordered_set<localroute::Id> base_dangling;
  std::unordered_set<localroute::Id> base_annotations;
  std::unordered_set<localroute::Id> base_areas;
  localroute::Id base_area_id = 0;
  ReferenceSelectionKind base_ref_kind = ReferenceSelectionKind::kNone;
  localroute::Id base_ref_block_id = 0;
  localroute::Id base_ref_conn_id = 0;
  bool base_has_last_sig_click = false;
  QPointF base_last_sig_click_world;
  localroute::Id base_last_sig_click_conn_id = 0;
};

struct AreaDragSession {
  localroute::Id area_id = 0;
  localroute::Rect initial_rect{};
  std::vector<localroute::Id> block_ids;
  std::unordered_map<localroute::Id, localroute::Rect> block_initial;
  std::vector<std::pair<localroute::Id, localroute::Rect>> ann_initial;
  std::vector<std::pair<localroute::Id, localroute::Route>> before_routes;
  bool move_contents = true;
  bool duplicate = false;
  bool dup_spawned = false;
};

struct AnnotationMoveSession {
  localroute::Id id = 0;
  localroute::Rect initial_rect{};
};

inline localroute::Config BuildRouterConfig(
    bool nudging, const canvas::core::InteractionConfig& interaction) {
  localroute::Config cfg;
  cfg.enable_channel_nudging = nudging;
  cfg.pin_stub = std::max(0.0, interaction.preferred_pin_stub_world_px);
  cfg.min_dst_stub =
      std::max(0.0, interaction.minimum_destination_stub_world_px);
  return cfg;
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
  std::uint64_t net_key = 0;
  int bucket = 0;
  std::uint8_t flat_caps = 0;
};

struct VisVSeg {
  double x = 0.0;
  double y0 = 0.0;
  double y1 = 0.0;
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

// Active only for kLinkAnnotation: never borrows move/resize snapshots.
struct AnnotationLinkSession {
  localroute::Id source = 0;
  QPointF start;
  QPointF pointer;
};

// The kMoveVertex gesture owns a single route and its visual flag.
struct VertexDragSession {
  localroute::Id connection = 0;
  std::size_t vertex = 0;
  localroute::Route before;
  bool was_manual_diagonal = false;
  bool previewed = false;
};

// Active only for kReattachEndpoint. The original wire remains connected
// throughout the preview, even when its source is being moved.
struct ReattachEndpointSession {
  localroute::Conn original;
  bool move_source = false;
  PinHit anchor;
  QPointF press_screen;
};

// kMoveSegment owns only routes actually returned by MoveRouteSegment.
// Index may change when the router splits the first/last segment.
struct SegmentDragSession {
  struct Candidate {
    localroute::Route before;
    bool touched = false;
  };
  localroute::Id connection = 0;
  std::size_t press_index = 0;
  bool vertical = false;
  QPointF press_world;
  std::optional<QPointF> last_pointer;
  std::optional<std::size_t> preview_index;
  std::unordered_map<localroute::Id, Candidate> candidates;
};

struct SubsystemPortMoveSession {
  localroute::Id block = 0;
  localroute::Id pin = 0;
  QPointF press_screen;
  std::vector<localroute::Pin> before_pins;
  std::vector<std::pair<localroute::Id, localroute::Route>> before_routes;
  bool previewed = false;
};

struct ResizeBlockSession {
  localroute::Id block_id = 0;
  int corner = 0;
  localroute::Rect initial_rect{};
  std::vector<localroute::Pin> initial_pins;
  std::vector<std::pair<localroute::Id, localroute::Route>> before_routes;
};

struct HudDragSession {
  QPointF grab_offset;
  QPointF start_pos;
  bool had_custom_pos = false;
};

struct BadgeHitRect {
  enum class Kind { kLogging, kTestPoint, kBreakpoint, kEditTime, kPortValue };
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
  kLinkAnnotation,
  kMoveLabel,
  kMoveSubsystemPort,
  kZoomBox,
  kCreateAreaBox,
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
  int logical_w = 0;
  int logical_h = 0;
};

}  // namespace canvas_widget_detail

#endif  // LOCALROUTE_CANVAS_WIDGETS_CANVAS_WIDGET_TYPES_H_
