// Declares IInteractionTool, IInteractionHost, and InteractionContext
// contracts.
// Layer: L2 canvas_interaction (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/13_canvas_interaction.md

#ifndef LOCALROUTE_CANVAS_INTERACTION_INTERACTION_TOOL_H_
#define LOCALROUTE_CANVAS_INTERACTION_INTERACTION_TOOL_H_

#include <QPainter>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "canvas/core/canvas_document.h"
#include "canvas/core/interaction_config.h"
#include "canvas/core/snap_engine.h"
#include "canvas/core/theme_config.h"
#include "canvas/interaction/input_events.h"
#include "canvas/render/render_pass.h"
#include "canvas/render/viewport_camera.h"
#include "localroute/local_route_solver.h"

namespace canvas::interaction {

enum class ToolResult {
  kIgnored,
  kHandled,
  kFinishTool,
  kCancelTool,
};

enum class CanvasMode {
  kMovement = 0,
  kSelection = 1,
};

enum class ResizeCorner {
  kNone = 0,
  kTopLeft,
  kTopRight,
  kBottomLeft,
  kBottomRight,
};

struct PinHitResult {
  bool valid = false;
  localroute::Id block_id = 0;
  localroute::Id pin_id = 0;
  localroute::Point world_pos{0.0, 0.0};
  unsigned dirs = 0;
};

/// Abstract canvas host interface decoupling L2 interaction tools from QWidget.
class IInteractionHost {
 public:
  virtual ~IInteractionHost() = default;

  virtual core::CanvasDocument& Document() = 0;
  virtual const core::CanvasDocument& Document() const = 0;
  virtual render::ViewportCamera& Camera() = 0;
  virtual const render::ViewportCamera& Camera() const = 0;
  virtual const core::InteractionConfig& InteractionCfg() const = 0;
  virtual const core::ThemeConfig& ThemeCfg() const = 0;

  virtual const std::unordered_map<localroute::Id, localroute::Block>& Blocks()
      const = 0;
  virtual const std::unordered_map<localroute::Id, localroute::Conn>& Conns()
      const = 0;
  virtual const std::unordered_map<localroute::Id, localroute::Route>& Routes()
      const = 0;

  virtual localroute::Id HitTestBlock(const QPointF& world) const = 0;
  virtual PinHitResult HitTestPin(const QPointF& world) const = 0;
  virtual ResizeCorner HitTestResizeCorner(
      const QPointF& world, localroute::Id* out_block_id) const = 0;
  virtual localroute::Id HitTestWireSegment(const QPointF& world,
                                            std::size_t* out_seg_index,
                                            bool* out_is_vertical) const = 0;
  virtual localroute::Id HitTestArea(const QPointF& world) const = 0;

  virtual std::vector<localroute::Block> SnapCandidates(
      const std::unordered_set<localroute::Id>& excluded) const = 0;
  virtual core::SnapEngine& Snap() = 0;
  virtual core::SnapState& GetSnapState() = 0;

  virtual void PreviewMoveBlocks(
      const std::unordered_map<localroute::Id, localroute::Rect>&
          preview_rects) = 0;
  virtual void CommitMoveBlocks(
      const std::unordered_map<localroute::Id, localroute::Rect>& before_rects,
      const std::unordered_map<localroute::Id, localroute::Rect>&
          after_rects) = 0;
  virtual void PreviewResizeBlock(localroute::Id id,
                                  const localroute::Rect& rect) = 0;
  virtual void CommitResizeBlock(localroute::Id id,
                                 const localroute::Rect& before_rect,
                                 const localroute::Rect& after_rect) = 0;

  virtual bool CanConnectPins(const PinHitResult& a,
                              const PinHitResult& b) const = 0;
  virtual localroute::Id CommitAddWire(const PinHitResult& a,
                                       const PinHitResult& b) = 0;
  virtual void PreviewWireSegmentOffset(localroute::Id conn_id,
                                        std::size_t seg_index,
                                        double delta_axis) = 0;
  virtual void CommitWireRoute(localroute::Id conn_id,
                               const localroute::Route& before_route,
                               const localroute::Route& after_route) = 0;

  virtual void CommitMoveArea(localroute::Id area_id,
                              const localroute::Rect& before_rect,
                              const localroute::Rect& after_rect,
                              bool move_contained_blocks) = 0;
  virtual localroute::Id CommitAddAnnotation(core::CanvasAnnotationKind kind,
                                             const localroute::Rect& rect,
                                             const std::string& text) = 0;
  virtual void CommitBlockStyleCopy(localroute::Id target_id,
                                    std::uint32_t fill_color,
                                    std::uint32_t foreground_color) = 0;
  virtual void CommitRepositionPin(localroute::Id block_id,
                                   localroute::Id pin_id, double rel_x,
                                   double rel_y, unsigned dirs) = 0;

  virtual void FitToView() = 0;
  virtual void DeleteSelection() = 0;
  virtual bool Undo() = 0;
  virtual bool Redo() = 0;
};

struct InteractionContext {
  IInteractionHost& host;
  CanvasMode mode = CanvasMode::kMovement;
  bool inline_editing_active = false;
  bool minimap_visible = false;
  bool empty_marquee_triggered = false;

  localroute::Id pending_resize_block_id = 0;
  ResizeCorner pending_resize_corner = ResizeCorner::kNone;
  localroute::Id pending_area_id = 0;
  PinHitResult pending_wire_pin{};
  localroute::Id pending_wire_edit_conn_id = 0;
  std::size_t pending_wire_edit_seg_index = 0;
  bool pending_wire_edit_vertical = false;
  std::uint32_t copied_fill_color = 0;
  std::uint32_t copied_foreground_color = 0;
  bool has_copied_style = false;

  std::function<ToolResult(const std::string& tool_name,
                           const PointerEvent* start_event)>
      request_transition{};
};

/// Base interface for pluggable interaction state-machine tools.
class IInteractionTool {
 public:
  virtual ~IInteractionTool() = default;
  virtual const char* Name() const = 0;
  virtual void OnEnter(InteractionContext& /*ctx*/) {}
  virtual void OnExit(InteractionContext& /*ctx*/) {}
  virtual ToolResult OnMousePress(const PointerEvent& /*e*/,
                                  InteractionContext& /*ctx*/) {
    return ToolResult::kIgnored;
  }
  virtual ToolResult OnMouseMove(const PointerEvent& /*e*/,
                                 InteractionContext& /*ctx*/) {
    return ToolResult::kIgnored;
  }
  virtual ToolResult OnMouseRelease(const PointerEvent& /*e*/,
                                    InteractionContext& /*ctx*/) {
    return ToolResult::kIgnored;
  }
  virtual ToolResult OnWheel(const WheelEvent& /*e*/,
                             InteractionContext& /*ctx*/) {
    return ToolResult::kIgnored;
  }
  virtual ToolResult OnKeyPress(const KeyEvent& /*e*/,
                                InteractionContext& /*ctx*/) {
    return ToolResult::kIgnored;
  }
  virtual ToolResult OnKeyRelease(const KeyEvent& /*e*/,
                                  InteractionContext& /*ctx*/) {
    return ToolResult::kIgnored;
  }
  virtual void OnCancel(InteractionContext& /*ctx*/) {}
  virtual void AdvanceTime(std::int64_t /*now_ms*/,
                           InteractionContext& /*ctx*/) {}
  virtual void PaintOverlay(QPainter& /*painter*/,
                            const render::RenderSceneSnapshot& /*scene*/,
                            const InteractionContext& /*ctx*/) const {}
  virtual CursorShape ActiveCursor(const InteractionContext& /*ctx*/) const {
    return CursorShape::kArrow;
  }
};

}  // namespace canvas::interaction

#endif  // LOCALROUTE_CANVAS_INTERACTION_INTERACTION_TOOL_H_
