// Declares InteractionController managing active tool states and shortcuts.
// Layer: L2 canvas_interaction (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/13_canvas_interaction.md

#ifndef LOCALROUTE_CANVAS_INTERACTION_INTERACTION_CONTROLLER_H_
#define LOCALROUTE_CANVAS_INTERACTION_INTERACTION_CONTROLLER_H_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>

#include "canvas/interaction/input_events.h"
#include "canvas/interaction/interaction_tool.h"
#include "canvas/interaction/shortcut_registry.h"
#include "canvas/render/render_pass.h"

namespace canvas::interaction {

/// Coordinates active IInteractionTool transitions, shortcut resolution, and
/// input dispatching for a single canvas host.
// Architecture note: Desktop CanvasWidget currently reuses ShortcutRegistry
// directly while keeping pointer drags in CanvasWidget::DragKind. In contrast,
// InteractionController and the 12 IInteractionTool implementations define the
// headless interaction contract verified by test_canvas_interaction.
// See docs/guide/03_end_to_end_drag_journey.md
// See docs/guide/13_canvas_interaction.md
class InteractionController {
 public:
  explicit InteractionController(IInteractionHost& host);

  void RegisterTool(std::unique_ptr<IInteractionTool> tool);
  void SetIdleToolName(std::string name);
  bool ActivateTool(const std::string& name,
                    const PointerEvent* start_event = nullptr);
  void CancelActiveTool();

  ToolResult DispatchMousePress(const PointerEvent& e);
  ToolResult DispatchMouseMove(const PointerEvent& e);
  ToolResult DispatchMouseRelease(const PointerEvent& e);
  ToolResult DispatchWheel(const WheelEvent& e);
  ToolResult DispatchKeyPress(const KeyEvent& e);
  ToolResult DispatchKeyRelease(const KeyEvent& e);
  void AdvanceTime(std::int64_t now_ms);

  void PaintActiveOverlay(QPainter& painter,
                          const render::RenderSceneSnapshot& scene) const;
  CursorShape ActiveCursor() const;

  void SetMode(CanvasMode mode) { ctx_.mode = mode; }
  CanvasMode mode() const { return ctx_.mode; }
  void SetInlineEditingActive(bool active) {
    ctx_.inline_editing_active = active;
  }
  bool inline_editing_active() const { return ctx_.inline_editing_active; }

  const char* ActiveToolName() const;
  std::size_t ToolCount() const { return tools_.size(); }
  ShortcutRegistry& shortcuts() { return shortcuts_; }
  const ShortcutRegistry& shortcuts() const { return shortcuts_; }
  InteractionContext& context() { return ctx_; }
  const InteractionContext& context() const { return ctx_; }

 private:
  void ApplyToolResult(ToolResult res);

  std::unordered_map<std::string, std::unique_ptr<IInteractionTool>> tools_;
  std::string idle_tool_name_ = "idle_select";
  IInteractionTool* active_tool_ = nullptr;
  ShortcutRegistry shortcuts_;
  InteractionContext ctx_;
};

}  // namespace canvas::interaction

#endif  // LOCALROUTE_CANVAS_INTERACTION_INTERACTION_CONTROLLER_H_
