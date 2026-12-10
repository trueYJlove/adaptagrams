// Implements InteractionController tool lifecycle, input, and shortcut routing.
// Layer: L2 canvas_interaction (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/13_canvas_interaction.md

#include "canvas/interaction/interaction_controller.h"

#include <Qt>
#include <utility>

namespace canvas::interaction {

InteractionController::InteractionController(IInteractionHost& host)
    : ctx_{host} {
  shortcuts_.RegisterDefaults();
  ctx_.request_transition = [this](const std::string& tool_name,
                                   const PointerEvent* start_event) {
    return ActivateTool(tool_name, start_event) ? ToolResult::kHandled
                                                : ToolResult::kIgnored;
  };
}

void InteractionController::RegisterTool(
    std::unique_ptr<IInteractionTool> tool) {
  if (!tool) {
    return;
  }
  const std::string key = tool->Name();
  const bool was_active =
      (active_tool_ && std::string(active_tool_->Name()) == key);
  tools_[key] = std::move(tool);
  if (was_active || (!active_tool_ && key == idle_tool_name_)) {
    active_tool_ = tools_[key].get();
    active_tool_->OnEnter(ctx_);
  }
}

void InteractionController::SetIdleToolName(std::string name) {
  idle_tool_name_ = std::move(name);
  if (!active_tool_) {
    const auto it = tools_.find(idle_tool_name_);
    if (it != tools_.end()) {
      active_tool_ = it->second.get();
      active_tool_->OnEnter(ctx_);
    }
  }
}

bool InteractionController::ActivateTool(const std::string& name,
                                         const PointerEvent* start_event) {
  const auto it = tools_.find(name);
  if (it == tools_.end()) {
    return false;
  }
  IInteractionTool* next = it->second.get();
  if (active_tool_ && active_tool_ != next) {
    active_tool_->OnExit(ctx_);
  }
  active_tool_ = next;
  active_tool_->OnEnter(ctx_);
  if (start_event) {
    const ToolResult res = active_tool_->OnMousePress(*start_event, ctx_);
    ApplyToolResult(res);
  }
  return true;
}

void InteractionController::CancelActiveTool() {
  if (active_tool_) {
    active_tool_->OnCancel(ctx_);
    if (std::string(active_tool_->Name()) != idle_tool_name_) {
      ActivateTool(idle_tool_name_);
    }
  }
}

void InteractionController::ApplyToolResult(ToolResult res) {
  if (res == ToolResult::kCancelTool) {
    CancelActiveTool();
  } else if (res == ToolResult::kFinishTool) {
    if (active_tool_ && std::string(active_tool_->Name()) != idle_tool_name_) {
      ActivateTool(idle_tool_name_);
    }
  }
}

ToolResult InteractionController::DispatchMousePress(const PointerEvent& e) {
  if (!active_tool_) {
    return ToolResult::kIgnored;
  }
  const ToolResult res = active_tool_->OnMousePress(e, ctx_);
  ApplyToolResult(res);
  return res;
}

ToolResult InteractionController::DispatchMouseMove(const PointerEvent& e) {
  if (!active_tool_) {
    return ToolResult::kIgnored;
  }
  IInteractionTool* before = active_tool_;
  ToolResult res = active_tool_->OnMouseMove(e, ctx_);
  if (active_tool_ != before && active_tool_) {
    res = active_tool_->OnMouseMove(e, ctx_);
  }
  ApplyToolResult(res);
  return res;
}

ToolResult InteractionController::DispatchMouseRelease(const PointerEvent& e) {
  if (!active_tool_) {
    return ToolResult::kIgnored;
  }
  const ToolResult res = active_tool_->OnMouseRelease(e, ctx_);
  ApplyToolResult(res);
  return res;
}

ToolResult InteractionController::DispatchWheel(const WheelEvent& e) {
  if (!active_tool_) {
    return ToolResult::kIgnored;
  }
  const ToolResult res = active_tool_->OnWheel(e, ctx_);
  ApplyToolResult(res);
  return res;
}

ToolResult InteractionController::DispatchKeyPress(const KeyEvent& e) {
  const std::string action =
      shortcuts_.Resolve(e.key, e.modifiers, ctx_.inline_editing_active);

  if (ctx_.inline_editing_active) {
    if (action == "cancel_or_escape") {
      ctx_.inline_editing_active = false;
      return ToolResult::kHandled;
    }
    return ToolResult::kIgnored;
  }

  if (active_tool_) {
    const ToolResult tool_res = active_tool_->OnKeyPress(e, ctx_);
    if (tool_res != ToolResult::kIgnored) {
      ApplyToolResult(tool_res);
      return tool_res;
    }
  }

  if (action == "toggle_selection_mode") {
    ctx_.mode = (ctx_.mode == CanvasMode::kMovement) ? CanvasMode::kSelection
                                                     : CanvasMode::kMovement;
    return ToolResult::kHandled;
  }
  if (action == "fit_to_view") {
    ctx_.host.FitToView();
    return ToolResult::kHandled;
  }
  if (action == "reset_zoom_100") {
    ctx_.host.Camera().Reset100KeepingCenter();
    return ToolResult::kHandled;
  }
  if (action == "delete_selection" || action == "delete_selection_backspace") {
    ctx_.host.DeleteSelection();
    return ToolResult::kHandled;
  }
  if (action == "undo") {
    return ctx_.host.Undo() ? ToolResult::kHandled : ToolResult::kIgnored;
  }
  if (action == "redo") {
    return ctx_.host.Redo() ? ToolResult::kHandled : ToolResult::kIgnored;
  }
  if (action == "space_nav" && !e.is_auto_repeat) {
    if (ActivateTool("pan_space")) {
      return active_tool_->OnKeyPress(e, ctx_);
    }
  }
  if (action == "cancel_or_escape") {
    CancelActiveTool();
    return ToolResult::kHandled;
  }
  return ToolResult::kIgnored;
}

ToolResult InteractionController::DispatchKeyRelease(const KeyEvent& e) {
  if (ctx_.inline_editing_active) {
    return ToolResult::kIgnored;
  }
  if (!active_tool_) {
    return ToolResult::kIgnored;
  }
  const ToolResult res = active_tool_->OnKeyRelease(e, ctx_);
  ApplyToolResult(res);
  return res;
}

void InteractionController::AdvanceTime(std::int64_t now_ms) {
  if (active_tool_) {
    active_tool_->AdvanceTime(now_ms, ctx_);
  }
}

void InteractionController::PaintActiveOverlay(
    QPainter& painter, const render::RenderSceneSnapshot& scene) const {
  if (active_tool_) {
    active_tool_->PaintOverlay(painter, scene, ctx_);
  }
}

CursorShape InteractionController::ActiveCursor() const {
  return active_tool_ ? active_tool_->ActiveCursor(ctx_) : CursorShape::kArrow;
}

const char* InteractionController::ActiveToolName() const {
  return active_tool_ ? active_tool_->Name() : "";
}

}  // namespace canvas::interaction
