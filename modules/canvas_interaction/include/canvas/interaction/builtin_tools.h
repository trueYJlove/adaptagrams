// Declares RegisterBuiltinTools wiring the 12 headless IInteractionTool states.
// Layer: L2 canvas_interaction (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/13_canvas_interaction.md

#ifndef LOCALROUTE_CANVAS_INTERACTION_BUILTIN_TOOLS_H_
#define LOCALROUTE_CANVAS_INTERACTION_BUILTIN_TOOLS_H_

#include "canvas/interaction/interaction_controller.h"

namespace canvas::interaction {

/// Registers all 12 built-in interaction tools onto controller and sets
/// "idle_select" as the default idle tool.
void RegisterDefaultInteractionTools(InteractionController& controller);

}  // namespace canvas::interaction

#endif  // LOCALROUTE_CANVAS_INTERACTION_BUILTIN_TOOLS_H_
