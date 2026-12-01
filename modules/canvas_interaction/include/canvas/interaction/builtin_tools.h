#ifndef LOCALROUTE_CANVAS_INTERACTION_BUILTIN_TOOLS_H_
#define LOCALROUTE_CANVAS_INTERACTION_BUILTIN_TOOLS_H_

#include "canvas/interaction/interaction_controller.h"

namespace canvas::interaction {

/// Registers all 12 built-in interaction tools onto controller and sets
/// "idle_select" as the default idle tool.
void RegisterDefaultInteractionTools(InteractionController& controller);

}  // namespace canvas::interaction

#endif  // LOCALROUTE_CANVAS_INTERACTION_BUILTIN_TOOLS_H_
