// Implements default keyboard shortcut bindings and inline-edit filtering.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#include "canvas/core/shortcut_registry.h"

#include <Qt>

#include <utility>

namespace canvas::core {

void ShortcutRegistry::RegisterDefaults() {
  bindings_.clear();
  Register({"toggle_selection_mode", Qt::Key_M, kModNone, true});
  Register({"space_nav", Qt::Key_Space, kModNone, true});
  Register({"fit_to_view", Qt::Key_F, kModNone, true});
  Register({"reset_zoom_100", Qt::Key_R, kModNone, true});
  Register({"delete_selection", Qt::Key_Delete, kModNone, true});
  Register({"delete_selection_backspace", Qt::Key_Backspace, kModNone, true});
  Register({"undo", Qt::Key_Z, kModControl, true});
  Register({"redo", Qt::Key_Y, kModControl, true});
  Register({"create_subsystem", Qt::Key_G, kModControl, true});
  Register({"update_diagram", Qt::Key_D, kModControl, true});
  Register({"quick_insert", Qt::Key_Period, kModControl, true});
  Register({"shortcuts_help", Qt::Key_F1, kModNone, true});
  Register({"toggle_hints", Qt::Key_Question, kModNone, true});
  Register({"nav_back", Qt::Key_BracketLeft, kModControl, true});
  Register({"nav_forward", Qt::Key_BracketRight, kModControl, true});
  Register({"look_under_mask", Qt::Key_U, kModControl, true});
  Register({"selection_toggle_focus", Qt::Key_Space, kModControl, true});
  Register({"selection_home", Qt::Key_Home, kModControl, true});
  Register({"cancel_or_escape", Qt::Key_Escape, kModNone, false});
}

void ShortcutRegistry::Register(ShortcutBinding binding) {
  for (ShortcutBinding& b : bindings_) {
    if (b.action_id == binding.action_id) {
      b = std::move(binding);
      return;
    }
  }
  bindings_.push_back(std::move(binding));
}

std::string ShortcutRegistry::Resolve(int key, std::uint32_t modifiers,
                                      bool inline_editing_active) const {
  for (const ShortcutBinding& b : bindings_) {
    if (b.key == key && b.modifiers == modifiers) {
      if (inline_editing_active && b.block_during_inline_edit) {
        return std::string();
      }
      return b.action_id;
    }
  }
  return std::string();
}

}  // namespace canvas::core
