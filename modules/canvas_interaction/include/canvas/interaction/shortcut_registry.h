// Declares ShortcutBinding and ShortcutRegistry for mode-aware key dispatch.
// Layer: L2 canvas_interaction (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/13_canvas_interaction.md

#ifndef LOCALROUTE_CANVAS_INTERACTION_SHORTCUT_REGISTRY_H_
#define LOCALROUTE_CANVAS_INTERACTION_SHORTCUT_REGISTRY_H_

#include <cstdint>
#include <string>
#include <vector>

namespace canvas::interaction {

struct ShortcutBinding {
  std::string action_id;
  int key = 0;
  std::uint32_t modifiers = 0;
  bool block_during_inline_edit = true;
};

/// Resolves keyboard shortcuts while honoring the Inline Editing Guard.
class ShortcutRegistry {
 public:
  void RegisterDefaults();
  void Register(ShortcutBinding binding);
  std::string Resolve(int key, std::uint32_t modifiers,
                      bool inline_editing_active) const;
  const std::vector<ShortcutBinding>& bindings() const { return bindings_; }

 private:
  std::vector<ShortcutBinding> bindings_;
};

}  // namespace canvas::interaction

#endif  // LOCALROUTE_CANVAS_INTERACTION_SHORTCUT_REGISTRY_H_
