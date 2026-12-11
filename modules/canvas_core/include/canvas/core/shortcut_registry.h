// Declares KeyMod, ShortcutBinding, and ShortcutRegistry for mode-aware key
// dispatch with inline-editing guard.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#ifndef LOCALROUTE_CANVAS_CORE_SHORTCUT_REGISTRY_H_
#define LOCALROUTE_CANVAS_CORE_SHORTCUT_REGISTRY_H_

#include <cstdint>
#include <string>
#include <vector>

namespace canvas::core {

enum KeyMod : std::uint32_t {
  kModNone = 0,
  kModShift = 1u << 0,
  kModControl = 1u << 1,
  kModAlt = 1u << 2,
};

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

}  // namespace canvas::core

#endif  // LOCALROUTE_CANVAS_CORE_SHORTCUT_REGISTRY_H_
