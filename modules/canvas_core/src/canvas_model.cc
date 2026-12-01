#include "canvas/core/canvas_model.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <utility>

#include "canvas/core/theme_config.h"

namespace canvas::core {

CanvasBlockState& CanvasModel::EnsureBlock(localroute::Id id,
                                           std::string default_name) {
  auto [it, inserted] = blocks_.try_emplace(id);
  if (inserted) {
    it->second.name = std::move(default_name);
    it->second.z_order = NextZOrder();
  }
  return it->second;
}

CanvasSignalState& CanvasModel::EnsureSignal(localroute::Id id) {
  auto [it, inserted] = signals_.try_emplace(id);
  if (inserted) {
    it->second.z_order = NextZOrder();
  }
  return it->second;
}

CanvasBlockState* CanvasModel::FindBlock(localroute::Id id) {
  const auto it = blocks_.find(id);
  return it == blocks_.end() ? nullptr : &it->second;
}

const CanvasBlockState* CanvasModel::FindBlock(localroute::Id id) const {
  const auto it = blocks_.find(id);
  return it == blocks_.end() ? nullptr : &it->second;
}

CanvasSignalState* CanvasModel::FindSignal(localroute::Id id) {
  const auto it = signals_.find(id);
  return it == signals_.end() ? nullptr : &it->second;
}

const CanvasSignalState* CanvasModel::FindSignal(localroute::Id id) const {
  const auto it = signals_.find(id);
  return it == signals_.end() ? nullptr : &it->second;
}

void CanvasModel::RemoveBlock(localroute::Id id) { blocks_.erase(id); }

void CanvasModel::RemoveSignal(localroute::Id id) { signals_.erase(id); }

void CanvasModel::AddDanglingSignal(CanvasDanglingSignal signal) {
  if (signal.z_order == 0) {
    signal.z_order = NextZOrder();
  }
  dangling_signals_.push_back(std::move(signal));
}

void CanvasModel::RemoveDanglingSignal(localroute::Id id) {
  dangling_signals_.erase(
      std::remove_if(
          dangling_signals_.begin(), dangling_signals_.end(),
          [id](const CanvasDanglingSignal& signal) { return signal.id == id; }),
      dangling_signals_.end());
}

void CanvasModel::ClearHealingPrompts() {
  for (CanvasDanglingSignal& d : dangling_signals_) {
    d.healing_prompt = false;
  }
  healing_pairs_.clear();
}

void CanvasModel::Clear() {
  blocks_.clear();
  signals_.clear();
  annotations_.clear();
  hierarchy_.clear();
  dangling_signals_.clear();
  healing_pairs_.clear();
  viewmarks_.clear();
  next_z_order_ = 1;
}

std::string CanvasModel::UniqueCopyName(const std::string& base) const {
  auto exists = [&](const std::string& candidate) {
    for (const auto& entry : blocks_) {
      if (entry.second.name == candidate) {
        return true;
      }
    }
    return false;
  };
  if (!exists(base)) {
    return base;
  }
  std::string stem = base;
  while (!stem.empty() &&
         std::isdigit(static_cast<unsigned char>(stem.back()))) {
    stem.pop_back();
  }
  if (stem.empty()) {
    stem = base;
  }
  for (std::uint64_t suffix = 1;; ++suffix) {
    const std::string candidate = stem + std::to_string(suffix);
    if (!exists(candidate)) {
      return candidate;
    }
  }
}

bool CanvasModel::BlockShouldShowName(localroute::Id id, bool hovered,
                                      bool selected) const {
  const CanvasBlockState* visual = FindBlock(id);
  if (!visual || visual->name.empty()) {
    return false;
  }
  if (hovered) {
    return true;
  }
  if (visual->force_hide_name) {
    return false;
  }
  if (visual->force_show_name || visual->manually_renamed ||
      !visual->generated_name || IsSemanticShowNameShape(visual->shape)) {
    return true;
  }
  return selected;
}

bool ShouldRenderContentPreview(const CanvasBlockState& block, double block_w,
                                double block_h, double zoom, int nesting_depth,
                                bool modern_theme_enabled,
                                const ThemeConfig& theme) {
  // 7 canonical suppression rules:
  // 1) Classic theme or per-block preview opt-out
  if (!modern_theme_enabled || !block.content_preview_enabled) {
    return false;
  }
  // 2) Only hierarchy container blocks render internal preview
  if (block.shape != BlockShape::kSubsystem &&
      block.shape != BlockShape::kModelReference) {
    return false;
  }
  // 3) Masked / custom-icon blocks hide underlying contents
  if (block.opaque_mask || block.has_custom_mask_image) {
    return false;
  }
  // 4) Access-restricted or unloaded referenced models hide contents
  if (block.no_read_or_write || block.protected_or_unloaded_model) {
    return false;
  }
  // 5) Hierarchy nesting depth cap
  if (nesting_depth > theme.content_preview_max_depth) {
    return false;
  }
  // 6) Minimum world-space block dimensions
  if (block_w < theme.content_preview_min_block_width_px ||
      block_h < theme.content_preview_min_block_height_px) {
    return false;
  }
  // 7) Minimum screen-space pixel dimensions at current zoom
  if (block_w * zoom < theme.content_preview_min_screen_px ||
      block_h * zoom < theme.content_preview_min_screen_px) {
    return false;
  }
  return true;
}

std::string ExpandTeXSymbols(const std::string& input) {
  struct Mapping {
    const char* tex;
    const char* utf8;
  };
  static constexpr std::array<Mapping, 23> kTeXMap{{
      {"\\rightarrow", "\xE2\x86\x92"},
      {"\\epsilon", "\xCE\xB5"},
      {"\\lambda", "\xCE\xBB"},
      {"\\sigma", "\xCF\x83"},
      {"\\alpha", "\xCE\xB1"},
      {"\\theta", "\xCE\xB8"},
      {"\\omega", "\xCF\x89"},
      {"\\Delta", "\xCE\x94"},
      {"\\Omega", "\xCE\xA9"},
      {"\\Sigma", "\xCE\xA3"},
      {"\\times", "\xC3\x97"},
      {"\\infty", "\xE2\x88\x9E"},
      {"\\beta", "\xCE\xB2"},
      {"\\gamma", "\xCE\xB3"},
      {"\\delta", "\xCE\xB4"},
      {"\\tau", "\xCF\x84"},
      {"\\phi", "\xCF\x86"},
      {"\\mu", "\xCE\xBC"},
      {"\\pi", "\xCF\x80"},
      {"\\pm", "\xC2\xB1"},
      {"\\leq", "\xE2\x89\xA4"},
      {"\\geq", "\xE2\x89\xA5"},
      {"\\neq", "\xE2\x89\xA0"},
  }};
  std::string out = input;
  for (const Mapping& m : kTeXMap) {
    const std::string key(m.tex);
    const std::string rep(m.utf8);
    std::size_t pos = 0;
    while ((pos = out.find(key, pos)) != std::string::npos) {
      const std::size_t after = pos + key.size();
      if (after < out.size() &&
          std::isalpha(static_cast<unsigned char>(out[after]))) {
        pos = after;
        continue;
      }
      out.replace(pos, key.size(), rep);
      pos += rep.size();
    }
  }
  return out;
}

std::string PortValueStateDisplayText(PortValueState state,
                                      const std::string& value_text) {
  switch (state) {
    case PortValueState::kNone:
      return value_text;
    case PortValueState::kNoData:
      return value_text.empty() ? std::string("no data yet") : value_text;
    case PortValueState::kGround:
      return "ground";
    case PortValueState::kAction:
      return "action";
    case PortValueState::kFunctionCall:
      return "fcn-call";
    case PortValueState::kNotADataSignal:
      return "not a data signal";
    case PortValueState::kMatrix:
      return value_text.empty() ? std::string("[m\xC3\x97n]") : value_text;
    case PortValueState::kEllipsis:
      return "...";
    case PortValueState::kClickToAddSignals:
      return "click to add signals";
    case PortValueState::kEmpty:
      return "";
    case PortValueState::kInaccessible:
      return "inaccessible";
    case PortValueState::kNotUsed:
      return "not used";
    case PortValueState::kRemoved:
      return "removed";
    case PortValueState::kOptimized:
      return "optimized";
    case PortValueState::kUnavailable:
      return "unavailable";
  }
  return value_text;
}

bool PortValueStateIsMuted(PortValueState state) {
  return state == PortValueState::kNoData ||
         state == PortValueState::kNotADataSignal ||
         state == PortValueState::kInaccessible ||
         state == PortValueState::kNotUsed || state == PortValueState::kRemoved ||
         state == PortValueState::kOptimized ||
         state == PortValueState::kUnavailable;
}

}  // namespace canvas::core
