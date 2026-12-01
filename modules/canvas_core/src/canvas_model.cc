#include "canvas/core/canvas_model.h"

#include <algorithm>
#include <cctype>
#include <utility>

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

}  // namespace canvas::core
