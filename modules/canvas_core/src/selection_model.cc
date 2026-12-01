#include "canvas/core/selection_model.h"

#include <algorithm>
#include <utility>

namespace canvas::core {

void SelectionModel::SelectSingleBlock(localroute::Id id) {
  if (selected_blocks_.size() == 1 && selected_blocks_.count(id) != 0 &&
      selected_conns_.empty() && selected_dangling_.empty() &&
      selected_areas_.empty() && reference_block_id_ == id) {
    return;
  }
  ClearOthersForBlocks();
  selected_blocks_.clear();
  if (id != 0) {
    selected_blocks_.insert(id);
  }
  reference_block_id_ = id;
  NotifyChanged();
}

void SelectionModel::ToggleBlock(localroute::Id id) {
  if (id == 0) {
    return;
  }
  ClearOthersForBlocks();
  if (selected_blocks_.count(id) != 0) {
    selected_blocks_.erase(id);
    if (reference_block_id_ == id) {
      reference_block_id_ = 0;
    }
    EnsureValidReference();
  } else {
    selected_blocks_.insert(id);
    if (reference_block_id_ == 0) {
      reference_block_id_ = id;
    }
  }
  NotifyChanged();
}

void SelectionModel::SetSelectedBlocks(std::unordered_set<localroute::Id> ids,
                                       localroute::Id preferred_reference) {
  ids.erase(0);
  ClearOthersForBlocks();
  selected_blocks_ = std::move(ids);
  EnsureValidReference(preferred_reference);
  NotifyChanged();
}

void SelectionModel::SelectSingleConn(localroute::Id id) {
  ClearOthersForConns();
  selected_conns_.clear();
  if (id != 0) {
    selected_conns_.insert(id);
  }
  NotifyChanged();
}

void SelectionModel::ToggleConn(localroute::Id id) {
  if (id == 0) {
    return;
  }
  ClearOthersForConns();
  if (!selected_conns_.erase(id)) {
    selected_conns_.insert(id);
  }
  NotifyChanged();
}

void SelectionModel::SetSelectedConns(std::unordered_set<localroute::Id> ids) {
  ids.erase(0);
  ClearOthersForConns();
  selected_conns_ = std::move(ids);
  NotifyChanged();
}

void SelectionModel::SelectSingleDangling(localroute::Id id) {
  ClearOthersForDangling();
  selected_dangling_.clear();
  if (id != 0) {
    selected_dangling_.insert(id);
  }
  NotifyChanged();
}

void SelectionModel::ToggleDangling(localroute::Id id) {
  if (id == 0) {
    return;
  }
  ClearOthersForDangling();
  if (!selected_dangling_.erase(id)) {
    selected_dangling_.insert(id);
  }
  NotifyChanged();
}

void SelectionModel::SetSelectedDangling(
    std::unordered_set<localroute::Id> ids) {
  ids.erase(0);
  ClearOthersForDangling();
  selected_dangling_ = std::move(ids);
  NotifyChanged();
}

void SelectionModel::SelectSingleArea(localroute::Id id) {
  ClearOthersForAreas();
  selected_areas_.clear();
  if (id != 0) {
    selected_areas_.insert(id);
  }
  NotifyChanged();
}

void SelectionModel::ToggleArea(localroute::Id id) {
  if (id == 0) {
    return;
  }
  ClearOthersForAreas();
  if (!selected_areas_.erase(id)) {
    selected_areas_.insert(id);
  }
  NotifyChanged();
}

void SelectionModel::SetSelectedAreas(std::unordered_set<localroute::Id> ids) {
  ids.erase(0);
  ClearOthersForAreas();
  selected_areas_ = std::move(ids);
  NotifyChanged();
}

void SelectionModel::SetFocusedBlock(localroute::Id id) {
  if (focused_block_id_ == id) {
    return;
  }
  focused_block_id_ = id;
  NotifyChanged();
}

void SelectionModel::PruneRemovedIds(
    const std::function<bool(localroute::Id)>& has_block,
    const std::function<bool(localroute::Id)>& has_conn,
    const std::function<bool(localroute::Id)>& has_dangling,
    const std::function<bool(localroute::Id)>& has_area) {
  bool changed = false;
  auto prune_set = [&](std::unordered_set<localroute::Id>& target,
                       const std::function<bool(localroute::Id)>& pred) {
    if (!pred) {
      return;
    }
    for (auto it = target.begin(); it != target.end();) {
      if (!pred(*it)) {
        it = target.erase(it);
        changed = true;
      } else {
        ++it;
      }
    }
  };
  prune_set(selected_blocks_, has_block);
  prune_set(selected_conns_, has_conn);
  prune_set(selected_dangling_, has_dangling);
  prune_set(selected_areas_, has_area);

  if (reference_block_id_ != 0 &&
      selected_blocks_.count(reference_block_id_) == 0) {
    reference_block_id_ = 0;
    changed = true;
  }
  if (!selected_blocks_.empty() && reference_block_id_ == 0) {
    EnsureValidReference();
    changed = true;
  }
  if (focused_block_id_ != 0 && has_block && !has_block(focused_block_id_)) {
    focused_block_id_ = 0;
    changed = true;
  }
  if (changed) {
    NotifyChanged();
  }
}

void SelectionModel::Clear() {
  if (!HasAnySelection() && focused_block_id_ == 0 &&
      reference_block_id_ == 0) {
    return;
  }
  selected_blocks_.clear();
  selected_conns_.clear();
  selected_dangling_.clear();
  selected_areas_.clear();
  reference_block_id_ = 0;
  focused_block_id_ = 0;
  NotifyChanged();
}

bool SelectionModel::HasAnySelection() const {
  return !selected_blocks_.empty() || !selected_conns_.empty() ||
         !selected_dangling_.empty() || !selected_areas_.empty();
}

std::size_t SelectionModel::SelectionCount() const {
  return selected_blocks_.size() + selected_conns_.size() +
         selected_dangling_.size() + selected_areas_.size();
}

void SelectionModel::ClearOthersForBlocks() {
  selected_conns_.clear();
  selected_dangling_.clear();
  selected_areas_.clear();
}

void SelectionModel::ClearOthersForConns() {
  selected_blocks_.clear();
  selected_dangling_.clear();
  selected_areas_.clear();
  reference_block_id_ = 0;
}

void SelectionModel::ClearOthersForDangling() {
  selected_blocks_.clear();
  selected_conns_.clear();
  selected_areas_.clear();
  reference_block_id_ = 0;
}

void SelectionModel::ClearOthersForAreas() {
  selected_blocks_.clear();
  selected_conns_.clear();
  selected_dangling_.clear();
  reference_block_id_ = 0;
}

void SelectionModel::EnsureValidReference(localroute::Id preferred) {
  if (selected_blocks_.empty()) {
    reference_block_id_ = 0;
    return;
  }
  if (preferred != 0 && selected_blocks_.count(preferred) != 0) {
    reference_block_id_ = preferred;
    return;
  }
  if (reference_block_id_ != 0 &&
      selected_blocks_.count(reference_block_id_) != 0) {
    return;
  }
  reference_block_id_ =
      *std::min_element(selected_blocks_.begin(), selected_blocks_.end());
}

void SelectionModel::NotifyChanged() {
  if (on_changed_) {
    on_changed_();
  }
}

}  // namespace canvas::core
