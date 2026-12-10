// Implements SelectionModel set mutations, reference selection, and queries.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#include "canvas/core/selection_model.h"

#include <algorithm>
#include <utility>

namespace canvas::core {

void SelectionModel::SelectSingleBlock(localroute::Id id) {
  if (selected_blocks_.size() == 1 && selected_blocks_.count(id) != 0 &&
      selected_conns_.empty() && selected_dangling_.empty() &&
      selected_areas_.empty() && selected_annotations_.empty() &&
      reference_block_id_ == id) {
    return;
  }
  ClearOthersForBlocks();
  selected_blocks_.clear();
  if (id != 0) {
    selected_blocks_.insert(id);
  }
  reference_block_id_ = id;
  reference_conn_id_ = 0;
  reference_kind_ =
      id != 0 ? ReferenceSelectionKind::kBlock : ReferenceSelectionKind::kNone;
  NotifyChanged();
}

void SelectionModel::ToggleBlock(localroute::Id id) {
  if (id == 0) {
    return;
  }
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
                                       localroute::Id preferred_reference,
                                       bool clear_others) {
  ids.erase(0);
  if (clear_others) {
    ClearOthersForBlocks();
  }
  selected_blocks_ = std::move(ids);
  EnsureValidReference(preferred_reference);
  NotifyChanged();
}

void SelectionModel::SelectSingleConn(localroute::Id id) {
  ClearOthersForConns();
  selected_conns_.clear();
  if (id != 0) {
    selected_conns_.insert(id);
    reference_conn_id_ = id;
    reference_kind_ = ReferenceSelectionKind::kConn;
  } else {
    reference_conn_id_ = 0;
    reference_kind_ = ReferenceSelectionKind::kNone;
  }
  NotifyChanged();
}

void SelectionModel::ToggleConn(localroute::Id id) {
  if (id == 0) {
    return;
  }
  if (!selected_conns_.erase(id)) {
    selected_conns_.insert(id);
    if (reference_kind_ == ReferenceSelectionKind::kNone) {
      reference_conn_id_ = id;
      reference_kind_ = ReferenceSelectionKind::kConn;
    }
  } else if (reference_kind_ == ReferenceSelectionKind::kConn &&
             reference_conn_id_ == id) {
    reference_conn_id_ =
        selected_conns_.empty() ? 0 : *selected_conns_.begin();
    EnsureValidReference();
  }
  NotifyChanged();
}

void SelectionModel::SetSelectedConns(std::unordered_set<localroute::Id> ids,
                                      bool clear_others) {
  ids.erase(0);
  if (clear_others) {
    ClearOthersForConns();
  }
  selected_conns_ = std::move(ids);
  if (selected_conns_.empty()) {
    if (reference_kind_ == ReferenceSelectionKind::kConn) {
      reference_conn_id_ = 0;
      reference_kind_ = ReferenceSelectionKind::kNone;
    }
  } else if (reference_kind_ == ReferenceSelectionKind::kNone ||
             (reference_kind_ == ReferenceSelectionKind::kConn &&
              !selected_conns_.count(reference_conn_id_))) {
    reference_conn_id_ = *selected_conns_.begin();
    reference_kind_ = ReferenceSelectionKind::kConn;
  }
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
  if (!selected_dangling_.erase(id)) {
    selected_dangling_.insert(id);
  }
  NotifyChanged();
}

void SelectionModel::SetSelectedDangling(
    std::unordered_set<localroute::Id> ids, bool clear_others) {
  ids.erase(0);
  if (clear_others) {
    ClearOthersForDangling();
  }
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
  if (!selected_areas_.erase(id)) {
    selected_areas_.insert(id);
  }
  NotifyChanged();
}

void SelectionModel::SetSelectedAreas(std::unordered_set<localroute::Id> ids,
                                      bool clear_others) {
  ids.erase(0);
  if (clear_others) {
    ClearOthersForAreas();
  }
  selected_areas_ = std::move(ids);
  NotifyChanged();
}

void SelectionModel::SelectSingleAnnotation(localroute::Id id) {
  ClearOthersForAnnotations();
  selected_annotations_.clear();
  if (id != 0) {
    selected_annotations_.insert(id);
  }
  NotifyChanged();
}

void SelectionModel::ToggleAnnotation(localroute::Id id) {
  if (id == 0) {
    return;
  }
  if (!selected_annotations_.erase(id)) {
    selected_annotations_.insert(id);
  }
  NotifyChanged();
}

void SelectionModel::SetSelectedAnnotations(
    std::unordered_set<localroute::Id> ids, bool clear_others) {
  ids.erase(0);
  if (clear_others) {
    ClearOthersForAnnotations();
  }
  selected_annotations_ = std::move(ids);
  NotifyChanged();
}

void SelectionModel::SetMixedSelection(
    std::unordered_set<localroute::Id> blocks,
    std::unordered_set<localroute::Id> conns,
    std::unordered_set<localroute::Id> dangling,
    std::unordered_set<localroute::Id> areas,
    std::unordered_set<localroute::Id> annotations,
    localroute::Id preferred_reference) {
  blocks.erase(0);
  conns.erase(0);
  dangling.erase(0);
  areas.erase(0);
  annotations.erase(0);
  selected_blocks_ = std::move(blocks);
  selected_conns_ = std::move(conns);
  selected_dangling_ = std::move(dangling);
  selected_areas_ = std::move(areas);
  selected_annotations_ = std::move(annotations);
  EnsureValidReference(preferred_reference);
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
    const std::function<bool(localroute::Id)>& has_area,
    const std::function<bool(localroute::Id)>& has_annotation) {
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
  prune_set(selected_annotations_, has_annotation);

  if (reference_block_id_ != 0 &&
      selected_blocks_.count(reference_block_id_) == 0) {
    reference_block_id_ = 0;
    changed = true;
  }
  if (reference_kind_ == ReferenceSelectionKind::kConn &&
      selected_conns_.count(reference_conn_id_) == 0) {
    reference_conn_id_ = 0;
    reference_kind_ = ReferenceSelectionKind::kNone;
    changed = true;
  }
  if (!selected_blocks_.empty() && reference_block_id_ == 0) {
    EnsureValidReference();
    changed = true;
  } else if (reference_kind_ == ReferenceSelectionKind::kNone &&
             !selected_conns_.empty()) {
    reference_conn_id_ = *selected_conns_.begin();
    reference_kind_ = ReferenceSelectionKind::kConn;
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
  selected_annotations_.clear();
  reference_kind_ = ReferenceSelectionKind::kNone;
  reference_block_id_ = 0;
  reference_conn_id_ = 0;
  focused_block_id_ = 0;
  NotifyChanged();
}

bool SelectionModel::HasAnySelection() const {
  return !selected_blocks_.empty() || !selected_conns_.empty() ||
         !selected_dangling_.empty() || !selected_areas_.empty() ||
         !selected_annotations_.empty();
}

std::size_t SelectionModel::SelectionCount() const {
  return selected_blocks_.size() + selected_conns_.size() +
         selected_dangling_.size() + selected_areas_.size() +
         selected_annotations_.size();
}

void SelectionModel::ClearOthersForBlocks() {
  selected_conns_.clear();
  selected_dangling_.clear();
  selected_areas_.clear();
  selected_annotations_.clear();
}

void SelectionModel::ClearOthersForConns() {
  selected_blocks_.clear();
  selected_dangling_.clear();
  selected_areas_.clear();
  selected_annotations_.clear();
  reference_block_id_ = 0;
  reference_conn_id_ = 0;
  reference_kind_ = ReferenceSelectionKind::kNone;
}

void SelectionModel::ClearOthersForDangling() {
  selected_blocks_.clear();
  selected_conns_.clear();
  selected_areas_.clear();
  selected_annotations_.clear();
  reference_block_id_ = 0;
  reference_conn_id_ = 0;
  reference_kind_ = ReferenceSelectionKind::kNone;
}

void SelectionModel::ClearOthersForAreas() {
  selected_blocks_.clear();
  selected_conns_.clear();
  selected_dangling_.clear();
  selected_annotations_.clear();
  reference_block_id_ = 0;
  reference_conn_id_ = 0;
  reference_kind_ = ReferenceSelectionKind::kNone;
}

void SelectionModel::ClearOthersForAnnotations() {
  selected_blocks_.clear();
  selected_conns_.clear();
  selected_dangling_.clear();
  selected_areas_.clear();
  reference_block_id_ = 0;
  reference_conn_id_ = 0;
  reference_kind_ = ReferenceSelectionKind::kNone;
}

void SelectionModel::EnsureValidReference(localroute::Id preferred) {
  if (selected_blocks_.empty()) {
    reference_block_id_ = 0;
    if (selected_conns_.empty()) {
      reference_conn_id_ = 0;
      reference_kind_ = ReferenceSelectionKind::kNone;
    } else {
      if (reference_conn_id_ == 0 ||
          selected_conns_.count(reference_conn_id_) == 0) {
        reference_conn_id_ = *selected_conns_.begin();
      }
      reference_kind_ = ReferenceSelectionKind::kConn;
    }
    return;
  }
  if (preferred != 0 && selected_blocks_.count(preferred) != 0) {
    reference_block_id_ = preferred;
    reference_conn_id_ = 0;
    reference_kind_ = ReferenceSelectionKind::kBlock;
    return;
  }
  if (reference_kind_ == ReferenceSelectionKind::kConn &&
      reference_conn_id_ != 0 &&
      selected_conns_.count(reference_conn_id_) != 0) {
    return;
  }
  if (reference_block_id_ != 0 &&
      selected_blocks_.count(reference_block_id_) != 0) {
    reference_kind_ = ReferenceSelectionKind::kBlock;
    return;
  }
  reference_block_id_ =
      *std::min_element(selected_blocks_.begin(), selected_blocks_.end());
  reference_conn_id_ = 0;
  reference_kind_ = ReferenceSelectionKind::kBlock;
}

void SelectionModel::NotifyChanged() {
  if (on_changed_) {
    on_changed_();
  }
}

}  // namespace canvas::core
