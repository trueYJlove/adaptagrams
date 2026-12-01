#ifndef LOCALROUTE_CANVAS_CORE_SELECTION_MODEL_H_
#define LOCALROUTE_CANVAS_CORE_SELECTION_MODEL_H_

#include <cstddef>
#include <functional>
#include <unordered_set>

#include "localroute/local_route_solver.h"

namespace canvas::core {

/// Manages mutually exclusive selection across blocks, signals, dangling
/// stubs, and Areas, plus the active reference block and keyboard focus target.
class SelectionModel {
 public:
  using ChangeCallback = std::function<void()>;

  void SetOnChanged(ChangeCallback cb) { on_changed_ = std::move(cb); }

  void SelectSingleBlock(localroute::Id id);
  void ToggleBlock(localroute::Id id);
  void SetSelectedBlocks(std::unordered_set<localroute::Id> ids,
                         localroute::Id preferred_reference = 0);

  void SelectSingleConn(localroute::Id id);
  void ToggleConn(localroute::Id id);
  void SetSelectedConns(std::unordered_set<localroute::Id> ids);

  void SelectSingleDangling(localroute::Id id);
  void ToggleDangling(localroute::Id id);
  void SetSelectedDangling(std::unordered_set<localroute::Id> ids);

  void SelectSingleArea(localroute::Id id);
  void ToggleArea(localroute::Id id);
  void SetSelectedAreas(std::unordered_set<localroute::Id> ids);

  void SetFocusedBlock(localroute::Id id);
  void PruneRemovedIds(const std::function<bool(localroute::Id)>& has_block,
                       const std::function<bool(localroute::Id)>& has_conn,
                       const std::function<bool(localroute::Id)>& has_dangling,
                       const std::function<bool(localroute::Id)>& has_area);
  void Clear();

  const std::unordered_set<localroute::Id>& selected_blocks() const {
    return selected_blocks_;
  }
  const std::unordered_set<localroute::Id>& selected_conns() const {
    return selected_conns_;
  }
  const std::unordered_set<localroute::Id>& selected_dangling() const {
    return selected_dangling_;
  }
  const std::unordered_set<localroute::Id>& selected_areas() const {
    return selected_areas_;
  }

  localroute::Id reference_block_id() const { return reference_block_id_; }
  localroute::Id focused_block_id() const { return focused_block_id_; }

  bool IsBlockSelected(localroute::Id id) const {
    return selected_blocks_.count(id) != 0;
  }
  bool IsConnSelected(localroute::Id id) const {
    return selected_conns_.count(id) != 0;
  }
  bool IsDanglingSelected(localroute::Id id) const {
    return selected_dangling_.count(id) != 0;
  }
  bool IsAreaSelected(localroute::Id id) const {
    return selected_areas_.count(id) != 0;
  }
  bool HasAnySelection() const;
  std::size_t SelectionCount() const;

 private:
  void ClearOthersForBlocks();
  void ClearOthersForConns();
  void ClearOthersForDangling();
  void ClearOthersForAreas();
  void EnsureValidReference(localroute::Id preferred = 0);
  void NotifyChanged();

  std::unordered_set<localroute::Id> selected_blocks_;
  std::unordered_set<localroute::Id> selected_conns_;
  std::unordered_set<localroute::Id> selected_dangling_;
  std::unordered_set<localroute::Id> selected_areas_;
  localroute::Id reference_block_id_ = 0;
  localroute::Id focused_block_id_ = 0;
  ChangeCallback on_changed_;
};

}  // namespace canvas::core

#endif  // LOCALROUTE_CANVAS_CORE_SELECTION_MODEL_H_
