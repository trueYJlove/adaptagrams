// Declares PageSession and CanvasDocument for multi-page hierarchy management.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#ifndef LOCALROUTE_CANVAS_CORE_CANVAS_DOCUMENT_H_
#define LOCALROUTE_CANVAS_CORE_CANVAS_DOCUMENT_H_

#include <cstddef>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "canvas/core/canvas_model.h"
#include "canvas/core/command_engine.h"
#include "canvas/core/selection_model.h"
#include "canvas/core/spatial_scene_index.h"

namespace canvas::core {

/// Per-page isolated editing state inside a hierarchical canvas document.
struct PageSession {
  localroute::Id page_id = 0;
  std::string name = "Root";
  localroute::Id parent_page_id = 0;
  localroute::Id parent_subsystem_block_id = 0;
  CanvasModel model;
  SelectionModel selection;
  CommandStack commands;
  SpatialSceneIndex route_index{256.0};
  double zoom = 1.0;
  double pan_x = 0.0;
  double pan_y = 0.0;
};

/// Multi-page diagram document owning root/subsystem pages, per-page undo/selection
/// isolation, breadcrumb hierarchy paths, and Ctrl+[/] view history.
class CanvasDocument {
 public:
  CanvasDocument();

  PageSession& ActivePage();
  const PageSession& ActivePage() const;
  localroute::Id active_page_id() const { return active_page_id_; }

  PageSession& EnsureSubPage(localroute::Id page_id, std::string name,
                             localroute::Id parent_page_id = 0,
                             localroute::Id parent_subsystem_block_id = 0);
  PageSession* FindPage(localroute::Id page_id);
  const PageSession* FindPage(localroute::Id page_id) const;
  bool RemovePage(localroute::Id page_id);

  bool NavigateToPage(localroute::Id page_id, bool record_history = true);
  bool NavigateBack();
  bool NavigateForward();
  bool CanNavigateBack() const { return history_cursor_ > 0; }
  bool CanNavigateForward() const {
    return history_cursor_ + 1 < nav_history_.size();
  }

  std::vector<localroute::Id> BreadcrumbTrail(localroute::Id page_id) const;
  std::size_t PageCount() const { return pages_.size(); }
  void Clear();

 private:
  void PruneMissingHistoryEntries();

  std::unordered_map<localroute::Id, std::unique_ptr<PageSession>> pages_;
  localroute::Id active_page_id_ = 0;
  std::vector<localroute::Id> nav_history_;
  std::size_t history_cursor_ = 0;
};

}  // namespace canvas::core

#endif  // LOCALROUTE_CANVAS_CORE_CANVAS_DOCUMENT_H_
