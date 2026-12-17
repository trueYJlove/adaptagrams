// Grouped scene, routing cache, and visual option state for CanvasWidget.
// Keeps multi-page document ownership and cached routing data separate from
// transient pointer/selection/drag state. See
// docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_CANVAS_SCENE_STATE_H_
#define LOCALROUTE_CANVAS_WIDGETS_CANVAS_SCENE_STATE_H_

#include <QPointF>
#include <QString>
#include <QUndoStack>
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "canvas/core/canvas_model.h"
#include "canvas/core/spatial_scene_index.h"
#include "canvas_widget_types.h"

class CanvasEditCommand;

namespace canvas_widget_detail {

struct PageSessionState {
  std::unordered_map<localroute::Id, std::unique_ptr<CanvasPageSnapshot>>
      saved_pages;
  std::vector<localroute::Id> navigation_stack;
  std::vector<NavHistoryEntry> nav_history;
  int nav_history_index = -1;
  bool restoring_history = false;
  localroute::Id current_page_id = 0;
  localroute::Id exited_subsystem_id = 0;
  std::string current_page_name = "Model";
  std::vector<canvas::core::Viewmark> viewmarks;
  std::unordered_map<localroute::Id, ContentPreviewEntry> content_preview_cache;
  std::uint64_t content_preview_version = 1;
  std::unordered_map<localroute::Id, std::unique_ptr<QUndoStack>>
      page_undo_stacks;
  QUndoStack* undo_stack = nullptr;
  QString project_path;
  bool project_modified = false;  // Persisted edits outside an undo stack.
  std::deque<CanvasEditCommand*> large_auto_arrange_cmds;
};

struct RouteCacheState {
  std::vector<CachedRoute> route_cache;
  std::unordered_map<localroute::Id, std::size_t> route_cache_index;
  canvas::core::SpatialSceneIndex route_spatial_index{256.0};
  std::unordered_map<localroute::Id, std::vector<localroute::Id>>
      connected_pins_by_block;
  std::array<std::size_t, 4> status_counts{};
  mutable std::unordered_map<localroute::Id, std::uint64_t> conn_net_ids_cache;
  mutable std::size_t conn_net_ids_conn_count = 0;
  mutable std::size_t conn_net_ids_signal_count = 0;
  mutable bool conn_net_ids_dirty = true;
  unsigned current_block_count = 0;
  unsigned current_conn_count = 0;
  localroute::Id next_block_id = 1;
  localroute::Id next_conn_id = 1;
  localroute::Id next_annotation_id = 1;
  localroute::Id next_healing_id = 1;
  localroute::Rect world_bounds{-400, -300, 400, 300};
};

struct VisualOptionsState {
  bool compilation_preview_enabled = false;
  bool simulation_preview_enabled = false;
  bool wide_lines_preview_enabled = true;
  bool sample_time_text_preview_enabled = true;
  bool log_testpoint_overlay_enabled = true;
  bool edit_time_diagnostics_enabled = true;
  bool physical_domains_color_enabled = false;
  bool modern_theme_enabled = true;
  bool hud_visible = true;
  bool hud_close_hovered = false;
  bool hud_has_custom_pos = false;
  QPointF hud_pos{12.0, 12.0};
  bool channel_nudging = true;
  bool highlight_fallback = false;
};

struct CanvasSceneState {
  PageSessionState pages;
  RouteCacheState routing;
  VisualOptionsState visual;
};

}  // namespace canvas_widget_detail

#endif  // LOCALROUTE_CANVAS_WIDGETS_CANVAS_SCENE_STATE_H_
