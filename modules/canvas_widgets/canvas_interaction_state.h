// Grouped selection, block drag, wiring, and pointer gesture state for
// CanvasWidget. Keeps transient interaction state isolated from scene ownership
// and rendering buffers. See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_CANVAS_INTERACTION_STATE_H_
#define LOCALROUTE_CANVAS_WIDGETS_CANVAS_INTERACTION_STATE_H_

#include <QPointF>
#include <QRectF>
#include <Qt>
#include <QtGlobal>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "canvas/core/canvas_model.h"
#include "canvas_commands.h"
#include "canvas_widget_types.h"
#include "library_widget.h"

namespace canvas_widget_detail {

struct SelectionState {
  std::unordered_set<localroute::Id> blocks;
  ReferenceSelectionKind reference_kind = ReferenceSelectionKind::kNone;
  localroute::Id reference_block_id = 0;
  localroute::Id reference_conn_id = 0;
  localroute::Id hover_block_id = 0;
  localroute::Id hover_name_revealed_block_id = 0;
  localroute::Id hover_area_id = 0;
  int hover_area_edge = -1;
  localroute::Id selected_area_id = 0;
  std::unordered_set<localroute::Id> area_ids;
  std::unordered_set<localroute::Id> annotations;
  std::unordered_set<localroute::Id> highlighted_conns;
  std::unordered_set<localroute::Id> last_trimmed_hi_conns;
  std::unordered_set<localroute::Id> dangling_ids;
  QPointF last_signal_click_world;
  bool has_last_signal_click = false;
  localroute::Id last_signal_click_conn_id = 0;
  localroute::Id click_selected_candidate_block = 0;
  qint64 click_selected_time_ms = -10000;
  bool pressed_already_single_selected_block = false;
  localroute::Id pressed_single_block_id = 0;
  int related_jump_index = 0;
  localroute::Id related_anchor_block_id = 0;
  bool goto_tear_off_active = false;
  localroute::Id goto_tear_off_source_id = 0;
};

struct BlockDragState {
  std::unordered_map<localroute::Id, localroute::Rect> initial_rects;
  std::vector<std::pair<localroute::Id, localroute::Route>> initial_routes;
  std::vector<std::pair<localroute::Id, localroute::Rect>> initial_annotations;
  std::vector<canvas::core::CanvasAnnotation> before_annotations_snapshot;
  SplitTargetPreview split_preview;
  PreconnectPreview preconnect_preview;
  bool duplicate = false;
  bool shift_disconnect_performed = false;
  std::vector<localroute::Conn> shift_disconnected_conns;
  std::vector<std::pair<localroute::Id, canvas::core::CanvasSignalState>>
      shift_signal_visuals;
  std::vector<canvas::core::CanvasDanglingSignal> shift_dangling_signals;
  std::vector<SmartGuideLine> active_guides;
  bool ctrl_dup_armed = false;
  localroute::Id ctrl_click_block = 0;
  QPointF ctrl_press_screen;
  bool ctrl_click_was_selected = false;
  bool has_pending_dup_cmd = false;
  EditPayload pending_dup_cmd;
  std::unordered_set<localroute::Id> dup_prev_selected_blocks;
};

struct WiringInteractionState {
  PinHit hover_pin;
  PinHit wire_src;
  PinHit click_connect_src;
  bool click_connect_active = false;
  localroute::Id click_connect_dangling_id = 0;
  std::vector<PinHit> compatible_port_targets;
  std::vector<localroute::Point> compatible_dangling_targets;
  localroute::Id drag_dangling_id = 0;
  QPointF drag_dangling_press_screen;
  BranchTargetHit hover_branch_target;
  BusbarAttachTarget hover_busbar_target;
  localroute::Id dynamic_plus_block_id = 0;
  bool has_drop_ghost = false;
  BlockTemplate drop_ghost_tmpl;
  QPointF drop_ghost_world;
};

struct PointerGestureState {
  DragKind drag_kind = DragKind::kNone;
  Qt::MouseButton drag_button = Qt::NoButton;
  Qt::MouseButton pan_button = Qt::NoButton;
  bool right_drag_exceeded = false;
  bool space_pressed = false;
  bool space_gesture_consumed = false;
  bool shift_at_press = false;
  bool shift_click_toggle_pending = false;
  localroute::Id shift_click_block = 0;
  bool minimap_pan_has_offset = false;
  QPointF minimap_pan_grab_offset_world;
  int axis_lock = 0;
  bool has_snap_x_lock = false;
  bool has_snap_y_lock = false;
  bool minimap_visible = false;
  bool minimap_close_hovered = false;
  bool selection_mode = false;
  bool has_empty_box_cue = false;
  localroute::Rect empty_box_world_rect{};
  localroute::Id active_healing_id = 0;
  QRectF healing_prompt_screen_rect;
  localroute::Id focused_block_id = 0;
  bool pointer_in_canvas = false;
  QPointF last_mouse_pos;
  QPointF drag_start_world;
  QPointF drag_current_world;
  QPointF right_press_screen;
  QPointF right_press_world;
  localroute::Id right_target_block_id = 0;
  localroute::Id right_target_conn_id = 0;
  Qt::MouseButtons tracked_mouse_buttons = Qt::NoButton;
  QPointF edge_scroll_pointer_pos;
  Qt::KeyboardModifiers edge_scroll_modifiers = Qt::NoModifier;
  Qt::MouseButtons edge_scroll_buttons = Qt::NoButton;
};

struct CanvasInteractionState {
  SelectionState selection;
  BlockDragState block_drag;
  WiringInteractionState wiring;
  PointerGestureState pointer;
};

}  // namespace canvas_widget_detail

#endif  // LOCALROUTE_CANVAS_WIDGETS_CANVAS_INTERACTION_STATE_H_
