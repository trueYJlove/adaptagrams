// Keyboard event dispatch for CanvasWidget shortcuts and navigation.
// Routes key presses through ShortcutRegistry and handles space-pan state.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <QColorDialog>
#include <QContextMenuEvent>
#include <QDragEnterEvent>
#include <QDragLeaveEvent>
#include <QDragMoveEvent>
#include <QDropEvent>
#include <QFocusEvent>
#include <QInputDialog>
#include <QKeyEvent>
#include <QMenu>
#include <QMimeData>
#include <QMouseEvent>
#include <QMoveEvent>
#include <QNativeGestureEvent>
#include <QShowEvent>
#include <QWheelEvent>
#include <QtGlobal>
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "canvas/core/config_service.h"
#include "canvas_cursors.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas::core;

using namespace canvas_geometry;

void CanvasWidget::keyPressEvent(QKeyEvent* event) {
  // Inline Editing Guard: never leak keys into canvas FSM.
  if (has_inline_editor()) return;

  // Filter key auto-repeat selectively: allow arrow pan/nudge/focus and
  // zoom +/- repeat while suppressing Space and toggle/dialog/commit keys.
  if (event->isAutoRepeat()) {
    const int k = event->key();
    const bool allow_repeat =
        (k == Qt::Key_Left || k == Qt::Key_Right || k == Qt::Key_Up ||
         k == Qt::Key_Down || k == Qt::Key_Plus || k == Qt::Key_Equal ||
         k == Qt::Key_Minus);
    if (!allow_repeat) return;
  }

  const bool ctrl = event->modifiers() & Qt::ControlModifier;
  const bool shift = event->modifiers() & Qt::ShiftModifier;
  const bool alt = event->modifiers() & Qt::AltModifier;

  std::uint32_t mods = canvas::core::kModNone;
  if (shift) mods |= canvas::core::kModShift;
  if (ctrl) mods |= canvas::core::kModControl;
  if (alt) mods |= canvas::core::kModAlt;
  const std::string resolved_shortcut =
      shortcut_registry_.Resolve(event->key(), mods, has_inline_editor());

  // '?' toggles Hints Panel; F1 / Ctrl+Shift+? opens ShortcutsHelpDialog.
  if (resolved_shortcut == "shortcuts_help" ||
      (ctrl && shift &&
       (event->key() == Qt::Key_Question || event->key() == Qt::Key_Slash))) {
    ShortcutsHelpDialog dlg(this);
    dlg.exec();
    return;
  }
  if (resolved_shortcut == "toggle_hints") {
    if (overlays_.hints_panel) {
      overlays_.hints_panel->ToggleCollapsed();
      LayoutOverlayWidgets();
    }
    return;
  }

  // TraceMode keyboard handling (Left/Right step, Up/Down candidate, L value,
  // Ctrl+Shift+H clear; Esc does NOT clear TraceMode!).
  if (ctrl && shift && event->key() == Qt::Key_H) {
    ClearSignalTrace();
    return;
  }
  if (trace_state_.active) {
    if (event->key() == Qt::Key_Left) {
      StepSignalTrace(false);
      return;
    }
    if (event->key() == Qt::Key_Right) {
      StepSignalTrace(true);
      return;
    }
    if (event->key() == Qt::Key_Up) {
      CycleTraceCandidate(-1);
      return;
    }
    if (event->key() == Qt::Key_Down) {
      CycleTraceCandidate(1);
      return;
    }
    if (event->key() == Qt::Key_L && !ctrl) {
      if (trace_state_.anchor_conn != 0) {
        scene_.visual.simulation_preview_enabled = true;
        CanvasSignalState& s =
            canvas_model_.EnsureSignal(trace_state_.anchor_conn);
        s.simulation_value_visible = !s.simulation_value_visible;
        if (s.value_text.empty()) s.value_text = "no data yet";
        MarkProjectModified();
        update();
      }
      return;
    }
  }

  // Selection shortcuts (Ctrl+A / Ctrl+Alt+A)
  if (ctrl && alt && event->key() == Qt::Key_A) {
    ClearSelection();
    return;
  }
  if (ctrl && !shift && !alt && event->key() == Qt::Key_A) {
    SelectAll();
    return;
  }

  // Clipboard & Undo/Redo
  if (resolved_shortcut == "undo") {
    (void)Undo();
    return;
  }
  if (resolved_shortcut == "redo") {
    (void)Redo();
    return;
  }
  if (ctrl && !alt) {
    if (event->key() == Qt::Key_C) { CopySelection(); return; }
    if (event->key() == Qt::Key_X && !shift) { CutSelection(); return; }
    if (event->key() == Qt::Key_V) { PasteSelection(); return; }
    if (event->key() == Qt::Key_Z && shift) { (void)Redo(); return; }
  }

  // Comment Out / Through / Arrange / Create Subsystem / Look Under Mask /
  // View History
  if (ctrl && shift && event->key() == Qt::Key_X) {
    ToggleCommentOutSelection();
    return;
  }
  if (ctrl && shift && event->key() == Qt::Key_Y) {
    ToggleCommentThroughSelection();
    return;
  }
  if (ctrl && shift && event->key() == Qt::Key_A) {
    ArrangeSystemAutomatically();
    return;
  }
  if (resolved_shortcut == "create_subsystem") {
    CreateSubsystemFromSelection();
    return;
  }
  if (resolved_shortcut == "update_diagram" ||
      (ctrl && !shift && !alt && event->key() == Qt::Key_D)) {
    UpdateDiagram();
    return;
  }
  if (resolved_shortcut == "look_under_mask" &&
      interaction_.selection.blocks.size() == 1) {
    (void)LookUnderMask(*interaction_.selection.blocks.begin());
    return;
  }
  if (ctrl && !shift && !alt && event->key() == Qt::Key_J) {
    OpenTimingLegendDialog();
    return;
  }
  if (resolved_shortcut == "nav_back") {
    (void)NavigateHistoryBack();
    return;
  }
  if (resolved_shortcut == "nav_forward") {
    (void)NavigateHistoryForward();
    return;
  }

  // Step debug simulation (F10 / F11)
  if (event->key() == Qt::Key_F10) {
    StepDebugSimulation(false);
    return;
  }
  if (event->key() == Qt::Key_F11) {
    StepDebugSimulation(true);
    return;
  }

  if (event->key() == Qt::Key_Escape) {
    if (format_painter_active_) {
      ExitFormatPainter();
      return;
    }
    if (interaction_.wiring.click_connect_active) {
      CancelPortClickConnect();
      return;
    }
    if (interaction_.pointer.minimap_visible) {
      interaction_.pointer.minimap_visible = false;
      interaction_.pointer.space_gesture_consumed = true;
      space_hold_timer_.stop();
      if (interaction_.pointer.drag_kind == DragKind::kMinimapPan) {
        CancelActiveDrag();
      }
      update();
      return;
    }
    if (interaction_.pointer.drag_kind != DragKind::kNone) {
      CancelActiveDrag();
      return;
    }
    if (NavigateToParent()) {
      event->accept();
      return;
    }
    interaction_.pointer.has_empty_box_cue = false;
    QWidget::keyPressEvent(event);
    return;
  }

  // Space handling: Selection Mode ('M') gives priority to Ctrl+Space toggling
  // selection; bare Space remains free for Pan / Fit / Minimap navigation.
  if (event->key() == Qt::Key_Space) {
    if (interaction_.pointer.selection_mode && ctrl) {
      ToggleFocusedBlockSelection();
      return;
    }
    interaction_.pointer.space_pressed = true;
    if (interaction_.pointer.drag_kind != DragKind::kNone) {
      // Mid-drag Space never triggers Minimap or FitAll().
      interaction_.pointer.space_gesture_consumed = true;
      space_hold_timer_.stop();
      interaction_.pointer.minimap_visible = false;
      return;
    }
    interaction_.pointer.space_gesture_consumed = false;
    interaction_.pointer.minimap_visible = false;
    space_hold_timer_.start();
    setCursor(Qt::OpenHandCursor);
    return;
  }

  if (interaction_.pointer.space_pressed) {
    interaction_.pointer.space_gesture_consumed = true;
    interaction_.pointer.minimap_visible = false;
    space_hold_timer_.stop();
    SetHintsMode(HintsMode::kPanAndZoom);
    if (event->key() == Qt::Key_F) { FitSelection(); return; }
    if (event->key() == Qt::Key_0) { SetZoom100Percent(); return; }
    if (event->key() == Qt::Key_Plus || event->key() == Qt::Key_Equal) {
      ZoomByKeyboard(interaction_config_.wheel_zoom_step);
      return;
    }
    if (event->key() == Qt::Key_Minus) {
      ZoomByKeyboard(1.0 / interaction_config_.wheel_zoom_step);
      return;
    }
    if (event->key() == Qt::Key_Left || event->key() == Qt::Key_Right ||
        event->key() == Qt::Key_Up || event->key() == Qt::Key_Down) {
      const double step =
          shift ? (event->key() == Qt::Key_Left || event->key() == Qt::Key_Right
                       ? width() * interaction_config_.keyboard_pan_page_fraction
                       : height() *
                             interaction_config_.keyboard_pan_page_fraction)
                : interaction_config_.keyboard_pan_step_px;
      QPointF delta;
      if (event->key() == Qt::Key_Left) delta.setX(step);
      else if (event->key() == Qt::Key_Right) delta.setX(-step);
      else if (event->key() == Qt::Key_Up) delta.setY(step);
      else delta.setY(-step);
      ScrollBy(delta);
      return;
    }
    QWidget::keyPressEvent(event);
    return;
  }

  if (event->key() == Qt::Key_M && !ctrl && !alt) {
    interaction_.pointer.selection_mode = !interaction_.pointer.selection_mode;
    if (interaction_.pointer.selection_mode) {
      interaction_.pointer.focused_block_id =
          interaction_.selection.hover_block_id != 0
              ? interaction_.selection.hover_block_id
              : interaction_.selection.reference_block_id;
      SetHintsMode(HintsMode::kKeyboardSelection);
    } else {
      SetHintsMode(HintsMode::kMovement);
    }
    SyncActionBarOverlay();
    update();
    return;
  }

  if (event->key() == Qt::Key_F2 && interaction_.selection.blocks.size() == 1) {
    const localroute::Id id = *interaction_.selection.blocks.begin();
    if (CanvasBlockState* block = canvas_model_.FindBlock(id)) {
      if (block->shape == BlockShape::kSubsystem && !block->has_mask &&
          !shift && !ActiveView().block(id).pins.empty()) {
        BeginSubsystemPortLabelEdit(id, 0);
        return;
      }
      const localroute::Rect& rect = ActiveView().block(id).rect;
      const double y = block->name_placement == NamePlacement::kAbove
                           ? rect.t - 18.0
                           : rect.b + 2.0;
      BeginInlineEdit(EditPayload::TextTarget::kBlockName, id,
                      WorldToScreen(QPointF((rect.l + rect.r) * 0.5, y)),
                      block->name);
    }
    return;
  }
  if (ctrl && (event->key() == Qt::Key_1 || event->key() == Qt::Key_2) &&
      interaction_.selection.blocks.size() == 1) {
    const localroute::Id id = *interaction_.selection.blocks.begin();
    const CanvasBlockState* block = canvas_model_.FindBlock(id);
    if (block && block->shape == BlockShape::kSubsystem && !block->has_mask) {
      const auto& pins = ActiveView().block(id).pins;
      const bool want_input = (event->key() == Qt::Key_1);
      for (int idx = 0; idx < static_cast<int>(pins.size()); ++idx) {
        if (IsInputPinSide(ClassifyPinSide(pins[static_cast<std::size_t>(idx)])) ==
            want_input) {
          BeginSubsystemPortLabelEdit(id, idx);
          return;
        }
      }
    }
  }
  if (alt &&
      (event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) &&
      interaction_.selection.blocks.size() == 1) {
    const localroute::Id id = *interaction_.selection.blocks.begin();
    if (CanvasBlockState* block = canvas_model_.FindBlock(id)) {
      const localroute::Rect& rect = ActiveView().block(id).rect;
      BeginInlineEdit(EditPayload::TextTarget::kBlockParameter, id,
                      WorldToScreen(QPointF((rect.l + rect.r) * 0.5,
                                            rect.b + 6.0)),
                      block->main_parameter);
    }
    return;
  }

  if (ctrl && event->key() == Qt::Key_R) {
    TransformSelectedBlock(!shift, false);
    return;
  }
  if (ctrl && event->key() == Qt::Key_I) {
    TransformSelectedBlock(false, true);
    return;
  }

  if (ctrl && event->key() == Qt::Key_Period) {
    const qint64 now = render_state_.metrics.fps_clock.elapsed();
    const bool repeated =
        now - overlays_.inline_edit.quick_insert_last_press_ms <= 450;
    overlays_.inline_edit.quick_insert_last_press_ms = repeated ? -10000 : now;
    BeginQuickInsert(InsertionAnchor(), 0, repeated ? 0 : 1);
    return;
  }

  if (interaction_.pointer.selection_mode &&
      (event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter)) {
    ToggleFocusedBlockSelection();
    return;
  }
  if ((event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) &&
      interaction_.selection.blocks.size() == 1 && !ctrl && !shift) {
    const localroute::Id selected = *interaction_.selection.blocks.begin();
    const CanvasBlockState* block = canvas_model_.FindBlock(selected);
    if (block && (block->shape == BlockShape::kSubsystem ||
                  block->shape == BlockShape::kModelReference)) {
      (void)EnterSubsystem(selected);
      return;
    }
  }
  if (interaction_.pointer.selection_mode && ctrl &&
      event->key() == Qt::Key_Home) {
    FocusTopLeftBlock();
    if (interaction_.pointer.focused_block_id != 0) {
      ClearAllSelectionSets();
      interaction_.selection.blocks.insert(
          interaction_.pointer.focused_block_id);
      SetReferenceBlock(interaction_.pointer.focused_block_id);
      SyncActionBarOverlay();
      emit SelectionChanged();
    }
    update();
    return;
  }
  if (interaction_.pointer.selection_mode &&
      (event->key() == Qt::Key_Left || event->key() == Qt::Key_Right ||
       event->key() == Qt::Key_Up || event->key() == Qt::Key_Down)) {
    const Qt::Key dir = static_cast<Qt::Key>(event->key());
    if (ctrl && shift) {
      FocusFarthestBlock(dir);
      if (interaction_.pointer.focused_block_id != 0) {
        interaction_.selection.blocks.insert(
            interaction_.pointer.focused_block_id);
        if (interaction_.selection.reference_kind ==
            ReferenceSelectionKind::kNone) {
          SetReferenceBlock(interaction_.pointer.focused_block_id);
        }
        SyncActionBarOverlay();
        emit SelectionChanged();
      }
    } else if (ctrl) {
      // Ctrl+Arrow moves focus WITHOUT changing selection.
      FocusNextBlock(dir);
    } else if (shift) {
      // Shift+Arrow in Selection Mode adds focused block cleanly.
      FocusNextBlock(dir);
      if (interaction_.pointer.focused_block_id != 0) {
        interaction_.selection.blocks.insert(
            interaction_.pointer.focused_block_id);
        if (interaction_.selection.reference_kind ==
            ReferenceSelectionKind::kNone) {
          SetReferenceBlock(interaction_.pointer.focused_block_id);
        }
        SyncActionBarOverlay();
        emit SelectionChanged();
      }
    } else {
      FocusNextBlock(dir);
      if (interaction_.pointer.focused_block_id != 0) {
        ClearAllSelectionSets();
        interaction_.selection.blocks = {interaction_.pointer.focused_block_id};
        SetReferenceBlock(interaction_.pointer.focused_block_id);
        SyncActionBarOverlay();
        emit SelectionChanged();
      }
    }
    return;
  }
  if (!interaction_.pointer.selection_mode &&
      (event->key() == Qt::Key_Left || event->key() == Qt::Key_Right ||
       event->key() == Qt::Key_Up || event->key() == Qt::Key_Down) &&
      (!interaction_.selection.blocks.empty() ||
       !interaction_.selection.annotations.empty() ||
       !interaction_.selection.area_ids.empty() ||
       interaction_.selection.selected_area_id != 0)) {
    const double step =
        interaction_config_.keyboard_nudge_world_px *
        (shift ? interaction_config_.keyboard_nudge_shift_multiplier : 1.0);
    if (event->key() == Qt::Key_Left) MoveSelectionBy(-step, 0.0);
    else if (event->key() == Qt::Key_Right) MoveSelectionBy(step, 0.0);
    else if (event->key() == Qt::Key_Up) MoveSelectionBy(0.0, -step);
    else MoveSelectionBy(0.0, step);
    return;
  }

  if (ctrl && (event->key() == Qt::Key_Plus || event->key() == Qt::Key_Equal)) {
    ZoomByKeyboard(interaction_config_.wheel_zoom_step);
    return;
  }
  if (ctrl && event->key() == Qt::Key_Minus) {
    ZoomByKeyboard(1.0 / interaction_config_.wheel_zoom_step);
    return;
  }
  if ((alt && event->key() == Qt::Key_1) ||
      (ctrl && event->key() == Qt::Key_0)) {
    const QPointF center_world =
        ScreenToWorld(QPointF(width() * 0.5, height() * 0.5));
    zoom_ = 1.0;
    pan_offset_ = QPointF(width() * 0.5 - center_world.x(),
                          height() * 0.5 - center_world.y());
    UpdateViewportPriority();
    SyncActionBarOverlay();
    update();
    emit StatusChanged();
    return;
  }
  if (event->key() == Qt::Key_Delete || event->key() == Qt::Key_Backspace) {
    DeleteSelection();
    return;
  }
  if (event->key() == Qt::Key_R && !ctrl && !alt) {
    ResetLocalView();
  } else if (event->key() == Qt::Key_F && !ctrl && !alt) {
    FitAll();
  } else {
    QWidget::keyPressEvent(event);
  }
}

void CanvasWidget::keyReleaseEvent(QKeyEvent* event) {
  if (event->isAutoRepeat()) return;
  if (has_inline_editor()) return;
  if (event->key() == Qt::Key_Space) {
    const bool fit = interaction_.pointer.drag_kind == DragKind::kNone &&
                     interaction_.pointer.space_pressed &&
                     !interaction_.pointer.space_gesture_consumed &&
                     !interaction_.pointer.selection_mode;
    interaction_.pointer.space_pressed = false;
    space_hold_timer_.stop();
    interaction_.pointer.minimap_visible = false;
    if (interaction_.pointer.drag_kind == DragKind::kMinimapPan &&
        !ShouldShowMinimap()) {
      CancelActiveDrag();
    }
    if (fit) FitAll();
    interaction_.pointer.space_gesture_consumed = false;
    if (interaction_.pointer.drag_kind == DragKind::kNone) {
      UpdateIdleCursor(interaction_.pointer.last_mouse_pos, event->modifiers());
    }
    update();
  } else {
    QWidget::keyReleaseEvent(event);
  }
}

