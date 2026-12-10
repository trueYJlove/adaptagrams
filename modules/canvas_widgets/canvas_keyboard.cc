// Keyboard event dispatch for CanvasWidget shortcuts and navigation.
// Routes key presses through ShortcutRegistry and handles space-pan state.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <QColorDialog>
#include <QContextMenuEvent>
#include <QCursor>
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
#include "canvas/interaction/input_events.h"
#include "canvas_cursors.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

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

  std::uint32_t mods = canvas::interaction::kModNone;
  if (shift) mods |= canvas::interaction::kModShift;
  if (ctrl) mods |= canvas::interaction::kModControl;
  if (alt) mods |= canvas::interaction::kModAlt;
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
    if (hints_panel_) {
      hints_panel_->ToggleCollapsed();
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
        simulation_visual_preview_enabled_ = true;
        CanvasSignalState& s =
            canvas_model_.EnsureSignal(trace_state_.anchor_conn);
        s.simulation_value_visible = !s.simulation_value_visible;
        if (s.value_text.empty()) s.value_text = "no data yet";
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
  if (resolved_shortcut == "look_under_mask" && selected_blocks_.size() == 1) {
    (void)LookUnderMask(*selected_blocks_.begin());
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
    if (click_connect_active_) {
      CancelPortClickConnect();
      return;
    }
    if (minimap_visible_) {
      minimap_visible_ = false;
      space_gesture_consumed_ = true;
      space_hold_timer_.stop();
      if (drag_kind_ == DragKind::kMinimapPan) {
        CancelActiveDrag();
      }
      update();
      return;
    }
    if (drag_kind_ != DragKind::kNone) {
      CancelActiveDrag();
      return;
    }
    if (NavigateToParent()) {
      event->accept();
      return;
    }
    has_empty_box_cue_ = false;
    QWidget::keyPressEvent(event);
    return;
  }

  // Space handling: Selection Mode ('M') gives priority to Ctrl+Space toggling
  // selection; bare Space remains free for Pan / Fit / Minimap navigation.
  if (event->key() == Qt::Key_Space) {
    if (selection_mode_ && ctrl) {
      ToggleFocusedBlockSelection();
      return;
    }
    space_pressed_ = true;
    if (drag_kind_ != DragKind::kNone) {
      // Mid-drag Space never triggers Minimap or FitAll().
      space_gesture_consumed_ = true;
      space_hold_timer_.stop();
      minimap_visible_ = false;
      return;
    }
    space_gesture_consumed_ = false;
    minimap_visible_ = false;
    space_hold_timer_.start();
    setCursor(Qt::OpenHandCursor);
    return;
  }

  if (space_pressed_) {
    space_gesture_consumed_ = true;
    minimap_visible_ = false;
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
    selection_mode_ = !selection_mode_;
    if (selection_mode_) {
      focused_block_id_ =
          hover_block_id_ != 0 ? hover_block_id_ : reference_block_id_;
      SetHintsMode(HintsMode::kKeyboardSelection);
    } else {
      SetHintsMode(HintsMode::kMovement);
    }
    SyncActionBarOverlay();
    update();
    return;
  }

  if (event->key() == Qt::Key_F2 && selected_blocks_.size() == 1) {
    const localroute::Id id = *selected_blocks_.begin();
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
      selected_blocks_.size() == 1) {
    const localroute::Id id = *selected_blocks_.begin();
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
      selected_blocks_.size() == 1) {
    const localroute::Id id = *selected_blocks_.begin();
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
    const qint64 now = fps_clock_.elapsed();
    if (now - quick_insert_last_press_ms_ <= 450) {
      quick_insert_last_press_ms_ = -10000;
      BeginQuickInsert(mapFromGlobal(QCursor::pos()), 0, 0);
    } else {
      quick_insert_last_press_ms_ = now;
      BeginQuickInsert(mapFromGlobal(QCursor::pos()), 0, 1);
    }
    return;
  }

  if (selection_mode_ &&
      (event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter)) {
    ToggleFocusedBlockSelection();
    return;
  }
  if ((event->key() == Qt::Key_Return || event->key() == Qt::Key_Enter) &&
      selected_blocks_.size() == 1 && !ctrl && !shift) {
    const localroute::Id selected = *selected_blocks_.begin();
    const CanvasBlockState* block = canvas_model_.FindBlock(selected);
    if (block && (block->shape == BlockShape::kSubsystem ||
                  block->shape == BlockShape::kModelReference)) {
      (void)EnterSubsystem(selected);
      return;
    }
  }
  if (selection_mode_ && ctrl && event->key() == Qt::Key_Home) {
    FocusTopLeftBlock();
    if (focused_block_id_ != 0) {
      ClearAllSelectionSets();
      selected_blocks_.insert(focused_block_id_);
      SetReferenceBlock(focused_block_id_);
      SyncActionBarOverlay();
      emit SelectionChanged();
    }
    update();
    return;
  }
  if (selection_mode_ &&
      (event->key() == Qt::Key_Left || event->key() == Qt::Key_Right ||
       event->key() == Qt::Key_Up || event->key() == Qt::Key_Down)) {
    const Qt::Key dir = static_cast<Qt::Key>(event->key());
    if (ctrl && shift) {
      FocusFarthestBlock(dir);
      if (focused_block_id_ != 0) {
        selected_blocks_.insert(focused_block_id_);
        if (reference_kind_ == ReferenceSelectionKind::kNone) {
          SetReferenceBlock(focused_block_id_);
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
      if (focused_block_id_ != 0) {
        selected_blocks_.insert(focused_block_id_);
        if (reference_kind_ == ReferenceSelectionKind::kNone) {
          SetReferenceBlock(focused_block_id_);
        }
        SyncActionBarOverlay();
        emit SelectionChanged();
      }
    } else {
      FocusNextBlock(dir);
      if (focused_block_id_ != 0) {
        ClearAllSelectionSets();
        selected_blocks_ = {focused_block_id_};
        SetReferenceBlock(focused_block_id_);
        SyncActionBarOverlay();
        emit SelectionChanged();
      }
    }
    return;
  }
  if (!selection_mode_ &&
      (event->key() == Qt::Key_Left || event->key() == Qt::Key_Right ||
       event->key() == Qt::Key_Up || event->key() == Qt::Key_Down) &&
      (!selected_blocks_.empty() || !selected_annotations_.empty() ||
       !selected_area_ids_.empty() || selected_area_id_ != 0)) {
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
    const bool fit = drag_kind_ == DragKind::kNone && space_pressed_ &&
                     !space_gesture_consumed_ && !selection_mode_;
    space_pressed_ = false;
    space_hold_timer_.stop();
    minimap_visible_ = false;
    if (drag_kind_ == DragKind::kMinimapPan && !ShouldShowMinimap()) {
      CancelActiveDrag();
    }
    if (fit) FitAll();
    space_gesture_consumed_ = false;
    if (drag_kind_ == DragKind::kNone) {
      UpdateIdleCursor(last_mouse_pos_, event->modifiers());
    }
    update();
  } else {
    QWidget::keyReleaseEvent(event);
  }
}

