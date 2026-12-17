// Wheel zoom, idle cursor updates, and top-level mousePressEvent dispatch.
// Routes pointer presses to panning, overlays, or primary canvas hit-testing.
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
#include "canvas_cursors.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas::core;

using namespace canvas_geometry;

void CanvasWidget::wheelEvent(QWheelEvent* event) {
  CancelCameraAnimation();
  // Keep Qt 5.12 integer rounding for both hit tests and the zoom anchor.
  // Qt 5.15 deprecates this getter; scope the diagnostic to this call only.
#if QT_VERSION >= QT_VERSION_CHECK(5, 15, 0)
  QT_WARNING_PUSH
  QT_WARNING_DISABLE_DEPRECATED
#endif
  const QPoint wheel_pos = event->pos();
#if QT_VERSION >= QT_VERSION_CHECK(5, 15, 0)
  QT_WARNING_POP
#endif
  if (scene_.visual.hud_visible && HudRect().contains(wheel_pos)) {
    event->accept();
    return;
  }
  const QPoint angle = event->angleDelta();
  const QPoint pixels = event->pixelDelta();
  const bool shift = event->modifiers() & Qt::ShiftModifier;
  const bool control = event->modifiers() & Qt::ControlModifier;
  const bool zoom_mode_matches =
      interaction_config_.scroll_wheel_controls_zoom ? !control : control;
  const double vertical_steps = angle.y() != 0
                                    ? static_cast<double>(angle.y()) / 120.0
                                    : static_cast<double>(pixels.y()) / 40.0;
  const double horizontal_steps = angle.x() != 0
                                      ? static_cast<double>(angle.x()) / 120.0
                                      : static_cast<double>(pixels.x()) / 40.0;

  if (!shift && zoom_mode_matches && vertical_steps != 0.0) {
    const QPointF anchor =
        (ShouldShowMinimap() && MinimapRect().contains(wheel_pos))
            ? QPointF(width() * 0.5, height() * 0.5)
            : QPointF(wheel_pos);
    ZoomAt(anchor,
           std::pow(interaction_config_.wheel_zoom_step, vertical_steps));
    event->accept();
    return;
  }

  QPointF delta;
  if (!pixels.isNull()) {
    if (shift && pixels.y() != 0) {
      delta.setX(-pixels.y());
    } else {
      delta.setX(-pixels.x());
      delta.setY(-pixels.y());
    }
  } else if (shift && vertical_steps != 0.0) {
    delta.setX(-vertical_steps * interaction_config_.wheel_pan_step_px);
  } else {
    delta.setX(-horizontal_steps * interaction_config_.wheel_pan_step_px);
    delta.setY(-vertical_steps * interaction_config_.wheel_pan_step_px);
  }
  if (!delta.isNull()) {
    ScrollBy(delta);
    event->accept();
    return;
  }
  QWidget::wheelEvent(event);
}

bool CanvasWidget::event(QEvent* event) {
  if (event->type() == QEvent::NativeGesture) {
    auto* gesture = static_cast<QNativeGestureEvent*>(event);
    if (gesture->gestureType() == Qt::ZoomNativeGesture) {
      const double factor = std::max(0.01, 1.0 + gesture->value());
      ZoomAt(QPointF(gesture->pos()), factor);
      event->accept();
      return true;
    }
  }
  return QWidget::event(event);
}

void CanvasWidget::UpdateIdleCursor(const QPointF& pos,
                                    Qt::KeyboardModifiers mods,
                                    bool has_precomputed_hover,
                                    localroute::Id pre_hover_block,
                                    const PinHit* pre_pin,
                                    localroute::Id pre_area,
                                    localroute::Id pre_dyn_plus) {
  if (scene_.visual.hud_visible) {
    const QRectF hud_rect = HudRect();
    if (hud_rect.contains(pos)) {
      setCursor(HudCloseRect(hud_rect).contains(pos)
                    ? Qt::PointingHandCursor
                    : (HudHeaderRect(hud_rect).contains(pos)
                           ? Qt::OpenHandCursor
                           : Qt::ArrowCursor));
      return;
    }
  }
  if (ShouldShowMinimap()) {
    const QRectF map_rect = MinimapRect();
    if (map_rect.contains(pos)) {
      setCursor(MinimapCloseRect(map_rect).contains(pos) ? Qt::PointingHandCursor
                                                        : Qt::ArrowCursor);
      return;
    }
  }
  if (format_painter_active_) {
    setCursor(canvas_cursors::PaintbrushCursor());
    return;
  }
  if (interaction_.pointer.space_pressed) {
    setCursor(Qt::OpenHandCursor);
    return;
  }
  if (overlays_.palette_tool == PaletteTool::kZoom) {
    setCursor(Qt::CrossCursor);
    return;
  }
  if (is_canvas_locked()) {
    setCursor(Qt::ArrowCursor);
    return;
  }
  if (overlays_.palette_tool == PaletteTool::kAnnotation ||
      overlays_.palette_tool == PaletteTool::kArea) {
    setCursor(Qt::CrossCursor);
    return;
  }

  localroute::Id dummy_id = 0;
  bool dummy_bool = false;
  if (HitTestSelectedWireEndpoint(pos, &dummy_id, &dummy_bool) ||
      HitTestDanglingEndpoint(pos, &dummy_id)) {
    setCursor(canvas_cursors::HollowCircleCursor());
    return;
  }
  int resize_corner = 0;
  if (HitTestResizeHandle(pos, &dummy_id, &resize_corner)) {
    if (resize_corner == 4 || resize_corner == 5) {
      setCursor(Qt::SizeHorCursor);
    } else if (resize_corner == 6 || resize_corner == 7) {
      setCursor(Qt::SizeVerCursor);
    } else {
      setCursor((resize_corner == 0 || resize_corner == 3)
                    ? Qt::SizeFDiagCursor
                    : Qt::SizeBDiagCursor);
    }
    return;
  }
  const bool pin_valid =
      has_precomputed_hover && pre_pin
          ? pre_pin->valid
          : HitTestPin(pos, interaction_config_.port_hit_radius_px,
                       interaction_.wiring.click_connect_active)
                .valid;
  if (pin_valid) {
    setCursor(Qt::CrossCursor);
    return;
  }
  PinSide side;
  double frac = 0.5;
  if ((mods & Qt::AltModifier) &&
      HitTestSubsystemEdge(pos, &dummy_id, &side, &frac)) {
    setCursor(Qt::CrossCursor);
    return;
  }
  const bool dyn_hit =
      has_precomputed_hover
          ? (pre_dyn_plus != 0)
          : HitTestMultiInputDynamicEdge(pos, &dummy_id);
  if (dyn_hit) {
    setCursor(canvas_cursors::ArrowPlusBoxCursor());
    return;
  }
  const localroute::Id area_hit =
      has_precomputed_hover ? pre_area : HitTestAreaGrip(pos);
  if (area_hit != 0) {
    setCursor(Qt::SizeAllCursor);
    return;
  }
  const bool no_block_hit =
      has_precomputed_hover
          ? (pre_hover_block == 0)
          : (HitTestBlock(ScreenToWorld(pos)) ==
             std::numeric_limits<localroute::Id>::max());
  if (no_block_hit && HitTestMultiSelectionBoxEdge(pos)) {
    setCursor(Qt::SizeAllCursor);
    return;
  }
  if (zoom_ >= 0.25 && no_block_hit) {
    std::size_t seg_idx = 0;
    bool seg_vert = false;
    if (HitTestWireSegment(pos, &dummy_id, &seg_idx, &seg_vert)) {
      setCursor((mods & Qt::ControlModifier)
                    ? Qt::CrossCursor
                    : (seg_vert ? Qt::SizeHorCursor : Qt::SizeVerCursor));
      return;
    }
  }
  setCursor(Qt::ArrowCursor);
}

void CanvasWidget::mousePressEvent(QMouseEvent* event) {
  CancelCameraAnimation();
  if (interaction_.pointer.drag_kind != DragKind::kNone) return;
  if (overlays_.edit_time_popup && overlays_.edit_time_popup->isVisible())
    overlays_.edit_time_popup->hide();
  if (overlays_.port_value_popover &&
      overlays_.port_value_popover->isVisible()) {
    overlays_.port_value_popover->hide();
  }
  interaction_.pointer.last_mouse_pos = event->pos();
  interaction_.pointer.pointer_in_canvas = true;
  interaction_.pointer.drag_button = event->button();
  interaction_.pointer.right_drag_exceeded = false;
  interaction_.pointer.shift_at_press = event->modifiers() & Qt::ShiftModifier;
  interaction_.pointer.shift_click_toggle_pending = false;
  interaction_.pointer.shift_click_block = 0;
  interaction_.pointer.axis_lock = 0;
  interaction_.block_drag.duplicate = false;
  interaction_.block_drag.shift_disconnect_performed = false;
  interaction_.block_drag.shift_disconnected_conns.clear();
  interaction_.block_drag.shift_signal_visuals.clear();
  interaction_.block_drag.shift_dangling_signals.clear();

  // Layer 5 priority: Diagnostics HUD (close button, header drag, full-card shield).
  if (scene_.visual.hud_visible) {
    const QRectF hud_rect = HudRect();
    if (hud_rect.contains(event->pos())) {
      if (event->button() == Qt::LeftButton) {
        if (HudCloseRect(hud_rect).contains(event->pos())) {
          interaction_.pointer.space_gesture_consumed = true;
          space_hold_timer_.stop();
          SetHudVisible(false);
          event->accept();
          return;
        }
        if (HudHeaderRect(hud_rect).contains(event->pos())) {
          interaction_.pointer.drag_kind = DragKind::kHudDrag;
          active_gesture_.emplace<HudDragSession>(HudDragSession{
              QPointF(event->pos()) - hud_rect.topLeft(), hud_rect.topLeft(),
              scene_.visual.hud_has_custom_pos});
          interaction_.pointer.space_gesture_consumed = true;
          space_hold_timer_.stop();
          setCursor(Qt::ClosedHandCursor);
          event->accept();
          return;
        }
      }
      event->accept();
      return;
    }
  }

  // Layer 5 priority: Minimap close button & click/drag pan (blocks all buttons).
  if (ShouldShowMinimap()) {
    const QRectF map_rect = MinimapRect();
    if (map_rect.contains(event->pos())) {
      if (event->button() == Qt::LeftButton) {
        if (MinimapCloseRect(map_rect).contains(event->pos())) {
          interaction_.pointer.minimap_visible = false;
          interaction_.pointer.minimap_close_hovered = false;
          interaction_.pointer.space_gesture_consumed = true;
          space_hold_timer_.stop();
          SetMinimapMode(canvas::core::MinimapMode::kOff);
          update();
          event->accept();
          return;
        }
        interaction_.pointer.drag_kind = DragKind::kMinimapPan;
        interaction_.pointer.space_gesture_consumed = true;
        space_hold_timer_.stop();
        localroute::Rect bounds;
        double scale = 1.0;
        const QRectF map = MinimapInnerRect(map_rect, &bounds, &scale);
        const double wb_w = std::max(1.0, bounds.r - bounds.l);
        const double wb_h = std::max(1.0, bounds.b - bounds.t);
        const localroute::Rect vp_world = WorldViewportRect();
        const QRectF vp_map(
            map.left() + (vp_world.l - bounds.l) * scale,
            map.top() + (vp_world.t - bounds.t) * scale,
            std::max(8.0, (vp_world.r - vp_world.l) * scale),
            std::max(6.0, (vp_world.b - vp_world.t) * scale));
        const double nx =
            std::clamp((event->pos().x() - map.left()) / std::max(1.0, map.width()),
                       0.0, 1.0);
        const double ny =
            std::clamp((event->pos().y() - map.top()) / std::max(1.0, map.height()),
                       0.0, 1.0);
        const QPointF cursor_world(bounds.l + nx * wb_w, bounds.t + ny * wb_h);
        if (vp_map.contains(event->pos())) {
          const QPointF cur_center((vp_world.l + vp_world.r) * 0.5,
                                   (vp_world.t + vp_world.b) * 0.5);
          interaction_.pointer.minimap_pan_has_offset = true;
          interaction_.pointer.minimap_pan_grab_offset_world =
              cur_center - cursor_world;
        } else {
          interaction_.pointer.minimap_pan_has_offset = false;
          PanViewportCenterTo(cursor_world);
        }
      }
      event->accept();
      return;
    }
  }

  // Format Painter mode click handling.
  if (format_painter_active_ && event->button() == Qt::LeftButton) {
    const localroute::Id hit = HitTestBlock(ScreenToWorld(event->pos()));
    if (hit != std::numeric_limits<localroute::Id>::max()) {
      ApplyFormatPainterToBlock(hit);
    } else {
      ExitFormatPainter();
    }
    return;
  }

  // Palette non-pointer tool clicks (Zoom / Annotation / Area).
  if (event->button() == Qt::LeftButton &&
      overlays_.palette_tool != PaletteTool::kPointer) {
    if (overlays_.palette_tool == PaletteTool::kZoom) {
      interaction_.pointer.drag_kind = DragKind::kZoomBox;
      interaction_.pointer.drag_start_world = ScreenToWorld(event->pos());
      interaction_.pointer.drag_current_world =
          interaction_.pointer.drag_start_world;
      return;
    }
    if (overlays_.palette_tool == PaletteTool::kArea) {
      if (GuardCanvasLocked()) return;
      interaction_.pointer.drag_kind = DragKind::kCreateAreaBox;
      interaction_.pointer.drag_start_world = ScreenToWorld(event->pos());
      interaction_.pointer.drag_current_world =
          interaction_.pointer.drag_start_world;
      return;
    }
    if (overlays_.palette_tool == PaletteTool::kAnnotation) {
      if (GuardCanvasLocked()) return;
      const QPointF wp = ScreenToWorld(event->pos());
      if (!CheckIdCapacity(scene_.routing.next_annotation_id)) return;
      CanvasAnnotation a;
      a.id = scene_.routing.next_annotation_id++;
      a.kind = CanvasAnnotationKind::kNote;
      a.rect = {wp.x(), wp.y(), wp.x() + 180.0, wp.y() + 68.0};
      a.text = "Annotation";
      a.z_order = canvas_model_.NextZOrder();
      const localroute::Id aid = a.id;
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kModifyAnnotations;
      cmd.before_annotations = canvas_model_.annotations();
      canvas_model_.annotations().push_back(std::move(a));
      cmd.after_annotations = canvas_model_.annotations();
      PushEditPayload(std::move(cmd), QStringLiteral("Add Annotation"));
      overlays_.palette_tool = PaletteTool::kPointer;
      if (overlays_.editor_palette)
        overlays_.editor_palette->SetActiveTool(PaletteTool::kPointer);
      update();
      BeginInlineEdit(EditPayload::TextTarget::kAnnotationText, aid,
                      event->pos(), "Annotation", true);
      return;
    }
  }

  // Layer 5 priority: Signal Line Healing clickable pill.
  if (event->button() == Qt::LeftButton &&
      interaction_.pointer.active_healing_id != 0 &&
      interaction_.pointer.healing_prompt_screen_rect.contains(event->pos())) {
    if (GuardCanvasLocked()) return;
    (void)HealSignalPair(interaction_.pointer.active_healing_id);
    return;
  }

  if (interaction_.pointer.has_empty_box_cue &&
      event->button() == Qt::LeftButton) {
    interaction_.pointer.has_empty_box_cue = false;
    SyncActionBarOverlay();
    update();
  }
  if (overlays_.bus_element_picker &&
      overlays_.bus_element_picker->isVisible() &&
      !overlays_.bus_element_picker->geometry().contains(event->pos())) {
    overlays_.bus_element_picker->hide();
  }
  interaction_.selection.pressed_already_single_selected_block = false;
  interaction_.selection.pressed_single_block_id = 0;

  // Panning via Middle mouse or Space+Left.
  if (event->button() == Qt::MiddleButton ||
      (event->button() == Qt::LeftButton &&
       interaction_.pointer.space_pressed)) {
    if (interaction_.pointer.space_pressed) {
      interaction_.pointer.space_gesture_consumed = true;
      interaction_.pointer.minimap_visible = false;
      space_hold_timer_.stop();
      SetHintsMode(HintsMode::kPanAndZoom);
    }
    interaction_.pointer.drag_kind = DragKind::kPan;
    interaction_.pointer.pan_button = event->button();
    setCursor(Qt::ClosedHandCursor);
    return;
  }

  // Right mouse button: record press for Right-click menu vs Right-drag
  // clone/branch conflict resolution (Spec §7.2).
  if (event->button() == Qt::RightButton) {
    interaction_.pointer.right_press_screen = event->pos();
    interaction_.pointer.right_press_world = ScreenToWorld(event->pos());
    interaction_.pointer.right_target_block_id =
        HitTestBlock(interaction_.pointer.right_press_world);
    interaction_.pointer.right_target_conn_id = 0;
    if (interaction_.pointer.right_target_block_id ==
        std::numeric_limits<localroute::Id>::max()) {
      (void)HitTestWire(event->pos(),
                        &interaction_.pointer.right_target_conn_id);
    }
    interaction_.pointer.drag_kind = DragKind::kRightPress;
    return;
  }
  if (event->button() != Qt::LeftButton) return;

  // Badge hit test (Edit-Time Error/Warning, Breakpoints, Port Value popover).
  BadgeHitRect badge_hit;
  if (HitTestBadge(event->pos(), &badge_hit)) {
    if (badge_hit.kind == BadgeHitRect::Kind::kEditTime) {
      const CanvasBlockState* b = canvas_model_.FindBlock(badge_hit.object_id);
      if (b && overlays_.edit_time_popup) {
        overlays_.edit_time_popup->ShowForBlock(
            badge_hit.object_id, b->edit_time_error,
            b->edit_time_error ? QStringLiteral("Edit-Time Error")
                               : QStringLiteral("Edit-Time Warning"),
            b->edit_time_message.empty()
                ? QStringLiteral("Potential modeling diagnostic detected.")
                : QString::fromUtf8(b->edit_time_message.c_str()),
            event->pos(), rect());
        return;
      }
    } else if (badge_hit.kind == BadgeHitRect::Kind::kBreakpoint) {
      bp_highlight_conn_id_ = badge_hit.object_id;
      ShowBreakpointsDialog();
      return;
    } else if (badge_hit.kind == BadgeHitRect::Kind::kPortValue) {
      const CanvasSignalState* s = canvas_model_.FindSignal(badge_hit.object_id);
      if (s && overlays_.port_value_popover) {
        overlays_.port_value_popover->ShowSignal(
            badge_hit.object_id,
            s->name.empty() ? QString("Signal #%1").arg(badge_hit.object_id)
                            : QString::fromUtf8(s->name.c_str()),
            QString::fromUtf8(s->value_text.c_str()), s->bus_leaf_values,
            event->pos(), rect(), s->selected_bus_leaves,
            s->show_only_selected_leaves);
        return;
      }
    }
  }

  // Click-to-connect or Branch Gesture #4 (selected wire -> click blue '>').
  if (!is_canvas_locked() && interaction_.wiring.click_connect_active) {
    if (interaction_.wiring.click_connect_dangling_id == 0) {
      localroute::Id target_did = 0;
      if (HitTestDanglingEndpoint(event->pos(), &target_did) &&
          ConnectDanglingToPin(target_did,
                               interaction_.wiring.click_connect_src)) {
        if (!(event->modifiers() & Qt::ShiftModifier)) {
          CancelPortClickConnect();
        } else {
          interaction_.wiring.compatible_port_targets =
              CollectCompatiblePortTargets(
                  interaction_.wiring.click_connect_src);
          interaction_.wiring.compatible_dangling_targets =
              CollectCompatibleDanglingTargets(
                  interaction_.wiring.click_connect_src);
          update();
        }
        return;
      }
    }
    PinHit target =
        HitTestPin(event->pos(), interaction_config_.port_hit_radius_px, true);
    if (ShouldSkipOppositeBusbarPin(interaction_.wiring.click_connect_src,
                                    target)) {
      target = PinHit{};
    }
    if (target.valid &&
        ArePinsCompatible(interaction_.wiring.click_connect_src, target)) {
      if (interaction_.wiring.click_connect_dangling_id != 0) {
        (void)ConnectDanglingToPin(
            interaction_.wiring.click_connect_dangling_id, target);
        CancelPortClickConnect();
        return;
      }
      const PinHit a = interaction_.wiring.click_connect_src;
      const PinHit b = target;
      const auto& blocks = ActiveView().all_blocks();
      const auto bit_a = blocks.find(a.block_id);
      if (bit_a != blocks.end()) {
        bool a_is_in = false;
        for (const auto& p : bit_a->second.pins) {
          if (p.id == a.pin_id) {
            a_is_in = IsInputPinSide(ClassifyPinSide(p));
            break;
          }
        }
        if (a_is_in) AddWire(b.block_id, b.pin_id, a.block_id, a.pin_id);
        else AddWire(a.block_id, a.pin_id, b.block_id, b.pin_id);
      }
      if (!(event->modifiers() & Qt::ShiftModifier)) {
        CancelPortClickConnect();
      } else {
        interaction_.wiring.compatible_port_targets =
            CollectCompatiblePortTargets(interaction_.wiring.click_connect_src);
        interaction_.wiring.compatible_dangling_targets =
            CollectCompatibleDanglingTargets(
                interaction_.wiring.click_connect_src);
        update();
      }
      return;
    }
    const BusbarAttachTarget busbar_target = HitTestBusbarAttachTarget(
        event->pos(), interaction_.wiring.click_connect_src);
    if (busbar_target.valid) {
      if (interaction_.wiring.click_connect_dangling_id != 0) {
        (void)ConnectDanglingToBusbar(
            interaction_.wiring.click_connect_dangling_id, busbar_target);
        CancelPortClickConnect();
        return;
      }
      (void)ConnectPinToBusbarDynamicPort(
          interaction_.wiring.click_connect_src.block_id,
          interaction_.wiring.click_connect_src.pin_id, busbar_target);
      if (!(event->modifiers() & Qt::ShiftModifier)) {
        CancelPortClickConnect();
      } else {
        interaction_.wiring.compatible_port_targets =
            CollectCompatiblePortTargets(interaction_.wiring.click_connect_src);
        interaction_.wiring.compatible_dangling_targets =
            CollectCompatibleDanglingTargets(
                interaction_.wiring.click_connect_src);
        update();
      }
      return;
    }
    CancelPortClickConnect();
  }
  // Layer 5 priority: Corner Resize Handles (ONLY 4 corners, zero 1D edge resize).
  localroute::Id resize_id = 0;
  int resize_corner = 0;
  if (HitTestResizeHandle(event->pos(), &resize_id, &resize_corner)) {
    const auto& view = ActiveView();
    ResizeBlockSession session;
    session.block_id = resize_id;
    session.corner = resize_corner;
    session.initial_rect = view.block(resize_id).rect;
    session.initial_pins = view.block(resize_id).pins;
    for (localroute::Id cid : view.adjacent_conns(resize_id)) {
      const auto route = view.all_routes().find(cid);
      if (route != view.all_routes().end()) {
        session.before_routes.emplace_back(cid, route->second);
      }
    }
    active_gesture_.emplace<ResizeBlockSession>(std::move(session));
    ClearAllSelectionSets();
    interaction_.selection.blocks.insert(resize_id);
    SetReferenceBlock(resize_id);
    interaction_.pointer.drag_kind = DragKind::kResizeBlock;
    SetHintsMode(HintsMode::kResize);
    if (resize_corner == 4 || resize_corner == 5) {
      setCursor(Qt::SizeHorCursor);
    } else if (resize_corner == 6 || resize_corner == 7) {
      setCursor(Qt::SizeVerCursor);
    } else {
      setCursor((resize_corner == 0 || resize_corner == 3)
                    ? Qt::SizeFDiagCursor
                    : Qt::SizeBDiagCursor);
    }
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  // Layer 5 priority: Selected wire endpoint blue reattach handles.
  localroute::Id reattach_cid = 0;
  bool reattach_start = false;
  if (!is_canvas_locked() &&
      HitTestSelectedWireEndpoint(event->pos(), &reattach_cid,
                                  &reattach_start)) {
    const auto& view = ActiveView();
    const auto cit = view.all_conns().find(reattach_cid);
    if (cit != view.all_conns().end()) {
      const localroute::Id anchor_blk =
          reattach_start ? cit->second.dst : cit->second.src;
      const localroute::Id anchor_pin =
          reattach_start ? cit->second.dp : cit->second.sp;
      const auto anchor_pos = PinPos(view.block(anchor_blk), anchor_pin);
      active_gesture_.emplace<ReattachEndpointSession>(
          ReattachEndpointSession{cit->second,
                                  reattach_start,
                                  {true, anchor_blk, anchor_pin, anchor_pos},
                                  event->pos()});
      interaction_.wiring.hover_pin = {};
      interaction_.wiring.hover_busbar_target = {};
      interaction_.pointer.drag_start_world =
          QPointF(anchor_pos.x, anchor_pos.y);
      interaction_.pointer.drag_current_world = ScreenToWorld(event->pos());
      interaction_.pointer.drag_kind = DragKind::kReattachEndpoint;
      setCursor(canvas_cursors::HollowCircleCursor());
      update();
      return;
    }
  }

  // Layer 5 priority: Dangling signal free-end circle drag / click-connect.
  // Yield to an overlapping real block pin unless the dangling signal is already selected.
  localroute::Id hit_dangling_ep = 0;
  if (!is_canvas_locked() &&
      HitTestDanglingEndpoint(event->pos(), &hit_dangling_ep) &&
      (interaction_.selection.dangling_ids.count(hit_dangling_ep) != 0 ||
       !HitTestPin(event->pos(), interaction_config_.port_hit_radius_px)
            .valid)) {
    for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
      if (d.id != hit_dangling_ep) continue;
      const PinHit anchor = DanglingAttachedPinHit(d);
      if (anchor.valid) {
        interaction_.selection.blocks.clear();
        interaction_.selection.highlighted_conns.clear();
        interaction_.selection.annotations.clear();
        interaction_.selection.area_ids.clear();
        interaction_.selection.selected_area_id = 0;
        interaction_.selection.dangling_ids.clear();
        interaction_.selection.dangling_ids.insert(hit_dangling_ep);
        interaction_.wiring.drag_dangling_id = hit_dangling_ep;
        interaction_.wiring.drag_dangling_press_screen = event->pos();
        interaction_.wiring.wire_src = anchor;
        interaction_.pointer.drag_start_world =
            QPointF(anchor.world_pos.x, anchor.world_pos.y);
        const localroute::Point free_end = DanglingFreeEndWorldPos(d);
        interaction_.pointer.drag_current_world =
            QPointF(free_end.x, free_end.y);
        interaction_.wiring.compatible_port_targets =
            CollectCompatiblePortTargets(anchor);
        interaction_.pointer.drag_kind = DragKind::kDragDanglingEndpoint;
        setCursor(canvas_cursors::HollowCircleCursor());
        SyncActionBarOverlay();
        update();
        emit SelectionChanged();
        return;
      }
      break;
    }
  }

  // Branch Gesture #4: selected control wire -> click compatible unconnected blue '>'.
  // Physical wires require dragging from a port (or Ctrl+Click) so wiring
  // subsequent components onto a busbar is not hijacked by the previously selected wire.
  localroute::Id sel_cid = 0;
  if (!is_canvas_locked() && AreHighlightedConnsSingleNet(&sel_cid)) {
    const CanvasSignalState* sel_sig = canvas_model_.FindSignal(sel_cid);
    const bool is_phys_sig =
        sel_sig && sel_sig->type == SignalType::kPhysical;
    const PinHit target = HitTestPin(
        event->pos(), interaction_config_.port_hit_radius_px, false);
    const auto cit = ActiveView().all_conns().find(sel_cid);
    if (!is_phys_sig && target.valid && cit != ActiveView().all_conns().end()) {
      const PinHit wire_origin{
          true, cit->second.src, cit->second.sp,
          PinPos(ActiveView().block(cit->second.src), cit->second.sp)};
      if (ArePinsCompatible(wire_origin, target)) {
        AddWire(cit->second.src, cit->second.sp, target.block_id,
                target.pin_id);
        return;
      }
    }
  }

  HandleMousePressPrimaryCanvas(event);
}
