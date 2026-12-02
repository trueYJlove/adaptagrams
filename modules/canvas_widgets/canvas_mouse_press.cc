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

using namespace canvas_geometry;

void CanvasWidget::wheelEvent(QWheelEvent* event) {
  CancelCameraAnimation();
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
    ZoomAt(event->pos(),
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
  if (format_painter_active_) {
    setCursor(canvas_cursors::PaintbrushCursor());
    return;
  }
  if (space_pressed_) {
    setCursor(Qt::OpenHandCursor);
    return;
  }
  if (palette_tool_ == PaletteTool::kZoom ||
      palette_tool_ == PaletteTool::kAnnotation ||
      palette_tool_ == PaletteTool::kArea) {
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
    setCursor((resize_corner == 0 || resize_corner == 3) ? Qt::SizeFDiagCursor
                                                         : Qt::SizeBDiagCursor);
    return;
  }
  const bool pin_valid =
      has_precomputed_hover && pre_pin
          ? pre_pin->valid
          : HitTestPin(pos, interaction_config_.port_hit_radius_px).valid;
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
  if (drag_kind_ != DragKind::kNone) return;
  if (edit_time_popup_ && edit_time_popup_->isVisible()) edit_time_popup_->hide();
  if (port_value_popover_ && port_value_popover_->isVisible()) {
    port_value_popover_->hide();
  }
  last_mouse_pos_ = event->pos();
  drag_button_ = event->button();
  right_drag_exceeded_ = false;
  shift_at_press_ = event->modifiers() & Qt::ShiftModifier;
  shift_click_toggle_pending_ = false;
  shift_click_block_ = 0;
  axis_lock_ = 0;
  drag_duplicate_ = false;
  shift_disconnect_performed_ = false;
  shift_disconnected_conns_.clear();
  shift_signal_visuals_.clear();
  shift_dangling_signals_.clear();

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
      palette_tool_ != PaletteTool::kPointer) {
    if (palette_tool_ == PaletteTool::kZoom) {
      drag_kind_ = DragKind::kZoomBox;
      drag_start_world_ = ScreenToWorld(event->pos());
      drag_current_world_ = drag_start_world_;
      return;
    }
    if (palette_tool_ == PaletteTool::kArea) {
      drag_kind_ = DragKind::kCreateAreaBox;
      drag_start_world_ = ScreenToWorld(event->pos());
      drag_current_world_ = drag_start_world_;
      return;
    }
    if (palette_tool_ == PaletteTool::kAnnotation) {
      const QPointF wp = ScreenToWorld(event->pos());
      CanvasAnnotation a;
      a.id = next_annotation_id_++;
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
      palette_tool_ = PaletteTool::kPointer;
      if (editor_palette_) editor_palette_->SetActiveTool(PaletteTool::kPointer);
      update();
      BeginInlineEdit(EditPayload::TextTarget::kAnnotationText, aid,
                      event->pos(), "Annotation", true);
      return;
    }
  }

  // Layer 5 priority: Signal Line Healing clickable pill.
  if (event->button() == Qt::LeftButton && active_healing_id_ != 0 &&
      healing_prompt_screen_rect_.contains(event->pos())) {
    (void)HealSignalPair(active_healing_id_);
    return;
  }

  // Layer 5 priority: EmptyBoxCue clickable pill.
  if (event->button() == Qt::LeftButton && has_empty_box_cue_ &&
      empty_box_cue_screen_rect_.contains(event->pos())) {
    const bool create_subsystem =
        event->pos().x() < empty_box_cue_screen_rect_.center().x();
    has_empty_box_cue_ = false;
    if (create_subsystem) {
      BlockTemplate subsystem;
      subsystem.name = QStringLiteral("Subsystem");
      subsystem.block_name = subsystem.name;
      subsystem.width = 120.0;
      subsystem.height = 72.0;
      subsystem.left_pins = 1;
      subsystem.right_pins = 1;
      subsystem.shape = BlockShape::kSubsystem;
      AddBlockFromTemplate(
          subsystem,
          QPointF((empty_box_world_rect_.l + empty_box_world_rect_.r) * 0.5,
                  (empty_box_world_rect_.t + empty_box_world_rect_.b) * 0.5));
    } else {
      CanvasAnnotation area;
      area.id = next_annotation_id_++;
      area.kind = CanvasAnnotationKind::kArea;
      area.rect = {empty_box_world_rect_.l, empty_box_world_rect_.t,
                   std::max(empty_box_world_rect_.l + 40.0,
                            empty_box_world_rect_.r),
                   std::max(empty_box_world_rect_.t + 32.0,
                            empty_box_world_rect_.b)};
      area.text = "Area";
      area.z_order = canvas_model_.NextZOrder();
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kModifyAnnotations;
      cmd.before_annotations = canvas_model_.annotations();
      canvas_model_.annotations().push_back(std::move(area));
      cmd.after_annotations = canvas_model_.annotations();
      PushEditPayload(std::move(cmd), QStringLiteral("Create Area"));
      update();
    }
    return;
  }
  if (has_empty_box_cue_ && event->button() == Qt::LeftButton) {
    has_empty_box_cue_ = false;
  }
  if (bus_element_picker_ && bus_element_picker_->isVisible() &&
      !bus_element_picker_->geometry().contains(event->pos())) {
    bus_element_picker_->hide();
  }
  pressed_already_single_selected_block_ = false;
  pressed_single_block_id_ = 0;

  // Layer 5: Minimap click/drag.
  if (event->button() == Qt::LeftButton && minimap_visible_ &&
      MinimapRect().contains(event->pos())) {
    drag_kind_ = DragKind::kMinimapPan;
    space_gesture_consumed_ = true;
    const QRectF raw_map = MinimapRect().adjusted(8.0, 8.0, -8.0, -8.0);
    const double wb_w = std::max(1.0, world_bounds_.r - world_bounds_.l);
    const double wb_h = std::max(1.0, world_bounds_.b - world_bounds_.t);
    const double scale = std::min(raw_map.width() / wb_w,
                                  raw_map.height() / wb_h);
    const QRectF map(raw_map.center().x() - wb_w * scale * 0.5,
                     raw_map.center().y() - wb_h * scale * 0.5,
                     wb_w * scale, wb_h * scale);
    const localroute::Rect vp_world = WorldViewportRect();
    const QRectF vp_map(
        map.left() + (vp_world.l - world_bounds_.l) * scale,
        map.top() + (vp_world.t - world_bounds_.t) * scale,
        std::max(8.0, (vp_world.r - vp_world.l) * scale),
        std::max(6.0, (vp_world.b - vp_world.t) * scale));
    const double nx =
        std::clamp((event->pos().x() - map.left()) / std::max(1.0, map.width()),
                   0.0, 1.0);
    const double ny =
        std::clamp((event->pos().y() - map.top()) / std::max(1.0, map.height()),
                   0.0, 1.0);
    const QPointF cursor_world(world_bounds_.l + nx * wb_w,
                               world_bounds_.t + ny * wb_h);
    if (vp_map.contains(event->pos())) {
      const QPointF cur_center((vp_world.l + vp_world.r) * 0.5,
                               (vp_world.t + vp_world.b) * 0.5);
      minimap_pan_has_offset_ = true;
      minimap_pan_grab_offset_world_ = cur_center - cursor_world;
    } else {
      minimap_pan_has_offset_ = false;
      PanViewportCenterTo(cursor_world);
    }
    return;
  }

  // Panning via Middle mouse or Space+Left.
  if (event->button() == Qt::MiddleButton ||
      (event->button() == Qt::LeftButton && space_pressed_)) {
    if (space_pressed_) {
      space_gesture_consumed_ = true;
      minimap_visible_ = false;
      space_hold_timer_.stop();
      SetHintsMode(HintsMode::kPanAndZoom);
    }
    drag_kind_ = DragKind::kPan;
    pan_button_ = event->button();
    setCursor(Qt::ClosedHandCursor);
    return;
  }

  // Right mouse button: record press for Right-click menu vs Right-drag
  // clone/branch conflict resolution (Spec §7.2).
  if (event->button() == Qt::RightButton) {
    right_press_screen_ = event->pos();
    right_press_world_ = ScreenToWorld(event->pos());
    right_target_block_id_ = HitTestBlock(right_press_world_);
    right_target_conn_id_ = 0;
    if (right_target_block_id_ == std::numeric_limits<localroute::Id>::max()) {
      (void)HitTestWire(event->pos(), &right_target_conn_id_);
    }
    drag_kind_ = DragKind::kRightPress;
    return;
  }
  if (event->button() != Qt::LeftButton) return;

  // Badge hit test (Edit-Time Error/Warning, Breakpoints, Port Value popover).
  BadgeHitRect badge_hit;
  if (HitTestBadge(event->pos(), &badge_hit)) {
    if (badge_hit.kind == BadgeHitRect::Kind::kEditTime) {
      const CanvasBlockState* b = canvas_model_.FindBlock(badge_hit.object_id);
      if (b && edit_time_popup_) {
        edit_time_popup_->ShowForBlock(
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
      if (s && port_value_popover_) {
        port_value_popover_->ShowSignal(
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
  if (click_connect_active_) {
    const PinHit target =
        HitTestPin(event->pos(), interaction_config_.port_hit_radius_px);
    if (target.valid && ArePinsCompatible(click_connect_src_, target)) {
      const PinHit a = click_connect_src_;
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
        compatible_port_targets_ =
            CollectCompatiblePortTargets(click_connect_src_);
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
    resize_block_id_ = resize_id;
    resize_corner_ = resize_corner;
    resize_initial_rect_ = view.block(resize_id).rect;
    resize_initial_pins_ = view.block(resize_id).pins;
    resize_before_routes_.clear();
    for (localroute::Id cid : view.adjacent_conns(resize_id)) {
      const auto route = view.all_routes().find(cid);
      if (route != view.all_routes().end()) {
        resize_before_routes_.emplace_back(cid, route->second);
      }
    }
    selected_blocks_.clear();
    selected_blocks_.insert(resize_id);
    reference_block_id_ = resize_id;
    drag_kind_ = DragKind::kResizeBlock;
    preserve_align_blocks_.clear();
    preserve_align_conns_.clear();
    preserve_align_chain_ = canvas::core::PreserveAlignmentChain{};
    preserve_align_computed_ = false;
    if (!space_pressed_) {
      ComputePreserveAlignmentBaseline(resize_id);
      std::unordered_set<localroute::Id> seen_resize_conns;
      for (const auto& kv : resize_before_routes_) {
        seen_resize_conns.insert(kv.first);
      }
      for (const auto& kv : preserve_align_blocks_) {
        for (localroute::Id cid : view.adjacent_conns(kv.first)) {
          if (!seen_resize_conns.insert(cid).second) continue;
          const auto route = view.all_routes().find(cid);
          if (route != view.all_routes().end()) {
            resize_before_routes_.emplace_back(cid, route->second);
          }
        }
      }
    }
    SetHintsMode(HintsMode::kResize);
    setCursor((resize_corner == 0 || resize_corner == 3) ? Qt::SizeFDiagCursor
                                                         : Qt::SizeBDiagCursor);
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  // Layer 5 priority: Selected wire endpoint blue reattach handles.
  localroute::Id reattach_cid = 0;
  bool reattach_start = false;
  if (HitTestSelectedWireEndpoint(event->pos(), &reattach_cid, &reattach_start)) {
    const auto& view = ActiveView();
    const auto cit = view.all_conns().find(reattach_cid);
    if (cit != view.all_conns().end()) {
      drag_seg_conn_id_ = reattach_cid;
      reattach_is_start_ = reattach_start;
      const localroute::Id anchor_blk =
          reattach_start ? cit->second.dst : cit->second.src;
      const localroute::Id anchor_pin =
          reattach_start ? cit->second.dp : cit->second.sp;
      wire_src_ = {true, anchor_blk, anchor_pin,
                   PinPos(view.block(anchor_blk), anchor_pin)};
      drag_start_world_ = QPointF(wire_src_.world_pos.x, wire_src_.world_pos.y);
      drag_current_world_ = ScreenToWorld(event->pos());
      drag_kind_ = DragKind::kReattachEndpoint;
      setCursor(canvas_cursors::HollowCircleCursor());
      update();
      return;
    }
  }

  // Branch Gesture #4: selected wire -> click compatible unconnected blue '>'.
  if (highlighted_conns_.size() == 1) {
    const PinHit target =
        HitTestPin(event->pos(), interaction_config_.port_hit_radius_px);
    const localroute::Id sel_cid = *highlighted_conns_.begin();
    const auto cit = ActiveView().all_conns().find(sel_cid);
    if (target.valid && cit != ActiveView().all_conns().end()) {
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
