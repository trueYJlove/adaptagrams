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

void CanvasWidget::focusOutEvent(QFocusEvent* event) {
  space_hold_timer_.stop();
  edge_scroll_timer_.stop();
  space_pressed_ = false;
  space_gesture_consumed_ = false;
  minimap_visible_ = false;
  minimap_close_hovered_ = false;
  hud_close_hovered_ = false;
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  pan_button_ = Qt::NoButton;
  setCursor(Qt::ArrowCursor);
  update();
  QWidget::focusOutEvent(event);
}

void CanvasWidget::leaveEvent(QEvent* event) {
  bool need_update = false;
  if (hover_block_id_ != 0 || hover_name_revealed_block_id_ != 0) {
    hover_block_id_ = 0;
    hover_name_revealed_block_id_ = 0;
    hover_name_timer_.stop();
    need_update = true;
  }
  if (pointer_in_canvas_) {
    pointer_in_canvas_ = false;
    need_update = true;
  }
  if (minimap_close_hovered_) {
    minimap_close_hovered_ = false;
    need_update = true;
  }
  if (hud_close_hovered_) {
    hud_close_hovered_ = false;
    need_update = true;
  }
  if (need_update) {
    update();
  }
  QWidget::leaveEvent(event);
}

void CanvasWidget::resizeEvent(QResizeEvent* event) {
  QWidget::resizeEvent(event);
  ApplyPendingInitialCenter(/*clear_flag=*/isVisible());
  LayoutOverlayWidgets();
  UpdateViewportPriority();
}

void CanvasWidget::showEvent(QShowEvent* event) {
  QWidget::showEvent(event);
  SyncObservedWindowAndDpr();
  ApplyPendingInitialCenter(/*clear_flag=*/true);
  LayoutOverlayWidgets();
}

void CanvasWidget::moveEvent(QMoveEvent* event) {
  QWidget::moveEvent(event);
  SyncObservedWindowAndDpr();
}

void CanvasWidget::dragEnterEvent(QDragEnterEvent* event) {
  if (event->mimeData()->hasFormat(
          QStringLiteral("application/x-localroute-zoom-tool"))) {
    event->acceptProposedAction();
    return;
  }
  if (event->mimeData()->hasFormat(kBlockTemplateMime)) {
    if (IsSimulationEditLocked()) {
      has_drop_ghost_ = false;
      update();
      event->ignore();
      return;
    }
    BlockTemplate tmpl;
    if (DecodeBlockTemplate(event->mimeData()->data(kBlockTemplateMime),
                            &tmpl)) {
      drop_ghost_tmpl_ = tmpl;
      drop_ghost_world_ = ScreenToWorld(event->pos());
      has_drop_ghost_ = true;
      event->acceptProposedAction();
      update();
      return;
    }
  }
  event->ignore();
}

void CanvasWidget::dragMoveEvent(QDragMoveEvent* event) {
  if (event->mimeData()->hasFormat(
          QStringLiteral("application/x-localroute-zoom-tool"))) {
    event->acceptProposedAction();
    return;
  }
  if (event->mimeData()->hasFormat(kBlockTemplateMime)) {
    if (IsSimulationEditLocked()) {
      has_drop_ghost_ = false;
      update();
      event->ignore();
      return;
    }
    drop_ghost_world_ = ScreenToWorld(event->pos());
    has_drop_ghost_ = true;
    event->acceptProposedAction();
    update();
    return;
  }
  event->ignore();
}

void CanvasWidget::dragLeaveEvent(QDragLeaveEvent* /*event*/) {
  has_drop_ghost_ = false;
  update();
}

void CanvasWidget::dropEvent(QDropEvent* event) {
  has_drop_ghost_ = false;
  if (event->mimeData()->hasFormat(kBlockTemplateMime) &&
      GuardSimulationEditLocked()) {
    event->ignore();
    return;
  }
  if (event->mimeData()->hasFormat(
          QStringLiteral("application/x-localroute-zoom-tool"))) {
    const QPointF drop_world = ScreenToWorld(event->pos());
    const localroute::Id hit_blk = HitTestBlock(drop_world);
    if (hit_blk != std::numeric_limits<localroute::Id>::max()) {
      ZoomToBlock(hit_blk);
    } else {
      zoom_ = std::clamp(zoom_ * 1.5, interaction_config_.minimum_zoom,
                         interaction_config_.maximum_zoom);
      pan_offset_ =
          QPointF(width() * 0.5 - drop_world.x() * zoom_,
                  height() * 0.5 - drop_world.y() * zoom_);
      UpdateViewportPriority();
      SyncActionBarOverlay();
      update();
      emit StatusChanged();
    }
    palette_tool_ = PaletteTool::kPointer;
    if (editor_palette_) editor_palette_->SetActiveTool(PaletteTool::kPointer);
    setCursor(Qt::ArrowCursor);
    event->acceptProposedAction();
    return;
  }
  if (event->mimeData()->hasFormat(kBlockTemplateMime)) {
    if (IsSimulationEditLocked()) {
      has_drop_ghost_ = false;
      update();
      event->ignore();
      return;
    }
    BlockTemplate tmpl;
    if (DecodeBlockTemplate(event->mimeData()->data(kBlockTemplateMime),
                            &tmpl)) {
      const QPointF drop_world = ScreenToWorld(event->pos());
      undo_stack_->beginMacro(QStringLiteral("Drop Block"));
      const localroute::Id new_id = AddBlockFromTemplate(tmpl, drop_world);
      if (new_id != 0) {
        const auto& view = ActiveView();
        const auto bit = view.all_blocks().find(new_id);
        if (bit != view.all_blocks().end()) {
          drag_initial_rects_.clear();
          drag_initial_rects_.emplace(new_id, bit->second.rect);
          UpdateSplitAndPreconnectPreview(bit->second.rect);
          drag_initial_rects_.clear();
          if (split_preview_.active) {
            EditPayload split_cmd;
            split_cmd.kind = EditPayload::Kind::kMoveBlocks;
            if (CommitSplitOnWireIfActive(new_id, &split_cmd)) {
              PushEditPayload(std::move(split_cmd),
                              QStringLiteral("Drop Block on Wire"));
              RefreshWorldBounds();
              RefreshAfterIncrementalEdit();
            }
          }
          preconnect_preview_ = PreconnectPreview{};
        }
      }
      undo_stack_->endMacro();
      setFocus();
      event->acceptProposedAction();
      return;
    }
  }
  event->ignore();
  update();
}

void CanvasWidget::contextMenuEvent(QContextMenuEvent* event) {
  if ((hud_visible_ && HudRect().contains(event->pos())) ||
      (ShouldShowMinimap() && MinimapRect().contains(event->pos()))) {
    event->accept();
    return;
  }
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  ++context_menu_trigger_count_;
  if (suppress_context_menu_popup_for_test_) {
    event->accept();
    return;
  }
  const QPointF world_pos = ScreenToWorld(event->pos());
  const localroute::Id hit_blk = HitTestBlock(world_pos);

  // 1) Block Context Menu (Single vs Multi-select).
  if (hit_blk != std::numeric_limits<localroute::Id>::max()) {
    if (!selected_blocks_.count(hit_blk)) {
      selected_blocks_.clear();
      selected_blocks_.insert(hit_blk);
      highlighted_conns_.clear();
      selected_dangling_ids_.clear();
      selected_annotations_.clear();
      selected_area_ids_.clear();
      selected_area_id_ = 0;
      has_last_signal_click_ = false;
      last_signal_click_conn_id_ = 0;
    }
    reference_block_id_ = hit_blk;
    UpdateViewportPriority();
    SyncActionBarOverlay();
    emit SelectionChanged();
    update();

    QMenu menu(this);
    if (selected_blocks_.size() > 1) {
      QAction* create_sub = menu.addAction("Create Subsystem from Selection (Ctrl+G)");
      QAction* create_area = menu.addAction("Create Area");
      QAction* set_ref = menu.addAction("Set as Reference Object");
      menu.addSeparator();
      QMenu* align_menu = menu.addMenu("Align / Distribute / Match Size");
      QAction* al = align_menu->addAction("Align Left");
      QAction* ac = align_menu->addAction("Align Center");
      QAction* ar = align_menu->addAction("Align Right");
      QAction* at = align_menu->addAction("Align Top");
      QAction* am = align_menu->addAction("Align Middle");
      QAction* ab = align_menu->addAction("Align Bottom");
      align_menu->addSeparator();
      QAction* dh = align_menu->addAction("Distribute Horizontally");
      QAction* dv = align_menu->addAction("Distribute Vertically");
      dh->setEnabled(selected_blocks_.size() > 2);
      dv->setEnabled(selected_blocks_.size() > 2);
      align_menu->addSeparator();
      QAction* mb = align_menu->addAction("Match Size (Width & Height)");
      QAction* fit_c = align_menu->addAction("Fit Blocks to Content");
      QAction* auto_rt = menu.addAction("Auto-route Lines");
      menu.addSeparator();
      QAction* comm_out = menu.addAction("Comment Out (Ctrl+Shift+X)");
      QAction* comm_thru = menu.addAction("Comment Through (Ctrl+Shift+Y)");
      menu.addSeparator();
      QAction* del = menu.addAction("Delete Selection (Del)");
      if (IsSimulationEditLocked()) {
        for (QAction* act : {create_sub, create_area, fit_c, auto_rt,
                             comm_out, comm_thru, del}) {
          act->setEnabled(false);
        }
        align_menu->setEnabled(false);
      }

      QAction* chosen = menu.exec(event->globalPos());
      if (chosen == create_sub) CreateSubsystemFromSelection();
      else if (chosen == create_area) CreateAreaFromSelection();
      else if (chosen == set_ref) { reference_block_id_ = hit_blk; update(); }
      else if (chosen == al) AlignSelection(0);
      else if (chosen == ac) AlignSelection(1);
      else if (chosen == ar) AlignSelection(2);
      else if (chosen == at) AlignSelection(3);
      else if (chosen == am) AlignSelection(4);
      else if (chosen == ab) AlignSelection(5);
      else if (chosen == dh) DistributeSelection(true);
      else if (chosen == dv) DistributeSelection(false);
      else if (chosen == mb) MatchSizeSelection(true, true);
      else if (chosen == fit_c) FitSelectedBlocksToContent();
      else if (chosen == auto_rt) AutoRouteSelection();
      else if (chosen == comm_out) ToggleCommentOutSelection();
      else if (chosen == comm_thru) ToggleCommentThroughSelection();
      else if (chosen == del) DeleteSelection();
      return;
    }

    localroute::Id bid = 0;
    int l = 0, r = 0, t = 0, b = 0;
    GetSelectedBlockPorts(&bid, &l, &r, &t, &b);
    const CanvasBlockState* block_state = canvas_model_.FindBlock(hit_blk);

    QAction* enter_sub = nullptr;
    QAction* under_mask = nullptr;
    QMenu* pl_menu = nullptr;
    QAction* pl_icon = nullptr;
    QAction* pl_blk = nullptr;
    QAction* pl_sig = nullptr;
    QAction* pl_none = nullptr;
    QAction* bus_pick = nullptr;
    QAction* tear_paired = nullptr;
    if (block_state && (block_state->shape == BlockShape::kSubsystem ||
                        block_state->shape == BlockShape::kModelReference)) {
      enter_sub = menu.addAction("Open Subsystem");
      under_mask = menu.addAction("Look Under Mask (Ctrl+U)");
      pl_menu = menu.addMenu("Show Port Labels");
      pl_icon = pl_menu->addAction("FromPortIcon");
      pl_blk = pl_menu->addAction("FromPortBlockName");
      pl_sig = pl_menu->addAction("SignalName");
      pl_none = pl_menu->addAction("none");
      menu.addSeparator();
    }
    if (block_state && block_state->kind == BlockKind::kBusSelector) {
      bus_pick = menu.addAction("Select Bus Element...");
    }
    if (block_state && (block_state->shape == BlockShape::kGoto ||
                        block_state->shape == BlockShape::kFrom)) {
      tear_paired = menu.addAction(
          block_state->shape == BlockShape::kGoto
              ? "Create Paired From"
              : "Create Paired Goto");
    }
    QAction* cut_act = menu.addAction("Cut (Ctrl+X)");
    QAction* copy_act = menu.addAction("Copy (Ctrl+C)");
    QAction* del_blk = menu.addAction("Delete (Del)");
    menu.addSeparator();
    QAction* edit_param = menu.addAction("Block Parameters... (Alt+Enter)");
    QAction* fit_c = menu.addAction("Fit to Content");
    QMenu* rot_menu = menu.addMenu("Rotate & Flip");
    QAction* rot_cw = rot_menu->addAction("Rotate Clockwise (Ctrl+R)");
    QAction* rot_ccw = rot_menu->addAction("Rotate Counterclockwise (Ctrl+Shift+R)");
    QAction* flip_h = rot_menu->addAction("Flip Block (Ctrl+I)");
    QMenu* fmt_menu = menu.addMenu("Format");
    QAction* fmt_fg = fmt_menu->addAction("Foreground Color...");
    QAction* fmt_bg = fmt_menu->addAction("Background Color...");
    QAction* fmt_sh = fmt_menu->addAction("Toggle Deep Shadow");
    QMenu* name_menu = fmt_menu->addMenu(QStringLiteral("Block Name"));
    QAction* name_auto = name_menu->addAction(QStringLiteral("Auto"));
    QAction* name_on = name_menu->addAction(QStringLiteral("Name On"));
    QAction* name_off = name_menu->addAction(QStringLiteral("Name Off"));
    for (QAction* na : {name_auto, name_on, name_off}) {
      na->setCheckable(true);
    }
    if (block_state && block_state->force_show_name) {
      name_on->setChecked(true);
    } else if (block_state && block_state->force_hide_name) {
      name_off->setChecked(true);
    } else {
      name_auto->setChecked(true);
    }
    QAction* fmt_flip_name = fmt_menu->addAction("Flip Name Position");
    QAction* fmt_copy = fmt_menu->addAction("Copy Formatting (Paintbrush)");
    QAction* comm_out = menu.addAction("Comment Out (Ctrl+Shift+X)");
    QAction* comm_thru = menu.addAction("Comment Through (Ctrl+Shift+Y)");
    menu.addSeparator();
    QAction* trace_src = menu.addAction("Highlight Signal to Source");
    QAction* trace_dst = menu.addAction("Highlight Signal to Destination");
    QMenu* sig_menu = menu.addMenu("Signals & Ports");
    QAction* add_in = sig_menu->addAction("+1 Left Input Port");
    QAction* sub_in = sig_menu->addAction("-1 Left Input Port");
    sub_in->setEnabled(l > 0);
    QAction* add_out = sig_menu->addAction("+1 Right Output Port");
    QAction* sub_out = sig_menu->addAction("-1 Right Output Port");
    sub_out->setEnabled(r > 0);
    QAction* reset_ports = sig_menu->addAction("Reset Ports");
    QAction* auto_rt = sig_menu->addAction("Auto-route Connected Lines");
    QAction* make_obs = sig_menu->addAction("Convert to 0-Port Obstacle");
    QAction* clear_wires = sig_menu->addAction("Clear Connected Wires");
    if (IsSimulationEditLocked()) {
      for (QAction* act : {cut_act, del_blk, edit_param, fit_c, comm_out,
                           comm_thru}) {
        act->setEnabled(false);
      }
      if (pl_menu) pl_menu->setEnabled(false);
      if (bus_pick) bus_pick->setEnabled(false);
      if (tear_paired) tear_paired->setEnabled(false);
      rot_menu->setEnabled(false);
      fmt_menu->setEnabled(false);
      sig_menu->setEnabled(false);
    }

    QAction* chosen = menu.exec(event->globalPos());
    if (!chosen) return;
    if (chosen == enter_sub) (void)EnterSubsystem(hit_blk);
    else if (chosen == under_mask) (void)LookUnderMask(hit_blk);
    else if (chosen == pl_icon || chosen == pl_blk || chosen == pl_sig ||
             chosen == pl_none) {
      if (GuardSimulationEditLocked()) return;
      if (CanvasBlockState* bs = canvas_model_.FindBlock(hit_blk)) {
        EditPayload cmd;
        cmd.kind = EditPayload::Kind::kFormatBlocks;
        cmd.block_visuals.emplace_back(hit_blk, *bs);
        if (chosen == pl_icon) bs->port_label_mode = PortLabelMode::kFromPortIcon;
        else if (chosen == pl_blk)
          bs->port_label_mode = PortLabelMode::kFromPortBlockName;
        else if (chosen == pl_sig)
          bs->port_label_mode = PortLabelMode::kSignalName;
        else bs->port_label_mode = PortLabelMode::kNone;
        cmd.after_block_visuals.emplace_back(hit_blk, *bs);
        PushEditPayload(std::move(cmd), QStringLiteral("Change Port Labels"));
        update();
      }
    } else if (chosen == bus_pick) OpenBusElementPicker(hit_blk, event->pos());
    else if (chosen == tear_paired) {
      const localroute::Rect& rc = ActiveView().block(hit_blk).rect;
      (void)CreatePairedFromForGoto(
          hit_blk, QPointF(rc.r + 110.0, (rc.t + rc.b) * 0.5));
    } else if (chosen == fit_c) FitSelectedBlocksToContent();
    else if (chosen == cut_act) CutSelection();
    else if (chosen == copy_act) CopySelection();
    else if (chosen == del_blk) DeleteSelection();
    else if (chosen == edit_param && block_state) {
      const localroute::Rect& rc = ActiveView().block(hit_blk).rect;
      BeginInlineEdit(EditPayload::TextTarget::kBlockParameter, hit_blk,
                      WorldToScreen(QPointF((rc.l + rc.r) * 0.5, rc.b + 6.0)),
                      block_state->main_parameter);
    } else if (chosen == rot_cw) TransformSelectedBlock(true, false);
    else if (chosen == rot_ccw) TransformSelectedBlock(false, false);
    else if (chosen == flip_h) TransformSelectedBlock(false, true);
    else if (chosen == fmt_fg || chosen == fmt_bg) {
      if (GuardSimulationEditLocked()) return;
      const QColor c = QColorDialog::getColor(Qt::black, this);
      if (c.isValid()) {
        if (CanvasBlockState* bs = canvas_model_.FindBlock(hit_blk)) {
          EditPayload cmd;
          cmd.kind = EditPayload::Kind::kFormatBlocks;
          cmd.block_visuals.emplace_back(hit_blk, *bs);
          if (chosen == fmt_fg) bs->foreground_color = c.rgba();
          else bs->fill_color = c.rgba();
          cmd.after_block_visuals.emplace_back(hit_blk, *bs);
          PushEditPayload(std::move(cmd), QStringLiteral("Format Block"));
          update();
        }
      }
    } else if (chosen == fmt_sh) {
      if (GuardSimulationEditLocked()) return;
      if (CanvasBlockState* bs = canvas_model_.FindBlock(hit_blk)) {
        bs->show_shadow_accent = !bs->show_shadow_accent;
        update();
      }
    } else if (chosen == name_auto) {
      SetBlockNameVisibilityMode(hit_blk, 0);
    } else if (chosen == name_on) {
      SetBlockNameVisibilityMode(hit_blk, 1);
    } else if (chosen == name_off) {
      SetBlockNameVisibilityMode(hit_blk, 2);
    } else if (chosen == fmt_flip_name) {
      HandleActionBarCommand(QStringLiteral("flip_name"), event->globalPos());
    } else if (chosen == fmt_copy) {
      StartFormatPainter(hit_blk);
    } else if (chosen == comm_out) ToggleCommentOutSelection();
    else if (chosen == comm_thru) ToggleCommentThroughSelection();
    else if (chosen == trace_src || chosen == trace_dst) {
      const auto& adj = ActiveView().adjacent_conns(hit_blk);
      if (!adj.empty()) {
        StartSignalTrace(adj.front(), chosen == trace_src);
      }
    } else if (chosen == add_in) SetBlockPorts(bid, l + 1, r, t, b);
    else if (chosen == sub_in) SetBlockPorts(bid, l - 1, r, t, b);
    else if (chosen == add_out) SetBlockPorts(bid, l, r + 1, t, b);
    else if (chosen == sub_out) SetBlockPorts(bid, l, r - 1, t, b);
    else if (chosen == reset_ports) ResetBlockPorts(bid);
    else if (chosen == auto_rt) AutoRouteSelection();
    else if (chosen == make_obs) SetBlockPorts(bid, 0, 0, 0, 0);
    else if (chosen == clear_wires) ClearBlockWires(bid);
    return;
  }

  // 2) Signal Line Context Menu.
  localroute::Id hit_cid = 0;
  if (HitTestWire(event->pos(), &hit_cid)) {
    if (!highlighted_conns_.count(hit_cid)) {
      localroute::Point click_world{world_pos.x(), world_pos.y()};
      const std::vector<localroute::Id> subtree =
          CollectBranchSubtreeConns(hit_cid, event->pos(), &click_world);
      selected_blocks_.clear();
      highlighted_conns_.clear();
      selected_dangling_ids_.clear();
      selected_annotations_.clear();
      selected_area_ids_.clear();
      selected_area_id_ = 0;
      for (localroute::Id cid : subtree) {
        highlighted_conns_.insert(cid);
      }
      last_signal_click_world_ = QPointF(click_world.x, click_world.y);
      has_last_signal_click_ = true;
      last_signal_click_conn_id_ = hit_cid;
      UpdateViewportPriority();
      SyncActionBarOverlay();
      emit SelectionChanged();
      update();
    }
    QMenu menu(this);
    QAction* del_wire = menu.addAction(
        highlighted_conns_.size() > 1
            ? QString("Delete %1 Signals (Del)").arg(highlighted_conns_.size())
            : QString("Delete Signal (Del)"));
    QAction* auto_rt = menu.addAction("Auto-route Line");
    menu.addSeparator();
    QAction* trace_src = menu.addAction("Highlight Signal to Source");
    QAction* trace_dst = menu.addAction("Highlight Signal to Destination");
    QAction* log_sig = menu.addAction("Log Selected Signals");
    QAction* tp_sig = menu.addAction("Toggle Test Point");
    QMenu* bp_menu = menu.addMenu("Breakpoint");
    QAction* bp_en = bp_menu->addAction("Enable Breakpoint");
    QAction* bp_dis = bp_menu->addAction("Disable Breakpoint");
    QAction* bp_clr = bp_menu->addAction("Clear Breakpoint");
    menu.addSeparator();
    QAction* edit_name = menu.addAction("Create / Edit Signal Name");
    QAction* to_goto = menu.addAction("Convert to Goto & From");
    if (IsSimulationEditLocked()) {
      for (QAction* act :
           {del_wire, auto_rt, log_sig, tp_sig, edit_name, to_goto}) {
        act->setEnabled(false);
      }
      bp_menu->setEnabled(false);
    }
    QAction* chosen = menu.exec(event->globalPos());
    if (!chosen) return;
    if (chosen == del_wire) DeleteSelection();
    else if (chosen == auto_rt) AutoRouteSelection();
    else if (chosen == trace_src) StartSignalTrace(hit_cid, true);
    else if (chosen == trace_dst) StartSignalTrace(hit_cid, false);
    else if (chosen == log_sig) {
      if (GuardSimulationEditLocked()) return;
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kModifyRoutes;
      for (localroute::Id cid : highlighted_conns_) {
        CanvasSignalState& s = canvas_model_.EnsureSignal(cid);
        cmd.signal_visuals.emplace_back(cid, s);
        s.logged = !s.logged;
        cmd.added_signal_visuals.emplace_back(cid, s);
      }
      PushEditPayload(std::move(cmd), QStringLiteral("Toggle Signal Logging"));
      update();
    } else if (chosen == tp_sig) {
      if (GuardSimulationEditLocked()) return;
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kModifyRoutes;
      for (localroute::Id cid : highlighted_conns_) {
        CanvasSignalState& s = canvas_model_.EnsureSignal(cid);
        cmd.signal_visuals.emplace_back(cid, s);
        s.test_point = !s.test_point;
        cmd.added_signal_visuals.emplace_back(cid, s);
      }
      PushEditPayload(std::move(cmd), QStringLiteral("Toggle Test Point"));
      update();
    } else if (chosen == bp_en || chosen == bp_dis || chosen == bp_clr) {
      if (GuardSimulationEditLocked()) return;
      const BreakpointState st =
          chosen == bp_en ? BreakpointState::kEnabled
                          : (chosen == bp_dis ? BreakpointState::kDisabled
                                              : BreakpointState::kNone);
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kModifyRoutes;
      for (localroute::Id cid : highlighted_conns_) {
        CanvasSignalState& s = canvas_model_.EnsureSignal(cid);
        cmd.signal_visuals.emplace_back(cid, s);
        s.breakpoint = st;
        cmd.added_signal_visuals.emplace_back(cid, s);
      }
      PushEditPayload(std::move(cmd), QStringLiteral("Update Breakpoint"));
      update();
    } else if (chosen == edit_name) {
      CanvasSignalState& s = canvas_model_.EnsureSignal(hit_cid);
      BeginInlineEdit(EditPayload::TextTarget::kSignalName, hit_cid,
                      event->pos(), s.name);
    } else if (chosen == to_goto) {
      ConvertWireToGotoFrom(hit_cid);
    }
    return;
  }

  // 2b) Dangling Signal Context Menu.
  localroute::Id hit_dangling = 0;
  if (HitTestDanglingSignal(event->pos(), &hit_dangling)) {
    if (!selected_dangling_ids_.count(hit_dangling)) {
      ClearAllSelectionSets();
      selected_dangling_ids_.insert(hit_dangling);
      SyncActionBarOverlay();
      emit SelectionChanged();
      update();
    }
    QMenu menu(this);
    QAction* del_dang = menu.addAction("Delete Dangling Signal (Del)");
    del_dang->setEnabled(!IsSimulationEditLocked());
    QAction* chosen = menu.exec(event->globalPos());
    if (chosen == del_dang) DeleteSelection();
    return;
  }

  // 3) Area Context Menu.
  const localroute::Id area_id = HitTestAreaGrip(event->pos());
  if (area_id != 0) {
    QMenu menu(this);
    QAction* rename_area = menu.addAction("Edit Area Title");
    QAction* color_area = menu.addAction("Format Area Color...");
    QAction* fit_area = menu.addAction("Fit Area to Contents");
    QAction* del_area = menu.addAction("Delete Area Only");
    if (IsSimulationEditLocked()) {
      for (QAction* act : {rename_area, color_area, fit_area, del_area}) {
        act->setEnabled(false);
      }
    }
    QAction* chosen = menu.exec(event->globalPos());
    if (!chosen) return;
    if (chosen == rename_area) {
      for (const CanvasAnnotation& a : canvas_model_.annotations()) {
        if (a.id == area_id) {
          BeginInlineEdit(EditPayload::TextTarget::kAnnotationText, area_id,
                          event->pos(), a.text, false);
          break;
        }
      }
    } else if (chosen == color_area) {
      if (GuardSimulationEditLocked()) return;
      const QColor c = QColorDialog::getColor(
          QColor::fromRgba(ThemeTokens::kAreaFill), this);
      if (c.isValid()) {
        EditPayload cmd;
        cmd.kind = EditPayload::Kind::kModifyAnnotations;
        cmd.before_annotations = canvas_model_.annotations();
        for (CanvasAnnotation& a : canvas_model_.annotations()) {
          if (a.id == area_id) a.color = c.rgba();
        }
        cmd.after_annotations = canvas_model_.annotations();
        PushEditPayload(std::move(cmd), QStringLiteral("Color Area"));
        update();
      }
    } else if (chosen == fit_area) {
      if (GuardSimulationEditLocked()) return;
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kModifyAnnotations;
      cmd.before_annotations = canvas_model_.annotations();
      for (CanvasAnnotation& a : canvas_model_.annotations()) {
        if (a.id != area_id) continue;
        localroute::Rect bb{std::numeric_limits<double>::max(),
                            std::numeric_limits<double>::max(),
                            std::numeric_limits<double>::lowest(),
                            std::numeric_limits<double>::lowest()};
        bool any = false;
        for (const auto& kv : ActiveView().all_blocks()) {
          const localroute::Rect& r = kv.second.rect;
          if (r.r >= a.rect.l && r.l <= a.rect.r && r.b >= a.rect.t &&
              r.t <= a.rect.b) {
            any = true;
            bb.l = std::min(bb.l, r.l);
            bb.t = std::min(bb.t, r.t);
            bb.r = std::max(bb.r, r.r);
            bb.b = std::max(bb.b, r.b);
          }
        }
        if (any) a.rect = {bb.l - 20.0, bb.t - 30.0, bb.r + 20.0, bb.b + 20.0};
        break;
      }
      cmd.after_annotations = canvas_model_.annotations();
      PushEditPayload(std::move(cmd), QStringLiteral("Fit Area"));
      update();
    } else if (chosen == del_area) {
      ClearAllSelectionSets();
      selected_area_id_ = area_id;
      DeleteSelection();
    }
    return;
  }

  // 3b) Non-Area Annotation Context Menu.
  const localroute::Id hit_note_id = HitTestAnnotation(world_pos, false);
  if (hit_note_id != 0) {
    QMenu menu(this);
    QAction* edit_note = menu.addAction("Edit Annotation...");
    QAction* connect_blk = menu.addAction("Connect to Selected Block");
    connect_blk->setEnabled(!selected_blocks_.empty() &&
                            !IsSimulationEditLocked());
    QAction* del_note = menu.addAction("Delete Annotation");
    if (IsSimulationEditLocked()) {
      edit_note->setEnabled(false);
      del_note->setEnabled(false);
    }
    QAction* chosen = menu.exec(event->globalPos());
    if (!chosen) return;
    if (chosen == edit_note) {
      for (const CanvasAnnotation& a : canvas_model_.annotations()) {
        if (a.id == hit_note_id) {
          BeginInlineEdit(EditPayload::TextTarget::kAnnotationText, hit_note_id,
                          event->pos(), a.text,
                          a.kind == CanvasAnnotationKind::kNote);
          break;
        }
      }
    } else if (chosen == connect_blk && !selected_blocks_.empty()) {
      AddAnnotationConnector(hit_note_id, *selected_blocks_.begin(), 0);
    } else if (chosen == del_note) {
      if (GuardSimulationEditLocked()) return;
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kModifyAnnotations;
      cmd.before_annotations = canvas_model_.annotations();
      auto& anns = canvas_model_.annotations();
      anns.erase(std::remove_if(anns.begin(), anns.end(),
                                [&](const CanvasAnnotation& a) {
                                  return a.id == hit_note_id;
                                }),
                 anns.end());
      cmd.after_annotations = anns;
      PushEditPayload(std::move(cmd), QStringLiteral("Delete Annotation"));
      update();
    }
    return;
  }

  // 4) Empty Canvas Context Menu.
  QMenu menu(this);
  QAction* paste_act = menu.addAction("Paste (Ctrl+V)");
  paste_act->setEnabled(has_clipboard_payload_ && !IsSimulationEditLocked());
  QAction* sel_all = menu.addAction("Select All (Ctrl+A)");
  QAction* arrange = menu.addAction("Re-route All Lines (Ctrl+Shift+A)");
  QAction* fit = menu.addAction("Fit to View (Space)");
  QAction* clr_hi = menu.addAction("Remove Highlighting (Ctrl+Shift+H)");
  menu.addSeparator();
  QAction* quick_insert = menu.addAction("Quick Insert...");
  QAction* add_note = menu.addAction("Add Annotation");
  QAction* add_markup = menu.addAction("Add Markup Annotation");
  QAction* add_area = menu.addAction("Add Area");
  if (IsSimulationEditLocked()) {
    for (QAction* act :
         {arrange, quick_insert, add_note, add_markup, add_area}) {
      act->setEnabled(false);
    }
  }
  QAction* chosen = menu.exec(event->globalPos());
  if (!chosen) return;
  if (chosen == paste_act) PasteSelection();
  else if (chosen == sel_all) SelectAll();
  else if (chosen == arrange) ArrangeSystemAutomatically();
  else if (chosen == fit) FitAll();
  else if (chosen == clr_hi) ClearSignalTrace();
  else if (chosen == quick_insert) BeginQuickInsert(event->pos());
  else if (chosen == add_note || chosen == add_markup || chosen == add_area) {
    if (GuardSimulationEditLocked()) return;
    CanvasAnnotation a;
    a.id = next_annotation_id_++;
    a.kind = chosen == add_note
                 ? CanvasAnnotationKind::kNote
                 : (chosen == add_markup ? CanvasAnnotationKind::kMarkup
                                         : CanvasAnnotationKind::kArea);
    a.rect = {world_pos.x(), world_pos.y(), world_pos.x() + 180.0,
              world_pos.y() + 72.0};
    a.text = chosen == add_area
                 ? "Area"
                 : (chosen == add_markup ? "Markup" : "Annotation");
    a.z_order = canvas_model_.NextZOrder();
    const localroute::Id aid = a.id;
    const std::string init = a.text;
    const bool multiline = chosen == add_note;
    EditPayload cmd;
    cmd.kind = EditPayload::Kind::kModifyAnnotations;
    cmd.before_annotations = canvas_model_.annotations();
    canvas_model_.annotations().push_back(std::move(a));
    cmd.after_annotations = canvas_model_.annotations();
    PushEditPayload(std::move(cmd), QStringLiteral("Add Annotation"));
    update();
    if (chosen != add_area) {
      BeginInlineEdit(EditPayload::TextTarget::kAnnotationText, aid,
                      event->pos(), init, multiline);
    }
  }
}
