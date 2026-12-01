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

void CanvasWidget::LayoutOverlayWidgets() {
  if (editor_palette_) {
    editor_palette_->move(10, std::max(44, (height() - editor_palette_->height()) / 2));
    editor_palette_->raise();
  }
  if (hints_panel_) {
    hints_panel_->adjustSize();
    hints_panel_->move(std::max(8, width() - hints_panel_->width() - 12),
                       std::max(8, height() - hints_panel_->height() - 32));
    hints_panel_->raise();
  }
  if (trace_nav_bar_ && trace_nav_bar_->isVisible()) {
    trace_nav_bar_->adjustSize();
    trace_nav_bar_->move(std::max(8, (width() - trace_nav_bar_->width()) / 2),
                         std::max(8, height() - trace_nav_bar_->height() - 16));
    trace_nav_bar_->raise();
  }
  if (explorer_toggle_pill_) {
    explorer_toggle_pill_->move(10, 10);
    explorer_toggle_pill_->raise();
  }
  if (browser_toggle_pill_ && explorer_toggle_pill_) {
    browser_toggle_pill_->move(
        explorer_toggle_pill_->x() + explorer_toggle_pill_->width() + 6, 10);
    browser_toggle_pill_->raise();
  }
  if (data_badge_pill_) {
    data_badge_pill_->move(10, std::max(10, height() - data_badge_pill_->height() - 10));
    data_badge_pill_->raise();
  }
  if (perspectives_pill_) {
    perspectives_pill_->move(
        std::max(10, width() - perspectives_pill_->width() - 10),
        std::max(10, height() - perspectives_pill_->height() - 10));
    perspectives_pill_->raise();
  }
  SyncActionBarOverlay();
}

void CanvasWidget::SetHintsMode(HintsMode mode) {
  if (hints_panel_) {
    hints_panel_->SetMode(mode);
    LayoutOverlayWidgets();
  }
}

void CanvasWidget::SyncActionBarOverlay() {
  if (!action_bar_) return;
  if (drag_kind_ != DragKind::kNone || selection_mode_) {
    action_bar_->hide();
    return;
  }
  const auto& view = ActiveView();
  if (!selected_blocks_.empty()) {
    QRectF bounds;
    bool ok = false;
    for (localroute::Id id : selected_blocks_) {
      const auto it = view.all_blocks().find(id);
      if (it == view.all_blocks().end()) continue;
      const QRectF r(WorldToScreen(QPointF(it->second.rect.l, it->second.rect.t)),
                     WorldToScreen(QPointF(it->second.rect.r, it->second.rect.b)));
      bounds = ok ? bounds.united(r.normalized()) : r.normalized();
      ok = true;
    }
    if (!ok) {
      action_bar_->hide();
      return;
    }
    if (selected_blocks_.size() == 1) {
      const localroute::Id bid = *selected_blocks_.begin();
      const CanvasBlockState* vis = canvas_model_.FindBlock(bid);
      const bool commented = vis && (vis->commented_out || vis->commented_through);
      const bool name_shown = canvas_model_.BlockShouldShowName(bid, false, true);
      const bool is_bus =
          vis && (vis->shape == BlockShape::kInBusElement ||
                  vis->shape == BlockShape::kOutBusElement);
      const bool bus_compact = vis && vis->bus_compact_notation;
      action_bar_->Configure(FloatingActionBarWidget::TargetKind::kSingleBlock,
                             action_bar_->is_expanded(), commented, name_shown,
                             is_bus, bus_compact, false);
    } else {
      action_bar_->Configure(FloatingActionBarWidget::TargetKind::kMultiSelect,
                             action_bar_->is_expanded(), false, false, false,
                             false, false);
    }
    const double x = std::clamp(bounds.right() - action_bar_->width(), 8.0,
                                std::max(8.0, static_cast<double>(width() - action_bar_->width() - 8)));
    const double y = std::clamp(bounds.top() - action_bar_->height() - ThemeTokens::kActionBarOffsetPx,
                                8.0, std::max(8.0, static_cast<double>(height() - action_bar_->height() - 8)));
    action_bar_->move(static_cast<int>(x), static_cast<int>(y));
    action_bar_->show();
    action_bar_->raise();
    return;
  }

  if (highlighted_conns_.size() == 1) {
    const localroute::Id cid = *highlighted_conns_.begin();
    const auto rit = view.all_routes().find(cid);
    if (rit != view.all_routes().end() && rit->second.points.size() >= 2) {
      const auto& pts = rit->second.points;
      const localroute::Point mp = pts[pts.size() / 2];
      const QPointF sp = WorldToScreen(QPointF(mp.x, mp.y));
      const CanvasSignalState* sig = canvas_model_.FindSignal(cid);
      action_bar_->Configure(FloatingActionBarWidget::TargetKind::kSignalLine,
                             action_bar_->is_expanded(), false, false, false,
                             false, sig && sig->logged);
      const double x = std::clamp(sp.x() - action_bar_->width() * 0.5, 8.0,
                                  std::max(8.0, static_cast<double>(width() - action_bar_->width() - 8)));
      const double y = std::clamp(sp.y() - action_bar_->height() - 10.0, 8.0,
                                  std::max(8.0, static_cast<double>(height() - action_bar_->height() - 8)));
      action_bar_->move(static_cast<int>(x), static_cast<int>(y));
      action_bar_->show();
      action_bar_->raise();
      return;
    }
  }
  if (has_empty_box_cue_ && selected_blocks_.empty() &&
      highlighted_conns_.empty()) {
    action_bar_->Configure(FloatingActionBarWidget::TargetKind::kEmptyMarquee,
                           true, false, false, false, false, false);
    const QPointF tr = WorldToScreen(
        QPointF(empty_box_world_rect_.r, empty_box_world_rect_.t));
    const double x = std::clamp(
        tr.x() - action_bar_->width(), 8.0,
        std::max(8.0, static_cast<double>(width() - action_bar_->width() - 8)));
    const double y = std::clamp(
        tr.y() - action_bar_->height() - 6.0, 8.0,
        std::max(8.0, static_cast<double>(height() - action_bar_->height() - 8)));
    action_bar_->move(static_cast<int>(x), static_cast<int>(y));
    action_bar_->show();
    action_bar_->raise();
    return;
  }
  action_bar_->hide();
}

void CanvasWidget::HandleActionBarCommand(const QString& action_id,
                                          const QPoint& global_pos) {
  if (action_id == QStringLiteral("comment_out")) {
    ToggleCommentOutSelection();
  } else if (action_id == QStringLiteral("auto_route")) {
    AutoRouteSelection();
  } else if (action_id == QStringLiteral("toggle_name") &&
             selected_blocks_.size() == 1) {
    const localroute::Id bid = *selected_blocks_.begin();
    if (CanvasBlockState* b = canvas_model_.FindBlock(bid)) {
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kFormatBlocks;
      cmd.block_visuals.emplace_back(bid, *b);
      const bool currently_shown =
          canvas_model_.BlockShouldShowName(bid, false, true);
      b->force_show_name = !currently_shown;
      b->force_hide_name = currently_shown;
      cmd.after_block_visuals.emplace_back(bid, *b);
      PushEditPayload(std::move(cmd), QStringLiteral("Toggle Block Name"));
      SyncActionBarOverlay();
      update();
    }
  } else if (action_id == QStringLiteral("flip_name") &&
             selected_blocks_.size() == 1) {
    const localroute::Id bid = *selected_blocks_.begin();
    if (CanvasBlockState* b = canvas_model_.FindBlock(bid)) {
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kFormatBlocks;
      cmd.block_visuals.emplace_back(bid, *b);
      switch (b->name_placement) {
        case NamePlacement::kBelow:
          b->name_placement = NamePlacement::kAbove;
          break;
        case NamePlacement::kAbove:
          b->name_placement = NamePlacement::kBelow;
          break;
        case NamePlacement::kLeft:
          b->name_placement = NamePlacement::kRight;
          break;
        case NamePlacement::kRight:
          b->name_placement = NamePlacement::kLeft;
          break;
      }
      cmd.after_block_visuals.emplace_back(bid, *b);
      PushEditPayload(std::move(cmd), QStringLiteral("Flip Block Name"));
      SyncActionBarOverlay();
      update();
    }
  } else if (action_id == QStringLiteral("copy_format") &&
             selected_blocks_.size() == 1) {
    StartFormatPainter(*selected_blocks_.begin());
  } else if (action_id == QStringLiteral("related_blocks") &&
             selected_blocks_.size() == 1) {
    const localroute::Id bid = *selected_blocks_.begin();
    const CanvasBlockState* vis = canvas_model_.FindBlock(bid);
    std::vector<localroute::Id> peers;
    if (vis && !vis->tag.empty()) {
      for (const auto& kv : canvas_model_.blocks()) {
        if (kv.second.tag == vis->tag) {
          selected_blocks_.insert(kv.first);
          if (kv.first != bid) peers.push_back(kv.first);
        }
      }
    } else {
      const auto& view = ActiveView();
      for (localroute::Id cid : view.adjacent_conns(bid)) {
        const auto cit = view.all_conns().find(cid);
        if (cit == view.all_conns().end()) continue;
        const localroute::Id other =
            cit->second.src == bid ? cit->second.dst : cit->second.src;
        if (other != bid && view.all_blocks().count(other)) {
          selected_blocks_.insert(other);
          peers.push_back(other);
        }
      }
    }
    if (!peers.empty()) {
      std::sort(peers.begin(), peers.end());
      peers.erase(std::unique(peers.begin(), peers.end()), peers.end());
      if (related_anchor_block_id_ != bid) {
        related_anchor_block_id_ = bid;
        related_jump_index_ = 0;
      }
      const localroute::Id target =
          peers[static_cast<std::size_t>(related_jump_index_) % peers.size()];
      ++related_jump_index_;
      const auto& blocks = ActiveView().all_blocks();
      if (const auto bit = blocks.find(target); bit != blocks.end()) {
        const localroute::Rect& r = bit->second.rect;
        PanViewportCenterTo(QPointF((r.l + r.r) * 0.5, (r.t + r.b) * 0.5));
      }
    }
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
  } else if (action_id == QStringLiteral("create_area_from_marquee") &&
             has_empty_box_cue_) {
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
    has_empty_box_cue_ = false;
    EditPayload cmd;
    cmd.kind = EditPayload::Kind::kModifyAnnotations;
    cmd.before_annotations = canvas_model_.annotations();
    canvas_model_.annotations().push_back(std::move(area));
    cmd.after_annotations = canvas_model_.annotations();
    PushEditPayload(std::move(cmd), QStringLiteral("Create Area"));
    SyncActionBarOverlay();
    update();
  } else if (action_id == QStringLiteral("create_subsystem_from_marquee") &&
             has_empty_box_cue_) {
    const QPointF center(
        (empty_box_world_rect_.l + empty_box_world_rect_.r) * 0.5,
        (empty_box_world_rect_.t + empty_box_world_rect_.b) * 0.5);
    has_empty_box_cue_ = false;
    BlockTemplate subsystem;
    subsystem.name = QStringLiteral("Subsystem");
    subsystem.block_name = subsystem.name;
    subsystem.width = 120.0;
    subsystem.height = 72.0;
    subsystem.left_pins = 1;
    subsystem.right_pins = 1;
    subsystem.shape = BlockShape::kSubsystem;
    (void)AddBlockFromTemplate(subsystem, center);
    SyncActionBarOverlay();
    update();
  } else if (action_id == QStringLiteral("toggle_bus_notation") &&
             selected_blocks_.size() == 1) {
    const localroute::Id bid = *selected_blocks_.begin();
    if (CanvasBlockState* b = canvas_model_.FindBlock(bid)) {
      b->bus_compact_notation = !b->bus_compact_notation;
      SyncActionBarOverlay();
      update();
    }
  } else if (action_id == QStringLiteral("create_subsystem")) {
    CreateSubsystemFromSelection();
  } else if (action_id == QStringLiteral("create_area")) {
    CreateAreaFromSelection();
  } else if (action_id == QStringLiteral("create_bus")) {
    // Wrap multi-selection right outputs into a Mux/Bus Creator block.
    if (!selected_blocks_.empty()) {
      double max_r = std::numeric_limits<double>::lowest();
      double sum_y = 0.0;
      int cnt = 0;
      for (localroute::Id id : selected_blocks_) {
        if (ActiveView().all_blocks().count(id)) {
          const auto& r = ActiveView().block(id).rect;
          max_r = std::max(max_r, r.r);
          sum_y += (r.t + r.b) * 0.5;
          ++cnt;
        }
      }
      if (cnt > 0) {
        BlockTemplate bus;
        bus.name = QStringLiteral("Bus Creator");
        bus.block_name = bus.name;
        bus.shape = BlockShape::kNarrowBar;
        bus.width = ThemeTokens::kMuxBarWorldWidthPx;
        bus.height = std::max(48.0, cnt * 24.0);
        bus.left_pins = cnt;
        bus.right_pins = 1;
        AddBlockFromTemplate(bus, QPointF(max_r + 80.0, sum_y / cnt));
      }
    }
  } else if (action_id == QStringLiteral("align_menu")) {
    QMenu menu(this);
    QAction* al = menu.addAction("Align Left");
    QAction* ac = menu.addAction("Align Center");
    QAction* ar = menu.addAction("Align Right");
    QAction* at = menu.addAction("Align Top");
    QAction* am = menu.addAction("Align Middle");
    QAction* ab = menu.addAction("Align Bottom");
    menu.addSeparator();
    QAction* dh = menu.addAction("Distribute Horizontally");
    QAction* dv = menu.addAction("Distribute Vertically");
    dh->setEnabled(selected_blocks_.size() > 2);
    dv->setEnabled(selected_blocks_.size() > 2);
    menu.addSeparator();
    QAction* mw = menu.addAction("Match Width");
    QAction* mh = menu.addAction("Match Height");
    QAction* mb = menu.addAction("Match Both");
    QAction* c = menu.exec(global_pos);
    if (c == al) AlignSelection(0);
    else if (c == ac) AlignSelection(1);
    else if (c == ar) AlignSelection(2);
    else if (c == at) AlignSelection(3);
    else if (c == am) AlignSelection(4);
    else if (c == ab) AlignSelection(5);
    else if (c == dh) DistributeSelection(true);
    else if (c == dv) DistributeSelection(false);
    else if (c == mw) MatchSizeSelection(true, false);
    else if (c == mh) MatchSizeSelection(false, true);
    else if (c == mb) MatchSizeSelection(true, true);
  } else if (action_id == QStringLiteral("trace_source") &&
             highlighted_conns_.size() == 1) {
    StartSignalTrace(*highlighted_conns_.begin(), true);
  } else if (action_id == QStringLiteral("trace_dest") &&
             highlighted_conns_.size() == 1) {
    StartSignalTrace(*highlighted_conns_.begin(), false);
  } else if (action_id == QStringLiteral("convert_goto_from") &&
             highlighted_conns_.size() == 1) {
    ConvertWireToGotoFrom(*highlighted_conns_.begin());
  } else if (action_id == QStringLiteral("toggle_log") &&
             highlighted_conns_.size() == 1) {
    const localroute::Id cid = *highlighted_conns_.begin();
    EditPayload cmd;
    cmd.kind = EditPayload::Kind::kModifyRoutes;
    CanvasSignalState& s = canvas_model_.EnsureSignal(cid);
    cmd.signal_visuals.emplace_back(cid, s);
    s.logged = !s.logged;
    cmd.added_signal_visuals.emplace_back(cid, s);
    PushEditPayload(std::move(cmd), QStringLiteral("Toggle Signal Logging"));
    if (s.logged) compilation_visual_preview_enabled_ = true;
    SyncActionBarOverlay();
    update();
  }
}

void CanvasWidget::StartFormatPainter(localroute::Id source_block_id) {
  const CanvasBlockState* src = canvas_model_.FindBlock(source_block_id);
  if (!src) return;
  format_painter_active_ = true;
  format_painter_source_ = *src;
  setCursor(canvas_cursors::PaintbrushCursor());
  update();
}

void CanvasWidget::ApplyFormatPainterToBlock(localroute::Id target_block_id) {
  CanvasBlockState* dst = canvas_model_.FindBlock(target_block_id);
  if (!dst) return;
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kFormatBlocks;
  cmd.block_visuals.emplace_back(target_block_id, *dst);
  dst->foreground_color = format_painter_source_.foreground_color;
  dst->fill_color = format_painter_source_.fill_color;
  dst->shadow_enabled = format_painter_source_.shadow_enabled;
  dst->show_shadow_accent = format_painter_source_.show_shadow_accent;
  dst->font_family = format_painter_source_.font_family;
  dst->font_size = format_painter_source_.font_size;
  cmd.after_block_visuals.emplace_back(target_block_id, *dst);
  PushEditPayload(std::move(cmd), QStringLiteral("Apply Formatting"));
  update();
}

void CanvasWidget::ExitFormatPainter() {
  if (!format_painter_active_) return;
  format_painter_active_ = false;
  setCursor(Qt::ArrowCursor);
  update();
}

void CanvasWidget::StartSignalTrace(localroute::Id conn_id, bool to_source) {
  const auto& view = ActiveView();
  if (!view.all_conns().count(conn_id)) return;
  trace_state_ = TraceState{};
  trace_state_.active = true;
  trace_state_.trace_to_source = to_source;
  trace_state_.anchor_conn = conn_id;

  std::queue<localroute::Id> q;
  q.push(conn_id);
  while (!q.empty()) {
    const localroute::Id cur = q.front();
    q.pop();
    if (!trace_state_.traced_conns.insert(cur).second) continue;
    const auto cit = view.all_conns().find(cur);
    if (cit == view.all_conns().end()) continue;
    const localroute::Id blk_id = to_source ? cit->second.src : cit->second.dst;
    trace_state_.traced_blocks.insert(blk_id);
    for (localroute::Id adj : view.adjacent_conns(blk_id)) {
      const auto acit = view.all_conns().find(adj);
      if (acit == view.all_conns().end()) continue;
      const bool next_hop = to_source ? (acit->second.dst == blk_id)
                                      : (acit->second.src == blk_id);
      if (next_hop && !trace_state_.traced_conns.count(adj)) {
        if (q.empty()) {
          q.push(adj);
        } else {
          trace_state_.candidate_conns.push_back(adj);
        }
      }
    }
  }
  SetHintsMode(HintsMode::kSignalTracing);
  if (trace_nav_bar_) {
    trace_nav_bar_->SetInfo(
        to_source ? QStringLiteral("Trace to Source")
                  : QStringLiteral("Trace to Destination"),
        trace_state_.active_candidate_idx,
        static_cast<int>(trace_state_.candidate_conns.size()));
    trace_nav_bar_->show();
    LayoutOverlayWidgets();
  }
  update();
}

void CanvasWidget::StepSignalTrace(bool forward) {
  if (!trace_state_.active) return;
  const auto& view = ActiveView();
  const auto cit = view.all_conns().find(trace_state_.anchor_conn);
  if (cit == view.all_conns().end()) return;
  const localroute::Id blk = forward ? cit->second.dst : cit->second.src;
  for (localroute::Id adj : view.adjacent_conns(blk)) {
    const auto acit = view.all_conns().find(adj);
    if (acit == view.all_conns().end()) continue;
    if ((forward && acit->second.src == blk) ||
        (!forward && acit->second.dst == blk)) {
      StartSignalTrace(adj, !forward);
      return;
    }
  }
}

void CanvasWidget::CycleTraceCandidate(int delta) {
  if (!trace_state_.active || trace_state_.candidate_conns.empty()) return;
  const int n = static_cast<int>(trace_state_.candidate_conns.size());
  trace_state_.active_candidate_idx =
      (trace_state_.active_candidate_idx + delta % n + n) % n;
  if (trace_nav_bar_) {
    trace_nav_bar_->SetInfo(
        trace_state_.trace_to_source ? QStringLiteral("Trace to Source")
                                     : QStringLiteral("Trace to Destination"),
        trace_state_.active_candidate_idx, n);
  }
  update();
}

void CanvasWidget::ClearSignalTrace() {
  if (!trace_state_.active) return;
  trace_state_ = TraceState{};
  if (trace_nav_bar_) trace_nav_bar_->hide();
  SetHintsMode(selection_mode_ ? HintsMode::kKeyboardSelection
                               : HintsMode::kMovement);
  update();
}

void CanvasWidget::ConvertWireToGotoFrom(localroute::Id conn_id) {
  const auto& view = ActiveView();
  const auto cit = view.all_conns().find(conn_id);
  if (cit == view.all_conns().end()) return;
  const localroute::Conn orig = cit->second;
  const localroute::Point a = PinPos(view.block(orig.src), orig.sp);
  const localroute::Point b = PinPos(view.block(orig.dst), orig.dp);
  const std::string tag = "tag_" + std::to_string(conn_id);

  undo_stack_->beginMacro(QStringLiteral("Convert to Goto & From"));
  highlighted_conns_.clear();
  highlighted_conns_.insert(conn_id);
  DeleteSelection();
  canvas_model_.ClearHealingPrompts();

  BlockTemplate go;
  go.name = QStringLiteral("Goto");
  go.block_name = QStringLiteral("Goto");
  go.shape = BlockShape::kGoto;
  go.width = 74.0;
  go.height = 34.0;
  go.left_pins = 1;
  go.right_pins = 0;
  go.main_parameter = QString::fromStdString(tag);
  const localroute::Id gid = AddBlockFromTemplate(go, QPointF(a.x + 65.0, a.y));
  if (CanvasBlockState* gv = canvas_model_.FindBlock(gid)) gv->tag = tag;

  BlockTemplate fr;
  fr.name = QStringLiteral("From");
  fr.block_name = QStringLiteral("From");
  fr.shape = BlockShape::kFrom;
  fr.width = 74.0;
  fr.height = 34.0;
  fr.left_pins = 0;
  fr.right_pins = 1;
  fr.main_parameter = QString::fromStdString(tag);
  const localroute::Id fid = AddBlockFromTemplate(fr, QPointF(b.x - 65.0, b.y));
  if (CanvasBlockState* fv = canvas_model_.FindBlock(fid)) fv->tag = tag;

  AddWire(orig.src, orig.sp, gid, 100);
  AddWire(fid, 200, orig.dst, orig.dp);
  undo_stack_->endMacro();
}

void CanvasWidget::AddSubsystemEdgePort(localroute::Id block_id, PinSide side,
                                        double fraction) {
  const CanvasBlockState* bv = canvas_model_.FindBlock(block_id);
  if (!bv || bv->has_mask || bv->protected_or_unloaded_model) return;
  const auto& view = ActiveView();
  const auto bit = view.all_blocks().find(block_id);
  if (bit == view.all_blocks().end()) return;
  const localroute::Block old_blk = bit->second;
  std::vector<localroute::Pin> new_pins = old_blk.pins;

  localroute::Id next_pid = 500;
  for (const localroute::Pin& p : new_pins) {
    next_pid = std::max(next_pid, p.id + 1);
  }
  localroute::Pin added;
  added.id = next_pid;
  if (side == PinSide::kLeft) {
    added.x = 0.0;
    added.y = std::clamp(fraction, 0.1, 0.9);
    added.dirs = localroute::kLeft;
  } else if (side == PinSide::kRight) {
    added.x = 1.0;
    added.y = std::clamp(fraction, 0.1, 0.9);
    added.dirs = localroute::kRight;
  } else if (side == PinSide::kTop) {
    added.x = std::clamp(fraction, 0.1, 0.9);
    added.y = 0.0;
    added.dirs = localroute::kUp;
  } else {
    added.x = std::clamp(fraction, 0.1, 0.9);
    added.y = 1.0;
    added.dirs = localroute::kDown;
  }
  new_pins.push_back(added);

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kUpdatePins;
  cmd.pin_block_id = block_id;
  cmd.old_rect = old_blk.rect;
  cmd.new_rect = old_blk.rect;
  cmd.old_pins = old_blk.pins;
  cmd.new_pins = new_pins;

  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(block_id, old_blk.rect, new_pins);
    UpdateRouteCacheForIds(sync_router_->RerouteAffected({block_id}));
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    UpdateRouteCacheForIds(
        async_router_->UpdateBlockPins(block_id, old_blk.rect, new_pins));
  }
  PushEditPayload(std::move(cmd), QStringLiteral("Add Subsystem Port"));
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::UpdateSubsystemPortMove(const QPointF& screen_pos) {
  const auto& view = ActiveView();
  if (!view.all_blocks().count(move_port_block_id_)) return;
  const localroute::Block& blk = view.block(move_port_block_id_);
  const QPointF w = ScreenToWorld(screen_pos);
  const double dl = std::abs(w.x() - blk.rect.l);
  const double dr = std::abs(w.x() - blk.rect.r);
  const double dt = std::abs(w.y() - blk.rect.t);
  const double db = std::abs(w.y() - blk.rect.b);
  const double m = std::min({dl, dr, dt, db});
  std::vector<localroute::Pin> pins = blk.pins;
  for (localroute::Pin& p : pins) {
    if (p.id != move_port_pin_id_) continue;
    const double fx = std::clamp((w.x() - blk.rect.l) / std::max(1.0, blk.rect.r - blk.rect.l), 0.1, 0.9);
    const double fy = std::clamp((w.y() - blk.rect.t) / std::max(1.0, blk.rect.b - blk.rect.t), 0.1, 0.9);
    if (m == dl) { p.x = 0.0; p.y = fy; p.dirs = localroute::kLeft; }
    else if (m == dr) { p.x = 1.0; p.y = fy; p.dirs = localroute::kRight; }
    else if (m == dt) { p.x = fx; p.y = 0.0; p.dirs = localroute::kUp; }
    else { p.x = fx; p.y = 1.0; p.dirs = localroute::kDown; }
    break;
  }
  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(move_port_block_id_, blk.rect, pins);
    UpdateRouteCacheForIds(sync_router_->RerouteAffected({move_port_block_id_}));
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    UpdateRouteCacheForIds(
        async_router_->UpdateBlockPins(move_port_block_id_, blk.rect, pins));
  }
  update();
}

void CanvasWidget::FinishSubsystemPortMove() {
  drag_kind_ = DragKind::kNone;
  const auto& view = ActiveView();
  if (view.all_blocks().count(move_port_block_id_)) {
    std::vector<localroute::Pin> sorted =
        view.block(move_port_block_id_).pins;
    auto side_rank = [](const localroute::Pin& p) {
      if (p.dirs & localroute::kLeft) return 0;
      if (p.dirs & localroute::kRight) return 1;
      if (p.dirs & localroute::kUp) return 2;
      return 3;
    };
    std::stable_sort(sorted.begin(), sorted.end(),
                     [&](const localroute::Pin& a, const localroute::Pin& b) {
                       const int ra = side_rank(a);
                       const int rb = side_rank(b);
                       if (ra != rb) return ra < rb;
                       if (ra <= 1) return a.y < b.y;
                       return a.x < b.x;
                     });
    const localroute::Rect br = view.block(move_port_block_id_).rect;
    if (mode_ == RouteMode::kSync && sync_router_) {
      (void)sync_router_->UpdateBlockPins(move_port_block_id_, br, sorted);
      UpdateRouteCacheForIds(
          sync_router_->RerouteAffected({move_port_block_id_}));
    } else if (mode_ == RouteMode::kAsync && async_router_) {
      UpdateRouteCacheForIds(
          async_router_->UpdateBlockPins(move_port_block_id_, br, sorted));
    }

    EditPayload cmd;
    cmd.kind = EditPayload::Kind::kUpdatePins;
    cmd.pin_block_id = move_port_block_id_;
    cmd.old_rect = br;
    cmd.new_rect = br;
    cmd.old_pins = move_port_old_pins_;
    cmd.new_pins = sorted;
    if (CanvasBlockState* bv = canvas_model_.FindBlock(move_port_block_id_)) {
      cmd.old_block_visual = *bv;
      std::unordered_map<localroute::Id, PortElementLabel> by_pin;
      for (const PortElementLabel& pl : bv->port_labels) {
        by_pin.emplace(pl.pin_id, pl);
      }
      bv->port_labels.clear();
      int in_ord = 0;
      int out_ord = 0;
      for (const localroute::Pin& p : sorted) {
        const bool is_in = IsInputPinSide(ClassifyPinSide(p));
        const int ord = is_in ? ++in_ord : ++out_ord;
        const auto it = by_pin.find(p.id);
        if (it != by_pin.end()) {
          bv->port_labels.push_back(it->second);
        } else {
          const std::string def =
              (is_in ? "In" : "Out") + std::to_string(ord);
          bv->port_labels.push_back({p.id, def, def, true});
        }
      }
      cmd.new_block_visual = *bv;
      cmd.has_block_visual = true;
    }
    PushEditPayload(std::move(cmd), QStringLiteral("Move Subsystem Port"));
  }
  move_port_old_pins_.clear();
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::ShowBreakpointsDialog() {
  BreakpointsListDialog dlg(this);
  auto refresh = [&]() {
    std::vector<BreakpointsListDialog::Entry> entries;
    for (const auto& kv : ActiveView().all_conns()) {
      const CanvasSignalState* s = canvas_model_.FindSignal(kv.first);
      if (s && s->breakpoint != BreakpointState::kNone) {
        const QString lbl = s->name.empty()
                                ? QString("Signal #%1").arg(kv.first)
                                : QString::fromUtf8(s->name.c_str());
        entries.push_back({kv.first, lbl, s->breakpoint, s->breakpoint_hit});
      }
    }
    dlg.Populate(entries);
  };
  refresh();
  connect(&dlg, &BreakpointsListDialog::SignalHighlighted, this,
          [this](localroute::Id cid) {
            bp_highlight_conn_id_ = cid;
            update();
          });
  connect(&dlg, &BreakpointsListDialog::BreakpointStateChanged, this,
          [&](localroute::Id cid, BreakpointState st) {
            canvas_model_.EnsureSignal(cid).breakpoint = st;
            refresh();
            update();
          });
  connect(&dlg, &BreakpointsListDialog::StepDebugRequested, this,
          [&](int kind) {
            StepDebugSimulation(kind == 1);
            refresh();
          });
  dlg.exec();
  bp_highlight_conn_id_ = 0;
  update();
}

void CanvasWidget::StepDebugSimulation(bool /*step_in*/) {
  std::vector<localroute::Id> bp_conns;
  for (const auto& kv : ActiveView().all_conns()) {
    const CanvasSignalState* s = canvas_model_.FindSignal(kv.first);
    if (s && s->breakpoint == BreakpointState::kEnabled) {
      bp_conns.push_back(kv.first);
    }
  }
  if (bp_conns.empty()) return;
  std::sort(bp_conns.begin(), bp_conns.end());
  int cur_idx = -1;
  for (int i = 0; i < static_cast<int>(bp_conns.size()); ++i) {
    if (canvas_model_.EnsureSignal(bp_conns[static_cast<std::size_t>(i)])
            .breakpoint_hit) {
      cur_idx = i;
      canvas_model_.EnsureSignal(bp_conns[static_cast<std::size_t>(i)])
          .breakpoint_hit = false;
    }
  }
  const int next_idx = (cur_idx + 1) % static_cast<int>(bp_conns.size());
  const localroute::Id hit_cid = bp_conns[static_cast<std::size_t>(next_idx)];
  canvas_model_.EnsureSignal(hit_cid).breakpoint_hit = true;
  compilation_visual_preview_enabled_ = true;
  update();
}

void CanvasWidget::ShowViewmarksMenu(const QPoint& global_pos) {
  auto load_personal_viewmarks = []() -> std::vector<Viewmark> {
    std::vector<Viewmark> out;
    auto settings = canvas::core::ConfigService::CreateSettings();
    const int n = settings->beginReadArray(QStringLiteral("personal_viewmarks"));
    for (int i = 0; i < n; ++i) {
      settings->setArrayIndex(i);
      Viewmark vm;
      vm.id = settings->value(QStringLiteral("id")).toString().toStdString();
      vm.name = settings->value(QStringLiteral("name")).toString().toStdString();
      vm.is_model = false;
      vm.page_id = static_cast<localroute::Id>(
          settings->value(QStringLiteral("page_id")).toULongLong());
      for (const QVariant& v :
           settings->value(QStringLiteral("stack")).toList()) {
        vm.navigation_stack.push_back(
            static_cast<localroute::Id>(v.toULongLong()));
      }
      vm.zoom = settings->value(QStringLiteral("zoom"), 1.0).toDouble();
      vm.pan_x = settings->value(QStringLiteral("pan_x"), 0.0).toDouble();
      vm.pan_y = settings->value(QStringLiteral("pan_y"), 0.0).toDouble();
      if (!vm.name.empty()) out.push_back(std::move(vm));
    }
    settings->endArray();
    return out;
  };
  auto save_personal_viewmarks = [](const std::vector<Viewmark>& vms) {
    auto settings = canvas::core::ConfigService::CreateSettings();
    settings->beginWriteArray(QStringLiteral("personal_viewmarks"),
                              static_cast<int>(vms.size()));
    for (int i = 0; i < static_cast<int>(vms.size()); ++i) {
      const Viewmark& vm = vms[static_cast<std::size_t>(i)];
      settings->setArrayIndex(i);
      settings->setValue(QStringLiteral("id"), QString::fromStdString(vm.id));
      settings->setValue(QStringLiteral("name"), QString::fromStdString(vm.name));
      settings->setValue(QStringLiteral("page_id"),
                         static_cast<qulonglong>(vm.page_id));
      QVariantList st;
      for (localroute::Id pid : vm.navigation_stack) {
        st.append(static_cast<qulonglong>(pid));
      }
      settings->setValue(QStringLiteral("stack"), st);
      settings->setValue(QStringLiteral("zoom"), vm.zoom);
      settings->setValue(QStringLiteral("pan_x"), vm.pan_x);
      settings->setValue(QStringLiteral("pan_y"), vm.pan_y);
    }
    settings->endArray();
  };

  QMenu menu(this);
  QAction* open_gallery = menu.addAction("Open Viewmarks Gallery...");
  menu.addSeparator();
  QAction* add_personal = menu.addAction("Viewmark This View (Personal)");
  QAction* add_model = menu.addAction("Viewmark This View (Model)");
  menu.addSeparator();
  std::vector<Viewmark> personal_vms = load_personal_viewmarks();
  std::vector<Viewmark> combined;
  combined.reserve(personal_vms.size() + viewmarks_.size());
  combined.insert(combined.end(), personal_vms.begin(), personal_vms.end());
  combined.insert(combined.end(), viewmarks_.begin(), viewmarks_.end());
  std::vector<std::pair<QAction*, std::size_t>> jump_actions;
  for (std::size_t i = 0; i < combined.size(); ++i) {
    const Viewmark& vm = combined[i];
    QAction* a = menu.addAction(
        QString("%1  %2").arg(
            vm.is_model ? QStringLiteral("[Model]")
                        : QStringLiteral("[Personal]"),
            QString::fromUtf8(vm.name.c_str())));
    jump_actions.emplace_back(a, i);
  }
  QAction* chosen = menu.exec(global_pos);
  if (!chosen) return;
  if (chosen == open_gallery) {
    OpenViewmarksGallery();
    return;
  }
  if (chosen == add_personal || chosen == add_model) {
    bool ok = false;
    const QString name = QInputDialog::getText(
        this, QStringLiteral("New Viewmark"), QStringLiteral("Viewmark name:"),
        QLineEdit::Normal,
        QString("View %1").arg(combined.size() + 1), &ok);
    if (ok && !name.trimmed().isEmpty()) {
      Viewmark vm;
      vm.id = std::to_string(combined.size() + 1);
      vm.name = name.trimmed().toUtf8().toStdString();
      vm.is_model = (chosen == add_model);
      vm.page_id = current_page_id_;
      vm.navigation_stack = navigation_stack_;
      vm.zoom = zoom_;
      vm.pan_x = pan_offset_.x();
      vm.pan_y = pan_offset_.y();
      if (vm.is_model) {
        viewmarks_.push_back(std::move(vm));
      } else {
        personal_vms.push_back(std::move(vm));
        save_personal_viewmarks(personal_vms);
      }
    }
    return;
  }
  for (const auto& pair : jump_actions) {
    if (pair.first == chosen) {
      const Viewmark& vm = combined[pair.second];
      if (vm.page_id != current_page_id_) {
        SaveCurrentPage();
        const auto page_it = saved_pages_.find(vm.page_id);
        if (page_it == saved_pages_.end()) {
          return;
        }
        navigation_stack_ = vm.navigation_stack;
        current_page_id_ = vm.page_id;
        ActivatePage(*page_it->second);
        emit BreadcrumbChanged(BuildBreadcrumb());
      }
      zoom_ = std::clamp(vm.zoom, interaction_config_.minimum_zoom,
                         interaction_config_.maximum_zoom);
      pan_offset_ = QPointF(vm.pan_x, vm.pan_y);
      UpdateViewportPriority();
      SyncActionBarOverlay();
      update();
      emit StatusChanged();
      break;
    }
  }
}

void CanvasWidget::wheelEvent(QWheelEvent* event) {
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

  // Layer 3 priority: Port magnetic zone (8px/zoom) -> PortWiring / Subsystem
  // port drag.
  const PinHit pin_hit =
      HitTestPin(event->pos(), interaction_config_.port_hit_radius_px);
  if (pin_hit.valid) {
    const CanvasBlockState* bv = canvas_model_.FindBlock(pin_hit.block_id);
    if ((event->modifiers() & Qt::AltModifier) && bv &&
        !bv->has_mask && !bv->protected_or_unloaded_model &&
        (bv->shape == BlockShape::kSubsystem ||
         bv->shape == BlockShape::kModelReference)) {
      move_port_block_id_ = pin_hit.block_id;
      move_port_pin_id_ = pin_hit.pin_id;
      move_port_old_pins_ = ActiveView().block(pin_hit.block_id).pins;
      drag_kind_ = DragKind::kMoveSubsystemPort;
      setCursor(Qt::CrossCursor);
      return;
    }
    drag_kind_ = DragKind::kWiring;
    wire_src_ = pin_hit;
    drag_start_world_ = QPointF(pin_hit.world_pos.x, pin_hit.world_pos.y);
    drag_current_world_ = drag_start_world_;
    hover_pin_ = PinHit{};
    setCursor(Qt::CrossCursor);
    update();
    return;
  }

  // Subsystem 4-edge dynamic '+' port creation on Alt+click (prevents normal
  // click selection/drag from being hijacked).
  localroute::Id sub_edge_bid = 0;
  PinSide sub_edge_side = PinSide::kLeft;
  double sub_edge_frac = 0.5;
  if ((event->modifiers() & Qt::AltModifier) &&
      HitTestSubsystemEdge(event->pos(), &sub_edge_bid, &sub_edge_side,
                           &sub_edge_frac)) {
    AddSubsystemEdgePort(sub_edge_bid, sub_edge_side, sub_edge_frac);
    return;
  }

  // Multi-input left edge '+' hover drag-out to add new input port and wire.
  localroute::Id dyn_plus_bid = 0;
  if (HitTestMultiInputDynamicEdge(event->pos(), &dyn_plus_bid)) {
    const auto bit = ActiveView().all_blocks().find(dyn_plus_bid);
    if (bit != ActiveView().all_blocks().end()) {
      const QPointF w = ScreenToWorld(event->pos());
      drag_kind_ = DragKind::kWiring;
      dynamic_plus_block_id_ = dyn_plus_bid;
      wire_src_ = {true, dyn_plus_bid, 0,
                   localroute::Point{bit->second.rect.l, w.y()}};
      drag_start_world_ = QPointF(wire_src_.world_pos.x, wire_src_.world_pos.y);
      drag_current_world_ = w;
      hover_pin_ = PinHit{};
      hover_branch_target_ = BranchTargetHit{};
      setCursor(canvas_cursors::ArrowPlusBoxCursor());
      update();
      return;
    }
  }

  // Signal label or Block name label drag / slow-second-click inline rename.
  localroute::Id lbl_cid = 0;
  if (HitTestSignalLabel(event->pos(), &lbl_cid)) {
    drag_seg_conn_id_ = lbl_cid;
    move_label_block_id_ = 0;
    drag_duplicate_ = (event->modifiers() & Qt::ControlModifier) != 0;
    drag_kind_ = DragKind::kMoveLabel;
    drag_start_world_ = ScreenToWorld(event->pos());
    pending_dup_cmd_ = EditPayload{};
    if (const CanvasSignalState* sig = canvas_model_.FindSignal(lbl_cid)) {
      pending_dup_cmd_.signal_visuals.emplace_back(lbl_cid, *sig);
    }
    return;
  }
  localroute::Id name_bid = 0;
  if (HitTestBlockNameLabel(event->pos(), &name_bid)) {
    const qint64 now = fps_clock_.elapsed();
    if (selected_blocks_.count(name_bid) &&
        click_selected_candidate_block_ == name_bid &&
        now - click_selected_time_ms_ >= 350 &&
        now - click_selected_time_ms_ <= 1800) {
      click_selected_candidate_block_ = 0;
      const CanvasBlockState* vis = canvas_model_.FindBlock(name_bid);
      const auto bit = ActiveView().all_blocks().find(name_bid);
      if (vis && bit != ActiveView().all_blocks().end()) {
        const localroute::Rect& r = bit->second.rect;
        const double y =
            vis->name_placement == NamePlacement::kAbove ? r.t - 18.0 : r.b + 2.0;
        BeginInlineEdit(EditPayload::TextTarget::kBlockName, name_bid,
                        WorldToScreen(QPointF((r.l + r.r) * 0.5, y)), vis->name);
      }
      return;
    }
    drag_seg_conn_id_ = 0;
    move_label_block_id_ = name_bid;
    drag_kind_ = DragKind::kMoveLabel;
    pending_dup_cmd_ = EditPayload{};
    if (const CanvasBlockState* blk = canvas_model_.FindBlock(name_bid)) {
      pending_dup_cmd_.pin_block_id = name_bid;
      pending_dup_cmd_.old_block_visual = *blk;
      pending_dup_cmd_.has_block_visual = true;
    }
    return;
  }

  // Block hit (or multi-select bounding box border).
  const QPointF world_pos = ScreenToWorld(event->pos());
  const localroute::Id hit = HitTestBlock(world_pos);
  const auto& view = ActiveView();

  if (hit != std::numeric_limits<localroute::Id>::max()) {
    focused_block_id_ = hit;
    if (selection_mode_) {
      update();
      return;
    }
    const CanvasBlockState* hit_vis = canvas_model_.FindBlock(hit);
    if (hit_vis && hit_vis->kind == BlockKind::kBusSelector &&
        !(event->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier)) &&
        view.all_blocks().count(hit)) {
      const localroute::Rect& br = view.block(hit).rect;
      const double right_sx = WorldToScreen(QPointF(br.r, 0.0)).x();
      if (event->pos().x() >= right_sx - 12.0 &&
          event->pos().x() <= right_sx + 10.0) {
        OpenBusElementPicker(hit, event->pos());
        return;
      }
    }
    if (hit_vis &&
        (hit_vis->shape == BlockShape::kGoto ||
         hit_vis->shape == BlockShape::kFrom) &&
        (event->modifiers() & Qt::ControlModifier) &&
        (event->modifiers() & Qt::ShiftModifier)) {
      goto_tear_off_active_ = true;
      goto_tear_off_source_id_ = hit;
      drag_kind_ = DragKind::kMoveBlocks;
      drag_start_world_ = world_pos;
      drag_current_world_ = world_pos;
      drag_initial_rects_.clear();
      setCursor(canvas_cursors::ArrowPlusBoxCursor());
      update();
      return;
    }
    // Branch Gesture #4: selected wire + Ctrl+Click target block -> branch!
    if ((event->modifiers() & Qt::ControlModifier) &&
        selected_blocks_.empty() && highlighted_conns_.size() == 1 &&
        TryBranchToTargetBlock(*highlighted_conns_.begin(), hit)) {
      return;
    }

    canvas_model_.ClearHealingPrompts();
    const bool already_single =
        !(event->modifiers() &
          (Qt::ControlModifier | Qt::ShiftModifier | Qt::AltModifier)) &&
        !space_pressed_ && selected_blocks_.size() == 1 &&
        selected_blocks_.count(hit) == 1;
    reference_block_id_ = hit;
    active_guides_.clear();
    drag_initial_rects_.clear();

    if (event->modifiers() & Qt::ControlModifier) {
      ctrl_dup_armed_ = true;
      drag_duplicate_ = true;
      ctrl_click_block_ = hit;
      ctrl_press_screen_ = event->pos();
      ctrl_click_was_selected_ = selected_blocks_.count(hit) != 0;
      has_pending_dup_cmd_ = false;
      drag_kind_ = DragKind::kMoveBlocks;
      drag_start_world_ = world_pos;
      if (ctrl_click_was_selected_) {
        for (localroute::Id id : selected_blocks_) {
          const auto bit = view.all_blocks().find(id);
          if (bit != view.all_blocks().end()) {
            drag_initial_rects_.emplace(id, bit->second.rect);
          }
        }
      } else {
        const auto bit = view.all_blocks().find(hit);
        if (bit != view.all_blocks().end()) {
          drag_initial_rects_.emplace(hit, bit->second.rect);
        }
      }
      return;
    }
    ctrl_dup_armed_ = false;
    has_pending_dup_cmd_ = false;
    if (shift_at_press_) {
      if (!selected_blocks_.count(hit)) {
        selected_blocks_.insert(hit);
      } else if (selected_blocks_.size() > 1) {
        // Defer Shift-deselect until release without drag so Shift+drag
        // moves and disconnects the full multi-selection.
        shift_click_toggle_pending_ = true;
        shift_click_block_ = hit;
      }
    } else if (!selected_blocks_.count(hit)) {
      selected_blocks_.clear();
      selected_blocks_.insert(hit);
    }
    pressed_already_single_selected_block_ = already_single;
    pressed_single_block_id_ = already_single ? hit : 0;
    click_selected_candidate_block_ = hit;
    click_selected_time_ms_ = fps_clock_.elapsed();
    reference_block_id_ = hit;
    drag_kind_ = DragKind::kMoveBlocks;
    drag_start_world_ = world_pos;
    highlighted_conns_.clear();
    selected_dangling_ids_.clear();
    for (localroute::Id id : selected_blocks_) {
      const auto bit = view.all_blocks().find(id);
      if (bit != view.all_blocks().end()) {
        drag_initial_rects_.emplace(id, bit->second.rect);
      }
    }
    if (drag_initial_rects_.size() == 1 && !shift_at_press_) {
      ComputePreserveAlignmentBaseline(hit);
    }
    CaptureInternalDragRoutes();
    UpdateViewportPriority();
    SetHintsMode(HintsMode::kMovement);
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  // Multi-selection group bounding box border drags all selected blocks.
  if (HitTestMultiSelectBorder(event->pos())) {
    drag_kind_ = DragKind::kMoveBlocks;
    drag_start_world_ = world_pos;
    drag_initial_rects_.clear();
    for (localroute::Id id : selected_blocks_) {
      if (view.all_blocks().count(id)) {
        drag_initial_rects_.emplace(id, view.block(id).rect);
      }
    }
    CaptureInternalDragRoutes();
    return;
  }

  // Layer 2: Wire vertex Shift+Drag diagonal edit (VertexDragging).
  localroute::Id vtx_cid = 0;
  std::size_t vtx_idx = 0;
  if ((event->modifiers() & Qt::ShiftModifier) &&
      HitTestWireVertex(event->pos(), &vtx_cid, &vtx_idx)) {
    const auto rit = view.all_routes().find(vtx_cid);
    if (rit != view.all_routes().end()) {
      seg_drag_before_routes_.clear();
      seg_drag_before_routes_.emplace_back(vtx_cid, rit->second);
      drag_seg_conn_id_ = vtx_cid;
      drag_vertex_index_ = vtx_idx;
      drag_kind_ = DragKind::kMoveVertex;
      selected_blocks_.clear();
      highlighted_conns_.clear();
      highlighted_conns_.insert(vtx_cid);
      return;
    }
  }

  // Layer 2: Wire segment hit (Ctrl+Drag branch #1 vs orthogonal segment drag).
  localroute::Id seg_cid = 0;
  std::size_t seg_idx = 0;
  bool seg_vert = false;
  if (HitTestWireSegment(event->pos(), &seg_cid, &seg_idx, &seg_vert)) {
    const auto cit = view.all_conns().find(seg_cid);
    const auto rit = view.all_routes().find(seg_cid);
    if ((event->modifiers() & Qt::ControlModifier) &&
        cit != view.all_conns().end() && rit != view.all_routes().end() &&
        seg_idx + 1 < rit->second.points.size()) {
      const localroute::Conn& base = cit->second;
      const auto& p0 = rit->second.points[seg_idx];
      const auto& p1 = rit->second.points[seg_idx + 1];
      localroute::Point branch_pt =
          seg_vert ? localroute::Point{p0.x,
                                       std::clamp(world_pos.y(),
                                                  std::min(p0.y, p1.y),
                                                  std::max(p0.y, p1.y))}
                   : localroute::Point{std::clamp(world_pos.x(),
                                                  std::min(p0.x, p1.x),
                                                  std::max(p0.x, p1.x)),
                                       p0.y};
      drag_kind_ = DragKind::kWiring;
      wire_src_ = {true, base.src, base.sp, branch_pt};
      drag_start_world_ = QPointF(branch_pt.x, branch_pt.y);
      drag_current_world_ = drag_start_world_;
      hover_pin_ = PinHit{};
      setCursor(Qt::CrossCursor);
      update();
      return;
    }

    seg_drag_before_routes_.clear();
    if (cit != view.all_conns().end()) {
      const localroute::Conn& base = cit->second;
      for (localroute::Id sib_cid : view.adjacent_conns(base.src)) {
        const auto scit = view.all_conns().find(sib_cid);
        const auto srit = view.all_routes().find(sib_cid);
        if (scit != view.all_conns().end() && srit != view.all_routes().end() &&
            scit->second.src == base.src && scit->second.sp == base.sp) {
          seg_drag_before_routes_.emplace_back(sib_cid, srit->second);
        }
      }
    }
    selected_blocks_.clear();
    highlighted_conns_.clear();
    selected_dangling_ids_.clear();
    highlighted_conns_.insert(seg_cid);
    drag_kind_ = DragKind::kMoveSegment;
    drag_seg_conn_id_ = seg_cid;
    drag_seg_index_ = seg_idx;
    drag_seg_is_vertical_ = seg_vert;
    setCursor(seg_vert ? Qt::SizeHorCursor : Qt::SizeVerCursor);
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  localroute::Id hit_cid = 0;
  if ((event->modifiers() & Qt::ControlModifier) &&
      HitTestWire(event->pos(), &hit_cid)) {
    const auto cit = view.all_conns().find(hit_cid);
    const auto rit = view.all_routes().find(hit_cid);
    if (cit != view.all_conns().end() && rit != view.all_routes().end() &&
        rit->second.points.size() >= 2) {
      const auto& pts = rit->second.points;
      localroute::Point branch_pt = pts.front();
      double best_d2 = std::numeric_limits<double>::max();
      for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
        const localroute::Point pr = ProjectPointToSeg(
            world_pos, QPointF(pts[i].x, pts[i].y),
            QPointF(pts[i + 1].x, pts[i + 1].y));
        const double d2 = (world_pos.x() - pr.x) * (world_pos.x() - pr.x) +
                          (world_pos.y() - pr.y) * (world_pos.y() - pr.y);
        if (d2 < best_d2) {
          best_d2 = d2;
          branch_pt = pr;
        }
      }
      drag_kind_ = DragKind::kWiring;
      wire_src_ = {true, cit->second.src, cit->second.sp, branch_pt};
      drag_start_world_ = QPointF(branch_pt.x, branch_pt.y);
      drag_current_world_ = drag_start_world_;
      hover_pin_ = PinHit{};
      setCursor(Qt::CrossCursor);
      update();
      return;
    }
  }
  if (!(event->modifiers() & Qt::ControlModifier) &&
      HitTestWire(event->pos(), &hit_cid)) {
    selected_blocks_.clear();
    highlighted_conns_.clear();
    selected_dangling_ids_.clear();
    highlighted_conns_.insert(hit_cid);
    if (simulation_visual_preview_enabled_) {
      CanvasSignalState& s = canvas_model_.EnsureSignal(hit_cid);
      s.simulation_value_visible = !s.simulation_value_visible;
    }
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  localroute::Id hit_dangling = 0;
  if (HitTestDanglingSignal(event->pos(), &hit_dangling)) {
    selected_blocks_.clear();
    highlighted_conns_.clear();
    selected_area_id_ = 0;
    if (shift_at_press_) {
      if (!selected_dangling_ids_.insert(hit_dangling).second) {
        selected_dangling_ids_.erase(hit_dangling);
      }
    } else {
      selected_dangling_ids_.clear();
      selected_dangling_ids_.insert(hit_dangling);
    }
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  // Non-area Annotations.
  const localroute::Id ann_id = HitTestAnnotation(world_pos, false);
  if (ann_id != 0) {
    for (const CanvasAnnotation& a : canvas_model_.annotations()) {
      if (a.id == ann_id) {
        if ((event->modifiers() & Qt::AltModifier) &&
            event->button() == Qt::LeftButton) {
          alt_ann_connector_active_ = true;
          alt_ann_connector_id_ = ann_id;
          active_annotation_id_ = ann_id;
          drag_start_world_ = world_pos;
          drag_kind_ = DragKind::kMoveAnnotation;
          setCursor(Qt::CrossCursor);
          return;
        }
        if (!a.link_url.empty() && event->button() == Qt::LeftButton) {
          last_clicked_annotation_link_ = QString::fromUtf8(
              a.link_url.data(), static_cast<int>(a.link_url.size()));
          emit AnnotationLinkClicked(last_clicked_annotation_link_);
        }
        active_annotation_id_ = ann_id;
        annotation_drag_initial_rect_ = a.rect;
        drag_start_world_ = world_pos;
        drag_kind_ = DragKind::kMoveAnnotation;
        return;
      }
    }
  }

  // Layer 1: Area 6px grip edge drag.
  int area_edge = -1;
  const localroute::Id area_id = HitTestAreaGrip(event->pos(), &area_edge);
  if (area_id != 0) {
    for (const CanvasAnnotation& a : canvas_model_.annotations()) {
      if (a.id == area_id) {
        selected_area_id_ = area_id;
        active_annotation_id_ = area_id;
        annotation_drag_initial_rect_ = a.rect;
        drag_start_world_ = world_pos;
        drag_kind_ = DragKind::kMoveArea;
        area_drag_move_contents_ = !(event->modifiers() & Qt::AltModifier);
        area_drag_duplicate_ = (event->modifiers() & Qt::ControlModifier) != 0;
        area_dup_spawned_ = false;
        area_drag_block_ids_.clear();
        area_drag_block_initial_.clear();
        area_drag_ann_initial_.clear();
        area_drag_before_routes_.clear();
        if (area_drag_move_contents_ || area_drag_duplicate_) {
          for (const auto& kv : view.all_blocks()) {
            const localroute::Rect& br = kv.second.rect;
            if (br.l >= a.rect.l && br.r <= a.rect.r && br.t >= a.rect.t &&
                br.b <= a.rect.b) {
              area_drag_block_ids_.push_back(kv.first);
              area_drag_block_initial_.emplace(kv.first, br);
            }
          }
          for (const CanvasAnnotation& child : canvas_model_.annotations()) {
            if (child.id == area_id) continue;
            if (child.rect.l >= a.rect.l && child.rect.r <= a.rect.r &&
                child.rect.t >= a.rect.t && child.rect.b <= a.rect.b) {
              area_drag_ann_initial_.emplace_back(child.id, child.rect);
            }
          }
          std::unordered_set<localroute::Id> seen_conns;
          for (localroute::Id bid : area_drag_block_ids_) {
            for (localroute::Id cid : view.adjacent_conns(bid)) {
              if (!seen_conns.insert(cid).second) continue;
              const auto rit = view.all_routes().find(cid);
              if (rit != view.all_routes().end()) {
                area_drag_before_routes_.emplace_back(cid, rit->second);
              }
            }
          }
        }
        if (!area_drag_duplicate_) {
          selected_blocks_.clear();
          highlighted_conns_.clear();
          selected_dangling_ids_.clear();
        }
        SyncActionBarOverlay();
        update();
        return;
      }
    }
  }

  // Empty space (including interior of multi-select bounding box & Area body):
  // rubber-band marquee selection.
  if (selection_mode_) {
    focused_block_id_ = 0;
    update();
    return;
  }
  if (!(event->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier))) {
    selected_blocks_.clear();
    highlighted_conns_.clear();
    selected_dangling_ids_.clear();
    selected_area_id_ = 0;
  }
  marquee_additive_ =
      (event->modifiers() & (Qt::ControlModifier | Qt::ShiftModifier)) != 0;
  has_empty_box_cue_ = false;
  drag_kind_ = DragKind::kRubberBand;
  drag_start_world_ = world_pos;
  drag_current_world_ = world_pos;
  SyncActionBarOverlay();
  update();
  emit SelectionChanged();
}

void CanvasWidget::mouseMoveEvent(QMouseEvent* event) {
  const QPointF pos = event->pos();
  UpdateEdgeScrollTimer(pos, event->modifiers(), event->buttons());

  if (drag_kind_ == DragKind::kPan) {
    const QPointF delta = pos - last_mouse_pos_;
    last_mouse_pos_ = pos;
    pan_offset_ += delta;
    UpdateViewportPriority();
    update();
    return;
  }
  if (drag_kind_ == DragKind::kMinimapPan) {
    const QRectF raw_map = MinimapRect().adjusted(8.0, 8.0, -8.0, -8.0);
    const double wb_w = std::max(1.0, world_bounds_.r - world_bounds_.l);
    const double wb_h = std::max(1.0, world_bounds_.b - world_bounds_.t);
    const double scale =
        std::min(raw_map.width() / wb_w, raw_map.height() / wb_h);
    const QRectF map(raw_map.center().x() - wb_w * scale * 0.5,
                     raw_map.center().y() - wb_h * scale * 0.5, wb_w * scale,
                     wb_h * scale);
    const double nx =
        std::clamp((pos.x() - map.left()) / std::max(1.0, map.width()), 0.0,
                   1.0);
    const double ny =
        std::clamp((pos.y() - map.top()) / std::max(1.0, map.height()), 0.0,
                   1.0);
    QPointF target_center(world_bounds_.l + nx * wb_w,
                          world_bounds_.t + ny * wb_h);
    if (minimap_pan_has_offset_) {
      target_center += minimap_pan_grab_offset_world_;
    }
    PanViewportCenterTo(target_center);
    last_mouse_pos_ = pos;
    return;
  }
  if (drag_kind_ == DragKind::kRightPress) {
    const QPointF delta = pos - right_press_screen_;
    const double threshold = QApplication::startDragDistance();
    if (delta.x() * delta.x() + delta.y() * delta.y() < threshold * threshold) {
      return;
    }
    right_drag_exceeded_ = true;
    if (right_target_block_id_ != std::numeric_limits<localroute::Id>::max()) {
      const auto& view = ActiveView();
      ctrl_dup_armed_ = true;
      drag_duplicate_ = true;
      ctrl_click_block_ = right_target_block_id_;
      ctrl_press_screen_ = right_press_screen_;
      ctrl_click_was_selected_ =
          selected_blocks_.count(right_target_block_id_) != 0;
      has_pending_dup_cmd_ = false;
      drag_initial_rects_.clear();
      if (ctrl_click_was_selected_) {
        for (localroute::Id id : selected_blocks_) {
          if (view.all_blocks().count(id)) {
            drag_initial_rects_.emplace(id, view.block(id).rect);
          }
        }
      } else if (view.all_blocks().count(right_target_block_id_)) {
        drag_initial_rects_.emplace(right_target_block_id_,
                                    view.block(right_target_block_id_).rect);
      }
      drag_start_world_ = right_press_world_;
      drag_kind_ = DragKind::kMoveBlocks;
      mouseMoveEvent(event);
      return;
    }
    if (right_target_conn_id_ != 0) {
      const auto& view = ActiveView();
      const auto conn = view.all_conns().find(right_target_conn_id_);
      const auto route = view.all_routes().find(right_target_conn_id_);
      if (conn != view.all_conns().end() && route != view.all_routes().end() &&
          route->second.points.size() >= 2) {
        const auto& pts = route->second.points;
        const QPointF world = ScreenToWorld(pos);
        localroute::Point branch = pts.front();
        double best_d2 = std::numeric_limits<double>::max();
        for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
          const localroute::Point pr = ProjectPointToSeg(
              right_press_world_, QPointF(pts[i].x, pts[i].y),
              QPointF(pts[i + 1].x, pts[i + 1].y));
          const double d2 = (right_press_world_.x() - pr.x) *
                                (right_press_world_.x() - pr.x) +
                            (right_press_world_.y() - pr.y) *
                                (right_press_world_.y() - pr.y);
          if (d2 < best_d2) {
            best_d2 = d2;
            branch = pr;
          }
        }
        wire_src_ = {true, conn->second.src, conn->second.sp, branch};
        drag_start_world_ = QPointF(branch.x, branch.y);
        drag_current_world_ = world;
        hover_pin_ = HitTestPin(pos, interaction_config_.port_hit_radius_px);
        drag_kind_ = DragKind::kWiring;
        setCursor(Qt::CrossCursor);
        update();
        return;
      }
    }
    drag_kind_ = DragKind::kNone;
    return;
  }
  last_mouse_pos_ = pos;

  if (drag_kind_ == DragKind::kResizeBlock) {
    UpdateBlockResize(pos, event->modifiers());
    return;
  }
  if (drag_kind_ == DragKind::kMoveSubsystemPort) {
    UpdateSubsystemPortMove(pos);
    return;
  }
  if (drag_kind_ == DragKind::kReattachEndpoint) {
    UpdateReattachEndpointDrag(pos);
    return;
  }
  if (drag_kind_ == DragKind::kMoveVertex) {
    UpdateVertexDiagonalDrag(pos, event->modifiers());
    return;
  }
  if (drag_kind_ == DragKind::kMoveAnnotation) {
    const QPointF w = ScreenToWorld(pos);
    const double dx = w.x() - drag_start_world_.x();
    const double dy = w.y() - drag_start_world_.y();
    for (CanvasAnnotation& a : canvas_model_.annotations()) {
      if (a.id == active_annotation_id_) {
        a.rect = {annotation_drag_initial_rect_.l + dx,
                  annotation_drag_initial_rect_.t + dy,
                  annotation_drag_initial_rect_.r + dx,
                  annotation_drag_initial_rect_.b + dy};
        break;
      }
    }
    update();
    return;
  }
  if (drag_kind_ == DragKind::kMoveArea) {
    const QPointF w = ScreenToWorld(pos);
    const double dx = w.x() - drag_start_world_.x();
    const double dy = w.y() - drag_start_world_.y();
    if (area_drag_duplicate_ && !area_dup_spawned_) {
      const QPointF delta_px = pos - WorldToScreen(drag_start_world_);
      const double threshold = QApplication::startDragDistance();
      if (delta_px.x() * delta_px.x() + delta_px.y() * delta_px.y() <
          threshold * threshold) {
        return;
      }
      area_dup_spawned_ = true;
      pending_dup_cmd_ = EditPayload{};
      pending_dup_cmd_.kind = EditPayload::Kind::kAddItems;
      pending_dup_cmd_.before_annotations = canvas_model_.annotations();

      CanvasAnnotation new_area;
      for (const CanvasAnnotation& a : canvas_model_.annotations()) {
        if (a.id == active_annotation_id_) {
          new_area = a;
          break;
        }
      }
      new_area.id = next_annotation_id_++;
      new_area.z_order = canvas_model_.NextZOrder();
      annotation_drag_initial_rect_ = new_area.rect;
      active_annotation_id_ = new_area.id;
      selected_area_id_ = new_area.id;
      canvas_model_.annotations().push_back(new_area);

      std::vector<std::pair<localroute::Id, localroute::Rect>> new_child_anns;
      for (const auto& ca : area_drag_ann_initial_) {
        for (const CanvasAnnotation& orig_a : pending_dup_cmd_.before_annotations) {
          if (orig_a.id == ca.first) {
            CanvasAnnotation copy_a = orig_a;
            copy_a.id = next_annotation_id_++;
            copy_a.z_order = canvas_model_.NextZOrder();
            new_child_anns.emplace_back(copy_a.id, copy_a.rect);
            canvas_model_.annotations().push_back(std::move(copy_a));
            break;
          }
        }
      }
      area_drag_ann_initial_ = std::move(new_child_anns);

      const auto& view = ActiveView();
      std::unordered_map<localroute::Id, localroute::Id> old_to_new;
      std::unordered_map<localroute::Id, localroute::Rect> new_blk_init;
      std::vector<localroute::Id> new_blk_ids;
      for (localroute::Id old_bid : area_drag_block_ids_) {
        const auto bit = view.all_blocks().find(old_bid);
        if (bit == view.all_blocks().end()) continue;
        localroute::Block copy = bit->second;
        copy.id = next_block_id_++;
        old_to_new.emplace(old_bid, copy.id);
        new_blk_init.emplace(copy.id, copy.rect);
        new_blk_ids.push_back(copy.id);
        pending_dup_cmd_.blocks.push_back(copy);
        if (const CanvasBlockState* old_vis = canvas_model_.FindBlock(old_bid)) {
          CanvasBlockState copy_vis = *old_vis;
          copy_vis.name = canvas_model_.UniqueCopyName(copy_vis.name);
          copy_vis.z_order = canvas_model_.NextZOrder();
          canvas_model_.EnsureBlock(copy.id, copy_vis.name) = copy_vis;
          pending_dup_cmd_.block_visuals.emplace_back(copy.id, copy_vis);
        }
        AddBlockIncremental(std::move(copy));
      }
      std::unordered_set<localroute::Id> seen_conns;
      for (localroute::Id old_bid : area_drag_block_ids_) {
        for (localroute::Id cid : view.adjacent_conns(old_bid)) {
          if (!seen_conns.insert(cid).second) continue;
          const auto cit = view.all_conns().find(cid);
          if (cit == view.all_conns().end()) continue;
          const auto sit = old_to_new.find(cit->second.src);
          const auto dit = old_to_new.find(cit->second.dst);
          if (sit != old_to_new.end() && dit != old_to_new.end()) {
            const localroute::Conn nc{next_conn_id_++, sit->second,
                                      cit->second.sp, dit->second,
                                      cit->second.dp};
            pending_dup_cmd_.conns.push_back(nc);
            if (const CanvasSignalState* ov = canvas_model_.FindSignal(cid)) {
              CanvasSignalState cv = *ov;
              canvas_model_.EnsureSignal(nc.id) = cv;
              pending_dup_cmd_.signal_visuals.emplace_back(nc.id, cv);
            }
          }
        }
      }
      for (const localroute::Conn& nc : pending_dup_cmd_.conns) {
        AddConnectorIncremental(nc);
      }
      area_drag_block_ids_ = std::move(new_blk_ids);
      area_drag_block_initial_ = std::move(new_blk_init);
      area_drag_before_routes_.clear();
      pending_dup_cmd_.after_annotations = canvas_model_.annotations();
      has_pending_dup_cmd_ = true;
    }

    for (CanvasAnnotation& a : canvas_model_.annotations()) {
      if (a.id == active_annotation_id_) {
        a.rect = {annotation_drag_initial_rect_.l + dx,
                  annotation_drag_initial_rect_.t + dy,
                  annotation_drag_initial_rect_.r + dx,
                  annotation_drag_initial_rect_.b + dy};
        continue;
      }
      for (const auto& child : area_drag_ann_initial_) {
        if (a.id == child.first) {
          a.rect = {child.second.l + dx, child.second.t + dy,
                    child.second.r + dx, child.second.b + dy};
          break;
        }
      }
    }
    if ((area_drag_move_contents_ || area_dup_spawned_) &&
        !area_drag_block_initial_.empty()) {
      std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
      moves.reserve(area_drag_block_initial_.size());
      for (const auto& kv : area_drag_block_initial_) {
        moves.push_back({kv.first,
                         {kv.second.l + dx, kv.second.t + dy,
                          kv.second.r + dx, kv.second.b + dy}});
      }
      ApplyBlockMovesDelta(moves);
    }
    update();
    return;
  }
  if (drag_kind_ == DragKind::kMoveLabel) {
    const QPointF w = ScreenToWorld(pos);
    if (drag_seg_conn_id_ != 0) {
      if (CanvasSignalState* s = canvas_model_.FindSignal(drag_seg_conn_id_)) {
        const auto rit = ActiveView().all_routes().find(drag_seg_conn_id_);
        if (rit != ActiveView().all_routes().end() &&
            rit->second.points.size() >= 2) {
          const auto& pts = rit->second.points;
          double best_d2 = std::numeric_limits<double>::max();
          double total = 0.0;
          for (std::size_t i = 1; i < pts.size(); ++i) {
            total += std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
          }
          double accum = 0.0;
          double best_t = 0.5;
          localroute::Point best_proj = pts.front();
          for (std::size_t i = 1; i < pts.size(); ++i) {
            const double len =
                std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
            const localroute::Point pr =
                ProjectPointToSeg(w, QPointF(pts[i - 1].x, pts[i - 1].y),
                                  QPointF(pts[i].x, pts[i].y));
            const double d2 = (w.x() - pr.x) * (w.x() - pr.x) +
                              (w.y() - pr.y) * (w.y() - pr.y);
            if (d2 < best_d2 && len > 1e-6) {
              best_d2 = d2;
              best_proj = pr;
              const double seg_t =
                  std::hypot(pr.x - pts[i - 1].x, pr.y - pts[i - 1].y) / len;
              best_t = total > 1e-6 ? (accum + seg_t * len) / total : 0.5;
            }
            accum += len;
          }
          const double clamped_t = std::clamp(best_t, 0.05, 0.95);
          if (drag_duplicate_) {
            const std::size_t base_count =
                pending_dup_cmd_.signal_visuals.empty()
                    ? 0
                    : pending_dup_cmd_.signal_visuals.front()
                          .second.extra_labels.size();
            const std::string lbl =
                s->name.empty()
                    ? QString("sig%1").arg(drag_seg_conn_id_).toStdString()
                    : s->name;
            if (s->extra_labels.size() <= base_count) {
              s->extra_labels.emplace_back(lbl, clamped_t);
            } else {
              s->extra_labels.back().second = clamped_t;
            }
          } else {
            s->label_t = clamped_t;
            const double dx_s = (w.x() - best_proj.x) * zoom_;
            const double dy_s = (w.y() - best_proj.y) * zoom_;
            // Snap signal label neatly to one of 4 sides around anchor.
            if (std::abs(dx_s) > std::abs(dy_s)) {
              s->label_dx = dx_s >= 0 ? 10.0 : -46.0;
              s->label_dy = 4.0;
            } else {
              s->label_dx = -16.0;
              s->label_dy = dy_s >= 0 ? 14.0 : -10.0;
            }
            s->label_offset_custom = true;
          }
        }
      }
    } else if (move_label_block_id_ != 0 &&
               ActiveView().all_blocks().count(move_label_block_id_)) {
      const localroute::Rect& r = ActiveView().block(move_label_block_id_).rect;
      if (CanvasBlockState* b = canvas_model_.FindBlock(move_label_block_id_)) {
        const double cx = (r.l + r.r) * 0.5;
        const double cy = (r.t + r.b) * 0.5;
        const double nx =
            (w.x() - cx) / std::max(1.0, (r.r - r.l) * 0.5);
        const double ny =
            (w.y() - cy) / std::max(1.0, (r.b - r.t) * 0.5);
        if (std::abs(nx) > std::abs(ny)) {
          b->name_placement =
              nx < 0.0 ? NamePlacement::kLeft : NamePlacement::kRight;
        } else {
          b->name_placement =
              ny < 0.0 ? NamePlacement::kAbove : NamePlacement::kBelow;
        }
      }
    }
    update();
    return;
  }

  if (drag_kind_ == DragKind::kWiring) {
    drag_current_world_ = ScreenToWorld(pos);
    hover_branch_target_ = BranchTargetHit{};
    dynamic_plus_block_id_ = 0;

    const PinHit target =
        HitTestPin(pos, interaction_config_.port_hit_radius_px);
    if (target.valid && (target.block_id != wire_src_.block_id ||
                         target.pin_id != wire_src_.pin_id)) {
      hover_pin_ = target;
      drag_current_world_ = QPointF(target.world_pos.x, target.world_pos.y);
      setCursor(Qt::CrossCursor);
    } else {
      hover_pin_ = PinHit{};
      // Branch Gesture #3: reverse drag from an input port onto an existing
      // wire shows a solder-joint target preview.
      bool src_is_input = (wire_src_.pin_id == 0);
      if (!src_is_input && ActiveView().all_blocks().count(wire_src_.block_id)) {
        for (const auto& p : ActiveView().block(wire_src_.block_id).pins) {
          if (p.id == wire_src_.pin_id) {
            src_is_input = IsInputPinSide(ClassifyPinSide(p));
            break;
          }
        }
      }
      if (wire_src_.pin_id == 0 && target.valid &&
          target.block_id != wire_src_.block_id) {
        // Deferred left-input port accepts compatible output ports.
      }
      if (src_is_input) {
        hover_branch_target_ = FindBranchWireTarget(pos);
        if (hover_branch_target_.valid) {
          drag_current_world_ = QPointF(hover_branch_target_.point.x,
                                        hover_branch_target_.point.y);
        }
      } else {
        // Multi-input dynamic '+' left edge cursor & highlight.
        localroute::Id dyn_bid = 0;
        if (HitTestMultiInputDynamicEdge(pos, &dyn_bid) &&
            dyn_bid != wire_src_.block_id) {
          dynamic_plus_block_id_ = dyn_bid;
          setCursor(canvas_cursors::ArrowPlusBoxCursor());
        } else {
          setCursor(Qt::CrossCursor);
        }
      }
    }
    update();
    return;
  }

  if (drag_kind_ == DragKind::kRubberBand || drag_kind_ == DragKind::kZoomBox ||
      drag_kind_ == DragKind::kCreateAreaBox) {
    drag_current_world_ = ScreenToWorld(pos);
    update();
    return;
  }

  if (drag_kind_ == DragKind::kMoveSegment) {
    UpdateOrthogonalSegmentDrag(pos, event->modifiers());
    return;
  }

  if (drag_kind_ == DragKind::kMoveBlocks && goto_tear_off_active_) {
    drag_current_world_ = ScreenToWorld(pos);
    update();
    return;
  }

  if (drag_kind_ == DragKind::kMoveBlocks && !drag_initial_rects_.empty()) {
    if ((ScreenToWorld(pos) - drag_start_world_).manhattanLength() * zoom_ > 3.0) {
      pressed_already_single_selected_block_ = false;
      pressed_single_block_id_ = 0;
    }
    if (ctrl_dup_armed_) {
      const QPointF delta_px = pos - ctrl_press_screen_;
      const double threshold = QApplication::startDragDistance();
      if (delta_px.x() * delta_px.x() + delta_px.y() * delta_px.y() <
          threshold * threshold) {
        return;
      }
      ctrl_dup_armed_ = false;
      dup_prev_selected_blocks_ = selected_blocks_;
      const auto& view = ActiveView();
      std::unordered_map<localroute::Id, localroute::Id> old_to_new;
      std::unordered_map<localroute::Id, localroute::Rect> new_initial;
      EditPayload dup_cmd;
      dup_cmd.kind = EditPayload::Kind::kAddItems;

      selected_blocks_.clear();
      highlighted_conns_.clear();
      for (const auto& kv : drag_initial_rects_) {
        if (!view.all_blocks().count(kv.first)) continue;
        localroute::Block copy = view.block(kv.first);
        copy.id = next_block_id_++;
        old_to_new.emplace(kv.first, copy.id);
        new_initial.emplace(copy.id, copy.rect);
        selected_blocks_.insert(copy.id);
        dup_cmd.blocks.push_back(copy);
        if (const CanvasBlockState* old_visual =
                canvas_model_.FindBlock(kv.first)) {
          CanvasBlockState copy_visual = *old_visual;
          copy_visual.name = canvas_model_.UniqueCopyName(copy_visual.name);
          copy_visual.z_order = canvas_model_.NextZOrder();
          canvas_model_.EnsureBlock(copy.id, copy_visual.name) = copy_visual;
          dup_cmd.block_visuals.emplace_back(copy.id, copy_visual);
        }
        AddBlockIncremental(std::move(copy));
      }
      std::unordered_set<localroute::Id> seen_dup_conns;
      const auto& all_conns = view.all_conns();
      for (const auto& kv : drag_initial_rects_) {
        for (localroute::Id cid : view.adjacent_conns(kv.first)) {
          if (!seen_dup_conns.insert(cid).second) continue;
          const auto cit = all_conns.find(cid);
          if (cit == all_conns.end()) continue;
          const localroute::Conn& c = cit->second;
          const auto sit = old_to_new.find(c.src);
          const auto dit = old_to_new.find(c.dst);
          if (sit != old_to_new.end() && dit != old_to_new.end()) {
            const localroute::Id new_cid = next_conn_id_++;
            const localroute::Conn new_conn{new_cid, sit->second, c.sp,
                                            dit->second, c.dp};
            dup_cmd.conns.push_back(new_conn);
            if (const CanvasSignalState* old_signal =
                    canvas_model_.FindSignal(c.id)) {
              CanvasSignalState copy_signal = *old_signal;
              canvas_model_.EnsureSignal(new_cid) = copy_signal;
              dup_cmd.signal_visuals.emplace_back(new_cid, copy_signal);
            }
          }
        }
      }
      for (const auto& new_conn : dup_cmd.conns) {
        AddConnectorIncremental(new_conn);
      }
      drag_initial_rects_ = std::move(new_initial);
      CaptureInternalDragRoutes();
      pending_dup_cmd_ = std::move(dup_cmd);
      has_pending_dup_cmd_ = true;
      current_block_count_ =
          static_cast<unsigned>(ActiveView().all_blocks().size());
      current_conn_count_ =
          static_cast<unsigned>(ActiveView().all_conns().size());
      emit SelectionChanged();
    }

    if (!ctrl_dup_armed_) {
      const QPointF delta_px = pos - WorldToScreen(drag_start_world_);
      const double threshold = QApplication::startDragDistance();
      if (delta_px.x() * delta_px.x() + delta_px.y() * delta_px.y() <
          threshold * threshold) {
        return;
      }
    }

    if (shift_at_press_ && !drag_duplicate_ && !shift_disconnect_performed_) {
      DisconnectBoundaryWiresForShift();
    }

    const QPointF world_pos = ScreenToWorld(pos);
    double dx = world_pos.x() - drag_start_world_.x();
    double dy = world_pos.y() - drag_start_world_.y();
    if (!shift_at_press_ && (event->modifiers() & Qt::ShiftModifier)) {
      if (axis_lock_ == 0) axis_lock_ = std::abs(dx) >= std::abs(dy) ? 1 : 2;
      if (axis_lock_ == 1) dy = 0.0;
      else dx = 0.0;
    } else {
      axis_lock_ = 0;
    }

    const bool skip_guides = (event->modifiers() & Qt::AltModifier) != 0;
    const bool allow_preserve = !space_pressed_;
    if (allow_preserve && preserve_align_blocks_.empty() &&
        drag_initial_rects_.size() == 1 && !shift_at_press_) {
      ComputePreserveAlignmentBaseline(drag_initial_rects_.begin()->first);
    }

    ComputeBlockDragSnapping(&dx, &dy, skip_guides, allow_preserve);

    if (drag_initial_rects_.size() == 1) {
      const localroute::Rect& r0 = drag_initial_rects_.begin()->second;
      UpdateSplitAndPreconnectPreview({r0.l + dx, r0.t + dy, r0.r + dx, r0.b + dy});
    }

    std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
    std::vector<localroute::Id> moved_ids;
    moves.reserve(drag_initial_rects_.size() + preserve_align_blocks_.size());
    moved_ids.reserve(drag_initial_rects_.size() + preserve_align_blocks_.size());
    for (const auto& kv : drag_initial_rects_) {
      const auto& r = kv.second;
      moves.push_back({kv.first, {r.l + dx, r.t + dy, r.r + dx, r.b + dy}});
      moved_ids.push_back(kv.first);
    }
    if (allow_preserve) {
      UpdatePreserveAlignmentMoves(dx, dy, &moves);
      for (const auto& kv : preserve_align_blocks_) moved_ids.push_back(kv.first);
    } else if (!preserve_align_blocks_.empty()) {
      for (const auto& kv : preserve_align_blocks_) {
        moves.push_back(kv);
        moved_ids.push_back(kv.first);
      }
    }

    const std::vector<localroute::Id> boundary = BoundaryDragConnectors();
    QElapsedTimer timer;
    timer.start();
    if (mode_ == RouteMode::kSync && sync_router_) {
      sync_router_->MoveBlocksBatch(moves);
      const auto changed = sync_router_->RerouteConnectors(boundary);
      std::vector<localroute::Id> restored;
      RestoreInternalDragRoutes(dx, dy, &restored);
      route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
      std::vector<localroute::Id> changed_ids = changed;
      changed_ids.insert(changed_ids.end(), restored.begin(), restored.end());
      UpdateRouteCacheForIds(changed_ids);
    } else if (mode_ == RouteMode::kAsync && async_router_) {
      async_router_->Move(moves, boundary);
      std::vector<localroute::Id> updated;
      RestoreInternalDragRoutes(dx, dy, &updated);
      const bool poll_ok = SafePollAsync(128, &updated);
      route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
      for (localroute::Id id : moved_ids) UpdateRouteBoundsFromBlock(id);
      if (!updated.empty()) UpdateRouteCacheForIds(updated);
      if (poll_ok && !async_timer_.isActive()) async_timer_.start();
    }
    SyncAttachedDanglingSignals();
    RecordRouteSample(route_time_ms_);
    SyncActionBarOverlay();
    update();
    emit StatusChanged();
    return;
  }

  // Idle hover detection (block, pin, Area edge, cursor).
  if (drag_kind_ == DragKind::kNone) {
    const localroute::Id hover_block = HitTestBlock(ScreenToWorld(pos));
    localroute::Id clean_hover =
        hover_block == std::numeric_limits<localroute::Id>::max() ? 0
                                                                  : hover_block;
    if (clean_hover == 0 && hover_block_id_ != 0) {
      localroute::Id rh_bid = 0;
      int rh_corner = 0;
      if (HitTestResizeHandle(pos, &rh_bid, &rh_corner) &&
          rh_bid == hover_block_id_) {
        clean_hover = hover_block_id_;
      }
    }
    if (hover_block_id_ != clean_hover) {
      hover_block_id_ = clean_hover;
      if (clean_hover == 0) {
        hover_name_timer_.stop();
        hover_name_revealed_block_id_ = 0;
      } else if (interaction_config_.block_name_hover_delay_ms <= 0) {
        hover_name_timer_.stop();
        hover_name_revealed_block_id_ = clean_hover;
      } else {
        hover_name_revealed_block_id_ = 0;
        hover_name_timer_.start(interaction_config_.block_name_hover_delay_ms);
      }
      if (selection_mode_ && clean_hover != 0) focused_block_id_ = clean_hover;
      update();
    }
    localroute::Id dyn_plus = 0;
    const PinHit p = HitTestPin(pos, interaction_config_.port_hit_radius_px);
    if (!p.valid) {
      (void)HitTestMultiInputDynamicEdge(pos, &dyn_plus);
    }
    if (dynamic_plus_block_id_ != dyn_plus) {
      dynamic_plus_block_id_ = dyn_plus;
      update();
    }
    int edge = -1;
    const localroute::Id area_hover = HitTestAreaGrip(pos, &edge);
    if (hover_area_id_ != area_hover || hover_area_edge_ != edge) {
      hover_area_id_ = area_hover;
      hover_area_edge_ = edge;
      update();
    }
    const bool changed =
        (p.valid != hover_pin_.valid) ||
        (p.valid &&
         (p.block_id != hover_pin_.block_id || p.pin_id != hover_pin_.pin_id));
    if (changed) {
      hover_pin_ = p;
      update();
    }
    UpdateIdleCursor(pos, event->modifiers(), /*has_precomputed_hover=*/true,
                     clean_hover, &hover_pin_, area_hover, dyn_plus);
  }
}

void CanvasWidget::mouseReleaseEvent(QMouseEvent* event) {
  edge_scroll_timer_.stop();
  if (event->button() == Qt::RightButton &&
      drag_kind_ == DragKind::kRightPress) {
    drag_kind_ = DragKind::kNone;
    drag_button_ = Qt::NoButton;
    const bool suppressed = right_drag_exceeded_;
    right_drag_exceeded_ = false;
    if (!suppressed) {
      QContextMenuEvent context_event(QContextMenuEvent::Mouse, event->pos(),
                                      mapToGlobal(event->pos()));
      contextMenuEvent(&context_event);
    }
    return;
  }
  if (drag_kind_ != DragKind::kNone && drag_kind_ != DragKind::kPan &&
      drag_button_ != Qt::NoButton && event->button() != drag_button_) {
    return;
  }
  if (drag_kind_ == DragKind::kResizeBlock &&
      event->button() == Qt::LeftButton) {
    drag_button_ = Qt::NoButton;
    FinishBlockResize();
    return;
  }
  if (drag_kind_ == DragKind::kMoveSubsystemPort &&
      event->button() == Qt::LeftButton) {
    drag_button_ = Qt::NoButton;
    FinishSubsystemPortMove();
    return;
  }
  if (drag_kind_ == DragKind::kReattachEndpoint &&
      event->button() == Qt::LeftButton) {
    drag_button_ = Qt::NoButton;
    FinishReattachEndpointDrag(event->pos());
    return;
  }
  if (drag_kind_ == DragKind::kMoveVertex &&
      event->button() == Qt::LeftButton) {
    drag_button_ = Qt::NoButton;
    FinishVertexDrag();
    return;
  }
  if (drag_kind_ == DragKind::kMoveAnnotation && alt_ann_connector_active_ &&
      event->button() == Qt::LeftButton) {
    const localroute::Id aid = alt_ann_connector_id_;
    alt_ann_connector_active_ = false;
    alt_ann_connector_id_ = 0;
    drag_kind_ = DragKind::kNone;
    drag_button_ = Qt::NoButton;
    setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
    const QPointF rel_w = ScreenToWorld(event->pos());
    const localroute::Id hit_blk = HitTestBlock(rel_w);
    if (hit_blk != std::numeric_limits<localroute::Id>::max()) {
      AddAnnotationConnector(aid, hit_blk, 0);
    } else {
      const localroute::Id hit_area = HitTestAnnotation(rel_w, true);
      if (hit_area != 0 && hit_area != aid) {
        AddAnnotationConnector(aid, 0, hit_area);
      }
    }
    return;
  }
  if ((drag_kind_ == DragKind::kMoveArea ||
       drag_kind_ == DragKind::kMoveAnnotation ||
       drag_kind_ == DragKind::kMoveLabel) &&
      event->button() == Qt::LeftButton) {
    drag_button_ = Qt::NoButton;
    CommitActiveDrag();
    return;
  }
  if (drag_kind_ == DragKind::kZoomBox && event->button() == Qt::LeftButton) {
    drag_kind_ = DragKind::kNone;
    const QRectF wr = QRectF(drag_start_world_, drag_current_world_).normalized();
    if (wr.width() > 8.0 && wr.height() > 8.0) {
      zoom_ = std::clamp(
          std::min(width() / wr.width(), height() / wr.height()) * 0.92,
          interaction_config_.minimum_zoom, interaction_config_.maximum_zoom);
      pan_offset_ = QPointF(width() * 0.5 - wr.center().x() * zoom_,
                            height() * 0.5 - wr.center().y() * zoom_);
      UpdateViewportPriority();
      emit StatusChanged();
    }
    palette_tool_ = PaletteTool::kPointer;
    if (editor_palette_) editor_palette_->SetActiveTool(PaletteTool::kPointer);
    setCursor(Qt::ArrowCursor);
    update();
    return;
  }
  if (drag_kind_ == DragKind::kCreateAreaBox &&
      event->button() == Qt::LeftButton) {
    drag_kind_ = DragKind::kNone;
    const QRectF wr = QRectF(drag_start_world_, drag_current_world_).normalized();
    if (wr.width() >= 20.0 && wr.height() >= 20.0) {
      CanvasAnnotation area;
      area.id = next_annotation_id_++;
      area.kind = CanvasAnnotationKind::kArea;
      area.rect = {wr.left(), wr.top(), wr.right(), wr.bottom()};
      area.text = "Area";
      area.z_order = canvas_model_.NextZOrder();
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kModifyAnnotations;
      cmd.before_annotations = canvas_model_.annotations();
      canvas_model_.annotations().push_back(std::move(area));
      cmd.after_annotations = canvas_model_.annotations();
      PushEditPayload(std::move(cmd), QStringLiteral("Create Area"));
    }
    palette_tool_ = PaletteTool::kPointer;
    if (editor_palette_) editor_palette_->SetActiveTool(PaletteTool::kPointer);
    setCursor(Qt::ArrowCursor);
    update();
    return;
  }
  if (drag_kind_ == DragKind::kMinimapPan &&
      event->button() == Qt::LeftButton) {
    drag_kind_ = DragKind::kNone;
    return;
  }
  if (drag_kind_ == DragKind::kPan) {
    if (event->button() == pan_button_) {
      drag_kind_ = DragKind::kNone;
      pan_button_ = Qt::NoButton;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
    }
    return;
  }
  if ((event->button() != Qt::LeftButton &&
       event->button() != Qt::RightButton) ||
      drag_kind_ == DragKind::kNone) {
    return;
  }

  if (drag_kind_ == DragKind::kWiring) {
    drag_kind_ = DragKind::kNone;
    setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
    const PinHit target = hover_pin_;
    const BranchTargetHit branch_hit = hover_branch_target_;
    const localroute::Id dyn_bid = dynamic_plus_block_id_;
    hover_pin_ = PinHit{};
    hover_branch_target_ = BranchTargetHit{};
    dynamic_plus_block_id_ = 0;

    if (wire_src_.valid && wire_src_.pin_id == 0) {
      // Deferred new left input port drag-out from '+' glyph.
      const auto& view = ActiveView();
      const auto bit = view.all_blocks().find(wire_src_.block_id);
      if (bit != view.all_blocks().end()) {
        localroute::Id out_blk = 0;
        localroute::Id out_pin = 0;
        if (target.valid && target.block_id != wire_src_.block_id) {
          const auto tbit = view.all_blocks().find(target.block_id);
          if (tbit != view.all_blocks().end()) {
            for (const auto& p : tbit->second.pins) {
              if (p.id == target.pin_id &&
                  !IsInputPinSide(ClassifyPinSide(p))) {
                out_blk = target.block_id;
                out_pin = target.pin_id;
                break;
              }
            }
          }
        } else if (branch_hit.valid) {
          out_blk = branch_hit.src_block;
          out_pin = branch_hit.src_pin;
        }
        if (out_blk != 0 && out_pin != 0) {
          int l = 0, r = 0, t = 0, b = 0;
          for (const auto& p : bit->second.pins) {
            switch (ClassifyPinSide(p)) {
              case PinSide::kLeft: ++l; break;
              case PinSide::kRight: ++r; break;
              case PinSide::kTop: ++t; break;
              case PinSide::kBottom: ++b; break;
            }
          }
          undo_stack_->beginMacro(QStringLiteral("Connect to New Input Port"));
          SetBlockPorts(wire_src_.block_id, l + 1, r, t, b);
          localroute::Id newest_left = 0;
          if (const auto ubit = ActiveView().all_blocks().find(wire_src_.block_id);
              ubit != ActiveView().all_blocks().end()) {
            for (const auto& p : ubit->second.pins) {
              if (ClassifyPinSide(p) == PinSide::kLeft) {
                newest_left = std::max(newest_left, p.id);
              }
            }
          }
          if (newest_left != 0) {
            AddWire(out_blk, out_pin, wire_src_.block_id, newest_left);
          }
          undo_stack_->endMacro();
        }
      }
      wire_src_ = PinHit{};
      update();
      return;
    }

    if (wire_src_.valid && target.valid && ArePinsCompatible(wire_src_, target)) {
      bool src_is_in = false;
      for (const auto& p : ActiveView().block(wire_src_.block_id).pins) {
        if (p.id == wire_src_.pin_id) {
          src_is_in = IsInputPinSide(ClassifyPinSide(p));
          break;
        }
      }
      if (src_is_in) {
        AddWire(target.block_id, target.pin_id, wire_src_.block_id,
                wire_src_.pin_id);
      } else {
        AddWire(wire_src_.block_id, wire_src_.pin_id, target.block_id,
                target.pin_id);
      }
    } else if (wire_src_.valid && branch_hit.valid) {
      // Branch Gesture #3 committed: reverse drag from input port to wire!
      AddWire(branch_hit.src_block, branch_hit.src_pin, wire_src_.block_id,
              wire_src_.pin_id);
    } else if (wire_src_.valid && dyn_bid != 0) {
      // Multi-input left edge '+' drop -> add new left input port and connect.
      const auto& view = ActiveView();
      if (view.all_blocks().count(dyn_bid)) {
        const localroute::Block old_blk = view.block(dyn_bid);
        int l = 0, r = 0, t = 0, b = 0;
        for (const auto& p : old_blk.pins) {
          switch (ClassifyPinSide(p)) {
            case PinSide::kLeft: ++l; break;
            case PinSide::kRight: ++r; break;
            case PinSide::kTop: ++t; break;
            case PinSide::kBottom: ++b; break;
          }
        }
        undo_stack_->beginMacro(QStringLiteral("Connect to New Input Port"));
        SetBlockPorts(dyn_bid, l + 1, r, t, b);
        const auto& updated_pins = ActiveView().block(dyn_bid).pins;
        localroute::Id newest_left = 0;
        for (const auto& p : updated_pins) {
          if (ClassifyPinSide(p) == PinSide::kLeft) {
            newest_left = std::max(newest_left, p.id);
          }
        }
        if (newest_left != 0) {
          AddWire(wire_src_.block_id, wire_src_.pin_id, dyn_bid, newest_left);
        }
        undo_stack_->endMacro();
      }
    } else if (wire_src_.valid) {
      const QPointF origin =
          WorldToScreen(QPointF(wire_src_.world_pos.x, wire_src_.world_pos.y));
      const QPointF release_delta = event->pos() - origin;
      const double drag_threshold = QApplication::startDragDistance();
      if (release_delta.x() * release_delta.x() +
              release_delta.y() * release_delta.y() <
          drag_threshold * drag_threshold) {
        // Click-to-connect (PortClickConnect) activation!
        StartPortClickConnect(wire_src_);
        wire_src_ = PinHit{};
        return;
      }
      bool is_branch_anchor = false;
      const auto bit = ActiveView().all_blocks().find(wire_src_.block_id);
      if (bit != ActiveView().all_blocks().end()) {
        const localroute::Point pp = PinPos(bit->second, wire_src_.pin_id);
        is_branch_anchor =
            std::hypot(wire_src_.world_pos.x - pp.x,
                       wire_src_.world_pos.y - pp.y) > 0.5;
      }
      CreateDanglingFromDrag(wire_src_, ScreenToWorld(event->pos()),
                             is_branch_anchor);
    } else {
      update();
    }
    wire_src_ = PinHit{};
    return;
  }

  if (drag_kind_ == DragKind::kRubberBand) {
    const bool is_drag =
        (std::abs(drag_current_world_.x() - drag_start_world_.x()) * zoom_ >=
             3.0 ||
         std::abs(drag_current_world_.y() - drag_start_world_.y()) * zoom_ >=
             3.0);
    if (is_drag) {
      has_empty_box_cue_ = false;
      const localroute::Rect sel_box{
          std::min(drag_start_world_.x(), drag_current_world_.x()),
          std::min(drag_start_world_.y(), drag_current_world_.y()),
          std::max(drag_start_world_.x(), drag_current_world_.x()),
          std::max(drag_start_world_.y(), drag_current_world_.y())};
      const auto& view = ActiveView();
      std::vector<localroute::Id> hit_blocks;
      for (localroute::Id id : view.QueryBlocks(sel_box)) {
        const localroute::Rect& block = view.block(id).rect;
        const bool contains = block.l >= sel_box.l && block.t >= sel_box.t &&
                              block.r <= sel_box.r && block.b <= sel_box.b;
        if (interaction_config_.block_selection ==
                    MarqueeSelectionPolicy::kContainment
                ? contains
                : block.Intersects(sel_box)) {
          hit_blocks.push_back(id);
        }
      }
      if (!hit_blocks.empty()) {
        highlighted_conns_.clear();
        if (!marquee_additive_) {
          selected_blocks_.clear();
          selected_dangling_ids_.clear();
          selected_area_ids_.clear();
          selected_area_id_ = 0;
        }
        for (localroute::Id id : hit_blocks) selected_blocks_.insert(id);
        reference_block_id_ = hit_blocks.back();
        for (const CanvasAnnotation& a : canvas_model_.annotations()) {
          if (a.kind != CanvasAnnotationKind::kArea) continue;
          if (a.rect.l >= sel_box.l && a.rect.t >= sel_box.t &&
              a.rect.r <= sel_box.r && a.rect.b <= sel_box.b) {
            selected_area_ids_.insert(a.id);
            if (selected_area_id_ == 0) selected_area_id_ = a.id;
          }
        }
      } else {
        const auto& all_blocks = view.all_blocks();
        const auto& all_conns = view.all_conns();
        const auto& routes = view.all_routes();
        bool any_wire_hit = false;
        if (!marquee_additive_) selected_dangling_ids_.clear();
        for (const auto& entry : route_cache_) {
          if (!entry.bounds.Intersects(sel_box)) continue;
          bool hit_wire = false;
          const auto rit = routes.find(entry.id);
          if (entry.status == localroute::Status::kPending ||
              rit == routes.end() || rit->second.points.size() < 2) {
            const auto cit = all_conns.find(entry.id);
            if (cit != all_conns.end()) {
              const localroute::Point a =
                  PinPos(all_blocks.at(cit->second.src), cit->second.sp);
              const localroute::Point b =
                  PinPos(all_blocks.at(cit->second.dst), cit->second.dp);
              auto seg_hit = [&](localroute::Point p0, localroute::Point p1) {
                return interaction_config_.wire_selection ==
                               MarqueeSelectionPolicy::kContainment
                           ? (p0.x >= sel_box.l && p0.x <= sel_box.r &&
                              p0.y >= sel_box.t && p0.y <= sel_box.b &&
                              p1.x >= sel_box.l && p1.x <= sel_box.r &&
                              p1.y >= sel_box.t && p1.y <= sel_box.b)
                           : SegmentIntersectsRect(p0, p1, sel_box);
              };
              if (a.x == b.x || a.y == b.y) hit_wire = seg_hit(a, b);
              else {
                const localroute::Point corner{b.x, a.y};
                hit_wire = seg_hit(a, corner) || seg_hit(corner, b);
              }
            }
          } else {
            const auto& pts = rit->second.points;
            for (std::size_t j = 1; j < pts.size(); ++j) {
              const localroute::Point& p0 = pts[j - 1];
              const localroute::Point& p1 = pts[j];
              const bool contains = p0.x >= sel_box.l && p0.x <= sel_box.r &&
                                    p0.y >= sel_box.t && p0.y <= sel_box.b &&
                                    p1.x >= sel_box.l && p1.x <= sel_box.r &&
                                    p1.y >= sel_box.t && p1.y <= sel_box.b;
              if (interaction_config_.wire_selection ==
                          MarqueeSelectionPolicy::kContainment
                      ? contains
                      : SegmentIntersectsRect(p0, p1, sel_box)) {
                hit_wire = true;
                break;
              }
            }
          }
          if (hit_wire) {
            highlighted_conns_.insert(entry.id);
            any_wire_hit = true;
          }
        }
        bool any_dangling_hit = false;
        for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
          if (d.points.size() < 2) continue;
          double dx_s = 0.0;
          double dy_s = 0.0;
          const auto bit = all_blocks.find(d.attached_block_id);
          if (bit != all_blocks.end()) {
            const localroute::Point pin = PinPos(bit->second, d.attached_pin_id);
            const localroute::Point anchor =
                d.attached_at_start ? d.points.front() : d.points.back();
            dx_s = pin.x - anchor.x;
            dy_s = pin.y - anchor.y;
          }
          bool hit_d = false;
          for (std::size_t j = 1; j < d.points.size(); ++j) {
            const localroute::Point p0{d.points[j - 1].x + dx_s,
                                       d.points[j - 1].y + dy_s};
            const localroute::Point p1{d.points[j].x + dx_s,
                                       d.points[j].y + dy_s};
            const bool contains = p0.x >= sel_box.l && p0.x <= sel_box.r &&
                                  p0.y >= sel_box.t && p0.y <= sel_box.b &&
                                  p1.x >= sel_box.l && p1.x <= sel_box.r &&
                                  p1.y >= sel_box.t && p1.y <= sel_box.b;
            if (interaction_config_.wire_selection ==
                        MarqueeSelectionPolicy::kContainment
                    ? contains
                    : SegmentIntersectsRect(p0, p1, sel_box)) {
              hit_d = true;
              break;
            }
          }
          if (hit_d) {
            selected_dangling_ids_.insert(d.id);
            any_dangling_hit = true;
          }
        }
        // Collect any Area completely contained inside sel_box (both for
        // Area-only selection and combined Area + inner Block deletion).
        selected_area_ids_.clear();
        bool any_area_hit = false;
        if (!any_wire_hit && !any_dangling_hit) {
          for (const CanvasAnnotation& a : canvas_model_.annotations()) {
            if (a.kind != CanvasAnnotationKind::kArea) continue;
            if (a.rect.l >= sel_box.l && a.rect.t >= sel_box.t &&
                a.rect.r <= sel_box.r && a.rect.b <= sel_box.b) {
              selected_area_ids_.insert(a.id);
              if (selected_area_id_ == 0) selected_area_id_ = a.id;
              any_area_hit = true;
            }
          }
        }
        if (any_wire_hit || any_dangling_hit) {
          selected_blocks_.clear();
          selected_area_ids_.clear();
          selected_area_id_ = 0;
        } else if (!any_area_hit && selected_blocks_.empty()) {
          has_empty_box_cue_ = true;
          empty_box_world_rect_ = sel_box;
        }
      }
    }
    drag_kind_ = DragKind::kNone;
    UpdateViewportPriority();
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  if (drag_kind_ == DragKind::kMoveSegment) {
    FinishSegmentDrag();
    return;
  }

  if (drag_kind_ == DragKind::kMoveBlocks) {
    drag_button_ = Qt::NoButton;
    if (goto_tear_off_active_) {
      const localroute::Id src_id = goto_tear_off_source_id_;
      goto_tear_off_active_ = false;
      goto_tear_off_source_id_ = 0;
      drag_kind_ = DragKind::kNone;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      const QPointF drop_world = ScreenToWorld(event->pos());
      if ((drop_world - drag_start_world_).manhattanLength() >= 12.0) {
        (void)CreatePairedFromForGoto(src_id, drop_world);
      }
      update();
      return;
    }
    if (shift_click_toggle_pending_) {
      const localroute::Id toggle_id = shift_click_block_;
      shift_click_toggle_pending_ = false;
      shift_click_block_ = 0;
      bool moved_any = shift_disconnect_performed_;
      const auto& view_blocks = ActiveView().all_blocks();
      for (const auto& kv : drag_initial_rects_) {
        const auto bit = view_blocks.find(kv.first);
        if (bit == view_blocks.end()) continue;
        if (std::abs(bit->second.rect.l - kv.second.l) > 1e-6 ||
            std::abs(bit->second.rect.t - kv.second.t) > 1e-6) {
          moved_any = true;
          break;
        }
      }
      if (!moved_any && selected_blocks_.count(toggle_id) &&
          selected_blocks_.size() > 1) {
        selected_blocks_.erase(toggle_id);
        if (reference_block_id_ == toggle_id) {
          reference_block_id_ = *selected_blocks_.begin();
        }
        emit SelectionChanged();
      }
    }
    // Check Ctrl+Click auto-connect (when mouse didn't move past drag
    // threshold, user held Ctrl, and clicked a different block than already
    // selected source(s)).
    if (ctrl_dup_armed_ && !ctrl_click_was_selected_ &&
        !selected_blocks_.empty() &&
        !selected_blocks_.count(ctrl_click_block_) &&
        TryAutoConnectBlocks(ctrl_click_block_)) {
      ctrl_dup_armed_ = false;
      drag_kind_ = DragKind::kNone;
      drag_initial_rects_.clear();
      drag_initial_routes_.clear();
      drag_duplicate_ = false;
      return;
    }
    FinishBlockDrag();
  }
}

void CanvasWidget::UpdateEdgeScrollTimer(const QPointF& screen_pos,
                                         Qt::KeyboardModifiers modifiers,
                                         Qt::MouseButtons buttons) {
  edge_scroll_pointer_pos_ = screen_pos;
  edge_scroll_modifiers_ = modifiers;
  edge_scroll_buttons_ = buttons;
  const bool drag_can_scroll = drag_kind_ == DragKind::kMoveBlocks ||
                               drag_kind_ == DragKind::kRubberBand ||
                               drag_kind_ == DragKind::kWiring ||
                               drag_kind_ == DragKind::kMoveSegment ||
                               drag_kind_ == DragKind::kReattachEndpoint ||
                               drag_kind_ == DragKind::kResizeBlock ||
                               drag_kind_ == DragKind::kMoveArea ||
                               drag_kind_ == DragKind::kMoveAnnotation ||
                               drag_kind_ == DragKind::kMoveVertex ||
                               drag_kind_ == DragKind::kMoveSubsystemPort ||
                               drag_kind_ == DragKind::kCreateAreaBox ||
                               drag_kind_ == DragKind::kZoomBox;
  const double band = interaction_config_.edge_scroll_band_px;
  const bool near_edge =
      screen_pos.x() < band || screen_pos.x() > width() - band ||
      screen_pos.y() < band || screen_pos.y() > height() - band;
  if (drag_can_scroll && near_edge) {
    if (!edge_scroll_timer_.isActive()) edge_scroll_timer_.start();
  } else {
    edge_scroll_timer_.stop();
  }
}

void CanvasWidget::OnEdgeScrollTick() {
  const bool drag_can_scroll = drag_kind_ == DragKind::kMoveBlocks ||
                               drag_kind_ == DragKind::kRubberBand ||
                               drag_kind_ == DragKind::kWiring ||
                               drag_kind_ == DragKind::kMoveSegment ||
                               drag_kind_ == DragKind::kReattachEndpoint ||
                               drag_kind_ == DragKind::kResizeBlock ||
                               drag_kind_ == DragKind::kMoveArea ||
                               drag_kind_ == DragKind::kMoveAnnotation ||
                               drag_kind_ == DragKind::kMoveVertex ||
                               drag_kind_ == DragKind::kMoveSubsystemPort ||
                               drag_kind_ == DragKind::kCreateAreaBox ||
                               drag_kind_ == DragKind::kZoomBox;
  if (!drag_can_scroll) {
    edge_scroll_timer_.stop();
    return;
  }
  const double band = interaction_config_.edge_scroll_band_px;
  const auto speed_for_distance = [this, band](double distance) {
    const double t = std::clamp((band - distance) / band, 0.0, 1.0);
    return interaction_config_.edge_scroll_min_px_per_frame +
           (interaction_config_.edge_scroll_max_px_per_frame -
            interaction_config_.edge_scroll_min_px_per_frame) *
               (t * t);
  };
  QPointF scroll_delta;
  const QPointF pos = edge_scroll_pointer_pos_;
  if (pos.x() < band) scroll_delta.rx() = speed_for_distance(pos.x());
  else if (pos.x() > width() - band)
    scroll_delta.rx() = -speed_for_distance(width() - pos.x());
  if (pos.y() < band) scroll_delta.ry() = speed_for_distance(pos.y());
  else if (pos.y() > height() - band)
    scroll_delta.ry() = -speed_for_distance(height() - pos.y());
  if (scroll_delta.isNull()) {
    edge_scroll_timer_.stop();
    return;
  }
  pan_offset_ += scroll_delta;
  UpdateViewportPriority();
  QMouseEvent drag_update(QEvent::MouseMove, edge_scroll_pointer_pos_,
                          Qt::NoButton, edge_scroll_buttons_,
                          edge_scroll_modifiers_);
  mouseMoveEvent(&drag_update);
  update();
}

void CanvasWidget::mouseDoubleClickEvent(QMouseEvent* event) {
  if (event->button() != Qt::LeftButton) return;
  pressed_already_single_selected_block_ = false;
  pressed_single_block_id_ = 0;

  // 1) Dangling wire endpoint circle double-click -> contextual Quick Insert.
  localroute::Id dangling_id = 0;
  if (HitTestDanglingEndpoint(event->pos(), &dangling_id)) {
    BeginQuickInsert(event->pos(), dangling_id);
    event->accept();
    return;
  }

  // 2) Block double-click (prioritized before wires): Subsystem navigation
  //    (current / Ctrl new tab / Shift new window) or inline main parameter /
  //    block name edit.
  const QPointF world = ScreenToWorld(event->pos());
  const localroute::Id block_id = HitTestBlock(world);
  if (block_id != std::numeric_limits<localroute::Id>::max()) {
    CanvasBlockState* block = canvas_model_.FindBlock(block_id);
    if (block) {
      if (block->shape == BlockShape::kSubsystem ||
          block->shape == BlockShape::kModelReference) {
        if (event->modifiers() & Qt::ControlModifier) {
          emit OpenSubsystemInNewTabRequested(block_id);
          event->accept();
          return;
        }
        if (event->modifiers() & Qt::ShiftModifier) {
          emit OpenSubsystemInNewWindowRequested(block_id);
          event->accept();
          return;
        }
        if (EnterSubsystem(block_id)) {
          event->accept();
          return;
        }
      }
      if (!block->main_parameter.empty()) {
        const localroute::Rect& r = ActiveView().block(block_id).rect;
        BeginInlineEdit(EditPayload::TextTarget::kBlockParameter, block_id,
                        WorldToScreen(QPointF((r.l + r.r) * 0.5, r.b + 6.0)),
                        block->main_parameter);
      } else {
        const localroute::Rect& rect = ActiveView().block(block_id).rect;
        const double y = block->name_placement == NamePlacement::kAbove
                             ? rect.t - 18.0
                             : rect.b + 2.0;
        BeginInlineEdit(EditPayload::TextTarget::kBlockName, block_id,
                        WorldToScreen(QPointF((rect.l + rect.r) * 0.5, y)),
                        block->name);
      }
      event->accept();
      return;
    }
  }

  // 3) Connected wire double-click -> inline Signal Name edit.
  localroute::Id conn_id = 0;
  if (HitTestWire(event->pos(), &conn_id)) {
    CanvasSignalState& signal = canvas_model_.EnsureSignal(conn_id);
    BeginInlineEdit(EditPayload::TextTarget::kSignalName, conn_id, event->pos(),
                    signal.name);
    event->accept();
    return;
  }

  // 4) Annotation / Area title double-click.
  const localroute::Id ann_id = HitTestAnnotation(world, true);
  if (ann_id != 0) {
    for (const CanvasAnnotation& a : canvas_model_.annotations()) {
      if (a.id == ann_id) {
        BeginInlineEdit(EditPayload::TextTarget::kAnnotationText, a.id,
                        WorldToScreen(QPointF(a.rect.l + 6.0, a.rect.t + 6.0)),
                        a.text, a.kind == CanvasAnnotationKind::kNote);
        event->accept();
        return;
      }
    }
  }

  // 5) Empty canvas double-click -> Quick Insert (Annotation first).
  BeginQuickInsert(event->pos(), 0, 0, true);
  event->accept();
}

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

  // '?' toggles Hints Panel; F1 / Ctrl+Shift+? opens ShortcutsHelpDialog.
  if (event->key() == Qt::Key_F1 ||
      (ctrl && shift &&
       (event->key() == Qt::Key_Question || event->key() == Qt::Key_Slash))) {
    ShortcutsHelpDialog dlg(this);
    dlg.exec();
    return;
  }
  if (event->key() == Qt::Key_Question && !ctrl && !alt) {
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
  if (ctrl && !alt) {
    if (event->key() == Qt::Key_C) { CopySelection(); return; }
    if (event->key() == Qt::Key_X && !shift) { CutSelection(); return; }
    if (event->key() == Qt::Key_V) { PasteSelection(); return; }
    if (event->key() == Qt::Key_Z) {
      if (shift) (void)Redo();
      else (void)Undo();
      return;
    }
    if (event->key() == Qt::Key_Y && !shift) { (void)Redo(); return; }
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
  if (ctrl && !shift && event->key() == Qt::Key_G) {
    CreateSubsystemFromSelection();
    return;
  }
  if (ctrl && !shift && event->key() == Qt::Key_U &&
      selected_blocks_.size() == 1) {
    (void)LookUnderMask(*selected_blocks_.begin());
    return;
  }
  if (ctrl && !shift && !alt && event->key() == Qt::Key_J) {
    OpenTimingLegendDialog();
    return;
  }
  if (ctrl && event->key() == Qt::Key_BracketLeft) {
    (void)NavigateHistoryBack();
    return;
  }
  if (ctrl && event->key() == Qt::Key_BracketRight) {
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
      // Mid-drag Space only toggles Preserve Alignment without triggering
      // Minimap or FitAll().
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
      selected_blocks_ = {focused_block_id_};
      reference_block_id_ = focused_block_id_;
      highlighted_conns_.clear();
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
        reference_block_id_ = focused_block_id_;
        highlighted_conns_.clear();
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
        reference_block_id_ = focused_block_id_;
        highlighted_conns_.clear();
        SyncActionBarOverlay();
        emit SelectionChanged();
      }
    } else {
      FocusNextBlock(dir);
      if (focused_block_id_ != 0) {
        selected_blocks_ = {focused_block_id_};
        reference_block_id_ = focused_block_id_;
        highlighted_conns_.clear();
        SyncActionBarOverlay();
        emit SelectionChanged();
      }
    }
    return;
  }
  if (!selection_mode_ &&
      (event->key() == Qt::Key_Left || event->key() == Qt::Key_Right ||
       event->key() == Qt::Key_Up || event->key() == Qt::Key_Down) &&
      !selected_blocks_.empty()) {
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

void CanvasWidget::focusOutEvent(QFocusEvent* event) {
  space_hold_timer_.stop();
  edge_scroll_timer_.stop();
  space_pressed_ = false;
  space_gesture_consumed_ = false;
  minimap_visible_ = false;
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  pan_button_ = Qt::NoButton;
  setCursor(Qt::ArrowCursor);
  update();
  QWidget::focusOutEvent(event);
}

void CanvasWidget::resizeEvent(QResizeEvent* event) {
  QWidget::resizeEvent(event);
  LayoutOverlayWidgets();
  UpdateViewportPriority();
}

void CanvasWidget::showEvent(QShowEvent* event) {
  QWidget::showEvent(event);
  SyncObservedWindowAndDpr();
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
      QMenu* pl_menu = menu.addMenu("Show Port Labels");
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
    QAction* fmt_name = fmt_menu->addAction("Show/Hide Block Name");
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

    QAction* chosen = menu.exec(event->globalPos());
    if (!chosen) return;
    if (chosen == enter_sub) (void)EnterSubsystem(hit_blk);
    else if (chosen == under_mask) (void)LookUnderMask(hit_blk);
    else if (chosen == pl_icon || chosen == pl_blk || chosen == pl_sig ||
             chosen == pl_none) {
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
      if (CanvasBlockState* bs = canvas_model_.FindBlock(hit_blk)) {
        bs->show_shadow_accent = !bs->show_shadow_accent;
        update();
      }
    } else if (chosen == fmt_name) {
      HandleActionBarCommand(QStringLiteral("toggle_name"), event->globalPos());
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
      selected_blocks_.clear();
      highlighted_conns_.clear();
      highlighted_conns_.insert(hit_cid);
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
    QAction* chosen = menu.exec(event->globalPos());
    if (!chosen) return;
    if (chosen == del_wire) DeleteSelection();
    else if (chosen == auto_rt) AutoRouteSelection();
    else if (chosen == trace_src) StartSignalTrace(hit_cid, true);
    else if (chosen == trace_dst) StartSignalTrace(hit_cid, false);
    else if (chosen == log_sig) {
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kModifyRoutes;
      for (localroute::Id cid : highlighted_conns_) {
        CanvasSignalState& s = canvas_model_.EnsureSignal(cid);
        cmd.signal_visuals.emplace_back(cid, s);
        s.logged = !s.logged;
        cmd.added_signal_visuals.emplace_back(cid, s);
      }
      PushEditPayload(std::move(cmd), QStringLiteral("Toggle Signal Logging"));
      compilation_visual_preview_enabled_ = true;
      update();
    } else if (chosen == tp_sig) {
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kModifyRoutes;
      for (localroute::Id cid : highlighted_conns_) {
        CanvasSignalState& s = canvas_model_.EnsureSignal(cid);
        cmd.signal_visuals.emplace_back(cid, s);
        s.test_point = !s.test_point;
        cmd.added_signal_visuals.emplace_back(cid, s);
      }
      PushEditPayload(std::move(cmd), QStringLiteral("Toggle Test Point"));
      compilation_visual_preview_enabled_ = true;
      update();
    } else if (chosen == bp_en || chosen == bp_dis || chosen == bp_clr) {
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
      compilation_visual_preview_enabled_ = true;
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
      selected_blocks_.clear();
      highlighted_conns_.clear();
      selected_dangling_ids_.clear();
      selected_dangling_ids_.insert(hit_dangling);
      SyncActionBarOverlay();
      emit SelectionChanged();
      update();
    }
    QMenu menu(this);
    QAction* del_dang = menu.addAction("Delete Dangling Signal (Del)");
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
      selected_area_id_ = area_id;
      selected_blocks_.clear();
      highlighted_conns_.clear();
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
    connect_blk->setEnabled(!selected_blocks_.empty());
    QAction* del_note = menu.addAction("Delete Annotation");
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
  paste_act->setEnabled(has_clipboard_payload_);
  QAction* sel_all = menu.addAction("Select All (Ctrl+A)");
  QAction* arrange = menu.addAction("Re-route All Lines (Ctrl+Shift+A)");
  QAction* fit = menu.addAction("Fit to View (Space)");
  QAction* clr_hi = menu.addAction("Remove Highlighting (Ctrl+Shift+H)");
  menu.addSeparator();
  QAction* quick_insert = menu.addAction("Quick Insert...");
  QAction* add_note = menu.addAction("Add Annotation");
  QAction* add_markup = menu.addAction("Add Markup Annotation");
  QAction* add_area = menu.addAction("Add Area");
  QAction* chosen = menu.exec(event->globalPos());
  if (!chosen) return;
  if (chosen == paste_act) PasteSelection();
  else if (chosen == sel_all) SelectAll();
  else if (chosen == arrange) ArrangeSystemAutomatically();
  else if (chosen == fit) FitAll();
  else if (chosen == clr_hi) ClearSignalTrace();
  else if (chosen == quick_insert) BeginQuickInsert(event->pos());
  else if (chosen == add_note || chosen == add_markup || chosen == add_area) {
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
