// CanvasWidget constructor, destructor, async router polling, and undo hooks.
// Initializes overlay children, timers, and per-page QUndoStack management.
// See docs/guide/14_canvas_widgets_and_app.md

#include "canvas_widget.h"

#include <QApplication>
#include <QBuffer>
#include <QClipboard>
#include <QDateTime>
#include <QDebug>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QScreen>
#include <QtGlobal>
#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <utility>

#include "canvas/core/interaction_config.h"
#include "canvas_geometry.h"
#include "ui_icons.h"

using namespace canvas::core;

using namespace canvas_geometry;

CanvasWidget::CanvasWidget(QWidget* parent) : QWidget(parent) {
  setFocusPolicy(Qt::StrongFocus);
  setMouseTracking(true);
  setAcceptDrops(true);
  setContextMenuPolicy(Qt::PreventContextMenu);
  setAutoFillBackground(false);
  last_dpr_ = std::max(1.0, devicePixelRatioF());
  render_state_.metrics.fps_clock.start();
  InitRenderPipeline();
  shortcut_registry_.RegisterDefaults();
  SyncCameraState();

  scene_.pages.undo_stack = EnsurePageUndoStack(0);

  async_timer_.setInterval(16);
  connect(&async_timer_, &QTimer::timeout, this, &CanvasWidget::OnAsyncTick);
  edge_scroll_timer_.setInterval(interaction_config_.edge_scroll_interval_ms);
  connect(&edge_scroll_timer_, &QTimer::timeout, this,
          &CanvasWidget::OnEdgeScrollTick);
  hover_name_timer_.setSingleShot(true);
  hover_name_timer_.setInterval(interaction_config_.block_name_hover_delay_ms);
  connect(&hover_name_timer_, &QTimer::timeout, this, [this]() {
    if (interaction_.pointer.drag_kind == DragKind::kNone &&
        interaction_.selection.hover_block_id != 0) {
      interaction_.selection.hover_name_revealed_block_id =
          interaction_.selection.hover_block_id;
      update();
    }
  });
  port_value_refresh_timer_.setSingleShot(true);
  connect(&port_value_refresh_timer_, &QTimer::timeout, this, [this]() {
    if (render_state_.metrics.port_value_refresh_pending) {
      render_state_.metrics.port_value_refresh_pending = false;
      ++render_state_.metrics.port_value_refresh_count;
      update();
    }
  });
  view_anim_timer_.setInterval(16);
  connect(&view_anim_timer_, &QTimer::timeout, this,
          &CanvasWidget::StepCameraAnimation);
  minimap_refresh_timer_.setSingleShot(true);
  minimap_refresh_timer_.setInterval(100);
  connect(&minimap_refresh_timer_, &QTimer::timeout, this, [this]() {
    if (render_state_.minimap.dirty &&
        interaction_.pointer.drag_kind == DragKind::kNone) {
      update();
    }
  });
  connect(this, &CanvasWidget::SelectionChanged, this,
          [this]() { InvalidateMinimapCache(false); });
  space_hold_timer_.setSingleShot(true);
  space_hold_timer_.setInterval(interaction_config_.minimap_delay_ms);
  connect(&space_hold_timer_, &QTimer::timeout, this, [this]() {
    if (interaction_.pointer.drag_kind == DragKind::kNone &&
        interaction_.pointer.space_pressed &&
        !interaction_.pointer.space_gesture_consumed &&
        ContentsExceedViewport()) {
      interaction_.pointer.minimap_visible = true;
      interaction_.pointer.space_gesture_consumed = true;
      SetHintsMode(HintsMode::kPanAndZoom);
      update();
    }
  });

  // Initialize crisp canvas overlay widgets.
  symbol_evaluator_ = std::make_shared<canvas::core::DefaultSymbolEvaluator>();
  overlays_.quick_insert_popup = new QuickInsertPopup(this);
  connect(
      overlays_.quick_insert_popup, &QuickInsertPopup::BlockChosen, this,
      [this](const BlockTemplate& tmpl) {
        const auto session = std::exchange(
            overlays_.inline_edit.quick_insert_session, std::nullopt);
        if (!session || GuardCanvasLocked()) return;
        const localroute::Id dangling_id = session->dangling_id;
        const auto placement = PrepareBlockPlacement(
            tmpl, ScreenToWorld(session->screen_position));
        if (!CheckQuickInsertRect(placement.rect)) return;
        CanvasDanglingSignal saved;
        bool has_dangling = false;
        if (dangling_id != 0) {
          for (const CanvasDanglingSignal& d :
               canvas_model_.dangling_signals()) {
            if (d.id == dangling_id) {
              saved = d;
              has_dangling = true;
              break;
            }
          }
        }
        if (!CheckIdCapacity(scene_.routing.next_block_id) ||
            (has_dangling && !CheckIdCapacity(scene_.routing.next_conn_id)))
          return;
        const bool use_macro =
            has_dangling && scene_.pages.undo_stack != nullptr;
        if (use_macro) {
          scene_.pages.undo_stack->beginMacro(
              QStringLiteral("Insert and Connect Block"));
        }
        const localroute::Id id = AddPreparedBlock(tmpl, placement);
        if (has_dangling && ActiveView().all_blocks().count(id)) {
          const auto& blk = ActiveView().block(id);
          localroute::Id target_pin = 0;
          for (const localroute::Pin& p : blk.pins) {
            const bool is_in = IsInputPinSide(ClassifyPinSide(p));
            if ((saved.is_output_free_end && is_in) ||
                (!saved.is_output_free_end && !is_in)) {
              target_pin = p.id;
              break;
            }
          }
          if (target_pin != 0) {
            canvas_model_.RemoveDanglingSignal(dangling_id);
            interaction_.selection.dangling_ids.erase(dangling_id);
            EditPayload del_dang;
            del_dang.kind = EditPayload::Kind::kDeleteItems;
            del_dang.removed_dangling_signals.push_back(saved);
            PushEditPayload(std::move(del_dang),
                            QStringLiteral("Consume Dangling Signal"));
            if (saved.is_output_free_end) {
              AddWire(saved.attached_block_id, saved.attached_pin_id, id,
                      target_pin);
            } else {
              AddWire(id, target_pin, saved.attached_block_id,
                      saved.attached_pin_id);
            }
          }
        }
        if (use_macro) {
          scene_.pages.undo_stack->endMacro();
        }
        const CanvasBlockState* visual = canvas_model_.FindBlock(id);
        if (interaction_config_.edit_key_parameter_on_add && visual &&
            !visual->key_parameter_name.empty()) {
          const auto bit = ActiveView().all_blocks().find(id);
          if (bit != ActiveView().all_blocks().end()) {
            const auto& r = bit->second.rect;
            BeginInlineEdit(
                EditPayload::TextTarget::kBlockParameter, id,
                WorldToScreen(QPointF((r.l + r.r) * 0.5, r.b + 6.0)),
                visual->main_parameter);
          }
        }
      });
  connect(overlays_.quick_insert_popup, &QuickInsertPopup::ActionChosen, this,
          [this](const QString& action_id) {
            const auto session = std::exchange(
                overlays_.inline_edit.quick_insert_session, std::nullopt);
            if (!session || GuardCanvasLocked()) return;
            const QPointF world_pt = ScreenToWorld(session->screen_position);
            if (action_id == QStringLiteral("create_annotation") ||
                action_id == QStringLiteral("create_markup")) {
              CanvasAnnotation a;
              a.rect = {world_pt.x(), world_pt.y(), world_pt.x() + 180.0,
                        world_pt.y() + 68.0};
              if (!CheckQuickInsertRect(a.rect) ||
                  !CheckIdCapacity(scene_.routing.next_annotation_id))
                return;
              a.id = scene_.routing.next_annotation_id++;
              a.kind = action_id == QStringLiteral("create_markup")
                           ? CanvasAnnotationKind::kMarkup
                           : CanvasAnnotationKind::kNote;
              a.text = a.kind == CanvasAnnotationKind::kMarkup ? "Markup"
                                                               : "Annotation";
              a.z_order = canvas_model_.NextZOrder();
              const localroute::Id aid = a.id;
              const std::string init = a.text;
              const bool multiline = a.kind == CanvasAnnotationKind::kNote;
              EditPayload cmd;
              cmd.kind = EditPayload::Kind::kModifyAnnotations;
              cmd.before_annotations = canvas_model_.annotations();
              canvas_model_.annotations().push_back(std::move(a));
              cmd.after_annotations = canvas_model_.annotations();
              PushEditPayload(std::move(cmd), QStringLiteral("Add Annotation"));
              update();
              BeginInlineEdit(EditPayload::TextTarget::kAnnotationText, aid,
                              session->screen_position, init, multiline);
            } else if (action_id == QStringLiteral("create_area")) {
              CanvasAnnotation a;
              a.rect = {world_pt.x(), world_pt.y(), world_pt.x() + 240.0,
                        world_pt.y() + 160.0};
              if (!CheckQuickInsertRect(a.rect) ||
                  !CheckIdCapacity(scene_.routing.next_annotation_id))
                return;
              a.id = scene_.routing.next_annotation_id++;
              a.kind = CanvasAnnotationKind::kArea;
              a.text = "Area";
              a.z_order = canvas_model_.NextZOrder();
              EditPayload cmd;
              cmd.kind = EditPayload::Kind::kModifyAnnotations;
              cmd.before_annotations = canvas_model_.annotations();
              canvas_model_.annotations().push_back(std::move(a));
              cmd.after_annotations = canvas_model_.annotations();
              PushEditPayload(std::move(cmd), QStringLiteral("Add Area"));
              update();
            } else if (action_id == QStringLiteral("arrange_system")) {
              ArrangeSystemAutomatically();
            } else if (action_id == QStringLiteral("fit_to_view")) {
              FitAll();
            }
          });
  connect(overlays_.quick_insert_popup, &QuickInsertPopup::Cancelled, this,
          [this]() { overlays_.inline_edit.quick_insert_session.reset(); });

  overlays_.hints_panel = new HintsPanelWidget(this);
  connect(overlays_.hints_panel, &HintsPanelWidget::ShortcutsHelpRequested,
          this, [this]() {
            ShortcutsHelpDialog dlg(this);
            dlg.exec();
          });

  overlays_.editor_palette = new EditorPaletteWidget(this);
  connect(overlays_.editor_palette, &EditorPaletteWidget::ToolSelected, this,
          [this](PaletteTool tool) {
            overlays_.palette_tool = tool;
            UpdateIdleCursor(interaction_.pointer.last_mouse_pos,
                             QApplication::keyboardModifiers());
          });
  connect(overlays_.editor_palette, &EditorPaletteWidget::CreateImageRequested,
          this, [this]() {
            if (GuardCanvasLocked()) return;
            const QPointF center =
                ScreenToWorld(QPointF(width() * 0.5, height() * 0.5));
            if (!CheckIdCapacity(scene_.routing.next_annotation_id)) return;
            CanvasAnnotation img;
            img.id = scene_.routing.next_annotation_id++;
            img.kind = CanvasAnnotationKind::kImage;
            img.rect = {center.x() - 70.0, center.y() - 45.0, center.x() + 70.0,
                        center.y() + 45.0};
            img.text = "Image";
            img.z_order = canvas_model_.NextZOrder();
            EditPayload cmd;
            cmd.kind = EditPayload::Kind::kModifyAnnotations;
            cmd.before_annotations = canvas_model_.annotations();
            canvas_model_.annotations().push_back(std::move(img));
            cmd.after_annotations = canvas_model_.annotations();
            PushEditPayload(std::move(cmd), QStringLiteral("Insert Image"));
            overlays_.editor_palette->SetActiveTool(PaletteTool::kPointer);
            overlays_.palette_tool = PaletteTool::kPointer;
            update();
          });
  connect(overlays_.editor_palette,
          &EditorPaletteWidget::ViewmarksMenuRequested, this,
          &CanvasWidget::ShowViewmarksMenu);
  connect(overlays_.editor_palette, &EditorPaletteWidget::CanvasLockToggled,
          this, [this](bool locked) { SetCanvasLocked(locked); });

  overlays_.trace_nav_bar = new TraceNavBarWidget(this);
  connect(overlays_.trace_nav_bar, &TraceNavBarWidget::StepBackwardRequested,
          this, [this]() { StepSignalTrace(false); });
  connect(overlays_.trace_nav_bar, &TraceNavBarWidget::StepForwardRequested,
          this, [this]() { StepSignalTrace(true); });
  connect(overlays_.trace_nav_bar, &TraceNavBarWidget::PrevCandidateRequested,
          this, [this]() { CycleTraceCandidate(-1); });
  connect(overlays_.trace_nav_bar, &TraceNavBarWidget::NextCandidateRequested,
          this, [this]() { CycleTraceCandidate(1); });
  connect(overlays_.trace_nav_bar, &TraceNavBarWidget::TogglePortValueRequested,
          this, [this]() {
            if (trace_state_.anchor_conn != 0) {
              scene_.visual.simulation_preview_enabled = true;
              CanvasSignalState& s =
                  canvas_model_.EnsureSignal(trace_state_.anchor_conn);
              s.simulation_value_visible = !s.simulation_value_visible;
              if (s.value_text.empty()) s.value_text = "no data yet";
              MarkProjectModified();
              update();
            }
          });
  connect(overlays_.trace_nav_bar, &TraceNavBarWidget::ClearTraceRequested,
          this, &CanvasWidget::ClearSignalTrace);

  overlays_.action_bar = new FloatingActionBarWidget(this);
  connect(overlays_.action_bar, &FloatingActionBarWidget::ExpandedChanged, this,
          [this](bool) { SyncActionBarOverlay(); });
  connect(overlays_.action_bar, &FloatingActionBarWidget::ActionTriggered, this,
          &CanvasWidget::HandleActionBarCommand);

  overlays_.edit_time_popup = new EditTimeCardPopup(this);
  connect(overlays_.edit_time_popup, &EditTimeCardPopup::FixRequested, this,
          [this](localroute::Id bid) {
            if (GuardCanvasLocked()) return;
            if (CanvasBlockState* b = canvas_model_.FindBlock(bid)) {
              b->edit_time_error = false;
              b->edit_time_warning = false;
              b->edit_time_message.clear();
              update();
            }
          });
  connect(overlays_.edit_time_popup, &EditTimeCardPopup::SuppressRequested,
          this, [this](localroute::Id bid) {
            if (GuardCanvasLocked()) return;
            if (CanvasBlockState* b = canvas_model_.FindBlock(bid)) {
              b->edit_time_suppressed = true;
              update();
            }
          });
  connect(overlays_.edit_time_popup, &EditTimeCardPopup::HelpRequested, this,
          [this](const QString& topic) {
            QMessageBox::information(
                this, QStringLiteral("Edit-Time Diagnostic Help"),
                QString("Diagnostic rule: %1\nVerify port types, sample times, "
                        "or unconnected signals.")
                    .arg(topic));
          });

  overlays_.port_value_popover = new PortValuePopover(this);
  connect(overlays_.port_value_popover, &PortValuePopover::BusLeafFilterChanged,
          this,
          [this](localroute::Id conn_id, const QStringList& leaves,
                 bool only_selected) {
            CanvasSignalState& sig = canvas_model_.EnsureSignal(conn_id);
            sig.selected_bus_leaves.clear();
            for (const QString& k : leaves) {
              sig.selected_bus_leaves.insert(k.toStdString());
            }
            sig.show_only_selected_leaves = only_selected;
            MarkProjectModified();
            update();
          });
  overlays_.bus_element_picker = new BusElementPickerPopup(this);
  connect(overlays_.bus_element_picker, &BusElementPickerPopup::ElementSelected,
          this, &CanvasWidget::AddBusSelectorOutputPin);

  auto make_corner_pill = [&](canvas::ui::UiIcon icon, const QString& label,
                              const QString& tip) {
    auto* btn = new QPushButton(canvas::ui::MakeUiIcon(icon), label, this);
    btn->setIconSize(QSize(13, 13));
    btn->setToolTip(tip);
    btn->setCursor(Qt::PointingHandCursor);
    btn->setStyleSheet(
        "QPushButton { background: rgba(255,255,255,240); border: 1px solid "
        "#cbd5e1; border-radius: 5px; padding: 3px 9px; font-size: 11px; "
        "font-family: \"Segoe UI\", \"Microsoft YaHei UI\", sans-serif; "
        "color: #334155; font-weight: 500; }"
        "QPushButton:hover { background: #eff6ff; border-color: #93c5fd; "
        "color: #0072bd; }");
    btn->adjustSize();
    return btn;
  };
  overlays_.explorer_toggle_pill = make_corner_pill(
      canvas::ui::UiIcon::kPillExplorer, QStringLiteral("Explorer"),
      QStringLiteral("Toggle Explorer Bar"));
  overlays_.browser_toggle_pill = make_corner_pill(
      canvas::ui::UiIcon::kPillLibrary, QStringLiteral("Library"),
      QStringLiteral("Toggle Model Browser / Library"));
  overlays_.minimap_toggle_pill = make_corner_pill(
      canvas::ui::UiIcon::kFit, QStringLiteral("Map: Auto"),
      QStringLiteral("鸟瞰预览模式 (点击切换 Auto / Always / Off)"));
  overlays_.perspectives_pill = make_corner_pill(
      canvas::ui::UiIcon::kPillPerspectives, QStringLiteral("Perspectives"),
      QStringLiteral("Canvas Perspectives"));
  connect(overlays_.explorer_toggle_pill, &QPushButton::clicked, this,
          &CanvasWidget::ToggleExplorerBarRequested);
  connect(overlays_.browser_toggle_pill, &QPushButton::clicked, this,
          &CanvasWidget::ToggleModelBrowserRequested);
  connect(overlays_.minimap_toggle_pill, &QPushButton::clicked, this,
          &CanvasWidget::CycleMinimapMode);
  connect(overlays_.perspectives_pill, &QPushButton::clicked, this,
          [this]() { ShowBreakpointsDialog(); });

  sync_router_ = std::make_unique<localroute::LocalOrthogonalRouter>();
  SyncMinimapTogglePill();
}

CanvasWidget::~CanvasWidget() {
  async_timer_.stop();
  edge_scroll_timer_.stop();
  space_hold_timer_.stop();
  hover_name_timer_.stop();
  port_value_refresh_timer_.stop();
  minimap_refresh_timer_.stop();
  view_anim_timer_.stop();
  overlays_.inline_edit.target = EditPayload::TextTarget::kNone;
  overlays_.DetachInlineEditors(this, /*delete_widgets=*/false);
  scene_.pages.undo_stack = nullptr;
  scene_.pages.page_undo_stacks.clear();
  async_router_.reset();
  sync_router_.reset();
}

bool CanvasWidget::is_project_dirty() const {
  if (scene_.pages.project_modified) return true;
  for (const auto& entry : scene_.pages.page_undo_stacks) {
    if (!entry.second->isClean()) return true;
  }
  return false;
}

void CanvasWidget::FinishPendingEdits() {
  CommitInlineEdit();
  if (interaction_.pointer.drag_kind != DragKind::kNone) CommitActiveDrag();
}

void CanvasWidget::MarkProjectModified() {
  scene_.pages.project_modified = true;
  emit StatusChanged();
}

void CanvasWidget::ClearUndoPreservingChanges() {
  if (!scene_.pages.undo_stack) return;
  const bool dirty = !scene_.pages.undo_stack->isClean();
  scene_.pages.undo_stack->clear();
  if (dirty) scene_.pages.undo_stack->resetClean();
}

// 每页拥有独立 QUndoStack，切换子系统/父页时撤销历史互不污染。
QUndoStack* CanvasWidget::EnsurePageUndoStack(localroute::Id page_id) {
  auto it = scene_.pages.page_undo_stacks.find(page_id);
  if (it != scene_.pages.page_undo_stacks.end() && it->second) {
    return it->second.get();
  }
  auto stack = std::make_unique<QUndoStack>(nullptr);
  stack->setUndoLimit(static_cast<int>(InteractionConfig::kUndoStackLimit));
  QUndoStack* raw = stack.get();
  scene_.pages.page_undo_stacks[page_id] = std::move(stack);
  return raw;
}

void CanvasWidget::ClearTransientInteractionState() {
  edge_scroll_timer_.stop();
  space_hold_timer_.stop();
  hover_name_timer_.stop();
  CancelCameraAnimation();
  render_state_.backdrop.Release();
  interaction_.selection.hover_name_revealed_block_id = 0;
  CancelInlineEdit();
  overlays_.HideTransientPopups();
  if (overlays_.trace_nav_bar) overlays_.trace_nav_bar->hide();
  interaction_.selection.pressed_already_single_selected_block = false;
  interaction_.selection.pressed_single_block_id = 0;
  interaction_.selection.goto_tear_off_active = false;
  interaction_.selection.goto_tear_off_source_id = 0;
  active_gesture_.emplace<std::monostate>();
  overlays_.inline_edit.port_label_block_id = 0;
  overlays_.inline_edit.port_label_pin_index = -1;

  interaction_.pointer.drag_kind = DragKind::kNone;
  interaction_.pointer.drag_button = Qt::NoButton;
  interaction_.pointer.pan_button = Qt::NoButton;
  interaction_.pointer.right_drag_exceeded = false;
  interaction_.pointer.space_pressed = false;
  interaction_.pointer.space_gesture_consumed = false;
  interaction_.pointer.shift_at_press = false;
  interaction_.pointer.shift_click_toggle_pending = false;
  interaction_.pointer.shift_click_block = 0;
  interaction_.pointer.minimap_visible = false;
  interaction_.pointer.has_empty_box_cue = false;
  interaction_.wiring.hover_pin = PinHit{};
  interaction_.wiring.wire_src = PinHit{};
  interaction_.wiring.click_connect_active = false;
  interaction_.wiring.click_connect_src = PinHit{};
  interaction_.wiring.click_connect_dangling_id = 0;
  interaction_.wiring.compatible_port_targets.clear();
  interaction_.wiring.compatible_dangling_targets.clear();
  interaction_.wiring.drag_dangling_id = 0;
  interaction_.wiring.hover_branch_target = BranchTargetHit{};
  interaction_.wiring.hover_busbar_target = BusbarAttachTarget{};
  interaction_.wiring.dynamic_plus_block_id = 0;
  interaction_.block_drag.active_guides.clear();
  interaction_.block_drag.split_preview = SplitTargetPreview{};
  interaction_.block_drag.preconnect_preview = PreconnectPreview{};
  interaction_.block_drag.ctrl_dup_armed = false;
  interaction_.block_drag.ctrl_click_block = 0;
  interaction_.block_drag.ctrl_click_was_selected = false;
  interaction_.block_drag.has_pending_dup_cmd = false;
  interaction_.block_drag.pending_dup_cmd = EditPayload{};
  interaction_.block_drag.initial_rects.clear();
  interaction_.block_drag.initial_routes.clear();
  interaction_.block_drag.initial_annotations.clear();
  interaction_.block_drag.before_annotations_snapshot.clear();
  interaction_.block_drag.dup_prev_selected_blocks.clear();
  interaction_.selection.click_selected_candidate_block = 0;
  interaction_.block_drag.shift_disconnected_conns.clear();
  interaction_.block_drag.shift_signal_visuals.clear();
  interaction_.block_drag.shift_dangling_signals.clear();
  interaction_.block_drag.shift_disconnect_performed = false;
  interaction_.block_drag.duplicate = false;
  interaction_.selection.dangling_ids.clear();
  interaction_.selection.selected_area_id = 0;
  interaction_.selection.area_ids.clear();
  interaction_.selection.annotations.clear();
  interaction_.selection.last_trimmed_hi_conns.clear();
  interaction_.selection.has_last_signal_click = false;
  interaction_.selection.last_signal_click_conn_id = 0;
  interaction_.selection.hover_area_id = 0;
  interaction_.selection.hover_area_edge = -1;
  ClearReferenceSelection();
  interaction_.pointer.focused_block_id = 0;
  interaction_.selection.hover_block_id = 0;
  bp_highlight_conn_id_ = 0;
  interaction_.pointer.active_healing_id = 0;
  format_painter_active_ = false;
  trace_state_ = TraceState{};
  interaction_.wiring.has_drop_ghost = false;
  setCursor(Qt::ArrowCursor);
}

const localroute::LocalOrthogonalRouter& CanvasWidget::ActiveView() const {
  if (mode_ == RouteMode::kAsync && async_router_) {
    return async_router_->view();
  }
  if (sync_router_) {
    return *sync_router_;
  }
  if (async_router_) {
    return async_router_->view();
  }
  static const localroute::LocalOrthogonalRouter kEmptyView{
      localroute::Config{}};
  return kEmptyView;
}

void CanvasWidget::RefreshWorldBounds() {
  const localroute::Rect prev = scene_.routing.world_bounds;
  const auto& view = ActiveView();
  const auto& blocks = view.all_blocks();
  double min_x = std::numeric_limits<double>::max();
  double min_y = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double max_y = std::numeric_limits<double>::lowest();
  bool has_geom = false;
  auto expand_point = [&](double x, double y) {
    if (!std::isfinite(x) || !std::isfinite(y)) return;
    has_geom = true;
    min_x = std::min(min_x, x);
    min_y = std::min(min_y, y);
    max_x = std::max(max_x, x);
    max_y = std::max(max_y, y);
  };
  auto expand_rect = [&](const localroute::Rect& r) {
    if (!std::isfinite(r.l) || !std::isfinite(r.t) || !std::isfinite(r.r) ||
        !std::isfinite(r.b) || r.l > r.r || r.t > r.b) {
      return;
    }
    expand_point(r.l, r.t);
    expand_point(r.r, r.b);
  };

  for (const auto& kv : blocks) {
    expand_rect(kv.second.rect);
  }
  for (const CanvasAnnotation& ann : canvas_model_.annotations()) {
    expand_rect(ann.rect);
  }
  for (const auto& rkv : view.all_routes()) {
    for (const localroute::Point& pt : rkv.second.points) {
      expand_point(pt.x, pt.y);
    }
  }

  if (!has_geom) {
    scene_.routing.world_bounds = {-400.0, -300.0, 400.0, 300.0};
  } else {
    scene_.routing.world_bounds = {min_x, min_y, max_x, max_y};
  }
  if (std::abs(prev.l - scene_.routing.world_bounds.l) > 1e-6 ||
      std::abs(prev.t - scene_.routing.world_bounds.t) > 1e-6 ||
      std::abs(prev.r - scene_.routing.world_bounds.r) > 1e-6 ||
      std::abs(prev.b - scene_.routing.world_bounds.b) > 1e-6) {
    InvalidateMinimapCache(false);
  }
}

// 安全消费异步结果并兜底捕获后台一次性重抛的异常；
// 停止定时器须以 NeedsPoll() 为准，而非 polled_count == 0。
bool CanvasWidget::SafePollAsync(std::size_t max_results,
                                 std::vector<localroute::Id>* updated_ids,
                                 std::size_t* polled_count) {
  if (polled_count) *polled_count = 0;
  if (!async_router_) return false;
  try {
    const std::size_t n = async_router_->Poll(max_results, updated_ids);
    if (polled_count) *polled_count = n;
    return true;
  } catch (const std::exception& e) {
    async_timer_.stop();
    qWarning("AsyncLocalRouter::Poll failed: %s", e.what());
  } catch (...) {
    async_timer_.stop();
    qWarning("AsyncLocalRouter::Poll failed with unknown exception");
  }
  return false;
}

bool CanvasWidget::CheckIdCapacity(localroute::Id next, std::uint64_t count) {
  if (canvas::core::PageIdCounters::CanAllocate(next, count)) return true;
  emit StatusMessageRequested(tr("Not enough project IDs for this operation."));
  return false;
}

// 大型自动排版快照（>= 1000 块）按上限自动裁剪最旧命令的折线数组，
// 防止连续多次全图排版在撤销栈内堆积巨量内存。
void CanvasWidget::PushEditPayload(EditPayload payload, const QString& text,
                                   bool already_applied) {
  if (!scene_.pages.undo_stack) return;
  InvalidateMinimapCache(false);
  auto* cmd =
      new CanvasEditCommand(this, std::move(payload), text, already_applied);
  const EditPayload::Kind kind = cmd->payload().kind;
  const bool track_large = kind == EditPayload::Kind::kAutoArrange &&
                           cmd->payload().after_rects.size() >= 1000;
  scene_.pages.undo_stack->push(cmd);
  if (kind == EditPayload::Kind::kModifyAnnotations ||
      kind == EditPayload::Kind::kAnnotationDelta) {
    RefreshWorldBounds();
  }
  emit StatusChanged();
  if (track_large) {
    scene_.pages.large_auto_arrange_cmds.push_back(cmd);
    const std::size_t limit = std::max<std::size_t>(
        1, interaction_config_.auto_layout_max_undo_snapshots);
    while (scene_.pages.large_auto_arrange_cmds.size() > limit) {
      CanvasEditCommand* oldest = scene_.pages.large_auto_arrange_cmds.front();
      scene_.pages.large_auto_arrange_cmds.pop_front();
      if (oldest) {
        oldest->PruneRoutes();
      }
    }
  }
}

void CanvasWidget::UnregisterLargeAutoArrangeCommand(CanvasEditCommand* cmd) {
  if (!cmd || scene_.pages.large_auto_arrange_cmds.empty()) return;
  for (auto it = scene_.pages.large_auto_arrange_cmds.begin();
       it != scene_.pages.large_auto_arrange_cmds.end();) {
    if (*it == cmd) {
      it = scene_.pages.large_auto_arrange_cmds.erase(it);
    } else {
      ++it;
    }
  }
}

void CanvasWidget::EnsureAsyncTimerRunning() {
  if (mode_ == RouteMode::kAsync && async_router_ && !async_timer_.isActive() &&
      async_router_->NeedsPoll()) {
    async_timer_.start();
  }
}

void CanvasWidget::RestoreRoutesBatch(
    const std::vector<std::pair<localroute::Id, localroute::Route>>& routes) {
  std::vector<localroute::Id> ids;
  ids.reserve(routes.size());
  const auto& all_conns = ActiveView().all_conns();
  for (const auto& kv : routes) {
    if (!all_conns.count(kv.first)) continue;
    if (mode_ == RouteMode::kSync && sync_router_) {
      if (kv.second.status == localroute::Status::kPending ||
          kv.second.points.size() < 2) {
        continue;
      }
      sync_router_->RestoreRoute(kv.first, kv.second);
    } else if (mode_ == RouteMode::kAsync && async_router_) {
      async_router_->RestoreRoute(kv.first, kv.second);
    }
    ids.push_back(kv.first);
  }
  UpdateRouteCacheForIds(ids);
}

void CanvasWidget::CaptureInternalDragRoutes() {
  interaction_.block_drag.initial_routes.clear();
  if (interaction_.block_drag.initial_rects.empty()) return;
  const auto& view = ActiveView();
  const auto& all_routes = view.all_routes();
  std::unordered_set<localroute::Id> seen_cids;
  for (const auto& entry : interaction_.block_drag.initial_rects) {
    for (localroute::Id cid : view.adjacent_conns(entry.first)) {
      if (!seen_cids.insert(cid).second) continue;
      const auto route = all_routes.find(cid);
      if (route != all_routes.end()) {
        interaction_.block_drag.initial_routes.emplace_back(cid, route->second);
      }
    }
  }
}

std::vector<localroute::Id> CanvasWidget::BoundaryDragConnectors() const {
  const auto& view = ActiveView();
  const auto& all_conns = view.all_conns();
  std::unordered_set<localroute::Id> moved;
  moved.reserve(interaction_.block_drag.initial_rects.size());
  for (const auto& entry : interaction_.block_drag.initial_rects)
    moved.insert(entry.first);
  std::unordered_set<localroute::Id> seen;
  std::vector<localroute::Id> boundary;
  for (const auto& entry : interaction_.block_drag.initial_rects) {
    for (localroute::Id cid : view.adjacent_conns(entry.first)) {
      if (!seen.insert(cid).second) continue;
      const auto cit = all_conns.find(cid);
      if (cit == all_conns.end()) continue;
      if (moved.count(cit->second.src) != moved.count(cit->second.dst)) {
        boundary.push_back(cid);
      }
    }
  }
  std::sort(boundary.begin(), boundary.end());
  return boundary;
}

void CanvasWidget::RestoreInternalDragRoutes(
    double dx, double dy, std::vector<localroute::Id>* restored_ids) {
  std::unordered_set<localroute::Id> moved;
  moved.reserve(interaction_.block_drag.initial_rects.size());
  for (const auto& entry : interaction_.block_drag.initial_rects)
    moved.insert(entry.first);
  const auto& conns = ActiveView().all_conns();
  for (const auto& entry : interaction_.block_drag.initial_routes) {
    const auto conn = conns.find(entry.first);
    if (conn == conns.end() || !moved.count(conn->second.src) ||
        !moved.count(conn->second.dst) ||
        entry.second.status == localroute::Status::kPending ||
        entry.second.points.size() < 2) {
      continue;
    }
    localroute::Route translated = entry.second;
    for (localroute::Point& point : translated.points) {
      point.x += dx;
      point.y += dy;
    }
    if (mode_ == RouteMode::kSync && sync_router_) {
      sync_router_->RestoreRoute(entry.first, std::move(translated));
    } else if (mode_ == RouteMode::kAsync && async_router_) {
      async_router_->RestoreRoute(entry.first, std::move(translated));
    }
    if (restored_ids) restored_ids->push_back(entry.first);
  }
}

void CanvasWidget::SyncAttachedDanglingSignals() {
  const auto& blocks = ActiveView().all_blocks();
  for (CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    if (d.is_branch_anchor || d.points.size() < 2) continue;
    const auto bit = blocks.find(d.attached_block_id);
    if (bit == blocks.end()) continue;
    const localroute::Point pin = PinPos(bit->second, d.attached_pin_id);
    const localroute::Point anchor =
        d.attached_at_start ? d.points.front() : d.points.back();
    const double dx = pin.x - anchor.x;
    const double dy = pin.y - anchor.y;
    if (std::abs(dx) > 1e-6 || std::abs(dy) > 1e-6) {
      for (localroute::Point& pt : d.points) {
        pt.x += dx;
        pt.y += dy;
      }
    }
  }
}

void CanvasWidget::ApplyBlockMovesDelta(
    const std::vector<std::pair<localroute::Id, localroute::Rect>>& moves) {
  if (moves.empty()) return;
  std::vector<localroute::Id> ids;
  ids.reserve(moves.size());
  for (const auto& m : moves) ids.push_back(m.first);
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->MoveBlocksBatch(moves);
    const auto changed = sync_router_->RerouteAffected(ids, true);
    UpdateRouteCacheForIds(changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Move(moves);
    async_router_->Settle();
    std::vector<localroute::Id> updated;
    const bool poll_ok = SafePollAsync(128, &updated);
    for (localroute::Id id : ids) UpdateRouteBoundsFromBlock(id);
    if (!updated.empty()) UpdateRouteCacheForIds(updated);
    if (poll_ok) EnsureAsyncTimerRunning();
  }
  SyncAttachedDanglingSignals();
}

void CanvasWidget::AddBlockIncremental(localroute::Block blk) {
  canvas_model_.EnsureBlock(blk.id, "Block" + std::to_string(blk.id));
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->AddBlock(std::move(blk));
    const auto changed = sync_router_->RerouteAffected({});
    UpdateRouteCacheForIds(changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->AddBlock(std::move(blk));
    EnsureAsyncTimerRunning();
  }
}

void CanvasWidget::RemoveBlockIncremental(localroute::Id bid) {
  std::vector<localroute::Id> removed_conns;
  if (ActiveView().all_blocks().count(bid)) {
    removed_conns = ActiveView().adjacent_conns(bid);
  }
  if (mode_ == RouteMode::kSync && sync_router_) {
    if (sync_router_->all_blocks().count(bid)) sync_router_->RemoveBlock(bid);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    if (async_router_->view().all_blocks().count(bid)) {
      async_router_->RemoveBlock(bid);
    }
    EnsureAsyncTimerRunning();
  }
  canvas_model_.RemoveBlock(bid);
  scene_.pages.content_preview_cache.erase(bid);
  for (localroute::Id cid : removed_conns) {
    canvas_model_.RemoveSignal(cid);
    RemoveRouteCacheEntry(cid);
  }
}

void CanvasWidget::SyncRouterEquipotentialNets() {
  InvalidateConnectionNetCache();
  if (!sync_router_ && !async_router_) {
    return;
  }
  bool any_physical = false;
  for (const auto& ckv : ActiveView().all_conns()) {
    const CanvasSignalState* sig = canvas_model_.FindSignal(ckv.first);
    if (sig && sig->type == SignalType::kPhysical) {
      any_physical = true;
      break;
    }
  }
  const auto& existing = ActiveView().equipotential_net_ids();
  std::unordered_map<localroute::Id, std::uint64_t> phys_nets;
  if (any_physical) {
    const auto& all_nets = CachedConnectionNetIds();
    for (const auto& kv : all_nets) {
      const CanvasSignalState* sig = canvas_model_.FindSignal(kv.first);
      if (sig && sig->type == SignalType::kPhysical) {
        phys_nets.emplace(kv.first, kv.second);
      }
    }
  } else if (existing.empty()) {
    return;
  }
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->SetEquipotentialNetIds(std::move(phys_nets));
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->SetEquipotentialNetIds(std::move(phys_nets));
  }
}

void CanvasWidget::AddConnectorIncremental(localroute::Conn conn,
                                           const localroute::Route* opt_route,
                                           bool sync_nets) {
  const localroute::Id cid = conn.id;
  canvas_model_.EnsureSignal(cid);
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->AddConnector(conn);
    if (sync_nets) {
      SyncRouterEquipotentialNets();
    }
    if (opt_route != nullptr &&
        opt_route->status != localroute::Status::kPending &&
        !opt_route->points.empty()) {
      sync_router_->RestoreRoute(cid, *opt_route);
    } else {
      sync_router_->RouteConnector(cid);
    }
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->AddConnector(conn);
    if (sync_nets) {
      SyncRouterEquipotentialNets();
    }
    if (opt_route != nullptr &&
        opt_route->status != localroute::Status::kPending &&
        !opt_route->points.empty()) {
      async_router_->RestoreRoute(cid, *opt_route);
    }
    EnsureAsyncTimerRunning();
  }
  AddRouteCacheEntry(cid);
}

void CanvasWidget::RemoveConnectorIncremental(localroute::Id cid) {
  if (mode_ == RouteMode::kSync && sync_router_) {
    if (sync_router_->all_conns().count(cid)) {
      sync_router_->RemoveConnector(cid);
    }
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    if (async_router_->view().all_conns().count(cid)) {
      async_router_->RemoveConnector(cid);
    }
    EnsureAsyncTimerRunning();
  }
  canvas_model_.RemoveSignal(cid);
  RemoveRouteCacheEntry(cid);
}

void CanvasWidget::ClearAllSelectionSets() {
  interaction_.selection.blocks.clear();
  interaction_.selection.highlighted_conns.clear();
  interaction_.selection.dangling_ids.clear();
  interaction_.selection.annotations.clear();
  interaction_.selection.area_ids.clear();
  interaction_.selection.selected_area_id = 0;
  ClearReferenceSelection();
  interaction_.selection.has_last_signal_click = false;
  interaction_.selection.last_signal_click_conn_id = 0;
}

std::size_t CanvasWidget::TotalSelectedItemCount() const {
  std::size_t area_cnt = interaction_.selection.area_ids.size();
  if (interaction_.selection.selected_area_id != 0 &&
      interaction_.selection.area_ids.count(
          interaction_.selection.selected_area_id) == 0) {
    ++area_cnt;
  }
  return interaction_.selection.blocks.size() +
         interaction_.selection.highlighted_conns.size() +
         interaction_.selection.dangling_ids.size() +
         interaction_.selection.annotations.size() + area_cnt;
}

bool CanvasWidget::IsMultiSelectionActive() const {
  return TotalSelectedItemCount() >= 2;
}

bool CanvasWidget::IsReferenceConnEnhanced(localroute::Id cid) const {
  if (interaction_.selection.reference_kind != ReferenceSelectionKind::kConn ||
      interaction_.selection.reference_conn_id == 0 ||
      interaction_.selection.reference_conn_id != cid ||
      interaction_.selection.highlighted_conns.count(cid) == 0) {
    return false;
  }
  const bool no_other_sel = interaction_.selection.blocks.empty() &&
                            interaction_.selection.dangling_ids.empty() &&
                            interaction_.selection.annotations.empty() &&
                            interaction_.selection.area_ids.empty() &&
                            interaction_.selection.selected_area_id == 0;
  if (no_other_sel && AreHighlightedConnsSingleNet()) {
    return false;
  }
  return IsMultiSelectionActive();
}

bool CanvasWidget::ShouldDrawReferenceBlockBrackets() const {
  return IsMultiSelectionActive() &&
         interaction_.selection.reference_kind ==
             ReferenceSelectionKind::kBlock &&
         interaction_.selection.reference_block_id != 0 &&
         interaction_.selection.blocks.count(
             interaction_.selection.reference_block_id) != 0 &&
         !IsBusbarBlock(interaction_.selection.reference_block_id);
}

void CanvasWidget::SetReferenceBlock(localroute::Id id) {
  if (id == 0) {
    ClearReferenceSelection();
    return;
  }
  interaction_.selection.reference_kind = ReferenceSelectionKind::kBlock;
  interaction_.selection.reference_block_id = id;
  interaction_.selection.reference_conn_id = 0;
}

void CanvasWidget::SetReferenceConn(localroute::Id id) {
  if (id == 0) {
    ClearReferenceSelection();
    return;
  }
  interaction_.selection.reference_kind = ReferenceSelectionKind::kConn;
  interaction_.selection.reference_conn_id = id;
  interaction_.selection.reference_block_id = 0;
}

void CanvasWidget::ClearReferenceSelection() {
  interaction_.selection.reference_kind = ReferenceSelectionKind::kNone;
  interaction_.selection.reference_block_id = 0;
  interaction_.selection.reference_conn_id = 0;
}

void CanvasWidget::ReconcileReferenceSelection() {
  if (interaction_.selection.reference_kind == ReferenceSelectionKind::kBlock &&
      interaction_.selection.reference_block_id != 0 &&
      interaction_.selection.blocks.count(
          interaction_.selection.reference_block_id) != 0) {
    return;
  }
  if (interaction_.selection.reference_kind == ReferenceSelectionKind::kConn &&
      interaction_.selection.reference_conn_id != 0 &&
      interaction_.selection.highlighted_conns.count(
          interaction_.selection.reference_conn_id) != 0) {
    return;
  }
  if (!interaction_.selection.blocks.empty()) {
    SetReferenceBlock(*interaction_.selection.blocks.begin());
  } else if (!interaction_.selection.highlighted_conns.empty()) {
    SetReferenceConn(*interaction_.selection.highlighted_conns.begin());
  } else {
    ClearReferenceSelection();
  }
}

void CanvasWidget::CaptureSelectedAnnotationsForDrag() {
  interaction_.block_drag.initial_annotations.clear();
  interaction_.block_drag.before_annotations_snapshot.clear();
  std::unordered_set<localroute::Id> ids = interaction_.selection.annotations;
  ids.insert(interaction_.selection.area_ids.begin(),
             interaction_.selection.area_ids.end());
  if (interaction_.selection.selected_area_id != 0)
    ids.insert(interaction_.selection.selected_area_id);
  if (ids.empty()) return;
  // Ordinary one-note drags already captured the initial rectangle at press.
  const auto* note = Gesture<AnnotationMoveSession>();
  if (interaction_.pointer.drag_kind == DragKind::kMoveAnnotation && note &&
      ids.size() == 1 && ids.count(note->id)) {
    return;
  }
  interaction_.block_drag.before_annotations_snapshot =
      canvas_model_.annotations();
  for (const CanvasAnnotation& a : canvas_model_.annotations()) {
    if (ids.count(a.id)) {
      interaction_.block_drag.initial_annotations.emplace_back(a.id, a.rect);
    }
  }
  if (interaction_.block_drag.initial_annotations.empty()) {
    interaction_.block_drag.before_annotations_snapshot.clear();
  }
}

void CanvasWidget::PruneStaleSelectionAndClickConnect() {
  const auto& view = ActiveView();
  const auto& live_blocks = view.all_blocks();
  const auto& live_conns = view.all_conns();

  for (auto it = interaction_.selection.blocks.begin();
       it != interaction_.selection.blocks.end();) {
    if (!live_blocks.count(*it)) {
      it = interaction_.selection.blocks.erase(it);
    } else {
      ++it;
    }
  }
  for (auto it = interaction_.selection.highlighted_conns.begin();
       it != interaction_.selection.highlighted_conns.end();) {
    if (!live_conns.count(*it)) {
      it = interaction_.selection.highlighted_conns.erase(it);
    } else {
      ++it;
    }
  }
  ReconcileReferenceSelection();
  if (interaction_.pointer.focused_block_id != 0 &&
      !live_blocks.count(interaction_.pointer.focused_block_id)) {
    interaction_.pointer.focused_block_id =
        interaction_.selection.reference_block_id;
  }
  if (interaction_.selection.last_signal_click_conn_id != 0 &&
      !interaction_.selection.highlighted_conns.count(
          interaction_.selection.last_signal_click_conn_id)) {
    interaction_.selection.has_last_signal_click = false;
    interaction_.selection.last_signal_click_conn_id = 0;
  }

  std::unordered_set<localroute::Id> live_dangling;
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    live_dangling.insert(d.id);
  }
  for (auto it = interaction_.selection.dangling_ids.begin();
       it != interaction_.selection.dangling_ids.end();) {
    if (!live_dangling.count(*it)) {
      it = interaction_.selection.dangling_ids.erase(it);
    } else {
      ++it;
    }
  }

  std::unordered_set<localroute::Id> live_annotations;
  for (const CanvasAnnotation& a : canvas_model_.annotations()) {
    live_annotations.insert(a.id);
  }
  for (auto it = interaction_.selection.annotations.begin();
       it != interaction_.selection.annotations.end();) {
    if (!live_annotations.count(*it)) {
      it = interaction_.selection.annotations.erase(it);
    } else {
      ++it;
    }
  }
  for (auto it = interaction_.selection.area_ids.begin();
       it != interaction_.selection.area_ids.end();) {
    if (!live_annotations.count(*it)) {
      it = interaction_.selection.area_ids.erase(it);
    } else {
      ++it;
    }
  }
  if (interaction_.selection.selected_area_id != 0 &&
      !live_annotations.count(interaction_.selection.selected_area_id)) {
    interaction_.selection.selected_area_id = 0;
  }

  if (interaction_.wiring.click_connect_active) {
    const bool src_missing =
        !interaction_.wiring.click_connect_src.valid ||
        !live_blocks.count(interaction_.wiring.click_connect_src.block_id);
    const bool dangling_missing =
        interaction_.wiring.click_connect_dangling_id != 0 &&
        !live_dangling.count(interaction_.wiring.click_connect_dangling_id);
    if (src_missing || dangling_missing) {
      CancelPortClickConnect();
    } else {
      interaction_.wiring.compatible_port_targets =
          CollectCompatiblePortTargets(interaction_.wiring.click_connect_src);
      if (interaction_.wiring.click_connect_dangling_id == 0) {
        interaction_.wiring.compatible_dangling_targets =
            CollectCompatibleDanglingTargets(
                interaction_.wiring.click_connect_src);
      }
    }
  }
}

void CanvasWidget::RefreshAfterIncrementalEdit() {
  SyncRouterEquipotentialNets();
  const auto& view = ActiveView();
  scene_.routing.current_block_count =
      static_cast<unsigned>(view.all_blocks().size());
  scene_.routing.current_conn_count =
      static_cast<unsigned>(view.all_conns().size());
  RefreshWorldBounds();
  EnsureAsyncTimerRunning();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit SelectionChanged();
}
