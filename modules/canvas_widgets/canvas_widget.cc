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

#include "canvas_geometry.h"
#include "interaction_config.h"
#include "ui_icons.h"

using namespace canvas_geometry;

CanvasWidget::CanvasWidget(QWidget* parent) : QWidget(parent) {
  setFocusPolicy(Qt::StrongFocus);
  setMouseTracking(true);
  setAcceptDrops(true);
  setContextMenuPolicy(Qt::PreventContextMenu);
  setAutoFillBackground(false);
  last_dpr_ = std::max(1.0, devicePixelRatioF());
  fps_clock_.start();
  InitRenderPipeline();
  shortcut_registry_.RegisterDefaults();
  SyncCameraState();

  undo_stack_ = EnsurePageUndoStack(0);

  async_timer_.setInterval(16);
  connect(&async_timer_, &QTimer::timeout, this, &CanvasWidget::OnAsyncTick);
  edge_scroll_timer_.setInterval(interaction_config_.edge_scroll_interval_ms);
  connect(&edge_scroll_timer_, &QTimer::timeout, this,
          &CanvasWidget::OnEdgeScrollTick);
  hover_name_timer_.setSingleShot(true);
  hover_name_timer_.setInterval(interaction_config_.block_name_hover_delay_ms);
  connect(&hover_name_timer_, &QTimer::timeout, this, [this]() {
    if (drag_kind_ == DragKind::kNone && hover_block_id_ != 0) {
      hover_name_revealed_block_id_ = hover_block_id_;
      update();
    }
  });
  port_value_refresh_timer_.setSingleShot(true);
  connect(&port_value_refresh_timer_, &QTimer::timeout, this, [this]() {
    if (port_value_refresh_pending_) {
      port_value_refresh_pending_ = false;
      ++port_value_refresh_count_;
      update();
    }
  });
  view_anim_timer_.setInterval(16);
  connect(&view_anim_timer_, &QTimer::timeout, this,
          &CanvasWidget::StepCameraAnimation);
  minimap_refresh_timer_.setSingleShot(true);
  minimap_refresh_timer_.setInterval(100);
  connect(&minimap_refresh_timer_, &QTimer::timeout, this, [this]() {
    if (minimap_cache_dirty_ && drag_kind_ == DragKind::kNone) {
      update();
    }
  });
  connect(this, &CanvasWidget::SelectionChanged, this,
          [this]() { InvalidateMinimapCache(false); });
  space_hold_timer_.setSingleShot(true);
  space_hold_timer_.setInterval(interaction_config_.minimap_delay_ms);
  connect(&space_hold_timer_, &QTimer::timeout, this, [this]() {
    if (drag_kind_ == DragKind::kNone && space_pressed_ &&
        !space_gesture_consumed_ && ContentsExceedViewport()) {
      minimap_visible_ = true;
      space_gesture_consumed_ = true;
      SetHintsMode(HintsMode::kPanAndZoom);
      update();
    }
  });

  // Initialize crisp canvas overlay widgets.
  symbol_evaluator_ = std::make_shared<canvas::core::DefaultSymbolEvaluator>();
  quick_insert_popup_ = new QuickInsertPopup(this);
  connect(
      quick_insert_popup_, &QuickInsertPopup::BlockChosen, this,
      [this](const BlockTemplate& tmpl) {
        const auto session = std::exchange(quick_insert_session_, std::nullopt);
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
        if (!CheckIdCapacity(next_block_id_) ||
            (has_dangling && !CheckIdCapacity(next_conn_id_)))
          return;
        const bool use_macro = has_dangling && undo_stack_ != nullptr;
        if (use_macro) {
          undo_stack_->beginMacro(QStringLiteral("Insert and Connect Block"));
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
            selected_dangling_ids_.erase(dangling_id);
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
          undo_stack_->endMacro();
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
  connect(quick_insert_popup_, &QuickInsertPopup::ActionChosen, this,
          [this](const QString& action_id) {
            const auto session =
                std::exchange(quick_insert_session_, std::nullopt);
            if (!session || GuardCanvasLocked()) return;
            const QPointF world_pt = ScreenToWorld(session->screen_position);
            if (action_id == QStringLiteral("create_annotation") ||
                action_id == QStringLiteral("create_markup")) {
              CanvasAnnotation a;
              a.rect = {world_pt.x(), world_pt.y(), world_pt.x() + 180.0,
                        world_pt.y() + 68.0};
              if (!CheckQuickInsertRect(a.rect) ||
                  !CheckIdCapacity(next_annotation_id_))
                return;
              a.id = next_annotation_id_++;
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
                  !CheckIdCapacity(next_annotation_id_))
                return;
              a.id = next_annotation_id_++;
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
  connect(quick_insert_popup_, &QuickInsertPopup::Cancelled, this,
          [this]() { quick_insert_session_.reset(); });

  hints_panel_ = new HintsPanelWidget(this);
  connect(hints_panel_, &HintsPanelWidget::ShortcutsHelpRequested, this,
          [this]() {
            ShortcutsHelpDialog dlg(this);
            dlg.exec();
          });

  editor_palette_ = new EditorPaletteWidget(this);
  connect(editor_palette_, &EditorPaletteWidget::ToolSelected, this,
          [this](PaletteTool tool) {
            palette_tool_ = tool;
            UpdateIdleCursor(last_mouse_pos_,
                             QApplication::keyboardModifiers());
          });
  connect(editor_palette_, &EditorPaletteWidget::CreateImageRequested, this,
          [this]() {
            if (GuardCanvasLocked()) return;
            const QPointF center =
                ScreenToWorld(QPointF(width() * 0.5, height() * 0.5));
            if (!CheckIdCapacity(next_annotation_id_)) return;
            CanvasAnnotation img;
            img.id = next_annotation_id_++;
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
            editor_palette_->SetActiveTool(PaletteTool::kPointer);
            palette_tool_ = PaletteTool::kPointer;
            update();
          });
  connect(editor_palette_, &EditorPaletteWidget::ViewmarksMenuRequested, this,
          &CanvasWidget::ShowViewmarksMenu);
  connect(editor_palette_, &EditorPaletteWidget::CanvasLockToggled, this,
          [this](bool locked) { SetCanvasLocked(locked); });

  trace_nav_bar_ = new TraceNavBarWidget(this);
  connect(trace_nav_bar_, &TraceNavBarWidget::StepBackwardRequested, this,
          [this]() { StepSignalTrace(false); });
  connect(trace_nav_bar_, &TraceNavBarWidget::StepForwardRequested, this,
          [this]() { StepSignalTrace(true); });
  connect(trace_nav_bar_, &TraceNavBarWidget::PrevCandidateRequested, this,
          [this]() { CycleTraceCandidate(-1); });
  connect(trace_nav_bar_, &TraceNavBarWidget::NextCandidateRequested, this,
          [this]() { CycleTraceCandidate(1); });
  connect(trace_nav_bar_, &TraceNavBarWidget::TogglePortValueRequested, this,
          [this]() {
            if (trace_state_.anchor_conn != 0) {
              simulation_visual_preview_enabled_ = true;
              CanvasSignalState& s =
                  canvas_model_.EnsureSignal(trace_state_.anchor_conn);
              s.simulation_value_visible = !s.simulation_value_visible;
              if (s.value_text.empty()) s.value_text = "no data yet";
              MarkProjectModified();
              update();
            }
          });
  connect(trace_nav_bar_, &TraceNavBarWidget::ClearTraceRequested, this,
          &CanvasWidget::ClearSignalTrace);

  action_bar_ = new FloatingActionBarWidget(this);
  connect(action_bar_, &FloatingActionBarWidget::ExpandedChanged, this,
          [this](bool) { SyncActionBarOverlay(); });
  connect(action_bar_, &FloatingActionBarWidget::ActionTriggered, this,
          &CanvasWidget::HandleActionBarCommand);

  edit_time_popup_ = new EditTimeCardPopup(this);
  connect(edit_time_popup_, &EditTimeCardPopup::FixRequested, this,
          [this](localroute::Id bid) {
            if (GuardCanvasLocked()) return;
            if (CanvasBlockState* b = canvas_model_.FindBlock(bid)) {
              b->edit_time_error = false;
              b->edit_time_warning = false;
              b->edit_time_message.clear();
              update();
            }
          });
  connect(edit_time_popup_, &EditTimeCardPopup::SuppressRequested, this,
          [this](localroute::Id bid) {
            if (GuardCanvasLocked()) return;
            if (CanvasBlockState* b = canvas_model_.FindBlock(bid)) {
              b->edit_time_suppressed = true;
              update();
            }
          });
  connect(edit_time_popup_, &EditTimeCardPopup::HelpRequested, this,
          [this](const QString& topic) {
            QMessageBox::information(
                this, QStringLiteral("Edit-Time Diagnostic Help"),
                QString("Diagnostic rule: %1\nVerify port types, sample times, "
                        "or unconnected signals.")
                    .arg(topic));
          });

  port_value_popover_ = new PortValuePopover(this);
  connect(port_value_popover_, &PortValuePopover::BusLeafFilterChanged, this,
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
  bus_element_picker_ = new BusElementPickerPopup(this);
  connect(bus_element_picker_, &BusElementPickerPopup::ElementSelected, this,
          &CanvasWidget::AddBusSelectorOutputPin);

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
  explorer_toggle_pill_ = make_corner_pill(
      canvas::ui::UiIcon::kPillExplorer, QStringLiteral("Explorer"),
      QStringLiteral("Toggle Explorer Bar"));
  browser_toggle_pill_ = make_corner_pill(
      canvas::ui::UiIcon::kPillLibrary, QStringLiteral("Library"),
      QStringLiteral("Toggle Model Browser / Library"));
  data_badge_pill_ =
      make_corner_pill(canvas::ui::UiIcon::kPillData, QStringLiteral("Data"),
                       QStringLiteral("Model Data & Signals"));
  minimap_toggle_pill_ = make_corner_pill(
      canvas::ui::UiIcon::kFit, QStringLiteral("Map: Auto"),
      QStringLiteral("鸟瞰预览模式 (点击切换 Auto / Always / Off)"));
  perspectives_pill_ = make_corner_pill(canvas::ui::UiIcon::kPillPerspectives,
                                        QStringLiteral("Perspectives"),
                                        QStringLiteral("Canvas Perspectives"));
  connect(explorer_toggle_pill_, &QPushButton::clicked, this,
          &CanvasWidget::ToggleExplorerBarRequested);
  connect(browser_toggle_pill_, &QPushButton::clicked, this,
          &CanvasWidget::ToggleModelBrowserRequested);
  connect(data_badge_pill_, &QPushButton::clicked, this, [this]() {
    SetCompilationVisualPreviewEnabled(!compilation_visual_preview_enabled_);
  });
  connect(minimap_toggle_pill_, &QPushButton::clicked, this,
          &CanvasWidget::CycleMinimapMode);
  connect(perspectives_pill_, &QPushButton::clicked, this,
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
  inline_edit_target_ = EditPayload::TextTarget::kNone;
  if (inline_line_edit_) {
    inline_line_edit_->removeEventFilter(this);
    inline_line_edit_ = nullptr;
  }
  if (inline_text_edit_) {
    inline_text_edit_->removeEventFilter(this);
    inline_text_edit_ = nullptr;
  }
  inline_eval_preview_ = nullptr;
  inline_annot_toolbar_ = nullptr;
  undo_stack_ = nullptr;
  page_undo_stacks_.clear();
  async_router_.reset();
  sync_router_.reset();
}

bool CanvasWidget::is_project_dirty() const {
  if (project_modified_) return true;
  for (const auto& entry : page_undo_stacks_) {
    if (!entry.second->isClean()) return true;
  }
  return false;
}

void CanvasWidget::FinishPendingEdits() {
  CommitInlineEdit();
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
}

void CanvasWidget::MarkProjectModified() {
  project_modified_ = true;
  emit StatusChanged();
}

void CanvasWidget::ClearUndoPreservingChanges() {
  if (!undo_stack_) return;
  const bool dirty = !undo_stack_->isClean();
  undo_stack_->clear();
  if (dirty) undo_stack_->resetClean();
}

QUndoStack* CanvasWidget::EnsurePageUndoStack(localroute::Id page_id) {
  auto it = page_undo_stacks_.find(page_id);
  if (it != page_undo_stacks_.end() && it->second) {
    return it->second.get();
  }
  auto stack = std::make_unique<QUndoStack>(nullptr);
  stack->setUndoLimit(static_cast<int>(InteractionConfig::kUndoStackLimit));
  QUndoStack* raw = stack.get();
  page_undo_stacks_[page_id] = std::move(stack);
  return raw;
}

void CanvasWidget::ClearTransientInteractionState() {
  edge_scroll_timer_.stop();
  space_hold_timer_.stop();
  hover_name_timer_.stop();
  CancelCameraAnimation();
  hover_name_revealed_block_id_ = 0;
  CancelInlineEdit();
  if (edit_time_popup_) edit_time_popup_->hide();
  if (port_value_popover_) port_value_popover_->hide();
  if (bus_element_picker_) bus_element_picker_->hide();
  if (trace_nav_bar_) trace_nav_bar_->hide();
  pressed_already_single_selected_block_ = false;
  pressed_single_block_id_ = 0;
  goto_tear_off_active_ = false;
  goto_tear_off_source_id_ = 0;
  annotation_link_ = {};
  vertex_drag_ = {};
  segment_drag_ = {};
  reattach_ = {};
  subsystem_port_move_ = {};
  inline_port_label_block_id_ = 0;
  inline_port_label_pin_index_ = -1;

  drag_kind_ = DragKind::kNone;
  drag_button_ = Qt::NoButton;
  pan_button_ = Qt::NoButton;
  right_drag_exceeded_ = false;
  space_pressed_ = false;
  space_gesture_consumed_ = false;
  shift_at_press_ = false;
  shift_click_toggle_pending_ = false;
  shift_click_block_ = 0;
  minimap_visible_ = false;
  marquee_additive_ = false;
  has_empty_box_cue_ = false;
  hover_pin_ = PinHit{};
  wire_src_ = PinHit{};
  click_connect_active_ = false;
  click_connect_src_ = PinHit{};
  click_connect_dangling_id_ = 0;
  compatible_port_targets_.clear();
  compatible_dangling_targets_.clear();
  drag_dangling_id_ = 0;
  hover_branch_target_ = BranchTargetHit{};
  hover_busbar_target_ = BusbarAttachTarget{};
  dynamic_plus_block_id_ = 0;
  active_guides_.clear();
  split_preview_ = SplitTargetPreview{};
  preconnect_preview_ = PreconnectPreview{};
  label_drag_ = {};
  ctrl_dup_armed_ = false;
  ctrl_click_block_ = 0;
  ctrl_click_was_selected_ = false;
  has_pending_dup_cmd_ = false;
  pending_dup_cmd_ = EditPayload{};
  drag_initial_rects_.clear();
  drag_initial_routes_.clear();
  drag_initial_annotations_.clear();
  drag_before_annotations_snapshot_.clear();
  dup_prev_selected_blocks_.clear();
  area_drag_block_ids_.clear();
  area_drag_block_initial_.clear();
  area_drag_ann_initial_.clear();
  area_drag_before_routes_.clear();
  area_drag_move_contents_ = true;
  area_drag_duplicate_ = false;
  area_dup_spawned_ = false;
  marquee_enter_order_.clear();
  marquee_base_blocks_.clear();
  marquee_base_conns_.clear();
  marquee_base_dangling_.clear();
  marquee_base_annotations_.clear();
  marquee_base_areas_.clear();
  marquee_base_area_id_ = 0;
  marquee_base_ref_kind_ = ReferenceSelectionKind::kNone;
  marquee_base_ref_block_id_ = 0;
  marquee_base_ref_conn_id_ = 0;
  marquee_base_has_last_sig_click_ = false;
  marquee_base_last_sig_click_world_ = QPointF{};
  marquee_base_last_sig_click_conn_id_ = 0;
  resize_block_id_ = 0;
  resize_corner_ = 0;
  resize_initial_rect_ = localroute::Rect{};
  resize_before_routes_.clear();
  resize_initial_pins_.clear();
  click_selected_candidate_block_ = 0;
  shift_disconnected_conns_.clear();
  shift_signal_visuals_.clear();
  shift_dangling_signals_.clear();
  shift_disconnect_performed_ = false;
  drag_duplicate_ = false;
  selected_dangling_ids_.clear();
  selected_area_id_ = 0;
  selected_area_ids_.clear();
  selected_annotations_.clear();
  last_trimmed_hi_conns_.clear();
  has_last_signal_click_ = false;
  last_signal_click_conn_id_ = 0;
  hover_area_id_ = 0;
  hover_area_edge_ = -1;
  active_annotation_id_ = 0;
  ClearReferenceSelection();
  focused_block_id_ = 0;
  hover_block_id_ = 0;
  bp_highlight_conn_id_ = 0;
  active_healing_id_ = 0;
  format_painter_active_ = false;
  trace_state_ = TraceState{};
  has_drop_ghost_ = false;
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
  const localroute::Rect prev = world_bounds_;
  const auto& blocks = ActiveView().all_blocks();
  if (blocks.empty()) {
    world_bounds_ = {-400.0, -300.0, 400.0, 300.0};
  } else {
    double min_x = std::numeric_limits<double>::max();
    double min_y = std::numeric_limits<double>::max();
    double max_x = std::numeric_limits<double>::lowest();
    double max_y = std::numeric_limits<double>::lowest();
    for (const auto& kv : blocks) {
      const auto& r = kv.second.rect;
      min_x = std::min(min_x, r.l);
      min_y = std::min(min_y, r.t);
      max_x = std::max(max_x, r.r);
      max_y = std::max(max_y, r.b);
    }
    world_bounds_ = {min_x, min_y, max_x, max_y};
  }
  if (std::abs(prev.l - world_bounds_.l) > 1e-6 ||
      std::abs(prev.t - world_bounds_.t) > 1e-6 ||
      std::abs(prev.r - world_bounds_.r) > 1e-6 ||
      std::abs(prev.b - world_bounds_.b) > 1e-6) {
    InvalidateMinimapCache(false);
  }
}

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

void CanvasWidget::PushEditPayload(EditPayload payload, const QString& text,
                                   bool already_applied) {
  if (!undo_stack_) return;
  InvalidateMinimapCache(false);
  auto* cmd =
      new CanvasEditCommand(this, std::move(payload), text, already_applied);
  const bool track_large =
      cmd->payload().kind == EditPayload::Kind::kAutoArrange &&
      cmd->payload().after_rects.size() >= 1000;
  undo_stack_->push(cmd);
  emit StatusChanged();
  if (track_large) {
    large_auto_arrange_cmds_.push_back(cmd);
    const std::size_t limit = std::max<std::size_t>(
        1, interaction_config_.auto_layout_max_undo_snapshots);
    while (large_auto_arrange_cmds_.size() > limit) {
      CanvasEditCommand* oldest = large_auto_arrange_cmds_.front();
      large_auto_arrange_cmds_.pop_front();
      if (oldest) {
        oldest->PruneRoutes();
      }
    }
  }
}

void CanvasWidget::UnregisterLargeAutoArrangeCommand(CanvasEditCommand* cmd) {
  if (!cmd || large_auto_arrange_cmds_.empty()) return;
  for (auto it = large_auto_arrange_cmds_.begin();
       it != large_auto_arrange_cmds_.end();) {
    if (*it == cmd) {
      it = large_auto_arrange_cmds_.erase(it);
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
      sync_router_->RestoreRoute(kv.first, kv.second);
    } else if (mode_ == RouteMode::kAsync && async_router_) {
      async_router_->RestoreRoute(kv.first, kv.second);
    }
    ids.push_back(kv.first);
  }
  UpdateRouteCacheForIds(ids);
}

void CanvasWidget::CaptureInternalDragRoutes() {
  drag_initial_routes_.clear();
  if (drag_initial_rects_.empty()) return;
  const auto& view = ActiveView();
  const auto& all_routes = view.all_routes();
  std::unordered_set<localroute::Id> seen_cids;
  for (const auto& entry : drag_initial_rects_) {
    for (localroute::Id cid : view.adjacent_conns(entry.first)) {
      if (!seen_cids.insert(cid).second) continue;
      const auto route = all_routes.find(cid);
      if (route != all_routes.end()) {
        drag_initial_routes_.emplace_back(cid, route->second);
      }
    }
  }
}

std::vector<localroute::Id> CanvasWidget::BoundaryDragConnectors() const {
  const auto& view = ActiveView();
  const auto& all_conns = view.all_conns();
  std::unordered_set<localroute::Id> moved;
  moved.reserve(drag_initial_rects_.size());
  for (const auto& entry : drag_initial_rects_) moved.insert(entry.first);
  std::unordered_set<localroute::Id> seen;
  std::vector<localroute::Id> boundary;
  for (const auto& entry : drag_initial_rects_) {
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
  moved.reserve(drag_initial_rects_.size());
  for (const auto& entry : drag_initial_rects_) moved.insert(entry.first);
  const auto& conns = ActiveView().all_conns();
  for (const auto& entry : drag_initial_routes_) {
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
  content_preview_cache_.erase(bid);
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
                                           const localroute::Route* opt_route) {
  const localroute::Id cid = conn.id;
  canvas_model_.EnsureSignal(cid);
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->AddConnector(conn);
    SyncRouterEquipotentialNets();
    if (opt_route != nullptr &&
        opt_route->status != localroute::Status::kPending &&
        !opt_route->points.empty()) {
      sync_router_->RestoreRoute(cid, *opt_route);
    } else {
      sync_router_->RouteConnector(cid);
    }
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->AddConnector(conn);
    SyncRouterEquipotentialNets();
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
  selected_blocks_.clear();
  highlighted_conns_.clear();
  selected_dangling_ids_.clear();
  selected_annotations_.clear();
  selected_area_ids_.clear();
  selected_area_id_ = 0;
  ClearReferenceSelection();
  has_last_signal_click_ = false;
  last_signal_click_conn_id_ = 0;
}

std::size_t CanvasWidget::TotalSelectedItemCount() const {
  std::size_t area_cnt = selected_area_ids_.size();
  if (selected_area_id_ != 0 &&
      selected_area_ids_.count(selected_area_id_) == 0) {
    ++area_cnt;
  }
  return selected_blocks_.size() + highlighted_conns_.size() +
         selected_dangling_ids_.size() + selected_annotations_.size() +
         area_cnt;
}

bool CanvasWidget::IsMultiSelectionActive() const {
  return TotalSelectedItemCount() >= 2;
}

bool CanvasWidget::IsReferenceConnEnhanced(localroute::Id cid) const {
  if (reference_kind_ != ReferenceSelectionKind::kConn ||
      reference_conn_id_ == 0 || reference_conn_id_ != cid ||
      highlighted_conns_.count(cid) == 0) {
    return false;
  }
  const bool no_other_sel =
      selected_blocks_.empty() && selected_dangling_ids_.empty() &&
      selected_annotations_.empty() && selected_area_ids_.empty() &&
      selected_area_id_ == 0;
  if (no_other_sel && AreHighlightedConnsSingleNet()) {
    return false;
  }
  return IsMultiSelectionActive();
}

bool CanvasWidget::ShouldDrawReferenceBlockBrackets() const {
  return IsMultiSelectionActive() &&
         reference_kind_ == ReferenceSelectionKind::kBlock &&
         reference_block_id_ != 0 &&
         selected_blocks_.count(reference_block_id_) != 0 &&
         !IsBusbarBlock(reference_block_id_);
}

void CanvasWidget::SetReferenceBlock(localroute::Id id) {
  if (id == 0) {
    ClearReferenceSelection();
    return;
  }
  reference_kind_ = ReferenceSelectionKind::kBlock;
  reference_block_id_ = id;
  reference_conn_id_ = 0;
}

void CanvasWidget::SetReferenceConn(localroute::Id id) {
  if (id == 0) {
    ClearReferenceSelection();
    return;
  }
  reference_kind_ = ReferenceSelectionKind::kConn;
  reference_conn_id_ = id;
  reference_block_id_ = 0;
}

void CanvasWidget::ClearReferenceSelection() {
  reference_kind_ = ReferenceSelectionKind::kNone;
  reference_block_id_ = 0;
  reference_conn_id_ = 0;
}

void CanvasWidget::ReconcileReferenceSelection() {
  if (reference_kind_ == ReferenceSelectionKind::kBlock &&
      reference_block_id_ != 0 &&
      selected_blocks_.count(reference_block_id_) != 0) {
    return;
  }
  if (reference_kind_ == ReferenceSelectionKind::kConn &&
      reference_conn_id_ != 0 &&
      highlighted_conns_.count(reference_conn_id_) != 0) {
    return;
  }
  if (!selected_blocks_.empty()) {
    SetReferenceBlock(*selected_blocks_.begin());
  } else if (!highlighted_conns_.empty()) {
    SetReferenceConn(*highlighted_conns_.begin());
  } else {
    ClearReferenceSelection();
  }
}

void CanvasWidget::CaptureSelectedAnnotationsForDrag() {
  drag_initial_annotations_.clear();
  drag_before_annotations_snapshot_.clear();
  std::unordered_set<localroute::Id> ids = selected_annotations_;
  ids.insert(selected_area_ids_.begin(), selected_area_ids_.end());
  if (selected_area_id_ != 0) ids.insert(selected_area_id_);
  if (ids.empty()) return;
  // Ordinary one-note drags already captured the initial rectangle at press.
  if (drag_kind_ == DragKind::kMoveAnnotation && ids.size() == 1 &&
      ids.count(active_annotation_id_))
    return;
  drag_before_annotations_snapshot_ = canvas_model_.annotations();
  for (const CanvasAnnotation& a : canvas_model_.annotations()) {
    if (ids.count(a.id)) {
      drag_initial_annotations_.emplace_back(a.id, a.rect);
    }
  }
  if (drag_initial_annotations_.empty()) {
    drag_before_annotations_snapshot_.clear();
  }
}

void CanvasWidget::PruneStaleSelectionAndClickConnect() {
  const auto& view = ActiveView();
  const auto& live_blocks = view.all_blocks();
  const auto& live_conns = view.all_conns();

  for (auto it = selected_blocks_.begin(); it != selected_blocks_.end();) {
    if (!live_blocks.count(*it)) {
      it = selected_blocks_.erase(it);
    } else {
      ++it;
    }
  }
  for (auto it = highlighted_conns_.begin(); it != highlighted_conns_.end();) {
    if (!live_conns.count(*it)) {
      it = highlighted_conns_.erase(it);
    } else {
      ++it;
    }
  }
  ReconcileReferenceSelection();
  if (focused_block_id_ != 0 && !live_blocks.count(focused_block_id_)) {
    focused_block_id_ = reference_block_id_;
  }
  if (last_signal_click_conn_id_ != 0 &&
      !highlighted_conns_.count(last_signal_click_conn_id_)) {
    has_last_signal_click_ = false;
    last_signal_click_conn_id_ = 0;
  }

  std::unordered_set<localroute::Id> live_dangling;
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    live_dangling.insert(d.id);
  }
  for (auto it = selected_dangling_ids_.begin();
       it != selected_dangling_ids_.end();) {
    if (!live_dangling.count(*it)) {
      it = selected_dangling_ids_.erase(it);
    } else {
      ++it;
    }
  }

  std::unordered_set<localroute::Id> live_annotations;
  for (const CanvasAnnotation& a : canvas_model_.annotations()) {
    live_annotations.insert(a.id);
  }
  for (auto it = selected_annotations_.begin();
       it != selected_annotations_.end();) {
    if (!live_annotations.count(*it)) {
      it = selected_annotations_.erase(it);
    } else {
      ++it;
    }
  }
  for (auto it = selected_area_ids_.begin(); it != selected_area_ids_.end();) {
    if (!live_annotations.count(*it)) {
      it = selected_area_ids_.erase(it);
    } else {
      ++it;
    }
  }
  if (selected_area_id_ != 0 && !live_annotations.count(selected_area_id_)) {
    selected_area_id_ = 0;
  }

  if (click_connect_active_) {
    const bool src_missing = !click_connect_src_.valid ||
                             !live_blocks.count(click_connect_src_.block_id);
    const bool dangling_missing =
        click_connect_dangling_id_ != 0 &&
        !live_dangling.count(click_connect_dangling_id_);
    if (src_missing || dangling_missing) {
      CancelPortClickConnect();
    } else {
      compatible_port_targets_ =
          CollectCompatiblePortTargets(click_connect_src_);
      if (click_connect_dangling_id_ == 0) {
        compatible_dangling_targets_ =
            CollectCompatibleDanglingTargets(click_connect_src_);
      }
    }
  }
}

void CanvasWidget::RefreshAfterIncrementalEdit() {
  SyncRouterEquipotentialNets();
  const auto& view = ActiveView();
  current_block_count_ = static_cast<unsigned>(view.all_blocks().size());
  current_conn_count_ = static_cast<unsigned>(view.all_conns().size());
  RefreshWorldBounds();
  EnsureAsyncTimerRunning();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit SelectionChanged();
}
