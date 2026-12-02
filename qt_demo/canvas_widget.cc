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
#include "topology_generator.h"

using namespace canvas_geometry;

namespace {

localroute::Config MakeDemoConfig(bool nudging) {
  const InteractionConfig interaction;
  localroute::Config cfg;
  cfg.enable_channel_nudging = nudging;
  cfg.pin_stub = interaction.preferred_pin_stub_world_px;
  cfg.min_dst_stub = interaction.minimum_destination_stub_world_px;
  return cfg;
}

}  // namespace

CanvasWidget::CanvasWidget(QWidget* parent) : QWidget(parent) {
  setFocusPolicy(Qt::StrongFocus);
  setMouseTracking(true);
  setAcceptDrops(true);
  setContextMenuPolicy(Qt::PreventContextMenu);
  setAutoFillBackground(false);
  last_dpr_ = std::max(1.0, devicePixelRatioF());
  fps_clock_.start();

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
  connect(quick_insert_popup_, &QuickInsertPopup::BlockChosen, this,
          [this](const BlockTemplate& tmpl) {
            const localroute::Id dangling_id = quick_insert_dangling_id_;
            quick_insert_dangling_id_ = 0;
            const QPointF world_pt = ScreenToWorld(quick_insert_screen_position_);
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
            const bool use_macro = has_dangling && undo_stack_ != nullptr;
            if (use_macro) {
              undo_stack_->beginMacro(
                  QStringLiteral("Insert and Connect Block"));
            }
            const localroute::Id id = AddBlockFromTemplate(tmpl, world_pt);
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
            quick_insert_dangling_id_ = 0;
            const QPointF world_pt = ScreenToWorld(quick_insert_screen_position_);
            if (action_id == QStringLiteral("create_annotation") ||
                action_id == QStringLiteral("create_markup")) {
              CanvasAnnotation a;
              a.id = next_annotation_id_++;
              a.kind = action_id == QStringLiteral("create_markup")
                           ? CanvasAnnotationKind::kMarkup
                           : CanvasAnnotationKind::kNote;
              a.rect = {world_pt.x(), world_pt.y(), world_pt.x() + 180.0,
                        world_pt.y() + 68.0};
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
                              quick_insert_screen_position_, init, multiline);
            } else if (action_id == QStringLiteral("create_area")) {
              CanvasAnnotation a;
              a.id = next_annotation_id_++;
              a.kind = CanvasAnnotationKind::kArea;
              a.rect = {world_pt.x(), world_pt.y(), world_pt.x() + 240.0,
                        world_pt.y() + 160.0};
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
          [this]() { quick_insert_dangling_id_ = 0; });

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
            UpdateIdleCursor(last_mouse_pos_, QApplication::keyboardModifiers());
          });
  connect(editor_palette_, &EditorPaletteWidget::CreateImageRequested, this,
          [this]() {
            const QPointF center = ScreenToWorld(QPointF(width() * 0.5, height() * 0.5));
            CanvasAnnotation img;
            img.id = next_annotation_id_++;
            img.kind = CanvasAnnotationKind::kImage;
            img.rect = {center.x() - 70.0, center.y() - 45.0,
                        center.x() + 70.0, center.y() + 45.0};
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
            if (CanvasBlockState* b = canvas_model_.FindBlock(bid)) {
              b->edit_time_error = false;
              b->edit_time_warning = false;
              b->edit_time_message.clear();
              update();
            }
          });
  connect(edit_time_popup_, &EditTimeCardPopup::SuppressRequested, this,
          [this](localroute::Id bid) {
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
            update();
          });
  bus_element_picker_ = new BusElementPickerPopup(this);
  connect(bus_element_picker_, &BusElementPickerPopup::ElementSelected, this,
          &CanvasWidget::AddBusSelectorOutputPin);

  auto make_corner_pill = [&](const QString& label, const QString& tip) {
    auto* btn = new QPushButton(label, this);
    btn->setToolTip(tip);
    btn->setStyleSheet(
        "QPushButton { background: rgba(255,255,255,235); border: 1px solid "
        "#cbd5e1; border-radius: 4px; padding: 2px 7px; font-size: 11px; "
        "color: #475569; }"
        "QPushButton:hover { background: #e2e8f0; color: #0f172a; }");
    btn->adjustSize();
    return btn;
  };
  explorer_toggle_pill_ = make_corner_pill(
      QStringLiteral("Explorer"), QStringLiteral("Toggle Explorer Bar"));
  browser_toggle_pill_ = make_corner_pill(
      QStringLiteral("Library"), QStringLiteral("Toggle Model Browser / Library"));
  data_badge_pill_ = make_corner_pill(
      QStringLiteral("Data"), QStringLiteral("Model Data & Signals"));
  perspectives_pill_ = make_corner_pill(
      QStringLiteral("Perspectives"), QStringLiteral("Canvas Perspectives"));
  connect(explorer_toggle_pill_, &QPushButton::clicked, this,
          &CanvasWidget::ToggleExplorerBarRequested);
  connect(browser_toggle_pill_, &QPushButton::clicked, this,
          &CanvasWidget::ToggleModelBrowserRequested);
  connect(data_badge_pill_, &QPushButton::clicked, this, [this]() {
    SetCompilationVisualPreviewEnabled(!compilation_visual_preview_enabled_);
  });
  connect(perspectives_pill_, &QPushButton::clicked, this, [this]() {
    ShowBreakpointsDialog();
  });

  sync_router_ = std::make_unique<localroute::LocalOrthogonalRouter>();
  LayoutOverlayWidgets();
}

CanvasWidget::~CanvasWidget() {
  async_timer_.stop();
  edge_scroll_timer_.stop();
  space_hold_timer_.stop();
  hover_name_timer_.stop();
  port_value_refresh_timer_.stop();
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
  hover_name_revealed_block_id_ = 0;
  CancelInlineEdit();
  if (quick_insert_popup_) quick_insert_popup_->hide();
  if (edit_time_popup_) edit_time_popup_->hide();
  if (port_value_popover_) port_value_popover_->hide();
  if (bus_element_picker_) bus_element_picker_->hide();
  if (trace_nav_bar_) trace_nav_bar_->hide();
  pressed_already_single_selected_block_ = false;
  pressed_single_block_id_ = 0;
  goto_tear_off_active_ = false;
  goto_tear_off_source_id_ = 0;
  alt_ann_connector_active_ = false;
  alt_ann_connector_id_ = 0;
  inline_port_label_block_id_ = 0;
  inline_port_label_pin_index_ = -1;

  drag_kind_ = DragKind::kNone;
  pan_button_ = Qt::NoButton;
  space_pressed_ = false;
  space_gesture_consumed_ = false;
  minimap_visible_ = false;
  has_empty_box_cue_ = false;
  hover_pin_ = PinHit{};
  wire_src_ = PinHit{};
  click_connect_active_ = false;
  click_connect_src_ = PinHit{};
  compatible_port_targets_.clear();
  hover_branch_target_ = BranchTargetHit{};
  dynamic_plus_block_id_ = 0;
  active_guides_.clear();
  preserve_align_blocks_.clear();
  preserve_align_conns_.clear();
  preserve_align_chain_ = canvas::core::PreserveAlignmentChain{};
  split_preview_ = SplitTargetPreview{};
  preconnect_preview_ = PreconnectPreview{};
  drag_seg_conn_id_ = 0;
  move_label_block_id_ = 0;
  drag_seg_index_ = 0;
  ctrl_dup_armed_ = false;
  has_pending_dup_cmd_ = false;
  pending_dup_cmd_ = EditPayload{};
  drag_initial_rects_.clear();
  drag_initial_routes_.clear();
  dup_prev_selected_blocks_.clear();
  seg_drag_before_routes_.clear();
  resize_before_routes_.clear();
  resize_initial_pins_.clear();
  shift_disconnected_conns_.clear();
  shift_signal_visuals_.clear();
  shift_dangling_signals_.clear();
  shift_disconnect_performed_ = false;
  drag_duplicate_ = false;
  selected_dangling_ids_.clear();
  selected_area_id_ = 0;
  hover_area_id_ = 0;
  hover_area_edge_ = -1;
  active_annotation_id_ = 0;
  reference_block_id_ = 0;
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
  return (mode_ == RouteMode::kAsync && async_router_) ? async_router_->view()
                                                       : *sync_router_;
}

void CanvasWidget::RefreshWorldBounds() {
  const auto& blocks = ActiveView().all_blocks();
  if (blocks.empty()) {
    world_bounds_ = {-400.0, -300.0, 400.0, 300.0};
    return;
  }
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

void CanvasWidget::PushEditPayload(EditPayload payload, const QString& text,
                                   bool already_applied) {
  if (!undo_stack_) return;
  undo_stack_->push(
      new CanvasEditCommand(this, std::move(payload), text, already_applied));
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

void CanvasWidget::AddConnectorIncremental(localroute::Conn conn,
                                           const localroute::Route* opt_route) {
  const localroute::Id cid = conn.id;
  canvas_model_.EnsureSignal(cid);
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->AddConnector(conn);
    if (opt_route != nullptr &&
        opt_route->status != localroute::Status::kPending &&
        !opt_route->points.empty()) {
      sync_router_->RestoreRoute(cid, *opt_route);
    } else {
      sync_router_->RouteConnector(cid);
    }
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->AddConnector(conn);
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

void CanvasWidget::RefreshAfterIncrementalEdit() {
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

void CanvasWidget::InstallInitialRouter(
    localroute::LocalOrthogonalRouter initial) {
  const double min_sz = std::max(ThemeTokens::kMinimumBlockSizePx,
                                 interaction_config_.minimum_block_size_px);
  std::vector<std::pair<localroute::Id, localroute::Rect>> clamped_rects;
  for (const auto& entry : initial.all_blocks()) {
    const localroute::Rect& r = entry.second.rect;
    double w = r.r - r.l;
    double h = r.b - r.t;
    if (w < min_sz || h < min_sz) {
      const double cx = (r.l + r.r) * 0.5;
      const double cy = (r.t + r.b) * 0.5;
      ClampBlockDimensions(&w, &h, min_sz);
      clamped_rects.emplace_back(
          entry.first,
          localroute::Rect{cx - w * 0.5, cy - h * 0.5, cx + w * 0.5, cy + h * 0.5});
    }
  }
  if (!clamped_rects.empty()) {
    initial.MoveBlocksBatch(clamped_rects);
  }

  current_block_count_ = static_cast<unsigned>(initial.all_blocks().size());
  current_conn_count_ = static_cast<unsigned>(initial.all_conns().size());

  std::vector<localroute::Id> block_ids;
  block_ids.reserve(initial.all_blocks().size());
  for (const auto& entry : initial.all_blocks()) {
    block_ids.push_back(entry.first);
  }
  std::sort(block_ids.begin(), block_ids.end());
  for (localroute::Id id : block_ids) {
    canvas_model_.EnsureBlock(id, "Block" + std::to_string(id));
  }
  for (const auto& entry : initial.all_conns()) {
    canvas_model_.EnsureSignal(entry.first);
  }

  QElapsedTimer timer;
  timer.start();
  if (mode_ == RouteMode::kSync) {
    sync_router_ =
        std::make_unique<localroute::LocalOrthogonalRouter>(std::move(initial));
    sync_router_->RouteAllParallel();
  } else {
    async_router_ =
        std::make_unique<localroute::AsyncLocalRouter>(std::move(initial));
  }
  double setup_ms = static_cast<double>(timer.nsecsElapsed()) / 1e6;

  RefreshWorldBounds();
  if (current_block_count_ > 0 && current_block_count_ <= 32) {
    zoom_ = 1.0;
    const double cx = (world_bounds_.l + world_bounds_.r) * 0.5;
    const double cy = (world_bounds_.t + world_bounds_.b) * 0.5;
    pan_offset_ =
        QPointF(width() * 0.5 - cx * zoom_, height() * 0.5 - cy * zoom_);
    UpdateViewportPriority();
  } else {
    ResetLocalView();
  }

  if (mode_ == RouteMode::kAsync && async_router_) {
    QElapsedTimer start_timer;
    start_timer.start();
    async_router_->Prioritize(WorldViewportRect(), {});
    async_router_->StartAll();
    setup_ms += static_cast<double>(start_timer.nsecsElapsed()) / 1e6;
    EnsureAsyncTimerRunning();
  }
  RebuildRouteCache();
  if (compilation_visual_preview_enabled_) {
    SetCompilationVisualPreviewEnabled(true);
  }
  if (simulation_visual_preview_enabled_) {
    SetSimulationVisualPreviewEnabled(true);
  }

  route_time_ms_ = setup_ms;
  RecordRouteSample(setup_ms);
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit SelectionChanged();
}

void CanvasWidget::ResetCanvasStateForLoad() {
  async_timer_.stop();
  async_router_.reset();
  sync_router_.reset();
  ClearTransientInteractionState();
  selected_blocks_.clear();
  highlighted_conns_.clear();
  connected_pins_by_block_.clear();
  route_cache_.clear();
  route_cache_index_.clear();
  route_spatial_index_.Clear(256.0);
  status_counts_.fill(0);
  undo_stack_ = nullptr;
  page_undo_stacks_.clear();
  undo_stack_ = EnsurePageUndoStack(0);
  canvas_model_.Clear();
  next_annotation_id_ = 1;
  next_healing_id_ = 1;
  saved_pages_.clear();
  navigation_stack_.clear();
  nav_history_.clear();
  nav_history_index_ = -1;
  current_page_id_ = 0;
  exited_subsystem_id_ = 0;
  current_page_name_ = "Model";
  viewmarks_.clear();
  content_preview_cache_.clear();
  route_samples_ms_.clear();
  SyncActionBarOverlay();
  emit BreadcrumbChanged(BuildBreadcrumb());
}

void CanvasWidget::LoadTopology(unsigned block_count) {
  ResetCanvasStateForLoad();
  localroute::Config cfg = MakeDemoConfig(channel_nudging_);
  localroute::LocalOrthogonalRouter initial(cfg);
  next_block_id_ = 1;
  next_conn_id_ = 1;
  if (block_count > 0) {
    const localroute::Topology top = localroute::GenerateTopology(block_count);
    for (const auto& b : top.blocks) {
      initial.AddBlock(b);
      next_block_id_ = std::max(next_block_id_, b.id + 1);
    }
    for (const auto& c : top.conns) {
      initial.AddConnector(c);
      next_conn_id_ = std::max(next_conn_id_, c.id + 1);
    }
  }
  InstallInitialRouter(std::move(initial));
}

void CanvasWidget::LoadPresetParallelBundle() {
  ResetCanvasStateForLoad();
  localroute::Config cfg = MakeDemoConfig(channel_nudging_);
  localroute::LocalOrthogonalRouter initial(cfg);
  std::vector<localroute::Pin> b1_pins;
  std::vector<localroute::Pin> b2_pins;
  for (int i = 0; i < 10; ++i) {
    const double y = (2.0 * i + 1.0) / 20.0;
    b1_pins.push_back(
        {static_cast<localroute::Id>(200 + i), 1.0, y, localroute::kRight});
    b2_pins.push_back(
        {static_cast<localroute::Id>(100 + i), 0.0, y, localroute::kLeft});
  }
  initial.AddBlock({1, {0.0, 0.0, 90.0, 260.0}, b1_pins});
  initial.AddBlock({2, {350.0, 60.0, 440.0, 320.0}, b2_pins});
  for (int i = 0; i < 10; ++i) {
    initial.AddConnector({static_cast<localroute::Id>(1 + i), 1,
                          static_cast<localroute::Id>(200 + i), 2,
                          static_cast<localroute::Id>(100 + i)});
  }
  next_block_id_ = 3;
  next_conn_id_ = 11;
  InstallInitialRouter(std::move(initial));
}

void CanvasWidget::LoadPresetCascade() {
  ResetCanvasStateForLoad();
  localroute::Config cfg = MakeDemoConfig(channel_nudging_);
  localroute::LocalOrthogonalRouter initial(cfg);
  initial.AddBlock(
      {9, {0.0, 0.0, 90.0, 50.0}, {{200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock(
      {3, {0.0, 80.0, 90.0, 130.0}, {{200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock(
      {8, {0.0, 160.0, 90.0, 210.0}, {{200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock({10,
                    {270.0, 150.0, 360.0, 230.0},
                    {{100, 0.0, 0.33, localroute::kLeft},
                     {101, 0.0, 0.67, localroute::kLeft}}});
  initial.AddBlock(
      {11, {270.0, 240.0, 360.0, 290.0}, {{100, 0.0, 0.5, localroute::kLeft}}});
  initial.AddBlock(
      {12, {270.0, 320.0, 360.0, 370.0}, {{100, 0.0, 0.5, localroute::kLeft}}});
  initial.AddConnector({1, 9, 200, 10, 100});
  initial.AddConnector({2, 3, 200, 10, 101});
  initial.AddConnector({3, 8, 200, 11, 100});
  initial.AddConnector({4, 8, 200, 12, 100});
  next_block_id_ = 13;
  next_conn_id_ = 5;
  InstallInitialRouter(std::move(initial));
  for (const auto& named :
       std::vector<std::pair<localroute::Id, const char*>>{{9, "Inport1"},
                                                           {3, "Inport2"},
                                                           {8, "Inport3"},
                                                           {10, "Sum"},
                                                           {11, "Gain"},
                                                           {12, "Outport"}}) {
    if (CanvasBlockState* state = canvas_model_.FindBlock(named.first)) {
      state->name = named.second;
      state->generated_name = true;
      if (named.first == 10) {
        state->shape = BlockShape::kSumCircle;
        state->main_parameter = "+-";
      }
      if (named.first == 11) {
        state->shape = BlockShape::kGainTriangle;
        state->main_parameter = "K";
      }
      if (named.first == 9 || named.first == 3 || named.first == 8 ||
          named.first == 12) {
        state->shape = BlockShape::kPill;
        state->main_parameter = "1";
      }
    }
  }
}

void CanvasWidget::LoadPresetModelingShowcase() {
  ResetCanvasStateForLoad();
  localroute::Config cfg = MakeDemoConfig(channel_nudging_);
  localroute::LocalOrthogonalRouter initial(cfg);

  // Full commercial workbench showcase:
  // Area 1 ("Control Loop"): Inports, Gain, Sum, UnitDelay (1/z), Subsystem
  // ("PID Controller" with ContentPreview & port labels), Mux, OutBusElement,
  // Scope, Goto/From, and TeX Note with live AnnotationConnector.
  // Area 2 ("Electro-Mechanical Plant"): Multi-domain Converter + Resistor.
  initial.AddBlock(
      {1, {60, 86, 108, 114}, {{200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock(
      {2, {60, 160, 108, 188}, {{200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock({3,
                    {176, 78, 228, 122},
                    {{100, 0.0, 0.5, localroute::kLeft},
                     {200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock({4,
                    {284, 102, 332, 150},
                    {{100, 0.0, 0.3, localroute::kLeft},
                     {101, 0.0, 0.7, localroute::kLeft},
                     {200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock({5,
                    {392, 92, 520, 174},
                    {{100, 0.0, 0.35, localroute::kLeft},
                     {101, 0.0, 0.65, localroute::kLeft},
                     {200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock({6,
                    {590, 108, 595, 168},
                    {{100, 0.0, 0.25, localroute::kLeft},
                     {101, 0.0, 0.75, localroute::kLeft},
                     {200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock(
      {7, {656, 124, 738, 152}, {{100, 0.0, 0.5, localroute::kLeft}}});
  initial.AddBlock(
      {8, {392, 222, 476, 256}, {{100, 0.0, 0.5, localroute::kLeft}}});
  initial.AddBlock(
      {9, {546, 222, 630, 256}, {{200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock({10,
                    {284, 178, 354, 222},
                    {{100, 0.0, 0.5, localroute::kLeft},
                     {200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock(
      {11, {656, 56, 720, 102}, {{100, 0.0, 0.5, localroute::kLeft}}});
  initial.AddBlock({12,
                    {80, 326, 176, 378},
                    {{100, 0.0, 0.5, localroute::kLeft},
                     {200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock({13,
                    {250, 326, 342, 378},
                    {{100, 0.0, 0.5, localroute::kLeft},
                     {200, 1.0, 0.5, localroute::kRight}}});

  initial.AddConnector({1, 1, 200, 3, 100});
  initial.AddConnector({2, 3, 200, 4, 100});
  initial.AddConnector({3, 2, 200, 10, 100});
  initial.AddConnector({4, 10, 200, 4, 101});
  initial.AddConnector({5, 4, 200, 5, 100});
  initial.AddConnector({6, 2, 200, 5, 101});
  initial.AddConnector({7, 5, 200, 6, 100});
  initial.AddConnector({8, 6, 200, 7, 100});
  initial.AddConnector({9, 5, 200, 8, 100});
  initial.AddConnector({10, 9, 200, 6, 101});
  initial.AddConnector({11, 5, 200, 11, 100});
  initial.AddConnector({12, 12, 200, 13, 100});

  next_block_id_ = 14;
  next_conn_id_ = 13;
  InstallInitialRouter(std::move(initial));

  auto set_b = [&](localroute::Id id, BlockKind kind, BlockShape sh,
                   const char* name, const char* param,
                   bool show_name = false, const char* st = "") {
    CanvasBlockState& b = canvas_model_.EnsureBlock(id, name);
    b.kind = kind;
    b.shape = sh;
    b.name = name;
    b.main_parameter = param;
    b.generated_name = !show_name;
    b.manually_renamed = show_name;
    b.sample_time = st;
    if (canvas::core::IsInlineValueBlockKind(kind)) {
      b.supports_inline_value = true;
    }
  };
  set_b(1, BlockKind::kInport, BlockShape::kPill, "r_cmd", "1", true, "D1");
  set_b(2, BlockKind::kInport, BlockShape::kPill, "y_meas", "2", true, "D2");
  set_b(3, BlockKind::kGain, BlockShape::kGainTriangle, "Gain", "2.5", false, "D1");
  set_b(4, BlockKind::kSum, BlockShape::kSumCircle, "Sum", "+-", false, "D1");
  set_b(5, BlockKind::kSubsystem, BlockShape::kSubsystem, "PID Controller", "",
        true, "D1");
  if (CanvasBlockState* sub = canvas_model_.FindBlock(5)) {
    sub->content_preview = {
        {0.15, 0.25, 0.24, 0.35, BlockShape::kGainTriangle},
        {0.58, 0.25, 0.24, 0.35, BlockShape::kStandardRect}};
    sub->content_preview_wires = {{{0.05, 0.42}, {0.15, 0.42}},
                                  {{0.39, 0.42}, {0.58, 0.42}},
                                  {{0.82, 0.42}, {0.95, 0.42}}};
    sub->port_labels = {{100, "err", "", true},
                        {101, "ref", "", true},
                        {200, "cmd", "", true}};
  }
  set_b(6, BlockKind::kMux, BlockShape::kNarrowBar, "Mux", "", false, "D1");
  set_b(7, BlockKind::kOutBusElement, BlockShape::kOutBusElement, "Out Bus",
        "Bus.cmd", true, "D1");
  if (CanvasBlockState* ob = canvas_model_.FindBlock(7)) {
    ob->tag = "Bus";
    ob->port_labels = {{100, "Bus", "cmd", true}};
  }
  set_b(8, BlockKind::kGoto, BlockShape::kGoto, "Goto", "sigA", true, "D1");
  if (CanvasBlockState* g = canvas_model_.FindBlock(8)) g->tag = "sigA";
  set_b(9, BlockKind::kFrom, BlockShape::kFrom, "From", "sigA", true, "D1");
  if (CanvasBlockState* f = canvas_model_.FindBlock(9)) f->tag = "sigA";
  set_b(10, BlockKind::kUnitDelay, BlockShape::kStandardRect, "Unit Delay",
        "1/z", false, "D2");
  set_b(11, BlockKind::kScope, BlockShape::kStandardRect, "Scope", "", true,
        "D1");

  set_b(12, BlockKind::kPhysicalComponent, BlockShape::kStandardRect,
        "EM Actuator", "K_t", true, "Cont");
  if (CanvasBlockState* em = canvas_model_.FindBlock(12)) {
    em->domain = PhysicalDomain::kElectrical;
    em->secondary_domain = PhysicalDomain::kMechanical;
    em->physical_signal_pins[100] = true;
  }
  set_b(13, BlockKind::kPhysicalComponent, BlockShape::kStandardRect,
        "Load Resistor", "50 Ohm", true, "Cont");
  if (CanvasBlockState* res = canvas_model_.FindBlock(13)) {
    res->domain = PhysicalDomain::kMechanical;
  }

  CanvasAnnotation area1;
  area1.id = next_annotation_id_++;
  area1.kind = CanvasAnnotationKind::kArea;
  area1.rect = {36, 40, 760, 276};
  area1.text = "Control Loop";
  area1.z_order = canvas_model_.NextZOrder();
  canvas_model_.annotations().push_back(std::move(area1));

  CanvasAnnotation area2;
  area2.id = next_annotation_id_++;
  area2.kind = CanvasAnnotationKind::kArea;
  area2.rect = {36, 294, 410, 406};
  area2.text = "Electro-Mechanical Plant";
  area2.color = 0xFFEAF6EE;
  area2.z_order = canvas_model_.NextZOrder();
  canvas_model_.annotations().push_back(std::move(area2));

  CanvasAnnotation note;
  note.id = next_annotation_id_++;
  note.kind = CanvasAnnotationKind::kNote;
  note.rect = {438, 308, 690, 388};
  note.text = "Closed-loop gain \\alpha = 2.5, \\omega_n = 10 rad/s\nDouble-click Controller or press Ctrl+J";
  note.tex_enabled = true;
  note.z_order = canvas_model_.NextZOrder();
  note.connectors.push_back({1, 5, 0, {456.0, 174.0}});
  canvas_model_.annotations().push_back(std::move(note));

  if (CanvasSignalState* s5 = canvas_model_.FindSignal(5)) {
    s5->name = "err_sig";
    s5->visible_name = true;
    s5->logged = true;
    s5->sample_time = "D1";
    s5->value_text = "0.42";
  }
  if (CanvasSignalState* s8 = canvas_model_.FindSignal(8)) {
    s8->name = "Bus.cmd";
    s8->visible_name = true;
    s8->type = SignalType::kVirtualBus;
    s8->sample_time = "D1";
    s8->bus_leaf_values = {{"pos", "1.25"}, {"vel", "0.42"}, {"ok", "true"}};
  }
  if (CanvasSignalState* s12 = canvas_model_.FindSignal(12)) {
    s12->type = SignalType::kPhysical;
    s12->domain = PhysicalDomain::kElectrical;
    s12->sample_time = "Cont";
  }

  RefreshWorldBounds();
  FitAll();
  update();
}

void CanvasWidget::SetRouteMode(RouteMode new_mode) {
  if (mode_ == new_mode) return;
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  if (undo_stack_) undo_stack_->clear();
  async_timer_.stop();
  localroute::LocalOrthogonalRouter model = ActiveView().Clone();
  model.set_enable_channel_nudging(channel_nudging_);
  async_router_.reset();
  sync_router_.reset();
  mode_ = new_mode;

  QElapsedTimer timer;
  timer.start();
  if (mode_ == RouteMode::kSync) {
    sync_router_ =
        std::make_unique<localroute::LocalOrthogonalRouter>(std::move(model));
    sync_router_->RouteAllParallel();
  } else {
    async_router_ =
        std::make_unique<localroute::AsyncLocalRouter>(std::move(model));
    async_router_->Prioritize(WorldViewportRect(),
                              std::vector<localroute::Id>(
                                  selected_blocks_.begin(),
                                  selected_blocks_.end()));
    async_router_->StartAll();
    EnsureAsyncTimerRunning();
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  RebuildRouteCache();
  update();
  emit StatusChanged();
}

void CanvasWidget::SetEnableChannelNudging(bool enabled) {
  if (channel_nudging_ == enabled) return;
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  channel_nudging_ = enabled;
  if (undo_stack_) undo_stack_->clear();
  if (!enabled) {
    async_timer_.stop();
    const auto& cur = ActiveView();
    std::vector<std::pair<localroute::Id, localroute::Route>> user_routes;
    for (const auto& kv : cur.all_routes()) {
      if (kv.second.user_modified &&
          kv.second.status != localroute::Status::kPending &&
          kv.second.points.size() >= 2) {
        user_routes.emplace_back(kv.first, kv.second);
      }
    }
    localroute::Config cfg = cur.config();
    cfg.enable_channel_nudging = false;
    localroute::LocalOrthogonalRouter fresh(cfg);
    for (const auto& kv : cur.all_blocks()) fresh.AddBlock(kv.second);
    for (const auto& kv : cur.all_conns()) fresh.AddConnector(kv.second);
    async_router_.reset();
    sync_router_.reset();
    QElapsedTimer timer;
    timer.start();
    if (mode_ == RouteMode::kSync) {
      sync_router_ =
          std::make_unique<localroute::LocalOrthogonalRouter>(std::move(fresh));
      sync_router_->RouteAllParallel();
      for (const auto& kv : user_routes) {
        sync_router_->RestoreRoute(kv.first, kv.second);
      }
    } else {
      async_router_ =
          std::make_unique<localroute::AsyncLocalRouter>(std::move(fresh));
      async_router_->Prioritize(WorldViewportRect(),
                                std::vector<localroute::Id>(
                                    selected_blocks_.begin(),
                                    selected_blocks_.end()));
      async_router_->StartAll();
      for (const auto& kv : user_routes) {
        async_router_->RestoreRoute(kv.first, kv.second);
      }
      EnsureAsyncTimerRunning();
    }
    route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
    RecordRouteSample(route_time_ms_);
    RebuildRouteCache();
    update();
    emit StatusChanged();
    return;
  }
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->set_enable_channel_nudging(true);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->set_enable_channel_nudging(true);
  }
  RouteAll();
}

void CanvasWidget::SetHighlightFallback(bool enabled) {
  if (highlight_fallback_ == enabled) return;
  highlight_fallback_ = enabled;
  update();
}

void CanvasWidget::SetCompilationVisualPreviewEnabled(bool enabled) {
  compilation_visual_preview_enabled_ = enabled;
  update();
}

void CanvasWidget::SetSimulationVisualPreviewEnabled(bool enabled) {
  simulation_visual_preview_enabled_ = enabled;
  const auto& view = ActiveView();
  std::vector<localroute::Id> ids;
  ids.reserve(view.all_conns().size());
  for (const auto& entry : view.all_conns()) ids.push_back(entry.first);
  std::sort(ids.begin(), ids.end());
  for (std::size_t i = 0; i < ids.size(); ++i) {
    CanvasSignalState& state = canvas_model_.EnsureSignal(ids[i]);
    state.simulation_preview_state = enabled;
    state.simulation_value_visible = enabled && (i % 3 == 0);
    state.value_state =
        enabled ? PortValueState::kNoData : PortValueState::kNone;
    state.value_text = enabled ? "no data yet" : std::string{};
    if (enabled && state.type == SignalType::kVirtualBus) {
      state.bus_leaf_values = {{"vel", "1.25"}, {"pos", "0.42"}, {"ok", "true"}};
    } else if (!enabled) {
      state.bus_leaf_values.clear();
    }
  }
  update();
}

void CanvasWidget::SetWideLinesPreviewEnabled(bool enabled) {
  wide_lines_preview_enabled_ = enabled;
  update();
}
void CanvasWidget::SetSampleTimeTextPreviewEnabled(bool enabled) {
  sample_time_text_preview_enabled_ = enabled;
  update();
}
void CanvasWidget::SetLogAndTestpointOverlayEnabled(bool enabled) {
  log_testpoint_overlay_enabled_ = enabled;
  update();
}
void CanvasWidget::SetEditTimeDiagnosticsEnabled(bool enabled) {
  edit_time_diagnostics_enabled_ = enabled;
  update();
}
void CanvasWidget::SetPhysicalDomainsColorEnabled(bool enabled) {
  physical_domains_color_enabled_ = enabled;
  update();
}
void CanvasWidget::SetHudVisible(bool visible) {
  hud_visible_ = visible;
  update();
}
void CanvasWidget::SetScrollWheelControlsZoom(bool enabled) {
  interaction_config_.scroll_wheel_controls_zoom = enabled;
}
void CanvasWidget::SetMarqueeSelectionPolicy(MarqueeSelectionPolicy policy) {
  interaction_config_.block_selection = policy;
  interaction_config_.wire_selection = policy;
}
void CanvasWidget::SetCrossStyle(CrossStyle style) {
  interaction_config_.cross_style = style;
  update();
}
void CanvasWidget::SetPreserveAlignmentEnabled(bool enabled) {
  interaction_config_.preserve_alignment_enabled = enabled;
  if (config_service_) {
    config_service_->SetInteraction(interaction_config_);
  }
  update();
}

void CanvasWidget::BindConfigService(canvas::core::ConfigService* service) {
  if (config_service_ == service) return;
  if (config_service_) {
    disconnect(config_service_, nullptr, this, nullptr);
  }
  config_service_ = service;
  if (!config_service_) return;
  ApplyThemeConfig(config_service_->theme());
  ApplyInteractionConfig(config_service_->interaction());
  connect(config_service_, &canvas::core::ConfigService::ThemeConfigChanged,
          this, [this]() {
            if (config_service_) ApplyThemeConfig(config_service_->theme());
          });
  connect(config_service_,
          &canvas::core::ConfigService::InteractionConfigChanged, this,
          [this]() {
            if (config_service_) {
              ApplyInteractionConfig(config_service_->interaction());
            }
          });
}

void CanvasWidget::ApplyThemeConfig(const ThemeConfig& cfg) {
  theme_config_ = cfg;
  modern_theme_enabled_ = cfg.modern_theme_enabled;
  InvalidateOffscreenCaches();
  update();
  emit StatusChanged();
}

void CanvasWidget::ApplyInteractionConfig(const InteractionConfig& cfg) {
  interaction_config_ = cfg;
  interaction_config_.minimum_block_size_px =
      std::max(ThemeTokens::kMinimumBlockSizePx, cfg.minimum_block_size_px);
  edge_scroll_timer_.setInterval(interaction_config_.edge_scroll_interval_ms);
  space_hold_timer_.setInterval(interaction_config_.minimap_delay_ms);
  hover_name_timer_.setInterval(
      std::max(0, interaction_config_.block_name_hover_delay_ms));
  update();
  emit StatusChanged();
}

void CanvasWidget::SetModernThemeEnabled(bool enabled) {
  if (modern_theme_enabled_ == enabled &&
      theme_config_.modern_theme_enabled == enabled) {
    return;
  }
  modern_theme_enabled_ = enabled;
  theme_config_.modern_theme_enabled = enabled;
  InvalidateOffscreenCaches();
  update();
  emit StatusChanged();
}

void CanvasWidget::InvalidateOffscreenCaches() {
  ++content_preview_version_;
  content_preview_cache_.clear();
  update();
}

void CanvasWidget::SyncObservedWindowAndDpr() {
  QWindow* win = window() ? window()->windowHandle() : nullptr;
  if (win && win != observed_window_) {
    if (observed_window_) {
      disconnect(observed_window_, &QWindow::screenChanged, this, nullptr);
    }
    observed_window_ = win;
    connect(observed_window_, &QWindow::screenChanged, this,
            [this](QScreen*) { InvalidateOffscreenCaches(); });
  }
  const double dpr = std::max(1.0, devicePixelRatioF());
  if (std::abs(dpr - last_dpr_) > 1e-3) {
    last_dpr_ = dpr;
    InvalidateOffscreenCaches();
  }
}

std::vector<localroute::Id> CanvasWidget::AutoRouteSelection() {
  std::vector<localroute::Id> targets;
  const auto& view = ActiveView();
  for (localroute::Id cid : highlighted_conns_) {
    if (view.all_conns().count(cid)) targets.push_back(cid);
  }
  for (localroute::Id bid : selected_blocks_) {
    for (localroute::Id cid : view.adjacent_conns(bid)) targets.push_back(cid);
  }
  if (targets.empty()) return {};
  std::sort(targets.begin(), targets.end());
  targets.erase(std::unique(targets.begin(), targets.end()), targets.end());

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kModifyRoutes;
  const auto& prev_routes = view.all_routes();
  for (localroute::Id cid : targets) {
    if (const auto it = prev_routes.find(cid); it != prev_routes.end()) {
      cmd.before_routes.emplace_back(cid, it->second);
    }
  }
  QElapsedTimer timer;
  timer.start();
  std::vector<localroute::Id> changed;
  if (mode_ == RouteMode::kSync && sync_router_) {
    changed = sync_router_->AutoRouteConnectors(targets);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    changed = async_router_->AutoRouteConnectors(targets);
    EnsureAsyncTimerRunning();
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  const auto& new_routes = ActiveView().all_routes();
  for (localroute::Id cid : changed) {
    if (const auto it = new_routes.find(cid); it != new_routes.end()) {
      cmd.after_routes.emplace_back(cid, it->second);
    }
  }
  if (!cmd.before_routes.empty() && !cmd.after_routes.empty()) {
    PushEditPayload(std::move(cmd), QStringLiteral("Auto-route Lines"));
  }
  UpdateRouteCacheForIds(changed);
  update();
  emit StatusChanged();
  return changed;
}

void CanvasWidget::ArrangeSystemAutomatically() {
  RouteAll();
}

bool CanvasWidget::ExportViewportSvg(const QString& path) const {
  if (path.isEmpty()) return false;
  try {
    std::vector<localroute::Id> hi(highlighted_conns_.begin(),
                                   highlighted_conns_.end());
    ActiveView().ExportRegionToSvg(path.toStdString(), WorldViewportRect(), hi);
    return true;
  } catch (const std::exception& error) {
    qWarning() << "SVG export failed:" << path << error.what();
    return false;
  } catch (...) {
    qWarning() << "SVG export failed:" << path;
    return false;
  }
}

bool CanvasWidget::Undo() {
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  if (!undo_stack_ || !undo_stack_->canUndo()) return false;
  undo_stack_->undo();
  return true;
}

bool CanvasWidget::Redo() {
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  if (!undo_stack_ || !undo_stack_->canRedo()) return false;
  undo_stack_->redo();
  return true;
}

void CanvasWidget::ApplyEditPayload(const EditPayload& cmd, bool is_redo) {
  QElapsedTimer timer;
  timer.start();
  const auto& view = ActiveView();

  switch (cmd.kind) {
    case EditPayload::Kind::kMoveBlocks: {
      const auto& rects = is_redo ? cmd.after_rects : cmd.before_rects;
      std::vector<std::pair<localroute::Id, localroute::Rect>> live;
      for (const auto& kv : rects) {
        if (view.all_blocks().count(kv.first)) live.push_back(kv);
      }
      ApplyBlockMovesDelta(live);
      if (!is_redo) {
        for (const localroute::Conn& conn : cmd.added_conns) {
          if (ActiveView().all_conns().count(conn.id)) {
            highlighted_conns_.erase(conn.id);
            RemoveConnectorIncremental(conn.id);
          }
        }
        if (cmd.pin_block_id != 0 &&
            ActiveView().all_blocks().count(cmd.pin_block_id)) {
          const localroute::Rect cur_r =
              ActiveView().block(cmd.pin_block_id).rect;
          if (mode_ == RouteMode::kSync && sync_router_) {
            (void)sync_router_->UpdateBlockPins(cmd.pin_block_id, cur_r,
                                                cmd.old_pins);
          } else if (mode_ == RouteMode::kAsync && async_router_) {
            (void)async_router_->UpdateBlockPins(cmd.pin_block_id, cur_r,
                                                 cmd.old_pins);
          }
          if (cmd.has_block_visual) {
            canvas_model_.EnsureBlock(cmd.pin_block_id,
                                      cmd.old_block_visual.name) =
                cmd.old_block_visual;
            content_preview_cache_.erase(cmd.pin_block_id);
          }
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.RemoveDanglingSignal(d.id);
        }
        for (const auto& v : cmd.signal_visuals) {
          canvas_model_.EnsureSignal(v.first) = v.second;
        }
        for (const localroute::Conn& conn : cmd.conns) {
          if (!ActiveView().all_conns().count(conn.id)) {
            const auto saved = std::find_if(
                cmd.before_routes.begin(), cmd.before_routes.end(),
                [&](const auto& r) { return r.first == conn.id; });
            AddConnectorIncremental(
                conn, saved == cmd.before_routes.end() ? nullptr : &saved->second);
          }
        }
        RestoreRoutesBatch(cmd.before_routes);
      } else {
        for (const localroute::Conn& conn : cmd.conns) {
          if (ActiveView().all_conns().count(conn.id)) {
            highlighted_conns_.erase(conn.id);
            RemoveConnectorIncremental(conn.id);
          }
        }
        if (cmd.pin_block_id != 0 &&
            ActiveView().all_blocks().count(cmd.pin_block_id)) {
          const localroute::Rect cur_r =
              ActiveView().block(cmd.pin_block_id).rect;
          if (mode_ == RouteMode::kSync && sync_router_) {
            (void)sync_router_->UpdateBlockPins(cmd.pin_block_id, cur_r,
                                                cmd.new_pins);
          } else if (mode_ == RouteMode::kAsync && async_router_) {
            (void)async_router_->UpdateBlockPins(cmd.pin_block_id, cur_r,
                                                 cmd.new_pins);
          }
          if (cmd.has_block_visual) {
            canvas_model_.EnsureBlock(cmd.pin_block_id,
                                      cmd.new_block_visual.name) =
                cmd.new_block_visual;
            content_preview_cache_.erase(cmd.pin_block_id);
          }
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
        for (const auto& v : cmd.added_signal_visuals) {
          canvas_model_.EnsureSignal(v.first) = v.second;
        }
        for (const localroute::Conn& conn : cmd.added_conns) {
          if (!ActiveView().all_conns().count(conn.id)) {
            const auto saved = std::find_if(
                cmd.after_routes.begin(), cmd.after_routes.end(),
                [&](const auto& r) { return r.first == conn.id; });
            AddConnectorIncremental(
                conn, (saved == cmd.after_routes.end() ||
                       saved->second.status == localroute::Status::kPending)
                          ? nullptr
                          : &saved->second);
          }
        }
        RestoreRoutesBatch(cmd.after_routes);
      }
      if (mode_ == RouteMode::kAsync && async_router_) async_router_->Settle();
  SyncAttachedDanglingSignals();
      break;
    }
    case EditPayload::Kind::kAddItems: {
      if (!is_redo) {
        for (const auto& c : cmd.conns) {
          highlighted_conns_.erase(c.id);
          RemoveConnectorIncremental(c.id);
        }
        for (const auto& b : cmd.blocks) {
          selected_blocks_.erase(b.id);
          RemoveBlockIncremental(b.id);
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.RemoveDanglingSignal(d.id);
        }
      } else {
        for (const auto& v : cmd.block_visuals) {
          canvas_model_.EnsureBlock(v.first, v.second.name) = v.second;
        }
        for (const auto& v : cmd.signal_visuals) {
          canvas_model_.EnsureSignal(v.first) = v.second;
        }
        for (const auto& b : cmd.blocks) AddBlockIncremental(b);
        std::unordered_map<localroute::Id, const localroute::Route*> saved;
        for (const auto& kv : cmd.after_routes) saved.emplace(kv.first, &kv.second);
        for (const auto& c : cmd.conns) {
          const auto sit = saved.find(c.id);
          AddConnectorIncremental(c, sit != saved.end() ? sit->second : nullptr);
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
      }
      break;
    }
    case EditPayload::Kind::kDeleteItems: {
      if (!is_redo) {
        for (const auto& v : cmd.block_visuals) {
          canvas_model_.EnsureBlock(v.first, v.second.name) = v.second;
        }
        for (const auto& v : cmd.signal_visuals) {
          canvas_model_.EnsureSignal(v.first) = v.second;
        }
        for (const auto& b : cmd.blocks) AddBlockIncremental(b);
        std::unordered_map<localroute::Id, const localroute::Route*> saved;
        for (const auto& kv : cmd.before_routes) saved.emplace(kv.first, &kv.second);
        for (const auto& c : cmd.conns) {
          const auto sit = saved.find(c.id);
          AddConnectorIncremental(c, sit != saved.end() ? sit->second : nullptr);
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.RemoveDanglingSignal(d.id);
        }
        for (const CanvasDanglingSignal& d : cmd.removed_dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
        canvas_model_.ClearHealingPrompts();
      } else {
        for (const auto& c : cmd.conns) {
          highlighted_conns_.erase(c.id);
          RemoveConnectorIncremental(c.id);
        }
        for (const auto& b : cmd.blocks) {
          selected_blocks_.erase(b.id);
          RemoveBlockIncremental(b.id);
        }
        for (const CanvasDanglingSignal& d : cmd.removed_dangling_signals) {
          selected_dangling_ids_.erase(d.id);
          canvas_model_.RemoveDanglingSignal(d.id);
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
        if (cmd.blocks.size() == 1 && !cmd.dangling_signals.empty()) {
          const localroute::Block& deleted_blk = cmd.blocks.front();
          const localroute::Point gap_center{
              (deleted_blk.rect.l + deleted_blk.rect.r) * 0.5,
              (deleted_blk.rect.t + deleted_blk.rect.b) * 0.5};
          std::vector<localroute::Conn> incoming;
          std::vector<localroute::Conn> outgoing;
          for (const localroute::Conn& c : cmd.conns) {
            if (c.dst == deleted_blk.id && c.src != deleted_blk.id) {
              incoming.push_back(c);
            }
            if (c.src == deleted_blk.id && c.dst != deleted_blk.id) {
              outgoing.push_back(c);
            }
          }
          std::unordered_set<localroute::Id> used_stubs;
          const std::size_t pair_count =
              std::min(incoming.size(), outgoing.size());
          auto& stubs = canvas_model_.dangling_signals();
          for (std::size_t i = 0; i < pair_count; ++i) {
            const CanvasDanglingSignal* stub_in = nullptr;
            const CanvasDanglingSignal* stub_out = nullptr;
            for (const CanvasDanglingSignal& d : stubs) {
              if (used_stubs.count(d.id)) continue;
              if (d.is_output_free_end &&
                  d.attached_block_id == incoming[i].src &&
                  d.attached_pin_id == incoming[i].sp && !stub_in) {
                stub_in = &d;
              } else if (!d.is_output_free_end &&
                         d.attached_block_id == outgoing[i].dst &&
                         d.attached_pin_id == outgoing[i].dp && !stub_out &&
                         (!stub_in || d.id != stub_in->id)) {
                stub_out = &d;
              }
            }
            if (!stub_in || !stub_out) continue;
            used_stubs.insert(stub_in->id);
            used_stubs.insert(stub_out->id);
            HealingPair hp;
            hp.id = next_healing_id_++;
            hp.stub_in_id = stub_in->id;
            hp.stub_out_id = stub_out->id;
            hp.src_block = incoming[i].src;
            hp.src_pin = incoming[i].sp;
            hp.dst_block = outgoing[i].dst;
            hp.dst_pin = outgoing[i].dp;
            hp.gap_center = gap_center;
            hp.visual = stub_in->visual;
            canvas_model_.healing_pairs().push_back(std::move(hp));
          }
        }
      }
      if (!cmd.before_annotations.empty() || !cmd.after_annotations.empty()) {
        canvas_model_.annotations() =
            is_redo ? cmd.after_annotations : cmd.before_annotations;
      }
      RefreshViewmarksValidity();
      break;
    }
    case EditPayload::Kind::kUpdatePins: {
      if (view.all_blocks().count(cmd.pin_block_id)) {
        const auto& rect_target = is_redo ? cmd.new_rect : cmd.old_rect;
        const auto& pins_target = is_redo ? cmd.new_pins : cmd.old_pins;
        std::vector<localroute::Id> surviving;
        if (mode_ == RouteMode::kSync && sync_router_) {
          surviving = sync_router_->UpdateBlockPins(cmd.pin_block_id,
                                                    rect_target, pins_target);
          if (is_redo) {
            const auto ch = sync_router_->RerouteAffected({cmd.pin_block_id});
            UpdateRouteCacheForIds(ch);
          }
        } else if (mode_ == RouteMode::kAsync && async_router_) {
          surviving = async_router_->UpdateBlockPins(cmd.pin_block_id,
                                                     rect_target, pins_target);
          UpdateRouteCacheForIds(surviving);
        }
        if (!is_redo) {
          std::unordered_map<localroute::Id, const localroute::Route*> saved;
          for (const auto& kv : cmd.before_routes) saved.emplace(kv.first, &kv.second);
          for (const auto& v : cmd.signal_visuals) {
            canvas_model_.EnsureSignal(v.first) = v.second;
          }
          for (const auto& c : cmd.conns) {
            const auto sit = saved.find(c.id);
            AddConnectorIncremental(c, sit != saved.end() ? sit->second : nullptr);
          }
          for (localroute::Id cid : surviving) {
            if (const auto sit = saved.find(cid);
                sit != saved.end() &&
                sit->second->status != localroute::Status::kPending &&
                !sit->second->points.empty()) {
              if (mode_ == RouteMode::kSync && sync_router_) {
                sync_router_->RestoreRoute(cid, *sit->second);
              } else if (mode_ == RouteMode::kAsync && async_router_) {
                async_router_->RestoreRoute(cid, *sit->second);
              }
            }
          }
          if (mode_ == RouteMode::kSync && sync_router_ && !surviving.empty()) {
            std::vector<localroute::Id> missing_or_pending;
            const auto& routes = sync_router_->all_routes();
            for (localroute::Id cid : surviving) {
              const auto rit = routes.find(cid);
              if (rit == routes.end() ||
                  rit->second.status == localroute::Status::kPending ||
                  rit->second.points.size() < 2) {
                missing_or_pending.push_back(cid);
              }
            }
            if (!missing_or_pending.empty()) {
              const auto ch =
                  sync_router_->AutoRouteConnectors(missing_or_pending);
              UpdateRouteCacheForIds(ch);
            }
          }
          UpdateRouteCacheForIds(surviving);
        } else {
          for (const auto& c : cmd.conns) {
            highlighted_conns_.erase(c.id);
            RemoveRouteCacheEntry(c.id);
            canvas_model_.RemoveSignal(c.id);
          }
          RestoreRoutesBatch(cmd.after_routes);
        }
        if (cmd.has_block_visual) {
          const auto& bv = is_redo ? cmd.new_block_visual : cmd.old_block_visual;
          canvas_model_.EnsureBlock(cmd.pin_block_id, bv.name) = bv;
          content_preview_cache_.erase(cmd.pin_block_id);
        }
      }
      break;
    }
    case EditPayload::Kind::kModifyRoutes: {
      const auto& visuals =
          is_redo ? cmd.added_signal_visuals : cmd.signal_visuals;
      for (const auto& v : visuals) {
        canvas_model_.EnsureSignal(v.first) = v.second;
      }
      RestoreRoutesBatch(is_redo ? cmd.after_routes : cmd.before_routes);
      break;
    }
    case EditPayload::Kind::kEditText:
      ApplyTextEdit(cmd, is_redo);
      break;
    case EditPayload::Kind::kFormatBlocks: {
      const auto& list = is_redo ? cmd.after_block_visuals : cmd.block_visuals;
      for (const auto& kv : list) {
        canvas_model_.EnsureBlock(kv.first, kv.second.name) = kv.second;
      }
      break;
    }
    case EditPayload::Kind::kHealSignal: {
      if (!is_redo) {
        for (const auto& c : cmd.conns) RemoveConnectorIncremental(c.id);
        for (const auto& d : cmd.removed_dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
      } else {
        for (const auto& d : cmd.removed_dangling_signals) {
          canvas_model_.RemoveDanglingSignal(d.id);
        }
        for (const auto& v : cmd.signal_visuals) {
          canvas_model_.EnsureSignal(v.first) = v.second;
        }
        std::unordered_map<localroute::Id, const localroute::Route*> saved;
        for (const auto& kv : cmd.after_routes) saved.emplace(kv.first, &kv.second);
        for (const auto& c : cmd.conns) {
          const auto sit = saved.find(c.id);
          AddConnectorIncremental(c, sit != saved.end() ? sit->second : nullptr);
        }
      }
      break;
    }
    case EditPayload::Kind::kModifyAnnotations:
      canvas_model_.annotations() =
          is_redo ? cmd.after_annotations : cmd.before_annotations;
      break;
    case EditPayload::Kind::kCreateSubsystem:
      if (cmd.subsystem_page_id != 0) {
        if (!is_redo) {
          saved_pages_.erase(cmd.subsystem_page_id);
        } else if (cmd.subsystem_snapshot && cmd.subsystem_snapshot->router) {
          auto snap = std::make_unique<PageSnapshot>();
          snap->router = std::make_unique<localroute::LocalOrthogonalRouter>(
              cmd.subsystem_snapshot->router->Clone());
          snap->model = cmd.subsystem_snapshot->model;
          snap->mode = cmd.subsystem_snapshot->mode;
          snap->zoom = cmd.subsystem_snapshot->zoom;
          snap->pan_offset = cmd.subsystem_snapshot->pan_offset;
          snap->name = cmd.subsystem_snapshot->name;
          snap->parent_subsystem_id = cmd.subsystem_snapshot->parent_subsystem_id;
          snap->next_block_id = cmd.subsystem_snapshot->next_block_id;
          snap->next_conn_id = cmd.subsystem_snapshot->next_conn_id;
          snap->next_annotation_id = cmd.subsystem_snapshot->next_annotation_id;
          saved_pages_[cmd.subsystem_page_id] = std::move(snap);
        }
      }
      break;
  }

  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::RouteAll() {
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  if (undo_stack_) undo_stack_->clear();
  QElapsedTimer timer;
  timer.start();
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->RouteAllParallel();
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Prioritize(WorldViewportRect(),
                              std::vector<localroute::Id>(
                                  selected_blocks_.begin(),
                                  selected_blocks_.end()));
    async_router_->StartAll();
    EnsureAsyncTimerRunning();
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  RebuildRouteCache();
  update();
  emit StatusChanged();
}

localroute::Id CanvasWidget::AddBlockFromTemplate(const BlockTemplate& tmpl,
                                                  QPointF world_center) {
  const localroute::Id new_id = next_block_id_++;
  double min_h = std::max(
      tmpl.height, std::max(tmpl.left_pins, tmpl.right_pins) * 20.0 + 16.0);
  double min_w =
      tmpl.shape == BlockShape::kNarrowBar
          ? theme_config_.mux_bar_world_width_px
          : std::max(tmpl.width,
                     std::max(tmpl.top_pins, tmpl.bottom_pins) * 24.0 + 20.0);
  ClampBlockDimensions(&min_w, &min_h,
                       interaction_config_.minimum_block_size_px);
  const localroute::Rect rect{
      world_center.x() - min_w * 0.5, world_center.y() - min_h * 0.5,
      world_center.x() + min_w * 0.5, world_center.y() + min_h * 0.5};
  localroute::Block blk{new_id, rect,
                        BuildPinsForCounts(tmpl.left_pins, tmpl.right_pins,
                                           tmpl.top_pins, tmpl.bottom_pins)};
  const QString default_name =
      tmpl.block_name.isEmpty() ? tmpl.name : tmpl.block_name;
  const std::string default_name_utf8 = default_name.toUtf8().toStdString();
  const auto& registry = canvas::core::BlockRegistry::Default();
  const canvas::core::BlockDescriptor* desc =
      !tmpl.type_id.isEmpty()
          ? registry.FindByTypeId(tmpl.type_id.toUtf8().toStdString())
          : registry.FindBestMatch(tmpl.shape, default_name_utf8);
  const std::string unique_name = canvas_model_.UniqueCopyName(default_name_utf8);
  CanvasBlockState& visual = canvas_model_.EnsureBlock(new_id, unique_name);
  visual.shape = tmpl.shape;
  visual.main_parameter = tmpl.main_parameter.toUtf8().toStdString();
  visual.domain = tmpl.domain;
  visual.kind = tmpl.kind;
  visual.type_id = tmpl.type_id.toUtf8().toStdString();
  if (desc) {
    if (visual.type_id.empty()) {
      visual.type_id = desc->type_id;
    }
    if (visual.kind == BlockKind::kGeneric) {
      visual.kind = desc->kind;
    }
    visual.key_parameter_name = desc->key_parameter_name;
    visual.overflow_placeholder = desc->overflow_placeholder;
    visual.supports_inline_value = desc->supports_inline_value;
  } else {
    visual.supports_inline_value = IsInlineValueBlockKind(visual.kind);
  }
  visual.generated_name = true;
  if (tmpl.shape == BlockShape::kGoto || tmpl.shape == BlockShape::kFrom) {
    visual.tag = visual.main_parameter.empty() ? "A" : visual.main_parameter;
  } else if (tmpl.shape == BlockShape::kInBusElement ||
             tmpl.shape == BlockShape::kOutBusElement) {
    visual.tag = "Bus";
    const localroute::Id real_pin_id =
        blk.pins.empty() ? 0 : blk.pins.front().id;
    visual.port_labels = {{real_pin_id, "Bus", "sig", true}};
  } else if (tmpl.shape == BlockShape::kSubsystem ||
             tmpl.shape == BlockShape::kModelReference) {
    visual.content_preview = {
        {0.18, 0.28, 0.24, 0.36, BlockShape::kStandardRect},
        {0.58, 0.28, 0.24, 0.36, BlockShape::kStandardRect}};
    visual.content_preview_wires = {{{0.05, 0.46}, {0.18, 0.46}},
                                    {{0.42, 0.46}, {0.58, 0.46}},
                                    {{0.82, 0.46}, {0.95, 0.46}}};
  }

  selected_blocks_.clear();
  selected_blocks_.insert(new_id);
  reference_block_id_ = new_id;
  highlighted_conns_.clear();

  QElapsedTimer timer;
  timer.start();
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kAddItems;
  cmd.blocks.push_back(blk);
  cmd.block_visuals.emplace_back(new_id, visual);
  AddBlockIncremental(std::move(blk));
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  PushEditPayload(std::move(cmd), QStringLiteral("Add Block"));
  RefreshAfterIncrementalEdit();
  return new_id;
}

localroute::Id CanvasWidget::SpawnBlockAtCenter(const BlockTemplate& tmpl) {
  return AddBlockFromTemplate(
      tmpl, ScreenToWorld(QPointF(width() * 0.5, height() * 0.5)));
}

void CanvasWidget::CopySelection() {
  const auto& view = ActiveView();
  if (selected_blocks_.empty()) return;
  EditPayload payload;
  std::vector<localroute::Id> ids(selected_blocks_.begin(),
                                  selected_blocks_.end());
  std::sort(ids.begin(), ids.end());
  std::unordered_set<localroute::Id> selected(ids.begin(), ids.end());
  localroute::Rect bounds{std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::lowest(),
                          std::numeric_limits<double>::lowest()};
  for (localroute::Id id : ids) {
    const auto block = view.all_blocks().find(id);
    if (block == view.all_blocks().end()) continue;
    payload.blocks.push_back(block->second);
    bounds.l = std::min(bounds.l, block->second.rect.l);
    bounds.t = std::min(bounds.t, block->second.rect.t);
    bounds.r = std::max(bounds.r, block->second.rect.r);
    bounds.b = std::max(bounds.b, block->second.rect.b);
    if (const CanvasBlockState* visual = canvas_model_.FindBlock(id)) {
      payload.block_visuals.emplace_back(id, *visual);
    }
  }
  for (const auto& entry : view.all_conns()) {
    const localroute::Conn& conn = entry.second;
    if (!selected.count(conn.src) || !selected.count(conn.dst)) continue;
    payload.conns.push_back(conn);
    if (const CanvasSignalState* visual = canvas_model_.FindSignal(conn.id)) {
      payload.signal_visuals.emplace_back(conn.id, *visual);
    }
    if (const auto route = view.all_routes().find(conn.id);
        route != view.all_routes().end()) {
      payload.before_routes.emplace_back(conn.id, route->second);
    }
  }
  std::sort(payload.conns.begin(), payload.conns.end(),
            [](const localroute::Conn& a, const localroute::Conn& b) {
              return a.id < b.id;
            });
  clipboard_command_ = std::move(payload);
  clipboard_anchor_world_ =
      QPointF((bounds.l + bounds.r) * 0.5, (bounds.t + bounds.b) * 0.5);
  clipboard_paste_count_ = 0;
  last_paste_cursor_pos_ = QPointF(-1e9, -1e9);
  has_clipboard_payload_ = !clipboard_command_.blocks.empty();
  if (has_clipboard_payload_) {
    QApplication::clipboard()->setText(
        QStringLiteral("LocalRoute:%1 blocks")
            .arg(clipboard_command_.blocks.size()));
  }
}

void CanvasWidget::CutSelection() {
  if (selected_blocks_.empty()) return;
  CopySelection();
  DeleteSelection();
}

void CanvasWidget::PasteSelection() {
  if (!has_clipboard_payload_ || clipboard_command_.blocks.empty()) return;
  const QPointF paste_screen =
      last_mouse_pos_.isNull() ? QPointF(width() * 0.5, height() * 0.5)
                               : last_mouse_pos_;
  if (std::hypot(paste_screen.x() - last_paste_cursor_pos_.x(),
                 paste_screen.y() - last_paste_cursor_pos_.y()) > 4.0) {
    clipboard_paste_count_ = 0;
    last_paste_cursor_pos_ = paste_screen;
  }
  const QPointF cursor_world = ScreenToWorld(paste_screen);
  const QPointF offset =
      cursor_world - clipboard_anchor_world_ +
      QPointF(static_cast<double>(clipboard_paste_count_) *
                  interaction_config_.repeated_paste_offset_x_world_px,
              static_cast<double>(clipboard_paste_count_) *
                  interaction_config_.repeated_paste_offset_y_world_px);
  ++clipboard_paste_count_;

  EditPayload command;
  command.kind = EditPayload::Kind::kAddItems;
  std::unordered_map<localroute::Id, localroute::Id> block_ids;
  std::unordered_map<localroute::Id, CanvasBlockState> visual_by_id;
  for (const auto& entry : clipboard_command_.block_visuals) {
    visual_by_id.emplace(entry.first, entry.second);
  }
  selected_blocks_.clear();
  for (const localroute::Block& source : clipboard_command_.blocks) {
    localroute::Block copy = source;
    copy.id = next_block_id_++;
    copy.rect = {source.rect.l + offset.x(), source.rect.t + offset.y(),
                 source.rect.r + offset.x(), source.rect.b + offset.y()};
    block_ids.emplace(source.id, copy.id);
    CanvasBlockState visual;
    const auto original = visual_by_id.find(source.id);
    if (original != visual_by_id.end()) visual = original->second;
    visual.name = canvas_model_.UniqueCopyName(visual.name);
    visual.z_order = canvas_model_.NextZOrder();
    canvas_model_.EnsureBlock(copy.id, visual.name) = visual;
    command.blocks.push_back(copy);
    command.block_visuals.emplace_back(copy.id, visual);
    AddBlockIncremental(copy);
    selected_blocks_.insert(copy.id);
  }

  std::unordered_map<localroute::Id, CanvasSignalState> signal_by_id;
  for (const auto& entry : clipboard_command_.signal_visuals) {
    signal_by_id.emplace(entry.first, entry.second);
  }
  std::unordered_map<localroute::Id, localroute::Route> route_by_id;
  for (const auto& entry : clipboard_command_.before_routes) {
    route_by_id.emplace(entry.first, entry.second);
  }
  for (const localroute::Conn& source : clipboard_command_.conns) {
    const auto src = block_ids.find(source.src);
    const auto dst = block_ids.find(source.dst);
    if (src == block_ids.end() || dst == block_ids.end()) continue;
    localroute::Conn copy = source;
    copy.id = next_conn_id_++;
    copy.src = src->second;
    copy.dst = dst->second;
    CanvasSignalState signal;
    if (const auto visual = signal_by_id.find(source.id);
        visual != signal_by_id.end()) {
      signal = visual->second;
    }
    signal.z_order = canvas_model_.NextZOrder();
    canvas_model_.EnsureSignal(copy.id) = signal;
    command.conns.push_back(copy);
    command.signal_visuals.emplace_back(copy.id, signal);

    localroute::Route copied_route;
    const auto saved = route_by_id.find(source.id);
    if (saved != route_by_id.end()) {
      copied_route = saved->second;
      for (localroute::Point& point : copied_route.points) {
        point.x += offset.x();
        point.y += offset.y();
      }
    }
    AddConnectorIncremental(
        copy, saved == route_by_id.end() ? nullptr : &copied_route);
    if (const auto route = ActiveView().all_routes().find(copy.id);
        route != ActiveView().all_routes().end()) {
      command.after_routes.emplace_back(copy.id, route->second);
    }
  }
  highlighted_conns_.clear();
  reference_block_id_ =
      selected_blocks_.empty()
          ? 0
          : *std::max_element(selected_blocks_.begin(), selected_blocks_.end());
  PushEditPayload(std::move(command), QStringLiteral("Paste"));
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::SelectAll() {
  selected_blocks_.clear();
  highlighted_conns_.clear();
  selected_dangling_ids_.clear();
  for (const auto& kv : ActiveView().all_blocks()) {
    selected_blocks_.insert(kv.first);
  }
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    selected_dangling_ids_.insert(d.id);
  }
  reference_block_id_ =
      selected_blocks_.empty() ? 0 : *selected_blocks_.begin();
  SyncActionBarOverlay();
  update();
  emit SelectionChanged();
}

void CanvasWidget::ClearSelection() {
  selected_blocks_.clear();
  highlighted_conns_.clear();
  selected_dangling_ids_.clear();
  selected_area_id_ = 0;
  reference_block_id_ = 0;
  SyncActionBarOverlay();
  update();
  emit SelectionChanged();
}

void CanvasWidget::AlignSelection(int alignment) {
  if (selected_blocks_.size() < 2) return;
  const auto& blocks = ActiveView().all_blocks();
  localroute::Id reference =
      selected_blocks_.count(reference_block_id_)
          ? reference_block_id_
          : *std::min_element(selected_blocks_.begin(), selected_blocks_.end());
  const auto ref = blocks.find(reference);
  if (ref == blocks.end()) return;
  const localroute::Rect target = ref->second.rect;
  EditPayload command;
  command.kind = EditPayload::Kind::kMoveBlocks;
  std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
  for (localroute::Id id : selected_blocks_) {
    const auto it = blocks.find(id);
    if (it == blocks.end()) continue;
    const localroute::Rect before = it->second.rect;
    localroute::Rect after = before;
    const double width = before.r - before.l;
    const double height = before.b - before.t;
    if (alignment == 0) {
      after.l = target.l;
      after.r = after.l + width;
    } else if (alignment == 1) {
      after.l = (target.l + target.r - width) * 0.5;
      after.r = after.l + width;
    } else if (alignment == 2) {
      after.r = target.r;
      after.l = after.r - width;
    } else if (alignment == 3) {
      after.t = target.t;
      after.b = after.t + height;
    } else if (alignment == 4) {
      after.t = (target.t + target.b - height) * 0.5;
      after.b = after.t + height;
    } else {
      after.b = target.b;
      after.t = after.b - height;
    }
    if (std::abs(after.l - before.l) <= 1e-6 &&
        std::abs(after.t - before.t) <= 1e-6) {
      continue;
    }
    command.before_rects.emplace_back(id, before);
    command.after_rects.emplace_back(id, after);
    moves.emplace_back(id, after);
  }
  if (moves.empty()) return;
  for (const auto& mv : moves) content_preview_cache_.erase(mv.first);
  ApplyBlockMovesDelta(moves);
  PushEditPayload(std::move(command), QStringLiteral("Align Blocks"));
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::MatchSizeSelection(bool match_width, bool match_height) {
  if (selected_blocks_.size() < 2 || (!match_width && !match_height)) return;
  const auto& blocks = ActiveView().all_blocks();
  const localroute::Id reference =
      selected_blocks_.count(reference_block_id_)
          ? reference_block_id_
          : *std::min_element(selected_blocks_.begin(), selected_blocks_.end());
  const auto ref = blocks.find(reference);
  if (ref == blocks.end()) return;
  const localroute::Rect ref_rect = ref->second.rect;
  const double ref_width = ref_rect.r - ref_rect.l;
  const double ref_height = ref_rect.b - ref_rect.t;
  EditPayload command;
  command.kind = EditPayload::Kind::kMoveBlocks;
  std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
  for (localroute::Id id : selected_blocks_) {
    if (id == reference) continue;
    const auto it = blocks.find(id);
    if (it == blocks.end()) continue;
    const localroute::Rect before = it->second.rect;
    const double cx = (before.l + before.r) * 0.5;
    const double cy = (before.t + before.b) * 0.5;
    double width = match_width ? ref_width : before.r - before.l;
    double height = match_height ? ref_height : before.b - before.t;
    ClampBlockDimensions(&width, &height,
                         interaction_config_.minimum_block_size_px);
    const localroute::Rect after{cx - width * 0.5, cy - height * 0.5,
                                 cx + width * 0.5, cy + height * 0.5};
    if (std::abs(after.l - before.l) <= 1e-6 &&
        std::abs(after.t - before.t) <= 1e-6 &&
        std::abs(after.r - before.r) <= 1e-6 &&
        std::abs(after.b - before.b) <= 1e-6) {
      continue;
    }
    command.before_rects.emplace_back(id, before);
    command.after_rects.emplace_back(id, after);
    moves.emplace_back(id, after);
  }
  if (moves.empty()) return;
  for (const auto& mv : moves) content_preview_cache_.erase(mv.first);
  ApplyBlockMovesDelta(moves);
  PushEditPayload(std::move(command), QStringLiteral("Match Size"));
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::DistributeSelection(bool horizontal) {
  if (selected_blocks_.size() < 3) return;
  const auto& blocks = ActiveView().all_blocks();
  std::vector<localroute::Id> ids;
  for (localroute::Id id : selected_blocks_) {
    if (blocks.count(id)) ids.push_back(id);
  }
  std::sort(ids.begin(), ids.end(), [&](localroute::Id a, localroute::Id b) {
    const localroute::Rect& ra = blocks.at(a).rect;
    const localroute::Rect& rb = blocks.at(b).rect;
    const double ca = horizontal ? (ra.l + ra.r) * 0.5 : (ra.t + ra.b) * 0.5;
    const double cb = horizontal ? (rb.l + rb.r) * 0.5 : (rb.t + rb.b) * 0.5;
    return ca == cb ? a < b : ca < cb;
  });
  if (ids.size() < 3) return;
  const localroute::Rect first = blocks.at(ids.front()).rect;
  const localroute::Rect last = blocks.at(ids.back()).rect;
  double total_size = 0.0;
  for (localroute::Id id : ids) {
    const localroute::Rect& rect = blocks.at(id).rect;
    total_size += horizontal ? rect.r - rect.l : rect.b - rect.t;
  }
  const double span = horizontal ? last.r - first.l : last.b - first.t;
  const double gap = (span - total_size) / static_cast<double>(ids.size() - 1);
  double cursor = horizontal ? first.l : first.t;
  EditPayload command;
  command.kind = EditPayload::Kind::kMoveBlocks;
  std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
  for (localroute::Id id : ids) {
    const localroute::Rect before = blocks.at(id).rect;
    localroute::Rect after = before;
    const double size = horizontal ? before.r - before.l : before.b - before.t;
    if (horizontal) {
      after.l = cursor;
      after.r = cursor + size;
    } else {
      after.t = cursor;
      after.b = cursor + size;
    }
    if (std::abs(after.l - before.l) > 1e-6 ||
        std::abs(after.t - before.t) > 1e-6) {
      command.before_rects.emplace_back(id, before);
      command.after_rects.emplace_back(id, after);
      moves.emplace_back(id, after);
    }
    cursor += size + gap;
  }
  if (moves.empty()) return;
  for (const auto& mv : moves) content_preview_cache_.erase(mv.first);
  ApplyBlockMovesDelta(moves);
  PushEditPayload(std::move(command), QStringLiteral("Distribute"));
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::ToggleCommentOutSelection() {
  if (selected_blocks_.empty()) return;
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kFormatBlocks;
  for (localroute::Id id : selected_blocks_) {
    CanvasBlockState* b = canvas_model_.FindBlock(id);
    if (!b) continue;
    cmd.block_visuals.emplace_back(id, *b);
    b->commented_out = !b->commented_out;
    if (b->commented_out) b->commented_through = false;
    cmd.after_block_visuals.emplace_back(id, *b);
  }
  if (!cmd.block_visuals.empty()) {
    PushEditPayload(std::move(cmd), QStringLiteral("Comment Out"));
    update();
  }
}

void CanvasWidget::ToggleCommentThroughSelection() {
  if (selected_blocks_.empty()) return;
  const auto& blocks = ActiveView().all_blocks();
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kFormatBlocks;
  for (localroute::Id id : selected_blocks_) {
    const auto bit = blocks.find(id);
    CanvasBlockState* b = canvas_model_.FindBlock(id);
    if (bit == blocks.end() || !b) continue;
    int in_cnt = 0;
    int out_cnt = 0;
    for (const localroute::Pin& p : bit->second.pins) {
      if (IsInputPinSide(ClassifyPinSide(p))) ++in_cnt;
      else ++out_cnt;
    }
    // Spec §3.1: Comment Through requires equal input & output port counts;
    // mixed selections silently skip unsupported blocks (R2023a+).
    if (in_cnt == 0 || in_cnt != out_cnt) continue;
    cmd.block_visuals.emplace_back(id, *b);
    b->commented_through = !b->commented_through;
    if (b->commented_through) b->commented_out = false;
    cmd.after_block_visuals.emplace_back(id, *b);
  }
  if (!cmd.block_visuals.empty()) {
    PushEditPayload(std::move(cmd), QStringLiteral("Comment Through"));
    update();
  }
}

void CanvasWidget::CreateAreaFromSelection() {
  if (selected_blocks_.empty()) return;
  const auto& blocks = ActiveView().all_blocks();
  localroute::Rect bounds{std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::lowest(),
                          std::numeric_limits<double>::lowest()};
  bool found = false;
  for (localroute::Id id : selected_blocks_) {
    const auto it = blocks.find(id);
    if (it == blocks.end()) continue;
    found = true;
    bounds.l = std::min(bounds.l, it->second.rect.l);
    bounds.t = std::min(bounds.t, it->second.rect.t);
    bounds.r = std::max(bounds.r, it->second.rect.r);
    bounds.b = std::max(bounds.b, it->second.rect.b);
  }
  if (!found) return;
  CanvasAnnotation area;
  area.id = next_annotation_id_++;
  area.kind = CanvasAnnotationKind::kArea;
  area.rect = {bounds.l - 22.0, bounds.t - 32.0, bounds.r + 22.0,
               bounds.b + 20.0};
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

void CanvasWidget::CreateSubsystemFromSelection() {
  if (selected_blocks_.empty()) return;
  const auto& view = ActiveView();
  const auto& blocks = view.all_blocks();
  localroute::Rect bounds{std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::lowest(),
                          std::numeric_limits<double>::lowest()};
  std::vector<localroute::Block> inner_blocks;
  std::vector<std::pair<localroute::Id, CanvasBlockState>> inner_visuals;
  for (localroute::Id id : selected_blocks_) {
    const auto bit = blocks.find(id);
    if (bit == blocks.end()) continue;
    inner_blocks.push_back(bit->second);
    if (const CanvasBlockState* bv = canvas_model_.FindBlock(id)) {
      inner_visuals.emplace_back(id, *bv);
    }
    bounds.l = std::min(bounds.l, bit->second.rect.l);
    bounds.t = std::min(bounds.t, bit->second.rect.t);
    bounds.r = std::max(bounds.r, bit->second.rect.r);
    bounds.b = std::max(bounds.b, bit->second.rect.b);
  }
  if (inner_blocks.empty()) return;

  const QPointF center((bounds.l + bounds.r) * 0.5,
                       (bounds.t + bounds.b) * 0.5);
  std::vector<localroute::Conn> ext_in;
  std::vector<localroute::Conn> ext_out;
  std::vector<localroute::Conn> internal_conns;
  for (const auto& kv : view.all_conns()) {
    const localroute::Conn& c = kv.second;
    const bool s_in = selected_blocks_.count(c.src) != 0;
    const bool d_in = selected_blocks_.count(c.dst) != 0;
    if (s_in && d_in) internal_conns.push_back(c);
    else if (!s_in && d_in) ext_in.push_back(c);
    else if (s_in && !d_in) ext_out.push_back(c);
  }

  // Group into a Subsystem block + saved child page inside undo macro.
  undo_stack_->beginMacro(QStringLiteral("Create Subsystem"));
  DeleteSelectionInternal(/*generate_dangling_and_healing=*/false);
  BlockTemplate sub;
  sub.name = QStringLiteral("Subsystem");
  sub.block_name = QStringLiteral("Subsystem");
  sub.shape = BlockShape::kSubsystem;
  sub.width = 120.0;
  sub.height = std::max(72.0, std::max(ext_in.size(), ext_out.size()) * 24.0 + 24.0);
  sub.left_pins = static_cast<int>(std::max<std::size_t>(1, ext_in.size()));
  sub.right_pins = static_cast<int>(std::max<std::size_t>(1, ext_out.size()));
  const localroute::Id sub_id = AddBlockFromTemplate(sub, center);

  for (std::size_t i = 0; i < ext_in.size(); ++i) {
    AddWire(ext_in[i].src, ext_in[i].sp, sub_id,
            static_cast<localroute::Id>(100 + i));
  }
  for (std::size_t i = 0; i < ext_out.size(); ++i) {
    AddWire(sub_id, static_cast<localroute::Id>(200 + i), ext_out[i].dst,
            ext_out[i].dp);
  }

  // Populate child page snapshot with the grouped inner blocks & wires.
  auto snap = std::make_unique<PageSnapshot>();
  snap->router = std::make_unique<localroute::LocalOrthogonalRouter>(
      ActiveView().config());
  snap->mode = static_cast<int>(mode_);
  snap->zoom = 1.0;
  snap->pan_offset = QPointF(width() * 0.5 - center.x(), height() * 0.5 - center.y());
  snap->name = "Subsystem";
  snap->parent_subsystem_id = sub_id;
  for (const auto& b : inner_blocks) snap->router->AddBlock(b);
  for (const auto& v : inner_visuals) {
    snap->model.EnsureBlock(v.first, v.second.name) = v.second;
  }
  for (const auto& c : internal_conns) {
    snap->router->AddConnector(c);
    snap->model.EnsureSignal(c.id);
  }
  snap->router->RouteAllParallel();
  snap->next_block_id = next_block_id_;
  snap->next_conn_id = next_conn_id_;
  snap->next_annotation_id = next_annotation_id_;

  auto undo_snap = std::make_shared<CanvasPageSnapshot>();
  undo_snap->router = std::make_unique<localroute::LocalOrthogonalRouter>(
      snap->router->Clone());
  undo_snap->model = snap->model;
  undo_snap->mode = snap->mode;
  undo_snap->zoom = snap->zoom;
  undo_snap->pan_offset = snap->pan_offset;
  undo_snap->name = snap->name;
  undo_snap->parent_subsystem_id = snap->parent_subsystem_id;
  undo_snap->next_block_id = snap->next_block_id;
  undo_snap->next_conn_id = snap->next_conn_id;
  undo_snap->next_annotation_id = snap->next_annotation_id;

  saved_pages_[sub_id] = std::move(snap);

  EditPayload sub_cmd;
  sub_cmd.kind = EditPayload::Kind::kCreateSubsystem;
  sub_cmd.subsystem_page_id = sub_id;
  sub_cmd.subsystem_snapshot = std::move(undo_snap);
  PushEditPayload(std::move(sub_cmd), QStringLiteral("Save Subsystem Page"));

  selected_blocks_.clear();
  selected_blocks_.insert(sub_id);
  reference_block_id_ = sub_id;
  undo_stack_->endMacro();
  RefreshAfterIncrementalEdit();
}

bool CanvasWidget::GetSelectedBlockPorts(localroute::Id* block_id, int* left,
                                         int* right, int* top,
                                         int* bottom) const {
  if (selected_blocks_.size() != 1) return false;
  const localroute::Id id = *selected_blocks_.begin();
  const auto& blocks = ActiveView().all_blocks();
  const auto it = blocks.find(id);
  if (it == blocks.end()) return false;
  int l = 0, r = 0, t = 0, b = 0;
  for (const auto& p : it->second.pins) {
    switch (ClassifyPinSide(p)) {
      case PinSide::kLeft: ++l; break;
      case PinSide::kRight: ++r; break;
      case PinSide::kTop: ++t; break;
      case PinSide::kBottom: ++b; break;
    }
  }
  if (block_id) *block_id = id;
  if (left) *left = l;
  if (right) *right = r;
  if (top) *top = t;
  if (bottom) *bottom = b;
  return true;
}

void CanvasWidget::AddAnnotationConnector(localroute::Id ann_id,
                                          localroute::Id target_block_id,
                                          localroute::Id target_area_id) {
  if (ann_id == 0 || (target_block_id == 0 && target_area_id == 0)) return;
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kModifyAnnotations;
  cmd.before_annotations = canvas_model_.annotations();
  bool found = false;
  const auto& all_blocks = ActiveView().all_blocks();
  for (CanvasAnnotation& ann : canvas_model_.annotations()) {
    if (ann.id != ann_id) continue;
    canvas::core::AnnotationConnector conn;
    conn.id = next_annotation_id_++;
    conn.target_block_id = target_block_id;
    conn.target_area_id = target_area_id;
    if (target_block_id != 0 && all_blocks.count(target_block_id)) {
      const localroute::Rect& r = all_blocks.at(target_block_id).rect;
      conn.fallback_point = {(r.l + r.r) * 0.5, (r.t + r.b) * 0.5};
    } else if (target_area_id != 0) {
      for (const CanvasAnnotation& a : canvas_model_.annotations()) {
        if (a.id == target_area_id) {
          conn.fallback_point = {(a.rect.l + a.rect.r) * 0.5,
                                 (a.rect.t + a.rect.b) * 0.5};
          break;
        }
      }
    }
    ann.connectors.push_back(conn);
    found = true;
    break;
  }
  if (!found) return;
  cmd.after_annotations = canvas_model_.annotations();
  PushEditPayload(std::move(cmd), QStringLiteral("Add Annotation Connector"));
  update();
}

QPixmap CanvasWidget::CaptureViewportThumbnail(QSize size) {
  QPixmap pm(size);
  pm.fill(Qt::white);
  if (width() <= 0 || height() <= 0) return pm;
  QPixmap full(this->size());
  full.fill(Qt::white);
  render(&full);
  return full.scaled(size, Qt::KeepAspectRatio, Qt::SmoothTransformation);
}

void CanvasWidget::RefreshViewmarksValidity() {
  auto page_still_exists = [this](const Viewmark& vm) -> bool {
    if (vm.page_id == 0 || vm.page_id == current_page_id_) return true;
    if (ActiveView().all_blocks().count(vm.page_id) != 0) return true;
    for (const auto& sp : saved_pages_) {
      if (sp.first == current_page_id_ || sp.first == vm.page_id) continue;
      if (sp.second && sp.second->router &&
          sp.second->router->all_blocks().count(vm.page_id) != 0) {
        return true;
      }
    }
    return false;
  };
  for (Viewmark& vm : viewmarks_) {
    vm.dimmed = !page_still_exists(vm);
  }
  if (viewmarks_gallery_ && viewmarks_gallery_->isVisible()) {
    viewmarks_gallery_->Populate({}, viewmarks_);
  }
}

void CanvasWidget::AddCurrentViewmark(bool is_model, const QString& name) {
  Viewmark vm;
  vm.id = QString("vm_%1_%2")
              .arg(is_model ? "m" : "p")
              .arg(QDateTime::currentMSecsSinceEpoch())
              .toStdString();
  vm.name = name.toStdString();
  vm.is_model = is_model;
  vm.page_id = current_page_id_;
  vm.navigation_stack = navigation_stack_;
  vm.zoom = zoom_;
  vm.pan_x = pan_offset_.x();
  vm.pan_y = pan_offset_.y();
  vm.dimmed = false;

  const QPixmap thumb = CaptureViewportThumbnail(QSize(140, 90));
  QByteArray png_bytes;
  QBuffer buf(&png_bytes);
  if (buf.open(QIODevice::WriteOnly)) {
    thumb.save(&buf, "PNG");
    vm.thumbnail_png_base64 = png_bytes.toBase64().toStdString();
  }

  if (is_model) {
    viewmarks_.push_back(std::move(vm));
  } else {
    auto settings = canvas::core::ConfigService::CreateSettings();
    const int n = settings->beginReadArray(QStringLiteral("personal_viewmarks"));
    std::vector<Viewmark> personal;
    for (int i = 0; i < n; ++i) {
      settings->setArrayIndex(i);
      Viewmark pv;
      pv.id = settings->value(QStringLiteral("id")).toString().toStdString();
      pv.name = settings->value(QStringLiteral("name")).toString().toStdString();
      pv.is_model = false;
      pv.page_id = static_cast<localroute::Id>(
          settings->value(QStringLiteral("page_id")).toULongLong());
      for (const QVariant& v : settings->value(QStringLiteral("stack")).toList()) {
        pv.navigation_stack.push_back(
            static_cast<localroute::Id>(v.toULongLong()));
      }
      pv.zoom = settings->value(QStringLiteral("zoom"), 1.0).toDouble();
      pv.pan_x = settings->value(QStringLiteral("pan_x"), 0.0).toDouble();
      pv.pan_y = settings->value(QStringLiteral("pan_y"), 0.0).toDouble();
      pv.thumbnail_png_base64 =
          settings->value(QStringLiteral("thumb")).toString().toStdString();
      if (!pv.name.empty()) personal.push_back(std::move(pv));
    }
    settings->endArray();
    personal.push_back(std::move(vm));
    settings->beginWriteArray(QStringLiteral("personal_viewmarks"),
                              static_cast<int>(personal.size()));
    for (int i = 0; i < static_cast<int>(personal.size()); ++i) {
      const Viewmark& item = personal[static_cast<std::size_t>(i)];
      settings->setArrayIndex(i);
      settings->setValue(QStringLiteral("id"), QString::fromStdString(item.id));
      settings->setValue(QStringLiteral("name"), QString::fromStdString(item.name));
      settings->setValue(QStringLiteral("page_id"),
                         static_cast<qulonglong>(item.page_id));
      QVariantList st;
      for (localroute::Id pid : item.navigation_stack) {
        st.append(static_cast<qulonglong>(pid));
      }
      settings->setValue(QStringLiteral("stack"), st);
      settings->setValue(QStringLiteral("zoom"), item.zoom);
      settings->setValue(QStringLiteral("pan_x"), item.pan_x);
      settings->setValue(QStringLiteral("pan_y"), item.pan_y);
      settings->setValue(QStringLiteral("thumb"),
                         QString::fromStdString(item.thumbnail_png_base64));
    }
    settings->endArray();
  }
}

bool CanvasWidget::JumpToViewmarkById(const QString& id, bool is_model) {
  RefreshViewmarksValidity();
  const std::string sid = id.toStdString();
  if (is_model) {
    for (const Viewmark& vm : viewmarks_) {
      if (vm.id == sid) {
        if (vm.dimmed) return false;
        if (vm.page_id != current_page_id_) {
          if (vm.page_id == 0) {
            NavigateToPageIndex(0);
          } else if (saved_pages_.count(vm.page_id)) {
            SaveCurrentPage();
            navigation_stack_ = vm.navigation_stack;
            current_page_id_ = vm.page_id;
            ActivatePage(*saved_pages_[vm.page_id]);
            emit BreadcrumbChanged(BuildBreadcrumb());
          }
        }
        zoom_ = std::clamp(vm.zoom, interaction_config_.minimum_zoom,
                           interaction_config_.maximum_zoom);
        pan_offset_ = QPointF(vm.pan_x, vm.pan_y);
        UpdateViewportPriority();
        SyncActionBarOverlay();
        update();
        emit StatusChanged();
        return true;
      }
    }
  }
  return false;
}

ViewmarksGalleryWidget* CanvasWidget::OpenViewmarksGallery() {
  RefreshViewmarksValidity();
  if (!viewmarks_gallery_) {
    viewmarks_gallery_ = new ViewmarksGalleryWidget(this);
    connect(viewmarks_gallery_, &ViewmarksGalleryWidget::AddViewmarkRequested,
            this, [this](bool is_model, const QString& name) {
              AddCurrentViewmark(is_model, name);
              OpenViewmarksGallery();
            });
    connect(viewmarks_gallery_, &ViewmarksGalleryWidget::JumpViewmarkRequested,
            this, [this](const QString& id, bool is_model) {
              (void)JumpToViewmarkById(id, is_model);
            });
    connect(viewmarks_gallery_,
            &ViewmarksGalleryWidget::DeleteViewmarkRequested, this,
            [this](const QString& id, bool is_model) {
              if (!is_model) return;
              const std::string sid = id.toStdString();
              viewmarks_.erase(std::remove_if(viewmarks_.begin(),
                                              viewmarks_.end(),
                                              [&](const Viewmark& vm) {
                                                return vm.id == sid;
                                              }),
                               viewmarks_.end());
              OpenViewmarksGallery();
            });
    connect(viewmarks_gallery_,
            &ViewmarksGalleryWidget::RenameViewmarkRequested, this,
            [this](const QString& id, bool is_model, const QString& new_name) {
              if (!is_model) return;
              const std::string sid = id.toStdString();
              for (Viewmark& vm : viewmarks_) {
                if (vm.id == sid) {
                  vm.name = new_name.toStdString();
                  break;
                }
              }
              OpenViewmarksGallery();
            });
    connect(viewmarks_gallery_,
            &ViewmarksGalleryWidget::RefreshViewmarkRequested, this,
            [this](const QString& id, bool is_model) {
              if (!is_model) return;
              const std::string sid = id.toStdString();
              const QPixmap thumb = CaptureViewportThumbnail(QSize(140, 90));
              QByteArray png_bytes;
              QBuffer buf(&png_bytes);
              if (buf.open(QIODevice::WriteOnly)) {
                thumb.save(&buf, "PNG");
              }
              for (Viewmark& vm : viewmarks_) {
                if (vm.id == sid) {
                  vm.zoom = zoom_;
                  vm.pan_x = pan_offset_.x();
                  vm.pan_y = pan_offset_.y();
                  vm.thumbnail_png_base64 = png_bytes.toBase64().toStdString();
                  break;
                }
              }
              OpenViewmarksGallery();
            });
  }

  std::vector<Viewmark> personal_vms;
  {
    auto settings = canvas::core::ConfigService::CreateSettings();
    const int n = settings->beginReadArray(QStringLiteral("personal_viewmarks"));
    for (int i = 0; i < n; ++i) {
      settings->setArrayIndex(i);
      Viewmark pv;
      pv.id = settings->value(QStringLiteral("id")).toString().toStdString();
      pv.name = settings->value(QStringLiteral("name")).toString().toStdString();
      pv.is_model = false;
      pv.page_id = static_cast<localroute::Id>(
          settings->value(QStringLiteral("page_id")).toULongLong());
      for (const QVariant& v : settings->value(QStringLiteral("stack")).toList()) {
        pv.navigation_stack.push_back(
            static_cast<localroute::Id>(v.toULongLong()));
      }
      pv.zoom = settings->value(QStringLiteral("zoom"), 1.0).toDouble();
      pv.pan_x = settings->value(QStringLiteral("pan_x"), 0.0).toDouble();
      pv.pan_y = settings->value(QStringLiteral("pan_y"), 0.0).toDouble();
      pv.thumbnail_png_base64 =
          settings->value(QStringLiteral("thumb")).toString().toStdString();
      if (!pv.name.empty()) personal_vms.push_back(std::move(pv));
    }
    settings->endArray();
  }
  viewmarks_gallery_->Populate(personal_vms, viewmarks_);
  viewmarks_gallery_->show();
  viewmarks_gallery_->raise();
  return viewmarks_gallery_;
}

bool CanvasWidget::GetSingleSelectedBlockId(localroute::Id* out_id) const {
  if (selected_blocks_.size() != 1) return false;
  const localroute::Id bid = *selected_blocks_.begin();
  if (!ActiveView().all_blocks().count(bid)) return false;
  if (out_id) *out_id = bid;
  return true;
}

bool CanvasWidget::GetSingleSelectedConnId(localroute::Id* out_id) const {
  if (highlighted_conns_.size() != 1) return false;
  const localroute::Id cid = *highlighted_conns_.begin();
  if (!ActiveView().all_conns().count(cid)) return false;
  if (out_id) *out_id = cid;
  return true;
}

void CanvasWidget::UpdateBlockVisualFromInspector(
    localroute::Id block_id, const CanvasBlockState& updated) {
  if (!ActiveView().all_blocks().count(block_id)) return;
  CanvasBlockState& cur = canvas_model_.EnsureBlock(block_id, updated.name);
  cur = updated;
  content_preview_cache_.erase(block_id);
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit SelectionChanged();
}

void CanvasWidget::UpdateSignalVisualFromInspector(
    localroute::Id conn_id, const CanvasSignalState& updated) {
  if (!ActiveView().all_conns().count(conn_id)) return;
  CanvasSignalState& cur = canvas_model_.EnsureSignal(conn_id);
  cur = updated;
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit SelectionChanged();
}

void CanvasWidget::RequestPortValueRefresh() {
  port_value_refresh_pending_ = true;
  if (!port_value_refresh_timer_.isActive()) {
    port_value_refresh_timer_.start(
        std::max(50, interaction_config_.port_value_refresh_interval_ms));
  }
}

void CanvasWidget::SetSignalPortValue(localroute::Id conn_id,
                                      PortValueState state,
                                      const std::string& value_text) {
  if (!ActiveView().all_conns().count(conn_id)) return;
  CanvasSignalState& sig = canvas_model_.EnsureSignal(conn_id);
  sig.value_state = state;
  sig.value_text = value_text;
  sig.simulation_preview_state = simulation_visual_preview_enabled_;
  RequestPortValueRefresh();
}

void CanvasWidget::SetSampleTimePreset(const std::string& preset_name) {
  theme_config_.sample_time_preset =
      preset_name.empty() ? std::string("classic") : preset_name;
  theme_config_.sample_time_palette =
      canvas::core::SampleTimePalette::ForPreset(
          theme_config_.sample_time_preset);
  if (config_service_) {
    config_service_->SetTheme(theme_config_);
  }
  if (timing_legend_dialog_ && timing_legend_dialog_->isVisible()) {
    OpenTimingLegendDialog();
  }
  update();
}

void CanvasWidget::SetSampleTimeFilter(
    const std::unordered_set<std::string>& enabled_rates) {
  sample_time_filter_ = enabled_rates;
  update();
}

bool CanvasWidget::FocusBlocksBySampleTime(const QString& rate_code) {
  const std::string target = rate_code.toStdString();
  if (target.empty()) return false;
  const auto& view = ActiveView();
  std::vector<localroute::Id> matched;
  localroute::Rect first_rect{};
  bool have_first = false;
  for (const auto& bkv : view.all_blocks()) {
    const CanvasBlockState* vis = canvas_model_.FindBlock(bkv.first);
    if (vis && vis->sample_time == target) {
      matched.push_back(bkv.first);
      if (!have_first || bkv.first < matched.front()) {
        first_rect = bkv.second.rect;
        have_first = true;
      }
    }
  }
  if (matched.empty()) return false;
  selected_blocks_.clear();
  highlighted_conns_.clear();
  for (localroute::Id id : matched) {
    selected_blocks_.insert(id);
  }
  reference_block_id_ = matched.front();
  if (have_first) {
    PanViewportCenterTo(QPointF((first_rect.l + first_rect.r) * 0.5,
                                (first_rect.t + first_rect.b) * 0.5));
  }
  SyncActionBarOverlay();
  update();
  emit SelectionChanged();
  return true;
}

TimingLegendDialog* CanvasWidget::OpenTimingLegendDialog() {
  if (!timing_legend_dialog_) {
    timing_legend_dialog_ = new TimingLegendDialog(this);
    connect(timing_legend_dialog_, &TimingLegendDialog::PresetChanged, this,
            [this](const QString& preset) {
              SetSampleTimePreset(preset.toStdString());
            });
    connect(timing_legend_dialog_, &TimingLegendDialog::RateFilterChanged, this,
            [this](const QStringList& enabled) {
              std::unordered_set<std::string> set;
              for (const QString& r : enabled) {
                set.insert(r.toStdString());
              }
              SetSampleTimeFilter(set);
            });
    connect(timing_legend_dialog_,
            &TimingLegendDialog::RateSourceFocusRequested, this,
            [this](const QString& rate_code) {
              (void)FocusBlocksBySampleTime(rate_code);
            });
  }

  std::unordered_map<std::string, int> counts;
  auto accum_model = [&](const CanvasModel& m) {
    for (const auto& bkv : m.blocks()) {
      if (!bkv.second.sample_time.empty()) {
        ++counts[bkv.second.sample_time];
      }
    }
    for (const auto& skv : m.signal_states()) {
      if (!skv.second.sample_time.empty()) {
        ++counts[skv.second.sample_time];
      }
    }
  };
  accum_model(canvas_model_);
  for (const auto& sp : saved_pages_) {
    if (sp.first != current_page_id_ && sp.second) {
      accum_model(sp.second->model);
    }
  }

  struct SlotMeta {
    const char* code;
    const char* desc;
    double period;
  };
  static const std::array<SlotMeta, 13> kCanonicalSlots{{
      {"Cont", "Continuous", 0.0},
      {"FiM", "Fixed in Minor Step", 0.0},
      {"D1", "Discrete 1", 0.01},
      {"D2", "Discrete 2", 0.02},
      {"D3", "Discrete 3", 0.05},
      {"D4", "Discrete 4", 0.1},
      {"D5", "Discrete 5", 0.2},
      {"A1", "Asynchronous", 0.0},
      {"IE", "Init / Term / Reset", 0.0},
      {"Inf", "Constant (Inf)", 0.0},
      {"M1", "Multirate", 0.0},
      {"U1", "Union Rate", 0.0},
      {"Trig", "Triggered", 0.0},
  }};

  std::vector<TimingLegendDialog::RateEntry> entries;
  std::unordered_set<std::string> seen;
  auto push_slot = [&](const std::string& code, const QString& desc,
                       double period) {
    if (!seen.insert(code).second) return;
    TimingLegendDialog::RateEntry e;
    e.code = QString::fromStdString(code);
    e.description = desc;
    e.period_sec = period;
    e.color = QColor::fromRgba(static_cast<QRgb>(
        canvas::core::ResolveSampleTimeColor(
            code, theme_config_.sample_time_palette)));
    e.block_count = counts.count(code) ? counts[code] : 0;
    e.checked = sample_time_filter_.empty() || sample_time_filter_.count(code);
    entries.push_back(std::move(e));
  };

  for (const SlotMeta& s : kCanonicalSlots) {
    push_slot(s.code, QString::fromUtf8(s.desc), s.period);
  }
  for (const auto& ck : counts) {
    push_slot(ck.first, QStringLiteral("Custom Rate"), 0.0);
  }
  timing_legend_dialog_->Populate(entries, theme_config_.sample_time_preset);
  timing_legend_dialog_->show();
  timing_legend_dialog_->raise();
  return timing_legend_dialog_;
}

void CanvasWidget::SetSelectedBlockPorts(int left, int right, int top,
                                         int bottom) {
  if (selected_blocks_.size() != 1) return;
  SetBlockPorts(*selected_blocks_.begin(), left, right, top, bottom);
}

void CanvasWidget::ResetBlockPorts(localroute::Id block_id) {
  int l = 0, r = 0, t = 0, b = 0;
  if (!ActiveView().all_blocks().count(block_id)) return;
  const auto& pins = ActiveView().block(block_id).pins;
  for (const auto& p : pins) {
    if (IsInputPinSide(ClassifyPinSide(p))) ++l;
    else ++r;
  }
  (void)t;
  (void)b;
  SetBlockPorts(block_id, l, r, 0, 0);
}

void CanvasWidget::SetBlockPorts(localroute::Id block_id, int left, int right,
                                 int top, int bottom) {
  const auto& view = ActiveView();
  if (!view.all_blocks().count(block_id)) return;
  const localroute::Block old_blk = view.block(block_id);
  const CanvasBlockState* old_vis = canvas_model_.FindBlock(block_id);
  std::vector<localroute::Pin> new_pins =
      BuildPinsForCounts(left, right, top, bottom);

  localroute::Rect new_rect = old_blk.rect;
  const bool is_narrow = old_vis && old_vis->shape == BlockShape::kNarrowBar;
  const double need_h = std::max(40.0, std::max(left, right) * 20.0 + 16.0);
  const double need_w =
      is_narrow ? theme_config_.mux_bar_world_width_px
                : std::max(60.0, std::max(top, bottom) * 24.0 + 20.0);
  const double cx = (new_rect.l + new_rect.r) * 0.5;
  const double cy = (new_rect.t + new_rect.b) * 0.5;
  if (!is_narrow && (new_rect.r - new_rect.l < need_w)) {
    new_rect.l = cx - need_w * 0.5;
    new_rect.r = cx + need_w * 0.5;
  }
  if (new_rect.b - new_rect.t < need_h) {
    new_rect.t = cy - need_h * 0.5;
    new_rect.b = cy + need_h * 0.5;
  }

  std::unordered_set<localroute::Id> new_pin_ids;
  for (const auto& p : new_pins) new_pin_ids.insert(p.id);

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kUpdatePins;
  cmd.pin_block_id = block_id;
  cmd.old_rect = old_blk.rect;
  cmd.new_rect = new_rect;
  cmd.old_pins = old_blk.pins;
  cmd.new_pins = new_pins;

  std::vector<localroute::Id> removed_cids;
  const auto& all_conns = view.all_conns();
  const auto& all_routes = view.all_routes();
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto cit = all_conns.find(cid);
    if (cit == all_conns.end()) continue;
    const localroute::Conn& c = cit->second;
    if (const auto rit = all_routes.find(cid); rit != all_routes.end()) {
      cmd.before_routes.emplace_back(cid, rit->second);
    }
    if ((c.src == block_id && !new_pin_ids.count(c.sp)) ||
        (c.dst == block_id && !new_pin_ids.count(c.dp))) {
      cmd.conns.push_back(c);
      if (const CanvasSignalState* visual = canvas_model_.FindSignal(cid)) {
        cmd.signal_visuals.emplace_back(cid, *visual);
      }
      removed_cids.push_back(cid);
    }
  }

  QElapsedTimer timer;
  timer.start();
  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(block_id, new_rect,
                                        std::move(new_pins));
    const auto changed = sync_router_->RerouteAffected({block_id});
    UpdateRouteCacheForIds(changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    const auto surviving =
        async_router_->UpdateBlockPins(block_id, new_rect, std::move(new_pins));
    UpdateRouteCacheForIds(surviving);
  }
  for (localroute::Id cid : removed_cids) {
    highlighted_conns_.erase(cid);
    RemoveRouteCacheEntry(cid);
    canvas_model_.RemoveSignal(cid);
  }
  for (const auto& route : cmd.before_routes) {
    const auto current = ActiveView().all_routes().find(route.first);
    if (current != ActiveView().all_routes().end()) {
      cmd.after_routes.emplace_back(route.first, current->second);
    }
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  PushEditPayload(std::move(cmd), QStringLiteral("Update Block Ports"));
  RefreshAfterIncrementalEdit();
}

localroute::Id CanvasWidget::AddWire(localroute::Id src_block,
                                     localroute::Id src_pin,
                                     localroute::Id dst_block,
                                     localroute::Id dst_pin) {
  const localroute::Id new_cid = next_conn_id_++;
  const localroute::Conn conn{new_cid, src_block, src_pin, dst_block, dst_pin};
  selected_blocks_.clear();
  highlighted_conns_.clear();
  selected_dangling_ids_.clear();
  highlighted_conns_.insert(new_cid);

  QElapsedTimer timer;
  timer.start();
  AddConnectorIncremental(conn);
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kAddItems;
  cmd.conns.push_back(conn);
  if (const CanvasSignalState* visual = canvas_model_.FindSignal(new_cid)) {
    cmd.signal_visuals.emplace_back(new_cid, *visual);
  }
  if (const auto rit = ActiveView().all_routes().find(new_cid);
      rit != ActiveView().all_routes().end()) {
    cmd.after_routes.emplace_back(new_cid, rit->second);
  }
  PushEditPayload(std::move(cmd), QStringLiteral("Connect Wire"));
  RefreshAfterIncrementalEdit();
  return new_cid;
}

void CanvasWidget::DeleteSelection() {
  DeleteSelectionInternal(/*generate_dangling_and_healing=*/true);
}

void CanvasWidget::DeleteSelectionInternal(bool generate_dangling_and_healing) {
  if (drag_kind_ != DragKind::kNone) CommitActiveDrag();
  if (selected_blocks_.empty() && highlighted_conns_.empty() &&
      selected_dangling_ids_.empty() && selected_area_id_ == 0 &&
      selected_area_ids_.empty()) {
    return;
  }
  std::unordered_set<localroute::Id> areas_to_delete = selected_area_ids_;
  if (selected_area_id_ != 0) areas_to_delete.insert(selected_area_id_);

  if (!areas_to_delete.empty() && selected_blocks_.empty() &&
      highlighted_conns_.empty() && selected_dangling_ids_.empty()) {
    EditPayload cmd;
    cmd.kind = EditPayload::Kind::kModifyAnnotations;
    cmd.before_annotations = canvas_model_.annotations();
    auto& anns = canvas_model_.annotations();
    anns.erase(std::remove_if(anns.begin(), anns.end(),
                              [&](const CanvasAnnotation& a) {
                                return areas_to_delete.count(a.id) != 0;
                              }),
               anns.end());
    selected_area_id_ = 0;
    selected_area_ids_.clear();
    cmd.after_annotations = anns;
    PushEditPayload(std::move(cmd), QStringLiteral("Delete Area"));
    update();
    return;
  }

  const auto& view = ActiveView();
  const std::vector<localroute::Id> to_del_blocks(selected_blocks_.begin(),
                                                  selected_blocks_.end());
  const std::vector<localroute::Id> to_del_conns(highlighted_conns_.begin(),
                                                 highlighted_conns_.end());
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kDeleteItems;
  std::unordered_set<localroute::Id> seen_conns;
  auto record_conn = [&](localroute::Id cid) {
    if (seen_conns.insert(cid).second && view.all_conns().count(cid)) {
      cmd.conns.push_back(view.all_conns().at(cid));
      if (const CanvasSignalState* visual = canvas_model_.FindSignal(cid)) {
        cmd.signal_visuals.emplace_back(cid, *visual);
      }
      if (const auto rit = view.all_routes().find(cid);
          rit != view.all_routes().end()) {
        cmd.before_routes.emplace_back(cid, rit->second);
      }
    }
  };
  for (localroute::Id bid : to_del_blocks) {
    if (!view.all_blocks().count(bid)) continue;
    cmd.blocks.push_back(view.block(bid));
    if (const CanvasBlockState* visual = canvas_model_.FindBlock(bid)) {
      cmd.block_visuals.emplace_back(bid, *visual);
    }
    for (localroute::Id cid : view.adjacent_conns(bid)) record_conn(cid);
  }
  for (localroute::Id cid : to_del_conns) record_conn(cid);

  std::unordered_set<localroute::Id> explicitly_deleted_conns(
      to_del_conns.begin(), to_del_conns.end());
  std::unordered_set<localroute::Id> deleted_blocks(to_del_blocks.begin(),
                                                    to_del_blocks.end());
  canvas_model_.ClearHealingPrompts();
  if (generate_dangling_and_healing) {
    for (const localroute::Conn& conn : cmd.conns) {
      const bool source_deleted = deleted_blocks.count(conn.src) != 0;
      const bool destination_deleted = deleted_blocks.count(conn.dst) != 0;
      if (source_deleted == destination_deleted ||
          explicitly_deleted_conns.count(conn.id)) {
        continue;
      }
      const bool attached_is_source = !source_deleted;
      CanvasDanglingSignal dangling =
          MakeDanglingSignal(conn, attached_is_source, true);
      cmd.dangling_signals.push_back(dangling);
      canvas_model_.AddDanglingSignal(std::move(dangling));
    }
    if (to_del_blocks.size() == 1) {
      CreateHealingPairsForDeletedBlock(to_del_blocks.front(), cmd.conns, &cmd);
    }
  }

  std::vector<localroute::Id> removed_dangling_ids;
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    if (selected_dangling_ids_.count(d.id) ||
        deleted_blocks.count(d.attached_block_id)) {
      cmd.removed_dangling_signals.push_back(d);
      removed_dangling_ids.push_back(d.id);
    }
  }
  for (localroute::Id did : removed_dangling_ids) {
    canvas_model_.RemoveDanglingSignal(did);
  }
  selected_blocks_.clear();
  highlighted_conns_.clear();
  selected_dangling_ids_.clear();

  if (deleted_blocks.count(reference_block_id_)) reference_block_id_ = 0;
  if (deleted_blocks.count(focused_block_id_)) focused_block_id_ = 0;
  if (deleted_blocks.count(hover_block_id_)) hover_block_id_ = 0;
  if (hover_pin_.valid && deleted_blocks.count(hover_pin_.block_id)) {
    hover_pin_ = PinHit{};
  }
  if (click_connect_active_ &&
      deleted_blocks.count(click_connect_src_.block_id)) {
    CancelPortClickConnect();
  }
  if (seen_conns.count(bp_highlight_conn_id_)) {
    bp_highlight_conn_id_ = 0;
  }
  active_healing_id_ = 0;
  if (trace_state_.active) {
    bool trace_affected = seen_conns.count(trace_state_.anchor_conn) != 0;
    if (!trace_affected) {
      for (localroute::Id bid : deleted_blocks) {
        if (trace_state_.traced_blocks.count(bid)) {
          trace_affected = true;
          break;
        }
      }
    }
    if (!trace_affected) {
      for (localroute::Id cid : seen_conns) {
        if (trace_state_.traced_conns.count(cid) ||
            trace_state_.custom_conns.count(cid) ||
            std::find(trace_state_.candidate_conns.begin(),
                      trace_state_.candidate_conns.end(),
                      cid) != trace_state_.candidate_conns.end()) {
          trace_affected = true;
          break;
        }
      }
    }
    if (trace_affected) {
      ClearSignalTrace();
    }
  }

  std::vector<std::pair<localroute::Id, localroute::Id>> cleanup_nets;
  for (const localroute::Conn& c : cmd.conns) {
    cleanup_nets.emplace_back(c.src, c.sp);
  }

  QElapsedTimer timer;
  timer.start();
  for (localroute::Id bid : to_del_blocks) RemoveBlockIncremental(bid);
  for (localroute::Id cid : to_del_conns) {
    if (ActiveView().all_conns().count(cid)) RemoveConnectorIncremental(cid);
  }
  for (const auto& net : cleanup_nets) {
    CleanupDegenerateSolderJoints(net.first, net.second);
  }
  if (!areas_to_delete.empty()) {
    cmd.before_annotations = canvas_model_.annotations();
    auto& anns = canvas_model_.annotations();
    anns.erase(std::remove_if(anns.begin(), anns.end(),
                              [&](const CanvasAnnotation& a) {
                                return areas_to_delete.count(a.id) != 0;
                              }),
               anns.end());
    selected_area_id_ = 0;
    selected_area_ids_.clear();
    cmd.after_annotations = anns;
  }
  RefreshViewmarksValidity();
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  if (!cmd.blocks.empty() || !cmd.conns.empty() ||
      !cmd.dangling_signals.empty() || !cmd.removed_dangling_signals.empty() ||
      !cmd.before_annotations.empty()) {
    PushEditPayload(std::move(cmd), QStringLiteral("Delete Selection"));
  }
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::ClearBlockWires(localroute::Id block_id) {
  const auto& view = ActiveView();
  if (!view.all_blocks().count(block_id)) return;
  const std::vector<localroute::Id> conns = view.adjacent_conns(block_id);
  if (conns.empty()) return;
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kDeleteItems;
  for (localroute::Id cid : conns) {
    if (view.all_conns().count(cid)) {
      cmd.conns.push_back(view.all_conns().at(cid));
      if (const CanvasSignalState* visual = canvas_model_.FindSignal(cid)) {
        cmd.signal_visuals.emplace_back(cid, *visual);
      }
      if (const auto rit = view.all_routes().find(cid);
          rit != view.all_routes().end()) {
        cmd.before_routes.emplace_back(cid, rit->second);
      }
    }
  }
  for (localroute::Id cid : conns) highlighted_conns_.erase(cid);
  QElapsedTimer timer;
  timer.start();
  for (localroute::Id cid : conns) RemoveConnectorIncremental(cid);
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  PushEditPayload(std::move(cmd), QStringLiteral("Clear Block Wires"));
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::FillCachedRouteEntry(
    const localroute::Conn& c,
    const std::unordered_map<localroute::Id, localroute::Block>& blocks,
    const std::unordered_map<localroute::Id, localroute::Route>& routes,
    CachedRoute* entry) {
  const auto rit = routes.find(c.id);
  if (rit == routes.end() ||
      rit->second.status == localroute::Status::kPending ||
      rit->second.points.empty()) {
    entry->status = localroute::Status::kPending;
    entry->bounds = localroute::Box(PinPos(blocks.at(c.src), c.sp),
                                    PinPos(blocks.at(c.dst), c.dp));
  } else {
    entry->status = rit->second.status;
    entry->bounds = PointsBounds(rit->second.points);
  }
}

void CanvasWidget::AddPinConnectionRef(localroute::Id block_id,
                                       localroute::Id pin_id) {
  connected_pins_by_block_[block_id].push_back(pin_id);
}

void CanvasWidget::RemovePinConnectionRef(localroute::Id block_id,
                                          localroute::Id pin_id) {
  const auto it = connected_pins_by_block_.find(block_id);
  if (it == connected_pins_by_block_.end()) return;
  auto& pins = it->second;
  const auto pit = std::find(pins.begin(), pins.end(), pin_id);
  if (pit != pins.end()) {
    *pit = pins.back();
    pins.pop_back();
  }
  if (pins.empty()) connected_pins_by_block_.erase(it);
}

void CanvasWidget::AddRouteCacheEntry(localroute::Id conn_id) {
  if (route_cache_index_.count(conn_id)) {
    UpdateRouteCacheForIds({conn_id});
    return;
  }
  const auto& view = ActiveView();
  const auto cit = view.all_conns().find(conn_id);
  if (cit == view.all_conns().end()) return;
  CachedRoute entry;
  entry.id = conn_id;
  entry.src = cit->second.src;
  entry.sp = cit->second.sp;
  entry.dst = cit->second.dst;
  entry.dp = cit->second.dp;
  FillCachedRouteEntry(cit->second, view.all_blocks(), view.all_routes(),
                       &entry);
  AddPinConnectionRef(entry.src, entry.sp);
  AddPinConnectionRef(entry.dst, entry.dp);
  ++status_counts_[static_cast<std::size_t>(entry.status)];
  route_cache_index_.emplace(conn_id, route_cache_.size());
  route_cache_.push_back(entry);
  route_spatial_index_.Upsert(conn_id, entry.bounds);
}

void CanvasWidget::RemoveRouteCacheEntry(localroute::Id conn_id) {
  const auto it = route_cache_index_.find(conn_id);
  if (it == route_cache_index_.end()) return;
  const std::size_t idx = it->second;
  const CachedRoute removed = route_cache_[idx];
  RemovePinConnectionRef(removed.src, removed.sp);
  RemovePinConnectionRef(removed.dst, removed.dp);
  --status_counts_[static_cast<std::size_t>(removed.status)];
  route_spatial_index_.Remove(conn_id);
  const std::size_t last = route_cache_.size() - 1;
  if (idx != last) {
    route_cache_[idx] = route_cache_[last];
    route_cache_index_[route_cache_[idx].id] = idx;
  }
  route_cache_.pop_back();
  route_cache_index_.erase(it);
}

void CanvasWidget::RebuildRouteCache() {
  const auto& view = ActiveView();
  const auto& conns = view.all_conns();
  const auto& routes = view.all_routes();
  const auto& blocks = view.all_blocks();

  route_cache_.clear();
  route_cache_.reserve(conns.size());
  route_cache_index_.clear();
  route_cache_index_.reserve(conns.size());
  route_spatial_index_.Clear(256.0);
  route_spatial_index_.Reserve(conns.size());
  connected_pins_by_block_.clear();
  connected_pins_by_block_.reserve(blocks.size());
  status_counts_.fill(0);

  for (const auto& kv : conns) {
    CachedRoute entry;
    entry.id = kv.second.id;
    entry.src = kv.second.src;
    entry.sp = kv.second.sp;
    entry.dst = kv.second.dst;
    entry.dp = kv.second.dp;
    FillCachedRouteEntry(kv.second, blocks, routes, &entry);
    AddPinConnectionRef(entry.src, entry.sp);
    AddPinConnectionRef(entry.dst, entry.dp);
    ++status_counts_[static_cast<std::size_t>(entry.status)];
    route_cache_index_.emplace(kv.second.id, route_cache_.size());
    route_cache_.push_back(entry);
    route_spatial_index_.Upsert(entry.id, entry.bounds);
  }
}

void CanvasWidget::UpdateRouteCacheForIds(
    const std::vector<localroute::Id>& ids) {
  const auto& view = ActiveView();
  const auto& routes = view.all_routes();
  const auto& conns = view.all_conns();
  const auto& blocks = view.all_blocks();

  for (localroute::Id id : ids) {
    const auto idx_it = route_cache_index_.find(id);
    if (idx_it == route_cache_index_.end()) continue;
    CachedRoute& entry = route_cache_[idx_it->second];
    --status_counts_[static_cast<std::size_t>(entry.status)];
    FillCachedRouteEntry(conns.at(id), blocks, routes, &entry);
    ++status_counts_[static_cast<std::size_t>(entry.status)];
    route_spatial_index_.Upsert(id, entry.bounds);
  }
}

void CanvasWidget::UpdateRouteBoundsFromBlock(localroute::Id block_id) {
  const auto& view = ActiveView();
  const auto& conns = view.all_conns();
  const auto& blocks = view.all_blocks();
  const auto& routes = view.all_routes();
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto idx_it = route_cache_index_.find(cid);
    if (idx_it == route_cache_index_.end()) continue;
    CachedRoute& entry = route_cache_[idx_it->second];
    --status_counts_[static_cast<std::size_t>(entry.status)];
    FillCachedRouteEntry(conns.at(cid), blocks, routes, &entry);
    ++status_counts_[static_cast<std::size_t>(entry.status)];
    route_spatial_index_.Upsert(cid, entry.bounds);
  }
}

void CanvasWidget::RecordRouteSample(double ms) {
  route_samples_ms_.push_back(ms);
  if (route_samples_ms_.size() > 100) route_samples_ms_.pop_front();
}

double CanvasWidget::RouteP99Ms() const {
  if (route_samples_ms_.empty()) return 0.0;
  std::vector<double> tmp(route_samples_ms_.begin(), route_samples_ms_.end());
  std::sort(tmp.begin(), tmp.end());
  const std::size_t idx =
      static_cast<std::size_t>(std::ceil(0.99 * tmp.size())) - 1;
  return tmp[std::min(idx, tmp.size() - 1)];
}

void CanvasWidget::UpdateViewportPriority() {
  if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Prioritize(WorldViewportRect(),
                              std::vector<localroute::Id>(
                                  selected_blocks_.begin(),
                                  selected_blocks_.end()));
  }
}

void CanvasWidget::OnAsyncTick() {
  if (mode_ != RouteMode::kAsync || !async_router_) return;
  const std::size_t batch_size = (drag_kind_ == DragKind::kMoveBlocks ||
                                  async_router_->PendingCount() <= 256)
                                     ? 128
                                     : 512;
  std::vector<localroute::Id> updated;
  QElapsedTimer timer;
  timer.start();
  std::size_t n = 0;
  if (!SafePollAsync(batch_size, &updated, &n)) {
    emit StatusChanged();
    return;
  }
  const double poll_ms = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  if (n > 0 || !updated.empty()) {
    if (drag_kind_ != DragKind::kMoveBlocks) {
      route_time_ms_ = poll_ms;
      RecordRouteSample(poll_ms);
    }
    UpdateRouteCacheForIds(updated);
    update();
    emit StatusChanged();
  }
  if (!async_router_->NeedsPoll() && drag_kind_ != DragKind::kMoveBlocks) {
    async_timer_.stop();
    emit StatusChanged();
  }
}
