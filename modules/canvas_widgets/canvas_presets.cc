// Core topology loading and built-in control-system preset loaders.
// Resets canvas state and builds parallel bundle, cascade, and showcase scenes.
// See docs/guide/14_canvas_widgets_and_app.md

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
#include "canvas/core/theme_config.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"
#include "localroute/topology_generator.h"

using namespace canvas::core;

using namespace canvas_geometry;

using canvas_widget_detail::BuildRouterConfig;

void CanvasWidget::InstallInitialRouter(
    localroute::LocalOrthogonalRouter initial, bool preserve_existing_routes) {
  const double min_sz = std::max(ThemeTokens::kMinimumBlockSizePx,
                                 interaction_config_.minimum_block_size_px);
  std::vector<std::pair<localroute::Id, localroute::Rect>> clamped_rects;
  for (const auto& entry : initial.all_blocks()) {
    const localroute::Rect& r = entry.second.rect;
    double w = r.r - r.l;
    double h = r.b - r.t;
    const CanvasBlockState* vis = canvas_model_.FindBlock(entry.first);
    const bool preserve_thin =
        (vis && (vis->shape == BlockShape::kBusbar ||
                 vis->kind == BlockKind::kBusbar ||
                 vis->shape == BlockShape::kNarrowBar ||
                 vis->type_id.rfind("builtin.power.", 0) == 0)) ||
        (std::max(w, h) >= 2.0 * min_sz && std::min(w, h) >= 4.0);
    if (!preserve_thin && (w < min_sz || h < min_sz)) {
      const double cx = (r.l + r.r) * 0.5;
      const double cy = (r.t + r.b) * 0.5;
      ClampBlockDimensions(&w, &h, min_sz);
      clamped_rects.emplace_back(entry.first,
                                 localroute::Rect{cx - w * 0.5, cy - h * 0.5,
                                                  cx + w * 0.5, cy + h * 0.5});
    }
  }
  if (!clamped_rects.empty()) {
    initial.MoveBlocksBatch(clamped_rects);
  }

  scene_.routing.current_block_count =
      static_cast<unsigned>(initial.all_blocks().size());
  scene_.routing.current_conn_count =
      static_cast<unsigned>(initial.all_conns().size());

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
  {
    const auto all_nets = canvas::core::BuildConnectionNetIds(
        initial.all_conns(), &canvas_model_);
    std::unordered_map<localroute::Id, std::uint64_t> phys_nets;
    for (const auto& nkv : all_nets) {
      const CanvasSignalState* sig = canvas_model_.FindSignal(nkv.first);
      if (sig && sig->type == SignalType::kPhysical) {
        phys_nets.emplace(nkv.first, nkv.second);
      }
    }
    initial.SetEquipotentialNetIds(std::move(phys_nets));
  }

  std::vector<localroute::Id> missing_or_pending;
  if (preserve_existing_routes) {
    const auto& routes = initial.all_routes();
    for (const auto& ckv : initial.all_conns()) {
      const auto rit = routes.find(ckv.first);
      if (rit == routes.end() ||
          rit->second.status == localroute::Status::kPending ||
          rit->second.points.size() < 2) {
        missing_or_pending.push_back(ckv.first);
      }
    }
    std::sort(missing_or_pending.begin(), missing_or_pending.end());
  }

  QElapsedTimer timer;
  timer.start();
  if (mode_ == RouteMode::kSync) {
    sync_router_ =
        std::make_unique<localroute::LocalOrthogonalRouter>(std::move(initial));
    if (preserve_existing_routes) {
      if (!missing_or_pending.empty()) {
        (void)sync_router_->AutoRouteConnectors(missing_or_pending);
      }
    } else {
      sync_router_->RouteAllParallel();
    }
  } else {
    if (preserve_existing_routes) {
      for (localroute::Id cid : missing_or_pending) {
        initial.MarkConnector(cid);
      }
    }
    async_router_ =
        std::make_unique<localroute::AsyncLocalRouter>(std::move(initial));
  }
  double setup_ms = static_cast<double>(timer.nsecsElapsed()) / 1e6;

  RefreshWorldBounds();
  ResetLocalView();

  if (mode_ == RouteMode::kAsync && async_router_) {
    QElapsedTimer start_timer;
    start_timer.start();
    if (!preserve_existing_routes) {
      async_router_->Prioritize(WorldViewportRect(), {});
      async_router_->StartAll();
      EnsureAsyncTimerRunning();
    } else if (!missing_or_pending.empty()) {
      async_router_->Prioritize(WorldViewportRect(), {});
      async_router_->StartDirty();
      if (async_router_->NeedsPoll()) {
        EnsureAsyncTimerRunning();
      }
    }
    setup_ms += static_cast<double>(start_timer.nsecsElapsed()) / 1e6;
  }
  RebuildRouteCache();
  if (scene_.visual.compilation_preview_enabled) {
    SetCompilationVisualPreviewEnabled(true);
  }
  // Defaults belong to the initial preset, not an edit or an imported page.
  if (scene_.visual.simulation_preview_enabled && !preserve_existing_routes) {
    ApplySimulationPreviewDefaults();
  }
  SyncRouterEquipotentialNets();

  render_state_.metrics.route_time_ms = setup_ms;
  RecordRouteSample(setup_ms);
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit SelectionChanged();
  emit HierarchyChanged();
}

void CanvasWidget::ResetCanvasStateForLoad() {
  scene_.pages.project_path.clear();
  scene_.pages.project_modified = false;
  async_timer_.stop();
  minimap_refresh_timer_.stop();
  async_router_.reset();
  sync_router_.reset();
  ClearTransientInteractionState();
  render_state_.minimap.image = QImage();
  render_state_.minimap.dirty = true;
  interaction_.selection.blocks.clear();
  interaction_.selection.highlighted_conns.clear();
  scene_.routing.connected_pins_by_block.clear();
  scene_.routing.route_cache.clear();
  scene_.routing.route_cache_index.clear();
  scene_.routing.route_spatial_index.Clear(256.0);
  scene_.routing.status_counts.fill(0);
  scene_.pages.undo_stack = nullptr;
  scene_.pages.large_auto_arrange_cmds.clear();
  scene_.pages.page_undo_stacks.clear();
  scene_.pages.undo_stack = EnsurePageUndoStack(0);
  canvas_model_.Clear();
  scene_.routing.next_annotation_id = 1;
  scene_.routing.next_healing_id = 1;
  scene_.pages.saved_pages.clear();
  scene_.pages.navigation_stack.clear();
  scene_.pages.nav_history.clear();
  scene_.pages.nav_history_index = -1;
  scene_.pages.current_page_id = 0;
  scene_.pages.exited_subsystem_id = 0;
  scene_.pages.current_page_name = "Model";
  scene_.pages.viewmarks.clear();
  sample_time_filter_.clear();
  scene_.pages.content_preview_cache.clear();
  render_state_.metrics.route_samples_ms.clear();
  SyncActionBarOverlay();
  emit BreadcrumbChanged(BuildBreadcrumb());
}

void CanvasWidget::LoadTopology(unsigned block_count) {
  ResetCanvasStateForLoad();
  localroute::Config cfg =
      BuildRouterConfig(scene_.visual.channel_nudging, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  scene_.routing.next_block_id = 1;
  scene_.routing.next_conn_id = 1;
  localroute::ControlSystemTopology top;
  bool auto_switched_async = false;
#ifndef NDEBUG
  if (block_count >= 1000 && mode_ == RouteMode::kSync) {
    mode_ = RouteMode::kAsync;
    auto_switched_async = true;
  }
#endif
  if (block_count > 0) {
    top = localroute::GenerateControlSystemTopology(block_count);
    // The generator uses zero-based blocks; the canvas reserves 0 for
    // "no block" and the root page. Adapt every reference at this boundary.
    // Move only 0 to the first unused ID to preserve existing IDs (e.g.
    // the feedback block Z_0 is 12), also matching legacy import.
    auto adapt = [block_count](localroute::Id id) {
      return id == 0 ? block_count : id;
    };
    for (auto& m : top.meta) m.id = adapt(m.id);
    for (auto& b : top.blocks) {
      b.id = adapt(b.id);
      initial.AddBlock(b);
      scene_.routing.next_block_id =
          std::max(scene_.routing.next_block_id, b.id + 1);
    }
    for (auto& c : top.conns) {
      c.src = adapt(c.src);
      c.dst = adapt(c.dst);
      initial.AddConnector(c);
      scene_.routing.next_conn_id =
          std::max(scene_.routing.next_conn_id, c.id + 1);
    }
  }
  InstallInitialRouter(std::move(initial));

  if (!top.meta.empty()) {
    using localroute::ControlBlockRole;
    for (const auto& m : top.meta) {
      CanvasBlockState& b = canvas_model_.EnsureBlock(m.id, m.name);
      switch (m.role) {
        case ControlBlockRole::kInport:
          b.kind = BlockKind::kInport;
          b.shape = BlockShape::kPill;
          break;
        case ControlBlockRole::kOutport:
          b.kind = BlockKind::kOutport;
          b.shape = BlockShape::kPill;
          break;
        case ControlBlockRole::kSum:
          b.kind = BlockKind::kSum;
          b.shape = BlockShape::kSumCircle;
          break;
        case ControlBlockRole::kGain:
          b.kind = BlockKind::kGain;
          b.shape = BlockShape::kGainTriangle;
          break;
        case ControlBlockRole::kUnitDelay:
          b.kind = BlockKind::kUnitDelay;
          b.shape = BlockShape::kStandardRect;
          break;
        case ControlBlockRole::kConstant:
          b.kind = BlockKind::kConstant;
          b.shape = BlockShape::kStandardRect;
          break;
        case ControlBlockRole::kMux:
          b.kind = BlockKind::kMux;
          b.shape = BlockShape::kNarrowBar;
          break;
        case ControlBlockRole::kScope:
          b.kind = BlockKind::kScope;
          b.shape = BlockShape::kStandardRect;
          break;
        case ControlBlockRole::kIntegrator:
        case ControlBlockRole::kSaturation:
        case ControlBlockRole::kTransferFcn:
        default:
          b.kind = BlockKind::kGeneric;
          b.shape = BlockShape::kStandardRect;
          break;
      }
      b.name = m.name;
      b.main_parameter = m.main_parameter;
      b.generated_name = true;
      b.manually_renamed = false;
      if (canvas::core::IsInlineValueBlockKind(b.kind)) {
        b.supports_inline_value = true;
      }
    }
    update();
  }
  if (auto_switched_async) {
    emit StatusMessageRequested(QStringLiteral(
        "Debug 构建大规模场景（>=1000 块）已自动切换为 Async 异步路由模式"));
  }
}

void CanvasWidget::LoadPresetParallelBundle() {
  ResetCanvasStateForLoad();
  localroute::Config cfg =
      BuildRouterConfig(scene_.visual.channel_nudging, interaction_config_);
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
  scene_.routing.next_block_id = 3;
  scene_.routing.next_conn_id = 11;
  InstallInitialRouter(std::move(initial));
}

void CanvasWidget::LoadPresetCascade() {
  ResetCanvasStateForLoad();
  localroute::Config cfg =
      BuildRouterConfig(scene_.visual.channel_nudging, interaction_config_);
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
  scene_.routing.next_block_id = 13;
  scene_.routing.next_conn_id = 5;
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
  localroute::Config cfg =
      BuildRouterConfig(scene_.visual.channel_nudging, interaction_config_);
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

  scene_.routing.next_block_id = 14;
  scene_.routing.next_conn_id = 13;
  InstallInitialRouter(std::move(initial));

  auto set_b = [&](localroute::Id id, BlockKind kind, BlockShape sh,
                   const char* name, const char* param, bool show_name = false,
                   const char* st = "") {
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
  set_b(3, BlockKind::kGain, BlockShape::kGainTriangle, "Gain", "2.5", false,
        "D1");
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
    sub->port_labels = {
        {100, "err", "", true}, {101, "ref", "", true}, {200, "cmd", "", true}};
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
  area1.id = scene_.routing.next_annotation_id++;
  area1.kind = CanvasAnnotationKind::kArea;
  area1.rect = {36, 40, 760, 276};
  area1.text = "Control Loop";
  area1.z_order = canvas_model_.NextZOrder();
  canvas_model_.annotations().push_back(std::move(area1));

  CanvasAnnotation area2;
  area2.id = scene_.routing.next_annotation_id++;
  area2.kind = CanvasAnnotationKind::kArea;
  area2.rect = {36, 294, 410, 406};
  area2.text = "Electro-Mechanical Plant";
  area2.color = 0xFFEAF6EE;
  area2.z_order = canvas_model_.NextZOrder();
  canvas_model_.annotations().push_back(std::move(area2));

  CanvasAnnotation note;
  note.id = scene_.routing.next_annotation_id++;
  note.kind = CanvasAnnotationKind::kNote;
  note.rect = {438, 308, 690, 388};
  note.text =
      "Closed-loop gain \\alpha = 2.5, \\omega_n = 10 rad/s\nDouble-click "
      "Controller or press Ctrl+J";
  note.tex_enabled = true;
  note.z_order = canvas_model_.NextZOrder();
  note.connectors.push_back(
      {scene_.routing.next_annotation_id++, 5, 0, {456.0, 174.0}});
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

  SyncRouterEquipotentialNets();
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}
