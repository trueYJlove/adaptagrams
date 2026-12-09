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
#include "localroute/topology_generator.h"

using namespace canvas_geometry;

using canvas_widget_detail::MakeDemoConfig;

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
  if (compilation_visual_preview_enabled_) {
    SetCompilationVisualPreviewEnabled(true);
  }
  if (simulation_visual_preview_enabled_) {
    SetSimulationVisualPreviewEnabled(true);
  }
  SyncRouterEquipotentialNets();

  route_time_ms_ = setup_ms;
  RecordRouteSample(setup_ms);
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit SelectionChanged();
  emit HierarchyChanged();
}

void CanvasWidget::ResetCanvasStateForLoad() {
  async_timer_.stop();
  minimap_refresh_timer_.stop();
  async_router_.reset();
  sync_router_.reset();
  ClearTransientInteractionState();
  minimap_cache_ = QImage();
  minimap_cache_dirty_ = true;
  selected_blocks_.clear();
  highlighted_conns_.clear();
  connected_pins_by_block_.clear();
  route_cache_.clear();
  route_cache_index_.clear();
  route_spatial_index_.Clear(256.0);
  status_counts_.fill(0);
  undo_stack_ = nullptr;
  large_auto_arrange_cmds_.clear();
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
  localroute::Config cfg = MakeDemoConfig(channel_nudging_, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  next_block_id_ = 1;
  next_conn_id_ = 1;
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
  localroute::Config cfg = MakeDemoConfig(channel_nudging_, interaction_config_);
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
  localroute::Config cfg = MakeDemoConfig(channel_nudging_, interaction_config_);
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
  localroute::Config cfg = MakeDemoConfig(channel_nudging_, interaction_config_);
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

  SyncRouterEquipotentialNets();
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

namespace {

struct PresetBlockSpec {
  localroute::Id id = 0;
  std::string type_id;
  std::string name;
  std::string param_override;
  double cx = 0.0;
  double cy = 0.0;
};

struct PresetWireSpec {
  localroute::Id id = 0;
  localroute::Id src = 0;
  localroute::Id sp = 0;
  localroute::Id dst = 0;
  localroute::Id dp = 0;
  bool is_physical = false;
  std::string signal_name;
};

void PopulatePresetGraph(
    const std::vector<PresetBlockSpec>& specs,
    const std::vector<PresetWireSpec>& wires,
    localroute::LocalOrthogonalRouter* router,
    std::vector<std::pair<localroute::Id, CanvasBlockState>>* visuals_out,
    std::vector<std::pair<localroute::Id, CanvasSignalState>>* sigs_out,
    localroute::Id* next_block_id, localroute::Id* next_conn_id) {
  const auto& reg = canvas::core::BlockRegistry::Default();
  for (const PresetBlockSpec& s : specs) {
    const canvas::core::BlockDescriptor* desc = reg.FindByTypeId(s.type_id);
    const double w = desc ? desc->default_width : 64.0;
    const double h = desc ? desc->default_height : 44.0;
    const int lp = desc ? desc->default_left_pins : 1;
    const int rp = desc ? desc->default_right_pins : 1;
    const int tp = desc ? desc->default_top_pins : 0;
    const int bp = desc ? desc->default_bottom_pins : 0;
    router->AddBlock(
        {s.id,
         {s.cx - w * 0.5, s.cy - h * 0.5, s.cx + w * 0.5, s.cy + h * 0.5},
         BuildPinsForCounts(lp, rp, tp, bp)});
    *next_block_id = std::max(*next_block_id, s.id + 1);

    CanvasBlockState vis;
    vis.type_id = s.type_id;
    vis.name = s.name;
    vis.generated_name = false;
    vis.manually_renamed = true;
    if (desc) {
      vis.kind = desc->kind;
      vis.shape = desc->shape;
      vis.domain = desc->default_domain;
      vis.main_parameter =
          s.param_override.empty() ? desc->default_main_parameter
                                   : s.param_override;
      vis.key_parameter_name = desc->key_parameter_name;
      vis.overflow_placeholder = desc->overflow_placeholder;
      vis.supports_inline_value = desc->supports_inline_value;
      for (localroute::Id ps_pin : desc->default_physical_signal_pin_ids) {
        vis.physical_signal_pins[ps_pin] = true;
      }
    } else {
      vis.main_parameter = s.param_override;
    }
    visuals_out->emplace_back(s.id, std::move(vis));
  }
  for (const PresetWireSpec& w : wires) {
    router->AddConnector({w.id, w.src, w.sp, w.dst, w.dp});
    *next_conn_id = std::max(*next_conn_id, w.id + 1);
    CanvasSignalState sig;
    if (w.is_physical) {
      sig.type = SignalType::kPhysical;
      sig.domain = PhysicalDomain::kElectrical;
      sig.sample_time = "Cont";
    }
    if (!w.signal_name.empty()) {
      sig.name = w.signal_name;
      sig.visible_name = true;
    }
    sigs_out->emplace_back(w.id, std::move(sig));
  }
}

std::vector<PresetBlockSpec> BoostPowerStageScrambledSpecs() {
  return {
      {1, "builtin.electrical.current_sensor", "A", "A", 430.0, 310.0},
      {2, "builtin.electrical.inductor", "L", "L", 140.0, 220.0},
      {3, "builtin.physical.resistor", "R_s", "R_s", 560.0, 120.0},
      {4, "builtin.electrical.diode", "D", "D", 240.0, 60.0},
      {5, "builtin.electrical.controlled_voltage_source", "V_in_src", "",
       590.0, 340.0},
      {6, "builtin.electrical.voltage_sensor", "V_in", "V", 80.0, 410.0},
      {7, "builtin.electrical.igbt_switch", "IGBT", "", 330.0, 170.0},
      {8, "builtin.electrical.voltage_sensor", "V_out", "V", 640.0, 440.0},
      {9, "builtin.electrical.capacitor", "C", "C", 490.0, 360.0},
      {10, "builtin.electrical.load_resistor", "R_load", "R_load", 210.0,
       220.0},
  };
}

std::vector<PresetWireSpec> BoostPowerStageWires() {
  return {
      {1, 5, 300, 1, 100, true, ""},
      {2, 6, 300, 1, 100, true, ""},
      {3, 1, 200, 2, 100, true, ""},
      {4, 2, 200, 3, 100, true, ""},
      {5, 3, 200, 4, 100, true, ""},
      {6, 3, 200, 7, 300, true, ""},
      {7, 4, 200, 8, 300, true, ""},
      {8, 4, 200, 9, 300, true, ""},
      {9, 4, 200, 10, 300, true, ""},
      {10, 5, 400, 6, 400, true, ""},
      {11, 6, 400, 7, 400, true, ""},
      {12, 7, 400, 8, 400, true, ""},
      {13, 8, 400, 9, 400, true, ""},
      {14, 9, 400, 10, 400, true, ""},
  };
}

}  // namespace

void CanvasWidget::LoadPresetBoostConverter() {
  ResetCanvasStateForLoad();
  localroute::Config cfg = MakeDemoConfig(channel_nudging_, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  next_block_id_ = 1;
  next_conn_id_ = 1;

  std::vector<PresetBlockSpec> specs = BoostPowerStageScrambledSpecs();
  specs.push_back({12, "builtin.sources.step", "Step", "", 30.0, 120.0});
  specs.push_back({13, "builtin.sources.pulse", "Pulse", "", 270.0, 430.0});

  std::vector<PresetWireSpec> wires = BoostPowerStageWires();
  wires.push_back({15, 12, 200, 5, 100, false, ""});
  wires.push_back({16, 13, 200, 7, 100, false, ""});

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, wires, &initial, &visuals, &sigs, &next_block_id_,
                      &next_conn_id_);

  InstallInitialRouter(std::move(initial));
  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  SyncRouterEquipotentialNets();
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetBoostClosedLoop() {
  ResetCanvasStateForLoad();
  localroute::Config cfg = MakeDemoConfig(channel_nudging_, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  next_block_id_ = 1;
  next_conn_id_ = 1;

  std::vector<PresetBlockSpec> specs = BoostPowerStageScrambledSpecs();
  specs.push_back({12, "builtin.sources.step", "Step", "", 30.0, 120.0});
  specs.push_back({13, "builtin.sources.constant", "V_ref", "24", 110.0, 520.0});
  specs.push_back({14, "builtin.math.sum_circle", "Sum", "+-", 600.0, 500.0});
  specs.push_back({15, "builtin.math.gain", "PI", "K_pi", 260.0, 560.0});
  specs.push_back({16, "builtin.basic.block", "PWM", "PWM", 430.0, 490.0});

  std::vector<PresetWireSpec> wires = BoostPowerStageWires();
  wires.push_back({15, 12, 200, 5, 100, false, ""});
  wires.push_back({16, 13, 200, 14, 100, false, ""});
  wires.push_back({17, 8, 200, 14, 101, false, "V_fb"});
  wires.push_back({18, 14, 200, 15, 100, false, ""});
  wires.push_back({19, 15, 200, 16, 100, false, ""});
  wires.push_back({20, 16, 200, 7, 100, false, "Gate"});

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, wires, &initial, &visuals, &sigs, &next_block_id_,
                      &next_conn_id_);

  InstallInitialRouter(std::move(initial));
  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  SyncRouterEquipotentialNets();
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetThreePhaseAndIsolation() {
  ResetCanvasStateForLoad();
  localroute::Config cfg = MakeDemoConfig(channel_nudging_, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  next_block_id_ = 1;
  next_conn_id_ = 1;

  const std::vector<PresetBlockSpec> specs = {
      {1, "builtin.electrical.three_phase_source", "Three-Phase Source", "3~",
       420.0, 80.0},
      {2, "builtin.electrical.three_phase_load", "Three-Phase Load", "3~ Load",
       110.0, 210.0},
      {3, "builtin.electrical.dc_voltage_source", "V_pri", "400 V", 640.0,
       290.0},
      {4, "builtin.physical.resistor", "R_pri", "2 Ohm", 240.0, 360.0},
      {5, "builtin.electrical.ground", "GND_pri", "", 520.0, 410.0},
      {6, "builtin.electrical.transformer", "T1", "1:2", 380.0, 250.0},
      {7, "builtin.electrical.diode", "D_sec", "D", 120.0, 420.0},
      {8, "builtin.electrical.capacitor", "C_sec", "C", 720.0, 120.0},
      {9, "builtin.electrical.load_resistor", "R_sec", "R_load", 560.0, 80.0},
      {10, "builtin.electrical.ground", "GND_sec", "", 760.0, 380.0},
  };

  const std::vector<PresetWireSpec> wires = {
      {1, 1, 200, 2, 100, true, "Phase A"},
      {2, 1, 201, 2, 101, true, "Phase B"},
      {3, 1, 202, 2, 102, true, "Phase C"},
      {4, 3, 300, 4, 100, true, ""},
      {5, 4, 200, 6, 100, true, ""},
      {6, 3, 400, 6, 101, true, ""},
      {7, 3, 400, 5, 300, true, ""},
      {8, 6, 200, 7, 100, true, ""},
      {9, 7, 200, 8, 300, true, ""},
      {10, 7, 200, 9, 300, true, ""},
      {11, 6, 201, 10, 300, true, ""},
      {12, 8, 400, 10, 300, true, ""},
      {13, 9, 400, 10, 300, true, ""},
  };

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, wires, &initial, &visuals, &sigs, &next_block_id_,
                      &next_conn_id_);

  InstallInitialRouter(std::move(initial));
  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  SyncRouterEquipotentialNets();
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetIeee9BusWithFault() {
  ResetCanvasStateForLoad();
  localroute::Config cfg = MakeDemoConfig(channel_nudging_, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  next_block_id_ = 1;
  next_conn_id_ = 1;

  // Scrambled initial positions for IEEE 9-Bus + Bus4 3-phase fault branch.
  const std::vector<PresetBlockSpec> specs = {
      {1, "builtin.power.busbar", "Bus1", "", 480.0, 440.0},
      {2, "builtin.power.busbar", "Bus2", "", 90.0, 110.0},
      {3, "builtin.power.busbar", "Bus3", "", 690.0, 150.0},
      {4, "builtin.power.busbar", "Bus4", "", 370.0, 290.0},
      {5, "builtin.power.busbar", "Bus5", "", 150.0, 340.0},
      {6, "builtin.power.busbar", "Bus6", "", 600.0, 390.0},
      {7, "builtin.power.busbar", "Bus7", "", 220.0, 200.0},
      {8, "builtin.power.busbar", "Bus8", "", 440.0, 90.0},
      {9, "builtin.power.busbar", "Bus9", "", 560.0, 210.0},
      {10, "builtin.power.sync_generator", "SM_1", "SG", 610.0, 500.0},
      {11, "builtin.power.sync_generator", "SM_2", "SG", 50.0, 260.0},
      {12, "builtin.power.sync_generator", "SM_3", "SG", 760.0, 290.0},
      {13, "builtin.power.two_winding_xfmr", "T1", "", 420.0, 360.0},
      {14, "builtin.power.two_winding_xfmr", "T2", "", 150.0, 170.0},
      {15, "builtin.power.two_winding_xfmr", "T3", "", 620.0, 120.0},
      {16, "builtin.power.load", "Load_1", "", 70.0, 440.0},
      {17, "builtin.power.load", "Load_2", "", 710.0, 450.0},
      {18, "builtin.power.load", "Load_3", "", 380.0, 160.0},
      {19, "builtin.power.transmission_line", "Line4_5", "", 260.0, 390.0},
      {20, "builtin.power.transmission_line", "Line4_6", "", 510.0, 330.0},
      {21, "builtin.power.transmission_line", "Line5_7", "", 120.0, 250.0},
      {22, "builtin.power.transmission_line", "Line6_9", "", 650.0, 280.0},
      {23, "builtin.power.transmission_line", "Line7_8", "", 310.0, 110.0},
      {24, "builtin.power.transmission_line", "Line8_9", "", 500.0, 140.0},
      {25, "builtin.power.circuit_breaker", "Fault_A", "", 240.0, 470.0},
      {26, "builtin.power.circuit_breaker", "Fault_B", "", 310.0, 500.0},
      {27, "builtin.power.circuit_breaker", "Fault_C", "", 380.0, 470.0},
      {28, "builtin.electrical.load_resistor", "R", "R_f", 290.0, 560.0},
      {29, "builtin.electrical.ground", "GND", "", 400.0, 580.0},
  };

  const std::vector<PresetWireSpec> wires = {
      {1, 10, 200, 1, 1000, true, ""},
      {2, 1, 1001, 13, 100, true, ""},
      {3, 13, 200, 4, 1000, true, ""},
      {4, 11, 200, 2, 1000, true, ""},
      {5, 2, 1001, 14, 100, true, ""},
      {6, 14, 200, 7, 1000, true, ""},
      {7, 12, 200, 3, 1000, true, ""},
      {8, 3, 1001, 15, 100, true, ""},
      {9, 15, 200, 9, 1000, true, ""},
      {10, 4, 1001, 19, 100, true, ""},
      {11, 19, 200, 5, 1000, true, ""},
      {12, 4, 1002, 20, 100, true, ""},
      {13, 20, 200, 6, 1000, true, ""},
      {14, 5, 1001, 16, 300, true, ""},
      {15, 6, 1001, 17, 300, true, ""},
      {16, 5, 1002, 21, 100, true, ""},
      {17, 21, 200, 7, 1001, true, ""},
      {18, 6, 1002, 22, 100, true, ""},
      {19, 22, 200, 9, 1001, true, ""},
      {20, 7, 1002, 23, 100, true, ""},
      {21, 23, 200, 8, 1000, true, ""},
      {22, 8, 1001, 18, 300, true, ""},
      {23, 8, 1002, 24, 100, true, ""},
      {24, 24, 200, 9, 1002, true, ""},
      {25, 4, 1003, 25, 100, true, "Phase A"},
      {26, 4, 1004, 26, 100, true, "Phase B"},
      {27, 4, 1005, 27, 100, true, "Phase C"},
      {28, 25, 200, 28, 300, true, "Phase A"},
      {29, 26, 200, 28, 300, true, "Phase B"},
      {30, 27, 200, 28, 300, true, "Phase C"},
      {31, 28, 400, 29, 300, true, ""},
  };

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, {}, &initial, &visuals, &sigs, &next_block_id_,
                      &next_conn_id_);

  // Populate busbar dynamic pins BEFORE adding connectors.
  std::unordered_map<localroute::Id, int> bus_pin_counts;
  for (const PresetWireSpec& w : wires) {
    if (w.src >= 1 && w.src <= 9) ++bus_pin_counts[w.src];
    if (w.dst >= 1 && w.dst <= 9) ++bus_pin_counts[w.dst];
  }
  for (localroute::Id bid = 1; bid <= 9; ++bid) {
    const int cnt = bus_pin_counts[bid];
    localroute::Block blk = initial.block(bid);
    blk.pins.clear();
    for (int i = 0; i < cnt; ++i) {
      const double frac = (cnt == 1) ? 0.5 : (0.15 + 0.70 * i / (cnt - 1));
      const bool top_side = (i % 2 == 0);
      blk.pins.push_back({static_cast<localroute::Id>(1000 + i), frac,
                          top_side ? 0.0 : 1.0,
                          top_side ? localroute::kUp : localroute::kDown});
    }
    initial.UpdateBlockPins(bid, blk.rect, std::move(blk.pins));
  }
  for (const PresetWireSpec& w : wires) {
    initial.AddConnector({w.id, w.src, w.sp, w.dst, w.dp});
    next_conn_id_ = std::max(next_conn_id_, w.id + 1);
    CanvasSignalState sig;
    if (w.is_physical) {
      sig.type = SignalType::kPhysical;
      sig.domain = PhysicalDomain::kElectrical;
      sig.sample_time = "Cont";
    }
    if (!w.signal_name.empty()) {
      sig.name = w.signal_name;
      sig.visible_name = true;
    }
    sigs.emplace_back(w.id, std::move(sig));
  }
  for (auto& kv : visuals) {
    if (kv.first >= 4 && kv.first <= 9) {
      kv.second.voltage_level_kv = 230.0;
    } else if (kv.first == 1) {
      kv.second.voltage_level_kv = 16.5;
    } else if (kv.first == 2) {
      kv.second.voltage_level_kv = 18.0;
    } else if (kv.first == 3) {
      kv.second.voltage_level_kv = 13.8;
    }
  }

  InstallInitialRouter(std::move(initial));
  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  SyncRouterEquipotentialNets();
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetSubstation32Bay() {
  ResetCanvasStateForLoad();
  localroute::Config cfg = MakeDemoConfig(channel_nudging_, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  next_block_id_ = 1;
  next_conn_id_ = 1;

  // Scrambled initial layout for 500 kV 3/2 breaker-and-a-half substation:
  // two main busbars (Bus_I, Bus_II) + 3 complete 3-breaker bays with
  // middle T-tap transmission line/load and transformer/generator feeders.
  const std::vector<PresetBlockSpec> specs = {
      {1, "builtin.power.busbar", "Bus_I", "", 240.0, 90.0},
      {2, "builtin.power.busbar", "Bus_II", "", 400.0, 440.0},
      {11, "builtin.power.circuit_breaker", "CB11", "", 70.0, 175.0},
      {12, "builtin.power.circuit_breaker", "CB12", "", 135.0, 265.0},
      {13, "builtin.power.circuit_breaker", "CB13", "", 95.0, 355.0},
      {14, "builtin.power.circuit_breaker", "CB21", "", 295.0, 195.0},
      {15, "builtin.power.circuit_breaker", "CB22", "", 350.0, 290.0},
      {16, "builtin.power.circuit_breaker", "CB23", "", 310.0, 375.0},
      {17, "builtin.power.circuit_breaker", "CB31", "", 525.0, 165.0},
      {18, "builtin.power.circuit_breaker", "CB32", "", 580.0, 265.0},
      {19, "builtin.power.circuit_breaker", "CB33", "", 535.0, 365.0},
      {31, "builtin.power.transmission_line", "Line_1", "", 195.0, 205.0},
      {41, "builtin.power.load", "Load_1", "", 265.0, 185.0},
      {32, "builtin.power.two_winding_xfmr", "Xfmr_1", "", 205.0, 325.0},
      {42, "builtin.power.sync_generator", "SG_1", "SG", 265.0, 355.0},
      {33, "builtin.power.transmission_line", "Line_2", "", 425.0, 215.0},
      {43, "builtin.power.load", "Load_2", "", 495.0, 205.0},
      {34, "builtin.power.two_winding_xfmr", "Xfmr_2", "", 425.0, 335.0},
      {44, "builtin.power.sync_generator", "SG_2", "SG", 495.0, 360.0},
      {35, "builtin.power.transmission_line", "Line_3", "", 655.0, 200.0},
      {45, "builtin.power.load", "Load_3", "", 735.0, 185.0},
      {36, "builtin.power.two_winding_xfmr", "Xfmr_3", "", 655.0, 335.0},
      {46, "builtin.power.sync_generator", "SG_3", "SG", 735.0, 355.0},
  };

  const std::vector<PresetWireSpec> wires = {
      {1, 1, 1000, 11, 100, true, ""},
      {2, 11, 200, 12, 100, true, ""},
      {3, 12, 200, 13, 100, true, ""},
      {4, 13, 200, 2, 1000, true, ""},
      {5, 11, 200, 31, 100, true, ""},
      {6, 31, 200, 41, 300, true, ""},
      {7, 12, 200, 32, 100, true, ""},
      {8, 32, 200, 42, 200, true, ""},
      {9, 1, 1001, 14, 100, true, ""},
      {10, 14, 200, 15, 100, true, ""},
      {11, 15, 200, 16, 100, true, ""},
      {12, 16, 200, 2, 1001, true, ""},
      {13, 14, 200, 33, 100, true, ""},
      {14, 33, 200, 43, 300, true, ""},
      {15, 15, 200, 34, 100, true, ""},
      {16, 34, 200, 44, 200, true, ""},
      {17, 1, 1002, 17, 100, true, ""},
      {18, 17, 200, 18, 100, true, ""},
      {19, 18, 200, 19, 100, true, ""},
      {20, 19, 200, 2, 1002, true, ""},
      {21, 17, 200, 35, 100, true, ""},
      {22, 35, 200, 45, 300, true, ""},
      {23, 18, 200, 36, 100, true, ""},
      {24, 36, 200, 46, 200, true, ""},
  };

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, {}, &initial, &visuals, &sigs, &next_block_id_,
                      &next_conn_id_);

  for (localroute::Id bid : {localroute::Id{1}, localroute::Id{2}}) {
    localroute::Block blk = initial.block(bid);
    blk.pins.clear();
    const bool is_top = (bid == 1);
    for (int i = 0; i < 3; ++i) {
      const double frac = 0.20 + 0.30 * static_cast<double>(i);
      blk.pins.push_back({static_cast<localroute::Id>(1000 + i), frac,
                          is_top ? 1.0 : 0.0,
                          is_top ? localroute::kDown : localroute::kUp});
    }
    initial.UpdateBlockPins(bid, blk.rect, std::move(blk.pins));
  }
  for (const PresetWireSpec& w : wires) {
    initial.AddConnector({w.id, w.src, w.sp, w.dst, w.dp});
    next_conn_id_ = std::max(next_conn_id_, w.id + 1);
    CanvasSignalState sig;
    if (w.is_physical) {
      sig.type = SignalType::kPhysical;
      sig.domain = PhysicalDomain::kElectrical;
      sig.sample_time = "Cont";
    }
    sigs.emplace_back(w.id, std::move(sig));
  }
  for (auto& kv : visuals) {
    if (kv.first == 1 || kv.first == 2) {
      kv.second.voltage_level_kv = 500.0;
      kv.second.substation_group_id = 1;
    } else if (kv.first == 42 || kv.first == 44 || kv.first == 46) {
      kv.second.voltage_level_kv = 20.0;
    } else {
      kv.second.voltage_level_kv = 500.0;
    }
  }

  InstallInitialRouter(std::move(initial));
  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  SyncRouterEquipotentialNets();
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetDoubleBusbarWithCoupler() {
  ResetCanvasStateForLoad();
  localroute::Config cfg = MakeDemoConfig(channel_nudging_, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  next_block_id_ = 1;
  next_conn_id_ = 1;

  // Scrambled initial layout for 220 kV Double-Busbar + Bus Coupler substation:
  // two main busbars (Bus_I, Bus_II) + centered coupler bay + 2 feeder bays +
  // direct top/bottom PTs on the main busbars.
  const std::vector<PresetBlockSpec> specs = {
      {1, "builtin.power.busbar", "Bus_I", "", 300.0, 120.0},
      {2, "builtin.power.busbar", "Bus_II", "", 220.0, 380.0},
      {11, "builtin.power.circuit_breaker", "Disc1a", "", 80.0, 180.0},
      {12, "builtin.power.circuit_breaker", "CB1", "", 110.0, 250.0},
      {13, "builtin.power.circuit_breaker", "Disc1b", "", 90.0, 320.0},
      {31, "builtin.power.transmission_line", "Line_1", "", 180.0, 250.0},
      {41, "builtin.power.load", "Load_1", "", 250.0, 250.0},
      {21, "builtin.power.circuit_breaker", "CB_Coupler", "", 520.0, 240.0},
      {14, "builtin.power.circuit_breaker", "Disc2a", "", 340.0, 170.0},
      {15, "builtin.power.circuit_breaker", "CB2", "", 360.0, 260.0},
      {16, "builtin.power.circuit_breaker", "Disc2b", "", 330.0, 330.0},
      {32, "builtin.power.transmission_line", "Line_2", "", 430.0, 260.0},
      {42, "builtin.power.load", "Load_2", "", 490.0, 260.0},
      {51, "builtin.electrical.voltage_sensor", "PT_1", "PT", 160.0, 50.0},
      {52, "builtin.electrical.voltage_sensor", "PT_2", "PT", 420.0, 440.0},
  };

  const std::vector<PresetWireSpec> wires = {
      {1, 1, 1000, 11, 100, true, ""},
      {2, 11, 200, 12, 100, true, ""},
      {3, 12, 200, 13, 100, true, ""},
      {4, 13, 200, 2, 1000, true, ""},
      {5, 12, 300, 31, 100, true, ""},
      {6, 31, 200, 41, 300, true, ""},
      {7, 1, 1001, 21, 100, true, ""},
      {8, 21, 200, 2, 1001, true, ""},
      {9, 1, 1002, 14, 100, true, ""},
      {10, 14, 200, 15, 100, true, ""},
      {11, 15, 200, 16, 100, true, ""},
      {12, 16, 200, 2, 1002, true, ""},
      {13, 15, 300, 32, 100, true, ""},
      {14, 32, 200, 42, 300, true, ""},
      {15, 1, 1003, 51, 300, true, ""},
      {16, 2, 1003, 52, 300, true, ""},
  };

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, {}, &initial, &visuals, &sigs, &next_block_id_,
                      &next_conn_id_);

  for (localroute::Id bid : {localroute::Id{1}, localroute::Id{2}}) {
    localroute::Block blk = initial.block(bid);
    blk.pins.clear();
    const bool is_top = (bid == 1);
    for (int i = 0; i < 4; ++i) {
      const double frac = 0.15 + 0.23 * static_cast<double>(i);
      const bool outer_pt = (i == 3);
      const double py = (is_top != outer_pt) ? 1.0 : 0.0;
      const unsigned pdir =
          (is_top != outer_pt) ? localroute::kDown : localroute::kUp;
      blk.pins.push_back(
          {static_cast<localroute::Id>(1000 + i), frac, py, pdir});
    }
    initial.UpdateBlockPins(bid, blk.rect, std::move(blk.pins));
  }
  for (localroute::Id tap_cb : {localroute::Id{12}, localroute::Id{15}}) {
    localroute::Block blk = initial.block(tap_cb);
    blk.pins.push_back({300, 0.5, 0.0, localroute::kUp});
    initial.UpdateBlockPins(tap_cb, blk.rect, std::move(blk.pins));
  }

  for (const PresetWireSpec& w : wires) {
    initial.AddConnector({w.id, w.src, w.sp, w.dst, w.dp});
    next_conn_id_ = std::max(next_conn_id_, w.id + 1);
    CanvasSignalState sig;
    if (w.is_physical) {
      sig.type = SignalType::kPhysical;
      sig.domain = PhysicalDomain::kElectrical;
      sig.sample_time = "Cont";
    }
    sigs.emplace_back(w.id, std::move(sig));
  }
  for (auto& kv : visuals) {
    if (kv.first == 1 || kv.first == 2) {
      kv.second.voltage_level_kv = 220.0;
      kv.second.substation_group_id = 1;
    } else {
      kv.second.voltage_level_kv = 220.0;
    }
  }

  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  InstallInitialRouter(std::move(initial));
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetPowerGridHybridControl() {
  ResetCanvasStateForLoad();
  localroute::Config cfg = MakeDemoConfig(channel_nudging_, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  next_block_id_ = 1;
  next_conn_id_ = 1;

  // Scrambled initial layout: interleave 4-busbar 220 kV transmission ring,
  // SG1/SG2/CB1, multi-block Exciter AVR + Governor + Relay Protection closed
  // loops, and open-loop V_Ref setpoint so Arrange performs non-trivial layering.
  const std::vector<PresetBlockSpec> specs = {
      {100, "builtin.math.sum_circle", "AVR_Sum", "+-", 80.0, 50.0},
      {101, "builtin.math.gain", "AVR_PID", "K_avr", 230.0, 55.0},
      {102, "builtin.basic.block", "Field_Exc", "", 370.0, 45.0},
      {103, "builtin.basic.block", "Gov_Filter", "", 115.0, 145.0},
      {104, "builtin.math.gain", "Gov_Actuator", "K_gov", 275.0, 140.0},
      {110, "builtin.basic.block", "OC_Relay", "", 470.0, 115.0},
      {111, "builtin.discrete.unit_delay", "Trip_Logic", "", 585.0, 130.0},
      {1, "builtin.power.busbar", "Bus1", "", 130.0, 265.0},
      {2, "builtin.power.busbar", "Bus2", "", 390.0, 240.0},
      {3, "builtin.power.busbar", "Bus3", "", 395.0, 405.0},
      {4, "builtin.power.busbar", "Bus4", "", 125.0, 415.0},
      {10, "builtin.power.sync_generator", "SG_1", "SG", 25.0, 325.0},
      {11, "builtin.power.sync_generator", "SG_2", "SG", 520.0, 395.0},
      {12, "builtin.power.circuit_breaker", "CB_1", "CB", 265.0, 290.0},
      {120, "builtin.sources.constant", "V_Ref", "1.0", 640.0, 315.0},
  };

  const std::vector<PresetWireSpec> wires = {
      // Physical grid ring + generators.
      {1, 1, 1001, 12, 100, true, ""},
      {2, 12, 200, 2, 1000, true, ""},
      {3, 2, 1001, 3, 1000, true, ""},
      {4, 3, 1001, 4, 1000, true, ""},
      {5, 4, 1001, 1, 1000, true, ""},
      {6, 10, 200, 1, 1002, true, ""},
      {7, 11, 200, 3, 1002, true, ""},
      // Exciter AVR closed loop.
      {8, 10, 2001, 100, 100, false, "Vt"},
      {9, 100, 200, 101, 100, false, ""},
      {10, 101, 200, 102, 100, false, ""},
      {11, 102, 200, 10, 2002, false, "Vf"},
      // Governor closed loop.
      {12, 10, 2003, 103, 100, false, "w_err"},
      {13, 103, 200, 104, 100, false, ""},
      {18, 104, 200, 10, 2004, false, "P_m"},
      // Relay protection closed loop on CB_1.
      {14, 12, 2002, 110, 100, false, "I_fault"},
      {15, 110, 200, 111, 100, false, ""},
      {16, 111, 200, 12, 2001, false, "Trip"},
      // Open-loop excitation setpoint on SG_2.
      {17, 120, 200, 11, 2001, false, "V_ref"},
  };

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, {}, &initial, &visuals, &sigs, &next_block_id_,
                      &next_conn_id_);

  for (localroute::Id bid :
       {localroute::Id{1}, localroute::Id{2}, localroute::Id{3},
        localroute::Id{4}}) {
    localroute::Block blk = initial.block(bid);
    blk.pins = {
        {1000, 0.2, 0.0, localroute::kUp},
        {1001, 0.8, 1.0, localroute::kDown},
        {1002, 0.5, 0.0, localroute::kUp},
    };
    initial.UpdateBlockPins(bid, blk.rect, std::move(blk.pins));
  }
  {
    localroute::Block sg1 = initial.block(10);
    sg1.pins = {{200, 0.5, 1.0, localroute::kDown},
                {2001, 0.0, 0.3, localroute::kLeft},
                {2002, 0.0, 0.7, localroute::kLeft},
                {2003, 1.0, 0.25, localroute::kRight},
                {2004, 1.0, 0.75, localroute::kRight}};
    initial.UpdateBlockPins(10, sg1.rect, std::move(sg1.pins));

    localroute::Block sg2 = initial.block(11);
    sg2.pins = {{200, 0.0, 0.5, localroute::kLeft},
                {2001, 1.0, 0.5, localroute::kRight}};
    initial.UpdateBlockPins(11, sg2.rect, std::move(sg2.pins));

    localroute::Block cb1 = initial.block(12);
    cb1.pins = {{100, 0.0, 0.5, localroute::kLeft},
                {200, 1.0, 0.5, localroute::kRight},
                {2001, 0.5, 1.0, localroute::kDown},
                {2002, 0.5, 0.0, localroute::kUp}};
    initial.UpdateBlockPins(12, cb1.rect, std::move(cb1.pins));
  }

  for (const PresetWireSpec& w : wires) {
    initial.AddConnector({w.id, w.src, w.sp, w.dst, w.dp});
    next_conn_id_ = std::max(next_conn_id_, w.id + 1);
    CanvasSignalState sig;
    if (w.is_physical) {
      sig.type = SignalType::kPhysical;
      sig.domain = PhysicalDomain::kElectrical;
      sig.sample_time = "Cont";
    } else {
      sig.type = SignalType::kScalar;
      sig.domain = PhysicalDomain::kNone;
      sig.sample_time = "D1";
    }
    if (!w.signal_name.empty()) {
      sig.name = w.signal_name;
      sig.visible_name = true;
    }
    sigs.emplace_back(w.id, std::move(sig));
  }

  for (auto& kv : visuals) {
    if (kv.first >= 1 && kv.first <= 4) {
      kv.second.voltage_level_kv = 220.0;
    } else if (kv.first == 10) {
      kv.second.voltage_level_kv = 220.0;
      kv.second.physical_signal_pins = {
          {2001, true}, {2002, true}, {2003, true}, {2004, true}};
    } else if (kv.first == 11) {
      kv.second.voltage_level_kv = 220.0;
      kv.second.physical_signal_pins = {{2001, true}};
    } else if (kv.first == 12) {
      kv.second.voltage_level_kv = 220.0;
      kv.second.physical_signal_pins = {{2001, true}, {2002, true}};
    }
  }

  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  InstallInitialRouter(std::move(initial));
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetProvincialGrid3000() {
  ResetCanvasStateForLoad();
  constexpr unsigned kSubs = 150;
  constexpr unsigned kBlocks = kSubs * 20u;
  constexpr unsigned kTier500 = kSubs / 5u;         // 30
  constexpr unsigned kTier220 = (kSubs * 3u) / 5u;  // 90 (60 of 220kV)
  constexpr unsigned kCols = 15;
  bool auto_switched_async = false;
#ifndef NDEBUG
  if (mode_ == RouteMode::kSync) {
    mode_ = RouteMode::kAsync;
    auto_switched_async = true;
  }
#endif

  localroute::Config cfg = MakeDemoConfig(channel_nudging_, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  next_block_id_ = kBlocks + 1;
  next_conn_id_ = 1;

  struct InterLink {
    unsigned dst_sub = 0;
    bool src_is_bus_b = false;
    bool dst_is_bus_b = false;
    bool is_xfmr = false;
  };
  std::vector<std::vector<InterLink>> out_links(kSubs);
  auto push_link = [&](unsigned src_sub, unsigned dst_sub, bool src_is_bus_b,
                       bool dst_is_bus_b, bool is_xfmr) {
    if (src_sub < kSubs && dst_sub < kSubs && out_links[src_sub].size() < 4u) {
      out_links[src_sub].push_back(
          {dst_sub, src_is_bus_b, dst_is_bus_b, is_xfmr});
    }
  };

  // 1) 500kV backbone (30 stations = 2x15): nearest-neighbor planar grid
  // (horizontal ties Bus_A->Bus_A, vertical rungs Bus_B->Bus_A).
  for (unsigned r = 0; r < 2u; ++r) {
    for (unsigned c = 0; c < kCols; ++c) {
      const unsigned s = r * kCols + c;
      if (c + 1u < kCols) {
        push_link(s, r * kCols + (c + 1u), false, false, false);
      }
      if (r == 0u) {
        push_link(s, 1u * kCols + c, true, false, false);
      } else {
        // Adjacent-tier step-down: 500kV Row 1 (Bus_B) -> 220kV Row 0 (Bus_A).
        push_link(s, kTier500 + c, true, false, true);
      }
    }
  }

  // 2) 220kV regional mesh (60 stations = 4x15, 5 regional 4x3 zones).
  for (unsigned r = 0; r < 4u; ++r) {
    for (unsigned c = 0; c < kCols; ++c) {
      const unsigned s = kTier500 + r * kCols + c;
      if ((c % 3u) < 2u && (c + 1u < kCols)) {
        push_link(s, kTier500 + r * kCols + (c + 1u), false, false, false);
      } else if ((r == 0u || r == 2u) && (c + 1u < kCols)) {
        // Sparse inter-zone ties along regional boundaries.
        push_link(s, kTier500 + r * kCols + (c + 1u), false, false, false);
      }
      if (r < 3u) {
        push_link(s, kTier500 + (r + 1u) * kCols + c, true, false, false);
      } else {
        // Adjacent-tier step-down: 220kV Row 3 (Bus_B) -> 110kV Row 0 (Bus_A).
        push_link(s, kTier220 + c, true, false, true);
      }
    }
  }

  // 3) 110kV radial / hand-in-hand ("手拉手") feeder layer (60 stations = 4x15).
  for (unsigned r = 0; r < 4u; ++r) {
    for (unsigned c = 0; c < kCols; ++c) {
      const unsigned s = kTier220 + r * kCols + c;
      if (r < 3u) {
        push_link(s, kTier220 + (r + 1u) * kCols + c, true, false, false);
      }
      if ((c + 1u < kCols) &&
          (((r % 2u) == 0u && (c % 3u) == 0u) ||
           ((r % 2u) == 1u && (c % 3u) == 1u))) {
        push_link(s, kTier220 + r * kCols + (c + 1u), false, false, false);
      }
    }
  }

  std::vector<localroute::Id> bus_a_ids(kSubs);
  std::vector<localroute::Id> bus_b_ids(kSubs);
  std::vector<localroute::Conn> all_conns;
  all_conns.reserve(kBlocks * 2u);

  localroute::Id next_cid = 1;
  auto add_wire = [&](localroute::Id a, localroute::Id ap, localroute::Id b,
                      localroute::Id bp) {
    all_conns.push_back({next_cid++, a, ap, b, bp});
  };
  auto set_vis = [&](localroute::Id id, const std::string& type_id,
                     const std::string& name, BlockKind kind, BlockShape shape,
                     double kv, localroute::Id sub_group) {
    CanvasBlockState& st = canvas_model_.EnsureBlock(id, name);
    st.type_id = type_id;
    st.name = name;
    st.kind = kind;
    st.shape = shape;
    st.domain = PhysicalDomain::kElectrical;
    st.voltage_level_kv = kv;
    st.substation_group_id = sub_group;
    st.busbar_auto_resize = (shape == BlockShape::kBusbar);
    st.z_order = canvas_model_.NextZOrder();
  };

  for (unsigned s = 0; s < kSubs; ++s) {
    const localroute::Id base = static_cast<localroute::Id>(s * 20u + 1u);
    double kv = 110.0;
    localroute::Id group_id = 0;
    if (s < kTier500) {
      kv = 500.0;
      group_id = static_cast<localroute::Id>(500000u + s + 1u);
    } else if (s < kTier220) {
      kv = 220.0;
      group_id = static_cast<localroute::Id>(220000u + s + 1u);
    } else {
      kv = 110.0;
      group_id = static_cast<localroute::Id>(110000u + s + 1u);
    }
    // Bijectively scramble initial station slots (gcd(47, 150) == 1) with
    // bounded cell jitter so initial state clearly highlights Auto Arrange.
    const unsigned slot_s = (s * 47u + 19u) % kSubs;
    const unsigned init_row = slot_s / kCols;
    const unsigned init_col = slot_s % kCols;
    const double jx =
        static_cast<double>(static_cast<int>((s * 29u + 7u) % 37u)) - 18.0;
    const double jy =
        static_cast<double>(static_cast<int>((s * 31u + 11u) % 37u)) - 18.0;
    const double ox = static_cast<double>(init_col) * 380.0 + jx;
    const double oy = static_cast<double>(init_row) * 340.0 + jy;

    const localroute::Id b_a = base + 0;
    const localroute::Id b_b = base + 1;
    bus_a_ids[s] = b_a;
    bus_b_ids[s] = b_b;

    initial.AddBlock(
        {b_a,
         {ox + 20.0, oy + 66.0, ox + 220.0, oy + 72.0},
         {{100, 0.15, 1.0, localroute::kDown},
          {101, 0.35, 1.0, localroute::kDown},
          {102, 0.55, 1.0, localroute::kDown},
          {103, 0.75, 1.0, localroute::kDown},
          {104, 0.12, 0.0, localroute::kUp},
          {105, 0.28, 0.0, localroute::kUp},
          {106, 0.44, 0.0, localroute::kUp},
          {107, 0.60, 0.0, localroute::kUp},
          {108, 0.74, 0.0, localroute::kUp},
          {109, 0.84, 0.0, localroute::kUp},
          {110, 0.91, 0.0, localroute::kUp},
          {111, 0.97, 0.0, localroute::kUp}}});
    set_vis(b_a, "builtin.power.busbar",
            "Bus_" + std::to_string(s + 1) + "_A", BlockKind::kBusbar,
            BlockShape::kBusbar, kv, group_id);

    initial.AddBlock(
        {b_b,
         {ox + 20.0, oy + 202.0, ox + 220.0, oy + 208.0},
         {{100, 0.15, 0.0, localroute::kUp},
          {101, 0.35, 0.0, localroute::kUp},
          {102, 0.55, 0.0, localroute::kUp},
          {103, 0.75, 0.0, localroute::kUp},
          {104, 0.12, 1.0, localroute::kDown},
          {105, 0.28, 1.0, localroute::kDown},
          {106, 0.44, 1.0, localroute::kDown},
          {107, 0.60, 1.0, localroute::kDown},
          {108, 0.74, 1.0, localroute::kDown},
          {109, 0.84, 1.0, localroute::kDown},
          {110, 0.91, 1.0, localroute::kDown},
          {111, 0.97, 1.0, localroute::kDown}}});
    set_vis(b_b, "builtin.power.busbar",
            "Bus_" + std::to_string(s + 1) + "_B", BlockKind::kBusbar,
            BlockShape::kBusbar, kv, group_id);

    for (unsigned i = 2; i <= 9; ++i) {
      const localroute::Id id = base + i;
      const unsigned bay = (i - 2u) / 2u;
      const unsigned tier = (i - 2u) % 2u;
      const double bx = ox + 32.0 + static_cast<double>(bay) * 48.0;
      const double by = oy + 98.0 + static_cast<double>(tier) * 52.0 +
                        ((bay % 2u == 0u) ? -6.0 : 8.0);
      initial.AddBlock(
          {id,
           {bx, by, bx + 26.0, by + 26.0},
           {{1, 0.0, 0.5, localroute::kLeft},
            {2, 1.0, 0.5, localroute::kRight}}});
      const bool is_xfmr = (i % 4 == 3);
      set_vis(id,
              is_xfmr ? "builtin.power.two_winding_xfmr"
                      : "builtin.power.circuit_breaker",
              (is_xfmr ? "T_" : "CB_") + std::to_string(s + 1) + "_" +
                  std::to_string(i),
              BlockKind::kPhysicalComponent, BlockShape::kStandardRect, kv,
              group_id);
    }
    add_wire(b_a, 100, base + 2, 1);
    add_wire(base + 2, 2, base + 3, 1);
    add_wire(base + 3, 2, b_b, 100);
    add_wire(b_a, 101, base + 4, 1);
    add_wire(base + 4, 2, base + 5, 1);
    add_wire(base + 5, 2, b_b, 101);
    add_wire(b_a, 102, base + 6, 1);
    add_wire(base + 6, 2, base + 7, 1);
    add_wire(base + 7, 2, b_b, 102);
    add_wire(b_a, 103, base + 8, 1);
    add_wire(base + 8, 2, base + 9, 1);
    add_wire(base + 9, 2, b_b, 103);

    for (unsigned i = 10; i <= 15; ++i) {
      const localroute::Id id = base + i;
      const bool on_top = (i < 13);
      const unsigned slot = on_top ? (i - 10u) : (i - 13u);
      const double fx = ox + 30.0 + static_cast<double>(slot) * 52.0 +
                        ((slot % 2u == 0u) ? -4.0 : 6.0);
      const double fy = (on_top ? (oy + 8.0) : (oy + 234.0)) +
                        ((slot % 2u == 0u) ? 4.0 : -4.0);
      const bool is_gen = (i == 10);
      initial.AddBlock(
          {id,
           {fx, fy, fx + 32.0, fy + 32.0},
           is_gen ? std::vector<localroute::Pin>{{1, 1.0, 0.5,
                                                  localroute::kRight}}
                  : std::vector<localroute::Pin>{{1, 0.5, 0.0,
                                                  localroute::kUp}}});
      set_vis(id,
              is_gen ? "builtin.power.sync_generator" : "builtin.power.load",
              (is_gen ? "SG_" : "Load_") + std::to_string(s + 1) + "_" +
                  std::to_string(i),
              BlockKind::kPhysicalComponent,
              is_gen ? BlockShape::kSumCircle : BlockShape::kStandardRect, kv,
              group_id);
      const localroute::Id pin_on_bus =
          static_cast<localroute::Id>(104 + (on_top ? (i - 10) : (i - 13)));
      add_wire(id, 1, on_top ? b_a : b_b, pin_on_bus);
    }

    int slot_link_idx[4] = {-1, -1, -1, -1};
    unsigned next_bus_a_slot = 0u;
    unsigned next_bus_b_slot = 1u;
    for (unsigned li = 0; li < out_links[s].size(); ++li) {
      if (!out_links[s][li].src_is_bus_b && next_bus_a_slot <= 2u) {
        slot_link_idx[next_bus_a_slot] = static_cast<int>(li);
        next_bus_a_slot += 2u;
      } else if (out_links[s][li].src_is_bus_b && next_bus_b_slot <= 3u) {
        slot_link_idx[next_bus_b_slot] = static_cast<int>(li);
        next_bus_b_slot += 2u;
      }
    }
    for (unsigned k = 0; k < 4u; ++k) {
      const localroute::Id id = base + 16u + k;
      const bool use_bus_a = (k % 2u == 0u);
      const localroute::Id bus_id = use_bus_a ? b_a : b_b;
      const localroute::Id bus_pin =
          static_cast<localroute::Id>(k < 2u ? 107u : 108u);
      const double ix = ox + 246.0 + static_cast<double>(k / 2u) * 56.0;
      const double iy = oy + (use_bus_a ? 36.0 : 228.0);
      if (slot_link_idx[k] >= 0) {
        const InterLink& lk =
            out_links[s][static_cast<std::size_t>(slot_link_idx[k])];
        const bool is_xfmr = lk.is_xfmr;
        initial.AddBlock(
            {id,
             {ix, iy, ix + 36.0, iy + 20.0},
             {{1, 0.0, 0.5, localroute::kLeft},
              {2, 1.0, 0.5, localroute::kRight}}});
        set_vis(id,
                is_xfmr ? "builtin.power.two_winding_xfmr"
                        : "builtin.power.transmission_line",
                (is_xfmr ? "Xfmr_" : "Line_") + std::to_string(s + 1) + "_" +
                    std::to_string(16u + k),
                BlockKind::kPhysicalComponent, BlockShape::kStandardRect, kv,
                group_id);
        add_wire(bus_id, bus_pin, id, 1);
      } else {
        // Unused interface slot becomes a local shunt load so every pin is wired.
        initial.AddBlock(
            {id,
             {ix, iy, ix + 30.0, iy + 26.0},
             {{1, 0.5, 0.0, localroute::kUp}}});
        set_vis(id, "builtin.power.load",
                "Shunt_" + std::to_string(s + 1) + "_" +
                    std::to_string(16u + k),
                BlockKind::kPhysicalComponent, BlockShape::kStandardRect, kv,
                group_id);
        add_wire(id, 1, bus_id, bus_pin);
      }
    }
  }

  std::vector<unsigned> in_bus_a_cnt(kSubs, 0u);
  std::vector<unsigned> in_bus_b_cnt(kSubs, 0u);
  for (unsigned s = 0; s < kSubs; ++s) {
    const localroute::Id base = static_cast<localroute::Id>(s * 20u + 1u);
    int slot_link_idx[4] = {-1, -1, -1, -1};
    unsigned next_bus_a_slot = 0u;
    unsigned next_bus_b_slot = 1u;
    for (unsigned li = 0; li < out_links[s].size(); ++li) {
      if (!out_links[s][li].src_is_bus_b && next_bus_a_slot <= 2u) {
        slot_link_idx[next_bus_a_slot] = static_cast<int>(li);
        next_bus_a_slot += 2u;
      } else if (out_links[s][li].src_is_bus_b && next_bus_b_slot <= 3u) {
        slot_link_idx[next_bus_b_slot] = static_cast<int>(li);
        next_bus_b_slot += 2u;
      }
    }
    for (unsigned k = 0; k < 4u; ++k) {
      if (slot_link_idx[k] < 0) continue;
      const InterLink& lk =
          out_links[s][static_cast<std::size_t>(slot_link_idx[k])];
      const localroute::Id dst_bus =
          lk.dst_is_bus_b ? bus_b_ids[lk.dst_sub] : bus_a_ids[lk.dst_sub];
      unsigned& cnt =
          lk.dst_is_bus_b ? in_bus_b_cnt[lk.dst_sub] : in_bus_a_cnt[lk.dst_sub];
      const localroute::Id dst_pin =
          static_cast<localroute::Id>(109u + (cnt % 3u));
      ++cnt;
      add_wire(base + 16u + k, 2, dst_bus, dst_pin);
    }
  }

  for (const localroute::Conn& c : all_conns) {
    initial.AddConnector(c);
    CanvasSignalState& sig = canvas_model_.EnsureSignal(c.id);
    sig.type = SignalType::kPhysical;
    sig.domain = PhysicalDomain::kElectrical;
    sig.sample_time = "Cont";
  }
  next_conn_id_ = next_cid;

  InstallInitialRouter(std::move(initial));
  RefreshWorldBounds();
  FitAll();
  update();
  emit HierarchyChanged();
  emit StatusChanged();
  if (auto_switched_async) {
    emit StatusMessageRequested(QStringLiteral(
        "Debug 构建大规模场景（>=1000 块）已自动切换为 Async 异步路由模式"));
  }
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
  SyncRouterEquipotentialNets();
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
    SyncRouterEquipotentialNets();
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
  if (hud_visible_ == visible) {
    return;
  }
  hud_visible_ = visible;
  if (!hud_visible_) {
    hud_close_hovered_ = false;
  }
  update();
  emit StatusChanged();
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
  const double pin_stub =
      std::max(0.0, interaction_config_.preferred_pin_stub_world_px);
  const double min_dst_stub =
      std::max(0.0, interaction_config_.minimum_destination_stub_world_px);
  if (sync_router_) {
    sync_router_->set_stub_lengths(pin_stub, min_dst_stub);
  }
  if (async_router_) {
    async_router_->set_stub_lengths(pin_stub, min_dst_stub);
  }
  for (auto& page : saved_pages_) {
    if (page.second && page.second->router) {
      page.second->router->set_stub_lengths(pin_stub, min_dst_stub);
    }
  }
  edge_scroll_timer_.setInterval(interaction_config_.edge_scroll_interval_ms);
  space_hold_timer_.setInterval(interaction_config_.minimap_delay_ms);
  hover_name_timer_.setInterval(
      std::max(0, interaction_config_.block_name_hover_delay_ms));
  const std::size_t max_undo_limit = std::max<std::size_t>(
      1, interaction_config_.auto_layout_max_undo_snapshots);
  while (large_auto_arrange_cmds_.size() > max_undo_limit) {
    CanvasEditCommand* oldest = large_auto_arrange_cmds_.front();
    large_auto_arrange_cmds_.pop_front();
    if (oldest) {
      oldest->PruneRoutes();
    }
  }
  InvalidateMinimapCache(false);
  SyncMinimapTogglePill();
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
  InvalidateConnectionNetCache();
  ++content_preview_version_;
  content_preview_cache_.clear();
  minimap_cache_ = QImage();
  InvalidateMinimapCache(false);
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

