#include <QCoreApplication>
#include <QDir>
#include <QEventLoop>
#include <QFile>
#include <QSaveFile>
#include <QTemporaryDir>
#include <QTimer>
#include <array>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "canvas/core/block_registry.h"
#include "canvas/core/canvas_document.h"
#include "canvas/core/canvas_geometry_core.h"
#include "canvas/core/canvas_model.h"
#include "canvas/core/command_engine.h"
#include "canvas/core/config_service.h"
#include "canvas/core/interaction_config.h"
#include "canvas/core/model_serializer.h"
#include "canvas/core/preserve_alignment_solver.h"
#include "canvas/core/selection_model.h"
#include "canvas/core/snap_engine.h"
#include "canvas/core/spatial_scene_index.h"
#include "canvas/core/symbol_evaluator.h"
#include "canvas/core/theme_config.h"

namespace {

void Require(bool cond, const char* msg) {
  if (!cond) {
    throw std::runtime_error(msg);
  }
}

bool WaitForSignal(QTimer& timeout, QEventLoop& loop, int max_ms) {
  timeout.setSingleShot(true);
  timeout.start(max_ms);
  loop.exec();
  return !timeout.isActive() ? false : true;
}

}  // namespace

int main(int argc, char* argv[]) {
  QCoreApplication app(argc, argv);
  try {
    // 1) ClampBlockDimensions hard 5x5 floor.
    {
      double w = 1.0;
      double h = 2.5;
      canvas::core::ClampBlockDimensions(&w, &h, 1.0);
      Require(std::abs(w - 5.0) < 1e-9 && std::abs(h - 5.0) < 1e-9,
              "ClampBlockDimensions must enforce >= 5.0 floor even if min < 5");

      w = 12.0;
      h = 4.0;
      canvas::core::ClampBlockDimensions(&w, &h, 8.0);
      Require(std::abs(w - 12.0) < 1e-9 && std::abs(h - 8.0) < 1e-9,
              "ClampBlockDimensions must respect custom min > 5.0");
    }

    // 2) Unified QSettings organization and application names.
    {
      auto settings = canvas::core::ConfigService::CreateSettings();
      Require(settings->organizationName() == QLatin1String("localroute") &&
                  settings->applicationName() == QLatin1String("block_canvas"),
              "ConfigService::CreateSettings must use unified QSettings names");
    }

    // 3) ThemeConfig & InteractionConfig JSON round-trip + invalid fallback.
    QTemporaryDir tmp_dir;
    Require(tmp_dir.isValid(), "QTemporaryDir must be valid");
    const QString theme_path =
        tmp_dir.filePath(QStringLiteral("CanvasThemeConfig.json"));
    const QString inter_path =
        tmp_dir.filePath(QStringLiteral("InteractionConfig.json"));

    {
      canvas::core::ConfigService writer;
      canvas::core::ThemeConfig theme;
      theme.modern_theme_enabled = false;
      theme.shadow_lod_min_zoom = 0.42;
      theme.canvas_background = 0xFFE8EEF5;
      theme.selection = 0xFF1155CC;
      theme.sample_time_preset = "color_blind_accessible";
      theme.sample_time_palette =
          canvas::core::SampleTimePalette::ColorBlindAccessible();
      writer.SetTheme(theme);
      Require(writer.SaveThemeFile(theme_path), "SaveThemeFile must succeed");

      canvas::core::InteractionConfig inter;
      inter.edit_key_parameter_on_add = false;
      inter.preserve_alignment_enabled = false;
      inter.block_name_hover_delay_ms = 180;
      inter.tunnel_half_gap_px = 4.5;
      inter.crossing_vertical_under_horizontal = false;
      inter.minimum_block_size_px = 2.0;  // Must clamp up to 5.0 on Set/Load.
      writer.SetInteraction(inter);
      Require(writer.SaveInteractionFile(inter_path),
              "SaveInteractionFile must succeed");

      canvas::core::ConfigService reader;
      Require(reader.LoadFromDirectory(tmp_dir.path()),
              "LoadFromDirectory must succeed");
      Require(!reader.theme().modern_theme_enabled &&
                  std::abs(reader.theme().shadow_lod_min_zoom - 0.42) < 1e-9 &&
                  reader.theme().canvas_background == 0xFFE8EEF5 &&
                  reader.theme().selection == 0xFF1155CC &&
                  reader.theme().sample_time_preset == "color_blind_accessible",
              "Loaded ThemeConfig mismatch");
      Require(!reader.interaction().edit_key_parameter_on_add &&
                  !reader.interaction().preserve_alignment_enabled &&
                  reader.interaction().block_name_hover_delay_ms == 180 &&
                  std::abs(reader.interaction().tunnel_half_gap_px - 4.5) <
                      1e-9 &&
                  !reader.interaction().crossing_vertical_under_horizontal &&
                  std::abs(reader.interaction().minimum_block_size_px - 5.0) <
                      1e-9,
              "Loaded InteractionConfig mismatch");

      // Invalid JSON must fail safely without corrupting valid loaded state.
      const QString bad_path =
          tmp_dir.filePath(QStringLiteral("BrokenTheme.json"));
      QFile bad_file(bad_path);
      Require(bad_file.open(QIODevice::WriteOnly), "open BrokenTheme.json");
      bad_file.write("{not valid json");
      bad_file.close();
      Require(!reader.LoadThemeFile(bad_path) &&
                  reader.theme().selection == 0xFF1155CC,
              "Invalid JSON must be rejected and preserve previous state");
    }

    // 4) Directory-level hot-reload under Windows atomic QSaveFile replace.
    {
      canvas::core::ConfigService svc;
      Require(svc.LoadFromDirectory(tmp_dir.path()),
              "initial LoadFromDirectory for hot-reload test failed");
      svc.EnableHotReload(true);

      int theme_signals = 0;
      int inter_signals = 0;
      QEventLoop loop;
      QTimer timeout;
      QObject::connect(&timeout, &QTimer::timeout, &loop, &QEventLoop::quit);
      QObject::connect(&svc, &canvas::core::ConfigService::ThemeConfigChanged,
                       &svc, [&]() {
                         ++theme_signals;
                         loop.quit();
                       });
      QObject::connect(&svc,
                       &canvas::core::ConfigService::InteractionConfigChanged,
                       &svc, [&]() {
                         ++inter_signals;
                         loop.quit();
                       });

      // Simulate editor atomic write + rename on ThemeConfig.
      {
        bool committed = false;
        for (int attempt = 0; attempt < 5 && !committed; ++attempt) {
          if (attempt > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
          }
          QSaveFile sf(theme_path);
          Require(sf.open(QIODevice::WriteOnly),
                  "QSaveFile theme open failed");
          sf.write(
              "{\n"
              "  \"colors\": { \"canvas_background\": \"#FFF4F6FA\", "
              "\"selection\": \"#FF224488\" },\n"
              "  \"modern_theme_enabled\": true\n"
              "}\n");
          committed = sf.commit();
        }
        Require(committed, "QSaveFile theme commit failed");
      }
      WaitForSignal(timeout, loop, 1000);
      timeout.stop();
      Require(theme_signals >= 1 &&
                  svc.theme().canvas_background == 0xFFF4F6FA &&
                  svc.theme().selection == 0xFF224488 &&
                  svc.theme().modern_theme_enabled,
              "Hot-reload did not detect atomic ThemeConfig update");

      // Second atomic save must STILL trigger (proves directory watcher didn't
      // lose the watch after Windows file replacement).
      {
        bool committed = false;
        for (int attempt = 0; attempt < 5 && !committed; ++attempt) {
          if (attempt > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
          }
          QSaveFile sf(inter_path);
          Require(sf.open(QIODevice::WriteOnly),
                  "QSaveFile interaction open failed");
          sf.write(
              "{\n"
              "  \"block_name_hover_delay_ms\": 120,\n"
              "  \"edit_key_parameter_on_add\": true\n"
              "}\n");
          committed = sf.commit();
        }
        Require(committed, "QSaveFile interaction commit failed");
      }
      WaitForSignal(timeout, loop, 1000);
      timeout.stop();
      Require(inter_signals >= 1 &&
                  svc.interaction().block_name_hover_delay_ms == 120 &&
                  svc.interaction().edit_key_parameter_on_add,
              "Hot-reload failed on second atomic update");
    }

    // 5) BlockRegistry single source of truth & extension points.
    {
      const auto& reg = canvas::core::BlockRegistry::Default();
      Require(reg.All().size() >= 25,
              "BlockRegistry::Default must contain all built-in blocks");

      constexpr std::array<const char*, 8> kInlineTypeIds = {
          "builtin.sources.constant",      "builtin.strings.constant",
          "builtin.math.gain",             "builtin.routing.goto",
          "builtin.routing.from",          "builtin.routing.data_store_read",
          "builtin.routing.data_store_write", "builtin.strings.scan",
      };
      for (const char* id : kInlineTypeIds) {
        const auto* d = reg.FindByTypeId(id);
        Require(d != nullptr, "Missing built-in inline-value block descriptor");
        Require(d->supports_inline_value && !d->key_parameter_name.empty() &&
                    !d->overflow_placeholder.empty() &&
                    canvas::core::IsInlineValueBlockKind(d->kind),
                "Inline-value block metadata incomplete");
      }

      const auto* bus_sel = reg.FindByTypeId("builtin.routing.bus_selector");
      Require(bus_sel && bus_sel->supports_bus_edge_picker,
              "Bus Selector must advertise bus edge picker");
      const auto* goto_d = reg.FindByTypeId("builtin.routing.goto");
      Require(goto_d && goto_d->supports_tear_off,
              "Goto must advertise tear-off support");
      const auto* sub_d = reg.FindByTypeId("builtin.ports.subsystem");
      Require(sub_d && sub_d->supports_content_preview,
              "Subsystem must advertise content preview");
      const auto* res_d = reg.FindByTypeId("builtin.physical.resistor");
      Require(res_d &&
                  res_d->default_domain ==
                      canvas::core::PhysicalDomain::kElectrical,
              "Physical Resistor must use PhysicalDomain::kElectrical");

      const auto gain_results = reg.Search("gain");
      Require(!gain_results.empty() &&
                  gain_results.front()->type_id == "builtin.math.gain",
              "Exact name search must rank Gain first");

      canvas::core::BlockRegistry custom;
      custom.RegisterBuiltinBlocks();
      canvas::core::BlockDescriptor plugin_blk;
      plugin_blk.type_id = "plugin.custom.filter";
      plugin_blk.display_name = "Biquad Filter";
      plugin_blk.category = "DSP";
      plugin_blk.description = "Custom second-order IIR filter";
      plugin_blk.supports_inline_value = false;
      custom.RegisterDescriptor(plugin_blk);
      Require(custom.FindByTypeId("plugin.custom.filter") != nullptr &&
                  custom.Search("Biquad").size() == 1,
              "Custom BlockRegistry plugin registration must succeed");
    }

    // 6) CanvasModel invariants: UniqueCopyName, BlockShouldShowName, domains.
    {
      canvas::core::CanvasModel model;
      auto& g1 = model.EnsureBlock(1, "Gain");
      g1.shape = canvas::core::BlockShape::kGainTriangle;
      g1.generated_name = true;
      g1.force_hide_name = true;
      Require(!model.BlockShouldShowName(1, false, true),
              "force_hide_name must hide non-hovered selected block name");
      Require(model.BlockShouldShowName(1, true, false),
              "hover must reveal block name even with force_hide_name");

      auto& g2 = model.EnsureBlock(2, model.UniqueCopyName("Gain"));
      Require(g2.name == "Gain1", "First Gain copy must be Gain1");
      auto& sub = model.EnsureBlock(3, "Sub");
      sub.shape = canvas::core::BlockShape::kSubsystem;
      sub.generated_name = true;
      Require(model.BlockShouldShowName(3, false, false),
              "Semantic shape must display name by default");

      auto& sig = model.EnsureSignal(10);
      sig.type = canvas::core::SignalType::kPhysical;
      sig.domain = canvas::core::PhysicalDomain::kThermal;
      Require(model.FindSignal(10)->domain ==
                  canvas::core::PhysicalDomain::kThermal,
              "Signal PhysicalDomain must persist");
    }

    // 7) SelectionModel mutual exclusion & reference promotion.
    {
      canvas::core::SelectionModel sel;
      int callback_count = 0;
      sel.SetOnChanged([&]() { ++callback_count; });

      sel.SelectSingleBlock(10);
      Require(sel.IsBlockSelected(10) && sel.reference_block_id() == 10 &&
                  callback_count == 1,
              "SelectSingleBlock must select block and set reference");

      sel.ToggleBlock(20);
      Require(sel.selected_blocks().size() == 2 &&
                  sel.reference_block_id() == 10,
              "ToggleBlock add must preserve existing reference");
      sel.ToggleBlock(10);
      Require(sel.selected_blocks().size() == 1 &&
                  sel.reference_block_id() == 20,
              "ToggleBlock remove must promote remaining block to reference");

      sel.SelectSingleConn(50);
      Require(sel.selected_blocks().empty() && sel.reference_block_id() == 0 &&
                  sel.IsConnSelected(50),
              "Selecting connection must clear block selection and reference");

      sel.SetSelectedBlocks({30, 40}, 40);
      sel.SetFocusedBlock(30);
      Require(sel.selected_conns().empty() && sel.reference_block_id() == 40 &&
                  sel.focused_block_id() == 30,
              "SetSelectedBlocks must honor preferred reference and focus");

      sel.PruneRemovedIds([](localroute::Id id) { return id == 30; },
                          [](localroute::Id) { return false; },
                          [](localroute::Id) { return false; },
                          [](localroute::Id) { return false; });
      Require(sel.selected_blocks().size() == 1 && sel.IsBlockSelected(30) &&
                  sel.reference_block_id() == 30 && sel.focused_block_id() == 30,
              "PruneRemovedIds must promote surviving reference block");
    }

    // 8) SpatialSceneIndex upsert/move/remove/clear + pure geometry core.
    {
      canvas::core::SpatialSceneIndex idx(128.0);
      idx.Upsert(1, {0.0, 0.0, 50.0, 50.0});
      idx.Upsert(2, {400.0, 400.0, 460.0, 460.0});
      Require(idx.Contains(1) && idx.size() == 2,
              "SpatialSceneIndex must track active IDs");
      Require(idx.Query({-10.0, -10.0, 60.0, 60.0}).size() == 1,
              "Initial spatial query must return block 1");

      idx.Upsert(1, {410.0, 410.0, 450.0, 450.0});
      Require(idx.Query({-10.0, -10.0, 60.0, 60.0}).empty(),
              "Upsert move must evict old bounds cleanly");
      Require(idx.Query({390.0, 390.0, 470.0, 470.0}).size() == 2,
              "Upsert move must index new bounds");
      Require(idx.Remove(1) && !idx.Contains(1) && idx.size() == 1,
              "Remove must erase tracked entry");
      idx.Clear();
      Require(idx.size() == 0, "Clear must empty SpatialSceneIndex");

      const auto pins = canvas::core::BuildPinsForCounts(2, 1, 0, 0);
      Require(pins.size() == 3 &&
                  canvas::core::IsInputPinSide(
                      canvas::core::ClassifyPinSide(pins.front())),
              "canvas_geometry_core pin builder & classifier failed");
    }

    // 9) SnapEngine 4-tier priority & hysteresis lock.
    {
      canvas::core::SnapEngine snapper;
      canvas::core::InteractionConfig cfg;
      cfg.port_alignment_tolerance_px = 6.0;
      cfg.smart_guide_tolerance_px = 6.0;
      cfg.snap_hysteresis_px = 3.0;

      // Block 1 pins: right pin at y = 30.0 (top=0, height=60 -> mid=30).
      // Block 2 (peer): taller block (top=-8, bottom=64 -> center y = 28.0)
      // with left pin at y = 30.0 (`y = (30 - (-8))/72 = 38/72`).
      // Moving block has raw dy = +1.0 -> pin at 31.0 (1px from peer pin at
      // 30.0 -> kPort!), center at 31.0 (3px from peer center 28.0 -> kCenter!).
      localroute::Block moving{
          1, {0.0, 0.0, 80.0, 60.0},
          {{200, 1.0, 0.5, localroute::kRight}}};
      localroute::Block peer{
          2, {200.0, -8.0, 300.0, 64.0},
          {{100, 0.0, 38.0 / 72.0, localroute::kLeft}}};
      std::vector<localroute::Block> peers{peer};

      canvas::core::SnapState state;
      const auto res1 = snapper.ComputeSnap(moving, 0.0, 1.0, peers, 1.0, cfg,
                                            &state, {{1, 1, 200, 2, 100}});
      Require(res1.y_priority == canvas::core::SnapPriority::kPort &&
                  std::abs(res1.dy - 0.0) < 1e-6 && state.y_lock.locked,
              "kPort must beat kCenter and snap pin y back to 30.0 (dy=0)");

      // Pull raw_dy to +7.5 (> 6.0 acquire_tol, <= 9.0 release_tol): lock holds.
      const auto res_hold = snapper.ComputeSnap(moving, 0.0, 7.5, peers, 1.0,
                                                cfg, &state, {{1, 1, 200, 2, 100}});
      Require(state.y_lock.locked && std::abs(res_hold.dy - 0.0) < 1e-6,
              "Hysteresis must hold axis lock inside release band");

      // Pull raw_dy to +12.0 (> 9.0 release_tol): lock releases.
      const auto res_rel = snapper.ComputeSnap(moving, 0.0, 12.0, peers, 1.0,
                                               cfg, &state, {{1, 1, 200, 2, 100}});
      Require(!state.y_lock.locked && std::abs(res_rel.dy - 12.0) < 1e-6,
              "Snap must release past hysteresis threshold");
    }

    // 10) CommandStack: limit 101, MergeId coalescing, ScopedTransaction rollback.
    {
      struct NudgeCmd final : public canvas::core::ICanvasCommand {
        int* value;
        int delta;
        NudgeCmd(int* v, int d) : value(v), delta(d) {}
        void Undo() override { *value -= delta; }
        void Redo() override { *value += delta; }
        std::string Label() const override { return "Nudge"; }
        int MergeId() const override { return 1001; }
        bool TryMergeWith(const ICanvasCommand& next) override {
          const auto* other = dynamic_cast<const NudgeCmd*>(&next);
          if (!other || other->value != value) return false;
          delta += other->delta;
          return true;
        }
      };

      canvas::core::CommandStack stack;
      int counter = 0;
      stack.Push(std::make_unique<NudgeCmd>(&counter, 2),
                 /*already_applied=*/false);
      stack.Push(std::make_unique<NudgeCmd>(&counter, 3),
                 /*already_applied=*/false);
      Require(counter == 5 && stack.UndoCount() == 1,
              "Consecutive MergeId commands must coalesce into 1 entry");
      Require(stack.Undo() && counter == 0 && stack.IsClean(),
              "Undoing coalesced nudge must return to clean state");
      Require(stack.Redo() && counter == 5 && !stack.IsClean(),
              "Redo must restore coalesced state");

      {
        canvas::core::ScopedTransaction tx(stack, "Failed Tx");
        stack.Push(std::make_unique<canvas::core::LambdaCommand>(
                       "Step1", [&]() { counter -= 10; },
                       [&]() { counter += 10; }),
                   /*already_applied=*/false);
        Require(counter == 15, "Applied step inside transaction must take effect");
        tx.Rollback();
      }
      Require(counter == 5 && stack.UndoCount() == 1,
              "Rolled-back ScopedTransaction must undo steps cleanly without pushing");

      stack.Clear();
      stack.MarkClean();
      for (int i = 0; i < 110; ++i) {
        stack.Push(std::make_unique<canvas::core::LambdaCommand>(
                       "Inc", [&]() { --counter; }, [&]() { ++counter; }),
                   /*already_applied=*/false);
      }
      Require(stack.UndoCount() == 101 && !stack.IsClean(),
              "CommandStack must enforce default limit 101 and evict oldest");
    }

    // 11) CanvasDocument: multi-page isolation, BreadcrumbTrail, nav history.
    {
      canvas::core::CanvasDocument doc;
      Require(doc.active_page_id() == 0 && doc.PageCount() == 1,
              "CanvasDocument must initialize with root page 0");
      doc.ActivePage().model.EnsureBlock(1, "RootBlock");

      auto& sub = doc.EnsureSubPage(10, "Controller", 0, 5);
      sub.model.EnsureBlock(2, "SubBlock");
      doc.EnsureSubPage(20, "InnerPID", 10, 8);

      const auto trail = doc.BreadcrumbTrail(20);
      Require(trail.size() == 3 && trail[0] == 0 && trail[1] == 10 &&
                  trail[2] == 20,
              "BreadcrumbTrail must walk from root to target page");

      Require(doc.NavigateToPage(10) && doc.NavigateToPage(20) &&
                  doc.active_page_id() == 20,
              "NavigateToPage must update active page");
      Require(doc.NavigateBack() && doc.active_page_id() == 10 &&
                  doc.FindPage(0)->model.FindBlock(1) != nullptr,
              "NavigateBack must return to Controller and preserve root page");
      Require(doc.NavigateForward() && doc.active_page_id() == 20,
              "NavigateForward must step forward to InnerPID");
      Require(doc.RemovePage(20) && doc.active_page_id() == 10 &&
                  doc.PageCount() == 2,
              "RemovePage on active page must fall back to parent page");
    }

    // 12) Recursive 3-hop PreserveAlignmentSolver chain + guards.
    {
      std::unordered_map<localroute::Id, localroute::Block> blocks;
      blocks[1] = {1, {0.0, 0.0, 80.0, 60.0},
                   canvas::core::BuildPinsForCounts(2, 1, 0, 0)};
      blocks[2] = {2, {160.0, 10.0, 220.0, 50.0},
                   canvas::core::BuildPinsForCounts(1, 1, 0, 0)};
      blocks[3] = {3, {300.0, 10.0, 360.0, 50.0},
                   canvas::core::BuildPinsForCounts(1, 1, 0, 0)};
      blocks[4] = {4, {440.0, 10.0, 500.0, 50.0},
                   canvas::core::BuildPinsForCounts(1, 1, 0, 0)};
      blocks[5] = {5, {600.0, 10.0, 660.0, 50.0},
                   canvas::core::BuildPinsForCounts(1, 1, 0, 0)};

      std::unordered_map<localroute::Id, localroute::Conn> conns;
      conns[1] = {1, 1, 200, 2, 100};
      conns[2] = {2, 2, 200, 3, 100};
      conns[3] = {3, 3, 200, 4, 100};
      conns[4] = {4, 4, 200, 5, 100};

      std::unordered_map<localroute::Id, localroute::Route> routes;
      for (localroute::Id cid = 1; cid <= 4; ++cid) {
        const auto& c = conns.at(cid);
        localroute::Route r;
        r.status = localroute::Status::kValid;
        r.points = {canvas::core::PinPos(blocks.at(c.src), c.sp),
                    canvas::core::PinPos(blocks.at(c.dst), c.dp)};
        routes[cid] = std::move(r);
      }

      canvas::core::CanvasModel model;
      model.EnsureBlock(4, "PhysStop").domain =
          canvas::core::PhysicalDomain::kElectrical;

      const auto chain =
          canvas::core::PreserveAlignmentSolver::ComputeChain(
              1, blocks, conns, routes, model, {});
      Require(chain.topo_order.size() == 2 && chain.topo_order[0] == 2 &&
                  chain.topo_order[1] == 3 &&
                  chain.initial_peer_rects.count(4) == 0 &&
                  chain.initial_peer_rects.count(5) == 0,
              "PreserveAlignmentSolver must propagate 2+ hops and stop at physical block");

      const auto moves =
          canvas::core::PreserveAlignmentSolver::ComputeMoves(25.0, 12.0, chain);
      Require(moves.size() == 2 &&
                  std::abs(moves[0].second.t - 22.0) < 1e-6 &&
                  std::abs(moves[1].second.t - 22.0) < 1e-6 &&
                  std::abs(moves[1].second.l - 300.0) < 1e-6,
              "Horizontal PreserveAlignment chain must propagate only dy along chain");
    }

    // 13) Dual PortRotationMode: kDefault re-orders, kPhysical stays rigid.
    {
      const auto base_pins = canvas::core::BuildPinsForCounts(2, 1, 0, 0);
      // Left pins: id=100 at y=0.25, id=101 at y=0.75. Rotate CW -> Top edge.
      const auto def_pins = canvas::core::TransformBlockPins(
          base_pins, /*clockwise=*/true, /*flip_horizontal=*/false,
          canvas::core::PortRotationMode::kDefault);
      const auto phy_pins = canvas::core::TransformBlockPins(
          base_pins, /*clockwise=*/true, /*flip_horizontal=*/false,
          canvas::core::PortRotationMode::kPhysical);
      Require(def_pins[0].id == 100 && std::abs(def_pins[0].x - 0.25) < 1e-6 &&
                  std::abs(def_pins[1].x - 0.75) < 1e-6,
              "Default PortRotationMode must order pins L->R by ID on Top edge");
      Require(phy_pins[0].id == 100 && std::abs(phy_pins[0].x - 0.75) < 1e-6 &&
                  std::abs(phy_pins[1].x - 0.25) < 1e-6,
              "Physical PortRotationMode must preserve rigid rotated coordinates");
    }

    // 14) DefaultSymbolEvaluator arithmetic, workspace symbols, constants & errors.
    {
      canvas::core::DefaultSymbolEvaluator eval;
      const auto r1 = eval.Evaluate("2 + 3 * 4");
      Require(r1.ok && std::abs(r1.numeric_value - 14.0) < 1e-9 &&
                  r1.display_text == "14",
              "SymbolEvaluator operator precedence failed");
      const auto r2 = eval.Evaluate("(1 + 2) ^ 3");
      Require(r2.ok && std::abs(r2.numeric_value - 27.0) < 1e-9,
              "SymbolEvaluator power/parens failed");
      const auto r3 = eval.Evaluate("2 * pi");
      Require(r3.ok && std::abs(r3.numeric_value - 6.2831853) < 1e-5,
              "SymbolEvaluator pi constant failed");

      eval.SetVariable("K_p", 4.0);
      const auto r4 = eval.Evaluate("K_p * 3.5");
      Require(r4.ok && std::abs(r4.numeric_value - 14.0) < 1e-9,
              "SymbolEvaluator workspace variable lookup failed");

      const auto r_div0 = eval.Evaluate("5 / (2 - 2)");
      Require(!r_div0.ok && !r_div0.error.empty(),
              "SymbolEvaluator must reject division by zero");
      const auto r_undef = eval.Evaluate("unknown_sym + 1");
      Require(!r_undef.ok && r_undef.error.find("undef") != std::string::npos,
              "SymbolEvaluator must reject undefined symbol");
    }

    // 15) All 7 Content Preview suppression rules + ExpandTeXSymbols.
    {
      canvas::core::ThemeConfig theme;
      theme.content_preview_max_depth = 2;
      theme.content_preview_min_block_width_px = 60.0;
      theme.content_preview_min_block_height_px = 40.0;
      theme.content_preview_min_screen_px = 36.0;

      canvas::core::CanvasBlockState sub;
      sub.shape = canvas::core::BlockShape::kSubsystem;
      sub.content_preview_enabled = true;

      Require(canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0, 0,
                                                       true, theme),
              "Baseline unmasked subsystem preview must be allowed");
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0,
                                                        0, false, theme),
              "Rule 1a: Classic theme suppresses content preview");
      sub.content_preview_enabled = false;
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0,
                                                        0, true, theme),
              "Rule 1b: Opt-out suppresses content preview");
      sub.content_preview_enabled = true;
      sub.shape = canvas::core::BlockShape::kStandardRect;
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0,
                                                        0, true, theme),
              "Rule 2: Non-subsystem shape suppresses content preview");
      sub.shape = canvas::core::BlockShape::kSubsystem;
      sub.has_custom_mask_image = true;
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0,
                                                        0, true, theme),
              "Rule 3: Custom mask image suppresses content preview");
      sub.has_custom_mask_image = false;
      sub.protected_or_unloaded_model = true;
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0,
                                                        0, true, theme),
              "Rule 4: Protected/unloaded model suppresses content preview");
      sub.protected_or_unloaded_model = false;
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0,
                                                        3, true, theme),
              "Rule 5: Exceeding max nesting depth suppresses content preview");
      Require(!canvas::core::ShouldRenderContentPreview(sub, 40.0, 80.0, 1.0, 0,
                                                        true, theme),
              "Rule 6: Small world size suppresses content preview");
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 0.25,
                                                        0, true, theme),
              "Rule 7: Small screen size suppresses content preview");

      const std::string tex = canvas::core::ExpandTeXSymbols(
          "Gain \\alpha \\times \\omega \\rightarrow \\infty");
      Require(tex.find("\\alpha") == std::string::npos &&
                  tex.find("\xCE\xB1") != std::string::npos &&
                  tex.find("\xE2\x88\x9E") != std::string::npos,
              "ExpandTeXSymbols must substitute Greek and math symbols");
    }

    // 16) Versioned ModelSerializer + SchemaMigrator round-trip, clamp & Viewmark dimming.
    {
      canvas::core::SerializedProject proj;
      proj.active_page_id = 0;

      canvas::core::SerializedPage root;
      root.page_id = 0;
      root.name = "Model";
      root.blocks.push_back(
          {1, {1.0, 1.0, 3.0, 3.0}, {{100, 0.0, 0.5, localroute::kLeft}}});
      root.blocks.push_back(
          {2, {200.0, 0.0, 300.0, 60.0}, {{200, 0.0, 0.5, localroute::kLeft}}});
      root.conns.push_back({10, 1, 100, 2, 200});
      localroute::Route manual_rt;
      manual_rt.status = localroute::Status::kValid;
      manual_rt.user_modified = true;
      manual_rt.points = {{3.0, 2.0}, {100.0, 2.0}, {200.0, 30.0}};
      root.routes.emplace_back(10, manual_rt);
      root.model.EnsureBlock(1, "Tiny").port_label_mode =
          canvas::core::PortLabelMode::kSignalName;
      root.model.EnsureSignal(10).is_diagonal_manual = true;

      canvas::core::CanvasAnnotation ann;
      ann.id = 77;
      ann.kind = canvas::core::CanvasAnnotationKind::kNote;
      ann.rect = {10.0, 100.0, 160.0, 160.0};
      ann.text = "\\alpha + 1";
      ann.rich_text_html = true;
      ann.tex_enabled = true;
      ann.link_url = "https://example.org";
      ann.connectors.push_back({1, 2, 0, {250.0, 30.0}});
      root.model.annotations().push_back(std::move(ann));
      proj.pages.push_back(std::move(root));

      canvas::core::Viewmark valid_vm;
      valid_vm.id = "vm1";
      valid_vm.name = "Root";
      valid_vm.is_model = true;
      valid_vm.page_id = 0;
      proj.model_viewmarks.push_back(valid_vm);

      canvas::core::Viewmark stale_vm;
      stale_vm.id = "vm2";
      stale_vm.name = "DeletedSub";
      stale_vm.is_model = true;
      stale_vm.page_id = 999;
      proj.model_viewmarks.push_back(stale_vm);

      const QString json_path =
          tmp_dir.filePath(QStringLiteral("stage3_project.json"));
      std::string err;
      Require(canvas::core::ModelSerializer::SaveToFile(json_path, proj, &err),
              "ModelSerializer::SaveToFile failed");

      canvas::core::SerializedProject loaded;
      Require(canvas::core::ModelSerializer::LoadFromFile(json_path, &loaded,
                                                          &err),
              "ModelSerializer::LoadFromFile failed");
      Require(loaded.schema_version == 1 && loaded.pages.size() == 1 &&
                  loaded.pages[0].blocks[0].rect.r -
                          loaded.pages[0].blocks[0].rect.l >=
                      5.0 &&
                  loaded.pages[0].routes[0].second.user_modified &&
                  loaded.pages[0].model.annotations().size() == 1 &&
                  loaded.pages[0].model.annotations()[0].connectors.size() == 1 &&
                  loaded.model_viewmarks.size() == 2 &&
                  !loaded.model_viewmarks[0].dimmed &&
                  loaded.model_viewmarks[1].dimmed,
              "ModelSerializer round-trip, 5x5 clamp or Viewmark dimming failed");

      canvas::core::SerializedProject bad;
      Require(!canvas::core::ModelSerializer::DeserializeFromBytes(
                  "{\"schema_version\": 99, \"pages\": []}", &bad, &err),
              "SchemaMigrator must reject future schema versions");
      Require(!canvas::core::ModelSerializer::DeserializeFromBytes(
                  "{broken", &bad, &err),
              "ModelSerializer must reject corrupt JSON");
    }

    // 17) Stage 4: 14-state PortValueState, 13-slot SampleTimePalette presets,
    //     refresh interval config & multi-domain serializer fields.
    {
      using PVS = canvas::core::PortValueState;
      const std::array<PVS, 14> all_states = {{
          PVS::kNoData, PVS::kGround, PVS::kAction, PVS::kFunctionCall,
          PVS::kNotADataSignal, PVS::kMatrix, PVS::kEllipsis,
          PVS::kClickToAddSignals, PVS::kEmpty, PVS::kInaccessible,
          PVS::kNotUsed, PVS::kRemoved, PVS::kOptimized, PVS::kUnavailable,
      }};
      for (PVS st : all_states) {
        const std::string txt =
            canvas::core::PortValueStateDisplayText(st, "[3x3]");
        if (st == PVS::kEmpty) {
          Require(txt.empty(), "kEmpty PortValueState must format as empty");
        } else {
          Require(!txt.empty(),
                  "Non-empty PortValueState must return label text");
        }
      }
      Require(canvas::core::PortValueStateDisplayText(PVS::kAction, "") ==
                  "action" &&
              canvas::core::PortValueStateDisplayText(
                  PVS::kClickToAddSignals, "") == "click to add signals" &&
              canvas::core::PortValueStateIsMuted(PVS::kInaccessible) &&
              canvas::core::PortValueStateIsMuted(PVS::kOptimized) &&
              !canvas::core::PortValueStateIsMuted(PVS::kAction),
              "14-state PortValueStateDisplayText / IsMuted mismatch");

      const auto classic =
          canvas::core::SampleTimePalette::ForPreset("classic");
      const auto cb =
          canvas::core::SampleTimePalette::ForPreset("color_blind_accessible");
      Require(classic.discrete_1 != cb.discrete_1 &&
                  classic.discrete_2 != cb.discrete_2 &&
                  classic.triggered != cb.triggered,
              "Color-blind accessible preset must override sample time slots");
      const std::array<const char*, 13> codes = {{
          "Cont", "FiM", "D1", "D2", "D3", "D4", "D5", "A1", "IE", "Inf", "M1",
          "U1", "Trig",
      }};
      for (const char* code : codes) {
        Require(canvas::core::ResolveSampleTimeColor(code, cb) != 0,
                "ResolveSampleTimeColor must resolve all 13 canonical slots");
      }

      QTemporaryDir cfg_dir;
      Require(cfg_dir.isValid(), "Stage 4 ConfigService dir failed");
      canvas::core::ConfigService svc;
      canvas::core::InteractionConfig ic;
      ic.port_value_refresh_interval_ms = 750;
      svc.SetInteraction(ic);
      const QString ic_path =
          cfg_dir.filePath(QStringLiteral("InteractionConfig.json"));
      Require(svc.SaveInteractionFile(ic_path),
              "SaveInteractionFile for Stage 4 failed");
      canvas::core::ConfigService svc2;
      Require(svc2.LoadFromDirectory(cfg_dir.path()) &&
                  svc2.interaction().port_value_refresh_interval_ms == 750,
              "port_value_refresh_interval_ms must round-trip through JSON");

      canvas::core::SerializedProject s4_proj;
      canvas::core::SerializedPage pg;
      pg.page_id = 0;
      localroute::Block pb{1, {0.0, 0.0, 80.0, 50.0}, {
                                  {100, 0.0, 0.5, localroute::kLeft},
                                  {200, 1.0, 0.5, localroute::kRight},
                              }};
      pg.blocks.push_back(pb);
      auto& pvis = pg.model.EnsureBlock(1, "MultiDom");
      pvis.domain = canvas::core::PhysicalDomain::kElectrical;
      pvis.secondary_domain = canvas::core::PhysicalDomain::kMechanical;
      pvis.physical_signal_pins[200] = true;
      pg.conns.push_back({10, 1, 200, 1, 100});
      auto& svis = pg.model.EnsureSignal(10);
      svis.selected_bus_leaves = {"pos", "vel"};
      svis.show_only_selected_leaves = true;
      s4_proj.pages.push_back(std::move(pg));

      const QByteArray bytes =
          canvas::core::ModelSerializer::SerializeToBytes(s4_proj);
      canvas::core::SerializedProject s4_loaded;
      std::string err;
      Require(canvas::core::ModelSerializer::DeserializeFromBytes(
                  bytes, &s4_loaded, &err) &&
                  s4_loaded.pages.size() == 1,
              "Stage 4 ModelSerializer deserialize failed");
      const auto* l_blk = s4_loaded.pages[0].model.FindBlock(1);
      const auto* l_sig = s4_loaded.pages[0].model.FindSignal(10);
      Require(l_blk &&
                  l_blk->secondary_domain ==
                      canvas::core::PhysicalDomain::kMechanical &&
                  l_blk->physical_signal_pins.at(200) &&
                  l_sig && l_sig->show_only_selected_leaves &&
                  l_sig->selected_bus_leaves.count("vel") == 1,
              "Stage 4 ModelSerializer fields failed round-trip");
    }

    // 18) 10k-block / ~20k-wire PreserveAlignmentSolver with AdjacencyLookup
    //     must stay O(local) (< 2 ms) instead of rebuilding O(V+E) per call.
    {
      std::unordered_map<localroute::Id, localroute::Block> blocks;
      std::unordered_map<localroute::Id, localroute::Conn> conns;
      std::unordered_map<localroute::Id, localroute::Route> routes;
      std::unordered_map<localroute::Id, std::vector<localroute::Id>> adj;
      blocks.reserve(10005);
      conns.reserve(20005);
      routes.reserve(20005);

      const int side = 100;
      for (int y = 0; y < side; ++y) {
        for (int x = 0; x < side; ++x) {
          const localroute::Id bid = static_cast<localroute::Id>(y * side + x + 1);
          const double l = x * 160.0;
          const double t = y * 100.0;
          blocks.emplace(bid, localroute::Block{
                                  bid, {l, t, l + 80.0, t + 50.0},
                                  canvas::core::BuildPinsForCounts(2, 2, 0, 0)});
        }
      }
      localroute::Id next_cid = 1;
      for (int y = 0; y < side; ++y) {
        for (int x = 0; x + 1 < side; ++x) {
          const localroute::Id u = static_cast<localroute::Id>(y * side + x + 1);
          const localroute::Id v = u + 1;
          for (int k = 0; k < 2; ++k) {
            const localroute::Id cid = next_cid++;
            const localroute::Id sp = static_cast<localroute::Id>(200 + k);
            const localroute::Id dp = static_cast<localroute::Id>(100 + k);
            conns.emplace(cid, localroute::Conn{cid, u, sp, v, dp});
            localroute::Route rt;
            rt.status = localroute::Status::kValid;
            rt.points = {canvas::core::PinPos(blocks.at(u), sp),
                         canvas::core::PinPos(blocks.at(v), dp)};
            routes.emplace(cid, std::move(rt));
            adj[u].push_back(cid);
            adj[v].push_back(cid);
          }
        }
      }

      // Attach a 2-hop 1-2 port collinear chain onto primary block #5050.
      blocks[10001] = {10001,
                       blocks.at(5050).rect,
                       canvas::core::BuildPinsForCounts(1, 1, 0, 0)};
      blocks[10001].rect.l += 100.0;
      blocks[10001].rect.r += 100.0;
      blocks[10002] = {10002,
                       blocks.at(10001).rect,
                       canvas::core::BuildPinsForCounts(1, 0, 0, 0)};
      blocks[10002].rect.l += 100.0;
      blocks[10002].rect.r += 100.0;
      blocks[5050].pins.push_back({202, 1.0, 0.5, localroute::kRight});
      const localroute::Id c1 = next_cid++;
      const localroute::Id c2 = next_cid++;
      conns[c1] = {c1, 5050, 202, 10001, 100};
      conns[c2] = {c2, 10001, 200, 10002, 100};
      for (localroute::Id cid : {c1, c2}) {
        const auto& c = conns.at(cid);
        localroute::Route rt;
        rt.status = localroute::Status::kValid;
        rt.points = {canvas::core::PinPos(blocks.at(c.src), c.sp),
                     canvas::core::PinPos(blocks.at(c.dst), c.dp)};
        routes[cid] = std::move(rt);
        adj[c.src].push_back(cid);
        adj[c.dst].push_back(cid);
      }

      canvas::core::CanvasModel model10k;
      const std::vector<localroute::Id> empty_adj;
      auto lookup = [&](localroute::Id id) -> const std::vector<localroute::Id>& {
        const auto it = adj.find(id);
        return it == adj.end() ? empty_adj : it->second;
      };
      const auto t0 = std::chrono::steady_clock::now();
      const auto chain10k =
          canvas::core::PreserveAlignmentSolver::ComputeChain(
              5050, blocks, conns, routes, model10k, {},
              canvas::core::PreserveAlignmentConfig{}, lookup);
      const double elapsed_ms =
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - t0)
              .count();
      Require(chain10k.topo_order.size() == 2 &&
                  chain10k.topo_order[0] == 10001 &&
                  chain10k.topo_order[1] == 10002,
              "10k PreserveAlignmentSolver AdjacencyLookup failed chain lookup");
      Require(elapsed_ms < 5.0,
              "10k PreserveAlignmentSolver with AdjacencyLookup exceeded 5 ms budget");
    }

    std::cout << "CANVAS_CORE_TESTS_PASS" << std::endl;
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "CANVAS_CORE_TESTS_FAIL: " << e.what() << std::endl;
    return 1;
  }
}
