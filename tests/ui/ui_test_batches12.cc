// UI integration tests (batches 1-2): wiring, healing, dangling, and undo.
// Verifies interactive signal editing and regression invariants via TestPeer.
// See docs/guide/15_testing_and_benchmarks.md

#include <limits>
#include <unordered_set>

#include "ui_test_common.h"

namespace ui_tests {

namespace {

void CheckSubsystemBoundary(const BlockTemplate& basic) {
  using localroute::Id;
  QTemporaryDir dir;
  require(dir.isValid(), "subsystem boundary fixture directory");
  const auto path = dir.filePath(QStringLiteral("boundary.json"));
  for (auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    for (unsigned count : {99u, 100u, 101u}) {
      // Each middle block has both an input and an output crossing the cut.
      // Check each original endpoint, not just the number of surviving wires.
      CanvasWidget canvas;
      canvas.LoadTopology(0);
      canvas.SetRouteMode(mode);
      std::vector<Id> left, middle, right;
      for (unsigned i = 0; i < count; ++i) {
        const double y = 100.0 * i;
        left.push_back(canvas.AddBlockFromTemplate(basic, {-380.0, y}));
        middle.push_back(canvas.AddBlockFromTemplate(basic, {0.0, y}));
        right.push_back(canvas.AddBlockFromTemplate(basic, {380.0, y}));
        require(canvas.AddWire(left.back(), 200, middle.back(), 100) &&
                    canvas.AddWire(middle.back(), 200, right.back(), 100),
                "create boundary wires");
      }
      CanvasTestPeer::StepSmokeSelectBlocks(&canvas, middle);
      require(canvas.SaveProjectFile(path), "save before grouping");
      canvas.CreateSubsystemFromSelection();
      const Id wrapper = canvas.reference_block_id();
      const auto check_parent = [&](const CanvasWidget& w) {
        const auto& view = w.router_view();
        const auto& pins = view.block(wrapper).pins;
        require(w.block_count() == 2 * count + 1 &&
                    w.conn_count() == 2 * count && pins.size() == 2 * count,
                "grouped subsystem must keep all external connections");
        std::unordered_set<Id> used;
        for (const auto& edge : view.all_conns()) {
          const auto& c = edge.second;
          const bool into = c.dst == wrapper;
          const auto& outer = into ? left : right;
          const auto it =
              std::find(outer.begin(), outer.end(), into ? c.src : c.dst);
          require(it != outer.end() && (into || c.src == wrapper),
                  "boundary wire changed its outer endpoint");
          const auto index = static_cast<Id>(it - outer.begin());
          const Id expected =
              index < 100 ? (into ? 100 : 200) + index : (into ? 10100 : 11100);
          const auto pin = std::find_if(
              pins.begin(), pins.end(),
              [expected](const auto& p) { return p.id == expected; });
          require(used.insert(expected).second &&
                      (into ? c.dp : c.sp) == expected &&
                      (into ? c.sp : c.dp) == (into ? 200u : 100u) &&
                      pin != pins.end() && pin->x == (into ? 0.0 : 1.0),
                  "boundary port number or side changed across the cut");
        }
      };
      check_parent(canvas);
      require(canvas.Undo() && canvas.block_count() == 3 * count &&
                  canvas.conn_count() == 2 * count &&
                  !canvas.is_project_dirty(),
              "undo grouping must restore the saved state");
      require(canvas.Redo() && canvas.is_project_dirty(), "redo grouping");
      check_parent(canvas);
      require(canvas.SaveProjectFile(path), "save extended subsystem pins");
      CanvasWidget reopened;
      reopened.LoadTopology(0);
      reopened.SetRouteMode(mode);
      require(reopened.LoadProjectFile(path), "reopen extended subsystem pins");
      check_parent(reopened);
      require(reopened.EnterSubsystem(wrapper) &&
                  reopened.block_count() == 3 * count &&
                  reopened.conn_count() == 2 * count,
              "reopen child port topology");
      for (const auto& edge : reopened.router_view().all_conns()) {
        const auto& c = edge.second;
        const auto* src = reopened.canvas_model().FindBlock(c.src);
        const bool into = src && src->kind == BlockKind::kInport;
        const auto* port =
            into ? src : reopened.canvas_model().FindBlock(c.dst);
        const auto it =
            std::find(middle.begin(), middle.end(), into ? c.dst : c.src);
        require(
            port && (into || port->kind == BlockKind::kOutport) &&
                it != middle.end() && c.sp == 200 && c.dp == 100 &&
                port->main_parameter == std::to_string(it - middle.begin() + 1),
            "inner port ordinal must match the outer connector");
      }
    }

    // At these positions either the left child port or the wrapper would
    // cross -10^7. Both original blocks fit. No command must be started.
    for (double x : {-9999920.0, -9999960.0}) {
      CanvasWidget edge;
      edge.LoadTopology(0);
      edge.SetRouteMode(mode);
      const auto first = edge.AddBlockFromTemplate(basic, {-9999960, 0});
      const auto second = edge.AddBlockFromTemplate(basic, {x, 200});
      const auto wire = edge.AddWire(first, 200, second, 100);
      require(wire && edge.SaveProjectFile(path), "save edge fixture");
      CanvasTestPeer::StepSmokeSelectBlocks(&edge, {second});
      const auto history = edge.undo_count();
      edge.CreateSubsystemFromSelection();
      require(edge.block_count() == 2 && edge.conn_count() == 1 &&
                  edge.router_view().all_conns().at(wire).dst == second &&
                  edge.selected_blocks().count(second) &&
                  edge.undo_count() == history && !edge.is_project_dirty() &&
                  edge.Undo() && edge.conn_count() == 0 && edge.Redo() &&
                  edge.conn_count() == 1 && !edge.is_project_dirty(),
              "rejected grouping must preserve topology, selection and undo");
      const auto third = edge.AddBlockFromTemplate(basic, {x + 350, 200});
      require(third == second + 1 &&
                  edge.AddWire(second, 200, third, 100) == wire + 1,
              "rejected grouping must not consume project IDs");
    }
  }
}

void CheckDiagramPropagation() {
  using canvas::core::ModelSerializer;
  using localroute::Id;
  constexpr int kDepth = 128;
  QTemporaryDir dir;
  require(dir.isValid(), "diagram test directory unavailable");
  const auto path = dir.filePath(QStringLiteral("diagram.json"));
  for (bool reverse : {false, true}) {
    canvas::core::SerializedProject project;
    auto& page = project.pages.emplace_back();
    auto block = [&](BlockKind kind, int column, int row,
                     const char* tag = "") {
      const Id id = static_cast<Id>(page.blocks.size() + 1);
      const double x = column * 160.0, y = row * 120.0;
      page.blocks.push_back({id,
                             {x, y, x + 60, y + 60},
                             {{100, 0, 0.25, localroute::kLeft},
                              {101, 0, 0.75, localroute::kLeft},
                              {200, 1, 0.5, localroute::kRight}}});
      auto& visual = page.model.EnsureBlock(id, std::to_string(id));
      visual.kind = kind;
      visual.tag = tag;
      return id;
    };
    auto wire = [&](Id src, Id dst, Id pin = 100) {
      const Id i = static_cast<Id>(page.conns.size() + 1);
      const Id id = reverse ? 1000 - i : i;
      page.conns.push_back({id, src, 200, dst, pin});
      page.model.EnsureSignal(id);
      return id;
    };
    Id previous = block(BlockKind::kConstant, 0, 0);
    for (int i = 1; i <= kDepth; ++i) {
      const Id creator = block(BlockKind::kBusCreator, i, 0);
      wire(previous, creator);
      wire(block(BlockKind::kConstant, i - 1, 1), creator, 101);
      previous = creator;
    }
    // A tag cycle merges its external input, never an old result in the file.
    const Id a = block(BlockKind::kFrom, 0, 2, "A");
    const Id b = block(BlockKind::kFrom, 0, 3, "B");
    wire(previous, block(BlockKind::kGoto, kDepth + 1, 0, "A"));
    wire(a, block(BlockKind::kGoto, 1, 2, "B"));
    const Id feedback = wire(b, block(BlockKind::kGoto, 1, 3, "A"));
    page.model.EnsureSignal(feedback).signal_dimension = 999;
    const Id out = wire(b, block(BlockKind::kGain, 2, 3));
    const Id manual = wire(previous, block(BlockKind::kGain, kDepth + 1, 1));
    page.model.EnsureSignal(manual).type = SignalType::kWide;
    page.model.EnsureSignal(manual).signal_dimension = 8;
    const Id p = block(BlockKind::kGeneric, 0, 4);
    const Id q = block(BlockKind::kGeneric, 1, 4);
    page.model.FindBlock(p)->domain = PhysicalDomain::kElectrical;
    page.model.FindBlock(q)->domain = PhysicalDomain::kElectrical;
    const Id physical = wire(p, q);
    const Id orphan = wire(block(BlockKind::kFrom, 0, 5, "lost"),
                           block(BlockKind::kGain, 1, 5));
    page.model.EnsureSignal(orphan).type = SignalType::kVirtualBus;
    page.model.EnsureSignal(orphan).signal_dimension = 2;
    if (reverse) std::reverse(page.conns.begin(), page.conns.end());
    require(ModelSerializer::SaveToFile(path, project),
            "diagram fixture save failed");

    CanvasWidget c;
    c.LoadTopology(0);
    c.SetRouteMode(reverse ? CanvasWidget::RouteMode::kAsync
                           : CanvasWidget::RouteMode::kSync);
    require(c.LoadProjectFile(path) && !c.is_project_dirty(),
            "diagram load failed");
    const auto signal = [&](Id id) -> const CanvasSignalState& {
      const auto* s = c.canvas_model().FindSignal(id);
      require(s != nullptr, "diagram lost a signal");
      return *s;
    };
    const auto resolved = [&] {
      return signal(out).type == SignalType::kVirtualBus &&
             signal(out).signal_dimension == kDepth + 1 &&
             signal(feedback).signal_dimension == kDepth + 1 &&
             signal(manual).type == SignalType::kWide &&
             signal(manual).signal_dimension == 8 &&
             signal(orphan).type == SignalType::kScalar &&
             signal(orphan).signal_dimension == 1 &&
             signal(physical).type == SignalType::kPhysical &&
             signal(physical).domain == PhysicalDomain::kElectrical;
    };
    CanvasTestPeer::StepSmokeKeyPress(&c, Qt::Key_D, Qt::ControlModifier);
    require(resolved() && c.is_project_dirty() && c.undo_count() == 1,
            "one Ctrl+D must resolve a deep cascade and feedback atomically");
    c.UpdateDiagram();
    require(resolved() && c.undo_count() == 1, "Ctrl+D must be idempotent");
    c.mutable_canvas_model().EnsureSignal(out).value_text = "independent";
    require(c.Undo() && !c.is_project_dirty() &&
                signal(out).type == SignalType::kScalar &&
                signal(out).signal_dimension == 1 &&
                signal(feedback).signal_dimension == 999 &&
                signal(orphan).type == SignalType::kVirtualBus &&
                signal(orphan).signal_dimension == 2 &&
                signal(physical).domain == PhysicalDomain::kNone &&
                signal(out).value_text == "independent",
            "undo must restore only fields changed by Ctrl+D");
    require(c.Redo() && resolved() && c.is_project_dirty() &&
                signal(out).value_text == "independent" &&
                c.SaveProjectFile(path) && !c.is_project_dirty(),
            "redo must restore the computed fields and permit saving");
    require(c.LoadProjectFile(path) && resolved(),
            "saved diagram failed to reopen");
    c.UpdateDiagram();
    require(resolved() && !c.is_project_dirty() && !c.can_undo(),
            "a freshly reopened diagram must already be at the fixed point");
  }
}

void CheckProjectReopen(const BlockTemplate& basic) {
  using canvas::core::ModelSerializer;
  using canvas::core::SerializedProject;
  QTemporaryDir dir;
  require(dir.isValid(), "project roundtrip directory unavailable");
  const auto path = dir.filePath(QStringLiteral("roundtrip.json"));
  std::string error;

  CanvasWidget original;
  original.LoadTopology(100);
  original.SetSampleTimeFilter({"D1"});
  require(original.block_count() == 100 &&
              !original.router_view().all_blocks().count(0) &&
              original.canvas_model().FindBlock(100) &&
              original.canvas_model().FindBlock(100)->name == "Ref_0" &&
              original.SaveProjectFile(path, &error),
          "control preset must use positive block IDs and preserve metadata");
  CanvasWidget opened;
  require(opened.LoadProjectFile(path, &error) && opened.block_count() == 100 &&
              opened.conn_count() == original.conn_count() &&
              opened.sample_time_filter().count("D1") == 1,
          "control preset and project filter must survive reopening");
  for (const auto& [id, conn] : original.router_view().all_conns()) {
    const auto& loaded = opened.router_view().all_conns().at(id);
    require(loaded.src == conn.src && loaded.dst == conn.dst &&
                loaded.sp == conn.sp && loaded.dp == conn.dp,
            "preset connection endpoints changed");
  }
  opened.SetSampleTimeFilter({});
  require(opened.SaveProjectFile(path, &error) &&
              original.LoadProjectFile(path, &error) &&
              original.sample_time_filter().empty(),
          "cleared filter must not resurrect on reload");

  SerializedProject project;
  auto& page = project.pages.emplace_back();
  auto& removed = project.model_viewmarks.emplace_back();
  removed.is_model = true;
  removed.page_id = 17;
  removed.navigation_stack = {29, 17};
  page.zoom = 8;
  page.blocks = {{0, {0, 0, 60, 40}, {{200, 1, 0.5, localroute::kRight}}},
                 {2, {200, 0, 260, 40}, {{100, 0, 0.5, localroute::kLeft}}}};
  page.model.EnsureBlock(0, "legacy").z_order = 100;
  page.conns.push_back({7, 0, 200, 2, 100});
  page.model.EnsureSignal(7);
  const auto write_fixture = [&]() {
    QFile file(path);
    const QByteArray bytes = ModelSerializer::SerializeToBytes(project);
    require(
        file.open(QIODevice::WriteOnly) && file.write(bytes) == bytes.size(),
        "fixture write failed");
  };
  localroute::Route cache;
  cache.status = localroute::Status::kValid;
  for (auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    for (int reason = 0; reason < 4; ++reason) {
      cache.points = {{60, 20}, {120, 45}, {200, 20}};
      if (reason == 1) cache.points = {{61, 20}, {200, 20}};
      cache.user_modified = reason == 3;
      page.model.EnsureSignal(7).is_diagonal_manual = cache.user_modified;
      page.routes.clear();
      if (reason != 0) page.routes.emplace_back(7, cache);
      write_fixture();
      CanvasWidget w;
      w.LoadTopology(0);
      w.SetRouteMode(mode);
      require(w.LoadProjectFile(path, &error) && w.zoom() == 8 &&
                  !w.router_view().all_blocks().count(0) &&
                  w.canvas_model().FindBlock(
                      w.router_view().all_conns().at(7).src) &&
                  w.canvas_model()
                          .FindBlock(w.router_view().all_conns().at(7).src)
                          ->name == "legacy",
              "legacy zero-ID references or zoom were not restored");
      if (mode == CanvasWidget::RouteMode::kAsync) {
        QElapsedTimer timer;
        timer.start();
        while (w.is_async_timer_active() && timer.elapsed() < 5000) {
          QApplication::processEvents(QEventLoop::AllEvents, 10);
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      }
      const auto& route = w.router_view().all_routes().at(7);
      require(route.status == localroute::Status::kValid &&
                  route.points.size() >= 2 &&
                  route.points.front() == localroute::Point{60, 20} &&
                  route.points.back() == localroute::Point{200, 20},
              "missing, stale or malformed route not repaired");
      if (cache.user_modified) {
        require(route.user_modified && route.points == cache.points,
                "explicit manual diagonal must not be overwritten");
      } else {
        for (std::size_t i = 1; i < route.points.size(); ++i) {
          require(route.points[i - 1].x == route.points[i].x ||
                      route.points[i - 1].y == route.points[i].y,
                  "automatic route must not contain a diagonal");
        }
      }
      const auto added = w.AddBlockFromTemplate(basic, {430, 100});
      require(added > 29 && w.model_viewmarks().front().dimmed,
              "deleted page and ancestor IDs must stay reserved");
      require(w.canvas_model().FindBlock(added)->z_order > 100,
              "adding a block after reopening must advance sparse z-order");
    }
  }

  CanvasWidget state;
  state.LoadTopology(0);
  const auto existing = state.AddBlockFromTemplate(basic, {30, 20});
  CanvasTestPeer::StepSmokeSelectBlocks(&state, {existing});
  const auto before = state.undo_count();
  const auto pristine = page;
  for (int bad = 0; bad < 7; ++bad) {
    page = pristine;
    if (bad == 0) page.conns.front().dst = 99;
    if (bad == 1) page.conns.front().sp = 99;
    if (bad == 2) page.blocks.front().pins.front().dirs = 0;
    if (bad == 3) page.routes.front().first = 99;
    if (bad == 4) page.routes.emplace_back(7, cache);
    if (bad >= 5) {
      CanvasDanglingSignal d;
      d.id = bad == 5 ? 7 : std::numeric_limits<localroute::Id>::max();
      page.model.AddDanglingSignal(d);
    }
    write_fixture();
    error.clear();
    require(!state.LoadProjectFile(path, &error) && !error.empty() &&
                state.block_count() == 1 &&
                state.selected_blocks().count(existing) &&
                state.undo_count() == before && state.is_project_dirty(),
            "bad project must return an error without replacing live state");
  }

  localroute::LocalOrthogonalRouter invalid_external;
  invalid_external.AddBlock({0, {0, 0, 64, 48}, {}});
  require(!state.InstallExternalPage(std::move(invalid_external), CanvasModel(),
                                     QStringLiteral("bad")) &&
              state.selected_blocks().count(existing) &&
              state.undo_count() == before,
          "invalid external page must not clear the live document");
  CanvasTestPeer::CreateDanglingForReopen(&state, existing);
  require(state.SaveProjectFile(path, &error), "dangling fixture save failed");
  CanvasWidget reopened;
  require(reopened.LoadProjectFile(path, &error), "dangling reopen failed");
  CanvasTestPeer::CreateDanglingForReopen(&reopened, existing);
  const auto& stubs = reopened.canvas_model().dangling_signals();
  require(
      stubs.size() == 2 && stubs[0].id != stubs[1].id && reopened.Undo() &&
          stubs.size() == 1 && stubs.front().id == 1 && reopened.Redo() &&
          stubs.size() == 2 && reopened.SaveProjectFile(path, &error) &&
          state.LoadProjectFile(path, &error) &&
          state.canvas_model().dangling_signals().size() == 2,
      "new dangling ID, undo/redo and second save must preserve the original");
}

}  // namespace

void RunUiTestsBatches12(const UiTestContext& ctx) {
  CheckDiagramPropagation();
  CheckProjectReopen(ctx.basic);
  CheckSubsystemBoundary(ctx.basic);
  MainWindow& win = ctx.win;
  CanvasWidget* canvas = ctx.canvas;
  const BlockTemplate& basic = ctx.basic;
  const QString& capture_dir = ctx.capture_dir;

    // Task 1: CreateSubsystemFromSelection preserves internal SignalType,
    // physical domain, signal names, bus types, logging, routes & equipotential
    // nets across 3/2 Substation, Boost Converter, and Control Systems.
    {
      PresetTestWindow subsys_win(0);
      subsys_win.resize(1360, 840);
      subsys_win.show();
      QApplication::processEvents();
      CanvasWidget* cw = subsys_win.canvas_widget();
      cw->SetHudVisible(false);
      if (cw->hints_panel()) cw->hints_panel()->hide();

      auto select_all_blocks = [&](CanvasWidget* target) {
        std::vector<localroute::Id> all_ids;
        all_ids.reserve(target->router_view().all_blocks().size());
        for (const auto& kv : target->router_view().all_blocks()) {
          all_ids.push_back(kv.first);
        }
        std::sort(all_ids.begin(), all_ids.end());
        CanvasTestPeer::StepSmokeSelectBlocks(target, all_ids);
      };
      auto verify_zero_block_overlaps = [&](const std::unordered_map<localroute::Id, localroute::Block>& blks,
                                            const char* err_msg) {
        std::vector<localroute::Id> ids;
        ids.reserve(blks.size());
        for (const auto& kv : blks) ids.push_back(kv.first);
        std::sort(ids.begin(), ids.end());
        for (std::size_t i = 0; i < ids.size(); ++i) {
          const localroute::Rect& a = blks.at(ids[i]).rect;
          require(std::isfinite(a.l) && std::isfinite(a.t) &&
                      std::isfinite(a.r) && std::isfinite(a.b) &&
                      a.l < a.r && a.t < a.b,
                  err_msg);
          for (std::size_t j = i + 1; j < ids.size(); ++j) {
            const localroute::Rect& b = blks.at(ids[j]).rect;
            const bool sep = (a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
                             (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0);
            require(sep, err_msg);
          }
        }
      };

      // (a) 500 kV 3/2 Substation: Arrange -> Select All -> Create Subsystem
      // -> Enter Subsystem -> verify kPhysical/kElectrical -> Re-Arrange!
      cw->SetRouteMode(CanvasWidget::RouteMode::kSync);
      cw->LoadPresetSubstation32Bay();
      cw->ArrangeSystemAutomatically();
      select_all_blocks(cw);
      cw->CreateSubsystemFromSelection();
      require(cw->block_count() == 1,
              "CreateSubsystemFromSelection on all 3/2 blocks must leave 1 subsystem block");
      const localroute::Id sub32_id =
          cw->router_view().all_blocks().begin()->first;
      require(cw->EnterSubsystem(sub32_id),
              "Must enter created 3/2 Substation subsystem");
      require(cw->block_count() == 23 && cw->conn_count() == 24,
              "Entered 3/2 subsystem must contain all 23 blocks and 24 wires");
      for (const auto& kv : cw->router_view().all_conns()) {
        const CanvasSignalState* sig = cw->canvas_model().FindSignal(kv.first);
        require(sig &&
                    sig->type == canvas::core::SignalType::kPhysical &&
                    sig->domain == PhysicalDomain::kElectrical,
                "All 3/2 subsystem wires must preserve kPhysical + kElectrical");
      }
      cw->ArrangeSystemAutomatically();
      QApplication::processEvents();
      const auto& sub_sblocks = cw->router_view().all_blocks();
      verify_zero_block_overlaps(
          sub_sblocks, "Re-arranging 3/2 subsystem must have zero overlaps");
      {
        const localroute::Rect& rt = sub_sblocks.at(1).rect;
        const localroute::Rect& rb = sub_sblocks.at(2).rect;
        require(std::abs((rt.b - rt.t) - 6.0) < 1e-6 &&
                    std::abs((rb.b - rb.t) - 6.0) < 1e-6 &&
                    std::abs(rt.l - rb.l) < 1e-6 &&
                    std::abs(rt.r - rb.r) < 1e-6 && rt.b < rb.t,
                "Bus_I and Bus_II inside subsystem must remain parallel and equal-length");
        for (int b = 0; b < 3; ++b) {
          const localroute::Rect& r1 =
              sub_sblocks.at(static_cast<localroute::Id>(11 + 3 * b)).rect;
          const localroute::Rect& r2 =
              sub_sblocks.at(static_cast<localroute::Id>(12 + 3 * b)).rect;
          const localroute::Rect& r3 =
              sub_sblocks.at(static_cast<localroute::Id>(13 + 3 * b)).rect;
          const double x1 = 0.5 * (r1.l + r1.r);
          const double x2 = 0.5 * (r2.l + r2.r);
          const double x3 = 0.5 * (r3.l + r3.r);
          require(std::abs(x1 - x2) < 1e-6 && std::abs(x2 - x3) < 1e-6,
                  "3/2 breakers inside subsystem must stay strictly collinear");
        }
        for (const auto& rkv : cw->router_view().all_routes()) {
          require(rkv.second.status == localroute::Status::kValid,
                  "All 3/2 subsystem wires must route as kValid after re-arrange");
        }
      }
      cw->FitAll();
      QApplication::processEvents();
      if (!capture_dir.isEmpty()) {
        require(
            cw->grab().save(
                capture_dir +
                QStringLiteral("/substation32_subsystem_after_arrange.png")),
            "Failed to save substation32_subsystem_after_arrange.png");
      }

      // (a2) Partial selection adjacent to Bus_I/Bus_II -> Create Subsystem
      // must not throw "unknown pin", preserves cross-boundary kPhysical signals,
      // creates internal boundary ports, and Undo/Redo restores atomically.
      cw->NavigateToParent();
      QApplication::processEvents();
      cw->SetRouteMode(CanvasWidget::RouteMode::kSync);
      cw->LoadPresetSubstation32Bay();
      cw->ArrangeSystemAutomatically();
      const unsigned partial_orig_blocks = cw->block_count();
      const unsigned partial_orig_conns = cw->conn_count();
      CanvasTestPeer::StepSmokeSelectBlocks(cw, {11, 12, 13, 31, 41, 32, 42});
      cw->CreateSubsystemFromSelection();
      const localroute::Id bay1_sub_id = cw->reference_block_id();
      require(bay1_sub_id != 0 &&
                  cw->block_count() == partial_orig_blocks - 7u + 1u &&
                  cw->conn_count() == partial_orig_conns - 6u,
              "Partial Bay1 CreateSubsystem must preserve parent counts without crashing");
      {
        int sub_ext_wires = 0;
        for (const auto& ckv : cw->router_view().all_conns()) {
          if (ckv.second.src == bay1_sub_id || ckv.second.dst == bay1_sub_id) {
            ++sub_ext_wires;
            const CanvasSignalState* sig =
                cw->canvas_model().FindSignal(ckv.first);
            require(sig &&
                        sig->type == canvas::core::SignalType::kPhysical &&
                        sig->domain == PhysicalDomain::kElectrical,
                    "Cross-boundary wires to/from partial Bay1 subsystem must keep kPhysical + kElectrical");
          }
        }
        require(sub_ext_wires == 2,
                "Partial Bay1 subsystem must keep 2 external busbar tie wires");
      }
      require(cw->EnterSubsystem(bay1_sub_id),
              "Must enter partial Bay1 subsystem");
      require(cw->block_count() == 9u && cw->conn_count() == 8u,
              "Partial Bay1 subsystem must contain 7 inner blocks + 2 physical boundary ports and 8 wires");
      for (const auto& ckv : cw->router_view().all_conns()) {
        const CanvasSignalState* sig = cw->canvas_model().FindSignal(ckv.first);
        require(sig &&
                    sig->type == canvas::core::SignalType::kPhysical &&
                    sig->domain == PhysicalDomain::kElectrical,
                "All internal + boundary-port wires in partial Bay1 subsystem must keep kPhysical + kElectrical");
      }
      require(cw->NavigateToParent(),
              "Must return from partial Bay1 subsystem to parent");
      require(cw->Undo() && cw->block_count() == partial_orig_blocks &&
                  cw->conn_count() == partial_orig_conns &&
                  !cw->EnterSubsystem(bay1_sub_id),
              "Undo of partial Bay1 subsystem must atomically restore parent graph and remove child page");
      for (const auto& ckv : cw->router_view().all_conns()) {
        const CanvasSignalState* sig = cw->canvas_model().FindSignal(ckv.first);
        require(sig &&
                    sig->type == canvas::core::SignalType::kPhysical &&
                    sig->domain == PhysicalDomain::kElectrical,
                "Undo of partial Bay1 subsystem must restore all physical electrical signals");
      }
      require(cw->Redo() && cw->block_count() == partial_orig_blocks - 7u + 1u &&
                  cw->EnterSubsystem(bay1_sub_id) && cw->NavigateToParent(),
              "Redo of partial Bay1 subsystem must restore subsystem and child page");
      // kAsync round-trip must preserve saved kValid routes without StartAll() clobbering.
      cw->SetRouteMode(CanvasWidget::RouteMode::kAsync);
      for (int wait_i = 0; wait_i < 120; ++wait_i) {
        bool all_ready = true;
        for (const auto& rkv : cw->router_view().all_routes()) {
          if (rkv.second.status != localroute::Status::kValid ||
              rkv.second.points.size() < 2) {
            all_ready = false;
            break;
          }
        }
        if (all_ready) break;
        QApplication::processEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      std::unordered_map<localroute::Id, localroute::Route> async_saved_routes;
      for (const auto& rkv : cw->router_view().all_routes()) {
        require(rkv.second.status == localroute::Status::kValid &&
                    rkv.second.points.size() >= 2,
                "All parent routes must settle to kValid before async enter/exit");
        async_saved_routes.emplace(rkv.first, rkv.second);
      }
      require(cw->EnterSubsystem(bay1_sub_id) && cw->NavigateToParent(),
              "Must round-trip subsystem under kAsync mode");
      for (const auto& rkv : async_saved_routes) {
        const auto cur_it = cw->router_view().all_routes().find(rkv.first);
        require(cur_it != cw->router_view().all_routes().end() &&
                    cur_it->second.status == localroute::Status::kValid &&
                    cur_it->second.points == rkv.second.points,
                "kAsync ActivatePage must preserve saved kValid polylines without StartAll()");
      }
      cw->SetRouteMode(CanvasWidget::RouteMode::kSync);

      // (b) Boost Converter: Arrange -> Create Subsystem -> Enter -> Re-Arrange.
      cw->LoadPresetBoostConverter();
      const unsigned boost_blocks = cw->block_count();
      const unsigned boost_conns = cw->conn_count();
      std::unordered_map<
          localroute::Id,
          std::pair<canvas::core::SignalType, PhysicalDomain>>
          expected_boost_signals;
      for (const auto& kv : cw->router_view().all_conns()) {
        const CanvasSignalState* sig = cw->canvas_model().FindSignal(kv.first);
        require(sig != nullptr, "Boost source wire must have CanvasSignalState");
        expected_boost_signals.emplace(
            kv.first, std::make_pair(sig->type, sig->domain));
      }
      cw->ArrangeSystemAutomatically();
      select_all_blocks(cw);
      cw->CreateSubsystemFromSelection();
      const localroute::Id boost_sub_id =
          cw->router_view().all_blocks().begin()->first;
      require(cw->EnterSubsystem(boost_sub_id),
              "Must enter created Boost converter subsystem");
      require(cw->block_count() == boost_blocks &&
                  cw->conn_count() == boost_conns,
              "Entered Boost subsystem must keep all blocks and wires");
      int boost_physical_count = 0;
      int boost_scalar_count = 0;
      for (const auto& kv : cw->router_view().all_conns()) {
        const CanvasSignalState* sig = cw->canvas_model().FindSignal(kv.first);
        const auto it = expected_boost_signals.find(kv.first);
        require(sig != nullptr && it != expected_boost_signals.end() &&
                    sig->type == it->second.first &&
                    sig->domain == it->second.second,
                "All Boost subsystem wires must preserve signal type and domain");
        if (sig->type == canvas::core::SignalType::kPhysical &&
            sig->domain == PhysicalDomain::kElectrical) {
          ++boost_physical_count;
        } else if (sig->type == canvas::core::SignalType::kScalar) {
          ++boost_scalar_count;
        }
      }
      require(boost_physical_count == 14 && boost_scalar_count == 2,
              "Boost subsystem must preserve 14 physical electrical wires and 2 gate control wires");
      cw->ArrangeSystemAutomatically();
      verify_zero_block_overlaps(
          cw->router_view().all_blocks(),
          "Re-arranging Boost subsystem must have zero overlaps");
      {
        auto find_sub_id = [&](const char* name) -> localroute::Id {
          for (const auto& kv : cw->router_view().all_blocks()) {
            const auto* st = cw->canvas_model().FindBlock(kv.first);
            if (st && st->name == name) return kv.first;
          }
          return 0;
        };
        const localroute::Id b_a = find_sub_id("A");
        const localroute::Id b_l = find_sub_id("L");
        const localroute::Id b_rs = find_sub_id("R_s");
        const localroute::Id b_d = find_sub_id("D");
        require(b_a && b_l && b_rs && b_d,
                "Boost spine components A/L/R_s/D must exist in subsystem");
        const double xa = 0.5 * (cw->router_view().block(b_a).rect.l +
                                 cw->router_view().block(b_a).rect.r);
        const double xl = 0.5 * (cw->router_view().block(b_l).rect.l +
                                 cw->router_view().block(b_l).rect.r);
        const double xrs = 0.5 * (cw->router_view().block(b_rs).rect.l +
                                  cw->router_view().block(b_rs).rect.r);
        const double xd = 0.5 * (cw->router_view().block(b_d).rect.l +
                                 cw->router_view().block(b_d).rect.r);
        require(xa < xl && xl < xrs && xrs < xd,
                "Re-arranged Boost subsystem must preserve left-to-right ladder spine");
      }

      // (c) Control system signals inside subsystem keep name, VirtualBus & logged flags.
      cw->LoadPresetModelingShowcase();
      require(cw->canvas_model().FindSignal(5) != nullptr &&
                  cw->canvas_model().FindSignal(8) != nullptr,
              "Showcase preset must expose signals 5 and 8");
      select_all_blocks(cw);
      cw->CreateSubsystemFromSelection();
      const localroute::Id ctrl_sub_id =
          cw->router_view().all_blocks().begin()->first;
      require(cw->EnterSubsystem(ctrl_sub_id),
              "Must enter control showcase subsystem");
      const CanvasSignalState* sig5 = cw->canvas_model().FindSignal(5);
      const CanvasSignalState* sig8 = cw->canvas_model().FindSignal(8);
      const CanvasSignalState* sig12 = cw->canvas_model().FindSignal(12);
      require(sig5 && sig5->name == "err_sig" && sig5->visible_name &&
                  sig5->logged,
              "Subsystem must preserve signal 5 name, visibility, and logged flag");
      require(sig8 && sig8->name == "Bus.cmd" &&
                  sig8->type == canvas::core::SignalType::kVirtualBus &&
                  !sig8->bus_leaf_values.empty(),
              "Subsystem must preserve signal 8 virtual bus type and leaf values");
      require(sig12 && sig12->type == canvas::core::SignalType::kPhysical &&
                  sig12->domain == PhysicalDomain::kElectrical,
              "Subsystem must preserve signal 12 physical electrical domain");
      cw->ArrangeSystemAutomatically();
      verify_zero_block_overlaps(
          cw->router_view().all_blocks(),
          "Re-arranging Showcase control subsystem must have zero overlaps");
      for (const auto& rkv : cw->router_view().all_routes()) {
        require(rkv.second.status == localroute::Status::kValid &&
                    rkv.second.points.size() >= 2,
                "All Showcase control subsystem routes must be kValid after re-arrange");
      }

      // Task 2: MainWindow scale_combo_ presets (-9, -10, -11) load & Arrange.
      QComboBox* combo = nullptr;
      for (QComboBox* cb : subsys_win.findChildren<QComboBox*>()) {
        if (cb->findData(-9) >= 0) {
          combo = cb;
          break;
        }
      }
      require(combo != nullptr,
              "MainWindow must expose presets -9/-10/-11 in scale combo");
      const int idx9 = combo->findData(-9);
      const int idx10 = combo->findData(-10);
      const int idx11 = combo->findData(-11);
      require(idx9 >= 0 && idx10 >= 0 && idx11 >= 0,
              "Scale combo must contain presets -9, -10, and -11");

      QComboBox* mode_combo =
          subsys_win.property_inspector()->overview_route_mode_combo();
      require(mode_combo != nullptr,
              "PropertyInspectorWidget must expose Sync/Async route mode combo");
      for (QToolBar* tb : subsys_win.findChildren<QToolBar*>()) {
        for (QComboBox* cb : tb->findChildren<QComboBox*>()) {
          require(cb == combo,
                  "Top toolbar must not duplicate Sync/Async route mode combo");
        }
      }
      {
        const int async_idx =
            mode_combo->findData(static_cast<int>(CanvasWidget::RouteMode::kAsync));
        const int sync_idx =
            mode_combo->findData(static_cast<int>(CanvasWidget::RouteMode::kSync));
        require(async_idx >= 0 && sync_idx >= 0 &&
                    mode_combo->itemText(async_idx).contains("Async") &&
                    mode_combo->itemText(sync_idx).contains("Sync"),
                "PropertyInspector route mode combo must map Sync/Async enum data accurately");
        mode_combo->setCurrentIndex(async_idx);
        QApplication::processEvents();
        require(cw->route_mode() == CanvasWidget::RouteMode::kAsync,
                "Selecting Async in PropertyInspector must switch canvas to kAsync");
        mode_combo->setCurrentIndex(sync_idx);
        QApplication::processEvents();
        require(cw->route_mode() == CanvasWidget::RouteMode::kSync,
                "Selecting Sync in PropertyInspector must switch canvas to kSync");
      }

      // Preset -9: Double Busbar + Coupler
      cw->SetRouteMode(CanvasWidget::RouteMode::kSync);
      combo->setCurrentIndex(idx9);
      QApplication::processEvents();
      require(cw->block_count() == 15 && cw->conn_count() == 16,
              "Preset -9 must load 15 blocks and 16 wires");
      cw->ArrangeSystemAutomatically();
      verify_zero_block_overlaps(cw->router_view().all_blocks(),
                                 "Preset -9 Auto Arrange must have zero overlaps");
      {
        const auto& bmap = cw->router_view().all_blocks();
        const localroute::Rect& rt = bmap.at(1).rect;
        const localroute::Rect& rb = bmap.at(2).rect;
        require(std::abs(rt.l - rb.l) < 1e-6 &&
                    std::abs(rt.r - rb.r) < 1e-6 && rt.b < rb.t,
                "Preset -9 Bus_I/Bus_II must be parallel and equal-length");
        for (const auto& rkv : cw->router_view().all_routes()) {
          require(rkv.second.status == localroute::Status::kValid,
                  "Preset -9 routes must all be kValid");
        }
      }

      // Preset -10: Power Grid + Exciter/Governor/Protection Hybrid
      combo->setCurrentIndex(idx10);
      QApplication::processEvents();
      require(cw->block_count() == 18 && cw->conn_count() == 21,
              "Preset -10 must load 18 blocks and 21 closed-loop hybrid wires");
      {
        const auto& pre_bmap = cw->router_view().all_blocks();
        localroute::Rect pre_ring = pre_bmap.at(1).rect;
        for (localroute::Id pid :
             {localroute::Id{1}, localroute::Id{2}, localroute::Id{3},
              localroute::Id{4}, localroute::Id{10}, localroute::Id{11},
              localroute::Id{12}, localroute::Id{13}, localroute::Id{14},
              localroute::Id{15}}) {
          const localroute::Rect& r = pre_bmap.at(pid).rect;
          pre_ring.t = std::min(pre_ring.t, r.t);
        }
        require(pre_bmap.at(100).rect.b < pre_ring.t,
                "Preset -10 initial control loop state must be scrambled "
                "before Auto Arrange");
      }
      cw->ArrangeSystemAutomatically();
      verify_zero_block_overlaps(
          cw->router_view().all_blocks(),
          "Preset -10 Auto Arrange must have zero overlaps");
      {
        const auto& bmap = cw->router_view().all_blocks();
        localroute::Rect ring = bmap.at(1).rect;
        for (localroute::Id pid :
             {localroute::Id{1}, localroute::Id{2}, localroute::Id{3},
              localroute::Id{4}, localroute::Id{10}, localroute::Id{11},
              localroute::Id{12}, localroute::Id{13}, localroute::Id{14},
              localroute::Id{15}}) {
          const localroute::Rect& r = bmap.at(pid).rect;
          ring.l = std::min(ring.l, r.l);
          ring.t = std::min(ring.t, r.t);
          ring.r = std::max(ring.r, r.r);
          ring.b = std::max(ring.b, r.b);
        }
        for (localroute::Id cid :
             {localroute::Id{100}, localroute::Id{101}, localroute::Id{102},
              localroute::Id{103}, localroute::Id{104}, localroute::Id{110},
              localroute::Id{111}}) {
          require(bmap.at(cid).rect.t > ring.b + 4.0,
                  "Preset -10 control loops must remain below busbar ring");
        }
        for (const auto& ckv : cw->router_view().all_conns()) {
          require(!canvas::core::IsDirectBusbarToBusbarConnection(
                      cw->canvas_model().FindBlock(ckv.second.src),
                      cw->canvas_model().FindBlock(ckv.second.dst)),
                  "Preset -10 must contain zero direct busbar-to-busbar wires");
        }
        for (const auto& rkv : cw->router_view().all_routes()) {
          require(rkv.second.status == localroute::Status::kValid &&
                      rkv.second.points.size() >= 2,
                  "Preset -10 Auto Arrange must produce all kValid routes");
        }
        auto rect_cy = [](const localroute::Rect& r) {
          return 0.5 * (r.t + r.b);
        };
        const double cy_b1 = rect_cy(bmap.at(1).rect);
        const double cy_b2 = rect_cy(bmap.at(2).rect);
        const double cy_l23 = rect_cy(bmap.at(13).rect);
        const double cy_l14 = rect_cy(bmap.at(15).rect);
        const double cy_lo = std::min(cy_b1, cy_b2);
        const double cy_hi = std::max(cy_b1, cy_b2);
        require(std::abs(cy_l23 - cy_b2) >= 30.0 && cy_l23 > cy_lo + 10.0 &&
                    cy_l23 < cy_hi - 10.0,
                "Preset -10 Line_23 must sit in inward corridor between rows");
        require(std::abs(cy_l14 - cy_b1) >= 30.0 && cy_l14 > cy_lo + 10.0 &&
                    cy_l14 < cy_hi - 10.0,
                "Preset -10 Line_14 must sit in inward corridor between rows");
        const auto& rmap10 = cw->router_view().all_routes();
        for (localroute::Id hcid : {localroute::Id{3}, localroute::Id{19},
                                    localroute::Id{5}, localroute::Id{21}}) {
          require(
              rmap10.at(hcid).points.size() <= 3,
              "Preset -10 horizontal busbar-to-line wire must have <= 1 bend");
        }
        for (localroute::Id vcid : {localroute::Id{1}, localroute::Id{2},
                                    localroute::Id{4}, localroute::Id{20}}) {
          require(rmap10.at(vcid).points.size() == 2,
                  "Preset -10 vertical ring wire must stay straight (0 bends)");
        }
      }

      // Preset -11: 3,000-node Multi-Voltage Provincial Grid
      combo->setCurrentIndex(idx11);
      QApplication::processEvents();
      require(
          cw->block_count() == 3000 && cw->conn_count() == 3531,
          "Preset -11 must load 3,000 blocks and 3,531 zero-dangling wires");
#ifndef NDEBUG
      require(cw->route_mode() == CanvasWidget::RouteMode::kAsync,
              "Debug builds must auto-switch >=1000 block provincial preset to kAsync");
#endif
      require(mode_combo->currentData().toInt() ==
                  static_cast<int>(cw->route_mode()),
              "MainWindow mode_combo_ must stay synchronized with canvas route_mode()");
      {
        const auto& view11 = cw->router_view();
        for (unsigned s = 0; s < 150u; ++s) {
          const localroute::Id base = static_cast<localroute::Id>(s * 20u + 1u);
          for (unsigned off = 16; off <= 19; ++off) {
            const localroute::Id bid = base + off;
            require(view11.adjacent_conns(bid).size() >=
                        view11.block(bid).pins.size(),
                    "Preset -11 line/xfmr/shunt interface blocks must have no dangling pins");
          }
        }
      }
      cw->ArrangeSystemAutomatically();
      {
        const auto& pblocks = cw->router_view().all_blocks();
        require(pblocks.size() == 3000,
                "Preset -11 Auto Arrange must retain all 3,000 blocks");
        localroute::SpatialGridIndex idx(256.0);
        double min_l = std::numeric_limits<double>::max();
        double min_t = std::numeric_limits<double>::max();
        double max_r = std::numeric_limits<double>::lowest();
        double max_b = std::numeric_limits<double>::lowest();
        for (const auto& kv : pblocks) {
          const localroute::Rect& r = kv.second.rect;
          require(std::isfinite(r.l) && std::isfinite(r.t) &&
                      std::isfinite(r.r) && std::isfinite(r.b) &&
                      r.l < r.r && r.t < r.b,
                  "Preset -11 rects must be finite and valid");
          min_l = std::min(min_l, r.l);
          min_t = std::min(min_t, r.t);
          max_r = std::max(max_r, r.r);
          max_b = std::max(max_b, r.b);
          idx.Insert(kv.first, r, /*allow_overflow=*/true);
        }
        const double bbox_w = max_r - min_l;
        const double bbox_h = max_b - min_t;
        const double aspect = (bbox_h > 1e-6) ? (bbox_w / bbox_h) : 0.0;
        require(aspect >= 0.45 && aspect <= 2.2,
                "Preset -11 Auto Arrange must keep balanced aspect ratio <= 2.2");
        for (const auto& kv : pblocks) {
          const localroute::Rect& a = kv.second.rect;
          for (localroute::Id peer : idx.Query(a.Pad(1.0))) {
            if (peer <= kv.first) continue;
            const localroute::Rect& b = pblocks.at(peer).rect;
            const bool sep = (a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
                             (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0);
            require(sep,
                    "Preset -11 Auto Arrange must preserve >=1.0 px separation");
          }
        }
      }
      cw->SetRouteMode(CanvasWidget::RouteMode::kSync);
      QApplication::processEvents();
      require(mode_combo->currentData().toInt() ==
                  static_cast<int>(CanvasWidget::RouteMode::kSync),
              "MainWindow mode_combo_ must sync back after SetRouteMode(kSync)");
      {
        const auto& model = cw->canvas_model();
        const auto& view = cw->router_view();
        const auto& blocks = view.all_blocks();
        const auto& routes = view.all_routes();
        // Verify interior 220kV vertical pair (s=48 -> s=63):
        // 1) Top loads rotated to qt==2, bottom loads keep qt==0.
        const localroute::Id base63 = static_cast<localroute::Id>(63u * 20u + 1u);
        for (unsigned k = 11u; k <= 12u; ++k) {
          const CanvasBlockState* bs = model.FindBlock(base63 + k);
          require(bs && (bs->quarter_turns % 4) == 2,
                  "Preset -11 top-of-Bus_A Power Load must rotate to qt==2");
        }
        for (unsigned k = 13u; k <= 15u; ++k) {
          const CanvasBlockState* bs = model.FindBlock(base63 + k);
          require(bs && (bs->quarter_turns % 4) == 0,
                  "Preset -11 bottom-of-Bus_B Power Load must keep qt==0");
        }
        // 2) SG center X aligns with Bay 0 column center X, and its lead is a
        //    straight 0-bend vertical segment.
        const localroute::Rect& sg_r = blocks.at(base63 + 10u).rect;
        const localroute::Rect& cb0_r = blocks.at(base63 + 2u).rect;
        require(std::abs(0.5 * (sg_r.l + sg_r.r) -
                         0.5 * (cb0_r.l + cb0_r.r)) <= 1.0,
                "Preset -11 SG must align collinearly with Bay 0 column");
        auto is_straight_vertical = [&](localroute::Id blk_a,
                                        localroute::Id blk_b) {
          for (const auto& ckv : view.all_conns()) {
            const localroute::Conn& c = ckv.second;
            if ((c.src == blk_a && c.dst == blk_b) ||
                (c.src == blk_b && c.dst == blk_a)) {
              const auto rit = routes.find(c.id);
              if (rit == routes.end() || rit->second.points.size() != 2u) {
                return false;
              }
              return std::abs(rit->second.points.front().x -
                              rit->second.points.back().x) <= 1.0;
            }
          }
          return false;
        };
        require(is_straight_vertical(base63 + 10u, base63 + 0u),
                "Preset -11 SG lead to Bus_A must be a straight vertical segment");
        // 3) Upper station (s=48) Bus_B vertical Line (base48+17) drops
        //    straight into lower station (s=63) Bus_A (base63+0) with no detour.
        const localroute::Id base48 = static_cast<localroute::Id>(48u * 20u + 1u);
        require(is_straight_vertical(base48 + 17u, base63 + 0u),
                "Preset -11 upper Line drop to lower Bus_A must be straight vertical");
      }

      // Preset -12: Real Provincial Grid (1,338 blocks / 1,825 wires from BPA10019287)
      const int idx12 = combo->findData(-12);
      require(idx12 >= 0, "Scale combo must contain preset -12");
      combo->setCurrentIndex(idx12);
      QApplication::processEvents();
      require(cw->block_count() == 1338 && cw->conn_count() == 1825,
              "Preset -12 must load exact 1,338 blocks and 1,825 wires");
      auto median_wire_span = [&](const localroute::LocalOrthogonalRouter& v) {
        std::vector<double> dists;
        dists.reserve(v.all_conns().size());
        const auto& bm = v.all_blocks();
        for (const auto& ckv : v.all_conns()) {
          const localroute::Rect& ra = bm.at(ckv.second.src).rect;
          const localroute::Rect& rb = bm.at(ckv.second.dst).rect;
          const double dx = 0.5 * (ra.l + ra.r) - 0.5 * (rb.l + rb.r);
          const double dy = 0.5 * (ra.t + ra.b) - 0.5 * (rb.t + rb.b);
          dists.push_back(std::hypot(dx, dy));
        }
        std::sort(dists.begin(), dists.end());
        return dists.empty() ? 0.0 : dists[dists.size() / 2];
      };
      const double p50_before = median_wire_span(cw->router_view());
      auto verify_borderless_center_pins = [&](const char* stage_msg) {
        for (const auto& kv : cw->router_view().all_blocks()) {
          const CanvasBlockState* vis = cw->canvas_model().FindBlock(kv.first);
          if (!vis) continue;
          if (vis->type_id == "builtin.power.transmission_line" ||
              vis->type_id == "builtin.power.two_winding_xfmr") {
            for (const localroute::Pin& p : kv.second.pins) {
              const bool lr =
                  (p.dirs & (localroute::kLeft | localroute::kRight)) != 0;
              const double axis_pos = lr ? p.y : p.x;
              require(std::abs(axis_pos - 0.5) < 1e-6, stage_msg);
            }
          }
        }
      };
      verify_borderless_center_pins(
          "Preset -12 line/xfmr pins must be centered on symbol axis before AutoArrange");
      const std::vector<localroute::Pin> hub1_pins_before =
          cw->router_view().block(427).pins;
      QElapsedTimer arrange12_timer;
      arrange12_timer.start();
      cw->ArrangeSystemAutomatically();
      const double arrange12_ms =
          static_cast<double>(arrange12_timer.nsecsElapsed()) / 1e6;
      verify_borderless_center_pins(
          "Preset -12 line/xfmr pins must stay centered on symbol axis after AutoArrange");
      {
        const auto& pblocks = cw->router_view().all_blocks();
        const auto& proutes = cw->router_view().all_routes();
        require(pblocks.size() == 1338,
                "Preset -12 Auto Arrange must retain all 1,338 blocks");
        localroute::SpatialGridIndex idx(256.0);
        double min_l = std::numeric_limits<double>::max();
        double min_t = std::numeric_limits<double>::max();
        double max_r = std::numeric_limits<double>::lowest();
        double max_b = std::numeric_limits<double>::lowest();
        for (const auto& kv : pblocks) {
          const localroute::Rect& r = kv.second.rect;
          require(std::isfinite(r.l) && std::isfinite(r.t) &&
                      std::isfinite(r.r) && std::isfinite(r.b) &&
                      r.l < r.r && r.t < r.b,
                  "Preset -12 rects must be finite and valid");
          min_l = std::min(min_l, r.l);
          min_t = std::min(min_t, r.t);
          max_r = std::max(max_r, r.r);
          max_b = std::max(max_b, r.b);
          idx.Insert(kv.first, r, /*allow_overflow=*/true);
        }
        for (const auto& kv : pblocks) {
          const localroute::Rect& a = kv.second.rect;
          for (localroute::Id peer : idx.Query(a.Pad(1.0))) {
            if (peer <= kv.first) continue;
            const localroute::Rect& b = pblocks.at(peer).rect;
            const bool sep = (a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
                             (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0);
            require(sep,
                    "Preset -12 Auto Arrange must preserve >=1.0 px separation");
          }
        }
        std::size_t valid_cnt = 0;
        std::size_t fallback_cnt = 0;
        for (const auto& rkv : proutes) {
          if (rkv.second.status == localroute::Status::kValid) {
            ++valid_cnt;
          } else {
            ++fallback_cnt;
          }
        }
        const double bbox_w = max_r - min_l;
        const double bbox_h = max_b - min_t;
        const double aspect = (bbox_h > 1e-6) ? (bbox_w / bbox_h) : 0.0;
        const double p50_after = median_wire_span(cw->router_view());
        std::cout << "[RealGrid1338 AutoArrange] elapsed_ms=" << arrange12_ms
                  << " valid_routes=" << valid_cnt << "/" << proutes.size()
                  << " fallback=" << fallback_cnt
                  << " bbox=" << bbox_w << "x" << bbox_h
                  << " aspect=" << aspect
                  << " wire_len_p50_before=" << p50_before
                  << " wire_len_p50_after=" << p50_after << std::endl;
        require(aspect >= 0.45 && aspect <= 2.1,
                "Preset -12 Auto Arrange must balance aspect ratio <= 2.1");
        require(p50_after < p50_before * 0.6,
                "Preset -12 Auto Arrange must substantially shorten median wire span");
        require(cw->Undo(), "Preset -12 Auto Arrange Undo must succeed");
        require(cw->block_count() == 1338 && cw->conn_count() == 1825,
                "Preset -12 Undo must preserve 1,338 blocks and 1,825 wires");
        const auto& hub1_pins_after_undo = cw->router_view().block(427).pins;
        require(hub1_pins_after_undo.size() == hub1_pins_before.size() &&
                    std::equal(hub1_pins_after_undo.begin(),
                               hub1_pins_after_undo.end(),
                               hub1_pins_before.begin(),
                               [](const localroute::Pin& a,
                                  const localroute::Pin& b) {
                                 return a.id == b.id && a.dirs == b.dirs &&
                                        std::abs(a.x - b.x) < 1e-6 &&
                                        std::abs(a.y - b.y) < 1e-6;
                               }),
                "Preset -12 Undo must restore reassigned hub pins atomically");
      }
    }

    // UI Batch 1 (P0-1..P0-3, P1-1..P1-3)
    {
      auto world_to_screen = [&](QPointF w) -> QPointF {
        const QPointF w0 = CanvasTestPeer::StepSmokeScreenToWorld(canvas, QPointF(0.0, 0.0));
        const QPointF w1 = CanvasTestPeer::StepSmokeScreenToWorld(canvas, QPointF(100.0, 0.0));
        const double z = 100.0 / (w1.x() - w0.x());
        return QPointF((w.x() - w0.x()) * z, (w.y() - w0.y()) * z);
      };

      // P0-1: Mixed marquee, mixed delete without dangling, single-block delete preserves dangling, Ctrl+A
      {
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        const localroute::Id b1 =
            canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
        const localroute::Id b2 =
            canvas->AddBlockFromTemplate(basic, QPointF(220.0, 0.0));
        const localroute::Id b3 =
            canvas->AddBlockFromTemplate(basic, QPointF(440.0, 0.0));
        (void)canvas->AddWire(b1, 200, b2, 100);
        (void)canvas->AddWire(b2, 200, b3, 100);
        CanvasAnnotation note;
        note.id = 910;
        note.kind = CanvasAnnotationKind::kNote;
        note.rect = {175.0, -95.0, 265.0, -55.0};
        note.text = "Batch1 Mixed Note";
        canvas->mutable_canvas_model().annotations().push_back(note);

        // Mixed marquee enclosing b2, note, and intersecting both w12 and w23
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(150.0, -110.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(300.0, 70.0));
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(300.0, 70.0), Qt::LeftButton);
        require(canvas->selected_block_count() == 1u &&
                    canvas->selected_conn_count() == 2u &&
                    canvas->selected_annotation_count() == 1u,
                "P0-1: Mixed marquee must select blocks, intersecting wires, and annotations together");

        // Mixed delete must delete selected boundary wires directly without dangling stubs
        canvas->DeleteSelection();
        require(canvas->block_count() == 2u && canvas->conn_count() == 0u &&
                    CanvasTestPeer::StepSmokeDanglingCount(canvas) == 0u &&
                    canvas->canvas_model().annotations().empty(),
                "P0-1: Deleting mixed selection must remove selected boundary wires without dangling stubs");

        require(canvas->Undo() && canvas->block_count() == 3u &&
                    canvas->conn_count() == 2u &&
                    canvas->canvas_model().annotations().size() == 1u,
                "P0-1: Undo after mixed delete must restore blocks, wires, and annotations");

        // Single-block delete (boundary wires unselected) must preserve dangling stub creation
        CanvasTestPeer::StepSmokeSelectBlocks(canvas, {b2});
        canvas->DeleteSelection();
        require(canvas->block_count() == 2u && CanvasTestPeer::StepSmokeDanglingCount(canvas) >= 1u,
                "P0-1: Deleting single block without selecting boundary wires must keep dangling behavior");

        // Ctrl+A must select all blocks, remaining conns, dangling stubs, and annotations
        CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_A, Qt::ControlModifier);
        require(canvas->selected_block_count() == 2u &&
                    canvas->selected_dangling_count() >= 1u &&
                    canvas->selected_annotation_count() == 1u,
                "P0-1: Ctrl+A must select all blocks, dangling stubs, and annotations");

        require(canvas->Undo() && canvas->block_count() == 3u &&
                    canvas->conn_count() == 2u,
                "P0-1: Undo single-block delete must restore model");
        CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_A, Qt::ControlModifier);
        require(canvas->selected_block_count() == 3u &&
                    canvas->selected_conn_count() == 2u &&
                    canvas->selected_annotation_count() == 1u,
                "P0-1: Ctrl+A must select all blocks, wires, and annotations together");
      }

      // P0-2: Dangling endpoint drag-move, drag-reconnect, and bidirectional click-connect
      {
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        const localroute::Id s1 =
            canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
        const localroute::Id s2 =
            canvas->AddBlockFromTemplate(basic, QPointF(220.0, 0.0));
        const localroute::Id s3 =
            canvas->AddBlockFromTemplate(basic, QPointF(440.0, 0.0));
        (void)canvas->AddWire(s1, 200, s2, 100);
        (void)canvas->AddWire(s2, 200, s3, 100);
        CanvasTestPeer::StepSmokeSelectBlocks(canvas, {s2});
        canvas->DeleteSelection();

        auto find_s1_stub = [&]() -> std::pair<bool, CanvasDanglingSignal> {
          for (const CanvasDanglingSignal& d :
               canvas->canvas_model().dangling_signals()) {
            if (d.attached_block_id == s1 && d.points.size() >= 2) {
              return {true, d};
            }
          }
          return {false, CanvasDanglingSignal{}};
        };
        auto stub0 = find_s1_stub();
        require(stub0.first, "P0-2: Expected dangling stub from s1 after deleting s2");
        const std::size_t dg_before = CanvasTestPeer::StepSmokeDanglingCount(canvas);
        const localroute::Point orig_end = stub0.second.points.back();

        // 1) Drag dangling free end to empty canvas space & Undo
        const QPointF drag_empty(orig_end.x + 25.0, orig_end.y + 75.0);
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(orig_end.x, orig_end.y), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, drag_empty);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, drag_empty, Qt::LeftButton);
        auto stub1 = find_s1_stub();
        require(stub1.first && CanvasTestPeer::StepSmokeDanglingCount(canvas) == dg_before &&
                    (std::abs(stub1.second.points.back().x - orig_end.x) > 5.0 ||
                     std::abs(stub1.second.points.back().y - orig_end.y) > 5.0),
                "P0-2: Dragging dangling free end to blank space must update its endpoint");
        require(canvas->Undo(), "P0-2: Undo dangling endpoint move must succeed");
        auto stub_undone = find_s1_stub();
        require(stub_undone.first &&
                    std::abs(stub_undone.second.points.back().x - orig_end.x) < 1e-3 &&
                    std::abs(stub_undone.second.points.back().y - orig_end.y) < 1e-3,
                "P0-2: Undo must restore original dangling endpoint position");

        // 2) Drag dangling free end onto compatible input port s3:100 & single Undo
        const localroute::Point s3_in =
            canvas_geometry::PinPos(canvas->router_view().block(s3), 100);
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(orig_end.x, orig_end.y), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(s3_in.x, s3_in.y));
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(s3_in.x, s3_in.y), Qt::LeftButton);
        require(CanvasTestPeer::StepSmokeDanglingCount(canvas) == dg_before - 1 &&
                    canvas->conn_count() == 1u,
                "P0-2: Dropping dangling free end onto compatible port must connect wire");
        require(canvas->Undo() &&
                    CanvasTestPeer::StepSmokeDanglingCount(canvas) == dg_before &&
                    canvas->conn_count() == 0u,
                "P0-2: Single Undo must revert dangling reconnect atomically");

        // 3a) Click-connect: compatible port s3:100 -> dangling free end
        canvas->ClearSelection();
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(s3_in.x, s3_in.y), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(s3_in.x, s3_in.y), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(orig_end.x, orig_end.y), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(orig_end.x, orig_end.y), Qt::LeftButton);
        require(CanvasTestPeer::StepSmokeDanglingCount(canvas) == dg_before - 1 &&
                    canvas->conn_count() == 1u,
                "P0-2: Click-connect (port -> dangling free end) must create wire");
        require(canvas->Undo() &&
                    CanvasTestPeer::StepSmokeDanglingCount(canvas) == dg_before &&
                    canvas->conn_count() == 0u,
                "P0-2: Undo after port->dangling click-connect must succeed");

        // 3b) Click-connect: dangling free end -> compatible port s3:100
        canvas->ClearSelection();
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(orig_end.x, orig_end.y), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(orig_end.x, orig_end.y), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(s3_in.x, s3_in.y), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(s3_in.x, s3_in.y), Qt::LeftButton);
        require(CanvasTestPeer::StepSmokeDanglingCount(canvas) == dg_before - 1 &&
                    canvas->conn_count() == 1u,
                "P0-2: Click-connect (dangling free end -> port) must create wire");
      }

      // P0-3 & P1-3: 2-level branch tree topology select, non-bleeding highlight,
      // subtree delete, plus signal action bar multi-select & click anchoring
      {
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        const localroute::Id root =
            canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
        const localroute::Id leaf0 =
            canvas->AddBlockFromTemplate(basic, QPointF(420.0, -140.0));
        const localroute::Id leaf1 =
            canvas->AddBlockFromTemplate(basic, QPointF(420.0, 140.0));
        const localroute::Id leaf2 =
            canvas->AddBlockFromTemplate(basic, QPointF(420.0, 260.0));
        const localroute::Id w0 = canvas->AddWire(root, 200, leaf0, 100);
        const localroute::Id w1 = canvas->AddWire(root, 200, leaf1, 100);
        const localroute::Id w2 = canvas->AddWire(root, 200, leaf2, 100);
        QApplication::processEvents();

        const auto& pts0 = canvas->router_view().all_routes().at(w0).points;
        const auto& pts1 = canvas->router_view().all_routes().at(w1).points;
        const auto& pts2 = canvas->router_view().all_routes().at(w2).points;

        auto point_on_route = [](const std::vector<localroute::Point>& pts,
                                 const localroute::Point& p) -> bool {
          for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
            const double min_x = std::min(pts[i].x, pts[i + 1].x) - 0.5;
            const double max_x = std::max(pts[i].x, pts[i + 1].x) + 0.5;
            const double min_y = std::min(pts[i].y, pts[i + 1].y) - 0.5;
            const double max_y = std::max(pts[i].y, pts[i + 1].y) + 0.5;
            if (p.x >= min_x && p.x <= max_x && p.y >= min_y && p.y <= max_y) {
              if (std::abs(pts[i].x - pts[i + 1].x) <= 0.5 ||
                  std::abs(pts[i].y - pts[i + 1].y) <= 0.5) {
                return true;
              }
            }
          }
          return false;
        };

        auto find_probe_point =
            [&](const std::vector<localroute::Point>& owner, bool need_0,
                bool need_1, bool need_2) -> std::pair<bool, QPointF> {
          for (std::size_t i = 0; i + 1 < owner.size(); ++i) {
            const double dx = owner[i + 1].x - owner[i].x;
            const double dy = owner[i + 1].y - owner[i].y;
            if (std::hypot(dx, dy) < 16.0) continue;
            for (double t : {0.5, 0.25, 0.75}) {
              const localroute::Point cand{owner[i].x + dx * t,
                                           owner[i].y + dy * t};
              if (point_on_route(pts0, cand) == need_0 &&
                  point_on_route(pts1, cand) == need_1 &&
                  point_on_route(pts2, cand) == need_2) {
                return {true, QPointF(cand.x, cand.y)};
              }
            }
          }
          return {false, QPointF()};
        };

        const auto trunk_probe = find_probe_point(pts0, true, true, true);
        const auto leaf2_probe = find_probe_point(pts2, false, false, true);
        require(trunk_probe.first && leaf2_probe.first,
                "P0-3: Branch tree must expose shared upstream trunk and unique leaf2 segment");

        // Click upstream trunk -> selects full downstream tree (3 wires)
        CanvasTestPeer::StepSmokeMousePress(canvas, trunk_probe.second, Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, trunk_probe.second, Qt::LeftButton);
        QApplication::processEvents();
        require(canvas->selected_conn_count() == 3u,
                "P0-3: Clicking upstream trunk must select entire downstream branch tree");

        // P1-3: Signal action bar remains visible on branch-tree multi-select
        require(canvas->action_bar() && canvas->action_bar()->isVisible(),
                "P1-3: Signal action bar must remain visible when branch tree is selected");
        const QPointF trunk_screen = world_to_screen(trunk_probe.second);
        const QPoint trunk_bar_center = canvas->action_bar()->geometry().center();
        require(std::abs(trunk_bar_center.x() - trunk_screen.x()) < 160.0 &&
                    std::abs(trunk_bar_center.y() - trunk_screen.y()) < 140.0,
                "P1-3: Signal action bar must anchor near clicked upstream trunk position");

        // Mid sub-trunk shared by level-1 subtree {w1, w2}
        const auto sub_probe = find_probe_point(pts1, false, true, true);
        require(sub_probe.first,
                "P0-3: Branch tree must expose level-1 sub-trunk shared by w1 and w2");
        CanvasTestPeer::StepSmokeMousePress(canvas, sub_probe.second, Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, sub_probe.second, Qt::LeftButton);
        require(canvas->selected_conn_count() == 2u &&
                    canvas->highlighted_conns().count(w1) == 1u &&
                    canvas->highlighted_conns().count(w2) == 1u,
                "P0-3: Clicking level-1 sub-trunk must select {w1, w2} subtree only");

        // Click unique leaf segment of w2 -> selects w2 only, anchored near leaf2_probe
        CanvasTestPeer::StepSmokeMousePress(canvas, leaf2_probe.second, Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, leaf2_probe.second, Qt::LeftButton);
        QApplication::processEvents();
        require(canvas->selected_conn_count() == 1u &&
                    canvas->highlighted_conns().count(w2) == 1u,
                "P0-3: Clicking leaf2 segment must select only w2");
        require(canvas->action_bar() && canvas->action_bar()->isVisible(),
                "P1-3: Signal action bar must be visible when leaf2 segment is selected");
        {
          const QPoint leaf_bar_center = canvas->action_bar()->geometry().center();
          const QPointF leaf_screen = world_to_screen(leaf2_probe.second);
          require(std::abs(leaf_bar_center.x() - leaf_screen.x()) < 160.0 &&
                      leaf_bar_center.x() > trunk_bar_center.x() + 40,
                  "P1-3: Signal action bar must move to newly clicked downstream segment");
        }

        // Verify non-bleed highlight rendering: upstream trunk has NO selection-blue pixels
        // while selected leaf2 segment DOES have selection-blue pixels.
        const QImage rendered = canvas->grab().toImage();
        auto has_selection_blue_near = [&](QPointF world_pt) -> bool {
          const QPointF sp = world_to_screen(world_pt);
          const qreal dpr = rendered.devicePixelRatio();
          const int cx = static_cast<int>(std::lround(sp.x() * dpr));
          const int cy = static_cast<int>(std::lround(sp.y() * dpr));
          const int span = static_cast<int>(std::ceil(6.0 * dpr));
          for (int dy = -span; dy <= span; ++dy) {
            for (int dx = -span; dx <= span; ++dx) {
              const int px = cx + dx;
              const int py = cy + dy;
              if (px < 0 || py < 0 || px >= rendered.width() ||
                  py >= rendered.height()) {
                continue;
              }
              const QColor c = rendered.pixelColor(px, py);
              if (c.blue() > c.red() + 45 && c.blue() > 150) {
                return true;
              }
            }
          }
          return false;
        };
        require(!has_selection_blue_near(trunk_probe.second),
                "P0-3: Selecting leaf branch must NOT bleed blue highlight onto upstream trunk");
        require(has_selection_blue_near(leaf2_probe.second),
                "P0-3: Selected leaf branch segment must render blue highlight");

        // Subtree delete removes only w2 and preserves w0, w1
        canvas->DeleteSelection();
        require(canvas->conn_count() == 2u &&
                    canvas->router_view().all_conns().count(w0) == 1u &&
                    canvas->router_view().all_conns().count(w1) == 1u &&
                    canvas->router_view().all_conns().count(w2) == 0u,
                "P0-3: Subtree delete must preserve unselected upstream trunk and sibling branches");
        require(canvas->Undo() && canvas->conn_count() == 3u,
                "P0-3: Undo after subtree delete must restore deleted branch");
      }

      // P1-1: Selecting crossing vertical/horizontal wire retains Tunnel & Hop gaps
      {
        canvas->LoadTopology(0);
        const localroute::Id xh_l =
            canvas->AddBlockFromTemplate(basic, QPointF(-160.0, 0.0));
        const localroute::Id xh_r =
            canvas->AddBlockFromTemplate(basic, QPointF(160.0, 0.0));
        BlockTemplate v_blk = basic;
        v_blk.left_pins = 0;
        v_blk.right_pins = 0;
        v_blk.top_pins = 1;
        v_blk.bottom_pins = 1;
        const localroute::Id xh_t =
            canvas->AddBlockFromTemplate(v_blk, QPointF(0.0, -160.0));
        const localroute::Id xh_b =
            canvas->AddBlockFromTemplate(v_blk, QPointF(0.0, 160.0));
        const localroute::Id wh = canvas->AddWire(xh_l, 200, xh_r, 100);
        const localroute::Id wv = canvas->AddWire(xh_t, 400, xh_b, 300);
        canvas->ResetLocalView();

        CanvasTestPeer::StepSmokeSelectConns(canvas, {wv});
        canvas->SetCrossStyle(CrossStyle::kTunnel);
        (void)canvas->grab();
        require(CanvasTestPeer::StepSmokeCrossingFadeCount(canvas) > 0u,
                "P1-1: Selecting vertical crossing wire must preserve Tunnel crossing gap");
        canvas->SetCrossStyle(CrossStyle::kHop);
        (void)canvas->grab();
        require(CanvasTestPeer::StepSmokeHopCount(canvas) > 0u,
                "P1-1: Selecting vertical crossing wire must preserve Hop jump arc");

        CanvasTestPeer::StepSmokeSelectConns(canvas, {wh});
        canvas->SetCrossStyle(CrossStyle::kTunnel);
        (void)canvas->grab();
        require(CanvasTestPeer::StepSmokeCrossingFadeCount(canvas) > 0u,
                "P1-1: Selecting horizontal crossing wire must preserve Tunnel crossing gap");
        canvas->SetCrossStyle(CrossStyle::kHop);
        (void)canvas->grab();
        require(CanvasTestPeer::StepSmokeHopCount(canvas) > 0u,
                "P1-1: Selecting horizontal crossing wire must preserve Hop jump arc");
        canvas->SetCrossStyle(CrossStyle::kTunnel);
      }

      // P1-2: Zero cid%8 fabrication & real topology Ctrl+D UpdateDiagram
      {
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        BlockTemplate bus_tmpl = basic;
        bus_tmpl.name = QStringLiteral("Bus Creator");
        bus_tmpl.block_name = bus_tmpl.name;
        bus_tmpl.kind = BlockKind::kBusCreator;
        bus_tmpl.shape = BlockShape::kNarrowBar;
        bus_tmpl.width = ThemeTokens::kMuxBarWorldWidthPx;
        bus_tmpl.height = 60.0;
        bus_tmpl.left_pins = 2;
        bus_tmpl.right_pins = 1;
        const localroute::Id bc =
            canvas->AddBlockFromTemplate(bus_tmpl, QPointF(0.0, 0.0));
        const localroute::Id scalar_src =
            canvas->AddBlockFromTemplate(basic, QPointF(0.0, 140.0));
        const localroute::Id dst1 =
            canvas->AddBlockFromTemplate(basic, QPointF(240.0, 0.0));
        const localroute::Id dst2 =
            canvas->AddBlockFromTemplate(basic, QPointF(240.0, 140.0));
        const localroute::Id bus_w = canvas->AddWire(bc, 200, dst1, 100);
        const localroute::Id scalar_w =
            canvas->AddWire(scalar_src, 200, dst2, 100);

        const CanvasSignalState* bw_before =
            canvas->canvas_model().FindSignal(bus_w);
        const CanvasSignalState* sw_before =
            canvas->canvas_model().FindSignal(scalar_w);
        require((!bw_before || bw_before->type == SignalType::kScalar) &&
                    (!sw_before ||
                     (sw_before->type == SignalType::kScalar &&
                      sw_before->breakpoint == BreakpointState::kNone)),
                "P1-2: Newly created Bus Creator/scalar wires must start scalar without cid%8 fabrication");

        // Toggle Logging on scalar_w only via action bar
        CanvasTestPeer::StepSmokeSelectConns(canvas, {scalar_w});
        CanvasTestPeer::StepSmokeActionBarCommand(canvas, QStringLiteral("toggle_log"));
        const CanvasSignalState* sw_logged =
            canvas->canvas_model().FindSignal(scalar_w);
        const CanvasSignalState* bw_unlogged =
            canvas->canvas_model().FindSignal(bus_w);
        require(sw_logged && sw_logged->logged &&
                    (!bw_unlogged || !bw_unlogged->logged) &&
                    !canvas->compilation_visual_preview_enabled(),
                "P1-2: Signal Logging toggle must mark only selected wire without triggering global preview");

        // Ctrl+D Update Diagram infers Bus Creator output as kVirtualBus while scalar stays kScalar
        CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_D, Qt::ControlModifier);
        const CanvasSignalState* bw_after =
            canvas->canvas_model().FindSignal(bus_w);
        const CanvasSignalState* sw_after =
            canvas->canvas_model().FindSignal(scalar_w);
        require(bw_after && bw_after->type == SignalType::kVirtualBus &&
                    sw_after && sw_after->type == SignalType::kScalar &&
                    sw_after->logged,
                "P1-2: Ctrl+D Update Diagram must promote Bus Creator output to kVirtualBus and preserve scalar type");

        // Review P0-2: Preserve explicit kWide/kControl, propagate Goto->From, and zero preview fabrication
        const localroute::Id w_wide = canvas->AddWire(scalar_src, 200, dst1, 100);
        const localroute::Id w_ctrl = canvas->AddWire(scalar_src, 200, dst2, 100);
        canvas->mutable_canvas_model().EnsureSignal(w_wide).type =
            SignalType::kWide;
        canvas->mutable_canvas_model().EnsureSignal(w_ctrl).type =
            SignalType::kControl;
        CanvasTestPeer::StepSmokeSelectConns(canvas, {bus_w});
        CanvasTestPeer::StepSmokeActionBarCommand(canvas, QStringLiteral("convert_goto_from"));
        CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_D, Qt::ControlModifier);
        const CanvasSignalState* wide_after =
            canvas->canvas_model().FindSignal(w_wide);
        const CanvasSignalState* ctrl_after =
            canvas->canvas_model().FindSignal(w_ctrl);
        require(wide_after && wide_after->type == SignalType::kWide &&
                    ctrl_after && ctrl_after->type == SignalType::kControl,
                "Review P0-2: UpdateDiagram must preserve manual kWide and kControl signal types");
        int virtual_bus_count = 0;
        for (const auto& ckv : canvas->router_view().all_conns()) {
          if (ckv.second.src == bc ||
              (canvas->canvas_model().FindBlock(ckv.second.src) &&
               canvas->canvas_model().FindBlock(ckv.second.src)->shape ==
                   BlockShape::kFrom)) {
            const CanvasSignalState* gs =
                canvas->canvas_model().FindSignal(ckv.first);
            if (gs && gs->type == SignalType::kVirtualBus) {
              ++virtual_bus_count;
            }
          }
        }
        require(virtual_bus_count == 2,
                "Review P0-2: UpdateDiagram after ConvertWireToGotoFrom must propagate kVirtualBus across Goto->From");
        canvas->SetCompilationVisualPreviewEnabled(true);
        (void)canvas->grab();
        const auto& model_const = canvas->canvas_model();
        const auto& conns_const = canvas->router_view().all_conns();
        const CanvasSignalState rendered_scalar =
            canvas_render_internal::ResolveRenderSignal(
                model_const, scalar_w,
                canvas->compilation_visual_preview_enabled());
        const CanvasSignalState rendered_wide =
            canvas_render_internal::ResolveRenderSignal(
                model_const, w_wide,
                canvas->compilation_visual_preview_enabled());
        require(rendered_scalar.type == SignalType::kScalar &&
                    rendered_scalar.domain == PhysicalDomain::kNone &&
                    rendered_scalar.breakpoint == BreakpointState::kNone &&
                    rendered_scalar.sample_time.empty() &&
                    !canvas_render_internal::IsCompiledCustomWire(
                        model_const, conns_const, scalar_w,
                        canvas->compilation_visual_preview_enabled()),
                "Review P1-10: Compilation Visual Preview render path must keep scalar wires as kScalar without cid%8 fabrication");
        require(rendered_wide.type == SignalType::kWide &&
                    canvas_render_internal::IsCompiledCustomWire(
                        model_const, conns_const, w_wide,
                        canvas->compilation_visual_preview_enabled()),
                "Review P1-10: Compilation Visual Preview render path must preserve explicit kWide custom wire state");
        int rendered_virtual_bus = 0;
        for (const auto& ckv : conns_const) {
          if (ckv.second.src == bc ||
              (model_const.FindBlock(ckv.second.src) &&
               model_const.FindBlock(ckv.second.src)->shape ==
                   BlockShape::kFrom)) {
            const CanvasSignalState rsig =
                canvas_render_internal::ResolveRenderSignal(
                    model_const, ckv.first,
                    canvas->compilation_visual_preview_enabled());
            if (rsig.type == SignalType::kVirtualBus &&
                canvas_render_internal::IsCompiledCustomWire(
                    model_const, conns_const, ckv.first,
                    canvas->compilation_visual_preview_enabled())) {
              ++rendered_virtual_bus;
            }
          }
        }
        require(rendered_virtual_bus == 2,
                "Review P1-10: Compilation Visual Preview render path must reflect Goto->From kVirtualBus topology");
        canvas->SetCompilationVisualPreviewEnabled(false);
      }

      // P1-3 Edge Flip: ActionBar near viewport top edge flips below target instead of clamping over it
      {
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        const QPointF top_world =
            CanvasTestPeer::StepSmokeScreenToWorld(canvas, QPointF(500.0, 22.0));
        const localroute::Id top_blk =
            canvas->AddBlockFromTemplate(basic, top_world);
        CanvasTestPeer::StepSmokeSelectBlocks(canvas, {top_blk});
        QApplication::processEvents();
        require(canvas->action_bar() && canvas->action_bar()->isVisible(),
                "P1-3: Top-edge selected block must show action bar");
        const localroute::Rect br = canvas->router_view().block(top_blk).rect;
        const QPointF blk_bottom_screen =
            world_to_screen(QPointF(0.5 * (br.l + br.r), br.b));
        require(canvas->action_bar()->geometry().top() >=
                    static_cast<int>(std::floor(blk_bottom_screen.y())) - 4,
                "P1-3: Action bar near viewport top edge must flip below target block");
      }

      // Review P0-1 & P1-2 & P1-4 & Area/Signal ActionBar isolation:
      {
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        const localroute::Id b1 =
            canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
        const localroute::Id b2 =
            canvas->AddBlockFromTemplate(basic, QPointF(220.0, 0.0));
        const localroute::Id w12 = canvas->AddWire(b1, 200, b2, 100);
        CanvasAnnotation note;
        note.id = 925;
        note.kind = CanvasAnnotationKind::kNote;
        note.rect = {-40.0, -90.0, 40.0, -55.0};
        note.text = "Keep On Cut";
        canvas->mutable_canvas_model().annotations().push_back(note);
        CanvasAnnotation area;
        area.id = 926;
        area.kind = CanvasAnnotationKind::kArea;
        area.rect = {-55.0, -125.0, 60.0, 42.0};
        area.text = "Keep Area On Cut";
        canvas->mutable_canvas_model().annotations().push_back(area);

        auto find_ann_rect = [&](localroute::Id id,
                                 localroute::Rect* out) -> bool {
          for (const CanvasAnnotation& a : canvas->canvas_model().annotations()) {
            if (a.id == id) {
              if (out) *out = a.rect;
              return true;
            }
          }
          return false;
        };

        // Select mixed {b1, note(925), area(926)} via marquee enclosing all three
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(-65.0, -135.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(70.0, 52.0));
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(70.0, 52.0), Qt::LeftButton);
        require(canvas->selected_block_count() == 1u &&
                    canvas->selected_annotation_count() == 1u &&
                    canvas->selected_areas().count(926u) == 1u,
                "Review P1-2: Mixed marquee must select block, kNote, and kArea together");

        // P1-4: Mixed selection must NOT report single-block or single-conn
        localroute::Id dummy_id = 0;
        require(!canvas->GetSingleSelectedBlockId(&dummy_id) &&
                    !canvas->GetSingleSelectedConnId(&dummy_id),
                "Review P1-4: Mixed selection must not report single-block/conn selection");

        // P1-2: Dragging selected note moves block, kNote, AND kArea together, and Undo restores all three
        const double b1_l0 = canvas->router_view().block(b1).rect.l;
        localroute::Rect note_r0{};
        localroute::Rect area_r0{};
        require(find_ann_rect(925u, &note_r0) && find_ann_rect(926u, &area_r0),
                "Expected note 925 and area 926 before mixed drag");
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, -72.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(40.0, -72.0));
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(40.0, -72.0), Qt::LeftButton);
        localroute::Rect note_after_drag{};
        localroute::Rect area_after_drag{};
        require(find_ann_rect(925u, &note_after_drag) &&
                    find_ann_rect(926u, &area_after_drag) &&
                    std::abs((canvas->router_view().block(b1).rect.l - b1_l0) -
                             40.0) < 6.0 &&
                    std::abs((note_after_drag.l - note_r0.l) - 40.0) < 6.0 &&
                    std::abs((area_after_drag.l - area_r0.l) - 40.0) < 6.0,
                "Review P1-2: Dragging in mixed selection must move block, kNote, and kArea together");
        require(canvas->Undo() &&
                    find_ann_rect(925u, &note_after_drag) &&
                    find_ann_rect(926u, &area_after_drag) &&
                    std::abs(canvas->router_view().block(b1).rect.l - b1_l0) <
                        1e-6 &&
                    std::abs(note_after_drag.l - note_r0.l) < 1e-6 &&
                    std::abs(area_after_drag.l - area_r0.l) < 1e-6,
                "Review P1-2: Undo of mixed drag must restore block, kNote, and kArea together");

        // P1-2: Keyboard nudge moves block, kNote, AND kArea, and Undo restores all three
        CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Right);
        require(find_ann_rect(925u, &note_after_drag) &&
                    find_ann_rect(926u, &area_after_drag) &&
                    canvas->router_view().block(b1).rect.l > b1_l0 + 0.5 &&
                    note_after_drag.l > note_r0.l + 0.5 &&
                    area_after_drag.l > area_r0.l + 0.5,
                "Review P1-2: Arrow nudge in mixed selection must translate kNote and kArea with block");
        require(canvas->Undo() &&
                    find_ann_rect(925u, &note_after_drag) &&
                    find_ann_rect(926u, &area_after_drag) &&
                    std::abs(note_after_drag.l - note_r0.l) < 1e-6 &&
                    std::abs(area_after_drag.l - area_r0.l) < 1e-6,
                "Review P1-2: Undo after mixed nudge must restore kNote and kArea");

        // P0-1: CutSelection + Paste must preserve uncopied kNote AND kArea and leave clean selection
        CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_A, Qt::ControlModifier);
        canvas->CutSelection();
        require(canvas->block_count() == 0u &&
                    canvas->canvas_model().annotations().size() == 2u &&
                    find_ann_rect(925u, &note_after_drag) &&
                    find_ann_rect(926u, &area_after_drag),
                "Review P0-1: CutSelection must preserve uncopied kNote and kArea without data loss");
        canvas->PasteSelection();
        require(canvas->block_count() == 2u &&
                    canvas->selected_block_count() == 2u &&
                    canvas->selected_annotation_count() == 0u &&
                    canvas->selected_areas().empty() &&
                    canvas->selected_conn_count() == 0u &&
                    canvas->selected_dangling_count() == 0u,
                "Review P0-1: PasteSelection must clear stale annotation/area/conn/dangling selection");

        // Signal + Annotation ActionBar isolation: 1 signal alone shows bar; + Shift+Click kNote hides kSignalLine bar
        require(canvas->Undo() && canvas->Undo(),
                "Expected Undo of Paste and Cut to restore b1, b2, w12, note, and area");
        CanvasTestPeer::StepSmokeSelectConns(canvas, {w12});
        QApplication::processEvents();
        require(canvas->action_bar() && canvas->action_bar()->isVisible(),
                "Single selected wire w12 must display kSignalLine action bar");
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, -72.0), Qt::LeftButton,
                                    Qt::ShiftModifier);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(0.0, -72.0), Qt::LeftButton,
                                      Qt::ShiftModifier);
        QApplication::processEvents();
        require(canvas->selected_conn_count() == 1u &&
                    canvas->selected_annotation_count() == 1u &&
                    canvas->action_bar() && !canvas->action_bar()->isVisible(),
                "Signal + kNote mixed selection must keep kSignalLine action bar hidden");

        // Single-Area delete must not delete another selected kNote
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, -72.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(0.0, -72.0), Qt::LeftButton);
        require(canvas->selected_annotation_count() == 1u,
                "Clicking kNote 925 must select it");
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(-20.0, -118.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(-20.0, -118.0), Qt::LeftButton);
        canvas->DeleteSelection();
        require(!find_ann_rect(926u, &area_after_drag) &&
                    find_ann_rect(925u, &note_after_drag) &&
                    canvas->canvas_model().annotations().size() == 1u,
                "Deleting single Area must remove Area 926 while preserving kNote 925");
      }

      // Review P1-5, P1-6, P1-7, P1-8:
      {
        // P1-5: Dropping output dangling endpoint onto incompatible output pin refuses overwrite
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        const localroute::Id da =
            canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
        const localroute::Id db =
            canvas->AddBlockFromTemplate(basic, QPointF(220.0, 0.0));
        const localroute::Id dc =
            canvas->AddBlockFromTemplate(basic, QPointF(420.0, 0.0));
        (void)canvas->AddWire(da, 200, db, 100);
        CanvasTestPeer::StepSmokeSelectBlocks(canvas, {db});
        canvas->DeleteSelection();
        require(CanvasTestPeer::StepSmokeDanglingCount(canvas) == 1u,
                "Review P1-5: Deleting downstream block creates output dangling stub");
        const localroute::Point orig_end =
            canvas->canvas_model().dangling_signals().front().points.back();
        const localroute::Point bad_out_pin =
            canvas_geometry::PinPos(canvas->router_view().block(dc), 200);
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(orig_end.x, orig_end.y),
                                    Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(bad_out_pin.x, bad_out_pin.y));
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(bad_out_pin.x, bad_out_pin.y),
                                      Qt::LeftButton);
        require(CanvasTestPeer::StepSmokeDanglingCount(canvas) == 1u &&
                    canvas->conn_count() == 0u &&
                    std::abs(canvas->canvas_model()
                                 .dangling_signals()
                                 .front()
                                 .points.back()
                                 .x -
                             orig_end.x) < 1e-3,
                "Review P1-5: Dropping dangling free end onto incompatible pin must cancel move cleanly");

        // P1-6: Undo after deleting target cancels active click-connect & prunes stale selection
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(orig_end.x, orig_end.y),
                                    Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(orig_end.x, orig_end.y),
                                      Qt::LeftButton);
        // Undo deleting db removes the dangling stub while dangling click-connect was active
        require(canvas->Undo(), "Review P1-6: Undo restore of db must succeed");
        // Verify dangling stub is gone and clicking dc:100 does NOT trigger stale dangling connection
        const localroute::Point dc_in =
            canvas_geometry::PinPos(canvas->router_view().block(dc), 100);
        const std::size_t conns_after_undo = canvas->conn_count();
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(dc_in.x, dc_in.y), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(dc_in.x, dc_in.y),
                                      Qt::LeftButton);
        require(canvas->conn_count() == conns_after_undo &&
                    canvas->selected_dangling_count() == 0u &&
                    canvas->selected_annotation_count() == 0u,
                "Review P1-6: Undo removing active dangling click-connect target must cancel click-connect and prune stale selection");

        // Also verify port click-connect resets when source block is undone
        const localroute::Id tmp_src =
            canvas->AddBlockFromTemplate(basic, QPointF(0.0, 140.0));
        const localroute::Point tmp_out =
            canvas_geometry::PinPos(canvas->router_view().block(tmp_src), 200);
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(tmp_out.x, tmp_out.y),
                                    Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(tmp_out.x, tmp_out.y),
                                      Qt::LeftButton);
        require(canvas->Undo(), "Review P1-6: Undo adding tmp_src must succeed");
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(dc_in.x, dc_in.y), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(dc_in.x, dc_in.y),
                                      Qt::LeftButton);
        require(canvas->conn_count() == conns_after_undo &&
                    canvas->selected_blocks().count(tmp_src) == 0u,
                "Review P1-6: Undo removing active port click-connect source must cancel click-connect and prune block selection");

        // P1-7 & P1-8: Solder-joint downstream click doesn't grab sibling, and trimmed start ignores reattach handle
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        const localroute::Id root =
            canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
        const localroute::Id l1 =
            canvas->AddBlockFromTemplate(basic, QPointF(420.0, 140.0));
        const localroute::Id l2 =
            canvas->AddBlockFromTemplate(basic, QPointF(420.0, 260.0));
        const localroute::Id lw1 = canvas->AddWire(root, 200, l1, 100);
        const localroute::Id lw2 = canvas->AddWire(root, 200, l2, 100);
        const auto& r1 = canvas->router_view().all_routes().at(lw1).points;
        const auto& r2 = canvas->router_view().all_routes().at(lw2).points;
        // Find junction where r2 first diverges from r1
        QPointF div_click;
        bool found_div = false;
        for (std::size_t i = 0; i + 1 < r2.size(); ++i) {
          const double len = std::hypot(r2[i + 1].x - r2[i].x,
                                        r2[i + 1].y - r2[i].y);
          if (len < 10.0) continue;
          const localroute::Point dir{(r2[i + 1].x - r2[i].x) / len,
                                      (r2[i + 1].y - r2[i].y) / len};
          const QPointF cand(r2[i].x + dir.x * 1.2, r2[i].y + dir.y * 1.2);
          bool on_r1 = false;
          for (std::size_t j = 0; j + 1 < r1.size(); ++j) {
            if (cand.x() >= std::min(r1[j].x, r1[j + 1].x) - 0.1 &&
                cand.x() <= std::max(r1[j].x, r1[j + 1].x) + 0.1 &&
                cand.y() >= std::min(r1[j].y, r1[j + 1].y) - 0.1 &&
                cand.y() <= std::max(r1[j].y, r1[j + 1].y) + 0.1) {
              on_r1 = true;
              break;
            }
          }
          if (!on_r1) {
            div_click = cand;
            found_div = true;
            break;
          }
        }
        require(found_div,
                "Review P1-7: Must find downstream point 1.2px past branch junction on lw2");
        CanvasTestPeer::StepSmokeMousePress(canvas, div_click, Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, div_click, Qt::LeftButton);
        require(canvas->selected_conn_count() == 1u &&
                    canvas->highlighted_conns().count(lw2) == 1u,
                "Review P1-7: Clicking 1.2px past solder junction must select only lw2");
        // Render so last_trimmed_hi_conns_ marks lw2 trimmed, then attempt drag at root:200 start handle
        (void)canvas->grab();
        const localroute::Point root_out =
            canvas_geometry::PinPos(canvas->router_view().block(root), 200);
        const localroute::Point l1_in =
            canvas_geometry::PinPos(canvas->router_view().block(l1), 100);
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(root_out.x, root_out.y),
                                    Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(l1_in.x, l1_in.y));
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(l1_in.x, l1_in.y),
                                      Qt::LeftButton);
        require(canvas->router_view().all_conns().count(lw2) == 1u &&
                    canvas->router_view().all_conns().at(lw2).src == root &&
                    canvas->router_view().all_conns().at(lw2).dst == l2,
                "Review P1-8: Pressing upstream pin of trimmed lw2 must NOT trigger ghost start reattach");
      }
    }

    // UI Batch 2 (B2-1..B2-5)
    {
      canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
      // B2-1: Topological signal dimension derivation, overlay rendering & save/load
      {
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        BlockTemplate src_tmpl;
        src_tmpl.name = QStringLiteral("Constant");
        src_tmpl.shape = BlockShape::kStandardRect;
        src_tmpl.left_pins = 0;
        src_tmpl.right_pins = 1;
        src_tmpl.width = 60.0;
        src_tmpl.height = 40.0;
        BlockTemplate bus_tmpl;
        bus_tmpl.name = QStringLiteral("Bus Creator");
        bus_tmpl.kind = BlockKind::kBusCreator;
        bus_tmpl.shape = BlockShape::kNarrowBar;
        bus_tmpl.left_pins = 2;
        bus_tmpl.right_pins = 1;
        bus_tmpl.width = 10.0;
        bus_tmpl.height = 60.0;
        BlockTemplate goto_tmpl;
        goto_tmpl.name = QStringLiteral("Goto");
        goto_tmpl.kind = BlockKind::kGoto;
        goto_tmpl.shape = BlockShape::kGoto;
        goto_tmpl.left_pins = 1;
        goto_tmpl.right_pins = 0;
        goto_tmpl.width = 74.0;
        goto_tmpl.height = 34.0;
        goto_tmpl.main_parameter = QStringLiteral("dim_tag");
        BlockTemplate from_tmpl = goto_tmpl;
        from_tmpl.name = QStringLiteral("From");
        from_tmpl.kind = BlockKind::kFrom;
        from_tmpl.shape = BlockShape::kFrom;
        from_tmpl.left_pins = 0;
        from_tmpl.right_pins = 1;
        BlockTemplate sink_tmpl;
        sink_tmpl.name = QStringLiteral("Gain");
        sink_tmpl.shape = BlockShape::kGainTriangle;
        sink_tmpl.left_pins = 1;
        sink_tmpl.right_pins = 1;
        sink_tmpl.width = 60.0;
        sink_tmpl.height = 40.0;

        const localroute::Id c1 =
            canvas->AddBlockFromTemplate(src_tmpl, QPointF(0.0, 0.0));
        const localroute::Id c2 =
            canvas->AddBlockFromTemplate(src_tmpl, QPointF(0.0, 90.0));
        const localroute::Id bc =
            canvas->AddBlockFromTemplate(bus_tmpl, QPointF(160.0, 45.0));
        const localroute::Id go =
            canvas->AddBlockFromTemplate(goto_tmpl, QPointF(300.0, 45.0));
        const localroute::Id fr =
            canvas->AddBlockFromTemplate(from_tmpl, QPointF(440.0, 45.0));
        const localroute::Id sk =
            canvas->AddBlockFromTemplate(sink_tmpl, QPointF(600.0, 45.0));
        const localroute::Id c3 =
            canvas->AddBlockFromTemplate(src_tmpl, QPointF(0.0, 200.0));
        const localroute::Id sk2 =
            canvas->AddBlockFromTemplate(sink_tmpl, QPointF(180.0, 200.0));
        const localroute::Id c4 =
            canvas->AddBlockFromTemplate(src_tmpl, QPointF(300.0, 200.0));
        const localroute::Id sk3 =
            canvas->AddBlockFromTemplate(sink_tmpl, QPointF(480.0, 200.0));

        (void)canvas->AddWire(c1, 200, bc, 100);
        (void)canvas->AddWire(c2, 200, bc, 101);
        const localroute::Id bus_out_cid = canvas->AddWire(bc, 200, go, 100);
        const localroute::Id from_out_cid = canvas->AddWire(fr, 200, sk, 100);
        const localroute::Id explicit_cid = canvas->AddWire(c3, 200, sk2, 100);
        const localroute::Id scalar_cid = canvas->AddWire(c4, 200, sk3, 100);
        canvas->mutable_canvas_model().EnsureSignal(explicit_cid).signal_dimension = 4;

        canvas->UpdateDiagram();
        const auto* bus_s = canvas->canvas_model().FindSignal(bus_out_cid);
        const auto* from_s = canvas->canvas_model().FindSignal(from_out_cid);
        const auto* exp_s = canvas->canvas_model().FindSignal(explicit_cid);
        const auto* sca_s = canvas->canvas_model().FindSignal(scalar_cid);
        require(bus_s && bus_s->signal_dimension == 2 &&
                    from_s && from_s->signal_dimension == 2 &&
                    exp_s && exp_s->signal_dimension == 4 &&
                    sca_s && sca_s->signal_dimension == 1,
                "B2-1: UpdateDiagram must derive BusCreator->Goto->From dim=2, preserve explicit dim=4, and keep scalar dim=1");

        canvas->ClearSelection();
        canvas->FitAll();
        QApplication::processEvents();
        const QImage img_dim_off = canvas->grab().toImage();
        win.property_inspector()->overview_signal_dimensions_check()->setChecked(true);
        QApplication::processEvents();
        require(canvas->show_signal_dimensions() &&
                    win.signal_dimensions_action()->isChecked(),
                "B2-1: Overview Signal Dimensions checkbox must sync canvas and menu action");
        const QImage img_dim_on = canvas->grab().toImage();
        require(img_dim_on != img_dim_off,
                "B2-1: Enabling Signal Dimensions overlay must change rendered pixels on nonscalar wires");

        QTemporaryDir dir;
        require(dir.isValid(), "B2-1: QTemporaryDir failed");
        const QString proj_path = dir.filePath(QStringLiteral("b2_dims.json"));
        std::string io_err;
        require(canvas->SaveProjectFile(proj_path, &io_err),
                "B2-1: SaveProjectFile failed");
        canvas->SetShowSignalDimensions(false);
        require(canvas->LoadProjectFile(proj_path, &io_err) &&
                    canvas->show_signal_dimensions() &&
                    canvas->canvas_model().FindSignal(bus_out_cid) &&
                    canvas->canvas_model().FindSignal(bus_out_cid)->signal_dimension == 2,
                "B2-1: Project reload must preserve show_signal_dimensions and signal_dimension");
      }

      // B2-2: Hide Automatic Block Names global toggle + 3-state Name On/Off/Auto + Undo
      {
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        BlockTemplate blk_t;
        blk_t.name = QStringLiteral("Gain");
        blk_t.shape = BlockShape::kGainTriangle;
        blk_t.left_pins = 1;
        blk_t.right_pins = 1;
        blk_t.width = 60.0;
        blk_t.height = 40.0;
        const localroute::Id bid =
            canvas->AddBlockFromTemplate(blk_t, QPointF(100.0, 100.0));
        canvas->ClearSelection();
        QApplication::processEvents();

        require(canvas->hide_automatic_block_names() &&
                    !canvas->canvas_model().BlockShouldShowName(bid, false, false),
                "B2-2: Default hide_automatic_block_names=true must hide auto name when unselected");
        win.property_inspector()
            ->overview_hide_automatic_names_check()
            ->setChecked(false);
        QApplication::processEvents();
        require(!canvas->hide_automatic_block_names() &&
                    !win.hide_automatic_names_action()->isChecked() &&
                    canvas->canvas_model().BlockShouldShowName(bid, false, false),
                "B2-2: Unchecking Hide Automatic Block Names must reveal auto names and sync menu");
        win.hide_automatic_names_action()->setChecked(true);
        QApplication::processEvents();
        require(canvas->hide_automatic_block_names() &&
                    !canvas->canvas_model().BlockShouldShowName(bid, false, false),
                "B2-2: Re-checking Hide Automatic Block Names must hide unselected auto names again");

        canvas->SetBlockNameVisibilityMode(bid, 1);  // Name On
        require(canvas->canvas_model().BlockShouldShowName(bid, false, false),
                "B2-2: Block Name On must show name when unselected");
        require(canvas->Undo() &&
                    !canvas->canvas_model().BlockShouldShowName(bid, false, false),
                "B2-2: Undo of Block Name On must restore hidden state");
        require(canvas->Redo() &&
                    canvas->canvas_model().BlockShouldShowName(bid, false, false),
                "B2-2: Redo of Block Name On must restore visible state");

        canvas->SetBlockNameVisibilityMode(bid, 2);  // Name Off
        CanvasTestPeer::StepSmokeSelectBlocks(canvas, {bid});
        require(!canvas->canvas_model().BlockShouldShowName(bid, false, true) &&
                    canvas->canvas_model().BlockShouldShowName(bid, true, false),
                "B2-2: Block Name Off must hide selected name while hover still reveals it");
        canvas->SetBlockNameVisibilityMode(bid, 0);  // Auto
        require(canvas->canvas_model().BlockShouldShowName(bid, false, true) &&
                    !canvas->canvas_model().BlockShouldShowName(bid, false, false),
                "B2-2: Block Name Auto must follow selected state");
      }

      // B2-3: Multi-selection outer box edge drag & single-selection handle hover decoupling
      {
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        BlockTemplate blk_t;
        blk_t.name = QStringLiteral("Unit");
        blk_t.shape = BlockShape::kStandardRect;
        blk_t.left_pins = 1;
        blk_t.right_pins = 1;
        blk_t.width = 60.0;
        blk_t.height = 40.0;
        const localroute::Id b1 =
            canvas->AddBlockFromTemplate(blk_t, QPointF(100.0, 100.0));
        const localroute::Id b2 =
            canvas->AddBlockFromTemplate(blk_t, QPointF(260.0, 100.0));
        (void)canvas->AddWire(b1, 200, b2, 100);
        CanvasAnnotation note;
        note.id = 980u;
        note.kind = CanvasAnnotationKind::kNote;
        note.rect = {150.0, 180.0, 220.0, 210.0};
        note.text = "MultiNote";
        canvas->mutable_canvas_model().annotations().push_back(note);

        // First test single-selection handle hover decoupling on b1
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(100.0, 100.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(100.0, 100.0), Qt::LeftButton);
        require(canvas->selected_block_count() == 1u &&
                    canvas->AreResizeHandlesVisibleForBlock(b1),
                "B2-3: Clicking b1 must show corner handles while pointer is over b1");
        CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(700.0, 700.0));
        require(canvas->selected_block_count() == 1u &&
                    canvas->selected_blocks().count(b1) == 1u &&
                    !canvas->AreResizeHandlesVisibleForBlock(b1),
                "B2-3: Moving pointer away must hide corner handles while keeping b1 selected");
        CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(100.0, 100.0));
        require(canvas->AreResizeHandlesVisibleForBlock(b1),
                "B2-3: Moving pointer back over b1 must show corner handles again");

        // Now test mixed multi-selection outer box edge drag ({b1, b2, note})
        CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_A, Qt::ControlModifier);
        require(CanvasTestPeer::HasMultiSelectionBoxForTest(canvas) &&
                    canvas->selected_block_count() == 2u &&
                    canvas->selected_annotation_count() == 1u,
                "B2-3: Ctrl+A must create mixed multi-selection box");
        localroute::Rect sel_bounds{};
        require(CanvasTestPeer::StepSmokeSelectionWorldBounds(canvas, &sel_bounds),
                "B2-3: Expected valid selection bounds");
        const QPointF edge_press_world(
            (sel_bounds.l + sel_bounds.r) * 0.5, sel_bounds.t - 4.0);
        const localroute::Rect b1_r0 = canvas->router_view().block(b1).rect;
        const localroute::Rect b2_r0 = canvas->router_view().block(b2).rect;
        const localroute::Rect note_r0 =
            canvas->canvas_model().annotations().front().rect;

        CanvasTestPeer::StepSmokeMousePress(canvas, edge_press_world, Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, edge_press_world + QPointF(40.0, 25.0));
        CanvasTestPeer::StepSmokeMouseRelease(canvas, edge_press_world + QPointF(40.0, 25.0),
                                      Qt::LeftButton);
        const localroute::Rect b1_r1 = canvas->router_view().block(b1).rect;
        const localroute::Rect b2_r1 = canvas->router_view().block(b2).rect;
        const localroute::Rect note_r1 =
            canvas->canvas_model().annotations().front().rect;
        require(std::abs((b1_r1.l - b1_r0.l) - 40.0) < 6.0 &&
                    std::abs((b2_r1.l - b2_r0.l) - 40.0) < 6.0 &&
                    std::abs((note_r1.l - note_r0.l) - 40.0) < 6.0 &&
                    std::abs((b1_r1.t - b1_r0.t) - 25.0) < 6.0,
                "B2-3: Dragging multi-selection outer box edge must move blocks and annotations together");
        require(canvas->Undo() &&
                    std::abs(canvas->router_view().block(b1).rect.l - b1_r0.l) < 1e-6 &&
                    std::abs(canvas->canvas_model().annotations().front().rect.l -
                             note_r0.l) < 1e-6,
                "B2-3: Single Undo must restore all items moved via multi-selection box edge");
      }

      // B2-4: Canvas padlock lock + light-gray backdrop + unlock restore
      {
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        BlockTemplate blk_t;
        blk_t.name = QStringLiteral("Gain");
        blk_t.shape = BlockShape::kGainTriangle;
        blk_t.left_pins = 1;
        blk_t.right_pins = 1;
        blk_t.width = 60.0;
        blk_t.height = 40.0;
        const localroute::Id b1 =
            canvas->AddBlockFromTemplate(blk_t, QPointF(100.0, 100.0));
        const localroute::Id b2 =
            canvas->AddBlockFromTemplate(blk_t, QPointF(260.0, 100.0));
        const localroute::Id cid = canvas->AddWire(b1, 200, b2, 100);
        canvas->ClearSelection();
        QApplication::processEvents();
        const QImage img_unlocked = canvas->grab().toImage();
        const localroute::Rect b1_orig = canvas->router_view().block(b1).rect;

        require(!canvas->is_canvas_locked() &&
                    win.canvas_lock_action() != nullptr &&
                    !win.canvas_lock_action()->isChecked() &&
                    canvas->editor_palette() != nullptr &&
                    canvas->editor_palette()->lock_button() != nullptr &&
                    !canvas->editor_palette()->lock_button()->isChecked(),
                "B2-4: Canvas lock button and action must start unlocked");
        canvas->editor_palette()->lock_button()->click();
        QApplication::processEvents();
        require(canvas->is_canvas_locked() &&
                    win.canvas_lock_action()->isChecked() &&
                    canvas->editor_palette()->lock_button()->isChecked(),
                "B2-4: Left palette padlock click must put canvas into read-only locked state and sync menu");
        const QImage img_locked = canvas->grab().toImage();
        require(img_locked != img_unlocked,
                "B2-4: Locked state must apply subtle light-gray canvas backdrop tint");

        // Click to inspect selection must still work
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(100.0, 100.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(100.0, 100.0), Qt::LeftButton);
        require(canvas->selected_block_count() == 1u &&
                    canvas->selected_blocks().count(b1) == 1u &&
                    !canvas->AreResizeHandlesVisibleForBlock(b1),
                "B2-4: Selecting block while canvas locked must inspect selection without resize handles");

        // Attempt drag, delete, arrange, inline edit — all must be blocked
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(100.0, 100.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(180.0, 160.0));
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(180.0, 160.0), Qt::LeftButton);
        canvas->DeleteSelection();
        canvas->ArrangeSystemAutomatically();
        CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_F2);
        require(canvas->block_count() == 2u && canvas->conn_count() == 1u &&
                    std::abs(canvas->router_view().block(b1).rect.l - b1_orig.l) < 1e-6 &&
                    !canvas->has_inline_editor(),
                "B2-4: Locked canvas state must block drag, delete, arrange, and inline editing");
        (void)cid;

        // Wheel zoom must still work
        const double z0 = canvas->zoom();
        CanvasTestPeer::StepSmokeWheel(canvas, QPointF(100.0, 100.0), 120);
        require(canvas->zoom() > z0,
                "B2-4: Zoom/pan must remain responsive while canvas is locked");

        canvas->editor_palette()->lock_button()->click();
        QApplication::processEvents();
        require(!canvas->is_canvas_locked() &&
                    !win.canvas_lock_action()->isChecked() &&
                    !canvas->editor_palette()->lock_button()->isChecked(),
                "B2-4: Toggling left palette padlock off must unlock canvas editing and sync menu");
        win.canvas_lock_action()->trigger();
        QApplication::processEvents();
        require(canvas->is_canvas_locked() &&
                    canvas->editor_palette()->lock_button()->isChecked(),
                "B2-4: Triggering menu lock action must sync left palette padlock button");
        win.canvas_lock_action()->trigger();
        QApplication::processEvents();
        require(!canvas->is_canvas_locked(),
                "B2-4: Second menu trigger must unlock canvas editing");
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(100.0, 100.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(150.0, 100.0));
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(150.0, 100.0), Qt::LeftButton);
        require(canvas->router_view().block(b1).rect.l > b1_orig.l + 10.0,
                "B2-4: Dragging must work again after unlocking canvas");
      }

      // B2-5: Read-only project file save protection & make-writable helper
      {
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        BlockTemplate blk_t;
        blk_t.name = QStringLiteral("Unit");
        blk_t.shape = BlockShape::kStandardRect;
        blk_t.left_pins = 1;
        blk_t.right_pins = 1;
        const localroute::Id bid =
            canvas->AddBlockFromTemplate(blk_t, QPointF(0.0, 0.0));
        require(bid != 0, "B2-5: Expected block");
        QTemporaryDir ro_dir;
        require(ro_dir.isValid(), "B2-5: QTemporaryDir failed");
        const QString ro_path =
            ro_dir.filePath(QStringLiteral("readonly_project.json"));
        std::string ro_err;
        require(canvas->SaveProjectFile(ro_path, &ro_err),
                "B2-5: Initial SaveProjectFile failed");
        QFile ro_file(ro_path);
        require(ro_file.setPermissions(QFileDevice::ReadOwner |
                                       QFileDevice::ReadUser),
                "B2-5: Failed to mark project file read-only");
        require(MainWindow::IsProjectFileReadOnly(ro_path),
                "B2-5: IsProjectFileReadOnly must return true on read-only .json");

        // In-memory edit marks dirty state even when target file is read-only
        (void)canvas->AddBlockFromTemplate(blk_t, QPointF(120.0, 0.0));
        require(canvas->is_project_dirty() && canvas->block_count() == 2u,
                "B2-5: In-memory edit on read-only project must succeed and set dirty flag");

        require(MainWindow::MakeWritableAndSaveProject(canvas, ro_path, &ro_err) &&
                    !MainWindow::IsProjectFileReadOnly(ro_path) &&
                    !canvas->is_project_dirty(),
                "B2-5: MakeWritableAndSaveProject must clear read-only, save, and clear dirty flag");
      }

      // Batch 2 Review Fixes (P0-1, P0-2, P1-1..P1-5)
      {
        // Review P0-1: leaveEvent must not poison PasteSelection to -1e9
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        BlockTemplate u_tmpl;
        u_tmpl.name = QStringLiteral("Unit");
        u_tmpl.shape = BlockShape::kStandardRect;
        u_tmpl.left_pins = 1;
        u_tmpl.right_pins = 1;
        u_tmpl.width = 60.0;
        u_tmpl.height = 40.0;
        const localroute::Id orig =
            canvas->AddBlockFromTemplate(u_tmpl, QPointF(50.0, 50.0));
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(50.0, 50.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(50.0, 50.0), Qt::LeftButton);
        require(canvas->AreResizeHandlesVisibleForBlock(orig),
                "Review P0-1: Handle should be visible while pointer is inside canvas on block");
        canvas->CopySelection();
        QEvent leave_ev(QEvent::Leave);
        QApplication::sendEvent(canvas, &leave_ev);
        require(!canvas->AreResizeHandlesVisibleForBlock(orig),
                "Review P0-1: leaveEvent must hide resize handle via pointer_in_canvas_");
        canvas->PasteSelection();
        require(canvas->block_count() == 2u && canvas->selected_block_count() == 1u,
                "Review P0-1: Paste after leaveEvent must duplicate block");
        const localroute::Id pasted = *canvas->selected_blocks().begin();
        const localroute::Rect pr = canvas->router_view().block(pasted).rect;
        const QPointF pasted_center((pr.l + pr.r) * 0.5, (pr.t + pr.b) * 0.5);
        const QPointF vp_center = CanvasTestPeer::StepSmokeScreenToWorld(canvas, QPointF(canvas->width() * 0.5, canvas->height() * 0.5));
        require(std::hypot(pasted_center.x() - vp_center.x(),
                           pasted_center.y() - vp_center.y()) < 60.0,
                "Review P0-1: Paste after leaveEvent must land at viewport center, never -1e9");

        // Review P0-2 & P1-2 & P1-3: All canvas-locked write bypasses, mid-drag rollback, & inspector lock
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        const localroute::Id rb1 =
            canvas->AddBlockFromTemplate(u_tmpl, QPointF(60.0, 80.0));
        const localroute::Id rb2 =
            canvas->AddBlockFromTemplate(u_tmpl, QPointF(240.0, 80.0));
        const localroute::Id rw = canvas->AddWire(rb1, 200, rb2, 100);
        const localroute::Rect rb1_r0 = canvas->router_view().block(rb1).rect;
        const auto rw_pts0 = canvas->router_view().all_routes().at(rw).points;
        CanvasTestPeer::StepSmokeSelectBlocks(canvas, {rb1});
        QApplication::processEvents();
        const std::size_t undo_before_lock = canvas->undo_count();

        win.canvas_lock_action()->setChecked(true);
        QApplication::processEvents();
        require(canvas->is_canvas_locked() &&
                    !win.property_inspector()->block_name_edit()->isEnabled(),
                "Review P1-3: Inspector Block page write controls must disable when canvas locked");
        canvas->AutoRouteSelection();
        canvas->ClearBlockWires(rb1);
        canvas->FitSelectedBlocksToContent();
        CanvasTestPeer::StepSmokeActionBarCommand(canvas, QStringLiteral("comment_out"));
        CanvasTestPeer::StepSmokeActionBarCommand(canvas, QStringLiteral("flip_name"));
        CanvasTestPeer::StepSmokeActionBarCommand(canvas, QStringLiteral("toggle_bus_notation"));
        require(canvas->editor_palette() != nullptr,
                "Review P0-2: editor_palette must exist");
        canvas->editor_palette()->SetActiveTool(PaletteTool::kArea);
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(10.0, 10.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(90.0, 70.0));
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(90.0, 70.0), Qt::LeftButton);
        canvas->editor_palette()->SetActiveTool(PaletteTool::kPointer);
        const auto* rb1_vis = canvas->canvas_model().FindBlock(rb1);
        require(canvas->conn_count() == 1u &&
                    CanvasTestPeer::StepSmokeAreaCount(canvas) == 0u &&
                    canvas->undo_count() == undo_before_lock &&
                    std::abs(canvas->router_view().block(rb1).rect.l - rb1_r0.l) < 1e-6 &&
                    canvas->router_view().all_routes().at(rw).points.size() == rw_pts0.size() &&
                    rb1_vis && !rb1_vis->commented_out &&
                    rb1_vis->name_placement == NamePlacement::kBelow,
                "Review P0-2: Canvas lock must block AutoRoute, ClearWires, Fit, ActionBar, and Area tool");

        // Mid-drag lock must atomically roll back position and avoid undo push
        win.canvas_lock_action()->setChecked(false);
        QApplication::processEvents();
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(60.0, 80.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(120.0, 130.0));
        require(canvas->router_view().block(rb1).rect.l > rb1_r0.l + 10.0,
                "Review P1-2: Precondition active drag moved block before locking");
        win.canvas_lock_action()->setChecked(true);
        QApplication::processEvents();
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(120.0, 130.0), Qt::LeftButton);
        require(std::abs(canvas->router_view().block(rb1).rect.l - rb1_r0.l) < 1e-6 &&
                    std::abs(canvas->router_view().block(rb1).rect.t - rb1_r0.t) < 1e-6 &&
                    canvas->undo_count() == undo_before_lock,
                "Review P1-2: Locking canvas mid-drag must call CancelActiveDrag and roll back cleanly");
        win.canvas_lock_action()->setChecked(false);
        QApplication::processEvents();

        // Review P1-1: Multi-selection of annotations ONLY (0 blocks) drags via outer box edge
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        CanvasAnnotation n1;
        n1.id = 991u;
        n1.kind = CanvasAnnotationKind::kNote;
        n1.rect = {20.0, 20.0, 100.0, 60.0};
        n1.text = "NoteA";
        CanvasAnnotation n2;
        n2.id = 992u;
        n2.kind = CanvasAnnotationKind::kNote;
        n2.rect = {160.0, 40.0, 240.0, 80.0};
        n2.text = "NoteB";
        canvas->mutable_canvas_model().annotations().push_back(n1);
        canvas->mutable_canvas_model().annotations().push_back(n2);
        CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_A, Qt::ControlModifier);
        require(canvas->selected_block_count() == 0u &&
                    canvas->selected_annotation_count() == 2u &&
                    CanvasTestPeer::HasMultiSelectionBoxForTest(canvas),
                "Review P1-1: Selecting 2 annotations without blocks must form multi-selection box");
        localroute::Rect ann_bounds{};
        require(CanvasTestPeer::StepSmokeSelectionWorldBounds(canvas, &ann_bounds),
                "Review P1-1: Must compute world bounds for annotation-only multi-selection");
        const QPointF ann_edge(
            (ann_bounds.l + ann_bounds.r) * 0.5, ann_bounds.t - 4.0);
        CanvasTestPeer::StepSmokeMousePress(canvas, ann_edge, Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, ann_edge + QPointF(30.0, 20.0));
        CanvasTestPeer::StepSmokeMouseRelease(canvas, ann_edge + QPointF(30.0, 20.0),
                                      Qt::LeftButton);
        require(std::abs(canvas->canvas_model().annotations()[0].rect.l - 50.0) < 6.0 &&
                    std::abs(canvas->canvas_model().annotations()[1].rect.l - 190.0) < 6.0 &&
                    std::abs(canvas->canvas_model().annotations()[0].rect.t - 40.0) < 6.0,
                "Review P1-1: Outer box edge drag on 2 annotations (0 blocks) must move both");
        require(canvas->Undo() &&
                    std::abs(canvas->canvas_model().annotations()[0].rect.l - 20.0) < 1e-6 &&
                    std::abs(canvas->canvas_model().annotations()[1].rect.l - 160.0) < 1e-6,
                "Review P1-1: Single Undo must restore annotation-only multi-box drag");
        const localroute::Id lock_blk =
            canvas->AddBlockFromTemplate(u_tmpl, QPointF(80.0, 120.0));
        const localroute::Rect lock_blk_r0 =
            canvas->router_view().block(lock_blk).rect;
        CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_A, Qt::ControlModifier);
        localroute::Rect mix_bounds{};
        require(CanvasTestPeer::HasMultiSelectionBoxForTest(canvas) &&
                    CanvasTestPeer::StepSmokeSelectionWorldBounds(canvas, &mix_bounds),
                "Review P0-2: Mixed multi-selection box must exist before canvas-lock drag test");
        win.canvas_lock_action()->setChecked(true);
        QApplication::processEvents();
        const QPointF mix_edge(
            (mix_bounds.l + mix_bounds.r) * 0.5, mix_bounds.t - 4.0);
        CanvasTestPeer::StepSmokeMousePress(canvas, mix_edge, Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, mix_edge + QPointF(35.0, 25.0));
        CanvasTestPeer::StepSmokeMouseRelease(canvas, mix_edge + QPointF(35.0, 25.0),
                                      Qt::LeftButton);
        require(std::abs(canvas->router_view().block(lock_blk).rect.l - lock_blk_r0.l) < 1e-6 &&
                    std::abs(canvas->router_view().block(lock_blk).rect.t - lock_blk_r0.t) < 1e-6 &&
                    std::abs(canvas->canvas_model().annotations()[0].rect.l - 20.0) < 1e-6 &&
                    std::abs(canvas->canvas_model().annotations()[1].rect.l - 160.0) < 1e-6,
                "Review P0-2: Canvas lock must block multi-selection outer box edge drag");
        win.canvas_lock_action()->setChecked(false);
        QApplication::processEvents();

        // Review P1-4 & P1-5: BusCreator feedback loop safety, cascade, & Goto->From downgrade
        canvas->LoadTopology(0);
        canvas->ResetLocalView();
        BlockTemplate src_tmpl;
        src_tmpl.name = QStringLiteral("Constant");
        src_tmpl.shape = BlockShape::kStandardRect;
        src_tmpl.left_pins = 0;
        src_tmpl.right_pins = 1;
        BlockTemplate bus_tmpl;
        bus_tmpl.name = QStringLiteral("Bus Creator");
        bus_tmpl.kind = BlockKind::kBusCreator;
        bus_tmpl.shape = BlockShape::kNarrowBar;
        bus_tmpl.left_pins = 2;
        bus_tmpl.right_pins = 1;
        bus_tmpl.width = 10.0;
        bus_tmpl.height = 60.0;
        BlockTemplate go_tmpl;
        go_tmpl.name = QStringLiteral("Goto");
        go_tmpl.kind = BlockKind::kGoto;
        go_tmpl.shape = BlockShape::kGoto;
        go_tmpl.left_pins = 1;
        go_tmpl.right_pins = 0;
        go_tmpl.main_parameter = QStringLiteral("fb_tag");
        BlockTemplate fr_tmpl = go_tmpl;
        fr_tmpl.name = QStringLiteral("From");
        fr_tmpl.kind = BlockKind::kFrom;
        fr_tmpl.shape = BlockShape::kFrom;
        fr_tmpl.left_pins = 0;
        fr_tmpl.right_pins = 1;
        BlockTemplate gain_tmpl;
        gain_tmpl.name = QStringLiteral("Gain");
        gain_tmpl.shape = BlockShape::kGainTriangle;
        gain_tmpl.left_pins = 1;
        gain_tmpl.right_pins = 1;

        // 1) Feedback cycle: c1 + fr_fb -> bc_fb -> go_fb -> fr_fb -> bc_fb
        const localroute::Id c1 = canvas->AddBlockFromTemplate(src_tmpl, QPointF(0.0, 0.0));
        const localroute::Id bc_fb = canvas->AddBlockFromTemplate(bus_tmpl, QPointF(140.0, 0.0));
        const localroute::Id go_fb = canvas->AddBlockFromTemplate(go_tmpl, QPointF(260.0, 0.0));
        const localroute::Id fr_fb = canvas->AddBlockFromTemplate(fr_tmpl, QPointF(260.0, 90.0));
        (void)canvas->AddWire(c1, 200, bc_fb, 100);
        const localroute::Id loop_cid = canvas->AddWire(fr_fb, 200, bc_fb, 101);
        const localroute::Id fb_out_cid = canvas->AddWire(bc_fb, 200, go_fb, 100);

        // 2) Cascade: (c2, c3) -> bcA (dim=2) + c4 -> bcB (dim=3)
        const localroute::Id c2 = canvas->AddBlockFromTemplate(src_tmpl, QPointF(0.0, 200.0));
        const localroute::Id c3 = canvas->AddBlockFromTemplate(src_tmpl, QPointF(0.0, 260.0));
        const localroute::Id bcA = canvas->AddBlockFromTemplate(bus_tmpl, QPointF(140.0, 230.0));
        const localroute::Id c4 = canvas->AddBlockFromTemplate(src_tmpl, QPointF(140.0, 320.0));
        const localroute::Id bcB = canvas->AddBlockFromTemplate(bus_tmpl, QPointF(280.0, 270.0));
        const localroute::Id sk_cas = canvas->AddBlockFromTemplate(gain_tmpl, QPointF(420.0, 270.0));
        (void)canvas->AddWire(c2, 200, bcA, 100);
        (void)canvas->AddWire(c3, 200, bcA, 101);
        const localroute::Id bcA_out = canvas->AddWire(bcA, 200, bcB, 100);
        (void)canvas->AddWire(c4, 200, bcB, 101);
        const localroute::Id bcB_out = canvas->AddWire(bcB, 200, sk_cas, 100);

        // 3) Goto->From downgrade + isolated From explicit dimension preservation
        BlockTemplate go_d_tmpl = go_tmpl;
        go_d_tmpl.main_parameter = QStringLiteral("down_tag");
        BlockTemplate fr_d_tmpl = fr_tmpl;
        fr_d_tmpl.main_parameter = QStringLiteral("down_tag");
        const localroute::Id go_d = canvas->AddBlockFromTemplate(go_d_tmpl, QPointF(420.0, 120.0));
        const localroute::Id fr_d = canvas->AddBlockFromTemplate(fr_d_tmpl, QPointF(540.0, 120.0));
        const localroute::Id sk_d = canvas->AddBlockFromTemplate(gain_tmpl, QPointF(680.0, 120.0));
        const localroute::Id go_d_in = canvas->AddWire(bcA, 200, go_d, 100);
        const localroute::Id fr_d_out = canvas->AddWire(fr_d, 200, sk_d, 100);

        BlockTemplate fr_iso_tmpl = fr_tmpl;
        fr_iso_tmpl.main_parameter = QStringLiteral("iso_unmatched");
        const localroute::Id fr_iso = canvas->AddBlockFromTemplate(fr_iso_tmpl, QPointF(540.0, 220.0));
        const localroute::Id sk_iso = canvas->AddBlockFromTemplate(gain_tmpl, QPointF(680.0, 220.0));
        const localroute::Id iso_out = canvas->AddWire(fr_iso, 200, sk_iso, 100);
        canvas->mutable_canvas_model().EnsureSignal(iso_out).signal_dimension = 5;

        canvas->UpdateDiagram();
        const auto* fb_s = canvas->canvas_model().FindSignal(fb_out_cid);
        const auto* loop_s = canvas->canvas_model().FindSignal(loop_cid);
        const auto* bca_s = canvas->canvas_model().FindSignal(bcA_out);
        const auto* bcb_s = canvas->canvas_model().FindSignal(bcB_out);
        const auto* frd_s = canvas->canvas_model().FindSignal(fr_d_out);
        const auto* iso_s = canvas->canvas_model().FindSignal(iso_out);
        require(fb_s && fb_s->signal_dimension == 2 &&
                    loop_s && loop_s->signal_dimension == 2 &&
                    bca_s && bca_s->signal_dimension == 2 &&
                    bcb_s && bcb_s->signal_dimension == 3 &&
                    frd_s && frd_s->signal_dimension == 2 &&
                    iso_s && iso_s->signal_dimension == 5,
                "Review P1-4/P1-5: Cycle must stay bounded at dim=2, cascade derive dim=3, and iso retain dim=5");

        // Now rewire Goto go_d from bus bcA_out to scalar c4 and verify From fr_d downgrades back to 1
        CanvasTestPeer::StepSmokeSelectConns(canvas, {go_d_in});
        canvas->DeleteSelection();
        (void)canvas->AddWire(c4, 200, go_d, 100);
        canvas->UpdateDiagram();
        require(canvas->canvas_model().FindSignal(fr_d_out) &&
                    canvas->canvas_model().FindSignal(fr_d_out)->signal_dimension == 1 &&
                    canvas->canvas_model().FindSignal(iso_out) &&
                    canvas->canvas_model().FindSignal(iso_out)->signal_dimension == 5,
                "Review P1-5: Downgrading Goto to scalar must reset From dim to 1 while orphan From stays 5");
      }
    }
}

}  // namespace ui_tests
