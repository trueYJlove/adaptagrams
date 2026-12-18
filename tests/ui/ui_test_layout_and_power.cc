// UI integration tests for auto-arrange, power presets, context menu, and
// tools.
// Validates electrical/grid presets and format painter flows via
// CanvasTestPeer.
// See docs/guide/15_testing_and_benchmarks.md

#include "ui_test_common.h"

using namespace canvas::core;

namespace ui_tests {

namespace {

void SettleLayout(CanvasWidget& canvas) {
  QElapsedTimer timer;
  timer.start();
  while (canvas.is_async_timer_active() && timer.elapsed() < 20000) {
    QApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(!canvas.is_async_timer_active(), "layout routing must settle");
}

void TestLayoutReplayFields(CanvasWidget::RouteMode mode) {
  CanvasWidget canvas;
  canvas.LoadTopology(100);
  canvas.SetRouteMode(mode);
  SettleLayout(canvas);
  std::vector<localroute::Id> ids;
  for (const auto& conn : canvas.router_view().all_conns()) {
    ids.push_back(conn.first);
  }
  std::sort(ids.begin(), ids.end());
  require(ids.size() > 1, "layout replay needs multiple wires");
  canvas.mutable_canvas_model().EnsureSignal(ids.front()).is_diagonal_manual =
      true;
  canvas.ArrangeSystemAutomatically();
  SettleLayout(canvas);
  canvas.SetSimulationVisualPreviewEnabled(true);
  canvas.SetSignalPortValue(ids.front(), PortValueState::kMatrix, "matrix-42");
  const auto check = [&](bool diagonal) {
    for (std::size_t i = 0; i < ids.size(); ++i) {
      const auto* signal = canvas.canvas_model().FindSignal(ids[i]);
      require(signal && signal->simulation_value_visible == (i % 3 == 0) &&
                  signal->value_state == (i == 0 ? PortValueState::kMatrix
                                                 : PortValueState::kNoData) &&
                  signal->value_text == (i == 0 ? "matrix-42" : "no data yet"),
              "layout must not roll back later simulation values or labels");
    }
    require(canvas.canvas_model().FindSignal(ids.front())->is_diagonal_manual ==
                diagonal,
            "layout must still replay the cleared diagonal flag");
  };
  QTemporaryDir dir;
  const QString path = dir.filePath(QStringLiteral("layout.json"));
  require(dir.isValid() && canvas.SaveProjectFile(path), "save after labels");
  check(false);
  require(canvas.Undo() && canvas.is_project_dirty(), "undo saved layout");
  SettleLayout(canvas);
  check(true);
  require(canvas.Redo() && !canvas.is_project_dirty(), "redo to saved layout");
  SettleLayout(canvas);
  check(false);
  require(canvas.SaveProjectFile(path) && canvas.LoadProjectFile(path),
          "reopen project after layout redo");
  SettleLayout(canvas);
  check(false);
}

void TestPartialBoundary(const BlockTemplate& basic,
                         CanvasWidget::RouteMode mode, bool caged) {
  QString status;
  CanvasWidget canvas;
  canvas.LoadTopology(0);
  canvas.SetRouteMode(mode);
  const auto a = canvas.AddBlockFromTemplate(basic, {0, 0});
  const auto b = canvas.AddBlockFromTemplate(basic, {90, 0});
  const auto c = canvas.AddBlockFromTemplate(basic, {175, 10});
  if (caged) {
    const auto left = canvas.AddBlockFromTemplate(basic, {-86, 10});
    canvas.AddWire(left, 200, a, 100);
  }
  canvas.AddWire(a, 200, b, 100);
  const auto external = canvas.AddWire(b, 200, c, 100);
  SettleLayout(canvas);
  CanvasTestPeer::StepSmokeSelectBlocks(&canvas, {a, b});
  CanvasAnnotation note;
  note.id = 500;
  note.kind = CanvasAnnotationKind::kNote;
  note.rect = {90, 100, 190, 120};
  note.connectors.push_back({1, b, 0, {}});
  canvas.mutable_canvas_model().annotations().push_back(note);
  QTemporaryDir dir;
  require(dir.isValid() && canvas.SaveProjectFile(
                               dir.filePath(QStringLiteral("chain.json"))),
          "save partial layout fixture");
  const auto& view = canvas.router_view();
  const auto before = view.all_routes();
  const auto selected = canvas.selected_blocks();
  const auto undo = canvas.undo_count();
  const auto all_valid = [&] {
    SettleLayout(canvas);
    require(view.all_routes().size() == view.all_conns().size(),
            "partial layout must retain all wires");
    for (const auto& kv : view.all_routes()) {
      require(kv.second.status == localroute::Status::kValid,
              "partial layout must not invalidate a wire");
    }
    require(view.block(c).rect.l == 143 && view.block(c).rect.t == -14,
            "partial layout must not move the external block");
    const auto& label = canvas.canvas_model().annotations().at(0);
    require(label.rect.l == view.block(b).rect.l + 32,
            "the attached note must follow even a retried placement");
  };
  all_valid();
  QObject::connect(&canvas, &CanvasWidget::StatusMessageRequested, &canvas,
                   [&](const QString& s) { status = s; });
  canvas.ArrangeSystemAutomatically();
  all_valid();
  const auto check_original = [&] {
    require(view.block(a).rect.l == -32 && view.block(b).rect.l == 58 &&
                !canvas.is_project_dirty() && canvas.undo_count() == undo,
            "restore the original layout and clean history");
    for (const auto& kv : before) {
      require(view.route(kv.first).points == kv.second.points,
              "restore original wire coordinates");
    }
  };
  if (caged) {
    require(!status.isEmpty() && canvas.selected_blocks() == selected,
            "report rejected layout without changing selection");
    check_original();
    return;
  }
  require(canvas.undo_count() == undo + 1 && canvas.is_project_dirty() &&
              view.block(b).rect.l > 58,
          "choose a safe translation instead of rejecting a viable layout");
  const auto points = view.route(external).points;
  require(canvas.Undo(), "undo the successful layout as one command");
  all_valid();
  check_original();
  require(canvas.Redo(), "redo the accepted layout");
  all_valid();
  require(view.route(external).points == points,
          "redo the safe route, not the original rejected candidate");
}

void TestLayoutBounds(const BlockTemplate& basic, CanvasWidget::RouteMode mode,
                      double right_center, bool partial) {
  // The two connected blocks spread apart. At center 0 only the attached
  // note would move out of range; otherwise a block would cross +/-1e7.
  QString status;
  CanvasWidget canvas;
  canvas.LoadTopology(0);
  canvas.SetRouteMode(mode);
  const auto a = canvas.AddBlockFromTemplate(basic, {right_center - 90, 0});
  const auto b = canvas.AddBlockFromTemplate(basic, {right_center, 0});
  const auto wire = canvas.AddWire(a, 200, b, 100);
  if (partial) canvas.AddBlockFromTemplate(basic, {right_center, 500});
  SettleLayout(canvas);
  CanvasAnnotation note;
  note.id = 500;
  note.kind = CanvasAnnotationKind::kNote;
  const double note_right = right_center == 0 ? 9999999 : right_center;
  note.rect = {note_right - 100, 100, note_right, 120};
  note.text = "attached";
  note.connectors.push_back({1, b, 0, {}});
  canvas.mutable_canvas_model().annotations().push_back(note);
  canvas.mutable_canvas_model().EnsureSignal(wire).is_diagonal_manual = true;
  require(canvas.AddBlockFromTemplate(basic, {right_center, 800}) != 0 &&
              canvas.Undo() && canvas.redo_count() == 1,
          "create a redo entry before layout");
  SettleLayout(canvas);
  canvas.ClearSelection();
  if (partial) CanvasTestPeer::StepSmokeSelectBlocks(&canvas, {a, b});
  QTemporaryDir dir;
  require(dir.isValid(), "layout boundary temp dir");
  const auto snapshot = [&]() {
    const QString path = dir.filePath(QStringLiteral("boundary.json"));
    require(canvas.SaveProjectFile(path), "boundary project must be savable");
    QFile file(path);
    require(file.open(QFile::ReadOnly), "read saved layout fixture");
    return file.readAll();
  };
  const auto before = snapshot();
  const auto route = canvas.router_view().route(wire);
  const auto count = canvas.undo_count();
  const auto selected = canvas.selected_blocks();
  QObject::connect(&canvas, &CanvasWidget::StatusMessageRequested, &canvas,
                   [&](const QString& message) { status = message; });
  canvas.ArrangeSystemAutomatically();
  SettleLayout(canvas);
  const auto& after = canvas.router_view().route(wire);
  require(!status.isEmpty() && canvas.undo_count() == count &&
              canvas.redo_count() == 1 && !canvas.is_project_dirty() &&
              canvas.selected_blocks() == selected &&
              after.points == route.points && after.status == route.status &&
              after.user_modified == route.user_modified &&
              snapshot() == before,
          "rejected layout must leave routes, notes, history and file intact");
  require(canvas.Redo() && canvas.Undo() && !canvas.is_project_dirty(),
          "redo and undo must work after layout rejection");
  SettleLayout(canvas);
  if (right_center == 0) {
    canvas.mutable_canvas_model().annotations().at(0).rect = {-100, 100, 0,
                                                              120};
    canvas.ClearSelection();
    if (partial) CanvasTestPeer::StepSmokeSelectBlocks(&canvas, {a, b});
    canvas.ArrangeSystemAutomatically();
    SettleLayout(canvas);
    require(canvas.undo_count() == count + 1 && canvas.is_project_dirty(),
            "a valid layout must succeed after rejection");
    canvas.mutable_canvas_model().annotations().at(0).text = "new note";
    require(canvas.Undo(), "undo layout after retry");
    const auto& restored = canvas.canvas_model().annotations().at(0);
    require(restored.rect.r == 0 && restored.text == "new note",
            "undo must restore only annotation geometry");
  }
}

}  // namespace

void RunUiTestsLayoutAndPower(const UiTestContext& ctx) {
  MainWindow& win = ctx.win;
  CanvasWidget* canvas = ctx.canvas;
  const BlockTemplate& basic = ctx.basic;
  const QString& capture_dir = ctx.capture_dir;

  for (auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    TestLayoutReplayFields(mode);
    TestPartialBoundary(basic, mode, false);
    TestPartialBoundary(basic, mode, true);
    for (bool partial : {false, true}) {
      for (double center : {9999965.0, -9999875.0, 0.0}) {
        TestLayoutBounds(basic, mode, center, partial);
      }
    }
  }

    // Auto Arrange regressions:
    // 1) Sync full-graph arrange clears user_modified + is_diagonal_manual,
    //    produces ordered non-overlapping layout, and single Undo/Redo restores.
    {
      canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
      canvas->LoadTopology(0);
      const localroute::Id b1 =
          canvas->AddBlockFromTemplate(basic, QPointF(360.0, 260.0));
      const localroute::Id b2 =
          canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
      const localroute::Id b3 =
          canvas->AddBlockFromTemplate(basic, QPointF(180.0, 140.0));
      const localroute::Id b4 =
          canvas->AddBlockFromTemplate(basic, QPointF(-140.0, 220.0));
      const localroute::Id c12 = canvas->AddWire(b1, 200, b2, 100);
      const localroute::Id c23 = canvas->AddWire(b2, 200, b3, 100);
      const localroute::Id c34 = canvas->AddWire(b3, 200, b4, 100);
      const localroute::Id c42 = canvas->AddWire(b4, 200, b2, 100);
      Q_UNUSED(c23);
      Q_UNUSED(c34);
      Q_UNUSED(c42);

      // Mark one connector user_modified + diagonal manual.
      (void)CanvasTestPeer::StepSmokeSegmentDrag(canvas, c12, 1, 215.0);
      canvas->mutable_canvas_model().EnsureSignal(c12).is_diagonal_manual =
          true;
      const bool was_manual = canvas->router_view().route(c12).user_modified;
      const localroute::Rect orig_b1 = canvas->router_view().block(b1).rect;
      const localroute::Rect orig_b4 = canvas->router_view().block(b4).rect;

      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      canvas->ArrangeSystemAutomatically();

      const localroute::Rect arr_b1 = canvas->router_view().block(b1).rect;
      const localroute::Rect arr_b2 = canvas->router_view().block(b2).rect;
      const localroute::Rect arr_b3 = canvas->router_view().block(b3).rect;
      const localroute::Rect arr_b4 = canvas->router_view().block(b4).rect;
      require(arr_b1.r < arr_b2.l && arr_b2.r < arr_b3.l && arr_b3.r < arr_b4.l,
              "Auto Arrange must lay out forward chain left-to-right");
      require(!canvas->router_view().route(c12).user_modified &&
                  canvas->router_view().route(c12).status ==
                      localroute::Status::kValid &&
                  canvas->router_view().route(c12).method ==
                      localroute::RouteMethod::kLayered &&
                  !canvas->canvas_model().FindSignal(c12)->is_diagonal_manual,
              "Auto Arrange must commit RouteMethod::kLayered and clear manual flags");

      require(canvas->Undo(), "Single Undo after Auto Arrange must succeed");
      const localroute::Rect undo_b1 = canvas->router_view().block(b1).rect;
      const localroute::Rect undo_b4 = canvas->router_view().block(b4).rect;
      require(std::abs(undo_b1.l - orig_b1.l) < 1e-6 &&
                  std::abs(undo_b1.t - orig_b1.t) < 1e-6 &&
                  std::abs(undo_b4.l - orig_b4.l) < 1e-6 &&
                  std::abs(undo_b4.t - orig_b4.t) < 1e-6 &&
                  canvas->router_view().route(c12).user_modified == was_manual &&
                  canvas->canvas_model().FindSignal(c12)->is_diagonal_manual,
              "Single Undo must restore pre-arrange rects, manual route, and diagonal flag");

      require(canvas->Redo(), "Single Redo after Auto Arrange must succeed");
      const localroute::Rect redo_b1 = canvas->router_view().block(b1).rect;
      require(std::abs(redo_b1.l - arr_b1.l) < 1e-6 &&
                  std::abs(redo_b1.t - arr_b1.t) < 1e-6 &&
                  canvas->router_view().route(c12).method ==
                      localroute::RouteMethod::kLayered &&
                  !canvas->canvas_model().FindSignal(c12)->is_diagonal_manual,
              "Single Redo must restore arranged rects and cleared signal state");

      // Dragging a block after V3-A layered arrange must trigger incremental
      // rerouting of kLayered wires without remaining locked.
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {b2});
      const QPointF b2_center(
          (arr_b2.l + arr_b2.r) * 0.5, (arr_b2.t + arr_b2.b) * 0.5);
      MouseDrag(canvas, b2_center, b2_center + QPointF(0.0, 45.0));
      require(canvas->router_view().route(c12).status ==
                      localroute::Status::kValid &&
                  !canvas->router_view().route(c12).user_modified,
              "Dragging after kLayered arrange must incrementally reroute wires");
    }

    // 2) Async full-graph arrange commits converged routes immediately (zero kPending).
    {
      canvas->SetRouteMode(CanvasWidget::RouteMode::kAsync);
      canvas->LoadTopology(0);
      const localroute::Id a1 =
          canvas->AddBlockFromTemplate(basic, QPointF(300.0, 180.0));
      const localroute::Id a2 =
          canvas->AddBlockFromTemplate(basic, QPointF(0.0, 20.0));
      const localroute::Id ac = canvas->AddWire(a1, 200, a2, 100);
      const localroute::Rect orig_a1 = canvas->router_view().block(a1).rect;

      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      canvas->ArrangeSystemAutomatically();
      require(canvas->router_view().route(ac).status !=
                      localroute::Status::kPending &&
                  canvas->router_view().route(ac).status ==
                      localroute::Status::kValid &&
                  canvas->router_view().route(ac).method ==
                      localroute::RouteMethod::kLayered &&
                  canvas->router_view().block(a1).rect.r <
                      canvas->router_view().block(a2).rect.l,
              "Async Auto Arrange must commit converged RouteMethod::kLayered routes immediately");

      const localroute::Rect arr_a1 = canvas->router_view().block(a1).rect;
      require(canvas->Undo() &&
                  std::abs(canvas->router_view().block(a1).rect.l - orig_a1.l) <
                      1e-6,
              "Async Auto Arrange Undo must restore original block rect");
      require(canvas->Redo() &&
                  std::abs(canvas->router_view().block(a1).rect.l - arr_a1.l) <
                      1e-6 &&
                  canvas->router_view().route(ac).status ==
                      localroute::Status::kValid,
              "Async Auto Arrange Redo must restore arranged rect and valid route");
      canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
    }

    // 3) Partial subgraph arrange avoids overlapping unselected neighbor block.
    {
      canvas->LoadTopology(0);
      const localroute::Id s1 =
          canvas->AddBlockFromTemplate(basic, QPointF(160.0, 0.0));
      const localroute::Id s2 =
          canvas->AddBlockFromTemplate(basic, QPointF(0.0, 120.0));
      const localroute::Id ext =
          canvas->AddBlockFromTemplate(basic, QPointF(100.0, 60.0));
      (void)canvas->AddWire(s1, 200, s2, 100);
      const localroute::Rect orig_ext = canvas->router_view().block(ext).rect;

      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {s1, s2});
      canvas->ArrangeSystemAutomatically();

      const localroute::Rect cur_s1 = canvas->router_view().block(s1).rect;
      const localroute::Rect cur_s2 = canvas->router_view().block(s2).rect;
      const localroute::Rect cur_ext = canvas->router_view().block(ext).rect;
      require(std::abs(cur_ext.l - orig_ext.l) < 1e-6 &&
                  std::abs(cur_ext.t - orig_ext.t) < 1e-6,
              "Partial Auto Arrange must not move unselected external block");
      require(!cur_s1.Intersects(cur_ext) && !cur_s2.Intersects(cur_ext),
              "Partial Auto Arrange must push subgraph clear of unselected neighbor");
      require(canvas->Undo(), "Undo after partial Auto Arrange must succeed");
    }

    // 4) Area two-level update + AnnotationConnector follow + single Undo.
    {
      canvas->LoadTopology(0);
      const localroute::Id ab1 =
          canvas->AddBlockFromTemplate(basic, QPointF(300.0, 200.0));
      const localroute::Id ab2 =
          canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
      (void)canvas->AddWire(ab1, 200, ab2, 100);
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {ab1, ab2});
      canvas->CreateAreaFromSelection();
      require(CanvasTestPeer::StepSmokeAreaCount(canvas) == 1,
              "CreateAreaFromSelection must create 1 Area");
      const localroute::Rect orig_area =
          canvas->canvas_model().annotations().back().rect;

      CanvasAnnotation note;
      note.id = 995;
      note.kind = CanvasAnnotationKind::kNote;
      note.rect = {280.0, 140.0, 360.0, 180.0};
      note.text = "FollowTarget";
      canvas->mutable_canvas_model().annotations().push_back(note);
      canvas->AddAnnotationConnector(995, ab1, 0);
      const localroute::Rect orig_ab1 = canvas->router_view().block(ab1).rect;

      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      canvas->ArrangeSystemAutomatically();

      const localroute::Rect new_ab1 = canvas->router_view().block(ab1).rect;
      const localroute::Rect new_ab2 = canvas->router_view().block(ab2).rect;
      localroute::Rect new_area{};
      localroute::Rect new_note{};
      for (const CanvasAnnotation& ann : canvas->canvas_model().annotations()) {
        if (ann.kind == CanvasAnnotationKind::kArea) new_area = ann.rect;
        if (ann.id == 995) new_note = ann.rect;
      }
      require(new_area.l <= new_ab1.l && new_area.t <= new_ab1.t &&
                  new_area.r >= new_ab1.r && new_area.b >= new_ab1.b &&
                  new_area.l <= new_ab2.l && new_area.t <= new_ab2.t &&
                  new_area.r >= new_ab2.r && new_area.b >= new_ab2.b,
              "Auto Arrange must resize Area to enclose arranged member blocks");
      const double dx = new_ab1.l - orig_ab1.l;
      const double dy = new_ab1.t - orig_ab1.t;
      require(std::abs((new_note.l - note.rect.l) - dx) < 1e-6 &&
                  std::abs((new_note.t - note.rect.t) - dy) < 1e-6,
              "Auto Arrange must shift connected note by target block delta");

      require(canvas->Undo(), "Single Undo must revert Area + Note + Blocks");
      localroute::Rect undo_area{};
      localroute::Rect undo_note{};
      for (const CanvasAnnotation& ann : canvas->canvas_model().annotations()) {
        if (ann.kind == CanvasAnnotationKind::kArea) undo_area = ann.rect;
        if (ann.id == 995) undo_note = ann.rect;
      }
      require(std::abs(undo_area.l - orig_area.l) < 1e-6 &&
                  std::abs(undo_area.r - orig_area.r) < 1e-6 &&
                  std::abs(undo_note.l - note.rect.l) < 1e-6 &&
                  std::abs(undo_note.t - note.rect.t) < 1e-6,
              "Single Undo must restore exact Area and Note rects");
    }

    // 5) V3-B closed feedback loop auto-flip + atomic Undo/Redo in Sync & Async.
    for (const CanvasWidget::RouteMode rm :
         {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
      canvas->SetRouteMode(rm);
      canvas->LoadTopology(0);

      BlockTemplate in_tmpl = basic;
      in_tmpl.block_name = QStringLiteral("In");
      in_tmpl.kind = BlockKind::kInport;
      in_tmpl.left_pins = 0;

      BlockTemplate out_tmpl = basic;
      out_tmpl.block_name = QStringLiteral("Out");
      out_tmpl.kind = BlockKind::kOutport;
      out_tmpl.right_pins = 0;

      BlockTemplate sum_tmpl = basic;
      sum_tmpl.block_name = QStringLiteral("Sum");
      sum_tmpl.left_pins = 2;

      BlockTemplate delay_tmpl = basic;
      delay_tmpl.block_name = QStringLiteral("UnitDelay");
      delay_tmpl.kind = BlockKind::kUnitDelay;

      const localroute::Id f_in =
          canvas->AddBlockFromTemplate(in_tmpl, QPointF(0.0, 0.0));
      const localroute::Id f_sum =
          canvas->AddBlockFromTemplate(sum_tmpl, QPointF(140.0, 0.0));
      const localroute::Id f_pid =
          canvas->AddBlockFromTemplate(basic, QPointF(280.0, 0.0));
      const localroute::Id f_act =
          canvas->AddBlockFromTemplate(basic, QPointF(420.0, 0.0));
      const localroute::Id f_plant =
          canvas->AddBlockFromTemplate(basic, QPointF(560.0, 0.0));
      const localroute::Id f_out =
          canvas->AddBlockFromTemplate(out_tmpl, QPointF(700.0, 0.0));

      const localroute::Id fb_sensor =
          canvas->AddBlockFromTemplate(basic, QPointF(500.0, 180.0));
      const localroute::Id fb_delay =
          canvas->AddBlockFromTemplate(delay_tmpl, QPointF(340.0, 180.0));
      const localroute::Id fb_gain =
          canvas->AddBlockFromTemplate(basic, QPointF(180.0, 180.0));

      (void)canvas->AddWire(f_in, 200, f_sum, 100);
      (void)canvas->AddWire(f_sum, 200, f_pid, 100);
      (void)canvas->AddWire(f_pid, 200, f_act, 100);
      (void)canvas->AddWire(f_act, 200, f_plant, 100);
      (void)canvas->AddWire(f_plant, 200, f_out, 100);
      (void)canvas->AddWire(f_plant, 200, fb_sensor, 100);
      (void)canvas->AddWire(fb_sensor, 200, fb_delay, 100);
      (void)canvas->AddWire(fb_delay, 200, fb_gain, 100);
      (void)canvas->AddWire(fb_gain, 200, f_sum, 101);

      // In Async mode, wait briefly for initial AddWire routes to converge
      // to kValid before ArrangeSystemAutomatically captures before_routes.
      if (rm == CanvasWidget::RouteMode::kAsync) {
        for (int wait_i = 0; wait_i < 100; ++wait_i) {
          bool all_ready = true;
          for (const auto& rkv : canvas->router_view().all_routes()) {
            if (rkv.second.status != localroute::Status::kValid) {
              all_ready = false;
              break;
            }
          }
          if (all_ready) break;
          QApplication::processEvents();
          std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
      }

      const localroute::Rect orig_delay_r =
          canvas->router_view().block(fb_delay).rect;
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      canvas->ArrangeSystemAutomatically();

      auto verify_all_routes_valid = [&](const char* msg) {
        for (const auto& rkv : canvas->router_view().all_routes()) {
          require(rkv.second.status == localroute::Status::kValid &&
                      rkv.second.points.size() >= 2,
                  msg);
        }
      };
      verify_all_routes_valid(
          "Feedback auto-flip arrange must leave all wires kValid (zero kPending)");

      for (const localroute::Id fbid : {fb_sensor, fb_delay, fb_gain}) {
        const CanvasBlockState* fvis = canvas->canvas_model().FindBlock(fbid);
        require(fvis && fvis->flipped,
                "Pure feedback chain blocks must flip horizontally");
        const auto& pins = canvas->router_view().block(fbid).pins;
        require(pins.size() == 2 && (pins[0].dirs & localroute::kRight) != 0 &&
                    (pins[1].dirs & localroute::kLeft) != 0,
                "Flipped feedback block pins must swap kLeft/kRight");
      }
      require(!canvas->canvas_model().FindBlock(f_sum)->flipped &&
                  !canvas->canvas_model().FindBlock(f_plant)->flipped,
              "Forward backbone blocks must remain unflipped");

      const localroute::Rect arr_delay_r =
          canvas->router_view().block(fb_delay).rect;
      canvas->mutable_canvas_model().FindBlock(fb_delay)->name = "new delay";
      require(canvas->Undo(), "Feedback flip Undo must succeed");
      require(canvas->canvas_model().FindBlock(fb_delay)->name == "new delay",
              "undoing a flip must not overwrite a later label");
      verify_all_routes_valid(
          "Feedback flip Undo must leave all wires kValid (zero kPending)");
      for (const localroute::Id fbid : {fb_sensor, fb_delay, fb_gain}) {
        require(!canvas->canvas_model().FindBlock(fbid)->flipped,
                "Undo must restore flipped=false on feedback blocks");
        const auto& pins = canvas->router_view().block(fbid).pins;
        require(pins.size() == 2 && (pins[0].dirs & localroute::kLeft) != 0 &&
                    (pins[1].dirs & localroute::kRight) != 0,
                "Undo must restore original Pin::dirs on feedback blocks");
      }
      require(std::abs(canvas->router_view().block(fb_delay).rect.l -
                       orig_delay_r.l) < 1e-6,
              "Undo must restore pre-arrange UnitDelay rect");

      require(canvas->Redo(), "Feedback flip Redo must succeed");
      require(canvas->canvas_model().FindBlock(fb_delay)->name == "new delay",
              "redoing a flip must not overwrite a later label");
      verify_all_routes_valid(
          "Feedback flip Redo must leave all wires kValid (zero kPending)");
      require(canvas->canvas_model().FindBlock(fb_delay)->flipped &&
                  std::abs(canvas->router_view().block(fb_delay).rect.l -
                           arr_delay_r.l) < 1e-6,
              "Redo must restore flipped feedback state and arranged rect");
    }
    canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);

    // 6) V3-C 2-level nested Areas + named signal corridor widening + single Undo.
    {
      canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
      canvas->LoadTopology(0);
      const localroute::Id nb1 =
          canvas->AddBlockFromTemplate(basic, QPointF(260.0, 260.0));
      const localroute::Id nb2 =
          canvas->AddBlockFromTemplate(basic, QPointF(40.0, 40.0));
      const localroute::Id nb3 =
          canvas->AddBlockFromTemplate(basic, QPointF(440.0, 120.0));
      const localroute::Id nc1 = canvas->AddWire(nb1, 200, nb2, 100);
      (void)canvas->AddWire(nb2, 200, nb3, 100);
      canvas->mutable_canvas_model().EnsureSignal(nc1).name =
          "LongControlFeedbackSignalName";

      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {nb1, nb2});
      canvas->CreateAreaFromSelection();  // Inner Area
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {nb1, nb2, nb3});
      canvas->CreateAreaFromSelection();  // Outer Area enclosing Inner Area + nb3

      std::vector<localroute::Rect> orig_areas;
      for (const CanvasAnnotation& ann : canvas->canvas_model().annotations()) {
        if (ann.kind == CanvasAnnotationKind::kArea) {
          orig_areas.push_back(ann.rect);
        }
      }
      require(orig_areas.size() == 2,
              "Expected 2 nested Areas before V3-C arrange");

      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      canvas->ArrangeSystemAutomatically();

      std::vector<localroute::Rect> arr_areas;
      for (const CanvasAnnotation& ann : canvas->canvas_model().annotations()) {
        if (ann.kind == CanvasAnnotationKind::kArea) {
          arr_areas.push_back(ann.rect);
        }
      }
      require(arr_areas.size() == 2,
              "Nested Areas must remain intact after V3-C arrange");
      // Determine outer vs inner by area size.
      auto area_sz = [](const localroute::Rect& r) {
        return (r.r - r.l) * (r.b - r.t);
      };
      const localroute::Rect outer_arr =
          area_sz(arr_areas[0]) >= area_sz(arr_areas[1]) ? arr_areas[0]
                                                         : arr_areas[1];
      const localroute::Rect inner_arr =
          area_sz(arr_areas[0]) < area_sz(arr_areas[1]) ? arr_areas[0]
                                                        : arr_areas[1];
      require(outer_arr.l <= inner_arr.l && outer_arr.r >= inner_arr.r &&
                  outer_arr.t <= inner_arr.t && outer_arr.b >= inner_arr.b,
              "Outer Area must strictly enclose inner Area after nested arrange");
      const localroute::Rect r_nb1 = canvas->router_view().block(nb1).rect;
      const localroute::Rect r_nb2 = canvas->router_view().block(nb2).rect;
      require((r_nb2.l - r_nb1.r) >= 90.0,
              "Signal name label hint must widen corridor between nb1 and nb2");

      require(canvas->Undo(), "Single Undo must revert nested Areas");
      std::vector<localroute::Rect> undo_areas;
      for (const CanvasAnnotation& ann : canvas->canvas_model().annotations()) {
        if (ann.kind == CanvasAnnotationKind::kArea) {
          undo_areas.push_back(ann.rect);
        }
      }
      require(undo_areas.size() == 2 &&
                  std::abs(undo_areas[0].l - orig_areas[0].l) < 1e-6 &&
                  std::abs(undo_areas[1].l - orig_areas[1].l) < 1e-6,
              "Single Undo must restore exact nested Area geometry");
    }

    // 7) 1,000-block realistic control-system preset: valid Auto Arrange with
    //    zero budget truncation, automatic feedback flip on Z_0 (block 12),
    //    all routes valid, and clean Undo restoration.
    {
      canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
      canvas->LoadTopology(1000);
      require(canvas->router_view().all_blocks().size() == 1000,
              "LoadTopology(1000) must create 1000 control blocks");
      const CanvasBlockState* z0_before = canvas->canvas_model().FindBlock(12);
      require(z0_before && z0_before->kind == BlockKind::kUnitDelay &&
                  !z0_before->flipped,
              "Z_0 (block 12) must load as unflipped UnitDelay");

      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      canvas->ArrangeSystemAutomatically();

      const CanvasBlockState* z0_after = canvas->canvas_model().FindBlock(12);
      require(z0_after && z0_after->flipped,
              "Auto Arrange on 1,000-block control preset must flip Z_0 "
              "without budget skip");
      for (const auto& rkv : canvas->router_view().all_routes()) {
        require(rkv.second.status == localroute::Status::kValid &&
                    rkv.second.points.size() >= 2,
                "All 1,000-block control routes must remain kValid after "
                "Auto Arrange");
      }

      require(canvas->Undo(), "Undo of 1,000-block Auto Arrange must succeed");
      const CanvasBlockState* z0_undo = canvas->canvas_model().FindBlock(12);
      require(z0_undo && !z0_undo->flipped,
              "Undo must restore unflipped Z_0 on 1,000-block preset");
    }

    // 8) Bottom-left Bird's-Eye Minimap: anti-overlap positioning, Auto/Always/
    //    Off state machine, close button, kMinimapPan jump/drag, wheel zoom,
    //    and zero redundant offscreen QImage rebuilds during pan & zoom.
    {
      canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
      canvas->SetMinimapMode(canvas::core::MinimapMode::kAuto);
      canvas->LoadTopology(0);
      const localroute::Id m_left =
          canvas->AddBlockFromTemplate(basic, QPointF(-1500.0, 0.0));
      const localroute::Id m_right =
          canvas->AddBlockFromTemplate(basic, QPointF(1500.0, 0.0));
      (void)m_right;
      canvas->FitAll();
      QApplication::processEvents();
      require(!canvas->ShouldShowMinimap(),
              "kAuto minimap must stay hidden when entire diagram fits viewport");

      // Zoom in past viewport bounds -> minimap appears automatically in the
      // bottom-left quadrant without overlapping editor_palette_.
      const QPointF center_scr(canvas->width() * 0.5, canvas->height() * 0.5);
      for (int i = 0; i < 6; ++i) {
        CanvasTestPeer::StepSmokeWheel(canvas, center_scr, 120);
      }
      require(canvas->ShouldShowMinimap(),
              "kAuto minimap must appear automatically when content overflows");
      const QRectF mrect = canvas->minimap_rect();
      require(mrect.left() < canvas->width() * 0.5 &&
                  mrect.bottom() > canvas->height() * 0.5,
              "Minimap must dock in the bottom-left quadrant");
      const QRect pal = canvas->editor_palette_geometry();
      if (!pal.isNull()) {
        require(!mrect.intersects(QRectF(pal)),
                "Bottom-left minimap must not overlap editor_palette_");
      }

      // Trigger first paint to build offscreen QImage cache, then pan & zoom
      // and verify rebuild count stays completely unchanged.
      (void)canvas->grab();
      QApplication::processEvents();
      const std::size_t builds_before = canvas->minimap_cache_rebuild_count();
      require(builds_before >= 1,
              "Minimap must populate offscreen QImage cache on initial paint");

      const double zoom_before_mm_wheel = canvas->zoom();
      CanvasTestPeer::StepSmokeWheel(canvas, mrect.center(), 120);
      (void)canvas->grab();
      QApplication::processEvents();
      require(canvas->zoom() > zoom_before_mm_wheel,
              "Scrolling wheel inside MinimapRect must zoom canvas");
      require(canvas->minimap_cache_rebuild_count() == builds_before,
              "Zooming canvas must NOT rebuild offscreen minimap cache");

      // Click & drag inside minimap jumps viewport and never dismisses kAuto.
      const QPointF pan_before_mm = canvas->pan_offset();
      const QPointF click_pt(mrect.left() + mrect.width() * 0.25,
                             mrect.top() + mrect.height() * 0.65);
      const QPointF drag_pt(mrect.left() + mrect.width() * 0.72,
                            mrect.top() + mrect.height() * 0.65);
      MouseDrag(canvas,
                CanvasTestPeer::StepSmokeScreenToWorld(canvas, click_pt),
                CanvasTestPeer::StepSmokeScreenToWorld(canvas, drag_pt));
      (void)canvas->grab();
      QApplication::processEvents();
      require(canvas->ShouldShowMinimap() &&
                  (canvas->pan_offset() - pan_before_mm).manhattanLength() > 5.0,
              "Minimap pan click/drag must navigate canvas and stay visible in kAuto");
      require(canvas->minimap_cache_rebuild_count() == builds_before,
              "Minimap panning must NOT rebuild offscreen minimap cache");

      // Changing selection marks minimap dirty and triggers 1 offscreen rebuild.
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {m_left});
      (void)canvas->grab();
      QApplication::processEvents();
      require(canvas->minimap_cache_rebuild_count() == builds_before + 1,
              "Selection change must refresh offscreen minimap highlight");

      // FitAll hides kAuto, kAlways forces visible, close button sets kOff.
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      canvas->FitAll();
      require(!canvas->ShouldShowMinimap(),
              "FitAll must auto-hide minimap in kAuto mode");
      canvas->SetMinimapMode(canvas::core::MinimapMode::kAlways);
      require(canvas->ShouldShowMinimap(),
              "kAlways mode must keep minimap visible even when fitted");
      const QPointF close_center = canvas->minimap_close_rect().center();
      MouseClick(canvas,
                 CanvasTestPeer::StepSmokeScreenToWorld(canvas, close_center));
      require(canvas->minimap_mode() == canvas::core::MinimapMode::kOff &&
                  !canvas->ShouldShowMinimap(),
              "Clicking minimap close button must switch mode to kOff");
      canvas->SetMinimapMode(canvas::core::MinimapMode::kAuto);
    }

    // Batch regression: rotated block never auto-flipped, target_area_id
    // translates with Area, and Minimap intercepts all clicks/double-clicks/
    // context-menu/Esc/Space drags cleanly.
    {
      canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
      canvas->LoadTopology(0);
      const localroute::Id f_a =
          canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
      const localroute::Id f_b =
          canvas->AddBlockFromTemplate(basic, QPointF(200.0, 0.0));
      const localroute::Id f_rot =
          canvas->AddBlockFromTemplate(basic, QPointF(100.0, 120.0));
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {f_rot});
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_R, Qt::ControlModifier);
      require(canvas->canvas_model().FindBlock(f_rot)->quarter_turns == 1,
              "Ctrl+R must set quarter_turns=1");
      // Feedback cycle: f_a -> f_b -> f_rot -> f_a so f_rot is a feedback node.
      const auto& fb_blocks = canvas->router_view().all_blocks();
      const auto find_pin = [&](localroute::Id bid, unsigned dir) {
        for (const auto& p : fb_blocks.at(bid).pins) {
          if (p.dirs & dir) return p.id;
        }
        return fb_blocks.at(bid).pins.front().id;
      };
      (void)canvas->AddWire(f_a, find_pin(f_a, localroute::kRight),
                            f_b, find_pin(f_b, localroute::kLeft));
      (void)canvas->AddWire(f_b, find_pin(f_b, localroute::kRight),
                            f_rot, find_pin(f_rot, localroute::kDown));
      (void)canvas->AddWire(f_rot, find_pin(f_rot, localroute::kUp),
                            f_a, find_pin(f_a, localroute::kLeft));

      // Create an Area around f_a and attach an AnnotationConnector via target_area_id.
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {f_a});
      canvas->CreateAreaFromSelection();
      localroute::Id area_id = 0;
      for (const auto& ann : canvas->canvas_model().annotations()) {
        if (ann.kind == CanvasAnnotationKind::kArea) {
          area_id = ann.id;
          break;
        }
      }
      require(area_id != 0, "CreateAreaFromSelection must create an Area");
      CanvasAnnotation note;
      note.id = 9001;
      note.kind = CanvasAnnotationKind::kNote;
      note.rect = {20.0, -80.0, 120.0, -40.0};
      note.text = "AreaNote";
      canvas->mutable_canvas_model().annotations().push_back(note);
      canvas->AddAnnotationConnector(9001, 0, area_id);
      const localroute::Rect area_before = [&]() {
        for (const auto& ann : canvas->canvas_model().annotations()) {
          if (ann.id == area_id) return ann.rect;
        }
        return localroute::Rect{};
      }();
      const localroute::Rect note_before = note.rect;

      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      canvas->ArrangeSystemAutomatically();
      require(!canvas->canvas_model().FindBlock(f_rot)->flipped,
              "Rotated block (quarter_turns != 0) must NOT be auto-flipped");
      localroute::Rect area_after{};
      localroute::Rect note_after{};
      for (const auto& ann : canvas->canvas_model().annotations()) {
        if (ann.id == area_id) area_after = ann.rect;
        if (ann.id == 9001) note_after = ann.rect;
      }
      const double expected_dx =
          (area_after.l + area_after.r) * 0.5 -
          (area_before.l + area_before.r) * 0.5;
      const double expected_dy =
          (area_after.t + area_after.b) * 0.5 -
          (area_before.t + area_before.b) * 0.5;
      require(std::abs((note_after.l - note_before.l) - expected_dx) < 1e-3 &&
                  std::abs((note_after.t - note_before.t) - expected_dy) < 1e-3,
              "Annotation linked via target_area_id must move with Area");

      // Minimap Esc / Space ghost drag, double-click, right-click, and FormatPainter.
      canvas->LoadTopology(0);
      const localroute::Id mm_far =
          canvas->AddBlockFromTemplate(basic, QPointF(2600.0, 2600.0));
      const localroute::Id mm_origin =
          canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
      canvas->SetMinimapMode(canvas::core::MinimapMode::kAlways);
      canvas->ResetLocalView();
      const QRectF mrect = canvas->minimap_rect();
      const QPointF mcenter_screen = mrect.center();

      // Double-click inside Minimap must not open Quick Insert or Inline Editor.
      CanvasTestPeer::StepSmokeDoubleClick(canvas, CanvasTestPeer::StepSmokeScreenToWorld(canvas, mcenter_screen));
      require(!canvas->has_inline_editor(),
              "Double-click inside Minimap must not trigger inline edit");

      // Right-click & context menu inside Minimap must not trigger contextMenuEvent.
      CanvasTestPeer::SetSuppressContextMenuPopupForTest(canvas, true);
      const auto ctx_before = canvas->context_menu_trigger_count();
      MouseClick(canvas,
                 CanvasTestPeer::StepSmokeScreenToWorld(canvas, mcenter_screen),
                 Qt::RightButton);
      CanvasTestPeer::StepSmokeContextMenu(canvas, CanvasTestPeer::StepSmokeScreenToWorld(canvas, mcenter_screen));
      require(canvas->context_menu_trigger_count() == ctx_before,
              "Right-click / contextMenu inside Minimap must be blocked");
      CanvasTestPeer::SetSuppressContextMenuPopupForTest(canvas, false);

      // Format Painter active + clicking Minimap must NOT exit Format Painter or paint.
      CanvasTestPeer::StepSmokeStartFormatPainter(canvas, mm_origin);
      MouseClick(canvas, CanvasTestPeer::StepSmokeScreenToWorld(
                             canvas, mcenter_screen));
      require(canvas->format_painter_active(),
              "Format Painter click inside Minimap must stay intercepted by Minimap");
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Escape);  // exit Format Painter

      // Esc during Space-hold kMinimapPan must cancel drag_kind_ (no ghost pan).
      canvas->SetMinimapMode(canvas::core::MinimapMode::kOff);
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Space);
      QEventLoop sp_loop;
      QTimer::singleShot(320, &sp_loop, &QEventLoop::quit);
      sp_loop.exec();
      require(canvas->ShouldShowMinimap(), "Space hold should reveal minimap");
      CanvasTestPeer::StepSmokeMousePress(canvas, CanvasTestPeer::StepSmokeScreenToWorld(canvas, mcenter_screen),
                                  Qt::LeftButton);
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Escape);
      const QPointF pan_after_esc = canvas->pan_offset();
      CanvasTestPeer::StepSmokeMouseMove(canvas, CanvasTestPeer::StepSmokeScreenToWorld(canvas, mcenter_screen + QPointF(30.0, 20.0)));
      require((canvas->pan_offset() - pan_after_esc).manhattanLength() < 1e-6,
              "Esc during minimap drag must cancel kMinimapPan (no ghost drag)");
      CanvasTestPeer::StepSmokeMouseRelease(canvas, CanvasTestPeer::StepSmokeScreenToWorld(canvas, mcenter_screen + QPointF(30.0, 20.0)),
          Qt::LeftButton);
      CanvasTestPeer::StepSmokeKeyRelease(canvas, Qt::Key_Space);

      // Short Space + clicking close button in kAuto must NOT trigger FitAll().
      canvas->SetMinimapMode(canvas::core::MinimapMode::kAuto);
      canvas->ResetLocalView();
      const double zoom_before_space_x = canvas->zoom();
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Space);
      const QPointF x_pt = canvas->minimap_close_rect().center();
      MouseClick(canvas, CanvasTestPeer::StepSmokeScreenToWorld(canvas, x_pt));
      CanvasTestPeer::StepSmokeKeyRelease(canvas, Qt::Key_Space);
      require(canvas->minimap_mode() == canvas::core::MinimapMode::kOff &&
                  std::abs(canvas->zoom() - zoom_before_space_x) < 1e-6,
              "Closing minimap while Space is held must not fire FitAll()");
      (void)mm_far;
      canvas->SetMinimapMode(canvas::core::MinimapMode::kAuto);
    }

    // -------------------------------------------------------------------------
    // Phase E1 L3 E2E regressions:
    // 1) D4 non-commutativity: Ctrl+R (90 CW) -> Ctrl+I (Flip H) -> auto_rotate
    //    arrange -> atomic Undo/Redo parity with TransformPhysicalBlockPins.
    // 2) InferElectricalRole false-positive immunity (Vref/Rail_to_Rail_OpAmp/
    //    R_source/dual-domain) & kGroundRef/kPowerRail default orientation lock.
    // -------------------------------------------------------------------------
    {
      using canvas::core::InteractionConfig;
      const InteractionConfig saved_ic = canvas->interaction_config();

      auto verify_pins_match_d4 = [&](localroute::Id bid,
                                      const std::vector<localroute::Pin>& base) {
        const CanvasBlockState* vis = canvas->canvas_model().FindBlock(bid);
        require(vis != nullptr, "Phase E1 L3 block visual must exist");
        std::vector<localroute::Pin> exp = base;
        if (vis->flipped) {
          exp = localroute::TransformPhysicalBlockPins(exp, false, true);
        }
        const int norm_qt = ((vis->quarter_turns % 4) + 4) % 4;
        for (int t = 0; t < norm_qt; ++t) {
          exp = localroute::TransformPhysicalBlockPins(exp, true, false);
        }
        const auto& actual = canvas->router_view().block(bid).pins;
        require(actual.size() == exp.size(), "D4 pin count mismatch");
        for (std::size_t i = 0; i < exp.size(); ++i) {
          require(actual[i].id == exp[i].id &&
                      std::abs(actual[i].x - exp[i].x) <= 1e-9 &&
                      std::abs(actual[i].y - exp[i].y) <= 1e-9 &&
                      actual[i].dirs == exp[i].dirs,
                  "L3 block pins must match canonical R_cw^qt o F_h transform");
        }
      };

      canvas->LoadTopology(0);
      BlockTemplate phys_tmpl = basic;
      phys_tmpl.kind = BlockKind::kPhysicalComponent;
      phys_tmpl.domain = PhysicalDomain::kElectrical;
      const localroute::Id ps =
          canvas->AddBlockFromTemplate(phys_tmpl, QPointF(0.0, 0.0));
      const localroute::Id pm =
          canvas->AddBlockFromTemplate(phys_tmpl, QPointF(160.0, 0.0));
      const localroute::Id pd =
          canvas->AddBlockFromTemplate(phys_tmpl, QPointF(320.0, 0.0));

      // Name physical components so role inference leaves them unlocked.
      canvas->mutable_canvas_model().FindBlock(ps)->name = "DC_Source";
      canvas->mutable_canvas_model().FindBlock(pm)->name = "AsymComp";
      canvas->mutable_canvas_model().FindBlock(pd)->name = "LoadComp";

      // Wire and mark signals as physical electrical before Ctrl+R -> Ctrl+I.
      auto add_phys_wire = [&](localroute::Id s, localroute::Id sp,
                               localroute::Id d, localroute::Id dp) {
        const localroute::Id cid = canvas->AddWire(s, sp, d, dp);
        if (auto* sv = canvas->mutable_canvas_model().FindSignal(cid)) {
          sv->type = canvas::core::SignalType::kPhysical;
          sv->domain = PhysicalDomain::kElectrical;
        }
        return cid;
      };
      add_phys_wire(ps, 200, pm, 100);
      add_phys_wire(pm, 200, pd, 100);
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {pm});
      const std::vector<localroute::Pin> pm_initial_pins =
          canvas->router_view().block(pm).pins;

      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_R, Qt::ControlModifier);
      require(canvas->canvas_model().FindBlock(pm)->quarter_turns == 1 &&
                  !canvas->canvas_model().FindBlock(pm)->flipped,
              "Ctrl+R must set quarter_turns=1, flipped=false");
      verify_pins_match_d4(pm, pm_initial_pins);

      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_I, Qt::ControlModifier);
      require(canvas->canvas_model().FindBlock(pm)->flipped &&
                  canvas->canvas_model().FindBlock(pm)->quarter_turns == 3,
              "Ctrl+I after quarter_turns=1 must set flipped=true, "
              "quarter_turns=3 under R_cw^qt o F_h");
      verify_pins_match_d4(pm, pm_initial_pins);

      const localroute::Rect pre_arr_rect =
          canvas->router_view().block(pm).rect;
      const bool pre_arr_flipped = canvas->canvas_model().FindBlock(pm)->flipped;
      const int pre_arr_qt =
          canvas->canvas_model().FindBlock(pm)->quarter_turns;
      const std::vector<localroute::Pin> pre_arr_pins =
          canvas->router_view().block(pm).pins;

      InteractionConfig rot_ic = saved_ic;
      rot_ic.auto_layout.auto_rotate_physical_components = true;
      canvas->ApplyInteractionConfig(rot_ic);
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      canvas->ArrangeSystemAutomatically();

      for (const auto& kv : canvas->router_view().all_conns()) {
        require(canvas->router_view().route(kv.first).status ==
                    localroute::Status::kValid,
                "Phase E1 L3 auto-rotate arrange must leave all wires kValid");
      }
      verify_pins_match_d4(pm, pm_initial_pins);
      const localroute::Rect post_arr_rect =
          canvas->router_view().block(pm).rect;
      const bool post_arr_flipped =
          canvas->canvas_model().FindBlock(pm)->flipped;
      const int post_arr_qt =
          canvas->canvas_model().FindBlock(pm)->quarter_turns;
      const std::vector<localroute::Pin> post_arr_pins =
          canvas->router_view().block(pm).pins;

      require(canvas->Undo(), "Phase E1 L3 auto-arrange Undo must succeed");
      {
        const auto* v = canvas->canvas_model().FindBlock(pm);
        const auto& r = canvas->router_view().block(pm).rect;
        require(v && v->flipped == pre_arr_flipped &&
                    v->quarter_turns == pre_arr_qt &&
                    std::abs(r.l - pre_arr_rect.l) < 1e-6 &&
                    std::abs(r.t - pre_arr_rect.t) < 1e-6 &&
                    canvas->router_view().block(pm).pins.size() ==
                        pre_arr_pins.size(),
                "Undo must atomically restore D4 pose, rect, and pins");
        for (const auto& kv : canvas->router_view().all_conns()) {
          require(canvas->router_view().route(kv.first).status ==
                      localroute::Status::kValid,
                  "Undo must leave all wires kValid");
        }
      }

      require(canvas->Redo(), "Phase E1 L3 auto-arrange Redo must succeed");
      {
        const auto* v = canvas->canvas_model().FindBlock(pm);
        const auto& r = canvas->router_view().block(pm).rect;
        require(v && v->flipped == post_arr_flipped &&
                    v->quarter_turns == post_arr_qt &&
                    std::abs(r.l - post_arr_rect.l) < 1e-6 &&
                    std::abs(r.t - post_arr_rect.t) < 1e-6 &&
                    canvas->router_view().block(pm).pins.size() ==
                        post_arr_pins.size(),
                "Redo must atomically restore arranged D4 pose, rect, and pins");
        verify_pins_match_d4(pm, pm_initial_pins);
      }

      // 2) InferElectricalRole immunity + kGroundRef / kPowerRail / dual-domain lock.
      struct RoleChain {
        const char* type_id;
        const char* name;
        PhysicalDomain sec_dom;
        bool expect_locked;
      };
      std::vector<RoleChain> cases = {
          {"phys.vref", "Vref", PhysicalDomain::kNone, false},
          {"phys.opamp", "Rail_to_Rail_OpAmp", PhysicalDomain::kNone, false},
          {"phys.resistor", "R_source", PhysicalDomain::kNone, false},
          {"phys.heater", "Ground_Heater", PhysicalDomain::kThermal, true},
          {"phys.ground", "GND", PhysicalDomain::kNone, true},
          {"phys.vcc", "VCC", PhysicalDomain::kNone, true},
      };
      for (auto& rc : cases) {
        canvas->LoadTopology(0);
        const localroute::Id a_id =
            canvas->AddBlockFromTemplate(phys_tmpl, QPointF(0.0, 0.0));
        const localroute::Id mid =
            canvas->AddBlockFromTemplate(phys_tmpl, QPointF(160.0, 0.0));
        const localroute::Id b_id =
            canvas->AddBlockFromTemplate(phys_tmpl, QPointF(320.0, 0.0));
        // Lock endpoints via obstacle/fixed semantics? Keep pins, give mid a
        // 180-deg backward pose (Ctrl+R twice) so unlocked components rotate back
        // to quarter_turns == 0 while locked ones stay stuck at quarter_turns == 2!
        auto* ma = canvas->mutable_canvas_model().FindBlock(a_id);
        ma->name = "LeftFixed";
        ma->type_id = "phys.block";
        ma->kind = BlockKind::kPhysicalComponent;
        ma->domain = PhysicalDomain::kElectrical;
        ma->secondary_domain = PhysicalDomain::kThermal;  // Locked orientation!

        auto* mb = canvas->mutable_canvas_model().FindBlock(b_id);
        mb->name = "RightFixed";
        mb->type_id = "phys.block";
        mb->kind = BlockKind::kPhysicalComponent;
        mb->domain = PhysicalDomain::kElectrical;
        mb->secondary_domain = PhysicalDomain::kThermal;  // Locked orientation!

        auto* mm = canvas->mutable_canvas_model().FindBlock(mid);
        mm->type_id = rc.type_id;
        mm->name = rc.name;
        mm->kind = BlockKind::kPhysicalComponent;
        mm->domain = PhysicalDomain::kElectrical;
        mm->secondary_domain = rc.sec_dom;

        CanvasTestPeer::StepSmokeSelectBlocks(canvas, {mid});
        CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_R, Qt::ControlModifier);
        CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_R, Qt::ControlModifier);
        require(canvas->canvas_model().FindBlock(mid)->quarter_turns == 2,
                "Manual pre-rotation must set quarter_turns=2");
        add_phys_wire(a_id, 200, mid, 100);
        add_phys_wire(mid, 200, b_id, 100);

        CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
        canvas->ArrangeSystemAutomatically();
        const int qt_after = canvas->canvas_model().FindBlock(mid)->quarter_turns;
        if (rc.expect_locked) {
          require(qt_after == 2,
                  "GND/VCC/dual-domain block must preserve orientation lock "
                  "during auto_rotate arrange");
        } else {
          require(qt_after == 0,
                  "Vref / Rail_to_Rail_OpAmp / R_source must NOT be locked by "
                  "false InferElectricalRole classification");
        }
      }

      canvas->ApplyInteractionConfig(saved_ic);
    }

    // -------------------------------------------------------------------------
    // Phase E2 L3 Hybrid closed-loop E2E regression:
    // Upper physical circuit (Source -> Switch -> Sensor) + cross-domain
    // sense/drive wires + lower directed PI/PWM chain; verify ArrangeSystemAutomatically()
    // adaptive RTL, atomic Undo()/Redo(), and 100% kValid wires without kPending.
    // -------------------------------------------------------------------------
    {
      canvas->LoadTopology(0);
      BlockTemplate phys_tmpl = basic;
      phys_tmpl.kind = BlockKind::kPhysicalComponent;
      phys_tmpl.domain = PhysicalDomain::kElectrical;

      const localroute::Id h_src =
          canvas->AddBlockFromTemplate(phys_tmpl, QPointF(0.0, 0.0));
      const localroute::Id h_sw =
          canvas->AddBlockFromTemplate(phys_tmpl, QPointF(140.0, 0.0));
      const localroute::Id h_sen =
          canvas->AddBlockFromTemplate(phys_tmpl, QPointF(280.0, 0.0));
      canvas->mutable_canvas_model().FindBlock(h_src)->name = "DC_Source";
      canvas->mutable_canvas_model().FindBlock(h_sw)->name = "Switch";
      canvas->mutable_canvas_model().FindBlock(h_sen)->name = "Sensor";

      const localroute::Id h_pi =
          canvas->AddBlockFromTemplate(basic, QPointF(40.0, 180.0));
      const localroute::Id h_pwm =
          canvas->AddBlockFromTemplate(basic, QPointF(180.0, 180.0));
      canvas->mutable_canvas_model().FindBlock(h_pi)->name = "PI";
      canvas->mutable_canvas_model().FindBlock(h_pwm)->name = "PWM";

      const localroute::Id c_phys = canvas->AddWire(h_src, 200, h_sw, 100);
      if (auto* sv = canvas->mutable_canvas_model().FindSignal(c_phys)) {
        sv->type = canvas::core::SignalType::kPhysical;
        sv->domain = PhysicalDomain::kElectrical;
      }
      const localroute::Id c_phys2 = canvas->AddWire(h_sw, 200, h_sen, 100);
      if (auto* sv = canvas->mutable_canvas_model().FindSignal(c_phys2)) {
        sv->type = canvas::core::SignalType::kPhysical;
        sv->domain = PhysicalDomain::kElectrical;
      }
      // Sense from right-most physical block -> PI -> PWM -> drive left-most
      // physical block (h_src), triggering lower control RTL!
      (void)canvas->AddWire(h_sen, 200, h_pi, 100);
      (void)canvas->AddWire(h_pi, 200, h_pwm, 100);
      (void)canvas->AddWire(h_pwm, 200, h_src, 100);

      const localroute::Rect before_pi_rect =
          canvas->router_view().block(h_pi).rect;
      const bool before_pi_flip = canvas->canvas_model().FindBlock(h_pi)->flipped;

      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      canvas->ArrangeSystemAutomatically();

      for (const auto& kv : canvas->router_view().all_conns()) {
        require(canvas->router_view().route(kv.first).status ==
                    localroute::Status::kValid,
                "Phase E2 hybrid closed-loop arrange must leave all wires kValid");
      }
      const localroute::Rect after_pi_rect =
          canvas->router_view().block(h_pi).rect;
      const localroute::Rect after_pwm_rect =
          canvas->router_view().block(h_pwm).rect;
      const double pi_cx = 0.5 * (after_pi_rect.l + after_pi_rect.r);
      const double pwm_cx = 0.5 * (after_pwm_rect.l + after_pwm_rect.r);
      require(pi_cx > pwm_cx,
              "Closed-loop hybrid arrange must flip lower PI->PWM flow RTL");
      require(canvas->canvas_model().FindBlock(h_pi)->flipped &&
                  canvas->canvas_model().FindBlock(h_pwm)->flipped,
              "Closed-loop hybrid arrange must flip both h_pi and h_pwm");
      auto check_mirrored_pins = [&](localroute::Id bid, const char* msg) {
        const auto& pins = canvas->router_view().block(bid).pins;
        bool saw_100_right = false;
        bool saw_200_left = false;
        for (const auto& p : pins) {
          if (p.id == 100 && (p.dirs & localroute::kRight)) saw_100_right = true;
          if (p.id == 200 && (p.dirs & localroute::kLeft)) saw_200_left = true;
        }
        require(saw_100_right && saw_200_left, msg);
      };
      check_mirrored_pins(h_pi, "h_pi pins must mirror horizontally under RTL");
      check_mirrored_pins(h_pwm,
                          "h_pwm pins must mirror horizontally under RTL");
      require(!canvas->canvas_model().FindBlock(h_src)->flipped &&
                  !canvas->canvas_model().FindBlock(h_sw)->flipped &&
                  !canvas->canvas_model().FindBlock(h_sen)->flipped,
              "Hybrid arrange must keep physical blocks unflipped");

      require(canvas->Undo(), "Phase E2 hybrid Undo must succeed");
      require(std::abs(canvas->router_view().block(h_pi).rect.l -
                       before_pi_rect.l) < 1e-6 &&
                  canvas->canvas_model().FindBlock(h_pi)->flipped ==
                      before_pi_flip,
              "Phase E2 Undo must restore exact rect and flip state");
      for (const auto& kv : canvas->router_view().all_conns()) {
        require(canvas->router_view().route(kv.first).status ==
                    localroute::Status::kValid,
                "Phase E2 Undo must leave all wires kValid (zero kPending)");
      }

      require(canvas->Redo(), "Phase E2 hybrid Redo must succeed");
      require(std::abs(canvas->router_view().block(h_pi).rect.l -
                       after_pi_rect.l) < 1e-6 &&
                  canvas->canvas_model().FindBlock(h_pi)->flipped &&
                  canvas->canvas_model().FindBlock(h_pwm)->flipped,
              "Phase E2 Redo must reapply arranged RTL pos and flip state");
      for (const auto& kv : canvas->router_view().all_conns()) {
        require(canvas->router_view().route(kv.first).status ==
                    localroute::Status::kValid,
                "Phase E2 Redo must leave all wires kValid");
      }
    }

    // -------------------------------------------------------------------------
    // Phase E2 L3 InferPhaseIndex positive/negative lexical guardrail check
    // -------------------------------------------------------------------------
    {
      auto run_named_three_wire_test = [&](const std::string& n0,
                                           const std::string& n1,
                                           const std::string& n2,
                                           bool expect_bundle) {
        canvas->LoadTopology(0);
        BlockTemplate ph_a = basic;
        ph_a.kind = BlockKind::kPhysicalComponent;
        ph_a.domain = PhysicalDomain::kElectrical;
        ph_a.left_pins = 0;
        ph_a.right_pins = 3;
        ph_a.height = 90.0;
        BlockTemplate ph_b = basic;
        ph_b.kind = BlockKind::kPhysicalComponent;
        ph_b.domain = PhysicalDomain::kElectrical;
        ph_b.left_pins = 5;
        ph_b.right_pins = 0;
        ph_b.height = 150.0;
        const localroute::Id b_a =
            canvas->AddBlockFromTemplate(ph_a, QPointF(0.0, 0.0));
        const localroute::Id b_b =
            canvas->AddBlockFromTemplate(ph_b, QPointF(220.0, 60.0));
        const localroute::Id w0 = canvas->AddWire(b_a, 200, b_b, 100);
        const localroute::Id w1 = canvas->AddWire(b_a, 201, b_b, 101);
        const localroute::Id w2 = canvas->AddWire(b_a, 202, b_b, 102);
        auto prep = [&](localroute::Id wid, const std::string& nm) {
          if (auto* sv = canvas->mutable_canvas_model().FindSignal(wid)) {
            sv->name = nm;
            sv->type = canvas::core::SignalType::kPhysical;
            sv->domain = PhysicalDomain::kElectrical;
          }
        };
        prep(w0, n0);
        prep(w1, n1);
        prep(w2, n2);
        CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
        canvas->ArrangeSystemAutomatically();
        for (const auto& kv : canvas->router_view().all_conns()) {
          require(canvas->router_view().route(kv.first).status ==
                      localroute::Status::kValid,
                  "L3 named electrical wires must remain kValid after arrange");
        }
        if (expect_bundle) {
          auto trunk_x = [&](localroute::Id wid) -> double {
            const auto& pts = canvas->router_view().route(wid).points;
            for (std::size_t i = 1; i < pts.size(); ++i) {
              if (std::abs(pts[i - 1].x - pts[i].x) <= 1e-6 &&
                  std::abs(pts[i - 1].y - pts[i].y) > 1.0) {
                return pts[i].x;
              }
            }
            return 0.0;
          };
          const double xa = trunk_x(w0);
          const double xb = trunk_x(w1);
          const double xc = trunk_x(w2);
          const bool ordered_dec =
              (xa > xb && xb > xc && (xa - xb) >= 11.9 && (xb - xc) >= 11.9);
          const bool ordered_inc =
              (xa < xb && xb < xc && (xb - xa) >= 11.9 && (xc - xb) >= 11.9);
          require(
              ordered_dec || ordered_inc,
              "L3 positive 3-phase names must preserve ordered bundle separation");
        }
      };
      run_named_three_wire_test("Phase A", "Phase B", "Phase C", true);
      run_named_three_wire_test("Va", "Vb", "Vc", true);
      run_named_three_wire_test("C_out", "10 A", "Node_A", false);
      run_named_three_wire_test("L1_sw", "Phase C", "Phase A", false);
    }

    // -------------------------------------------------------------------------
    // Electrical Library hybrid port initialization + manual wiring + 3 presets
    // (Boost scrambled -> auto-arrange -> Undo/Redo, Boost Closed-Loop, 3-Phase)
    // -------------------------------------------------------------------------
    {
      const auto& reg = canvas::core::BlockRegistry::Default();
      auto find_id_by_name = [&](const std::string& bname) -> localroute::Id {
        for (const auto& kv : canvas->canvas_model().blocks()) {
          if (kv.second.name == bname) return kv.first;
        }
        return 0;
      };
      auto verify_all_routes_valid_and_clear = [&](const char* ctx) {
        const auto& view = canvas->router_view();
        const auto& all_blocks = view.all_blocks();
        std::vector<localroute::Id> bids;
        bids.reserve(all_blocks.size());
        for (const auto& kv : all_blocks) bids.push_back(kv.first);
        for (std::size_t i = 0; i < bids.size(); ++i) {
          for (std::size_t j = i + 1; j < bids.size(); ++j) {
            const localroute::Rect& ra = all_blocks.at(bids[i]).rect;
            const localroute::Rect& rb = all_blocks.at(bids[j]).rect;
            const bool overlap = ra.l < rb.r - 1e-6 && ra.r > rb.l + 1e-6 &&
                                 ra.t < rb.b - 1e-6 && ra.b > rb.t + 1e-6;
            require(!overlap, ctx);
          }
        }
        for (const auto& kv : view.all_conns()) {
          const auto& rt = view.route(kv.first);
          require(rt.status == localroute::Status::kValid &&
                      rt.points.size() >= 2,
                  ctx);
          for (std::size_t si = 1; si < rt.points.size(); ++si) {
            const localroute::Point a = rt.points[si - 1];
            const localroute::Point b = rt.points[si];
            for (const auto& bkv : all_blocks) {
              if (bkv.first == kv.second.src || bkv.first == kv.second.dst) {
                continue;
              }
              const localroute::Rect inner = bkv.second.rect.Pad(-1.0);
              const bool hit =
                  std::max(a.x, b.x) > inner.l && std::min(a.x, b.x) < inner.r &&
                  std::max(a.y, b.y) > inner.t && std::min(a.y, b.y) < inner.b;
              require(!hit, ctx);
            }
          }
        }
      };

      // 1) Hybrid port initialization + manual AddWire signal typing
      canvas->LoadTopology(0);
      const auto* d_step = reg.FindByTypeId("builtin.sources.step");
      const auto* d_cvs =
          reg.FindByTypeId("builtin.electrical.controlled_voltage_source");
      const auto* d_ind = reg.FindByTypeId("builtin.electrical.inductor");
      const auto* d_cs = reg.FindByTypeId("builtin.electrical.current_sensor");
      const auto* d_scope = reg.FindByTypeId("builtin.sinks.scope");
      require(d_step && d_cvs && d_ind && d_cs && d_scope,
              "Missing electrical/source descriptors in registry");

      const localroute::Id u_step = canvas->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*d_step), QPointF(0.0, 0.0));
      const localroute::Id u_cvs = canvas->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*d_cvs), QPointF(160.0, 0.0));
      const localroute::Id u_ind = canvas->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*d_ind), QPointF(320.0, 0.0));
      const localroute::Id u_cs = canvas->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*d_cs), QPointF(480.0, 0.0));
      const localroute::Id u_scope = canvas->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*d_scope), QPointF(620.0, 120.0));

      const auto* vis_cvs = canvas->canvas_model().FindBlock(u_cvs);
      const auto* vis_cs = canvas->canvas_model().FindBlock(u_cs);
      require(vis_cvs && vis_cvs->physical_signal_pins.count(100) &&
                  vis_cvs->physical_signal_pins.at(100),
              "Controlled Voltage Source must initialize left control pin 100");
      require(vis_cs && vis_cs->physical_signal_pins.count(400) &&
                  vis_cs->physical_signal_pins.at(400),
              "Current Sensor must initialize bottom control pin 400");

      const localroute::Id w_ctrl1 = canvas->AddWire(u_step, 200, u_cvs, 100);
      const localroute::Id w_phys1 = canvas->AddWire(u_cvs, 300, u_ind, 100);
      const localroute::Id w_phys2 = canvas->AddWire(u_ind, 200, u_cs, 100);
      const localroute::Id w_ctrl2 = canvas->AddWire(u_cs, 400, u_scope, 100);

      const auto* s_ctrl1 = canvas->canvas_model().FindSignal(w_ctrl1);
      const auto* s_phys1 = canvas->canvas_model().FindSignal(w_phys1);
      const auto* s_phys2 = canvas->canvas_model().FindSignal(w_phys2);
      const auto* s_ctrl2 = canvas->canvas_model().FindSignal(w_ctrl2);
      require(s_ctrl1 && s_ctrl1->type == canvas::core::SignalType::kScalar &&
                  s_ctrl1->domain == PhysicalDomain::kNone,
              "Step -> CVS(100) must create normal scalar control wire");
      require(s_phys1 && s_phys1->type == canvas::core::SignalType::kPhysical &&
                  s_phys1->domain == PhysicalDomain::kElectrical,
              "CVS(300) -> Inductor(100) must create kPhysical+kElectrical wire");
      require(s_phys2 && s_phys2->type == canvas::core::SignalType::kPhysical &&
                  s_phys2->domain == PhysicalDomain::kElectrical,
              "Inductor(200) -> Current Sensor(100) must create kPhysical+kElectrical wire");
      require(s_ctrl2 && s_ctrl2->type == canvas::core::SignalType::kScalar &&
                  s_ctrl2->domain == PhysicalDomain::kNone,
              "Current Sensor(400) -> Scope(100) must create normal scalar control wire");

      // 1b) Interactive mouse-drag hybrid pin compatibility (ArePinsCompatible)
      {
        canvas->LoadTopology(0);
        const localroute::Id m_step = canvas->AddBlockFromTemplate(
            MakeTemplateFromDescriptor(*d_step), QPointF(0.0, 0.0));
        const localroute::Id m_cvs = canvas->AddBlockFromTemplate(
            MakeTemplateFromDescriptor(*d_cvs), QPointF(160.0, 0.0));
        const localroute::Id m_cs = canvas->AddBlockFromTemplate(
            MakeTemplateFromDescriptor(*d_cs), QPointF(320.0, 0.0));
        const localroute::Id m_scope = canvas->AddBlockFromTemplate(
            MakeTemplateFromDescriptor(*d_scope), QPointF(480.0, 100.0));
        auto drag_wire = [&](localroute::Id b1, localroute::Id p1,
                             localroute::Id b2, localroute::Id p2) {
          MouseDrag(canvas, PinWorldPos(*canvas, b1, p1),
                    PinWorldPos(*canvas, b2, p2));
        };
        // Control -> conserving physical port must be rejected.
        drag_wire(m_step, 200, m_cvs, 300);
        require(canvas->conn_count() == 0,
                "Drag-wire Step(200) -> CVS conserving pin 300 must be rejected");
        // Physical -> control port must be rejected.
        drag_wire(m_cs, 200, m_scope, 100);
        require(canvas->conn_count() == 0,
                "Drag-wire Current Sensor(200) -> Scope(100) must be rejected");
        // Control -> hybrid control port must succeed.
        drag_wire(m_step, 200, m_cvs, 100);
        require(canvas->conn_count() == 1,
                "Drag-wire Step(200) -> CVS control pin 100 must succeed");
        drag_wire(m_cs, 400, m_scope, 100);
        require(canvas->conn_count() == 2,
                "Drag-wire Current Sensor(400) -> Scope(100) must succeed");

        // Physical -> physical conserving port succeeds to create an existing
        // physical wire for Branch Gesture #3 & TryBranchToTargetBlock tests.
        drag_wire(m_cvs, 300, m_cs, 100);
        require(canvas->conn_count() == 3,
                "Drag-wire CVS(300) -> Current Sensor(100) must succeed");
        localroute::Id phys_cid = 0;
        for (const auto& kv : canvas->router_view().all_conns()) {
          if ((kv.second.src == m_cvs && kv.second.dst == m_cs) ||
              (kv.second.src == m_cs && kv.second.dst == m_cvs)) {
            phys_cid = kv.first;
            break;
          }
        }
        require(phys_cid != 0 &&
                    canvas->canvas_model().FindSignal(phys_cid)->type ==
                        canvas::core::SignalType::kPhysical,
                "CVS -> Current Sensor wire must be kPhysical");

        // Branch Gesture #3: reverse drag from control port onto physical wire
        // must be rejected cleanly.
        {
          const auto& pts = canvas->router_view().route(phys_cid).points;
          const std::size_t mid_i = pts.size() / 2;
          const QPointF wire_mid(
              0.5 * (pts[mid_i - 1].x + pts[mid_i].x),
              0.5 * (pts[mid_i - 1].y + pts[mid_i].y));
          const QPointF scope_in = PinWorldPos(*canvas, m_scope, 100);
          MouseDrag(canvas, scope_in, wire_mid);
          require(canvas->conn_count() == 3,
                  "Reverse branch from Scope(100) onto physical wire must be rejected");
        }

        // Ctrl+Click TryBranchToTargetBlock: physical wire -> control-only Scope
        // must be rejected cleanly.
        {
          CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
          CanvasTestPeer::StepSmokeSelectConns(canvas, {phys_cid});
          const auto& sr = canvas->router_view().block(m_scope).rect;
          const QPointF scope_c(0.5 * (sr.l + sr.r), 0.5 * (sr.t + sr.b));
          MouseClick(canvas, scope_c, Qt::LeftButton, Qt::ControlModifier);
          require(canvas->conn_count() == 3,
                  "TryBranchToTargetBlock physical wire -> Scope must be rejected");
        }

        // Ctrl+Click TryAutoConnectBlocks: control block -> conserving-only
        // resistor must be rejected; control -> IGBT control port connects ONLY
        // to control pin 100.
        {
          const auto* d_res = reg.FindByTypeId("builtin.physical.resistor");
          const auto* d_igbt = reg.FindByTypeId("builtin.electrical.igbt_switch");
          require(d_res && d_igbt, "Missing Resistor / IGBT descriptors");
          const localroute::Id m_step2 = canvas->AddBlockFromTemplate(
              MakeTemplateFromDescriptor(*d_step), QPointF(0.0, 280.0));
          const localroute::Id m_res = canvas->AddBlockFromTemplate(
              MakeTemplateFromDescriptor(*d_res), QPointF(160.0, 180.0));
          const localroute::Id m_igbt = canvas->AddBlockFromTemplate(
              MakeTemplateFromDescriptor(*d_igbt), QPointF(160.0, 280.0));
          const auto& rr = canvas->router_view().block(m_res).rect;
          const QPointF res_c(0.5 * (rr.l + rr.r), 0.5 * (rr.t + rr.b));
          CanvasTestPeer::StepSmokeSelectBlocks(canvas, {m_step2});
          MouseClick(canvas, res_c, Qt::LeftButton, Qt::ControlModifier);
          require(canvas->conn_count() == 3,
                  "TryAutoConnectBlocks Step -> Resistor must be rejected");

          const auto& ir = canvas->router_view().block(m_igbt).rect;
          const QPointF igbt_c(0.5 * (ir.l + ir.r), 0.5 * (ir.t + ir.b));
          CanvasTestPeer::StepSmokeSelectBlocks(canvas, {m_step2});
          MouseClick(canvas, igbt_c, Qt::LeftButton, Qt::ControlModifier);
          require(canvas->conn_count() == 4,
                  "TryAutoConnectBlocks Step -> IGBT control pin 100 must succeed");
          bool connected_ctrl_100 = false;
          for (const auto& kv : canvas->router_view().all_conns()) {
            if (kv.second.src == m_step2 && kv.second.dst == m_igbt &&
                kv.second.dp == 100) {
              const auto* sv = canvas->canvas_model().FindSignal(kv.first);
              connected_ctrl_100 =
                  (sv && sv->type != canvas::core::SignalType::kPhysical);
            }
          }
          require(connected_ctrl_100,
                  "TryAutoConnectBlocks Step -> IGBT must wire control pin 100");
        }
      }

      // 1c) LibraryWidget tree exposes Sources extras and Electrical category
      {
        auto* lib_w = win.library_widget();
        bool found_electrical_cat = false;
        int electrical_items = 0;
        for (int i = 0; i < lib_w->tree_widget()->topLevelItemCount(); ++i) {
          QTreeWidgetItem* top = lib_w->tree_widget()->topLevelItem(i);
          if (top && top->text(0) == QStringLiteral("Electrical")) {
            found_electrical_cat = true;
            electrical_items = top->childCount();
          }
        }
        require(found_electrical_cat && electrical_items == 14,
                "LibraryWidget must contain Electrical category with 14 components");
      }

      // 2) Preset -4: Boost Converter (scrambled -> auto-arrange -> Undo/Redo)
      canvas->LoadPresetBoostConverter();
      require(canvas->block_count() == 12 && canvas->conn_count() == 16,
              "Boost converter preset block/wire count mismatch");
      const localroute::Id id_a = find_id_by_name("A");
      const localroute::Id id_l = find_id_by_name("L");
      const localroute::Id id_rs = find_id_by_name("R_s");
      const localroute::Id id_d = find_id_by_name("D");
      const localroute::Id id_cvs = find_id_by_name("V_in_src");
      const localroute::Id id_vin = find_id_by_name("V_in");
      const localroute::Id id_igbt = find_id_by_name("IGBT");
      const localroute::Id id_vout = find_id_by_name("V_out");
      const localroute::Id id_c = find_id_by_name("C");
      const localroute::Id id_rload = find_id_by_name("R_load");
      const localroute::Id id_step = find_id_by_name("Step");
      const localroute::Id id_pulse = find_id_by_name("Pulse");
      require(id_a && id_l && id_rs && id_d && id_cvs && id_vin && id_igbt &&
                  id_vout && id_c && id_rload && id_step && id_pulse,
              "All 12 Boost preset blocks must exist");

      const localroute::Rect init_a_rect = canvas->router_view().block(id_a).rect;
      const localroute::Rect init_cvs_rect =
          canvas->router_view().block(id_cvs).rect;

      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      canvas->ArrangeSystemAutomatically();
      verify_all_routes_valid_and_clear(
          "Boost preset auto-arrange must have zero overlaps/crossings and 100% kValid");

      auto rect_of = [&](localroute::Id id) {
        return canvas->router_view().block(id).rect;
      };
      auto rcx = [&](localroute::Id id) {
        const auto r = rect_of(id);
        return 0.5 * (r.l + r.r);
      };
      auto rcy = [&](localroute::Id id) {
        const auto r = rect_of(id);
        return 0.5 * (r.t + r.b);
      };

      // Spine horizontal order: A -> L -> R_s -> D
      require(rcx(id_a) < rcx(id_l) && rcx(id_l) < rcx(id_rs) &&
                  rcx(id_rs) < rcx(id_d),
              "Boost spine must order A -> L -> R_s -> D left-to-right");
      const double spine_y = rcy(id_a);
      for (localroute::Id sid : {id_l, id_rs, id_d}) {
        require(std::abs(rcy(sid) - spine_y) <= 10.0,
                "Boost spine blocks must align horizontally");
      }
      // Spine adjacent series wires must share exact pin Y (<= 1e-3) and be
      // 2-point straight lines.
      require(std::abs(PinWorldPos(*canvas, id_a, 200).y() -
                       PinWorldPos(*canvas, id_l, 100).y()) <= 1e-3 &&
                  std::abs(PinWorldPos(*canvas, id_l, 200).y() -
                           PinWorldPos(*canvas, id_rs, 100).y()) <= 1e-3 &&
                  std::abs(PinWorldPos(*canvas, id_rs, 200).y() -
                           PinWorldPos(*canvas, id_d, 100).y()) <= 1e-3,
              "Boost spine horizontal pin axes must align within 1e-3");
      for (const auto& spair :
           {std::make_pair(id_a, id_l), std::make_pair(id_l, id_rs),
            std::make_pair(id_rs, id_d)}) {
        bool found_straight = false;
        for (const auto& kv : canvas->router_view().all_conns()) {
          if ((kv.second.src == spair.first && kv.second.dst == spair.second) ||
              (kv.second.src == spair.second && kv.second.dst == spair.first)) {
            if (canvas->router_view().route(kv.first).points.size() == 2) {
              found_straight = true;
            }
          }
        }
        require(found_straight,
                "Boost spine series wires must be 2-point straight lines");
      }
      const double spine_max_b = std::max(
          {rect_of(id_a).b, rect_of(id_l).b, rect_of(id_rs).b, rect_of(id_d).b});
      // Parallel shunts strictly below spine & ordered by topological slots
      for (localroute::Id sh :
           {id_cvs, id_vin, id_igbt, id_vout, id_c, id_rload}) {
        require(rect_of(sh).t > spine_max_b,
                "Boost shunt blocks must sit below series spine");
      }
      require(rcx(id_cvs) < rcx(id_vin) && rcx(id_vin) < rcx(id_a),
              "Boost input shunts (CVS, V_in) must sit left of Current Sensor");
      require(rcx(id_rs) < rcx(id_igbt) && rcx(id_igbt) < rcx(id_d),
              "Boost IGBT switch must sit between R_s and Diode slots");
      require(rcx(id_d) < rcx(id_vout) && rcx(id_vout) < rcx(id_c) &&
                  rcx(id_c) < rcx(id_rload),
              "Boost output shunts must order V_out < C < R_load right of Diode");
      // Open-loop excitations docked closely left of driven blocks
      require(rect_of(id_step).r < rect_of(id_cvs).l &&
                  rect_of(id_cvs).l - rect_of(id_step).r < 120.0 &&
                  std::abs(rcy(id_step) - rcy(id_cvs)) < 20.0,
              "Step must dock closely left of Controlled Voltage Source");
      require(rect_of(id_pulse).r < rect_of(id_igbt).l &&
                  rect_of(id_igbt).l - rect_of(id_pulse).r < 120.0 &&
                  std::abs(rcy(id_pulse) - rcy(id_igbt)) < 20.0,
              "Pulse must dock closely left of IGBT");
      // Return rail wires are flat horizontally below shunts and vertically symmetric
      const double shunt_min_t = std::min(
          {rect_of(id_cvs).t, rect_of(id_vin).t, rect_of(id_igbt).t,
           rect_of(id_vout).t, rect_of(id_c).t, rect_of(id_rload).t});
      const double shunt_max_b = std::max(
          {rect_of(id_cvs).b, rect_of(id_vin).b, rect_of(id_igbt).b,
           rect_of(id_vout).b, rect_of(id_c).b, rect_of(id_rload).b});
      bool saw_flat_return_seg = false;
      double return_bus_y = 0.0;
      for (const auto& kv : canvas->router_view().all_conns()) {
        if (kv.second.sp == 400 && kv.second.dp == 400) {
          const auto& pts = canvas->router_view().route(kv.first).points;
          for (std::size_t pi = 1; pi < pts.size(); ++pi) {
            if (std::abs(pts[pi - 1].y - pts[pi].y) <= 1e-6 &&
                std::abs(pts[pi - 1].x - pts[pi].x) > 10.0 &&
                pts[pi].y > shunt_max_b) {
              if (!saw_flat_return_seg) {
                return_bus_y = pts[pi].y;
                saw_flat_return_seg = true;
              } else {
                require(std::abs(pts[pi].y - return_bus_y) <= 1e-6,
                        "All Boost return bus segments must share identical Y");
              }
            }
          }
        }
      }
      require(saw_flat_return_seg,
              "Boost bottom return rail must form clean horizontal bus below shunts");
      {
        const double top_drop =
            shunt_min_t - PinWorldPos(*canvas, id_a, 200).y();
        const double bottom_drop = return_bus_y - shunt_max_b;
        require(std::abs(bottom_drop - top_drop) <= 5.0 + 1e-3,
                "Boost shunts must sit vertically symmetric between top spine and bottom bus");
      }
      // Equipotential physical T-junction solder dots must cover top & return rails.
      {
        std::vector<localroute::Id> all_cids;
        all_cids.reserve(canvas->router_view().all_conns().size());
        for (const auto& kv : canvas->router_view().all_conns()) {
          all_cids.push_back(kv.first);
        }
        const auto net_ids = canvas::core::BuildConnectionNetIds(
            canvas->router_view().all_conns(), &canvas->canvas_model());
        const auto joints =
            canvas->router_view().ComputeSolderJoints(all_cids, &net_ids);
        int bot_bus_dots = 0;
        for (const auto& j : joints) {
          if (std::abs(j.y - return_bus_y) <= 1e-2) {
            ++bot_bus_dots;
          }
        }
        require(joints.size() >= 8 && bot_bus_dots == 4,
                "Boost preset must emit >= 8 solder dots with 4 interior bottom-bus T-dots");
      }

      const localroute::Rect arr_a_rect = rect_of(id_a);
      require(canvas->Undo(), "Boost preset auto-arrange Undo must succeed");
      require(std::abs(rect_of(id_a).l - init_a_rect.l) < 1e-6 &&
                  std::abs(rect_of(id_cvs).l - init_cvs_rect.l) < 1e-6,
              "Boost preset Undo must restore initial scrambled positions");
      for (const auto& kv : canvas->router_view().all_conns()) {
        require(canvas->router_view().route(kv.first).status ==
                    localroute::Status::kValid,
                "Boost preset Undo must leave all wires kValid");
      }
      require(canvas->Redo(), "Boost preset auto-arrange Redo must succeed");
      require(std::abs(rect_of(id_a).l - arr_a_rect.l) < 1e-6,
              "Boost preset Redo must restore arranged positions");
      verify_all_routes_valid_and_clear(
          "Boost preset Redo must maintain valid clear routes");

      // Step -> V_in_src and Pulse -> IGBT control excitations must be 2-pt straight horizontal.
      {
        const localroute::Id id_step = find_id_by_name("Step");
        const localroute::Id id_pulse = find_id_by_name("Pulse");
        const localroute::Id id_igbt = find_id_by_name("IGBT");
        require(id_step && id_pulse && id_igbt,
                "Boost preset must contain Step, Pulse, and IGBT");
        bool checked_step = false;
        bool checked_pulse = false;
        for (const auto& kv : canvas->router_view().all_conns()) {
          const localroute::Conn& c = kv.second;
          if ((c.src == id_step && c.dst == id_cvs) ||
              (c.src == id_pulse && c.dst == id_igbt)) {
            const localroute::Route& rt = canvas->router_view().route(kv.first);
            require(rt.status == localroute::Status::kValid &&
                        rt.points.size() == 2 &&
                        std::abs(rt.points.front().y - rt.points.back().y) <= 1e-3,
                    "Boost excitation wire must be a 2-pt horizontal straight line");
            if (c.src == id_step) checked_step = true;
            if (c.src == id_pulse) checked_pulse = true;
          }
        }
        require(checked_step && checked_pulse,
                "Must verify both Step -> V_in_src and Pulse -> IGBT routes");

        // SelectAll multi-select bounding box must encompass bottom return rail.
        canvas->SelectAll();
        localroute::Rect sel_box{};
        require(CanvasTestPeer::StepSmokeSelectionWorldBounds(canvas, &sel_box),
                "StepSmokeSelectionWorldBounds must succeed when all Boost blocks selected");
        double max_wire_y = std::numeric_limits<double>::lowest();
        for (const auto& kv : canvas->router_view().all_conns()) {
          const localroute::Route& rt = canvas->router_view().route(kv.first);
          if (rt.status != localroute::Status::kValid) continue;
          for (const localroute::Point& pt : rt.points) {
            max_wire_y = std::max(max_wire_y, pt.y);
          }
        }
        require(sel_box.b >= max_wire_y,
                "Multi-select bounding box must include bottom Boost return bus");
        CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      }

      // 3) Preset -5: Boost Closed-Loop (upper electrical + lower RTL loop)
      canvas->LoadPresetBoostClosedLoop();
      require(canvas->block_count() == 15 && canvas->conn_count() == 20,
              "Boost closed-loop preset count mismatch");
      const localroute::Id cl_sum = find_id_by_name("Sum");
      const localroute::Id cl_pi = find_id_by_name("PI");
      const localroute::Id cl_pwm = find_id_by_name("PWM");
      const localroute::Id cl_step = find_id_by_name("Step");
      const localroute::Id cl_cvs = find_id_by_name("V_in_src");
      require(cl_sum && cl_pi && cl_pwm && cl_step && cl_cvs,
              "Missing Boost closed-loop preset blocks");
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      canvas->ArrangeSystemAutomatically();
      verify_all_routes_valid_and_clear(
          "Boost closed-loop preset must arrange cleanly with 100% kValid");
      {
        double max_return_bus_y = 0.0;
        for (const auto& kv : canvas->router_view().all_conns()) {
          if (kv.second.sp == 400 && kv.second.dp == 400) {
            for (const auto& pt : canvas->router_view().route(kv.first).points) {
              max_return_bus_y = std::max(max_return_bus_y, pt.y);
            }
          }
        }
        require(max_return_bus_y < rect_of(cl_sum).t,
                "Lower control loop must sit strictly below physical return bus");
      }
      require(rcx(cl_sum) > rcx(cl_pi) && rcx(cl_pi) > rcx(cl_pwm),
              "Boost closed-loop must flip lower Sum -> PI -> PWM RTL");
      require(canvas->canvas_model().FindBlock(cl_sum)->flipped &&
                  canvas->canvas_model().FindBlock(cl_pi)->flipped &&
                  canvas->canvas_model().FindBlock(cl_pwm)->flipped,
              "Boost closed-loop lower blocks must be marked flipped");
      require(!canvas->canvas_model().FindBlock(cl_cvs)->flipped,
              "Physical Boost blocks must remain unflipped");
      require(rect_of(cl_step).r < rect_of(cl_cvs).l &&
                  rect_of(cl_cvs).l - rect_of(cl_step).r < 120.0,
              "Open-loop Step must dock left of CVS even in closed-loop preset");
      {
        const localroute::Id cl_a = find_id_by_name("A");
        const localroute::Id cl_l = find_id_by_name("L");
        const localroute::Id cl_rs = find_id_by_name("R_s");
        const localroute::Id cl_d = find_id_by_name("D");
        const localroute::Id cl_vout = find_id_by_name("V_out");
        const localroute::Id cl_c = find_id_by_name("C");
        const localroute::Id cl_rload = find_id_by_name("R_load");
        require(rcx(cl_a) < rcx(cl_l) && rcx(cl_l) < rcx(cl_rs) &&
                    rcx(cl_rs) < rcx(cl_d) &&
                    rcx(cl_vout) < rcx(cl_c) && rcx(cl_c) < rcx(cl_rload),
                "Closed-loop Boost preset must preserve spine and output shunt order");
      }
      require(canvas->Undo() && canvas->Redo(),
              "Boost closed-loop Undo/Redo must succeed");
      verify_all_routes_valid_and_clear(
          "Boost closed-loop Redo must leave all wires kValid");

      // 4) Preset -6: Three-Phase Bundle + Transformer Isolation
      canvas->LoadPresetThreePhaseAndIsolation();
      require(canvas->block_count() == 10 && canvas->conn_count() == 13,
              "Three-phase & isolation preset count mismatch");
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      canvas->ArrangeSystemAutomatically();
      verify_all_routes_valid_and_clear(
          "Three-phase & isolation preset must arrange cleanly with 100% kValid");
      {
        auto find_sig_coord = [&](const std::string& sname) -> double {
          for (const auto& kv : canvas->router_view().all_conns()) {
            const auto* sv = canvas->canvas_model().FindSignal(kv.first);
            if (sv && sv->name == sname) {
              const auto& pts = canvas->router_view().route(kv.first).points;
              for (std::size_t si = 1; si < pts.size(); ++si) {
                if (std::abs(pts[si - 1].x - pts[si].x) <= 1e-6 &&
                    std::abs(pts[si - 1].y - pts[si].y) > 1.0) {
                  return pts[si].x;
                }
              }
              return pts.empty() ? 0.0 : pts.front().y;
            }
          }
          return 0.0;
        };
        const double xa = find_sig_coord("Phase A");
        const double xb = find_sig_coord("Phase B");
        const double xc = find_sig_coord("Phase C");
        const bool mono = (xa < xb && xb < xc) || (xa > xb && xb > xc);
        require(mono,
                "Preset -6 Phase A/B/C wires must remain monotonically ordered");
        const localroute::Id tp_src = find_id_by_name("Three-Phase Source");
        const localroute::Id tp_load = find_id_by_name("Three-Phase Load");
        const localroute::Id t1 = find_id_by_name("T1");
        require(tp_src && tp_load && t1,
                "Preset -6 Three-Phase Source/Load and T1 must exist");
        require(rect_of(tp_src).r < rect_of(tp_load).l,
                "Preset -6 Three-Phase Source must precede Three-Phase Load");
      }
      require(canvas->Undo() && canvas->Redo(),
              "Three-phase & isolation Undo/Redo must succeed");
      verify_all_routes_valid_and_clear(
          "Three-phase & isolation Redo must leave all wires kValid");
    }

    // Diagnostics HUD: open by default, modern light Slate/White UI styling, closeable.
    {
      MainWindow hud_win(0);
      hud_win.show();
      QApplication::processEvents();
      CanvasWidget* hc = hud_win.canvas_widget();
      require(hc && hc->hud_visible(),
              "Diagnostics HUD must be open by default on startup");
      const QImage img = hc->grab().toImage();
      const qreal dpr = img.devicePixelRatio();
      const QRectF hr = hc->hud_rect();
      const int bx =
          std::clamp(static_cast<int>(std::lround((hr.left() + 8.0) * dpr)), 0,
                     img.width() - 1);
      const int by =
          std::clamp(static_cast<int>(std::lround((hr.bottom() - 6.0) * dpr)), 0,
                     img.height() - 1);
      const QColor card_bg = img.pixelColor(bx, by);
      require(card_bg.red() > 220 && card_bg.green() > 220 &&
                  card_bg.blue() > 220,
              "Diagnostics HUD must render with light Slate/White card styling");
      const int hx =
          std::clamp(static_cast<int>(std::lround((hr.right() - 100.0) * dpr)),
                     0, img.width() - 1);
      const int hy =
          std::clamp(static_cast<int>(std::lround((hr.top() + 3.0) * dpr)), 0,
                     img.height() - 1);
      const QColor hdr_bg = img.pixelColor(hx, hy);
      require(hdr_bg.red() > 230 && hdr_bg.green() > 235 &&
                  hdr_bg.blue() > 240,
              "Diagnostics HUD header must render light Slate-50 background");
      const QPointF close_pt = hc->hud_close_rect().center();
      MouseClick(hc, CanvasTestPeer::StepSmokeScreenToWorld(hc, close_pt));
      QApplication::processEvents();
      require(!hc->hud_visible(),
              "Clicking HUD header close button must hide diagnostics HUD");
      hc->SetHudVisible(true);
      require(hc->hud_visible(),
              "SetHudVisible(true) must re-open diagnostics HUD");

      // Dragging HUD title bar moves HUD cleanly without leaking to canvas pan
      // or triggering top-edge auto-scroll.
      const QPointF pan_before = hc->pan_offset();
      const double zoom_before = hc->zoom();
      const QRectF hdr = hc->hud_header_rect();
      const QPointF drag_start(hdr.left() + 60.0, hdr.top() + 14.0);
      const QPointF drag_end = drag_start + QPointF(-80.0, 60.0);
      CanvasTestPeer::StepSmokeMousePress(hc, CanvasTestPeer::StepSmokeScreenToWorld(hc, drag_start),
                              Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(hc, CanvasTestPeer::StepSmokeScreenToWorld(hc, drag_end));
      CanvasTestPeer::StepSmokeEdgeScrollTick(hc);
      CanvasTestPeer::StepSmokeMouseRelease(hc, CanvasTestPeer::StepSmokeScreenToWorld(hc, drag_end),
                                Qt::LeftButton);
      QApplication::processEvents();
      const QRectF hr_after_drag = hc->hud_rect();
      require((hc->pan_offset() - pan_before).manhattanLength() < 1e-6,
              "Dragging HUD header must NOT pan canvas or trigger edge auto-scroll");
      require(hr_after_drag.left() < hr.left() - 50.0 &&
                  hr_after_drag.top() > hr.top() + 40.0,
              "Dragging HUD header must reposition HUD card");

      // Clicking & sliding inside HUD body and wheel scrolling over HUD must
      // also be completely shielded from canvas pan/zoom/edge auto-scroll.
      const QPointF body_start(hr_after_drag.left() + 40.0,
                               hr_after_drag.bottom() - 20.0);
      const QPointF body_end = body_start + QPointF(60.0, 50.0);
      CanvasTestPeer::StepSmokeMousePress(hc, CanvasTestPeer::StepSmokeScreenToWorld(hc, body_start),
                              Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(hc, CanvasTestPeer::StepSmokeScreenToWorld(hc, body_end));
      CanvasTestPeer::StepSmokeEdgeScrollTick(hc);
      CanvasTestPeer::StepSmokeMouseRelease(hc, CanvasTestPeer::StepSmokeScreenToWorld(hc, body_end),
                                Qt::LeftButton);
      CanvasTestPeer::StepSmokeWheel(hc, hr_after_drag.center(), 120);
      QApplication::processEvents();
      require((hc->pan_offset() - pan_before).manhattanLength() < 1e-6 &&
                  std::abs(hc->zoom() - zoom_before) < 1e-9,
              "Mouse/wheel events over HUD must NOT pan/zoom canvas");
      require((hc->hud_rect().topLeft() - hr_after_drag.topLeft())
                      .manhattanLength() < 1e-6,
              "Dragging HUD body must leave HUD position unchanged");
    }

    // Sum (Circle) square lock + arc-projected ports & Bus vs Mux width/WYSIWYG:
    {
      MainWindow wysiwyg_win(0);
      if (!capture_dir.isEmpty()) {
        wysiwyg_win.resize(1280, 780);
      }
      wysiwyg_win.show();
      QApplication::processEvents();
      CanvasWidget* wc = wysiwyg_win.canvas_widget();
      wc->LoadTopology(0);

      const auto& reg = canvas::core::BlockRegistry::Default();
      const auto* sum_desc = reg.FindByTypeId("builtin.math.sum_circle");
      const auto* mux_desc = reg.FindByTypeId("builtin.routing.mux");
      const auto* demux_desc = reg.FindByTypeId("builtin.routing.demux");
      const auto* bcre_desc = reg.FindByTypeId("builtin.routing.bus_creator");
      const auto* bsel_desc = reg.FindByTypeId("builtin.routing.bus_selector");
      require(sum_desc && mux_desc && demux_desc && bcre_desc && bsel_desc,
              "Missing Sum/Mux/Demux/Bus descriptors");

      const localroute::Id id_sum = wc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*sum_desc), QPointF(-160.0, 0.0));
      const localroute::Id id_mux = wc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*mux_desc), QPointF(-55.0, 0.0));
      const localroute::Id id_demux = wc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*demux_desc), QPointF(30.0, 0.0));
      const localroute::Id id_bcre = wc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*bcre_desc), QPointF(115.0, 0.0));
      const localroute::Id id_bsel = wc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*bsel_desc), QPointF(200.0, 0.0));

      const localroute::Rect r_sum = wc->router_view().block(id_sum).rect;
      const double sum_w = r_sum.r - r_sum.l;
      const double sum_h = r_sum.b - r_sum.t;
      require(std::abs(sum_w - sum_h) < 1e-6 && std::abs(sum_w - 56.0) < 1e-6,
              "Sum (Circle) dropped on canvas must preserve 56x56 square dimensions");

      const localroute::Rect r_mux = wc->router_view().block(id_mux).rect;
      const localroute::Rect r_demux = wc->router_view().block(id_demux).rect;
      const localroute::Rect r_bcre = wc->router_view().block(id_bcre).rect;
      const localroute::Rect r_bsel = wc->router_view().block(id_bsel).rect;
      require(std::abs((r_mux.r - r_mux.l) - 5.0) < 1e-6 &&
                  std::abs((r_demux.r - r_demux.l) - 5.0) < 1e-6,
              "Mux/Demux dropped on canvas must have 5px narrow bar width");
      require(std::abs((r_bcre.r - r_bcre.l) - 7.0) < 1e-6 &&
                  std::abs((r_bsel.r - r_bsel.l) - 7.0) < 1e-6,
              "Bus Creator/Selector dropped on canvas must have 7px bus bar width");

      if (!capture_dir.isEmpty()) {
        CanvasTestPeer::StepSmokeSelectBlocks(wc, {});
        wc->SetHudVisible(false);
        wc->FitAll();
        CanvasTestPeer::StepSmokeWheel(wc, QPointF(wc->width() * 0.5, wc->height() * 0.5),
                           -240);
        QApplication::processEvents();
        wc->grab().save(capture_dir + QStringLiteral("/sum_mux_bus_canvas.png"));

        if (QTreeWidget* lib_tree = wysiwyg_win.library_widget()->tree_widget()) {
          for (int i = 0; i < lib_tree->topLevelItemCount(); ++i) {
            QTreeWidgetItem* cat = lib_tree->topLevelItem(i);
            const QString title = cat->text(0);
            const bool keep = (title == QStringLiteral("Math") ||
                               title == QStringLiteral("Signal Routing"));
            cat->setExpanded(keep);
            cat->setHidden(!keep);
          }
          QApplication::processEvents();
          wysiwyg_win.library_widget()->grab().save(
              capture_dir + QStringLiteral("/sum_mux_bus_library.png"));
        }
      }
    }

    // Phase S0: Busbar single-axis resize, world-coord pin preservation,
    // Undo/Redo, dynamic sliding port wiring, and Electrical / Power Grid 2x library.
    {
      MainWindow pgrid_win(0);
      pgrid_win.resize(1280, 780);
      pgrid_win.show();
      QApplication::processEvents();
      CanvasWidget* pc = pgrid_win.canvas_widget();
      pc->LoadTopology(0);
      pc->SetHudVisible(false);

      const auto& reg = canvas::core::BlockRegistry::Default();
      constexpr const char* kPowerIds[7] = {
          "builtin.power.busbar",
          "builtin.power.sync_generator",
          "builtin.power.load",
          "builtin.power.transmission_line",
          "builtin.power.two_winding_xfmr",
          "builtin.power.circuit_breaker",
          "builtin.power.three_phase_fault",
      };
      for (const char* tid : kPowerIds) {
        const auto* desc = reg.FindByTypeId(tid);
        require(desc != nullptr, "Missing Power Grid descriptor");
        const BlockTemplate tmpl = MakeTemplateFromDescriptor(*desc);
        BlockTemplate decoded;
        require(DecodeBlockTemplate(EncodeBlockTemplate(tmpl), &decoded) &&
                    decoded.shape == tmpl.shape && decoded.kind == tmpl.kind &&
                    decoded.type_id == tmpl.type_id,
                "Power Grid template MIME encode/decode failed");
        const QImage icon =
            canvas::render::RenderBlockDescriptorIconImage(*desc, 56, 36, 2.0);
        int non_empty = 0;
        for (int y = 0; y < icon.height(); ++y) {
          for (int x = 0; x < icon.width(); ++x) {
            if (icon.pixelColor(x, y).alpha() > 20) ++non_empty;
          }
        }
        require(non_empty >= 25,
                "Power Grid 2x icon must have non-empty pixels");
      }

      if (QTreeWidget* lib_tree = pgrid_win.library_widget()->tree_widget()) {
        int power_grid_items = 0;
        for (int i = 0; i < lib_tree->topLevelItemCount(); ++i) {
          QTreeWidgetItem* cat = lib_tree->topLevelItem(i);
          if (cat->text(0) == QStringLiteral("Electrical / Power Grid")) {
            power_grid_items = cat->childCount();
            cat->setExpanded(true);
            cat->setHidden(false);
          } else {
            cat->setExpanded(false);
            cat->setHidden(true);
          }
        }
        require(power_grid_items == 7,
                "LibraryWidget must show 7 items in Electrical / Power Grid");
        QApplication::processEvents();
        if (!capture_dir.isEmpty()) {
          pgrid_win.library_widget()->grab().save(
              capture_dir + QStringLiteral("/power_grid_library.png"));
        }
        for (int i = 0; i < lib_tree->topLevelItemCount(); ++i) {
          lib_tree->topLevelItem(i)->setHidden(false);
        }
      }

      const auto* bus_desc = reg.FindByTypeId("builtin.power.busbar");
      const auto* sg_desc = reg.FindByTypeId("builtin.power.sync_generator");
      const auto* load_desc = reg.FindByTypeId("builtin.power.load");
      const auto* xfmr_desc = reg.FindByTypeId("builtin.power.two_winding_xfmr");
      const auto* line_desc = reg.FindByTypeId("builtin.power.transmission_line");
      const auto* cb_desc = reg.FindByTypeId("builtin.power.circuit_breaker");
      const auto* fault_desc = reg.FindByTypeId("builtin.power.three_phase_fault");

      const localroute::Id bus_id = pc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*bus_desc), QPointF(0.0, 0.0));
      const localroute::Rect bus_r0 = pc->router_view().block(bus_id).rect;
      require(std::abs((bus_r0.r - bus_r0.l) - 120.0) < 1e-6 &&
                  std::abs((bus_r0.b - bus_r0.t) - 6.0) < 1e-6,
              "Busbar dropped onto canvas must preserve 120x6 geometry");
      require(pc->router_view().block(bus_id).pins.empty(),
              "New busbar must start with 0 static placeholder pins");

      // Rotate Busbar 90 deg (quarter_turns 0 -> 1) and back cleanly.
      CanvasTestPeer::StepSmokeSelectBlocks(pc, {bus_id});
      QKeyEvent rot_ev(QEvent::KeyPress, Qt::Key_R, Qt::ControlModifier);
      QApplication::sendEvent(pc, &rot_ev);
      QApplication::processEvents();
      const localroute::Rect bus_rot = pc->router_view().block(bus_id).rect;
      require(std::abs((bus_rot.r - bus_rot.l) - 6.0) < 1e-6 &&
                  std::abs((bus_rot.b - bus_rot.t) - 120.0) < 1e-6 &&
                  pc->canvas_model().FindBlock(bus_id)->quarter_turns == 1,
              "Ctrl+R on Busbar must toggle to 6x120 vertical orientation");
      require(pc->Undo(), "Undo Busbar rotation must succeed");
      const localroute::Rect bus_back = pc->router_view().block(bus_id).rect;
      require(std::abs((bus_back.r - bus_back.l) - 120.0) < 1e-6 &&
                  std::abs((bus_back.b - bus_back.t) - 6.0) < 1e-6,
              "Undo must restore 120x6 horizontal busbar");

      // Place Sync Generator and Power Load and wire dynamically to Busbar blank spots.
      const localroute::Id sg_id = pc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*sg_desc), QPointF(-100.0, -70.0));
      const localroute::Id load_id = pc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*load_desc), QPointF(30.0, 70.0));

      const localroute::Block& sg_blk = pc->router_view().block(sg_id);
      const localroute::Point sg_pin =
          canvas_geometry::PinPos(sg_blk, sg_blk.pins.front().id);
      const QPointF bus_drop1(-35.0, 0.0);
      MouseDrag(pc, QPointF(sg_pin.x, sg_pin.y), bus_drop1);
      QApplication::processEvents();

      require(pc->router_view().block(bus_id).pins.size() == 1 &&
                  pc->conn_count() == 1,
              "Dragging wire from SG to Busbar blank spot must dynamically create 1 port & wire");
      const localroute::Id dyn_pin1 =
          pc->router_view().block(bus_id).pins[0].id;
      const localroute::Point p1_world_before =
          canvas_geometry::PinPos(pc->router_view().block(bus_id), dyn_pin1);
      require(std::abs(p1_world_before.x - (-35.0)) < 1e-6,
              "First dynamic busbar pin must snap to 5px grid at x=-35");

      const localroute::Block& load_blk = pc->router_view().block(load_id);
      const localroute::Point load_pin =
          canvas_geometry::PinPos(load_blk, load_blk.pins.front().id);
      const QPointF bus_drop2(30.0, 0.0);
      MouseDrag(pc, QPointF(load_pin.x, load_pin.y), bus_drop2);
      QApplication::processEvents();

      require(pc->router_view().block(bus_id).pins.size() == 2 &&
                  pc->conn_count() == 2,
              "Dragging wire from Load to Busbar blank spot must dynamically create 2nd port & wire");
      const localroute::Id dyn_pin2 =
          pc->router_view().block(bus_id).pins[1].id;
      const localroute::Point p2_world_before =
          canvas_geometry::PinPos(pc->router_view().block(bus_id), dyn_pin2);
      require(std::abs(p2_world_before.x - 30.0) < 1e-6,
              "Second dynamic busbar pin must snap to 5px grid at x=30");

      for (const auto& ckv : pc->router_view().all_conns()) {
        const auto* sv = pc->canvas_model().FindSignal(ckv.first);
        require(sv && sv->type == canvas::core::SignalType::kPhysical &&
                    sv->domain == canvas::core::PhysicalDomain::kElectrical,
                "Dynamic busbar connection must carry electrical physical signal");
        require(pc->router_view().route(ckv.first).status ==
                    localroute::Status::kValid,
                "Dynamic busbar connection route must be kValid");
      }

      // Undo/Redo of 2nd dynamic port + wire macro transaction.
      require(pc->Undo(), "Undo 2nd dynamic busbar wiring must succeed");
      require(pc->router_view().block(bus_id).pins.size() == 1 &&
                  pc->conn_count() == 1,
              "Undo must remove both 2nd wire and 2nd dynamic busbar pin");
      require(pc->Redo(), "Redo 2nd dynamic busbar wiring must succeed");
      require(pc->router_view().block(bus_id).pins.size() == 2 &&
                  pc->conn_count() == 2,
              "Redo must restore both 2nd dynamic busbar pin and 2nd wire");

      // Single-axis stretch on right endpoint handle: thickness stays 6.0,
      // pin world coordinates stay invariant, normalized pin.x updates & Undo/Redo works.
      CanvasTestPeer::StepSmokeSelectBlocks(pc, {bus_id});
      QApplication::processEvents();
      const localroute::Rect before_stretch = pc->router_view().block(bus_id).rect;
      const double norm1_before = pc->router_view().block(bus_id).pins[0].x;
      const double norm2_before = pc->router_view().block(bus_id).pins[1].x;
      const QPointF right_handle(before_stretch.r,
                                 (before_stretch.t + before_stretch.b) * 0.5);
      const QPointF stretch_target(before_stretch.r + 80.0,
                                   (before_stretch.t + before_stretch.b) * 0.5 +
                                       35.0);
      MouseDrag(pc, right_handle, stretch_target);
      QApplication::processEvents();

      const localroute::Block& bus_stretched = pc->router_view().block(bus_id);
      require(std::abs((bus_stretched.rect.r - bus_stretched.rect.l) - 200.0) <
                      1e-6 &&
                  std::abs((bus_stretched.rect.b - bus_stretched.rect.t) - 6.0) <
                      1e-6,
              "Busbar single-axis stretch must expand span to 200 and keep 6px thickness");
      const localroute::Point p1_world_after =
          canvas_geometry::PinPos(bus_stretched, dyn_pin1);
      const localroute::Point p2_world_after =
          canvas_geometry::PinPos(bus_stretched, dyn_pin2);
      require(std::abs(p1_world_after.x - p1_world_before.x) < 1e-4 &&
                  std::abs(p2_world_after.x - p2_world_before.x) < 1e-4,
              "Busbar stretch must keep existing pin world X coordinates invariant");
      require(std::abs(bus_stretched.pins[0].x - norm1_before) > 0.01 &&
                  std::abs(bus_stretched.pins[1].x - norm2_before) > 0.01,
              "Busbar stretch must re-normalize pin.x against new span");
      for (const auto& ckv : pc->router_view().all_conns()) {
        require(pc->router_view().route(ckv.first).status ==
                    localroute::Status::kValid,
                "All busbar wires must remain kValid after stretch");
      }

      require(pc->Undo(), "Undo Busbar stretch must succeed");
      const localroute::Block& bus_undone = pc->router_view().block(bus_id);
      require(std::abs((bus_undone.rect.r - bus_undone.rect.l) - 120.0) < 1e-6 &&
                  std::abs(bus_undone.pins[0].x - norm1_before) < 1e-6 &&
                  std::abs(bus_undone.pins[1].x - norm2_before) < 1e-6,
              "Undo Busbar stretch must atomically restore rect and normalized pin.x");
      require(pc->Redo(), "Redo Busbar stretch must succeed");
      const localroute::Block& bus_redone = pc->router_view().block(bus_id);
      require(std::abs((bus_redone.rect.r - bus_redone.rect.l) - 200.0) < 1e-6 &&
                  std::abs(canvas_geometry::PinPos(bus_redone, dyn_pin1).x -
                           p1_world_before.x) < 1e-4,
              "Redo Busbar stretch must restore stretched rect and world-pinned ports");

      // Add remaining SLD components + vertical busbar for visual showcase & screenshot.
      const localroute::Id xfmr_id = pc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*xfmr_desc), QPointF(195.0, 0.0));
      const localroute::Id line_id = pc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*line_desc), QPointF(275.0, 0.0));
      const localroute::Id cb_id = pc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*cb_desc), QPointF(345.0, 0.0));
      const localroute::Id vbus_id = pc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*bus_desc), QPointF(405.0, 0.0));
      CanvasTestPeer::StepSmokeSelectBlocks(pc, {vbus_id});
      QApplication::sendEvent(pc, &rot_ev);
      QApplication::processEvents();
      if (auto* vbus_vis = const_cast<CanvasBlockState*>(
              pc->canvas_model().FindBlock(vbus_id))) {
        vbus_vis->voltage_level_kv = 500.0;
      }
      const localroute::Id fault_id = pc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*fault_desc), QPointF(120.0, 85.0));
      require(xfmr_id && line_id && cb_id && vbus_id && fault_id,
              "Remaining Power Grid SLD blocks must instantiate");

      // Dynamically wire CB right pin onto vertical 500kV busbar.
      const localroute::Block& cb_blk = pc->router_view().block(cb_id);
      const localroute::Point cb_rpin =
          canvas_geometry::PinPos(cb_blk, cb_blk.pins[1].id);
      MouseDrag(pc, QPointF(cb_rpin.x, cb_rpin.y), QPointF(405.0, 0.0));
      QApplication::processEvents();
      require(pc->router_view().block(vbus_id).pins.size() == 1 &&
                  pc->conn_count() == 3,
              "Dynamic wiring onto vertical busbar must succeed");

      // P1 #4: Opposite-side same-coordinate busbar wiring (x=30.0 top vs bottom).
      const localroute::Id top_load_id = pc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*load_desc), QPointF(30.0, -70.0));
      CanvasTestPeer::StepSmokeSelectBlocks(pc, {top_load_id});
      QApplication::sendEvent(pc, &rot_ev);
      QApplication::sendEvent(pc, &rot_ev);
      QApplication::processEvents();
      const localroute::Block& top_load_blk = pc->router_view().block(top_load_id);
      const localroute::Point top_load_pin =
          canvas_geometry::PinPos(top_load_blk, top_load_blk.pins.front().id);
      const QPointF opp_bus_drop(30.0, 0.0);
      MouseDrag(pc, QPointF(top_load_pin.x, top_load_pin.y), opp_bus_drop);
      QApplication::processEvents();
      require(pc->router_view().block(bus_id).pins.size() == 3 &&
                  pc->conn_count() == 4,
              "Opposite-side same-X busbar wire must dynamically create a 3rd pin instead of hijacking bottom pin");
      const localroute::Pin& opp_pin = pc->router_view().block(bus_id).pins[2];
      require((opp_pin.dirs & localroute::kUp) != 0 &&
                  std::abs(opp_pin.y - 0.0) < 1e-6 &&
                  std::abs(canvas_geometry::PinPos(pc->router_view().block(bus_id),
                                                   opp_pin.id)
                               .x -
                           30.0) < 1e-6,
              "Opposite-side dynamic busbar pin must exit Up at x=30");

      // P1 #5: Delete wire attached to a far-right temporary busbar pin ->
      // orphaned pin must be atomically pruned, allowing shrink past its old X,
      // and Undo() must restore both wire & pin cleanly.
      const localroute::Id tmp_load = pc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*load_desc), QPointF(120.0, 70.0));
      const localroute::Point tmp_pin = canvas_geometry::PinPos(
          pc->router_view().block(tmp_load),
          pc->router_view().block(tmp_load).pins.front().id);
      MouseDrag(pc, QPointF(tmp_pin.x, tmp_pin.y), QPointF(120.0, 0.0));
      QApplication::processEvents();
      require(pc->router_view().block(bus_id).pins.size() == 4 &&
                  pc->conn_count() == 5,
              "Temporary busbar wire must create 4th pin at x=120");
      localroute::Id tmp_conn_id = 0;
      for (localroute::Id cid : pc->router_view().adjacent_conns(tmp_load)) {
        tmp_conn_id = cid;
      }
      require(tmp_conn_id != 0, "Missing temporary busbar conn id");

      // Also test kReattachEndpoint on this temporary wire: drag busbar end from x=120 to x=110.
      CanvasTestPeer::StepSmokeSelectConns(pc, {tmp_conn_id});
      const localroute::Route& tmp_route = pc->router_view().route(tmp_conn_id);
      const QPointF tmp_bus_end(tmp_route.points.back().x,
                                tmp_route.points.back().y);
      MouseDrag(pc, tmp_bus_end, QPointF(110.0, 0.0));
      QApplication::processEvents();
      require(pc->router_view().block(bus_id).pins.size() == 4,
              "Reattaching wire to another busbar spot must prune old pin & add new one");
      localroute::Id reattached_conn_id = 0;
      for (localroute::Id cid : pc->router_view().adjacent_conns(tmp_load)) {
        reattached_conn_id = cid;
      }
      require(reattached_conn_id != 0 &&
                  std::abs(canvas_geometry::PinPos(
                               pc->router_view().block(bus_id),
                               pc->router_view().block(bus_id).pins.back().id)
                               .x -
                           110.0) < 1e-6,
              "Reattached busbar pin must land at x=110");

      // Delete temporary wire -> pin at x=110 must be pruned immediately.
      CanvasTestPeer::StepSmokeSelectConns(pc, {reattached_conn_id});
      QKeyEvent del_ev(QEvent::KeyPress, Qt::Key_Delete, Qt::NoModifier);
      QApplication::sendEvent(pc, &del_ev);
      QApplication::processEvents();
      require(pc->router_view().block(bus_id).pins.size() == 3 &&
                  pc->conn_count() == 4,
              "Deleting busbar wire must atomically prune orphaned dynamic pin");

      // Verify single-end shrink now passes x=110 down to x=95 and leaves left edge invariant!
      CanvasTestPeer::StepSmokeSelectBlocks(pc, {bus_id});
      QApplication::processEvents();
      const localroute::Rect pre_shrink = pc->router_view().block(bus_id).rect;
      MouseDrag(pc, QPointF(pre_shrink.r, (pre_shrink.t + pre_shrink.b) * 0.5),
                QPointF(95.0, 0.0));
      QApplication::processEvents();
      const localroute::Rect shrunk = pc->router_view().block(bus_id).rect;
      require(std::abs(shrunk.r - 95.0) < 1e-6 &&
                  std::abs(shrunk.l - pre_shrink.l) < 1e-6,
              "After pruning x=110 pin, busbar must shrink to x=95 with anchored left end");
      // Shrink past existing x=30 pin down to x=10 -> must clamp at x=34 without moving left end!
      MouseDrag(pc, QPointF(shrunk.r, (shrunk.t + shrunk.b) * 0.5),
                QPointF(10.0, 0.0));
      QApplication::processEvents();
      const localroute::Rect clamped_shrink = pc->router_view().block(bus_id).rect;
      require(clamped_shrink.r >= 34.0 - 1e-6 &&
                  std::abs(clamped_shrink.l - shrunk.l) < 1e-6,
              "Pin-clamped shrink must not disturb anchored opposite end");
      require(pc->Undo(), "Undo clamped shrink must succeed");
      require(pc->Undo(), "Undo shrink past x=110 must succeed");
      require(pc->Undo(), "Undo delete wire must restore both wire & orphaned busbar pin");
      require(pc->router_view().block(bus_id).pins.size() == 4 &&
                  pc->conn_count() == 5,
              "Undo Delete wire must restore both connection and busbar pin");

      // Ctrl center resize on busbar must preserve midpoint symmetrically!
      CanvasTestPeer::StepSmokeSelectBlocks(pc, {bus_id});
      QApplication::processEvents();
      const localroute::Rect c_before = pc->router_view().block(bus_id).rect;
      const double mid_before = (c_before.l + c_before.r) * 0.5;
      MouseDrag(pc, QPointF(c_before.r, (c_before.t + c_before.b) * 0.5),
                QPointF(c_before.r + 25.0, 0.0), Qt::LeftButton,
                Qt::ControlModifier);
      QApplication::processEvents();
      const localroute::Rect c_after = pc->router_view().block(bus_id).rect;
      const double mid_after = (c_after.l + c_after.r) * 0.5;
      require(std::abs(mid_after - mid_before) < 1e-6 &&
                  (c_after.r - c_after.l) > (c_before.r - c_before.l) + 40.0,
              "Ctrl center busbar resize must preserve midpoint symmetrically");
      require(pc->Undo(), "Undo Ctrl center resize must succeed");

      // Remove temporary wire first, then temporary load block, so both orphan
      // port pruning and clean showcase scene are verified.
      CanvasTestPeer::StepSmokeSelectConns(pc, {reattached_conn_id});
      QApplication::sendEvent(pc, &del_ev);
      QApplication::processEvents();
      require(pc->router_view().block(bus_id).pins.size() == 3 &&
                  pc->conn_count() == 4,
              "Removing temporary wire must prune its orphaned busbar pin");
      CanvasTestPeer::StepSmokeSelectBlocks(pc, {tmp_load});
      QApplication::sendEvent(pc, &del_ev);
      QApplication::processEvents();
      require(pc->router_view().block(bus_id).pins.size() == 3 &&
                  pc->conn_count() == 4,
              "Removing temporary load block leaves clean 3-pin busbar");

      // Rotate & flip wired busbar (4 turns + flip + unflip) keeping pins & valid routes.
      CanvasTestPeer::StepSmokeSelectBlocks(pc, {bus_id});
      for (int turn = 0; turn < 4; ++turn) {
        QApplication::sendEvent(pc, &rot_ev);
        QApplication::processEvents();
        require(pc->router_view().block(bus_id).pins.size() == 3,
                "90-deg Busbar rotation must preserve attached pins");
      }
      QKeyEvent flip_ev(QEvent::KeyPress, Qt::Key_I, Qt::ControlModifier);
      QApplication::sendEvent(pc, &flip_ev);
      QApplication::processEvents();
      require(pc->router_view().block(bus_id).pins.size() == 3,
              "Horizontal flip on Busbar must preserve pins");
      QApplication::sendEvent(pc, &flip_ev);
      QApplication::processEvents();

      if (!capture_dir.isEmpty()) {
        CanvasTestPeer::StepSmokeSelectBlocks(pc, {bus_id});
        pc->FitAll();
        CanvasTestPeer::StepSmokeWheel(pc, QPointF(pc->width() * 0.5, pc->height() * 0.5),
                           -120);
        QApplication::processEvents();
        pc->grab().save(
            capture_dir + QStringLiteral("/busbar_dynamic_wiring_resize.png"));
      }
    }

    // Phase S1: Track C ring SLD auto-arrange on IEEE 9-Bus + 3-phase fault preset.
    {
      PresetTestWindow ieee_win(0);
      ieee_win.resize(1360, 840);
      ieee_win.show();
      CanvasWidget* ic = ieee_win.canvas_widget();
      ic->SetHudVisible(false);
      if (ic->hints_panel()) {
        ic->hints_panel()->hide();
      }
      ic->LoadPresetIeee9BusWithFault();
      if (ic->hints_panel()) {
        ic->hints_panel()->hide();
      }
      QApplication::processEvents();

      require(ic->block_count() == 29 && ic->conn_count() == 31,
              "IEEE 9-Bus + Fault preset must instantiate 29 blocks and 31 wires");
      for (localroute::Id bid = 1; bid <= 9; ++bid) {
        const localroute::Rect r = ic->router_view().block(bid).rect;
        require(std::abs((r.b - r.t) - 6.0) < 1e-6,
                "Initial IEEE 9-Bus busbar must keep 6px thickness");
      }

      if (!capture_dir.isEmpty()) {
        ic->FitAll();
        QApplication::processEvents();
        require(ic->grab().save(
                    capture_dir +
                    QStringLiteral("/ieee9bus_before_arrange.png")),
                "Failed to save ieee9bus_before_arrange.png");
      }

      const localroute::Rect bus4_before = ic->router_view().block(4).rect;
      QElapsedTimer arrange_timer;
      arrange_timer.start();
      ic->ArrangeSystemAutomatically();
      const qint64 arrange_ms = arrange_timer.elapsed();
      QApplication::processEvents();
      require(arrange_ms < 500,
              "IEEE 9-Bus Auto Arrange must finish within 500 ms");

      // 0 overlaps across all 29 blocks.
      const auto& blocks_after = ic->router_view().all_blocks();
      std::vector<localroute::Id> ids_after;
      ids_after.reserve(blocks_after.size());
      for (const auto& kv : blocks_after) ids_after.push_back(kv.first);
      std::sort(ids_after.begin(), ids_after.end());
      for (std::size_t i = 0; i < ids_after.size(); ++i) {
        const localroute::Rect& a = blocks_after.at(ids_after[i]).rect;
        for (std::size_t j = i + 1; j < ids_after.size(); ++j) {
          const localroute::Rect& b = blocks_after.at(ids_after[j]).rect;
          const bool sep = (a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
                           (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0);
          require(sep, "IEEE 9-Bus Auto Arrange must have zero block overlaps");
        }
      }

      // Top trunk busbars (7, 8, 9) vertical; lower ring busbars (4, 5, 6) horizontal.
      for (localroute::Id bid : {2, 3, 7, 8, 9}) {
        const localroute::Rect& r = blocks_after.at(bid).rect;
        require((r.b - r.t) > (r.r - r.l) + 10.0 &&
                    std::abs((r.r - r.l) - 6.0) < 1e-6,
                "IEEE 9-Bus top trunk busbars must orient vertically with 6px thickness");
      }
      for (localroute::Id bid : {1, 4, 5, 6}) {
        const localroute::Rect& r = blocks_after.at(bid).rect;
        require((r.r - r.l) > (r.b - r.t) + 10.0 &&
                    std::abs((r.b - r.t) - 6.0) < 1e-6,
                "IEEE 9-Bus lower ring busbars must orient horizontally with 6px thickness");
      }
      const localroute::Rect& bus4_after = blocks_after.at(4).rect;
      require((bus4_after.r - bus4_after.l) > 150.0,
              "Bus4 must dynamically expand to carry 6 feeders cleanly");

      const auto& routes_after = ic->router_view().all_routes();
      require(routes_after.size() == 31,
              "IEEE 9-Bus Auto Arrange must produce all 31 routes");
      for (const auto& rkv : routes_after) {
        require(rkv.second.status == localroute::Status::kValid,
                "All IEEE 9-Bus connections must route as kValid");
      }
      require(routes_after.at(17).points.size() <= 3,
              "Line5_7->Bus7 must avoid extra Z bends (<= 1 bend)");
      require(routes_after.at(19).points.size() <= 3,
              "Line6_9->Bus9 must avoid extra Z bends (<= 1 bend)");
      require(routes_after.at(22).points.size() <= 5,
              "Bus8->Load_3 must exit Bus8 long edge cleanly (<= 3 bends)");

      if (!capture_dir.isEmpty()) {
        ic->FitAll();
        QApplication::processEvents();
        require(ic->grab().save(
                    capture_dir +
                    QStringLiteral("/ieee9bus_after_arrange.png")),
                "Failed to save ieee9bus_after_arrange.png");
      }

      // Selecting a single physical wire must highlight only the wire, not
      // unrelated connected physical block ports across the canvas.
      {
        ic->FitAll();
        QApplication::processEvents();
        require(ic->zoom() >= 0.35,
                "IEEE 9-Bus FitAll zoom must be >= 0.35 for port overlay check");
        const QImage base_img = ic->grab().toImage();
        CanvasTestPeer::StepSmokeSelectBlocks(ic, {});
        CanvasTestPeer::StepSmokeSelectConns(ic, {1});
        QApplication::processEvents();
        const QImage sel_img = ic->grab().toImage();
        const auto& br_line45 = blocks_after.at(19).rect;  // Line4_5 far from Bus1
        const double dpr = base_img.devicePixelRatio();
        const int x0 = std::max(
            0, static_cast<int>(std::floor(
                   (br_line45.l * ic->zoom() + ic->pan_offset().x()) * dpr)) -
                   6);
        const int x1 = std::min(
            base_img.width() - 1,
            static_cast<int>(std::ceil(
                (br_line45.r * ic->zoom() + ic->pan_offset().x()) * dpr)) +
                6);
        const int y0 = std::max(
            0, static_cast<int>(std::floor(
                   (br_line45.t * ic->zoom() + ic->pan_offset().y()) * dpr)) -
                   6);
        const int y1 = std::min(
            base_img.height() - 1,
            static_cast<int>(std::ceil(
                (br_line45.b * ic->zoom() + ic->pan_offset().y()) * dpr)) +
                6);
        int changed_px = 0;
        for (int py = y0; py <= y1; ++py) {
          for (int px = x0; px <= x1; ++px) {
            if (base_img.pixel(px, py) != sel_img.pixel(px, py)) {
              ++changed_px;
            }
          }
        }
        require(changed_px == 0,
                "Selecting physical wire must not draw blue port chevrons on unrelated physical blocks");
        CanvasTestPeer::StepSmokeSelectConns(ic, {});
        QApplication::processEvents();
      }

      // Undo/Redo atomicity across Auto Arrange of busbar orientations + resized rects.
      require(ic->Undo(), "Undo IEEE 9-Bus Auto Arrange must succeed");
      const localroute::Rect bus4_undone = ic->router_view().block(4).rect;
      require(std::abs(bus4_undone.l - bus4_before.l) < 1e-6 &&
                  std::abs(bus4_undone.r - bus4_before.r) < 1e-6,
              "Undo must restore initial scrambled Bus4 geometry");
      for (localroute::Id bid : {7, 8, 9}) {
        const localroute::Rect r = ic->router_view().block(bid).rect;
        require((r.r - r.l) > (r.b - r.t) + 10.0,
                "Undo must restore Bus7/8/9 to initial horizontal orientation");
      }
      require(ic->Redo(), "Redo IEEE 9-Bus Auto Arrange must succeed");
      const localroute::Rect bus4_redone = ic->router_view().block(4).rect;
      require(std::abs((bus4_redone.r - bus4_redone.l) -
                       (bus4_after.r - bus4_after.l)) < 1e-6,
              "Redo must restore expanded Bus4 width");
      for (localroute::Id bid : {7, 8, 9}) {
        const localroute::Rect r = ic->router_view().block(bid).rect;
        require((r.b - r.t) > (r.r - r.l) + 10.0,
                "Redo must restore Bus7/8/9 vertical orientation");
      }

      // MainWindow combo dropdown (-7) integration check.
      QComboBox* preset_combo = nullptr;
      for (QComboBox* cb : ieee_win.findChildren<QComboBox*>()) {
        if (cb->findData(-7) >= 0) {
          preset_combo = cb;
          break;
        }
      }
      require(preset_combo != nullptr,
              "MainWindow must expose IEEE 9-Bus preset (-7) in scale combo");
      const int blank_idx = preset_combo->findData(0);
      const int boost_idx = preset_combo->findData(-4);
      const int ieee_idx = preset_combo->findData(-7);
      require(blank_idx >= 0 && boost_idx >= 0 && ieee_idx >= 0,
              "Scale combo must include blank (0), Boost (-4), and IEEE 9-Bus (-7)");
      preset_combo->setCurrentIndex(boost_idx);
      QApplication::processEvents();
      require(ic->block_count() > 0 && ic->block_count() != 29,
              "Switching away from initial index must load Boost preset");
      preset_combo->setCurrentIndex(blank_idx);
      QApplication::processEvents();
      require(ic->block_count() == 0,
              "Switching to blank entry (0) must clear canvas");
      preset_combo->setCurrentIndex(ieee_idx);
      QApplication::processEvents();
      require(ic->block_count() == 29 && ic->conn_count() == 31,
              "Selecting IEEE 9-Bus (-7) from MainWindow combo must load 29 blocks and 31 wires");
    }

    // Phase S2: Substation 3/2 breaker-and-a-half dual-rail alignment preset (-8).
    {
      MainWindow sub_win(0);
      sub_win.resize(1360, 840);
      sub_win.show();
      CanvasWidget* sc = sub_win.canvas_widget();
      sc->SetHudVisible(false);
      if (sc->hints_panel()) {
        sc->hints_panel()->hide();
      }
      QComboBox* sub_combo = nullptr;
      for (QComboBox* cb : sub_win.findChildren<QComboBox*>()) {
        if (cb->findData(-8) >= 0) {
          sub_combo = cb;
          break;
        }
      }
      require(sub_combo != nullptr,
              "MainWindow must expose 500kV 3/2 substation preset (-8)");
      const int sub_idx = sub_combo->findData(-8);
      require(sub_idx >= 0,
              "Scale combo must include 3/2 substation (-8)");
      sub_combo->setCurrentIndex(sub_idx);
      if (sc->hints_panel()) {
        sc->hints_panel()->hide();
      }
      QApplication::processEvents();

      require(sc->block_count() == 23 && sc->conn_count() == 24,
              "500kV 3/2 substation preset must instantiate 23 blocks and 24 wires");

      if (!capture_dir.isEmpty()) {
        sc->FitAll();
        QApplication::processEvents();
        require(sc->grab().save(
                    capture_dir +
                    QStringLiteral("/substation32_before_arrange.png")),
                "Failed to save substation32_before_arrange.png");
      }

      const localroute::Rect bus1_before = sc->router_view().block(1).rect;
      const localroute::Rect bus2_before = sc->router_view().block(2).rect;
      const unsigned cb11_dir_before =
          sc->router_view().block(11).pins.front().dirs;
      const unsigned load1_dir_before =
          sc->router_view().block(41).pins.front().dirs;
      QElapsedTimer arrange_timer;
      arrange_timer.start();
      sc->ArrangeSystemAutomatically();
      const qint64 arrange_ms = arrange_timer.elapsed();
      QApplication::processEvents();
      require(arrange_ms < 500,
              "Substation 3/2 Bay Auto Arrange must finish within 500 ms");

      const auto& sblocks = sc->router_view().all_blocks();
      std::vector<localroute::Id> sids;
      sids.reserve(sblocks.size());
      for (const auto& kv : sblocks) sids.push_back(kv.first);
      std::sort(sids.begin(), sids.end());
      for (std::size_t i = 0; i < sids.size(); ++i) {
        const localroute::Rect& a = sblocks.at(sids[i]).rect;
        for (std::size_t j = i + 1; j < sids.size(); ++j) {
          const localroute::Rect& b = sblocks.at(sids[j]).rect;
          const bool sep = (a.r <= b.l - 1.0) || (b.r <= a.l - 1.0) ||
                           (a.b <= b.t - 1.0) || (b.b <= a.t - 1.0);
          require(sep, "Substation 3/2 Auto Arrange must have zero block overlaps");
        }
      }

      const localroute::Rect& rt = sblocks.at(1).rect;
      const localroute::Rect& rb = sblocks.at(2).rect;
      require(std::abs((rt.b - rt.t) - 6.0) < 1e-6 &&
                  std::abs((rb.b - rb.t) - 6.0) < 1e-6 &&
                  std::abs(rt.l - rb.l) < 1e-6 &&
                  std::abs(rt.r - rb.r) < 1e-6 && rt.b < rb.t,
              "Bus_I and Bus_II must align horizontally, parallel, and equal-length");

      auto cx_rect = [](const localroute::Rect& r) { return 0.5 * (r.l + r.r); };
      for (int b = 0; b < 3; ++b) {
        const double x1 = cx_rect(sblocks.at(static_cast<localroute::Id>(11 + 3 * b)).rect);
        const double x2 = cx_rect(sblocks.at(static_cast<localroute::Id>(12 + 3 * b)).rect);
        const double x3 = cx_rect(sblocks.at(static_cast<localroute::Id>(13 + 3 * b)).rect);
        require(std::abs(x1 - x2) < 1e-6 && std::abs(x2 - x3) < 1e-6,
                "3/2 bay breakers must be strictly collinear along X (< 1e-6)");
      }

      const auto& sroutes = sc->router_view().all_routes();
      require(sroutes.size() == 24,
              "Substation 3/2 Auto Arrange must produce all 24 routes");
      for (const auto& rkv : sroutes) {
        require(rkv.second.status == localroute::Status::kValid,
                "All Substation 3/2 wires must route as kValid");
      }
      for (int b = 0; b < 3; ++b) {
        const localroute::Id base = static_cast<localroute::Id>(1 + 8 * b);
        require(sroutes.at(base + 0).points.size() == 2 &&
                    sroutes.at(base + 1).points.size() == 2 &&
                    sroutes.at(base + 2).points.size() == 2 &&
                    sroutes.at(base + 3).points.size() == 2,
                "Substation 3/2 vertical bay spine segments must have 0 bends");
        require(sroutes.at(base + 4).points.size() <= 3 &&
                    sroutes.at(base + 5).points.size() <= 3 &&
                    sroutes.at(base + 6).points.size() <= 3 &&
                    sroutes.at(base + 7).points.size() <= 3,
                "Substation 3/2 T-tap and end feeder routes must have <= 1 bend");
      }

      // Full-diagram zero proper crossings across all 24 routes.
      std::vector<localroute::Id> rids;
      rids.reserve(sroutes.size());
      for (const auto& rkv : sroutes) rids.push_back(rkv.first);
      std::sort(rids.begin(), rids.end());
      for (std::size_t i = 0; i < rids.size(); ++i) {
        const auto& p1 = sroutes.at(rids[i]).points;
        for (std::size_t j = i + 1; j < rids.size(); ++j) {
          const auto& p2 = sroutes.at(rids[j]).points;
          for (std::size_t a = 0; a + 1 < p1.size(); ++a) {
            for (std::size_t b = 0; b + 1 < p2.size(); ++b) {
              const auto& a0 = p1[a];
              const auto& a1 = p1[a + 1];
              const auto& b0 = p2[b];
              const auto& b1 = p2[b + 1];
              const bool a_h = std::abs(a0.y - a1.y) < 1e-6;
              const bool b_h = std::abs(b0.y - b1.y) < 1e-6;
              if (a_h == b_h) continue;
              const auto& h0 = a_h ? a0 : b0;
              const auto& h1 = a_h ? a1 : b1;
              const auto& v0 = a_h ? b0 : a0;
              const auto& v1 = a_h ? b1 : a1;
              const double hx_min = std::min(h0.x, h1.x);
              const double hx_max = std::max(h0.x, h1.x);
              const double vy_min = std::min(v0.y, v1.y);
              const double vy_max = std::max(v0.y, v1.y);
              const bool proper_cross =
                  (v0.x > hx_min + 1e-3 && v0.x < hx_max - 1e-3) &&
                  (h0.y > vy_min + 1e-3 && h0.y < vy_max - 1e-3);
              require(!proper_cross,
                      "Substation 3/2 routes must have zero wire crossings");
            }
          }
        }
      }

      // Unconditional FitAll + left palette clearance verification for CB11..CB13.
      sc->FitAll();
      QApplication::processEvents();
      if (sc->editor_palette() && sc->editor_palette()->isVisible()) {
        const double pal_right =
            static_cast<double>(sc->editor_palette_geometry().right() + 1);
        const double z = sc->zoom();
        const double px = sc->pan_offset().x();
        for (localroute::Id cb_id :
             {localroute::Id{11}, localroute::Id{12}, localroute::Id{13}}) {
          const double screen_left = sblocks.at(cb_id).rect.l * z + px;
          require(screen_left >= pal_right + 4.0,
                  "FitAll must keep CB11..CB13 clear of left editor_palette_");
        }
      }

      if (!capture_dir.isEmpty()) {
        require(sc->grab().save(
                    capture_dir +
                    QStringLiteral("/substation32_after_arrange.png")),
                "Failed to save substation32_after_arrange.png");
      }

      const unsigned cb11_dir_after =
          sc->router_view().block(11).pins.front().dirs;
      const unsigned load1_dir_after =
          sc->router_view().block(41).pins.front().dirs;
      require(sc->Undo(), "Undo Substation 3/2 Auto Arrange must succeed");
      const localroute::Rect bus1_undone = sc->router_view().block(1).rect;
      const localroute::Rect bus2_undone = sc->router_view().block(2).rect;
      require(std::abs(bus1_undone.l - bus1_before.l) < 1e-6 &&
                  std::abs(bus1_undone.r - bus1_before.r) < 1e-6 &&
                  std::abs(bus2_undone.l - bus2_before.l) < 1e-6 &&
                  std::abs(bus2_undone.r - bus2_before.r) < 1e-6,
              "Undo must restore initial scrambled Bus_I and Bus_II geometry");
      require(sc->router_view().block(11).pins.front().dirs == cb11_dir_before &&
                  sc->router_view().block(41).pins.front().dirs == load1_dir_before,
              "Undo must restore initial CB11 and Load_1 port orientations");
      require(sc->Redo(), "Redo Substation 3/2 Auto Arrange must succeed");
      const localroute::Rect bus1_redone = sc->router_view().block(1).rect;
      const localroute::Rect bus2_redone = sc->router_view().block(2).rect;
      require(std::abs((bus1_redone.r - bus1_redone.l) - (rt.r - rt.l)) < 1e-6 &&
                  std::abs((bus2_redone.r - bus2_redone.l) - (rb.r - rb.l)) < 1e-6 &&
                  sc->router_view().block(11).pins.front().dirs == cb11_dir_after &&
                  sc->router_view().block(41).pins.front().dirs == load1_dir_after,
              "Redo must restore Bus_I/Bus_II spans and rotated port orientations");
    }

    // Showcase FitAll centering, AutoArrange camera preservation + hybrid
    // centroid anchoring, and partial-subgraph camera preservation.
    {
      CanvasWidget showcase;
      showcase.resize(1280, 800);
      showcase.SetFitAnimationMs(0);
      showcase.LoadPresetModelingShowcase();
      showcase.show();
      QApplication::processEvents();

      auto usable_center_x = [&]() -> double {
        double lp =
            std::max(showcase.interaction_config().fit_padding_min_px,
                     std::min(showcase.width(), showcase.height()) *
                         showcase.interaction_config().fit_padding_fraction);
        if (showcase.editor_palette() &&
            showcase.editor_palette()->isVisible()) {
          const double pal_r = static_cast<double>(
              showcase.editor_palette_geometry().right() + 1);
          if (pal_r > 0.0 && pal_r < showcase.width() * 0.5) {
            lp = std::max(lp, pal_r + 12.0);
          }
        }
        const double rp =
            std::max(showcase.interaction_config().fit_padding_min_px,
                     std::min(showcase.width(), showcase.height()) *
                         showcase.interaction_config().fit_padding_fraction);
        const double vw =
            std::max(1.0, static_cast<double>(showcase.width()) - lp - rp);
        return lp + vw * 0.5;
      };

      auto assert_world_centered = [&](const char* ctx_label) {
        const localroute::Rect wb =
            CanvasTestPeer::StepSmokeWorldBounds(&showcase);
        const QPointF sc_center = CanvasTestPeer::StepSmokeWorldToScreen(
            &showcase, QPointF(0.5 * (wb.l + wb.r), 0.5 * (wb.t + wb.b)));
        require(std::abs(sc_center.x() - usable_center_x()) <= 2.5 &&
                    std::abs(sc_center.y() - showcase.height() * 0.5) <= 2.5,
                "world_bounds must center in usable viewport");
        require(!CanvasTestPeer::StepSmokeContentsExceedViewport(&showcase),
                ctx_label);
      };

      showcase.FitAll();
      QApplication::processEvents();
      const localroute::Rect wb_before =
          CanvasTestPeer::StepSmokeWorldBounds(&showcase);
      for (const CanvasAnnotation& ann :
           showcase.canvas_model().annotations()) {
        require(wb_before.l <= ann.rect.l + 1e-6 &&
                    wb_before.r >= ann.rect.r - 1e-6 &&
                    wb_before.t <= ann.rect.t + 1e-6 &&
                    wb_before.b >= ann.rect.b - 1e-6,
                "Showcase world_bounds must include all Area and Note boxes");
      }
      assert_world_centered(
          "Showcase FitAll must keep world_bounds inside view");

      const QPointF center_before(0.5 * (wb_before.l + wb_before.r),
                                  0.5 * (wb_before.t + wb_before.b));
      const double zoom_before_arrange = showcase.zoom();
      const QPointF pan_before_arrange = showcase.pan_offset();
      CanvasTestPeer::StepSmokeSelectBlocks(&showcase, {});
      showcase.ArrangeSystemAutomatically();
      SettleLayout(showcase);
      QApplication::processEvents();

      require(
          std::abs(showcase.zoom() - zoom_before_arrange) < 1e-9 &&
              (showcase.pan_offset() - pan_before_arrange).manhattanLength() <
                  1e-6,
          "Full-graph AutoArrange must keep viewport zoom and pan "
          "unchanged");
      const localroute::Rect wb_after =
          CanvasTestPeer::StepSmokeWorldBounds(&showcase);
      const QPointF center_after(0.5 * (wb_after.l + wb_after.r),
                                 0.5 * (wb_after.t + wb_after.b));
      require(std::abs(center_after.x() - center_before.x()) <= 60.0 &&
                  std::abs(center_after.y() - center_before.y()) <= 60.0,
              "Hybrid AutoArrange must anchor world centroid near pre-arrange "
              "center");

      // Both Area boxes ("Control Loop" and "Electro-Mechanical Plant") must
      // enclose their blocks without intersecting each other.
      const auto& anns = showcase.canvas_model().annotations();
      require(anns.size() >= 2 && anns[0].kind == CanvasAnnotationKind::kArea &&
                  anns[1].kind == CanvasAnnotationKind::kArea,
              "Showcase must retain both Area annotations");
      require(
          !anns[0].rect.Intersects(anns[1].rect),
          "Showcase Area annotations must remain disjoint after AutoArrange");
      for (localroute::Id pid : {localroute::Id{12}, localroute::Id{13}}) {
        const localroute::Rect& pr = showcase.router_view().block(pid).rect;
        require(anns[1].rect.l <= pr.l && anns[1].rect.r >= pr.r &&
                    anns[1].rect.t <= pr.t && anns[1].rect.b >= pr.b,
                "Electro-Mechanical Plant Area must enclose physical blocks");
      }

      // Calling FitAll after AutoArrange must center the rearranged diagram.
      showcase.FitAll();
      QApplication::processEvents();
      assert_world_centered(
          "Showcase FitAll after AutoArrange must keep world_bounds inside "
          "view");

      // Undo restores original showcase geometry cleanly.
      require(showcase.Undo(), "Showcase AutoArrange Undo must succeed");
      SettleLayout(showcase);
      QApplication::processEvents();

      // Re-arrange once to settle (matching TestNoOpAutoArrange), then verify
      // a subsequent no-op call leaves camera untouched when panned/zoomed.
      require(showcase.Redo(), "Showcase AutoArrange Redo must succeed");
      SettleLayout(showcase);
      showcase.ArrangeSystemAutomatically();
      SettleLayout(showcase);
      const std::size_t undo_before_noop = showcase.undo_count();
      CanvasTestPeer::StepSmokeZoomAt(
          &showcase, QPointF(showcase.width() * 0.5, showcase.height() * 0.5),
          1.25);
      CanvasTestPeer::StepSmokeScrollBy(&showcase, QPointF(140.0, 80.0));
      const double noop_zoom = showcase.zoom();
      const QPointF noop_pan = showcase.pan_offset();
      showcase.ArrangeSystemAutomatically();
      SettleLayout(showcase);
      require(showcase.undo_count() == undo_before_noop,
              "Settled Showcase AutoArrange must be a no-op");
      require(std::abs(showcase.zoom() - noop_zoom) < 1e-9 &&
                  (showcase.pan_offset() - noop_pan).manhattanLength() < 1e-6,
              "No-op AutoArrange must leave camera untouched");

      // Partial subgraph AutoArrange: keep both zoom and pan fixed regardless
      // of whether selection sits inside or outside the viewport.
      CanvasWidget partial;
      partial.resize(1280, 800);
      partial.SetFitAnimationMs(0);
      partial.LoadTopology(0);
      partial.show();
      const localroute::Id b1 =
          partial.AddBlockFromTemplate(ctx.basic, {440, 325});
      const localroute::Id b2 =
          partial.AddBlockFromTemplate(ctx.basic, {500, 445});
      const localroute::Id b3 =
          partial.AddBlockFromTemplate(ctx.basic, {560, 545});
      partial.AddWire(b1, 200, b2, 100);
      partial.AddWire(b2, 200, b3, 100);
      SettleLayout(partial);
      partial.FitAll();
      CanvasTestPeer::StepSmokeSetZoomKeepingCenter(&partial, 1.5);
      QApplication::processEvents();

      // Subcase A: selection visible -> zoom and pan unchanged.
      CanvasTestPeer::StepSmokeSelectBlocks(&partial, {b1, b2, b3});
      const double p_zoom_a = partial.zoom();
      const QPointF p_pan_a = partial.pan_offset();
      partial.ArrangeSystemAutomatically();
      SettleLayout(partial);
      require(std::abs(partial.zoom() - p_zoom_a) < 1e-9 &&
                  (partial.pan_offset() - p_pan_a).manhattanLength() < 1e-6,
              "Partial AutoArrange inside viewport must preserve zoom and pan");

      // Subcase B: pan selection far off-screen -> both zoom and pan stay
      // unchanged.
      require(partial.Undo(), "Partial Undo before offscreen subcase");
      SettleLayout(partial);
      CanvasTestPeer::StepSmokeScrollBy(&partial, QPointF(2500.0, 2500.0));
      const double p_zoom_b = partial.zoom();
      const QPointF p_pan_b = partial.pan_offset();
      CanvasTestPeer::StepSmokeSelectBlocks(&partial, {b1, b2, b3});
      partial.ArrangeSystemAutomatically();
      SettleLayout(partial);
      QApplication::processEvents();
      require(std::abs(partial.zoom() - p_zoom_b) < 1e-9 &&
                  (partial.pan_offset() - p_pan_b).manhattanLength() < 1e-6,
              "Partial AutoArrange off-screen must also preserve zoom and pan");

      // Pushing an annotation edit must immediately refresh world_bounds
      // without waiting for FitAll().
      const localroute::Rect wb_pre_ann =
          CanvasTestPeer::StepSmokeWorldBounds(&partial);
      CanvasAnnotation far_note;
      far_note.id = 9999;
      far_note.kind = CanvasAnnotationKind::kNote;
      far_note.rect = {wb_pre_ann.r + 300.0, wb_pre_ann.b + 200.0,
                       wb_pre_ann.r + 480.0, wb_pre_ann.b + 280.0};
      far_note.text = "Far Note";
      CanvasTestPeer::StepSmokeAddAnnotation(&partial, far_note);
      const localroute::Rect wb_post_ann =
          CanvasTestPeer::StepSmokeWorldBounds(&partial);
      require(wb_post_ann.r >= far_note.rect.r - 1e-6 &&
                  wb_post_ann.b >= far_note.rect.b - 1e-6,
              "PushEditPayload for annotations must refresh world_bounds "
              "immediately");
    }
}

}  // namespace ui_tests
