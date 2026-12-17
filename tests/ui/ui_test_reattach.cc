// Endpoint reconnection through the real CanvasWidget event handlers.
// See docs/guide/15_testing_and_benchmarks.md

#include <QFocusEvent>

#include "ui_test_common.h"

using namespace canvas::core;

namespace ui_tests {

void RunReattachEndpointTests(const BlockTemplate& basic) {
  QTemporaryDir dir;
  require(dir.isValid(), "reattach project scratch directory");
  const auto path = dir.filePath("reattach.json");
  for (const auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    CanvasWidget canvas;
    canvas.resize(1024, 768);
    canvas.LoadTopology(0);
    canvas.SetHudVisible(false);
    canvas.SetRouteMode(mode);
    const auto a = canvas.AddBlockFromTemplate(basic, {-220, -125});
    const auto b = canvas.AddBlockFromTemplate(basic, {220, -125});
    const auto c = canvas.AddBlockFromTemplate(basic, {-220, 50});
    const auto d = canvas.AddBlockFromTemplate(basic, {220, 50});
    const auto e = canvas.AddBlockFromTemplate(basic, {220, 210});
    CanvasSignalState signal;
    signal.name = "tracked";
    const auto wire = canvas.AddWire(a, 200, b, 100, &signal);
    const auto other = canvas.AddWire(c, 200, e, 100);
    WaitForRouting(canvas);
    require(wire && other && canvas.SaveProjectFile(path),
            "save original reattach fixture");
    const auto pin = [&](localroute::Id block, localroute::Id id) {
      const auto p =
          canvas_geometry::PinPos(canvas.router_view().block(block), id);
      return QPointF(p.x, p.y);
    };
    const auto press = [&](const QPointF& pt) {
      CanvasTestPeer::StepSmokeSelectConns(&canvas, {wire});
      CanvasTestPeer::StepSmokeMousePress(&canvas, pt, Qt::LeftButton);
    };
    const auto move = [&](const QPointF& pt) {
      CanvasTestPeer::StepSmokeMouseMove(&canvas, pt);
    };
    const auto release = [&](const QPointF& pt) {
      CanvasTestPeer::StepSmokeMouseRelease(&canvas, pt, Qt::LeftButton);
      WaitForRouting(canvas);
    };
    const auto reset = [&] {
      require(canvas.LoadProjectFile(path), "open original reattach fixture");
      WaitForRouting(canvas);
      require(canvas.route_mode() == mode, "test the requested router");
    };
    const auto check_wire = [&](localroute::Id id, localroute::Id source,
                                localroute::Id dest) {
      WaitForRouting(canvas);
      const auto& view = canvas.router_view();
      const auto& conns = view.all_conns();
      const auto* visual = canvas.canvas_model().FindSignal(id);
      require(conns.size() == 2 && conns.count(id) && conns.count(other) &&
                  conns.at(other).src == c && conns.at(other).dst == e &&
                  conns.at(id).src == source && conns.at(id).sp == 200 &&
                  conns.at(id).dst == dest && conns.at(id).dp == 100 &&
                  visual && visual->name == signal.name &&
                  canvas.canvas_model().dangling_signals().empty(),
              "reattach must preserve the named signal and unrelated wire");
      const auto& route = view.route(id);
      require(route.points.size() >= 2 &&
                  route.points.front() ==
                      canvas_geometry::PinPos(view.block(source), 200) &&
                  route.points.back() ==
                      canvas_geometry::PinPos(view.block(dest), 100),
              "the settled route must match both pins");
    };

    reset();
    const auto before = canvas.router_view().route(wire);
    const auto check_original = [&] {
      check_wire(wire, a, b);
      require(
          !canvas.is_project_dirty() && !canvas.can_undo() &&
              canvas.router_view().route(wire).points == before.points,
          "unchanged gesture must leave the saved route and history intact");
    };
    const auto src = pin(a, 200);
    const auto dst = pin(b, 100);
    const auto out = pin(c, 200);
    const auto in = pin(d, 100);
    press(dst);
    release(dst);
    check_original();
    press(dst);
    move(in);
    release(dst);  // No final move: ignore the old valid hover.
    check_original();
    for (const auto& invalid : {out, pin(e, 100), QPointF(220, 50)}) {
      press(dst);
      move(invalid);
      release(invalid);
      check_original();
    }
    press(dst);
    move(in);
    release({2000, 2000});  // Losing the canvas is not a blank drop.
    check_original();
    press(src);
    move(out);
    CanvasTestPeer::StepSmokeKeyPress(&canvas, Qt::Key_Escape);
    release(out);
    check_original();
    press(dst);
    move(in);
    QFocusEvent lost_focus(QEvent::FocusOut);
    QApplication::sendEvent(&canvas, &lost_focus);
    release(in);
    check_original();
    require(!canvas.can_redo(),
            "cancelled gestures cannot create redo history");

    for (const bool move_source : {true, false}) {
      reset();
      press(move_source ? src : dst);
      // The source moves to an output already driving a different input.
      // For the destination, release on a valid pin after an invalid hover.
      move(out);
      check_original();
      release(move_source ? out : in);
      require(canvas.selected_conn_count() == 1 &&
                  !canvas.highlighted_conns().count(wire) &&
                  canvas.is_project_dirty() && canvas.undo_count() == 1,
              "reattach must commit exactly one replacement");
      const auto replacement = *canvas.highlighted_conns().begin();
      const auto check_replacement = [&] {
        check_wire(replacement, move_source ? c : a, move_source ? b : d);
        require(!canvas.router_view().all_conns().count(wire),
                "old connection removed");
      };
      check_replacement();
      require(canvas.Undo(), "undo endpoint replacement");
      check_original();
      press(dst);
      move(pin(e, 100));
      release(pin(e, 100));
      check_original();
      require(canvas.redo_count() == 1 && canvas.Redo(),
              "invalid target must retain the redo branch");
      check_replacement();
      const auto edited = dir.filePath("edited.json");
      require(canvas.SaveProjectFile(edited) && canvas.LoadProjectFile(edited),
              "reopen reattached endpoint");
      check_replacement();
      require(!canvas.is_project_dirty(), "reopened reattachment is clean");
    }

    reset();
    press(dst);
    move(in);
    release({0, 170});  // Deliberate drop on the empty canvas still detaches.
    const auto& stubs = canvas.canvas_model().dangling_signals();
    require(canvas.conn_count() == 1 && canvas.undo_count() == 1 &&
                stubs.size() == 1 && stubs.front().attached_block_id == a &&
                stubs.front().visual.name == signal.name,
            "dropping on blank canvas still creates a named stub");
    require(canvas.Undo(), "undo deliberate detach");
    check_original();
  }
}

}  // namespace ui_tests
