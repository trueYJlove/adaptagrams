#include <QApplication>
#include <QDir>
#include <QFile>
#include <QPixmap>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

#include "main_window.h"
#include "topology_generator.h"

int main(int argc, char* argv[]) {
  bool smoke = false;
  QString smoke_out_path;
  for (int i = 1; i < argc; ++i) {
    const QString arg = QString::fromLocal8Bit(argv[i]);
    if (arg == "--smoke-bench") {
      smoke = true;
    } else if (arg == "--smoke-out" && i + 1 < argc) {
      smoke_out_path = QString::fromLocal8Bit(argv[++i]);
    }
  }

#ifdef _WIN32
  if (smoke) {
    HANDLE h_out = GetStdHandle(STD_OUTPUT_HANDLE);
    const bool out_redirected =
        (h_out != nullptr && h_out != INVALID_HANDLE_VALUE &&
         GetFileType(h_out) != FILE_TYPE_UNKNOWN);
    if (!out_redirected && AttachConsole(ATTACH_PARENT_PROCESS)) {
      FILE* fp = nullptr;
      freopen_s(&fp, "CONOUT$", "w", stdout);
      freopen_s(&fp, "CONOUT$", "w", stderr);
    }
  }
#endif

  QApplication app(argc, argv);

  MainWindow win(10000);
  if (!smoke) {
    win.show();
    return app.exec();
  }

  win.show();
  QApplication::processEvents();
  try {
    CanvasWidget* canvas = win.canvas_widget();

    QPixmap scratch(canvas->size());
    if (canvas->route_mode() != CanvasWidget::RouteMode::kSync) {
      throw std::runtime_error("default route mode must be Sync");
    }
    canvas->render(&scratch);
    const double sync_cold_route_ms = canvas->last_route_ms();
    const double sync_cold_paint_ms = canvas->last_paint_ms();

    canvas->StepSmokeDrag({5000}, 12.0, 8.0);
    canvas->render(&scratch);
    const double sync_single_route_ms = canvas->last_route_ms();
    const double sync_single_paint_ms = canvas->last_paint_ms();

    const localroute::Topology top = localroute::GenerateTopology(10000);
    std::vector<localroute::Id> box20;
    for (localroute::Id i = 0; i < 20; ++i) {
      box20.push_back((i / 10) * top.side + i % 10);
    }
    canvas->StepSmokeDrag(box20, 12.0, 8.0);
    canvas->render(&scratch);
    const double sync_box20_route_ms = canvas->last_route_ms();
    const double sync_box20_paint_ms = canvas->last_paint_ms();

    canvas->SetRouteMode(CanvasWidget::RouteMode::kAsync);
    canvas->render(&scratch);
    const double async_cold_route_ms = canvas->last_route_ms();
    const double async_cold_paint_ms = canvas->last_paint_ms();
    const std::size_t async_vis_blocks = canvas->last_visible_blocks();
    const std::size_t async_vis_conns = canvas->last_visible_conns();

    canvas->StepSmokeDrag({5000}, 12.0, 8.0);
    canvas->render(&scratch);
    const double async_single_route_ms = canvas->last_route_ms();
    const double async_single_paint_ms = canvas->last_paint_ms();

    canvas->StepSmokeDrag(box20, 12.0, 8.0);
    canvas->render(&scratch);
    const double async_box20_route_ms = canvas->last_route_ms();
    const double async_box20_paint_ms = canvas->last_paint_ms();

    // Exercise Simulink gap crossing fade rendering.
    canvas->render(&scratch);

    canvas->FitAll();
    canvas->render(&scratch);
    const double fit_all_paint_ms = canvas->last_paint_ms();
    const std::size_t fit_vis_blocks = canvas->last_visible_blocks();
    const std::size_t fit_vis_conns = canvas->last_visible_conns();

    // Verify interactive modeling workflow: blank canvas -> drop blocks -> edit
    // ports -> manual wire around obstacle -> verify valid obstacle-avoiding
    // route.
    canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
    canvas->LoadTopology(0);
    const BlockTemplate basic{"Basic", 100.0, 60.0, 1, 1, 0, 0};
    const BlockTemplate obstacle{"Obstacle", 100.0, 120.0, 0, 0, 0, 0};
    const localroute::Id b1 =
        canvas->AddBlockFromTemplate(basic, QPointF(-200.0, 0.0));
    const localroute::Id b2 =
        canvas->AddBlockFromTemplate(basic, QPointF(200.0, 0.0));
    canvas->AddBlockFromTemplate(obstacle, QPointF(0.0, 0.0));
    canvas->SetBlockPorts(b1, 1, 2, 0, 0);
    canvas->SetBlockPorts(b2, 2, 1, 0, 0);
    const localroute::Id w1 = canvas->AddWire(b1, 200, b2, 100);
    const localroute::Id w2 = canvas->AddWire(b1, 201, b2, 101);
    canvas->render(&scratch);
    const auto& r1 = canvas->router_view().route(w1);
    const auto& r2 = canvas->router_view().route(w2);
    if (r1.status != localroute::Status::kValid || r1.points.size() < 4 ||
        r2.status != localroute::Status::kValid || r2.points.size() < 4) {
      throw std::runtime_error("interactive modeling smoke check failed");
    }
    const std::size_t cw1 = r1.points.size();
    const std::size_t cw2 = r2.points.size();

    // Verify Preset 1: B1-B2 10-wire staggered parallel bundle nudging.
    canvas->LoadPresetParallelBundle();
    canvas->render(&scratch);
    std::vector<double> bundle_xs;
    for (localroute::Id cid = 1; cid <= 10; ++cid) {
      const auto& rt = canvas->router_view().route(cid);
      if (rt.status != localroute::Status::kValid || rt.points.size() != 4) {
        throw std::runtime_error("preset parallel bundle smoke check failed");
      }
      bundle_xs.push_back(rt.points[1].x);
    }
    std::sort(bundle_xs.begin(), bundle_xs.end());
    double bundle_min_gap = 1e9;
    for (std::size_t i = 1; i < bundle_xs.size(); ++i) {
      bundle_min_gap =
          std::min(bundle_min_gap, bundle_xs[i] - bundle_xs[i - 1]);
    }
    if (bundle_min_gap < 4.0) {
      throw std::runtime_error("preset parallel bundle min gap < 4px");
    }

    // Verify Preset 2: B9/B3/B8 cascade routing + live toggle off/on.
    canvas->LoadPresetCascade();
    canvas->render(&scratch);
    std::vector<double> cascade_xs;
    for (localroute::Id cid = 1; cid <= 4; ++cid) {
      const auto& rt = canvas->router_view().route(cid);
      if (rt.status != localroute::Status::kValid || rt.points.size() > 4) {
        throw std::runtime_error("preset cascade smoke check failed");
      }
      if (cid <= 3) {
        cascade_xs.push_back(rt.points[1].x);
      }
    }
    if (std::abs(canvas->router_view().route(3).points[1].x -
                 canvas->router_view().route(4).points[1].x) > 1e-6) {
      throw std::runtime_error(
          "preset cascade fan-out trunk split unexpectedly");
    }
    std::sort(cascade_xs.begin(), cascade_xs.end());
    const double cascade_min_gap =
        std::min(cascade_xs[1] - cascade_xs[0], cascade_xs[2] - cascade_xs[1]);
    if (cascade_min_gap < 4.0) {
      throw std::runtime_error("preset cascade min gap < 4px");
    }
    canvas->SetEnableChannelNudging(false);
    canvas->render(&scratch);
    const double off_gap = std::abs(canvas->router_view().route(1).points[1].x -
                                    canvas->router_view().route(2).points[1].x);
    if (off_gap > 1e-6) {
      throw std::runtime_error("preset cascade off toggle failed");
    }
    canvas->SetEnableChannelNudging(true);
    canvas->render(&scratch);

    // Verify dragging B3 in qt_demo does not move anchored B9->B10.
    const std::vector<localroute::Point> frozen_b9_qt =
        canvas->router_view().route(1).points;
    canvas->StepSmokeDrag({3}, 80.0, 0.0);
    canvas->render(&scratch);
    if (!(canvas->router_view().route(1).points == frozen_b9_qt) ||
        canvas->router_view().route(2).status != localroute::Status::kValid) {
      throw std::runtime_error("preset cascade drag anchor invariance failed");
    }

    // Verify solder joints on Cascade preset (B8 fans out to B11 and B12).
    const std::vector<localroute::Point> cascade_joints =
        canvas->router_view().ComputeSolderJoints({1, 2, 3, 4});
    if (cascade_joints.empty()) {
      throw std::runtime_error("preset cascade solder joint missing");
    }

    // Verify shared-trunk drag + user_modified preservation + collision warning
    // + AutoRoute recovery on Cascade preset (B8 fans out to B11 & B12 on conns
    // 3 and 4).
    const std::vector<localroute::Point> frozen_1 =
        canvas->router_view().route(1).points;
    const std::vector<localroute::Point> frozen_2 =
        canvas->router_view().route(2).points;
    if (!canvas->StepSmokeSegmentDrag(3, 1, 210.0)) {
      throw std::runtime_error("smoke shared-trunk segment drag failed");
    }
    canvas->render(&scratch);
    if (!canvas->router_view().route(3).user_modified ||
        !canvas->router_view().route(4).user_modified ||
        std::abs(canvas->router_view().route(3).points[1].x - 210.0) > 1e-6 ||
        std::abs(canvas->router_view().route(4).points[1].x - 210.0) > 1e-6) {
      throw std::runtime_error("smoke shared-trunk did not follow together");
    }
    if (!(canvas->router_view().route(1).points == frozen_1) ||
        !(canvas->router_view().route(2).points == frozen_2)) {
      throw std::runtime_error(
          "smoke segment drag pushed unrelated neighbor wires");
    }
    // Verify SetEnableChannelNudging(false) preserves user_modified routes.
    canvas->SetEnableChannelNudging(false);
    canvas->render(&scratch);
    if (!canvas->router_view().route(3).user_modified ||
        !canvas->router_view().route(4).user_modified ||
        std::abs(canvas->router_view().route(3).points[1].x - 210.0) > 1e-6 ||
        std::abs(canvas->router_view().route(4).points[1].x - 210.0) > 1e-6) {
      throw std::runtime_error(
          "smoke disabling channel nudging dropped user_modified routes");
    }
    canvas->SetEnableChannelNudging(true);
    canvas->render(&scratch);
    // Dragging onto B11 obstacle (x=290) sets user_modified && kDisplayOnly.
    if (!canvas->StepSmokeSegmentDrag(3, 1, 290.0)) {
      throw std::runtime_error("smoke collision segment drag failed");
    }
    if (!canvas->router_view().route(3).user_modified ||
        canvas->router_view().route(3).status !=
            localroute::Status::kDisplayOnly) {
      throw std::runtime_error(
          "smoke obstacle-collision segment drag did not mark DisplayOnly");
    }
    const auto auto_routed = canvas->StepSmokeAutoRoute({3, 4});
    canvas->render(&scratch);
    if (auto_routed.size() < 2 ||
        canvas->router_view().route(3).user_modified ||
        canvas->router_view().route(3).status != localroute::Status::kValid ||
        canvas->router_view().route(4).status != localroute::Status::kValid) {
      throw std::runtime_error("smoke auto-route did not clear user_modified");
    }

    // Verify 10k Async incremental Undo / Redo (< 5.0 ms gate, expect < 1.0 ms)
    // and viewport SVG export.
    canvas->SetRouteMode(CanvasWidget::RouteMode::kAsync);
    canvas->LoadTopology(10000);
    canvas->render(&scratch);
    const localroute::Rect orig_5000 = canvas->router_view().block(5000).rect;
    canvas->StepSmokeDrag({5000}, 15.0, 10.0);
    bool undo_ok = false;
    const double undo_ms = canvas->StepSmokeUndo(&undo_ok);
    if (!undo_ok ||
        std::abs(canvas->router_view().block(5000).rect.l - orig_5000.l) >
            1e-6 ||
        undo_ms >= 5.0) {
      throw std::runtime_error("smoke 10k async undo failed or exceeded 5ms");
    }
    bool redo_ok = false;
    const double redo_ms = canvas->StepSmokeRedo(&redo_ok);
    if (!redo_ok ||
        std::abs(canvas->router_view().block(5000).rect.l -
                 (orig_5000.l + 15.0)) > 1e-6 ||
        redo_ms >= 5.0) {
      throw std::runtime_error("smoke 10k async redo failed or exceeded 5ms");
    }
    const QString svg_tmp = QDir::tempPath() + "/localroute_smoke_viewport.svg";
    QFile::remove(svg_tmp);
    if (!canvas->ExportViewportSvg(svg_tmp)) {
      throw std::runtime_error("smoke SVG export failed");
    }
    QFile svg_file(svg_tmp);
    if (!svg_file.open(QIODevice::ReadOnly) ||
        !svg_file.read(256).contains("<svg")) {
      throw std::runtime_error("smoke SVG content invalid");
    }
    svg_file.close();
    QFile::remove(svg_tmp);

    const QString svg_utf8_tmp =
        QDir::tempPath() + QString::fromUtf8("/localroute_测试_🔌.svg");
    QFile::remove(svg_utf8_tmp);
    if (!canvas->ExportViewportSvg(svg_utf8_tmp)) {
      throw std::runtime_error("smoke UTF-8 SVG export failed");
    }
    QFile svg_utf8_file(svg_utf8_tmp);
    if (!svg_utf8_file.open(QIODevice::ReadOnly) ||
        !svg_utf8_file.read(256).contains("<svg")) {
      throw std::runtime_error("smoke UTF-8 SVG content invalid");
    }
    svg_utf8_file.close();
    QFile::remove(svg_utf8_tmp);

    // Verify Stage 1 FIX-01 & FIX-02: Ctrl+Drag multi-wire duplication rehash
    // safety, mid-drag Del/Ctrl+Z/Esc semantics, focusOut Space reset, and
    // Ctrl+R / Alt+F modifier filtering.
    canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
    canvas->LoadTopology(0);
    const localroute::Id g1 =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id g2 =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 0.0));
    canvas->SetBlockPorts(g1, 0, 3, 0, 0);
    canvas->SetBlockPorts(g2, 3, 0, 0, 0);
    canvas->AddWire(g1, 200, g2, 100);
    canvas->AddWire(g1, 201, g2, 101);
    canvas->AddWire(g1, 202, g2, 102);
    canvas->ResetLocalView();
    auto block_center = [&](localroute::Id id) {
      const auto r = canvas->router_view().block(id).rect;
      return QPointF((r.l + r.r) * 0.5, (r.t + r.b) * 0.5);
    };

    // 1) Ctrl+Drag duplicate >= 8 times with 3 internal wires (triggers
    // rehash).
    canvas->StepSmokeSelectBlocks({g1, g2});
    for (unsigned step = 0; step < 8; ++step) {
      localroute::Id drag_id = 0;
      for (const auto& kv : canvas->router_view().all_blocks()) {
        drag_id = std::max(drag_id, kv.first);
      }
      const QPointF p0 = block_center(drag_id);
      canvas->StepSmokeMousePress(p0, Qt::LeftButton, Qt::ControlModifier);
      canvas->StepSmokeMouseMove(p0 + QPointF(0.0, 80.0), Qt::ControlModifier);
      canvas->StepSmokeMouseRelease(p0 + QPointF(0.0, 80.0), Qt::LeftButton,
                                    Qt::ControlModifier);
      if (canvas->block_count() != 2u + 2u * (step + 1) ||
          canvas->conn_count() != 3u + 3u * (step + 1)) {
        throw std::runtime_error("smoke FIX-01 duplicate count mismatch");
      }
    }
    for (unsigned step = 0; step < 8; ++step) {
      bool ok = false;
      (void)canvas->StepSmokeUndo(&ok);
      if (!ok) {
        throw std::runtime_error("smoke FIX-01 undo failed");
      }
    }
    if (canvas->block_count() != 2u || canvas->conn_count() != 3u) {
      throw std::runtime_error("smoke FIX-01 undo did not restore counts");
    }
    for (unsigned step = 0; step < 8; ++step) {
      bool ok = false;
      (void)canvas->StepSmokeRedo(&ok);
      if (!ok) {
        throw std::runtime_error("smoke FIX-01 redo failed");
      }
    }
    if (canvas->block_count() != 18u || canvas->conn_count() != 27u) {
      throw std::runtime_error("smoke FIX-01 redo did not restore counts");
    }
    for (unsigned step = 0; step < 8; ++step) {
      bool ok = false;
      (void)canvas->StepSmokeUndo(&ok);
      if (!ok) {
        throw std::runtime_error("smoke FIX-01 cleanup undo failed");
      }
    }

    // 2) Normal block drag + mid-drag Del + late release + Undo.
    const localroute::Rect g1_orig = canvas->router_view().block(g1).rect;
    const QPointF c1 = block_center(g1);
    canvas->StepSmokeMousePress(c1, Qt::LeftButton);
    canvas->StepSmokeMouseMove(c1 + QPointF(30.0, 20.0));
    canvas->StepSmokeKeyPress(Qt::Key_Delete);
    if (canvas->block_count() != 1u || canvas->conn_count() != 0u) {
      throw std::runtime_error("smoke FIX-02 mid-drag delete failed");
    }
    const std::size_t undo_after_del = canvas->undo_count();
    canvas->StepSmokeMouseRelease(c1 + QPointF(30.0, 20.0), Qt::LeftButton);
    if (canvas->undo_count() != undo_after_del) {
      throw std::runtime_error("smoke FIX-02 late release pushed command");
    }
    bool del_undo_ok = false;
    (void)canvas->StepSmokeUndo(&del_undo_ok);
    if (!del_undo_ok || canvas->block_count() != 2u ||
        canvas->conn_count() != 3u ||
        std::abs(canvas->router_view().block(g1).rect.l - (g1_orig.l + 30.0)) >
            1e-6) {
      throw std::runtime_error(
          "smoke FIX-02 undo after mid-drag delete failed");
    }
    (void)canvas->StepSmokeUndo();

    // 3) Ctrl+Drag duplicate created + mid-drag Ctrl+Z + late release.
    canvas->StepSmokeDrag({g2}, 10.0, 0.0);
    const std::size_t base_undo = canvas->undo_count();
    const unsigned base_blocks = canvas->block_count();
    const unsigned base_conns = canvas->conn_count();
    canvas->StepSmokeSelectBlocks({g1, g2});
    const QPointF c1b = block_center(g1);
    canvas->StepSmokeMousePress(c1b, Qt::LeftButton, Qt::ControlModifier);
    canvas->StepSmokeMouseMove(c1b + QPointF(0.0, 60.0), Qt::ControlModifier);
    if (canvas->block_count() != base_blocks + 2u ||
        canvas->conn_count() != base_conns + 3u) {
      throw std::runtime_error("smoke FIX-02 ctrl-dup pre-undo did not spawn");
    }
    canvas->StepSmokeKeyPress(Qt::Key_Z, Qt::ControlModifier);
    if (canvas->block_count() != base_blocks ||
        canvas->conn_count() != base_conns ||
        canvas->undo_count() != base_undo) {
      throw std::runtime_error("smoke FIX-02 mid-dup Ctrl+Z failed");
    }
    canvas->StepSmokeMouseRelease(c1b + QPointF(0.0, 60.0), Qt::LeftButton);
    if (canvas->undo_count() != base_undo) {
      throw std::runtime_error("smoke FIX-02 late release after Ctrl+Z pushed");
    }
    bool prior_undo_ok = false;
    (void)canvas->StepSmokeUndo(&prior_undo_ok);
    if (!prior_undo_ok || canvas->undo_count() != base_undo - 1u) {
      throw std::runtime_error("smoke FIX-02 prior command undo broken");
    }

    // 4) Esc cancels normal drag & Ctrl+Drag duplicate without pushing Undo.
    const localroute::Rect g1_before_esc = canvas->router_view().block(g1).rect;
    const std::size_t undo_before_esc = canvas->undo_count();
    const QPointF c1c = block_center(g1);
    canvas->StepSmokeMousePress(c1c, Qt::LeftButton);
    canvas->StepSmokeMouseMove(c1c + QPointF(25.0, 25.0));
    canvas->StepSmokeKeyPress(Qt::Key_Escape);
    if (std::abs(canvas->router_view().block(g1).rect.l - g1_before_esc.l) >
            1e-6 ||
        std::abs(canvas->router_view().block(g1).rect.t - g1_before_esc.t) >
            1e-6 ||
        canvas->undo_count() != undo_before_esc) {
      throw std::runtime_error("smoke FIX-02 Esc normal drag rollback failed");
    }
    canvas->StepSmokeSelectBlocks({g1, g2});
    canvas->StepSmokeMousePress(c1c, Qt::LeftButton, Qt::ControlModifier);
    canvas->StepSmokeMouseMove(c1c + QPointF(0.0, 60.0), Qt::ControlModifier);
    canvas->StepSmokeKeyPress(Qt::Key_Escape);
    if (canvas->block_count() != base_blocks ||
        canvas->conn_count() != base_conns ||
        canvas->selected_block_count() != 2u ||
        canvas->undo_count() != undo_before_esc) {
      throw std::runtime_error("smoke FIX-02 Esc ctrl-dup rollback failed");
    }

    // 5) Space + focusOutEvent clears sticky pan so left-drag moves block.
    canvas->StepSmokeKeyPress(Qt::Key_Space);
    canvas->StepSmokeFocusOut();
    const QPointF pan_before_focus = canvas->pan_offset();
    const localroute::Rect g1_before_focus =
        canvas->router_view().block(g1).rect;
    const QPointF c1d = block_center(g1);
    canvas->StepSmokeMousePress(c1d, Qt::LeftButton);
    canvas->StepSmokeMouseMove(c1d + QPointF(20.0, 10.0));
    canvas->StepSmokeMouseRelease(c1d + QPointF(20.0, 10.0), Qt::LeftButton);
    if (std::abs(canvas->pan_offset().x() - pan_before_focus.x()) > 1e-6 ||
        std::abs(canvas->pan_offset().y() - pan_before_focus.y()) > 1e-6 ||
        std::abs(canvas->router_view().block(g1).rect.l -
                 (g1_before_focus.l + 20.0)) > 1e-6) {
      throw std::runtime_error("smoke FIX-02 focusOut Space reset failed");
    }

    // 6) Ctrl+R and Alt+F do not trigger ResetLocalView / FitAll.
    const double zoom_before_mod = canvas->zoom();
    const QPointF pan_before_mod = canvas->pan_offset();
    canvas->StepSmokeKeyPress(Qt::Key_R, Qt::ControlModifier);
    canvas->StepSmokeKeyPress(Qt::Key_F, Qt::AltModifier);
    if (std::abs(canvas->zoom() - zoom_before_mod) > 1e-9 ||
        std::abs(canvas->pan_offset().x() - pan_before_mod.x()) > 1e-9 ||
        std::abs(canvas->pan_offset().y() - pan_before_mod.y()) > 1e-9) {
      throw std::runtime_error("smoke FIX-02 Ctrl+R/Alt+F modified viewport");
    }

    // 7) focusOut and empty-space contextMenu during non-pan drag finalize drag
    //    cleanly without freezing subsequent pointer interactions.
    {
      const localroute::Rect g1_start = canvas->router_view().block(g1).rect;
      const QPointF p0 = block_center(g1);
      canvas->StepSmokeMousePress(p0, Qt::LeftButton);
      canvas->StepSmokeMouseMove(p0 + QPointF(15.0, 0.0));
      canvas->StepSmokeFocusOut();
      const QPointF p1 = block_center(g1);
      canvas->StepSmokeMousePress(p1, Qt::LeftButton);
      canvas->StepSmokeMouseMove(p1 + QPointF(10.0, 0.0));
      canvas->StepSmokeMouseRelease(p1 + QPointF(10.0, 0.0), Qt::LeftButton);
      if (std::abs(canvas->router_view().block(g1).rect.l -
                   (g1_start.l + 25.0)) > 1e-6) {
        throw std::runtime_error(
            "smoke closing focusOut mid-drag stalled input");
      }

      const QPointF p2 = block_center(g1);
      canvas->StepSmokeMousePress(p2, Qt::LeftButton);
      canvas->StepSmokeMouseMove(p2 + QPointF(15.0, 0.0));
      canvas->StepSmokeContextMenu(QPointF(-800.0, -800.0));
      const QPointF p3 = block_center(g1);
      canvas->StepSmokeMousePress(p3, Qt::LeftButton);
      canvas->StepSmokeMouseMove(p3 + QPointF(10.0, 0.0));
      canvas->StepSmokeMouseRelease(p3 + QPointF(10.0, 0.0), Qt::LeftButton);
      if (std::abs(canvas->router_view().block(g1).rect.l -
                   (g1_start.l + 50.0)) > 1e-6) {
        throw std::runtime_error(
            "smoke closing contextMenu mid-drag stalled input");
      }
    }

    // 8) ctrl_dup_armed_ interrupted by Ctrl+Z disarms silently without
    //    toggling block selection.
    {
      canvas->StepSmokeSelectBlocks({g1});
      const QPointF c2 = block_center(g2);
      canvas->StepSmokeMousePress(c2, Qt::LeftButton, Qt::ControlModifier);
      canvas->StepSmokeKeyPress(Qt::Key_Z, Qt::ControlModifier);
      if (canvas->selected_block_count() != 1u) {
        throw std::runtime_error(
            "smoke closing ctrl_dup_armed Undo toggled selection");
      }
    }

    // 9) Single-wire selection -> click block -> Undo kAddItems / Redo
    //    kDeleteItems never falsely sets has_selected_conn_.
    {
      const localroute::Id w_sel =
          canvas->router_view().all_conns().begin()->first;
      const auto& w_pts = canvas->router_view().route(w_sel).points;
      if (w_pts.size() < 2) {
        throw std::runtime_error("smoke closing wire points missing");
      }
      const QPointF w_mid(0.5 * (w_pts[0].x + w_pts[1].x),
                          0.5 * (w_pts[0].y + w_pts[1].y));

      // Redo kDeleteItems case:
      (void)canvas->AddBlockFromTemplate(basic, QPointF(0.0, 260.0));
      canvas->StepSmokeKeyPress(Qt::Key_Delete);
      (void)canvas->StepSmokeUndo();
      canvas->StepSmokeMousePress(w_mid, Qt::LeftButton);
      canvas->StepSmokeMouseRelease(w_mid, Qt::LeftButton);
      if (!canvas->has_selected_conn()) {
        throw std::runtime_error("smoke closing failed to select single wire");
      }
      const QPointF c1_sel = block_center(g1);
      canvas->StepSmokeMousePress(c1_sel, Qt::LeftButton);
      canvas->StepSmokeMouseRelease(c1_sel, Qt::LeftButton);
      if (canvas->has_selected_conn()) {
        throw std::runtime_error(
            "smoke closing clicking block did not clear wire selection");
      }
      (void)canvas->StepSmokeRedo();
      if (canvas->has_selected_conn()) {
        throw std::runtime_error(
            "smoke closing Redo kDeleteItems falsely flipped "
            "has_selected_conn");
      }

      // Undo kAddItems case:
      (void)canvas->AddBlockFromTemplate(basic, QPointF(0.0, 260.0));
      canvas->StepSmokeMousePress(w_mid, Qt::LeftButton);
      canvas->StepSmokeMouseRelease(w_mid, Qt::LeftButton);
      if (!canvas->has_selected_conn()) {
        throw std::runtime_error(
            "smoke closing failed to reselect single wire");
      }
      canvas->StepSmokeMousePress(c1_sel, Qt::LeftButton);
      canvas->StepSmokeMouseRelease(c1_sel, Qt::LeftButton);
      if (canvas->has_selected_conn()) {
        throw std::runtime_error(
            "smoke closing block click failed to clear wire selection");
      }
      (void)canvas->StepSmokeUndo();
      if (canvas->has_selected_conn()) {
        throw std::runtime_error(
            "smoke closing Undo kAddItems falsely flipped has_selected_conn");
      }
    }

    // 10) Selecting blocks never highlights wires; rubber-banding empty wire
    //     region highlights intersecting wires independently and supports
    //     batch delete + undo.
    {
      canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
      canvas->LoadPresetParallelBundle();
      const auto& r_b1 = canvas->router_view().block(1).rect;
      const QPointF b1_c(0.5 * (r_b1.l + r_b1.r), 0.5 * (r_b1.t + r_b1.b));
      canvas->StepSmokeMousePress(b1_c, Qt::LeftButton);
      canvas->StepSmokeMouseRelease(b1_c, Qt::LeftButton);
      if (canvas->selected_block_count() != 1u ||
          canvas->selected_conn_count() != 0u) {
        throw std::runtime_error(
            "smoke block click unexpectedly highlighted wires");
      }

      // Rubber-band across middle of the 10 parallel wires (between x=90 and
      // 350).
      canvas->StepSmokeMousePress(QPointF(160.0, -10.0), Qt::LeftButton);
      canvas->StepSmokeMouseMove(QPointF(260.0, 340.0));
      canvas->StepSmokeMouseRelease(QPointF(260.0, 340.0), Qt::LeftButton);
      if (canvas->selected_block_count() != 0u ||
          canvas->selected_conn_count() != 10u) {
        throw std::runtime_error(
            "smoke wire rubber-band did not select all 10 wires");
      }
      canvas->StepSmokeKeyPress(Qt::Key_Delete);
      if (canvas->conn_count() != 0u) {
        throw std::runtime_error(
            "smoke batch delete of rubber-banded wires failed");
      }
      (void)canvas->StepSmokeUndo();
      if (canvas->conn_count() != 10u) {
        throw std::runtime_error("smoke undo of batch-deleted wires failed");
      }

      // Rubber-band covering both block 1 and wires selects blocks only.
      canvas->StepSmokeMousePress(QPointF(-20.0, -20.0), Qt::LeftButton);
      canvas->StepSmokeMouseMove(QPointF(220.0, 280.0));
      canvas->StepSmokeMouseRelease(QPointF(220.0, 280.0), Qt::LeftButton);
      if (canvas->selected_block_count() != 1u ||
          canvas->selected_conn_count() != 0u) {
        throw std::runtime_error(
            "smoke block rubber-band unexpectedly highlighted wires");
      }

      // 11) Ctrl+rubberband & Ctrl+click never leave both blocks and wires
      //     selected at the same time (verified on Cascade where B9 only owns
      //     1 of the 4 wires).
      canvas->LoadPresetCascade();
      const auto& r_b9 = canvas->router_view().block(9).rect;
      const QPointF b9_c(0.5 * (r_b9.l + r_b9.r), 0.5 * (r_b9.t + r_b9.b));
      canvas->StepSmokeSelectBlocks({9});
      canvas->StepSmokeMousePress(QPointF(120.0, -10.0), Qt::LeftButton,
                                  Qt::ControlModifier);
      canvas->StepSmokeMouseMove(QPointF(250.0, 360.0), Qt::ControlModifier);
      canvas->StepSmokeMouseRelease(QPointF(250.0, 360.0), Qt::LeftButton,
                                    Qt::ControlModifier);
      if (canvas->selected_block_count() != 0u ||
          canvas->selected_conn_count() != 4u) {
        throw std::runtime_error(
            "smoke Ctrl+wire rubber-band leaked selected blocks");
      }
      canvas->StepSmokeMousePress(b9_c, Qt::LeftButton, Qt::ControlModifier);
      canvas->StepSmokeMouseRelease(b9_c, Qt::LeftButton, Qt::ControlModifier);
      if (canvas->selected_block_count() != 1u ||
          canvas->selected_conn_count() != 0u) {
        throw std::runtime_error(
            "smoke Ctrl+click block leaked selected wires");
      }
      const std::size_t conns_before_del = canvas->conn_count();
      canvas->StepSmokeKeyPress(Qt::Key_Delete);
      if (canvas->conn_count() != conns_before_del - 1u) {
        throw std::runtime_error(
            "smoke Del after Ctrl+click block deleted extra hidden wires");
      }
      (void)canvas->StepSmokeUndo();
    }

    // Verify Stage 2 FIX-08: Async tail-nudge updates route_cache_ bounds and
    // hit-testing automatically via event loop and stops async_timer_ cleanly.
    canvas->SetRouteMode(CanvasWidget::RouteMode::kAsync);
    canvas->LoadTopology(0);
    const localroute::Id a1 =
        canvas->AddBlockFromTemplate(basic, QPointF(-200.0, -40.0));
    const localroute::Id a2 =
        canvas->AddBlockFromTemplate(basic, QPointF(200.0, 40.0));
    const localroute::Id b1_async =
        canvas->AddBlockFromTemplate(basic, QPointF(-200.0, 30.0));
    const localroute::Id b2_async =
        canvas->AddBlockFromTemplate(basic, QPointF(200.0, 110.0));
    const localroute::Id wA = canvas->AddWire(a1, 200, a2, 100);
    const localroute::Id wB = canvas->AddWire(b1_async, 200, b2_async, 100);
    canvas->ResetLocalView();
    {
      const auto limit =
          std::chrono::steady_clock::now() + std::chrono::seconds(5);
      while (canvas->is_async_timer_active() &&
             std::chrono::steady_clock::now() < limit) {
        QApplication::processEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
      }
      if (canvas->is_async_timer_active()) {
        throw std::runtime_error(
            "smoke FIX-08 async_timer_ failed to stop after convergence");
      }
      const auto& rtA = canvas->router_view().route(wA);
      const auto& rtB = canvas->router_view().route(wB);
      if (rtA.status != localroute::Status::kValid || rtA.points.size() < 4 ||
          rtB.status != localroute::Status::kValid || rtB.points.size() < 4 ||
          std::abs(rtA.points[1].x - rtB.points[1].x) < 12.0 - 1e-4) {
        throw std::runtime_error(
            "smoke FIX-08 async tail-nudge spacing failed");
      }
      const QPointF midA(0.5 * (rtA.points[1].x + rtA.points[2].x),
                         0.5 * (rtA.points[1].y + rtA.points[2].y));
      const QPointF midB(0.5 * (rtB.points[1].x + rtB.points[2].x),
                         0.5 * (rtB.points[1].y + rtB.points[2].y));
      localroute::Id hitA = 0;
      localroute::Id hitB = 0;
      const localroute::Rect bA = canvas->StepSmokeCachedRouteBounds(wA);
      const localroute::Rect bB = canvas->StepSmokeCachedRouteBounds(wB);
      auto rect_covers = [](const localroute::Rect& r, const QPointF& p) {
        return r.l - 1e-6 <= p.x() && p.x() <= r.r + 1e-6 &&
               r.t - 1e-6 <= p.y() && p.y() <= r.b + 1e-6;
      };
      if (!rect_covers(bA, midA) || !rect_covers(bB, midB) ||
          !canvas->StepSmokeHitTestWire(midA, &hitA) || hitA != wA ||
          !canvas->StepSmokeHitTestWire(midB, &hitB) || hitB != wB) {
        throw std::runtime_error(
            "smoke FIX-08 route_cache_ hit-test stale after async tail-nudge");
      }
    }

    {
      CanvasWidget empty_canvas;
      if (!empty_canvas.router_view().all_blocks().empty() ||
          !empty_canvas.router_view().all_conns().empty()) {
        throw std::runtime_error(
            "smoke FIX-09 default CanvasWidget router_view invalid");
      }
    }

    const std::string summary =
        std::string("SMOKE_PASS async_cold_route_ms=") +
        std::to_string(async_cold_route_ms) +
        " async_cold_paint_ms=" + std::to_string(async_cold_paint_ms) +
        " async_vis=" + std::to_string(async_vis_blocks) + "/" +
        std::to_string(async_vis_conns) +
        " async_single_route_ms=" + std::to_string(async_single_route_ms) +
        " async_single_paint_ms=" + std::to_string(async_single_paint_ms) +
        " async_box20_route_ms=" + std::to_string(async_box20_route_ms) +
        " async_box20_paint_ms=" + std::to_string(async_box20_paint_ms) +
        " sync_cold_route_ms=" + std::to_string(sync_cold_route_ms) +
        " sync_cold_paint_ms=" + std::to_string(sync_cold_paint_ms) +
        " sync_single_route_ms=" + std::to_string(sync_single_route_ms) +
        " sync_single_paint_ms=" + std::to_string(sync_single_paint_ms) +
        " sync_box20_route_ms=" + std::to_string(sync_box20_route_ms) +
        " sync_box20_paint_ms=" + std::to_string(sync_box20_paint_ms) +
        " fit_all_paint_ms=" + std::to_string(fit_all_paint_ms) +
        " fit_vis=" + std::to_string(fit_vis_blocks) + "/" +
        std::to_string(fit_vis_conns) +
        " custom_wire1_pts=" + std::to_string(cw1) +
        " custom_wire2_pts=" + std::to_string(cw2) +
        " preset_bundle_min_gap=" + std::to_string(bundle_min_gap) +
        " preset_cascade_min_gap=" + std::to_string(cascade_min_gap) +
        " preset_cascade_off_gap=" + std::to_string(off_gap) +
        " undo_ms=" + std::to_string(undo_ms) +
        " redo_ms=" + std::to_string(redo_ms) + " dup_rehash_ok=1";
    std::cout << summary << std::endl;
    if (!smoke_out_path.isEmpty()) {
      std::ofstream fout(smoke_out_path.toStdString());
      fout << summary << '\n';
    }

    return 0;
  } catch (const std::exception& e) {
    std::cerr << "SMOKE_FAIL: " << e.what() << std::endl;
    if (!smoke_out_path.isEmpty()) {
      std::ofstream fout(smoke_out_path.toStdString());
      fout << "SMOKE_FAIL: " << e.what() << '\n';
    }
    return 1;
  }
}
