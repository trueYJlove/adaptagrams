// Offscreen Qt canvas benchmark runner measuring UI interaction latency.
// Drives CanvasWidget via CanvasTestPeer for drag, pan, zoom, and route
// timings.
// See docs/guide/15_testing_and_benchmarks.md

#include <QApplication>
#include <QCoreApplication>
#include <QDir>
#include <QFile>
#include <QKeyEvent>
#include <QPixmap>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "canvas_geometry.h"
#include "localroute/topology_generator.h"
#include "main_window.h"
#include "../ui/canvas_test_peer.h"

int main(int argc, char* argv[]) {
  bool hidpi_enabled = true;
  bool bench_preset11 = false;
  QString smoke_out_path;
  QString preset11_before_path;
  QString preset11_closeup_path;
  for (int i = 1; i < argc; ++i) {
    const QString arg = QString::fromLocal8Bit(argv[i]);
    if (arg == QLatin1String("--hidpi=off")) {
      hidpi_enabled = false;
    } else if (arg == QLatin1String("--hidpi=on")) {
      hidpi_enabled = true;
    } else if (arg == QLatin1String("--bench-preset11")) {
      bench_preset11 = true;
    } else if (arg == QLatin1String("--smoke-out") && i + 1 < argc) {
      smoke_out_path = QString::fromLocal8Bit(argv[++i]);
    } else if (arg == QLatin1String("--preset11-before") && i + 1 < argc) {
      preset11_before_path = QString::fromLocal8Bit(argv[++i]);
    } else if (arg == QLatin1String("--preset11-closeup") && i + 1 < argc) {
      preset11_closeup_path = QString::fromLocal8Bit(argv[++i]);
    }
  }

  if (hidpi_enabled) {
    QCoreApplication::setAttribute(Qt::AA_EnableHighDpiScaling);
    QCoreApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);
  }

  QApplication app(argc, argv);

  if (bench_preset11) {
    MainWindow win(10000);
    win.show();
    QApplication::processEvents();
    CanvasWidget* canvas = win.canvas_widget();
    canvas->SetFitAnimationMs(0);
    canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
    canvas->LoadPresetProvincialGrid3000();
    QApplication::processEvents();
    if (!preset11_before_path.isEmpty()) {
      win.resize(2200, 1600);
      canvas->SetHudVisible(false);
      if (canvas->hints_panel()) {
        canvas->hints_panel()->hide();
      }
      canvas->FitAll();
      QApplication::processEvents();
      if (!canvas->grab().save(preset11_before_path)) {
        std::cerr << "Failed to save preset11 before snapshot to "
                  << preset11_before_path.toStdString() << std::endl;
        return 1;
      }
    }
    std::size_t init_valid = 0, init_display = 0;
    for (const auto& rkv : canvas->router_view().all_routes()) {
      if (rkv.second.status == localroute::Status::kValid) {
        ++init_valid;
      } else if (rkv.second.status == localroute::Status::kDisplayOnly) {
        ++init_display;
      }
    }
    const auto t0 = std::chrono::steady_clock::now();
    canvas->ArrangeSystemAutomatically();
    QApplication::processEvents();
    const double elapsed_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0)
            .count();
    const auto& blocks = canvas->router_view().all_blocks();
    double min_l = std::numeric_limits<double>::max();
    double min_t = std::numeric_limits<double>::max();
    double max_r = std::numeric_limits<double>::lowest();
    double max_b = std::numeric_limits<double>::lowest();
    double sum_y500 = 0.0, sum_y220 = 0.0, sum_y110 = 0.0;
    std::size_t n500 = 0, n220 = 0, n110 = 0;
    std::vector<localroute::Rect> sub_boxes(
        150, {std::numeric_limits<double>::max(),
              std::numeric_limits<double>::max(),
              std::numeric_limits<double>::lowest(),
              std::numeric_limits<double>::lowest()});
    for (const auto& kv : blocks) {
      const localroute::Rect& r = kv.second.rect;
      min_l = std::min(min_l, r.l);
      min_t = std::min(min_t, r.t);
      max_r = std::max(max_r, r.r);
      max_b = std::max(max_b, r.b);
      const double cy = 0.5 * (r.t + r.b);
      const unsigned sub_idx = static_cast<unsigned>((kv.first - 1u) / 20u);
      if (sub_idx < 150u) {
        sub_boxes[sub_idx].l = std::min(sub_boxes[sub_idx].l, r.l);
        sub_boxes[sub_idx].t = std::min(sub_boxes[sub_idx].t, r.t);
        sub_boxes[sub_idx].r = std::max(sub_boxes[sub_idx].r, r.r);
        sub_boxes[sub_idx].b = std::max(sub_boxes[sub_idx].b, r.b);
      }
      if (sub_idx < 30u) {
        sum_y500 += cy;
        ++n500;
      } else if (sub_idx < 90u) {
        sum_y220 += cy;
        ++n220;
      } else {
        sum_y110 += cy;
        ++n110;
      }
    }
    const double w = max_r - min_l;
    const double h = max_b - min_t;
    const double aspect = (h > 1e-6) ? (w / h) : 0.0;
    // Measure max horizontal gap between consecutive substations in the same row.
    std::sort(sub_boxes.begin(), sub_boxes.end(),
              [](const localroute::Rect& a, const localroute::Rect& b) {
                const double ca = 0.5 * (a.t + a.b);
                const double cb = 0.5 * (b.t + b.b);
                if (ca != cb) return ca < cb;
                return a.l < b.l;
              });
    for (std::size_t row_start = 0; row_start < sub_boxes.size();) {
      const double base_cy =
          0.5 * (sub_boxes[row_start].t + sub_boxes[row_start].b);
      std::size_t row_end = row_start + 1;
      while (row_end < sub_boxes.size() &&
             std::abs(0.5 * (sub_boxes[row_end].t + sub_boxes[row_end].b) -
                      base_cy) <= 120.0) {
        ++row_end;
      }
      std::sort(sub_boxes.begin() + static_cast<std::ptrdiff_t>(row_start),
                sub_boxes.begin() + static_cast<std::ptrdiff_t>(row_end),
                [](const localroute::Rect& a, const localroute::Rect& b) {
                  return a.l < b.l;
                });
      row_start = row_end;
    }
    double max_row_gap = 0.0;
    for (std::size_t i = 0; i + 1 < sub_boxes.size(); ++i) {
      const double cy_a = 0.5 * (sub_boxes[i].t + sub_boxes[i].b);
      const double cy_b = 0.5 * (sub_boxes[i + 1].t + sub_boxes[i + 1].b);
      if (std::abs(cy_a - cy_b) <= 120.0) {
        max_row_gap =
            std::max(max_row_gap, sub_boxes[i + 1].l - sub_boxes[i].r);
      }
    }
    std::size_t valid_cnt = 0, pending_cnt = 0, display_cnt = 0;
    std::size_t out_buried = 0, out_invalid = 0, out_collision = 0,
                out_budget = 0, out_other = 0;
    for (const auto& rkv : canvas->router_view().all_routes()) {
      if (rkv.second.status == localroute::Status::kValid) {
        ++valid_cnt;
      } else if (rkv.second.status == localroute::Status::kPending) {
        ++pending_cnt;
      } else {
        ++display_cnt;
        switch (rkv.second.outcome) {
          case localroute::Outcome::kBuriedPin: ++out_buried; break;
          case localroute::Outcome::kInvalidCandidate: ++out_invalid; break;
          case localroute::Outcome::kCollision: ++out_collision; break;
          case localroute::Outcome::kObstacleBudget: ++out_budget; break;
          default: ++out_other; break;
        }
      }
    }
    std::cout << "PRESET11_BENCH init_valid=" << init_valid
              << " init_display=" << init_display
              << " blocks=" << blocks.size()
              << " conns=" << canvas->conn_count() << " elapsed_ms=" << elapsed_ms
              << " w=" << w << " h=" << h << " aspect=" << aspect
              << " max_row_gap_ratio=" << (w > 1e-6 ? max_row_gap / w : 0.0)
              << " valid=" << valid_cnt << " pending=" << pending_cnt
              << " display=" << display_cnt
              << " (buried=" << out_buried << ",invalid=" << out_invalid
              << ",collision=" << out_collision << ",budget=" << out_budget
              << ",other=" << out_other << ")"
              << " mean_y500=" << (n500 ? sum_y500 / n500 : 0.0)
              << " mean_y220=" << (n220 ? sum_y220 / n220 : 0.0)
              << " mean_y110=" << (n110 ? sum_y110 / n110 : 0.0) << std::endl;
    if (!smoke_out_path.isEmpty()) {
      win.resize(2200, 1600);
      canvas->SetHudVisible(false);
      if (canvas->hints_panel()) {
        canvas->hints_panel()->hide();
      }
      canvas->FitAll();
      QApplication::processEvents();
      if (!canvas->grab().save(smoke_out_path)) {
        std::cerr << "Failed to save preset11 snapshot to "
                  << smoke_out_path.toStdString() << std::endl;
        return 1;
      }
    }
    if (!preset11_closeup_path.isEmpty()) {
      win.resize(1400, 1600);
      canvas->SetHudVisible(false);
      if (canvas->hints_panel()) {
        canvas->hints_panel()->hide();
      }
      std::vector<localroute::Id> closeup_ids;
      closeup_ids.reserve(40u);
      for (unsigned s : {48u, 63u}) {
        const localroute::Id base = static_cast<localroute::Id>(s * 20u + 1u);
        for (unsigned k = 0; k < 20u; ++k) {
          closeup_ids.push_back(base + k);
        }
      }
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, closeup_ids);
      canvas->FitSelection();
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
      QApplication::processEvents();
      if (!canvas->grab().save(preset11_closeup_path)) {
        std::cerr << "Failed to save preset11 closeup snapshot to "
                  << preset11_closeup_path.toStdString() << std::endl;
        return 1;
      }
    }
    return 0;
  }

  MainWindow win(10000);
  win.show();
  QApplication::processEvents();
  try {
    CanvasWidget* canvas = win.canvas_widget();

    QPixmap scratch(canvas->size());
    const localroute::Topology top = localroute::GenerateTopology(10000);
    // LoadTopology remaps generator ID 0 (Ref_0) to the first unused ID.
    const auto ref0_id = static_cast<localroute::Id>(top.blocks.size());
    const auto* ref0 = canvas->canvas_model().FindBlock(ref0_id);
    if (!ref0 || ref0->name != "Ref_0") {
      throw std::runtime_error("smoke 10k topology missing remapped Ref_0");
    }
    std::vector<localroute::Id> box20;
    for (localroute::Id i = 0; i < 20; ++i) {
      const localroute::Id id = (i / 10) * top.side + i % 10;
      box20.push_back(id == 0 ? ref0_id : id);
    }
    double sync_cold_route_ms = 0.0;
    double sync_cold_paint_ms = 0.0;
    double sync_single_route_ms = 0.0;
    double sync_single_paint_ms = 0.0;
    double sync_box20_route_ms = 0.0;
    double sync_box20_paint_ms = 0.0;
#ifndef NDEBUG
    if (canvas->route_mode() != CanvasWidget::RouteMode::kAsync) {
      throw std::runtime_error(
          "Debug builds must auto-switch >=1000 block scenes to Async");
    }
#else
    if (canvas->route_mode() != CanvasWidget::RouteMode::kSync) {
      throw std::runtime_error("default route mode must be Sync");
    }
    canvas->render(&scratch);
    sync_cold_route_ms = canvas->last_route_ms();
    sync_cold_paint_ms = canvas->last_paint_ms();

    CanvasTestPeer::StepSmokeDrag(canvas, {5000}, 12.0, 8.0);
    canvas->render(&scratch);
    sync_single_route_ms = canvas->last_route_ms();
    sync_single_paint_ms = canvas->last_paint_ms();

    CanvasTestPeer::StepSmokeDrag(canvas, box20, 12.0, 8.0);
    canvas->render(&scratch);
    sync_box20_route_ms = canvas->last_route_ms();
    sync_box20_paint_ms = canvas->last_paint_ms();

    canvas->SetRouteMode(CanvasWidget::RouteMode::kAsync);
#endif
    canvas->render(&scratch);
    const double async_cold_route_ms = canvas->last_route_ms();
    const double async_cold_paint_ms = canvas->last_paint_ms();
    const std::size_t async_vis_blocks = canvas->last_visible_blocks();
    const std::size_t async_vis_conns = canvas->last_visible_conns();

    CanvasTestPeer::StepSmokeDrag(canvas, {5000}, 12.0, 8.0);
    canvas->render(&scratch);
    const double async_single_route_ms = canvas->last_route_ms();
    const double async_single_paint_ms = canvas->last_paint_ms();

    CanvasTestPeer::StepSmokeDrag(canvas, box20, 12.0, 8.0);
    canvas->render(&scratch);
    const double async_box20_route_ms = canvas->last_route_ms();
    const double async_box20_paint_ms = canvas->last_paint_ms();

    canvas->render(&scratch);

    canvas->FitAll();
    canvas->render(&scratch);
    const double fit_all_paint_ms = canvas->last_paint_ms();
    const std::size_t fit_vis_blocks = canvas->last_visible_blocks();
    const std::size_t fit_vis_conns = canvas->last_visible_conns();

    // Interactive modeling workflow check
    canvas->LoadTopology(0);
    canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
    auto make_tmpl = [](const char* name, double w, double h, int l, int r) {
      BlockTemplate t;
      t.name = QString::fromLatin1(name);
      t.width = w;
      t.height = h;
      t.left_pins = l;
      t.right_pins = r;
      return t;
    };
    const BlockTemplate basic = make_tmpl("Basic", 100.0, 60.0, 1, 1);
    const BlockTemplate obstacle = make_tmpl("Obstacle", 100.0, 120.0, 0, 0);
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

    // Preset 1: B1-B2 10-wire staggered parallel bundle nudging.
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

    // Preset 2: B9/B3/B8 cascade routing + live toggle off/on.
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

    const std::vector<localroute::Point> frozen_b9_qt =
        canvas->router_view().route(1).points;
    CanvasTestPeer::StepSmokeDrag(canvas, {3}, 80.0, 0.0);
    canvas->render(&scratch);
    if (!(canvas->router_view().route(1).points == frozen_b9_qt) ||
        canvas->router_view().route(2).status != localroute::Status::kValid) {
      throw std::runtime_error("preset cascade drag anchor invariance failed");
    }

    const std::vector<localroute::Point> cascade_joints =
        canvas->router_view().ComputeSolderJoints({1, 2, 3, 4});
    if (cascade_joints.empty()) {
      throw std::runtime_error("preset cascade solder joint missing");
    }

    const std::vector<localroute::Point> frozen_1 =
        canvas->router_view().route(1).points;
    const std::vector<localroute::Point> frozen_2 =
        canvas->router_view().route(2).points;
    if (!CanvasTestPeer::StepSmokeSegmentDrag(canvas, 3, 1, 210.0)) {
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
    if (!CanvasTestPeer::StepSmokeSegmentDrag(canvas, 3, 1, 290.0)) {
      throw std::runtime_error("smoke collision segment drag failed");
    }
    if (!canvas->router_view().route(3).user_modified ||
        canvas->router_view().route(3).status !=
            localroute::Status::kDisplayOnly) {
      throw std::runtime_error(
          "smoke obstacle-collision segment drag did not mark DisplayOnly");
    }
    const auto auto_routed = CanvasTestPeer::StepSmokeAutoRoute(canvas, {3, 4});
    canvas->render(&scratch);
    if (auto_routed.size() < 2 ||
        canvas->router_view().route(3).user_modified ||
        canvas->router_view().route(3).status != localroute::Status::kValid ||
        canvas->router_view().route(4).status != localroute::Status::kValid) {
      throw std::runtime_error("smoke auto-route did not clear user_modified");
    }

    // 10k Async incremental Undo / Redo (< 5.0 ms gate) + SVG export.
    canvas->SetRouteMode(CanvasWidget::RouteMode::kAsync);
    canvas->LoadTopology(10000);
    canvas->render(&scratch);
    const localroute::Rect orig_5000 = canvas->router_view().block(5000).rect;
    CanvasTestPeer::StepSmokeDrag(canvas, {5000}, 15.0, 10.0);
#ifndef NDEBUG
    constexpr double kMaxUndoRedoMs = 50.0;
#else
    constexpr double kMaxUndoRedoMs = 5.0;
#endif
    bool undo_ok = false;
    const double undo_ms = CanvasTestPeer::StepSmokeUndo(canvas, &undo_ok);
    if (!undo_ok ||
        std::abs(canvas->router_view().block(5000).rect.l - orig_5000.l) >
            1e-6 ||
        undo_ms >= kMaxUndoRedoMs) {
      throw std::runtime_error("smoke 10k async undo failed or exceeded 5ms");
    }
    bool redo_ok = false;
    const double redo_ms = CanvasTestPeer::StepSmokeRedo(canvas, &redo_ok);
    if (!redo_ok ||
        std::abs(canvas->router_view().block(5000).rect.l -
                 (orig_5000.l + 15.0)) > 1e-6 ||
        redo_ms >= kMaxUndoRedoMs) {
      throw std::runtime_error("smoke 10k async redo failed or exceeded 5ms");
    }
    const QString svg_tmp =
        QDir::currentPath() + "/localroute_smoke_viewport.svg";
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
        QDir::currentPath() + QString::fromUtf8("/localroute_测试_🔌.svg");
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

    // Stage 1 FIX-01..09 checks
    canvas->LoadTopology(0);
    canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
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

    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {g1, g2});
    for (unsigned step = 0; step < 8; ++step) {
      localroute::Id drag_id = 0;
      for (const auto& kv : canvas->router_view().all_blocks()) {
        drag_id = std::max(drag_id, kv.first);
      }
      const QPointF p0 = block_center(drag_id);
      CanvasTestPeer::StepSmokeMousePress(canvas, p0, Qt::LeftButton, Qt::ControlModifier);
      CanvasTestPeer::StepSmokeMouseMove(canvas, p0 + QPointF(0.0, 80.0), Qt::ControlModifier);
      CanvasTestPeer::StepSmokeMouseRelease(canvas, p0 + QPointF(0.0, 80.0), Qt::LeftButton,
                                    Qt::ControlModifier);
      if (canvas->block_count() != 2u + 2u * (step + 1) ||
          canvas->conn_count() != 3u + 3u * (step + 1)) {
        throw std::runtime_error("smoke FIX-01 duplicate count mismatch");
      }
    }
    for (unsigned step = 0; step < 8; ++step) {
      bool ok = false;
      (void)CanvasTestPeer::StepSmokeUndo(canvas, &ok);
      if (!ok) throw std::runtime_error("smoke FIX-01 undo failed");
    }
    if (canvas->block_count() != 2u || canvas->conn_count() != 3u) {
      throw std::runtime_error("smoke FIX-01 undo did not restore counts");
    }
    for (unsigned step = 0; step < 8; ++step) {
      bool ok = false;
      (void)CanvasTestPeer::StepSmokeRedo(canvas, &ok);
      if (!ok) throw std::runtime_error("smoke FIX-01 redo failed");
    }
    if (canvas->block_count() != 18u || canvas->conn_count() != 27u) {
      throw std::runtime_error("smoke FIX-01 redo did not restore counts");
    }
    for (unsigned step = 0; step < 8; ++step) {
      bool ok = false;
      (void)CanvasTestPeer::StepSmokeUndo(canvas, &ok);
      if (!ok) throw std::runtime_error("smoke FIX-01 cleanup undo failed");
    }

    const localroute::Rect g1_orig = canvas->router_view().block(g1).rect;
    const QPointF c1 = block_center(g1);
    CanvasTestPeer::StepSmokeMousePress(canvas, c1, Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, c1 + QPointF(30.0, 20.0));
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Delete);
    if (canvas->block_count() != 1u || canvas->conn_count() != 0u) {
      throw std::runtime_error("smoke FIX-02 mid-drag delete failed");
    }
    const std::size_t undo_after_del = canvas->undo_count();
    CanvasTestPeer::StepSmokeMouseRelease(canvas, c1 + QPointF(30.0, 20.0), Qt::LeftButton);
    if (canvas->undo_count() != undo_after_del) {
      throw std::runtime_error("smoke FIX-02 late release pushed command");
    }
    bool del_undo_ok = false;
    (void)CanvasTestPeer::StepSmokeUndo(canvas, &del_undo_ok);
    if (!del_undo_ok || canvas->block_count() != 2u ||
        canvas->conn_count() != 3u ||
        std::abs(canvas->router_view().block(g1).rect.l - (g1_orig.l + 30.0)) >
            1e-6) {
      throw std::runtime_error("smoke FIX-02 undo after mid-drag delete failed");
    }
    (void)CanvasTestPeer::StepSmokeUndo(canvas);

    CanvasTestPeer::StepSmokeDrag(canvas, {g2}, 10.0, 0.0);
    const std::size_t base_undo = canvas->undo_count();
    const unsigned base_blocks = canvas->block_count();
    const unsigned base_conns = canvas->conn_count();
    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {g1, g2});
    const QPointF c1b = block_center(g1);
    CanvasTestPeer::StepSmokeMousePress(canvas, c1b, Qt::LeftButton, Qt::ControlModifier);
    CanvasTestPeer::StepSmokeMouseMove(canvas, c1b + QPointF(0.0, 60.0), Qt::ControlModifier);
    if (canvas->block_count() != base_blocks + 2u ||
        canvas->conn_count() != base_conns + 3u) {
      throw std::runtime_error("smoke FIX-02 ctrl-dup pre-undo did not spawn");
    }
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Z, Qt::ControlModifier);
    if (canvas->block_count() != base_blocks ||
        canvas->conn_count() != base_conns ||
        canvas->undo_count() != base_undo) {
      throw std::runtime_error("smoke FIX-02 mid-dup Ctrl+Z failed");
    }
    CanvasTestPeer::StepSmokeMouseRelease(canvas, c1b + QPointF(0.0, 60.0), Qt::LeftButton);
    if (canvas->undo_count() != base_undo) {
      throw std::runtime_error("smoke FIX-02 late release after Ctrl+Z pushed");
    }
    bool prior_undo_ok = false;
    (void)CanvasTestPeer::StepSmokeUndo(canvas, &prior_undo_ok);
    if (!prior_undo_ok || canvas->undo_count() != base_undo - 1u) {
      throw std::runtime_error("smoke FIX-02 prior command undo broken");
    }

    const localroute::Rect g1_before_esc = canvas->router_view().block(g1).rect;
    const std::size_t undo_before_esc = canvas->undo_count();
    const QPointF c1c = block_center(g1);
    CanvasTestPeer::StepSmokeMousePress(canvas, c1c, Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, c1c + QPointF(25.0, 25.0));
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Escape);
    if (std::abs(canvas->router_view().block(g1).rect.l - g1_before_esc.l) >
            1e-6 ||
        std::abs(canvas->router_view().block(g1).rect.t - g1_before_esc.t) >
            1e-6 ||
        canvas->undo_count() != undo_before_esc) {
      throw std::runtime_error("smoke FIX-02 Esc normal drag rollback failed");
    }
    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {g1, g2});
    CanvasTestPeer::StepSmokeMousePress(canvas, c1c, Qt::LeftButton, Qt::ControlModifier);
    CanvasTestPeer::StepSmokeMouseMove(canvas, c1c + QPointF(0.0, 60.0), Qt::ControlModifier);
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Escape);
    if (canvas->block_count() != base_blocks ||
        canvas->conn_count() != base_conns ||
        canvas->selected_block_count() != 2u ||
        canvas->undo_count() != undo_before_esc) {
      throw std::runtime_error("smoke FIX-02 Esc ctrl-dup rollback failed");
    }

    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Space);
    CanvasTestPeer::StepSmokeFocusOut(canvas);
    const QPointF pan_before_focus = canvas->pan_offset();
    const localroute::Rect g1_before_focus =
        canvas->router_view().block(g1).rect;
    const QPointF c1d = block_center(g1);
    CanvasTestPeer::StepSmokeMousePress(canvas, c1d, Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, c1d + QPointF(20.0, 10.0));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, c1d + QPointF(20.0, 10.0), Qt::LeftButton);
    if (std::abs(canvas->pan_offset().x() - pan_before_focus.x()) > 1e-6 ||
        std::abs(canvas->pan_offset().y() - pan_before_focus.y()) > 1e-6 ||
        std::abs(canvas->router_view().block(g1).rect.l -
                 (g1_before_focus.l + 20.0)) > 1e-6) {
      throw std::runtime_error("smoke FIX-02 focusOut Space reset failed");
    }

    const double zoom_before_mod = canvas->zoom();
    const QPointF pan_before_mod = canvas->pan_offset();
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_R, Qt::ControlModifier);
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_F, Qt::AltModifier);
    if (std::abs(canvas->zoom() - zoom_before_mod) > 1e-9 ||
        std::abs(canvas->pan_offset().x() - pan_before_mod.x()) > 1e-9 ||
        std::abs(canvas->pan_offset().y() - pan_before_mod.y()) > 1e-9) {
      throw std::runtime_error("smoke FIX-02 Ctrl+R/Alt+F modified viewport");
    }

    {
      const localroute::Rect g1_start = canvas->router_view().block(g1).rect;
      const QPointF p0 = block_center(g1);
      CanvasTestPeer::StepSmokeMousePress(canvas, p0, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(canvas, p0 + QPointF(15.0, 0.0));
      CanvasTestPeer::StepSmokeFocusOut(canvas);
      const QPointF p1 = block_center(g1);
      CanvasTestPeer::StepSmokeMousePress(canvas, p1, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(canvas, p1 + QPointF(10.0, 0.0));
      CanvasTestPeer::StepSmokeMouseRelease(canvas, p1 + QPointF(10.0, 0.0), Qt::LeftButton);
      if (std::abs(canvas->router_view().block(g1).rect.l -
                   (g1_start.l + 25.0)) > 1e-6) {
        throw std::runtime_error(
            "smoke closing focusOut mid-drag stalled input");
      }

      const QPointF p2 = block_center(g1);
      const int ctx_before = canvas->context_menu_trigger_count();
      CanvasTestPeer::SetSuppressContextMenuPopupForTest(canvas, true);
      CanvasTestPeer::StepSmokeMousePress(canvas, p2, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(canvas, p2 + QPointF(15.0, 0.0));
      CanvasTestPeer::StepSmokeContextMenu(canvas, QPointF(-800.0, -800.0));
      CanvasTestPeer::SetSuppressContextMenuPopupForTest(canvas, false);
      if (canvas->context_menu_trigger_count() != ctx_before + 1) {
        throw std::runtime_error(
            "smoke closing contextMenu did not dispatch contextMenuEvent");
      }
      const QPointF p3 = block_center(g1);
      CanvasTestPeer::StepSmokeMousePress(canvas, p3, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(canvas, p3 + QPointF(10.0, 0.0));
      CanvasTestPeer::StepSmokeMouseRelease(canvas, p3 + QPointF(10.0, 0.0), Qt::LeftButton);
      if (std::abs(canvas->router_view().block(g1).rect.l -
                   (g1_start.l + 50.0)) > 1e-6) {
        throw std::runtime_error(
            "smoke closing contextMenu mid-drag stalled input");
      }
    }

    {
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {g1});
      const QPointF c2 = block_center(g2);
      CanvasTestPeer::StepSmokeMousePress(canvas, c2, Qt::LeftButton, Qt::ControlModifier);
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Z, Qt::ControlModifier);
      if (canvas->selected_block_count() != 1u) {
        throw std::runtime_error(
            "smoke closing ctrl_dup_armed Undo toggled selection");
      }
    }

    {
      const localroute::Id w_sel =
          canvas->router_view().all_conns().begin()->first;
      const auto& w_pts = canvas->router_view().route(w_sel).points;
      if (w_pts.size() < 2) {
        throw std::runtime_error("smoke closing wire points missing");
      }
      const QPointF w_mid(0.5 * (w_pts[0].x + w_pts[1].x),
                          0.5 * (w_pts[0].y + w_pts[1].y));

      (void)canvas->AddBlockFromTemplate(basic, QPointF(0.0, 260.0));
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Delete);
      (void)CanvasTestPeer::StepSmokeUndo(canvas);
      CanvasTestPeer::StepSmokeMousePress(canvas, w_mid, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseRelease(canvas, w_mid, Qt::LeftButton);
      if (!canvas->has_selected_conn()) {
        throw std::runtime_error("smoke closing failed to select single wire");
      }
      const QPointF c1_sel = block_center(g1);
      CanvasTestPeer::StepSmokeMousePress(canvas, c1_sel, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseRelease(canvas, c1_sel, Qt::LeftButton);
      if (canvas->has_selected_conn()) {
        throw std::runtime_error(
            "smoke closing clicking block did not clear wire selection");
      }
      (void)CanvasTestPeer::StepSmokeRedo(canvas);
      if (canvas->has_selected_conn()) {
        throw std::runtime_error(
            "smoke closing Redo kDeleteItems falsely flipped has_selected_conn");
      }

      (void)canvas->AddBlockFromTemplate(basic, QPointF(0.0, 260.0));
      CanvasTestPeer::StepSmokeMousePress(canvas, w_mid, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseRelease(canvas, w_mid, Qt::LeftButton);
      if (!canvas->has_selected_conn()) {
        throw std::runtime_error(
            "smoke closing failed to reselect single wire");
      }
      CanvasTestPeer::StepSmokeMousePress(canvas, c1_sel, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseRelease(canvas, c1_sel, Qt::LeftButton);
      if (canvas->has_selected_conn()) {
        throw std::runtime_error(
            "smoke closing block click failed to clear wire selection");
      }
      (void)CanvasTestPeer::StepSmokeUndo(canvas);
      if (canvas->has_selected_conn()) {
        throw std::runtime_error(
            "smoke closing Undo kAddItems falsely flipped has_selected_conn");
      }
    }

    {
      canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
      canvas->LoadPresetParallelBundle();
      const auto& r_b1 = canvas->router_view().block(1).rect;
      const QPointF b1_c(0.5 * (r_b1.l + r_b1.r), 0.5 * (r_b1.t + r_b1.b));
      CanvasTestPeer::StepSmokeMousePress(canvas, b1_c, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseRelease(canvas, b1_c, Qt::LeftButton);
      if (canvas->selected_block_count() != 1u ||
          canvas->selected_conn_count() != 0u) {
        throw std::runtime_error(
            "smoke block click unexpectedly highlighted wires");
      }

      CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(160.0, -10.0), Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(260.0, 340.0));
      CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(260.0, 340.0), Qt::LeftButton);
      if (canvas->selected_block_count() != 0u ||
          canvas->selected_conn_count() != 10u) {
        throw std::runtime_error(
            "smoke wire rubber-band did not select all 10 wires");
      }
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Delete);
      if (canvas->conn_count() != 0u) {
        throw std::runtime_error(
            "smoke batch delete of rubber-banded wires failed");
      }
      (void)CanvasTestPeer::StepSmokeUndo(canvas);
      if (canvas->conn_count() != 10u) {
        throw std::runtime_error("smoke undo of batch-deleted wires failed");
      }

      CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(-20.0, -20.0), Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(220.0, 280.0));
      CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(220.0, 280.0), Qt::LeftButton);
      if (canvas->selected_block_count() != 1u ||
          canvas->selected_conn_count() != 10u) {
        throw std::runtime_error(
            "smoke mixed rubber-band did not select block and intersecting wires");
      }

      canvas->LoadPresetCascade();
      const auto& r_b9 = canvas->router_view().block(9).rect;
      const QPointF b9_c(0.5 * (r_b9.l + r_b9.r), 0.5 * (r_b9.t + r_b9.b));
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {9});
      CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(120.0, -10.0), Qt::LeftButton,
                                  Qt::ControlModifier);
      CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(250.0, 360.0), Qt::ControlModifier);
      CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(250.0, 360.0), Qt::LeftButton,
                                    Qt::ControlModifier);
      if (canvas->selected_block_count() != 1u ||
          canvas->selected_conn_count() != 4u) {
        throw std::runtime_error(
            "smoke Ctrl+wire rubber-band failed to keep mixed block+wire selection");
      }
      CanvasTestPeer::StepSmokeMousePress(canvas, b9_c, Qt::LeftButton, Qt::ControlModifier);
      CanvasTestPeer::StepSmokeMouseRelease(canvas, b9_c, Qt::LeftButton, Qt::ControlModifier);
      if (canvas->selected_block_count() != 0u ||
          canvas->selected_conn_count() != 4u) {
        throw std::runtime_error(
            "smoke Ctrl+click selected block failed to keep wire selection");
      }
      CanvasTestPeer::StepSmokeMousePress(canvas, b9_c, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseRelease(canvas, b9_c, Qt::LeftButton);
      if (canvas->selected_block_count() != 1u ||
          canvas->selected_conn_count() != 0u) {
        throw std::runtime_error(
            "smoke plain click block leaked previous selected wires");
      }
      const std::size_t conns_before_del = canvas->conn_count();
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Delete);
      if (canvas->conn_count() != conns_before_del - 1u) {
        throw std::runtime_error(
            "smoke Del after Ctrl+click block deleted extra hidden wires");
      }
      (void)CanvasTestPeer::StepSmokeUndo(canvas);
    }

    // FIX-08: Async tail-nudge updates route_cache_ bounds and hit-testing.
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
      const localroute::Rect bA = CanvasTestPeer::StepSmokeCachedRouteBounds(canvas, wA);
      const localroute::Rect bB = CanvasTestPeer::StepSmokeCachedRouteBounds(canvas, wB);
      auto rect_covers = [](const localroute::Rect& r, const QPointF& p) {
        return r.l - 1e-6 <= p.x() && p.x() <= r.r + 1e-6 &&
               r.t - 1e-6 <= p.y() && p.y() <= r.b + 1e-6;
      };
      if (!rect_covers(bA, midA) || !rect_covers(bB, midB) ||
          !CanvasTestPeer::StepSmokeHitTestWire(canvas, midA, &hitA) || hitA != wA ||
          !CanvasTestPeer::StepSmokeHitTestWire(canvas, midB, &hitB) || hitB != wB) {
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

    // 10k/20k interactive mouse drag & large marquee selection latency benchmark.
    double drag10k_avg_move_ms = 0.0;
    double drag10k_avg_paint_ms = 0.0;
    double marquee10k_drag_move_ms = 0.0;
    double marquee10k_drag_paint_ms = 0.0;
    double marquee10k_frame_p95_ms = 0.0;
    double marquee10k_release_ms = 0.0;
    double marquee10k_overview_paint_ms = 0.0;
    double marquee10k_zoomed_paint_ms = 0.0;
    std::size_t marquee10k_selected = 0;
    {
      canvas->SetFitAnimationMs(0);
      canvas->SetRouteMode(CanvasWidget::RouteMode::kSync);
      canvas->LoadTopology(10000);
      canvas->ZoomToBlock(5000);
      canvas->render(&scratch);
      QApplication::processEvents();

      const localroute::Rect r5000 = canvas->router_view().block(5000).rect;
      const QPointF start_w((r5000.l + r5000.r) * 0.5,
                            (r5000.t + r5000.b) * 0.5);
      CanvasTestPeer::StepSmokeMousePress(canvas, start_w, Qt::LeftButton);
      constexpr int kSteps = 20;
      double sum_move_ms = 0.0;
      double sum_paint_ms = 0.0;
      for (int s = 1; s <= kSteps; ++s) {
        const QPointF p(start_w.x() + s * 4.0, start_w.y() + s * 2.5);
        const auto m0 = std::chrono::steady_clock::now();
        CanvasTestPeer::StepSmokeMouseMove(canvas, p);
        const double m_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - m0)
                .count();
        const auto p0 = std::chrono::steady_clock::now();
        canvas->render(&scratch);
        const double p_ms =
            std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - p0)
                .count();
        sum_move_ms += m_ms;
        sum_paint_ms += p_ms;
      }
      CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(start_w.x() + kSteps * 4.0, start_w.y() + kSteps * 2.5),
          Qt::LeftButton);
      QApplication::processEvents();
      drag10k_avg_move_ms = sum_move_ms / kSteps;
      drag10k_avg_paint_ms = sum_paint_ms / kSteps;

      // Marquee select large subset (~1,296 blocks) on 10k FitAll overview.
      canvas->ClearSelection();
      canvas->FitAll();
      canvas->render(&scratch);
      QApplication::processEvents();
      const localroute::Rect r_tl = canvas->router_view().block(ref0_id).rect;
      const localroute::Rect r_br =
          canvas->router_view().block(35 * top.side + 35).rect;
      const QPointF box_a(r_tl.l - 25.0, r_tl.t - 25.0);
      const QPointF box_b(r_br.r + 25.0, r_br.b + 25.0);
      CanvasTestPeer::StepSmokeMousePress(canvas, box_a, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF((box_a.x() + box_b.x()) * 0.5, (box_a.y() + box_b.y()) * 0.5));
      canvas->render(&scratch);  // Warm static backdrop cache on first frame.
      double sum_rb_paint_ms = 0.0;
      std::vector<double> frames;
      constexpr int kRbSteps = 20;
      for (int s = 1; s <= kRbSteps; ++s) {
        const double t = 0.5 + 0.5 * (static_cast<double>(s) / kRbSteps);
        const QPointF cur(box_a.x() + (box_b.x() - box_a.x()) * t,
                          box_a.y() + (box_b.y() - box_a.y()) * t);
        const auto move_start = std::chrono::steady_clock::now();
        CanvasTestPeer::StepSmokeMouseMove(canvas, cur);
        const auto rp0 = std::chrono::steady_clock::now();
        canvas->render(&scratch);
        const auto end = std::chrono::steady_clock::now();
        using Ms = std::chrono::duration<double, std::milli>;
        marquee10k_drag_move_ms += Ms(rp0 - move_start).count();
        sum_rb_paint_ms += Ms(end - rp0).count();
        frames.push_back(Ms(end - move_start).count());
      }
      marquee10k_drag_move_ms /= kRbSteps;
      marquee10k_drag_paint_ms = sum_rb_paint_ms / kRbSteps;
      std::sort(frames.begin(), frames.end());
      marquee10k_frame_p95_ms = frames[(95 * kRbSteps + 99) / 100 - 1];

      const auto rel0 = std::chrono::steady_clock::now();
      CanvasTestPeer::StepSmokeMouseRelease(canvas, box_b, Qt::LeftButton);
      marquee10k_release_ms =
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - rel0)
              .count();
      QApplication::processEvents();
      marquee10k_selected = canvas->selected_block_count();
      if (marquee10k_selected < 500) {
        throw std::runtime_error(
            "smoke 10k marquee benchmark selected fewer than 500 blocks");
      }
      const auto ov0 = std::chrono::steady_clock::now();
      canvas->render(&scratch);
      marquee10k_overview_paint_ms =
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - ov0)
              .count();

      // Zoom into mid/high detail with that huge selection still active.
      canvas->ZoomToBlock(2525);
      const auto zp0 = std::chrono::steady_clock::now();
      canvas->render(&scratch);
      marquee10k_zoomed_paint_ms =
          std::chrono::duration<double, std::milli>(
              std::chrono::steady_clock::now() - zp0)
              .count();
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
        " drag10k_move_ms=" + std::to_string(drag10k_avg_move_ms) +
        " drag10k_paint_ms=" + std::to_string(drag10k_avg_paint_ms) +
        " marquee10k_drag_move_ms=" + std::to_string(marquee10k_drag_move_ms) +
        " marquee10k_frame_p95_ms=" + std::to_string(marquee10k_frame_p95_ms) +
        " marquee10k_drag_paint_ms=" +
        std::to_string(marquee10k_drag_paint_ms) +
        " marquee10k_sel=" + std::to_string(marquee10k_selected) +
        " marquee10k_rel_ms=" + std::to_string(marquee10k_release_ms) +
        " marquee10k_ov_paint_ms=" +
        std::to_string(marquee10k_overview_paint_ms) +
        " marquee10k_zoom_paint_ms=" +
        std::to_string(marquee10k_zoomed_paint_ms) +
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
