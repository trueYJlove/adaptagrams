#include <QApplication>
#include <QComboBox>
#include <QCoreApplication>
#include <QDir>
#include <QDropEvent>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFile>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMimeData>
#include <QFont>
#include <QPalette>
#include <QPixmap>
#include <QSaveFile>
#include <QStyleFactory>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolBar>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "canvas/core/config_service.h"
#include "canvas/render/block_symbol_painter.h"
#include "canvas/render/render_passes.h"
#include "canvas_render_helpers.h"
#include "library_widget.h"
#include "localroute/electrical_layout.h"
#include "localroute/spatial_grid_index.h"
#include "main_window.h"
#include "property_inspector_widget.h"
#include "theme_tokens.h"
#include "ui_icons.h"

int main(int argc, char* argv[]) {
  bool hidpi_enabled = false;
  QString out_path;
  QString capture_dir;
  for (int i = 1; i < argc; ++i) {
    const QString arg = QString::fromLocal8Bit(argv[i]);
    if (arg == QLatin1String("--hidpi=on")) {
      hidpi_enabled = true;
    } else if (arg == QLatin1String("--hidpi=off")) {
      hidpi_enabled = false;
    } else if (arg == QLatin1String("--smoke-out") && i + 1 < argc) {
      out_path = QString::fromLocal8Bit(argv[++i]);
    } else if (arg == QLatin1String("--capture-ui") && i + 1 < argc) {
      capture_dir = QString::fromLocal8Bit(argv[++i]);
    }
  }

  if (hidpi_enabled) {
    QCoreApplication::setAttribute(Qt::AA_EnableHighDpiScaling);
    QCoreApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);
  }

  QApplication app(argc, argv);
  if (!capture_dir.isEmpty()) {
    if (QStyle* fusion = QStyleFactory::create(QStringLiteral("Fusion"))) {
      app.setStyle(fusion);
    }
#ifdef Q_OS_WIN
    QFont ui_font(QStringLiteral("Microsoft YaHei UI"), 9);
    ui_font.setStyleStrategy(QFont::PreferAntialias);
    app.setFont(ui_font);
#endif
    QDir().mkpath(capture_dir);
  }

  MainWindow win(0);
  win.show();
  QApplication::processEvents();

  try {
    CanvasWidget* canvas = win.canvas_widget();
    auto require = [](bool condition, const char* message) {
      if (!condition) {
        throw std::runtime_error(message);
      }
    };

    BlockTemplate basic;
    basic.name = QStringLiteral("Basic");
    basic.block_name = basic.name;
    basic.width = 64.0;
    basic.height = 48.0;
    basic.left_pins = 1;
    basic.right_pins = 1;

    canvas->LoadTopology(0);
    const localroute::Id wheel_block =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    (void)wheel_block;
    canvas->ResetLocalView();
    const QPointF anchor(canvas->width() / 2, canvas->height() / 2);
    const QPointF world_before = canvas->StepSmokeScreenToWorld(anchor);
    const double zoom_before = canvas->zoom();
    canvas->StepSmokeWheel(anchor, 120);
    const QPointF world_after = canvas->StepSmokeScreenToWorld(anchor);
    require(
        canvas->zoom() > zoom_before &&
            std::hypot(world_before.x() - world_after.x(),
                       world_before.y() - world_after.y()) < 0.1,
        (std::string("wheel zoom must preserve the cursor's world anchor: ") +
         std::to_string(zoom_before) + " -> " + std::to_string(canvas->zoom()) +
         " world " + std::to_string(world_before.x()) + "," +
         std::to_string(world_before.y()) + " -> " +
         std::to_string(world_after.x()) + "," + std::to_string(world_after.y()))
            .c_str());
    canvas->SetScrollWheelControlsZoom(false);
    const double pan_before = canvas->pan_offset().y();
    const double zoom_pan_before = canvas->zoom();
    canvas->StepSmokeWheel(anchor, 120);
    require(std::abs(canvas->pan_offset().y() - pan_before) > 0.1 &&
                std::abs(canvas->zoom() - zoom_pan_before) < 1e-9,
            "wheel pan mode must not zoom without Ctrl");
    canvas->StepSmokeWheel(anchor, 120, Qt::ControlModifier);
    require(canvas->zoom() > zoom_pan_before,
            "wheel pan mode must zoom with Ctrl");
    canvas->SetScrollWheelControlsZoom(true);

    canvas->LoadTopology(0);
    const localroute::Id select_block =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id select_right =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 0.0));
    (void)select_block;
    (void)select_right;
    canvas->ResetLocalView();
    canvas->StepSmokeSelectBlocks({});
    canvas->StepSmokeMouseMove(QPointF(0.0, 0.0));
    canvas->StepSmokeKeyPress(Qt::Key_M);
    const double selection_space_zoom = canvas->zoom();
    canvas->StepSmokeKeyPress(Qt::Key_Space, Qt::ControlModifier);
    require(canvas->selected_block_count() == 1u &&
                canvas->zoom() == selection_space_zoom,
            (std::string("Selection Mode Ctrl+Space must toggle selection without "
                         "fitting: count=") +
             std::to_string(canvas->selected_block_count()) +
             " zoom=" + std::to_string(selection_space_zoom) + " -> " +
             std::to_string(canvas->zoom()))
                .c_str());
    // Ctrl+Arrow moves focus to right block without changing selection.
    canvas->StepSmokeKeyPress(Qt::Key_Right, Qt::ControlModifier);
    require(canvas->selected_block_count() == 1u &&
                canvas->selected_blocks().count(select_right) == 0,
            "Ctrl+Arrow in Selection Mode must only move focus");
    // Shift+Arrow adds next block cleanly.
    canvas->StepSmokeKeyPress(Qt::Key_Right, Qt::ShiftModifier);
    require(canvas->selected_block_count() == 2u &&
                canvas->selected_blocks().count(select_right) == 1u,
            "Shift+Arrow in Selection Mode must add focused block to selection");
    // Ctrl+Home moves focus to top-leftmost block and selects it.
    canvas->StepSmokeKeyPress(Qt::Key_Home, Qt::ControlModifier);
    require(canvas->selected_block_count() == 1u &&
                canvas->selected_blocks().count(select_block) == 1u,
            "Ctrl+Home in Selection Mode must select top-left block");
    canvas->StepSmokeKeyPress(Qt::Key_M);
    canvas->StepSmokeWheel(anchor, 120);
    const double before_space_fit = canvas->zoom();
    canvas->StepSmokeKeyPress(Qt::Key_Space);
    canvas->StepSmokeKeyRelease(Qt::Key_Space);
    require(std::abs(canvas->zoom() - before_space_fit) > 1e-6,
            "short Space press must fit the canvas");

    canvas->LoadTopology(0);
    (void)canvas->AddBlockFromTemplate(basic, QPointF(-3000.0, 0.0));
    (void)canvas->AddBlockFromTemplate(basic, QPointF(3000.0, 0.0));
    canvas->ResetLocalView();
    for (int i = 0; i < 6; ++i) {
      canvas->StepSmokeWheel(anchor, 120);
    }
    canvas->StepSmokeKeyPress(Qt::Key_Space);
    QEventLoop hold_loop;
    QTimer::singleShot(320, &hold_loop, &QEventLoop::quit);
    hold_loop.exec();
    require(canvas->minimap_visible(),
            "holding Space with overflowing content must show the minimap");
    canvas->StepSmokeKeyRelease(Qt::Key_Space);
    require(!canvas->minimap_visible(),
            "releasing Space must dismiss the minimap");
    const QPointF pan_before_space_drag = canvas->pan_offset();
    canvas->StepSmokeKeyPress(Qt::Key_Space);
    canvas->StepSmokeMousePress(QPointF(0.0, 0.0), Qt::LeftButton);
    canvas->StepSmokeMouseMove(QPointF(20.0, 10.0));
    canvas->StepSmokeMouseRelease(QPointF(20.0, 10.0), Qt::LeftButton);
    canvas->StepSmokeKeyRelease(Qt::Key_Space);
    require(std::abs(canvas->pan_offset().x() - pan_before_space_drag.x()) >
                    0.1 ||
                std::abs(canvas->pan_offset().y() - pan_before_space_drag.y()) >
                    0.1,
            "Space+left-drag must pan the viewport");

    canvas->LoadTopology(0);
    const localroute::Id edge_scroll_block =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    canvas->ResetLocalView();
    const localroute::Rect edge_scroll_before =
        canvas->router_view().block(edge_scroll_block).rect;
    const QPointF edge_screen(canvas->width() - 2.0, canvas->height() * 0.5);
    const QPointF edge_world = canvas->StepSmokeScreenToWorld(edge_screen);
    const double edge_pan_before = canvas->pan_offset().x();
    canvas->StepSmokeMousePress(QPointF(0.0, 0.0), Qt::LeftButton);
    canvas->StepSmokeMouseMove(edge_world);
    canvas->StepSmokeEdgeScrollTick();
    require(canvas->pan_offset().x() < edge_pan_before &&
                canvas->router_view().block(edge_scroll_block).rect.l >
                    edge_scroll_before.l,
            "dragging at the viewport edge must scroll and continue moving");
    canvas->StepSmokeMouseRelease(edge_world, Qt::LeftButton);

    canvas->LoadTopology(0);
    const localroute::Id clone_source =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const unsigned before_clone = canvas->block_count();
    canvas->StepSmokeMousePress(QPointF(0.0, 0.0), Qt::RightButton);
    canvas->StepSmokeMouseMove(QPointF(30.0, 30.0));
    canvas->StepSmokeMouseRelease(QPointF(30.0, 30.0), Qt::RightButton);
    require(canvas->block_count() == before_clone + 1 &&
                canvas->router_view().all_blocks().count(clone_source) == 1,
            "right-drag must clone the pressed block");

    canvas->LoadTopology(0);
    const localroute::Id rotated_block =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Rect before_rotate =
        canvas->router_view().block(rotated_block).rect;
    canvas->StepSmokeKeyPress(Qt::Key_R, Qt::ControlModifier);
    const localroute::Rect after_rotate =
        canvas->router_view().block(rotated_block).rect;
    require(std::abs((after_rotate.r - after_rotate.l) -
                     (before_rotate.b - before_rotate.t)) < 1e-6 &&
                std::abs((after_rotate.b - after_rotate.t) -
                         (before_rotate.r - before_rotate.l)) < 1e-6,
            "Ctrl+R must rotate the selected block and its port layout");
    require(canvas->Undo() &&
                std::abs(canvas->router_view().block(rotated_block).rect.l -
                         before_rotate.l) < 1e-6,
            "block rotation must be undoable");

    canvas->LoadTopology(0);
    const localroute::Id shift_source =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id shift_target =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 0.0));
    (void)canvas->AddWire(shift_source, 200, shift_target, 100);
    const localroute::Rect shift_before =
        canvas->router_view().block(shift_source).rect;
    canvas->StepSmokeMousePress(QPointF(0.0, 0.0), Qt::LeftButton,
                                Qt::ShiftModifier);
    canvas->StepSmokeMouseMove(QPointF(30.0, 20.0));
    canvas->StepSmokeMouseRelease(QPointF(30.0, 20.0), Qt::LeftButton);
    require(
        canvas->conn_count() == 0u &&
            std::abs(canvas->router_view().block(shift_source).rect.t -
                     (shift_before.t + 20.0)) < 1e-6,
        "Shift held at press must detach boundary wires and allow free move");
    require(canvas->Undo() && canvas->conn_count() == 1u,
            "undo must restore Shift-detached boundary wiring");

    canvas->LoadTopology(0);
    const localroute::Id axis_block =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Rect axis_before =
        canvas->router_view().block(axis_block).rect;
    canvas->StepSmokeMousePress(QPointF(0.0, 0.0), Qt::LeftButton);
    canvas->StepSmokeMouseMove(QPointF(40.0, 20.0), Qt::ShiftModifier);
    canvas->StepSmokeMouseRelease(QPointF(40.0, 20.0), Qt::LeftButton,
                                  Qt::ShiftModifier);
    const localroute::Rect axis_after =
        canvas->router_view().block(axis_block).rect;
    require(std::abs(axis_after.t - axis_before.t) < 1e-6 &&
                std::abs((axis_after.l - axis_before.l) - 40.0) < 1e-6,
            "Shift pressed after drag start must lock movement to one axis");

    canvas->LoadTopology(0);
    const localroute::Id edited_block =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    canvas->ResetLocalView();
    canvas->StepSmokeDoubleClick(QPointF(0.0, 0.0));
    QLineEdit* editor = canvas->findChild<QLineEdit*>(
        QStringLiteral("InlineLineEditor"));
    require(editor != nullptr && canvas->has_inline_editor(),
            "double-click must open the inline block editor");
    QKeyEvent delete_key(QEvent::KeyPress, Qt::Key_Delete, Qt::NoModifier);
    QCoreApplication::sendEvent(editor, &delete_key);
    QKeyEvent escape_key(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QCoreApplication::sendEvent(editor, &escape_key);
    QApplication::processEvents();
    require(canvas->router_view().all_blocks().count(edited_block) == 1 &&
                !canvas->has_inline_editor(),
            "inline editor keys must not delete canvas objects");

    canvas->LoadTopology(0);
    BlockTemplate subsystem;
    subsystem.name = QStringLiteral("Subsystem");
    subsystem.block_name = subsystem.name;
    subsystem.shape = BlockShape::kSubsystem;
    subsystem.width = 96.0;
    subsystem.height = 60.0;
    subsystem.left_pins = 1;
    subsystem.right_pins = 1;
    const localroute::Id subsystem_id =
        canvas->AddBlockFromTemplate(subsystem, QPointF(0.0, 0.0));
    require(canvas->EnterSubsystem(subsystem_id) &&
                canvas->hierarchy_breadcrumb().contains(
                    QStringLiteral("Subsystem")),
            "entering a subsystem must update the hierarchy breadcrumb");
    const localroute::Id child_block =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    require(canvas->NavigateToParent() && canvas->block_count() == 1u &&
                canvas->reference_block_id() == subsystem_id,
            "Esc navigation must restore and highlight the parent block");
    require(canvas->EnterSubsystem(subsystem_id) &&
                canvas->router_view().all_blocks().count(child_block) == 1,
            "re-entering a subsystem must restore its page contents");

    canvas->LoadTopology(0);
    const localroute::Id copy_src =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id copy_dst =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 0.0));
    (void)canvas->AddWire(copy_src, 200, copy_dst, 100);
    canvas->StepSmokeSelectBlocks({copy_src, copy_dst});
    canvas->StepSmokeKeyPress(Qt::Key_C, Qt::ControlModifier);
    canvas->StepSmokeMouseMove(QPointF(600.0, 200.0));
    canvas->StepSmokeKeyPress(Qt::Key_V, Qt::ControlModifier);
    require(canvas->block_count() == 4u && canvas->conn_count() == 2u &&
                canvas->selected_block_count() == 2u,
            "paste must clone the selected blocks and their internal wire");
    require(canvas->Undo() && canvas->block_count() == 2u &&
                canvas->conn_count() == 1u && canvas->Redo() &&
                canvas->block_count() == 4u && canvas->conn_count() == 2u,
            "paste must undo and redo as one atomic edit");

    canvas->LoadTopology(0);
    const localroute::Id align_a =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id align_b =
        canvas->AddBlockFromTemplate(basic, QPointF(120.0, 40.0));
    const localroute::Id align_c =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 80.0));
    const localroute::Rect align_a_before =
        canvas->router_view().block(align_a).rect;
    canvas->StepSmokeSelectBlocks({align_a, align_b, align_c});
    canvas->AlignSelection(0);
    require(std::abs(canvas->router_view().block(align_b).rect.l -
                     align_a_before.l) < 1e-6 &&
                std::abs(canvas->router_view().block(align_c).rect.l -
                         align_a_before.l) < 1e-6 &&
                canvas->Undo(),
            "multi-selection alignment must share a reference edge and undo");
    canvas->DistributeSelection(true);
    const localroute::Rect gap_a = canvas->router_view().block(align_a).rect;
    const localroute::Rect gap_b = canvas->router_view().block(align_b).rect;
    const localroute::Rect gap_c = canvas->router_view().block(align_c).rect;
    require(std::abs((gap_b.l - gap_a.r) - (gap_c.l - gap_b.r)) < 1e-6,
            "horizontal distribute must make even gaps");

    canvas->LoadTopology(0);
    const localroute::Id size_reference =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    BlockTemplate large = basic;
    large.width = 100.0;
    large.height = 80.0;
    const localroute::Id size_target =
        canvas->AddBlockFromTemplate(large, QPointF(160.0, 40.0));
    const localroute::Rect size_target_before =
        canvas->router_view().block(size_target).rect;
    canvas->StepSmokeSelectBlocks({size_reference, size_target});
    canvas->MatchSizeSelection(true, true);
    const localroute::Rect size_target_after =
        canvas->router_view().block(size_target).rect;
    require(
        std::abs((size_target_after.r - size_target_after.l) -
                 (canvas->router_view().block(size_reference).rect.r -
                  canvas->router_view().block(size_reference).rect.l)) < 1e-6 &&
            std::abs((size_target_after.b - size_target_after.t) -
                     (canvas->router_view().block(size_reference).rect.b -
                      canvas->router_view().block(size_reference).rect.t)) <
                1e-6 &&
            canvas->Undo() &&
            std::abs(canvas->router_view().block(size_target).rect.r -
                     size_target_before.r) < 1e-6,
        "match size must use the reference object and undo atomically");

    // Right-click (no drag) vs Right-drag clone vs Right-drag wire branch
    canvas->SetSuppressContextMenuPopupForTest(true);
    canvas->LoadTopology(0);
    const localroute::Id rc_src =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id rc_dst =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 0.0));
    const localroute::Id rc_target =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 140.0));
    const localroute::Id rc_wire = canvas->AddWire(rc_src, 200, rc_dst, 100);
    canvas->ResetLocalView();
    const int ctx_before = canvas->context_menu_trigger_count();
    canvas->StepSmokeMousePress(QPointF(0.0, 0.0), Qt::RightButton);
    canvas->StepSmokeMouseRelease(QPointF(0.0, 0.0), Qt::RightButton);
    require(canvas->block_count() == 3u &&
                canvas->context_menu_trigger_count() == ctx_before + 1,
            "right click without drag must trigger context menu without cloning");
    canvas->StepSmokeMousePress(QPointF(0.0, 0.0), Qt::RightButton);
    canvas->StepSmokeMouseMove(QPointF(0.0, -140.0));
    canvas->StepSmokeMouseRelease(QPointF(0.0, -140.0), Qt::RightButton);
    require(canvas->block_count() == 4u &&
                canvas->context_menu_trigger_count() == ctx_before + 1 &&
                canvas->Undo() && canvas->block_count() == 3u,
            "right-drag on block must clone without context menu and undo");
    const auto& rc_pts = canvas->router_view().all_routes().at(rc_wire).points;
    require(rc_pts.size() >= 2, "wire must have route points");
    const QPointF wire_mid(0.5 * (rc_pts.front().x + rc_pts.back().x),
                           rc_pts.front().y);
    const localroute::Point target_in_pt =
        canvas_geometry::PinPos(canvas->router_view().block(rc_target), 100);
    canvas->StepSmokeMousePress(wire_mid, Qt::RightButton);
    canvas->StepSmokeMouseMove(QPointF(target_in_pt.x, target_in_pt.y));
    canvas->StepSmokeMouseRelease(QPointF(target_in_pt.x, target_in_pt.y),
                                  Qt::RightButton);
    require(canvas->conn_count() == 2u,
            "right-drag from wire to compatible input port must branch");

    // Ctrl+LeftDrag branch, Reverse drag, Selected-wire Ctrl+Click branch
    canvas->LoadTopology(0);
    const localroute::Id br_src =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id br_dst =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 0.0));
    const localroute::Id br_t1 =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 120.0));
    const localroute::Id br_t2 =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 240.0));
    const localroute::Id br_t3 =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 360.0));
    const localroute::Id br_wire = canvas->AddWire(br_src, 200, br_dst, 100);
    canvas->ResetLocalView();
    const auto& br_pts = canvas->router_view().all_routes().at(br_wire).points;
    const QPointF br_mid(0.5 * (br_pts.front().x + br_pts.back().x),
                         br_pts.front().y);
    const localroute::Point t1_in =
        canvas_geometry::PinPos(canvas->router_view().block(br_t1), 100);
    canvas->StepSmokeMousePress(br_mid, Qt::LeftButton, Qt::ControlModifier);
    canvas->StepSmokeMouseMove(QPointF(t1_in.x, t1_in.y), Qt::ControlModifier);
    canvas->StepSmokeMouseRelease(QPointF(t1_in.x, t1_in.y), Qt::LeftButton,
                                  Qt::ControlModifier);
    require(canvas->conn_count() == 2u,
            "Ctrl+LeftDrag from wire to input port must branch");

    const localroute::Point t2_in =
        canvas_geometry::PinPos(canvas->router_view().block(br_t2), 100);
    canvas->StepSmokeMousePress(QPointF(t2_in.x, t2_in.y), Qt::LeftButton);
    canvas->StepSmokeMouseMove(br_mid);
    canvas->StepSmokeMouseRelease(br_mid, Qt::LeftButton);
    require(canvas->conn_count() == 3u,
            "reverse drag from input port onto existing wire must branch");

    canvas->StepSmokeSelectConns({br_wire});
    canvas->StepSmokeMousePress(QPointF(240.0, 360.0), Qt::LeftButton,
                                Qt::ControlModifier);
    canvas->StepSmokeMouseRelease(QPointF(240.0, 360.0), Qt::LeftButton,
                                  Qt::ControlModifier);
    require(canvas->conn_count() == 4u,
            "Ctrl+Click target block with selected wire must branch");

    // Solder joint cleanup & endpoint reattach / detach
    const std::size_t before_del_conns = canvas->conn_count();
    for (const auto& kv : canvas->router_view().all_conns()) {
      if (kv.second.dst == br_t3) {
        canvas->StepSmokeSelectConns({kv.first});
        break;
      }
    }
    canvas->DeleteSelection();
    require(canvas->conn_count() + 1u == before_del_conns,
            "deleting branch wire must reduce connection count");

    canvas->LoadTopology(0);
    const localroute::Id re_src =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id re_d1 =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 0.0));
    const localroute::Id re_d2 =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 140.0));
    const localroute::Id re_wire = canvas->AddWire(re_src, 200, re_d1, 100);
    canvas->ResetLocalView();
    canvas->StepSmokeSelectConns({re_wire});
    const localroute::Point re_end =
        canvas->router_view().all_routes().at(re_wire).points.back();
    const localroute::Point re_d2_in =
        canvas_geometry::PinPos(canvas->router_view().block(re_d2), 100);
    canvas->StepSmokeMousePress(QPointF(re_end.x, re_end.y), Qt::LeftButton);
    canvas->StepSmokeMouseMove(QPointF(re_d2_in.x, re_d2_in.y));
    canvas->StepSmokeMouseRelease(QPointF(re_d2_in.x, re_d2_in.y),
                                  Qt::LeftButton);
    bool moved_to_d2 = false;
    for (const auto& kv : canvas->router_view().all_conns()) {
      if (kv.second.src == re_src && kv.second.dst == re_d2) {
        moved_to_d2 = true;
        canvas->StepSmokeSelectConns({kv.first});
        const localroute::Point end2 =
            canvas->router_view().all_routes().at(kv.first).points.back();
        canvas->StepSmokeMousePress(QPointF(end2.x, end2.y), Qt::LeftButton);
        canvas->StepSmokeMouseMove(QPointF(420.0, 140.0));
        canvas->StepSmokeMouseRelease(QPointF(420.0, 140.0), Qt::LeftButton);
        break;
      }
    }
    require(moved_to_d2 && canvas->StepSmokeDanglingCount() >= 1u,
            "endpoint reattach must update target and drop to blank must create red stub");

    // Mid-line delete + Signal Line Healing + Undo
    canvas->LoadTopology(0);
    const localroute::Id hl_a =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id hl_b =
        canvas->AddBlockFromTemplate(basic, QPointF(180.0, 0.0));
    const localroute::Id hl_c =
        canvas->AddBlockFromTemplate(basic, QPointF(360.0, 0.0));
    (void)canvas->AddWire(hl_a, 200, hl_b, 100);
    (void)canvas->AddWire(hl_b, 200, hl_c, 100);
    canvas->StepSmokeSelectBlocks({hl_b});
    canvas->DeleteSelection();
    require(canvas->StepSmokeDanglingCount() == 2u &&
                canvas->StepSmokeHealingCount() == 1u,
            "deleting middle block must keep 2 red stubs and offer 1 Signal Line Healing pair");
    require(canvas->StepSmokeHealFirst() &&
                canvas->StepSmokeDanglingCount() == 0u &&
                canvas->StepSmokeHealingCount() == 0u &&
                canvas->conn_count() == 1u,
            "clicking Signal Line Healing must reconnect upstream->downstream");
    require(canvas->Undo() && canvas->Undo() && canvas->block_count() == 3u &&
                canvas->conn_count() == 2u,
            "undo after Signal Line Healing must restore deleted block and wires");

    // Minimal-disturbance single-block drag: moving >=3-port hub moves ONLY the hub
    canvas->LoadTopology(0);
    BlockTemplate hub_tmpl = basic;
    hub_tmpl.left_pins = 3;
    hub_tmpl.right_pins = 1;
    hub_tmpl.height = 90.0;
    const localroute::Id pa_hub =
        canvas->AddBlockFromTemplate(hub_tmpl, QPointF(0.0, 0.0));
    BlockTemplate peer_tmpl = basic;
    peer_tmpl.left_pins = 1;
    peer_tmpl.right_pins = 0;
    const localroute::Id pa_peer =
        canvas->AddBlockFromTemplate(peer_tmpl, QPointF(180.0, 0.0));
    (void)canvas->AddWire(pa_hub, 200, pa_peer, 100);
    canvas->ResetLocalView();
    const double hub_y_before = canvas->router_view().block(pa_hub).rect.t;
    const double peer_y_before = canvas->router_view().block(pa_peer).rect.t;
    canvas->StepSmokeMousePress(QPointF(0.0, 0.0), Qt::LeftButton);
    canvas->StepSmokeMouseMove(QPointF(0.0, 30.0));
    canvas->StepSmokeMouseRelease(QPointF(0.0, 30.0), Qt::LeftButton);
    require(std::abs((canvas->router_view().block(pa_hub).rect.t - hub_y_before) -
                     30.0) < 1e-6 &&
                std::abs(canvas->router_view().block(pa_peer).rect.t -
                         peer_y_before) < 1e-6 &&
                canvas->Undo() &&
                std::abs(canvas->router_view().block(pa_hub).rect.t -
                         hub_y_before) < 1e-6 &&
                std::abs(canvas->router_view().block(pa_peer).rect.t -
                         peer_y_before) < 1e-6,
            "Minimal-disturbance drag must move only dragged hub and undo cleanly");

    // Tunnel (grad_pin) & Hop crossing styles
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
    (void)canvas->AddWire(xh_l, 200, xh_r, 100);
    (void)canvas->AddWire(xh_t, 400, xh_b, 300);
    canvas->ClearSelection();
    canvas->ResetLocalView();
    canvas->SetCrossStyle(CrossStyle::kTunnel);
    (void)canvas->grab();
    require(canvas->StepSmokeCrossingFadeCount() > 0u,
            "Tunnel crossing must emit geometric clipped grad_pin fades");
    canvas->SetCrossStyle(CrossStyle::kHop);
    (void)canvas->grab();
    require(canvas->StepSmokeHopCount() > 0u,
            "Hop crossing must emit jump arcs on crossing wires");
    canvas->SetCrossStyle(CrossStyle::kTunnel);

    // Area containment-only marquee rule & inner block click-through
    canvas->LoadTopology(0);
    const localroute::Id area_inner =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    canvas->StepSmokeSelectBlocks({area_inner});
    canvas->CreateAreaFromSelection();
    require(canvas->StepSmokeAreaCount() == 1u,
            "CreateAreaFromSelection must create an Area annotation");
    canvas->ResetLocalView();
    canvas->ClearSelection();
    canvas->StepSmokeMousePress(QPointF(-80.0, -80.0), Qt::LeftButton);
    canvas->StepSmokeMouseMove(QPointF(-40.0, 0.0));
    canvas->StepSmokeMouseRelease(QPointF(-40.0, 0.0), Qt::LeftButton);
    canvas->DeleteSelection();
    require(canvas->StepSmokeAreaCount() == 1u,
            "partial marquee over Area must NOT select or delete the Area");
    canvas->StepSmokeMousePress(QPointF(0.0, 0.0), Qt::LeftButton);
    canvas->StepSmokeMouseRelease(QPointF(0.0, 0.0), Qt::LeftButton);
    require(canvas->selected_block_count() == 1u &&
                canvas->reference_block_id() == area_inner,
            "clicking inside Area must select inner block");
    canvas->DeleteSelection();
    require(canvas->StepSmokeAreaCount() == 1u && canvas->block_count() == 0u,
            "deleting inner block must preserve enclosing Area");
    canvas->ClearSelection();
    canvas->StepSmokeMousePress(QPointF(-80.0, -80.0), Qt::LeftButton);
    canvas->StepSmokeMouseMove(QPointF(80.0, 80.0));
    canvas->StepSmokeMouseRelease(QPointF(80.0, 80.0), Qt::LeftButton);
    canvas->DeleteSelection();
    require(canvas->StepSmokeAreaCount() == 0u && canvas->Undo() &&
                canvas->StepSmokeAreaCount() == 1u,
            "fully-contained marquee must select/delete Area and undo");

    // Format Painter vs Trace Mode
    canvas->LoadTopology(0);
    const localroute::Id fmt_src =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id fmt_dst =
        canvas->AddBlockFromTemplate(basic, QPointF(200.0, 0.0));
    const localroute::Id fmt_wire = canvas->AddWire(fmt_src, 200, fmt_dst, 100);
    canvas->ResetLocalView();
    canvas->mutable_canvas_model().EnsureBlock(fmt_src, "Src").fill_color =
        0xFFDCEEFFu;
    canvas->StepSmokeStartFormatPainter(fmt_src);
    require(canvas->format_painter_active(), "Format Painter must become active");
    canvas->StepSmokeMousePress(QPointF(200.0, 0.0), Qt::LeftButton);
    canvas->StepSmokeMouseRelease(QPointF(200.0, 0.0), Qt::LeftButton);
    require(canvas->canvas_model().FindBlock(fmt_dst)->fill_color == 0xFFDCEEFFu,
            "Format Painter click must copy source visual styling");
    canvas->StepSmokeKeyPress(Qt::Key_Escape);
    require(!canvas->format_painter_active(), "Esc must exit Format Painter");

    canvas->StepSmokeStartTrace(fmt_wire, true);
    require(canvas->trace_mode_active(), "Trace mode must activate");
    canvas->StepSmokeKeyPress(Qt::Key_Escape);
    require(canvas->trace_mode_active(),
            "Esc must NOT clear active Signal Trace highlight");
    canvas->StepSmokeKeyPress(Qt::Key_H,
                              Qt::ControlModifier | Qt::ShiftModifier);
    require(!canvas->trace_mode_active(),
            "Ctrl+Shift+H must clear Signal Trace highlight");

    // LookUnderMask (Ctrl+U) & Ctrl+[/] view history navigation
    canvas->LoadTopology(0);
    const localroute::Id mask_sub =
        canvas->AddBlockFromTemplate(subsystem, QPointF(0.0, 0.0));
    canvas->mutable_canvas_model().EnsureBlock(mask_sub, "Sub").has_mask = true;
    require(!canvas->EnterSubsystem(mask_sub, false),
            "normal enter on masked subsystem must not bypass mask");
    require(canvas->LookUnderMask(mask_sub) &&
                canvas->hierarchy_breadcrumb().contains(QStringLiteral("Sub")),
            "LookUnderMask must enter masked subsystem");
    require(canvas->NavigateHistoryBack() &&
                !canvas->hierarchy_breadcrumb().contains(QStringLiteral("Sub")),
            "Ctrl+[ history back must return to parent page");
    require(canvas->NavigateHistoryForward() &&
                canvas->hierarchy_breadcrumb().contains(QStringLiteral("Sub")),
            "Ctrl+] history forward must return to subsystem page");

    // NarrowBar 5px geometry + HideAutomaticName behavior
    canvas->LoadTopology(0);
    BlockTemplate mux_tmpl = basic;
    mux_tmpl.name = QStringLiteral("Mux");
    mux_tmpl.block_name = mux_tmpl.name;
    mux_tmpl.shape = BlockShape::kNarrowBar;
    mux_tmpl.width = 5.0;
    mux_tmpl.height = 60.0;
    mux_tmpl.left_pins = 2;
    mux_tmpl.right_pins = 1;
    const localroute::Id mux_id =
        canvas->AddBlockFromTemplate(mux_tmpl, QPointF(0.0, 0.0));
    const localroute::Rect mux_rect = canvas->router_view().block(mux_id).rect;
    const localroute::Id std_id =
        canvas->AddBlockFromTemplate(basic, QPointF(160.0, 0.0));
    const localroute::Id goto_id = [&]() {
      BlockTemplate gt = basic;
      gt.name = QStringLiteral("Goto");
      gt.block_name = gt.name;
      gt.shape = BlockShape::kGoto;
      return canvas->AddBlockFromTemplate(gt, QPointF(300.0, 0.0));
    }();
    require(std::abs((mux_rect.r - mux_rect.l) -
                     ThemeTokens::kMuxBarWorldWidthPx) < 1e-6,
            "kNarrowBar Mux must preserve 5px narrow world width");
    require(!canvas->canvas_model().BlockShouldShowName(std_id, false, false) &&
                canvas->canvas_model().BlockShouldShowName(std_id, true, false) &&
                canvas->canvas_model().BlockShouldShowName(goto_id, false, false),
            "HideAutomaticName must hide auto name until hover/select except semantic shapes");

    // Dangling red dashed signal: rigid orthogonal follow + select/delete/undo
    canvas->LoadTopology(0);
    const localroute::Id dg_blk =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    canvas->ResetLocalView();
    const localroute::Point dg_pin =
        canvas_geometry::PinPos(canvas->router_view().block(dg_blk), 200);
    canvas->StepSmokeMousePress(QPointF(dg_pin.x, dg_pin.y), Qt::LeftButton);
    canvas->StepSmokeMouseMove(QPointF(dg_pin.x + 140.0, dg_pin.y + 80.0));
    canvas->StepSmokeMouseRelease(QPointF(dg_pin.x + 140.0, dg_pin.y + 80.0),
                                  Qt::LeftButton);
    require(canvas->StepSmokeDanglingCount() == 1u,
            "dragging from output port to blank space must create dangling signal");
    canvas->StepSmokeDrag({dg_blk}, -50.0, 70.0);
    const auto& dg_moved_pts =
        canvas->canvas_model().dangling_signals().front().points;
    const localroute::Point dg_pin_after =
        canvas_geometry::PinPos(canvas->router_view().block(dg_blk), 200);
    require(std::abs(dg_moved_pts.front().x - dg_pin_after.x) < 1e-6 &&
                std::abs(dg_moved_pts.front().y - dg_pin_after.y) < 1e-6,
            "moved block must carry attached dangling signal anchor");
    for (std::size_t j = 1; j < dg_moved_pts.size(); ++j) {
      require(std::abs(dg_moved_pts[j].x - dg_moved_pts[j - 1].x) < 1e-6 ||
                  std::abs(dg_moved_pts[j].y - dg_moved_pts[j - 1].y) < 1e-6,
              "moving block must keep all dangling segments strictly orthogonal");
    }
    const std::size_t seg_idx = dg_moved_pts.size() >= 3 ? 2u : 1u;
    const QPointF dg_click(
        0.5 * (dg_moved_pts[seg_idx - 1].x + dg_moved_pts[seg_idx].x),
        0.5 * (dg_moved_pts[seg_idx - 1].y + dg_moved_pts[seg_idx].y));
    canvas->StepSmokeMousePress(dg_click, Qt::LeftButton);
    canvas->StepSmokeMouseRelease(dg_click, Qt::LeftButton);
    require(canvas->selected_dangling_count() == 1u,
            "clicking dangling dashed signal must select it");
    canvas->DeleteSelection();
    require(canvas->StepSmokeDanglingCount() == 0u &&
                canvas->selected_dangling_count() == 0u && canvas->Undo() &&
                canvas->StepSmokeDanglingCount() == 1u,
            "deleting selected dangling signal must remove it and undo");
    canvas->StepSmokeSelectBlocks({dg_blk});
    canvas->DeleteSelection();
    require(canvas->StepSmokeDanglingCount() == 0u && canvas->Undo() &&
                canvas->StepSmokeDanglingCount() == 1u,
            "deleting attached block must remove attached dangling signal and undo");

    // Batch 1 regression 1: Drop-on-Wire Undo + Redo symmetry.
    canvas->LoadTopology(0);
    const localroute::Id sp_a =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id sp_b =
        canvas->AddBlockFromTemplate(basic, QPointF(300.0, 0.0));
    const localroute::Id sp_orig = canvas->AddWire(sp_a, 200, sp_b, 100);
    const localroute::Id sp_mid =
        canvas->AddBlockFromTemplate(basic, QPointF(150.0, 120.0));
    canvas->ResetLocalView();
    canvas->StepSmokeMousePress(QPointF(150.0, 120.0), Qt::LeftButton);
    canvas->StepSmokeMouseMove(QPointF(150.0, 0.0));
    canvas->StepSmokeMouseRelease(QPointF(150.0, 0.0), Qt::LeftButton);
    require(canvas->conn_count() == 2u &&
                canvas->router_view().all_conns().count(sp_orig) == 0u,
            "drop-on-wire must split original wire into two");
    require(canvas->Undo() && canvas->conn_count() == 1u &&
                canvas->router_view().all_conns().count(sp_orig) == 1u,
            "drop-on-wire undo must restore original single wire");
    require(canvas->Redo() && canvas->conn_count() == 2u &&
                canvas->router_view().all_conns().count(sp_orig) == 0u,
            "drop-on-wire redo must restore split wires");
    (void)sp_mid;

    // Batch 1 regression 2: Preconnect Undo + Redo symmetry.
    canvas->LoadTopology(0);
    const localroute::Id pc_a =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id pc_b =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 120.0));
    canvas->ResetLocalView();
    const localroute::Point pc_a_out =
        canvas_geometry::PinPos(canvas->router_view().block(pc_a), 200);
    const double pc_b_half_w =
        (canvas->router_view().block(pc_b).rect.r -
         canvas->router_view().block(pc_b).rect.l) *
        0.5;
    canvas->StepSmokeMousePress(QPointF(240.0, 120.0), Qt::LeftButton);
    canvas->StepSmokeMouseMove(
        QPointF(pc_a_out.x + pc_b_half_w + 4.0, pc_a_out.y));
    canvas->StepSmokeMouseRelease(
        QPointF(pc_a_out.x + pc_b_half_w + 4.0, pc_a_out.y), Qt::LeftButton);
    require(canvas->conn_count() == 1u,
            "preconnect release near compatible pin must connect wire");
    require(canvas->Undo() && canvas->conn_count() == 0u,
            "preconnect undo must remove added wire");
    require(canvas->Redo() && canvas->conn_count() == 1u,
            "preconnect redo must restore added wire");

    // Batch 1 regression 3: Ctrl+G CreateSubsystem no orphan dangling wires.
    canvas->LoadTopology(0);
    const localroute::Id sg_ext_in =
        canvas->AddBlockFromTemplate(basic, QPointF(-220.0, 0.0));
    const localroute::Id sg_in1 =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id sg_in2 =
        canvas->AddBlockFromTemplate(basic, QPointF(140.0, 0.0));
    const localroute::Id sg_ext_out =
        canvas->AddBlockFromTemplate(basic, QPointF(360.0, 0.0));
    (void)canvas->AddWire(sg_ext_in, 200, sg_in1, 100);
    (void)canvas->AddWire(sg_in1, 200, sg_in2, 100);
    (void)canvas->AddWire(sg_in2, 200, sg_ext_out, 100);
    canvas->StepSmokeSelectBlocks({sg_in1, sg_in2});
    canvas->CreateSubsystemFromSelection();
    require(canvas->block_count() == 3u && canvas->conn_count() == 2u &&
                canvas->StepSmokeDanglingCount() == 0u &&
                canvas->StepSmokeHealingCount() == 0u,
            "Ctrl+G CreateSubsystem must leave zero orphan dangling wires");
    const localroute::Id created_sub_id = canvas->reference_block_id();
    require(canvas->EnterSubsystem(created_sub_id) &&
                canvas->block_count() == 4u && canvas->conn_count() == 3u &&
                canvas->NavigateToParent(),
            "created subsystem must contain grouped blocks, boundary ports, and wires");
    require(canvas->Undo() && canvas->block_count() == 4u &&
                canvas->conn_count() == 3u &&
                !canvas->EnterSubsystem(created_sub_id),
            "Ctrl+G undo must restore inner blocks and remove child page");
    require(canvas->Redo() && canvas->block_count() == 3u &&
                canvas->conn_count() == 2u &&
                canvas->EnterSubsystem(created_sub_id) &&
                canvas->block_count() == 4u && canvas->NavigateToParent(),
            "Ctrl+G redo must restore subsystem and child page");

    // Batch 1 regression 4: Cross-page Undo isolation & click-connect safety.
    canvas->LoadTopology(0);
    const localroute::Id iso_sub =
        canvas->AddBlockFromTemplate(subsystem, QPointF(0.0, 0.0));
    const std::size_t parent_undo_before = canvas->undo_count();
    canvas->ResetLocalView();
    const localroute::Point iso_out =
        canvas_geometry::PinPos(canvas->router_view().block(iso_sub), 200);
    canvas->StepSmokeMousePress(QPointF(iso_out.x, iso_out.y), Qt::LeftButton);
    canvas->StepSmokeMouseRelease(QPointF(iso_out.x, iso_out.y), Qt::LeftButton);
    require(canvas->EnterSubsystem(iso_sub), "must enter subsystem");
    require(canvas->undo_count() == 0u && !canvas->Undo(),
            "child page undo stack must be isolated from parent page");
    const localroute::Id iso_child =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Point child_in =
        canvas_geometry::PinPos(canvas->router_view().block(iso_child), 100);
    canvas->StepSmokeMousePress(QPointF(child_in.x, child_in.y), Qt::LeftButton);
    canvas->StepSmokeMouseRelease(QPointF(child_in.x, child_in.y),
                                  Qt::LeftButton);
    require(canvas->NavigateToParent() &&
                canvas->undo_count() == parent_undo_before,
            "returning to parent must keep parent undo stack intact");

    // Batch 1 regression 5: Space pressed/released mid-drag never shows minimap or FitAll.
    canvas->LoadTopology(0);
    (void)canvas->AddBlockFromTemplate(basic, QPointF(-3000.0, 0.0));
    (void)canvas->AddBlockFromTemplate(basic, QPointF(3000.0, 0.0));
    const localroute::Id drag_sp_blk =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    canvas->ResetLocalView();
    for (int i = 0; i < 4; ++i) {
      canvas->StepSmokeWheel(anchor, 120);
    }
    const double zoom_during_drag = canvas->zoom();
    canvas->StepSmokeMousePress(QPointF(0.0, 0.0), Qt::LeftButton);
    canvas->StepSmokeMouseMove(QPointF(20.0, 10.0));
    canvas->StepSmokeKeyPress(Qt::Key_Space);
    QEventLoop drag_space_loop;
    QTimer::singleShot(300, &drag_space_loop, &QEventLoop::quit);
    drag_space_loop.exec();
    require(!canvas->minimap_visible(),
            "holding Space mid-drag must NOT show minimap");
    canvas->StepSmokeKeyRelease(Qt::Key_Space);
    require(std::abs(canvas->zoom() - zoom_during_drag) < 1e-6,
            "releasing Space mid-drag must NOT trigger FitAll()");
    canvas->StepSmokeMouseRelease(QPointF(20.0, 10.0), Qt::LeftButton);
    (void)drag_sp_blk;

    // Batch 2 & 3 regression 1: Area move (+Undo/Redo), Alt+drag, Ctrl+drag.
    canvas->LoadTopology(0);
    const localroute::Id area_blk =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    canvas->StepSmokeSelectBlocks({area_blk});
    canvas->CreateAreaFromSelection();
    require(canvas->StepSmokeAreaCount() == 1u &&
                !canvas->canvas_model().annotations().empty(),
            "CreateAreaFromSelection must add one Area annotation");
    canvas->ResetLocalView();
    const localroute::Rect area_r0 =
        canvas->canvas_model().annotations().front().rect;
    const localroute::Rect blk_r0 = canvas->router_view().block(area_blk).rect;
    const QPointF grip0(area_r0.l + 10.0, area_r0.t + 10.0);
    canvas->StepSmokeMousePress(grip0, Qt::LeftButton);
    canvas->StepSmokeMouseMove(grip0 + QPointF(50.0, 30.0));
    canvas->StepSmokeMouseRelease(grip0 + QPointF(50.0, 30.0), Qt::LeftButton);
    const localroute::Rect area_r1 =
        canvas->canvas_model().annotations().front().rect;
    const localroute::Rect blk_r1 = canvas->router_view().block(area_blk).rect;
    require(std::abs((area_r1.l - area_r0.l) - 50.0) < 1e-6 &&
                std::abs((blk_r1.l - blk_r0.l) - 50.0) < 1e-6 &&
                std::abs((blk_r1.t - blk_r0.t) - 30.0) < 1e-6,
            "Area drag must move both Area and contained block");
    require(canvas->Undo() &&
                std::abs(canvas->canvas_model().annotations().front().rect.l -
                         area_r0.l) < 1e-6 &&
                std::abs(canvas->router_view().block(area_blk).rect.l -
                         blk_r0.l) < 1e-6,
            "Area drag Undo must restore Area and contained block");
    require(canvas->Redo() &&
                std::abs(canvas->canvas_model().annotations().front().rect.l -
                         area_r1.l) < 1e-6 &&
                std::abs(canvas->router_view().block(area_blk).rect.l -
                         blk_r1.l) < 1e-6,
            "Area drag Redo must move Area and contained block");

    const QPointF grip1(area_r1.l + 10.0, area_r1.t + 10.0);
    canvas->StepSmokeMousePress(grip1, Qt::LeftButton, Qt::AltModifier);
    canvas->StepSmokeMouseMove(grip1 + QPointF(40.0, 20.0), Qt::AltModifier);
    canvas->StepSmokeMouseRelease(grip1 + QPointF(40.0, 20.0), Qt::LeftButton,
                                  Qt::AltModifier);
    const localroute::Rect area_alt =
        canvas->canvas_model().annotations().front().rect;
    const localroute::Rect blk_alt = canvas->router_view().block(area_blk).rect;
    require(std::abs((area_alt.l - area_r1.l) - 40.0) < 1e-6 &&
                std::abs(blk_alt.l - blk_r1.l) < 1e-6,
            "Alt+drag Area must move Area without moving contained block");
    require(canvas->Undo(), "Alt+drag Area Undo must succeed");

    canvas->StepSmokeMousePress(grip1, Qt::LeftButton, Qt::ControlModifier);
    canvas->StepSmokeMouseMove(grip1 + QPointF(60.0, 40.0),
                               Qt::ControlModifier);
    canvas->StepSmokeMouseRelease(grip1 + QPointF(60.0, 40.0), Qt::LeftButton,
                                  Qt::ControlModifier);
    require(canvas->StepSmokeAreaCount() == 2u && canvas->block_count() == 2u,
            "Ctrl+drag Area must duplicate Area and contained block");
    require(canvas->Undo() && canvas->StepSmokeAreaCount() == 1u &&
                canvas->block_count() == 1u,
            "Ctrl+drag Area Undo must restore original counts");

    // Batch 2 & 3 regression 2: Single-input wire guard vs physical multi-conn.
    canvas->LoadTopology(0);
    const localroute::Id w_a =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Id w_b =
        canvas->AddBlockFromTemplate(basic, QPointF(240.0, 0.0));
    const localroute::Id w_c =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 140.0));
    canvas->ResetLocalView();
    auto pin_world = [&](localroute::Id bid, localroute::Id pid) {
      const localroute::Point pt =
          canvas_geometry::PinPos(canvas->router_view().block(bid), pid);
      return QPointF(pt.x, pt.y);
    };
    canvas->StepSmokeMousePress(pin_world(w_a, 200), Qt::LeftButton);
    canvas->StepSmokeMouseMove(pin_world(w_b, 100));
    canvas->StepSmokeMouseRelease(pin_world(w_b, 100), Qt::LeftButton);
    require(canvas->conn_count() == 1u, "first signal wire must succeed");
    canvas->StepSmokeMousePress(pin_world(w_c, 200), Qt::LeftButton);
    canvas->StepSmokeMouseMove(pin_world(w_b, 100));
    canvas->StepSmokeMouseRelease(pin_world(w_b, 100), Qt::LeftButton);
    require(canvas->conn_count() == 1u,
            "duplicate connection into occupied scalar input pin must be blocked");

    BlockTemplate elec_tmpl = basic;
    elec_tmpl.domain = PhysicalDomain::kElectrical;
    const localroute::Id e1 =
        canvas->AddBlockFromTemplate(elec_tmpl, QPointF(0.0, 280.0));
    const localroute::Id e2 =
        canvas->AddBlockFromTemplate(elec_tmpl, QPointF(240.0, 280.0));
    const localroute::Id e3 =
        canvas->AddBlockFromTemplate(elec_tmpl, QPointF(0.0, 420.0));
    canvas->StepSmokeMousePress(pin_world(e1, 200), Qt::LeftButton);
    canvas->StepSmokeMouseMove(pin_world(e2, 100));
    canvas->StepSmokeMouseRelease(pin_world(e2, 100), Qt::LeftButton);
    canvas->StepSmokeMousePress(pin_world(e3, 200), Qt::LeftButton);
    canvas->StepSmokeMouseMove(pin_world(e2, 100));
    canvas->StepSmokeMouseRelease(pin_world(e2, 100), Qt::LeftButton);
    require(canvas->conn_count() == 3u,
            "physical conserving port must allow multiple conserving connections");

    // Batch 2 & 3 regression 3: Non-destructive compilation visual preview.
    CanvasSignalState* test_sig = canvas->mutable_canvas_model().FindSignal(1);
    require(test_sig != nullptr, "signal 1 must exist for preview test");
    test_sig->domain = PhysicalDomain::kMechanical;
    test_sig->logged = true;
    test_sig->sample_time = "0.05";
    canvas->SetCompilationVisualPreviewEnabled(true);
    canvas->SetCompilationVisualPreviewEnabled(false);
    require(test_sig->domain == PhysicalDomain::kMechanical &&
                test_sig->logged && test_sig->sample_time == "0.05" &&
                !test_sig->compiler_preview_state,
            "compilation preview off must restore user signal fields intact");

    // Batch 2 & 3 regression 4: Shortcuts ('?', 'Ctrl+.', 'Space+0').
    const bool collapsed_before = canvas->hints_panel_collapsed();
    canvas->StepSmokeKeyPress(Qt::Key_Question);
    require(canvas->hints_panel_collapsed() != collapsed_before,
            "'?' must toggle Hints Panel collapsed state");
    canvas->StepSmokeKeyPress(Qt::Key_Question);
    require(canvas->hints_panel_collapsed() == collapsed_before,
            "second '?' must restore Hints Panel collapsed state");

    canvas->StepSmokeKeyPress(Qt::Key_Period, Qt::ControlModifier);
    QApplication::processEvents();
    require(canvas->has_inline_editor(),
            "single Ctrl+. must open Quick Insert");
    QWidget* focus_w = QApplication::focusWidget();
    QKeyEvent esc_ev(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QApplication::sendEvent(focus_w ? focus_w : canvas, &esc_ev);
    QApplication::processEvents();
    require(!canvas->has_inline_editor(),
            "Escape must close Quick Insert opened by Ctrl+.");

    canvas->ResetLocalView();
    for (int i = 0; i < 3; ++i) {
      canvas->StepSmokeWheel(anchor, 120);
    }
    require(canvas->zoom() > 1.05, "wheel zoom-in precondition must raise zoom");
    const QPointF vp_center_px(canvas->width() * 0.5, canvas->height() * 0.5);
    const QPointF center_before_0 =
        canvas->StepSmokeScreenToWorld(vp_center_px);
    canvas->StepSmokeKeyPress(Qt::Key_Space);
    canvas->StepSmokeKeyPress(Qt::Key_0);
    canvas->StepSmokeKeyRelease(Qt::Key_Space);
    const QPointF center_after_0 = canvas->StepSmokeScreenToWorld(vp_center_px);
    require(std::abs(canvas->zoom() - 1.0) < 1e-6 &&
                std::abs(center_after_0.x() - center_before_0.x()) < 1e-3 &&
                std::abs(center_after_0.y() - center_before_0.y()) < 1e-3,
            "Space+0 must reset zoom to 100% while preserving viewport center");

    // Batch 2 & 3 regression 5: NamePlacement flip_name + arrow nudge mergeWith().
    canvas->LoadTopology(0);
    const localroute::Id nb =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    canvas->ResetLocalView();
    canvas->StepSmokeSelectBlocks({nb});
    const CanvasBlockState* nb_state = canvas->canvas_model().FindBlock(nb);
    require(nb_state && nb_state->name_placement == NamePlacement::kBelow,
            "default block name_placement must be kBelow");
    canvas->StepSmokeActionBarCommand(QStringLiteral("flip_name"));
    require(canvas->canvas_model().FindBlock(nb)->name_placement ==
                NamePlacement::kAbove,
            "flip_name must toggle kBelow -> kAbove");
    require(canvas->Undo() &&
                canvas->canvas_model().FindBlock(nb)->name_placement ==
                    NamePlacement::kBelow,
            "flip_name Undo must restore kBelow");
    require(canvas->Redo() &&
                canvas->canvas_model().FindBlock(nb)->name_placement ==
                    NamePlacement::kAbove,
            "flip_name Redo must reapply kAbove");
    canvas->mutable_canvas_model().FindBlock(nb)->name_placement =
        NamePlacement::kLeft;
    canvas->StepSmokeActionBarCommand(QStringLiteral("flip_name"));
    require(canvas->canvas_model().FindBlock(nb)->name_placement ==
                NamePlacement::kRight,
            "flip_name must toggle kLeft -> kRight");

    const double nudge_x0 = canvas->router_view().block(nb).rect.l;
    const std::size_t undo_before_nudge = canvas->undo_count();
    canvas->StepSmokeKeyPress(Qt::Key_Right);
    canvas->StepSmokeKeyPress(Qt::Key_Right);
    require(canvas->router_view().block(nb).rect.l > nudge_x0 + 1.0,
            "arrow nudge must move selected block");
    require(canvas->undo_count() == undo_before_nudge + 1u,
            "consecutive arrow nudges must merge via QUndoCommand::mergeWith");
    require(canvas->Undo() &&
                std::abs(canvas->router_view().block(nb).rect.l - nudge_x0) <
                    1e-6,
            "single Undo of merged nudges must restore original X");

    canvas->LoadTopology(0);
    for (int i = 0; i < 105; ++i) {
      (void)canvas->AddBlockFromTemplate(
          basic, QPointF(static_cast<double>(i * 90), 0.0));
    }
    require(canvas->undo_count() == 101u,
            "undo history must cap at 101 commands");

    // Stage 0 P0 regression 1: Hover block name priority & dwell timer.
    {
      canvas->LoadTopology(0);
      const localroute::Id h_blk =
          canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
      CanvasBlockState* h_vis = canvas->mutable_canvas_model().FindBlock(h_blk);
      require(h_vis != nullptr, "hover regression block missing");
      h_vis->force_hide_name = true;
      require(!canvas->canvas_model().BlockShouldShowName(h_blk, false, false),
              "force_hide_name must hide non-hovered block name");
      require(canvas->canvas_model().BlockShouldShowName(h_blk, true, false),
              "hovered must override force_hide_name");
      require(
          !canvas->canvas_model().BlockShouldShowName(h_blk, false, true),
          "selected without hover must stay hidden when force_hide_name=true");

      canvas->ResetLocalView();
      InteractionConfig ic = canvas->interaction_config();
      ic.block_name_hover_delay_ms = 200;
      canvas->ApplyInteractionConfig(ic);
      canvas->StepSmokeMouseMove(QPointF(0.0, 0.0));
      require(canvas->hover_name_revealed_block_id() == 0,
              "hover name must wait for dwell timer before revealing");
      canvas->StepSmokeTriggerHoverNameTimeout();
      require(canvas->hover_name_revealed_block_id() == h_blk,
              "hover name dwell timeout must reveal hovered block id");
      QPixmap hover_pm(canvas->size());
      canvas->render(&hover_pm);
    }

    // Stage 0 P0 regression 2: 5x5 hard block size clamp across all paths.
    {
      canvas->LoadTopology(0);
      BlockTemplate tiny = basic;
      tiny.width = 1.0;
      tiny.height = 2.0;
      tiny.left_pins = 0;
      tiny.right_pins = 0;
      const localroute::Id tiny_id =
          canvas->AddBlockFromTemplate(tiny, QPointF(0.0, 0.0));
      const localroute::Rect tiny_r = canvas->router_view().block(tiny_id).rect;
      require((tiny_r.r - tiny_r.l) >= 5.0 - 1e-9 &&
                  (tiny_r.b - tiny_r.t) >= 5.0 - 1e-9,
              "AddBlockFromTemplate must enforce >= 5x5 px floor");

      canvas->ResetLocalView();
      // Resize handle on bottom-right corner toward center (zero size attempt).
      const QPointF br(tiny_r.r, tiny_r.b);
      canvas->StepSmokeMousePress(br, Qt::LeftButton);
      canvas->StepSmokeMouseMove(QPointF(-50.0, -50.0));
      canvas->StepSmokeMouseRelease(QPointF(-50.0, -50.0), Qt::LeftButton);
      const localroute::Rect resized_r =
          canvas->router_view().block(tiny_id).rect;
      require((resized_r.r - resized_r.l) >= 5.0 - 1e-9 &&
                  (resized_r.b - resized_r.t) >= 5.0 - 1e-9,
              "UpdateBlockResize must never shrink block below 5x5 px");
    }

    // Stage 0 P0 regression 3: Classic theme shadow guard & low-zoom shadow LOD.
    {
      canvas->LoadTopology(0);
      (void)canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
      canvas->ResetLocalView();
      QPixmap pm(canvas->size());
      canvas->SetModernThemeEnabled(false);
      require(!canvas->modern_theme_enabled(),
              "SetModernThemeEnabled(false) must disable modern theme");
      canvas->render(&pm);
      canvas->SetModernThemeEnabled(true);
      require(canvas->modern_theme_enabled(),
              "SetModernThemeEnabled(true) must re-enable modern theme");
      for (int i = 0; i < 12; ++i) {
        canvas->StepSmokeWheel(anchor, -120);
      }
      require(canvas->zoom() < canvas->theme_config().shadow_lod_min_zoom,
              "zoom out precondition must fall below shadow_lod_min_zoom");
      canvas->render(&pm);
      const std::uint64_t ver_before = canvas->content_preview_version();
      canvas->InvalidateOffscreenCaches();
      require(canvas->content_preview_version() == ver_before + 1,
              "InvalidateOffscreenCaches must increment content_preview_version");
    }

    // Stage 0 P0 regression 4: Live JSON hot-reload binds to CanvasWidget.
    {
      QTemporaryDir cfg_dir;
      require(cfg_dir.isValid(), "QTemporaryDir for UI hot-reload must be valid");
      canvas::core::ConfigService svc;
      require(svc.SaveThemeFile(
                  cfg_dir.filePath(QStringLiteral("CanvasThemeConfig.json"))),
              "initial UI theme JSON write failed");
      require(svc.SaveInteractionFile(
                  cfg_dir.filePath(QStringLiteral("InteractionConfig.json"))),
              "initial UI interaction JSON write failed");
      require(svc.LoadFromDirectory(cfg_dir.path()),
              "UI LoadFromDirectory failed");
      svc.EnableHotReload(true);
      canvas->BindConfigService(&svc);

      const QString theme_json_path =
          cfg_dir.filePath(QStringLiteral("CanvasThemeConfig.json"));
      const QByteArray updated_theme_json =
          "{\n"
          "  \"modern_theme_enabled\": false,\n"
          "  \"colors\": {\n"
          "    \"canvas_background\": \"#FFF0F4F8\",\n"
          "    \"selection\": \"#FF112233\"\n"
          "  }\n"
          "}\n";
      bool committed = false;
      for (int attempt = 0; attempt < 5 && !committed; ++attempt) {
        if (attempt > 0) {
          std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
        QSaveFile sf(theme_json_path);
        require(sf.open(QIODevice::WriteOnly), "UI QSaveFile open failed");
        sf.write(updated_theme_json);
        committed = sf.commit();
      }
      require(committed, "UI QSaveFile commit failed");

      const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::milliseconds(1000);
      while (canvas->theme_config().canvas_background != 0xFFF0F4F8 &&
             std::chrono::steady_clock::now() < deadline) {
        QApplication::processEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      require(canvas->theme_config().canvas_background == 0xFFF0F4F8 &&
                  canvas->theme_config().selection == 0xFF112233 &&
                  !canvas->modern_theme_enabled(),
              "CanvasWidget must reflect live JSON hot-reload updates");
      canvas->BindConfigService(nullptr);
      ThemeConfig reset_theme;
      canvas->ApplyThemeConfig(reset_theme);
    }

    // Stage 0 P0 regression 5: edit_key_parameter_on_add toggle on Quick Insert.
    {
      canvas->LoadTopology(0);
      canvas->ResetLocalView();
      QuickInsertPopup* qi =
          canvas->findChild<QuickInsertPopup*>();
      require(qi != nullptr, "QuickInsertPopup child missing");

      BlockTemplate param_tmpl = basic;
      param_tmpl.name = QStringLiteral("Gain");
      param_tmpl.block_name = QStringLiteral("Gain");
      param_tmpl.shape = BlockShape::kGainTriangle;
      param_tmpl.main_parameter = QStringLiteral("2.5");

      InteractionConfig no_edit = canvas->interaction_config();
      no_edit.edit_key_parameter_on_add = false;
      canvas->ApplyInteractionConfig(no_edit);
      emit qi->BlockChosen(param_tmpl);
      QApplication::processEvents();
      require(!canvas->has_inline_editor(),
              "edit_key_parameter_on_add=false must suppress add inline editor");

      InteractionConfig auto_edit = no_edit;
      auto_edit.edit_key_parameter_on_add = true;
      canvas->ApplyInteractionConfig(auto_edit);
      emit qi->BlockChosen(param_tmpl);
      QApplication::processEvents();
      require(canvas->has_inline_editor(),
              "edit_key_parameter_on_add=true must open inline parameter editor");
      canvas->StepSmokeKeyPress(Qt::Key_Escape);
    }

    // Stage 2A regression 6: Minimal-disturbance drag isolation,
    // Ctrl+Shift+R rotation, Space+Arrow, and arrow nudge isolation.
    {
      canvas->LoadTopology(0);
      BlockTemplate pa3 = basic;
      pa3.left_pins = 2;
      pa3.right_pins = 1;
      pa3.width = 90.0;
      pa3.height = 60.0;
      const localroute::Id p0 =
          canvas->AddBlockFromTemplate(pa3, QPointF(0.0, 0.0));
      const localroute::Id p1 =
          canvas->AddBlockFromTemplate(basic, QPointF(200.0, 0.0));
      const localroute::Id p2 =
          canvas->AddBlockFromTemplate(basic, QPointF(400.0, 0.0));
      canvas->AddWire(p0, 200, p1, 100);
      canvas->AddWire(p1, 200, p2, 100);
      canvas->FitAll();
      canvas->repaint();
      QApplication::processEvents();

      const double p0_y0 = canvas->router_view().block(p0).rect.t;
      const double p1_y0 = canvas->router_view().block(p1).rect.t;
      const double p2_y0 = canvas->router_view().block(p2).rect.t;
      const localroute::Rect p0_r = canvas->router_view().block(p0).rect;
      const QPointF p0_center((p0_r.l + p0_r.r) * 0.5, (p0_r.t + p0_r.b) * 0.5);
      canvas->StepSmokeSelectBlocks({p0});
      canvas->StepSmokeMousePress(p0_center, Qt::LeftButton);
      canvas->StepSmokeMouseMove(QPointF(p0_center.x(), p0_center.y() + 35.0));
      canvas->StepSmokeMouseRelease(QPointF(p0_center.x(), p0_center.y() + 35.0),
                                    Qt::LeftButton);
      const double p0_y1 = canvas->router_view().block(p0).rect.t;
      const double p1_y1 = canvas->router_view().block(p1).rect.t;
      const double p2_y1 = canvas->router_view().block(p2).rect.t;
      require(std::abs((p0_y1 - p0_y0) - 35.0) < 2.5 &&
                  std::abs(p1_y1 - p1_y0) < 1e-6 &&
                  std::abs(p2_y1 - p2_y0) < 1e-6,
              "Minimal-disturbance drag must move only p0 without shifting p1 or p2");

      // Arrow nudge moves ONLY selected p0.
      canvas->StepSmokeKeyPress(Qt::Key_Down);
      require(std::abs(canvas->router_view().block(p1).rect.t - p1_y1) < 1e-6 &&
                  std::abs(canvas->router_view().block(p2).rect.t - p2_y1) < 1e-6,
              "Arrow nudge must not move downstream peers");

      // Space+Arrow pans viewport without zooming.
      const QPointF pan0 = canvas->pan_offset();
      canvas->StepSmokeKeyPress(Qt::Key_Space);
      canvas->StepSmokeKeyPress(Qt::Key_Right);
      canvas->StepSmokeKeyRelease(Qt::Key_Space);
      require(std::abs(canvas->pan_offset().x() - pan0.x()) > 1.0,
              "Space+Arrow must pan viewport");

      // Ctrl+Shift+R rotates CCW + Undo restores.
      const localroute::Rect r_before = canvas->router_view().block(p0).rect;
      canvas->StepSmokeKeyPress(Qt::Key_R,
                                Qt::ControlModifier | Qt::ShiftModifier);
      require(std::abs((canvas->router_view().block(p0).rect.r -
                        canvas->router_view().block(p0).rect.l) -
                       (r_before.b - r_before.t)) < 1e-6 &&
                  canvas->Undo() &&
                  std::abs((canvas->router_view().block(p0).rect.r -
                            canvas->router_view().block(p0).rect.l) -
                           (r_before.r - r_before.l)) < 1e-6,
              "Ctrl+Shift+R must rotate CCW with Undo support");
    }

    // Stage 2B regressions:
    // 1) Inline parameter editing (#fffbe6 uncommitted tint, '= 12' preview,
    //    single-click already-selected face edit, FitSelectedBlocksToContent).
    {
      canvas->LoadTopology(0);
      BlockTemplate gain = basic;
      gain.name = QStringLiteral("Gain");
      gain.block_name = gain.name;
      gain.type_id = QStringLiteral("builtin.math.gain");
      gain.shape = BlockShape::kGainTriangle;
      gain.kind = BlockKind::kGain;
      gain.main_parameter = "2";
      gain.width = 48.0;
      gain.height = 44.0;
      const localroute::Id gid =
          canvas->AddBlockFromTemplate(gain, QPointF(0.0, 0.0));
      canvas->SetWorkspaceVariable("K_p", 4.0);
      canvas->FitAll();
      canvas->StepSmokeSelectBlocks({gid});
      require(!canvas->has_inline_editor(),
              "Programmatic selection must not auto-open inline editor");

      // Single-click already single-selected Gain opens face inline editor.
      canvas->StepSmokeMousePress(QPointF(0.0, 0.0), Qt::LeftButton);
      canvas->StepSmokeMouseRelease(QPointF(0.0, 0.0), Qt::LeftButton);
      require(canvas->has_inline_editor() && canvas->inline_line_edit() != nullptr,
              "Single click on already-selected inline block must open editor");

      canvas->inline_line_edit()->setText(QStringLiteral("K_p * 3"));
      QApplication::processEvents();
      require(canvas->inline_line_edit()->styleSheet().contains(
                  QStringLiteral("#fffbe6")) &&
                  canvas->inline_eval_preview() != nullptr &&
                  canvas->inline_eval_preview()->isVisible() &&
                  canvas->inline_eval_preview()->text() ==
                      QStringLiteral("= 12"),
              "Inline editor must tint #fffbe6 and evaluate '= 12'");

      QKeyEvent commit_key(QEvent::KeyPress, Qt::Key_Return, Qt::NoModifier);
      QApplication::sendEvent(canvas->inline_line_edit(), &commit_key);
      QApplication::processEvents();
      const CanvasBlockState* gvis = canvas->canvas_model().FindBlock(gid);
      require(gvis && gvis->main_parameter == "K_p * 3",
              "Enter must commit inline expression parameter");

      // FitSelectedBlocksToContent expands narrow block to fit long value.
      canvas->inline_line_edit();
      canvas->mutable_canvas_model().EnsureBlock(gid, "Gain").main_parameter =
          "1234567890 * 9876543210";
      const localroute::Rect before_fit = canvas->router_view().block(gid).rect;
      canvas->StepSmokeSelectBlocks({gid});
      canvas->FitSelectedBlocksToContent();
      const localroute::Rect after_fit = canvas->router_view().block(gid).rect;
      require((after_fit.r - after_fit.l) > (before_fit.r - before_fit.l) + 5.0 &&
                  canvas->Undo() &&
                  std::abs((canvas->router_view().block(gid).rect.r -
                            canvas->router_view().block(gid).rect.l) -
                           (before_fit.r - before_fit.l)) < 1e-6,
              "FitSelectedBlocksToContent must widen block with Undo support");
    }

    // 2) Empty canvas double-click Quick Insert puts Create Annotation first
    //    and populates side-by-side details pane.
    {
      canvas->LoadTopology(0);
      canvas->ResetLocalView();
      const std::size_t ann_before = canvas->canvas_model().annotations().size();
      canvas->StepSmokeDoubleClick(QPointF(120.0, 80.0));
      QApplication::processEvents();
      QuickInsertPopup* qi = canvas->quick_insert_popup();
      require(qi && qi->isVisible() && qi->list_widget()->count() > 0 &&
                  qi->list_widget()->item(0)->text() ==
                      QStringLiteral("Create Annotation") &&
                  !qi->details_title_label()->text().isEmpty() &&
                  !qi->details_path_label()->text().isEmpty() &&
                  !qi->details_body_label()->text().isEmpty(),
              "Empty double-click Quick Insert must preselect Create Annotation and show details pane");
      QKeyEvent ret_ev(QEvent::KeyPress, Qt::Key_Return, Qt::NoModifier);
      QApplication::sendEvent(qi->search_edit(), &ret_ev);
      QApplication::processEvents();
      require(canvas->canvas_model().annotations().size() == ann_before + 1,
              "Pressing Enter on empty double-click Quick Insert must create Annotation");
      canvas->StepSmokeKeyPress(Qt::Key_Escape);
    }

    // 3) Empty marquee action bar (kEmptyMarquee) creates Area with Undo.
    {
      canvas->LoadTopology(0);
      canvas->ResetLocalView();
      const std::size_t area_before = canvas->StepSmokeAreaCount();
      canvas->StepSmokeMousePress(QPointF(-80.0, -60.0), Qt::LeftButton);
      canvas->StepSmokeMouseMove(QPointF(80.0, 60.0));
      canvas->StepSmokeMouseRelease(QPointF(80.0, 60.0), Qt::LeftButton);
      QApplication::processEvents();
      require(canvas->action_bar() && canvas->action_bar()->isVisible(),
              "Empty marquee must display kEmptyMarquee FloatingActionBar");
      canvas->StepSmokeActionBarCommand(
          QStringLiteral("create_area_from_marquee"));
      require(canvas->StepSmokeAreaCount() == area_before + 1 &&
                  canvas->Undo() &&
                  canvas->StepSmokeAreaCount() == area_before,
              "kEmptyMarquee Area creation must be undoable");
    }

    // 4) Goto -> From tear-off + Related viewport jump.
    {
      canvas->LoadTopology(0);
      BlockTemplate goto_tmpl = basic;
      goto_tmpl.name = QStringLiteral("Goto");
      goto_tmpl.block_name = goto_tmpl.name;
      goto_tmpl.type_id = QStringLiteral("builtin.routing.goto");
      goto_tmpl.shape = BlockShape::kGoto;
      goto_tmpl.kind = BlockKind::kGoto;
      goto_tmpl.left_pins = 1;
      goto_tmpl.right_pins = 0;
      goto_tmpl.main_parameter = "sig_bus";
      const localroute::Id goto_id =
          canvas->AddBlockFromTemplate(goto_tmpl, QPointF(0.0, 0.0));
      const localroute::Id from_id =
          canvas->CreatePairedFromForGoto(goto_id, QPointF(1800.0, 0.0));
      require(from_id != 0 && canvas->canvas_model().FindBlock(from_id) &&
                  canvas->canvas_model().FindBlock(from_id)->shape ==
                      BlockShape::kFrom &&
                  canvas->canvas_model().FindBlock(from_id)->tag == "sig_bus",
              "CreatePairedFromForGoto must create matching From block");

      canvas->StepSmokeSelectBlocks({goto_id});
      canvas->ResetLocalView();
      const QPointF pan_before_rel = canvas->pan_offset();
      canvas->StepSmokeActionBarCommand(QStringLiteral("related_blocks"));
      const QPointF world_center_after = canvas->StepSmokeScreenToWorld(
          QPointF(canvas->width() * 0.5, canvas->height() * 0.5));
      require(std::abs(canvas->pan_offset().x() - pan_before_rel.x()) > 100.0 &&
                  std::abs(world_center_after.x() - 1800.0) < 25.0 &&
                  canvas->selected_blocks().count(from_id) == 1u,
              "Related action must select matching From and jump viewport");
    }

    // 5) Bus Selector picker adds labeled right pin with Undo/Redo.
    {
      canvas->LoadTopology(0);
      BlockTemplate bsel = basic;
      bsel.name = QStringLiteral("Bus Selector");
      bsel.block_name = bsel.name;
      bsel.shape = BlockShape::kNarrowBar;
      bsel.kind = BlockKind::kBusSelector;
      bsel.left_pins = 1;
      bsel.right_pins = 1;
      bsel.width = 16.0;
      bsel.height = 48.0;
      const localroute::Id bsid =
          canvas->AddBlockFromTemplate(bsel, QPointF(0.0, 0.0));
      canvas->AddBusSelectorOutputPin(bsid, QStringLiteral("velocity"));
      const std::size_t pins_after_add =
          canvas->router_view().block(bsid).pins.size();
      const CanvasBlockState* bs_vis = canvas->canvas_model().FindBlock(bsid);
      require(pins_after_add == 3 && bs_vis && bs_vis->port_labels.size() == 1 &&
                  bs_vis->port_labels[0].element_name == "velocity" &&
                  canvas->Undo() &&
                  canvas->router_view().block(bsid).pins.size() == 2 &&
                  canvas->Redo() &&
                  canvas->router_view().block(bsid).pins.size() == 3,
              "AddBusSelectorOutputPin must append labeled output pin with Undo/Redo");
    }

    // 6) Palette drag-zoom onto target block frames the block.
    {
      canvas->LoadTopology(0);
      const localroute::Id target_id =
          canvas->AddBlockFromTemplate(basic, QPointF(600.0, -300.0));
      canvas->ResetLocalView();
      QMimeData zoom_mime;
      zoom_mime.setData(QByteArrayLiteral("application/x-localroute-zoom-tool"),
                        QByteArrayLiteral("zoom"));
      const localroute::Rect tr = canvas->router_view().block(target_id).rect;
      const QPointF tcenter((tr.l + tr.r) * 0.5, (tr.t + tr.b) * 0.5);
      const bool drop_ok = canvas->StepSmokeDropMime(tcenter, &zoom_mime);
      const QPointF framed_center = canvas->StepSmokeScreenToWorld(
          QPointF(canvas->width() * 0.5, canvas->height() * 0.5));
      require(
          drop_ok &&
              std::hypot(framed_center.x() - 600.0,
                         framed_center.y() + 300.0) < 3.0 &&
              canvas->zoom() > 1.5,
          (std::string("Palette zoom drop on block failed: accepted=") +
           std::to_string(drop_ok ? 1 : 0) +
           " zoom=" + std::to_string(canvas->zoom()) +
           " center=(" + std::to_string(framed_center.x()) + "," +
           std::to_string(framed_center.y()) + ")")
              .c_str());
    }

    // Stage 3 regressions:
    // 1) Real ModelBrowserWidget distinct from LibraryWidget, ToggleModelBrowserRequested
    //    toggles ModelBrowserDock, tree opens current/tab/window.
    {
      canvas->LoadTopology(0);
      BlockTemplate sub_tmpl = basic;
      sub_tmpl.name = QStringLiteral("Subsystem");
      sub_tmpl.block_name = QStringLiteral("ControllerSub");
      sub_tmpl.shape = BlockShape::kSubsystem;
      sub_tmpl.kind = BlockKind::kSubsystem;
      sub_tmpl.width = 120.0;
      sub_tmpl.height = 72.0;
      const localroute::Id sid =
          canvas->AddBlockFromTemplate(sub_tmpl, QPointF(0.0, 0.0));
      QApplication::processEvents();
      require(win.model_browser() != nullptr &&
                  win.model_browser_dock() != win.library_dock() &&
                  win.model_browser()->tree_widget()->topLevelItemCount() == 1 &&
                  win.model_browser()
                          ->tree_widget()
                          ->topLevelItem(0)
                          ->childCount() >= 1,
              "ModelBrowserWidget must stay distinct and list subsystem hierarchy");

      const bool vis_before = win.model_browser_dock()->isVisible();
      emit canvas->ToggleModelBrowserRequested();
      QApplication::processEvents();
      require(win.model_browser_dock()->isVisible() != vis_before,
              "ToggleModelBrowserRequested must toggle model_browser_dock");
      emit canvas->ToggleModelBrowserRequested();

      const int tabs_before = win.tab_widget()->count();
      emit win.model_browser()->NavigateRequested(sid, 0, Qt::ControlModifier);
      QApplication::processEvents();
      require(win.tab_widget()->count() == tabs_before + 1,
              "Ctrl+Click in ModelBrowser must open subsystem in new tab");
      win.tab_widget()->setCurrentIndex(0);
      QApplication::processEvents();
    }

    // 2) Subsystem PortLabelMode + F2/Up/Down sequential port label edit + masked guard.
    {
      canvas->LoadTopology(0);
      BlockTemplate sub_tmpl = basic;
      sub_tmpl.name = QStringLiteral("Subsystem");
      sub_tmpl.block_name = QStringLiteral("PortSub");
      sub_tmpl.shape = BlockShape::kSubsystem;
      sub_tmpl.kind = BlockKind::kSubsystem;
      sub_tmpl.left_pins = 1;
      sub_tmpl.right_pins = 1;
      const localroute::Id sid =
          canvas->AddBlockFromTemplate(sub_tmpl, QPointF(0.0, 0.0));
      canvas->StepSmokeSelectBlocks({sid});
      canvas->StepSmokeKeyPress(Qt::Key_F2);
      require(canvas->has_inline_editor() && canvas->inline_line_edit() != nullptr,
              "F2 on single subsystem must open port label inline editor");
      canvas->inline_line_edit()->setText(QStringLiteral("cmd_in"));
      QKeyEvent down_ev(QEvent::KeyPress, Qt::Key_Down, Qt::NoModifier);
      QApplication::sendEvent(canvas->inline_line_edit(), &down_ev);
      QApplication::processEvents();
      require(canvas->has_inline_editor() && canvas->inline_line_edit() != nullptr,
              "Down arrow must commit first port label and advance to next pin");
      canvas->inline_line_edit()->setText(QStringLiteral("resp_out"));
      QKeyEvent ret_ev(QEvent::KeyPress, Qt::Key_Return, Qt::NoModifier);
      QApplication::sendEvent(canvas->inline_line_edit(), &ret_ev);
      QApplication::processEvents();
      const CanvasBlockState* svis = canvas->canvas_model().FindBlock(sid);
      require(svis && svis->port_labels.size() >= 2 &&
                  svis->port_labels[0].element_name == "cmd_in" &&
                  svis->port_labels[1].element_name == "resp_out",
              "Sequential port label editing must persist both port labels");

      // Masked subsystem blocks adding edge ports.
      canvas->mutable_canvas_model().EnsureBlock(sid, "PortSub").has_mask = true;
      const std::size_t pins_before = canvas->router_view().block(sid).pins.size();
      const localroute::Rect sr = canvas->router_view().block(sid).rect;
      canvas->StepSmokeMousePress(QPointF(sr.r, sr.t + 12.0), Qt::LeftButton,
                                  Qt::AltModifier);
      canvas->StepSmokeMouseRelease(QPointF(sr.r, sr.t + 12.0), Qt::LeftButton,
                                    Qt::AltModifier);
      require(canvas->router_view().block(sid).pins.size() == pins_before,
              "Masked subsystem must guard against Alt edge port creation");
    }

    // 3) Marquee covering Area + inner Block + Delete removes BOTH in 1 Undo step.
    {
      canvas->LoadTopology(0);
      canvas->StepSmokeMousePress(QPointF(-100.0, -80.0), Qt::LeftButton);
      canvas->StepSmokeMouseMove(QPointF(100.0, 80.0));
      canvas->StepSmokeMouseRelease(QPointF(100.0, 80.0), Qt::LeftButton);
      canvas->StepSmokeActionBarCommand(
          QStringLiteral("create_area_from_marquee"));
      const localroute::Id inner_b =
          canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
      Q_UNUSED(inner_b);
      require(canvas->StepSmokeAreaCount() == 1 && canvas->block_count() == 1,
              "Setup Area + inner Block failed");

      // Marquee encompassing both Area and inner Block.
      canvas->StepSmokeMousePress(QPointF(-140.0, -120.0), Qt::LeftButton);
      canvas->StepSmokeMouseMove(QPointF(140.0, 120.0));
      canvas->StepSmokeMouseRelease(QPointF(140.0, 120.0), Qt::LeftButton);
      canvas->StepSmokeKeyPress(Qt::Key_Delete);
      require(canvas->block_count() == 0 && canvas->StepSmokeAreaCount() == 0,
              "Marquee Delete covering Area + Block must delete both");
      require(canvas->Undo() && canvas->block_count() == 1 &&
                  canvas->StepSmokeAreaCount() == 1,
              "Single Undo must restore both Block and Area");
    }

    // 4) Annotation connectors + Viewmarks Gallery dimming + Save/Load round-trip.
    {
      canvas->LoadTopology(0);
      BlockTemplate sub_tmpl = basic;
      sub_tmpl.name = QStringLiteral("Subsystem");
      sub_tmpl.block_name = QStringLiteral("SavedSub");
      sub_tmpl.shape = BlockShape::kSubsystem;
      sub_tmpl.kind = BlockKind::kSubsystem;
      const localroute::Id sid =
          canvas->AddBlockFromTemplate(sub_tmpl, QPointF(120.0, 0.0));
      const localroute::Id b1 =
          canvas->AddBlockFromTemplate(basic, QPointF(-80.0, 0.0));
      canvas->EnterSubsystem(sid);
      (void)canvas->AddBlockFromTemplate(basic, QPointF(10.0, 10.0));
      canvas->AddCurrentViewmark(true, QStringLiteral("SubView"));
      canvas->NavigateToParent();

      CanvasAnnotation note;
      note.id = 900;
      note.kind = CanvasAnnotationKind::kNote;
      note.rect = {-120.0, -100.0, 0.0, -50.0};
      note.text = "Check \\alpha";
      note.tex_enabled = true;
      canvas->mutable_canvas_model().annotations().push_back(note);
      canvas->AddAnnotationConnector(900, b1, 0);
      require(canvas->canvas_model().annotations().back().connectors.size() == 1,
              "AddAnnotationConnector must attach connector to annotation");

      QTemporaryDir save_dir;
      require(save_dir.isValid(), "QTemporaryDir for Stage 3 save/load failed");
      const QString proj_path =
          save_dir.filePath(QStringLiteral("model_stage3.json"));
      std::string err;
      require(canvas->SaveProjectFile(proj_path, &err) &&
                  canvas->LoadProjectFile(proj_path, &err) &&
                  canvas->block_count() == 2 &&
                  canvas->model_viewmarks().size() == 1 &&
                  !canvas->model_viewmarks()[0].dimmed,
              "SaveProjectFile -> LoadProjectFile must preserve multi-page project & viewmark");

      // Deleting target subsystem must dim its Viewmark cleanly.
      canvas->StepSmokeSelectBlocks({sid});
      canvas->StepSmokeKeyPress(Qt::Key_Delete);
      ViewmarksGalleryWidget* gallery = canvas->OpenViewmarksGallery();
      QApplication::processEvents();
      require(canvas->model_viewmarks().size() == 1 &&
                  canvas->model_viewmarks()[0].dimmed &&
                  gallery && gallery->model_list()->count() == 1 &&
                  gallery->model_list()->item(0)->data(Qt::UserRole + 2).toBool(),
              "Deleting referenced subsystem must mark its Viewmark dimmed in Gallery");
      gallery->hide();
    }

    // Stage 4 regressions:
    // 1) 14-state PortValue + 1s throttled refresh + click wire toggle +
    //    PortValuePopover bus leaf filter writeback.
    {
      canvas->LoadTopology(0);
      const localroute::Id a =
          canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
      const localroute::Id b =
          canvas->AddBlockFromTemplate(basic, QPointF(240.0, 0.0));
      const localroute::Id cid = canvas->AddWire(a, 200, b, 100);
      canvas->ResetLocalView();
      canvas->SetSimulationVisualPreviewEnabled(true);
      auto& sig = canvas->mutable_canvas_model().EnsureSignal(cid);
      sig.type = SignalType::kVirtualBus;
      sig.bus_leaf_values = {{"pos", "1.5"}, {"vel", "2.8"}};
      sig.simulation_value_visible = false;

      // Click midpoint of wire toggles simulation_value_visible during sim preview.
      const auto& pts = canvas->router_view().all_routes().at(cid).points;
      require(pts.size() >= 2, "Stage 4 wire route must have >= 2 points");
      const localroute::Point mid{
          (pts.front().x + pts.back().x) * 0.5,
          (pts.front().y + pts.back().y) * 0.5};
      canvas->StepSmokeMousePress(QPointF(mid.x, mid.y), Qt::LeftButton);
      canvas->StepSmokeMouseRelease(QPointF(mid.x, mid.y), Qt::LeftButton);
      require(canvas->canvas_model().FindSignal(cid) != nullptr &&
                  canvas->canvas_model().FindSignal(cid)->simulation_value_visible,
              "Clicking wire in simulation preview must toggle Port Value visibility");

      // Burst of live value updates coalesces into throttled timer tick.
      auto ic = canvas->interaction_config();
      ic.port_value_refresh_interval_ms = 60;
      canvas->ApplyInteractionConfig(ic);
      const int cnt0 = canvas->port_value_refresh_count();
      canvas->SetSignalPortValue(cid, PortValueState::kInaccessible, "");
      canvas->SetSignalPortValue(cid, PortValueState::kNotUsed, "");
      canvas->SetSignalPortValue(cid, PortValueState::kAction, "");
      require(canvas->port_value_refresh_count() == cnt0,
              "Port value refresh burst must defer to throttle interval");
      const auto deadline =
          std::chrono::steady_clock::now() + std::chrono::milliseconds(600);
      while (canvas->port_value_refresh_count() == cnt0 &&
             std::chrono::steady_clock::now() < deadline) {
        QApplication::processEvents();
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      require(canvas->port_value_refresh_count() == cnt0 + 1,
              "Throttled port value burst must coalesce to single refresh");

      // Paint + open PortValuePopover and toggle leaf filter checkbox.
      QPixmap pm(canvas->size());
      canvas->render(&pm);
      const QPointF sp_mid(
          mid.x * canvas->zoom() + canvas->pan_offset().x(),
          mid.y * canvas->zoom() + canvas->pan_offset().y());
      const QPoint badge_pos(static_cast<int>(sp_mid.x() + 18),
                             static_cast<int>(sp_mid.y() + 14));
      QMouseEvent press_badge(QEvent::MouseButtonPress, badge_pos,
                              Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
      QApplication::sendEvent(canvas, &press_badge);
      QMouseEvent rel_badge(QEvent::MouseButtonRelease, badge_pos,
                            Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
      QApplication::sendEvent(canvas, &rel_badge);
      QApplication::processEvents();
      auto* pop = canvas->port_value_popover();
      require(pop && pop->isVisible() && pop->list_widget()->count() == 2,
              "Clicking bus Port Value badge must open checkable PortValuePopover");
      pop->list_widget()->item(1)->setCheckState(Qt::Checked);
      pop->only_selected_checkbox()->setChecked(true);
      QApplication::processEvents();
      const auto* updated_sig = canvas->canvas_model().FindSignal(cid);
      require(updated_sig && updated_sig->show_only_selected_leaves &&
                  updated_sig->selected_bus_leaves.count("vel") == 1 &&
                  updated_sig->selected_bus_leaves.count("pos") == 0,
              "PortValuePopover checkboxes must write filtered bus leaves to CanvasSignalState");
      pop->hide();
    }

    // 2) Ctrl+J TimingLegendDialog preset switch, rate filtering & block focus.
    {
      canvas->LoadTopology(0);
      const localroute::Id b_d1 =
          canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
      const localroute::Id b_d2 =
          canvas->AddBlockFromTemplate(basic, QPointF(260.0, 0.0));
      canvas->mutable_canvas_model().EnsureBlock(b_d1, "Fast").sample_time =
          "D1";
      canvas->mutable_canvas_model().EnsureBlock(b_d2, "Slow").sample_time =
          "D2";
      canvas->StepSmokeKeyPress(Qt::Key_J, Qt::ControlModifier);
      QApplication::processEvents();
      TimingLegendDialog* dlg = canvas->OpenTimingLegendDialog();
      require(dlg && dlg->isVisible() && dlg->rate_list()->count() >= 13,
              "Ctrl+J must open 13-slot TimingLegendDialog");
      dlg->preset_combo()->setCurrentIndex(1);  // Color-Blind Accessible
      QApplication::processEvents();
      require(canvas->theme_config().sample_time_preset ==
                  "color_blind_accessible",
              "TimingLegendDialog preset selector must update ThemeConfig");
      // Uncheck D2 and click D1 row to focus Fast block.
      QListWidget* rl = dlg->rate_list();
      for (int i = 0; i < rl->count(); ++i) {
        if (rl->item(i)->data(Qt::UserRole).toString() == "D2") {
          rl->item(i)->setCheckState(Qt::Unchecked);
        }
        if (rl->item(i)->data(Qt::UserRole).toString() == "D1") {
          emit rl->itemClicked(rl->item(i));
        }
      }
      QApplication::processEvents();
      require(canvas->sample_time_filter().count("D2") == 0 &&
                  canvas->selected_blocks().count(b_d1) == 1,
              "TimingLegendDialog rate filter and click-to-focus failed");
      dlg->hide();
    }

    // 3) Multi-domain physical block renders in both colored and off-mode shapes.
    {
      canvas->LoadTopology(0);
      const localroute::Id p1 =
          canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
      auto& pvis = canvas->mutable_canvas_model().EnsureBlock(p1, "EM");
      pvis.kind = BlockKind::kPhysicalComponent;
      pvis.domain = PhysicalDomain::kElectrical;
      pvis.secondary_domain = PhysicalDomain::kMechanical;
      pvis.physical_signal_pins[200] = true;
      canvas->SetCompilationVisualPreviewEnabled(true);
      QPixmap pm(canvas->size());
      canvas->SetPhysicalDomainsColorEnabled(true);
      canvas->render(&pm);
      canvas->SetPhysicalDomainsColorEnabled(false);
      canvas->render(&pm);
      canvas->SetCompilationVisualPreviewEnabled(false);
    }

    // -------------------------------------------------------------------------
    // Phase A regression suite:
    // 1) LibraryWidget search filters categorized templates; visible docks exist
    // 2) PropertyInspectorWidget 4-page context sync & live block/signal edit
    // 3) Enriched LoadPresetModelingShowcase populates multi-area showcase
    // -------------------------------------------------------------------------
    {
      if (!win.library_dock() || !win.model_browser_dock() ||
          !win.property_inspector() || !win.library_widget()) {
        throw std::runtime_error(
            "MainWindow must expose library, model browser, and property inspector");
      }
      auto* lib = win.library_widget();
      const int all_count = lib->VisibleTemplateCount();
      if (all_count < 20) {
        throw std::runtime_error(
            "Categorized LibraryWidget must populate >= 20 built-in blocks");
      }
      lib->search_edit()->setText(QStringLiteral("Gain"));
      QApplication::processEvents();
      const int gain_count = lib->VisibleTemplateCount();
      if (gain_count < 1 || gain_count >= all_count) {
        throw std::runtime_error(
            "LibraryWidget search filter must narrow visible block count");
      }
      lib->search_edit()->clear();
      QApplication::processEvents();
      if (lib->VisibleTemplateCount() != all_count) {
        throw std::runtime_error(
            "Clearing LibraryWidget search must restore all blocks");
      }

      // Context-sensitive PropertyInspectorWidget sync & live edits
      canvas->LoadPresetModelingShowcase();
      QApplication::processEvents();
      if (canvas->block_count() < 13 || canvas->conn_count() < 10) {
        throw std::runtime_error(
            "Rich LoadPresetModelingShowcase must spawn full workbench model");
      }
      QPixmap showcase_pm(canvas->size());
      canvas->render(&showcase_pm);

      auto* insp = win.property_inspector();
      canvas->ClearSelection();
      QApplication::processEvents();
      if (insp->stacked_widget()->currentIndex() != 0) {
        throw std::runtime_error(
            "Empty selection must show PropertyInspector Overview page (0)");
      }

      // Select first block in showcase and edit parameter
      const auto& sh_blocks = canvas->canvas_model().blocks();
      if (sh_blocks.empty()) {
        throw std::runtime_error("Showcase must contain blocks");
      }
      const localroute::Id first_bid = sh_blocks.begin()->first;
      canvas->StepSmokeSelectBlocks({first_bid});
      QApplication::processEvents();
      if (insp->stacked_widget()->currentIndex() != 1) {
        throw std::runtime_error(
            "Single block selection must switch PropertyInspector to page 1");
      }
      insp->block_param_edit()->setText(QStringLiteral("9.5"));
      emit insp->block_param_edit()->editingFinished();
      QApplication::processEvents();
      if (canvas->canvas_model().FindBlock(first_bid)->main_parameter != "9.5") {
        throw std::runtime_error(
            "Editing PropertyInspector parameter must update CanvasBlockState");
      }

      // Select first signal connection and edit signal name
      const auto& cs = canvas->canvas_model().signal_states();
      if (!cs.empty()) {
        const localroute::Id cid = cs.begin()->first;
        canvas->ClearSelection();
        canvas->StepSmokeSelectConns({cid});
        QApplication::processEvents();
        if (insp->stacked_widget()->currentIndex() != 2) {
          throw std::runtime_error(
              "Single signal selection must switch PropertyInspector to page 2");
        }
        insp->signal_name_edit()->setText(QStringLiteral("torque_cmd"));
        emit insp->signal_name_edit()->editingFinished();
        QApplication::processEvents();
        if (canvas->canvas_model().FindSignal(cid)->name != "torque_cmd") {
          throw std::runtime_error(
              "Editing PropertyInspector signal name must update CanvasSignalState");
        }
      }
      canvas->ClearSelection();
      QApplication::processEvents();

      // Phase C checks: HiDPI ModelBrowser icons, compact overlay non-overlap,
      // smooth Fit animation vs instant snap.
      auto* mb = win.model_browser();
      if (!mb || !mb->tree_widget() || mb->tree_widget()->topLevelItemCount() < 1 ||
          mb->tree_widget()->topLevelItem(0)->icon(0).isNull()) {
        throw std::runtime_error(
            "ModelBrowserWidget root item must have HiDPI block icon");
      }

      const QSize prev_sz = canvas->size();
      canvas->resize(640, 480);
      canvas->LayoutOverlayWidgetsForTest();
      QApplication::processEvents();
      if (canvas->hints_panel() && canvas->hints_panel()->isVisible() &&
          canvas->perspectives_pill() && canvas->perspectives_pill()->isVisible()) {
        if (canvas->hints_panel()->geometry().intersects(
                canvas->perspectives_pill()->geometry())) {
          throw std::runtime_error(
              "HintsPanelWidget must not overlap perspectives pill on compact viewport");
        }
      }
      if (canvas->hints_panel() && canvas->hints_panel()->isVisible() &&
          canvas->editor_palette() && canvas->editor_palette()->isVisible()) {
        if (canvas->hints_panel()->geometry().intersects(
                canvas->editor_palette()->geometry())) {
          throw std::runtime_error(
              "HintsPanelWidget must not overlap EditorPaletteWidget on compact viewport");
        }
      }
      canvas->resize(prev_sz);
      canvas->LayoutOverlayWidgetsForTest();

      canvas->SetFitAnimationMs(120);
      canvas->SetZoom100Percent();
      canvas->FitAll();
      QApplication::processEvents();
      canvas->SetFitAnimationMs(0);
      canvas->FitAll();
      QApplication::processEvents();
      if (canvas->fit_animation_ms() != 0) {
        throw std::runtime_error("Resetting fit_animation_ms to 0 must succeed");
      }
    }

    // Startup 100% zoom + centered topology + unified empty-marquee action bar + vector icons
    {
      MainWindow startup_win(-3);
      if (!capture_dir.isEmpty()) {
        startup_win.resize(1280, 760);
      }
      startup_win.show();
      QApplication::processEvents();
      CanvasWidget* startup_canvas = startup_win.canvas_widget();
      require(startup_canvas != nullptr, "Startup MainWindow must have CanvasWidget");
      require(startup_win.property_inspector() &&
                  startup_win.property_inspector()->isVisible() &&
                  startup_canvas->width() >= 400,
              "Inspector dock and canvas must both fit comfortably inside MainWindow");
      require(std::abs(startup_canvas->zoom() - 1.0) < 1e-6,
              ("Startup showcase zoom must default to 100% (1.0), got " +
               std::to_string(startup_canvas->zoom()))
                  .c_str());
      const localroute::Rect wb = startup_canvas->StepSmokeWorldBounds();
      const QPointF world_center((wb.l + wb.r) * 0.5, (wb.t + wb.b) * 0.5);
      const QPointF screen_center(
          world_center.x() * startup_canvas->zoom() + startup_canvas->pan_offset().x(),
          world_center.y() * startup_canvas->zoom() + startup_canvas->pan_offset().y());
      require(std::abs(screen_center.x() - startup_canvas->width() * 0.5) <= 4.0 &&
                  std::abs(screen_center.y() - startup_canvas->height() * 0.5) <= 4.0,
              "Startup showcase topology must be centered in the canvas viewport");
      if (!capture_dir.isEmpty()) {
        startup_win.grab().save(capture_dir + QStringLiteral("/startup.png"));
      }

      startup_canvas->LoadTopology(0);
      startup_canvas->ResetLocalView();
      QApplication::processEvents();
      startup_canvas->StepSmokeMousePress(QPointF(-80.0, -60.0), Qt::LeftButton);
      startup_canvas->StepSmokeMouseMove(QPointF(80.0, 60.0));
      startup_canvas->StepSmokeMouseRelease(QPointF(80.0, 60.0), Qt::LeftButton);
      QApplication::processEvents();
      require(startup_canvas->action_bar() &&
                  startup_canvas->action_bar()->isVisible() &&
                  startup_canvas->action_bar()->width() >= 140 &&
                  startup_canvas->rect().contains(
                      startup_canvas->action_bar()->geometry()),
              "Empty marquee FloatingActionBar must be visible, sized, and inside canvas");
      if (!capture_dir.isEmpty()) {
        startup_canvas->grab().save(
            capture_dir + QStringLiteral("/empty_marquee.png"));
      }
      startup_canvas->StepSmokeMousePress(QPointF(-240.0, -200.0), Qt::LeftButton);
      startup_canvas->StepSmokeMouseRelease(QPointF(-240.0, -200.0), Qt::LeftButton);
      QApplication::processEvents();
      require(!startup_canvas->action_bar()->isVisible(),
              "Clicking empty canvas must dismiss empty marquee FloatingActionBar");

      for (const canvas::ui::UiIcon icon : {
               canvas::ui::UiIcon::kAppLogo,
               canvas::ui::UiIcon::kOpen,
               canvas::ui::UiIcon::kAutoRoute,
               canvas::ui::UiIcon::kAutoArrange,
               canvas::ui::UiIcon::kLock,
               canvas::ui::UiIcon::kLockOpen,
               canvas::ui::UiIcon::kToolPointer,
               canvas::ui::UiIcon::kToolZoom,
               canvas::ui::UiIcon::kActionArea,
               canvas::ui::UiIcon::kActionSubsystem,
               canvas::ui::UiIcon::kPillLibrary,
           }) {
        const QIcon qi = canvas::ui::MakeUiIcon(icon);
        const QPixmap qpm = qi.pixmap(QSize(16, 16));
        const double qdpr = std::max(1.0, qpm.devicePixelRatio());
        require(qi.actualSize(QSize(16, 16)) == QSize(16, 16) &&
                    !qpm.isNull() &&
                    std::lround(qpm.width() / qdpr) == 16 &&
                    std::lround(qpm.height() / qdpr) == 16,
                "QIcon logical size must stay 16x16 under HiDPI without 2x blow-up");
        const QPixmap pm1 = canvas::ui::RenderUiIconPixmap(icon, QSize(16, 16), 1.0);
        const QPixmap pm2 = canvas::ui::RenderUiIconPixmap(icon, QSize(16, 16), 2.0);
        require(!pm1.isNull() && pm1.width() == 16 && pm1.height() == 16 &&
                    !pm2.isNull() && pm2.width() == 32 && pm2.height() == 32,
                "Vector UiIcon engine must rasterize 1x and 2x HiDPI pixmaps");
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
      (void)canvas->StepSmokeSegmentDrag(c12, 1, 215.0);
      canvas->mutable_canvas_model().EnsureSignal(c12).is_diagonal_manual =
          true;
      const bool was_manual = canvas->router_view().route(c12).user_modified;
      const localroute::Rect orig_b1 = canvas->router_view().block(b1).rect;
      const localroute::Rect orig_b4 = canvas->router_view().block(b4).rect;

      canvas->StepSmokeSelectBlocks({});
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
      canvas->StepSmokeSelectBlocks({b2});
      const QPointF b2_center(
          (arr_b2.l + arr_b2.r) * 0.5, (arr_b2.t + arr_b2.b) * 0.5);
      canvas->StepSmokeMousePress(b2_center, Qt::LeftButton);
      canvas->StepSmokeMouseMove(b2_center + QPointF(0.0, 45.0));
      canvas->StepSmokeMouseRelease(b2_center + QPointF(0.0, 45.0),
                                    Qt::LeftButton);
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

      canvas->StepSmokeSelectBlocks({});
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

      canvas->StepSmokeSelectBlocks({s1, s2});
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
      canvas->StepSmokeSelectBlocks({ab1, ab2});
      canvas->CreateAreaFromSelection();
      require(canvas->StepSmokeAreaCount() == 1,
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

      canvas->StepSmokeSelectBlocks({});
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
      canvas->StepSmokeSelectBlocks({});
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
      require(canvas->Undo(), "Feedback flip Undo must succeed");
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

      canvas->StepSmokeSelectBlocks({nb1, nb2});
      canvas->CreateAreaFromSelection();  // Inner Area
      canvas->StepSmokeSelectBlocks({nb1, nb2, nb3});
      canvas->CreateAreaFromSelection();  // Outer Area enclosing Inner Area + nb3

      std::vector<localroute::Rect> orig_areas;
      for (const CanvasAnnotation& ann : canvas->canvas_model().annotations()) {
        if (ann.kind == CanvasAnnotationKind::kArea) {
          orig_areas.push_back(ann.rect);
        }
      }
      require(orig_areas.size() == 2,
              "Expected 2 nested Areas before V3-C arrange");

      canvas->StepSmokeSelectBlocks({});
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

      canvas->StepSmokeSelectBlocks({});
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
        canvas->StepSmokeWheel(center_scr, 120);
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
      canvas->StepSmokeWheel(mrect.center(), 120);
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
      canvas->StepSmokeMousePress(canvas->StepSmokeScreenToWorld(click_pt),
                                  Qt::LeftButton);
      canvas->StepSmokeMouseMove(canvas->StepSmokeScreenToWorld(drag_pt));
      canvas->StepSmokeMouseRelease(canvas->StepSmokeScreenToWorld(drag_pt),
                                    Qt::LeftButton);
      (void)canvas->grab();
      QApplication::processEvents();
      require(canvas->ShouldShowMinimap() &&
                  (canvas->pan_offset() - pan_before_mm).manhattanLength() > 5.0,
              "Minimap pan click/drag must navigate canvas and stay visible in kAuto");
      require(canvas->minimap_cache_rebuild_count() == builds_before,
              "Minimap panning must NOT rebuild offscreen minimap cache");

      // Changing selection marks minimap dirty and triggers 1 offscreen rebuild.
      canvas->StepSmokeSelectBlocks({m_left});
      (void)canvas->grab();
      QApplication::processEvents();
      require(canvas->minimap_cache_rebuild_count() == builds_before + 1,
              "Selection change must refresh offscreen minimap highlight");

      // FitAll hides kAuto, kAlways forces visible, close button sets kOff.
      canvas->StepSmokeSelectBlocks({});
      canvas->FitAll();
      require(!canvas->ShouldShowMinimap(),
              "FitAll must auto-hide minimap in kAuto mode");
      canvas->SetMinimapMode(canvas::core::MinimapMode::kAlways);
      require(canvas->ShouldShowMinimap(),
              "kAlways mode must keep minimap visible even when fitted");
      const QPointF close_center = canvas->minimap_close_rect().center();
      canvas->StepSmokeMousePress(canvas->StepSmokeScreenToWorld(close_center),
                                  Qt::LeftButton);
      canvas->StepSmokeMouseRelease(canvas->StepSmokeScreenToWorld(close_center),
                                    Qt::LeftButton);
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
      canvas->StepSmokeSelectBlocks({f_rot});
      canvas->StepSmokeKeyPress(Qt::Key_R, Qt::ControlModifier);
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
      canvas->StepSmokeSelectBlocks({f_a});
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

      canvas->StepSmokeSelectBlocks({});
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
      canvas->StepSmokeDoubleClick(canvas->StepSmokeScreenToWorld(mcenter_screen));
      require(!canvas->has_inline_editor(),
              "Double-click inside Minimap must not trigger inline edit");

      // Right-click & context menu inside Minimap must not trigger contextMenuEvent.
      canvas->SetSuppressContextMenuPopupForTest(true);
      const auto ctx_before = canvas->context_menu_trigger_count();
      canvas->StepSmokeMousePress(canvas->StepSmokeScreenToWorld(mcenter_screen),
                                  Qt::RightButton);
      canvas->StepSmokeMouseRelease(canvas->StepSmokeScreenToWorld(mcenter_screen),
                                    Qt::RightButton);
      canvas->StepSmokeContextMenu(canvas->StepSmokeScreenToWorld(mcenter_screen));
      require(canvas->context_menu_trigger_count() == ctx_before,
              "Right-click / contextMenu inside Minimap must be blocked");
      canvas->SetSuppressContextMenuPopupForTest(false);

      // Format Painter active + clicking Minimap must NOT exit Format Painter or paint.
      canvas->StepSmokeStartFormatPainter(mm_origin);
      canvas->StepSmokeMousePress(canvas->StepSmokeScreenToWorld(mcenter_screen),
                                  Qt::LeftButton);
      canvas->StepSmokeMouseRelease(canvas->StepSmokeScreenToWorld(mcenter_screen),
                                    Qt::LeftButton);
      require(canvas->format_painter_active(),
              "Format Painter click inside Minimap must stay intercepted by Minimap");
      canvas->StepSmokeKeyPress(Qt::Key_Escape);  // exit Format Painter

      // Esc during Space-hold kMinimapPan must cancel drag_kind_ (no ghost pan).
      canvas->SetMinimapMode(canvas::core::MinimapMode::kOff);
      canvas->StepSmokeKeyPress(Qt::Key_Space);
      QEventLoop sp_loop;
      QTimer::singleShot(320, &sp_loop, &QEventLoop::quit);
      sp_loop.exec();
      require(canvas->ShouldShowMinimap(), "Space hold should reveal minimap");
      canvas->StepSmokeMousePress(canvas->StepSmokeScreenToWorld(mcenter_screen),
                                  Qt::LeftButton);
      canvas->StepSmokeKeyPress(Qt::Key_Escape);
      const QPointF pan_after_esc = canvas->pan_offset();
      canvas->StepSmokeMouseMove(
          canvas->StepSmokeScreenToWorld(mcenter_screen + QPointF(30.0, 20.0)));
      require((canvas->pan_offset() - pan_after_esc).manhattanLength() < 1e-6,
              "Esc during minimap drag must cancel kMinimapPan (no ghost drag)");
      canvas->StepSmokeMouseRelease(
          canvas->StepSmokeScreenToWorld(mcenter_screen + QPointF(30.0, 20.0)),
          Qt::LeftButton);
      canvas->StepSmokeKeyRelease(Qt::Key_Space);

      // Short Space + clicking close button in kAuto must NOT trigger FitAll().
      canvas->SetMinimapMode(canvas::core::MinimapMode::kAuto);
      canvas->ResetLocalView();
      const double zoom_before_space_x = canvas->zoom();
      canvas->StepSmokeKeyPress(Qt::Key_Space);
      const QPointF x_pt = canvas->minimap_close_rect().center();
      canvas->StepSmokeMousePress(canvas->StepSmokeScreenToWorld(x_pt),
                                  Qt::LeftButton);
      canvas->StepSmokeMouseRelease(canvas->StepSmokeScreenToWorld(x_pt),
                                    Qt::LeftButton);
      canvas->StepSmokeKeyRelease(Qt::Key_Space);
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
      canvas->StepSmokeSelectBlocks({pm});
      const std::vector<localroute::Pin> pm_initial_pins =
          canvas->router_view().block(pm).pins;

      canvas->StepSmokeKeyPress(Qt::Key_R, Qt::ControlModifier);
      require(canvas->canvas_model().FindBlock(pm)->quarter_turns == 1 &&
                  !canvas->canvas_model().FindBlock(pm)->flipped,
              "Ctrl+R must set quarter_turns=1, flipped=false");
      verify_pins_match_d4(pm, pm_initial_pins);

      canvas->StepSmokeKeyPress(Qt::Key_I, Qt::ControlModifier);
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
      canvas->StepSmokeSelectBlocks({});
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
        localroute::Id mid_id = 0;
      };
      std::vector<RoleChain> cases = {
          {"phys.vref", "Vref", PhysicalDomain::kNone, false, 0},
          {"phys.opamp", "Rail_to_Rail_OpAmp", PhysicalDomain::kNone, false, 0},
          {"phys.resistor", "R_source", PhysicalDomain::kNone, false, 0},
          {"phys.heater", "Ground_Heater", PhysicalDomain::kThermal, true, 0},
          {"phys.ground", "GND", PhysicalDomain::kNone, true, 0},
          {"phys.vcc", "VCC", PhysicalDomain::kNone, true, 0},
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

        canvas->StepSmokeSelectBlocks({mid});
        canvas->StepSmokeKeyPress(Qt::Key_R, Qt::ControlModifier);
        canvas->StepSmokeKeyPress(Qt::Key_R, Qt::ControlModifier);
        require(canvas->canvas_model().FindBlock(mid)->quarter_turns == 2,
                "Manual pre-rotation must set quarter_turns=2");
        add_phys_wire(a_id, 200, mid, 100);
        add_phys_wire(mid, 200, b_id, 100);

        canvas->StepSmokeSelectBlocks({});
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

      canvas->StepSmokeSelectBlocks({});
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
        canvas->StepSmokeSelectBlocks({});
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
        auto pin_world = [&](localroute::Id bid, localroute::Id pid) -> QPointF {
          const auto& blk = canvas->router_view().block(bid);
          for (const auto& p : blk.pins) {
            if (p.id == pid) {
              return QPointF(
                  blk.rect.l + p.x * (blk.rect.r - blk.rect.l),
                  blk.rect.t + p.y * (blk.rect.b - blk.rect.t));
            }
          }
          return QPointF();
        };
        auto drag_wire = [&](localroute::Id b1, localroute::Id p1,
                             localroute::Id b2, localroute::Id p2) {
          const QPointF w1 = pin_world(b1, p1);
          const QPointF w2 = pin_world(b2, p2);
          canvas->StepSmokeMousePress(w1, Qt::LeftButton);
          canvas->StepSmokeMouseMove(w2);
          canvas->StepSmokeMouseRelease(w2, Qt::LeftButton);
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
          const QPointF scope_in = pin_world(m_scope, 100);
          canvas->StepSmokeMousePress(scope_in, Qt::LeftButton);
          canvas->StepSmokeMouseMove(wire_mid);
          canvas->StepSmokeMouseRelease(wire_mid, Qt::LeftButton);
          require(canvas->conn_count() == 3,
                  "Reverse branch from Scope(100) onto physical wire must be rejected");
        }

        // Ctrl+Click TryBranchToTargetBlock: physical wire -> control-only Scope
        // must be rejected cleanly.
        {
          canvas->StepSmokeSelectBlocks({});
          canvas->StepSmokeSelectConns({phys_cid});
          const auto& sr = canvas->router_view().block(m_scope).rect;
          const QPointF scope_c(0.5 * (sr.l + sr.r), 0.5 * (sr.t + sr.b));
          canvas->StepSmokeMousePress(scope_c, Qt::LeftButton,
                                      Qt::ControlModifier);
          canvas->StepSmokeMouseRelease(scope_c, Qt::LeftButton,
                                        Qt::ControlModifier);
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
          canvas->StepSmokeSelectBlocks({m_step2});
          canvas->StepSmokeMousePress(res_c, Qt::LeftButton,
                                      Qt::ControlModifier);
          canvas->StepSmokeMouseRelease(res_c, Qt::LeftButton,
                                        Qt::ControlModifier);
          require(canvas->conn_count() == 3,
                  "TryAutoConnectBlocks Step -> Resistor must be rejected");

          const auto& ir = canvas->router_view().block(m_igbt).rect;
          const QPointF igbt_c(0.5 * (ir.l + ir.r), 0.5 * (ir.t + ir.b));
          canvas->StepSmokeSelectBlocks({m_step2});
          canvas->StepSmokeMousePress(igbt_c, Qt::LeftButton,
                                      Qt::ControlModifier);
          canvas->StepSmokeMouseRelease(igbt_c, Qt::LeftButton,
                                        Qt::ControlModifier);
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

      canvas->StepSmokeSelectBlocks({});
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
      auto pin_world_pos = [&](localroute::Id bid, localroute::Id pid) {
        const auto& blk = canvas->router_view().block(bid);
        for (const auto& p : blk.pins) {
          if (p.id == pid) {
            return localroute::Point{
                blk.rect.l + p.x * (blk.rect.r - blk.rect.l),
                blk.rect.t + p.y * (blk.rect.b - blk.rect.t)};
          }
        }
        return localroute::Point{0.0, 0.0};
      };
      // Spine adjacent series wires must share exact pin Y (<= 1e-3) and be
      // 2-point straight lines.
      require(std::abs(pin_world_pos(id_a, 200).y -
                       pin_world_pos(id_l, 100).y) <= 1e-3 &&
                  std::abs(pin_world_pos(id_l, 200).y -
                           pin_world_pos(id_rs, 100).y) <= 1e-3 &&
                  std::abs(pin_world_pos(id_rs, 200).y -
                           pin_world_pos(id_d, 100).y) <= 1e-3,
              "Boost spine horizontal pin axes must align within 1e-3");
      for (const std::pair<localroute::Id, localroute::Id> spair :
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
        const double top_drop = shunt_min_t - pin_world_pos(id_a, 200).y;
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
        require(canvas->StepSmokeSelectionWorldBounds(&sel_box),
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
        canvas->StepSmokeSelectBlocks({});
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
      canvas->StepSmokeSelectBlocks({});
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
      canvas->StepSmokeSelectBlocks({});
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
      hc->StepSmokeMousePress(hc->StepSmokeScreenToWorld(close_pt),
                              Qt::LeftButton);
      hc->StepSmokeMouseRelease(hc->StepSmokeScreenToWorld(close_pt),
                                Qt::LeftButton);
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
      hc->StepSmokeMousePress(hc->StepSmokeScreenToWorld(drag_start),
                              Qt::LeftButton);
      hc->StepSmokeMouseMove(hc->StepSmokeScreenToWorld(drag_end));
      hc->StepSmokeEdgeScrollTick();
      hc->StepSmokeMouseRelease(hc->StepSmokeScreenToWorld(drag_end),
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
      hc->StepSmokeMousePress(hc->StepSmokeScreenToWorld(body_start),
                              Qt::LeftButton);
      hc->StepSmokeMouseMove(hc->StepSmokeScreenToWorld(body_end));
      hc->StepSmokeEdgeScrollTick();
      hc->StepSmokeMouseRelease(hc->StepSmokeScreenToWorld(body_end),
                                Qt::LeftButton);
      hc->StepSmokeWheel(hr_after_drag.center(), 120);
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
        wc->StepSmokeSelectBlocks({});
        wc->SetHudVisible(false);
        wc->FitAll();
        wc->StepSmokeWheel(QPointF(wc->width() * 0.5, wc->height() * 0.5),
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
      pc->StepSmokeSelectBlocks({bus_id});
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
      pc->StepSmokeMousePress(QPointF(sg_pin.x, sg_pin.y), Qt::LeftButton);
      pc->StepSmokeMouseMove(bus_drop1);
      pc->StepSmokeMouseRelease(bus_drop1, Qt::LeftButton);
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
      pc->StepSmokeMousePress(QPointF(load_pin.x, load_pin.y), Qt::LeftButton);
      pc->StepSmokeMouseMove(bus_drop2);
      pc->StepSmokeMouseRelease(bus_drop2, Qt::LeftButton);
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
      pc->StepSmokeSelectBlocks({bus_id});
      QApplication::processEvents();
      const localroute::Rect before_stretch = pc->router_view().block(bus_id).rect;
      const double norm1_before = pc->router_view().block(bus_id).pins[0].x;
      const double norm2_before = pc->router_view().block(bus_id).pins[1].x;
      const QPointF right_handle(before_stretch.r,
                                 (before_stretch.t + before_stretch.b) * 0.5);
      const QPointF stretch_target(before_stretch.r + 80.0,
                                   (before_stretch.t + before_stretch.b) * 0.5 +
                                       35.0);
      pc->StepSmokeMousePress(right_handle, Qt::LeftButton);
      pc->StepSmokeMouseMove(stretch_target);
      pc->StepSmokeMouseRelease(stretch_target, Qt::LeftButton);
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
      pc->StepSmokeSelectBlocks({vbus_id});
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
      pc->StepSmokeMousePress(QPointF(cb_rpin.x, cb_rpin.y), Qt::LeftButton);
      pc->StepSmokeMouseMove(QPointF(405.0, 0.0));
      pc->StepSmokeMouseRelease(QPointF(405.0, 0.0), Qt::LeftButton);
      QApplication::processEvents();
      require(pc->router_view().block(vbus_id).pins.size() == 1 &&
                  pc->conn_count() == 3,
              "Dynamic wiring onto vertical busbar must succeed");

      // P1 #4: Opposite-side same-coordinate busbar wiring (x=30.0 top vs bottom).
      const localroute::Id top_load_id = pc->AddBlockFromTemplate(
          MakeTemplateFromDescriptor(*load_desc), QPointF(30.0, -70.0));
      pc->StepSmokeSelectBlocks({top_load_id});
      QApplication::sendEvent(pc, &rot_ev);
      QApplication::sendEvent(pc, &rot_ev);
      QApplication::processEvents();
      const localroute::Block& top_load_blk = pc->router_view().block(top_load_id);
      const localroute::Point top_load_pin =
          canvas_geometry::PinPos(top_load_blk, top_load_blk.pins.front().id);
      const QPointF opp_bus_drop(30.0, 0.0);
      pc->StepSmokeMousePress(QPointF(top_load_pin.x, top_load_pin.y),
                              Qt::LeftButton);
      pc->StepSmokeMouseMove(opp_bus_drop);
      pc->StepSmokeMouseRelease(opp_bus_drop, Qt::LeftButton);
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
      pc->StepSmokeMousePress(QPointF(tmp_pin.x, tmp_pin.y), Qt::LeftButton);
      pc->StepSmokeMouseMove(QPointF(120.0, 0.0));
      pc->StepSmokeMouseRelease(QPointF(120.0, 0.0), Qt::LeftButton);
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
      pc->StepSmokeSelectConns({tmp_conn_id});
      const localroute::Route& tmp_route = pc->router_view().route(tmp_conn_id);
      const QPointF tmp_bus_end(tmp_route.points.back().x,
                                tmp_route.points.back().y);
      pc->StepSmokeMousePress(tmp_bus_end, Qt::LeftButton);
      pc->StepSmokeMouseMove(QPointF(110.0, 0.0));
      pc->StepSmokeMouseRelease(QPointF(110.0, 0.0), Qt::LeftButton);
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
      pc->StepSmokeSelectConns({reattached_conn_id});
      QKeyEvent del_ev(QEvent::KeyPress, Qt::Key_Delete, Qt::NoModifier);
      QApplication::sendEvent(pc, &del_ev);
      QApplication::processEvents();
      require(pc->router_view().block(bus_id).pins.size() == 3 &&
                  pc->conn_count() == 4,
              "Deleting busbar wire must atomically prune orphaned dynamic pin");

      // Verify single-end shrink now passes x=110 down to x=95 and leaves left edge invariant!
      pc->StepSmokeSelectBlocks({bus_id});
      QApplication::processEvents();
      const localroute::Rect pre_shrink = pc->router_view().block(bus_id).rect;
      pc->StepSmokeMousePress(
          QPointF(pre_shrink.r, (pre_shrink.t + pre_shrink.b) * 0.5),
          Qt::LeftButton);
      pc->StepSmokeMouseMove(QPointF(95.0, 0.0));
      pc->StepSmokeMouseRelease(QPointF(95.0, 0.0), Qt::LeftButton);
      QApplication::processEvents();
      const localroute::Rect shrunk = pc->router_view().block(bus_id).rect;
      require(std::abs(shrunk.r - 95.0) < 1e-6 &&
                  std::abs(shrunk.l - pre_shrink.l) < 1e-6,
              "After pruning x=110 pin, busbar must shrink to x=95 with anchored left end");
      // Shrink past existing x=30 pin down to x=10 -> must clamp at x=34 without moving left end!
      pc->StepSmokeMousePress(
          QPointF(shrunk.r, (shrunk.t + shrunk.b) * 0.5), Qt::LeftButton);
      pc->StepSmokeMouseMove(QPointF(10.0, 0.0));
      pc->StepSmokeMouseRelease(QPointF(10.0, 0.0), Qt::LeftButton);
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
      pc->StepSmokeSelectBlocks({bus_id});
      QApplication::processEvents();
      const localroute::Rect c_before = pc->router_view().block(bus_id).rect;
      const double mid_before = (c_before.l + c_before.r) * 0.5;
      pc->StepSmokeMousePress(
          QPointF(c_before.r, (c_before.t + c_before.b) * 0.5), Qt::LeftButton,
          Qt::ControlModifier);
      pc->StepSmokeMouseMove(QPointF(c_before.r + 25.0, 0.0),
                             Qt::ControlModifier);
      pc->StepSmokeMouseRelease(QPointF(c_before.r + 25.0, 0.0), Qt::LeftButton,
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
      pc->StepSmokeSelectConns({reattached_conn_id});
      QApplication::sendEvent(pc, &del_ev);
      QApplication::processEvents();
      require(pc->router_view().block(bus_id).pins.size() == 3 &&
                  pc->conn_count() == 4,
              "Removing temporary wire must prune its orphaned busbar pin");
      pc->StepSmokeSelectBlocks({tmp_load});
      QApplication::sendEvent(pc, &del_ev);
      QApplication::processEvents();
      require(pc->router_view().block(bus_id).pins.size() == 3 &&
                  pc->conn_count() == 4,
              "Removing temporary load block leaves clean 3-pin busbar");

      // Rotate & flip wired busbar (4 turns + flip + unflip) keeping pins & valid routes.
      pc->StepSmokeSelectBlocks({bus_id});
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
        pc->StepSmokeSelectBlocks({bus_id});
        pc->FitAll();
        pc->StepSmokeWheel(QPointF(pc->width() * 0.5, pc->height() * 0.5),
                           -120);
        QApplication::processEvents();
        pc->grab().save(
            capture_dir + QStringLiteral("/busbar_dynamic_wiring_resize.png"));
      }
    }

    // Phase S1: Track C ring SLD auto-arrange on IEEE 9-Bus + 3-phase fault preset.
    {
      MainWindow ieee_win(0);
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
      require(routes_after.at(22).points.size() <= 3,
              "Bus8->Load_3 must connect directly with <= 1 bend");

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
        ic->StepSmokeSelectBlocks({});
        ic->StepSmokeSelectConns({1});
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
        ic->StepSmokeSelectConns({});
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

    // Task 1: CreateSubsystemFromSelection preserves internal SignalType,
    // physical domain, signal names, bus types, logging, routes & equipotential
    // nets across 3/2 Substation, Boost Converter, and Control Systems.
    {
      MainWindow subsys_win(0);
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
        target->StepSmokeSelectBlocks(all_ids);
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
      cw->StepSmokeSelectBlocks({11, 12, 13, 31, 41, 32, 42});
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
      require(cw->block_count() == 15 && cw->conn_count() == 18,
              "Preset -10 must load 15 blocks and 18 closed-loop hybrid wires");
      {
        const auto& pre_bmap = cw->router_view().all_blocks();
        localroute::Rect pre_ring = pre_bmap.at(1).rect;
        for (localroute::Id pid :
             {localroute::Id{1}, localroute::Id{2}, localroute::Id{3},
              localroute::Id{4}, localroute::Id{10}, localroute::Id{11},
              localroute::Id{12}}) {
          const localroute::Rect& r = pre_bmap.at(pid).rect;
          pre_ring.t = std::min(pre_ring.t, r.t);
        }
        require(pre_bmap.at(100).rect.b < pre_ring.t,
                "Preset -10 initial control loop state must be scrambled before Auto Arrange");
      }
      cw->ArrangeSystemAutomatically();
      verify_zero_block_overlaps(cw->router_view().all_blocks(),
                                 "Preset -10 Auto Arrange must have zero overlaps");
      {
        const auto& bmap = cw->router_view().all_blocks();
        localroute::Rect ring = bmap.at(1).rect;
        for (localroute::Id pid :
             {localroute::Id{1}, localroute::Id{2}, localroute::Id{3},
              localroute::Id{4}, localroute::Id{10}, localroute::Id{11},
              localroute::Id{12}}) {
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
        for (const auto& rkv : cw->router_view().all_routes()) {
          require(rkv.second.status == localroute::Status::kValid &&
                      rkv.second.points.size() >= 2,
                  "Preset -10 Auto Arrange must produce all kValid routes");
        }
      }

      // Preset -11: 3,000-node Multi-Voltage Provincial Grid
      combo->setCurrentIndex(idx11);
      QApplication::processEvents();
      require(cw->block_count() == 3000 && cw->conn_count() == 3531,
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
        const QPointF w0 = canvas->StepSmokeScreenToWorld(QPointF(0.0, 0.0));
        const QPointF w1 = canvas->StepSmokeScreenToWorld(QPointF(100.0, 0.0));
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
        canvas->StepSmokeMousePress(QPointF(150.0, -110.0), Qt::LeftButton);
        canvas->StepSmokeMouseMove(QPointF(300.0, 70.0));
        canvas->StepSmokeMouseRelease(QPointF(300.0, 70.0), Qt::LeftButton);
        require(canvas->selected_block_count() == 1u &&
                    canvas->selected_conn_count() == 2u &&
                    canvas->selected_annotation_count() == 1u,
                "P0-1: Mixed marquee must select blocks, intersecting wires, and annotations together");

        // Mixed delete must delete selected boundary wires directly without dangling stubs
        canvas->DeleteSelection();
        require(canvas->block_count() == 2u && canvas->conn_count() == 0u &&
                    canvas->StepSmokeDanglingCount() == 0u &&
                    canvas->canvas_model().annotations().empty(),
                "P0-1: Deleting mixed selection must remove selected boundary wires without dangling stubs");

        require(canvas->Undo() && canvas->block_count() == 3u &&
                    canvas->conn_count() == 2u &&
                    canvas->canvas_model().annotations().size() == 1u,
                "P0-1: Undo after mixed delete must restore blocks, wires, and annotations");

        // Single-block delete (boundary wires unselected) must preserve dangling stub creation
        canvas->StepSmokeSelectBlocks({b2});
        canvas->DeleteSelection();
        require(canvas->block_count() == 2u && canvas->StepSmokeDanglingCount() >= 1u,
                "P0-1: Deleting single block without selecting boundary wires must keep dangling behavior");

        // Ctrl+A must select all blocks, remaining conns, dangling stubs, and annotations
        canvas->StepSmokeKeyPress(Qt::Key_A, Qt::ControlModifier);
        require(canvas->selected_block_count() == 2u &&
                    canvas->selected_dangling_count() >= 1u &&
                    canvas->selected_annotation_count() == 1u,
                "P0-1: Ctrl+A must select all blocks, dangling stubs, and annotations");

        require(canvas->Undo() && canvas->block_count() == 3u &&
                    canvas->conn_count() == 2u,
                "P0-1: Undo single-block delete must restore model");
        canvas->StepSmokeKeyPress(Qt::Key_A, Qt::ControlModifier);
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
        canvas->StepSmokeSelectBlocks({s2});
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
        const std::size_t dg_before = canvas->StepSmokeDanglingCount();
        const localroute::Point orig_end = stub0.second.points.back();

        // 1) Drag dangling free end to empty canvas space & Undo
        const QPointF drag_empty(orig_end.x + 25.0, orig_end.y + 75.0);
        canvas->StepSmokeMousePress(QPointF(orig_end.x, orig_end.y), Qt::LeftButton);
        canvas->StepSmokeMouseMove(drag_empty);
        canvas->StepSmokeMouseRelease(drag_empty, Qt::LeftButton);
        auto stub1 = find_s1_stub();
        require(stub1.first && canvas->StepSmokeDanglingCount() == dg_before &&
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
        canvas->StepSmokeMousePress(QPointF(orig_end.x, orig_end.y), Qt::LeftButton);
        canvas->StepSmokeMouseMove(QPointF(s3_in.x, s3_in.y));
        canvas->StepSmokeMouseRelease(QPointF(s3_in.x, s3_in.y), Qt::LeftButton);
        require(canvas->StepSmokeDanglingCount() == dg_before - 1 &&
                    canvas->conn_count() == 1u,
                "P0-2: Dropping dangling free end onto compatible port must connect wire");
        require(canvas->Undo() &&
                    canvas->StepSmokeDanglingCount() == dg_before &&
                    canvas->conn_count() == 0u,
                "P0-2: Single Undo must revert dangling reconnect atomically");

        // 3a) Click-connect: compatible port s3:100 -> dangling free end
        canvas->ClearSelection();
        canvas->StepSmokeMousePress(QPointF(s3_in.x, s3_in.y), Qt::LeftButton);
        canvas->StepSmokeMouseRelease(QPointF(s3_in.x, s3_in.y), Qt::LeftButton);
        canvas->StepSmokeMousePress(QPointF(orig_end.x, orig_end.y), Qt::LeftButton);
        canvas->StepSmokeMouseRelease(QPointF(orig_end.x, orig_end.y), Qt::LeftButton);
        require(canvas->StepSmokeDanglingCount() == dg_before - 1 &&
                    canvas->conn_count() == 1u,
                "P0-2: Click-connect (port -> dangling free end) must create wire");
        require(canvas->Undo() &&
                    canvas->StepSmokeDanglingCount() == dg_before &&
                    canvas->conn_count() == 0u,
                "P0-2: Undo after port->dangling click-connect must succeed");

        // 3b) Click-connect: dangling free end -> compatible port s3:100
        canvas->ClearSelection();
        canvas->StepSmokeMousePress(QPointF(orig_end.x, orig_end.y), Qt::LeftButton);
        canvas->StepSmokeMouseRelease(QPointF(orig_end.x, orig_end.y), Qt::LeftButton);
        canvas->StepSmokeMousePress(QPointF(s3_in.x, s3_in.y), Qt::LeftButton);
        canvas->StepSmokeMouseRelease(QPointF(s3_in.x, s3_in.y), Qt::LeftButton);
        require(canvas->StepSmokeDanglingCount() == dg_before - 1 &&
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
        canvas->StepSmokeMousePress(trunk_probe.second, Qt::LeftButton);
        canvas->StepSmokeMouseRelease(trunk_probe.second, Qt::LeftButton);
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
        canvas->StepSmokeMousePress(sub_probe.second, Qt::LeftButton);
        canvas->StepSmokeMouseRelease(sub_probe.second, Qt::LeftButton);
        require(canvas->selected_conn_count() == 2u &&
                    canvas->highlighted_conns().count(w1) == 1u &&
                    canvas->highlighted_conns().count(w2) == 1u,
                "P0-3: Clicking level-1 sub-trunk must select {w1, w2} subtree only");

        // Click unique leaf segment of w2 -> selects w2 only, anchored near leaf2_probe
        canvas->StepSmokeMousePress(leaf2_probe.second, Qt::LeftButton);
        canvas->StepSmokeMouseRelease(leaf2_probe.second, Qt::LeftButton);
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
          const int cx = static_cast<int>(std::lround(sp.x()));
          const int cy = static_cast<int>(std::lround(sp.y()));
          for (int dy = -6; dy <= 6; ++dy) {
            for (int dx = -6; dx <= 6; ++dx) {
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

        canvas->StepSmokeSelectConns({wv});
        canvas->SetCrossStyle(CrossStyle::kTunnel);
        (void)canvas->grab();
        require(canvas->StepSmokeCrossingFadeCount() > 0u,
                "P1-1: Selecting vertical crossing wire must preserve Tunnel crossing gap");
        canvas->SetCrossStyle(CrossStyle::kHop);
        (void)canvas->grab();
        require(canvas->StepSmokeHopCount() > 0u,
                "P1-1: Selecting vertical crossing wire must preserve Hop jump arc");

        canvas->StepSmokeSelectConns({wh});
        canvas->SetCrossStyle(CrossStyle::kTunnel);
        (void)canvas->grab();
        require(canvas->StepSmokeCrossingFadeCount() > 0u,
                "P1-1: Selecting horizontal crossing wire must preserve Tunnel crossing gap");
        canvas->SetCrossStyle(CrossStyle::kHop);
        (void)canvas->grab();
        require(canvas->StepSmokeHopCount() > 0u,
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
        canvas->StepSmokeSelectConns({scalar_w});
        canvas->StepSmokeActionBarCommand(QStringLiteral("toggle_log"));
        const CanvasSignalState* sw_logged =
            canvas->canvas_model().FindSignal(scalar_w);
        const CanvasSignalState* bw_unlogged =
            canvas->canvas_model().FindSignal(bus_w);
        require(sw_logged && sw_logged->logged &&
                    (!bw_unlogged || !bw_unlogged->logged) &&
                    !canvas->compilation_visual_preview_enabled(),
                "P1-2: Signal Logging toggle must mark only selected wire without triggering global preview");

        // Ctrl+D Update Diagram infers Bus Creator output as kVirtualBus while scalar stays kScalar
        canvas->StepSmokeKeyPress(Qt::Key_D, Qt::ControlModifier);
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
        canvas->StepSmokeSelectConns({bus_w});
        canvas->StepSmokeActionBarCommand(QStringLiteral("convert_goto_from"));
        canvas->StepSmokeKeyPress(Qt::Key_D, Qt::ControlModifier);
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
            canvas->StepSmokeScreenToWorld(QPointF(500.0, 22.0));
        const localroute::Id top_blk =
            canvas->AddBlockFromTemplate(basic, top_world);
        canvas->StepSmokeSelectBlocks({top_blk});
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
        canvas->StepSmokeMousePress(QPointF(-65.0, -135.0), Qt::LeftButton);
        canvas->StepSmokeMouseMove(QPointF(70.0, 52.0));
        canvas->StepSmokeMouseRelease(QPointF(70.0, 52.0), Qt::LeftButton);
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
        canvas->StepSmokeMousePress(QPointF(0.0, -72.0), Qt::LeftButton);
        canvas->StepSmokeMouseMove(QPointF(40.0, -72.0));
        canvas->StepSmokeMouseRelease(QPointF(40.0, -72.0), Qt::LeftButton);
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
        canvas->StepSmokeKeyPress(Qt::Key_Right);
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
        canvas->StepSmokeKeyPress(Qt::Key_A, Qt::ControlModifier);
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
        canvas->StepSmokeSelectConns({w12});
        QApplication::processEvents();
        require(canvas->action_bar() && canvas->action_bar()->isVisible(),
                "Single selected wire w12 must display kSignalLine action bar");
        canvas->StepSmokeMousePress(QPointF(0.0, -72.0), Qt::LeftButton,
                                    Qt::ShiftModifier);
        canvas->StepSmokeMouseRelease(QPointF(0.0, -72.0), Qt::LeftButton,
                                      Qt::ShiftModifier);
        QApplication::processEvents();
        require(canvas->selected_conn_count() == 1u &&
                    canvas->selected_annotation_count() == 1u &&
                    canvas->action_bar() && !canvas->action_bar()->isVisible(),
                "Signal + kNote mixed selection must keep kSignalLine action bar hidden");

        // Single-Area delete must not delete another selected kNote
        canvas->StepSmokeMousePress(QPointF(0.0, -72.0), Qt::LeftButton);
        canvas->StepSmokeMouseRelease(QPointF(0.0, -72.0), Qt::LeftButton);
        require(canvas->selected_annotation_count() == 1u,
                "Clicking kNote 925 must select it");
        canvas->StepSmokeMousePress(QPointF(-20.0, -118.0), Qt::LeftButton);
        canvas->StepSmokeMouseRelease(QPointF(-20.0, -118.0), Qt::LeftButton);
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
        canvas->StepSmokeSelectBlocks({db});
        canvas->DeleteSelection();
        require(canvas->StepSmokeDanglingCount() == 1u,
                "Review P1-5: Deleting downstream block creates output dangling stub");
        const localroute::Point orig_end =
            canvas->canvas_model().dangling_signals().front().points.back();
        const localroute::Point bad_out_pin =
            canvas_geometry::PinPos(canvas->router_view().block(dc), 200);
        canvas->StepSmokeMousePress(QPointF(orig_end.x, orig_end.y),
                                    Qt::LeftButton);
        canvas->StepSmokeMouseMove(QPointF(bad_out_pin.x, bad_out_pin.y));
        canvas->StepSmokeMouseRelease(QPointF(bad_out_pin.x, bad_out_pin.y),
                                      Qt::LeftButton);
        require(canvas->StepSmokeDanglingCount() == 1u &&
                    canvas->conn_count() == 0u &&
                    std::abs(canvas->canvas_model()
                                 .dangling_signals()
                                 .front()
                                 .points.back()
                                 .x -
                             orig_end.x) < 1e-3,
                "Review P1-5: Dropping dangling free end onto incompatible pin must cancel move cleanly");

        // P1-6: Undo after deleting target cancels active click-connect & prunes stale selection
        canvas->StepSmokeMousePress(QPointF(orig_end.x, orig_end.y),
                                    Qt::LeftButton);
        canvas->StepSmokeMouseRelease(QPointF(orig_end.x, orig_end.y),
                                      Qt::LeftButton);
        // Undo deleting db removes the dangling stub while dangling click-connect was active
        require(canvas->Undo(), "Review P1-6: Undo restore of db must succeed");
        // Verify dangling stub is gone and clicking dc:100 does NOT trigger stale dangling connection
        const localroute::Point dc_in =
            canvas_geometry::PinPos(canvas->router_view().block(dc), 100);
        const std::size_t conns_after_undo = canvas->conn_count();
        canvas->StepSmokeMousePress(QPointF(dc_in.x, dc_in.y), Qt::LeftButton);
        canvas->StepSmokeMouseRelease(QPointF(dc_in.x, dc_in.y),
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
        canvas->StepSmokeMousePress(QPointF(tmp_out.x, tmp_out.y),
                                    Qt::LeftButton);
        canvas->StepSmokeMouseRelease(QPointF(tmp_out.x, tmp_out.y),
                                      Qt::LeftButton);
        require(canvas->Undo(), "Review P1-6: Undo adding tmp_src must succeed");
        canvas->StepSmokeMousePress(QPointF(dc_in.x, dc_in.y), Qt::LeftButton);
        canvas->StepSmokeMouseRelease(QPointF(dc_in.x, dc_in.y),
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
        canvas->StepSmokeMousePress(div_click, Qt::LeftButton);
        canvas->StepSmokeMouseRelease(div_click, Qt::LeftButton);
        require(canvas->selected_conn_count() == 1u &&
                    canvas->highlighted_conns().count(lw2) == 1u,
                "Review P1-7: Clicking 1.2px past solder junction must select only lw2");
        // Render so last_trimmed_hi_conns_ marks lw2 trimmed, then attempt drag at root:200 start handle
        (void)canvas->grab();
        const localroute::Point root_out =
            canvas_geometry::PinPos(canvas->router_view().block(root), 200);
        const localroute::Point l1_in =
            canvas_geometry::PinPos(canvas->router_view().block(l1), 100);
        canvas->StepSmokeMousePress(QPointF(root_out.x, root_out.y),
                                    Qt::LeftButton);
        canvas->StepSmokeMouseMove(QPointF(l1_in.x, l1_in.y));
        canvas->StepSmokeMouseRelease(QPointF(l1_in.x, l1_in.y),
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

        // Offscreen RenderPipeline SignalAndCrossingPass must also draw dimensions.
        {
          canvas::render::RenderPipeline off_pipe;
          off_pipe.AddPass(
              std::make_unique<canvas::render::GridBackgroundPass>());
          off_pipe.AddPass(
              std::make_unique<canvas::render::SignalAndCrossingPass>());
          canvas::render::RenderSceneSnapshot snap;
          snap.blocks = &canvas->router_view().all_blocks();
          snap.conns = &canvas->router_view().all_conns();
          snap.routes = &canvas->router_view().all_routes();
          snap.camera.SetZoom(1.0);
          snap.camera.SetPan(100.0, 80.0);
          snap.camera.SetViewport(800.0, 320.0, 1.0);
          canvas::core::CanvasModel off_model = canvas->canvas_model();
          snap.model = &off_model;
          off_model.set_show_signal_dimensions(false);
          const QImage off_0 = off_pipe.RenderToImage(snap, 800, 320, 1.0);
          off_model.set_show_signal_dimensions(true);
          const QImage off_1 = off_pipe.RenderToImage(snap, 800, 320, 1.0);
          require(off_1 != off_0,
                  "B2-1: Offscreen SignalAndCrossingPass must render signal dimensions when enabled");
        }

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
        canvas->StepSmokeSelectBlocks({bid});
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
        canvas->StepSmokeMousePress(QPointF(100.0, 100.0), Qt::LeftButton);
        canvas->StepSmokeMouseRelease(QPointF(100.0, 100.0), Qt::LeftButton);
        require(canvas->selected_block_count() == 1u &&
                    canvas->AreResizeHandlesVisibleForBlock(b1),
                "B2-3: Clicking b1 must show corner handles while pointer is over b1");
        canvas->StepSmokeMouseMove(QPointF(700.0, 700.0));
        require(canvas->selected_block_count() == 1u &&
                    canvas->selected_blocks().count(b1) == 1u &&
                    !canvas->AreResizeHandlesVisibleForBlock(b1),
                "B2-3: Moving pointer away must hide corner handles while keeping b1 selected");
        canvas->StepSmokeMouseMove(QPointF(100.0, 100.0));
        require(canvas->AreResizeHandlesVisibleForBlock(b1),
                "B2-3: Moving pointer back over b1 must show corner handles again");

        // Now test mixed multi-selection outer box edge drag ({b1, b2, note})
        canvas->StepSmokeKeyPress(Qt::Key_A, Qt::ControlModifier);
        require(canvas->HasMultiSelectionBoxForTest() &&
                    canvas->selected_block_count() == 2u &&
                    canvas->selected_annotation_count() == 1u,
                "B2-3: Ctrl+A must create mixed multi-selection box");
        localroute::Rect sel_bounds{};
        require(canvas->StepSmokeSelectionWorldBounds(&sel_bounds),
                "B2-3: Expected valid selection bounds");
        const QPointF edge_press_world(
            (sel_bounds.l + sel_bounds.r) * 0.5, sel_bounds.t - 4.0);
        const localroute::Rect b1_r0 = canvas->router_view().block(b1).rect;
        const localroute::Rect b2_r0 = canvas->router_view().block(b2).rect;
        const localroute::Rect note_r0 =
            canvas->canvas_model().annotations().front().rect;

        canvas->StepSmokeMousePress(edge_press_world, Qt::LeftButton);
        canvas->StepSmokeMouseMove(edge_press_world + QPointF(40.0, 25.0));
        canvas->StepSmokeMouseRelease(edge_press_world + QPointF(40.0, 25.0),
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
        canvas->StepSmokeMousePress(QPointF(100.0, 100.0), Qt::LeftButton);
        canvas->StepSmokeMouseRelease(QPointF(100.0, 100.0), Qt::LeftButton);
        require(canvas->selected_block_count() == 1u &&
                    canvas->selected_blocks().count(b1) == 1u &&
                    !canvas->AreResizeHandlesVisibleForBlock(b1),
                "B2-4: Selecting block while canvas locked must inspect selection without resize handles");

        // Attempt drag, delete, arrange, inline edit — all must be blocked
        canvas->StepSmokeMousePress(QPointF(100.0, 100.0), Qt::LeftButton);
        canvas->StepSmokeMouseMove(QPointF(180.0, 160.0));
        canvas->StepSmokeMouseRelease(QPointF(180.0, 160.0), Qt::LeftButton);
        canvas->DeleteSelection();
        canvas->ArrangeSystemAutomatically();
        canvas->StepSmokeKeyPress(Qt::Key_F2);
        require(canvas->block_count() == 2u && canvas->conn_count() == 1u &&
                    std::abs(canvas->router_view().block(b1).rect.l - b1_orig.l) < 1e-6 &&
                    !canvas->has_inline_editor(),
                "B2-4: Locked canvas state must block drag, delete, arrange, and inline editing");
        (void)cid;

        // Wheel zoom must still work
        const double z0 = canvas->zoom();
        canvas->StepSmokeWheel(QPointF(100.0, 100.0), 120);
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
        canvas->StepSmokeMousePress(QPointF(100.0, 100.0), Qt::LeftButton);
        canvas->StepSmokeMouseMove(QPointF(150.0, 100.0));
        canvas->StepSmokeMouseRelease(QPointF(150.0, 100.0), Qt::LeftButton);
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
        canvas->StepSmokeMousePress(QPointF(50.0, 50.0), Qt::LeftButton);
        canvas->StepSmokeMouseRelease(QPointF(50.0, 50.0), Qt::LeftButton);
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
        const QPointF vp_center = canvas->StepSmokeScreenToWorld(
            QPointF(canvas->width() * 0.5, canvas->height() * 0.5));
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
        canvas->StepSmokeSelectBlocks({rb1});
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
        canvas->StepSmokeActionBarCommand(QStringLiteral("comment_out"));
        canvas->StepSmokeActionBarCommand(QStringLiteral("flip_name"));
        canvas->StepSmokeActionBarCommand(QStringLiteral("toggle_bus_notation"));
        require(canvas->editor_palette() != nullptr,
                "Review P0-2: editor_palette must exist");
        canvas->editor_palette()->SetActiveTool(PaletteTool::kArea);
        canvas->StepSmokeMousePress(QPointF(10.0, 10.0), Qt::LeftButton);
        canvas->StepSmokeMouseMove(QPointF(90.0, 70.0));
        canvas->StepSmokeMouseRelease(QPointF(90.0, 70.0), Qt::LeftButton);
        canvas->editor_palette()->SetActiveTool(PaletteTool::kPointer);
        const auto* rb1_vis = canvas->canvas_model().FindBlock(rb1);
        require(canvas->conn_count() == 1u &&
                    canvas->StepSmokeAreaCount() == 0u &&
                    canvas->undo_count() == undo_before_lock &&
                    std::abs(canvas->router_view().block(rb1).rect.l - rb1_r0.l) < 1e-6 &&
                    canvas->router_view().all_routes().at(rw).points.size() == rw_pts0.size() &&
                    rb1_vis && !rb1_vis->commented_out &&
                    rb1_vis->name_placement == NamePlacement::kBelow,
                "Review P0-2: Canvas lock must block AutoRoute, ClearWires, Fit, ActionBar, and Area tool");

        // Mid-drag lock must atomically roll back position and avoid undo push
        win.canvas_lock_action()->setChecked(false);
        QApplication::processEvents();
        canvas->StepSmokeMousePress(QPointF(60.0, 80.0), Qt::LeftButton);
        canvas->StepSmokeMouseMove(QPointF(120.0, 130.0));
        require(canvas->router_view().block(rb1).rect.l > rb1_r0.l + 10.0,
                "Review P1-2: Precondition active drag moved block before locking");
        win.canvas_lock_action()->setChecked(true);
        QApplication::processEvents();
        canvas->StepSmokeMouseRelease(QPointF(120.0, 130.0), Qt::LeftButton);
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
        canvas->StepSmokeKeyPress(Qt::Key_A, Qt::ControlModifier);
        require(canvas->selected_block_count() == 0u &&
                    canvas->selected_annotation_count() == 2u &&
                    canvas->HasMultiSelectionBoxForTest(),
                "Review P1-1: Selecting 2 annotations without blocks must form multi-selection box");
        localroute::Rect ann_bounds{};
        require(canvas->StepSmokeSelectionWorldBounds(&ann_bounds),
                "Review P1-1: Must compute world bounds for annotation-only multi-selection");
        const QPointF ann_edge(
            (ann_bounds.l + ann_bounds.r) * 0.5, ann_bounds.t - 4.0);
        canvas->StepSmokeMousePress(ann_edge, Qt::LeftButton);
        canvas->StepSmokeMouseMove(ann_edge + QPointF(30.0, 20.0));
        canvas->StepSmokeMouseRelease(ann_edge + QPointF(30.0, 20.0),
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
        canvas->StepSmokeKeyPress(Qt::Key_A, Qt::ControlModifier);
        localroute::Rect mix_bounds{};
        require(canvas->HasMultiSelectionBoxForTest() &&
                    canvas->StepSmokeSelectionWorldBounds(&mix_bounds),
                "Review P0-2: Mixed multi-selection box must exist before canvas-lock drag test");
        win.canvas_lock_action()->setChecked(true);
        QApplication::processEvents();
        const QPointF mix_edge(
            (mix_bounds.l + mix_bounds.r) * 0.5, mix_bounds.t - 4.0);
        canvas->StepSmokeMousePress(mix_edge, Qt::LeftButton);
        canvas->StepSmokeMouseMove(mix_edge + QPointF(35.0, 25.0));
        canvas->StepSmokeMouseRelease(mix_edge + QPointF(35.0, 25.0),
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
        canvas->StepSmokeSelectConns({go_d_in});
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

    // UI Batch 3: Continuous zoom up to 1000%, cosmetic line widths & soft shadows,
    // two-pass signal/arrow highlighting, live marquee, outside outlines, & font quality.
    {
      MainWindow b3_win(0);
      b3_win.resize(1280, 800);
      b3_win.show();
      QApplication::processEvents();
      CanvasWidget* b3c = b3_win.canvas_widget();
      require(b3c != nullptr, "Batch 3: canvas widget must exist");
      b3c->SetHudVisible(false);
      InteractionConfig b3_ic = b3c->interaction_config();
      b3_ic.minimap_mode = canvas::core::MinimapMode::kOff;
      b3c->ApplyInteractionConfig(b3_ic);
      require(std::abs(b3c->interaction_config().maximum_zoom - 10.0) < 1e-9,
              "Batch 3: maximum_zoom default must be 10.0 (1000%)");

      BlockTemplate u_tmpl;
      u_tmpl.name = QStringLiteral("GainNode");
      u_tmpl.block_name = QStringLiteral("GainNode");
      u_tmpl.shape = BlockShape::kStandardRect;
      u_tmpl.left_pins = 1;
      u_tmpl.right_pins = 1;
      u_tmpl.width = 64.0;
      u_tmpl.height = 48.0;

      // 3.1: Continuous zoom levels & cosmetic width + screen-constant soft shadow
      b3c->LoadTopology(0);
      const localroute::Id zb1 =
          b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 0.0));
      b3c->ClearSelection();
      b3c->ResetLocalView();
      QApplication::processEvents();

      auto pixel_at_screen = [](const QImage& img, double sx, double sy) {
        const qreal dpr = img.devicePixelRatio();
        const int px = std::clamp(static_cast<int>(std::floor(sx * dpr)), 0,
                                  img.width() - 1);
        const int py = std::clamp(static_cast<int>(std::floor(sy * dpr)), 0,
                                  img.height() - 1);
        return img.pixelColor(px, py);
      };
      auto measure_dark_vertical_px = [&](const QImage& img, double sx,
                                          double sy_center) -> double {
        const qreal dpr = img.devicePixelRatio();
        const int px = std::clamp(static_cast<int>(std::lround(sx * dpr)), 0,
                                  img.width() - 1);
        const int half_scan = static_cast<int>(std::ceil(8.0 * dpr));
        const int cy = static_cast<int>(std::lround(sy_center * dpr));
        int dark_px = 0;
        for (int dy = -half_scan; dy <= half_scan; ++dy) {
          const int py = std::clamp(cy + dy, 0, img.height() - 1);
          const QColor c = img.pixelColor(px, py);
          if (c.red() < 100 && c.green() < 100 && c.blue() < 100) {
            ++dark_px;
          }
        }
        return static_cast<double>(dark_px) / dpr;
      };

      const double zoom_samples[] = {0.73, 1.0, 2.65, 4.0, 10.0};
      for (double z : zoom_samples) {
        b3c->StepSmokeSetZoomKeepingCenter(z);
        QApplication::processEvents();
        require(std::abs(b3c->zoom() - z) < 1e-6,
                "Batch 3: Continuous zoom up to 10.0 must apply without clamp or jump");
      }

      const localroute::Rect zb1_rect = b3c->router_view().block(zb1).rect;
      for (double z : {1.0, 2.65, 10.0}) {
        b3c->StepSmokeSetZoomKeepingCenter(z);
        QApplication::processEvents();
        const QImage zimg = b3c->grab().toImage();
        const QPointF top_edge = b3c->StepSmokeWorldToScreen(
            QPointF((zb1_rect.l + zb1_rect.r) * 0.5, zb1_rect.t));
        const double border_px =
            measure_dark_vertical_px(zimg, top_edge.x(), top_edge.y());
        require(border_px >= 0.5 && border_px <= 5.0,
                "Batch 3: Cosmetic block border must stay within [0.5, 5.0] logical px at any zoom");

        const QPointF right_shadow_probe = b3c->StepSmokeWorldToScreen(QPointF(
            zb1_rect.r, zb1_rect.t + (zb1_rect.b - zb1_rect.t) * 0.8));
        const double sh_scale = canvas::render::ComputeSoftShadowScale(z);
        const QColor near_shadow = pixel_at_screen(
            zimg, right_shadow_probe.x() + 2.5 * sh_scale,
            right_shadow_probe.y());
        const QColor far_bg_a = pixel_at_screen(
            zimg, right_shadow_probe.x() + 14.0 * sh_scale,
            right_shadow_probe.y());
        const QColor far_bg_b = pixel_at_screen(
            zimg, right_shadow_probe.x() + 15.0 * sh_scale,
            right_shadow_probe.y() + 1.0);
        const bool far_clean =
            (far_bg_a.red() >= 253 && far_bg_a.green() >= 253 &&
             far_bg_a.blue() >= 253) ||
            (far_bg_b.red() >= 253 && far_bg_b.green() >= 253 &&
             far_bg_b.blue() >= 253);
        require(near_shadow.red() < 252 && far_clean,
                "Batch 3: Soft shadow must scale smoothly with zoom and never diverge at 1000% zoom");
      }

      // 3.2: Scalar wire thickness at 10x + selected block outside outline + font quality
      b3c->LoadTopology(0);
      const localroute::Id wb1 =
          b3c->AddBlockFromTemplate(u_tmpl, QPointF(-68.0, 0.0));
      const localroute::Id wb2 =
          b3c->AddBlockFromTemplate(u_tmpl, QPointF(68.0, 0.0));
      const localroute::Id ww1 = b3c->AddWire(wb1, 200, wb2, 100);
      b3c->ClearSelection();
      b3c->ResetLocalView();
      b3c->StepSmokeSetZoomKeepingCenter(10.0);
      QApplication::processEvents();
      {
        const QImage wimg_10x = b3c->grab().toImage();
        const QPointF w_mid = b3c->StepSmokeWorldToScreen(QPointF(0.0, 0.0));
        const double wire_px_10x =
            measure_dark_vertical_px(wimg_10x, w_mid.x(), w_mid.y());
        require(wire_px_10x >= 0.5 && wire_px_10x <= 2.5,
                "Batch 3: Scalar signal wire must stay crisp cosmetic ~1px at 1000% zoom");
      }

      // Verify selected block outer blue outline does not cover black border
      b3c->ResetLocalView();
      b3c->StepSmokeSelectBlocks({wb1});
      b3c->StepSmokeSetZoomKeepingCenter(2.0);
      QApplication::processEvents();
      {
        const QImage simg = b3c->grab().toImage();
        const localroute::Rect wb1_r = b3c->router_view().block(wb1).rect;
        const QPointF top_mid = b3c->StepSmokeWorldToScreen(
            QPointF((wb1_r.l + wb1_r.r) * 0.5, wb1_r.t));
        const QColor black_edge = pixel_at_screen(simg, top_mid.x(), top_mid.y());
        const QColor outer_blue =
            pixel_at_screen(simg, top_mid.x(), top_mid.y() - 2.4);
        require(black_edge.red() < 110 && black_edge.green() < 110 &&
                    black_edge.blue() < 110 &&
                    outer_blue.blue() > outer_blue.red() + 60,
                "Batch 3: Block selection outline must hug outside black border without covering it");
      }

      // Verify two-pass selected wire (pure rgb(0,0,0) core inside pure non-gradient
      // [5, 9] px blue halo), black-core blue-bordered arrow, and no static endpoint circles
      b3c->ResetLocalView();
      b3c->StepSmokeSelectConns({ww1});
      b3c->StepSmokeSetZoomKeepingCenter(2.0);
      b3c->StepSmokeMouseMove(QPointF(0.0, -120.0));
      QApplication::processEvents();
      require(b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kConn &&
                  b3c->reference_conn_id() == ww1 &&
                  !b3c->IsReferenceConnEnhancedForTest(ww1) &&
                  !b3c->ShouldDrawReferenceBlockBracketsForTest(),
              "Batch 3: Single selected wire must set kConn ref without multi-select enhancement");
      const auto count_blue_halo_span = [&](const QImage& img, double sx,
                                            double sy_center) -> double {
        const qreal dpr = img.devicePixelRatio();
        const int px = std::clamp(static_cast<int>(std::lround(sx * dpr)), 0,
                                  img.width() - 1);
        const int cy = static_cast<int>(std::lround(sy_center * dpr));
        const int scan = static_cast<int>(std::ceil(12.0 * dpr));
        int blue_cnt = 0;
        for (int dy = -scan; dy <= scan; ++dy) {
          const int py = std::clamp(cy + dy, 0, img.height() - 1);
          const QColor c = img.pixelColor(px, py);
          if (c.blue() > c.red() + 50 && c.blue() > 140) {
            ++blue_cnt;
          }
        }
        return static_cast<double>(blue_cnt) / dpr;
      };
      const auto check_crisp_selected_wire =
          [&](const QImage& img, double sx, double sy_center,
              int expected_side_px, const char* err_msg) {
        const qreal dpr = img.devicePixelRatio();
        const int idpr = std::max(1, static_cast<int>(std::lround(dpr)));
        const int px = std::clamp(static_cast<int>(std::lround(sx * dpr)), 0,
                                  img.width() - 1);
        const int cy = static_cast<int>(std::lround(sy_center * dpr));
        const int scan = 10 * idpr;
        int black_cnt = 0;
        int first_black = scan + 1;
        int last_black = -scan - 1;
        int gradient_cnt = 0;
        std::vector<int> blue_rows;
        for (int dy = -scan; dy <= scan; ++dy) {
          const int py = std::clamp(cy + dy, 0, img.height() - 1);
          const QColor c = img.pixelColor(px, py);
          if (c.red() == 0 && c.green() == 0 && c.blue() == 0) {
            ++black_cnt;
            first_black = std::min(first_black, dy);
            last_black = std::max(last_black, dy);
          } else if (c.red() == 51 && c.green() == 153 && c.blue() == 255) {
            blue_rows.push_back(dy);
          } else if (c.red() == 255 && c.green() == 255 && c.blue() == 255) {
            // Pure white background
          } else {
            ++gradient_cnt;
          }
        }
        int blue_above = 0;
        int blue_below = 0;
        for (int dy : blue_rows) {
          if (dy < first_black) ++blue_above;
          if (dy > last_black) ++blue_below;
        }
        const int total_halo_logical =
            1 + (blue_above + blue_below) / idpr;
        require(gradient_cnt == 0 && black_cnt == idpr &&
                    blue_above == expected_side_px * idpr &&
                    blue_below == expected_side_px * idpr &&
                    total_halo_logical >= 5 && total_halo_logical <= 9,
                err_msg);
      };

      double single_wire_blue_span = 0.0;
      {
        const QImage wsel_img = b3c->grab().toImage();
        const QPointF w_mid = b3c->StepSmokeWorldToScreen(QPointF(0.0, 0.0));
        check_crisp_selected_wire(
            wsel_img, w_mid.x(), w_mid.y(), 2,
            "Batch 3: Selected wire at 2x must have 1px rgb(0,0,0) core and non-gradient 5px halo");
        single_wire_blue_span =
            count_blue_halo_span(wsel_img, w_mid.x(), w_mid.y());

        // Check static endpoint circles are NOT drawn on selected wire when unhovered
        const localroute::Rect wb1_r = b3c->router_view().block(wb1).rect;
        const localroute::Rect wb2_r = b3c->router_view().block(wb2).rect;
        const QPointF src_pt =
            b3c->StepSmokeWorldToScreen(QPointF(wb1_r.r, 0.0));
        const QPointF dst_pt =
            b3c->StepSmokeWorldToScreen(QPointF(wb2_r.l, 0.0));
        auto has_black_core_near = [&](const QImage& img, double sx,
                                       double sy) -> bool {
          const qreal dpr = img.devicePixelRatio();
          const int px = std::clamp(static_cast<int>(std::lround(sx * dpr)), 0,
                                    img.width() - 1);
          const int cy = static_cast<int>(std::lround(sy * dpr));
          const int span = std::max(1, static_cast<int>(std::lround(dpr)));
          for (int dy = -span; dy <= span; ++dy) {
            const QColor c =
                img.pixelColor(px, std::clamp(cy + dy, 0, img.height() - 1));
            if (c.red() == 0 && c.green() == 0 && c.blue() == 0) return true;
          }
          return false;
        };
        auto has_dark_ink_near = [&](const QImage& img, double sx,
                                     double sy) -> bool {
          const qreal dpr = img.devicePixelRatio();
          const int px = std::clamp(static_cast<int>(std::lround(sx * dpr)), 0,
                                    img.width() - 1);
          const int cy = static_cast<int>(std::lround(sy * dpr));
          const int span = std::max(1, static_cast<int>(std::lround(dpr)));
          for (int dy = -span; dy <= span; ++dy) {
            const QColor c =
                img.pixelColor(px, std::clamp(cy + dy, 0, img.height() - 1));
            if (c.red() < 60 && c.green() < 60 && c.blue() < 60) return true;
          }
          return false;
        };
        const QColor src_outer =
            pixel_at_screen(wsel_img, src_pt.x() + 3.0, src_pt.y() - 4.0);
        const bool src_outer_has_ref_ring =
            (src_outer.blue() > src_outer.red() + 40 &&
             src_outer.green() < 140 && src_outer.red() < 100);
        require(has_black_core_near(wsel_img, src_pt.x() + 2.0, src_pt.y()) &&
                    !src_outer_has_ref_ring &&
                    has_dark_ink_near(wsel_img, dst_pt.x() - 2.0, dst_pt.y()),
                "Batch 3: Unhovered selected wire must not draw static endpoint circles");

        // Hovering connected source pin must reveal endpoint reattach circle
        b3c->StepSmokeMouseMove(QPointF(wb1_r.r, 0.0));
        QApplication::processEvents();
        const QImage whov_img = b3c->grab().toImage();
        const QColor hov_center =
            pixel_at_screen(whov_img, src_pt.x() + 1.0, src_pt.y());
        bool found_hov_ring = false;
        const qreal hdpr = whov_img.devicePixelRatio();
        const int hcx = static_cast<int>(std::lround(src_pt.x() * hdpr));
        const int hcy = static_cast<int>(std::lround(src_pt.y() * hdpr));
        for (int dx = 0; dx <= static_cast<int>(7 * hdpr); ++dx) {
          for (int dy = -static_cast<int>(6 * hdpr);
               dy <= -static_cast<int>(2 * hdpr); ++dy) {
            const QColor rc = whov_img.pixelColor(
                std::clamp(hcx + dx, 0, whov_img.width() - 1),
                std::clamp(hcy + dy, 0, whov_img.height() - 1));
            if (rc.blue() > rc.red() + 60 && rc.red() < 120) {
              found_hov_ring = true;
              break;
            }
          }
          if (found_hov_ring) break;
        }
        require(hov_center.red() > 220 && hov_center.green() > 220 &&
                    hov_center.blue() > 220 && found_hov_ring,
                "Batch 3: Hovering connected pin on selected wire must show endpoint circle");
        b3c->StepSmokeMouseMove(QPointF(0.0, -120.0));
        QApplication::processEvents();

        // Check crisp non-gradient solid halo at 100%, 400%, and 1000% integer zooms
        for (const std::pair<double, int> z_side :
             {std::make_pair(1.0, 2), std::make_pair(4.0, 3),
              std::make_pair(10.0, 3)}) {
          b3c->StepSmokeSetZoomKeepingCenter(z_side.first);
          QApplication::processEvents();
          const QImage zsel_img = b3c->grab().toImage();
          const QPointF zw_mid = b3c->StepSmokeWorldToScreen(QPointF(0.0, 0.0));
          check_crisp_selected_wire(
              zsel_img, zw_mid.x(), zw_mid.y(), z_side.second,
              "Batch 3: Selected wire across integer zooms [1x..10x] must stay pure black core + solid 5..7px halo");
        }
        b3c->StepSmokeSetZoomKeepingCenter(2.0);
        QApplication::processEvents();

        // Check arrow at right pin of ww1 (world x = 36.0, y = 0.0 -> body 8px wide at 2x = 16px)
        const double pin_x = wb2_r.l;
        const QPointF arr_center =
            b3c->StepSmokeWorldToScreen(QPointF(pin_x - 3.5, 0.0));
        const QColor arr_core =
            pixel_at_screen(wsel_img, arr_center.x(), arr_center.y());
        bool found_arrow_blue_edge = false;
        const qreal dpr = wsel_img.devicePixelRatio();
        const int apx = std::clamp(
            static_cast<int>(std::lround(arr_center.x() * dpr)), 0,
            wsel_img.width() - 1);
        const int apy = static_cast<int>(std::lround(arr_center.y() * dpr));
        for (int dy = -static_cast<int>(10 * dpr);
             dy <= static_cast<int>(10 * dpr); ++dy) {
          const int py = std::clamp(apy + dy, 0, wsel_img.height() - 1);
          const QColor c = wsel_img.pixelColor(apx, py);
          if (c.blue() > c.red() + 50 && c.blue() > 140) {
            found_arrow_blue_edge = true;
            break;
          }
        }
        require(arr_core.red() < 90 && arr_core.green() < 90 &&
                    arr_core.blue() < 90 && found_arrow_blue_edge,
                "Batch 3: Selected wire arrowhead must keep solid black core with outer blue outline");

        // 3.2b: SumCircle curved-boundary gap test: zoom-responsive arrow halo,
        // zero flat wire-halo protrusion past arrow tip, and unbroken black core.
        b3c->LoadTopology(0);
        BlockTemplate sum_tmpl = u_tmpl;
        sum_tmpl.name = QStringLiteral("Sum");
        sum_tmpl.block_name = QStringLiteral("Sum");
        sum_tmpl.kind = BlockKind::kSum;
        sum_tmpl.shape = BlockShape::kSumCircle;
        sum_tmpl.main_parameter = QStringLiteral("++");
        sum_tmpl.left_pins = 2;
        sum_tmpl.right_pins = 1;
        sum_tmpl.width = 96.0;
        sum_tmpl.height = 96.0;
        const localroute::Id sum_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-80.0, -24.0));
        const localroute::Id sum_dst =
            b3c->AddBlockFromTemplate(sum_tmpl, QPointF(100.0, 0.0));
        const localroute::Id sum_w = b3c->AddWire(sum_src, 200, sum_dst, 100);
        b3c->ResetLocalView();
        b3c->StepSmokeSelectConns({sum_w});
        b3c->StepSmokeMouseMove(QPointF(0.0, -180.0));

        const localroute::Rect sum_dst_r = b3c->router_view().block(sum_dst).rect;
        const double sum_tip_x = sum_dst_r.l;
        const double sum_tip_y =
            sum_dst_r.t + 0.25 * (sum_dst_r.b - sum_dst_r.t);

        auto measure_arrow_wrap_side = [&](const QImage& img, double sx,
                                           double sy) -> double {
          const qreal img_dpr = img.devicePixelRatio();
          const int px = std::clamp(static_cast<int>(std::lround(sx * img_dpr)),
                                    0, img.width() - 1);
          const int cy = static_cast<int>(std::lround(sy * img_dpr));
          const int scan = static_cast<int>(std::ceil(28.0 * img_dpr));
          int blue_above = 0;
          for (int dy = 1; dy <= scan; ++dy) {
            const int py = std::clamp(cy - dy, 0, img.height() - 1);
            const QColor c = img.pixelColor(px, py);
            if (c.blue() > c.red() + 50 && c.blue() > 140) ++blue_above;
          }
          return static_cast<double>(blue_above) / img_dpr;
        };

        b3c->StepSmokeSetZoomKeepingCenter(1.0);
        QApplication::processEvents();
        const QImage sum_img_1x = b3c->grab().toImage();
        const QPointF arr_mid_1x =
            b3c->StepSmokeWorldToScreen(QPointF(sum_tip_x - 4.0, sum_tip_y));
        const double wrap_1x =
            measure_arrow_wrap_side(sum_img_1x, arr_mid_1x.x(), arr_mid_1x.y());

        b3c->StepSmokeSetZoomKeepingCenter(4.0);
        QApplication::processEvents();
        const QImage sum_img_4x = b3c->grab().toImage();
        const QPointF arr_mid_4x =
            b3c->StepSmokeWorldToScreen(QPointF(sum_tip_x - 4.0, sum_tip_y));
        const double wrap_4x =
            measure_arrow_wrap_side(sum_img_4x, arr_mid_4x.x(), arr_mid_4x.y());
        require(wrap_1x >= 1.5 && wrap_4x >= 3.5 && wrap_4x > wrap_1x + 1.0,
                "Batch 3: Selected arrow outer blue halo must scale up with zoom (4x > 1x)");

        // White gap in front of SumCircle top-left pin (world x=52.0 .. 58.43, y=-24.0):
        // With Qt::RoundJoin, outer arrow margin is 4px @ 4x; verify clean taper to 0 by +6px.
        const QPointF sum_tip_4x =
            b3c->StepSmokeWorldToScreen(QPointF(sum_tip_x, sum_tip_y));
        const double span_front_1 = count_blue_halo_span(
            sum_img_4x, sum_tip_4x.x() + 1.0, sum_tip_4x.y());
        const double span_front_3 = count_blue_halo_span(
            sum_img_4x, sum_tip_4x.x() + 3.0, sum_tip_4x.y());
        const double span_front_6 = count_blue_halo_span(
            sum_img_4x, sum_tip_4x.x() + 6.0, sum_tip_4x.y());
        require(span_front_1 > span_front_3 && span_front_3 > span_front_6 &&
                    span_front_6 <= 0.5,
                "Batch 3: Wire highlight must not protrude as a flat bar past arrowhead into SumCircle gap");

        // Verify 1px black wire core stays continuous across arrowhead base (world x=sum_tip_x-8.0).
        for (double wx = sum_tip_x - 9.5; wx <= sum_tip_x - 6.5; wx += 0.5) {
          const QPointF bp =
              b3c->StepSmokeWorldToScreen(QPointF(wx, sum_tip_y));
          require(has_dark_ink_near(sum_img_4x, bp.x(), bp.y()),
                  "Batch 3: Selected wire black core must cross arrowhead base cleanly without blue seam");
        }

        // 3.2c: Regression checks for the 5 signal/arrow fidelity fixes:
        // (1) Arrowhead exact mirror symmetry wrt 1px wire axis at 100% and 175%
        // (2) Zero 1px corner gap on orthogonal bends at 175%
        // (3) Physical wires default to pure black 1px and uniform H/V width at 135%/175%
        // (4) Rounded highlight pens (Qt::RoundCap + Qt::RoundJoin) & rounded outer corner
        require(!b3c->physical_domains_color_enabled(),
                "Batch 3: physical_domains_color_enabled default must be false");
        {
          const QPen w_pen = canvas::render::MakeSelectedWireHaloPen(
              QColor(51, 153, 255), 2.0, false);
          const QPen a_pen = canvas::render::MakeSelectedArrowHaloPen(
              QColor(51, 153, 255), 2.0, false);
          require(w_pen.capStyle() == Qt::RoundCap &&
                      w_pen.joinStyle() == Qt::RoundJoin &&
                      a_pen.capStyle() == Qt::RoundCap &&
                      a_pen.joinStyle() == Qt::RoundJoin,
                  "Batch 3: Highlight wire & arrow pens must use Qt::RoundCap + Qt::RoundJoin");
        }

        // (1) Unselected horizontal arrowhead mirror symmetry at 100% and 175%
        b3c->LoadTopology(0);
        const localroute::Id sym_l =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-80.0, 0.0));
        const localroute::Id sym_r =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(80.0, 0.0));
        b3c->AddWire(sym_l, 200, sym_r, 100);
        b3c->ClearSelection();
        b3c->ResetLocalView();
        const double sym_tip_x = b3c->router_view().block(sym_r).rect.l;
        for (double z : {1.0, 1.75}) {
          b3c->StepSmokeSetZoomKeepingCenter(z);
          QApplication::processEvents();
          const QImage sym_img = b3c->grab().toImage();
          const qreal sdpr = sym_img.devicePixelRatio();
          const int sidpr = std::max(1, static_cast<int>(std::lround(sdpr)));
          for (double back : {3.0, 5.5}) {
            const QPointF sp =
                b3c->StepSmokeWorldToScreen(QPointF(sym_tip_x - back, 0.0));
            const int px = std::clamp(static_cast<int>(std::lround(sp.x() * sdpr)),
                                      0, sym_img.width() - 1);
            const int iy = static_cast<int>(std::lround(sp.y()));
            int dark_top = 0;
            int dark_bot = 0;
            for (int d = 1; d <= 12 * sidpr; ++d) {
              const int py_top = std::clamp(iy * sidpr - d, 0, sym_img.height() - 1);
              const int py_bot = std::clamp(iy * sidpr + sidpr - 1 + d, 0,
                                            sym_img.height() - 1);
              const QColor ct = sym_img.pixelColor(px, py_top);
              const QColor cb = sym_img.pixelColor(px, py_bot);
              require(std::abs(ct.red() - cb.red()) <= 2 &&
                          std::abs(ct.green() - cb.green()) <= 2 &&
                          std::abs(ct.blue() - cb.blue()) <= 2,
                      "Batch 3: Orthogonal arrowhead must be mirror-symmetric across 1px wire axis at 100%/175%");
              if (ct.red() < 120) ++dark_top;
              if (cb.red() < 120) ++dark_bot;
            }
            const int min_wing = (back >= 5.0 ? 2 : 1) * sidpr;
            require(dark_top >= min_wing && dark_top == dark_bot,
                    "Batch 3: Symmetric arrow wings must contain equal dark pixel counts");
          }
        }

        // (2) Control/scalar orthogonal Z/L-bend wire at 135% and 175%:
        //     fixed 1px pure black with zero 1px corner gap.
        b3c->LoadTopology(0);
        const localroute::Id c_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-100.0, -40.0));
        const localroute::Id c_dst =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(100.0, 40.0));
        const localroute::Id c_cid = b3c->AddWire(c_src, 200, c_dst, 100);
        const auto& c_pts = b3c->router_view().route(c_cid).points;
        require(c_pts.size() >= 3,
                "Batch 3: Offset control blocks must produce multi-segment orthogonal bend");
        localroute::Point corner_pt{};
        localroute::Point h_mid{};
        localroute::Point v_mid{};
        bool found_hv_corner = false;
        for (std::size_t i = 1; i + 1 < c_pts.size(); ++i) {
          const localroute::Point& a = c_pts[i - 1];
          const localroute::Point& b = c_pts[i];
          const localroute::Point& c = c_pts[i + 1];
          const bool ab_h = std::abs(a.y - b.y) <= 1e-3 && std::abs(a.x - b.x) > 10.0;
          const bool bc_v = std::abs(b.x - c.x) <= 1e-3 && std::abs(b.y - c.y) > 10.0;
          const bool ab_v = std::abs(a.x - b.x) <= 1e-3 && std::abs(a.y - b.y) > 10.0;
          const bool bc_h = std::abs(b.y - c.y) <= 1e-3 && std::abs(b.x - c.x) > 10.0;
          if (ab_h && bc_v) {
            corner_pt = b;
            h_mid = {(a.x + b.x) * 0.5, a.y};
            v_mid = {b.x, (b.y + c.y) * 0.5};
            found_hv_corner = true;
            break;
          }
          if (ab_v && bc_h) {
            corner_pt = b;
            v_mid = {a.x, (a.y + b.y) * 0.5};
            h_mid = {(b.x + c.x) * 0.5, b.y};
            found_hv_corner = true;
            break;
          }
        }
        require(found_hv_corner,
                "Batch 3: Control route must expose an orthogonal H/V corner");

        b3c->ClearSelection();
        b3c->ResetLocalView();
        for (double z : {1.35, 1.75}) {
          b3c->StepSmokeSetZoomKeepingCenter(z);
          QApplication::processEvents();
          const QImage pimg = b3c->grab().toImage();
          const qreal pdpr = pimg.devicePixelRatio();
          const int pidpr = std::max(1, static_cast<int>(std::lround(pdpr)));
          const QPointF c_scr =
              b3c->StepSmokeWorldToScreen(QPointF(corner_pt.x, corner_pt.y));
          const int cix = static_cast<int>(std::lround(c_scr.x()));
          const int ciy = static_cast<int>(std::lround(c_scr.y()));
          const QColor c_px = pimg.pixelColor(
              std::clamp(cix * pidpr, 0, pimg.width() - 1),
              std::clamp(ciy * pidpr, 0, pimg.height() - 1));
          require(c_px == QColor(0, 0, 0),
                  "Batch 3: Control orthogonal corner at 135%/175% must have zero 1px gap and pure black");

          const QPointF hm_scr =
              b3c->StepSmokeWorldToScreen(QPointF(h_mid.x, h_mid.y));
          const int hpx = std::clamp(static_cast<int>(std::lround(hm_scr.x() * pdpr)),
                                     0, pimg.width() - 1);
          const int hiy = static_cast<int>(std::lround(hm_scr.y()));
          int h_black = 0;
          for (int dy = -4 * pidpr; dy <= 4 * pidpr; ++dy) {
            const QColor c = pimg.pixelColor(
                hpx, std::clamp(hiy * pidpr + dy, 0, pimg.height() - 1));
            if (c == QColor(0, 0, 0)) ++h_black;
          }
          const QPointF vm_scr =
              b3c->StepSmokeWorldToScreen(QPointF(v_mid.x, v_mid.y));
          const int vix = static_cast<int>(std::lround(vm_scr.x()));
          const int vpy = std::clamp(static_cast<int>(std::lround(vm_scr.y() * pdpr)),
                                     0, pimg.height() - 1);
          int v_black = 0;
          for (int dx = -4 * pidpr; dx <= 4 * pidpr; ++dx) {
            const QColor c = pimg.pixelColor(
                std::clamp(vix * pidpr + dx, 0, pimg.width() - 1), vpy);
            if (c == QColor(0, 0, 0)) ++v_black;
          }
          require(h_black == pidpr && v_black == pidpr,
                  "Batch 3: Control wire H and V segments at 135%/175% must both be strictly 1px wide");
        }

        // (3) Electrical/physical wire zoom sync, equal H/V thickness, default pure black,
        //     domain color toggle, and seamless collinear alignment with borderless symbol leads.
        b3c->LoadTopology(0);
        const auto& b3_reg = canvas::core::BlockRegistry::Default();
        const auto* d_tx = b3_reg.FindByTypeId("builtin.power.transmission_line");
        const auto* d_res = b3_reg.FindByTypeId("builtin.physical.resistor");
        require(d_tx && d_res,
                "Batch 3: Missing transmission_line or resistor descriptor");
        BlockTemplate tx_tmpl = MakeTemplateFromDescriptor(*d_tx);
        BlockTemplate r_tmpl = MakeTemplateFromDescriptor(*d_res);
        const localroute::Id p_src =
            b3c->AddBlockFromTemplate(r_tmpl, QPointF(-100.0, -40.0));
        const localroute::Id p_dst =
            b3c->AddBlockFromTemplate(tx_tmpl, QPointF(80.0, 20.0));
        const localroute::Id p_cid = b3c->AddWire(p_src, 200, p_dst, 100);
        const auto& p_pts = b3c->router_view().route(p_cid).points;
        require(p_pts.size() >= 3,
                "Batch 3: Offset physical blocks must produce multi-segment orthogonal bend");
        localroute::Point p_corner{};
        localroute::Point p_h_mid{};
        localroute::Point p_v_mid{};
        bool p_found_corner = false;
        for (std::size_t i = 1; i + 1 < p_pts.size(); ++i) {
          const localroute::Point& a = p_pts[i - 1];
          const localroute::Point& b = p_pts[i];
          const localroute::Point& c = p_pts[i + 1];
          const bool ab_h = std::abs(a.y - b.y) <= 1e-3 && std::abs(a.x - b.x) > 10.0;
          const bool bc_v = std::abs(b.x - c.x) <= 1e-3 && std::abs(b.y - c.y) > 10.0;
          const bool ab_v = std::abs(a.x - b.x) <= 1e-3 && std::abs(a.y - b.y) > 10.0;
          const bool bc_h = std::abs(b.y - c.y) <= 1e-3 && std::abs(b.x - c.x) > 10.0;
          if (ab_h && bc_v) {
            p_corner = b;
            p_h_mid = {(a.x + b.x) * 0.5, a.y};
            p_v_mid = {b.x, (b.y + c.y) * 0.5};
            p_found_corner = true;
            break;
          }
          if (ab_v && bc_h) {
            p_corner = b;
            p_v_mid = {a.x, (a.y + b.y) * 0.5};
            p_h_mid = {(b.x + c.x) * 0.5, b.y};
            p_found_corner = true;
            break;
          }
        }
        require(p_found_corner,
                "Batch 3: Physical route must expose an orthogonal H/V corner");
        const localroute::Rect tx_rect = b3c->router_view().block(p_dst).rect;
        const double tx_cy = 0.5 * (tx_rect.t + tx_rect.b);

        auto measure_ink_profile = [&](const QImage& img, QPointF wpt,
                                       bool vertical_scan, double* out_center,
                                       double* out_width, QColor* out_mid) {
          const qreal dpr = img.devicePixelRatio();
          const int rad = static_cast<int>(std::ceil(18.0 * dpr));
          const QPointF sp = b3c->StepSmokeWorldToScreen(wpt);
          const int ix = std::clamp(static_cast<int>(std::floor(sp.x() * dpr)),
                                    0, img.width() - 1);
          const int iy = std::clamp(static_cast<int>(std::floor(sp.y() * dpr)),
                                    0, img.height() - 1);
          if (out_mid) *out_mid = img.pixelColor(ix, iy);
          double sum_w = 0.0;
          double sum_wc = 0.0;
          for (int k = -rad; k <= rad; ++k) {
            const int px = vertical_scan ? ix : std::clamp(ix + k, 0, img.width() - 1);
            const int py = vertical_scan ? std::clamp(iy + k, 0, img.height() - 1) : iy;
            const QColor c = img.pixelColor(px, py);
            const double d = static_cast<double>(255 - c.red()) / 255.0;
            if (d > 0.02) {
              sum_w += d;
              sum_wc += d * static_cast<double>(vertical_scan ? py : px);
            }
          }
          *out_width = sum_w / dpr;
          *out_center = (sum_w > 1e-6 ? sum_wc / sum_w : 0.0) / dpr;
        };

        b3c->ClearSelection();
        b3c->ResetLocalView();
        double pw_100 = 0.0;
        double pw_175 = 0.0;
        double pw_400 = 0.0;
        for (double z : {1.0, 1.35, 1.75, 4.0}) {
          b3c->StepSmokeSetZoomKeepingCenter(z);
          QApplication::processEvents();
          const QImage eimg = b3c->grab().toImage();
          const qreal edpr = eimg.devicePixelRatio();
          const QPointF pc_scr =
              b3c->StepSmokeWorldToScreen(QPointF(p_corner.x, p_corner.y));
          const QColor pc_px = eimg.pixelColor(
              std::clamp(static_cast<int>(std::floor(pc_scr.x() * edpr)), 0,
                         eimg.width() - 1),
              std::clamp(static_cast<int>(std::floor(pc_scr.y() * edpr)), 0,
                         eimg.height() - 1));
          const int max_ink_ch = (z >= 1.7) ? 25 : 110;
          require(pc_px.red() < max_ink_ch &&
                      std::abs(pc_px.red() - pc_px.green()) <= 2 &&
                      std::abs(pc_px.green() - pc_px.blue()) <= 2,
                  "Batch 3: Physical orthogonal corner must have zero gap and default pure black");

          double h_c = 0.0, h_w = 0.0, v_c = 0.0, v_w = 0.0;
          double w_c = 0.0, w_w = 0.0, l_c = 0.0, l_w = 0.0;
          QColor h_mid_col;
          measure_ink_profile(eimg, QPointF(p_h_mid.x, p_h_mid.y), true, &h_c,
                              &h_w, &h_mid_col);
          measure_ink_profile(eimg, QPointF(p_v_mid.x, p_v_mid.y), false, &v_c,
                              &v_w, nullptr);
          require(h_mid_col.red() < max_ink_ch &&
                      std::abs(h_mid_col.red() - h_mid_col.green()) <= 2 &&
                      std::abs(h_mid_col.green() - h_mid_col.blue()) <= 2,
                  "Batch 3: Default physical wire core must be pure black");
          require(std::abs(h_w - v_w) < 0.25,
                  "Batch 3: Physical wire H and V widths must match across all zooms");

          measure_ink_profile(eimg, QPointF(tx_rect.l - 5.0, tx_cy), true, &w_c,
                              &w_w, nullptr);
          measure_ink_profile(eimg, QPointF(tx_rect.l + 4.0, tx_cy), true, &l_c,
                              &l_w, nullptr);
          require(std::abs(w_c - l_c) < 0.25 && std::abs(w_w - l_w) < 0.25,
                  "Batch 3: Electrical wire must be collinear and width-matched with symbol lead across zooms");
          if (std::abs(z - 1.0) < 1e-6) pw_100 = w_w;
          else if (std::abs(z - 1.75) < 1e-6) pw_175 = w_w;
          else if (std::abs(z - 4.0) < 1e-6) pw_400 = w_w;
        }
        require(pw_400 > pw_175 + 1.5 && pw_175 > pw_100 + 0.5,
                "Batch 3: Physical wire width must scale monotonically with zoom (400% > 175% > 100%)");

        // Selected physical wire at 400% shows visible blue halo on both sides
        b3c->StepSmokeSelectConns({p_cid});
        b3c->StepSmokeSetZoomKeepingCenter(4.0);
        QApplication::processEvents();
        {
          const QImage psel_img = b3c->grab().toImage();
          const qreal sdpr = psel_img.devicePixelRatio();
          const QPointF sp =
              b3c->StepSmokeWorldToScreen(QPointF(p_h_mid.x, p_h_mid.y));
          const int px = std::clamp(static_cast<int>(std::lround(sp.x() * sdpr)),
                                    0, psel_img.width() - 1);
          const int cy = static_cast<int>(std::lround(sp.y() * sdpr));
          int above_blue = 0;
          int below_blue = 0;
          for (int d = 3; d <= 12 * static_cast<int>(std::lround(sdpr)); ++d) {
            const QColor ca = psel_img.pixelColor(
                px, std::clamp(cy - d, 0, psel_img.height() - 1));
            const QColor cb = psel_img.pixelColor(
                px, std::clamp(cy + d, 0, psel_img.height() - 1));
            if (ca.blue() > ca.red() + 50 && ca.blue() > 140) ++above_blue;
            if (cb.blue() > cb.red() + 50 && cb.blue() > 140) ++below_blue;
          }
          require(above_blue >= 2 && below_blue >= 2,
                  "Batch 3: Selected physical wire at 400% must show balanced blue halo");
        }
        b3c->ClearSelection();

        // Toggle PhysicalDomainsColorEnabled(true) -> electrical blue, then restore false
        b3c->SetPhysicalDomainsColorEnabled(true);
        QApplication::processEvents();
        {
          const QImage dom_img = b3c->grab().toImage();
          const qreal ddpr = dom_img.devicePixelRatio();
          const QPointF hm_scr =
              b3c->StepSmokeWorldToScreen(QPointF(p_h_mid.x, p_h_mid.y));
          const int hpx = std::clamp(static_cast<int>(std::lround(hm_scr.x() * ddpr)),
                                     0, dom_img.width() - 1);
          const int hpy = std::clamp(static_cast<int>(std::lround(hm_scr.y() * ddpr)),
                                     0, dom_img.height() - 1);
          const QColor dc = dom_img.pixelColor(hpx, hpy);
          require(dc.blue() > dc.red() + 40,
                  "Batch 3: Enabling physical domain colors must tint electrical wire blue");
        }
        b3c->SetPhysicalDomainsColorEnabled(false);

        // (4) Selected control wire orthogonal corner outer diagonal pixel must be rounded
        b3c->LoadTopology(0);
        const localroute::Id rc_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-100.0, -40.0));
        const localroute::Id rc_dst =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(100.0, 40.0));
        const localroute::Id rc_cid = b3c->AddWire(rc_src, 200, rc_dst, 100);
        b3c->ResetLocalView();
        b3c->StepSmokeSelectConns({rc_cid});
        b3c->StepSmokeSetZoomKeepingCenter(2.0);
        QApplication::processEvents();
        {
          const QImage rc_img = b3c->grab().toImage();
          const qreal rdpr = rc_img.devicePixelRatio();
          const int ridpr = std::max(1, static_cast<int>(std::lround(rdpr)));
          const QPointF c_scr =
              b3c->StepSmokeWorldToScreen(QPointF(corner_pt.x, corner_pt.y));
          const int cix = static_cast<int>(std::lround(c_scr.x()));
          const int ciy = static_cast<int>(std::lround(c_scr.y()));
          const double sx_dir = (h_mid.x < corner_pt.x || v_mid.x < corner_pt.x) ? 1.0 : -1.0;
          const double sy_dir = (h_mid.y < corner_pt.y || v_mid.y < corner_pt.y) ? 1.0 : -1.0;
          const int ox = std::clamp(
              cix * ridpr + (sx_dir > 0 ? (2 * ridpr + ridpr - 1) : (-2 * ridpr)),
              0, rc_img.width() - 1);
          const int oy = std::clamp(
              ciy * ridpr + (sy_dir > 0 ? (2 * ridpr + ridpr - 1) : (-2 * ridpr)),
              0, rc_img.height() - 1);
          const QColor oc = rc_img.pixelColor(ox, oy);
          require(!(oc.red() == 51 && oc.green() == 153 && oc.blue() == 255) &&
                      oc.red() > 140 && ridpr >= 1,
                  "Batch 3: Selected orthogonal wire corner must be rounded rather than sharp square");
        }

        // (5) Tunnel crossing fade-cap pixels at 1.34x stay strictly collinear with vertical core
        b3c->LoadTopology(0);
        b3c->SetCrossStyle(CrossStyle::kTunnel);
        const localroute::Id xh_l =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-120.0, 0.0));
        const localroute::Id xh_r =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, 0.0));
        const localroute::Id xv_t =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.5, -100.0));
        b3c->StepSmokeSelectBlocks({xv_t});
        b3c->StepSmokeKeyPress(Qt::Key_R, Qt::ControlModifier);
        const localroute::Id xv_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.5, 100.0));
        b3c->StepSmokeSelectBlocks({xv_b});
        b3c->StepSmokeKeyPress(Qt::Key_R, Qt::ControlModifier);
        const localroute::Id x_cid_h = b3c->AddWire(xh_l, 200, xh_r, 100);
        const localroute::Id x_cid_v = b3c->AddWire(xv_t, 200, xv_b, 100);
        (void)x_cid_h;
        const auto& xv_pts = b3c->router_view().route(x_cid_v).points;
        require(xv_pts.size() >= 2,
                "Batch 3: Vertical crossing wire must have valid route");
        const double cross_wx = xv_pts.front().x;
        b3c->ClearSelection();
        b3c->ResetLocalView();
        b3c->StepSmokeSetZoomKeepingCenter(1.34);
        QApplication::processEvents();
        {
          const QImage x_img = b3c->grab().toImage();
          const qreal xdpr = x_img.devicePixelRatio();
          const int xidpr = std::max(1, static_cast<int>(std::lround(xdpr)));
          const QPointF cross_scr =
              b3c->StepSmokeWorldToScreen(QPointF(cross_wx, 0.0));
          const int x_ix = static_cast<int>(std::lround(cross_scr.x()));
          const int x_cy = static_cast<int>(std::lround(cross_scr.y()));
          int fade_cols = 0;
          for (int dy = -20; dy <= 20; ++dy) {
            if (std::abs(dy) <= 1) continue;
            const int py = std::clamp((x_cy + dy) * xidpr, 0, x_img.height() - 1);
            const QColor col_mid = x_img.pixelColor(
                std::clamp(x_ix * xidpr, 0, x_img.width() - 1), py);
            if (col_mid.red() > 20 && col_mid.red() < 245) ++fade_cols;
            if (x_ix - 1 >= 0) {
              const QColor col_l = x_img.pixelColor(
                  std::clamp((x_ix - 1) * xidpr, 0, x_img.width() - 1), py);
              require(col_l == QColor(255, 255, 255),
                      "Batch 3: Tunnel fade cap at 1.34x must not shift 1px left");
            }
            if (x_ix + 1 < b3c->width()) {
              const QColor col_r = x_img.pixelColor(
                  std::clamp((x_ix + 1) * xidpr, 0, x_img.width() - 1), py);
              require(col_r == QColor(255, 255, 255),
                      "Batch 3: Tunnel fade cap at 1.34x must not shift 1px right");
            }
          }
          require(fade_cols >= 2,
                  "Batch 3: 1.34x crossing must render aligned Tunnel gradient fade caps");
        }
      }

      // 3.3 & 3.4: Real-time marquee live enter/exit, Esc rollback, and ref priority
      b3c->LoadTopology(0);
      const localroute::Id m_pre =
          b3c->AddBlockFromTemplate(u_tmpl, QPointF(-240.0, -140.0));
      const localroute::Id m_blk1 =
          b3c->AddBlockFromTemplate(u_tmpl, QPointF(-70.0, 0.0));
      const localroute::Id m_blk2 =
          b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, 0.0));
      const localroute::Id m_wire = b3c->AddWire(m_blk1, 200, m_blk2, 100);
      b3c->ResetLocalView();
      b3c->SetZoom100Percent();
      b3c->StepSmokeSelectBlocks({m_pre});
      QApplication::processEvents();

      // Marquee enters m_wire first -> then m_blk1 -> shrink back -> Esc restores m_pre
      b3c->StepSmokeMousePress(QPointF(25.0, -40.0), Qt::LeftButton);
      require(b3c->action_bar() && b3c->action_bar()->isHidden(),
              "Batch 3: Action bar must stay hidden while dragging marquee");
      b3c->StepSmokeMouseMove(QPointF(55.0, 10.0));
      require(b3c->selected_conn_count() == 1u &&
                  b3c->highlighted_conns().count(m_wire) == 1u &&
                  b3c->selected_block_count() == 0u &&
                  b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kConn &&
                  b3c->reference_conn_id() == m_wire &&
                  !b3c->IsReferenceConnEnhancedForTest(m_wire),
              "Batch 3: Marquee must select wire immediately on move before release");

      b3c->StepSmokeMouseMove(QPointF(-50.0, 30.0));
      require(b3c->selected_conn_count() == 1u &&
                  b3c->selected_block_count() == 1u &&
                  b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kConn &&
                  b3c->reference_conn_id() == m_wire &&
                  b3c->IsReferenceConnEnhancedForTest(m_wire) &&
                  !b3c->ShouldDrawReferenceBlockBracketsForTest(),
              "Batch 3: Extending marquee from wire to block must keep wire as enhanced multi-select ref");

      // Shrink out block, then wire
      b3c->StepSmokeMouseMove(QPointF(55.0, 10.0));
      require(b3c->selected_block_count() == 0u &&
                  b3c->selected_conn_count() == 1u &&
                  !b3c->IsReferenceConnEnhancedForTest(m_wire),
              "Batch 3: Shrinking marquee off block must deselect block live");
      b3c->StepSmokeMouseMove(QPointF(35.0, -20.0));
      require(b3c->selected_block_count() == 0u &&
                  b3c->selected_conn_count() == 0u &&
                  b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kNone,
              "Batch 3: Shrinking marquee off wire must deselect wire live");

      // Move back over m_blk1 + m_wire then hit Esc to restore m_pre
      b3c->StepSmokeMouseMove(QPointF(-50.0, 30.0));
      b3c->StepSmokeKeyPress(Qt::Key_Escape);
      require(b3c->selected_block_count() == 1u &&
                  b3c->selected_blocks().count(m_pre) == 1u &&
                  b3c->selected_conn_count() == 0u &&
                  b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kBlock &&
                  b3c->reference_block_id() == m_pre,
              "Batch 3: Esc during marquee must restore pre-marquee selection");

      // Commit wire-first multi-selection and verify enhanced reference wire halo width > single-wire halo
      b3c->StepSmokeMousePress(QPointF(25.0, -40.0), Qt::LeftButton);
      b3c->StepSmokeMouseMove(QPointF(55.0, 10.0));
      b3c->StepSmokeMouseMove(QPointF(-50.0, 30.0));
      b3c->StepSmokeMouseRelease(QPointF(-50.0, 30.0), Qt::LeftButton);
      require(b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kConn &&
                  b3c->IsReferenceConnEnhancedForTest(m_wire),
              "Batch 3: Released wire-first multi-select must retain enhanced wire ref");
      b3c->StepSmokeSetZoomKeepingCenter(2.0);
      QApplication::processEvents();
      {
        const QImage ref_img = b3c->grab().toImage();
        const QPointF m_mid = b3c->StepSmokeWorldToScreen(QPointF(25.0, 0.0));
        const double ref_blue_span =
            count_blue_halo_span(ref_img, m_mid.x(), m_mid.y());
        check_crisp_selected_wire(
            ref_img, m_mid.x(), m_mid.y(), 4,
            "Batch 3: Multi-select reference conn must have 1px rgb(0,0,0) core and non-gradient 9px halo");
        require(ref_blue_span > single_wire_blue_span + 1.5,
                "Batch 3: Multi-select reference conn halo must be wider than single-wire halo");
      }

      // Now block-first marquee: enters m_blk1 first, then m_wire
      b3c->SetZoom100Percent();
      b3c->ClearSelection();
      b3c->StepSmokeMousePress(QPointF(-80.0, -40.0), Qt::LeftButton);
      b3c->StepSmokeMouseMove(QPointF(-55.0, 15.0));
      require(b3c->selected_block_count() == 1u &&
                  b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kBlock &&
                  b3c->reference_block_id() == m_blk1 &&
                  !b3c->ShouldDrawReferenceBlockBracketsForTest(),
              "Batch 3: Single selected block during marquee must not draw multi-select L-brackets");
      b3c->StepSmokeMouseMove(QPointF(40.0, 15.0));
      b3c->StepSmokeMouseRelease(QPointF(40.0, 15.0), Qt::LeftButton);
      require(b3c->selected_block_count() == 1u &&
                  b3c->selected_conn_count() == 1u &&
                  b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kBlock &&
                  b3c->reference_block_id() == m_blk1 &&
                  b3c->ShouldDrawReferenceBlockBracketsForTest() &&
                  !b3c->IsReferenceConnEnhancedForTest(m_wire),
              "Batch 3: Block-first multi-select must draw 4-corner L-brackets and keep wire un-enhanced");

      // 3.4b: Y-branch parent trunk vs child branch selection highlighting
      {
        b3c->LoadTopology(0);
        const localroute::Id y_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-140.0, 0.0));
        const localroute::Id y_up =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, -80.0));
        const localroute::Id y_dn =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, 80.0));
        const localroute::Id c_up = b3c->AddWire(y_src, 200, y_up, 100);
        const localroute::Id c_dn = b3c->AddWire(y_src, 200, y_dn, 100);
        b3c->ResetLocalView();
        b3c->StepSmokeSetZoomKeepingCenter(2.0);
        QApplication::processEvents();

        const auto& yr_up = b3c->router_view().route(c_up);
        const auto& yr_dn = b3c->router_view().route(c_dn);
        const double s_split =
            canvas::core::ComputeCommonPrefixLength(yr_up.points, yr_dn.points);
        require(s_split >= 10.0,
                "Batch 3: Y-branch routes must share a positive parent trunk prefix");
        const localroute::Rect ys_r = b3c->router_view().block(y_src).rect;
        const localroute::Rect yu_r = b3c->router_view().block(y_up).rect;
        const localroute::Rect yd_r = b3c->router_view().block(y_dn).rect;
        const QPointF trunk_mid(ys_r.r + std::min(s_split * 0.5, 8.0), 0.0);
        const QPointF up_mid(yu_r.l - 12.0, -80.0);
        const QPointF dn_mid(yd_r.l - 12.0, 80.0);

        // Subtest A: clicking parent trunk selects both branches; ONLY parent trunk
        // is thickened (9 px = 4 px each side), both child branches stay 5 px (2 px each side)
        b3c->ClearSelection();
        b3c->StepSmokeMousePress(trunk_mid, Qt::LeftButton);
        b3c->StepSmokeMouseRelease(trunk_mid, Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(0.0, -180.0));
        QApplication::processEvents();
        require(b3c->highlighted_conns().count(c_up) == 1u &&
                    b3c->highlighted_conns().count(c_dn) == 1u &&
                    b3c->selected_conn_count() == 2u,
                "Batch 3: Clicking Y-branch parent trunk must select parent + all downstream child branches");
        {
          const QImage y_parent_img = b3c->grab().toImage();
          const QPointF t_scr = b3c->StepSmokeWorldToScreen(trunk_mid);
          const QPointF u_scr = b3c->StepSmokeWorldToScreen(up_mid);
          const QPointF d_scr = b3c->StepSmokeWorldToScreen(dn_mid);
          check_crisp_selected_wire(
              y_parent_img, t_scr.x(), t_scr.y(), 4,
              "Batch 3: Selected branch parent trunk must highlight thick 9px (4px each side)");
          check_crisp_selected_wire(
              y_parent_img, u_scr.x(), u_scr.y(), 2,
              "Batch 3: Upper child branch under selected parent must stay normal 5px (2px each side)");
          check_crisp_selected_wire(
              y_parent_img, d_scr.x(), d_scr.y(), 2,
              "Batch 3: Lower child branch under selected parent must stay normal 5px (2px each side)");
        }

        // Subtest B: clicking child branch highlights ONLY that child branch (5 px),
        // leaving parent trunk and sibling branch completely unhighlighted
        b3c->StepSmokeMousePress(up_mid, Qt::LeftButton);
        b3c->StepSmokeMouseRelease(up_mid, Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(0.0, -180.0));
        QApplication::processEvents();
        require(b3c->selected_conn_count() == 1u &&
                    b3c->highlighted_conns().count(c_up) == 1u &&
                    b3c->highlighted_conns().count(c_dn) == 0u,
                "Batch 3: Clicking child branch must select only that child branch");
        {
          const QImage y_child_img = b3c->grab().toImage();
          const QPointF t_scr = b3c->StepSmokeWorldToScreen(trunk_mid);
          const QPointF u_scr = b3c->StepSmokeWorldToScreen(up_mid);
          const QPointF d_scr = b3c->StepSmokeWorldToScreen(dn_mid);
          require(count_blue_halo_span(y_child_img, t_scr.x(), t_scr.y()) == 0.0 &&
                      count_blue_halo_span(y_child_img, d_scr.x(), d_scr.y()) == 0.0,
                  "Batch 3: Selecting child branch must NOT highlight parent trunk or sibling");
          check_crisp_selected_wire(
              y_child_img, u_scr.x(), u_scr.y(), 2,
              "Batch 3: Selected child branch must highlight at normal 5px width");
        }
      }

      // 3.5: Zoom-invariant non-hinted proportional sans-serif font check
      const QFont bfont_1x = CanvasWidget::BlockNameFontForZoom(1.0);
      const QFont bfont = CanvasWidget::BlockNameFontForZoom(2.65);
      const QFont bfont_10x = CanvasWidget::BlockNameFontForZoom(10.0);
      const QFontMetricsF bfm_1x(bfont_1x);
      const QFontMetricsF bfm(bfont);
      const bool sans_family =
          bfont.family() == QStringLiteral("Arial") ||
          bfont.family() == QStringLiteral("Helvetica") ||
          bfont.family() == QStringLiteral("Segoe UI");
      require(bfont.hintingPreference() == QFont::PreferNoHinting &&
                  bfont.kerning() &&
                  (bfont.styleStrategy() & QFont::PreferAntialias) != 0 &&
                  bfont.styleHint() == QFont::SansSerif && sans_family &&
                  std::abs(bfont_1x.pointSizeF() - 9.0) < 1e-6 &&
                  std::abs(bfont.pointSizeF() - 23.85) < 1e-6 &&
                  std::abs(bfont_10x.pointSizeF() - 90.0) < 1e-6 &&
                  bfm.horizontalAdvance(QStringLiteral("GainNode")) >
                      bfm_1x.horizontalAdvance(QStringLiteral("GainNode")) * 2.0,
              "Batch 3: Canvas block font must use PreferNoHinting, kerning, PreferAntialias sans-serif and scale linearly with zoom");

      // =========================================================================
      // UI Batch 4 Verification:
      // 1) Branch parent trunk thick highlight rules (only single-net or conn ref)
      // 2) Unselected control wire never protrudes past SumCircle arrowhead tip
      // 3) Destination stub >= 16.0px & narrow gap (< 20px) smooth degradation
      // 4) Soft shadow visibility, block border pure black & selection scaling
      // =========================================================================
      {
        auto has_dark_ink_near_b4 = [&](const QImage& img, double sx,
                                        double sy) -> bool {
          const qreal dpr = img.devicePixelRatio();
          const int px = std::clamp(static_cast<int>(std::lround(sx * dpr)), 0,
                                    img.width() - 1);
          const int cy = static_cast<int>(std::lround(sy * dpr));
          const int span = std::max(1, static_cast<int>(std::lround(dpr)));
          for (int dy = -span; dy <= span; ++dy) {
            const QColor c =
                img.pixelColor(px, std::clamp(cy + dy, 0, img.height() - 1));
            if (c.red() < 60 && c.green() < 60 && c.blue() < 60) return true;
          }
          return false;
        };

        // 4.1: Branch parent trunk thick highlight rules
        b3c->LoadTopology(0);
        const localroute::Id b4_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-140.0, 0.0));
        const localroute::Id b4_up =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, -80.0));
        const localroute::Id b4_dn =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, 80.0));
        const localroute::Id b4_c_up = b3c->AddWire(b4_src, 200, b4_up, 100);
        const localroute::Id b4_c_dn = b3c->AddWire(b4_src, 200, b4_dn, 100);
        b3c->ResetLocalView();
        b3c->StepSmokeSetZoomKeepingCenter(2.0);
        QApplication::processEvents();

        const auto& b4_rup = b3c->router_view().route(b4_c_up);
        const auto& b4_rdn = b3c->router_view().route(b4_c_dn);
        const double b4_split = canvas::core::ComputeCommonPrefixLength(
            b4_rup.points, b4_rdn.points);
        require(b4_split >= 10.0,
                "Batch 4: Y-branch must share a positive parent trunk prefix");
        const localroute::Rect b4_sr = b3c->router_view().block(b4_src).rect;
        const QPointF trunk_probe(b4_sr.r + std::min(b4_split * 0.5, 8.0), 0.0);

        // 4.1a: Marquee selecting block + branch wires (block is reference) ->
        //       parent trunk MUST NOT be thickened (stays normal 5px / 2px per side)
        b3c->ClearSelection();
        b3c->StepSmokeMousePress(QPointF(-160.0, -100.0), Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(160.0, 120.0));
        b3c->StepSmokeMouseRelease(QPointF(160.0, 120.0), Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(0.0, -200.0));
        QApplication::processEvents();
        require(b3c->selected_block_count() >= 1u &&
                    b3c->selected_conn_count() == 2u &&
                    b3c->reference_kind() ==
                        CanvasWidget::ReferenceSelectionKind::kBlock &&
                    !b3c->IsReferenceConnEnhancedForTest(b4_c_up) &&
                    !b3c->IsReferenceConnEnhancedForTest(b4_c_dn),
                "Batch 4: Block-first marquee over blocks + branch net must keep kBlock reference");
        {
          const QImage img_41a = b3c->grab().toImage();
          const QPointF tp_scr = b3c->StepSmokeWorldToScreen(trunk_probe);
          check_crisp_selected_wire(
              img_41a, tp_scr.x(), tp_scr.y(), 2,
              "Batch 4: Parent trunk must NOT thicken when marquee reference is a block");
        }

        // 4.1b: Wire-first marquee over branch wire + block ->
        //       kConn reference in branch net -> parent trunk thickens (9px / 4px per side)
        b3c->ClearSelection();
        b3c->StepSmokeMousePress(
            QPointF(trunk_probe.x() - 2.0, -30.0), Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(trunk_probe.x() + 4.0, 10.0));
        b3c->StepSmokeMouseMove(QPointF(150.0, 110.0));
        b3c->StepSmokeMouseRelease(QPointF(150.0, 110.0), Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(0.0, -200.0));
        QApplication::processEvents();
        require(b3c->selected_block_count() >= 1u &&
                    b3c->highlighted_conns().count(b4_c_up) == 1u &&
                    b3c->highlighted_conns().count(b4_c_dn) == 1u &&
                    b3c->reference_kind() ==
                        CanvasWidget::ReferenceSelectionKind::kConn &&
                    (b3c->reference_conn_id() == b4_c_up ||
                     b3c->reference_conn_id() == b4_c_dn),
                "Batch 4: Wire-first marquee over branch + blocks must keep branch kConn reference");
        {
          const QImage img_41b = b3c->grab().toImage();
          const QPointF tp_scr = b3c->StepSmokeWorldToScreen(trunk_probe);
          check_crisp_selected_wire(
              img_41b, tp_scr.x(), tp_scr.y(), 4,
              "Batch 4: Parent trunk must thicken when multi-select reference is in this branch net");
        }

        // 4.1c: Single branch net selected alone (no blocks/annotations/areas) ->
        //       parent trunk thickens (9px / 4px per side)
        b3c->ClearSelection();
        b3c->StepSmokeMousePress(trunk_probe, Qt::LeftButton);
        b3c->StepSmokeMouseRelease(trunk_probe, Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(0.0, -200.0));
        QApplication::processEvents();
        require(b3c->selected_block_count() == 0u &&
                    b3c->selected_conn_count() == 2u,
                "Batch 4: Clicking parent trunk alone must select only the single branch net");
        {
          const QImage img_41c = b3c->grab().toImage();
          const QPointF tp_scr = b3c->StepSmokeWorldToScreen(trunk_probe);
          check_crisp_selected_wire(
              img_41c, tp_scr.x(), tp_scr.y(), 4,
              "Batch 4: Standalone selected branch parent trunk must thicken to 9px");
        }

        // 4.2: Unselected control wire must never protrude past SumCircle arrowhead tip
        b3c->LoadTopology(0);
        BlockTemplate b4_sum_tmpl = u_tmpl;
        b4_sum_tmpl.name = QStringLiteral("Sum");
        b4_sum_tmpl.block_name = QStringLiteral("Sum");
        b4_sum_tmpl.kind = BlockKind::kSum;
        b4_sum_tmpl.shape = BlockShape::kSumCircle;
        b4_sum_tmpl.main_parameter = QStringLiteral("++");
        b4_sum_tmpl.left_pins = 2;
        b4_sum_tmpl.right_pins = 1;
        b4_sum_tmpl.width = 96.0;
        b4_sum_tmpl.height = 96.0;
        const localroute::Id b4_s_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-80.0, -24.0));
        const localroute::Id b4_s_dst =
            b3c->AddBlockFromTemplate(b4_sum_tmpl, QPointF(100.0, 0.0));
        const localroute::Id b4_s_w =
            b3c->AddWire(b4_s_src, 200, b4_s_dst, 100);
        (void)b4_s_w;
        b3c->ClearSelection();
        b3c->ResetLocalView();
        b3c->StepSmokeMouseMove(QPointF(0.0, -200.0));
        const localroute::Rect b4_sd_r = b3c->router_view().block(b4_s_dst).rect;
        const double s_tip_x = b4_sd_r.l;
        const double s_tip_y = b4_sd_r.t + 0.25 * (b4_sd_r.b - b4_sd_r.t);
        for (double z : {1.0, 1.75, 4.0, 10.0}) {
          b3c->StepSmokeSetZoomKeepingCenter(z);
          QApplication::processEvents();
          const QImage sum_unsel_img = b3c->grab().toImage();
          const QPointF tip_scr =
              b3c->StepSmokeWorldToScreen(QPointF(s_tip_x, s_tip_y));
          // Sample ahead of arrowhead tip in the gap before the circular boundary:
          for (double dx_px : {1.0, 2.0}) {
            if (dx_px < 6.0 * z - 1.0) {
              const QColor ahead = pixel_at_screen(
                  sum_unsel_img, tip_scr.x() + dx_px, tip_scr.y());
              require(ahead.red() > 200 && ahead.green() > 200 &&
                          ahead.blue() > 200,
                      "Batch 4: Unselected wire must not protrude ahead of SumCircle arrowhead tip");
            }
          }
          // Verify continuous black core enters the arrowhead base cleanly:
          const QPointF base_scr =
              b3c->StepSmokeWorldToScreen(QPointF(s_tip_x - 8.0, s_tip_y));
          require(has_dark_ink_near_b4(sum_unsel_img, base_scr.x(),
                                       base_scr.y()),
                  "Batch 4: Unselected wire core must enter arrowhead base without gap");
        }

        // 4.3: Default destination stub >= 16.0px and narrow gap (< 20px) non-detouring
        b3c->LoadTopology(0);
        const localroute::Id b4_st1 =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-80.0, -30.0));
        const localroute::Id b4_st2 =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(80.0, 30.0));
        const localroute::Id b4_st_w =
            b3c->AddWire(b4_st1, 200, b4_st2, 100);
        QApplication::processEvents();
        const auto& st_pts = b3c->router_view().route(b4_st_w).points;
        require(st_pts.size() >= 3,
                "Batch 4: Offset wire should have a bends-to-stub route");
        const double dst_stub_len =
            std::abs(st_pts.back().x - st_pts[st_pts.size() - 2].x) +
            std::abs(st_pts.back().y - st_pts[st_pts.size() - 2].y);
        require(dst_stub_len >= 16.0 - 1e-6,
                "Batch 4: Default minimum destination stub must be >= 16.0 world px");

        // Narrow horizontal gap (< 20px, e.g. 14px) must still route cleanly inside gap
        b3c->LoadTopology(0);
        const localroute::Id ng1 =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 0.0));
        const localroute::Id ng2 =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(78.0, 30.0));
        const localroute::Id ng_w = b3c->AddWire(ng1, 200, ng2, 100);
        QApplication::processEvents();
        const auto& ng_rt = b3c->router_view().route(ng_w);
        const localroute::Rect ng1_r = b3c->router_view().block(ng1).rect;
        const localroute::Rect ng2_r = b3c->router_view().block(ng2).rect;
        require(ng_rt.status == localroute::Status::kValid &&
                    ng_rt.points.size() == 4,
                "Batch 4: Narrow horizontal gap (<20px) must remain valid 3-segment route");
        for (const localroute::Point& pt : ng_rt.points) {
          require(pt.x >= ng1_r.r - 1e-6 && pt.x <= ng2_r.l + 1e-6,
                  "Batch 4: Narrow gap route must stay within corridor without backward detour");
        }

        // 4.4: Border pure black fidelity, soft shadow visibility & selection scaling
        require(
            std::abs(canvas::render::ComputeBlockBorderScreenWidthPx(1.0) -
                     1.0) < 1e-6 &&
                std::abs(canvas::render::ComputeBlockBorderScreenWidthPx(4.0) -
                         2.0) < 1e-6 &&
                std::abs(canvas::render::ComputeBlockBorderScreenWidthPx(10.0) -
                         4.0) < 1e-6,
            "Batch 4: Border width must scale 1px@100%, 2px@400%, 4px@1000%");
        double prev_bw = 0.0;
        double prev_ow = 0.0;
        double prev_out = 0.0;
        double prev_sh = 0.0;
        for (double z : {1.0, 1.75, 2.65, 4.0, 7.0, 10.0}) {
          const double bw =
              canvas::render::ComputeBlockBorderScreenWidthPx(z);
          const double ow =
              canvas::render::ComputeBlockSelectionOutlineWidthPx(z);
          const double out =
              canvas::render::ComputeBlockSelectionOutsetPx(z);
          const double sh = canvas::render::ComputeSoftShadowScale(z);
          require(bw > prev_bw && ow > prev_ow && out > prev_out &&
                      sh > prev_sh &&
                      std::abs((out - 0.5 * ow) - 0.5 * bw) < 1e-9,
                  "Batch 4: Border, selection outline/outset, and shadow scale must grow monotonically with zero border gap");
          prev_bw = bw;
          prev_ow = ow;
          prev_out = out;
          prev_sh = sh;
        }

        b3c->LoadTopology(0);
        const localroute::Id b4_blk =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 0.0));
        const localroute::Rect b4_br = b3c->router_view().block(b4_blk).rect;
        b3c->ClearSelection();
        b3c->ResetLocalView();
        b3c->StepSmokeMouseMove(QPointF(0.0, -200.0));
        double shadow_span_1x = 0.0;
        double shadow_span_10x = 0.0;
        double chev_px_1x = 0.0;
        double chev_px_10x = 0.0;
        for (double z : {1.0, 4.0, 10.0}) {
          b3c->StepSmokeSetZoomKeepingCenter(z);
          QApplication::processEvents();
          const QImage bimg = b3c->grab().toImage();
          const QPointF top_mid = b3c->StepSmokeWorldToScreen(
              QPointF((b4_br.l + b4_br.r) * 0.5, b4_br.t));
          const qreal dpr = bimg.devicePixelRatio();
          const int px = std::clamp(
              static_cast<int>(std::lround(top_mid.x() * dpr)), 0,
              bimg.width() - 1);
          const int cy = static_cast<int>(std::lround(top_mid.y() * dpr));
          bool has_pure_black_px = false;
          for (int dy = -6; dy <= 6; ++dy) {
            const QColor c = bimg.pixelColor(
                px, std::clamp(cy + dy, 0, bimg.height() - 1));
            if (c == QColor(0, 0, 0)) {
              has_pure_black_px = true;
              break;
            }
          }
          require(has_pure_black_px,
                  "Batch 4: Rectangular control block border must have pure (0,0,0) pixels at 1x/4x/10x");

          // Soft shadow on right side (25% height, clear of 50% port chevron and
          // bottom-right HintsPanel) scales smoothly with zoom while staying bounded.
          const double sh_scale = canvas::render::ComputeSoftShadowScale(z);
          const QPointF right_sh_scr = b3c->StepSmokeWorldToScreen(
              QPointF(b4_br.r, b4_br.t + (b4_br.b - b4_br.t) * 0.25));
          const QColor sh_near = pixel_at_screen(
              bimg, right_sh_scr.x() + 2.5 * sh_scale, right_sh_scr.y());
          const QColor sh_far = pixel_at_screen(
              bimg, right_sh_scr.x() + 14.0 * sh_scale, right_sh_scr.y());
          require(sh_near.red() < 195 && sh_far.red() >= 253,
                  "Batch 4: 7-layer soft shadow must be visibly darkened near right edge and clean outside spread");

          const int rx = static_cast<int>(std::lround(right_sh_scr.x() * dpr));
          const int ry = static_cast<int>(std::lround(right_sh_scr.y() * dpr));
          int last_shadow_px = 0;
          const int max_probe_px = static_cast<int>(std::ceil(36.0 * dpr));
          for (int dx = 1; dx <= max_probe_px; ++dx) {
            const QColor c = bimg.pixelColor(
                std::clamp(rx + dx, 0, bimg.width() - 1), ry);
            if (c.red() >= 10 && c.red() <= 248) {
              last_shadow_px = dx;
            }
          }
          const double span_logical = static_cast<double>(last_shadow_px) / dpr;
          if (std::abs(z - 1.0) < 1e-6) shadow_span_1x = span_logical;
          if (std::abs(z - 10.0) < 1e-6) shadow_span_10x = span_logical;

          // Unconnected output port '>' chevron upper diagonal arm stroke width
          // must scale proportionally with zoom instead of clamping flat.
          const QPointF chev_arm_scr = b3c->StepSmokeWorldToScreen(QPointF(
              b4_br.r + 2.75, 0.5 * (b4_br.t + b4_br.b) - 2.75));
          const int cx = std::clamp(
              static_cast<int>(std::lround(chev_arm_scr.x() * dpr)), 0,
              bimg.width() - 1);
          const int arm_y =
              static_cast<int>(std::lround(chev_arm_scr.y() * dpr));
          const int arm_half_span =
              static_cast<int>(std::ceil(std::max(3.5, 2.0 * z) * dpr));
          int dark_chev_px = 0;
          for (int dy = -arm_half_span; dy <= arm_half_span; ++dy) {
            const QColor c = bimg.pixelColor(
                cx, std::clamp(arm_y + dy, 0, bimg.height() - 1));
            if (c.red() < 80 && c.green() < 80 && c.blue() < 80) {
              ++dark_chev_px;
            }
          }
          const double chev_logical_px = static_cast<double>(dark_chev_px) / dpr;
          if (std::abs(z - 1.0) < 1e-6) chev_px_1x = chev_logical_px;
          if (std::abs(z - 10.0) < 1e-6) chev_px_10x = chev_logical_px;
        }
        require(shadow_span_1x >= 4.0 && shadow_span_10x > shadow_span_1x * 1.8 &&
                    shadow_span_10x < 24.0,
                "Batch 4: Soft shadow span at 1000% must scale up visibly over 100% without diverging");
        require(chev_px_1x >= 1.5 && chev_px_1x <= 5.0 &&
                    chev_px_10x > chev_px_1x * 4.0,
                "Batch 4: Unconnected port '>' chevron stroke thickness must scale proportionally from 100% to 1000%");

        // Selected block at 1x/4x/10x: zero white background gap between pure
        // black border and outer blue highlight on all 4 sides.
        b3c->StepSmokeSelectBlocks({b4_blk});
        for (double z : {1.0, 4.0, 10.0}) {
          b3c->StepSmokeSetZoomKeepingCenter(z);
          QApplication::processEvents();
          const QImage sel_img = b3c->grab().toImage();
          const qreal dpr = sel_img.devicePixelRatio();
          auto check_edge_zero_gap = [&](double wx, double wy, int step_x,
                                         int step_y, const char* msg) {
            const QPointF sp = b3c->StepSmokeWorldToScreen(QPointF(wx, wy));
            const int sx =
                std::clamp(static_cast<int>(std::lround(sp.x() * dpr)), 0,
                           sel_img.width() - 1);
            const int sy =
                std::clamp(static_cast<int>(std::lround(sp.y() * dpr)), 0,
                           sel_img.height() - 1);
            const int back = static_cast<int>(std::ceil(5.0 * dpr));
            const int fwd = static_cast<int>(std::ceil(18.0 * dpr));
            int last_black_k = -999;
            for (int k = -back; k <= fwd; ++k) {
              const int px =
                  std::clamp(sx + step_x * k, 0, sel_img.width() - 1);
              const int py =
                  std::clamp(sy + step_y * k, 0, sel_img.height() - 1);
              const QColor c = sel_img.pixelColor(px, py);
              if (c == QColor(0, 0, 0)) {
                last_black_k = k;
              } else if (last_black_k != -999 && k == last_black_k + 1) {
                require(c.blue() > c.red() + 60 && c.blue() > 140, msg);
                return;
              }
            }
            require(false, msg);
          };
          const double qx = b4_br.l + (b4_br.r - b4_br.l) * 0.25;
          const double qy = b4_br.t + (b4_br.b - b4_br.t) * 0.25;
          check_edge_zero_gap(
              qx, b4_br.t, 0, -1,
              "Batch 4: Top edge must have zero white gap between black border and blue highlight");
          check_edge_zero_gap(
              qx, b4_br.b, 0, 1,
              "Batch 4: Bottom edge must have zero white gap between black border and blue highlight");
          check_edge_zero_gap(
              b4_br.l, qy, -1, 0,
              "Batch 4: Left edge must have zero white gap between black border and blue highlight");
          check_edge_zero_gap(
              b4_br.r, qy, 1, 0,
              "Batch 4: Right edge must have zero white gap between black border and blue highlight");
        }

        // 4.5: Zoomed-out control block border fading, preset Mux width,
        //      Mux body selection/drag vs exterior port wiring, and stretched fill.
        b3c->ClearSelection();
        b3c->ResetLocalView();
        b3c->StepSmokeMouseMove(QPointF(0.0, -200.0));
        auto sample_top_border_min_red = [&](double z) -> int {
          b3c->StepSmokeSetZoomKeepingCenter(z);
          QApplication::processEvents();
          const QImage zimg = b3c->grab().toImage();
          const qreal zdpr = zimg.devicePixelRatio();
          const QPointF top_mid = b3c->StepSmokeWorldToScreen(
              QPointF((b4_br.l + b4_br.r) * 0.5, b4_br.t));
          const int sx = std::clamp(
              static_cast<int>(std::lround(top_mid.x() * zdpr)), 0,
              zimg.width() - 1);
          const int cy = static_cast<int>(std::lround(top_mid.y() * zdpr));
          const int span = static_cast<int>(std::ceil(4.0 * zdpr));
          int min_r = 255;
          for (int dy = -span; dy <= span; ++dy) {
            min_r = std::min(
                min_r, zimg.pixelColor(
                           sx, std::clamp(cy + dy, 0, zimg.height() - 1))
                           .red());
          }
          return min_r;
        };
        const int border_min_1x = sample_top_border_min_red(1.0);
        const int border_min_05x = sample_top_border_min_red(0.5);
        const int border_min_025x = sample_top_border_min_red(0.25);
        require(border_min_1x == 0 && border_min_05x >= 50 &&
                    border_min_025x > border_min_05x + 20,
                "Batch 4: Control block border must fade progressively when zoomed out (0.5x/0.25x) while staying pure black at 1x");

        b3c->LoadTopology(20);
        localroute::Id preset_mux_id = 0;
        for (const auto& kv : b3c->router_view().all_blocks()) {
          const CanvasBlockState* vis = b3c->canvas_model().FindBlock(kv.first);
          if (vis && vis->kind == BlockKind::kMux) {
            preset_mux_id = kv.first;
            break;
          }
        }
        require(preset_mux_id != 0,
                "Batch 4: Control-loop preset topology must include a Mux block");
        const localroute::Rect preset_mr =
            b3c->router_view().block(preset_mux_id).rect;
        require(std::abs((preset_mr.r - preset_mr.l) -
                         ThemeTokens::kMuxBarWorldWidthPx) < 1e-6,
                "Batch 4: Preset Mux must keep 5px narrow bar world width");

        b3c->LoadTopology(0);
        const auto* mux_desc =
            canvas::core::BlockRegistry::Default().FindByTypeId(
                "builtin.routing.mux");
        require(mux_desc != nullptr, "Batch 4: Missing builtin Mux descriptor");
        const localroute::Id id_mux = b3c->AddBlockFromTemplate(
            MakeTemplateFromDescriptor(*mux_desc), QPointF(0.0, 0.0));
        b3c->ClearSelection();
        b3c->ResetLocalView();
        QApplication::processEvents();
        const localroute::Rect mr0 = b3c->router_view().block(id_mux).rect;
        const QPointF mux_c0((mr0.l + mr0.r) * 0.5, (mr0.t + mr0.b) * 0.5);
        b3c->StepSmokeMouseMove(mux_c0);
        b3c->StepSmokeMousePress(mux_c0, Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(mux_c0.x() + 60.0, mux_c0.y() + 20.0));
        b3c->StepSmokeMouseRelease(
            QPointF(mux_c0.x() + 60.0, mux_c0.y() + 20.0), Qt::LeftButton);
        QApplication::processEvents();
        const localroute::Rect mr1 = b3c->router_view().block(id_mux).rect;
        const QPointF mux_c1((mr1.l + mr1.r) * 0.5, (mr1.t + mr1.b) * 0.5);
        require(b3c->selected_blocks().count(id_mux) == 1u &&
                    mux_c1.x() - mux_c0.x() >= 50.0 &&
                    mux_c1.y() - mux_c0.y() >= 15.0 &&
                    b3c->StepSmokeDanglingCount() == 0u,
                "Batch 4: Clicking/dragging default 5px Mux interior must select and move the block rather than wiring a port");

        // Exterior right output chevron (> 1.5px outside bar) still starts wire drag.
        b3c->StepSmokeMouseMove(QPointF(mr1.r + 3.0, mux_c1.y()));
        b3c->StepSmokeMousePress(QPointF(mr1.r + 3.0, mux_c1.y()),
                                 Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(mr1.r + 90.0, mux_c1.y()));
        b3c->StepSmokeMouseRelease(QPointF(mr1.r + 90.0, mux_c1.y()),
                                   Qt::LeftButton);
        QApplication::processEvents();
        require(b3c->StepSmokeDanglingCount() == 1u,
                "Batch 4: Dragging from exterior right chevron of Mux must still start port wiring");

        // Stretching Mux via bottom-right corner handle widens solid black fill + selection highlight.
        b3c->StepSmokeSelectBlocks({id_mux});
        QApplication::processEvents();
        const QPointF br_corner(mr1.r, mr1.b);
        b3c->StepSmokeMouseMove(br_corner);
        b3c->StepSmokeMousePress(br_corner, Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(mr1.r + 45.0, mr1.b + 20.0));
        b3c->StepSmokeMouseRelease(QPointF(mr1.r + 45.0, mr1.b + 20.0),
                                   Qt::LeftButton);
        QApplication::processEvents();
        const localroute::Rect mr2 = b3c->router_view().block(id_mux).rect;
        require((mr2.r - mr2.l) >= 30.0,
                "Batch 4: Dragging Mux corner handle must stretch Mux width");
        const QImage mux_img = b3c->grab().toImage();
        const qreal mux_dpr = mux_img.devicePixelRatio();
        const double mux_cy = (mr2.t + mr2.b) * 0.5;
        auto sample_world_rgb = [&](double wx, double wy) -> QColor {
          const QPointF sp = b3c->StepSmokeWorldToScreen(QPointF(wx, wy));
          return mux_img.pixelColor(
              std::clamp(static_cast<int>(std::lround(sp.x() * mux_dpr)), 0,
                         mux_img.width() - 1),
              std::clamp(static_cast<int>(std::lround(sp.y() * mux_dpr)), 0,
                         mux_img.height() - 1));
        };
        require(sample_world_rgb(mr2.l + 6.0, mux_cy) == QColor(0, 0, 0) &&
                    sample_world_rgb((mr2.l + mr2.r) * 0.5, mux_cy) ==
                        QColor(0, 0, 0) &&
                    sample_world_rgb(mr2.r - 6.0, mux_cy) == QColor(0, 0, 0),
                "Batch 4: Stretched Mux must render solid pure black across its full resized rect");
        {
          const QPointF top_sp = b3c->StepSmokeWorldToScreen(
              QPointF((mr2.l + mr2.r) * 0.5, mr2.t));
          const int tx = std::clamp(
              static_cast<int>(std::lround(top_sp.x() * mux_dpr)), 0,
              mux_img.width() - 1);
          const int ty = std::clamp(
              static_cast<int>(std::lround(top_sp.y() * mux_dpr)), 0,
              mux_img.height() - 1);
          bool found_flush_blue = false;
          int last_blk = -999;
          const int fwd = static_cast<int>(std::ceil(10.0 * mux_dpr));
          for (int k = -4; k <= fwd; ++k) {
            const QColor c = mux_img.pixelColor(
                tx, std::clamp(ty - k, 0, mux_img.height() - 1));
            if (c == QColor(0, 0, 0)) {
              last_blk = k;
            } else if (last_blk != -999 && k == last_blk + 1) {
              found_flush_blue = (c.blue() > c.red() + 60 && c.blue() > 140);
              break;
            }
          }
          require(found_flush_blue,
                  "Batch 4: Selected stretched Mux must transition directly from black body to blue highlight without white gap");
        }

        // 4.6: Zoomed-out control and physical/electrical wire fading (zoom < 1.0).
        b3c->LoadTopology(0);
        const localroute::Id w_ctrl_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-120.0, -60.0));
        const localroute::Id w_ctrl_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, -60.0));
        (void)b3c->AddWire(w_ctrl_a, 200, w_ctrl_b, 100);
        const localroute::Id w_phys_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-120.0, 60.0));
        const localroute::Id w_phys_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, 60.0));
        const localroute::Id w_phys_cid =
            b3c->AddWire(w_phys_a, 200, w_phys_b, 100);
        auto& w_phys_sig = b3c->mutable_canvas_model().EnsureSignal(w_phys_cid);
        w_phys_sig.type = SignalType::kPhysical;
        w_phys_sig.domain = PhysicalDomain::kElectrical;
        b3c->ClearSelection();
        b3c->SetPhysicalDomainsColorEnabled(false);
        b3c->ResetLocalView();
        b3c->StepSmokeMouseMove(QPointF(0.0, -200.0));

        auto sample_wire_mid_min_red = [&](double wx, double wy, double z) -> int {
          b3c->StepSmokeSetZoomKeepingCenter(z);
          QApplication::processEvents();
          const QImage wimg = b3c->grab().toImage();
          const qreal wdpr = wimg.devicePixelRatio();
          const QPointF sp = b3c->StepSmokeWorldToScreen(QPointF(wx, wy));
          const int sx = std::clamp(
              static_cast<int>(std::lround(sp.x() * wdpr)), 0,
              wimg.width() - 1);
          const int cy = static_cast<int>(std::lround(sp.y() * wdpr));
          const int span = static_cast<int>(std::ceil(4.0 * wdpr));
          int min_r = 255;
          for (int dy = -span; dy <= span; ++dy) {
            min_r = std::min(
                min_r, wimg.pixelColor(
                           sx, std::clamp(cy + dy, 0, wimg.height() - 1))
                           .red());
          }
          return min_r;
        };
        const int ctrl_w_1x = sample_wire_mid_min_red(0.0, -60.0, 1.0);
        const int ctrl_w_05x = sample_wire_mid_min_red(0.0, -60.0, 0.5);
        const int ctrl_w_025x = sample_wire_mid_min_red(0.0, -60.0, 0.25);
        require(ctrl_w_1x == 0 && ctrl_w_05x >= 50 &&
                    ctrl_w_025x > ctrl_w_05x + 20,
                "Batch 4: Control wire must fade smoothly at 0.5x/0.25x while staying pure black at 1x");

        const int phys_blk_1x = sample_wire_mid_min_red(0.0, 60.0, 1.0);
        const int phys_blk_05x = sample_wire_mid_min_red(0.0, 60.0, 0.5);
        const int phys_blk_025x = sample_wire_mid_min_red(0.0, 60.0, 0.25);
        require(phys_blk_1x == 0 && phys_blk_05x >= 50 &&
                    phys_blk_025x > phys_blk_05x + 20,
                "Batch 4: Electrical wire (default black mode) must fade smoothly at 0.5x/0.25x while staying pure black at 1x");

        b3c->SetPhysicalDomainsColorEnabled(true);
        const int phys_dom_1x = sample_wire_mid_min_red(0.0, 60.0, 1.0);
        const int phys_dom_05x = sample_wire_mid_min_red(0.0, 60.0, 0.5);
        const int phys_dom_025x = sample_wire_mid_min_red(0.0, 60.0, 0.25);
        b3c->SetPhysicalDomainsColorEnabled(false);
        require(phys_dom_1x <= 20 && phys_dom_05x > phys_dom_1x + 30 &&
                    phys_dom_025x > phys_dom_05x + 20,
                "Batch 4: Electrical wire (domain-colored mode) must fade smoothly at 0.5x/0.25x");

        // 4.7: UI Batch 4 P0/P1 convergence regression matrix
        // (a) P0-1: Selected control wire + click inside 5px Mux body must NOT
        //     trigger Branch Gesture #4 AddWire; drag-to-Mux, click_connect, and
        //     left dynamic '+' edge wiring must still work cleanly.
        b3c->LoadTopology(0);
        const auto* mux_desc2 =
            canvas::core::BlockRegistry::Default().FindByTypeId(
                "builtin.routing.mux");
        require(mux_desc2 != nullptr, "Batch 4.7: Missing builtin Mux descriptor");
        const localroute::Id m_src_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-160.0, -90.0));
        const localroute::Id m_dst_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, -90.0));
        const localroute::Id m_w0 = b3c->AddWire(m_src_a, 200, m_dst_a, 100);
        const localroute::Id m_mux = b3c->AddBlockFromTemplate(
            MakeTemplateFromDescriptor(*mux_desc2), QPointF(40.0, 20.0));
        const localroute::Id m_src_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-160.0, 0.0));
        const localroute::Id m_src_c =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-160.0, 80.0));
        const localroute::Id m_src_d =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-160.0, 160.0));
        b3c->ResetLocalView();
        b3c->StepSmokeSetZoomKeepingCenter(1.0);
        QApplication::processEvents();

        b3c->StepSmokeSelectConns({m_w0});
        QApplication::processEvents();
        const localroute::Rect mux_r = b3c->router_view().block(m_mux).rect;
        const QPointF mux_center((mux_r.l + mux_r.r) * 0.5,
                                 (mux_r.t + mux_r.b) * 0.5);
        b3c->StepSmokeMouseMove(mux_center);
        b3c->StepSmokeMousePress(mux_center, Qt::LeftButton);
        b3c->StepSmokeMouseRelease(mux_center, Qt::LeftButton);
        QApplication::processEvents();
        require(b3c->conn_count() == 1u &&
                    b3c->selected_blocks().count(m_mux) == 1u,
                "Batch 4.7: Clicking 5px Mux interior while control wire is selected must select Mux instead of Branch Gesture #4 AddWire");

        // Drag from m_src_b right output chevron to Mux top-left input port.
        b3c->ClearSelection();
        const localroute::Block sb_blk = b3c->router_view().block(m_src_b);
        const localroute::Block mux_blk = b3c->router_view().block(m_mux);
        const auto find_pin_world = [](const localroute::Block& blk,
                                       localroute::Id pid) -> QPointF {
          for (const auto& p : blk.pins) {
            if (p.id == pid) {
              return QPointF(blk.rect.l + p.x * (blk.rect.r - blk.rect.l),
                             blk.rect.t + p.y * (blk.rect.b - blk.rect.t));
            }
          }
          return QPointF();
        };
        const QPointF sb_out = find_pin_world(sb_blk, 200);
        const QPointF mux_in0 = find_pin_world(mux_blk, 100);
        const QPointF mux_in1 = find_pin_world(mux_blk, 101);
        b3c->StepSmokeMouseMove(QPointF(sb_out.x() + 2.5, sb_out.y()));
        b3c->StepSmokeMousePress(QPointF(sb_out.x() + 2.5, sb_out.y()),
                                 Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(mux_in0.x() - 2.0, mux_in0.y()));
        b3c->StepSmokeMouseRelease(QPointF(mux_in0.x() - 2.0, mux_in0.y()),
                                   Qt::LeftButton);
        QApplication::processEvents();
        require(b3c->conn_count() == 2u,
                "Batch 4.7: Dragging from output chevron onto Mux input port must connect wire");

        // click_connect_active_: click m_src_c output chevron, then click Mux in1
        const localroute::Block sc_blk = b3c->router_view().block(m_src_c);
        const QPointF sc_out = find_pin_world(sc_blk, 200);
        b3c->StepSmokeMousePress(QPointF(sc_out.x() + 2.5, sc_out.y()),
                                 Qt::LeftButton);
        b3c->StepSmokeMouseRelease(QPointF(sc_out.x() + 2.5, sc_out.y()),
                                   Qt::LeftButton);
        QApplication::processEvents();
        b3c->StepSmokeMouseMove(QPointF(mux_in1.x() - 2.0, mux_in1.y()));
        b3c->StepSmokeMousePress(QPointF(mux_in1.x() - 2.0, mux_in1.y()),
                                 Qt::LeftButton);
        b3c->StepSmokeMouseRelease(QPointF(mux_in1.x() - 2.0, mux_in1.y()),
                                   Qt::LeftButton);
        QApplication::processEvents();
        require(b3c->conn_count() == 3u,
                "Batch 4.7: click_connect_active_ must connect onto Mux input port");

        // Drag from m_src_d onto Mux left dynamic '+' edge (mid-gap on left edge at 2x
        // so existing connected input pins stay outside port_hit_radius_px)
        b3c->StepSmokeSetZoomKeepingCenter(2.0);
        QApplication::processEvents();
        const localroute::Block sd_blk = b3c->router_view().block(m_src_d);
        const QPointF sd_out = find_pin_world(sd_blk, 200);
        const QPointF mux_dyn_edge(mux_blk.rect.l - 2.0, mux_center.y());
        b3c->StepSmokeMouseMove(QPointF(sd_out.x() + 2.5, sd_out.y()));
        b3c->StepSmokeMousePress(QPointF(sd_out.x() + 2.5, sd_out.y()),
                                 Qt::LeftButton);
        b3c->StepSmokeMouseMove(mux_dyn_edge);
        b3c->StepSmokeMouseRelease(mux_dyn_edge, Qt::LeftButton);
        QApplication::processEvents();
        require(b3c->conn_count() == 4u &&
                    b3c->router_view().block(m_mux).pins.size() >= 4u,
                "Batch 4.7: Dragging onto Mux left dynamic edge must add a port and connect wire");
        b3c->StepSmokeSetZoomKeepingCenter(1.0);

        // (b) Branch highlight full matrix:
        //   - Single child selected -> parent trunk zero blue halo
        //   - Multi-select with another net's wire as reference_conn_id_ -> branch parent NOT thickened
        //   - Branch net + annotation -> branch parent NOT thickened
        //   - Wide branch (SignalType::kWide) -> standalone thickens vs block-first does not
        b3c->LoadTopology(0);
        const localroute::Id bh_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-140.0, 0.0));
        const localroute::Id bh_up =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, -80.0));
        const localroute::Id bh_dn =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, 80.0));
        const localroute::Id bh_c_up = b3c->AddWire(bh_src, 200, bh_up, 100);
        const localroute::Id bh_c_dn = b3c->AddWire(bh_src, 200, bh_dn, 100);
        const localroute::Id bh_other_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-140.0, -160.0));
        const localroute::Id bh_other_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, -160.0));
        const localroute::Id bh_other_cid =
            b3c->AddWire(bh_other_a, 200, bh_other_b, 100);
        CanvasAnnotation bh_note;
        bh_note.id = 9801;
        bh_note.kind = CanvasAnnotationKind::kNote;
        bh_note.rect = {-40.0, 125.0, 40.0, 155.0};
        bh_note.text = "Branch Note";
        b3c->mutable_canvas_model().annotations().push_back(bh_note);

        b3c->ResetLocalView();
        b3c->StepSmokeSetZoomKeepingCenter(2.0);
        QApplication::processEvents();
        const localroute::Rect bh_sr = b3c->router_view().block(bh_src).rect;
        const QPointF bh_trunk_probe(bh_sr.r + 8.0, 0.0);
        const localroute::Rect bh_ur = b3c->router_view().block(bh_up).rect;
        const QPointF bh_child_probe(bh_ur.l - 16.0, -80.0);

        // Single downstream child selected -> shared parent trunk has zero blue halo.
        b3c->StepSmokeSelectConns({bh_c_up});
        b3c->StepSmokeMouseMove(QPointF(0.0, -260.0));
        QApplication::processEvents();
        {
          const QImage img_child = b3c->grab().toImage();
          const QPointF tp_scr = b3c->StepSmokeWorldToScreen(bh_trunk_probe);
          const QPointF cp_scr = b3c->StepSmokeWorldToScreen(bh_child_probe);
          const qreal dpr = img_child.devicePixelRatio();
          int trunk_blue = 0;
          int child_blue = 0;
          for (int dy = -6; dy <= 6; ++dy) {
            const QColor tc = img_child.pixelColor(
                std::clamp(static_cast<int>(std::lround(tp_scr.x() * dpr)), 0,
                           img_child.width() - 1),
                std::clamp(static_cast<int>(std::lround(tp_scr.y() * dpr)) + dy,
                           0, img_child.height() - 1));
            trunk_blue = std::max(trunk_blue, tc.blue() - tc.red());
            const QColor cc = img_child.pixelColor(
                std::clamp(static_cast<int>(std::lround(cp_scr.x() * dpr)), 0,
                           img_child.width() - 1),
                std::clamp(static_cast<int>(std::lround(cp_scr.y() * dpr)) + dy,
                           0, img_child.height() - 1));
            child_blue = std::max(child_blue, cc.blue() - cc.red());
          }
          require(trunk_blue < 10 && child_blue > 80,
                  "Batch 4.7: Selecting only downstream child must trim shared upstream trunk");
        }

        // Another net wire selected first, then Shift+Click branch trunk -> branch parent NOT thickened
        b3c->ClearSelection();
        b3c->StepSmokeMousePress(QPointF(0.0, -160.0), Qt::LeftButton);
        b3c->StepSmokeMouseRelease(QPointF(0.0, -160.0), Qt::LeftButton);
        b3c->StepSmokeMousePress(bh_trunk_probe, Qt::LeftButton, Qt::ShiftModifier);
        b3c->StepSmokeMouseRelease(bh_trunk_probe, Qt::LeftButton,
                                   Qt::ShiftModifier);
        b3c->StepSmokeMouseMove(QPointF(0.0, -260.0));
        QApplication::processEvents();
        require(b3c->reference_conn_id() == bh_other_cid &&
                    b3c->highlighted_conns().count(bh_c_up) == 1u &&
                    b3c->highlighted_conns().count(bh_c_dn) == 1u,
                "Batch 4.7: Other wire + Shift-added branch net must keep other wire as reference");
        {
          const QImage img_other_ref = b3c->grab().toImage();
          const QPointF tp_scr = b3c->StepSmokeWorldToScreen(bh_trunk_probe);
          check_crisp_selected_wire(
              img_other_ref, tp_scr.x(), tp_scr.y(), 2,
              "Batch 4.7: Branch parent trunk must NOT thicken when another net's wire is reference");
        }

        // Annotation selected first + Shift-added branch net -> branch parent NOT thickened
        b3c->ClearSelection();
        b3c->StepSmokeMousePress(QPointF(0.0, 140.0), Qt::LeftButton);
        b3c->StepSmokeMouseRelease(QPointF(0.0, 140.0), Qt::LeftButton);
        b3c->StepSmokeMousePress(bh_trunk_probe, Qt::LeftButton,
                                 Qt::ShiftModifier);
        b3c->StepSmokeMouseRelease(bh_trunk_probe, Qt::LeftButton,
                                   Qt::ShiftModifier);
        b3c->StepSmokeMouseMove(QPointF(0.0, -260.0));
        QApplication::processEvents();
        require(b3c->selected_annotation_count() == 1u &&
                    b3c->highlighted_conns().count(bh_c_up) == 1u &&
                    b3c->reference_kind() ==
                        CanvasWidget::ReferenceSelectionKind::kNone,
                "Batch 4.7: Annotation first + Shift-added branch net must not set kConn reference");
        {
          const QImage img_note_mix = b3c->grab().toImage();
          const QPointF tp_scr = b3c->StepSmokeWorldToScreen(bh_trunk_probe);
          check_crisp_selected_wire(
              img_note_mix, tp_scr.x(), tp_scr.y(), 2,
              "Batch 4.7: Branch parent trunk must NOT thicken when combined with annotation");
        }

        // Wide branch (`SignalType::kWide`): standalone thickens blue halo more than block-first marquee
        b3c->mutable_canvas_model().EnsureSignal(bh_c_up).type =
            SignalType::kWide;
        b3c->mutable_canvas_model().EnsureSignal(bh_c_dn).type =
            SignalType::kWide;
        auto measure_trunk_blue_px = [&](const QImage& wimg,
                                         QPointF scr_pt) -> int {
          const qreal dpr = wimg.devicePixelRatio();
          const int sx = std::clamp(
              static_cast<int>(std::lround(scr_pt.x() * dpr)), 0,
              wimg.width() - 1);
          const int cy = static_cast<int>(std::lround(scr_pt.y() * dpr));
          const int range = static_cast<int>(std::ceil(12.0 * dpr));
          int cnt = 0;
          for (int dy = -range; dy <= range; ++dy) {
            const QColor c = wimg.pixelColor(
                sx, std::clamp(cy + dy, 0, wimg.height() - 1));
            if (c.blue() > c.red() + 40 && c.blue() > 140) {
              ++cnt;
            }
          }
          return cnt;
        };
        b3c->ClearSelection();
        b3c->StepSmokeMousePress(bh_trunk_probe, Qt::LeftButton);
        b3c->StepSmokeMouseRelease(bh_trunk_probe, Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(0.0, -260.0));
        QApplication::processEvents();
        const int wide_standalone_blue = measure_trunk_blue_px(
            b3c->grab().toImage(), b3c->StepSmokeWorldToScreen(bh_trunk_probe));

        b3c->ClearSelection();
        b3c->StepSmokeMousePress(QPointF(-160.0, -100.0), Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(160.0, 100.0));
        b3c->StepSmokeMouseRelease(QPointF(160.0, 100.0), Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(0.0, -260.0));
        QApplication::processEvents();
        require(b3c->reference_kind() ==
                    CanvasWidget::ReferenceSelectionKind::kBlock,
                "Batch 4.7: Marquee over blocks + wide branch must take kBlock reference");
        const int wide_blockref_blue = measure_trunk_blue_px(
            b3c->grab().toImage(), b3c->StepSmokeWorldToScreen(bh_trunk_probe));
        require(wide_standalone_blue > wide_blockref_blue,
                "Batch 4.7: Wide branch parent trunk standalone highlight must be thicker than block-reference marquee");

        // 3-way branch: select only 2 downstream children (leave 1st child unselected) ->
        //   primary shared trunk has zero blue halo, secondary sub-trunk is thickened (4px),
        //   and downstream tails keep normal highlight (2px via entry.is_branch_tail).
        {
          b3c->LoadTopology(0);
          const localroute::Id tb_src =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(-160.0, 0.0));
          const localroute::Id tb_top =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(20.0, -100.0));
          const localroute::Id tb_b1 =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(180.0, 40.0));
          const localroute::Id tb_b2 =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(180.0, 120.0));
          const localroute::Id tb_c_top = b3c->AddWire(tb_src, 200, tb_top, 100);
          const localroute::Id tb_c_b1 = b3c->AddWire(tb_src, 200, tb_b1, 100);
          const localroute::Id tb_c_b2 = b3c->AddWire(tb_src, 200, tb_b2, 100);
          b3c->ResetLocalView();
          b3c->StepSmokeSetZoomKeepingCenter(2.0);
          QApplication::processEvents();

          const auto& r_top = b3c->router_view().route(tb_c_top).points;
          const auto& r_b1 = b3c->router_view().route(tb_c_b1).points;
          const auto& r_b2 = b3c->router_view().route(tb_c_b2).points;
          const double split_all = std::min(
              canvas::core::ComputeCommonPrefixLength(r_top, r_b1),
              canvas::core::ComputeCommonPrefixLength(r_top, r_b2));
          const double split_bots =
              canvas::core::ComputeCommonPrefixLength(r_b1, r_b2);
          require(split_all >= 10.0 && split_bots > split_all + 12.0,
                  "Batch 4.7: 3-way branch must form distinct primary and secondary shared trunks");

          auto point_at_arc = [](const std::vector<localroute::Point>& pts,
                                 double s) -> QPointF {
            double acc = 0.0;
            for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
              const double seg = std::hypot(pts[i + 1].x - pts[i].x,
                                            pts[i + 1].y - pts[i].y);
              if (acc + seg >= s || i + 2 == pts.size()) {
                const double t =
                    seg > 1e-9 ? std::clamp((s - acc) / seg, 0.0, 1.0) : 0.0;
                return QPointF(pts[i].x + (pts[i + 1].x - pts[i].x) * t,
                               pts[i].y + (pts[i + 1].y - pts[i].y) * t);
              }
              acc += seg;
            }
            return QPointF();
          };
          const QPointF prim_probe = point_at_arc(r_b1, split_all * 0.5);
          const QPointF sec_probe =
              point_at_arc(r_b1, 0.5 * (split_all + split_bots));
          const localroute::Rect b1_rect = b3c->router_view().block(tb_b1).rect;
          const QPointF tail_probe(b1_rect.l - 20.0,
                                   0.5 * (b1_rect.t + b1_rect.b));

          b3c->StepSmokeSelectConns({tb_c_b1, tb_c_b2});
          b3c->StepSmokeMouseMove(QPointF(0.0, -260.0));
          QApplication::processEvents();
          const QImage img_3way = b3c->grab().toImage();
          const qreal dpr = img_3way.devicePixelRatio();
          const QPointF prim_scr = b3c->StepSmokeWorldToScreen(prim_probe);
          int prim_blue = 0;
          for (int dy = -6; dy <= 6; ++dy) {
            const QColor c = img_3way.pixelColor(
                std::clamp(static_cast<int>(std::lround(prim_scr.x() * dpr)), 0,
                           img_3way.width() - 1),
                std::clamp(static_cast<int>(std::lround(prim_scr.y() * dpr)) + dy,
                           0, img_3way.height() - 1));
            prim_blue = std::max(prim_blue, c.blue() - c.red());
          }
          require(prim_blue < 10,
                  "Batch 4.7: 3-way partial selection must keep primary upstream trunk unhighlighted");
          const QPointF sec_scr = b3c->StepSmokeWorldToScreen(sec_probe);
          check_crisp_selected_wire(
              img_3way, sec_scr.x(), sec_scr.y(), 4,
              "Batch 4.7: 3-way partial selection secondary shared trunk must thicken to 9px");
          const QPointF tail_scr = b3c->StepSmokeWorldToScreen(tail_probe);
          check_crisp_selected_wire(
              img_3way, tail_scr.x(), tail_scr.y(), 2,
              "Batch 4.7: 3-way partial selection downstream tail must stay normal 5px highlight");
        }

        // (c) Non-integer zooms (1.34x, 1.75x, 2.65x) on CanvasWidget:
        //     pure black border and zero white gap to blue selection frame.
        b3c->LoadTopology(0);
        const localroute::Id fz_blk =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 0.0));
        const localroute::Rect fz_r = b3c->router_view().block(fz_blk).rect;
        b3c->StepSmokeSelectBlocks({fz_blk});
        b3c->ResetLocalView();
        b3c->StepSmokeMouseMove(QPointF(0.0, -200.0));
        for (double z : {1.34, 1.75, 2.65}) {
          b3c->StepSmokeSetZoomKeepingCenter(z);
          QApplication::processEvents();
          const QImage zimg = b3c->grab().toImage();
          const qreal zdpr = zimg.devicePixelRatio();
          const QPointF mid_top = b3c->StepSmokeWorldToScreen(
              QPointF((fz_r.l + fz_r.r) * 0.5, fz_r.t));
          const int sx = std::clamp(
              static_cast<int>(std::lround(mid_top.x() * zdpr)), 0,
              zimg.width() - 1);
          const int cy = static_cast<int>(std::lround(mid_top.y() * zdpr));
          bool saw_blue = false;
          bool saw_black = false;
          bool gap_between = false;
          for (int y = std::max(0, cy - static_cast<int>(20 * zdpr));
               y <= std::min(zimg.height() - 1, cy + static_cast<int>(10 * zdpr));
               ++y) {
            const QColor c = zimg.pixelColor(sx, y);
            if (c.blue() > c.red() + 60 && c.blue() > 140) {
              saw_blue = true;
            } else if (c == QColor(0, 0, 0)) {
              saw_black = true;
              break;
            } else if (saw_blue && c == QColor(255, 255, 255)) {
              gap_between = true;
            }
          }
          require(saw_blue && saw_black && !gap_between,
                  "Batch 4.7: Non-integer zooms (1.34x/1.75x/2.65x) must preserve pure black border and zero white gap");
        }

        // (d) 400% & 1000% multi-selection box stays strictly outside single-block
        //     blue outline + glow and HitTestMultiSelectionBoxEdge tracks outset.
        b3c->LoadTopology(0);
        const localroute::Id mb_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, -35.0));
        const localroute::Id mb_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 35.0));
        b3c->StepSmokeSelectBlocks({mb_a, mb_b});
        b3c->ResetLocalView();
        b3c->StepSmokeMouseMove(QPointF(0.0, -250.0));
        localroute::Rect mb_world{};
        require(b3c->StepSmokeSelectionWorldBounds(&mb_world),
                "Batch 4.7: Must compute multi-selection world bounds");
        for (double z : {4.0, 10.0}) {
          const double single_out =
              canvas::render::ComputeBlockSelectionOutsetPx(z) +
              0.5 * canvas::render::ComputeBlockSelectionOutlineWidthPx(z) +
              2.0;
          const double mb_out = canvas::render::ComputeMultiBoxOutsetPx(
              z, canvas::core::ThemeConfig{}.multi_box_outset_px);
          require(mb_out >= single_out + 2.0 - 1e-9,
                  "Batch 4.7: ComputeMultiBoxOutsetPx must exceed single-block outline + glow outer edge");
          b3c->StepSmokeSetZoomKeepingCenter(z);
          QApplication::processEvents();
          const QPointF mb_top_scr = b3c->StepSmokeWorldToScreen(
              QPointF((mb_world.l + mb_world.r) * 0.5, mb_world.t));
          const QPointF mb_edge_scr(mb_top_scr.x(), mb_top_scr.y() - mb_out);
          const QPointF edge_world = b3c->StepSmokeScreenToWorld(mb_edge_scr);
          b3c->StepSmokeMouseMove(edge_world);
          QApplication::processEvents();
          require(b3c->cursor().shape() == Qt::SizeAllCursor,
                  "Batch 4.7: Hovering scaled multi-selection box border at high zoom must show SizeAllCursor");
        }

        // (e) Narrow-gap (gap = 12.0) wire on CanvasWidget: unselected arrow
        //     clear of 90-deg corner, selected keeps final stub blue halo.
        b3c->LoadTopology(0);
        const localroute::Id ngw_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 30.0));
        const localroute::Id ngw_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(76.0, 0.0));
        const localroute::Id ngw_cid = b3c->AddWire(ngw_a, 200, ngw_b, 100);
        QApplication::processEvents();
        const localroute::Route& ngw_rt = b3c->router_view().route(ngw_cid);
        require(ngw_rt.status == localroute::Status::kValid &&
                    ngw_rt.points.size() == 4u,
                "Batch 4.7: gap=12 Z-wire must be valid 4-pt route");
        const localroute::Point ngw_bend = ngw_rt.points[ngw_rt.points.size() - 2];
        const localroute::Point ngw_tip = ngw_rt.points.back();
        require(ngw_tip.x - ngw_bend.x >= 4.0 && ngw_tip.x - ngw_bend.x < 11.0,
                "Batch 4.7: gap=12 wire must form short degenerate terminal stub");
        b3c->ClearSelection();
        b3c->ResetLocalView();
        b3c->StepSmokeSetZoomKeepingCenter(1.0);
        b3c->StepSmokeMouseMove(QPointF(0.0, -250.0));
        QApplication::processEvents();
        {
          const QImage img_ngw_u = b3c->grab().toImage();
          const qreal dpr = img_ngw_u.devicePixelRatio();
          const QPointF left_of_bend = b3c->StepSmokeWorldToScreen(
              QPointF(ngw_bend.x - 2.0, ngw_tip.y));
          const int lx = std::clamp(
              static_cast<int>(std::lround(left_of_bend.x() * dpr)), 0,
              img_ngw_u.width() - 1);
          const int ly = std::clamp(
              static_cast<int>(std::lround(left_of_bend.y() * dpr)), 0,
              img_ngw_u.height() - 1);
          require(img_ngw_u.pixelColor(lx, ly) == QColor(255, 255, 255),
                  "Batch 4.7: Narrow-gap unselected arrowhead must stay clear of 90-deg corner");
        }
        b3c->StepSmokeSelectConns({ngw_cid});
        b3c->StepSmokeMouseMove(QPointF(0.0, -250.0));
        QApplication::processEvents();
        {
          const QImage img_ngw_s = b3c->grab().toImage();
          const qreal dpr = img_ngw_s.devicePixelRatio();
          const QPointF mid_stub = b3c->StepSmokeWorldToScreen(
              QPointF((ngw_bend.x + ngw_tip.x) * 0.5, ngw_tip.y - 2.5));
          const int mx = std::clamp(
              static_cast<int>(std::lround(mid_stub.x() * dpr)), 0,
              img_ngw_s.width() - 1);
          const int my = std::clamp(
              static_cast<int>(std::lround(mid_stub.y() * dpr)), 0,
              img_ngw_s.height() - 1);
          int max_b = 0;
          for (int dy = -2; dy <= 2; ++dy) {
            const QColor c = img_ngw_s.pixelColor(
                mx, std::clamp(my + dy, 0, img_ngw_s.height() - 1));
            max_b = std::max(max_b, c.blue() - c.red());
          }
          require(max_b > 60,
                  "Batch 4.7: Narrow-gap selected wire must retain blue halo on final stub");
        }

        // (f) ApplyInteractionConfig hot stub propagation to active router
        {
          const canvas::core::InteractionConfig saved_icfg =
              b3c->interaction_config();
          canvas::core::InteractionConfig hot_icfg = saved_icfg;
          hot_icfg.preferred_pin_stub_world_px = 26.0;
          hot_icfg.minimum_destination_stub_world_px = 18.0;
          b3c->ApplyInteractionConfig(hot_icfg);
          require(
              std::abs(b3c->router_view().config().pin_stub - 26.0) < 1e-6 &&
                  std::abs(b3c->router_view().config().min_dst_stub - 18.0) <
                      1e-6,
              "Batch 4.7: ApplyInteractionConfig must propagate updated stub lengths to router");
          b3c->ApplyInteractionConfig(saved_icfg);
        }

        // (g) kVirtualBus multi-rail rendering & arrow slant bevel trim on CanvasWidget
        {
          b3c->LoadTopology(0);
          const localroute::Id vb_a =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(-100.0, 0.0));
          const localroute::Id vb_b =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(100.0, 0.0));
          const localroute::Id vb_cid = b3c->AddWire(vb_a, 200, vb_b, 100);
          b3c->mutable_canvas_model().EnsureSignal(vb_cid).type =
              SignalType::kVirtualBus;
          const bool saved_comp_preview =
              b3c->compilation_visual_preview_enabled();
          b3c->SetCompilationVisualPreviewEnabled(true);
          b3c->ClearSelection();
          b3c->ResetLocalView();
          b3c->StepSmokeMouseMove(QPointF(0.0, -250.0));
          for (double z : {0.5, 1.0}) {
            b3c->StepSmokeSetZoomKeepingCenter(z);
            QApplication::processEvents();
            const QImage vimg = b3c->grab().toImage();
            const qreal dpr = vimg.devicePixelRatio();
            const QPointF mid_s = b3c->StepSmokeWorldToScreen(QPointF(0.0, 0.0));
            const int mid_x = std::clamp(
                static_cast<int>(std::lround(mid_s.x() * dpr)), 0,
                vimg.width() - 1);
            int top_rail_r = 255;
            int bot_rail_r = 255;
            for (int off : {1, 2, 3}) {
              top_rail_r = std::min(
                  top_rail_r,
                  vimg.pixelColor(
                          mid_x,
                          std::clamp(
                              static_cast<int>(std::lround((mid_s.y() - off) * dpr)),
                              0, vimg.height() - 1))
                      .red());
              bot_rail_r = std::min(
                  bot_rail_r,
                  vimg.pixelColor(
                          mid_x,
                          std::clamp(
                              static_cast<int>(std::lround((mid_s.y() + off) * dpr)),
                              0, vimg.height() - 1))
                      .red());
            }
            const int rail_thresh = (z < 0.75) ? 200 : 80;
            require(top_rail_r < rail_thresh && bot_rail_r < rail_thresh,
                    "Batch 4.7: kVirtualBus mid-wire must render dark outer rails when compilation preview is enabled");

            const localroute::Point tip_w =
                b3c->router_view().route(vb_cid).points.back();
            const QPointF tip_s =
                b3c->StepSmokeWorldToScreen(QPointF(tip_w.x, tip_w.y));
            const int near_x = std::clamp(
                static_cast<int>(std::lround((tip_s.x() - 2.5) * dpr)), 0,
                vimg.width() - 1);
            const int slant_top_y = std::clamp(
                static_cast<int>(std::lround((tip_s.y() - 3.0) * dpr)), 0,
                vimg.height() - 1);
            const int slant_bot_y = std::clamp(
                static_cast<int>(std::lround((tip_s.y() + 3.0) * dpr)), 0,
                vimg.height() - 1);
            require(vimg.pixelColor(near_x, slant_top_y).red() > 240 &&
                        vimg.pixelColor(near_x, slant_bot_y).red() > 240,
                    "Batch 4.7: kVirtualBus rails must trim cleanly behind arrow slant without poking out");
          }
          b3c->SetCompilationVisualPreviewEnabled(saved_comp_preview);
        }
      }

      // Phase 2 Track A Batch 2:
      // (a) Large topology (>256 wires) zoom & Space+drag pan spatial culling check.
      {
        b3c->SetRouteMode(CanvasWidget::RouteMode::kSync);
        b3c->LoadTopology(0);
        BlockTemplate multi_pin_tmpl;
        multi_pin_tmpl.name = QStringLiteral("MultiPin");
        multi_pin_tmpl.width = 60.0;
        multi_pin_tmpl.height = 240.0;
        multi_pin_tmpl.left_pins = 20;
        multi_pin_tmpl.right_pins = 20;
        for (int pair = 0; pair < 14; ++pair) {
          const double y = static_cast<double>(pair) * 280.0;
          const localroute::Id lhs =
              b3c->AddBlockFromTemplate(multi_pin_tmpl, QPointF(0.0, y));
          const localroute::Id rhs =
              b3c->AddBlockFromTemplate(multi_pin_tmpl, QPointF(260.0, y));
          for (int p = 0; p < 20; ++p) {
            b3c->AddWire(lhs, static_cast<localroute::Id>(200 + p), rhs,
                         static_cast<localroute::Id>(100 + p));
          }
        }
        require(b3c->conn_count() == 280u,
                "Track A Batch 2: Must construct 280 wires (>256 threshold)");
        b3c->FitAll();
        QApplication::processEvents();
        b3c->StepSmokeSetZoomKeepingCenter(2.5);
        QApplication::processEvents();
        const QPointF p_center = b3c->StepSmokeScreenToWorld(
            QPointF(b3c->width() * 0.5, b3c->height() * 0.5));
        b3c->StepSmokeKeyPress(Qt::Key_Space);
        b3c->StepSmokeMousePress(p_center, Qt::LeftButton);
        b3c->StepSmokeMouseMove(QPointF(p_center.x() + 60.0, p_center.y() + 40.0));
        b3c->StepSmokeMouseRelease(QPointF(p_center.x() + 60.0, p_center.y() + 40.0),
                                   Qt::LeftButton);
        b3c->StepSmokeKeyRelease(Qt::Key_Space);
        QApplication::processEvents();
        b3c->StepSmokeSetZoomKeepingCenter(0.5);
        QApplication::processEvents();
        b3c->StepSmokeSetZoomKeepingCenter(1.2);
        QApplication::processEvents();
        const QImage culled_img = b3c->grab().toImage();
        int non_white_px = 0;
        for (int y = 0; y < culled_img.height(); y += 8) {
          for (int x = 0; x < culled_img.width(); x += 8) {
            const QColor px = culled_img.pixelColor(x, y);
            if (px.red() < 245 || px.green() < 245 || px.blue() < 245) {
              ++non_white_px;
            }
          }
        }
        require(non_white_px >= 20,
                "Track A Batch 2: >256-wire zoomed/panned viewport must still render visible blocks and wires");
      }

      // (b) Inspector signal-type toggle (kScalar <-> kPhysical) must immediately
      //     invalidate CachedConnectionNetIds() and update wire coloring & solder joint.
      {
        b3c->LoadTopology(0);
        b3c->SetModernThemeEnabled(false);
        b3c->SetPhysicalDomainsColorEnabled(true);
        const BlockTemplate pt_tmpl = [&]() {
          BlockTemplate t;
          t.name = QStringLiteral("ProbeBlock");
          t.width = 60.0;
          t.height = 40.0;
          t.left_pins = 1;
          t.right_pins = 1;
          return t;
        }();
        const localroute::Id ps1 =
            b3c->AddBlockFromTemplate(pt_tmpl, QPointF(-200.0, 0.0));
        const localroute::Id ps2 =
            b3c->AddBlockFromTemplate(pt_tmpl, QPointF(-200.0, 120.0));
        const localroute::Id pd =
            b3c->AddBlockFromTemplate(pt_tmpl, QPointF(160.0, 0.0));
        const localroute::Id pw1 = b3c->AddWire(ps1, 200, pd, 100);
        const localroute::Id pw2 = b3c->AddWire(ps2, 200, pd, 100);
        require(pw1 != 0 && pw2 != 0,
                "Track A Batch 2: Failed to create shared-target wires for live signal-type test");
        b3c->ClearSelection();
        b3c->ResetLocalView();
        b3c->StepSmokeSetZoomKeepingCenter(1.0);
        b3c->StepSmokeMouseMove(QPointF(0.0, -260.0));
        QApplication::processEvents();

        auto sample_mid_color = [&](localroute::Id cid) -> QColor {
          const auto& pts = b3c->router_view().route(cid).points;
          require(pts.size() >= 2, "Track A Batch 2: Wire must have >= 2 points");
          const QPointF mid_w((pts[0].x + pts[1].x) * 0.5,
                              (pts[0].y + pts[1].y) * 0.5);
          const QImage img = b3c->grab().toImage();
          const qreal dpr = img.devicePixelRatio();
          const QPointF sp = b3c->StepSmokeWorldToScreen(mid_w);
          const int cx = std::clamp(
              static_cast<int>(std::lround(sp.x() * dpr)), 0, img.width() - 1);
          const int cy = std::clamp(
              static_cast<int>(std::lround(sp.y() * dpr)), 0, img.height() - 1);
          QColor best = Qt::white;
          int min_lum = 255 * 3;
          for (int dy = -4; dy <= 4; ++dy) {
            for (int dx = -4; dx <= 4; ++dx) {
              const QColor c = img.pixelColor(
                  std::clamp(cx + dx, 0, img.width() - 1),
                  std::clamp(cy + dy, 0, img.height() - 1));
              const int lum = c.red() + c.green() + c.blue();
              if (lum < min_lum) {
                min_lum = lum;
                best = c;
              }
            }
          }
          return best;
        };

        // Initially scalar control wires: pure dark/black ink (blue - red near 0).
        const QColor c_before = sample_mid_color(pw2);
        require(c_before.red() < 40 && std::abs(c_before.blue() - c_before.red()) < 20,
                "Track A Batch 2: Initial kScalar wire must render black");

        // Switch both wires to kPhysical + kElectrical via inspector update path.
        canvas::core::CanvasSignalState phys_st;
        phys_st.type = canvas::core::SignalType::kPhysical;
        phys_st.domain = canvas::core::PhysicalDomain::kElectrical;
        b3c->UpdateSignalVisualFromInspector(pw1, phys_st);
        b3c->UpdateSignalVisualFromInspector(pw2, phys_st);
        QApplication::processEvents();
        const QColor c_phys = sample_mid_color(pw2);
        require(c_phys.blue() > c_phys.red() + 40,
                "Track A Batch 2: Toggling to kPhysical/kElectrical must immediately recolor wire blue");
        const auto joints = b3c->router_view().ComputeSolderJoints(
            {pw1, pw2}, &b3c->router_view().equipotential_net_ids());
        require(!joints.empty(),
                "Track A Batch 2: Shared physical wires must synchronize router equipotential net and yield solder joint");

        // Switch pw2 back to kScalar: wire must immediately revert to black.
        canvas::core::CanvasSignalState ctrl_st;
        ctrl_st.type = canvas::core::SignalType::kScalar;
        ctrl_st.domain = canvas::core::PhysicalDomain::kNone;
        b3c->UpdateSignalVisualFromInspector(pw2, ctrl_st);
        QApplication::processEvents();
        const QColor c_reverted = sample_mid_color(pw2);
        require(c_reverted.red() < 40 &&
                    std::abs(c_reverted.blue() - c_reverted.red()) < 20,
                "Track A Batch 2: Reverting to kScalar must immediately restore black wire coloring");
        b3c->SetPhysicalDomainsColorEnabled(false);
      }
    }

    const std::string pass_msg =
        "UI_TESTS_PASS wheel_anchor=1 wheel_modes=1 space_modes=1 "
        "minimap_hold=1 space_pan=1 rotation_undo=1 "
        "edge_autoscroll=1 shift_timing=1 right_drag_clone=1 "
        "branch_gestures=1 endpoint_reattach=1 signal_healing=1 "
        "minimal_disturbance_drag=1 tunnel_hop=1 area_marquee=1 "
        "format_painter_trace=1 mask_history=1 narrow_bar_names=1 "
        "dangling_rigid_select_delete=1 "
        "clipboard_internal_wire=1 align_distribute=1 match_size=1 "
        "inline_guard=1 hierarchy_roundtrip=1 area_group=1 "
        "port_guard=1 preview_nondestructive=1 shortcuts=1 "
        "name_flip_nudge_merge=1 undo_limit=101 "
        "stage0_hover_clamp_theme_hotreload=1 stage2a_recursive_pa=1 "
        "stage2b_eval_quick_marquee_related_bus_tearoff_zoom=1 "
        "stage3_browser_portlabels_areadel_annot_viewmarks_json=1 "
        "stage4_portvalue14_timinglegend_multidomain=1 "
        "phase_a_workbench_symbols_library_inspector=1 "
        "phase_c_smooth_fit_browser_icons_overlay_layout=1 "
        "review30_regressions=1 phase_e2_hybrid_rtl=1 "
        "phase_s0_busbar_power_grid=1 phase_s1_ieee9bus_track_c=1 "
        "phase_s2_substation_32_bay=1 "
        "subsystem_signal_preservation=1 presets_minus9_10_11=1 "
        "ui_batch1_p0_p1=1 ui_batch1_review_fixes=1 ui_batch2=1 ui_batch2_review_fixes=1 ui_batch3=1 ui_batch4=1";
    std::cout << pass_msg << std::endl;
    if (!out_path.isEmpty()) {
      std::ofstream fout(out_path.toStdString());
      fout << pass_msg << '\n';
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "UI_TESTS_FAIL: " << e.what() << std::endl;
    if (!out_path.isEmpty()) {
      std::ofstream fout(out_path.toStdString());
      fout << "UI_TESTS_FAIL: " << e.what() << '\n';
    }
    return 1;
  }
}
