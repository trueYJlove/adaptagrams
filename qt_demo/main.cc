#include <QApplication>
#include <QDir>
#include <QEventLoop>
#include <QFile>
#include <QKeyEvent>
#include <QLineEdit>
#include <QPixmap>
#include <QTimer>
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
#include "theme_tokens.h"
#include "topology_generator.h"

int main(int argc, char* argv[]) {
  bool smoke = false;
  bool ui_tests = false;
  QString smoke_out_path;
  for (int i = 1; i < argc; ++i) {
    const QString arg = QString::fromLocal8Bit(argv[i]);
    if (arg == "--smoke-bench") {
      smoke = true;
    } else if (arg == "--ui-tests") {
      ui_tests = true;
    } else if (arg == "--smoke-out" && i + 1 < argc) {
      smoke_out_path = QString::fromLocal8Bit(argv[++i]);
    }
  }

#ifdef _WIN32
  if (smoke || ui_tests) {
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

  MainWindow win(ui_tests ? 0 : 10000);
  if (!smoke && !ui_tests) {
    win.show();
    return app.exec();
  }

  win.show();
  QApplication::processEvents();
  try {
    CanvasWidget* canvas = win.canvas_widget();

    if (ui_tests) {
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
           std::to_string(zoom_before) + " -> " +
           std::to_string(canvas->zoom()) + " world " +
           std::to_string(world_before.x()) + "," +
           std::to_string(world_before.y()) + " -> " +
           std::to_string(world_after.x()) + "," +
           std::to_string(world_after.y()))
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

      canvas->LoadTopology(0);
      const localroute::Id select_block =
          canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
      canvas->ResetLocalView();
      canvas->StepSmokeSelectBlocks({});
      canvas->StepSmokeMouseMove(QPointF(0.0, 0.0));
      canvas->StepSmokeKeyPress(Qt::Key_M);
      const double selection_space_zoom = canvas->zoom();
      canvas->StepSmokeKeyPress(Qt::Key_Space);
      require(canvas->selected_block_count() == 1u &&
                  canvas->zoom() == selection_space_zoom,
              (std::string("Selection Mode Space must toggle selection without "
                           "fitting: count=") +
               std::to_string(canvas->selected_block_count()) +
               " zoom=" + std::to_string(selection_space_zoom) + " -> " +
               std::to_string(canvas->zoom()))
                  .c_str());
      canvas->StepSmokeKeyRelease(Qt::Key_Space);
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
                  std::abs(canvas->pan_offset().y() -
                           pan_before_space_drag.y()) > 0.1,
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
                    canvas->router_view().block(size_reference).rect.l)) <
                  1e-6 &&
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
      const localroute::Id rc_wire =
          canvas->AddWire(rc_src, 200, rc_dst, 100);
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
      const QPointF wire_mid(
          0.5 * (rc_pts.front().x + rc_pts.back().x),
          rc_pts.front().y);
      const localroute::Point target_in_pt =
          canvas_geometry::PinPos(canvas->router_view().block(rc_target), 100);
      canvas->StepSmokeMousePress(wire_mid, Qt::RightButton);
      canvas->StepSmokeMouseMove(QPointF(target_in_pt.x, target_in_pt.y));
      canvas->StepSmokeMouseRelease(QPointF(target_in_pt.x, target_in_pt.y),
                                    Qt::RightButton);
      require(canvas->conn_count() == 2u,
              "right-drag from wire to compatible input port must branch");

      // Ctrl+LeftDrag branch, Reverse drag (input port -> wire), Selected-wire Ctrl+Click branch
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
      const localroute::Id br_wire =
          canvas->AddWire(br_src, 200, br_dst, 100);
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

      // Solder joint cleanup when deleting fan-out branch & endpoint reattach / detach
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

      // Endpoint reattach onto compatible port & detach to red stub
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

      // R2024a+ Preserve Alignment green linkage + Space override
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
      const double peer_y_before = canvas->router_view().block(pa_peer).rect.t;
      canvas->StepSmokeMousePress(QPointF(0.0, 0.0), Qt::LeftButton);
      canvas->StepSmokeMouseMove(QPointF(0.0, 30.0));
      require(canvas->StepSmokePreserveAlignCount() >= 1u,
              "dragging >=3-port hub must compute Preserve Alignment linked peer");
      canvas->StepSmokeMouseRelease(QPointF(0.0, 30.0), Qt::LeftButton);
      require(std::abs((canvas->router_view().block(pa_peer).rect.t - peer_y_before) -
                       30.0) < 1e-6 &&
                  canvas->Undo() &&
                  std::abs(canvas->router_view().block(pa_peer).rect.t - peer_y_before) <
                      1e-6,
              "Preserve Alignment must move linked 1-port peer and undo atomically");
      canvas->StepSmokeKeyPress(Qt::Key_Space);
      canvas->StepSmokeMousePress(QPointF(0.0, 0.0), Qt::LeftButton);
      canvas->StepSmokeMouseMove(QPointF(0.0, 30.0));
      canvas->StepSmokeMouseRelease(QPointF(0.0, 30.0), Qt::LeftButton);
      canvas->StepSmokeKeyRelease(Qt::Key_Space);
      require(std::abs(canvas->router_view().block(pa_peer).rect.t - peer_y_before) <
                  1e-6,
              "holding Space during drag must disable Preserve Alignment linkage");

      // Tunnel (grad_pin) & Hop crossing styles on orthogonal crossings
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
      require(canvas->StepSmokeAreaCount() == 1u &&
                  canvas->block_count() == 0u,
              "deleting inner block must preserve enclosing Area");
      canvas->ClearSelection();
      canvas->StepSmokeMousePress(QPointF(-80.0, -80.0), Qt::LeftButton);
      canvas->StepSmokeMouseMove(QPointF(80.0, 80.0));
      canvas->StepSmokeMouseRelease(QPointF(80.0, 80.0), Qt::LeftButton);
      canvas->DeleteSelection();
      require(canvas->StepSmokeAreaCount() == 0u && canvas->Undo() &&
                  canvas->StepSmokeAreaCount() == 1u,
              "fully-contained marquee must select/delete Area and undo");

      // Format Painter (Esc exits) vs Trace Mode (Esc does NOT clear; Ctrl+Shift+H clears)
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
      require(canvas->format_painter_active(),
              "Format Painter must become active");
      canvas->StepSmokeMousePress(QPointF(200.0, 0.0), Qt::LeftButton);
      canvas->StepSmokeMouseRelease(QPointF(200.0, 0.0), Qt::LeftButton);
      require(canvas->canvas_model().FindBlock(fmt_dst)->fill_color ==
                  0xFFDCEEFFu,
              "Format Painter click must copy source visual styling");
      canvas->StepSmokeKeyPress(Qt::Key_Escape);
      require(!canvas->format_painter_active(),
              "Esc must exit Format Painter");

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
                  canvas->hierarchy_breadcrumb().contains(
                      QStringLiteral("Sub")),
              "LookUnderMask must enter masked subsystem");
      require(canvas->NavigateHistoryBack() &&
                  !canvas->hierarchy_breadcrumb().contains(
                      QStringLiteral("Sub")),
              "Ctrl+[ history back must return to parent page");
      require(canvas->NavigateHistoryForward() &&
                  canvas->hierarchy_breadcrumb().contains(
                      QStringLiteral("Sub")),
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
                  canvas->canvas_model().BlockShouldShowName(std_id, true,
                                                             false) &&
                  canvas->canvas_model().BlockShouldShowName(goto_id, false,
                                                             false),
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
      const localroute::Id sp_orig =
          canvas->AddWire(sp_a, 200, sp_b, 100);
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

      // Batch 1 regression 3: Ctrl+G CreateSubsystem no orphan dangling wires & Undo/Redo.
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
                  canvas->block_count() == 2u && canvas->conn_count() == 1u &&
                  canvas->NavigateToParent(),
              "created subsystem must contain grouped blocks and internal wire");
      require(canvas->Undo() && canvas->block_count() == 4u &&
                  canvas->conn_count() == 3u &&
                  !canvas->EnterSubsystem(created_sub_id),
              "Ctrl+G undo must restore inner blocks and remove child page");
      require(canvas->Redo() && canvas->block_count() == 3u &&
                  canvas->conn_count() == 2u &&
                  canvas->EnterSubsystem(created_sub_id) &&
                  canvas->block_count() == 2u && canvas->NavigateToParent(),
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
      canvas->StepSmokeMouseRelease(QPointF(child_in.x, child_in.y), Qt::LeftButton);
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

      // Batch 2 & 3 regression 1: Area move (+Undo/Redo), Alt+drag Area-only,
      // and Ctrl+drag Area duplicate (+Undo).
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

      // Batch 2 & 3 regression 2: Single-input wire guard vs Simscape multi-conn.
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
      elec_tmpl.domain = SimscapeDomain::kElectrical;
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
              "Simscape physical port must allow multiple conserving connections");

      // Batch 2 & 3 regression 3: Non-destructive compilation visual preview.
      CanvasSignalState* test_sig = canvas->mutable_canvas_model().FindSignal(1);
      require(test_sig != nullptr, "signal 1 must exist for preview test");
      test_sig->domain = SimscapeDomain::kMechanical;
      test_sig->logged = true;
      test_sig->sample_time = "0.05";
      canvas->SetCompilationVisualPreviewEnabled(true);
      canvas->SetCompilationVisualPreviewEnabled(false);
      require(test_sig->domain == SimscapeDomain::kMechanical &&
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
        canvas->StepSmokeWheel(anchor, 120, Qt::ControlModifier);
      }
      require(canvas->zoom() > 1.05, "wheel zoom-in precondition must raise zoom");
      const QPointF vp_center_px(canvas->width() * 0.5, canvas->height() * 0.5);
      const QPointF center_before_0 =
          canvas->StepSmokeScreenToWorld(vp_center_px);
      canvas->StepSmokeKeyPress(Qt::Key_Space);
      canvas->StepSmokeKeyPress(Qt::Key_0);
      canvas->StepSmokeKeyRelease(Qt::Key_Space);
      const QPointF center_after_0 =
          canvas->StepSmokeScreenToWorld(vp_center_px);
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
      std::cout << "UI_TESTS_PASS wheel_anchor=1 wheel_modes=1 space_modes=1 "
                   "minimap_hold=1 space_pan=1 rotation_undo=1 "
                   "edge_autoscroll=1 shift_timing=1 right_drag_clone=1 "
                   "branch_gestures=1 endpoint_reattach=1 signal_healing=1 "
                   "preserve_align=1 tunnel_hop=1 area_marquee=1 "
                   "format_painter_trace=1 mask_history=1 narrow_bar_names=1 "
                   "dangling_rigid_select_delete=1 "
                   "clipboard_internal_wire=1 align_distribute=1 match_size=1 "
                   "inline_guard=1 hierarchy_roundtrip=1 area_group=1 "
                   "port_guard=1 preview_nondestructive=1 shortcuts=1 "
                   "name_flip_nudge_merge=1 undo_limit=101"
                << std::endl;
      if (!smoke_out_path.isEmpty()) {
        std::ofstream fout(smoke_out_path.toStdString());
        fout << "UI_TESTS_PASS wheel_anchor=1 wheel_modes=1 space_modes=1 "
                "minimap_hold=1 space_pan=1 rotation_undo=1 "
                "edge_autoscroll=1 shift_timing=1 right_drag_clone=1 "
                "branch_gestures=1 endpoint_reattach=1 signal_healing=1 "
                "preserve_align=1 tunnel_hop=1 area_marquee=1 "
                "format_painter_trace=1 mask_history=1 narrow_bar_names=1 "
                "dangling_rigid_select_delete=1 "
                "clipboard_internal_wire=1 align_distribute=1 match_size=1 "
                "inline_guard=1 hierarchy_roundtrip=1 area_group=1 "
                "port_guard=1 preview_nondestructive=1 shortcuts=1 "
                "name_flip_nudge_merge=1 undo_limit=101\n";
      }
      return 0;
    }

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

    // Exercise gap crossing fade rendering.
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
      const int ctx_before = canvas->context_menu_trigger_count();
      canvas->SetSuppressContextMenuPopupForTest(true);
      canvas->StepSmokeMousePress(p2, Qt::LeftButton);
      canvas->StepSmokeMouseMove(p2 + QPointF(15.0, 0.0));
      canvas->StepSmokeContextMenu(QPointF(-800.0, -800.0));
      canvas->SetSuppressContextMenuPopupForTest(false);
      if (canvas->context_menu_trigger_count() != ctx_before + 1) {
        throw std::runtime_error(
            "smoke closing contextMenu did not dispatch contextMenuEvent");
      }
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
