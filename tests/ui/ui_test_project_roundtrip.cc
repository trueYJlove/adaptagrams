// Editor-to-disk regression for bringing a nested subtree across pages and
// preserving pending inspector edits when switching documents.
// See docs/guide/15_testing_and_benchmarks.md.

#include <QMouseEvent>
#include <QTabBar>
#include <QWindow>

#include "ui_test_common.h"

namespace ui_tests {
namespace {

void Ctrl(QWidget* target, int key) {
  target->setFocus();
  QApplication::processEvents();
  require(target->hasFocus(), "project shortcut must go to the focused widget");
  QKeyEvent press(QEvent::KeyPress, key, Qt::ControlModifier);
  QKeyEvent release(QEvent::KeyRelease, key, Qt::ControlModifier);
  QApplication::sendEvent(target, &press);
  QApplication::sendEvent(target, &release);
  QApplication::processEvents();
}

localroute::Id SingleBlockId(const CanvasWidget& canvas) {
  require(canvas.block_count() == 1, "expected one block on the page");
  return canvas.router_view().all_blocks().begin()->first;
}

localroute::Id CheckLeaf(const CanvasWidget& canvas, const char* parameter) {
  require(canvas.block_count() == 2 && canvas.conn_count() == 1,
          "leaf must contain both gain blocks and their connection");
  const auto& conn = canvas.router_view().all_conns().begin()->second;
  const auto* source = canvas.canvas_model().FindBlock(conn.src);
  const auto* target = canvas.canvas_model().FindBlock(conn.dst);
  require(source && source->main_parameter == parameter && target &&
              target->main_parameter == "1" && conn.sp == 200 && conn.dp == 100,
          "undo, move and reload must retain the leaf connection and values");
  return conn.src;
}

void TestCrossPageProjectRoundTrip(const BlockTemplate& basic,
                                   CanvasWidget::RouteMode mode) {
  QTemporaryDir directory;
  require(directory.isValid(), "project round-trip scratch directory");
  const QString path = directory.filePath("cross-page.json");
  MainWindow window(0);
  window.resize(1400, 820);
  window.show();
  window.activateWindow();
  auto* canvas = window.canvas_widget();
  canvas->SetRouteMode(mode);

  BlockTemplate subsystem = basic;
  subsystem.kind = BlockKind::kSubsystem;
  subsystem.shape = BlockShape::kSubsystem;
  subsystem.name = subsystem.block_name = QStringLiteral("Subsystem");
  BlockTemplate gain = basic;
  gain.kind = BlockKind::kGain;
  gain.name = gain.block_name = QStringLiteral("Gain");
  gain.main_parameter = QStringLiteral("1");
  const auto source = canvas->AddBlockFromTemplate(subsystem, {-200, 0});
  const auto destination = canvas->AddBlockFromTemplate(subsystem, {200, 0});
  require(canvas->EnterSubsystem(destination) && canvas->NavigateToParent() &&
              canvas->EnterSubsystem(source),
          "create two independent parent pages");
  const auto moving = canvas->AddBlockFromTemplate(subsystem, {});
  require(canvas->EnterSubsystem(moving), "enter the subtree to move");
  const auto leaf = canvas->AddBlockFromTemplate(subsystem, {});
  require(canvas->EnterSubsystem(leaf), "enter the nested leaf");
  const auto a = canvas->AddBlockFromTemplate(gain, {-120, 0});
  const auto b = canvas->AddBlockFromTemplate(gain, {120, 0});
  require(canvas->AddWire(a, 200, b, 100) != 0, "wire the original leaf");
  require(canvas->NavigateToPageIndex(1) && canvas->SaveProjectFile(path),
          "save the original project's source page");

  CanvasTestPeer::StepSmokeSelectBlocks(canvas, {moving});
  Ctrl(canvas, Qt::Key_X);
  require(canvas->block_count() == 0 && canvas->is_project_dirty() &&
              canvas->NavigateToHierarchyTarget(destination, 0),
          "cut must detach precisely the selected subtree");
  Ctrl(canvas, Qt::Key_V);
  const auto moved = SingleBlockId(*canvas);
  require(moved != moving && canvas->EnterSubsystem(moved),
          "paste must reparent the subtree and allocate a fresh owner");
  const auto moved_leaf = SingleBlockId(*canvas);
  require(moved_leaf != leaf && canvas->EnterSubsystem(moved_leaf),
          "paste must remap the nested owner's page too");
  const auto moved_a = CheckLeaf(*canvas, "1");
  require(moved_a != a, "pasted leaf block must have a fresh ID");
  CanvasTestPeer::StepSmokeSelectBlocks(canvas, {moved_a});
  auto* field = window.property_inspector()->block_param_edit();
  field->setFocus();
  QApplication::processEvents();
  require(field->hasFocus() && field->text() == QStringLiteral("1"),
          "inspector must target the pasted block");
  field->selectAll();
  field->insert(QStringLiteral("42"));
  Ctrl(field, Qt::Key_S);
  require(!canvas->is_project_dirty() && CheckLeaf(*canvas, "42") == moved_a,
          "Ctrl+S must commit focused inspector text in the nested page");

  CanvasWidget reopened;
  reopened.SetRouteMode(mode);
  require(reopened.LoadProjectFile(path) &&
              reopened.current_page_id() == moved_leaf &&
              reopened.BreadcrumbSegments().size() == 4 &&
              !reopened.is_project_dirty() && !reopened.can_undo(),
          "reopen the saved nested page without importing session history");
  CheckLeaf(reopened, "42");
  require(reopened.NavigateToHierarchyTarget(source, 0) &&
              reopened.block_count() == 0,
          "saved source must stay empty, without another copy of the leaf");

  Ctrl(canvas, Qt::Key_Z);
  CheckLeaf(*canvas, "1");
  require(canvas->NavigateToPageIndex(1) &&
              canvas->current_page_id() == destination &&
              canvas->is_project_dirty(),
          "an inactive leaf's undone edit must still mark the project dirty");
  Ctrl(canvas, Qt::Key_Z);
  require(canvas->block_count() == 0 &&
              canvas->NavigateToHierarchyTarget(source, 0),
          "undo paste from the destination parent's history");
  Ctrl(canvas, Qt::Key_Z);
  require(SingleBlockId(*canvas) == moving &&
              canvas->NavigateToHierarchyTarget(leaf, moving) &&
              CheckLeaf(*canvas, "1") == a && canvas->NavigateToPageIndex(1),
          "undo cut must bring back the untouched original subtree");
  Ctrl(canvas, Qt::Key_Y);
  require(canvas->block_count() == 0 &&
              canvas->NavigateToHierarchyTarget(destination, 0),
          "redo cut independently on the source parent");
  Ctrl(canvas, Qt::Key_Y);
  require(SingleBlockId(*canvas) == moved &&
              canvas->NavigateToHierarchyTarget(moved_leaf, moved),
          "redo paste must recover the destination ancestry and leaf history");
  CheckLeaf(*canvas, "1");
  require(canvas->is_project_dirty(), "leaf is still before its save point");
  Ctrl(canvas, Qt::Key_Y);
  require(CheckLeaf(*canvas, "42") == moved_a && !canvas->is_project_dirty(),
          "redo leaf inspector edit must return to the exact save point");
}

void ClickTab(MainWindow& window, int index) {
  auto* tabs = window.tab_widget()->tabBar();
  // Dispatch through the window so Qt applies its ordinary widget targeting
  // and focus rules instead of invoking the tab-change signal directly.
  const QPoint mouse = tabs->mapTo(&window, tabs->tabRect(index).center());
  const QPoint global = window.mapToGlobal(mouse);
  QMouseEvent down(QEvent::MouseButtonPress, mouse, mouse, global,
                   Qt::LeftButton, Qt::LeftButton, Qt::NoModifier);
  QMouseEvent up(QEvent::MouseButtonRelease, mouse, mouse, global,
                 Qt::LeftButton, Qt::NoButton, Qt::NoModifier);
  QApplication::sendEvent(window.windowHandle(), &down);
  QApplication::sendEvent(window.windowHandle(), &up);
  QApplication::processEvents();
  require(window.tab_widget()->currentIndex() == index, "switch project tab");
}

void TestInspectorTextWhenSwitchingTabs(const BlockTemplate& basic) {
  QTemporaryDir directory;
  require(directory.isValid(), "tab switch test scratch directory");
  const QString path = directory.filePath("original.json");
  MainWindow window(0);
  window.resize(1400, 820);
  window.show();
  window.activateWindow();
  auto* canvas = window.canvas_widget();
  BlockTemplate subsystem = basic;
  subsystem.shape = BlockShape::kSubsystem;
  const auto sid = canvas->AddBlockFromTemplate(subsystem, {-200, 0});
  require(canvas->EnterSubsystem(sid), "create child for the second tab");
  BlockTemplate gain = basic;
  gain.kind = BlockKind::kGain;
  gain.main_parameter = QStringLiteral("2");
  const auto child = canvas->AddBlockFromTemplate(gain, {});
  require(canvas->NavigateToParent(), "return from new child");
  gain.main_parameter = QStringLiteral("1");
  const auto bid = canvas->AddBlockFromTemplate(gain, {200, 0});
  require(canvas->SaveProjectFile(path), "establish original save point");
  emit canvas->OpenSubsystemInNewTabRequested(sid);
  auto* second = window.canvas_widget();
  require(window.tab_widget()->count() == 2 && second != canvas,
          "open an independently editable copy in the second tab");
  CanvasTestPeer::StepSmokeSelectBlocks(second, {child});
  ClickTab(window, 0);
  CanvasTestPeer::StepSmokeSelectBlocks(canvas, {bid});
  auto* edit = window.property_inspector()->block_param_edit();
  edit->setFocus();
  QApplication::processEvents();
  require(edit->hasFocus() && edit->text() == QStringLiteral("1"),
          "focus the first tab's inspector");
  const auto undo_count = canvas->undo_count();
  edit->selectAll();
  edit->insert(QStringLiteral("42"));
  ClickTab(window, 1);
  require(canvas->canvas_model().FindBlock(bid)->main_parameter == "42" &&
              canvas->undo_count() == undo_count + 1 &&
              canvas->is_project_dirty() &&
              second->canvas_model().FindBlock(child)->main_parameter == "2" &&
              !second->is_project_dirty(),
          "tab switch must commit focused text only in its original document");

  ClickTab(window, 0);
  require(edit->text() == QStringLiteral("42"),
          "returning to the original tab must expose its committed value");
  Ctrl(edit, Qt::Key_S);
  CanvasWidget reopened;
  require(!canvas->is_project_dirty() &&
              canvas->undo_count() == undo_count + 1 &&
              reopened.LoadProjectFile(path) &&
              reopened.canvas_model().FindBlock(bid)->main_parameter == "42",
          "Ctrl+S after switching tabs must persist the edit exactly once");
}

}  // namespace

void RunCrossPageProjectRoundTrip(const BlockTemplate& basic) {
  TestInspectorTextWhenSwitchingTabs(basic);
  for (const auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    TestCrossPageProjectRoundTrip(basic, mode);
  }
}

}  // namespace ui_tests
