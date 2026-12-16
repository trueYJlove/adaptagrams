// Editor-to-disk regression for bringing a nested subtree across pages and
// preserving pending inspector edits when switching documents.
// See docs/guide/15_testing_and_benchmarks.md.

#include <QMouseEvent>
#include <QTabBar>
#include <QWindow>
#include <algorithm>

#include "canvas/core/model_serializer.h"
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

// Use the production startup preset and save shortcut. Only the path picker
// is replaced; a fresh, empty canvas must recover the model from disk alone.
void TestShowcaseRoundTrip() {
  class ShowcaseWindow final : public MainWindow {
   public:
    ShowcaseWindow() : MainWindow(-3) {}
    QString destination;

   protected:
    QString ChooseSavePath(const QString&) override { return destination; }
  };

  QTemporaryDir directory;
  require(directory.isValid(), "showcase scratch directory");
  const QString path = directory.filePath("showcase.json");
  {
    ShowcaseWindow window;
    window.destination = path;
    window.show();
    window.activateWindow();
    auto* canvas = window.canvas_widget();
    WaitForRouting(*canvas);
    Ctrl(canvas, Qt::Key_S);
    require(canvas->project_path() == path && !canvas->is_project_dirty() &&
                window.close(),
            "Ctrl+S must save and close the built-in showcase cleanly");
  }
  canvas::core::SerializedProject saved;
  require(canvas::core::ModelSerializer::LoadFromFile(path, &saved) &&
              saved.pages.size() == 1 &&
              saved.pages.front().routes.size() == 12,
          "save all twelve routes, not just enough to re-route on open");
  CanvasWidget reopened;
  require(reopened.LoadProjectFile(path) && reopened.block_count() == 13 &&
              reopened.conn_count() == 12 && !reopened.is_project_dirty() &&
              !reopened.can_undo(),
          "reopen the complete showcase without importing history");
  const auto& model = reopened.canvas_model();
  const auto* pid = model.FindBlock(5);
  const auto* error = model.FindSignal(5);
  const auto* bus = model.FindSignal(8);
  require(pid && pid->name == "PID Controller" && error &&
              error->name == "err_sig" && bus && bus->name == "Bus.cmd",
          "the controller and named signals must survive reload");
  const auto& notes = model.annotations();
  require(notes.size() == 3 &&
              std::any_of(notes.begin(), notes.end(),
                          [](const auto& note) {
                            return note.kind == CanvasAnnotationKind::kNote &&
                                   note.tex_enabled &&
                                   note.connectors.size() == 1 &&
                                   note.connectors.front().target_block_id == 5;
                          }),
          "the TeX note must remain linked to the controller");
  std::cout << "BUILTIN_PROJECT_PASS preset=showcase" << std::endl;
}

localroute::Id SingleBlockId(const CanvasWidget& canvas) {
  require(canvas.block_count() == 1, "expected one block on the page");
  return canvas.router_view().all_blocks().begin()->first;
}

// A straight automatic line could disappear and be recomputed on load
// without anyone noticing. Drag an interior segment through the editor and
// keep an independent, pre-clipboard oracle for this exact manual polyline.
std::vector<localroute::Point> DragLeafSegment(CanvasWidget& canvas,
                                               localroute::Id wire) {
  WaitForRouting(canvas);
  const auto original = canvas.router_view().route(wire).points;
  require(original.size() >= 4 && original[1].x == original[2].x,
          "leaf needs an interior vertical segment");
  const QPointF start(original[1].x, (original[1].y + original[2].y) / 2);
  const auto end = start + QPointF(24, 0);
  const auto history = canvas.undo_count();
  CanvasTestPeer::StepSmokeMousePress(&canvas, start, Qt::LeftButton);
  CanvasTestPeer::StepSmokeMouseMove(&canvas, end);
  CanvasTestPeer::StepSmokeMouseRelease(&canvas, end, Qt::LeftButton);
  WaitForRouting(canvas);
  const auto& route = canvas.router_view().route(wire);
  require(route.status == localroute::Status::kValid && route.user_modified &&
              route.points.size() >= 4 && route.points != original &&
              canvas.undo_count() == history + 1,
          "leaf segment drag must commit one manual route edit");
  return route.points;
}

struct LeafFixture {
  CanvasSignalState signal;
  std::vector<localroute::Point> points;
  CanvasWidget::RouteMode mode;
};

localroute::Conn CheckLeaf(CanvasWidget& canvas, const LeafFixture& fixture,
                           const char* parameter,
                           const localroute::Conn* expected = nullptr) {
  WaitForRouting(canvas);
  require(canvas.route_mode() == fixture.mode && canvas.block_count() == 2 &&
              canvas.conn_count() == 1,
          "leaf must contain both gain blocks and one wire in the chosen mode");
  const auto& conn = canvas.router_view().all_conns().begin()->second;
  const auto* source = canvas.canvas_model().FindBlock(conn.src);
  const auto* target = canvas.canvas_model().FindBlock(conn.dst);
  require(source && source->main_parameter == parameter && target &&
              target->main_parameter == "1" && conn.sp == 200 && conn.dp == 100,
          "undo, move and reload must retain the leaf connection and values");
  if (expected) {
    require(conn.id == expected->id && conn.src == expected->src &&
                conn.dst == expected->dst,
            "the restored wire and both endpoint IDs must belong to this leaf");
  }
  const auto* visual = canvas.canvas_model().FindSignal(conn.id);
  const auto& signal = fixture.signal;
  require(visual && visual->name == signal.name && visual->visible_name &&
              visual->label_offset_custom &&
              visual->label_t == signal.label_t &&
              visual->label_dx == signal.label_dx &&
              visual->label_dy == signal.label_dy &&
              visual->extra_labels == signal.extra_labels,
          "leaf must preserve the main label, custom offsets and extra labels");
  const auto& route = canvas.router_view().route(conn.id);
  require(route.status == localroute::Status::kValid && route.user_modified &&
              route.points == fixture.points,
          "leaf must preserve all manual bends, not an auto-routed substitute");
  return conn;
}

void CheckSavedTree(const QString& path,
                    const std::vector<localroute::Id>& ancestry,
                    localroute::Id wire, const LeafFixture& fixture) {
  canvas::core::SerializedProject saved;
  require(
      canvas::core::ModelSerializer::LoadFromFile(path, &saved) &&
          saved.pages.size() == 5 && saved.active_page_id == ancestry.back() &&
          saved.navigation_stack == ancestry,
      "disk must contain root, empty source and exact destination ancestry");
  for (const auto& page : saved.pages) {
    if (page.page_id == saved.active_page_id) {
      require(page.routes.size() == 1 && page.routes.front().first == wire &&
                  page.routes.front().second.user_modified &&
                  page.routes.front().second.points == fixture.points,
              "disk must retain the leaf wire ID and exact manual bends");
      return;
    }
  }
  require(false, "disk must contain the active leaf page");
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
  const auto a = canvas->AddBlockFromTemplate(gain, {-210, -80});
  const auto b = canvas->AddBlockFromTemplate(gain, {210, 80});
  CanvasSignalState signal;
  signal.name = "gain-out";
  signal.visible_name = true;
  signal.label_offset_custom = true;
  signal.label_t = 0.125;
  signal.label_dx = 7;
  signal.label_dy = -18;
  signal.extra_labels.emplace_back("output", 0.875);
  const auto wire = canvas->AddWire(a, 200, b, 100, &signal);
  require(wire != 0, "wire the original leaf");
  const LeafFixture fixture{signal, DragLeafSegment(*canvas, wire), mode};
  const auto original = CheckLeaf(*canvas, fixture, "1");
  require(canvas->NavigateToPageIndex(1) && canvas->SaveProjectFile(path),
          "save the original project's source page");

  // Copy before cutting: undoing only the destination paste must leave
  // the original manual route in a clean, independently editable subtree.
  CanvasTestPeer::StepSmokeSelectBlocks(canvas, {moving});
  Ctrl(canvas, Qt::Key_C);
  require(!canvas->is_project_dirty() && SingleBlockId(*canvas) == moving &&
              canvas->NavigateToHierarchyTarget(destination, 0),
          "copy must leave the source unchanged");
  Ctrl(canvas, Qt::Key_V);
  const auto copy = SingleBlockId(*canvas);
  require(copy != moving && canvas->EnterSubsystem(copy) &&
              canvas->EnterSubsystem(SingleBlockId(*canvas)),
          "enter an independent copy of the nested leaf");
  const auto copied = CheckLeaf(*canvas, fixture, "1");
  require(copied.id != wire && copied.src != a && copied.dst != b &&
              canvas->NavigateToPageIndex(1),
          "copy must remap the leaf wire and both endpoint IDs");
  Ctrl(canvas, Qt::Key_Z);
  require(canvas->block_count() == 0 && !canvas->is_project_dirty() &&
              canvas->NavigateToHierarchyTarget(leaf, moving),
          "undoing the copy must restore the clean source");
  CheckLeaf(*canvas, fixture, "1", &original);
  require(canvas->NavigateToPageIndex(1), "return to the source page");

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
  const auto pasted = CheckLeaf(*canvas, fixture, "1");
  require(pasted.id != wire && pasted.src != a && pasted.dst != b,
          "pasted leaf wire and endpoints must have fresh IDs");
  CanvasTestPeer::StepSmokeSelectBlocks(canvas, {pasted.src});
  auto* field = window.property_inspector()->block_param_edit();
  field->setFocus();
  QApplication::processEvents();
  require(field->hasFocus() && field->text() == QStringLiteral("1"),
          "inspector must target the pasted block");
  field->selectAll();
  field->insert(QStringLiteral("42"));
  Ctrl(field, Qt::Key_S);
  CheckLeaf(*canvas, fixture, "42", &pasted);
  require(!canvas->is_project_dirty(),
          "Ctrl+S must commit focused inspector text in the nested page");
  CheckSavedTree(path, {destination, moved, moved_leaf}, pasted.id, fixture);

  CanvasWidget reopened;
  reopened.SetRouteMode(mode);
  require(reopened.LoadProjectFile(path) &&
              reopened.current_page_id() == moved_leaf &&
              reopened.BreadcrumbSegments().size() == 4 &&
              !reopened.is_project_dirty() && !reopened.can_undo(),
          "reopen the saved nested page without importing session history");
  CheckLeaf(reopened, fixture, "42", &pasted);
  require(reopened.NavigateToHierarchyTarget(source, 0) &&
              reopened.block_count() == 0,
          "saved source must stay empty, without another copy of the leaf");

  Ctrl(canvas, Qt::Key_Z);
  CheckLeaf(*canvas, fixture, "1", &pasted);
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
              canvas->NavigateToHierarchyTarget(leaf, moving),
          "undo cut must bring back the untouched original subtree");
  CheckLeaf(*canvas, fixture, "1", &original);
  require(canvas->NavigateToPageIndex(1), "return to the restored source");
  Ctrl(canvas, Qt::Key_Y);
  require(canvas->block_count() == 0 &&
              canvas->NavigateToHierarchyTarget(destination, 0),
          "redo cut independently on the source parent");
  Ctrl(canvas, Qt::Key_Y);
  require(SingleBlockId(*canvas) == moved &&
              canvas->NavigateToHierarchyTarget(moved_leaf, moved),
          "redo paste must recover the destination ancestry and leaf history");
  CheckLeaf(*canvas, fixture, "1", &pasted);
  require(canvas->is_project_dirty(), "leaf is still before its save point");
  Ctrl(canvas, Qt::Key_Y);
  CheckLeaf(*canvas, fixture, "42", &pasted);
  require(!canvas->is_project_dirty(),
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
  TestShowcaseRoundTrip();
  TestInspectorTextWhenSwitchingTabs(basic);
  for (const auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    TestCrossPageProjectRoundTrip(basic, mode);
  }
}

}  // namespace ui_tests
