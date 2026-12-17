// UI integration tests for pointer drags, wheel zoom, shortcuts, and edge
// scroll.
// Exercises CanvasWidget::DragKind flows end-to-end via CanvasTestPeer.
// See docs/guide/15_testing_and_benchmarks.md

#include <QFileDialog>
#include <QImage>
#include <limits>
#include <memory>
#include <optional>
#include <utility>

#include "ui_test_common.h"

#ifdef Q_OS_WIN
#include <qt_windows.h>
#endif

namespace ui_tests {
namespace {

class ProjectWindow final : public MainWindow {
 public:
  ProjectWindow() : MainWindow(0) {}
  QMessageBox::StandardButton reply = QMessageBox::Cancel;
  QString destination;
  int prompts = 0;
  int failures = 0;
  int choices = 0;

  void AnswerSaveFailure(const QString& path, bool save_as,
                         const char* stage = "open:") {
    require(!answer_ && retry_path_.isEmpty(), "previous save answer not used");
    answer_ = SaveAnswer{path, save_as, stage};
  }

 protected:
  QMessageBox::StandardButton AskToSave(CanvasWidget*) override {
    ++prompts;
    return reply;
  }
  QString ChooseSavePath(const QString& current) override {
    if (!retry_path_.isEmpty()) {
      require(current == retry_path_, "save picker must start at failed path");
      retry_path_.clear();
    }
    ++choices;
    return destination;
  }
  bool AskToSaveElsewhere(const QString& path,
                          const std::string& error) override {
    const auto answer = std::exchange(answer_, std::nullopt);
    require(
        answer && answer->path == path && error.rfind(answer->stage, 0) == 0,
        "report the failing path and write stage");
    if (answer->save_as) retry_path_ = path;
    ++failures;
#ifdef Q_OS_WIN
    // Qt 5.12.11 on Windows crashes in QMessageBox::exec with qoffscreen.
    // Keep the real locked file/SaveCanvas path under CTest. A separate
    // qualified qwindows entry point exercises the actual modal widgets.
    if (QApplication::platformName() == QLatin1String("offscreen"))
      return answer->save_as;
#endif
    bool checked = false;
    QTimer driver;
    driver.setSingleShot(true);
    QObject::connect(&driver, &QTimer::timeout, this, [&] {
      auto* box = qobject_cast<QMessageBox*>(QApplication::activeModalWidget());
      if (!box) return;
      auto* cancel = box->button(QMessageBox::Cancel);
      if (box->windowTitle() == QStringLiteral("保存失败") &&
          box->textFormat() == Qt::PlainText && box->text().contains(path) &&
          box->detailedText() == QString::fromStdString(error) && cancel &&
          box->defaultButton() == cancel) {
        for (auto* button : box->buttons()) {
          if (button->text() == QStringLiteral("另存为...")) {
            checked = true;
            (answer->save_as ? button : cancel)->click();
            return;
          }
        }
      }
      box->reject();
    });
    driver.start(0);
    const bool selected = MainWindow::AskToSaveElsewhere(path, error);
    require(checked && selected == answer->save_as,
            "actual save warning must offer Cancel and Save As");
    return selected;
  }
  void ShowProjectError(const QString&) override { ++failures; }

 private:
  struct SaveAnswer {
    QString path;
    bool save_as;
    const char* stage;
  };
  std::optional<SaveAnswer> answer_;
  QString retry_path_;
};

class BookmarkCanvas final : public CanvasWidget {
 public:
  explicit BookmarkCanvas(const QString& path) : path_(path) {
    LoadTopology(0);
  }

 protected:
  std::unique_ptr<QSettings> OpenViewmarkSettings() const override {
    return std::make_unique<QSettings>(path_, QSettings::IniFormat);
  }

 private:
  QString path_;
};

void TestProjectSessions(const BlockTemplate& basic, const BlockTemplate& sub) {
  QTemporaryDir dir;
  require(dir.isValid(), "session test temp dir");
  ProjectWindow win;
  auto* root = win.canvas_widget();
  const auto sid = root->AddBlockFromTemplate(sub, {});
  root->AddBlockFromTemplate(basic, {-200, 0});
  require(root->EnterSubsystem(sid), "enter first level");
  const auto nested = root->AddBlockFromTemplate(sub, {});
  require(root->EnterSubsystem(nested), "enter second level");
  root->AddBlockFromTemplate(basic, {});
  const auto path = dir.filePath("root.json");
  require(root->NavigateToPageIndex(0) && root->SaveProjectFile(path),
          "save a three-page project");
  require(root->NavigateToHierarchyTarget(nested, sid) &&
              root->BreadcrumbSegments().size() == 3 &&
              !root->is_project_dirty(),
          "deep tree navigation must terminate and preserve the saved state");
  root->AddBlockFromTemplate(basic, {200, 0});
  require(root->NavigateToPageIndex(0) && root->is_project_dirty(),
          "inactive child edits must count");
  require(root->NavigateToHierarchyTarget(nested, sid) && root->Undo() &&
              !root->is_project_dirty() && root->Redo() &&
              root->is_project_dirty() && root->NavigateToPageIndex(0),
          "per-page undo must track the project save point");

  auto disk = [&]() {
    canvas::core::SerializedProject out;
    require(canvas::core::ModelSerializer::LoadFromFile(path, &out),
            "root must always reopen");
    return out;
  };
  emit root->OpenSubsystemInNewTabRequested(sid);
  auto* copy = win.canvas_widget();
  require(copy != root && copy->project_path().isEmpty(),
          "independent subsystem tab must have no inherited path");
  copy->AddBlockFromTemplate(basic, {-150, 0});
  auto save = [&]() {
    require(QMetaObject::invokeMethod(&win, "OnSaveProjectClicked"),
            "ordinary save entry point");
  };
  save();
  require(win.choices == 1 && copy->project_path().isEmpty() &&
              copy->is_project_dirty() && disk().pages.size() == 3,
          "cancelling initial save keeps both documents unchanged");
  win.destination = path;
  save();
  require(
      win.failures == 1 && copy->is_project_dirty() && disk().pages.size() == 3,
      "cannot overwrite another open document");
  win.destination = dir.filePath("clone.json");
  save();
  require(copy->project_path() == win.destination &&
              !copy->is_project_dirty() && root->project_path() == path &&
              disk().pages.size() == 3,
          "save-as must only bind the current tab");
  CanvasWidget reopened;
  reopened.LoadTopology(0);
  require(reopened.LoadProjectFile(win.destination) &&
              reopened.block_count() == 2 && reopened.EnterSubsystem(nested) &&
              reopened.block_count() == 2,
          "subsystem copy includes all saved descendants");

  copy->AddBlockFromTemplate(basic, {250, 0});
  win.tab_widget()->setCurrentIndex(0);
  emit win.tab_widget()->tabCloseRequested(1);
  require(win.tab_widget()->count() == 2 && copy->is_project_dirty(),
          "cancelling close must keep a background tab");
  save();
  require(!root->is_project_dirty() && disk().pages.at(2).blocks.size() == 2 &&
              copy->is_project_dirty(),
          "saving root must not clear clone");
  root->SetShowSignalDimensions(!root->show_signal_dimensions());
  require(root->is_project_dirty(), "document display flags mark changes");
  QMetaObject::invokeMethod(&win, "OnClearCanvas");
  require(root->block_count() == 2 && root->is_project_dirty(),
          "cancel clear keeps live project");
  win.reply = QMessageBox::Save;
  const auto before = win.prompts;
  require(win.close() && win.prompts == before + 2 &&
              !copy->is_project_dirty() && !root->is_project_dirty(),
          "window close must save each dirty tab, not just the active one");
  require(
      reopened.LoadProjectFile(win.destination) && reopened.block_count() == 3,
      "background tab was saved to its own path");

  ProjectWindow unsaved;
  auto* c = unsaved.canvas_widget();
  c->AddBlockFromTemplate(basic, {});
  c->SetRouteMode(CanvasWidget::RouteMode::kAsync);
  c->SetEnableChannelNudging(false);
  c->RouteAll();
  require(c->is_project_dirty(), "clearing history must not imply a save");
  unsaved.reply = QMessageBox::Save;
  unsaved.destination = dir.filePath("missing-dir/model.json");
  unsaved.AnswerSaveFailure(unsaved.destination, false);
  require(!unsaved.close() && unsaved.failures == 1 && c->is_project_dirty() &&
              c->project_path().isEmpty(),
          "failed save blocks window close");
  unsaved.reply = QMessageBox::Discard;
  QMetaObject::invokeMethod(&unsaved, "OnClearCanvas");
  require(!c->block_count() && !c->is_project_dirty(),
          "explicit discard clears");
}

void TestSegmentDragSession(const BlockTemplate& basic) {
  using Mouse = CanvasTestPeer;
  using Serializer = canvas::core::ModelSerializer;
  QTemporaryDir dir;
  require(dir.isValid(), "segment drag scratch directory");
  const auto path = dir.filePath("trunk.json");
  for (const auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    CanvasWidget canvas;
    canvas.resize(1024, 768);
    canvas.SetFitAnimationMs(0);
    canvas.LoadTopology(0);
    canvas.SetHudVisible(false);
    canvas.SetRouteMode(mode);
    const auto src = canvas.AddBlockFromTemplate(basic, {-250, -100});
    const auto a = canvas.AddBlockFromTemplate(basic, {250, 60});
    const auto b = canvas.AddBlockFromTemplate(basic, {250, 180});
    const auto c = canvas.AddBlockFromTemplate(basic, {250, -220});
    const auto wire = canvas.AddWire(src, 200, a, 100);
    const auto sibling = canvas.AddWire(src, 200, b, 100);
    const auto other = canvas.AddWire(src, 200, c, 100);
    WaitForRouting(canvas);

    // An automatic wire and a hand-routed sibling share a vertical trunk.
    // The third wire has the same source but does not share this segment.
    canvas::core::SerializedProject project;
    require(wire && sibling && other && canvas.SaveProjectFile(path) &&
                Serializer::LoadFromFile(path, &project),
            "create fan-out project");
    for (auto& [id, route] : project.pages.front().routes) {
      require(route.points.size() >= 2, "fan-out wire must have endpoints");
      const auto from = route.points.front();
      const auto to = route.points.back();
      const double x = id == other ? -60 : 0;
      route.points = {from, {x, from.y}, {x, to.y}, to};
      route.user_modified = id != wire;
      route.status = localroute::Status::kValid;
    }
    require(
        Serializer::SaveToFile(path, project) && canvas.LoadProjectFile(path),
        "open shared trunk project");
    WaitForRouting(canvas);
    canvas.SetZoom100Percent();
    canvas.SetSimulationVisualPreviewEnabled(true);
    require(canvas.SaveProjectFile(path) && canvas.route_mode() == mode,
            "establish a clean preview project in each mode");
    const auto original = canvas.router_view().route(wire);
    const auto manual = canvas.router_view().route(sibling);
    auto control = canvas.router_view().route(other);
    require(original.points.size() == 4 && manual.points.size() == 4 &&
                !original.user_modified && manual.user_modified &&
                original.points[1].x == 0 && manual.points[1].x == 0,
            "two branches share a segment, not their manual flags");
    const auto same = [&](localroute::Id id, const localroute::Route& before) {
      const auto& now = canvas.router_view().route(id);
      return now.points == before.points && now.status == before.status &&
             now.user_modified == before.user_modified;
    };
    const auto preview_flags = [&] {
      const auto* first = canvas.canvas_model().FindSignal(wire);
      const auto* second = canvas.canvas_model().FindSignal(sibling);
      require(first && second, "both preview signals must exist");
      return std::make_pair(first->simulation_value_visible,
                            second->simulation_value_visible);
    };
    const auto flags = preview_flags();
    const auto check_clean = [&] {
      require(same(wire, original) && same(sibling, manual) &&
                  same(other, control) && !canvas.can_undo() &&
                  !canvas.is_project_dirty() && preview_flags() == flags,
              "abandoned segment edit must preserve routes, locks and preview");
    };
    check_clean();
    const QPointF start(0, -20);
    const QPointF preview(28, -20);
    const QPointF final(46, -20);
    const auto press = [&] {
      Mouse::StepSmokeMousePress(&canvas, start, Qt::LeftButton);
    };
    const auto move = [&](QPointF point) {
      Mouse::StepSmokeMouseMove(&canvas, point);
    };
    const auto release = [&](QPointF point) {
      Mouse::StepSmokeMouseRelease(&canvas, point, Qt::LeftButton);
      WaitForRouting(canvas);
    };
    const auto at = [&](double x) {
      for (const auto id : {wire, sibling}) {
        const auto& route = canvas.router_view().route(id);
        if (route.status != localroute::Status::kValid ||
            !route.user_modified || route.points.size() != 4 ||
            std::abs(route.points[1].x - x) > 1e-6 ||
            std::abs(route.points[2].x - x) > 1e-6)
          return false;
      }
      return same(other, control);
    };

    press();
    move(preview);
    require(at(preview.x()) && canvas.highlighted_conns().count(wire) &&
                canvas.highlighted_conns().count(sibling) &&
                !canvas.highlighted_conns().count(other),
            "pointer must move the shared trunk, not the third branch");
    // An independently refreshed branch must not be part of this rollback.
    require(Mouse::StepSmokeSegmentDrag(&canvas, other, 1, -90.0) &&
                !same(other, control),
            "independent route update during preview");
    control = canvas.router_view().route(other);
    Mouse::StepSmokeKeyPress(&canvas, Qt::Key_Escape);
    release(preview);
    check_clean();

    press();
    move(preview);
    move(start);
    check_clean();
    release(start);
    check_clean();

    press();
    release(QPointF(start.x(), start.y() + 12));
    check_clean();

    press();
    require(!canvas.Undo(), "finishing a press is not a simulation click");
    release(start);
    check_clean();

    // A terminal horizontal segment gains two corners during the preview.
    // Returning on release must remove both, not just move a corner back.
    const QPointF end_segment(manual.points.back().x * 0.5,
                              manual.points.back().y);
    Mouse::StepSmokeMousePress(&canvas, end_segment, Qt::LeftButton);
    move(end_segment + QPointF(0, 30));
    require(canvas.router_view().route(sibling).points.size() >
                    manual.points.size() &&
                same(wire, original),
            "terminal segment preview must insert a bend");
    release(end_segment);
    check_clean();

    press();
    move(preview);
    require(Mouse::StepSmokeSegmentDrag(&canvas, other, 1, -80.0) &&
                !same(other, control),
            "independent route update before commit");
    control = canvas.router_view().route(other);
    release(final);  // Deliberately omit a move at the release position.
    require(
        at(final.x()) && canvas.undo_count() == 1 && canvas.is_project_dirty(),
        "final pointer must own one edit covering both branches");
    const auto edited = canvas.router_view().route(wire);
    const auto edited_sibling = canvas.router_view().route(sibling);
    require(canvas.Undo(), "undo shared segment");
    WaitForRouting(canvas);
    check_clean();
    press();
    move(preview);
    release(start);
    check_clean();
    require(canvas.can_redo() && canvas.Redo() && same(wire, edited) &&
                same(sibling, edited_sibling) && same(other, control),
            "return on release must preserve redo and exact shared routes");
    WaitForRouting(canvas);
    require(canvas.SaveProjectFile(path) && canvas.LoadProjectFile(path),
            "reopen manually routed fan-out");
    WaitForRouting(canvas);
    require(same(wire, edited) && same(sibling, edited_sibling) &&
                same(other, control),
            "reopening must preserve the edited trunk and independent branch");

    canvas.SetSimulationVisualPreviewEnabled(true);
    const auto before_click = preview_flags();
    Mouse::StepSmokeMousePress(&canvas, final, Qt::LeftButton);
    release(final);
    const auto after_click = preview_flags();
    require((before_click.first != after_click.first) !=
                    (before_click.second != after_click.second) &&
                same(wire, edited) && same(sibling, edited_sibling) &&
                !canvas.can_undo(),
            "only a stationary click toggles one preview and edits no route");
  }
}

void TestSaveRecovery(const BlockTemplate& basic, const BlockTemplate& sub) {
  QTemporaryDir dir;
  require(dir.isValid() && QDir(dir.path()).mkdir("work"),
          "save recovery scratch directory");
  ProjectWindow win;
  auto* root = win.canvas_widget();
  const auto sid = root->AddBlockFromTemplate(sub, {});
  require(root->EnterSubsystem(sid), "enter recovery fixture subsystem");
  root->AddBlockFromTemplate(basic, {});
  const auto root_path = dir.filePath("model.json");
  require(root->NavigateToParent() && root->SaveProjectFile(root_path),
          "save source project");
  emit root->OpenSubsystemInNewTabRequested(sid);
  auto* copy = win.canvas_widget();
  const auto path = dir.filePath("work/child.json");
  require(copy != root && copy->SaveProjectFile(path),
          "give the independent copy its own original");
  const auto bytes = [](const QString& file) {
    QFile f(file);
    require(f.open(QIODevice::ReadOnly), "read recovery fixture");
    return f.readAll();
  };
  const auto original = bytes(path);
  const auto other = bytes(root_path);
  const auto added = copy->AddBlockFromTemplate(basic, {200, 0});
  win.tab_widget()->setCurrentIndex(0);
  win.reply = QMessageBox::Save;

#ifdef Q_OS_WIN
  // Permit readers and writers but not the replacement at QSaveFile::commit.
  const HANDLE file =
      CreateFileW(reinterpret_cast<LPCWSTR>(path.utf16()), GENERIC_READ,
                  FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING,
                  FILE_ATTRIBUTE_NORMAL, nullptr);
  require(file != INVALID_HANDLE_VALUE, "lock the saved destination");
  std::unique_ptr<void, decltype(&CloseHandle)> lock(file, &CloseHandle);
  const auto retained = path;
  constexpr const char* kStage = "commit:";
#else
  // Losing a mounted folder is deterministic even in a privileged CI job.
  require(QDir(dir.path()).rename("work", "offline"),
          "take the destination directory offline");
  const auto retained = dir.filePath("offline/child.json");
  constexpr const char* kStage = "open:";
#endif

  const auto check_unchanged = [&] {
    require(bytes(retained) == original && bytes(root_path) == other &&
                win.canvas_widget() == root &&
                root->project_path() == root_path && !root->is_project_dirty(),
            "neither original nor foreground document may be replaced");
  };
  win.AnswerSaveFailure(path, false, kStage);
  require(!win.close() && win.failures == 1 && win.choices == 0 &&
              copy->is_project_dirty() && copy->project_path() == path &&
              copy->canvas_model().FindBlock(added),
          "cancel failed save without closing or clearing the edit");
  check_unchanged();
  require(copy->Undo() && !copy->is_project_dirty() && copy->Redo() &&
              copy->is_project_dirty() && copy->canvas_model().FindBlock(added),
          "failed save must preserve history and the original save point");

  win.AnswerSaveFailure(path, true, kStage);
  require(!win.close() && win.choices == 1 && copy->project_path() == path &&
              copy->is_project_dirty(),
          "alternate path picker must target failed background project; "
          "cancelling it must veto close");
  check_unchanged();
  win.destination = root_path;
  win.AnswerSaveFailure(path, true, kStage);
  require(!win.close() && win.choices == 2 && win.failures == 4 &&
              copy->project_path() == path && copy->is_project_dirty(),
          "Save As recovery must still reject another open document");
  check_unchanged();
  win.destination = dir.filePath("recovered.json");
  win.AnswerSaveFailure(path, true, kStage);
  require(win.close() && win.choices == 3 && win.failures == 5 &&
              copy->project_path() == win.destination &&
              !copy->is_project_dirty(),
          "successful Save As completes close for that document only");
  check_unchanged();
  CanvasWidget reopened;
  require(reopened.LoadProjectFile(win.destination) &&
              reopened.block_count() == 2 &&
              reopened.canvas_model().FindBlock(added) &&
              reopened.LoadProjectFile(retained) && reopened.block_count() == 1,
          "reopen edited copy and original independently");
}

void TestVertexDragSession(const BlockTemplate& basic) {
  QTemporaryDir dir;
  require(dir.isValid(), "vertex drag temp directory");
  for (const auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    CanvasWidget canvas;
    canvas.resize(1024, 768);
    canvas.LoadTopology(0);
    canvas.SetHudVisible(false);
    canvas.SetRouteMode(mode);
    const auto a = canvas.AddBlockFromTemplate(basic, {-210, -80});
    const auto b = canvas.AddBlockFromTemplate(basic, {210, 80});
    const auto wire = canvas.AddWire(a, 200, b, 100);
    WaitForRouting(canvas);
    const auto path = dir.filePath("vertex-drag.json");
    require(canvas.SaveProjectFile(path) && canvas.LoadProjectFile(path),
            "establish a clean vertex drag project");
    WaitForRouting(canvas);
    const auto before = canvas.router_view().route(wire);
    require(wire != 0 && before.points.size() >= 4 && !before.user_modified,
            "vertex drag requires a routed orthogonal corner");
    const QPointF from(before.points[1].x, before.points[1].y);
    const QPointF to = from + QPointF(12, 19);
    const auto diagonal = [&] {
      const auto* signal = canvas.canvas_model().FindSignal(wire);
      return signal && signal->is_diagonal_manual;
    };
    const auto press = [&] {
      CanvasTestPeer::StepSmokeMousePress(&canvas, from, Qt::LeftButton,
                                          Qt::ShiftModifier);
    };
    const auto move = [&](const QPointF& pos) {
      CanvasTestPeer::StepSmokeMouseMove(&canvas, pos, Qt::ShiftModifier);
    };
    const auto release = [&](const QPointF& pos) {
      CanvasTestPeer::StepSmokeMouseRelease(&canvas, pos, Qt::LeftButton,
                                            Qt::ShiftModifier);
    };
    const auto check_clean = [&] {
      const auto& route = canvas.router_view().route(wire);
      require(
          route.points == before.points &&
              route.user_modified == before.user_modified && !diagonal() &&
              !canvas.can_undo() && !canvas.is_project_dirty(),
          "abandoned vertex drag must restore route, visual flag and history");
    };
    press();
    move(to);
    require(
        diagonal() && canvas.router_view().route(wire).points != before.points,
        "real Shift-drag must move the hit corner");
    CanvasTestPeer::StepSmokeKeyPress(&canvas, Qt::Key_Escape);
    release(to);
    check_clean();

    press();
    move(to);
    move(from);
    release(from);
    check_clean();

    press();
    move(to);
    release(to);
    const auto edited = canvas.router_view().route(wire);
    require(diagonal() && edited.user_modified &&
                edited.points != before.points && canvas.undo_count() == 1 &&
                canvas.is_project_dirty(),
            "committed vertex drag must add one undo step");
    require(canvas.Undo(), "undo the vertex drag");
    check_clean();
    require(canvas.Redo() && diagonal() &&
                canvas.router_view().route(wire).points == edited.points,
            "redo must restore exactly the committed vertex and visual flag");
  }
}

void TestParentEditHistory(const BlockTemplate& basic,
                           const BlockTemplate& sub) {
  for (auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    CanvasWidget canvas;
    canvas.LoadTopology(0);
    canvas.SetRouteMode(mode);
    const auto owner = canvas.AddBlockFromTemplate(sub, {});
    const auto block = [&] { return canvas.canvas_model().FindBlock(owner); };
    const auto original_name = block()->name;
    const auto edit = [&](int key, Qt::KeyboardModifiers mods,
                          const QString& text) {
      CanvasTestPeer::StepSmokeKeyPress(&canvas, key, mods);
      auto* line = canvas.inline_line_edit();
      require(line, "expected parent inline editor");
      line->setText(text);
      QKeyEvent enter(QEvent::KeyPress, Qt::Key_Return, Qt::NoModifier);
      QApplication::sendEvent(line, &enter);
    };

    CanvasTestPeer::StepSmokeKeyPress(&canvas, Qt::Key_R, Qt::ControlModifier);
    edit(Qt::Key_F2, Qt::ShiftModifier, QStringLiteral("Renamed"));
    edit(Qt::Key_Return, Qt::AltModifier, QStringLiteral("42"));
    edit(Qt::Key_F2, Qt::NoModifier, QStringLiteral("Input"));
    canvas.SetBlockNameVisibilityMode(owner, 2);
    require(block()->quarter_turns == 1 && block()->name == "Renamed" &&
                block()->main_parameter == "42" && block()->force_hide_name &&
                block()->port_labels.size() == 1,
            "parent edit setup");

    require(canvas.EnterSubsystem(owner), "enter formatted subsystem");
    const auto first = canvas.AddBlockFromTemplate(basic, {});
    const auto last = canvas.AddBlockFromTemplate(basic, {200, 0});
    canvas.AddBlockFromTemplate(basic, {400, 0});
    canvas.AddWire(first, 200, last, 100);
    WaitForRouting(canvas);
    require(canvas.NavigateToParent(), "return with updated preview");
    const auto wire_segments = block()->content_preview_wires.size();
    require(wire_segments > 0, "child wire must appear in the preview");
    // The shadow toggle is independent of these five commands.
    canvas.mutable_canvas_model().FindBlock(owner)->show_shadow_accent = true;
    const auto current = [&] {
      return block()->content_preview.size() == 3 &&
             block()->content_preview_wires.size() == wire_segments &&
             block()->show_shadow_accent;
    };
    require(current(), "preview must show the live child blocks and wire");
    require(canvas.Undo() && current() && block()->force_show_name &&
                !block()->force_hide_name,
            "name visibility undo replaced the child preview");
    require(canvas.Undo() && current() && block()->port_labels.empty(),
            "port label undo replaced the child preview");
    require(canvas.Undo() && current() && block()->main_parameter.empty(),
            "parameter undo replaced the child preview");
    require(canvas.Undo() && current() && block()->name == original_name &&
                block()->generated_name && !block()->manually_renamed,
            "rename undo replaced the child preview");
    require(canvas.Undo() && current() && block()->quarter_turns == 0,
            "rotation undo replaced the child preview");
    for (int i = 0; i < 5; ++i) {
      require(canvas.Redo() && current(), "parent redo replaced the preview");
    }
    require(block()->quarter_turns == 1 && block()->name == "Renamed" &&
                block()->main_parameter == "42" && block()->force_hide_name &&
                block()->port_labels.size() == 1 &&
                block()->port_labels.front().element_name == "Input",
            "parent edits must still replay their own properties");
    require(canvas.EnterSubsystem(owner) && canvas.block_count() == 3 &&
                canvas.conn_count() == 1 && canvas.Undo() &&
                canvas.conn_count() == 0 && canvas.Redo() &&
                canvas.conn_count() == 1,
            "parent replay must preserve the child's undo history");
  }
}

void TestPageNudging(const BlockTemplate& basic, const BlockTemplate& sub) {
  using Mode = CanvasWidget::RouteMode;
  QTemporaryDir dir;
  require(dir.isValid(), "page nudging temp dir");
  for (const auto mode : {Mode::kSync, Mode::kAsync}) {
    int toggles = 0;
    ProjectWindow win;
    auto* canvas = win.canvas_widget();
    canvas->SetRouteMode(mode);
    const auto id = canvas->AddBlockFromTemplate(sub, {});
    QAction* action = nullptr;
    for (auto* item : win.findChildren<QAction*>()) {
      if (item->text() == QStringLiteral("启用通道防重叠分轨")) action = item;
    }
    QCheckBox* inspector = nullptr;
    for (auto* box : win.property_inspector()->findChildren<QCheckBox*>()) {
      if (box->text() == QStringLiteral("通道防重叠分轨")) inspector = box;
    }
    require(action && inspector, "missing nudging controls");
    QObject::connect(action, &QAction::toggled, &win, [&](bool) { ++toggles; });
    auto check = [&](bool enabled) {
      const auto* active = win.canvas_widget();
      require(
          action->isChecked() == enabled && inspector->isChecked() == enabled &&
              active->enable_channel_nudging() == enabled &&
              active->router_view().config().enable_channel_nudging == enabled,
          "nudging controls disagree with the active page router");
    };

    require(canvas->EnterSubsystem(id), "enter nudge child");
    const auto child_mode = mode == Mode::kSync ? Mode::kAsync : Mode::kSync;
    canvas->SetRouteMode(child_mode);
    action->trigger();
    check(false);
    canvas->AddBlockFromTemplate(basic, {});
    require(canvas->SaveProjectFile(dir.filePath("nudge.json")) &&
                canvas->NavigateToParent() && canvas->route_mode() == mode &&
                canvas->can_undo() && !canvas->is_project_dirty(),
            "restoring root settings must preserve undo and save state");
    check(true);
    require(canvas->NavigateHistoryBack() && canvas->route_mode() == child_mode,
            "back to nudge child");
    check(false);
    require(canvas->Undo() && canvas->is_project_dirty() && canvas->Redo() &&
                !canvas->is_project_dirty() && canvas->NavigateHistoryForward(),
            "restoring child settings must preserve undo and save state");
    check(true);
    emit canvas->OpenSubsystemInNewTabRequested(id);
    require(win.canvas_widget() != canvas, "open child as an independent tab");
    check(false);
    win.tab_widget()->setCurrentIndex(0);
    check(true);
    require(toggles == 1, "restoring page settings must not trigger a toggle");
    action->trigger();
    canvas->ClearSelection();
    check(false);
    require(toggles == 2, "one user click should disable root nudging");
  }
}

void TestGroupedDanglingSignals(const BlockTemplate& basic) {
  QTemporaryDir dir;
  require(dir.isValid(), "grouped dangling test temp dir");
  for (auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    const QString path = dir.filePath(
        mode == CanvasWidget::RouteMode::kSync ? "sync.json" : "async.json");
    CanvasWidget canvas;
    canvas.LoadTopology(0);
    canvas.SetRouteMode(mode);
    const auto moved = canvas.AddBlockFromTemplate(basic, {});
    const auto left = canvas.AddBlockFromTemplate(basic, {350, 0});
    CanvasTestPeer::CreateDanglingForReopen(&canvas, moved);
    CanvasTestPeer::CreateBranchDanglingForGrouping(&canvas, moved);
    CanvasTestPeer::CreateDanglingForReopen(&canvas, left);

    const auto verify_child = [moved](const CanvasWidget& view) {
      const auto& stubs = view.canvas_model().dangling_signals();
      require(stubs.size() == 2 && stubs[0].attached_block_id == moved &&
                  !stubs[0].is_branch_anchor &&
                  stubs[1].attached_block_id == moved &&
                  stubs[1].is_branch_anchor && stubs[1].points.size() >= 2 &&
                  stubs[1].points.front().x == 150.0 &&
                  stubs[1].points.back().x == 210.0,
              "grouping must keep both dangling wires on their attached block");
    };
    const auto verify_root = [left](const CanvasWidget& view) {
      const auto& stubs = view.canvas_model().dangling_signals();
      require(
          stubs.size() == 1 && stubs[0].attached_block_id == left,
          "grouping must leave another block's dangling wire on the parent");
    };
    CanvasTestPeer::StepSmokeSelectBlocks(&canvas, {moved});
    CanvasTestPeer::StepSmokeKeyPress(&canvas, Qt::Key_G, Qt::ControlModifier);
    const auto child = canvas.reference_block_id();
    verify_root(canvas);
    require(canvas.EnterSubsystem(child), "enter newly grouped subsystem");
    verify_child(canvas);
    require(canvas.NavigateToParent() && canvas.Undo() &&
                canvas.canvas_model().dangling_signals().size() == 3 &&
                canvas.Redo(),
            "undo/redo must transfer, not drop or duplicate, dangling wires");
    verify_root(canvas);
    require(canvas.EnterSubsystem(child), "enter redone subsystem");
    verify_child(canvas);
    require(canvas.NavigateToParent() && canvas.SaveProjectFile(path),
            "save grouped stubs");
    CanvasWidget reopened;
    reopened.LoadTopology(0);
    require(reopened.LoadProjectFile(path), "reopen grouped stubs");
    verify_root(reopened);
    require(reopened.EnterSubsystem(child), "enter reopened grouped subsystem");
    verify_child(reopened);
  }
}

void TestProjectShortcuts(const BlockTemplate& basic) {
  QTemporaryDir dir;
  require(dir.isValid(), "project shortcut test temp dir");
  ProjectWindow win;
  win.resize(1400, 820);
  win.show();
  win.activateWindow();
  auto* canvas = win.canvas_widget();
  canvas->AddBlockFromTemplate(basic, {});
  const QString path = dir.filePath("shortcuts.json");
  require(canvas->SaveProjectFile(path), "set the project's save path");

  const auto send_ctrl = [](QWidget* target, int key) {
    require(target->hasFocus(), "project shortcut target must have focus");
    QKeyEvent press(QEvent::KeyPress, key, Qt::ControlModifier);
    QKeyEvent release(QEvent::KeyRelease, key, Qt::ControlModifier);
    QApplication::sendEvent(target, &press);
    QApplication::sendEvent(target, &release);
    QApplication::processEvents();
  };
  QWidget* inspector_edit = win.property_inspector()->block_param_edit();
  require(inspector_edit != nullptr, "property inspector keyboard target");
  for (auto* target : {static_cast<QWidget*>(canvas), inspector_edit}) {
    const bool next = !canvas->show_signal_dimensions();
    canvas->SetShowSignalDimensions(next);
    require(canvas->is_project_dirty(), "Ctrl+S needs a pending edit");
    target->setFocus();
    QApplication::processEvents();
    send_ctrl(target, Qt::Key_S);
    canvas::core::SerializedProject disk;
    require(
        !canvas->is_project_dirty() &&
            canvas::core::ModelSerializer::LoadFromFile(path, &disk) &&
            !disk.pages.empty() &&
            disk.pages.front().model.show_signal_dimensions() == next,
        "Ctrl+S must save the active project with canvas or inspector focus");
  }

  canvas->setFocus();
  QApplication::processEvents();
  canvas->AddBlockFromTemplate(basic, {160, 0});
  require(canvas->is_project_dirty(), "Ctrl+O needs an unsaved edit");
  bool saw_dialog = false;
  QTimer::singleShot(0, &win, [&] {
    for (auto* widget : QApplication::topLevelWidgets()) {
      if (auto* dialog = qobject_cast<QFileDialog*>(widget);
          dialog && dialog->isVisible() && dialog->parentWidget() == &win) {
        saw_dialog = true;
        dialog->reject();
      }
    }
  });
  send_ctrl(canvas, Qt::Key_O);
  require(saw_dialog, "Ctrl+O must show the file dialog");
  require(canvas->project_path() == path && canvas->block_count() == 2 &&
              canvas->is_project_dirty(),
          "cancelling Ctrl+O must keep the unsaved project");
  win.hide();
}

void TestSignalReplay(const BlockTemplate& basic) {
  QTemporaryDir dir;
  require(dir.isValid(), "wire history temp dir");
  for (auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    for (bool preview : {false, true}) {
      ProjectWindow win;
      auto* c = win.canvas_widget();
      c->SetRouteMode(mode);
      const auto a = c->AddBlockFromTemplate(basic, {-200, 0});
      const auto b = c->AddBlockFromTemplate(basic, {200, 0});
      const auto id = c->AddWire(a, 200, b, 100);
      require(id != 0, "wire history fixture");
      CanvasTestPeer::StepSmokeActionBarCommand(c,
                                                QStringLiteral("toggle_log"));
      const auto count = c->undo_count();
      if (preview) {
        CanvasTestPeer::ToggleSimulationPreview(&win);
      } else {
        c->SetSignalPortValue(id, PortValueState::kMatrix, "runtime-42");
      }
      const auto check = [&](const CanvasWidget& canvas, bool logged) {
        const auto* s = canvas.canvas_model().FindSignal(id);
        require(s && s->logged == logged &&
                    s->simulation_value_visible == preview &&
                    s->value_state == (preview ? PortValueState::kNoData
                                               : PortValueState::kMatrix) &&
                    s->value_text == (preview ? "no data yet" : "runtime-42"),
                "signal history must preserve independently updated values");
      };
      const auto path = dir.filePath("wire.json");
      const auto copy = dir.filePath("copy.json");
      require(c->undo_count() == count && c->SaveProjectFile(path) &&
                  !c->is_project_dirty(),
              "save non-command signal changes after Log");
      check(*c, true);
      require(c->Undo() && c->is_project_dirty(), "undo Log");
      check(*c, false);
      require(c->Undo() && !c->canvas_model().FindSignal(id) && c->Redo(),
              "remove the wire and restore it with its own latest state");
      check(*c, false);
      require(c->Redo() && !c->is_project_dirty(),
              "redo Log to the save point");
      check(*c, true);
      require(c->SaveProjectFile(copy), "save the replayed state");
      CanvasWidget reopened;
      reopened.LoadTopology(0);
      for (const auto& file : {path, copy}) {
        require(reopened.LoadProjectFile(file) && !reopened.is_project_dirty(),
                "reopen wire history");
        check(reopened, true);
      }

      // Saving after undo, or making another non-command edit after saving,
      // must neither reuse the initial wire record nor hide dirty state.
      require(c->Undo() && c->SaveProjectFile(path),
              "save while Log is undone");
      c->SetSignalPortValue(id, PortValueState::kMatrix, "runtime-43");
      require(
          c->Undo() && c->Redo() && c->is_project_dirty() &&
              c->canvas_model().FindSignal(id)->value_text == "runtime-43" &&
              c->Redo() && c->canvas_model().FindSignal(id)->logged &&
              c->canvas_model().FindSignal(id)->value_text == "runtime-43",
          "repeat replay must keep post-save changes and their dirty flag");

      CanvasTestPeer::StepSmokeSelectConns(c, {id});
      c->DeleteSelection();
      require(c->Undo() && c->canvas_model().FindSignal(id),
              "restore deleted wire");
      c->SetSignalPortValue(id, PortValueState::kMatrix, "runtime-44");
      require(c->SaveProjectFile(path) && c->Redo() &&
                  !c->canvas_model().FindSignal(id) && c->Undo() &&
                  !c->is_project_dirty() && c->canvas_model().FindSignal(id) &&
                  c->canvas_model().FindSignal(id)->value_text == "runtime-44",
              "deleting a restored wire must refresh its saved record");
    }
  }
}

void TestLabelDragOwnership(const BlockTemplate& basic,
                            const BlockTemplate& sub) {
  QTemporaryDir dir;
  require(dir.isValid(), "label edit temp dir");
  for (const auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    CanvasWidget c;
    c.resize(1200, 820);
    c.LoadTopology(0);
    c.SetRouteMode(mode);
    const auto a = c.AddBlockFromTemplate(basic, {-200, 0});
    const auto b = c.AddBlockFromTemplate(basic, {200, 0});
    const auto child = c.AddBlockFromTemplate(sub, {380, 220});
    CanvasSignalState signal;
    signal.name = "omega";
    signal.visible_name = true;
    signal.extra_labels.emplace_back("existing", 0.2);
    const auto wire = c.AddWire(a, 200, b, 100, &signal);
    WaitForRouting(c);
    CanvasTestPeer::StepSmokeSetZoomKeepingCenter(&c, 1.0);
    c.SetBlockNameVisibilityMode(a, 1);
    const auto block = [&] { return c.mutable_canvas_model().FindBlock(a); };
    const auto state = [&] { return c.canvas_model().FindSignal(wire); };
    const auto begin_block = [&] {
      CanvasTestPeer::StepSmokeMousePress(
          &c, CanvasTestPeer::BlockNameWorldCenter(&c, a), Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(&c, {-200, -100});
      require(block()->name_placement == NamePlacement::kAbove,
              "drag the block name above the block");
    };
    const auto history = c.undo_count();

    begin_block();
    block()->show_shadow_accent = true;
    CanvasTestPeer::StepSmokeKeyPress(&c, Qt::Key_Escape);
    require(block()->name_placement == NamePlacement::kBelow &&
                block()->show_shadow_accent && c.undo_count() == history,
            "cancel block label drag must preserve independent block style");

    begin_block();
    block()->show_shadow_accent = false;
    CanvasTestPeer::StepSmokeMouseRelease(&c, {-200, -100}, Qt::LeftButton);
    require(c.Undo() && block()->name_placement == NamePlacement::kBelow &&
                !block()->show_shadow_accent && c.Redo() &&
                block()->name_placement == NamePlacement::kAbove &&
                !block()->show_shadow_accent,
            "block name history must replay placement only");

    const QPointF start(2, -10);
    const QPointF end(70, 16);
    auto begin_signal = [&](Qt::KeyboardModifiers mods = Qt::NoModifier) {
      CanvasTestPeer::StepSmokeMousePress(&c, start, Qt::LeftButton, mods);
      CanvasTestPeer::StepSmokeMouseMove(&c, end, mods);
    };
    begin_signal();
    require(state()->label_offset_custom, "start moving main signal label");
    c.SetSignalPortValue(wire, PortValueState::kMatrix, "during-drag");
    CanvasTestPeer::StepSmokeKeyPress(&c, Qt::Key_Escape);
    require(!state()->label_offset_custom &&
                state()->label_t == signal.label_t &&
                state()->value_text == "during-drag" &&
                c.undo_count() == history + 1,
            "cancel signal label drag must preserve live simulation data");

    begin_signal(Qt::ControlModifier);
    require(state()->extra_labels.size() == 2, "Ctrl-drag adds one label");
    c.SetSignalPortValue(wire, PortValueState::kMatrix, "during-copy");
    CanvasTestPeer::StepSmokeKeyPress(&c, Qt::Key_Escape);
    require(state()->extra_labels == signal.extra_labels &&
                !state()->label_offset_custom &&
                state()->value_text == "during-copy" &&
                c.undo_count() == history + 1,
            "cancel extra label drag must preserve existing label and value");

    begin_signal(Qt::ControlModifier);
    CanvasTestPeer::StepSmokeMouseRelease(&c, end, Qt::LeftButton,
                                          Qt::ControlModifier);
    const auto saved_labels = state()->extra_labels;
    require(c.EnterSubsystem(child), "enter child after editing root labels");
    c.AddBlockFromTemplate(basic, {});
    require(c.NavigateToParent(), "return to root label history");
    require(saved_labels.size() == 2 && c.Undo() &&
                state()->extra_labels == signal.extra_labels && c.Redo() &&
                state()->extra_labels == saved_labels &&
                !state()->label_offset_custom &&
                state()->value_text == "during-copy",
            "extra label history owns only the extra labels");

    const auto file = dir.filePath(QStringLiteral("label-edits.json"));
    CanvasWidget loaded;
    require(c.SaveProjectFile(file) && loaded.LoadProjectFile(file),
            "reopen the label edits");
    require(
        loaded.canvas_model().FindBlock(a)->name_placement ==
                NamePlacement::kAbove &&
            loaded.canvas_model().FindSignal(wire)->extra_labels ==
                saved_labels &&
            loaded.canvas_model().FindSignal(wire)->value_text == "during-copy",
        "label edits and independent values survive reopening");
  }
}

void TestSignalLabelReplay(const BlockTemplate& basic) {
  QTemporaryDir dir;
  CanvasWidget c;
  c.resize(1200, 820);
  c.LoadTopology(0);
  c.SetRouteMode(CanvasWidget::RouteMode::kSync);
  const auto a = c.AddBlockFromTemplate(basic, {-200, 0});
  const auto b = c.AddBlockFromTemplate(basic, {200, 0});
  CanvasSignalState signal;
  signal.name = "omega";
  signal.visible_name = true;
  const auto wire = c.AddWire(a, 200, b, 100, &signal);
  CanvasTestPeer::StepSmokeSetZoomKeepingCenter(&c, 1.0);
  CanvasTestPeer::StepSmokeMousePress(&c, {2, -10}, Qt::LeftButton);
  CanvasTestPeer::StepSmokeMouseMove(&c, {70, 16});
  CanvasTestPeer::StepSmokeMouseRelease(&c, {70, 16}, Qt::LeftButton);
  const auto state = [&]() { return c.canvas_model().FindSignal(wire); };
  require(state() && state()->label_offset_custom, "drag the signal label");
  const auto moved = state()->label_t;
  c.SetSignalPortValue(wire, PortValueState::kMatrix, "later");
  require(dir.isValid() && c.SaveProjectFile(dir.filePath("label.json")) &&
              c.Undo() && state() && !state()->label_offset_custom &&
              state()->value_text == "later" && c.Redo() &&
              state()->label_offset_custom && state()->label_t == moved &&
              state()->value_text == "later" && !c.is_project_dirty(),
          "replay label placement without restoring an old port value");
}

void TestConvertedTagScope(const BlockTemplate& basic) {
  QTemporaryDir dir;
  require(dir.isValid(), "tag scope temp dir");
  for (auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    CanvasWidget c;
    c.LoadTopology(0);
    c.SetRouteMode(mode);
    BlockTemplate creator = basic;
    creator.kind = BlockKind::kBusCreator;
    creator.shape = BlockShape::kNarrowBar;
    creator.left_pins = 2;
    const auto a = c.AddBlockFromTemplate(basic, {-360, -60});
    const auto b = c.AddBlockFromTemplate(basic, {-360, 60});
    const auto bus = c.AddBlockFromTemplate(creator, {-180, 0});
    auto tag = basic;
    tag.kind = BlockKind::kGoto;
    tag.shape = BlockShape::kGoto;
    tag.main_parameter = QStringLiteral("tag_5");
    const auto send = c.AddBlockFromTemplate(tag, {0, 0});
    tag.kind = BlockKind::kFrom;
    tag.shape = BlockShape::kFrom;
    const auto recv = c.AddBlockFromTemplate(tag, {150, 0});
    const auto dst = c.AddBlockFromTemplate(basic, {350, 0});
    // An unpaired From with only a legacy main parameter also reserves a key.
    tag.main_parameter = QStringLiteral("tag_5_1");
    tag.shape = BlockShape::kStandardRect;
    const auto orphan = c.AddBlockFromTemplate(tag, {150, -120});
    require(c.canvas_model().FindBlock(orphan)->tag.empty(),
            "legacy From key fixture");
    const auto x = c.AddBlockFromTemplate(basic, {-270, 160});
    const auto y = c.AddBlockFromTemplate(basic, {270, 160});
    require(c.AddWire(a, 200, bus, 100) && c.AddWire(b, 200, bus, 101) &&
                c.AddWire(bus, 200, send, 100),
            "tagged bus inputs");
    const auto output = c.AddWire(recv, 200, dst, 100);
    const auto wire = c.AddWire(x, 200, y, 100);
    require(wire == 5, "wire id must match the custom tag");
    const auto update = [&]() {
      CanvasTestPeer::StepSmokeKeyPress(&c, Qt::Key_D, Qt::ControlModifier);
    };
    update();
    const auto convert = [&]() {
      CanvasTestPeer::StepSmokeSelectConns(&c, {wire});
      CanvasTestPeer::StepSmokeActionBarCommand(
          &c, QStringLiteral("convert_goto_from"));
    };
    const auto check = [&]() {
      const auto& model = c.canvas_model();
      const auto* shared = model.FindSignal(output);
      require(shared && shared->type == SignalType::kVirtualBus &&
                  shared->signal_dimension == 2 &&
                  model.FindBlock(send)->tag == "tag_5" &&
                  model.FindBlock(recv)->tag == "tag_5",
              "explicit shared bus must not change");
      int count = 0;
      for (const auto& [id, conn] : c.router_view().all_conns()) {
        if (conn.src != x && conn.dst != y) continue;
        const auto* generated =
            model.FindBlock(conn.src == x ? conn.dst : conn.src);
        const auto* single = model.FindSignal(id);
        require(generated && generated->tag == "tag_5_2" &&
                    generated->main_parameter == generated->tag && single &&
                    single->type == SignalType::kScalar &&
                    single->signal_dimension == 1,
                "automatic pair must avoid both occupied keys and stay scalar");
        ++count;
      }
      require(count == 2, "both generated endpoints must exist");
    };
    for (int round = 0; round < 2; ++round) {
      convert();
      update();
      check();
      require(c.Undo() && c.canvas_model().FindSignal(wire),
              "undo the conversion as one step");
    }
    require(c.Redo(), "redo the converted pair");
    update();
    check();
    const auto path = dir.filePath("tags.json");
    require(c.SaveProjectFile(path) && c.LoadProjectFile(path),
            "reopen converted tags");
    check();
    update();
    require(!c.is_project_dirty(), "reopened tag inference must be stable");
    check();
  }
}

void TestInspectorFieldOwnership(const BlockTemplate& basic) {
  QTemporaryDir dir;
  require(dir.isValid(), "inspector field temp dir");
  const QString path = dir.filePath(QStringLiteral("fields.json"));
  for (auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    ProjectWindow win;
    win.resize(1400, 820);
    win.show();
    win.activateWindow();
    auto* c = win.canvas_widget();
    c->SetRouteMode(mode);
    BlockTemplate creator = basic;
    creator.kind = BlockKind::kBusCreator;
    creator.shape = BlockShape::kNarrowBar;
    creator.left_pins = 2;
    BlockTemplate tag = basic;
    tag.kind = BlockKind::kGoto;
    tag.shape = BlockShape::kGoto;
    tag.main_parameter = QStringLiteral("A");
    const auto a = c->AddBlockFromTemplate(basic, {-360, -60});
    const auto b = c->AddBlockFromTemplate(basic, {-360, 60});
    const auto bus = c->AddBlockFromTemplate(creator, {-180, 0});
    const auto send = c->AddBlockFromTemplate(tag, {0, 0});
    tag.kind = BlockKind::kFrom;
    tag.shape = BlockShape::kFrom;
    const auto recv = c->AddBlockFromTemplate(tag, {150, 0});
    const auto sink = c->AddBlockFromTemplate(basic, {350, 0});
    require(c->AddWire(a, 200, bus, 100) && c->AddWire(b, 200, bus, 101),
            "inspector bus inputs");
    const auto wire = c->AddWire(bus, 200, send, 100);
    const auto dst = c->AddWire(recv, 200, sink, 100);
    require(wire && dst && c->SaveProjectFile(path), "inspector bus fixture");

    auto* inspector = win.property_inspector();
    CanvasTestPeer::StepSmokeSelectConns(c, {wire});
    inspector->SyncFromCanvas(c);
    auto* name = inspector->signal_name_edit();
    auto save = [&] {
      QKeyEvent key(QEvent::KeyPress, Qt::Key_S, Qt::ControlModifier);
      QApplication::sendEvent(name, &key);
      require(!c->is_project_dirty(), "save via focused signal name");
    };
    auto signal = [&] { return c->canvas_model().FindSignal(wire); };
    const auto original = signal()->name;
    c->UpdateDiagram();
    c->SetSignalPortValue(wire, PortValueState::kMatrix, "runtime");
    const auto before = c->undo_count();
    name->setFocus();
    QApplication::processEvents();
    require(name->hasFocus(), "focus signal name");
    save();
    c->setFocus();
    QApplication::processEvents();
    require(c->undo_count() == before && signal()->name == original &&
                signal()->type == SignalType::kVirtualBus &&
                signal()->signal_dimension == 2 &&
                signal()->value_text == "runtime" &&
                signal()->value_state == PortValueState::kMatrix,
            "focus, save and blur must not replay stale signal controls");

    name->setFocus();
    name->selectAll();
    name->insert(QStringLiteral("edited"));
    inspector->SyncFromCanvas(c);
    require(name->text() == QStringLiteral("edited"),
            "same-target refresh must not discard pending text");
    c->SetSignalPortValue(wire, PortValueState::kMatrix, "new");
    save();
    require(c->undo_count() == before + 1 && signal()->name == "edited" &&
                signal()->value_text == "new" && c->Undo() &&
                signal()->name == original && signal()->value_text == "new" &&
                c->Redo() && signal()->name == "edited" &&
                signal()->value_text == "new",
            "rename owns only the label, including undo and redo");

    auto has_tag = [](const CanvasWidget& canvas, localroute::Id id,
                      const std::string& value) {
      const auto* block = canvas.canvas_model().FindBlock(id);
      return block && block->main_parameter == value && block->tag == value;
    };
    for (auto id : {recv, send}) {
      CanvasTestPeer::StepSmokeSelectBlocks(c, {id});
      inspector->SyncFromCanvas(c);
      auto* edit = inspector->block_param_edit();
      edit->setFocus();
      edit->selectAll();
      edit->insert(QStringLiteral("B"));
      const auto history = c->undo_count();
      QKeyEvent enter(QEvent::KeyPress, Qt::Key_Return, Qt::NoModifier);
      QApplication::sendEvent(edit, &enter);
      require(has_tag(*c, id, "B") && c->undo_count() == history + 1 &&
                  c->Undo() && has_tag(*c, id, "A") && c->Redo() &&
                  has_tag(*c, id, "B"),
              "Goto/From text and matching tag are one undoable parameter");
      c->UpdateDiagram();
      const auto* output = c->canvas_model().FindSignal(dst);
      require(output && output->type == (id == recv ? SignalType::kScalar
                                                    : SignalType::kVirtualBus),
              "diagram propagation must use the edited Goto/From pair");
    }
    CanvasWidget reopened;
    reopened.LoadTopology(0);
    require(c->SaveProjectFile(path) && reopened.LoadProjectFile(path) &&
                has_tag(reopened, recv, "B") && has_tag(reopened, send, "B"),
            "both tag fields must survive save and reopen");
    const auto* saved = reopened.canvas_model().FindSignal(wire);
    require(saved && saved->name == "edited" && saved->value_text == "new" &&
                saved->type == SignalType::kVirtualBus &&
                saved->value_state == PortValueState::kMatrix,
            "reopen must preserve edited name and independent signal fields");
    win.hide();
  }
}

void TestInspectorHistoryAndSave(const BlockTemplate& basic) {
  QTemporaryDir dir;
  require(dir.isValid(), "inspector history temp dir");
  for (auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    ProjectWindow win;
    win.resize(1400, 820);
    win.show();
    win.activateWindow();
    auto* canvas = win.canvas_widget();
    canvas->SetRouteMode(mode);
    BlockTemplate gain = basic;
    gain.name = gain.block_name = QStringLiteral("Gain");
    gain.kind = BlockKind::kGain;
    gain.main_parameter = QStringLiteral("1");
    const auto id = canvas->AddBlockFromTemplate(gain, {});
    canvas->SetBlockNameVisibilityMode(id, 1);
    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {id});
    auto* inspector = win.property_inspector();
    inspector->SyncFromCanvas(canvas);
    auto* edit = inspector->block_param_edit();
    edit->setFocus();
    QApplication::processEvents();
    require(edit->hasFocus() && edit->text() == QStringLiteral("1"),
            "focus on the selected block parameter");
    const auto before = canvas->undo_count();
    const auto param = [&]() { return canvas->canvas_model().FindBlock(id); };
    edit->selectAll();
    edit->insert(QStringLiteral("42"));
    emit edit->editingFinished();
    require(
        param()->main_parameter == "42" && canvas->undo_count() == before + 1,
        "committed inspector edit must have its own undo entry");
    emit edit->editingFinished();
    require(canvas->undo_count() == before + 1,
            "inspector no-op must not add a command");
    const QString path = dir.filePath(
        mode == CanvasWidget::RouteMode::kSync ? "sync.json" : "async.json");
    require(canvas->SaveProjectFile(path), "save committed inspector edit");

    // Ctrl+S occurs without moving focus or emitting editingFinished.
    edit->selectAll();
    edit->insert(QStringLiteral("43"));
    QKeyEvent save(QEvent::KeyPress, Qt::Key_S, Qt::ControlModifier);
    QApplication::sendEvent(edit, &save);
    canvas::core::SerializedProject disk;
    require(
        canvas::core::ModelSerializer::LoadFromFile(path, &disk) &&
            disk.pages.front().model.FindBlock(id)->main_parameter == "43" &&
            param()->main_parameter == "43" && !canvas->is_project_dirty(),
        "Ctrl+S must commit focused inspector text before saving");
    require(canvas->Undo() && param()->main_parameter == "42" &&
                param()->force_show_name && canvas->is_project_dirty(),
            "undo parameter typing must preserve visibility and mark dirty");
    require(canvas->Undo() && param()->main_parameter == "1" &&
                param()->force_show_name && canvas->is_project_dirty(),
            "undo the earlier inspector commit independently");
    require(canvas->Redo() && canvas->Redo() &&
                param()->main_parameter == "43" && !canvas->is_project_dirty(),
            "redo at the save point must exactly match saved parameter");

    const auto sink = canvas->AddBlockFromTemplate(gain, {300, 0});
    const auto wire = canvas->AddWire(id, 200, sink, 100);
    require(wire != 0, "inspector signal fixture must connect");
    CanvasTestPeer::StepSmokeSelectConns(canvas, {wire});
    inspector->SyncFromCanvas(canvas);
    auto* name = inspector->signal_name_edit();
    const auto name_before = name->text().toStdString();
    name->setText(QStringLiteral("Strict signal"));
    emit name->editingFinished();
    require(canvas->canvas_model().FindSignal(wire)->name == "Strict signal",
            "commit inspector signal label before changing the runtime value");
    canvas->SetSignalPortValue(wire, PortValueState::kMatrix, "runtime");
    require(canvas->Undo(), "undo signal label");
    const auto* state = canvas->canvas_model().FindSignal(wire);
    require(
        state && state->name == name_before && state->value_text == "runtime",
        "undoing an inspector label must not overwrite an unrelated value");
    win.hide();
  }
}

void TestNoOpArrangeHistory(const BlockTemplate& basic) {
  QTemporaryDir dir;
  require(dir.isValid(), "no-op layout temporary directory");
  for (auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    for (bool partial : {false, true}) {
      CanvasWidget w;
      w.LoadTopology(0);
      w.SetRouteMode(mode);
      const auto a = w.AddBlockFromTemplate(basic, {-250, -80});
      const auto b = w.AddBlockFromTemplate(basic, {250, 80});
      const auto wire = w.AddWire(a, 200, b, 100);
      const auto select = [&] {
        w.ClearSelection();
        if (partial) CanvasTestPeer::StepSmokeSelectBlocks(&w, {a, b});
      };
      select();
      w.ArrangeSystemAutomatically();
      w.ArrangeSystemAutomatically();
      const auto extra = w.AddBlockFromTemplate(basic, {5000, 5000});
      require(w.Undo() && w.redo_count() == 1, "one redo before stable layout");
      select();
      const auto selected = w.selected_blocks();
      const auto reference = w.reference_block_id();
      const auto history = w.undo_count();
      const auto route = w.router_view().route(wire);
      const auto path = dir.filePath("layout.json");
      const auto snapshot = [&] {
        require(w.SaveProjectFile(path), "save stable layout");
        QFile file(path);
        require(file.open(QFile::ReadOnly), "read stable layout");
        return file.readAll();
      };
      const auto bytes = snapshot();
      w.ArrangeSystemAutomatically();
      require(!w.is_project_dirty() && w.undo_count() == history &&
                  w.redo_count() == 1 && w.selected_blocks() == selected &&
                  w.reference_block_id() == reference &&
                  w.router_view().route(wire).points == route.points &&
                  snapshot() == bytes,
              "unchanged layout must preserve selection, clean index and redo");
      require(w.Redo() && w.router_view().all_blocks().count(extra) && w.Undo(),
              "original redo branch must remain usable");

      // A visual-only edit is not a no-op even when all points agree.
      select();
      w.mutable_canvas_model().EnsureSignal(wire).is_diagonal_manual = true;
      w.ArrangeSystemAutomatically();
      require(w.is_project_dirty() && w.undo_count() == history + 1 &&
                  !w.redo_count() &&
                  !w.canvas_model().FindSignal(wire)->is_diagonal_manual &&
                  w.Undo() &&
                  w.canvas_model().FindSignal(wire)->is_diagonal_manual,
              "clearing a manual diagonal is undoable and replaces redo");
    }
  }
}

void TestPrunedArrangeUndoPreservesManualRoute() {
  QTemporaryDir dir;
  require(dir.isValid(), "pruned layout history temp dir");
  for (auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    CanvasWidget canvas;
    canvas.LoadTopology(1000);
    canvas.SetRouteMode(mode);
    WaitForRouting(canvas);
    auto config = canvas.interaction_config();
    config.auto_layout_max_undo_snapshots = 3;
    canvas.ApplyInteractionConfig(config);
    std::vector<localroute::Id> ids;
    for (const auto& [id, route] : canvas.router_view().all_routes()) {
      if (route.status == localroute::Status::kValid &&
          route.points.size() >= 4) {
        ids.push_back(id);
      }
    }
    std::sort(ids.begin(), ids.end());
    localroute::Id manual = 0;
    for (localroute::Id id : ids) {
      const auto& pts = canvas.router_view().route(id).points;
      const double coord = pts[1].x == pts[2].x ? pts[1].x : pts[1].y;
      if (CanvasTestPeer::StepSmokeSegmentDrag(&canvas, id, 1, coord + 6.0) &&
          canvas.router_view().route(id).user_modified) {
        manual = id;
        break;
      }
    }
    require(manual != 0, "fixture requires one valid manual segment edit");
    WaitForRouting(canvas);
    const QString file = dir.filePath(
        mode == CanvasWidget::RouteMode::kSync ? "sync.json" : "async.json");
    require(canvas.SaveProjectFile(file) && canvas.LoadProjectFile(file),
            "establish the manual route as the saved state");
    WaitForRouting(canvas);
    const auto saved = canvas.router_view().route(manual);
    require(saved.user_modified && saved.status == localroute::Status::kValid,
            "manual route must be valid after reopen");

    localroute::Route first_arranged;
    for (int i = 0; i < 4; ++i) {
      // Exercise four real edits; repeated identical layouts do not count.
      config.auto_layout.base_col_gap = 60.0 + 20.0 * i;
      canvas.ApplyInteractionConfig(config);
      canvas.ClearSelection();
      canvas.ArrangeSystemAutomatically();
      WaitForRouting(canvas);
      if (i == 0) first_arranged = canvas.router_view().route(manual);
    }
    require(!first_arranged.user_modified && canvas.undo_count() == 4,
            "first layout deliberately unlocks the route and becomes prunable");
    for (int i = 0; i < 4; ++i) {
      require(canvas.Undo(), "undo all four layout commands");
      WaitForRouting(canvas);
    }
    const auto check_restored = [&]() {
      const auto& restored = canvas.router_view().route(manual);
      require(!canvas.is_project_dirty() && restored.user_modified &&
                  restored.status == saved.status &&
                  restored.points == saved.points,
              "pruned layout undo must match saved manual geometry at the "
              "clean index");
    };
    check_restored();
    require(canvas.Redo(), "redo the pruned first layout");
    WaitForRouting(canvas);
    const auto& redone = canvas.router_view().route(manual);
    require(
        canvas.is_project_dirty() && !redone.user_modified &&
            redone.points == first_arranged.points,
        "pruned layout redo must restore the automatic counterpart exactly");
    require(canvas.Undo(), "undo the pruned layout again");
    WaitForRouting(canvas);
    check_restored();
  }
}

void TestSimulationProjectEdits(const BlockTemplate& basic) {
  QTemporaryDir dir;
  require(dir.isValid(), "port value temp dir");
  ProjectWindow win;
  win.show();
  QApplication::processEvents();
  auto* c = win.canvas_widget();
  c->SetRouteMode(CanvasWidget::RouteMode::kSync);
  CanvasTestPeer::ToggleSimulationPreview(&win);
  CanvasTestPeer::ToggleSimulationPreview(&win);
  require(!c->is_project_dirty(), "empty preview must not dirty the project");
  const auto a = c->AddBlockFromTemplate(basic, {0, 0});
  const auto b = c->AddBlockFromTemplate(basic, {400, 0});
  const auto cid = c->AddWire(a, 200, b, 100);
  c->ResetLocalView();
  const auto& pts = c->router_view().all_routes().at(cid).points;
  require(pts.size() >= 2, "simulation test wire must have a route");
  const QPointF mid((pts.front().x + pts.back().x) * 0.5,
                    (pts.front().y + pts.back().y) * 0.5);
  auto visible = [&]() {
    return c->canvas_model().FindSignal(cid)->simulation_value_visible;
  };
  const auto path = dir.filePath("preview.json");
  win.destination = path;
  auto save = [&]() {
    require(QMetaObject::invokeMethod(&win, "OnSaveProjectClicked") &&
                !c->is_project_dirty() && !win.windowTitle().endsWith('*'),
            "save must clear the port value change");
  };
  save();
  CanvasTestPeer::ToggleSimulationPreview(&win);
  require(visible() && c->is_project_dirty() && win.windowTitle().endsWith('*'),
          "preview initialization changes serialized signal properties");
  save();
  // A stationary segment click toggles on release, not on press.
  CanvasTestPeer::StepSmokeSetZoomKeepingCenter(c, 1.0);
  CanvasTestPeer::StepSmokeMousePress(c, mid, Qt::LeftButton);
  require(visible() && !c->is_project_dirty(), "segment press is not an edit");
  CanvasTestPeer::StepSmokeMouseRelease(c, mid, Qt::LeftButton);
  require(
      !visible() && c->is_project_dirty() && win.windowTitle().endsWith('*'),
      "segment release must report the visibility change");
  require(!win.close() && win.prompts == 1 && c->is_project_dirty(),
          "cancelled close must keep the modified signal");
  win.destination = dir.filePath("missing/preview.json");
  win.AnswerSaveFailure(win.destination, false);
  require(QMetaObject::invokeMethod(&win, "OnSaveProjectAsClicked") &&
              win.failures == 1 && c->project_path() == path &&
              c->is_project_dirty() && !visible(),
          "failed Save As must preserve port value changes and binding");
  save();
  CanvasWidget reopened;
  reopened.LoadTopology(0);
  auto saved_visible = [&]() {
    require(reopened.LoadProjectFile(path) &&
                reopened.canvas_model().FindSignal(cid),
            "port value file must reopen");
    return reopened.canvas_model().FindSignal(cid)->simulation_value_visible;
  };
  c->SetSimulationVisualPreviewEnabled(true);
  require(!saved_visible() && !visible() && !c->is_project_dirty(),
          "unchanged preview must not override saved visibility");

  // Below the segment LOD threshold, the wire hit toggles on press.
  CanvasTestPeer::StepSmokeSetZoomKeepingCenter(c, 0.2);
  c->SetCanvasLocked(true);
  CanvasTestPeer::StepSmokeMousePress(c, mid, Qt::LeftButton);
  CanvasTestPeer::StepSmokeMouseRelease(c, mid, Qt::LeftButton);
  require(!visible() && !c->is_project_dirty(), "locked wire is read-only");
  c->SetCanvasLocked(false);
  CanvasTestPeer::StepSmokeMousePress(c, mid, Qt::LeftButton);
  require(visible() && c->is_project_dirty() && win.windowTitle().endsWith('*'),
          "direct wire press must report the visibility change");
  CanvasTestPeer::StepSmokeMouseRelease(c, mid, Qt::LeftButton);
  win.reply = QMessageBox::Save;
  require(win.close() && win.prompts == 2 && !c->is_project_dirty() &&
              saved_visible(),
          "save on close must persist the direct wire toggle exactly once");
  reopened.SetSimulationVisualPreviewEnabled(true);
  require(!reopened.is_project_dirty(), "matching defaults are not an edit");
  reopened.SetSimulationVisualPreviewEnabled(false);
  require(reopened.is_project_dirty(), "clearing saved port values is an edit");
}

void TestSubtreeHistory(const BlockTemplate& basic, const BlockTemplate& sub) {
  QTemporaryDir dir;
  require(dir.isValid(), "subtree test temp dir");
  CanvasWidget c;
  c.LoadTopology(0);
  auto sid = c.AddBlockFromTemplate(sub, {});
  require(c.EnterSubsystem(sid), "enter A");
  auto nested = c.AddBlockFromTemplate(sub, {});
  require(c.EnterSubsystem(nested), "enter B");
  c.AddBlockFromTemplate(basic, {});
  c.AddCurrentViewmark(true, "nested");
  auto path = dir.filePath("subtree.json");
  require(c.SaveProjectFile(path) && c.LoadProjectFile(path) &&
              c.NavigateToPageIndex(0) &&
              c.NavigateToHierarchyTarget(nested, sid) &&
              c.BreadcrumbSegments().size() == 3 && c.NavigateToPageIndex(0),
          "rehydrate parent ownership from subsystem blocks");
  canvas::core::SerializedProject invalid;
  require(canvas::core::ModelSerializer::LoadFromFile(path, &invalid),
          "read fixture");
  invalid.navigation_stack = {nested, nested};
  const auto bad = dir.filePath("invalid.json");
  require(canvas::core::ModelSerializer::SaveToFile(bad, invalid) &&
              !c.LoadProjectFile(bad) && c.project_path() == path &&
              c.current_page_id() == 0,
          "invalid path rejected before replacement");
  CanvasTestPeer::StepSmokeSelectBlocks(&c, {sid});
  c.DeleteSelection();
  require(!c.NavigateToHierarchyTarget(nested, sid) &&
              c.model_viewmarks().front().dimmed &&
              CanvasTestPeer::OnlyRootRemains(c),
          "deleted descendants must leave the live tree, undo map and history");
  require(c.Undo() && !c.model_viewmarks().front().dimmed &&
              c.NavigateToHierarchyTarget(nested, sid) &&
              c.block_count() == 1 && c.NavigateToPageIndex(0) && c.Redo() &&
              CanvasTestPeer::OnlyRootRemains(c),
          "undo restores subtree; redo detaches it again");
  for (int i = 0; i < 100; ++i) {
    const auto id = c.AddBlockFromTemplate(sub, {});
    require(c.EnterSubsystem(id), "enter fresh subsystem");
    c.AddBlockFromTemplate(basic, {});
    require(c.NavigateToParent(), "leave fresh subsystem");
    CanvasTestPeer::StepSmokeSelectBlocks(&c, {id});
    c.DeleteSelection();
    require(CanvasTestPeer::OnlyRootRemains(c), "inactive pages must not grow");
  }
  c.SetRouteMode(CanvasWidget::RouteMode::kAsync);
  require(c.SaveProjectFile(path) && !c.can_undo() &&
              CanvasTestPeer::OnlyRootRemains(c) &&
              canvas::core::ModelSerializer::LoadFromFile(path, &invalid) &&
              invalid.pages.size() == 1,
          "save only reachable pages after pruning");
}

void TestSubtreeClipboard(const BlockTemplate& basic, const BlockTemplate& sub,
                          CanvasWidget::RouteMode mode) {
  QTemporaryDir dir;
  require(dir.isValid(), "clipboard temp directory");
  ProjectWindow win;
  win.show();
  auto* c = win.canvas_widget();
  c->SetRouteMode(mode);
  auto ctrl = [&](int key) {
    c->setFocus();
    QApplication::processEvents();
    QKeyEvent down(QEvent::KeyPress, key, Qt::ControlModifier);
    QKeyEvent up(QEvent::KeyRelease, key, Qt::ControlModifier);
    QApplication::sendEvent(c, &down);
    QApplication::sendEvent(c, &up);
    QApplication::processEvents();
  };
  const auto owner = c->AddBlockFromTemplate(sub, {30, 20});
  CanvasTestPeer::CreateDanglingForReopen(c, owner);
  const auto stub = c->canvas_model().dangling_signals().at(0);
  require(c->EnterSubsystem(owner), "open clipboard source");
  BlockTemplate ref = sub;
  ref.kind = BlockKind::kModelReference;
  ref.shape = BlockShape::kModelReference;
  const auto nested = c->AddBlockFromTemplate(ref, {});
  require(c->EnterSubsystem(nested), "open nested reference");
  const auto a = c->AddBlockFromTemplate(basic, {30, 20});
  const auto b = c->AddBlockFromTemplate(basic, {230, 20});
  const auto wire = c->AddWire(a, 200, b, 100);
  c->mutable_canvas_model().FindSignal(wire)->name = "gain";
  c->mutable_canvas_model().FindBlock(a)->main_parameter = "42";
  CanvasTestPeer::CreateDanglingForReopen(c, a);
  c->SelectAll();
  c->CreateAreaFromSelection();
  const auto area = c->canvas_model().annotations().front().id;
  c->AddAnnotationConnector(area, b, 0);
  const auto path = dir.filePath("clipboard.json");
  require(c->NavigateToPageIndex(0) && c->SaveProjectFile(path),
          "save nonempty nested source");
  // The preview is a disposable cache; a loaded page may have no preview.
  c->mutable_canvas_model().FindBlock(owner)->content_preview.clear();
  const auto owner_name = c->canvas_model().FindBlock(owner)->name;
  ctrl(Qt::Key_X);
  require(c->block_count() == 0 && CanvasTestPeer::OnlyRootRemains(*c),
          "cut must detach the original tree");
  ctrl(Qt::Key_V);
  const auto pasted = c->reference_block_id();
  require(
      pasted && pasted != owner && c->is_project_dirty() &&
          c->canvas_model().FindBlock(pasted)->name == owner_name &&
          c->canvas_model().FindBlock(pasted)->content_preview.size() == 1 &&
          QMetaObject::invokeMethod(&win, "OnSaveProjectClicked") &&
          !c->is_project_dirty() && !win.failures,
      "ordinary save after cut/paste must succeed");

  CanvasWidget reopened;
  reopened.LoadTopology(0);
  reopened.SetRouteMode(mode);
  require(reopened.LoadProjectFile(path) &&
              reopened.canvas_model().dangling_signals().size() == 1,
          "cut/paste must keep an external stub anchored on the copied owner");
  const auto pasted_stub = reopened.canvas_model().dangling_signals()[0];
  const auto& rect = reopened.router_view().block(pasted).rect;
  require(pasted_stub.id != stub.id &&
              pasted_stub.attached_block_id == pasted &&
              pasted_stub.points.size() == stub.points.size() &&
              pasted_stub.points.front() ==
                  localroute::Point{rect.r, (rect.t + rect.b) * 0.5},
          "the external stub must have a new ID and move with its pin");
  require(reopened.EnterSubsystem(pasted) && reopened.block_count() == 1 &&
              !reopened.can_undo(),
          "reopened child must not be a preview-only shell");
  const auto inner = reopened.router_view().all_blocks().begin()->first;
  require(inner != nested &&
              reopened.canvas_model().FindBlock(inner)->shape ==
                  BlockShape::kModelReference &&
              reopened.EnterSubsystem(inner) && reopened.block_count() == 2 &&
              reopened.conn_count() == 1 && !reopened.can_undo(),
          "paste must remap the nested reference, not share its history");
  const auto& conn = reopened.router_view().all_conns().begin()->second;
  const auto& model = reopened.canvas_model();
  require(conn.id != wire && conn.src != a && conn.dst != b &&
              model.FindBlock(conn.src)->main_parameter == "42" &&
              model.FindSignal(conn.id)->name == "gain" &&
              model.dangling_signals().size() == 1 &&
              model.dangling_signals()[0].attached_block_id == conn.src &&
              model.annotations().size() == 1 &&
              model.annotations()[0].id != area &&
              model.annotations()[0].connectors.size() == 1 &&
              model.annotations()[0].connectors[0].target_block_id == conn.dst,
          "wire, stub, label and annotation references must refer to the copy");
  require(c->Undo() && CanvasTestPeer::OnlyRootRemains(*c) &&
              c->canvas_model().dangling_signals().empty() && c->Undo() &&
              c->canvas_model().dangling_signals().at(0).id == stub.id &&
              c->NavigateToHierarchyTarget(nested, owner) &&
              c->conn_count() == 1 && c->NavigateToPageIndex(0) && c->Redo() &&
              c->Redo() && !c->is_project_dirty() &&
              c->canvas_model().dangling_signals().at(0).id == pasted_stub.id,
          "undo and redo must restore the correct owner and saved state");
  CanvasTestPeer::StepSmokeSelectBlocks(c, {pasted});
  ctrl(Qt::Key_C);
  require(c->NavigateToHierarchyTarget(inner, pasted), "enter pasted child");
  c->AddBlockFromTemplate(basic, {400, 20});
  require(c->NavigateToPageIndex(0), "return to root");
  ctrl(Qt::Key_V);
  const auto second = c->reference_block_id();
  ctrl(Qt::Key_V);
  const auto third = c->reference_block_id();
  require(second != third && second != pasted && c->block_count() == 3 &&
              c->EnterSubsystem(third) && c->block_count() == 1,
          "repeated paste must allocate independent subtrees");
  const auto leaf = c->router_view().all_blocks().begin()->first;
  require(c->EnterSubsystem(leaf) && c->block_count() == 2 &&
              c->SaveProjectFile(path) && reopened.LoadProjectFile(path) &&
              reopened.current_page_id() == leaf &&
              reopened.BreadcrumbSegments().size() == 3 &&
              reopened.NavigateToHierarchyTarget(inner, pasted) &&
              reopened.block_count() == 3,
          "copy-time state and active path must survive save from a leaf");
}

void TestSubtreeDragCopy(const BlockTemplate& basic, const BlockTemplate& sub) {
  for (bool area : {false, true}) {
    CanvasWidget c;
    c.resize(1000, 700);
    c.LoadTopology(0);
    const auto owner = c.AddBlockFromTemplate(sub, {});
    require(c.EnterSubsystem(owner), "enter drag source");
    c.AddBlockFromTemplate(basic, {});
    require(c.NavigateToParent(), "return from drag source");
    c.mutable_canvas_model().FindBlock(owner)->name = "Subsystem3";
    c.ResetLocalView();
    CanvasTestPeer::StepSmokeSetZoomKeepingCenter(&c, 1.0);
    QPointF start;
    if (area) {
      c.CreateAreaFromSelection();
      const auto& r = c.canvas_model().annotations().front().rect;
      start = {r.l + 10, r.t + 10};
    }
    const auto end = start + QPointF(180, 100);
    for (bool cancel : {true, false}) {
      CanvasTestPeer::StepSmokeMousePress(&c, start, Qt::LeftButton,
                                          Qt::ControlModifier);
      CanvasTestPeer::StepSmokeMouseMove(&c, end, Qt::ControlModifier);
      require(c.router_view().all_blocks().size() == 2,
              "drag must spawn a duplicate before release");
      if (cancel) CanvasTestPeer::StepSmokeKeyPress(&c, Qt::Key_Escape);
      CanvasTestPeer::StepSmokeMouseRelease(&c, end, Qt::LeftButton,
                                            Qt::ControlModifier);
      if (cancel) {
        require(c.block_count() == 1 && c.BuildHierarchyTreeNodes().size() == 2,
                "cancel must roll back a duplicate");
      }
    }
    localroute::Id copy = 0;
    for (const auto& b : c.router_view().all_blocks())
      if (b.first != owner) copy = b.first;
    require(copy && c.canvas_model().FindBlock(copy)->name == "Subsystem1" &&
                c.Undo() && c.block_count() == 1 && c.Redo() &&
                c.canvas_model().FindBlock(copy)->name == "Subsystem1" &&
                c.EnterSubsystem(copy) && c.block_count() == 1,
            "block and area drag copies must duplicate the page with history");
  }
}

void TestAreaCopyReferences(const BlockTemplate& basic,
                            CanvasWidget::RouteMode mode) {
  QTemporaryDir dir;
  require(dir.isValid(), "area copy fixture");
  const auto path = dir.filePath("area.json");
  CanvasWidget c;
  c.resize(1000, 700);
  c.LoadTopology(0);
  c.SetRouteMode(mode);
  const auto inside = c.AddBlockFromTemplate(basic, {});
  const auto outside = c.AddBlockFromTemplate(basic, {260, 0});
  c.AddWire(inside, 200, outside, 100);

  // The note precedes the inner area to exercise forward references. Load
  // through the real reader so the next IDs come from the document.
  auto& source = c.mutable_canvas_model().annotations();
  source.resize(4);
  for (localroute::Id i = 0; i < source.size(); ++i) {
    source[i].id = i + 1;
    source[i].kind = CanvasAnnotationKind::kArea;
  }
  source[0].rect = {-130, -100, 130, 100};
  source[1].kind = CanvasAnnotationKind::kNote;
  source[1].rect = {-60, 50, 60, 80};
  source[2].rect = {-80, -40, 80, 40};
  source[3].rect = {200, -50, 320, 50};
  source[1].connectors = {{5, inside, 0, {}}, {6, 0, 3, {}},
                          {7, 0, 1, {}},      {8, outside, 0, {}},
                          {9, 0, 4, {}},      {10, 999, 0, {71, 88}}};
  require(c.SaveProjectFile(path) && c.LoadProjectFile(path), "load area");
  auto duplicate = [&] {
    c.ResetLocalView();
    CanvasTestPeer::StepSmokeSetZoomKeepingCenter(&c, 1.0);
    const QPointF grip(-120, -90);
    const QPointF end = grip + QPointF(0, 220);
    CanvasTestPeer::StepSmokeMousePress(&c, grip, Qt::LeftButton,
                                        Qt::ControlModifier);
    CanvasTestPeer::StepSmokeMouseMove(&c, end, Qt::ControlModifier);
    CanvasTestPeer::StepSmokeMouseRelease(&c, end, Qt::LeftButton,
                                          Qt::ControlModifier);
  };
  auto check = [&] {
    const auto& items = c.canvas_model().annotations();
    require(c.block_count() == 3 && c.conn_count() == 1 && items.size() == 7,
            "area copies must not clone a boundary wire");
    localroute::Id copy = 0;
    for (const auto& entry : c.router_view().all_blocks())
      if (entry.first != inside && entry.first != outside) copy = entry.first;
    const auto& links = items[5].connectors;
    require(copy && links.size() == 6 && links[0].target_block_id == copy &&
                links[1].target_area_id == items[6].id &&
                links[2].target_area_id == items[4].id,
            "area copy must retarget blocks and both levels of areas");
    require(links[3].target_block_id == outside &&
                links[4].target_area_id == 4 && !links[5].target_block_id &&
                links[5].fallback_point == localroute::Point{71, 88},
            "keep outside targets and the fallback of a deleted target");
    const auto& original = items[1].connectors;
    require(original.at(0).target_block_id == inside &&
                original.at(1).target_area_id == 3 &&
                original.at(2).target_area_id == 1,
            "copy must not redirect source links");
  };
  duplicate();
  check();
  require(c.Undo() && c.block_count() == 2 &&
              c.canvas_model().annotations().size() == 4 && c.Redo(),
          "replay the entire area as one edit");
  check();
  require(c.SaveProjectFile(path) && c.LoadProjectFile(path), "reopen copy");
  check();

  // Exactly three annotation IDs remain: the areas and note fit, links do not.
  c.mutable_canvas_model().annotations()[1].connectors[0].id =
      std::numeric_limits<localroute::Id>::max() - 5;
  require(c.SaveProjectFile(path) && c.LoadProjectFile(path),
          "load near-exhausted annotation IDs");
  duplicate();
  require(!c.can_undo() && !c.is_project_dirty(),
          "insufficient link IDs must reject the entire drag");
  check();
}

void TestPersonalViewmarks(const BlockTemplate& basic,
                           const BlockTemplate& sub) {
  QTemporaryDir dir;
  require(dir.isValid(), "viewmark temp dir");
  const auto ini = dir.filePath("personal.ini");
  const auto project = dir.filePath("model.json");
  QString id;
  {
    BookmarkCanvas c(ini);
    const auto sid = c.AddBlockFromTemplate(sub, {});
    require(c.EnterSubsystem(sid), "enter viewmark target");
    c.AddBlockFromTemplate(basic, {});
    require(c.SaveProjectFile(project), "save bookmark fixture");
    auto* gallery = c.OpenViewmarksGallery();
    emit gallery->AddViewmarkRequested(false, "personal");
    auto* list = gallery->personal_list();
    require(list->count() == 1, "add personal viewmark");
    id = list->item(0)->data(Qt::UserRole).toString();
    emit gallery->RenameViewmarkRequested(id, false, "renamed");
    emit gallery->RefreshViewmarkRequested(id, false);
    require(list->item(0)->text() == "renamed" && !c.is_project_dirty(),
            "personal changes must not dirty the model");
    require(c.NavigateToParent(), "return for cross-page bookmark");
    emit list->itemDoubleClicked(list->item(0));
    require(c.current_page_id() == sid,
            "double-click jumps to personal viewmark");
  }
  BookmarkCanvas reopened(ini);
  auto* gallery = reopened.OpenViewmarksGallery();
  auto* list = gallery->personal_list();
  require(list->count() == 1 &&
              list->item(0)->data(Qt::UserRole + 2).toBool() &&
              !reopened.JumpToViewmarkById(id, false),
          "missing target is unavailable after restart");
  require(reopened.LoadProjectFile(project) &&
              list->item(0)->text() == "renamed" &&
              reopened.JumpToViewmarkById(id, false),
          "personal mark survives reopening matching hierarchy");
  emit gallery->DeleteViewmarkRequested(id, false);
  require(!list->count() && !reopened.is_project_dirty(),
          "delete personal mark");
  BookmarkCanvas final_check(ini);
  require(!final_check.OpenViewmarksGallery()->personal_list()->count(),
          "personal deletion must persist");
}

}  // namespace

void RunUiTestsSaveRecovery(const BlockTemplate& basic) {
  BlockTemplate sub = basic;
  sub.kind = BlockKind::kSubsystem;
  sub.shape = BlockShape::kSubsystem;
  sub.name = sub.block_name = QStringLiteral("Subsystem");
  TestSaveRecovery(basic, sub);
}

void RunUiTestsProjectSessions(const BlockTemplate& basic) {
  BlockTemplate sub = basic;
  sub.kind = BlockKind::kSubsystem;
  sub.shape = BlockShape::kSubsystem;
  sub.name = sub.block_name = QStringLiteral("Subsystem");
  TestProjectSessions(basic, sub);
  RunUiTestsSaveRecovery(basic);
  TestPageNudging(basic, sub);
  TestParentEditHistory(basic, sub);
  TestSimulationProjectEdits(basic);
  TestSubtreeHistory(basic, sub);
  TestSubtreeClipboard(basic, sub, CanvasWidget::RouteMode::kSync);
  TestSubtreeClipboard(basic, sub, CanvasWidget::RouteMode::kAsync);
  TestSubtreeDragCopy(basic, sub);
  TestAreaCopyReferences(basic, CanvasWidget::RouteMode::kSync);
  TestAreaCopyReferences(basic, CanvasWidget::RouteMode::kAsync);
  TestPersonalViewmarks(basic, sub);
  TestProjectShortcuts(basic);
  TestGroupedDanglingSignals(basic);
  TestSignalReplay(basic);
  TestSignalLabelReplay(basic);
  TestLabelDragOwnership(basic, sub);
  TestConvertedTagScope(basic);
  TestInspectorFieldOwnership(basic);
  TestInspectorHistoryAndSave(basic);
  TestNoOpArrangeHistory(basic);
  TestPrunedArrangeUndoPreservesManualRoute();
}

void CheckUiIcons(QWidget& host) {
  using canvas::ui::UiIcon;
  QWindow* window = host.windowHandle();
  require(window != nullptr, "Icon test needs a native window");
  const qreal dpr = QCoreApplication::testAttribute(Qt::AA_UseHighDpiPixmaps)
                        ? host.devicePixelRatioF()
                        : 1.0;
  for (const UiIcon icon :
       {UiIcon::kAppLogo, UiIcon::kOpen, UiIcon::kAutoRoute,
        UiIcon::kAutoArrange, UiIcon::kLock, UiIcon::kLockOpen,
        UiIcon::kToolPointer, UiIcon::kToolZoom, UiIcon::kActionArea,
        UiIcon::kActionSubsystem, UiIcon::kPillLibrary}) {
    const QIcon qi = canvas::ui::MakeUiIcon(icon);
    for (const QSize logical : {QSize(16, 16), QSize(20, 12)}) {
      const QPixmap pm = qi.pixmap(window, logical);
      const qreal ratio = pm.devicePixelRatio();
      require(qi.actualSize(window, logical) == logical && !pm.isNull() &&
                  ratio > 0 && pm.size() / ratio == logical,
              "QIcon must preserve its requested logical size");
      // A double-scaled pixmap can still have the right logical size.
      require(pm.size() == logical * dpr && qFuzzyCompare(ratio, dpr),
              "QIcon physical dimensions and DPR must scale exactly once");
      const QImage image = pm.toImage();
      bool has_ink = false;
      for (int y = 0; y < image.height() && !has_ink; ++y) {
        for (int x = 0; x < image.width(); ++x) {
          if (image.pixelColor(x, y).alpha() != 0) {
            has_ink = true;
            break;
          }
        }
      }
      require(has_ink, "SVG icon must not be fully transparent");
    }
  }
}

namespace {

void CheckMarqueeOrder(const BlockTemplate& basic) {
  CanvasWidget w;
  w.resize(1600, 1400);
  w.SetFitAnimationMs(0);
  w.LoadTopology(0);
  // Adjacent squared distances differ by < 1e-6, but the extreme pair
  // differs by > 1e-6. Pairwise epsilon ties used to make this a cycle.
  using Ids = std::vector<localroute::Id>;
  Ids ids;
  for (int rank = 0; rank < 3; ++rank) {
    const double r = std::sqrt(250000 + (2 - rank) * 0.75e-6);
    const double angle = 0.2 + rank * 0.42;
    ids.push_back(w.AddBlockFromTemplate(
        basic, {r * std::cos(angle) + basic.width / 2,
                r * std::sin(angle) + basic.height / 2}));
  }
  w.ClearSelection();
  CanvasTestPeer::StepSmokeMousePress(&w, {0, 0}, Qt::LeftButton);
  CanvasTestPeer::StepSmokeMouseMove(&w, {700, 700});
  require(CanvasTestPeer::MarqueeBlockOrder(w) == Ids{ids[2], ids[1], ids[0]} &&
              w.reference_block_id() == ids[2],
          "simultaneous hits must be ordered by exact distance");
  CanvasTestPeer::StepSmokeMouseMove(&w, {700, 400});
  CanvasTestPeer::StepSmokeMouseMove(&w, {700, 700});
  require(CanvasTestPeer::MarqueeBlockOrder(w) == Ids{ids[1], ids[0], ids[2]},
          "re-entry must not displace surviving hits");
  CanvasTestPeer::StepSmokeMouseRelease(&w, {700, 700}, Qt::LeftButton);
  require(w.reference_block_id() == ids[1],
          "release must preserve entry order");

  w.LoadTopology(0);
  const auto first = w.AddBlockFromTemplate(basic, {332, 424});
  const auto second = w.AddBlockFromTemplate(basic, {432, 324});
  w.ClearSelection();
  CanvasTestPeer::StepSmokeMousePress(&w, {0, 0}, Qt::LeftButton);
  CanvasTestPeer::StepSmokeMouseMove(&w, {700, 700});
  require(CanvasTestPeer::MarqueeBlockOrder(w) == Ids{first, second},
          "exact distance ties must prefer the smaller ID");
  CanvasTestPeer::StepSmokeMouseRelease(&w, {700, 700}, Qt::LeftButton);

  // Both legs of the pending L are inside the box. The second leg is
  // closer to the drag origin than the third block, the first leg farther.
  w.LoadTopology(0);
  const auto a = w.AddBlockFromTemplate(basic, {-32, 100});
  const auto b = w.AddBlockFromTemplate(basic, {132, 0});
  w.AddBlockFromTemplate(basic, {40, 36});
  const auto wire = w.AddWire(a, 200, b, 100);
  w.ClearSelection();
  w.SetMarqueeSelectionPolicy(MarqueeSelectionPolicy::kContainment);
  CanvasTestPeer::MarkCachedRoutePending(&w, wire);
  CanvasTestPeer::StepSmokeMousePress(&w, {125, -45}, Qt::LeftButton);
  CanvasTestPeer::StepSmokeMouseMove(&w, {-25, 125});
  require(w.selected_block_count() == 1 && w.selected_conn_count() == 1 &&
              w.reference_conn_id() == wire,
          "pending preview distance must include both legs");
  CanvasTestPeer::StepSmokeMouseRelease(&w, {-25, 125}, Qt::LeftButton);
}

void CheckJointHighlights() {
  using namespace localroute;
  for (Id count : {1U, 64U}) {
    std::vector<Id> selected;
    std::unordered_map<Id, Route> routes;
    std::unordered_map<Id, std::vector<Point>> trimmed;
    std::vector<Point> joints;
    std::vector<std::uint8_t> expected;
    for (Id id = 1; id <= count; ++id) {
      selected.push_back(id);
      const double y = id * 100.0;
      routes[id].points = {{0, y}, {-10, y}, {-10, y + 10}};
      if (id % 2) trimmed[id] = {{-5, y}, {-10, y}, {-10, y + 10}};
      joints.insert(
          joints.end(),
          {{-10, y + 5}, {-5, y}, {-2, y}, {-7, y + 0.011}, {-7, y - 0.009}});
      const std::uint8_t trunk = id % 2 == 0;
      expected.insert(expected.end(), {1, trunk, trunk, 0, 1});
    }
    // An unselected shared prefix and the exact trim point stay plain.
    // A second selected route covering the same point must still win.
    routes[count + 1].points = {{-5, 95}, {-5, 105}};
    selected.push_back(count + 1);
    expected[1] = 1;
    // The last tiny stroke satisfies both axis tolerances: horizontal
    // takes priority when both projections hit. Outside that band, only
    // the vertical projection can contribute.
    routes[count + 2].points = {{-0.005, -0.005}, {0, 0}, {0.0005, 0.0005}};
    selected.push_back(count + 2);
    joints.insert(joints.end(), {{0.0005, 0.009}, {0.0005, 0.01025}});
    expected.insert(expected.end(), {0, 1});
    const auto classify = [&] {
      return canvas_render_internal::HighlightedJointMask(joints, selected,
                                                          routes, trimmed);
    };
    require(classify() == expected, "trimmed joint coverage in both axes");
    std::reverse(selected.begin(), selected.end());
    require(classify() == expected, "joint colors must ignore selection order");
  }
}

}  // namespace

void RunQuickInsertTests(const BlockTemplate& basic) {
  CanvasWidget canvas;
  canvas.resize(1024, 768);
  canvas.SetFitAnimationMs(0);
  canvas.LoadTopology(0);
  canvas.show();
  QApplication::processEvents();
  canvas.ResetLocalView();
  auto* popup = canvas.quick_insert_popup();
  require(popup != nullptr, "QuickInsertPopup child missing");
  auto* tabs = popup->findChild<QTabWidget*>();
  require(tabs != nullptr, "Quick Insert must have Blocks and Actions");
  auto key = [](QWidget* target, int code,
                Qt::KeyboardModifiers mods = Qt::NoModifier) {
    QKeyEvent event(QEvent::KeyPress, code, mods);
    QApplication::sendEvent(target, &event);
  };
  auto shortcut = [&]() {
    key(&canvas, Qt::Key_Period, Qt::ControlModifier);
    require(popup->isVisible(), "Ctrl+. must open Quick Insert");
  };
  auto choose_gain = [&]() {
    require(popup->isVisible(), "choose Gain only from an open popup");
    if (tabs->currentIndex() != 0) {
      key(popup->search_edit(), Qt::Key_Period, Qt::ControlModifier);
    }
    popup->search_edit()->setText(QStringLiteral("Gain"));
    require(tabs->currentIndex() == 0 &&
                popup->details_title_label()->text() == QStringLiteral("Gain"),
            "select the real Gain template in Blocks");
    key(popup->search_edit(), Qt::Key_Return);
    require(!popup->isVisible(), "Enter must close Quick Insert");
  };
  auto verify_center = [&](QPointF expected) {
    const auto id = canvas.reference_block_id();
    const auto* visual = canvas.canvas_model().FindBlock(id);
    require(visual && visual->kind == BlockKind::kGain,
            "Gain must be selected in the model");
    const auto& r = canvas.router_view().block(id).rect;
    require(std::abs((r.l + r.r) * 0.5 - expected.x()) < 1e-6 &&
                std::abs((r.t + r.b) * 0.5 - expected.y()) < 1e-6,
            "Gain must use the opening anchor in the current viewport");
  };
  auto leave = [&]() {
    QEvent event(QEvent::Leave);
    QApplication::sendEvent(&canvas, &event);
  };

  // A clipped popup must not move the insertion anchor. Moving over it
  // after opening must not retarget the pending choice either.
  auto config = canvas.interaction_config();
  config.edit_key_parameter_on_add = false;
  canvas.ApplyInteractionConfig(config);
  CanvasTestPeer::StepSmokeWheel(&canvas, {200, 150}, 120);
  const QPointF center =
      CanvasTestPeer::StepSmokeScreenToWorld(&canvas, {512, 384});
  const QPointF target =
      CanvasTestPeer::StepSmokeScreenToWorld(&canvas, {900, 570});
  require(canvas.zoom() > 1.0 && !center.isNull(), "zoomed, offset viewport");
  CanvasTestPeer::StepSmokeMouseMove(&canvas, target);
  shortcut();
  leave();
  choose_gain();
  require(canvas.block_count() == 1 && !canvas.has_inline_editor(),
          "edit_key_parameter_on_add=false must suppress add inline editor");
  verify_center(target);

  // Inactive/outside mouse, including a captured out-of-widget move.
  config.edit_key_parameter_on_add = true;
  canvas.ApplyInteractionConfig(config);
  for (bool outside : {false, true}) {
    if (outside) {
      CanvasTestPeer::StepSmokeMouseMove(&canvas, {5e7, -5e7});
    } else {
      leave();
    }
    shortcut();
    choose_gain();
    verify_center(center);
    require(canvas.inline_line_edit() != nullptr,
            "edit_key_parameter_on_add=true must open inline parameter editor");
    key(canvas.inline_line_edit(), Qt::Key_Escape);
    require(!canvas.has_inline_editor(),
            "Escape must dismiss the parameter editor");
    require(canvas.Undo(), "undo keyboard insertion");
  }

  // Only the negative cases send synthetic notifications after dismissal.
  auto stale_choices = [&]() {
    emit popup->BlockChosen(basic);
    emit popup->ActionChosen(QStringLiteral("create_area"));
  };
  stale_choices();
  shortcut();
  key(popup->search_edit(), Qt::Key_Escape);
  stale_choices();
  require(!canvas.has_inline_editor() && canvas.block_count() == 1 &&
              canvas.canvas_model().annotations().empty() && canvas.can_redo(),
          "accepted and cancelled sessions must ignore late choices");
  shortcut();
  canvas.LoadTopology(0);
  stale_choices();
  require(!canvas.block_count() &&
              canvas.canvas_model().annotations().empty() && !canvas.can_undo(),
          "a new document must not inherit a popup");

  config.edit_key_parameter_on_add = false;
  canvas.ApplyInteractionConfig(config);
  const auto source = canvas.AddBlockFromTemplate(basic, {30, 20});
  canvas.ResetLocalView();
  CanvasTestPeer::CreateDanglingForReopen(&canvas, source);
  const auto& stubs = canvas.canvas_model().dangling_signals();
  require(stubs.size() == 1, "create a dangling signal");
  const auto stub_id = stubs.front().id;
  const auto free_end = stubs.front().points.back();
  const QPointF endpoint(free_end.x, free_end.y);
  CanvasTestPeer::StepSmokeDoubleClick(&canvas, endpoint);
  choose_gain();
  verify_center(endpoint);
  require(canvas.conn_count() == 1 && stubs.empty() && canvas.Undo() &&
              canvas.block_count() == 1 && !canvas.conn_count() &&
              stubs.size() == 1 && stubs.front().id == stub_id,
          "contextual Gain must consume the stub and undo as one edit");

  // A legitimate viewport near the project limit can fit a center point
  // but not its full rectangle. Reject before touching IDs or redo history.
  canvas.LoadTopology(0);
  const auto edge = canvas.AddBlockFromTemplate(basic, {1e7 - 180, 0});
  canvas.ResetLocalView();
  const auto next = canvas.AddBlockFromTemplate(basic, {1e7 - 350, 0});
  require(canvas.Undo(), "prepare an existing redo branch");
  const QPointF near_limit(1e7 - 8, 80);
  CanvasTestPeer::StepSmokeMouseMove(&canvas, near_limit);
  shortcut();
  choose_gain();
  CanvasTestPeer::StepSmokeDoubleClick(&canvas, near_limit);
  require(popup->isVisible(), "open annotation at project boundary");
  key(popup->search_edit(), Qt::Key_Return);
  require(canvas.block_count() == 1 &&
              canvas.canvas_model().blocks().size() == 1 &&
              canvas.router_view().all_blocks().count(edge) &&
              canvas.canvas_model().annotations().empty() &&
              canvas.undo_count() == 1 && canvas.can_redo() &&
              !canvas.has_inline_editor(),
          "reject out-of-range rectangles atomically");
  const QPointF valid(1e7 - 48, 80);
  CanvasTestPeer::StepSmokeMouseMove(&canvas, valid);
  shortcut();
  choose_gain();
  verify_center(valid);
  require(canvas.reference_block_id() == next + 1,
          "rejected insertion must not consume an ID");
}

void RunSubsystemPortMoveTests(const BlockTemplate& basic) {
  QTemporaryDir dir;
  require(dir.isValid(), "subsystem port move scratch directory");
  for (auto mode :
       {CanvasWidget::RouteMode::kSync, CanvasWidget::RouteMode::kAsync}) {
    for (auto shape : {BlockShape::kSubsystem, BlockShape::kModelReference}) {
      CanvasWidget canvas;
      canvas.resize(1024, 768);
      canvas.SetFitAnimationMs(0);
      canvas.LoadTopology(0);
      canvas.SetRouteMode(mode);
      canvas.show();

      BlockTemplate tmpl = basic;
      tmpl.name = tmpl.block_name = shape == BlockShape::kSubsystem
                                        ? QStringLiteral("Subsystem")
                                        : QStringLiteral("Model Reference");
      tmpl.shape = shape;
      tmpl.width = 120;
      tmpl.height = 100;
      const auto src = canvas.AddBlockFromTemplate(basic, {-260, -100});
      const auto sub = canvas.AddBlockFromTemplate(tmpl, {100, 75});
      const auto other_a = canvas.AddBlockFromTemplate(basic, {-260, 140});
      const auto other_b = canvas.AddBlockFromTemplate(basic, {100, 235});
      const auto wire = canvas.AddWire(src, 200, sub, 100);
      const auto neighbor = canvas.AddWire(other_a, 200, other_b, 100);
      canvas.FitAll();
      canvas.SetZoom100Percent();
      WaitForRouting(canvas);

      const auto& view = canvas.router_view();
      const auto saved_pin = canvas_geometry::PinPos(view.block(sub), 100);
      const auto ortho = view.route(wire).points;
      require(ortho.size() == 4 && ortho[1].x == ortho[2].x,
              "fixture needs a vertical interior segment");
      const QPointF mid(ortho[1].x, (ortho[1].y + ortho[2].y) * 0.5);
      const auto moved = mid + QPointF(35, 0);
      using Mouse = CanvasTestPeer;
      Mouse::StepSmokeMousePress(&canvas, mid, Qt::LeftButton);
      Mouse::StepSmokeMouseMove(&canvas, moved);
      Mouse::StepSmokeMouseRelease(&canvas, moved, Qt::LeftButton);
      WaitForRouting(canvas);
      const auto manual = view.route(wire);
      const auto other = view.route(neighbor);
      require(manual.user_modified &&
                  manual.status == localroute::Status::kValid &&
                  manual.points != ortho &&
                  other.status == localroute::Status::kValid,
              "manual segment edit and independent control wire must be valid");
      // Click outside so the selected wire's blue endpoint handle is not hit.
      Mouse::StepSmokeMousePress(&canvas, {-160, 240}, Qt::LeftButton);
      Mouse::StepSmokeMouseRelease(&canvas, {-160, 240}, Qt::LeftButton);
      require(!canvas.selected_conn_count(),
              "no selected wire can cover the port");
      canvas.mutable_canvas_model().FindBlock(sub)->port_labels = {
          {100, "CustomInput", "payload", true},
          {200, "CustomOutput", "result", true}};
      const auto labels = canvas.canvas_model().FindBlock(sub)->port_labels;
      require(canvas.SaveProjectFile(dir.filePath("port-move.json")) &&
                  !canvas.is_project_dirty(),
              "save a clean manually routed project");
      const auto entries = canvas.undo_count();
      const QPointF at(saved_pin.x, saved_pin.y);
      const QPointF above = at + QPointF(45, -50);
      const QPointF final = above + QPointF(30, 0);
      auto press = [&]() {
        Mouse::StepSmokeMousePress(&canvas, at, Qt::LeftButton,
                                   Qt::AltModifier);
      };
      auto move = [&](QPointF point) {
        Mouse::StepSmokeMouseMove(&canvas, point, Qt::AltModifier);
      };
      auto release = [&](QPointF point) {
        Mouse::StepSmokeMouseRelease(&canvas, point, Qt::LeftButton,
                                     Qt::AltModifier);
      };
      auto pin = [&]() {
        return canvas_geometry::PinPos(view.block(sub), 100);
      };
      auto same_route = [](const localroute::Route& a,
                           const localroute::Route& b) {
        return a.points == b.points && a.status == b.status &&
               a.user_modified == b.user_modified;
      };
      auto before = [&]() {
        return pin() == saved_pin && same_route(view.route(wire), manual) &&
               canvas.canvas_model().FindBlock(sub)->port_labels == labels &&
               same_route(view.route(neighbor), other) &&
               canvas.undo_count() == entries && !canvas.is_project_dirty();
      };

      press();
      move(above);
      WaitForRouting(canvas);
      require(!(pin() == saved_pin) && !canvas.is_project_dirty(),
              "a live preview moves the pin without committing history");
      Mouse::StepSmokeKeyPress(&canvas, Qt::Key_Escape);
      release(above);
      WaitForRouting(canvas);
      require(before(), "Escape restores the port and its original hand route");

      press();
      move(above);
      WaitForRouting(canvas);
      release(final);  // No matching mouse-move event at the final pointer.
      WaitForRouting(canvas);
      const auto new_pin = pin();
      const auto committed = view.route(wire);
      const auto moved_labels =
          canvas.canvas_model().FindBlock(sub)->port_labels;
      require(
          std::abs(new_pin.x - final.x()) <= 1.0 &&
              std::abs(new_pin.y - final.y()) < 1e-6 &&
              committed.points != manual.points &&
              committed.points.back() == new_pin &&
              committed.status == localroute::Status::kValid &&
              moved_labels.size() == labels.size() &&
              same_route(view.route(neighbor), other) &&
              canvas.undo_count() == entries + 1 && canvas.is_project_dirty(),
          "release position owns one port move with a valid connected route");

      // Live values and unrelated block state are not part of the port edit.
      canvas.mutable_canvas_model().FindSignal(wire)->value_text = "live 42";
      canvas.mutable_canvas_model().FindBlock(sub)->main_parameter = "keep";
      auto preserves_unowned = [&]() {
        return canvas.canvas_model().FindSignal(wire)->value_text ==
                   "live 42" &&
               canvas.canvas_model().FindBlock(sub)->main_parameter == "keep";
      };
      for (int rep = 0; rep < 2; ++rep) {
        require(canvas.Undo(), "one undo for the port move");
        WaitForRouting(canvas);
        require(before() && canvas.can_redo() && preserves_unowned(),
                "undo restores exact hand route and labels without replaying "
                "live state");

        press();
        release(at);
        WaitForRouting(canvas);
        require(before() && canvas.can_redo() && preserves_unowned(),
                "Alt-click without movement preserves the redo branch");

        press();
        move(above);
        WaitForRouting(canvas);
        release(at);
        WaitForRouting(canvas);
        require(
            before() && canvas.can_redo() && preserves_unowned(),
            "returning to the press point rolls back without creating an edit");

        require(canvas.Redo(), "redo the port move");
        WaitForRouting(canvas);
        require(
            pin() == new_pin && same_route(view.route(wire), committed) &&
                same_route(view.route(neighbor), other) &&
                preserves_unowned() && canvas.undo_count() == entries + 1 &&
                canvas.canvas_model().FindBlock(sub)->port_labels ==
                    moved_labels &&
                canvas.is_project_dirty(),
            "redo restores the committed route, not old or unrelated fields");
      }

      if (shape == BlockShape::kSubsystem) {
        // Alt+click the left edge to add a second input port, verify Undo
        // restores the settled route, then move pin 100 below it without
        // waiting for async routing before mouse release.
        const auto sub_rect = view.block(sub).rect;
        const QPointF edge_pt(sub_rect.l,
                              sub_rect.t + (sub_rect.b - sub_rect.t) * 0.8);
        Mouse::StepSmokeMousePress(&canvas, edge_pt, Qt::LeftButton,
                                   Qt::AltModifier);
        Mouse::StepSmokeMouseRelease(&canvas, edge_pt, Qt::LeftButton,
                                     Qt::AltModifier);
        WaitForRouting(canvas);
        const auto after_add_route = view.route(wire);
        require(view.block(sub).pins.size() == 3 && canvas.Undo(),
                "undo AddSubsystemEdgePort");
        WaitForRouting(canvas);
        require(same_route(view.route(wire), committed),
                "undo AddSubsystemEdgePort must restore manual/settled route");
        require(canvas.Redo(), "redo AddSubsystemEdgePort");
        WaitForRouting(canvas);
        require(same_route(view.route(wire), after_add_route),
                "redo AddSubsystemEdgePort restores route");

        const auto cur_p = canvas_geometry::PinPos(view.block(sub), 100);
        const QPointF cur_at(cur_p.x, cur_p.y);
        const QPointF past_other(cur_p.x, sub_rect.b - 6.0);
        Mouse::StepSmokeMousePress(&canvas, cur_at, Qt::LeftButton,
                                   Qt::AltModifier);
        move(past_other);
        // Deliberately release immediately without WaitForRouting in kAsync!
        release(past_other);
        WaitForRouting(canvas);
        const auto reordered_route = view.route(wire);
        require(reordered_route.status == localroute::Status::kValid &&
                    canvas.Undo(),
                "undo reordered port move");
        WaitForRouting(canvas);
        require(same_route(view.route(wire), after_add_route) && canvas.Redo(),
                "redo reordered port move");
        WaitForRouting(canvas);
        require(same_route(view.route(wire), reordered_route),
                "async port move with reorder must settle and replay cleanly");
      }
    }
  }
}

void RunUiTestsInteractions(const UiTestContext& ctx) {
  TestSegmentDragSession(ctx.basic);
  TestVertexDragSession(ctx.basic);
  RunReattachEndpointTests(ctx.basic);
  RunSubsystemPortMoveTests(ctx.basic);
  CheckMarqueeOrder(ctx.basic);
  CheckJointHighlights();
  MainWindow& win = ctx.win;
  CanvasWidget* canvas = ctx.canvas;
  const BlockTemplate& basic = ctx.basic;
  const QString& capture_dir = ctx.capture_dir;

    canvas->LoadTopology(0);
    const localroute::Id wheel_block =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    (void)wheel_block;
    canvas->ResetLocalView();
    const QPointF anchor(canvas->width() / 2, canvas->height() / 2);
    const QPointF world_before = CanvasTestPeer::StepSmokeScreenToWorld(canvas, anchor);
    const double zoom_before = canvas->zoom();
    CanvasTestPeer::StepSmokeWheel(canvas, anchor, 120);
    const QPointF world_after = CanvasTestPeer::StepSmokeScreenToWorld(canvas, anchor);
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
    CanvasTestPeer::StepSmokeWheel(canvas, anchor, 120);
    require(std::abs(canvas->pan_offset().y() - pan_before) > 0.1 &&
                std::abs(canvas->zoom() - zoom_pan_before) < 1e-9,
            "wheel pan mode must not zoom without Ctrl");
    CanvasTestPeer::StepSmokeWheel(canvas, anchor, 120, Qt::ControlModifier);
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
    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {});
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(0.0, 0.0));
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_M);
    const double selection_space_zoom = canvas->zoom();
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Space, Qt::ControlModifier);
    require(canvas->selected_block_count() == 1u &&
                canvas->zoom() == selection_space_zoom,
            (std::string("Selection Mode Ctrl+Space must toggle selection without "
                         "fitting: count=") +
             std::to_string(canvas->selected_block_count()) +
             " zoom=" + std::to_string(selection_space_zoom) + " -> " +
             std::to_string(canvas->zoom()))
                .c_str());
    // Ctrl+Arrow moves focus to right block without changing selection.
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Right, Qt::ControlModifier);
    require(canvas->selected_block_count() == 1u &&
                canvas->selected_blocks().count(select_right) == 0,
            "Ctrl+Arrow in Selection Mode must only move focus");
    // Shift+Arrow adds next block cleanly.
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Right, Qt::ShiftModifier);
    require(canvas->selected_block_count() == 2u &&
                canvas->selected_blocks().count(select_right) == 1u,
            "Shift+Arrow in Selection Mode must add focused block to selection");
    // Ctrl+Home moves focus to top-leftmost block and selects it.
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Home, Qt::ControlModifier);
    require(canvas->selected_block_count() == 1u &&
                canvas->selected_blocks().count(select_block) == 1u,
            "Ctrl+Home in Selection Mode must select top-left block");
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_M);
    CanvasTestPeer::StepSmokeWheel(canvas, anchor, 120);
    const double before_space_fit = canvas->zoom();
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Space);
    CanvasTestPeer::StepSmokeKeyRelease(canvas, Qt::Key_Space);
    require(std::abs(canvas->zoom() - before_space_fit) > 1e-6,
            "short Space press must fit the canvas");

    canvas->LoadTopology(0);
    (void)canvas->AddBlockFromTemplate(basic, QPointF(-3000.0, 0.0));
    (void)canvas->AddBlockFromTemplate(basic, QPointF(3000.0, 0.0));
    canvas->ResetLocalView();
    for (int i = 0; i < 6; ++i) {
      CanvasTestPeer::StepSmokeWheel(canvas, anchor, 120);
    }
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Space);
    QEventLoop hold_loop;
    QTimer::singleShot(320, &hold_loop, &QEventLoop::quit);
    hold_loop.exec();
    require(canvas->minimap_visible(),
            "holding Space with overflowing content must show the minimap");
    CanvasTestPeer::StepSmokeKeyRelease(canvas, Qt::Key_Space);
    require(!canvas->minimap_visible(),
            "releasing Space must dismiss the minimap");
    const QPointF pan_before_space_drag = canvas->pan_offset();
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Space);
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, 0.0), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(20.0, 10.0));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(20.0, 10.0), Qt::LeftButton);
    CanvasTestPeer::StepSmokeKeyRelease(canvas, Qt::Key_Space);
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
    const QPointF edge_world = CanvasTestPeer::StepSmokeScreenToWorld(canvas, edge_screen);
    const double edge_pan_before = canvas->pan_offset().x();
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, 0.0), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, edge_world);
    CanvasTestPeer::StepSmokeEdgeScrollTick(canvas);
    require(canvas->pan_offset().x() < edge_pan_before &&
                canvas->router_view().block(edge_scroll_block).rect.l >
                    edge_scroll_before.l,
            "dragging at the viewport edge must scroll and continue moving");
    CanvasTestPeer::StepSmokeMouseRelease(canvas, edge_world, Qt::LeftButton);

    canvas->LoadTopology(0);
    const localroute::Id clone_source =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const unsigned before_clone = canvas->block_count();
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, 0.0), Qt::RightButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(30.0, 30.0));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(30.0, 30.0), Qt::RightButton);
    require(canvas->block_count() == before_clone + 1 &&
                canvas->router_view().all_blocks().count(clone_source) == 1,
            "right-drag must clone the pressed block");

    canvas->LoadTopology(0);
    const localroute::Id rotated_block =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Rect before_rotate =
        canvas->router_view().block(rotated_block).rect;
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_R, Qt::ControlModifier);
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
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, 0.0), Qt::LeftButton,
                                Qt::ShiftModifier);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(30.0, 20.0));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(30.0, 20.0), Qt::LeftButton);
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
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, 0.0), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(40.0, 20.0), Qt::ShiftModifier);
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(40.0, 20.0), Qt::LeftButton,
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
    CanvasTestPeer::StepSmokeDoubleClick(canvas, QPointF(0.0, 0.0));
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
    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {copy_src, copy_dst});
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_C, Qt::ControlModifier);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(600.0, 200.0));
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_V, Qt::ControlModifier);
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
    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {align_a, align_b, align_c});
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
    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {size_reference, size_target});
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
    CanvasTestPeer::SetSuppressContextMenuPopupForTest(canvas, true);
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
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, 0.0), Qt::RightButton);
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(0.0, 0.0), Qt::RightButton);
    require(canvas->block_count() == 3u &&
                canvas->context_menu_trigger_count() == ctx_before + 1,
            "right click without drag must trigger context menu without cloning");
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, 0.0), Qt::RightButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(0.0, -140.0));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(0.0, -140.0), Qt::RightButton);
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
    CanvasTestPeer::StepSmokeMousePress(canvas, wire_mid, Qt::RightButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(target_in_pt.x, target_in_pt.y));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(target_in_pt.x, target_in_pt.y),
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
    CanvasTestPeer::StepSmokeMousePress(canvas, br_mid, Qt::LeftButton, Qt::ControlModifier);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(t1_in.x, t1_in.y), Qt::ControlModifier);
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(t1_in.x, t1_in.y), Qt::LeftButton,
                                  Qt::ControlModifier);
    require(canvas->conn_count() == 2u,
            "Ctrl+LeftDrag from wire to input port must branch");

    const localroute::Point t2_in =
        canvas_geometry::PinPos(canvas->router_view().block(br_t2), 100);
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(t2_in.x, t2_in.y), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, br_mid);
    CanvasTestPeer::StepSmokeMouseRelease(canvas, br_mid, Qt::LeftButton);
    require(canvas->conn_count() == 3u,
            "reverse drag from input port onto existing wire must branch");

    CanvasTestPeer::StepSmokeSelectConns(canvas, {br_wire});
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(240.0, 360.0), Qt::LeftButton,
                                Qt::ControlModifier);
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(240.0, 360.0), Qt::LeftButton,
                                  Qt::ControlModifier);
    require(canvas->conn_count() == 4u,
            "Ctrl+Click target block with selected wire must branch");

    // Solder joint cleanup & endpoint reattach / detach
    const std::size_t before_del_conns = canvas->conn_count();
    for (const auto& kv : canvas->router_view().all_conns()) {
      if (kv.second.dst == br_t3) {
        CanvasTestPeer::StepSmokeSelectConns(canvas, {kv.first});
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
    CanvasTestPeer::StepSmokeSelectConns(canvas, {re_wire});
    const localroute::Point re_end =
        canvas->router_view().all_routes().at(re_wire).points.back();
    const localroute::Point re_d2_in =
        canvas_geometry::PinPos(canvas->router_view().block(re_d2), 100);
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(re_end.x, re_end.y), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(re_d2_in.x, re_d2_in.y));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(re_d2_in.x, re_d2_in.y),
                                  Qt::LeftButton);
    bool moved_to_d2 = false;
    for (const auto& kv : canvas->router_view().all_conns()) {
      if (kv.second.src == re_src && kv.second.dst == re_d2) {
        moved_to_d2 = true;
        CanvasTestPeer::StepSmokeSelectConns(canvas, {kv.first});
        const localroute::Point end2 =
            canvas->router_view().all_routes().at(kv.first).points.back();
        CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(end2.x, end2.y), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(420.0, 140.0));
        CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(420.0, 140.0), Qt::LeftButton);
        break;
      }
    }
    require(moved_to_d2 && CanvasTestPeer::StepSmokeDanglingCount(canvas) >= 1u,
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
    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {hl_b});
    canvas->DeleteSelection();
    require(CanvasTestPeer::StepSmokeDanglingCount(canvas) == 2u &&
                CanvasTestPeer::StepSmokeHealingCount(canvas) == 1u,
            "deleting middle block must keep 2 red stubs and offer 1 Signal Line Healing pair");
    require(CanvasTestPeer::StepSmokeHealFirst(canvas) &&
                CanvasTestPeer::StepSmokeDanglingCount(canvas) == 0u &&
                CanvasTestPeer::StepSmokeHealingCount(canvas) == 0u &&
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
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, 0.0), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(0.0, 30.0));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(0.0, 30.0), Qt::LeftButton);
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
    require(CanvasTestPeer::StepSmokeCrossingFadeCount(canvas) > 0u,
            "Tunnel crossing must emit geometric clipped grad_pin fades");
    canvas->SetCrossStyle(CrossStyle::kHop);
    (void)canvas->grab();
    require(CanvasTestPeer::StepSmokeHopCount(canvas) > 0u,
            "Hop crossing must emit jump arcs on crossing wires");
    canvas->SetCrossStyle(CrossStyle::kTunnel);

    // Area containment-only marquee rule & inner block click-through
    canvas->LoadTopology(0);
    const localroute::Id area_inner =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {area_inner});
    canvas->CreateAreaFromSelection();
    require(CanvasTestPeer::StepSmokeAreaCount(canvas) == 1u,
            "CreateAreaFromSelection must create an Area annotation");
    canvas->ResetLocalView();
    canvas->ClearSelection();
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(-80.0, -80.0), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(-40.0, 0.0));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(-40.0, 0.0), Qt::LeftButton);
    canvas->DeleteSelection();
    require(CanvasTestPeer::StepSmokeAreaCount(canvas) == 1u,
            "partial marquee over Area must NOT select or delete the Area");
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, 0.0), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(0.0, 0.0), Qt::LeftButton);
    require(canvas->selected_block_count() == 1u &&
                canvas->reference_block_id() == area_inner,
            "clicking inside Area must select inner block");
    canvas->DeleteSelection();
    require(CanvasTestPeer::StepSmokeAreaCount(canvas) == 1u && canvas->block_count() == 0u,
            "deleting inner block must preserve enclosing Area");
    canvas->ClearSelection();
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(-80.0, -80.0), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(80.0, 80.0));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(80.0, 80.0), Qt::LeftButton);
    canvas->DeleteSelection();
    require(CanvasTestPeer::StepSmokeAreaCount(canvas) == 0u && canvas->Undo() &&
                CanvasTestPeer::StepSmokeAreaCount(canvas) == 1u,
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
    CanvasTestPeer::StepSmokeStartFormatPainter(canvas, fmt_src);
    require(canvas->format_painter_active(), "Format Painter must become active");
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(200.0, 0.0), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(200.0, 0.0), Qt::LeftButton);
    require(canvas->canvas_model().FindBlock(fmt_dst)->fill_color == 0xFFDCEEFFu,
            "Format Painter click must copy source visual styling");
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Escape);
    require(!canvas->format_painter_active(), "Esc must exit Format Painter");

    CanvasTestPeer::StepSmokeStartTrace(canvas, fmt_wire, true);
    require(canvas->trace_mode_active(), "Trace mode must activate");
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Escape);
    require(canvas->trace_mode_active(),
            "Esc must NOT clear active Signal Trace highlight");
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_H,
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
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(dg_pin.x, dg_pin.y), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(dg_pin.x + 140.0, dg_pin.y + 80.0));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(dg_pin.x + 140.0, dg_pin.y + 80.0),
                                  Qt::LeftButton);
    require(CanvasTestPeer::StepSmokeDanglingCount(canvas) == 1u,
            "dragging from output port to blank space must create dangling signal");
    CanvasTestPeer::StepSmokeDrag(canvas, {dg_blk}, -50.0, 70.0);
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
    CanvasTestPeer::StepSmokeMousePress(canvas, dg_click, Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseRelease(canvas, dg_click, Qt::LeftButton);
    require(canvas->selected_dangling_count() == 1u,
            "clicking dangling dashed signal must select it");
    canvas->DeleteSelection();
    require(CanvasTestPeer::StepSmokeDanglingCount(canvas) == 0u &&
                canvas->selected_dangling_count() == 0u && canvas->Undo() &&
                CanvasTestPeer::StepSmokeDanglingCount(canvas) == 1u,
            "deleting selected dangling signal must remove it and undo");
    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {dg_blk});
    canvas->DeleteSelection();
    require(CanvasTestPeer::StepSmokeDanglingCount(canvas) == 0u && canvas->Undo() &&
                CanvasTestPeer::StepSmokeDanglingCount(canvas) == 1u,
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
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(150.0, 120.0), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(150.0, 0.0));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(150.0, 0.0), Qt::LeftButton);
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
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(240.0, 120.0), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(pc_a_out.x + pc_b_half_w + 4.0, pc_a_out.y));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(pc_a_out.x + pc_b_half_w + 4.0, pc_a_out.y), Qt::LeftButton);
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
    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {sg_in1, sg_in2});
    canvas->CreateSubsystemFromSelection();
    require(canvas->block_count() == 3u && canvas->conn_count() == 2u &&
                CanvasTestPeer::StepSmokeDanglingCount(canvas) == 0u &&
                CanvasTestPeer::StepSmokeHealingCount(canvas) == 0u,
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
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(iso_out.x, iso_out.y), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(iso_out.x, iso_out.y), Qt::LeftButton);
    require(canvas->EnterSubsystem(iso_sub), "must enter subsystem");
    require(canvas->undo_count() == 0u && !canvas->Undo(),
            "child page undo stack must be isolated from parent page");
    const localroute::Id iso_child =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    const localroute::Point child_in =
        canvas_geometry::PinPos(canvas->router_view().block(iso_child), 100);
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(child_in.x, child_in.y), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(child_in.x, child_in.y),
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
      CanvasTestPeer::StepSmokeWheel(canvas, anchor, 120);
    }
    const double zoom_during_drag = canvas->zoom();
    CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, 0.0), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(20.0, 10.0));
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Space);
    QEventLoop drag_space_loop;
    QTimer::singleShot(300, &drag_space_loop, &QEventLoop::quit);
    drag_space_loop.exec();
    require(!canvas->minimap_visible(),
            "holding Space mid-drag must NOT show minimap");
    CanvasTestPeer::StepSmokeKeyRelease(canvas, Qt::Key_Space);
    require(std::abs(canvas->zoom() - zoom_during_drag) < 1e-6,
            "releasing Space mid-drag must NOT trigger FitAll()");
    CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(20.0, 10.0), Qt::LeftButton);
    (void)drag_sp_blk;

    // Batch 2 & 3 regression 1: Area move (+Undo/Redo), Alt+drag, Ctrl+drag.
    canvas->LoadTopology(0);
    const localroute::Id area_blk =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {area_blk});
    canvas->CreateAreaFromSelection();
    require(CanvasTestPeer::StepSmokeAreaCount(canvas) == 1u &&
                !canvas->canvas_model().annotations().empty(),
            "CreateAreaFromSelection must add one Area annotation");
    canvas->ResetLocalView();
    const localroute::Rect area_r0 =
        canvas->canvas_model().annotations().front().rect;
    const localroute::Rect blk_r0 = canvas->router_view().block(area_blk).rect;
    const QPointF grip0(area_r0.l + 10.0, area_r0.t + 10.0);
    CanvasTestPeer::StepSmokeMousePress(canvas, grip0, Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, grip0 + QPointF(50.0, 30.0));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, grip0 + QPointF(50.0, 30.0), Qt::LeftButton);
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
    CanvasTestPeer::StepSmokeMousePress(canvas, grip1, Qt::LeftButton, Qt::AltModifier);
    CanvasTestPeer::StepSmokeMouseMove(canvas, grip1 + QPointF(40.0, 20.0), Qt::AltModifier);
    CanvasTestPeer::StepSmokeMouseRelease(canvas, grip1 + QPointF(40.0, 20.0), Qt::LeftButton,
                                  Qt::AltModifier);
    const localroute::Rect area_alt =
        canvas->canvas_model().annotations().front().rect;
    const localroute::Rect blk_alt = canvas->router_view().block(area_blk).rect;
    require(std::abs((area_alt.l - area_r1.l) - 40.0) < 1e-6 &&
                std::abs(blk_alt.l - blk_r1.l) < 1e-6,
            "Alt+drag Area must move Area without moving contained block");
    require(canvas->Undo(), "Alt+drag Area Undo must succeed");

    CanvasTestPeer::StepSmokeMousePress(canvas, grip1, Qt::LeftButton, Qt::ControlModifier);
    CanvasTestPeer::StepSmokeMouseMove(canvas, grip1 + QPointF(60.0, 40.0),
                               Qt::ControlModifier);
    CanvasTestPeer::StepSmokeMouseRelease(canvas, grip1 + QPointF(60.0, 40.0), Qt::LeftButton,
                                  Qt::ControlModifier);
    require(CanvasTestPeer::StepSmokeAreaCount(canvas) == 2u && canvas->block_count() == 2u,
            "Ctrl+drag Area must duplicate Area and contained block");
    require(canvas->Undo() && CanvasTestPeer::StepSmokeAreaCount(canvas) == 1u &&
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
    CanvasTestPeer::StepSmokeMousePress(canvas, pin_world(w_a, 200), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, pin_world(w_b, 100));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, pin_world(w_b, 100), Qt::LeftButton);
    require(canvas->conn_count() == 1u, "first signal wire must succeed");
    CanvasTestPeer::StepSmokeMousePress(canvas, pin_world(w_c, 200), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, pin_world(w_b, 100));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, pin_world(w_b, 100), Qt::LeftButton);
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
    CanvasTestPeer::StepSmokeMousePress(canvas, pin_world(e1, 200), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, pin_world(e2, 100));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, pin_world(e2, 100), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMousePress(canvas, pin_world(e3, 200), Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(canvas, pin_world(e2, 100));
    CanvasTestPeer::StepSmokeMouseRelease(canvas, pin_world(e2, 100), Qt::LeftButton);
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
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Question);
    require(canvas->hints_panel_collapsed() != collapsed_before,
            "'?' must toggle Hints Panel collapsed state");
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Question);
    require(canvas->hints_panel_collapsed() == collapsed_before,
            "second '?' must restore Hints Panel collapsed state");

    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Period,
                                      Qt::ControlModifier);
    QApplication::processEvents();
    auto* popup = canvas->quick_insert_popup();
    require(popup && popup->isVisible(),
            "single Ctrl+. must open Quick Insert");
    QKeyEvent esc_ev(QEvent::KeyPress, Qt::Key_Escape, Qt::NoModifier);
    QApplication::sendEvent(popup->search_edit(), &esc_ev);
    QApplication::processEvents();
    require(!canvas->has_inline_editor(),
            "Escape must close Quick Insert opened by Ctrl+.");

    canvas->ResetLocalView();
    for (int i = 0; i < 3; ++i) {
      CanvasTestPeer::StepSmokeWheel(canvas, anchor, 120);
    }
    require(canvas->zoom() > 1.05, "wheel zoom-in precondition must raise zoom");
    const QPointF vp_center_px(canvas->width() * 0.5, canvas->height() * 0.5);
    const QPointF center_before_0 =
        CanvasTestPeer::StepSmokeScreenToWorld(canvas, vp_center_px);
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Space);
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_0);
    CanvasTestPeer::StepSmokeKeyRelease(canvas, Qt::Key_Space);
    const QPointF center_after_0 = CanvasTestPeer::StepSmokeScreenToWorld(canvas, vp_center_px);
    require(std::abs(canvas->zoom() - 1.0) < 1e-6 &&
                std::abs(center_after_0.x() - center_before_0.x()) < 1e-3 &&
                std::abs(center_after_0.y() - center_before_0.y()) < 1e-3,
            "Space+0 must reset zoom to 100% while preserving viewport center");

    // Batch 2 & 3 regression 5: NamePlacement flip_name + arrow nudge mergeWith().
    canvas->LoadTopology(0);
    const localroute::Id nb =
        canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
    canvas->ResetLocalView();
    CanvasTestPeer::StepSmokeSelectBlocks(canvas, {nb});
    const CanvasBlockState* nb_state = canvas->canvas_model().FindBlock(nb);
    require(nb_state && nb_state->name_placement == NamePlacement::kBelow,
            "default block name_placement must be kBelow");
    CanvasTestPeer::StepSmokeActionBarCommand(canvas, QStringLiteral("flip_name"));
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
    CanvasTestPeer::StepSmokeActionBarCommand(canvas, QStringLiteral("flip_name"));
    require(canvas->canvas_model().FindBlock(nb)->name_placement ==
                NamePlacement::kRight,
            "flip_name must toggle kLeft -> kRight");

    const double nudge_x0 = canvas->router_view().block(nb).rect.l;
    const std::size_t undo_before_nudge = canvas->undo_count();
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Right);
    CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Right);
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
      CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(0.0, 0.0));
      require(canvas->hover_name_revealed_block_id() == 0,
              "hover name must wait for dwell timer before revealing");
      CanvasTestPeer::StepSmokeTriggerHoverNameTimeout(canvas);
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
      CanvasTestPeer::StepSmokeMousePress(canvas, br, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(-50.0, -50.0));
      CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(-50.0, -50.0), Qt::LeftButton);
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
        CanvasTestPeer::StepSmokeWheel(canvas, anchor, -120);
      }
      require(canvas->zoom() < canvas->theme_config().shadow_lod_min_zoom,
              "zoom out precondition must fall below shadow_lod_min_zoom");
      canvas->render(&pm);
      const std::uint64_t ver_before = canvas->content_preview_version();
      canvas->InvalidateOffscreenCaches();
      require(canvas->content_preview_version() == ver_before + 1,
              "InvalidateOffscreenCaches must increment content_preview_version");
    }

    {
      CanvasWidget direct;
      direct.LoadTopology(0);
      canvas::core::ConfigService svc;
      InteractionConfig cfg;
      cfg.minimum_zoom = 8.0;
      cfg.maximum_zoom = 2.0;
      svc.SetInteraction(cfg);
      direct.ApplyInteractionConfig(cfg);
      require(direct.interaction_config().minimum_zoom == 2.0 &&
                  direct.interaction_config().maximum_zoom == 8.0 &&
                  direct.interaction_config().minimum_zoom ==
                      svc.interaction().minimum_zoom,
              "direct and service zoom ranges must be ordered alike");
      direct.ResetLocalView();
      require(direct.zoom() == 2.0, "reset must respect the normalized range");
      ThemeConfig theme;
      theme.wide_wire_floor_px = 9.0;
      svc.SetTheme(theme);
      direct.ApplyThemeConfig(theme);
      require(direct.theme_config().wide_wire_floor_px == 5.0 &&
                  direct.theme_config().wide_wire_floor_px ==
                      svc.theme().wide_wire_floor_px,
              "wide-line floor must not exceed the renderer ceiling");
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

    // Quick Insert uses its own window, never a previously dismissed popup.
    RunQuickInsertTests(basic);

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
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {p0});
      CanvasTestPeer::StepSmokeMousePress(canvas, p0_center, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(p0_center.x(), p0_center.y() + 35.0));
      CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(p0_center.x(), p0_center.y() + 35.0),
                                    Qt::LeftButton);
      const double p0_y1 = canvas->router_view().block(p0).rect.t;
      const double p1_y1 = canvas->router_view().block(p1).rect.t;
      const double p2_y1 = canvas->router_view().block(p2).rect.t;
      require(std::abs((p0_y1 - p0_y0) - 35.0) < 2.5 &&
                  std::abs(p1_y1 - p1_y0) < 1e-6 &&
                  std::abs(p2_y1 - p2_y0) < 1e-6,
              "Minimal-disturbance drag must move only p0 without shifting p1 or p2");

      // Arrow nudge moves ONLY selected p0.
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Down);
      require(std::abs(canvas->router_view().block(p1).rect.t - p1_y1) < 1e-6 &&
                  std::abs(canvas->router_view().block(p2).rect.t - p2_y1) < 1e-6,
              "Arrow nudge must not move downstream peers");

      // Space+Arrow pans viewport without zooming.
      const QPointF pan0 = canvas->pan_offset();
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Space);
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Right);
      CanvasTestPeer::StepSmokeKeyRelease(canvas, Qt::Key_Space);
      require(std::abs(canvas->pan_offset().x() - pan0.x()) > 1.0,
              "Space+Arrow must pan viewport");

      // Ctrl+Shift+R rotates CCW + Undo restores.
      const localroute::Rect r_before = canvas->router_view().block(p0).rect;
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_R,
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
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {gid});
      require(!canvas->has_inline_editor(),
              "Programmatic selection must not auto-open inline editor");

      // Single-click already single-selected Gain opens face inline editor.
      CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(0.0, 0.0), Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(0.0, 0.0), Qt::LeftButton);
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
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {gid});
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
      CanvasTestPeer::StepSmokeDoubleClick(canvas, QPointF(120.0, 80.0));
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
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Escape);
    }

    // 3) Empty marquee action bar (kEmptyMarquee) creates Area with Undo.
    {
      canvas->LoadTopology(0);
      canvas->ResetLocalView();
      const std::size_t area_before = CanvasTestPeer::StepSmokeAreaCount(canvas);
      CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(-80.0, -60.0), Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(80.0, 60.0));
      CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(80.0, 60.0), Qt::LeftButton);
      QApplication::processEvents();
      require(canvas->action_bar() && canvas->action_bar()->isVisible(),
              "Empty marquee must display kEmptyMarquee FloatingActionBar");
      CanvasTestPeer::StepSmokeActionBarCommand(canvas, QStringLiteral("create_area_from_marquee"));
      require(CanvasTestPeer::StepSmokeAreaCount(canvas) == area_before + 1 &&
                  canvas->Undo() &&
                  CanvasTestPeer::StepSmokeAreaCount(canvas) == area_before,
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

      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {goto_id});
      canvas->ResetLocalView();
      const QPointF pan_before_rel = canvas->pan_offset();
      CanvasTestPeer::StepSmokeActionBarCommand(canvas, QStringLiteral("related_blocks"));
      const QPointF world_center_after = CanvasTestPeer::StepSmokeScreenToWorld(canvas, QPointF(canvas->width() * 0.5, canvas->height() * 0.5));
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
      const bool drop_ok = CanvasTestPeer::StepSmokeDropMime(canvas, tcenter, &zoom_mime);
      const QPointF framed_center = CanvasTestPeer::StepSmokeScreenToWorld(canvas, QPointF(canvas->width() * 0.5, canvas->height() * 0.5));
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
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {sid});
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_F2);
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
      CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(sr.r, sr.t + 12.0), Qt::LeftButton,
                                  Qt::AltModifier);
      CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(sr.r, sr.t + 12.0), Qt::LeftButton,
                                    Qt::AltModifier);
      require(canvas->router_view().block(sid).pins.size() == pins_before,
              "Masked subsystem must guard against Alt edge port creation");
    }

    // 3) Marquee covering Area + inner Block + Delete removes BOTH in 1 Undo step.
    {
      canvas->LoadTopology(0);
      CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(-100.0, -80.0), Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(100.0, 80.0));
      CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(100.0, 80.0), Qt::LeftButton);
      CanvasTestPeer::StepSmokeActionBarCommand(canvas, QStringLiteral("create_area_from_marquee"));
      const localroute::Id inner_b =
          canvas->AddBlockFromTemplate(basic, QPointF(0.0, 0.0));
      Q_UNUSED(inner_b);
      require(CanvasTestPeer::StepSmokeAreaCount(canvas) == 1 && canvas->block_count() == 1,
              "Setup Area + inner Block failed");

      // Marquee encompassing both Area and inner Block.
      CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(-140.0, -120.0), Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(canvas, QPointF(140.0, 120.0));
      CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(140.0, 120.0), Qt::LeftButton);
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Delete);
      require(canvas->block_count() == 0 && CanvasTestPeer::StepSmokeAreaCount(canvas) == 0,
              "Marquee Delete covering Area + Block must delete both");
      require(canvas->Undo() && canvas->block_count() == 1 &&
                  CanvasTestPeer::StepSmokeAreaCount(canvas) == 1,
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
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {sid});
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_Delete);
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
      CanvasTestPeer::StepSmokeMousePress(canvas, QPointF(mid.x, mid.y), Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseRelease(canvas, QPointF(mid.x, mid.y), Qt::LeftButton);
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
      CanvasTestPeer::StepSmokeKeyPress(canvas, Qt::Key_J, Qt::ControlModifier);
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
      CanvasTestPeer::StepSmokeSelectBlocks(canvas, {first_bid});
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
        CanvasTestPeer::StepSmokeSelectConns(canvas, {cid});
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
      CanvasTestPeer::LayoutOverlayWidgetsForTest(canvas);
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
      CanvasTestPeer::LayoutOverlayWidgetsForTest(canvas);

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
      const localroute::Rect wb = CanvasTestPeer::StepSmokeWorldBounds(startup_canvas);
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
      CanvasTestPeer::StepSmokeMousePress(startup_canvas, QPointF(-80.0, -60.0), Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(startup_canvas, QPointF(80.0, 60.0));
      CanvasTestPeer::StepSmokeMouseRelease(startup_canvas, QPointF(80.0, 60.0), Qt::LeftButton);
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
      CanvasTestPeer::StepSmokeMousePress(startup_canvas, QPointF(-240.0, -200.0), Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseRelease(startup_canvas, QPointF(-240.0, -200.0), Qt::LeftButton);
      QApplication::processEvents();
      require(!startup_canvas->action_bar()->isVisible(),
              "Clicking empty canvas must dismiss empty marquee FloatingActionBar");

      CheckUiIcons(startup_win);
    }

    // Mid-drag page switch commits pending edit with undo; inspector maintains
    // comment mutual exclusion and commits on same-page selection switch;
    // second subsystem page name matches deduplicated block name.
    {
      MainWindow win(0);
      win.resize(1024, 768);
      win.show();
      auto* c = win.canvas_widget();
      c->LoadTopology(0);
      c->SetFitAnimationMs(0);

      BlockTemplate sub_tmpl = ctx.basic;
      sub_tmpl.kind = BlockKind::kSubsystem;
      sub_tmpl.shape = BlockShape::kSubsystem;
      sub_tmpl.name = sub_tmpl.block_name = QStringLiteral("Subsystem");

      const auto b1 = c->AddBlockFromTemplate(ctx.basic, {-180, -40});
      const auto b2 = c->AddBlockFromTemplate(ctx.basic, {120, -40});
      const auto sub1 = c->AddBlockFromTemplate(sub_tmpl, {0, 120});
      c->FitAll();
      c->SetZoom100Percent();
      QApplication::processEvents();

      // 1) Inspector comment mutual exclusion + same-page selection switch
      // commit.
      CanvasTestPeer::StepSmokeSelectBlocks(c, {b1});
      auto* inspector = win.property_inspector();
      inspector->SyncFromCanvas(c);
      QCheckBox* comment_out = nullptr;
      QCheckBox* comment_thru = nullptr;
      for (auto* box : inspector->findChildren<QCheckBox*>()) {
        if (box->text() == QStringLiteral("Commented Out")) {
          comment_out = box;
        } else if (box->text() == QStringLiteral("Comment Through")) {
          comment_thru = box;
        }
      }
      require(comment_out && comment_thru, "comment checkboxes exist");
      comment_out->click();
      require(c->canvas_model().FindBlock(b1)->commented_out &&
                  !c->canvas_model().FindBlock(b1)->commented_through,
              "checking comment_out enables commented_out");
      comment_thru->click();
      require(c->canvas_model().FindBlock(b1)->commented_through &&
                  !c->canvas_model().FindBlock(b1)->commented_out,
              "checking comment_thru clears commented_out");
      comment_out->click();
      require(c->canvas_model().FindBlock(b1)->commented_out &&
                  !c->canvas_model().FindBlock(b1)->commented_through,
              "checking comment_out clears commented_through");

      auto* param_edit = inspector->block_param_edit();
      param_edit->setFocus();
      param_edit->setText(QStringLiteral("42"));
      CanvasTestPeer::StepSmokeSelectBlocks(c, {b2});
      inspector->SyncFromCanvas(c);
      require(
          c->canvas_model().FindBlock(b1)->main_parameter == "42",
          "switching selection on same page commits focused inspector text");

      // Same-canvas page switch must also commit focused inspector text.
      CanvasTestPeer::StepSmokeSelectBlocks(c, {b1});
      inspector->SyncFromCanvas(c);
      param_edit->setFocus();
      param_edit->setText(QStringLiteral("99"));
      require(c->EnterSubsystem(sub1) && c->NavigateToParent() &&
                  c->canvas_model().FindBlock(b1)->main_parameter == "99",
              "same-canvas page switch must commit focused inspector text");

      // 2) Dragging a block then entering a subsystem commits the move cleanly.
      const auto before_rect = c->router_view().block(b1).rect;
      const QPointF center((before_rect.l + before_rect.r) * 0.5,
                           (before_rect.t + before_rect.b) * 0.5);
      CanvasTestPeer::StepSmokeMousePress(c, center, Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(c, center + QPointF(40, 0));
      require(c->EnterSubsystem(sub1), "enter subsystem mid-drag");
      require(c->NavigateToParent() &&
                  c->router_view().block(b1).rect.l > before_rect.l &&
                  c->Undo() &&
                  std::abs(c->router_view().block(b1).rect.l - before_rect.l) <
                      1e-6,
              "mid-drag page switch must commit move with undo");

      // 3) Second subsystem page name matches deduplicated block name.
      CanvasTestPeer::StepSmokeSelectBlocks(c, {b2});
      c->CreateSubsystemFromSelection();
      localroute::Id second_sub = 0;
      require(c->GetSingleSelectedBlockId(&second_sub) &&
                  c->canvas_model().FindBlock(second_sub)->name == "Subsystem1",
              "second subsystem block name must deduplicate to Subsystem1");
      require(c->EnterSubsystem(second_sub) &&
                  c->current_page_name() == "Subsystem1",
              "grouped subsystem child page name must match deduplicated block "
              "name");
    }
}

}  // namespace ui_tests
