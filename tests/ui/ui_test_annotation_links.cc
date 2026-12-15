// Real Alt-drag events, cancellation and page-local annotation link history.
// See docs/guide/15_testing_and_benchmarks.md

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <limits>

#include "ui_test_common.h"

namespace ui_tests {
namespace {

void CheckGesture(CanvasWidget& c, CanvasWidget::RouteMode mode) {
  QTemporaryDir dir;
  require(dir.isValid(), "link project directory");
  const QString path = dir.filePath(QStringLiteral("links.json"));
  c.LoadTopology(0);
  c.SetRouteMode(mode);
  c.SetHudVisible(false);
  BlockTemplate sub;
  sub.shape = BlockShape::kSubsystem;
  sub.name = sub.block_name = QStringLiteral("Subsystem");
  sub.width = 80;
  sub.height = 60;
  const QPointF block(180, 0);
  const auto owner = c.AddBlockFromTemplate(sub, block);
  CanvasAnnotation note;
  note.id = 1;
  note.kind = CanvasAnnotationKind::kNote;
  note.text = "Source";
  note.rect = {-220, -40, -140, 40};
  CanvasAnnotation area;
  area.id = 2;
  area.kind = CanvasAnnotationKind::kArea;
  area.rect = {-60, 60, 100, 180};
  auto other = note;
  other.id = 3;
  other.rect = {20, 90, 80, 150};
  other.z_order = 1;
  c.mutable_canvas_model().annotations() = {note, area, other};
  require(c.SaveProjectFile(path) && c.LoadProjectFile(path), "link setup");

  const QPointF start(-180, 0);
  const auto source = [&]() -> const CanvasAnnotation& {
    return c.canvas_model().annotations().at(0);
  };
  const auto unchanged = [&]() {
    const auto& rect = source().rect;
    return rect.l == note.rect.l && rect.t == note.rect.t &&
           rect.r == note.rect.r && rect.b == note.rect.b;
  };
  const auto begin = [&]() {
    CanvasTestPeer::StepSmokeMousePress(&c, start, Qt::LeftButton,
                                        Qt::AltModifier);
    CanvasTestPeer::StepSmokeMouseMove(&c, block, Qt::AltModifier);
    require(unchanged() && source().connectors.empty(),
            "link preview may not move its source");
  };
  const auto release = [&](QPointF end) {
    CanvasTestPeer::StepSmokeMouseRelease(&c, end, Qt::LeftButton,
                                          Qt::AltModifier);
  };
  const auto cancelled = [&]() {
    require(unchanged() && source().connectors.empty() &&
                !c.is_project_dirty() && !c.can_undo(),
            "cancelled link changed document or history");
  };

  for (const auto& target : {start, QPointF(40, 120), QPointF(160, -120)}) {
    begin();
    release(target);
    cancelled();
  }
  begin();
  CanvasTestPeer::StepSmokeKeyPress(&c, Qt::Key_Escape);
  release(block);
  cancelled();
  begin();
  CanvasTestPeer::StepSmokeFocusOut(&c);
  release(block);
  cancelled();
  begin();
  require(c.SaveProjectFile(path), "save during link");
  release(block);
  cancelled();
  begin();
  require(c.EnterSubsystem(owner), "enter while linking");
  release(block);
  require(c.NavigateToParent(), "leave child");
  require(unchanged() && source().connectors.empty() && !c.can_undo(),
          "link escaped its page");
  require(c.LoadProjectFile(path), "reopen after cancellation");

  // The Alt gesture starts on a note. Existing API callers can also link
  // an Area to a block (including the nested-copy workflow).
  c.AddAnnotationConnector(area.id, owner, 0);
  require(
      c.canvas_model().annotations().at(1).connectors.at(0).target_block_id ==
              owner &&
          c.Undo() && c.canvas_model().annotations().at(1).connectors.empty(),
      "Area source link must remain supported");

  begin();
  release(QPointF(-30, 110));  // A different target from the last move event.
  require(unchanged() && source().connectors.size() == 1 &&
              source().connectors.front().target_area_id == area.id &&
              c.undo_count() == 1 && c.is_project_dirty(),
          "link to Area on release");
  const auto id = source().connectors.front().id;
  c.mutable_canvas_model().annotations().at(0).text = "Newer text";
  require(c.Undo() && source().connectors.empty() && unchanged() &&
              source().text == "Newer text",
          "undo restored unrelated annotation state");
  require(c.Redo() && source().connectors.at(0).id == id &&
              source().text == "Newer text",
          "redo restored unrelated annotation state");
  require(c.Undo(), "undo Area link");
  begin();
  release(block);
  require(unchanged() && source().connectors.size() == 1 &&
              source().connectors.front().target_block_id == owner &&
              !c.can_redo(),
          "link to block");
  require(c.SaveProjectFile(path) && c.LoadProjectFile(path) && unchanged() &&
              source().connectors.at(0).target_block_id == owner,
          "link round trip");

  const QPointF end = start + QPointF(30, 20);
  CanvasTestPeer::StepSmokeMousePress(&c, start, Qt::LeftButton);
  CanvasTestPeer::StepSmokeMouseMove(&c, end);
  require(!unchanged(), "single-note move preview missing");
  CanvasTestPeer::StepSmokeKeyPress(&c, Qt::Key_Escape);
  CanvasTestPeer::StepSmokeMouseRelease(&c, end, Qt::LeftButton);
  require(unchanged() && !c.can_undo() && !c.is_project_dirty(),
          "cancelled single-note move changed history");

  CanvasTestPeer::StepSmokeMousePress(&c, start, Qt::LeftButton);
  CanvasTestPeer::StepSmokeMouseMove(&c, end);
  CanvasTestPeer::StepSmokeMouseRelease(&c, end, Qt::LeftButton);
  const auto after = source().rect;
  c.mutable_canvas_model().annotations().at(0).text = "Edited after movement";
  require(!unchanged() && c.Undo() && unchanged() &&
              source().connectors.size() == 1 &&
              source().text == "Edited after movement",
          "single-note undo replayed unrelated state");
  require(c.Redo() && source().rect.l == after.l &&
              source().rect.t == after.t &&
              source().text == "Edited after movement",
          "single-note redo lost state");
  const QString moved_path = dir.filePath(QStringLiteral("moved.json"));
  require(c.SaveProjectFile(moved_path) && c.LoadProjectFile(moved_path) &&
              source().rect.l == after.l && source().rect.t == after.t &&
              source().connectors.at(0).target_block_id == owner &&
              source().text == "Edited after movement",
          "save moved linked note");

  // A second selected note still moves as a single undoable group.
  require(c.LoadProjectFile(path), "reopen original for group test");
  CanvasTestPeer::StepSmokeMousePress(&c, start, Qt::LeftButton);
  CanvasTestPeer::StepSmokeMouseRelease(&c, start, Qt::LeftButton);
  const QPointF second(45, 120);
  CanvasTestPeer::StepSmokeMousePress(&c, second, Qt::LeftButton,
                                      Qt::ShiftModifier);
  CanvasTestPeer::StepSmokeMouseRelease(&c, second, Qt::LeftButton,
                                        Qt::ShiftModifier);
  CanvasTestPeer::StepSmokeMousePress(&c, start, Qt::LeftButton);
  CanvasTestPeer::StepSmokeMouseMove(&c, end);
  CanvasTestPeer::StepSmokeMouseRelease(&c, end, Qt::LeftButton);
  const auto& group = c.canvas_model().annotations();
  require(!unchanged() && group.at(2).rect.l != other.rect.l &&
              group.at(1).rect.l == area.rect.l && c.undo_count() == 1 &&
              c.Undo() && unchanged() && group.at(2).rect.l == other.rect.l &&
              c.Redo() && !unchanged() && group.at(2).rect.l != other.rect.l,
          "group move must remain atomic");
}

void CheckFileBoundary(CanvasWidget& c, CanvasWidget::RouteMode mode) {
  QTemporaryDir dir;
  require(dir.isValid(), "sparse link temp directory");
  const auto path = dir.filePath(QStringLiteral("existing.json"));
  const auto bad = dir.filePath(QStringLiteral("malformed.json"));
  const auto bytes = [&]() {
    QFile file(path);
    require(file.open(QIODevice::ReadOnly), "read project bytes");
    return file.readAll();
  };
  c.LoadTopology(0);
  c.SetRouteMode(mode);
  BlockTemplate sub;
  sub.shape = BlockShape::kSubsystem;
  sub.name = sub.block_name = QStringLiteral("Subsystem");
  sub.width = 80;
  sub.height = 60;
  const auto owner = c.AddBlockFromTemplate(sub, {160, 0});
  constexpr auto last = std::numeric_limits<localroute::Id>::max() - 2;
  CanvasAnnotation note;
  note.id = last - 1;
  note.kind = CanvasAnnotationKind::kNote;
  note.rect = {-150, -40, -50, 40};
  c.mutable_canvas_model().annotations().push_back(note);
  require(c.SaveProjectFile(path) && c.LoadProjectFile(path), "sparse setup");
  const auto& notes = c.canvas_model().annotations();
  c.AddAnnotationConnector(note.id, owner, 0);
  require(notes.at(0).connectors.at(0).id == last && c.undo_count() == 1,
          "last usable link ID must be accepted");
  require(c.SaveProjectFile(path) && c.LoadProjectFile(path),
          "last ID round trip");
  const auto original = bytes();
  c.AddAnnotationConnector(note.id, owner, 0);
  CanvasTestPeer::StepSmokeSelectBlocks(&c, {owner});
  c.CreateAreaFromSelection();
  require(notes.size() == 1 && notes.at(0).connectors.size() == 1 &&
              !c.can_undo() && !c.is_project_dirty(),
          "exhausted edit must not consume history");

  // Inject an invalid live ID past the normal edit gate. Even Save As must
  // reject it before opening the destination or accepting the dirty stack.
  c.AddBlockFromTemplate(sub, {300, 0});
  auto& live = c.mutable_canvas_model().annotations().at(0).connectors.at(0);
  live.id = last + 1;
  std::string error;
  require(!c.SaveProjectFile(path, &error) && !error.empty() &&
              bytes() == original && !c.SaveProjectFile(bad) &&
              !QFile::exists(bad) && c.project_path() == path &&
              c.is_project_dirty() && c.undo_count() == 1,
          "refused save replaced existing bytes or marked the project clean");
  live.id = last;
  require(c.Undo() && c.EnterSubsystem(owner), "enter sparse project child");
  c.AddBlockFromTemplate(sub, {});
  auto doc = QJsonDocument::fromJson(original).object();
  auto root = doc.value(QStringLiteral("pages")).toArray().at(0).toObject();
  root.insert(QStringLiteral("annotations"), QJsonObject{});
  doc.insert(QStringLiteral("pages"), QJsonArray{root});
  QFile fixture(bad);
  require(fixture.open(QIODevice::WriteOnly) &&
              fixture.write(QJsonDocument(doc).toJson()) > 0,
          "write malformed input");
  fixture.close();
  require(!c.LoadProjectFile(bad, &error) &&
              error.find("annotations") != std::string::npos &&
              c.current_page_id() == owner && c.project_path() == path &&
              c.is_project_dirty() && c.undo_count() == 1 && c.Undo() &&
              c.NavigateToParent() && notes.at(0).connectors.at(0).id == last &&
              bytes() == original,
          "refused open changed the live page, its history or project bytes");
}

}  // namespace

void RunAnnotationLinkTests(CanvasWidget& canvas) {
  CheckGesture(canvas, CanvasWidget::RouteMode::kSync);
  CheckGesture(canvas, CanvasWidget::RouteMode::kAsync);
  CheckFileBoundary(canvas, CanvasWidget::RouteMode::kSync);
  CheckFileBoundary(canvas, CanvasWidget::RouteMode::kAsync);
}

}  // namespace ui_tests
