// Real drag and inline editing events, cancellation and annotation history.
// See docs/guide/15_testing_and_benchmarks.md

#include <QInputDialog>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QPlainTextEdit>
#include <QToolButton>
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

void CheckAnnotationText(CanvasWidget& c, CanvasWidget::RouteMode mode) {
  QTemporaryDir dir;
  require(dir.isValid(), "annotation edit directory");
  const auto path = dir.filePath(QStringLiteral("text.json"));
  c.LoadTopology(0);
  c.SetRouteMode(mode);
  c.SetHudVisible(false);
  CanvasAnnotation area;
  area.id = 1;
  area.kind = CanvasAnnotationKind::kArea;
  area.rect = {40, -40, 180, 80};
  area.text = "Group";
  area.link_url = "project:group";
  CanvasAnnotation note;
  note.id = 2;
  note.kind = CanvasAnnotationKind::kNote;
  note.rect = {-200, -40, -80, 40};
  note.text = "Original";
  c.mutable_canvas_model().annotations() = {area, note};
  require(c.SaveProjectFile(path) && c.LoadProjectFile(path), "text setup");
  auto& notes = c.mutable_canvas_model().annotations();

  const auto key = [](QWidget* editor, int code,
                      Qt::KeyboardModifiers mods = Qt::NoModifier) {
    QKeyEvent event(QEvent::KeyPress, code, mods);
    QApplication::sendEvent(editor, &event);
  };
  const auto open_note = [&]() {
    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
    CanvasTestPeer::StepSmokeDoubleClick(&c, {-140, 0});
    auto* editor = c.findChild<QPlainTextEdit*>();
    require(editor && editor->isVisible(), "open note text editor");
    return editor;
  };
  const auto click = [&](const QString& label) {
    auto* bar = c.findChild<QWidget*>(QStringLiteral("InlineAnnotToolbar"));
    require(bar && bar->isVisible(), "open note toolbar");
    for (auto* button : bar->findChildren<QToolButton*>()) {
      if (button->text() == label) {
        button->click();
        return;
      }
    }
    throw std::runtime_error("missing annotation tool");
  };

  auto* editor = open_note();
  editor->setPlainText(QStringLiteral("discard"));
  click(QStringLiteral("B"));
  click(QStringLiteral("TeX"));
  key(editor, Qt::Key_Escape);
  require(
      !c.can_undo() && !c.is_project_dirty() && notes.at(1).text == note.text,
      "cancelled note edit changed model or history");
  // The single-line title has no toolbar: it must not inherit a previous
  // editor's cancelled formatting or clear its own stored link.
  const auto open_area = [&]() {
    CanvasTestPeer::StepSmokeDoubleClick(&c, {80, -34});
    require(c.inline_line_edit() != nullptr, "open area title");
    return c.inline_line_edit();
  };
  key(open_area(), Qt::Key_Return);
  const auto area_intact = [&]() {
    const auto& current = notes.at(0);
    return !current.rich_text_html && !current.tex_enabled &&
           current.link_url == area.link_url;
  };
  require(area_intact() && !c.can_undo() && !c.is_project_dirty(),
          "unchanged area inherited stale note formatting or lost its link");
  auto* title = open_area();
  title->setText(QStringLiteral("Renamed"));
  key(title, Qt::Key_Return);
  require(area_intact() && notes.at(0).text == "Renamed" && c.Undo() &&
              notes.at(0).text == area.text && area_intact() && c.Redo() &&
              notes.at(0).text == "Renamed" && area_intact() && c.Undo(),
          "title history owns text only");

  editor = open_note();
  editor->setPlainText(QStringLiteral("A\nB"));
  click(QStringLiteral("B"));
  click(QStringLiteral("TeX"));
  QTimer::singleShot(0, &c, [&c]() {
    if (auto* dialog = c.findChild<QInputDialog*>()) {
      dialog->setTextValue(QStringLiteral(" project:note "));
      dialog->accept();
    }
  });
  click(QStringLiteral("Link"));
  key(editor, Qt::Key_Return, Qt::ControlModifier);
  const auto edited = [&]() {
    const auto& current = notes.at(1);
    return current.text == "<b>A\nB</b>" && current.rich_text_html &&
           current.tex_enabled && current.link_url == "project:note";
  };
  require(edited() && c.undo_count() == 1 && c.is_project_dirty(),
          "text and toolbar changes need exactly one command");

  // Simulate independent model changes outside this page's undo stack.
  notes.at(0).text = "Independent";
  notes.at(1).rect = {-212, -52, -70, 51};
  notes.at(1).font_size = 17;
  notes.at(1).connectors.push_back({3, 0, area.id, {45, 11}});
  const auto independent = [&]() {
    const auto& current = notes.at(1);
    const auto& rect = current.rect;
    return notes.at(0).text == "Independent" && area_intact() &&
           rect.l == -212 && rect.t == -52 && rect.r == -70 && rect.b == 51 &&
           current.font_size == 17 && current.connectors.size() == 1 &&
           current.connectors.front().id == 3 &&
           current.connectors.front().target_area_id == area.id &&
           current.connectors.front().fallback_point.x == 45 &&
           current.connectors.front().fallback_point.y == 11;
  };
  require(c.Undo() && notes.at(1).text == note.text &&
              !notes.at(1).rich_text_html && !notes.at(1).tex_enabled &&
              notes.at(1).link_url.empty() && independent(),
          "text undo rewound unrelated annotation state");
  require(c.Redo() && edited() && independent(),
          "text redo rewound unrelated annotation state");
  require(c.SaveProjectFile(path) && c.LoadProjectFile(path) && edited() &&
              independent() && !c.is_project_dirty() && !c.can_undo(),
          "edited note and unrelated state survive reopen");

  // A metadata-only edit must replay its flag, not the unchanged text.
  editor = open_note();
  click(QStringLiteral("TeX"));
  key(editor, Qt::Key_Return, Qt::ControlModifier);
  require(!notes.at(1).tex_enabled && c.undo_count() == 1,
          "metadata-only edit missing");
  notes.at(1).text = "Outside";
  require(c.Undo() && notes.at(1).tex_enabled &&
              notes.at(1).text == "Outside" && c.Redo() &&
              !notes.at(1).tex_enabled && notes.at(1).text == "Outside",
          "metadata-only replay changed text");

  // A vanished target must not fall through to generic text history.
  editor = open_note();
  editor->setPlainText(QStringLiteral("missing"));
  notes.pop_back();
  key(editor, Qt::Key_Return, Qt::ControlModifier);
  require(c.undo_count() == 1 && c.Undo() && !c.can_undo() &&
              notes.size() == 1 && notes.front().text == "Independent",
          "missing note created history or restored a stale page");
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
  CheckAnnotationText(canvas, CanvasWidget::RouteMode::kSync);
  CheckAnnotationText(canvas, CanvasWidget::RouteMode::kAsync);
  CheckFileBoundary(canvas, CanvasWidget::RouteMode::kSync);
  CheckFileBoundary(canvas, CanvasWidget::RouteMode::kAsync);
}

}  // namespace ui_tests
