#include "canvas_overlays.h"

#include <QAction>
#include <QApplication>
#include <QDateTime>
#include <QDrag>
#include <QHBoxLayout>
#include <QKeyEvent>
#include <QMenu>
#include <QMessageBox>
#include <QMimeData>
#include <QMouseEvent>
#include <QHeaderView>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>
#include <algorithm>
#include <array>

#include "canvas/core/config_service.h"
#include "canvas/render/block_symbol_painter.h"
#include "theme_tokens.h"

namespace {

QString ModeSettingsKey(HintsMode mode) {
  switch (mode) {
    case HintsMode::kMovement:
      return QStringLiteral("hints/collapsed/movement");
    case HintsMode::kKeyboardSelection:
      return QStringLiteral("hints/collapsed/keyboard_selection");
    case HintsMode::kKeyboardMovement:
      return QStringLiteral("hints/collapsed/keyboard_movement");
    case HintsMode::kSignalTracing:
      return QStringLiteral("hints/collapsed/signal_tracing");
    case HintsMode::kPanAndZoom:
      return QStringLiteral("hints/collapsed/pan_and_zoom");
    case HintsMode::kResize:
      return QStringLiteral("hints/collapsed/resize");
  }
  return QStringLiteral("hints/collapsed/movement");
}

QString ModeTitle(HintsMode mode) {
  switch (mode) {
    case HintsMode::kMovement:
      return QStringLiteral("Movement");
    case HintsMode::kKeyboardSelection:
      return QStringLiteral("Keyboard Selection");
    case HintsMode::kKeyboardMovement:
      return QStringLiteral("Keyboard Movement");
    case HintsMode::kSignalTracing:
      return QStringLiteral("Signal tracing");
    case HintsMode::kPanAndZoom:
      return QStringLiteral("Pan and zoom");
    case HintsMode::kResize:
      return QStringLiteral("Resize");
  }
  return QStringLiteral("Movement");
}

QString ModeHintsText(HintsMode mode) {
  switch (mode) {
    case HintsMode::kMovement:
      return QStringLiteral(
          "Shift+Drag  Disconnect & move\n"
          "Drag+Shift  Lock X / Y axis\n"
          "Ctrl+Drag   Duplicate block\n"
          "Alt         Disable Smart Guides\n"
          "Space       Disable alignment link");
    case HintsMode::kKeyboardSelection:
      return QStringLiteral(
          "Arrows      Move focus cursor\n"
          "Space/Enter Toggle selection\n"
          "M           Return to Movement\n"
          "Ctrl+A      Select all");
    case HintsMode::kKeyboardMovement:
      return QStringLiteral(
          "Arrows      Nudge 1 px\n"
          "Shift+Arrow Nudge 10 px\n"
          "M           Selection mode\n"
          "Ctrl+R / I  Rotate / Flip");
    case HintsMode::kSignalTracing:
      return QStringLiteral(
          "Left/Right  Step source / dest\n"
          "Up/Down     Switch blue branch\n"
          "L           Port value label\n"
          "Ctrl+Shift+H Clear highlighting");
    case HintsMode::kPanAndZoom:
      return QStringLiteral(
          "Space+Drag  Pan canvas\n"
          "Space+F     Fit selection\n"
          "Space+0     Reset 100% zoom\n"
          "Space+/-    Step zoom");
    case HintsMode::kResize:
      return QStringLiteral(
          "Shift+Drag  Keep aspect ratio\n"
          "Ctrl+Drag   Resize around center\n"
          "Alt         Disable snap\n"
          "Space       Disable alignment link");
  }
  return QString();
}

}  // namespace

// ======================== QuickInsertPopup ========================

QuickInsertPopup::QuickInsertPopup(QWidget* parent) : QFrame(parent) {
  setObjectName(QStringLiteral("QuickInsertPopup"));
  setFrameShape(QFrame::StyledPanel);
  setStyleSheet(
      "QFrame#QuickInsertPopup { background: #ffffff; border: 1px solid "
      "#94a3b8; border-radius: 6px; }"
      "QLineEdit { border: 1px solid #cbd5e1; border-radius: 4px; padding: "
      "4px 8px; font-size: 12px; background: #f8fafc; }"
      "QListWidget { border: none; background: transparent; font-size: 12px; }"
      "QListWidget::item { padding: 4px 8px; border-radius: 3px; }"
      "QListWidget::item:selected { background: #e0f2fe; color: #0369a1; }");
  setFixedSize(470, 290);

  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(8, 8, 8, 8);
  layout->setSpacing(6);

  search_edit_ = new QLineEdit(this);
  search_edit_->setPlaceholderText(
      QStringLiteral("Search blocks or actions (Gain, Sum, Subsystem...)"));
  layout->addWidget(search_edit_);

  tabs_ = new QTabWidget(this);
  tabs_->setDocumentMode(true);
  auto* blocks_tab = new QWidget(tabs_);
  auto* actions_tab = new QWidget(tabs_);
  tabs_->addTab(blocks_tab, QStringLiteral("Blocks"));
  tabs_->addTab(actions_tab, QStringLiteral("Actions"));
  tabs_->setFixedHeight(26);
  layout->addWidget(tabs_);

  auto* split = new QHBoxLayout();
  split->setContentsMargins(0, 0, 0, 0);
  split->setSpacing(8);

  list_ = new QListWidget(this);
  split->addWidget(list_, 3);

  details_pane_ = new QFrame(this);
  details_pane_->setObjectName(QStringLiteral("QuickInsertDetailsPane"));
  details_pane_->setStyleSheet(
      "QFrame#QuickInsertDetailsPane { background: #f8fafc; border: 1px solid "
      "#e2e8f0; border-radius: 4px; }");
  details_pane_->setFixedWidth(182);
  auto* details_layout = new QVBoxLayout(details_pane_);
  details_layout->setContentsMargins(8, 8, 8, 8);
  details_layout->setSpacing(4);

  details_title_ = new QLabel(details_pane_);
  details_title_->setWordWrap(true);
  details_title_->setStyleSheet(
      "font-weight: 700; font-size: 12px; color: #0f172a;");
  details_path_ = new QLabel(details_pane_);
  details_path_->setWordWrap(true);
  details_path_->setStyleSheet("font-size: 10px; color: #0369a1;");
  details_caps_ = new QLabel(details_pane_);
  details_caps_->setWordWrap(true);
  details_caps_->setStyleSheet(
      "font-size: 10px; color: #334155; background: #e2e8f0; "
      "padding: 2px 4px; border-radius: 3px;");
  details_label_ = new QLabel(details_pane_);
  details_label_->setWordWrap(true);
  details_label_->setAlignment(Qt::AlignTop | Qt::AlignLeft);
  details_label_->setStyleSheet("color: #475569; font-size: 11px;");

  details_layout->addWidget(details_title_);
  details_layout->addWidget(details_path_);
  details_layout->addWidget(details_caps_);
  details_layout->addWidget(details_label_, 1);
  split->addWidget(details_pane_, 2);
  layout->addLayout(split, 1);

  PopulateCatalog();
  search_edit_->installEventFilter(this);
  list_->installEventFilter(this);

  connect(search_edit_, &QLineEdit::textChanged, this,
          &QuickInsertPopup::RefreshList);
  connect(tabs_, &QTabWidget::currentChanged, this,
          &QuickInsertPopup::RefreshList);
  connect(list_, &QListWidget::currentRowChanged, this, [this](int row) {
    if (row >= 0 && list_->item(row)) {
      QListWidgetItem* item = list_->item(row);
      details_title_->setText(item->data(Qt::UserRole + 3).toString());
      details_path_->setText(item->data(Qt::UserRole + 4).toString());
      const QString caps = item->data(Qt::UserRole + 5).toString();
      details_caps_->setVisible(!caps.isEmpty());
      details_caps_->setText(caps);
      details_label_->setText(item->data(Qt::UserRole + 2).toString());
    }
  });
  connect(list_, &QListWidget::itemDoubleClicked, this,
          [this](QListWidgetItem*) { AcceptCurrent(); });
  hide();
}

void QuickInsertPopup::PopulateCatalog() {
  catalog_.clear();
  for (const canvas::core::BlockDescriptor& desc :
       canvas::core::BlockRegistry::Default().All()) {
    QuickInsertChoice c;
    c.is_action = false;
    c.id = QString::fromUtf8(desc.type_id.data(),
                           static_cast<int>(desc.type_id.size()));
    c.title = QString::fromUtf8(desc.display_name.data(),
                                static_cast<int>(desc.display_name.size()));
    c.category = QString::fromUtf8(desc.category.data(),
                                   static_cast<int>(desc.category.size()));
    c.library_path =
        QString::fromUtf8(desc.library_path.data(),
                          static_cast<int>(desc.library_path.size()));
    const QString description =
        QString::fromUtf8(desc.description.data(),
                          static_cast<int>(desc.description.size()));
    c.capabilities =
        QString("%1 in / %2 out%3")
            .arg(desc.default_left_pins)
            .arg(desc.default_right_pins)
            .arg(desc.supports_inline_value ? QStringLiteral("  |  Inline")
                                            : QString());
    c.details = description;
    c.block_template = MakeTemplateFromDescriptor(desc);
    catalog_.push_back(std::move(c));
  }

  auto add_action = [&](const QString& id, const QString& title,
                        const QString& details) {
    QuickInsertChoice c;
    c.is_action = true;
    c.id = id;
    c.title = title;
    c.category = QStringLiteral("Action");
    c.library_path = QStringLiteral("Canvas / Actions");
    c.capabilities = QStringLiteral("Action");
    c.details = details;
    catalog_.push_back(std::move(c));
  };
  add_action(QStringLiteral("create_annotation"),
             QStringLiteral("Create Annotation"),
             QStringLiteral("Insert a text annotation at the cursor location."));
  add_action(QStringLiteral("create_markup"),
             QStringLiteral("Create Markup Annotation"),
             QStringLiteral("Insert a light-blue markup note."));
  add_action(QStringLiteral("create_area"), QStringLiteral("Create Area"),
             QStringLiteral("Create a background Area container."));
  add_action(QStringLiteral("arrange_system"),
             QStringLiteral("Re-route All Lines (Ctrl+Shift+A)"),
             QStringLiteral("Auto-route and tidy all diagram connections."));
  add_action(QStringLiteral("fit_to_view"),
             QStringLiteral("Fit Diagram to Window (Space)"),
             QStringLiteral("Zoom to fit all blocks in the current view."));
}

void QuickInsertPopup::OpenAt(const QPoint& pos, const QRect& host_bounds,
                              bool contextual_dangling,
                              bool dangling_expects_sink, int initial_tab,
                              bool prefer_annotation_first) {
  contextual_dangling_ = contextual_dangling;
  dangling_expects_sink_ = dangling_expects_sink;
  prefer_annotation_first_ = prefer_annotation_first;
  tabs_->setCurrentIndex(std::clamp(initial_tab, 0, 1));
  last_ctrl_period_ms_ = QDateTime::currentMSecsSinceEpoch();
  search_edit_->clear();
  RefreshList();
  const int x = std::clamp(pos.x(), 8, std::max(8, host_bounds.width() - width() - 8));
  const int y = std::clamp(pos.y(), 8, std::max(8, host_bounds.height() - height() - 8));
  move(x, y);
  show();
  raise();
  search_edit_->setFocus(Qt::PopupFocusReason);
}

void QuickInsertPopup::RefreshList() {
  list_->clear();
  const QString query = search_edit_->text().trimmed().toLower();
  const bool actions_only = tabs_->currentIndex() == 1;
  auto append_choice_item = [&](int idx, bool use_plain_title) {
    const QuickInsertChoice& c = catalog_[static_cast<std::size_t>(idx)];
    auto* item = new QListWidgetItem(
        (c.is_action || use_plain_title)
            ? c.title
            : QString("%1   [%2]").arg(c.title, c.category));
    item->setData(Qt::UserRole, idx);
    item->setData(Qt::UserRole + 2, c.details);
    item->setData(Qt::UserRole + 3, c.title);
    item->setData(Qt::UserRole + 4, c.library_path);
    item->setData(Qt::UserRole + 5, c.capabilities);
    if (!c.is_action) {
      if (const auto* desc = canvas::core::BlockRegistry::Default().FindByTypeId(
              c.block_template.type_id.toStdString())) {
        item->setIcon(QIcon(QPixmap::fromImage(
            canvas::render::RenderBlockDescriptorIconImage(*desc, 34, 22, 2.0))));
      }
    }
    list_->addItem(item);
  };

  int create_annotation_idx = -1;
  for (int i = 0; i < static_cast<int>(catalog_.size()); ++i) {
    if (catalog_[static_cast<std::size_t>(i)].id ==
        QStringLiteral("create_annotation")) {
      create_annotation_idx = i;
      break;
    }
  }

  const bool prepend_annot = !actions_only && query.isEmpty() &&
                             !contextual_dangling_ &&
                             prefer_annotation_first_ &&
                             create_annotation_idx >= 0;
  if (prepend_annot) {
    append_choice_item(create_annotation_idx, true);
  }

  for (int i = 0; i < static_cast<int>(catalog_.size()); ++i) {
    const QuickInsertChoice& c = catalog_[static_cast<std::size_t>(i)];
    if (c.is_action != actions_only &&
        !(query.contains(QStringLiteral("annot")) &&
          c.id == QStringLiteral("create_annotation"))) {
      continue;
    }
    if (contextual_dangling_ && !c.is_action) {
      if (dangling_expects_sink_ && c.block_template.left_pins == 0) {
        continue;
      }
      if (!dangling_expects_sink_ && c.block_template.right_pins == 0) {
        continue;
      }
    }
    if (!query.isEmpty() && !c.title.toLower().contains(query) &&
        !c.category.toLower().contains(query) &&
        !c.library_path.toLower().contains(query) &&
        !c.details.toLower().contains(query)) {
      continue;
    }
    append_choice_item(i, false);
  }
  if (!actions_only && query.isEmpty() && !prepend_annot &&
      create_annotation_idx >= 0) {
    // Also surface Create Annotation at bottom of Blocks list.
    append_choice_item(create_annotation_idx, true);
  }
  if (list_->count() > 0) {
    list_->setCurrentRow(0);
  } else {
    details_title_->setText(
        (actions_only || query.isEmpty())
            ? QStringLiteral("No Match")
            : search_edit_->text().trimmed());
    details_path_->setText(QStringLiteral("Quick Insert"));
    details_caps_->setVisible(false);
    details_label_->setText(
        (actions_only || query.isEmpty())
            ? QStringLiteral("No matching items.")
            : QString("Press Enter to create block \"%1\".")
                  .arg(search_edit_->text()));
  }
}

void QuickInsertPopup::AcceptCurrent() {
  QListWidgetItem* item = list_->currentItem();
  if (item) {
    const int idx = item->data(Qt::UserRole).toInt();
    if (idx >= 0 && idx < static_cast<int>(catalog_.size())) {
      const QuickInsertChoice choice = catalog_[static_cast<std::size_t>(idx)];
      hide();
      if (choice.is_action) {
        emit ActionChosen(choice.id);
      } else {
        emit BlockChosen(choice.block_template);
      }
      return;
    }
  }
  const QString raw = search_edit_->text().trimmed();
  hide();
  if (raw.isEmpty() || tabs_->currentIndex() == 1) {
    emit Cancelled();
    return;
  }
  BlockTemplate custom;
  custom.name = raw;
  custom.block_name = raw;
  custom.width = 80.0;
  custom.height = 48.0;
  custom.left_pins = 1;
  custom.right_pins = 1;
  custom.shape = BlockShape::kStandardRect;
  emit BlockChosen(custom);
}

bool QuickInsertPopup::eventFilter(QObject* watched, QEvent* event) {
  if ((watched == search_edit_ || watched == list_) &&
      event->type() == QEvent::KeyPress) {
    auto* key = static_cast<QKeyEvent*>(event);
    if ((key->modifiers() & Qt::ControlModifier) &&
        key->key() == Qt::Key_Period) {
      const qint64 now = QDateTime::currentMSecsSinceEpoch();
      if (now - last_ctrl_period_ms_ <= 450) {
        tabs_->setCurrentIndex(0);
      } else {
        tabs_->setCurrentIndex((tabs_->currentIndex() + 1) % 2);
      }
      last_ctrl_period_ms_ = now;
      return true;
    }
    if (key->key() == Qt::Key_Escape) {
      hide();
      emit Cancelled();
      return true;
    }
    if (key->key() == Qt::Key_Return || key->key() == Qt::Key_Enter) {
      AcceptCurrent();
      return true;
    }
    if (key->key() == Qt::Key_Down && watched == search_edit_ &&
        list_->count() > 0) {
      const int next = std::min(list_->count() - 1, list_->currentRow() + 1);
      list_->setCurrentRow(next);
      return true;
    }
    if (key->key() == Qt::Key_Up && watched == search_edit_ &&
        list_->count() > 0) {
      const int prev = std::max(0, list_->currentRow() - 1);
      list_->setCurrentRow(prev);
      return true;
    }
    if (key->key() == Qt::Key_Tab) {
      tabs_->setCurrentIndex((tabs_->currentIndex() + 1) % 2);
      return true;
    }
  }
  return QFrame::eventFilter(watched, event);
}

// ======================== HintsPanelWidget ========================

HintsPanelWidget::HintsPanelWidget(QWidget* parent) : QFrame(parent) {
  setObjectName(QStringLiteral("HintsPanelWidget"));
  setStyleSheet(
      "QFrame#HintsPanelWidget { background: rgba(255,255,255,242); border: "
      "1px solid #cbd5e1; border-radius: 6px; }"
      "QLabel#hintsTitle { font-size: 11px; font-weight: 600; color: #1e293b; }"
      "QLabel#hintsBody { font-size: 11px; color: #475569; }"
      "QToolButton { border: none; border-radius: 3px; font-size: 11px; "
      "color: #334155; padding: 2px 5px; }"
      "QToolButton:hover { background: #e2e8f0; }");

  auto* root = new QVBoxLayout(this);
  root->setContentsMargins(8, 6, 8, 6);
  root->setSpacing(4);

  auto* header = new QHBoxLayout();
  header->setContentsMargins(0, 0, 0, 0);
  header->setSpacing(4);
  title_label_ = new QLabel(this);
  title_label_->setObjectName(QStringLiteral("hintsTitle"));
  help_btn_ = new QToolButton(this);
  help_btn_->setText(QStringLiteral("F1"));
  help_btn_->setToolTip(
      QStringLiteral("Open complete shortcuts reference (F1 / Ctrl+Shift+?)"));
  toggle_btn_ = new QToolButton(this);
  toggle_btn_->setText(QStringLiteral("?"));
  toggle_btn_->setToolTip(QStringLiteral("Toggle Hints Panel (?)"));
  header->addWidget(title_label_, 1);
  header->addWidget(help_btn_);
  header->addWidget(toggle_btn_);
  root->addLayout(header);

  body_host_ = new QWidget(this);
  auto* body_layout = new QVBoxLayout(body_host_);
  body_layout->setContentsMargins(0, 2, 0, 0);
  body_label_ = new QLabel(body_host_);
  body_label_->setObjectName(QStringLiteral("hintsBody"));
  body_label_->setStyleSheet(QStringLiteral("font-family: Consolas, monospace;"));
  body_layout->addWidget(body_label_);
  root->addWidget(body_host_);

  connect(toggle_btn_, &QToolButton::clicked, this,
          &HintsPanelWidget::ToggleCollapsed);
  connect(help_btn_, &QToolButton::clicked, this,
          &HintsPanelWidget::ShortcutsHelpRequested);

  LoadPersistedCollapse();
  UpdateContent();
}

void HintsPanelWidget::SetMode(HintsMode mode) {
  if (mode_ == mode) {
    return;
  }
  mode_ = mode;
  const int key = static_cast<int>(mode_);
  const auto it = collapse_cache_.find(key);
  if (it != collapse_cache_.end()) {
    collapsed_ = it->second;
  } else {
    LoadPersistedCollapse();
  }
  UpdateContent();
}

void HintsPanelWidget::ToggleCollapsed() {
  collapsed_ = !collapsed_;
  collapse_cache_[static_cast<int>(mode_)] = collapsed_;
  SavePersistedCollapse();
  UpdateContent();
}

void HintsPanelWidget::LoadPersistedCollapse() {
  auto settings = canvas::core::ConfigService::CreateSettings();
  collapsed_ = settings->value(ModeSettingsKey(mode_), false).toBool();
  collapse_cache_[static_cast<int>(mode_)] = collapsed_;
}

void HintsPanelWidget::SavePersistedCollapse() {
  auto settings = canvas::core::ConfigService::CreateSettings();
  settings->setValue(ModeSettingsKey(mode_), collapsed_);
}

void HintsPanelWidget::UpdateContent() {
  title_label_->setText(collapsed_ ? QStringLiteral("")
                                   : ModeTitle(mode_));
  title_label_->setVisible(!collapsed_);
  help_btn_->setVisible(!collapsed_);
  body_host_->setVisible(!collapsed_);
  body_label_->setText(ModeHintsText(mode_));
  adjustSize();
}

// ======================== EditorPaletteWidget ========================

EditorPaletteWidget::EditorPaletteWidget(QWidget* parent) : QFrame(parent) {
  setObjectName(QStringLiteral("EditorPaletteWidget"));
  setStyleSheet(
      "QFrame#EditorPaletteWidget { background: rgba(255,255,255,244); "
      "border: 1px solid #cbd5e1; border-radius: 6px; }"
      "QToolButton { border: none; border-radius: 4px; width: 28px; height: "
      "26px; font-size: 13px; color: #334155; }"
      "QToolButton:hover { background: #e2e8f0; }"
      "QToolButton:checked { background: #dbeafe; color: #0072bd; border: 1px "
      "solid #93c5fd; }");

  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(4, 5, 4, 5);
  layout->setSpacing(3);

  auto make_btn = [&](const QString& text, const QString& tip,
                      bool checkable) {
    auto* btn = new QToolButton(this);
    btn->setText(text);
    btn->setToolTip(tip);
    btn->setCheckable(checkable);
    layout->addWidget(btn);
    return btn;
  };
  ptr_btn_ = make_btn(QStringLiteral("Ptr"), QStringLiteral("Pointer / Select"), true);
  zoom_btn_ =
      make_btn(QStringLiteral("Zm"), QStringLiteral("Zoom (drag region)"), true);
  note_btn_ = make_btn(QStringLiteral("A"), QStringLiteral("Create Annotation"), true);
  image_btn_ = make_btn(QStringLiteral("Img"), QStringLiteral("Insert Image"), false);
  area_btn_ = make_btn(QStringLiteral("Area"), QStringLiteral("Create Area"), true);
  viewmark_btn_ =
      make_btn(QStringLiteral("VM"), QStringLiteral("Viewmarks (Personal / Model)"), false);

  ptr_btn_->setChecked(true);
  zoom_btn_->installEventFilter(this);

  connect(ptr_btn_, &QToolButton::clicked, this, [this]() {
    SetActiveTool(PaletteTool::kPointer);
    emit ToolSelected(PaletteTool::kPointer);
  });
  connect(zoom_btn_, &QToolButton::clicked, this, [this]() {
    SetActiveTool(PaletteTool::kZoom);
    emit ToolSelected(PaletteTool::kZoom);
  });
  connect(note_btn_, &QToolButton::clicked, this, [this]() {
    SetActiveTool(PaletteTool::kAnnotation);
    emit ToolSelected(PaletteTool::kAnnotation);
  });
  connect(area_btn_, &QToolButton::clicked, this, [this]() {
    SetActiveTool(PaletteTool::kArea);
    emit ToolSelected(PaletteTool::kArea);
  });
  connect(image_btn_, &QToolButton::clicked, this,
          &EditorPaletteWidget::CreateImageRequested);
  connect(viewmark_btn_, &QToolButton::clicked, this, [this]() {
    emit ViewmarksMenuRequested(
        viewmark_btn_->mapToGlobal(QPoint(viewmark_btn_->width() + 4, 0)));
  });
  adjustSize();
}

void EditorPaletteWidget::SetActiveTool(PaletteTool tool) {
  active_tool_ = tool;
  ptr_btn_->setChecked(tool == PaletteTool::kPointer);
  zoom_btn_->setChecked(tool == PaletteTool::kZoom);
  note_btn_->setChecked(tool == PaletteTool::kAnnotation);
  area_btn_->setChecked(tool == PaletteTool::kArea);
}

bool EditorPaletteWidget::eventFilter(QObject* watched, QEvent* event) {
  if (watched == zoom_btn_) {
    if (event->type() == QEvent::MouseButtonPress) {
      const auto* me = static_cast<const QMouseEvent*>(event);
      if (me->button() == Qt::LeftButton) {
        zoom_drag_armed_ = true;
        zoom_drag_press_pos_ = me->pos();
      }
    } else if (event->type() == QEvent::MouseMove && zoom_drag_armed_) {
      const auto* me = static_cast<const QMouseEvent*>(event);
      if ((me->pos() - zoom_drag_press_pos_).manhattanLength() >=
          QApplication::startDragDistance()) {
        zoom_drag_armed_ = false;
        auto* drag = new QDrag(zoom_btn_);
        auto* mime = new QMimeData();
        mime->setData(QByteArrayLiteral("application/x-localroute-zoom-tool"),
                      QByteArrayLiteral("zoom"));
        drag->setMimeData(mime);
        drag->exec(Qt::CopyAction);
        return true;
      }
    } else if (event->type() == QEvent::MouseButtonRelease) {
      zoom_drag_armed_ = false;
    }
  }
  return QFrame::eventFilter(watched, event);
}

// ======================== TraceNavBarWidget ========================

TraceNavBarWidget::TraceNavBarWidget(QWidget* parent) : QFrame(parent) {
  setObjectName(QStringLiteral("TraceNavBarWidget"));
  setStyleSheet(
      "QFrame#TraceNavBarWidget { background: #1e293b; border: 1px solid "
      "#475569; border-radius: 6px; }"
      "QLabel { color: #f8fafc; font-size: 12px; }"
      "QToolButton { background: #334155; color: #f8fafc; border: 1px solid "
      "#475569; border-radius: 4px; padding: 3px 8px; font-size: 11px; }"
      "QToolButton:hover { background: #475569; }");

  auto* layout = new QHBoxLayout(this);
  layout->setContentsMargins(10, 5, 10, 5);
  layout->setSpacing(6);

  info_label_ = new QLabel(QStringLiteral("Tracing Signal"), this);
  auto* back_btn = new QToolButton(this);
  back_btn->setText(QStringLiteral("◀ Step (Left)"));
  auto* fwd_btn = new QToolButton(this);
  fwd_btn->setText(QStringLiteral("Step (Right) ▶"));
  prev_cand_btn_ = new QToolButton(this);
  prev_cand_btn_->setText(QStringLiteral("▲"));
  cand_label_ = new QLabel(QStringLiteral("1/1"), this);
  next_cand_btn_ = new QToolButton(this);
  next_cand_btn_->setText(QStringLiteral("▼"));
  auto* val_btn = new QToolButton(this);
  val_btn->setText(QStringLiteral("Value (L)"));
  auto* clear_btn = new QToolButton(this);
  clear_btn->setText(QStringLiteral("Clear (Ctrl+Shift+H)"));

  layout->addWidget(info_label_);
  layout->addWidget(back_btn);
  layout->addWidget(fwd_btn);
  layout->addWidget(prev_cand_btn_);
  layout->addWidget(cand_label_);
  layout->addWidget(next_cand_btn_);
  layout->addWidget(val_btn);
  layout->addWidget(clear_btn);

  connect(back_btn, &QToolButton::clicked, this,
          &TraceNavBarWidget::StepBackwardRequested);
  connect(fwd_btn, &QToolButton::clicked, this,
          &TraceNavBarWidget::StepForwardRequested);
  connect(prev_cand_btn_, &QToolButton::clicked, this,
          &TraceNavBarWidget::PrevCandidateRequested);
  connect(next_cand_btn_, &QToolButton::clicked, this,
          &TraceNavBarWidget::NextCandidateRequested);
  connect(val_btn, &QToolButton::clicked, this,
          &TraceNavBarWidget::TogglePortValueRequested);
  connect(clear_btn, &QToolButton::clicked, this,
          &TraceNavBarWidget::ClearTraceRequested);
  hide();
}

void TraceNavBarWidget::SetInfo(const QString& info_text, int candidate_idx,
                                int candidate_count) {
  info_label_->setText(info_text);
  const bool multi = candidate_count > 1;
  prev_cand_btn_->setVisible(multi);
  cand_label_->setVisible(multi);
  next_cand_btn_->setVisible(multi);
  if (multi) {
    cand_label_->setText(
        QString("%1/%2").arg(candidate_idx + 1).arg(candidate_count));
  }
  adjustSize();
}

// ======================== FloatingActionBarWidget ========================

FloatingActionBarWidget::FloatingActionBarWidget(QWidget* parent)
    : QFrame(parent) {
  setObjectName(QStringLiteral("FloatingActionBar"));
  setStyleSheet(
      "QFrame#FloatingActionBar { background: rgba(255,255,255,248); border: "
      "1px solid #94a3b8; border-radius: 5px; }"
      "QToolButton { border: none; border-radius: 3px; padding: 3px 6px; "
      "font-size: 11px; color: #1e293b; }"
      "QToolButton:hover { background: #e0f2fe; color: #0072bd; }");

  auto* layout = new QHBoxLayout(this);
  layout->setContentsMargins(3, 2, 3, 2);
  layout->setSpacing(2);

  ellipsis_btn_ = new QToolButton(this);
  ellipsis_btn_->setText(QStringLiteral("⋯"));
  layout->addWidget(ellipsis_btn_);

  buttons_host_ = new QWidget(this);
  auto* btns_layout = new QHBoxLayout(buttons_host_);
  btns_layout->setContentsMargins(0, 0, 0, 0);
  btns_layout->setSpacing(2);
  layout->addWidget(buttons_host_);
  buttons_host_->hide();

  expand_timer_ = new QTimer(this);
  expand_timer_->setSingleShot(true);
  connect(expand_timer_, &QTimer::timeout, this, [this]() {
    if (!expanded_) {
      expanded_ = true;
      buttons_host_->setVisible(true);
      adjustSize();
      emit ExpandedChanged(true);
    }
  });
  exit_timer_ = new QTimer(this);
  exit_timer_->setSingleShot(true);
  connect(exit_timer_, &QTimer::timeout, this, [this]() {
    if (expanded_) {
      expanded_ = false;
      buttons_host_->setVisible(false);
      adjustSize();
      emit ExpandedChanged(false);
    }
  });
  connect(ellipsis_btn_, &QToolButton::clicked, this, [this]() {
    CancelTimers();
    expanded_ = !expanded_;
    buttons_host_->setVisible(expanded_);
    adjustSize();
    emit ExpandedChanged(expanded_);
  });
  hide();
}

void FloatingActionBarWidget::Configure(TargetKind kind, bool expanded,
                                        bool is_commented, bool is_name_shown,
                                        bool is_bus_element, bool bus_compact,
                                        bool is_logged) {
  kind_ = kind;
  expanded_ = expanded;
  auto* layout = qobject_cast<QHBoxLayout*>(buttons_host_->layout());
  for (QToolButton* b : action_buttons_) {
    if (layout) layout->removeWidget(b);
    b->hide();
    b->deleteLater();
  }
  action_buttons_.clear();
  auto add_btn = [&](const QString& label, const QString& tip,
                     const QString& id) {
    auto* btn = new QToolButton(buttons_host_);
    btn->setText(label);
    btn->setToolTip(tip);
    connect(btn, &QToolButton::clicked, this, [this, btn, id]() {
      emit ActionTriggered(
          id, btn->mapToGlobal(QPoint(0, btn->height() + 2)));
    });
    layout->addWidget(btn);
    action_buttons_.push_back(btn);
  };

  if (kind == TargetKind::kSingleBlock) {
    add_btn(is_commented ? QStringLiteral("Uncomment")
                         : QStringLiteral("/* */"),
            QStringLiteral("Comment Out / Uncomment (Ctrl+Shift+X)"),
            QStringLiteral("comment_out"));
    add_btn(QStringLiteral("Route"), QStringLiteral("Auto-route connected lines"),
            QStringLiteral("auto_route"));
    add_btn(is_name_shown ? QStringLiteral("Hide Name")
                          : QStringLiteral("Show Name"),
            QStringLiteral("Show / Hide Block Name"),
            QStringLiteral("toggle_name"));
    add_btn(QStringLiteral("Paint"),
            QStringLiteral("Copy Formatting (Format Painter)"),
            QStringLiteral("copy_format"));
    add_btn(QStringLiteral("Related"),
            QStringLiteral("Highlight Related Blocks"),
            QStringLiteral("related_blocks"));
    if (is_bus_element) {
      add_btn(bus_compact ? QStringLiteral("Expand")
                          : QStringLiteral("Compact"),
              QStringLiteral("Toggle Compact / Expanded Bus Notation"),
              QStringLiteral("toggle_bus_notation"));
    }
  } else if (kind == TargetKind::kMultiSelect) {
    add_btn(QStringLiteral("Subsys"),
            QStringLiteral("Create Subsystem (Ctrl+G)"),
            QStringLiteral("create_subsystem"));
    add_btn(QStringLiteral("Area"), QStringLiteral("Create Area"),
            QStringLiteral("create_area"));
    add_btn(QStringLiteral("Bus"), QStringLiteral("Create Bus"),
            QStringLiteral("create_bus"));
    add_btn(QStringLiteral("Align ▾"),
            QStringLiteral("Align / Distribute / Match Size"),
            QStringLiteral("align_menu"));
    add_btn(QStringLiteral("Route"), QStringLiteral("Auto-route Lines"),
            QStringLiteral("auto_route"));
  } else if (kind == TargetKind::kSignalLine) {
    add_btn(QStringLiteral("◀ Src"),
            QStringLiteral("Highlight Signal to Source"),
            QStringLiteral("trace_source"));
    add_btn(QStringLiteral("Dst ▶"),
            QStringLiteral("Highlight Signal to Destination"),
            QStringLiteral("trace_dest"));
    add_btn(QStringLiteral("Route"), QStringLiteral("Auto-route Line"),
            QStringLiteral("auto_route"));
    add_btn(QStringLiteral("Goto/From"),
            QStringLiteral("Convert to Goto & From"),
            QStringLiteral("convert_goto_from"));
    add_btn(is_logged ? QStringLiteral("Unlog") : QStringLiteral("Log"),
            QStringLiteral("Toggle Signal Logging"),
            QStringLiteral("toggle_log"));
  } else if (kind == TargetKind::kEmptyMarquee) {
    add_btn(QStringLiteral("Area"),
            QStringLiteral("Create Area from Marquee"),
            QStringLiteral("create_area_from_marquee"));
    add_btn(QStringLiteral("Subsys"),
            QStringLiteral("Create Subsystem inside Marquee"),
            QStringLiteral("create_subsystem_from_marquee"));
  }

  buttons_host_->setVisible(expanded_ && kind != TargetKind::kNone);
  ellipsis_btn_->setVisible(kind != TargetKind::kNone);
  adjustSize();
}

void FloatingActionBarWidget::TriggerExpand(int delay_ms) {
  exit_timer_->stop();
  if (!expanded_ && !expand_timer_->isActive()) {
    expand_timer_->start(delay_ms);
  }
}

void FloatingActionBarWidget::TriggerCollapse(int grace_ms) {
  expand_timer_->stop();
  if (expanded_ && !exit_timer_->isActive()) {
    exit_timer_->start(grace_ms);
  }
}

void FloatingActionBarWidget::CancelTimers() {
  expand_timer_->stop();
  exit_timer_->stop();
}

void FloatingActionBarWidget::enterEvent(QEvent* event) {
  TriggerExpand(ThemeTokens::kActionBarExpandDelayMs);
  QFrame::enterEvent(event);
}

void FloatingActionBarWidget::leaveEvent(QEvent* event) {
  TriggerCollapse(ThemeTokens::kActionBarExitGraceMs);
  QFrame::leaveEvent(event);
}

// ======================== EditTimeCardPopup ========================

EditTimeCardPopup::EditTimeCardPopup(QWidget* parent) : QFrame(parent) {
  setObjectName(QStringLiteral("EditTimeCardPopup"));
  setStyleSheet(
      "QFrame#EditTimeCardPopup { background: #ffffff; border: 1px solid "
      "#cbd5e1; border-radius: 6px; }"
      "QPushButton { padding: 3px 10px; border: 1px solid #cbd5e1; "
      "border-radius: 4px; background: #f8fafc; font-size: 11px; }"
      "QPushButton:hover { background: #e2e8f0; }");
  setFixedWidth(260);
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(10, 8, 10, 8);
  layout->setSpacing(6);

  badge_label_ = new QLabel(this);
  badge_label_->setStyleSheet(QStringLiteral("font-weight: 700; font-size: 12px;"));
  message_label_ = new QLabel(this);
  message_label_->setWordWrap(true);
  message_label_->setStyleSheet(QStringLiteral("font-size: 11px; color: #334155;"));

  auto* btns = new QHBoxLayout();
  auto* fix_btn = new QPushButton(QStringLiteral("Fix"), this);
  auto* suppress_btn = new QPushButton(QStringLiteral("Suppress"), this);
  auto* help_btn = new QPushButton(QStringLiteral("?"), this);
  help_btn->setFixedWidth(28);
  auto* close_btn = new QPushButton(QStringLiteral("×"), this);
  close_btn->setFixedWidth(26);
  btns->addWidget(fix_btn);
  btns->addWidget(suppress_btn);
  btns->addWidget(help_btn);
  btns->addStretch(1);
  btns->addWidget(close_btn);

  layout->addWidget(badge_label_);
  layout->addWidget(message_label_);
  layout->addLayout(btns);

  connect(fix_btn, &QPushButton::clicked, this, [this]() {
    hide();
    emit FixRequested(block_id_);
  });
  connect(suppress_btn, &QPushButton::clicked, this, [this]() {
    hide();
    emit SuppressRequested(block_id_);
  });
  connect(help_btn, &QPushButton::clicked, this, [this]() {
    emit HelpRequested(badge_label_->text());
  });
  connect(close_btn, &QPushButton::clicked, this, &QWidget::hide);
  hide();
}

void EditTimeCardPopup::ShowForBlock(localroute::Id block_id, bool is_error,
                                     const QString& title,
                                     const QString& message, const QPoint& pos,
                                     const QRect& host_bounds) {
  block_id_ = block_id;
  badge_label_->setText(title);
  badge_label_->setStyleSheet(is_error
                                  ? QStringLiteral("font-weight:700;color:#d93025;")
                                  : QStringLiteral("font-weight:700;color:#d97706;"));
  message_label_->setText(message);
  adjustSize();
  const int x = std::clamp(pos.x(), 8, std::max(8, host_bounds.width() - width() - 8));
  const int y = std::clamp(pos.y(), 8, std::max(8, host_bounds.height() - height() - 8));
  move(x, y);
  show();
  raise();
}

// ======================== ShortcutsHelpDialog ========================

ShortcutsHelpDialog::ShortcutsHelpDialog(QWidget* parent) : QDialog(parent) {
  setWindowTitle(QStringLiteral("Canvas Keyboard & Mouse Reference"));
  resize(680, 520);
  auto* layout = new QVBoxLayout(this);
  auto* table = new QTableWidget(this);
  table->setColumnCount(3);
  table->setHorizontalHeaderLabels(
      {QStringLiteral("Category"), QStringLiteral("Action"),
       QStringLiteral("Shortcut / Gesture")});
  table->horizontalHeader()->setStretchLastSection(true);
  table->setEditTriggers(QAbstractItemView::NoEditTriggers);

  const std::vector<std::array<QString, 3>> rows = {
      {"Navigation", "Fit diagram to window", "Space (short press)"},
      {"Navigation", "Fit selection", "Space + F"},
      {"Navigation", "Miniature Map", "Space (hold >= 250 ms, demo shortcut)"},
      {"Navigation", "Pan canvas", "Middle Drag / Space + Left Drag"},
      {"Navigation", "Zoom 100%", "Alt+1 / Ctrl+0 / Space+0"},
      {"Navigation", "Step zoom", "Ctrl+= / Ctrl+- / Space++ / Space+-"},
      {"Navigation", "Hierarchy Enter / Parent", "Double-Click or Enter / Esc"},
      {"Navigation", "New Tab / New Window", "Ctrl+Double-Click / Shift+Double-Click"},
      {"Navigation", "View History / Look Under Mask", "Ctrl+[ / Ctrl+] / Ctrl+U"},
      {"Selection", "Select All / Deselect All", "Ctrl+A / Ctrl+Alt+A"},
      {"Selection", "Toggle Movement / Selection Mode", "M (Space/Enter toggles in Selection)"},
      {"Blocks", "Disconnect & move / Axis lock", "Shift+Drag (press) / Drag then Shift"},
      {"Blocks", "Clone block(s)", "Ctrl+Drag / Right-Drag"},
      {"Blocks", "Rotate CW / CCW / Flip", "Ctrl+R / Ctrl+Shift+R / Ctrl+I"},
      {"Blocks", "Comment Out / Through", "Ctrl+Shift+X / Ctrl+Shift+Y"},
      {"Blocks", "Corner Resize (Ratio / Center)", "Drag Corner + Shift / Ctrl"},
      {"Wiring", "4 Branch Gestures", "Ctrl+Drag / Right-Drag / Input->Wire / Sel+Ctrl+Click"},
      {"Wiring", "Auto-connect / Bypass Snap", "Ctrl+Click target / Alt (drag)"},
      {"Wiring", "Preserve Alignment toggle", "Hold Space while moving >=3-port block"},
      {"Editing", "Quick Insert (Actions / Blocks)", "Ctrl+. / 2x Ctrl+. or Dbl-Click / F2 / Alt+Enter"},
      {"Editing", "Create Subsystem / Re-route All", "Ctrl+G / Ctrl+Shift+A"},
      {"Help", "Toggle Hints Panel / Shortcuts Help", "? / F1 or Ctrl+Shift+?"},
      {"Trace/Debug", "Clear Highlighting / Step", "Ctrl+Shift+H / F10, F11"},
  };
  table->setRowCount(static_cast<int>(rows.size()));
  for (int i = 0; i < static_cast<int>(rows.size()); ++i) {
    for (int c = 0; c < 3; ++c) {
      table->setItem(i, c, new QTableWidgetItem(rows[static_cast<std::size_t>(i)][static_cast<std::size_t>(c)]));
    }
  }
  table->resizeColumnsToContents();
  layout->addWidget(table);
}

// ======================== BreakpointsListDialog ========================

BreakpointsListDialog::BreakpointsListDialog(QWidget* parent)
    : QDialog(parent) {
  setWindowTitle(QStringLiteral("Signal Breakpoints List"));
  resize(360, 260);
  auto* layout = new QVBoxLayout(this);
  list_ = new QListWidget(this);
  layout->addWidget(list_);

  auto* row = new QHBoxLayout();
  auto* toggle_btn = new QPushButton(QStringLiteral("Toggle Enable"), this);
  auto* step_over_btn = new QPushButton(QStringLiteral("Step Over (F10)"), this);
  auto* step_in_btn = new QPushButton(QStringLiteral("Step In (F11)"), this);
  row->addWidget(toggle_btn);
  row->addWidget(step_over_btn);
  row->addWidget(step_in_btn);
  layout->addLayout(row);

  connect(list_, &QListWidget::itemClicked, this, [this](QListWidgetItem* it) {
    emit SignalHighlighted(
        static_cast<localroute::Id>(it->data(Qt::UserRole).toULongLong()));
  });
  connect(toggle_btn, &QPushButton::clicked, this, [this]() {
    if (QListWidgetItem* it = list_->currentItem()) {
      const localroute::Id cid =
          static_cast<localroute::Id>(it->data(Qt::UserRole).toULongLong());
      const auto st =
          static_cast<BreakpointState>(it->data(Qt::UserRole + 1).toInt());
      const BreakpointState next = st == BreakpointState::kEnabled
                                       ? BreakpointState::kDisabled
                                       : BreakpointState::kEnabled;
      emit BreakpointStateChanged(cid, next);
    }
  });
  connect(step_over_btn, &QPushButton::clicked, this,
          [this]() { emit StepDebugRequested(0); });
  connect(step_in_btn, &QPushButton::clicked, this,
          [this]() { emit StepDebugRequested(1); });
}

void BreakpointsListDialog::Populate(const std::vector<Entry>& entries) {
  list_->clear();
  for (const Entry& e : entries) {
    QString tag = QStringLiteral("[Enabled]");
    if (e.state == BreakpointState::kDisabled) tag = QStringLiteral("[Disabled]");
    if (e.state == BreakpointState::kInvalid) tag = QStringLiteral("[Invalid]");
    if (e.hit) tag += QStringLiteral("  ▶ HIT");
    auto* item = new QListWidgetItem(QString("%1  %2").arg(tag, e.label));
    item->setData(Qt::UserRole, static_cast<qulonglong>(e.conn_id));
    item->setData(Qt::UserRole + 1, static_cast<int>(e.state));
    list_->addItem(item);
  }
}

// ======================== PortValuePopover ========================

PortValuePopover::PortValuePopover(QWidget* parent) : QFrame(parent) {
  setObjectName(QStringLiteral("PortValuePopover"));
  setStyleSheet(
      "QFrame#PortValuePopover { background: #ffffff; border: 1px solid "
      "#64748b; border-radius: 6px; }"
      "QLineEdit { border: 1px solid #cbd5e1; border-radius: 3px; padding: "
      "2px 6px; font-size: 11px; }"
      "QCheckBox { font-size: 11px; color: #334155; }");
  setFixedSize(250, 210);
  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(8, 6, 8, 6);
  layout->setSpacing(4);

  auto* top = new QHBoxLayout();
  header_label_ = new QLabel(this);
  header_label_->setStyleSheet(QStringLiteral("font-weight: 600; font-size: 11px;"));
  auto* close_btn = new QToolButton(this);
  close_btn->setText(QStringLiteral("×"));
  top->addWidget(header_label_, 1);
  top->addWidget(close_btn);
  layout->addLayout(top);

  search_edit_ = new QLineEdit(this);
  search_edit_->setPlaceholderText(QStringLiteral("Filter bus elements..."));
  list_ = new QListWidget(this);
  only_selected_check_ = new QCheckBox(QStringLiteral("Show only selected"), this);
  layout->addWidget(search_edit_);
  layout->addWidget(list_, 1);
  layout->addWidget(only_selected_check_);

  connect(close_btn, &QToolButton::clicked, this, &QWidget::hide);
  connect(search_edit_, &QLineEdit::textChanged, this, [this](const QString& q) {
    RebuildLeafList(q, QString{});
  });
  connect(list_, &QListWidget::itemChanged, this, [this](QListWidgetItem* item) {
    if (updating_list_ || !item || leaves_.empty()) return;
    const std::string key = item->data(Qt::UserRole).toString().toStdString();
    if (key.empty()) return;
    if (item->checkState() == Qt::Checked) {
      selected_leaves_.insert(key);
    } else {
      selected_leaves_.erase(key);
    }
    EmitFilterChanged();
  });
  connect(only_selected_check_, &QCheckBox::toggled, this, [this](bool) {
    if (!updating_list_) {
      EmitFilterChanged();
    }
  });
  hide();
}

void PortValuePopover::RebuildLeafList(const QString& query,
                                       const QString& fallback_value) {
  updating_list_ = true;
  list_->clear();
  if (leaves_.empty()) {
    list_->addItem(fallback_value);
    updating_list_ = false;
    return;
  }
  const QString lower = query.trimmed().toLower();
  for (const auto& leaf : leaves_) {
    const QString k = QString::fromUtf8(leaf.first.c_str());
    const QString v = QString::fromUtf8(leaf.second.c_str());
    if (lower.isEmpty() || k.toLower().contains(lower)) {
      auto* item = new QListWidgetItem(QString("%1 : %2").arg(k, v), list_);
      item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
      item->setData(Qt::UserRole, k);
      item->setCheckState(selected_leaves_.count(leaf.first) ? Qt::Checked
                                                             : Qt::Unchecked);
    }
  }
  updating_list_ = false;
}

void PortValuePopover::EmitFilterChanged() {
  if (conn_id_ == 0 || leaves_.empty()) return;
  QStringList selected;
  for (const auto& leaf : leaves_) {
    if (selected_leaves_.count(leaf.first)) {
      selected.push_back(QString::fromUtf8(leaf.first.c_str()));
    }
  }
  emit BusLeafFilterChanged(conn_id_, selected, only_selected_check_->isChecked());
}

void PortValuePopover::ShowSignal(
    localroute::Id conn_id, const QString& title, const QString& value_text,
    const std::vector<std::pair<std::string, std::string>>& leaves,
    const QPoint& pos, const QRect& host_bounds,
    const std::unordered_set<std::string>& selected_leaves,
    bool only_selected) {
  conn_id_ = conn_id;
  leaves_ = leaves;
  selected_leaves_ = selected_leaves;
  header_label_->setText(title);
  {
    const QSignalBlocker b1(search_edit_);
    const QSignalBlocker b2(only_selected_check_);
    search_edit_->clear();
    only_selected_check_->setChecked(only_selected);
  }
  search_edit_->setVisible(!leaves.empty());
  only_selected_check_->setVisible(!leaves.empty());
  RebuildLeafList(QString{}, value_text);
  const int x =
      std::clamp(pos.x(), 8, std::max(8, host_bounds.width() - width() - 8));
  const int y =
      std::clamp(pos.y(), 8, std::max(8, host_bounds.height() - height() - 8));
  move(x, y);
  show();
  raise();
}

// ======================== ViewmarksGalleryWidget ========================

ViewmarksGalleryWidget::ViewmarksGalleryWidget(QWidget* parent)
    : QDialog(parent) {
  setWindowTitle(QStringLiteral("Viewmarks Gallery"));
  setObjectName(QStringLiteral("ViewmarksGalleryWidget"));
  resize(560, 380);

  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(10, 10, 10, 10);
  layout->setSpacing(8);

  tabs_ = new QTabWidget(this);
  auto make_list = [this]() {
    auto* lw = new QListWidget(tabs_);
    lw->setViewMode(QListView::IconMode);
    lw->setIconSize(QSize(140, 90));
    lw->setGridSize(QSize(164, 128));
    lw->setResizeMode(QListView::Adjust);
    lw->setMovement(QListView::Static);
    lw->setWordWrap(true);
    return lw;
  };
  personal_list_ = make_list();
  model_list_ = make_list();
  tabs_->addTab(personal_list_, QStringLiteral("Personal Viewmarks"));
  tabs_->addTab(model_list_, QStringLiteral("Model Viewmarks"));
  layout->addWidget(tabs_, 1);

  auto* btn_row = new QHBoxLayout();
  add_btn_ = new QPushButton(QStringLiteral("Add Current View"), this);
  jump_btn_ = new QPushButton(QStringLiteral("Go To"), this);
  rename_btn_ = new QPushButton(QStringLiteral("Rename"), this);
  refresh_btn_ = new QPushButton(QStringLiteral("Refresh"), this);
  delete_btn_ = new QPushButton(QStringLiteral("Delete"), this);
  btn_row->addWidget(add_btn_);
  btn_row->addStretch(1);
  btn_row->addWidget(jump_btn_);
  btn_row->addWidget(rename_btn_);
  btn_row->addWidget(refresh_btn_);
  btn_row->addWidget(delete_btn_);
  layout->addLayout(btn_row);

  auto update_buttons = [this]() {
    QListWidget* lw = ActiveList();
    QListWidgetItem* item = lw ? lw->currentItem() : nullptr;
    const bool has_item = item != nullptr;
    const bool dimmed = has_item && item->data(Qt::UserRole + 2).toBool();
    jump_btn_->setEnabled(has_item && !dimmed);
    rename_btn_->setEnabled(has_item);
    refresh_btn_->setEnabled(has_item && !dimmed);
    delete_btn_->setEnabled(has_item);
  };
  connect(tabs_, &QTabWidget::currentChanged, this,
          [update_buttons](int) { update_buttons(); });
  connect(personal_list_, &QListWidget::currentRowChanged, this,
          [update_buttons](int) { update_buttons(); });
  connect(model_list_, &QListWidget::currentRowChanged, this,
          [update_buttons](int) { update_buttons(); });

  connect(add_btn_, &QPushButton::clicked, this, [this]() {
    const bool is_model = tabs_->currentIndex() == 1;
    emit AddViewmarkRequested(
        is_model, QString("Viewmark %1")
                      .arg((is_model ? model_list_ : personal_list_)->count() +
                           1));
  });
  auto trigger_jump = [this]() {
    QListWidget* lw = ActiveList();
    QListWidgetItem* item = lw ? lw->currentItem() : nullptr;
    if (!item || item->data(Qt::UserRole + 2).toBool()) return;
    emit JumpViewmarkRequested(item->data(Qt::UserRole).toString(),
                               tabs_->currentIndex() == 1);
  };
  connect(jump_btn_, &QPushButton::clicked, this, trigger_jump);
  connect(personal_list_, &QListWidget::itemDoubleClicked, this,
          [trigger_jump](QListWidgetItem*) { trigger_jump(); });
  connect(model_list_, &QListWidget::itemDoubleClicked, this,
          [trigger_jump](QListWidgetItem*) { trigger_jump(); });
  connect(refresh_btn_, &QPushButton::clicked, this, [this]() {
    QListWidget* lw = ActiveList();
    QListWidgetItem* item = lw ? lw->currentItem() : nullptr;
    if (!item) return;
    emit RefreshViewmarkRequested(item->data(Qt::UserRole).toString(),
                                  tabs_->currentIndex() == 1);
  });
  connect(delete_btn_, &QPushButton::clicked, this, [this]() {
    QListWidget* lw = ActiveList();
    QListWidgetItem* item = lw ? lw->currentItem() : nullptr;
    if (!item) return;
    emit DeleteViewmarkRequested(item->data(Qt::UserRole).toString(),
                                 tabs_->currentIndex() == 1);
  });
  connect(rename_btn_, &QPushButton::clicked, this, [this]() {
    QListWidget* lw = ActiveList();
    QListWidgetItem* item = lw ? lw->currentItem() : nullptr;
    if (!item) return;
    emit RenameViewmarkRequested(item->data(Qt::UserRole).toString(),
                                 tabs_->currentIndex() == 1,
                                 item->text() + QStringLiteral(" (Renamed)"));
  });
  update_buttons();
}

QListWidget* ViewmarksGalleryWidget::ActiveList() const {
  return tabs_->currentIndex() == 1 ? model_list_ : personal_list_;
}

void ViewmarksGalleryWidget::Populate(const std::vector<Viewmark>& personal_vms,
                                      const std::vector<Viewmark>& model_vms) {
  auto fill = [](QListWidget* lw, const std::vector<Viewmark>& vms) {
    lw->clear();
    for (const Viewmark& vm : vms) {
      QPixmap thumb(140, 90);
      thumb.fill(vm.dimmed ? QColor(226, 232, 240) : QColor(248, 250, 252));
      if (!vm.thumbnail_png_base64.empty()) {
        const QByteArray raw = QByteArray::fromBase64(QByteArray::fromRawData(
            vm.thumbnail_png_base64.data(),
            static_cast<int>(vm.thumbnail_png_base64.size())));
        QPixmap decoded;
        if (decoded.loadFromData(raw, "PNG")) {
          thumb = decoded.scaled(140, 90, Qt::KeepAspectRatio,
                                 Qt::SmoothTransformation);
        }
      }
      const QString title = QString::fromUtf8(vm.name.data(),
                                              static_cast<int>(vm.name.size()));
      auto* item = new QListWidgetItem(
          QIcon(thumb),
          vm.dimmed ? (title + QStringLiteral(" [Unavailable]")) : title);
      item->setData(Qt::UserRole,
                    QString::fromUtf8(vm.id.data(), static_cast<int>(vm.id.size())));
      item->setData(Qt::UserRole + 1, vm.is_model);
      item->setData(Qt::UserRole + 2, vm.dimmed);
      if (vm.dimmed) {
        item->setForeground(QColor(148, 163, 184));
      }
      lw->addItem(item);
    }
    if (lw->count() > 0) {
      lw->setCurrentRow(0);
    }
  };
  fill(personal_list_, personal_vms);
  fill(model_list_, model_vms);
}

// ======================== BusElementPickerPopup ========================

BusElementPickerPopup::BusElementPickerPopup(QWidget* parent) : QFrame(parent) {
  setObjectName(QStringLiteral("BusElementPickerPopup"));
  setFrameShape(QFrame::StyledPanel);
  setStyleSheet(
      "QFrame#BusElementPickerPopup { background: #ffffff; border: 1px solid "
      "#94a3b8; border-radius: 6px; }"
      "QLineEdit { border: 1px solid #cbd5e1; border-radius: 4px; padding: "
      "3px 6px; font-size: 11px; }"
      "QListWidget { border: 1px solid #e2e8f0; border-radius: 4px; "
      "font-size: 11px; }"
      "QPushButton { background: #0072bd; color: #ffffff; border: none; "
      "border-radius: 4px; padding: 3px 8px; font-size: 11px; }");
  setFixedSize(230, 210);

  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(8, 8, 8, 8);
  layout->setSpacing(6);

  auto* top = new QHBoxLayout();
  header_label_ =
      new QLabel(QStringLiteral("Select Bus Output Element"), this);
  header_label_->setStyleSheet(QStringLiteral("font-weight: 600; font-size: 11px;"));
  auto* close_btn = new QToolButton(this);
  close_btn->setText(QStringLiteral("×"));
  top->addWidget(header_label_, 1);
  top->addWidget(close_btn);
  layout->addLayout(top);

  list_ = new QListWidget(this);
  layout->addWidget(list_, 1);

  auto* add_row = new QHBoxLayout();
  custom_edit_ = new QLineEdit(this);
  custom_edit_->setPlaceholderText(QStringLiteral("Custom signal name..."));
  add_btn_ = new QPushButton(QStringLiteral("Add"), this);
  add_row->addWidget(custom_edit_, 1);
  add_row->addWidget(add_btn_);
  layout->addLayout(add_row);

  connect(close_btn, &QToolButton::clicked, this, &QWidget::hide);
  connect(list_, &QListWidget::itemClicked, this,
          [this](QListWidgetItem* item) {
            if (!item) return;
            const QString name = item->text().trimmed();
            if (name.isEmpty()) return;
            hide();
            emit ElementSelected(block_id_, name);
          });
  auto accept_custom = [this]() {
    const QString name = custom_edit_->text().trimmed();
    if (name.isEmpty()) return;
    hide();
    emit ElementSelected(block_id_, name);
  };
  connect(add_btn_, &QPushButton::clicked, this, accept_custom);
  connect(custom_edit_, &QLineEdit::returnPressed, this, accept_custom);
  hide();
}

void BusElementPickerPopup::OpenForBlock(localroute::Id block_id,
                                         const QStringList& candidates,
                                         const QPoint& pos,
                                         const QRect& host_bounds) {
  block_id_ = block_id;
  list_->clear();
  for (const QString& c : candidates) {
    if (!c.trimmed().isEmpty()) {
      list_->addItem(c.trimmed());
    }
  }
  custom_edit_->clear();
  const int x =
      std::clamp(pos.x(), 8, std::max(8, host_bounds.width() - width() - 8));
  const int y =
      std::clamp(pos.y(), 8, std::max(8, host_bounds.height() - height() - 8));
  move(x, y);
  show();
  raise();
  custom_edit_->setFocus(Qt::PopupFocusReason);
}

// ======================== TimingLegendDialog ========================

TimingLegendDialog::TimingLegendDialog(QWidget* parent) : QDialog(parent) {
  setWindowTitle(QStringLiteral("Timing Legend (Ctrl+J)"));
  setObjectName(QStringLiteral("TimingLegendDialog"));
  resize(460, 360);

  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(10, 10, 10, 10);
  layout->setSpacing(8);

  auto* top = new QHBoxLayout();
  top->addWidget(new QLabel(QStringLiteral("Color Palette:"), this));
  preset_combo_ = new QComboBox(this);
  preset_combo_->addItem(QStringLiteral("Classic"), QStringLiteral("classic"));
  preset_combo_->addItem(QStringLiteral("Color-Blind Accessible"),
                         QStringLiteral("color_blind_accessible"));
  top->addWidget(preset_combo_, 1);

  freq_mode_check_ =
      new QCheckBox(QStringLiteral("Show Frequency (Hz)"), this);
  top->addWidget(freq_mode_check_);
  layout->addLayout(top);

  rate_list_ = new QListWidget(this);
  rate_list_->setIconSize(QSize(14, 14));
  layout->addWidget(rate_list_, 1);

  auto* hint = new QLabel(
      QStringLiteral("Check rates to highlight; click a rate row to focus its "
                     "blocks."),
      this);
  hint->setStyleSheet(QStringLiteral("color: #64748b; font-size: 11px;"));
  layout->addWidget(hint);

  connect(preset_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, [this](int idx) {
            if (updating_rows_ || idx < 0) return;
            emit PresetChanged(preset_combo_->itemData(idx).toString());
          });
  connect(freq_mode_check_, &QCheckBox::toggled, this,
          [this](bool) { RebuildRows(); });
  connect(rate_list_, &QListWidget::itemChanged, this,
          [this](QListWidgetItem* item) {
            if (updating_rows_ || !item) return;
            const QString code = item->data(Qt::UserRole).toString();
            for (RateEntry& e : entries_) {
              if (e.code == code) {
                e.checked = (item->checkState() == Qt::Checked);
                break;
              }
            }
            QStringList enabled;
            for (const RateEntry& e : entries_) {
              if (e.checked) enabled.push_back(e.code);
            }
            emit RateFilterChanged(enabled);
          });
  connect(rate_list_, &QListWidget::itemClicked, this,
          [this](QListWidgetItem* item) {
            if (!item) return;
            const QString code = item->data(Qt::UserRole).toString();
            if (!code.isEmpty()) {
              emit RateSourceFocusRequested(code);
            }
          });
}

void TimingLegendDialog::Populate(const std::vector<RateEntry>& entries,
                                  const std::string& preset_name) {
  entries_ = entries;
  {
    const QSignalBlocker b(preset_combo_);
    const int idx =
        preset_combo_->findData(QString::fromStdString(preset_name));
    if (idx >= 0) preset_combo_->setCurrentIndex(idx);
  }
  RebuildRows();
}

void TimingLegendDialog::RebuildRows() {
  updating_rows_ = true;
  rate_list_->clear();
  const bool freq = freq_mode_check_ && freq_mode_check_->isChecked();
  for (const RateEntry& e : entries_) {
    QString timing_str;
    if (e.period_sec > 0.0) {
      timing_str =
          freq ? QString("%1 Hz").arg(1.0 / e.period_sec, 0, 'g', 4)
               : QString("%1 s").arg(e.period_sec, 0, 'g', 4);
    } else {
      timing_str = e.description;
    }
    const QString label = QString("%1   [%2]   (%3 blocks)")
                              .arg(e.code, timing_str)
                              .arg(e.block_count);
    auto* item = new QListWidgetItem(label, rate_list_);
    QPixmap swatch(14, 14);
    swatch.fill(e.color);
    item->setIcon(QIcon(swatch));
    item->setFlags(item->flags() | Qt::ItemIsUserCheckable);
    item->setCheckState(e.checked ? Qt::Checked : Qt::Unchecked);
    item->setData(Qt::UserRole, e.code);
  }
  updating_rows_ = false;
}
