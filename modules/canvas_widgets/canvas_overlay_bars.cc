// Class inventory: QuickInsertPopup (searchable block quick-insert popup).
// Note: overlay bars/palettes/hints live in canvas_overlay_widgets.cc.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QAction>
#include <QApplication>
#include <QDateTime>
#include <QDrag>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QKeyEvent>
#include <QMenu>
#include <QMessageBox>
#include <QMimeData>
#include <QMouseEvent>
#include <QSignalBlocker>
#include <QTableWidget>
#include <QTimer>
#include <QVBoxLayout>
#include <algorithm>
#include <array>

#include "canvas/core/config_service.h"
#include "canvas/core/theme_config.h"
#include "canvas/render/block_symbol_painter.h"
#include "canvas_overlays.h"

using namespace canvas::core;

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

