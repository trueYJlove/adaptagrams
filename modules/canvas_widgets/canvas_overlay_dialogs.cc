// Overlay dialogs and popovers: ShortcutsHelpDialog, BreakpointsListDialog,
// PortValuePopover, ViewmarksGalleryWidget, BusElementPickerPopup,
// TimingLegend.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QAction>
#include <QApplication>
#include <QDateTime>
#include <QDrag>
#include <QHBoxLayout>
#include <QHeaderView>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLineEdit>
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
    const auto id = item->data(Qt::UserRole).toString();
    const bool model = tabs_->currentIndex() == 1;
    bool ok = false;
    const auto name = QInputDialog::getText(
        this, QStringLiteral("Rename Viewmark"),
        QStringLiteral("Viewmark name:"), QLineEdit::Normal,
        item->data(Qt::UserRole + 3).toString(), &ok);
    if (ok && !name.trimmed().isEmpty()) {
      emit RenameViewmarkRequested(id, model, name.trimmed());
    }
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
      item->setData(Qt::UserRole + 3, title);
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
