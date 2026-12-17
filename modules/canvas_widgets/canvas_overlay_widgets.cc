// Class inventory: HintsPanelWidget, EditorPaletteWidget, TraceNavBarWidget,
// FloatingActionBarWidget, and EditTimeCardPopup.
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
#include "ui_icons.h"

using namespace canvas::core;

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
          "Alt         Disable Smart Guides");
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
          "Alt         Disable snap");
  }
  return QString();
}

}  // namespace


// ======================== HintsPanelWidget ========================

HintsPanelWidget::HintsPanelWidget(QWidget* parent) : QFrame(parent) {
  setObjectName(QStringLiteral("HintsPanelWidget"));
  setStyleSheet(
      "QFrame#HintsPanelWidget { background: rgba(255,255,255,244); border: "
      "1px solid #cbd5e1; border-radius: 7px; }"
      "QLabel#hintsTitle { font-family: \"Segoe UI\", \"Microsoft YaHei UI\", "
      "sans-serif; font-size: 11px; font-weight: 600; color: #1e293b; }"
      "QLabel#hintsBody { font-size: 11px; color: #475569; }"
      "QToolButton { border: none; border-radius: 3px; font-size: 11px; "
      "font-family: \"Segoe UI\", \"Microsoft YaHei UI\", sans-serif; "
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
      "QFrame#EditorPaletteWidget { background: rgba(255,255,255,246); "
      "border: 1px solid #cbd5e1; border-radius: 7px; }"
      "QToolButton { border: 1px solid transparent; border-radius: 5px; "
      "background: transparent; padding: 3px; }"
      "QToolButton:hover { background: #f1f5f9; border-color: #cbd5e1; }"
      "QToolButton:checked { background: #dbeafe; border-color: #60a5fa; }"
      "QToolButton#lockBtn:checked { background: #fef3c7; border-color: #f59e0b; }");

  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(4, 5, 4, 5);
  layout->setSpacing(3);

  auto make_btn = [&](canvas::ui::UiIcon icon, const QString& tip,
                      bool checkable) {
    auto* btn = new QToolButton(this);
    btn->setIcon(canvas::ui::MakeUiIcon(icon));
    btn->setIconSize(QSize(16, 16));
    btn->setToolButtonStyle(Qt::ToolButtonIconOnly);
    btn->setFixedSize(30, 30);
    btn->setToolTip(tip);
    btn->setCheckable(checkable);
    btn->setCursor(Qt::PointingHandCursor);
    layout->addWidget(btn);
    return btn;
  };
  ptr_btn_ = make_btn(canvas::ui::UiIcon::kToolPointer,
                      QStringLiteral("Pointer / Select"), true);
  zoom_btn_ = make_btn(canvas::ui::UiIcon::kToolZoom,
                       QStringLiteral("Zoom (drag region)"), true);
  note_btn_ = make_btn(canvas::ui::UiIcon::kToolAnnotation,
                       QStringLiteral("Create Annotation"), true);
  image_btn_ = make_btn(canvas::ui::UiIcon::kToolImage,
                        QStringLiteral("Insert Image"), false);
  area_btn_ = make_btn(canvas::ui::UiIcon::kToolArea,
                       QStringLiteral("Create Area"), true);
  viewmark_btn_ = make_btn(canvas::ui::UiIcon::kToolViewmark,
                           QStringLiteral("Viewmarks (Personal / Model)"), false);

  auto* divider = new QFrame(this);
  divider->setFixedHeight(1);
  divider->setStyleSheet(QStringLiteral("background: #e2e8f0; margin: 1px 3px;"));
  layout->addWidget(divider);

  lock_btn_ = make_btn(canvas::ui::UiIcon::kLockOpen,
                       QStringLiteral("锁定画布（只读浏览，禁止修改）"), true);
  lock_btn_->setObjectName(QStringLiteral("lockBtn"));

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
  connect(lock_btn_, &QToolButton::toggled, this, [this](bool locked) {
    SetCanvasLocked(locked);
    emit CanvasLockToggled(locked);
  });
  adjustSize();
}

void EditorPaletteWidget::SetCanvasLocked(bool locked) {
  if (!lock_btn_) return;
  const QSignalBlocker blocker(lock_btn_);
  lock_btn_->setChecked(locked);
  lock_btn_->setIcon(canvas::ui::MakeUiIcon(
      locked ? canvas::ui::UiIcon::kLock : canvas::ui::UiIcon::kLockOpen));
  lock_btn_->setToolTip(
      locked ? QStringLiteral("画布已锁定（点击解锁恢复编辑）")
             : QStringLiteral("锁定画布（只读浏览，禁止修改）"));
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
      "QFrame#FloatingActionBar { background: rgba(255,255,255,250); border: "
      "1px solid #cbd5e1; border-radius: 7px; }"
      "QToolButton { border: 1px solid transparent; border-radius: 4px; "
      "padding: 2px; font-size: 11px; font-weight: 500; "
      "font-family: \"Segoe UI\", \"Microsoft YaHei UI\", sans-serif; "
      "color: #1e293b; background: transparent; }"
      "QToolButton:hover { background: #eff6ff; border-color: #bfdbfe; "
      "color: #0072bd; }");

  auto* layout = new QHBoxLayout(this);
  layout->setContentsMargins(3, 2, 3, 2);
  layout->setSpacing(2);

  ellipsis_btn_ = new QToolButton(this);
  ellipsis_btn_->setIcon(
      canvas::ui::MakeUiIcon(canvas::ui::UiIcon::kActionEllipsis));
  ellipsis_btn_->setIconSize(QSize(15, 15));
  ellipsis_btn_->setFixedSize(28, 28);
  ellipsis_btn_->setToolButtonStyle(Qt::ToolButtonIconOnly);
  ellipsis_btn_->setToolTip(QStringLiteral("Actions"));
  layout->addWidget(ellipsis_btn_);

  buttons_host_ = new QWidget(this);
  auto* btns_layout = new QHBoxLayout(buttons_host_);
  btns_layout->setContentsMargins(0, 0, 0, 0);
  btns_layout->setSpacing(2);
  layout->addWidget(buttons_host_);
  buttons_host_->hide();

  auto relayout_bar = [this]() {
    if (buttons_host_ && buttons_host_->layout()) {
      buttons_host_->layout()->activate();
      buttons_host_->adjustSize();
    }
    if (this->layout()) {
      this->layout()->activate();
    }
    adjustSize();
    resize(sizeHint());
  };

  expand_timer_ = new QTimer(this);
  expand_timer_->setSingleShot(true);
  connect(expand_timer_, &QTimer::timeout, this, [this, relayout_bar]() {
    if (!expanded_) {
      expanded_ = true;
      buttons_host_->setVisible(true);
      relayout_bar();
      emit ExpandedChanged(true);
    }
  });
  exit_timer_ = new QTimer(this);
  exit_timer_->setSingleShot(true);
  SetHoverDelays(ThemeTokens::kActionBarExpandDelayMs,
                 ThemeTokens::kActionBarExitGraceMs);
  connect(exit_timer_, &QTimer::timeout, this, [this, relayout_bar]() {
    if (expanded_) {
      expanded_ = false;
      buttons_host_->setVisible(false);
      relayout_bar();
      emit ExpandedChanged(false);
    }
  });
  connect(ellipsis_btn_, &QToolButton::clicked, this, [this, relayout_bar]() {
    CancelTimers();
    expanded_ = !expanded_;
    buttons_host_->setVisible(expanded_);
    relayout_bar();
    emit ExpandedChanged(expanded_);
  });
  hide();
}

void FloatingActionBarWidget::Configure(TargetKind kind, bool expanded,
                                        bool is_commented, bool is_name_shown,
                                        bool is_bus_element, bool bus_compact,
                                        bool is_logged) {
  if (configured_ && kind_ == kind && expanded_ == expanded &&
      last_is_commented_ == is_commented &&
      last_is_name_shown_ == is_name_shown &&
      last_is_bus_element_ == is_bus_element &&
      last_bus_compact_ == bus_compact && last_is_logged_ == is_logged) {
    return;
  }
  configured_ = true;
  kind_ = kind;
  expanded_ = expanded;
  last_is_commented_ = is_commented;
  last_is_name_shown_ = is_name_shown;
  last_is_bus_element_ = is_bus_element;
  last_bus_compact_ = bus_compact;
  last_is_logged_ = is_logged;
  auto* layout = qobject_cast<QHBoxLayout*>(buttons_host_->layout());
  for (QToolButton* b : action_buttons_) {
    if (layout) layout->removeWidget(b);
    b->hide();
    b->deleteLater();
  }
  action_buttons_.clear();
  auto add_btn = [&](canvas::ui::UiIcon icon, const QString& label,
                     const QString& tip, const QString& id) {
    auto* btn = new QToolButton(buttons_host_);
    btn->setIcon(canvas::ui::MakeUiIcon(icon));
    btn->setIconSize(QSize(15, 15));
    if (kind == TargetKind::kEmptyMarquee) {
      btn->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
      btn->setStyleSheet(QStringLiteral("QToolButton { padding: 3px 6px; }"));
      btn->setText(label);
    } else {
      btn->setToolButtonStyle(Qt::ToolButtonIconOnly);
      btn->setFixedSize(28, 28);
      btn->setAccessibleName(label);
    }
    btn->setToolTip(tip);
    btn->setCursor(Qt::PointingHandCursor);
    connect(btn, &QToolButton::clicked, this, [this, btn, id]() {
      emit ActionTriggered(
          id, btn->mapToGlobal(QPoint(0, btn->height() + 2)));
    });
    layout->addWidget(btn);
    action_buttons_.push_back(btn);
  };

  if (kind == TargetKind::kSingleBlock) {
    add_btn(canvas::ui::UiIcon::kActionComment,
            is_commented ? QStringLiteral("Uncomment")
                         : QStringLiteral("Comment"),
            QStringLiteral("Comment Out / Uncomment (Ctrl+Shift+X)"),
            QStringLiteral("comment_out"));
    add_btn(canvas::ui::UiIcon::kActionRoute, QStringLiteral("Route"),
            QStringLiteral("Auto-route connected lines"),
            QStringLiteral("auto_route"));
    add_btn(canvas::ui::UiIcon::kActionNameToggle,
            is_name_shown ? QStringLiteral("Hide Name")
                          : QStringLiteral("Show Name"),
            QStringLiteral("Show / Hide Block Name"),
            QStringLiteral("toggle_name"));
    add_btn(canvas::ui::UiIcon::kActionFormatPainter, QStringLiteral("Paint"),
            QStringLiteral("Copy Formatting (Format Painter)"),
            QStringLiteral("copy_format"));
    add_btn(canvas::ui::UiIcon::kActionRelated, QStringLiteral("Related"),
            QStringLiteral("Highlight Related Blocks"),
            QStringLiteral("related_blocks"));
    if (is_bus_element) {
      add_btn(canvas::ui::UiIcon::kActionBusToggle,
              bus_compact ? QStringLiteral("Expand")
                          : QStringLiteral("Compact"),
              QStringLiteral("Toggle Compact / Expanded Bus Notation"),
              QStringLiteral("toggle_bus_notation"));
    }
  } else if (kind == TargetKind::kMultiSelect) {
    add_btn(canvas::ui::UiIcon::kActionSubsystem, QStringLiteral("Subsys"),
            QStringLiteral("Create Subsystem (Ctrl+G)"),
            QStringLiteral("create_subsystem"));
    add_btn(canvas::ui::UiIcon::kActionArea, QStringLiteral("Area"),
            QStringLiteral("Create Area"), QStringLiteral("create_area"));
    add_btn(canvas::ui::UiIcon::kActionBus, QStringLiteral("Bus"),
            QStringLiteral("Create Bus"), QStringLiteral("create_bus"));
    add_btn(canvas::ui::UiIcon::kActionAlign, QStringLiteral("Align ▾"),
            QStringLiteral("Align / Distribute / Match Size"),
            QStringLiteral("align_menu"));
    add_btn(canvas::ui::UiIcon::kActionRoute, QStringLiteral("Route"),
            QStringLiteral("Auto-route Lines"), QStringLiteral("auto_route"));
  } else if (kind == TargetKind::kSignalLine) {
    add_btn(canvas::ui::UiIcon::kActionTraceSrc, QStringLiteral("Src"),
            QStringLiteral("Highlight Signal to Source"),
            QStringLiteral("trace_source"));
    add_btn(canvas::ui::UiIcon::kActionTraceDst, QStringLiteral("Dst"),
            QStringLiteral("Highlight Signal to Destination"),
            QStringLiteral("trace_dest"));
    add_btn(canvas::ui::UiIcon::kActionRoute, QStringLiteral("Route"),
            QStringLiteral("Auto-route Line"), QStringLiteral("auto_route"));
    add_btn(canvas::ui::UiIcon::kActionGotoFrom, QStringLiteral("Goto/From"),
            QStringLiteral("Convert to Goto & From"),
            QStringLiteral("convert_goto_from"));
    add_btn(canvas::ui::UiIcon::kActionLog,
            is_logged ? QStringLiteral("Unlog") : QStringLiteral("Log"),
            QStringLiteral("Toggle Signal Logging"),
            QStringLiteral("toggle_log"));
  } else if (kind == TargetKind::kEmptyMarquee) {
    add_btn(canvas::ui::UiIcon::kActionArea, QStringLiteral("Create Area"),
            QStringLiteral("Create Area from Marquee"),
            QStringLiteral("create_area_from_marquee"));
    add_btn(canvas::ui::UiIcon::kActionSubsystem,
            QStringLiteral("Create Subsystem"),
            QStringLiteral("Create Subsystem inside Marquee"),
            QStringLiteral("create_subsystem_from_marquee"));
  }

  const bool show_buttons =
      (kind == TargetKind::kEmptyMarquee) ||
      (expanded_ && kind != TargetKind::kNone);
  buttons_host_->setVisible(show_buttons);
  ellipsis_btn_->setVisible(kind != TargetKind::kNone &&
                            kind != TargetKind::kEmptyMarquee);
  if (buttons_host_->layout()) buttons_host_->layout()->activate();
  buttons_host_->adjustSize();
  if (this->layout()) this->layout()->activate();
  adjustSize();
  resize(sizeHint());
}

void FloatingActionBarWidget::SetHoverDelays(int expand_ms, int exit_ms) {
  expand_timer_->setInterval(std::max(0, expand_ms));
  exit_timer_->setInterval(std::max(0, exit_ms));
}

void FloatingActionBarWidget::TriggerExpand(int delay_ms) {
  exit_timer_->stop();
  if (!expanded_ && !expand_timer_->isActive()) {
    expand_timer_->start(delay_ms);
  }
}

void FloatingActionBarWidget::TriggerCollapse(int grace_ms) {
  expand_timer_->stop();
  if (kind_ == TargetKind::kEmptyMarquee) {
    return;
  }
  if (expanded_ && !exit_timer_->isActive()) {
    exit_timer_->start(grace_ms);
  }
}

void FloatingActionBarWidget::CancelTimers() {
  expand_timer_->stop();
  exit_timer_->stop();
}

void FloatingActionBarWidget::enterEvent(QEvent* event) {
  TriggerExpand(expand_timer_->interval());
  QFrame::enterEvent(event);
}

void FloatingActionBarWidget::leaveEvent(QEvent* event) {
  TriggerCollapse(exit_timer_->interval());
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

