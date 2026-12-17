// MainWindow workbench shell: tab/window management, toolbars, and breadcrumbs.
// Coordinates active CanvasWidget signals, model browser, and inspector sync.
// See docs/guide/14_canvas_widgets_and_app.md

#include "main_window.h"

#include <QAbstractItemView>
#include <QAction>
#include <QApplication>
#include <QCloseEvent>
#include <QFile>
#include <QFileDialog>
#include <QFileInfo>
#include <QGuiApplication>
#include <QHBoxLayout>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPointer>
#include <QPushButton>
#include <QScreen>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QStatusBar>
#include <QTabBar>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>
#include <algorithm>
#include <cmath>

#include "ui_icons.h"

using namespace canvas::core;

MainWindow::MainWindow(int initial_scale,
                       canvas::core::ConfigService* config_service,
                       QWidget* parent)
    : QMainWindow(parent), config_service_(config_service) {
  status_bar_timer_.start();
  setWindowTitle("Local Orthogonal Router - Block Diagram Workbench");
  setWindowIcon(canvas::ui::MakeUiIcon(canvas::ui::UiIcon::kAppLogo));
  QSize init_size(1440, 880);
  if (QScreen* scr = QGuiApplication::primaryScreen()) {
    const QRect avail = scr->availableGeometry();
    if (avail.width() >= 960 && avail.height() >= 640) {
      init_size.setWidth(std::min(init_size.width(), avail.width() - 32));
      init_size.setHeight(std::min(init_size.height(), avail.height() - 48));
    }
  }
  resize(init_size);
  setDockOptions(QMainWindow::AnimatedDocks | QMainWindow::AllowNestedDocks);
  setStyleSheet(
      "QMainWindow, QWidget { font-family: \"Segoe UI\", \"Microsoft YaHei UI\", "
      "\"PingFang SC\", sans-serif; }"
      "QMainWindow { background: #f1f5f9; }"
      "QMenuBar { background: #ffffff; border-bottom: 1px solid #e2e8f0; "
      "padding: 2px 6px; font-size: 12px; color: #1e293b; }"
      "QMenuBar::item { padding: 4px 10px; border-radius: 4px; }"
      "QMenuBar::item:selected { background: #e2e8f0; }"
      "QMenu { background: #ffffff; border: 1px solid #cbd5e1; padding: 4px; border-radius: 6px; }"
      "QMenu::item { padding: 5px 22px 5px 12px; border-radius: 4px; font-size: 12px; color: #0f172a; }"
      "QMenu::item:selected { background: #eff6ff; color: #1d4ed8; }"
      "QMenu::separator { height: 1px; background: #e2e8f0; margin: 4px 8px; }"
      "QToolTip { background: #0f172a; color: #f8fafc; border: 1px solid #334155; padding: 4px 8px; border-radius: 4px; font-size: 11px; }"
      "QDockWidget { font-size: 12px; font-weight: 600; color: #1e293b; }"
      "QDockWidget::title { background: #eef2f6; padding: 6px 10px; "
      "border-bottom: 1px solid #d5dde7; color: #1e293b; }"
      "QTabWidget::pane { border: none; border-top: 1px solid #cbd5e1; background: #ffffff; }"
      "QTabBar::tab { background: #e2e8f0; color: #475569; padding: 6px 16px; "
      "min-width: 78px; margin-right: 2px; border-top-left-radius: 5px; "
      "border-top-right-radius: 5px; font-size: 12px; font-weight: 500; "
      "border-bottom: 2px solid transparent; }"
      "QTabBar::tab:selected { background: #ffffff; color: #0f172a; "
      "border-bottom: 2px solid #0072bd; }"
      "QTabBar::tab:hover:!selected { background: #edf2f7; color: #1e293b; }"
      "QScrollBar:vertical { width: 8px; background: transparent; margin: 2px; }"
      "QScrollBar::handle:vertical { background: #cbd5e1; border-radius: 4px; min-height: 24px; }"
      "QScrollBar::handle:vertical:hover { background: #94a3b8; }"
      "QScrollBar::add-line:vertical, QScrollBar::sub-line:vertical { height: 0px; }"
      "QScrollBar:horizontal { height: 8px; background: transparent; margin: 2px; }"
      "QScrollBar::handle:horizontal { background: #cbd5e1; border-radius: 4px; min-width: 24px; }"
      "QScrollBar::handle:horizontal:hover { background: #94a3b8; }"
      "QScrollBar::add-line:horizontal, QScrollBar::sub-line:horizontal { width: 0px; }"
      "QComboBox { combobox-popup: 0; }"
      "QComboBox QAbstractItemView { background: #ffffff; border: 1px solid #cbd5e1; "
      "border-radius: 5px; padding: 3px; outline: none; "
      "selection-background-color: #eff6ff; selection-color: #1d4ed8; }"
      "QComboBox QAbstractItemView::item { min-height: 24px; padding: 2px 8px; border-radius: 3px; }"
      "QStatusBar { background: #f8fafc; border-top: 1px solid #e2e8f0; "
      "color: #475569; font-size: 12px; }");

  auto* central_host = new QWidget(this);
  auto* central_vbox = new QVBoxLayout(central_host);
  central_vbox->setContentsMargins(0, 0, 0, 0);
  central_vbox->setSpacing(0);

  explorer_bar_ = new QWidget(central_host);
  explorer_bar_->setFixedHeight(32);
  explorer_bar_->setStyleSheet(
      "QWidget { background: #f8fafc; border-bottom: 1px solid #e2e8f0; }"
      "QPushButton { border: none; border-radius: 4px; padding: 3px 8px; "
      "font-size: 12px; color: #334155; background: transparent; }"
      "QPushButton:hover { background: #e2e8f0; color: #0072bd; }");
  breadcrumb_layout_ = new QHBoxLayout(explorer_bar_);
  breadcrumb_layout_->setContentsMargins(10, 2, 10, 2);
  breadcrumb_layout_->setSpacing(4);
  central_vbox->addWidget(explorer_bar_);

  tabs_ = new QTabWidget(central_host);
  tabs_->setTabsClosable(true);
  tabs_->setDocumentMode(true);
  connect(tabs_, &QTabWidget::tabCloseRequested, this, [this](int index) {
    auto* w = qobject_cast<CanvasWidget*>(tabs_->widget(index));
    if (index > 0 && w && ConfirmReplacement(w)) {
      tabs_->removeTab(index);
      w->deleteLater();
    }
  });

  root_canvas_ = new CanvasWidget(tabs_);
  root_canvas_->BindConfigService(config_service_);
  tabs_->addTab(root_canvas_, QStringLiteral("Model"));
  if (tabs_->tabBar()) {
    tabs_->tabBar()->setTabButton(0, QTabBar::RightSide, nullptr);
  }
  central_vbox->addWidget(tabs_, 1);
  setCentralWidget(central_host);

  QToolBar* toolbar = addToolBar("MainToolbar");
  toolbar->setMovable(false);
  toolbar->setFloatable(false);
  toolbar->setIconSize(QSize(16, 16));
  toolbar->setContextMenuPolicy(Qt::PreventContextMenu);
  toolbar->setStyleSheet(
      "QToolBar { background: #ffffff; border-bottom: 1px solid #cbd5e1; "
      "padding: 3px 6px; spacing: 3px; }"
      "QToolBar::separator { width: 1px; background: #cbd5e1; margin: 4px 5px; }"
      "QLabel { color: #475569; font-size: 12px; font-weight: 500; }"
      "QLabel#zoomLabel { background: #f8fafc; border: 1px solid #cbd5e1; "
      "border-radius: 5px; padding: 0 6px; min-height: 26px; color: #0f172a; "
      "font-weight: 600; }"
      "QComboBox { min-height: 26px; padding: 0 7px; border: 1px solid #cbd5e1; "
      "border-radius: 5px; background: #ffffff; color: #1e293b; font-size: 12px; }"
      "QComboBox:hover { border-color: #94a3b8; background: #f8fafc; }"
      "QComboBox:focus { border-color: #2563eb; }"
      "QToolButton { min-height: 26px; padding: 3px 7px; "
      "border: 1px solid transparent; border-radius: 5px; background: transparent; "
      "color: #1e293b; font-size: 12px; }"
      "QToolButton:hover { background: #f1f5f9; border-color: #cbd5e1; }"
      "QToolButton:pressed { background: #e2e8f0; }"
      "QToolButton:checked { background: #dbeafe; border-color: #60a5fa; "
      "color: #005a9e; font-weight: 600; }"
      "QToolButton:disabled { color: #94a3b8; }"
      "QToolButton#iconOnlyBtn { padding: 4px; min-width: 26px; }"
      "QToolButton#primaryActionBtn { background: #eff6ff; border-color: "
      "#93c5fd; color: #1d4ed8; font-weight: 600; }"
      "QToolButton#primaryActionBtn:hover { background: #dbeafe; border-color: #60a5fa; }"
      "QToolButton#primaryActionBtn:disabled { background: transparent; "
      "border-color: transparent; color: #94a3b8; font-weight: 400; }");

  auto make_icon_btn = [&](canvas::ui::UiIcon icon, const QString& tip,
                           const QColor& accent = QColor()) {
    auto* btn = new QToolButton(toolbar);
    btn->setIcon(canvas::ui::MakeUiIcon(icon, accent));
    btn->setIconSize(QSize(16, 16));
    btn->setToolButtonStyle(Qt::ToolButtonIconOnly);
    btn->setObjectName(QStringLiteral("iconOnlyBtn"));
    btn->setToolTip(tip);
    btn->setCursor(Qt::PointingHandCursor);
    return btn;
  };
  auto make_text_btn = [&](canvas::ui::UiIcon icon, const QString& label,
                           const QString& tip,
                           const QColor& accent = QColor()) {
    auto* btn = new QToolButton(toolbar);
    btn->setIcon(canvas::ui::MakeUiIcon(icon, accent));
    btn->setIconSize(QSize(15, 15));
    btn->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    btn->setText(label);
    btn->setToolTip(tip);
    btn->setCursor(Qt::PointingHandCursor);
    return btn;
  };

  // Group 1: 工程文件与预设场景
  // File-menu actions own Ctrl+O/Ctrl+S. Toolbar buttons only handle clicks.
  auto* open_btn =
      make_icon_btn(canvas::ui::UiIcon::kOpen, QStringLiteral("打开工程 (Ctrl+O)"));
  auto* save_btn =
      make_icon_btn(canvas::ui::UiIcon::kSave, QStringLiteral("保存工程 (Ctrl+S)"));
  auto* clear_btn =
      make_icon_btn(canvas::ui::UiIcon::kNew, QStringLiteral("新建空白画布"));

  scale_combo_ = new QComboBox(toolbar);
  scale_combo_->setMinimumWidth(148);
  scale_combo_->setMaximumWidth(235);
  if (scale_combo_->view()) {
    scale_combo_->view()->setMinimumWidth(300);
  }
  scale_combo_->setToolTip(QStringLiteral("切换演示模型或规模拓扑"));
  scale_combo_->addItem("0 模块 (空白画布)", 0);
  scale_combo_->addItem("建模工作台全特性演示", -3);
  scale_combo_->addItem("预设: B1-B2 10线平行对连", -1);
  scale_combo_->addItem("预设: B9/B3/B8 级联布线", -2);
  scale_combo_->addItem("预设: Boost 变换器 (凌乱初态)", -4);
  scale_combo_->addItem("预设: Boost 闭环控制 (电气+PI/PWM 凌乱初态)", -5);
  scale_combo_->addItem("预设: 三相线束与隔离变换 (凌乱初态)", -6);
  scale_combo_->addItem("预设: IEEE 9-Bus + 三相故障 (凌乱初态)", -7);
  scale_combo_->addItem("预设: 500kV 3/2 接线变电站 (凌乱初态)", -8);
  scale_combo_->addItem("预设: 双母线 + 母联变电站 (凌乱初态)", -9);
  scale_combo_->addItem("预设: 电网 + 励磁/调速/继保混合域 (凌乱初态)", -10);
  scale_combo_->addItem("3,000 模块 (省网多电压等级电网)", -11);
  scale_combo_->addItem("1,338 模块 (真实省网 426 站拓扑 · 凌乱初态)", -12);
  scale_combo_->addItem("1,000 模块 (控制系统)", 1000);
  scale_combo_->addItem("3,000 模块 (控制系统)", 3000);
  scale_combo_->addItem("5,000 模块 (控制系统)", 5000);
  scale_combo_->addItem("10,000 模块 (控制系统)", 10000);
  const int init_idx = scale_combo_->findData(initial_scale);
  scale_combo_->setCurrentIndex(init_idx >= 0 ? init_idx : 1);

  toolbar->addWidget(open_btn);
  toolbar->addWidget(save_btn);
  toolbar->addWidget(clear_btn);
  toolbar->addWidget(scale_combo_);
  toolbar->addSeparator();

  // Group 2: 编辑与整理
  undo_btn_ =
      make_icon_btn(canvas::ui::UiIcon::kUndo, QStringLiteral("撤销 (Ctrl+Z)"));
  redo_btn_ =
      make_icon_btn(canvas::ui::UiIcon::kRedo, QStringLiteral("重做 (Ctrl+Y)"));
  auto_route_btn_ = make_text_btn(
      canvas::ui::UiIcon::kAutoRoute, QStringLiteral("整理选中"),
      QStringLiteral("仅重新布线当前选中连线"), QColor(29, 78, 216));
  auto_route_btn_->setObjectName(QStringLiteral("primaryActionBtn"));
  auto* arrange_btn = make_text_btn(
      canvas::ui::UiIcon::kAutoArrange, QStringLiteral("自动排版"),
      QStringLiteral("自动整理模块布局并重新布线 (Ctrl+Shift+A)"));
  auto* route_all_btn = make_text_btn(
      canvas::ui::UiIcon::kRouteAll, QStringLiteral("重布"),
      QStringLiteral("全图重新布线"));
  toolbar->addWidget(undo_btn_);
  toolbar->addWidget(redo_btn_);
  toolbar->addWidget(auto_route_btn_);
  toolbar->addWidget(arrange_btn);
  toolbar->addWidget(route_all_btn);
  toolbar->addSeparator();

  // Group 3: 模型调试与视觉覆盖
  auto* compile_btn = make_text_btn(
      canvas::ui::UiIcon::kCompile, QStringLiteral("编译态"),
      QStringLiteral("切换编译视觉态预览（线型/域/采样/徽章）"));
  compile_btn->setCheckable(true);
  auto* sim_btn = make_text_btn(
      canvas::ui::UiIcon::kSim, QStringLiteral("端口值"),
      QStringLiteral("切换仿真端口值气泡预览"));
  sim_btn->setCheckable(true);
  auto* timing_btn = make_text_btn(
      canvas::ui::UiIcon::kTiming, QStringLiteral("采样率"),
      QStringLiteral("打开 Timing Legend (Ctrl+J)"));
  auto* debug_btn = make_text_btn(
      canvas::ui::UiIcon::kDebug, QStringLiteral("调试"),
      QStringLiteral("更多调试与渲染选项"));
  debug_btn->setPopupMode(QToolButton::InstantPopup);
  auto* debug_menu = new QMenu(debug_btn);

  act_compile_ = debug_menu->addAction("编译视觉态 (信号线型/域/采样/徽章)");
  act_compile_->setCheckable(true);
  act_sim_ = debug_menu->addAction("仿真叠加态 (Port Value Labels)");
  act_sim_->setCheckable(true);
  debug_menu->addSeparator();
  act_wide_ = debug_menu->addAction("Wide Nonscalar Lines");
  act_wide_->setCheckable(true);
  act_wide_->setChecked(true);
  act_domains_ = debug_menu->addAction("物理域配色 (Physical Domains)");
  act_domains_->setCheckable(true);
  act_domains_->setChecked(false);
  act_sample_txt_ = debug_menu->addAction("Sample Time 文本角标");
  act_sample_txt_->setCheckable(true);
  act_sample_txt_->setChecked(true);
  act_log_tp_ = debug_menu->addAction("Log & Testpoint 徽章");
  act_log_tp_->setCheckable(true);
  act_log_tp_->setChecked(true);
  act_edit_diag_ = debug_menu->addAction("Edit-Time 错误/警告角标");
  act_edit_diag_->setCheckable(true);
  act_edit_diag_->setChecked(true);
  debug_menu->addSeparator();
  act_marquee_ = debug_menu->addAction("框选采用完全包围 (Containment)");
  act_marquee_->setCheckable(true);
  act_nudging_ = debug_menu->addAction("启用通道防重叠分轨");
  act_nudging_->setCheckable(true);
  act_nudging_->setChecked(true);
  act_fallback_ = debug_menu->addAction("兜底回绕路径高亮");
  act_fallback_->setCheckable(true);
  act_wheel_zoom_ = debug_menu->addAction("滚轮直接缩放 (否则滚轮平移)");
  act_wheel_zoom_->setCheckable(true);
  act_wheel_zoom_->setChecked(root_canvas_->scroll_wheel_controls_zoom());
  act_modern_theme_ = debug_menu->addAction("现代浅色主题 (Modern Theme)");
  act_modern_theme_->setCheckable(true);
  act_modern_theme_->setChecked(root_canvas_->modern_theme_enabled());
  act_hud_ = debug_menu->addAction("显示性能诊断 HUD");
  act_hud_->setCheckable(true);
  act_hud_->setChecked(root_canvas_->hud_visible());
  act_sig_dims_ = debug_menu->addAction("Signal Dimensions (信号维度叠层)");
  act_sig_dims_->setCheckable(true);
  act_sig_dims_->setChecked(root_canvas_->show_signal_dimensions());
  act_hide_auto_names_ = debug_menu->addAction("Hide Automatic Block Names");
  act_hide_auto_names_->setCheckable(true);
  act_hide_auto_names_->setChecked(root_canvas_->hide_automatic_block_names());
  debug_menu->addSeparator();
  QAction* act_timing_legend =
      debug_menu->addAction("Timing Legend (Ctrl+J)...");
  debug_btn->setMenu(debug_menu);

  act_canvas_lock_ = new QAction(
      canvas::ui::MakeUiIcon(canvas::ui::UiIcon::kLockOpen),
      QStringLiteral("锁定画布"), this);
  act_canvas_lock_->setCheckable(true);
  act_canvas_lock_->setToolTip(
      QStringLiteral("锁定画布（只读浏览，禁止修改）"));

  toolbar->addWidget(compile_btn);
  toolbar->addWidget(sim_btn);
  toolbar->addWidget(timing_btn);
  toolbar->addWidget(debug_btn);

  auto* toolbar_spacer = new QWidget(toolbar);
  toolbar_spacer->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
  toolbar->addWidget(toolbar_spacer);
  toolbar->addSeparator();

  // Group 4: 视图与导出
  zoom_label_ = new QLabel("100%", toolbar);
  zoom_label_->setObjectName("zoomLabel");
  zoom_label_->setMinimumWidth(46);
  zoom_label_->setAlignment(Qt::AlignCenter);
  auto* fit_btn =
      make_icon_btn(canvas::ui::UiIcon::kFit, QStringLiteral("适应全部 (Space)"));
  auto* reset_btn = make_icon_btn(
      canvas::ui::UiIcon::kReset100, QStringLiteral("恢复 100% 缩放 (Space+0)"));
  auto* export_svg_btn = make_icon_btn(
      canvas::ui::UiIcon::kExportSvg, QStringLiteral("导出当前视口 SVG"));
  toolbar->addWidget(zoom_label_);
  toolbar->addWidget(fit_btn);
  toolbar->addWidget(reset_btn);
  toolbar->addWidget(export_svg_btn);

  BuildDocks();
  BuildMenuBar();
  ConnectCanvasSignals(root_canvas_);
  connect(tabs_, &QTabWidget::currentChanged, this, [this](int) {
    const QSignalBlocker guard(scale_combo_);
    active_preset_index_ = -1;
    scale_combo_->setCurrentIndex(-1);
    SyncToolbarFromActiveCanvas();
    RebuildBreadcrumbBar();
    SyncInspectorFromSelection();
    UpdateStatusSummary();
  });

  connect(scale_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, &MainWindow::OnScaleChanged);
  connect(clear_btn, &QToolButton::clicked, this, &MainWindow::OnClearCanvas);
  connect(open_btn, &QToolButton::clicked, this,
          &MainWindow::OnOpenProjectClicked);
  connect(save_btn, &QToolButton::clicked, this,
          &MainWindow::OnSaveProjectClicked);
  connect(undo_btn_, &QToolButton::clicked, this, [this]() {
    if (auto* c = active_canvas()) c->Undo();
  });
  connect(redo_btn_, &QToolButton::clicked, this, [this]() {
    if (auto* c = active_canvas()) c->Redo();
  });
  connect(fit_btn, &QToolButton::clicked, this, [this]() {
    if (auto* c = active_canvas()) c->FitAll();
  });
  connect(reset_btn, &QToolButton::clicked, this, [this]() {
    if (auto* c = active_canvas()) c->SetZoom100Percent();
  });
  connect(route_all_btn, &QToolButton::clicked, this, [this]() {
    if (auto* c = active_canvas()) c->RouteAll();
  });
  connect(arrange_btn, &QToolButton::clicked, this, [this]() {
    if (auto* c = active_canvas()) c->ArrangeSystemAutomatically();
  });
  connect(auto_route_btn_, &QToolButton::clicked, this, [this]() {
    if (auto* c = active_canvas()) c->AutoRouteSelection();
  });
  connect(timing_btn, &QToolButton::clicked, this, [this]() {
    if (auto* c = active_canvas()) c->OpenTimingLegendDialog();
  });
  connect(act_timing_legend, &QAction::triggered, this, [this]() {
    if (auto* c = active_canvas()) c->OpenTimingLegendDialog();
  });

  connect(compile_btn, &QToolButton::toggled, act_compile_, &QAction::setChecked);
  connect(act_compile_, &QAction::toggled, compile_btn, &QToolButton::setChecked);
  connect(act_compile_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetCompilationVisualPreviewEnabled(on);
  });
  connect(sim_btn, &QToolButton::toggled, act_sim_, &QAction::setChecked);
  connect(act_sim_, &QAction::toggled, sim_btn, &QToolButton::setChecked);
  connect(act_sim_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetSimulationVisualPreviewEnabled(on);
  });

  connect(act_wide_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetWideLinesPreviewEnabled(on);
  });
  connect(act_domains_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetPhysicalDomainsColorEnabled(on);
  });
  connect(act_sample_txt_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetSampleTimeTextPreviewEnabled(on);
  });
  connect(act_log_tp_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetLogAndTestpointOverlayEnabled(on);
  });
  connect(act_edit_diag_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetEditTimeDiagnosticsEnabled(on);
  });
  connect(act_sig_dims_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetShowSignalDimensions(on);
    SyncInspectorFromSelection();
  });
  connect(act_hide_auto_names_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetHideAutomaticBlockNames(on);
    SyncInspectorFromSelection();
  });
  connect(act_canvas_lock_, &QAction::toggled, this, [this](bool locked) {
    if (auto* c = active_canvas()) c->SetCanvasLocked(locked);
    SyncCanvasLockAction(locked, true);
    SyncInspectorFromSelection();
  });
  connect(act_marquee_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) {
      c->SetMarqueeSelectionPolicy(on ? MarqueeSelectionPolicy::kContainment
                                      : MarqueeSelectionPolicy::kIntersection);
    }
  });
  connect(act_nudging_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetEnableChannelNudging(on);
    SyncInspectorFromSelection();
  });
  connect(act_fallback_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetHighlightFallback(on);
  });
  connect(act_wheel_zoom_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetScrollWheelControlsZoom(on);
  });
  connect(act_modern_theme_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetModernThemeEnabled(on);
    SyncInspectorFromSelection();
  });
  connect(act_hud_, &QAction::toggled, this, [this](bool on) {
    if (auto* c = active_canvas()) c->SetHudVisible(on);
  });
  connect(export_svg_btn, &QToolButton::clicked, this,
          &MainWindow::OnExportSvgClicked);

  OnScaleChanged(scale_combo_->currentIndex());
  RebuildBreadcrumbBar();
  SyncInspectorFromSelection();
  UpdateStatusSummary();
}

CanvasWidget* MainWindow::active_canvas() const {
  if (tabs_) {
    if (auto* c = qobject_cast<CanvasWidget*>(tabs_->currentWidget())) {
      return c;
    }
  }
  return root_canvas_;
}

void MainWindow::SyncToolbarFromActiveCanvas() {
  CanvasWidget* c = active_canvas();
  if (!c) return;
  if (inspector_) {
    inspector_->SyncRouteMode(c->route_mode());
  }
  auto sync_action = [](QAction* act, bool val) {
    if (!act) return;
    const QSignalBlocker blocker(act);
    act->setChecked(val);
  };
  sync_action(act_nudging_, c->enable_channel_nudging());
  sync_action(act_fallback_, c->highlight_fallback());
  sync_action(act_wheel_zoom_, c->scroll_wheel_controls_zoom());
  sync_action(act_compile_, c->compilation_visual_preview_enabled());
  sync_action(act_sim_, c->simulation_visual_preview_enabled());
  sync_action(act_wide_, c->wide_lines_preview_enabled());
  sync_action(act_domains_, c->physical_domains_color_enabled());
  sync_action(act_sample_txt_, c->sample_time_text_preview_enabled());
  sync_action(act_log_tp_, c->log_testpoint_overlay_enabled());
  sync_action(act_edit_diag_, c->edit_time_diagnostics_enabled());
  sync_action(act_marquee_,
              c->marquee_selection_policy() ==
                  MarqueeSelectionPolicy::kContainment);
  sync_action(act_modern_theme_, c->modern_theme_enabled());
  sync_action(act_hud_, c->hud_visible());
  sync_action(act_minimap_auto_,
              c->minimap_mode() == canvas::core::MinimapMode::kAuto);
  sync_action(act_minimap_always_,
              c->minimap_mode() == canvas::core::MinimapMode::kAlways);
  sync_action(act_minimap_off_,
              c->minimap_mode() == canvas::core::MinimapMode::kOff);
  sync_action(act_sig_dims_, c->show_signal_dimensions());
  sync_action(act_hide_auto_names_, c->hide_automatic_block_names());
  SyncCanvasLockAction(c->is_canvas_locked(), true);
}

void MainWindow::SyncCanvasLockAction(bool locked, bool force) {
  if (!act_canvas_lock_) return;
  if (!force && locked == last_canvas_locked_ &&
      act_canvas_lock_->isChecked() == locked) {
    return;
  }
  last_canvas_locked_ = locked;
  const QSignalBlocker blocker(act_canvas_lock_);
  act_canvas_lock_->setChecked(locked);
  act_canvas_lock_->setIcon(canvas::ui::MakeUiIcon(
      locked ? canvas::ui::UiIcon::kLock : canvas::ui::UiIcon::kLockOpen));
  act_canvas_lock_->setToolTip(
      locked ? QStringLiteral("画布已锁定（点击解锁恢复编辑）")
             : QStringLiteral("锁定画布（只读浏览，禁止修改）"));
}

void MainWindow::ConnectCanvasSignals(CanvasWidget* c) {
  connect(c, &CanvasWidget::StatusChanged, this,
          &MainWindow::UpdateStatusSummary);
  connect(c, &CanvasWidget::StatusMessageRequested, this,
          [this, c](const QString& msg) {
            if (c != active_canvas() || msg.isEmpty()) return;
            status_bar_timer_.restart();
            statusBar()->showMessage(msg, 4000);
          });
  connect(c, &CanvasWidget::AboutToSavePage, this, [this, c]() {
    if (inspector_) inspector_->CommitFocusedText(c);
  });
  connect(c, &CanvasWidget::SelectionChanged, this,
          &MainWindow::SyncInspectorFromSelection);
  connect(c, &CanvasWidget::HierarchyChanged, this,
          &MainWindow::RefreshModelBrowser);
  connect(c, &CanvasWidget::HierarchyChanged, this,
          &MainWindow::SyncInspectorFromSelection);
  connect(c, &CanvasWidget::BreadcrumbChanged, this,
          &MainWindow::RebuildBreadcrumbBar);
  connect(c, &CanvasWidget::OpenSubsystemInNewTabRequested, this,
          &MainWindow::OnOpenSubsystemInNewTab);
  connect(c, &CanvasWidget::OpenSubsystemInNewWindowRequested, this,
          &MainWindow::OnOpenSubsystemInNewWindow);
  connect(c, &CanvasWidget::ToggleExplorerBarRequested, this, [this, c]() {
    if (c != active_canvas()) return;
    if (explorer_bar_) explorer_bar_->setVisible(!explorer_bar_->isVisible());
  });
  connect(c, &CanvasWidget::ToggleModelBrowserRequested, this, [this, c]() {
    if (c != active_canvas()) return;
    if (model_browser_dock_) {
      model_browser_dock_->setVisible(!model_browser_dock_->isVisible());
    }
  });
}

void MainWindow::RefreshModelBrowser() {
  if (QObject* src = sender()) {
    if (auto* cw = qobject_cast<CanvasWidget*>(src);
        cw && cw != active_canvas()) {
      return;
    }
  }
  CanvasWidget* c = active_canvas();
  if (model_browser_ && c) {
    model_browser_->SetHierarchy(c->BuildHierarchyTreeNodes(),
                                 c->current_page_id());
  }
}

void MainWindow::RebuildBreadcrumbBar() {
  if (QObject* src = sender()) {
    if (auto* cw = qobject_cast<CanvasWidget*>(src);
        cw && cw != active_canvas()) {
      return;
    }
  }
  if (!breadcrumb_layout_) return;
  while (QLayoutItem* item = breadcrumb_layout_->takeAt(0)) {
    if (QWidget* w = item->widget()) w->deleteLater();
    delete item;
  }
  CanvasWidget* c = active_canvas();
  const auto segs = c->BreadcrumbSegments();
  for (int i = 0; i < static_cast<int>(segs.size()); ++i) {
    if (i > 0) {
      auto* sep = new QLabel(QStringLiteral("›"), explorer_bar_);
      sep->setStyleSheet("color: #94a3b8; font-size: 12px;");
      breadcrumb_layout_->addWidget(sep);
    }
    auto* btn = new QPushButton(segs[static_cast<std::size_t>(i)].second,
                                explorer_bar_);
    btn->setSizePolicy(QSizePolicy::Minimum, QSizePolicy::Fixed);
    if (i == 0) {
      btn->setIcon(canvas::ui::MakeUiIcon(canvas::ui::UiIcon::kBreadcrumbModel));
      btn->setIconSize(QSize(14, 14));
    }
    if (i + 1 == static_cast<int>(segs.size())) {
      btn->setStyleSheet(
          "QPushButton { border: none; border-radius: 4px; padding: 3px 8px; "
          "font-size: 12px; font-weight: 600; color: #0f172a; background: transparent; }"
          "QPushButton:hover { background: #e2e8f0; color: #0072bd; }");
    }
    btn->adjustSize();
    connect(btn, &QPushButton::clicked, this, [this, i]() {
      if (auto* c = active_canvas()) c->NavigateToPageIndex(i);
    });
    breadcrumb_layout_->addWidget(btn);
  }
  breadcrumb_layout_->addStretch(1);
  RefreshModelBrowser();
}

void MainWindow::OnOpenSubsystemInNewTab(localroute::Id block_id) {
  if (QObject* src = sender()) {
    if (auto* cw = qobject_cast<CanvasWidget*>(src);
        cw && cw != active_canvas()) {
      return;
    }
  }
  CanvasWidget* cur = active_canvas();
  if (!cur) return;
  QString name;
  auto* tab_canvas = new CanvasWidget(tabs_);
  tab_canvas->BindConfigService(config_service_);
  if (!cur->CopySubsystemTo(block_id, tab_canvas, &name)) {
    delete tab_canvas;
    return;
  }
  ConnectCanvasSignals(tab_canvas);
  const int idx = tabs_->addTab(tab_canvas, name);
  tabs_->setCurrentIndex(idx);
}

void MainWindow::OnOpenSubsystemInNewWindow(localroute::Id block_id) {
  if (QObject* src = sender()) {
    if (auto* cw = qobject_cast<CanvasWidget*>(src);
        cw && cw != active_canvas()) {
      return;
    }
  }
  CanvasWidget* cur = active_canvas();
  if (!cur) return;
  QString name;
  auto* win = new MainWindow(0, config_service_);
  if (!cur->CopySubsystemTo(block_id, win->canvas_widget(), &name)) {
    delete win;
    return;
  }
  win->setAttribute(Qt::WA_DeleteOnClose);
  win->setWindowTitle(QString("Subsystem: %1").arg(name));
  win->show();
}

void MainWindow::OnScaleChanged(int index) {
  CanvasWidget* c = active_canvas();
  if (!c || !scale_combo_ || index < 0) return;
  if (!ConfirmReplacement(c)) {
    const QSignalBlocker guard(scale_combo_);
    scale_combo_->setCurrentIndex(active_preset_index_);
    return;
  }
  active_preset_index_ = index;
  const int val = scale_combo_->itemData(index).toInt();
  if (val == -1) c->LoadPresetParallelBundle();
  else if (val == -2) c->LoadPresetCascade();
  else if (val == -3) c->LoadPresetModelingShowcase();
  else if (val == -4) c->LoadPresetBoostConverter();
  else if (val == -5) c->LoadPresetBoostClosedLoop();
  else if (val == -6) c->LoadPresetThreePhaseAndIsolation();
  else if (val == -7) c->LoadPresetIeee9BusWithFault();
  else if (val == -8) c->LoadPresetSubstation32Bay();
  else if (val == -9) c->LoadPresetDoubleBusbarWithCoupler();
  else if (val == -10) c->LoadPresetPowerGridHybridControl();
  else if (val == -11) c->LoadPresetProvincialGrid3000();
  else if (val == -12) c->LoadPresetRealProvincialGrid1338();
  else c->LoadTopology(static_cast<unsigned>(val));
  SyncToolbarFromActiveCanvas();
  SyncInspectorFromSelection();
  UpdateStatusSummary();
}

void MainWindow::OnClearCanvas() {
  CanvasWidget* c = active_canvas();
  if (!c || !ConfirmReplacement(c)) return;
  active_preset_index_ = 0;
  const QSignalBlocker blocker(scale_combo_);
  scale_combo_->setCurrentIndex(0);
  c->LoadTopology(0);
  SyncToolbarFromActiveCanvas();
  SyncInspectorFromSelection();
  UpdateStatusSummary();
}

void MainWindow::OnOpenProjectClicked() {
  QPointer<CanvasWidget> c = active_canvas();
  if (!c) return;
  const QString path = QFileDialog::getOpenFileName(
      this, "打开模型工程", c->project_path(), "Canvas Project (*.json)");
  if (!c || path.isEmpty() || !CheckTarget(c, path) || !ConfirmReplacement(c) ||
      !c) {
    return;
  }
  std::string err;
  if (c->LoadProjectFile(path, &err)) {
    const QSignalBlocker blocker(scale_combo_);
    active_preset_index_ = -1;
    scale_combo_->setCurrentIndex(-1);
    SyncToolbarFromActiveCanvas();
    SyncInspectorFromSelection();
    UpdateStatusSummary();
    RefreshModelBrowser();
  } else {
    QMessageBox::warning(this, "打开失败", QString::fromStdString(err));
  }
}

bool MainWindow::IsProjectFileReadOnly(const QString& path) {
  if (path.isEmpty()) return false;
  const QFileInfo info(path);
  return info.exists() && !info.isWritable();
}

bool MainWindow::MakeWritableAndSaveProject(
    CanvasWidget* canvas, const QString& path, std::string* error,
    canvas::core::ProjectSaveFailure* failure) {
  if (!canvas || path.isEmpty()) {
    if (failure) *failure = canvas::core::ProjectSaveFailure::kInvalidProject;
    if (error) *error = "invalid project save target";
    return false;
  }
  QFile f(path);
  const bool existed = f.exists();
  const QFileDevice::Permissions orig_perms =
      existed ? f.permissions() : QFileDevice::Permissions();
  if (existed &&
      !f.setPermissions(orig_perms | QFileDevice::WriteOwner |
                        QFileDevice::WriteUser)) {
    if (failure) *failure = canvas::core::ProjectSaveFailure::kDestination;
    if (error) *error = "permissions: " + f.errorString().toStdString();
    return false;
  }
  const bool ok = canvas->SaveProjectFile(path, error, failure);
  if (!ok && existed) {
    f.setPermissions(orig_perms);
  }
  return ok;
}

QString MainWindow::ChooseSavePath(const QString& current) {
  return QFileDialog::getSaveFileName(
      this, "保存模型工程",
      current.isEmpty() ? QStringLiteral("canvas_project.json") : current,
      "Canvas Project (*.json)");
}

void MainWindow::ShowProjectError(const QString& message) {
  QMessageBox::warning(this, QStringLiteral("工程操作失败"), message);
}

bool MainWindow::CheckTarget(CanvasWidget* canvas, const QString& path) {
  if (!QFileInfo::exists(path)) return true;
  const QFileInfo target(path);
  for (auto* widget : QApplication::topLevelWidgets()) {
    auto* win = qobject_cast<MainWindow*>(widget);
    if (!win || !win->tabs_) continue;
    for (int i = 0; i < win->tabs_->count(); ++i) {
      auto* other = qobject_cast<CanvasWidget*>(win->tabs_->widget(i));
      if (other && other != canvas && !other->project_path().isEmpty() &&
          QFileInfo(other->project_path()) == target) {
        ShowProjectError(
            QStringLiteral("文件已在其他标签页中打开，请选择其他文件。"));
        return false;
      }
    }
  }
  return true;
}

bool MainWindow::AskToSaveElsewhere(const QString& path,
                                    const std::string& error) {
  QMessageBox box(QMessageBox::Warning, QStringLiteral("保存失败"), QString(),
                  QMessageBox::Cancel, this);
  box.setTextFormat(Qt::PlainText);
  box.setText(QStringLiteral("无法保存工程：%1").arg(path));
  box.setInformativeText(QStringLiteral(
      "当前编辑仍保留。请检查文件是否被占用、目录权限和磁盘空间，"
      "或另存到其他位置。"));
  box.setDetailedText(QString::fromStdString(error));
  auto* another =
      box.addButton(QStringLiteral("另存为..."), QMessageBox::ActionRole);
  box.setDefaultButton(QMessageBox::Cancel);
  box.exec();
  return box.clickedButton() == another;
}

bool MainWindow::SaveCanvas(CanvasWidget* canvas, bool save_as) {
  QPointer<CanvasWidget> target(canvas);
  if (!target) return false;
  if (inspector_) inspector_->CommitFocusedText(target);
  target->FinishPendingEdits();
  QString path = target->project_path();
  for (;;) {
    if (save_as || path.isEmpty()) path = ChooseSavePath(path);
    if (!target || path.isEmpty() || !CheckTarget(target, path)) return false;
    const bool read_only = IsProjectFileReadOnly(path);
    if (read_only) {
      QMessageBox box(QMessageBox::Warning, QStringLiteral("文件为只读"),
                      QStringLiteral("无法直接覆盖保存：%1").arg(path),
                      QMessageBox::Cancel, this);
      auto* writable = box.addButton(QStringLiteral("设为可写并保存"),
                                     QMessageBox::AcceptRole);
      auto* another =
          box.addButton(QStringLiteral("另存为..."), QMessageBox::ActionRole);
      box.exec();
      if (!target) return false;
      if (box.clickedButton() == another) {
        save_as = true;
        continue;
      }
      if (box.clickedButton() != writable) return false;
    }
    std::string error;
    canvas::core::ProjectSaveFailure failure;
    const bool ok =
        read_only ? MakeWritableAndSaveProject(target, path, &error, &failure)
                  : target->SaveProjectFile(path, &error, &failure);
    UpdateStatusSummary();
    if (!target) return false;
    if (ok) return !target->is_project_dirty();
    if (failure != canvas::core::ProjectSaveFailure::kDestination) {
      ShowProjectError(QString::fromStdString(error));
      return false;
    }
    // This may be a background tab being closed; keep the same canvas.
    if (!AskToSaveElsewhere(path, error) || !target) return false;
    save_as = true;
  }
}

void MainWindow::OnSaveProjectClicked() { SaveCanvas(active_canvas()); }

void MainWindow::OnSaveProjectAsClicked() { SaveCanvas(active_canvas(), true); }

void MainWindow::OnExportSvgClicked() {
  const QString path = QFileDialog::getSaveFileName(
      this, "导出当前视口 SVG", "viewport_routes.svg", "SVG Files (*.svg)");
  if (path.isEmpty()) return;
  CanvasWidget* c = active_canvas();
  if (!c) return;
  if (!c->ExportViewportSvg(path)) {
    QMessageBox::warning(this, "导出失败", "无法写入 SVG 文件到所选路径。");
  }
}

void MainWindow::SyncInspectorFromSelection() {
  if (QObject* src = sender()) {
    if (auto* cw = qobject_cast<CanvasWidget*>(src);
        cw && cw != active_canvas()) {
      return;
    }
  }
  if (inspector_) {
    inspector_->SyncFromCanvas(active_canvas());
  }
}

void MainWindow::UpdateStatusSummary() {
  if (QObject* src = sender()) {
    if (auto* cw = qobject_cast<CanvasWidget*>(src);
        cw && cw != active_canvas()) {
      return;
    }
  }
  CanvasWidget* c = active_canvas();
  const bool can_undo = c->can_undo();
  const bool can_redo = c->can_redo();
  const bool can_auto_route =
      (c->selected_block_count() > 0 || c->selected_conn_count() > 0);
  if (undo_btn_ && can_undo != last_can_undo_) {
    last_can_undo_ = can_undo;
    undo_btn_->setEnabled(can_undo);
  }
  if (redo_btn_ && can_redo != last_can_redo_) {
    last_can_redo_ = can_redo;
    redo_btn_->setEnabled(can_redo);
  }
  if (auto_route_btn_ && can_auto_route != last_can_auto_route_) {
    last_can_auto_route_ = can_auto_route;
    auto_route_btn_->setEnabled(can_auto_route);
  }
  if (inspector_) {
    inspector_->SyncRouteMode(c->route_mode());
  }
  auto sync_mode_act = [](QAction* act, bool val) {
    if (!act || act->isChecked() == val) return;
    const QSignalBlocker blocker(act);
    act->setChecked(val);
  };
  sync_mode_act(act_minimap_auto_,
                c->minimap_mode() == canvas::core::MinimapMode::kAuto);
  sync_mode_act(act_minimap_always_,
                c->minimap_mode() == canvas::core::MinimapMode::kAlways);
  sync_mode_act(act_minimap_off_,
                c->minimap_mode() == canvas::core::MinimapMode::kOff);
  sync_mode_act(act_nudging_, c->enable_channel_nudging());
  sync_mode_act(act_hud_, c->hud_visible());
  sync_mode_act(act_sig_dims_, c->show_signal_dimensions());
  sync_mode_act(act_hide_auto_names_, c->hide_automatic_block_names());
  SyncCanvasLockAction(c->is_canvas_locked(), false);
  const int zoom_pct = static_cast<int>(std::lround(c->zoom() * 100.0));
  if (zoom_label_ && zoom_pct != last_zoom_pct_) {
    last_zoom_pct_ = zoom_pct;
    zoom_label_->setText(QString("%1%").arg(zoom_pct));
  }
  const QString base_title =
      QStringLiteral("Local Orthogonal Router - Block Diagram Workbench");
  const QString dirty_mark =
      c->is_project_dirty() ? QStringLiteral(" *") : QString();
  const QString next_title = base_title + dirty_mark;
  if (next_title != last_window_title_) {
    last_window_title_ = next_title;
    setWindowTitle(next_title);
  }
  const unsigned blocks = c->block_count();
  const unsigned conns = c->conn_count();
  const bool metrics_changed =
      (blocks != last_status_blocks_ || conns != last_status_conns_ ||
       zoom_pct != last_status_zoom_pct_);
  if (metrics_changed || !status_bar_timer_.isValid() ||
      status_bar_timer_.elapsed() >= 80) {
    last_status_blocks_ = blocks;
    last_status_conns_ = conns;
    last_status_zoom_pct_ = zoom_pct;
    status_bar_timer_.restart();
    statusBar()->showMessage(
        QString("缩放 %1% | %2 模块 / %3 连线 | Route %4 ms (P99 %5 ms) | "
                "Paint %6 ms | Ctrl+. 快速插入 | ? 快捷键提示")
            .arg(zoom_pct)
            .arg(blocks)
            .arg(conns)
            .arg(c->last_route_ms(), 0, 'f', 3)
            .arg(c->RouteP99Ms(), 0, 'f', 3)
            .arg(c->last_paint_ms(), 0, 'f', 3));
  }
}

QMessageBox::StandardButton MainWindow::AskToSave(CanvasWidget* canvas) {
  const QString name = canvas->project_path().isEmpty()
                           ? tabs_->tabText(tabs_->indexOf(canvas))
                           : canvas->project_path();
  return QMessageBox::warning(
      this, QStringLiteral("未保存的更改"),
      QStringLiteral("是否保存对「%1」的修改？").arg(name),
      QMessageBox::Save | QMessageBox::Discard | QMessageBox::Cancel,
      QMessageBox::Save);
}

bool MainWindow::ConfirmReplacement(CanvasWidget* canvas) {
  QPointer<CanvasWidget> target(canvas);
  if (!target) return false;
  if (inspector_) inspector_->CommitFocusedText(target);
  target->FinishPendingEdits();
  if (!target->is_project_dirty()) return true;
  const auto choice = AskToSave(target);
  if (!target) return choice == QMessageBox::Discard;
  return choice == QMessageBox::Discard ||
         (choice == QMessageBox::Save && SaveCanvas(target));
}

void MainWindow::closeEvent(QCloseEvent* event) {
  for (int i = 0; i < tabs_->count(); ++i) {
    auto* c = qobject_cast<CanvasWidget*>(tabs_->widget(i));
    if (c && !ConfirmReplacement(c)) {
      event->ignore();
      return;
    }
  }
  QMainWindow::closeEvent(event);
}
