#include "main_window.h"

#include <QAction>
#include <QFileDialog>
#include <QFrame>
#include <QHBoxLayout>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QPainter>
#include <QPainterPath>
#include <QPixmap>
#include <QSignalBlocker>
#include <QStatusBar>
#include <QTabBar>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>
#include <cmath>

namespace {

enum class ToolbarGlyph {
  kNew,
  kOpen,
  kSave,
  kUndo,
  kRedo,
  kAutoRoute,
  kRouteAll,
  kCompile,
  kSim,
  kTiming,
  kFit,
  kReset100,
  kExportSvg,
};

QIcon MakeToolbarIcon(ToolbarGlyph glyph, const QColor& stroke = QColor(51, 65, 85)) {
  QPixmap pm(32, 32);
  pm.setDevicePixelRatio(2.0);
  pm.fill(Qt::transparent);
  QPainter p(&pm);
  p.setRenderHint(QPainter::Antialiasing, true);
  QPen pen(stroke, 1.4, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
  p.setPen(pen);
  p.setBrush(Qt::NoBrush);

  switch (glyph) {
    case ToolbarGlyph::kNew:
      p.drawRect(3, 2, 10, 12);
      p.drawLine(8, 6, 8, 10);
      p.drawLine(6, 8, 10, 8);
      break;
    case ToolbarGlyph::kOpen:
      p.drawRoundedRect(2, 4, 12, 9, 1.5, 1.5);
      p.drawLine(2, 6, 7, 6);
      break;
    case ToolbarGlyph::kSave:
      p.drawRect(2, 2, 12, 12);
      p.fillRect(QRectF(4.5, 2.5, 7, 4), stroke);
      p.drawRect(4, 9, 8, 5);
      break;
    case ToolbarGlyph::kUndo:
      p.drawArc(4, 5, 9, 8, 0, 180 * 16);
      p.drawLine(4, 8, 2, 5);
      p.drawLine(4, 8, 7, 6);
      break;
    case ToolbarGlyph::kRedo:
      p.drawArc(3, 5, 9, 8, 0, 180 * 16);
      p.drawLine(12, 8, 14, 5);
      p.drawLine(12, 8, 9, 6);
      break;
    case ToolbarGlyph::kAutoRoute:
      p.drawLine(2, 4, 7, 4);
      p.drawLine(7, 4, 7, 12);
      p.drawLine(7, 12, 14, 12);
      p.drawEllipse(QPointF(2.5, 4), 1.3, 1.3);
      p.drawEllipse(QPointF(13.5, 12), 1.3, 1.3);
      break;
    case ToolbarGlyph::kRouteAll:
      p.drawRect(2, 2, 4, 4);
      p.drawRect(10, 10, 4, 4);
      p.drawLine(6, 4, 8, 4);
      p.drawLine(8, 4, 8, 12);
      p.drawLine(8, 12, 10, 12);
      break;
    case ToolbarGlyph::kCompile:
      p.drawPolygon(QPolygonF({QPointF(8, 2), QPointF(14, 8), QPointF(8, 14),
                               QPointF(2, 8)}));
      break;
    case ToolbarGlyph::kSim:
      p.setBrush(QColor(37, 99, 235));
      p.setPen(Qt::NoPen);
      p.drawPolygon(QPolygonF({QPointF(4, 2.5), QPointF(13, 8), QPointF(4, 13.5)}));
      break;
    case ToolbarGlyph::kTiming:
      p.drawEllipse(2, 2, 12, 12);
      p.drawLine(8, 8, 8, 4);
      p.drawLine(8, 8, 11, 10);
      break;
    case ToolbarGlyph::kFit:
      p.drawLine(2, 5, 2, 2);
      p.drawLine(2, 2, 5, 2);
      p.drawLine(11, 2, 14, 2);
      p.drawLine(14, 2, 14, 5);
      p.drawLine(2, 11, 2, 14);
      p.drawLine(2, 14, 5, 14);
      p.drawLine(14, 11, 14, 14);
      p.drawLine(11, 14, 14, 14);
      break;
    case ToolbarGlyph::kReset100:
      p.drawRect(3, 3, 10, 10);
      p.drawEllipse(QPointF(8, 8), 2.0, 2.0);
      break;
    case ToolbarGlyph::kExportSvg:
      p.drawRect(2, 4, 12, 10);
      p.drawLine(8, 10, 8, 2);
      p.drawLine(QPointF(5.5, 4.5), QPointF(8.0, 2.0));
      p.drawLine(QPointF(10.5, 4.5), QPointF(8.0, 2.0));
      break;
  }
  return QIcon(pm);
}

}  // namespace

MainWindow::MainWindow(int initial_scale,
                       canvas::core::ConfigService* config_service,
                       QWidget* parent)
    : QMainWindow(parent), config_service_(config_service) {
  setWindowTitle("Local Orthogonal Router - Block Diagram Workbench");
  resize(1520, 920);
  setDockOptions(QMainWindow::AnimatedDocks | QMainWindow::AllowNestedDocks);
  setStyleSheet(
      "QMainWindow { background: #f1f5f9; }"
      "QMenuBar { background: #ffffff; border-bottom: 1px solid #e2e8f0; "
      "padding: 2px 6px; font-size: 12px; color: #1e293b; }"
      "QMenuBar::item { padding: 4px 10px; border-radius: 4px; }"
      "QMenuBar::item:selected { background: #e2e8f0; }"
      "QMenu { background: #ffffff; border: 1px solid #cbd5e1; padding: 4px; }"
      "QMenu::item { padding: 5px 22px 5px 12px; border-radius: 3px; font-size: 12px; }"
      "QMenu::item:selected { background: #eff6ff; color: #1d4ed8; }"
      "QDockWidget { font-size: 12px; font-weight: 600; color: #1e293b; }"
      "QDockWidget::title { background: #e2e8f0; padding: 5px 8px; "
      "border-bottom: 1px solid #cbd5e1; }"
      "QTabWidget::pane { border: none; }"
      "QTabBar::tab { background: #e2e8f0; color: #475569; padding: 6px 14px; "
      "margin-right: 2px; border-top-left-radius: 5px; border-top-right-radius: 5px; "
      "font-size: 12px; }"
      "QTabBar::tab:selected { background: #ffffff; color: #0f172a; font-weight: 600; }"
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
    if (index > 0) {
      QWidget* w = tabs_->widget(index);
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
  toolbar->setContextMenuPolicy(Qt::PreventContextMenu);
  toolbar->setStyleSheet(
      "QToolBar { background: #f8fafc; border-bottom: 1px solid #cbd5e1; "
      "padding: 4px 8px; }"
      "QLabel { color: #475569; font-size: 12px; font-weight: 500; }"
      "QLabel#zoomLabel { background: #ffffff; border: 1px solid #cbd5e1; "
      "border-radius: 4px; padding: 0 8px; min-height: 24px; color: #0f172a; "
      "font-weight: 600; }"
      "QComboBox, QPushButton, QToolButton { min-height: 24px; padding: 0 8px; "
      "border: 1px solid #cbd5e1; border-radius: 4px; background: #ffffff; "
      "color: #1e293b; font-size: 12px; }"
      "QPushButton:hover, QToolButton:hover { background: #edf2f7; }"
      "QPushButton:checked, QToolButton:checked { background: #dbeafe; "
      "border-color: #60a5fa; color: #1d4ed8; }"
      "QPushButton#primaryActionBtn { background: #eff6ff; border-color: "
      "#93c5fd; color: #1d4ed8; font-weight: 600; }");

  auto* bar_host = new QWidget(toolbar);
  auto* bar_layout = new QHBoxLayout(bar_host);
  bar_layout->setContentsMargins(0, 0, 0, 0);
  bar_layout->setSpacing(5);

  auto add_divider = [&]() {
    auto* line = new QFrame(bar_host);
    line->setFrameShape(QFrame::VLine);
    line->setFrameShadow(QFrame::Plain);
    line->setFixedHeight(20);
    line->setStyleSheet("color: #cbd5e1; margin: 0 3px;");
    bar_layout->addWidget(line);
  };

  // Group 1: 工程文件与预设场景
  auto* open_btn =
      new QPushButton(MakeToolbarIcon(ToolbarGlyph::kOpen), "打开", bar_host);
  open_btn->setShortcut(QKeySequence(QStringLiteral("Ctrl+O")));
  auto* save_btn =
      new QPushButton(MakeToolbarIcon(ToolbarGlyph::kSave), "保存", bar_host);
  save_btn->setShortcut(QKeySequence(QStringLiteral("Ctrl+S")));
  auto* clear_btn =
      new QPushButton(MakeToolbarIcon(ToolbarGlyph::kNew), "新建空白", bar_host);

  scale_combo_ = new QComboBox(bar_host);
  scale_combo_->setMinimumWidth(168);
  scale_combo_->addItem("0 模块 (空白画布)", 0);
  scale_combo_->addItem("建模工作台全特性演示", -3);
  scale_combo_->addItem("预设: B1-B2 10线平行对连", -1);
  scale_combo_->addItem("预设: B9/B3/B8 级联布线", -2);
  scale_combo_->addItem("1,000 模块 (2k 线)", 1000);
  scale_combo_->addItem("3,000 模块 (6k 线)", 3000);
  scale_combo_->addItem("5,000 模块 (10k 线)", 5000);
  scale_combo_->addItem("10,000 模块 (20k 线)", 10000);
  const int init_idx = scale_combo_->findData(initial_scale);
  scale_combo_->setCurrentIndex(init_idx >= 0 ? init_idx : 1);

  bar_layout->addWidget(open_btn);
  bar_layout->addWidget(save_btn);
  bar_layout->addWidget(clear_btn);
  bar_layout->addWidget(scale_combo_);
  add_divider();

  // Group 2: 编辑与整理
  undo_btn_ =
      new QPushButton(MakeToolbarIcon(ToolbarGlyph::kUndo), "撤销", bar_host);
  redo_btn_ =
      new QPushButton(MakeToolbarIcon(ToolbarGlyph::kRedo), "重做", bar_host);
  auto_route_btn_ = new QPushButton(
      MakeToolbarIcon(ToolbarGlyph::kAutoRoute, QColor(29, 78, 216)),
      "整理选中", bar_host);
  auto_route_btn_->setObjectName("primaryActionBtn");
  auto* route_all_btn = new QPushButton(
      MakeToolbarIcon(ToolbarGlyph::kRouteAll), "全图重布", bar_host);
  bar_layout->addWidget(undo_btn_);
  bar_layout->addWidget(redo_btn_);
  bar_layout->addWidget(auto_route_btn_);
  bar_layout->addWidget(route_all_btn);
  add_divider();

  // Group 3: 模型调试与视觉覆盖
  mode_combo_ = new QComboBox(bar_host);
  mode_combo_->addItem("Sync (同步)",
                       static_cast<int>(CanvasWidget::RouteMode::kSync));
  mode_combo_->addItem("Async (异步)",
                       static_cast<int>(CanvasWidget::RouteMode::kAsync));
  auto* compile_btn = new QPushButton(
      MakeToolbarIcon(ToolbarGlyph::kCompile), "编译视图态", bar_host);
  compile_btn->setCheckable(true);
  auto* sim_btn = new QPushButton(
      MakeToolbarIcon(ToolbarGlyph::kSim), "端口值预览", bar_host);
  sim_btn->setCheckable(true);
  auto* timing_btn = new QPushButton(
      MakeToolbarIcon(ToolbarGlyph::kTiming), "Timing Legend", bar_host);
  auto* debug_btn = new QToolButton(bar_host);
  debug_btn->setText("调试选项 ▾");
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
  act_domains_->setChecked(true);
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
  act_preserve_align_ =
      debug_menu->addAction("Preserve Alignment (保持直线对齐)");
  act_preserve_align_->setCheckable(true);
  act_preserve_align_->setChecked(root_canvas_->preserve_alignment_enabled());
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
  debug_menu->addSeparator();
  QAction* act_timing_legend =
      debug_menu->addAction("Timing Legend (Ctrl+J)...");
  debug_btn->setMenu(debug_menu);

  bar_layout->addWidget(mode_combo_);
  bar_layout->addWidget(compile_btn);
  bar_layout->addWidget(sim_btn);
  bar_layout->addWidget(timing_btn);
  bar_layout->addWidget(debug_btn);
  bar_layout->addStretch(1);
  add_divider();

  // Group 4: 视图与导出
  zoom_label_ = new QLabel("100%", bar_host);
  zoom_label_->setObjectName("zoomLabel");
  zoom_label_->setMinimumWidth(52);
  zoom_label_->setAlignment(Qt::AlignCenter);
  auto* fit_btn =
      new QPushButton(MakeToolbarIcon(ToolbarGlyph::kFit), "Fit", bar_host);
  auto* reset_btn =
      new QPushButton(MakeToolbarIcon(ToolbarGlyph::kReset100), "100%", bar_host);
  auto* export_svg_btn =
      new QPushButton(MakeToolbarIcon(ToolbarGlyph::kExportSvg), "导出 SVG", bar_host);
  bar_layout->addWidget(zoom_label_);
  bar_layout->addWidget(fit_btn);
  bar_layout->addWidget(reset_btn);
  bar_layout->addWidget(export_svg_btn);

  toolbar->addWidget(bar_host);
  BuildDocks();
  BuildMenuBar();
  ConnectCanvasSignals(root_canvas_);
  connect(tabs_, &QTabWidget::currentChanged, this, [this](int) {
    SyncToolbarFromActiveCanvas();
    RebuildBreadcrumbBar();
    SyncInspectorFromSelection();
    UpdateStatusSummary();
  });

  connect(scale_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, &MainWindow::OnScaleChanged);
  connect(clear_btn, &QPushButton::clicked, this, &MainWindow::OnClearCanvas);
  connect(open_btn, &QPushButton::clicked, this,
          &MainWindow::OnOpenProjectClicked);
  connect(save_btn, &QPushButton::clicked, this,
          &MainWindow::OnSaveProjectClicked);
  connect(mode_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, &MainWindow::OnModeChanged);
  connect(undo_btn_, &QPushButton::clicked, this,
          [this]() { active_canvas()->Undo(); });
  connect(redo_btn_, &QPushButton::clicked, this,
          [this]() { active_canvas()->Redo(); });
  connect(fit_btn, &QPushButton::clicked, this,
          [this]() { active_canvas()->FitAll(); });
  connect(reset_btn, &QPushButton::clicked, this,
          [this]() { active_canvas()->SetZoom100Percent(); });
  connect(route_all_btn, &QPushButton::clicked, this,
          [this]() { active_canvas()->RouteAll(); });
  connect(auto_route_btn_, &QPushButton::clicked, this,
          [this]() { active_canvas()->AutoRouteSelection(); });
  connect(timing_btn, &QPushButton::clicked, this,
          [this]() { active_canvas()->OpenTimingLegendDialog(); });
  connect(act_timing_legend, &QAction::triggered, this,
          [this]() { active_canvas()->OpenTimingLegendDialog(); });

  connect(compile_btn, &QPushButton::toggled, act_compile_, &QAction::setChecked);
  connect(act_compile_, &QAction::toggled, compile_btn, &QPushButton::setChecked);
  connect(act_compile_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetCompilationVisualPreviewEnabled(on);
  });
  connect(sim_btn, &QPushButton::toggled, act_sim_, &QAction::setChecked);
  connect(act_sim_, &QAction::toggled, sim_btn, &QPushButton::setChecked);
  connect(act_sim_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetSimulationVisualPreviewEnabled(on);
  });

  connect(act_wide_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetWideLinesPreviewEnabled(on);
  });
  connect(act_domains_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetPhysicalDomainsColorEnabled(on);
  });
  connect(act_sample_txt_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetSampleTimeTextPreviewEnabled(on);
  });
  connect(act_log_tp_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetLogAndTestpointOverlayEnabled(on);
  });
  connect(act_edit_diag_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetEditTimeDiagnosticsEnabled(on);
  });
  connect(act_marquee_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetMarqueeSelectionPolicy(
        on ? MarqueeSelectionPolicy::kContainment
           : MarqueeSelectionPolicy::kIntersection);
  });
  connect(act_preserve_align_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetPreserveAlignmentEnabled(on);
  });
  connect(act_nudging_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetEnableChannelNudging(on);
  });
  connect(act_fallback_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetHighlightFallback(on);
  });
  connect(act_wheel_zoom_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetScrollWheelControlsZoom(on);
  });
  connect(act_modern_theme_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetModernThemeEnabled(on);
  });
  connect(act_hud_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetHudVisible(on);
  });
  connect(export_svg_btn, &QPushButton::clicked, this,
          &MainWindow::OnExportSvgClicked);

  OnScaleChanged(scale_combo_->currentIndex());
  RebuildBreadcrumbBar();
  SyncInspectorFromSelection();
  UpdateStatusSummary();
}

void MainWindow::BuildMenuBar() {
  QMenu* file_menu = menuBar()->addMenu(QStringLiteral("文件(&F)"));
  file_menu->addAction(QStringLiteral("新建空白画布"), this,
                       &MainWindow::OnClearCanvas);
  file_menu->addAction(QStringLiteral("打开工程..."), this,
                       &MainWindow::OnOpenProjectClicked,
                       QKeySequence(QStringLiteral("Ctrl+O")));
  file_menu->addAction(QStringLiteral("保存工程"), this,
                       &MainWindow::OnSaveProjectClicked,
                       QKeySequence(QStringLiteral("Ctrl+S")));
  file_menu->addAction(QStringLiteral("另存为..."), this,
                       &MainWindow::OnSaveProjectAsClicked,
                       QKeySequence(QStringLiteral("Ctrl+Shift+S")));
  file_menu->addSeparator();
  file_menu->addAction(QStringLiteral("导出视口 SVG..."), this,
                       &MainWindow::OnExportSvgClicked);

  QMenu* edit_menu = menuBar()->addMenu(QStringLiteral("编辑(&E)"));
  edit_menu->addAction(QStringLiteral("撤销"), [this]() {
    active_canvas()->Undo();
  }, QKeySequence::Undo);
  edit_menu->addAction(QStringLiteral("重做"), [this]() {
    active_canvas()->Redo();
  }, QKeySequence::Redo);
  edit_menu->addSeparator();
  edit_menu->addAction(QStringLiteral("复制"), [this]() {
    active_canvas()->CopySelection();
  }, QKeySequence::Copy);
  edit_menu->addAction(QStringLiteral("粘贴"), [this]() {
    active_canvas()->PasteSelection();
  }, QKeySequence::Paste);
  edit_menu->addAction(QStringLiteral("全选"), [this]() {
    active_canvas()->SelectAll();
  }, QKeySequence::SelectAll);
  edit_menu->addAction(QStringLiteral("删除选中"), [this]() {
    active_canvas()->DeleteSelection();
  }, QKeySequence::Delete);

  QMenu* model_menu = menuBar()->addMenu(QStringLiteral("建模(&M)"));
  model_menu->addAction(QStringLiteral("创建子系统 (Ctrl+G)"), [this]() {
    active_canvas()->CreateSubsystemFromSelection();
  });
  model_menu->addAction(QStringLiteral("创建 Area 容器"), [this]() {
    active_canvas()->CreateAreaFromSelection();
  });
  model_menu->addAction(QStringLiteral("自动整理布局 (Ctrl+Shift+A)"), [this]() {
    active_canvas()->ArrangeSystemAutomatically();
  });
  model_menu->addAction(QStringLiteral("整理选中连线"), [this]() {
    (void)active_canvas()->AutoRouteSelection();
  });
  model_menu->addAction(QStringLiteral("全图重新布线"), [this]() {
    active_canvas()->RouteAll();
  });

  QMenu* view_menu = menuBar()->addMenu(QStringLiteral("视图(&V)"));
  view_menu->addAction(QStringLiteral("适应全部 (Space)"), [this]() {
    active_canvas()->FitAll();
  });
  view_menu->addAction(QStringLiteral("恢复 100% (Space+0)"), [this]() {
    active_canvas()->SetZoom100Percent();
  });
  view_menu->addSeparator();
  view_menu->addAction(lib_dock_->toggleViewAction());
  view_menu->addAction(model_browser_dock_->toggleViewAction());
  view_menu->addAction(insp_dock_->toggleViewAction());
  view_menu->addSeparator();
  view_menu->addAction(QStringLiteral("Viewmarks Gallery..."), [this]() {
    active_canvas()->OpenViewmarksGallery();
  });

  QMenu* dbg_menu = menuBar()->addMenu(QStringLiteral("调试(&D)"));
  dbg_menu->addAction(act_compile_);
  dbg_menu->addAction(act_sim_);
  dbg_menu->addAction(act_domains_);
  dbg_menu->addAction(act_sample_txt_);
  dbg_menu->addSeparator();
  dbg_menu->addAction(QStringLiteral("Timing Legend (Ctrl+J)..."), [this]() {
    active_canvas()->OpenTimingLegendDialog();
  });

  QMenu* help_menu = menuBar()->addMenu(QStringLiteral("帮助(&H)"));
  help_menu->addAction(QStringLiteral("快捷键指南 (F1)"), [this]() {
    ShortcutsHelpDialog dlg(this);
    dlg.exec();
  });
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
  if (mode_combo_) {
    const QSignalBlocker blocker(mode_combo_);
    const int idx = mode_combo_->findData(static_cast<int>(c->route_mode()));
    if (idx >= 0) mode_combo_->setCurrentIndex(idx);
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
  sync_action(act_preserve_align_, c->preserve_alignment_enabled());
  sync_action(act_modern_theme_, c->modern_theme_enabled());
  sync_action(act_hud_, c->hud_visible());
}

void MainWindow::ConnectCanvasSignals(CanvasWidget* c) {
  connect(c, &CanvasWidget::StatusChanged, this,
          &MainWindow::UpdateStatusSummary);
  connect(c, &CanvasWidget::SelectionChanged, this,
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
    if (i + 1 == static_cast<int>(segs.size())) {
      btn->setStyleSheet("font-weight: 600; color: #0f172a;");
    }
    connect(btn, &QPushButton::clicked, this, [this, i]() {
      active_canvas()->NavigateToPageIndex(i);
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
  CanvasModel child_model;
  QString name;
  auto router =
      active_canvas()->CloneSubsystemPage(block_id, &child_model, &name);
  if (!router) return;
  auto* tab_canvas = new CanvasWidget(tabs_);
  tab_canvas->BindConfigService(config_service_);
  tab_canvas->InstallExternalPage(std::move(*router), std::move(child_model),
                                  name);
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
  CanvasModel child_model;
  QString name;
  auto router =
      active_canvas()->CloneSubsystemPage(block_id, &child_model, &name);
  if (!router) return;
  auto* win = new MainWindow(0, config_service_);
  win->setAttribute(Qt::WA_DeleteOnClose);
  win->setWindowTitle(QString("Subsystem: %1").arg(name));
  win->canvas_widget()->InstallExternalPage(std::move(*router),
                                            std::move(child_model), name);
  win->show();
}

void MainWindow::BuildDocks() {
  lib_dock_ = new QDockWidget("图元库 (Library)", this);
  lib_dock_->setObjectName(QStringLiteral("LibraryDock"));
  lib_dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
  lib_dock_->setFeatures(QDockWidget::DockWidgetMovable |
                         QDockWidget::DockWidgetFloatable |
                         QDockWidget::DockWidgetClosable);
  library_ = new LibraryWidget(lib_dock_);
  lib_dock_->setWidget(library_);
  lib_dock_->setMinimumWidth(230);
  addDockWidget(Qt::LeftDockWidgetArea, lib_dock_);
  connect(library_, &LibraryWidget::TemplateActivated, this,
          [this](const BlockTemplate& tmpl) {
            active_canvas()->SpawnBlockAtCenter(tmpl);
          });

  model_browser_dock_ = new QDockWidget("模型层次浏览器", this);
  model_browser_dock_->setObjectName(QStringLiteral("ModelBrowserDock"));
  model_browser_dock_->setAllowedAreas(Qt::LeftDockWidgetArea |
                                       Qt::RightDockWidgetArea);
  model_browser_dock_->setFeatures(QDockWidget::DockWidgetMovable |
                                   QDockWidget::DockWidgetFloatable |
                                   QDockWidget::DockWidgetClosable);
  model_browser_ = new ModelBrowserWidget(model_browser_dock_);
  model_browser_dock_->setWidget(model_browser_);
  model_browser_dock_->setMinimumWidth(230);
  addDockWidget(Qt::LeftDockWidgetArea, model_browser_dock_);
  splitDockWidget(lib_dock_, model_browser_dock_, Qt::Vertical);
  resizeDocks({lib_dock_, model_browser_dock_}, {520, 260}, Qt::Vertical);

  connect(model_browser_, &ModelBrowserWidget::NavigateRequested, this,
          [this](localroute::Id block_id, localroute::Id parent_page_id,
                 Qt::KeyboardModifiers mods) {
            if (mods & Qt::ControlModifier) {
              OnOpenSubsystemInNewTab(block_id);
            } else if (mods & Qt::ShiftModifier) {
              OnOpenSubsystemInNewWindow(block_id);
            } else {
              (void)active_canvas()->NavigateToHierarchyTarget(block_id,
                                                               parent_page_id);
            }
          });

  insp_dock_ = new QDockWidget("属性检查器 (Inspector)", this);
  insp_dock_->setObjectName(QStringLiteral("InspectorDock"));
  insp_dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
  insp_dock_->setFeatures(QDockWidget::DockWidgetMovable |
                          QDockWidget::DockWidgetFloatable |
                          QDockWidget::DockWidgetClosable);
  insp_dock_->setMinimumWidth(270);

  inspector_ = new PropertyInspectorWidget(insp_dock_);
  insp_dock_->setWidget(inspector_);
  addDockWidget(Qt::RightDockWidgetArea, insp_dock_);

  connect(inspector_, &PropertyInspectorWidget::RouteModeRequested, this,
          [this](int m) {
            active_canvas()->SetRouteMode(
                static_cast<CanvasWidget::RouteMode>(m));
            SyncToolbarFromActiveCanvas();
          });
  connect(inspector_, &PropertyInspectorWidget::ChannelNudgingToggled, this,
          [this](bool on) {
            active_canvas()->SetEnableChannelNudging(on);
            SyncToolbarFromActiveCanvas();
          });
  connect(inspector_, &PropertyInspectorWidget::CrossStyleRequested, this,
          [this](int st) {
            active_canvas()->SetCrossStyle(static_cast<CrossStyle>(st));
          });
  connect(inspector_, &PropertyInspectorWidget::PreserveAlignmentToggled, this,
          [this](bool on) {
            active_canvas()->SetPreserveAlignmentEnabled(on);
            SyncToolbarFromActiveCanvas();
          });
  connect(inspector_, &PropertyInspectorWidget::ModernThemeToggled, this,
          [this](bool on) {
            active_canvas()->SetModernThemeEnabled(on);
            SyncToolbarFromActiveCanvas();
          });
  connect(inspector_, &PropertyInspectorWidget::OpenTimingLegendRequested, this,
          [this]() { active_canvas()->OpenTimingLegendDialog(); });
  connect(inspector_, &PropertyInspectorWidget::OpenViewmarksGalleryRequested,
          this, [this]() { active_canvas()->OpenViewmarksGallery(); });
}

void MainWindow::OnScaleChanged(int index) {
  if (!scale_combo_ || index < 0) return;
  const int val = scale_combo_->itemData(index).toInt();
  if (val == -1) active_canvas()->LoadPresetParallelBundle();
  else if (val == -2) active_canvas()->LoadPresetCascade();
  else if (val == -3) active_canvas()->LoadPresetModelingShowcase();
  else active_canvas()->LoadTopology(static_cast<unsigned>(val));
}

void MainWindow::OnClearCanvas() {
  const QSignalBlocker blocker(scale_combo_);
  scale_combo_->setCurrentIndex(0);
  active_canvas()->LoadTopology(0);
}

void MainWindow::OnModeChanged(int index) {
  const auto m = static_cast<CanvasWidget::RouteMode>(
      mode_combo_->itemData(index).toInt());
  active_canvas()->SetRouteMode(m);
}

void MainWindow::OnOpenProjectClicked() {
  const QString path = QFileDialog::getOpenFileName(
      this, "打开模型工程", current_project_path_, "Canvas Project (*.json)");
  if (path.isEmpty()) return;
  std::string err;
  if (active_canvas()->LoadProjectFile(path, &err)) {
    current_project_path_ = path;
    UpdateStatusSummary();
    RefreshModelBrowser();
  } else {
    QMessageBox::warning(this, "打开失败", QString::fromStdString(err));
  }
}

void MainWindow::OnSaveProjectClicked() {
  if (current_project_path_.isEmpty()) {
    OnSaveProjectAsClicked();
    return;
  }
  std::string err;
  if (active_canvas()->SaveProjectFile(current_project_path_, &err)) {
    UpdateStatusSummary();
  } else {
    QMessageBox::warning(this, "保存失败", QString::fromStdString(err));
  }
}

void MainWindow::OnSaveProjectAsClicked() {
  const QString path = QFileDialog::getSaveFileName(
      this, "保存模型工程",
      current_project_path_.isEmpty() ? QStringLiteral("canvas_project.json")
                                      : current_project_path_,
      "Canvas Project (*.json)");
  if (path.isEmpty()) return;
  std::string err;
  if (active_canvas()->SaveProjectFile(path, &err)) {
    current_project_path_ = path;
    UpdateStatusSummary();
  } else {
    QMessageBox::warning(this, "保存失败", QString::fromStdString(err));
  }
}

void MainWindow::OnExportSvgClicked() {
  const QString path = QFileDialog::getSaveFileName(
      this, "导出当前视口 SVG", "viewport_routes.svg", "SVG Files (*.svg)");
  if (path.isEmpty()) return;
  if (!active_canvas()->ExportViewportSvg(path)) {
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
  if (undo_btn_) undo_btn_->setEnabled(c->can_undo());
  if (redo_btn_) redo_btn_->setEnabled(c->can_redo());
  if (auto_route_btn_) {
    auto_route_btn_->setEnabled(c->selected_block_count() > 0 ||
                                c->selected_conn_count() > 0);
  }
  const int zoom_pct = static_cast<int>(std::lround(c->zoom() * 100.0));
  if (zoom_label_) zoom_label_->setText(QString("%1%").arg(zoom_pct));
  const QString base_title =
      QStringLiteral("Local Orthogonal Router - Block Diagram Workbench");
  const QString dirty_mark =
      c->is_project_dirty() ? QStringLiteral(" *") : QString();
  setWindowTitle(base_title + dirty_mark);
  RefreshModelBrowser();
  SyncInspectorFromSelection();
  statusBar()->showMessage(
      QString("缩放 %1% | %2 模块 / %3 连线 | Route %4 ms (P99 %5 ms) | "
              "Paint %6 ms | Ctrl+. 快速插入 | ? 快捷键提示")
          .arg(zoom_pct)
          .arg(c->block_count())
          .arg(c->conn_count())
          .arg(c->last_route_ms(), 0, 'f', 3)
          .arg(c->RouteP99Ms(), 0, 'f', 3)
          .arg(c->last_paint_ms(), 0, 'f', 3));
}
