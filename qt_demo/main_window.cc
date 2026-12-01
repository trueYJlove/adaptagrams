#include "main_window.h"

#include <QAction>
#include <QDockWidget>
#include <QFileDialog>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QMenu>
#include <QMessageBox>
#include <QSignalBlocker>
#include <QStatusBar>
#include <QTabBar>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>
#include <cmath>

MainWindow::MainWindow(unsigned initial_scale,
                       canvas::core::ConfigService* config_service,
                       QWidget* parent)
    : QMainWindow(parent), config_service_(config_service) {
  setWindowTitle("Local Orthogonal Router - Block Diagram Canvas & Routing");
  resize(1480, 900);

  auto* central_host = new QWidget(this);
  auto* central_vbox = new QVBoxLayout(central_host);
  central_vbox->setContentsMargins(0, 0, 0, 0);
  central_vbox->setSpacing(0);

  // Explorer Bar with clickable hierarchy breadcrumb path.
  explorer_bar_ = new QWidget(central_host);
  explorer_bar_->setFixedHeight(30);
  explorer_bar_->setStyleSheet(
      "QWidget { background: #f8fafc; border-bottom: 1px solid #e2e8f0; }"
      "QPushButton { border: none; border-radius: 3px; padding: 2px 6px; "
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
  // Hide close button on root Model tab.
  if (tabs_->tabBar()) {
    tabs_->tabBar()->setTabButton(0, QTabBar::RightSide, nullptr);
  }
  central_vbox->addWidget(tabs_, 1);
  setCentralWidget(central_host);

  QToolBar* toolbar = addToolBar("Controls");
  toolbar->setMovable(false);
  toolbar->setFloatable(false);
  toolbar->setContextMenuPolicy(Qt::PreventContextMenu);
  toolbar->setStyleSheet(
      "QToolBar { background: #f6f8fa; border-bottom: 1px solid #d0d7de; "
      "padding: 5px 8px; }"
      "QLabel { color: #475569; font-size: 12px; font-weight: 500; }"
      "QLabel#zoomLabel { background: #eef2f7; border: 1px solid #cbd5e1; "
      "border-radius: 4px; padding: 0 8px; min-height: 24px; color: #1e293b; "
      "font-weight: 600; }"
      "QComboBox, QPushButton, QToolButton { min-height: 24px; padding: 0 8px; "
      "border: 1px solid #cbd5e1; border-radius: 4px; background: #ffffff; "
      "color: #1e293b; font-size: 12px; }"
      "QPushButton:hover, QToolButton:hover { background: #edf2f7; }"
      "QPushButton#primaryActionBtn { background: #eff6ff; border-color: "
      "#93c5fd; color: #1d4ed8; font-weight: 600; }"
      "QCheckBox { color: #334155; font-size: 12px; spacing: 4px; }");

  auto* bar_host = new QWidget(toolbar);
  auto* bar_layout = new QHBoxLayout(bar_host);
  bar_layout->setContentsMargins(0, 0, 0, 0);
  bar_layout->setSpacing(6);

  auto add_divider = [&]() {
    auto* line = new QFrame(bar_host);
    line->setFrameShape(QFrame::VLine);
    line->setFrameShadow(QFrame::Plain);
    line->setFixedHeight(20);
    line->setStyleSheet("color: #d0d7de; margin: 0 2px;");
    bar_layout->addWidget(line);
  };

  // Group 1: 拓扑与预设
  bar_layout->addWidget(new QLabel("场景:", bar_host));
  scale_combo_ = new QComboBox(bar_host);
  scale_combo_->setMinimumWidth(168);
  scale_combo_->addItem("0 模块 (空白画布)", 0);
  scale_combo_->addItem("画布建模全特性演示", -3);
  scale_combo_->addItem("预设: B1-B2 10线平行对连", -1);
  scale_combo_->addItem("预设: B9/B3/B8 级联布线", -2);
  scale_combo_->addItem("1,000 模块 (2k 线)", 1000);
  scale_combo_->addItem("3,000 模块 (6k 线)", 3000);
  scale_combo_->addItem("5,000 模块 (10k 线)", 5000);
  scale_combo_->addItem("10,000 模块 (20k 线)", 10000);
  const int init_idx = scale_combo_->findData(static_cast<int>(initial_scale));
  scale_combo_->setCurrentIndex(init_idx >= 0 ? init_idx : 7);
  bar_layout->addWidget(scale_combo_);

  auto* clear_btn = new QPushButton("清空", bar_host);
  auto* open_btn = new QPushButton("打开", bar_host);
  open_btn->setShortcut(QKeySequence(QStringLiteral("Ctrl+O")));
  auto* save_btn = new QPushButton("保存", bar_host);
  save_btn->setShortcut(QKeySequence(QStringLiteral("Ctrl+S")));
  auto* save_as_btn = new QPushButton("另存为", bar_host);
  save_as_btn->setShortcut(QKeySequence(QStringLiteral("Ctrl+Shift+S")));
  bar_layout->addWidget(clear_btn);
  bar_layout->addWidget(open_btn);
  bar_layout->addWidget(save_btn);
  bar_layout->addWidget(save_as_btn);
  add_divider();

  // Group 2: 布线引擎
  mode_combo_ = new QComboBox(bar_host);
  mode_combo_->addItem("Sync (同步)",
                       static_cast<int>(CanvasWidget::RouteMode::kSync));
  mode_combo_->addItem("Async (异步)",
                       static_cast<int>(CanvasWidget::RouteMode::kAsync));
  bar_layout->addWidget(mode_combo_);

  nudging_check_ = new QCheckBox("通道分轨", bar_host);
  nudging_check_->setChecked(true);
  bar_layout->addWidget(nudging_check_);

  highlight_fallback_check_ = new QCheckBox("兜底高亮", bar_host);
  bar_layout->addWidget(highlight_fallback_check_);
  add_divider();

  // Group 3: 编辑
  undo_btn_ = new QPushButton("撤销", bar_host);
  redo_btn_ = new QPushButton("重做", bar_host);
  auto_route_btn_ = new QPushButton("整理选中", bar_host);
  auto_route_btn_->setObjectName("primaryActionBtn");
  auto* route_all_btn = new QPushButton("全图重布", bar_host);
  bar_layout->addWidget(undo_btn_);
  bar_layout->addWidget(redo_btn_);
  bar_layout->addWidget(auto_route_btn_);
  bar_layout->addWidget(route_all_btn);

  // Debug / Visual Overlays dropdown menu (for acceptance of compiler/sim
  // visual states without fabricating solvers).
  auto* debug_btn = new QToolButton(bar_host);
  debug_btn->setText("Debug 视觉态 ▾");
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
  act_modern_theme_ = debug_menu->addAction("现代浅色主题 (Modern Theme)");
  act_modern_theme_->setCheckable(true);
  act_modern_theme_->setChecked(root_canvas_->modern_theme_enabled());
  act_hud_ = debug_menu->addAction("显示性能诊断 HUD");
  act_hud_->setCheckable(true);
  debug_menu->addSeparator();
  QAction* act_timing_legend =
      debug_menu->addAction("Timing Legend (Ctrl+J)...");
  connect(act_timing_legend, &QAction::triggered, this,
          [this]() { active_canvas()->OpenTimingLegendDialog(); });
  debug_btn->setMenu(debug_menu);
  bar_layout->addWidget(debug_btn);

  wheel_zoom_check_ = new QCheckBox("滚轮缩放", bar_host);
  wheel_zoom_check_->setChecked(root_canvas_->scroll_wheel_controls_zoom());
  bar_layout->addWidget(wheel_zoom_check_);

  bar_layout->addStretch(1);
  add_divider();

  // Group 4: 视图与导出
  zoom_label_ = new QLabel("100%", bar_host);
  zoom_label_->setObjectName("zoomLabel");
  zoom_label_->setMinimumWidth(56);
  zoom_label_->setAlignment(Qt::AlignCenter);
  auto* fit_btn = new QPushButton("Fit (Space)", bar_host);
  auto* reset_btn = new QPushButton("100%", bar_host);
  auto* export_svg_btn = new QPushButton("导出 SVG", bar_host);
  bar_layout->addWidget(zoom_label_);
  bar_layout->addWidget(fit_btn);
  bar_layout->addWidget(reset_btn);
  bar_layout->addWidget(export_svg_btn);

  toolbar->addWidget(bar_host);
  BuildDocks();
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
  connect(save_as_btn, &QPushButton::clicked, this,
          &MainWindow::OnSaveProjectAsClicked);
  connect(mode_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, &MainWindow::OnModeChanged);
  connect(nudging_check_, &QCheckBox::toggled, this, [this](bool on) {
    active_canvas()->SetEnableChannelNudging(on);
  });
  connect(highlight_fallback_check_, &QCheckBox::toggled, this, [this](bool on) {
    active_canvas()->SetHighlightFallback(on);
  });
  connect(undo_btn_, &QPushButton::clicked, this,
          [this]() { active_canvas()->Undo(); });
  connect(redo_btn_, &QPushButton::clicked, this,
          [this]() { active_canvas()->Redo(); });
  connect(fit_btn, &QPushButton::clicked, this,
          [this]() { active_canvas()->FitAll(); });
  connect(reset_btn, &QPushButton::clicked, this,
          [this]() { active_canvas()->ResetLocalView(); });
  connect(route_all_btn, &QPushButton::clicked, this,
          [this]() { active_canvas()->RouteAll(); });
  connect(auto_route_btn_, &QPushButton::clicked, this,
          [this]() { active_canvas()->AutoRouteSelection(); });

  connect(act_compile_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetCompilationVisualPreviewEnabled(on);
  });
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
  connect(act_modern_theme_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetModernThemeEnabled(on);
  });
  connect(act_hud_, &QAction::toggled, this, [this](bool on) {
    active_canvas()->SetHudVisible(on);
  });

  connect(wheel_zoom_check_, &QCheckBox::toggled, this, [this](bool on) {
    active_canvas()->SetScrollWheelControlsZoom(on);
  });
  connect(export_svg_btn, &QPushButton::clicked, this,
          &MainWindow::OnExportSvgClicked);

  root_canvas_->LoadTopology(scale_combo_->currentData().toUInt());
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
  if (mode_combo_) {
    const QSignalBlocker blocker(mode_combo_);
    const int idx = mode_combo_->findData(static_cast<int>(c->route_mode()));
    if (idx >= 0) mode_combo_->setCurrentIndex(idx);
  }
  if (nudging_check_) {
    const QSignalBlocker blocker(nudging_check_);
    nudging_check_->setChecked(c->enable_channel_nudging());
  }
  if (highlight_fallback_check_) {
    const QSignalBlocker blocker(highlight_fallback_check_);
    highlight_fallback_check_->setChecked(c->highlight_fallback());
  }
  if (wheel_zoom_check_) {
    const QSignalBlocker blocker(wheel_zoom_check_);
    wheel_zoom_check_->setChecked(c->scroll_wheel_controls_zoom());
  }
  auto sync_action = [](QAction* act, bool val) {
    if (!act) return;
    const QSignalBlocker blocker(act);
    act->setChecked(val);
  };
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
  lib_dock_ = new QDockWidget("图元库", this);
  lib_dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
  lib_dock_->setFeatures(QDockWidget::DockWidgetMovable |
                         QDockWidget::DockWidgetFloatable |
                         QDockWidget::DockWidgetClosable);
  library_ = new LibraryWidget(lib_dock_);
  lib_dock_->setWidget(library_);
  lib_dock_->setMinimumWidth(210);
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
  model_browser_dock_->setMinimumWidth(210);
  addDockWidget(Qt::LeftDockWidgetArea, model_browser_dock_);
  tabifyDockWidget(lib_dock_, model_browser_dock_);
  lib_dock_->raise();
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

  insp_dock_ = new QDockWidget("模块端口与检查器", this);
  insp_dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
  insp_dock_->setFeatures(QDockWidget::DockWidgetMovable |
                          QDockWidget::DockWidgetFloatable |
                          QDockWidget::DockWidgetClosable);
  insp_dock_->setMinimumWidth(220);

  auto* panel = new QWidget(insp_dock_);
  auto* vbox = new QVBoxLayout(panel);

  sel_title_label_ = new QLabel("未选中模块", panel);
  sel_title_label_->setWordWrap(true);
  sel_title_label_->setStyleSheet("font-weight: bold; padding: 4px 0;");
  vbox->addWidget(sel_title_label_);

  auto* port_box = new QGroupBox("自定义端口个数", panel);
  auto* form = new QFormLayout(port_box);
  auto make_spin = [&](int max_val) {
    auto* sp = new QSpinBox(port_box);
    sp->setRange(0, max_val);
    return sp;
  };
  left_spin_ = make_spin(16);
  right_spin_ = make_spin(16);
  top_spin_ = make_spin(8);
  bottom_spin_ = make_spin(8);
  form->addRow("左端口 (输入):", left_spin_);
  form->addRow("右端口 (输出):", right_spin_);
  form->addRow("上端口:", top_spin_);
  form->addRow("下端口:", bottom_spin_);
  vbox->addWidget(port_box);

  make_obs_btn_ = new QPushButton("设为障碍物 (0端口)", panel);
  clear_wires_btn_ = new QPushButton("清除该模块连线", panel);
  delete_sel_btn_ = new QPushButton("删除选中项 (Del)", panel);
  vbox->addWidget(make_obs_btn_);
  vbox->addWidget(clear_wires_btn_);
  vbox->addWidget(delete_sel_btn_);

  auto* tips = new QLabel(
      "画布快捷键:\n"
      "• Space 短按 Fit / 长按 Minimap / 拖平移\n"
      "• Ctrl+. / 连按两次 唤起 Quick Insert（或双击空白）\n"
      "• 悬停端口拖线 / 右键拖线或 Ctrl+拖线分叉\n"
      "• M 切换选区模式 / ? 折叠 Hints / F1 或 Ctrl+Shift+? 文档\n"
      "• Ctrl+R/I 旋转翻转 / Ctrl+G 建子系统 / Esc 返回",
      panel);
  tips->setWordWrap(true);
  tips->setStyleSheet("color: #4a5568; font-size: 11px; padding-top: 8px;");
  vbox->addWidget(tips);
  vbox->addStretch(1);

  insp_dock_->setWidget(panel);
  addDockWidget(Qt::RightDockWidgetArea, insp_dock_);

  for (QSpinBox* sp : {left_spin_, right_spin_, top_spin_, bottom_spin_}) {
    connect(sp, QOverload<int>::of(&QSpinBox::valueChanged), this,
            &MainWindow::OnPortSpinChanged);
  }
  connect(make_obs_btn_, &QPushButton::clicked, this, [this]() {
    active_canvas()->SetSelectedBlockPorts(0, 0, 0, 0);
    SyncInspectorFromSelection();
  });
  connect(clear_wires_btn_, &QPushButton::clicked, this, [this]() {
    localroute::Id bid = 0;
    if (active_canvas()->GetSelectedBlockPorts(&bid, nullptr, nullptr, nullptr,
                                               nullptr)) {
      active_canvas()->ClearBlockWires(bid);
    }
  });
  connect(delete_sel_btn_, &QPushButton::clicked, this,
          [this]() { active_canvas()->DeleteSelection(); });
}

void MainWindow::OnScaleChanged(int index) {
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

void MainWindow::OnPortSpinChanged() {
  if (updating_inspector_) return;
  active_canvas()->SetSelectedBlockPorts(
      left_spin_->value(), right_spin_->value(), top_spin_->value(),
      bottom_spin_->value());
}

void MainWindow::SyncInspectorFromSelection() {
  if (QObject* src = sender()) {
    if (auto* cw = qobject_cast<CanvasWidget*>(src);
        cw && cw != active_canvas()) {
      return;
    }
  }
  if (!left_spin_ || !right_spin_ || !top_spin_ || !bottom_spin_ ||
      !make_obs_btn_ || !clear_wires_btn_ || !delete_sel_btn_ ||
      !auto_route_btn_ || !sel_title_label_) {
    return;
  }
  updating_inspector_ = true;
  CanvasWidget* c = active_canvas();
  localroute::Id bid = 0;
  int l = 0, r = 0, t = 0, b = 0;
  const bool single = c->GetSelectedBlockPorts(&bid, &l, &r, &t, &b);

  for (QSpinBox* sp : {left_spin_, right_spin_, top_spin_, bottom_spin_}) {
    sp->setEnabled(single);
  }
  make_obs_btn_->setEnabled(single);
  clear_wires_btn_->setEnabled(single);
  delete_sel_btn_->setEnabled(c->selected_block_count() > 0 ||
                              c->selected_conn_count() > 0);
  auto_route_btn_->setEnabled(c->selected_block_count() > 0 ||
                              c->selected_conn_count() > 0);

  if (single) {
    sel_title_label_->setText(QString("已选中: Block #%1").arg(bid));
    left_spin_->setValue(l);
    right_spin_->setValue(r);
    top_spin_->setValue(t);
    bottom_spin_->setValue(b);
  } else if (c->selected_block_count() > 1) {
    sel_title_label_->setText(
        QString("已框选 %1 个模块").arg(c->selected_block_count()));
  } else if (c->selected_conn_count() == 1) {
    sel_title_label_->setText("已选中 1 条信号线");
  } else if (c->selected_conn_count() > 1) {
    sel_title_label_->setText(
        QString("已框选 %1 条信号线").arg(c->selected_conn_count()));
  } else {
    sel_title_label_->setText("未选中模块");
  }
  updating_inspector_ = false;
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
  const int zoom_pct = static_cast<int>(std::lround(c->zoom() * 100.0));
  if (zoom_label_) zoom_label_->setText(QString("%1%").arg(zoom_pct));
  const QString base_title =
      QStringLiteral("Local Orthogonal Router - Block Diagram Canvas & Routing");
  const QString dirty_mark = c->is_project_dirty() ? QStringLiteral(" *") : QString();
  setWindowTitle(base_title + dirty_mark);
  RefreshModelBrowser();
  statusBar()->showMessage(
      QString("缩放 %1% | %2 模块 / %3 连线 | Route %4 ms (P99 %5 ms) | "
              "Paint %6 ms | ? 快捷键提示")
          .arg(zoom_pct)
          .arg(c->block_count())
          .arg(c->conn_count())
          .arg(c->last_route_ms(), 0, 'f', 3)
          .arg(c->RouteP99Ms(), 0, 'f', 3)
          .arg(c->last_paint_ms(), 0, 'f', 3));
}
