#include "main_window.h"

#include <QDockWidget>
#include <QFileDialog>
#include <QFormLayout>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QMessageBox>
#include <QSignalBlocker>
#include <QStatusBar>
#include <QToolBar>
#include <QVBoxLayout>

MainWindow::MainWindow(unsigned initial_scale, QWidget* parent)
    : QMainWindow(parent) {
  setWindowTitle("Local Orthogonal Router - 万级正交布线与自由建模演示");
  resize(1480, 900);

  canvas_ = new CanvasWidget(this);
  setCentralWidget(canvas_);

  QToolBar* toolbar = addToolBar("Controls");
  toolbar->setMovable(false);
  toolbar->setFloatable(false);
  toolbar->setContextMenuPolicy(Qt::PreventContextMenu);
  toolbar->setStyleSheet(
      "QToolBar {"
      "  background: #f6f8fa;"
      "  border-bottom: 1px solid #d0d7de;"
      "  padding: 6px 10px;"
      "}"
      "QLabel {"
      "  color: #475569;"
      "  font-size: 12px;"
      "  font-weight: 500;"
      "}"
      "QComboBox {"
      "  min-height: 26px;"
      "  padding: 0 8px;"
      "  border: 1px solid #cbd5e1;"
      "  border-radius: 4px;"
      "  background: #ffffff;"
      "  color: #1e293b;"
      "  font-size: 12px;"
      "}"
      "QComboBox:hover { border-color: #94a3b8; }"
      "QPushButton {"
      "  min-height: 26px;"
      "  padding: 0 10px;"
      "  border: 1px solid #cbd5e1;"
      "  border-radius: 4px;"
      "  background: #ffffff;"
      "  color: #1e293b;"
      "  font-size: 12px;"
      "}"
      "QPushButton:hover { background: #edf2f7; border-color: #94a3b8; }"
      "QPushButton:pressed { background: #e2e8f0; }"
      "QPushButton:disabled {"
      "  color: #94a3b8;"
      "  background: #f8fafc;"
      "  border-color: #e2e8f0;"
      "}"
      "QPushButton#primaryActionBtn {"
      "  background: #eff6ff;"
      "  border-color: #93c5fd;"
      "  color: #1d4ed8;"
      "  font-weight: 600;"
      "}"
      "QPushButton#primaryActionBtn:hover { background: #dbeafe; }"
      "QPushButton#primaryActionBtn:disabled {"
      "  color: #94a3b8;"
      "  background: #f8fafc;"
      "  border-color: #e2e8f0;"
      "  font-weight: 400;"
      "}"
      "QCheckBox {"
      "  color: #334155;"
      "  font-size: 12px;"
      "  spacing: 5px;"
      "  padding: 0 4px;"
      "}");

  auto* bar_host = new QWidget(toolbar);
  auto* bar_layout = new QHBoxLayout(bar_host);
  bar_layout->setContentsMargins(0, 0, 0, 0);
  bar_layout->setSpacing(6);

  auto add_divider = [&]() {
    auto* line = new QFrame(bar_host);
    line->setFrameShape(QFrame::VLine);
    line->setFrameShadow(QFrame::Plain);
    line->setFixedHeight(20);
    line->setStyleSheet("color: #d0d7de; margin: 0 4px;");
    bar_layout->addWidget(line);
  };

  // Group 1: 拓扑
  bar_layout->addWidget(new QLabel("规模:", bar_host));
  scale_combo_ = new QComboBox(bar_host);
  scale_combo_->setMinimumWidth(168);
  scale_combo_->addItem("0 模块 (空白画布)", 0);
  scale_combo_->addItem("1,000 模块 (2k 线)", 1000);
  scale_combo_->addItem("3,000 模块 (6k 线)", 3000);
  scale_combo_->addItem("5,000 模块 (10k 线)", 5000);
  scale_combo_->addItem("10,000 模块 (20k 线)", 10000);
  scale_combo_->addItem("预设: B1-B2 10线平行对连", -1);
  scale_combo_->addItem("预设: B9/B3/B8 级联布线", -2);
  const int init_idx = scale_combo_->findData(static_cast<int>(initial_scale));
  scale_combo_->setCurrentIndex(init_idx >= 0 ? init_idx : 4);
  bar_layout->addWidget(scale_combo_);

  auto* clear_btn = new QPushButton("清空", bar_host);
  clear_btn->setToolTip("清空当前画布进入空白自由建模模式");
  bar_layout->addWidget(clear_btn);

  add_divider();

  // Group 2: 布线
  bar_layout->addWidget(new QLabel("模式:", bar_host));
  mode_combo_ = new QComboBox(bar_host);
  mode_combo_->addItem("Sync (同步)",
                       static_cast<int>(CanvasWidget::RouteMode::kSync));
  mode_combo_->addItem("Async (异步)",
                       static_cast<int>(CanvasWidget::RouteMode::kAsync));
  mode_combo_->setCurrentIndex(0);
  bar_layout->addWidget(mode_combo_);

  bar_layout->addWidget(new QLabel("交叉:", bar_host));
  crossing_combo_ = new QComboBox(bar_host);
  crossing_combo_->addItem("跳线弧 (Hop)",
                           static_cast<int>(CanvasWidget::CrossingStyle::kHop));
  crossing_combo_->addItem("断口 (Gap)",
                           static_cast<int>(CanvasWidget::CrossingStyle::kGap));
  crossing_combo_->addItem("无 (None)",
                           static_cast<int>(CanvasWidget::CrossingStyle::kNone));
  crossing_combo_->setCurrentIndex(0);
  crossing_combo_->setToolTip("Simulink 风格交叉线显示方式：跳线弧 / 断口 / 无");
  bar_layout->addWidget(crossing_combo_);

  nudging_check_ = new QCheckBox("通道分轨", bar_host);
  nudging_check_->setChecked(true);
  nudging_check_->setToolTip("通道等距分轨 (Channel Nudging)");
  bar_layout->addWidget(nudging_check_);

  highlight_fallback_check_ = new QCheckBox("兜底高亮", bar_host);
  highlight_fallback_check_->setChecked(false);
  highlight_fallback_check_->setToolTip("以橙色高亮 DisplayOnly 兜底线 (Debug)");
  bar_layout->addWidget(highlight_fallback_check_);

  add_divider();

  // Group 3: 编辑
  undo_btn_ = new QPushButton("撤销", bar_host);
  undo_btn_->setToolTip("撤销上一步操作 (Ctrl+Z)");
  redo_btn_ = new QPushButton("重做", bar_host);
  redo_btn_->setToolTip("重做已撤销操作 (Ctrl+Y)");
  auto_route_btn_ = new QPushButton("整理选中", bar_host);
  auto_route_btn_->setObjectName("primaryActionBtn");
  auto_route_btn_->setToolTip(
      "对选中模块/连线重新执行避障与分轨整理 (Auto-route)");
  auto* route_all_btn = new QPushButton("全图重布", bar_host);
  route_all_btn->setToolTip("重新执行全图正交布线与通道分轨");
  bar_layout->addWidget(undo_btn_);
  bar_layout->addWidget(redo_btn_);
  bar_layout->addWidget(auto_route_btn_);
  bar_layout->addWidget(route_all_btn);

  bar_layout->addStretch(1);
  add_divider();

  // Group 4: 视图与导出
  auto* fit_btn = new QPushButton("适应全图", bar_host);
  fit_btn->setToolTip("缩放并居中显示全部图元 (F)");
  auto* reset_btn = new QPushButton("100%", bar_host);
  reset_btn->setToolTip("恢复局部 100% 视角 (R)");
  auto* export_svg_btn = new QPushButton("导出 SVG", bar_host);
  export_svg_btn->setToolTip("将当前视口布线导出为 SVG 矢量图");
  bar_layout->addWidget(fit_btn);
  bar_layout->addWidget(reset_btn);
  bar_layout->addWidget(export_svg_btn);

  toolbar->addWidget(bar_host);

  BuildDocks();

  connect(scale_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, &MainWindow::OnScaleChanged);
  connect(clear_btn, &QPushButton::clicked, this, &MainWindow::OnClearCanvas);
  connect(mode_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, &MainWindow::OnModeChanged);
  connect(crossing_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, &MainWindow::OnCrossingStyleChanged);
  connect(nudging_check_, &QCheckBox::toggled, this,
          &MainWindow::OnChannelNudgingToggled);
  connect(highlight_fallback_check_, &QCheckBox::toggled, this,
          &MainWindow::OnHighlightFallbackToggled);
  connect(undo_btn_, &QPushButton::clicked, this, &MainWindow::OnUndoClicked);
  connect(redo_btn_, &QPushButton::clicked, this, &MainWindow::OnRedoClicked);
  connect(fit_btn, &QPushButton::clicked, canvas_, &CanvasWidget::FitAll);
  connect(reset_btn, &QPushButton::clicked, canvas_,
          &CanvasWidget::ResetLocalView);
  connect(route_all_btn, &QPushButton::clicked, canvas_,
          &CanvasWidget::RouteAll);
  connect(auto_route_btn_, &QPushButton::clicked, this,
          &MainWindow::OnAutoRouteClicked);
  connect(export_svg_btn, &QPushButton::clicked, this,
          &MainWindow::OnExportSvgClicked);
  connect(canvas_, &CanvasWidget::StatusChanged, this,
          &MainWindow::UpdateStatusSummary);
  connect(canvas_, &CanvasWidget::SelectionChanged, this,
          &MainWindow::SyncInspectorFromSelection);

  canvas_->LoadTopology(scale_combo_->currentData().toUInt());
  SyncInspectorFromSelection();
  UpdateStatusSummary();
}

void MainWindow::BuildDocks() {
  auto* lib_dock = new QDockWidget("图元库 (拖拽到画布)", this);
  lib_dock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
  lib_dock->setFeatures(QDockWidget::DockWidgetMovable |
                        QDockWidget::DockWidgetFloatable);
  library_ = new LibraryWidget(lib_dock);
  lib_dock->setWidget(library_);
  lib_dock->setMinimumWidth(220);
  addDockWidget(Qt::LeftDockWidgetArea, lib_dock);
  connect(library_, &LibraryWidget::TemplateActivated, canvas_,
          &CanvasWidget::SpawnBlockAtCenter);

  auto* insp_dock = new QDockWidget("模块端口与编辑", this);
  insp_dock->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
  insp_dock->setFeatures(QDockWidget::DockWidgetMovable |
                         QDockWidget::DockWidgetFloatable);
  insp_dock->setMinimumWidth(240);

  auto* panel = new QWidget(insp_dock);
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

  make_obs_btn_ = new QPushButton("一键设为障碍物 (0端口)", panel);
  clear_wires_btn_ = new QPushButton("清除该模块所有连线", panel);
  delete_sel_btn_ = new QPushButton("删除选中项 (Del)", panel);
  vbox->addWidget(make_obs_btn_);
  vbox->addWidget(clear_wires_btn_);
  vbox->addWidget(delete_sel_btn_);

  auto* tips = new QLabel(
      "操作提示:\n"
      "• 从左侧图元库拖拽模块到画布（或双击）\n"
      "• 鼠标悬停任意端口圆点（变绿）按住拖到另一端口完成连线\n"
      "• 悬停连线可拖拽中段并锁定，点“整理选中线”恢复自动避障分轨\n"
      "• 拖动单模块靠近端口对齐时自动直线吸附（按住 Alt 取消吸附）\n"
      "• 选中模块后可在此修改各方向端口数量，右键可快速编辑",
      panel);
  tips->setWordWrap(true);
  tips->setStyleSheet("color: #4a5568; font-size: 12px; padding-top: 8px;");
  vbox->addWidget(tips);
  vbox->addStretch(1);

  insp_dock->setWidget(panel);
  addDockWidget(Qt::RightDockWidgetArea, insp_dock);

  for (QSpinBox* sp : {left_spin_, right_spin_, top_spin_, bottom_spin_}) {
    connect(sp, QOverload<int>::of(&QSpinBox::valueChanged), this,
            &MainWindow::OnPortSpinChanged);
  }
  connect(make_obs_btn_, &QPushButton::clicked, this, [this]() {
    canvas_->SetSelectedBlockPorts(0, 0, 0, 0);
    SyncInspectorFromSelection();
  });
  connect(clear_wires_btn_, &QPushButton::clicked, this, [this]() {
    localroute::Id bid = 0;
    if (canvas_->GetSelectedBlockPorts(&bid, nullptr, nullptr, nullptr,
                                       nullptr)) {
      canvas_->ClearBlockWires(bid);
    }
  });
  connect(delete_sel_btn_, &QPushButton::clicked, canvas_,
          &CanvasWidget::DeleteSelection);
}

void MainWindow::OnScaleChanged(int index) {
  const int val = scale_combo_->itemData(index).toInt();
  if (val == -1) {
    canvas_->LoadPresetParallelBundle();
  } else if (val == -2) {
    canvas_->LoadPresetCascade();
  } else {
    canvas_->LoadTopology(static_cast<unsigned>(val));
  }
}

void MainWindow::OnClearCanvas() {
  const QSignalBlocker blocker(scale_combo_);
  scale_combo_->setCurrentIndex(0);
  canvas_->LoadTopology(0);
}

void MainWindow::OnModeChanged(int index) {
  const auto m = static_cast<CanvasWidget::RouteMode>(
      mode_combo_->itemData(index).toInt());
  canvas_->SetRouteMode(m);
}

void MainWindow::OnCrossingStyleChanged(int index) {
  const auto style = static_cast<CanvasWidget::CrossingStyle>(
      crossing_combo_->itemData(index).toInt());
  canvas_->SetCrossingStyle(style);
}

void MainWindow::OnChannelNudgingToggled(bool checked) {
  canvas_->SetEnableChannelNudging(checked);
}

void MainWindow::OnHighlightFallbackToggled(bool checked) {
  canvas_->SetHighlightFallback(checked);
}

void MainWindow::OnAutoRouteClicked() { (void)canvas_->AutoRouteSelection(); }

void MainWindow::OnUndoClicked() { (void)canvas_->Undo(); }

void MainWindow::OnRedoClicked() { (void)canvas_->Redo(); }

void MainWindow::OnExportSvgClicked() {
  const QString path = QFileDialog::getSaveFileName(
      this, "导出当前视口 SVG", "viewport_routes.svg", "SVG Files (*.svg)");
  if (path.isEmpty()) {
    return;
  }
  if (!canvas_->ExportViewportSvg(path)) {
    QMessageBox::warning(this, "导出失败", "无法写入 SVG 文件到所选路径。");
  }
}

void MainWindow::OnPortSpinChanged() {
  if (updating_inspector_) {
    return;
  }
  canvas_->SetSelectedBlockPorts(left_spin_->value(), right_spin_->value(),
                                 top_spin_->value(), bottom_spin_->value());
}

void MainWindow::SyncInspectorFromSelection() {
  updating_inspector_ = true;
  localroute::Id bid = 0;
  int l = 0;
  int r = 0;
  int t = 0;
  int b = 0;
  const bool single = canvas_->GetSelectedBlockPorts(&bid, &l, &r, &t, &b);

  for (QSpinBox* sp : {left_spin_, right_spin_, top_spin_, bottom_spin_}) {
    sp->setEnabled(single);
  }
  make_obs_btn_->setEnabled(single);
  clear_wires_btn_->setEnabled(single);
  delete_sel_btn_->setEnabled(canvas_->selected_block_count() > 0 ||
                              canvas_->has_selected_conn());
  auto_route_btn_->setEnabled(canvas_->selected_block_count() > 0 ||
                              canvas_->has_selected_conn());

  if (single) {
    sel_title_label_->setText(QString("已选中: Block #%1").arg(bid));
    left_spin_->setValue(l);
    right_spin_->setValue(r);
    top_spin_->setValue(t);
    bottom_spin_->setValue(b);
  } else if (canvas_->selected_block_count() > 1) {
    sel_title_label_->setText(
        QString("已框选 %1 个模块").arg(canvas_->selected_block_count()));
  } else if (canvas_->has_selected_conn()) {
    sel_title_label_->setText("已选中 1 条连线 (可按 Del 删除)");
  } else {
    sel_title_label_->setText("未选中模块（请点击画布模块或从左侧拖入）");
  }
  updating_inspector_ = false;
}

void MainWindow::UpdateStatusSummary() {
  if (undo_btn_) {
    undo_btn_->setEnabled(canvas_->can_undo());
  }
  if (redo_btn_) {
    redo_btn_->setEnabled(canvas_->can_redo());
  }
  statusBar()->showMessage(
      QString("滚轮缩放 | 中键或空格+左键平移 | 悬停端口拖线 / Ctrl+线拖分叉 | "
              "Ctrl+拖块复制 | Ctrl+Z/Y | Del 删除 | %1 模块 / %2 连线 | Route "
              "%3 ms | Paint %4 ms")
          .arg(canvas_->block_count())
          .arg(canvas_->conn_count())
          .arg(canvas_->last_route_ms(), 0, 'f', 3)
          .arg(canvas_->last_paint_ms(), 0, 'f', 3));
}
