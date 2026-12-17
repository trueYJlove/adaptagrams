// Menu bar and dock widget construction for MainWindow.
// Wires File, Edit, View, Layout, Presets, and Debug actions to active canvas.
// See docs/guide/14_canvas_widgets_and_app.md

#include "main_window.h"

#include <QAction>
#include <QActionGroup>
#include <QMenu>
#include <QMenuBar>

using namespace canvas::core;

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
  edit_menu->addAction(
      QStringLiteral("撤销"),
      [this]() {
        if (auto* c = active_canvas()) c->Undo();
      },
      QKeySequence::Undo);
  edit_menu->addAction(
      QStringLiteral("重做"),
      [this]() {
        if (auto* c = active_canvas()) c->Redo();
      },
      QKeySequence::Redo);
  edit_menu->addSeparator();
  edit_menu->addAction(
      QStringLiteral("复制"),
      [this]() {
        if (auto* c = active_canvas()) c->CopySelection();
      },
      QKeySequence::Copy);
  edit_menu->addAction(
      QStringLiteral("粘贴"),
      [this]() {
        if (auto* c = active_canvas()) c->PasteSelection();
      },
      QKeySequence::Paste);
  edit_menu->addAction(
      QStringLiteral("全选"),
      [this]() {
        if (auto* c = active_canvas()) c->SelectAll();
      },
      QKeySequence::SelectAll);
  edit_menu->addAction(
      QStringLiteral("删除选中"),
      [this]() {
        if (auto* c = active_canvas()) c->DeleteSelection();
      },
      QKeySequence::Delete);
  edit_menu->addSeparator();
  edit_menu->addAction(act_canvas_lock_);

  QMenu* model_menu = menuBar()->addMenu(QStringLiteral("建模(&M)"));
  model_menu->addAction(QStringLiteral("创建子系统 (Ctrl+G)"), [this]() {
    if (auto* c = active_canvas()) c->CreateSubsystemFromSelection();
  });
  model_menu->addAction(QStringLiteral("创建 Area 容器"), [this]() {
    if (auto* c = active_canvas()) c->CreateAreaFromSelection();
  });
  model_menu->addAction(
      QStringLiteral("自动整理布局 (Ctrl+Shift+A)"), [this]() {
        if (auto* c = active_canvas()) c->ArrangeSystemAutomatically();
      });
  model_menu->addAction(QStringLiteral("整理选中连线"), [this]() {
    if (auto* c = active_canvas()) (void)c->AutoRouteSelection();
  });
  model_menu->addAction(QStringLiteral("全图重新布线"), [this]() {
    if (auto* c = active_canvas()) c->RouteAll();
  });

  QMenu* view_menu = menuBar()->addMenu(QStringLiteral("视图(&V)"));
  view_menu->addAction(QStringLiteral("适应全部 (Space)"), [this]() {
    if (auto* c = active_canvas()) c->FitAll();
  });
  view_menu->addAction(QStringLiteral("恢复 100% (Space+0)"), [this]() {
    if (auto* c = active_canvas()) c->SetZoom100Percent();
  });
  view_menu->addSeparator();
  {
    QMenu* minimap_menu = view_menu->addMenu(QStringLiteral("鸟瞰预览 (Minimap)"));
    auto* grp = new QActionGroup(minimap_menu);
    grp->setExclusive(true);
    act_minimap_auto_ =
        minimap_menu->addAction(QStringLiteral("自动 (超出视口显示)"));
    act_minimap_always_ = minimap_menu->addAction(QStringLiteral("始终显示"));
    act_minimap_off_ = minimap_menu->addAction(QStringLiteral("关闭"));
    for (QAction* a : {act_minimap_auto_, act_minimap_always_, act_minimap_off_}) {
      a->setCheckable(true);
      grp->addAction(a);
    }
    connect(act_minimap_auto_, &QAction::triggered, this, [this]() {
      if (auto* c = active_canvas()) {
        c->SetMinimapMode(canvas::core::MinimapMode::kAuto);
      }
    });
    connect(act_minimap_always_, &QAction::triggered, this, [this]() {
      if (auto* c = active_canvas()) {
        c->SetMinimapMode(canvas::core::MinimapMode::kAlways);
      }
    });
    connect(act_minimap_off_, &QAction::triggered, this, [this]() {
      if (auto* c = active_canvas()) {
        c->SetMinimapMode(canvas::core::MinimapMode::kOff);
      }
    });
  }
  view_menu->addSeparator();
  view_menu->addAction(lib_dock_->toggleViewAction());
  view_menu->addAction(model_browser_dock_->toggleViewAction());
  view_menu->addAction(insp_dock_->toggleViewAction());
  view_menu->addSeparator();
  view_menu->addAction(QStringLiteral("Viewmarks Gallery..."), [this]() {
    if (auto* c = active_canvas()) c->OpenViewmarksGallery();
  });

  QMenu* dbg_menu = menuBar()->addMenu(QStringLiteral("调试(&D)"));
  dbg_menu->addAction(
      QStringLiteral("更新模型 (Update Diagram)"),
      [this]() {
        if (auto* c = active_canvas()) c->UpdateDiagram();
      },
      QKeySequence(QStringLiteral("Ctrl+D")));
  dbg_menu->addSeparator();
  dbg_menu->addAction(act_compile_);
  dbg_menu->addAction(act_sim_);
  dbg_menu->addAction(act_domains_);
  dbg_menu->addAction(act_sample_txt_);
  dbg_menu->addAction(act_sig_dims_);
  dbg_menu->addAction(act_hide_auto_names_);
  dbg_menu->addAction(act_hud_);
  dbg_menu->addSeparator();
  dbg_menu->addAction(QStringLiteral("Timing Legend (Ctrl+J)..."), [this]() {
    if (auto* c = active_canvas()) c->OpenTimingLegendDialog();
  });

  QMenu* help_menu = menuBar()->addMenu(QStringLiteral("帮助(&H)"));
  help_menu->addAction(QStringLiteral("快捷键指南 (F1)"), [this]() {
    ShortcutsHelpDialog dlg(this);
    dlg.exec();
  });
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
  lib_dock_->setMinimumWidth(200);
  addDockWidget(Qt::LeftDockWidgetArea, lib_dock_);
  connect(library_, &LibraryWidget::TemplateActivated, this,
          [this](const BlockTemplate& tmpl) {
            if (auto* c = active_canvas()) c->SpawnBlockAtCenter(tmpl);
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
  model_browser_dock_->setMinimumWidth(200);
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
              if (auto* c = active_canvas()) {
                (void)c->NavigateToHierarchyTarget(block_id, parent_page_id);
              }
            }
          });

  insp_dock_ = new QDockWidget("属性检查器 (Inspector)", this);
  insp_dock_->setObjectName(QStringLiteral("InspectorDock"));
  insp_dock_->setAllowedAreas(Qt::LeftDockWidgetArea | Qt::RightDockWidgetArea);
  insp_dock_->setFeatures(QDockWidget::DockWidgetMovable |
                          QDockWidget::DockWidgetFloatable |
                          QDockWidget::DockWidgetClosable);
  insp_dock_->setMinimumWidth(240);

  inspector_ = new PropertyInspectorWidget(insp_dock_);
  insp_dock_->setWidget(inspector_);
  addDockWidget(Qt::RightDockWidgetArea, insp_dock_);
  resizeDocks({lib_dock_, insp_dock_}, {225, 265}, Qt::Horizontal);

  connect(inspector_, &PropertyInspectorWidget::RouteModeRequested, this,
          [this](int m) {
            if (auto* c = active_canvas()) {
              c->SetRouteMode(static_cast<CanvasWidget::RouteMode>(m));
            }
            SyncToolbarFromActiveCanvas();
          });
  connect(inspector_, &PropertyInspectorWidget::ChannelNudgingToggled, this,
          [this](bool on) {
            if (auto* c = active_canvas()) c->SetEnableChannelNudging(on);
            SyncToolbarFromActiveCanvas();
          });
  connect(inspector_, &PropertyInspectorWidget::CrossStyleRequested, this,
          [this](int st) {
            if (auto* c = active_canvas()) {
              c->SetCrossStyle(static_cast<CrossStyle>(st));
            }
          });
  connect(inspector_, &PropertyInspectorWidget::ModernThemeToggled, this,
          [this](bool on) {
            if (auto* c = active_canvas()) c->SetModernThemeEnabled(on);
            SyncToolbarFromActiveCanvas();
          });
  connect(inspector_, &PropertyInspectorWidget::SignalDimensionsToggled, this,
          [this](bool) { SyncToolbarFromActiveCanvas(); });
  connect(inspector_, &PropertyInspectorWidget::HideAutomaticBlockNamesToggled,
          this, [this](bool) { SyncToolbarFromActiveCanvas(); });
  connect(inspector_, &PropertyInspectorWidget::OpenTimingLegendRequested, this,
          [this]() {
            if (auto* c = active_canvas()) c->OpenTimingLegendDialog();
          });
  connect(inspector_, &PropertyInspectorWidget::OpenViewmarksGalleryRequested,
          this, [this]() {
            if (auto* c = active_canvas()) c->OpenViewmarksGallery();
          });
}
