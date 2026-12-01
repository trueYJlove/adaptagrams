#ifndef LOCALROUTE_QT_DEMO_MAIN_WINDOW_H_
#define LOCALROUTE_QT_DEMO_MAIN_WINDOW_H_

#include <QCheckBox>
#include <QComboBox>
#include <QDockWidget>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QPushButton>
#include <QSpinBox>
#include <QTabWidget>
#include <QWidget>

#include "canvas/core/config_service.h"
#include "canvas_widget.h"
#include "library_widget.h"
#include "model_browser_widget.h"

class MainWindow : public QMainWindow {
  Q_OBJECT

 public:
  explicit MainWindow(unsigned initial_scale = 10000,
                      canvas::core::ConfigService* config_service = nullptr,
                      QWidget* parent = nullptr);
  CanvasWidget* canvas_widget() const { return active_canvas(); }
  ModelBrowserWidget* model_browser() const { return model_browser_; }
  QDockWidget* model_browser_dock() const { return model_browser_dock_; }
  QDockWidget* library_dock() const { return lib_dock_; }
  QTabWidget* tab_widget() const { return tabs_; }

 private slots:
  void OnScaleChanged(int index);
  void OnModeChanged(int index);
  void OnOpenProjectClicked();
  void OnSaveProjectClicked();
  void OnSaveProjectAsClicked();
  void OnExportSvgClicked();
  void OnClearCanvas();
  void OnPortSpinChanged();
  void SyncInspectorFromSelection();
  void UpdateStatusSummary();
  void RebuildBreadcrumbBar();
  void OnOpenSubsystemInNewTab(localroute::Id block_id);
  void OnOpenSubsystemInNewWindow(localroute::Id block_id);

 private:
  CanvasWidget* active_canvas() const;
  void ConnectCanvasSignals(CanvasWidget* c);
  void SyncToolbarFromActiveCanvas();
  void RefreshModelBrowser();
  void BuildDocks();

  QTabWidget* tabs_ = nullptr;
  CanvasWidget* root_canvas_ = nullptr;
  LibraryWidget* library_ = nullptr;
  ModelBrowserWidget* model_browser_ = nullptr;
  QDockWidget* lib_dock_ = nullptr;
  QDockWidget* model_browser_dock_ = nullptr;
  QDockWidget* insp_dock_ = nullptr;
  QWidget* explorer_bar_ = nullptr;
  QHBoxLayout* breadcrumb_layout_ = nullptr;
  QString current_project_path_;

  QComboBox* scale_combo_ = nullptr;
  QComboBox* mode_combo_ = nullptr;
  QCheckBox* nudging_check_ = nullptr;
  QCheckBox* highlight_fallback_check_ = nullptr;
  QLabel* zoom_label_ = nullptr;
  QPushButton* auto_route_btn_ = nullptr;
  QCheckBox* wheel_zoom_check_ = nullptr;
  QPushButton* undo_btn_ = nullptr;
  QPushButton* redo_btn_ = nullptr;
  QAction* act_compile_ = nullptr;
  QAction* act_sim_ = nullptr;
  QAction* act_wide_ = nullptr;
  QAction* act_domains_ = nullptr;
  QAction* act_sample_txt_ = nullptr;
  QAction* act_log_tp_ = nullptr;
  QAction* act_edit_diag_ = nullptr;
  QAction* act_marquee_ = nullptr;
  QAction* act_preserve_align_ = nullptr;
  QAction* act_modern_theme_ = nullptr;
  QAction* act_hud_ = nullptr;
  canvas::core::ConfigService* config_service_ = nullptr;

  // Inspector controls
  QLabel* sel_title_label_ = nullptr;
  QSpinBox* left_spin_ = nullptr;
  QSpinBox* right_spin_ = nullptr;
  QSpinBox* top_spin_ = nullptr;
  QSpinBox* bottom_spin_ = nullptr;
  QPushButton* make_obs_btn_ = nullptr;
  QPushButton* clear_wires_btn_ = nullptr;
  QPushButton* delete_sel_btn_ = nullptr;
  bool updating_inspector_ = false;
};

#endif  // LOCALROUTE_QT_DEMO_MAIN_WINDOW_H_
