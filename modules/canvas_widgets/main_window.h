// Top-level MainWindow shell declaration for the desktop canvas workbench.
// Manages tabbed CanvasWidget views, docks, menus, and friend CanvasTestPeer.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_MAIN_WINDOW_H_
#define LOCALROUTE_CANVAS_WIDGETS_MAIN_WINDOW_H_

#include <QAction>
#include <QActionGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDockWidget>
#include <QElapsedTimer>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QMessageBox>
#include <QPushButton>
#include <QTabWidget>
#include <QToolButton>
#include <QWidget>

#include "canvas/core/config_service.h"
#include "canvas_widget.h"
#include "library_widget.h"
#include "model_browser_widget.h"
#include "property_inspector_widget.h"

struct CanvasTestPeer;

class MainWindow : public QMainWindow {
  Q_OBJECT
  friend struct CanvasTestPeer;

 public:
  explicit MainWindow(int initial_scale = -3,
                      canvas::core::ConfigService* config_service = nullptr,
                      QWidget* parent = nullptr);
  CanvasWidget* canvas_widget() const { return active_canvas(); }
  LibraryWidget* library_widget() const { return library_; }
  ModelBrowserWidget* model_browser() const { return model_browser_; }
  QDockWidget* model_browser_dock() const { return model_browser_dock_; }
  QDockWidget* library_dock() const { return lib_dock_; }
  PropertyInspectorWidget* property_inspector() const { return inspector_; }
  QTabWidget* tab_widget() const { return tabs_; }
  QAction* signal_dimensions_action() const { return act_sig_dims_; }
  QAction* hide_automatic_names_action() const { return act_hide_auto_names_; }
  QAction* canvas_lock_action() const { return act_canvas_lock_; }
  static bool IsProjectFileReadOnly(const QString& path);
  static bool MakeWritableAndSaveProject(
      CanvasWidget* canvas, const QString& path, std::string* error = nullptr,
      canvas::core::ProjectSaveFailure* failure = nullptr);

 protected:
  void closeEvent(QCloseEvent* event) override;
  virtual QMessageBox::StandardButton AskToSave(CanvasWidget* canvas);
  virtual QString ChooseSavePath(const QString& current);
  virtual bool AskToSaveElsewhere(const QString& path,
                                  const std::string& error);
  virtual void ShowProjectError(const QString& message);

 private slots:
  void OnScaleChanged(int index);
  void OnOpenProjectClicked();
  void OnSaveProjectClicked();
  void OnSaveProjectAsClicked();
  void OnExportSvgClicked();
  void OnClearCanvas();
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
  void BuildMenuBar();
  void BuildDocks();
  void SyncCanvasLockAction(bool locked, bool force = false);
  bool SaveCanvas(CanvasWidget* canvas, bool save_as = false);
  bool ConfirmReplacement(CanvasWidget* canvas);
  bool CheckTarget(CanvasWidget* canvas, const QString& path);
  int active_preset_index_ = -1;

  QTabWidget* tabs_ = nullptr;
  CanvasWidget* root_canvas_ = nullptr;
  LibraryWidget* library_ = nullptr;
  ModelBrowserWidget* model_browser_ = nullptr;
  PropertyInspectorWidget* inspector_ = nullptr;
  QDockWidget* lib_dock_ = nullptr;
  QDockWidget* model_browser_dock_ = nullptr;
  QDockWidget* insp_dock_ = nullptr;
  QWidget* explorer_bar_ = nullptr;
  QHBoxLayout* breadcrumb_layout_ = nullptr;
  QString last_window_title_;
  int last_zoom_pct_ = -1;
  bool last_can_undo_ = false;
  bool last_can_redo_ = false;
  bool last_can_auto_route_ = false;
  QElapsedTimer status_bar_timer_;
  unsigned last_status_blocks_ = 0;
  unsigned last_status_conns_ = 0;
  int last_status_zoom_pct_ = -1;

  QComboBox* scale_combo_ = nullptr;
  QLabel* zoom_label_ = nullptr;
  QToolButton* auto_route_btn_ = nullptr;
  QToolButton* undo_btn_ = nullptr;
  QToolButton* redo_btn_ = nullptr;
  QAction* act_compile_ = nullptr;
  QAction* act_sim_ = nullptr;
  QAction* act_wide_ = nullptr;
  QAction* act_domains_ = nullptr;
  QAction* act_sample_txt_ = nullptr;
  QAction* act_log_tp_ = nullptr;
  QAction* act_edit_diag_ = nullptr;
  QAction* act_marquee_ = nullptr;
  QAction* act_modern_theme_ = nullptr;
  QAction* act_hud_ = nullptr;
  QAction* act_wheel_zoom_ = nullptr;
  QAction* act_nudging_ = nullptr;
  QAction* act_fallback_ = nullptr;
  QAction* act_minimap_auto_ = nullptr;
  QAction* act_minimap_always_ = nullptr;
  QAction* act_minimap_off_ = nullptr;
  QAction* act_sig_dims_ = nullptr;
  QAction* act_hide_auto_names_ = nullptr;
  QAction* act_canvas_lock_ = nullptr;
  bool last_canvas_locked_ = false;
  canvas::core::ConfigService* config_service_ = nullptr;
};

#endif  // LOCALROUTE_CANVAS_WIDGETS_MAIN_WINDOW_H_
