// Declarations for floating canvas overlay widgets, popups, and dialogs.
// Includes quick-insert, hints, palette, trace bar, action bar, and popovers.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_CANVAS_OVERLAYS_H_
#define LOCALROUTE_CANVAS_WIDGETS_CANVAS_OVERLAYS_H_

#include <QCheckBox>
#include <QComboBox>
#include <QDialog>
#include <QFrame>
#include <QLabel>
#include <QLineEdit>
#include <QListWidget>
#include <QPushButton>
#include <QString>
#include <QStringList>
#include <QTabWidget>
#include <QToolButton>
#include <QWidget>
#include <functional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "canvas/core/canvas_model.h"
#include "library_widget.h"

enum class HintsMode {
  kMovement = 0,
  kKeyboardSelection = 1,
  kKeyboardMovement = 2,
  kSignalTracing = 3,
  kPanAndZoom = 4,
  kResize = 5,
};

enum class PaletteTool { kPointer = 0, kZoom = 1, kArea = 2, kAnnotation = 3 };

struct QuickInsertChoice {
  bool is_action = false;
  QString id;
  QString title;
  QString category;
  QString library_path;
  QString capabilities;
  QString details;
  BlockTemplate block_template;
};

class QuickInsertPopup final : public QFrame {
  Q_OBJECT

 public:
  explicit QuickInsertPopup(QWidget* parent = nullptr);

  void OpenAt(const QPoint& pos, const QRect& host_bounds,
              bool contextual_dangling = false,
              bool dangling_expects_sink = true, int initial_tab = 0,
              bool prefer_annotation_first = false);
  QLineEdit* search_edit() const { return search_edit_; }
  QListWidget* list_widget() const { return list_; }
  QLabel* details_title_label() const { return details_title_; }
  QLabel* details_path_label() const { return details_path_; }
  QLabel* details_body_label() const { return details_label_; }

 signals:
  void BlockChosen(const BlockTemplate& tmpl);
  void ActionChosen(const QString& action_id);
  void Cancelled();

 protected:
  bool eventFilter(QObject* watched, QEvent* event) override;

 private:
  void PopulateCatalog();
  void RefreshList();
  void AcceptCurrent();

  QLineEdit* search_edit_ = nullptr;
  QTabWidget* tabs_ = nullptr;
  QListWidget* list_ = nullptr;
  QFrame* details_pane_ = nullptr;
  QLabel* details_title_ = nullptr;
  QLabel* details_path_ = nullptr;
  QLabel* details_caps_ = nullptr;
  QLabel* details_label_ = nullptr;
  std::vector<QuickInsertChoice> catalog_;
  bool contextual_dangling_ = false;
  bool dangling_expects_sink_ = true;
  bool prefer_annotation_first_ = false;
  qint64 last_ctrl_period_ms_ = -10000;
};

class HintsPanelWidget final : public QFrame {
  Q_OBJECT

 public:
  explicit HintsPanelWidget(QWidget* parent = nullptr);

  void SetMode(HintsMode mode);
  HintsMode mode() const { return mode_; }
  void ToggleCollapsed();
  bool is_collapsed() const { return collapsed_; }

 signals:
  void ShortcutsHelpRequested();

 private:
  void LoadPersistedCollapse();
  void SavePersistedCollapse();
  void UpdateContent();

  HintsMode mode_ = HintsMode::kMovement;
  bool collapsed_ = false;
  std::unordered_map<int, bool> collapse_cache_;
  QLabel* title_label_ = nullptr;
  QLabel* body_label_ = nullptr;
  QToolButton* toggle_btn_ = nullptr;
  QToolButton* help_btn_ = nullptr;
  QWidget* body_host_ = nullptr;
};

class EditorPaletteWidget final : public QFrame {
  Q_OBJECT

 public:
  explicit EditorPaletteWidget(QWidget* parent = nullptr);

  void SetActiveTool(PaletteTool tool);
  PaletteTool active_tool() const { return active_tool_; }
  void SetCanvasLocked(bool locked);
  QToolButton* lock_button() const { return lock_btn_; }

 signals:
  void ToolSelected(PaletteTool tool);
  void CreateImageRequested();
  void ViewmarksMenuRequested(const QPoint& global_pos);
  void CanvasLockToggled(bool locked);

 protected:
  bool eventFilter(QObject* watched, QEvent* event) override;

 private:
  PaletteTool active_tool_ = PaletteTool::kPointer;
  QToolButton* ptr_btn_ = nullptr;
  QToolButton* zoom_btn_ = nullptr;
  QToolButton* note_btn_ = nullptr;
  QToolButton* image_btn_ = nullptr;
  QToolButton* area_btn_ = nullptr;
  QToolButton* viewmark_btn_ = nullptr;
  QToolButton* lock_btn_ = nullptr;
  bool zoom_drag_armed_ = false;
  QPoint zoom_drag_press_pos_;
};

class TraceNavBarWidget final : public QFrame {
  Q_OBJECT

 public:
  explicit TraceNavBarWidget(QWidget* parent = nullptr);

  void SetInfo(const QString& info_text, int candidate_idx,
               int candidate_count);

 signals:
  void StepBackwardRequested();
  void StepForwardRequested();
  void PrevCandidateRequested();
  void NextCandidateRequested();
  void TogglePortValueRequested();
  void ClearTraceRequested();

 private:
  QLabel* info_label_ = nullptr;
  QLabel* cand_label_ = nullptr;
  QToolButton* prev_cand_btn_ = nullptr;
  QToolButton* next_cand_btn_ = nullptr;
};

class FloatingActionBarWidget final : public QFrame {
  Q_OBJECT

 public:
  enum class TargetKind {
    kNone,
    kSingleBlock,
    kMultiSelect,
    kSignalLine,
    kEmptyMarquee
  };

  explicit FloatingActionBarWidget(QWidget* parent = nullptr);

  void Configure(TargetKind kind, bool expanded, bool is_commented,
                 bool is_name_shown, bool is_bus_element, bool bus_compact,
                 bool is_logged);
  void SetHoverDelays(int expand_ms, int exit_ms);
  void TriggerExpand(int delay_ms);
  void TriggerCollapse(int grace_ms);
  void CancelTimers();
  bool is_expanded() const { return expanded_; }

 signals:
  void ExpandedChanged(bool expanded);
  void ActionTriggered(const QString& action_id, const QPoint& global_pos);

 protected:
  void enterEvent(QEvent* event) override;
  void leaveEvent(QEvent* event) override;

 private:
  TargetKind kind_ = TargetKind::kNone;
  bool expanded_ = false;
  bool configured_ = false;
  bool last_is_commented_ = false;
  bool last_is_name_shown_ = false;
  bool last_is_bus_element_ = false;
  bool last_bus_compact_ = false;
  bool last_is_logged_ = false;
  QToolButton* ellipsis_btn_ = nullptr;
  QWidget* buttons_host_ = nullptr;
  QTimer* expand_timer_ = nullptr;
  QTimer* exit_timer_ = nullptr;
  std::vector<QToolButton*> action_buttons_;
};

class EditTimeCardPopup final : public QFrame {
  Q_OBJECT

 public:
  explicit EditTimeCardPopup(QWidget* parent = nullptr);

  void ShowForBlock(localroute::Id block_id, bool is_error,
                    const QString& title, const QString& message,
                    const QPoint& pos, const QRect& host_bounds);

 signals:
  void FixRequested(localroute::Id block_id);
  void SuppressRequested(localroute::Id block_id);
  void HelpRequested(const QString& topic);

 private:
  localroute::Id block_id_ = 0;
  QLabel* badge_label_ = nullptr;
  QLabel* message_label_ = nullptr;
};

class ShortcutsHelpDialog final : public QDialog {
  Q_OBJECT

 public:
  explicit ShortcutsHelpDialog(QWidget* parent = nullptr);
};

class BreakpointsListDialog final : public QDialog {
  Q_OBJECT

 public:
  struct Entry {
    localroute::Id conn_id = 0;
    QString label;
    canvas::core::BreakpointState state =
        canvas::core::BreakpointState::kEnabled;
    bool hit = false;
  };

  explicit BreakpointsListDialog(QWidget* parent = nullptr);
  void Populate(const std::vector<Entry>& entries);

 signals:
  void SignalHighlighted(localroute::Id conn_id);
  void BreakpointStateChanged(localroute::Id conn_id,
                              canvas::core::BreakpointState state);
  void StepDebugRequested(int step_kind);

 private:
  QListWidget* list_ = nullptr;
};

class PortValuePopover final : public QFrame {
  Q_OBJECT

 public:
  explicit PortValuePopover(QWidget* parent = nullptr);
  void ShowSignal(
      localroute::Id conn_id, const QString& title, const QString& value_text,
      const std::vector<std::pair<std::string, std::string>>& leaves,
      const QPoint& pos, const QRect& host_bounds,
      const std::unordered_set<std::string>& selected_leaves = {},
      bool only_selected = false);
  QListWidget* list_widget() const { return list_; }
  QCheckBox* only_selected_checkbox() const { return only_selected_check_; }

 signals:
  void BusLeafFilterChanged(localroute::Id conn_id,
                            const QStringList& selected_leaves,
                            bool only_selected);

 private:
  void RebuildLeafList(const QString& query, const QString& fallback_value);
  void EmitFilterChanged();

  localroute::Id conn_id_ = 0;
  QLineEdit* search_edit_ = nullptr;
  QListWidget* list_ = nullptr;
  QLabel* header_label_ = nullptr;
  QCheckBox* only_selected_check_ = nullptr;
  std::vector<std::pair<std::string, std::string>> leaves_;
  std::unordered_set<std::string> selected_leaves_;
  bool updating_list_ = false;
};

class TimingLegendDialog final : public QDialog {
  Q_OBJECT

 public:
  struct RateEntry {
    QString code;
    QString description;
    double period_sec = 0.0;
    QColor color;
    int block_count = 0;
    bool checked = true;
  };

  explicit TimingLegendDialog(QWidget* parent = nullptr);

  void Populate(const std::vector<RateEntry>& entries,
                const std::string& preset_name);
  QComboBox* preset_combo() const { return preset_combo_; }
  QCheckBox* freq_mode_check() const { return freq_mode_check_; }
  QListWidget* rate_list() const { return rate_list_; }

 signals:
  void PresetChanged(const QString& preset_name);
  void RateFilterChanged(const QStringList& enabled_rates);
  void RateSourceFocusRequested(const QString& rate_code);

 private:
  void RebuildRows();

  QComboBox* preset_combo_ = nullptr;
  QCheckBox* freq_mode_check_ = nullptr;
  QListWidget* rate_list_ = nullptr;
  std::vector<RateEntry> entries_;
  bool updating_rows_ = false;
};

class BusElementPickerPopup final : public QFrame {
  Q_OBJECT

 public:
  explicit BusElementPickerPopup(QWidget* parent = nullptr);

  void OpenForBlock(localroute::Id block_id, const QStringList& candidates,
                    const QPoint& pos, const QRect& host_bounds);

 signals:
  void ElementSelected(localroute::Id block_id, const QString& element_name);

 private:
  localroute::Id block_id_ = 0;
  QLabel* header_label_ = nullptr;
  QListWidget* list_ = nullptr;
  QLineEdit* custom_edit_ = nullptr;
  QPushButton* add_btn_ = nullptr;
};

class ViewmarksGalleryWidget final : public QDialog {
  Q_OBJECT

 public:
  explicit ViewmarksGalleryWidget(QWidget* parent = nullptr);

  void Populate(const std::vector<canvas::core::Viewmark>& personal_vms,
                const std::vector<canvas::core::Viewmark>& model_vms);
  QTabWidget* tabs() const { return tabs_; }
  QListWidget* personal_list() const { return personal_list_; }
  QListWidget* model_list() const { return model_list_; }

 signals:
  void AddViewmarkRequested(bool is_model, const QString& name);
  void JumpViewmarkRequested(const QString& id, bool is_model);
  void RenameViewmarkRequested(const QString& id, bool is_model,
                               const QString& new_name);
  void RefreshViewmarkRequested(const QString& id, bool is_model);
  void DeleteViewmarkRequested(const QString& id, bool is_model);

 private:
  QListWidget* ActiveList() const;
  QTabWidget* tabs_ = nullptr;
  QListWidget* personal_list_ = nullptr;
  QListWidget* model_list_ = nullptr;
  QPushButton* add_btn_ = nullptr;
  QPushButton* jump_btn_ = nullptr;
  QPushButton* rename_btn_ = nullptr;
  QPushButton* refresh_btn_ = nullptr;
  QPushButton* delete_btn_ = nullptr;
};

#endif  // LOCALROUTE_CANVAS_WIDGETS_CANVAS_OVERLAYS_H_
