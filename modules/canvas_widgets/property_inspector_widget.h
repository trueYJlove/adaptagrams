// PropertyInspectorWidget dock declaration for inspecting canvas selections.
// Hosts stacked inspector pages for overview, single block, signal, and multi.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_PROPERTY_INSPECTOR_WIDGET_H_
#define LOCALROUTE_CANVAS_WIDGETS_PROPERTY_INSPECTOR_WIDGET_H_

#include <QCheckBox>
#include <QComboBox>
#include <QHash>
#include <QLabel>
#include <QLineEdit>
#include <QPointer>
#include <QPushButton>
#include <QScrollArea>
#include <QSpinBox>
#include <QStackedWidget>
#include <QWidget>

#include "canvas_widget.h"

/// Context-sensitive commercial Property Inspector synchronized with the
/// active CanvasWidget selection (Overview / Single Block / Single Signal /
/// Multi-Selection).
class PropertyInspectorWidget final : public QWidget {
  Q_OBJECT

 public:
  explicit PropertyInspectorWidget(QWidget* parent = nullptr);

  void SyncFromCanvas(CanvasWidget* canvas);
  void CommitFocusedText(CanvasWidget* canvas);
  void SyncRouteMode(CanvasWidget::RouteMode mode);

  QStackedWidget* stacked_widget() const { return stack_; }
  QComboBox* overview_route_mode_combo() const { return ov_route_mode_combo_; }
  QCheckBox* overview_signal_dimensions_check() const {
    return ov_sig_dims_check_;
  }
  QCheckBox* overview_hide_automatic_names_check() const {
    return ov_hide_auto_names_check_;
  }
  QLineEdit* block_name_edit() const { return blk_name_edit_; }
  QLineEdit* block_param_edit() const { return blk_param_edit_; }
  QComboBox* block_domain_combo() const { return blk_domain_combo_; }
  QComboBox* block_sample_time_combo() const { return blk_sample_combo_; }
  QLineEdit* signal_name_edit() const { return sig_name_edit_; }
  QComboBox* signal_port_value_combo() const { return sig_pv_state_combo_; }
  QSpinBox* left_spin() const { return left_spin_; }
  QSpinBox* right_spin() const { return right_spin_; }
  QSpinBox* top_spin() const { return top_spin_; }
  QSpinBox* bottom_spin() const { return bottom_spin_; }

 signals:
  void RouteModeRequested(int mode_value);
  void ChannelNudgingToggled(bool enabled);
  void CrossStyleRequested(int style_value);
  void ModernThemeToggled(bool enabled);
  void SignalDimensionsToggled(bool enabled);
  void HideAutomaticBlockNamesToggled(bool enabled);
  void OpenTimingLegendRequested();
  void OpenViewmarksGalleryRequested();

 private:
  void BuildOverviewPage(QWidget* page);
  void BuildBlockPage(QWidget* page);
  void BuildSignalPage(QWidget* page);
  void BuildMultiPage(QWidget* page);

  void CommitText(QLineEdit* edit);
  void CommitBlockEdit(QWidget* field);
  void CommitSignalEdit(QWidget* field);
  void RefreshColorButton(QPushButton* btn, std::uint32_t argb,
                          const QString& empty_label);
  void UpdateParamEvalBadge(const QString& text);

  QPointer<CanvasWidget> canvas_;
  bool syncing_ = false;
  QHash<QLineEdit*, QString> displayed_text_;
  localroute::Id current_page_id_ = 0;
  localroute::Id current_block_id_ = 0;
  localroute::Id current_conn_id_ = 0;
  std::uint32_t blk_fg_argb_ = 0;
  std::uint32_t blk_fill_argb_ = 0;

  QStackedWidget* stack_ = nullptr;

  // Page 0: Canvas Overview
  QLabel* ov_page_label_ = nullptr;
  QLabel* ov_stats_label_ = nullptr;
  QComboBox* ov_route_mode_combo_ = nullptr;
  QCheckBox* ov_nudging_check_ = nullptr;
  QComboBox* ov_cross_style_combo_ = nullptr;
  QCheckBox* ov_modern_theme_check_ = nullptr;
  QCheckBox* ov_sig_dims_check_ = nullptr;
  QCheckBox* ov_hide_auto_names_check_ = nullptr;

  // Page 1: Single Block
  QLabel* blk_header_label_ = nullptr;
  QLineEdit* blk_name_edit_ = nullptr;
  QLineEdit* blk_param_edit_ = nullptr;
  QLabel* blk_eval_label_ = nullptr;
  QPushButton* blk_fg_btn_ = nullptr;
  QPushButton* blk_fill_btn_ = nullptr;
  QPushButton* blk_reset_color_btn_ = nullptr;
  QComboBox* blk_name_place_combo_ = nullptr;
  QComboBox* blk_name_vis_combo_ = nullptr;
  QCheckBox* blk_comment_out_check_ = nullptr;
  QCheckBox* blk_comment_thru_check_ = nullptr;
  QComboBox* blk_sample_combo_ = nullptr;
  QComboBox* blk_domain_combo_ = nullptr;
  QComboBox* blk_sec_domain_combo_ = nullptr;
  QComboBox* blk_port_label_mode_combo_ = nullptr;
  QCheckBox* blk_preview_check_ = nullptr;
  QSpinBox* left_spin_ = nullptr;
  QSpinBox* right_spin_ = nullptr;
  QSpinBox* top_spin_ = nullptr;
  QSpinBox* bottom_spin_ = nullptr;

  // Page 2: Single Signal
  QLabel* sig_header_label_ = nullptr;
  QLineEdit* sig_name_edit_ = nullptr;
  QCheckBox* sig_vis_name_check_ = nullptr;
  QComboBox* sig_type_combo_ = nullptr;
  QComboBox* sig_domain_combo_ = nullptr;
  QComboBox* sig_sample_combo_ = nullptr;
  QCheckBox* sig_logged_check_ = nullptr;
  QCheckBox* sig_tp_check_ = nullptr;
  QComboBox* sig_bp_combo_ = nullptr;
  QComboBox* sig_pv_state_combo_ = nullptr;
  QLineEdit* sig_pv_text_edit_ = nullptr;
  QCheckBox* sig_pv_show_check_ = nullptr;

  // Page 3: Multi-Selection
  QLabel* multi_header_label_ = nullptr;
};

#endif  // LOCALROUTE_CANVAS_WIDGETS_PROPERTY_INSPECTOR_WIDGET_H_
