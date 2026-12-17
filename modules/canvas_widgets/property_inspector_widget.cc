// Contextual property inspector dock for overview, block, signal, and
// multi-edit.
// Syncs selection attributes from CanvasWidget and commits edited properties.
// See docs/guide/14_canvas_widgets_and_app.md

#include "property_inspector_widget.h"

#include <QColorDialog>
#include <QFormLayout>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <array>

using namespace canvas::core;

namespace {

void PopulateSampleTimeItems(QComboBox* combo) {
  combo->clear();
  const struct {
    const char* code;
    const char* label;
  } kRates[] = {{"", "Inherited (自动)"},     {"Cont", "Cont — Continuous"},
                {"FiM", "FiM — Fixed in Minor"}, {"D1", "D1 — Discrete 1 (0.01s)"},
                {"D2", "D2 — Discrete 2 (0.02s)"}, {"D3", "D3 — Discrete 3 (0.05s)"},
                {"D4", "D4 — Discrete 4 (0.1s)"},  {"D5", "D5 — Discrete 5 (0.2s)"},
                {"Inf", "Inf — Constant"},     {"A1", "A1 — Asynchronous"},
                {"IE", "IE — Init/Term/Reset"}, {"M1", "M1 — Multirate"},
                {"U1", "U1 — Union Rate"},     {"Trig", "Trig — Triggered"}};
  for (const auto& r : kRates) {
    combo->addItem(QString::fromUtf8(r.label), QString::fromUtf8(r.code));
  }
}

void PopulateDomainItems(QComboBox* combo) {
  combo->clear();
  const struct {
    PhysicalDomain d;
    const char* label;
  } kDomains[] = {{PhysicalDomain::kNone, "None"},
                  {PhysicalDomain::kElectrical, "Electrical (蓝)"},
                  {PhysicalDomain::kMechanical, "Mechanical (绿)"},
                  {PhysicalDomain::kThermal, "Thermal (橙)"},
                  {PhysicalDomain::kTwoPhase, "Two-Phase (青)"}};
  for (const auto& d : kDomains) {
    combo->addItem(QString::fromUtf8(d.label), static_cast<int>(d.d));
  }
}

QGroupBox* MakeInspectorGroup(const QString& title, QWidget* parent) {
  auto* g = new QGroupBox(title, parent);
  g->setStyleSheet(
      "QGroupBox { font-weight: 600; font-size: 11px; color: #334155; "
      "border: 1px solid #e2e8f0; border-radius: 6px; margin-top: 8px; "
      "padding-top: 12px; background: #ffffff; }"
      "QGroupBox::title { subcontrol-origin: margin; left: 8px; padding: 0 4px; }");
  return g;
}

}  // namespace

PropertyInspectorWidget::PropertyInspectorWidget(QWidget* parent)
    : QWidget(parent) {
  setObjectName(QStringLiteral("PropertyInspectorWidget"));
  auto* outer = new QVBoxLayout(this);
  outer->setContentsMargins(0, 0, 0, 0);

  auto* scroll = new QScrollArea(this);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setStyleSheet(
      "QScrollArea { background: #f8fafc; }"
      "QLineEdit, QComboBox, QSpinBox { min-height: 22px; font-size: 12px; "
      "border: 1px solid #cbd5e1; border-radius: 4px; background: #ffffff; "
      "padding: 1px 5px; }"
      "QPushButton { min-height: 24px; border: 1px solid #cbd5e1; "
      "border-radius: 4px; background: #ffffff; padding: 2px 8px; font-size: 12px; }"
      "QPushButton:hover { background: #f1f5f9; }"
      "QCheckBox { font-size: 12px; color: #334155; }");

  stack_ = new QStackedWidget(scroll);
  auto* p0 = new QWidget(stack_);
  auto* p1 = new QWidget(stack_);
  auto* p2 = new QWidget(stack_);
  auto* p3 = new QWidget(stack_);
  BuildOverviewPage(p0);
  BuildBlockPage(p1);
  BuildSignalPage(p2);
  BuildMultiPage(p3);
  stack_->addWidget(p0);
  stack_->addWidget(p1);
  stack_->addWidget(p2);
  stack_->addWidget(p3);

  scroll->setWidget(stack_);
  outer->addWidget(scroll);
}

void PropertyInspectorWidget::BuildOverviewPage(QWidget* page) {
  auto* v = new QVBoxLayout(page);
  v->setContentsMargins(8, 8, 8, 8);
  v->setSpacing(8);

  auto* hdr = MakeInspectorGroup(QStringLiteral("当前画布概览"), page);
  auto* hf = new QFormLayout(hdr);
  ov_page_label_ = new QLabel(QStringLiteral("Model"), hdr);
  ov_page_label_->setStyleSheet(QStringLiteral("font-weight: 600; color: #0f172a;"));
  ov_stats_label_ = new QLabel(QStringLiteral("0 模块 / 0 连线"), hdr);
  hf->addRow(QStringLiteral("层级:"), ov_page_label_);
  hf->addRow(QStringLiteral("规模:"), ov_stats_label_);
  v->addWidget(hdr);

  auto* opts = MakeInspectorGroup(QStringLiteral("引擎与视觉选项"), page);
  auto* of = new QFormLayout(opts);
  ov_route_mode_combo_ = new QComboBox(opts);
  ov_route_mode_combo_->addItem(
      QStringLiteral("Sync (同步)"),
      static_cast<int>(CanvasWidget::RouteMode::kSync));
  ov_route_mode_combo_->addItem(
      QStringLiteral("Async (异步)"),
      static_cast<int>(CanvasWidget::RouteMode::kAsync));
  ov_nudging_check_ = new QCheckBox(QStringLiteral("通道防重叠分轨"), opts);
  ov_cross_style_combo_ = new QComboBox(opts);
  ov_cross_style_combo_->addItem(QStringLiteral("Tunnel 透明断口"),
                                  static_cast<int>(CrossStyle::kTunnel));
  ov_cross_style_combo_->addItem(QStringLiteral("Hop 跳线弧"),
                                  static_cast<int>(CrossStyle::kHop));
  ov_cross_style_combo_->addItem(QStringLiteral("None 直穿"),
                                  static_cast<int>(CrossStyle::kNone));
  ov_modern_theme_check_ =
      new QCheckBox(QStringLiteral("现代浅色主题 (含阴影 LOD)"), opts);
  ov_sig_dims_check_ =
      new QCheckBox(QStringLiteral("Signal Dimensions (显示信号维度)"), opts);
  ov_hide_auto_names_check_ =
      new QCheckBox(QStringLiteral("Hide Automatic Block Names"), opts);
  ov_hide_auto_names_check_->setChecked(true);
  of->addRow(QStringLiteral("路由模式:"), ov_route_mode_combo_);
  of->addRow(QStringLiteral("交叉样式:"), ov_cross_style_combo_);
  of->addRow(ov_nudging_check_);
  of->addRow(ov_modern_theme_check_);
  of->addRow(ov_sig_dims_check_);
  of->addRow(ov_hide_auto_names_check_);
  v->addWidget(opts);

  auto* tools = MakeInspectorGroup(QStringLiteral("快捷调试工具"), page);
  auto* tv = new QVBoxLayout(tools);
  auto* legend_btn =
      new QPushButton(QStringLiteral("Timing Legend (Ctrl+J)..."), tools);
  auto* viewmarks_btn =
      new QPushButton(QStringLiteral("Viewmarks Gallery..."), tools);
  tv->addWidget(legend_btn);
  tv->addWidget(viewmarks_btn);
  v->addWidget(tools);
  v->addStretch(1);

  connect(ov_route_mode_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, [this](int idx) {
            if (!syncing_ && idx >= 0) {
              emit RouteModeRequested(ov_route_mode_combo_->itemData(idx).toInt());
            }
          });
  connect(ov_nudging_check_, &QCheckBox::toggled, this, [this](bool on) {
    if (!syncing_) emit ChannelNudgingToggled(on);
  });
  connect(ov_cross_style_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
          this, [this](int idx) {
            if (!syncing_ && idx >= 0) {
              emit CrossStyleRequested(ov_cross_style_combo_->itemData(idx).toInt());
            }
          });
  connect(ov_modern_theme_check_, &QCheckBox::toggled, this, [this](bool on) {
    if (!syncing_) emit ModernThemeToggled(on);
  });
  connect(ov_sig_dims_check_, &QCheckBox::toggled, this, [this](bool on) {
    if (!syncing_) {
      if (canvas_) canvas_->SetShowSignalDimensions(on);
      emit SignalDimensionsToggled(on);
    }
  });
  connect(ov_hide_auto_names_check_, &QCheckBox::toggled, this, [this](bool on) {
    if (!syncing_) {
      if (canvas_) canvas_->SetHideAutomaticBlockNames(on);
      emit HideAutomaticBlockNamesToggled(on);
    }
  });
  connect(legend_btn, &QPushButton::clicked, this,
          &PropertyInspectorWidget::OpenTimingLegendRequested);
  connect(viewmarks_btn, &QPushButton::clicked, this,
          &PropertyInspectorWidget::OpenViewmarksGalleryRequested);
}

void PropertyInspectorWidget::BuildBlockPage(QWidget* page) {
  auto* v = new QVBoxLayout(page);
  v->setContentsMargins(8, 8, 8, 8);
  v->setSpacing(6);

  blk_header_label_ = new QLabel(QStringLiteral("Block"), page);
  blk_header_label_->setStyleSheet(
      QStringLiteral("font-weight: 700; font-size: 13px; color: #0f172a; padding: 2px;"));
  v->addWidget(blk_header_label_);

  auto* basic_grp = MakeInspectorGroup(QStringLiteral("身份与参数"), page);
  auto* bf = new QFormLayout(basic_grp);
  blk_name_edit_ = new QLineEdit(basic_grp);
  blk_param_edit_ = new QLineEdit(basic_grp);
  blk_eval_label_ = new QLabel(basic_grp);
  blk_eval_label_->setStyleSheet(QStringLiteral("color: #0369a1; font-size: 11px;"));
  bf->addRow(QStringLiteral("名称:"), blk_name_edit_);
  bf->addRow(QStringLiteral("关键参数:"), blk_param_edit_);
  bf->addRow(QStringLiteral("求值:"), blk_eval_label_);
  v->addWidget(basic_grp);

  auto* app_grp = MakeInspectorGroup(QStringLiteral("外观与注释状态"), page);
  auto* af = new QFormLayout(app_grp);
  auto* color_row = new QWidget(app_grp);
  auto* color_h = new QHBoxLayout(color_row);
  color_h->setContentsMargins(0, 0, 0, 0);
  blk_fg_btn_ = new QPushButton(QStringLiteral("前景默认"), color_row);
  blk_fill_btn_ = new QPushButton(QStringLiteral("填充默认"), color_row);
  blk_reset_color_btn_ = new QPushButton(QStringLiteral("重置"), color_row);
  color_h->addWidget(blk_fg_btn_, 1);
  color_h->addWidget(blk_fill_btn_, 1);
  color_h->addWidget(blk_reset_color_btn_);

  blk_name_place_combo_ = new QComboBox(app_grp);
  blk_name_place_combo_->addItem(QStringLiteral("上方 (Above)"),
                                 static_cast<int>(NamePlacement::kAbove));
  blk_name_place_combo_->addItem(QStringLiteral("下方 (Below)"),
                                 static_cast<int>(NamePlacement::kBelow));
  blk_name_place_combo_->addItem(QStringLiteral("左侧 (Left)"),
                                 static_cast<int>(NamePlacement::kLeft));
  blk_name_place_combo_->addItem(QStringLiteral("右侧 (Right)"),
                                 static_cast<int>(NamePlacement::kRight));

  blk_name_vis_combo_ = new QComboBox(app_grp);
  blk_name_vis_combo_->addItem(QStringLiteral("自动 (Auto)"), 0);
  blk_name_vis_combo_->addItem(QStringLiteral("始终显示"), 1);
  blk_name_vis_combo_->addItem(QStringLiteral("强制隐藏"), 2);

  blk_comment_out_check_ = new QCheckBox(QStringLiteral("Commented Out"), app_grp);
  blk_comment_thru_check_ =
      new QCheckBox(QStringLiteral("Comment Through"), app_grp);
  af->addRow(QStringLiteral("配色:"), color_row);
  af->addRow(QStringLiteral("名称方位:"), blk_name_place_combo_);
  af->addRow(QStringLiteral("名称显示:"), blk_name_vis_combo_);
  af->addRow(blk_comment_out_check_);
  af->addRow(blk_comment_thru_check_);
  v->addWidget(app_grp);

  auto* mod_grp = MakeInspectorGroup(QStringLiteral("采样率 / 物理域 / 子系统"), page);
  auto* mf = new QFormLayout(mod_grp);
  blk_sample_combo_ = new QComboBox(mod_grp);
  PopulateSampleTimeItems(blk_sample_combo_);
  blk_domain_combo_ = new QComboBox(mod_grp);
  PopulateDomainItems(blk_domain_combo_);
  blk_sec_domain_combo_ = new QComboBox(mod_grp);
  PopulateDomainItems(blk_sec_domain_combo_);
  blk_port_label_mode_combo_ = new QComboBox(mod_grp);
  blk_port_label_mode_combo_->addItem(QStringLiteral("From Port Icon"),
                                      static_cast<int>(PortLabelMode::kFromPortIcon));
  blk_port_label_mode_combo_->addItem(QStringLiteral("Port Block Name"),
                                      static_cast<int>(PortLabelMode::kFromPortBlockName));
  blk_port_label_mode_combo_->addItem(QStringLiteral("Signal Name"),
                                      static_cast<int>(PortLabelMode::kSignalName));
  blk_port_label_mode_combo_->addItem(QStringLiteral("None"),
                                      static_cast<int>(PortLabelMode::kNone));
  blk_preview_check_ =
      new QCheckBox(QStringLiteral("子系统 Content Preview"), mod_grp);
  mf->addRow(QStringLiteral("采样率:"), blk_sample_combo_);
  mf->addRow(QStringLiteral("主物理域:"), blk_domain_combo_);
  mf->addRow(QStringLiteral("副物理域:"), blk_sec_domain_combo_);
  mf->addRow(QStringLiteral("端口标签:"), blk_port_label_mode_combo_);
  mf->addRow(blk_preview_check_);
  v->addWidget(mod_grp);

  auto* port_grp = MakeInspectorGroup(QStringLiteral("端口配置与操作"), page);
  auto* pf = new QFormLayout(port_grp);
  auto make_spin = [&](int max_val) {
    auto* sp = new QSpinBox(port_grp);
    sp->setRange(0, max_val);
    return sp;
  };
  left_spin_ = make_spin(16);
  right_spin_ = make_spin(16);
  top_spin_ = make_spin(8);
  bottom_spin_ = make_spin(8);
  pf->addRow(QStringLiteral("左 (输入):"), left_spin_);
  pf->addRow(QStringLiteral("右 (输出):"), right_spin_);
  pf->addRow(QStringLiteral("上端口:"), top_spin_);
  pf->addRow(QStringLiteral("下端口:"), bottom_spin_);

  auto* btn_grid = new QGridLayout();
  auto* obs_btn = new QPushButton(QStringLiteral("设为障碍物"), port_grp);
  auto* clr_btn = new QPushButton(QStringLiteral("清除连线"), port_grp);
  auto* fit_btn = new QPushButton(QStringLiteral("适应内容"), port_grp);
  auto* del_btn = new QPushButton(QStringLiteral("删除 (Del)"), port_grp);
  btn_grid->addWidget(obs_btn, 0, 0);
  btn_grid->addWidget(clr_btn, 0, 1);
  btn_grid->addWidget(fit_btn, 1, 0);
  btn_grid->addWidget(del_btn, 1, 1);
  pf->addRow(btn_grid);
  v->addWidget(port_grp);
  v->addStretch(1);

  for (auto* edit : {blk_name_edit_, blk_param_edit_}) {
    connect(edit, &QLineEdit::editingFinished, this,
            [this, edit] { CommitText(edit); });
  }
  connect(blk_param_edit_, &QLineEdit::textChanged, this,
          [this](const QString& txt) { UpdateParamEvalBadge(txt); });
  connect(blk_fg_btn_, &QPushButton::clicked, this, [this]() {
    if (!canvas_ || current_block_id_ == 0) return;
    const QColor init =
        blk_fg_argb_ != 0 ? QColor::fromRgba(static_cast<QRgb>(blk_fg_argb_))
                          : QColor(0, 0, 0);
    const QColor chosen = QColorDialog::getColor(init, this, QStringLiteral("选择前景颜色"));
    if (chosen.isValid()) {
      blk_fg_argb_ = static_cast<std::uint32_t>(chosen.rgba());
      CommitBlockEdit(blk_fg_btn_);
      RefreshColorButton(blk_fg_btn_, blk_fg_argb_, QStringLiteral("前景默认"));
    }
  });
  connect(blk_fill_btn_, &QPushButton::clicked, this, [this]() {
    if (!canvas_ || current_block_id_ == 0) return;
    const QColor init = blk_fill_argb_ != 0
                            ? QColor::fromRgba(static_cast<QRgb>(blk_fill_argb_))
                            : QColor(255, 255, 255);
    const QColor chosen =
        QColorDialog::getColor(init, this, QStringLiteral("选择填充颜色"));
    if (chosen.isValid()) {
      blk_fill_argb_ = static_cast<std::uint32_t>(chosen.rgba());
      CommitBlockEdit(blk_fill_btn_);
      RefreshColorButton(blk_fill_btn_, blk_fill_argb_, QStringLiteral("填充默认"));
    }
  });
  connect(blk_reset_color_btn_, &QPushButton::clicked, this, [this]() {
    blk_fg_argb_ = 0;
    blk_fill_argb_ = 0;
    CommitBlockEdit(blk_reset_color_btn_);
    RefreshColorButton(blk_fg_btn_, 0, QStringLiteral("前景默认"));
    RefreshColorButton(blk_fill_btn_, 0, QStringLiteral("填充默认"));
  });

  for (QComboBox* cb : {blk_name_place_combo_, blk_name_vis_combo_,
                        blk_sample_combo_, blk_domain_combo_,
                        blk_sec_domain_combo_, blk_port_label_mode_combo_}) {
    connect(cb, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            [this, cb](int) { CommitBlockEdit(cb); });
  }
  for (QCheckBox* ck :
       {blk_comment_out_check_, blk_comment_thru_check_, blk_preview_check_}) {
    connect(ck, &QCheckBox::toggled, this,
            [this, ck](bool) { CommitBlockEdit(ck); });
  }
  for (QSpinBox* sp : {left_spin_, right_spin_, top_spin_, bottom_spin_}) {
    connect(sp, QOverload<int>::of(&QSpinBox::valueChanged), this, [this](int) {
      if (!syncing_ && canvas_ && current_block_id_ != 0) {
        if (canvas_->is_canvas_locked()) {
          SyncFromCanvas(canvas_);
          return;
        }
        canvas_->SetSelectedBlockPorts(left_spin_->value(), right_spin_->value(),
                                       top_spin_->value(), bottom_spin_->value());
      }
    });
  }
  connect(obs_btn, &QPushButton::clicked, this, [this]() {
    if (canvas_) {
      if (canvas_->is_canvas_locked()) {
        SyncFromCanvas(canvas_);
        return;
      }
      canvas_->SetSelectedBlockPorts(0, 0, 0, 0);
      SyncFromCanvas(canvas_);
    }
  });
  connect(clr_btn, &QPushButton::clicked, this, [this]() {
    if (canvas_ && current_block_id_ != 0) {
      canvas_->ClearBlockWires(current_block_id_);
    }
  });
  connect(fit_btn, &QPushButton::clicked, this, [this]() {
    if (canvas_) canvas_->FitSelectedBlocksToContent();
  });
  connect(del_btn, &QPushButton::clicked, this, [this]() {
    if (canvas_) canvas_->DeleteSelection();
  });
}

void PropertyInspectorWidget::BuildSignalPage(QWidget* page) {
  auto* v = new QVBoxLayout(page);
  v->setContentsMargins(8, 8, 8, 8);
  v->setSpacing(6);

  sig_header_label_ = new QLabel(QStringLiteral("Signal"), page);
  sig_header_label_->setStyleSheet(
      QStringLiteral("font-weight: 700; font-size: 13px; color: #0f172a; padding: 2px;"));
  v->addWidget(sig_header_label_);

  auto* sig_grp = MakeInspectorGroup(QStringLiteral("信号语义与采样属性"), page);
  auto* sf = new QFormLayout(sig_grp);
  sig_name_edit_ = new QLineEdit(sig_grp);
  sig_vis_name_check_ = new QCheckBox(QStringLiteral("在信号线上显示名称"), sig_grp);

  sig_type_combo_ = new QComboBox(sig_grp);
  sig_type_combo_->addItem(QStringLiteral("Scalar"),
                           static_cast<int>(SignalType::kScalar));
  sig_type_combo_->addItem(QStringLiteral("Wide (Nonscalar)"),
                           static_cast<int>(SignalType::kWide));
  sig_type_combo_->addItem(QStringLiteral("Control (Dashed)"),
                           static_cast<int>(SignalType::kControl));
  sig_type_combo_->addItem(QStringLiteral("Variable Size"),
                           static_cast<int>(SignalType::kVariableSize));
  sig_type_combo_->addItem(QStringLiteral("Virtual Bus"),
                           static_cast<int>(SignalType::kVirtualBus));
  sig_type_combo_->addItem(QStringLiteral("Nonvirtual Bus"),
                           static_cast<int>(SignalType::kNonvirtualBus));
  sig_type_combo_->addItem(QStringLiteral("Array of Buses"),
                           static_cast<int>(SignalType::kArrayBus));
  sig_type_combo_->addItem(QStringLiteral("Physical Connection"),
                           static_cast<int>(SignalType::kPhysical));

  sig_domain_combo_ = new QComboBox(sig_grp);
  PopulateDomainItems(sig_domain_combo_);
  sig_sample_combo_ = new QComboBox(sig_grp);
  PopulateSampleTimeItems(sig_sample_combo_);

  sf->addRow(QStringLiteral("信号名:"), sig_name_edit_);
  sf->addRow(sig_vis_name_check_);
  sf->addRow(QStringLiteral("线型类别:"), sig_type_combo_);
  sf->addRow(QStringLiteral("物理域:"), sig_domain_combo_);
  sf->addRow(QStringLiteral("采样率:"), sig_sample_combo_);
  v->addWidget(sig_grp);

  auto* dbg_grp = MakeInspectorGroup(QStringLiteral("记录 / 断点 / 端口值"), page);
  auto* df = new QFormLayout(dbg_grp);
  sig_logged_check_ = new QCheckBox(QStringLiteral("Signal Logging 徽章"), dbg_grp);
  sig_tp_check_ = new QCheckBox(QStringLiteral("Test Point 徽章"), dbg_grp);

  sig_bp_combo_ = new QComboBox(dbg_grp);
  sig_bp_combo_->addItem(QStringLiteral("None"),
                         static_cast<int>(BreakpointState::kNone));
  sig_bp_combo_->addItem(QStringLiteral("Enabled"),
                         static_cast<int>(BreakpointState::kEnabled));
  sig_bp_combo_->addItem(QStringLiteral("Disabled"),
                         static_cast<int>(BreakpointState::kDisabled));
  sig_bp_combo_->addItem(QStringLiteral("Invalid"),
                         static_cast<int>(BreakpointState::kInvalid));

  sig_pv_state_combo_ = new QComboBox(dbg_grp);
  const struct {
    PortValueState st;
    const char* name;
  } kPvStates[] = {
      {PortValueState::kNone, "None (Value Text)"},
      {PortValueState::kNoData, "no data yet"},
      {PortValueState::kGround, "ground"},        {PortValueState::kAction, "action"},
      {PortValueState::kFunctionCall, "fcn-call"}, {PortValueState::kNotADataSignal, "not a data signal"},
      {PortValueState::kMatrix, "[m×n] Matrix"}, {PortValueState::kEllipsis, "..."},
      {PortValueState::kClickToAddSignals, "click to add signals"}, {PortValueState::kEmpty, "(empty)"},
      {PortValueState::kInaccessible, "inaccessible"}, {PortValueState::kNotUsed, "not used"},
      {PortValueState::kRemoved, "removed"},      {PortValueState::kOptimized, "optimized"},
      {PortValueState::kUnavailable, "unavailable"},
  };
  for (const auto& s : kPvStates) {
    sig_pv_state_combo_->addItem(QString::fromUtf8(s.name),
                                 static_cast<int>(s.st));
  }
  sig_pv_text_edit_ = new QLineEdit(dbg_grp);
  sig_pv_show_check_ = new QCheckBox(QStringLiteral("显示 Port Value 气泡"), dbg_grp);

  df->addRow(sig_logged_check_);
  df->addRow(sig_tp_check_);
  df->addRow(QStringLiteral("断点:"), sig_bp_combo_);
  df->addRow(QStringLiteral("端口值态:"), sig_pv_state_combo_);
  df->addRow(QStringLiteral("数值文本:"), sig_pv_text_edit_);
  df->addRow(sig_pv_show_check_);
  v->addWidget(dbg_grp);

  auto* del_sig_btn = new QPushButton(QStringLiteral("删除选中连线 (Del)"), page);
  v->addWidget(del_sig_btn);
  v->addStretch(1);

  for (auto* edit : {sig_name_edit_, sig_pv_text_edit_}) {
    connect(edit, &QLineEdit::editingFinished, this,
            [this, edit] { CommitText(edit); });
  }
  for (QComboBox* cb : {sig_type_combo_, sig_domain_combo_, sig_sample_combo_,
                        sig_bp_combo_, sig_pv_state_combo_}) {
    connect(cb, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            [this, cb](int) { CommitSignalEdit(cb); });
  }
  for (QCheckBox* ck : {sig_vis_name_check_, sig_logged_check_, sig_tp_check_,
                        sig_pv_show_check_}) {
    connect(ck, &QCheckBox::toggled, this,
            [this, ck](bool) { CommitSignalEdit(ck); });
  }
  connect(del_sig_btn, &QPushButton::clicked, this, [this]() {
    if (canvas_) canvas_->DeleteSelection();
  });
}

void PropertyInspectorWidget::BuildMultiPage(QWidget* page) {
  auto* v = new QVBoxLayout(page);
  v->setContentsMargins(8, 8, 8, 8);
  v->setSpacing(6);

  multi_header_label_ = new QLabel(QStringLiteral("多选"), page);
  multi_header_label_->setStyleSheet(
      QStringLiteral("font-weight: 700; font-size: 13px; color: #0f172a; padding: 2px;"));
  v->addWidget(multi_header_label_);

  auto* align_grp = MakeInspectorGroup(QStringLiteral("对齐 / 分布 / 尺寸"), page);
  auto* ag = new QGridLayout(align_grp);
  struct BtnSpec {
    const char* label;
    int r;
    int c;
    int align_val;
  };
  const BtnSpec specs[] = {
      {"左对齐", 0, 0, 0}, {"居中", 0, 1, 1}, {"右对齐", 0, 2, 2},
      {"顶对齐", 1, 0, 3}, {"垂直居中", 1, 1, 4}, {"底对齐", 1, 2, 5},
  };
  for (const BtnSpec& s : specs) {
    auto* b = new QPushButton(QString::fromUtf8(s.label), align_grp);
    connect(b, &QPushButton::clicked, this, [this, val = s.align_val]() {
      if (canvas_) canvas_->AlignSelection(val);
    });
    ag->addWidget(b, s.r, s.c);
  }
  auto* dist_h = new QPushButton(QStringLiteral("水平等距"), align_grp);
  auto* dist_v = new QPushButton(QStringLiteral("垂直等距"), align_grp);
  auto* match_w = new QPushButton(QStringLiteral("同宽"), align_grp);
  auto* match_h = new QPushButton(QStringLiteral("同高"), align_grp);
  ag->addWidget(dist_h, 2, 0);
  ag->addWidget(dist_v, 2, 1);
  ag->addWidget(match_w, 3, 0);
  ag->addWidget(match_h, 3, 1);
  connect(dist_h, &QPushButton::clicked, this, [this]() {
    if (canvas_) canvas_->DistributeSelection(true);
  });
  connect(dist_v, &QPushButton::clicked, this, [this]() {
    if (canvas_) canvas_->DistributeSelection(false);
  });
  connect(match_w, &QPushButton::clicked, this, [this]() {
    if (canvas_) canvas_->MatchSizeSelection(true, false);
  });
  connect(match_h, &QPushButton::clicked, this, [this]() {
    if (canvas_) canvas_->MatchSizeSelection(false, true);
  });
  v->addWidget(align_grp);

  auto* act_grp = MakeInspectorGroup(QStringLiteral("组建模与整理"), page);
  auto* av = new QVBoxLayout(act_grp);
  auto* sub_btn = new QPushButton(QStringLiteral("创建子系统 (Ctrl+G)"), act_grp);
  auto* area_btn = new QPushButton(QStringLiteral("创建 Area 容器"), act_grp);
  auto* route_btn = new QPushButton(QStringLiteral("整理选中连线"), act_grp);
  auto* del_btn = new QPushButton(QStringLiteral("删除选中项 (Del)"), act_grp);
  connect(sub_btn, &QPushButton::clicked, this, [this]() {
    if (canvas_) canvas_->CreateSubsystemFromSelection();
  });
  connect(area_btn, &QPushButton::clicked, this, [this]() {
    if (canvas_) canvas_->CreateAreaFromSelection();
  });
  connect(route_btn, &QPushButton::clicked, this, [this]() {
    if (canvas_) (void)canvas_->AutoRouteSelection();
  });
  connect(del_btn, &QPushButton::clicked, this, [this]() {
    if (canvas_) canvas_->DeleteSelection();
  });
  av->addWidget(sub_btn);
  av->addWidget(area_btn);
  av->addWidget(route_btn);
  av->addWidget(del_btn);
  v->addWidget(act_grp);
  v->addStretch(1);
}

void PropertyInspectorWidget::RefreshColorButton(QPushButton* btn,
                                                   std::uint32_t argb,
                                                   const QString& empty_label) {
  if (!btn) return;
  if (argb == 0) {
    if (btn->text() != empty_label) {
      btn->setText(empty_label);
    }
    if (!btn->styleSheet().isEmpty()) {
      btn->setStyleSheet(QString{});
    }
    return;
  }
  const QColor c = QColor::fromRgba(static_cast<QRgb>(argb));
  const QString txt_col = c.lightness() < 128 ? QStringLiteral("#ffffff")
                                              : QStringLiteral("#0f172a");
  const QString next_text = c.name().toUpper();
  const QString next_style =
      QString("background: %1; color: %2; font-weight: 600;").arg(c.name(), txt_col);
  if (btn->text() != next_text) {
    btn->setText(next_text);
  }
  if (btn->styleSheet() != next_style) {
    btn->setStyleSheet(next_style);
  }
}

void PropertyInspectorWidget::UpdateParamEvalBadge(const QString& text) {
  if (!blk_eval_label_) return;
  const QString trimmed = text.trimmed();
  if (trimmed.isEmpty()) {
    if (blk_eval_label_->text() != QStringLiteral("-")) {
      blk_eval_label_->setText(QStringLiteral("-"));
    }
    return;
  }
  auto eval = canvas_ ? canvas_->symbol_evaluator() : nullptr;
  if (!eval) {
    if (blk_eval_label_->text() != QStringLiteral("-")) {
      blk_eval_label_->setText(QStringLiteral("-"));
    }
    return;
  }
  const auto res = eval->Evaluate(trimmed.toStdString());
  const QString ok_style = QStringLiteral("color: #0369a1; font-size: 11px;");
  const QString err_style = QStringLiteral("color: #64748b; font-size: 11px;");
  if (res.ok) {
    if (blk_eval_label_->styleSheet() != ok_style) {
      blk_eval_label_->setStyleSheet(ok_style);
    }
    blk_eval_label_->setText(
        QString("= %1").arg(QString::fromStdString(res.display_text)));
  } else {
    if (blk_eval_label_->styleSheet() != err_style) {
      blk_eval_label_->setStyleSheet(err_style);
    }
    blk_eval_label_->setText(QString::fromStdString(res.error));
  }
}

void PropertyInspectorWidget::SyncRouteMode(CanvasWidget::RouteMode mode) {
  if (!ov_route_mode_combo_) return;
  const int idx = ov_route_mode_combo_->findData(static_cast<int>(mode));
  if (idx >= 0 && ov_route_mode_combo_->currentIndex() != idx) {
    const QSignalBlocker blocker(ov_route_mode_combo_);
    ov_route_mode_combo_->setCurrentIndex(idx);
  }
}

void PropertyInspectorWidget::SyncFromCanvas(CanvasWidget* canvas) {
  // The inspector is outside the tab stack. A tab click can change the
  // inspected document before the line edit loses focus. Commit against the
  // old document while its binding and displayed text are still intact.
  if (canvas_) {
    if (canvas_ != canvas) {
      if (current_page_id_ == canvas_->current_page_id()) {
        CommitFocusedText(canvas_);
      }
    } else if (current_page_id_ == canvas_->current_page_id()) {
      localroute::Id next_bid = 0;
      localroute::Id next_cid = 0;
      if (!canvas_->GetSingleSelectedBlockId(&next_bid)) {
        canvas_->GetSingleSelectedConnId(&next_cid);
      }
      if (next_bid != current_block_id_ || next_cid != current_conn_id_) {
        CommitFocusedText(canvas_);
      }
    }
  }
  const bool same_page = canvas && canvas_ == canvas &&
                         current_page_id_ == canvas->current_page_id();
  canvas_ = canvas;
  if (!canvas_ || !stack_) return;
  current_page_id_ = canvas_->current_page_id();
  const QSignalBlocker b_guard(this);
  syncing_ = true;
  const bool locked = canvas_->is_canvas_locked();
  for (int idx = 1; idx <= 3; ++idx) {
    if (QWidget* w = stack_->widget(idx)) {
      w->setEnabled(!locked);
    }
  }

  // A selection refresh for the same target must not erase an active edit.
  const auto sync_text = [&](QLineEdit* edit, const QString& value,
                             bool same_target) {
    if (!locked && same_page && same_target && edit->hasFocus() &&
        edit->text() != displayed_text_.value(edit)) {
      return;
    }
    edit->setText(value);
    displayed_text_[edit] = edit->text();
  };
  localroute::Id bid = 0;
  localroute::Id cid = 0;
  if (canvas_->GetSingleSelectedBlockId(&bid)) {
    const bool same_block = current_block_id_ == bid;
    current_block_id_ = bid;
    current_conn_id_ = 0;
    stack_->setCurrentIndex(1);

    const CanvasBlockState* vis = canvas_->canvas_model().FindBlock(bid);
    blk_header_label_->setText(QString("模块 Block #%1").arg(bid));
    sync_text(blk_name_edit_,
              vis ? QString::fromUtf8(vis->name.c_str())
                  : QString("Block%1").arg(bid),
              same_block);
    const QString param =
        vis ? QString::fromUtf8(vis->main_parameter.c_str()) : QString{};
    sync_text(blk_param_edit_, param, same_block);
    UpdateParamEvalBadge(blk_param_edit_->text());

    blk_fg_argb_ = vis ? vis->foreground_color : 0;
    blk_fill_argb_ = vis ? vis->fill_color : 0;
    RefreshColorButton(blk_fg_btn_, blk_fg_argb_, QStringLiteral("前景默认"));
    RefreshColorButton(blk_fill_btn_, blk_fill_argb_, QStringLiteral("填充默认"));

    auto set_combo_data = [](QComboBox* cb, const QVariant& val) {
      const QSignalBlocker blk(cb);
      const int idx = cb->findData(val);
      cb->setCurrentIndex(idx >= 0 ? idx : 0);
    };
    set_combo_data(blk_name_place_combo_,
                   static_cast<int>(vis ? vis->name_placement
                                        : NamePlacement::kBelow));
    const int vis_mode =
        (vis && vis->force_show_name) ? 1
                                      : ((vis && vis->force_hide_name) ? 2 : 0);
    set_combo_data(blk_name_vis_combo_, vis_mode);
    {
      const QSignalBlocker ck1(blk_comment_out_check_);
      const QSignalBlocker ck2(blk_comment_thru_check_);
      const QSignalBlocker ck3(blk_preview_check_);
      blk_comment_out_check_->setChecked(vis && vis->commented_out);
      blk_comment_thru_check_->setChecked(vis && vis->commented_through);
      blk_preview_check_->setChecked(!vis || vis->content_preview_enabled);
    }
    set_combo_data(blk_sample_combo_,
                   vis ? QString::fromUtf8(vis->sample_time.c_str())
                       : QString{});
    set_combo_data(blk_domain_combo_,
                   static_cast<int>(vis ? vis->domain : PhysicalDomain::kNone));
    set_combo_data(blk_sec_domain_combo_,
                   static_cast<int>(vis ? vis->secondary_domain
                                        : PhysicalDomain::kNone));
    set_combo_data(blk_port_label_mode_combo_,
                   static_cast<int>(vis ? vis->port_label_mode
                                        : PortLabelMode::kFromPortIcon));
    const bool is_sub = vis && (vis->shape == BlockShape::kSubsystem ||
                                vis->shape == BlockShape::kModelReference);
    blk_port_label_mode_combo_->setEnabled(!locked && is_sub);
    blk_preview_check_->setEnabled(!locked && is_sub);

    int l = 0, r = 0, t = 0, b = 0;
    canvas_->GetSelectedBlockPorts(&bid, &l, &r, &t, &b);
    for (auto [sp, val] :
         std::array<std::pair<QSpinBox*, int>, 4>{{{left_spin_, l},
                                                   {right_spin_, r},
                                                   {top_spin_, t},
                                                   {bottom_spin_, b}}}) {
      const QSignalBlocker sb(sp);
      sp->setValue(val);
    }
  } else if (canvas_->GetSingleSelectedConnId(&cid)) {
    const bool same_signal = current_conn_id_ == cid;
    current_block_id_ = 0;
    current_conn_id_ = cid;
    stack_->setCurrentIndex(2);

    const CanvasSignalState* sig = canvas_->canvas_model().FindSignal(cid);
    sig_header_label_->setText(QString("信号 Signal #%1").arg(cid));
    sync_text(sig_name_edit_,
              sig ? QString::fromUtf8(sig->name.c_str()) : QString{},
              same_signal);
    sync_text(sig_pv_text_edit_,
              sig ? QString::fromUtf8(sig->value_text.c_str()) : QString{},
              same_signal);
    {
      const QSignalBlocker ck1(sig_vis_name_check_);
      const QSignalBlocker ck2(sig_logged_check_);
      const QSignalBlocker ck3(sig_tp_check_);
      const QSignalBlocker ck4(sig_pv_show_check_);
      sig_vis_name_check_->setChecked(sig && sig->visible_name);
      sig_logged_check_->setChecked(sig && sig->logged);
      sig_tp_check_->setChecked(sig && sig->test_point);
      sig_pv_show_check_->setChecked(sig && sig->simulation_value_visible);
    }
    auto set_combo_data = [](QComboBox* cb, const QVariant& val) {
      const QSignalBlocker blk(cb);
      const int idx = cb->findData(val);
      cb->setCurrentIndex(idx >= 0 ? idx : 0);
    };
    set_combo_data(sig_type_combo_,
                   static_cast<int>(sig ? sig->type : SignalType::kScalar));
    set_combo_data(sig_domain_combo_,
                   static_cast<int>(sig ? sig->domain : PhysicalDomain::kNone));
    set_combo_data(sig_sample_combo_,
                   sig ? QString::fromUtf8(sig->sample_time.c_str())
                       : QString{});
    set_combo_data(sig_bp_combo_,
                   static_cast<int>(sig ? sig->breakpoint
                                        : BreakpointState::kNone));
    set_combo_data(sig_pv_state_combo_,
                   static_cast<int>(sig ? sig->value_state
                                        : PortValueState::kNone));
  } else if (canvas_->selected_block_count() > 1 ||
             canvas_->selected_conn_count() > 1) {
    current_block_id_ = 0;
    current_conn_id_ = 0;
    stack_->setCurrentIndex(3);
    if (canvas_->selected_block_count() > 1) {
      multi_header_label_->setText(
          QString("已选中 %1 个模块").arg(canvas_->selected_block_count()));
    } else {
      multi_header_label_->setText(
          QString("已选中 %1 条信号线").arg(canvas_->selected_conn_count()));
    }
  } else {
    current_block_id_ = 0;
    current_conn_id_ = 0;
    stack_->setCurrentIndex(0);
    ov_page_label_->setText(
        QString::fromUtf8(canvas_->current_page_name().c_str()));
    ov_stats_label_->setText(QString("%1 模块 / %2 连线")
                                 .arg(canvas_->block_count())
                                 .arg(canvas_->conn_count()));
    {
      const QSignalBlocker b1(ov_route_mode_combo_);
      ov_route_mode_combo_->setCurrentIndex(
          ov_route_mode_combo_->findData(static_cast<int>(canvas_->route_mode())));
      const QSignalBlocker b2(ov_nudging_check_);
      ov_nudging_check_->setChecked(canvas_->enable_channel_nudging());
      const QSignalBlocker b3(ov_cross_style_combo_);
      ov_cross_style_combo_->setCurrentIndex(ov_cross_style_combo_->findData(
          static_cast<int>(canvas_->cross_style())));
      const QSignalBlocker b5(ov_modern_theme_check_);
      ov_modern_theme_check_->setChecked(canvas_->modern_theme_enabled());
      const QSignalBlocker b6(ov_sig_dims_check_);
      ov_sig_dims_check_->setChecked(canvas_->show_signal_dimensions());
      const QSignalBlocker b7(ov_hide_auto_names_check_);
      ov_hide_auto_names_check_->setChecked(
          canvas_->hide_automatic_block_names());
    }
  }
  syncing_ = false;
}

void PropertyInspectorWidget::CommitFocusedText(CanvasWidget* canvas) {
  if (canvas_ != canvas) return;
  for (auto* edit :
       {blk_name_edit_, blk_param_edit_, sig_name_edit_, sig_pv_text_edit_}) {
    if (edit->hasFocus()) {
      CommitText(edit);
      return;
    }
  }
}

void PropertyInspectorWidget::CommitText(QLineEdit* edit) {
  // Compare against what was displayed, not a model that may have changed
  // during editing. A save and its subsequent focus loss are a single commit.
  if (syncing_ || !canvas_ || edit->text() == displayed_text_.value(edit)) {
    return;
  }
  displayed_text_[edit] = edit->text();
  if (edit == blk_name_edit_ || edit == blk_param_edit_) {
    CommitBlockEdit(edit);
  } else {
    CommitSignalEdit(edit);
  }
}

void PropertyInspectorWidget::CommitBlockEdit(QWidget* field) {
  if (syncing_ || !canvas_ || current_block_id_ == 0) return;
  if (canvas_->is_canvas_locked()) {
    SyncFromCanvas(canvas_);
    return;
  }
  const auto* existing = canvas_->canvas_model().FindBlock(current_block_id_);
  if (!existing) return;
  CanvasBlockState updated = *existing;
  if (field == blk_name_edit_) {
    updated.name = blk_name_edit_->text().toStdString();
    if (updated.name == existing->name) return;
    updated.manually_renamed = true;
    updated.generated_name = false;
  } else if (field == blk_param_edit_) {
    updated.SetMainParameter(blk_param_edit_->text().toStdString());
  } else if (field == blk_fg_btn_) {
    updated.foreground_color = blk_fg_argb_;
  } else if (field == blk_fill_btn_) {
    updated.fill_color = blk_fill_argb_;
  } else if (field == blk_reset_color_btn_) {
    updated.foreground_color = updated.fill_color = 0;
  } else if (field == blk_name_place_combo_) {
    updated.name_placement = static_cast<NamePlacement>(
        blk_name_place_combo_->currentData().toInt());
  } else if (field == blk_name_vis_combo_) {
    const int mode = blk_name_vis_combo_->currentData().toInt();
    updated.force_show_name = mode == 1;
    updated.force_hide_name = mode == 2;
  } else if (field == blk_comment_out_check_) {
    updated.commented_out = blk_comment_out_check_->isChecked();
    if (updated.commented_out) updated.commented_through = false;
  } else if (field == blk_comment_thru_check_) {
    const bool checked = blk_comment_thru_check_->isChecked();
    if (checked) {
      localroute::Id port_bid = 0;
      int l = 0, r = 0, t = 0, b = 0;
      if (!canvas_->GetSelectedBlockPorts(&port_bid, &l, &r, &t, &b) ||
          port_bid != current_block_id_ || (l + t) == 0 || (l + t) != (r + b)) {
        SyncFromCanvas(canvas_);
        return;
      }
      updated.commented_out = false;
    }
    updated.commented_through = checked;
  } else if (field == blk_sample_combo_) {
    updated.sample_time =
        blk_sample_combo_->currentData().toString().toStdString();
  } else if (field == blk_domain_combo_) {
    updated.domain =
        static_cast<PhysicalDomain>(blk_domain_combo_->currentData().toInt());
  } else if (field == blk_sec_domain_combo_) {
    updated.secondary_domain = static_cast<PhysicalDomain>(
        blk_sec_domain_combo_->currentData().toInt());
  } else if (field == blk_port_label_mode_combo_) {
    updated.port_label_mode = static_cast<PortLabelMode>(
        blk_port_label_mode_combo_->currentData().toInt());
  } else if (field == blk_preview_check_) {
    updated.content_preview_enabled = blk_preview_check_->isChecked();
  }
  canvas_->UpdateBlockVisualFromInspector(current_block_id_, updated);
}

void PropertyInspectorWidget::CommitSignalEdit(QWidget* field) {
  if (syncing_ || !canvas_ || current_conn_id_ == 0) return;
  if (canvas_->is_canvas_locked()) {
    SyncFromCanvas(canvas_);
    return;
  }
  const auto* existing = canvas_->canvas_model().FindSignal(current_conn_id_);
  if (!existing) return;
  CanvasSignalState updated = *existing;
  if (field == sig_name_edit_) {
    updated.name = sig_name_edit_->text().toStdString();
  } else if (field == sig_vis_name_check_) {
    updated.visible_name = sig_vis_name_check_->isChecked();
  } else if (field == sig_type_combo_) {
    updated.type =
        static_cast<SignalType>(sig_type_combo_->currentData().toInt());
  } else if (field == sig_domain_combo_) {
    updated.domain =
        static_cast<PhysicalDomain>(sig_domain_combo_->currentData().toInt());
  } else if (field == sig_sample_combo_) {
    updated.sample_time =
        sig_sample_combo_->currentData().toString().toStdString();
  } else if (field == sig_logged_check_) {
    updated.logged = sig_logged_check_->isChecked();
  } else if (field == sig_tp_check_) {
    updated.test_point = sig_tp_check_->isChecked();
  } else if (field == sig_bp_combo_) {
    updated.breakpoint =
        static_cast<BreakpointState>(sig_bp_combo_->currentData().toInt());
  } else if (field == sig_pv_state_combo_) {
    updated.value_state =
        static_cast<PortValueState>(sig_pv_state_combo_->currentData().toInt());
  } else if (field == sig_pv_text_edit_) {
    updated.value_text = sig_pv_text_edit_->text().toStdString();
  } else if (field == sig_pv_show_check_) {
    updated.simulation_value_visible = sig_pv_show_check_->isChecked();
  }
  canvas_->UpdateSignalVisualFromInspector(current_conn_id_, updated);
}
