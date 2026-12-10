// Inline text/parameter editing, symbol evaluation, and quick-insert trigger.
// Manages editor focus filtering and commit/cancel transitions on CanvasWidget.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <QFocusEvent>
#include <QFontMetricsF>
#include <QFrame>
#include <QHBoxLayout>
#include <QInputDialog>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QPlainTextEdit>
#include <QPointer>
#include <QToolButton>
#include <QWidget>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>

#include "canvas_widget.h"

namespace {

QString FromUtf8(const std::string& text) {
  return QString::fromUtf8(text.data(), static_cast<int>(text.size()));
}

std::string ToUtf8(const QString& text) {
  const QByteArray utf8 = text.toUtf8();
  return std::string(utf8.constData(), static_cast<std::size_t>(utf8.size()));
}

bool LooksLikeNonLiteralExpr(const std::string& trimmed,
                             const std::string& display) {
  if (trimmed.empty()) return false;
  if (trimmed != display) return true;
  for (unsigned char ch : trimmed) {
    if (std::isalpha(ch) || ch == '_' || ch == '+' || ch == '-' ||
        ch == '*' || ch == '/' || ch == '^' || ch == '(' || ch == ')') {
      return true;
    }
  }
  return false;
}

const char* kCleanLineEditStyle =
    "QLineEdit { background: #ffffff; color: #202124; border: "
    "1.5px solid #0072bd; border-radius: 3px; padding: 2px 6px; }";
const char* kDirtyLineEditStyle =
    "QLineEdit { background: #fffbe6; color: #202124; border: "
    "1.5px solid #d97706; border-radius: 3px; padding: 2px 6px; }";

}  // namespace

void CanvasWidget::SetSymbolEvaluator(
    std::shared_ptr<canvas::core::ISymbolEvaluator> eval) {
  symbol_evaluator_ = eval
                          ? std::move(eval)
                          : std::make_shared<canvas::core::DefaultSymbolEvaluator>();
}

void CanvasWidget::SetWorkspaceVariable(const std::string& name, double value) {
  if (auto* def = dynamic_cast<canvas::core::DefaultSymbolEvaluator*>(
          symbol_evaluator_.get())) {
    def->SetVariable(name, value);
  }
}

void CanvasWidget::BeginInlineEdit(EditPayload::TextTarget target,
                                   localroute::Id object_id,
                                   const QPointF& screen_position,
                                   const std::string& current_text,
                                   bool multiline) {
  if (GuardCanvasLocked()) return;
  CancelInlineEdit();
  inline_edit_target_ = target;
  inline_edit_object_id_ = object_id;
  inline_edit_original_text_ = current_text;
  inline_edit_multiline_ = multiline;
  if (multiline) {
    inline_text_edit_ = new QPlainTextEdit(this);
    inline_text_edit_->setPlainText(FromUtf8(current_text));
    inline_text_edit_->setStyleSheet(
        "QPlainTextEdit { background: #fffef0; color: #202124; border: "
        "1.5px solid #0072bd; border-radius: 3px; padding: 4px; }");
    const int x = std::clamp(static_cast<int>(screen_position.x()), 8,
                             std::max(8, width() - 268));
    const int y = std::clamp(static_cast<int>(screen_position.y()), 8,
                             std::max(8, height() - 108));
    inline_text_edit_->setGeometry(x, y, 256, 96);
    inline_text_edit_->installEventFilter(this);
    inline_text_edit_->show();
    inline_text_edit_->raise();
    inline_text_edit_->setFocus(Qt::OtherFocusReason);
    inline_text_edit_->selectAll();

    if (target == EditPayload::TextTarget::kAnnotationText) {
      inline_annot_rich_ = false;
      inline_annot_tex_ = false;
      inline_annot_link_.clear();
      for (const CanvasAnnotation& ann : canvas_model_.annotations()) {
        if (ann.id == object_id) {
          inline_annot_rich_ = ann.rich_text_html;
          inline_annot_tex_ = ann.tex_enabled;
          inline_annot_link_ = FromUtf8(ann.link_url);
          break;
        }
      }
      inline_annot_toolbar_ = new QFrame(this);
      inline_annot_toolbar_->setObjectName(QStringLiteral("InlineAnnotToolbar"));
      inline_annot_toolbar_->setStyleSheet(
          "QFrame#InlineAnnotToolbar { background: #ffffff; border: 1px solid "
          "#94a3b8; border-radius: 4px; }"
          "QToolButton { border: none; border-radius: 3px; padding: 2px 6px; "
          "font-size: 11px; color: #1e293b; }"
          "QToolButton:checked { background: #e0f2fe; color: #0369a1; "
          "font-weight: 700; }");
      auto* hbox = new QHBoxLayout(inline_annot_toolbar_);
      hbox->setContentsMargins(4, 2, 4, 2);
      hbox->setSpacing(2);
      auto* bold_btn = new QToolButton(inline_annot_toolbar_);
      bold_btn->setText(QStringLiteral("B"));
      auto* italic_btn = new QToolButton(inline_annot_toolbar_);
      italic_btn->setText(QStringLiteral("I"));
      auto* tex_btn = new QToolButton(inline_annot_toolbar_);
      tex_btn->setText(QStringLiteral("TeX"));
      tex_btn->setCheckable(true);
      tex_btn->setChecked(inline_annot_tex_);
      auto* link_btn = new QToolButton(inline_annot_toolbar_);
      link_btn->setText(QStringLiteral("Link"));
      link_btn->setCheckable(true);
      link_btn->setChecked(!inline_annot_link_.isEmpty());
      for (QToolButton* b : {bold_btn, italic_btn, tex_btn, link_btn}) {
        b->setFocusPolicy(Qt::NoFocus);
        hbox->addWidget(b);
      }
      connect(bold_btn, &QToolButton::clicked, this, [this]() {
        if (!inline_text_edit_) return;
        inline_annot_rich_ = true;
        inline_text_edit_->setPlainText(
            QString("<b>%1</b>").arg(inline_text_edit_->toPlainText()));
      });
      connect(italic_btn, &QToolButton::clicked, this, [this]() {
        if (!inline_text_edit_) return;
        inline_annot_rich_ = true;
        inline_text_edit_->setPlainText(
            QString("<i>%1</i>").arg(inline_text_edit_->toPlainText()));
      });
      connect(tex_btn, &QToolButton::toggled, this,
              [this](bool on) { inline_annot_tex_ = on; });
      QPointer<QToolButton> safe_link_btn(link_btn);
      QPointer<CanvasWidget> safe_self(this);
      connect(link_btn, &QToolButton::clicked, this,
              [this, safe_self, safe_link_btn]() {
                inline_link_dialog_open_ = true;
                bool ok = false;
                const QString url = QInputDialog::getText(
                    this, QStringLiteral("Annotation Link"),
                    QStringLiteral("Target URL:"), QLineEdit::Normal,
                    inline_annot_link_, &ok);
                if (!safe_self) {
                  return;
                }
                inline_link_dialog_open_ = false;
                if (ok) {
                  inline_annot_link_ = url.trimmed();
                }
                if (safe_link_btn) {
                  safe_link_btn->setChecked(!inline_annot_link_.isEmpty());
                }
                if (inline_text_edit_) {
                  inline_text_edit_->setFocus(Qt::OtherFocusReason);
                }
              });
      inline_annot_toolbar_->adjustSize();
      inline_annot_toolbar_->move(
          x, std::max(8, y - inline_annot_toolbar_->height() - 4));
      inline_annot_toolbar_->show();
      inline_annot_toolbar_->raise();
    }
  } else {
    inline_line_edit_ = new QLineEdit(this);
    inline_line_edit_->setObjectName(QStringLiteral("InlineLineEditor"));
    inline_line_edit_->setText(FromUtf8(current_text));
    inline_line_edit_->setStyleSheet(QString::fromLatin1(kCleanLineEditStyle));
    const int x = std::clamp(static_cast<int>(screen_position.x()) - 90, 8,
                             std::max(8, width() - 224));
    const int y = std::clamp(static_cast<int>(screen_position.y()), 8,
                             std::max(8, height() - 32));
    inline_line_edit_->setGeometry(x, y, 210, 26);

    const CanvasBlockState* blk_state =
        (target == EditPayload::TextTarget::kBlockParameter)
            ? canvas_model_.FindBlock(object_id)
            : nullptr;
    const bool enable_eval_preview =
        blk_state != nullptr && blk_state->supports_inline_value &&
        symbol_evaluator_ != nullptr;
    if (enable_eval_preview) {
      inline_eval_preview_ = new QLabel(this);
      inline_eval_preview_->setObjectName(QStringLiteral("InlineEvalPreview"));
      inline_eval_preview_->hide();
    }

    auto sync_edit_feedback = [this, enable_eval_preview](const QString& txt) {
      if (!inline_line_edit_) return;
      const bool dirty = ToUtf8(txt) != inline_edit_original_text_;
      inline_line_edit_->setStyleSheet(
          QString::fromLatin1(dirty ? kDirtyLineEditStyle : kCleanLineEditStyle));
      if (!enable_eval_preview || !inline_eval_preview_ || !symbol_evaluator_) {
        return;
      }
      const QString trimmed_q = txt.trimmed();
      if (trimmed_q.isEmpty()) {
        inline_eval_preview_->hide();
        return;
      }
      const std::string expr = ToUtf8(trimmed_q);
      const canvas::core::EvalResult eval = symbol_evaluator_->Evaluate(expr);
      if (eval.ok) {
        if (!LooksLikeNonLiteralExpr(expr, eval.display_text)) {
          inline_eval_preview_->hide();
          return;
        }
        inline_eval_preview_->setStyleSheet(
            "QLabel { background: #f8fafc; color: #334155; border: 1px solid "
            "#cbd5e1; border-radius: 3px; padding: 2px 6px; font-size: 11px; }");
        inline_eval_preview_->setText(
            QStringLiteral("= ") + FromUtf8(eval.display_text));
      } else {
        inline_eval_preview_->setStyleSheet(
            "QLabel { background: #fef2f2; color: #b91c1c; border: 1px solid "
            "#fca5a5; border-radius: 3px; padding: 2px 6px; font-size: 11px; }");
        inline_eval_preview_->setText(
            QStringLiteral("! ") + FromUtf8(eval.error));
      }
      inline_eval_preview_->adjustSize();
      const QRect er = inline_line_edit_->geometry();
      int px = er.right() + 5;
      if (px + inline_eval_preview_->width() > width() - 8) {
        px = std::max(8, er.left() - inline_eval_preview_->width() - 5);
      }
      const int py = std::clamp(
          er.top() + (er.height() - inline_eval_preview_->height()) / 2, 8,
          std::max(8, height() - inline_eval_preview_->height() - 8));
      inline_eval_preview_->move(px, py);
      inline_eval_preview_->show();
      inline_eval_preview_->raise();
    };

    connect(inline_line_edit_, &QLineEdit::textChanged, this, sync_edit_feedback);
    sync_edit_feedback(inline_line_edit_->text());

    inline_line_edit_->installEventFilter(this);
    inline_line_edit_->show();
    inline_line_edit_->raise();
    inline_line_edit_->setFocus(Qt::OtherFocusReason);
    inline_line_edit_->selectAll();
  }
}

void CanvasWidget::BeginQuickInsert(const QPointF& screen_position,
                                    localroute::Id dangling_id,
                                    int initial_tab,
                                    bool prefer_annotation_first) {
  if (GuardCanvasLocked()) return;
  CancelInlineEdit();
  quick_insert_screen_position_ = screen_position;
  quick_insert_dangling_id_ = dangling_id;

  bool contextual = false;
  bool expects_sink = true;
  if (dangling_id != 0) {
    for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
      if (d.id == dangling_id) {
        contextual = true;
        expects_sink = d.is_output_free_end;
        break;
      }
    }
  }
  if (quick_insert_popup_) {
    quick_insert_popup_->OpenAt(screen_position.toPoint(), rect(), contextual,
                                expects_sink, initial_tab,
                                prefer_annotation_first);
  }
}

bool CanvasWidget::eventFilter(QObject* watched, QEvent* event) {
  const bool is_line = watched == inline_line_edit_;
  const bool is_multiline = watched == inline_text_edit_;
  if (is_line || is_multiline) {
    if (event->type() == QEvent::ShortcutOverride) {
      // Prevent MainWindow/global shortcuts (Ctrl+C/V/Z/Y/Delete/etc.) from
      // stealing keys while inline text editing is active.
      event->accept();
      return true;
    }
    if (event->type() == QEvent::KeyPress) {
      auto* key = static_cast<QKeyEvent*>(event);
      if (key->key() == Qt::Key_Escape) {
        CancelInlineEdit();
        return true;
      }
      if (is_line && inline_port_label_block_id_ != 0 &&
          (key->key() == Qt::Key_Up || key->key() == Qt::Key_Down)) {
        const localroute::Id sub_bid = inline_port_label_block_id_;
        const int cur_idx = inline_port_label_pin_index_;
        const int step = (key->key() == Qt::Key_Down) ? 1 : -1;
        int pin_count = 0;
        if (ActiveView().all_blocks().count(sub_bid)) {
          pin_count =
              static_cast<int>(ActiveView().block(sub_bid).pins.size());
        }
        CommitInlineEdit();
        if (pin_count > 0) {
          const int next_idx = (cur_idx + step + pin_count) % pin_count;
          BeginSubsystemPortLabelEdit(sub_bid, next_idx);
        }
        return true;
      }
      if (is_line &&
          (key->key() == Qt::Key_Return || key->key() == Qt::Key_Enter)) {
        CommitInlineEdit();
        return true;
      }
      if (is_multiline &&
          (key->key() == Qt::Key_Return || key->key() == Qt::Key_Enter) &&
          (key->modifiers() & Qt::ControlModifier)) {
        CommitInlineEdit();
        return true;
      }
      // Let text widget handle all other keys (Space, Delete, M, ?, Arrows,
      // Ctrl+A/C/V/Z/Y) without ever propagating to CanvasWidget.
      return false;
    }
    if (event->type() == QEvent::FocusOut) {
      if (inline_link_dialog_open_) {
        return false;
      }
      const auto* fe = static_cast<const QFocusEvent*>(event);
      if (fe && fe->reason() == Qt::PopupFocusReason) {
        return false;
      }
      if (inline_annot_toolbar_) {
        if (QWidget* fw = QApplication::focusWidget();
            fw && inline_annot_toolbar_->isAncestorOf(fw)) {
          return false;
        }
      }
      CommitInlineEdit();
    }
  }
  return QWidget::eventFilter(watched, event);
}

void CanvasWidget::CommitInlineEdit() {
  if (inline_line_edit_ == nullptr && inline_text_edit_ == nullptr) {
    return;
  }
  const QString input = inline_text_edit_ != nullptr
                            ? inline_text_edit_->toPlainText()
                            : inline_line_edit_->text();
  const EditPayload::TextTarget target = inline_edit_target_;
  const localroute::Id object_id = inline_edit_object_id_;
  const std::string original_text = inline_edit_original_text_;
  inline_edit_target_ = EditPayload::TextTarget::kNone;
  inline_edit_object_id_ = 0;
  inline_edit_multiline_ = false;
  if (inline_line_edit_) {
    inline_line_edit_->removeEventFilter(this);
    inline_line_edit_->hide();
    inline_line_edit_->deleteLater();
    inline_line_edit_ = nullptr;
  }
  if (inline_eval_preview_) {
    inline_eval_preview_->hide();
    inline_eval_preview_->deleteLater();
    inline_eval_preview_ = nullptr;
  }
  if (inline_text_edit_) {
    inline_text_edit_->removeEventFilter(this);
    inline_text_edit_->hide();
    inline_text_edit_->deleteLater();
    inline_text_edit_ = nullptr;
  }
  if (inline_annot_toolbar_) {
    inline_annot_toolbar_->hide();
    inline_annot_toolbar_->deleteLater();
    inline_annot_toolbar_ = nullptr;
  }
  setFocus(Qt::OtherFocusReason);

  if (inline_port_label_block_id_ != 0 && inline_port_label_pin_index_ >= 0 &&
      target == EditPayload::TextTarget::kNone) {
    const localroute::Id sub_bid = inline_port_label_block_id_;
    const int p_idx = inline_port_label_pin_index_;
    inline_port_label_block_id_ = 0;
    inline_port_label_pin_index_ = -1;
    const std::string new_lbl = ToUtf8(input.trimmed());
    if (!new_lbl.empty() && new_lbl != original_text &&
        ActiveView().all_blocks().count(sub_bid)) {
      const auto& pins = ActiveView().block(sub_bid).pins;
      if (p_idx < static_cast<int>(pins.size())) {
        const localroute::Id pin_id = pins[static_cast<std::size_t>(p_idx)].id;
        if (CanvasBlockState* blk = canvas_model_.FindBlock(sub_bid)) {
          EditPayload fcmd;
          fcmd.kind = EditPayload::Kind::kFormatBlocks;
          fcmd.block_visuals.emplace_back(sub_bid, *blk);
          bool updated = false;
          for (PortElementLabel& pl : blk->port_labels) {
            if (pl.pin_id == pin_id) {
              pl.element_name = new_lbl;
              pl.port_name = new_lbl;
              updated = true;
              break;
            }
          }
          if (!updated) {
            blk->port_labels.push_back({pin_id, new_lbl, new_lbl, true});
          }
          fcmd.after_block_visuals.emplace_back(sub_bid, *blk);
          PushEditPayload(std::move(fcmd), QStringLiteral("Edit Port Label"));
          RefreshAfterIncrementalEdit();
        }
      }
    }
    update();
    return;
  }
  inline_port_label_block_id_ = 0;
  inline_port_label_pin_index_ = -1;

  if (target == EditPayload::TextTarget::kAnnotationText) {
    const std::string new_text = ToUtf8(input);
    const std::string new_link = ToUtf8(inline_annot_link_);
    for (const CanvasAnnotation& ann : canvas_model_.annotations()) {
      if (ann.id == object_id) {
        const bool meta_changed = ann.rich_text_html != inline_annot_rich_ ||
                                  ann.tex_enabled != inline_annot_tex_ ||
                                  ann.link_url != new_link;
        if (new_text != original_text || meta_changed) {
          EditPayload acmd;
          acmd.kind = EditPayload::Kind::kModifyAnnotations;
          acmd.before_annotations = canvas_model_.annotations();
          for (CanvasAnnotation& mod : canvas_model_.annotations()) {
            if (mod.id == object_id) {
              mod.text = new_text;
              mod.rich_text_html = inline_annot_rich_;
              mod.tex_enabled = inline_annot_tex_;
              mod.link_url = new_link;
              break;
            }
          }
          acmd.after_annotations = canvas_model_.annotations();
          PushEditPayload(std::move(acmd), QStringLiteral("Edit Annotation"));
          RefreshAfterIncrementalEdit();
        }
        update();
        return;
      }
    }
  }

  EditPayload command;
  command.kind = EditPayload::Kind::kEditText;
  command.text_target = target;
  command.text_object_id = object_id;
  command.old_text = original_text;
  command.new_text = ToUtf8(input);
  if (command.old_text == command.new_text) {
    update();
    return;
  }
  if (target == EditPayload::TextTarget::kBlockName ||
      target == EditPayload::TextTarget::kBlockParameter) {
    if (const CanvasBlockState* prev = canvas_model_.FindBlock(object_id)) {
      command.old_block_visual = *prev;
    }
  }
  ApplyTextEdit(command, true);
  if (target == EditPayload::TextTarget::kBlockName ||
      target == EditPayload::TextTarget::kBlockParameter) {
    if (const CanvasBlockState* updated = canvas_model_.FindBlock(object_id)) {
      command.new_block_visual = *updated;
      command.has_block_visual = true;
    }
  }
  PushEditPayload(std::move(command), QStringLiteral("Edit Text"));
  RefreshAfterIncrementalEdit();
  if (target == EditPayload::TextTarget::kBlockName) {
    emit HierarchyChanged();
  }
}

void CanvasWidget::CancelInlineEdit() {
  inline_edit_target_ = EditPayload::TextTarget::kNone;
  inline_edit_object_id_ = 0;
  inline_edit_multiline_ = false;
  if (inline_line_edit_) {
    inline_line_edit_->removeEventFilter(this);
    inline_line_edit_->hide();
    inline_line_edit_->deleteLater();
    inline_line_edit_ = nullptr;
  }
  if (inline_eval_preview_) {
    inline_eval_preview_->hide();
    inline_eval_preview_->deleteLater();
    inline_eval_preview_ = nullptr;
  }
  if (inline_text_edit_) {
    inline_text_edit_->removeEventFilter(this);
    inline_text_edit_->hide();
    inline_text_edit_->deleteLater();
    inline_text_edit_ = nullptr;
  }
  if (inline_annot_toolbar_) {
    inline_annot_toolbar_->hide();
    inline_annot_toolbar_->deleteLater();
    inline_annot_toolbar_ = nullptr;
  }
  inline_port_label_block_id_ = 0;
  inline_port_label_pin_index_ = -1;
  if (quick_insert_popup_ && quick_insert_popup_->isVisible()) {
    quick_insert_popup_->hide();
    quick_insert_dangling_id_ = 0;
  }
  setFocus(Qt::OtherFocusReason);
  update();
}

void CanvasWidget::ApplyTextEdit(const EditPayload& command,
                                 bool use_new_text) {
  const std::string& text = use_new_text ? command.new_text : command.old_text;
  switch (command.text_target) {
    case EditPayload::TextTarget::kBlockName:
      if (CanvasBlockState* block =
              canvas_model_.FindBlock(command.text_object_id)) {
        if (command.has_block_visual) {
          *block = use_new_text ? command.new_block_visual
                                : command.old_block_visual;
        } else {
          block->name = text;
          block->generated_name = false;
          block->manually_renamed = true;
          block->force_show_name = true;
        }
      }
      break;
    case EditPayload::TextTarget::kBlockParameter:
      if (CanvasBlockState* block =
              canvas_model_.FindBlock(command.text_object_id)) {
        if (command.has_block_visual) {
          *block = use_new_text ? command.new_block_visual
                                : command.old_block_visual;
        } else {
          block->main_parameter = text;
          if (block->shape == BlockShape::kGoto ||
              block->shape == BlockShape::kFrom) {
            block->tag = text;
          } else if (block->shape == BlockShape::kInBusElement ||
                     block->shape == BlockShape::kOutBusElement) {
            const QString full = FromUtf8(text);
            const int dot = full.indexOf('.');
            if (dot > 0) {
              block->tag = ToUtf8(full.left(dot));
              block->port_labels = {
                  {0, ToUtf8(full.left(dot)), ToUtf8(full.mid(dot + 1)), true}};
            }
          }
        }
      }
      break;
    case EditPayload::TextTarget::kSignalName:
      if (CanvasSignalState* signal =
              canvas_model_.FindSignal(command.text_object_id)) {
        signal->name = text;
        signal->visible_name = !text.empty();
      }
      break;
    case EditPayload::TextTarget::kAnnotationText:
      for (CanvasAnnotation& annotation : canvas_model_.annotations()) {
        if (annotation.id == command.text_object_id) {
          annotation.text = text;
          break;
        }
      }
      break;
    case EditPayload::TextTarget::kNone:
      break;
  }
  update();
}

void CanvasWidget::FitSelectedBlocksToContent() {
  if (GuardCanvasLocked()) return;
  if (selected_blocks_.empty()) return;
  const auto& blocks = ActiveView().all_blocks();
  QFont text_font = font();
  text_font.setPointSizeF(10.0);
  const QFontMetricsF fm(text_font);

  EditPayload command;
  command.kind = EditPayload::Kind::kMoveBlocks;
  std::vector<std::pair<localroute::Id, localroute::Rect>> moves;

  for (localroute::Id id : selected_blocks_) {
    const auto bit = blocks.find(id);
    if (bit == blocks.end()) continue;
    const localroute::Rect before = bit->second.rect;
    const CanvasBlockState* vis = canvas_model_.FindBlock(id);

    double max_text_w = 0.0;
    if (vis) {
      if (!vis->main_parameter.empty()) {
        max_text_w = std::max(
            max_text_w, fm.horizontalAdvance(FromUtf8(vis->main_parameter)));
      }
      if (!vis->tag.empty()) {
        max_text_w =
            std::max(max_text_w, fm.horizontalAdvance(FromUtf8(vis->tag)));
      }
      if (!vis->name.empty() && vis->force_show_name) {
        max_text_w =
            std::max(max_text_w, fm.horizontalAdvance(FromUtf8(vis->name)));
      }
      for (const PortElementLabel& pl : vis->port_labels) {
        if (!pl.element_name.empty()) {
          max_text_w = std::max(
              max_text_w, fm.horizontalAdvance(FromUtf8(pl.element_name)) * 1.4);
        }
      }
    }

    int left_cnt = 0;
    int right_cnt = 0;
    for (const localroute::Pin& p : bit->second.pins) {
      if (p.dirs & localroute::kLeft) ++left_cnt;
      if (p.dirs & localroute::kRight) ++right_cnt;
    }
    const int pin_rows = std::max(left_cnt, right_cnt);
    const double cur_w = before.r - before.l;
    const double cur_h = before.b - before.t;
    double target_w = std::max(cur_w, max_text_w + 28.0);
    double target_h =
        std::max(cur_h, static_cast<double>(std::max(1, pin_rows)) * 22.0 + 18.0);
    ClampBlockDimensions(&target_w, &target_h,
                         interaction_config_.minimum_block_size_px);

    const double cx = (before.l + before.r) * 0.5;
    const double cy = (before.t + before.b) * 0.5;
    const localroute::Rect after{cx - target_w * 0.5, cy - target_h * 0.5,
                                 cx + target_w * 0.5, cy + target_h * 0.5};
    if (std::abs(after.l - before.l) <= 1e-6 &&
        std::abs(after.t - before.t) <= 1e-6 &&
        std::abs(after.r - before.r) <= 1e-6 &&
        std::abs(after.b - before.b) <= 1e-6) {
      continue;
    }
    command.before_rects.emplace_back(id, before);
    command.after_rects.emplace_back(id, after);
    moves.emplace_back(id, after);
  }
  if (moves.empty()) return;
  for (const auto& mv : moves) {
    content_preview_cache_.erase(mv.first);
  }
  ApplyBlockMovesDelta(moves);
  PushEditPayload(std::move(command), QStringLiteral("Fit Block to Content"));
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::BeginSubsystemPortLabelEdit(localroute::Id block_id,
                                               int pin_index) {
  if (GuardCanvasLocked()) return;
  const auto& view = ActiveView();
  const auto bit = view.all_blocks().find(block_id);
  if (bit == view.all_blocks().end() || bit->second.pins.empty()) return;
  const int count = static_cast<int>(bit->second.pins.size());
  const int idx = std::clamp(pin_index, 0, count - 1);
  const localroute::Pin& pin = bit->second.pins[static_cast<std::size_t>(idx)];
  const localroute::Point pp = canvas_geometry::PinPos(bit->second, pin.id);
  std::string cur_label;
  if (const CanvasBlockState* vis = canvas_model_.FindBlock(block_id)) {
    for (const PortElementLabel& pl : vis->port_labels) {
      if (pl.pin_id == pin.id) {
        cur_label = !pl.element_name.empty() ? pl.element_name : pl.port_name;
        break;
      }
    }
  }
  if (cur_label.empty()) {
    const bool is_in =
        canvas_geometry::IsInputPinSide(canvas_geometry::ClassifyPinSide(pin));
    cur_label = (is_in ? "In" : "Out") + std::to_string(idx + 1);
  }
  BeginInlineEdit(EditPayload::TextTarget::kNone, block_id,
                  WorldToScreen(QPointF(pp.x, pp.y)), cur_label, false);
  inline_port_label_block_id_ = block_id;
  inline_port_label_pin_index_ = idx;
}
