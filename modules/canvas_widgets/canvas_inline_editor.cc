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
#include <utility>

#include "canvas_widget.h"

using namespace canvas::core;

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
  overlays_.inline_edit.target = target;
  overlays_.inline_edit.object_id = object_id;
  overlays_.inline_edit.original_text = current_text;
  if (multiline) {
    overlays_.inline_edit.text_edit = new QPlainTextEdit(this);
    overlays_.inline_edit.text_edit->setPlainText(FromUtf8(current_text));
    overlays_.inline_edit.text_edit->setStyleSheet(
        "QPlainTextEdit { background: #fffef0; color: #202124; border: "
        "1.5px solid #0072bd; border-radius: 3px; padding: 4px; }");
    const int x = std::clamp(static_cast<int>(screen_position.x()), 8,
                             std::max(8, width() - 268));
    const int y = std::clamp(static_cast<int>(screen_position.y()), 8,
                             std::max(8, height() - 108));
    overlays_.inline_edit.text_edit->setGeometry(x, y, 256, 96);
    overlays_.inline_edit.text_edit->installEventFilter(this);
    overlays_.inline_edit.text_edit->show();
    overlays_.inline_edit.text_edit->raise();
    overlays_.inline_edit.text_edit->setFocus(Qt::OtherFocusReason);
    overlays_.inline_edit.text_edit->selectAll();

    if (target == EditPayload::TextTarget::kAnnotationText) {
      overlays_.inline_edit.annot_rich = false;
      overlays_.inline_edit.annot_tex = false;
      overlays_.inline_edit.annot_link.clear();
      for (const CanvasAnnotation& ann : canvas_model_.annotations()) {
        if (ann.id == object_id) {
          overlays_.inline_edit.annot_rich = ann.rich_text_html;
          overlays_.inline_edit.annot_tex = ann.tex_enabled;
          overlays_.inline_edit.annot_link = FromUtf8(ann.link_url);
          break;
        }
      }
      overlays_.inline_edit.annot_toolbar = new QFrame(this);
      overlays_.inline_edit.annot_toolbar->setObjectName(
          QStringLiteral("InlineAnnotToolbar"));
      overlays_.inline_edit.annot_toolbar->setStyleSheet(
          "QFrame#InlineAnnotToolbar { background: #ffffff; border: 1px solid "
          "#94a3b8; border-radius: 4px; }"
          "QToolButton { border: none; border-radius: 3px; padding: 2px 6px; "
          "font-size: 11px; color: #1e293b; }"
          "QToolButton:checked { background: #e0f2fe; color: #0369a1; "
          "font-weight: 700; }");
      auto* hbox = new QHBoxLayout(overlays_.inline_edit.annot_toolbar);
      hbox->setContentsMargins(4, 2, 4, 2);
      hbox->setSpacing(2);
      auto* bold_btn = new QToolButton(overlays_.inline_edit.annot_toolbar);
      bold_btn->setText(QStringLiteral("B"));
      auto* italic_btn = new QToolButton(overlays_.inline_edit.annot_toolbar);
      italic_btn->setText(QStringLiteral("I"));
      auto* tex_btn = new QToolButton(overlays_.inline_edit.annot_toolbar);
      tex_btn->setText(QStringLiteral("TeX"));
      tex_btn->setCheckable(true);
      tex_btn->setChecked(overlays_.inline_edit.annot_tex);
      auto* link_btn = new QToolButton(overlays_.inline_edit.annot_toolbar);
      link_btn->setText(QStringLiteral("Link"));
      link_btn->setCheckable(true);
      link_btn->setChecked(!overlays_.inline_edit.annot_link.isEmpty());
      for (QToolButton* b : {bold_btn, italic_btn, tex_btn, link_btn}) {
        b->setFocusPolicy(Qt::NoFocus);
        hbox->addWidget(b);
      }
      connect(bold_btn, &QToolButton::clicked, this, [this]() {
        if (!overlays_.inline_edit.text_edit) return;
        overlays_.inline_edit.annot_rich = true;
        overlays_.inline_edit.text_edit->setPlainText(
            QString("<b>%1</b>")
                .arg(overlays_.inline_edit.text_edit->toPlainText()));
      });
      connect(italic_btn, &QToolButton::clicked, this, [this]() {
        if (!overlays_.inline_edit.text_edit) return;
        overlays_.inline_edit.annot_rich = true;
        overlays_.inline_edit.text_edit->setPlainText(
            QString("<i>%1</i>")
                .arg(overlays_.inline_edit.text_edit->toPlainText()));
      });
      connect(tex_btn, &QToolButton::toggled, this,
              [this](bool on) { overlays_.inline_edit.annot_tex = on; });
      QPointer<QToolButton> safe_link_btn(link_btn);
      QPointer<CanvasWidget> safe_self(this);
      connect(
          link_btn, &QToolButton::clicked, this,
          [this, safe_self, safe_link_btn]() {
            overlays_.inline_edit.link_dialog_open = true;
            bool ok = false;
            const QString url = QInputDialog::getText(
                this, QStringLiteral("Annotation Link"),
                QStringLiteral("Target URL:"), QLineEdit::Normal,
                overlays_.inline_edit.annot_link, &ok);
            if (!safe_self) {
              return;
            }
            overlays_.inline_edit.link_dialog_open = false;
            if (ok) {
              overlays_.inline_edit.annot_link = url.trimmed();
            }
            if (safe_link_btn) {
              safe_link_btn->setChecked(
                  !overlays_.inline_edit.annot_link.isEmpty());
            }
            if (overlays_.inline_edit.text_edit) {
              overlays_.inline_edit.text_edit->setFocus(Qt::OtherFocusReason);
            }
          });
      overlays_.inline_edit.annot_toolbar->adjustSize();
      overlays_.inline_edit.annot_toolbar->move(
          x,
          std::max(8, y - overlays_.inline_edit.annot_toolbar->height() - 4));
      overlays_.inline_edit.annot_toolbar->show();
      overlays_.inline_edit.annot_toolbar->raise();
    }
  } else {
    overlays_.inline_edit.line_edit = new QLineEdit(this);
    overlays_.inline_edit.line_edit->setObjectName(
        QStringLiteral("InlineLineEditor"));
    overlays_.inline_edit.line_edit->setText(FromUtf8(current_text));
    overlays_.inline_edit.line_edit->setStyleSheet(
        QString::fromLatin1(kCleanLineEditStyle));
    const int x = std::clamp(static_cast<int>(screen_position.x()) - 90, 8,
                             std::max(8, width() - 224));
    const int y = std::clamp(static_cast<int>(screen_position.y()), 8,
                             std::max(8, height() - 32));
    overlays_.inline_edit.line_edit->setGeometry(x, y, 210, 26);

    const CanvasBlockState* blk_state =
        (target == EditPayload::TextTarget::kBlockParameter)
            ? canvas_model_.FindBlock(object_id)
            : nullptr;
    const bool enable_eval_preview =
        blk_state != nullptr && blk_state->supports_inline_value &&
        symbol_evaluator_ != nullptr;
    if (enable_eval_preview) {
      overlays_.inline_edit.eval_preview = new QLabel(this);
      overlays_.inline_edit.eval_preview->setObjectName(
          QStringLiteral("InlineEvalPreview"));
      overlays_.inline_edit.eval_preview->hide();
    }

    auto sync_edit_feedback = [this, enable_eval_preview](const QString& txt) {
      if (!overlays_.inline_edit.line_edit) return;
      const bool dirty = ToUtf8(txt) != overlays_.inline_edit.original_text;
      overlays_.inline_edit.line_edit->setStyleSheet(QString::fromLatin1(
          dirty ? kDirtyLineEditStyle : kCleanLineEditStyle));
      if (!enable_eval_preview || !overlays_.inline_edit.eval_preview ||
          !symbol_evaluator_) {
        return;
      }
      const QString trimmed_q = txt.trimmed();
      if (trimmed_q.isEmpty()) {
        overlays_.inline_edit.eval_preview->hide();
        return;
      }
      const std::string expr = ToUtf8(trimmed_q);
      const canvas::core::EvalResult eval = symbol_evaluator_->Evaluate(expr);
      if (eval.ok) {
        if (!LooksLikeNonLiteralExpr(expr, eval.display_text)) {
          overlays_.inline_edit.eval_preview->hide();
          return;
        }
        overlays_.inline_edit.eval_preview->setStyleSheet(
            "QLabel { background: #f8fafc; color: #334155; border: 1px solid "
            "#cbd5e1; border-radius: 3px; padding: 2px 6px; font-size: 11px; "
            "}");
        overlays_.inline_edit.eval_preview->setText(
            QStringLiteral("= ") + FromUtf8(eval.display_text));
      } else {
        overlays_.inline_edit.eval_preview->setStyleSheet(
            "QLabel { background: #fef2f2; color: #b91c1c; border: 1px solid "
            "#fca5a5; border-radius: 3px; padding: 2px 6px; font-size: 11px; "
            "}");
        overlays_.inline_edit.eval_preview->setText(QStringLiteral("! ") +
                                                    FromUtf8(eval.error));
      }
      overlays_.inline_edit.eval_preview->adjustSize();
      const QRect er = overlays_.inline_edit.line_edit->geometry();
      int px = er.right() + 5;
      if (px + overlays_.inline_edit.eval_preview->width() > width() - 8) {
        px = std::max(
            8, er.left() - overlays_.inline_edit.eval_preview->width() - 5);
      }
      const int py = std::clamp(
          er.top() +
              (er.height() - overlays_.inline_edit.eval_preview->height()) / 2,
          8,
          std::max(
              8, height() - overlays_.inline_edit.eval_preview->height() - 8));
      overlays_.inline_edit.eval_preview->move(px, py);
      overlays_.inline_edit.eval_preview->show();
      overlays_.inline_edit.eval_preview->raise();
    };

    connect(overlays_.inline_edit.line_edit, &QLineEdit::textChanged, this,
            sync_edit_feedback);
    sync_edit_feedback(overlays_.inline_edit.line_edit->text());

    overlays_.inline_edit.line_edit->installEventFilter(this);
    overlays_.inline_edit.line_edit->show();
    overlays_.inline_edit.line_edit->raise();
    overlays_.inline_edit.line_edit->setFocus(Qt::OtherFocusReason);
    overlays_.inline_edit.line_edit->selectAll();
  }
}

bool CanvasWidget::CheckQuickInsertRect(const localroute::Rect& rect) {
  // Match the router and project bounds before creating IDs or opening Undo.
  constexpr double kLimit = 1e7;
  if (rect.l < rect.r && rect.t < rect.b && rect.l >= -kLimit &&
      rect.t >= -kLimit && rect.r <= kLimit && rect.b <= kLimit) {
    return true;
  }
  emit StatusMessageRequested(tr("Cannot insert outside the canvas limits."));
  return false;
}

void CanvasWidget::BeginQuickInsert(const QPointF& screen_position,
                                    localroute::Id dangling_id,
                                    int initial_tab,
                                    bool prefer_annotation_first) {
  if (GuardCanvasLocked()) return;
  CancelInlineEdit();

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
  if (overlays_.quick_insert_popup) {
    overlays_.inline_edit.quick_insert_session =
        QuickInsertSession{screen_position, dangling_id};
    overlays_.quick_insert_popup->OpenAt(screen_position.toPoint(), rect(),
                                         contextual, expects_sink, initial_tab,
                                         prefer_annotation_first);
  }
}

bool CanvasWidget::eventFilter(QObject* watched, QEvent* event) {
  const bool is_line = watched == overlays_.inline_edit.line_edit;
  const bool is_multiline = watched == overlays_.inline_edit.text_edit;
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
      if (is_line && overlays_.inline_edit.port_label_block_id != 0 &&
          (key->key() == Qt::Key_Up || key->key() == Qt::Key_Down)) {
        const localroute::Id sub_bid =
            overlays_.inline_edit.port_label_block_id;
        const int cur_idx = overlays_.inline_edit.port_label_pin_index;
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
      if (overlays_.inline_edit.link_dialog_open) {
        return false;
      }
      const auto* fe = static_cast<const QFocusEvent*>(event);
      if (fe && fe->reason() == Qt::PopupFocusReason) {
        return false;
      }
      if (overlays_.inline_edit.annot_toolbar) {
        if (QWidget* fw = QApplication::focusWidget();
            fw && overlays_.inline_edit.annot_toolbar->isAncestorOf(fw)) {
          return false;
        }
      }
      CommitInlineEdit();
    }
  }
  return QWidget::eventFilter(watched, event);
}

void CanvasWidget::ReleaseInlineEditors() {
  overlays_.inline_edit.target = EditPayload::TextTarget::kNone;
  overlays_.inline_edit.object_id = 0;
  overlays_.DetachInlineEditors(this, /*delete_widgets=*/true);
}

void CanvasWidget::CommitInlineEdit() {
  if (overlays_.inline_edit.line_edit == nullptr &&
      overlays_.inline_edit.text_edit == nullptr) {
    return;
  }
  const bool multiline = overlays_.inline_edit.text_edit != nullptr;
  const QString input = multiline
                            ? overlays_.inline_edit.text_edit->toPlainText()
                            : overlays_.inline_edit.line_edit->text();
  const EditPayload::TextTarget target = overlays_.inline_edit.target;
  const localroute::Id object_id = overlays_.inline_edit.object_id;
  const std::string original_text = overlays_.inline_edit.original_text;
  ReleaseInlineEditors();
  setFocus(Qt::OtherFocusReason);

  if (overlays_.inline_edit.port_label_block_id != 0 &&
      overlays_.inline_edit.port_label_pin_index >= 0 &&
      target == EditPayload::TextTarget::kNone) {
    const localroute::Id sub_bid = overlays_.inline_edit.port_label_block_id;
    const int p_idx = overlays_.inline_edit.port_label_pin_index;
    overlays_.inline_edit.port_label_block_id = 0;
    overlays_.inline_edit.port_label_pin_index = -1;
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
  overlays_.inline_edit.port_label_block_id = 0;
  overlays_.inline_edit.port_label_pin_index = -1;

  if (target == EditPayload::TextTarget::kAnnotationText) {
    for (auto& note : canvas_model_.annotations()) {
      if (note.id != object_id) continue;
      EditPayload::AnnotationTextContent before{
          note.text, note.rich_text_html, note.tex_enabled, note.link_url};
      auto after = before;
      after.text = ToUtf8(input);
      // An Area or Markup title never opened the note toolbar. Its state
      // may still describe the previous (even cancelled) multiline edit.
      if (multiline) {
        after.rich_text_html = overlays_.inline_edit.annot_rich;
        after.tex_enabled = overlays_.inline_edit.annot_tex;
        after.link_url = ToUtf8(overlays_.inline_edit.annot_link);
      }
      if (after.ApplyChanges(note, before)) {
        InvalidateMinimapCache(false);
        if (undo_stack_) {
          undo_stack_->push(new CanvasEditCommand(
              this,
              EditPayload::MakeAnnotationDelta(EditPayload::AnnotationTextDelta{
                  object_id, std::move(before), std::move(after)}),
              QStringLiteral("Edit Annotation"),
              /*already_applied=*/true));
          emit StatusChanged();
        }
        RefreshAfterIncrementalEdit();
      }
      break;
    }
    update();
    return;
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
  ReleaseInlineEditors();
  overlays_.inline_edit.port_label_block_id = 0;
  overlays_.inline_edit.port_label_pin_index = -1;
  overlays_.inline_edit.quick_insert_session.reset();
  if (overlays_.quick_insert_popup) overlays_.quick_insert_popup->hide();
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
        block->name = text;
        block->generated_name = false;
        block->manually_renamed = true;
        block->force_show_name = true;
      }
      break;
    case EditPayload::TextTarget::kBlockParameter:
      if (CanvasBlockState* block =
              canvas_model_.FindBlock(command.text_object_id)) {
        block->SetMainParameter(text);
        if (block->shape == BlockShape::kInBusElement ||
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
      break;
    case EditPayload::TextTarget::kSignalName:
      if (CanvasSignalState* signal =
              canvas_model_.FindSignal(command.text_object_id)) {
        signal->name = text;
        signal->visible_name = !text.empty();
      }
      break;
    case EditPayload::TextTarget::kAnnotationText:  // kAnnotationDelta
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
  overlays_.inline_edit.port_label_block_id = block_id;
  overlays_.inline_edit.port_label_pin_index = idx;
}
