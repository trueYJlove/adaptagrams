// Host structs for inline canvas editors and floating overlay widgets.
// Groups CanvasWidget's inline editing state and popup/pill pointers.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_CANVAS_OVERLAY_HOST_H_
#define LOCALROUTE_CANVAS_WIDGETS_CANVAS_OVERLAY_HOST_H_

#include <QFrame>
#include <QLabel>
#include <QLineEdit>
#include <QObject>
#include <QPlainTextEdit>
#include <QPointF>
#include <QPointer>
#include <QPushButton>
#include <QString>
#include <QtGlobal>
#include <optional>
#include <string>

#include "canvas_commands.h"
#include "canvas_overlays.h"

class TimingLegendDialog;
class ViewmarksGalleryWidget;

namespace canvas_widget_detail {

struct QuickInsertSession {
  QPointF screen_position;
  localroute::Id dangling_id = 0;
};

struct InlineEditState {
  EditPayload::TextTarget target = EditPayload::TextTarget::kNone;
  localroute::Id object_id = 0;
  std::string original_text;
  std::optional<QuickInsertSession> quick_insert_session;
  qint64 quick_insert_last_press_ms = -10000;
  QLineEdit* line_edit = nullptr;
  QLabel* eval_preview = nullptr;
  QPlainTextEdit* text_edit = nullptr;
  QFrame* annot_toolbar = nullptr;
  bool annot_rich = false;
  bool annot_tex = false;
  QString annot_link;
  bool link_dialog_open = false;
  localroute::Id port_label_block_id = 0;
  int port_label_pin_index = -1;
};

struct CanvasOverlayHost {
  InlineEditState inline_edit;
  QPointer<ViewmarksGalleryWidget> viewmarks_gallery;
  QPointer<TimingLegendDialog> timing_legend_dialog;
  QuickInsertPopup* quick_insert_popup = nullptr;
  HintsPanelWidget* hints_panel = nullptr;
  EditorPaletteWidget* editor_palette = nullptr;
  TraceNavBarWidget* trace_nav_bar = nullptr;
  FloatingActionBarWidget* action_bar = nullptr;
  EditTimeCardPopup* edit_time_popup = nullptr;
  PortValuePopover* port_value_popover = nullptr;
  BusElementPickerPopup* bus_element_picker = nullptr;
  QPushButton* explorer_toggle_pill = nullptr;
  QPushButton* browser_toggle_pill = nullptr;
  QPushButton* data_badge_pill = nullptr;
  QPushButton* minimap_toggle_pill = nullptr;
  QPushButton* perspectives_pill = nullptr;
  PaletteTool palette_tool = PaletteTool::kPointer;

  bool HasInlineEditor() const {
    return inline_edit.line_edit != nullptr ||
           inline_edit.text_edit != nullptr ||
           (quick_insert_popup && quick_insert_popup->isVisible()) ||
           (bus_element_picker && bus_element_picker->isVisible());
  }

  void HideTransientPopups() {
    if (edit_time_popup) edit_time_popup->hide();
    if (port_value_popover) port_value_popover->hide();
    if (bus_element_picker) bus_element_picker->hide();
  }

  void DetachInlineEditors(QObject* filter_owner, bool delete_widgets = true) {
    if (inline_edit.line_edit) {
      inline_edit.line_edit->removeEventFilter(filter_owner);
      if (delete_widgets) {
        inline_edit.line_edit->hide();
        inline_edit.line_edit->deleteLater();
      }
      inline_edit.line_edit = nullptr;
    }
    if (inline_edit.eval_preview) {
      if (delete_widgets) {
        inline_edit.eval_preview->hide();
        inline_edit.eval_preview->deleteLater();
      }
      inline_edit.eval_preview = nullptr;
    }
    if (inline_edit.text_edit) {
      inline_edit.text_edit->removeEventFilter(filter_owner);
      if (delete_widgets) {
        inline_edit.text_edit->hide();
        inline_edit.text_edit->deleteLater();
      }
      inline_edit.text_edit = nullptr;
    }
    if (inline_edit.annot_toolbar) {
      if (delete_widgets) {
        inline_edit.annot_toolbar->hide();
        inline_edit.annot_toolbar->deleteLater();
      }
      inline_edit.annot_toolbar = nullptr;
    }
  }
};

}  // namespace canvas_widget_detail

#endif  // LOCALROUTE_CANVAS_WIDGETS_CANVAS_OVERLAY_HOST_H_
