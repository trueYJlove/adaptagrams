#include "canvas_commands.h"

#include <utility>

#include "canvas_widget.h"

CanvasEditCommand::CanvasEditCommand(CanvasWidget* canvas, EditPayload payload,
                                     const QString& text, bool already_applied)
    : QUndoCommand(text),
      canvas_(canvas),
      payload_(std::move(payload)),
      skip_first_redo_(already_applied) {}

void CanvasEditCommand::undo() {
  if (canvas_) {
    canvas_->ApplyEditPayload(payload_, /*is_redo=*/false);
  }
}

void CanvasEditCommand::redo() {
  if (skip_first_redo_) {
    skip_first_redo_ = false;
    return;
  }
  if (canvas_) {
    canvas_->ApplyEditPayload(payload_, /*is_redo=*/true);
  }
}
