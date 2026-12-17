// QUndoCommand implementation for reversible canvas edits.
// Supports command merging, route pruning, and undo/redo payload application.
// See docs/guide/14_canvas_widgets_and_app.md

#include "canvas_commands.h"

#include <algorithm>
#include <unordered_set>
#include <utility>

#include "canvas_widget.h"

using namespace canvas::core;

void CanvasWidget::RefreshAfterAnnotationCommand(bool update_bounds,
                                                 bool notify_hierarchy) {
  InvalidateMinimapCache(false);
  if (update_bounds) RefreshWorldBounds();
  if (notify_hierarchy) {
    PruneStaleSelectionAndClickConnect();
    RefreshAfterIncrementalEdit();
    RefreshViewmarksValidity();
    emit HierarchyChanged();
  } else {
    RefreshViewmarksValidity();
    SyncActionBarOverlay();
    update();
  }
}

bool EditPayload::AnnotationTextContent::ApplyChanges(
    CanvasAnnotation& note, const AnnotationTextContent& from) const {
  bool changed = false;
  const auto apply = [&](auto& field, const auto& prev, const auto& next) {
    if (prev == next) return;
    field = next;
    changed = true;
  };
  apply(note.text, from.text, text);
  apply(note.rich_text_html, from.rich_text_html, rich_text_html);
  apply(note.tex_enabled, from.tex_enabled, tex_enabled);
  apply(note.link_url, from.link_url, link_url);
  return changed;
}

EditPayload::EditPayload() = default;
EditPayload::EditPayload(const EditPayload&) = default;
EditPayload::EditPayload(EditPayload&&) = default;
EditPayload& EditPayload::operator=(const EditPayload&) = default;
EditPayload& EditPayload::operator=(EditPayload&&) = default;
EditPayload::~EditPayload() = default;

EditPayload EditPayload::MakeAnnotationDelta(AnnotationLinkDelta delta) {
  return EditPayload(std::in_place_type<AnnotationLinkDelta>, std::move(delta));
}

EditPayload EditPayload::MakeAnnotationDelta(AnnotationMoveDelta delta) {
  return EditPayload(std::in_place_type<AnnotationMoveDelta>, std::move(delta));
}

EditPayload EditPayload::MakeAnnotationDelta(AnnotationTextDelta delta) {
  return EditPayload(std::in_place_type<AnnotationTextDelta>, std::move(delta));
}

EditPayload EditPayload::MakeLabelEdit(LabelEdit edit) {
  return EditPayload(Kind::kEditLabels, Detail(std::move(edit)));
}

EditPayload EditPayload::MakeSignalFlags(SignalFlagChanges changes) {
  return EditPayload(Kind::kEditSignalFlags, Detail(std::move(changes)));
}

EditPayload EditPayload::MakeDiagramChanges(DiagramChanges changes) {
  return EditPayload(Kind::kUpdateDiagram, Detail(std::move(changes)));
}

EditPayload EditPayload::MakeTextEdit(TextTarget target,
                                      localroute::Id object_id,
                                      std::string old_text,
                                      std::string new_text) {
  return EditPayload(
      Kind::kEditText,
      Detail(TextEditPayload{target, object_id, std::move(old_text),
                             std::move(new_text)}));
}

EditPayload EditPayload::MakeAutoArrange() {
  return EditPayload(Kind::kAutoArrange,
                     Detail(std::in_place_type<CopyableBox<AutoArrangePayload>>,
                            std::make_unique<AutoArrangePayload>()));
}

CanvasEditCommand::CanvasEditCommand(CanvasWidget* canvas, EditPayload payload,
                                     const QString& text, bool already_applied)
    : QUndoCommand(text),
      canvas_(canvas),
      payload_(std::move(payload)),
      skip_first_redo_(already_applied) {}

CanvasEditCommand::~CanvasEditCommand() {
  if (canvas_) {
    canvas_->UnregisterLargeAutoArrangeCommand(this);
  }
}

void CanvasEditCommand::PruneRoutes() {
  // Manual geometry is document state, not an evictable routing cache.
  // Keep its opposite snapshot too: redo must be able to unlock a route
  // that auto-arrange deliberately replaced with automatic geometry.
  std::unordered_set<localroute::Id> manual;
  for (const auto* routes : {&payload_.before_routes, &payload_.after_routes}) {
    for (const auto& [id, route] : *routes) {
      if (route.user_modified) manual.insert(id);
    }
  }
  for (auto* routes : {&payload_.before_routes, &payload_.after_routes}) {
    routes->erase(std::remove_if(routes->begin(), routes->end(),
                                 [&](const auto& snapshot) {
                                   return manual.count(snapshot.first) == 0;
                                 }),
                  routes->end());
    routes->shrink_to_fit();
  }
  if (auto* arr = payload_.auto_arrange()) {
    arr->routes_pruned = true;
  }
}

int CanvasEditCommand::id() const {
  return payload_.mergeable_nudge ? 1001 : -1;
}

bool CanvasEditCommand::mergeWith(const QUndoCommand* other) {
  if (!payload_.mergeable_nudge || !other || other->id() != id()) {
    return false;
  }
  const auto* next_cmd = static_cast<const CanvasEditCommand*>(other);
  if (next_cmd->canvas_ != canvas_ || !next_cmd->payload_.mergeable_nudge ||
      payload_.kind != EditPayload::Kind::kMoveBlocks ||
      next_cmd->payload_.kind != EditPayload::Kind::kMoveBlocks ||
      !payload_.conns.empty() || !next_cmd->payload_.conns.empty() ||
      !payload_.added_conns.empty() || !next_cmd->payload_.added_conns.empty() ||
      !payload_.dangling_signals.empty() ||
      !next_cmd->payload_.dangling_signals.empty() ||
      payload_.before_annotations.size() !=
          payload_.after_annotations.size() ||
      payload_.before_annotations.size() !=
          next_cmd->payload_.before_annotations.size() ||
      payload_.after_annotations.size() !=
          next_cmd->payload_.after_annotations.size() ||
      payload_.pin_block_id != 0 || next_cmd->payload_.pin_block_id != 0 ||
      payload_.after_rects.size() != next_cmd->payload_.after_rects.size()) {
    return false;
  }
  for (std::size_t i = 0; i < payload_.after_rects.size(); ++i) {
    if (payload_.after_rects[i].first !=
        next_cmd->payload_.after_rects[i].first) {
      return false;
    }
  }
  for (std::size_t i = 0; i < payload_.before_annotations.size(); ++i) {
    if (payload_.before_annotations[i].id !=
            next_cmd->payload_.before_annotations[i].id ||
        payload_.after_annotations[i].id !=
            next_cmd->payload_.after_annotations[i].id) {
      return false;
    }
  }
  payload_.after_rects = next_cmd->payload_.after_rects;
  if (!next_cmd->payload_.after_routes.empty()) {
    payload_.after_routes = next_cmd->payload_.after_routes;
  }
  if (!next_cmd->payload_.after_annotations.empty()) {
    payload_.after_annotations = next_cmd->payload_.after_annotations;
  }
  return true;
}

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
