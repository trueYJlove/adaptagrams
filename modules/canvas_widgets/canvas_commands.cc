// QUndoCommand implementation for reversible canvas edits.
// Supports command merging, route pruning, and undo/redo payload application.
// See docs/guide/14_canvas_widgets_and_app.md

#include "canvas_commands.h"

#include <algorithm>
#include <unordered_set>
#include <utility>

#include "canvas_widget.h"

AnnotationLinkCommand::AnnotationLinkCommand(
    CanvasWidget* canvas, localroute::Id source,
    canvas::core::AnnotationConnector link)
    : QUndoCommand(QStringLiteral("Add Annotation Connector")),
      canvas_(canvas),
      source_(source),
      link_(link) {}

void AnnotationLinkCommand::undo() { Apply(false); }
void AnnotationLinkCommand::redo() { Apply(true); }

void AnnotationLinkCommand::Apply(bool add) {
  if (!canvas_) return;
  for (auto& note : canvas_->canvas_model_.annotations()) {
    if (note.id != source_) continue;
    auto& links = note.connectors;
    if (add) {
      links.push_back(link_);
    } else {
      const auto it = std::find_if(
          links.begin(), links.end(),
          [this](const auto& link) { return link.id == link_.id; });
      if (it == links.end()) return;
      links.erase(it);
    }
    canvas_->InvalidateMinimapCache(false);
    canvas_->update();
    return;
  }
}

AnnotationMoveCommand::AnnotationMoveCommand(CanvasWidget* canvas,
                                             localroute::Id source,
                                             localroute::Rect before,
                                             localroute::Rect after)
    : QUndoCommand(QStringLiteral("Move Annotation")),
      canvas_(canvas),
      source_(source),
      before_(before),
      after_(after) {}

void AnnotationMoveCommand::undo() { Apply(before_); }
void AnnotationMoveCommand::redo() { Apply(after_); }

void AnnotationMoveCommand::Apply(localroute::Rect rect) {
  if (!canvas_) return;
  for (auto& note : canvas_->canvas_model_.annotations()) {
    if (note.id != source_) continue;
    note.rect = rect;
    canvas_->InvalidateMinimapCache(false);
    canvas_->RefreshWorldBounds();
    canvas_->SyncActionBarOverlay();
    canvas_->update();
    return;
  }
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
  payload_.routes_pruned = true;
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
