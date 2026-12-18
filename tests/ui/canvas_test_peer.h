// Test-only friend peer for CanvasWidget and MainWindow (P0-12 isolation).
// Contract: uses `friend struct CanvasTestPeer;` so production headers stay
// clean.
// See docs/guide/15_testing_and_benchmarks.md

#pragma once

#include <QPointF>
#include <QString>
#include <Qt>
#include <cstddef>
#include <vector>

#include "canvas_widget.h"
#include "main_window.h"

class QMimeData;

// Dedicated test-only friend peer for CanvasWidget and MainWindow.
// Keeps production widget headers free of test/smoke hooks (P0-12 gate = 0).
struct CanvasTestPeer {
  static void ToggleSimulationPreview(MainWindow* win) {
    win->act_sim_->trigger();
  }
  static bool OnlyRootRemains(const CanvasWidget& w) {
    if (w.scene_.pages.saved_pages.size() != 1 ||
        !w.scene_.pages.saved_pages.count(0) ||
        w.scene_.pages.page_undo_stacks.size() != 1 ||
        !w.scene_.pages.page_undo_stacks.count(0)) {
      return false;
    }
    for (const auto& entry : w.scene_.pages.nav_history) {
      if (entry.page_id || !entry.stack.empty()) return false;
    }
    return true;
  }
  static bool HasMultiSelectionBoxForTest(const CanvasWidget* w) {
    return w->HasMultiSelectionBox();
  }
  static bool ShouldDrawReferenceBlockBracketsForTest(const CanvasWidget* w) {
    return w->ShouldDrawReferenceBlockBrackets();
  }
  static bool IsReferenceConnEnhancedForTest(const CanvasWidget* w,
                                             localroute::Id cid) {
    return w->IsReferenceConnEnhanced(cid);
  }
  static QPointF StepSmokeWorldToScreen(const CanvasWidget* w,
                                        QPointF world_pos) {
    return w->WorldToScreen(world_pos);
  }
  static QPointF BlockNameWorldCenter(const CanvasWidget* w,
                                      localroute::Id id) {
    return w->ScreenToWorld(
        w->ComputeBlockNameScreenRect(id, false, false).center());
  }
  static bool StepSmokeSelectionWorldBounds(const CanvasWidget* w,
                                            localroute::Rect* out_bounds) {
    const bool multi = w->HasMultiSelectionBox();
    return w->ComputeSelectionWorldBounds(out_bounds, multi, multi);
  }
  static localroute::Rect StepSmokeWorldBounds(const CanvasWidget* w) {
    return w->scene_.routing.world_bounds;
  }
  static bool StepSmokeContentsExceedViewport(const CanvasWidget* w) {
    return w->ContentsExceedViewport();
  }
  static void StepSmokeScrollBy(CanvasWidget* w, QPointF screen_delta) {
    w->ScrollBy(screen_delta);
  }
  static void StepSmokeZoomAt(CanvasWidget* w, QPointF screen_anchor,
                              double factor) {
    w->ZoomAt(screen_anchor, factor);
  }
  static void StepSmokeAddAnnotation(
      CanvasWidget* w, const canvas::core::CanvasAnnotation& ann) {
    EditPayload cmd;
    cmd.kind = EditPayload::Kind::kModifyAnnotations;
    cmd.before_annotations = w->canvas_model_.annotations();
    w->mutable_canvas_model().annotations().push_back(ann);
    cmd.after_annotations = w->canvas_model_.annotations();
    w->PushEditPayload(std::move(cmd), QStringLiteral("Add Annotation"));
  }
  static std::size_t StepSmokeDanglingCount(const CanvasWidget* w) {
    return w->canvas_model_.dangling_signals().size();
  }
  static void CreateDanglingForReopen(CanvasWidget* w, localroute::Id id) {
    w->CreateDanglingFromDrag({true, id, 200, {62, 20}}, {140, 20},
                              /*is_branch_anchor=*/false);
  }
  static void CreateBranchDanglingForGrouping(CanvasWidget* w,
                                              localroute::Id id) {
    w->CreateDanglingFromDrag({true, id, 200, {150, 0}}, {210, 100},
                              /*is_branch_anchor=*/true);
  }
  static std::size_t StepSmokeHealingCount(const CanvasWidget* w) {
    return w->canvas_model_.healing_pairs().size();
  }
  static std::size_t StepSmokeCrossingFadeCount(const CanvasWidget* w) {
    return w->render_state_.signal_scratch.last_total_gap_fades;
  }
  static std::size_t StepSmokeHopCount(const CanvasWidget* w) {
    return w->render_state_.signal_scratch.last_hop_count;
  }
  static void SetSuppressContextMenuPopupForTest(CanvasWidget* w,
                                                 bool suppress) {
    w->setProperty("suppressContextMenuPopup", suppress);
  }
  static void LayoutOverlayWidgetsForTest(CanvasWidget* w) {
    w->LayoutOverlayWidgets();
  }

  static void StepSmokeTriggerHoverNameTimeout(CanvasWidget* w);
  static void StepSmokeSetZoomKeepingCenter(CanvasWidget* w,
                                            double target_zoom);
  static void StepSmokeDrag(CanvasWidget* w,
                            const std::vector<localroute::Id>& ids, double dx,
                            double dy);
  static bool StepSmokeSegmentDrag(CanvasWidget* w, localroute::Id conn_id,
                                   std::size_t seg_index, double new_coord);
  static std::vector<localroute::Id> StepSmokeAutoRoute(
      CanvasWidget* w, const std::vector<localroute::Id>& conn_ids);
  static double StepSmokeUndo(CanvasWidget* w, bool* ok_out = nullptr);
  static double StepSmokeRedo(CanvasWidget* w, bool* ok_out = nullptr);
  static void StepSmokeSelectBlocks(CanvasWidget* w,
                                    const std::vector<localroute::Id>& ids);
  static void StepSmokeSelectConns(CanvasWidget* w,
                                   const std::vector<localroute::Id>& ids);
  static void StepSmokeMousePress(CanvasWidget* w, QPointF world_pos,
                                  Qt::MouseButton button,
                                  Qt::KeyboardModifiers mods = Qt::NoModifier);
  static void StepSmokeMouseMove(CanvasWidget* w, QPointF world_pos,
                                 Qt::KeyboardModifiers mods = Qt::NoModifier);
  static void StepSmokeMouseRelease(
      CanvasWidget* w, QPointF world_pos, Qt::MouseButton button,
      Qt::KeyboardModifiers mods = Qt::NoModifier);
  static void StepSmokeKeyPress(CanvasWidget* w, int key,
                                Qt::KeyboardModifiers mods = Qt::NoModifier);
  static void StepSmokeKeyRelease(CanvasWidget* w, int key,
                                  Qt::KeyboardModifiers mods = Qt::NoModifier);
  static void StepSmokeWheel(CanvasWidget* w, QPointF screen_pos,
                             int vertical_delta,
                             Qt::KeyboardModifiers mods = Qt::NoModifier);
  static void StepSmokeEdgeScrollTick(CanvasWidget* w);
  static void StepSmokeDoubleClick(CanvasWidget* w, QPointF world_pos,
                                   Qt::KeyboardModifiers mods = Qt::NoModifier);
  static bool StepSmokeDropMime(CanvasWidget* w, QPointF world_pos,
                                const QMimeData* mime);
  static QPointF StepSmokeScreenToWorld(const CanvasWidget* w,
                                        QPointF screen_pos);
  static void StepSmokeFocusOut(CanvasWidget* w);
  static void StepSmokeContextMenu(CanvasWidget* w, QPointF world_pos);
  static bool StepSmokeHitTestWire(const CanvasWidget* w, QPointF world_pos,
                                   localroute::Id* out_conn_id);
  static std::vector<localroute::Id> MarqueeBlockOrder(const CanvasWidget& w) {
    std::vector<localroute::Id> ids;
    if (const auto* marquee = w.Gesture<CanvasWidget::MarqueeSession>()) {
      for (const auto& e : marquee->enter_order) {
        if (e.kind == CanvasWidget::MarqueeEntry::Kind::kBlock)
          ids.push_back(e.id);
      }
    }
    return ids;
  }
  static void MarkCachedRoutePending(CanvasWidget* w, localroute::Id id) {
    w->scene_.routing.route_cache.at(w->scene_.routing.route_cache_index.at(id))
        .status = localroute::Status::kPending;
  }
  static localroute::Rect StepSmokeCachedRouteBounds(const CanvasWidget* w,
                                                     localroute::Id conn_id);
  static bool StepSmokeHealFirst(CanvasWidget* w);
  static void StepSmokeStartFormatPainter(CanvasWidget* w,
                                          localroute::Id source_block_id);
  static void StepSmokeStartTrace(CanvasWidget* w, localroute::Id conn_id,
                                  bool to_source);
  static std::size_t StepSmokeAreaCount(const CanvasWidget* w);
  static void StepSmokeActionBarCommand(CanvasWidget* w,
                                        const QString& action_id);
};
