// Mouse release, double-click, and live rubber-band marquee selection.
// Finalizes drags via FinishBlockDrag/CommitActiveDrag and opens inline edits.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <QColorDialog>
#include <QContextMenuEvent>
#include <QCursor>
#include <QDragEnterEvent>
#include <QDragLeaveEvent>
#include <QDragMoveEvent>
#include <QDropEvent>
#include <QFocusEvent>
#include <QInputDialog>
#include <QKeyEvent>
#include <QMenu>
#include <QMimeData>
#include <QMouseEvent>
#include <QMoveEvent>
#include <QNativeGestureEvent>
#include <QShowEvent>
#include <QWheelEvent>
#include <QtGlobal>
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "canvas/core/config_service.h"
#include "canvas_cursors.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas::core;

using namespace canvas_geometry;

void CanvasWidget::UpdateRubberBandLiveSelection() {
  const bool is_drag =
      (std::abs(drag_current_world_.x() - drag_start_world_.x()) * zoom_ >=
           3.0 ||
       std::abs(drag_current_world_.y() - drag_start_world_.y()) * zoom_ >=
           3.0);
  if (!is_drag) {
    marquee_enter_order_.clear();
    if (marquee_additive_) {
      selected_blocks_ = marquee_base_blocks_;
      highlighted_conns_ = marquee_base_conns_;
      selected_dangling_ids_ = marquee_base_dangling_;
      selected_annotations_ = marquee_base_annotations_;
      selected_area_ids_ = marquee_base_areas_;
      selected_area_id_ = marquee_base_area_id_;
      reference_kind_ = marquee_base_ref_kind_;
      reference_block_id_ = marquee_base_ref_block_id_;
      reference_conn_id_ = marquee_base_ref_conn_id_;
      has_last_signal_click_ = marquee_base_has_last_sig_click_;
      last_signal_click_world_ = marquee_base_last_sig_click_world_;
      last_signal_click_conn_id_ = marquee_base_last_sig_click_conn_id_;
    } else {
      ClearAllSelectionSets();
    }
    return;
  }

  const localroute::Rect sel_box{
      std::min(drag_start_world_.x(), drag_current_world_.x()),
      std::min(drag_start_world_.y(), drag_current_world_.y()),
      std::max(drag_start_world_.x(), drag_current_world_.x()),
      std::max(drag_start_world_.y(), drag_current_world_.y())};
  const auto& view = ActiveView();
  const auto& all_blocks = view.all_blocks();
  const auto& all_conns = view.all_conns();
  const auto& routes = view.all_routes();

  std::unordered_set<localroute::Id> cur_blocks;
  std::vector<std::pair<double, localroute::Id>> hit_block_dists;
  for (localroute::Id id : view.QueryBlocks(sel_box)) {
    const localroute::Rect& block = view.block(id).rect;
    const bool contains = block.l >= sel_box.l && block.t >= sel_box.t &&
                          block.r <= sel_box.r && block.b <= sel_box.b;
    if (interaction_config_.block_selection ==
                MarqueeSelectionPolicy::kContainment
            ? contains
            : block.Intersects(sel_box)) {
      cur_blocks.insert(id);
      const double dx = std::max(
          {block.l - drag_start_world_.x(), drag_start_world_.x() - block.r,
           0.0});
      const double dy = std::max(
          {block.t - drag_start_world_.y(), drag_start_world_.y() - block.b,
           0.0});
      hit_block_dists.emplace_back(dx * dx + dy * dy, id);
    }
  }

  const bool contain_wire = interaction_config_.wire_selection ==
                            MarqueeSelectionPolicy::kContainment;
  // The closed marquee is convex. All vertices inside is both necessary and
  // sufficient, including diagonal segments and paths that leave and return.
  auto inside = [&](localroute::Point p) {
    return p.x >= sel_box.l && p.x <= sel_box.r && p.y >= sel_box.t &&
           p.y <= sel_box.b;
  };
  std::unordered_set<localroute::Id> cur_conns;
  std::vector<std::pair<double, localroute::Id>> hit_conn_dists;
  for (localroute::Id cid : route_spatial_index_.Query(sel_box)) {
    const auto idx_it = route_cache_index_.find(cid);
    if (idx_it == route_cache_index_.end()) continue;
    const CachedRoute& entry = route_cache_[idx_it->second];
    if (!entry.bounds.Intersects(sel_box)) continue;
    bool hit_wire = false;
    double best_d2 = std::numeric_limits<double>::max();
    const auto rit = routes.find(entry.id);
    if (entry.status == localroute::Status::kPending ||
        rit == routes.end() || rit->second.points.size() < 2) {
      const auto cit = all_conns.find(entry.id);
      if (cit != all_conns.end()) {
        const localroute::Point a =
            PinPos(all_blocks.at(cit->second.src), cit->second.sp);
        const localroute::Point b =
            PinPos(all_blocks.at(cit->second.dst), cit->second.dp);
        // The pending preview's optional corner is (b.x, a.y).
        if (contain_wire && (!inside(a) || !inside(b))) continue;
        auto seg_hit = [&](localroute::Point p0, localroute::Point p1) {
          const bool ok =
              contain_wire || SegmentIntersectsRect(p0, p1, sel_box);
          if (ok) {
            best_d2 = std::min(
                best_d2, PointToSegDistSq(drag_start_world_, QPointF(p0.x, p0.y),
                                          QPointF(p1.x, p1.y)));
          }
          return ok;
        };
        if (a.x == b.x || a.y == b.y) {
          hit_wire = seg_hit(a, b);
        } else {
          const localroute::Point corner{b.x, a.y};
          // Both legs can enter at once. The second may be closer to
          // the origin even if the first has already established a hit.
          const bool first_hit = seg_hit(a, corner);
          hit_wire = seg_hit(corner, b) || first_hit;
        }
      }
    } else {
      const auto& pts = rit->second.points;
      if (contain_wire && !std::all_of(pts.begin(), pts.end(), inside))
        continue;
      for (std::size_t j = 1; j < pts.size(); ++j) {
        const localroute::Point& p0 = pts[j - 1];
        const localroute::Point& p1 = pts[j];
        if (contain_wire || SegmentIntersectsRect(p0, p1, sel_box)) {
          hit_wire = true;
          best_d2 = std::min(
              best_d2, PointToSegDistSq(drag_start_world_, QPointF(p0.x, p0.y),
                                        QPointF(p1.x, p1.y)));
        }
      }
    }
    if (hit_wire) {
      cur_conns.insert(entry.id);
      hit_conn_dists.emplace_back(best_d2, entry.id);
    }
  }

  std::unordered_set<localroute::Id> cur_dangling;
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    if (d.points.size() < 2) continue;
    double dx_s = 0.0;
    double dy_s = 0.0;
    if (!d.is_branch_anchor) {
      const auto bit = all_blocks.find(d.attached_block_id);
      if (bit != all_blocks.end()) {
        const localroute::Point pin = PinPos(bit->second, d.attached_pin_id);
        const localroute::Point anchor =
            d.attached_at_start ? d.points.front() : d.points.back();
        dx_s = pin.x - anchor.x;
        dy_s = pin.y - anchor.y;
      }
    }
    auto displayed = [&](localroute::Point p) {
      return localroute::Point{p.x + dx_s, p.y + dy_s};
    };
    if (contain_wire) {
      if (std::all_of(
              d.points.begin(), d.points.end(),
              [&](localroute::Point p) { return inside(displayed(p)); })) {
        cur_dangling.insert(d.id);
      }
      continue;
    }
    for (std::size_t j = 1; j < d.points.size(); ++j) {
      if (SegmentIntersectsRect(displayed(d.points[j - 1]),
                                displayed(d.points[j]), sel_box)) {
        cur_dangling.insert(d.id);
        break;
      }
    }
  }

  std::unordered_set<localroute::Id> cur_annotations;
  std::unordered_set<localroute::Id> cur_areas;
  localroute::Id cur_first_area = 0;
  for (const CanvasAnnotation& a : canvas_model_.annotations()) {
    const bool contains = a.rect.l >= sel_box.l && a.rect.t >= sel_box.t &&
                          a.rect.r <= sel_box.r && a.rect.b <= sel_box.b;
    if (a.kind == CanvasAnnotationKind::kArea) {
      if (contains) {
        cur_areas.insert(a.id);
        if (cur_first_area == 0) cur_first_area = a.id;
      }
    } else if (interaction_config_.block_selection ==
                       MarqueeSelectionPolicy::kContainment
                   ? contains
                   : a.rect.Intersects(sel_box)) {
      cur_annotations.insert(a.id);
    }
  }

  // Combine base selection (for Shift/Ctrl additive) + live marquee hits.
  if (marquee_additive_) {
    selected_blocks_ = marquee_base_blocks_;
    highlighted_conns_ = marquee_base_conns_;
    selected_dangling_ids_ = marquee_base_dangling_;
    selected_annotations_ = marquee_base_annotations_;
    selected_area_ids_ = marquee_base_areas_;
    selected_area_id_ = marquee_base_area_id_;
  } else {
    selected_blocks_.clear();
    highlighted_conns_.clear();
    selected_dangling_ids_.clear();
    selected_annotations_.clear();
    selected_area_ids_.clear();
    selected_area_id_ = 0;
  }
  selected_blocks_.insert(cur_blocks.begin(), cur_blocks.end());
  highlighted_conns_.insert(cur_conns.begin(), cur_conns.end());
  selected_dangling_ids_.insert(cur_dangling.begin(), cur_dangling.end());
  selected_annotations_.insert(cur_annotations.begin(), cur_annotations.end());
  selected_area_ids_.insert(cur_areas.begin(), cur_areas.end());
  if (selected_area_id_ == 0) selected_area_id_ = cur_first_area;
  has_last_signal_click_ = false;
  last_signal_click_conn_id_ = 0;

  // Remove survivors from the temporary hit sets as we prune the order.
  // This separates block/wire ID spaces and ignores the additive base. The
  // remaining IDs are fresh arrivals, with distances in original query order.
  marquee_enter_order_.erase(
      std::remove_if(marquee_enter_order_.begin(), marquee_enter_order_.end(),
                     [&](const MarqueeEntry& e) {
                       return e.kind == MarqueeEntry::Kind::kBlock
                                  ? cur_blocks.erase(e.id) == 0
                                  : cur_conns.erase(e.id) == 0;
                     }),
      marquee_enter_order_.end());

  // Append newly entered blocks/conns ordered by distance from marquee origin.
  struct NewEntry {
    double dist_sq = 0.0;
    MarqueeEntry entry;
  };
  std::vector<NewEntry> new_entries;
  new_entries.reserve(cur_blocks.size() + cur_conns.size());
  for (const auto& bd : hit_block_dists) {
    if (cur_blocks.count(bd.second)) {
      new_entries.push_back(
          {bd.first, {MarqueeEntry::Kind::kBlock, bd.second}});
    }
  }
  for (const auto& cd : hit_conn_dists) {
    if (cur_conns.count(cd.second)) {
      new_entries.push_back({cd.first, {MarqueeEntry::Kind::kConn, cd.second}});
    }
  }
  std::sort(new_entries.begin(), new_entries.end(),
            [](const NewEntry& a, const NewEntry& b) {
              // Pairwise epsilon ties can form a cycle across three hits.
              if (a.dist_sq != b.dist_sq) {
                return a.dist_sq < b.dist_sq;
              }
              if (a.entry.kind != b.entry.kind) {
                return static_cast<int>(a.entry.kind) <
                       static_cast<int>(b.entry.kind);
              }
              return a.entry.id < b.entry.id;
            });
  for (const NewEntry& ne : new_entries) {
    marquee_enter_order_.push_back(ne.entry);
  }

  const bool marquee_had_base_selection =
      marquee_additive_ &&
      (!marquee_base_blocks_.empty() || !marquee_base_conns_.empty() ||
       !marquee_base_dangling_.empty() || !marquee_base_annotations_.empty() ||
       !marquee_base_areas_.empty());
  if (marquee_had_base_selection) {
    if (marquee_base_ref_kind_ != ReferenceSelectionKind::kNone) {
      reference_kind_ = marquee_base_ref_kind_;
      reference_block_id_ = marquee_base_ref_block_id_;
      reference_conn_id_ = marquee_base_ref_conn_id_;
      ReconcileReferenceSelection();
    } else {
      ClearReferenceSelection();
    }
  } else if (!marquee_enter_order_.empty()) {
    const MarqueeEntry& first = marquee_enter_order_.front();
    if (first.kind == MarqueeEntry::Kind::kBlock) {
      SetReferenceBlock(first.id);
    } else {
      SetReferenceConn(first.id);
    }
  } else {
    ClearReferenceSelection();
    ReconcileReferenceSelection();
  }
}

void CanvasWidget::mouseReleaseEvent(QMouseEvent* event) {
  edge_scroll_timer_.stop();
  if (event->button() == Qt::RightButton &&
      drag_kind_ == DragKind::kRightPress) {
    drag_kind_ = DragKind::kNone;
    drag_button_ = Qt::NoButton;
    const bool suppressed = right_drag_exceeded_;
    right_drag_exceeded_ = false;
    if (!suppressed) {
      QContextMenuEvent context_event(QContextMenuEvent::Mouse, event->pos(),
                                      mapToGlobal(event->pos()));
      contextMenuEvent(&context_event);
    }
    return;
  }
  if (drag_kind_ != DragKind::kNone && drag_kind_ != DragKind::kPan &&
      drag_button_ != Qt::NoButton && event->button() != drag_button_) {
    return;
  }
  if (drag_kind_ == DragKind::kResizeBlock &&
      event->button() == Qt::LeftButton) {
    drag_button_ = Qt::NoButton;
    FinishBlockResize();
    return;
  }
  if (drag_kind_ == DragKind::kMoveSubsystemPort &&
      event->button() == Qt::LeftButton) {
    UpdateSubsystemPortMove(event->pos());
    FinishSubsystemPortMove();
    return;
  }
  if (drag_kind_ == DragKind::kReattachEndpoint &&
      event->button() == Qt::LeftButton) {
    drag_button_ = Qt::NoButton;
    FinishReattachEndpointDrag(event->pos());
    return;
  }
  if (drag_kind_ == DragKind::kDragDanglingEndpoint &&
      event->button() == Qt::LeftButton) {
    drag_button_ = Qt::NoButton;
    FinishDragDanglingEndpoint(event->pos());
    return;
  }
  if (drag_kind_ == DragKind::kMoveVertex &&
      event->button() == Qt::LeftButton) {
    drag_button_ = Qt::NoButton;
    FinishVertexDrag();
    return;
  }
  if (drag_kind_ == DragKind::kLinkAnnotation &&
      event->button() == Qt::LeftButton) {
    const auto* link = Gesture<AnnotationLinkSession>();
    const localroute::Id aid = link ? link->source : 0;
    CancelActiveDrag();
    if (aid == 0) return;
    const QPointF rel_w = ScreenToWorld(event->pos());
    const localroute::Id hit_blk = HitTestBlock(rel_w);
    if (hit_blk != std::numeric_limits<localroute::Id>::max()) {
      AddAnnotationConnector(aid, hit_blk, 0);
    } else if (HitTestAnnotation(rel_w, false) == 0) {
      const localroute::Id hit_area = HitTestAnnotation(rel_w, true);
      if (hit_area != 0 && hit_area != aid) {
        AddAnnotationConnector(aid, 0, hit_area);
      }
    }
    return;
  }
  if ((drag_kind_ == DragKind::kMoveArea ||
       drag_kind_ == DragKind::kMoveAnnotation ||
       drag_kind_ == DragKind::kMoveLabel) &&
      event->button() == Qt::LeftButton) {
    drag_button_ = Qt::NoButton;
    CommitActiveDrag();
    return;
  }
  if (drag_kind_ == DragKind::kZoomBox && event->button() == Qt::LeftButton) {
    drag_kind_ = DragKind::kNone;
    const QRectF wr = QRectF(drag_start_world_, drag_current_world_).normalized();
    if (wr.width() > 8.0 && wr.height() > 8.0) {
      zoom_ = std::clamp(
          std::min(width() / wr.width(), height() / wr.height()) * 0.92,
          interaction_config_.minimum_zoom, interaction_config_.maximum_zoom);
      pan_offset_ = QPointF(width() * 0.5 - wr.center().x() * zoom_,
                            height() * 0.5 - wr.center().y() * zoom_);
      UpdateViewportPriority();
      emit StatusChanged();
    }
    palette_tool_ = PaletteTool::kPointer;
    if (editor_palette_) editor_palette_->SetActiveTool(PaletteTool::kPointer);
    setCursor(Qt::ArrowCursor);
    update();
    return;
  }
  if (drag_kind_ == DragKind::kCreateAreaBox &&
      event->button() == Qt::LeftButton) {
    drag_kind_ = DragKind::kNone;
    const QRectF wr = QRectF(drag_start_world_, drag_current_world_).normalized();
    if (wr.width() >= 20.0 && wr.height() >= 20.0 &&
        CheckIdCapacity(next_annotation_id_)) {
      CanvasAnnotation area;
      area.id = next_annotation_id_++;
      area.kind = CanvasAnnotationKind::kArea;
      area.rect = {wr.left(), wr.top(), wr.right(), wr.bottom()};
      area.text = "Area";
      area.z_order = canvas_model_.NextZOrder();
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kModifyAnnotations;
      cmd.before_annotations = canvas_model_.annotations();
      canvas_model_.annotations().push_back(std::move(area));
      cmd.after_annotations = canvas_model_.annotations();
      PushEditPayload(std::move(cmd), QStringLiteral("Create Area"));
    }
    palette_tool_ = PaletteTool::kPointer;
    if (editor_palette_) editor_palette_->SetActiveTool(PaletteTool::kPointer);
    setCursor(Qt::ArrowCursor);
    update();
    return;
  }
  if (drag_kind_ == DragKind::kMinimapPan &&
      event->button() == Qt::LeftButton) {
    drag_kind_ = DragKind::kNone;
    if (render_state_.minimap.dirty && !minimap_refresh_timer_.isActive()) {
      update();
    }
    return;
  }
  if (drag_kind_ == DragKind::kHudDrag && event->button() == Qt::LeftButton) {
    drag_kind_ = DragKind::kNone;
    active_gesture_.emplace<std::monostate>();
    UpdateIdleCursor(event->pos(), event->modifiers());
    update();
    return;
  }
  if (drag_kind_ == DragKind::kPan) {
    if (event->button() == pan_button_) {
      drag_kind_ = DragKind::kNone;
      pan_button_ = Qt::NoButton;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      if (render_state_.minimap.dirty && !minimap_refresh_timer_.isActive()) {
        update();
      }
    }
    return;
  }
  if ((event->button() != Qt::LeftButton &&
       event->button() != Qt::RightButton) ||
      drag_kind_ == DragKind::kNone) {
    return;
  }

  if (drag_kind_ == DragKind::kWiring) {
    drag_kind_ = DragKind::kNone;
    setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
    PinHit target = hover_pin_;
    const BranchTargetHit branch_hit = hover_branch_target_;
    BusbarAttachTarget busbar_hit = hover_busbar_target_;
    const localroute::Id dyn_bid = dynamic_plus_block_id_;
    hover_pin_ = PinHit{};
    hover_branch_target_ = BranchTargetHit{};
    hover_busbar_target_ = BusbarAttachTarget{};
    dynamic_plus_block_id_ = 0;
    if (ShouldSkipOppositeBusbarPin(wire_src_, target)) {
      target = PinHit{};
      if (!busbar_hit.valid) {
        busbar_hit = HitTestBusbarAttachTarget(event->pos(), wire_src_);
      }
    }

    if (!CheckIdCapacity(next_conn_id_)) {
      wire_src_ = PinHit{};
      update();
      return;
    }
    if (wire_src_.valid && wire_src_.pin_id == 0) {
      // Deferred new left input port drag-out from '+' glyph.
      const auto& view = ActiveView();
      const auto bit = view.all_blocks().find(wire_src_.block_id);
      if (bit != view.all_blocks().end()) {
        localroute::Id out_blk = 0;
        localroute::Id out_pin = 0;
        if (target.valid && target.block_id != wire_src_.block_id) {
          const auto tbit = view.all_blocks().find(target.block_id);
          if (tbit != view.all_blocks().end()) {
            for (const auto& p : tbit->second.pins) {
              if (p.id == target.pin_id &&
                  !IsInputPinSide(ClassifyPinSide(p))) {
                out_blk = target.block_id;
                out_pin = target.pin_id;
                break;
              }
            }
          }
        } else if (branch_hit.valid) {
          out_blk = branch_hit.src_block;
          out_pin = branch_hit.src_pin;
        }
        if (out_blk != 0 && out_pin != 0) {
          int l = 0, r = 0, t = 0, b = 0;
          for (const auto& p : bit->second.pins) {
            switch (ClassifyPinSide(p)) {
              case PinSide::kLeft: ++l; break;
              case PinSide::kRight: ++r; break;
              case PinSide::kTop: ++t; break;
              case PinSide::kBottom: ++b; break;
            }
          }
          undo_stack_->beginMacro(QStringLiteral("Connect to New Input Port"));
          SetBlockPorts(wire_src_.block_id, l + 1, r, t, b);
          localroute::Id newest_left = 0;
          if (const auto ubit = ActiveView().all_blocks().find(wire_src_.block_id);
              ubit != ActiveView().all_blocks().end()) {
            for (const auto& p : ubit->second.pins) {
              if (ClassifyPinSide(p) == PinSide::kLeft) {
                newest_left = std::max(newest_left, p.id);
              }
            }
          }
          if (newest_left != 0) {
            AddWire(out_blk, out_pin, wire_src_.block_id, newest_left);
          }
          undo_stack_->endMacro();
        }
      }
      wire_src_ = PinHit{};
      update();
      return;
    }

    if (wire_src_.valid && target.valid && ArePinsCompatible(wire_src_, target)) {
      bool src_is_in = false;
      for (const auto& p : ActiveView().block(wire_src_.block_id).pins) {
        if (p.id == wire_src_.pin_id) {
          src_is_in = IsInputPinSide(ClassifyPinSide(p));
          break;
        }
      }
      if (src_is_in) {
        AddWire(target.block_id, target.pin_id, wire_src_.block_id,
                wire_src_.pin_id);
      } else {
        AddWire(wire_src_.block_id, wire_src_.pin_id, target.block_id,
                target.pin_id);
      }
    } else if (wire_src_.valid && busbar_hit.valid) {
      (void)ConnectPinToBusbarDynamicPort(wire_src_.block_id, wire_src_.pin_id,
                                          busbar_hit);
    } else if (wire_src_.valid && branch_hit.valid &&
               ArePinsCompatible(
                   PinHit{true, branch_hit.src_block, branch_hit.src_pin, {}},
                   wire_src_)) {
      // Branch Gesture #3 committed: reverse drag from input port to wire!
      AddWire(branch_hit.src_block, branch_hit.src_pin, wire_src_.block_id,
              wire_src_.pin_id);
    } else if (wire_src_.valid && dyn_bid != 0) {
      // Multi-input left edge '+' drop -> add new left input port and connect.
      const auto& view = ActiveView();
      if (view.all_blocks().count(dyn_bid)) {
        const localroute::Block old_blk = view.block(dyn_bid);
        int l = 0, r = 0, t = 0, b = 0;
        for (const auto& p : old_blk.pins) {
          switch (ClassifyPinSide(p)) {
            case PinSide::kLeft: ++l; break;
            case PinSide::kRight: ++r; break;
            case PinSide::kTop: ++t; break;
            case PinSide::kBottom: ++b; break;
          }
        }
        undo_stack_->beginMacro(QStringLiteral("Connect to New Input Port"));
        SetBlockPorts(dyn_bid, l + 1, r, t, b);
        const auto& updated_pins = ActiveView().block(dyn_bid).pins;
        localroute::Id newest_left = 0;
        for (const auto& p : updated_pins) {
          if (ClassifyPinSide(p) == PinSide::kLeft) {
            newest_left = std::max(newest_left, p.id);
          }
        }
        if (newest_left != 0) {
          AddWire(wire_src_.block_id, wire_src_.pin_id, dyn_bid, newest_left);
        }
        undo_stack_->endMacro();
      }
    } else if (wire_src_.valid) {
      const QPointF origin =
          WorldToScreen(QPointF(wire_src_.world_pos.x, wire_src_.world_pos.y));
      const QPointF release_delta = event->pos() - origin;
      const double drag_threshold = QApplication::startDragDistance();
      if (release_delta.x() * release_delta.x() +
              release_delta.y() * release_delta.y() <
          drag_threshold * drag_threshold) {
        // Click-to-connect (PortClickConnect) activation!
        StartPortClickConnect(wire_src_);
        wire_src_ = PinHit{};
        return;
      }
      bool is_branch_anchor = false;
      const auto bit = ActiveView().all_blocks().find(wire_src_.block_id);
      if (bit != ActiveView().all_blocks().end()) {
        const localroute::Point pp = PinPos(bit->second, wire_src_.pin_id);
        is_branch_anchor =
            std::hypot(wire_src_.world_pos.x - pp.x,
                       wire_src_.world_pos.y - pp.y) > 0.5;
      }
      CreateDanglingFromDrag(wire_src_, ScreenToWorld(event->pos()),
                             is_branch_anchor);
    } else {
      update();
    }
    wire_src_ = PinHit{};
    return;
  }

  if (drag_kind_ == DragKind::kRubberBand) {
    UpdateRubberBandLiveSelection();
    const bool is_drag =
        (std::abs(drag_current_world_.x() - drag_start_world_.x()) * zoom_ >=
             3.0 ||
         std::abs(drag_current_world_.y() - drag_start_world_.y()) * zoom_ >=
             3.0);
    if (is_drag && selected_blocks_.empty() && highlighted_conns_.empty() &&
        selected_dangling_ids_.empty() && selected_area_ids_.empty() &&
        selected_annotations_.empty()) {
      has_empty_box_cue_ = true;
      empty_box_world_rect_ = {
          std::min(drag_start_world_.x(), drag_current_world_.x()),
          std::min(drag_start_world_.y(), drag_current_world_.y()),
          std::max(drag_start_world_.x(), drag_current_world_.x()),
          std::max(drag_start_world_.y(), drag_current_world_.y())};
    } else {
      has_empty_box_cue_ = false;
    }
    marquee_enter_order_.clear();
    marquee_base_blocks_.clear();
    marquee_base_conns_.clear();
    marquee_base_dangling_.clear();
    marquee_base_annotations_.clear();
    marquee_base_areas_.clear();
    marquee_base_area_id_ = 0;
    marquee_base_ref_kind_ = ReferenceSelectionKind::kNone;
    marquee_base_ref_block_id_ = 0;
    marquee_base_ref_conn_id_ = 0;
    drag_kind_ = DragKind::kNone;
    UpdateViewportPriority();
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  if (drag_kind_ == DragKind::kMoveSegment) {
    // Qt can coalesce mouse moves before release.
    UpdateOrthogonalSegmentDrag(event->pos(), event->modifiers());
    if (drag_kind_ == DragKind::kMoveSegment) {
      FinishSegmentDrag(/*allow_click=*/true);
    }
    return;
  }

  if (drag_kind_ == DragKind::kMoveBlocks) {
    drag_button_ = Qt::NoButton;
    if (goto_tear_off_active_) {
      const localroute::Id src_id = goto_tear_off_source_id_;
      goto_tear_off_active_ = false;
      goto_tear_off_source_id_ = 0;
      drag_kind_ = DragKind::kNone;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      const QPointF drop_world = ScreenToWorld(event->pos());
      if ((drop_world - drag_start_world_).manhattanLength() >= 12.0) {
        (void)CreatePairedFromForGoto(src_id, drop_world);
      }
      update();
      return;
    }
    if (shift_click_toggle_pending_) {
      const localroute::Id toggle_id = shift_click_block_;
      shift_click_toggle_pending_ = false;
      shift_click_block_ = 0;
      bool moved_any = shift_disconnect_performed_;
      const auto& view_blocks = ActiveView().all_blocks();
      for (const auto& kv : drag_initial_rects_) {
        const auto bit = view_blocks.find(kv.first);
        if (bit == view_blocks.end()) continue;
        if (std::abs(bit->second.rect.l - kv.second.l) > 1e-6 ||
            std::abs(bit->second.rect.t - kv.second.t) > 1e-6) {
          moved_any = true;
          break;
        }
      }
      if (!moved_any && selected_blocks_.count(toggle_id) &&
          selected_blocks_.size() > 1) {
        selected_blocks_.erase(toggle_id);
        ReconcileReferenceSelection();
        emit SelectionChanged();
      }
    }
    // Check Ctrl+Click auto-connect (when mouse didn't move past drag
    // threshold, user held Ctrl, and clicked a different block than already
    // selected source(s)).
    if (ctrl_dup_armed_ && !ctrl_click_was_selected_ &&
        !selected_blocks_.empty() &&
        !selected_blocks_.count(ctrl_click_block_) &&
        TryAutoConnectBlocks(ctrl_click_block_)) {
      ctrl_dup_armed_ = false;
      drag_kind_ = DragKind::kNone;
      drag_initial_rects_.clear();
      drag_initial_routes_.clear();
      drag_duplicate_ = false;
      return;
    }
    FinishBlockDrag();
  }
}

void CanvasWidget::mouseDoubleClickEvent(QMouseEvent* event) {
  if ((hud_visible_ && HudRect().contains(event->pos())) ||
      (ShouldShowMinimap() && MinimapRect().contains(event->pos()))) {
    event->accept();
    return;
  }
  if (event->button() != Qt::LeftButton) return;
  pressed_already_single_selected_block_ = false;
  pressed_single_block_id_ = 0;

  // 1) Dangling wire endpoint circle double-click -> contextual Quick Insert.
  localroute::Id dangling_id = 0;
  if (HitTestDanglingEndpoint(event->pos(), &dangling_id)) {
    if (click_connect_active_) {
      CancelPortClickConnect();
    }
    BeginQuickInsert(event->pos(), dangling_id);
    event->accept();
    return;
  }

  // 2) Block double-click (prioritized before wires): Subsystem navigation
  //    (current / Ctrl new tab / Shift new window) or inline main parameter /
  //    block name edit.
  const QPointF world = ScreenToWorld(event->pos());
  const localroute::Id block_id = HitTestBlock(world);
  if (block_id != std::numeric_limits<localroute::Id>::max()) {
    CanvasBlockState* block = canvas_model_.FindBlock(block_id);
    if (block) {
      if (block->shape == BlockShape::kSubsystem ||
          block->shape == BlockShape::kModelReference) {
        if (event->modifiers() & Qt::ControlModifier) {
          emit OpenSubsystemInNewTabRequested(block_id);
          event->accept();
          return;
        }
        if (event->modifiers() & Qt::ShiftModifier) {
          emit OpenSubsystemInNewWindowRequested(block_id);
          event->accept();
          return;
        }
        if (EnterSubsystem(block_id)) {
          event->accept();
          return;
        }
      }
      if (!block->main_parameter.empty()) {
        const localroute::Rect& r = ActiveView().block(block_id).rect;
        BeginInlineEdit(EditPayload::TextTarget::kBlockParameter, block_id,
                        WorldToScreen(QPointF((r.l + r.r) * 0.5, r.b + 6.0)),
                        block->main_parameter);
      } else {
        const localroute::Rect& rect = ActiveView().block(block_id).rect;
        const double y = block->name_placement == NamePlacement::kAbove
                             ? rect.t - 18.0
                             : rect.b + 2.0;
        BeginInlineEdit(EditPayload::TextTarget::kBlockName, block_id,
                        WorldToScreen(QPointF((rect.l + rect.r) * 0.5, y)),
                        block->name);
      }
      event->accept();
      return;
    }
  }

  // 3) Connected wire double-click -> inline Signal Name edit.
  localroute::Id conn_id = 0;
  if (HitTestWire(event->pos(), &conn_id)) {
    CanvasSignalState& signal = canvas_model_.EnsureSignal(conn_id);
    BeginInlineEdit(EditPayload::TextTarget::kSignalName, conn_id, event->pos(),
                    signal.name);
    event->accept();
    return;
  }

  // 4) Annotation / Area title double-click.
  const localroute::Id ann_id = HitTestAnnotation(world, true);
  if (ann_id != 0) {
    for (const CanvasAnnotation& a : canvas_model_.annotations()) {
      if (a.id == ann_id) {
        BeginInlineEdit(EditPayload::TextTarget::kAnnotationText, a.id,
                        WorldToScreen(QPointF(a.rect.l + 6.0, a.rect.t + 6.0)),
                        a.text, a.kind == CanvasAnnotationKind::kNote);
        event->accept();
        return;
      }
    }
  }

  // 5) Empty canvas double-click -> Quick Insert (Annotation first).
  BeginQuickInsert(event->pos(), 0, 0, true);
  event->accept();
}

