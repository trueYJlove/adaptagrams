// Dangling signal creation, wire-pair healing, block resize, and
// FinishBlockDrag.
// Co-locates FinishBlockDrag() with post-drag split/preconnect healing and
// Undo.
// See docs/guide/03_end_to_end_drag_journey.md
// See docs/guide/14_canvas_widgets_and_app.md

#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

#include "canvas_cursors.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas::core;

using namespace canvas_geometry;

CanvasDanglingSignal CanvasWidget::MakeDanglingSignal(
    const localroute::Conn& conn, bool attached_is_source,
    bool healing_prompt) {
  const auto& view = ActiveView();
  CanvasDanglingSignal signal;
  signal.id = scene_.routing.next_conn_id++;
  signal.z_order = canvas_model_.NextZOrder();
  signal.attached_block_id = attached_is_source ? conn.src : conn.dst;
  signal.attached_pin_id = attached_is_source ? conn.sp : conn.dp;
  signal.attached_at_start = true;
  signal.healing_prompt = healing_prompt;
  signal.is_output_free_end = attached_is_source;
  if (const auto* visual = canvas_model_.FindSignal(conn.id)) {
    signal.visual = *visual;
  }
  if (const auto route = view.all_routes().find(conn.id);
      route != view.all_routes().end() && route->second.points.size() >= 2) {
    signal.points = route->second.points;
  } else {
    signal.points = view.Preview(conn.id);
  }
  if (!attached_is_source) {
    std::reverse(signal.points.begin(), signal.points.end());
  }
  return signal;
}

void CanvasWidget::CreateDanglingFromDrag(const PinHit& src,
                                          const QPointF& end_world,
                                          bool is_branch_anchor) {
  const localroute::Point start = src.world_pos;
  const auto& all_blocks = ActiveView().all_blocks();
  const auto bit = all_blocks.find(src.block_id);
  const localroute::Pin* pin = nullptr;
  if (bit != all_blocks.end()) {
    for (const localroute::Pin& candidate : bit->second.pins) {
      if (candidate.id == src.pin_id) {
        pin = &candidate;
        break;
      }
    }
  }
  localroute::Point outward{1.0, 0.0};
  bool is_output = true;
  if (pin) {
    const PinSide side = ClassifyPinSide(*pin);
    outward = PinOutwardNormal(side);
    is_output = !IsInputPinSide(side);
  }
  const localroute::Point free_end{end_world.x(), end_world.y()};
  CanvasDanglingSignal dangling;
  dangling.id = scene_.routing.next_conn_id++;
  dangling.z_order = canvas_model_.NextZOrder();
  dangling.attached_block_id = src.block_id;
  dangling.attached_pin_id = src.pin_id;
  dangling.attached_at_start = true;
  dangling.is_output_free_end = is_output;
  dangling.is_branch_anchor = is_branch_anchor;
  if (is_branch_anchor) {
    dangling.points = {start};
    const localroute::Point bend{free_end.x, start.y};
    if (std::abs(bend.x - start.x) > 1e-6 ||
        std::abs(bend.y - start.y) > 1e-6) {
      dangling.points.push_back(bend);
    }
    if (std::abs(free_end.x - dangling.points.back().x) > 1e-6 ||
        std::abs(free_end.y - dangling.points.back().y) > 1e-6) {
      dangling.points.push_back(free_end);
    }
  } else {
    const double lead = interaction_config_.minimum_lead_out_world_px;
    const localroute::Point lead_end{start.x + outward.x * lead,
                                     start.y + outward.y * lead};
    const localroute::Point bend{free_end.x, lead_end.y};
    dangling.points = {start, lead_end};
    if (std::abs(bend.x - dangling.points.back().x) > 1e-6 ||
        std::abs(bend.y - dangling.points.back().y) > 1e-6) {
      dangling.points.push_back(bend);
    }
    if (std::abs(free_end.x - dangling.points.back().x) > 1e-6 ||
        std::abs(free_end.y - dangling.points.back().y) > 1e-6) {
      dangling.points.push_back(free_end);
    }
  }
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kAddItems;
  cmd.dangling_signals.push_back(dangling);
  canvas_model_.AddDanglingSignal(std::move(dangling));
  PushEditPayload(std::move(cmd), QStringLiteral("Draw Dangling Signal"));
  update();
}

void CanvasWidget::DisconnectBoundaryWiresForShift() {
  if (interaction_.block_drag.shift_disconnect_performed ||
      interaction_.block_drag.duplicate)
    return;
  interaction_.block_drag.shift_disconnect_performed = true;
  const auto& view = ActiveView();
  const auto& all_conns = view.all_conns();
  std::unordered_set<localroute::Id> moved;
  moved.reserve(interaction_.block_drag.initial_rects.size());
  for (const auto& entry : interaction_.block_drag.initial_rects) {
    moved.insert(entry.first);
  }
  std::unordered_set<localroute::Id> seen;
  std::vector<localroute::Id> disconnect_ids;
  for (const auto& entry : interaction_.block_drag.initial_rects) {
    for (localroute::Id cid : view.adjacent_conns(entry.first)) {
      if (!seen.insert(cid).second) continue;
      const auto cit = all_conns.find(cid);
      if (cit == all_conns.end()) continue;
      if ((moved.count(cit->second.src) != 0) !=
          (moved.count(cit->second.dst) != 0)) {
        disconnect_ids.push_back(cid);
      }
    }
  }
  if (!CheckIdCapacity(scene_.routing.next_conn_id, disconnect_ids.size()))
    return;
  std::sort(disconnect_ids.begin(), disconnect_ids.end());
  for (localroute::Id id : disconnect_ids) {
    const auto conn = ActiveView().all_conns().find(id);
    if (conn == ActiveView().all_conns().end()) continue;
    const bool source_moved = moved.count(conn->second.src) != 0;
    CanvasDanglingSignal dangling =
        MakeDanglingSignal(conn->second, !source_moved, false);
    interaction_.block_drag.shift_disconnected_conns.push_back(conn->second);
    if (const CanvasSignalState* visual = canvas_model_.FindSignal(id)) {
      interaction_.block_drag.shift_signal_visuals.emplace_back(id, *visual);
    }
    interaction_.block_drag.shift_dangling_signals.push_back(dangling);
    canvas_model_.AddDanglingSignal(std::move(dangling));
    interaction_.selection.highlighted_conns.erase(id);
    RemoveConnectorIncremental(id);
  }
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::CreateHealingPairsForDeletedBlock(
    localroute::Id block_id, const std::vector<localroute::Conn>& conns,
    EditPayload* cmd) {
  std::vector<localroute::Conn> incoming;
  std::vector<localroute::Conn> outgoing;
  for (const localroute::Conn& c : conns) {
    if (c.dst == block_id && c.src != block_id) incoming.push_back(c);
    if (c.src == block_id && c.dst != block_id) outgoing.push_back(c);
  }
  if (incoming.empty() || outgoing.empty()) {
    return;
  }
  const auto& view = ActiveView();
  const auto bit = view.all_blocks().find(block_id);
  localroute::Point gap_center{0.0, 0.0};
  if (bit != view.all_blocks().end()) {
    gap_center = {(bit->second.rect.l + bit->second.rect.r) * 0.5,
                  (bit->second.rect.t + bit->second.rect.b) * 0.5};
  }
  std::unordered_set<localroute::Id> used_stubs;
  const std::size_t pair_count = std::min(incoming.size(), outgoing.size());
  for (std::size_t i = 0; i < pair_count; ++i) {
    const localroute::Conn& cin = incoming[i];
    const localroute::Conn& cout = outgoing[i];
    if (IsBusbarBlock(cin.src) && IsBusbarBlock(cout.dst)) continue;
    CanvasDanglingSignal* stub_in = nullptr;
    CanvasDanglingSignal* stub_out = nullptr;
    for (CanvasDanglingSignal& d : cmd->dangling_signals) {
      if (used_stubs.count(d.id)) continue;
      if (d.is_output_free_end && d.attached_block_id == cin.src &&
          d.attached_pin_id == cin.sp && !stub_in) {
        stub_in = &d;
      } else if (!d.is_output_free_end && d.attached_block_id == cout.dst &&
                 d.attached_pin_id == cout.dp && !stub_out &&
                 (!stub_in || d.id != stub_in->id)) {
        stub_out = &d;
      }
    }
    if (!stub_in || !stub_out) continue;
    used_stubs.insert(stub_in->id);
    used_stubs.insert(stub_out->id);
    if (!canvas::core::PageIdCounters::CanAllocate(
            scene_.routing.next_healing_id))
      break;
    HealingPair hp;
    hp.id = scene_.routing.next_healing_id++;
    hp.stub_in_id = stub_in->id;
    hp.stub_out_id = stub_out->id;
    hp.src_block = cin.src;
    hp.src_pin = cin.sp;
    hp.dst_block = cout.dst;
    hp.dst_pin = cout.dp;
    hp.gap_center = gap_center;
    hp.visual = stub_in->visual;
    canvas_model_.healing_pairs().push_back(std::move(hp));
  }
}

bool CanvasWidget::HealSignalPair(localroute::Id healing_id) {
  if (GuardCanvasLocked()) return false;
  auto& pairs = canvas_model_.healing_pairs();
  const auto it = std::find_if(pairs.begin(), pairs.end(),
                               [&](const HealingPair& p) {
                                 return p.id == healing_id;
                               });
  if (it == pairs.end()) return false;
  const HealingPair hp = *it;
  const auto& blocks = ActiveView().all_blocks();
  if (!blocks.count(hp.src_block) || !blocks.count(hp.dst_block) ||
      (IsBusbarBlock(hp.src_block) && IsBusbarBlock(hp.dst_block))) {
    canvas_model_.ClearHealingPrompts();
    update();
    return false;
  }

  EditPayload cmd;
  if (!CheckIdCapacity(scene_.routing.next_conn_id)) return false;
  cmd.kind = EditPayload::Kind::kHealSignal;
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    if (d.id == hp.stub_in_id || d.id == hp.stub_out_id) {
      cmd.removed_dangling_signals.push_back(d);
    }
  }
  canvas_model_.RemoveDanglingSignal(hp.stub_in_id);
  canvas_model_.RemoveDanglingSignal(hp.stub_out_id);
  canvas_model_.ClearHealingPrompts();

  const localroute::Conn healed{scene_.routing.next_conn_id++, hp.src_block,
                                hp.src_pin, hp.dst_block, hp.dst_pin};
  canvas_model_.EnsureSignal(healed.id) = hp.visual;
  AddConnectorIncremental(healed);
  cmd.conns.push_back(healed);
  cmd.signal_visuals.emplace_back(healed.id, hp.visual);
  if (const auto rit = ActiveView().all_routes().find(healed.id);
      rit != ActiveView().all_routes().end()) {
    cmd.after_routes.emplace_back(healed.id, rit->second);
  }
  PushEditPayload(std::move(cmd), QStringLiteral("Signal Line Healing"));
  RefreshAfterIncrementalEdit();
  return true;
}

// Resides in canvas_wiring_heal.cc to stay co-located with post-drag
// split-on-wire / preconnect healing and Undo commit logic. Invoked both on
// normal mouse release (canvas_mouse_release.cc) and via CommitActiveDrag()
// in canvas_wiring_commit.cc.
// See docs/guide/03_end_to_end_drag_journey.md
void CanvasWidget::FinishBlockDrag() {
  interaction_.pointer.drag_kind = DragKind::kNone;
  interaction_.block_drag.active_guides.clear();
  setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                               : Qt::ArrowCursor);
  if (interaction_.block_drag.ctrl_dup_armed) {
    interaction_.block_drag.ctrl_dup_armed = false;
    interaction_.block_drag.initial_rects.clear();
    interaction_.block_drag.initial_routes.clear();
    interaction_.block_drag.split_preview = SplitTargetPreview{};
    interaction_.block_drag.preconnect_preview = PreconnectPreview{};
    interaction_.block_drag.duplicate = false;
    interaction_.block_drag.dup_prev_selected_blocks.clear();
    interaction_.block_drag.initial_annotations.clear();
    interaction_.block_drag.before_annotations_snapshot.clear();
    if (interaction_.block_drag.ctrl_click_was_selected) {
      interaction_.selection.blocks.erase(
          interaction_.block_drag.ctrl_click_block);
    } else {
      interaction_.selection.blocks.insert(
          interaction_.block_drag.ctrl_click_block);
    }
    UpdateViewportPriority();
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  const auto& view = ActiveView();
  if (mode_ == RouteMode::kSync && sync_router_) {
    QElapsedTimer timer;
    timer.start();
    const auto changed =
        sync_router_->RerouteConnectors(BoundaryDragConnectors(), true);
    double dx = 0.0;
    double dy = 0.0;
    if (!interaction_.block_drag.initial_rects.empty()) {
      const auto& initial = *interaction_.block_drag.initial_rects.begin();
      const auto it = view.all_blocks().find(initial.first);
      if (it != view.all_blocks().end()) {
        dx = it->second.rect.l - initial.second.l;
        dy = it->second.rect.t - initial.second.t;
      }
    }
    std::vector<localroute::Id> restored;
    RestoreInternalDragRoutes(dx, dy, &restored);
    render_state_.metrics.route_time_ms =
        static_cast<double>(timer.nsecsElapsed()) / 1e6;
    RecordRouteSample(render_state_.metrics.route_time_ms);
    std::vector<localroute::Id> changed_ids = changed;
    changed_ids.insert(changed_ids.end(), restored.begin(), restored.end());
    UpdateRouteCacheForIds(changed_ids);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Settle();
    std::vector<localroute::Id> updated;
    SafePollAsync(512, &updated);
    UpdateRouteCacheForIds(updated);
    EnsureAsyncTimerRunning();
  }

  const bool open_single_click_param =
      interaction_.selection.pressed_already_single_selected_block &&
      !interaction_.block_drag.has_pending_dup_cmd &&
      interaction_.selection.pressed_single_block_id != 0;
  const localroute::Id single_click_bid =
      interaction_.selection.pressed_single_block_id;
  interaction_.selection.pressed_already_single_selected_block = false;
  interaction_.selection.pressed_single_block_id = 0;

  if (interaction_.block_drag.has_pending_dup_cmd) {
    interaction_.block_drag.has_pending_dup_cmd = false;
    interaction_.block_drag.dup_prev_selected_blocks.clear();
    for (auto& blk : interaction_.block_drag.pending_dup_cmd.blocks) {
      if (view.all_blocks().count(blk.id)) {
        blk.rect = view.block(blk.id).rect;
      }
    }
    for (const auto& c : interaction_.block_drag.pending_dup_cmd.conns) {
      if (const auto rit = view.all_routes().find(c.id);
          rit != view.all_routes().end()) {
        interaction_.block_drag.pending_dup_cmd.after_routes.emplace_back(
            c.id, rit->second);
      }
    }
    PushEditPayload(std::move(interaction_.block_drag.pending_dup_cmd),
                    QStringLiteral("Duplicate Blocks"));
    interaction_.block_drag.pending_dup_cmd = EditPayload{};
    emit HierarchyChanged();
  } else {
    EditPayload move_cmd;
    move_cmd.kind = EditPayload::Kind::kMoveBlocks;
    move_cmd.before_routes = interaction_.block_drag.initial_routes;
    move_cmd.conns = interaction_.block_drag.shift_disconnected_conns;
    move_cmd.signal_visuals = interaction_.block_drag.shift_signal_visuals;
    move_cmd.dangling_signals = interaction_.block_drag.shift_dangling_signals;
    bool any_moved = false;
    for (const auto& kv : interaction_.block_drag.initial_rects) {
      if (!view.all_blocks().count(kv.first)) continue;
      const localroute::Rect after_r = view.block(kv.first).rect;
      if (std::abs(after_r.l - kv.second.l) > 1e-6 ||
          std::abs(after_r.t - kv.second.t) > 1e-6 ||
          std::abs(after_r.r - kv.second.r) > 1e-6 ||
          std::abs(after_r.b - kv.second.b) > 1e-6) {
        any_moved = true;
      }
      move_cmd.before_rects.push_back(kv);
      move_cmd.after_rects.emplace_back(kv.first, after_r);
    }
    if (!interaction_.block_drag.initial_annotations.empty()) {
      for (const auto& init : interaction_.block_drag.initial_annotations) {
        for (const CanvasAnnotation& cur : canvas_model_.annotations()) {
          if (cur.id != init.first) continue;
          if (std::abs(cur.rect.l - init.second.l) > 1e-6 ||
              std::abs(cur.rect.t - init.second.t) > 1e-6) {
            any_moved = true;
          }
          break;
        }
      }
    }
    if (any_moved) {
      if (interaction_.block_drag.initial_rects.size() == 1) {
        const localroute::Id bid =
            interaction_.block_drag.initial_rects.begin()->first;
        (void)CommitSplitOnWireIfActive(bid, &move_cmd);
        (void)CommitPreconnectIfActive(bid, &move_cmd);
      }
      for (const auto& route : move_cmd.before_routes) {
        const auto it = ActiveView().all_routes().find(route.first);
        if (it != ActiveView().all_routes().end() &&
            it->second.status != localroute::Status::kPending) {
          move_cmd.after_routes.emplace_back(route.first, it->second);
        }
      }
      if (!interaction_.block_drag.before_annotations_snapshot.empty()) {
        move_cmd.before_annotations =
            interaction_.block_drag.before_annotations_snapshot;
        move_cmd.after_annotations = canvas_model_.annotations();
      }
      PushEditPayload(std::move(move_cmd), QStringLiteral("Move Blocks"));
    } else if (open_single_click_param && !has_inline_editor()) {
      const CanvasBlockState* vis = canvas_model_.FindBlock(single_click_bid);
      const auto bit = view.all_blocks().find(single_click_bid);
      if (vis && vis->supports_inline_value &&
          vis->shape != BlockShape::kSubsystem &&
          vis->shape != BlockShape::kModelReference &&
          bit != view.all_blocks().end()) {
        const localroute::Rect& rc = bit->second.rect;
        BeginInlineEdit(EditPayload::TextTarget::kBlockParameter,
                        single_click_bid,
                        WorldToScreen(QPointF((rc.l + rc.r) * 0.5, rc.b + 6.0)),
                        vis->main_parameter);
      }
    }
  }

  interaction_.block_drag.initial_rects.clear();
  interaction_.block_drag.initial_routes.clear();
  interaction_.block_drag.initial_annotations.clear();
  interaction_.block_drag.before_annotations_snapshot.clear();
  interaction_.block_drag.split_preview = SplitTargetPreview{};
  interaction_.block_drag.preconnect_preview = PreconnectPreview{};
  interaction_.block_drag.shift_disconnected_conns.clear();
  interaction_.block_drag.shift_signal_visuals.clear();
  interaction_.block_drag.shift_dangling_signals.clear();
  interaction_.block_drag.shift_disconnect_performed = false;
  interaction_.block_drag.duplicate = false;
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::UpdateBlockResize(const QPointF& screen_pos,
                                     Qt::KeyboardModifiers modifiers) {
  const auto* rs = Gesture<ResizeBlockSession>();
  const auto& view = ActiveView();
  if (!rs || !view.all_blocks().count(rs->block_id)) return;
  const localroute::Id block_id = rs->block_id;
  const int corner = rs->corner;
  const bool center = modifiers & Qt::ControlModifier;
  const bool preserve_aspect = modifiers & Qt::ShiftModifier;
  const QPointF pointer = ScreenToWorld(screen_pos);
  if (!std::isfinite(pointer.x()) || !std::isfinite(pointer.y())) {
    return;
  }
  const localroute::Rect& initial = rs->initial_rect;
  const double initial_width = initial.r - initial.l;
  const double initial_height = initial.b - initial.t;
  const double center_x = (initial.l + initial.r) * 0.5;
  const double center_y = (initial.t + initial.b) * 0.5;
  const bool drag_left = corner == 0 || corner == 2;
  const bool drag_top = corner == 0 || corner == 1;

  const double min_sz = std::max(ThemeTokens::kMinimumBlockSizePx,
                                 interaction_config_.minimum_block_size_px);
  localroute::Rect next = initial;
  std::vector<localroute::Pin> next_pins = rs->initial_pins;

  if (corner >= 4 || IsBusbarBlock(block_id)) {
    const bool horiz = (corner == 4 || corner == 5) ||
                       (corner < 4 && initial_width >= initial_height);
    const bool drag_min_end = (corner == 4 || corner == 6 ||
                               (corner < 4 && (horiz ? drag_left : drag_top)));
    const double grid = (!(modifiers & Qt::AltModifier) &&
                         interaction_config_.implicit_grid_world_px > 0.0)
                            ? interaction_config_.implicit_grid_world_px
                            : 0.0;
    const double min_bus_span = 24.0;
    if (horiz) {
      double min_pin_x = initial.r;
      double max_pin_x = initial.l;
      const bool has_pins = !rs->initial_pins.empty();
      for (const localroute::Pin& p : rs->initial_pins) {
        const double wx = initial.l + p.x * initial_width;
        if (std::isfinite(wx)) {
          min_pin_x = std::min(min_pin_x, wx);
          max_pin_x = std::max(max_pin_x, wx);
        }
      }
      if (center) {
        double min_half = min_bus_span * 0.5;
        if (has_pins) {
          min_half = std::max({min_half, center_x - (min_pin_x - 4.0),
                               (max_pin_x + 4.0) - center_x});
        }
        double half = std::max(min_half, std::abs(pointer.x() - center_x));
        if (grid > 0.0) {
          half = std::max(min_half, std::round(half / grid) * grid);
        }
        next.l = center_x - half;
        next.r = center_x + half;
      } else if (drag_min_end) {
        double nl = pointer.x();
        if (grid > 0.0) nl = std::round(nl / grid) * grid;
        double max_nl = initial.r - min_bus_span;
        if (has_pins) {
          max_nl = std::min(max_nl, std::max(initial.l, min_pin_x - 4.0));
        }
        next.l = std::min(nl, max_nl);
        next.r = initial.r;
      } else {
        double nr = pointer.x();
        if (grid > 0.0) nr = std::round(nr / grid) * grid;
        double min_nr = initial.l + min_bus_span;
        if (has_pins) {
          min_nr = std::max(min_nr, std::min(initial.r, max_pin_x + 4.0));
        }
        next.l = initial.l;
        next.r = std::max(nr, min_nr);
      }
      next.t = initial.t;
      next.b = initial.b;
      const double new_w = std::max(1e-6, next.r - next.l);
      for (std::size_t i = 0; i < rs->initial_pins.size(); ++i) {
        const double wx = initial.l + rs->initial_pins[i].x * initial_width;
        next_pins[i].x = std::clamp((wx - next.l) / new_w, 0.0, 1.0);
      }
    } else {
      double min_pin_y = initial.b;
      double max_pin_y = initial.t;
      const bool has_pins = !rs->initial_pins.empty();
      for (const localroute::Pin& p : rs->initial_pins) {
        const double wy = initial.t + p.y * initial_height;
        if (std::isfinite(wy)) {
          min_pin_y = std::min(min_pin_y, wy);
          max_pin_y = std::max(max_pin_y, wy);
        }
      }
      if (center) {
        double min_half = min_bus_span * 0.5;
        if (has_pins) {
          min_half = std::max({min_half, center_y - (min_pin_y - 4.0),
                               (max_pin_y + 4.0) - center_y});
        }
        double half = std::max(min_half, std::abs(pointer.y() - center_y));
        if (grid > 0.0) {
          half = std::max(min_half, std::round(half / grid) * grid);
        }
        next.t = center_y - half;
        next.b = center_y + half;
      } else if (drag_min_end) {
        double nt = pointer.y();
        if (grid > 0.0) nt = std::round(nt / grid) * grid;
        double max_nt = initial.b - min_bus_span;
        if (has_pins) {
          max_nt = std::min(max_nt, std::max(initial.t, min_pin_y - 4.0));
        }
        next.t = std::min(nt, max_nt);
        next.b = initial.b;
      } else {
        double nb = pointer.y();
        if (grid > 0.0) nb = std::round(nb / grid) * grid;
        double min_nb = initial.t + min_bus_span;
        if (has_pins) {
          min_nb = std::max(min_nb, std::min(initial.b, max_pin_y + 4.0));
        }
        next.t = initial.t;
        next.b = std::max(nb, min_nb);
      }
      next.l = initial.l;
      next.r = initial.r;
      const double new_h = std::max(1e-6, next.b - next.t);
      for (std::size_t i = 0; i < rs->initial_pins.size(); ++i) {
        const double wy = initial.t + rs->initial_pins[i].y * initial_height;
        next_pins[i].y = std::clamp((wy - next.t) / new_h, 0.0, 1.0);
      }
    }
  } else if (center) {
    double width = std::abs(pointer.x() - center_x) * 2.0;
    double height = std::abs(pointer.y() - center_y) * 2.0;
    if (preserve_aspect && initial_width > 1e-6 && initial_height > 1e-6) {
      const double min_scale =
          std::max(min_sz / initial_width, min_sz / initial_height);
      const double scale = std::max(
          min_scale, std::max(width / initial_width, height / initial_height));
      width = initial_width * scale;
      height = initial_height * scale;
    } else {
      width = std::max(min_sz, width);
      height = std::max(min_sz, height);
    }
    next = {center_x - width * 0.5, center_y - height * 0.5,
            center_x + width * 0.5, center_y + height * 0.5};
  } else {
    const double anchor_x = drag_left ? initial.r : initial.l;
    const double anchor_y = drag_top ? initial.b : initial.t;
    double width =
        std::max(0.0, drag_left ? (anchor_x - pointer.x())
                                : (pointer.x() - anchor_x));
    double height =
        std::max(0.0, drag_top ? (anchor_y - pointer.y())
                               : (pointer.y() - anchor_y));
    if (preserve_aspect && initial_width > 1e-6 && initial_height > 1e-6) {
      const double min_scale =
          std::max(min_sz / initial_width, min_sz / initial_height);
      double scale = std::max(width / initial_width, height / initial_height);
      if (!(modifiers & Qt::AltModifier)) {
        const double grid = interaction_config_.implicit_grid_world_px;
        if (grid > 0.0) {
          scale = (std::round((initial_width * scale) / grid) * grid) /
                  initial_width;
        }
      }
      scale = std::max(min_scale, scale);
      width = initial_width * scale;
      height = initial_height * scale;
    } else {
      width = std::max(min_sz, width);
      height = std::max(min_sz, height);
      if (!(modifiers & Qt::AltModifier)) {
        const double grid = interaction_config_.implicit_grid_world_px;
        if (grid > 0.0) {
          width = std::max(min_sz, std::round(width / grid) * grid);
          height = std::max(min_sz, std::round(height / grid) * grid);
        }
      }
    }
    if (drag_left) {
      next.l = anchor_x - width;
      next.r = anchor_x;
    } else {
      next.l = anchor_x;
      next.r = anchor_x + width;
    }
    if (drag_top) {
      next.t = anchor_y - height;
      next.b = anchor_y;
    } else {
      next.t = anchor_y;
      next.b = anchor_y + height;
    }
  }

  const localroute::Rect& current = view.block(block_id).rect;
  if (std::abs(current.l - next.l) <= 1e-6 &&
      std::abs(current.t - next.t) <= 1e-6 &&
      std::abs(current.r - next.r) <= 1e-6 &&
      std::abs(current.b - next.b) <= 1e-6) {
    return;
  }
  QElapsedTimer timer;
  timer.start();
  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(block_id, next, next_pins);
    const auto changed = sync_router_->RerouteAffected({block_id});
    UpdateRouteCacheForIds(changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    const auto changed =
        async_router_->UpdateBlockPins(block_id, next, next_pins);
    std::vector<localroute::Id> updated = changed;
    SafePollAsync(128, &updated);
    UpdateRouteCacheForIds(updated);
    EnsureAsyncTimerRunning();
  }
  SyncAttachedDanglingSignals();
  render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(render_state_.metrics.route_time_ms);
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

void CanvasWidget::FinishBlockResize() {
  if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Settle();
    std::vector<localroute::Id> updated;
    SafePollAsync(512, &updated);
    UpdateRouteCacheForIds(updated);
  }
  const auto rs = TakeGesture<ResizeBlockSession>();
  const auto& view = ActiveView();
  if (rs) {
    const auto it = view.all_blocks().find(rs->block_id);
    if (it != view.all_blocks().end()) {
      const localroute::Rect& after = it->second.rect;
      const bool changed = std::abs(after.l - rs->initial_rect.l) > 1e-6 ||
                           std::abs(after.t - rs->initial_rect.t) > 1e-6 ||
                           std::abs(after.r - rs->initial_rect.r) > 1e-6 ||
                           std::abs(after.b - rs->initial_rect.b) > 1e-6;
      if (changed) {
        EditPayload cmd;
        cmd.kind = EditPayload::Kind::kUpdatePins;
        cmd.pin_block_id = rs->block_id;
        cmd.old_rect = rs->initial_rect;
        cmd.new_rect = after;
        cmd.old_pins = rs->initial_pins;
        cmd.new_pins = it->second.pins;
        cmd.before_routes = rs->before_routes;
        for (const auto& route : rs->before_routes) {
          const auto current = view.all_routes().find(route.first);
          if (current != view.all_routes().end() &&
              current->second.status != localroute::Status::kPending) {
            cmd.after_routes.emplace_back(route.first, current->second);
          }
        }
        PushEditPayload(std::move(cmd), QStringLiteral("Resize Block"));
      }
    }
  }
  interaction_.pointer.drag_kind = DragKind::kNone;
  setCursor(Qt::ArrowCursor);
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::TransformSelectedBlock(bool clockwise,
                                          bool flip_horizontal) {
  if (GuardCanvasLocked()) return;
  if (interaction_.selection.blocks.size() != 1) return;
  const localroute::Id block_id = *interaction_.selection.blocks.begin();
  const auto& view = ActiveView();
  const auto block_it = view.all_blocks().find(block_id);
  CanvasBlockState* visual = canvas_model_.FindBlock(block_id);
  if (block_it == view.all_blocks().end() || visual == nullptr) return;
  const localroute::Block old_block = block_it->second;
  const CanvasBlockState old_visual = *visual;
  localroute::Rect new_rect = old_block.rect;
  if (!flip_horizontal) {
    const double cx = (old_block.rect.l + old_block.rect.r) * 0.5;
    const double cy = (old_block.rect.t + old_block.rect.b) * 0.5;
    const double width = old_block.rect.b - old_block.rect.t;
    const double height = old_block.rect.r - old_block.rect.l;
    new_rect = {cx - width * 0.5, cy - height * 0.5, cx + width * 0.5,
                cy + height * 0.5};
  }

  const canvas_geometry::PortRotationMode rot_mode =
      visual->domain != PhysicalDomain::kNone
          ? canvas_geometry::PortRotationMode::kPhysical
          : canvas_geometry::PortRotationMode::kDefault;
  const std::vector<localroute::Pin> new_pins =
      canvas_geometry::TransformBlockPins(old_block.pins, clockwise,
                                          flip_horizontal, rot_mode);

  EditPayload command;
  command.kind = EditPayload::Kind::kUpdatePins;
  command.pin_block_id = block_id;
  command.old_rect = old_block.rect;
  command.new_rect = new_rect;
  command.old_pins = old_block.pins;
  command.new_pins = new_pins;
  auto& bv_delta = command.block_visual_delta.Ensure();
  bv_delta.before = old_visual;
  bv_delta.after = old_visual;
  if (flip_horizontal) {
    bv_delta.after.flipped = !old_visual.flipped;
    bv_delta.after.quarter_turns =
        (4 - ((old_visual.quarter_turns % 4) + 4) % 4) % 4;
  } else {
    const int delta = clockwise ? 1 : 3;
    bv_delta.after.quarter_turns = (old_visual.quarter_turns + delta) % 4;
  }
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto route = view.all_routes().find(cid);
    if (route != view.all_routes().end()) {
      command.before_routes.emplace_back(cid, route->second);
    }
  }

  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(block_id, new_rect, new_pins);
    const auto changed = sync_router_->RerouteAffected({block_id}, true);
    UpdateRouteCacheForIds(changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    (void)async_router_->UpdateBlockPins(block_id, new_rect, new_pins);
    async_router_->Settle();
    std::vector<localroute::Id> changed;
    SafePollAsync(std::numeric_limits<std::size_t>::max(), &changed);
    UpdateRouteCacheForIds(changed);
    EnsureAsyncTimerRunning();
  }
  SyncAttachedDanglingSignals();
  *visual = bv_delta.after;
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto route = ActiveView().all_routes().find(cid);
    if (route != ActiveView().all_routes().end()) {
      command.after_routes.emplace_back(cid, route->second);
    }
  }
  scene_.pages.content_preview_cache.erase(block_id);
  PushEditPayload(std::move(command),
                  flip_horizontal ? QStringLiteral("Flip Block")
                                  : QStringLiteral("Rotate Block"));
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

