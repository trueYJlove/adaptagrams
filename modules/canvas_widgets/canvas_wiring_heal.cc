#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

#include "canvas_cursors.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas_geometry;

CanvasDanglingSignal CanvasWidget::MakeDanglingSignal(
    const localroute::Conn& conn, bool attached_is_source,
    bool healing_prompt) {
  const auto& view = ActiveView();
  CanvasDanglingSignal signal;
  signal.id = next_conn_id_++;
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
  dangling.id = next_conn_id_++;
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
  if (shift_disconnect_performed_ || drag_duplicate_) return;
  shift_disconnect_performed_ = true;
  const auto& view = ActiveView();
  const auto& all_conns = view.all_conns();
  std::unordered_set<localroute::Id> moved;
  moved.reserve(drag_initial_rects_.size());
  for (const auto& entry : drag_initial_rects_) {
    moved.insert(entry.first);
  }
  std::unordered_set<localroute::Id> seen;
  std::vector<localroute::Id> disconnect_ids;
  for (const auto& entry : drag_initial_rects_) {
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
  std::sort(disconnect_ids.begin(), disconnect_ids.end());
  for (localroute::Id id : disconnect_ids) {
    const auto conn = ActiveView().all_conns().find(id);
    if (conn == ActiveView().all_conns().end()) continue;
    const bool source_moved = moved.count(conn->second.src) != 0;
    CanvasDanglingSignal dangling =
        MakeDanglingSignal(conn->second, !source_moved, false);
    shift_disconnected_conns_.push_back(conn->second);
    if (const CanvasSignalState* visual = canvas_model_.FindSignal(id)) {
      shift_signal_visuals_.emplace_back(id, *visual);
    }
    shift_dangling_signals_.push_back(dangling);
    canvas_model_.AddDanglingSignal(std::move(dangling));
    highlighted_conns_.erase(id);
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
    HealingPair hp;
    hp.id = next_healing_id_++;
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
  auto& pairs = canvas_model_.healing_pairs();
  const auto it = std::find_if(pairs.begin(), pairs.end(),
                               [&](const HealingPair& p) {
                                 return p.id == healing_id;
                               });
  if (it == pairs.end()) return false;
  const HealingPair hp = *it;
  const auto& blocks = ActiveView().all_blocks();
  if (!blocks.count(hp.src_block) || !blocks.count(hp.dst_block)) {
    canvas_model_.ClearHealingPrompts();
    update();
    return false;
  }

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kHealSignal;
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    if (d.id == hp.stub_in_id || d.id == hp.stub_out_id) {
      cmd.removed_dangling_signals.push_back(d);
    }
  }
  canvas_model_.RemoveDanglingSignal(hp.stub_in_id);
  canvas_model_.RemoveDanglingSignal(hp.stub_out_id);
  canvas_model_.ClearHealingPrompts();

  const localroute::Conn healed{next_conn_id_++, hp.src_block, hp.src_pin,
                                hp.dst_block, hp.dst_pin};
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

void CanvasWidget::FinishBlockDrag() {
  drag_kind_ = DragKind::kNone;
  active_guides_.clear();
  setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
  if (ctrl_dup_armed_) {
    ctrl_dup_armed_ = false;
    drag_initial_rects_.clear();
    drag_initial_routes_.clear();
    preserve_align_blocks_.clear();
    preserve_align_conns_.clear();
    preserve_align_chain_ = canvas::core::PreserveAlignmentChain{};
    preserve_align_computed_ = false;
    split_preview_ = SplitTargetPreview{};
    preconnect_preview_ = PreconnectPreview{};
    drag_duplicate_ = false;
    dup_prev_selected_blocks_.clear();
    highlighted_conns_.clear();
    if (ctrl_click_was_selected_) {
      selected_blocks_.erase(ctrl_click_block_);
    } else {
      selected_blocks_.insert(ctrl_click_block_);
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
    if (!drag_initial_rects_.empty()) {
      const auto& initial = *drag_initial_rects_.begin();
      const auto it = view.all_blocks().find(initial.first);
      if (it != view.all_blocks().end()) {
        dx = it->second.rect.l - initial.second.l;
        dy = it->second.rect.t - initial.second.t;
      }
    }
    std::vector<localroute::Id> restored;
    RestoreInternalDragRoutes(dx, dy, &restored);
    route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
    RecordRouteSample(route_time_ms_);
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
      pressed_already_single_selected_block_ && !has_pending_dup_cmd_ &&
      pressed_single_block_id_ != 0;
  const localroute::Id single_click_bid = pressed_single_block_id_;
  pressed_already_single_selected_block_ = false;
  pressed_single_block_id_ = 0;

  if (has_pending_dup_cmd_) {
    has_pending_dup_cmd_ = false;
    dup_prev_selected_blocks_.clear();
    for (auto& blk : pending_dup_cmd_.blocks) {
      if (view.all_blocks().count(blk.id)) {
        blk.rect = view.block(blk.id).rect;
      }
    }
    for (const auto& c : pending_dup_cmd_.conns) {
      if (const auto rit = view.all_routes().find(c.id);
          rit != view.all_routes().end()) {
        pending_dup_cmd_.after_routes.emplace_back(c.id, rit->second);
      }
    }
    PushEditPayload(std::move(pending_dup_cmd_),
                    QStringLiteral("Duplicate Blocks"));
    pending_dup_cmd_ = EditPayload{};
    emit HierarchyChanged();
  } else {
    EditPayload move_cmd;
    move_cmd.kind = EditPayload::Kind::kMoveBlocks;
    move_cmd.before_routes = drag_initial_routes_;
    move_cmd.conns = shift_disconnected_conns_;
    move_cmd.signal_visuals = shift_signal_visuals_;
    move_cmd.dangling_signals = shift_dangling_signals_;
    bool any_moved = false;
    for (const auto& kv : drag_initial_rects_) {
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
    for (const auto& kv : preserve_align_blocks_) {
      if (!view.all_blocks().count(kv.first)) continue;
      const localroute::Rect after_r = view.block(kv.first).rect;
      if (std::abs(after_r.l - kv.second.l) > 1e-6 ||
          std::abs(after_r.t - kv.second.t) > 1e-6) {
        move_cmd.before_rects.push_back(kv);
        move_cmd.after_rects.emplace_back(kv.first, after_r);
        any_moved = true;
      }
    }
    if (any_moved) {
      if (drag_initial_rects_.size() == 1) {
        const localroute::Id bid = drag_initial_rects_.begin()->first;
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

  drag_initial_rects_.clear();
  drag_initial_routes_.clear();
  preserve_align_blocks_.clear();
  preserve_align_conns_.clear();
  preserve_align_chain_ = canvas::core::PreserveAlignmentChain{};
  preserve_align_computed_ = false;
  split_preview_ = SplitTargetPreview{};
  preconnect_preview_ = PreconnectPreview{};
  shift_disconnected_conns_.clear();
  shift_signal_visuals_.clear();
  shift_dangling_signals_.clear();
  shift_disconnect_performed_ = false;
  drag_duplicate_ = false;
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::UpdateBlockResize(const QPointF& screen_pos,
                                     Qt::KeyboardModifiers modifiers) {
  const auto& view = ActiveView();
  if (!view.all_blocks().count(resize_block_id_)) return;
  const bool center = modifiers & Qt::ControlModifier;
  const bool preserve_aspect = modifiers & Qt::ShiftModifier;
  const QPointF pointer = ScreenToWorld(screen_pos);
  const localroute::Rect& initial = resize_initial_rect_;
  const double initial_width = initial.r - initial.l;
  const double initial_height = initial.b - initial.t;
  const double center_x = (initial.l + initial.r) * 0.5;
  const double center_y = (initial.t + initial.b) * 0.5;
  const bool drag_left = resize_corner_ == 0 || resize_corner_ == 2;
  const bool drag_top = resize_corner_ == 0 || resize_corner_ == 1;

  const double min_sz = std::max(ThemeTokens::kMinimumBlockSizePx,
                                 interaction_config_.minimum_block_size_px);
  localroute::Rect next = initial;
  if (center) {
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

  const localroute::Rect& current = view.block(resize_block_id_).rect;
  if (std::abs(current.l - next.l) <= 1e-6 &&
      std::abs(current.t - next.t) <= 1e-6 &&
      std::abs(current.r - next.r) <= 1e-6 &&
      std::abs(current.b - next.b) <= 1e-6) {
    return;
  }
  QElapsedTimer timer;
  timer.start();
  // Propagate Preserve Alignment to connected 1-2 port blocks during resize
  // unless Space is held.
  std::vector<std::pair<localroute::Id, localroute::Rect>> linked_moves;
  if (interaction_config_.preserve_alignment_enabled && !space_pressed_ &&
      !preserve_align_chain_.topo_order.empty()) {
    const localroute::Block next_blk{resize_block_id_, next,
                                     resize_initial_pins_};
    const localroute::Block init_blk{resize_block_id_, resize_initial_rect_,
                                     resize_initial_pins_};
    const auto& all_conns = view.all_conns();
    std::unordered_map<localroute::Id, std::pair<double, double>> resolved_deltas;
    resolved_deltas.emplace(resize_block_id_, std::make_pair(0.0, 0.0));

    for (localroute::Id peer_id : preserve_align_chain_.topo_order) {
      const auto init_it = preserve_align_chain_.initial_peer_rects.find(peer_id);
      const auto pit = view.all_blocks().find(peer_id);
      if (init_it == preserve_align_chain_.initial_peer_rects.end() ||
          pit == view.all_blocks().end()) {
        continue;
      }
      const localroute::Rect& init_peer = init_it->second;
      double pdx = 0.0;
      double pdy = 0.0;
      for (localroute::Id cid : preserve_align_chain_.chain_conns) {
        const auto cit = all_conns.find(cid);
        if (cit == all_conns.end()) continue;
        const localroute::Conn& c = cit->second;
        if (c.src != peer_id && c.dst != peer_id) continue;
        const localroute::Id other_id = (c.src == peer_id) ? c.dst : c.src;
        if (resolved_deltas.count(other_id) == 0) continue;

        if (other_id == resize_block_id_) {
          const bool self_is_src = (c.src == resize_block_id_);
          const localroute::Point p_old =
              PinPos(init_blk, self_is_src ? c.sp : c.dp);
          const localroute::Point p_new =
              PinPos(next_blk, self_is_src ? c.sp : c.dp);
          const localroute::Point p_peer =
              PinPos({peer_id, init_peer, pit->second.pins},
                     self_is_src ? c.dp : c.sp);
          if (std::abs(p_old.y - p_peer.y) <= 1.5) pdy = p_new.y - p_old.y;
          else if (std::abs(p_old.x - p_peer.x) <= 1.5) pdx = p_new.x - p_old.x;
        } else {
          const auto d_it = resolved_deltas.at(other_id);
          const auto ait = preserve_align_chain_.follow_y_axis.find(peer_id);
          const bool follow_y =
              (ait == preserve_align_chain_.follow_y_axis.end()) ? true
                                                                 : ait->second;
          if (follow_y) pdy = d_it.second;
          else pdx = d_it.first;
        }
        break;
      }
      resolved_deltas[peer_id] = {pdx, pdy};
      linked_moves.emplace_back(
          peer_id, localroute::Rect{init_peer.l + pdx, init_peer.t + pdy,
                                    init_peer.r + pdx, init_peer.b + pdy});
    }
  }
  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(resize_block_id_, next,
                                        resize_initial_pins_);
    if (!linked_moves.empty()) sync_router_->MoveBlocksBatch(linked_moves);
    std::vector<localroute::Id> affected{resize_block_id_};
    for (const auto& lm : linked_moves) affected.push_back(lm.first);
    const auto changed = sync_router_->RerouteAffected(affected);
    UpdateRouteCacheForIds(changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    const auto changed = async_router_->UpdateBlockPins(resize_block_id_, next,
                                                        resize_initial_pins_);
    if (!linked_moves.empty()) async_router_->Move(linked_moves);
    std::vector<localroute::Id> updated = changed;
    SafePollAsync(128, &updated);
    UpdateRouteCacheForIds(updated);
    EnsureAsyncTimerRunning();
  }
  SyncAttachedDanglingSignals();
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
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
  const auto& view = ActiveView();
  const auto it = view.all_blocks().find(resize_block_id_);
  if (it != view.all_blocks().end()) {
    const localroute::Rect& after = it->second.rect;
    const bool changed = std::abs(after.l - resize_initial_rect_.l) > 1e-6 ||
                         std::abs(after.t - resize_initial_rect_.t) > 1e-6 ||
                         std::abs(after.r - resize_initial_rect_.r) > 1e-6 ||
                         std::abs(after.b - resize_initial_rect_.b) > 1e-6;
    EditPayload linked_cmd;
    linked_cmd.kind = EditPayload::Kind::kMoveBlocks;
    for (const auto& kv : preserve_align_blocks_) {
      const auto pit = view.all_blocks().find(kv.first);
      if (pit == view.all_blocks().end()) continue;
      const localroute::Rect& peer_after = pit->second.rect;
      if (std::abs(peer_after.l - kv.second.l) > 1e-6 ||
          std::abs(peer_after.t - kv.second.t) > 1e-6 ||
          std::abs(peer_after.r - kv.second.r) > 1e-6 ||
          std::abs(peer_after.b - kv.second.b) > 1e-6) {
        linked_cmd.before_rects.push_back(kv);
        linked_cmd.after_rects.emplace_back(kv.first, peer_after);
      }
    }
    if (changed) {
      const bool use_macro = !linked_cmd.after_rects.empty() && undo_stack_;
      if (use_macro) undo_stack_->beginMacro(QStringLiteral("Resize Block"));
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kUpdatePins;
      cmd.pin_block_id = resize_block_id_;
      cmd.old_rect = resize_initial_rect_;
      cmd.new_rect = after;
      cmd.old_pins = resize_initial_pins_;
      cmd.new_pins = resize_initial_pins_;
      cmd.before_routes = resize_before_routes_;
      for (const auto& route : resize_before_routes_) {
        const auto current = view.all_routes().find(route.first);
        if (current != view.all_routes().end() &&
            current->second.status != localroute::Status::kPending) {
          cmd.after_routes.emplace_back(route.first, current->second);
        }
      }
      PushEditPayload(std::move(cmd), QStringLiteral("Resize Block"));
      if (!linked_cmd.after_rects.empty()) {
        linked_cmd.before_routes = resize_before_routes_;
        for (const auto& route : linked_cmd.before_routes) {
          const auto current = view.all_routes().find(route.first);
          if (current != view.all_routes().end() &&
              current->second.status != localroute::Status::kPending) {
            linked_cmd.after_routes.emplace_back(route.first, current->second);
          }
        }
        PushEditPayload(std::move(linked_cmd),
                        QStringLiteral("Preserve Alignment"));
      }
      if (use_macro) undo_stack_->endMacro();
    }
  }
  drag_kind_ = DragKind::kNone;
  resize_before_routes_.clear();
  resize_initial_pins_.clear();
  preserve_align_blocks_.clear();
  preserve_align_conns_.clear();
  preserve_align_chain_ = canvas::core::PreserveAlignmentChain{};
  preserve_align_computed_ = false;
  setCursor(Qt::ArrowCursor);
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::TransformSelectedBlock(bool clockwise,
                                          bool flip_horizontal) {
  if (selected_blocks_.size() != 1) return;
  const localroute::Id block_id = *selected_blocks_.begin();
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
  command.has_block_visual = true;
  command.old_block_visual = old_visual;
  command.new_block_visual = old_visual;
  if (flip_horizontal) {
    command.new_block_visual.flipped = !old_visual.flipped;
  } else {
    const int delta = clockwise ? 1 : 3;
    command.new_block_visual.quarter_turns =
        (old_visual.quarter_turns + delta) % 4;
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
  *visual = command.new_block_visual;
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto route = ActiveView().all_routes().find(cid);
    if (route != ActiveView().all_routes().end()) {
      command.after_routes.emplace_back(cid, route->second);
    }
  }
  content_preview_cache_.erase(block_id);
  PushEditPayload(std::move(command),
                  flip_horizontal ? QStringLiteral("Flip Block")
                                  : QStringLiteral("Rotate Block"));
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

