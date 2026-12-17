// Port compatibility checks, dynamic busbar pins, and interactive wire drags.
// Handles click-connect, branch-wire targeting, and orphan busbar pin pruning.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>
#include <utility>

#include "canvas_cursors.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas::core;

using namespace canvas_geometry;

bool CanvasWidget::IsPinConnected(localroute::Id block_id,
                                  localroute::Id pin_id) const {
  const auto it = scene_.routing.connected_pins_by_block.find(block_id);
  if (it == scene_.routing.connected_pins_by_block.end()) return false;
  return std::find(it->second.begin(), it->second.end(), pin_id) !=
         it->second.end();
}

PhysicalDomain CanvasWidget::EffectivePinDomain(localroute::Id block_id,
                                                localroute::Id pin_id) const {
  const auto& all_blocks = ActiveView().all_blocks();
  const auto bit = all_blocks.find(block_id);
  const CanvasBlockState* vis = canvas_model_.FindBlock(block_id);
  if (bit == all_blocks.end() || !vis || vis->domain == PhysicalDomain::kNone) {
    return PhysicalDomain::kNone;
  }
  const auto ps_it = vis->physical_signal_pins.find(pin_id);
  if (ps_it != vis->physical_signal_pins.end() && ps_it->second) {
    return PhysicalDomain::kNone;
  }
  for (const auto& p : bit->second.pins) {
    if (p.id == pin_id) {
      if (vis->secondary_domain != PhysicalDomain::kNone &&
          vis->secondary_domain != vis->domain && p.x > 0.5) {
        return vis->secondary_domain;
      }
      break;
    }
  }
  return vis->domain;
}

bool CanvasWidget::ArePinsCompatible(const PinHit& a, const PinHit& b,
                                     const localroute::Conn* replacing) const {
  if (!a.valid || !b.valid) return false;
  if (a.block_id == b.block_id && a.pin_id == b.pin_id) return false;
  const auto& all_blocks = ActiveView().all_blocks();
  const auto ba = all_blocks.find(a.block_id);
  const auto bb = all_blocks.find(b.block_id);
  if (ba == all_blocks.end() || bb == all_blocks.end()) return false;

  auto find_pin = [](const localroute::Block& blk, localroute::Id pid) {
    for (const auto& p : blk.pins) {
      if (p.id == pid) return &p;
    }
    return static_cast<const localroute::Pin*>(nullptr);
  };
  const localroute::Pin* pa = find_pin(ba->second, a.pin_id);
  const localroute::Pin* pb = find_pin(bb->second, b.pin_id);
  if (!pa || !pb) return false;

  if (IsBusbarBlock(a.block_id) && IsBusbarBlock(b.block_id)) {
    return false;
  }
  const PhysicalDomain da = EffectivePinDomain(a.block_id, a.pin_id);
  const PhysicalDomain db = EffectivePinDomain(b.block_id, b.pin_id);
  if (da != PhysicalDomain::kNone || db != PhysicalDomain::kNone) {
    return da == db;
  }

  const bool a_in = IsInputPinSide(ClassifyPinSide(*pa));
  const bool b_in = IsInputPinSide(ClassifyPinSide(*pb));
  if (a_in == b_in) return false;
  const PinHit& in_hit = a_in ? a : b;
  if (!IsPinConnected(in_hit.block_id, in_hit.pin_id)) return true;

  // Moving the source keeps its own input occupied until release. Ignore
  // just that one reference, never a second driver or a different input.
  if (!replacing || replacing->dst != in_hit.block_id ||
      replacing->dp != in_hit.pin_id) {
    return false;
  }
  const auto& pins = scene_.routing.connected_pins_by_block.at(in_hit.block_id);
  return std::count(pins.begin(), pins.end(), in_hit.pin_id) == 1;
}

std::vector<CanvasWidget::PinHit> CanvasWidget::CollectCompatiblePortTargets(
    const PinHit& source) const {
  std::vector<PinHit> out;
  if (!source.valid) return out;
  const PhysicalDomain src_dom =
      EffectivePinDomain(source.block_id, source.pin_id);
  const localroute::Rect vp = WorldViewportRect();
  const auto& view = ActiveView();
  for (localroute::Id bid : view.QueryBlocks(vp)) {
    const localroute::Block& b = view.block(bid);
    for (const localroute::Pin& p : b.pins) {
      // Never highlight thousands of already-wired physical conserving ports.
      if (src_dom != PhysicalDomain::kNone && IsPinConnected(bid, p.id)) {
        continue;
      }
      PinHit cand{true, bid, p.id, PinPos(b, p.id)};
      if (ArePinsCompatible(source, cand)) {
        out.push_back(cand);
      }
    }
  }
  return out;
}

CanvasWidget::BranchTargetHit CanvasWidget::FindBranchWireTarget(
    const QPointF& screen_pos) const {
  BranchTargetHit best;
  const QPointF world_pos = ScreenToWorld(screen_pos);
  const double tol_px = 8.0;
  const double tol_sq = tol_px * tol_px;
  const double tol_w = tol_px / std::max(zoom_, 0.05);
  const localroute::Rect probe{world_pos.x() - tol_w, world_pos.y() - tol_w,
                               world_pos.x() + tol_w, world_pos.y() + tol_w};
  const auto& view = ActiveView();
  const auto& conns = view.all_conns();
  const auto& routes = view.all_routes();
  double best_d2 = tol_sq;
  for (localroute::Id cid : scene_.routing.route_spatial_index.Query(probe)) {
    const auto cit = conns.find(cid);
    const auto rit = routes.find(cid);
    if (cit == conns.end() || rit == routes.end() ||
        rit->second.points.size() < 2) {
      continue;
    }
    const auto& pts = rit->second.points;
    for (std::size_t j = 1; j < pts.size(); ++j) {
      const QPointF a = WorldToScreen(QPointF(pts[j - 1].x, pts[j - 1].y));
      const QPointF b = WorldToScreen(QPointF(pts[j].x, pts[j].y));
      const double d2 = PointToSegDistSq(screen_pos, a, b);
      if (d2 <= best_d2) {
        best_d2 = d2;
        const localroute::Point proj =
            ProjectPointToSeg(world_pos, QPointF(pts[j - 1].x, pts[j - 1].y),
                              QPointF(pts[j].x, pts[j].y));
        best = {true, cit->second.src, cit->second.sp, proj};
      }
    }
  }
  return best;
}

localroute::Id CanvasWidget::CreateDynamicBusbarPin(
    const BusbarAttachTarget& target, bool push_undo_cmd) {
  const auto& view = ActiveView();
  if (!target.valid || target.block_id == 0 ||
      !view.all_blocks().count(target.block_id) ||
      !IsBusbarBlock(target.block_id)) {
    return 0;
  }

  const localroute::Block bus_blk = view.block(target.block_id);
  localroute::Id max_pid = 999;
  for (const localroute::Pin& p : bus_blk.pins) {
    max_pid = std::max(max_pid, p.id);
  }
  const localroute::Id new_pin_id = max_pid + 1;
  std::vector<localroute::Pin> new_pins = bus_blk.pins;
  new_pins.push_back(
      {new_pin_id, target.norm_x, target.norm_y, target.dirs});

  EditPayload port_cmd;
  port_cmd.kind = EditPayload::Kind::kUpdatePins;
  port_cmd.pin_block_id = target.block_id;
  port_cmd.old_rect = bus_blk.rect;
  port_cmd.new_rect = bus_blk.rect;
  port_cmd.old_pins = bus_blk.pins;
  port_cmd.new_pins = new_pins;
  for (localroute::Id cid : view.adjacent_conns(target.block_id)) {
    const auto rit = view.all_routes().find(cid);
    if (rit != view.all_routes().end()) {
      port_cmd.before_routes.emplace_back(cid, rit->second);
    }
  }

  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(target.block_id, bus_blk.rect,
                                        std::move(new_pins));
    const auto ch = sync_router_->RerouteAffected({target.block_id});
    UpdateRouteCacheForIds(ch);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    const auto ch = async_router_->UpdateBlockPins(target.block_id, bus_blk.rect,
                                                   std::move(new_pins));
    async_router_->Settle();
    std::vector<localroute::Id> updated = ch;
    SafePollAsync(512, &updated);
    UpdateRouteCacheForIds(updated);
    EnsureAsyncTimerRunning();
  }
  for (const auto& br : port_cmd.before_routes) {
    const auto rit = ActiveView().all_routes().find(br.first);
    if (rit != ActiveView().all_routes().end() &&
        rit->second.status != localroute::Status::kPending) {
      port_cmd.after_routes.emplace_back(br.first, rit->second);
    }
  }
  if (push_undo_cmd) {
    PushEditPayload(std::move(port_cmd), QStringLiteral("Add Busbar Port"));
  }
  return new_pin_id;
}

void CanvasWidget::PruneOrphanBusbarPins(
    const std::vector<std::pair<localroute::Id, localroute::Id>>& candidates,
    bool push_undo_cmds) {
  if (candidates.empty()) {
    return;
  }
  std::unordered_map<localroute::Id, std::unordered_set<localroute::Id>> by_blk;
  std::vector<localroute::Id> ordered_blks;
  for (const auto& kv : candidates) {
    if (kv.first == 0 || kv.second == 0) continue;
    auto& pin_set = by_blk[kv.first];
    if (pin_set.empty()) ordered_blks.push_back(kv.first);
    pin_set.insert(kv.second);
  }
  std::sort(ordered_blks.begin(), ordered_blks.end());

  for (localroute::Id bid : ordered_blks) {
    const auto& view = ActiveView();
    if (!IsBusbarBlock(bid) || !view.all_blocks().count(bid)) continue;
    const auto& cand_pins = by_blk[bid];

    std::unordered_set<localroute::Id> referenced_pins;
    const auto& all_conns = view.all_conns();
    for (localroute::Id cid : view.adjacent_conns(bid)) {
      const auto cit = all_conns.find(cid);
      if (cit == all_conns.end()) continue;
      if (cit->second.src == bid) referenced_pins.insert(cit->second.sp);
      if (cit->second.dst == bid) referenced_pins.insert(cit->second.dp);
    }
    for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
      if (!d.is_branch_anchor && d.attached_block_id == bid) {
        referenced_pins.insert(d.attached_pin_id);
      }
    }

    const localroute::Block old_blk = view.block(bid);
    std::vector<localroute::Pin> new_pins;
    new_pins.reserve(old_blk.pins.size());
    for (const localroute::Pin& p : old_blk.pins) {
      if (cand_pins.count(p.id) == 0 || referenced_pins.count(p.id) != 0) {
        new_pins.push_back(p);
      }
    }
    if (new_pins.size() == old_blk.pins.size()) {
      continue;
    }

    EditPayload port_cmd;
    port_cmd.kind = EditPayload::Kind::kUpdatePins;
    port_cmd.pin_block_id = bid;
    port_cmd.old_rect = old_blk.rect;
    port_cmd.new_rect = old_blk.rect;
    port_cmd.old_pins = old_blk.pins;
    port_cmd.new_pins = new_pins;
    for (localroute::Id cid : view.adjacent_conns(bid)) {
      const auto rit = view.all_routes().find(cid);
      if (rit != view.all_routes().end()) {
        port_cmd.before_routes.emplace_back(cid, rit->second);
      }
    }

    if (mode_ == RouteMode::kSync && sync_router_) {
      (void)sync_router_->UpdateBlockPins(bid, old_blk.rect,
                                          std::move(new_pins));
      const auto ch = sync_router_->RerouteAffected({bid});
      UpdateRouteCacheForIds(ch);
    } else if (mode_ == RouteMode::kAsync && async_router_) {
      const auto ch = async_router_->UpdateBlockPins(bid, old_blk.rect,
                                                     std::move(new_pins));
      async_router_->Settle();
      std::vector<localroute::Id> updated = ch;
      SafePollAsync(512, &updated);
      UpdateRouteCacheForIds(updated);
      EnsureAsyncTimerRunning();
    }
    for (const auto& br : port_cmd.before_routes) {
      const auto rit = ActiveView().all_routes().find(br.first);
      if (rit != ActiveView().all_routes().end() &&
          rit->second.status != localroute::Status::kPending) {
        port_cmd.after_routes.emplace_back(br.first, rit->second);
      }
    }
    if (push_undo_cmds) {
      PushEditPayload(std::move(port_cmd), QStringLiteral("Prune Busbar Port"));
    }
  }
}

localroute::Id CanvasWidget::ConnectPinToBusbarDynamicPort(
    localroute::Id src_block, localroute::Id src_pin,
    const BusbarAttachTarget& target) {
  const auto& view = ActiveView();
  if (!target.valid || src_block == 0 || src_pin == 0 ||
      src_block == target.block_id || !view.all_blocks().count(src_block) ||
      !view.all_blocks().count(target.block_id) ||
      !IsBusbarBlock(target.block_id)) {
    return 0;
  }

  if (!CheckIdCapacity(scene_.routing.next_conn_id)) return 0;
  scene_.pages.undo_stack->beginMacro(QStringLiteral("Connect to Busbar"));
  const localroute::Id new_pin_id = CreateDynamicBusbarPin(target, true);
  localroute::Id conn_id = 0;
  if (new_pin_id != 0) {
    conn_id = AddWire(src_block, src_pin, target.block_id, new_pin_id);
  }
  scene_.pages.undo_stack->endMacro();
  return conn_id;
}

void CanvasWidget::StartPortClickConnect(const PinHit& pin) {
  interaction_.wiring.click_connect_active = true;
  interaction_.wiring.click_connect_dangling_id = 0;
  interaction_.wiring.click_connect_src = pin;
  interaction_.wiring.wire_src = pin;
  interaction_.wiring.compatible_port_targets =
      CollectCompatiblePortTargets(pin);
  interaction_.wiring.compatible_dangling_targets =
      CollectCompatibleDanglingTargets(pin);
  update();
}

void CanvasWidget::CancelPortClickConnect() {
  interaction_.wiring.click_connect_active = false;
  interaction_.wiring.click_connect_dangling_id = 0;
  interaction_.wiring.click_connect_src = PinHit{};
  interaction_.wiring.compatible_port_targets.clear();
  interaction_.wiring.compatible_dangling_targets.clear();
  update();
}

localroute::Point CanvasWidget::DanglingAnchorWorldPos(
    const CanvasDanglingSignal& d) const {
  if (d.points.empty()) return {0.0, 0.0};
  const localroute::Point fallback =
      d.attached_at_start ? d.points.front() : d.points.back();
  if (d.is_branch_anchor) {
    return fallback;
  }
  const auto& blocks = ActiveView().all_blocks();
  const auto bit = blocks.find(d.attached_block_id);
  if (bit != blocks.end()) {
    return PinPos(bit->second, d.attached_pin_id);
  }
  return fallback;
}

localroute::Point CanvasWidget::DanglingFreeEndWorldPos(
    const CanvasDanglingSignal& d) const {
  if (d.points.empty()) return {0.0, 0.0};
  localroute::Point free_end =
      d.attached_at_start ? d.points.back() : d.points.front();
  if (!d.is_branch_anchor) {
    const auto& blocks = ActiveView().all_blocks();
    const auto bit = blocks.find(d.attached_block_id);
    if (bit != blocks.end()) {
      const localroute::Point pin = PinPos(bit->second, d.attached_pin_id);
      const localroute::Point anchor =
          d.attached_at_start ? d.points.front() : d.points.back();
      free_end.x += (pin.x - anchor.x);
      free_end.y += (pin.y - anchor.y);
    }
  }
  return free_end;
}

CanvasWidget::PinHit CanvasWidget::DanglingAttachedPinHit(
    const CanvasDanglingSignal& d) const {
  const auto& blocks = ActiveView().all_blocks();
  const auto bit = blocks.find(d.attached_block_id);
  if (bit == blocks.end()) return PinHit{};
  for (const localroute::Pin& p : bit->second.pins) {
    if (p.id == d.attached_pin_id) {
      return PinHit{true, d.attached_block_id, d.attached_pin_id,
                    DanglingAnchorWorldPos(d)};
    }
  }
  return PinHit{};
}

std::vector<localroute::Point> CanvasWidget::CollectCompatibleDanglingTargets(
    const PinHit& source) const {
  std::vector<localroute::Point> out;
  if (!source.valid) return out;
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    if (d.points.size() < 2) continue;
    const PinHit anchor = DanglingAttachedPinHit(d);
    if (!anchor.valid) continue;
    if (ArePinsCompatible(anchor, source)) {
      out.push_back(DanglingFreeEndWorldPos(d));
    }
  }
  return out;
}

bool CanvasWidget::ConnectDanglingToPin(localroute::Id dangling_id,
                                        const PinHit& target_pin) {
  if (dangling_id == 0 || !target_pin.valid) return false;
  CanvasDanglingSignal saved;
  bool found = false;
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    if (d.id == dangling_id) {
      saved = d;
      found = true;
      break;
    }
  }
  if (!found) return false;
  const PinHit anchor = DanglingAttachedPinHit(saved);
  if (!anchor.valid || !ArePinsCompatible(anchor, target_pin)) {
    return false;
  }

  bool anchor_is_in = false;
  const auto& blocks = ActiveView().all_blocks();
  if (const auto bit = blocks.find(anchor.block_id); bit != blocks.end()) {
    for (const localroute::Pin& p : bit->second.pins) {
      if (p.id == anchor.pin_id) {
        anchor_is_in = IsInputPinSide(ClassifyPinSide(p));
        break;
      }
    }
  }
  const localroute::Id src_blk =
      anchor_is_in ? target_pin.block_id : anchor.block_id;
  const localroute::Id src_pin =
      anchor_is_in ? target_pin.pin_id : anchor.pin_id;
  const localroute::Id dst_blk =
      anchor_is_in ? anchor.block_id : target_pin.block_id;
  const localroute::Id dst_pin =
      anchor_is_in ? anchor.pin_id : target_pin.pin_id;

  CanvasSignalState sig_vis = saved.visual;
  const PhysicalDomain da = EffectivePinDomain(src_blk, src_pin);
  const PhysicalDomain db = EffectivePinDomain(dst_blk, dst_pin);
  if (da != PhysicalDomain::kNone && da == db) {
    sig_vis.type = SignalType::kPhysical;
    sig_vis.domain = da;
  }

  if (!CheckIdCapacity(scene_.routing.next_conn_id)) return false;
  scene_.pages.undo_stack->beginMacro(
      QStringLiteral("Reconnect Dangling Signal"));
  canvas_model_.RemoveDanglingSignal(dangling_id);
  interaction_.selection.dangling_ids.erase(dangling_id);
  EditPayload del_cmd;
  del_cmd.kind = EditPayload::Kind::kDeleteItems;
  del_cmd.removed_dangling_signals.push_back(saved);
  PushEditPayload(std::move(del_cmd),
                  QStringLiteral("Remove Dangling Signal"));
  (void)AddWire(src_blk, src_pin, dst_blk, dst_pin, &sig_vis);
  scene_.pages.undo_stack->endMacro();
  return true;
}

bool CanvasWidget::ConnectDanglingToBusbar(
    localroute::Id dangling_id, const BusbarAttachTarget& busbar_target) {
  if (dangling_id == 0 || !busbar_target.valid) return false;
  CanvasDanglingSignal saved;
  bool found = false;
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    if (d.id == dangling_id) {
      saved = d;
      found = true;
      break;
    }
  }
  if (!found) return false;
  const PinHit anchor = DanglingAttachedPinHit(saved);
  if (!anchor.valid || anchor.block_id == busbar_target.block_id ||
      IsBusbarBlock(anchor.block_id)) {
    return false;
  }

  if (!CheckIdCapacity(scene_.routing.next_conn_id)) return false;
  scene_.pages.undo_stack->beginMacro(
      QStringLiteral("Reconnect Dangling Signal"));
  canvas_model_.RemoveDanglingSignal(dangling_id);
  interaction_.selection.dangling_ids.erase(dangling_id);
  EditPayload del_cmd;
  del_cmd.kind = EditPayload::Kind::kDeleteItems;
  del_cmd.removed_dangling_signals.push_back(saved);
  PushEditPayload(std::move(del_cmd),
                  QStringLiteral("Remove Dangling Signal"));
  (void)ConnectPinToBusbarDynamicPort(anchor.block_id, anchor.pin_id,
                                      busbar_target);
  scene_.pages.undo_stack->endMacro();
  return true;
}

void CanvasWidget::StartDanglingClickConnect(localroute::Id dangling_id,
                                             const PinHit& anchor_pin) {
  interaction_.wiring.click_connect_active = true;
  interaction_.wiring.click_connect_dangling_id = dangling_id;
  interaction_.wiring.click_connect_src = anchor_pin;
  interaction_.wiring.wire_src = anchor_pin;
  interaction_.wiring.compatible_port_targets =
      CollectCompatiblePortTargets(anchor_pin);
  interaction_.wiring.compatible_dangling_targets.clear();
  update();
}

void CanvasWidget::UpdateDragDanglingEndpoint(const QPointF& screen_pos) {
  interaction_.pointer.drag_current_world = ScreenToWorld(screen_pos);
  interaction_.wiring.hover_busbar_target = BusbarAttachTarget{};
  PinHit target =
      HitTestPin(screen_pos, interaction_config_.port_hit_radius_px, true);
  if (ShouldSkipOppositeBusbarPin(interaction_.wiring.wire_src, target)) {
    target = PinHit{};
  }
  if (target.valid) {
    interaction_.wiring.hover_pin = target;
    interaction_.pointer.drag_current_world =
        QPointF(target.world_pos.x, target.world_pos.y);
    setCursor(ArePinsCompatible(interaction_.wiring.wire_src, target)
                  ? canvas_cursors::HollowCircleCursor()
                  : Qt::ForbiddenCursor);
  } else {
    interaction_.wiring.hover_pin = PinHit{};
    interaction_.wiring.hover_busbar_target =
        HitTestBusbarAttachTarget(screen_pos, interaction_.wiring.wire_src);
    if (interaction_.wiring.hover_busbar_target.valid) {
      interaction_.pointer.drag_current_world =
          QPointF(interaction_.wiring.hover_busbar_target.world_pos.x,
                  interaction_.wiring.hover_busbar_target.world_pos.y);
      setCursor(canvas_cursors::ArrowPlusBoxCursor());
    } else {
      setCursor(canvas_cursors::HollowCircleCursor());
    }
  }
  update();
}

void CanvasWidget::FinishDragDanglingEndpoint(const QPointF& screen_pos) {
  const localroute::Id did = interaction_.wiring.drag_dangling_id;
  const PinHit anchor = interaction_.wiring.wire_src;
  const QPointF press_screen = interaction_.wiring.drag_dangling_press_screen;
  PinHit target = interaction_.wiring.hover_pin;
  BusbarAttachTarget busbar_target = interaction_.wiring.hover_busbar_target;

  interaction_.pointer.drag_kind = DragKind::kNone;
  interaction_.wiring.drag_dangling_id = 0;
  interaction_.wiring.hover_pin = PinHit{};
  interaction_.wiring.hover_busbar_target = BusbarAttachTarget{};
  interaction_.wiring.wire_src = PinHit{};
  interaction_.wiring.compatible_port_targets.clear();
  setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                               : Qt::ArrowCursor);

  if (!target.valid) {
    target = HitTestPin(screen_pos, interaction_config_.port_hit_radius_px, true);
  }
  if (ShouldSkipOppositeBusbarPin(anchor, target)) {
    target = PinHit{};
    if (!busbar_target.valid) {
      busbar_target = HitTestBusbarAttachTarget(screen_pos, anchor);
    }
  }

  if (did != 0 && target.valid && ArePinsCompatible(anchor, target) &&
      ConnectDanglingToPin(did, target)) {
    return;
  }
  if (did != 0 && busbar_target.valid &&
      ConnectDanglingToBusbar(did, busbar_target)) {
    return;
  }
  if (did != 0 && target.valid && !ArePinsCompatible(anchor, target)) {
    emit StatusMessageRequested(
        QStringLiteral("端口不兼容，已取消悬空端重连"));
    update();
    return;
  }

  const QPointF delta_px = screen_pos - press_screen;
  const double threshold = QApplication::startDragDistance();
  if (did != 0 && anchor.valid &&
      delta_px.x() * delta_px.x() + delta_px.y() * delta_px.y() <
          threshold * threshold) {
    StartDanglingClickConnect(did, anchor);
    return;
  }

  if (did != 0 && anchor.valid) {
    for (CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
      if (d.id != did) continue;
      const CanvasDanglingSignal before = d;
      const QPointF end_world = ScreenToWorld(screen_pos);
      const localroute::Point free_end{end_world.x(), end_world.y()};
      const localroute::Point start = DanglingAnchorWorldPos(d);
      std::vector<localroute::Point> next_pts;
      if (d.is_branch_anchor) {
        next_pts = {start};
        const localroute::Point bend{free_end.x, start.y};
        if (std::abs(bend.x - start.x) > 1e-6 ||
            std::abs(bend.y - start.y) > 1e-6) {
          next_pts.push_back(bend);
        }
        if (std::abs(free_end.x - next_pts.back().x) > 1e-6 ||
            std::abs(free_end.y - next_pts.back().y) > 1e-6) {
          next_pts.push_back(free_end);
        }
      } else {
        localroute::Point outward{1.0, 0.0};
        const auto bit = ActiveView().all_blocks().find(d.attached_block_id);
        if (bit != ActiveView().all_blocks().end()) {
          for (const localroute::Pin& p : bit->second.pins) {
            if (p.id == d.attached_pin_id) {
              outward = PinOutwardNormal(ClassifyPinSide(p));
              break;
            }
          }
        }
        const double lead = interaction_config_.minimum_lead_out_world_px;
        const localroute::Point lead_end{start.x + outward.x * lead,
                                         start.y + outward.y * lead};
        const localroute::Point bend{free_end.x, lead_end.y};
        next_pts = {start, lead_end};
        if (std::abs(bend.x - next_pts.back().x) > 1e-6 ||
            std::abs(bend.y - next_pts.back().y) > 1e-6) {
          next_pts.push_back(bend);
        }
        if (std::abs(free_end.x - next_pts.back().x) > 1e-6 ||
            std::abs(free_end.y - next_pts.back().y) > 1e-6) {
          next_pts.push_back(free_end);
        }
      }
      if (next_pts.size() >= 2) {
        d.attached_at_start = true;
        d.points = std::move(next_pts);
        EditPayload cmd;
        cmd.kind = EditPayload::Kind::kDeleteItems;
        cmd.removed_dangling_signals.push_back(before);
        cmd.dangling_signals.push_back(d);
        PushEditPayload(std::move(cmd),
                        QStringLiteral("Move Dangling Endpoint"));
      }
      break;
    }
  }
  update();
}

bool CanvasWidget::TryAutoConnectBlocks(localroute::Id target_block_id) {
  if (interaction_.selection.blocks.empty() ||
      interaction_.selection.blocks.count(target_block_id)) {
    return false;
  }
  const auto& view = ActiveView();
  const auto tit = view.all_blocks().find(target_block_id);
  if (tit == view.all_blocks().end()) return false;
  const localroute::Block& target = tit->second;

  std::vector<localroute::Id> dst_candidates;
  for (const auto& p : target.pins) {
    if (!IsPinConnected(target_block_id, p.id)) {
      dst_candidates.push_back(p.id);
    }
  }
  if (dst_candidates.empty()) return false;

  std::vector<localroute::Id> sources(interaction_.selection.blocks.begin(),
                                      interaction_.selection.blocks.end());
  std::sort(sources.begin(), sources.end());

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kAddItems;
  std::unordered_set<localroute::Id> used_dst_pins;
  for (localroute::Id sid : sources) {
    const auto sit = view.all_blocks().find(sid);
    if (sit == view.all_blocks().end()) continue;
    for (const auto& sp : sit->second.pins) {
      if (IsPinConnected(sid, sp.id)) continue;
      const PinHit src_hit{true, sid, sp.id, {}};
      for (localroute::Id dp_id : dst_candidates) {
        if (used_dst_pins.count(dp_id)) continue;
        const PinHit dst_hit{true, target_block_id, dp_id, {}};
        if (!ArePinsCompatible(src_hit, dst_hit)) continue;
        used_dst_pins.insert(dp_id);
        cmd.conns.push_back({0, sid, sp.id, target_block_id, dp_id});
        break;
      }
    }
  }
  // Plan first: an exhausted allocator must not leave half a batch installed.
  if (cmd.conns.empty() ||
      !CheckIdCapacity(scene_.routing.next_conn_id, cmd.conns.size()))
    return false;
  for (auto& conn : cmd.conns) {
    conn.id = scene_.routing.next_conn_id++;
    const PhysicalDomain da = EffectivePinDomain(conn.src, conn.sp);
    const PhysicalDomain db = EffectivePinDomain(conn.dst, conn.dp);
    if (da != PhysicalDomain::kNone && da == db) {
      CanvasSignalState& sig = canvas_model_.EnsureSignal(conn.id);
      sig.type = SignalType::kPhysical;
      sig.domain = da;
      cmd.signal_visuals.emplace_back(conn.id, sig);
    } else if (const CanvasSignalState* sv =
                   canvas_model_.FindSignal(conn.id)) {
      cmd.signal_visuals.emplace_back(conn.id, *sv);
    }
    AddConnectorIncremental(conn);
    if (const auto rit = ActiveView().all_routes().find(conn.id);
        rit != ActiveView().all_routes().end()) {
      cmd.after_routes.emplace_back(conn.id, rit->second);
    }
  }
  PushEditPayload(std::move(cmd), QStringLiteral("Auto-connect Blocks"));
  RefreshAfterIncrementalEdit();
  return true;
}

bool CanvasWidget::TryBranchToTargetBlock(localroute::Id conn_id,
                                          localroute::Id target_block_id) {
  const auto& view = ActiveView();
  const auto cit = view.all_conns().find(conn_id);
  const auto tit = view.all_blocks().find(target_block_id);
  if (cit == view.all_conns().end() || tit == view.all_blocks().end()) {
    return false;
  }
  const PinHit src_hit{true, cit->second.src, cit->second.sp, {}};
  for (const auto& p : tit->second.pins) {
    const PinHit dst_hit{true, target_block_id, p.id, {}};
    if (ArePinsCompatible(src_hit, dst_hit)) {
      AddWire(cit->second.src, cit->second.sp, target_block_id, p.id);
      return true;
    }
  }
  return false;
}

void CanvasWidget::CleanupDegenerateSolderJoints(localroute::Id src_block,
                                                 localroute::Id src_pin) {
  const auto& view = ActiveView();
  const auto& all_conns = view.all_conns();
  std::vector<localroute::Id> net_conns;
  for (localroute::Id cid : view.adjacent_conns(src_block)) {
    const auto cit = all_conns.find(cid);
    if (cit != all_conns.end() && cit->second.src == src_block &&
        cit->second.sp == src_pin) {
      net_conns.push_back(cid);
    }
  }
  // When a branch deletion brings logical fan-out back down to 1 connection (or
  // eliminates a shared T-junction), simplify collinear redundant bends on the
  // surviving wire(s) so no stray solder joint or zero-length segment remains.
  if (net_conns.size() <= 1) {
    for (localroute::Id cid : net_conns) {
      const auto rit = view.all_routes().find(cid);
      if (rit == view.all_routes().end() || rit->second.points.size() < 3) {
        continue;
      }
      localroute::Route r = rit->second;
      SimplifyPolyline(&r.points, 1e-4);
      if (mode_ == RouteMode::kSync && sync_router_) {
        sync_router_->RestoreRoute(cid, std::move(r));
      } else if (mode_ == RouteMode::kAsync && async_router_) {
        async_router_->RestoreRoute(cid, std::move(r));
      }
      UpdateRouteCacheForIds({cid});
    }
  }
}

void CanvasWidget::UpdateOrthogonalSegmentDrag(
    const QPointF& screen_pos, Qt::KeyboardModifiers modifiers) {
  auto* session_ptr = Gesture<SegmentDragSession>();
  if (!session_ptr) return;
  auto& session = *session_ptr;
  const QPointF world_pos = ScreenToWorld(screen_pos);
  if (world_pos == session.last_pointer.value_or(session.press_world)) return;
  session.last_pointer = world_pos;
  interaction_.block_drag.active_guides.clear();
  const auto id = session.connection;
  const bool vertical = session.vertical;
  const auto index = session.preview_index.value_or(session.press_index);
  double new_coord = vertical ? world_pos.x() : world_pos.y();
  const double press_coord =
      vertical ? session.press_world.x() : session.press_world.y();
  if (std::abs(new_coord - press_coord) <= 1e-6) {
    // Going back through MoveRouteSegment would leave automatic routes locked
    // and could retain an extra elbow inserted at a terminal segment.
    RestoreSegmentPreview();
    update();
    return;
  }

  const auto& view = ActiveView();
  const auto cit = view.all_conns().find(id);
  const auto rit = view.all_routes().find(id);
  if (cit == view.all_conns().end() || rit == view.all_routes().end() ||
      index + 1 >= rit->second.points.size())
    return;
  if (rit->second.points.size() >= 4) {
    const localroute::Conn& c = cit->second;
    const localroute::Block& src_b = view.block(c.src);
    const localroute::Block& dst_b = view.block(c.dst);
    const localroute::Point a = PinPos(src_b, c.sp);
    const localroute::Point b = PinPos(dst_b, c.dp);
    const double lead = interaction_config_.minimum_lead_out_world_px;

    // Enforce minimum Lead-out clearance & forbid dragging segment inside
    // start/end blocks when adjacent to endpoint ports.
    const std::size_t n = rit->second.points.size();
    if (index == 1) {
      if (vertical) {
        if (src_b.rect.r <= a.x + 1.0) {
          new_coord = std::max(new_coord, src_b.rect.r + lead);
        } else if (src_b.rect.l >= a.x - 1.0) {
          new_coord = std::min(new_coord, src_b.rect.l - lead);
        }
      } else {
        if (src_b.rect.b <= a.y + 1.0) {
          new_coord = std::max(new_coord, src_b.rect.b + lead);
        } else if (src_b.rect.t >= a.y - 1.0) {
          new_coord = std::min(new_coord, src_b.rect.t - lead);
        }
      }
    }
    if (index + 3 == n) {
      if (vertical) {
        if (dst_b.rect.l >= b.x - 1.0) {
          new_coord = std::min(new_coord, dst_b.rect.l - lead);
        } else if (dst_b.rect.r <= b.x + 1.0) {
          new_coord = std::max(new_coord, dst_b.rect.r + lead);
        }
      } else {
        if (dst_b.rect.t >= b.y - 1.0) {
          new_coord = std::min(new_coord, dst_b.rect.t - lead);
        } else if (dst_b.rect.b <= b.y + 1.0) {
          new_coord = std::max(new_coord, dst_b.rect.b + lead);
        }
      }
    }

    // Collinear snap to adjacent parallel segments (< 5px) or endpoint pins
    // unless Alt is held.
    if (!(modifiers & Qt::AltModifier)) {
      const double snap_tol =
          interaction_config_.collinear_merge_tolerance_px /
          std::max(zoom_, 0.25);
      double best_err = snap_tol + 1e-6;
      double snapped = new_coord;
      bool did_snap = false;
      for (const localroute::Point& pt : {a, b}) {
        const double ref = vertical ? pt.x : pt.y;
        const double err = std::abs(new_coord - ref);
        if (err <= snap_tol && err < best_err) {
          best_err = err;
          snapped = ref;
          did_snap = true;
        }
      }
      const auto& pts = rit->second.points;
      for (std::size_t j = 0; j + 1 < pts.size(); ++j) {
        if (j == index) continue;
        const bool j_vert = std::abs(pts[j].x - pts[j + 1].x) <= 1e-6;
        const bool j_horiz = std::abs(pts[j].y - pts[j + 1].y) <= 1e-6;
        if ((vertical && !j_vert) || (!vertical && !j_horiz)) {
          continue;
        }
        const double ref = vertical ? pts[j].x : pts[j].y;
        const double err = std::abs(new_coord - ref);
        if (err <= snap_tol && err < best_err) {
          best_err = err;
          snapped = ref;
          did_snap = true;
        }
      }
      if (did_snap) {
        new_coord = snapped;
        const double s0 = vertical ? std::min(a.y, b.y) : std::min(a.x, b.x);
        const double s1 = vertical ? std::max(a.y, b.y) : std::max(a.x, b.x);
        interaction_.block_drag.active_guides.push_back(
            {vertical, new_coord, s0 - 20.0, s1 + 20.0, false});
      }
    }
  }

  const auto& point = rit->second.points[index];
  if (std::abs(new_coord - (vertical ? point.x : point.y)) <= 1e-6) {
    update();
    return;
  }

  // Shared trunks can acquire new siblings as the segment moves. Only the
  // router knows the write set. Preserve the last pre-write image of each
  // candidate, then freeze it on the first successful edit of that wire.
  const auto& base = cit->second;
  for (const auto sibling : view.adjacent_conns(base.src)) {
    const auto conn = view.all_conns().find(sibling);
    const auto route = view.all_routes().find(sibling);
    if (conn == view.all_conns().end() || route == view.all_routes().end() ||
        conn->second.src != base.src || conn->second.sp != base.sp ||
        route->second.status == localroute::Status::kPending)
      continue;
    auto& candidate = session.candidates[sibling];
    if (!candidate.touched) candidate.before = route->second;
  }

  QElapsedTimer timer;
  timer.start();
  bool ok = false;
  std::vector<localroute::Id> changed;
  if (mode_ == RouteMode::kSync && sync_router_) {
    ok = sync_router_->MoveRouteSegment(id, index, new_coord, &changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    ok = async_router_->MoveRouteSegment(id, index, new_coord, &changed);
    if (ok) EnsureAsyncTimerRunning();
  }
  render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(render_state_.metrics.route_time_ms);
  if (ok) {
    for (const auto changed_id : changed) {
      if (const auto it = session.candidates.find(changed_id);
          it != session.candidates.end()) {
        it->second.touched = true;
      }
    }
    const auto rit2 = ActiveView().all_routes().find(id);
    if (rit2 != ActiveView().all_routes().end() &&
        rit2->second.points.size() >= 2) {
      const auto& pts = rit2->second.points;
      double best_err = std::numeric_limits<double>::max();
      bool best_mid = false;
      std::size_t best_j = 0;
      for (std::size_t j = 0; j + 1 < pts.size(); ++j) {
        const bool is_vert = std::abs(pts[j].x - pts[j + 1].x) <= 1e-6 &&
                             std::abs(pts[j].y - pts[j + 1].y) > 1e-6;
        const bool is_horiz = std::abs(pts[j].y - pts[j + 1].y) <= 1e-6 &&
                              std::abs(pts[j].x - pts[j + 1].x) > 1e-6;
        if ((vertical && !is_vert) || (!vertical && !is_horiz)) {
          continue;
        }
        const double coord = vertical ? pts[j].x : pts[j].y;
        const double err = std::abs(coord - new_coord);
        const bool is_mid = (pts.size() >= 4 && j >= 1 && j + 2 < pts.size());
        if (err < best_err - 1e-6 ||
            (std::abs(err - best_err) <= 1e-6 && is_mid && !best_mid)) {
          best_err = err;
          best_mid = is_mid;
          best_j = j;
        }
      }
      if (best_err < std::numeric_limits<double>::max()) {
        session.preview_index = best_j;
      }
    }
    UpdateRouteCacheForIds(changed);
    update();
    emit StatusChanged();
  }
}

void CanvasWidget::RestoreSegmentPreview() {
  auto* session = Gesture<SegmentDragSession>();
  if (!session) return;
  std::vector<std::pair<localroute::Id, localroute::Route>> restore;
  for (auto& [id, candidate] : session->candidates) {
    if (candidate.touched)
      restore.emplace_back(id, std::move(candidate.before));
  }
  session->candidates.clear();
  session->preview_index.reset();
  if (!restore.empty()) RestoreRoutesBatch(restore);
}

void CanvasWidget::FinishSegmentDrag(bool allow_click) {
  auto session_opt = TakeGesture<SegmentDragSession>();
  interaction_.pointer.drag_button = Qt::NoButton;
  interaction_.pointer.drag_kind = DragKind::kNone;
  interaction_.block_drag.active_guides.clear();
  setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                               : Qt::ArrowCursor);
  if (!session_opt) return;
  auto session = std::move(*session_opt);
  const auto id = session.connection;

  // Merge zero-length / collinear segments on dragged wire on mouse release.
  const auto& all_routes = ActiveView().all_routes();
  if (const auto rit = all_routes.find(id); session.preview_index &&
                                            rit != all_routes.end() &&
                                            rit->second.points.size() >= 3) {
    localroute::Route simplified = rit->second;
    const std::size_t before_sz = simplified.points.size();
    SimplifyPolyline(&simplified.points, 1e-3);
    if (simplified.points.size() != before_sz) {
      if (mode_ == RouteMode::kSync && sync_router_) {
        sync_router_->RestoreRoute(id, simplified);
      } else if (mode_ == RouteMode::kAsync && async_router_) {
        async_router_->RestoreRoute(id, simplified);
      }
      UpdateRouteCacheForIds({id});
    }
  }

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kModifyRoutes;
  const auto& updated_routes = ActiveView().all_routes();
  std::vector<std::pair<localroute::Id, localroute::Route>> unchanged;
  for (auto& [wire, candidate] : session.candidates) {
    if (!candidate.touched) continue;
    const auto rit = updated_routes.find(wire);
    if (rit == updated_routes.end()) continue;
    auto& before = candidate.before;
    if (rit->second.points == before.points) {
      unchanged.emplace_back(wire, std::move(before));
      continue;
    }
    cmd.before_routes.emplace_back(wire, std::move(before));
    cmd.after_routes.emplace_back(wire, rit->second);
  }
  if (!unchanged.empty()) RestoreRoutesBatch(unchanged);
  if (!cmd.after_routes.empty()) {
    interaction_.selection.has_last_signal_click = false;
    interaction_.selection.last_signal_click_conn_id = 0;
    PushEditPayload(std::move(cmd), QStringLiteral("Move Signal Segment"));
  } else if (allow_click && !session.last_pointer &&
             scene_.visual.simulation_preview_enabled && id != 0 &&
             ActiveView().all_conns().count(id)) {
    CanvasSignalState& s = canvas_model_.EnsureSignal(id);
    s.simulation_value_visible = !s.simulation_value_visible;
    MarkProjectModified();
  }
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

void CanvasWidget::UpdateVertexDiagonalDrag(const QPointF& screen_pos) {
  auto* session = Gesture<VertexDragSession>();
  if (!session) return;
  const auto id = session->connection;
  const auto index = session->vertex;
  const auto& routes = ActiveView().all_routes();
  const auto it = routes.find(id);
  if (it == routes.end() || index == 0 ||
      index + 1 >= it->second.points.size()) {
    return;
  }
  const QPointF world = ScreenToWorld(screen_pos);
  const localroute::Point point{world.x(), world.y()};
  if (it->second.points[index] == point) return;

  localroute::Route route = it->second;
  route.points[index] = point;
  route.user_modified = true;
  canvas_model_.EnsureSignal(id).is_diagonal_manual = true;
  session->previewed = true;
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->RestoreRoute(id, std::move(route));
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->RestoreRoute(id, std::move(route));
  }
  UpdateRouteCacheForIds({id});
  update();
}

void CanvasWidget::CancelVertexDrag() {
  auto session_opt = TakeGesture<VertexDragSession>();
  if (!session_opt) return;
  auto session = std::move(*session_opt);
  const auto id = session.connection;
  if (!session.previewed || !ActiveView().all_conns().count(id)) return;
  if (auto* signal = canvas_model_.FindSignal(id)) {
    signal->is_diagonal_manual = session.was_manual_diagonal;
  }
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->RestoreRoute(id, std::move(session.before));
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->RestoreRoute(id, std::move(session.before));
  }
  UpdateRouteCacheForIds({id});
}

void CanvasWidget::FinishVertexDrag() {
  interaction_.pointer.drag_kind = DragKind::kNone;
  setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                               : Qt::ArrowCursor);
  const auto* active = Gesture<VertexDragSession>();
  if (!active) return;
  const auto id = active->connection;
  const auto& routes = ActiveView().all_routes();
  const auto it = routes.find(id);
  if (!active->previewed || it == routes.end() ||
      it->second.points == active->before.points) {
    CancelVertexDrag();
  } else {
    auto session_opt = TakeGesture<VertexDragSession>();
    if (!session_opt) return;
    auto session = std::move(*session_opt);
    EditPayload cmd;
    cmd.kind = EditPayload::Kind::kModifyRoutes;
    cmd.before_routes.emplace_back(id, std::move(session.before));
    cmd.after_routes.emplace_back(id, it->second);
    if (const auto* signal = canvas_model_.FindSignal(id);
        signal && session.was_manual_diagonal != signal->is_diagonal_manual) {
      CanvasSignalState before;
      before.is_diagonal_manual = session.was_manual_diagonal;
      CanvasSignalState after;
      after.is_diagonal_manual = signal->is_diagonal_manual;
      cmd.signal_visuals.emplace_back(id, std::move(before));
      cmd.added_signal_visuals.emplace_back(id, std::move(after));
    }
    interaction_.selection.has_last_signal_click = false;
    interaction_.selection.last_signal_click_conn_id = 0;
    PushEditPayload(std::move(cmd), QStringLiteral("Edit Diagonal Vertex"));
  }
  SyncActionBarOverlay();
  update();
}

CanvasWidget::ReattachHit CanvasWidget::ResolveReattachHit(
    const QPointF& screen_pos) const {
  const auto* session = Gesture<ReattachEndpointSession>();
  if (!session) return {{}, {}, true};
  const auto& original = session->original;
  const auto& anchor = session->anchor;
  const auto pin =
      HitTestPin(screen_pos, interaction_config_.port_hit_radius_px, true);
  if (pin.valid) {
    const bool same_endpoint =
        session->move_source
            ? pin.block_id == original.src && pin.pin_id == original.sp
            : pin.block_id == original.dst && pin.pin_id == original.dp;
    if (same_endpoint) return {pin, {}, true};
    if (!ShouldSkipOppositeBusbarPin(anchor, pin)) {
      if (ArePinsCompatible(anchor, pin, &original)) return {pin, {}, false};
      // An incompatible pin is not a request to disconnect the wire.
      return {{}, {}, true};
    }
  }
  const auto busbar = HitTestBusbarAttachTarget(screen_pos, anchor);
  return {{}, busbar, pin.valid && !busbar.valid};
}

void CanvasWidget::UpdateReattachEndpointDrag(const QPointF& screen_pos) {
  const auto hit = ResolveReattachHit(screen_pos);
  interaction_.wiring.hover_pin = hit.pin;
  interaction_.wiring.hover_busbar_target = hit.busbar;
  interaction_.pointer.drag_current_world = ScreenToWorld(screen_pos);
  if (hit.pin.valid || hit.busbar.valid) {
    const auto& p = hit.pin.valid ? hit.pin.world_pos : hit.busbar.world_pos;
    interaction_.pointer.drag_current_world = QPointF(p.x, p.y);
  }
  setCursor(hit.busbar.valid ? canvas_cursors::ArrowPlusBoxCursor()
                             : canvas_cursors::HollowCircleCursor());
  update();
}

void CanvasWidget::ClearReattachPreview() {
  interaction_.pointer.drag_kind = DragKind::kNone;
  interaction_.pointer.drag_button = Qt::NoButton;
  active_gesture_.emplace<std::monostate>();
  interaction_.wiring.hover_pin = {};
  interaction_.wiring.hover_busbar_target = {};
  setCursor(interaction_.pointer.space_pressed ? Qt::OpenHandCursor
                                               : Qt::ArrowCursor);
  update();
}

void CanvasWidget::FinishReattachEndpointDrag(const QPointF& screen_pos) {
  // A release may arrive without a final move. Hover is paint state only.
  const auto* active = Gesture<ReattachEndpointSession>();
  if (!active) {
    ClearReattachPreview();
    return;
  }
  const auto hit = ResolveReattachHit(screen_pos);
  const auto session = *active;
  ClearReattachPreview();
  if (hit.cancel || screen_pos == session.press_screen ||
      !rect().contains(screen_pos.toPoint())) {
    return;
  }

  const auto& old_conn = session.original;
  const auto& view = ActiveView();
  const auto cit = view.all_conns().find(old_conn.id);
  if (cit == view.all_conns().end() || cit->second.src != old_conn.src ||
      cit->second.sp != old_conn.sp || cit->second.dst != old_conn.dst ||
      cit->second.dp != old_conn.dp) {
    return;
  }
  const bool disconnect = !hit.pin.valid && !hit.busbar.valid;
  if (disconnect) {
    const QPointF delta = screen_pos - session.press_screen;
    if (std::hypot(delta.x(), delta.y()) < QApplication::startDragDistance() ||
        HitTestBlock(ScreenToWorld(screen_pos)) !=
            std::numeric_limits<localroute::Id>::max()) {
      return;
    }
  }
  // A dynamic busbar target needs a fresh pin. Check before removing the
  // original wire; pruning an orphan below can only lower the largest ID.
  if (hit.busbar.valid) {
    if (!hit.busbar.block_id || !view.all_blocks().count(hit.busbar.block_id) ||
        !IsBusbarBlock(hit.busbar.block_id)) {
      return;
    }
    for (const auto& pin : view.block(hit.busbar.block_id).pins) {
      if (pin.id == std::numeric_limits<localroute::Id>::max()) return;
    }
  }
  if (!CheckIdCapacity(scene_.routing.next_conn_id)) return;

  EditPayload detach;
  detach.kind = EditPayload::Kind::kDeleteItems;
  detach.conns.push_back(old_conn);
  if (const auto rit = view.all_routes().find(old_conn.id);
      rit != view.all_routes().end()) {
    detach.before_routes.emplace_back(old_conn.id, rit->second);
  }
  CanvasSignalState visual;
  if (const auto* signal = canvas_model_.FindSignal(old_conn.id)) {
    visual = *signal;
    detach.signal_visuals.emplace_back(old_conn.id, visual);
  }
  const auto old_block = session.move_source ? old_conn.src : old_conn.dst;
  const auto old_pin = session.move_source ? old_conn.sp : old_conn.dp;
  const auto prune_old_pin = [&] {
    if (IsBusbarBlock(old_block)) {
      PruneOrphanBusbarPins({{old_block, old_pin}}, true);
    }
  };

  interaction_.selection.highlighted_conns.erase(old_conn.id);
  RemoveConnectorIncremental(old_conn.id);
  if (disconnect) {
    const auto end_world = ScreenToWorld(screen_pos);
    const auto start = session.anchor.world_pos;
    CanvasDanglingSignal dangling;
    dangling.id = scene_.routing.next_conn_id++;
    dangling.z_order = canvas_model_.NextZOrder();
    dangling.attached_block_id = session.anchor.block_id;
    dangling.attached_pin_id = session.anchor.pin_id;
    dangling.attached_at_start = true;
    dangling.is_output_free_end = !session.move_source;
    dangling.visual = std::move(visual);
    dangling.points = {
        start, {end_world.x(), start.y}, {end_world.x(), end_world.y()}};
    canvas_model_.AddDanglingSignal(dangling);
    CleanupDegenerateSolderJoints(old_conn.src, old_conn.sp);
    detach.dangling_signals.push_back(std::move(dangling));
    scene_.pages.undo_stack->beginMacro(QStringLiteral("Disconnect Signal"));
    PushEditPayload(std::move(detach), QStringLiteral("Disconnect Signal"),
                    true);
    prune_old_pin();
  } else {
    scene_.pages.undo_stack->beginMacro(QStringLiteral("Reattach Signal"));
    auto block = hit.pin.block_id;
    auto pin = hit.pin.pin_id;
    if (hit.busbar.valid) {
      PushEditPayload(std::move(detach), QStringLiteral("Detach"), true);
      prune_old_pin();
      block = hit.busbar.block_id;
      pin = CreateDynamicBusbarPin(hit.busbar, true);
      if (pin == 0) {
        scene_.pages.undo_stack->endMacro();
        scene_.pages.undo_stack->undo();
        RefreshAfterIncrementalEdit();
        return;
      }
      if (const auto* bus = canvas_model_.FindBlock(block)) {
        visual.type = SignalType::kPhysical;
        visual.domain = bus->domain;
      }
    }
    localroute::Conn next = old_conn;
    next.id = scene_.routing.next_conn_id++;
    if (session.move_source) {
      next.src = block;
      next.sp = pin;
    } else {
      next.dst = block;
      next.dp = pin;
    }
    canvas_model_.EnsureSignal(next.id) = visual;
    AddConnectorIncremental(next);
    interaction_.selection.highlighted_conns.insert(next.id);

    EditPayload attach;
    attach.kind = EditPayload::Kind::kAddItems;
    attach.conns.push_back(next);
    attach.signal_visuals.emplace_back(next.id, std::move(visual));
    if (const auto rit = ActiveView().all_routes().find(next.id);
        rit != ActiveView().all_routes().end()) {
      attach.after_routes.emplace_back(next.id, rit->second);
    }
    if (!hit.busbar.valid) {
      PushEditPayload(std::move(detach), QStringLiteral("Detach"), true);
    }
    PushEditPayload(std::move(attach), QStringLiteral("Attach"), true);
    if (!hit.busbar.valid) prune_old_pin();
  }
  scene_.pages.undo_stack->endMacro();
  RefreshAfterIncrementalEdit();
}

std::vector<localroute::Id> CanvasWidget::CollectBranchSubtreeConns(
    localroute::Id hit_cid, const QPointF& screen_pos,
    localroute::Point* out_click_world) const {
  const auto& view = ActiveView();
  const auto& all_conns = view.all_conns();
  const auto& routes = view.all_routes();
  const auto cit = all_conns.find(hit_cid);
  if (cit == all_conns.end()) return {};

  auto get_pts = [&](localroute::Id cid) -> std::vector<localroute::Point> {
    const auto rit = routes.find(cid);
    if (rit != routes.end() &&
        rit->second.status != localroute::Status::kPending &&
        rit->second.points.size() >= 2) {
      return rit->second.points;
    }
    return view.Preview(cid);
  };

  const std::vector<localroute::Point> hit_pts = get_pts(hit_cid);
  const QPointF world_pos = ScreenToWorld(screen_pos);
  if (hit_pts.size() < 2) {
    if (out_click_world) {
      *out_click_world = {world_pos.x(), world_pos.y()};
    }
    return {hit_cid};
  }

  std::size_t best_seg = 0;
  double best_d2 = std::numeric_limits<double>::max();
  for (std::size_t j = 0; j + 1 < hit_pts.size(); ++j) {
    const QPointF a =
        WorldToScreen(QPointF(hit_pts[j].x, hit_pts[j].y));
    const QPointF b =
        WorldToScreen(QPointF(hit_pts[j + 1].x, hit_pts[j + 1].y));
    const double d2 = PointToSegDistSq(screen_pos, a, b);
    if (d2 < best_d2) {
      best_d2 = d2;
      best_seg = j;
    }
  }
  const localroute::Point& sp0 = hit_pts[best_seg];
  const localroute::Point& sp1 = hit_pts[best_seg + 1];
  const localroute::Point proj =
      ProjectPointToSeg(world_pos, QPointF(sp0.x, sp0.y), QPointF(sp1.x, sp1.y));
  if (out_click_world) {
    *out_click_world = proj;
  }

  const bool click_horiz =
      std::abs(sp0.y - sp1.y) <= 1e-4 && std::abs(sp0.x - sp1.x) > 1e-6;
  const bool click_vert =
      std::abs(sp0.x - sp1.x) <= 1e-4 && std::abs(sp0.y - sp1.y) > 1e-6;

  const CanvasSignalState* hit_sig = canvas_model_.FindSignal(hit_cid);
  const bool is_physical_net =
      (hit_sig && hit_sig->type == SignalType::kPhysical);
  std::vector<localroute::Id> candidates;
  if (is_physical_net) {
    const auto& net_ids = CachedConnectionNetIds();
    const auto nit = net_ids.find(hit_cid);
    if (nit != net_ids.end()) {
      for (const auto& kv : net_ids) {
        if (kv.second == nit->second) {
          candidates.push_back(kv.first);
        }
      }
    }
  } else {
    const localroute::Conn& base = cit->second;
    for (localroute::Id adj : view.adjacent_conns(base.src)) {
      const auto acit = all_conns.find(adj);
      if (acit != all_conns.end() && acit->second.src == base.src &&
          acit->second.sp == base.sp) {
        candidates.push_back(adj);
      }
    }
  }

  constexpr double kTolWorld = 0.1;
  std::vector<localroute::Id> result{hit_cid};
  if (is_physical_net) {
    for (localroute::Id cid : candidates) {
      if (cid == hit_cid) continue;
      const std::vector<localroute::Point> pts = get_pts(cid);
      bool passes = false;
      for (std::size_t j = 0; j + 1 < pts.size(); ++j) {
        const localroute::Point& a = pts[j];
        const localroute::Point& b = pts[j + 1];
        if (click_horiz) {
          if (std::abs(a.y - b.y) <= 1e-2 &&
              std::abs(a.y - proj.y) <= kTolWorld &&
              proj.x >= std::min(a.x, b.x) - 0.05 &&
              proj.x <= std::max(a.x, b.x) + 0.05) {
            passes = true;
            break;
          }
        } else if (click_vert) {
          if (std::abs(a.x - b.x) <= 1e-2 &&
              std::abs(a.x - proj.x) <= kTolWorld &&
              proj.y >= std::min(a.y, b.y) - 0.05 &&
              proj.y <= std::max(a.y, b.y) + 0.05) {
            passes = true;
            break;
          }
        } else {
          const localroute::Point q = ProjectPointToSeg(
              QPointF(proj.x, proj.y), QPointF(a.x, a.y), QPointF(b.x, b.y));
          const double dx = q.x - proj.x;
          const double dy = q.y - proj.y;
          if (dx * dx + dy * dy <= kTolWorld * kTolWorld) {
            passes = true;
            break;
          }
        }
      }
      if (passes) result.push_back(cid);
    }
  } else {
    // Non-physical signal network: verify each candidate follows hit_pts's
    // continuous prefix from source up to the click projection point.
    std::vector<localroute::Point> prefix_pts;
    prefix_pts.reserve(best_seg + 2);
    for (std::size_t i = 0; i <= best_seg; ++i) {
      prefix_pts.push_back(hit_pts[i]);
    }
    if (std::hypot(proj.x - prefix_pts.back().x, proj.y - prefix_pts.back().y) >
        1e-6) {
      prefix_pts.push_back(proj);
    }
    std::vector<double> cum_len(prefix_pts.size(), 0.0);
    for (std::size_t i = 1; i < prefix_pts.size(); ++i) {
      cum_len[i] = cum_len[i - 1] +
                   std::hypot(prefix_pts[i].x - prefix_pts[i - 1].x,
                              prefix_pts[i].y - prefix_pts[i - 1].y);
    }
    const double prefix_len = cum_len.back();

    for (localroute::Id cid : candidates) {
      if (cid == hit_cid) continue;
      const std::vector<localroute::Point> pts = get_pts(cid);
      if (pts.size() < 2) continue;
      if (prefix_len <= kTolWorld) {
        if (std::hypot(pts.front().x - hit_pts.front().x,
                       pts.front().y - hit_pts.front().y) <= kTolWorld) {
          result.push_back(cid);
        }
        continue;
      }
      std::vector<std::pair<double, double>> intervals;
      for (std::size_t i = 0; i + 1 < prefix_pts.size(); ++i) {
        const double seg_len = cum_len[i + 1] - cum_len[i];
        if (seg_len <= 1e-6) continue;
        const localroute::Point& pa = prefix_pts[i];
        const localroute::Point& pb = prefix_pts[i + 1];
        const bool pa_h = std::abs(pa.y - pb.y) <= 1e-2;
        const bool pa_v = std::abs(pa.x - pb.x) <= 1e-2;
        for (std::size_t j = 0; j + 1 < pts.size(); ++j) {
          const localroute::Point& ca = pts[j];
          const localroute::Point& cb = pts[j + 1];
          if (pa_h && std::abs(ca.y - cb.y) <= 1e-2 &&
              std::abs(pa.y - ca.y) <= kTolWorld) {
            const double lo =
                std::max(std::min(pa.x, pb.x), std::min(ca.x, cb.x));
            const double hi =
                std::min(std::max(pa.x, pb.x), std::max(ca.x, cb.x));
            if (hi > lo + 1e-4) {
              const double s0 = cum_len[i] + std::abs(lo - pa.x);
              const double s1 = cum_len[i] + std::abs(hi - pa.x);
              intervals.emplace_back(std::min(s0, s1), std::max(s0, s1));
            }
          } else if (pa_v && std::abs(ca.x - cb.x) <= 1e-2 &&
                     std::abs(pa.x - ca.x) <= kTolWorld) {
            const double lo =
                std::max(std::min(pa.y, pb.y), std::min(ca.y, cb.y));
            const double hi =
                std::min(std::max(pa.y, pb.y), std::max(ca.y, cb.y));
            if (hi > lo + 1e-4) {
              const double s0 = cum_len[i] + std::abs(lo - pa.y);
              const double s1 = cum_len[i] + std::abs(hi - pa.y);
              intervals.emplace_back(std::min(s0, s1), std::max(s0, s1));
            }
          } else if (!pa_h && !pa_v) {
            const localroute::Point qa = ProjectPointToSeg(
                QPointF(pa.x, pa.y), QPointF(ca.x, ca.y), QPointF(cb.x, cb.y));
            const localroute::Point qb = ProjectPointToSeg(
                QPointF(pb.x, pb.y), QPointF(ca.x, ca.y), QPointF(cb.x, cb.y));
            if (std::hypot(qa.x - pa.x, qa.y - pa.y) <= kTolWorld &&
                std::hypot(qb.x - pb.x, qb.y - pb.y) <= kTolWorld) {
              intervals.emplace_back(cum_len[i], cum_len[i + 1]);
            }
          }
        }
      }
      if (intervals.empty()) continue;
      std::sort(intervals.begin(), intervals.end());
      if (intervals.front().first > kTolWorld) continue;
      double cov_end = intervals.front().second;
      for (std::size_t k = 1; k < intervals.size(); ++k) {
        if (intervals[k].first <= cov_end + kTolWorld) {
          cov_end = std::max(cov_end, intervals[k].second);
        } else {
          break;
        }
      }
      if (cov_end >= prefix_len - kTolWorld) {
        result.push_back(cid);
      }
    }
  }
  std::sort(result.begin(), result.end());
  result.erase(std::unique(result.begin(), result.end()), result.end());
  return result;
}

