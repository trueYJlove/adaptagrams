#include <algorithm>
#include <cmath>
#include <limits>
#include <unordered_set>

#include "canvas_cursors.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas_geometry;

bool CanvasWidget::IsPinConnected(localroute::Id block_id,
                                  localroute::Id pin_id) const {
  const auto it = connected_pins_by_block_.find(block_id);
  if (it == connected_pins_by_block_.end()) return false;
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

bool CanvasWidget::ArePinsCompatible(const PinHit& a, const PinHit& b) const {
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

  const PhysicalDomain da = EffectivePinDomain(a.block_id, a.pin_id);
  const PhysicalDomain db = EffectivePinDomain(b.block_id, b.pin_id);
  if (da != PhysicalDomain::kNone || db != PhysicalDomain::kNone) {
    return da == db;
  }

  const bool a_in = IsInputPinSide(ClassifyPinSide(*pa));
  const bool b_in = IsInputPinSide(ClassifyPinSide(*pb));
  if (a_in == b_in) return false;
  const PinHit& in_hit = a_in ? a : b;
  if (IsPinConnected(in_hit.block_id, in_hit.pin_id)) {
    return false;
  }
  return true;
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
  for (localroute::Id cid : route_spatial_index_.Query(probe)) {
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
        best = {true, cid, cit->second.src, cit->second.sp, proj};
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

  undo_stack_->beginMacro(QStringLiteral("Connect to Busbar"));
  const localroute::Id new_pin_id = CreateDynamicBusbarPin(target, true);
  localroute::Id conn_id = 0;
  if (new_pin_id != 0) {
    conn_id = AddWire(src_block, src_pin, target.block_id, new_pin_id);
  }
  undo_stack_->endMacro();
  return conn_id;
}

void CanvasWidget::StartPortClickConnect(const PinHit& pin) {
  click_connect_active_ = true;
  click_connect_src_ = pin;
  wire_src_ = pin;
  compatible_port_targets_ = CollectCompatiblePortTargets(pin);
  update();
}

void CanvasWidget::CancelPortClickConnect() {
  click_connect_active_ = false;
  click_connect_src_ = PinHit{};
  compatible_port_targets_.clear();
  update();
}

bool CanvasWidget::TryAutoConnectBlocks(localroute::Id target_block_id) {
  if (selected_blocks_.empty() || selected_blocks_.count(target_block_id)) {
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

  std::vector<localroute::Id> sources(selected_blocks_.begin(),
                                      selected_blocks_.end());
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
        const localroute::Id cid = next_conn_id_++;
        const localroute::Conn conn{cid, sid, sp.id, target_block_id, dp_id};
        const PhysicalDomain da = EffectivePinDomain(sid, sp.id);
        const PhysicalDomain db = EffectivePinDomain(target_block_id, dp_id);
        if (da != PhysicalDomain::kNone && da == db) {
          CanvasSignalState& sig = canvas_model_.EnsureSignal(cid);
          sig.type = SignalType::kPhysical;
          sig.domain = da;
          cmd.signal_visuals.emplace_back(cid, sig);
        } else if (const CanvasSignalState* sv = canvas_model_.FindSignal(cid)) {
          cmd.signal_visuals.emplace_back(cid, *sv);
        }
        AddConnectorIncremental(conn);
        cmd.conns.push_back(conn);
        if (const auto rit = ActiveView().all_routes().find(cid);
            rit != ActiveView().all_routes().end()) {
          cmd.after_routes.emplace_back(cid, rit->second);
        }
        break;
      }
    }
  }
  if (cmd.conns.empty()) return false;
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
  active_guides_.clear();
  const QPointF world_pos = ScreenToWorld(screen_pos);
  double new_coord = drag_seg_is_vertical_ ? world_pos.x() : world_pos.y();

  const auto& view = ActiveView();
  const auto cit = view.all_conns().find(drag_seg_conn_id_);
  const auto rit = view.all_routes().find(drag_seg_conn_id_);
  if (cit != view.all_conns().end() && rit != view.all_routes().end() &&
      rit->second.points.size() >= 4) {
    const localroute::Conn& c = cit->second;
    const localroute::Block& src_b = view.block(c.src);
    const localroute::Block& dst_b = view.block(c.dst);
    const localroute::Point a = PinPos(src_b, c.sp);
    const localroute::Point b = PinPos(dst_b, c.dp);
    const double lead = interaction_config_.minimum_lead_out_world_px;

    // Enforce minimum Lead-out clearance & forbid dragging segment inside
    // start/end blocks when adjacent to endpoint ports.
    const std::size_t n = rit->second.points.size();
    if (drag_seg_index_ == 1) {
      if (drag_seg_is_vertical_) {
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
    if (drag_seg_index_ + 3 == n) {
      if (drag_seg_is_vertical_) {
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
        const double ref = drag_seg_is_vertical_ ? pt.x : pt.y;
        const double err = std::abs(new_coord - ref);
        if (err <= snap_tol && err < best_err) {
          best_err = err;
          snapped = ref;
          did_snap = true;
        }
      }
      const auto& pts = rit->second.points;
      for (std::size_t j = 0; j + 1 < pts.size(); ++j) {
        if (j == drag_seg_index_) continue;
        const bool j_vert = std::abs(pts[j].x - pts[j + 1].x) <= 1e-6;
        const bool j_horiz = std::abs(pts[j].y - pts[j + 1].y) <= 1e-6;
        if ((drag_seg_is_vertical_ && !j_vert) ||
            (!drag_seg_is_vertical_ && !j_horiz)) {
          continue;
        }
        const double ref = drag_seg_is_vertical_ ? pts[j].x : pts[j].y;
        const double err = std::abs(new_coord - ref);
        if (err <= snap_tol && err < best_err) {
          best_err = err;
          snapped = ref;
          did_snap = true;
        }
      }
      if (did_snap) {
        new_coord = snapped;
        const double s0 =
            drag_seg_is_vertical_ ? std::min(a.y, b.y) : std::min(a.x, b.x);
        const double s1 =
            drag_seg_is_vertical_ ? std::max(a.y, b.y) : std::max(a.x, b.x);
        active_guides_.push_back(
            {drag_seg_is_vertical_, new_coord, s0 - 20.0, s1 + 20.0, false});
      }
    }
  }

  QElapsedTimer timer;
  timer.start();
  bool ok = false;
  std::vector<localroute::Id> changed;
  if (mode_ == RouteMode::kSync && sync_router_) {
    ok = sync_router_->MoveRouteSegment(drag_seg_conn_id_, drag_seg_index_,
                                        new_coord, &changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    ok = async_router_->MoveRouteSegment(drag_seg_conn_id_, drag_seg_index_,
                                         new_coord, &changed);
    if (ok) EnsureAsyncTimerRunning();
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  if (ok) {
    const auto rit2 = ActiveView().all_routes().find(drag_seg_conn_id_);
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
        if ((drag_seg_is_vertical_ && !is_vert) ||
            (!drag_seg_is_vertical_ && !is_horiz)) {
          continue;
        }
        const double coord = drag_seg_is_vertical_ ? pts[j].x : pts[j].y;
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
        drag_seg_index_ = best_j;
      }
    }
    UpdateRouteCacheForIds(
        changed.empty() ? std::vector<localroute::Id>{drag_seg_conn_id_}
                        : changed);
    update();
    emit StatusChanged();
  }
}

void CanvasWidget::FinishSegmentDrag() {
  drag_kind_ = DragKind::kNone;
  active_guides_.clear();
  setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);

  // Merge zero-length / collinear segments on dragged wire on mouse release.
  const auto& all_routes = ActiveView().all_routes();
  if (const auto rit = all_routes.find(drag_seg_conn_id_);
      rit != all_routes.end() && rit->second.points.size() >= 3) {
    localroute::Route simplified = rit->second;
    const std::size_t before_sz = simplified.points.size();
    SimplifyPolyline(&simplified.points, 1e-3);
    if (simplified.points.size() != before_sz) {
      if (mode_ == RouteMode::kSync && sync_router_) {
        sync_router_->RestoreRoute(drag_seg_conn_id_, simplified);
      } else if (mode_ == RouteMode::kAsync && async_router_) {
        async_router_->RestoreRoute(drag_seg_conn_id_, simplified);
      }
      UpdateRouteCacheForIds({drag_seg_conn_id_});
    }
  }

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kModifyRoutes;
  const auto& updated_routes = ActiveView().all_routes();
  for (const auto& kv : seg_drag_before_routes_) {
    const auto rit = updated_routes.find(kv.first);
    if (rit != updated_routes.end() &&
        (!(rit->second.points == kv.second.points) ||
         rit->second.status != kv.second.status ||
         rit->second.user_modified != kv.second.user_modified)) {
      cmd.before_routes.push_back(kv);
      cmd.after_routes.emplace_back(kv.first, rit->second);
    }
  }
  seg_drag_before_routes_.clear();
  if (!cmd.after_routes.empty()) {
    PushEditPayload(std::move(cmd), QStringLiteral("Move Signal Segment"));
  } else if (simulation_visual_preview_enabled_ && drag_seg_conn_id_ != 0 &&
             ActiveView().all_conns().count(drag_seg_conn_id_)) {
    CanvasSignalState& s = canvas_model_.EnsureSignal(drag_seg_conn_id_);
    s.simulation_value_visible = !s.simulation_value_visible;
  }
  update();
  emit StatusChanged();
}

void CanvasWidget::UpdateVertexDiagonalDrag(const QPointF& screen_pos,
                                            Qt::KeyboardModifiers /*mods*/) {
  const QPointF world = ScreenToWorld(screen_pos);
  const auto& view = ActiveView();
  const auto rit = view.all_routes().find(drag_seg_conn_id_);
  if (rit == view.all_routes().end() ||
      drag_vertex_index_ == 0 ||
      drag_vertex_index_ + 1 >= rit->second.points.size()) {
    return;
  }
  localroute::Route r = rit->second;
  r.points[drag_vertex_index_] = {world.x(), world.y()};
  r.user_modified = true;
  canvas_model_.EnsureSignal(drag_seg_conn_id_).is_diagonal_manual = true;
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->RestoreRoute(drag_seg_conn_id_, std::move(r));
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->RestoreRoute(drag_seg_conn_id_, std::move(r));
  }
  UpdateRouteCacheForIds({drag_seg_conn_id_});
  update();
}

void CanvasWidget::FinishVertexDrag() {
  drag_kind_ = DragKind::kNone;
  setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kModifyRoutes;
  const auto& all_routes = ActiveView().all_routes();
  auto has_diagonal = [](const std::vector<localroute::Point>& pts) {
    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
      if (std::abs(pts[i].x - pts[i + 1].x) > 1e-4 &&
          std::abs(pts[i].y - pts[i + 1].y) > 1e-4) {
        return true;
      }
    }
    return false;
  };
  for (const auto& kv : seg_drag_before_routes_) {
    const auto rit = all_routes.find(kv.first);
    if (rit != all_routes.end() && !(rit->second.points == kv.second.points)) {
      cmd.before_routes.push_back(kv);
      cmd.after_routes.emplace_back(kv.first, rit->second);
      CanvasSignalState before_vis;
      if (const CanvasSignalState* cur = canvas_model_.FindSignal(kv.first)) {
        before_vis = *cur;
        cmd.added_signal_visuals.emplace_back(kv.first, *cur);
      }
      before_vis.is_diagonal_manual = has_diagonal(kv.second.points);
      cmd.signal_visuals.emplace_back(kv.first, std::move(before_vis));
    }
  }
  seg_drag_before_routes_.clear();
  if (!cmd.after_routes.empty()) {
    PushEditPayload(std::move(cmd), QStringLiteral("Edit Diagonal Vertex"));
  }
  update();
}

void CanvasWidget::UpdateReattachEndpointDrag(const QPointF& screen_pos) {
  drag_current_world_ = ScreenToWorld(screen_pos);
  hover_busbar_target_ = BusbarAttachTarget{};
  PinHit target =
      HitTestPin(screen_pos, interaction_config_.port_hit_radius_px);
  if (ShouldSkipOppositeBusbarPin(wire_src_, target)) {
    target = PinHit{};
  }
  bool matches_self_endpoint = false;
  if (target.valid) {
    const auto cit = ActiveView().all_conns().find(drag_seg_conn_id_);
    if (cit != ActiveView().all_conns().end()) {
      matches_self_endpoint =
          (reattach_is_start_ && target.block_id == cit->second.src &&
           target.pin_id == cit->second.sp) ||
          (!reattach_is_start_ && target.block_id == cit->second.dst &&
           target.pin_id == cit->second.dp);
    }
  }
  if (target.valid &&
      (matches_self_endpoint || ArePinsCompatible(wire_src_, target))) {
    hover_pin_ = target;
    drag_current_world_ = QPointF(target.world_pos.x, target.world_pos.y);
    setCursor(canvas_cursors::HollowCircleCursor());
  } else {
    hover_pin_ = PinHit{};
    hover_busbar_target_ = HitTestBusbarAttachTarget(screen_pos, wire_src_);
    if (hover_busbar_target_.valid) {
      drag_current_world_ = QPointF(hover_busbar_target_.world_pos.x,
                                    hover_busbar_target_.world_pos.y);
      setCursor(canvas_cursors::ArrowPlusBoxCursor());
    } else {
      setCursor(canvas_cursors::HollowCircleCursor());
    }
  }
  update();
}

void CanvasWidget::FinishReattachEndpointDrag(const QPointF& screen_pos) {
  drag_kind_ = DragKind::kNone;
  setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
  PinHit target = hover_pin_;
  BusbarAttachTarget busbar_target = hover_busbar_target_;
  hover_pin_ = PinHit{};
  hover_busbar_target_ = BusbarAttachTarget{};
  if (ShouldSkipOppositeBusbarPin(wire_src_, target)) {
    target = PinHit{};
    if (!busbar_target.valid) {
      busbar_target = HitTestBusbarAttachTarget(screen_pos, wire_src_);
    }
  }

  const auto& view = ActiveView();
  const auto cit = view.all_conns().find(drag_seg_conn_id_);
  if (cit == view.all_conns().end()) {
    wire_src_ = PinHit{};
    update();
    return;
  }
  const localroute::Conn old_conn = cit->second;
  if (target.valid &&
      ((reattach_is_start_ && target.block_id == old_conn.src &&
        target.pin_id == old_conn.sp) ||
       (!reattach_is_start_ && target.block_id == old_conn.dst &&
        target.pin_id == old_conn.dp))) {
    wire_src_ = PinHit{};
    update();
    return;
  }
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kModifyRoutes;
  cmd.conns.push_back(old_conn);
  if (const auto rit = view.all_routes().find(old_conn.id);
      rit != view.all_routes().end()) {
    cmd.before_routes.emplace_back(old_conn.id, rit->second);
  }
  if (const CanvasSignalState* vis = canvas_model_.FindSignal(old_conn.id)) {
    cmd.signal_visuals.emplace_back(old_conn.id, *vis);
  }
  const localroute::Id old_detached_block =
      reattach_is_start_ ? old_conn.src : old_conn.dst;
  const localroute::Id old_detached_pin =
      reattach_is_start_ ? old_conn.sp : old_conn.dp;

  if (target.valid && ArePinsCompatible(wire_src_, target)) {
    // Reattach wire to new compatible port.
    localroute::Conn new_conn = old_conn;
    new_conn.id = next_conn_id_++;
    if (reattach_is_start_) {
      new_conn.src = target.block_id;
      new_conn.sp = target.pin_id;
    } else {
      new_conn.dst = target.block_id;
      new_conn.dp = target.pin_id;
    }
    CanvasSignalState preserved_vis;
    if (const CanvasSignalState* vis = canvas_model_.FindSignal(old_conn.id)) {
      preserved_vis = *vis;
    }
    highlighted_conns_.erase(old_conn.id);
    RemoveConnectorIncremental(old_conn.id);
    canvas_model_.EnsureSignal(new_conn.id) = preserved_vis;
    AddConnectorIncremental(new_conn);
    highlighted_conns_.insert(new_conn.id);

    undo_stack_->beginMacro(QStringLiteral("Reattach Signal"));
    EditPayload del_p;
    del_p.kind = EditPayload::Kind::kDeleteItems;
    del_p.conns.push_back(old_conn);
    del_p.before_routes = cmd.before_routes;
    del_p.signal_visuals = cmd.signal_visuals;
    PushEditPayload(std::move(del_p), QStringLiteral("Detach"), true);

    EditPayload add_p;
    add_p.kind = EditPayload::Kind::kAddItems;
    add_p.conns.push_back(new_conn);
    add_p.signal_visuals.emplace_back(new_conn.id, preserved_vis);
    if (const auto rit = ActiveView().all_routes().find(new_conn.id);
        rit != ActiveView().all_routes().end()) {
      add_p.after_routes.emplace_back(new_conn.id, rit->second);
    }
    PushEditPayload(std::move(add_p), QStringLiteral("Attach"), true);
    if (IsBusbarBlock(old_detached_block)) {
      PruneOrphanBusbarPins({{old_detached_block, old_detached_pin}}, true);
    }
    undo_stack_->endMacro();
  } else if (busbar_target.valid) {
    // Reattach wire end dynamically onto a blank busbar position.
    CanvasSignalState preserved_vis;
    if (const CanvasSignalState* vis = canvas_model_.FindSignal(old_conn.id)) {
      preserved_vis = *vis;
    }
    if (const CanvasBlockState* bvis =
            canvas_model_.FindBlock(busbar_target.block_id);
        bvis && bvis->domain != PhysicalDomain::kNone) {
      preserved_vis.type = SignalType::kPhysical;
      preserved_vis.domain = bvis->domain;
    }
    highlighted_conns_.erase(old_conn.id);
    RemoveConnectorIncremental(old_conn.id);

    undo_stack_->beginMacro(QStringLiteral("Reattach Signal"));
    EditPayload del_p;
    del_p.kind = EditPayload::Kind::kDeleteItems;
    del_p.conns.push_back(old_conn);
    del_p.before_routes = cmd.before_routes;
    del_p.signal_visuals = cmd.signal_visuals;
    PushEditPayload(std::move(del_p), QStringLiteral("Detach"), true);

    if (IsBusbarBlock(old_detached_block)) {
      PruneOrphanBusbarPins({{old_detached_block, old_detached_pin}}, true);
    }

    const localroute::Id new_pin_id =
        CreateDynamicBusbarPin(busbar_target, true);
    if (new_pin_id != 0) {
      localroute::Conn new_conn = old_conn;
      new_conn.id = next_conn_id_++;
      if (reattach_is_start_) {
        new_conn.src = busbar_target.block_id;
        new_conn.sp = new_pin_id;
      } else {
        new_conn.dst = busbar_target.block_id;
        new_conn.dp = new_pin_id;
      }
      canvas_model_.EnsureSignal(new_conn.id) = preserved_vis;
      AddConnectorIncremental(new_conn);
      highlighted_conns_.insert(new_conn.id);

      EditPayload add_p;
      add_p.kind = EditPayload::Kind::kAddItems;
      add_p.conns.push_back(new_conn);
      add_p.signal_visuals.emplace_back(new_conn.id, preserved_vis);
      if (const auto rit = ActiveView().all_routes().find(new_conn.id);
          rit != ActiveView().all_routes().end()) {
        add_p.after_routes.emplace_back(new_conn.id, rit->second);
      }
      PushEditPayload(std::move(add_p), QStringLiteral("Attach"), true);
    }
    undo_stack_->endMacro();
  } else {
    // Dropped in empty space -> convert to red dashed dangling signal.
    const QPointF end_world = ScreenToWorld(screen_pos);
    const localroute::Point start = wire_src_.world_pos;
    CanvasDanglingSignal dangling;
    dangling.id = next_conn_id_++;
    dangling.z_order = canvas_model_.NextZOrder();
    dangling.attached_block_id = wire_src_.block_id;
    dangling.attached_pin_id = wire_src_.pin_id;
    dangling.attached_at_start = true;
    dangling.is_output_free_end = !reattach_is_start_;
    if (const CanvasSignalState* vis = canvas_model_.FindSignal(old_conn.id)) {
      dangling.visual = *vis;
    }
    const localroute::Point corner{end_world.x(), start.y};
    dangling.points = {start, corner, {end_world.x(), end_world.y()}};

    highlighted_conns_.erase(old_conn.id);
    RemoveConnectorIncremental(old_conn.id);
    canvas_model_.AddDanglingSignal(dangling);
    CleanupDegenerateSolderJoints(old_conn.src, old_conn.sp);

    undo_stack_->beginMacro(QStringLiteral("Disconnect Signal"));
    EditPayload del_p;
    del_p.kind = EditPayload::Kind::kDeleteItems;
    del_p.conns.push_back(old_conn);
    del_p.before_routes = cmd.before_routes;
    del_p.signal_visuals = cmd.signal_visuals;
    del_p.dangling_signals.push_back(std::move(dangling));
    PushEditPayload(std::move(del_p), QStringLiteral("Disconnect Signal"),
                    true);
    if (IsBusbarBlock(old_detached_block)) {
      PruneOrphanBusbarPins({{old_detached_block, old_detached_pin}}, true);
    }
    undo_stack_->endMacro();
  }
  wire_src_ = PinHit{};
  RefreshAfterIncrementalEdit();
}

