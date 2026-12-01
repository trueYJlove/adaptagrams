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

bool CanvasWidget::ArePinsCompatible(const PinHit& a, const PinHit& b) const {
  if (!a.valid || !b.valid) return false;
  if (a.block_id == b.block_id && a.pin_id == b.pin_id) return false;
  const auto& all_blocks = ActiveView().all_blocks();
  const auto ba = all_blocks.find(a.block_id);
  const auto bb = all_blocks.find(b.block_id);
  if (ba == all_blocks.end() || bb == all_blocks.end()) return false;

  const CanvasBlockState* va = canvas_model_.FindBlock(a.block_id);
  const CanvasBlockState* vb = canvas_model_.FindBlock(b.block_id);
  const PhysicalDomain da = va ? va->domain : PhysicalDomain::kNone;
  const PhysicalDomain db = vb ? vb->domain : PhysicalDomain::kNone;
  if (da != PhysicalDomain::kNone || db != PhysicalDomain::kNone) {
    return da == db;
  }

  auto find_pin = [](const localroute::Block& blk, localroute::Id pid) {
    for (const auto& p : blk.pins) {
      if (p.id == pid) return &p;
    }
    return static_cast<const localroute::Pin*>(nullptr);
  };
  const localroute::Pin* pa = find_pin(ba->second, a.pin_id);
  const localroute::Pin* pb = find_pin(bb->second, b.pin_id);
  if (!pa || !pb) return false;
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
  const localroute::Rect vp = WorldViewportRect();
  const auto& view = ActiveView();
  for (localroute::Id bid : view.QueryBlocks(vp)) {
    const localroute::Block& b = view.block(bid);
    for (const localroute::Pin& p : b.pins) {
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

  std::vector<localroute::Id> dst_inputs;
  for (const auto& p : target.pins) {
    if (IsInputPinSide(ClassifyPinSide(p)) &&
        !IsPinConnected(target_block_id, p.id)) {
      dst_inputs.push_back(p.id);
    }
  }
  if (dst_inputs.empty()) return false;

  std::vector<localroute::Id> sources(selected_blocks_.begin(),
                                      selected_blocks_.end());
  std::sort(sources.begin(), sources.end());

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kAddItems;
  std::size_t dst_idx = 0;
  for (localroute::Id sid : sources) {
    const auto sit = view.all_blocks().find(sid);
    if (sit == view.all_blocks().end()) continue;
    for (const auto& sp : sit->second.pins) {
      if (dst_idx >= dst_inputs.size()) break;
      if (IsInputPinSide(ClassifyPinSide(sp))) continue;
      if (IsPinConnected(sid, sp.id)) continue;
      const localroute::Id cid = next_conn_id_++;
      const localroute::Conn conn{cid, sid, sp.id, target_block_id,
                                  dst_inputs[dst_idx++]};
      AddConnectorIncremental(conn);
      cmd.conns.push_back(conn);
      if (const auto rit = ActiveView().all_routes().find(cid);
          rit != ActiveView().all_routes().end()) {
        cmd.after_routes.emplace_back(cid, rit->second);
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
  for (const auto& p : tit->second.pins) {
    if (IsInputPinSide(ClassifyPinSide(p)) &&
        !IsPinConnected(target_block_id, p.id)) {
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
  const PinHit target =
      HitTestPin(screen_pos, interaction_config_.port_hit_radius_px);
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
  } else {
    hover_pin_ = PinHit{};
  }
  setCursor(canvas_cursors::HollowCircleCursor());
  update();
}

void CanvasWidget::FinishReattachEndpointDrag(const QPointF& screen_pos) {
  drag_kind_ = DragKind::kNone;
  setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
  const PinHit target = hover_pin_;
  hover_pin_ = PinHit{};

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

    EditPayload del_p;
    del_p.kind = EditPayload::Kind::kDeleteItems;
    del_p.conns.push_back(old_conn);
    del_p.before_routes = cmd.before_routes;
    del_p.signal_visuals = cmd.signal_visuals;
    del_p.dangling_signals.push_back(std::move(dangling));
    PushEditPayload(std::move(del_p), QStringLiteral("Disconnect Signal"));
  }
  wire_src_ = PinHit{};
  RefreshAfterIncrementalEdit();
}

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

void CanvasWidget::CommitActiveDrag() {
  switch (drag_kind_) {
    case DragKind::kNone:
      return;
    case DragKind::kMoveBlocks:
      if (ctrl_dup_armed_) {
        ctrl_dup_armed_ = false;
        drag_kind_ = DragKind::kNone;
        active_guides_.clear();
        drag_initial_rects_.clear();
        drag_initial_routes_.clear();
        preserve_align_blocks_.clear();
        preserve_align_conns_.clear();
        drag_duplicate_ = false;
        dup_prev_selected_blocks_.clear();
        setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
        update();
        return;
      }
      FinishBlockDrag();
      return;
    case DragKind::kMoveSegment:
      FinishSegmentDrag();
      return;
    case DragKind::kMoveVertex:
      FinishVertexDrag();
      return;
    case DragKind::kReattachEndpoint:
      drag_kind_ = DragKind::kNone;
      wire_src_ = PinHit{};
      hover_pin_ = PinHit{};
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      update();
      return;
    case DragKind::kResizeBlock:
      FinishBlockResize();
      return;
    case DragKind::kMoveSubsystemPort:
      FinishSubsystemPortMove();
      return;
    case DragKind::kWiring:
      drag_kind_ = DragKind::kNone;
      wire_src_ = PinHit{};
      hover_pin_ = PinHit{};
      hover_branch_target_ = BranchTargetHit{};
      dynamic_plus_block_id_ = 0;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      update();
      return;
    case DragKind::kRubberBand:
    case DragKind::kZoomBox:
    case DragKind::kCreateAreaBox:
      drag_kind_ = DragKind::kNone;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      update();
      return;
    case DragKind::kMoveArea: {
      drag_kind_ = DragKind::kNone;
      if (area_dup_spawned_) {
        for (auto& blk : pending_dup_cmd_.blocks) {
          const auto bit = ActiveView().all_blocks().find(blk.id);
          if (bit != ActiveView().all_blocks().end()) {
            blk.rect = bit->second.rect;
          }
        }
        EditPayload ann_cmd;
        ann_cmd.kind = EditPayload::Kind::kModifyAnnotations;
        ann_cmd.before_annotations = pending_dup_cmd_.before_annotations;
        ann_cmd.after_annotations = canvas_model_.annotations();
        pending_dup_cmd_.before_annotations.clear();
        pending_dup_cmd_.after_annotations.clear();
        undo_stack_->beginMacro(QStringLiteral("Duplicate Area"));
        PushEditPayload(std::move(pending_dup_cmd_),
                        QStringLiteral("Duplicate Area Contents"));
        PushEditPayload(std::move(ann_cmd), QStringLiteral("Duplicate Area"));
        undo_stack_->endMacro();
        pending_dup_cmd_ = EditPayload{};
        has_pending_dup_cmd_ = false;
      } else {
        EditPayload ann_cmd;
        ann_cmd.kind = EditPayload::Kind::kModifyAnnotations;
        ann_cmd.after_annotations = canvas_model_.annotations();
        ann_cmd.before_annotations = ann_cmd.after_annotations;
        bool ann_changed = false;
        for (CanvasAnnotation& a : ann_cmd.before_annotations) {
          if (a.id == active_annotation_id_) {
            ann_changed =
                ann_changed ||
                std::abs(a.rect.l - annotation_drag_initial_rect_.l) > 1e-6 ||
                std::abs(a.rect.t - annotation_drag_initial_rect_.t) > 1e-6;
            a.rect = annotation_drag_initial_rect_;
            continue;
          }
          for (const auto& ca : area_drag_ann_initial_) {
            if (a.id == ca.first) {
              a.rect = ca.second;
              break;
            }
          }
        }
        EditPayload move_cmd;
        move_cmd.kind = EditPayload::Kind::kMoveBlocks;
        move_cmd.before_routes = area_drag_before_routes_;
        const auto& view = ActiveView();
        for (const auto& kv : area_drag_block_initial_) {
          const auto bit = view.all_blocks().find(kv.first);
          if (bit == view.all_blocks().end()) continue;
          const localroute::Rect& after_r = bit->second.rect;
          if (std::abs(after_r.l - kv.second.l) > 1e-6 ||
              std::abs(after_r.t - kv.second.t) > 1e-6) {
            move_cmd.before_rects.push_back(kv);
            move_cmd.after_rects.emplace_back(kv.first, after_r);
          }
        }
        if (ann_changed || !move_cmd.after_rects.empty()) {
          const bool use_macro = ann_changed && !move_cmd.after_rects.empty();
          if (use_macro) undo_stack_->beginMacro(QStringLiteral("Move Area"));
          if (ann_changed) {
            PushEditPayload(std::move(ann_cmd), QStringLiteral("Move Area"));
          }
          if (!move_cmd.after_rects.empty()) {
            for (const auto& r : move_cmd.before_routes) {
              const auto it = view.all_routes().find(r.first);
              if (it != view.all_routes().end() &&
                  it->second.status != localroute::Status::kPending) {
                move_cmd.after_routes.emplace_back(r.first, it->second);
              }
            }
            PushEditPayload(std::move(move_cmd),
                            QStringLiteral("Move Area Contents"));
          }
          if (use_macro) undo_stack_->endMacro();
        }
      }
      area_dup_spawned_ = false;
      area_drag_duplicate_ = false;
      area_drag_move_contents_ = true;
      area_drag_block_ids_.clear();
      area_drag_block_initial_.clear();
      area_drag_ann_initial_.clear();
      area_drag_before_routes_.clear();
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      RefreshWorldBounds();
      RefreshAfterIncrementalEdit();
      return;
    }
    case DragKind::kMoveAnnotation: {
      drag_kind_ = DragKind::kNone;
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kModifyAnnotations;
      cmd.after_annotations = canvas_model_.annotations();
      cmd.before_annotations = cmd.after_annotations;
      bool changed = false;
      for (CanvasAnnotation& a : cmd.before_annotations) {
        if (a.id == active_annotation_id_) {
          changed = std::abs(a.rect.l - annotation_drag_initial_rect_.l) > 1e-6 ||
                    std::abs(a.rect.t - annotation_drag_initial_rect_.t) > 1e-6;
          a.rect = annotation_drag_initial_rect_;
          break;
        }
      }
      if (changed) {
        PushEditPayload(std::move(cmd), QStringLiteral("Move Annotation"));
      }
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      update();
      return;
    }
    case DragKind::kMoveLabel: {
      drag_kind_ = DragKind::kNone;
      if (drag_seg_conn_id_ != 0 && !pending_dup_cmd_.signal_visuals.empty()) {
        if (const CanvasSignalState* cur =
                canvas_model_.FindSignal(drag_seg_conn_id_)) {
          const CanvasSignalState& prev =
              pending_dup_cmd_.signal_visuals.front().second;
          if (cur->label_t != prev.label_t || cur->label_dx != prev.label_dx ||
              cur->label_dy != prev.label_dy ||
              cur->extra_labels != prev.extra_labels) {
            EditPayload cmd;
            cmd.kind = EditPayload::Kind::kModifyRoutes;
            cmd.signal_visuals = std::move(pending_dup_cmd_.signal_visuals);
            cmd.added_signal_visuals.emplace_back(drag_seg_conn_id_, *cur);
            PushEditPayload(std::move(cmd),
                            drag_duplicate_ ? QStringLiteral("Add Signal Label")
                                            : QStringLiteral("Move Signal Label"));
          }
        }
      } else if (pending_dup_cmd_.has_block_visual &&
                 pending_dup_cmd_.pin_block_id != 0) {
        if (const CanvasBlockState* cur =
                canvas_model_.FindBlock(pending_dup_cmd_.pin_block_id)) {
          if (cur->name_placement !=
              pending_dup_cmd_.old_block_visual.name_placement) {
            EditPayload cmd;
            cmd.kind = EditPayload::Kind::kFormatBlocks;
            cmd.block_visuals.emplace_back(pending_dup_cmd_.pin_block_id,
                                           pending_dup_cmd_.old_block_visual);
            cmd.after_block_visuals.emplace_back(pending_dup_cmd_.pin_block_id,
                                                 *cur);
            PushEditPayload(std::move(cmd), QStringLiteral("Move Block Label"));
          }
        }
      }
      pending_dup_cmd_ = EditPayload{};
      drag_duplicate_ = false;
      drag_seg_conn_id_ = 0;
      move_label_block_id_ = 0;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      update();
      return;
    }
    case DragKind::kPan:
      drag_kind_ = DragKind::kNone;
      pan_button_ = Qt::NoButton;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      return;
    case DragKind::kMinimapPan:
    case DragKind::kRightPress:
      drag_kind_ = DragKind::kNone;
      return;
  }
}

void CanvasWidget::CancelActiveDrag() {
  if (drag_kind_ == DragKind::kNone) return;
  const DragKind kind = drag_kind_;
  drag_kind_ = DragKind::kNone;
  edge_scroll_timer_.stop();
  active_guides_.clear();
  setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);

  switch (kind) {
    case DragKind::kNone:
    case DragKind::kPan:
      pan_button_ = Qt::NoButton;
      return;
    case DragKind::kMinimapPan:
    case DragKind::kRightPress:
      return;
    case DragKind::kWiring:
    case DragKind::kReattachEndpoint:
      wire_src_ = PinHit{};
      hover_pin_ = PinHit{};
      hover_branch_target_ = BranchTargetHit{};
      dynamic_plus_block_id_ = 0;
      update();
      return;
    case DragKind::kRubberBand:
    case DragKind::kZoomBox:
    case DragKind::kCreateAreaBox:
      update();
      return;
    case DragKind::kMoveArea:
      if (area_dup_spawned_) {
        for (const auto& c : pending_dup_cmd_.conns) {
          RemoveConnectorIncremental(c.id);
        }
        for (const auto& b : pending_dup_cmd_.blocks) {
          RemoveBlockIncremental(b.id);
        }
        canvas_model_.annotations() = pending_dup_cmd_.before_annotations;
        pending_dup_cmd_ = EditPayload{};
        has_pending_dup_cmd_ = false;
        area_dup_spawned_ = false;
        area_drag_duplicate_ = false;
        area_drag_move_contents_ = true;
        area_drag_block_ids_.clear();
        area_drag_block_initial_.clear();
        area_drag_ann_initial_.clear();
        area_drag_before_routes_.clear();
        selected_blocks_.clear();
        selected_area_id_ = 0;
        active_annotation_id_ = 0;
        RefreshAfterIncrementalEdit();
        return;
      }
      for (CanvasAnnotation& a : canvas_model_.annotations()) {
        if (a.id == active_annotation_id_) {
          a.rect = annotation_drag_initial_rect_;
          continue;
        }
        for (const auto& init_ann : area_drag_ann_initial_) {
          if (a.id == init_ann.first) {
            a.rect = init_ann.second;
            break;
          }
        }
      }
      if (!area_drag_block_initial_.empty()) {
        std::vector<std::pair<localroute::Id, localroute::Rect>> restore_moves;
        const auto& view_blocks = ActiveView().all_blocks();
        for (const auto& kv : area_drag_block_initial_) {
          if (view_blocks.count(kv.first)) restore_moves.push_back(kv);
        }
        ApplyBlockMovesDelta(restore_moves);
        RestoreRoutesBatch(area_drag_before_routes_);
        if (mode_ == RouteMode::kAsync && async_router_) {
          async_router_->Settle();
        }
      }
      area_drag_block_ids_.clear();
      area_drag_block_initial_.clear();
      area_drag_ann_initial_.clear();
      area_drag_before_routes_.clear();
      area_drag_duplicate_ = false;
      area_drag_move_contents_ = true;
      RefreshAfterIncrementalEdit();
      return;
    case DragKind::kMoveAnnotation:
      for (CanvasAnnotation& a : canvas_model_.annotations()) {
        if (a.id == active_annotation_id_) {
          a.rect = annotation_drag_initial_rect_;
          break;
        }
      }
      update();
      return;
    case DragKind::kMoveLabel:
      for (const auto& sv : pending_dup_cmd_.signal_visuals) {
        canvas_model_.EnsureSignal(sv.first) = sv.second;
      }
      if (pending_dup_cmd_.has_block_visual &&
          pending_dup_cmd_.pin_block_id != 0) {
        canvas_model_.EnsureBlock(pending_dup_cmd_.pin_block_id,
                                  pending_dup_cmd_.old_block_visual.name) =
            pending_dup_cmd_.old_block_visual;
      }
      pending_dup_cmd_ = EditPayload{};
      drag_duplicate_ = false;
      drag_seg_conn_id_ = 0;
      move_label_block_id_ = 0;
      update();
      return;
    case DragKind::kMoveSubsystemPort: {
      const auto& blocks = ActiveView().all_blocks();
      const auto bit = blocks.find(move_port_block_id_);
      if (bit != blocks.end()) {
        if (mode_ == RouteMode::kSync && sync_router_) {
          (void)sync_router_->UpdateBlockPins(
              move_port_block_id_, bit->second.rect, move_port_old_pins_);
          const auto ch = sync_router_->RerouteAffected({move_port_block_id_});
          UpdateRouteCacheForIds(ch);
        } else if (mode_ == RouteMode::kAsync && async_router_) {
          (void)async_router_->UpdateBlockPins(
              move_port_block_id_, bit->second.rect, move_port_old_pins_);
          async_router_->Settle();
          std::vector<localroute::Id> changed;
          SafePollAsync(512, &changed);
          UpdateRouteCacheForIds(changed);
          EnsureAsyncTimerRunning();
        }
      }
      RefreshAfterIncrementalEdit();
      return;
    }
    case DragKind::kMoveSegment:
    case DragKind::kMoveVertex:
      RestoreRoutesBatch(seg_drag_before_routes_);
      seg_drag_before_routes_.clear();
      RefreshAfterIncrementalEdit();
      return;
    case DragKind::kResizeBlock: {
      std::vector<std::pair<localroute::Id, localroute::Rect>> restore_peers;
      const auto& blocks = ActiveView().all_blocks();
      for (const auto& kv : preserve_align_blocks_) {
        if (blocks.count(kv.first)) restore_peers.push_back(kv);
      }
      if (mode_ == RouteMode::kSync && sync_router_) {
        (void)sync_router_->UpdateBlockPins(
            resize_block_id_, resize_initial_rect_, resize_initial_pins_);
        if (!restore_peers.empty()) sync_router_->MoveBlocksBatch(restore_peers);
        std::vector<localroute::Id> affected{resize_block_id_};
        for (const auto& rp : restore_peers) affected.push_back(rp.first);
        const auto changed = sync_router_->RerouteAffected(affected);
        UpdateRouteCacheForIds(changed);
      } else if (mode_ == RouteMode::kAsync && async_router_) {
        (void)async_router_->UpdateBlockPins(
            resize_block_id_, resize_initial_rect_, resize_initial_pins_);
        if (!restore_peers.empty()) async_router_->Move(restore_peers);
        async_router_->Settle();
      }
      RestoreRoutesBatch(resize_before_routes_);
      resize_before_routes_.clear();
      resize_initial_pins_.clear();
      preserve_align_blocks_.clear();
      preserve_align_conns_.clear();
      RefreshWorldBounds();
      RefreshAfterIncrementalEdit();
      return;
    }
    case DragKind::kMoveBlocks: {
      if (ctrl_dup_armed_) {
        ctrl_dup_armed_ = false;
        drag_initial_rects_.clear();
        drag_initial_routes_.clear();
        preserve_align_blocks_.clear();
        preserve_align_conns_.clear();
        drag_duplicate_ = false;
        dup_prev_selected_blocks_.clear();
        update();
        return;
      }
      pressed_already_single_selected_block_ = false;
      pressed_single_block_id_ = 0;
      if (has_pending_dup_cmd_) {
        has_pending_dup_cmd_ = false;
        for (const auto& c : pending_dup_cmd_.conns) {
          RemoveConnectorIncremental(c.id);
        }
        for (const auto& b : pending_dup_cmd_.blocks) {
          RemoveBlockIncremental(b.id);
        }
        pending_dup_cmd_ = EditPayload{};
        drag_initial_rects_.clear();
        drag_initial_routes_.clear();
        preserve_align_blocks_.clear();
        preserve_align_conns_.clear();
        drag_duplicate_ = false;
        selected_blocks_ = std::move(dup_prev_selected_blocks_);
        dup_prev_selected_blocks_.clear();
        highlighted_conns_.clear();
        RefreshAfterIncrementalEdit();
        return;
      }
      std::vector<std::pair<localroute::Id, localroute::Rect>> restore_moves;
      restore_moves.reserve(drag_initial_rects_.size() +
                            preserve_align_blocks_.size());
      const auto& view = ActiveView();
      for (const auto& kv : drag_initial_rects_) {
        if (view.all_blocks().count(kv.first)) restore_moves.push_back(kv);
      }
      for (const auto& kv : preserve_align_blocks_) {
        if (view.all_blocks().count(kv.first)) restore_moves.push_back(kv);
      }
      drag_initial_rects_.clear();
      preserve_align_blocks_.clear();
      preserve_align_conns_.clear();
      split_preview_ = SplitTargetPreview{};
      preconnect_preview_ = PreconnectPreview{};
      ApplyBlockMovesDelta(restore_moves);
      for (const auto& visual : shift_signal_visuals_) {
        canvas_model_.EnsureSignal(visual.first) = visual.second;
      }
      for (const localroute::Conn& conn : shift_disconnected_conns_) {
        const auto saved = std::find_if(
            drag_initial_routes_.begin(), drag_initial_routes_.end(),
            [&](const auto& route) { return route.first == conn.id; });
        AddConnectorIncremental(conn, saved == drag_initial_routes_.end()
                                          ? nullptr
                                          : &saved->second);
      }
      for (const CanvasDanglingSignal& dangling : shift_dangling_signals_) {
        canvas_model_.RemoveDanglingSignal(dangling.id);
      }
      RestoreRoutesBatch(drag_initial_routes_);
      if (mode_ == RouteMode::kAsync && async_router_) {
        async_router_->Settle();
      }
      drag_initial_routes_.clear();
      shift_disconnected_conns_.clear();
      shift_signal_visuals_.clear();
      shift_dangling_signals_.clear();
      shift_disconnect_performed_ = false;
      drag_duplicate_ = false;
      RefreshAfterIncrementalEdit();
      return;
    }
  }
}

void CanvasWidget::OpenBusElementPicker(localroute::Id block_id,
                                        const QPoint& screen_pos) {
  if (!bus_element_picker_) return;
  const auto& view = ActiveView();
  if (!view.all_blocks().count(block_id)) return;
  QStringList candidates;
  auto add_candidate = [&candidates](const QString& name) {
    const QString trimmed = name.trimmed();
    if (!trimmed.isEmpty() && !candidates.contains(trimmed)) {
      candidates.append(trimmed);
    }
  };
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto cit = view.all_conns().find(cid);
    if (cit == view.all_conns().end() || cit->second.dst != block_id) continue;
    if (const CanvasSignalState* sig = canvas_model_.FindSignal(cid)) {
      for (const auto& leaf : sig->bus_leaf_values) {
        add_candidate(QString::fromUtf8(leaf.first.data(),
                                        static_cast<int>(leaf.first.size())));
      }
      if (!sig->name.empty()) {
        add_candidate(QString::fromUtf8(sig->name.data(),
                                        static_cast<int>(sig->name.size())));
      }
    }
    const auto src_conns = view.adjacent_conns(cit->second.src);
    for (localroute::Id scid : src_conns) {
      const auto scit = view.all_conns().find(scid);
      if (scit != view.all_conns().end() &&
          scit->second.dst == cit->second.src) {
        if (const CanvasSignalState* in_sig = canvas_model_.FindSignal(scid)) {
          if (!in_sig->name.empty()) {
            add_candidate(QString::fromUtf8(
                in_sig->name.data(), static_cast<int>(in_sig->name.size())));
          }
        }
      }
    }
  }
  if (const CanvasBlockState* vis = canvas_model_.FindBlock(block_id)) {
    for (const PortElementLabel& pl : vis->port_labels) {
      if (!pl.element_name.empty()) {
        add_candidate(QString::fromUtf8(
            pl.element_name.data(), static_cast<int>(pl.element_name.size())));
      }
    }
  }
  const QStringList fallback{QStringLiteral("sig1"), QStringLiteral("sig2"),
                             QStringLiteral("velocity"),
                             QStringLiteral("position"),
                             QStringLiteral("status")};
  for (const QString& fb : fallback) {
    add_candidate(fb);
  }
  bus_element_picker_->OpenForBlock(block_id, candidates, screen_pos, rect());
}

void CanvasWidget::AddBusSelectorOutputPin(localroute::Id block_id,
                                           const QString& signal_name) {
  const QString trimmed = signal_name.trimmed();
  if (trimmed.isEmpty()) return;
  const auto& view = ActiveView();
  const auto bit = view.all_blocks().find(block_id);
  if (bit == view.all_blocks().end()) return;

  const localroute::Block old_blk = bit->second;
  CanvasBlockState* vis = canvas_model_.FindBlock(block_id);
  CanvasBlockState old_vis;
  if (vis) old_vis = *vis;

  std::vector<localroute::Pin> other_pins;
  std::vector<localroute::Pin> right_pins;
  localroute::Id max_right_id = 199;
  for (const localroute::Pin& p : old_blk.pins) {
    if (p.dirs & localroute::kRight) {
      right_pins.push_back(p);
      max_right_id = std::max(max_right_id, p.id);
    } else {
      other_pins.push_back(p);
    }
  }
  const localroute::Id new_pin_id = max_right_id + 1;
  right_pins.push_back(localroute::Pin{new_pin_id, 1.0, 0.5, localroute::kRight});

  localroute::Rect new_rect = old_blk.rect;
  const double need_h =
      std::max(40.0, static_cast<double>(right_pins.size()) * 20.0 + 16.0);
  if (new_rect.b - new_rect.t < need_h) {
    const double cy = (new_rect.t + new_rect.b) * 0.5;
    new_rect.t = cy - need_h * 0.5;
    new_rect.b = cy + need_h * 0.5;
  }

  const int rcnt = static_cast<int>(right_pins.size());
  for (int i = 0; i < rcnt; ++i) {
    right_pins[static_cast<std::size_t>(i)].y =
        (static_cast<double>(i) + 0.5) / static_cast<double>(rcnt);
  }
  std::vector<localroute::Pin> new_pins = std::move(other_pins);
  new_pins.insert(new_pins.end(), right_pins.begin(), right_pins.end());

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kUpdatePins;
  cmd.pin_block_id = block_id;
  cmd.old_rect = old_blk.rect;
  cmd.new_rect = new_rect;
  cmd.old_pins = old_blk.pins;
  cmd.new_pins = new_pins;
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    if (const auto rit = view.all_routes().find(cid);
        rit != view.all_routes().end()) {
      cmd.before_routes.emplace_back(cid, rit->second);
    }
  }

  if (mode_ == RouteMode::kSync && sync_router_) {
    (void)sync_router_->UpdateBlockPins(block_id, new_rect,
                                        std::move(new_pins));
    const auto changed = sync_router_->RerouteAffected({block_id});
    UpdateRouteCacheForIds(changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    const auto surviving =
        async_router_->UpdateBlockPins(block_id, new_rect, std::move(new_pins));
    UpdateRouteCacheForIds(surviving);
  }

  if (vis) {
    const QByteArray utf8 = trimmed.toUtf8();
    PortElementLabel lbl;
    lbl.pin_id = new_pin_id;
    lbl.element_name =
        std::string(utf8.constData(), static_cast<std::size_t>(utf8.size()));
    lbl.expanded = true;
    vis->port_labels.push_back(std::move(lbl));
    if (vis->main_parameter.empty()) {
      vis->main_parameter = trimmed.toStdString();
    } else {
      vis->main_parameter += "," + trimmed.toStdString();
    }
    cmd.old_block_visual = std::move(old_vis);
    cmd.new_block_visual = *vis;
    cmd.has_block_visual = true;
  }

  for (const auto& route : cmd.before_routes) {
    if (const auto cur = ActiveView().all_routes().find(route.first);
        cur != ActiveView().all_routes().end()) {
      cmd.after_routes.emplace_back(route.first, cur->second);
    }
  }
  PushEditPayload(std::move(cmd), QStringLiteral("Add Bus Output Element"));
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

localroute::Id CanvasWidget::CreatePairedFromForGoto(
    localroute::Id source_block_id, QPointF world_center) {
  const CanvasBlockState* src = canvas_model_.FindBlock(source_block_id);
  if (!src || (src->shape != BlockShape::kGoto &&
               src->shape != BlockShape::kFrom)) {
    return 0;
  }
  const bool make_from = (src->shape == BlockShape::kGoto);
  BlockTemplate paired;
  paired.name = make_from ? QStringLiteral("From") : QStringLiteral("Goto");
  paired.block_name = paired.name;
  paired.type_id = make_from ? QStringLiteral("builtin.routing.from")
                           : QStringLiteral("builtin.routing.goto");
  paired.width = 76.0;
  paired.height = 28.0;
  paired.left_pins = make_from ? 0 : 1;
  paired.right_pins = make_from ? 1 : 0;
  paired.shape = make_from ? BlockShape::kFrom : BlockShape::kGoto;
  paired.kind = make_from ? BlockKind::kFrom : BlockKind::kGoto;
  const std::string tag =
      !src->tag.empty() ? src->tag
                        : (src->main_parameter.empty() ? std::string("A")
                                                       : src->main_parameter);
  paired.main_parameter =
      QString::fromUtf8(tag.data(), static_cast<int>(tag.size()));
  return AddBlockFromTemplate(paired, world_center);
}
