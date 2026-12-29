// Spatial hit-testing for badges, resize handles, pins, and wire vertices.
// Resolves pointer coordinates against blocks, dangling ends, and dynamic
// edges.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QFontMetricsF>
#include <algorithm>
#include <cmath>
#include <limits>

#include "canvas/render/render_passes.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas::core;

using namespace canvas_geometry;

bool CanvasWidget::HitTestBadge(const QPointF& screen_pos,
                                BadgeHitRect* out_hit) const {
  for (auto it = render_state_.signal_scratch.badge_hit_rects.rbegin();
       it != render_state_.signal_scratch.badge_hit_rects.rend(); ++it) {
    if (it->screen_rect.contains(screen_pos)) {
      if (out_hit) {
        *out_hit = *it;
      }
      return true;
    }
  }
  return false;
}

bool CanvasWidget::IsPointInResizeHandleZone(const QPointF& screen_pos,
                                             localroute::Id block_id) const {
  if (!std::isfinite(screen_pos.x()) || !std::isfinite(screen_pos.y())) {
    return false;
  }
  const auto& all_blocks = ActiveView().all_blocks();
  const auto bit = all_blocks.find(block_id);
  if (bit == all_blocks.end()) {
    return false;
  }
  const localroute::Rect& rect = bit->second.rect;
  const QRectF scr = QRectF(WorldToScreen(QPointF(rect.l, rect.t)),
                            WorldToScreen(QPointF(rect.r, rect.b)))
                         .normalized();
  if (scr.adjusted(-2.0, -2.0, 2.0, 2.0).contains(screen_pos)) {
    return true;
  }
  const double radius = interaction_config_.resize_handle_px + 2.0;
  const double radius_sq = radius * radius;
  if (IsBusbarBlock(block_id)) {
    const bool horiz = (rect.r - rect.l) >= (rect.b - rect.t);
    const QPointF endpoints[2] = {
        horiz ? WorldToScreen(QPointF(rect.l, (rect.t + rect.b) * 0.5))
              : WorldToScreen(QPointF((rect.l + rect.r) * 0.5, rect.t)),
        horiz ? WorldToScreen(QPointF(rect.r, (rect.t + rect.b) * 0.5))
              : WorldToScreen(QPointF((rect.l + rect.r) * 0.5, rect.b)),
    };
    for (const QPointF& ep : endpoints) {
      const QPointF delta = ep - screen_pos;
      if (delta.x() * delta.x() + delta.y() * delta.y() <= radius_sq) {
        return true;
      }
    }
    return false;
  }
  const QPointF points[4] = {
      WorldToScreen(QPointF(rect.l, rect.t)),
      WorldToScreen(QPointF(rect.r, rect.t)),
      WorldToScreen(QPointF(rect.l, rect.b)),
      WorldToScreen(QPointF(rect.r, rect.b)),
  };
  for (const QPointF& corner : points) {
    const QPointF delta = corner - screen_pos;
    if (delta.x() * delta.x() + delta.y() * delta.y() <= radius_sq) {
      return true;
    }
  }
  return false;
}

localroute::Id CanvasWidget::ActiveResizeHandleBlock() const {
  if (interaction_.pointer.selection_mode ||
      zoom_ < theme_config_.icon_lod_zoom || is_canvas_locked()) {
    return 0;
  }
  const auto& all_blocks = ActiveView().all_blocks();
  const auto* rs = Gesture<ResizeBlockSession>();
  if (interaction_.pointer.drag_kind == DragKind::kResizeBlock && rs &&
      rs->block_id != 0 && all_blocks.count(rs->block_id)) {
    return rs->block_id;
  }
  if (interaction_.selection.hover_block_id != 0 &&
      interaction_.selection.hover_block_id !=
          std::numeric_limits<localroute::Id>::max() &&
      all_blocks.count(interaction_.selection.hover_block_id)) {
    return interaction_.selection.hover_block_id;
  }
  if (interaction_.selection.blocks.size() == 1) {
    const localroute::Id bid = *interaction_.selection.blocks.begin();
    if (interaction_.pointer.pointer_in_canvas && all_blocks.count(bid) &&
        IsPointInResizeHandleZone(interaction_.pointer.last_mouse_pos, bid)) {
      return bid;
    }
  }
  return 0;
}

bool CanvasWidget::HitTestResizeHandle(const QPointF& screen_pos,
                                       localroute::Id* block_id,
                                       int* corner) const {
  const localroute::Id target_id = ActiveResizeHandleBlock();
  if (target_id == 0) {
    return false;
  }
  const localroute::Rect& rect = ActiveView().block(target_id).rect;
  const double radius = interaction_config_.resize_handle_px + 2.0;
  const double radius_sq = radius * radius;
  if (IsBusbarBlock(target_id)) {
    const bool horiz = (rect.r - rect.l) >= (rect.b - rect.t);
    const QPointF endpoints[2] = {
        horiz ? WorldToScreen(QPointF(rect.l, (rect.t + rect.b) * 0.5))
              : WorldToScreen(QPointF((rect.l + rect.r) * 0.5, rect.t)),
        horiz ? WorldToScreen(QPointF(rect.r, (rect.t + rect.b) * 0.5))
              : WorldToScreen(QPointF((rect.l + rect.r) * 0.5, rect.b)),
    };
    const int codes[2] = {horiz ? 4 : 6, horiz ? 5 : 7};
    for (int i = 0; i < 2; ++i) {
      const QPointF delta = endpoints[i] - screen_pos;
      if (delta.x() * delta.x() + delta.y() * delta.y() <= radius_sq) {
        if (block_id) *block_id = target_id;
        if (corner) *corner = codes[i];
        return true;
      }
    }
    return false;
  }
  const QPointF points[4] = {
      WorldToScreen(QPointF(rect.l, rect.t)),
      WorldToScreen(QPointF(rect.r, rect.t)),
      WorldToScreen(QPointF(rect.l, rect.b)),
      WorldToScreen(QPointF(rect.r, rect.b)),
  };
  const double scr_h = std::abs(points[2].y() - points[0].y());
  const double eff_r = std::min(radius, std::max(3.5, scr_h * 0.3));
  double best_dist_sq = eff_r * eff_r;
  int best_corner = -1;
  for (int i = 0; i < 4; ++i) {
    const QPointF delta = points[i] - screen_pos;
    const double d2 = delta.x() * delta.x() + delta.y() * delta.y();
    if (d2 <= best_dist_sq) {
      best_dist_sq = d2;
      best_corner = i;
    }
  }
  if (best_corner >= 0) {
    if (block_id) {
      *block_id = target_id;
    }
    if (corner) {
      *corner = best_corner;
    }
    return true;
  }
  return false;
}

// 分支树裁剪掉的共享父干线源端不再绘制/命中幽灵手柄，避免误改接父干线。
bool CanvasWidget::HitTestSelectedWireEndpoint(const QPointF& screen_pos,
                                               localroute::Id* out_conn_id,
                                               bool* out_is_start) const {
  if (interaction_.selection.highlighted_conns.empty() ||
      zoom_ < ThemeTokens::kIconLodZoom) {
    return false;
  }
  const auto& routes = ActiveView().all_routes();
  const double r = interaction_config_.line_endpoint_handle_radius_px + 2.5;
  const double r_sq = r * r;
  for (localroute::Id cid : interaction_.selection.highlighted_conns) {
    const auto rit = routes.find(cid);
    if (rit == routes.end() || rit->second.points.size() < 2) {
      continue;
    }
    if (interaction_.selection.last_trimmed_hi_conns.count(cid) == 0) {
      const QPointF p_start = WorldToScreen(
          QPointF(rit->second.points.front().x, rit->second.points.front().y));
      const QPointF ds = p_start - screen_pos;
      if (ds.x() * ds.x() + ds.y() * ds.y() <= r_sq) {
        if (out_conn_id) *out_conn_id = cid;
        if (out_is_start) *out_is_start = true;
        return true;
      }
    }
    const QPointF p_end = WorldToScreen(
        QPointF(rit->second.points.back().x, rit->second.points.back().y));
    const QPointF de = p_end - screen_pos;
    if (de.x() * de.x() + de.y() * de.y() <= r_sq) {
      if (out_conn_id) *out_conn_id = cid;
      if (out_is_start) *out_is_start = false;
      return true;
    }
  }
  return false;
}

bool CanvasWidget::HitTestDanglingEndpoint(
    const QPointF& screen_pos, localroute::Id* out_dangling_id) const {
  const double r = interaction_config_.dangling_endpoint_radius_px + 4.0;
  const double r_sq = r * r;
  const auto& blocks = ActiveView().all_blocks();
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    if (d.points.size() < 2) {
      continue;
    }
    localroute::Point free_end =
        d.attached_at_start ? d.points.back() : d.points.front();
    if (!d.is_branch_anchor) {
      const auto bit = blocks.find(d.attached_block_id);
      if (bit != blocks.end()) {
        const localroute::Point pin = PinPos(bit->second, d.attached_pin_id);
        const localroute::Point anchor =
            d.attached_at_start ? d.points.front() : d.points.back();
        free_end.x += (pin.x - anchor.x);
        free_end.y += (pin.y - anchor.y);
      }
    }
    const QPointF sp = WorldToScreen(QPointF(free_end.x, free_end.y));
    const QPointF delta = sp - screen_pos;
    if (delta.x() * delta.x() + delta.y() * delta.y() <= r_sq) {
      if (out_dangling_id) {
        *out_dangling_id = d.id;
      }
      return true;
    }
  }
  return false;
}

bool CanvasWidget::HitTestDanglingSignal(
    const QPointF& screen_pos, localroute::Id* out_dangling_id) const {
  const double tol_px = std::max(7.0, interaction_config_.wire_segment_hit_px);
  const double tol_sq = tol_px * tol_px;
  const auto& blocks = ActiveView().all_blocks();
  for (auto it = canvas_model_.dangling_signals().rbegin();
       it != canvas_model_.dangling_signals().rend(); ++it) {
    const CanvasDanglingSignal& d = *it;
    if (d.points.size() < 2) continue;
    double dx_shift = 0.0;
    double dy_shift = 0.0;
    if (!d.is_branch_anchor) {
      const auto bit = blocks.find(d.attached_block_id);
      if (bit != blocks.end()) {
        const localroute::Point pin = PinPos(bit->second, d.attached_pin_id);
        const localroute::Point anchor =
            d.attached_at_start ? d.points.front() : d.points.back();
        dx_shift = pin.x - anchor.x;
        dy_shift = pin.y - anchor.y;
      }
    }
    for (std::size_t j = 1; j < d.points.size(); ++j) {
      const QPointF a = WorldToScreen(
          QPointF(d.points[j - 1].x + dx_shift, d.points[j - 1].y + dy_shift));
      const QPointF b = WorldToScreen(
          QPointF(d.points[j].x + dx_shift, d.points[j].y + dy_shift));
      if (PointToSegDistSq(screen_pos, a, b) <= tol_sq) {
        if (out_dangling_id) *out_dangling_id = d.id;
        return true;
      }
    }
  }
  return false;
}

CanvasWidget::PinHit CanvasWidget::HitTestPin(
    const QPointF& screen_pos, double max_px,
    bool allow_narrow_interior) const {
  if (zoom_ < ThemeTokens::kIconLodZoom) {
    return PinHit{};
  }
  const QPointF world_pos = ScreenToWorld(screen_pos);
  const double pad = max_px / zoom_ + 6.0;
  const localroute::Rect probe{world_pos.x() - pad, world_pos.y() - pad,
                               world_pos.x() + pad, world_pos.y() + pad};
  const auto& view = ActiveView();
  const double chev_scale = 1.0 / std::clamp(zoom_, 0.65, 1.0);
  const double chev_mid = 2.75 * chev_scale;
  PinHit best;
  double best_dist_sq = max_px * max_px;
  for (localroute::Id bid : view.QueryBlocks(probe)) {
    const auto& b = view.block(bid);
    const CanvasBlockState* visual = canvas_model_.FindBlock(bid);
    const bool is_narrow = visual && visual->shape == BlockShape::kNarrowBar;
    for (const auto& p : b.pins) {
      const localroute::Point wp = PinPos(b, p.id);
      const localroute::Point out = PinOutwardNormal(ClassifyPinSide(p));
      const QPointF sp = WorldToScreen(QPointF(wp.x, wp.y));
      if (is_narrow && !allow_narrow_interior) {
        const double outward_proj = (screen_pos.x() - sp.x()) * out.x +
                                    (screen_pos.y() - sp.y()) * out.y;
        const double min_outward_px = std::min(1.5, chev_mid * zoom_ * 0.5);
        if (outward_proj <= min_outward_px) {
          continue;
        }
      }
      const QPointF chev_sp = WorldToScreen(
          QPointF(wp.x + out.x * chev_mid, wp.y + out.y * chev_mid));
      const double dx0 = sp.x() - screen_pos.x();
      const double dy0 = sp.y() - screen_pos.y();
      const double dx1 = chev_sp.x() - screen_pos.x();
      const double dy1 = chev_sp.y() - screen_pos.y();
      const double d2 = std::min(dx0 * dx0 + dy0 * dy0, dx1 * dx1 + dy1 * dy1);
      if (d2 <= best_dist_sq) {
        best_dist_sq = d2;
        best = {true, bid, p.id, wp};
      }
    }
  }
  return best;
}

bool CanvasWidget::HitTestSubsystemEdge(const QPointF& screen_pos,
                                        localroute::Id* out_block_id,
                                        PinSide* out_side,
                                        double* out_fraction) const {
  if (zoom_ < ThemeTokens::kIconLodZoom) {
    return false;
  }
  const QPointF world_pos = ScreenToWorld(screen_pos);
  const double band_w =
      interaction_config_.dynamic_edge_band_px / std::max(zoom_, 0.05);
  const localroute::Rect probe{world_pos.x() - band_w, world_pos.y() - band_w,
                               world_pos.x() + band_w, world_pos.y() + band_w};
  const auto& view = ActiveView();
  std::vector<localroute::Id> ids = view.QueryBlocks(probe);
  std::sort(ids.begin(), ids.end(), [&](localroute::Id a, localroute::Id b) {
    const auto* sa = canvas_model_.FindBlock(a);
    const auto* sb = canvas_model_.FindBlock(b);
    return (sa ? sa->z_order : a) > (sb ? sb->z_order : b);
  });
  for (localroute::Id id : ids) {
    const CanvasBlockState* visual = canvas_model_.FindBlock(id);
    if (!visual || (visual->shape != BlockShape::kSubsystem &&
                    visual->shape != BlockShape::kModelReference)) {
      continue;
    }
    const localroute::Rect& r = view.block(id).rect;
    const QPointF tl = WorldToScreen(QPointF(r.l, r.t));
    const QPointF br = WorldToScreen(QPointF(r.r, r.b));
    const QRectF sr(tl, br);
    const double band = interaction_config_.dynamic_edge_band_px;
    const double corner_guard = 10.0;
    if (screen_pos.x() < sr.left() - band ||
        screen_pos.x() > sr.right() + band ||
        screen_pos.y() < sr.top() - band ||
        screen_pos.y() > sr.bottom() + band) {
      continue;
    }
    PinSide side = PinSide::kLeft;
    double frac = 0.5;
    bool hit = false;
    if (std::abs(screen_pos.x() - sr.left()) <= band &&
        screen_pos.y() >= sr.top() + corner_guard &&
        screen_pos.y() <= sr.bottom() - corner_guard) {
      side = PinSide::kLeft;
      frac = std::clamp(
          (screen_pos.y() - sr.top()) / std::max(1.0, sr.height()), 0.1, 0.9);
      hit = true;
    } else if (std::abs(screen_pos.x() - sr.right()) <= band &&
               screen_pos.y() >= sr.top() + corner_guard &&
               screen_pos.y() <= sr.bottom() - corner_guard) {
      side = PinSide::kRight;
      frac = std::clamp(
          (screen_pos.y() - sr.top()) / std::max(1.0, sr.height()), 0.1, 0.9);
      hit = true;
    } else if (std::abs(screen_pos.y() - sr.top()) <= band &&
               screen_pos.x() >= sr.left() + corner_guard &&
               screen_pos.x() <= sr.right() - corner_guard) {
      side = PinSide::kTop;
      frac = std::clamp(
          (screen_pos.x() - sr.left()) / std::max(1.0, sr.width()), 0.1, 0.9);
      hit = true;
    } else if (std::abs(screen_pos.y() - sr.bottom()) <= band &&
               screen_pos.x() >= sr.left() + corner_guard &&
               screen_pos.x() <= sr.right() - corner_guard) {
      side = PinSide::kBottom;
      frac = std::clamp(
          (screen_pos.x() - sr.left()) / std::max(1.0, sr.width()), 0.1, 0.9);
      hit = true;
    }
    if (hit) {
      if (out_block_id) *out_block_id = id;
      if (out_side) *out_side = side;
      if (out_fraction) *out_fraction = frac;
      return true;
    }
  }
  return false;
}

// 仅在高细节态（zoom >= kIconLodZoom）开放左边缘动态加口命中，
// 防止低缩放概览下拖拽模块误触加口。
bool CanvasWidget::HitTestMultiInputDynamicEdge(const QPointF& screen_pos,
                                                localroute::Id* out_block_id,
                                                bool wiring_target_mode) const {
  if (zoom_ < ThemeTokens::kIconLodZoom) {
    return false;
  }
  const QPointF world_pos = ScreenToWorld(screen_pos);
  const double band_w =
      (interaction_config_.dynamic_edge_band_px + 6.0) / std::max(zoom_, 0.05);
  const localroute::Rect probe{world_pos.x() - band_w, world_pos.y() - band_w,
                               world_pos.x() + band_w, world_pos.y() + band_w};
  const auto& view = ActiveView();
  for (localroute::Id id : view.QueryBlocks(probe)) {
    const CanvasBlockState* visual = canvas_model_.FindBlock(id);
    if (!visual) {
      continue;
    }
    const bool supports_dynamic_add =
        visual->shape == BlockShape::kSumCircle ||
        visual->shape == BlockShape::kSumRect ||
        visual->shape == BlockShape::kNarrowBar ||
        visual->shape == BlockShape::kSubsystem ||
        visual->shape == BlockShape::kModelReference;
    if (!supports_dynamic_add) {
      continue;
    }
    const localroute::Block& b = view.block(id);
    int left_inputs = 0;
    for (const localroute::Pin& p : b.pins) {
      if (ClassifyPinSide(p) == PinSide::kLeft) {
        ++left_inputs;
      }
    }
    if (left_inputs < 1) {
      continue;
    }
    const QPointF tl = WorldToScreen(QPointF(b.rect.l, b.rect.t));
    const QPointF br = WorldToScreen(QPointF(b.rect.r, b.rect.b));
    const QRectF sr(tl, br);
    const double band = interaction_config_.dynamic_edge_band_px + 4.0;
    const bool is_narrow = visual->shape == BlockShape::kNarrowBar;
    const bool in_band = (is_narrow && !wiring_target_mode)
                             ? (screen_pos.x() < sr.left() - 1.5 &&
                                screen_pos.x() >= sr.left() - band)
                             : (std::abs(screen_pos.x() - sr.left()) <= band);
    if (in_band && screen_pos.y() >= sr.top() - 4.0 &&
        screen_pos.y() <= sr.bottom() + 4.0) {
      if (out_block_id) *out_block_id = id;
      return true;
    }
  }
  return false;
}

bool CanvasWidget::HitTestWireVertex(const QPointF& screen_pos,
                                     localroute::Id* out_conn_id,
                                     std::size_t* out_vertex_index) const {
  if (zoom_ < ThemeTokens::kIconLodZoom) {
    return false;
  }
  const QPointF world_pos = ScreenToWorld(screen_pos);
  const double tol_px = interaction_config_.wire_vertex_hit_px;
  const double tol_world = tol_px / zoom_;
  const double tol_sq = tol_px * tol_px;
  const localroute::Rect probe{
      world_pos.x() - tol_world, world_pos.y() - tol_world,
      world_pos.x() + tol_world, world_pos.y() + tol_world};
  const auto& routes = ActiveView().all_routes();
  for (localroute::Id cid : scene_.routing.route_spatial_index.Query(probe)) {
    const auto idx_it = scene_.routing.route_cache_index.find(cid);
    if (idx_it == scene_.routing.route_cache_index.end() ||
        idx_it->second >= scene_.routing.route_cache.size()) {
      continue;
    }
    const CachedRoute& entry = scene_.routing.route_cache[idx_it->second];
    if (entry.status == localroute::Status::kPending) {
      continue;
    }
    const auto rit = routes.find(cid);
    if (rit == routes.end() || rit->second.points.size() < 3) {
      continue;
    }
    const auto& pts = rit->second.points;
    for (std::size_t i = 1; i + 1 < pts.size(); ++i) {
      const QPointF sp = WorldToScreen(QPointF(pts[i].x, pts[i].y));
      const QPointF d = sp - screen_pos;
      if (d.x() * d.x() + d.y() * d.y() <= tol_sq) {
        if (out_conn_id) *out_conn_id = cid;
        if (out_vertex_index) *out_vertex_index = i;
        return true;
      }
    }
  }
  return false;
}

bool CanvasWidget::HitTestWire(const QPointF& screen_pos,
                               localroute::Id* out_conn_id) const {
  const QPointF world_pos = ScreenToWorld(screen_pos);
  const double tol_px = std::max(5.0, interaction_config_.wire_segment_hit_px);
  const double tol_world = tol_px / std::max(zoom_, 0.05);
  const double tol_sq = tol_px * tol_px;
  const localroute::Rect probe{
      world_pos.x() - tol_world, world_pos.y() - tol_world,
      world_pos.x() + tol_world, world_pos.y() + tol_world};
  const auto& view = ActiveView();
  const auto& routes = view.all_routes();
  for (localroute::Id cid : scene_.routing.route_spatial_index.Query(probe)) {
    std::vector<localroute::Point> pts;
    const auto rit = routes.find(cid);
    if (rit == routes.end() ||
        rit->second.status == localroute::Status::kPending ||
        rit->second.points.empty()) {
      pts = view.Preview(cid);
    } else {
      pts = rit->second.points;
    }
    for (std::size_t j = 1; j < pts.size(); ++j) {
      const QPointF a = WorldToScreen(QPointF(pts[j - 1].x, pts[j - 1].y));
      const QPointF b = WorldToScreen(QPointF(pts[j].x, pts[j].y));
      if (PointToSegDistSq(screen_pos, a, b) <= tol_sq) {
        if (out_conn_id) {
          *out_conn_id = cid;
        }
        return true;
      }
    }
  }
  return false;
}

bool CanvasWidget::HitTestWireSegment(const QPointF& screen_pos,
                                      localroute::Id* out_conn_id,
                                      std::size_t* out_seg_index,
                                      bool* out_is_vertical) const {
  if (zoom_ < ThemeTokens::kIconLodZoom) {
    return false;
  }
  const QPointF world_pos = ScreenToWorld(screen_pos);
  const double tol_px = interaction_config_.wire_segment_hit_px;
  const double tol_world = tol_px / zoom_;
  const double tol_sq = tol_px * tol_px;
  const localroute::Rect probe{
      world_pos.x() - tol_world, world_pos.y() - tol_world,
      world_pos.x() + tol_world, world_pos.y() + tol_world};
  const auto& view = ActiveView();
  const auto& routes = view.all_routes();

  bool found = false;
  double best_dist_sq = tol_sq + 1.0;
  bool best_is_middle = false;
  localroute::Id best_cid = 0;
  std::size_t best_idx = 0;
  bool best_vert = false;

  for (localroute::Id cid : scene_.routing.route_spatial_index.Query(probe)) {
    const auto idx_it = scene_.routing.route_cache_index.find(cid);
    if (idx_it == scene_.routing.route_cache_index.end() ||
        idx_it->second >= scene_.routing.route_cache.size()) {
      continue;
    }
    if (scene_.routing.route_cache[idx_it->second].status ==
        localroute::Status::kPending) {
      continue;
    }
    const auto rit = routes.find(cid);
    if (rit == routes.end() || rit->second.points.size() < 2) {
      continue;
    }
    const auto& pts = rit->second.points;
    for (std::size_t j = 0; j + 1 < pts.size(); ++j) {
      const localroute::Point& p0 = pts[j];
      const localroute::Point& p1 = pts[j + 1];
      if (std::abs(p0.x - p1.x) <= 1e-6 && std::abs(p0.y - p1.y) <= 1e-6) {
        continue;
      }
      // Diagonal segments cannot be orthogonal-dragged as segments.
      if (std::abs(p0.x - p1.x) > 1e-4 && std::abs(p0.y - p1.y) > 1e-4) {
        continue;
      }
      const QPointF a = WorldToScreen(QPointF(p0.x, p0.y));
      const QPointF b = WorldToScreen(QPointF(p1.x, p1.y));
      const double d2 = PointToSegDistSq(screen_pos, a, b);
      if (d2 <= tol_sq) {
        const bool is_middle =
            (pts.size() >= 4 && j >= 1 && j + 2 < pts.size());
        if (!found || d2 < best_dist_sq - 1.0 ||
            (std::abs(d2 - best_dist_sq) <= 1.0 && is_middle &&
             !best_is_middle)) {
          found = true;
          best_dist_sq = d2;
          best_is_middle = is_middle;
          best_cid = cid;
          best_idx = j;
          best_vert = std::abs(p0.x - p1.x) <= std::abs(p0.y - p1.y);
        }
      }
    }
  }
  if (!found) {
    return false;
  }
  if (out_conn_id) *out_conn_id = best_cid;
  if (out_seg_index) *out_seg_index = best_idx;
  if (out_is_vertical) *out_is_vertical = best_vert;
  return true;
}

// 按逆 Z 序判定块体命中：保证上层模块优先响应点击与拖拽。
localroute::Id CanvasWidget::HitTestBlock(const QPointF& world_pos) const {
  const auto& view = ActiveView();
  const double pad =
      interaction_config_.narrow_block_hit_outset_px / std::max(zoom_, 0.05);
  const localroute::Rect probe{world_pos.x() - pad, world_pos.y() - pad,
                               world_pos.x() + pad, world_pos.y() + pad};
  std::vector<localroute::Id> ids = view.QueryBlocks(probe);
  std::sort(ids.begin(), ids.end(), [&](localroute::Id a, localroute::Id b) {
    const CanvasBlockState* state_a = canvas_model_.FindBlock(a);
    const CanvasBlockState* state_b = canvas_model_.FindBlock(b);
    const std::uint64_t za = state_a ? state_a->z_order : a;
    const std::uint64_t zb = state_b ? state_b->z_order : b;
    return za > zb;
  });
  for (localroute::Id id : ids) {
    const localroute::Rect& rect = view.block(id).rect;
    const CanvasBlockState* state = canvas_model_.FindBlock(id);
    localroute::Rect hit_rect = rect;
    if (state && state->shape == BlockShape::kNarrowBar) {
      const double center_x = (rect.l + rect.r) * 0.5;
      const double bar_half = std::max((rect.r - rect.l) * 0.5,
                                       ThemeTokens::kMuxBarWorldWidthPx * 0.5);
      hit_rect = {center_x - bar_half - pad, rect.t - pad,
                  center_x + bar_half + pad, rect.b + pad};
    } else if (state && (state->shape == BlockShape::kBusbar ||
                         state->kind == BlockKind::kBusbar)) {
      hit_rect = {rect.l - pad, rect.t - pad, rect.r + pad, rect.b + pad};
    }
    if (world_pos.x() >= hit_rect.l && world_pos.x() <= hit_rect.r &&
        world_pos.y() >= hit_rect.t && world_pos.y() <= hit_rect.b) {
      return id;
    }
  }
  return std::numeric_limits<localroute::Id>::max();
}

bool CanvasWidget::HitTestMultiSelectionBoxEdge(
    const QPointF& screen_pos) const {
  if (!HasMultiSelectionBox() || is_canvas_locked()) {
    return false;
  }
  localroute::Rect multi_world{};
  if (!ComputeSelectionWorldBounds(&multi_world, true, true)) {
    return false;
  }
  const QRectF bounds =
      QRectF(WorldToScreen(QPointF(multi_world.l, multi_world.t)),
             WorldToScreen(QPointF(multi_world.r, multi_world.b)))
          .normalized();
  const double outset = canvas::render::ComputeMultiBoxOutsetPx(
      zoom_, theme_config_.multi_box_outset_px,
      theme_config_.block_border_world_px);
  constexpr double kBandPx = 6.0;
  const QRectF box = bounds.adjusted(-outset, -outset, outset, outset);
  const QRectF outer = box.adjusted(-kBandPx, -kBandPx, kBandPx, kBandPx);
  if (!outer.contains(screen_pos)) {
    return false;
  }
  const QRectF inner = box.adjusted(kBandPx, kBandPx, -kBandPx, -kBandPx);
  return !inner.isValid() || !inner.contains(screen_pos);
}

localroute::Id CanvasWidget::HitTestAreaGrip(const QPointF& screen_pos,
                                             int* out_edge) const {
  const double band = ThemeTokens::kDynamicEdgeBandPx;
  std::vector<const CanvasAnnotation*> areas;
  for (const CanvasAnnotation& a : canvas_model_.annotations()) {
    if (a.kind == CanvasAnnotationKind::kArea) {
      areas.push_back(&a);
    }
  }
  std::stable_sort(areas.begin(), areas.end(),
                   [](const CanvasAnnotation* a, const CanvasAnnotation* b) {
                     return a->z_order > b->z_order;
                   });
  for (const CanvasAnnotation* area : areas) {
    const QRectF sr(WorldToScreen(QPointF(area->rect.l, area->rect.t)),
                    WorldToScreen(QPointF(area->rect.r, area->rect.b)));
    const QRectF norm = sr.normalized();
    if (!norm.adjusted(-band, -band, band, band).contains(screen_pos)) {
      continue;
    }
    const QRectF title_rect(norm.left(), norm.top(), norm.width(), 22.0);
    if (title_rect.contains(screen_pos)) {
      if (out_edge) *out_edge = 1;
      return area->id;
    }
    if (std::abs(screen_pos.x() - norm.left()) <= band) {
      if (out_edge) *out_edge = 0;
      return area->id;
    }
    if (std::abs(screen_pos.y() - norm.top()) <= band) {
      if (out_edge) *out_edge = 1;
      return area->id;
    }
    if (std::abs(screen_pos.x() - norm.right()) <= band) {
      if (out_edge) *out_edge = 2;
      return area->id;
    }
    if (std::abs(screen_pos.y() - norm.bottom()) <= band) {
      if (out_edge) *out_edge = 3;
      return area->id;
    }
  }
  return 0;
}

localroute::Id CanvasWidget::HitTestAnnotation(const QPointF& world_pos,
                                               bool include_areas) const {
  std::vector<const CanvasAnnotation*> items;
  for (const CanvasAnnotation& a : canvas_model_.annotations()) {
    if (!include_areas && a.kind == CanvasAnnotationKind::kArea) {
      continue;
    }
    if (world_pos.x() >= a.rect.l && world_pos.x() <= a.rect.r &&
        world_pos.y() >= a.rect.t && world_pos.y() <= a.rect.b) {
      items.push_back(&a);
    }
  }
  std::stable_sort(items.begin(), items.end(),
                   [](const CanvasAnnotation* a, const CanvasAnnotation* b) {
                     return a->z_order > b->z_order;
                   });
  return items.empty() ? 0 : items.front()->id;
}

QFont CanvasWidget::BlockNameFontForZoom(double zoom, const QString& family) {
  return canvas::render::MakeCanvasFont(
      family, std::max(1.0, 9.0 * std::max(zoom, 0.05)));
}

QRectF CanvasWidget::ComputeBlockNameScreenRect(localroute::Id block_id,
                                                bool hovered, bool selected,
                                                QString* out_display_name,
                                                int* out_align) const {
  const auto& view = ActiveView();
  const auto bit = view.all_blocks().find(block_id);
  if (bit == view.all_blocks().end()) {
    return QRectF();
  }
  const CanvasBlockState* visual = canvas_model_.FindBlock(block_id);
  if (!visual) {
    return QRectF();
  }
  const QString family = visual->font_family.empty()
                             ? QString()
                             : QString::fromUtf8(visual->font_family.c_str());
  const QFont sf = BlockNameFontForZoom(zoom_, family);
  const QFontMetricsF fm(sf);
  const localroute::Rect& wr = bit->second.rect;
  const QRectF br = QRectF(WorldToScreen(QPointF(wr.l, wr.t)),
                           WorldToScreen(QPointF(wr.r, wr.b)))
                        .normalized();
  const QString name_text = QString::fromUtf8(visual->name.c_str());
  const NamePlacement eff_placement =
      ResolveEffectiveNamePlacement(visual->name_placement, bit->second.pins);
  QString display_name = name_text;
  if (!hovered && !selected &&
      (eff_placement == NamePlacement::kBelow ||
       eff_placement == NamePlacement::kAbove)) {
    const double max_label_w =
        std::max(br.width() + 28.0 * zoom_, 88.0 * zoom_);
    display_name = fm.elidedText(name_text, Qt::ElideMiddle, max_label_w);
  }
  const double adv = fm.horizontalAdvance(display_name);
  const double fh = fm.height();
  const double pad_w = 8.0 * std::clamp(zoom_, 0.5, 4.0);
  const double pad_h = 4.0 * std::clamp(zoom_, 0.5, 4.0);
  const double tw = std::max(12.0 * zoom_, adv) + pad_w;
  const double th = std::max(12.0 * zoom_, fh) + pad_h;
  const double gap_v = std::max(3.5, 2.0 * zoom_);
  const double gap_h = std::max(5.0, 4.0 * zoom_);
  const double cx = br.center().x();
  const double cy = br.center().y();
  QRectF name_rect;
  int align = Qt::AlignCenter;
  switch (eff_placement) {
    case NamePlacement::kAbove:
      name_rect = QRectF(cx - tw * 0.5, br.top() - th - gap_v, tw, th);
      break;
    case NamePlacement::kBelow:
      if (ShouldOffsetBelowLabelFromDownPin(visual->name_placement,
                                            bit->second.pins)) {
        name_rect = QRectF(cx + 6.0 * zoom_, br.bottom() + gap_v, tw, th);
        align = Qt::AlignLeft | Qt::AlignVCenter;
      } else {
        name_rect = QRectF(cx - tw * 0.5, br.bottom() + gap_v, tw, th);
      }
      break;
    case NamePlacement::kLeft:
      name_rect = QRectF(br.left() - tw - gap_h, cy - th * 0.5, tw, th);
      align = Qt::AlignRight | Qt::AlignVCenter;
      break;
    case NamePlacement::kRight:
      name_rect = QRectF(br.right() + gap_h, cy - th * 0.5, tw, th);
      align = Qt::AlignLeft | Qt::AlignVCenter;
      break;
  }
  if (out_display_name) *out_display_name = display_name;
  if (out_align) *out_align = align;
  return name_rect;
}

localroute::Rect CanvasWidget::ComputeBlockNameWorldRect(
    localroute::Id block_id, bool hovered, bool selected) const {
  const QRectF sr = ComputeBlockNameScreenRect(block_id, hovered, selected);
  if (sr.isEmpty()) {
    return localroute::Rect{};
  }
  const QPointF tl = ScreenToWorld(sr.topLeft());
  const QPointF br = ScreenToWorld(sr.bottomRight());
  return localroute::Rect{std::min(tl.x(), br.x()), std::min(tl.y(), br.y()),
                          std::max(tl.x(), br.x()), std::max(tl.y(), br.y())};
}

bool CanvasWidget::HitTestBlockNameLabel(const QPointF& screen_pos,
                                         localroute::Id* out_block_id) const {
  if (zoom_ * 9.0 < theme_config_.text_lod_screen_px) {
    return false;
  }
  const QPointF world = ScreenToWorld(screen_pos);
  const double inv_z = 1.0 / std::max(zoom_, 0.2);
  const localroute::Rect probe{
      world.x() - 120.0 * inv_z, world.y() - 40.0 * inv_z,
      world.x() + 120.0 * inv_z, world.y() + 40.0 * inv_z};
  const auto& view = ActiveView();
  for (localroute::Id id : view.QueryBlocks(probe)) {
    const bool selected = interaction_.selection.blocks.count(id) != 0;
    const bool hovered =
        (id == interaction_.selection.hover_name_revealed_block_id);
    if (!canvas_model_.BlockShouldShowName(id, hovered, selected)) {
      continue;
    }
    const QRectF screen_label =
        ComputeBlockNameScreenRect(id, hovered, selected)
            .adjusted(-3.0, -3.0, 3.0, 3.0);
    if (screen_label.contains(screen_pos)) {
      if (out_block_id) *out_block_id = id;
      return true;
    }
  }
  return false;
}

bool CanvasWidget::HitTestSignalLabel(const QPointF& screen_pos,
                                      localroute::Id* out_conn_id) const {
  if (zoom_ * 10.0 < ThemeTokens::kTextLodScreenPx) {
    return false;
  }
  const QPointF world = ScreenToWorld(screen_pos);
  const double inv_z = 1.0 / std::max(zoom_, 0.2);
  const localroute::Rect probe{
      world.x() - 80.0 * inv_z, world.y() - 40.0 * inv_z,
      world.x() + 80.0 * inv_z, world.y() + 40.0 * inv_z};
  const auto& routes = ActiveView().all_routes();
  for (localroute::Id cid : scene_.routing.route_spatial_index.Query(probe)) {
    const CanvasSignalState* sig = canvas_model_.FindSignal(cid);
    if (!sig || !sig->visible_name || sig->name.empty()) {
      continue;
    }
    const auto rit = routes.find(cid);
    if (rit == routes.end() || rit->second.points.size() < 2) {
      continue;
    }
    const auto& pts = rit->second.points;
    double total = 0.0;
    for (std::size_t i = 1; i < pts.size(); ++i) {
      total += std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    }
    double target = total * std::clamp(sig->label_t, 0.05, 0.95);
    localroute::Point anchor = pts.front();
    for (std::size_t i = 1; i < pts.size(); ++i) {
      const double len =
          std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
      if (target <= len && len > 1e-6) {
        const double t = target / len;
        anchor = {pts[i - 1].x + (pts[i].x - pts[i - 1].x) * t,
                  pts[i - 1].y + (pts[i].y - pts[i - 1].y) * t};
        break;
      }
      target -= len;
    }
    const auto eff_off =
        canvas::core::ResolveEffectiveSignalLabelOffset(*sig, pts);
    const QPointF sp = WorldToScreen(QPointF(anchor.x, anchor.y)) +
                       QPointF(eff_off.first, eff_off.second);
    const double w =
        std::max(36.0, static_cast<double>(sig->name.size()) * 7.5);
    const QRectF box(sp.x() - 4.0, sp.y() - 12.0, w + 8.0, 18.0);
    if (box.contains(screen_pos)) {
      if (out_conn_id) *out_conn_id = cid;
      return true;
    }
  }
  return false;
}

bool CanvasWidget::IsBusbarBlock(localroute::Id block_id) const {
  return canvas::core::IsBusbarVisual(canvas_model_.FindBlock(block_id));
}

bool CanvasWidget::ShouldSkipOppositeBusbarPin(const PinHit& wire_src,
                                               const PinHit& target) const {
  if (!wire_src.valid || !target.valid || !IsBusbarBlock(target.block_id)) {
    return false;
  }
  const auto& all_blocks = ActiveView().all_blocks();
  const auto bit = all_blocks.find(target.block_id);
  if (bit == all_blocks.end()) {
    return false;
  }
  const localroute::Block& blk = bit->second;
  const localroute::Pin* hit_pin = nullptr;
  for (const localroute::Pin& p : blk.pins) {
    if (p.id == target.pin_id) {
      hit_pin = &p;
      break;
    }
  }
  if (!hit_pin) {
    return false;
  }
  const double cx = (blk.rect.l + blk.rect.r) * 0.5;
  const double cy = (blk.rect.t + blk.rect.b) * 0.5;
  const double w = blk.rect.r - blk.rect.l;
  const double h = blk.rect.b - blk.rect.t;
  auto expected_dir = localroute::kUp;
  if (w >= h) {
    expected_dir =
        (wire_src.world_pos.y <= cy) ? localroute::kUp : localroute::kDown;
  } else {
    expected_dir =
        (wire_src.world_pos.x <= cx) ? localroute::kLeft : localroute::kRight;
  }
  return (hit_pin->dirs & expected_dir) == 0;
}

CanvasWidget::BusbarAttachTarget CanvasWidget::HitTestBusbarAttachTarget(
    const QPointF& screen_pos, const PinHit& wire_src) const {
  BusbarAttachTarget out;
  if (!wire_src.valid || wire_src.pin_id == 0 ||
      zoom_ < ThemeTokens::kIconLodZoom) {
    return out;
  }
  if (IsBusbarBlock(wire_src.block_id)) {
    return out;
  }
  const PhysicalDomain src_dom =
      EffectivePinDomain(wire_src.block_id, wire_src.pin_id);
  if (src_dom == PhysicalDomain::kNone) {
    return out;
  }
  const QPointF world_pos = ScreenToWorld(screen_pos);
  if (!std::isfinite(world_pos.x()) || !std::isfinite(world_pos.y())) {
    return out;
  }
  const double tol_world =
      std::max(interaction_config_.port_hit_radius_px, 10.0) /
      std::max(zoom_, 0.05);
  const localroute::Rect probe{
      world_pos.x() - tol_world, world_pos.y() - tol_world,
      world_pos.x() + tol_world, world_pos.y() + tol_world};
  const auto& view = ActiveView();
  std::vector<localroute::Id> ids = view.QueryBlocks(probe);
  std::sort(ids.begin(), ids.end(), [&](localroute::Id a, localroute::Id b) {
    const CanvasBlockState* sa = canvas_model_.FindBlock(a);
    const CanvasBlockState* sb = canvas_model_.FindBlock(b);
    const std::uint64_t za = sa ? sa->z_order : a;
    const std::uint64_t zb = sb ? sb->z_order : b;
    if (za != zb) return za > zb;
    return a < b;
  });

  const double grid = interaction_config_.implicit_grid_world_px > 0.0
                          ? interaction_config_.implicit_grid_world_px
                          : 5.0;
  for (localroute::Id bid : ids) {
    if (bid == wire_src.block_id || !IsBusbarBlock(bid)) {
      continue;
    }
    const CanvasBlockState* vis = canvas_model_.FindBlock(bid);
    if (!vis || vis->domain != src_dom) {
      continue;
    }
    const localroute::Rect& r = view.block(bid).rect;
    if (world_pos.x() < r.l - tol_world || world_pos.x() > r.r + tol_world ||
        world_pos.y() < r.t - tol_world || world_pos.y() > r.b + tol_world) {
      continue;
    }
    const double w = std::max(1.0, r.r - r.l);
    const double h = std::max(1.0, r.b - r.t);
    const bool horiz = (w >= h);
    if (horiz) {
      const double margin = std::min(4.0, w * 0.2);
      const double lo = r.l + margin;
      const double hi = std::max(lo, r.r - margin);
      double sx = std::round(world_pos.x() / grid) * grid;
      sx = std::clamp(sx, lo, hi);
      const double cy = (r.t + r.b) * 0.5;
      const bool attach_top = wire_src.world_pos.y <= cy;
      out.valid = true;
      out.block_id = bid;
      out.norm_x = std::clamp((sx - r.l) / w, 0.0, 1.0);
      out.norm_y = attach_top ? 0.0 : 1.0;
      out.dirs = attach_top ? localroute::kUp : localroute::kDown;
      out.world_pos = {r.l + out.norm_x * w, attach_top ? r.t : r.b};
      return out;
    } else {
      const double margin = std::min(4.0, h * 0.2);
      const double lo = r.t + margin;
      const double hi = std::max(lo, r.b - margin);
      double sy = std::round(world_pos.y() / grid) * grid;
      sy = std::clamp(sy, lo, hi);
      const double cx = (r.l + r.r) * 0.5;
      const bool attach_left = wire_src.world_pos.x <= cx;
      out.valid = true;
      out.block_id = bid;
      out.norm_x = attach_left ? 0.0 : 1.0;
      out.norm_y = std::clamp((sy - r.t) / h, 0.0, 1.0);
      out.dirs = attach_left ? localroute::kLeft : localroute::kRight;
      out.world_pos = {attach_left ? r.l : r.r, r.t + out.norm_y * h};
      return out;
    }
  }
  return out;
}
