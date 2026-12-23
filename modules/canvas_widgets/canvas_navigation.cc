// Camera animation, fit/zoom commands, and viewport coordinate sync.
// Implements FitAll, FitSelection, ZoomToBlock, and smooth camera stepping.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QStringList>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "canvas_widget.h"

using namespace canvas::core;

using namespace canvas_geometry;

void CanvasWidget::SetFitAnimationMs(int ms) {
  interaction_config_.fit_animation_ms = std::clamp(ms, 0, 1000);
  if (interaction_config_.fit_animation_ms <= 0) {
    CancelCameraAnimation();
  }
}

void CanvasWidget::CancelCameraAnimation() {
  if (render_state_.camera_anim.active) {
    render_state_.camera_anim.active = false;
    view_anim_timer_.stop();
  }
}

void CanvasWidget::AnimateCameraTo(double target_zoom,
                                   const QPointF& target_pan) {
  const double clamped_zoom = std::clamp(target_zoom,
                                         interaction_config_.minimum_zoom,
                                         interaction_config_.maximum_zoom);
  const bool should_animate = interaction_config_.fit_animation_ms > 0 &&
                              isVisible() &&
                              (std::abs(clamped_zoom - zoom_) > 1e-4 ||
                               (target_pan - pan_offset_).manhattanLength() > 0.75);
  if (!should_animate) {
    CancelCameraAnimation();
    zoom_ = clamped_zoom;
    pan_offset_ = target_pan;
    SyncCameraState();
    UpdateViewportPriority();
    SyncActionBarOverlay();
    update();
    emit StatusChanged();
    return;
  }
  render_state_.camera_anim.start_zoom = zoom_;
  render_state_.camera_anim.target_zoom = clamped_zoom;
  render_state_.camera_anim.start_pan = pan_offset_;
  render_state_.camera_anim.target_pan = target_pan;
  render_state_.camera_anim.active = true;
  render_state_.camera_anim.clock.restart();
  if (!view_anim_timer_.isActive()) {
    view_anim_timer_.start();
  }
  StepCameraAnimation();
}

void CanvasWidget::StepCameraAnimation() {
  if (!render_state_.camera_anim.active) {
    view_anim_timer_.stop();
    return;
  }
  const int duration = std::max(1, interaction_config_.fit_animation_ms);
  const double t = std::clamp(
      static_cast<double>(render_state_.camera_anim.clock.elapsed()) /
          static_cast<double>(duration),
      0.0, 1.0);
  const double ease = 1.0 - std::pow(1.0 - t, 3.0);
  zoom_ = render_state_.camera_anim.start_zoom +
          (render_state_.camera_anim.target_zoom -
           render_state_.camera_anim.start_zoom) *
              ease;
  pan_offset_ = render_state_.camera_anim.start_pan +
                (render_state_.camera_anim.target_pan -
                 render_state_.camera_anim.start_pan) *
                    ease;
  SyncCameraState();
  if (t >= 1.0 - 1e-6) {
    zoom_ = render_state_.camera_anim.target_zoom;
    pan_offset_ = render_state_.camera_anim.target_pan;
    CancelCameraAnimation();
  }
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

void CanvasWidget::UsableViewportInsets(double* left_pad, double* right_pad,
                                        double* vert_pad) const {
  const double pad = std::max(
      interaction_config_.fit_padding_min_px,
      std::min(width(), height()) * interaction_config_.fit_padding_fraction);
  double lp = pad;
  if (overlays_.editor_palette && overlays_.editor_palette->isVisible()) {
    const double palette_right =
        static_cast<double>(overlays_.editor_palette->geometry().right() + 1);
    if (palette_right > 0.0 &&
        palette_right < static_cast<double>(width()) * 0.5) {
      lp = std::max(pad, palette_right + 12.0);
    }
  }
  if (left_pad) *left_pad = lp;
  if (right_pad) *right_pad = pad;
  if (vert_pad) *vert_pad = pad;
}

void CanvasWidget::FitAll() {
  pending_initial_center_ = false;
  RefreshWorldBounds();
  const double bw = std::max(
      1.0, scene_.routing.world_bounds.r - scene_.routing.world_bounds.l);
  const double bh = std::max(
      1.0, scene_.routing.world_bounds.b - scene_.routing.world_bounds.t);
  double left_pad = 0.0;
  double right_pad = 0.0;
  double vert_pad = 0.0;
  UsableViewportInsets(&left_pad, &right_pad, &vert_pad);
  const double vw =
      std::max(1.0, static_cast<double>(width()) - left_pad - right_pad);
  const double vh =
      std::max(1.0, static_cast<double>(height()) - 2.0 * vert_pad);
  const double target_zoom = std::clamp(std::min(vw / bw, vh / bh),
                                        interaction_config_.minimum_zoom,
                                        interaction_config_.maximum_zoom);
  const double cx =
      (scene_.routing.world_bounds.l + scene_.routing.world_bounds.r) * 0.5;
  const double cy =
      (scene_.routing.world_bounds.t + scene_.routing.world_bounds.b) * 0.5;
  const QPointF target_pan(left_pad + vw * 0.5 - cx * target_zoom,
                           height() * 0.5 - cy * target_zoom);
  AnimateCameraTo(target_zoom, target_pan);
}

void CanvasWidget::ZoomToBlock(localroute::Id block_id) {
  pending_initial_center_ = false;
  const auto& blocks = ActiveView().all_blocks();
  const auto it = blocks.find(block_id);
  if (it == blocks.end()) return;
  const localroute::Rect& r = it->second.rect;
  const double bw = std::max(16.0, r.r - r.l);
  const double bh = std::max(16.0, r.b - r.t);
  const double pad = std::max(
      interaction_config_.fit_padding_min_px,
      std::min(width(), height()) * interaction_config_.fit_padding_fraction);
  const double vw = std::max(40.0, static_cast<double>(width()) - 2.0 * pad);
  const double vh = std::max(40.0, static_cast<double>(height()) - 2.0 * pad);
  const double target_zoom = std::clamp(std::min(vw / (bw * 2.2), vh / (bh * 2.2)),
                                        interaction_config_.minimum_zoom,
                                        interaction_config_.maximum_zoom);
  const double cx = (r.l + r.r) * 0.5;
  const double cy = (r.t + r.b) * 0.5;
  const QPointF target_pan(width() * 0.5 - cx * target_zoom,
                           height() * 0.5 - cy * target_zoom);
  AnimateCameraTo(target_zoom, target_pan);
}

void CanvasWidget::FitSelection() {
  pending_initial_center_ = false;
  if (interaction_.selection.blocks.empty() &&
      interaction_.selection.highlighted_conns.empty() &&
      interaction_.selection.selected_area_id == 0 &&
      interaction_.selection.area_ids.empty() &&
      interaction_.selection.annotations.empty()) {
    FitAll();
    return;
  }
  const auto& view = ActiveView();
  const auto& blocks = view.all_blocks();
  const auto& conns = view.all_conns();
  localroute::Rect bounds{std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::lowest(),
                          std::numeric_limits<double>::lowest()};
  bool found = false;
  auto expand_point = [&](double x, double y) {
    if (!std::isfinite(x) || !std::isfinite(y)) return;
    found = true;
    bounds.l = std::min(bounds.l, x);
    bounds.t = std::min(bounds.t, y);
    bounds.r = std::max(bounds.r, x);
    bounds.b = std::max(bounds.b, y);
  };
  for (localroute::Id id : interaction_.selection.blocks) {
    const auto it = blocks.find(id);
    if (it == blocks.end()) continue;
    expand_point(it->second.rect.l, it->second.rect.t);
    expand_point(it->second.rect.r, it->second.rect.b);
  }
  for (localroute::Id cid : interaction_.selection.highlighted_conns) {
    const auto cit = conns.find(cid);
    if (cit == conns.end()) continue;
    const auto bit_s = blocks.find(cit->second.src);
    const auto bit_d = blocks.find(cit->second.dst);
    if (bit_s != blocks.end()) {
      const localroute::Point p = PinPos(bit_s->second, cit->second.sp);
      expand_point(p.x, p.y);
    }
    if (bit_d != blocks.end()) {
      const localroute::Point p = PinPos(bit_d->second, cit->second.dp);
      expand_point(p.x, p.y);
    }
    if (const auto rit = view.all_routes().find(cid);
        rit != view.all_routes().end()) {
      for (const localroute::Point& pt : rit->second.points) {
        expand_point(pt.x, pt.y);
      }
    }
  }
  for (const CanvasAnnotation& ann : canvas_model_.annotations()) {
    const bool sel =
        (ann.kind == CanvasAnnotationKind::kArea)
            ? (ann.id == interaction_.selection.selected_area_id ||
               interaction_.selection.area_ids.count(ann.id) != 0)
            : (interaction_.selection.annotations.count(ann.id) != 0);
    if (!sel) continue;
    expand_point(ann.rect.l, ann.rect.t);
    expand_point(ann.rect.r, ann.rect.b);
  }
  if (!found) {
    FitAll();
    return;
  }
  double left_pad = 0.0;
  double right_pad = 0.0;
  double vert_pad = 0.0;
  UsableViewportInsets(&left_pad, &right_pad, &vert_pad);
  const double bw = std::max(1.0, bounds.r - bounds.l);
  const double bh = std::max(1.0, bounds.b - bounds.t);
  const double vw =
      std::max(1.0, static_cast<double>(width()) - left_pad - right_pad);
  const double vh =
      std::max(1.0, static_cast<double>(height()) - 2.0 * vert_pad);
  const double target_zoom = std::clamp(std::min(vw / bw, vh / bh),
                                        interaction_config_.minimum_zoom,
                                        interaction_config_.maximum_zoom);
  const QPointF center((bounds.l + bounds.r) * 0.5,
                       (bounds.t + bounds.b) * 0.5);
  const QPointF target_pan(left_pad + vw * 0.5 - center.x() * target_zoom,
                           height() * 0.5 - center.y() * target_zoom);
  AnimateCameraTo(target_zoom, target_pan);
}

void CanvasWidget::ResetLocalView() {
  const double target_zoom = std::clamp(1.0, interaction_config_.minimum_zoom,
                                        interaction_config_.maximum_zoom);
  const auto& view = ActiveView();
  const auto& blocks = view.all_blocks();
  bool has_sel = false;
  double min_x = std::numeric_limits<double>::max();
  double min_y = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double max_y = std::numeric_limits<double>::lowest();
  for (localroute::Id bid : interaction_.selection.blocks) {
    const auto it = blocks.find(bid);
    if (it == blocks.end()) continue;
    has_sel = true;
    min_x = std::min(min_x, it->second.rect.l);
    min_y = std::min(min_y, it->second.rect.t);
    max_x = std::max(max_x, it->second.rect.r);
    max_y = std::max(max_y, it->second.rect.b);
  }
  QPointF target_pan(width() * 0.5, height() * 0.5);
  if (has_sel) {
    const double cx = (min_x + max_x) * 0.5;
    const double cy = (min_y + max_y) * 0.5;
    target_pan = QPointF(width() * 0.5 - cx * target_zoom,
                         height() * 0.5 - cy * target_zoom);
  } else if (!blocks.empty()) {
    RefreshWorldBounds();
    const double cx =
        (scene_.routing.world_bounds.l + scene_.routing.world_bounds.r) * 0.5;
    const double cy =
        (scene_.routing.world_bounds.t + scene_.routing.world_bounds.b) * 0.5;
    target_pan = QPointF(width() * 0.5 - cx * target_zoom,
                         height() * 0.5 - cy * target_zoom);
  }
  pending_initial_center_ = (!isVisible() || width() <= 120 || height() <= 120);
  AnimateCameraTo(target_zoom, target_pan);
}

void CanvasWidget::ApplyPendingInitialCenter(bool clear_flag) {
  if (!pending_initial_center_ || width() <= 120 || height() <= 120) {
    return;
  }
  CancelCameraAnimation();
  const double target_zoom = std::clamp(1.0, interaction_config_.minimum_zoom,
                                        interaction_config_.maximum_zoom);
  RefreshWorldBounds();
  QPointF target_pan(width() * 0.5, height() * 0.5);
  if (!ActiveView().all_blocks().empty()) {
    const double cx =
        (scene_.routing.world_bounds.l + scene_.routing.world_bounds.r) * 0.5;
    const double cy =
        (scene_.routing.world_bounds.t + scene_.routing.world_bounds.b) * 0.5;
    target_pan = QPointF(width() * 0.5 - cx * target_zoom,
                         height() * 0.5 - cy * target_zoom);
  }
  zoom_ = target_zoom;
  pan_offset_ = target_pan;
  if (clear_flag) {
    pending_initial_center_ = false;
  }
  SyncCameraState();
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

void CanvasWidget::SyncCameraState() {
  camera_.SetViewport(static_cast<double>(std::max(1, width())),
                      static_cast<double>(std::max(1, height())),
                      std::max(1.0, devicePixelRatioF()));
  camera_.SetZoom(zoom_, interaction_config_.minimum_zoom,
                  interaction_config_.maximum_zoom);
  camera_.SetPan(pan_offset_.x(), pan_offset_.y());
}

void CanvasWidget::SetZoom100Percent() {
  pending_initial_center_ = false;
  SyncCameraState();
  camera_.Reset100KeepingCenter();
  const double target_zoom = std::clamp(camera_.zoom(),
                                        interaction_config_.minimum_zoom,
                                        interaction_config_.maximum_zoom);
  const QPointF target_pan(camera_.pan_x(), camera_.pan_y());
  AnimateCameraTo(target_zoom, target_pan);
}

localroute::Rect CanvasWidget::WorldViewportRect() const {
  const double z = std::clamp(zoom_, interaction_config_.minimum_zoom,
                              interaction_config_.maximum_zoom);
  const double inv = 1.0 / std::max(z, 1e-6);
  const double w = static_cast<double>(std::max(1, width()));
  const double h = static_cast<double>(std::max(1, height()));
  return localroute::Rect{(-pan_offset_.x()) * inv, (-pan_offset_.y()) * inv,
                          (w - pan_offset_.x()) * inv,
                          (h - pan_offset_.y()) * inv};
}

QPointF CanvasWidget::ScreenToWorld(const QPointF& p) const {
  const double z = std::clamp(zoom_, interaction_config_.minimum_zoom,
                              interaction_config_.maximum_zoom);
  const double inv = 1.0 / std::max(z, 1e-6);
  return QPointF((p.x() - pan_offset_.x()) * inv,
                 (p.y() - pan_offset_.y()) * inv);
}

QPointF CanvasWidget::WorldToScreen(const QPointF& p) const {
  const double z = std::clamp(zoom_, interaction_config_.minimum_zoom,
                              interaction_config_.maximum_zoom);
  return QPointF(p.x() * z + pan_offset_.x(), p.y() * z + pan_offset_.y());
}

void CanvasWidget::ZoomAt(const QPointF& screen_anchor, double factor) {
  if (!std::isfinite(factor) || factor <= 0.0) return;
  pending_initial_center_ = false;
  CancelCameraAnimation();
  SyncCameraState();
  camera_.SetZoomAtAnchor(zoom_ * factor, screen_anchor,
                          interaction_config_.minimum_zoom,
                          interaction_config_.maximum_zoom);
  zoom_ = camera_.zoom();
  pan_offset_ = QPointF(camera_.pan_x(), camera_.pan_y());
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

void CanvasWidget::ZoomByKeyboard(double factor) {
  QPointF anchor(width() * 0.5, height() * 0.5);
  if (!interaction_.selection.blocks.empty()) {
    const auto& blocks = ActiveView().all_blocks();
    localroute::Rect bounds{};
    bool initialized = false;
    for (localroute::Id id : interaction_.selection.blocks) {
      const auto it = blocks.find(id);
      if (it == blocks.end()) continue;
      if (!initialized) {
        bounds = it->second.rect;
        initialized = true;
      } else {
        bounds.l = std::min(bounds.l, it->second.rect.l);
        bounds.t = std::min(bounds.t, it->second.rect.t);
        bounds.r = std::max(bounds.r, it->second.rect.r);
        bounds.b = std::max(bounds.b, it->second.rect.b);
      }
    }
    if (initialized) {
      anchor = WorldToScreen(
          QPointF((bounds.l + bounds.r) * 0.5, (bounds.t + bounds.b) * 0.5));
    }
  }
  ZoomAt(anchor, factor);
}

void CanvasWidget::ScrollBy(const QPointF& screen_delta) {
  pending_initial_center_ = false;
  CancelCameraAnimation();
  SyncCameraState();
  camera_.PanByScreenDelta(screen_delta.x(), screen_delta.y());
  pan_offset_ = QPointF(camera_.pan_x(), camera_.pan_y());
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

bool CanvasWidget::ContentsExceedViewport() const {
  if (ActiveView().all_blocks().empty() &&
      canvas_model_.annotations().empty()) {
    return false;
  }
  const localroute::Rect viewport = WorldViewportRect();
  return scene_.routing.world_bounds.l < viewport.l ||
         scene_.routing.world_bounds.t < viewport.t ||
         scene_.routing.world_bounds.r > viewport.r ||
         scene_.routing.world_bounds.b > viewport.b;
}

bool CanvasWidget::ShouldShowMinimap() const {
  if (ActiveView().all_blocks().empty() &&
      canvas_model_.annotations().empty()) {
    return false;
  }
  using canvas::core::MinimapMode;
  const MinimapMode mode = interaction_config_.minimap_mode;
  if (mode == MinimapMode::kAlways) return true;
  if (mode == MinimapMode::kAuto && ContentsExceedViewport()) return true;
  return interaction_.pointer.minimap_visible && ContentsExceedViewport();
}

void CanvasWidget::SyncMinimapTogglePill() {
  if (!overlays_.minimap_toggle_pill) return;
  using canvas::core::MinimapMode;
  switch (interaction_config_.minimap_mode) {
    case MinimapMode::kAuto:
      overlays_.minimap_toggle_pill->setText(QStringLiteral("Map: Auto"));
      break;
    case MinimapMode::kAlways:
      overlays_.minimap_toggle_pill->setText(QStringLiteral("Map: Always"));
      break;
    case MinimapMode::kOff:
      overlays_.minimap_toggle_pill->setText(QStringLiteral("Map: Off"));
      break;
  }
  overlays_.minimap_toggle_pill->adjustSize();
  LayoutOverlayWidgets();
}

void CanvasWidget::SetMinimapMode(canvas::core::MinimapMode mode) {
  if (interaction_config_.minimap_mode == mode) return;
  interaction_config_.minimap_mode = mode;
  SyncMinimapTogglePill();
  update();
  emit StatusChanged();
}

void CanvasWidget::CycleMinimapMode() {
  using canvas::core::MinimapMode;
  switch (interaction_config_.minimap_mode) {
    case MinimapMode::kAuto:
      SetMinimapMode(MinimapMode::kAlways);
      break;
    case MinimapMode::kAlways:
      SetMinimapMode(MinimapMode::kOff);
      break;
    case MinimapMode::kOff:
      SetMinimapMode(MinimapMode::kAuto);
      break;
  }
}

QRectF CanvasWidget::MinimapCloseRect(const QRectF& map_rect) const {
  return QRectF(map_rect.right() - 22.0, map_rect.top() + 3.0, 18.0, 16.0);
}

localroute::Rect CanvasWidget::MinimapWorldBounds() const {
  return scene_.routing.world_bounds;
}

QRectF CanvasWidget::MinimapInnerRect(const QRectF& map_rect,
                                      localroute::Rect* out_bounds,
                                      double* out_scale) const {
  const QRectF raw_inner = map_rect.adjusted(8.0, 22.0, -8.0, -8.0);
  const double inner_w = std::max(1.0, raw_inner.width());
  const double inner_h = std::max(1.0, raw_inner.height());
  const localroute::Rect bounds = MinimapWorldBounds();
  const double bw = std::max(1.0, bounds.r - bounds.l);
  const double bh = std::max(1.0, bounds.b - bounds.t);
  const double scale = std::min(inner_w / bw, inner_h / bh);
  if (out_bounds) *out_bounds = bounds;
  if (out_scale) *out_scale = scale;
  return QRectF(raw_inner.center().x() - bw * scale * 0.5,
                raw_inner.center().y() - bh * scale * 0.5, bw * scale,
                bh * scale);
}

QRectF CanvasWidget::MinimapRect() const {
  int pill_h = 0;
  if (overlays_.minimap_toggle_pill &&
      overlays_.minimap_toggle_pill->isVisible()) {
    pill_h = std::max(pill_h, overlays_.minimap_toggle_pill->height());
  }
  const double bottom_reserve = pill_h > 0 ? static_cast<double>(pill_h) + 18.0
                                           : 12.0;
  double top_reserve = 8.0;
  for (const QWidget* top_pill :
       {static_cast<const QWidget*>(overlays_.explorer_toggle_pill),
        static_cast<const QWidget*>(overlays_.browser_toggle_pill)}) {
    if (top_pill && top_pill->isVisible()) {
      top_reserve =
          std::max(top_reserve,
                   static_cast<double>(top_pill->y() + top_pill->height() + 8));
    }
  }
  const double avail_h = static_cast<double>(height()) - bottom_reserve - top_reserve;
  const double max_h = std::max(40.0, avail_h);
  const double min_h = std::min(60.0, max_h);
  const double h = std::clamp(interaction_config_.minimap_height_px, min_h, max_h);
  const double y =
      std::max(top_reserve, static_cast<double>(height()) - h - bottom_reserve);

  double left_reserve = 10.0;
  if (overlays_.editor_palette && overlays_.editor_palette->isVisible()) {
    const double pal_top = static_cast<double>(overlays_.editor_palette->y());
    const double pal_bot =
        pal_top + static_cast<double>(overlays_.editor_palette->height());
    if (y < pal_bot + 8.0 && (y + h) > pal_top - 8.0) {
      left_reserve =
          std::max(left_reserve,
                   static_cast<double>(overlays_.editor_palette->x() +
                                       overlays_.editor_palette->width() + 10));
    }
  }
  double right_limit = static_cast<double>(width()) - 16.0;
  for (const QWidget* right_ov :
       {static_cast<const QWidget*>(overlays_.trace_nav_bar),
        static_cast<const QWidget*>(overlays_.hints_panel)}) {
    if (right_ov && right_ov->isVisible()) {
      const double ov_top = static_cast<double>(right_ov->y());
      const double ov_bot = ov_top + static_cast<double>(right_ov->height());
      if (y < ov_bot + 6.0 && (y + h) > ov_top - 6.0 &&
          static_cast<double>(right_ov->x()) > left_reserve + 60.0) {
        right_limit =
            std::min(right_limit, static_cast<double>(right_ov->x()) - 10.0);
      }
    }
  }
  const double max_w = std::max(60.0, right_limit - left_reserve);
  const double w = std::min(interaction_config_.minimap_width_px, max_w);
  return QRectF(left_reserve, y, w, h);
}

void CanvasWidget::PanViewportCenterTo(const QPointF& world_point) {
  pending_initial_center_ = false;
  CancelCameraAnimation();
  SyncCameraState();
  camera_.SetPan(width() * 0.5 - world_point.x() * zoom_,
                 height() * 0.5 - world_point.y() * zoom_);
  pan_offset_ = QPointF(camera_.pan_x(), camera_.pan_y());
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

std::vector<std::pair<localroute::Id, QString>>
CanvasWidget::BreadcrumbSegments() const {
  std::vector<std::pair<localroute::Id, QString>> out;
  out.emplace_back(0, QStringLiteral("Model"));
  for (std::size_t i = 0; i < scene_.pages.navigation_stack.size(); ++i) {
    const localroute::Id page_id = scene_.pages.navigation_stack[i];
    const localroute::Id parent_page =
        i == 0 ? 0 : scene_.pages.navigation_stack[i - 1];
    const auto parent = scene_.pages.saved_pages.find(parent_page);
    const CanvasBlockState* block = nullptr;
    if (parent != scene_.pages.saved_pages.end()) {
      block = parent->second->model.FindBlock(page_id);
    }
    const std::string name =
        block == nullptr ? std::string("Subsystem") : block->name;
    out.emplace_back(
        page_id, QString::fromUtf8(name.data(), static_cast<int>(name.size())));
  }
  if (scene_.pages.navigation_stack.empty() &&
      scene_.pages.current_page_name != "Model") {
    out.emplace_back(
        scene_.pages.current_page_id,
        QString::fromUtf8(
            scene_.pages.current_page_name.data(),
            static_cast<int>(scene_.pages.current_page_name.size())));
  }
  return out;
}

QString CanvasWidget::BuildBreadcrumb() const {
  QStringList parts;
  for (const auto& seg : BreadcrumbSegments()) {
    parts.push_back(seg.second);
  }
  return parts.join(QStringLiteral("  ›  "));
}

QString CanvasWidget::hierarchy_breadcrumb() const { return BuildBreadcrumb(); }

void CanvasWidget::PushNavHistory() {
  if (scene_.pages.restoring_history) return;
  if (scene_.pages.nav_history_index >= 0 &&
      scene_.pages.nav_history_index + 1 <
          static_cast<int>(scene_.pages.nav_history.size())) {
    scene_.pages.nav_history.erase(
        scene_.pages.nav_history.begin() + scene_.pages.nav_history_index + 1,
        scene_.pages.nav_history.end());
  }
  NavHistoryEntry entry{scene_.pages.navigation_stack,
                        scene_.pages.current_page_id, zoom_, pan_offset_};
  scene_.pages.nav_history.push_back(std::move(entry));
  if (scene_.pages.nav_history.size() > 64) {
    scene_.pages.nav_history.erase(scene_.pages.nav_history.begin());
  }
  scene_.pages.nav_history_index =
      static_cast<int>(scene_.pages.nav_history.size()) - 1;
}

void CanvasWidget::SaveCurrentPage() {
  emit AboutToSavePage();
  FinishPendingEdits();
  if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Settle();
    std::vector<localroute::Id> updated;
    SafePollAsync(std::numeric_limits<std::size_t>::max(), &updated);
  }
  auto snapshot = std::make_unique<PageSnapshot>();
  snapshot->router =
      std::make_unique<localroute::LocalOrthogonalRouter>(ActiveView().Clone());
  snapshot->model = canvas_model_;
  snapshot->mode = static_cast<int>(mode_);
  snapshot->zoom = zoom_;
  snapshot->pan_offset = pan_offset_;
  snapshot->name = scene_.pages.current_page_name;
  snapshot->parent_subsystem_id =
      scene_.pages.navigation_stack.size() < 2
          ? 0
          : scene_.pages
                .navigation_stack[scene_.pages.navigation_stack.size() - 2];
  snapshot->next_block_id = scene_.routing.next_block_id;
  snapshot->next_conn_id = scene_.routing.next_conn_id;
  snapshot->next_annotation_id = scene_.routing.next_annotation_id;
  scene_.pages.saved_pages[scene_.pages.current_page_id] = std::move(snapshot);
}

void CanvasWidget::ActivatePage(const PageSnapshot& snapshot) {
  pending_initial_center_ = false;
  async_timer_.stop();
  async_router_.reset();
  sync_router_.reset();
  ClearTransientInteractionState();
  canvas_model_ = snapshot.model;
  mode_ = static_cast<RouteMode>(snapshot.mode);
  zoom_ = std::clamp(snapshot.zoom, interaction_config_.minimum_zoom,
                     interaction_config_.maximum_zoom);
  pan_offset_ = snapshot.pan_offset;
  scene_.pages.current_page_name = snapshot.name;
  scene_.routing.next_block_id =
      std::max(scene_.routing.next_block_id, snapshot.next_block_id);
  scene_.routing.next_conn_id =
      std::max(scene_.routing.next_conn_id, snapshot.next_conn_id);
  scene_.routing.next_annotation_id =
      std::max(scene_.routing.next_annotation_id, snapshot.next_annotation_id);
  scene_.pages.undo_stack = EnsurePageUndoStack(scene_.pages.current_page_id);
  localroute::LocalOrthogonalRouter router = snapshot.router->Clone();
  // Restore the page setting, not a user toggle: do not clear its undo
  // stack or reroute already valid connections.
  scene_.visual.channel_nudging = router.config().enable_channel_nudging;
  {
    const auto all_nets =
        canvas::core::BuildConnectionNetIds(router.all_conns(), &canvas_model_);
    std::unordered_map<localroute::Id, std::uint64_t> phys_nets;
    for (const auto& nkv : all_nets) {
      const CanvasSignalState* sig = canvas_model_.FindSignal(nkv.first);
      if (sig && sig->type == SignalType::kPhysical) {
        phys_nets.emplace(nkv.first, nkv.second);
      }
    }
    router.SetEquipotentialNetIds(std::move(phys_nets));
  }
  std::vector<localroute::Id> repair;
  for (const auto& ckv : router.all_conns()) {
    const auto rit = router.all_routes().find(ckv.first);
    if (rit == router.all_routes().end() ||
        rit->second.status == localroute::Status::kPending ||
        rit->second.points.size() < 2) {
      repair.push_back(ckv.first);
    }
  }
  if (mode_ == RouteMode::kAsync) {
    for (auto id : repair) router.MarkConnector(id);
    async_router_ =
        std::make_unique<localroute::AsyncLocalRouter>(std::move(router));
    if (!repair.empty()) {
      async_router_->StartDirty();
    }
  } else {
    if (!repair.empty()) router.AutoRouteConnectors(repair);
    sync_router_ =
        std::make_unique<localroute::LocalOrthogonalRouter>(std::move(router));
  }
  ClearAllSelectionSets();
  scene_.routing.route_cache.clear();
  scene_.routing.route_cache_index.clear();
  scene_.routing.connected_pins_by_block.clear();
  scene_.routing.current_block_count =
      static_cast<unsigned>(ActiveView().all_blocks().size());
  scene_.routing.current_conn_count =
      static_cast<unsigned>(ActiveView().all_conns().size());
  RefreshWorldBounds();
  RebuildRouteCache();
  InvalidateMinimapCache(false);
  if (mode_ == RouteMode::kAsync && async_router_->NeedsPoll()) {
    async_router_->Prioritize(WorldViewportRect(), {});
    EnsureAsyncTimerRunning();
  }
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit SelectionChanged();
}

bool CanvasWidget::EnterSubsystem(localroute::Id block_id, bool bypass_mask) {
  FinishPendingEdits();
  const auto block_it = ActiveView().all_blocks().find(block_id);
  const CanvasBlockState* visual = canvas_model_.FindBlock(block_id);
  if (block_it == ActiveView().all_blocks().end() || visual == nullptr ||
      (visual->shape != BlockShape::kSubsystem &&
       visual->shape != BlockShape::kModelReference)) {
    return false;
  }
  if (visual->has_mask && !bypass_mask) {
    // Masked subsystem double-click edits parameter unless Ctrl+U Look Under Mask.
    return false;
  }
  const std::string visual_name = visual->name;

  if (scene_.pages.nav_history.empty()) {
    PushNavHistory();
  }
  SaveCurrentPage();
  const CanvasBlockState* post_visual = canvas_model_.FindBlock(block_id);
  const std::string child_name = (post_visual && !post_visual->name.empty())
                                     ? post_visual->name
                                     : visual_name;
  const auto parent_id = scene_.pages.current_page_id;
  scene_.pages.navigation_stack.push_back(block_id);
  scene_.pages.current_page_id = block_id;
  auto child = scene_.pages.saved_pages.find(block_id);
  if (child != scene_.pages.saved_pages.end()) {
    ActivatePage(*child->second);
  } else {
    PageSnapshot empty;
    empty.router = std::make_unique<localroute::LocalOrthogonalRouter>(
        ActiveView().config());
    empty.mode = static_cast<int>(mode_);
    empty.zoom = 1.0;
    empty.pan_offset = QPointF(width() * 0.5, height() * 0.5);
    empty.name = child_name;
    empty.parent_subsystem_id = parent_id;
    empty.next_block_id = scene_.routing.next_block_id;
    empty.next_conn_id = scene_.routing.next_conn_id;
    empty.next_annotation_id = scene_.routing.next_annotation_id;
    scene_.pages.saved_pages[block_id] =
        std::make_unique<PageSnapshot>(std::move(empty));
    ActivatePage(*scene_.pages.saved_pages[block_id]);
  }
  scene_.pages.exited_subsystem_id = 0;
  PushNavHistory();
  emit BreadcrumbChanged(BuildBreadcrumb());
  return true;
}

bool CanvasWidget::LookUnderMask(localroute::Id block_id) {
  return EnterSubsystem(block_id, /*bypass_mask=*/true);
}

void CanvasPageSnapshot::UpdatePreview(CanvasBlockState* owner) const {
  owner->content_preview.clear();
  owner->content_preview_wires.clear();
  const auto& child_blocks = router->all_blocks();
  if (!child_blocks.empty()) {
    std::vector<localroute::Id> child_ids;
    child_ids.reserve(child_blocks.size());
    for (const auto& entry : child_blocks) child_ids.push_back(entry.first);
    std::sort(child_ids.begin(), child_ids.end());
    localroute::Rect bounds{std::numeric_limits<double>::max(),
                            std::numeric_limits<double>::max(),
                            std::numeric_limits<double>::lowest(),
                            std::numeric_limits<double>::lowest()};
    for (localroute::Id id : child_ids) {
      const localroute::Rect& rect = child_blocks.at(id).rect;
      bounds.l = std::min(bounds.l, rect.l);
      bounds.t = std::min(bounds.t, rect.t);
      bounds.r = std::max(bounds.r, rect.r);
      bounds.b = std::max(bounds.b, rect.b);
    }
    for (const auto& rkv : router->all_routes()) {
      for (const localroute::Point& pt : rkv.second.points) {
        bounds.l = std::min(bounds.l, pt.x);
        bounds.t = std::min(bounds.t, pt.y);
        bounds.r = std::max(bounds.r, pt.x);
        bounds.b = std::max(bounds.b, pt.y);
      }
    }
    const double raw_w = std::max(1.0, bounds.r - bounds.l);
    const double raw_h = std::max(1.0, bounds.b - bounds.t);
    const double pad_x = std::max(16.0, raw_w * 0.08);
    const double pad_y = std::max(16.0, raw_h * 0.08);
    const double padded_w = raw_w + 2.0 * pad_x;
    const double padded_h = raw_h + 2.0 * pad_y;
    const double bw = std::max(padded_w, std::max(200.0, padded_h * 1.35));
    const double bh = std::max(padded_h, std::max(110.0, padded_w * 0.50));
    const double cx = 0.5 * (bounds.l + bounds.r);
    const double cy = 0.5 * (bounds.t + bounds.b);
    const double origin_x = cx - 0.5 * bw;
    const double origin_y = cy - 0.5 * bh;
    for (std::size_t i = 0; i < std::min<std::size_t>(12, child_ids.size());
         ++i) {
      const localroute::Rect& rect = child_blocks.at(child_ids[i]).rect;
      const CanvasBlockState* child_state = model.FindBlock(child_ids[i]);
      owner->content_preview.push_back(
          {(rect.l - origin_x) / bw, (rect.t - origin_y) / bh,
           (rect.r - rect.l) / bw, (rect.b - rect.t) / bh,
           child_state ? child_state->shape : BlockShape::kStandardRect});
    }
    for (const auto& rkv : router->all_routes()) {
      const auto& pts = rkv.second.points;
      for (std::size_t j = 1; j < pts.size(); ++j) {
        owner->content_preview_wires.push_back(
            {{(pts[j - 1].x - origin_x) / bw, (pts[j - 1].y - origin_y) / bh},
             {(pts[j].x - origin_x) / bw, (pts[j].y - origin_y) / bh}});
      }
    }
  }
}

bool CanvasWidget::NavigateToParent() {
  if (scene_.pages.navigation_stack.empty()) return false;
  const localroute::Id parent_page =
      scene_.pages.navigation_stack.size() > 1
          ? scene_.pages
                .navigation_stack[scene_.pages.navigation_stack.size() - 2]
          : 0;
  if (!scene_.pages.saved_pages.count(parent_page)) return false;
  if (scene_.pages.nav_history.empty()) {
    PushNavHistory();
  }
  SaveCurrentPage();
  const localroute::Id exited_page = scene_.pages.navigation_stack.back();
  scene_.pages.navigation_stack.pop_back();
  scene_.pages.current_page_id = parent_page;
  ActivatePage(*scene_.pages.saved_pages.at(parent_page));

  // Sync ContentPreview blocks & internal wires from exited child page.
  const auto child = scene_.pages.saved_pages.find(exited_page);
  if (child != scene_.pages.saved_pages.end()) {
    if (CanvasBlockState* parent_block = canvas_model_.FindBlock(exited_page)) {
      child->second->UpdatePreview(parent_block);
      scene_.pages.content_preview_cache.erase(exited_page);
    }
  }
  if (ActiveView().all_blocks().count(exited_page)) {
    ClearAllSelectionSets();
    interaction_.selection.blocks.insert(exited_page);
    SetReferenceBlock(exited_page);
    interaction_.pointer.focused_block_id = exited_page;
    scene_.pages.exited_subsystem_id = exited_page;
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
  }
  PushNavHistory();
  emit BreadcrumbChanged(BuildBreadcrumb());
  return true;
}

bool CanvasWidget::NavigateToPageIndex(int stack_depth) {
  if (stack_depth < 0 ||
      stack_depth >= static_cast<int>(scene_.pages.navigation_stack.size())) {
    return false;
  }
  while (static_cast<int>(scene_.pages.navigation_stack.size()) > stack_depth) {
    if (!NavigateToParent()) return false;
  }
  return true;
}

bool CanvasWidget::NavigateHistoryBack() {
  return NavigateHistoryTo(scene_.pages.nav_history_index - 1);
}

bool CanvasWidget::NavigateHistoryForward() {
  return NavigateHistoryTo(scene_.pages.nav_history_index + 1);
}

bool CanvasWidget::NavigateHistoryTo(int index) {
  if (index < 0 || index >= static_cast<int>(scene_.pages.nav_history.size()))
    return false;
  const NavHistoryEntry target =
      scene_.pages.nav_history[static_cast<std::size_t>(index)];
  std::vector<localroute::Id> path;
  if (!BuildPagePath(target.page_id, &path) || path != target.stack)
    return false;
  SaveCurrentPage();
  scene_.pages.nav_history_index = index;
  scene_.pages.restoring_history = true;
  scene_.pages.navigation_stack = std::move(path);
  scene_.pages.current_page_id = target.page_id;
  ActivatePage(*scene_.pages.saved_pages.at(scene_.pages.current_page_id));
  zoom_ = target.zoom;
  pan_offset_ = target.pan_offset;
  scene_.pages.restoring_history = false;
  UpdateViewportPriority();
  SyncActionBarOverlay();
  emit BreadcrumbChanged(BuildBreadcrumb());
  emit StatusChanged();
  update();
  return true;
}

bool CanvasWidget::CopySubsystemTo(localroute::Id id, CanvasWidget* target,
                                   QString* name) const {
  if (!target || target == this || !name) return false;
  CanvasModel model;
  auto router = CloneSubsystemPage(id, &model, name);
  if (!router) return false;
  // Prepare the entire subtree before replacing any part of the target.
  // Independent documents inherit neither the source path nor its history.
  decltype(scene_.pages.saved_pages) descendants;
  for (const auto& entry : scene_.pages.saved_pages) {
    std::vector<localroute::Id> path;
    if (entry.first == id || !BuildPagePath(entry.first, &path) ||
        std::find(path.begin(), path.end(), id) == path.end())
      continue;
    const auto& src = *entry.second;
    auto snap = std::make_unique<PageSnapshot>();
    snap->router = std::make_unique<localroute::LocalOrthogonalRouter>(
        src.router->Clone());
    snap->model = src.model;
    snap->mode = src.mode;
    snap->name = src.name;
    snap->zoom = src.zoom;
    snap->pan_offset = src.pan_offset;
    snap->parent_subsystem_id =
        src.parent_subsystem_id == id ? 0 : src.parent_subsystem_id;
    canvas::core::PageIdCounters ids;
    if (!snap->model.RecoverPageIds(*snap->router, &ids, nullptr)) return false;
    snap->next_block_id = std::max(src.next_block_id, ids.block);
    snap->next_conn_id = std::max(src.next_conn_id, ids.connection);
    snap->next_annotation_id = std::max(src.next_annotation_id, ids.annotation);
    descendants[entry.first] = std::move(snap);
  }
  if (!target->InstallExternalPage(std::move(*router), std::move(model),
                                   *name)) {
    return false;
  }
  target->scene_.pages.saved_pages = std::move(descendants);
  target->sample_time_filter_ = sample_time_filter_;
  target->scene_.routing.next_block_id = std::max(
      target->scene_.routing.next_block_id, scene_.routing.next_block_id);
  target->scene_.routing.next_conn_id = std::max(
      target->scene_.routing.next_conn_id, scene_.routing.next_conn_id);
  target->scene_.routing.next_annotation_id =
      std::max(target->scene_.routing.next_annotation_id,
               scene_.routing.next_annotation_id);
  target->scene_.routing.next_healing_id = std::max(
      target->scene_.routing.next_healing_id, scene_.routing.next_healing_id);
  emit target->HierarchyChanged();
  return true;
}

std::unique_ptr<localroute::LocalOrthogonalRouter>
CanvasWidget::CloneSubsystemPage(localroute::Id block_id,
                                 CanvasModel* out_model,
                                 QString* out_name) const {
  const CanvasBlockState* vis = canvas_model_.FindBlock(block_id);
  if (!vis || (vis->shape != BlockShape::kSubsystem &&
               vis->shape != BlockShape::kModelReference)) {
    return nullptr;
  }
  if (out_name) {
    *out_name = QString::fromUtf8(vis->name.c_str());
  }
  const auto it = scene_.pages.saved_pages.find(block_id);
  if (it != scene_.pages.saved_pages.end() && it->second->router) {
    if (out_model) *out_model = it->second->model;
    return std::make_unique<localroute::LocalOrthogonalRouter>(
        it->second->router->Clone());
  }
  if (out_model) out_model->Clear();
  return std::make_unique<localroute::LocalOrthogonalRouter>(
      ActiveView().config());
}

bool CanvasWidget::InstallExternalPage(localroute::LocalOrthogonalRouter router,
                                       CanvasModel model,
                                       const QString& page_name) {
  canvas::core::PageIdCounters next;
  std::string error;
  if (!model.RecoverPageIds(router, &next, &error)) {
    emit StatusMessageRequested(QString::fromStdString(error));
    return false;
  }
  ResetCanvasStateForLoad();
  canvas_model_ = std::move(model);
  scene_.pages.current_page_name = page_name.toUtf8().toStdString();
  scene_.routing.next_block_id = next.block;
  scene_.routing.next_conn_id = next.connection;
  scene_.routing.next_annotation_id = next.annotation;
  scene_.routing.next_healing_id = next.healing;
  scene_.visual.channel_nudging = router.config().enable_channel_nudging;
  InstallInitialRouter(std::move(router), /*preserve_existing_routes=*/true);
  emit BreadcrumbChanged(BuildBreadcrumb());
  return true;
}
