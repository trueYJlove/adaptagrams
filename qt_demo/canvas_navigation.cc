#include <QStringList>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "canvas_widget.h"

using namespace canvas_geometry;

void CanvasWidget::FitAll() {
  RefreshWorldBounds();
  const double bw = std::max(1.0, world_bounds_.r - world_bounds_.l);
  const double bh = std::max(1.0, world_bounds_.b - world_bounds_.t);
  const double pad = std::max(
      interaction_config_.fit_padding_min_px,
      std::min(width(), height()) * interaction_config_.fit_padding_fraction);
  const double vw = std::max(1.0, static_cast<double>(width()) - 2.0 * pad);
  const double vh = std::max(1.0, static_cast<double>(height()) - 2.0 * pad);
  zoom_ = std::clamp(std::min(vw / bw, vh / bh),
                     interaction_config_.minimum_zoom,
                     interaction_config_.maximum_zoom);
  const double cx = (world_bounds_.l + world_bounds_.r) * 0.5;
  const double cy = (world_bounds_.t + world_bounds_.b) * 0.5;
  pan_offset_ =
      QPointF(width() * 0.5 - cx * zoom_, height() * 0.5 - cy * zoom_);
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

void CanvasWidget::ZoomToBlock(localroute::Id block_id) {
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
  zoom_ = std::clamp(std::min(vw / (bw * 2.2), vh / (bh * 2.2)),
                     interaction_config_.minimum_zoom,
                     interaction_config_.maximum_zoom);
  const double cx = (r.l + r.r) * 0.5;
  const double cy = (r.t + r.b) * 0.5;
  pan_offset_ =
      QPointF(width() * 0.5 - cx * zoom_, height() * 0.5 - cy * zoom_);
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

void CanvasWidget::FitSelection() {
  if (selected_blocks_.empty() && highlighted_conns_.empty() &&
      selected_area_id_ == 0) {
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
    found = true;
    bounds.l = std::min(bounds.l, x);
    bounds.t = std::min(bounds.t, y);
    bounds.r = std::max(bounds.r, x);
    bounds.b = std::max(bounds.b, y);
  };
  for (localroute::Id id : selected_blocks_) {
    const auto it = blocks.find(id);
    if (it == blocks.end()) continue;
    expand_point(it->second.rect.l, it->second.rect.t);
    expand_point(it->second.rect.r, it->second.rect.b);
  }
  for (localroute::Id cid : highlighted_conns_) {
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
  if (selected_area_id_ != 0) {
    for (const CanvasAnnotation& ann : canvas_model_.annotations()) {
      if (ann.id == selected_area_id_) {
        expand_point(ann.rect.l, ann.rect.t);
        expand_point(ann.rect.r, ann.rect.b);
        break;
      }
    }
  }
  if (!found) {
    FitAll();
    return;
  }
  const double pad = std::max(
      interaction_config_.fit_padding_min_px,
      std::min(width(), height()) * interaction_config_.fit_padding_fraction);
  const double bw = std::max(1.0, bounds.r - bounds.l);
  const double bh = std::max(1.0, bounds.b - bounds.t);
  const double vw = std::max(1.0, static_cast<double>(width()) - 2.0 * pad);
  const double vh = std::max(1.0, static_cast<double>(height()) - 2.0 * pad);
  zoom_ = std::clamp(std::min(vw / bw, vh / bh),
                     interaction_config_.minimum_zoom,
                     interaction_config_.maximum_zoom);
  const QPointF center((bounds.l + bounds.r) * 0.5,
                       (bounds.t + bounds.b) * 0.5);
  pan_offset_ = QPointF(width() * 0.5 - center.x() * zoom_,
                        height() * 0.5 - center.y() * zoom_);
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

void CanvasWidget::ResetLocalView() {
  zoom_ = std::clamp(1.0, interaction_config_.minimum_zoom,
                     interaction_config_.maximum_zoom);
  const auto& view = ActiveView();
  const auto& blocks = view.all_blocks();
  bool has_sel = false;
  double min_x = std::numeric_limits<double>::max();
  double min_y = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double max_y = std::numeric_limits<double>::lowest();
  for (localroute::Id bid : selected_blocks_) {
    const auto it = blocks.find(bid);
    if (it == blocks.end()) continue;
    has_sel = true;
    min_x = std::min(min_x, it->second.rect.l);
    min_y = std::min(min_y, it->second.rect.t);
    max_x = std::max(max_x, it->second.rect.r);
    max_y = std::max(max_y, it->second.rect.b);
  }
  if (has_sel) {
    const double cx = (min_x + max_x) * 0.5;
    const double cy = (min_y + max_y) * 0.5;
    pan_offset_ =
        QPointF(width() * 0.5 - cx * zoom_, height() * 0.5 - cy * zoom_);
  } else if (!blocks.empty()) {
    RefreshWorldBounds();
    const double cx = (world_bounds_.l + world_bounds_.r) * 0.5;
    const double cy = (world_bounds_.t + world_bounds_.b) * 0.5;
    pan_offset_ =
        QPointF(width() * 0.5 - cx * zoom_, height() * 0.5 - cy * zoom_);
  } else {
    pan_offset_ = QPointF(width() * 0.5, height() * 0.5);
  }
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

void CanvasWidget::SetZoom100Percent() {
  const QPointF center(width() * 0.5, height() * 0.5);
  const QPointF world_center = ScreenToWorld(center);
  zoom_ = std::clamp(1.0, interaction_config_.minimum_zoom,
                     interaction_config_.maximum_zoom);
  pan_offset_ = QPointF(center.x() - world_center.x() * zoom_,
                        center.y() - world_center.y() * zoom_);
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

localroute::Rect CanvasWidget::WorldViewportRect() const {
  const QPointF tl = ScreenToWorld(QPointF(0, 0));
  const QPointF br = ScreenToWorld(QPointF(width(), height()));
  return {std::min(tl.x(), br.x()), std::min(tl.y(), br.y()),
          std::max(tl.x(), br.x()), std::max(tl.y(), br.y())};
}

QPointF CanvasWidget::ScreenToWorld(const QPointF& p) const {
  return {(p.x() - pan_offset_.x()) / zoom_, (p.y() - pan_offset_.y()) / zoom_};
}

QPointF CanvasWidget::WorldToScreen(const QPointF& p) const {
  return {p.x() * zoom_ + pan_offset_.x(), p.y() * zoom_ + pan_offset_.y()};
}

void CanvasWidget::ZoomAt(const QPointF& screen_anchor, double factor) {
  if (!std::isfinite(factor) || factor <= 0.0) return;
  const QPointF world_anchor = ScreenToWorld(screen_anchor);
  zoom_ = std::clamp(zoom_ * factor, interaction_config_.minimum_zoom,
                     interaction_config_.maximum_zoom);
  pan_offset_ = QPointF(screen_anchor.x() - world_anchor.x() * zoom_,
                        screen_anchor.y() - world_anchor.y() * zoom_);
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

void CanvasWidget::ZoomByKeyboard(double factor) {
  QPointF anchor(width() * 0.5, height() * 0.5);
  if (!selected_blocks_.empty()) {
    const auto& blocks = ActiveView().all_blocks();
    localroute::Rect bounds{};
    bool initialized = false;
    for (localroute::Id id : selected_blocks_) {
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
  pan_offset_ += screen_delta;
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

bool CanvasWidget::ContentsExceedViewport() const {
  if (ActiveView().all_blocks().empty()) return false;
  const localroute::Rect viewport = WorldViewportRect();
  return world_bounds_.l < viewport.l || world_bounds_.t < viewport.t ||
         world_bounds_.r > viewport.r || world_bounds_.b > viewport.b;
}

QRectF CanvasWidget::MinimapRect() const {
  const double max_w = std::max(40.0, static_cast<double>(width()) - 24.0);
  const double max_h = std::max(40.0, static_cast<double>(height()) - 24.0);
  const double w = std::min(interaction_config_.minimap_width_px, max_w);
  const double h = std::min(interaction_config_.minimap_height_px, max_h);
  const double bottom_reserve =
      (hints_panel_ && hints_panel_->isVisible()) ? hints_panel_->height() + 20.0
                                                  : 16.0;
  const double x = std::max(8.0, static_cast<double>(width()) - w - 16.0);
  const double y = std::max(8.0, static_cast<double>(height()) - h - bottom_reserve);
  return QRectF(x, y, w, h);
}

void CanvasWidget::PanViewportCenterTo(const QPointF& world_point) {
  pan_offset_ = QPointF(width() * 0.5 - world_point.x() * zoom_,
                        height() * 0.5 - world_point.y() * zoom_);
  UpdateViewportPriority();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}

std::vector<std::pair<localroute::Id, QString>>
CanvasWidget::BreadcrumbSegments() const {
  std::vector<std::pair<localroute::Id, QString>> out;
  out.emplace_back(0, QStringLiteral("Model"));
  for (std::size_t i = 0; i < navigation_stack_.size(); ++i) {
    const localroute::Id page_id = navigation_stack_[i];
    const localroute::Id parent_page = i == 0 ? 0 : navigation_stack_[i - 1];
    const auto parent = saved_pages_.find(parent_page);
    const CanvasBlockState* block = nullptr;
    if (parent != saved_pages_.end()) {
      block = parent->second->model.FindBlock(page_id);
    }
    const std::string name =
        block == nullptr ? std::string("Subsystem") : block->name;
    out.emplace_back(
        page_id, QString::fromUtf8(name.data(), static_cast<int>(name.size())));
  }
  if (navigation_stack_.empty() && current_page_name_ != "Model") {
    out.emplace_back(current_page_id_,
                     QString::fromUtf8(current_page_name_.data(),
                                       static_cast<int>(current_page_name_.size())));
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
  if (restoring_history_) return;
  if (nav_history_index_ >= 0 &&
      nav_history_index_ + 1 < static_cast<int>(nav_history_.size())) {
    nav_history_.erase(nav_history_.begin() + nav_history_index_ + 1,
                       nav_history_.end());
  }
  NavHistoryEntry entry{navigation_stack_, current_page_id_, zoom_, pan_offset_};
  nav_history_.push_back(std::move(entry));
  if (nav_history_.size() > 64) {
    nav_history_.erase(nav_history_.begin());
  }
  nav_history_index_ = static_cast<int>(nav_history_.size()) - 1;
}

void CanvasWidget::SaveCurrentPage() {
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
  snapshot->name = current_page_name_;
  snapshot->parent_subsystem_id =
      navigation_stack_.empty() ? 0 : navigation_stack_.back();
  snapshot->next_block_id = next_block_id_;
  snapshot->next_conn_id = next_conn_id_;
  snapshot->next_annotation_id = next_annotation_id_;
  saved_pages_[current_page_id_] = std::move(snapshot);
}

void CanvasWidget::ActivatePage(const PageSnapshot& snapshot) {
  async_timer_.stop();
  async_router_.reset();
  sync_router_.reset();
  ClearTransientInteractionState();
  canvas_model_ = snapshot.model;
  mode_ = static_cast<RouteMode>(snapshot.mode);
  zoom_ = snapshot.zoom;
  pan_offset_ = snapshot.pan_offset;
  current_page_name_ = snapshot.name;
  next_block_id_ = std::max(next_block_id_, snapshot.next_block_id);
  next_conn_id_ = std::max(next_conn_id_, snapshot.next_conn_id);
  next_annotation_id_ =
      std::max(next_annotation_id_, snapshot.next_annotation_id);
  undo_stack_ = EnsurePageUndoStack(current_page_id_);
  localroute::LocalOrthogonalRouter router = snapshot.router->Clone();
  if (mode_ == RouteMode::kAsync) {
    async_router_ =
        std::make_unique<localroute::AsyncLocalRouter>(std::move(router));
    async_router_->StartAll();
  } else {
    sync_router_ =
        std::make_unique<localroute::LocalOrthogonalRouter>(std::move(router));
  }
  selected_blocks_.clear();
  highlighted_conns_.clear();
  route_cache_.clear();
  route_cache_index_.clear();
  connected_pins_by_block_.clear();
  current_block_count_ =
      static_cast<unsigned>(ActiveView().all_blocks().size());
  current_conn_count_ = static_cast<unsigned>(ActiveView().all_conns().size());
  RefreshWorldBounds();
  RebuildRouteCache();
  if (mode_ == RouteMode::kAsync) {
    async_router_->Prioritize(WorldViewportRect(), {});
    EnsureAsyncTimerRunning();
  }
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
  emit SelectionChanged();
}

bool CanvasWidget::EnterSubsystem(localroute::Id block_id, bool bypass_mask) {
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

  auto& pages = canvas_model_.hierarchy();
  auto page = std::find_if(pages.begin(), pages.end(),
                           [block_id](const HierarchyPage& item) {
                             return item.parent_subsystem_id == block_id;
                           });
  if (page == pages.end()) {
    HierarchyPage child_page;
    child_page.name = visual->name;
    child_page.parent_subsystem_id = block_id;
    pages.push_back(std::move(child_page));
  }

  if (nav_history_.empty()) {
    PushNavHistory();
  }
  SaveCurrentPage();
  navigation_stack_.push_back(block_id);
  current_page_id_ = block_id;
  auto child = saved_pages_.find(block_id);
  if (child != saved_pages_.end()) {
    ActivatePage(*child->second);
  } else {
    PageSnapshot empty;
    empty.router = std::make_unique<localroute::LocalOrthogonalRouter>(
        ActiveView().config());
    empty.mode = static_cast<int>(mode_);
    empty.zoom = 1.0;
    empty.pan_offset = QPointF(width() * 0.5, height() * 0.5);
    empty.name = visual->name;
    empty.parent_subsystem_id = block_id;
    empty.next_block_id = next_block_id_;
    empty.next_conn_id = next_conn_id_;
    empty.next_annotation_id = next_annotation_id_;
    saved_pages_[block_id] = std::make_unique<PageSnapshot>(std::move(empty));
    ActivatePage(*saved_pages_[block_id]);
  }
  exited_subsystem_id_ = 0;
  PushNavHistory();
  emit BreadcrumbChanged(BuildBreadcrumb());
  return true;
}

bool CanvasWidget::LookUnderMask(localroute::Id block_id) {
  return EnterSubsystem(block_id, /*bypass_mask=*/true);
}

bool CanvasWidget::NavigateToParent() {
  if (navigation_stack_.empty()) return false;
  const localroute::Id parent_page =
      navigation_stack_.size() > 1
          ? navigation_stack_[navigation_stack_.size() - 2]
          : 0;
  const auto parent = saved_pages_.find(parent_page);
  if (parent == saved_pages_.end()) return false;
  if (nav_history_.empty()) {
    PushNavHistory();
  }
  SaveCurrentPage();
  const localroute::Id exited_page = navigation_stack_.back();
  navigation_stack_.pop_back();
  current_page_id_ = parent_page;
  ActivatePage(*parent->second);

  // Sync ContentPreview blocks & internal wires from exited child page.
  const auto child = saved_pages_.find(exited_page);
  if (child != saved_pages_.end()) {
    if (CanvasBlockState* parent_block = canvas_model_.FindBlock(exited_page)) {
      parent_block->content_preview.clear();
      parent_block->content_preview_wires.clear();
      const auto& child_blocks = child->second->router->all_blocks();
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
        const double bw = std::max(1.0, bounds.r - bounds.l);
        const double bh = std::max(1.0, bounds.b - bounds.t);
        for (std::size_t i = 0; i < std::min<std::size_t>(12, child_ids.size());
             ++i) {
          const localroute::Rect& rect = child_blocks.at(child_ids[i]).rect;
          const CanvasBlockState* child_state =
              child->second->model.FindBlock(child_ids[i]);
          parent_block->content_preview.push_back(
              {(rect.l - bounds.l) / bw, (rect.t - bounds.t) / bh,
               (rect.r - rect.l) / bw, (rect.b - rect.t) / bh,
               child_state ? child_state->shape : BlockShape::kStandardRect});
        }
        for (const auto& rkv : child->second->router->all_routes()) {
          const auto& pts = rkv.second.points;
          for (std::size_t j = 1; j < pts.size(); ++j) {
            parent_block->content_preview_wires.push_back(
                {{(pts[j - 1].x - bounds.l) / bw,
                  (pts[j - 1].y - bounds.t) / bh},
                 {(pts[j].x - bounds.l) / bw, (pts[j].y - bounds.t) / bh}});
          }
        }
      }
      content_preview_cache_.erase(exited_page);
    }
  }
  if (ActiveView().all_blocks().count(exited_page)) {
    selected_blocks_.clear();
    selected_blocks_.insert(exited_page);
    reference_block_id_ = exited_page;
    focused_block_id_ = exited_page;
    exited_subsystem_id_ = exited_page;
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
      stack_depth >= static_cast<int>(navigation_stack_.size())) {
    return false;
  }
  while (static_cast<int>(navigation_stack_.size()) > stack_depth) {
    if (!NavigateToParent()) return false;
  }
  return true;
}

bool CanvasWidget::NavigateHistoryBack() {
  if (nav_history_index_ <= 0) return false;
  const int target_index = nav_history_index_ - 1;
  const NavHistoryEntry target =
      nav_history_[static_cast<std::size_t>(target_index)];
  if (target.page_id != current_page_id_ &&
      saved_pages_.find(target.page_id) == saved_pages_.end()) {
    return false;
  }
  SaveCurrentPage();
  const auto page_it = saved_pages_.find(target.page_id);
  if (page_it == saved_pages_.end()) return false;
  nav_history_index_ = target_index;
  restoring_history_ = true;
  navigation_stack_ = target.stack;
  current_page_id_ = target.page_id;
  ActivatePage(*page_it->second);
  zoom_ = target.zoom;
  pan_offset_ = target.pan_offset;
  restoring_history_ = false;
  UpdateViewportPriority();
  SyncActionBarOverlay();
  emit BreadcrumbChanged(BuildBreadcrumb());
  emit StatusChanged();
  update();
  return true;
}

bool CanvasWidget::NavigateHistoryForward() {
  if (nav_history_index_ + 1 >= static_cast<int>(nav_history_.size())) {
    return false;
  }
  const int target_index = nav_history_index_ + 1;
  const NavHistoryEntry target =
      nav_history_[static_cast<std::size_t>(target_index)];
  if (target.page_id != current_page_id_ &&
      saved_pages_.find(target.page_id) == saved_pages_.end()) {
    return false;
  }
  SaveCurrentPage();
  const auto page_it = saved_pages_.find(target.page_id);
  if (page_it == saved_pages_.end()) return false;
  nav_history_index_ = target_index;
  restoring_history_ = true;
  navigation_stack_ = target.stack;
  current_page_id_ = target.page_id;
  ActivatePage(*page_it->second);
  zoom_ = target.zoom;
  pan_offset_ = target.pan_offset;
  restoring_history_ = false;
  UpdateViewportPriority();
  SyncActionBarOverlay();
  emit BreadcrumbChanged(BuildBreadcrumb());
  emit StatusChanged();
  update();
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
  const auto it = saved_pages_.find(block_id);
  if (it != saved_pages_.end() && it->second->router) {
    if (out_model) *out_model = it->second->model;
    return std::make_unique<localroute::LocalOrthogonalRouter>(
        it->second->router->Clone());
  }
  if (out_model) out_model->Clear();
  return std::make_unique<localroute::LocalOrthogonalRouter>(
      ActiveView().config());
}

void CanvasWidget::InstallExternalPage(localroute::LocalOrthogonalRouter router,
                                       CanvasModel model,
                                       const QString& page_name) {
  ResetCanvasStateForLoad();
  canvas_model_ = std::move(model);
  current_page_name_ = page_name.toUtf8().toStdString();
  for (const auto& kv : router.all_blocks()) {
    next_block_id_ = std::max(next_block_id_, kv.first + 1);
  }
  for (const auto& kv : router.all_conns()) {
    next_conn_id_ = std::max(next_conn_id_, kv.first + 1);
  }
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    next_conn_id_ = std::max(next_conn_id_, d.id + 1);
  }
  for (const CanvasAnnotation& ann : canvas_model_.annotations()) {
    next_annotation_id_ = std::max(next_annotation_id_, ann.id + 1);
  }
  for (const HealingPair& hp : canvas_model_.healing_pairs()) {
    next_healing_id_ = std::max(next_healing_id_, hp.id + 1);
  }
  InstallInitialRouter(std::move(router));
  emit BreadcrumbChanged(BuildBreadcrumb());
}

void CanvasWidget::FocusNextBlock(Qt::Key direction) {
  const auto& blocks = ActiveView().all_blocks();
  if (blocks.empty()) {
    focused_block_id_ = 0;
    return;
  }
  auto current = blocks.find(focused_block_id_);
  if (current == blocks.end()) {
    focused_block_id_ = blocks.begin()->first;
    update();
    return;
  }
  const QPointF origin((current->second.rect.l + current->second.rect.r) * 0.5,
                       (current->second.rect.t + current->second.rect.b) * 0.5);
  QPointF axis(0.0, 0.0);
  if (direction == Qt::Key_Left) axis = {-1.0, 0.0};
  else if (direction == Qt::Key_Right) axis = {1.0, 0.0};
  else if (direction == Qt::Key_Up) axis = {0.0, -1.0};
  else axis = {0.0, 1.0};

  double best_score = std::numeric_limits<double>::max();
  localroute::Id best_id = focused_block_id_;
  for (const auto& entry : blocks) {
    if (entry.first == focused_block_id_) continue;
    const QPointF center((entry.second.rect.l + entry.second.rect.r) * 0.5,
                         (entry.second.rect.t + entry.second.rect.b) * 0.5);
    const QPointF delta = center - origin;
    const double primary = delta.x() * axis.x() + delta.y() * axis.y();
    if (primary <= 0.0) continue;
    const double cross = std::abs(delta.x() * axis.y() - delta.y() * axis.x());
    const double score = primary + 2.0 * cross;
    if (score < best_score) {
      best_score = score;
      best_id = entry.first;
    }
  }
  focused_block_id_ = best_id;
  update();
}

void CanvasWidget::FocusFarthestBlock(Qt::Key direction) {
  const auto& blocks = ActiveView().all_blocks();
  if (blocks.empty()) {
    focused_block_id_ = 0;
    return;
  }
  localroute::Id best_id = focused_block_id_ != 0 ? focused_block_id_
                                                  : blocks.begin()->first;
  double best_coord = 0.0;
  bool has_best = false;
  for (const auto& entry : blocks) {
    const double cx = (entry.second.rect.l + entry.second.rect.r) * 0.5;
    const double cy = (entry.second.rect.t + entry.second.rect.b) * 0.5;
    double score = 0.0;
    if (direction == Qt::Key_Left) score = -cx;
    else if (direction == Qt::Key_Right) score = cx;
    else if (direction == Qt::Key_Up) score = -cy;
    else score = cy;
    if (!has_best || score > best_coord) {
      has_best = true;
      best_coord = score;
      best_id = entry.first;
    }
  }
  focused_block_id_ = best_id;
  update();
}

void CanvasWidget::FocusTopLeftBlock() {
  const auto& blocks = ActiveView().all_blocks();
  if (blocks.empty()) {
    focused_block_id_ = 0;
    return;
  }
  localroute::Id best_id = 0;
  double best_y = std::numeric_limits<double>::max();
  double best_x = std::numeric_limits<double>::max();
  for (const auto& entry : blocks) {
    const double x = entry.second.rect.l;
    const double y = entry.second.rect.t;
    if (best_id == 0 || y < best_y - 1e-6 ||
        (std::abs(y - best_y) <= 1e-6 && x < best_x)) {
      best_id = entry.first;
      best_y = y;
      best_x = x;
    }
  }
  focused_block_id_ = best_id;
  update();
}

void CanvasWidget::ToggleFocusedBlockSelection() {
  const localroute::Id id =
      focused_block_id_ != 0 ? focused_block_id_ : hover_block_id_;
  if (id == 0 || !ActiveView().all_blocks().count(id)) return;
  if (selected_blocks_.count(id)) {
    selected_blocks_.erase(id);
    if (reference_block_id_ == id) {
      reference_block_id_ =
          selected_blocks_.empty() ? 0 : *selected_blocks_.begin();
    }
  } else {
    selected_blocks_.insert(id);
    reference_block_id_ = id;
    highlighted_conns_.clear();
  }
  SyncActionBarOverlay();
  update();
  emit SelectionChanged();
}

void CanvasWidget::MoveSelectionBy(double dx, double dy) {
  const auto& blocks = ActiveView().all_blocks();
  drag_initial_rects_.clear();
  for (localroute::Id id : selected_blocks_) {
    const auto it = blocks.find(id);
    if (it != blocks.end()) {
      drag_initial_rects_.emplace(id, it->second.rect);
    }
  }
  if (drag_initial_rects_.empty()) return;
  SetHintsMode(HintsMode::kKeyboardMovement);
  CaptureInternalDragRoutes();
  EditPayload command;
  command.kind = EditPayload::Kind::kMoveBlocks;
  command.mergeable_nudge = true;
  command.before_rects.reserve(drag_initial_rects_.size());
  command.after_rects.reserve(drag_initial_rects_.size());
  for (const auto& entry : drag_initial_rects_) {
    const localroute::Rect& r = entry.second;
    command.before_rects.push_back(entry);
    command.after_rects.emplace_back(
        entry.first, localroute::Rect{r.l + dx, r.t + dy, r.r + dx, r.b + dy});
  }
  command.before_routes = drag_initial_routes_;
  const std::vector<localroute::Id> boundary = BoundaryDragConnectors();
  QElapsedTimer timer;
  timer.start();
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->MoveBlocksBatch(command.after_rects);
    const std::vector<localroute::Id> changed =
        sync_router_->RerouteConnectors(boundary, true);
    std::vector<localroute::Id> restored;
    RestoreInternalDragRoutes(dx, dy, &restored);
    std::vector<localroute::Id> all_changed = changed;
    all_changed.insert(all_changed.end(), restored.begin(), restored.end());
    UpdateRouteCacheForIds(all_changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Move(command.after_rects, boundary);
    std::vector<localroute::Id> restored;
    RestoreInternalDragRoutes(dx, dy, &restored);
    async_router_->Settle();
    SafePollAsync(128, &restored);
    UpdateRouteCacheForIds(restored);
    for (const auto& entry : command.after_rects) {
      UpdateRouteBoundsFromBlock(entry.first);
    }
    EnsureAsyncTimerRunning();
  }
  SyncAttachedDanglingSignals();
  for (const auto& route : command.before_routes) {
    const auto it = ActiveView().all_routes().find(route.first);
    if (it != ActiveView().all_routes().end()) {
      command.after_routes.emplace_back(route.first, it->second);
    }
  }
  drag_initial_rects_.clear();
  drag_initial_routes_.clear();
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  PushEditPayload(std::move(command), QStringLiteral("Nudge Blocks"));
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

std::vector<HierarchyTreeNode> CanvasWidget::BuildHierarchyTreeNodes() const {
  std::vector<HierarchyTreeNode> out;
  out.push_back({0, 0, 0, QStringLiteral("Model"), true});
  if (!sync_router_ && !async_router_) {
    return out;
  }

  std::unordered_set<localroute::Id> visited_pages;
  std::function<void(localroute::Id)> walk_page = [&](localroute::Id page_id) {
    if (!visited_pages.insert(page_id).second) return;
    const auto* model_ptr = &canvas_model_;
    const auto* router_ptr = &ActiveView();
    if (page_id != current_page_id_) {
      const auto it = saved_pages_.find(page_id);
      if (it == saved_pages_.end() || !it->second || !it->second->router) {
        return;
      }
      model_ptr = &it->second->model;
      router_ptr = it->second->router.get();
    }
    std::vector<std::pair<localroute::Id, QString>> children;
    for (const auto& kv : router_ptr->all_blocks()) {
      const CanvasBlockState* vis = model_ptr->FindBlock(kv.first);
      if (!vis) continue;
      if (vis->shape == BlockShape::kSubsystem ||
          vis->shape == BlockShape::kModelReference) {
        children.emplace_back(
            kv.first,
            QString::fromUtf8(vis->name.data(), static_cast<int>(vis->name.size())));
      }
    }
    std::sort(children.begin(), children.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    for (const auto& ch : children) {
      out.push_back({ch.first, page_id, ch.first, ch.second, false});
      if (ch.first == current_page_id_ || saved_pages_.count(ch.first)) {
        walk_page(ch.first);
      }
    }
  };
  walk_page(0);
  return out;
}

bool CanvasWidget::NavigateToHierarchyTarget(localroute::Id block_id,
                                             localroute::Id parent_page_id) {
  if (block_id == 0 && parent_page_id == 0) {
    NavigateToPageIndex(0);
    return true;
  }
  if (parent_page_id == current_page_id_ &&
      ActiveView().all_blocks().count(block_id)) {
    return EnterSubsystem(block_id);
  }
  if (block_id == current_page_id_) {
    return true;
  }
  if (saved_pages_.count(parent_page_id)) {
    SaveCurrentPage();
    std::vector<localroute::Id> new_stack;
    localroute::Id cursor = parent_page_id;
    while (cursor != 0 && saved_pages_.count(cursor)) {
      new_stack.push_back(cursor);
      cursor = saved_pages_[cursor]->parent_subsystem_id;
    }
    std::reverse(new_stack.begin(), new_stack.end());
    navigation_stack_ = std::move(new_stack);
    current_page_id_ = parent_page_id;
    ActivatePage(*saved_pages_[parent_page_id]);
    emit BreadcrumbChanged(BuildBreadcrumb());
    if (ActiveView().all_blocks().count(block_id)) {
      return EnterSubsystem(block_id);
    }
    return true;
  }
  return false;
}

bool CanvasWidget::SaveProjectFile(const QString& path, std::string* error) {
  SaveCurrentPage();
  canvas::core::SerializedProject project;
  project.active_page_id = current_page_id_;
  project.navigation_stack = navigation_stack_;
  project.model_viewmarks = viewmarks_;

  std::vector<localroute::Id> ids;
  ids.reserve(saved_pages_.size());
  for (const auto& kv : saved_pages_) {
    ids.push_back(kv.first);
  }
  std::sort(ids.begin(), ids.end());
  for (localroute::Id pid : ids) {
    const auto& snap = saved_pages_.at(pid);
    if (!snap || !snap->router) continue;
    canvas::core::SerializedPage sp;
    sp.page_id = pid;
    sp.name = snap->name;
    sp.zoom = snap->zoom;
    sp.pan_x = snap->pan_offset.x();
    sp.pan_y = snap->pan_offset.y();
    sp.model = snap->model;
    for (const auto& bkv : snap->router->all_blocks()) {
      sp.blocks.push_back(bkv.second);
    }
    std::sort(sp.blocks.begin(), sp.blocks.end(),
              [](const auto& a, const auto& b) { return a.id < b.id; });
    for (const auto& ckv : snap->router->all_conns()) {
      sp.conns.push_back(ckv.second);
    }
    std::sort(sp.conns.begin(), sp.conns.end(),
              [](const auto& a, const auto& b) { return a.id < b.id; });
    for (const auto& rkv : snap->router->all_routes()) {
      sp.routes.push_back(rkv);
    }
    project.pages.push_back(std::move(sp));
  }
  const bool ok = canvas::core::ModelSerializer::SaveToFile(path, project, error);
  if (ok && undo_stack_) {
    undo_stack_->setClean();
    emit StatusChanged();
  }
  return ok;
}

bool CanvasWidget::LoadProjectFile(const QString& path, std::string* error) {
  canvas::core::SerializedProject project;
  if (!canvas::core::ModelSerializer::LoadFromFile(path, &project, error)) {
    return false;
  }
  if (project.pages.empty()) {
    if (error) *error = "empty project";
    return false;
  }

  localroute::Id max_bid = 1;
  localroute::Id max_cid = 1;
  localroute::Id max_aid = 1;
  std::unordered_map<localroute::Id, std::unique_ptr<PageSnapshot>> loaded;
  for (const auto& sp : project.pages) {
    auto snap = std::make_unique<PageSnapshot>();
    snap->router = std::make_unique<localroute::LocalOrthogonalRouter>(
        ActiveView().config());
    snap->model = sp.model;
    snap->mode = static_cast<int>(mode_);
    snap->zoom = sp.zoom;
    snap->pan_offset = QPointF(sp.pan_x, sp.pan_y);
    snap->name = sp.name;
    for (const auto& b : sp.blocks) {
      snap->router->AddBlock(b);
      max_bid = std::max(max_bid, b.id + 1);
    }
    for (const auto& c : sp.conns) {
      snap->router->AddConnector(c);
      max_cid = std::max(max_cid, c.id + 1);
    }
    for (const auto& rkv : sp.routes) {
      snap->router->RestoreRoute(rkv.first, rkv.second);
    }
    for (const auto& a : sp.model.annotations()) {
      max_aid = std::max(max_aid, a.id + 1);
    }
    snap->next_block_id = max_bid;
    snap->next_conn_id = max_cid;
    snap->next_annotation_id = max_aid;
    loaded[sp.page_id] = std::move(snap);
  }

  saved_pages_ = std::move(loaded);
  page_undo_stacks_.clear();
  navigation_stack_ = project.navigation_stack;
  current_page_id_ =
      saved_pages_.count(project.active_page_id) ? project.active_page_id : 0;
  viewmarks_ = std::move(project.model_viewmarks);
  next_block_id_ = std::max(next_block_id_, max_bid);
  next_conn_id_ = std::max(next_conn_id_, max_cid);
  next_annotation_id_ = std::max(next_annotation_id_, max_aid);
  ActivatePage(*saved_pages_[current_page_id_]);
  RefreshViewmarksValidity();
  if (undo_stack_) {
    undo_stack_->setClean();
  }
  emit BreadcrumbChanged(BuildBreadcrumb());
  emit StatusChanged();
  return true;
}
