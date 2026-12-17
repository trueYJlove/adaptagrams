// Keyboard focus traversal, selection nudging, hierarchy tree, and file I/O.
// Handles directional block focus, hierarchy navigation, and project save/load.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QStringList>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_set>
#include <utility>

#include "canvas_widget.h"

using namespace canvas::core;

using namespace canvas_geometry;

namespace {
using PageId = localroute::Id;
using Parents = std::unordered_map<PageId, PageId>;

bool IsPageBlock(const CanvasBlockState* block) {
  return block && (block->shape == BlockShape::kSubsystem ||
                   block->shape == BlockShape::kModelReference);
}

// A subsystem block with no snapshot is an unopened empty leaf. Every
// materialized non-root page must have exactly one owner reachable from 0.
bool ValidateTree(const canvas::core::SerializedProject& project,
                  Parents* parents, std::string* error) {
  const auto fail = [error](const char* why) {
    if (error) *error = why;
    return false;
  };
  std::unordered_set<PageId> pages;
  for (const auto& page : project.pages) pages.insert(page.page_id);
  if (!pages.count(0) || !pages.count(project.active_page_id)) {
    return fail("missing root or active page");
  }
  std::unordered_map<PageId, std::vector<PageId>> children;
  for (const auto& page : project.pages) {
    for (const auto& block : page.blocks) {
      if (!IsPageBlock(page.model.FindBlock(block.id))) continue;
      if (!block.id || !parents->emplace(block.id, page.page_id).second) {
        return fail("ambiguous subsystem page owner");
      }
      if (pages.count(block.id)) children[page.page_id].push_back(block.id);
    }
  }
  std::vector<PageId> reachable{0};
  for (std::size_t i = 0; i < reachable.size(); ++i) {
    const auto& next = children[reachable[i]];
    for (const auto id : next) reachable.push_back(id);
  }
  if (reachable.size() != pages.size()) {
    return fail("orphan or cyclic subsystem page");
  }
  PageId cursor = 0;
  for (const auto id : project.navigation_stack) {
    const auto it = parents->find(id);
    if (!pages.count(id) || it == parents->end() || it->second != cursor) {
      return fail("invalid subsystem navigation chain");
    }
    cursor = id;
  }
  return cursor == project.active_page_id || fail("active page/path mismatch");
}
}  // namespace

void CanvasWidget::FocusNextBlock(Qt::Key direction) {
  const auto& blocks = ActiveView().all_blocks();
  if (blocks.empty()) {
    interaction_.pointer.focused_block_id = 0;
    return;
  }
  auto current = blocks.find(interaction_.pointer.focused_block_id);
  if (current == blocks.end()) {
    interaction_.pointer.focused_block_id = blocks.begin()->first;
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
  localroute::Id best_id = interaction_.pointer.focused_block_id;
  for (const auto& entry : blocks) {
    if (entry.first == interaction_.pointer.focused_block_id) continue;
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
  interaction_.pointer.focused_block_id = best_id;
  update();
}

void CanvasWidget::FocusFarthestBlock(Qt::Key direction) {
  const auto& blocks = ActiveView().all_blocks();
  if (blocks.empty()) {
    interaction_.pointer.focused_block_id = 0;
    return;
  }
  localroute::Id best_id = interaction_.pointer.focused_block_id != 0
                               ? interaction_.pointer.focused_block_id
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
  interaction_.pointer.focused_block_id = best_id;
  update();
}

void CanvasWidget::FocusTopLeftBlock() {
  const auto& blocks = ActiveView().all_blocks();
  if (blocks.empty()) {
    interaction_.pointer.focused_block_id = 0;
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
  interaction_.pointer.focused_block_id = best_id;
  update();
}

void CanvasWidget::ToggleFocusedBlockSelection() {
  const localroute::Id id = interaction_.pointer.focused_block_id != 0
                                ? interaction_.pointer.focused_block_id
                                : interaction_.selection.hover_block_id;
  if (id == 0 || !ActiveView().all_blocks().count(id)) return;
  if (interaction_.selection.blocks.count(id)) {
    interaction_.selection.blocks.erase(id);
    ReconcileReferenceSelection();
  } else {
    interaction_.selection.blocks.insert(id);
    if (interaction_.selection.reference_kind ==
        ReferenceSelectionKind::kNone) {
      SetReferenceBlock(id);
    }
  }
  SyncActionBarOverlay();
  update();
  emit SelectionChanged();
}

void CanvasWidget::MoveSelectionBy(double dx, double dy) {
  if (GuardCanvasLocked()) return;
  const auto& blocks = ActiveView().all_blocks();
  interaction_.block_drag.initial_rects.clear();
  for (localroute::Id id : interaction_.selection.blocks) {
    const auto it = blocks.find(id);
    if (it != blocks.end()) {
      interaction_.block_drag.initial_rects.emplace(id, it->second.rect);
    }
  }
  std::unordered_set<localroute::Id> anns_to_move =
      interaction_.selection.annotations;
  anns_to_move.insert(interaction_.selection.area_ids.begin(),
                      interaction_.selection.area_ids.end());
  if (interaction_.selection.selected_area_id != 0)
    anns_to_move.insert(interaction_.selection.selected_area_id);
  bool has_live_ann = false;
  if (!anns_to_move.empty()) {
    for (const CanvasAnnotation& a : canvas_model_.annotations()) {
      if (anns_to_move.count(a.id)) {
        has_live_ann = true;
        break;
      }
    }
  }
  if (interaction_.block_drag.initial_rects.empty() && !has_live_ann) return;
  SetHintsMode(HintsMode::kKeyboardMovement);
  EditPayload command;
  command.kind = EditPayload::Kind::kMoveBlocks;
  command.mergeable_nudge = true;
  QElapsedTimer timer;
  timer.start();
  if (!interaction_.block_drag.initial_rects.empty()) {
    CaptureInternalDragRoutes();
    command.before_rects.reserve(interaction_.block_drag.initial_rects.size());
    command.after_rects.reserve(interaction_.block_drag.initial_rects.size());
    for (const auto& entry : interaction_.block_drag.initial_rects) {
      const localroute::Rect& r = entry.second;
      command.before_rects.push_back(entry);
      command.after_rects.emplace_back(
          entry.first, localroute::Rect{r.l + dx, r.t + dy, r.r + dx, r.b + dy});
    }
    command.before_routes = interaction_.block_drag.initial_routes;
    const std::vector<localroute::Id> boundary = BoundaryDragConnectors();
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
  }
  if (has_live_ann) {
    command.before_annotations = canvas_model_.annotations();
    for (CanvasAnnotation& a : canvas_model_.annotations()) {
      if (anns_to_move.count(a.id)) {
        a.rect = {a.rect.l + dx, a.rect.t + dy, a.rect.r + dx, a.rect.b + dy};
      }
    }
    command.after_annotations = canvas_model_.annotations();
  }
  interaction_.block_drag.initial_rects.clear();
  interaction_.block_drag.initial_routes.clear();
  render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(render_state_.metrics.route_time_ms);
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
  std::vector<PageId> pending{0};
  while (!pending.empty()) {
    const PageId page_id = pending.back();
    pending.pop_back();
    if (!visited_pages.insert(page_id).second) continue;
    const auto* model_ptr = &canvas_model_;
    const auto* router_ptr = &ActiveView();
    if (page_id != scene_.pages.current_page_id) {
      const auto it = scene_.pages.saved_pages.find(page_id);
      if (it == scene_.pages.saved_pages.end() || !it->second ||
          !it->second->router) {
        continue;
      }
      model_ptr = &it->second->model;
      router_ptr = it->second->router.get();
    }
    std::vector<std::pair<localroute::Id, QString>> children;
    const auto& router_blocks = router_ptr->all_blocks();
    for (const auto& kv : model_ptr->blocks()) {
      const CanvasBlockState& vis = kv.second;
      if (vis.shape != BlockShape::kSubsystem &&
          vis.shape != BlockShape::kModelReference) {
        continue;
      }
      if (!router_blocks.count(kv.first)) continue;
      children.emplace_back(
          kv.first,
          QString::fromUtf8(vis.name.data(), static_cast<int>(vis.name.size())));
    }
    std::sort(children.begin(), children.end(),
              [](const auto& a, const auto& b) { return a.first < b.first; });
    for (const auto& ch : children) {
      out.push_back({ch.first, page_id, ch.first, ch.second, false});
    }
    for (auto it = children.rbegin(); it != children.rend(); ++it) {
      if (it->first == scene_.pages.current_page_id ||
          scene_.pages.saved_pages.count(it->first)) {
        pending.push_back(it->first);
      }
    }
  }
  return out;
}

bool CanvasWidget::BuildPagePath(PageId page, std::vector<PageId>* path) const {
  path->clear();
  std::unordered_set<PageId> seen;
  while (page != 0) {
    const auto it = scene_.pages.saved_pages.find(page);
    if (it == scene_.pages.saved_pages.end() || !it->second ||
        path->size() >= scene_.pages.saved_pages.size() ||
        !seen.insert(page).second) {
      return false;
    }
    path->push_back(page);
    page = it->second->parent_subsystem_id;
  }
  std::reverse(path->begin(), path->end());
  return true;
}

bool CanvasWidget::NavigateToHierarchyTarget(PageId block_id, PageId parent) {
  if (!block_id)
    return !parent && (!scene_.pages.current_page_id || NavigateToPageIndex(0));
  if (parent == scene_.pages.current_page_id) return EnterSubsystem(block_id);
  std::vector<PageId> path;
  const auto owner = scene_.pages.saved_pages.find(parent);
  if (owner == scene_.pages.saved_pages.end() || !owner->second ||
      !BuildPagePath(parent, &path))
    return false;
  const auto* block = owner->second->model.FindBlock(block_id);
  if (!IsPageBlock(block) ||
      !owner->second->router->all_blocks().count(block_id) || block->has_mask)
    return false;
  if (block_id == scene_.pages.current_page_id) return true;
  SaveCurrentPage();
  scene_.pages.navigation_stack = std::move(path);
  scene_.pages.current_page_id = parent;
  ActivatePage(*scene_.pages.saved_pages.at(parent));
  return EnterSubsystem(block_id);
}

canvas::core::SerializedPage CanvasWidget::PageData(
    PageId id, const PageSnapshot& snapshot) {
  canvas::core::SerializedPage sp;
  sp.page_id = id;
  sp.name = snapshot.name;
  sp.zoom = snapshot.zoom;
  sp.pan_x = snapshot.pan_offset.x();
  sp.pan_y = snapshot.pan_offset.y();
  sp.model = snapshot.model;
  for (const auto& bkv : snapshot.router->all_blocks()) {
    sp.blocks.push_back(bkv.second);
  }
  std::sort(sp.blocks.begin(), sp.blocks.end(),
            [](const auto& a, const auto& b) { return a.id < b.id; });
  for (const auto& ckv : snapshot.router->all_conns()) {
    sp.conns.push_back(ckv.second);
  }
  std::sort(sp.conns.begin(), sp.conns.end(),
            [](const auto& a, const auto& b) { return a.id < b.id; });
  for (const auto& rkv : snapshot.router->all_routes()) {
    sp.routes.push_back(rkv);
  }
  return sp;
}

bool CanvasWidget::SaveProjectFile(const QString& path, std::string* error,
                                   canvas::core::ProjectSaveFailure* failure) {
  SaveCurrentPage();
  canvas::core::SerializedProject project;
  project.active_page_id = scene_.pages.current_page_id;
  project.navigation_stack = scene_.pages.navigation_stack;
  project.model_viewmarks = scene_.pages.viewmarks;
  project.sample_time_filter = sample_time_filter_;

  std::vector<PageId> ids{0};
  for (const auto& node : BuildHierarchyTreeNodes()) {
    if (node.block_id && scene_.pages.saved_pages.count(node.block_id)) {
      ids.push_back(node.block_id);
    }
  }
  std::sort(ids.begin(), ids.end());
  for (localroute::Id pid : ids) {
    const auto& snap = scene_.pages.saved_pages.at(pid);
    if (!snap || !snap->router) continue;
    project.pages.push_back(PageData(pid, *snap));
  }
  Parents parents;
  if (!ValidateTree(project, &parents, error)) {
    if (failure) *failure = canvas::core::ProjectSaveFailure::kInvalidProject;
    return false;
  }
  const bool ok =
      canvas::core::ModelSerializer::SaveToFile(path, project, error, failure);
  if (ok) {
    scene_.pages.project_path = path;
    scene_.pages.project_modified = false;
    for (auto& entry : scene_.pages.page_undo_stacks) entry.second->setClean();
    emit StatusChanged();
  }
  return ok;
}

namespace {

bool HasEndpoint(const localroute::LocalOrthogonalRouter& router,
                 localroute::Id block_id, localroute::Id pin_id) {
  const auto it = router.all_blocks().find(block_id);
  if (it == router.all_blocks().end()) return false;
  const auto& pins = it->second.pins;
  return std::any_of(pins.begin(), pins.end(),
                     [pin_id](const auto& pin) { return pin.id == pin_id; });
}

// Automatic points are only a cache. Validate their geometry against the
// imported blocks with the same checks used for layout candidates. Manual
// vertices, including intentional diagonals, must not be simplified.
bool RestoreProjectGeometry(const canvas::core::SerializedPage& page,
                            localroute::LocalOrthogonalRouter* router,
                            std::string* error) {
  const auto fail = [&](const std::string& detail) {
    if (error) *error = "page " + std::to_string(page.page_id) + ": " + detail;
    return false;
  };
  std::string object;
  try {
    for (const auto& b : page.blocks) {
      object = "block " + std::to_string(b.id) + " rect/pins";
      router->AddBlock(b);
    }
    for (const auto& c : page.conns) {
      object = "connector " + std::to_string(c.id);
      if (!HasEndpoint(*router, c.src, c.sp))
        return fail(object + " invalid src/sp");
      if (!HasEndpoint(*router, c.dst, c.dp))
        return fail(object + " invalid dst/dp");
      router->AddConnector(c);
    }

    std::unordered_set<localroute::Id> seen;
    std::vector<std::pair<localroute::Id, std::vector<localroute::Point>>>
        automatic;
    for (const auto& [id, route] : page.routes) {
      object = "route " + std::to_string(id);
      if (!router->all_conns().count(id) || !seen.insert(id).second) {
        return fail(object + " duplicate or missing connector");
      }
      if (route.status != localroute::Status::kValid ||
          route.points.size() < 2) {
        continue;
      }
      if (!route.user_modified) {
        automatic.emplace_back(id, route.points);
        continue;
      }
      const auto* signal = page.model.FindSignal(id);
      const bool diagonal =
          std::adjacent_find(route.points.begin(), route.points.end(),
                             [](const auto& a, const auto& b) {
                               return std::abs(a.x - b.x) > 1e-6 &&
                                      std::abs(a.y - b.y) > 1e-6;
                             }) != route.points.end();
      if (diagonal && !(signal && signal->is_diagonal_manual)) continue;
      router->RestoreRoute(id, route);  // Stale endpoints become pending.
    }
    object = "automatic route geometry";
    // Rejected candidates stay absent; ActivatePage repairs only those,
    // missing routes and stale manual endpoints in both routing modes.
    router->ApplyLayeredRoutesBatch(automatic, localroute::RouteMethod::kReuse);
  } catch (const std::logic_error& e) {
    return fail(object + ": " + e.what());
  } catch (const std::overflow_error& e) {
    return fail(object + ": " + e.what());
  }
  return true;
}

}  // namespace

bool CanvasWidget::LoadProjectFile(const QString& path, std::string* error) {
  canvas::core::SerializedProject project;
  if (!canvas::core::ModelSerializer::LoadFromFile(path, &project, error)) {
    return false;
  }
  if (project.pages.empty()) {
    if (error) *error = "empty project";
    return false;
  }

  Parents parents;
  if (!ValidateTree(project, &parents, error)) return false;
  localroute::Id max_bid = 1;
  localroute::Id max_cid = 1;
  localroute::Id max_aid = 1;
  localroute::Id max_hid = 1;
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
    snap->parent_subsystem_id = sp.page_id ? parents.at(sp.page_id) : 0;
    if (!RestoreProjectGeometry(sp, snap->router.get(), error)) return false;
    canvas::core::PageIdCounters next;
    if (!snap->model.RecoverPageIds(*snap->router, &next, error)) {
      if (error) *error = "page " + std::to_string(sp.page_id) + ": " + *error;
      return false;
    }
    max_bid = std::max(max_bid, next.block);
    max_cid = std::max(max_cid, next.connection);
    max_aid = std::max(max_aid, next.annotation);
    max_hid = std::max(max_hid, next.healing);
    snap->next_block_id = max_bid;
    snap->next_conn_id = max_cid;
    snap->next_annotation_id = max_aid;
    loaded[sp.page_id] = std::move(snap);
  }

  // A deleted subsystem can still be named by a dimmed model viewmark.
  // Its ID must not be assigned to an unrelated block after reopening.
  const auto reserve_page = [&](localroute::Id id) {
    if (id && !canvas::core::PageIdCounters::CanAllocate(id)) {
      if (error) *error = "viewmark page id exhausted";
      return false;
    }
    max_bid = std::max(max_bid, id + 1);
    return true;
  };
  for (const auto& mark : project.model_viewmarks) {
    if (!reserve_page(mark.page_id)) return false;
    for (const auto ancestor : mark.navigation_stack) {
      if (!reserve_page(ancestor)) return false;
    }
  }

  scene_.pages.saved_pages = std::move(loaded);
  scene_.pages.undo_stack = nullptr;
  scene_.pages.page_undo_stacks.clear();
  scene_.pages.project_path = path;
  scene_.pages.project_modified = false;
  scene_.pages.content_preview_cache.clear();
  scene_.pages.nav_history.clear();
  scene_.pages.nav_history_index = -1;
  scene_.pages.exited_subsystem_id = 0;
  scene_.pages.navigation_stack = project.navigation_stack;
  scene_.pages.current_page_id =
      scene_.pages.saved_pages.count(project.active_page_id)
          ? project.active_page_id
          : project.pages.front().page_id;
  scene_.pages.viewmarks = std::move(project.model_viewmarks);
  sample_time_filter_ = std::move(project.sample_time_filter);
  scene_.routing.next_block_id = max_bid;
  scene_.routing.next_conn_id = max_cid;
  scene_.routing.next_annotation_id = max_aid;
  scene_.routing.next_healing_id = max_hid;
  ActivatePage(*scene_.pages.saved_pages.at(scene_.pages.current_page_id));
  RefreshViewmarksValidity();
  if (scene_.pages.undo_stack) {
    scene_.pages.undo_stack->setClean();
  }
  emit BreadcrumbChanged(BuildBreadcrumb());
  emit StatusChanged();
  emit SelectionChanged();
  emit HierarchyChanged();
  return true;
}
