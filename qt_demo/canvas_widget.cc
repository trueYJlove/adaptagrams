#include "canvas_widget.h"

#include <QContextMenuEvent>
#include <QDragEnterEvent>
#include <QDragLeaveEvent>
#include <QDragMoveEvent>
#include <QDropEvent>
#include <QFocusEvent>
#include <QKeyEvent>
#include <QLineF>
#include <QLinearGradient>
#include <QMenu>
#include <QMimeData>
#include <QMouseEvent>
#include <QPainter>
#include <QPolygonF>
#include <QVector>
#include <QWheelEvent>
#include <QtGlobal>
#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <utility>

#include "topology_generator.h"

namespace {

constexpr double kDemoMinDstStub = 10.0;

localroute::Config MakeDemoConfig(bool nudging) {
  localroute::Config cfg;
  cfg.enable_channel_nudging = nudging;
  cfg.pin_stub = 14.0;
  cfg.min_dst_stub = kDemoMinDstStub;
  return cfg;
}

localroute::Point PinPos(const localroute::Block& b, localroute::Id pin_id) {
  for (const auto& p : b.pins) {
    if (p.id == pin_id) {
      return {p.x == 1.0 ? b.rect.r : b.rect.l + p.x * (b.rect.r - b.rect.l),
              p.y == 1.0 ? b.rect.b : b.rect.t + p.y * (b.rect.b - b.rect.t)};
    }
  }
  return {(b.rect.l + b.rect.r) * 0.5, (b.rect.t + b.rect.b) * 0.5};
}

localroute::Rect PointsBounds(const std::vector<localroute::Point>& pts) {
  if (pts.empty()) {
    return {0, 0, 0, 0};
  }
  double l = pts.front().x;
  double r = l;
  double t = pts.front().y;
  double b = t;
  for (const auto& p : pts) {
    l = std::min(l, p.x);
    r = std::max(r, p.x);
    t = std::min(t, p.y);
    b = std::max(b, p.y);
  }
  return {l, t, r, b};
}

enum class PinSide { kLeft = 0, kRight = 1, kTop = 2, kBottom = 3 };

PinSide ClassifyPinSide(const localroute::Pin& p) {
  if (p.dirs & localroute::kLeft) {
    return PinSide::kLeft;
  }
  if (p.dirs & localroute::kRight) {
    return PinSide::kRight;
  }
  if (p.dirs & localroute::kUp) {
    return PinSide::kTop;
  }
  if (p.dirs & localroute::kDown) {
    return PinSide::kBottom;
  }
  if (p.x <= 0.1) {
    return PinSide::kLeft;
  }
  if (p.x >= 0.9) {
    return PinSide::kRight;
  }
  return p.y <= 0.5 ? PinSide::kTop : PinSide::kBottom;
}

localroute::Point PinOutwardNormal(PinSide side) {
  switch (side) {
    case PinSide::kLeft:
      return {-1.0, 0.0};
    case PinSide::kRight:
      return {1.0, 0.0};
    case PinSide::kTop:
      return {0.0, -1.0};
    case PinSide::kBottom:
      return {0.0, 1.0};
  }
  return {1.0, 0.0};
}

bool IsInputPinSide(PinSide side) {
  return side == PinSide::kLeft || side == PinSide::kTop;
}

std::vector<localroute::Pin> BuildPinsForCounts(int left, int right, int top,
                                                int bottom) {
  std::vector<localroute::Pin> pins;
  pins.reserve(static_cast<std::size_t>(left + right + top + bottom));
  for (int i = 0; i < left; ++i) {
    pins.push_back({static_cast<localroute::Id>(100 + i), 0.0,
                    static_cast<double>(i + 1) / (left + 1),
                    localroute::kLeft});
  }
  for (int i = 0; i < right; ++i) {
    pins.push_back({static_cast<localroute::Id>(200 + i), 1.0,
                    static_cast<double>(i + 1) / (right + 1),
                    localroute::kRight});
  }
  for (int i = 0; i < top; ++i) {
    pins.push_back({static_cast<localroute::Id>(300 + i),
                    static_cast<double>(i + 1) / (top + 1), 0.0,
                    localroute::kUp});
  }
  for (int i = 0; i < bottom; ++i) {
    pins.push_back({static_cast<localroute::Id>(400 + i),
                    static_cast<double>(i + 1) / (bottom + 1), 1.0,
                    localroute::kDown});
  }
  return pins;
}

double PointToSegDistSq(QPointF p, QPointF a, QPointF b) {
  const double vx = b.x() - a.x();
  const double vy = b.y() - a.y();
  const double len_sq = vx * vx + vy * vy;
  if (len_sq <= 1e-9) {
    const double dx = p.x() - a.x();
    const double dy = p.y() - a.y();
    return dx * dx + dy * dy;
  }
  const double t = std::clamp(
      ((p.x() - a.x()) * vx + (p.y() - a.y()) * vy) / len_sq, 0.0, 1.0);
  const double px = a.x() + t * vx;
  const double py = a.y() + t * vy;
  const double dx = p.x() - px;
  const double dy = p.y() - py;
  return dx * dx + dy * dy;
}

bool SegmentIntersectsRect(localroute::Point a, localroute::Point b,
                           const localroute::Rect& r) {
  if (std::max(a.x, b.x) < r.l || std::min(a.x, b.x) > r.r ||
      std::max(a.y, b.y) < r.t || std::min(a.y, b.y) > r.b) {
    return false;
  }
  if (std::abs(a.x - b.x) <= 1e-9 || std::abs(a.y - b.y) <= 1e-9) {
    return true;
  }
  // Liang-Barsky clip for diagonal fallback segments.
  const double dx = b.x - a.x;
  const double dy = b.y - a.y;
  double t0 = 0.0;
  double t1 = 1.0;
  auto clip = [&](double p, double q) {
    if (std::abs(p) <= 1e-12) {
      return q >= 0.0;
    }
    const double t = q / p;
    if (p < 0.0) {
      if (t > t1) return false;
      if (t > t0) t0 = t;
    } else {
      if (t < t0) return false;
      if (t < t1) t1 = t;
    }
    return true;
  };
  return clip(-dx, a.x - r.l) && clip(dx, r.r - a.x) && clip(-dy, a.y - r.t) &&
         clip(dy, r.b - a.y) && t0 <= t1;
}

}  // namespace

CanvasWidget::CanvasWidget(QWidget* parent) : QWidget(parent) {
  setFocusPolicy(Qt::StrongFocus);
  setMouseTracking(true);
  setAcceptDrops(true);
  setAutoFillBackground(false);
  fps_clock_.start();

  async_timer_.setInterval(16);
  connect(&async_timer_, &QTimer::timeout, this, &CanvasWidget::OnAsyncTick);
  sync_router_ = std::make_unique<localroute::LocalOrthogonalRouter>();
}

CanvasWidget::~CanvasWidget() {
  async_timer_.stop();
  async_router_.reset();
  sync_router_.reset();
}

const localroute::LocalOrthogonalRouter& CanvasWidget::ActiveView() const {
  return (mode_ == RouteMode::kAsync && async_router_) ? async_router_->view()
                                                       : *sync_router_;
}

void CanvasWidget::RefreshWorldBounds() {
  const auto& blocks = ActiveView().all_blocks();
  if (blocks.empty()) {
    world_bounds_ = {-400.0, -300.0, 400.0, 300.0};
    return;
  }
  double min_x = std::numeric_limits<double>::max();
  double min_y = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double max_y = std::numeric_limits<double>::lowest();
  for (const auto& kv : blocks) {
    const auto& r = kv.second.rect;
    min_x = std::min(min_x, r.l);
    min_y = std::min(min_y, r.t);
    max_x = std::max(max_x, r.r);
    max_y = std::max(max_y, r.b);
  }
  world_bounds_ = {min_x, min_y, max_x, max_y};
}

bool CanvasWidget::SafePollAsync(std::size_t max_results,
                                 std::vector<localroute::Id>* updated_ids,
                                 std::size_t* polled_count) {
  if (polled_count) {
    *polled_count = 0;
  }
  if (!async_router_) {
    return false;
  }
  try {
    const std::size_t n = async_router_->Poll(max_results, updated_ids);
    if (polled_count) {
      *polled_count = n;
    }
    return true;
  } catch (const std::exception& e) {
    async_timer_.stop();
    qWarning("AsyncLocalRouter::Poll failed: %s", e.what());
  } catch (...) {
    async_timer_.stop();
    qWarning("AsyncLocalRouter::Poll failed with unknown exception");
  }
  return false;
}

void CanvasWidget::PushUndoCommand(EditCommand cmd) {
  redo_stack_.clear();
  undo_stack_.push_back(std::move(cmd));
  while (undo_stack_.size() > 100) {
    undo_stack_.pop_front();
  }
}

void CanvasWidget::EnsureAsyncTimerRunning() {
  if (mode_ == RouteMode::kAsync && async_router_ && !async_timer_.isActive() &&
      async_router_->NeedsPoll()) {
    async_timer_.start();
  }
}

void CanvasWidget::RestoreRoutesBatch(
    const std::vector<std::pair<localroute::Id, localroute::Route>>& routes) {
  std::vector<localroute::Id> ids;
  ids.reserve(routes.size());
  const auto& all_conns = ActiveView().all_conns();
  for (const auto& kv : routes) {
    if (!all_conns.count(kv.first)) {
      continue;
    }
    if (mode_ == RouteMode::kSync && sync_router_) {
      sync_router_->RestoreRoute(kv.first, kv.second);
    } else if (mode_ == RouteMode::kAsync && async_router_) {
      async_router_->RestoreRoute(kv.first, kv.second);
    }
    ids.push_back(kv.first);
  }
  UpdateRouteCacheForIds(ids);
}

void CanvasWidget::ApplyBlockMovesDelta(
    const std::vector<std::pair<localroute::Id, localroute::Rect>>& moves) {
  if (moves.empty()) {
    return;
  }
  std::vector<localroute::Id> ids;
  ids.reserve(moves.size());
  for (const auto& m : moves) {
    ids.push_back(m.first);
  }
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->MoveBlocksBatch(moves);
    const auto changed = sync_router_->RerouteAffected(ids, true);
    UpdateRouteCacheForIds(changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Move(moves);
    std::vector<localroute::Id> updated;
    const bool poll_ok = SafePollAsync(128, &updated);
    for (localroute::Id id : ids) {
      UpdateRouteBoundsFromBlock(id);
    }
    if (!updated.empty()) {
      UpdateRouteCacheForIds(updated);
    }
    if (poll_ok) {
      EnsureAsyncTimerRunning();
    }
  }
}

void CanvasWidget::AddBlockIncremental(localroute::Block blk) {
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->AddBlock(std::move(blk));
    const auto changed = sync_router_->RerouteAffected({});
    UpdateRouteCacheForIds(changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->AddBlock(std::move(blk));
    EnsureAsyncTimerRunning();
  }
}

void CanvasWidget::RemoveBlockIncremental(localroute::Id bid) {
  std::vector<localroute::Id> removed_conns;
  if (ActiveView().all_blocks().count(bid)) {
    removed_conns = ActiveView().adjacent_conns(bid);
  }
  if (mode_ == RouteMode::kSync && sync_router_) {
    if (sync_router_->all_blocks().count(bid)) {
      sync_router_->RemoveBlock(bid);
    }
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    if (async_router_->view().all_blocks().count(bid)) {
      async_router_->RemoveBlock(bid);
    }
    EnsureAsyncTimerRunning();
  }
  for (localroute::Id cid : removed_conns) {
    RemoveRouteCacheEntry(cid);
  }
}

void CanvasWidget::AddConnectorIncremental(localroute::Conn conn,
                                           const localroute::Route* opt_route) {
  const localroute::Id cid = conn.id;
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->AddConnector(conn);
    if (opt_route != nullptr &&
        opt_route->status != localroute::Status::kPending &&
        !opt_route->points.empty()) {
      sync_router_->RestoreRoute(cid, *opt_route);
    } else {
      sync_router_->RouteConnector(cid);
    }
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->AddConnector(conn);
    if (opt_route != nullptr &&
        opt_route->status != localroute::Status::kPending &&
        !opt_route->points.empty()) {
      async_router_->RestoreRoute(cid, *opt_route);
    }
    EnsureAsyncTimerRunning();
  }
  AddRouteCacheEntry(cid);
}

void CanvasWidget::RemoveConnectorIncremental(localroute::Id cid) {
  if (mode_ == RouteMode::kSync && sync_router_) {
    if (sync_router_->all_conns().count(cid)) {
      sync_router_->RemoveConnector(cid);
    }
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    if (async_router_->view().all_conns().count(cid)) {
      async_router_->RemoveConnector(cid);
    }
    EnsureAsyncTimerRunning();
  }
  RemoveRouteCacheEntry(cid);
}

void CanvasWidget::RefreshAfterIncrementalEdit() {
  const auto& view = ActiveView();
  current_block_count_ = static_cast<unsigned>(view.all_blocks().size());
  current_conn_count_ = static_cast<unsigned>(view.all_conns().size());
  RefreshWorldBounds();
  EnsureAsyncTimerRunning();
  update();
  emit StatusChanged();
  emit SelectionChanged();
}

void CanvasWidget::InstallInitialRouter(
    localroute::LocalOrthogonalRouter initial) {
  // Callers invoke ResetCanvasStateForLoad() immediately beforehand.
  current_block_count_ = static_cast<unsigned>(initial.all_blocks().size());
  current_conn_count_ = static_cast<unsigned>(initial.all_conns().size());

  QElapsedTimer timer;
  timer.start();
  if (mode_ == RouteMode::kSync) {
    sync_router_ =
        std::make_unique<localroute::LocalOrthogonalRouter>(std::move(initial));
    sync_router_->RouteAllParallel();
  } else {
    async_router_ =
        std::make_unique<localroute::AsyncLocalRouter>(std::move(initial));
  }
  double setup_ms = static_cast<double>(timer.nsecsElapsed()) / 1e6;

  RefreshWorldBounds();
  if (current_block_count_ > 0 && current_block_count_ <= 32) {
    zoom_ = 1.0;
    const double cx = (world_bounds_.l + world_bounds_.r) * 0.5;
    const double cy = (world_bounds_.t + world_bounds_.b) * 0.5;
    pan_offset_ =
        QPointF(width() * 0.5 - cx * zoom_, height() * 0.5 - cy * zoom_);
    UpdateViewportPriority();
  } else {
    ResetLocalView();
  }

  if (mode_ == RouteMode::kAsync && async_router_) {
    QElapsedTimer start_timer;
    start_timer.start();
    async_router_->Prioritize(WorldViewportRect(), {});
    async_router_->StartAll();
    setup_ms += static_cast<double>(start_timer.nsecsElapsed()) / 1e6;
    EnsureAsyncTimerRunning();
  }
  RebuildRouteCache();

  route_time_ms_ = setup_ms;
  RecordRouteSample(setup_ms);
  update();
  emit StatusChanged();
  emit SelectionChanged();
}

void CanvasWidget::ResetCanvasStateForLoad() {
  async_timer_.stop();
  async_router_.reset();
  sync_router_.reset();
  selected_blocks_.clear();
  highlighted_conns_.clear();
  connected_pins_by_block_.clear();
  hover_pin_ = PinHit{};
  wire_src_ = PinHit{};
  active_guides_.clear();
  drag_seg_conn_id_ = 0;
  drag_seg_index_ = 0;
  ctrl_dup_armed_ = false;
  has_pending_dup_cmd_ = false;
  drag_initial_rects_.clear();
  dup_prev_selected_blocks_.clear();
  seg_drag_before_routes_.clear();
  route_cache_.clear();
  route_cache_index_.clear();
  status_counts_.fill(0);
  undo_stack_.clear();
  redo_stack_.clear();
  route_samples_ms_.clear();
  drag_kind_ = DragKind::kNone;
  pan_button_ = Qt::NoButton;
}

void CanvasWidget::LoadTopology(unsigned block_count) {
  ResetCanvasStateForLoad();

  localroute::Config cfg = MakeDemoConfig(channel_nudging_);
  localroute::LocalOrthogonalRouter initial(cfg);

  next_block_id_ = 1;
  next_conn_id_ = 1;
  if (block_count > 0) {
    const localroute::Topology top = localroute::GenerateTopology(block_count);
    for (const auto& b : top.blocks) {
      initial.AddBlock(b);
      next_block_id_ = std::max(next_block_id_, b.id + 1);
    }
    for (const auto& c : top.conns) {
      initial.AddConnector(c);
      next_conn_id_ = std::max(next_conn_id_, c.id + 1);
    }
  }
  InstallInitialRouter(std::move(initial));
}

void CanvasWidget::LoadPresetParallelBundle() {
  ResetCanvasStateForLoad();

  localroute::Config cfg = MakeDemoConfig(channel_nudging_);
  localroute::LocalOrthogonalRouter initial(cfg);

  std::vector<localroute::Pin> b1_pins;
  std::vector<localroute::Pin> b2_pins;
  for (int i = 0; i < 10; ++i) {
    const double y = static_cast<double>(i + 1) / 11.0;
    b1_pins.push_back(
        {static_cast<localroute::Id>(200 + i), 1.0, y, localroute::kRight});
    b2_pins.push_back(
        {static_cast<localroute::Id>(100 + i), 0.0, y, localroute::kLeft});
  }
  initial.AddBlock({1, {0.0, 0.0, 90.0, 260.0}, b1_pins});
  initial.AddBlock({2, {350.0, 60.0, 440.0, 320.0}, b2_pins});
  for (int i = 0; i < 10; ++i) {
    initial.AddConnector({static_cast<localroute::Id>(1 + i), 1,
                          static_cast<localroute::Id>(200 + i), 2,
                          static_cast<localroute::Id>(100 + i)});
  }
  next_block_id_ = 3;
  next_conn_id_ = 11;
  InstallInitialRouter(std::move(initial));
}

void CanvasWidget::LoadPresetCascade() {
  ResetCanvasStateForLoad();

  localroute::Config cfg = MakeDemoConfig(channel_nudging_);
  localroute::LocalOrthogonalRouter initial(cfg);

  initial.AddBlock(
      {9, {0.0, 0.0, 90.0, 50.0}, {{200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock(
      {3, {0.0, 80.0, 90.0, 130.0}, {{200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock(
      {8, {0.0, 160.0, 90.0, 210.0}, {{200, 1.0, 0.5, localroute::kRight}}});
  initial.AddBlock({10,
                    {270.0, 150.0, 360.0, 230.0},
                    {{100, 0.0, 0.33, localroute::kLeft},
                     {101, 0.0, 0.67, localroute::kLeft}}});
  initial.AddBlock(
      {11, {270.0, 240.0, 360.0, 290.0}, {{100, 0.0, 0.5, localroute::kLeft}}});
  initial.AddBlock(
      {12, {270.0, 320.0, 360.0, 370.0}, {{100, 0.0, 0.5, localroute::kLeft}}});
  initial.AddConnector({1, 9, 200, 10, 100});
  initial.AddConnector({2, 3, 200, 10, 101});
  initial.AddConnector({3, 8, 200, 11, 100});
  initial.AddConnector({4, 8, 200, 12, 100});
  next_block_id_ = 13;
  next_conn_id_ = 5;
  InstallInitialRouter(std::move(initial));
}

void CanvasWidget::SetRouteMode(RouteMode new_mode) {
  if (mode_ == new_mode) {
    return;
  }
  if (drag_kind_ != DragKind::kNone) {
    CommitActiveDrag();
  }
  undo_stack_.clear();
  redo_stack_.clear();
  async_timer_.stop();
  localroute::LocalOrthogonalRouter model = ActiveView().Clone();
  model.set_enable_channel_nudging(channel_nudging_);
  async_router_.reset();
  sync_router_.reset();
  mode_ = new_mode;

  QElapsedTimer timer;
  timer.start();
  if (mode_ == RouteMode::kSync) {
    sync_router_ =
        std::make_unique<localroute::LocalOrthogonalRouter>(std::move(model));
    sync_router_->RouteAllParallel();
  } else {
    async_router_ =
        std::make_unique<localroute::AsyncLocalRouter>(std::move(model));
    async_router_->Prioritize(WorldViewportRect(), std::vector<localroute::Id>(
                                                       selected_blocks_.begin(),
                                                       selected_blocks_.end()));
    async_router_->StartAll();
    EnsureAsyncTimerRunning();
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  RebuildRouteCache();
  update();
  emit StatusChanged();
}

void CanvasWidget::SetEnableChannelNudging(bool enabled) {
  if (channel_nudging_ == enabled) {
    return;
  }
  if (drag_kind_ != DragKind::kNone) {
    CommitActiveDrag();
  }
  channel_nudging_ = enabled;
  undo_stack_.clear();
  redo_stack_.clear();
  if (!enabled) {
    // Rebuild from empty routes so previously nudged middle segments do not
    // persist via zero-displacement translation reuse, while preserving
    // hand-edited (user_modified) routes.
    async_timer_.stop();
    const auto& cur = ActiveView();
    std::vector<std::pair<localroute::Id, localroute::Route>> user_routes;
    for (const auto& kv : cur.all_routes()) {
      if (kv.second.user_modified &&
          kv.second.status != localroute::Status::kPending &&
          kv.second.points.size() >= 2) {
        user_routes.emplace_back(kv.first, kv.second);
      }
    }
    localroute::Config cfg = cur.config();
    cfg.enable_channel_nudging = false;
    localroute::LocalOrthogonalRouter fresh(cfg);
    for (const auto& kv : cur.all_blocks()) {
      fresh.AddBlock(kv.second);
    }
    for (const auto& kv : cur.all_conns()) {
      fresh.AddConnector(kv.second);
    }
    async_router_.reset();
    sync_router_.reset();

    QElapsedTimer timer;
    timer.start();
    if (mode_ == RouteMode::kSync) {
      sync_router_ =
          std::make_unique<localroute::LocalOrthogonalRouter>(std::move(fresh));
      sync_router_->RouteAllParallel();
      for (const auto& kv : user_routes) {
        sync_router_->RestoreRoute(kv.first, kv.second);
      }
      route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
    } else {
      async_router_ =
          std::make_unique<localroute::AsyncLocalRouter>(std::move(fresh));
      async_router_->Prioritize(
          WorldViewportRect(),
          std::vector<localroute::Id>(selected_blocks_.begin(),
                                      selected_blocks_.end()));
      async_router_->StartAll();
      for (const auto& kv : user_routes) {
        async_router_->RestoreRoute(kv.first, kv.second);
      }
      route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
      EnsureAsyncTimerRunning();
    }
    RecordRouteSample(route_time_ms_);
    RebuildRouteCache();
    update();
    emit StatusChanged();
    return;
  }

  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->set_enable_channel_nudging(true);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->set_enable_channel_nudging(true);
  }
  RouteAll();
}

void CanvasWidget::SetHighlightFallback(bool enabled) {
  if (highlight_fallback_ == enabled) {
    return;
  }
  highlight_fallback_ = enabled;
  update();
}

std::vector<localroute::Id> CanvasWidget::AutoRouteSelection() {
  std::vector<localroute::Id> targets;
  const auto& view = ActiveView();
  for (localroute::Id cid : highlighted_conns_) {
    if (view.all_conns().count(cid)) {
      targets.push_back(cid);
    }
  }
  for (localroute::Id bid : selected_blocks_) {
    for (localroute::Id cid : view.adjacent_conns(bid)) {
      targets.push_back(cid);
    }
  }
  if (targets.empty()) {
    return {};
  }
  std::sort(targets.begin(), targets.end());
  targets.erase(std::unique(targets.begin(), targets.end()), targets.end());

  EditCommand cmd;
  cmd.kind = EditCommand::Kind::kModifyRoutes;
  const auto& prev_routes = view.all_routes();
  for (localroute::Id cid : targets) {
    if (const auto it = prev_routes.find(cid); it != prev_routes.end()) {
      cmd.before_routes.emplace_back(cid, it->second);
    }
  }

  QElapsedTimer timer;
  timer.start();
  std::vector<localroute::Id> changed;
  if (mode_ == RouteMode::kSync && sync_router_) {
    changed = sync_router_->AutoRouteConnectors(targets);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    changed = async_router_->AutoRouteConnectors(targets);
    EnsureAsyncTimerRunning();
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);

  // AutoRouteConnectors restricts its local mutable set to targets and leaves
  // non-target neighbor routes read-only and untouched.
  const auto& new_routes = ActiveView().all_routes();
  for (localroute::Id cid : changed) {
    if (const auto it = new_routes.find(cid); it != new_routes.end()) {
      cmd.after_routes.emplace_back(cid, it->second);
    }
  }
  if (!cmd.before_routes.empty() && !cmd.after_routes.empty()) {
    PushUndoCommand(std::move(cmd));
  }

  UpdateRouteCacheForIds(changed);
  update();
  emit StatusChanged();
  return changed;
}

bool CanvasWidget::ExportViewportSvg(const QString& path) const {
  if (path.isEmpty()) {
    return false;
  }
  try {
    std::vector<localroute::Id> hi(highlighted_conns_.begin(),
                                   highlighted_conns_.end());
    ActiveView().ExportRegionToSvg(path.toStdString(), WorldViewportRect(), hi);
    return true;
  } catch (...) {
    return false;
  }
}

bool CanvasWidget::Undo() {
  if (drag_kind_ != DragKind::kNone) {
    CommitActiveDrag();
  }
  if (undo_stack_.empty()) {
    return false;
  }
  EditCommand cmd = std::move(undo_stack_.back());
  undo_stack_.pop_back();

  QElapsedTimer timer;
  timer.start();
  const auto& view = ActiveView();
  switch (cmd.kind) {
    case EditCommand::Kind::kMoveBlocks: {
      std::vector<std::pair<localroute::Id, localroute::Rect>> live;
      for (const auto& kv : cmd.before_rects) {
        if (view.all_blocks().count(kv.first)) {
          live.push_back(kv);
        }
      }
      ApplyBlockMovesDelta(live);
      if (mode_ == RouteMode::kAsync && async_router_) {
        async_router_->Settle();
      }
      break;
    }
    case EditCommand::Kind::kAddItems: {
      if (cmd.after_routes.empty()) {
        for (const auto& c : cmd.conns) {
          if (const auto rit = view.all_routes().find(c.id);
              rit != view.all_routes().end()) {
            cmd.after_routes.emplace_back(c.id, rit->second);
          }
        }
      }
      for (const auto& c : cmd.conns) {
        highlighted_conns_.erase(c.id);
        RemoveConnectorIncremental(c.id);
      }
      for (const auto& b : cmd.blocks) {
        selected_blocks_.erase(b.id);
        RemoveBlockIncremental(b.id);
      }
      break;
    }
    case EditCommand::Kind::kDeleteItems: {
      for (const auto& b : cmd.blocks) {
        AddBlockIncremental(b);
      }
      std::unordered_map<localroute::Id, const localroute::Route*> saved;
      for (const auto& kv : cmd.before_routes) {
        saved.emplace(kv.first, &kv.second);
      }
      for (const auto& c : cmd.conns) {
        const auto sit = saved.find(c.id);
        AddConnectorIncremental(c, sit != saved.end() ? sit->second : nullptr);
      }
      break;
    }
    case EditCommand::Kind::kUpdatePins: {
      if (view.all_blocks().count(cmd.pin_block_id)) {
        std::vector<localroute::Id> surviving;
        if (mode_ == RouteMode::kSync && sync_router_) {
          surviving = sync_router_->UpdateBlockPins(cmd.pin_block_id,
                                                    cmd.old_rect, cmd.old_pins);
        } else if (mode_ == RouteMode::kAsync && async_router_) {
          surviving = async_router_->UpdateBlockPins(
              cmd.pin_block_id, cmd.old_rect, cmd.old_pins);
        }
        std::unordered_map<localroute::Id, const localroute::Route*> saved;
        for (const auto& kv : cmd.before_routes) {
          saved.emplace(kv.first, &kv.second);
        }
        for (const auto& c : cmd.conns) {
          const auto sit = saved.find(c.id);
          AddConnectorIncremental(c,
                                  sit != saved.end() ? sit->second : nullptr);
        }
        std::vector<localroute::Id> restored_ids = surviving;
        for (localroute::Id cid : surviving) {
          if (const auto sit = saved.find(cid);
              sit != saved.end() &&
              sit->second->status != localroute::Status::kPending &&
              !sit->second->points.empty()) {
            if (mode_ == RouteMode::kSync && sync_router_) {
              sync_router_->RestoreRoute(cid, *sit->second);
            } else if (mode_ == RouteMode::kAsync && async_router_) {
              async_router_->RestoreRoute(cid, *sit->second);
            }
          } else if (mode_ == RouteMode::kSync && sync_router_) {
            sync_router_->RouteConnector(cid);
          }
        }
        UpdateRouteCacheForIds(restored_ids);
      }
      break;
    }
    case EditCommand::Kind::kModifyRoutes: {
      RestoreRoutesBatch(cmd.before_routes);
      break;
    }
  }

  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  redo_stack_.push_back(std::move(cmd));
  RefreshAfterIncrementalEdit();
  return true;
}

bool CanvasWidget::Redo() {
  if (drag_kind_ != DragKind::kNone) {
    CommitActiveDrag();
  }
  if (redo_stack_.empty()) {
    return false;
  }
  EditCommand cmd = std::move(redo_stack_.back());
  redo_stack_.pop_back();

  QElapsedTimer timer;
  timer.start();
  const auto& view = ActiveView();
  switch (cmd.kind) {
    case EditCommand::Kind::kMoveBlocks: {
      std::vector<std::pair<localroute::Id, localroute::Rect>> live;
      for (const auto& kv : cmd.after_rects) {
        if (view.all_blocks().count(kv.first)) {
          live.push_back(kv);
        }
      }
      ApplyBlockMovesDelta(live);
      if (mode_ == RouteMode::kAsync && async_router_) {
        async_router_->Settle();
      }
      break;
    }
    case EditCommand::Kind::kAddItems: {
      for (const auto& b : cmd.blocks) {
        AddBlockIncremental(b);
      }
      std::unordered_map<localroute::Id, const localroute::Route*> saved;
      for (const auto& kv : cmd.after_routes) {
        saved.emplace(kv.first, &kv.second);
      }
      for (const auto& c : cmd.conns) {
        const auto sit = saved.find(c.id);
        AddConnectorIncremental(c, sit != saved.end() ? sit->second : nullptr);
      }
      break;
    }
    case EditCommand::Kind::kDeleteItems: {
      for (const auto& c : cmd.conns) {
        highlighted_conns_.erase(c.id);
        RemoveConnectorIncremental(c.id);
      }
      for (const auto& b : cmd.blocks) {
        selected_blocks_.erase(b.id);
        RemoveBlockIncremental(b.id);
      }
      break;
    }
    case EditCommand::Kind::kUpdatePins: {
      if (view.all_blocks().count(cmd.pin_block_id)) {
        std::vector<localroute::Id> surviving;
        if (mode_ == RouteMode::kSync && sync_router_) {
          surviving = sync_router_->UpdateBlockPins(cmd.pin_block_id,
                                                    cmd.new_rect, cmd.new_pins);
          const auto changed =
              sync_router_->RerouteAffected({cmd.pin_block_id});
          UpdateRouteCacheForIds(changed);
        } else if (mode_ == RouteMode::kAsync && async_router_) {
          surviving = async_router_->UpdateBlockPins(
              cmd.pin_block_id, cmd.new_rect, cmd.new_pins);
          UpdateRouteCacheForIds(surviving);
        }
        for (const auto& c : cmd.conns) {
          highlighted_conns_.erase(c.id);
          RemoveRouteCacheEntry(c.id);
        }
      }
      break;
    }
    case EditCommand::Kind::kModifyRoutes: {
      RestoreRoutesBatch(cmd.after_routes);
      break;
    }
  }

  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  undo_stack_.push_back(std::move(cmd));
  while (undo_stack_.size() > 100) {
    undo_stack_.pop_front();
  }
  RefreshAfterIncrementalEdit();
  return true;
}

void CanvasWidget::RouteAll() {
  if (drag_kind_ != DragKind::kNone) {
    CommitActiveDrag();
  }
  undo_stack_.clear();
  redo_stack_.clear();
  QElapsedTimer timer;
  timer.start();
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->RouteAllParallel();
    route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Prioritize(WorldViewportRect(), std::vector<localroute::Id>(
                                                       selected_blocks_.begin(),
                                                       selected_blocks_.end()));
    async_router_->StartAll();
    route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
    EnsureAsyncTimerRunning();
  }
  RecordRouteSample(route_time_ms_);
  RebuildRouteCache();
  update();
  emit StatusChanged();
}

void CanvasWidget::FitAll() {
  RefreshWorldBounds();
  const double bw = std::max(1.0, world_bounds_.r - world_bounds_.l);
  const double bh = std::max(1.0, world_bounds_.b - world_bounds_.t);
  const double vw = std::max(100.0, static_cast<double>(width()) - 40.0);
  const double vh = std::max(100.0, static_cast<double>(height()) - 40.0);
  zoom_ = std::clamp(std::min(vw / bw, vh / bh), 0.05, 4.0);
  const double cx = (world_bounds_.l + world_bounds_.r) * 0.5;
  const double cy = (world_bounds_.t + world_bounds_.b) * 0.5;
  pan_offset_ =
      QPointF(width() * 0.5 - cx * zoom_, height() * 0.5 - cy * zoom_);
  UpdateViewportPriority();
  update();
  emit StatusChanged();
}

void CanvasWidget::ResetLocalView() {
  zoom_ = 1.0;
  const auto& view = ActiveView();
  const auto& blocks = view.all_blocks();
  bool has_sel = false;
  double min_x = std::numeric_limits<double>::max();
  double min_y = std::numeric_limits<double>::max();
  double max_x = std::numeric_limits<double>::lowest();
  double max_y = std::numeric_limits<double>::lowest();
  for (localroute::Id bid : selected_blocks_) {
    const auto it = blocks.find(bid);
    if (it == blocks.end()) {
      continue;
    }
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
  update();
  emit StatusChanged();
}

localroute::Id CanvasWidget::AddBlockFromTemplate(const BlockTemplate& tmpl,
                                                  QPointF world_center) {
  const localroute::Id new_id = next_block_id_++;
  const double min_h = std::max(
      tmpl.height, std::max(tmpl.left_pins, tmpl.right_pins) * 20.0 + 16.0);
  const double min_w = std::max(
      tmpl.width, std::max(tmpl.top_pins, tmpl.bottom_pins) * 24.0 + 20.0);
  const localroute::Rect rect{
      world_center.x() - min_w * 0.5, world_center.y() - min_h * 0.5,
      world_center.x() + min_w * 0.5, world_center.y() + min_h * 0.5};
  localroute::Block blk{new_id, rect,
                        BuildPinsForCounts(tmpl.left_pins, tmpl.right_pins,
                                           tmpl.top_pins, tmpl.bottom_pins)};

  selected_blocks_.clear();
  selected_blocks_.insert(new_id);
  highlighted_conns_.clear();

  QElapsedTimer timer;
  timer.start();
  EditCommand cmd;
  cmd.kind = EditCommand::Kind::kAddItems;
  cmd.blocks.push_back(blk);
  AddBlockIncremental(std::move(blk));
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  PushUndoCommand(std::move(cmd));
  RefreshAfterIncrementalEdit();
  return new_id;
}

localroute::Id CanvasWidget::SpawnBlockAtCenter(const BlockTemplate& tmpl) {
  QPointF center = ScreenToWorld(QPointF(width() * 0.5, height() * 0.5));
  const double jitter = static_cast<double>((next_block_id_ % 5) * 18) - 36.0;
  center += QPointF(jitter, jitter);
  return AddBlockFromTemplate(tmpl, center);
}

bool CanvasWidget::GetSelectedBlockPorts(localroute::Id* block_id, int* left,
                                         int* right, int* top,
                                         int* bottom) const {
  if (selected_blocks_.size() != 1) {
    return false;
  }
  const localroute::Id id = *selected_blocks_.begin();
  const auto& blocks = ActiveView().all_blocks();
  const auto it = blocks.find(id);
  if (it == blocks.end()) {
    return false;
  }
  int l = 0;
  int r = 0;
  int t = 0;
  int b = 0;
  for (const auto& p : it->second.pins) {
    switch (ClassifyPinSide(p)) {
      case PinSide::kLeft:
        ++l;
        break;
      case PinSide::kRight:
        ++r;
        break;
      case PinSide::kTop:
        ++t;
        break;
      case PinSide::kBottom:
        ++b;
        break;
    }
  }
  if (block_id) {
    *block_id = id;
  }
  if (left) {
    *left = l;
  }
  if (right) {
    *right = r;
  }
  if (top) {
    *top = t;
  }
  if (bottom) {
    *bottom = b;
  }
  return true;
}

void CanvasWidget::SetSelectedBlockPorts(int left, int right, int top,
                                         int bottom) {
  if (selected_blocks_.size() != 1) {
    return;
  }
  SetBlockPorts(*selected_blocks_.begin(), left, right, top, bottom);
}

void CanvasWidget::SetBlockPorts(localroute::Id block_id, int left, int right,
                                 int top, int bottom) {
  left = std::clamp(left, 0, 16);
  right = std::clamp(right, 0, 16);
  top = std::clamp(top, 0, 8);
  bottom = std::clamp(bottom, 0, 8);

  const auto& view = ActiveView();
  if (!view.all_blocks().count(block_id)) {
    return;
  }

  const localroute::Block old_blk = view.block(block_id);
  const double cur_w = old_blk.rect.r - old_blk.rect.l;
  const double cur_h = old_blk.rect.b - old_blk.rect.t;
  const double cx = (old_blk.rect.l + old_blk.rect.r) * 0.5;
  const double cy = (old_blk.rect.t + old_blk.rect.b) * 0.5;
  const double new_h = std::max(cur_h, std::max(left, right) * 20.0 + 16.0);
  const double new_w = std::max(cur_w, std::max(top, bottom) * 24.0 + 20.0);
  const localroute::Rect new_rect{cx - new_w * 0.5, cy - new_h * 0.5,
                                  cx + new_w * 0.5, cy + new_h * 0.5};
  std::vector<localroute::Pin> new_pins =
      BuildPinsForCounts(left, right, top, bottom);
  std::unordered_set<localroute::Id> new_pin_ids;
  for (const auto& p : new_pins) {
    new_pin_ids.insert(p.id);
  }

  EditCommand cmd;
  cmd.kind = EditCommand::Kind::kUpdatePins;
  cmd.pin_block_id = block_id;
  cmd.old_rect = old_blk.rect;
  cmd.new_rect = new_rect;
  cmd.old_pins = old_blk.pins;
  cmd.new_pins = new_pins;

  std::vector<localroute::Id> removed_cids;
  const auto& all_conns = view.all_conns();
  const auto& all_routes = view.all_routes();
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto cit = all_conns.find(cid);
    if (cit == all_conns.end()) {
      continue;
    }
    const localroute::Conn& c = cit->second;
    if (const auto rit = all_routes.find(cid); rit != all_routes.end()) {
      cmd.before_routes.emplace_back(cid, rit->second);
    }
    if ((c.src == block_id && !new_pin_ids.count(c.sp)) ||
        (c.dst == block_id && !new_pin_ids.count(c.dp))) {
      cmd.conns.push_back(c);
      removed_cids.push_back(cid);
    }
  }

  QElapsedTimer timer;
  timer.start();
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
  for (localroute::Id cid : removed_cids) {
    highlighted_conns_.erase(cid);
    RemoveRouteCacheEntry(cid);
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  PushUndoCommand(std::move(cmd));

  RefreshAfterIncrementalEdit();
}

localroute::Id CanvasWidget::AddWire(localroute::Id src_block,
                                     localroute::Id src_pin,
                                     localroute::Id dst_block,
                                     localroute::Id dst_pin) {
  const localroute::Id new_cid = next_conn_id_++;
  const localroute::Conn conn{new_cid, src_block, src_pin, dst_block, dst_pin};
  selected_blocks_.clear();
  highlighted_conns_.clear();
  highlighted_conns_.insert(new_cid);

  QElapsedTimer timer;
  timer.start();
  AddConnectorIncremental(conn);
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);

  EditCommand cmd;
  cmd.kind = EditCommand::Kind::kAddItems;
  cmd.conns.push_back(conn);
  if (const auto rit = ActiveView().all_routes().find(new_cid);
      rit != ActiveView().all_routes().end()) {
    cmd.after_routes.emplace_back(new_cid, rit->second);
  }
  PushUndoCommand(std::move(cmd));
  RefreshAfterIncrementalEdit();
  return new_cid;
}

void CanvasWidget::DeleteSelection() {
  if (drag_kind_ != DragKind::kNone) {
    CommitActiveDrag();
  }
  if (selected_blocks_.empty() && highlighted_conns_.empty()) {
    return;
  }
  const auto& view = ActiveView();
  const std::vector<localroute::Id> to_del_blocks(selected_blocks_.begin(),
                                                  selected_blocks_.end());
  const std::vector<localroute::Id> to_del_conns(highlighted_conns_.begin(),
                                                 highlighted_conns_.end());
  EditCommand cmd;
  cmd.kind = EditCommand::Kind::kDeleteItems;
  std::unordered_set<localroute::Id> seen_conns;
  auto record_conn = [&](localroute::Id cid) {
    if (seen_conns.insert(cid).second && view.all_conns().count(cid)) {
      cmd.conns.push_back(view.all_conns().at(cid));
      if (const auto rit = view.all_routes().find(cid);
          rit != view.all_routes().end()) {
        cmd.before_routes.emplace_back(cid, rit->second);
      }
    }
  };
  for (localroute::Id bid : to_del_blocks) {
    if (!view.all_blocks().count(bid)) {
      continue;
    }
    cmd.blocks.push_back(view.block(bid));
    for (localroute::Id cid : view.adjacent_conns(bid)) {
      record_conn(cid);
    }
  }
  for (localroute::Id cid : to_del_conns) {
    record_conn(cid);
  }

  selected_blocks_.clear();
  highlighted_conns_.clear();

  QElapsedTimer timer;
  timer.start();
  for (localroute::Id bid : to_del_blocks) {
    RemoveBlockIncremental(bid);
  }
  for (localroute::Id cid : to_del_conns) {
    if (ActiveView().all_conns().count(cid)) {
      RemoveConnectorIncremental(cid);
    }
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  if (!cmd.blocks.empty() || !cmd.conns.empty()) {
    PushUndoCommand(std::move(cmd));
  }
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::ClearBlockWires(localroute::Id block_id) {
  const auto& view = ActiveView();
  if (!view.all_blocks().count(block_id)) {
    return;
  }
  const std::vector<localroute::Id> conns = view.adjacent_conns(block_id);
  if (conns.empty()) {
    return;
  }
  EditCommand cmd;
  cmd.kind = EditCommand::Kind::kDeleteItems;
  for (localroute::Id cid : conns) {
    if (view.all_conns().count(cid)) {
      cmd.conns.push_back(view.all_conns().at(cid));
      if (const auto rit = view.all_routes().find(cid);
          rit != view.all_routes().end()) {
        cmd.before_routes.emplace_back(cid, rit->second);
      }
    }
  }
  for (localroute::Id cid : conns) {
    highlighted_conns_.erase(cid);
  }

  QElapsedTimer timer;
  timer.start();
  for (localroute::Id cid : conns) {
    RemoveConnectorIncremental(cid);
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  PushUndoCommand(std::move(cmd));
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::FillCachedRouteEntry(
    const localroute::Conn& c,
    const std::unordered_map<localroute::Id, localroute::Block>& blocks,
    const std::unordered_map<localroute::Id, localroute::Route>& routes,
    CachedRoute* entry) {
  const auto rit = routes.find(c.id);
  if (rit == routes.end() ||
      rit->second.status == localroute::Status::kPending ||
      rit->second.points.empty()) {
    entry->status = localroute::Status::kPending;
    entry->bounds = localroute::Box(PinPos(blocks.at(c.src), c.sp),
                                    PinPos(blocks.at(c.dst), c.dp));
  } else {
    entry->status = rit->second.status;
    entry->bounds = PointsBounds(rit->second.points);
  }
}

void CanvasWidget::AddPinConnectionRef(localroute::Id block_id,
                                       localroute::Id pin_id) {
  connected_pins_by_block_[block_id].push_back(pin_id);
}

void CanvasWidget::RemovePinConnectionRef(localroute::Id block_id,
                                          localroute::Id pin_id) {
  const auto it = connected_pins_by_block_.find(block_id);
  if (it == connected_pins_by_block_.end()) {
    return;
  }
  auto& pins = it->second;
  const auto pit = std::find(pins.begin(), pins.end(), pin_id);
  if (pit != pins.end()) {
    *pit = pins.back();
    pins.pop_back();
  }
  if (pins.empty()) {
    connected_pins_by_block_.erase(it);
  }
}

void CanvasWidget::AddRouteCacheEntry(localroute::Id conn_id) {
  if (route_cache_index_.count(conn_id)) {
    UpdateRouteCacheForIds({conn_id});
    return;
  }
  const auto& view = ActiveView();
  const auto cit = view.all_conns().find(conn_id);
  if (cit == view.all_conns().end()) {
    return;
  }
  CachedRoute entry;
  entry.id = conn_id;
  entry.src = cit->second.src;
  entry.sp = cit->second.sp;
  entry.dst = cit->second.dst;
  entry.dp = cit->second.dp;
  FillCachedRouteEntry(cit->second, view.all_blocks(), view.all_routes(),
                       &entry);
  AddPinConnectionRef(entry.src, entry.sp);
  AddPinConnectionRef(entry.dst, entry.dp);
  ++status_counts_[static_cast<std::size_t>(entry.status)];
  route_cache_index_.emplace(conn_id, route_cache_.size());
  route_cache_.push_back(entry);
}

void CanvasWidget::RemoveRouteCacheEntry(localroute::Id conn_id) {
  const auto it = route_cache_index_.find(conn_id);
  if (it == route_cache_index_.end()) {
    return;
  }
  const std::size_t idx = it->second;
  const CachedRoute removed = route_cache_[idx];
  RemovePinConnectionRef(removed.src, removed.sp);
  RemovePinConnectionRef(removed.dst, removed.dp);
  --status_counts_[static_cast<std::size_t>(removed.status)];
  const std::size_t last = route_cache_.size() - 1;
  if (idx != last) {
    route_cache_[idx] = route_cache_[last];
    route_cache_index_[route_cache_[idx].id] = idx;
  }
  route_cache_.pop_back();
  route_cache_index_.erase(it);
}

void CanvasWidget::RebuildRouteCache() {
  const auto& view = ActiveView();
  const auto& conns = view.all_conns();
  const auto& routes = view.all_routes();
  const auto& blocks = view.all_blocks();

  route_cache_.clear();
  route_cache_.reserve(conns.size());
  route_cache_index_.clear();
  route_cache_index_.reserve(conns.size());
  connected_pins_by_block_.clear();
  connected_pins_by_block_.reserve(blocks.size());
  status_counts_.fill(0);

  for (const auto& kv : conns) {
    CachedRoute entry;
    entry.id = kv.second.id;
    entry.src = kv.second.src;
    entry.sp = kv.second.sp;
    entry.dst = kv.second.dst;
    entry.dp = kv.second.dp;
    FillCachedRouteEntry(kv.second, blocks, routes, &entry);
    AddPinConnectionRef(entry.src, entry.sp);
    AddPinConnectionRef(entry.dst, entry.dp);
    ++status_counts_[static_cast<std::size_t>(entry.status)];
    route_cache_index_.emplace(kv.second.id, route_cache_.size());
    route_cache_.push_back(entry);
  }
}

void CanvasWidget::UpdateRouteCacheForIds(
    const std::vector<localroute::Id>& ids) {
  const auto& view = ActiveView();
  const auto& routes = view.all_routes();
  const auto& conns = view.all_conns();
  const auto& blocks = view.all_blocks();

  for (localroute::Id id : ids) {
    const auto idx_it = route_cache_index_.find(id);
    if (idx_it == route_cache_index_.end()) {
      continue;
    }
    CachedRoute& entry = route_cache_[idx_it->second];
    --status_counts_[static_cast<std::size_t>(entry.status)];
    FillCachedRouteEntry(conns.at(id), blocks, routes, &entry);
    ++status_counts_[static_cast<std::size_t>(entry.status)];
  }
}

void CanvasWidget::UpdateRouteBoundsFromBlock(localroute::Id block_id) {
  const auto& view = ActiveView();
  const auto& conns = view.all_conns();
  const auto& blocks = view.all_blocks();
  const auto& routes = view.all_routes();
  for (localroute::Id cid : view.adjacent_conns(block_id)) {
    const auto idx_it = route_cache_index_.find(cid);
    if (idx_it == route_cache_index_.end()) {
      continue;
    }
    CachedRoute& entry = route_cache_[idx_it->second];
    --status_counts_[static_cast<std::size_t>(entry.status)];
    FillCachedRouteEntry(conns.at(cid), blocks, routes, &entry);
    ++status_counts_[static_cast<std::size_t>(entry.status)];
  }
}

void CanvasWidget::RecordRouteSample(double ms) {
  route_samples_ms_.push_back(ms);
  if (route_samples_ms_.size() > 100) {
    route_samples_ms_.pop_front();
  }
}

double CanvasWidget::RouteP99Ms() const {
  if (route_samples_ms_.empty()) {
    return 0.0;
  }
  std::vector<double> tmp(route_samples_ms_.begin(), route_samples_ms_.end());
  std::sort(tmp.begin(), tmp.end());
  const std::size_t idx =
      static_cast<std::size_t>(std::ceil(0.99 * tmp.size())) - 1;
  return tmp[std::min(idx, tmp.size() - 1)];
}

void CanvasWidget::UpdateViewportPriority() {
  if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Prioritize(WorldViewportRect(), std::vector<localroute::Id>(
                                                       selected_blocks_.begin(),
                                                       selected_blocks_.end()));
  }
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

localroute::Id CanvasWidget::HitTestBlock(const QPointF& world_pos) const {
  const auto& view = ActiveView();
  const localroute::Rect probe{world_pos.x() - 1.0, world_pos.y() - 1.0,
                               world_pos.x() + 1.0, world_pos.y() + 1.0};
  const auto ids = view.QueryBlocks(probe);
  for (auto it = ids.rbegin(); it != ids.rend(); ++it) {
    const auto& r = view.block(*it).rect;
    if (world_pos.x() >= r.l && world_pos.x() <= r.r && world_pos.y() >= r.t &&
        world_pos.y() <= r.b) {
      return *it;
    }
  }
  return std::numeric_limits<localroute::Id>::max();
}

CanvasWidget::PinHit CanvasWidget::HitTestPin(const QPointF& screen_pos,
                                              double max_px) const {
  if (zoom_ < 0.25) {
    return PinHit{};
  }
  const QPointF world_pos = ScreenToWorld(screen_pos);
  const double pad = max_px / zoom_ + 4.0;
  const localroute::Rect probe{world_pos.x() - pad, world_pos.y() - pad,
                               world_pos.x() + pad, world_pos.y() + pad};
  const auto& view = ActiveView();
  const double chev_scale = 1.0 / std::clamp(zoom_, 0.65, 1.0);
  const double chev_mid = 2.75 * chev_scale;
  PinHit best;
  double best_dist_sq = max_px * max_px;
  for (localroute::Id bid : view.QueryBlocks(probe)) {
    const auto& b = view.block(bid);
    for (const auto& p : b.pins) {
      const localroute::Point wp = PinPos(b, p.id);
      const localroute::Point out = PinOutwardNormal(ClassifyPinSide(p));
      const QPointF sp = WorldToScreen(QPointF(wp.x, wp.y));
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

bool CanvasWidget::HitTestWire(const QPointF& screen_pos,
                               localroute::Id* out_conn_id) const {
  const QPointF world_pos = ScreenToWorld(screen_pos);
  const double tol_world = 7.0 / zoom_;
  const double tol_sq = 49.0;  // 7px in screen space
  const localroute::Rect probe{
      world_pos.x() - tol_world, world_pos.y() - tol_world,
      world_pos.x() + tol_world, world_pos.y() + tol_world};
  const auto& view = ActiveView();
  const auto& routes = view.all_routes();
  for (const auto& entry : route_cache_) {
    if (!entry.bounds.Intersects(probe)) {
      continue;
    }
    std::vector<localroute::Point> pts;
    const auto rit = routes.find(entry.id);
    if (rit == routes.end() ||
        rit->second.status == localroute::Status::kPending ||
        rit->second.points.empty()) {
      pts = view.Preview(entry.id);
    } else {
      pts = rit->second.points;
    }
    for (std::size_t j = 1; j < pts.size(); ++j) {
      const QPointF a = WorldToScreen(QPointF(pts[j - 1].x, pts[j - 1].y));
      const QPointF b = WorldToScreen(QPointF(pts[j].x, pts[j].y));
      if (PointToSegDistSq(screen_pos, a, b) <= tol_sq) {
        if (out_conn_id) {
          *out_conn_id = entry.id;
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
  if (zoom_ < 0.25) {
    return false;
  }
  const QPointF world_pos = ScreenToWorld(screen_pos);
  const double tol_world = 5.0 / zoom_;
  const double tol_sq = 25.0;  // 5px in screen space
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

  for (const auto& entry : route_cache_) {
    if (!entry.bounds.Intersects(probe) ||
        entry.status == localroute::Status::kPending) {
      continue;
    }
    const auto rit = routes.find(entry.id);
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
          best_cid = entry.id;
          best_idx = j;
          best_vert = std::abs(p0.x - p1.x) <= std::abs(p0.y - p1.y);
        }
      }
    }
  }
  if (!found) {
    return false;
  }
  if (out_conn_id) {
    *out_conn_id = best_cid;
  }
  if (out_seg_index) {
    *out_seg_index = best_idx;
  }
  if (out_is_vertical) {
    *out_is_vertical = best_vert;
  }
  return true;
}

void CanvasWidget::StepSmokeDrag(const std::vector<localroute::Id>& ids,
                                 double dx, double dy) {
  if (ids.empty()) {
    return;
  }
  const auto& view = ActiveView();
  std::vector<std::pair<localroute::Id, localroute::Rect>> before;
  std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
  before.reserve(ids.size());
  moves.reserve(ids.size());
  for (localroute::Id id : ids) {
    const localroute::Rect r = view.block(id).rect;
    before.emplace_back(id, r);
    moves.push_back({id, {r.l + dx, r.t + dy, r.r + dx, r.b + dy}});
  }
  QElapsedTimer timer;
  timer.start();
  ApplyBlockMovesDelta(moves);
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);

  EditCommand cmd;
  cmd.kind = EditCommand::Kind::kMoveBlocks;
  cmd.before_rects = std::move(before);
  cmd.after_rects = std::move(moves);
  PushUndoCommand(std::move(cmd));
  emit StatusChanged();
}

bool CanvasWidget::StepSmokeSegmentDrag(localroute::Id conn_id,
                                        std::size_t seg_index,
                                        double new_coord) {
  QElapsedTimer timer;
  timer.start();
  bool ok = false;
  std::vector<localroute::Id> changed;
  if (mode_ == RouteMode::kSync && sync_router_) {
    ok =
        sync_router_->MoveRouteSegment(conn_id, seg_index, new_coord, &changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    ok = async_router_->MoveRouteSegment(conn_id, seg_index, new_coord,
                                         &changed);
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  if (ok) {
    UpdateRouteCacheForIds(
        changed.empty() ? std::vector<localroute::Id>{conn_id} : changed);
    update();
    emit StatusChanged();
  }
  return ok;
}

std::vector<localroute::Id> CanvasWidget::StepSmokeAutoRoute(
    const std::vector<localroute::Id>& conn_ids) {
  QElapsedTimer timer;
  timer.start();
  std::vector<localroute::Id> changed;
  if (mode_ == RouteMode::kSync && sync_router_) {
    changed = sync_router_->AutoRouteConnectors(conn_ids);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    changed = async_router_->AutoRouteConnectors(conn_ids);
  }
  route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(route_time_ms_);
  UpdateRouteCacheForIds(changed);
  update();
  emit StatusChanged();
  return changed;
}

double CanvasWidget::StepSmokeUndo(bool* ok_out) {
  QElapsedTimer timer;
  timer.start();
  const bool ok = Undo();
  const double ms = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  if (ok_out) {
    *ok_out = ok;
  }
  return ms;
}

double CanvasWidget::StepSmokeRedo(bool* ok_out) {
  QElapsedTimer timer;
  timer.start();
  const bool ok = Redo();
  const double ms = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  if (ok_out) {
    *ok_out = ok;
  }
  return ms;
}

void CanvasWidget::StepSmokeSelectBlocks(
    const std::vector<localroute::Id>& ids) {
  selected_blocks_.clear();
  highlighted_conns_.clear();
  const auto& view = ActiveView();
  for (localroute::Id id : ids) {
    if (view.all_blocks().count(id)) {
      selected_blocks_.insert(id);
    }
  }
  UpdateViewportPriority();
  update();
  emit SelectionChanged();
}

void CanvasWidget::StepSmokeMousePress(QPointF world_pos,
                                       Qt::MouseButton button,
                                       Qt::KeyboardModifiers mods) {
  const QPointF screen_pos = WorldToScreen(world_pos);
  QMouseEvent ev(QEvent::MouseButtonPress, screen_pos, button, button, mods);
  mousePressEvent(&ev);
}

void CanvasWidget::StepSmokeMouseMove(QPointF world_pos,
                                      Qt::KeyboardModifiers mods) {
  const QPointF screen_pos = WorldToScreen(world_pos);
  const Qt::MouseButtons btns =
      (drag_kind_ == DragKind::kNone) ? Qt::NoButton : Qt::LeftButton;
  QMouseEvent ev(QEvent::MouseMove, screen_pos, Qt::NoButton, btns, mods);
  mouseMoveEvent(&ev);
}

void CanvasWidget::StepSmokeMouseRelease(QPointF world_pos,
                                         Qt::MouseButton button,
                                         Qt::KeyboardModifiers mods) {
  const QPointF screen_pos = WorldToScreen(world_pos);
  QMouseEvent ev(QEvent::MouseButtonRelease, screen_pos, button, Qt::NoButton,
                 mods);
  mouseReleaseEvent(&ev);
}

void CanvasWidget::StepSmokeKeyPress(int key, Qt::KeyboardModifiers mods) {
  QKeyEvent ev(QEvent::KeyPress, key, mods);
  keyPressEvent(&ev);
}

void CanvasWidget::StepSmokeFocusOut() {
  QFocusEvent ev(QEvent::FocusOut);
  focusOutEvent(&ev);
}

void CanvasWidget::StepSmokeContextMenu(QPointF world_pos) {
  const QPoint screen_pos = WorldToScreen(world_pos).toPoint();
  QContextMenuEvent ev(QContextMenuEvent::Mouse, screen_pos,
                       mapToGlobal(screen_pos));
  contextMenuEvent(&ev);
}

bool CanvasWidget::StepSmokeHitTestWire(QPointF world_pos,
                                        localroute::Id* out_conn_id) const {
  return HitTestWire(WorldToScreen(world_pos), out_conn_id);
}

localroute::Rect CanvasWidget::StepSmokeCachedRouteBounds(
    localroute::Id conn_id) const {
  const auto it = route_cache_index_.find(conn_id);
  if (it == route_cache_index_.end() || it->second >= route_cache_.size()) {
    return {0, 0, 0, 0};
  }
  return route_cache_[it->second].bounds;
}

void CanvasWidget::FinishSegmentDrag() {
  drag_kind_ = DragKind::kNone;
  active_guides_.clear();
  setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);

  EditCommand cmd;
  cmd.kind = EditCommand::Kind::kModifyRoutes;
  const auto& all_routes = ActiveView().all_routes();
  for (const auto& kv : seg_drag_before_routes_) {
    const auto rit = all_routes.find(kv.first);
    if (rit != all_routes.end() &&
        (!(rit->second.points == kv.second.points) ||
         rit->second.status != kv.second.status ||
         rit->second.user_modified != kv.second.user_modified)) {
      cmd.before_routes.push_back(kv);
      cmd.after_routes.emplace_back(kv.first, rit->second);
    }
  }
  seg_drag_before_routes_.clear();
  if (!cmd.after_routes.empty()) {
    PushUndoCommand(std::move(cmd));
  }

  update();
  emit StatusChanged();
}

void CanvasWidget::FinishBlockDrag() {
  drag_kind_ = DragKind::kNone;
  active_guides_.clear();
  setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
  if (ctrl_dup_armed_) {
    ctrl_dup_armed_ = false;
    drag_initial_rects_.clear();
    dup_prev_selected_blocks_.clear();
    highlighted_conns_.clear();
    if (ctrl_click_was_selected_) {
      selected_blocks_.erase(ctrl_click_block_);
    } else {
      selected_blocks_.insert(ctrl_click_block_);
    }
    UpdateViewportPriority();
    update();
    emit SelectionChanged();
    return;
  }

  if (mode_ == RouteMode::kSync && sync_router_) {
    std::vector<localroute::Id> moved_ids;
    for (const auto& kv : drag_initial_rects_) {
      moved_ids.push_back(kv.first);
    }
    QElapsedTimer timer;
    timer.start();
    const auto changed = sync_router_->RerouteAffected(moved_ids, true);
    route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
    RecordRouteSample(route_time_ms_);
    UpdateRouteCacheForIds(changed);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Settle();
    EnsureAsyncTimerRunning();
  }

  const auto& view = ActiveView();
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
    PushUndoCommand(std::move(pending_dup_cmd_));
    pending_dup_cmd_ = EditCommand{};
  } else {
    EditCommand move_cmd;
    move_cmd.kind = EditCommand::Kind::kMoveBlocks;
    bool any_moved = false;
    for (const auto& kv : drag_initial_rects_) {
      if (!view.all_blocks().count(kv.first)) {
        continue;
      }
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
    if (any_moved) {
      PushUndoCommand(std::move(move_cmd));
    }
  }

  drag_initial_rects_.clear();
  RefreshWorldBounds();
  update();
  emit StatusChanged();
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
    case DragKind::kWiring:
      drag_kind_ = DragKind::kNone;
      wire_src_ = PinHit{};
      hover_pin_ = PinHit{};
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      update();
      return;
    case DragKind::kRubberBand:
      drag_kind_ = DragKind::kNone;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      update();
      return;
    case DragKind::kPan:
      drag_kind_ = DragKind::kNone;
      pan_button_ = Qt::NoButton;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
      return;
  }
}

void CanvasWidget::CancelActiveDrag() {
  if (drag_kind_ == DragKind::kNone) {
    return;
  }
  const DragKind kind = drag_kind_;
  drag_kind_ = DragKind::kNone;
  active_guides_.clear();
  setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);

  switch (kind) {
    case DragKind::kNone:
      return;
    case DragKind::kPan:
      pan_button_ = Qt::NoButton;
      return;
    case DragKind::kWiring:
      wire_src_ = PinHit{};
      hover_pin_ = PinHit{};
      update();
      return;
    case DragKind::kRubberBand:
      update();
      return;
    case DragKind::kMoveSegment: {
      RestoreRoutesBatch(seg_drag_before_routes_);
      seg_drag_before_routes_.clear();
      RefreshAfterIncrementalEdit();
      return;
    }
    case DragKind::kMoveBlocks: {
      if (ctrl_dup_armed_) {
        ctrl_dup_armed_ = false;
        drag_initial_rects_.clear();
        dup_prev_selected_blocks_.clear();
        update();
        return;
      }
      if (has_pending_dup_cmd_) {
        has_pending_dup_cmd_ = false;
        for (const auto& c : pending_dup_cmd_.conns) {
          RemoveConnectorIncremental(c.id);
        }
        for (const auto& b : pending_dup_cmd_.blocks) {
          RemoveBlockIncremental(b.id);
        }
        pending_dup_cmd_ = EditCommand{};
        drag_initial_rects_.clear();
        selected_blocks_ = std::move(dup_prev_selected_blocks_);
        dup_prev_selected_blocks_.clear();
        highlighted_conns_.clear();
        RefreshAfterIncrementalEdit();
        return;
      }
      std::vector<std::pair<localroute::Id, localroute::Rect>> restore_moves;
      restore_moves.reserve(drag_initial_rects_.size());
      const auto& view = ActiveView();
      for (const auto& kv : drag_initial_rects_) {
        if (view.all_blocks().count(kv.first)) {
          restore_moves.push_back(kv);
        }
      }
      drag_initial_rects_.clear();
      ApplyBlockMovesDelta(restore_moves);
      if (mode_ == RouteMode::kAsync && async_router_) {
        async_router_->Settle();
      }
      RefreshAfterIncrementalEdit();
      return;
    }
  }
}

void CanvasWidget::OnAsyncTick() {
  if (mode_ != RouteMode::kAsync || !async_router_) {
    return;
  }
  const std::size_t batch_size = (drag_kind_ == DragKind::kMoveBlocks ||
                                  async_router_->PendingCount() <= 256)
                                     ? 128
                                     : 512;
  std::vector<localroute::Id> updated;
  QElapsedTimer timer;
  timer.start();
  std::size_t n = 0;
  if (!SafePollAsync(batch_size, &updated, &n)) {
    emit StatusChanged();
    return;
  }
  const double poll_ms = static_cast<double>(timer.nsecsElapsed()) / 1e6;
  if (n > 0 || !updated.empty()) {
    if (drag_kind_ != DragKind::kMoveBlocks) {
      route_time_ms_ = poll_ms;
      RecordRouteSample(poll_ms);
    }
    UpdateRouteCacheForIds(updated);
    update();
    emit StatusChanged();
  }
  if (!async_router_->NeedsPoll() && drag_kind_ != DragKind::kMoveBlocks) {
    async_timer_.stop();
    emit StatusChanged();
  }
}

void CanvasWidget::wheelEvent(QWheelEvent* event) {
  const QPointF cursor = event->pos();
  const QPointF world_before = ScreenToWorld(cursor);
  const double steps = static_cast<double>(event->angleDelta().y()) / 120.0;
  if (steps == 0.0) {
    return;
  }
  const double factor = std::pow(1.15, steps);
  zoom_ = std::clamp(zoom_ * factor, 0.05, 4.0);
  pan_offset_ = QPointF(cursor.x() - world_before.x() * zoom_,
                        cursor.y() - world_before.y() * zoom_);
  UpdateViewportPriority();
  update();
  emit StatusChanged();
}

void CanvasWidget::mousePressEvent(QMouseEvent* event) {
  if (drag_kind_ != DragKind::kNone) {
    return;
  }
  last_mouse_pos_ = event->pos();
  if (event->button() == Qt::MiddleButton ||
      (event->button() == Qt::LeftButton && space_pressed_)) {
    drag_kind_ = DragKind::kPan;
    pan_button_ = event->button();
    setCursor(Qt::ClosedHandCursor);
    return;
  }
  if (event->button() != Qt::LeftButton) {
    return;
  }

  // 1. Check pin hit first so user can drag wires directly from any port.
  const PinHit pin_hit = HitTestPin(event->pos(), 12.0);
  if (pin_hit.valid) {
    drag_kind_ = DragKind::kWiring;
    wire_src_ = pin_hit;
    drag_start_world_ = QPointF(pin_hit.world_pos.x, pin_hit.world_pos.y);
    drag_current_world_ = drag_start_world_;
    hover_pin_ = PinHit{};
    setCursor(Qt::CrossCursor);
    update();
    return;
  }

  // 2. Check block hit for selection / drag (or Ctrl+Drag duplicate).
  const QPointF world_pos = ScreenToWorld(event->pos());
  const localroute::Id hit = HitTestBlock(world_pos);
  const auto& view = ActiveView();

  if (hit != std::numeric_limits<localroute::Id>::max()) {
    active_guides_.clear();
    drag_initial_rects_.clear();
    if (event->modifiers() & Qt::ControlModifier) {
      ctrl_dup_armed_ = true;
      ctrl_click_block_ = hit;
      ctrl_press_screen_ = event->pos();
      ctrl_click_was_selected_ = selected_blocks_.count(hit) != 0;
      has_pending_dup_cmd_ = false;
      drag_kind_ = DragKind::kMoveBlocks;
      drag_start_world_ = world_pos;
      if (ctrl_click_was_selected_) {
        for (localroute::Id id : selected_blocks_) {
          drag_initial_rects_.emplace(id, view.block(id).rect);
        }
      } else {
        drag_initial_rects_.emplace(hit, view.block(hit).rect);
      }
      return;
    }
    ctrl_dup_armed_ = false;
    has_pending_dup_cmd_ = false;
    if (!selected_blocks_.count(hit)) {
      selected_blocks_.clear();
      selected_blocks_.insert(hit);
    }
    drag_kind_ = DragKind::kMoveBlocks;
    drag_start_world_ = world_pos;
    highlighted_conns_.clear();
    for (localroute::Id id : selected_blocks_) {
      drag_initial_rects_.emplace(id, view.block(id).rect);
    }
    UpdateViewportPriority();
    update();
    emit SelectionChanged();
    return;
  }

  // 3. Check wire segment hit: Ctrl+Drag branches a new fan-out wire from the
  //    existing signal; plain Drag moves the orthogonal segment (and any
  //    collinear same-net shared trunk).
  localroute::Id seg_cid = 0;
  std::size_t seg_idx = 0;
  bool seg_vert = false;
  if (HitTestWireSegment(event->pos(), &seg_cid, &seg_idx, &seg_vert)) {
    const auto cit = view.all_conns().find(seg_cid);
    const auto rit = view.all_routes().find(seg_cid);
    if ((event->modifiers() & Qt::ControlModifier) &&
        cit != view.all_conns().end() && rit != view.all_routes().end() &&
        seg_idx + 1 < rit->second.points.size()) {
      const localroute::Conn& base = cit->second;
      const auto& p0 = rit->second.points[seg_idx];
      const auto& p1 = rit->second.points[seg_idx + 1];
      localroute::Point branch_pt;
      if (seg_vert) {
        branch_pt = {p0.x, std::clamp(world_pos.y(), std::min(p0.y, p1.y),
                                      std::max(p0.y, p1.y))};
      } else {
        branch_pt = {std::clamp(world_pos.x(), std::min(p0.x, p1.x),
                                std::max(p0.x, p1.x)),
                     p0.y};
      }
      drag_kind_ = DragKind::kWiring;
      wire_src_ = {true, base.src, base.sp, branch_pt};
      drag_start_world_ = QPointF(branch_pt.x, branch_pt.y);
      drag_current_world_ = drag_start_world_;
      hover_pin_ = PinHit{};
      setCursor(Qt::CrossCursor);
      update();
      return;
    }

    seg_drag_before_routes_.clear();
    if (cit != view.all_conns().end()) {
      const localroute::Conn& base = cit->second;
      for (localroute::Id sib_cid : view.adjacent_conns(base.src)) {
        const auto scit = view.all_conns().find(sib_cid);
        const auto srit = view.all_routes().find(sib_cid);
        if (scit != view.all_conns().end() && srit != view.all_routes().end() &&
            scit->second.src == base.src && scit->second.sp == base.sp) {
          seg_drag_before_routes_.emplace_back(sib_cid, srit->second);
        }
      }
    }

    selected_blocks_.clear();
    highlighted_conns_.clear();
    highlighted_conns_.insert(seg_cid);
    drag_kind_ = DragKind::kMoveSegment;
    drag_seg_conn_id_ = seg_cid;
    drag_seg_index_ = seg_idx;
    drag_seg_is_vertical_ = seg_vert;
    setCursor(seg_vert ? Qt::SizeHorCursor : Qt::SizeVerCursor);
    update();
    emit SelectionChanged();
    return;
  }

  localroute::Id hit_cid = 0;
  if (!(event->modifiers() & Qt::ControlModifier) &&
      HitTestWire(event->pos(), &hit_cid)) {
    selected_blocks_.clear();
    highlighted_conns_.clear();
    highlighted_conns_.insert(hit_cid);
    update();
    emit SelectionChanged();
    return;
  }

  // 4. Empty space: rubber-band multi-select.
  if (!(event->modifiers() & Qt::ControlModifier)) {
    selected_blocks_.clear();
    highlighted_conns_.clear();
  }
  drag_kind_ = DragKind::kRubberBand;
  drag_start_world_ = world_pos;
  drag_current_world_ = world_pos;
  update();
  emit SelectionChanged();
}

void CanvasWidget::mouseMoveEvent(QMouseEvent* event) {
  const QPointF pos = event->pos();
  if (drag_kind_ == DragKind::kPan) {
    const QPointF delta = pos - last_mouse_pos_;
    last_mouse_pos_ = pos;
    pan_offset_ += delta;
    UpdateViewportPriority();
    update();
    return;
  }
  last_mouse_pos_ = pos;

  if (drag_kind_ == DragKind::kWiring) {
    drag_current_world_ = ScreenToWorld(pos);
    const PinHit target = HitTestPin(pos, 14.0);
    if (target.valid && (target.block_id != wire_src_.block_id ||
                         target.pin_id != wire_src_.pin_id)) {
      hover_pin_ = target;
      drag_current_world_ = QPointF(target.world_pos.x, target.world_pos.y);
    } else {
      hover_pin_ = PinHit{};
    }
    update();
    return;
  }

  if (drag_kind_ == DragKind::kRubberBand) {
    drag_current_world_ = ScreenToWorld(pos);
    update();
    return;
  }

  if (drag_kind_ == DragKind::kMoveSegment) {
    active_guides_.clear();
    const QPointF world_pos = ScreenToWorld(pos);
    double new_coord = drag_seg_is_vertical_ ? world_pos.x() : world_pos.y();

    // Smart Snap during segment drag (align straight with endpoint pins unless
    // Alt is held).
    if (!(event->modifiers() & Qt::AltModifier)) {
      const auto& view = ActiveView();
      const auto cit = view.all_conns().find(drag_seg_conn_id_);
      if (cit != view.all_conns().end()) {
        const localroute::Conn& c = cit->second;
        const localroute::Point a = PinPos(view.block(c.src), c.sp);
        const localroute::Point b = PinPos(view.block(c.dst), c.dp);
        constexpr double kSegSnapTol = 5.0;
        double best_err = kSegSnapTol + 1e-6;
        double snapped = new_coord;
        bool did_snap = false;
        for (const localroute::Point& pt : {a, b}) {
          const double ref = drag_seg_is_vertical_ ? pt.x : pt.y;
          const double err = std::abs(new_coord - ref);
          if (err <= kSegSnapTol && err < best_err) {
            best_err = err;
            snapped = ref;
            did_snap = true;
          }
        }
        if (did_snap) {
          new_coord = snapped;
          double s0 =
              drag_seg_is_vertical_ ? std::min(a.y, b.y) : std::min(a.x, b.x);
          double s1 =
              drag_seg_is_vertical_ ? std::max(a.y, b.y) : std::max(a.x, b.x);
          const auto rit = view.all_routes().find(drag_seg_conn_id_);
          if (rit != view.all_routes().end() &&
              drag_seg_index_ + 1 < rit->second.points.size()) {
            const auto& p0 = rit->second.points[drag_seg_index_];
            const auto& p1 = rit->second.points[drag_seg_index_ + 1];
            if (drag_seg_is_vertical_) {
              s0 = std::min({s0, p0.y, p1.y});
              s1 = std::max({s1, p0.y, p1.y});
            } else {
              s0 = std::min({s0, p0.x, p1.x});
              s1 = std::max({s1, p0.x, p1.x});
            }
          }
          active_guides_.push_back(
              {drag_seg_is_vertical_, new_coord, s0 - 24.0, s1 + 24.0});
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
      if (ok) {
        EnsureAsyncTimerRunning();
      }
    }
    route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
    RecordRouteSample(route_time_ms_);
    if (ok) {
      const auto& view = ActiveView();
      const auto rit = view.all_routes().find(drag_seg_conn_id_);
      if (rit != view.all_routes().end() && rit->second.points.size() >= 2) {
        const auto& pts = rit->second.points;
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
    return;
  }

  if (drag_kind_ == DragKind::kMoveBlocks && !drag_initial_rects_.empty()) {
    if (ctrl_dup_armed_) {
      const QPointF delta_px = pos - ctrl_press_screen_;
      if (delta_px.x() * delta_px.x() + delta_px.y() * delta_px.y() < 25.0) {
        return;
      }
      ctrl_dup_armed_ = false;
      dup_prev_selected_blocks_ = selected_blocks_;
      const auto& view = ActiveView();
      std::unordered_map<localroute::Id, localroute::Id> old_to_new;
      std::unordered_map<localroute::Id, localroute::Rect> new_initial;
      EditCommand dup_cmd;
      dup_cmd.kind = EditCommand::Kind::kAddItems;

      selected_blocks_.clear();
      highlighted_conns_.clear();
      for (const auto& kv : drag_initial_rects_) {
        if (!view.all_blocks().count(kv.first)) {
          continue;
        }
        localroute::Block copy = view.block(kv.first);
        copy.id = next_block_id_++;
        old_to_new.emplace(kv.first, copy.id);
        new_initial.emplace(copy.id, copy.rect);
        selected_blocks_.insert(copy.id);
        dup_cmd.blocks.push_back(copy);
        AddBlockIncremental(std::move(copy));
      }
      for (const auto& kv : view.all_conns()) {
        const localroute::Conn& c = kv.second;
        const auto sit = old_to_new.find(c.src);
        const auto dit = old_to_new.find(c.dst);
        if (sit != old_to_new.end() && dit != old_to_new.end()) {
          const localroute::Id new_cid = next_conn_id_++;
          const localroute::Conn new_conn{new_cid, sit->second, c.sp,
                                          dit->second, c.dp};
          dup_cmd.conns.push_back(new_conn);
        }
      }
      for (const auto& new_conn : dup_cmd.conns) {
        AddConnectorIncremental(new_conn);
      }
      drag_initial_rects_ = std::move(new_initial);
      pending_dup_cmd_ = std::move(dup_cmd);
      has_pending_dup_cmd_ = true;
      current_block_count_ =
          static_cast<unsigned>(ActiveView().all_blocks().size());
      current_conn_count_ =
          static_cast<unsigned>(ActiveView().all_conns().size());
      emit SelectionChanged();
    }

    const QPointF world_pos = ScreenToWorld(pos);
    double dx = world_pos.x() - drag_start_world_.x();
    double dy = world_pos.y() - drag_start_world_.y();
    active_guides_.clear();

    // Smart Guides: snap single-block drag to aligned peer port coordinates
    // unless Alt is held.
    if (drag_initial_rects_.size() == 1 &&
        !(event->modifiers() & Qt::AltModifier)) {
      const auto& view = ActiveView();
      const localroute::Id bid = drag_initial_rects_.begin()->first;
      const localroute::Rect init_r = drag_initial_rects_.begin()->second;
      const localroute::Rect raw_r{init_r.l + dx, init_r.t + dy, init_r.r + dx,
                                   init_r.b + dy};
      const localroute::Block& blk = view.block(bid);
      const auto find_pin = [](const localroute::Block& b,
                               localroute::Id pid) -> const localroute::Pin* {
        for (const auto& p : b.pins) {
          if (p.id == pid) {
            return &p;
          }
        }
        return nullptr;
      };
      const auto pin_at_rect =
          [](localroute::Rect r,
             const localroute::Pin& p) -> localroute::Point {
        return {p.x == 1.0 ? r.r : r.l + p.x * (r.r - r.l),
                p.y == 1.0 ? r.b : r.t + p.y * (r.b - r.t)};
      };

      constexpr double kSnapTol = 5.0;
      double best_dy_err = kSnapTol + 1e-6;
      double snap_dy = 0.0;
      bool has_snap_y = false;
      double best_dx_err = kSnapTol + 1e-6;
      double snap_dx = 0.0;
      bool has_snap_x = false;

      for (localroute::Id cid : view.adjacent_conns(bid)) {
        const auto cit = view.all_conns().find(cid);
        if (cit == view.all_conns().end() ||
            cit->second.src == cit->second.dst) {
          continue;
        }
        const localroute::Conn& c = cit->second;
        const bool is_src = (c.src == bid);
        const localroute::Id my_pid = is_src ? c.sp : c.dp;
        const localroute::Id peer_bid = is_src ? c.dst : c.src;
        const localroute::Id peer_pid = is_src ? c.dp : c.sp;
        const localroute::Pin* my_pin = find_pin(blk, my_pid);
        const localroute::Block& peer_blk = view.block(peer_bid);
        const localroute::Pin* peer_pin = find_pin(peer_blk, peer_pid);
        if (!my_pin || !peer_pin) {
          continue;
        }
        const localroute::Point my_pt = pin_at_rect(raw_r, *my_pin);
        const localroute::Point peer_pt = pin_at_rect(peer_blk.rect, *peer_pin);
        if ((my_pin->dirs & (localroute::kLeft | localroute::kRight)) &&
            (peer_pin->dirs & (localroute::kLeft | localroute::kRight))) {
          const double err = std::abs(my_pt.y - peer_pt.y);
          if (err <= kSnapTol && err < best_dy_err) {
            best_dy_err = err;
            snap_dy = peer_pt.y - my_pt.y;
            has_snap_y = true;
          }
        }
        if ((my_pin->dirs & (localroute::kUp | localroute::kDown)) &&
            (peer_pin->dirs & (localroute::kUp | localroute::kDown))) {
          const double err = std::abs(my_pt.x - peer_pt.x);
          if (err <= kSnapTol && err < best_dx_err) {
            best_dx_err = err;
            snap_dx = peer_pt.x - my_pt.x;
            has_snap_x = true;
          }
        }
      }
      if (has_snap_y) {
        dy += snap_dy;
      }
      if (has_snap_x) {
        dx += snap_dx;
      }
      if (has_snap_x || has_snap_y) {
        const localroute::Rect snapped_r{init_r.l + dx, init_r.t + dy,
                                         init_r.r + dx, init_r.b + dy};
        for (localroute::Id cid : view.adjacent_conns(bid)) {
          const auto cit = view.all_conns().find(cid);
          if (cit == view.all_conns().end() ||
              cit->second.src == cit->second.dst) {
            continue;
          }
          const localroute::Conn& c = cit->second;
          const bool is_src = (c.src == bid);
          const localroute::Pin* my_pin = find_pin(blk, is_src ? c.sp : c.dp);
          const localroute::Block& peer_blk =
              view.block(is_src ? c.dst : c.src);
          const localroute::Pin* peer_pin =
              find_pin(peer_blk, is_src ? c.dp : c.sp);
          if (!my_pin || !peer_pin) {
            continue;
          }
          const localroute::Point my_pt = pin_at_rect(snapped_r, *my_pin);
          const localroute::Point peer_pt =
              pin_at_rect(peer_blk.rect, *peer_pin);
          if (has_snap_y &&
              (my_pin->dirs & (localroute::kLeft | localroute::kRight)) &&
              (peer_pin->dirs & (localroute::kLeft | localroute::kRight)) &&
              std::abs(my_pt.y - peer_pt.y) <= 1e-4) {
            active_guides_.push_back({false, peer_pt.y,
                                      std::min(my_pt.x, peer_pt.x) - 36.0,
                                      std::max(my_pt.x, peer_pt.x) + 36.0});
          }
          if (has_snap_x &&
              (my_pin->dirs & (localroute::kUp | localroute::kDown)) &&
              (peer_pin->dirs & (localroute::kUp | localroute::kDown)) &&
              std::abs(my_pt.x - peer_pt.x) <= 1e-4) {
            active_guides_.push_back({true, peer_pt.x,
                                      std::min(my_pt.y, peer_pt.y) - 36.0,
                                      std::max(my_pt.y, peer_pt.y) + 36.0});
          }
        }
      }
    }

    std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
    std::vector<localroute::Id> moved_ids;
    moves.reserve(drag_initial_rects_.size());
    moved_ids.reserve(drag_initial_rects_.size());
    for (const auto& kv : drag_initial_rects_) {
      const auto& r = kv.second;
      moves.push_back({kv.first, {r.l + dx, r.t + dy, r.r + dx, r.b + dy}});
      moved_ids.push_back(kv.first);
    }

    QElapsedTimer timer;
    timer.start();
    if (mode_ == RouteMode::kSync && sync_router_) {
      sync_router_->MoveBlocksBatch(moves);
      const auto changed = sync_router_->RerouteAffected(moved_ids);
      route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
      UpdateRouteCacheForIds(changed);
    } else if (mode_ == RouteMode::kAsync && async_router_) {
      async_router_->Move(moves);
      std::vector<localroute::Id> updated;
      const bool poll_ok = SafePollAsync(128, &updated);
      route_time_ms_ = static_cast<double>(timer.nsecsElapsed()) / 1e6;
      for (localroute::Id id : moved_ids) {
        UpdateRouteBoundsFromBlock(id);
      }
      if (!updated.empty()) {
        UpdateRouteCacheForIds(updated);
      }
      if (poll_ok && !async_timer_.isActive()) {
        async_timer_.start();
      }
    }
    RecordRouteSample(route_time_ms_);
    update();
    emit StatusChanged();
    return;
  }

  // Idle hover highlight on pins and wire segments
  if (drag_kind_ == DragKind::kNone && !space_pressed_) {
    const PinHit p = HitTestPin(pos, 12.0);
    const bool changed = (p.valid != hover_pin_.valid) ||
                         (p.valid && (p.block_id != hover_pin_.block_id ||
                                      p.pin_id != hover_pin_.pin_id));
    if (changed) {
      hover_pin_ = p;
      update();
    }
    if (p.valid) {
      setCursor(Qt::CrossCursor);
    } else if (zoom_ >= 0.25 &&
               HitTestBlock(ScreenToWorld(pos)) ==
                   std::numeric_limits<localroute::Id>::max()) {
      localroute::Id seg_cid = 0;
      std::size_t seg_idx = 0;
      bool seg_vert = false;
      if (HitTestWireSegment(pos, &seg_cid, &seg_idx, &seg_vert)) {
        if (event->modifiers() & Qt::ControlModifier) {
          setCursor(Qt::CrossCursor);
        } else {
          setCursor(seg_vert ? Qt::SizeHorCursor : Qt::SizeVerCursor);
        }
      } else {
        setCursor(Qt::ArrowCursor);
      }
    } else {
      setCursor(Qt::ArrowCursor);
    }
  }
}

void CanvasWidget::mouseReleaseEvent(QMouseEvent* event) {
  if (drag_kind_ == DragKind::kPan) {
    if (event->button() == pan_button_) {
      drag_kind_ = DragKind::kNone;
      pan_button_ = Qt::NoButton;
      setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
    }
    return;
  }
  if (event->button() != Qt::LeftButton || drag_kind_ == DragKind::kNone) {
    return;
  }

  if (drag_kind_ == DragKind::kWiring) {
    drag_kind_ = DragKind::kNone;
    setCursor(space_pressed_ ? Qt::OpenHandCursor : Qt::ArrowCursor);
    const PinHit target = hover_pin_;
    hover_pin_ = PinHit{};
    if (wire_src_.valid && target.valid &&
        (target.block_id != wire_src_.block_id ||
         target.pin_id != wire_src_.pin_id)) {
      AddWire(wire_src_.block_id, wire_src_.pin_id, target.block_id,
              target.pin_id);
    } else {
      update();
    }
    wire_src_ = PinHit{};
    return;
  }

  if (drag_kind_ == DragKind::kRubberBand) {
    const bool is_drag =
        (std::abs(drag_current_world_.x() - drag_start_world_.x()) * zoom_ >=
             3.0 ||
         std::abs(drag_current_world_.y() - drag_start_world_.y()) * zoom_ >=
             3.0);
    if (is_drag) {
      const localroute::Rect sel_box{
          std::min(drag_start_world_.x(), drag_current_world_.x()),
          std::min(drag_start_world_.y(), drag_current_world_.y()),
          std::max(drag_start_world_.x(), drag_current_world_.x()),
          std::max(drag_start_world_.y(), drag_current_world_.y())};
      const auto& view = ActiveView();
      std::vector<localroute::Id> hit_blocks;
      for (localroute::Id id : view.QueryBlocks(sel_box)) {
        if (view.block(id).rect.Intersects(sel_box)) {
          hit_blocks.push_back(id);
        }
      }
      if (!hit_blocks.empty()) {
        highlighted_conns_.clear();
        for (localroute::Id id : hit_blocks) {
          selected_blocks_.insert(id);
        }
      } else {
        const auto& all_blocks = view.all_blocks();
        const auto& all_conns = view.all_conns();
        const auto& routes = view.all_routes();
        bool any_wire_hit = false;
        for (const auto& entry : route_cache_) {
          if (!entry.bounds.Intersects(sel_box)) {
            continue;
          }
          bool hit_wire = false;
          const auto rit = routes.find(entry.id);
          if (entry.status == localroute::Status::kPending ||
              rit == routes.end() || rit->second.points.size() < 2) {
            const auto cit = all_conns.find(entry.id);
            if (cit != all_conns.end()) {
              const localroute::Point a =
                  PinPos(all_blocks.at(cit->second.src), cit->second.sp);
              const localroute::Point b =
                  PinPos(all_blocks.at(cit->second.dst), cit->second.dp);
              if (a.x == b.x || a.y == b.y) {
                hit_wire = SegmentIntersectsRect(a, b, sel_box);
              } else {
                const localroute::Point corner{b.x, a.y};
                hit_wire = SegmentIntersectsRect(a, corner, sel_box) ||
                           SegmentIntersectsRect(corner, b, sel_box);
              }
            }
          } else {
            const auto& pts = rit->second.points;
            for (std::size_t j = 1; j < pts.size(); ++j) {
              if (SegmentIntersectsRect(pts[j - 1], pts[j], sel_box)) {
                hit_wire = true;
                break;
              }
            }
          }
          if (hit_wire) {
            highlighted_conns_.insert(entry.id);
            any_wire_hit = true;
          }
        }
        if (any_wire_hit) {
          selected_blocks_.clear();
        }
      }
    }
    drag_kind_ = DragKind::kNone;
    UpdateViewportPriority();
    update();
    emit SelectionChanged();
    return;
  }

  if (drag_kind_ == DragKind::kMoveSegment) {
    FinishSegmentDrag();
    return;
  }

  if (drag_kind_ == DragKind::kMoveBlocks) {
    FinishBlockDrag();
  }
}

void CanvasWidget::keyPressEvent(QKeyEvent* event) {
  if ((event->modifiers() & Qt::ControlModifier) && event->key() == Qt::Key_Z) {
    if (event->modifiers() & Qt::ShiftModifier) {
      (void)Redo();
    } else {
      (void)Undo();
    }
    return;
  }
  if ((event->modifiers() & Qt::ControlModifier) && event->key() == Qt::Key_Y) {
    (void)Redo();
    return;
  }
  if (event->key() == Qt::Key_Escape) {
    if (drag_kind_ != DragKind::kNone) {
      CancelActiveDrag();
      return;
    }
    QWidget::keyPressEvent(event);
    return;
  }
  if (event->key() == Qt::Key_Space && !event->isAutoRepeat()) {
    space_pressed_ = true;
    if (drag_kind_ == DragKind::kNone) {
      setCursor(Qt::OpenHandCursor);
    }
  } else if (event->key() == Qt::Key_Delete ||
             event->key() == Qt::Key_Backspace) {
    DeleteSelection();
  } else if (event->key() == Qt::Key_R &&
             !(event->modifiers() & (Qt::ControlModifier | Qt::AltModifier))) {
    ResetLocalView();
  } else if (event->key() == Qt::Key_F &&
             !(event->modifiers() & (Qt::ControlModifier | Qt::AltModifier))) {
    FitAll();
  } else {
    QWidget::keyPressEvent(event);
  }
}

void CanvasWidget::keyReleaseEvent(QKeyEvent* event) {
  if (event->key() == Qt::Key_Space && !event->isAutoRepeat()) {
    space_pressed_ = false;
    if (drag_kind_ == DragKind::kNone) {
      setCursor(Qt::ArrowCursor);
    }
  } else {
    QWidget::keyReleaseEvent(event);
  }
}

void CanvasWidget::focusOutEvent(QFocusEvent* event) {
  space_pressed_ = false;
  if (drag_kind_ != DragKind::kNone) {
    CommitActiveDrag();
  }
  pan_button_ = Qt::NoButton;
  setCursor(Qt::ArrowCursor);
  QWidget::focusOutEvent(event);
}

void CanvasWidget::resizeEvent(QResizeEvent* event) {
  QWidget::resizeEvent(event);
  UpdateViewportPriority();
}

void CanvasWidget::dragEnterEvent(QDragEnterEvent* event) {
  if (event->mimeData()->hasFormat(kBlockTemplateMime)) {
    BlockTemplate tmpl;
    if (DecodeBlockTemplate(event->mimeData()->data(kBlockTemplateMime),
                            &tmpl)) {
      drop_ghost_tmpl_ = tmpl;
      drop_ghost_world_ = ScreenToWorld(event->pos());
      has_drop_ghost_ = true;
      event->acceptProposedAction();
      update();
      return;
    }
  }
  event->ignore();
}

void CanvasWidget::dragMoveEvent(QDragMoveEvent* event) {
  if (event->mimeData()->hasFormat(kBlockTemplateMime)) {
    drop_ghost_world_ = ScreenToWorld(event->pos());
    has_drop_ghost_ = true;
    event->acceptProposedAction();
    update();
    return;
  }
  event->ignore();
}

void CanvasWidget::dragLeaveEvent(QDragLeaveEvent* /*event*/) {
  has_drop_ghost_ = false;
  update();
}

void CanvasWidget::dropEvent(QDropEvent* event) {
  has_drop_ghost_ = false;
  if (event->mimeData()->hasFormat(kBlockTemplateMime)) {
    BlockTemplate tmpl;
    if (DecodeBlockTemplate(event->mimeData()->data(kBlockTemplateMime),
                            &tmpl)) {
      AddBlockFromTemplate(tmpl, ScreenToWorld(event->pos()));
      setFocus();
      event->acceptProposedAction();
      return;
    }
  }
  event->ignore();
  update();
}

void CanvasWidget::contextMenuEvent(QContextMenuEvent* event) {
  if (drag_kind_ != DragKind::kNone) {
    CommitActiveDrag();
  }
  const QPointF world_pos = ScreenToWorld(event->pos());
  const localroute::Id hit_blk = HitTestBlock(world_pos);
  if (hit_blk != std::numeric_limits<localroute::Id>::max()) {
    selected_blocks_.clear();
    selected_blocks_.insert(hit_blk);
    highlighted_conns_.clear();
    UpdateViewportPriority();
    emit SelectionChanged();
    update();

    localroute::Id bid = 0;
    int l = 0;
    int r = 0;
    int t = 0;
    int b = 0;
    GetSelectedBlockPorts(&bid, &l, &r, &t, &b);

    QMenu menu(this);
    QAction* add_in = menu.addAction("+1 左输入端口");
    QAction* sub_in = menu.addAction("-1 左输入端口");
    sub_in->setEnabled(l > 0);
    QAction* add_out = menu.addAction("+1 右输出端口");
    QAction* sub_out = menu.addAction("-1 右输出端口");
    sub_out->setEnabled(r > 0);
    menu.addSeparator();
    QAction* make_obs = menu.addAction("转为 0 端口障碍物");
    QAction* clear_wires = menu.addAction("清除该模块连线");
    QAction* del_blk = menu.addAction("删除模块 (Del)");

    QAction* chosen = menu.exec(event->globalPos());
    if (chosen == add_in) {
      SetBlockPorts(bid, l + 1, r, t, b);
    } else if (chosen == sub_in) {
      SetBlockPorts(bid, l - 1, r, t, b);
    } else if (chosen == add_out) {
      SetBlockPorts(bid, l, r + 1, t, b);
    } else if (chosen == sub_out) {
      SetBlockPorts(bid, l, r - 1, t, b);
    } else if (chosen == make_obs) {
      SetBlockPorts(bid, 0, 0, 0, 0);
    } else if (chosen == clear_wires) {
      ClearBlockWires(bid);
    } else if (chosen == del_blk) {
      DeleteSelection();
    }
    return;
  }

  localroute::Id hit_cid = 0;
  if (HitTestWire(event->pos(), &hit_cid)) {
    if (!highlighted_conns_.count(hit_cid)) {
      selected_blocks_.clear();
      highlighted_conns_.clear();
      highlighted_conns_.insert(hit_cid);
      UpdateViewportPriority();
      emit SelectionChanged();
      update();
    }

    QMenu menu(this);
    const QString del_label = highlighted_conns_.size() > 1
                                  ? QString("删除选中的 %1 条连线 (Del)")
                                        .arg(highlighted_conns_.size())
                                  : QString("删除连线 (Del)");
    QAction* del_wire = menu.addAction(del_label);
    if (menu.exec(event->globalPos()) == del_wire) {
      DeleteSelection();
    }
  }
}

void CanvasWidget::paintEvent(QPaintEvent* /*event*/) {
  QElapsedTimer paint_timer;
  paint_timer.start();

  const qint64 now_ms = fps_clock_.elapsed();
  frame_timestamps_ms_.push_back(now_ms);
  while (frame_timestamps_ms_.size() > 1 &&
         now_ms - frame_timestamps_ms_.front() > 1000) {
    frame_timestamps_ms_.pop_front();
  }
  if (frame_timestamps_ms_.size() >= 2) {
    const qint64 span_ms = now_ms - frame_timestamps_ms_.front();
    current_fps_ = span_ms > 0
                       ? static_cast<double>(frame_timestamps_ms_.size() - 1) *
                             1000.0 / static_cast<double>(span_ms)
                       : 0.0;
  }

  QPainter painter(this);
  painter.fillRect(rect(), QColor(246, 248, 251));

  const bool high_detail = zoom_ >= 0.35;
  const bool mid_detail = zoom_ >= 0.15 && zoom_ < 0.35;
  const bool low_detail = zoom_ < 0.15;

  painter.save();
  painter.translate(pan_offset_);
  painter.scale(zoom_, zoom_);

  const localroute::Rect vp = WorldViewportRect();
  const auto& view = ActiveView();
  const auto& routes = view.all_routes();

  painter.setRenderHint(QPainter::Antialiasing, false);
  QPen valid_pen(QColor(0, 0, 0), 1.0);
  valid_pen.setCosmetic(true);
  QPen pending_pen(
      low_detail ? QColor(115, 134, 158, 140) : QColor(115, 134, 158), 1.2,
      low_detail ? Qt::SolidLine : Qt::DashLine);
  pending_pen.setCosmetic(true);
  QPen display_pen =
      highlight_fallback_ ? QPen(QColor(230, 126, 34), 1.5) : valid_pen;
  display_pen.setCosmetic(true);
  QPen warn_pen(QColor(220, 38, 38), 1.8, Qt::DashLine);
  warn_pen.setCosmetic(true);
  QPen hi_valid_pen(QColor(0, 120, 215), 2.2);
  hi_valid_pen.setCosmetic(true);
  QPen hi_pending_pen(QColor(0, 120, 215), 1.8, Qt::DashLine);
  hi_pending_pen.setCosmetic(true);
  QPen hi_display_pen =
      highlight_fallback_ ? QPen(QColor(230, 126, 34), 2.2) : hi_valid_pen;
  hi_display_pen.setCosmetic(true);
  QPen hi_warn_pen(QColor(220, 38, 38), 2.4, Qt::DashLine);
  hi_warn_pen.setCosmetic(true);

  const bool draw_solder = zoom_ >= 0.25;
  const bool draw_crossings = zoom_ >= 0.4;
  const bool draw_arrows = high_detail;

  QVector<QLineF> valid_segs;
  QVector<QLineF> pending_segs;
  QVector<QLineF> display_segs;
  QVector<QLineF> warn_segs;
  QVector<QLineF> hi_valid_segs;
  QVector<QLineF> hi_pending_segs;
  QVector<QLineF> hi_display_segs;
  QVector<QLineF> hi_warn_segs;
  valid_segs.reserve(2048);
  pending_segs.reserve(1024);
  display_segs.reserve(128);
  std::vector<localroute::Id> visible_conn_ids;
  if (draw_solder) {
    visible_conn_ids.reserve(512);
  }
  vis_h_.clear();
  vis_v_.clear();
  for (auto& caps : gap_fades_) {
    caps.clear();
  }
  std::size_t total_gap_fades = 0;
  if (draw_crossings) {
    vis_h_.reserve(1024);
    vis_v_.reserve(1024);
  }
  arrows_.clear();
  if (draw_arrows) {
    arrows_.reserve(512);
  }
  std::vector<localroute::Id> top_highlight;
  top_highlight.reserve(highlighted_conns_.size());

  auto record_arrow = [&](int bucket,
                          const std::vector<localroute::Point>& pts) {
    if (!draw_arrows || pts.size() < 2) {
      return;
    }
    const localroute::Point tip = pts.back();
    if (tip.x < vp.l - 12.0 || tip.x > vp.r + 12.0 || tip.y < vp.t - 12.0 ||
        tip.y > vp.b + 12.0) {
      return;
    }
    for (std::size_t k = pts.size() - 1; k > 0; --k) {
      const double dx = tip.x - pts[k - 1].x;
      const double dy = tip.y - pts[k - 1].y;
      const double len = std::hypot(dx, dy);
      if (len > 1e-6) {
        arrows_.push_back({tip.x, tip.y, dx / len, dy / len, bucket});
        return;
      }
    }
  };

  auto append_clipped = [&](QVector<QLineF>* dst, localroute::Point p0,
                            localroute::Point p1) {
    if (p0.x == p1.x) {
      if (p0.x < vp.l || p0.x > vp.r) {
        return;
      }
      const double y0 = std::clamp(std::min(p0.y, p1.y), vp.t, vp.b);
      const double y1 = std::clamp(std::max(p0.y, p1.y), vp.t, vp.b);
      if (y0 < y1) {
        dst->append(QLineF(p0.x, y0, p0.x, y1));
      }
    } else if (p0.y == p1.y) {
      if (p0.y < vp.t || p0.y > vp.b) {
        return;
      }
      const double x0 = std::clamp(std::min(p0.x, p1.x), vp.l, vp.r);
      const double x1 = std::clamp(std::max(p0.x, p1.x), vp.l, vp.r);
      if (x0 < x1) {
        dst->append(QLineF(x0, p0.y, x1, p0.y));
      }
    } else if (localroute::Box(p0, p1).Intersects(vp)) {
      dst->append(QLineF(p0.x, p0.y, p1.x, p1.y));
    }
  };

  auto bucket_lines = [&](int bucket) -> QVector<QLineF>* {
    switch (bucket) {
      case 0:
        return &valid_segs;
      case 1:
        return &display_segs;
      case 2:
        return &hi_valid_segs;
      case 3:
        return &hi_display_segs;
      case 4:
        return &warn_segs;
      default:
        return &hi_warn_segs;
    }
  };

  auto append_crossing_candidate = [&](int bucket, const localroute::Conn& conn,
                                       localroute::Point p0,
                                       localroute::Point p1) {
    QVector<QLineF>* dst = bucket_lines(bucket);
    if (p0.x == p1.x) {
      if (p0.x < vp.l || p0.x > vp.r) {
        return;
      }
      const double y0 = std::clamp(std::min(p0.y, p1.y), vp.t, vp.b);
      const double y1 = std::clamp(std::max(p0.y, p1.y), vp.t, vp.b);
      if (y0 < y1) {
        vis_v_.push_back({p0.x, y0, y1, conn.src, conn.sp, bucket});
      }
    } else if (p0.y == p1.y) {
      if (p0.y < vp.t || p0.y > vp.b) {
        return;
      }
      const double x0 = std::clamp(std::min(p0.x, p1.x), vp.l, vp.r);
      const double x1 = std::clamp(std::max(p0.x, p1.x), vp.l, vp.r);
      if (x0 < x1) {
        dst->append(QLineF(x0, p0.y, x1, p0.y));
        vis_h_.push_back({x0, x1, p0.y, conn.src, conn.sp, bucket});
      }
    } else if (localroute::Box(p0, p1).Intersects(vp)) {
      dst->append(QLineF(p0.x, p0.y, p1.x, p1.y));
    }
  };

  const auto& all_blocks = view.all_blocks();
  const auto& all_conns = view.all_conns();
  auto append_pending_wire = [&](localroute::Id cid, int arrow_bucket,
                                 QVector<QLineF>* dst) {
    const auto& c = all_conns.at(cid);
    const localroute::Point a = PinPos(all_blocks.at(c.src), c.sp);
    const localroute::Point b = PinPos(all_blocks.at(c.dst), c.dp);
    if (draw_arrows && b.x >= vp.l - 12.0 && b.x <= vp.r + 12.0 &&
        b.y >= vp.t - 12.0 && b.y <= vp.b + 12.0) {
      localroute::Point in_dir{1.0, 0.0};
      if (a.x == b.x && a.y == b.y) {
        in_dir = {1.0, 0.0};
      } else if (a.x == b.x) {
        in_dir = {0.0, b.y > a.y ? 1.0 : -1.0};
      } else if (a.y == b.y) {
        in_dir = {b.x > a.x ? 1.0 : -1.0, 0.0};
      } else {
        // L-preview enters b vertically from corner {b.x, a.y}.
        in_dir = {0.0, b.y > a.y ? 1.0 : -1.0};
      }
      arrows_.push_back({b.x, b.y, in_dir.x, in_dir.y, arrow_bucket});
    }
    if (a.x == b.x || a.y == b.y) {
      append_clipped(dst, a, b);
    } else {
      const localroute::Point corner{b.x, a.y};
      append_clipped(dst, a, corner);
      append_clipped(dst, corner, b);
    }
  };

  std::size_t drawn_conns = 0;
  for (const auto& entry : route_cache_) {
    if (highlighted_conns_.count(entry.id)) {
      top_highlight.push_back(entry.id);
      if (draw_solder && entry.bounds.Intersects(vp)) {
        visible_conn_ids.push_back(entry.id);
      }
      continue;
    }
    if (!entry.bounds.Intersects(vp)) {
      continue;
    }
    ++drawn_conns;
    if (draw_solder) {
      visible_conn_ids.push_back(entry.id);
    }
    if (entry.status == localroute::Status::kPending) {
      append_pending_wire(entry.id, 6, &pending_segs);
    } else {
      const auto rit = routes.find(entry.id);
      if (rit == routes.end() || rit->second.points.size() < 2) {
        continue;
      }
      const auto& pts = rit->second.points;
      const int bucket =
          (rit->second.status == localroute::Status::kValid)
              ? 0
              : ((rit->second.user_modified &&
                  rit->second.status == localroute::Status::kDisplayOnly)
                     ? 4
                     : 1);
      record_arrow(bucket, pts);
      if (draw_crossings) {
        const auto& c = all_conns.at(entry.id);
        for (std::size_t j = 1; j < pts.size(); ++j) {
          append_crossing_candidate(bucket, c, pts[j - 1], pts[j]);
        }
      } else {
        QVector<QLineF>* dst = bucket_lines(bucket);
        for (std::size_t j = 1; j < pts.size(); ++j) {
          append_clipped(dst, pts[j - 1], pts[j]);
        }
      }
    }
  }

  for (localroute::Id cid : top_highlight) {
    ++drawn_conns;
    const auto rit = routes.find(cid);
    if (rit == routes.end() ||
        rit->second.status == localroute::Status::kPending ||
        rit->second.points.empty()) {
      append_pending_wire(cid, 2, &hi_pending_segs);
    } else {
      const auto& pts = rit->second.points;
      const int bucket =
          (rit->second.status == localroute::Status::kValid)
              ? 2
              : ((rit->second.user_modified &&
                  rit->second.status == localroute::Status::kDisplayOnly)
                     ? 5
                     : 3);
      record_arrow(bucket, pts);
      if (draw_crossings) {
        const auto& c = all_conns.at(cid);
        for (std::size_t j = 1; j < pts.size(); ++j) {
          append_crossing_candidate(bucket, c, pts[j - 1], pts[j]);
        }
      } else {
        QVector<QLineF>* dst = bucket_lines(bucket);
        for (std::size_t j = 1; j < pts.size(); ++j) {
          append_clipped(dst, pts[j - 1], pts[j]);
        }
      }
    }
  }

  auto is_hi_bucket = [](int bucket) {
    return bucket == 2 || bucket == 3 || bucket == 5;
  };
  if (draw_crossings && !vis_v_.empty()) {
    const double fade_len = std::clamp(7.0 / zoom_, 3.5, 11.0);
    constexpr int kMinFadeAlpha = 16;
    std::sort(vis_h_.begin(), vis_h_.end(),
              [](const VisHSeg& a, const VisHSeg& b) { return a.y < b.y; });
    for (const VisVSeg& v : vis_v_) {
      QVector<QLineF>* dst = bucket_lines(v.bucket);
      if (v.y1 - v.y0 <= 1e-3 || vis_h_.empty()) {
        dst->append(QLineF(v.x, v.y0, v.x, v.y1));
        continue;
      }
      const bool v_hi = is_hi_bucket(v.bucket);
      cross_ys_.clear();
      const auto it0 = std::upper_bound(
          vis_h_.begin(), vis_h_.end(), v.y0 + 1e-3,
          [](double val, const VisHSeg& h) { return val < h.y; });
      for (auto it = it0; it != vis_h_.end() && it->y < v.y1 - 1e-3; ++it) {
        if (it->src == v.src && it->sp == v.sp) {
          continue;
        }
        if (v_hi && !is_hi_bucket(it->bucket)) {
          continue;
        }
        if (it->x0 + 1e-3 < v.x && v.x < it->x1 - 1e-3) {
          cross_ys_.push_back(it->y);
        }
      }
      if (cross_ys_.empty()) {
        dst->append(QLineF(v.x, v.y0, v.x, v.y1));
        continue;
      }
      std::sort(cross_ys_.begin(), cross_ys_.end());
      std::size_t write = 0;
      for (double cy : cross_ys_) {
        if (write == 0 || cy - cross_ys_[write - 1] > 1e-3) {
          cross_ys_[write++] = cy;
        }
      }
      cross_ys_.resize(write);

      auto emit_gap_subseg = [&](double seg_y0, double seg_y1) {
        const double len = seg_y1 - seg_y0;
        if (len <= 1e-6) {
          return;
        }
        const bool fade_top = (seg_y0 > v.y0 + 1e-6);
        const bool fade_bot = (seg_y1 < v.y1 - 1e-6);
        const double fl =
            (fade_top && fade_bot)
                ? std::min(fade_len, len * 0.5)
                : ((fade_top || fade_bot) ? std::min(fade_len, len) : 0.0);
        const double solid_y0 = seg_y0 + (fade_top ? fl : 0.0);
        const double solid_y1 = seg_y1 - (fade_bot ? fl : 0.0);
        const int start_alpha =
            (fade_top && fade_bot && fl < fade_len)
                ? (kMinFadeAlpha +
                   static_cast<int>(
                       std::lround((255 - kMinFadeAlpha) * (fl / fade_len))))
                : 255;
        if (solid_y1 > solid_y0 + 1e-6) {
          dst->append(QLineF(v.x, solid_y0, v.x, solid_y1));
        }
        if (fade_top && fl > 1e-6) {
          gap_fades_[v.bucket].push_back({v.x, solid_y0, seg_y0, start_alpha});
          ++total_gap_fades;
        }
        if (fade_bot && fl > 1e-6) {
          gap_fades_[v.bucket].push_back({v.x, solid_y1, seg_y1, start_alpha});
          ++total_gap_fades;
        }
      };
      double cur_y = v.y0;
      for (double cy : cross_ys_) {
        emit_gap_subseg(cur_y, cy);
        cur_y = cy;
      }
      emit_gap_subseg(cur_y, v.y1);
    }
  }

  auto draw_bucket_gap_fades = [&](int bucket, const QPen& line_pen) {
    const auto& caps = gap_fades_[bucket];
    if (caps.empty()) {
      return;
    }
    const QColor base_color = line_pen.color();
    QPen fade_pen(line_pen);
    fade_pen.setStyle(Qt::SolidLine);
    fade_pen.setCapStyle(Qt::FlatCap);
    if (total_gap_fades <= 300) {
      constexpr int kMinFadeAlpha = 16;
      QColor c_start = base_color;
      QColor c_mid = base_color;
      QColor c_end = base_color;
      c_end.setAlpha(kMinFadeAlpha);
      for (const GapFadeCap& cap : caps) {
        const int mid_alpha =
            kMinFadeAlpha + static_cast<int>(std::lround(
                                (cap.start_alpha - kMinFadeAlpha) * 0.32));
        c_start.setAlpha(cap.start_alpha);
        c_mid.setAlpha(mid_alpha);
        QLinearGradient grad(cap.x, cap.solid_y, cap.x, cap.fade_y);
        grad.setColorAt(0.0, c_start);
        grad.setColorAt(0.5, c_mid);
        grad.setColorAt(1.0, c_end);
        fade_pen.setBrush(grad);
        painter.setPen(fade_pen);
        painter.drawLine(QLineF(cap.x, cap.solid_y, cap.x, cap.fade_y));
      }
    } else {
      constexpr std::array<qreal, 3> kTierFracs = {0.62, 0.34, 0.12};
      constexpr std::array<int, 4> kAlphaReps = {255, 192, 128, 64};
      constexpr qreal kMinFadeAlphaF = 16.0 / 255.0;
      for (auto& grp : gap_tiers_) {
        for (auto& tier : grp) {
          tier.clear();
        }
      }
      for (const GapFadeCap& cap : caps) {
        const int grp = (cap.start_alpha >= 224)
                            ? 0
                            : ((cap.start_alpha >= 160)
                                   ? 1
                                   : ((cap.start_alpha >= 96) ? 2 : 3));
        const double dy = (cap.fade_y - cap.solid_y) / 3.0;
        const double y1 = cap.solid_y + dy;
        const double y2 = cap.solid_y + 2.0 * dy;
        gap_tiers_[grp][0].emplace_back(cap.x, cap.solid_y, cap.x, y1);
        gap_tiers_[grp][1].emplace_back(cap.x, y1, cap.x, y2);
        gap_tiers_[grp][2].emplace_back(cap.x, y2, cap.x, cap.fade_y);
      }
      for (std::size_t g = 0; g < 4; ++g) {
        for (std::size_t i = 0; i < 3; ++i) {
          if (gap_tiers_[g][i].empty()) {
            continue;
          }
          QColor c = base_color;
          c.setAlphaF(std::max(kMinFadeAlphaF,
                               (kAlphaReps[g] / 255.0) * kTierFracs[i]));
          fade_pen.setColor(c);
          painter.setPen(fade_pen);
          painter.drawLines(gap_tiers_[g][i].data(),
                            static_cast<int>(gap_tiers_[g][i].size()));
        }
      }
    }
  };

  auto draw_arrows_filtered = [&](bool highlighted_only) {
    if (!draw_arrows || arrows_.empty()) {
      return;
    }
    bool has_any = false;
    for (const ArrowHead& ah : arrows_) {
      if (is_hi_bucket(ah.bucket) == highlighted_only) {
        has_any = true;
        break;
      }
    }
    if (!has_any) {
      return;
    }
    painter.setRenderHint(QPainter::Antialiasing, true);
    painter.setPen(Qt::NoPen);
    const double a_len = std::min(8.0, kDemoMinDstStub - 2.0);
    const double a_half_w = a_len * 0.55;
    const double tip_inset =
        highlighted_only ? 0.0 : std::min(0.6 / std::max(zoom_, 0.05), 1.2);
    for (const ArrowHead& ah : arrows_) {
      if (is_hi_bucket(ah.bucket) != highlighted_only) {
        continue;
      }
      switch (ah.bucket) {
        case 0:
          painter.setBrush(QColor(0, 0, 0));
          break;
        case 1:
          painter.setBrush(highlight_fallback_ ? QColor(230, 126, 34)
                                               : QColor(0, 0, 0));
          break;
        case 2:
          painter.setBrush(QColor(0, 120, 215));
          break;
        case 3:
          painter.setBrush(highlight_fallback_ ? QColor(230, 126, 34)
                                               : QColor(0, 120, 215));
          break;
        case 6:
          painter.setBrush(QColor(115, 134, 158));
          break;
        default:
          painter.setBrush(QColor(220, 38, 38));
          break;
      }
      const double tx = ah.x - ah.dx * tip_inset;
      const double ty = ah.y - ah.dy * tip_inset;
      const double bx = tx - ah.dx * a_len;
      const double by = ty - ah.dy * a_len;
      const double px = -ah.dy * a_half_w;
      const double py = ah.dx * a_half_w;
      const QPointF tri[3] = {
          QPointF(tx, ty),
          QPointF(bx + px, by + py),
          QPointF(bx - px, by - py),
      };
      painter.drawPolygon(tri, 3);
    }
  };

  std::vector<localroute::Id> normal_vis_conn_ids;
  std::vector<localroute::Id> hi_vis_conn_ids;
  if (draw_solder && !visible_conn_ids.empty()) {
    if (highlighted_conns_.empty()) {
      normal_vis_conn_ids = visible_conn_ids;
    } else {
      std::unordered_set<std::uint64_t> hi_nets;
      for (localroute::Id cid : visible_conn_ids) {
        if (highlighted_conns_.count(cid)) {
          const auto& c = all_conns.at(cid);
          hi_nets.insert((static_cast<std::uint64_t>(c.src) << 32) |
                         static_cast<std::uint64_t>(c.sp));
        }
      }
      if (hi_nets.empty()) {
        normal_vis_conn_ids = visible_conn_ids;
      } else {
        normal_vis_conn_ids.reserve(visible_conn_ids.size());
        hi_vis_conn_ids.reserve(highlighted_conns_.size());
        for (localroute::Id cid : visible_conn_ids) {
          const auto& c = all_conns.at(cid);
          const std::uint64_t net_key =
              (static_cast<std::uint64_t>(c.src) << 32) |
              static_cast<std::uint64_t>(c.sp);
          if (hi_nets.count(net_key)) {
            hi_vis_conn_ids.push_back(cid);
          } else {
            normal_vis_conn_ids.push_back(cid);
          }
        }
      }
    }
  }

  auto draw_solder_list = [&](const std::vector<localroute::Id>& cids,
                              const QColor& color) {
    if (!draw_solder || cids.empty()) {
      return;
    }
    const std::vector<localroute::Point> solder_joints =
        view.ComputeSolderJoints(cids);
    if (!solder_joints.empty()) {
      painter.setRenderHint(QPainter::Antialiasing, true);
      painter.setPen(Qt::NoPen);
      painter.setBrush(color);
      const double dot_r = 3.2 / std::clamp(zoom_, 0.4, 1.5);
      for (const localroute::Point pt : solder_joints) {
        painter.drawEllipse(QPointF(pt.x, pt.y), dot_r, dot_r);
      }
    }
  };

  if (draw_crossings && (!gap_fades_[0].empty() || !gap_fades_[1].empty() ||
                         !gap_fades_[4].empty())) {
    draw_bucket_gap_fades(0, valid_pen);
    draw_bucket_gap_fades(1, display_pen);
    draw_bucket_gap_fades(4, warn_pen);
  }
  if (!valid_segs.isEmpty()) {
    painter.setPen(valid_pen);
    painter.drawLines(valid_segs);
  }
  if (!pending_segs.isEmpty()) {
    painter.setPen(pending_pen);
    painter.drawLines(pending_segs);
  }
  if (!display_segs.isEmpty()) {
    painter.setPen(display_pen);
    painter.drawLines(display_segs);
  }
  if (!warn_segs.isEmpty()) {
    painter.setPen(warn_pen);
    painter.drawLines(warn_segs);
  }
  draw_arrows_filtered(false);
  draw_solder_list(normal_vis_conn_ids, QColor(0, 0, 0));

  const auto vis_ids = view.QueryBlocks(vp);
  visible_block_count_ = vis_ids.size();

  painter.setRenderHint(QPainter::Antialiasing, high_detail);

  QPen block_pen(QColor(72, 86, 106), 1.2);
  block_pen.setCosmetic(true);
  QPen obs_pen(QColor(180, 95, 40), 1.4);
  obs_pen.setCosmetic(true);
  QPen sel_block_pen(QColor(0, 120, 215), 2.2);
  sel_block_pen.setCosmetic(true);
  const QBrush block_brush(QColor(255, 255, 255));
  const QBrush obs_brush(QColor(255, 243, 232));
  const QBrush sel_block_brush(QColor(227, 241, 255));
  const QBrush low_block_brush(QColor(186, 200, 218));
  QPen port_chev_pen(QColor(0, 0, 0), std::max(1.3, 2.2 * zoom_), Qt::SolidLine,
                     Qt::RoundCap, Qt::MiterJoin);
  port_chev_pen.setMiterLimit(4.0);
  port_chev_pen.setCosmetic(true);
  QPen hot_chev_pen(QColor(0, 168, 107), std::max(1.8, 2.8 * zoom_),
                    Qt::SolidLine, Qt::RoundCap, Qt::MiterJoin);
  hot_chev_pen.setMiterLimit(4.0);
  hot_chev_pen.setCosmetic(true);

  QFont label_font = painter.font();
  label_font.setPixelSize(11);
  painter.setFont(label_font);

  if (low_detail) {
    QVector<QRectF> run_rects;
    run_rects.reserve(static_cast<int>(vis_ids.size()));
    bool run_selected = false;
    painter.setPen(Qt::NoPen);
    for (localroute::Id id : vis_ids) {
      const auto& b = view.block(id);
      const QRectF r(b.rect.l, b.rect.t, b.rect.r - b.rect.l,
                     b.rect.b - b.rect.t);
      const bool sel = selected_blocks_.count(id) != 0;
      if (!run_rects.isEmpty() && sel != run_selected) {
        painter.setBrush(run_selected ? QBrush(QColor(0, 120, 215))
                                      : low_block_brush);
        painter.drawRects(run_rects);
        run_rects.clear();
      }
      run_selected = sel;
      run_rects.append(r);
    }
    if (!run_rects.isEmpty()) {
      painter.setBrush(run_selected ? QBrush(QColor(0, 120, 215))
                                    : low_block_brush);
      painter.drawRects(run_rects);
    }
  } else {
    for (localroute::Id id : vis_ids) {
      const auto& b = view.block(id);
      const bool selected = selected_blocks_.count(id) != 0;
      const bool is_obstacle = b.pins.empty();
      const QRectF r(b.rect.l, b.rect.t, b.rect.r - b.rect.l,
                     b.rect.b - b.rect.t);
      if (mid_detail) {
        painter.setPen(selected ? sel_block_pen
                                : (is_obstacle ? obs_pen : block_pen));
        painter.setBrush(selected ? sel_block_brush
                                  : (is_obstacle ? obs_brush : block_brush));
        painter.drawRect(r);
      } else {
        const auto cpit = connected_pins_by_block_.find(id);
        const std::vector<localroute::Id>* connected_pins_ptr =
            cpit == connected_pins_by_block_.end() ? nullptr : &cpit->second;
        const double chev_scale = 1.0 / std::clamp(zoom_, 0.65, 1.0);
        const double chev_len = 5.5 * chev_scale;
        const double chev_half_w = 5.5 * chev_scale;
        for (const auto& p : b.pins) {
          const bool connected =
              connected_pins_ptr != nullptr &&
              std::find(connected_pins_ptr->begin(), connected_pins_ptr->end(),
                        p.id) != connected_pins_ptr->end();
          if (connected) {
            continue;
          }
          const auto pt = PinPos(b, p.id);
          const bool is_hot =
              (hover_pin_.valid && hover_pin_.block_id == id &&
               hover_pin_.pin_id == p.id) ||
              (drag_kind_ == DragKind::kWiring && wire_src_.block_id == id &&
               wire_src_.pin_id == p.id);
          const PinSide side = ClassifyPinSide(p);
          const localroute::Point out = PinOutwardNormal(side);
          const double tx = -out.y;
          const double ty = out.x;
          QPointF chev[3];
          if (IsInputPinSide(side)) {
            chev[0] = QPointF(pt.x + out.x * chev_len + tx * chev_half_w,
                              pt.y + out.y * chev_len + ty * chev_half_w);
            chev[1] = QPointF(pt.x, pt.y);
            chev[2] = QPointF(pt.x + out.x * chev_len - tx * chev_half_w,
                              pt.y + out.y * chev_len - ty * chev_half_w);
          } else {
            chev[0] = QPointF(pt.x + tx * chev_half_w, pt.y + ty * chev_half_w);
            chev[1] = QPointF(pt.x + out.x * chev_len, pt.y + out.y * chev_len);
            chev[2] = QPointF(pt.x - tx * chev_half_w, pt.y - ty * chev_half_w);
          }
          painter.setBrush(Qt::NoBrush);
          painter.setPen(is_hot ? hot_chev_pen : port_chev_pen);
          painter.drawPolyline(chev, 3);
        }

        painter.setPen(selected ? sel_block_pen
                                : (is_obstacle ? obs_pen : block_pen));
        painter.setBrush(selected ? sel_block_brush
                                  : (is_obstacle ? obs_brush : block_brush));
        painter.drawRoundedRect(r, 4.0, 4.0);
        painter.setPen(is_obstacle ? QColor(145, 70, 24) : QColor(38, 50, 66));
        painter.drawText(
            r, Qt::AlignCenter,
            is_obstacle ? QString("Obs%1").arg(id) : QString("B%1").arg(id));

        for (const auto& p : b.pins) {
          const bool connected =
              connected_pins_ptr != nullptr &&
              std::find(connected_pins_ptr->begin(), connected_pins_ptr->end(),
                        p.id) != connected_pins_ptr->end();
          if (!connected) {
            continue;
          }
          const bool is_hot =
              (hover_pin_.valid && hover_pin_.block_id == id &&
               hover_pin_.pin_id == p.id) ||
              (drag_kind_ == DragKind::kWiring && wire_src_.block_id == id &&
               wire_src_.pin_id == p.id);
          if (is_hot) {
            const auto pt = PinPos(b, p.id);
            QPen hot_ring(QColor(255, 255, 255), 1.4);
            hot_ring.setCosmetic(true);
            painter.setPen(hot_ring);
            painter.setBrush(QColor(0, 168, 107));
            const double hot_r = 4.2 * chev_scale;
            painter.drawEllipse(QPointF(pt.x, pt.y), hot_r, hot_r);
          }
        }
      }
    }
  }

  painter.setRenderHint(QPainter::Antialiasing, high_detail);
  if (draw_crossings && (!gap_fades_[2].empty() || !gap_fades_[3].empty() ||
                         !gap_fades_[5].empty())) {
    draw_bucket_gap_fades(2, hi_valid_pen);
    draw_bucket_gap_fades(3, hi_display_pen);
    draw_bucket_gap_fades(5, hi_warn_pen);
  }
  if (!hi_valid_segs.isEmpty()) {
    painter.setPen(hi_valid_pen);
    painter.drawLines(hi_valid_segs);
  }
  if (!hi_pending_segs.isEmpty()) {
    painter.setPen(hi_pending_pen);
    painter.drawLines(hi_pending_segs);
  }
  if (!hi_display_segs.isEmpty()) {
    painter.setPen(hi_display_pen);
    painter.drawLines(hi_display_segs);
  }
  if (!hi_warn_segs.isEmpty()) {
    painter.setPen(hi_warn_pen);
    painter.drawLines(hi_warn_segs);
  }
  draw_arrows_filtered(true);
  draw_solder_list(hi_vis_conn_ids, QColor(0, 120, 215));
  visible_conn_count_ = drawn_conns;

  // Smart Guides (alignment lines shown while single-block snapping is active)
  if (!active_guides_.empty()) {
    QPen guide_pen(QColor(64, 158, 255, 220), 1.5, Qt::DashLine);
    guide_pen.setCosmetic(true);
    painter.setPen(guide_pen);
    for (const SmartGuideLine& g : active_guides_) {
      if (g.is_vertical) {
        painter.drawLine(QPointF(g.coord, g.span0), QPointF(g.coord, g.span1));
      } else {
        painter.drawLine(QPointF(g.span0, g.coord), QPointF(g.span1, g.coord));
      }
    }
  }

  // Interactive wiring preview
  if (drag_kind_ == DragKind::kWiring) {
    QPen wire_pen(hover_pin_.valid ? QColor(0, 168, 107) : QColor(0, 120, 215),
                  2.0, Qt::DashLine);
    wire_pen.setCosmetic(true);
    painter.setPen(wire_pen);
    const QPointF mid(drag_current_world_.x(), drag_start_world_.y());
    painter.drawLine(drag_start_world_, mid);
    painter.drawLine(mid, drag_current_world_);
  }

  // Drag-and-drop ghost preview
  if (has_drop_ghost_) {
    const double gw = std::max(
        drop_ghost_tmpl_.width,
        std::max(drop_ghost_tmpl_.top_pins, drop_ghost_tmpl_.bottom_pins) *
                24.0 +
            20.0);
    const double gh = std::max(
        drop_ghost_tmpl_.height,
        std::max(drop_ghost_tmpl_.left_pins, drop_ghost_tmpl_.right_pins) *
                20.0 +
            16.0);
    const QRectF ghost(drop_ghost_world_.x() - gw * 0.5,
                       drop_ghost_world_.y() - gh * 0.5, gw, gh);
    QPen g_pen(QColor(0, 120, 215), 1.6, Qt::DashLine);
    g_pen.setCosmetic(true);
    painter.setPen(g_pen);
    painter.setBrush(QColor(0, 120, 215, 40));
    painter.drawRoundedRect(ghost, 4.0, 4.0);
  }

  if (drag_kind_ == DragKind::kRubberBand) {
    const QRectF rb(std::min(drag_start_world_.x(), drag_current_world_.x()),
                    std::min(drag_start_world_.y(), drag_current_world_.y()),
                    std::abs(drag_current_world_.x() - drag_start_world_.x()),
                    std::abs(drag_current_world_.y() - drag_start_world_.y()));
    QPen rb_pen(QColor(0, 120, 215), 1.4, Qt::DashLine);
    rb_pen.setCosmetic(true);
    painter.setPen(rb_pen);
    painter.setBrush(QColor(0, 120, 215, 36));
    painter.drawRect(rb);
  }

  painter.restore();

  paint_time_ms_ = static_cast<double>(paint_timer.nsecsElapsed()) / 1e6;
  DrawHud(&painter);
}

void CanvasWidget::DrawHud(QPainter* painter) {
  painter->save();
  painter->setRenderHint(QPainter::Antialiasing, true);

  const QRectF hud_rect(12, 12, 420, 152);
  painter->setPen(QPen(QColor(45, 58, 76, 180), 1.0));
  painter->setBrush(QColor(18, 24, 34, 210));
  painter->drawRoundedRect(hud_rect, 8.0, 8.0);

  QFont f("Consolas", 9);
  if (!f.exactMatch()) {
    f = QFont("Monospace", 9);
  }
  painter->setFont(f);
  painter->setPen(QColor(235, 242, 250));

  const char* mode_str = (mode_ == RouteMode::kAsync) ? "Async" : "Sync";
  const char* nudge_str = channel_nudging_ ? "ON" : "OFF";
  const int zoom_pct = static_cast<int>(std::lround(zoom_ * 100.0));
  const QString lines[6] = {
      QString("Scale       : %1 blocks / %2 conns")
          .arg(current_block_count_)
          .arg(current_conn_count_),
      QString("Mode        : %1 | Nudge: %2").arg(mode_str).arg(nudge_str),
      QString("FPS / Zoom  : %1 fps | %2% (%3x)")
          .arg(current_fps_, 0, 'f', 1)
          .arg(zoom_pct)
          .arg(zoom_, 0, 'f', 2),
      QString("Route Time  : %1 ms (P99: %2 ms)")
          .arg(route_time_ms_, 0, 'f', 3)
          .arg(RouteP99Ms(), 0, 'f', 3),
      QString("Paint Time  : %1 ms (Vis: %2 blks / %3 conns)")
          .arg(paint_time_ms_, 0, 'f', 3)
          .arg(visible_block_count_)
          .arg(visible_conn_count_),
      QString("Route Status: Valid %1 | Pending %2 | Display %3")
          .arg(status_counts_[static_cast<std::size_t>(
              localroute::Status::kValid)])
          .arg(status_counts_[static_cast<std::size_t>(
              localroute::Status::kPending)])
          .arg(status_counts_[static_cast<std::size_t>(
                   localroute::Status::kDisplayOnly)] +
               status_counts_[static_cast<std::size_t>(
                   localroute::Status::kFailed)]),
  };

  int y = 34;
  for (const QString& line : lines) {
    painter->drawText(24, y, line);
    y += 22;
  }
  painter->restore();
}
