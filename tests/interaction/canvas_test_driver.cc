// Headless IInteractionHost implementation for L2 interaction tests.
// Simulates pointer, wheel, keyboard, and virtual-clock events without QWidget.
// See docs/guide/15_testing_and_benchmarks.md

#include "canvas_test_driver.h"

#include <algorithm>
#include <cmath>
#include <memory>
#include <utility>

#include "canvas/core/block_registry.h"
#include "canvas/interaction/builtin_tools.h"

namespace canvas::interaction {

CanvasTestDriver::CanvasTestDriver(int viewport_w, int viewport_h, double dpr)
    : controller_(*this) {
  camera_.SetViewport(viewport_w, viewport_h, dpr);
  pipeline_.AddDefaultPasses();
  RegisterDefaultInteractionTools(controller_);
}

localroute::Id CanvasTestDriver::AddBlock(const std::string& type_id,
                                          const std::string& name,
                                          const localroute::Rect& rect,
                                          int left_pins, int right_pins,
                                          int top_pins, int bottom_pins) {
  const localroute::Id id = next_block_id_++;
  localroute::Rect r = rect;
  double w = r.r - r.l;
  double h = r.b - r.t;
  core::ClampBlockDimensions(&w, &h, inter_cfg_.minimum_block_size_px);
  r.r = r.l + w;
  r.b = r.t + h;

  blocks_[id] = localroute::Block{
      id, r,
      core::BuildPinsForCounts(left_pins, right_pins, top_pins, bottom_pins)};
  auto& vis = document_.ActivePage().model.EnsureBlock(id, name);
  vis.type_id = type_id;
  if (const auto* desc = core::BlockRegistry::Default().FindByTypeId(type_id)) {
    vis.kind = desc->kind;
    vis.shape = desc->shape;
    vis.key_parameter_name = desc->key_parameter_name;
    vis.overflow_placeholder = desc->overflow_placeholder;
    vis.supports_inline_value = desc->supports_inline_value;
    vis.domain = desc->default_domain;
    for (localroute::Id ps_pin : desc->default_physical_signal_pin_ids) {
      vis.physical_signal_pins[ps_pin] = true;
    }
  }
  return id;
}

localroute::Id CanvasTestDriver::AddWire(localroute::Id src_block,
                                         localroute::Id src_pin,
                                         localroute::Id dst_block,
                                         localroute::Id dst_pin) {
  const localroute::Id cid = next_conn_id_++;
  conns_[cid] = localroute::Conn{cid, src_block, src_pin, dst_block, dst_pin};
  RebuildStraightRoute(cid);
  document_.ActivePage().model.EnsureSignal(cid);
  return cid;
}

localroute::Id CanvasTestDriver::AddArea(const std::string& title,
                                         const localroute::Rect& rect,
                                         std::uint32_t color) {
  const localroute::Id aid = next_ann_id_++;
  core::CanvasAnnotation ann;
  ann.id = aid;
  ann.kind = core::CanvasAnnotationKind::kArea;
  ann.rect = rect;
  ann.text = title;
  ann.color = color;
  document_.ActivePage().model.annotations().push_back(std::move(ann));
  return aid;
}

void CanvasTestDriver::RebuildStraightRoute(localroute::Id cid) {
  const auto cit = conns_.find(cid);
  if (cit == conns_.end()) {
    return;
  }
  const auto sbit = blocks_.find(cit->second.src);
  const auto dbit = blocks_.find(cit->second.dst);
  if (sbit == blocks_.end() || dbit == blocks_.end()) {
    return;
  }
  const localroute::Point a = core::PinPos(sbit->second, cit->second.sp);
  const localroute::Point b = core::PinPos(dbit->second, cit->second.dp);
  localroute::Route r;
  r.status = localroute::Status::kValid;
  r.method = localroute::RouteMethod::kSimple;
  if (std::abs(a.y - b.y) <= 1e-6 || std::abs(a.x - b.x) <= 1e-6) {
    r.points = {a, b};
  } else {
    const double mid_x = 0.5 * (a.x + b.x);
    r.points = {a, {mid_x, a.y}, {mid_x, b.y}, b};
  }
  document_.ActivePage().route_index.Upsert(cid, core::PointsBounds(r.points));
  routes_[cid] = std::move(r);
}

ToolResult CanvasTestDriver::MousePress(const QPointF& world_pos,
                                        MouseButton button, std::uint32_t mods,
                                        std::int64_t timestamp_ms) {
  PointerEvent e{camera_.WorldToScreen(world_pos), world_pos, button, 0, mods,
                 timestamp_ms};
  return controller_.DispatchMousePress(e);
}

ToolResult CanvasTestDriver::MouseMove(const QPointF& world_pos,
                                       std::uint32_t mods,
                                       std::int64_t timestamp_ms) {
  PointerEvent e{camera_.WorldToScreen(world_pos),
                 world_pos,
                 MouseButton::kNone,
                 1u,
                 mods,
                 timestamp_ms};
  return controller_.DispatchMouseMove(e);
}

ToolResult CanvasTestDriver::MouseRelease(const QPointF& world_pos,
                                          MouseButton button,
                                          std::uint32_t mods,
                                          std::int64_t timestamp_ms) {
  PointerEvent e{camera_.WorldToScreen(world_pos), world_pos, button, 0, mods,
                 timestamp_ms};
  return controller_.DispatchMouseRelease(e);
}

void CanvasTestDriver::Drag(const QPointF& from_world, const QPointF& to_world,
                            MouseButton button, std::uint32_t mods) {
  MousePress(from_world, button, mods, 10);
  MouseMove(0.5 * (from_world + to_world), mods, 20);
  MouseMove(to_world, mods, 30);
  MouseRelease(to_world, button, mods, 40);
}

ToolResult CanvasTestDriver::Wheel(const QPointF& screen_pos, int delta_y,
                                   std::uint32_t mods) {
  WheelEvent e{screen_pos, camera_.ScreenToWorld(screen_pos), delta_y, mods};
  return controller_.DispatchWheel(e);
}

ToolResult CanvasTestDriver::KeyPress(int key, std::uint32_t mods,
                                      std::int64_t timestamp_ms,
                                      bool auto_repeat) {
  return controller_.DispatchKeyPress(
      KeyEvent{key, mods, auto_repeat, timestamp_ms});
}

ToolResult CanvasTestDriver::KeyRelease(int key, std::uint32_t mods,
                                        std::int64_t timestamp_ms) {
  return controller_.DispatchKeyRelease(
      KeyEvent{key, mods, false, timestamp_ms});
}

void CanvasTestDriver::StepTime(std::int64_t now_ms) {
  controller_.AdvanceTime(now_ms);
}

QImage CanvasTestDriver::RenderImage() {
  render::RenderSceneSnapshot scene;
  scene.blocks = &blocks_;
  scene.conns = &conns_;
  scene.routes = &routes_;
  scene.model = &document_.ActivePage().model;
  scene.selection = &document_.ActivePage().selection;
  scene.camera = camera_;
  scene.theme = theme_cfg_;
  scene.interaction = inter_cfg_;
  scene.tool_overlay_callback = [&](QPainter& p) {
    controller_.PaintActiveOverlay(p, scene);
  };
  return pipeline_.RenderToImage(scene,
                                 static_cast<int>(camera_.viewport_width()),
                                 static_cast<int>(camera_.viewport_height()),
                                 camera_.dpr());
}

localroute::Id CanvasTestDriver::HitTestBlock(const QPointF& world) const {
  localroute::Id best = 0;
  std::uint64_t best_z = 0;
  for (const auto& kv : blocks_) {
    const localroute::Rect& r = kv.second.rect;
    if (world.x() >= r.l && world.x() <= r.r && world.y() >= r.t &&
        world.y() <= r.b) {
      const auto* vis = document_.ActivePage().model.FindBlock(kv.first);
      const std::uint64_t z = vis ? vis->z_order : 1;
      if (best == 0 || z >= best_z) {
        best = kv.first;
        best_z = z;
      }
    }
  }
  return best;
}

PinHitResult CanvasTestDriver::HitTestPin(const QPointF& world) const {
  const double tol =
      inter_cfg_.port_hit_radius_px / std::max(camera_.zoom(), 0.25);
  const double tol_sq = tol * tol;
  PinHitResult best;
  double best_sq = tol_sq;
  for (const auto& kv : blocks_) {
    for (const localroute::Pin& pin : kv.second.pins) {
      const localroute::Point pt = core::PinPos(kv.second, pin.id);
      const double dx = world.x() - pt.x;
      const double dy = world.y() - pt.y;
      const double d2 = dx * dx + dy * dy;
      if (d2 <= best_sq) {
        best_sq = d2;
        best = {true, kv.first, pin.id, pt, pin.dirs};
      }
    }
  }
  return best;
}

ResizeCorner CanvasTestDriver::HitTestResizeCorner(
    const QPointF& world, localroute::Id* out_block_id) const {
  const auto& sel = document_.ActivePage().selection.selected_blocks();
  if (sel.size() != 1) {
    return ResizeCorner::kNone;
  }
  const localroute::Id bid = *sel.begin();
  const auto bit = blocks_.find(bid);
  if (bit == blocks_.end()) {
    return ResizeCorner::kNone;
  }
  const double tol =
      inter_cfg_.resize_handle_px / std::max(camera_.zoom(), 0.25);
  const double tol_sq = tol * tol;
  const localroute::Rect& r = bit->second.rect;
  const std::pair<ResizeCorner, QPointF> corners[4] = {
      {ResizeCorner::kTopLeft, {r.l, r.t}},
      {ResizeCorner::kTopRight, {r.r, r.t}},
      {ResizeCorner::kBottomLeft, {r.l, r.b}},
      {ResizeCorner::kBottomRight, {r.r, r.b}},
  };
  for (const auto& c : corners) {
    const double dx = world.x() - c.second.x();
    const double dy = world.y() - c.second.y();
    if (dx * dx + dy * dy <= tol_sq) {
      if (out_block_id) {
        *out_block_id = bid;
      }
      return c.first;
    }
  }
  return ResizeCorner::kNone;
}

localroute::Id CanvasTestDriver::HitTestWireSegment(
    const QPointF& world, std::size_t* out_seg_index,
    bool* out_is_vertical) const {
  const double tol =
      inter_cfg_.wire_segment_hit_px / std::max(camera_.zoom(), 0.25);
  const double tol_sq = tol * tol;
  const localroute::Rect probe{world.x() - tol, world.y() - tol,
                               world.x() + tol, world.y() + tol};
  for (localroute::Id cid : document_.ActivePage().route_index.Query(probe)) {
    const auto rit = routes_.find(cid);
    if (rit == routes_.end()) {
      continue;
    }
    const auto& pts = rit->second.points;
    for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
      if (core::PointToSegmentDistSq({world.x(), world.y()}, pts[i],
                                     pts[i + 1]) <= tol_sq) {
        if (out_seg_index) {
          *out_seg_index = i;
        }
        if (out_is_vertical) {
          *out_is_vertical = std::abs(pts[i].x - pts[i + 1].x) <= 1e-5;
        }
        return cid;
      }
    }
  }
  return 0;
}

localroute::Id CanvasTestDriver::HitTestArea(const QPointF& world) const {
  for (const auto& ann : document_.ActivePage().model.annotations()) {
    if (ann.kind == core::CanvasAnnotationKind::kArea &&
        world.x() >= ann.rect.l && world.x() <= ann.rect.r &&
        world.y() >= ann.rect.t && world.y() <= ann.rect.b) {
      return ann.id;
    }
  }
  return 0;
}

std::vector<localroute::Block> CanvasTestDriver::SnapCandidates(
    const std::unordered_set<localroute::Id>& excluded) const {
  std::vector<localroute::Block> out;
  out.reserve(blocks_.size());
  for (const auto& kv : blocks_) {
    if (excluded.count(kv.first) == 0) {
      out.push_back(kv.second);
    }
  }
  return out;
}

void CanvasTestDriver::PreviewMoveBlocks(
    const std::unordered_map<localroute::Id, localroute::Rect>& preview_rects) {
  for (const auto& kv : preview_rects) {
    const auto it = blocks_.find(kv.first);
    if (it != blocks_.end()) {
      it->second.rect = kv.second;
    }
  }
}

void CanvasTestDriver::CommitMoveBlocks(
    const std::unordered_map<localroute::Id, localroute::Rect>& before_rects,
    const std::unordered_map<localroute::Id, localroute::Rect>& after_rects) {
  PreviewMoveBlocks(after_rects);
  auto apply = [this](const std::unordered_map<localroute::Id, localroute::Rect>&
                          rects) {
    for (const auto& kv : rects) {
      if (auto it = blocks_.find(kv.first); it != blocks_.end()) {
        it->second.rect = kv.second;
      }
    }
  };
  document_.ActivePage().commands.Push(
      std::make_unique<core::LambdaCommand>(
          "Move Blocks", [apply, before_rects]() { apply(before_rects); },
          [apply, after_rects]() { apply(after_rects); }),
      /*already_applied=*/true);
}

void CanvasTestDriver::PreviewResizeBlock(localroute::Id id,
                                          const localroute::Rect& rect) {
  if (auto it = blocks_.find(id); it != blocks_.end()) {
    it->second.rect = rect;
  }
}

void CanvasTestDriver::CommitResizeBlock(localroute::Id id,
                                         const localroute::Rect& before_rect,
                                         const localroute::Rect& after_rect) {
  PreviewResizeBlock(id, after_rect);
  document_.ActivePage().commands.Push(
      std::make_unique<core::LambdaCommand>(
          "Resize Block", [this, id, before_rect]() {
            PreviewResizeBlock(id, before_rect);
          },
          [this, id, after_rect]() { PreviewResizeBlock(id, after_rect); }),
      true);
}

bool CanvasTestDriver::CanConnectPins(const PinHitResult& a,
                                      const PinHitResult& b) const {
  if (!a.valid || !b.valid) {
    return false;
  }
  return !(a.block_id == b.block_id && a.pin_id == b.pin_id);
}

localroute::Id CanvasTestDriver::CommitAddWire(const PinHitResult& a,
                                               const PinHitResult& b) {
  const localroute::Id cid = AddWire(a.block_id, a.pin_id, b.block_id, b.pin_id);
  const localroute::Conn conn = conns_.at(cid);
  const localroute::Route route = routes_.at(cid);
  document_.ActivePage().commands.Push(
      std::make_unique<core::LambdaCommand>(
          "Add Wire",
          [this, cid]() {
            conns_.erase(cid);
            routes_.erase(cid);
            document_.ActivePage().route_index.Remove(cid);
          },
          [this, cid, conn, route]() {
            conns_[cid] = conn;
            routes_[cid] = route;
            document_.ActivePage().route_index.Upsert(
                cid, core::PointsBounds(route.points));
          }),
      true);
  return cid;
}

void CanvasTestDriver::PreviewWireSegmentOffset(localroute::Id conn_id,
                                                std::size_t seg_index,
                                                double delta_axis) {
  auto rit = routes_.find(conn_id);
  if (rit == routes_.end() || seg_index + 1 >= rit->second.points.size()) {
    return;
  }
  localroute::Point& a = rit->second.points[seg_index];
  localroute::Point& b = rit->second.points[seg_index + 1];
  if (std::abs(a.x - b.x) <= 1e-5) {
    a.x += delta_axis;
    b.x += delta_axis;
  } else {
    a.y += delta_axis;
    b.y += delta_axis;
  }
  rit->second.user_modified = true;
}

void CanvasTestDriver::CommitWireRoute(localroute::Id conn_id,
                                       const localroute::Route& before_route,
                                       const localroute::Route& after_route) {
  routes_[conn_id] = after_route;
  document_.ActivePage().route_index.Upsert(
      conn_id, core::PointsBounds(after_route.points));
  document_.ActivePage().commands.Push(
      std::make_unique<core::LambdaCommand>(
          "Edit Wire",
          [this, conn_id, before_route]() {
            routes_[conn_id] = before_route;
            document_.ActivePage().route_index.Upsert(
                conn_id, core::PointsBounds(before_route.points));
          },
          [this, conn_id, after_route]() {
            routes_[conn_id] = after_route;
            document_.ActivePage().route_index.Upsert(
                conn_id, core::PointsBounds(after_route.points));
          }),
      true);
}

void CanvasTestDriver::CommitMoveArea(localroute::Id area_id,
                                      const localroute::Rect& before_rect,
                                      const localroute::Rect& after_rect,
                                      bool /*move_contained_blocks*/) {
  for (auto& ann : document_.ActivePage().model.annotations()) {
    if (ann.id == area_id) {
      ann.rect = after_rect;
    }
  }
  document_.ActivePage().commands.Push(
      std::make_unique<core::LambdaCommand>(
          "Move Area",
          [this, area_id, before_rect]() {
            for (auto& ann : document_.ActivePage().model.annotations()) {
              if (ann.id == area_id) ann.rect = before_rect;
            }
          },
          [this, area_id, after_rect]() {
            for (auto& ann : document_.ActivePage().model.annotations()) {
              if (ann.id == area_id) ann.rect = after_rect;
            }
          }),
      true);
}

localroute::Id CanvasTestDriver::CommitAddAnnotation(
    core::CanvasAnnotationKind kind, const localroute::Rect& rect,
    const std::string& text) {
  const localroute::Id aid = next_ann_id_++;
  core::CanvasAnnotation ann;
  ann.id = aid;
  ann.kind = kind;
  ann.rect = rect;
  ann.text = text;
  document_.ActivePage().model.annotations().push_back(ann);
  return aid;
}

void CanvasTestDriver::CommitBlockStyleCopy(localroute::Id target_id,
                                            std::uint32_t fill_color,
                                            std::uint32_t foreground_color) {
  if (auto* vis = document_.ActivePage().model.FindBlock(target_id)) {
    vis->fill_color = fill_color;
    vis->foreground_color = foreground_color;
  }
}

void CanvasTestDriver::CommitRepositionPin(localroute::Id block_id,
                                           localroute::Id pin_id, double rel_x,
                                           double rel_y, unsigned dirs) {
  auto bit = blocks_.find(block_id);
  if (bit == blocks_.end()) {
    return;
  }
  for (auto& p : bit->second.pins) {
    if (p.id == pin_id) {
      p.x = rel_x;
      p.y = rel_y;
      p.dirs = dirs;
      break;
    }
  }
}

void CanvasTestDriver::FitToView() {
  if (blocks_.empty()) {
    return;
  }
  localroute::Rect b = blocks_.begin()->second.rect;
  for (const auto& kv : blocks_) {
    b.l = std::min(b.l, kv.second.rect.l);
    b.t = std::min(b.t, kv.second.rect.t);
    b.r = std::max(b.r, kv.second.rect.r);
    b.b = std::max(b.b, kv.second.rect.b);
  }
  camera_.FitRect(b, inter_cfg_.fit_padding_fraction,
                  inter_cfg_.fit_padding_min_px, inter_cfg_.minimum_zoom,
                  inter_cfg_.maximum_zoom);
}

void CanvasTestDriver::DeleteSelection() {
  auto& sel = document_.ActivePage().selection;
  for (localroute::Id bid : sel.selected_blocks()) {
    blocks_.erase(bid);
    document_.ActivePage().model.RemoveBlock(bid);
  }
  for (localroute::Id cid : sel.selected_conns()) {
    conns_.erase(cid);
    routes_.erase(cid);
    document_.ActivePage().route_index.Remove(cid);
    document_.ActivePage().model.RemoveSignal(cid);
  }
  sel.Clear();
}

bool CanvasTestDriver::Undo() { return document_.ActivePage().commands.Undo(); }

bool CanvasTestDriver::Redo() { return document_.ActivePage().commands.Redo(); }

}  // namespace canvas::interaction
