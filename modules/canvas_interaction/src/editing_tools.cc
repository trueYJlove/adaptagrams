// Implements wiring, wire-edit, resize, area, annotation, and port tools.
// Layer: L2 canvas_interaction (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/13_canvas_interaction.md

#include <Qt>
#include <algorithm>
#include <cmath>
#include <memory>

#include "canvas/core/theme_config.h"
#include "canvas/interaction/builtin_tools.h"
#include "canvas/interaction/interaction_tool.h"

namespace canvas::interaction {

std::unique_ptr<IInteractionTool> MakeIdleSelectTool();
std::unique_ptr<IInteractionTool> MakeMoveBlocksTool();
std::unique_ptr<IInteractionTool> MakeMarqueeTool();
std::unique_ptr<IInteractionTool> MakePanSpaceTool();
std::unique_ptr<IInteractionTool> MakeZoomBoxTool();

namespace {

class WiringTool final : public IInteractionTool {
 public:
  const char* Name() const override { return "wiring"; }

  ToolResult OnMousePress(const PointerEvent& e,
                          InteractionContext& ctx) override {
    if (e.button != MouseButton::kLeft) {
      return ToolResult::kIgnored;
    }
    src_pin_ = ctx.pending_wire_pin.valid ? ctx.pending_wire_pin
                                          : ctx.host.HitTestPin(e.world_pos);
    ctx.pending_wire_pin = PinHitResult{};
    if (!src_pin_.valid) {
      return ToolResult::kFinishTool;
    }
    cur_world_ = e.world_pos;
    active_ = true;
    return ToolResult::kHandled;
  }

  ToolResult OnMouseMove(const PointerEvent& e,
                          InteractionContext& /*ctx*/) override {
    if (active_) {
      cur_world_ = e.world_pos;
    }
    return ToolResult::kHandled;
  }

  ToolResult OnMouseRelease(const PointerEvent& e,
                            InteractionContext& ctx) override {
    if (!active_) {
      return ToolResult::kFinishTool;
    }
    const PinHitResult dst = ctx.host.HitTestPin(e.world_pos);
    if (dst.valid && ctx.host.CanConnectPins(src_pin_, dst)) {
      ctx.host.CommitAddWire(src_pin_, dst);
    }
    active_ = false;
    return ToolResult::kFinishTool;
  }

  void OnCancel(InteractionContext& /*ctx*/) override { active_ = false; }

  void PaintOverlay(QPainter& painter, const render::RenderSceneSnapshot& scene,
                    const InteractionContext& /*ctx*/) const override {
    if (!active_) {
      return;
    }
    QPen pen(QColor::fromRgba(static_cast<QRgb>(scene.theme.selection)), 1.5,
             Qt::DashLine);
    pen.setCosmetic(true);
    painter.setPen(pen);
    const QPointF p0(src_pin_.world_pos.x, src_pin_.world_pos.y);
    const QPointF mid(cur_world_.x(), p0.y());
    painter.drawLine(p0, mid);
    painter.drawLine(mid, cur_world_);
  }

  CursorShape ActiveCursor(const InteractionContext& /*ctx*/) const override {
    return CursorShape::kCrosshair;
  }

 private:
  bool active_ = false;
  PinHitResult src_pin_;
  QPointF cur_world_;
};

class WireEditTool final : public IInteractionTool {
 public:
  const char* Name() const override { return "wire_edit"; }

  ToolResult OnMousePress(const PointerEvent& e,
                          InteractionContext& ctx) override {
    conn_id_ = ctx.pending_wire_edit_conn_id;
    seg_index_ = ctx.pending_wire_edit_seg_index;
    is_vertical_ = ctx.pending_wire_edit_vertical;
    start_world_ = e.world_pos;
    const auto rit = ctx.host.Routes().find(conn_id_);
    if (conn_id_ == 0 || rit == ctx.host.Routes().end()) {
      return ToolResult::kFinishTool;
    }
    before_route_ = rit->second;
    active_ = true;
    return ToolResult::kHandled;
  }

  ToolResult OnMouseMove(const PointerEvent& e,
                          InteractionContext& ctx) override {
    if (!active_) {
      return ToolResult::kFinishTool;
    }
    const double delta = is_vertical_ ? (e.world_pos.x() - start_world_.x())
                                      : (e.world_pos.y() - start_world_.y());
    ctx.host.PreviewWireSegmentOffset(conn_id_, seg_index_, delta);
    return ToolResult::kHandled;
  }

  ToolResult OnMouseRelease(const PointerEvent& /*e*/,
                            InteractionContext& ctx) override {
    if (active_) {
      const auto rit = ctx.host.Routes().find(conn_id_);
      if (rit != ctx.host.Routes().end()) {
        ctx.host.CommitWireRoute(conn_id_, before_route_, rit->second);
      }
    }
    active_ = false;
    return ToolResult::kFinishTool;
  }

  void OnCancel(InteractionContext& ctx) override {
    if (active_) {
      ctx.host.CommitWireRoute(conn_id_, before_route_, before_route_);
    }
    active_ = false;
  }

 private:
  bool active_ = false;
  localroute::Id conn_id_ = 0;
  std::size_t seg_index_ = 0;
  bool is_vertical_ = false;
  QPointF start_world_;
  localroute::Route before_route_;
};

class ResizeBlockTool final : public IInteractionTool {
 public:
  const char* Name() const override { return "resize_block"; }

  ToolResult OnMousePress(const PointerEvent& e,
                          InteractionContext& ctx) override {
    block_id_ = ctx.pending_resize_block_id;
    corner_ = ctx.pending_resize_corner;
    const auto bit = ctx.host.Blocks().find(block_id_);
    if (block_id_ == 0 || corner_ == ResizeCorner::kNone ||
        bit == ctx.host.Blocks().end()) {
      return ToolResult::kFinishTool;
    }
    before_rect_ = bit->second.rect;
    cur_rect_ = before_rect_;
    start_world_ = e.world_pos;
    active_ = true;
    return ToolResult::kHandled;
  }

  ToolResult OnMouseMove(const PointerEvent& e,
                          InteractionContext& ctx) override {
    if (!active_) {
      return ToolResult::kFinishTool;
    }
    const double dx = e.world_pos.x() - start_world_.x();
    const double dy = e.world_pos.y() - start_world_.y();
    const double min_dim =
        std::max(core::ThemeTokens::kMinimumBlockSizePx,
                 ctx.host.InteractionCfg().minimum_block_size_px);

    localroute::Rect r = before_rect_;
    if (corner_ == ResizeCorner::kTopLeft ||
        corner_ == ResizeCorner::kBottomLeft) {
      double w = r.r - (r.l + dx);
      double h = 100.0;
      core::ClampBlockDimensions(&w, &h, min_dim);
      r.l = r.r - w;
    } else {
      double w = (r.r + dx) - r.l;
      double h = 100.0;
      core::ClampBlockDimensions(&w, &h, min_dim);
      r.r = r.l + w;
    }

    if (corner_ == ResizeCorner::kTopLeft ||
        corner_ == ResizeCorner::kTopRight) {
      double w = 100.0;
      double h = r.b - (r.t + dy);
      core::ClampBlockDimensions(&w, &h, min_dim);
      r.t = r.b - h;
    } else {
      double w = 100.0;
      double h = (r.b + dy) - r.t;
      core::ClampBlockDimensions(&w, &h, min_dim);
      r.b = r.t + h;
    }

    cur_rect_ = r;
    ctx.host.PreviewResizeBlock(block_id_, cur_rect_);
    return ToolResult::kHandled;
  }

  ToolResult OnMouseRelease(const PointerEvent& /*e*/,
                            InteractionContext& ctx) override {
    if (active_) {
      ctx.host.CommitResizeBlock(block_id_, before_rect_, cur_rect_);
    }
    active_ = false;
    return ToolResult::kFinishTool;
  }

  void OnCancel(InteractionContext& ctx) override {
    if (active_) {
      ctx.host.PreviewResizeBlock(block_id_, before_rect_);
    }
    active_ = false;
  }

 private:
  bool active_ = false;
  localroute::Id block_id_ = 0;
  ResizeCorner corner_ = ResizeCorner::kNone;
  localroute::Rect before_rect_{};
  localroute::Rect cur_rect_{};
  QPointF start_world_;
};

class AreaEditTool final : public IInteractionTool {
 public:
  const char* Name() const override { return "area_edit"; }

  ToolResult OnMousePress(const PointerEvent& e,
                          InteractionContext& ctx) override {
    area_id_ = ctx.pending_area_id;
    start_world_ = e.world_pos;
    detach_ = (e.modifiers & kModAlt) != 0;
    const auto& anns = ctx.host.Document().ActivePage().model.annotations();
    for (const auto& a : anns) {
      if (a.id == area_id_ && a.kind == core::CanvasAnnotationKind::kArea) {
        before_rect_ = a.rect;
        cur_rect_ = a.rect;
        active_ = true;
        return ToolResult::kHandled;
      }
    }
    return ToolResult::kFinishTool;
  }

  ToolResult OnMouseMove(const PointerEvent& e,
                          InteractionContext& /*ctx*/) override {
    if (!active_) {
      return ToolResult::kFinishTool;
    }
    const double dx = e.world_pos.x() - start_world_.x();
    const double dy = e.world_pos.y() - start_world_.y();
    cur_rect_ = {before_rect_.l + dx, before_rect_.t + dy,
                 before_rect_.r + dx, before_rect_.b + dy};
    return ToolResult::kHandled;
  }

  ToolResult OnMouseRelease(const PointerEvent& /*e*/,
                            InteractionContext& ctx) override {
    if (active_) {
      ctx.host.CommitMoveArea(area_id_, before_rect_, cur_rect_, !detach_);
    }
    active_ = false;
    return ToolResult::kFinishTool;
  }

  void OnCancel(InteractionContext& /*ctx*/) override { active_ = false; }

 private:
  bool active_ = false;
  bool detach_ = false;
  localroute::Id area_id_ = 0;
  localroute::Rect before_rect_{};
  localroute::Rect cur_rect_{};
  QPointF start_world_;
};

class AnnotationTool final : public IInteractionTool {
 public:
  const char* Name() const override { return "annotation"; }

  ToolResult OnMousePress(const PointerEvent& e,
                          InteractionContext& ctx) override {
    if (e.button != MouseButton::kLeft) {
      return ToolResult::kIgnored;
    }
    const localroute::Rect rect{e.world_pos.x(), e.world_pos.y(),
                                e.world_pos.x() + 180.0,
                                e.world_pos.y() + 64.0};
    ctx.host.CommitAddAnnotation(core::CanvasAnnotationKind::kNote, rect,
                                 "Annotation");
    return ToolResult::kFinishTool;
  }

  CursorShape ActiveCursor(const InteractionContext& /*ctx*/) const override {
    return CursorShape::kCrosshair;
  }
};

class SubsystemPortTool final : public IInteractionTool {
 public:
  const char* Name() const override { return "subsystem_port"; }

  ToolResult OnMousePress(const PointerEvent& e,
                          InteractionContext& ctx) override {
    const PinHitResult pin = ctx.host.HitTestPin(e.world_pos);
    if (!pin.valid) {
      return ToolResult::kFinishTool;
    }
    pin_ = pin;
    active_ = true;
    return ToolResult::kHandled;
  }

  ToolResult OnMouseRelease(const PointerEvent& e,
                            InteractionContext& ctx) override {
    if (active_) {
      const auto bit = ctx.host.Blocks().find(pin_.block_id);
      if (bit != ctx.host.Blocks().end()) {
        const localroute::Rect& r = bit->second.rect;
        const double bw = std::max(1.0, r.r - r.l);
        const double bh = std::max(1.0, r.b - r.t);
        const double rx = std::clamp((e.world_pos.x() - r.l) / bw, 0.0, 1.0);
        const double ry = std::clamp((e.world_pos.y() - r.t) / bh, 0.0, 1.0);
        ctx.host.CommitRepositionPin(pin_.block_id, pin_.pin_id, rx, ry,
                                     pin_.dirs);
      }
    }
    active_ = false;
    return ToolResult::kFinishTool;
  }

 private:
  bool active_ = false;
  PinHitResult pin_;
};

class FormatPainterTool final : public IInteractionTool {
 public:
  const char* Name() const override { return "format_painter"; }

  ToolResult OnMousePress(const PointerEvent& e,
                          InteractionContext& ctx) override {
    if (e.button != MouseButton::kLeft) {
      return ToolResult::kIgnored;
    }
    const localroute::Id bid = ctx.host.HitTestBlock(e.world_pos);
    if (bid == 0) {
      return ToolResult::kFinishTool;
    }
    const auto* vis = ctx.host.Document().ActivePage().model.FindBlock(bid);
    if (!ctx.has_copied_style) {
      if (vis) {
        ctx.copied_fill_color = vis->fill_color;
        ctx.copied_foreground_color = vis->foreground_color;
        ctx.has_copied_style = true;
      }
      return ToolResult::kHandled;
    }
    ctx.host.CommitBlockStyleCopy(bid, ctx.copied_fill_color,
                                  ctx.copied_foreground_color);
    return ToolResult::kHandled;
  }

  void OnExit(InteractionContext& ctx) override {
    ctx.has_copied_style = false;
  }

  CursorShape ActiveCursor(const InteractionContext& /*ctx*/) const override {
    return CursorShape::kPointingHand;
  }
};

}  // namespace

void RegisterDefaultInteractionTools(InteractionController& controller) {
  controller.RegisterTool(MakeIdleSelectTool());
  controller.RegisterTool(MakeMoveBlocksTool());
  controller.RegisterTool(MakeMarqueeTool());
  controller.RegisterTool(MakePanSpaceTool());
  controller.RegisterTool(MakeZoomBoxTool());
  controller.RegisterTool(std::make_unique<WiringTool>());
  controller.RegisterTool(std::make_unique<WireEditTool>());
  controller.RegisterTool(std::make_unique<ResizeBlockTool>());
  controller.RegisterTool(std::make_unique<AreaEditTool>());
  controller.RegisterTool(std::make_unique<AnnotationTool>());
  controller.RegisterTool(std::make_unique<SubsystemPortTool>());
  controller.RegisterTool(std::make_unique<FormatPainterTool>());
  controller.SetIdleToolName("idle_select");
}

}  // namespace canvas::interaction
