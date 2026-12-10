// Implements idle select, move blocks, marquee, space-pan, and zoom-box tools.
// Layer: L2 canvas_interaction (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/13_canvas_interaction.md

#include <Qt>
#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "canvas/interaction/builtin_tools.h"
#include "canvas/interaction/interaction_tool.h"

namespace canvas::interaction {
namespace {

class IdleSelectTool final : public IInteractionTool {
 public:
  const char* Name() const override { return "idle_select"; }

  void OnEnter(InteractionContext& /*ctx*/) override { ResetPressState(); }

  ToolResult OnMousePress(const PointerEvent& e,
                          InteractionContext& ctx) override {
    if (e.button != MouseButton::kLeft) {
      return ToolResult::kIgnored;
    }
    ResetPressState();
    press_event_ = e;
    has_press_ = true;

    localroute::Id resize_bid = 0;
    const ResizeCorner corner =
        ctx.host.HitTestResizeCorner(e.world_pos, &resize_bid);
    if (corner != ResizeCorner::kNone && resize_bid != 0 &&
        ctx.request_transition) {
      ctx.pending_resize_block_id = resize_bid;
      ctx.pending_resize_corner = corner;
      return ctx.request_transition("resize_block", &e);
    }

    const PinHitResult pin_hit = ctx.host.HitTestPin(e.world_pos);
    if (pin_hit.valid && ctx.request_transition) {
      ctx.pending_wire_pin = pin_hit;
      return ctx.request_transition("wiring", &e);
    }

    auto& sel = ctx.host.Document().ActivePage().selection;
    const localroute::Id bid = ctx.host.HitTestBlock(e.world_pos);
    if (bid != 0) {
      if ((e.modifiers & kModControl) != 0) {
        sel.ToggleBlock(bid);
      } else if (!sel.IsBlockSelected(bid)) {
        sel.SelectSingleBlock(bid);
      }
      pressed_block_id_ = bid;
      return ToolResult::kHandled;
    }

    std::size_t seg_idx = 0;
    bool is_vert = false;
    const localroute::Id cid =
        ctx.host.HitTestWireSegment(e.world_pos, &seg_idx, &is_vert);
    if (cid != 0) {
      if ((e.modifiers & kModControl) != 0) {
        sel.ToggleConn(cid);
      } else {
        sel.SelectSingleConn(cid);
      }
      pressed_wire_id_ = cid;
      pressed_seg_idx_ = seg_idx;
      pressed_seg_vert_ = is_vert;
      return ToolResult::kHandled;
    }

    const localroute::Id aid = ctx.host.HitTestArea(e.world_pos);
    if (aid != 0) {
      if ((e.modifiers & kModControl) != 0) {
        sel.ToggleArea(aid);
      } else {
        sel.SelectSingleArea(aid);
      }
      pressed_area_id_ = aid;
      return ToolResult::kHandled;
    }

    if ((e.modifiers & kModControl) == 0) {
      sel.Clear();
    }
    return ToolResult::kHandled;
  }

  ToolResult OnMouseMove(const PointerEvent& e,
                          InteractionContext& ctx) override {
    if (!has_press_ || !ctx.request_transition) {
      return ToolResult::kIgnored;
    }
    const double dist = std::hypot(e.screen_pos.x() - press_event_.screen_pos.x(),
                                   e.screen_pos.y() - press_event_.screen_pos.y());
    if (dist < 4.0) {
      return ToolResult::kHandled;
    }

    if (pressed_block_id_ != 0) {
      has_press_ = false;
      return ctx.request_transition("move_blocks", &press_event_);
    }
    if (pressed_wire_id_ != 0) {
      ctx.pending_wire_edit_conn_id = pressed_wire_id_;
      ctx.pending_wire_edit_seg_index = pressed_seg_idx_;
      ctx.pending_wire_edit_vertical = pressed_seg_vert_;
      has_press_ = false;
      return ctx.request_transition("wire_edit", &press_event_);
    }
    if (pressed_area_id_ != 0) {
      ctx.pending_area_id = pressed_area_id_;
      has_press_ = false;
      return ctx.request_transition("area_edit", &press_event_);
    }

    has_press_ = false;
    return ctx.request_transition("marquee", &press_event_);
  }

  ToolResult OnMouseRelease(const PointerEvent& /*e*/,
                            InteractionContext& /*ctx*/) override {
    ResetPressState();
    return ToolResult::kHandled;
  }

  ToolResult OnWheel(const WheelEvent& e, InteractionContext& ctx) override {
    if (e.delta_y == 0) {
      return ToolResult::kIgnored;
    }
    const auto& cfg = ctx.host.InteractionCfg();
    const bool ctrl = (e.modifiers & kModControl) != 0;
    const bool should_zoom =
        cfg.scroll_wheel_controls_zoom ? !ctrl : ctrl;
    auto& cam = ctx.host.Camera();
    if (should_zoom) {
      const double step = std::max(1.01, cfg.wheel_zoom_step);
      const double factor = (e.delta_y > 0) ? step : (1.0 / step);
      cam.SetZoomAtAnchor(cam.zoom() * factor, e.screen_pos, cfg.minimum_zoom,
                          cfg.maximum_zoom);
    } else {
      const double pan_px = (e.delta_y > 0 ? 1.0 : -1.0) * cfg.wheel_pan_step_px;
      if ((e.modifiers & kModShift) != 0) {
        cam.PanByScreenDelta(pan_px, 0.0);
      } else {
        cam.PanByScreenDelta(0.0, pan_px);
      }
    }
    return ToolResult::kHandled;
  }

 private:
  void ResetPressState() {
    has_press_ = false;
    pressed_block_id_ = 0;
    pressed_wire_id_ = 0;
    pressed_seg_idx_ = 0;
    pressed_seg_vert_ = false;
    pressed_area_id_ = 0;
  }

  bool has_press_ = false;
  PointerEvent press_event_;
  localroute::Id pressed_block_id_ = 0;
  localroute::Id pressed_wire_id_ = 0;
  std::size_t pressed_seg_idx_ = 0;
  bool pressed_seg_vert_ = false;
  localroute::Id pressed_area_id_ = 0;
};

// Architecture note: Desktop CanvasWidget currently reuses ShortcutRegistry
// directly while handling pointer drags via CanvasWidget::DragKind, whereas
// InteractionController and the 12 IInteractionTool implementations (including
// MoveBlocksTool) form the headless interaction contract verified by
// test_canvas_interaction.
// See docs/guide/03_end_to_end_drag_journey.md
// See docs/guide/13_canvas_interaction.md
class MoveBlocksTool final : public IInteractionTool {
 public:
  const char* Name() const override { return "move_blocks"; }

  ToolResult OnMousePress(const PointerEvent& e,
                          InteractionContext& ctx) override {
    start_world_ = e.world_pos;
    before_rects_.clear();
    last_guides_.clear();
    ctx.host.GetSnapState().Reset();

    const auto& sel = ctx.host.Document().ActivePage().selection.selected_blocks();
    const auto& all = ctx.host.Blocks();
    for (localroute::Id id : sel) {
      const auto it = all.find(id);
      if (it != all.end()) {
        before_rects_.emplace(id, it->second.rect);
      }
    }
    active_ = !before_rects_.empty();
    return active_ ? ToolResult::kHandled : ToolResult::kFinishTool;
  }

  ToolResult OnMouseMove(const PointerEvent& e,
                          InteractionContext& ctx) override {
    if (!active_) {
      return ToolResult::kFinishTool;
    }
    double dx = e.world_pos.x() - start_world_.x();
    double dy = e.world_pos.y() - start_world_.y();
    if ((e.modifiers & kModShift) != 0) {
      if (std::abs(dx) >= std::abs(dy)) {
        dy = 0.0;
      } else {
        dx = 0.0;
      }
    }

    last_guides_.clear();
    if ((e.modifiers & kModAlt) == 0 && before_rects_.size() == 1) {
      const localroute::Id moving_id = before_rects_.begin()->first;
      const auto bit = ctx.host.Blocks().find(moving_id);
      if (bit != ctx.host.Blocks().end()) {
        localroute::Block base_blk = bit->second;
        base_blk.rect = before_rects_.at(moving_id);
        std::unordered_set<localroute::Id> excl{moving_id};
        const auto candidates = ctx.host.SnapCandidates(excl);
        std::vector<localroute::Conn> conns;
        for (const auto& kv : ctx.host.Conns()) {
          conns.push_back(kv.second);
        }
        const core::SnapResult sr = ctx.host.Snap().ComputeSnap(
            base_blk, dx, dy, candidates, ctx.host.Camera().zoom(),
            ctx.host.InteractionCfg(), &ctx.host.GetSnapState(), conns);
        dx = sr.dx;
        dy = sr.dy;
        last_guides_ = sr.guides;
      }
    }

    after_rects_.clear();
    for (const auto& kv : before_rects_) {
      after_rects_.emplace(
          kv.first, localroute::Rect{kv.second.l + dx, kv.second.t + dy,
                                     kv.second.r + dx, kv.second.b + dy});
    }
    ctx.host.PreviewMoveBlocks(after_rects_);
    return ToolResult::kHandled;
  }

  ToolResult OnMouseRelease(const PointerEvent& /*e*/,
                            InteractionContext& ctx) override {
    if (active_ && !after_rects_.empty()) {
      ctx.host.CommitMoveBlocks(before_rects_, after_rects_);
    }
    active_ = false;
    last_guides_.clear();
    return ToolResult::kFinishTool;
  }

  void OnCancel(InteractionContext& ctx) override {
    if (active_ && !before_rects_.empty()) {
      ctx.host.PreviewMoveBlocks(before_rects_);
    }
    active_ = false;
    last_guides_.clear();
  }

  void PaintOverlay(QPainter& painter, const render::RenderSceneSnapshot& scene,
                    const InteractionContext& /*ctx*/) const override {
    if (last_guides_.empty()) {
      return;
    }
    QPen pen(QColor::fromRgba(static_cast<QRgb>(scene.theme.smart_guide)),
             scene.theme.smart_guide_width_px, Qt::DashLine);
    pen.setCosmetic(true);
    painter.setPen(pen);
    for (const core::SnapGuideLine& g : last_guides_) {
      if (g.vertical) {
        painter.drawLine(QPointF(g.coord, g.span_min),
                         QPointF(g.coord, g.span_max));
      } else {
        painter.drawLine(QPointF(g.span_min, g.coord),
                         QPointF(g.span_max, g.coord));
      }
    }
  }

  CursorShape ActiveCursor(const InteractionContext& /*ctx*/) const override {
    return CursorShape::kSizeAll;
  }

 private:
  bool active_ = false;
  QPointF start_world_;
  std::unordered_map<localroute::Id, localroute::Rect> before_rects_;
  std::unordered_map<localroute::Id, localroute::Rect> after_rects_;
  std::vector<core::SnapGuideLine> last_guides_;
};

class MarqueeTool final : public IInteractionTool {
 public:
  const char* Name() const override { return "marquee"; }

  ToolResult OnMousePress(const PointerEvent& e,
                          InteractionContext& ctx) override {
    start_world_ = e.world_pos;
    cur_world_ = e.world_pos;
    additive_ = (e.modifiers & kModControl) != 0;
    active_ = true;
    ctx.empty_marquee_triggered = false;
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
    cur_world_ = e.world_pos;
    active_ = false;

    const localroute::Rect box{
        std::min(start_world_.x(), cur_world_.x()),
        std::min(start_world_.y(), cur_world_.y()),
        std::max(start_world_.x(), cur_world_.x()),
        std::max(start_world_.y(), cur_world_.y())};

    const bool containment = (ctx.host.InteractionCfg().block_selection ==
                              core::MarqueeSelectionPolicy::kContainment);
    auto& sel = ctx.host.Document().ActivePage().selection;
    std::unordered_set<localroute::Id> matched_blocks;
    if (additive_) {
      matched_blocks = sel.selected_blocks();
    }
    for (const auto& kv : ctx.host.Blocks()) {
      const localroute::Rect& r = kv.second.rect;
      const bool hit = containment
                           ? (r.l >= box.l && r.r <= box.r && r.t >= box.t &&
                              r.b <= box.b)
                           : r.Intersects(box);
      if (hit) {
        matched_blocks.insert(kv.first);
      }
    }

    if (!matched_blocks.empty()) {
      sel.SetSelectedBlocks(std::move(matched_blocks));
    } else if (!additive_) {
      sel.Clear();
      if ((box.r - box.l) >= 8.0 && (box.b - box.t) >= 8.0) {
        ctx.empty_marquee_triggered = true;
      }
    }
    return ToolResult::kFinishTool;
  }

  void OnCancel(InteractionContext& /*ctx*/) override { active_ = false; }

  void PaintOverlay(QPainter& painter, const render::RenderSceneSnapshot& scene,
                    const InteractionContext& /*ctx*/) const override {
    if (!active_) {
      return;
    }
    const QRectF r(QPointF(std::min(start_world_.x(), cur_world_.x()),
                           std::min(start_world_.y(), cur_world_.y())),
                   QPointF(std::max(start_world_.x(), cur_world_.x()),
                           std::max(start_world_.y(), cur_world_.y())));
    QPen pen(QColor::fromRgba(static_cast<QRgb>(scene.theme.selection)),
             scene.theme.marquee_outline_px);
    pen.setCosmetic(true);
    painter.setPen(pen);
    painter.setBrush(
        QColor::fromRgba(static_cast<QRgb>(scene.theme.marquee_fill)));
    painter.drawRect(r);
  }

 private:
  bool active_ = false;
  bool additive_ = false;
  QPointF start_world_;
  QPointF cur_world_;
};

class PanSpaceTool final : public IInteractionTool {
 public:
  const char* Name() const override { return "pan_space"; }

  void OnEnter(InteractionContext& ctx) override {
    minimap_activated_ = false;
    pan_dragged_ = false;
    combo_used_ = false;
    mouse_down_ = false;
    ctx.minimap_visible = false;
  }

  void OnExit(InteractionContext& ctx) override {
    ctx.minimap_visible = false;
    mouse_down_ = false;
  }

  ToolResult OnKeyPress(const KeyEvent& e, InteractionContext& ctx) override {
    if (e.key == Qt::Key_Space && !e.is_auto_repeat) {
      space_down_ms_ = e.timestamp_ms;
      return ToolResult::kHandled;
    }
    if (e.key == Qt::Key_0) {
      ctx.host.Camera().Reset100KeepingCenter();
      combo_used_ = true;
      return ToolResult::kHandled;
    }
    if (e.key == Qt::Key_F) {
      ctx.host.FitToView();
      combo_used_ = true;
      return ToolResult::kHandled;
    }
    return ToolResult::kHandled;
  }

  void AdvanceTime(std::int64_t now_ms, InteractionContext& ctx) override {
    if (!pan_dragged_ &&
        now_ms - space_down_ms_ >= ctx.host.InteractionCfg().minimap_delay_ms) {
      minimap_activated_ = true;
      ctx.minimap_visible = true;
    }
  }

  ToolResult OnMousePress(const PointerEvent& e,
                          InteractionContext& /*ctx*/) override {
    if (e.button == MouseButton::kLeft) {
      mouse_down_ = true;
      last_screen_ = e.screen_pos;
      return ToolResult::kHandled;
    }
    return ToolResult::kIgnored;
  }

  ToolResult OnMouseMove(const PointerEvent& e,
                          InteractionContext& ctx) override {
    if (!mouse_down_) {
      return ToolResult::kHandled;
    }
    const QPointF delta = e.screen_pos - last_screen_;
    last_screen_ = e.screen_pos;
    ctx.host.Camera().PanByScreenDelta(delta.x(), delta.y());
    pan_dragged_ = true;
    return ToolResult::kHandled;
  }

  ToolResult OnMouseRelease(const PointerEvent& /*e*/,
                            InteractionContext& /*ctx*/) override {
    mouse_down_ = false;
    return ToolResult::kHandled;
  }

  ToolResult OnKeyRelease(const KeyEvent& e, InteractionContext& ctx) override {
    if (e.key != Qt::Key_Space) {
      return ToolResult::kIgnored;
    }
    AdvanceTime(e.timestamp_ms, ctx);
    const bool short_tap =
        !pan_dragged_ && !minimap_activated_ && !combo_used_ &&
        (e.timestamp_ms - space_down_ms_ <
         ctx.host.InteractionCfg().minimap_delay_ms);
    ctx.minimap_visible = false;
    if (short_tap) {
      ctx.host.FitToView();
    }
    return ToolResult::kFinishTool;
  }

  CursorShape ActiveCursor(const InteractionContext& /*ctx*/) const override {
    return mouse_down_ ? CursorShape::kClosedHand : CursorShape::kOpenHand;
  }

 private:
  std::int64_t space_down_ms_ = 0;
  bool minimap_activated_ = false;
  bool pan_dragged_ = false;
  bool combo_used_ = false;
  bool mouse_down_ = false;
  QPointF last_screen_;
};

class ZoomBoxTool final : public IInteractionTool {
 public:
  const char* Name() const override { return "zoom_box"; }

  ToolResult OnMousePress(const PointerEvent& e,
                          InteractionContext& /*ctx*/) override {
    if (e.button != MouseButton::kLeft) {
      return ToolResult::kIgnored;
    }
    start_world_ = e.world_pos;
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
    cur_world_ = e.world_pos;
    active_ = false;
    const localroute::Rect region{
        std::min(start_world_.x(), cur_world_.x()),
        std::min(start_world_.y(), cur_world_.y()),
        std::max(start_world_.x(), cur_world_.x()),
        std::max(start_world_.y(), cur_world_.y())};
    if (region.r - region.l >= 8.0 && region.b - region.t >= 8.0) {
      const auto& cfg = ctx.host.InteractionCfg();
      ctx.host.Camera().FitRect(region, 0.02, 8.0, cfg.minimum_zoom,
                                cfg.maximum_zoom);
    }
    return ToolResult::kFinishTool;
  }

  void OnCancel(InteractionContext& /*ctx*/) override { active_ = false; }

  CursorShape ActiveCursor(const InteractionContext& /*ctx*/) const override {
    return CursorShape::kCrosshair;
  }

 private:
  bool active_ = false;
  QPointF start_world_;
  QPointF cur_world_;
};

}  // namespace

std::unique_ptr<IInteractionTool> MakeIdleSelectTool() {
  return std::make_unique<IdleSelectTool>();
}
std::unique_ptr<IInteractionTool> MakeMoveBlocksTool() {
  return std::make_unique<MoveBlocksTool>();
}
std::unique_ptr<IInteractionTool> MakeMarqueeTool() {
  return std::make_unique<MarqueeTool>();
}
std::unique_ptr<IInteractionTool> MakePanSpaceTool() {
  return std::make_unique<PanSpaceTool>();
}
std::unique_ptr<IInteractionTool> MakeZoomBoxTool() {
  return std::make_unique<ZoomBoxTool>();
}

}  // namespace canvas::interaction
