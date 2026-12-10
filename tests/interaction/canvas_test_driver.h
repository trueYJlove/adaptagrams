// Headless L2 IInteractionHost driver with deterministic virtual clock.
// Lets interaction tests drive InteractionController via StepTime() and events.
// See docs/guide/15_testing_and_benchmarks.md

#ifndef LOCALROUTE_CANVAS_INTERACTION_CANVAS_TEST_DRIVER_H_
#define LOCALROUTE_CANVAS_INTERACTION_CANVAS_TEST_DRIVER_H_

#include <QImage>
#include <QPointF>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "canvas/core/canvas_document.h"
#include "canvas/core/canvas_geometry_core.h"
#include "canvas/core/interaction_config.h"
#include "canvas/core/snap_engine.h"
#include "canvas/core/theme_config.h"
#include "canvas/interaction/interaction_controller.h"
#include "canvas/interaction/interaction_tool.h"
#include "canvas/render/render_pass.h"
#include "canvas/render/viewport_camera.h"

namespace canvas::interaction {

/// Headless L2 test host executing real InteractionController / IInteractionTool
/// flows without QWidget or platform window events.
class CanvasTestDriver final : public IInteractionHost {
 public:
  CanvasTestDriver(int viewport_w = 1000, int viewport_h = 700,
                   double dpr = 1.0);

  localroute::Id AddBlock(const std::string& type_id, const std::string& name,
                          const localroute::Rect& rect, int left_pins = 1,
                          int right_pins = 1, int top_pins = 0,
                          int bottom_pins = 0);
  localroute::Id AddWire(localroute::Id src_block, localroute::Id src_pin,
                         localroute::Id dst_block, localroute::Id dst_pin);
  localroute::Id AddArea(const std::string& title, const localroute::Rect& rect,
                         std::uint32_t color = 0);

  ToolResult MousePress(const QPointF& world_pos,
                        MouseButton button = MouseButton::kLeft,
                        std::uint32_t mods = kModNone,
                        std::int64_t timestamp_ms = 0);
  ToolResult MouseMove(const QPointF& world_pos, std::uint32_t mods = kModNone,
                       std::int64_t timestamp_ms = 0);
  ToolResult MouseRelease(const QPointF& world_pos,
                          MouseButton button = MouseButton::kLeft,
                          std::uint32_t mods = kModNone,
                          std::int64_t timestamp_ms = 0);
  void Drag(const QPointF& from_world, const QPointF& to_world,
            MouseButton button = MouseButton::kLeft,
            std::uint32_t mods = kModNone);
  ToolResult Wheel(const QPointF& screen_pos, int delta_y,
                   std::uint32_t mods = kModNone);
  ToolResult KeyPress(int key, std::uint32_t mods = kModNone,
                      std::int64_t timestamp_ms = 0, bool auto_repeat = false);
  ToolResult KeyRelease(int key, std::uint32_t mods = kModNone,
                        std::int64_t timestamp_ms = 0);
  // Advances the deterministic virtual clock (ms) for debounce/timer tests
  // without sleeping or depending on wall-clock QTimer ticks.
  void StepTime(std::int64_t now_ms);

  QImage RenderImage();

  InteractionController& controller() { return controller_; }
  const InteractionController& controller() const { return controller_; }
  core::InteractionConfig& mutable_interaction_config() { return inter_cfg_; }
  core::ThemeConfig& mutable_theme_config() { return theme_cfg_; }
  core::CanvasDocument& document() { return document_; }
  const core::CanvasDocument& document() const { return document_; }
  render::ViewportCamera& camera() { return camera_; }
  const render::ViewportCamera& camera() const { return camera_; }
  std::unordered_map<localroute::Id, localroute::Block>& mutable_blocks() {
    return blocks_;
  }
  const std::unordered_map<localroute::Id, localroute::Block>& blocks() const {
    return blocks_;
  }
  const std::unordered_map<localroute::Id, localroute::Conn>& conns() const {
    return conns_;
  }
  const std::unordered_map<localroute::Id, localroute::Route>& routes() const {
    return routes_;
  }

  // IInteractionHost implementation:
  core::CanvasDocument& Document() override { return document_; }
  const core::CanvasDocument& Document() const override { return document_; }
  render::ViewportCamera& Camera() override { return camera_; }
  const render::ViewportCamera& Camera() const override { return camera_; }
  const core::InteractionConfig& InteractionCfg() const override {
    return inter_cfg_;
  }
  const core::ThemeConfig& ThemeCfg() const override { return theme_cfg_; }
  const std::unordered_map<localroute::Id, localroute::Block>& Blocks()
      const override {
    return blocks_;
  }
  const std::unordered_map<localroute::Id, localroute::Conn>& Conns()
      const override {
    return conns_;
  }
  const std::unordered_map<localroute::Id, localroute::Route>& Routes()
      const override {
    return routes_;
  }

  localroute::Id HitTestBlock(const QPointF& world) const override;
  PinHitResult HitTestPin(const QPointF& world) const override;
  ResizeCorner HitTestResizeCorner(
      const QPointF& world, localroute::Id* out_block_id) const override;
  localroute::Id HitTestWireSegment(const QPointF& world,
                                    std::size_t* out_seg_index,
                                    bool* out_is_vertical) const override;
  localroute::Id HitTestArea(const QPointF& world) const override;

  std::vector<localroute::Block> SnapCandidates(
      const std::unordered_set<localroute::Id>& excluded) const override;
  core::SnapEngine& Snap() override { return snap_engine_; }
  core::SnapState& GetSnapState() override { return snap_state_; }

  void PreviewMoveBlocks(
      const std::unordered_map<localroute::Id, localroute::Rect>&
          preview_rects) override;
  void CommitMoveBlocks(
      const std::unordered_map<localroute::Id, localroute::Rect>& before_rects,
      const std::unordered_map<localroute::Id, localroute::Rect>&
          after_rects) override;
  void PreviewResizeBlock(localroute::Id id,
                          const localroute::Rect& rect) override;
  void CommitResizeBlock(localroute::Id id,
                         const localroute::Rect& before_rect,
                         const localroute::Rect& after_rect) override;

  bool CanConnectPins(const PinHitResult& a,
                      const PinHitResult& b) const override;
  localroute::Id CommitAddWire(const PinHitResult& a,
                               const PinHitResult& b) override;
  void PreviewWireSegmentOffset(localroute::Id conn_id, std::size_t seg_index,
                                double delta_axis) override;
  void CommitWireRoute(localroute::Id conn_id,
                       const localroute::Route& before_route,
                       const localroute::Route& after_route) override;

  void CommitMoveArea(localroute::Id area_id,
                      const localroute::Rect& before_rect,
                      const localroute::Rect& after_rect,
                      bool move_contained_blocks) override;
  localroute::Id CommitAddAnnotation(core::CanvasAnnotationKind kind,
                                     const localroute::Rect& rect,
                                     const std::string& text) override;
  void CommitBlockStyleCopy(localroute::Id target_id,
                            std::uint32_t fill_color,
                            std::uint32_t foreground_color) override;
  void CommitRepositionPin(localroute::Id block_id, localroute::Id pin_id,
                           double rel_x, double rel_y,
                           unsigned dirs) override;

  void FitToView() override;
  void DeleteSelection() override;
  bool Undo() override;
  bool Redo() override;

 private:
  void RebuildStraightRoute(localroute::Id cid);

  core::CanvasDocument document_;
  core::ThemeConfig theme_cfg_;
  core::InteractionConfig inter_cfg_;
  render::ViewportCamera camera_;
  render::RenderPipeline pipeline_;
  core::SnapEngine snap_engine_;
  core::SnapState snap_state_;
  InteractionController controller_;

  std::unordered_map<localroute::Id, localroute::Block> blocks_;
  std::unordered_map<localroute::Id, localroute::Conn> conns_;
  std::unordered_map<localroute::Id, localroute::Route> routes_;
  localroute::Id next_block_id_ = 1;
  localroute::Id next_conn_id_ = 1;
  localroute::Id next_ann_id_ = 1;
};

}  // namespace canvas::interaction

#endif  // LOCALROUTE_CANVAS_INTERACTION_CANVAS_TEST_DRIVER_H_
