// Headless L2 interaction contract test suite (test_canvas_interaction).
// Exercises InteractionController and tools through CanvasTestDriver.
// See docs/guide/15_testing_and_benchmarks.md

#include <QGuiApplication>
#include <QImage>
#include <Qt>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "canvas_test_driver.h"

namespace {

void Require(bool cond, const char* msg) {
  if (!cond) {
    throw std::runtime_error(msg);
  }
}

}  // namespace

int main(int argc, char* argv[]) {
  QGuiApplication app(argc, argv);
  try {
    // 1) All 12 built-in IInteractionTools registered.
    {
      canvas::interaction::CanvasTestDriver driver;
      Require(driver.controller().ToolCount() == 12,
              "CanvasTestDriver must register all 12 built-in tools");
      Require(std::string(driver.controller().ActiveToolName()) ==
                  "idle_select",
              "Initial active tool must be idle_select");
    }

    // 2) MoveBlocksTool: snap alignment, undo/redo, and Esc rollback.
    {
      canvas::interaction::CanvasTestDriver driver;
      const localroute::Id b1 = driver.AddBlock(
          "builtin.basic.block", "B1", {100.0, 100.0, 180.0, 160.0}, 1, 1);
      const localroute::Id b2 = driver.AddBlock(
          "builtin.basic.block", "B2", {300.0, 100.0, 380.0, 160.0}, 1, 1);
      driver.AddWire(b1, 200, b2, 100);

      // Drag b1 from center (140, 130) by (+40, +2) -> port tolerance catches dy=2 back to 0!
      driver.Drag({140.0, 130.0}, {180.0, 132.0});
      const localroute::Rect after = driver.blocks().at(b1).rect;
      Require(std::abs(after.l - 140.0) < 1e-6 &&
                  std::abs(after.t - 100.0) < 1e-6,
              "MoveBlocksTool must snap port y cleanly back to 100.0");

      Require(driver.Undo(), "Undo after block move must succeed");
      const localroute::Rect undone = driver.blocks().at(b1).rect;
      Require(std::abs(undone.l - 100.0) < 1e-6,
              "Undo must restore exact initial rect");
      Require(driver.Redo(), "Redo after block move must succeed");
      Require(std::abs(driver.blocks().at(b1).rect.l - 140.0) < 1e-6,
              "Redo must restore moved rect");

      // Mid-drag Escape must revert preview without pushing undo.
      const std::size_t undo_before =
          driver.document().ActivePage().commands.UndoCount();
      driver.MousePress({180.0, 130.0});
      driver.MouseMove({210.0, 170.0});
      driver.KeyPress(Qt::Key_Escape);
      Require(std::abs(driver.blocks().at(b1).rect.l - 140.0) < 1e-6 &&
                  driver.document().ActivePage().commands.UndoCount() ==
                      undo_before,
              "Esc during MoveBlocksTool must cancel cleanly without pushing undo");
    }

    // 3) ResizeBlockTool: corner resize clamps >= 5x5 px floor.
    {
      canvas::interaction::CanvasTestDriver driver;
      const localroute::Id b = driver.AddBlock(
          "builtin.basic.block", "Tiny", {100.0, 100.0, 180.0, 160.0});
      driver.MousePress({140.0, 130.0});
      driver.MouseRelease({140.0, 130.0});
      driver.Drag({180.0, 160.0}, {50.0, 50.0});
      const localroute::Rect r = driver.blocks().at(b).rect;
      Require(std::abs((r.r - r.l) - 5.0) < 1e-6 &&
                  std::abs((r.b - r.t) - 5.0) < 1e-6,
              "ResizeBlockTool must enforce >= 5.0 x 5.0 px floor");
    }

    // 4) MarqueeTool: intersection vs containment + kEmptyMarquee flag.
    {
      canvas::interaction::CanvasTestDriver driver;
      driver.AddBlock("builtin.basic.block", "M1",
                      {100.0, 100.0, 180.0, 160.0});
      driver.mutable_interaction_config().block_selection =
          canvas::core::MarqueeSelectionPolicy::kIntersection;
      driver.Drag({80.0, 80.0}, {120.0, 120.0});
      Require(driver.document().ActivePage().selection.selected_blocks().size() == 1,
              "kIntersection marquee must select partially overlapping block");

      driver.mutable_interaction_config().block_selection =
          canvas::core::MarqueeSelectionPolicy::kContainment;
      driver.Drag({80.0, 80.0}, {120.0, 120.0});
      Require(driver.document().ActivePage().selection.selected_blocks().empty(),
              "kContainment marquee must not select partially overlapping block");

      driver.Drag({500.0, 500.0}, {620.0, 620.0});
      Require(driver.controller().context().empty_marquee_triggered,
              "Empty canvas marquee drag must set empty_marquee_triggered");
    }

    // 5) PanSpaceTool: short tap Fit, long hold Minimap, pan drag, Space+0.
    {
      canvas::interaction::CanvasTestDriver driver(1000, 600, 1.0);
      driver.AddBlock("builtin.basic.block", "P1",
                      {400.0, 300.0, 600.0, 420.0});

      // Short Space tap (< minimap_delay_ms=250) fits view.
      driver.KeyPress(Qt::Key_Space, canvas::interaction::kModNone, 100);
      driver.KeyRelease(Qt::Key_Space, canvas::interaction::kModNone, 180);
      Require(driver.camera().zoom() > 1.5,
              "Short Space tap must fit view to diagram");

      // Long Space hold (>= 250ms) enables minimap then disables on release.
      driver.KeyPress(Qt::Key_Space, canvas::interaction::kModNone, 1000);
      driver.StepTime(1300);
      Require(driver.controller().context().minimap_visible,
              "Holding Space past minimap_delay_ms must expose minimap");
      driver.KeyPress(Qt::Key_0, canvas::interaction::kModNone, 1320);
      Require(std::abs(driver.camera().zoom() - 1.0) < 1e-9,
              "Space+0 must restore zoom to 100%");
      driver.KeyRelease(Qt::Key_Space, canvas::interaction::kModNone, 1400);
      Require(!driver.controller().context().minimap_visible,
              "Releasing Space must hide minimap");
    }

    // 6) Inline Editing Guard on ShortcutRegistry.
    {
      canvas::interaction::CanvasTestDriver driver;
      driver.controller().SetInlineEditingActive(true);
      Require(driver.controller().mode() ==
                  canvas::interaction::CanvasMode::kMovement,
              "Default mode must be kMovement");
      driver.KeyPress(Qt::Key_M);
      Require(driver.controller().mode() ==
                  canvas::interaction::CanvasMode::kMovement,
              "Inline Editing Guard must block M mode toggle");
      driver.KeyPress(Qt::Key_Escape);
      Require(!driver.controller().inline_editing_active(),
              "Escape must exit inline editing guard");
      driver.KeyPress(Qt::Key_M);
      Require(driver.controller().mode() ==
                  canvas::interaction::CanvasMode::kSelection,
              "M key must toggle CanvasMode when not inline editing");
    }

    // 7) WiringTool + ZoomBoxTool + FormatPainterTool + headless RenderImage.
    {
      canvas::interaction::CanvasTestDriver driver(800, 600, 1.0);
      const localroute::Id b1 = driver.AddBlock(
          "builtin.basic.block", "W1", {50.0, 100.0, 130.0, 160.0}, 1, 1);
      const localroute::Id b2 = driver.AddBlock(
          "builtin.basic.block", "W2", {250.0, 100.0, 330.0, 160.0}, 1, 1);

      // Pin right of W1 is (130, 130); pin left of W2 is (250, 130).
      driver.Drag({130.0, 130.0}, {250.0, 130.0});
      Require(driver.conns().size() == 1,
              "WiringTool must connect compatible pins");

      // Self-same-pin drag must not add a second wire.
      driver.Drag({130.0, 130.0}, {130.0, 130.0});
      Require(driver.conns().size() == 1,
              "Same-pin drop must not create duplicate/degenerate wire");

      // FormatPainter copies style from W1 -> W2.
      driver.document().ActivePage().model.FindBlock(b1)->fill_color =
          0xFFCCEEFF;
      driver.controller().ActivateTool("format_painter");
      driver.MousePress({90.0, 130.0});
      driver.MousePress({290.0, 130.0});
      Require(driver.document().ActivePage().model.FindBlock(b2)->fill_color ==
                  0xFFCCEEFF,
              "FormatPainterTool must copy fill color to target block");
      driver.KeyPress(Qt::Key_Escape);
      Require(std::string(driver.controller().ActiveToolName()) ==
                  "idle_select",
              "Esc must return FormatPainterTool to idle_select");

      // ZoomBoxTool fits region.
      driver.controller().ActivateTool("zoom_box");
      driver.Drag({40.0, 80.0}, {340.0, 200.0});
      Require(driver.camera().zoom() > 1.5,
              "ZoomBoxTool must zoom into dragged world region");

      const QImage rendered = driver.RenderImage();
      Require(!rendered.isNull() && rendered.width() == 800,
              "CanvasTestDriver::RenderImage must produce valid offscreen QImage");
    }

    std::cout << "CANVAS_INTERACTION_TESTS_PASS" << std::endl;
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "CANVAS_INTERACTION_TESTS_FAIL: " << e.what() << std::endl;
    return 1;
  }
}
