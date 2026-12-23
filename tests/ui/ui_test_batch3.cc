// UI integration tests (batch 3): overlays, reference styling, and viewports.
// Drives MainWindow and CanvasWidget via CanvasTestPeer under offscreen Qt.
// See docs/guide/15_testing_and_benchmarks.md

#include "ui_test_common.h"

using namespace canvas::core;

namespace ui_tests {

namespace {

void CheckThemePainting() {
  QTemporaryDir dir;
  require(dir.isValid(), "theme test needs a temporary directory");
  const auto path = dir.filePath(QStringLiteral("CanvasThemeConfig.json"));
  const auto write = [&](const QByteArray& json) {
    QFile f(path);
    require(f.open(QIODevice::WriteOnly) && f.write(json) == json.size(),
            "write theme fixture");
  };
  write(R"({
    "colors":{"virtual_bus":"#FFFF00FF","nonvirtual_bus":"#FFFF00FF",
              "array_bus":"#FFFF00FF"},
    "dimensions":{"selection_outline_px":12,"selection_glow_px":12,
                  "nonvirtual_bus_width_px":12,"resize_handle_px":11}
  })");

  canvas::core::ConfigService settings;
  CanvasWidget canvas;
  canvas.BindConfigService(&settings);
  canvas.resize(800, 500);
  canvas.SetFitAnimationMs(0);
  canvas.SetHudVisible(false);
  canvas.LoadTopology(0);
  canvas.show();
  QApplication::processEvents();
  BlockTemplate basic;
  basic.name = QStringLiteral("Basic");
  basic.width = 80;
  basic.height = 60;
  basic.left_pins = basic.right_pins = 1;
  const auto a = canvas.AddBlockFromTemplate(basic, {-150, 0});
  const auto b = canvas.AddBlockFromTemplate(basic, {150, 0});
  const auto wire = canvas.AddWire(a, 200, b, 100);
  canvas.ResetLocalView();
  CanvasTestPeer::StepSmokeSetZoomKeepingCenter(&canvas, 1.0);
  CanvasTestPeer::StepSmokeSelectBlocks(&canvas, {a});
  CanvasTestPeer::StepSmokeMouseMove(&canvas, {-150, 0});
  require(canvas.AreResizeHandlesVisibleForBlock(a),
          "theme fixture needs visible handles");

  // Same scene and device: old keys must not change a single pixel.
  const auto kinds = {SignalType::kVirtualBus, SignalType::kNonvirtualBus,
                      SignalType::kArrayBus};
  for (const auto kind : kinds) {
    canvas.mutable_canvas_model().EnsureSignal(wire).type = kind;
    settings.SetTheme(canvas::core::ThemeConfig{});
    const auto stock = canvas.grab().toImage();
    require(settings.LoadThemeFile(path) && canvas.grab().toImage() == stock,
            "legacy theme changed selection, handles or bus geometry");
  }

  // Positive controls: exercise real JSON, the writer, service notification
  // and CanvasWidget paint, rather than just comparing serialized values.
  write(R"({
    "colors":{"selection":"#FFED1134","selection_glow":"#FF21E047",
              "block_border":"#FF9700B0"},
    "dimensions":{"virtual_bus_offset_px":7,"array_bus_offset_px":7}
  })");
  canvas::core::ConfigService editor;
  require(editor.LoadThemeFile(path) && editor.SaveThemeFile(path) &&
              settings.LoadFromDirectory(dir.path()),
          "reload edited theme");
  const auto selected = canvas.grab().toImage();
  int outline = 0;
  int glow = 0;
  for (int y = 0; y < selected.height(); ++y) {
    for (int x = 0; x < selected.width(); ++x) {
      const QRgb pixel = selected.pixel(x, y);
      if (pixel == 0xFFED1134u) ++outline;
      if (pixel == 0xFF21E047u) ++glow;
    }
  }
  require(outline > 50 && glow > 50, "selection must use both saved colors");
  auto interaction = settings.interaction();
  interaction.resize_handle_px = 11;
  settings.SetInteraction(interaction);
  require(canvas.grab().toImage() != selected,
          "InteractionConfig must control the visible resize handles");

  const auto mid = CanvasTestPeer::StepSmokeWorldToScreen(&canvas, {0, 0});
  for (const auto kind : kinds) {
    canvas.mutable_canvas_model().EnsureSignal(wire).type = kind;
    const auto image = canvas.grab().toImage();
    const auto dpr = image.devicePixelRatio();
    const int x = qRound(mid.x() * dpr);
    for (const int sign : {-1, 1}) {
      const double offset = kind == SignalType::kNonvirtualBus ? 1.2 : 7.0;
      const int y = qRound((mid.y() + sign * offset) * dpr);
      bool purple = false;
      for (int dy = -1; dy <= 1; ++dy) {
        const auto color = image.pixelColor(x, y + dy);
        purple |= color.red() > color.green() + 40 &&
                  color.blue() > color.green() + 40;
      }
      require(purple,
              "both bus rails must use their expected offset and border color");
    }
  }
}

void CheckWireContainment() {
  CanvasWidget canvas;
  canvas.resize(1280, 800);
  canvas.SetFitAnimationMs(0);
  canvas.LoadTopology(0);
  canvas.show();
  QApplication::processEvents();
  BlockTemplate basic;
  basic.name = QStringLiteral("Basic");
  basic.width = 100;
  basic.height = 60;
  basic.left_pins = basic.right_pins = 1;
  const auto a = canvas.AddBlockFromTemplate(basic, {-250, -80});
  const auto b = canvas.AddBlockFromTemplate(basic, {250, 80});
  const auto wire = canvas.AddWire(a, 200, b, 100);
  const auto route = canvas.router_view().route(wire);
  require(
      route.status == localroute::Status::kValid && route.points.size() == 4,
      "containment fixture needs an orthogonal dogleg");
  CanvasDanglingSignal stub;
  stub.id = 100;
  stub.attached_block_id = a;
  stub.attached_pin_id = 200;
  stub.points = route.points;
  for (auto& point : stub.points) point.x -= 400;  // Rigid pin-follow offset.
  canvas.mutable_canvas_model().AddDanglingSignal(stub);
  stub.id = 101;
  stub.is_branch_anchor = true;
  stub.points = {{-10, 0}, {0, 0}, {150, 0}, {150, 30}, {10, 30}};
  canvas.mutable_canvas_model().AddDanglingSignal(stub);
  canvas.FitAll();
  QApplication::processEvents();

  auto select = [&](QPointF start, QPointF end, bool routed,
                    std::size_t dangling) {
    canvas.ClearSelection();
    CanvasTestPeer::StepSmokeMousePress(&canvas, start, Qt::LeftButton);
    CanvasTestPeer::StepSmokeMouseMove(&canvas, end);
    auto check = [&] {
      require(canvas.has_selected_conn() == routed &&
                  canvas.selected_dangling_count() == dangling,
              "wire marquee must hit the displayed polyline");
    };
    check();
    CanvasTestPeer::StepSmokeMouseRelease(&canvas, end, Qt::LeftButton);
    check();
  };
  select({-25, -130}, {25, 130}, true, 2);
  select({-25, -200}, {25, -150}, false, 0);
  // Freeze the pending L-shaped preview at a deterministic poll boundary.
  CanvasTestPeer::MarkCachedRoutePending(&canvas, wire);
  select({180, 90}, {220, 120}, false, 0);
  select({-215, -130}, {215, 130}, true, 2);
}

}  // namespace

void CheckMarqueeOverview() {
  CheckThemePainting();
  CheckWireContainment();
  CanvasWidget canvas;
  canvas.resize(1280, 800);
  canvas.SetFitAnimationMs(0);
  canvas.SetHudVisible(false);
  auto theme = canvas.theme_config();
  theme.marquee_fill = 0;  // Inspect actual highlights, not the rectangle tint.
  canvas.ApplyThemeConfig(theme);
  canvas.LoadTopology(1000);
  // Debug automatically starts this preset asynchronously. Compare settled
  // route renderings, not the different pending-wire paint path.
  canvas.SetRouteMode(CanvasWidget::RouteMode::kSync);
  canvas.show();
  canvas.FitAll();
  CanvasTestPeer::StepSmokeSetZoomKeepingCenter(&canvas, 0.1);
  QApplication::processEvents();
  const QImage before = canvas.grab().toImage();
  const qreal dpr = before.devicePixelRatio();
  const qreal requested = qEnvironmentVariable("QT_SCALE_FACTOR").toDouble();
  require(
      qFuzzyCompare(dpr, requested) &&
          canvas.last_visible_blocks() + canvas.last_visible_conns() > 512,
      "marquee test must exercise the large-view backdrop at requested DPR");
  const auto world = CanvasTestPeer::StepSmokeWorldBounds(&canvas);
  const QPointF start(world.l - 160, world.t - 160);
  const QPointF end(world.r + 160, world.b + 160);
  CanvasTestPeer::StepSmokeMousePress(&canvas, start, Qt::LeftButton);
  // The first cached frame already contains a nonempty hit set.
  CanvasTestPeer::StepSmokeMouseMove(&canvas, end);
  const auto blocks = canvas.selected_blocks();
  const auto wires = canvas.highlighted_conns();
  const auto kind = canvas.reference_kind();
  const auto block = canvas.reference_block_id();
  const auto wire = canvas.reference_conn_id();
  require(blocks.size() == canvas.block_count() &&
              wires.size() == canvas.conn_count() && wires.size() > 256,
          "large marquee must select all blocks and wires before release");

  const QImage selected = canvas.grab().toImage();
  const int scale = std::max(1, qRound(dpr));
  auto device = [&](double x, double y) {
    const QPointF p = CanvasTestPeer::StepSmokeWorldToScreen(&canvas, {x, y});
    return QPoint(static_cast<int>(std::floor(p.x())) * scale,
                  static_cast<int>(std::floor(p.y())) * scale);
  };
  int blue_blocks = 0;
  int blue_wires = 0;
  for (const auto& pair : canvas.router_view().all_blocks()) {
    const auto& r = pair.second.rect;
    const QPoint q = device((r.l + r.r) * 0.5, (r.t + r.b) * 0.5);
    if (selected.rect().contains(q) && selected.pixel(q) == theme.selection)
      ++blue_blocks;
  }
  for (const auto& pair : canvas.router_view().all_routes()) {
    const auto& pts = pair.second.points;
    for (std::size_t i = 1; i < pts.size(); ++i) {
      const auto a = pts[i - 1];
      const auto b = pts[i];
      if (a.y != b.y || std::abs(a.x - b.x) < 100.0) continue;
      const QPoint q = device((a.x + b.x) * 0.5, a.y);
      if (!selected.rect()
               .adjusted(0, scale + 2, 0, -(scale + 2))
               .contains(q)) {
        continue;
      }
      bool core_ok = true;
      for (int k = 0; k < scale; ++k) {
        if (selected.pixel(q + QPoint(0, k)) != theme.block_border) {
          core_ok = false;
          break;
        }
      }
      if (core_ok && selected.pixel(q + QPoint(0, -scale)) == theme.selection &&
          selected.pixel(q + QPoint(0, scale)) == theme.selection) {
        ++blue_wires;
      }
    }
  }
  require(
      blue_blocks > 256 && blue_wires > 25,
      "live overview must show solid blocks and blue halos with dark cores");

  CanvasTestPeer::StepSmokeMouseMove(&canvas, start);
  require(!canvas.selected_block_count() && !canvas.selected_conn_count(),
          "shrinking a large marquee must empty the live selection");
  const QImage empty = canvas.grab().toImage();
  const QRect center(before.width() / 4, before.height() / 4,
                     before.width() / 2, before.height() / 2);
  require(before.copy(center) == empty.copy(center),
          "marquee backdrop must not retain stale first-frame highlights");
  CanvasTestPeer::StepSmokeMouseMove(&canvas, end);
  CanvasTestPeer::StepSmokeMouseRelease(&canvas, end, Qt::LeftButton);
  require(blocks == canvas.selected_blocks() &&
              wires == canvas.highlighted_conns() &&
              kind == canvas.reference_kind() &&
              block == canvas.reference_block_id() &&
              wire == canvas.reference_conn_id(),
          "marquee re-entry and release must retain the complete set and "
          "reference");
}

void RunUiTestsBatch3(const UiTestContext& /*ctx*/) {
    // UI Batch 3: Continuous zoom up to 1000%, cosmetic line widths & soft shadows,
    // two-pass signal/arrow highlighting, live marquee, outside outlines, & font quality.
    {
      MainWindow b3_win(0);
      b3_win.resize(1280, 800);
      b3_win.show();
      QApplication::processEvents();
      CanvasWidget* b3c = b3_win.canvas_widget();
      require(b3c != nullptr, "Batch 3: canvas widget must exist");
      b3c->SetHudVisible(false);
      InteractionConfig b3_ic = b3c->interaction_config();
      b3_ic.minimap_mode = canvas::core::MinimapMode::kOff;
      b3c->ApplyInteractionConfig(b3_ic);
      require(std::abs(b3c->interaction_config().maximum_zoom - 10.0) < 1e-9,
              "Batch 3: maximum_zoom default must be 10.0 (1000%)");

      BlockTemplate u_tmpl;
      u_tmpl.name = QStringLiteral("GainNode");
      u_tmpl.block_name = QStringLiteral("GainNode");
      u_tmpl.shape = BlockShape::kStandardRect;
      u_tmpl.left_pins = 1;
      u_tmpl.right_pins = 1;
      u_tmpl.width = 64.0;
      u_tmpl.height = 48.0;

      // 3.1: Continuous zoom levels & cosmetic width + screen-constant soft shadow
      b3c->LoadTopology(0);
      const localroute::Id zb1 =
          b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 0.0));
      b3c->ClearSelection();
      b3c->ResetLocalView();
      QApplication::processEvents();

      auto pixel_at_screen = [](const QImage& img, double sx, double sy) {
        const qreal dpr = img.devicePixelRatio();
        const int px = std::clamp(static_cast<int>(std::floor(sx * dpr)), 0,
                                  img.width() - 1);
        const int py = std::clamp(static_cast<int>(std::floor(sy * dpr)), 0,
                                  img.height() - 1);
        return img.pixelColor(px, py);
      };
      auto measure_dark_vertical_px = [&](const QImage& img, double sx,
                                          double sy_center) -> double {
        const qreal dpr = img.devicePixelRatio();
        const int px = std::clamp(static_cast<int>(std::lround(sx * dpr)), 0,
                                  img.width() - 1);
        const int half_scan = static_cast<int>(std::ceil(8.0 * dpr));
        const int cy = static_cast<int>(std::lround(sy_center * dpr));
        int dark_px = 0;
        for (int dy = -half_scan; dy <= half_scan; ++dy) {
          const int py = std::clamp(cy + dy, 0, img.height() - 1);
          const QColor c = img.pixelColor(px, py);
          if (c.red() < 100 && c.green() < 100 && c.blue() < 100) {
            ++dark_px;
          }
        }
        return static_cast<double>(dark_px) / dpr;
      };

      const double zoom_samples[] = {0.73, 1.0, 2.65, 4.0, 10.0};
      for (double z : zoom_samples) {
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
        QApplication::processEvents();
        require(std::abs(b3c->zoom() - z) < 1e-6,
                "Batch 3: Continuous zoom up to 10.0 must apply without clamp or jump");
      }

      const localroute::Rect zb1_rect = b3c->router_view().block(zb1).rect;
      for (double z : {1.0, 2.65, 10.0}) {
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
        QApplication::processEvents();
        const QImage zimg = b3c->grab().toImage();
        const QPointF top_edge = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF((zb1_rect.l + zb1_rect.r) * 0.5, zb1_rect.t));
        const double border_px =
            measure_dark_vertical_px(zimg, top_edge.x(), top_edge.y());
        require(border_px >= 0.5 && border_px <= 5.0,
                "Batch 3: Cosmetic block border must stay within [0.5, 5.0] logical px at any zoom");

        const QPointF right_shadow_probe = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(
            zb1_rect.r, zb1_rect.t + (zb1_rect.b - zb1_rect.t) * 0.8));
        const double sh_scale = canvas::render::ComputeSoftShadowScale(z);
        const QColor near_shadow = pixel_at_screen(
            zimg, right_shadow_probe.x() + 2.5 * sh_scale,
            right_shadow_probe.y());
        const QColor far_bg_a = pixel_at_screen(
            zimg, right_shadow_probe.x() + 14.0 * sh_scale,
            right_shadow_probe.y());
        const QColor far_bg_b = pixel_at_screen(
            zimg, right_shadow_probe.x() + 15.0 * sh_scale,
            right_shadow_probe.y() + 1.0);
        const bool far_clean =
            (far_bg_a.red() >= 253 && far_bg_a.green() >= 253 &&
             far_bg_a.blue() >= 253) ||
            (far_bg_b.red() >= 253 && far_bg_b.green() >= 253 &&
             far_bg_b.blue() >= 253);
        require(near_shadow.red() < 252 && far_clean,
                "Batch 3: Soft shadow must scale smoothly with zoom and never diverge at 1000% zoom");
      }

      // 3.2: Scalar wire thickness at 10x + selected block outside outline + font quality
      b3c->LoadTopology(0);
      const localroute::Id wb1 =
          b3c->AddBlockFromTemplate(u_tmpl, QPointF(-68.0, 0.0));
      const localroute::Id wb2 =
          b3c->AddBlockFromTemplate(u_tmpl, QPointF(68.0, 0.0));
      const localroute::Id ww1 = b3c->AddWire(wb1, 200, wb2, 100);
      b3c->ClearSelection();
      b3c->ResetLocalView();
      CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 10.0);
      QApplication::processEvents();
      {
        const QImage wimg_10x = b3c->grab().toImage();
        const QPointF w_mid = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(0.0, 0.0));
        const double wire_px_10x =
            measure_dark_vertical_px(wimg_10x, w_mid.x(), w_mid.y());
        require(wire_px_10x >= 0.5 && wire_px_10x <= 2.5,
                "Batch 3: Scalar signal wire must stay crisp cosmetic ~1px at 1000% zoom");
      }

      // Verify selected block outer blue outline does not cover black border
      b3c->ResetLocalView();
      CanvasTestPeer::StepSmokeSelectBlocks(b3c, {wb1});
      CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 2.0);
      QApplication::processEvents();
      {
        const QImage simg = b3c->grab().toImage();
        const localroute::Rect wb1_r = b3c->router_view().block(wb1).rect;
        const QPointF top_mid = CanvasTestPeer::StepSmokeWorldToScreen(
            b3c, QPointF((wb1_r.l + wb1_r.r) * 0.5, wb1_r.t));
        const double snapped_top_x = std::round(top_mid.x());
        const double snapped_top_y = std::round(top_mid.y());
        const QColor black_edge =
            pixel_at_screen(simg, snapped_top_x, snapped_top_y);
        const QColor outer_blue =
            pixel_at_screen(simg, snapped_top_x, snapped_top_y - 2.0);
        require(black_edge.red() < 110 && black_edge.green() < 110 &&
                    black_edge.blue() < 110 &&
                    outer_blue.blue() > outer_blue.red() + 60,
                "Batch 3: Block selection outline must hug outside black "
                "border without covering it");
      }

      // Verify two-pass selected wire (pure rgb(0,0,0) core inside pure non-gradient
      // [5, 9] px blue halo), black-core blue-bordered arrow, and no static endpoint circles
      b3c->ResetLocalView();
      CanvasTestPeer::StepSmokeSelectConns(b3c, {ww1});
      CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 2.0);
      CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -120.0));
      QApplication::processEvents();
      require(b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kConn &&
                  b3c->reference_conn_id() == ww1 &&
                  !CanvasTestPeer::IsReferenceConnEnhancedForTest(b3c, ww1) &&
                  !CanvasTestPeer::ShouldDrawReferenceBlockBracketsForTest(b3c),
              "Batch 3: Single selected wire must set kConn ref without multi-select enhancement");
      const auto count_blue_halo_span = [&](const QImage& img, double sx,
                                            double sy_center) -> double {
        const qreal dpr = img.devicePixelRatio();
        const int px = std::clamp(static_cast<int>(std::lround(sx * dpr)), 0,
                                  img.width() - 1);
        const int cy = static_cast<int>(std::lround(sy_center * dpr));
        const int scan = static_cast<int>(std::ceil(12.0 * dpr));
        int blue_cnt = 0;
        for (int dy = -scan; dy <= scan; ++dy) {
          const int py = std::clamp(cy + dy, 0, img.height() - 1);
          const QColor c = img.pixelColor(px, py);
          if (c.blue() > c.red() + 50 && c.blue() > 140) {
            ++blue_cnt;
          }
        }
        return static_cast<double>(blue_cnt) / dpr;
      };
      const auto check_crisp_selected_wire =
          [&](const QImage& img, double sx, double sy_center,
              int expected_side_px, const char* err_msg) {
        const qreal dpr = img.devicePixelRatio();
        const int idpr = std::max(1, static_cast<int>(std::lround(dpr)));
        const int px = std::clamp(static_cast<int>(std::lround(sx * dpr)), 0,
                                  img.width() - 1);
        const int cy = static_cast<int>(std::lround(sy_center * dpr));
        const int scan = 10 * idpr;
        int black_cnt = 0;
        int first_black = scan + 1;
        int last_black = -scan - 1;
        int gradient_cnt = 0;
        std::vector<int> blue_rows;
        for (int dy = -scan; dy <= scan; ++dy) {
          const int py = std::clamp(cy + dy, 0, img.height() - 1);
          const QColor c = img.pixelColor(px, py);
          if (c.red() == 0 && c.green() == 0 && c.blue() == 0) {
            ++black_cnt;
            first_black = std::min(first_black, dy);
            last_black = std::max(last_black, dy);
          } else if (c.red() == 51 && c.green() == 153 && c.blue() == 255) {
            blue_rows.push_back(dy);
          } else if (c.red() == 255 && c.green() == 255 && c.blue() == 255) {
            // Pure white background
          } else {
            ++gradient_cnt;
          }
        }
        int blue_above = 0;
        int blue_below = 0;
        for (int dy : blue_rows) {
          if (dy < first_black) ++blue_above;
          if (dy > last_black) ++blue_below;
        }
        const int total_halo_logical =
            1 + (blue_above + blue_below) / idpr;
        require(gradient_cnt == 0 && black_cnt == idpr &&
                    blue_above == expected_side_px * idpr &&
                    blue_below == expected_side_px * idpr &&
                    total_halo_logical >= 5 && total_halo_logical <= 9,
                err_msg);
      };

      double single_wire_blue_span = 0.0;
      {
        const QImage wsel_img = b3c->grab().toImage();
        const QPointF w_mid = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(0.0, 0.0));
        check_crisp_selected_wire(
            wsel_img, w_mid.x(), w_mid.y(), 2,
            "Batch 3: Selected wire at 2x must have 1px rgb(0,0,0) core and non-gradient 5px halo");
        single_wire_blue_span =
            count_blue_halo_span(wsel_img, w_mid.x(), w_mid.y());

        // Check static endpoint circles are NOT drawn on selected wire when unhovered
        const localroute::Rect wb1_r = b3c->router_view().block(wb1).rect;
        const localroute::Rect wb2_r = b3c->router_view().block(wb2).rect;
        const QPointF src_pt =
            CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(wb1_r.r, 0.0));
        const QPointF dst_pt =
            CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(wb2_r.l, 0.0));
        auto has_black_core_near = [&](const QImage& img, double sx,
                                       double sy) -> bool {
          const qreal dpr = img.devicePixelRatio();
          const int px = std::clamp(static_cast<int>(std::lround(sx * dpr)), 0,
                                    img.width() - 1);
          const int cy = static_cast<int>(std::lround(sy * dpr));
          const int span = std::max(1, static_cast<int>(std::lround(dpr)));
          for (int dy = -span; dy <= span; ++dy) {
            const QColor c =
                img.pixelColor(px, std::clamp(cy + dy, 0, img.height() - 1));
            if (c.red() == 0 && c.green() == 0 && c.blue() == 0) return true;
          }
          return false;
        };
        auto has_dark_ink_near = [&](const QImage& img, double sx,
                                     double sy) -> bool {
          const qreal dpr = img.devicePixelRatio();
          const int px = std::clamp(static_cast<int>(std::lround(sx * dpr)), 0,
                                    img.width() - 1);
          const int cy = static_cast<int>(std::lround(sy * dpr));
          const int span = std::max(1, static_cast<int>(std::lround(dpr)));
          for (int dy = -span; dy <= span; ++dy) {
            const QColor c =
                img.pixelColor(px, std::clamp(cy + dy, 0, img.height() - 1));
            if (c.red() < 60 && c.green() < 60 && c.blue() < 60) return true;
          }
          return false;
        };
        const QColor src_outer =
            pixel_at_screen(wsel_img, src_pt.x() + 3.0, src_pt.y() - 4.0);
        const bool src_outer_has_ref_ring =
            (src_outer.blue() > src_outer.red() + 40 &&
             src_outer.green() < 140 && src_outer.red() < 100);
        require(has_black_core_near(wsel_img, src_pt.x() + 2.0, src_pt.y()) &&
                    !src_outer_has_ref_ring &&
                    has_dark_ink_near(wsel_img, dst_pt.x() - 2.0, dst_pt.y()),
                "Batch 3: Unhovered selected wire must not draw static endpoint circles");

        // Hovering connected source pin must reveal endpoint reattach circle
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(wb1_r.r, 0.0));
        QApplication::processEvents();
        const QImage whov_img = b3c->grab().toImage();
        const QColor hov_center =
            pixel_at_screen(whov_img, src_pt.x() + 1.0, src_pt.y());
        bool found_hov_ring = false;
        const qreal hdpr = whov_img.devicePixelRatio();
        const int hcx = static_cast<int>(std::lround(src_pt.x() * hdpr));
        const int hcy = static_cast<int>(std::lround(src_pt.y() * hdpr));
        for (int dx = 0; dx <= static_cast<int>(7 * hdpr); ++dx) {
          for (int dy = -static_cast<int>(6 * hdpr);
               dy <= -static_cast<int>(2 * hdpr); ++dy) {
            const QColor rc = whov_img.pixelColor(
                std::clamp(hcx + dx, 0, whov_img.width() - 1),
                std::clamp(hcy + dy, 0, whov_img.height() - 1));
            if (rc.blue() > rc.red() + 60 && rc.red() < 120) {
              found_hov_ring = true;
              break;
            }
          }
          if (found_hov_ring) break;
        }
        require(hov_center.red() > 220 && hov_center.green() > 220 &&
                    hov_center.blue() > 220 && found_hov_ring,
                "Batch 3: Hovering connected pin on selected wire must show endpoint circle");
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -120.0));
        QApplication::processEvents();

        // Check crisp non-gradient solid halo at 100%, 400%, and 1000% integer zooms
        for (const auto& z_side :
             {std::make_pair(1.0, 2), std::make_pair(4.0, 3),
              std::make_pair(10.0, 3)}) {
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z_side.first);
          QApplication::processEvents();
          const QImage zsel_img = b3c->grab().toImage();
          const QPointF zw_mid = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(0.0, 0.0));
          check_crisp_selected_wire(
              zsel_img, zw_mid.x(), zw_mid.y(), z_side.second,
              "Batch 3: Selected wire across integer zooms [1x..10x] must stay pure black core + solid 5..7px halo");
        }
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 2.0);
        QApplication::processEvents();

        // Check arrow at right pin of ww1 (world x = 36.0, y = 0.0 -> body 8px wide at 2x = 16px)
        const double pin_x = wb2_r.l;
        const QPointF arr_center =
            CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(pin_x - 3.5, 0.0));
        const QColor arr_core =
            pixel_at_screen(wsel_img, arr_center.x(), arr_center.y());
        bool found_arrow_blue_edge = false;
        const qreal dpr = wsel_img.devicePixelRatio();
        const int apx = std::clamp(
            static_cast<int>(std::lround(arr_center.x() * dpr)), 0,
            wsel_img.width() - 1);
        const int apy = static_cast<int>(std::lround(arr_center.y() * dpr));
        for (int dy = -static_cast<int>(10 * dpr);
             dy <= static_cast<int>(10 * dpr); ++dy) {
          const int py = std::clamp(apy + dy, 0, wsel_img.height() - 1);
          const QColor c = wsel_img.pixelColor(apx, py);
          if (c.blue() > c.red() + 50 && c.blue() > 140) {
            found_arrow_blue_edge = true;
            break;
          }
        }
        require(arr_core.red() < 90 && arr_core.green() < 90 &&
                    arr_core.blue() < 90 && found_arrow_blue_edge,
                "Batch 3: Selected wire arrowhead must keep solid black core with outer blue outline");

        // 3.2b: SumCircle curved-boundary gap test: zoom-responsive arrow halo,
        // zero flat wire-halo protrusion past arrow tip, and unbroken black core.
        b3c->LoadTopology(0);
        BlockTemplate sum_tmpl = u_tmpl;
        sum_tmpl.name = QStringLiteral("Sum");
        sum_tmpl.block_name = QStringLiteral("Sum");
        sum_tmpl.kind = BlockKind::kSum;
        sum_tmpl.shape = BlockShape::kSumCircle;
        sum_tmpl.main_parameter = QStringLiteral("++");
        sum_tmpl.left_pins = 2;
        sum_tmpl.right_pins = 1;
        sum_tmpl.width = 96.0;
        sum_tmpl.height = 96.0;
        const localroute::Id sum_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-80.0, -24.0));
        const localroute::Id sum_dst =
            b3c->AddBlockFromTemplate(sum_tmpl, QPointF(100.0, 0.0));
        const localroute::Id sum_w = b3c->AddWire(sum_src, 200, sum_dst, 100);
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeSelectConns(b3c, {sum_w});
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -180.0));

        const localroute::Rect sum_dst_r = b3c->router_view().block(sum_dst).rect;
        const double sum_tip_x = sum_dst_r.l;
        const double sum_tip_y =
            sum_dst_r.t + 0.25 * (sum_dst_r.b - sum_dst_r.t);

        auto measure_arrow_wrap_side = [&](const QImage& img, double sx,
                                           double sy) -> double {
          const qreal img_dpr = img.devicePixelRatio();
          const int px = std::clamp(static_cast<int>(std::lround(sx * img_dpr)),
                                    0, img.width() - 1);
          const int cy = static_cast<int>(std::lround(sy * img_dpr));
          const int scan = static_cast<int>(std::ceil(28.0 * img_dpr));
          int blue_above = 0;
          for (int dy = 1; dy <= scan; ++dy) {
            const int py = std::clamp(cy - dy, 0, img.height() - 1);
            const QColor c = img.pixelColor(px, py);
            if (c.blue() > c.red() + 50 && c.blue() > 140) ++blue_above;
          }
          return static_cast<double>(blue_above) / img_dpr;
        };

        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 1.0);
        QApplication::processEvents();
        const QImage sum_img_1x = b3c->grab().toImage();
        const QPointF arr_mid_1x =
            CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(sum_tip_x - 4.0, sum_tip_y));
        const double wrap_1x =
            measure_arrow_wrap_side(sum_img_1x, arr_mid_1x.x(), arr_mid_1x.y());

        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 4.0);
        QApplication::processEvents();
        const QImage sum_img_4x = b3c->grab().toImage();
        const QPointF arr_mid_4x =
            CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(sum_tip_x - 4.0, sum_tip_y));
        const double wrap_4x =
            measure_arrow_wrap_side(sum_img_4x, arr_mid_4x.x(), arr_mid_4x.y());
        require(wrap_1x >= 1.5 && wrap_4x >= 3.5 && wrap_4x > wrap_1x + 1.0,
                "Batch 3: Selected arrow outer blue halo must scale up with zoom (4x > 1x)");

        // White gap in front of SumCircle top-left pin (world x=52.0 .. 58.43, y=-24.0):
        // With Qt::RoundJoin, outer arrow margin is 4px @ 4x; verify clean taper to 0 by +6px.
        const QPointF sum_tip_4x =
            CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(sum_tip_x, sum_tip_y));
        const double span_front_1 = count_blue_halo_span(
            sum_img_4x, sum_tip_4x.x() + 1.0, sum_tip_4x.y());
        const double span_front_3 = count_blue_halo_span(
            sum_img_4x, sum_tip_4x.x() + 3.0, sum_tip_4x.y());
        const double span_front_6 = count_blue_halo_span(
            sum_img_4x, sum_tip_4x.x() + 6.0, sum_tip_4x.y());
        require(span_front_1 > span_front_3 && span_front_3 > span_front_6 &&
                    span_front_6 <= 0.5,
                "Batch 3: Wire highlight must not protrude as a flat bar past arrowhead into SumCircle gap");

        // Verify 1px black wire core stays continuous across arrowhead base (world x=sum_tip_x-8.0).
        for (double wx = sum_tip_x - 9.5; wx <= sum_tip_x - 6.5; wx += 0.5) {
          const QPointF bp =
              CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(wx, sum_tip_y));
          require(has_dark_ink_near(sum_img_4x, bp.x(), bp.y()),
                  "Batch 3: Selected wire black core must cross arrowhead base cleanly without blue seam");
        }

        // 3.2c: Regression checks for the 5 signal/arrow fidelity fixes:
        // (1) Arrowhead exact mirror symmetry wrt 1px wire axis at 100% and 175%
        // (2) Zero 1px corner gap on orthogonal bends at 175%
        // (3) Physical wires default to pure black 1px and uniform H/V width at 135%/175%
        // (4) Rounded highlight pens (Qt::RoundCap + Qt::RoundJoin) & rounded outer corner
        require(!b3c->physical_domains_color_enabled(),
                "Batch 3: physical_domains_color_enabled default must be false");
        {
          const QPen w_pen = canvas::render::MakeSelectedWireHaloPen(
              QColor(51, 153, 255), 2.0, false);
          const QPen a_pen = canvas::render::MakeSelectedArrowHaloPen(
              QColor(51, 153, 255), 2.0, false);
          require(w_pen.capStyle() == Qt::RoundCap &&
                      w_pen.joinStyle() == Qt::RoundJoin &&
                      a_pen.capStyle() == Qt::RoundCap &&
                      a_pen.joinStyle() == Qt::RoundJoin,
                  "Batch 3: Highlight wire & arrow pens must use Qt::RoundCap + Qt::RoundJoin");
        }

        // (1) Unselected horizontal arrowhead mirror symmetry at 100% and 175%
        b3c->LoadTopology(0);
        const localroute::Id sym_l =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-80.0, 0.0));
        const localroute::Id sym_r =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(80.0, 0.0));
        b3c->AddWire(sym_l, 200, sym_r, 100);
        b3c->ClearSelection();
        b3c->ResetLocalView();
        const double sym_tip_x = b3c->router_view().block(sym_r).rect.l;
        for (double z : {1.0, 1.75}) {
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
          QApplication::processEvents();
          const QImage sym_img = b3c->grab().toImage();
          const qreal sdpr = sym_img.devicePixelRatio();
          const int sidpr = std::max(1, static_cast<int>(std::lround(sdpr)));
          for (double back : {3.0, 5.5}) {
            const QPointF sp =
                CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(sym_tip_x - back, 0.0));
            const int px = std::clamp(static_cast<int>(std::lround(sp.x() * sdpr)),
                                      0, sym_img.width() - 1);
            const int iy = static_cast<int>(std::lround(sp.y()));
            int dark_top = 0;
            int dark_bot = 0;
            for (int d = 1; d <= 12 * sidpr; ++d) {
              const int py_top = std::clamp(iy * sidpr - d, 0, sym_img.height() - 1);
              const int py_bot = std::clamp(iy * sidpr + sidpr - 1 + d, 0,
                                            sym_img.height() - 1);
              const QColor ct = sym_img.pixelColor(px, py_top);
              const QColor cb = sym_img.pixelColor(px, py_bot);
              require(std::abs(ct.red() - cb.red()) <= 2 &&
                          std::abs(ct.green() - cb.green()) <= 2 &&
                          std::abs(ct.blue() - cb.blue()) <= 2,
                      "Batch 3: Orthogonal arrowhead must be mirror-symmetric across 1px wire axis at 100%/175%");
              if (ct.red() < 120) ++dark_top;
              if (cb.red() < 120) ++dark_bot;
            }
            const int min_wing = (back >= 5.0 ? 2 : 1) * sidpr;
            require(dark_top >= min_wing && dark_top == dark_bot,
                    "Batch 3: Symmetric arrow wings must contain equal dark pixel counts");
          }
        }

        // (2) Control/scalar orthogonal Z/L-bend wire at 135% and 175%:
        //     fixed 1px pure black with zero 1px corner gap.
        b3c->LoadTopology(0);
        const localroute::Id c_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-100.0, -40.0));
        const localroute::Id c_dst =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(100.0, 40.0));
        const localroute::Id c_cid = b3c->AddWire(c_src, 200, c_dst, 100);
        const auto& c_pts = b3c->router_view().route(c_cid).points;
        require(c_pts.size() >= 3,
                "Batch 3: Offset control blocks must produce multi-segment orthogonal bend");
        localroute::Point corner_pt{};
        localroute::Point h_mid{};
        localroute::Point v_mid{};
        bool found_hv_corner = false;
        for (std::size_t i = 1; i + 1 < c_pts.size(); ++i) {
          const localroute::Point& a = c_pts[i - 1];
          const localroute::Point& b = c_pts[i];
          const localroute::Point& c = c_pts[i + 1];
          const bool ab_h = std::abs(a.y - b.y) <= 1e-3 && std::abs(a.x - b.x) > 10.0;
          const bool bc_v = std::abs(b.x - c.x) <= 1e-3 && std::abs(b.y - c.y) > 10.0;
          const bool ab_v = std::abs(a.x - b.x) <= 1e-3 && std::abs(a.y - b.y) > 10.0;
          const bool bc_h = std::abs(b.y - c.y) <= 1e-3 && std::abs(b.x - c.x) > 10.0;
          if (ab_h && bc_v) {
            corner_pt = b;
            h_mid = {(a.x + b.x) * 0.5, a.y};
            v_mid = {b.x, (b.y + c.y) * 0.5};
            found_hv_corner = true;
            break;
          }
          if (ab_v && bc_h) {
            corner_pt = b;
            v_mid = {a.x, (a.y + b.y) * 0.5};
            h_mid = {(b.x + c.x) * 0.5, b.y};
            found_hv_corner = true;
            break;
          }
        }
        require(found_hv_corner,
                "Batch 3: Control route must expose an orthogonal H/V corner");

        b3c->ClearSelection();
        b3c->ResetLocalView();
        for (double z : {1.35, 1.75}) {
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
          QApplication::processEvents();
          const QImage pimg = b3c->grab().toImage();
          const qreal pdpr = pimg.devicePixelRatio();
          const int pidpr = std::max(1, static_cast<int>(std::lround(pdpr)));
          const QPointF c_scr =
              CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(corner_pt.x, corner_pt.y));
          const int cix = static_cast<int>(std::lround(c_scr.x()));
          const int ciy = static_cast<int>(std::lround(c_scr.y()));
          const QColor c_px = pimg.pixelColor(
              std::clamp(cix * pidpr, 0, pimg.width() - 1),
              std::clamp(ciy * pidpr, 0, pimg.height() - 1));
          require(c_px == QColor(0, 0, 0),
                  "Batch 3: Control orthogonal corner at 135%/175% must have zero 1px gap and pure black");

          const QPointF hm_scr =
              CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(h_mid.x, h_mid.y));
          const int hpx = std::clamp(static_cast<int>(std::lround(hm_scr.x() * pdpr)),
                                     0, pimg.width() - 1);
          const int hiy = static_cast<int>(std::lround(hm_scr.y()));
          int h_black = 0;
          for (int dy = -4 * pidpr; dy <= 4 * pidpr; ++dy) {
            const QColor c = pimg.pixelColor(
                hpx, std::clamp(hiy * pidpr + dy, 0, pimg.height() - 1));
            if (c == QColor(0, 0, 0)) ++h_black;
          }
          const QPointF vm_scr =
              CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(v_mid.x, v_mid.y));
          const int vix = static_cast<int>(std::lround(vm_scr.x()));
          const int vpy = std::clamp(static_cast<int>(std::lround(vm_scr.y() * pdpr)),
                                     0, pimg.height() - 1);
          int v_black = 0;
          for (int dx = -4 * pidpr; dx <= 4 * pidpr; ++dx) {
            const QColor c = pimg.pixelColor(
                std::clamp(vix * pidpr + dx, 0, pimg.width() - 1), vpy);
            if (c == QColor(0, 0, 0)) ++v_black;
          }
          require(h_black == pidpr && v_black == pidpr,
                  "Batch 3: Control wire H and V segments at 135%/175% must both be strictly 1px wide");
        }

        // (3) Electrical/physical wire zoom sync, equal H/V thickness, default pure black,
        //     domain color toggle, and seamless collinear alignment with borderless symbol leads.
        b3c->LoadTopology(0);
        const auto& b3_reg = canvas::core::BlockRegistry::Default();
        const auto* d_tx = b3_reg.FindByTypeId("builtin.power.transmission_line");
        const auto* d_res = b3_reg.FindByTypeId("builtin.physical.resistor");
        require(d_tx && d_res,
                "Batch 3: Missing transmission_line or resistor descriptor");
        BlockTemplate tx_tmpl = MakeTemplateFromDescriptor(*d_tx);
        BlockTemplate r_tmpl = MakeTemplateFromDescriptor(*d_res);
        const localroute::Id p_src =
            b3c->AddBlockFromTemplate(r_tmpl, QPointF(-100.0, -40.0));
        const localroute::Id p_dst =
            b3c->AddBlockFromTemplate(tx_tmpl, QPointF(80.0, 20.0));
        const localroute::Id p_cid = b3c->AddWire(p_src, 200, p_dst, 100);
        const auto& p_pts = b3c->router_view().route(p_cid).points;
        require(p_pts.size() >= 3,
                "Batch 3: Offset physical blocks must produce multi-segment orthogonal bend");
        localroute::Point p_corner{};
        localroute::Point p_h_mid{};
        localroute::Point p_v_mid{};
        bool p_found_corner = false;
        for (std::size_t i = 1; i + 1 < p_pts.size(); ++i) {
          const localroute::Point& a = p_pts[i - 1];
          const localroute::Point& b = p_pts[i];
          const localroute::Point& c = p_pts[i + 1];
          const bool ab_h = std::abs(a.y - b.y) <= 1e-3 && std::abs(a.x - b.x) > 10.0;
          const bool bc_v = std::abs(b.x - c.x) <= 1e-3 && std::abs(b.y - c.y) > 10.0;
          const bool ab_v = std::abs(a.x - b.x) <= 1e-3 && std::abs(a.y - b.y) > 10.0;
          const bool bc_h = std::abs(b.y - c.y) <= 1e-3 && std::abs(b.x - c.x) > 10.0;
          if (ab_h && bc_v) {
            p_corner = b;
            p_h_mid = {(a.x + b.x) * 0.5, a.y};
            p_v_mid = {b.x, (b.y + c.y) * 0.5};
            p_found_corner = true;
            break;
          }
          if (ab_v && bc_h) {
            p_corner = b;
            p_v_mid = {a.x, (a.y + b.y) * 0.5};
            p_h_mid = {(b.x + c.x) * 0.5, b.y};
            p_found_corner = true;
            break;
          }
        }
        require(p_found_corner,
                "Batch 3: Physical route must expose an orthogonal H/V corner");
        const localroute::Rect tx_rect = b3c->router_view().block(p_dst).rect;
        const double tx_cy = 0.5 * (tx_rect.t + tx_rect.b);

        auto measure_ink_profile = [&](const QImage& img, QPointF wpt,
                                       bool vertical_scan, double* out_center,
                                       double* out_width, QColor* out_mid) {
          const qreal dpr = img.devicePixelRatio();
          const int rad = static_cast<int>(std::ceil(18.0 * dpr));
          const QPointF sp = CanvasTestPeer::StepSmokeWorldToScreen(b3c, wpt);
          const int ix = std::clamp(static_cast<int>(std::floor(sp.x() * dpr)),
                                    0, img.width() - 1);
          const int iy = std::clamp(static_cast<int>(std::floor(sp.y() * dpr)),
                                    0, img.height() - 1);
          if (out_mid) *out_mid = img.pixelColor(ix, iy);
          double sum_w = 0.0;
          double sum_wc = 0.0;
          for (int k = -rad; k <= rad; ++k) {
            const int px = vertical_scan ? ix : std::clamp(ix + k, 0, img.width() - 1);
            const int py = vertical_scan ? std::clamp(iy + k, 0, img.height() - 1) : iy;
            const QColor c = img.pixelColor(px, py);
            const double d = static_cast<double>(255 - c.red()) / 255.0;
            if (d > 0.02) {
              sum_w += d;
              sum_wc += d * static_cast<double>(vertical_scan ? py : px);
            }
          }
          *out_width = sum_w / dpr;
          *out_center = (sum_w > 1e-6 ? sum_wc / sum_w : 0.0) / dpr;
        };

        b3c->ClearSelection();
        b3c->ResetLocalView();
        double pw_100 = 0.0;
        double pw_175 = 0.0;
        double pw_400 = 0.0;
        for (double z : {1.0, 1.35, 1.75, 4.0}) {
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
          QApplication::processEvents();
          const QImage eimg = b3c->grab().toImage();
          const qreal edpr = eimg.devicePixelRatio();
          const QPointF pc_scr =
              CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(p_corner.x, p_corner.y));
          const QColor pc_px = eimg.pixelColor(
              std::clamp(static_cast<int>(std::floor(pc_scr.x() * edpr)), 0,
                         eimg.width() - 1),
              std::clamp(static_cast<int>(std::floor(pc_scr.y() * edpr)), 0,
                         eimg.height() - 1));
          const int max_ink_ch = (z >= 1.7) ? 25 : 110;
          require(pc_px.red() < max_ink_ch &&
                      std::abs(pc_px.red() - pc_px.green()) <= 2 &&
                      std::abs(pc_px.green() - pc_px.blue()) <= 2,
                  "Batch 3: Physical orthogonal corner must have zero gap and default pure black");

          double h_c = 0.0, h_w = 0.0, v_c = 0.0, v_w = 0.0;
          double w_c = 0.0, w_w = 0.0, l_c = 0.0, l_w = 0.0;
          QColor h_mid_col;
          measure_ink_profile(eimg, QPointF(p_h_mid.x, p_h_mid.y), true, &h_c,
                              &h_w, &h_mid_col);
          measure_ink_profile(eimg, QPointF(p_v_mid.x, p_v_mid.y), false, &v_c,
                              &v_w, nullptr);
          require(h_mid_col.red() < max_ink_ch &&
                      std::abs(h_mid_col.red() - h_mid_col.green()) <= 2 &&
                      std::abs(h_mid_col.green() - h_mid_col.blue()) <= 2,
                  "Batch 3: Default physical wire core must be pure black");
          require(std::abs(h_w - v_w) < 0.25,
                  "Batch 3: Physical wire H and V widths must match across all zooms");

          measure_ink_profile(eimg, QPointF(tx_rect.l - 5.0, tx_cy), true, &w_c,
                              &w_w, nullptr);
          measure_ink_profile(eimg, QPointF(tx_rect.l + 4.0, tx_cy), true, &l_c,
                              &l_w, nullptr);
          require(std::abs(w_c - l_c) < 0.25 && std::abs(w_w - l_w) < 0.25,
                  "Batch 3: Electrical wire must be collinear and width-matched with symbol lead across zooms");
          if (std::abs(z - 1.0) < 1e-6) pw_100 = w_w;
          else if (std::abs(z - 1.75) < 1e-6) pw_175 = w_w;
          else if (std::abs(z - 4.0) < 1e-6) pw_400 = w_w;
        }
        require(pw_400 > pw_175 + 1.5 && pw_175 > pw_100 + 0.5,
                "Batch 3: Physical wire width must scale monotonically with zoom (400% > 175% > 100%)");

        // Selected physical wire at 400% shows visible blue halo on both sides
        CanvasTestPeer::StepSmokeSelectConns(b3c, {p_cid});
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 4.0);
        QApplication::processEvents();
        {
          const QImage psel_img = b3c->grab().toImage();
          const qreal sdpr = psel_img.devicePixelRatio();
          const QPointF sp =
              CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(p_h_mid.x, p_h_mid.y));
          const int px = std::clamp(static_cast<int>(std::lround(sp.x() * sdpr)),
                                    0, psel_img.width() - 1);
          const int cy = static_cast<int>(std::lround(sp.y() * sdpr));
          int above_blue = 0;
          int below_blue = 0;
          for (int d = 3; d <= 12 * static_cast<int>(std::lround(sdpr)); ++d) {
            const QColor ca = psel_img.pixelColor(
                px, std::clamp(cy - d, 0, psel_img.height() - 1));
            const QColor cb = psel_img.pixelColor(
                px, std::clamp(cy + d, 0, psel_img.height() - 1));
            if (ca.blue() > ca.red() + 50 && ca.blue() > 140) ++above_blue;
            if (cb.blue() > cb.red() + 50 && cb.blue() > 140) ++below_blue;
          }
          require(above_blue >= 2 && below_blue >= 2,
                  "Batch 3: Selected physical wire at 400% must show balanced blue halo");
        }
        b3c->ClearSelection();

        // Toggle PhysicalDomainsColorEnabled(true) -> electrical blue, then restore false
        b3c->SetPhysicalDomainsColorEnabled(true);
        QApplication::processEvents();
        {
          const QImage dom_img = b3c->grab().toImage();
          const qreal ddpr = dom_img.devicePixelRatio();
          const QPointF hm_scr =
              CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(p_h_mid.x, p_h_mid.y));
          const int hpx = std::clamp(static_cast<int>(std::lround(hm_scr.x() * ddpr)),
                                     0, dom_img.width() - 1);
          const int hpy = std::clamp(static_cast<int>(std::lround(hm_scr.y() * ddpr)),
                                     0, dom_img.height() - 1);
          const QColor dc = dom_img.pixelColor(hpx, hpy);
          require(dc.blue() > dc.red() + 40,
                  "Batch 3: Enabling physical domain colors must tint electrical wire blue");
        }
        b3c->SetPhysicalDomainsColorEnabled(false);

        // (4) Selected control wire orthogonal corner outer diagonal pixel must be rounded
        b3c->LoadTopology(0);
        const localroute::Id rc_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-100.0, -40.0));
        const localroute::Id rc_dst =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(100.0, 40.0));
        const localroute::Id rc_cid = b3c->AddWire(rc_src, 200, rc_dst, 100);
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeSelectConns(b3c, {rc_cid});
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 2.0);
        QApplication::processEvents();
        {
          const QImage rc_img = b3c->grab().toImage();
          const qreal rdpr = rc_img.devicePixelRatio();
          const int ridpr = std::max(1, static_cast<int>(std::lround(rdpr)));
          const QPointF c_scr =
              CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(corner_pt.x, corner_pt.y));
          const int cix = static_cast<int>(std::lround(c_scr.x()));
          const int ciy = static_cast<int>(std::lround(c_scr.y()));
          const double sx_dir = (h_mid.x < corner_pt.x || v_mid.x < corner_pt.x) ? 1.0 : -1.0;
          const double sy_dir = (h_mid.y < corner_pt.y || v_mid.y < corner_pt.y) ? 1.0 : -1.0;
          const int ox = std::clamp(
              cix * ridpr + (sx_dir > 0 ? (2 * ridpr + ridpr - 1) : (-2 * ridpr)),
              0, rc_img.width() - 1);
          const int oy = std::clamp(
              ciy * ridpr + (sy_dir > 0 ? (2 * ridpr + ridpr - 1) : (-2 * ridpr)),
              0, rc_img.height() - 1);
          const QColor oc = rc_img.pixelColor(ox, oy);
          require(!(oc.red() == 51 && oc.green() == 153 && oc.blue() == 255) &&
                      oc.red() > 140 && ridpr >= 1,
                  "Batch 3: Selected orthogonal wire corner must be rounded rather than sharp square");
        }

        // (5) Tunnel crossing fade-cap pixels at 1.34x stay strictly collinear with vertical core
        b3c->LoadTopology(0);
        b3c->SetCrossStyle(CrossStyle::kTunnel);
        const localroute::Id xh_l =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-120.0, 0.0));
        const localroute::Id xh_r =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, 0.0));
        const localroute::Id xv_t =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.5, -100.0));
        CanvasTestPeer::StepSmokeSelectBlocks(b3c, {xv_t});
        CanvasTestPeer::StepSmokeKeyPress(b3c, Qt::Key_R, Qt::ControlModifier);
        const localroute::Id xv_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.5, 100.0));
        CanvasTestPeer::StepSmokeSelectBlocks(b3c, {xv_b});
        CanvasTestPeer::StepSmokeKeyPress(b3c, Qt::Key_R, Qt::ControlModifier);
        const localroute::Id x_cid_h = b3c->AddWire(xh_l, 200, xh_r, 100);
        const localroute::Id x_cid_v = b3c->AddWire(xv_t, 200, xv_b, 100);
        (void)x_cid_h;
        const auto& xv_pts = b3c->router_view().route(x_cid_v).points;
        require(xv_pts.size() >= 2,
                "Batch 3: Vertical crossing wire must have valid route");
        const double cross_wx = xv_pts.front().x;
        b3c->ClearSelection();
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 1.34);
        QApplication::processEvents();
        {
          const QImage x_img = b3c->grab().toImage();
          const qreal xdpr = x_img.devicePixelRatio();
          const int xidpr = std::max(1, static_cast<int>(std::lround(xdpr)));
          const QPointF cross_scr =
              CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(cross_wx, 0.0));
          const int x_ix = static_cast<int>(std::lround(cross_scr.x()));
          const int x_cy = static_cast<int>(std::lround(cross_scr.y()));
          int fade_cols = 0;
          for (int dy = -20; dy <= 20; ++dy) {
            if (std::abs(dy) <= 1) continue;
            const int py = std::clamp((x_cy + dy) * xidpr, 0, x_img.height() - 1);
            const QColor col_mid = x_img.pixelColor(
                std::clamp(x_ix * xidpr, 0, x_img.width() - 1), py);
            if (col_mid.red() > 20 && col_mid.red() < 245) ++fade_cols;
            if (x_ix - 1 >= 0) {
              const QColor col_l = x_img.pixelColor(
                  std::clamp((x_ix - 1) * xidpr, 0, x_img.width() - 1), py);
              require(col_l == QColor(255, 255, 255),
                      "Batch 3: Tunnel fade cap at 1.34x must not shift 1px left");
            }
            if (x_ix + 1 < b3c->width()) {
              const QColor col_r = x_img.pixelColor(
                  std::clamp((x_ix + 1) * xidpr, 0, x_img.width() - 1), py);
              require(col_r == QColor(255, 255, 255),
                      "Batch 3: Tunnel fade cap at 1.34x must not shift 1px right");
            }
          }
          require(fade_cols >= 2,
                  "Batch 3: 1.34x crossing must render aligned Tunnel gradient fade caps");
        }
      }

      // 3.3 & 3.4: Real-time marquee live enter/exit, Esc rollback, and ref priority
      b3c->LoadTopology(0);
      const localroute::Id m_pre =
          b3c->AddBlockFromTemplate(u_tmpl, QPointF(-240.0, -140.0));
      const localroute::Id m_blk1 =
          b3c->AddBlockFromTemplate(u_tmpl, QPointF(-70.0, 0.0));
      const localroute::Id m_blk2 =
          b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, 0.0));
      const localroute::Id m_wire = b3c->AddWire(m_blk1, 200, m_blk2, 100);
      b3c->ResetLocalView();
      b3c->SetZoom100Percent();
      CanvasTestPeer::StepSmokeSelectBlocks(b3c, {m_pre});
      QApplication::processEvents();

      // Marquee enters m_wire first -> then m_blk1 -> shrink back -> Esc restores m_pre
      CanvasTestPeer::StepSmokeMousePress(b3c, QPointF(25.0, -40.0), Qt::LeftButton);
      require(b3c->action_bar() && b3c->action_bar()->isHidden(),
              "Batch 3: Action bar must stay hidden while dragging marquee");
      CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(55.0, 10.0));
      require(b3c->selected_conn_count() == 1u &&
                  b3c->highlighted_conns().count(m_wire) == 1u &&
                  b3c->selected_block_count() == 0u &&
                  b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kConn &&
                  b3c->reference_conn_id() == m_wire &&
                  !CanvasTestPeer::IsReferenceConnEnhancedForTest(b3c, m_wire),
              "Batch 3: Marquee must select wire immediately on move before release");

      CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(-50.0, 30.0));
      require(b3c->selected_conn_count() == 1u &&
                  b3c->selected_block_count() == 1u &&
                  b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kConn &&
                  b3c->reference_conn_id() == m_wire &&
                  CanvasTestPeer::IsReferenceConnEnhancedForTest(b3c, m_wire) &&
                  !CanvasTestPeer::ShouldDrawReferenceBlockBracketsForTest(b3c),
              "Batch 3: Extending marquee from wire to block must keep wire as enhanced multi-select ref");

      // Shrink out block, then wire
      CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(55.0, 10.0));
      require(b3c->selected_block_count() == 0u &&
                  b3c->selected_conn_count() == 1u &&
                  !CanvasTestPeer::IsReferenceConnEnhancedForTest(b3c, m_wire),
              "Batch 3: Shrinking marquee off block must deselect block live");
      CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(35.0, -20.0));
      require(b3c->selected_block_count() == 0u &&
                  b3c->selected_conn_count() == 0u &&
                  b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kNone,
              "Batch 3: Shrinking marquee off wire must deselect wire live");

      // Move back over m_blk1 + m_wire then hit Esc to restore m_pre
      CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(-50.0, 30.0));
      CanvasTestPeer::StepSmokeKeyPress(b3c, Qt::Key_Escape);
      require(b3c->selected_block_count() == 1u &&
                  b3c->selected_blocks().count(m_pre) == 1u &&
                  b3c->selected_conn_count() == 0u &&
                  b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kBlock &&
                  b3c->reference_block_id() == m_pre,
              "Batch 3: Esc during marquee must restore pre-marquee selection");

      // Commit wire-first multi-selection and verify enhanced reference wire halo width > single-wire halo
      CanvasTestPeer::StepSmokeMousePress(b3c, QPointF(25.0, -40.0), Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(55.0, 10.0));
      CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(-50.0, 30.0));
      CanvasTestPeer::StepSmokeMouseRelease(b3c, QPointF(-50.0, 30.0), Qt::LeftButton);
      require(b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kConn &&
                  CanvasTestPeer::IsReferenceConnEnhancedForTest(b3c, m_wire),
              "Batch 3: Released wire-first multi-select must retain enhanced wire ref");
      CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 2.0);
      QApplication::processEvents();
      {
        const QImage ref_img = b3c->grab().toImage();
        const QPointF m_mid = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(25.0, 0.0));
        const double ref_blue_span =
            count_blue_halo_span(ref_img, m_mid.x(), m_mid.y());
        check_crisp_selected_wire(
            ref_img, m_mid.x(), m_mid.y(), 4,
            "Batch 3: Multi-select reference conn must have 1px rgb(0,0,0) core and non-gradient 9px halo");
        require(ref_blue_span > single_wire_blue_span + 1.5,
                "Batch 3: Multi-select reference conn halo must be wider than single-wire halo");
      }

      // Now block-first marquee: enters m_blk1 first, then m_wire
      b3c->SetZoom100Percent();
      b3c->ClearSelection();
      CanvasTestPeer::StepSmokeMousePress(b3c, QPointF(-80.0, -40.0), Qt::LeftButton);
      CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(-55.0, 15.0));
      require(b3c->selected_block_count() == 1u &&
                  b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kBlock &&
                  b3c->reference_block_id() == m_blk1 &&
                  !CanvasTestPeer::ShouldDrawReferenceBlockBracketsForTest(b3c),
              "Batch 3: Single selected block during marquee must not draw multi-select L-brackets");
      CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(40.0, 15.0));
      CanvasTestPeer::StepSmokeMouseRelease(b3c, QPointF(40.0, 15.0), Qt::LeftButton);
      require(b3c->selected_block_count() == 1u &&
                  b3c->selected_conn_count() == 1u &&
                  b3c->reference_kind() ==
                      CanvasWidget::ReferenceSelectionKind::kBlock &&
                  b3c->reference_block_id() == m_blk1 &&
                  CanvasTestPeer::ShouldDrawReferenceBlockBracketsForTest(b3c) &&
                  !CanvasTestPeer::IsReferenceConnEnhancedForTest(b3c, m_wire),
              "Batch 3: Block-first multi-select must draw 4-corner L-brackets and keep wire un-enhanced");

      // 3.4b: Y-branch parent trunk vs child branch selection highlighting
      {
        b3c->LoadTopology(0);
        const localroute::Id y_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-140.0, 0.0));
        const localroute::Id y_up =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, -80.0));
        const localroute::Id y_dn =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, 80.0));
        const localroute::Id c_up = b3c->AddWire(y_src, 200, y_up, 100);
        const localroute::Id c_dn = b3c->AddWire(y_src, 200, y_dn, 100);
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 2.0);
        QApplication::processEvents();

        const auto& yr_up = b3c->router_view().route(c_up);
        const auto& yr_dn = b3c->router_view().route(c_dn);
        const double s_split =
            canvas::core::ComputeCommonPrefixLength(yr_up.points, yr_dn.points);
        require(s_split >= 10.0,
                "Batch 3: Y-branch routes must share a positive parent trunk prefix");
        const localroute::Rect ys_r = b3c->router_view().block(y_src).rect;
        const localroute::Rect yu_r = b3c->router_view().block(y_up).rect;
        const localroute::Rect yd_r = b3c->router_view().block(y_dn).rect;
        const QPointF trunk_mid(ys_r.r + std::min(s_split * 0.5, 8.0), 0.0);
        const QPointF up_mid(yu_r.l - 12.0, -80.0);
        const QPointF dn_mid(yd_r.l - 12.0, 80.0);

        // Subtest A: clicking parent trunk selects both branches; ONLY parent trunk
        // is thickened (9 px = 4 px each side), both child branches stay 5 px (2 px each side)
        b3c->ClearSelection();
        MouseClick(b3c, trunk_mid);
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -180.0));
        QApplication::processEvents();
        require(b3c->highlighted_conns().count(c_up) == 1u &&
                    b3c->highlighted_conns().count(c_dn) == 1u &&
                    b3c->selected_conn_count() == 2u,
                "Batch 3: Clicking Y-branch parent trunk must select parent + all downstream child branches");
        {
          const QImage y_parent_img = b3c->grab().toImage();
          const QPointF t_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, trunk_mid);
          const QPointF u_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, up_mid);
          const QPointF d_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, dn_mid);
          check_crisp_selected_wire(
              y_parent_img, t_scr.x(), t_scr.y(), 4,
              "Batch 3: Selected branch parent trunk must highlight thick 9px (4px each side)");
          check_crisp_selected_wire(
              y_parent_img, u_scr.x(), u_scr.y(), 2,
              "Batch 3: Upper child branch under selected parent must stay normal 5px (2px each side)");
          check_crisp_selected_wire(
              y_parent_img, d_scr.x(), d_scr.y(), 2,
              "Batch 3: Lower child branch under selected parent must stay normal 5px (2px each side)");
        }

        // Subtest B: clicking child branch highlights ONLY that child branch (5 px),
        // leaving parent trunk and sibling branch completely unhighlighted
        MouseClick(b3c, up_mid);
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -180.0));
        QApplication::processEvents();
        require(b3c->selected_conn_count() == 1u &&
                    b3c->highlighted_conns().count(c_up) == 1u &&
                    b3c->highlighted_conns().count(c_dn) == 0u,
                "Batch 3: Clicking child branch must select only that child branch");
        {
          const QImage y_child_img = b3c->grab().toImage();
          const QPointF t_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, trunk_mid);
          const QPointF u_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, up_mid);
          const QPointF d_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, dn_mid);
          require(count_blue_halo_span(y_child_img, t_scr.x(), t_scr.y()) == 0.0 &&
                      count_blue_halo_span(y_child_img, d_scr.x(), d_scr.y()) == 0.0,
                  "Batch 3: Selecting child branch must NOT highlight parent trunk or sibling");
          check_crisp_selected_wire(
              y_child_img, u_scr.x(), u_scr.y(), 2,
              "Batch 3: Selected child branch must highlight at normal 5px width");
        }
      }

      // 3.5: Zoom-invariant non-hinted proportional sans-serif font check
      const QFont bfont_1x = CanvasWidget::BlockNameFontForZoom(1.0);
      const QFont bfont = CanvasWidget::BlockNameFontForZoom(2.65);
      const QFont bfont_10x = CanvasWidget::BlockNameFontForZoom(10.0);
      const QFontMetricsF bfm_1x(bfont_1x);
      const QFontMetricsF bfm(bfont);
      const bool sans_family =
          bfont.family() == QStringLiteral("Arial") ||
          bfont.family() == QStringLiteral("Helvetica") ||
          bfont.family() == QStringLiteral("Segoe UI");
      require(bfont.hintingPreference() == QFont::PreferNoHinting &&
                  bfont.kerning() &&
                  (bfont.styleStrategy() & QFont::PreferAntialias) != 0 &&
                  bfont.styleHint() == QFont::SansSerif && sans_family &&
                  std::abs(bfont_1x.pointSizeF() - 9.0) < 1e-6 &&
                  std::abs(bfont.pointSizeF() - 23.85) < 1e-6 &&
                  std::abs(bfont_10x.pointSizeF() - 90.0) < 1e-6 &&
                  bfm.horizontalAdvance(QStringLiteral("GainNode")) >
                      bfm_1x.horizontalAdvance(QStringLiteral("GainNode")) * 2.0,
              "Batch 3: Canvas block font must use PreferNoHinting, kerning, PreferAntialias sans-serif and scale linearly with zoom");

      // =========================================================================
      // UI Batch 4 Verification:
      // 1) Branch parent trunk thick highlight rules (only single-net or conn ref)
      // 2) Unselected control wire never protrudes past SumCircle arrowhead tip
      // 3) Destination stub >= 16.0px & narrow gap (< 20px) smooth degradation
      // 4) Soft shadow visibility, block border pure black & selection scaling
      // =========================================================================
      {
        auto has_dark_ink_near_b4 = [&](const QImage& img, double sx,
                                        double sy) -> bool {
          const qreal dpr = img.devicePixelRatio();
          const int px = std::clamp(static_cast<int>(std::lround(sx * dpr)), 0,
                                    img.width() - 1);
          const int cy = static_cast<int>(std::lround(sy * dpr));
          const int span = std::max(1, static_cast<int>(std::lround(dpr)));
          for (int dy = -span; dy <= span; ++dy) {
            const QColor c =
                img.pixelColor(px, std::clamp(cy + dy, 0, img.height() - 1));
            if (c.red() < 60 && c.green() < 60 && c.blue() < 60) return true;
          }
          return false;
        };

        // 4.1: Branch parent trunk thick highlight rules
        b3c->LoadTopology(0);
        const localroute::Id b4_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-140.0, 0.0));
        const localroute::Id b4_up =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, -80.0));
        const localroute::Id b4_dn =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, 80.0));
        const localroute::Id b4_c_up = b3c->AddWire(b4_src, 200, b4_up, 100);
        const localroute::Id b4_c_dn = b3c->AddWire(b4_src, 200, b4_dn, 100);
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 2.0);
        QApplication::processEvents();

        const auto& b4_rup = b3c->router_view().route(b4_c_up);
        const auto& b4_rdn = b3c->router_view().route(b4_c_dn);
        const double b4_split = canvas::core::ComputeCommonPrefixLength(
            b4_rup.points, b4_rdn.points);
        require(b4_split >= 10.0,
                "Batch 4: Y-branch must share a positive parent trunk prefix");
        const localroute::Rect b4_sr = b3c->router_view().block(b4_src).rect;
        const QPointF trunk_probe(b4_sr.r + std::min(b4_split * 0.5, 8.0), 0.0);

        // 4.1a: Marquee selecting block + branch wires (block is reference) ->
        //       parent trunk MUST NOT be thickened (stays normal 5px / 2px per side)
        b3c->ClearSelection();
        MouseDrag(b3c, QPointF(-160.0, -100.0), QPointF(160.0, 120.0));
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -200.0));
        QApplication::processEvents();
        require(b3c->selected_block_count() >= 1u &&
                    b3c->selected_conn_count() == 2u &&
                    b3c->reference_kind() ==
                        CanvasWidget::ReferenceSelectionKind::kBlock &&
                    !CanvasTestPeer::IsReferenceConnEnhancedForTest(b3c, b4_c_up) &&
                    !CanvasTestPeer::IsReferenceConnEnhancedForTest(b3c, b4_c_dn),
                "Batch 4: Block-first marquee over blocks + branch net must keep kBlock reference");
        {
          const QImage img_41a = b3c->grab().toImage();
          const QPointF tp_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, trunk_probe);
          check_crisp_selected_wire(
              img_41a, tp_scr.x(), tp_scr.y(), 2,
              "Batch 4: Parent trunk must NOT thicken when marquee reference is a block");
        }

        // 4.1b: Wire-first marquee over branch wire + block ->
        //       kConn reference in branch net -> parent trunk thickens (9px / 4px per side)
        b3c->ClearSelection();
        CanvasTestPeer::StepSmokeMousePress(b3c, QPointF(trunk_probe.x() - 2.0, -30.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(trunk_probe.x() + 4.0, 10.0));
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(150.0, 110.0));
        CanvasTestPeer::StepSmokeMouseRelease(b3c, QPointF(150.0, 110.0), Qt::LeftButton);
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -200.0));
        QApplication::processEvents();
        require(b3c->selected_block_count() >= 1u &&
                    b3c->highlighted_conns().count(b4_c_up) == 1u &&
                    b3c->highlighted_conns().count(b4_c_dn) == 1u &&
                    b3c->reference_kind() ==
                        CanvasWidget::ReferenceSelectionKind::kConn &&
                    (b3c->reference_conn_id() == b4_c_up ||
                     b3c->reference_conn_id() == b4_c_dn),
                "Batch 4: Wire-first marquee over branch + blocks must keep branch kConn reference");
        {
          const QImage img_41b = b3c->grab().toImage();
          const QPointF tp_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, trunk_probe);
          check_crisp_selected_wire(
              img_41b, tp_scr.x(), tp_scr.y(), 4,
              "Batch 4: Parent trunk must thicken when multi-select reference is in this branch net");
        }

        // 4.1c: Single branch net selected alone (no blocks/annotations/areas) ->
        //       parent trunk thickens (9px / 4px per side)
        b3c->ClearSelection();
        MouseClick(b3c, trunk_probe);
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -200.0));
        QApplication::processEvents();
        require(b3c->selected_block_count() == 0u &&
                    b3c->selected_conn_count() == 2u,
                "Batch 4: Clicking parent trunk alone must select only the single branch net");
        {
          const QImage img_41c = b3c->grab().toImage();
          const QPointF tp_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, trunk_probe);
          check_crisp_selected_wire(
              img_41c, tp_scr.x(), tp_scr.y(), 4,
              "Batch 4: Standalone selected branch parent trunk must thicken to 9px");
        }

        // 4.2: Unselected control wire must never protrude past SumCircle arrowhead tip
        b3c->LoadTopology(0);
        BlockTemplate b4_sum_tmpl = u_tmpl;
        b4_sum_tmpl.name = QStringLiteral("Sum");
        b4_sum_tmpl.block_name = QStringLiteral("Sum");
        b4_sum_tmpl.kind = BlockKind::kSum;
        b4_sum_tmpl.shape = BlockShape::kSumCircle;
        b4_sum_tmpl.main_parameter = QStringLiteral("++");
        b4_sum_tmpl.left_pins = 2;
        b4_sum_tmpl.right_pins = 1;
        b4_sum_tmpl.width = 96.0;
        b4_sum_tmpl.height = 96.0;
        const localroute::Id b4_s_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-80.0, -24.0));
        const localroute::Id b4_s_dst =
            b3c->AddBlockFromTemplate(b4_sum_tmpl, QPointF(100.0, 0.0));
        const localroute::Id b4_s_w =
            b3c->AddWire(b4_s_src, 200, b4_s_dst, 100);
        (void)b4_s_w;
        b3c->ClearSelection();
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -200.0));
        const localroute::Rect b4_sd_r = b3c->router_view().block(b4_s_dst).rect;
        const double s_tip_x = b4_sd_r.l;
        const double s_tip_y = b4_sd_r.t + 0.25 * (b4_sd_r.b - b4_sd_r.t);
        for (double z : {1.0, 1.75, 4.0, 10.0}) {
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
          QApplication::processEvents();
          const QImage sum_unsel_img = b3c->grab().toImage();
          const QPointF tip_scr =
              CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(s_tip_x, s_tip_y));
          // Sample ahead of arrowhead tip in the gap before the circular boundary:
          for (double dx_px : {1.0, 2.0}) {
            if (dx_px < 6.0 * z - 1.0) {
              const QColor ahead = pixel_at_screen(
                  sum_unsel_img, tip_scr.x() + dx_px, tip_scr.y());
              require(ahead.red() > 200 && ahead.green() > 200 &&
                          ahead.blue() > 200,
                      "Batch 4: Unselected wire must not protrude ahead of SumCircle arrowhead tip");
            }
          }
          // Verify continuous black core enters the arrowhead base cleanly:
          const QPointF base_scr =
              CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(s_tip_x - 8.0, s_tip_y));
          require(has_dark_ink_near_b4(sum_unsel_img, base_scr.x(),
                                       base_scr.y()),
                  "Batch 4: Unselected wire core must enter arrowhead base without gap");
        }

        // 4.3: Default destination stub >= 16.0px and narrow gap (< 20px) non-detouring
        b3c->LoadTopology(0);
        const localroute::Id b4_st1 =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-80.0, -30.0));
        const localroute::Id b4_st2 =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(80.0, 30.0));
        const localroute::Id b4_st_w =
            b3c->AddWire(b4_st1, 200, b4_st2, 100);
        QApplication::processEvents();
        const auto& st_pts = b3c->router_view().route(b4_st_w).points;
        require(st_pts.size() >= 3,
                "Batch 4: Offset wire should have a bends-to-stub route");
        const double dst_stub_len =
            std::abs(st_pts.back().x - st_pts[st_pts.size() - 2].x) +
            std::abs(st_pts.back().y - st_pts[st_pts.size() - 2].y);
        require(dst_stub_len >= 16.0 - 1e-6,
                "Batch 4: Default minimum destination stub must be >= 16.0 world px");

        // Narrow horizontal gap (< 20px, e.g. 14px) must still route cleanly inside gap
        b3c->LoadTopology(0);
        const localroute::Id ng1 =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 0.0));
        const localroute::Id ng2 =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(78.0, 30.0));
        const localroute::Id ng_w = b3c->AddWire(ng1, 200, ng2, 100);
        QApplication::processEvents();
        const auto& ng_rt = b3c->router_view().route(ng_w);
        const localroute::Rect ng1_r = b3c->router_view().block(ng1).rect;
        const localroute::Rect ng2_r = b3c->router_view().block(ng2).rect;
        require(ng_rt.status == localroute::Status::kValid &&
                    ng_rt.points.size() == 4,
                "Batch 4: Narrow horizontal gap (<20px) must remain valid 3-segment route");
        for (const localroute::Point& pt : ng_rt.points) {
          require(pt.x >= ng1_r.r - 1e-6 && pt.x <= ng2_r.l + 1e-6,
                  "Batch 4: Narrow gap route must stay within corridor without backward detour");
        }

        // 4.4: Border pure black fidelity, soft shadow visibility & selection scaling
        require(
            std::abs(canvas::render::ComputeBlockBorderScreenWidthPx(1.0) -
                     1.0) < 1e-6 &&
                std::abs(canvas::render::ComputeBlockBorderScreenWidthPx(4.0) -
                         2.0) < 1e-6 &&
                std::abs(canvas::render::ComputeBlockBorderScreenWidthPx(10.0) -
                         4.0) < 1e-6,
            "Batch 4: Border width must scale 1px@100%, 2px@400%, 4px@1000%");
        double prev_bw = 0.0;
        double prev_ow = 0.0;
        double prev_out = 0.0;
        double prev_sh = 0.0;
        for (double z : {1.0, 1.75, 2.65, 4.0, 7.0, 10.0}) {
          const double bw =
              canvas::render::ComputeBlockBorderScreenWidthPx(z);
          const double ow =
              canvas::render::ComputeBlockSelectionOutlineWidthPx(z);
          const double out =
              canvas::render::ComputeBlockSelectionOutsetPx(z);
          const double sh = canvas::render::ComputeSoftShadowScale(z);
          require(bw > prev_bw && ow > prev_ow && out > prev_out &&
                      sh > prev_sh &&
                      std::abs((out - 0.5 * ow) - 0.5 * bw) < 1e-9,
                  "Batch 4: Border, selection outline/outset, and shadow scale must grow monotonically with zero border gap");
          prev_bw = bw;
          prev_ow = ow;
          prev_out = out;
          prev_sh = sh;
        }

        b3c->LoadTopology(0);
        const localroute::Id b4_blk =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 0.0));
        const localroute::Rect b4_br = b3c->router_view().block(b4_blk).rect;
        b3c->ClearSelection();
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -200.0));
        double shadow_span_1x = 0.0;
        double shadow_span_10x = 0.0;
        double chev_px_1x = 0.0;
        double chev_px_10x = 0.0;
        for (double z : {1.0, 4.0, 10.0}) {
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
          QApplication::processEvents();
          const QImage bimg = b3c->grab().toImage();
          const QPointF top_mid = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF((b4_br.l + b4_br.r) * 0.5, b4_br.t));
          const qreal dpr = bimg.devicePixelRatio();
          const int px = std::clamp(
              static_cast<int>(std::lround(top_mid.x() * dpr)), 0,
              bimg.width() - 1);
          const int cy = static_cast<int>(std::lround(top_mid.y() * dpr));
          bool has_pure_black_px = false;
          for (int dy = -6; dy <= 6; ++dy) {
            const QColor c = bimg.pixelColor(
                px, std::clamp(cy + dy, 0, bimg.height() - 1));
            if (c == QColor(0, 0, 0)) {
              has_pure_black_px = true;
              break;
            }
          }
          require(has_pure_black_px,
                  "Batch 4: Rectangular control block border must have pure (0,0,0) pixels at 1x/4x/10x");

          // Soft shadow on right side (25% height, clear of 50% port chevron and
          // bottom-right HintsPanel) scales smoothly with zoom while staying bounded.
          const double sh_scale = canvas::render::ComputeSoftShadowScale(z);
          const QPointF right_sh_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(b4_br.r, b4_br.t + (b4_br.b - b4_br.t) * 0.25));
          const QColor sh_near = pixel_at_screen(
              bimg, right_sh_scr.x() + 2.5 * sh_scale, right_sh_scr.y());
          const QColor sh_far = pixel_at_screen(
              bimg, right_sh_scr.x() + 14.0 * sh_scale, right_sh_scr.y());
          require(sh_near.red() < 195 && sh_far.red() >= 253,
                  "Batch 4: 7-layer soft shadow must be visibly darkened near right edge and clean outside spread");

          const int rx = static_cast<int>(std::lround(right_sh_scr.x() * dpr));
          const int ry = static_cast<int>(std::lround(right_sh_scr.y() * dpr));
          int last_shadow_px = 0;
          const int max_probe_px = static_cast<int>(std::ceil(36.0 * dpr));
          for (int dx = 1; dx <= max_probe_px; ++dx) {
            const QColor c = bimg.pixelColor(
                std::clamp(rx + dx, 0, bimg.width() - 1), ry);
            if (c.red() >= 10 && c.red() <= 248) {
              last_shadow_px = dx;
            }
          }
          const double span_logical = static_cast<double>(last_shadow_px) / dpr;
          if (std::abs(z - 1.0) < 1e-6) shadow_span_1x = span_logical;
          if (std::abs(z - 10.0) < 1e-6) shadow_span_10x = span_logical;

          // Unconnected output port '>' chevron upper diagonal arm stroke width
          // must scale proportionally with zoom instead of clamping flat.
          const QPointF chev_arm_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(
              b4_br.r + 2.75, 0.5 * (b4_br.t + b4_br.b) - 2.75));
          const int cx = std::clamp(
              static_cast<int>(std::lround(chev_arm_scr.x() * dpr)), 0,
              bimg.width() - 1);
          const int arm_y =
              static_cast<int>(std::lround(chev_arm_scr.y() * dpr));
          const int arm_half_span =
              static_cast<int>(std::ceil(std::max(3.5, 2.0 * z) * dpr));
          int dark_chev_px = 0;
          for (int dy = -arm_half_span; dy <= arm_half_span; ++dy) {
            const QColor c = bimg.pixelColor(
                cx, std::clamp(arm_y + dy, 0, bimg.height() - 1));
            if (c.red() < 80 && c.green() < 80 && c.blue() < 80) {
              ++dark_chev_px;
            }
          }
          const double chev_logical_px = static_cast<double>(dark_chev_px) / dpr;
          if (std::abs(z - 1.0) < 1e-6) chev_px_1x = chev_logical_px;
          if (std::abs(z - 10.0) < 1e-6) chev_px_10x = chev_logical_px;
        }
        require(shadow_span_1x >= 4.0 && shadow_span_10x > shadow_span_1x * 1.8 &&
                    shadow_span_10x < 24.0,
                "Batch 4: Soft shadow span at 1000% must scale up visibly over 100% without diverging");
        require(chev_px_1x >= 1.5 && chev_px_1x <= 5.0 &&
                    chev_px_10x > chev_px_1x * 4.0,
                "Batch 4: Unconnected port '>' chevron stroke thickness must scale proportionally from 100% to 1000%");

        // Selected block at 1x/4x/10x: zero white background gap between pure
        // black border and outer blue highlight on all 4 sides.
        CanvasTestPeer::StepSmokeSelectBlocks(b3c, {b4_blk});
        for (double z : {1.0, 4.0, 10.0}) {
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
          QApplication::processEvents();
          const QImage sel_img = b3c->grab().toImage();
          const qreal dpr = sel_img.devicePixelRatio();
          auto check_edge_zero_gap = [&](double wx, double wy, int step_x,
                                         int step_y, const char* msg) {
            const QPointF sp = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(wx, wy));
            const int sx =
                std::clamp(static_cast<int>(std::lround(sp.x() * dpr)), 0,
                           sel_img.width() - 1);
            const int sy =
                std::clamp(static_cast<int>(std::lround(sp.y() * dpr)), 0,
                           sel_img.height() - 1);
            const int back = static_cast<int>(std::ceil(5.0 * dpr));
            const int fwd = static_cast<int>(std::ceil(18.0 * dpr));
            int last_black_k = -999;
            for (int k = -back; k <= fwd; ++k) {
              const int px =
                  std::clamp(sx + step_x * k, 0, sel_img.width() - 1);
              const int py =
                  std::clamp(sy + step_y * k, 0, sel_img.height() - 1);
              const QColor c = sel_img.pixelColor(px, py);
              if (c == QColor(0, 0, 0)) {
                last_black_k = k;
              } else if (last_black_k != -999 && k == last_black_k + 1) {
                require(c.blue() > c.red() + 60 && c.blue() > 140, msg);
                return;
              }
            }
            require(false, msg);
          };
          const double qx = b4_br.l + (b4_br.r - b4_br.l) * 0.25;
          const double qy = b4_br.t + (b4_br.b - b4_br.t) * 0.25;
          check_edge_zero_gap(
              qx, b4_br.t, 0, -1,
              "Batch 4: Top edge must have zero white gap between black border and blue highlight");
          check_edge_zero_gap(
              qx, b4_br.b, 0, 1,
              "Batch 4: Bottom edge must have zero white gap between black border and blue highlight");
          check_edge_zero_gap(
              b4_br.l, qy, -1, 0,
              "Batch 4: Left edge must have zero white gap between black border and blue highlight");
          check_edge_zero_gap(
              b4_br.r, qy, 1, 0,
              "Batch 4: Right edge must have zero white gap between black border and blue highlight");
        }

        // 4.5: Zoomed-out control block border fading, preset Mux width,
        //      Mux body selection/drag vs exterior port wiring, and stretched fill.
        b3c->ClearSelection();
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -200.0));
        struct StrokeSample {
          QColor darkest;
          double coverage;
        };
        auto sample_horizontal_stroke = [&](QPointF world,
                                            double z) -> StrokeSample {
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
          QApplication::processEvents();
          const QImage image = b3c->grab().toImage();
          const qreal dpr = image.devicePixelRatio();
          const QPointF mid =
              CanvasTestPeer::StepSmokeWorldToScreen(b3c, world);
          const int cx = static_cast<int>(std::lround(mid.x() * dpr));
          const int cy = static_cast<int>(std::lround(mid.y() * dpr));
          const int half_width = static_cast<int>(std::ceil(2.0 * dpr));
          const int half_height = static_cast<int>(std::ceil(4.0 * dpr));
          require(cx >= half_width && cx + half_width < image.width() &&
                      cy >= half_height && cy + half_height < image.height(),
                  "Stroke sample must fit in the rendered canvas");
          QColor darkest(Qt::white);
          double ink = 0.0;
          for (int dx = -half_width; dx <= half_width; ++dx) {
            for (int dy = -half_height; dy <= half_height; ++dy) {
              const QColor pixel = image.pixelColor(cx + dx, cy + dy);
              if (pixel.red() < darkest.red()) darkest = pixel;
              ink += (255.0 - pixel.red()) / 255.0;
            }
          }
          // Normalize across DPR and integrate the entire stroke. A partial
          // pixel moving from one row to two must not change the fade verdict.
          return {darkest, ink / ((2 * half_width + 1) * dpr)};
        };
        enum class StrokeColor { kCrispBlack, kAntialiasedBlack, kDomainBlue };
        auto require_zoom_fade = [&](QPointF world, StrokeColor color,
                                     const char* message) {
          const StrokeSample full = sample_horizontal_stroke(world, 1.0);
          const StrokeSample half = sample_horizontal_stroke(world, 0.5);
          const StrokeSample quarter = sample_horizontal_stroke(world, 0.25);
          const int r = full.darkest.red();
          const int g = full.darkest.green();
          const int b = full.darkest.blue();
          // A wider, antialiased electrical stroke can split its black ink
          // over adjacent rows without leaving an individually black pixel.
          const bool correct_color =
              color == StrokeColor::kCrispBlack
                  ? full.darkest == QColor(Qt::black)
                  : r <= 100 &&
                        (color == StrokeColor::kDomainBlue
                             ? b > r + 40
                             : std::abs(r - g) <= 2 && std::abs(r - b) <= 2);
          const bool fades =
              correct_color && half.darkest.red() >= std::max(50, r + 30) &&
              quarter.darkest.red() >= 50 && quarter.coverage > 0.15 &&
              half.coverage < 0.8 * full.coverage &&
              quarter.coverage < 0.8 * half.coverage;
          if (!fades) {
            std::cerr << "Stroke color " << r << '/' << g << '/' << b
                      << "; reduced red minima " << half.darkest.red() << '/'
                      << quarter.darkest.red() << "; coverage " << full.coverage
                      << '/' << half.coverage << '/' << quarter.coverage
                      << '\n';
          }
          require(fades, message);
        };
        require_zoom_fade(QPointF((b4_br.l + b4_br.r) * 0.5, b4_br.t),
                          StrokeColor::kCrispBlack,
                          "Batch 4: Control block border must remain black at "
                          "1x and visibly fade at each smaller zoom");

        b3c->LoadTopology(20);
        localroute::Id preset_mux_id = 0;
        for (const auto& kv : b3c->router_view().all_blocks()) {
          const CanvasBlockState* vis = b3c->canvas_model().FindBlock(kv.first);
          if (vis && vis->kind == BlockKind::kMux) {
            preset_mux_id = kv.first;
            break;
          }
        }
        require(preset_mux_id != 0,
                "Batch 4: Control-loop preset topology must include a Mux block");
        const localroute::Rect preset_mr =
            b3c->router_view().block(preset_mux_id).rect;
        require(std::abs((preset_mr.r - preset_mr.l) -
                         ThemeTokens::kMuxBarWorldWidthPx) < 1e-6,
                "Batch 4: Preset Mux must keep 5px narrow bar world width");

        b3c->LoadTopology(0);
        const auto* mux_desc =
            canvas::core::BlockRegistry::Default().FindByTypeId(
                "builtin.routing.mux");
        require(mux_desc != nullptr, "Batch 4: Missing builtin Mux descriptor");
        const localroute::Id id_mux = b3c->AddBlockFromTemplate(
            MakeTemplateFromDescriptor(*mux_desc), QPointF(0.0, 0.0));
        b3c->ClearSelection();
        b3c->ResetLocalView();
        QApplication::processEvents();
        const localroute::Rect mr0 = b3c->router_view().block(id_mux).rect;
        const QPointF mux_c0((mr0.l + mr0.r) * 0.5, (mr0.t + mr0.b) * 0.5);
        CanvasTestPeer::StepSmokeMouseMove(b3c, mux_c0);
        MouseDrag(b3c, mux_c0, QPointF(mux_c0.x() + 60.0, mux_c0.y() + 20.0));
        QApplication::processEvents();
        const localroute::Rect mr1 = b3c->router_view().block(id_mux).rect;
        const QPointF mux_c1((mr1.l + mr1.r) * 0.5, (mr1.t + mr1.b) * 0.5);
        require(b3c->selected_blocks().count(id_mux) == 1u &&
                    mux_c1.x() - mux_c0.x() >= 50.0 &&
                    mux_c1.y() - mux_c0.y() >= 15.0 &&
                    CanvasTestPeer::StepSmokeDanglingCount(b3c) == 0u,
                "Batch 4: Clicking/dragging default 5px Mux interior must select and move the block rather than wiring a port");

        // Exterior right output chevron (> 1.5px outside bar) still starts wire drag.
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(mr1.r + 3.0, mux_c1.y()));
        MouseDrag(b3c, QPointF(mr1.r + 3.0, mux_c1.y()),
                  QPointF(mr1.r + 90.0, mux_c1.y()));
        QApplication::processEvents();
        require(CanvasTestPeer::StepSmokeDanglingCount(b3c) == 1u,
                "Batch 4: Dragging from exterior right chevron of Mux must still start port wiring");

        // Stretching Mux via bottom-right corner handle widens solid black fill + selection highlight.
        CanvasTestPeer::StepSmokeSelectBlocks(b3c, {id_mux});
        QApplication::processEvents();
        const QPointF br_corner(mr1.r, mr1.b);
        CanvasTestPeer::StepSmokeMouseMove(b3c, br_corner);
        MouseDrag(b3c, br_corner, QPointF(mr1.r + 45.0, mr1.b + 20.0));
        QApplication::processEvents();
        const localroute::Rect mr2 = b3c->router_view().block(id_mux).rect;
        require((mr2.r - mr2.l) >= 30.0,
                "Batch 4: Dragging Mux corner handle must stretch Mux width");
        const QImage mux_img = b3c->grab().toImage();
        const qreal mux_dpr = mux_img.devicePixelRatio();
        const double mux_cy = (mr2.t + mr2.b) * 0.5;
        auto sample_world_rgb = [&](double wx, double wy) -> QColor {
          const QPointF sp = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(wx, wy));
          return mux_img.pixelColor(
              std::clamp(static_cast<int>(std::lround(sp.x() * mux_dpr)), 0,
                         mux_img.width() - 1),
              std::clamp(static_cast<int>(std::lround(sp.y() * mux_dpr)), 0,
                         mux_img.height() - 1));
        };
        require(sample_world_rgb(mr2.l + 6.0, mux_cy) == QColor(0, 0, 0) &&
                    sample_world_rgb((mr2.l + mr2.r) * 0.5, mux_cy) ==
                        QColor(0, 0, 0) &&
                    sample_world_rgb(mr2.r - 6.0, mux_cy) == QColor(0, 0, 0),
                "Batch 4: Stretched Mux must render solid pure black across its full resized rect");
        {
          const QPointF top_sp = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF((mr2.l + mr2.r) * 0.5, mr2.t));
          const int tx = std::clamp(
              static_cast<int>(std::lround(top_sp.x() * mux_dpr)), 0,
              mux_img.width() - 1);
          const int ty = std::clamp(
              static_cast<int>(std::lround(top_sp.y() * mux_dpr)), 0,
              mux_img.height() - 1);
          bool found_flush_blue = false;
          int last_blk = -999;
          const int fwd = static_cast<int>(std::ceil(10.0 * mux_dpr));
          for (int k = -4; k <= fwd; ++k) {
            const QColor c = mux_img.pixelColor(
                tx, std::clamp(ty - k, 0, mux_img.height() - 1));
            if (c == QColor(0, 0, 0)) {
              last_blk = k;
            } else if (last_blk != -999 && k == last_blk + 1) {
              found_flush_blue = (c.blue() > c.red() + 60 && c.blue() > 140);
              break;
            }
          }
          require(found_flush_blue,
                  "Batch 4: Selected stretched Mux must transition directly from black body to blue highlight without white gap");
        }

        // 4.6: Zoomed-out control and physical/electrical wire fading (zoom < 1.0).
        b3c->LoadTopology(0);
        const localroute::Id w_ctrl_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-120.0, -60.0));
        const localroute::Id w_ctrl_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, -60.0));
        (void)b3c->AddWire(w_ctrl_a, 200, w_ctrl_b, 100);
        const localroute::Id w_phys_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-120.0, 60.0));
        const localroute::Id w_phys_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, 60.0));
        const localroute::Id w_phys_cid =
            b3c->AddWire(w_phys_a, 200, w_phys_b, 100);
        auto& w_phys_sig = b3c->mutable_canvas_model().EnsureSignal(w_phys_cid);
        w_phys_sig.type = SignalType::kPhysical;
        w_phys_sig.domain = PhysicalDomain::kElectrical;
        b3c->ClearSelection();
        b3c->SetPhysicalDomainsColorEnabled(false);
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -200.0));

        require_zoom_fade(QPointF(0.0, -60.0), StrokeColor::kCrispBlack,
                          "Batch 4: Control wire must fade smoothly at "
                          "0.5x/0.25x while staying pure black at 1x");
        require_zoom_fade(QPointF(0.0, 60.0), StrokeColor::kAntialiasedBlack,
                          "Batch 4: Electrical wire must be black at 1x and "
                          "visibly fade at 0.5x/0.25x");
        b3c->SetPhysicalDomainsColorEnabled(true);
        require_zoom_fade(QPointF(0.0, 60.0), StrokeColor::kDomainBlue,
                          "Batch 4: Electrical wire (domain-colored mode) must "
                          "fade smoothly at 0.5x/0.25x");
        b3c->SetPhysicalDomainsColorEnabled(false);

        // 4.7: UI Batch 4 P0/P1 convergence regression matrix
        // (a) P0-1: Selected control wire + click inside 5px Mux body must NOT
        //     trigger Branch Gesture #4 AddWire; drag-to-Mux, click_connect, and
        //     left dynamic '+' edge wiring must still work cleanly.
        b3c->LoadTopology(0);
        const auto* mux_desc2 =
            canvas::core::BlockRegistry::Default().FindByTypeId(
                "builtin.routing.mux");
        require(mux_desc2 != nullptr, "Batch 4.7: Missing builtin Mux descriptor");
        const localroute::Id m_src_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-160.0, -90.0));
        const localroute::Id m_dst_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, -90.0));
        const localroute::Id m_w0 = b3c->AddWire(m_src_a, 200, m_dst_a, 100);
        const localroute::Id m_mux = b3c->AddBlockFromTemplate(
            MakeTemplateFromDescriptor(*mux_desc2), QPointF(40.0, 20.0));
        const localroute::Id m_src_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-160.0, 0.0));
        const localroute::Id m_src_c =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-160.0, 80.0));
        const localroute::Id m_src_d =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-160.0, 160.0));
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 1.0);
        QApplication::processEvents();

        CanvasTestPeer::StepSmokeSelectConns(b3c, {m_w0});
        QApplication::processEvents();
        const localroute::Rect mux_r = b3c->router_view().block(m_mux).rect;
        const QPointF mux_center((mux_r.l + mux_r.r) * 0.5,
                                 (mux_r.t + mux_r.b) * 0.5);
        CanvasTestPeer::StepSmokeMouseMove(b3c, mux_center);
        MouseClick(b3c, mux_center);
        QApplication::processEvents();
        require(b3c->conn_count() == 1u &&
                    b3c->selected_blocks().count(m_mux) == 1u,
                "Batch 4.7: Clicking 5px Mux interior while control wire is selected must select Mux instead of Branch Gesture #4 AddWire");

        // Drag from m_src_b right output chevron to Mux top-left input port.
        b3c->ClearSelection();
        const localroute::Block sb_blk = b3c->router_view().block(m_src_b);
        const localroute::Block mux_blk = b3c->router_view().block(m_mux);
        const auto find_pin_world = [](const localroute::Block& blk,
                                       localroute::Id pid) -> QPointF {
          for (const auto& p : blk.pins) {
            if (p.id == pid) {
              return QPointF(blk.rect.l + p.x * (blk.rect.r - blk.rect.l),
                             blk.rect.t + p.y * (blk.rect.b - blk.rect.t));
            }
          }
          return QPointF();
        };
        const QPointF sb_out = find_pin_world(sb_blk, 200);
        const QPointF mux_in0 = find_pin_world(mux_blk, 100);
        const QPointF mux_in1 = find_pin_world(mux_blk, 101);
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(sb_out.x() + 2.5, sb_out.y()));
        MouseDrag(b3c, QPointF(sb_out.x() + 2.5, sb_out.y()),
                  QPointF(mux_in0.x() - 2.0, mux_in0.y()));
        QApplication::processEvents();
        require(b3c->conn_count() == 2u,
                "Batch 4.7: Dragging from output chevron onto Mux input port must connect wire");

        // click_connect_active_: click m_src_c output chevron, then click Mux in1
        const localroute::Block sc_blk = b3c->router_view().block(m_src_c);
        const QPointF sc_out = find_pin_world(sc_blk, 200);
        MouseClick(b3c, QPointF(sc_out.x() + 2.5, sc_out.y()));
        QApplication::processEvents();
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(mux_in1.x() - 2.0, mux_in1.y()));
        MouseClick(b3c, QPointF(mux_in1.x() - 2.0, mux_in1.y()));
        QApplication::processEvents();
        require(b3c->conn_count() == 3u,
                "Batch 4.7: click_connect_active_ must connect onto Mux input port");

        // Drag from m_src_d onto Mux left dynamic '+' edge (mid-gap on left edge at 2x
        // so existing connected input pins stay outside port_hit_radius_px)
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 2.0);
        QApplication::processEvents();
        const localroute::Block sd_blk = b3c->router_view().block(m_src_d);
        const QPointF sd_out = find_pin_world(sd_blk, 200);
        const QPointF mux_dyn_edge(mux_blk.rect.l - 2.0, mux_center.y());
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(sd_out.x() + 2.5, sd_out.y()));
        MouseDrag(b3c, QPointF(sd_out.x() + 2.5, sd_out.y()), mux_dyn_edge);
        QApplication::processEvents();
        require(b3c->conn_count() == 4u &&
                    b3c->router_view().block(m_mux).pins.size() >= 4u,
                "Batch 4.7: Dragging onto Mux left dynamic edge must add a port and connect wire");
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 1.0);

        // (b) Branch highlight full matrix:
        //   - Single child selected -> parent trunk zero blue halo
        //   - Multi-select with another net's wire as reference_conn_id_ -> branch parent NOT thickened
        //   - Branch net + annotation -> branch parent NOT thickened
        //   - Wide branch (SignalType::kWide) -> standalone thickens vs block-first does not
        b3c->LoadTopology(0);
        const localroute::Id bh_src =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-140.0, 0.0));
        const localroute::Id bh_up =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, -80.0));
        const localroute::Id bh_dn =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, 80.0));
        const localroute::Id bh_c_up = b3c->AddWire(bh_src, 200, bh_up, 100);
        const localroute::Id bh_c_dn = b3c->AddWire(bh_src, 200, bh_dn, 100);
        const localroute::Id bh_other_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(-140.0, -160.0));
        const localroute::Id bh_other_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(120.0, -160.0));
        const localroute::Id bh_other_cid =
            b3c->AddWire(bh_other_a, 200, bh_other_b, 100);
        CanvasAnnotation bh_note;
        bh_note.id = 9801;
        bh_note.kind = CanvasAnnotationKind::kNote;
        bh_note.rect = {-40.0, 125.0, 40.0, 155.0};
        bh_note.text = "Branch Note";
        b3c->mutable_canvas_model().annotations().push_back(bh_note);

        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 2.0);
        QApplication::processEvents();
        const localroute::Rect bh_sr = b3c->router_view().block(bh_src).rect;
        const QPointF bh_trunk_probe(bh_sr.r + 8.0, 0.0);
        const localroute::Rect bh_ur = b3c->router_view().block(bh_up).rect;
        const QPointF bh_child_probe(bh_ur.l - 16.0, -80.0);

        // Single downstream child selected -> shared parent trunk has zero blue halo.
        CanvasTestPeer::StepSmokeSelectConns(b3c, {bh_c_up});
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -260.0));
        QApplication::processEvents();
        {
          const QImage img_child = b3c->grab().toImage();
          const QPointF tp_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, bh_trunk_probe);
          const QPointF cp_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, bh_child_probe);
          const qreal dpr = img_child.devicePixelRatio();
          int trunk_blue = 0;
          int child_blue = 0;
          for (int dy = -6; dy <= 6; ++dy) {
            const QColor tc = img_child.pixelColor(
                std::clamp(static_cast<int>(std::lround(tp_scr.x() * dpr)), 0,
                           img_child.width() - 1),
                std::clamp(static_cast<int>(std::lround(tp_scr.y() * dpr)) + dy,
                           0, img_child.height() - 1));
            trunk_blue = std::max(trunk_blue, tc.blue() - tc.red());
            const QColor cc = img_child.pixelColor(
                std::clamp(static_cast<int>(std::lround(cp_scr.x() * dpr)), 0,
                           img_child.width() - 1),
                std::clamp(static_cast<int>(std::lround(cp_scr.y() * dpr)) + dy,
                           0, img_child.height() - 1));
            child_blue = std::max(child_blue, cc.blue() - cc.red());
          }
          require(trunk_blue < 10 && child_blue > 80,
                  "Batch 4.7: Selecting only downstream child must trim shared upstream trunk");
        }

        // Another net wire selected first, then Shift+Click branch trunk -> branch parent NOT thickened
        b3c->ClearSelection();
        MouseClick(b3c, QPointF(0.0, -160.0));
        MouseClick(b3c, bh_trunk_probe, Qt::LeftButton, Qt::ShiftModifier);
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -260.0));
        QApplication::processEvents();
        require(b3c->reference_conn_id() == bh_other_cid &&
                    b3c->highlighted_conns().count(bh_c_up) == 1u &&
                    b3c->highlighted_conns().count(bh_c_dn) == 1u,
                "Batch 4.7: Other wire + Shift-added branch net must keep other wire as reference");
        {
          const QImage img_other_ref = b3c->grab().toImage();
          const QPointF tp_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, bh_trunk_probe);
          check_crisp_selected_wire(
              img_other_ref, tp_scr.x(), tp_scr.y(), 2,
              "Batch 4.7: Branch parent trunk must NOT thicken when another net's wire is reference");
        }

        // Annotation selected first + Shift-added branch net -> branch parent NOT thickened
        b3c->ClearSelection();
        MouseClick(b3c, QPointF(0.0, 140.0));
        MouseClick(b3c, bh_trunk_probe, Qt::LeftButton, Qt::ShiftModifier);
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -260.0));
        QApplication::processEvents();
        require(b3c->selected_annotation_count() == 1u &&
                    b3c->highlighted_conns().count(bh_c_up) == 1u &&
                    b3c->reference_kind() ==
                        CanvasWidget::ReferenceSelectionKind::kNone,
                "Batch 4.7: Annotation first + Shift-added branch net must not set kConn reference");
        {
          const QImage img_note_mix = b3c->grab().toImage();
          const QPointF tp_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, bh_trunk_probe);
          check_crisp_selected_wire(
              img_note_mix, tp_scr.x(), tp_scr.y(), 2,
              "Batch 4.7: Branch parent trunk must NOT thicken when combined with annotation");
        }

        // Wide branch (`SignalType::kWide`): standalone thickens blue halo more than block-first marquee
        b3c->mutable_canvas_model().EnsureSignal(bh_c_up).type =
            SignalType::kWide;
        b3c->mutable_canvas_model().EnsureSignal(bh_c_dn).type =
            SignalType::kWide;
        auto measure_trunk_blue_px = [&](const QImage& wimg,
                                         QPointF scr_pt) -> int {
          const qreal dpr = wimg.devicePixelRatio();
          const int sx = std::clamp(
              static_cast<int>(std::lround(scr_pt.x() * dpr)), 0,
              wimg.width() - 1);
          const int cy = static_cast<int>(std::lround(scr_pt.y() * dpr));
          const int range = static_cast<int>(std::ceil(12.0 * dpr));
          int cnt = 0;
          for (int dy = -range; dy <= range; ++dy) {
            const QColor c = wimg.pixelColor(
                sx, std::clamp(cy + dy, 0, wimg.height() - 1));
            if (c.blue() > c.red() + 40 && c.blue() > 140) {
              ++cnt;
            }
          }
          return cnt;
        };
        b3c->ClearSelection();
        MouseClick(b3c, bh_trunk_probe);
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -260.0));
        QApplication::processEvents();
        const int wide_standalone_blue = measure_trunk_blue_px(
            b3c->grab().toImage(), CanvasTestPeer::StepSmokeWorldToScreen(b3c, bh_trunk_probe));

        b3c->ClearSelection();
        MouseDrag(b3c, QPointF(-160.0, -100.0), QPointF(160.0, 100.0));
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -260.0));
        QApplication::processEvents();
        require(b3c->reference_kind() ==
                    CanvasWidget::ReferenceSelectionKind::kBlock,
                "Batch 4.7: Marquee over blocks + wide branch must take kBlock reference");
        const int wide_blockref_blue = measure_trunk_blue_px(
            b3c->grab().toImage(), CanvasTestPeer::StepSmokeWorldToScreen(b3c, bh_trunk_probe));
        require(wide_standalone_blue > wide_blockref_blue,
                "Batch 4.7: Wide branch parent trunk standalone highlight must be thicker than block-reference marquee");

        // 3-way branch: select only 2 downstream children (leave 1st child unselected) ->
        //   primary shared trunk has zero blue halo, secondary sub-trunk is thickened (4px),
        //   and downstream tails keep normal highlight (2px via entry.is_branch_tail).
        {
          b3c->LoadTopology(0);
          const localroute::Id tb_src =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(-160.0, 0.0));
          const localroute::Id tb_top =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(20.0, -100.0));
          const localroute::Id tb_b1 =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(180.0, 40.0));
          const localroute::Id tb_b2 =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(180.0, 120.0));
          const localroute::Id tb_c_top = b3c->AddWire(tb_src, 200, tb_top, 100);
          const localroute::Id tb_c_b1 = b3c->AddWire(tb_src, 200, tb_b1, 100);
          const localroute::Id tb_c_b2 = b3c->AddWire(tb_src, 200, tb_b2, 100);
          b3c->ResetLocalView();
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 2.0);
          QApplication::processEvents();

          const auto& r_top = b3c->router_view().route(tb_c_top).points;
          const auto& r_b1 = b3c->router_view().route(tb_c_b1).points;
          const auto& r_b2 = b3c->router_view().route(tb_c_b2).points;
          const double split_all = std::min(
              canvas::core::ComputeCommonPrefixLength(r_top, r_b1),
              canvas::core::ComputeCommonPrefixLength(r_top, r_b2));
          const double split_bots =
              canvas::core::ComputeCommonPrefixLength(r_b1, r_b2);
          require(split_all >= 10.0 && split_bots > split_all + 12.0,
                  "Batch 4.7: 3-way branch must form distinct primary and secondary shared trunks");

          auto point_at_arc = [](const std::vector<localroute::Point>& pts,
                                 double s) -> QPointF {
            double acc = 0.0;
            for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
              const double seg = std::hypot(pts[i + 1].x - pts[i].x,
                                            pts[i + 1].y - pts[i].y);
              if (acc + seg >= s || i + 2 == pts.size()) {
                const double t =
                    seg > 1e-9 ? std::clamp((s - acc) / seg, 0.0, 1.0) : 0.0;
                return QPointF(pts[i].x + (pts[i + 1].x - pts[i].x) * t,
                               pts[i].y + (pts[i + 1].y - pts[i].y) * t);
              }
              acc += seg;
            }
            return QPointF();
          };
          const QPointF prim_probe = point_at_arc(r_b1, split_all * 0.5);
          const QPointF sec_probe =
              point_at_arc(r_b1, 0.5 * (split_all + split_bots));
          const localroute::Rect b1_rect = b3c->router_view().block(tb_b1).rect;
          const QPointF tail_probe(b1_rect.l - 20.0,
                                   0.5 * (b1_rect.t + b1_rect.b));

          CanvasTestPeer::StepSmokeSelectConns(b3c, {tb_c_b1, tb_c_b2});
          CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -260.0));
          QApplication::processEvents();
          const QImage img_3way = b3c->grab().toImage();
          const qreal dpr = img_3way.devicePixelRatio();
          const QPointF prim_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, prim_probe);
          int prim_blue = 0;
          for (int dy = -6; dy <= 6; ++dy) {
            const QColor c = img_3way.pixelColor(
                std::clamp(static_cast<int>(std::lround(prim_scr.x() * dpr)), 0,
                           img_3way.width() - 1),
                std::clamp(static_cast<int>(std::lround(prim_scr.y() * dpr)) + dy,
                           0, img_3way.height() - 1));
            prim_blue = std::max(prim_blue, c.blue() - c.red());
          }
          require(prim_blue < 10,
                  "Batch 4.7: 3-way partial selection must keep primary upstream trunk unhighlighted");
          const QPointF sec_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, sec_probe);
          check_crisp_selected_wire(
              img_3way, sec_scr.x(), sec_scr.y(), 4,
              "Batch 4.7: 3-way partial selection secondary shared trunk must thicken to 9px");
          const QPointF tail_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, tail_probe);
          check_crisp_selected_wire(
              img_3way, tail_scr.x(), tail_scr.y(), 2,
              "Batch 4.7: 3-way partial selection downstream tail must stay normal 5px highlight");
        }

        // (c) Non-integer zooms (1.34x, 1.75x, 2.65x) on CanvasWidget:
        //     pure black border and zero white gap to blue selection frame.
        b3c->LoadTopology(0);
        const localroute::Id fz_blk =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 0.0));
        const localroute::Rect fz_r = b3c->router_view().block(fz_blk).rect;
        CanvasTestPeer::StepSmokeSelectBlocks(b3c, {fz_blk});
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -200.0));
        for (double z : {1.34, 1.75, 2.65}) {
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
          QApplication::processEvents();
          const QImage zimg = b3c->grab().toImage();
          const qreal zdpr = zimg.devicePixelRatio();
          const QPointF mid_top = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF((fz_r.l + fz_r.r) * 0.5, fz_r.t));
          const int sx = std::clamp(
              static_cast<int>(std::lround(mid_top.x() * zdpr)), 0,
              zimg.width() - 1);
          const int cy = static_cast<int>(std::lround(mid_top.y() * zdpr));
          bool saw_blue = false;
          bool saw_black = false;
          bool gap_between = false;
          for (int y = std::max(0, cy - static_cast<int>(20 * zdpr));
               y <= std::min(zimg.height() - 1, cy + static_cast<int>(10 * zdpr));
               ++y) {
            const QColor c = zimg.pixelColor(sx, y);
            if (c.blue() > c.red() + 60 && c.blue() > 140) {
              saw_blue = true;
            } else if (c == QColor(0, 0, 0)) {
              saw_black = true;
              break;
            } else if (saw_blue && c == QColor(255, 255, 255)) {
              gap_between = true;
            }
          }
          require(saw_blue && saw_black && !gap_between,
                  "Batch 4.7: Non-integer zooms (1.34x/1.75x/2.65x) must preserve pure black border and zero white gap");
        }

        // (d) 400% & 1000% multi-selection box stays strictly outside single-block
        //     blue outline + glow and HitTestMultiSelectionBoxEdge tracks outset.
        b3c->LoadTopology(0);
        const localroute::Id mb_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, -35.0));
        const localroute::Id mb_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 35.0));
        CanvasTestPeer::StepSmokeSelectBlocks(b3c, {mb_a, mb_b});
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -250.0));
        localroute::Rect mb_world{};
        require(CanvasTestPeer::StepSmokeSelectionWorldBounds(b3c, &mb_world),
                "Batch 4.7: Must compute multi-selection world bounds");
        for (double z : {4.0, 10.0}) {
          const double single_out =
              canvas::render::ComputeBlockSelectionOutsetPx(z) +
              0.5 * canvas::render::ComputeBlockSelectionOutlineWidthPx(z) +
              2.0;
          const double mb_out = canvas::render::ComputeMultiBoxOutsetPx(
              z, canvas::core::ThemeConfig{}.multi_box_outset_px);
          require(mb_out >= single_out + 2.0 - 1e-9,
                  "Batch 4.7: ComputeMultiBoxOutsetPx must exceed single-block outline + glow outer edge");
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
          QApplication::processEvents();
          const QPointF mb_top_scr = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF((mb_world.l + mb_world.r) * 0.5, mb_world.t));
          const QPointF mb_edge_scr(mb_top_scr.x(), mb_top_scr.y() - mb_out);
          const QPointF edge_world = CanvasTestPeer::StepSmokeScreenToWorld(b3c, mb_edge_scr);
          CanvasTestPeer::StepSmokeMouseMove(b3c, edge_world);
          QApplication::processEvents();
          require(b3c->cursor().shape() == Qt::SizeAllCursor,
                  "Batch 4.7: Hovering scaled multi-selection box border at high zoom must show SizeAllCursor");
        }

        // (e) Narrow-gap (gap = 12.0) wire on CanvasWidget: unselected arrow
        //     clear of 90-deg corner, selected keeps final stub blue halo.
        b3c->LoadTopology(0);
        const localroute::Id ngw_a =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 30.0));
        const localroute::Id ngw_b =
            b3c->AddBlockFromTemplate(u_tmpl, QPointF(76.0, 0.0));
        const localroute::Id ngw_cid = b3c->AddWire(ngw_a, 200, ngw_b, 100);
        QApplication::processEvents();
        const localroute::Route& ngw_rt = b3c->router_view().route(ngw_cid);
        require(ngw_rt.status == localroute::Status::kValid &&
                    ngw_rt.points.size() == 4u,
                "Batch 4.7: gap=12 Z-wire must be valid 4-pt route");
        const localroute::Point ngw_bend = ngw_rt.points[ngw_rt.points.size() - 2];
        const localroute::Point ngw_tip = ngw_rt.points.back();
        require(ngw_tip.x - ngw_bend.x >= 4.0 && ngw_tip.x - ngw_bend.x < 11.0,
                "Batch 4.7: gap=12 wire must form short degenerate terminal stub");
        b3c->ClearSelection();
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 1.0);
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -250.0));
        QApplication::processEvents();
        {
          const QImage img_ngw_u = b3c->grab().toImage();
          const qreal dpr = img_ngw_u.devicePixelRatio();
          const QPointF left_of_bend = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(ngw_bend.x - 2.0, ngw_tip.y));
          const int lx = std::clamp(
              static_cast<int>(std::lround(left_of_bend.x() * dpr)), 0,
              img_ngw_u.width() - 1);
          const int ly = std::clamp(
              static_cast<int>(std::lround(left_of_bend.y() * dpr)), 0,
              img_ngw_u.height() - 1);
          require(img_ngw_u.pixelColor(lx, ly) == QColor(255, 255, 255),
                  "Batch 4.7: Narrow-gap unselected arrowhead must stay clear of 90-deg corner");
        }
        CanvasTestPeer::StepSmokeSelectConns(b3c, {ngw_cid});
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -250.0));
        QApplication::processEvents();
        {
          const QImage img_ngw_s = b3c->grab().toImage();
          const qreal dpr = img_ngw_s.devicePixelRatio();
          const QPointF mid_stub = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF((ngw_bend.x + ngw_tip.x) * 0.5, ngw_tip.y - 2.5));
          const int mx = std::clamp(
              static_cast<int>(std::lround(mid_stub.x() * dpr)), 0,
              img_ngw_s.width() - 1);
          const int my = std::clamp(
              static_cast<int>(std::lround(mid_stub.y() * dpr)), 0,
              img_ngw_s.height() - 1);
          int max_b = 0;
          for (int dy = -2; dy <= 2; ++dy) {
            const QColor c = img_ngw_s.pixelColor(
                mx, std::clamp(my + dy, 0, img_ngw_s.height() - 1));
            max_b = std::max(max_b, c.blue() - c.red());
          }
          require(max_b > 60,
                  "Batch 4.7: Narrow-gap selected wire must retain blue halo on final stub");
        }

        // (f) ApplyInteractionConfig hot stub propagation to active router
        {
          const canvas::core::InteractionConfig saved_icfg =
              b3c->interaction_config();
          canvas::core::InteractionConfig hot_icfg = saved_icfg;
          hot_icfg.action_bar_expand_delay_ms = 750;
          hot_icfg.action_bar_exit_grace_ms = 660;
          hot_icfg.preferred_pin_stub_world_px = 26.0;
          hot_icfg.minimum_destination_stub_world_px = 18.0;
          b3c->ApplyInteractionConfig(hot_icfg);
          require(
              std::abs(b3c->router_view().config().pin_stub - 26.0) < 1e-6 &&
                  std::abs(b3c->router_view().config().min_dst_stub - 18.0) <
                      1e-6,
              "Batch 4.7: ApplyInteractionConfig must propagate updated stub lengths to router");
          auto* bar = b3c->action_bar();
          auto check_timer = [&](bool expanded, QEvent::Type event_type,
                                 int delay_ms) {
            bar->CancelTimers();
            bar->Configure(FloatingActionBarWidget::TargetKind::kSingleBlock,
                           expanded, false, false, false, false, false);
            QEvent event(event_type);
            QApplication::sendEvent(bar, &event);
            const auto timers = bar->findChildren<QTimer*>(
                QString(), Qt::FindDirectChildrenOnly);
            require(std::any_of(timers.begin(), timers.end(),
                                [&](const QTimer* timer) {
                                  return timer->isActive() &&
                                         timer->interval() == delay_ms;
                                }),
                    "Action bar event must use configured hover delay");
            bar->CancelTimers();
          };
          check_timer(false, QEvent::Enter, 750);
          check_timer(true, QEvent::Leave, 660);
          hot_icfg.preferred_pin_stub_world_px = 10001;
          b3c->ApplyInteractionConfig(hot_icfg);
          require(
              b3c->router_view().config().pin_stub == 26.0 &&
                  b3c->interaction_config().preferred_pin_stub_world_px == 26.0,
              "Rejected update must leave canvas and router in sync");
          b3c->ApplyInteractionConfig(saved_icfg);
        }

        // (g) kVirtualBus multi-rail rendering & arrow slant bevel trim on CanvasWidget
        {
          b3c->LoadTopology(0);
          const localroute::Id vb_a =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(-100.0, 0.0));
          const localroute::Id vb_b =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(100.0, 0.0));
          const localroute::Id vb_cid = b3c->AddWire(vb_a, 200, vb_b, 100);
          b3c->mutable_canvas_model().EnsureSignal(vb_cid).type =
              SignalType::kVirtualBus;
          b3c->ClearSelection();
          b3c->ResetLocalView();
          CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -250.0));
          for (double z : {0.5, 1.0}) {
            CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
            QApplication::processEvents();
            const QImage vimg = b3c->grab().toImage();
            const qreal dpr = vimg.devicePixelRatio();
            const QPointF mid_s = CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(0.0, 0.0));
            const int mid_x = std::clamp(
                static_cast<int>(std::lround(mid_s.x() * dpr)), 0,
                vimg.width() - 1);
            int top_rail_r = 255;
            int bot_rail_r = 255;
            for (int off : {1, 2, 3}) {
              top_rail_r = std::min(
                  top_rail_r,
                  vimg.pixelColor(
                          mid_x,
                          std::clamp(
                              static_cast<int>(std::lround((mid_s.y() - off) * dpr)),
                              0, vimg.height() - 1))
                      .red());
              bot_rail_r = std::min(
                  bot_rail_r,
                  vimg.pixelColor(
                          mid_x,
                          std::clamp(
                              static_cast<int>(std::lround((mid_s.y() + off) * dpr)),
                              0, vimg.height() - 1))
                      .red());
            }
            const int rail_thresh = (z < 0.75) ? 200 : 80;
            require(
                top_rail_r < rail_thresh && bot_rail_r < rail_thresh,
                "Batch 4.7: kVirtualBus mid-wire must render dark outer rails");

            const localroute::Point tip_w =
                b3c->router_view().route(vb_cid).points.back();
            const QPointF tip_s =
                CanvasTestPeer::StepSmokeWorldToScreen(b3c, QPointF(tip_w.x, tip_w.y));
            const int near_x = std::clamp(
                static_cast<int>(std::lround((tip_s.x() - 2.5) * dpr)), 0,
                vimg.width() - 1);
            const int slant_top_y = std::clamp(
                static_cast<int>(std::lround((tip_s.y() - 3.0) * dpr)), 0,
                vimg.height() - 1);
            const int slant_bot_y = std::clamp(
                static_cast<int>(std::lround((tip_s.y() + 3.0) * dpr)), 0,
                vimg.height() - 1);
            require(vimg.pixelColor(near_x, slant_top_y).red() > 240 &&
                        vimg.pixelColor(near_x, slant_bot_y).red() > 240,
                    "Batch 4.7: kVirtualBus rails must trim cleanly behind "
                    "arrow slant without poking out");
          }
        }

        // (h) 3px selection outline @1x, subsystem gradient & schematic
        // preview,
        //     and symmetric zoom-locked Trace Mode highlight (wire + block).
        {
          // h1) 3px blue selection outline at 100% with zero white gap.
          b3c->LoadTopology(0);
          const localroute::Id sel3_blk =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 0.0));
          const localroute::Rect sel3_r =
              b3c->router_view().block(sel3_blk).rect;
          CanvasTestPeer::StepSmokeSelectBlocks(b3c, {sel3_blk});
          b3c->ResetLocalView();
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 1.0);
          CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -250.0));
          QApplication::processEvents();
          const QImage s3_img = b3c->grab().toImage();
          const qreal s3_dpr = s3_img.devicePixelRatio();
          const QPointF s3_top = CanvasTestPeer::StepSmokeWorldToScreen(
              b3c, QPointF((sel3_r.l + sel3_r.r) * 0.5, sel3_r.t));
          const int s3_x =
              std::clamp(static_cast<int>(std::lround(s3_top.x() * s3_dpr)), 0,
                         s3_img.width() - 1);
          const int s3_cy = static_cast<int>(std::lround(s3_top.y() * s3_dpr));
          int black_y = -1;
          for (int dy = -4; dy <= 4; ++dy) {
            const int yy = std::clamp(s3_cy + dy, 0, s3_img.height() - 1);
            if (s3_img.pixelColor(s3_x, yy) == QColor(0, 0, 0)) {
              black_y = yy;
              break;
            }
          }
          require(
              black_y > 0,
              "Batch 4.7(h): Selected block must have pure black top border");
          int blue_px = 0;
          bool white_gap = false;
          for (int y = black_y - 1; y >= std::max(0, black_y - 8); --y) {
            const QColor c = s3_img.pixelColor(s3_x, y);
            if (c.blue() - c.red() > 120) {
              ++blue_px;
            } else {
              if (blue_px == 0 && c == QColor(255, 255, 255)) white_gap = true;
              break;
            }
          }
          require(!white_gap &&
                      blue_px == static_cast<int>(std::lround(3.0 * s3_dpr)),
                  "Batch 4.7(h): Default 1x selection border must be 3px solid "
                  "blue with zero gap");

          // h2) Empty Subsystem keeps clean gradient (no fake preview),
          //     while CreateSubsystemFromSelection immediately builds real
          //     internal topology preview and preserves it across Undo/Redo.
          b3c->LoadTopology(0);
          BlockTemplate sub_tmpl = u_tmpl;
          sub_tmpl.name = QStringLiteral("Subsystem");
          sub_tmpl.kind = BlockKind::kSubsystem;
          sub_tmpl.shape = BlockShape::kSubsystem;
          sub_tmpl.width = 220.0;
          sub_tmpl.height = 140.0;
          const localroute::Id sub_id =
              b3c->AddBlockFromTemplate(sub_tmpl, QPointF(0.0, 0.0));
          const CanvasBlockState* empty_sub_vis =
              b3c->canvas_model().FindBlock(sub_id);
          require(empty_sub_vis != nullptr &&
                      empty_sub_vis->content_preview.empty() &&
                      empty_sub_vis->content_preview_wires.empty(),
                  "Batch 4.7(h): Newly added empty Subsystem must have no "
                  "hardcoded fake preview");
          const localroute::Rect sub_r = b3c->router_view().block(sub_id).rect;
          b3c->ClearSelection();
          b3c->ResetLocalView();
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 1.0);
          CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -250.0));
          QApplication::processEvents();
          const QImage sub_img = b3c->grab().toImage();
          const qreal sub_dpr = sub_img.devicePixelRatio();
          const QPointF sub_top_s = CanvasTestPeer::StepSmokeWorldToScreen(
              b3c, QPointF(sub_r.l + 18.0, sub_r.t + 10.0));
          const QPointF sub_bot_s = CanvasTestPeer::StepSmokeWorldToScreen(
              b3c, QPointF(sub_r.l + 18.0, sub_r.b - 10.0));
          const QColor sub_top_c = sub_img.pixelColor(
              std::clamp(static_cast<int>(std::lround(sub_top_s.x() * sub_dpr)),
                         0, sub_img.width() - 1),
              std::clamp(static_cast<int>(std::lround(sub_top_s.y() * sub_dpr)),
                         0, sub_img.height() - 1));
          const QColor sub_bot_c = sub_img.pixelColor(
              std::clamp(static_cast<int>(std::lround(sub_bot_s.x() * sub_dpr)),
                         0, sub_img.width() - 1),
              std::clamp(static_cast<int>(std::lround(sub_bot_s.y() * sub_dpr)),
                         0, sub_img.height() - 1));
          require(sub_top_c.red() > sub_bot_c.red() + 10,
                  "Batch 4.7(h): Subsystem body must render a top-to-bottom "
                  "vertical gradient");

          // Grouped subsystem from 2 blocks + 1 wire shows real topology.
          b3c->LoadTopology(0);
          const localroute::Id gs_a =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(-90.0, 0.0));
          const localroute::Id gs_b =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(90.0, 0.0));
          (void)b3c->AddWire(gs_a, 200, gs_b, 100);
          QApplication::processEvents();
          CanvasTestPeer::StepSmokeSelectBlocks(b3c, {gs_a, gs_b});
          b3c->CreateSubsystemFromSelection();
          require(b3c->router_view().all_blocks().size() == 1u,
                  "Batch 4.7(h): Grouping 2 blocks must produce 1 Subsystem");
          const localroute::Id gs_sub_id =
              b3c->router_view().all_blocks().begin()->first;
          const CanvasBlockState* gs_vis =
              b3c->canvas_model().FindBlock(gs_sub_id);
          require(gs_vis != nullptr && gs_vis->content_preview.size() == 2u &&
                      !gs_vis->content_preview_wires.empty(),
                  "Batch 4.7(h): Grouped Subsystem must immediately populate "
                  "real child topology preview");
          const localroute::Rect gs_r =
              b3c->router_view().block(gs_sub_id).rect;
          b3c->ClearSelection();
          b3c->ResetLocalView();
          CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 1.0);
          CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -250.0));
          QApplication::processEvents();
          const QImage gs_img = b3c->grab().toImage();
          const qreal gs_dpr = gs_img.devicePixelRatio();
          const QPointF pv0 = CanvasTestPeer::StepSmokeWorldToScreen(
              b3c, QPointF(gs_r.l + 20.0, gs_r.t + 10.0));
          const QPointF pv1 = CanvasTestPeer::StepSmokeWorldToScreen(
              b3c, QPointF(gs_r.r - 20.0, gs_r.b - 10.0));
          bool saw_preview_ink = false;
          for (int y =
                   std::max(0, static_cast<int>(std::lround(pv0.y() * gs_dpr)));
               y <= std::min(gs_img.height() - 1,
                             static_cast<int>(std::lround(pv1.y() * gs_dpr)));
               ++y) {
            for (int x = std::max(
                     0, static_cast<int>(std::lround(pv0.x() * gs_dpr)));
                 x <= std::min(gs_img.width() - 1,
                               static_cast<int>(std::lround(pv1.x() * gs_dpr)));
                 ++x) {
              const QColor c = gs_img.pixelColor(x, y);
              if (c.red() < 200 && c.green() < 200 && c.blue() < 200) {
                saw_preview_ink = true;
                break;
              }
            }
            if (saw_preview_ink) break;
          }
          require(saw_preview_ink,
                  "Batch 4.7(h): Grouped Subsystem must render visible real "
                  "preview strokes");
          require(b3c->Undo() && b3c->router_view().all_blocks().size() == 2u,
                  "Batch 4.7(h): Undo CreateSubsystem must restore 2 blocks");
          require(b3c->Redo() && b3c->router_view().all_blocks().size() == 1u,
                  "Batch 4.7(h): Redo CreateSubsystem must restore Subsystem");
          const CanvasBlockState* gs_redo_vis =
              b3c->canvas_model().FindBlock(gs_sub_id);
          require(gs_redo_vis != nullptr &&
                      gs_redo_vis->content_preview.size() == 2u &&
                      !gs_redo_vis->content_preview_wires.empty(),
                  "Batch 4.7(h): Redo CreateSubsystem must preserve real "
                  "child topology preview");

          // h3) Trace Mode: symmetric wire halo & zero-gap zoom-locked block
          // border.
          b3c->LoadTopology(0);
          const localroute::Id tr_a =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(-100.0, 0.0));
          const localroute::Id tr_b =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(100.0, 0.0));
          const localroute::Id tr_cid = b3c->AddWire(tr_a, 200, tr_b, 100);
          const localroute::Rect tr_br = b3c->router_view().block(tr_b).rect;
          b3c->ClearSelection();
          CanvasTestPeer::StepSmokeStartTrace(b3c, tr_cid, /*to_source=*/false);
          b3c->ResetLocalView();
          CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -250.0));
          auto is_trace_yellow = [](const QColor& c) {
            return c.red() > 180 && c.green() > 140 && c.blue() < 120;
          };
          int tr_blk_px_1x = 0;
          int tr_blk_px_4x = 0;
          for (double z : {1.0, 1.75, 4.0}) {
            CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
            QApplication::processEvents();
            const QImage timg = b3c->grab().toImage();
            const qreal tdpr = timg.devicePixelRatio();
            if (tdpr <= 1.05 && (z == 1.0 || z == 4.0)) {
              const QPointF wmid = CanvasTestPeer::StepSmokeWorldToScreen(
                  b3c, QPointF(0.0, 0.0));
              const int wx =
                  std::clamp(static_cast<int>(std::lround(wmid.x() * tdpr)), 0,
                             timg.width() - 1);
              const int wcy = static_cast<int>(std::lround(wmid.y() * tdpr));
              int core_y = -1;
              for (int dy = -6; dy <= 6; ++dy) {
                const int yy = std::clamp(wcy + dy, 0, timg.height() - 1);
                const QColor c = timg.pixelColor(wx, yy);
                if (c.red() < 40 && c.green() < 40 && c.blue() < 40) {
                  core_y = yy;
                  break;
                }
              }
              require(core_y > 0,
                      "Batch 4.7(h): Traced wire must keep centered dark core");
              int top_y = 0;
              for (int y = core_y - 1; y >= std::max(0, core_y - 10); --y) {
                if (is_trace_yellow(timg.pixelColor(wx, y)))
                  ++top_y;
                else
                  break;
              }
              int bot_y = 0;
              for (int y = core_y + 1;
                   y <= std::min(timg.height() - 1, core_y + 10); ++y) {
                if (is_trace_yellow(timg.pixelColor(wx, y)))
                  ++bot_y;
                else
                  break;
              }
              const int expected_side = (z < 3.0) ? 2 : 3;
              require(top_y == bot_y && top_y == expected_side,
                      "Batch 4.7(h): Traced wire yellow halo must be strictly "
                      "symmetric and scale with zoom");
            }

            const QPointF btop = CanvasTestPeer::StepSmokeWorldToScreen(
                b3c, QPointF((tr_br.l + tr_br.r) * 0.5, tr_br.t));
            const int bx =
                std::clamp(static_cast<int>(std::lround(btop.x() * tdpr)), 0,
                           timg.width() - 1);
            const int bcy = static_cast<int>(std::lround(btop.y() * tdpr));
            int b_black_y = -1;
            for (int dy = -6; dy <= 6; ++dy) {
              const int yy = std::clamp(bcy + dy, 0, timg.height() - 1);
              if (timg.pixelColor(bx, yy) == QColor(0, 0, 0)) {
                b_black_y = yy;
                break;
              }
            }
            require(
                b_black_y > 0,
                "Batch 4.7(h): Traced block must preserve pure black border");
            int yellow_px = 0;
            for (int y = b_black_y - 1; y >= std::max(0, b_black_y - 12); --y) {
              if (is_trace_yellow(timg.pixelColor(bx, y)))
                ++yellow_px;
              else
                break;
            }
            require(yellow_px >= 2,
                    "Batch 4.7(h): Traced block yellow border must hug block "
                    "border with zero gap");
            if (z == 1.0) tr_blk_px_1x = yellow_px;
            if (z == 4.0) tr_blk_px_4x = yellow_px;
          }
          require(tr_blk_px_4x > tr_blk_px_1x,
                  "Batch 4.7(h): Traced block yellow border thickness must "
                  "grow with zoom");

          // h4) Control block border width progresses cleanly 1->1->2->3->4 px.
          CanvasTestPeer::StepSmokeKeyPress(
              b3c, Qt::Key_H, Qt::ControlModifier | Qt::ShiftModifier);
          b3c->LoadTopology(0);
          const localroute::Id bw_blk =
              b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 0.0));
          const localroute::Rect bw_r = b3c->router_view().block(bw_blk).rect;
          b3c->ClearSelection();
          b3c->ResetLocalView();
          CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -250.0));
          const std::pair<double, int> bw_cases[] = {
              {1.0, 1}, {1.5, 1}, {4.0, 2}, {7.0, 3}, {10.0, 4}};
          for (const auto& [z, expected_px] : bw_cases) {
            CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, z);
            QApplication::processEvents();
            const QImage bimg = b3c->grab().toImage();
            const qreal bdpr = bimg.devicePixelRatio();
            if (bdpr > 1.05) continue;
            const QPointF top_mid = CanvasTestPeer::StepSmokeWorldToScreen(
                b3c, QPointF((bw_r.l + bw_r.r) * 0.5, bw_r.t));
            const int bx =
                std::clamp(static_cast<int>(std::lround(top_mid.x() * bdpr)), 0,
                           bimg.width() - 1);
            const int bcy = static_cast<int>(std::lround(top_mid.y() * bdpr));
            int first_black = -1;
            for (int dy = -6; dy <= 6; ++dy) {
              const int yy = std::clamp(bcy + dy, 0, bimg.height() - 1);
              if (bimg.pixelColor(bx, yy) == QColor(0, 0, 0)) {
                first_black = yy;
                break;
              }
            }
            require(first_black >= 0,
                    "Batch 4.7(h4): Control block top border must be pure "
                    "black");
            int black_run = 0;
            for (int y = first_black;
                 y <= std::min(bimg.height() - 1, first_black + 10); ++y) {
              if (bimg.pixelColor(bx, y) == QColor(0, 0, 0))
                ++black_run;
              else
                break;
            }
            require(black_run == expected_px,
                    "Batch 4.7(h4): Control block border must progress "
                    "1->1->2->3->4 px across 1x/1.5x/4x/7x/10x");
          }

          // h5) Same-net control-flow '+' crossings from dragging a branch left
          //     across sibling vertical drops: zero bottom solder dots and
          //     render tunnel fades / hop arcs according to active cross style.
          {
            const auto saved_cross_style = b3c->cross_style();
            b3c->SetRouteMode(CanvasWidget::RouteMode::kSync);
            b3c->LoadTopology(0);
            const localroute::Id sn_src =
                b3c->AddBlockFromTemplate(u_tmpl, QPointF(0.0, 0.0));
            const localroute::Id sn_d1 =
                b3c->AddBlockFromTemplate(u_tmpl, QPointF(160.0, 180.0));
            const localroute::Id sn_d2 =
                b3c->AddBlockFromTemplate(u_tmpl, QPointF(180.0, 260.0));
            const localroute::Id sn_d3 =
                b3c->AddBlockFromTemplate(u_tmpl, QPointF(260.0, 100.0));
            const localroute::Id sn_c1 = b3c->AddWire(sn_src, 200, sn_d1, 100);
            const localroute::Id sn_c2 = b3c->AddWire(sn_src, 200, sn_d2, 100);
            const localroute::Id sn_c3 = b3c->AddWire(sn_src, 200, sn_d3, 100);
            const localroute::Point sp_pt =
                b3c->router_view().route(sn_c1).points.front();
            const double x1 = sp_pt.x + 28.0;
            const double x2 = sp_pt.x + 48.0;
            const double x3 = sp_pt.x + 12.0;
            auto first_vert_seg = [&](localroute::Id cid) -> std::size_t {
              const auto& pts = b3c->router_view().route(cid).points;
              for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
                if (std::abs(pts[i].x - pts[i + 1].x) <= 1e-3 &&
                    std::abs(pts[i + 1].y - pts[i].y) > 1.0) {
                  return i;
                }
              }
              return 1;
            };
            require(CanvasTestPeer::StepSmokeSegmentDrag(
                        b3c, sn_c1, first_vert_seg(sn_c1), x1) &&
                        CanvasTestPeer::StepSmokeSegmentDrag(
                            b3c, sn_c2, first_vert_seg(sn_c2), x2) &&
                        CanvasTestPeer::StepSmokeSegmentDrag(
                            b3c, sn_c3, first_vert_seg(sn_c3), x3),
                    "Batch 4.7(h5): Must drag sibling vertical segments into "
                    "crossing layout");
            const double y_cross =
                b3c->router_view().route(sn_c3).points.back().y;
            const auto& r1_pts = b3c->router_view().route(sn_c1).points;
            const auto& r2_pts = b3c->router_view().route(sn_c2).points;
            const double r1_x = r1_pts[first_vert_seg(sn_c1)].x;
            const double r2_x = r2_pts[first_vert_seg(sn_c2)].x;
            b3c->ClearSelection();
            b3c->ResetLocalView();
            CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 1.0);
            CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -250.0));
            const auto joints =
                b3c->router_view().ComputeSolderJoints({sn_c1, sn_c2, sn_c3});
            bool has_bottom_dot = false;
            for (const auto& j : joints) {
              if (std::abs(j.y - y_cross) < 1.0 &&
                  (std::abs(j.x - r1_x) < 1.0 || std::abs(j.x - r2_x) < 1.0)) {
                has_bottom_dot = true;
              }
            }
            require(!has_bottom_dot,
                    "Batch 4.7(h5): Same-net control '+' crossings must not "
                    "emit solder dots");

            b3c->SetCrossStyle(canvas::core::CrossStyle::kTunnel);
            QApplication::processEvents();
            (void)b3c->grab();
            require(CanvasTestPeer::StepSmokeCrossingFadeCount(b3c) >= 2u,
                    "Batch 4.7(h5): Tunnel mode must render gap fades at "
                    "same-net control '+' crossings");

            b3c->SetCrossStyle(canvas::core::CrossStyle::kHop);
            QApplication::processEvents();
            (void)b3c->grab();
            require(CanvasTestPeer::StepSmokeHopCount(b3c) >= 2u,
                    "Batch 4.7(h5): Hop mode must render hop arcs at same-net "
                    "control '+' crossings");

            b3c->SetCrossStyle(saved_cross_style);
          }
        }
      }

      // Phase 2 Track A Batch 2:
      // (a) Large topology (>256 wires) zoom & Space+drag pan spatial culling
      // check.
      {
        b3c->SetRouteMode(CanvasWidget::RouteMode::kSync);
        b3c->LoadTopology(0);
        BlockTemplate multi_pin_tmpl;
        multi_pin_tmpl.name = QStringLiteral("MultiPin");
        multi_pin_tmpl.width = 60.0;
        multi_pin_tmpl.height = 240.0;
        multi_pin_tmpl.left_pins = 20;
        multi_pin_tmpl.right_pins = 20;
        for (int pair = 0; pair < 14; ++pair) {
          const double y = static_cast<double>(pair) * 280.0;
          const localroute::Id lhs =
              b3c->AddBlockFromTemplate(multi_pin_tmpl, QPointF(0.0, y));
          const localroute::Id rhs =
              b3c->AddBlockFromTemplate(multi_pin_tmpl, QPointF(260.0, y));
          for (int p = 0; p < 20; ++p) {
            b3c->AddWire(lhs, static_cast<localroute::Id>(200 + p), rhs,
                         static_cast<localroute::Id>(100 + p));
          }
        }
        require(b3c->conn_count() == 280u,
                "Track A Batch 2: Must construct 280 wires (>256 threshold)");
        b3c->FitAll();
        QApplication::processEvents();
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 2.5);
        QApplication::processEvents();
        const QPointF p_center = CanvasTestPeer::StepSmokeScreenToWorld(b3c, QPointF(b3c->width() * 0.5, b3c->height() * 0.5));
        CanvasTestPeer::StepSmokeKeyPress(b3c, Qt::Key_Space);
        MouseDrag(b3c, p_center,
                  QPointF(p_center.x() + 60.0, p_center.y() + 40.0));
        CanvasTestPeer::StepSmokeKeyRelease(b3c, Qt::Key_Space);
        QApplication::processEvents();
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 0.5);
        QApplication::processEvents();
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 1.2);
        QApplication::processEvents();
        const QImage culled_img = b3c->grab().toImage();
        int non_white_px = 0;
        for (int y = 0; y < culled_img.height(); y += 8) {
          for (int x = 0; x < culled_img.width(); x += 8) {
            const QColor px = culled_img.pixelColor(x, y);
            if (px.red() < 245 || px.green() < 245 || px.blue() < 245) {
              ++non_white_px;
            }
          }
        }
        require(non_white_px >= 20,
                "Track A Batch 2: >256-wire zoomed/panned viewport must still render visible blocks and wires");
      }

      // (b) Inspector signal-type toggle (kScalar <-> kPhysical) must immediately
      //     invalidate CachedConnectionNetIds() and update wire coloring & solder joint.
      {
        b3c->LoadTopology(0);
        b3c->SetPhysicalDomainsColorEnabled(true);
        const BlockTemplate pt_tmpl = [&]() {
          BlockTemplate t;
          t.name = QStringLiteral("ProbeBlock");
          t.width = 60.0;
          t.height = 40.0;
          t.left_pins = 1;
          t.right_pins = 1;
          return t;
        }();
        const localroute::Id ps1 =
            b3c->AddBlockFromTemplate(pt_tmpl, QPointF(-200.0, 0.0));
        const localroute::Id ps2 =
            b3c->AddBlockFromTemplate(pt_tmpl, QPointF(-200.0, 120.0));
        const localroute::Id pd =
            b3c->AddBlockFromTemplate(pt_tmpl, QPointF(160.0, 0.0));
        const localroute::Id pw1 = b3c->AddWire(ps1, 200, pd, 100);
        const localroute::Id pw2 = b3c->AddWire(ps2, 200, pd, 100);
        require(pw1 != 0 && pw2 != 0,
                "Track A Batch 2: Failed to create shared-target wires for live signal-type test");
        b3c->ClearSelection();
        b3c->ResetLocalView();
        CanvasTestPeer::StepSmokeSetZoomKeepingCenter(b3c, 1.0);
        CanvasTestPeer::StepSmokeMouseMove(b3c, QPointF(0.0, -260.0));
        QApplication::processEvents();

        auto sample_mid_color = [&](localroute::Id cid) -> QColor {
          const auto& pts = b3c->router_view().route(cid).points;
          require(pts.size() >= 2, "Track A Batch 2: Wire must have >= 2 points");
          const QPointF mid_w((pts[0].x + pts[1].x) * 0.5,
                              (pts[0].y + pts[1].y) * 0.5);
          const QImage img = b3c->grab().toImage();
          const qreal dpr = img.devicePixelRatio();
          const QPointF sp = CanvasTestPeer::StepSmokeWorldToScreen(b3c, mid_w);
          const int cx = std::clamp(
              static_cast<int>(std::lround(sp.x() * dpr)), 0, img.width() - 1);
          const int cy = std::clamp(
              static_cast<int>(std::lround(sp.y() * dpr)), 0, img.height() - 1);
          QColor best = Qt::white;
          int min_lum = 255 * 3;
          for (int dy = -4; dy <= 4; ++dy) {
            for (int dx = -4; dx <= 4; ++dx) {
              const QColor c = img.pixelColor(
                  std::clamp(cx + dx, 0, img.width() - 1),
                  std::clamp(cy + dy, 0, img.height() - 1));
              const int lum = c.red() + c.green() + c.blue();
              if (lum < min_lum) {
                min_lum = lum;
                best = c;
              }
            }
          }
          return best;
        };

        // Initially scalar control wires: pure dark/black ink (blue - red near 0).
        const QColor c_before = sample_mid_color(pw2);
        require(c_before.red() < 40 && std::abs(c_before.blue() - c_before.red()) < 20,
                "Track A Batch 2: Initial kScalar wire must render black");

        // Switch both wires to kPhysical + kElectrical via inspector update path.
        canvas::core::CanvasSignalState phys_st;
        phys_st.type = canvas::core::SignalType::kPhysical;
        phys_st.domain = canvas::core::PhysicalDomain::kElectrical;
        b3c->UpdateSignalVisualFromInspector(pw1, phys_st);
        b3c->UpdateSignalVisualFromInspector(pw2, phys_st);
        QApplication::processEvents();
        const QColor c_phys = sample_mid_color(pw2);
        require(c_phys.blue() > c_phys.red() + 40,
                "Track A Batch 2: Toggling to kPhysical/kElectrical must immediately recolor wire blue");
        const auto joints = b3c->router_view().ComputeSolderJoints(
            {pw1, pw2}, &b3c->router_view().equipotential_net_ids());
        require(!joints.empty(),
                "Track A Batch 2: Shared physical wires must synchronize router equipotential net and yield solder joint");

        // Switch pw2 back to kScalar: wire must immediately revert to black.
        canvas::core::CanvasSignalState ctrl_st;
        ctrl_st.type = canvas::core::SignalType::kScalar;
        ctrl_st.domain = canvas::core::PhysicalDomain::kNone;
        b3c->UpdateSignalVisualFromInspector(pw2, ctrl_st);
        QApplication::processEvents();
        const QColor c_reverted = sample_mid_color(pw2);
        require(c_reverted.red() < 40 &&
                    std::abs(c_reverted.blue() - c_reverted.red()) < 20,
                "Track A Batch 2: Reverting to kScalar must immediately restore black wire coloring");
        b3c->SetPhysicalDomainsColorEnabled(false);
      }
    }

    // Quality Audit Batch 2 regressions (P1-4, P1-5, P1-6, P2-2).
    {
      CanvasWidget audit_canvas;
      audit_canvas.resize(1024, 768);
      audit_canvas.SetFitAnimationMs(0);
      audit_canvas.LoadTopology(0);
      audit_canvas.show();
      QApplication::processEvents();

      BlockTemplate basic_t;
      basic_t.name = QStringLiteral("Gain");
      basic_t.block_name = basic_t.name;
      basic_t.width = 64.0;
      basic_t.height = 48.0;
      basic_t.left_pins = 1;
      basic_t.right_pins = 1;

      const auto b1 = audit_canvas.AddBlockFromTemplate(basic_t, {0.0, 0.0});
      const auto b2 = audit_canvas.AddBlockFromTemplate(basic_t, {240.0, 0.0});
      const auto w1 = audit_canvas.AddWire(b1, 200, b2, 100);
      require(b1 != 0 && b2 != 0 && w1 != 0,
              "Batch 2 audit fixture must create two blocks and one wire");

      // P1-5: async SetBlockPorts must not leave surviving wire stuck pending
      // on Undo -> Redo.
      audit_canvas.SetRouteMode(CanvasWidget::RouteMode::kAsync);
      QApplication::processEvents();
      audit_canvas.SetBlockPorts(b1, 1, 2, 0, 0);
      bool ok_undo = false;
      bool ok_redo = false;
      CanvasTestPeer::StepSmokeUndo(&audit_canvas, &ok_undo);
      CanvasTestPeer::StepSmokeRedo(&audit_canvas, &ok_redo);
      require(ok_undo && ok_redo, "Batch 2 P1-5: async undo/redo must succeed");
      audit_canvas.SetRouteMode(CanvasWidget::RouteMode::kSync);
      QApplication::processEvents();
      const auto wit = audit_canvas.router_view().all_routes().find(w1);
      require(wit != audit_canvas.router_view().all_routes().end() &&
                  wit->second.status != localroute::Status::kPending &&
                  wit->second.points.size() >= 2,
              "Batch 2 P1-5: surviving wire must stay valid after async redo");

      // Also verify kSync SetBlockPorts Undo -> Redo.
      audit_canvas.SetBlockPorts(b1, 1, 3, 0, 0);
      CanvasTestPeer::StepSmokeUndo(&audit_canvas, &ok_undo);
      CanvasTestPeer::StepSmokeRedo(&audit_canvas, &ok_redo);
      require(ok_undo && ok_redo, "Batch 2 P1-5: sync undo/redo must succeed");
      const auto wit_sync = audit_canvas.router_view().all_routes().find(w1);
      require(wit_sync != audit_canvas.router_view().all_routes().end() &&
                  wit_sync->second.status != localroute::Status::kPending &&
                  wit_sync->second.points.size() >= 2,
              "Batch 2 P1-5: surviving wire must stay valid after sync redo");

      // P1-6: disabling channel nudging keeps equipotential net IDs synced.
      canvas::core::CanvasSignalState phys_sig;
      phys_sig.type = canvas::core::SignalType::kPhysical;
      phys_sig.domain = canvas::core::PhysicalDomain::kElectrical;
      audit_canvas.UpdateSignalVisualFromInspector(w1, phys_sig);
      audit_canvas.SetEnableChannelNudging(false);
      require(
          audit_canvas.router_view().equipotential_net_ids().count(w1) == 1u,
          "Batch 2 P1-6: equipotential net IDs must sync before reroute");

      // P2-2: toggle_bus_notation must push Undo command and mark project
      // dirty.
      QTemporaryDir save_dir;
      require(save_dir.isValid(), "Batch 2 P2-2 needs temp dir");
      const QString proj_path =
          save_dir.filePath(QStringLiteral("p2_2_audit.json"));
      require(audit_canvas.SaveProjectFile(proj_path),
              "Batch 2 P2-2: save baseline project");
      require(!audit_canvas.is_project_dirty(),
              "Batch 2 P2-2: project must be clean after save");
      audit_canvas.mutable_canvas_model()
          .EnsureBlock(b1, "Gain")
          .bus_compact_notation = false;
      CanvasTestPeer::StepSmokeSelectBlocks(&audit_canvas, {b1});
      CanvasTestPeer::StepSmokeActionBarCommand(
          &audit_canvas, QStringLiteral("toggle_bus_notation"));
      require(audit_canvas.is_project_dirty(),
              "Batch 2 P2-2: toggle_bus_notation must mark project dirty");
      const auto* blk_after = audit_canvas.canvas_model().FindBlock(b1);
      require(blk_after && blk_after->bus_compact_notation,
              "Batch 2 P2-2: toggle_bus_notation must flip flag true");
      CanvasTestPeer::StepSmokeUndo(&audit_canvas, &ok_undo);
      require(ok_undo, "Batch 2 P2-2: undo toggle_bus_notation must succeed");
      const auto* blk_undone = audit_canvas.canvas_model().FindBlock(b1);
      require(blk_undone && !blk_undone->bus_compact_notation,
              "Batch 2 P2-2: undo must restore bus_compact_notation");

      // P1-4: dropping a non-square block onto a vertical wire segment rotates
      // the block and preserves the rotated rect across Undo -> Redo.
      CanvasWidget drop_canvas;
      drop_canvas.resize(1024, 768);
      drop_canvas.SetFitAnimationMs(0);
      drop_canvas.LoadTopology(0);
      drop_canvas.show();
      QApplication::processEvents();
      const auto va = drop_canvas.AddBlockFromTemplate(basic_t, {0.0, -140.0});
      const auto vb = drop_canvas.AddBlockFromTemplate(basic_t, {220.0, 140.0});
      const auto vw = drop_canvas.AddWire(va, 200, vb, 100);
      require(va != 0 && vb != 0 && vw != 0,
              "Batch 2 P1-4 fixture must create blocks and wire");
      drop_canvas.ResetLocalView();
      CanvasTestPeer::StepSmokeSetZoomKeepingCenter(&drop_canvas, 1.0);
      const auto vrit = drop_canvas.router_view().all_routes().find(vw);
      require(vrit != drop_canvas.router_view().all_routes().end() &&
                  vrit->second.points.size() >= 2,
              "Batch 2 P1-4 wire must be routed");
      bool found_vert = false;
      QPointF drop_pt;
      for (std::size_t i = 1; i < vrit->second.points.size(); ++i) {
        const auto p0 = vrit->second.points[i - 1];
        const auto p1 = vrit->second.points[i];
        if (std::abs(p0.x - p1.x) < 1e-3 && std::abs(p1.y - p0.y) >= 80.0) {
          drop_pt = QPointF(p0.x, 0.5 * (p0.y + p1.y));
          found_vert = true;
          break;
        }
      }
      require(found_vert,
              "Batch 2 P1-4 fixture wire must contain a vertical segment");
      std::unordered_set<localroute::Id> before_ids;
      for (const auto& kv : drop_canvas.router_view().all_blocks()) {
        before_ids.insert(kv.first);
      }
      QMimeData drop_mime;
      drop_mime.setData(kBlockTemplateMime, EncodeBlockTemplate(basic_t));
      const bool dropped =
          CanvasTestPeer::StepSmokeDropMime(&drop_canvas, drop_pt, &drop_mime);
      require(dropped, "Batch 2 P1-4 drop on vertical wire must be accepted");
      localroute::Id new_id = 0;
      for (const auto& kv : drop_canvas.router_view().all_blocks()) {
        if (!before_ids.count(kv.first)) new_id = kv.first;
      }
      require(new_id != 0, "Batch 2 P1-4 drop must create a block");
      const localroute::Rect r_init =
          drop_canvas.router_view().block(new_id).rect;
      require((r_init.b - r_init.t) > (r_init.r - r_init.l),
              "Batch 2 P1-4 dropped block must rotate vertically");
      CanvasTestPeer::StepSmokeUndo(&drop_canvas, &ok_undo);
      CanvasTestPeer::StepSmokeRedo(&drop_canvas, &ok_redo);
      require(ok_undo && ok_redo &&
                  drop_canvas.router_view().all_blocks().count(new_id) == 1u,
              "Batch 2 P1-4 undo/redo must restore dropped block");
      const localroute::Rect r_redo =
          drop_canvas.router_view().block(new_id).rect;
      require((r_redo.b - r_redo.t) > (r_redo.r - r_redo.l),
              "Batch 2 P1-4 redo must preserve rotated block rect");
    }
}

}  // namespace ui_tests
