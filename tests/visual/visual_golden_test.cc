#include <QColor>
#include <QFont>
#include <QGuiApplication>
#include <QImage>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include "canvas/core/block_registry.h"
#include "canvas/render/block_symbol_painter.h"
#include "canvas/render/render_cache_manager.h"
#include "canvas/render/render_pass.h"
#include "canvas/render/render_passes.h"
#include "canvas/render/tunnel_crossing_math.h"
#include "canvas/render/viewport_camera.h"

namespace {

void Require(bool cond, const char* msg) {
  if (!cond) {
    throw std::runtime_error(msg);
  }
}

bool SameRgb(const QColor& a, const QColor& b, int tol = 2) {
  return std::abs(a.red() - b.red()) <= tol &&
         std::abs(a.green() - b.green()) <= tol &&
         std::abs(a.blue() - b.blue()) <= tol;
}

}  // namespace

int main(int argc, char* argv[]) {
  QGuiApplication app(argc, argv);
  try {
    // 1) ViewportCamera anchor-zoom invariance, FitRect & Reset100KeepingCenter.
    {
      canvas::render::ViewportCamera cam;
      cam.SetViewport(1000.0, 600.0, 1.5);
      const QPointF anchor(320.0, 210.0);
      const QPointF world_before = cam.ScreenToWorld(anchor);
      cam.SetZoomAtAnchor(2.0, anchor);
      const QPointF world_after = cam.ScreenToWorld(anchor);
      Require(std::abs(world_before.x() - world_after.x()) < 1e-6 &&
                  std::abs(world_before.y() - world_after.y()) < 1e-6,
              "ViewportCamera anchor zoom must preserve world point under cursor");

      cam.FitRect({100.0, 50.0, 500.0, 250.0}, 0.08, 36.0);
      const QPointF screen_center = cam.WorldToScreen(localroute::Point{300.0, 150.0});
      Require(std::abs(screen_center.x() - 500.0) < 1e-6 &&
                  std::abs(screen_center.y() - 300.0) < 1e-6,
              "FitRect must center world bounds in viewport");

      cam.Reset100KeepingCenter();
      const QPointF world_center = cam.ScreenToWorld(QPointF(500.0, 300.0));
      Require(std::abs(cam.zoom() - 1.0) < 1e-9 &&
                  std::abs(world_center.x() - 300.0) < 1e-6 &&
                  std::abs(world_center.y() - 150.0) < 1e-6,
              "Reset100KeepingCenter must restore zoom=1 keeping center");
    }

    // 2) TunnelCrossingMath exact zero gap, linear ramp, and overlap midpoint.
    {
      const std::vector<double> single{100.0};
      Require(canvas::render::EvaluateTunnelAlpha(100.0, single, 3.0, 10.0) == 0,
              "Tunnel alpha at crossing center must be 0");
      Require(canvas::render::EvaluateTunnelAlpha(97.0, single, 3.0, 10.0) == 0,
              "Tunnel alpha at gap edge must be 0");
      Require(canvas::render::EvaluateTunnelAlpha(92.0, single, 3.0, 10.0) == 128,
              "Tunnel alpha halfway up ramp must be ~128");
      Require(canvas::render::EvaluateTunnelAlpha(87.0, single, 3.0, 10.0) == 255,
              "Tunnel alpha beyond half_gap+fade_len must be 255");

      const std::vector<double> overlap{100.0, 114.0};
      const auto decomp = canvas::render::ComputeTunnelCrossings(
          50.0, 160.0, overlap, 3.0, 10.0);
      Require(decomp.solid_spans.size() == 2 && !decomp.fade_spans.empty(),
              "Overlapping tunnel crossings must emit 2 outer solid spans and inner fades");
      const int mid_alpha =
          canvas::render::EvaluateTunnelAlpha(107.0, overlap, 3.0, 10.0);
      Require(mid_alpha > 0 && mid_alpha < 255,
              "Midpoint between overlapping crossings must stay partial alpha");
    }

    // 3) RenderToImage golden test: Tunnel clear gap lets Area color shine
    //    through (zero white mask), and bidirectional tie-break swaps cut wire.
    {
      canvas::render::RenderPipeline pipeline;
      pipeline.AddDefaultPasses();
      Require(pipeline.PassCount() == 6, "RenderPipeline must register 6 passes");

      std::unordered_map<localroute::Id, localroute::Block> blocks;
      std::unordered_map<localroute::Id, localroute::Conn> conns;
      conns[1] = {1, 1, 200, 2, 100};
      conns[2] = {2, 3, 200, 4, 100};
      std::unordered_map<localroute::Id, localroute::Route> routes;
      // Horizontal wire at y=120, Vertical wire at x=120.
      localroute::Route r1;
      r1.status = localroute::Status::kValid;
      r1.points = {localroute::Point{60.0, 120.0},
                   localroute::Point{180.0, 120.0}};
      r1.method = localroute::RouteMethod::kSimple;
      routes[1] = std::move(r1);

      localroute::Route r2;
      r2.status = localroute::Status::kValid;
      r2.points = {localroute::Point{120.0, 60.0},
                   localroute::Point{120.0, 180.0}};
      r2.method = localroute::RouteMethod::kSimple;
      routes[2] = std::move(r2);

      canvas::core::CanvasModel model;
      canvas::core::CanvasAnnotation area;
      area.id = 1;
      area.kind = canvas::core::CanvasAnnotationKind::kArea;
      area.rect = {30.0, 30.0, 210.0, 210.0};
      area.color = 0xFFD8E8FF;  // rgb(216, 232, 255)
      model.annotations().push_back(area);

      canvas::render::RenderSceneSnapshot scene;
      scene.blocks = &blocks;
      scene.conns = &conns;
      scene.routes = &routes;
      scene.model = &model;
      scene.interaction.cross_style = canvas::core::CrossStyle::kTunnel;
      scene.interaction.tunnel_half_gap_px = 4.0;
      scene.interaction.tunnel_fade_length_px = 8.0;
      scene.interaction.crossing_vertical_under_horizontal = true;

      const QImage img_vcut = pipeline.RenderToImage(scene, 240, 240, 1.0);
      const QColor area_rgb(216, 232, 255);
      // On vertical wire inside gap (y=118 is 2px above crossing at 120):
      Require(SameRgb(img_vcut.pixelColor(120, 118), area_rgb),
              "Tunnel vertical gap must expose underlying Area color without white mask");
      // Horizontal wire passes uncut through x=118, y=120:
      Require(img_vcut.pixelColor(118, 120).red() < 60,
              "Horizontal wire must remain solid under vertical-under-horizontal mode");

      scene.interaction.crossing_vertical_under_horizontal = false;
      const QImage img_hcut = pipeline.RenderToImage(scene, 240, 240, 1.0);
      Require(SameRgb(img_hcut.pixelColor(118, 120), area_rgb),
              "Horizontal-under-vertical mode must expose Area color on horizontal gap");
      Require(img_hcut.pixelColor(120, 118).red() < 60,
              "Vertical wire must remain solid when cutting horizontal wire");
    }

    // 4) Classic vs Modern shadow toggle + shadow LOD zoom gate.
    {
      canvas::render::RenderPipeline pipeline;
      pipeline.AddDefaultPasses();
      std::unordered_map<localroute::Id, localroute::Block> blocks;
      blocks[1] = {1, {60.0, 60.0, 140.0, 110.0}, {}};
      canvas::core::CanvasModel model;
      model.EnsureBlock(1, "B1");

      canvas::render::RenderSceneSnapshot scene;
      scene.blocks = &blocks;
      scene.model = &model;
      scene.theme.canvas_background = 0xFFFFFFFF;
      scene.theme.shadow_lod_min_zoom = 0.35;

      // Modern + zoom=1.0 -> pixel at (141, 90) (inside +2px/+1px right shadow) darkens.
      scene.theme.modern_theme_enabled = true;
      scene.camera.SetZoom(1.0);
      const QImage modern_img = pipeline.RenderToImage(scene, 240, 200, 1.0);
      Require(modern_img.pixelColor(141, 90).red() < 252,
              "Modern theme at zoom=1.0 must render drop shadow");

      // Classic theme -> exact white canvas background at shadow offset.
      scene.theme.modern_theme_enabled = false;
      const QImage classic_img = pipeline.RenderToImage(scene, 240, 200, 1.0);
      Require(SameRgb(classic_img.pixelColor(141, 90), QColor(255, 255, 255), 0),
              "Classic theme must suppress block shadow");

      // Modern + zoom=0.25 < shadow_lod_min_zoom=0.35 -> world (140,110) scales to (35,27.5);
      // right-of-block pixel (36, 24) stays exact white without shadow.
      scene.theme.modern_theme_enabled = true;
      scene.camera.SetZoom(0.25);
      const QImage low_zoom_img = pipeline.RenderToImage(scene, 240, 200, 1.0);
      Require(SameRgb(low_zoom_img.pixelColor(36, 24), QColor(255, 255, 255), 0),
              "Low zoom below shadow_lod_min_zoom must skip shadow rendering");
    }

    // 5) Overflow placeholder degradation (-K- / -C-) + PhysicalDomain wire toggle.
    {
      canvas::core::CanvasBlockState gain;
      gain.main_parameter = "1234567890.12345";
      gain.overflow_placeholder = "-K-";
      canvas::core::CanvasBlockState constant;
      constant.main_parameter = "999999999.99999";
      constant.overflow_placeholder = "-C-";
      QFont font;
      font.setPointSize(10);
      Require(canvas::render::FormatBlockFaceParameter(gain, font, 16.0) ==
                  QLatin1String("-K-"),
              "Gain overflow must degrade to -K-");
      Require(canvas::render::FormatBlockFaceParameter(constant, font, 16.0) ==
                  QLatin1String("-C-"),
              "Constant overflow must degrade to -C-");

      canvas::render::RenderPipeline pipeline;
      pipeline.AddDefaultPasses();
      std::unordered_map<localroute::Id, localroute::Conn> conns;
      conns[1] = {1, 1, 200, 2, 100};
      std::unordered_map<localroute::Id, localroute::Route> routes;
      localroute::Route phys_route;
      phys_route.status = localroute::Status::kValid;
      phys_route.points = {localroute::Point{20.0, 50.0},
                           localroute::Point{120.0, 50.0}};
      phys_route.method = localroute::RouteMethod::kSimple;
      routes[1] = std::move(phys_route);
      canvas::core::CanvasModel model;
      auto& sig = model.EnsureSignal(1);
      sig.type = canvas::core::SignalType::kPhysical;
      sig.domain = canvas::core::PhysicalDomain::kElectrical;

      canvas::render::RenderSceneSnapshot scene;
      scene.conns = &conns;
      scene.routes = &routes;
      scene.model = &model;
      scene.theme.domain_electrical = 0xFF0072BD;
      scene.theme.block_border = 0xFF000000;

      scene.physical_domains_color_enabled = true;
      const QImage phys_on = pipeline.RenderToImage(scene, 160, 100, 1.0);
      Require(SameRgb(phys_on.pixelColor(60, 50), QColor(0, 114, 189), 4),
              "Physical wire must render domain color when enabled");

      scene.physical_domains_color_enabled = false;
      const QImage phys_off = pipeline.RenderToImage(scene, 160, 100, 1.0);
      Require(SameRgb(phys_off.pixelColor(60, 50), QColor(0, 0, 0), 4),
              "Physical wire must fall back to black when domain colors disabled");
    }

    // 6) RenderCacheManager DPR invalidation & preview reuse.
    {
      canvas::render::RenderCacheManager cache(4);
      canvas::core::CanvasBlockState sub;
      sub.shape = canvas::core::BlockShape::kSubsystem;
      canvas::core::ThemeConfig theme;
      const auto& img1 = cache.GetOrBuildPreview(1, sub, theme);
      Require(!img1.isNull() && cache.size() == 1 && cache.cache_version() == 1,
              "RenderCacheManager must populate cached preview image");
      cache.SetDpr(2.0);
      Require(cache.size() == 0 && cache.cache_version() == 2,
              "Changing DPR must invalidate cache and increment version");
    }

    // 7) Block foreground_color propagates to outgoing scalar signal wire.
    {
      canvas::render::RenderPipeline pipeline;
      pipeline.AddDefaultPasses();
      std::unordered_map<localroute::Id, localroute::Block> blocks;
      blocks[1] = {1, {20.0, 30.0, 60.0, 70.0},
                   {{200, 1.0, 0.5, localroute::kRight}}};
      blocks[2] = {2, {140.0, 30.0, 180.0, 70.0},
                   {{100, 0.0, 0.5, localroute::kLeft}}};
      std::unordered_map<localroute::Id, localroute::Conn> conns;
      conns[1] = {1, 1, 200, 2, 100};
      std::unordered_map<localroute::Id, localroute::Route> routes;
      localroute::Route wr;
      wr.status = localroute::Status::kValid;
      wr.points = {localroute::Point{60.0, 50.0}, localroute::Point{140.0, 50.0}};
      wr.method = localroute::RouteMethod::kSimple;
      routes[1] = std::move(wr);

      canvas::core::CanvasModel model;
      model.EnsureBlock(1, "Src").foreground_color = 0xFFE53935;
      model.EnsureBlock(2, "Dst");
      model.EnsureSignal(1);

      canvas::render::RenderSceneSnapshot scene;
      scene.blocks = &blocks;
      scene.conns = &conns;
      scene.routes = &routes;
      scene.model = &model;
      const QImage img = pipeline.RenderToImage(scene, 200, 100, 1.0);
      Require(SameRgb(img.pixelColor(100, 50), QColor(229, 57, 53), 4),
              "Outgoing signal wire must inherit source block foreground_color");
    }

    // 8) Subsystem Content Preview renders when valid and suppresses under mask/depth.
    {
      canvas::render::RenderPipeline pipeline;
      pipeline.AddDefaultPasses();
      std::unordered_map<localroute::Id, localroute::Block> blocks;
      blocks[1] = {1, {20.0, 20.0, 180.0, 120.0}, {}};
      canvas::core::CanvasModel model;
      auto& vis = model.EnsureBlock(1, "Sub");
      vis.shape = canvas::core::BlockShape::kSubsystem;
      vis.content_preview_enabled = true;
      vis.content_preview = {{0.18, 0.25, 0.28, 0.50,
                              canvas::core::BlockShape::kStandardRect}};

      canvas::render::RenderSceneSnapshot scene;
      scene.blocks = &blocks;
      scene.model = &model;
      scene.nesting_depth = 0;
      const QImage visible_img = pipeline.RenderToImage(scene, 200, 140, 1.0);
      vis.has_custom_mask_image = true;
      const QImage masked_img = pipeline.RenderToImage(scene, 200, 140, 1.0);
      vis.has_custom_mask_image = false;
      scene.nesting_depth = scene.theme.content_preview_max_depth + 1;
      const QImage deep_img = pipeline.RenderToImage(scene, 200, 140, 1.0);
      Require(visible_img != masked_img && masked_img == deep_img,
              "Content preview must render cleanly and suppress on mask or depth");

      // Empty subsystems (no content_preview / content_preview_wires) must
      // NOT draw fake '[ ]--[ ]' placeholders.
      vis.content_preview.clear();
      vis.content_preview_wires.clear();
      scene.nesting_depth = 0;
      const QImage empty_sub_img = pipeline.RenderToImage(scene, 200, 140, 1.0);
      Require(empty_sub_img == deep_img,
              "Empty subsystem must suppress fake placeholder content preview");
    }

    // 9) Multi-domain split borders, off-mode black wires + o/triangle ports,
    //    and 14-state PortValue labels.
    {
      canvas::render::RenderPipeline pipeline;
      pipeline.AddDefaultPasses();
      std::unordered_map<localroute::Id, localroute::Block> blocks;
      blocks[1] = {1, {20.0, 40.0, 120.0, 100.0}, {
                          {100, 0.0, 0.5, localroute::kLeft},
                          {200, 1.0, 0.5, localroute::kRight},
                      }};
      blocks[2] = {2, {180.0, 40.0, 260.0, 100.0}, {
                          {100, 0.0, 0.5, localroute::kLeft},
                      }};
      std::unordered_map<localroute::Id, localroute::Conn> conns;
      conns[1] = {1, 1, 200, 2, 100};
      std::unordered_map<localroute::Id, localroute::Route> routes;
      routes[1] = {localroute::Status::kValid,
                   {{120.0, 70.0}, {180.0, 70.0}},
                   false};

      canvas::core::CanvasModel model;
      auto& b1 = model.EnsureBlock(1, "Conv");
      b1.kind = canvas::core::BlockKind::kPhysicalComponent;
      b1.domain = canvas::core::PhysicalDomain::kElectrical;
      b1.secondary_domain = canvas::core::PhysicalDomain::kMechanical;
      b1.physical_signal_pins[200] = true;
      auto& b2 = model.EnsureBlock(2, "Load");
      b2.kind = canvas::core::BlockKind::kPhysicalComponent;
      b2.domain = canvas::core::PhysicalDomain::kMechanical;

      auto& sig = model.EnsureSignal(1);
      sig.type = canvas::core::SignalType::kPhysical;
      sig.domain = canvas::core::PhysicalDomain::kElectrical;
      sig.simulation_value_visible = true;
      sig.value_state = canvas::core::PortValueState::kAction;

      canvas::render::RenderSceneSnapshot scene;
      scene.blocks = &blocks;
      scene.conns = &conns;
      scene.routes = &routes;
      scene.model = &model;
      scene.physical_domains_color_enabled = true;
      scene.compilation_visual_preview_enabled = true;
      scene.simulation_visual_preview_enabled = true;
      const QImage multi_on = pipeline.RenderToImage(scene, 300, 140, 1.0);
      Require(multi_on.pixelColor(45, 40).blue() >
                  multi_on.pixelColor(45, 40).green(),
              "Left half of multi-domain block must use electrical blue");
      Require(multi_on.pixelColor(100, 40).green() >
                  multi_on.pixelColor(100, 40).red(),
              "Right half of multi-domain block must use mechanical green");

      scene.physical_domains_color_enabled = false;
      const QImage multi_off = pipeline.RenderToImage(scene, 300, 140, 1.0);
      const QColor wire_off = multi_off.pixelColor(150, 70);
      Require(wire_off.red() < 40 && wire_off.green() < 40 &&
                  wire_off.blue() < 40 && multi_on != multi_off,
              "Disabled physical domain overlay must fall back to black wires");
    }

    // 10) Phase A: BlockSymbolPainter renders distinct crisp vector symbols
    // for Scope, UnitDelay, PhysicalComponent, and Obstacle, plus 2x HiDPI icons.
    {
      auto render_symbol = [&](canvas::core::BlockKind kind,
                               canvas::core::PhysicalDomain d1,
                               canvas::core::PhysicalDomain d2) {
        QImage img(160, 100, QImage::Format_ARGB32_Premultiplied);
        img.fill(Qt::white);
        QPainter p(&img);
        p.setRenderHint(QPainter::Antialiasing, true);
        canvas::core::CanvasBlockState blk;
        blk.kind = kind;
        blk.domain = d1;
        blk.secondary_domain = d2;
        canvas::core::ThemeConfig theme;
        canvas::render::DrawBlockVectorSymbol(
            p, blk, QRectF(10.0, 10.0, 140.0, 80.0), QColor(20, 24, 30),
            QFont(QStringLiteral("Segoe UI"), 10), false, theme);
        return img;
      };
      const QImage scope_img =
          render_symbol(canvas::core::BlockKind::kScope,
                        canvas::core::PhysicalDomain::kNone,
                        canvas::core::PhysicalDomain::kNone);
      const QImage delay_img =
          render_symbol(canvas::core::BlockKind::kUnitDelay,
                        canvas::core::PhysicalDomain::kNone,
                        canvas::core::PhysicalDomain::kNone);
      const QImage phys_img =
          render_symbol(canvas::core::BlockKind::kPhysicalComponent,
                        canvas::core::PhysicalDomain::kElectrical,
                        canvas::core::PhysicalDomain::kMechanical);
      const QImage obs_img =
          render_symbol(canvas::core::BlockKind::kObstacle,
                        canvas::core::PhysicalDomain::kNone,
                        canvas::core::PhysicalDomain::kNone);
      Require(scope_img.pixelColor(80, 50) != QColor(Qt::white),
              "Scope symbol center must draw dark CRT bezel");
      Require(scope_img != delay_img && delay_img != phys_img &&
                  phys_img != obs_img,
              "BlockSymbolPainter must produce distinct symbols per block kind");

      const auto& reg = canvas::core::BlockRegistry::Default();
      const auto* scope_desc = reg.FindByTypeId(std::string("builtin.sinks.scope"));
      Require(scope_desc != nullptr, "BlockRegistry must contain Scope");
      const QImage icon =
          canvas::render::RenderBlockDescriptorIconImage(*scope_desc, 28, 22, 2.0);
      Require(icon.width() == 56 && icon.height() == 44,
              "HiDPI icon image must match 2x physical dimensions");

      constexpr const char* kVectorIds[] = {
          "builtin.sources.step",
          "builtin.sources.pulse",
          "builtin.physical.resistor",
          "builtin.electrical.inductor",
          "builtin.electrical.diode",
          "builtin.electrical.current_sensor",
          "builtin.electrical.capacitor",
          "builtin.electrical.load_resistor",
          "builtin.electrical.voltage_sensor",
          "builtin.electrical.controlled_voltage_source",
          "builtin.electrical.igbt_switch",
          "builtin.electrical.ground",
          "builtin.electrical.dc_voltage_source",
          "builtin.electrical.transformer",
          "builtin.electrical.three_phase_source",
          "builtin.electrical.three_phase_load",
      };
      std::vector<QImage> sym_icons;
      for (const char* tid : kVectorIds) {
        const auto* d = reg.FindByTypeId(tid);
        Require(d != nullptr, "Missing electrical/source descriptor for icon test");
        const QImage d_icon =
            canvas::render::RenderBlockDescriptorIconImage(*d, 52, 34, 2.0);
        Require(d_icon.width() == 104 && d_icon.height() == 68,
                "Descriptor icon dimensions mismatch");
        bool has_ink = false;
        for (int y = 16; y < 52 && !has_ink; ++y) {
          for (int x = 26; x < 78; ++x) {
            if (d_icon.pixelColor(x, y) != QColor(255, 255, 255)) {
              has_ink = true;
              break;
            }
          }
        }
        Require(has_ink, "Electrical/source icon interior must draw vector symbol");
        sym_icons.push_back(d_icon);
      }
      for (std::size_t i = 0; i < sym_icons.size(); ++i) {
        for (std::size_t j = i + 1; j < sym_icons.size(); ++j) {
          Require(sym_icons[i] != sym_icons[j],
                  "All 16 electrical/source icons must be pairwise distinct");
        }
      }

      // WYSIWYG icon pin verification at 56x36 @ 2.0 (112x72 physical px):
      // control ports draw '>' chevrons (not blue dots) and physical conserving
      // ports draw hollow squares.
      const auto* step_desc = reg.FindByTypeId("builtin.sources.step");
      const auto* ind_desc = reg.FindByTypeId("builtin.electrical.inductor");
      const auto* igbt_desc = reg.FindByTypeId("builtin.electrical.igbt_switch");
      Require(step_desc && ind_desc && igbt_desc,
              "Missing descriptors for WYSIWYG icon verification");
      const QImage step_icon =
          canvas::render::RenderBlockDescriptorIconImage(*step_desc, 56, 36, 2.0);
      const QImage ind_icon =
          canvas::render::RenderBlockDescriptorIconImage(*ind_desc, 56, 36, 2.0);
      const QImage igbt_icon =
          canvas::render::RenderBlockDescriptorIconImage(*igbt_desc, 56, 36, 2.0);
      Require(step_icon.width() == 112 && step_icon.height() == 72,
              "Library 56x36 @2x icon physical dimensions mismatch");
      // Right edge of 56x36 body is at logical x = 56 - 9 = 47 (physical 94), mid y = 36.
      // Step right control chevron extends outward into [95..102] without solid blue dot fill.
      bool step_right_chev_ink = false;
      for (int x = 95; x <= 101; ++x) {
        for (int y = 31; y <= 41; ++y) {
          const QColor c = step_icon.pixelColor(x, y);
          if (c.alpha() > 40) {
            step_right_chev_ink = true;
            Require(c.blue() < 120 || c.red() > 10,
                    "Control icon port must use dark '>' chevron, not blue circle");
          }
        }
      }
      Require(step_right_chev_ink, "Step icon must draw right control '>' chevron");

      // Inductor left conserving pin at physical (18, 36): white hollow center + colored frame.
      const QColor ind_pin_center = ind_icon.pixelColor(18, 36);
      Require(ind_pin_center.red() > 235 && ind_pin_center.green() > 235 &&
                  ind_pin_center.blue() > 235,
              "Electrical inductor icon left port center must be hollow white");
      bool ind_pin_frame = false;
      for (int dy = -5; dy <= 5; ++dy) {
        const QColor c = ind_icon.pixelColor(15, 36 + dy);
        if (c.alpha() > 80 && c.blue() > c.red() + 40) {
          ind_pin_frame = true;
          break;
        }
      }
      Require(ind_pin_frame,
              "Electrical inductor icon left port must draw colored square frame");

      // IGBT has left control '>' chevron (x in [12..17]) and top/bottom hollow squares.
      bool igbt_left_chev = false;
      for (int x = 12; x <= 17; ++x) {
        if (igbt_icon.pixelColor(x, 31).alpha() > 40 ||
            igbt_icon.pixelColor(x, 41).alpha() > 40) {
          igbt_left_chev = true;
        }
      }
      Require(igbt_left_chev,
              "IGBT icon must draw left control '>' gate chevron");
      const QColor igbt_top_pin_center = igbt_icon.pixelColor(56, 10);
      Require(igbt_top_pin_center.red() > 235 && igbt_top_pin_center.green() > 235 &&
                  igbt_top_pin_center.blue() > 235,
              "IGBT icon top conserving port must be hollow white square");

      // Non-rectangular icon port anchoring + Bus vs Mux visual distinction at 56x36 @2x:
      const auto* sum_desc = reg.FindByTypeId("builtin.math.sum_circle");
      const auto* mux_desc = reg.FindByTypeId("builtin.routing.mux");
      const auto* demux_desc = reg.FindByTypeId("builtin.routing.demux");
      const auto* bcre_desc = reg.FindByTypeId("builtin.routing.bus_creator");
      const auto* bsel_desc = reg.FindByTypeId("builtin.routing.bus_selector");
      Require(sum_desc && mux_desc && demux_desc && bcre_desc && bsel_desc,
              "Missing Sum/Mux/Demux/Bus descriptors");
      const QImage sum_icon =
          canvas::render::RenderBlockDescriptorIconImage(*sum_desc, 56, 36, 2.0);
      const QImage mux_icon =
          canvas::render::RenderBlockDescriptorIconImage(*mux_desc, 56, 36, 2.0);
      const QImage demux_icon =
          canvas::render::RenderBlockDescriptorIconImage(*demux_desc, 56, 36, 2.0);
      const QImage bcre_icon =
          canvas::render::RenderBlockDescriptorIconImage(*bcre_desc, 56, 36, 2.0);
      const QImage bsel_icon =
          canvas::render::RenderBlockDescriptorIconImage(*bsel_desc, 56, 36, 2.0);
      Require(mux_icon != bcre_icon && demux_icon != bsel_icon,
              "Mux/Demux and Bus Creator/Selector icons must be visually distinct");

      // Mux/Demux left chevron must sit next to central bar, NOT at outer r.left() (x=18).
      bool mux_outer_gap_clean = true;
      for (int y = 12; y < 60; ++y) {
        if (mux_icon.pixelColor(18, y).alpha() > 20) {
          mux_outer_gap_clean = false;
          break;
        }
      }
      Require(mux_outer_gap_clean,
              "Mux icon left '>' chevron must anchor on narrow bar edge, not outer box");

      // Bus Creator bar interior has light-blue fill + blue accent (#0072bd).
      const QColor bus_mid = bcre_icon.pixelColor(56, 36);
      Require(bus_mid.alpha() > 200 && bus_mid.blue() > bus_mid.red() + 40,
              "Bus Creator icon center must draw #0072bd vertical spine");

      // Sum Circle top-left pin must project onto circle arc (no outer-box gap at x=30).
      bool sum_outer_left_clean = true;
      for (int y = 14; y < 32; ++y) {
        if (sum_icon.pixelColor(22, y).alpha() > 20) {
          sum_outer_left_clean = false;
          break;
        }
      }
      Require(sum_outer_left_clean,
              "Sum Circle icon '>' chevron must hug inscribed circle, not outer box");

      // Gain Triangle icon (48x44 default) must preserve aspect ratio instead of stretching across r (38x26).
      const auto* gain_desc = reg.FindByTypeId("builtin.math.gain");
      Require(gain_desc != nullptr, "Missing Gain descriptor");
      const QImage gain_icon =
          canvas::render::RenderBlockDescriptorIconImage(*gain_desc, 56, 36, 2.0);
      Require(gain_icon.width() == 112 && gain_icon.height() == 72,
              "Gain icon physical dimensions mismatch");
      bool gain_outer_left_clean = true;
      for (int x = 18; x <= 24; ++x) {
        if (gain_icon.pixelColor(x, 14).alpha() > 0) {
          gain_outer_left_clean = false;
          break;
        }
      }
      Require(gain_outer_left_clean,
              "Gain icon triangle must center proportionally without stretching to outer left box");
      bool gain_left_edge_ink = false;
      for (int x = 26; x <= 30; ++x) {
        if (gain_icon.pixelColor(x, 14).alpha() > 80) {
          gain_left_edge_ink = true;
          break;
        }
      }
      Require(gain_left_edge_ink,
              "Gain icon proportional left base must draw visible border ink");
      bool gain_apex_ink = false;
      for (int x = 82; x <= 87; ++x) {
        if (gain_icon.pixelColor(x, 36).alpha() > 80) {
          gain_apex_ink = true;
          break;
        }
      }
      Require(gain_apex_ink,
              "Gain icon proportional apex must appear near x~84");
      bool gain_outer_right_clean = true;
      for (int x = 90; x <= 95; ++x) {
        if (gain_icon.pixelColor(x, 14).alpha() > 0 ||
            gain_icon.pixelColor(x, 58).alpha() > 0) {
          gain_outer_right_clean = false;
          break;
        }
      }
      Require(gain_outer_right_clean,
              "Gain icon must leave outer right corners clean");
    }

    // 11) Default non-preview physical rendering contract:
    // - Physical conserving ports draw hollow square only when unconnected;
    // - Physical wires suppress solid arrows even with preview disabled;
    // - Equipotential T-junction draws a solder dot while distinct-net crossing does not.
    {
      canvas::render::RenderPipeline pipeline;
      pipeline.AddDefaultPasses();
      std::unordered_map<localroute::Id, localroute::Block> blocks;
      blocks[1] = {1,
                   {20.0, 40.0, 80.0, 100.0},
                   {{100, 0.0, 0.5, localroute::kLeft},
                    {200, 1.0, 0.5, localroute::kRight},
                    {300, 0.5, 0.0, localroute::kUp}}};
      blocks[2] = {2,
                   {180.0, 40.0, 240.0, 100.0},
                   {{100, 0.0, 0.5, localroute::kLeft},
                    {200, 1.0, 0.5, localroute::kRight}}};
      blocks[3] = {
          3, {120.0, 160.0, 180.0, 220.0}, {{300, 0.5, 0.0, localroute::kUp}}};
      blocks[4] = {
          4, {20.0, 110.0, 80.0, 150.0}, {{200, 1.0, 0.5, localroute::kRight}}};
      blocks[5] = {
          5, {220.0, 110.0, 280.0, 150.0}, {{100, 0.0, 0.5, localroute::kLeft}}};

      std::unordered_map<localroute::Id, localroute::Conn> conns;
      conns[1] = {1, 1, 200, 2, 100};
      conns[2] = {2, 1, 200, 3, 300};
      conns[3] = {3, 4, 200, 5, 100};

      std::unordered_map<localroute::Id, localroute::Route> routes;
      routes[1] = {localroute::Status::kValid, {{80.0, 70.0}, {180.0, 70.0}}};
      routes[2] = {localroute::Status::kValid,
                   {{80.0, 70.0}, {150.0, 70.0}, {150.0, 160.0}}};
      routes[3] = {localroute::Status::kValid, {{80.0, 130.0}, {220.0, 130.0}}};

      canvas::core::CanvasModel model;
      for (localroute::Id pid : {1, 2, 3}) {
        auto& b = model.EnsureBlock(pid, "Elec");
        b.kind = canvas::core::BlockKind::kPhysicalComponent;
        b.domain = canvas::core::PhysicalDomain::kElectrical;
      }
      model.EnsureBlock(1, "Elec").physical_signal_pins[100] = true;
      model.EnsureBlock(4, "CtrlSrc");
      model.EnsureBlock(5, "CtrlDst");

      auto& s1 = model.EnsureSignal(1);
      s1.type = canvas::core::SignalType::kPhysical;
      s1.domain = canvas::core::PhysicalDomain::kElectrical;
      auto& s2 = model.EnsureSignal(2);
      s2.type = canvas::core::SignalType::kPhysical;
      s2.domain = canvas::core::PhysicalDomain::kElectrical;
      model.EnsureSignal(3).type = canvas::core::SignalType::kScalar;

      canvas::render::RenderSceneSnapshot scene;
      scene.blocks = &blocks;
      scene.conns = &conns;
      scene.routes = &routes;
      scene.model = &model;
      scene.physical_domains_color_enabled = true;
      scene.compilation_visual_preview_enabled = false;
      scene.simulation_visual_preview_enabled = false;

      const QImage img = pipeline.RenderToImage(scene, 320, 250, 1.0);
      auto is_white = [](const QColor& c) {
        return c.red() > 245 && c.green() > 245 && c.blue() > 245;
      };
      // 11a) Physical wire ending at (180, 70) must NOT draw an arrowhead.
      bool phys_arrow_ink = false;
      for (int x = 172; x <= 178; ++x) {
        if (!is_white(img.pixelColor(x, 68)) || !is_white(img.pixelColor(x, 72))) {
          phys_arrow_ink = true;
        }
      }
      Require(!phys_arrow_ink,
              "Physical wire must suppress solid arrowhead when preview is off");

      // 11b) Control wire ending at (220, 130) MUST draw an arrowhead.
      bool ctrl_arrow_ink = false;
      for (int x = 212; x <= 218; ++x) {
        if (!is_white(img.pixelColor(x, 128)) ||
            !is_white(img.pixelColor(x, 132))) {
          ctrl_arrow_ink = true;
        }
      }
      Require(ctrl_arrow_ink,
              "Control wire must draw arrowhead when preview is off");

      // 11c) Unconnected conserving right pin at (240, 70) draws square;
      // connected conserving right pin at (80, 70) skips square.
      bool unconn_sq_ink = false;
      for (int x = 241; x <= 243; ++x) {
        if (!is_white(img.pixelColor(x, 68)) && !is_white(img.pixelColor(x, 72))) {
          unconn_sq_ink = true;
        }
      }
      Require(unconn_sq_ink,
              "Unconnected physical conserving pin must draw hollow square");
      bool conn_sq_ink = false;
      auto is_square_ink = [](const QColor& c) {
        return (c.blue() > c.red() + 40) || c.red() < 180;
      };
      for (int x = 82; x <= 83; ++x) {
        if (is_square_ink(img.pixelColor(x, 68)) ||
            is_square_ink(img.pixelColor(x, 72))) {
          conn_sq_ink = true;
        }
      }
      Require(!conn_sq_ink,
              "Connected physical conserving pin must not draw residual square");

      // 11d) Equipotential T-junction at (150, 70) draws a solder dot,
      // whereas distinct-net crossing at (150, 130) does not.
      auto has_solder_diag = [&](int cx, int cy) {
        return !is_white(img.pixelColor(cx + 2, cy + 1)) &&
               !is_white(img.pixelColor(cx - 2, cy - 1)) &&
               !is_white(img.pixelColor(cx + 1, cy + 2));
      };
      Require(has_solder_diag(150, 70),
              "Physical equipotential T-junction must draw solder dot");
      Require(!has_solder_diag(150, 130),
              "Distinct-net wire crossing must not draw solder dot");
    }

    // 12) Phase S0: Electrical / Power Grid 2x icon rendering & Busbar H/V + kV tint.
    {
      const auto& reg = canvas::core::BlockRegistry::Default();
      constexpr const char* kPowerIds[7] = {
          "builtin.power.busbar",
          "builtin.power.sync_generator",
          "builtin.power.load",
          "builtin.power.transmission_line",
          "builtin.power.two_winding_xfmr",
          "builtin.power.circuit_breaker",
          "builtin.power.three_phase_fault",
      };
      std::vector<QImage> pgrid_icons;
      for (const char* tid : kPowerIds) {
        const auto* d = reg.FindByTypeId(tid);
        Require(d != nullptr, "Missing Power Grid descriptor in visual test");
        const QImage icon =
            canvas::render::RenderBlockDescriptorIconImage(*d, 56, 36, 2.0);
        Require(icon.width() == 112 && icon.height() == 72,
                "Power Grid 2x icon must render at 112x72");
        int non_empty_pixels = 0;
        for (int y = 0; y < icon.height(); ++y) {
          for (int x = 0; x < icon.width(); ++x) {
            if (icon.pixelColor(x, y).alpha() > 20) {
              ++non_empty_pixels;
            }
          }
        }
        Require(non_empty_pixels >= 25,
                "Power Grid 2x icon must contain visible non-empty vector pixels");
        pgrid_icons.push_back(icon);
      }
      for (std::size_t i = 0; i < pgrid_icons.size(); ++i) {
        for (std::size_t j = i + 1; j < pgrid_icons.size(); ++j) {
          Require(pgrid_icons[i] != pgrid_icons[j],
                  "All 7 Power Grid 2x icons must be mutually distinct");
        }
      }

      canvas::render::RenderPipeline pipeline;
      pipeline.AddDefaultPasses();
      std::unordered_map<localroute::Id, localroute::Block> blocks;
      blocks[1] = {1, {20.0, 50.0, 140.0, 56.0}, {}};
      blocks[2] = {2, {180.0, 20.0, 186.0, 140.0}, {}};
      blocks[3] = {
          3, {20.0, 90.0, 60.0, 130.0}, {{200, 1.0, 0.5, localroute::kRight}}};
      blocks[4] = {
          4, {80.0, 90.0, 128.0, 126.0}, {{300, 0.5, 0.0, localroute::kUp}}};
      blocks[5] = {
          5, {140.0, 90.0, 188.0, 126.0}, {{300, 0.5, 0.0, localroute::kUp}}};
      canvas::core::CanvasModel model;
      auto& bh = model.EnsureBlock(1, "BusH");
      bh.kind = canvas::core::BlockKind::kBusbar;
      bh.shape = canvas::core::BlockShape::kBusbar;
      bh.domain = canvas::core::PhysicalDomain::kElectrical;
      auto& bv = model.EnsureBlock(2, "BusV500");
      bv.kind = canvas::core::BlockKind::kBusbar;
      bv.shape = canvas::core::BlockShape::kBusbar;
      bv.domain = canvas::core::PhysicalDomain::kElectrical;
      bv.quarter_turns = 1;
      bv.voltage_level_kv = 500.0;
      auto& sg = model.EnsureBlock(3, "SG1");
      sg.type_id = "builtin.power.sync_generator";
      sg.kind = canvas::core::BlockKind::kPhysicalComponent;
      sg.shape = canvas::core::BlockShape::kSumCircle;
      sg.domain = canvas::core::PhysicalDomain::kElectrical;
      auto& flt = model.EnsureBlock(4, "Flt1");
      flt.type_id = "builtin.power.three_phase_fault";
      flt.kind = canvas::core::BlockKind::kPhysicalComponent;
      flt.shape = canvas::core::BlockShape::kStandardRect;
      flt.domain = canvas::core::PhysicalDomain::kElectrical;
      auto& flt_red = model.EnsureBlock(5, "FltCustom");
      flt_red.type_id = "builtin.power.three_phase_fault";
      flt_red.kind = canvas::core::BlockKind::kPhysicalComponent;
      flt_red.shape = canvas::core::BlockShape::kStandardRect;
      flt_red.domain = canvas::core::PhysicalDomain::kElectrical;
      flt_red.foreground_color = 0xFFCC2222u;

      canvas::render::RenderSceneSnapshot scene;
      scene.blocks = &blocks;
      scene.model = &model;
      scene.physical_domains_color_enabled = true;
      scene.compilation_visual_preview_enabled = false;
      const QImage img = pipeline.RenderToImage(scene, 240, 180, 1.0);
      const QColor h_mid = img.pixelColor(80, 53);
      Require(h_mid.red() < 40 && h_mid.green() < 45 && h_mid.blue() < 65,
              "Default horizontal busbar must draw deep slate 4.5px bar");
      const QColor v_mid = img.pixelColor(183, 80);
      Require(v_mid.red() > 150 && v_mid.green() < 60 && v_mid.blue() < 60,
              "500kV vertical busbar must draw voltage-coded crimson vertical bar");
      auto has_blue_edge = [&](int x) {
        for (int y = 89; y <= 91; ++y) {
          const QColor c = img.pixelColor(x, y);
          if (c.blue() > c.red() + 40) return true;
        }
        return false;
      };
      auto has_red_edge = [&](int x) {
        for (int y = 89; y <= 91; ++y) {
          const QColor c = img.pixelColor(x, y);
          if (c.red() > c.blue() + 60) return true;
        }
        return false;
      };
      Require(has_blue_edge(40) && has_blue_edge(92),
              "SG and Three-Phase Fault canvas outer borders must use electrical blue");
      Require(has_red_edge(152),
              "Custom foreground_color override must trump default physical domain border");

      canvas::core::CanvasBlockState v1 = bv;
      v1.quarter_turns = 1;
      v1.flipped = false;
      canvas::core::CanvasBlockState v3 = bv;
      v3.quarter_turns = 3;
      v3.flipped = true;
      auto render_vbus = [&](const canvas::core::CanvasBlockState& st) {
        QImage qi(40, 140, QImage::Format_ARGB32_Premultiplied);
        qi.fill(Qt::transparent);
        QPainter qp(&qi);
        canvas::render::DrawBusbarShape(qp, QRectF(17.0, 10.0, 6.0, 120.0), &st,
                                        scene.theme, false);
        return qi;
      };
      Require(render_vbus(v1) == render_vbus(v3),
              "Vertical DrawBusbarShape must be consistent across quarter_turns 1/3/flipped");
    }

    // 13) Zoom-responsive selected arrowhead halo, zero wire-halo protrusion,
    //     and continuous black core across arrowhead base.
    {
      // 13a) ComputeSelectedArrowHaloWidthPx monotonic zoom scaling & wire coordination.
      double prev_norm = 0.0;
      double prev_ref = 0.0;
      for (double z : {0.5, 1.0, 2.0, 3.0, 4.0, 8.0, 10.0}) {
        const double norm_w = canvas::render::ComputeSelectedArrowHaloWidthPx(z, false);
        const double ref_w = canvas::render::ComputeSelectedArrowHaloWidthPx(z, true);
        const double wire_side_norm =
            (canvas::render::ComputeSelectedWireHaloWidthPx(z, false) - 1) * 0.5;
        const double wire_side_ref =
            (canvas::render::ComputeSelectedWireHaloWidthPx(z, true) - 1) * 0.5;
        Require(norm_w * 0.5 >= wire_side_norm - 1e-9,
                "Arrow outer halo margin must stay >= normal wire side halo");
        Require(ref_w * 0.5 >= wire_side_ref - 1e-9,
                "Reference arrow outer halo margin must stay >= ref wire side halo");
        Require(ref_w > norm_w + 1e-6,
                "Reference arrow halo must be strictly wider than normal arrow halo");
        if (z > 1.0) {
          Require(norm_w > prev_norm + 1e-6 && ref_w > prev_ref + 1e-6,
                  "Arrow halo width must grow strictly with zoom > 1.0");
        }
        prev_norm = norm_w;
        prev_ref = ref_w;
      }

      // 13b) Offscreen RenderToImage pixel verification across zoom 1x and 4x,
      //      for horizontal (R), horizontal (L), and vertical (D) selected wires.
      canvas::render::RenderPipeline pipeline;
      pipeline.AddDefaultPasses();
      std::unordered_map<localroute::Id, localroute::Block> blocks;
      std::unordered_map<localroute::Id, localroute::Conn> conns;
      conns[1] = {1, 1, 200, 2, 100};
      conns[2] = {2, 3, 200, 4, 100};
      conns[3] = {3, 5, 200, 6, 100};
      std::unordered_map<localroute::Id, localroute::Route> routes;
      routes[1] = {localroute::Status::kValid, {{20.0, 50.0}, {100.0, 50.0}}};
      routes[2] = {localroute::Status::kValid, {{140.0, 90.0}, {60.0, 90.0}}};
      routes[3] = {localroute::Status::kValid, {{160.0, 20.0}, {160.0, 100.0}}};

      canvas::core::CanvasModel model;
      model.EnsureSignal(1);
      model.EnsureSignal(2);
      model.EnsureSignal(3);
      canvas::core::SelectionModel sel;
      sel.SetSelectedConns({1, 2, 3});

      canvas::render::RenderSceneSnapshot scene;
      scene.blocks = &blocks;
      scene.conns = &conns;
      scene.routes = &routes;
      scene.model = &model;
      scene.selection = &sel;
      scene.theme.canvas_background = 0xFFFFFFFF;

      auto is_blue = [](const QColor& c) {
        return c.blue() > c.red() + 50 && c.blue() > 140;
      };
      auto is_dark = [](const QColor& c) {
        return c.red() < 60 && c.green() < 60 && c.blue() < 60;
      };
      auto col_blue_count = [&](const QImage& img, int x, int cy, int scan) {
        int cnt = 0;
        for (int dy = -scan; dy <= scan; ++dy) {
          const int y = std::clamp(cy + dy, 0, img.height() - 1);
          if (is_blue(img.pixelColor(x, y))) ++cnt;
        }
        return cnt;
      };
      auto row_blue_count = [&](const QImage& img, int cx, int y, int scan) {
        int cnt = 0;
        for (int dx = -scan; dx <= scan; ++dx) {
          const int x = std::clamp(cx + dx, 0, img.width() - 1);
          if (is_blue(img.pixelColor(x, y))) ++cnt;
        }
        return cnt;
      };

      scene.camera.SetZoom(1.0);
      const QImage img_1x = pipeline.RenderToImage(scene, 200, 140, 1.0);
      scene.camera.SetZoom(4.0);
      const QImage img_4x = pipeline.RenderToImage(scene, 800, 560, 1.0);

      // Wrap thickness on one side of arrow mid-body grows significantly from 1x to 4x.
      auto one_side_arrow_wrap = [&](const QImage& img, int ax, int cy, int scan) {
        int above = 0;
        for (int dy = 1; dy <= scan; ++dy) {
          if (is_blue(img.pixelColor(ax, cy - dy))) ++above;
        }
        return above;
      };
      const int wrap_1x = one_side_arrow_wrap(img_1x, 96, 50, 16);
      const int wrap_4x = one_side_arrow_wrap(img_4x, 384, 200, 32);
      Require(wrap_1x >= 2 && wrap_4x >= 4 && wrap_4x > wrap_1x,
              "Selected arrow outer blue wrap must scale up visibly with zoom (4x > 1x)");

      // Wire halo must NOT protrude as a flat bar past any arrow tip (R, L, D).
      // Right-pointing tip at (400, 200) @ 4x: wire halo at x=402..406 outside the
      // mitered tip must taper strictly and have zero flat 7px bar.
      const int tip_r_0 = col_blue_count(img_4x, 400, 200, 24);
      const int tip_r_3 = col_blue_count(img_4x, 403, 200, 24);
      const int tip_r_12 = col_blue_count(img_4x, 412, 200, 24);
      Require(tip_r_0 > tip_r_3 && tip_r_12 == 0,
              "Right-pointing arrow tip halo must taper cleanly without flat wire protrusion");

      // Left-pointing tip at (240, 360) @ 4x:
      const int tip_l_0 = col_blue_count(img_4x, 240, 360, 24);
      const int tip_l_3 = col_blue_count(img_4x, 237, 360, 24);
      const int tip_l_12 = col_blue_count(img_4x, 228, 360, 24);
      Require(tip_l_0 > tip_l_3 && tip_l_12 == 0,
              "Left-pointing arrow tip halo must taper cleanly without flat wire protrusion");

      // Down-pointing tip at (640, 400) @ 4x:
      const int tip_d_0 = row_blue_count(img_4x, 640, 400, 24);
      const int tip_d_3 = row_blue_count(img_4x, 640, 403, 24);
      const int tip_d_12 = row_blue_count(img_4x, 640, 412, 24);
      Require(tip_d_0 > tip_d_3 && tip_d_12 == 0,
              "Down-pointing arrow tip halo must taper cleanly without flat wire protrusion");

      // Black core must stay unbroken across the arrow base (bx = 368 @ 4x, y = 200).
      for (int x = 360; x <= 376; ++x) {
        Require(is_dark(img_4x.pixelColor(x, 200)),
                "Black wire core must remain continuous across arrowhead base without blue seam");
      }
    }

    std::cout << "VISUAL_GOLDEN_TESTS_PASS" << std::endl;
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "VISUAL_GOLDEN_TESTS_FAIL: " << e.what() << std::endl;
    return 1;
  }
}
