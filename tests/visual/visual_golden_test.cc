// Offscreen visual golden regression tests for L2 canvas_render output.
// Compares rendered QImage pixels against reference color and geometry checks.
// See docs/guide/15_testing_and_benchmarks.md

#include <QColor>
#include <QFont>
#include <QFontDatabase>
#include <QGuiApplication>
#include <QImage>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include "canvas/core/block_registry.h"
#include "canvas/render/block_symbol_painter.h"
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

void CheckSignalClipping() {
  using canvas::render::ClipSignalSegment;
  using canvas::render::SubsegmentFlatCaps;
  using Axis = canvas::render::VisibleSignalSegment::Axis;
  const localroute::Rect vp{0, 0, 30, 20};
  for (std::uint8_t caps = 0; caps <= 3; ++caps) {
    const auto v = ClipSignalSegment(vp, {30, 12}, {30, -5}, caps);
    Require(v && v->axis == Axis::kVertical &&
                v->start == localroute::Point{30, 0} &&
                v->end == localroute::Point{30, 12} &&
                v->flat_caps == (caps & 2),
            "A reversed boundary segment preserves only its high cap");
    const auto h = ClipSignalSegment(vp, {50, 4}, {5, 4}, caps);
    Require(h && h->axis == Axis::kHorizontal &&
                h->start == localroute::Point{5, 4} &&
                h->end == localroute::Point{30, 4} &&
                h->flat_caps == (caps & 1),
            "Horizontal spans obey the same low/high cap convention");
    const auto diagonal = ClipSignalSegment(vp, {31, 14}, {-2, 3}, caps);
    Require(diagonal && diagonal->axis == Axis::kDiagonal &&
                diagonal->start == localroute::Point{31, 14} &&
                diagonal->end == localroute::Point{-2, 3} &&
                diagonal->flat_caps == caps,
            "Diagonals preserve painter clipping and direction");
    Require(SubsegmentFlatCaps(caps, 0, 10, 0.5e-6, 10) == caps &&
                SubsegmentFlatCaps(caps, 0, 10, 1, 9) == 0 &&
                SubsegmentFlatCaps(caps, 0, 10, 1, 9, true) == 3,
            "Only tunnel cuts force interior flat caps");
  }
  Require(!ClipSignalSegment(vp, {3, 3}, {3, 3}, 0) &&
              !ClipSignalSegment(vp, {3, -2}, {3, 0}, 0) &&
              !ClipSignalSegment(vp, {31, 1}, {31, 9}, 0) &&
              !ClipSignalSegment(vp, {-4, 1}, {-1, 8}, 0),
          "Point contacts, empty spans and outside segments are culled");
}

}  // namespace

int main(int argc, char* argv[]) {
  QGuiApplication app(argc, argv);
  try {
    CheckSignalClipping();
    // 1) ViewportCamera anchor-zoom invariance, FitRect &
    // Reset100KeepingCenter.
    {
      canvas::render::ViewportCamera cam;
      cam.SetViewport(1000.0, 600.0, 1.5);
      const QPointF anchor(320.0, 210.0);
      const QPointF world_before = cam.ScreenToWorld(anchor);
      cam.SetZoomAtAnchor(2.0, anchor);
      const QPointF world_after = cam.ScreenToWorld(anchor);
      Require(
          std::abs(world_before.x() - world_after.x()) < 1e-6 &&
              std::abs(world_before.y() - world_after.y()) < 1e-6,
          "ViewportCamera anchor zoom must preserve world point under cursor");

      cam.FitRect({100.0, 50.0, 500.0, 250.0}, 0.08, 36.0);
      const QPointF screen_center =
          cam.WorldToScreen(localroute::Point{300.0, 150.0});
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
      Require(
          canvas::render::EvaluateTunnelAlpha(100.0, single, 3.0, 10.0) == 0,
          "Tunnel alpha at crossing center must be 0");
      Require(canvas::render::EvaluateTunnelAlpha(97.0, single, 3.0, 10.0) == 0,
              "Tunnel alpha at gap edge must be 0");
      Require(
          canvas::render::EvaluateTunnelAlpha(92.0, single, 3.0, 10.0) == 128,
          "Tunnel alpha halfway up ramp must be ~128");
      Require(
          canvas::render::EvaluateTunnelAlpha(87.0, single, 3.0, 10.0) == 255,
          "Tunnel alpha beyond half_gap+fade_len must be 255");

      for (double fade : {0.0, 1e-12, 1e-7, 3.5, 10.0}) {
        // Reversed line, duplicate, overlapping and clipped gaps.
        const std::vector<double> centers{54, 50, 0, 54, 101, 70};
        const auto split = canvas::render::ComputeTunnelCrossings(
            100.0, 0.0, centers, 3.0, fade);
        if (fade <= 1e-9) {
          Require(split.fade_spans.empty() && split.solid_spans.size() == 3,
                  "Hard cuts must not fade the adjacent solid spans");
        }
        for (int i = 0; i < 400; ++i) {
          const double point = (i + 0.5) / 4;
          int alpha = 0;
          for (const auto& span : split.solid_spans) {
            if (point > span.first && point < span.second) alpha = 255;
          }
          for (const auto& span : split.fade_spans) {
            if (point < span.start || point > span.end) continue;
            const double t = (point - span.start) / (span.end - span.start);
            alpha = static_cast<int>(
                std::lround((1 - t) * span.alpha_start + t * span.alpha_end));
          }
          Require(std::abs(alpha - canvas::render::EvaluateTunnelAlpha(
                                       point, centers, 3.0, fade)) <= 1,
                  "Tunnel decomposition must agree with point sampling");
        }
      }

      const std::vector<double> overlap{100.0, 114.0};
      const auto decomp = canvas::render::ComputeTunnelCrossings(
          50.0, 160.0, overlap, 3.0, 10.0);
      Require(decomp.solid_spans.size() == 2 && !decomp.fade_spans.empty(),
              "Overlapping tunnel crossings must emit 2 outer solid spans and "
              "inner fades");

      const auto near_decomp = canvas::render::ComputeTunnelCrossings(
          0.0, 100.0, {50.0, 56.0 + 1e-12}, 3.0, 5.0);
      for (const auto& s : near_decomp.solid_spans) {
        Require(s.second - s.first > 1e-9,
                "Tunnel solid spans must not emit degenerate slivers");
      }
      for (const auto& f : near_decomp.fade_spans) {
        Require(
            f.end - f.start > 1e-9 && !(f.alpha_start == 0 && f.alpha_end == 0),
            "Tunnel fade spans must not emit zero-alpha or degenerate spans");
      }
      const int mid_alpha =
          canvas::render::EvaluateTunnelAlpha(107.0, overlap, 3.0, 10.0);
      Require(mid_alpha > 0 && mid_alpha < 255,
              "Midpoint between overlapping crossings must stay partial alpha");
    }

    // 10) Phase A: BlockSymbolPainter renders distinct crisp vector symbols
    // for Scope, UnitDelay, PhysicalComponent, and Obstacle, plus 2x HiDPI
    // icons.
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
      const QImage scope_img = render_symbol(
          canvas::core::BlockKind::kScope, canvas::core::PhysicalDomain::kNone,
          canvas::core::PhysicalDomain::kNone);
      const QImage delay_img =
          render_symbol(canvas::core::BlockKind::kUnitDelay,
                        canvas::core::PhysicalDomain::kNone,
                        canvas::core::PhysicalDomain::kNone);
      const QImage phys_img =
          render_symbol(canvas::core::BlockKind::kPhysicalComponent,
                        canvas::core::PhysicalDomain::kElectrical,
                        canvas::core::PhysicalDomain::kMechanical);
      const QImage obs_img = render_symbol(canvas::core::BlockKind::kObstacle,
                                           canvas::core::PhysicalDomain::kNone,
                                           canvas::core::PhysicalDomain::kNone);
      Require(scope_img.pixelColor(80, 50) != QColor(Qt::white),
              "Scope symbol center must draw dark CRT bezel");
      Require(
          scope_img != delay_img && delay_img != phys_img &&
              phys_img != obs_img,
          "BlockSymbolPainter must produce distinct symbols per block kind");

      const auto& reg = canvas::core::BlockRegistry::Default();
      const auto* scope_desc =
          reg.FindByTypeId(std::string("builtin.sinks.scope"));
      Require(scope_desc != nullptr, "BlockRegistry must contain Scope");
      const QImage icon = canvas::render::RenderBlockDescriptorIconImage(
          *scope_desc, 28, 22, 2.0);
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
        Require(d != nullptr,
                "Missing electrical/source descriptor for icon test");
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
        Require(has_ink,
                "Electrical/source icon interior must draw vector symbol");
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
      const auto* igbt_desc =
          reg.FindByTypeId("builtin.electrical.igbt_switch");
      Require(step_desc && ind_desc && igbt_desc,
              "Missing descriptors for WYSIWYG icon verification");
      const QImage step_icon = canvas::render::RenderBlockDescriptorIconImage(
          *step_desc, 56, 36, 2.0);
      const QImage ind_icon = canvas::render::RenderBlockDescriptorIconImage(
          *ind_desc, 56, 36, 2.0);
      const QImage igbt_icon = canvas::render::RenderBlockDescriptorIconImage(
          *igbt_desc, 56, 36, 2.0);
      Require(step_icon.width() == 112 && step_icon.height() == 72,
              "Library 56x36 @2x icon physical dimensions mismatch");
      // Right edge of 56x36 body is at logical x = 56 - 9 = 47 (physical 94),
      // mid y = 36. Step right control chevron extends outward into [95..102]
      // without solid blue dot fill.
      bool step_right_chev_ink = false;
      for (int x = 95; x <= 101; ++x) {
        for (int y = 31; y <= 41; ++y) {
          const QColor c = step_icon.pixelColor(x, y);
          if (c.alpha() > 40) {
            step_right_chev_ink = true;
            Require(
                c.blue() < 120 || c.red() > 10,
                "Control icon port must use dark '>' chevron, not blue circle");
          }
        }
      }
      Require(step_right_chev_ink,
              "Step icon must draw right control '>' chevron");

      // Inductor left conserving pin at physical (18, 36): white hollow center
      // + colored frame.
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
      Require(
          ind_pin_frame,
          "Electrical inductor icon left port must draw colored square frame");

      // IGBT has left control '>' chevron (x in [12..17]) and top/bottom hollow
      // squares.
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
      Require(igbt_top_pin_center.red() > 235 &&
                  igbt_top_pin_center.green() > 235 &&
                  igbt_top_pin_center.blue() > 235,
              "IGBT icon top conserving port must be hollow white square");

      // Non-rectangular icon port anchoring + Bus vs Mux visual distinction at
      // 56x36 @2x:
      const auto* sum_desc = reg.FindByTypeId("builtin.math.sum_circle");
      const auto* mux_desc = reg.FindByTypeId("builtin.routing.mux");
      const auto* demux_desc = reg.FindByTypeId("builtin.routing.demux");
      const auto* bcre_desc = reg.FindByTypeId("builtin.routing.bus_creator");
      const auto* bsel_desc = reg.FindByTypeId("builtin.routing.bus_selector");
      Require(sum_desc && mux_desc && demux_desc && bcre_desc && bsel_desc,
              "Missing Sum/Mux/Demux/Bus descriptors");
      const QImage sum_icon = canvas::render::RenderBlockDescriptorIconImage(
          *sum_desc, 56, 36, 2.0);
      const QImage mux_icon = canvas::render::RenderBlockDescriptorIconImage(
          *mux_desc, 56, 36, 2.0);
      const QImage demux_icon = canvas::render::RenderBlockDescriptorIconImage(
          *demux_desc, 56, 36, 2.0);
      const QImage bcre_icon = canvas::render::RenderBlockDescriptorIconImage(
          *bcre_desc, 56, 36, 2.0);
      const QImage bsel_icon = canvas::render::RenderBlockDescriptorIconImage(
          *bsel_desc, 56, 36, 2.0);
      Require(
          mux_icon != bcre_icon && demux_icon != bsel_icon,
          "Mux/Demux and Bus Creator/Selector icons must be visually distinct");

      // Mux/Demux left chevron must sit next to central bar, NOT at outer
      // r.left() (x=18).
      bool mux_outer_gap_clean = true;
      for (int y = 12; y < 60; ++y) {
        if (mux_icon.pixelColor(18, y).alpha() > 20) {
          mux_outer_gap_clean = false;
          break;
        }
      }
      Require(mux_outer_gap_clean,
              "Mux icon left '>' chevron must anchor on narrow bar edge, not "
              "outer box");

      // Bus Creator bar interior has light-blue fill + blue accent (#0072bd).
      const QColor bus_mid = bcre_icon.pixelColor(56, 36);
      Require(bus_mid.alpha() > 200 && bus_mid.blue() > bus_mid.red() + 40,
              "Bus Creator icon center must draw #0072bd vertical spine");

      // Sum Circle top-left pin must project onto circle arc (no outer-box gap
      // at x=30).
      bool sum_outer_left_clean = true;
      for (int y = 14; y < 32; ++y) {
        if (sum_icon.pixelColor(22, y).alpha() > 20) {
          sum_outer_left_clean = false;
          break;
        }
      }
      Require(sum_outer_left_clean,
              "Sum Circle icon '>' chevron must hug inscribed circle, not "
              "outer box");

      // Gain Triangle icon (48x44 default) must preserve aspect ratio instead
      // of stretching across r (38x26).
      const auto* gain_desc = reg.FindByTypeId("builtin.math.gain");
      Require(gain_desc != nullptr, "Missing Gain descriptor");
      const QImage gain_icon = canvas::render::RenderBlockDescriptorIconImage(
          *gain_desc, 56, 36, 2.0);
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
              "Gain icon triangle must center proportionally without "
              "stretching to outer left box");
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

    // 12) Phase S0: Electrical / Power Grid 2x icon rendering & Busbar H/V + kV
    // tint.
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
        Require(
            non_empty_pixels >= 25,
            "Power Grid 2x icon must contain visible non-empty vector pixels");
        pgrid_icons.push_back(icon);
      }
      for (std::size_t i = 0; i < pgrid_icons.size(); ++i) {
        for (std::size_t j = i + 1; j < pgrid_icons.size(); ++j) {
          Require(pgrid_icons[i] != pgrid_icons[j],
                  "All 7 Power Grid 2x icons must be mutually distinct");
        }
      }

    }

    // 13) Zoom-responsive selected arrowhead halo, zero wire-halo protrusion,
    //     and continuous black core across arrowhead base.
    {
      // 13a) ComputeSelectedArrowHaloWidthPx monotonic zoom scaling & round
      // halo pens.
      double prev_norm = 0.0;
      double prev_ref = 0.0;
      for (double z : {0.5, 1.0, 2.0, 3.0, 4.0, 8.0, 10.0}) {
        const double norm_w =
            canvas::render::ComputeSelectedArrowHaloWidthPx(z, false);
        const double ref_w =
            canvas::render::ComputeSelectedArrowHaloWidthPx(z, true);
        const QPen wire_pen = canvas::render::MakeSelectedWireHaloPen(
            QColor(51, 153, 255), z, false);
        const QPen arrow_pen = canvas::render::MakeSelectedArrowHaloPen(
            QColor(51, 153, 255), z, false);
        Require(wire_pen.isCosmetic() && wire_pen.capStyle() == Qt::RoundCap &&
                    wire_pen.joinStyle() == Qt::RoundJoin,
                "Selected wire halo pen must use Qt::RoundCap + Qt::RoundJoin");
        Require(
            arrow_pen.isCosmetic() && arrow_pen.capStyle() == Qt::RoundCap &&
                arrow_pen.joinStyle() == Qt::RoundJoin,
            "Selected arrow halo pen must use Qt::RoundCap + Qt::RoundJoin");
        const double wire_side_norm =
            (canvas::render::ComputeSelectedWireHaloWidthPx(z, false) - 1) *
            0.5;
        const double wire_side_ref =
            (canvas::render::ComputeSelectedWireHaloWidthPx(z, true) - 1) * 0.5;
        Require(norm_w * 0.5 >= wire_side_norm - 1e-9,
                "Arrow outer halo margin must stay >= normal wire side halo");
        Require(ref_w * 0.5 >= wire_side_ref - 1e-9,
                "Reference arrow outer halo margin must stay >= ref wire side "
                "halo");
        Require(ref_w > norm_w + 1e-6,
                "Reference arrow halo must be strictly wider than normal arrow "
                "halo");
        if (z > 1.0) {
          Require(norm_w > prev_norm + 1e-6 && ref_w > prev_ref + 1e-6,
                  "Arrow halo width must grow strictly with zoom > 1.0");
        }
        prev_norm = norm_w;
        prev_ref = ref_w;
      }

    }

    // RenderPipeline ordering, GridBackgroundPass & CallbackRenderPass contract.
    {
      canvas::render::RenderPipeline pipeline;
      std::vector<int> order;
      pipeline.AddPass(std::make_unique<canvas::render::CallbackRenderPass>(
          "Layer3", 3,
          [&](QPainter&, const canvas::render::RenderSceneSnapshot&) {
            order.push_back(3);
          }));
      pipeline.AddPass(std::make_unique<canvas::render::GridBackgroundPass>());
      pipeline.AddPass(std::make_unique<canvas::render::CallbackRenderPass>(
          "Layer1", 1,
          [&](QPainter&, const canvas::render::RenderSceneSnapshot&) {
            order.push_back(1);
          }));
      Require(pipeline.PassCount() == 3,
              "RenderPipeline must retain all registered passes");
      QImage img(64, 48, QImage::Format_ARGB32_Premultiplied);
      img.fill(Qt::transparent);
      canvas::render::RenderSceneSnapshot scene;
      scene.camera.SetViewport(64.0, 48.0, 1.0);
      scene.canvas_background = 0xFF112233;
      QPainter painter(&img);
      pipeline.RenderFrame(painter, scene);
      painter.end();
      Require(order.size() == 2 && order[0] == 1 && order[1] == 3,
              "RenderPipeline must execute passes in ascending LayerIndex order");
      const QColor px = img.pixelColor(10, 10);
      Require(px.red() == 0x11 && px.green() == 0x22 && px.blue() == 0x33,
              "GridBackgroundPass must fill viewport with canvas_background");
    }

    // 14) Selection 3px baseline, odd symmetric trace halo scaling, and
    //     default subsystem vertical gradient brush contract.
    {
      Require(
          std::abs(canvas::render::ComputeBlockSelectionOutlineWidthPx(1.0) -
                   3.0) < 1e-6 &&
              std::abs(
                  canvas::render::ComputeBlockSelectionOutlineWidthPx(4.0) -
                  4.5) < 1e-6 &&
              std::abs(
                  canvas::render::ComputeBlockSelectionOutlineWidthPx(10.0) -
                  7.5) < 1e-6,
          "Block selection outline width must scale 3.0px@1x -> 4.5px@4x -> "
          "7.5px@10x");
      for (double z : {0.5, 1.0, 2.5, 3.0, 5.5, 6.0, 10.0}) {
        const int base_w =
            canvas::render::ComputeTraceWireHaloWidthPx(z, false);
        const int act_w = canvas::render::ComputeTraceWireHaloWidthPx(z, true);
        Require((base_w % 2) == 1 && (act_w % 2) == 1 && act_w == base_w + 2,
                "Trace wire halo width must be strictly odd and active +2px");
      }
      Require(
          canvas::render::ComputeTraceWireHaloWidthPx(1.0, false) == 5 &&
              canvas::render::ComputeTraceWireHaloWidthPx(3.0, false) == 7 &&
              canvas::render::ComputeTraceWireHaloWidthPx(6.0, false) == 9,
          "Trace wire halo width buckets must be 5/7/9");
      QImage sub_img(64, 64, QImage::Format_ARGB32_Premultiplied);
      sub_img.fill(Qt::transparent);
      QPainter sp(&sub_img);
      const QRectF r(0.0, 0.0, 64.0, 64.0);
      sp.fillRect(r, canvas::render::MakeSubsystemFillBrush(r));
      sp.end();
      const QColor top_c = sub_img.pixelColor(32, 0);
      const QColor bot_c = sub_img.pixelColor(32, 63);
      Require(top_c.red() == 255 && top_c.green() == 255 && top_c.blue() == 255,
              "Subsystem gradient top must start at pure white");
      Require(
          bot_c.red() < top_c.red() - 15 && bot_c.blue() < top_c.blue() - 15,
          "Subsystem gradient bottom must shade smoothly darker than top");
    }

    std::cout << "VISUAL_GOLDEN_TESTS_PASS" << std::endl;
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "VISUAL_GOLDEN_TESTS_FAIL: " << e.what() << std::endl;
    return 1;
  }
}
