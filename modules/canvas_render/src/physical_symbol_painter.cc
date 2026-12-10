// Implements multi-domain physical schematic glyphs (electrical, thermal,
// etc.).
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#include <QColor>
#include <QFont>
#include <QPainter>
#include <QPainterPath>
#include <QPen>
#include <QPointF>
#include <QPolygonF>
#include <QRectF>
#include <QString>
#include <QTransform>
#include <algorithm>
#include <cmath>
#include <string>

#include "block_symbol_painter_internal.h"
#include "canvas/render/render_passes.h"

namespace canvas::render::detail {
namespace {

void DrawSineWaveInBox(QPainter& painter, const QRectF& box, const QColor& col,
                       double stroke_w = 1.0) {
  if (box.width() < 6.0 || box.height() < 4.0) return;
  const QTransform& xf = painter.worldTransform();
  const double sym_zoom = std::max(std::hypot(xf.m11(), xf.m12()), 0.05);
  QPainterPath wave;
  const int steps = 16;
  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / steps;
    const double x = box.left() + t * box.width();
    const double y = box.center().y() -
                     std::sin(t * 2.0 * 3.14159265) * (box.height() * 0.42);
    if (i == 0)
      wave.moveTo(x, y);
    else
      wave.lineTo(x, y);
  }
  painter.setPen(MakeCosmeticPen(col, ComputePhysicalWireScreenWidthPx(
                                          sym_zoom, std::min(stroke_w, 1.2))));
  painter.setBrush(Qt::NoBrush);
  painter.drawPath(wave);
}

void DrawPolarityPlus(QPainter& painter, QPointF c, double half,
                      const QColor& col) {
  const QTransform& xf = painter.worldTransform();
  const double sym_zoom = std::max(std::hypot(xf.m11(), xf.m12()), 0.05);
  painter.setPen(
      MakeCosmeticPen(col, ComputePhysicalWireScreenWidthPx(sym_zoom, 1.0)));
  painter.drawLine(QPointF(c.x() - half, c.y()), QPointF(c.x() + half, c.y()));
  painter.drawLine(QPointF(c.x(), c.y() - half), QPointF(c.x(), c.y() + half));
}

void DrawPolarityMinus(QPainter& painter, QPointF c, double half,
                       const QColor& col) {
  const QTransform& xf = painter.worldTransform();
  const double sym_zoom = std::max(std::hypot(xf.m11(), xf.m12()), 0.05);
  painter.setPen(
      MakeCosmeticPen(col, ComputePhysicalWireScreenWidthPx(sym_zoom, 1.0)));
  painter.drawLine(QPointF(c.x() - half, c.y()), QPointF(c.x() + half, c.y()));
}

}  // namespace

// Renders multi-domain schematic symbols (electrical, mechanical, thermal,
// etc.)
// using ResolveDomainColor and zoom-compensated cosmetic strokes.
void DrawPhysicalComponentSymbol(QPainter& painter,
                                 const core::CanvasBlockState& visual,
                                 const QRectF& rect, const QColor& fg,
                                 const QFont& body_font,
                                 const core::ThemeConfig& theme) {
  painter.save();
  painter.setRenderHint(QPainter::Antialiasing, true);
  const double w = rect.width();
  const double h = rect.height();
  const QColor dom_col =
      (visual.foreground_color != 0)
          ? QColor::fromRgba(static_cast<QRgb>(visual.foreground_color))
          : ResolveDomainColor(visual.domain, true, theme, fg);
  const QColor sig_blue(0, 114, 189);
  const QTransform& xf = painter.worldTransform();
  const double sym_zoom = std::max(std::hypot(xf.m11(), xf.m12()), 0.05);
  auto make_phys_pen = [&](const QColor& col, double base_world_px,
                           Qt::PenStyle style = Qt::SolidLine,
                           Qt::PenCapStyle cap = Qt::RoundCap,
                           Qt::PenJoinStyle join = Qt::RoundJoin) {
    return MakeCosmeticPen(
        col, ComputePhysicalWireScreenWidthPx(sym_zoom, base_world_px), style,
        cap, join);
  };
  const QPen dom_pen = make_phys_pen(dom_col, 1.4);
  const std::string& tid = visual.type_id;
  const int quarter_turns = ((visual.quarter_turns % 4) + 4) % 4;
  const bool swapped_axis = (quarter_turns % 2) != 0;
  const bool is_known_elec =
      tid == "builtin.physical.resistor" ||
      tid == "builtin.electrical.load_resistor" ||
      tid == "builtin.electrical.inductor" ||
      tid == "builtin.electrical.diode" ||
      tid == "builtin.electrical.capacitor" ||
      tid == "builtin.electrical.ground" ||
      tid == "builtin.electrical.dc_voltage_source" ||
      tid == "builtin.electrical.controlled_voltage_source" ||
      tid == "builtin.electrical.current_sensor" ||
      tid == "builtin.electrical.voltage_sensor" ||
      tid == "builtin.electrical.igbt_switch" ||
      tid == "builtin.electrical.transformer" ||
      tid == "builtin.electrical.three_phase_source" ||
      tid == "builtin.electrical.three_phase_load" ||
      tid == "builtin.power.sync_generator" || tid == "builtin.power.load" ||
      tid == "builtin.power.transmission_line" ||
      tid == "builtin.power.two_winding_xfmr" ||
      tid == "builtin.power.circuit_breaker" ||
      tid == "builtin.power.three_phase_fault";
  QRectF sym_rect = rect;
  if (is_known_elec && (quarter_turns != 0 || visual.flipped)) {
    const QPointF rc = rect.center();
    const double rw = swapped_axis ? h : w;
    const double rh = swapped_axis ? w : h;
    sym_rect = QRectF(rc.x() - rw * 0.5, rc.y() - rh * 0.5, rw, rh);
    painter.translate(rc);
    if (quarter_turns != 0) {
      painter.rotate(static_cast<double>(quarter_turns) * 90.0);
    }
    if (visual.flipped) {
      painter.scale(-1.0, 1.0);
    }
    painter.translate(-rc);
  }
  auto draw_upright = [&](QPointF center, auto&& fn) {
    if (quarter_turns == 0 && !visual.flipped) {
      fn();
      return;
    }
    painter.save();
    painter.translate(center);
    if (visual.flipped) {
      painter.scale(-1.0, 1.0);
    }
    if (quarter_turns != 0) {
      painter.rotate(-static_cast<double>(quarter_turns) * 90.0);
    }
    painter.translate(-center);
    fn();
    painter.restore();
  };
  const double sw = sym_rect.width();
  const double sh = sym_rect.height();
  auto draw_upright_text = [&](const QRectF& box, int flags,
                               const QString& text, const QFont& base_f) {
    if (quarter_turns == 0 && !visual.flipped) {
      DrawCrispFaceText(painter, box, flags, text, base_f);
      return;
    }
    painter.save();
    painter.translate(box.center());
    if (visual.flipped) {
      painter.scale(-1.0, 1.0);
    }
    if (quarter_turns != 0) {
      painter.rotate(-static_cast<double>(quarter_turns) * 90.0);
    }
    const double uw = swapped_axis ? box.height() : box.width();
    const double uh = swapped_axis ? box.width() : box.height();
    DrawCrispFaceText(painter, QRectF(-uw * 0.5, -uh * 0.5, uw, uh), flags,
                      text, base_f);
    painter.restore();
  };

  if (tid == "builtin.physical.resistor" ||
      tid == "builtin.electrical.load_resistor") {
    const bool vertical = (tid == "builtin.electrical.load_resistor");
    painter.setPen(dom_pen);
    painter.setBrush(Qt::NoBrush);
    if (!vertical) {
      const double cy = sym_rect.center().y();
      const double pad = std::clamp(sw * 0.12, 3.0, 9.0);
      const double x0 = sym_rect.left() + pad;
      const double x1 = sym_rect.right() - pad;
      const double bw = std::max(6.0, (x1 - x0) * 0.56);
      const double bh = std::clamp(sh * 0.34, 5.0, 14.0);
      const double bx = sym_rect.center().x() - bw * 0.5;
      painter.drawLine(QPointF(x0, cy), QPointF(bx, cy));
      painter.drawLine(QPointF(bx + bw, cy), QPointF(x1, cy));
      painter.drawRect(QRectF(bx, cy - bh * 0.5, bw, bh));
    } else {
      const double cx = sym_rect.center().x();
      const double pad = std::clamp(sh * 0.10, 2.5, 8.0);
      const double y0 = sym_rect.top() + pad;
      const double y1 = sym_rect.bottom() - pad;
      const double bh = std::max(6.0, (y1 - y0) * 0.56);
      const double bw = std::clamp(sw * 0.36, 5.0, 14.0);
      const double by = sym_rect.center().y() - bh * 0.5;
      painter.drawLine(QPointF(cx, y0), QPointF(cx, by));
      painter.drawLine(QPointF(cx, by + bh), QPointF(cx, y1));
      painter.drawRect(QRectF(cx - bw * 0.5, by, bw, bh));
    }
    painter.restore();
    return;
  }

  if (tid == "builtin.electrical.inductor") {
    const double cy = sym_rect.center().y() + std::clamp(sh * 0.08, 1.0, 3.0);
    const double pad = std::clamp(sw * 0.10, 3.0, 8.0);
    const double x0 = sym_rect.left() + pad;
    const double x1 = sym_rect.right() - pad;
    const double span = std::max(8.0, x1 - x0);
    const int loops = 4;
    const double coil_w = span * 0.68;
    const double cx0 = sym_rect.center().x() - coil_w * 0.5;
    const double lw = coil_w / loops;
    const double lh = std::clamp(lw * 1.15, 4.0, std::max(4.5, sh * 0.38));
    QPainterPath path;
    path.moveTo(x0, cy);
    path.lineTo(cx0, cy);
    for (int i = 0; i < loops; ++i) {
      const QRectF arc_r(cx0 + i * lw, cy - lh * 0.5, lw, lh);
      path.arcTo(arc_r, 180.0, -180.0);
    }
    path.lineTo(x1, cy);
    painter.setPen(dom_pen);
    painter.setBrush(Qt::NoBrush);
    painter.drawPath(path);
    painter.restore();
    return;
  }

  if (tid == "builtin.electrical.diode") {
    const double cy = sym_rect.center().y();
    const double pad = std::clamp(sw * 0.12, 3.0, 9.0);
    const double x0 = sym_rect.left() + pad;
    const double x1 = sym_rect.right() - pad;
    const double tri_half_w = std::clamp((x1 - x0) * 0.22, 4.0, 10.0);
    const double tri_half_h = std::clamp(sh * 0.24, 4.0, 10.0);
    const double cx = sym_rect.center().x();
    const double base_x = cx - tri_half_w;
    const double tip_x = cx + tri_half_w;
    painter.setPen(dom_pen);
    painter.drawLine(QPointF(x0, cy), QPointF(base_x, cy));
    painter.drawLine(QPointF(tip_x, cy), QPointF(x1, cy));
    painter.setBrush(dom_col);
    painter.drawPolygon(
        QPolygonF({QPointF(base_x, cy - tri_half_h), QPointF(tip_x, cy),
                   QPointF(base_x, cy + tri_half_h)}));
    painter.drawLine(QPointF(tip_x, cy - tri_half_h),
                     QPointF(tip_x, cy + tri_half_h));
    painter.restore();
    return;
  }

  if (tid == "builtin.electrical.capacitor") {
    const double cx = sym_rect.center().x();
    const double cy = sym_rect.center().y();
    const double pad = std::clamp(sh * 0.12, 2.5, 8.0);
    const double gap = std::clamp(sh * 0.14, 3.5, 7.0);
    const double plate_w = std::clamp(sw * 0.48, 8.0, 22.0);
    painter.setPen(dom_pen);
    painter.drawLine(QPointF(cx, sym_rect.top() + pad),
                     QPointF(cx, cy - gap * 0.5));
    painter.drawLine(QPointF(cx, cy + gap * 0.5),
                     QPointF(cx, sym_rect.bottom() - pad));
    QPen plate_pen = make_phys_pen(dom_col, 1.8);
    painter.setPen(plate_pen);
    painter.drawLine(QPointF(cx - plate_w * 0.5, cy - gap * 0.5),
                     QPointF(cx + plate_w * 0.5, cy - gap * 0.5));
    painter.drawLine(QPointF(cx - plate_w * 0.5, cy + gap * 0.5),
                     QPointF(cx + plate_w * 0.5, cy + gap * 0.5));
    painter.restore();
    return;
  }

  if (tid == "builtin.electrical.ground") {
    const double cx = sym_rect.center().x();
    const double pad_t = std::clamp(sh * 0.12, 2.0, 6.0);
    const double y_bar1 = sym_rect.top() + sh * 0.48;
    const double step = std::clamp(sh * 0.15, 2.5, 5.5);
    painter.setPen(dom_pen);
    painter.drawLine(QPointF(cx, sym_rect.top() + pad_t), QPointF(cx, y_bar1));
    const double w1 = std::clamp(sw * 0.56, 8.0, 24.0);
    const double w2 = w1 * 0.62;
    const double w3 = w1 * 0.28;
    painter.drawLine(QPointF(cx - w1 * 0.5, y_bar1),
                     QPointF(cx + w1 * 0.5, y_bar1));
    painter.drawLine(QPointF(cx - w2 * 0.5, y_bar1 + step),
                     QPointF(cx + w2 * 0.5, y_bar1 + step));
    painter.drawLine(QPointF(cx - w3 * 0.5, y_bar1 + step * 2.0),
                     QPointF(cx + w3 * 0.5, y_bar1 + step * 2.0));
    painter.restore();
    return;
  }

  if (tid == "builtin.electrical.dc_voltage_source") {
    const double cx = sym_rect.center().x();
    const double cy = sym_rect.center().y();
    const double rad = std::clamp(std::min(sw, sh) * 0.30, 5.5, 16.0);
    const double pad = std::clamp(sh * 0.08, 2.0, 6.0);
    painter.setPen(dom_pen);
    painter.setBrush(Qt::NoBrush);
    painter.drawLine(QPointF(cx, sym_rect.top() + pad), QPointF(cx, cy - rad));
    painter.drawLine(QPointF(cx, cy + rad),
                     QPointF(cx, sym_rect.bottom() - pad));
    painter.drawEllipse(QPointF(cx, cy), rad, rad);
    const double m_half = std::clamp(rad * 0.28, 1.8, 3.6);
    DrawPolarityPlus(painter, QPointF(cx, cy - rad * 0.42), m_half, dom_col);
    DrawPolarityMinus(painter, QPointF(cx, cy + rad * 0.44), m_half, dom_col);
    painter.restore();
    return;
  }

  if (tid == "builtin.electrical.controlled_voltage_source") {
    const double cx = sym_rect.center().x();
    const double cy = sym_rect.center().y();
    const double d = std::clamp(std::min(sw, sh) * 0.32, 6.0, 17.0);
    const double pad = std::clamp(sh * 0.08, 2.0, 6.0);
    painter.setPen(dom_pen);
    painter.setBrush(Qt::NoBrush);
    painter.drawLine(QPointF(cx, sym_rect.top() + pad), QPointF(cx, cy - d));
    painter.drawLine(QPointF(cx, cy + d), QPointF(cx, sym_rect.bottom() - pad));
    painter.drawPolygon(QPolygonF({QPointF(cx, cy - d), QPointF(cx + d, cy),
                                   QPointF(cx, cy + d), QPointF(cx - d, cy)}));
    painter.setPen(make_phys_pen(sig_blue, 1.2));
    painter.drawLine(QPointF(sym_rect.left() + 2.5, cy), QPointF(cx - d, cy));
    DrawSineWaveInBox(painter,
                      QRectF(cx - d * 0.55, cy - d * 0.32, d * 1.1, d * 0.64),
                      dom_col, 1.0);
    DrawPolarityPlus(
        painter,
        QPointF(cx + d * 0.58, std::max(sym_rect.top() + 5.0, cy - d * 0.65)),
        std::clamp(d * 0.18, 1.5, 2.8), dom_col);
    painter.restore();
    return;
  }

  if (tid == "builtin.electrical.current_sensor") {
    const double cx = sym_rect.center().x();
    const double cy = sym_rect.center().y() - std::clamp(sh * 0.04, 0.0, 2.5);
    const double rad = std::clamp(std::min(sw, sh) * 0.27, 5.5, 14.0);
    const double pad_x = std::clamp(sw * 0.08, 2.5, 6.0);
    painter.setPen(dom_pen);
    painter.setBrush(Qt::NoBrush);
    painter.drawLine(QPointF(sym_rect.left() + pad_x, cy),
                     QPointF(cx - rad, cy));
    painter.drawLine(QPointF(cx + rad, cy),
                     QPointF(sym_rect.right() - pad_x, cy));
    painter.drawEllipse(QPointF(cx, cy), rad, rad);
    painter.setPen(make_phys_pen(sig_blue, 1.2));
    painter.drawLine(QPointF(cx, cy + rad),
                     QPointF(cx, sym_rect.bottom() - 2.5));
    QFont lf = MakeCanvasFont(body_font.family(),
                              std::clamp(rad * 0.85, 6.0, 10.5), QFont::Bold);
    painter.setPen(sig_blue);
    draw_upright_text(QRectF(cx - rad, cy - rad, rad * 2.0, rad * 2.0),
                      Qt::AlignCenter, QStringLiteral("A"), lf);
    if (sw >= 34.0) {
      const double mh = std::clamp(rad * 0.22, 1.5, 2.6);
      DrawPolarityPlus(painter, QPointF(cx - rad - 4.5, cy - 5.5), mh, dom_col);
      DrawPolarityMinus(painter, QPointF(cx + rad + 4.5, cy - 5.5), mh,
                        dom_col);
    }
    painter.restore();
    return;
  }

  if (tid == "builtin.electrical.voltage_sensor") {
    const double cx = sym_rect.center().x() - std::clamp(sw * 0.04, 0.0, 2.5);
    const double cy = sym_rect.center().y();
    const double rad = std::clamp(std::min(sw, sh) * 0.27, 5.5, 14.0);
    const double pad_y = std::clamp(sh * 0.08, 2.5, 6.0);
    painter.setPen(dom_pen);
    painter.setBrush(Qt::NoBrush);
    painter.drawLine(QPointF(cx, sym_rect.top() + pad_y),
                     QPointF(cx, cy - rad));
    painter.drawLine(QPointF(cx, cy + rad),
                     QPointF(cx, sym_rect.bottom() - pad_y));
    painter.drawEllipse(QPointF(cx, cy), rad, rad);
    painter.setPen(make_phys_pen(sig_blue, 1.2));
    painter.drawLine(QPointF(cx + rad, cy),
                     QPointF(sym_rect.right() - 2.5, cy));
    QFont lf = MakeCanvasFont(body_font.family(),
                              std::clamp(rad * 0.85, 6.0, 10.5), QFont::Bold);
    painter.setPen(sig_blue);
    draw_upright_text(QRectF(cx - rad, cy - rad, rad * 2.0, rad * 2.0),
                      Qt::AlignCenter, QStringLiteral("V"), lf);
    if (sh >= 34.0) {
      const double mh = std::clamp(rad * 0.22, 1.5, 2.6);
      DrawPolarityPlus(painter, QPointF(cx - 5.5, cy - rad - 4.5), mh, dom_col);
      DrawPolarityMinus(painter, QPointF(cx - 5.5, cy + rad + 4.5), mh,
                        dom_col);
    }
    painter.restore();
    return;
  }

  if (tid == "builtin.electrical.igbt_switch") {
    const double cx = sym_rect.center().x() + std::clamp(sw * 0.06, 1.0, 4.0);
    const double cy = sym_rect.center().y();
    const double pad_y = std::clamp(sh * 0.10, 2.5, 6.0);
    const double plate_h = std::clamp(sh * 0.44, 8.0, 22.0);
    const double gate_x = cx - std::clamp(sw * 0.16, 4.0, 9.0);
    const double chan_x = gate_x + std::clamp(sw * 0.08, 2.5, 4.5);
    const double term_x = cx + std::clamp(sw * 0.14, 4.0, 8.0);
    painter.setPen(make_phys_pen(sig_blue, 1.2));
    painter.drawLine(QPointF(sym_rect.left() + 2.5, cy), QPointF(gate_x, cy));
    painter.setPen(dom_pen);
    painter.drawLine(QPointF(gate_x, cy - plate_h * 0.38),
                     QPointF(gate_x, cy + plate_h * 0.38));
    painter.drawLine(QPointF(chan_x, cy - plate_h * 0.5),
                     QPointF(chan_x, cy + plate_h * 0.5));
    painter.drawLine(QPointF(term_x, sym_rect.top() + pad_y),
                     QPointF(term_x, cy - plate_h * 0.32));
    painter.drawLine(QPointF(chan_x, cy - plate_h * 0.22),
                     QPointF(term_x, cy - plate_h * 0.32));
    painter.drawLine(QPointF(chan_x, cy + plate_h * 0.22),
                     QPointF(term_x, cy + plate_h * 0.32));
    painter.drawLine(QPointF(term_x, cy + plate_h * 0.32),
                     QPointF(term_x, sym_rect.bottom() - pad_y));
    const double ah = std::clamp(sw * 0.07, 2.0, 4.0);
    painter.setBrush(dom_col);
    painter.drawPolygon(QPolygonF(
        {QPointF(term_x, cy + plate_h * 0.32),
         QPointF(term_x - ah * 1.4, cy + plate_h * 0.32 - ah * 0.9),
         QPointF(term_x - ah * 0.7, cy + plate_h * 0.32 + ah * 0.7)}));
    painter.restore();
    return;
  }

  if (tid == "builtin.electrical.transformer") {
    const double cx = sym_rect.center().x();
    const double pad_x = std::clamp(sw * 0.08, 2.5, 6.0);
    const double pad_y = std::clamp(sh * 0.16, 3.0, 9.0);
    const double y0 = sym_rect.top() + pad_y;
    const double y1 = sym_rect.bottom() - pad_y;
    const double span_y = std::max(8.0, y1 - y0);
    const int loops = 3;
    const double lh = span_y / loops;
    const double lw = std::clamp(sw * 0.16, 4.0, 9.0);
    const double core_gap = std::clamp(sw * 0.06, 2.0, 4.5);
    const double p_x = cx - core_gap - lw * 0.5;
    const double s_x = cx + core_gap + lw * 0.5;
    painter.setPen(dom_pen);
    painter.setBrush(Qt::NoBrush);
    painter.drawLine(QPointF(cx - core_gap * 0.45, y0),
                     QPointF(cx - core_gap * 0.45, y1));
    painter.drawLine(QPointF(cx + core_gap * 0.45, y0),
                     QPointF(cx + core_gap * 0.45, y1));
    QPainterPath pri;
    pri.moveTo(sym_rect.left() + pad_x, y0);
    pri.lineTo(p_x, y0);
    for (int i = 0; i < loops; ++i) {
      pri.arcTo(QRectF(p_x - lw * 0.5, y0 + i * lh, lw, lh), 90.0, -180.0);
    }
    pri.lineTo(sym_rect.left() + pad_x, y1);
    painter.drawPath(pri);

    QPainterPath sec;
    sec.moveTo(sym_rect.right() - pad_x, y0);
    sec.lineTo(s_x, y0);
    for (int i = 0; i < loops; ++i) {
      sec.arcTo(QRectF(s_x - lw * 0.5, y0 + i * lh, lw, lh), 90.0, 180.0);
    }
    sec.lineTo(sym_rect.right() - pad_x, y1);
    painter.drawPath(sec);
    painter.restore();
    return;
  }

  if (tid == "builtin.electrical.three_phase_source" ||
      tid == "builtin.electrical.three_phase_load") {
    const bool is_src = (tid == "builtin.electrical.three_phase_source");
    const double pad_x = std::clamp(sw * 0.08, 2.5, 6.0);
    const double rad = std::clamp(std::min(sw, sh) * 0.22, 5.0, 14.0);
    const double sym_cx = is_src ? sym_rect.left() + pad_x + rad + 2.0
                                 : sym_rect.right() - pad_x - rad - 2.0;
    const double cy = sym_rect.center().y();
    painter.setPen(dom_pen);
    painter.setBrush(Qt::NoBrush);
    if (is_src) {
      painter.drawEllipse(QPointF(sym_cx, cy), rad, rad);
    } else {
      painter.drawRect(QRectF(sym_cx - rad, cy - rad, rad * 2.0, rad * 2.0));
    }
    QFont pf = MakeCanvasFont(body_font.family(),
                              std::clamp(rad * 0.72, 5.5, 9.0), QFont::Bold);
    draw_upright_text(QRectF(sym_cx - rad, cy - rad, rad * 2.0, rad * 2.0),
                      Qt::AlignCenter, QStringLiteral("3~"), pf);

    const char* labels[3] = {"A", "B", "C"};
    for (int i = 0; i < 3; ++i) {
      const double py = sym_rect.top() + (2.0 * i + 1.0) / 6.0 * sh;
      painter.setPen(dom_pen);
      if (is_src) {
        painter.drawLine(QPointF(sym_cx + rad, py),
                         QPointF(sym_rect.right() - pad_x, py));
        if (sw >= 40.0) {
          painter.setPen(fg);
          draw_upright_text(
              QRectF(sym_rect.right() - pad_x - 14.0, py - 7.0, 12.0, 14.0),
              Qt::AlignCenter, QString::fromLatin1(labels[i]), body_font);
        }
      } else {
        painter.drawLine(QPointF(sym_rect.left() + pad_x, py),
                         QPointF(sym_cx - rad, py));
        if (sw >= 40.0) {
          painter.setPen(fg);
          draw_upright_text(
              QRectF(sym_rect.left() + pad_x + 2.0, py - 7.0, 12.0, 14.0),
              Qt::AlignCenter, QString::fromLatin1(labels[i]), body_font);
        }
      }
    }
    painter.restore();
    return;
  }

  if (tid == "builtin.power.sync_generator") {
    const double rad = std::min(sw, sh) * 0.5;
    const QPointF cc = sym_rect.center();
    draw_upright(cc, [&]() {
      const double gh = std::clamp(rad * 0.44, 4.2, 8.8);
      const double gw = gh * 0.62;
      const double gap = std::max(1.4, gh * 0.26);
      const double total_w = 2.0 * gw + gap;
      const double sx0 = cc.x() - total_w * 0.5;
      const double sx1 = sx0 + gw;
      const double gx0 = sx1 + gap;
      const double gx1 = gx0 + gw;
      const double y0 = cc.y() - rad * 0.24 - gh * 0.5;
      const double y1 = y0 + gh;
      const double ym = (y0 + y1) * 0.5;
      const double r_c = gh * 0.16;
      QPainterPath sg_path;
      // Vector 'S'
      sg_path.moveTo(sx1 - gw * 0.12, y0 + r_c * 0.6);
      sg_path.lineTo(sx1 - r_c, y0);
      sg_path.lineTo(sx0 + r_c, y0);
      sg_path.lineTo(sx0, y0 + r_c);
      sg_path.lineTo(sx0, ym - r_c * 0.4);
      sg_path.lineTo(sx0 + r_c, ym);
      sg_path.lineTo(sx1 - r_c, ym);
      sg_path.lineTo(sx1, ym + r_c * 0.6);
      sg_path.lineTo(sx1, y1 - r_c);
      sg_path.lineTo(sx1 - r_c, y1);
      sg_path.lineTo(sx0 + r_c, y1);
      sg_path.lineTo(sx0 + gw * 0.08, y1 - r_c * 0.6);
      // Vector 'G'
      sg_path.moveTo(gx1 - gw * 0.12, y0 + r_c * 0.6);
      sg_path.lineTo(gx1 - r_c, y0);
      sg_path.lineTo(gx0 + r_c, y0);
      sg_path.lineTo(gx0, y0 + r_c);
      sg_path.lineTo(gx0, y1 - r_c);
      sg_path.lineTo(gx0 + r_c, y1);
      sg_path.lineTo(gx1, y1);
      sg_path.lineTo(gx1, ym);
      sg_path.lineTo(gx0 + gw * 0.52, ym);
      painter.setPen(make_phys_pen(dom_col, 1.1));
      painter.setBrush(Qt::NoBrush);
      painter.drawPath(sg_path);
      DrawSineWaveInBox(painter,
                        QRectF(cc.x() - rad * 0.42, cc.y() + rad * 0.12,
                               rad * 0.84, std::max(4.4, rad * 0.38)),
                        dom_col, 1.0);
    });
    painter.restore();
    return;
  }

  if (tid == "builtin.power.load") {
    const double cx = sym_rect.center().x();
    const double pad_b = std::clamp(sh * 0.10, 2.0, 5.0);
    const double tri_h = std::clamp(sh * 0.42, 7.0, 15.0);
    const double tri_half_w = std::clamp(sw * 0.34, 5.5, 11.5);
    const double base_y = sym_rect.bottom() - pad_b - tri_h;
    const double tip_y = sym_rect.bottom() - pad_b;
    painter.setPen(dom_pen);
    painter.drawLine(QPointF(cx, sym_rect.top()), QPointF(cx, base_y));
    painter.setBrush(QColor(255, 255, 255));
    painter.drawPolygon(
        QPolygonF({QPointF(cx - tri_half_w, base_y),
                   QPointF(cx + tri_half_w, base_y), QPointF(cx, tip_y)}));
    painter.restore();
    return;
  }

  if (tid == "builtin.power.transmission_line") {
    const double cy = sym_rect.center().y();
    const double x0 = sym_rect.left();
    const double x1 = sym_rect.right();
    const double bw = std::max(10.0, (x1 - x0) * 0.66);
    const double bh = std::clamp(sh * 0.62, 5.0, 10.0);
    const double bx = sym_rect.center().x() - bw * 0.5;
    painter.setPen(dom_pen);
    painter.drawLine(QPointF(x0, cy), QPointF(bx, cy));
    painter.drawLine(QPointF(bx + bw, cy), QPointF(x1, cy));
    painter.setBrush(QColor(255, 255, 255));
    painter.drawRect(QRectF(bx, cy - bh * 0.5, bw, bh));
    painter.restore();
    return;
  }

  if (tid == "builtin.power.two_winding_xfmr") {
    const double cx = sym_rect.center().x();
    const double cy = sym_rect.center().y();
    const double rad = std::clamp(std::min(sw * 0.25, sh * 0.34), 5.0, 13.0);
    const double offset = rad * 0.58;
    const double cx1 = cx - offset;
    const double cx2 = cx + offset;
    painter.setPen(dom_pen);
    painter.drawLine(QPointF(sym_rect.left(), cy), QPointF(cx1 - rad, cy));
    painter.drawLine(QPointF(cx2 + rad, cy), QPointF(sym_rect.right(), cy));
    painter.setBrush(QColor(255, 255, 255));
    painter.drawEllipse(QPointF(cx1, cy), rad, rad);
    painter.setBrush(Qt::NoBrush);
    painter.drawEllipse(QPointF(cx2, cy), rad, rad);
    if (rad >= 6.0) {
      const QPen wpen = make_phys_pen(dom_col, 1.1);
      const double yx = cx1 - rad * 0.18;
      const double yr = rad * 0.34;
      draw_upright(QPointF(yx, cy), [&]() {
        QPainterPath wye;
        wye.moveTo(yx, cy);
        wye.lineTo(yx, cy + yr);
        wye.moveTo(yx, cy);
        wye.lineTo(yx - yr * 0.84, cy - yr * 0.68);
        wye.moveTo(yx, cy);
        wye.lineTo(yx + yr * 0.84, cy - yr * 0.68);
        painter.setPen(wpen);
        painter.setBrush(Qt::NoBrush);
        painter.drawPath(wye);
      });
      const double dx = cx2 + rad * 0.18;
      const double dr = rad * 0.35;
      draw_upright(QPointF(dx, cy), [&]() {
        QPainterPath delta;
        delta.moveTo(dx, cy - dr * 0.84);
        delta.lineTo(dx - dr * 0.82, cy + dr * 0.66);
        delta.lineTo(dx + dr * 0.82, cy + dr * 0.66);
        delta.closeSubpath();
        painter.setPen(wpen);
        painter.setBrush(Qt::NoBrush);
        painter.drawPath(delta);
      });
    }
    painter.restore();
    return;
  }

  if (tid == "builtin.power.circuit_breaker") {
    const double cx = sym_rect.center().x();
    const double cy = sym_rect.center().y();
    const double box_half = std::clamp(std::min(sw, sh) * 0.28, 4.5, 9.5);
    painter.setPen(dom_pen);
    painter.drawLine(QPointF(sym_rect.left(), cy), QPointF(cx - box_half, cy));
    painter.drawLine(QPointF(cx + box_half, cy), QPointF(sym_rect.right(), cy));
    const QRectF sq(cx - box_half, cy - box_half, box_half * 2.0,
                    box_half * 2.0);
    painter.setBrush(QColor(255, 255, 255));
    painter.drawRect(sq);
    const double inset = std::max(1.5, box_half * 0.34);
    painter.drawLine(QPointF(sq.left() + inset, sq.top() + inset),
                     QPointF(sq.right() - inset, sq.bottom() - inset));
    painter.drawLine(QPointF(sq.right() - inset, sq.top() + inset),
                     QPointF(sq.left() + inset, sq.bottom() - inset));
    painter.restore();
    return;
  }

  if (tid == "builtin.power.three_phase_fault") {
    const double cx = sym_rect.center().x();
    const double bar_y = sym_rect.top() + sh * 0.30;
    const double bar_l = sym_rect.left() + sw * 0.16;
    const double bar_r = sym_rect.right() - sw * 0.16;
    painter.setPen(dom_pen);
    for (int i = 0; i < 3; ++i) {
      const double px = sym_rect.left() + (2.0 * i + 1.0) / 6.0 * sw;
      painter.drawLine(QPointF(px, sym_rect.top() + 2.0), QPointF(px, bar_y));
    }
    painter.setPen(make_phys_pen(dom_col, 1.8));
    painter.drawLine(QPointF(bar_l, bar_y), QPointF(bar_r, bar_y));

    const QColor fault_red(220, 38, 38);
    const double tip_y = sym_rect.bottom() - std::clamp(sh * 0.12, 3.0, 5.0);
    const double mid_y = bar_y + (tip_y - bar_y) * 0.48;
    const double jx = std::clamp(sw * 0.10, 2.5, 5.5);
    QPainterPath bolt;
    bolt.moveTo(cx, bar_y);
    bolt.lineTo(cx - jx, mid_y);
    bolt.lineTo(cx + jx * 0.75, mid_y);
    bolt.lineTo(cx, tip_y);
    painter.setPen(make_phys_pen(fault_red, 1.5));
    painter.setBrush(Qt::NoBrush);
    painter.drawPath(bolt);

    const double ah = std::clamp(sh * 0.10, 2.5, 4.0);
    painter.setBrush(fault_red);
    painter.setPen(Qt::NoPen);
    painter.drawPolygon(QPolygonF({QPointF(cx, tip_y + 1.0),
                                   QPointF(cx - ah * 0.8, tip_y - ah * 1.1),
                                   QPointF(cx + ah * 0.8, tip_y - ah * 1.1)}));
    if (sw >= 28.0) {
      const QPointF fc(sym_rect.left() + sw * 0.25,
                       bar_y + (tip_y - bar_y) * 0.52);
      draw_upright(fc, [&]() {
        const double fh = std::clamp(sh * 0.30, 5.5, 9.2);
        const double w3 = fh * 0.54;
        const double r_p = fh * 0.25;
        const double gap = std::max(1.2, fh * 0.18);
        const double total_w = w3 + gap + 2.0 * r_p;
        const double x3_l = fc.x() - total_w * 0.5;
        const double x3_r = x3_l + w3;
        const double y_top = fc.y() - fh * 0.5;
        const double y_bot = fc.y() + fh * 0.5;
        const double y_mid = fc.y();
        const double ch = fh * 0.16;
        QPainterPath p3;
        // Vector '3'
        p3.moveTo(x3_l + w3 * 0.10, y_top);
        p3.lineTo(x3_r - ch, y_top);
        p3.lineTo(x3_r, y_top + ch);
        p3.lineTo(x3_r, y_mid - ch * 0.5);
        p3.lineTo(x3_r - ch, y_mid);
        p3.lineTo(x3_l + w3 * 0.32, y_mid);
        p3.moveTo(x3_r - ch, y_mid);
        p3.lineTo(x3_r, y_mid + ch * 0.5);
        p3.lineTo(x3_r, y_bot - ch);
        p3.lineTo(x3_r - ch, y_bot);
        p3.lineTo(x3_l + w3 * 0.10, y_bot);
        // Vector 'phi'
        const double phi_cx = x3_r + gap + r_p;
        const double phi_cy = fc.y() + fh * 0.04;
        p3.addEllipse(QPointF(phi_cx, phi_cy), r_p, r_p * 1.05);
        p3.moveTo(phi_cx + r_p * 0.45, y_top);
        p3.lineTo(phi_cx - r_p * 0.45, y_bot + fh * 0.08);
        painter.setPen(make_phys_pen(fault_red, 1.1));
        painter.setBrush(Qt::NoBrush);
        painter.drawPath(p3);
      });
    }
    painter.restore();
    return;
  }

  const bool show_param = !visual.main_parameter.empty() && h >= 28.0;
  const double cy = show_param ? rect.top() + h * 0.42 : rect.center().y();
  const double pad_x = std::clamp(w * 0.14, 6.0, 12.0);
  const double x0 = rect.left() + pad_x;
  const double x1 = rect.right() - pad_x;
  if (x1 - x0 >= 12.0) {
    const double span = x1 - x0;
    const double zig_l = x0 + span * 0.20;
    const double zig_r = x0 + span * 0.80;
    const double amp = std::clamp(h * 0.13, 2.5, 6.0);
    const int peaks = 4;
    QPainterPath path;
    path.moveTo(x0, cy);
    path.lineTo(zig_l, cy);
    for (int i = 0; i < peaks; ++i) {
      const double px = zig_l + (zig_r - zig_l) * ((i + 0.5) / peaks);
      const double py = cy + ((i % 2 == 0) ? -amp : amp);
      path.lineTo(px, py);
    }
    path.lineTo(zig_r, cy);
    path.lineTo(x1, cy);

    const QColor left_col = ResolveDomainColor(visual.domain, true, theme, fg);
    const QColor right_col =
        (visual.secondary_domain != core::PhysicalDomain::kNone &&
         visual.secondary_domain != visual.domain)
            ? ResolveDomainColor(visual.secondary_domain, true, theme, fg)
            : left_col;

    if (left_col != right_col) {
      painter.save();
      painter.setClipRect(QRectF(rect.left(), rect.top(), w * 0.5, h));
      painter.setPen(make_phys_pen(left_col, 1.4));
      painter.drawPath(path);
      painter.restore();
      painter.save();
      painter.setClipRect(QRectF(rect.center().x(), rect.top(), w * 0.5, h));
      painter.setPen(make_phys_pen(right_col, 1.4));
      painter.drawPath(path);
      painter.restore();
    } else {
      painter.setPen(make_phys_pen(left_col, 1.4));
      painter.drawPath(path);
    }
  }
  if (show_param) {
    QFont pf = MakeCanvasFont(body_font.family(),
                              std::max(6.5, body_font.pointSizeF() - 1.5));
    painter.setPen(fg);
    const QString text =
        FormatBlockFaceParameter(visual, pf, std::max(0.0, w - 8.0));
    DrawCrispFaceText(
        painter,
        QRectF(rect.left() + 3.0, rect.top() + h * 0.55, w - 6.0, h * 0.40),
        Qt::AlignCenter, text, pf);
  }
  painter.restore();
}

}  // namespace canvas::render::detail
