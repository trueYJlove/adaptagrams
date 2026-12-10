// Implements control-block vector symbols and library thumbnail rendering.
// Layer: L2 canvas_render (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/12_canvas_render.md

#include "canvas/render/block_symbol_painter.h"

#include <QFontMetricsF>
#include <QPainterPath>
#include <QPen>
#include <QPolygonF>
#include <algorithm>
#include <cmath>

#include "block_symbol_painter_internal.h"
#include "canvas/render/render_passes.h"

namespace canvas::render {
namespace {

using detail::DrawCrispFaceText;
using detail::MakeCosmeticPen;

void DrawScopeWaveform(QPainter& painter, const QRectF& rect) {
  if (rect.width() < 20.0 || rect.height() < 16.0) return;
  const double pad_x = std::clamp(rect.width() * 0.14, 4.0, 9.0);
  const double pad_y = std::clamp(rect.height() * 0.16, 4.0, 8.0);
  const QRectF scr = rect.adjusted(pad_x, pad_y, -pad_x, -pad_y);
  if (scr.width() < 8.0 || scr.height() < 6.0) return;

  painter.save();
  painter.setPen(MakeCosmeticPen(QColor(51, 65, 85), 1.0, Qt::SolidLine,
                                 Qt::SquareCap, Qt::MiterJoin));
  painter.setBrush(QColor(15, 23, 42));
  painter.drawRoundedRect(scr, 2.5, 2.5);

  painter.setClipRect(scr.adjusted(1.0, 1.0, -1.0, -1.0));
  painter.setPen(MakeCosmeticPen(QColor(30, 41, 59), 1.0, Qt::SolidLine,
                                 Qt::FlatCap, Qt::MiterJoin));
  painter.drawLine(QPointF(scr.left(), scr.center().y()),
                   QPointF(scr.right(), scr.center().y()));
  painter.drawLine(QPointF(scr.center().x(), scr.top()),
                   QPointF(scr.center().x(), scr.bottom()));

  QPainterPath wave;
  const int steps = 20;
  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / steps;
    const double x = scr.left() + 2.0 + t * std::max(1.0, scr.width() - 4.0);
    const double y = scr.center().y() -
                     std::sin(t * 2.0 * 3.14159265) * (scr.height() * 0.32);
    if (i == 0) {
      wave.moveTo(x, y);
    } else {
      wave.lineTo(x, y);
    }
  }
  painter.setPen(MakeCosmeticPen(QColor(56, 189, 248), 1.0));
  painter.setBrush(Qt::NoBrush);
  painter.drawPath(wave);
  painter.restore();
}

void DrawUnitDelayFraction(QPainter& painter, const QRectF& rect,
                           const QColor& fg, const QFont& body_font,
                           const core::CanvasBlockState& visual) {
  if (!visual.main_parameter.empty() && visual.main_parameter != "1/z" &&
      visual.main_parameter != "1 / z") {
    const QString text = FormatBlockFaceParameter(
        visual, MakeCanvasFont(body_font.family(), body_font.pointSizeF()),
        std::max(0.0, rect.width() - 8.0));
    painter.setPen(fg);
    DrawCrispFaceText(painter, rect.adjusted(4.0, 2.0, -4.0, -2.0),
                      Qt::AlignCenter, text, body_font);
    return;
  }
  if (rect.width() < 18.0 || rect.height() < 20.0) {
    painter.setPen(fg);
    DrawCrispFaceText(painter, rect, Qt::AlignCenter, QStringLiteral("1/z"),
                      body_font);
    return;
  }
  painter.save();
  QFont f = MakeCanvasFont(
      body_font.family(),
      std::max(6.5, std::min(9.5, body_font.pointSizeF() * 0.9)));
  painter.setPen(
      MakeCosmeticPen(fg, 1.0, Qt::SolidLine, Qt::FlatCap, Qt::MiterJoin));
  const double cy = rect.center().y();
  const double half_bar = std::clamp(rect.width() * 0.16, 5.0, 11.0);
  painter.drawLine(QPointF(rect.center().x() - half_bar, cy),
                   QPointF(rect.center().x() + half_bar, cy));
  painter.setPen(fg);
  DrawCrispFaceText(
      painter, QRectF(rect.left(), rect.top(), rect.width(), cy - rect.top()),
      Qt::AlignHCenter | Qt::AlignBottom, QStringLiteral("1"), f);
  DrawCrispFaceText(painter,
                    QRectF(rect.left(), cy, rect.width(), rect.bottom() - cy),
                    Qt::AlignHCenter | Qt::AlignTop, QStringLiteral("z"), f);
  painter.restore();
}

void DrawStepSymbol(QPainter& painter, const QRectF& rect, const QColor& fg) {
  if (rect.width() < 12.0 || rect.height() < 10.0) return;
  const double px = std::clamp(rect.width() * 0.16, 3.0, 9.0);
  const double py = std::clamp(rect.height() * 0.22, 3.0, 8.0);
  const QRectF b = rect.adjusted(px, py, -px, -py);
  if (b.width() < 6.0 || b.height() < 5.0) return;
  painter.save();
  painter.setPen(MakeCosmeticPen(QColor(148, 163, 184), 1.0, Qt::SolidLine,
                                 Qt::FlatCap, Qt::MiterJoin));
  painter.drawLine(QPointF(b.left(), b.bottom()),
                   QPointF(b.right(), b.bottom()));
  const double mx = b.center().x();
  QPainterPath path;
  path.moveTo(b.left(), b.bottom() - 1.0);
  path.lineTo(mx, b.bottom() - 1.0);
  path.lineTo(mx, b.top() + 1.0);
  path.lineTo(b.right(), b.top() + 1.0);
  painter.setPen(MakeCosmeticPen(fg, 1.0));
  painter.setBrush(Qt::NoBrush);
  painter.drawPath(path);
  painter.restore();
}

void DrawPulseSymbol(QPainter& painter, const QRectF& rect, const QColor& fg) {
  if (rect.width() < 12.0 || rect.height() < 10.0) return;
  const double px = std::clamp(rect.width() * 0.14, 3.0, 8.0);
  const double py = std::clamp(rect.height() * 0.24, 3.0, 9.0);
  const QRectF b = rect.adjusted(px, py, -px, -py);
  if (b.width() < 8.0 || b.height() < 5.0) return;
  painter.save();
  const double w = b.width();
  const double y_lo = b.bottom();
  const double y_hi = b.top();
  QPainterPath path;
  path.moveTo(b.left(), y_lo);
  path.lineTo(b.left() + w * 0.14, y_lo);
  path.lineTo(b.left() + w * 0.14, y_hi);
  path.lineTo(b.left() + w * 0.42, y_hi);
  path.lineTo(b.left() + w * 0.42, y_lo);
  path.lineTo(b.left() + w * 0.62, y_lo);
  path.lineTo(b.left() + w * 0.62, y_hi);
  path.lineTo(b.left() + w * 0.88, y_hi);
  path.lineTo(b.left() + w * 0.88, y_lo);
  path.lineTo(b.right(), y_lo);
  painter.setPen(MakeCosmeticPen(fg, 1.0));
  painter.setBrush(Qt::NoBrush);
  painter.drawPath(path);
  painter.restore();
}

void DrawDataStoreSymbol(QPainter& painter,
                         const core::CanvasBlockState& visual,
                         const QRectF& rect, const QColor& fg,
                         const QFont& body_font) {
  painter.save();
  const double bar_h = std::min(7.0, rect.height() * 0.22);
  QColor tint = QColor(226, 232, 240, 200);
  painter.fillRect(
      QRectF(rect.left() + 1.5, rect.top() + 1.5, rect.width() - 3.0, bar_h),
      tint);
  painter.setPen(MakeCosmeticPen(QColor(100, 116, 139), 1.0, Qt::SolidLine,
                                 Qt::FlatCap, Qt::MiterJoin));
  painter.drawLine(QPointF(rect.left() + 1.5, rect.top() + 1.5 + bar_h),
                   QPointF(rect.right() - 1.5, rect.top() + 1.5 + bar_h));
  const QString param =
      visual.main_parameter.empty()
          ? QString(visual.kind == core::BlockKind::kDataStoreRead
                        ? QStringLiteral("DS Read")
                        : QStringLiteral("DS Write"))
          : FormatBlockFaceParameter(visual, body_font,
                                     std::max(0.0, rect.width() - 8.0));
  painter.setPen(fg);
  DrawCrispFaceText(painter, rect.adjusted(4.0, bar_h + 1.0, -4.0, -2.0),
                    Qt::AlignCenter, param, body_font);
  painter.restore();
}

}  // namespace

QColor ResolveBusbarColor(const core::CanvasBlockState* visual,
                          const core::ThemeConfig& theme) {
  if (visual && visual->foreground_color != 0) {
    return QColor::fromRgba(static_cast<QRgb>(visual->foreground_color));
  }
  if (visual && std::isfinite(visual->voltage_level_kv) &&
      visual->voltage_level_kv > 0.0) {
    const double kv = visual->voltage_level_kv;
    if (kv >= 500.0) return QColor(185, 28, 28);
    if (kv >= 220.0) return QColor(124, 58, 237);
    if (kv >= 110.0) return QColor(29, 78, 216);
    if (kv >= 35.0) return QColor(15, 118, 110);
  }
  Q_UNUSED(theme);
  return QColor(15, 23, 42);
}

void DrawBusbarShape(QPainter& painter, const QRectF& rect,
                     const core::CanvasBlockState* visual,
                     const core::ThemeConfig& theme, bool halo_stroke_only) {
  if (!std::isfinite(rect.x()) || !std::isfinite(rect.y()) ||
      !std::isfinite(rect.width()) || !std::isfinite(rect.height())) {
    return;
  }
  const int turns = visual ? ((visual->quarter_turns % 4) + 4) % 4 : 0;
  const bool vertical =
      (rect.height() > rect.width() + 1e-6) ||
      (std::abs(rect.height() - rect.width()) <= 1e-6 && (turns % 2) != 0);

  const QPointF p0 = vertical ? QPointF(rect.center().x(), rect.top())
                              : QPointF(rect.left(), rect.center().y());
  const QPointF p1 = vertical ? QPointF(rect.center().x(), rect.bottom())
                              : QPointF(rect.right(), rect.center().y());

  painter.save();
  if (halo_stroke_only) {
    QPen halo_pen = painter.pen();
    halo_pen.setCapStyle(Qt::FlatCap);
    painter.setPen(halo_pen);
    painter.drawLine(p0, p1);
    painter.restore();
    return;
  }

  const QColor bus_col = ResolveBusbarColor(visual, theme);
  QPen bar_pen(bus_col, 4.5, Qt::SolidLine, Qt::FlatCap);
  painter.setPen(bar_pen);
  painter.drawLine(p0, p1);

  const double span = vertical ? rect.height() : rect.width();
  if (span >= 14.0) {
    QPen tick_pen(bus_col, 1.3, Qt::SolidLine, Qt::RoundCap);
    painter.setPen(tick_pen);
    const double tick_half_perp = 4.8;
    const double tick_tilt = 2.4;
    for (int i = 0; i < 3; ++i) {
      const double off = 5.0 + static_cast<double>(i) * 4.2;
      if (off >= span - 4.0) {
        break;
      }
      if (!vertical) {
        const double x = rect.left() + off;
        const double cy = rect.center().y();
        painter.drawLine(QPointF(x - tick_tilt, cy + tick_half_perp),
                         QPointF(x + tick_tilt, cy - tick_half_perp));
      } else {
        const double y = rect.top() + off;
        const double cx = rect.center().x();
        painter.drawLine(QPointF(cx - tick_half_perp, y + tick_tilt),
                         QPointF(cx + tick_half_perp, y - tick_tilt));
      }
    }
  }
  painter.restore();
}

bool IsBorderlessPowerGridSymbol(const std::string& type_id) {
  return type_id == "builtin.power.load" ||
         type_id == "builtin.power.transmission_line" ||
         type_id == "builtin.power.two_winding_xfmr" ||
         type_id == "builtin.power.circuit_breaker";
}

// Dispatches vector block-face glyphs by BlockKind, delegating physical blocks
// to physical_symbol_painter while using cosmetic pens for zoom-invariant
// lines.
void DrawBlockVectorSymbol(QPainter& painter,
                           const core::CanvasBlockState& visual,
                           const QRectF& rect, const QColor& fg,
                           const QFont& body_font, bool is_obstacle,
                           const core::ThemeConfig& theme) {
  if (is_obstacle || visual.kind == core::BlockKind::kObstacle) {
    painter.save();
    painter.setPen(Qt::NoPen);
    painter.setBrush(QBrush(QColor(180, 95, 40, 56), Qt::BDiagPattern));
    painter.drawRect(rect.adjusted(1.5, 1.5, -1.5, -1.5));
    painter.restore();
    return;
  }
  switch (visual.kind) {
    case core::BlockKind::kScope:
      DrawScopeWaveform(painter, rect);
      return;
    case core::BlockKind::kUnitDelay:
      DrawUnitDelayFraction(painter, rect, fg, body_font, visual);
      return;
    case core::BlockKind::kPhysicalComponent:
      detail::DrawPhysicalComponentSymbol(painter, visual, rect, fg, body_font,
                                          theme);
      return;
    case core::BlockKind::kBusbar:
      return;
    case core::BlockKind::kDataStoreRead:
    case core::BlockKind::kDataStoreWrite:
      DrawDataStoreSymbol(painter, visual, rect, fg, body_font);
      return;
    case core::BlockKind::kStringConstant:
    case core::BlockKind::kScanString: {
      if (!visual.main_parameter.empty()) {
        painter.save();
        QFont mono(QStringLiteral("Consolas"),
                   std::max(7, body_font.pointSize() - 1));
        painter.setFont(mono);
        painter.setPen(fg);
        const QString text = FormatBlockFaceParameter(
            visual, mono, std::max(0.0, rect.width() - 8.0));
        painter.drawText(rect.adjusted(4.0, 2.0, -4.0, -2.0), Qt::AlignCenter,
                         text);
        painter.restore();
      }
      return;
    }
    default:
      break;
  }

  if (visual.type_id == "builtin.sources.step") {
    DrawStepSymbol(painter, rect, fg);
    return;
  }
  if (visual.type_id == "builtin.sources.pulse") {
    DrawPulseSymbol(painter, rect, fg);
    return;
  }

  if (visual.shape == core::BlockShape::kStandardRect &&
      !visual.main_parameter.empty()) {
    const QString text = FormatBlockFaceParameter(
        visual, body_font, std::max(0.0, rect.width() - 8.0));
    painter.setPen(fg);
    DrawCrispFaceText(painter, rect.adjusted(4.0, 2.0, -4.0, -2.0),
                      Qt::AlignCenter, text, body_font);
  }
}

QImage RenderBlockDescriptorIconImage(const core::BlockDescriptor& desc,
                                      int logical_w, int logical_h,
                                      double dpr) {
  const double safe_dpr = std::max(1.0, dpr);
  QImage img(static_cast<int>(std::ceil(logical_w * safe_dpr)),
             static_cast<int>(std::ceil(logical_h * safe_dpr)),
             QImage::Format_ARGB32_Premultiplied);
  img.setDevicePixelRatio(safe_dpr);
  img.fill(Qt::transparent);

  QPainter p(&img);
  p.setRenderHint(QPainter::Antialiasing, true);

  const double mx = std::min(9.0, logical_w * 0.18);
  const double my = std::min(5.0, logical_h * 0.15);
  const QRectF r(mx, my, std::max(14.0, logical_w - 2.0 * mx),
                 std::max(12.0, logical_h - 2.0 * my));
  const core::ThemeConfig theme;
  const bool is_busbar = desc.kind == core::BlockKind::kBusbar ||
                         desc.shape == core::BlockShape::kBusbar;
  const bool is_obstacle =
      !is_busbar && (desc.kind == core::BlockKind::kObstacle ||
                     (desc.default_left_pins + desc.default_right_pins +
                      desc.default_top_pins + desc.default_bottom_pins) == 0);
  const bool is_phys_block =
      desc.default_domain != core::PhysicalDomain::kNone ||
      desc.kind == core::BlockKind::kPhysicalComponent || is_busbar;
  const bool borderless_power = IsBorderlessPowerGridSymbol(desc.type_id);
  const bool is_signal_bus_bar = desc.shape == core::BlockShape::kNarrowBar &&
                                 (desc.kind == core::BlockKind::kBusCreator ||
                                  desc.kind == core::BlockKind::kBusSelector);
  const QColor fg =
      is_obstacle
          ? QColor(180, 95, 40)
          : (is_busbar
                 ? ResolveBusbarColor(nullptr, theme)
                 : (is_signal_bus_bar
                        ? QColor::fromRgba(static_cast<QRgb>(theme.reference))
                        : ResolveDomainColor(desc.default_domain, true, theme,
                                             QColor(15, 23, 42))));
  const QColor bg = is_obstacle ? QColor(255, 243, 232) : QColor(255, 255, 255);

  core::CanvasBlockState vis;
  vis.type_id = desc.type_id;
  vis.kind = desc.kind;
  vis.shape = desc.shape;
  vis.name = desc.default_block_name;
  vis.domain = desc.default_domain;
  vis.main_parameter = desc.default_main_parameter;
  for (localroute::Id pid : desc.default_physical_signal_pin_ids) {
    vis.physical_signal_pins[pid] = true;
  }

  auto is_control_pin = [&](localroute::Id pid) -> bool {
    if (!is_phys_block) {
      return true;
    }
    const auto ps_it = vis.physical_signal_pins.find(pid);
    return ps_it != vis.physical_signal_pins.end() && ps_it->second;
  };

  QRectF body_r = r;
  switch (desc.shape) {
    case core::BlockShape::kSumCircle: {
      const double d = std::min(r.width(), r.height());
      body_r = QRectF(r.center().x() - d * 0.5, r.center().y() - d * 0.5, d, d);
      break;
    }
    case core::BlockShape::kNarrowBar: {
      const double bar_w = is_signal_bus_bar ? 7.0 : 5.0;
      body_r = QRectF(r.center().x() - bar_w * 0.5, r.top(), bar_w, r.height());
      break;
    }
    case core::BlockShape::kBusbar:
      body_r = QRectF(r.left(), r.center().y() - 3.0, r.width(), 6.0);
      break;
    case core::BlockShape::kPill:
      body_r = r.adjusted(2.0, 3.0, -2.0, -3.0);
      break;
    case core::BlockShape::kInBusElement:
    case core::BlockShape::kOutBusElement:
    case core::BlockShape::kGoto:
    case core::BlockShape::kFrom:
      body_r = r.adjusted(0.0, 3.0, 0.0, -3.0);
      break;
    case core::BlockShape::kGainTriangle: {
      const double target_aspect =
          (desc.default_width > 0.0 && desc.default_height > 0.0)
              ? (desc.default_width / desc.default_height)
              : (48.0 / 44.0);
      double tri_h = r.height();
      double tri_w = tri_h * target_aspect;
      if (tri_w > r.width()) {
        tri_w = r.width();
        tri_h = tri_w / target_aspect;
      }
      body_r = QRectF(r.center().x() - tri_w * 0.5,
                      r.center().y() - tri_h * 0.5, tri_w, tri_h);
      break;
    }
    case core::BlockShape::kSubsystem:
    case core::BlockShape::kModelReference:
    case core::BlockShape::kSumRect:
    case core::BlockShape::kStandardRect:
      break;
  }

  auto project_circle_pin = [&](QPointF pt, bool horiz_side,
                                bool positive_side) -> QPointF {
    if (desc.shape != core::BlockShape::kSumCircle) {
      return pt;
    }
    const double rad = body_r.width() * 0.5;
    const double cx = body_r.center().x();
    const double cy = body_r.center().y();
    if (horiz_side) {
      const double dy = std::clamp(pt.y() - cy, -rad, rad);
      const double dx = std::sqrt(std::max(0.0, rad * rad - dy * dy));
      return QPointF(positive_side ? (cx + dx) : (cx - dx), pt.y());
    }
    const double dx = std::clamp(pt.x() - cx, -rad, rad);
    const double dy = std::sqrt(std::max(0.0, rad * rad - dx * dx));
    return QPointF(pt.x(), positive_side ? (cy + dy) : (cy - dy));
  };

  struct IconPin {
    localroute::Id id = 0;
    QPointF pos;
    QPointF outward;
    bool is_input = false;
    bool is_control = true;
  };
  std::vector<IconPin> icon_pins;
  icon_pins.reserve(static_cast<std::size_t>(
      desc.default_left_pins + desc.default_right_pins + desc.default_top_pins +
      desc.default_bottom_pins));
  for (int i = 0; i < desc.default_left_pins; ++i) {
    const double y = body_r.top() + (2.0 * i + 1.0) /
                                        (2.0 * desc.default_left_pins) *
                                        body_r.height();
    const localroute::Id pid = static_cast<localroute::Id>(100 + i);
    icon_pins.push_back(
        {pid, project_circle_pin(QPointF(body_r.left(), y), true, false),
         QPointF(-1.0, 0.0), true, is_control_pin(pid)});
  }
  for (int i = 0; i < desc.default_right_pins; ++i) {
    const double y = body_r.top() + (2.0 * i + 1.0) /
                                        (2.0 * desc.default_right_pins) *
                                        body_r.height();
    const localroute::Id pid = static_cast<localroute::Id>(200 + i);
    icon_pins.push_back(
        {pid, project_circle_pin(QPointF(body_r.right(), y), true, true),
         QPointF(1.0, 0.0), false, is_control_pin(pid)});
  }
  for (int i = 0; i < desc.default_top_pins; ++i) {
    const double x = body_r.left() + (2.0 * i + 1.0) /
                                         (2.0 * desc.default_top_pins) *
                                         body_r.width();
    const localroute::Id pid = static_cast<localroute::Id>(300 + i);
    icon_pins.push_back(
        {pid, project_circle_pin(QPointF(x, body_r.top()), false, false),
         QPointF(0.0, -1.0), true, is_control_pin(pid)});
  }
  for (int i = 0; i < desc.default_bottom_pins; ++i) {
    const double x = body_r.left() + (2.0 * i + 1.0) /
                                         (2.0 * desc.default_bottom_pins) *
                                         body_r.width();
    const localroute::Id pid = static_cast<localroute::Id>(400 + i);
    icon_pins.push_back(
        {pid, project_circle_pin(QPointF(x, body_r.bottom()), false, true),
         QPointF(0.0, 1.0), false, is_control_pin(pid)});
  }

  // Phase 1 (before block body): control signal chevrons ('>') clipped cleanly
  // by border.
  const double chev_len = std::clamp(logical_h * 0.10, 2.4, 3.6);
  const double chev_half_w = chev_len * 0.85;
  QPen chev_pen(QColor(15, 23, 42), 1.25, Qt::SolidLine, Qt::RoundCap,
                Qt::MiterJoin);
  chev_pen.setMiterLimit(4.0);
  p.setBrush(Qt::NoBrush);
  p.setPen(chev_pen);
  for (const IconPin& ip : icon_pins) {
    if (!ip.is_control) {
      continue;
    }
    const double tx = -ip.outward.y();
    const double ty = ip.outward.x();
    QPointF chevron[3];
    if (ip.is_input) {
      chevron[0] =
          QPointF(ip.pos.x() + ip.outward.x() * chev_len + tx * chev_half_w,
                  ip.pos.y() + ip.outward.y() * chev_len + ty * chev_half_w);
      chevron[1] = ip.pos;
      chevron[2] =
          QPointF(ip.pos.x() + ip.outward.x() * chev_len - tx * chev_half_w,
                  ip.pos.y() + ip.outward.y() * chev_len - ty * chev_half_w);
    } else {
      chevron[0] =
          QPointF(ip.pos.x() + tx * chev_half_w, ip.pos.y() + ty * chev_half_w);
      chevron[1] = QPointF(ip.pos.x() + ip.outward.x() * chev_len,
                           ip.pos.y() + ip.outward.y() * chev_len);
      chevron[2] =
          QPointF(ip.pos.x() - tx * chev_half_w, ip.pos.y() - ty * chev_half_w);
    }
    p.drawPolyline(chevron, 3);
  }

  // Phase 2: subtle modern drop shadow + crisp block body matching canvas
  // renderer.
  auto draw_icon_shape = [&](const QRectF& sr) {
    switch (desc.shape) {
      case core::BlockShape::kPill: {
        const double rad = std::min(sr.width(), sr.height()) * 0.5;
        p.drawRoundedRect(sr, rad, rad);
        break;
      }
      case core::BlockShape::kGainTriangle: {
        const QPolygonF tri({sr.topLeft(), QPointF(sr.right(), sr.center().y()),
                             sr.bottomLeft()});
        p.drawPolygon(tri);
        break;
      }
      case core::BlockShape::kSumCircle:
        p.drawEllipse(sr);
        break;
      case core::BlockShape::kNarrowBar:
      case core::BlockShape::kBusbar:
      case core::BlockShape::kSubsystem:
      case core::BlockShape::kModelReference:
      case core::BlockShape::kInBusElement:
      case core::BlockShape::kOutBusElement:
        p.drawRect(sr);
        break;
      case core::BlockShape::kGoto:
      case core::BlockShape::kFrom:
        p.drawRoundedRect(sr, 4.0, 4.0);
        break;
      case core::BlockShape::kSumRect:
      case core::BlockShape::kStandardRect:
        p.drawRoundedRect(sr, 1.5, 1.5);
        break;
    }
  };

  if ((desc.shape != core::BlockShape::kNarrowBar || is_signal_bus_bar) &&
      desc.shape != core::BlockShape::kBusbar && !borderless_power) {
    p.setPen(Qt::NoPen);
    p.setBrush(QColor(15, 23, 42, 22));
    draw_icon_shape(body_r.translated(1.0, 1.4));
  }

  QPen border_pen(fg, 1.25, Qt::SolidLine, Qt::SquareCap, Qt::MiterJoin);
  p.setPen(border_pen);
  if (desc.shape == core::BlockShape::kBusbar) {
    DrawBusbarShape(p, body_r, &vis, theme);
  } else if (borderless_power) {
    // Borderless IEEE/IEC power-grid symbols paint their own stroke/fill.
  } else if (desc.shape == core::BlockShape::kNarrowBar) {
    if (is_signal_bus_bar) {
      QPen bus_pen(fg, 1.4, Qt::SolidLine, Qt::SquareCap, Qt::MiterJoin);
      p.setPen(bus_pen);
      p.setBrush(QColor(239, 246, 255));
      p.drawRect(body_r);
      p.setPen(QPen(fg, 1.0, Qt::SolidLine, Qt::FlatCap));
      p.drawLine(QPointF(body_r.center().x(), body_r.top() + 2.0),
                 QPointF(body_r.center().x(), body_r.bottom() - 2.0));
    } else {
      p.setPen(Qt::NoPen);
      p.setBrush(QColor(15, 23, 42));
      p.drawRect(body_r);
    }
  } else if (desc.shape == core::BlockShape::kGoto ||
             desc.shape == core::BlockShape::kFrom) {
    p.setBrush(QColor(239, 246, 255));
    draw_icon_shape(body_r);
  } else {
    p.setBrush(bg);
    draw_icon_shape(body_r);
    if (desc.shape == core::BlockShape::kSubsystem ||
        desc.shape == core::BlockShape::kModelReference) {
      p.setBrush(Qt::NoBrush);
      p.drawRect(body_r.adjusted(3.0, 3.0, -3.0, -3.0));
    } else if (desc.shape == core::BlockShape::kInBusElement) {
      p.fillRect(QRectF(body_r.left() + 0.5, body_r.top() + 0.5, 4.5,
                        body_r.height() - 1.0),
                 QColor(0, 114, 189));
    } else if (desc.shape == core::BlockShape::kOutBusElement) {
      p.fillRect(QRectF(body_r.right() - 5.0, body_r.top() + 0.5, 4.5,
                        body_r.height() - 1.0),
                 QColor(0, 114, 189));
    }
  }

  QFont body_font(QStringLiteral("Arial"), 8);
  p.setFont(body_font);
  if (desc.shape == core::BlockShape::kGainTriangle) {
    p.setPen(fg);
    p.drawText(QRectF(body_r.left() + body_r.width() * 0.08, body_r.top(),
                      body_r.width() * 0.56, body_r.height()),
               Qt::AlignCenter, QStringLiteral("K"));
  } else if (desc.shape == core::BlockShape::kSumCircle &&
             desc.kind == core::BlockKind::kPhysicalComponent) {
    DrawBlockVectorSymbol(p, vis, body_r, fg, body_font, false, theme);
  } else if (desc.shape == core::BlockShape::kSumCircle ||
             desc.shape == core::BlockShape::kSumRect) {
    p.setPen(fg);
    p.drawText(body_r, Qt::AlignCenter,
               QString::fromStdString(desc.default_main_parameter));
  } else if (desc.shape == core::BlockShape::kPill) {
    p.setPen(fg);
    p.drawText(body_r, Qt::AlignCenter,
               QString::fromStdString(desc.default_main_parameter));
  } else if (desc.shape == core::BlockShape::kGoto ||
             desc.shape == core::BlockShape::kFrom) {
    p.setPen(fg);
    p.drawText(body_r, Qt::AlignCenter, QStringLiteral("[A]"));
  } else {
    DrawBlockVectorSymbol(p, vis, body_r, fg, body_font, is_obstacle, theme);
  }

  // Phase 3 (after block border): physical conserving ports as crisp hollow
  // squares.
  const double sq_half = std::clamp(logical_h * 0.06, 1.5, 2.1);
  p.setPen(QPen(fg, 1.05, Qt::SolidLine, Qt::SquareCap, Qt::MiterJoin));
  p.setBrush(QColor(255, 255, 255));
  for (const IconPin& ip : icon_pins) {
    if (ip.is_control) {
      continue;
    }
    p.drawRect(QRectF(ip.pos.x() - sq_half, ip.pos.y() - sq_half, sq_half * 2.0,
                      sq_half * 2.0));
  }
  return img;
}

}  // namespace canvas::render
