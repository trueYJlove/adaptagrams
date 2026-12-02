#include "canvas/render/block_symbol_painter.h"

#include <QFontMetricsF>
#include <QPainterPath>
#include <QPen>
#include <QPolygonF>
#include <algorithm>
#include <cmath>

#include "canvas/render/render_passes.h"

namespace canvas::render {
namespace {

QColor SymbolDomainColor(core::PhysicalDomain domain,
                         const core::ThemeConfig& theme, const QColor& fallback) {
  switch (domain) {
    case core::PhysicalDomain::kElectrical:
      return QColor::fromRgba(static_cast<QRgb>(theme.domain_electrical));
    case core::PhysicalDomain::kMechanical:
      return QColor::fromRgba(static_cast<QRgb>(theme.domain_mechanical));
    case core::PhysicalDomain::kThermal:
      return QColor::fromRgba(static_cast<QRgb>(theme.domain_thermal));
    case core::PhysicalDomain::kTwoPhase:
      return QColor::fromRgba(static_cast<QRgb>(theme.domain_two_phase));
    case core::PhysicalDomain::kNone:
      return fallback;
  }
  return fallback;
}

void DrawScopeWaveform(QPainter& painter, const QRectF& rect) {
  if (rect.width() < 20.0 || rect.height() < 16.0) return;
  const double pad_x = std::clamp(rect.width() * 0.14, 4.0, 9.0);
  const double pad_y = std::clamp(rect.height() * 0.16, 4.0, 8.0);
  const QRectF scr = rect.adjusted(pad_x, pad_y, -pad_x, -pad_y);
  if (scr.width() < 8.0 || scr.height() < 6.0) return;

  painter.save();
  painter.setPen(QPen(QColor(51, 65, 85), 1.0));
  painter.setBrush(QColor(15, 23, 42));
  painter.drawRoundedRect(scr, 2.5, 2.5);

  painter.setClipRect(scr.adjusted(1.0, 1.0, -1.0, -1.0));
  painter.setPen(QPen(QColor(30, 41, 59), 0.7));
  painter.drawLine(QPointF(scr.left(), scr.center().y()),
                   QPointF(scr.right(), scr.center().y()));
  painter.drawLine(QPointF(scr.center().x(), scr.top()),
                   QPointF(scr.center().x(), scr.bottom()));

  QPainterPath wave;
  const int steps = 20;
  for (int i = 0; i <= steps; ++i) {
    const double t = static_cast<double>(i) / steps;
    const double x = scr.left() + 2.0 + t * std::max(1.0, scr.width() - 4.0);
    const double y =
        scr.center().y() - std::sin(t * 2.0 * 3.14159265) * (scr.height() * 0.32);
    if (i == 0) {
      wave.moveTo(x, y);
    } else {
      wave.lineTo(x, y);
    }
  }
  painter.setPen(QPen(QColor(56, 189, 248), 1.4, Qt::SolidLine, Qt::RoundCap,
                      Qt::RoundJoin));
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
        visual, body_font, std::max(0.0, rect.width() - 8.0));
    painter.setPen(fg);
    painter.drawText(rect.adjusted(4.0, 2.0, -4.0, -2.0), Qt::AlignCenter,
                     text);
    return;
  }
  if (rect.width() < 18.0 || rect.height() < 20.0) {
    painter.setPen(fg);
    painter.drawText(rect, Qt::AlignCenter, QStringLiteral("1/z"));
    return;
  }
  painter.save();
  QFont f = body_font;
  f.setPointSizeF(std::max(6.5, std::min(9.5, body_font.pointSizeF() * 0.9)));
  painter.setFont(f);
  painter.setPen(fg);
  const double cy = rect.center().y();
  const double half_bar = std::clamp(rect.width() * 0.16, 5.0, 11.0);
  painter.drawLine(QPointF(rect.center().x() - half_bar, cy),
                   QPointF(rect.center().x() + half_bar, cy));
  painter.drawText(
      QRectF(rect.left(), rect.top(), rect.width(), cy - rect.top()),
      Qt::AlignHCenter | Qt::AlignBottom, QStringLiteral("1"));
  painter.drawText(
      QRectF(rect.left(), cy, rect.width(), rect.bottom() - cy),
      Qt::AlignHCenter | Qt::AlignTop, QStringLiteral("z"));
  painter.restore();
}

void DrawPhysicalComponentSymbol(QPainter& painter,
                                 const core::CanvasBlockState& visual,
                                 const QRectF& rect, const QColor& fg,
                                 const QFont& body_font,
                                 const core::ThemeConfig& theme) {
  painter.save();
  const double w = rect.width();
  const double h = rect.height();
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

    const QColor left_col = SymbolDomainColor(visual.domain, theme, fg);
    const QColor right_col =
        (visual.secondary_domain != core::PhysicalDomain::kNone &&
         visual.secondary_domain != visual.domain)
            ? SymbolDomainColor(visual.secondary_domain, theme, fg)
            : left_col;

    if (left_col != right_col) {
      painter.save();
      painter.setClipRect(QRectF(rect.left(), rect.top(), w * 0.5, h));
      painter.setPen(QPen(left_col, 1.5, Qt::SolidLine, Qt::RoundCap,
                          Qt::RoundJoin));
      painter.drawPath(path);
      painter.restore();
      painter.save();
      painter.setClipRect(QRectF(rect.center().x(), rect.top(), w * 0.5, h));
      painter.setPen(QPen(right_col, 1.5, Qt::SolidLine, Qt::RoundCap,
                          Qt::RoundJoin));
      painter.drawPath(path);
      painter.restore();
    } else {
      painter.setPen(QPen(left_col, 1.5, Qt::SolidLine, Qt::RoundCap,
                          Qt::RoundJoin));
      painter.drawPath(path);
    }
  }
  if (show_param) {
    QFont pf = body_font;
    pf.setPointSizeF(std::max(6.5, body_font.pointSizeF() - 1.5));
    painter.setFont(pf);
    painter.setPen(fg);
    const QString text = FormatBlockFaceParameter(visual, pf, std::max(0.0, w - 8.0));
    painter.drawText(QRectF(rect.left() + 3.0, rect.top() + h * 0.55,
                            w - 6.0, h * 0.40),
                     Qt::AlignCenter, text);
  }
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
  painter.setPen(QPen(QColor(100, 116, 139), 0.9));
  painter.drawLine(QPointF(rect.left() + 1.5, rect.top() + 1.5 + bar_h),
                   QPointF(rect.right() - 1.5, rect.top() + 1.5 + bar_h));
  const QString param =
      visual.main_parameter.empty()
          ? QString(visual.kind == core::BlockKind::kDataStoreRead
                        ? QStringLiteral("DS Read")
                        : QStringLiteral("DS Write"))
          : FormatBlockFaceParameter(visual, body_font,
                                     std::max(0.0, rect.width() - 8.0));
  painter.setFont(body_font);
  painter.setPen(fg);
  painter.drawText(rect.adjusted(4.0, bar_h + 1.0, -4.0, -2.0),
                   Qt::AlignCenter, param);
  painter.restore();
}

}  // namespace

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
      DrawPhysicalComponentSymbol(painter, visual, rect, fg, body_font, theme);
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

  if (visual.shape == core::BlockShape::kStandardRect &&
      !visual.main_parameter.empty()) {
    const QString text = FormatBlockFaceParameter(
        visual, body_font, std::max(0.0, rect.width() - 8.0));
    painter.setPen(fg);
    painter.drawText(rect.adjusted(4.0, 2.0, -4.0, -2.0), Qt::AlignCenter,
                     text);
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

  const QRectF r(11.0, 5.0, std::max(16.0, logical_w - 22.0),
                 std::max(14.0, logical_h - 10.0));
  const core::ThemeConfig theme;
  const bool is_obstacle = desc.kind == core::BlockKind::kObstacle ||
                           (desc.default_left_pins + desc.default_right_pins +
                            desc.default_top_pins + desc.default_bottom_pins) == 0;
  const QColor fg =
      is_obstacle
          ? QColor(180, 95, 40)
          : SymbolDomainColor(desc.default_domain, theme, QColor(15, 23, 42));
  const QColor bg =
      is_obstacle ? QColor(255, 241, 230) : QColor(255, 255, 255);

  p.setPen(QPen(fg, 1.3));
  p.setBrush(bg);
  switch (desc.shape) {
    case core::BlockShape::kPill:
      p.drawRoundedRect(r.adjusted(3.0, 4.0, -3.0, -4.0), 9.0, 9.0);
      break;
    case core::BlockShape::kGainTriangle: {
      const QPolygonF tri({r.topLeft(), QPointF(r.right(), r.center().y()),
                           r.bottomLeft()});
      p.drawPolygon(tri);
      break;
    }
    case core::BlockShape::kSumCircle:
      p.drawEllipse(r.adjusted((r.width() - r.height()) * 0.5, 0.0,
                               -(r.width() - r.height()) * 0.5, 0.0));
      break;
    case core::BlockShape::kNarrowBar:
      p.setPen(Qt::NoPen);
      p.setBrush(QColor(15, 23, 42));
      p.drawRect(QRectF(r.center().x() - 2.5, r.top(), 5.0, r.height()));
      break;
    case core::BlockShape::kSubsystem:
    case core::BlockShape::kModelReference:
      p.drawRect(r);
      p.drawRect(r.adjusted(3.5, 3.5, -3.5, -3.5));
      break;
    case core::BlockShape::kInBusElement:
    case core::BlockShape::kOutBusElement:
      p.drawRect(r.adjusted(0.0, 3.0, 0.0, -3.0));
      p.fillRect(QRectF(r.left() + 0.5, r.top() + 3.5, 5.0, r.height() - 7.0),
                 QColor(0, 114, 189));
      break;
    case core::BlockShape::kGoto:
    case core::BlockShape::kFrom:
      p.setBrush(QColor(239, 246, 255));
      p.drawRoundedRect(r.adjusted(0.0, 3.0, 0.0, -3.0), 4.0, 4.0);
      break;
    case core::BlockShape::kSumRect:
    case core::BlockShape::kStandardRect:
      p.drawRect(r);
      break;
  }

  core::CanvasBlockState vis;
  vis.kind = desc.kind;
  vis.shape = desc.shape;
  vis.domain = desc.default_domain;
  vis.main_parameter = desc.default_main_parameter;
  QFont body_font(QStringLiteral("Arial"), 8);
  p.setFont(body_font);
  if (desc.shape == core::BlockShape::kGainTriangle) {
    p.setPen(fg);
    p.drawText(QRectF(r.left() + 2.0, r.top(), r.width() * 0.55, r.height()),
               Qt::AlignCenter, QStringLiteral("K"));
  } else if (desc.shape == core::BlockShape::kSumCircle ||
             desc.shape == core::BlockShape::kSumRect) {
    p.setPen(fg);
    p.drawText(r, Qt::AlignCenter, QString::fromStdString(desc.default_main_parameter));
  } else if (desc.shape == core::BlockShape::kPill) {
    p.setPen(fg);
    p.drawText(r, Qt::AlignCenter, QString::fromStdString(desc.default_main_parameter));
  } else if (desc.shape == core::BlockShape::kGoto ||
             desc.shape == core::BlockShape::kFrom) {
    p.setPen(fg);
    p.drawText(r, Qt::AlignCenter, QStringLiteral("[A]"));
  } else {
    DrawBlockVectorSymbol(p, vis, r, fg, body_font, is_obstacle, theme);
  }

  p.setPen(Qt::NoPen);
  p.setBrush(desc.default_domain == core::PhysicalDomain::kNone
                 ? QColor(0, 114, 189)
                 : fg);
  for (int i = 0; i < desc.default_left_pins; ++i) {
    const double y =
        r.top() + (2.0 * i + 1.0) / (2.0 * desc.default_left_pins) * r.height();
    p.drawEllipse(QPointF(r.left(), y), 2.1, 2.1);
  }
  for (int i = 0; i < desc.default_right_pins; ++i) {
    const double y =
        r.top() + (2.0 * i + 1.0) / (2.0 * desc.default_right_pins) * r.height();
    p.drawEllipse(QPointF(r.right(), y), 2.1, 2.1);
  }
  for (int i = 0; i < desc.default_top_pins; ++i) {
    const double x =
        r.left() + (2.0 * i + 1.0) / (2.0 * desc.default_top_pins) * r.width();
    p.drawEllipse(QPointF(x, r.top()), 2.1, 2.1);
  }
  for (int i = 0; i < desc.default_bottom_pins; ++i) {
    const double x = r.left() +
                     (2.0 * i + 1.0) / (2.0 * desc.default_bottom_pins) * r.width();
    p.drawEllipse(QPointF(x, r.bottom()), 2.1, 2.1);
  }
  return img;
}

}  // namespace canvas::render
