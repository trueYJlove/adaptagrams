// Custom cursor pixmap rendering and thread-local cursor cache.
// Builds Paintbrush, HollowCircle, and ArrowPlusBox cursors on demand.
// See docs/guide/14_canvas_widgets_and_app.md

#include "canvas_cursors.h"

#include <QCoreApplication>
#include <QGuiApplication>
#include <QObject>
#include <QPainter>
#include <QPixmap>
#include <QPointer>
#include <QPolygon>
#include <QScreen>
#include <algorithm>
#include <cmath>

#include "canvas/core/theme_config.h"

using namespace canvas::core;

namespace canvas_cursors {
namespace {

double CurrentDpr() {
  if (QScreen* screen = QGuiApplication::primaryScreen()) {
    return std::max(1.0, screen->devicePixelRatio());
  }
  return 1.0;
}

class CursorCache final : public QObject {
 public:
  explicit CursorCache(QObject* parent = nullptr) : QObject(parent) {
    InitPaintbrush();
    InitHollowCircle();
    InitArrowPlusBox();
  }

  QCursor paintbrush;
  QCursor hollow_circle;
  QCursor arrow_plus_box;

 private:
  void InitPaintbrush() {
    const double dpr = CurrentDpr();
    QPixmap pix(static_cast<int>(std::ceil(24.0 * dpr)),
                static_cast<int>(std::ceil(24.0 * dpr)));
    pix.setDevicePixelRatio(dpr);
    pix.fill(Qt::transparent);
    QPainter p(&pix);
    p.setRenderHint(QPainter::Antialiasing, true);

    p.setPen(QPen(QColor(30, 41, 59), 1.4));
    p.setBrush(QColor(217, 119, 6));
    const QPolygonF handle({QPointF(19.5, 2.5), QPointF(21.5, 4.5),
                            QPointF(12.5, 13.5), QPointF(10.5, 11.5)});
    p.drawPolygon(handle);

    p.setBrush(QColor(148, 163, 184));
    const QPolygonF ferrule({QPointF(10.5, 11.5), QPointF(12.5, 13.5),
                             QPointF(10.0, 16.0), QPointF(8.0, 14.0)});
    p.drawPolygon(ferrule);

    p.setBrush(QColor::fromRgba(static_cast<QRgb>(ThemeTokens::kReference)));
    const QPolygonF tip({QPointF(8.0, 14.0), QPointF(10.0, 16.0),
                         QPointF(6.5, 19.5), QPointF(3.0, 20.5),
                         QPointF(4.5, 17.0)});
    p.drawPolygon(tip);
    paintbrush = QCursor(pix, 3, 20);
  }

  void InitHollowCircle() {
    const double dpr = CurrentDpr();
    QPixmap pix(static_cast<int>(std::ceil(20.0 * dpr)),
                static_cast<int>(std::ceil(20.0 * dpr)));
    pix.setDevicePixelRatio(dpr);
    pix.fill(Qt::transparent);
    QPainter p(&pix);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setPen(QPen(Qt::white, 3.0));
    p.setBrush(Qt::NoBrush);
    p.drawEllipse(QPointF(10.0, 10.0), 5.5, 5.5);
    p.setPen(QPen(QColor::fromRgba(static_cast<QRgb>(ThemeTokens::kReference)),
                  1.8));
    p.drawEllipse(QPointF(10.0, 10.0), 5.5, 5.5);
    hollow_circle = QCursor(pix, 10, 10);
  }

  void InitArrowPlusBox() {
    const double dpr = CurrentDpr();
    QPixmap pix(static_cast<int>(std::ceil(24.0 * dpr)),
                static_cast<int>(std::ceil(24.0 * dpr)));
    pix.setDevicePixelRatio(dpr);
    pix.fill(Qt::transparent);
    QPainter p(&pix);
    p.setRenderHint(QPainter::Antialiasing, true);

    const QPolygonF arrow({QPointF(2.0, 2.0), QPointF(2.0, 15.0),
                           QPointF(5.5, 12.0), QPointF(8.0, 17.5),
                           QPointF(10.0, 16.5), QPointF(7.5, 11.2),
                           QPointF(11.5, 11.0)});
    p.setPen(QPen(Qt::black, 1.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.setBrush(Qt::white);
    p.drawPolygon(arrow);

    const QColor ref =
        QColor::fromRgba(static_cast<QRgb>(ThemeTokens::kReference));
    const QRectF box(12.5, 12.5, 9.5, 9.5);
    p.setPen(QPen(ref, 1.2));
    p.setBrush(Qt::white);
    p.drawRect(box);
    p.setPen(QPen(ref, 1.6));
    p.drawLine(QPointF(17.25, 14.5), QPointF(17.25, 20.0));
    p.drawLine(QPointF(14.5, 17.25), QPointF(20.0, 17.25));
    arrow_plus_box = QCursor(pix, 2, 2);
  }
};

const CursorCache& GetCache() {
  static QPointer<CursorCache> cache;
  static const QCursor* fallback = nullptr;
  (void)fallback;
  if (!cache) {
    cache = new CursorCache(QCoreApplication::instance());
  }
  return *cache;
}

}  // namespace

const QCursor& PaintbrushCursor() { return GetCache().paintbrush; }

const QCursor& HollowCircleCursor() { return GetCache().hollow_circle; }

const QCursor& ArrowPlusBoxCursor() { return GetCache().arrow_plus_box; }

}  // namespace canvas_cursors
