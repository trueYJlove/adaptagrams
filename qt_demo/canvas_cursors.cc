#include "canvas_cursors.h"

#include <QPainter>
#include <QPixmap>
#include <QPolygon>

namespace canvas_cursors {

const QCursor& PaintbrushCursor() {
  static const QCursor cursor = []() {
    QPixmap pix(24, 24);
    pix.fill(Qt::transparent);
    QPainter p(&pix);
    p.setRenderHint(QPainter::Antialiasing, true);

    // Handle (diagonal brush shaft)
    p.setPen(QPen(QColor(30, 41, 59), 1.4));
    p.setBrush(QColor(217, 119, 6));
    const QPolygonF handle({QPointF(19.5, 2.5), QPointF(21.5, 4.5),
                            QPointF(12.5, 13.5), QPointF(10.5, 11.5)});
    p.drawPolygon(handle);

    // Metal ferrule
    p.setBrush(QColor(148, 163, 184));
    const QPolygonF ferrule({QPointF(10.5, 11.5), QPointF(12.5, 13.5),
                             QPointF(10.0, 16.0), QPointF(8.0, 14.0)});
    p.drawPolygon(ferrule);

    // Bristle tip (with blue paint accent)
    p.setBrush(QColor(0, 114, 189));
    const QPolygonF tip({QPointF(8.0, 14.0), QPointF(10.0, 16.0),
                         QPointF(6.5, 19.5), QPointF(3.0, 20.5),
                         QPointF(4.5, 17.0)});
    p.drawPolygon(tip);
    return QCursor(pix, 3, 20);
  }();
  return cursor;
}

const QCursor& HollowCircleCursor() {
  static const QCursor cursor = []() {
    QPixmap pix(20, 20);
    pix.fill(Qt::transparent);
    QPainter p(&pix);
    p.setRenderHint(QPainter::Antialiasing, true);
    p.setPen(QPen(Qt::white, 3.0));
    p.setBrush(Qt::NoBrush);
    p.drawEllipse(QPointF(10.0, 10.0), 5.5, 5.5);
    p.setPen(QPen(QColor(0, 114, 189), 1.8));
    p.drawEllipse(QPointF(10.0, 10.0), 5.5, 5.5);
    return QCursor(pix, 10, 10);
  }();
  return cursor;
}

const QCursor& ArrowPlusBoxCursor() {
  static const QCursor cursor = []() {
    QPixmap pix(24, 24);
    pix.fill(Qt::transparent);
    QPainter p(&pix);
    p.setRenderHint(QPainter::Antialiasing, true);

    // Standard crisp pointer arrow at top-left
    const QPolygonF arrow({QPointF(2.0, 2.0), QPointF(2.0, 15.0),
                           QPointF(5.5, 12.0), QPointF(8.0, 17.5),
                           QPointF(10.0, 16.5), QPointF(7.5, 11.2),
                           QPointF(11.5, 11.0)});
    p.setPen(QPen(Qt::black, 1.2, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    p.setBrush(Qt::white);
    p.drawPolygon(arrow);

    // Boxed '+' badge at bottom-right
    const QRectF box(12.5, 12.5, 9.5, 9.5);
    p.setPen(QPen(QColor(0, 114, 189), 1.2));
    p.setBrush(Qt::white);
    p.drawRect(box);
    p.setPen(QPen(QColor(0, 114, 189), 1.6));
    p.drawLine(QPointF(17.25, 14.5), QPointF(17.25, 20.0));
    p.drawLine(QPointF(14.5, 17.25), QPointF(20.0, 17.25));
    return QCursor(pix, 2, 2);
  }();
  return cursor;
}

}  // namespace canvas_cursors
