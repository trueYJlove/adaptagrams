#ifndef LOCALROUTE_QT_DEMO_CANVAS_CURSORS_H_
#define LOCALROUTE_QT_DEMO_CANVAS_CURSORS_H_

#include <QCursor>

namespace canvas_cursors {

// Spec §5.1 custom cursor factories (constructed once and cached per thread).
const QCursor& PaintbrushCursor();
const QCursor& HollowCircleCursor();
const QCursor& ArrowPlusBoxCursor();

}  // namespace canvas_cursors

#endif  // LOCALROUTE_QT_DEMO_CANVAS_CURSORS_H_
