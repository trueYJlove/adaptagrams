// Custom cursor factory declarations for CanvasWidget interaction modes.
// Returns cached QCursor instances for format painter and wiring states.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_CANVAS_CURSORS_H_
#define LOCALROUTE_CANVAS_WIDGETS_CANVAS_CURSORS_H_

#include <QCursor>

namespace canvas_cursors {

// Spec §5.1 custom cursor factories (constructed once and cached per thread).
const QCursor& PaintbrushCursor();
const QCursor& HollowCircleCursor();
const QCursor& ArrowPlusBoxCursor();

}  // namespace canvas_cursors

#endif  // LOCALROUTE_CANVAS_WIDGETS_CANVAS_CURSORS_H_
