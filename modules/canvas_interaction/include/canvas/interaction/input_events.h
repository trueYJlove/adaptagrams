// Declares widget-free PointerEvent, WheelEvent, KeyEvent, and CursorShape.
// Layer: L2 canvas_interaction (Qt5::Gui only; zero QtWidgets dependencies).
// See docs/guide/13_canvas_interaction.md

#ifndef LOCALROUTE_CANVAS_INTERACTION_INPUT_EVENTS_H_
#define LOCALROUTE_CANVAS_INTERACTION_INPUT_EVENTS_H_

#include <QPointF>
#include <cstdint>

namespace canvas::interaction {

enum class MouseButton {
  kNone = 0,
  kLeft = 1,
  kRight = 2,
  kMiddle = 3,
};

enum KeyMod : std::uint32_t {
  kModNone = 0,
  kModShift = 1u << 0,
  kModControl = 1u << 1,
  kModAlt = 1u << 2,
};

enum class CursorShape {
  kArrow = 0,
  kOpenHand,
  kClosedHand,
  kCrosshair,
  kSizeFDiag,
  kSizeBDiag,
  kSizeAll,
  kPointingHand,
};

struct PointerEvent {
  QPointF screen_pos;
  QPointF world_pos;
  MouseButton button = MouseButton::kNone;
  std::uint32_t buttons_mask = 0;
  std::uint32_t modifiers = kModNone;
  std::int64_t timestamp_ms = 0;
};

struct WheelEvent {
  QPointF screen_pos;
  QPointF world_pos;
  int delta_y = 0;
  std::uint32_t modifiers = kModNone;
};

struct KeyEvent {
  int key = 0;
  std::uint32_t modifiers = kModNone;
  bool is_auto_repeat = false;
  std::int64_t timestamp_ms = 0;
};

}  // namespace canvas::interaction

#endif  // LOCALROUTE_CANVAS_INTERACTION_INPUT_EVENTS_H_
