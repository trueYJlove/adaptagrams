// POD record definitions for the embedded 1338-node real-grid preset.
// Declares RealGridBlockSpec, RealGridPinSpec, and RealGridEdgeSpec.
// See docs/guide/14_canvas_widgets_and_app.md

#pragma once

#include <cstddef>
#include <cstdint>

namespace canvas_widget_detail {

// Extracted 1:1 from external provincial power-grid model
// (1,338 functional blocks: 426 stations/subsystems, 699 PI-section lines,
// 204 line subsystems, 9 transformers; 3,650 pins; 1,825 physical wires).
struct RealGridBlockSpec {
  std::uint8_t kind;  // 0=station_sub, 1=pi_line, 2=line_sub, 3=xfmr
  std::uint16_t width;
  std::uint16_t height;
  std::uint16_t kv;
  std::uint16_t pin_start;
  std::uint8_t pin_count;
  const char* name;
};

struct RealGridPinSpec {
  std::uint8_t side;        // 0=Left, 1=Right, 2=Up, 3=Down
  std::uint16_t frac_milli; // [60..940] along pin edge
  const char* label;
};

struct RealGridEdgeSpec {
  std::uint16_t src_idx;
  std::uint8_t src_pin_idx;
  std::uint16_t dst_idx;
  std::uint8_t dst_pin_idx;
};

extern const RealGridBlockSpec kRealGridBlocks[];
extern const std::size_t kRealGridBlockCount;
extern const RealGridPinSpec kRealGridPins[];
extern const std::size_t kRealGridPinCount;
extern const RealGridEdgeSpec kRealGridEdges[];
extern const std::size_t kRealGridEdgeCount;

}  // namespace canvas_widget_detail
