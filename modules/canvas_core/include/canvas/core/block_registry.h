// Declares BlockDescriptor and BlockRegistry for semantic block catalog lookup.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#ifndef LOCALROUTE_CANVAS_CORE_BLOCK_REGISTRY_H_
#define LOCALROUTE_CANVAS_CORE_BLOCK_REGISTRY_H_

#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>

#include "canvas/core/canvas_model.h"

namespace canvas::core {

/// Immutable catalog metadata describing one semantic block type.
struct BlockDescriptor {
  std::string type_id;
  BlockKind kind = BlockKind::kGeneric;
  std::string display_name;
  std::string category;
  std::string library_path;
  std::string description;
  BlockShape shape = BlockShape::kStandardRect;
  std::string default_block_name;
  std::string default_main_parameter;
  double default_width = 100.0;
  double default_height = 60.0;
  int default_left_pins = 1;
  int default_right_pins = 1;
  int default_top_pins = 0;
  int default_bottom_pins = 0;
  PhysicalDomain default_domain = PhysicalDomain::kNone;
  bool supports_inline_value = false;
  std::string key_parameter_name;
  std::string overflow_placeholder;
  bool supports_dynamic_input_edge = false;
  bool supports_bus_edge_picker = false;
  bool supports_tear_off = false;
  bool supports_content_preview = false;
  std::vector<localroute::Id> default_physical_signal_pin_ids;
};

/// Single-source-of-truth registry of built-in and extension block descriptors.
// Process-wide catalog mapping type_id to default geometry, pins, and domain
// so palette creation, rendering, and serialization share one source of truth.
class BlockRegistry {
 public:
  static const BlockRegistry& Default();

  void RegisterBuiltinBlocks();
  void RegisterDescriptor(BlockDescriptor desc);

  const BlockDescriptor* FindByTypeId(const std::string& type_id) const;
  const BlockDescriptor* FindBestMatch(
      BlockShape shape, const std::string& display_or_block_name) const;
  const std::vector<BlockDescriptor>& All() const { return descriptors_; }
  std::vector<const BlockDescriptor*> Search(const std::string& query) const;

 private:
  std::vector<BlockDescriptor> descriptors_;
  std::unordered_map<std::string, std::size_t> index_by_type_id_;
};

}  // namespace canvas::core

#endif  // LOCALROUTE_CANVAS_CORE_BLOCK_REGISTRY_H_
