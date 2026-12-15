// Declares semantic block, signal, annotation, and net-grouping model types.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#ifndef LOCALROUTE_CANVAS_CORE_CANVAS_MODEL_H_
#define LOCALROUTE_CANVAS_CORE_CANVAS_MODEL_H_

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "localroute/local_route_solver.h"

namespace localroute {
class LocalOrthogonalRouter;
}

namespace canvas::core {

struct PageIdCounters {
  // 0 is absence, max is a hit-test sentinel; max-1 is the exhausted
  // next counter. Check by subtraction so even a bulk request cannot wrap.
  static constexpr bool CanAllocate(localroute::Id next,
                                    std::uint64_t count = 1) {
    constexpr auto end = std::numeric_limits<localroute::Id>::max() - 1;
    return next != 0 && next <= end && count <= end - next;
  }

  localroute::Id block = 1;
  localroute::Id connection = 1;
  localroute::Id annotation = 1;
  localroute::Id healing = 1;
};

enum class BlockShape {
  kStandardRect,
  kPill,
  kGainTriangle,
  kSumCircle,
  kSumRect,
  kNarrowBar,
  kSubsystem,
  kModelReference,
  kInBusElement,
  kOutBusElement,
  kGoto,
  kFrom,
  kBusbar,
};

enum class BlockKind {
  kGeneric,
  kConstant,
  kStringConstant,
  kGain,
  kSum,
  kInport,
  kOutport,
  kGoto,
  kFrom,
  kDataStoreRead,
  kDataStoreWrite,
  kScanString,
  kSubsystem,
  kModelReference,
  kBusCreator,
  kBusSelector,
  kInBusElement,
  kOutBusElement,
  kMux,
  kDemux,
  kUnitDelay,
  kScope,
  kPhysicalComponent,
  kObstacle,
  kBusbar,
};

enum class PortLabelMode {
  kFromPortIcon = 0,
  kFromPortBlockName = 1,
  kSignalName = 2,
  kNone = 3,
};

inline bool IsInlineValueBlockKind(BlockKind kind) {
  return kind == BlockKind::kConstant || kind == BlockKind::kStringConstant ||
         kind == BlockKind::kGain || kind == BlockKind::kGoto ||
         kind == BlockKind::kFrom || kind == BlockKind::kDataStoreRead ||
         kind == BlockKind::kDataStoreWrite || kind == BlockKind::kScanString;
}

inline bool IsSemanticShowNameShape(BlockShape shape) {
  return shape == BlockShape::kPill || shape == BlockShape::kSubsystem ||
         shape == BlockShape::kModelReference ||
         shape == BlockShape::kInBusElement ||
         shape == BlockShape::kOutBusElement || shape == BlockShape::kGoto ||
         shape == BlockShape::kFrom;
}

enum class NamePlacement { kAbove, kBelow, kLeft, kRight };

// Resolves the effective display side for a block's name label without mutating
// stored user preferences. When the default kBelow placement collides with a
// downward-exiting pin (kDown), relocates to a pin-free side (preferring kAbove
// when top is clear, then kRight, then kLeft).
inline NamePlacement ResolveEffectiveNamePlacement(
    NamePlacement stored, const std::vector<localroute::Pin>& pins) {
  if (stored != NamePlacement::kBelow || pins.empty()) {
    return stored;
  }
  bool has_up = false;
  bool has_down = false;
  bool has_left = false;
  bool has_right = false;
  for (const localroute::Pin& pin : pins) {
    if ((pin.dirs & localroute::kUp) != 0) has_up = true;
    if ((pin.dirs & localroute::kDown) != 0) has_down = true;
    if ((pin.dirs & localroute::kLeft) != 0) has_left = true;
    if ((pin.dirs & localroute::kRight) != 0) has_right = true;
  }
  if (!has_down) {
    return stored;
  }
  if (!has_up) {
    return NamePlacement::kAbove;
  }
  if (!has_right) {
    return NamePlacement::kRight;
  }
  if (!has_left) {
    return NamePlacement::kLeft;
  }
  return stored;
}

// Returns true when default kBelow fell back to kBelow on a 4-sided block with
// a centered bottom kDown pin, so renderers shift the label right of the pin.
inline bool ShouldOffsetBelowLabelFromDownPin(
    NamePlacement stored, const std::vector<localroute::Pin>& pins) {
  if (stored != NamePlacement::kBelow || pins.empty()) {
    return false;
  }
  if (ResolveEffectiveNamePlacement(stored, pins) != NamePlacement::kBelow) {
    return false;
  }
  for (const localroute::Pin& pin : pins) {
    if ((pin.dirs & localroute::kDown) != 0 && std::abs(pin.x - 0.5) <= 0.2) {
      return true;
    }
  }
  return false;
}

enum class SignalType {
  kScalar,
  kWide,
  kControl,
  kVariableSize,
  kVirtualBus,
  kNonvirtualBus,
  kArrayBus,
  kPhysical,
};

enum class PhysicalDomain {
  kNone,
  kElectrical,
  kMechanical,
  kThermal,
  kTwoPhase,
};

enum class BreakpointState { kNone, kEnabled, kDisabled, kInvalid };

enum class PortValueState {
  kNone,
  kNoData,
  kGround,
  kAction,
  kFunctionCall,
  kNotADataSignal,
  kMatrix,
  kEllipsis,
  kClickToAddSignals,
  kEmpty,
  kInaccessible,
  kNotUsed,
  kRemoved,
  kOptimized,
  kUnavailable,
};

std::string PortValueStateDisplayText(PortValueState state,
                                      const std::string& value_text);
bool PortValueStateIsMuted(PortValueState state);

enum class CanvasAnnotationKind { kArea, kMarkup, kNote, kImage };

struct PortElementLabel {
  localroute::Id pin_id = 0;
  std::string port_name;
  std::string element_name;
  bool expanded = true;

  bool operator==(const PortElementLabel& other) const {
    return pin_id == other.pin_id && port_name == other.port_name &&
           element_name == other.element_name && expanded == other.expanded;
  }
};

struct PreviewBlock {
  double x = 0.0;
  double y = 0.0;
  double width = 0.0;
  double height = 0.0;
  BlockShape shape = BlockShape::kStandardRect;
};

struct CanvasBlockState {
  std::string type_id;
  BlockKind kind = BlockKind::kGeneric;
  BlockShape shape = BlockShape::kStandardRect;
  std::string name;
  std::string main_parameter;
  std::string key_parameter_name;
  std::string overflow_placeholder;
  std::string sample_time;
  std::string tag;
  std::string font_family;
  int font_size = 10;
  std::vector<PortElementLabel> port_labels;
  std::vector<PreviewBlock> content_preview;
  std::vector<std::pair<localroute::Point, localroute::Point>>
      content_preview_wires;
  std::uint64_t z_order = 0;
  std::uint32_t foreground_color = 0;
  std::uint32_t fill_color = 0;
  std::uint32_t shadow_color = 0;
  std::uint32_t bus_port_color = 0xFF0072BD;
  PhysicalDomain domain = PhysicalDomain::kNone;
  PhysicalDomain secondary_domain = PhysicalDomain::kNone;
  std::unordered_map<localroute::Id, bool> physical_signal_pins;
  NamePlacement name_placement = NamePlacement::kBelow;
  PortLabelMode port_label_mode = PortLabelMode::kFromPortIcon;
  int quarter_turns = 0;
  bool flipped = false;
  bool generated_name = true;
  bool manually_renamed = false;
  bool force_show_name = false;
  bool force_hide_name = false;
  bool supports_inline_value = false;
  bool commented_out = false;
  bool commented_through = false;
  bool content_preview_enabled = true;
  bool shadow_enabled = true;
  bool show_shadow_accent = false;
  bool opaque_mask = false;
  bool has_mask = false;
  bool has_custom_mask_image = false;
  bool no_read_or_write = false;
  bool protected_or_unloaded_model = false;
  bool bus_compact_notation = false;
  bool test_point = false;
  bool edit_time_error = false;
  bool edit_time_warning = false;
  bool edit_time_suppressed = false;
  std::string edit_time_message;
  double voltage_level_kv = 0.0;
  localroute::Id substation_group_id = 0;
  bool busbar_auto_resize = true;

  bool IsGotoOrFrom() const {
    return kind == BlockKind::kGoto || kind == BlockKind::kFrom ||
           shape == BlockShape::kGoto || shape == BlockShape::kFrom;
  }

  const std::string& EffectiveTag() const {
    return tag.empty() ? main_parameter : tag;
  }

  // An explicit Goto/From parameter edit changes the matching key as well.
  // Deserialization and undo restore the exact stored pair, including old
  // files.
  void SetMainParameter(const std::string& value) {
    main_parameter = value;
    if (IsGotoOrFrom()) tag = value;
  }
};

inline bool IsBusbarVisual(const CanvasBlockState* vis) {
  return vis &&
         (vis->shape == BlockShape::kBusbar || vis->kind == BlockKind::kBusbar);
}

// Electrical modeling rule: two busbars must never be shorted by a zero-
// impedance direct wire (always separate via line, transformer, or breaker).
inline bool IsDirectBusbarToBusbarConnection(const CanvasBlockState* a,
                                             const CanvasBlockState* b) {
  return IsBusbarVisual(a) && IsBusbarVisual(b);
}

struct CanvasSignalState {
  std::uint64_t z_order = 0;
  SignalType type = SignalType::kScalar;
  PhysicalDomain domain = PhysicalDomain::kNone;
  BreakpointState breakpoint = BreakpointState::kNone;
  bool breakpoint_hit = false;
  PortValueState value_state = PortValueState::kNone;
  std::string name;
  std::string sample_time;
  std::string value_text;
  std::vector<std::pair<std::string, std::string>> bus_leaf_values;
  std::unordered_set<std::string> selected_bus_leaves;
  bool show_only_selected_leaves = false;
  std::vector<std::pair<std::string, double>> extra_labels;
  double label_t = 0.5;
  double label_dx = 0.0;
  double label_dy = -10.0;
  bool label_offset_custom = false;
  bool logged = false;
  bool test_point = false;
  bool simulation_value_visible = false;
  bool compatible = true;
  bool visible_name = false;
  bool compiler_preview_state = false;
  bool simulation_preview_state = false;
  bool is_diagonal_manual = false;
  int signal_dimension = 1;
};

// Computes effective screen-space (dx, dy) offset for a signal wire's name
// label. When the user has not customized the offset and the anchor sits on a
// vertical segment, shifts the label right (+6 px) and centers its baseline
// (+4 px) so the vertical wire never slices through the text.
inline std::pair<double, double> ResolveEffectiveSignalLabelOffset(
    const CanvasSignalState& sig,
    const std::vector<localroute::Point>& points) {
  if (sig.label_offset_custom || points.size() < 2) {
    return {sig.label_dx, sig.label_dy};
  }
  double total = 0.0;
  for (std::size_t i = 1; i < points.size(); ++i) {
    total += std::hypot(points[i].x - points[i - 1].x,
                        points[i].y - points[i - 1].y);
  }
  if (total <= 1e-6) {
    return {sig.label_dx, sig.label_dy};
  }
  const double clamped_t =
      (sig.label_t < 0.05) ? 0.05 : ((sig.label_t > 0.95) ? 0.95 : sig.label_t);
  double rem = total * clamped_t;
  bool on_vertical = false;
  for (std::size_t i = 1; i < points.size(); ++i) {
    const double dx = points[i].x - points[i - 1].x;
    const double dy = points[i].y - points[i - 1].y;
    const double len = std::hypot(dx, dy);
    if (rem <= len + 1e-6 && len > 1e-6) {
      on_vertical = std::abs(dy) > std::abs(dx);
      break;
    }
    rem -= len;
  }
  if (on_vertical) {
    return {6.0, 4.0};
  }
  return {sig.label_dx, sig.label_dy};
}

struct CanvasDanglingSignal {
  localroute::Id id = 0;
  localroute::Id attached_block_id = 0;
  localroute::Id attached_pin_id = 0;
  std::vector<localroute::Point> points;
  CanvasSignalState visual;
  std::uint64_t z_order = 0;
  bool attached_at_start = true;
  bool healing_prompt = false;
  bool is_output_free_end = true;
  bool is_branch_anchor = false;
};

struct HealingPair {
  localroute::Id id = 0;
  localroute::Id stub_in_id = 0;
  localroute::Id stub_out_id = 0;
  localroute::Id src_block = 0;
  localroute::Id src_pin = 0;
  localroute::Id dst_block = 0;
  localroute::Id dst_pin = 0;
  localroute::Point gap_center{0.0, 0.0};
  CanvasSignalState visual;
};

struct AnnotationConnector {
  localroute::Id id = 0;
  localroute::Id target_block_id = 0;
  localroute::Id target_area_id = 0;
  localroute::Point fallback_point{0.0, 0.0};
};

struct CanvasAnnotation {
  localroute::Id id = 0;
  CanvasAnnotationKind kind = CanvasAnnotationKind::kMarkup;
  localroute::Rect rect;
  std::string text;
  std::uint32_t color = 0;
  std::uint64_t z_order = 0;
  std::string font_family;
  int font_size = 10;
  bool rich_text_html = false;
  bool tex_enabled = false;
  std::string link_url;
  std::vector<AnnotationConnector> connectors;
};

struct Viewmark {
  std::string id;
  std::string name;
  bool is_model = false;
  bool dimmed = false;
  localroute::Id page_id = 0;
  std::vector<localroute::Id> navigation_stack;
  double zoom = 1.0;
  double pan_x = 0.0;
  double pan_y = 0.0;
  std::string thumbnail_png_base64;
};

struct ThemeConfig;

bool ShouldRenderContentPreview(const CanvasBlockState& block, double block_w,
                                double block_h, double zoom, int nesting_depth,
                                bool modern_theme_enabled,
                                const ThemeConfig& theme);

std::string ExpandTeXSymbols(const std::string& input);

class CanvasModel;

/// Assigns net keys per connector: control signals group by directed
/// `(src_block << 32) | src_pin`, whereas `SignalType::kPhysical` wires group
/// via undirected Union-Find over shared `(block_id, pin_id)` in the same
/// `PhysicalDomain` (never bridging across distinct pins of a component).
std::unordered_map<localroute::Id, std::uint64_t> BuildConnectionNetIds(
    const std::unordered_map<localroute::Id, localroute::Conn>& conns,
    const CanvasModel* model);

struct TraceState {
  bool active = false;
  bool trace_to_source = true;
  localroute::Id anchor_conn = 0;
  std::unordered_set<localroute::Id> traced_conns;
  std::unordered_set<localroute::Id> traced_blocks;
  std::vector<localroute::Id> candidate_conns;
  int active_candidate_idx = 0;
  std::unordered_set<localroute::Id> custom_conns;
};

struct HierarchyPage {
  std::string name;
  std::string mask_path;
  localroute::Id parent_subsystem_id = 0;
  std::vector<localroute::Id> block_ids;
  std::vector<CanvasAnnotation> annotations;
  double zoom = 1.0;
  double pan_x = 0.0;
  double pan_y = 0.0;
};

// Owns semantic block, signal, annotation, and hierarchy metadata separately
// from L0 router geometry so styling/labels evolve without perturbing routing.
class CanvasModel {
 public:
  CanvasBlockState& EnsureBlock(localroute::Id id, std::string default_name);
  CanvasSignalState& EnsureSignal(localroute::Id id);
  CanvasBlockState* FindBlock(localroute::Id id);
  const CanvasBlockState* FindBlock(localroute::Id id) const;
  CanvasSignalState* FindSignal(localroute::Id id);
  const CanvasSignalState* FindSignal(localroute::Id id) const;
  void RemoveBlock(localroute::Id id);
  void RemoveSignal(localroute::Id id);
  void Clear();
  std::string UniqueCopyName(const std::string& base) const;
  bool BlockShouldShowName(localroute::Id id, bool hovered,
                           bool selected) const;

  const std::unordered_map<localroute::Id, CanvasBlockState>& blocks() const {
    return blocks_;
  }
  const std::unordered_map<localroute::Id, CanvasSignalState>& signal_states()
      const {
    return signals_;
  }
  std::vector<CanvasAnnotation>& annotations() { return annotations_; }
  const std::vector<CanvasAnnotation>& annotations() const {
    return annotations_;
  }
  std::vector<HierarchyPage>& hierarchy() { return hierarchy_; }
  const std::vector<HierarchyPage>& hierarchy() const { return hierarchy_; }
  std::vector<CanvasDanglingSignal>& dangling_signals() {
    return dangling_signals_;
  }
  const std::vector<CanvasDanglingSignal>& dangling_signals() const {
    return dangling_signals_;
  }
  std::vector<HealingPair>& healing_pairs() { return healing_pairs_; }
  const std::vector<HealingPair>& healing_pairs() const {
    return healing_pairs_;
  }
  std::vector<Viewmark>& viewmarks() { return viewmarks_; }
  const std::vector<Viewmark>& viewmarks() const { return viewmarks_; }

  void AddDanglingSignal(CanvasDanglingSignal signal);
  void RemoveDanglingSignal(localroute::Id id);
  void ClearHealingPrompts();
  std::uint64_t NextZOrder() { return next_z_order_++; }
  void RestoreZOrder();
  // Recover the high-water marks from an imported page. Only the temporary
  // model may be modified (legacy nested annotation ID normalization).
  bool RecoverPageIds(const localroute::LocalOrthogonalRouter& router,
                      PageIdCounters* next, std::string* error);

  bool show_signal_dimensions() const { return show_signal_dimensions_; }
  void set_show_signal_dimensions(bool show) { show_signal_dimensions_ = show; }
  bool hide_automatic_block_names() const {
    return hide_automatic_block_names_;
  }
  void set_hide_automatic_block_names(bool hide) {
    hide_automatic_block_names_ = hide;
  }

 private:
  std::unordered_map<localroute::Id, CanvasBlockState> blocks_;
  std::unordered_map<localroute::Id, CanvasSignalState> signals_;
  std::vector<CanvasAnnotation> annotations_;
  std::vector<HierarchyPage> hierarchy_;
  std::vector<CanvasDanglingSignal> dangling_signals_;
  std::vector<HealingPair> healing_pairs_;
  std::vector<Viewmark> viewmarks_;
  bool show_signal_dimensions_ = false;
  bool hide_automatic_block_names_ = true;
  std::uint64_t next_z_order_ = 1;
};

// One page, one additive copy operation. Allocate reserves a name immediately;
// edits, deletes and undo start a new batch from the current model.
class CopyNameBatch {
 public:
  explicit CopyNameBatch(const CanvasModel& model) : model_(model) {}
  std::string Allocate(const std::string& base);
  // Account for a name assigned by an external fallback, without renaming it.
  void Include(const std::string& name) { used_.insert(name); }

 private:
  bool TryReserve(const std::string& name);

  const CanvasModel& model_;
  int probes_until_index_ = 8;
  std::unordered_set<std::string> used_;
  std::unordered_map<std::string, std::uint64_t> last_suffix_;
};

}  // namespace canvas::core

#endif  // LOCALROUTE_CANVAS_CORE_CANVAS_MODEL_H_
