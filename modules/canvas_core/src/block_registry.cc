// Implements built-in block catalog registration and ranked fuzzy lookup.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#include "canvas/core/block_registry.h"

#include <algorithm>
#include <cctype>
#include <utility>

namespace canvas::core {
namespace {

std::string ToLowerAscii(const std::string& s) {
  std::string out = s;
  for (char& ch : out) {
    ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
  }
  return out;
}

bool ContainsAscii(const std::string& haystack_lower,
                   const std::string& needle_lower) {
  return !needle_lower.empty() &&
         haystack_lower.find(needle_lower) != std::string::npos;
}

}  // namespace

const BlockRegistry& BlockRegistry::Default() {
  static const BlockRegistry* const kDefaultRegistry = []() {
    auto* reg = new BlockRegistry();
    reg->RegisterBuiltinBlocks();
    return reg;
  }();
  return *kDefaultRegistry;
}

void BlockRegistry::RegisterDescriptor(BlockDescriptor desc) {
  if (desc.type_id.empty()) {
    return;
  }
  const auto it = index_by_type_id_.find(desc.type_id);
  if (it != index_by_type_id_.end()) {
    descriptors_[it->second] = std::move(desc);
    return;
  }
  index_by_type_id_.emplace(desc.type_id, descriptors_.size());
  descriptors_.push_back(std::move(desc));
}

const BlockDescriptor* BlockRegistry::FindByTypeId(
    const std::string& type_id) const {
  const auto it = index_by_type_id_.find(type_id);
  if (it == index_by_type_id_.end()) {
    return nullptr;
  }
  return &descriptors_[it->second];
}

const BlockDescriptor* BlockRegistry::FindBestMatch(
    BlockShape shape, const std::string& display_or_block_name) const {
  const std::string key = ToLowerAscii(display_or_block_name);
  if (!key.empty()) {
    for (const BlockDescriptor& desc : descriptors_) {
      if (desc.shape == shape &&
          (ToLowerAscii(desc.display_name) == key ||
           ToLowerAscii(desc.default_block_name) == key)) {
        return &desc;
      }
    }
    for (const BlockDescriptor& desc : descriptors_) {
      if (ToLowerAscii(desc.display_name) == key ||
          ToLowerAscii(desc.default_block_name) == key) {
        return &desc;
      }
    }
  }
  for (const BlockDescriptor& desc : descriptors_) {
    if (desc.shape == shape) {
      return &desc;
    }
  }
  return nullptr;
}

std::vector<const BlockDescriptor*> BlockRegistry::Search(
    const std::string& query) const {
  std::string q = ToLowerAscii(query);
  while (!q.empty() && std::isspace(static_cast<unsigned char>(q.front()))) {
    q.erase(q.begin());
  }
  while (!q.empty() && std::isspace(static_cast<unsigned char>(q.back()))) {
    q.pop_back();
  }
  if (q.empty()) {
    std::vector<const BlockDescriptor*> all;
    all.reserve(descriptors_.size());
    for (const BlockDescriptor& desc : descriptors_) {
      all.push_back(&desc);
    }
    return all;
  }

  struct RankedMatch {
    int rank = 0;
    std::size_t order = 0;
    const BlockDescriptor* desc = nullptr;
  };
  std::vector<RankedMatch> matches;
  for (std::size_t i = 0; i < descriptors_.size(); ++i) {
    const BlockDescriptor& d = descriptors_[i];
    const std::string name_l = ToLowerAscii(d.display_name);
    const std::string block_l = ToLowerAscii(d.default_block_name);
    const std::string type_l = ToLowerAscii(d.type_id);
    const std::string cat_l = ToLowerAscii(d.category);
    const std::string path_l = ToLowerAscii(d.library_path);
    const std::string desc_l = ToLowerAscii(d.description);

    int rank = -1;
    if (name_l == q || block_l == q) {
      rank = 0;
    } else if (name_l.rfind(q, 0) == 0 || block_l.rfind(q, 0) == 0 ||
               type_l.rfind(q, 0) == 0) {
      rank = 1;
    } else if (ContainsAscii(name_l, q) || ContainsAscii(block_l, q) ||
               ContainsAscii(type_l, q)) {
      rank = 2;
    } else if (ContainsAscii(cat_l, q) || ContainsAscii(path_l, q)) {
      rank = 3;
    } else if (ContainsAscii(desc_l, q)) {
      rank = 4;
    }
    if (rank >= 0) {
      matches.push_back({rank, i, &d});
    }
  }

  std::sort(matches.begin(), matches.end(),
            [](const RankedMatch& a, const RankedMatch& b) {
              if (a.rank != b.rank) {
                return a.rank < b.rank;
              }
              return a.order < b.order;
            });

  std::vector<const BlockDescriptor*> result;
  result.reserve(matches.size());
  for (const RankedMatch& m : matches) {
    result.push_back(m.desc);
  }
  return result;
}

void BlockRegistry::RegisterBuiltinBlocks() {
  RegisterDescriptor(
      {"builtin.basic.block", BlockKind::kGeneric, "Basic Block", "Basic",
       "Commonly Used Blocks/Basic Block",
       "Generic block with 1 input and 1 output port.",
       BlockShape::kStandardRect, "Block", "", 100.0, 60.0, 1, 1, 0, 0,
       PhysicalDomain::kNone, false, "", "", false, false, false, false, {}});

  RegisterDescriptor(
      {"builtin.math.gain", BlockKind::kGain, "Gain", "Math",
       "Commonly Used Blocks/Math Operations/Gain",
       "Multiply input by gain value K (1 input, 1 output).",
       BlockShape::kGainTriangle, "Gain", "K", 48.0, 44.0, 1, 1, 0, 0,
       PhysicalDomain::kNone, true, "Gain", "-K-", false, false, false, false, {}});

  RegisterDescriptor(
      {"builtin.math.sum_circle", BlockKind::kSum, "Sum (Circle)", "Math",
       "Commonly Used Blocks/Math Operations/Sum",
       "Add or subtract inputs (++ or +-) in circular layout.",
       BlockShape::kSumCircle, "Sum", "+-", 48.0, 48.0, 2, 1, 0, 0,
       PhysicalDomain::kNone, false, "Inputs", "", true, false, false, false, {}});

  RegisterDescriptor(
      {"builtin.math.sum_rect", BlockKind::kSum, "Sum (Rect)", "Math",
       "Math Operations/Sum (Rectangular)",
       "Add or subtract inputs (++) in rectangular bar layout.",
       BlockShape::kSumRect, "Sum", "++", 48.0, 48.0, 2, 1, 0, 0,
       PhysicalDomain::kNone, false, "Inputs", "", true, false, false, false, {}});

  RegisterDescriptor(
      {"builtin.sources.constant", BlockKind::kConstant, "Constant", "Sources",
       "Commonly Used Blocks/Sources/Constant",
       "Generate a constant numeric or vector value.",
       BlockShape::kStandardRect, "Constant", "1", 60.0, 42.0, 0, 1, 0, 0,
       PhysicalDomain::kNone, true, "Value", "-C-", false, false, false, false, {}});

  RegisterDescriptor(
      {"builtin.sources.step", BlockKind::kGeneric, "Step", "Sources",
       "Commonly Used Blocks/Sources/Step",
       "Generate a step change at a specified time.",
       BlockShape::kStandardRect, "Step", "", 56.0, 42.0, 0, 1, 0, 0,
       PhysicalDomain::kNone, false, "", "", false, false, false, false, {}});

  RegisterDescriptor(
      {"builtin.sources.pulse", BlockKind::kGeneric, "Pulse Generator",
       "Sources", "Commonly Used Blocks/Sources/Pulse Generator",
       "Generate square wave pulses at regular intervals.",
       BlockShape::kStandardRect, "Pulse", "", 56.0, 42.0, 0, 1, 0, 0,
       PhysicalDomain::kNone, false, "", "", false, false, false, false, {}});

  RegisterDescriptor(
      {"builtin.strings.constant", BlockKind::kStringConstant,
       "String Constant", "Strings", "String Operations/String Constant",
       "Generate a constant string signal value.", BlockShape::kStandardRect,
       "String Constant", "\"str\"", 72.0, 42.0, 0, 1, 0, 0,
       PhysicalDomain::kNone, true, "String", "-S-", false, false, false,
       false, {}});

  RegisterDescriptor(
      {"builtin.strings.scan", BlockKind::kScanString, "Scan String", "Strings",
       "String Operations/Scan String",
       "Parse formatted tokens from an input string signal.",
       BlockShape::kStandardRect, "Scan String", "%d", 88.0, 46.0, 1, 1, 0, 0,
       PhysicalDomain::kNone, true, "Format", "-%-", false, false, false,
       false, {}});

  RegisterDescriptor(
      {"builtin.routing.mux", BlockKind::kMux, "Mux", "Signal Routing",
       "Commonly Used Blocks/Signal Routing/Mux",
       "Combine scalar signals into a vector or virtual bus.",
       BlockShape::kNarrowBar, "Mux", "", 5.0, 72.0, 2, 1, 0, 0,
       PhysicalDomain::kNone, false, "", "", true, false, false, false, {}});

  RegisterDescriptor(
      {"builtin.routing.demux", BlockKind::kDemux, "Demux", "Signal Routing",
       "Commonly Used Blocks/Signal Routing/Demux",
       "Extract components of a vector signal.", BlockShape::kNarrowBar, "Demux",
       "", 5.0, 72.0, 1, 2, 0, 0, PhysicalDomain::kNone, false, "", "", false,
       false, false, false, {}});

  RegisterDescriptor(
      {"builtin.routing.bus_creator", BlockKind::kBusCreator, "Bus Creator",
       "Signal Routing", "Signal Routing/Bus Creator",
       "Create a composite bus signal from input elements.",
       BlockShape::kNarrowBar, "Bus Creator", "", 7.0, 72.0, 2, 1, 0, 0,
       PhysicalDomain::kNone, false, "", "", true, false, false, false, {}});

  RegisterDescriptor(
      {"builtin.routing.bus_selector", BlockKind::kBusSelector, "Bus Selector",
       "Signal Routing", "Signal Routing/Bus Selector",
       "Select named elements from an incoming bus.", BlockShape::kNarrowBar,
       "Bus Selector", "", 7.0, 72.0, 1, 2, 0, 0, PhysicalDomain::kNone, false,
       "", "", false, true, false, false, {}});

  RegisterDescriptor(
      {"builtin.routing.goto", BlockKind::kGoto, "Goto", "Signal Routing",
       "Signal Routing/Goto",
       "Pass signal to matching From blocks without wires.",
       BlockShape::kGoto, "Goto", "A", 78.0, 36.0, 1, 0, 0, 0,
       PhysicalDomain::kNone, true, "GotoTag", "-A-", false, false, true,
       false, {}});

  RegisterDescriptor(
      {"builtin.routing.from", BlockKind::kFrom, "From", "Signal Routing",
       "Signal Routing/From", "Receive signal from matching Goto block.",
       BlockShape::kFrom, "From", "A", 78.0, 36.0, 0, 1, 0, 0,
       PhysicalDomain::kNone, true, "GotoTag", "-A-", false, false, true,
       false, {}});

  RegisterDescriptor(
      {"builtin.routing.data_store_read", BlockKind::kDataStoreRead,
       "Data Store Read", "Signal Routing", "Signal Routing/Data Store Read",
       "Read values from the named data store memory.",
       BlockShape::kStandardRect, "Data Store Read", "A", 78.0, 42.0, 0, 1, 0,
       0, PhysicalDomain::kNone, true, "DataStoreName", "-A-", false, false,
       false, false, {}});

  RegisterDescriptor(
      {"builtin.routing.data_store_write", BlockKind::kDataStoreWrite,
       "Data Store Write", "Signal Routing", "Signal Routing/Data Store Write",
       "Write values to the named data store memory.",
       BlockShape::kStandardRect, "Data Store Write", "A", 78.0, 42.0, 1, 0, 0,
       0, PhysicalDomain::kNone, true, "DataStoreName", "-A-", false, false,
       false, false, {}});

  RegisterDescriptor(
      {"builtin.ports.subsystem", BlockKind::kSubsystem, "Subsystem",
       "Ports & Subsystems", "Ports & Subsystems/Subsystem",
       "Group blocks into a hierarchical subsystem.", BlockShape::kSubsystem,
       "Subsystem", "", 120.0, 76.0, 1, 1, 0, 0, PhysicalDomain::kNone, false,
       "", "", false, false, false, true, {}});

  RegisterDescriptor(
      {"builtin.ports.model_reference", BlockKind::kModelReference,
       "Model Reference", "Ports & Subsystems", "Ports & Subsystems/Model",
       "Reference another model with content preview.",
       BlockShape::kModelReference, "Model", "", 120.0, 76.0, 1, 1, 0, 0,
       PhysicalDomain::kNone, false, "", "", false, false, false, true, {}});

  RegisterDescriptor(
      {"builtin.ports.inport", BlockKind::kInport, "Inport", "Sources / Ports",
       "Ports & Subsystems/Inport",
       "Provide an input port for a subsystem or model.", BlockShape::kPill,
       "Inport", "1", 44.0, 28.0, 0, 1, 0, 0, PhysicalDomain::kNone, false,
       "Port", "", false, false, false, false, {}});

  RegisterDescriptor(
      {"builtin.ports.outport", BlockKind::kOutport, "Outport", "Sinks / Ports",
       "Ports & Subsystems/Outport",
       "Provide an output port for a subsystem or model.", BlockShape::kPill,
       "Outport", "1", 44.0, 28.0, 1, 0, 0, 0, PhysicalDomain::kNone, false,
       "Port", "", false, false, false, false, {}});

  RegisterDescriptor(
      {"builtin.ports.in_bus_element", BlockKind::kInBusElement,
       "In Bus Element", "Ports & Subsystems",
       "Ports & Subsystems/In Bus Element",
       "Select a bus element at subsystem input.", BlockShape::kInBusElement,
       "In Bus Element", "Bus.sig", 118.0, 34.0, 0, 1, 0, 0,
       PhysicalDomain::kNone, false, "Element", "", false, false, false,
       false, {}});

  RegisterDescriptor(
      {"builtin.ports.out_bus_element", BlockKind::kOutBusElement,
       "Out Bus Element", "Ports & Subsystems",
       "Ports & Subsystems/Out Bus Element",
       "Assign a bus element at subsystem output.", BlockShape::kOutBusElement,
       "Out Bus Element", "Bus.sig", 118.0, 34.0, 1, 0, 0, 0,
       PhysicalDomain::kNone, false, "Element", "", false, false, false,
       false, {}});

  RegisterDescriptor(
      {"builtin.discrete.unit_delay", BlockKind::kUnitDelay, "Unit Delay",
       "Discrete", "Discrete/Unit Delay",
       "Sample and hold with one sample period delay.",
       BlockShape::kStandardRect, "Unit Delay", "1/z", 76.0, 48.0, 1, 1, 0, 0,
       PhysicalDomain::kNone, false, "", "", false, false, false, false, {}});

  RegisterDescriptor(
      {"builtin.sinks.scope", BlockKind::kScope, "Scope", "Sinks",
       "Sinks/Scope", "Display signals generated during simulation.",
       BlockShape::kStandardRect, "Scope", "", 64.0, 48.0, 1, 0, 0, 0,
       PhysicalDomain::kNone, false, "", "", false, false, false, false, {}});

  RegisterDescriptor(
      {"builtin.physical.resistor", BlockKind::kPhysicalComponent,
       "Resistor", "Electrical",
       "Electrical/Resistor",
       "Acausal electrical domain resistor with conserving ports.",
       BlockShape::kStandardRect, "Resistor", "R", 68.0, 42.0, 1, 1, 0, 0,
       PhysicalDomain::kElectrical, false, "R", "", false, false, false,
       false, {}});

  RegisterDescriptor(
      {"builtin.electrical.inductor", BlockKind::kPhysicalComponent,
       "Inductor", "Electrical",
       "Electrical/Inductor",
       "Acausal electrical domain inductor with conserving ports.",
       BlockShape::kStandardRect, "Inductor", "L", 68.0, 42.0, 1, 1, 0, 0,
       PhysicalDomain::kElectrical, false, "L", "", false, false, false,
       false, {}});

  RegisterDescriptor(
      {"builtin.electrical.diode", BlockKind::kPhysicalComponent,
       "Diode", "Electrical",
       "Electrical/Diode",
       "Electrical diode with left anode and right cathode conserving ports.",
       BlockShape::kStandardRect, "Diode", "D", 64.0, 42.0, 1, 1, 0, 0,
       PhysicalDomain::kElectrical, false, "", "", false, false, false,
       false, {}});

  RegisterDescriptor(
      {"builtin.electrical.current_sensor", BlockKind::kPhysicalComponent,
       "Current Sensor (A)", "Electrical",
       "Electrical/Current Sensor (A)",
       "Inline series current sensor with bottom control measurement port.",
       BlockShape::kStandardRect, "Current Sensor", "A", 60.0, 46.0, 1, 1, 0,
       1, PhysicalDomain::kElectrical, false, "", "", false, false, false,
       false, {400}});

  RegisterDescriptor(
      {"builtin.electrical.capacitor", BlockKind::kPhysicalComponent,
       "Capacitor", "Electrical",
       "Electrical/Capacitor",
       "Vertical electrical capacitor with top/bottom conserving ports.",
       BlockShape::kStandardRect, "Capacitor", "C", 48.0, 56.0, 0, 0, 1, 1,
       PhysicalDomain::kElectrical, false, "C", "", false, false, false,
       false, {}});

  RegisterDescriptor(
      {"builtin.electrical.load_resistor", BlockKind::kPhysicalComponent,
       "Vertical Resistor / Load", "Electrical",
       "Electrical/Vertical Resistor",
       "Vertical electrical load resistor with top/bottom conserving ports.",
       BlockShape::kStandardRect, "Load Resistor", "R_load", 48.0, 56.0, 0, 0,
       1, 1, PhysicalDomain::kElectrical, false, "R", "", false, false, false,
       false, {}});

  RegisterDescriptor(
      {"builtin.electrical.voltage_sensor", BlockKind::kPhysicalComponent,
       "Voltage Sensor (V)", "Electrical",
       "Electrical/Voltage Sensor (V)",
       "Parallel voltage sensor with right control measurement output port.",
       BlockShape::kStandardRect, "Voltage Sensor", "V", 48.0, 56.0, 0, 1, 1,
       1, PhysicalDomain::kElectrical, false, "", "", false, false, false,
       false, {200}});

  RegisterDescriptor(
      {"builtin.electrical.controlled_voltage_source",
       BlockKind::kPhysicalComponent, "Controlled Voltage Source",
       "Electrical", "Electrical/Controlled Voltage Source",
       "Controlled voltage source with top/bottom conserving ports and left "
       "control input.",
       BlockShape::kStandardRect, "Controlled Voltage Source", "", 52.0, 56.0,
       1, 0, 1, 1, PhysicalDomain::kElectrical, false, "", "", false, false,
       false, false, {100}});

  RegisterDescriptor(
      {"builtin.electrical.igbt_switch", BlockKind::kPhysicalComponent,
       "IGBT / Controlled Switch", "Electrical",
       "Electrical/IGBT Switch",
       "Controlled IGBT switch with top collector, bottom emitter, and left "
       "gate control input.",
       BlockShape::kStandardRect, "IGBT", "", 56.0, 56.0, 1, 0, 1, 1,
       PhysicalDomain::kElectrical, false, "", "", false, false, false, false,
       {100}});

  RegisterDescriptor(
      {"builtin.electrical.ground", BlockKind::kPhysicalComponent,
       "Electrical Reference (GND)", "Electrical",
       "Electrical/Electrical Reference (GND)",
       "Electrical ground reference node.",
       BlockShape::kStandardRect, "GND", "", 44.0, 36.0, 0, 0, 1, 0,
       PhysicalDomain::kElectrical, false, "", "", false, false, false,
       false, {}});

  RegisterDescriptor(
      {"builtin.electrical.dc_voltage_source", BlockKind::kPhysicalComponent,
       "DC Voltage Source", "Electrical",
       "Electrical/DC Voltage Source",
       "Constant DC electrical voltage source.",
       BlockShape::kStandardRect, "DC Voltage Source", "V_dc", 48.0, 56.0, 0,
       0, 1, 1, PhysicalDomain::kElectrical, false, "V", "", false, false,
       false, false, {}});

  RegisterDescriptor(
      {"builtin.electrical.transformer", BlockKind::kPhysicalComponent,
       "Transformer", "Electrical",
       "Electrical/Transformer",
       "Galvanically isolated electrical transformer with primary/secondary "
       "windings.",
       BlockShape::kStandardRect, "Transformer", "1:N", 72.0, 64.0, 2, 2, 0, 0,
       PhysicalDomain::kElectrical, false, "", "", false, false, false,
       false, {}});

  RegisterDescriptor(
      {"builtin.electrical.three_phase_source", BlockKind::kPhysicalComponent,
       "Three-Phase Source", "Electrical",
       "Electrical/Three-Phase Source",
       "Three-phase electrical source with A/B/C output ports.",
       BlockShape::kStandardRect, "Three-Phase Source", "3~", 68.0, 84.0, 0, 3,
       0, 0, PhysicalDomain::kElectrical, false, "", "", false, false, false,
       false, {}});

  RegisterDescriptor(
      {"builtin.electrical.three_phase_load", BlockKind::kPhysicalComponent,
       "Three-Phase Load", "Electrical",
       "Electrical/Three-Phase Load",
       "Three-phase electrical load with A/B/C input ports.",
       BlockShape::kStandardRect, "Three-Phase Load", "3~ Load", 68.0, 84.0, 3,
       0, 0, 0, PhysicalDomain::kElectrical, false, "", "", false, false, false,
       false, {}});

  RegisterDescriptor(
      {"builtin.power.busbar", BlockKind::kBusbar, "Busbar",
       "Electrical / Power Grid", "Electrical/Power Grid/Busbar",
       "Explicit linear electrical busbar with single-axis resize and "
       "dynamic sliding ports.",
       BlockShape::kBusbar, "Bus", "", 120.0, 6.0, 0, 0, 0, 0,
       PhysicalDomain::kElectrical, false, "", "", false, false, false, false,
       {}});

  RegisterDescriptor(
      {"builtin.power.sync_generator", BlockKind::kPhysicalComponent,
       "Sync Generator (SG)", "Electrical / Power Grid",
       "Electrical/Power Grid/Sync Generator (SG)",
       "Synchronous generator source for power-grid single-line diagrams.",
       BlockShape::kSumCircle, "SG", "SG", 40.0, 40.0, 0, 1, 0, 0,
       PhysicalDomain::kElectrical, false, "", "", false, false, false, false,
       {}});

  RegisterDescriptor(
      {"builtin.power.load", BlockKind::kPhysicalComponent, "Power Load",
       "Electrical / Power Grid", "Electrical/Power Grid/Power Load",
       "Single-line diagram power load arrow with top conserving port.",
       BlockShape::kStandardRect, "Load", "", 32.0, 36.0, 0, 0, 1, 0,
       PhysicalDomain::kElectrical, false, "", "", false, false, false, false,
       {}});

  RegisterDescriptor(
      {"builtin.power.transmission_line", BlockKind::kPhysicalComponent,
       "Transmission Line", "Electrical / Power Grid",
       "Electrical/Power Grid/Transmission Line",
       "Series power transmission line / feeder segment.",
       BlockShape::kStandardRect, "Line", "", 56.0, 14.0, 1, 1, 0, 0,
       PhysicalDomain::kElectrical, false, "", "", false, false, false, false,
       {}});

  RegisterDescriptor(
      {"builtin.power.two_winding_xfmr", BlockKind::kPhysicalComponent,
       "Two-Winding Transformer", "Electrical / Power Grid",
       "Electrical/Power Grid/Two-Winding Transformer",
       "Two-winding power transformer with Y/Delta single-line symbol.",
       BlockShape::kStandardRect, "T", "", 44.0, 44.0, 1, 1, 0, 0,
       PhysicalDomain::kElectrical, false, "", "", false, false, false, false,
       {}});

  RegisterDescriptor(
      {"builtin.power.circuit_breaker", BlockKind::kPhysicalComponent,
       "Circuit Breaker", "Electrical / Power Grid",
       "Electrical/Power Grid/Circuit Breaker",
       "Power circuit breaker / bay switch with dual conserving ports.",
       BlockShape::kStandardRect, "CB", "", 28.0, 28.0, 1, 1, 0, 0,
       PhysicalDomain::kElectrical, false, "", "", false, false, false, false,
       {}});

  RegisterDescriptor(
      {"builtin.power.three_phase_fault", BlockKind::kPhysicalComponent,
       "Three-Phase Fault", "Electrical / Power Grid",
       "Electrical/Power Grid/Three-Phase Fault",
       "Three-phase shunt short-circuit fault branch module.",
       BlockShape::kStandardRect, "Fault", "3\xCF\x86", 48.0, 36.0, 0, 0, 3, 0,
       PhysicalDomain::kElectrical, false, "", "", false, false, false, false,
       {}});

  RegisterDescriptor(
      {"builtin.basic.obstacle", BlockKind::kObstacle, "Obstacle", "Basic",
       "Layout/Obstacle", "Routing obstacle block with zero ports.",
       BlockShape::kStandardRect, "Obstacle", "", 90.0, 60.0, 0, 0, 0, 0,
       PhysicalDomain::kNone, false, "", "", false, false, false, false, {}});
}

}  // namespace canvas::core
