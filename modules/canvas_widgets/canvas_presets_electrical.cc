// Built-in electrical, power-electronics, and power-grid preset loaders.
// Constructs boost converter, IEEE 9-bus, substation, and 3000-node grid
// scenes.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <QBuffer>
#include <QClipboard>
#include <QDateTime>
#include <QDebug>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QScreen>
#include <QtGlobal>
#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <utility>

#include "canvas/core/interaction_config.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"
#include "localroute/topology_generator.h"

using namespace canvas::core;

using namespace canvas_geometry;

using canvas_widget_detail::BuildRouterConfig;

namespace {

struct PresetBlockSpec {
  localroute::Id id = 0;
  std::string type_id;
  std::string name;
  std::string param_override;
  double cx = 0.0;
  double cy = 0.0;
};

struct PresetWireSpec {
  localroute::Id id = 0;
  localroute::Id src = 0;
  localroute::Id sp = 0;
  localroute::Id dst = 0;
  localroute::Id dp = 0;
  bool is_physical = false;
  std::string signal_name;
};

void PopulatePresetGraph(
    const std::vector<PresetBlockSpec>& specs,
    const std::vector<PresetWireSpec>& wires,
    localroute::LocalOrthogonalRouter* router,
    std::vector<std::pair<localroute::Id, CanvasBlockState>>* visuals_out,
    std::vector<std::pair<localroute::Id, CanvasSignalState>>* sigs_out,
    localroute::Id* next_block_id, localroute::Id* next_conn_id) {
  const auto& reg = canvas::core::BlockRegistry::Default();
  for (const PresetBlockSpec& s : specs) {
    const canvas::core::BlockDescriptor* desc = reg.FindByTypeId(s.type_id);
    const double w = desc ? desc->default_width : 64.0;
    const double h = desc ? desc->default_height : 44.0;
    const int lp = desc ? desc->default_left_pins : 1;
    const int rp = desc ? desc->default_right_pins : 1;
    const int tp = desc ? desc->default_top_pins : 0;
    const int bp = desc ? desc->default_bottom_pins : 0;
    router->AddBlock(
        {s.id,
         {s.cx - w * 0.5, s.cy - h * 0.5, s.cx + w * 0.5, s.cy + h * 0.5},
         BuildPinsForCounts(lp, rp, tp, bp)});
    *next_block_id = std::max(*next_block_id, s.id + 1);

    CanvasBlockState vis;
    vis.type_id = s.type_id;
    vis.name = s.name;
    vis.generated_name = false;
    vis.manually_renamed = true;
    if (desc) {
      vis.kind = desc->kind;
      vis.shape = desc->shape;
      vis.domain = desc->default_domain;
      vis.main_parameter = s.param_override.empty()
                               ? desc->default_main_parameter
                               : s.param_override;
      vis.key_parameter_name = desc->key_parameter_name;
      vis.overflow_placeholder = desc->overflow_placeholder;
      vis.supports_inline_value = desc->supports_inline_value;
      for (localroute::Id ps_pin : desc->default_physical_signal_pin_ids) {
        vis.physical_signal_pins[ps_pin] = true;
      }
    } else {
      vis.main_parameter = s.param_override;
    }
    visuals_out->emplace_back(s.id, std::move(vis));
  }
  for (const PresetWireSpec& w : wires) {
    router->AddConnector({w.id, w.src, w.sp, w.dst, w.dp});
    *next_conn_id = std::max(*next_conn_id, w.id + 1);
    CanvasSignalState sig;
    if (w.is_physical) {
      sig.type = SignalType::kPhysical;
      sig.domain = PhysicalDomain::kElectrical;
      sig.sample_time = "Cont";
    }
    if (!w.signal_name.empty()) {
      sig.name = w.signal_name;
      sig.visible_name = true;
    }
    sigs_out->emplace_back(w.id, std::move(sig));
  }
}

std::vector<PresetBlockSpec> BoostPowerStageScrambledSpecs() {
  return {
      {1, "builtin.electrical.current_sensor", "A", "A", 430.0, 310.0},
      {2, "builtin.electrical.inductor", "L", "L", 140.0, 220.0},
      {3, "builtin.physical.resistor", "R_s", "R_s", 560.0, 120.0},
      {4, "builtin.electrical.diode", "D", "D", 240.0, 60.0},
      {5, "builtin.electrical.controlled_voltage_source", "V_in_src", "", 590.0,
       340.0},
      {6, "builtin.electrical.voltage_sensor", "V_in", "V", 80.0, 410.0},
      {7, "builtin.electrical.igbt_switch", "IGBT", "", 330.0, 170.0},
      {8, "builtin.electrical.voltage_sensor", "V_out", "V", 640.0, 440.0},
      {9, "builtin.electrical.capacitor", "C", "C", 490.0, 360.0},
      {10, "builtin.electrical.load_resistor", "R_load", "R_load", 210.0,
       220.0},
  };
}

std::vector<PresetWireSpec> BoostPowerStageWires() {
  return {
      {1, 5, 300, 1, 100, true, ""},  {2, 6, 300, 1, 100, true, ""},
      {3, 1, 200, 2, 100, true, ""},  {4, 2, 200, 3, 100, true, ""},
      {5, 3, 200, 4, 100, true, ""},  {6, 3, 200, 7, 300, true, ""},
      {7, 4, 200, 8, 300, true, ""},  {8, 4, 200, 9, 300, true, ""},
      {9, 4, 200, 10, 300, true, ""}, {10, 5, 400, 6, 400, true, ""},
      {11, 6, 400, 7, 400, true, ""}, {12, 7, 400, 8, 400, true, ""},
      {13, 8, 400, 9, 400, true, ""}, {14, 9, 400, 10, 400, true, ""},
  };
}

}  // namespace

void CanvasWidget::LoadPresetBoostConverter() {
  ResetCanvasStateForLoad();
  localroute::Config cfg =
      BuildRouterConfig(scene_.visual.channel_nudging, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  scene_.routing.next_block_id = 1;
  scene_.routing.next_conn_id = 1;

  std::vector<PresetBlockSpec> specs = BoostPowerStageScrambledSpecs();
  specs.push_back({12, "builtin.sources.step", "Step", "", 30.0, 120.0});
  specs.push_back({13, "builtin.sources.pulse", "Pulse", "", 270.0, 430.0});

  std::vector<PresetWireSpec> wires = BoostPowerStageWires();
  wires.push_back({15, 12, 200, 5, 100, false, ""});
  wires.push_back({16, 13, 200, 7, 100, false, ""});

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, wires, &initial, &visuals, &sigs,
                      &scene_.routing.next_block_id,
                      &scene_.routing.next_conn_id);

  InstallInitialRouter(std::move(initial));
  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  SyncRouterEquipotentialNets();
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetBoostClosedLoop() {
  ResetCanvasStateForLoad();
  localroute::Config cfg =
      BuildRouterConfig(scene_.visual.channel_nudging, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  scene_.routing.next_block_id = 1;
  scene_.routing.next_conn_id = 1;

  std::vector<PresetBlockSpec> specs = BoostPowerStageScrambledSpecs();
  specs.push_back({12, "builtin.sources.step", "Step", "", 30.0, 120.0});
  specs.push_back(
      {13, "builtin.sources.constant", "V_ref", "24", 110.0, 520.0});
  specs.push_back({14, "builtin.math.sum_circle", "Sum", "+-", 600.0, 500.0});
  specs.push_back({15, "builtin.math.gain", "PI", "K_pi", 260.0, 560.0});
  specs.push_back({16, "builtin.basic.block", "PWM", "PWM", 430.0, 490.0});

  std::vector<PresetWireSpec> wires = BoostPowerStageWires();
  wires.push_back({15, 12, 200, 5, 100, false, ""});
  wires.push_back({16, 13, 200, 14, 100, false, ""});
  wires.push_back({17, 8, 200, 14, 101, false, "V_fb"});
  wires.push_back({18, 14, 200, 15, 100, false, ""});
  wires.push_back({19, 15, 200, 16, 100, false, ""});
  wires.push_back({20, 16, 200, 7, 100, false, "Gate"});

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, wires, &initial, &visuals, &sigs,
                      &scene_.routing.next_block_id,
                      &scene_.routing.next_conn_id);

  InstallInitialRouter(std::move(initial));
  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  SyncRouterEquipotentialNets();
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetThreePhaseAndIsolation() {
  ResetCanvasStateForLoad();
  localroute::Config cfg =
      BuildRouterConfig(scene_.visual.channel_nudging, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  scene_.routing.next_block_id = 1;
  scene_.routing.next_conn_id = 1;

  const std::vector<PresetBlockSpec> specs = {
      {1, "builtin.electrical.three_phase_source", "Three-Phase Source", "3~",
       420.0, 80.0},
      {2, "builtin.electrical.three_phase_load", "Three-Phase Load", "3~ Load",
       110.0, 210.0},
      {3, "builtin.electrical.dc_voltage_source", "V_pri", "400 V", 640.0,
       290.0},
      {4, "builtin.physical.resistor", "R_pri", "2 Ohm", 240.0, 360.0},
      {5, "builtin.electrical.ground", "GND_pri", "", 520.0, 410.0},
      {6, "builtin.electrical.transformer", "T1", "1:2", 380.0, 250.0},
      {7, "builtin.electrical.diode", "D_sec", "D", 120.0, 420.0},
      {8, "builtin.electrical.capacitor", "C_sec", "C", 720.0, 120.0},
      {9, "builtin.electrical.load_resistor", "R_sec", "R_load", 560.0, 80.0},
      {10, "builtin.electrical.ground", "GND_sec", "", 760.0, 380.0},
  };

  const std::vector<PresetWireSpec> wires = {
      {1, 1, 200, 2, 100, true, "Phase A"},
      {2, 1, 201, 2, 101, true, "Phase B"},
      {3, 1, 202, 2, 102, true, "Phase C"},
      {4, 3, 300, 4, 100, true, ""},
      {5, 4, 200, 6, 100, true, ""},
      {6, 3, 400, 6, 101, true, ""},
      {7, 3, 400, 5, 300, true, ""},
      {8, 6, 200, 7, 100, true, ""},
      {9, 7, 200, 8, 300, true, ""},
      {10, 7, 200, 9, 300, true, ""},
      {11, 6, 201, 10, 300, true, ""},
      {12, 8, 400, 10, 300, true, ""},
      {13, 9, 400, 10, 300, true, ""},
  };

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, wires, &initial, &visuals, &sigs,
                      &scene_.routing.next_block_id,
                      &scene_.routing.next_conn_id);

  InstallInitialRouter(std::move(initial));
  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  SyncRouterEquipotentialNets();
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetIeee9BusWithFault() {
  ResetCanvasStateForLoad();
  localroute::Config cfg =
      BuildRouterConfig(scene_.visual.channel_nudging, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  scene_.routing.next_block_id = 1;
  scene_.routing.next_conn_id = 1;

  // Scrambled initial positions for IEEE 9-Bus + Bus4 3-phase fault branch.
  const std::vector<PresetBlockSpec> specs = {
      {1, "builtin.power.busbar", "Bus1", "", 480.0, 440.0},
      {2, "builtin.power.busbar", "Bus2", "", 90.0, 110.0},
      {3, "builtin.power.busbar", "Bus3", "", 690.0, 150.0},
      {4, "builtin.power.busbar", "Bus4", "", 370.0, 290.0},
      {5, "builtin.power.busbar", "Bus5", "", 150.0, 340.0},
      {6, "builtin.power.busbar", "Bus6", "", 600.0, 390.0},
      {7, "builtin.power.busbar", "Bus7", "", 220.0, 200.0},
      {8, "builtin.power.busbar", "Bus8", "", 440.0, 90.0},
      {9, "builtin.power.busbar", "Bus9", "", 560.0, 210.0},
      {10, "builtin.power.sync_generator", "SM_1", "SG", 610.0, 500.0},
      {11, "builtin.power.sync_generator", "SM_2", "SG", 50.0, 260.0},
      {12, "builtin.power.sync_generator", "SM_3", "SG", 760.0, 290.0},
      {13, "builtin.power.two_winding_xfmr", "T1", "", 420.0, 360.0},
      {14, "builtin.power.two_winding_xfmr", "T2", "", 150.0, 170.0},
      {15, "builtin.power.two_winding_xfmr", "T3", "", 620.0, 120.0},
      {16, "builtin.power.load", "Load_1", "", 70.0, 440.0},
      {17, "builtin.power.load", "Load_2", "", 710.0, 450.0},
      {18, "builtin.power.load", "Load_3", "", 380.0, 160.0},
      {19, "builtin.power.transmission_line", "Line4_5", "", 260.0, 390.0},
      {20, "builtin.power.transmission_line", "Line4_6", "", 510.0, 330.0},
      {21, "builtin.power.transmission_line", "Line5_7", "", 120.0, 250.0},
      {22, "builtin.power.transmission_line", "Line6_9", "", 650.0, 280.0},
      {23, "builtin.power.transmission_line", "Line7_8", "", 310.0, 110.0},
      {24, "builtin.power.transmission_line", "Line8_9", "", 500.0, 140.0},
      {25, "builtin.power.circuit_breaker", "Fault_A", "", 240.0, 470.0},
      {26, "builtin.power.circuit_breaker", "Fault_B", "", 310.0, 500.0},
      {27, "builtin.power.circuit_breaker", "Fault_C", "", 380.0, 470.0},
      {28, "builtin.electrical.load_resistor", "R", "R_f", 290.0, 560.0},
      {29, "builtin.electrical.ground", "GND", "", 400.0, 580.0},
  };

  const std::vector<PresetWireSpec> wires = {
      {1, 10, 200, 1, 1000, true, ""},
      {2, 1, 1001, 13, 100, true, ""},
      {3, 13, 200, 4, 1000, true, ""},
      {4, 11, 200, 2, 1000, true, ""},
      {5, 2, 1001, 14, 100, true, ""},
      {6, 14, 200, 7, 1000, true, ""},
      {7, 12, 200, 3, 1000, true, ""},
      {8, 3, 1001, 15, 100, true, ""},
      {9, 15, 200, 9, 1000, true, ""},
      {10, 4, 1001, 19, 100, true, ""},
      {11, 19, 200, 5, 1000, true, ""},
      {12, 4, 1002, 20, 100, true, ""},
      {13, 20, 200, 6, 1000, true, ""},
      {14, 5, 1001, 16, 300, true, ""},
      {15, 6, 1001, 17, 300, true, ""},
      {16, 5, 1002, 21, 100, true, ""},
      {17, 21, 200, 7, 1001, true, ""},
      {18, 6, 1002, 22, 100, true, ""},
      {19, 22, 200, 9, 1001, true, ""},
      {20, 7, 1002, 23, 100, true, ""},
      {21, 23, 200, 8, 1000, true, ""},
      {22, 8, 1001, 18, 300, true, ""},
      {23, 8, 1002, 24, 100, true, ""},
      {24, 24, 200, 9, 1002, true, ""},
      {25, 4, 1003, 25, 100, true, "Phase A"},
      {26, 4, 1004, 26, 100, true, "Phase B"},
      {27, 4, 1005, 27, 100, true, "Phase C"},
      {28, 25, 200, 28, 300, true, "Phase A"},
      {29, 26, 200, 28, 300, true, "Phase B"},
      {30, 27, 200, 28, 300, true, "Phase C"},
      {31, 28, 400, 29, 300, true, ""},
  };

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, {}, &initial, &visuals, &sigs,
                      &scene_.routing.next_block_id,
                      &scene_.routing.next_conn_id);

  // Populate busbar dynamic pins BEFORE adding connectors.
  std::unordered_map<localroute::Id, int> bus_pin_counts;
  for (const PresetWireSpec& w : wires) {
    if (w.src >= 1 && w.src <= 9) ++bus_pin_counts[w.src];
    if (w.dst >= 1 && w.dst <= 9) ++bus_pin_counts[w.dst];
  }
  for (localroute::Id bid = 1; bid <= 9; ++bid) {
    const int cnt = bus_pin_counts[bid];
    localroute::Block blk = initial.block(bid);
    blk.pins.clear();
    for (int i = 0; i < cnt; ++i) {
      const double frac = (cnt == 1) ? 0.5 : (0.15 + 0.70 * i / (cnt - 1));
      const bool top_side = (i % 2 == 0);
      blk.pins.push_back({static_cast<localroute::Id>(1000 + i), frac,
                          top_side ? 0.0 : 1.0,
                          top_side ? localroute::kUp : localroute::kDown});
    }
    initial.UpdateBlockPins(bid, blk.rect, std::move(blk.pins));
  }
  for (const PresetWireSpec& w : wires) {
    initial.AddConnector({w.id, w.src, w.sp, w.dst, w.dp});
    scene_.routing.next_conn_id =
        std::max(scene_.routing.next_conn_id, w.id + 1);
    CanvasSignalState sig;
    if (w.is_physical) {
      sig.type = SignalType::kPhysical;
      sig.domain = PhysicalDomain::kElectrical;
      sig.sample_time = "Cont";
    }
    if (!w.signal_name.empty()) {
      sig.name = w.signal_name;
      sig.visible_name = true;
    }
    sigs.emplace_back(w.id, std::move(sig));
  }
  for (auto& kv : visuals) {
    if (kv.first >= 4 && kv.first <= 9) {
      kv.second.voltage_level_kv = 230.0;
    } else if (kv.first == 1) {
      kv.second.voltage_level_kv = 16.5;
    } else if (kv.first == 2) {
      kv.second.voltage_level_kv = 18.0;
    } else if (kv.first == 3) {
      kv.second.voltage_level_kv = 13.8;
    }
  }

  InstallInitialRouter(std::move(initial));
  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  SyncRouterEquipotentialNets();
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetSubstation32Bay() {
  ResetCanvasStateForLoad();
  localroute::Config cfg =
      BuildRouterConfig(scene_.visual.channel_nudging, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  scene_.routing.next_block_id = 1;
  scene_.routing.next_conn_id = 1;

  // Scrambled initial layout for 500 kV 3/2 breaker-and-a-half substation:
  // two main busbars (Bus_I, Bus_II) + 3 complete 3-breaker bays with
  // middle T-tap transmission line/load and transformer/generator feeders.
  const std::vector<PresetBlockSpec> specs = {
      {1, "builtin.power.busbar", "Bus_I", "", 240.0, 90.0},
      {2, "builtin.power.busbar", "Bus_II", "", 400.0, 440.0},
      {11, "builtin.power.circuit_breaker", "CB11", "", 70.0, 175.0},
      {12, "builtin.power.circuit_breaker", "CB12", "", 135.0, 265.0},
      {13, "builtin.power.circuit_breaker", "CB13", "", 95.0, 355.0},
      {14, "builtin.power.circuit_breaker", "CB21", "", 295.0, 195.0},
      {15, "builtin.power.circuit_breaker", "CB22", "", 350.0, 290.0},
      {16, "builtin.power.circuit_breaker", "CB23", "", 310.0, 375.0},
      {17, "builtin.power.circuit_breaker", "CB31", "", 525.0, 165.0},
      {18, "builtin.power.circuit_breaker", "CB32", "", 580.0, 265.0},
      {19, "builtin.power.circuit_breaker", "CB33", "", 535.0, 365.0},
      {31, "builtin.power.transmission_line", "Line_1", "", 195.0, 205.0},
      {41, "builtin.power.load", "Load_1", "", 265.0, 185.0},
      {32, "builtin.power.two_winding_xfmr", "Xfmr_1", "", 205.0, 325.0},
      {42, "builtin.power.sync_generator", "SG_1", "SG", 265.0, 355.0},
      {33, "builtin.power.transmission_line", "Line_2", "", 425.0, 215.0},
      {43, "builtin.power.load", "Load_2", "", 495.0, 205.0},
      {34, "builtin.power.two_winding_xfmr", "Xfmr_2", "", 425.0, 335.0},
      {44, "builtin.power.sync_generator", "SG_2", "SG", 495.0, 360.0},
      {35, "builtin.power.transmission_line", "Line_3", "", 655.0, 200.0},
      {45, "builtin.power.load", "Load_3", "", 735.0, 185.0},
      {36, "builtin.power.two_winding_xfmr", "Xfmr_3", "", 655.0, 335.0},
      {46, "builtin.power.sync_generator", "SG_3", "SG", 735.0, 355.0},
  };

  const std::vector<PresetWireSpec> wires = {
      {1, 1, 1000, 11, 100, true, ""},  {2, 11, 200, 12, 100, true, ""},
      {3, 12, 200, 13, 100, true, ""},  {4, 13, 200, 2, 1000, true, ""},
      {5, 11, 200, 31, 100, true, ""},  {6, 31, 200, 41, 300, true, ""},
      {7, 12, 200, 32, 100, true, ""},  {8, 32, 200, 42, 200, true, ""},
      {9, 1, 1001, 14, 100, true, ""},  {10, 14, 200, 15, 100, true, ""},
      {11, 15, 200, 16, 100, true, ""}, {12, 16, 200, 2, 1001, true, ""},
      {13, 14, 200, 33, 100, true, ""}, {14, 33, 200, 43, 300, true, ""},
      {15, 15, 200, 34, 100, true, ""}, {16, 34, 200, 44, 200, true, ""},
      {17, 1, 1002, 17, 100, true, ""}, {18, 17, 200, 18, 100, true, ""},
      {19, 18, 200, 19, 100, true, ""}, {20, 19, 200, 2, 1002, true, ""},
      {21, 17, 200, 35, 100, true, ""}, {22, 35, 200, 45, 300, true, ""},
      {23, 18, 200, 36, 100, true, ""}, {24, 36, 200, 46, 200, true, ""},
  };

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, {}, &initial, &visuals, &sigs,
                      &scene_.routing.next_block_id,
                      &scene_.routing.next_conn_id);

  for (localroute::Id bid : {localroute::Id{1}, localroute::Id{2}}) {
    localroute::Block blk = initial.block(bid);
    blk.pins.clear();
    const bool is_top = (bid == 1);
    for (int i = 0; i < 3; ++i) {
      const double frac = 0.20 + 0.30 * static_cast<double>(i);
      blk.pins.push_back({static_cast<localroute::Id>(1000 + i), frac,
                          is_top ? 1.0 : 0.0,
                          is_top ? localroute::kDown : localroute::kUp});
    }
    initial.UpdateBlockPins(bid, blk.rect, std::move(blk.pins));
  }
  for (const PresetWireSpec& w : wires) {
    initial.AddConnector({w.id, w.src, w.sp, w.dst, w.dp});
    scene_.routing.next_conn_id =
        std::max(scene_.routing.next_conn_id, w.id + 1);
    CanvasSignalState sig;
    if (w.is_physical) {
      sig.type = SignalType::kPhysical;
      sig.domain = PhysicalDomain::kElectrical;
      sig.sample_time = "Cont";
    }
    sigs.emplace_back(w.id, std::move(sig));
  }
  for (auto& kv : visuals) {
    if (kv.first == 1 || kv.first == 2) {
      kv.second.voltage_level_kv = 500.0;
      kv.second.substation_group_id = 1;
    } else if (kv.first == 42 || kv.first == 44 || kv.first == 46) {
      kv.second.voltage_level_kv = 20.0;
    } else {
      kv.second.voltage_level_kv = 500.0;
    }
  }

  InstallInitialRouter(std::move(initial));
  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  SyncRouterEquipotentialNets();
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetDoubleBusbarWithCoupler() {
  ResetCanvasStateForLoad();
  localroute::Config cfg =
      BuildRouterConfig(scene_.visual.channel_nudging, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  scene_.routing.next_block_id = 1;
  scene_.routing.next_conn_id = 1;

  // Scrambled initial layout for 220 kV Double-Busbar + Bus Coupler substation:
  // two main busbars (Bus_I, Bus_II) + centered coupler bay + 2 feeder bays +
  // direct top/bottom PTs on the main busbars.
  const std::vector<PresetBlockSpec> specs = {
      {1, "builtin.power.busbar", "Bus_I", "", 300.0, 120.0},
      {2, "builtin.power.busbar", "Bus_II", "", 220.0, 380.0},
      {11, "builtin.power.circuit_breaker", "Disc1a", "", 80.0, 180.0},
      {12, "builtin.power.circuit_breaker", "CB1", "", 110.0, 250.0},
      {13, "builtin.power.circuit_breaker", "Disc1b", "", 90.0, 320.0},
      {31, "builtin.power.transmission_line", "Line_1", "", 180.0, 250.0},
      {41, "builtin.power.load", "Load_1", "", 250.0, 250.0},
      {21, "builtin.power.circuit_breaker", "CB_Coupler", "", 520.0, 240.0},
      {14, "builtin.power.circuit_breaker", "Disc2a", "", 340.0, 170.0},
      {15, "builtin.power.circuit_breaker", "CB2", "", 360.0, 260.0},
      {16, "builtin.power.circuit_breaker", "Disc2b", "", 330.0, 330.0},
      {32, "builtin.power.transmission_line", "Line_2", "", 430.0, 260.0},
      {42, "builtin.power.load", "Load_2", "", 490.0, 260.0},
      {51, "builtin.electrical.voltage_sensor", "PT_1", "PT", 160.0, 50.0},
      {52, "builtin.electrical.voltage_sensor", "PT_2", "PT", 420.0, 440.0},
  };

  const std::vector<PresetWireSpec> wires = {
      {1, 1, 1000, 11, 100, true, ""},  {2, 11, 200, 12, 100, true, ""},
      {3, 12, 200, 13, 100, true, ""},  {4, 13, 200, 2, 1000, true, ""},
      {5, 12, 300, 31, 100, true, ""},  {6, 31, 200, 41, 300, true, ""},
      {7, 1, 1001, 21, 100, true, ""},  {8, 21, 200, 2, 1001, true, ""},
      {9, 1, 1002, 14, 100, true, ""},  {10, 14, 200, 15, 100, true, ""},
      {11, 15, 200, 16, 100, true, ""}, {12, 16, 200, 2, 1002, true, ""},
      {13, 15, 300, 32, 100, true, ""}, {14, 32, 200, 42, 300, true, ""},
      {15, 1, 1003, 51, 300, true, ""}, {16, 2, 1003, 52, 300, true, ""},
  };

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, {}, &initial, &visuals, &sigs,
                      &scene_.routing.next_block_id,
                      &scene_.routing.next_conn_id);

  for (localroute::Id bid : {localroute::Id{1}, localroute::Id{2}}) {
    localroute::Block blk = initial.block(bid);
    blk.pins.clear();
    const bool is_top = (bid == 1);
    for (int i = 0; i < 4; ++i) {
      const double frac = 0.15 + 0.23 * static_cast<double>(i);
      const bool outer_pt = (i == 3);
      const double py = (is_top != outer_pt) ? 1.0 : 0.0;
      const unsigned pdir =
          (is_top != outer_pt) ? localroute::kDown : localroute::kUp;
      blk.pins.push_back(
          {static_cast<localroute::Id>(1000 + i), frac, py, pdir});
    }
    initial.UpdateBlockPins(bid, blk.rect, std::move(blk.pins));
  }
  for (localroute::Id tap_cb : {localroute::Id{12}, localroute::Id{15}}) {
    localroute::Block blk = initial.block(tap_cb);
    blk.pins.push_back({300, 0.5, 0.0, localroute::kUp});
    initial.UpdateBlockPins(tap_cb, blk.rect, std::move(blk.pins));
  }

  for (const PresetWireSpec& w : wires) {
    initial.AddConnector({w.id, w.src, w.sp, w.dst, w.dp});
    scene_.routing.next_conn_id =
        std::max(scene_.routing.next_conn_id, w.id + 1);
    CanvasSignalState sig;
    if (w.is_physical) {
      sig.type = SignalType::kPhysical;
      sig.domain = PhysicalDomain::kElectrical;
      sig.sample_time = "Cont";
    }
    sigs.emplace_back(w.id, std::move(sig));
  }
  for (auto& kv : visuals) {
    if (kv.first == 1 || kv.first == 2) {
      kv.second.voltage_level_kv = 220.0;
      kv.second.substation_group_id = 1;
    } else {
      kv.second.voltage_level_kv = 220.0;
    }
  }

  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  InstallInitialRouter(std::move(initial));
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetPowerGridHybridControl() {
  ResetCanvasStateForLoad();
  localroute::Config cfg =
      BuildRouterConfig(scene_.visual.channel_nudging, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  scene_.routing.next_block_id = 1;
  scene_.routing.next_conn_id = 1;

  // Scrambled initial layout: interleave 4-busbar 220 kV transmission ring,
  // SG1/SG2/CB1, multi-block Exciter AVR + Governor + Relay Protection closed
  // loops, and open-loop V_Ref setpoint so Arrange performs non-trivial
  // layering.
  const std::vector<PresetBlockSpec> specs = {
      {100, "builtin.math.sum_circle", "AVR_Sum", "+-", 80.0, 50.0},
      {101, "builtin.math.gain", "AVR_PID", "K_avr", 230.0, 55.0},
      {102, "builtin.basic.block", "Field_Exc", "", 370.0, 45.0},
      {103, "builtin.basic.block", "Gov_Filter", "", 115.0, 145.0},
      {104, "builtin.math.gain", "Gov_Actuator", "K_gov", 275.0, 140.0},
      {110, "builtin.basic.block", "OC_Relay", "", 470.0, 115.0},
      {111, "builtin.discrete.unit_delay", "Trip_Logic", "", 585.0, 130.0},
      {1, "builtin.power.busbar", "Bus1", "", 130.0, 265.0},
      {2, "builtin.power.busbar", "Bus2", "", 390.0, 240.0},
      {3, "builtin.power.busbar", "Bus3", "", 395.0, 405.0},
      {4, "builtin.power.busbar", "Bus4", "", 125.0, 415.0},
      {10, "builtin.power.sync_generator", "SG_1", "SG", 25.0, 325.0},
      {11, "builtin.power.sync_generator", "SG_2", "SG", 520.0, 395.0},
      {12, "builtin.power.circuit_breaker", "CB_1", "CB", 265.0, 290.0},
      {13, "builtin.power.transmission_line", "Line_23", "", 390.0, 320.0},
      {14, "builtin.power.transmission_line", "Line_34", "", 260.0, 410.0},
      {15, "builtin.power.transmission_line", "Line_14", "", 130.0, 340.0},
      {120, "builtin.sources.constant", "V_Ref", "1.0", 640.0, 315.0},
  };

  const std::vector<PresetWireSpec> wires = {
      // Physical grid ring (separated by CB_1 / Line_23 / Line_34 / Line_14).
      {1, 1, 1001, 12, 100, true, ""},
      {2, 12, 200, 2, 1000, true, ""},
      {3, 2, 1001, 13, 100, true, ""},
      {19, 13, 200, 3, 1000, true, ""},
      {4, 3, 1001, 14, 100, true, ""},
      {20, 14, 200, 4, 1000, true, ""},
      {5, 4, 1001, 15, 100, true, ""},
      {21, 15, 200, 1, 1000, true, ""},
      {6, 10, 200, 1, 1002, true, ""},
      {7, 11, 200, 3, 1002, true, ""},
      // Exciter AVR closed loop.
      {8, 10, 2001, 100, 100, false, "Vt"},
      {9, 100, 200, 101, 100, false, ""},
      {10, 101, 200, 102, 100, false, ""},
      {11, 102, 200, 10, 2002, false, "Vf"},
      // Governor closed loop.
      {12, 10, 2003, 103, 100, false, "w_err"},
      {13, 103, 200, 104, 100, false, ""},
      {18, 104, 200, 10, 2004, false, "P_m"},
      // Relay protection closed loop on CB_1.
      {14, 12, 2002, 110, 100, false, "I_fault"},
      {15, 110, 200, 111, 100, false, ""},
      {16, 111, 200, 12, 2001, false, "Trip"},
      // Open-loop excitation setpoint on SG_2.
      {17, 120, 200, 11, 2001, false, "V_ref"},
  };

  std::vector<std::pair<localroute::Id, CanvasBlockState>> visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> sigs;
  PopulatePresetGraph(specs, {}, &initial, &visuals, &sigs,
                      &scene_.routing.next_block_id,
                      &scene_.routing.next_conn_id);

  for (localroute::Id bid : {localroute::Id{1}, localroute::Id{2},
                             localroute::Id{3}, localroute::Id{4}}) {
    localroute::Block blk = initial.block(bid);
    blk.pins = {
        {1000, 0.2, 0.0, localroute::kUp},
        {1001, 0.8, 1.0, localroute::kDown},
        {1002, 0.5, 0.0, localroute::kUp},
    };
    initial.UpdateBlockPins(bid, blk.rect, std::move(blk.pins));
  }
  {
    localroute::Block sg1 = initial.block(10);
    sg1.pins = {{200, 0.5, 1.0, localroute::kDown},
                {2001, 0.0, 0.3, localroute::kLeft},
                {2002, 0.0, 0.7, localroute::kLeft},
                {2003, 1.0, 0.25, localroute::kRight},
                {2004, 1.0, 0.75, localroute::kRight}};
    initial.UpdateBlockPins(10, sg1.rect, std::move(sg1.pins));

    localroute::Block sg2 = initial.block(11);
    sg2.pins = {{200, 0.0, 0.5, localroute::kLeft},
                {2001, 1.0, 0.5, localroute::kRight}};
    initial.UpdateBlockPins(11, sg2.rect, std::move(sg2.pins));

    localroute::Block cb1 = initial.block(12);
    cb1.pins = {{100, 0.0, 0.5, localroute::kLeft},
                {200, 1.0, 0.5, localroute::kRight},
                {2001, 0.5, 1.0, localroute::kDown},
                {2002, 0.5, 0.0, localroute::kUp}};
    initial.UpdateBlockPins(12, cb1.rect, std::move(cb1.pins));
  }

  for (const PresetWireSpec& w : wires) {
    initial.AddConnector({w.id, w.src, w.sp, w.dst, w.dp});
    scene_.routing.next_conn_id =
        std::max(scene_.routing.next_conn_id, w.id + 1);
    CanvasSignalState sig;
    if (w.is_physical) {
      sig.type = SignalType::kPhysical;
      sig.domain = PhysicalDomain::kElectrical;
      sig.sample_time = "Cont";
    } else {
      sig.type = SignalType::kScalar;
      sig.domain = PhysicalDomain::kNone;
      sig.sample_time = "D1";
    }
    if (!w.signal_name.empty()) {
      sig.name = w.signal_name;
      sig.visible_name = true;
    }
    sigs.emplace_back(w.id, std::move(sig));
  }

  for (auto& kv : visuals) {
    if (kv.first >= 1 && kv.first <= 4) {
      kv.second.voltage_level_kv = 220.0;
    } else if (kv.first == 10) {
      kv.second.voltage_level_kv = 220.0;
      kv.second.physical_signal_pins = {
          {2001, true}, {2002, true}, {2003, true}, {2004, true}};
    } else if (kv.first == 11) {
      kv.second.voltage_level_kv = 220.0;
      kv.second.physical_signal_pins = {{2001, true}};
    } else if (kv.first == 12) {
      kv.second.voltage_level_kv = 220.0;
      kv.second.physical_signal_pins = {{2001, true}, {2002, true}};
    } else if (kv.first >= 13 && kv.first <= 15) {
      kv.second.voltage_level_kv = 220.0;
    }
  }

  for (auto& kv : visuals) {
    canvas_model_.EnsureBlock(kv.first, kv.second.name) = std::move(kv.second);
  }
  for (auto& kv : sigs) {
    canvas_model_.EnsureSignal(kv.first) = std::move(kv.second);
  }
  InstallInitialRouter(std::move(initial));
  RefreshWorldBounds();
  ResetLocalView();
  update();
  emit HierarchyChanged();
}

void CanvasWidget::LoadPresetProvincialGrid3000() {
  ResetCanvasStateForLoad();
  constexpr unsigned kSubs = 150;
  constexpr unsigned kBlocks = kSubs * 20u;
  constexpr unsigned kTier500 = kSubs / 5u;         // 30
  constexpr unsigned kTier220 = (kSubs * 3u) / 5u;  // 90 (60 of 220kV)
  constexpr unsigned kCols = 15;
  bool auto_switched_async = false;
#ifndef NDEBUG
  if (mode_ == RouteMode::kSync) {
    mode_ = RouteMode::kAsync;
    auto_switched_async = true;
  }
#endif

  localroute::Config cfg =
      BuildRouterConfig(scene_.visual.channel_nudging, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  scene_.routing.next_block_id = kBlocks + 1;
  scene_.routing.next_conn_id = 1;

  struct InterLink {
    unsigned dst_sub = 0;
    bool src_is_bus_b = false;
    bool dst_is_bus_b = false;
    bool is_xfmr = false;
  };
  std::vector<std::vector<InterLink>> out_links(kSubs);
  auto push_link = [&](unsigned src_sub, unsigned dst_sub, bool src_is_bus_b,
                       bool dst_is_bus_b, bool is_xfmr) {
    if (src_sub < kSubs && dst_sub < kSubs && out_links[src_sub].size() < 4u) {
      out_links[src_sub].push_back(
          {dst_sub, src_is_bus_b, dst_is_bus_b, is_xfmr});
    }
  };

  // 1) 500kV backbone (30 stations = 2x15): nearest-neighbor planar grid
  // (horizontal ties Bus_A->Bus_A, vertical rungs Bus_B->Bus_A).
  for (unsigned r = 0; r < 2u; ++r) {
    for (unsigned c = 0; c < kCols; ++c) {
      const unsigned s = r * kCols + c;
      if (c + 1u < kCols) {
        push_link(s, r * kCols + (c + 1u), false, false, false);
      }
      if (r == 0u) {
        push_link(s, 1u * kCols + c, true, false, false);
      } else {
        // Adjacent-tier step-down: 500kV Row 1 (Bus_B) -> 220kV Row 0 (Bus_A).
        push_link(s, kTier500 + c, true, false, true);
      }
    }
  }

  // 2) 220kV regional mesh (60 stations = 4x15, 5 regional 4x3 zones).
  for (unsigned r = 0; r < 4u; ++r) {
    for (unsigned c = 0; c < kCols; ++c) {
      const unsigned s = kTier500 + r * kCols + c;
      if ((c % 3u) < 2u && (c + 1u < kCols)) {
        push_link(s, kTier500 + r * kCols + (c + 1u), false, false, false);
      } else if ((r == 0u || r == 2u) && (c + 1u < kCols)) {
        // Sparse inter-zone ties along regional boundaries.
        push_link(s, kTier500 + r * kCols + (c + 1u), false, false, false);
      }
      if (r < 3u) {
        push_link(s, kTier500 + (r + 1u) * kCols + c, true, false, false);
      } else {
        // Adjacent-tier step-down: 220kV Row 3 (Bus_B) -> 110kV Row 0 (Bus_A).
        push_link(s, kTier220 + c, true, false, true);
      }
    }
  }

  // 3) 110kV radial / hand-in-hand ("手拉手") feeder layer (60 stations =
  // 4x15).
  for (unsigned r = 0; r < 4u; ++r) {
    for (unsigned c = 0; c < kCols; ++c) {
      const unsigned s = kTier220 + r * kCols + c;
      if (r < 3u) {
        push_link(s, kTier220 + (r + 1u) * kCols + c, true, false, false);
      }
      if ((c + 1u < kCols) && (((r % 2u) == 0u && (c % 3u) == 0u) ||
                               ((r % 2u) == 1u && (c % 3u) == 1u))) {
        push_link(s, kTier220 + r * kCols + (c + 1u), false, false, false);
      }
    }
  }

  std::vector<localroute::Id> bus_a_ids(kSubs);
  std::vector<localroute::Id> bus_b_ids(kSubs);
  std::vector<localroute::Conn> all_conns;
  all_conns.reserve(kBlocks * 2u);

  localroute::Id next_cid = 1;
  auto add_wire = [&](localroute::Id a, localroute::Id ap, localroute::Id b,
                      localroute::Id bp) {
    all_conns.push_back({next_cid++, a, ap, b, bp});
  };
  auto set_vis = [&](localroute::Id id, const std::string& type_id,
                     const std::string& name, BlockKind kind, BlockShape shape,
                     double kv, localroute::Id sub_group) {
    CanvasBlockState& st = canvas_model_.EnsureBlock(id, name);
    st.type_id = type_id;
    st.name = name;
    st.kind = kind;
    st.shape = shape;
    st.domain = PhysicalDomain::kElectrical;
    st.voltage_level_kv = kv;
    st.substation_group_id = sub_group;
    st.busbar_auto_resize = (shape == BlockShape::kBusbar);
    st.z_order = canvas_model_.NextZOrder();
  };

  for (unsigned s = 0; s < kSubs; ++s) {
    const localroute::Id base = static_cast<localroute::Id>(s * 20u + 1u);
    double kv = 110.0;
    localroute::Id group_id = 0;
    if (s < kTier500) {
      kv = 500.0;
      group_id = static_cast<localroute::Id>(500000u + s + 1u);
    } else if (s < kTier220) {
      kv = 220.0;
      group_id = static_cast<localroute::Id>(220000u + s + 1u);
    } else {
      kv = 110.0;
      group_id = static_cast<localroute::Id>(110000u + s + 1u);
    }
    // Bijectively scramble initial station slots (gcd(47, 150) == 1) with
    // bounded cell jitter so initial state clearly highlights Auto Arrange.
    const unsigned slot_s = (s * 47u + 19u) % kSubs;
    const unsigned init_row = slot_s / kCols;
    const unsigned init_col = slot_s % kCols;
    const double jx =
        static_cast<double>(static_cast<int>((s * 29u + 7u) % 37u)) - 18.0;
    const double jy =
        static_cast<double>(static_cast<int>((s * 31u + 11u) % 37u)) - 18.0;
    const double ox = static_cast<double>(init_col) * 380.0 + jx;
    const double oy = static_cast<double>(init_row) * 340.0 + jy;

    const localroute::Id b_a = base + 0;
    const localroute::Id b_b = base + 1;
    bus_a_ids[s] = b_a;
    bus_b_ids[s] = b_b;

    initial.AddBlock({b_a,
                      {ox + 20.0, oy + 66.0, ox + 220.0, oy + 72.0},
                      {{100, 0.15, 1.0, localroute::kDown},
                       {101, 0.35, 1.0, localroute::kDown},
                       {102, 0.55, 1.0, localroute::kDown},
                       {103, 0.75, 1.0, localroute::kDown},
                       {104, 0.12, 0.0, localroute::kUp},
                       {105, 0.28, 0.0, localroute::kUp},
                       {106, 0.44, 0.0, localroute::kUp},
                       {107, 0.60, 0.0, localroute::kUp},
                       {108, 0.74, 0.0, localroute::kUp},
                       {109, 0.84, 0.0, localroute::kUp},
                       {110, 0.91, 0.0, localroute::kUp},
                       {111, 0.97, 0.0, localroute::kUp}}});
    set_vis(b_a, "builtin.power.busbar", "Bus_" + std::to_string(s + 1) + "_A",
            BlockKind::kBusbar, BlockShape::kBusbar, kv, group_id);

    initial.AddBlock({b_b,
                      {ox + 20.0, oy + 202.0, ox + 220.0, oy + 208.0},
                      {{100, 0.15, 0.0, localroute::kUp},
                       {101, 0.35, 0.0, localroute::kUp},
                       {102, 0.55, 0.0, localroute::kUp},
                       {103, 0.75, 0.0, localroute::kUp},
                       {104, 0.12, 1.0, localroute::kDown},
                       {105, 0.28, 1.0, localroute::kDown},
                       {106, 0.44, 1.0, localroute::kDown},
                       {107, 0.60, 1.0, localroute::kDown},
                       {108, 0.74, 1.0, localroute::kDown},
                       {109, 0.84, 1.0, localroute::kDown},
                       {110, 0.91, 1.0, localroute::kDown},
                       {111, 0.97, 1.0, localroute::kDown}}});
    set_vis(b_b, "builtin.power.busbar", "Bus_" + std::to_string(s + 1) + "_B",
            BlockKind::kBusbar, BlockShape::kBusbar, kv, group_id);

    for (unsigned i = 2; i <= 9; ++i) {
      const localroute::Id id = base + i;
      const unsigned bay = (i - 2u) / 2u;
      const unsigned tier = (i - 2u) % 2u;
      const double bx = ox + 32.0 + static_cast<double>(bay) * 48.0;
      const double by = oy + 98.0 + static_cast<double>(tier) * 52.0 +
                        ((bay % 2u == 0u) ? -6.0 : 8.0);
      initial.AddBlock({id,
                        {bx, by, bx + 26.0, by + 26.0},
                        {{1, 0.0, 0.5, localroute::kLeft},
                         {2, 1.0, 0.5, localroute::kRight}}});
      const bool is_xfmr = (i % 4 == 3);
      set_vis(id,
              is_xfmr ? "builtin.power.two_winding_xfmr"
                      : "builtin.power.circuit_breaker",
              (is_xfmr ? "T_" : "CB_") + std::to_string(s + 1) + "_" +
                  std::to_string(i),
              BlockKind::kPhysicalComponent, BlockShape::kStandardRect, kv,
              group_id);
    }
    add_wire(b_a, 100, base + 2, 1);
    add_wire(base + 2, 2, base + 3, 1);
    add_wire(base + 3, 2, b_b, 100);
    add_wire(b_a, 101, base + 4, 1);
    add_wire(base + 4, 2, base + 5, 1);
    add_wire(base + 5, 2, b_b, 101);
    add_wire(b_a, 102, base + 6, 1);
    add_wire(base + 6, 2, base + 7, 1);
    add_wire(base + 7, 2, b_b, 102);
    add_wire(b_a, 103, base + 8, 1);
    add_wire(base + 8, 2, base + 9, 1);
    add_wire(base + 9, 2, b_b, 103);

    for (unsigned i = 10; i <= 15; ++i) {
      const localroute::Id id = base + i;
      const bool on_top = (i < 13);
      const unsigned slot = on_top ? (i - 10u) : (i - 13u);
      const double fx = ox + 30.0 + static_cast<double>(slot) * 52.0 +
                        ((slot % 2u == 0u) ? -4.0 : 6.0);
      const double fy = (on_top ? (oy + 8.0) : (oy + 234.0)) +
                        ((slot % 2u == 0u) ? 4.0 : -4.0);
      const bool is_gen = (i == 10);
      initial.AddBlock(
          {id,
           {fx, fy, fx + 32.0, fy + 32.0},
           is_gen
               ? std::vector<localroute::Pin>{{1, 1.0, 0.5, localroute::kRight}}
               : std::vector<localroute::Pin>{{1, 0.5, 0.0, localroute::kUp}}});
      set_vis(id,
              is_gen ? "builtin.power.sync_generator" : "builtin.power.load",
              (is_gen ? "SG_" : "Load_") + std::to_string(s + 1) + "_" +
                  std::to_string(i),
              BlockKind::kPhysicalComponent,
              is_gen ? BlockShape::kSumCircle : BlockShape::kStandardRect, kv,
              group_id);
      const localroute::Id pin_on_bus =
          static_cast<localroute::Id>(104 + (on_top ? (i - 10) : (i - 13)));
      add_wire(id, 1, on_top ? b_a : b_b, pin_on_bus);
    }

    int slot_link_idx[4] = {-1, -1, -1, -1};
    unsigned next_bus_a_slot = 0u;
    unsigned next_bus_b_slot = 1u;
    for (unsigned li = 0; li < out_links[s].size(); ++li) {
      if (!out_links[s][li].src_is_bus_b && next_bus_a_slot <= 2u) {
        slot_link_idx[next_bus_a_slot] = static_cast<int>(li);
        next_bus_a_slot += 2u;
      } else if (out_links[s][li].src_is_bus_b && next_bus_b_slot <= 3u) {
        slot_link_idx[next_bus_b_slot] = static_cast<int>(li);
        next_bus_b_slot += 2u;
      }
    }
    for (unsigned k = 0; k < 4u; ++k) {
      const localroute::Id id = base + 16u + k;
      const bool use_bus_a = (k % 2u == 0u);
      const localroute::Id bus_id = use_bus_a ? b_a : b_b;
      const localroute::Id bus_pin =
          static_cast<localroute::Id>(k < 2u ? 107u : 108u);
      const double ix = ox + 246.0 + static_cast<double>(k / 2u) * 56.0;
      const double iy = oy + (use_bus_a ? 36.0 : 228.0);
      if (slot_link_idx[k] >= 0) {
        const InterLink& lk =
            out_links[s][static_cast<std::size_t>(slot_link_idx[k])];
        const bool is_xfmr = lk.is_xfmr;
        initial.AddBlock({id,
                          {ix, iy, ix + 36.0, iy + 20.0},
                          {{1, 0.0, 0.5, localroute::kLeft},
                           {2, 1.0, 0.5, localroute::kRight}}});
        set_vis(id,
                is_xfmr ? "builtin.power.two_winding_xfmr"
                        : "builtin.power.transmission_line",
                (is_xfmr ? "Xfmr_" : "Line_") + std::to_string(s + 1) + "_" +
                    std::to_string(16u + k),
                BlockKind::kPhysicalComponent, BlockShape::kStandardRect, kv,
                group_id);
        add_wire(bus_id, bus_pin, id, 1);
      } else {
        // Unused interface slot becomes a local shunt load so every pin is
        // wired.
        initial.AddBlock({id,
                          {ix, iy, ix + 30.0, iy + 26.0},
                          {{1, 0.5, 0.0, localroute::kUp}}});
        set_vis(
            id, "builtin.power.load",
            "Shunt_" + std::to_string(s + 1) + "_" + std::to_string(16u + k),
            BlockKind::kPhysicalComponent, BlockShape::kStandardRect, kv,
            group_id);
        add_wire(id, 1, bus_id, bus_pin);
      }
    }
  }

  std::vector<unsigned> in_bus_a_cnt(kSubs, 0u);
  std::vector<unsigned> in_bus_b_cnt(kSubs, 0u);
  for (unsigned s = 0; s < kSubs; ++s) {
    const localroute::Id base = static_cast<localroute::Id>(s * 20u + 1u);
    int slot_link_idx[4] = {-1, -1, -1, -1};
    unsigned next_bus_a_slot = 0u;
    unsigned next_bus_b_slot = 1u;
    for (unsigned li = 0; li < out_links[s].size(); ++li) {
      if (!out_links[s][li].src_is_bus_b && next_bus_a_slot <= 2u) {
        slot_link_idx[next_bus_a_slot] = static_cast<int>(li);
        next_bus_a_slot += 2u;
      } else if (out_links[s][li].src_is_bus_b && next_bus_b_slot <= 3u) {
        slot_link_idx[next_bus_b_slot] = static_cast<int>(li);
        next_bus_b_slot += 2u;
      }
    }
    for (unsigned k = 0; k < 4u; ++k) {
      if (slot_link_idx[k] < 0) continue;
      const InterLink& lk =
          out_links[s][static_cast<std::size_t>(slot_link_idx[k])];
      const localroute::Id dst_bus =
          lk.dst_is_bus_b ? bus_b_ids[lk.dst_sub] : bus_a_ids[lk.dst_sub];
      unsigned& cnt =
          lk.dst_is_bus_b ? in_bus_b_cnt[lk.dst_sub] : in_bus_a_cnt[lk.dst_sub];
      const localroute::Id dst_pin =
          static_cast<localroute::Id>(109u + (cnt % 3u));
      ++cnt;
      add_wire(base + 16u + k, 2, dst_bus, dst_pin);
    }
  }

  for (const localroute::Conn& c : all_conns) {
    initial.AddConnector(c);
    CanvasSignalState& sig = canvas_model_.EnsureSignal(c.id);
    sig.type = SignalType::kPhysical;
    sig.domain = PhysicalDomain::kElectrical;
    sig.sample_time = "Cont";
  }
  scene_.routing.next_conn_id = next_cid;

  InstallInitialRouter(std::move(initial));
  RefreshWorldBounds();
  FitAll();
  update();
  emit HierarchyChanged();
  emit StatusChanged();
  if (auto_switched_async) {
    emit StatusMessageRequested(QStringLiteral(
        "Debug 构建大规模场景（>=1000 块）已自动切换为 Async 异步路由模式"));
  }
}
