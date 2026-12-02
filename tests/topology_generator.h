#ifndef LOCALROUTE_TESTS_TOPOLOGY_GENERATOR_H_
#define LOCALROUTE_TESTS_TOPOLOGY_GENERATOR_H_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <unordered_set>
#include <vector>

#include "localroute/local_orthogonal_router.h"

namespace localroute {

struct Topology {
  std::vector<Block> blocks;
  std::vector<Conn> conns;
  unsigned side = 0;
};

enum class ControlBlockRole {
  kInport,
  kOutport,
  kSum,
  kGain,
  kIntegrator,
  kSaturation,
  kTransferFcn,
  kUnitDelay,
  kConstant,
  kMux,
  kScope,
};

struct ControlBlockMeta {
  Id id = 0;
  ControlBlockRole role = ControlBlockRole::kGain;
  std::string name;
  std::string main_parameter;
};

struct ControlSystemTopology {
  std::vector<Block> blocks;
  std::vector<Conn> conns;
  std::vector<ControlBlockMeta> meta;
  unsigned side = 0;
};

inline Topology GenerateTopology(unsigned n) {
  std::mt19937 rng(42);
  Topology t;
  const unsigned s = static_cast<unsigned>(std::ceil(std::sqrt(n)));
  t.side = s;
  for (Id i = 0; i < n; ++i) {
    const unsigned col = i % s;
    const unsigned row = i / s;
    const double x = col * 170.0 + (col / 8) * 35.0 + (rng() % 21);
    const double y = row * 140.0 + (row / 8) * 30.0 + (rng() % 19);
    t.blocks.push_back(
        {i,
         {x, y, x + 80.0 + (rng() % 41), y + 50.0 + (rng() % 21)},
         {{1, 1.0, 0.3, kRight},
          {2, 0.0, 0.3, kLeft},
          {3, 1.0, 0.7, kRight},
          {4, 0.0, 0.7, kLeft}}});
  }
  for (Id i = 0; i < n; ++i) {
    for (unsigned e = 0; e < 2; ++e) {
      Id dst = 0;
      if ((2 * i + e) % 20 < 3) {
        dst = (i + n / 3 + rng() % (n / 3)) % n;
      } else {
        dst = i + 1 + rng() % 4;
        if (e && i + s < n) {
          dst = i + s;
        }
        if (dst >= n) {
          dst = i - 1;
        }
      }
      if (dst == i) {
        dst = (dst + 1) % n;
      }
      t.conns.push_back({2 * i + e, i, e ? 3u : 1u, dst, e ? 4u : 2u});
    }
  }
  return t;
}

inline ControlSystemTopology GenerateControlSystemTopology(unsigned n) {
  ControlSystemTopology t;
  t.side = static_cast<unsigned>(std::ceil(std::sqrt(n)));
  if (n == 0) {
    return t;
  }

  constexpr unsigned kChannelBlocks = 20;
  constexpr double kPitchX = 1440.0;
  constexpr double kPitchY = 360.0;

  const unsigned num_channels = n / kChannelBlocks;
  const unsigned rem = n % kChannelBlocks;
  unsigned tiles_per_row = 1;
  if (num_channels >= 200) {
    tiles_per_row = 10;
  } else if (num_channels >= 100) {
    tiles_per_row = 6;
  } else if (num_channels >= 4) {
    tiles_per_row = 4;
  } else if (num_channels >= 2) {
    tiles_per_row = 2;
  }

  t.blocks.reserve(n);
  t.meta.reserve(n);
  std::unordered_set<uint64_t> used_inputs;
  used_inputs.reserve(static_cast<size_t>(n) * 2);
  Id next_conn_id = 1;

  auto add_block = [&](Id id, double x, double y, double w, double h,
                       std::vector<Pin> pins, ControlBlockRole role,
                       std::string name, std::string param) {
    t.blocks.push_back({id, {x, y, x + w, y + h}, std::move(pins)});
    t.meta.push_back({id, role, std::move(name), std::move(param)});
  };

  auto add_conn = [&](Id src, Id sp, Id dst, Id dp) {
    if (src == dst) {
      return;
    }
    const uint64_t key =
        (static_cast<uint64_t>(dst) << 32) | static_cast<uint64_t>(dp);
    if (!used_inputs.insert(key).second) {
      return;
    }
    t.conns.push_back({next_conn_id++, src, sp, dst, dp});
  };

  auto left_pin = [](Id pid, double y_ratio) -> Pin {
    return {pid, 0.0, y_ratio, kLeft};
  };
  auto right_pin = [](Id pid, double y_ratio) -> Pin {
    return {pid, 1.0, y_ratio, kRight};
  };

  for (unsigned c = 0; c < num_channels; ++c) {
    const unsigned tile_col = c % tiles_per_row;
    const unsigned tile_row = c / tiles_per_row;
    const double ox = static_cast<double>(tile_col) * kPitchX;
    const double oy = static_cast<double>(tile_row) * kPitchY;
    const Id base = static_cast<Id>(c) * kChannelBlocks;
    const std::string idx = std::to_string(c);
    const bool is_outer = (c % 2 == 0);
    const bool has_next_inner = is_outer && (c + 1 < num_channels);

    // [0] Outer Inport Ref or Inner Cascade Coupling Gain
    if (is_outer) {
      add_block(base + 0, ox + 20.0, oy + 82.0, 56.0, 28.0,
                {right_pin(200, 0.5)}, ControlBlockRole::kInport, "Ref_" + idx,
                "");
    } else {
      add_block(base + 0, ox + 20.0, oy + 78.0, 56.0, 36.0,
                {left_pin(100, 0.5), right_pin(200, 0.5)},
                ControlBlockRole::kGain, "Cpl_" + idx, "0.5");
    }
    // [1] Sum Err
    add_block(base + 1, ox + 130.0, oy + 76.0, 40.0, 40.0,
              {left_pin(100, 0.3), left_pin(101, 0.7), right_pin(200, 0.5)},
              ControlBlockRole::kSum, "Err_" + idx, "+-");
    // [2] Gain Kp
    add_block(base + 2, ox + 230.0, oy + 18.0, 56.0, 40.0,
              {left_pin(100, 0.5), right_pin(200, 0.5)},
              ControlBlockRole::kGain, "Kp_" + idx, "2.5");
    // [3] Gain Ki
    add_block(base + 3, ox + 230.0, oy + 76.0, 56.0, 40.0,
              {left_pin(100, 0.5), right_pin(200, 0.5)},
              ControlBlockRole::kGain, "Ki_" + idx, "0.8");
    // [4] Integrator Int
    add_block(base + 4, ox + 340.0, oy + 76.0, 56.0, 40.0,
              {left_pin(100, 0.5), right_pin(200, 0.5)},
              ControlBlockRole::kIntegrator, "Int_" + idx, "1/s");
    // [5] Gain Kd
    add_block(base + 5, ox + 230.0, oy + 134.0, 56.0, 40.0,
              {left_pin(100, 0.5), right_pin(200, 0.5)},
              ControlBlockRole::kGain, "Kd_" + idx, "0.15");
    // [6] Sum PidSum
    add_block(base + 6, ox + 455.0, oy + 74.0, 44.0, 44.0,
              {left_pin(100, 0.2), left_pin(101, 0.5), left_pin(102, 0.8),
               right_pin(200, 0.5)},
              ControlBlockRole::kSum, "PidSum_" + idx, "+++");
    // [7] Saturation Sat
    add_block(base + 7, ox + 560.0, oy + 74.0, 64.0, 44.0,
              {left_pin(100, 0.5), right_pin(200, 0.5)},
              ControlBlockRole::kSaturation, "Sat_" + idx, "+/-10");
    // [8] TransferFcn Act
    add_block(base + 8, ox + 685.0, oy + 74.0, 76.0, 44.0,
              {left_pin(100, 0.35), left_pin(101, 0.65), right_pin(200, 0.5)},
              ControlBlockRole::kTransferFcn, "Act_" + idx, "1/(0.2s+1)");
    // [9] TransferFcn Plant
    add_block(base + 9, ox + 825.0, oy + 74.0, 72.0, 44.0,
              {left_pin(100, 0.35), left_pin(101, 0.65), right_pin(200, 0.5)},
              ControlBlockRole::kTransferFcn, "Plant_" + idx, "G(s)");
    // [10] Local Tap Scope for outer stage, final Outport for inner stage
    if (has_next_inner) {
      add_block(base + 10, ox + 970.0, oy + 76.0, 58.0, 40.0,
                {left_pin(100, 0.5)}, ControlBlockRole::kScope, "Tap_" + idx,
                "");
    } else {
      add_block(base + 10, ox + 970.0, oy + 82.0, 56.0, 28.0,
                {left_pin(100, 0.5)}, ControlBlockRole::kOutport, "Out_" + idx,
                "");
    }
    // [11..13] Pure 3-block feedback return path (unflipped initially)
    add_block(base + 11, ox + 720.0, oy + 210.0, 56.0, 36.0,
              {left_pin(100, 0.5), right_pin(200, 0.5)},
              ControlBlockRole::kGain, "Sens_" + idx, "1.0");
    add_block(base + 12, ox + 540.0, oy + 210.0, 56.0, 36.0,
              {left_pin(100, 0.5), right_pin(200, 0.5)},
              ControlBlockRole::kUnitDelay, "Z_" + idx, "1/z");
    add_block(base + 13, ox + 360.0, oy + 210.0, 56.0, 36.0,
              {left_pin(100, 0.5), right_pin(200, 0.5)},
              ControlBlockRole::kGain, "Fb_" + idx, "0.95");
    // [14..15] Auxiliary 2-stage trim chain
    add_block(base + 14, ox + 20.0, oy + 160.0, 52.0, 34.0,
              {right_pin(200, 0.5)}, ControlBlockRole::kConstant, "Bias_" + idx,
              "0.5");
    add_block(base + 15, ox + 120.0, oy + 160.0, 52.0, 34.0,
              {left_pin(100, 0.5), right_pin(200, 0.5)},
              ControlBlockRole::kGain, "Trim_" + idx, "0.2");
    // [16..18] Observer / Mux / Scope branch
    add_block(base + 16, ox + 685.0, oy + 16.0, 52.0, 34.0,
              {left_pin(100, 0.5), right_pin(200, 0.5)},
              ControlBlockRole::kGain, "Mon_" + idx, "0.1");
    add_block(base + 17, ox + 975.0, oy + 12.0, 24.0, 54.0,
              {left_pin(100, 0.2), left_pin(101, 0.5), left_pin(102, 0.8),
               right_pin(200, 0.5)},
              ControlBlockRole::kMux, "Mux_" + idx, "");
    add_block(base + 18, ox + 1075.0, oy + 18.0, 58.0, 40.0,
              {left_pin(100, 0.5)}, ControlBlockRole::kScope, "Scope_" + idx,
              "");
    // [19] Plant disturbance input
    add_block(base + 19, ox + 830.0, oy + 154.0, 56.0, 34.0,
              {right_pin(200, 0.5)}, ControlBlockRole::kConstant, "Dist_" + idx,
              "0.0");

    // Forward PID + plant chain
    add_conn(base + 0, 200, base + 1, 100);
    add_conn(base + 1, 200, base + 2, 100);
    add_conn(base + 1, 200, base + 3, 100);
    add_conn(base + 3, 200, base + 4, 100);
    add_conn(base + 1, 200, base + 5, 100);
    add_conn(base + 2, 200, base + 6, 100);
    add_conn(base + 4, 200, base + 6, 101);
    add_conn(base + 5, 200, base + 6, 102);
    add_conn(base + 6, 200, base + 7, 100);
    add_conn(base + 7, 200, base + 8, 100);
    add_conn(base + 8, 200, base + 9, 100);
    add_conn(base + 9, 200, base + 10, 100);

    // Feedback return loop
    add_conn(base + 9, 200, base + 11, 100);
    add_conn(base + 11, 200, base + 12, 100);
    add_conn(base + 12, 200, base + 13, 100);
    add_conn(base + 13, 200, base + 1, 101);

    // Auxiliary trim chain
    add_conn(base + 14, 200, base + 15, 100);
    add_conn(base + 15, 200, base + 8, 101);

    // Observer / Mux / Scope branch
    add_conn(base + 7, 200, base + 16, 100);
    add_conn(base + 0, 200, base + 17, 100);
    add_conn(base + 16, 200, base + 17, 101);
    add_conn(base + 9, 200, base + 17, 102);
    add_conn(base + 17, 200, base + 18, 100);

    // Plant disturbance + serial outer->inner cascade bridge
    add_conn(base + 19, 200, base + 9, 101);
    if (!is_outer) {
      add_conn(base - kChannelBlocks + 9, 200, base + 0, 100);
    }
  }

  if (rem > 0) {
    const unsigned rem_row =
        num_channels == 0 ? 0 : (num_channels + tiles_per_row - 1) / tiles_per_row;
    const double oy = static_cast<double>(rem_row) * kPitchY;
    const Id rem_base = static_cast<Id>(num_channels) * kChannelBlocks;
    for (unsigned i = 0; i < rem; ++i) {
      const Id bid = rem_base + static_cast<Id>(i);
      const double x = 20.0 + static_cast<double>(i) * 120.0;
      if (rem == 1) {
        add_block(bid, x, oy + 76.0, 56.0, 36.0, {right_pin(200, 0.5)},
                  ControlBlockRole::kConstant, "Const_tail", "1.0");
      } else if (i == 0) {
        add_block(bid, x, oy + 82.0, 56.0, 28.0, {right_pin(200, 0.5)},
                  ControlBlockRole::kInport, "In_tail", "");
      } else if (i + 1 == rem) {
        add_block(bid, x, oy + 82.0, 56.0, 28.0, {left_pin(100, 0.5)},
                  ControlBlockRole::kOutport, "Out_tail", "");
      } else {
        add_block(bid, x, oy + 76.0, 56.0, 40.0,
                  {left_pin(100, 0.5), right_pin(200, 0.5)},
                  ControlBlockRole::kGain, "Gain_tail_" + std::to_string(i),
                  "1.0");
      }
      if (i > 0) {
        add_conn(rem_base + static_cast<Id>(i - 1), 200, bid, 100);
      }
    }
  }

  return t;
}

}  // namespace localroute

#endif  // LOCALROUTE_TESTS_TOPOLOGY_GENERATOR_H_
