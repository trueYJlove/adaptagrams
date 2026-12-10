// Synthetic grid and control-system topology generator declarations.
// Produces deterministic test/benchmark graphs for L0 routing and layout.
// See docs/guide/15_testing_and_benchmarks.md

#ifndef LOCALROUTE_TOPOLOGY_GENERATOR_H_
#define LOCALROUTE_TOPOLOGY_GENERATOR_H_

#include <string>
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

Topology GenerateTopology(unsigned n);
ControlSystemTopology GenerateControlSystemTopology(unsigned n);

}  // namespace localroute

#endif  // LOCALROUTE_TOPOLOGY_GENERATOR_H_
