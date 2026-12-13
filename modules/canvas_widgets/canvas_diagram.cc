// Page-local signal propagation and the Ctrl+D edit transaction.
// See docs/guide/14_canvas_widgets_and_app.md

#include <algorithm>
#include <limits>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "canvas_widget.h"

namespace {

using Id = localroute::Id;
using Fields = EditPayload::DiagramFields;
constexpr int kMaxDimension = 65536;
constexpr std::size_t kNone = std::numeric_limits<std::size_t>::max();

// Only Bus Creator inputs and page-local Goto tags combine incoming signals.
// No transfer is implied by an ordinary block having both inputs and outputs.
struct Rule {
  bool creator = false;
  int width = 0;
  bool bus = false;
  std::vector<std::size_t> dependencies;

  void Include(int dimension, bool is_bus) {
    width = creator ? std::min(kMaxDimension, width + dimension)
                    : std::max(width, dimension);
    bus = bus || is_bus || creator;
  }
};

struct Components {
  std::vector<std::size_t> index;
  std::vector<std::vector<std::size_t>> ordered;
};

// Iterative Tarjan. Edges point to dependencies, so components are emitted
// inputs first. In particular, a deep DAG requires no fixed-point sweeps.
Components Decompose(const std::vector<Rule>& rules) {
  Components result;
  result.index.assign(rules.size(), kNone);
  std::vector<std::size_t> dfn(rules.size(), kNone);
  std::vector<std::size_t> low(rules.size());
  std::vector<std::size_t> pending;
  struct Frame {
    std::size_t node;
    std::size_t next;
  };
  std::vector<Frame> dfs;
  std::size_t clock = 0;
  const auto discover = [&](std::size_t u) {
    dfn[u] = low[u] = clock++;
    pending.push_back(u);
    dfs.push_back({u, 0});
  };
  for (std::size_t start = 0; start < rules.size(); ++start) {
    if (dfn[start] != kNone) continue;
    discover(start);
    while (!dfs.empty()) {
      const std::size_t u = dfs.back().node;
      const auto& edges = rules[u].dependencies;
      if (dfs.back().next < edges.size()) {
        const std::size_t v = edges[dfs.back().next++];
        if (dfn[v] == kNone) {
          discover(v);
        } else if (result.index[v] == kNone) {
          low[u] = std::min(low[u], dfn[v]);
        }
        continue;
      }
      if (low[u] == dfn[u]) {
        const std::size_t index = result.ordered.size();
        auto& members = result.ordered.emplace_back();
        for (;;) {
          const auto v = pending.back();
          pending.pop_back();
          result.index[v] = index;
          members.push_back(v);
          if (v == u) break;
        }
      }
      dfs.pop_back();
      if (!dfs.empty()) {
        auto& parent = low[dfs.back().node];
        parent = std::min(parent, low[u]);
      }
    }
  }
  return result;
}

bool Evaluate(std::vector<Rule>& rules) {
  auto groups = Decompose(rules);
  bool cut_feedback = false;
  for (std::size_t i = 0; i < rules.size(); ++i) {
    auto& rule = rules[i];
    if (!rule.creator) continue;
    // As before, each same-SCC input to a creator contributes exactly one.
    // Cutting those dependencies makes all remaining cycles tag-only.
    auto& deps = rule.dependencies;
    const auto end = std::remove_if(deps.begin(), deps.end(), [&](auto src) {
      return groups.index[src] == groups.index[i];
    });
    if (end != deps.end()) {
      cut_feedback = true;
      for (auto it = end; it != deps.end(); ++it) rule.Include(1, false);
    }
    deps.erase(end, deps.end());
  }
  if (cut_feedback) groups = Decompose(rules);

  // Every member of a tag-only cycle reaches every other member. The least
  // fixed point is the max/OR of all external inputs, never stale wire data.
  for (const auto& group : groups.ordered) {
    int width = 1;
    bool bus = false;
    for (auto i : group) {
      auto& rule = rules[i];
      for (auto src : rule.dependencies) {
        if (groups.index[src] == groups.index[i]) {
          if (rule.creator) return false;
          continue;
        }
        rule.Include(rules[src].width, rules[src].bus);
      }
      width = std::max(width, rule.width);
      bus = bus || rule.bus;
    }
    for (auto i : group) {
      rules[i].width = width;
      rules[i].bus = bus;
    }
  }
  return true;
}

const std::string& Tag(const CanvasBlockState& block) {
  return block.tag.empty() ? block.main_parameter : block.tag;
}

bool IsAutomatic(SignalType type) {
  return type == SignalType::kScalar || type == SignalType::kVirtualBus ||
         type == SignalType::kPhysical;
}

}  // namespace

void CanvasWidget::UpdateDiagram() {
  if (GuardCanvasLocked()) return;
  const auto& conns = ActiveView().all_conns();
  std::unordered_map<Id, std::size_t> creators;
  std::unordered_map<std::string, std::size_t> tags;
  std::vector<Rule> rules;
  const auto target = [&](Id id) {
    const auto* block = canvas_model_.FindBlock(id);
    if (!block) return kNone;
    if (block->kind == BlockKind::kBusCreator) {
      const auto [it, added] = creators.emplace(id, rules.size());
      if (added) rules.emplace_back().creator = true;
      return it->second;
    }
    if ((block->kind == BlockKind::kGoto ||
         block->shape == BlockShape::kGoto) &&
        !Tag(*block).empty()) {
      const auto [it, added] = tags.emplace(Tag(*block), rules.size());
      if (added) rules.emplace_back();
      return it->second;
    }
    return kNone;
  };
  struct Wire {
    Id id;
    std::size_t target;
    std::size_t source = kNone;
    Fields before;
    Fields after;
  };
  std::vector<Wire> wires;
  wires.reserve(conns.size());
  for (const auto& [id, conn] : conns) {
    auto& wire = wires.emplace_back();
    wire.id = id;
    wire.target = target(conn.dst);
  }

  for (auto& wire : wires) {
    const auto& conn = conns.at(wire.id);
    if (const auto* sig = canvas_model_.FindSignal(wire.id)) {
      wire.before = {sig->type, sig->domain, sig->signal_dimension};
    }
    auto& value = wire.after;
    value = wire.before;
    value.width = std::clamp(value.width, 1, kMaxDimension);
    const auto domain = EffectivePinDomain(conn.src, conn.sp);
    if (domain != PhysicalDomain::kNone &&
        domain == EffectivePinDomain(conn.dst, conn.dp)) {
      value.type = SignalType::kPhysical;
      value.domain = domain;
    } else if (IsAutomatic(value.type)) {
      // An unmatched From keeps an explicit width, not a previous bus result.
      if (value.type == SignalType::kVirtualBus) value.width = 1;
      value.type = SignalType::kScalar;
      value.domain = PhysicalDomain::kNone;
      if (const auto* block = canvas_model_.FindBlock(conn.src)) {
        if (block->kind == BlockKind::kBusCreator) {
          value.type = SignalType::kVirtualBus;
          value.width = 1;
          const auto it = creators.find(conn.src);
          if (it != creators.end()) wire.source = it->second;
        } else if (block->kind == BlockKind::kFrom ||
                   block->shape == BlockShape::kFrom) {
          const auto it = tags.find(Tag(*block));
          if (it != tags.end()) wire.source = it->second;
        }
      }
    }
    if (wire.target == kNone) continue;
    auto& consumer = rules[wire.target];
    if (wire.source == kNone) {
      consumer.Include(value.width, value.type == SignalType::kVirtualBus);
    } else {
      consumer.dependencies.push_back(wire.source);
    }
  }

  if (!Evaluate(rules)) {
    emit StatusMessageRequested(
        QStringLiteral("信号反馈无法解析，模型未更改。"));
    return;
  }
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kUpdateDiagram;
  for (const auto& wire : wires) {
    Fields value = wire.after;
    if (wire.source != kNone) {
      const auto& rule = rules[wire.source];
      value.type = rule.bus ? SignalType::kVirtualBus : SignalType::kScalar;
      value.width = rule.width;
    }
    const auto& old = wire.before;
    if (value.type != old.type || value.domain != old.domain ||
        value.width != old.width) {
      cmd.diagram_changes.push_back({wire.id, old, value});
    }
  }
  if (!cmd.diagram_changes.empty()) {
    PushEditPayload(std::move(cmd), QStringLiteral("Update Diagram"),
                    /*already_applied=*/false);
  } else {
    SyncRouterEquipotentialNets();
    SyncActionBarOverlay();
    update();
    emit StatusChanged();
  }
  emit StatusMessageRequested(QStringLiteral("模型已更新 (Ctrl+D)"));
}
