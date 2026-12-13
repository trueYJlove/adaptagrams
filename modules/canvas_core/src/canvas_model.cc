// Implements CanvasModel state mutations, TeX expansion, and net-ID grouping.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#include "canvas/core/canvas_model.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <limits>
#include <utility>

#include "canvas/core/theme_config.h"
#include "localroute/local_orthogonal_router.h"

namespace canvas::core {

CanvasBlockState& CanvasModel::EnsureBlock(localroute::Id id,
                                           std::string default_name) {
  auto [it, inserted] = blocks_.try_emplace(id);
  if (inserted) {
    it->second.name = std::move(default_name);
    it->second.z_order = NextZOrder();
  }
  return it->second;
}

CanvasSignalState& CanvasModel::EnsureSignal(localroute::Id id) {
  auto [it, inserted] = signals_.try_emplace(id);
  if (inserted) {
    it->second.z_order = NextZOrder();
  }
  return it->second;
}

CanvasBlockState* CanvasModel::FindBlock(localroute::Id id) {
  const auto it = blocks_.find(id);
  return it == blocks_.end() ? nullptr : &it->second;
}

const CanvasBlockState* CanvasModel::FindBlock(localroute::Id id) const {
  const auto it = blocks_.find(id);
  return it == blocks_.end() ? nullptr : &it->second;
}

CanvasSignalState* CanvasModel::FindSignal(localroute::Id id) {
  const auto it = signals_.find(id);
  return it == signals_.end() ? nullptr : &it->second;
}

const CanvasSignalState* CanvasModel::FindSignal(localroute::Id id) const {
  const auto it = signals_.find(id);
  return it == signals_.end() ? nullptr : &it->second;
}

void CanvasModel::RemoveBlock(localroute::Id id) { blocks_.erase(id); }

void CanvasModel::RemoveSignal(localroute::Id id) { signals_.erase(id); }

void CanvasModel::AddDanglingSignal(CanvasDanglingSignal signal) {
  if (signal.z_order == 0) {
    signal.z_order = NextZOrder();
  }
  dangling_signals_.push_back(std::move(signal));
}

void CanvasModel::RemoveDanglingSignal(localroute::Id id) {
  dangling_signals_.erase(
      std::remove_if(
          dangling_signals_.begin(), dangling_signals_.end(),
          [id](const CanvasDanglingSignal& signal) { return signal.id == id; }),
      dangling_signals_.end());
}

void CanvasModel::ClearHealingPrompts() {
  for (CanvasDanglingSignal& d : dangling_signals_) {
    d.healing_prompt = false;
  }
  healing_pairs_.clear();
}

void CanvasModel::RestoreZOrder() {
  auto include = [this](std::uint64_t z) {
    next_z_order_ = std::max(next_z_order_, z + 1);
  };
  for (const auto& entry : blocks_) include(entry.second.z_order);
  for (const auto& entry : signals_) include(entry.second.z_order);
  for (const auto& ann : annotations_) include(ann.z_order);
  for (const auto& d : dangling_signals_) {
    include(d.z_order);
    include(d.visual.z_order);
  }
}

bool CanvasModel::RecoverPageIds(
    const localroute::LocalOrthogonalRouter& router, PageIdCounters* next,
    std::string* error) {
  using localroute::Id;
  PageIdCounters ids;
  auto fail = [error](const char* kind, Id id) {
    if (error)
      *error = std::string("invalid, exhausted or duplicate ") + kind + " id " +
               std::to_string(id);
    return false;
  };
  auto advance = [](Id id, Id* counter) {
    // ID 0 denotes absence, UINT_MAX is also used as a hit-test sentinel.
    if (!id || id >= std::numeric_limits<Id>::max() - 1) return false;
    *counter = std::max(*counter, id + 1);
    return true;
  };
  for (const auto& kv : router.all_blocks()) {
    if (!advance(kv.first, &ids.block)) return fail("block", kv.first);
  }
  for (const auto& kv : router.all_conns()) {
    if (!advance(kv.first, &ids.connection)) return fail("connector", kv.first);
  }
  std::unordered_set<Id> seen;
  for (const auto& d : dangling_signals_) {
    if (!advance(d.id, &ids.connection) || router.all_conns().count(d.id) ||
        !seen.insert(d.id).second) {
      return fail("dangling signal", d.id);
    }
  }
  seen.clear();
  for (const auto& pair : healing_pairs_) {
    if (!advance(pair.id, &ids.healing) || !seen.insert(pair.id).second) {
      return fail("healing pair", pair.id);
    }
  }
  seen.clear();
  for (const auto& ann : annotations_) {
    if (!advance(ann.id, &ids.annotation) || !seen.insert(ann.id).second) {
      return fail("annotation", ann.id);
    }
    for (const auto& ac : ann.connectors) {
      if (!advance(ac.id, &ids.annotation))
        return fail("annotation link", ac.id);
    }
  }
  // Historical showcase and duplicated areas reused link IDs. Nothing
  // references the link itself: keep all target IDs, repair only collisions.
  for (auto& ann : annotations_) {
    for (auto& ac : ann.connectors) {
      if (seen.insert(ac.id).second) continue;
      ac.id = ids.annotation;
      if (!advance(ac.id, &ids.annotation))
        return fail("annotation link", ac.id);
      seen.insert(ac.id);
    }
  }
  RestoreZOrder();
  *next = ids;
  return true;
}

void CanvasModel::Clear() {
  blocks_.clear();
  signals_.clear();
  annotations_.clear();
  hierarchy_.clear();
  dangling_signals_.clear();
  healing_pairs_.clear();
  viewmarks_.clear();
  show_signal_dimensions_ = false;
  hide_automatic_block_names_ = true;
  next_z_order_ = 1;
}

std::string CanvasModel::UniqueCopyName(const std::string& base) const {
  return CopyNameBatch(*this).Allocate(base);
}

bool CopyNameBatch::TryReserve(const std::string& name) {
  // A few direct probes cost less than copying every name for a single drag.
  // Promote once, even for one block if it has a long run of occupied suffixes.
  if (probes_until_index_ > 0) {
    if (--probes_until_index_ == 0) {
      used_.reserve(model_.blocks().size() + used_.size());
      for (const auto& entry : model_.blocks()) used_.insert(entry.second.name);
    } else {
      for (const auto& entry : model_.blocks()) {
        if (entry.second.name == name) return false;
      }
    }
  }
  return used_.insert(name).second;
}

std::string CopyNameBatch::Allocate(const std::string& base) {
  if (TryReserve(base)) return base;
  std::string stem = base;
  while (!stem.empty() &&
         std::isdigit(static_cast<unsigned char>(stem.back()))) {
    stem.pop_back();
  }
  if (stem.empty()) {
    stem = base;
  }
  // Every smaller suffix is already taken and this batch never frees names.
  // Still probe used_: a free base from a different copy can fill a gap.
  auto& suffix = last_suffix_[stem];
  for (;;) {
    std::string candidate = stem + std::to_string(++suffix);
    if (TryReserve(candidate)) return candidate;
  }
}

bool CanvasModel::BlockShouldShowName(localroute::Id id, bool hovered,
                                      bool selected) const {
  const CanvasBlockState* visual = FindBlock(id);
  if (!visual || visual->name.empty()) {
    return false;
  }
  if (hovered) {
    return true;
  }
  if (visual->force_hide_name) {
    return false;
  }
  if (visual->force_show_name || visual->manually_renamed ||
      !visual->generated_name || IsSemanticShowNameShape(visual->shape) ||
      !hide_automatic_block_names_) {
    return true;
  }
  return selected;
}

bool ShouldRenderContentPreview(const CanvasBlockState& block, double block_w,
                                double block_h, double zoom, int nesting_depth,
                                bool modern_theme_enabled,
                                const ThemeConfig& theme) {
  // 7 canonical suppression rules:
  // 1) Classic theme or per-block preview opt-out
  if (!modern_theme_enabled || !block.content_preview_enabled) {
    return false;
  }
  // 2) Only hierarchy container blocks render internal preview
  if (block.shape != BlockShape::kSubsystem &&
      block.shape != BlockShape::kModelReference) {
    return false;
  }
  // 3) Masked / custom-icon blocks hide underlying contents
  if (block.opaque_mask || block.has_custom_mask_image) {
    return false;
  }
  // 4) Access-restricted or unloaded referenced models hide contents
  if (block.no_read_or_write || block.protected_or_unloaded_model) {
    return false;
  }
  // 5) Hierarchy nesting depth cap
  if (nesting_depth > theme.content_preview_max_depth) {
    return false;
  }
  // 6) Minimum world-space block dimensions
  if (block_w < theme.content_preview_min_block_width_px ||
      block_h < theme.content_preview_min_block_height_px) {
    return false;
  }
  // 7) Minimum screen-space pixel dimensions at current zoom
  if (block_w * zoom < theme.content_preview_min_screen_px ||
      block_h * zoom < theme.content_preview_min_screen_px) {
    return false;
  }
  return true;
}

std::string ExpandTeXSymbols(const std::string& input) {
  struct Mapping {
    const char* tex;
    const char* utf8;
  };
  static constexpr std::array<Mapping, 23> kTeXMap{{
      {"\\rightarrow", "\xE2\x86\x92"},
      {"\\epsilon", "\xCE\xB5"},
      {"\\lambda", "\xCE\xBB"},
      {"\\sigma", "\xCF\x83"},
      {"\\alpha", "\xCE\xB1"},
      {"\\theta", "\xCE\xB8"},
      {"\\omega", "\xCF\x89"},
      {"\\Delta", "\xCE\x94"},
      {"\\Omega", "\xCE\xA9"},
      {"\\Sigma", "\xCE\xA3"},
      {"\\times", "\xC3\x97"},
      {"\\infty", "\xE2\x88\x9E"},
      {"\\beta", "\xCE\xB2"},
      {"\\gamma", "\xCE\xB3"},
      {"\\delta", "\xCE\xB4"},
      {"\\tau", "\xCF\x84"},
      {"\\phi", "\xCF\x86"},
      {"\\mu", "\xCE\xBC"},
      {"\\pi", "\xCF\x80"},
      {"\\pm", "\xC2\xB1"},
      {"\\leq", "\xE2\x89\xA4"},
      {"\\geq", "\xE2\x89\xA5"},
      {"\\neq", "\xE2\x89\xA0"},
  }};
  std::string out = input;
  for (const Mapping& m : kTeXMap) {
    const std::string key(m.tex);
    const std::string rep(m.utf8);
    std::size_t pos = 0;
    while ((pos = out.find(key, pos)) != std::string::npos) {
      const std::size_t after = pos + key.size();
      if (after < out.size() &&
          std::isalpha(static_cast<unsigned char>(out[after]))) {
        pos = after;
        continue;
      }
      out.replace(pos, key.size(), rep);
      pos += rep.size();
    }
  }
  return out;
}

std::string PortValueStateDisplayText(PortValueState state,
                                      const std::string& value_text) {
  switch (state) {
    case PortValueState::kNone:
      return value_text;
    case PortValueState::kNoData:
      return value_text.empty() ? std::string("no data yet") : value_text;
    case PortValueState::kGround:
      return "ground";
    case PortValueState::kAction:
      return "action";
    case PortValueState::kFunctionCall:
      return "fcn-call";
    case PortValueState::kNotADataSignal:
      return "not a data signal";
    case PortValueState::kMatrix:
      return value_text.empty() ? std::string("[m\xC3\x97n]") : value_text;
    case PortValueState::kEllipsis:
      return "...";
    case PortValueState::kClickToAddSignals:
      return "click to add signals";
    case PortValueState::kEmpty:
      return "";
    case PortValueState::kInaccessible:
      return "inaccessible";
    case PortValueState::kNotUsed:
      return "not used";
    case PortValueState::kRemoved:
      return "removed";
    case PortValueState::kOptimized:
      return "optimized";
    case PortValueState::kUnavailable:
      return "unavailable";
  }
  return value_text;
}

bool PortValueStateIsMuted(PortValueState state) {
  return state == PortValueState::kNoData ||
         state == PortValueState::kNotADataSignal ||
         state == PortValueState::kInaccessible ||
         state == PortValueState::kNotUsed || state == PortValueState::kRemoved ||
         state == PortValueState::kOptimized ||
         state == PortValueState::kUnavailable;
}

// Groups control signals by directed (src_block, src_pin) and physical wires
// via undirected Union-Find over shared (block, pin, domain) terminals so
// equipotential nets share junction dots without shorting across components.
std::unordered_map<localroute::Id, std::uint64_t> BuildConnectionNetIds(
    const std::unordered_map<localroute::Id, localroute::Conn>& conns,
    const CanvasModel* model) {
  std::unordered_map<localroute::Id, std::uint64_t> net_ids;
  net_ids.reserve(conns.size());
  if (conns.empty()) {
    return net_ids;
  }

  std::vector<localroute::Id> phys_cids;
  for (const auto& kv : conns) {
    const localroute::Id cid = kv.first;
    const localroute::Conn& c = kv.second;
    const CanvasSignalState* sig = model ? model->FindSignal(cid) : nullptr;
    if (sig && sig->type == SignalType::kPhysical) {
      phys_cids.push_back(cid);
    } else {
      net_ids.emplace(cid, (static_cast<std::uint64_t>(c.src) << 32) |
                               static_cast<std::uint64_t>(c.sp));
    }
  }
  if (phys_cids.empty()) {
    return net_ids;
  }
  std::sort(phys_cids.begin(), phys_cids.end());

  const std::size_t n = phys_cids.size();
  std::vector<std::size_t> parent(n);
  for (std::size_t i = 0; i < n; ++i) {
    parent[i] = i;
  }
  auto find_root = [&](std::size_t x) {
    while (parent[x] != x) {
      parent[x] = parent[parent[x]];
      x = parent[x];
    }
    return x;
  };
  auto unite = [&](std::size_t a, std::size_t b) {
    const std::size_t ra = find_root(a);
    const std::size_t rb = find_root(b);
    if (ra != rb) {
      if (ra < rb) {
        parent[rb] = ra;
      } else {
        parent[ra] = rb;
      }
    }
  };

  struct TermDomKey {
    localroute::Id block_id = 0;
    localroute::Id pin_id = 0;
    std::uint32_t domain = 0;
    bool operator==(const TermDomKey& o) const {
      return block_id == o.block_id && pin_id == o.pin_id &&
             domain == o.domain;
    }
  };
  struct TermDomHash {
    std::size_t operator()(const TermDomKey& k) const {
      std::size_t h = std::hash<localroute::Id>{}(k.block_id);
      h ^= std::hash<localroute::Id>{}(k.pin_id) * 0x9e3779b97f4a7c15ULL;
      h ^= std::hash<std::uint32_t>{}(k.domain) * 0x517cc1b727220a95ULL;
      return h;
    }
  };

  std::unordered_map<TermDomKey, std::size_t, TermDomHash> term_owner;
  term_owner.reserve(n * 2);
  for (std::size_t i = 0; i < n; ++i) {
    const localroute::Id cid = phys_cids[i];
    const localroute::Conn& c = conns.at(cid);
    const CanvasSignalState* sig = model->FindSignal(cid);
    const std::uint32_t dom =
        sig ? static_cast<std::uint32_t>(sig->domain) : 0u;
    const TermDomKey t1{c.src, c.sp, dom};
    const TermDomKey t2{c.dst, c.dp, dom};
    auto [it1, ins1] = term_owner.emplace(t1, i);
    if (!ins1) {
      unite(i, it1->second);
    }
    auto [it2, ins2] = term_owner.emplace(t2, i);
    if (!ins2) {
      unite(i, it2->second);
    }
  }

  for (std::size_t i = 0; i < n; ++i) {
    const std::size_t root = find_root(i);
    const std::uint64_t net_key =
        0x8000000000000000ULL | static_cast<std::uint64_t>(phys_cids[root]);
    net_ids.emplace(phys_cids[i], net_key);
  }
  return net_ids;
}

}  // namespace canvas::core
