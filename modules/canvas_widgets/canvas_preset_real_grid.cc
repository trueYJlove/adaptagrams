// Loader for the 1338-node provincial power-grid preset on CanvasWidget.
// Parses the bundled Qt resource :/presets/real_grid_1338.tsv once on demand
// and materializes block, pin, and edge specs into the model.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QByteArray>
#include <QFile>
#include <QStringLiteral>

#include <cstdint>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

#include "canvas_widget.h"

using namespace canvas::core;

static void EnsurePresetResourceInit() {
  static std::once_flag once;
  std::call_once(once, []() { Q_INIT_RESOURCE(workbench_icons); });
}

namespace {

struct RealGridBlockSpec {
  std::uint8_t kind = 0;  // 0=station_sub, 1=pi_line, 2=line_sub, 3=xfmr
  std::uint16_t width = 0;
  std::uint16_t height = 0;
  std::uint16_t kv = 0;
  std::uint16_t pin_start = 0;
  std::uint8_t pin_count = 0;
  std::string name;
};

struct RealGridPinSpec {
  std::uint8_t side = 0;         // 0=Left, 1=Right, 2=Up, 3=Down
  std::uint16_t frac_milli = 0;  // [60..940] along pin edge
  std::string label;
};

struct RealGridEdgeSpec {
  std::uint16_t src_idx = 0;
  std::uint8_t src_pin_idx = 0;
  std::uint16_t dst_idx = 0;
  std::uint8_t dst_pin_idx = 0;
};

struct RealGridDataset {
  std::vector<RealGridBlockSpec> blocks;
  std::vector<RealGridPinSpec> pins;
  std::vector<RealGridEdgeSpec> edges;
};

unsigned ParseUint(std::string_view sv) {
  unsigned v = 0;
  for (char c : sv) {
    if (c < '0' || c > '9') break;
    v = v * 10u + static_cast<unsigned>(c - '0');
  }
  return v;
}

std::string_view NextTabField(std::string_view* line) {
  const std::size_t pos = line->find('\t');
  if (pos == std::string_view::npos) {
    const std::string_view out = *line;
    *line = {};
    return out;
  }
  const std::string_view out = line->substr(0, pos);
  line->remove_prefix(pos + 1);
  return out;
}

const RealGridDataset& LoadRealGridDataset() {
  static const RealGridDataset kDataset = []() {
    EnsurePresetResourceInit();
    RealGridDataset ds;
    QFile file(QStringLiteral(":/presets/real_grid_1338.tsv"));
    if (!file.open(QIODevice::ReadOnly)) return ds;
    const QByteArray bytes = file.readAll();
    const std::string_view data(bytes.constData(),
                                static_cast<std::size_t>(bytes.size()));
    ds.blocks.reserve(1400);
    ds.pins.reserve(3700);
    ds.edges.reserve(1900);
    std::size_t pos = 0;
    while (pos < data.size()) {
      std::size_t nl = data.find('\n', pos);
      if (nl == std::string_view::npos) nl = data.size();
      std::string_view line = data.substr(pos, nl - pos);
      pos = (nl < data.size()) ? (nl + 1) : data.size();
      if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
      if (line.empty() || line.front() == '#') continue;
      const std::string_view tag = NextTabField(&line);
      if (tag == "B") {
        RealGridBlockSpec b;
        b.kind = static_cast<std::uint8_t>(ParseUint(NextTabField(&line)));
        b.width = static_cast<std::uint16_t>(ParseUint(NextTabField(&line)));
        b.height = static_cast<std::uint16_t>(ParseUint(NextTabField(&line)));
        b.kv = static_cast<std::uint16_t>(ParseUint(NextTabField(&line)));
        b.pin_start =
            static_cast<std::uint16_t>(ParseUint(NextTabField(&line)));
        b.pin_count = static_cast<std::uint8_t>(ParseUint(NextTabField(&line)));
        b.name = std::string(line);
        ds.blocks.push_back(std::move(b));
      } else if (tag == "P") {
        RealGridPinSpec p;
        p.side = static_cast<std::uint8_t>(ParseUint(NextTabField(&line)));
        p.frac_milli =
            static_cast<std::uint16_t>(ParseUint(NextTabField(&line)));
        p.label = std::string(line);
        ds.pins.push_back(std::move(p));
      } else if (tag == "E") {
        RealGridEdgeSpec e;
        e.src_idx = static_cast<std::uint16_t>(ParseUint(NextTabField(&line)));
        e.src_pin_idx =
            static_cast<std::uint8_t>(ParseUint(NextTabField(&line)));
        e.dst_idx = static_cast<std::uint16_t>(ParseUint(NextTabField(&line)));
        e.dst_pin_idx =
            static_cast<std::uint8_t>(ParseUint(NextTabField(&line)));
        ds.edges.push_back(e);
      }
    }
    return ds;
  }();
  return kDataset;
}

}  // namespace

void CanvasWidget::LoadPresetRealProvincialGrid1338() {
  ResetCanvasStateForLoad();
  const RealGridDataset& ds = LoadRealGridDataset();
  const unsigned kBlocks = static_cast<unsigned>(ds.blocks.size());
  const unsigned kEdges = static_cast<unsigned>(ds.edges.size());
  if (kBlocks == 0) return;
  constexpr unsigned kCols = 37;
  bool auto_switched_async = false;
#ifndef NDEBUG
  if (mode_ == RouteMode::kSync) {
    mode_ = RouteMode::kAsync;
    auto_switched_async = true;
  }
#endif

  localroute::Config cfg = canvas_widget_detail::BuildRouterConfig(
      scene_.visual.channel_nudging, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  scene_.routing.next_block_id = kBlocks + 1;
  scene_.routing.next_conn_id = kEdges + 1;

  for (unsigned idx = 0; idx < kBlocks; ++idx) {
    const RealGridBlockSpec& spec = ds.blocks[idx];
    const localroute::Id bid = static_cast<localroute::Id>(idx + 1u);
    // Bijectively scramble slots (gcd(257, 1338) == 1) on a non-overlapping
    // grid so Auto Arrange (Ctrl+Shift+A) demonstrates full topological
    // untangling.
    const unsigned slot = (idx * 257u + 73u) % kBlocks;
    const unsigned row = slot / kCols;
    const unsigned col = slot % kCols;
    const double cell_cx = static_cast<double>(col) * 280.0 + 140.0;
    const double cell_cy = static_cast<double>(row) * 260.0 + 130.0;
    const double w = static_cast<double>(spec.width);
    const double h = static_cast<double>(spec.height);
    const localroute::Rect rect{cell_cx - 0.5 * w, cell_cy - 0.5 * h,
                                cell_cx + 0.5 * w, cell_cy + 0.5 * h};

    std::vector<localroute::Pin> pins;
    pins.reserve(spec.pin_count);
    std::vector<canvas::core::PortElementLabel> port_lbls;
    port_lbls.reserve(spec.pin_count);
    for (unsigned pi = 0; pi < spec.pin_count; ++pi) {
      const RealGridPinSpec& ps = ds.pins[spec.pin_start + pi];
      const double frac = static_cast<double>(ps.frac_milli) * 0.001;
      double px = 0.0;
      double py = 0.0;
      unsigned dirs = localroute::kLeft;
      switch (ps.side) {
        case 0:
          px = 0.0;
          py = frac;
          dirs = localroute::kLeft;
          break;
        case 1:
          px = 1.0;
          py = frac;
          dirs = localroute::kRight;
          break;
        case 2:
          px = frac;
          py = 0.0;
          dirs = localroute::kUp;
          break;
        default:
          px = frac;
          py = 1.0;
          dirs = localroute::kDown;
          break;
      }
      const localroute::Id pid = static_cast<localroute::Id>(100u + pi);
      pins.push_back({pid, px, py, dirs});
      if (!ps.label.empty()) {
        port_lbls.push_back({pid, ps.label, "", true});
      }
    }
    initial.AddBlock({bid, rect, std::move(pins)});

    CanvasBlockState& st = canvas_model_.EnsureBlock(bid, spec.name);
    st.name = spec.name;
    st.domain = PhysicalDomain::kElectrical;
    st.voltage_level_kv = static_cast<double>(spec.kv);
    st.sample_time = "Cont";
    st.port_labels = std::move(port_lbls);
    st.z_order = canvas_model_.NextZOrder();
    if (spec.kind == 0u || spec.kind == 2u) {
      st.kind = BlockKind::kSubsystem;
      st.shape = BlockShape::kSubsystem;
      st.type_id = "builtin.ports.subsystem";
    } else if (spec.kind == 1u) {
      st.kind = BlockKind::kPhysicalComponent;
      st.shape = BlockShape::kStandardRect;
      st.type_id = "builtin.power.transmission_line";
    } else {
      st.kind = BlockKind::kPhysicalComponent;
      st.shape = BlockShape::kStandardRect;
      st.type_id = "builtin.power.two_winding_xfmr";
    }
  }

  for (unsigned e = 0; e < kEdges; ++e) {
    const RealGridEdgeSpec& es = ds.edges[e];
    const localroute::Id cid = static_cast<localroute::Id>(e + 1u);
    const localroute::Id src_b = static_cast<localroute::Id>(es.src_idx + 1u);
    const localroute::Id src_p =
        static_cast<localroute::Id>(100u + es.src_pin_idx);
    const localroute::Id dst_b = static_cast<localroute::Id>(es.dst_idx + 1u);
    const localroute::Id dst_p =
        static_cast<localroute::Id>(100u + es.dst_pin_idx);
    initial.AddConnector({cid, src_b, src_p, dst_b, dst_p});
    CanvasSignalState& sig = canvas_model_.EnsureSignal(cid);
    sig.type = SignalType::kPhysical;
    sig.domain = PhysicalDomain::kElectrical;
    sig.sample_time = "Cont";
  }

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
