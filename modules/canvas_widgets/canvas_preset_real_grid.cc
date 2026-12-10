// Loader for the 1338-node provincial power-grid preset on CanvasWidget.
// Materializes embedded real-grid block, pin, and edge specs into the model.
// See docs/guide/14_canvas_widgets_and_app.md

#include <cstdint>
#include <vector>

#include "canvas_preset_real_grid_data.h"
#include "canvas_widget.h"

using canvas_widget_detail::kRealGridBlocks;
using canvas_widget_detail::kRealGridEdges;
using canvas_widget_detail::kRealGridPins;
using canvas_widget_detail::RealGridBlockSpec;
using canvas_widget_detail::RealGridEdgeSpec;
using canvas_widget_detail::RealGridPinSpec;

void CanvasWidget::LoadPresetRealProvincialGrid1338() {
  ResetCanvasStateForLoad();
  const unsigned kBlocks =
      static_cast<unsigned>(canvas_widget_detail::kRealGridBlockCount);
  const unsigned kEdges =
      static_cast<unsigned>(canvas_widget_detail::kRealGridEdgeCount);
  constexpr unsigned kCols = 37;
  bool auto_switched_async = false;
#ifndef NDEBUG
  if (mode_ == RouteMode::kSync) {
    mode_ = RouteMode::kAsync;
    auto_switched_async = true;
  }
#endif

  localroute::Config cfg = canvas_widget_detail::BuildRouterConfig(
      channel_nudging_, interaction_config_);
  localroute::LocalOrthogonalRouter initial(cfg);
  next_block_id_ = kBlocks + 1;
  next_conn_id_ = kEdges + 1;

  for (unsigned idx = 0; idx < kBlocks; ++idx) {
    const RealGridBlockSpec& spec = kRealGridBlocks[idx];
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
      const RealGridPinSpec& ps = kRealGridPins[spec.pin_start + pi];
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
      if (ps.label && ps.label[0] != '\0') {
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
    const RealGridEdgeSpec& es = kRealGridEdges[e];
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
