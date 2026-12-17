// Routing mode, visual preview toggles, and HUD visibility setters.
// Applies runtime configuration flags and triggers canvas repaints.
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
#include "canvas/core/theme_config.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"
#include "localroute/topology_generator.h"

using namespace canvas::core;

using namespace canvas_geometry;

void CanvasWidget::SetRouteMode(RouteMode new_mode) {
  if (mode_ == new_mode) return;
  if (interaction_.pointer.drag_kind != DragKind::kNone) CommitActiveDrag();
  ClearUndoPreservingChanges();
  async_timer_.stop();
  localroute::LocalOrthogonalRouter model = ActiveView().Clone();
  model.set_enable_channel_nudging(scene_.visual.channel_nudging);
  async_router_.reset();
  sync_router_.reset();
  mode_ = new_mode;

  QElapsedTimer timer;
  timer.start();
  if (mode_ == RouteMode::kSync) {
    sync_router_ =
        std::make_unique<localroute::LocalOrthogonalRouter>(std::move(model));
    sync_router_->RouteAllParallel();
  } else {
    async_router_ =
        std::make_unique<localroute::AsyncLocalRouter>(std::move(model));
    async_router_->Prioritize(
        WorldViewportRect(),
        std::vector<localroute::Id>(interaction_.selection.blocks.begin(),
                                    interaction_.selection.blocks.end()));
    async_router_->StartAll();
    EnsureAsyncTimerRunning();
  }
  render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(render_state_.metrics.route_time_ms);
  SyncRouterEquipotentialNets();
  RebuildRouteCache();
  update();
  emit StatusChanged();
}

void CanvasWidget::SetEnableChannelNudging(bool enabled) {
  if (scene_.visual.channel_nudging == enabled) return;
  if (interaction_.pointer.drag_kind != DragKind::kNone) CommitActiveDrag();
  scene_.visual.channel_nudging = enabled;
  ClearUndoPreservingChanges();
  if (!enabled) {
    async_timer_.stop();
    const auto& cur = ActiveView();
    std::vector<std::pair<localroute::Id, localroute::Route>> user_routes;
    for (const auto& kv : cur.all_routes()) {
      if (kv.second.user_modified &&
          kv.second.status != localroute::Status::kPending &&
          kv.second.points.size() >= 2) {
        user_routes.emplace_back(kv.first, kv.second);
      }
    }
    localroute::Config cfg = cur.config();
    cfg.enable_channel_nudging = false;
    localroute::LocalOrthogonalRouter fresh(cfg);
    for (const auto& kv : cur.all_blocks()) fresh.AddBlock(kv.second);
    for (const auto& kv : cur.all_conns()) fresh.AddConnector(kv.second);
    async_router_.reset();
    sync_router_.reset();
    QElapsedTimer timer;
    timer.start();
    if (mode_ == RouteMode::kSync) {
      sync_router_ =
          std::make_unique<localroute::LocalOrthogonalRouter>(std::move(fresh));
      sync_router_->RouteAllParallel();
      for (const auto& kv : user_routes) {
        sync_router_->RestoreRoute(kv.first, kv.second);
      }
    } else {
      async_router_ =
          std::make_unique<localroute::AsyncLocalRouter>(std::move(fresh));
      async_router_->Prioritize(
          WorldViewportRect(),
          std::vector<localroute::Id>(interaction_.selection.blocks.begin(),
                                      interaction_.selection.blocks.end()));
      async_router_->StartAll();
      for (const auto& kv : user_routes) {
        async_router_->RestoreRoute(kv.first, kv.second);
      }
      EnsureAsyncTimerRunning();
    }
    render_state_.metrics.route_time_ms =
        static_cast<double>(timer.nsecsElapsed()) / 1e6;
    RecordRouteSample(render_state_.metrics.route_time_ms);
    SyncRouterEquipotentialNets();
    RebuildRouteCache();
    update();
    emit StatusChanged();
    return;
  }
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->set_enable_channel_nudging(true);
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->set_enable_channel_nudging(true);
  }
  RouteAll();
}

void CanvasWidget::SetHighlightFallback(bool enabled) {
  if (scene_.visual.highlight_fallback == enabled) return;
  scene_.visual.highlight_fallback = enabled;
  update();
}

void CanvasWidget::SetCompilationVisualPreviewEnabled(bool enabled) {
  scene_.visual.compilation_preview_enabled = enabled;
  update();
}

void CanvasWidget::SetSimulationVisualPreviewEnabled(bool enabled) {
  if (scene_.visual.simulation_preview_enabled == enabled) return;
  scene_.visual.simulation_preview_enabled = enabled;
  if (ApplySimulationPreviewDefaults()) MarkProjectModified();
  update();
}

bool CanvasWidget::ApplySimulationPreviewDefaults() {
  const bool enabled = scene_.visual.simulation_preview_enabled;
  const auto& view = ActiveView();
  std::vector<localroute::Id> ids;
  ids.reserve(view.all_conns().size());
  for (const auto& entry : view.all_conns()) ids.push_back(entry.first);
  std::sort(ids.begin(), ids.end());
  const std::vector<std::pair<std::string, std::string>> bus_values = {
      {"vel", "1.25"}, {"pos", "0.42"}, {"ok", "true"}};
  const std::string text = enabled ? "no data yet" : "";
  bool changed = false;
  auto assign = [&changed](auto& target, const auto& value) {
    if (target == value) return;
    target = value;
    changed = true;
  };
  for (std::size_t i = 0; i < ids.size(); ++i) {
    CanvasSignalState& state = canvas_model_.EnsureSignal(ids[i]);
    // Only the runtime preview flag is omitted from the project file.
    state.simulation_preview_state = enabled;
    assign(state.simulation_value_visible, enabled && i % 3 == 0);
    assign(state.value_state,
           enabled ? PortValueState::kNoData : PortValueState::kNone);
    assign(state.value_text, text);
    if (enabled && state.type == SignalType::kVirtualBus) {
      assign(state.bus_leaf_values, bus_values);
    } else if (!enabled && !state.bus_leaf_values.empty()) {
      state.bus_leaf_values.clear();
      changed = true;
    }
  }
  return changed;
}

void CanvasWidget::SetWideLinesPreviewEnabled(bool enabled) {
  scene_.visual.wide_lines_preview_enabled = enabled;
  update();
}
void CanvasWidget::SetSampleTimeTextPreviewEnabled(bool enabled) {
  scene_.visual.sample_time_text_preview_enabled = enabled;
  update();
}
void CanvasWidget::SetLogAndTestpointOverlayEnabled(bool enabled) {
  scene_.visual.log_testpoint_overlay_enabled = enabled;
  update();
}
void CanvasWidget::SetEditTimeDiagnosticsEnabled(bool enabled) {
  scene_.visual.edit_time_diagnostics_enabled = enabled;
  update();
}
void CanvasWidget::SetPhysicalDomainsColorEnabled(bool enabled) {
  scene_.visual.physical_domains_color_enabled = enabled;
  update();
}
void CanvasWidget::SetHudVisible(bool visible) {
  if (scene_.visual.hud_visible == visible) {
    return;
  }
  scene_.visual.hud_visible = visible;
  if (!scene_.visual.hud_visible) {
    scene_.visual.hud_close_hovered = false;
  }
  update();
  emit StatusChanged();
}
void CanvasWidget::SetScrollWheelControlsZoom(bool enabled) {
  interaction_config_.scroll_wheel_controls_zoom = enabled;
}
void CanvasWidget::SetMarqueeSelectionPolicy(MarqueeSelectionPolicy policy) {
  interaction_config_.block_selection = policy;
  interaction_config_.wire_selection = policy;
}
void CanvasWidget::SetCrossStyle(CrossStyle style) {
  interaction_config_.cross_style = style;
  update();
}

void CanvasWidget::BindConfigService(canvas::core::ConfigService* service) {
  if (config_service_ == service) return;
  if (config_service_) {
    disconnect(config_service_, nullptr, this, nullptr);
  }
  config_service_ = service;
  if (!config_service_) return;
  ApplyThemeConfig(config_service_->theme());
  ApplyInteractionConfig(config_service_->interaction());
  connect(config_service_, &canvas::core::ConfigService::ThemeConfigChanged,
          this, [this]() {
            if (config_service_) ApplyThemeConfig(config_service_->theme());
          });
  connect(config_service_,
          &canvas::core::ConfigService::InteractionConfigChanged, this,
          [this]() {
            if (config_service_) {
              ApplyInteractionConfig(config_service_->interaction());
            }
          });
}

void CanvasWidget::ApplyThemeConfig(const ThemeConfig& cfg) {
  theme_config_ = cfg;
  canvas::core::NormalizeThemeWidths(&theme_config_);
  scene_.visual.modern_theme_enabled = cfg.modern_theme_enabled;
  InvalidateOffscreenCaches();
  update();
  emit StatusChanged();
}

void CanvasWidget::ApplyInteractionConfig(const InteractionConfig& cfg) {
  if (const char* field = cfg.InvalidRoutingOrTimingField()) {
    qWarning("Invalid interaction setting: %s", field);
    return;
  }
  interaction_config_ = cfg;
  if (overlays_.action_bar) {
    overlays_.action_bar->SetHoverDelays(cfg.action_bar_expand_delay_ms,
                                         cfg.action_bar_exit_grace_ms);
  }
  canvas::core::NormalizeInteractionBounds(&interaction_config_);
  const double pin_stub =
      std::max(0.0, interaction_config_.preferred_pin_stub_world_px);
  const double min_dst_stub =
      std::max(0.0, interaction_config_.minimum_destination_stub_world_px);
  if (sync_router_) {
    sync_router_->set_stub_lengths(pin_stub, min_dst_stub);
  }
  if (async_router_) {
    async_router_->set_stub_lengths(pin_stub, min_dst_stub);
  }
  for (auto& page : scene_.pages.saved_pages) {
    if (page.second && page.second->router) {
      page.second->router->set_stub_lengths(pin_stub, min_dst_stub);
    }
  }
  edge_scroll_timer_.setInterval(interaction_config_.edge_scroll_interval_ms);
  space_hold_timer_.setInterval(interaction_config_.minimap_delay_ms);
  hover_name_timer_.setInterval(
      std::max(0, interaction_config_.block_name_hover_delay_ms));
  const std::size_t max_undo_limit = std::max<std::size_t>(
      1, interaction_config_.auto_layout_max_undo_snapshots);
  while (scene_.pages.large_auto_arrange_cmds.size() > max_undo_limit) {
    CanvasEditCommand* oldest = scene_.pages.large_auto_arrange_cmds.front();
    scene_.pages.large_auto_arrange_cmds.pop_front();
    if (oldest) {
      oldest->PruneRoutes();
    }
  }
  InvalidateMinimapCache(false);
  SyncMinimapTogglePill();
  update();
  emit StatusChanged();
}

void CanvasWidget::SetModernThemeEnabled(bool enabled) {
  if (scene_.visual.modern_theme_enabled == enabled &&
      theme_config_.modern_theme_enabled == enabled) {
    return;
  }
  scene_.visual.modern_theme_enabled = enabled;
  theme_config_.modern_theme_enabled = enabled;
  InvalidateOffscreenCaches();
  update();
  emit StatusChanged();
}

void CanvasWidget::InvalidateOffscreenCaches() {
  InvalidateConnectionNetCache();
  ++scene_.pages.content_preview_version;
  scene_.pages.content_preview_cache.clear();
  render_state_.minimap.image = QImage();
  render_state_.backdrop.Invalidate();
  InvalidateMinimapCache(false);
  update();
}

void CanvasWidget::SyncObservedWindowAndDpr() {
  QWindow* win = window() ? window()->windowHandle() : nullptr;
  if (win && win != observed_window_) {
    if (observed_window_) {
      disconnect(observed_window_, &QWindow::screenChanged, this, nullptr);
    }
    observed_window_ = win;
    connect(observed_window_, &QWindow::screenChanged, this,
            [this](QScreen*) { InvalidateOffscreenCaches(); });
  }
  const double dpr = std::max(1.0, devicePixelRatioF());
  if (std::abs(dpr - last_dpr_) > 1e-3) {
    last_dpr_ = dpr;
    InvalidateOffscreenCaches();
  }
}
