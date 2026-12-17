// Implements JSON parsing, preset palettes, and persistence for ConfigService.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#include "canvas/core/config_service.h"

#include <QDebug>
#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include "atomic_file.h"

namespace canvas::core {

void NormalizeInteractionBounds(InteractionConfig* cfg) {
  if (!cfg) return;
  if (!std::isfinite(cfg->minimum_block_size_px) ||
      cfg->minimum_block_size_px < ThemeTokens::kMinimumBlockSizePx)
    cfg->minimum_block_size_px = ThemeTokens::kMinimumBlockSizePx;
  if (!std::isfinite(cfg->wheel_zoom_step) || cfg->wheel_zoom_step < 1.01)
    cfg->wheel_zoom_step = ThemeTokens::kWheelZoomStep;
  if (!std::isfinite(cfg->minimum_zoom) || cfg->minimum_zoom < 0.01) {
    cfg->minimum_zoom = 0.01;
  } else if (cfg->minimum_zoom > 100.0) {
    cfg->minimum_zoom = 100.0;
  }
  if (!std::isfinite(cfg->maximum_zoom) || cfg->maximum_zoom < 0.5) {
    cfg->maximum_zoom = 0.5;
  } else if (cfg->maximum_zoom > 100.0) {
    cfg->maximum_zoom = 100.0;
  }
  if (cfg->minimum_zoom > cfg->maximum_zoom) {
    std::swap(cfg->minimum_zoom, cfg->maximum_zoom);
  }
}

void NormalizeThemeWidths(ThemeConfig* cfg) {
  if (!cfg) return;
  const auto valid_width = [](double width, double fallback) {
    return std::isfinite(width) && width >= 0.5 ? width : fallback;
  };
  cfg->scalar_wire_world_px =
      valid_width(cfg->scalar_wire_world_px, ThemeTokens::kScalarWireWorldPx);
  cfg->wide_wire_world_px =
      valid_width(cfg->wide_wire_world_px, ThemeTokens::kWideWireWorldPx);
  cfg->control_wire_world_px =
      valid_width(cfg->control_wire_world_px, ThemeTokens::kControlWireWorldPx);
  // The floor is the lower argument of the wide-line renderer's [floor, 5]
  // clamp.
  cfg->wide_wire_floor_px = std::min(
      5.0, valid_width(cfg->wide_wire_floor_px, ThemeTokens::kWideWireFloorPx));
  if (!std::isfinite(cfg->mux_bar_world_width_px) ||
      cfg->mux_bar_world_width_px < ThemeTokens::kMinimumBlockSizePx)
    cfg->mux_bar_world_width_px = ThemeTokens::kMuxBarWorldWidthPx;
}

namespace {

constexpr char kThemeFileName[] = "CanvasThemeConfig.json";
constexpr char kInteractionFileName[] = "InteractionConfig.json";
constexpr int kHotReloadDebounceMs = 100;
constexpr qint64 kMaxConfigFileBytes = 4 * 1024 * 1024;

void ReadColor(const QJsonObject& obj, const char* key, std::uint32_t* target) {
  if (!target || !obj.contains(QLatin1String(key))) return;
  std::uint32_t parsed = 0;
  if (ConfigService::ParseColorHex(obj.value(QLatin1String(key)), &parsed)) {
    *target = parsed;
  }
}

void ReadDouble(const QJsonObject& obj, const char* key, double* target,
                double min_val = -1e12) {
  if (!target || !obj.contains(QLatin1String(key))) return;
  const QJsonValue v = obj.value(QLatin1String(key));
  if (!v.isDouble()) return;
  const double d = v.toDouble();
  if (std::isfinite(d) && d >= min_val) {
    *target = d;
  }
}

void ReadInt(const QJsonObject& obj, const char* key, int* target,
             int min_val = -1000000) {
  if (!target || !obj.contains(QLatin1String(key))) return;
  const QJsonValue v = obj.value(QLatin1String(key));
  if (!v.isDouble()) return;
  // Fractional and out-of-range numbers are not an explicit zero.
  const int n = v.toInt(*target);
  if (n >= min_val) {
    *target = n;
  }
}

void ReadBool(const QJsonObject& obj, const char* key, bool* target) {
  if (!target || !obj.contains(QLatin1String(key))) return;
  const QJsonValue v = obj.value(QLatin1String(key));
  if (v.isBool()) {
    *target = v.toBool();
  }
}

QString MarqueePolicyToString(MarqueeSelectionPolicy policy) {
  return policy == MarqueeSelectionPolicy::kContainment
             ? QStringLiteral("containment")
             : QStringLiteral("intersection");
}

MarqueeSelectionPolicy MarqueePolicyFromJson(const QJsonValue& val,
                                             MarqueeSelectionPolicy fallback) {
  if (!val.isString()) return fallback;
  const QString s = val.toString().trimmed().toLower();
  if (s == QLatin1String("containment")) {
    return MarqueeSelectionPolicy::kContainment;
  }
  if (s == QLatin1String("intersection")) {
    return MarqueeSelectionPolicy::kIntersection;
  }
  return fallback;
}

QString CrossStyleToString(CrossStyle style) {
  switch (style) {
    case CrossStyle::kTunnel:
      return QStringLiteral("tunnel");
    case CrossStyle::kHop:
      return QStringLiteral("hop");
    case CrossStyle::kNone:
      return QStringLiteral("none");
  }
  return QStringLiteral("tunnel");
}

CrossStyle CrossStyleFromJson(const QJsonValue& val, CrossStyle fallback) {
  if (!val.isString()) return fallback;
  const QString s = val.toString().trimmed().toLower();
  if (s == QLatin1String("tunnel")) return CrossStyle::kTunnel;
  if (s == QLatin1String("hop")) return CrossStyle::kHop;
  if (s == QLatin1String("none")) return CrossStyle::kNone;
  return fallback;
}

QString MinimapModeToString(MinimapMode mode) {
  switch (mode) {
    case MinimapMode::kAuto:
      return QStringLiteral("auto");
    case MinimapMode::kAlways:
      return QStringLiteral("always");
    case MinimapMode::kOff:
      return QStringLiteral("off");
  }
  return QStringLiteral("auto");
}

MinimapMode MinimapModeFromJson(const QJsonValue& val, MinimapMode fallback) {
  if (!val.isString()) return fallback;
  const QString s = val.toString().trimmed().toLower();
  if (s == QLatin1String("auto")) return MinimapMode::kAuto;
  if (s == QLatin1String("always")) return MinimapMode::kAlways;
  if (s == QLatin1String("off")) return MinimapMode::kOff;
  return fallback;
}

// A v1 theme key has the same owner on read and write. Keep legacy flat
// input and preset-before-override ordering outside these field bindings.
struct ThemeColor {
  const char* key;
  std::uint32_t ThemeConfig::*member;
};

struct ThemeDimension {
  const char* key;
  double ThemeConfig::*member;
  double minimum = -1e12;  // Wire bounds are normalized after parsing.
};

struct PaletteColor {
  const char* key;
  std::uint32_t SampleTimePalette::*member;
};

constexpr ThemeColor kThemeColors[] = {
    {"selection", &ThemeConfig::selection},
    {"reference", &ThemeConfig::reference},
    {"selection_glow", &ThemeConfig::selection_glow},
    {"marquee_fill", &ThemeConfig::marquee_fill},
    {"marquee_border", &ThemeConfig::marquee_border},
    {"selected_block_name", &ThemeConfig::selected_block_name},
    {"smart_guide", &ThemeConfig::smart_guide},
    {"comment_veil", &ThemeConfig::comment_veil},
    {"comment_through_line", &ThemeConfig::comment_through_line},
    {"domain_electrical", &ThemeConfig::domain_electrical},
    {"domain_mechanical", &ThemeConfig::domain_mechanical},
    {"domain_thermal", &ThemeConfig::domain_thermal},
    {"domain_two_phase", &ThemeConfig::domain_two_phase},
    {"canvas_background", &ThemeConfig::canvas_background},
    {"trace_dim_veil", &ThemeConfig::trace_dim_veil},
    {"block_fill", &ThemeConfig::block_fill},
    {"block_border", &ThemeConfig::block_border},
    {"dangling_signal", &ThemeConfig::dangling_signal},
    {"associated_element", &ThemeConfig::associated_element},
    {"associated_glow", &ThemeConfig::associated_glow},
    {"area_fill", &ThemeConfig::area_fill},
    {"area_grip", &ThemeConfig::area_grip},
    {"markup_fill", &ThemeConfig::markup_fill},
    {"trace_path", &ThemeConfig::trace_path},
    {"trace_candidate", &ThemeConfig::trace_candidate},
    {"trace_custom", &ThemeConfig::trace_custom},
    {"port_preview", &ThemeConfig::port_preview},
    {"breakpoint_hit_arrow", &ThemeConfig::breakpoint_hit_arrow},
    {"edit_time_error", &ThemeConfig::edit_time_error},
    {"edit_time_warning", &ThemeConfig::edit_time_warning},
};

constexpr ThemeDimension kThemeDimensions[] = {
    {"reference_arm_px", &ThemeConfig::reference_arm_px, 1.0},
    {"reference_outset_px", &ThemeConfig::reference_outset_px, 0.0},
    {"focus_outline_px", &ThemeConfig::focus_outline_px, 0.5},
    {"resize_handle_px", &ThemeConfig::resize_handle_px, 2.0},
    {"multi_box_outset_px", &ThemeConfig::multi_box_outset_px, 0.0},
    {"marquee_outline_px", &ThemeConfig::marquee_outline_px, 0.5},
    {"block_border_world_px", &ThemeConfig::block_border_world_px, 0.5},
    {"scalar_wire_world_px", &ThemeConfig::scalar_wire_world_px},
    {"wide_wire_world_px", &ThemeConfig::wide_wire_world_px},
    {"wide_wire_floor_px", &ThemeConfig::wide_wire_floor_px},
    {"control_wire_world_px", &ThemeConfig::control_wire_world_px},
    {"text_lod_screen_px", &ThemeConfig::text_lod_screen_px, 1.0},
    {"icon_lod_zoom", &ThemeConfig::icon_lod_zoom, 0.01},
    {"content_preview_min_block_width_px",
     &ThemeConfig::content_preview_min_block_width_px, 10.0},
    {"content_preview_min_block_height_px",
     &ThemeConfig::content_preview_min_block_height_px, 10.0},
    {"content_preview_min_screen_px",
     &ThemeConfig::content_preview_min_screen_px, 8.0},
    {"content_preview_inset_px", &ThemeConfig::content_preview_inset_px, 0.0},
    {"input_arrow_length_px", &ThemeConfig::input_arrow_length_px, 2.0},
    {"input_arrow_width_px", &ThemeConfig::input_arrow_width_px, 2.0},
    {"mux_bar_world_width_px", &ThemeConfig::mux_bar_world_width_px},
    {"arrow_tip_inset_px", &ThemeConfig::arrow_tip_inset_px, 0.0},
    {"smart_guide_width_px", &ThemeConfig::smart_guide_width_px, 0.5},
    {"comment_badge_px", &ThemeConfig::comment_badge_px, 6.0},
    {"virtual_bus_offset_px", &ThemeConfig::virtual_bus_offset_px, 0.5},
    {"array_bus_offset_px", &ThemeConfig::array_bus_offset_px, 0.5},
};

constexpr PaletteColor kPaletteColors[] = {
    {"continuous", &SampleTimePalette::continuous},
    {"fixed_minor", &SampleTimePalette::fixed_minor},
    {"discrete_1", &SampleTimePalette::discrete_1},
    {"discrete_2", &SampleTimePalette::discrete_2},
    {"discrete_3", &SampleTimePalette::discrete_3},
    {"discrete_4", &SampleTimePalette::discrete_4},
    {"discrete_5", &SampleTimePalette::discrete_5},
    {"asynchronous", &SampleTimePalette::asynchronous},
    {"init_term_reset", &SampleTimePalette::init_term_reset},
    {"constant", &SampleTimePalette::constant},
    {"multirate", &SampleTimePalette::multirate},
    {"union_rate", &SampleTimePalette::union_rate},
    {"triggered", &SampleTimePalette::triggered},
};

QJsonObject ThemeToJson(const ThemeConfig& cfg) {
  QJsonObject colors;
  for (const auto& field : kThemeColors) {
    colors.insert(QLatin1String(field.key),
                  ConfigService::FormatColorHex(cfg.*field.member));
  }
  QJsonObject dims;
  for (const auto& field : kThemeDimensions) {
    // Handle drawing and hit testing share InteractionConfig. Keep customized
    // v1 theme copies on export without advertising a second active setting.
    if (field.member == &ThemeConfig::resize_handle_px &&
        cfg.resize_handle_px == ThemeTokens::kResizeHandlePx) {
      continue;
    }
    dims.insert(QLatin1String(field.key), cfg.*field.member);
  }
  QJsonObject palette;
  palette.insert(QStringLiteral("preset"),
                 QString::fromStdString(cfg.sample_time_preset));
  for (const auto& field : kPaletteColors) {
    palette.insert(
        QLatin1String(field.key),
        ConfigService::FormatColorHex(cfg.sample_time_palette.*field.member));
  }

  QJsonObject root;
  root.insert(QStringLiteral("schema_version"), 1);
  root.insert(QStringLiteral("modern_theme_enabled"), cfg.modern_theme_enabled);
  root.insert(QStringLiteral("shadow_lod_min_zoom"), cfg.shadow_lod_min_zoom);
  root.insert(QStringLiteral("content_preview_max_depth"),
              cfg.content_preview_max_depth);
  root.insert(QStringLiteral("colors"), colors);
  root.insert(QStringLiteral("dimensions"), dims);
  root.insert(QStringLiteral("sample_time_palette"), palette);
  return root;
}

bool ThemeFromJson(const QJsonObject& root, ThemeConfig* out_cfg) {
  if (!out_cfg) return false;
  ThemeConfig cfg;
  ReadBool(root, "modern_theme_enabled", &cfg.modern_theme_enabled);
  ReadDouble(root, "shadow_lod_min_zoom", &cfg.shadow_lod_min_zoom, 0.0);
  ReadInt(root, "content_preview_max_depth", &cfg.content_preview_max_depth, 0);

  const QJsonObject colors =
      root.value(QStringLiteral("colors")).isObject()
          ? root.value(QStringLiteral("colors")).toObject()
          : root;
  for (const auto& field : kThemeColors) {
    ReadColor(colors, field.key, &(cfg.*field.member));
  }

  const QJsonObject dims =
      root.value(QStringLiteral("dimensions")).isObject()
          ? root.value(QStringLiteral("dimensions")).toObject()
          : root;
  for (const auto& field : kThemeDimensions) {
    ReadDouble(dims, field.key, &(cfg.*field.member), field.minimum);
  }

  if (root.value(QStringLiteral("sample_time_palette")).isObject()) {
    const QJsonObject pal =
        root.value(QStringLiteral("sample_time_palette")).toObject();
    if (pal.value(QStringLiteral("preset")).isString()) {
      cfg.sample_time_preset =
          pal.value(QStringLiteral("preset")).toString().toStdString();
      cfg.sample_time_palette =
          SampleTimePalette::ForPreset(cfg.sample_time_preset);
    }
    for (const auto& field : kPaletteColors) {
      ReadColor(pal, field.key, &(cfg.sample_time_palette.*field.member));
    }
  }

  NormalizeThemeWidths(&cfg);
  *out_cfg = cfg;
  return true;
}

QJsonObject InteractionToJson(const InteractionConfig& cfg) {
  QJsonObject root;
  root.insert(QStringLiteral("schema_version"), 1);
  root.insert(QStringLiteral("block_selection"),
              MarqueePolicyToString(cfg.block_selection));
  root.insert(QStringLiteral("wire_selection"),
              MarqueePolicyToString(cfg.wire_selection));
  root.insert(QStringLiteral("port_hit_radius_px"), cfg.port_hit_radius_px);
  root.insert(QStringLiteral("narrow_block_hit_outset_px"),
              cfg.narrow_block_hit_outset_px);
  root.insert(QStringLiteral("resize_handle_px"), cfg.resize_handle_px);
  root.insert(QStringLiteral("minimum_block_size_px"),
              cfg.minimum_block_size_px);
  root.insert(QStringLiteral("minimum_lead_out_world_px"),
              cfg.minimum_lead_out_world_px);
  root.insert(QStringLiteral("preferred_pin_stub_world_px"),
              cfg.preferred_pin_stub_world_px);
  root.insert(QStringLiteral("minimum_destination_stub_world_px"),
              cfg.minimum_destination_stub_world_px);
  root.insert(QStringLiteral("dangling_endpoint_radius_px"),
              cfg.dangling_endpoint_radius_px);
  root.insert(QStringLiteral("preconnect_tolerance_px"),
              cfg.preconnect_tolerance_px);
  root.insert(QStringLiteral("dynamic_edge_band_px"), cfg.dynamic_edge_band_px);
  root.insert(QStringLiteral("wire_segment_hit_px"), cfg.wire_segment_hit_px);
  root.insert(QStringLiteral("wire_vertex_hit_px"), cfg.wire_vertex_hit_px);
  root.insert(QStringLiteral("line_endpoint_handle_radius_px"),
              cfg.line_endpoint_handle_radius_px);
  root.insert(QStringLiteral("port_alignment_tolerance_px"),
              cfg.port_alignment_tolerance_px);
  root.insert(QStringLiteral("smart_guide_tolerance_px"),
              cfg.smart_guide_tolerance_px);
  root.insert(QStringLiteral("equal_spacing_tolerance_px"),
              cfg.equal_spacing_tolerance_px);
  root.insert(QStringLiteral("collinear_merge_tolerance_px"),
              cfg.collinear_merge_tolerance_px);
  root.insert(QStringLiteral("implicit_grid_world_px"),
              cfg.implicit_grid_world_px);
  root.insert(QStringLiteral("snap_hysteresis_px"), cfg.snap_hysteresis_px);
  root.insert(QStringLiteral("action_bar_expand_delay_ms"),
              cfg.action_bar_expand_delay_ms);
  root.insert(QStringLiteral("action_bar_exit_grace_ms"),
              cfg.action_bar_exit_grace_ms);
  root.insert(QStringLiteral("scroll_wheel_controls_zoom"),
              cfg.scroll_wheel_controls_zoom);
  root.insert(QStringLiteral("wheel_zoom_step"), cfg.wheel_zoom_step);
  root.insert(QStringLiteral("wheel_pan_step_px"), cfg.wheel_pan_step_px);
  root.insert(QStringLiteral("minimum_zoom"), cfg.minimum_zoom);
  root.insert(QStringLiteral("maximum_zoom"), cfg.maximum_zoom);
  root.insert(QStringLiteral("fit_padding_fraction"), cfg.fit_padding_fraction);
  root.insert(QStringLiteral("fit_padding_min_px"), cfg.fit_padding_min_px);
  root.insert(QStringLiteral("minimap_delay_ms"), cfg.minimap_delay_ms);
  root.insert(QStringLiteral("fit_animation_ms"), cfg.fit_animation_ms);
  root.insert(QStringLiteral("minimap_mode"),
              MinimapModeToString(cfg.minimap_mode));
  root.insert(QStringLiteral("minimap_wire_limit"),
              static_cast<qint64>(cfg.minimap_wire_limit));
  root.insert(QStringLiteral("minimap_width_px"), cfg.minimap_width_px);
  root.insert(QStringLiteral("minimap_height_px"), cfg.minimap_height_px);
  root.insert(QStringLiteral("keyboard_pan_step_px"), cfg.keyboard_pan_step_px);
  root.insert(QStringLiteral("keyboard_pan_page_fraction"),
              cfg.keyboard_pan_page_fraction);
  root.insert(QStringLiteral("keyboard_nudge_world_px"),
              cfg.keyboard_nudge_world_px);
  root.insert(QStringLiteral("keyboard_nudge_shift_multiplier"),
              cfg.keyboard_nudge_shift_multiplier);
  root.insert(QStringLiteral("cross_style"),
              CrossStyleToString(cfg.cross_style));
  root.insert(QStringLiteral("tunnel_fade_length_px"),
              cfg.tunnel_fade_length_px);
  root.insert(QStringLiteral("tunnel_half_gap_px"), cfg.tunnel_half_gap_px);
  root.insert(QStringLiteral("crossing_vertical_under_horizontal"),
              cfg.crossing_vertical_under_horizontal);
  root.insert(QStringLiteral("hop_corner_clearance_px"),
              cfg.hop_corner_clearance_px);
  root.insert(QStringLiteral("line_hop_radius_px"), cfg.line_hop_radius_px);
  root.insert(QStringLiteral("repeated_paste_offset_x_world_px"),
              cfg.repeated_paste_offset_x_world_px);
  root.insert(QStringLiteral("repeated_paste_offset_y_world_px"),
              cfg.repeated_paste_offset_y_world_px);
  root.insert(QStringLiteral("edge_scroll_interval_ms"),
              cfg.edge_scroll_interval_ms);
  root.insert(QStringLiteral("edge_scroll_band_px"), cfg.edge_scroll_band_px);
  root.insert(QStringLiteral("edge_scroll_min_px_per_frame"),
              cfg.edge_scroll_min_px_per_frame);
  root.insert(QStringLiteral("edge_scroll_max_px_per_frame"),
              cfg.edge_scroll_max_px_per_frame);
  root.insert(QStringLiteral("edit_key_parameter_on_add"),
              cfg.edit_key_parameter_on_add);
  root.insert(QStringLiteral("block_name_hover_delay_ms"),
              cfg.block_name_hover_delay_ms);
  root.insert(QStringLiteral("port_value_refresh_interval_ms"),
              cfg.port_value_refresh_interval_ms);
  root.insert(QStringLiteral("auto_layout_max_undo_snapshots"),
              static_cast<qint64>(cfg.auto_layout_max_undo_snapshots));
  QJsonObject auto_layout;
  auto_layout.insert(QStringLiteral("base_col_gap"),
                     cfg.auto_layout.base_col_gap);
  auto_layout.insert(QStringLiteral("wire_channel_step"),
                     cfg.auto_layout.wire_channel_step);
  auto_layout.insert(QStringLiteral("max_col_gap"),
                     cfg.auto_layout.max_col_gap);
  auto_layout.insert(QStringLiteral("row_gap"), cfg.auto_layout.row_gap);
  auto_layout.insert(QStringLiteral("dummy_track_height"),
                     cfg.auto_layout.dummy_track_height);
  auto_layout.insert(QStringLiteral("self_loop_headroom"),
                     cfg.auto_layout.self_loop_headroom);
  auto_layout.insert(QStringLiteral("component_gap"),
                     cfg.auto_layout.component_gap);
  auto_layout.insert(QStringLiteral("area_padding"),
                     cfg.auto_layout.area_padding);
  auto_layout.insert(QStringLiteral("grid_snap"), cfg.auto_layout.grid_snap);
  auto_layout.insert(QStringLiteral("max_crossing_sweeps"),
                     cfg.auto_layout.max_crossing_sweeps);
  auto_layout.insert(
      QStringLiteral("max_total_nodes_budget"),
      static_cast<qint64>(cfg.auto_layout.max_total_nodes_budget));
  auto_layout.insert(QStringLiteral("pull_sources_right"),
                     cfg.auto_layout.pull_sources_right);
  auto_layout.insert(QStringLiteral("align_sinks_right"),
                     cfg.auto_layout.align_sinks_right);
  auto_layout.insert(QStringLiteral("respect_areas"),
                     cfg.auto_layout.respect_areas);
  auto_layout.insert(QStringLiteral("align_ports_straight"),
                     cfg.auto_layout.align_ports_straight);
  auto_layout.insert(QStringLiteral("corridor_end_clearance"),
                     cfg.auto_layout.corridor_end_clearance);
  auto_layout.insert(QStringLiteral("obstacle_buffer"),
                     cfg.auto_layout.obstacle_buffer);
  auto_layout.insert(QStringLiteral("enable_shared_net_dummies"),
                     cfg.auto_layout.enable_shared_net_dummies);
  auto_layout.insert(
      QStringLiteral("global_net_fanout_threshold"),
      static_cast<qint64>(cfg.auto_layout.global_net_fanout_threshold));
  auto_layout.insert(QStringLiteral("enable_layered_channel_routing"),
                     cfg.auto_layout.enable_layered_channel_routing);
  auto_layout.insert(QStringLiteral("enable_network_simplex_layering"),
                     cfg.auto_layout.enable_network_simplex_layering);
  auto_layout.insert(QStringLiteral("enable_port_aware_bk"),
                     cfg.auto_layout.enable_port_aware_bk);
  auto_layout.insert(QStringLiteral("auto_flip_feedback"),
                     cfg.auto_layout.auto_flip_feedback);
  auto_layout.insert(QStringLiteral("preserve_mental_map_ties"),
                     cfg.auto_layout.preserve_mental_map_ties);
  auto_layout.insert(QStringLiteral("enable_quality_gate"),
                     cfg.auto_layout.enable_quality_gate);
  auto_layout.insert(QStringLiteral("resize_to_fit_content"),
                     cfg.auto_layout.resize_to_fit_content);
  auto_layout.insert(QStringLiteral("max_area_nesting_depth"),
                     cfg.auto_layout.max_area_nesting_depth);
  auto_layout.insert(QStringLiteral("target_component_aspect_ratio"),
                     cfg.auto_layout.target_component_aspect_ratio);
  auto_layout.insert(QStringLiteral("enable_busbar_sld_layout"),
                     cfg.auto_layout.enable_busbar_sld_layout);
  auto_layout.insert(
      QStringLiteral("sld_exact_grid_max_buses"),
      static_cast<qint64>(cfg.auto_layout.sld_exact_grid_max_buses));
  auto_layout.insert(QStringLiteral("sld_busbar_end_margin"),
                     cfg.auto_layout.sld_busbar_end_margin);
  auto_layout.insert(QStringLiteral("sld_busbar_pin_spacing"),
                     cfg.auto_layout.sld_busbar_pin_spacing);
  root.insert(QStringLiteral("auto_layout"), auto_layout);
  return root;
}

bool InteractionFromJson(const QJsonObject& root, InteractionConfig* out_cfg) {
  if (!out_cfg) return false;
  InteractionConfig cfg;
  cfg.block_selection = MarqueePolicyFromJson(
      root.value(QStringLiteral("block_selection")), cfg.block_selection);
  cfg.wire_selection = MarqueePolicyFromJson(
      root.value(QStringLiteral("wire_selection")), cfg.wire_selection);
  ReadDouble(root, "port_hit_radius_px", &cfg.port_hit_radius_px, 1.0);
  ReadDouble(root, "narrow_block_hit_outset_px",
             &cfg.narrow_block_hit_outset_px, 0.0);
  ReadDouble(root, "resize_handle_px", &cfg.resize_handle_px, 2.0);
  ReadDouble(root, "minimum_block_size_px", &cfg.minimum_block_size_px);
  ReadDouble(root, "minimum_lead_out_world_px", &cfg.minimum_lead_out_world_px,
             1.0);
  auto read_number = [&](const char* key, double* value) {
    const QJsonValue field = root.value(QLatin1String(key));
    if (!field.isUndefined()) *value = field.toDouble(-1.0);
  };
  auto read_delay = [&](const char* key, int* value) {
    const QJsonValue field = root.value(QLatin1String(key));
    if (!field.isUndefined()) *value = field.toInt(-1);
  };
  read_number("preferred_pin_stub_world_px", &cfg.preferred_pin_stub_world_px);
  read_number("minimum_destination_stub_world_px",
              &cfg.minimum_destination_stub_world_px);
  read_delay("action_bar_expand_delay_ms", &cfg.action_bar_expand_delay_ms);
  read_delay("action_bar_exit_grace_ms", &cfg.action_bar_exit_grace_ms);
  if (const char* field = cfg.InvalidRoutingOrTimingField()) {
    qWarning("Invalid interaction setting: %s", field);
    return false;
  }
  ReadDouble(root, "dangling_endpoint_radius_px",
             &cfg.dangling_endpoint_radius_px, 1.0);
  ReadDouble(root, "preconnect_tolerance_px", &cfg.preconnect_tolerance_px,
             1.0);
  ReadDouble(root, "dynamic_edge_band_px", &cfg.dynamic_edge_band_px, 1.0);
  ReadDouble(root, "wire_segment_hit_px", &cfg.wire_segment_hit_px, 1.0);
  ReadDouble(root, "wire_vertex_hit_px", &cfg.wire_vertex_hit_px, 1.0);
  ReadDouble(root, "line_endpoint_handle_radius_px",
             &cfg.line_endpoint_handle_radius_px, 1.0);
  ReadDouble(root, "port_alignment_tolerance_px",
             &cfg.port_alignment_tolerance_px, 0.5);
  ReadDouble(root, "smart_guide_tolerance_px", &cfg.smart_guide_tolerance_px,
             0.5);
  ReadDouble(root, "equal_spacing_tolerance_px",
             &cfg.equal_spacing_tolerance_px, 0.5);
  ReadDouble(root, "collinear_merge_tolerance_px",
             &cfg.collinear_merge_tolerance_px, 0.5);
  ReadDouble(root, "implicit_grid_world_px", &cfg.implicit_grid_world_px, 1.0);
  ReadDouble(root, "snap_hysteresis_px", &cfg.snap_hysteresis_px, 0.0);
  ReadBool(root, "scroll_wheel_controls_zoom",
           &cfg.scroll_wheel_controls_zoom);
  ReadDouble(root, "wheel_zoom_step", &cfg.wheel_zoom_step);
  ReadDouble(root, "wheel_pan_step_px", &cfg.wheel_pan_step_px, 1.0);
  ReadDouble(root, "minimum_zoom", &cfg.minimum_zoom);
  ReadDouble(root, "maximum_zoom", &cfg.maximum_zoom);
  ReadDouble(root, "fit_padding_fraction", &cfg.fit_padding_fraction, 0.0);
  ReadDouble(root, "fit_padding_min_px", &cfg.fit_padding_min_px, 0.0);
  ReadInt(root, "minimap_delay_ms", &cfg.minimap_delay_ms, 0);
  ReadInt(root, "fit_animation_ms", &cfg.fit_animation_ms, 0);
  cfg.minimap_mode = MinimapModeFromJson(root.value(QStringLiteral("minimap_mode")),
                                         cfg.minimap_mode);
  int wire_limit = static_cast<int>(cfg.minimap_wire_limit);
  ReadInt(root, "minimap_wire_limit", &wire_limit, 0);
  cfg.minimap_wire_limit = static_cast<std::size_t>(wire_limit);
  ReadDouble(root, "minimap_width_px", &cfg.minimap_width_px, 40.0);
  ReadDouble(root, "minimap_height_px", &cfg.minimap_height_px, 60.0);
  ReadDouble(root, "keyboard_pan_step_px", &cfg.keyboard_pan_step_px, 1.0);
  ReadDouble(root, "keyboard_pan_page_fraction",
             &cfg.keyboard_pan_page_fraction, 0.1);
  ReadDouble(root, "keyboard_nudge_world_px", &cfg.keyboard_nudge_world_px,
             0.5);
  ReadDouble(root, "keyboard_nudge_shift_multiplier",
             &cfg.keyboard_nudge_shift_multiplier, 1.0);
  cfg.cross_style =
      CrossStyleFromJson(root.value(QStringLiteral("cross_style")), cfg.cross_style);
  ReadDouble(root, "tunnel_fade_length_px", &cfg.tunnel_fade_length_px, 0.0);
  ReadDouble(root, "tunnel_half_gap_px", &cfg.tunnel_half_gap_px, 0.0);
  ReadBool(root, "crossing_vertical_under_horizontal",
           &cfg.crossing_vertical_under_horizontal);
  ReadDouble(root, "hop_corner_clearance_px", &cfg.hop_corner_clearance_px,
             0.0);
  ReadDouble(root, "line_hop_radius_px", &cfg.line_hop_radius_px, 1.0);
  ReadDouble(root, "repeated_paste_offset_x_world_px",
             &cfg.repeated_paste_offset_x_world_px, 0.0);
  ReadDouble(root, "repeated_paste_offset_y_world_px",
             &cfg.repeated_paste_offset_y_world_px, 0.0);
  ReadInt(root, "edge_scroll_interval_ms", &cfg.edge_scroll_interval_ms, 4);
  ReadDouble(root, "edge_scroll_band_px", &cfg.edge_scroll_band_px, 4.0);
  ReadDouble(root, "edge_scroll_min_px_per_frame",
             &cfg.edge_scroll_min_px_per_frame, 1.0);
  ReadDouble(root, "edge_scroll_max_px_per_frame",
             &cfg.edge_scroll_max_px_per_frame, 1.0);
  ReadBool(root, "edit_key_parameter_on_add", &cfg.edit_key_parameter_on_add);
  ReadInt(root, "block_name_hover_delay_ms", &cfg.block_name_hover_delay_ms, 0);
  ReadInt(root, "port_value_refresh_interval_ms",
          &cfg.port_value_refresh_interval_ms, 50);
  int max_undo = static_cast<int>(cfg.auto_layout_max_undo_snapshots);
  ReadInt(root, "auto_layout_max_undo_snapshots", &max_undo, 1);
  cfg.auto_layout_max_undo_snapshots = static_cast<std::size_t>(max_undo);
  const QJsonValue al_val = root.value(QStringLiteral("auto_layout"));
  if (al_val.isObject()) {
    const QJsonObject al = al_val.toObject();
    ReadDouble(al, "base_col_gap", &cfg.auto_layout.base_col_gap, 10.0);
    ReadDouble(al, "wire_channel_step", &cfg.auto_layout.wire_channel_step,
               0.0);
    ReadDouble(al, "max_col_gap", &cfg.auto_layout.max_col_gap,
               cfg.auto_layout.base_col_gap);
    ReadDouble(al, "row_gap", &cfg.auto_layout.row_gap, 4.0);
    ReadDouble(al, "dummy_track_height", &cfg.auto_layout.dummy_track_height,
               4.0);
    ReadDouble(al, "self_loop_headroom", &cfg.auto_layout.self_loop_headroom,
               0.0);
    ReadDouble(al, "component_gap", &cfg.auto_layout.component_gap, 8.0);
    ReadDouble(al, "area_padding", &cfg.auto_layout.area_padding, 4.0);
    ReadDouble(al, "grid_snap", &cfg.auto_layout.grid_snap, 0.0);
    ReadInt(al, "max_crossing_sweeps", &cfg.auto_layout.max_crossing_sweeps,
            1);
    int budget = static_cast<int>(cfg.auto_layout.max_total_nodes_budget);
    ReadInt(al, "max_total_nodes_budget", &budget, 64);
    cfg.auto_layout.max_total_nodes_budget = static_cast<std::size_t>(budget);
    ReadBool(al, "pull_sources_right", &cfg.auto_layout.pull_sources_right);
    ReadBool(al, "align_sinks_right", &cfg.auto_layout.align_sinks_right);
    ReadBool(al, "respect_areas", &cfg.auto_layout.respect_areas);
    ReadBool(al, "align_ports_straight",
             &cfg.auto_layout.align_ports_straight);
    ReadDouble(al, "corridor_end_clearance",
               &cfg.auto_layout.corridor_end_clearance, 0.0);
    ReadDouble(al, "obstacle_buffer", &cfg.auto_layout.obstacle_buffer, 0.0);
    ReadBool(al, "enable_shared_net_dummies",
             &cfg.auto_layout.enable_shared_net_dummies);
    int fanout_thresh =
        static_cast<int>(cfg.auto_layout.global_net_fanout_threshold);
    ReadInt(al, "global_net_fanout_threshold", &fanout_thresh, 0);
    cfg.auto_layout.global_net_fanout_threshold =
        static_cast<std::size_t>(fanout_thresh);
    ReadBool(al, "enable_layered_channel_routing",
             &cfg.auto_layout.enable_layered_channel_routing);
    ReadBool(al, "enable_network_simplex_layering",
             &cfg.auto_layout.enable_network_simplex_layering);
    ReadBool(al, "enable_port_aware_bk", &cfg.auto_layout.enable_port_aware_bk);
    ReadBool(al, "auto_flip_feedback", &cfg.auto_layout.auto_flip_feedback);
    ReadBool(al, "preserve_mental_map_ties",
             &cfg.auto_layout.preserve_mental_map_ties);
    ReadBool(al, "enable_quality_gate", &cfg.auto_layout.enable_quality_gate);
    ReadBool(al, "resize_to_fit_content",
             &cfg.auto_layout.resize_to_fit_content);
    ReadInt(al, "max_area_nesting_depth",
            &cfg.auto_layout.max_area_nesting_depth, 1);
    ReadDouble(al, "target_component_aspect_ratio",
               &cfg.auto_layout.target_component_aspect_ratio, 0.0);
    ReadBool(al, "enable_busbar_sld_layout",
             &cfg.auto_layout.enable_busbar_sld_layout);
    int max_buses = static_cast<int>(cfg.auto_layout.sld_exact_grid_max_buses);
    ReadInt(al, "sld_exact_grid_max_buses", &max_buses, 1);
    cfg.auto_layout.sld_exact_grid_max_buses =
        static_cast<std::size_t>(max_buses);
    ReadDouble(al, "sld_busbar_end_margin",
               &cfg.auto_layout.sld_busbar_end_margin, 0.0);
    ReadDouble(al, "sld_busbar_pin_spacing",
               &cfg.auto_layout.sld_busbar_pin_spacing, 4.0);
  }
  cfg.auto_layout.max_col_gap =
      std::max(cfg.auto_layout.max_col_gap, cfg.auto_layout.base_col_gap);
  NormalizeInteractionBounds(&cfg);
  *out_cfg = cfg;
  return true;
}

bool WriteJsonAtomic(const QString& file_path, const QJsonObject& obj) {
  const QFileInfo info(file_path);
  QDir().mkpath(info.absolutePath());
  const QByteArray bytes = QJsonDocument(obj).toJson(QJsonDocument::Indented);
  constexpr int kConfigSaveAttempts = 3;
  std::string error;
  for (int attempt = 0; attempt < kConfigSaveAttempts; ++attempt) {
    if (attempt > 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    auto* detail = attempt + 1 == kConfigSaveAttempts ? &error : nullptr;
    if (internal::WriteAtomicFile(file_path, bytes, detail)) return true;
  }
  qWarning() << "Failed to write config" << file_path << ":"
             << QString::fromStdString(error);
  return false;
}

}  // namespace

ConfigService::ConfigService(QObject* parent) : QObject(parent) {
  debounce_timer_.setSingleShot(true);
  debounce_timer_.setInterval(kHotReloadDebounceMs);
  connect(&watcher_, &QFileSystemWatcher::directoryChanged, this,
          &ConfigService::OnWatchedDirectoryChanged);
  connect(&watcher_, &QFileSystemWatcher::fileChanged, this,
          &ConfigService::OnWatchedFileChanged);
  connect(&debounce_timer_, &QTimer::timeout, this,
          &ConfigService::OnDebounceTimeout);
}

std::unique_ptr<QSettings> ConfigService::CreateSettings() {
  return std::make_unique<QSettings>(QStringLiteral("localroute"),
                                     QStringLiteral("block_canvas"));
}

QString ConfigService::ResolveDefaultConfigDir(const QString& app_dir) {
  QDir dir(app_dir);
  for (int depth = 0; depth < 5; ++depth) {
    const QString candidate = dir.filePath(QStringLiteral("config"));
    if (QFileInfo::exists(candidate + QLatin1Char('/') +
                          QLatin1String(kThemeFileName)) ||
        QFileInfo::exists(candidate + QLatin1Char('/') +
                          QLatin1String(kInteractionFileName))) {
      return QDir::cleanPath(candidate);
    }
    if (!dir.cdUp()) {
      break;
    }
  }
  return QString();
}

QString ConfigService::FormatColorHex(std::uint32_t argb) {
  return QStringLiteral("#%1")
      .arg(static_cast<qulonglong>(argb), 8, 16, QLatin1Char('0'))
      .toUpper();
}

bool ConfigService::ParseColorHex(const QJsonValue& val,
                                  std::uint32_t* out_argb) {
  if (!out_argb) return false;
  if (val.isDouble()) {
    const double d = val.toDouble();
    if (d >= 0.0 && d <= 4294967295.0) {
      *out_argb = static_cast<std::uint32_t>(d);
      return true;
    }
    return false;
  }
  if (!val.isString()) return false;
  QString s = val.toString().trimmed();
  if (s.startsWith(QLatin1Char('#'))) {
    s.remove(0, 1);
  }
  bool ok = false;
  if (s.size() == 6) {
    const std::uint32_t rgb = s.toUInt(&ok, 16);
    if (ok) {
      *out_argb = 0xFF000000u | rgb;
      return true;
    }
  } else if (s.size() == 8) {
    const std::uint32_t argb = s.toUInt(&ok, 16);
    if (ok) {
      *out_argb = argb;
      return true;
    }
  }
  return false;
}

bool ConfigService::LoadFromDirectory(const QString& config_dir) {
  if (config_dir.isEmpty()) return false;
  const QDir dir(config_dir);
  if (!dir.exists()) return false;

  config_dir_ = QDir::cleanPath(dir.absolutePath());
  theme_file_path_ = dir.filePath(QLatin1String(kThemeFileName));
  interaction_file_path_ = dir.filePath(QLatin1String(kInteractionFileName));

  bool ok = true;
  if (QFileInfo::exists(theme_file_path_)) {
    ok = LoadThemeFile(theme_file_path_) && ok;
  }
  if (QFileInfo::exists(interaction_file_path_)) {
    ok = LoadInteractionFile(interaction_file_path_) && ok;
  }
  if (hot_reload_enabled_) {
    RefreshWatchedPaths();
  }
  return ok;
}

bool ConfigService::LoadThemeFile(const QString& file_path) {
  QFile f(file_path);
  if (!f.open(QIODevice::ReadOnly)) return false;
  if (f.size() > kMaxConfigFileBytes) return false;
  const QByteArray bytes = f.readAll();
  QJsonParseError err{};
  const QJsonDocument doc = QJsonDocument::fromJson(bytes, &err);
  if (err.error != QJsonParseError::NoError || !doc.isObject()) {
    return false;
  }
  ThemeConfig parsed;
  if (!ThemeFromJson(doc.object(), &parsed)) {
    return false;
  }
  theme_file_path_ = QFileInfo(file_path).absoluteFilePath();
  last_theme_bytes_ = bytes;
  theme_ = parsed;
  emit ThemeConfigChanged();
  return true;
}

bool ConfigService::SaveThemeFile(const QString& file_path) const {
  return WriteJsonAtomic(file_path, ThemeToJson(theme_));
}

bool ConfigService::LoadInteractionFile(const QString& file_path) {
  QFile f(file_path);
  if (!f.open(QIODevice::ReadOnly)) return false;
  if (f.size() > kMaxConfigFileBytes) return false;
  const QByteArray bytes = f.readAll();
  QJsonParseError err{};
  const QJsonDocument doc = QJsonDocument::fromJson(bytes, &err);
  if (err.error != QJsonParseError::NoError || !doc.isObject()) {
    return false;
  }
  InteractionConfig parsed;
  if (!InteractionFromJson(doc.object(), &parsed)) {
    return false;
  }
  interaction_file_path_ = QFileInfo(file_path).absoluteFilePath();
  last_interaction_bytes_ = bytes;
  interaction_ = parsed;
  emit InteractionConfigChanged();
  return true;
}

bool ConfigService::SaveInteractionFile(const QString& file_path) const {
  return WriteJsonAtomic(file_path, InteractionToJson(interaction_));
}

void ConfigService::EnableHotReload(bool enabled) {
  hot_reload_enabled_ = enabled;
  if (!enabled) {
    debounce_timer_.stop();
    const QStringList dirs = watcher_.directories();
    if (!dirs.isEmpty()) watcher_.removePaths(dirs);
    const QStringList files = watcher_.files();
    if (!files.isEmpty()) watcher_.removePaths(files);
    return;
  }
  RefreshWatchedPaths();
}

void ConfigService::SetTheme(const ThemeConfig& cfg) {
  theme_ = cfg;
  NormalizeThemeWidths(&theme_);
  emit ThemeConfigChanged();
}

void ConfigService::SetInteraction(const InteractionConfig& cfg) {
  if (const char* field = cfg.InvalidRoutingOrTimingField()) {
    qWarning("Invalid interaction setting: %s", field);
    return;
  }
  interaction_ = cfg;
  NormalizeInteractionBounds(&interaction_);
  emit InteractionConfigChanged();
}

void ConfigService::OnWatchedDirectoryChanged(const QString&) {
  if (!hot_reload_enabled_) return;
  debounce_timer_.start();
}

void ConfigService::OnWatchedFileChanged(const QString&) {
  if (!hot_reload_enabled_) return;
  debounce_timer_.start();
}

void ConfigService::OnDebounceTimeout() {
  if (!hot_reload_enabled_) return;
  RefreshWatchedPaths();
  if (ReloadThemeIfModified()) {
    emit ThemeConfigChanged();
  }
  if (ReloadInteractionIfModified()) {
    emit InteractionConfigChanged();
  }
}

void ConfigService::RefreshWatchedPaths() {
  if (!config_dir_.isEmpty() && QFileInfo::exists(config_dir_)) {
    if (!watcher_.directories().contains(config_dir_)) {
      watcher_.addPath(config_dir_);
    }
  }
  if (!theme_file_path_.isEmpty() && QFileInfo::exists(theme_file_path_)) {
    if (!watcher_.files().contains(theme_file_path_)) {
      watcher_.addPath(theme_file_path_);
    }
  }
  if (!interaction_file_path_.isEmpty() &&
      QFileInfo::exists(interaction_file_path_)) {
    if (!watcher_.files().contains(interaction_file_path_)) {
      watcher_.addPath(interaction_file_path_);
    }
  }
}

bool ConfigService::ReloadThemeIfModified() {
  if (theme_file_path_.isEmpty() || !QFileInfo::exists(theme_file_path_)) {
    return false;
  }
  QFile f(theme_file_path_);
  if (!f.open(QIODevice::ReadOnly)) return false;
  if (f.size() > kMaxConfigFileBytes) return false;
  const QByteArray bytes = f.readAll();
  if (bytes == last_theme_bytes_) return false;
  QJsonParseError err{};
  const QJsonDocument doc = QJsonDocument::fromJson(bytes, &err);
  if (err.error != QJsonParseError::NoError || !doc.isObject()) {
    return false;
  }
  ThemeConfig parsed;
  if (!ThemeFromJson(doc.object(), &parsed)) return false;
  last_theme_bytes_ = bytes;
  theme_ = parsed;
  return true;
}

bool ConfigService::ReloadInteractionIfModified() {
  if (interaction_file_path_.isEmpty() ||
      !QFileInfo::exists(interaction_file_path_)) {
    return false;
  }
  QFile f(interaction_file_path_);
  if (!f.open(QIODevice::ReadOnly)) return false;
  if (f.size() > kMaxConfigFileBytes) return false;
  const QByteArray bytes = f.readAll();
  if (bytes == last_interaction_bytes_) return false;
  QJsonParseError err{};
  const QJsonDocument doc = QJsonDocument::fromJson(bytes, &err);
  if (err.error != QJsonParseError::NoError || !doc.isObject()) {
    return false;
  }
  InteractionConfig parsed;
  if (!InteractionFromJson(doc.object(), &parsed)) return false;
  last_interaction_bytes_ = bytes;
  interaction_ = parsed;
  return true;
}

}  // namespace canvas::core
