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
#include <utility>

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

template <typename EnumT, std::size_t N>
QString EnumToString(EnumT value,
                     const std::pair<EnumT, const char*> (&entries)[N]) {
  for (const auto& [item, name] : entries) {
    if (item == value) return QLatin1String(name);
  }
  return QLatin1String(entries[0].second);
}

template <typename EnumT, std::size_t N>
EnumT EnumFromJson(const QJsonValue& val, EnumT fallback,
                   const std::pair<EnumT, const char*> (&entries)[N]) {
  if (!val.isString()) return fallback;
  const QString s = val.toString().trimmed().toLower();
  for (const auto& [item, name] : entries) {
    if (s == QLatin1String(name)) return item;
  }
  return fallback;
}

constexpr std::pair<MarqueeSelectionPolicy, const char*> kMarqueePolicies[] = {
    {MarqueeSelectionPolicy::kIntersection, "intersection"},
    {MarqueeSelectionPolicy::kContainment, "containment"},
};

constexpr std::pair<CrossStyle, const char*> kCrossStyles[] = {
    {CrossStyle::kTunnel, "tunnel"},
    {CrossStyle::kHop, "hop"},
    {CrossStyle::kNone, "none"},
};

constexpr std::pair<MinimapMode, const char*> kMinimapModes[] = {
    {MinimapMode::kAuto, "auto"},
    {MinimapMode::kAlways, "always"},
    {MinimapMode::kOff, "off"},
};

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

// Single-source symmetric codecs for InteractionConfig and LayoutConfig.
struct ConfigWriter {
  QJsonObject* obj;
  void operator()(const char* key, double v, double = -1e12) const {
    obj->insert(QLatin1String(key), v);
  }
  void operator()(const char* key, int v, int = -1000000) const {
    obj->insert(QLatin1String(key), v);
  }
  void operator()(const char* key, std::size_t v, int = 0) const {
    obj->insert(QLatin1String(key), static_cast<qint64>(v));
  }
  void operator()(const char* key, bool v) const {
    obj->insert(QLatin1String(key), v);
  }
};

struct ConfigReader {
  const QJsonObject& obj;
  void operator()(const char* key, double& v, double min_val = -1e12) const {
    ReadDouble(obj, key, &v, min_val);
  }
  void operator()(const char* key, int& v, int min_val = -1000000) const {
    ReadInt(obj, key, &v, min_val);
  }
  void operator()(const char* key, std::size_t& v, int min_val = 0) const {
    int tmp = static_cast<int>(v);
    ReadInt(obj, key, &tmp, min_val);
    v = static_cast<std::size_t>(tmp);
  }
  void operator()(const char* key, bool& v) const { ReadBool(obj, key, &v); }
};

template <typename Self, typename Codec>
void VisitInteractionFields(Self& c, const Codec& f) {
  f("port_hit_radius_px", c.port_hit_radius_px, 1.0);
  f("narrow_block_hit_outset_px", c.narrow_block_hit_outset_px, 0.0);
  f("resize_handle_px", c.resize_handle_px, 2.0);
  f("minimum_block_size_px", c.minimum_block_size_px);
  f("minimum_lead_out_world_px", c.minimum_lead_out_world_px, 1.0);
  f("preferred_pin_stub_world_px", c.preferred_pin_stub_world_px);
  f("minimum_destination_stub_world_px", c.minimum_destination_stub_world_px);
  f("dangling_endpoint_radius_px", c.dangling_endpoint_radius_px, 1.0);
  f("preconnect_tolerance_px", c.preconnect_tolerance_px, 1.0);
  f("dynamic_edge_band_px", c.dynamic_edge_band_px, 1.0);
  f("wire_segment_hit_px", c.wire_segment_hit_px, 1.0);
  f("wire_vertex_hit_px", c.wire_vertex_hit_px, 1.0);
  f("line_endpoint_handle_radius_px", c.line_endpoint_handle_radius_px, 1.0);
  f("port_alignment_tolerance_px", c.port_alignment_tolerance_px, 0.5);
  f("smart_guide_tolerance_px", c.smart_guide_tolerance_px, 0.5);
  f("equal_spacing_tolerance_px", c.equal_spacing_tolerance_px, 0.5);
  f("collinear_merge_tolerance_px", c.collinear_merge_tolerance_px, 0.5);
  f("implicit_grid_world_px", c.implicit_grid_world_px, 1.0);
  f("snap_hysteresis_px", c.snap_hysteresis_px, 0.0);
  f("wheel_zoom_step", c.wheel_zoom_step);
  f("wheel_pan_step_px", c.wheel_pan_step_px, 1.0);
  f("minimum_zoom", c.minimum_zoom);
  f("maximum_zoom", c.maximum_zoom);
  f("fit_padding_fraction", c.fit_padding_fraction, 0.0);
  f("fit_padding_min_px", c.fit_padding_min_px, 0.0);
  f("minimap_width_px", c.minimap_width_px, 40.0);
  f("minimap_height_px", c.minimap_height_px, 60.0);
  f("keyboard_pan_step_px", c.keyboard_pan_step_px, 1.0);
  f("keyboard_pan_page_fraction", c.keyboard_pan_page_fraction, 0.1);
  f("keyboard_nudge_world_px", c.keyboard_nudge_world_px, 0.5);
  f("keyboard_nudge_shift_multiplier", c.keyboard_nudge_shift_multiplier, 1.0);
  f("tunnel_fade_length_px", c.tunnel_fade_length_px, 0.0);
  f("tunnel_half_gap_px", c.tunnel_half_gap_px, 0.0);
  f("hop_corner_clearance_px", c.hop_corner_clearance_px, 0.0);
  f("line_hop_radius_px", c.line_hop_radius_px, 1.0);
  f("repeated_paste_offset_x_world_px", c.repeated_paste_offset_x_world_px,
    0.0);
  f("repeated_paste_offset_y_world_px", c.repeated_paste_offset_y_world_px,
    0.0);
  f("edge_scroll_band_px", c.edge_scroll_band_px, 4.0);
  f("edge_scroll_min_px_per_frame", c.edge_scroll_min_px_per_frame, 1.0);
  f("edge_scroll_max_px_per_frame", c.edge_scroll_max_px_per_frame, 1.0);
  f("action_bar_expand_delay_ms", c.action_bar_expand_delay_ms);
  f("action_bar_exit_grace_ms", c.action_bar_exit_grace_ms);
  f("minimap_delay_ms", c.minimap_delay_ms, 0);
  f("fit_animation_ms", c.fit_animation_ms, 0);
  f("edge_scroll_interval_ms", c.edge_scroll_interval_ms, 4);
  f("block_name_hover_delay_ms", c.block_name_hover_delay_ms, 0);
  f("port_value_refresh_interval_ms", c.port_value_refresh_interval_ms, 50);
  f("minimap_wire_limit", c.minimap_wire_limit, 0);
  f("auto_layout_max_undo_snapshots", c.auto_layout_max_undo_snapshots, 1);
  f("scroll_wheel_controls_zoom", c.scroll_wheel_controls_zoom);
  f("crossing_vertical_under_horizontal", c.crossing_vertical_under_horizontal);
  f("edit_key_parameter_on_add", c.edit_key_parameter_on_add);
}

template <typename Self, typename Codec>
void VisitAutoLayoutFields(Self& a, const Codec& f) {
  f("base_col_gap", a.base_col_gap, 10.0);
  f("wire_channel_step", a.wire_channel_step, 0.0);
  f("max_col_gap", a.max_col_gap, 0.0);
  f("row_gap", a.row_gap, 4.0);
  f("dummy_track_height", a.dummy_track_height, 4.0);
  f("self_loop_headroom", a.self_loop_headroom, 0.0);
  f("component_gap", a.component_gap, 8.0);
  f("area_padding", a.area_padding, 4.0);
  f("grid_snap", a.grid_snap, 0.0);
  f("corridor_end_clearance", a.corridor_end_clearance, 0.0);
  f("obstacle_buffer", a.obstacle_buffer, 0.0);
  f("target_component_aspect_ratio", a.target_component_aspect_ratio, 0.0);
  f("sld_busbar_end_margin", a.sld_busbar_end_margin, 0.0);
  f("sld_busbar_pin_spacing", a.sld_busbar_pin_spacing, 4.0);
  f("max_crossing_sweeps", a.max_crossing_sweeps, 1);
  f("max_area_nesting_depth", a.max_area_nesting_depth, 1);
  f("max_total_nodes_budget", a.max_total_nodes_budget, 64);
  f("global_net_fanout_threshold", a.global_net_fanout_threshold, 0);
  f("sld_exact_grid_max_buses", a.sld_exact_grid_max_buses, 1);
  f("pull_sources_right", a.pull_sources_right);
  f("align_sinks_right", a.align_sinks_right);
  f("respect_areas", a.respect_areas);
  f("align_ports_straight", a.align_ports_straight);
  f("enable_shared_net_dummies", a.enable_shared_net_dummies);
  f("enable_layered_channel_routing", a.enable_layered_channel_routing);
  f("enable_network_simplex_layering", a.enable_network_simplex_layering);
  f("enable_port_aware_bk", a.enable_port_aware_bk);
  f("auto_flip_feedback", a.auto_flip_feedback);
  f("preserve_mental_map_ties", a.preserve_mental_map_ties);
  f("enable_quality_gate", a.enable_quality_gate);
  f("resize_to_fit_content", a.resize_to_fit_content);
  f("enable_busbar_sld_layout", a.enable_busbar_sld_layout);
}

QJsonObject InteractionToJson(const InteractionConfig& cfg) {
  QJsonObject root;
  root.insert(QStringLiteral("schema_version"), 1);
  root.insert(QStringLiteral("block_selection"),
              EnumToString(cfg.block_selection, kMarqueePolicies));
  root.insert(QStringLiteral("wire_selection"),
              EnumToString(cfg.wire_selection, kMarqueePolicies));
  root.insert(QStringLiteral("minimap_mode"),
              EnumToString(cfg.minimap_mode, kMinimapModes));
  root.insert(QStringLiteral("cross_style"),
              EnumToString(cfg.cross_style, kCrossStyles));
  VisitInteractionFields(cfg, ConfigWriter{&root});
  QJsonObject auto_layout;
  VisitAutoLayoutFields(cfg.auto_layout, ConfigWriter{&auto_layout});
  root.insert(QStringLiteral("auto_layout"), auto_layout);
  return root;
}

bool InteractionFromJson(const QJsonObject& root, InteractionConfig* out_cfg) {
  if (!out_cfg) return false;
  InteractionConfig cfg;
  cfg.block_selection =
      EnumFromJson(root.value(QStringLiteral("block_selection")),
                   cfg.block_selection, kMarqueePolicies);
  cfg.wire_selection =
      EnumFromJson(root.value(QStringLiteral("wire_selection")),
                   cfg.wire_selection, kMarqueePolicies);
  cfg.minimap_mode = EnumFromJson(root.value(QStringLiteral("minimap_mode")),
                                  cfg.minimap_mode, kMinimapModes);
  cfg.cross_style = EnumFromJson(root.value(QStringLiteral("cross_style")),
                                 cfg.cross_style, kCrossStyles);
  VisitInteractionFields(cfg, ConfigReader{root});

  // Stub lengths and action-bar delays reject explicit invalid values strictly.
  auto check_strict_double = [&](const char* key, double* value) {
    const QJsonValue field = root.value(QLatin1String(key));
    if (!field.isUndefined()) *value = field.toDouble(-1.0);
  };
  auto check_strict_int = [&](const char* key, int* value) {
    const QJsonValue field = root.value(QLatin1String(key));
    if (!field.isUndefined()) *value = field.toInt(-1);
  };
  check_strict_double("preferred_pin_stub_world_px",
                      &cfg.preferred_pin_stub_world_px);
  check_strict_double("minimum_destination_stub_world_px",
                      &cfg.minimum_destination_stub_world_px);
  check_strict_int("action_bar_expand_delay_ms",
                   &cfg.action_bar_expand_delay_ms);
  check_strict_int("action_bar_exit_grace_ms", &cfg.action_bar_exit_grace_ms);
  if (const char* field = cfg.InvalidRoutingOrTimingField()) {
    qWarning("Invalid interaction setting: %s", field);
    return false;
  }

  const QJsonValue al_val = root.value(QStringLiteral("auto_layout"));
  if (al_val.isObject()) {
    VisitAutoLayoutFields(cfg.auto_layout, ConfigReader{al_val.toObject()});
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
