// Implements JSON parsing, preset palettes, and persistence for ConfigService.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#include "canvas/core/config_service.h"

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <algorithm>
#include <cmath>

namespace canvas::core {

namespace {

constexpr char kThemeFileName[] = "CanvasThemeConfig.json";
constexpr char kInteractionFileName[] = "InteractionConfig.json";
constexpr int kHotReloadDebounceMs = 100;
constexpr qint64 kMaxConfigFileBytes = 4 * 1024 * 1024;

void NormalizeZoomBounds(InteractionConfig* cfg) {
  if (!cfg) return;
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
  const int n = v.toInt();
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

QJsonObject ThemeToJson(const ThemeConfig& cfg) {
  QJsonObject colors;
  colors.insert(QStringLiteral("selection"),
                ConfigService::FormatColorHex(cfg.selection));
  colors.insert(QStringLiteral("reference"),
                ConfigService::FormatColorHex(cfg.reference));
  colors.insert(QStringLiteral("selection_glow"),
                ConfigService::FormatColorHex(cfg.selection_glow));
  colors.insert(QStringLiteral("marquee_fill"),
                ConfigService::FormatColorHex(cfg.marquee_fill));
  colors.insert(QStringLiteral("marquee_border"),
                ConfigService::FormatColorHex(cfg.marquee_border));
  colors.insert(QStringLiteral("selected_block_name"),
                ConfigService::FormatColorHex(cfg.selected_block_name));
  colors.insert(QStringLiteral("smart_guide"),
                ConfigService::FormatColorHex(cfg.smart_guide));
  colors.insert(QStringLiteral("comment_veil"),
                ConfigService::FormatColorHex(cfg.comment_veil));
  colors.insert(QStringLiteral("comment_through_line"),
                ConfigService::FormatColorHex(cfg.comment_through_line));
  colors.insert(QStringLiteral("virtual_bus"),
                ConfigService::FormatColorHex(cfg.virtual_bus));
  colors.insert(QStringLiteral("nonvirtual_bus"),
                ConfigService::FormatColorHex(cfg.nonvirtual_bus));
  colors.insert(QStringLiteral("array_bus"),
                ConfigService::FormatColorHex(cfg.array_bus));
  colors.insert(QStringLiteral("domain_electrical"),
                ConfigService::FormatColorHex(cfg.domain_electrical));
  colors.insert(QStringLiteral("domain_mechanical"),
                ConfigService::FormatColorHex(cfg.domain_mechanical));
  colors.insert(QStringLiteral("domain_thermal"),
                ConfigService::FormatColorHex(cfg.domain_thermal));
  colors.insert(QStringLiteral("domain_two_phase"),
                ConfigService::FormatColorHex(cfg.domain_two_phase));
  colors.insert(QStringLiteral("sample_continuous"),
                ConfigService::FormatColorHex(cfg.sample_continuous));
  colors.insert(QStringLiteral("sample_fixed_minor"),
                ConfigService::FormatColorHex(cfg.sample_fixed_minor));
  colors.insert(QStringLiteral("sample_asynchronous"),
                ConfigService::FormatColorHex(cfg.sample_asynchronous));
  colors.insert(QStringLiteral("sample_init_term_reset"),
                ConfigService::FormatColorHex(cfg.sample_init_term_reset));
  colors.insert(QStringLiteral("sample_constant"),
                ConfigService::FormatColorHex(cfg.sample_constant));
  colors.insert(QStringLiteral("sample_multirate"),
                ConfigService::FormatColorHex(cfg.sample_multirate));
  colors.insert(QStringLiteral("sample_union"),
                ConfigService::FormatColorHex(cfg.sample_union));
  colors.insert(QStringLiteral("canvas_background"),
                ConfigService::FormatColorHex(cfg.canvas_background));
  colors.insert(QStringLiteral("trace_dim_veil"),
                ConfigService::FormatColorHex(cfg.trace_dim_veil));
  colors.insert(QStringLiteral("block_fill"),
                ConfigService::FormatColorHex(cfg.block_fill));
  colors.insert(QStringLiteral("block_border"),
                ConfigService::FormatColorHex(cfg.block_border));
  colors.insert(QStringLiteral("dangling_signal"),
                ConfigService::FormatColorHex(cfg.dangling_signal));
  colors.insert(QStringLiteral("associated_element"),
                ConfigService::FormatColorHex(cfg.associated_element));
  colors.insert(QStringLiteral("associated_glow"),
                ConfigService::FormatColorHex(cfg.associated_glow));
  colors.insert(QStringLiteral("area_fill"),
                ConfigService::FormatColorHex(cfg.area_fill));
  colors.insert(QStringLiteral("area_grip"),
                ConfigService::FormatColorHex(cfg.area_grip));
  colors.insert(QStringLiteral("markup_fill"),
                ConfigService::FormatColorHex(cfg.markup_fill));
  colors.insert(QStringLiteral("trace_path"),
                ConfigService::FormatColorHex(cfg.trace_path));
  colors.insert(QStringLiteral("trace_candidate"),
                ConfigService::FormatColorHex(cfg.trace_candidate));
  colors.insert(QStringLiteral("trace_custom"),
                ConfigService::FormatColorHex(cfg.trace_custom));
  colors.insert(QStringLiteral("port_preview"),
                ConfigService::FormatColorHex(cfg.port_preview));
  colors.insert(QStringLiteral("breakpoint_hit_arrow"),
                ConfigService::FormatColorHex(cfg.breakpoint_hit_arrow));
  colors.insert(QStringLiteral("edit_time_error"),
                ConfigService::FormatColorHex(cfg.edit_time_error));
  colors.insert(QStringLiteral("edit_time_warning"),
                ConfigService::FormatColorHex(cfg.edit_time_warning));

  QJsonObject dims;
  dims.insert(QStringLiteral("selection_outline_px"), cfg.selection_outline_px);
  dims.insert(QStringLiteral("selection_glow_px"), cfg.selection_glow_px);
  dims.insert(QStringLiteral("reference_arm_px"), cfg.reference_arm_px);
  dims.insert(QStringLiteral("reference_outset_px"), cfg.reference_outset_px);
  dims.insert(QStringLiteral("focus_outline_px"), cfg.focus_outline_px);
  dims.insert(QStringLiteral("resize_handle_px"), cfg.resize_handle_px);
  dims.insert(QStringLiteral("multi_box_outset_px"), cfg.multi_box_outset_px);
  dims.insert(QStringLiteral("marquee_outline_px"), cfg.marquee_outline_px);
  dims.insert(QStringLiteral("block_border_world_px"),
              cfg.block_border_world_px);
  dims.insert(QStringLiteral("scalar_wire_world_px"), cfg.scalar_wire_world_px);
  dims.insert(QStringLiteral("wide_wire_world_px"), cfg.wide_wire_world_px);
  dims.insert(QStringLiteral("wide_wire_floor_px"), cfg.wide_wire_floor_px);
  dims.insert(QStringLiteral("control_wire_world_px"),
              cfg.control_wire_world_px);
  dims.insert(QStringLiteral("text_lod_screen_px"), cfg.text_lod_screen_px);
  dims.insert(QStringLiteral("icon_lod_zoom"), cfg.icon_lod_zoom);
  dims.insert(QStringLiteral("content_preview_min_block_width_px"),
              cfg.content_preview_min_block_width_px);
  dims.insert(QStringLiteral("content_preview_min_block_height_px"),
              cfg.content_preview_min_block_height_px);
  dims.insert(QStringLiteral("content_preview_min_screen_px"),
              cfg.content_preview_min_screen_px);
  dims.insert(QStringLiteral("content_preview_inset_px"),
              cfg.content_preview_inset_px);
  dims.insert(QStringLiteral("input_arrow_length_px"),
              cfg.input_arrow_length_px);
  dims.insert(QStringLiteral("input_arrow_width_px"), cfg.input_arrow_width_px);
  dims.insert(QStringLiteral("mux_bar_world_width_px"),
              cfg.mux_bar_world_width_px);
  dims.insert(QStringLiteral("arrow_tip_inset_px"), cfg.arrow_tip_inset_px);
  dims.insert(QStringLiteral("smart_guide_width_px"), cfg.smart_guide_width_px);
  dims.insert(QStringLiteral("comment_badge_px"), cfg.comment_badge_px);
  dims.insert(QStringLiteral("virtual_bus_offset_px"),
              cfg.virtual_bus_offset_px);
  dims.insert(QStringLiteral("nonvirtual_bus_width_px"),
              cfg.nonvirtual_bus_width_px);
  dims.insert(QStringLiteral("array_bus_offset_px"), cfg.array_bus_offset_px);

  QJsonObject palette;
  palette.insert(QStringLiteral("preset"),
                 QString::fromStdString(cfg.sample_time_preset));
  palette.insert(
      QStringLiteral("continuous"),
      ConfigService::FormatColorHex(cfg.sample_time_palette.continuous));
  palette.insert(
      QStringLiteral("fixed_minor"),
      ConfigService::FormatColorHex(cfg.sample_time_palette.fixed_minor));
  palette.insert(
      QStringLiteral("discrete_1"),
      ConfigService::FormatColorHex(cfg.sample_time_palette.discrete_1));
  palette.insert(
      QStringLiteral("discrete_2"),
      ConfigService::FormatColorHex(cfg.sample_time_palette.discrete_2));
  palette.insert(
      QStringLiteral("discrete_3"),
      ConfigService::FormatColorHex(cfg.sample_time_palette.discrete_3));
  palette.insert(
      QStringLiteral("discrete_4"),
      ConfigService::FormatColorHex(cfg.sample_time_palette.discrete_4));
  palette.insert(
      QStringLiteral("discrete_5"),
      ConfigService::FormatColorHex(cfg.sample_time_palette.discrete_5));
  palette.insert(
      QStringLiteral("asynchronous"),
      ConfigService::FormatColorHex(cfg.sample_time_palette.asynchronous));
  palette.insert(
      QStringLiteral("init_term_reset"),
      ConfigService::FormatColorHex(cfg.sample_time_palette.init_term_reset));
  palette.insert(
      QStringLiteral("constant"),
      ConfigService::FormatColorHex(cfg.sample_time_palette.constant));
  palette.insert(
      QStringLiteral("multirate"),
      ConfigService::FormatColorHex(cfg.sample_time_palette.multirate));
  palette.insert(
      QStringLiteral("union_rate"),
      ConfigService::FormatColorHex(cfg.sample_time_palette.union_rate));
  palette.insert(
      QStringLiteral("triggered"),
      ConfigService::FormatColorHex(cfg.sample_time_palette.triggered));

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
  ReadColor(colors, "selection", &cfg.selection);
  ReadColor(colors, "reference", &cfg.reference);
  ReadColor(colors, "selection_glow", &cfg.selection_glow);
  ReadColor(colors, "marquee_fill", &cfg.marquee_fill);
  ReadColor(colors, "marquee_border", &cfg.marquee_border);
  ReadColor(colors, "selected_block_name", &cfg.selected_block_name);
  ReadColor(colors, "smart_guide", &cfg.smart_guide);
  ReadColor(colors, "comment_veil", &cfg.comment_veil);
  ReadColor(colors, "comment_through_line", &cfg.comment_through_line);
  ReadColor(colors, "virtual_bus", &cfg.virtual_bus);
  ReadColor(colors, "nonvirtual_bus", &cfg.nonvirtual_bus);
  ReadColor(colors, "array_bus", &cfg.array_bus);
  ReadColor(colors, "domain_electrical", &cfg.domain_electrical);
  ReadColor(colors, "domain_mechanical", &cfg.domain_mechanical);
  ReadColor(colors, "domain_thermal", &cfg.domain_thermal);
  ReadColor(colors, "domain_two_phase", &cfg.domain_two_phase);
  ReadColor(colors, "sample_continuous", &cfg.sample_continuous);
  ReadColor(colors, "sample_fixed_minor", &cfg.sample_fixed_minor);
  ReadColor(colors, "sample_asynchronous", &cfg.sample_asynchronous);
  ReadColor(colors, "sample_init_term_reset", &cfg.sample_init_term_reset);
  ReadColor(colors, "sample_constant", &cfg.sample_constant);
  ReadColor(colors, "sample_multirate", &cfg.sample_multirate);
  ReadColor(colors, "sample_union", &cfg.sample_union);
  ReadColor(colors, "canvas_background", &cfg.canvas_background);
  ReadColor(colors, "trace_dim_veil", &cfg.trace_dim_veil);
  ReadColor(colors, "block_fill", &cfg.block_fill);
  ReadColor(colors, "block_border", &cfg.block_border);
  ReadColor(colors, "dangling_signal", &cfg.dangling_signal);
  ReadColor(colors, "associated_element", &cfg.associated_element);
  ReadColor(colors, "associated_glow", &cfg.associated_glow);
  ReadColor(colors, "area_fill", &cfg.area_fill);
  ReadColor(colors, "area_grip", &cfg.area_grip);
  ReadColor(colors, "markup_fill", &cfg.markup_fill);
  ReadColor(colors, "trace_path", &cfg.trace_path);
  ReadColor(colors, "trace_candidate", &cfg.trace_candidate);
  ReadColor(colors, "trace_custom", &cfg.trace_custom);
  ReadColor(colors, "port_preview", &cfg.port_preview);
  ReadColor(colors, "breakpoint_hit_arrow", &cfg.breakpoint_hit_arrow);
  ReadColor(colors, "edit_time_error", &cfg.edit_time_error);
  ReadColor(colors, "edit_time_warning", &cfg.edit_time_warning);

  const QJsonObject dims =
      root.value(QStringLiteral("dimensions")).isObject()
          ? root.value(QStringLiteral("dimensions")).toObject()
          : root;
  ReadDouble(dims, "selection_outline_px", &cfg.selection_outline_px, 0.5);
  ReadDouble(dims, "selection_glow_px", &cfg.selection_glow_px, 0.0);
  ReadDouble(dims, "reference_arm_px", &cfg.reference_arm_px, 1.0);
  ReadDouble(dims, "reference_outset_px", &cfg.reference_outset_px, 0.0);
  ReadDouble(dims, "focus_outline_px", &cfg.focus_outline_px, 0.5);
  ReadDouble(dims, "resize_handle_px", &cfg.resize_handle_px, 2.0);
  ReadDouble(dims, "multi_box_outset_px", &cfg.multi_box_outset_px, 0.0);
  ReadDouble(dims, "marquee_outline_px", &cfg.marquee_outline_px, 0.5);
  ReadDouble(dims, "block_border_world_px", &cfg.block_border_world_px, 0.5);
  ReadDouble(dims, "scalar_wire_world_px", &cfg.scalar_wire_world_px, 0.5);
  ReadDouble(dims, "wide_wire_world_px", &cfg.wide_wire_world_px, 0.5);
  ReadDouble(dims, "wide_wire_floor_px", &cfg.wide_wire_floor_px, 0.5);
  ReadDouble(dims, "control_wire_world_px", &cfg.control_wire_world_px, 0.5);
  ReadDouble(dims, "text_lod_screen_px", &cfg.text_lod_screen_px, 1.0);
  ReadDouble(dims, "icon_lod_zoom", &cfg.icon_lod_zoom, 0.01);
  ReadDouble(dims, "content_preview_min_block_width_px",
             &cfg.content_preview_min_block_width_px, 10.0);
  ReadDouble(dims, "content_preview_min_block_height_px",
             &cfg.content_preview_min_block_height_px, 10.0);
  ReadDouble(dims, "content_preview_min_screen_px",
             &cfg.content_preview_min_screen_px, 8.0);
  ReadDouble(dims, "content_preview_inset_px", &cfg.content_preview_inset_px,
             0.0);
  ReadDouble(dims, "input_arrow_length_px", &cfg.input_arrow_length_px, 2.0);
  ReadDouble(dims, "input_arrow_width_px", &cfg.input_arrow_width_px, 2.0);
  ReadDouble(dims, "mux_bar_world_width_px", &cfg.mux_bar_world_width_px, 5.0);
  ReadDouble(dims, "arrow_tip_inset_px", &cfg.arrow_tip_inset_px, 0.0);
  ReadDouble(dims, "smart_guide_width_px", &cfg.smart_guide_width_px, 0.5);
  ReadDouble(dims, "comment_badge_px", &cfg.comment_badge_px, 6.0);
  ReadDouble(dims, "virtual_bus_offset_px", &cfg.virtual_bus_offset_px, 0.5);
  ReadDouble(dims, "nonvirtual_bus_width_px", &cfg.nonvirtual_bus_width_px,
             0.5);
  ReadDouble(dims, "array_bus_offset_px", &cfg.array_bus_offset_px, 0.5);

  if (root.value(QStringLiteral("sample_time_palette")).isObject()) {
    const QJsonObject pal =
        root.value(QStringLiteral("sample_time_palette")).toObject();
    if (pal.value(QStringLiteral("preset")).isString()) {
      cfg.sample_time_preset =
          pal.value(QStringLiteral("preset")).toString().toStdString();
      cfg.sample_time_palette =
          SampleTimePalette::ForPreset(cfg.sample_time_preset);
    }
    ReadColor(pal, "continuous", &cfg.sample_time_palette.continuous);
    ReadColor(pal, "fixed_minor", &cfg.sample_time_palette.fixed_minor);
    ReadColor(pal, "discrete_1", &cfg.sample_time_palette.discrete_1);
    ReadColor(pal, "discrete_2", &cfg.sample_time_palette.discrete_2);
    ReadColor(pal, "discrete_3", &cfg.sample_time_palette.discrete_3);
    ReadColor(pal, "discrete_4", &cfg.sample_time_palette.discrete_4);
    ReadColor(pal, "discrete_5", &cfg.sample_time_palette.discrete_5);
    ReadColor(pal, "asynchronous", &cfg.sample_time_palette.asynchronous);
    ReadColor(pal, "init_term_reset", &cfg.sample_time_palette.init_term_reset);
    ReadColor(pal, "constant", &cfg.sample_time_palette.constant);
    ReadColor(pal, "multirate", &cfg.sample_time_palette.multirate);
    ReadColor(pal, "union_rate", &cfg.sample_time_palette.union_rate);
    ReadColor(pal, "triggered", &cfg.sample_time_palette.triggered);
  }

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
  root.insert(QStringLiteral("auto_layout_async_threshold"),
              static_cast<qint64>(cfg.auto_layout_async_threshold));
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
  ReadDouble(root, "minimum_block_size_px", &cfg.minimum_block_size_px,
             ThemeTokens::kMinimumBlockSizePx);
  ReadDouble(root, "minimum_lead_out_world_px", &cfg.minimum_lead_out_world_px,
             1.0);
  ReadDouble(root, "preferred_pin_stub_world_px",
             &cfg.preferred_pin_stub_world_px, 1.0);
  ReadDouble(root, "minimum_destination_stub_world_px",
             &cfg.minimum_destination_stub_world_px, 1.0);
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
  ReadInt(root, "action_bar_expand_delay_ms", &cfg.action_bar_expand_delay_ms,
          0);
  ReadInt(root, "action_bar_exit_grace_ms", &cfg.action_bar_exit_grace_ms, 0);
  ReadBool(root, "scroll_wheel_controls_zoom",
           &cfg.scroll_wheel_controls_zoom);
  ReadDouble(root, "wheel_zoom_step", &cfg.wheel_zoom_step, 1.01);
  ReadDouble(root, "wheel_pan_step_px", &cfg.wheel_pan_step_px, 1.0);
  ReadDouble(root, "minimum_zoom", &cfg.minimum_zoom, 0.01);
  ReadDouble(root, "maximum_zoom", &cfg.maximum_zoom, 0.5);
  NormalizeZoomBounds(&cfg);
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
  int async_thresh = static_cast<int>(cfg.auto_layout_async_threshold);
  ReadInt(root, "auto_layout_async_threshold", &async_thresh, 0);
  cfg.auto_layout_async_threshold = static_cast<std::size_t>(async_thresh);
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
  cfg.minimum_block_size_px =
      std::max(ThemeTokens::kMinimumBlockSizePx, cfg.minimum_block_size_px);
  *out_cfg = cfg;
  return true;
}

bool WriteJsonAtomic(const QString& file_path, const QJsonObject& obj) {
  const QFileInfo info(file_path);
  QDir().mkpath(info.absolutePath());
  QSaveFile out(file_path);
  if (!out.open(QIODevice::WriteOnly)) {
    return false;
  }
  const QByteArray payload = QJsonDocument(obj).toJson(QJsonDocument::Indented);
  if (out.write(payload) != payload.size()) {
    out.cancelWriting();
    return false;
  }
  return out.commit();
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
  emit ThemeConfigChanged();
}

void ConfigService::SetInteraction(const InteractionConfig& cfg) {
  interaction_ = cfg;
  interaction_.minimum_block_size_px =
      std::max(ThemeTokens::kMinimumBlockSizePx, cfg.minimum_block_size_px);
  NormalizeZoomBounds(&interaction_);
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
