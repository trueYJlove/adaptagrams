// Unit test suite for L1 canvas_core document, geometry, snapping, and presets.
// Runs headless under QCoreApplication without QtWidgets dependencies.
// See docs/guide/15_testing_and_benchmarks.md

#include <QCoreApplication>
#include <QDir>
#include <QEventLoop>
#include <QFile>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QSaveFile>
#include <QTemporaryDir>
#include <QTimer>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "canvas/core/block_registry.h"
#include "canvas/core/canvas_geometry_core.h"
#include "canvas/core/canvas_model.h"
#include "canvas/core/config_service.h"
#include "canvas/core/interaction_config.h"
#include "canvas/core/model_serializer.h"
#include "canvas/core/shortcut_registry.h"
#include "canvas/core/spatial_scene_index.h"
#include "canvas/core/symbol_evaluator.h"
#include "canvas/core/theme_config.h"
#include "localroute/local_orthogonal_router.h"

#ifdef Q_OS_LINUX
#include <sys/resource.h>

#include <QProcess>
#include <csignal>
#endif

namespace {

void Require(bool cond, const char* msg) {
  if (!cond) {
    throw std::runtime_error(msg);
  }
}

#ifdef Q_OS_LINUX
// Run only in a disposable child. The limit simulates a partial file write,
// without changing the parent, filling a volume or writing any user files.
void CheckShortWrite() {
  using canvas::core::ConfigService;
  using canvas::core::ModelSerializer;
  using canvas::core::ProjectSaveFailure;
  using canvas::core::SerializedProject;
  QTemporaryDir scratch;
  Require(scratch.isValid(), "create short-write fixture");
  const auto path = scratch.filePath("project.json");
  const auto theme = scratch.filePath("theme.json");
  const auto interaction = scratch.filePath("interaction.json");
  ConfigService config;
  SerializedProject project;
  project.pages.emplace_back();
  project.app_version.assign(2000, 'A');
  Require(ModelSerializer::SaveToFile(path, project) &&
              config.SaveThemeFile(theme) &&
              config.SaveInteractionFile(interaction),
          "create known good files before limiting writes");
  const auto read = [](const QString& name) {
    QFile f(name);
    Require(f.open(QIODevice::ReadOnly), "open short-write fixture");
    return f.readAll();
  };
  const auto original = read(path);
  const auto colors = read(theme);
  const auto settings = read(interaction);
  project.app_version.assign(2500, 'B');

  struct rlimit previous {};
  Require(getrlimit(RLIMIT_FSIZE, &previous) == 0 &&
              std::signal(SIGXFSZ, SIG_IGN) != SIG_ERR,
          "prepare short-write injection");
  auto limited = previous;
  limited.rlim_cur = 256;
  Require(setrlimit(RLIMIT_FSIZE, &limited) == 0, "limit child writes");
  auto failure = ProjectSaveFailure::kNone;
  std::string error;
  const bool saved =
      ModelSerializer::SaveToFile(path, project, &error, &failure);
  const bool saved_theme = config.SaveThemeFile(theme);
  const bool saved_interaction = config.SaveInteractionFile(interaction);
  Require(setrlimit(RLIMIT_FSIZE, &previous) == 0, "restore child write limit");
  Require(read(path) == original && !saved && !error.empty() &&
              failure == ProjectSaveFailure::kDestination,
          "a short write must not replace the original or report success");
  Require(!saved_theme && !saved_interaction && read(theme) == colors &&
              read(interaction) == settings,
          "a short write must preserve both configuration files");
  const auto alternate = scratch.filePath("recovered.json");
  SerializedProject recovered;
  Require(ModelSerializer::SaveToFile(alternate, project) &&
              ModelSerializer::LoadFromFile(alternate, &recovered) &&
              recovered.app_version == project.app_version,
          "save and reopen elsewhere after a short write");
}
#endif

bool WaitForSignal(QTimer& timeout, QEventLoop& loop, int max_ms) {
  timeout.setSingleShot(true);
  timeout.start(max_ms);
  loop.exec();
  return !timeout.isActive() ? false : true;
}

QJsonObject ReadThemeObject(const QString& path) {
  QFile file(path);
  Require(file.open(QIODevice::ReadOnly), "open theme fixture");
  const auto doc = QJsonDocument::fromJson(file.readAll());
  Require(doc.isObject(), "theme fixture must be a JSON object");
  return doc.object();
}

void CheckShippedTheme(const QString& scratch_path) {
  using canvas::core::ConfigService;
  const auto source = QString::fromUtf8(SHIPPED_THEME_PATH);
  const auto shipped = ReadThemeObject(source);
  ConfigService factory;
  Require(factory.SaveThemeFile(scratch_path) &&
              ReadThemeObject(scratch_path) == shipped,
          "shipped theme must match all and only canonical factory fields");

  // A stock round trip alone misses ignored readers that happen to use the
  // right defaults. Vary every color and dimension, not just one per group.
  auto varied = shipped;
  int n = 0;
  for (const auto& group :
       {QStringLiteral("colors"), QStringLiteral("sample_time_palette")}) {
    auto colors = shipped.value(group).toObject();
    for (const auto& key : colors.keys()) {
      colors.insert(key,
                    key == QStringLiteral("preset")
                        ? QStringLiteral("color_blind_accessible")
                        : ConfigService::FormatColorHex(0xA0103040u + ++n));
    }
    varied.insert(group, colors);
  }
  const auto dims_key = QStringLiteral("dimensions");
  auto dims = shipped.value(dims_key).toObject();
  for (const auto& key : dims.keys()) {
    dims.insert(key, dims.value(key).toDouble() + 0.125);
  }
  varied.insert(dims_key, dims);
  varied.insert(QStringLiteral("modern_theme_enabled"), false);
  varied.insert(QStringLiteral("shadow_lod_min_zoom"), 0.625);
  varied.insert(QStringLiteral("content_preview_max_depth"), 3);
  const auto input = scratch_path + QStringLiteral(".custom");
  const auto write_input = [&](const QJsonObject& obj) {
    QFile file(input);
    const auto bytes = QJsonDocument(obj).toJson();
    Require(
        file.open(QIODevice::WriteOnly) && file.write(bytes) == bytes.size(),
        "write theme input");
  };
  const auto round_trip = [&](const QString& path,
                              const QJsonObject& expected) {
    ConfigService first;
    ConfigService second;
    Require(first.LoadThemeFile(path) && first.SaveThemeFile(scratch_path) &&
                ReadThemeObject(scratch_path) == expected &&
                second.LoadThemeFile(scratch_path) &&
                second.SaveThemeFile(scratch_path) &&
                ReadThemeObject(scratch_path) == expected,
            "theme values must survive load, save and independent reload");
  };
  round_trip(source, shipped);
  write_input(varied);
  round_trip(input, varied);

  // A non-default legacy handle field round-trips but has no visual owner in
  // the theme. Only InteractionConfig controls handle drawing and hit testing.
  dims.insert(QStringLiteral("resize_handle_px"), 11.0);
  varied.insert(dims_key, dims);
  auto legacy = varied;
  auto colors = legacy.value(QStringLiteral("colors")).toObject();
  for (const char* key : {"virtual_bus", "nonvirtual_bus", "array_bus"}) {
    colors.insert(QLatin1String(key), QStringLiteral("#FFFF00FF"));
  }
  legacy.insert(QStringLiteral("colors"), colors);
  for (const char* key : {"selection_outline_px", "selection_glow_px",
                          "nonvirtual_bus_width_px"}) {
    dims.insert(QLatin1String(key), 12.0);
  }
  legacy.insert(dims_key, dims);
  write_input(legacy);
  round_trip(input, varied);
  Require(ReadThemeObject(input) == legacy, "never rewrite the imported theme");
}

void CheckProjectCollections(const QJsonObject& document) {
  using canvas::core::ModelSerializer;
  using canvas::core::PageIdCounters;
  using canvas::core::SerializedProject;
  constexpr auto last = std::numeric_limits<localroute::Id>::max() - 2;
  Require(PageIdCounters::CanAllocate(last) &&
              !PageIdCounters::CanAllocate(last, 2) &&
              PageIdCounters::CanAllocate(last + 1, 0) &&
              !PageIdCounters::CanAllocate(last + 1) &&
              !PageIdCounters::CanAllocate(0) &&
              !PageIdCounters::CanAllocate(
                  1, std::numeric_limits<std::uint64_t>::max()),
          "sparse allocation must not wrap into reserved IDs");
  const auto pages = QStringLiteral("pages");
  const auto annotations = QStringLiteral("annotations");
  const auto links = QStringLiteral("connectors");
  for (const int version : {1, 2}) {
    auto root = document;
    root.insert(QStringLiteral("schema_version"), version);
    SerializedProject loaded;
    Require(ModelSerializer::FromJson(root, &loaded) &&
                ModelSerializer::DeserializeFromBytes(
                    ModelSerializer::SerializeToBytes(loaded), &loaded) &&
                loaded.pages.at(0)
                        .model.annotations()
                        .at(0)
                        .connectors.at(0)
                        .target_block_id == 2,
            "v1/v2 annotation link round trip");
    const auto page = root.value(pages).toArray().at(0).toObject();
    const auto reject = [&](QJsonObject malformed) {
      auto input = root;
      input.insert(pages, QJsonArray{malformed});
      std::string error;
      Require(!ModelSerializer::FromJson(input, &loaded, &error) &&
                  !error.empty() &&
                  loaded.pages.at(0).model.annotations().at(0).id == 77,
              "wrong collection type must not replace the output");
    };
    for (const auto& name :
         {annotations, QStringLiteral("conns"), QStringLiteral("blocks"),
          QStringLiteral("routes"), QStringLiteral("dangling_signals")}) {
      auto bad = page;
      bad.insert(name, QJsonObject{});
      reject(bad);
    }
    for (const auto& wrong :
         {QJsonValue(QJsonValue::Null), QJsonValue(12),
          QJsonValue(QJsonObject{}), QJsonValue(QJsonArray{false})}) {
      auto bad = page;
      auto note = page.value(annotations).toArray().at(0).toObject();
      note.insert(links, wrong);
      bad.insert(annotations, QJsonArray{note});
      reject(bad);
    }
    auto sparse = page;
    auto note = page.value(annotations).toArray().at(0).toObject();
    note.insert(QStringLiteral("id"), static_cast<double>(last + 1));
    sparse.insert(annotations, QJsonArray{note});
    reject(sparse);
    // A historical reused link ID must leave space for collision repair.
    note.insert(QStringLiteral("id"), static_cast<double>(last));
    auto link = note.value(links).toArray().at(0).toObject();
    link.insert(QStringLiteral("id"), static_cast<double>(last));
    note.insert(links, QJsonArray{link});
    sparse.insert(annotations, QJsonArray{note});
    reject(sparse);
    auto legacy = page;
    legacy.remove(annotations);
    root.insert(pages, QJsonArray{legacy});
    Require(ModelSerializer::FromJson(root, &loaded) &&
                loaded.pages.at(0).model.annotations().empty(),
            "missing optional collection must remain compatible");
  }
}

void CheckProjectSchema(const QString& path) {
  using canvas::core::ModelSerializer;
  using canvas::core::SerializedProject;

  constexpr int current = SerializedProject::kCurrentSchemaVersion;
  QFile saved(path);
  Require(saved.open(QIODevice::ReadOnly), "read saved project header");
  auto json = QJsonDocument::fromJson(saved.readAll()).object();
  CheckProjectCollections(json);
  const auto key = QStringLiteral("schema_version");
  Require(current >= 2 && json.value(key).toInt() == current,
          "v1 readers must reject the new on-disk format");

  // Some v1 writers already persisted the new fields. Migration must not
  // replace them with defaults or edit the caller's input.
  json.insert(key, 1);
  SerializedProject upgraded;
  Require(ModelSerializer::FromJson(json, &upgraded) &&
              json.value(key).toInt() == 1 &&
              upgraded.schema_version == current && upgraded.pages.size() == 1,
          "v1 projects must upgrade in memory only");
  const auto& model = upgraded.pages.front().model;
  const auto* signal = model.FindSignal(10);
  Require(signal && signal->extra_labels.size() == 2 &&
              model.dangling_signals().size() == 2 &&
              model.dangling_signals().front().is_branch_anchor,
          "v1 migration must preserve labels and branch anchors");

  std::string error;
  Require(
      !ModelSerializer::DeserializeFromBytes(
          R"({"schema_version":99,"pages":[]})", &upgraded, &error) &&
          error.find("unsupported schema_version 99") != std::string::npos &&
          upgraded.pages.size() == 1,
      "future schemas must be diagnosed without replacing the project");

  for (const char* version : {"-1", "1.5", "1e20", "null", "true", R"("2")"}) {
    const auto bytes =
        QByteArray(R"({"pages":[],"schema_version":)") + version + "}";
    error.clear();
    Require(!ModelSerializer::DeserializeFromBytes(bytes, &upgraded, &error) &&
                !error.empty() && upgraded.pages.size() == 1,
            "invalid or unknown schema must not replace the loaded project");
  }

  for (const char* bytes :
       {R"({"pages":[]})", R"({"schema_version":0,"pages":[]})",
        R"({"schema_version":1,"pages":[]})"}) {
    auto legacy = QJsonDocument::fromJson(bytes).object();
    Require(canvas::core::SchemaMigrator::MigrateToLatest(&legacy) &&
                legacy.value(key).toInt() == current,
            "migration must normalize missing, v0 and v1 version headers");
  }
}

}  // namespace

int main(int argc, char* argv[]) {
  QCoreApplication app(argc, argv);
  try {
#ifdef Q_OS_LINUX
    const QString probe = QStringLiteral("--short-write-child");
    if (app.arguments().contains(probe)) {
      CheckShortWrite();
      return 0;
    }
    Require(
        QProcess::execute(app.applicationFilePath(), QStringList{probe}) == 0,
        "isolated short-write regression failed");
#endif

    // 1) ClampBlockDimensions hard 5x5 floor.
    {
      double w = 1.0;
      double h = 2.5;
      canvas::core::ClampBlockDimensions(&w, &h, 1.0);
      Require(std::abs(w - 5.0) < 1e-9 && std::abs(h - 5.0) < 1e-9,
              "ClampBlockDimensions must enforce >= 5.0 floor even if min < 5");

      w = 12.0;
      h = 4.0;
      canvas::core::ClampBlockDimensions(&w, &h, 8.0);
      Require(std::abs(w - 12.0) < 1e-9 && std::abs(h - 8.0) < 1e-9,
              "ClampBlockDimensions must respect custom min > 5.0");
    }

    // 2) Unified QSettings organization and application names.
    {
      auto settings = canvas::core::ConfigService::CreateSettings();
      Require(settings->organizationName() == QLatin1String("localroute") &&
                  settings->applicationName() == QLatin1String("block_canvas"),
              "ConfigService::CreateSettings must use unified QSettings names");
    }

    // 3) ThemeConfig & InteractionConfig JSON round-trip + invalid fallback.
    QTemporaryDir tmp_dir;
    Require(tmp_dir.isValid(), "QTemporaryDir must be valid");
    const QString theme_path =
        tmp_dir.filePath(QStringLiteral("CanvasThemeConfig.json"));
    CheckShippedTheme(theme_path);
    const QString inter_path =
        tmp_dir.filePath(QStringLiteral("InteractionConfig.json"));

    {
      canvas::core::ConfigService writer;
      canvas::core::ThemeConfig theme;
      theme.modern_theme_enabled = false;
      theme.shadow_lod_min_zoom = 0.42;
      theme.canvas_background = 0xFFE8EEF5;
      theme.selection = 0xFF1155CC;
      theme.sample_time_preset = "color_blind_accessible";
      theme.sample_time_palette =
          canvas::core::SampleTimePalette::ColorBlindAccessible();
      writer.SetTheme(theme);
      Require(writer.SaveThemeFile(theme_path), "SaveThemeFile must succeed");

      canvas::core::InteractionConfig inter;
      inter.edit_key_parameter_on_add = false;
      inter.block_name_hover_delay_ms = 180;
      inter.tunnel_half_gap_px = 4.5;
      inter.crossing_vertical_under_horizontal = false;
      inter.minimum_block_size_px = 2.0;  // Must clamp up to 5.0 on Set/Load.
      writer.SetInteraction(inter);
      Require(writer.SaveInteractionFile(inter_path),
              "SaveInteractionFile must succeed");

      canvas::core::ConfigService reader;
      Require(reader.LoadFromDirectory(tmp_dir.path()),
              "LoadFromDirectory must succeed");
      Require(!reader.theme().modern_theme_enabled &&
                  std::abs(reader.theme().shadow_lod_min_zoom - 0.42) < 1e-9 &&
                  reader.theme().canvas_background == 0xFFE8EEF5 &&
                  reader.theme().selection == 0xFF1155CC &&
                  reader.theme().sample_time_preset == "color_blind_accessible",
              "Loaded ThemeConfig mismatch");
      Require(
          !reader.interaction().edit_key_parameter_on_add &&
              reader.interaction().block_name_hover_delay_ms == 180 &&
              std::abs(reader.interaction().tunnel_half_gap_px - 4.5) < 1e-9 &&
              !reader.interaction().crossing_vertical_under_horizontal &&
              std::abs(reader.interaction().minimum_block_size_px - 5.0) < 1e-9,
          "Loaded InteractionConfig mismatch");

      // Invalid JSON must fail safely without corrupting valid loaded state.
      const QString bad_path =
          tmp_dir.filePath(QStringLiteral("BrokenTheme.json"));
      QFile bad_file(bad_path);
      Require(bad_file.open(QIODevice::WriteOnly), "open BrokenTheme.json");
      bad_file.write("{not valid json");
      bad_file.close();
      Require(!reader.LoadThemeFile(bad_path) &&
                  reader.theme().selection == 0xFF1155CC,
              "Invalid JSON must be rejected and preserve previous state");
    }

    {
      canvas::core::ConfigService cfg;
      const auto path = tmp_dir.filePath(QStringLiteral("limits.json"));
      const auto write = [&](const QByteArray& data) {
        QFile f(path);
        Require(f.open(QIODevice::WriteOnly) && f.write(data) == data.size(),
                "write geometry limits");
      };
      write(
          R"({"dimensions":{"wide_wire_floor_px":9.0,"wide_wire_world_px":3.25},"content_preview_max_depth":2.5})");
      Require(cfg.LoadThemeFile(path) &&
                  cfg.theme().wide_wire_floor_px == 5.0 &&
                  cfg.theme().wide_wire_world_px == 3.25 &&
                  cfg.theme().content_preview_max_depth ==
                      canvas::core::ThemeConfig{}.content_preview_max_depth,
              "bound wide-line floor and ignore fractional integer fields");
      auto theme = cfg.theme();
      theme.wide_wire_floor_px = 0.75;
      cfg.SetTheme(theme);
      Require(
          cfg.SaveThemeFile(path) && cfg.LoadThemeFile(path) &&
              cfg.theme().wide_wire_floor_px == 0.75,
          "preserve a valid custom fractional floor across save and reload");
      theme.wide_wire_floor_px = std::numeric_limits<double>::infinity();
      cfg.SetTheme(theme);
      Require(cfg.theme().wide_wire_floor_px ==
                  canvas::core::ThemeTokens::kWideWireFloorPx,
              "nonfinite width must fall back to the factory value");
      write(
          R"({"minimum_zoom":0.075,"maximum_zoom":10.25,"minimap_delay_ms":2.75})");
      Require(cfg.LoadInteractionFile(path) &&
                  cfg.interaction().minimum_zoom == 0.075 &&
                  cfg.interaction().maximum_zoom == 10.25 &&
                  cfg.interaction().minimap_delay_ms ==
                      canvas::core::InteractionConfig{}.minimap_delay_ms,
              "preserve fractional zoom and ignore fractional delay");
    }

    // 4) Directory-level hot-reload under Windows atomic QSaveFile replace.
    {
      canvas::core::ConfigService svc;
      Require(svc.LoadFromDirectory(tmp_dir.path()),
              "initial LoadFromDirectory for hot-reload test failed");
      svc.EnableHotReload(true);

      int theme_signals = 0;
      int inter_signals = 0;
      QEventLoop loop;
      QTimer timeout;
      QObject::connect(&timeout, &QTimer::timeout, &loop, &QEventLoop::quit);
      QObject::connect(&svc, &canvas::core::ConfigService::ThemeConfigChanged,
                       &svc, [&]() {
                         ++theme_signals;
                         loop.quit();
                       });
      QObject::connect(&svc,
                       &canvas::core::ConfigService::InteractionConfigChanged,
                       &svc, [&]() {
                         ++inter_signals;
                         loop.quit();
                       });

      // Simulate editor atomic write + rename on ThemeConfig.
      {
        bool committed = false;
        for (int attempt = 0; attempt < 5 && !committed; ++attempt) {
          if (attempt > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
          }
          QSaveFile sf(theme_path);
          Require(sf.open(QIODevice::WriteOnly), "QSaveFile theme open failed");
          sf.write(
              "{\n"
              "  \"colors\": { \"canvas_background\": \"#FFF4F6FA\", "
              "\"selection\": \"#FF224488\" },\n"
              "  \"modern_theme_enabled\": true\n"
              "}\n");
          committed = sf.commit();
        }
        Require(committed, "QSaveFile theme commit failed");
      }
      WaitForSignal(timeout, loop, 1000);
      timeout.stop();
      Require(theme_signals >= 1 &&
                  svc.theme().canvas_background == 0xFFF4F6FA &&
                  svc.theme().selection == 0xFF224488 &&
                  svc.theme().modern_theme_enabled,
              "Hot-reload did not detect atomic ThemeConfig update");

      // Second atomic save must STILL trigger (proves directory watcher didn't
      // lose the watch after Windows file replacement).
      {
        bool committed = false;
        for (int attempt = 0; attempt < 5 && !committed; ++attempt) {
          if (attempt > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
          }
          QSaveFile sf(inter_path);
          Require(sf.open(QIODevice::WriteOnly),
                  "QSaveFile interaction open failed");
          sf.write(
              "{\n"
              "  \"block_name_hover_delay_ms\": 120,\n"
              "  \"edit_key_parameter_on_add\": true\n"
              "}\n");
          committed = sf.commit();
        }
        Require(committed, "QSaveFile interaction commit failed");
      }
      WaitForSignal(timeout, loop, 1000);
      timeout.stop();
      Require(inter_signals >= 1 &&
                  svc.interaction().block_name_hover_delay_ms == 120 &&
                  svc.interaction().edit_key_parameter_on_add,
              "Hot-reload failed on second atomic update");
    }

    // 5) BlockRegistry single source of truth & extension points.
    {
      const auto& reg = canvas::core::BlockRegistry::Default();
      Require(reg.All().size() >= 25,
              "BlockRegistry::Default must contain all built-in blocks");

      constexpr std::array<const char*, 8> kInlineTypeIds = {
          "builtin.sources.constant",
          "builtin.strings.constant",
          "builtin.math.gain",
          "builtin.routing.goto",
          "builtin.routing.from",
          "builtin.routing.data_store_read",
          "builtin.routing.data_store_write",
          "builtin.strings.scan",
      };
      for (const char* id : kInlineTypeIds) {
        const auto* d = reg.FindByTypeId(id);
        Require(d != nullptr, "Missing built-in inline-value block descriptor");
        Require(d->supports_inline_value && !d->key_parameter_name.empty() &&
                    !d->overflow_placeholder.empty() &&
                    canvas::core::IsInlineValueBlockKind(d->kind),
                "Inline-value block metadata incomplete");
      }

      const auto* bus_sel = reg.FindByTypeId("builtin.routing.bus_selector");
      Require(bus_sel && bus_sel->supports_bus_edge_picker,
              "Bus Selector must advertise bus edge picker");
      const auto* goto_d = reg.FindByTypeId("builtin.routing.goto");
      Require(goto_d && goto_d->supports_tear_off,
              "Goto must advertise tear-off support");
      const auto* sub_d = reg.FindByTypeId("builtin.ports.subsystem");
      Require(sub_d && sub_d->supports_content_preview,
              "Subsystem must advertise content preview");
      const auto* res_d = reg.FindByTypeId("builtin.physical.resistor");
      Require(res_d && res_d->category == "Electrical" &&
                  res_d->default_domain ==
                      canvas::core::PhysicalDomain::kElectrical,
              "Resistor must belong to Electrical with "
              "PhysicalDomain::kElectrical");

      constexpr std::array<const char*, 2> kExtraSources = {
          "builtin.sources.step",
          "builtin.sources.pulse",
      };
      for (const char* sid : kExtraSources) {
        const auto* sd = reg.FindByTypeId(sid);
        Require(sd && sd->category == "Sources" &&
                    sd->default_domain == canvas::core::PhysicalDomain::kNone &&
                    sd->default_right_pins == 1 && sd->default_left_pins == 0,
                "Sources excitation descriptor incomplete");
      }

      struct ElecExpect {
        const char* id;
        int lp;
        int rp;
        int tp;
        int bp;
        std::size_t sig_pin_cnt;
        localroute::Id first_sig_pin;
      };
      constexpr std::array<ElecExpect, 14> kElectricalBlocks = {{
          {"builtin.physical.resistor", 1, 1, 0, 0, 0, 0},
          {"builtin.electrical.inductor", 1, 1, 0, 0, 0, 0},
          {"builtin.electrical.diode", 1, 1, 0, 0, 0, 0},
          {"builtin.electrical.current_sensor", 1, 1, 0, 1, 1, 400},
          {"builtin.electrical.capacitor", 0, 0, 1, 1, 0, 0},
          {"builtin.electrical.load_resistor", 0, 0, 1, 1, 0, 0},
          {"builtin.electrical.voltage_sensor", 0, 1, 1, 1, 1, 200},
          {"builtin.electrical.controlled_voltage_source", 1, 0, 1, 1, 1, 100},
          {"builtin.electrical.igbt_switch", 1, 0, 1, 1, 1, 100},
          {"builtin.electrical.ground", 0, 0, 1, 0, 0, 0},
          {"builtin.electrical.dc_voltage_source", 0, 0, 1, 1, 0, 0},
          {"builtin.electrical.transformer", 2, 2, 0, 0, 0, 0},
          {"builtin.electrical.three_phase_source", 0, 3, 0, 0, 0, 0},
          {"builtin.electrical.three_phase_load", 3, 0, 0, 0, 0, 0},
      }};
      for (const ElecExpect& ex : kElectricalBlocks) {
        const auto* ed = reg.FindByTypeId(ex.id);
        Require(
            ed && ed->category == "Electrical" &&
                ed->kind == canvas::core::BlockKind::kPhysicalComponent &&
                ed->default_domain ==
                    canvas::core::PhysicalDomain::kElectrical &&
                ed->default_left_pins == ex.lp &&
                ed->default_right_pins == ex.rp &&
                ed->default_top_pins == ex.tp &&
                ed->default_bottom_pins == ex.bp &&
                ed->default_physical_signal_pin_ids.size() == ex.sig_pin_cnt,
            "Electrical block descriptor metadata mismatch");
        if (ex.sig_pin_cnt > 0) {
          Require(
              ed->default_physical_signal_pin_ids.front() == ex.first_sig_pin,
              "Electrical hybrid control pin id mismatch");
        }
      }

      const auto gain_results = reg.Search("gain");
      Require(!gain_results.empty() &&
                  gain_results.front()->type_id == "builtin.math.gain",
              "Exact name search must rank Gain first");

      canvas::core::BlockRegistry custom;
      custom.RegisterBuiltinBlocks();
      canvas::core::BlockDescriptor plugin_blk;
      plugin_blk.type_id = "plugin.custom.filter";
      plugin_blk.display_name = "Biquad Filter";
      plugin_blk.category = "DSP";
      plugin_blk.description = "Custom second-order IIR filter";
      plugin_blk.supports_inline_value = false;
      custom.RegisterDescriptor(plugin_blk);
      Require(custom.FindByTypeId("plugin.custom.filter") != nullptr &&
                  custom.Search("Biquad").size() == 1,
              "Custom BlockRegistry plugin registration must succeed");
    }

    // 6) CanvasModel invariants: UniqueCopyName, BlockShouldShowName, domains.
    {
      canvas::core::CanvasModel model;
      auto& g1 = model.EnsureBlock(1, "Gain");
      g1.shape = canvas::core::BlockShape::kGainTriangle;
      g1.generated_name = true;
      g1.force_hide_name = true;
      Require(!model.BlockShouldShowName(1, false, true),
              "force_hide_name must hide non-hovered selected block name");
      Require(model.BlockShouldShowName(1, true, false),
              "hover must reveal block name even with force_hide_name");

      auto& g2 = model.EnsureBlock(2, model.UniqueCopyName("Gain"));
      Require(g2.name == "Gain1", "First Gain copy must be Gain1");
      auto& sub = model.EnsureBlock(3, "Sub");
      sub.shape = canvas::core::BlockShape::kSubsystem;
      sub.generated_name = true;
      Require(model.BlockShouldShowName(3, false, false),
              "Semantic shape must display name by default");

      auto& sig = model.EnsureSignal(10);
      sig.type = canvas::core::SignalType::kPhysical;
      sig.domain = canvas::core::PhysicalDomain::kThermal;
      Require(model.FindSignal(10)->domain ==
                  canvas::core::PhysicalDomain::kThermal,
              "Signal PhysicalDomain must persist");
    }

    // 7) One copy transaction reserves names in source order. Gaps, free
    // bases and names that are entirely digits have distinct semantics.
    {
      canvas::core::CanvasModel model;
      model.EnsureBlock(1, "Gain1");
      model.EnsureBlock(2, "Gain3");
      model.EnsureBlock(3, "Gain04");
      model.EnsureBlock(4, "3");
      model.EnsureBlock(5, "31");
      canvas::core::CopyNameBatch names(model);
      Require(names.Allocate("Gain3") == "Gain2" &&
                  names.Allocate("Gain4") == "Gain4" &&
                  names.Allocate("Gain04") == "Gain5" &&
                  names.Allocate("Gain") == "Gain" &&
                  names.Allocate("Gain") == "Gain6",
              "Copy names must prefer the exact name then the lowest free gap");
      Require(names.Allocate("3") == "32" && names.Allocate("32") == "321" &&
                  names.Allocate("") == "" && names.Allocate("") == "1",
              "Pure digits remain their own stem; empty base starts at one");
      names.Include("Gain7");
      Require(names.Allocate("Gain3") == "Gain8",
              "A fallback assigned outside the allocator stays reserved");
      model.RemoveBlock(1);
      canvas::core::CopyNameBatch next(model);
      Require(next.Allocate("Gain3") == "Gain1",
              "A new transaction must reuse names freed by a previous edit");
    }

    // 8) SpatialSceneIndex upsert/move/remove/clear + pure geometry core.
    {
      canvas::core::SpatialSceneIndex idx(128.0);
      idx.Upsert(1, {0.0, 0.0, 50.0, 50.0});
      idx.Upsert(2, {400.0, 400.0, 460.0, 460.0});
      Require(idx.Contains(1) && idx.size() == 2,
              "SpatialSceneIndex must track active IDs");
      Require(idx.Query({-10.0, -10.0, 60.0, 60.0}).size() == 1,
              "Initial spatial query must return block 1");

      idx.Upsert(1, {410.0, 410.0, 450.0, 450.0});
      Require(idx.Query({-10.0, -10.0, 60.0, 60.0}).empty(),
              "Upsert move must evict old bounds cleanly");
      Require(idx.Query({390.0, 390.0, 470.0, 470.0}).size() == 2,
              "Upsert move must index new bounds");
      Require(idx.Remove(1) && !idx.Contains(1) && idx.size() == 1,
              "Remove must erase tracked entry");
      idx.Clear();
      Require(idx.size() == 0, "Clear must empty SpatialSceneIndex");

      const auto pins = canvas::core::BuildPinsForCounts(2, 1, 0, 0);
      Require(
          pins.size() == 3 && canvas::core::IsInputPinSide(
                                  canvas::core::ClassifyPinSide(pins.front())),
          "canvas_geometry_core pin builder & classifier failed");
    }

    // 13) Dual PortRotationMode: kDefault re-orders, kPhysical stays rigid.
    {
      const auto base_pins = canvas::core::BuildPinsForCounts(2, 1, 0, 0);
      // Left pins: id=100 at y=0.25, id=101 at y=0.75. Rotate CW -> Top edge.
      const auto def_pins = canvas::core::TransformBlockPins(
          base_pins, /*clockwise=*/true, /*flip_horizontal=*/false,
          canvas::core::PortRotationMode::kDefault);
      const auto phy_pins = canvas::core::TransformBlockPins(
          base_pins, /*clockwise=*/true, /*flip_horizontal=*/false,
          canvas::core::PortRotationMode::kPhysical);
      Require(
          def_pins[0].id == 100 && std::abs(def_pins[0].x - 0.25) < 1e-6 &&
              std::abs(def_pins[1].x - 0.75) < 1e-6,
          "Default PortRotationMode must order pins L->R by ID on Top edge");
      Require(
          phy_pins[0].id == 100 && std::abs(phy_pins[0].x - 0.75) < 1e-6 &&
              std::abs(phy_pins[1].x - 0.25) < 1e-6,
          "Physical PortRotationMode must preserve rigid rotated coordinates");
    }

    // 14) DefaultSymbolEvaluator arithmetic, workspace symbols, constants &
    // errors.
    {
      canvas::core::DefaultSymbolEvaluator eval;
      const auto r1 = eval.Evaluate("2 + 3 * 4");
      Require(r1.ok && std::abs(r1.numeric_value - 14.0) < 1e-9 &&
                  r1.display_text == "14",
              "SymbolEvaluator operator precedence failed");
      const auto r2 = eval.Evaluate("(1 + 2) ^ 3");
      Require(r2.ok && std::abs(r2.numeric_value - 27.0) < 1e-9,
              "SymbolEvaluator power/parens failed");
      const auto r3 = eval.Evaluate("2 * pi");
      Require(r3.ok && std::abs(r3.numeric_value - 6.2831853) < 1e-5,
              "SymbolEvaluator pi constant failed");

      eval.SetVariable("K_p", 4.0);
      const auto r4 = eval.Evaluate("K_p * 3.5");
      Require(r4.ok && std::abs(r4.numeric_value - 14.0) < 1e-9,
              "SymbolEvaluator workspace variable lookup failed");

      const auto r_div0 = eval.Evaluate("5 / (2 - 2)");
      Require(!r_div0.ok && !r_div0.error.empty(),
              "SymbolEvaluator must reject division by zero");
      const auto r_undef = eval.Evaluate("unknown_sym + 1");
      Require(!r_undef.ok && r_undef.error.find("undef") != std::string::npos,
              "SymbolEvaluator must reject undefined symbol");
    }

    // 15) All 7 Content Preview suppression rules + ExpandTeXSymbols.
    {
      canvas::core::ThemeConfig theme;
      theme.content_preview_max_depth = 2;
      theme.content_preview_min_block_width_px = 60.0;
      theme.content_preview_min_block_height_px = 40.0;
      theme.content_preview_min_screen_px = 36.0;

      canvas::core::CanvasBlockState sub;
      sub.shape = canvas::core::BlockShape::kSubsystem;
      sub.content_preview_enabled = true;

      Require(canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0, 0,
                                                       true, theme),
              "Baseline unmasked subsystem preview must be allowed");
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0,
                                                        0, false, theme),
              "Rule 1a: Classic theme suppresses content preview");
      sub.content_preview_enabled = false;
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0,
                                                        0, true, theme),
              "Rule 1b: Opt-out suppresses content preview");
      sub.content_preview_enabled = true;
      sub.shape = canvas::core::BlockShape::kStandardRect;
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0,
                                                        0, true, theme),
              "Rule 2: Non-subsystem shape suppresses content preview");
      sub.shape = canvas::core::BlockShape::kSubsystem;
      sub.has_custom_mask_image = true;
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0,
                                                        0, true, theme),
              "Rule 3: Custom mask image suppresses content preview");
      sub.has_custom_mask_image = false;
      sub.protected_or_unloaded_model = true;
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0,
                                                        0, true, theme),
              "Rule 4: Protected/unloaded model suppresses content preview");
      sub.protected_or_unloaded_model = false;
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 1.0,
                                                        3, true, theme),
              "Rule 5: Exceeding max nesting depth suppresses content preview");
      Require(!canvas::core::ShouldRenderContentPreview(sub, 40.0, 80.0, 1.0, 0,
                                                        true, theme),
              "Rule 6: Small world size suppresses content preview");
      Require(!canvas::core::ShouldRenderContentPreview(sub, 120.0, 80.0, 0.25,
                                                        0, true, theme),
              "Rule 7: Small screen size suppresses content preview");

      const std::string tex = canvas::core::ExpandTeXSymbols(
          "Gain \\alpha \\times \\omega \\rightarrow \\infty");
      Require(tex.find("\\alpha") == std::string::npos &&
                  tex.find("\xCE\xB1") != std::string::npos &&
                  tex.find("\xE2\x88\x9E") != std::string::npos,
              "ExpandTeXSymbols must substitute Greek and math symbols");
    }

    // 16) Versioned ModelSerializer + SchemaMigrator round-trip, clamp &
    // Viewmark dimming.
    {
      canvas::core::SerializedProject proj;
      proj.active_page_id = 0;

      canvas::core::SerializedPage root;
      root.page_id = 0;
      root.name = "Model";
      root.blocks.push_back(
          {1, {1.0, 1.0, 3.0, 3.0}, {{100, 0.0, 0.5, localroute::kLeft}}});
      root.blocks.push_back(
          {2, {200.0, 0.0, 300.0, 60.0}, {{200, 0.0, 0.5, localroute::kLeft}}});
      root.conns.push_back({10, 1, 100, 2, 200});
      localroute::Route manual_rt;
      manual_rt.status = localroute::Status::kValid;
      manual_rt.user_modified = true;
      manual_rt.points = {{3.0, 2.0}, {100.0, 2.0}, {200.0, 30.0}};
      root.routes.emplace_back(10, manual_rt);
      root.model.EnsureBlock(1, "Tiny").port_label_mode =
          canvas::core::PortLabelMode::kSignalName;
      auto& signal = root.model.EnsureSignal(10);
      signal.is_diagonal_manual = true;
      signal.extra_labels = {{"extra A", 0.23}, {"extra B", 0.71}};
      canvas::core::CanvasDanglingSignal branch;
      branch.id = 11;
      branch.attached_block_id = 1;
      branch.attached_pin_id = 100;
      branch.is_branch_anchor = true;
      branch.points = {{40.0, 20.0}, {60.0, 20.0}, {60.0, 45.0}};
      root.model.AddDanglingSignal(branch);
      auto pin_stub = branch;
      pin_stub.id = 12;
      pin_stub.is_branch_anchor = false;
      root.model.AddDanglingSignal(std::move(pin_stub));

      canvas::core::CanvasAnnotation ann;
      ann.id = 77;
      ann.kind = canvas::core::CanvasAnnotationKind::kNote;
      ann.rect = {10.0, 100.0, 160.0, 160.0};
      ann.text = "\\alpha + 1";
      ann.rich_text_html = true;
      ann.tex_enabled = true;
      ann.link_url = "https://example.org";
      ann.connectors.push_back({1, 2, 0, {250.0, 30.0}});
      root.model.annotations().push_back(std::move(ann));
      proj.pages.push_back(std::move(root));

      canvas::core::Viewmark valid_vm;
      valid_vm.id = "vm1";
      valid_vm.name = "Root";
      valid_vm.is_model = true;
      valid_vm.page_id = 0;
      proj.model_viewmarks.push_back(valid_vm);

      canvas::core::Viewmark stale_vm;
      stale_vm.id = "vm2";
      stale_vm.name = "DeletedSub";
      stale_vm.is_model = true;
      stale_vm.page_id = 999;
      proj.model_viewmarks.push_back(stale_vm);

      const QString json_path =
          tmp_dir.filePath(QStringLiteral("stage3_project.json"));
      std::string err;
      using canvas::core::ProjectSaveFailure;
      auto failure = ProjectSaveFailure::kDestination;
      Require(canvas::core::ModelSerializer::SaveToFile(json_path, proj, &err,
                                                        &failure) &&
                  failure == ProjectSaveFailure::kNone,
              "ModelSerializer::SaveToFile failed");
      auto invalid = proj;
      invalid.pages.front().blocks.front().id = 0;
      Require(!canvas::core::ModelSerializer::SaveToFile(json_path, invalid,
                                                         &err, &failure) &&
                  failure == ProjectSaveFailure::kInvalidProject,
              "a new path cannot fix an invalid model");

      canvas::core::SerializedProject loaded;
      Require(
          canvas::core::ModelSerializer::LoadFromFile(json_path, &loaded, &err),
          "ModelSerializer::LoadFromFile failed");
      Require(
          loaded.schema_version ==
                  canvas::core::SerializedProject::kCurrentSchemaVersion &&
              loaded.pages.size() == 1 &&
              loaded.pages[0].blocks[0].rect.r -
                      loaded.pages[0].blocks[0].rect.l >=
                  5.0 &&
              loaded.pages[0].routes[0].second.user_modified &&
              loaded.pages[0].model.annotations().size() == 1 &&
              loaded.pages[0].model.annotations()[0].connectors.size() == 1 &&
              loaded.model_viewmarks.size() == 2 &&
              !loaded.model_viewmarks[0].dimmed &&
              loaded.model_viewmarks[1].dimmed,
          "ModelSerializer round-trip, 5x5 clamp or Viewmark dimming failed");
      const auto& reopened_model = loaded.pages.front().model;
      Require(
          reopened_model.FindSignal(10) &&
              reopened_model.FindSignal(10)->extra_labels ==
                  proj.pages.front().model.FindSignal(10)->extra_labels,
          "ModelSerializer must preserve extra label text, position and order");
      const auto& stubs = reopened_model.dangling_signals();
      Require(stubs.size() == 2 && stubs[0].is_branch_anchor &&
                  stubs[0].attached_block_id == branch.attached_block_id &&
                  stubs[0].attached_pin_id == branch.attached_pin_id &&
                  stubs[0].points.size() == branch.points.size() &&
                  stubs[0].points.front().x == branch.points.front().x &&
                  stubs[0].points.back().y == branch.points.back().y &&
                  !stubs[1].is_branch_anchor,
              "ModelSerializer must distinguish branch and pin dangling wires");
      CheckProjectSchema(json_path);

      canvas::core::SerializedProject bad;
      Require(!canvas::core::ModelSerializer::DeserializeFromBytes("{broken",
                                                                   &bad, &err),
              "ModelSerializer must reject corrupt JSON");
    }

    // 17) Stage 4: 14-state PortValueState, 13-slot SampleTimePalette presets,
    //     refresh interval config & multi-domain serializer fields.
    {
      using PVS = canvas::core::PortValueState;
      const std::array<PVS, 14> all_states = {{
          PVS::kNoData,
          PVS::kGround,
          PVS::kAction,
          PVS::kFunctionCall,
          PVS::kNotADataSignal,
          PVS::kMatrix,
          PVS::kEllipsis,
          PVS::kClickToAddSignals,
          PVS::kEmpty,
          PVS::kInaccessible,
          PVS::kNotUsed,
          PVS::kRemoved,
          PVS::kOptimized,
          PVS::kUnavailable,
      }};
      for (PVS st : all_states) {
        const std::string txt =
            canvas::core::PortValueStateDisplayText(st, "[3x3]");
        if (st == PVS::kEmpty) {
          Require(txt.empty(), "kEmpty PortValueState must format as empty");
        } else {
          Require(!txt.empty(),
                  "Non-empty PortValueState must return label text");
        }
      }
      Require(canvas::core::PortValueStateDisplayText(PVS::kAction, "") ==
                      "action" &&
                  canvas::core::PortValueStateDisplayText(
                      PVS::kClickToAddSignals, "") == "click to add signals" &&
                  canvas::core::PortValueStateIsMuted(PVS::kInaccessible) &&
                  canvas::core::PortValueStateIsMuted(PVS::kOptimized) &&
                  !canvas::core::PortValueStateIsMuted(PVS::kAction),
              "14-state PortValueStateDisplayText / IsMuted mismatch");

      const auto classic =
          canvas::core::SampleTimePalette::ForPreset("classic");
      const auto cb =
          canvas::core::SampleTimePalette::ForPreset("color_blind_accessible");
      Require(classic.discrete_1 != cb.discrete_1 &&
                  classic.discrete_2 != cb.discrete_2 &&
                  classic.triggered != cb.triggered,
              "Color-blind accessible preset must override sample time slots");
      const std::array<const char*, 13> codes = {{
          "Cont",
          "FiM",
          "D1",
          "D2",
          "D3",
          "D4",
          "D5",
          "A1",
          "IE",
          "Inf",
          "M1",
          "U1",
          "Trig",
      }};
      for (const char* code : codes) {
        Require(canvas::core::ResolveSampleTimeColor(code, cb) != 0,
                "ResolveSampleTimeColor must resolve all 13 canonical slots");
      }

      QTemporaryDir cfg_dir;
      Require(cfg_dir.isValid(), "Stage 4 ConfigService dir failed");
      canvas::core::ConfigService svc;
      canvas::core::InteractionConfig ic;
      ic.port_value_refresh_interval_ms = 750;
      ic.minimap_mode = canvas::core::MinimapMode::kAlways;
      ic.minimap_wire_limit = 1234;
      ic.auto_layout_max_undo_snapshots = 5;
      ic.auto_layout.base_col_gap = 72.0;
      ic.auto_layout.row_gap = 40.0;
      ic.auto_layout.max_crossing_sweeps = 8;
      ic.auto_layout.pull_sources_right = false;
      ic.auto_layout.align_sinks_right = true;
      ic.auto_layout.corridor_end_clearance = 18.0;
      ic.auto_layout.global_net_fanout_threshold = 24;
      ic.auto_layout.enable_shared_net_dummies = false;
      ic.auto_layout.enable_layered_channel_routing = false;
      ic.auto_layout.target_component_aspect_ratio = 2.25;
      svc.SetInteraction(ic);
      const QString ic_path =
          cfg_dir.filePath(QStringLiteral("InteractionConfig.json"));
      Require(svc.SaveInteractionFile(ic_path),
              "SaveInteractionFile for Stage 4 failed");
      canvas::core::ConfigService svc2;
      Require(
          svc2.LoadFromDirectory(cfg_dir.path()) &&
              svc2.interaction().minimap_mode ==
                  canvas::core::MinimapMode::kAlways &&
              svc2.interaction().minimap_wire_limit == 1234 &&
              svc2.interaction().port_value_refresh_interval_ms == 750 &&
              svc2.interaction().auto_layout_max_undo_snapshots == 5 &&
              svc2.interaction().auto_layout.base_col_gap == 72.0 &&
              svc2.interaction().auto_layout.row_gap == 40.0 &&
              svc2.interaction().auto_layout.max_crossing_sweeps == 8 &&
              !svc2.interaction().auto_layout.pull_sources_right &&
              svc2.interaction().auto_layout.align_sinks_right &&
              svc2.interaction().auto_layout.corridor_end_clearance == 18.0 &&
              svc2.interaction().auto_layout.global_net_fanout_threshold ==
                  24 &&
              !svc2.interaction().auto_layout.enable_shared_net_dummies &&
              !svc2.interaction().auto_layout.enable_layered_channel_routing &&
              std::abs(
                  svc2.interaction().auto_layout.target_component_aspect_ratio -
                  2.25) < 1e-6,
          "minimap_mode, minimap_wire_limit, port_value_refresh_interval_ms "
          "and auto_layout must round-trip through JSON");

      // Invalid negative auto_layout values, base_col_gap > default
      // max_col_gap, and minimap_height_px < 60.0 must be safely
      // clamped/rejected.
      {
        QFile bad(ic_path);
        Require(bad.open(QIODevice::WriteOnly),
                "Open bad InteractionConfig failed");
        bad.write(
            "{\"minimap_height_px\":35.0,"
            "\"auto_layout\":{\"base_col_gap\":420.0,\"row_gap\":-10.0,"
            "\"max_crossing_sweeps\":0,\"max_total_nodes_budget\":10}}");
        bad.close();
        canvas::core::ConfigService svc_bad;
        Require(
            svc_bad.LoadFromDirectory(cfg_dir.path()) &&
                svc_bad.interaction().minimap_height_px >= 60.0 &&
                svc_bad.interaction().auto_layout.base_col_gap >= 420.0 &&
                svc_bad.interaction().auto_layout.max_col_gap >=
                    svc_bad.interaction().auto_layout.base_col_gap &&
                svc_bad.interaction().auto_layout.row_gap >= 4.0 &&
                svc_bad.interaction().auto_layout.max_crossing_sweeps >= 1 &&
                svc_bad.interaction().auto_layout.max_total_nodes_budget >= 64,
            "Invalid auto_layout and minimap config values must clamp cleanly");
      }

      canvas::core::SerializedProject s4_proj;
      canvas::core::SerializedPage pg;
      pg.page_id = 0;
      localroute::Block pb{1,
                           {0.0, 0.0, 80.0, 50.0},
                           {
                               {100, 0.0, 0.5, localroute::kLeft},
                               {200, 1.0, 0.5, localroute::kRight},
                           }};
      pg.blocks.push_back(pb);
      auto& pvis = pg.model.EnsureBlock(1, "MultiDom");
      pvis.domain = canvas::core::PhysicalDomain::kElectrical;
      pvis.secondary_domain = canvas::core::PhysicalDomain::kMechanical;
      pvis.physical_signal_pins[200] = true;
      pg.conns.push_back({10, 1, 200, 1, 100});
      auto& svis = pg.model.EnsureSignal(10);
      svis.selected_bus_leaves = {"pos", "vel"};
      svis.show_only_selected_leaves = true;
      s4_proj.pages.push_back(std::move(pg));

      const QByteArray bytes =
          canvas::core::ModelSerializer::SerializeToBytes(s4_proj);
      canvas::core::SerializedProject s4_loaded;
      std::string err;
      Require(canvas::core::ModelSerializer::DeserializeFromBytes(
                  bytes, &s4_loaded, &err) &&
                  s4_loaded.pages.size() == 1,
              "Stage 4 ModelSerializer deserialize failed");
      const auto* l_blk = s4_loaded.pages[0].model.FindBlock(1);
      const auto* l_sig = s4_loaded.pages[0].model.FindSignal(10);
      Require(l_blk &&
                  l_blk->secondary_domain ==
                      canvas::core::PhysicalDomain::kMechanical &&
                  l_blk->physical_signal_pins.at(200) && l_sig &&
                  l_sig->show_only_selected_leaves &&
                  l_sig->selected_bus_leaves.count("vel") == 1,
              "Stage 4 ModelSerializer fields failed round-trip");
    }

    // 16) Phase S0: Electrical / Power Grid catalog, Busbar model & JSON
    // round-trip.
    {
      const auto& reg = canvas::core::BlockRegistry::Default();
      struct PowerGridExpect {
        const char* type_id;
        canvas::core::BlockKind kind;
        canvas::core::BlockShape shape;
        double w;
        double h;
        int lp;
        int rp;
        int tp;
        int bp;
      };
      constexpr std::array<PowerGridExpect, 7> kPowerGrid = {{
          {"builtin.power.busbar", canvas::core::BlockKind::kBusbar,
           canvas::core::BlockShape::kBusbar, 120.0, 6.0, 0, 0, 0, 0},
          {"builtin.power.sync_generator",
           canvas::core::BlockKind::kPhysicalComponent,
           canvas::core::BlockShape::kSumCircle, 40.0, 40.0, 0, 1, 0, 0},
          {"builtin.power.load", canvas::core::BlockKind::kPhysicalComponent,
           canvas::core::BlockShape::kStandardRect, 32.0, 36.0, 0, 0, 1, 0},
          {"builtin.power.transmission_line",
           canvas::core::BlockKind::kPhysicalComponent,
           canvas::core::BlockShape::kStandardRect, 56.0, 14.0, 1, 1, 0, 0},
          {"builtin.power.two_winding_xfmr",
           canvas::core::BlockKind::kPhysicalComponent,
           canvas::core::BlockShape::kStandardRect, 44.0, 44.0, 1, 1, 0, 0},
          {"builtin.power.circuit_breaker",
           canvas::core::BlockKind::kPhysicalComponent,
           canvas::core::BlockShape::kStandardRect, 28.0, 28.0, 1, 1, 0, 0},
          {"builtin.power.three_phase_fault",
           canvas::core::BlockKind::kPhysicalComponent,
           canvas::core::BlockShape::kStandardRect, 48.0, 36.0, 0, 0, 3, 0},
      }};
      for (const PowerGridExpect& ex : kPowerGrid) {
        const auto* d = reg.FindByTypeId(ex.type_id);
        Require(d && d->category == "Electrical / Power Grid" &&
                    d->default_domain ==
                        canvas::core::PhysicalDomain::kElectrical &&
                    d->kind == ex.kind && d->shape == ex.shape &&
                    std::abs(d->default_width - ex.w) < 1e-6 &&
                    std::abs(d->default_height - ex.h) < 1e-6 &&
                    d->default_left_pins == ex.lp &&
                    d->default_right_pins == ex.rp &&
                    d->default_top_pins == ex.tp &&
                    d->default_bottom_pins == ex.bp,
                "Power Grid block descriptor metadata mismatch");
      }

      canvas::core::SerializedProject s0_proj;
      canvas::core::SerializedPage pg;
      pg.page_id = 0;
      pg.blocks.push_back({1, {0.0, 0.0, 120.0, 6.0}, {}});
      auto& bus_vis = pg.model.EnsureBlock(1, "Bus7");
      bus_vis.type_id = "builtin.power.busbar";
      bus_vis.kind = canvas::core::BlockKind::kBusbar;
      bus_vis.shape = canvas::core::BlockShape::kBusbar;
      bus_vis.domain = canvas::core::PhysicalDomain::kElectrical;
      bus_vis.voltage_level_kv = 220.0;
      bus_vis.substation_group_id = 42;
      bus_vis.busbar_auto_resize = false;
      s0_proj.pages.push_back(std::move(pg));

      const QByteArray bytes =
          canvas::core::ModelSerializer::SerializeToBytes(s0_proj);
      canvas::core::SerializedProject s0_loaded;
      std::string err;
      Require(canvas::core::ModelSerializer::DeserializeFromBytes(
                  bytes, &s0_loaded, &err) &&
                  s0_loaded.pages.size() == 1,
              "Phase S0 ModelSerializer deserialize failed");
      const auto* l_bus = s0_loaded.pages[0].model.FindBlock(1);
      Require(l_bus && l_bus->kind == canvas::core::BlockKind::kBusbar &&
                  l_bus->shape == canvas::core::BlockShape::kBusbar &&
                  std::abs(l_bus->voltage_level_kv - 220.0) < 1e-6 &&
                  l_bus->substation_group_id == 42 &&
                  !l_bus->busbar_auto_resize,
              "Phase S0 busbar fields failed JSON round-trip");
      const auto& lb_rect = s0_loaded.pages[0].blocks[0].rect;
      Require(std::abs((lb_rect.r - lb_rect.l) - 120.0) < 1e-6 &&
                  std::abs((lb_rect.b - lb_rect.t) - 6.0) < 1e-6,
              "Deserialized busbar rect must stay 120x6");

      // Adversarial/invalid Phase S0 JSON values must clamp/fallback safely.
      const QByteArray invalid_s0_json =
          "{\"schema_version\":1,\"pages\":[{\"page_id\":0,\"name\":\"M\","
          "\"blocks\":[{\"id\":11,\"rect\":{\"l\":0,\"t\":0,\"r\":120,\"b\":6},"
          "\"pins\":[],\"visual\":{\"name\":\"BadBus\",\"kind\":15,\"shape\":"
          "11,"
          "\"voltage_level_kv\":-110.0,\"substation_group_id\":"
          "9007199254740992.0}}],"
          "\"conns\":[],\"routes\":[],\"annotations\":[],\"dangling_signals\":["
          "]}]}";
      canvas::core::SerializedProject invalid_loaded;
      Require(canvas::core::ModelSerializer::DeserializeFromBytes(
                  invalid_s0_json, &invalid_loaded, &err),
              "Invalid Phase S0 numeric bounds JSON must still load");
      const auto* l_bad = invalid_loaded.pages[0].model.FindBlock(11);
      Require(l_bad && l_bad->voltage_level_kv == 0.0 &&
                  l_bad->substation_group_id == 0,
              "Negative kV and out-of-range substation_group_id must fallback "
              "to 0");

      // Legacy JSON without Phase S0 keys must load with safe defaults.
      const QByteArray legacy_json =
          "{\"schema_version\":1,\"pages\":[{\"page_id\":0,\"name\":\"M\","
          "\"blocks\":[{\"id\":9,\"rect\":{\"l\":0,\"t\":0,\"r\":60,\"b\":40},"
          "\"pins\":[],\"visual\":{\"name\":\"Legacy\",\"kind\":0,\"shape\":0}}"
          "],"
          "\"conns\":[],\"routes\":[],\"annotations\":[],\"dangling_signals\":["
          "]}]}";
      canvas::core::SerializedProject legacy_loaded;
      Require(canvas::core::ModelSerializer::DeserializeFromBytes(
                  legacy_json, &legacy_loaded, &err),
              "Legacy JSON missing Phase S0 fields must still load");
      const auto* l_leg = legacy_loaded.pages[0].model.FindBlock(9);
      Require(l_leg && l_leg->voltage_level_kv == 0.0 &&
                  l_leg->substation_group_id == 0 && l_leg->busbar_auto_resize,
              "Legacy JSON must default-initialize Phase S0 fields");

      QTemporaryDir s0_cfg_dir;
      Require(s0_cfg_dir.isValid(), "Phase S0 ConfigService dir failed");
      canvas::core::ConfigService s0_svc;
      canvas::core::InteractionConfig s0_ic;
      s0_ic.auto_layout.enable_busbar_sld_layout = false;
      s0_ic.auto_layout.sld_exact_grid_max_buses = 64;
      s0_ic.auto_layout.sld_busbar_end_margin = 20.0;
      s0_ic.auto_layout.sld_busbar_pin_spacing = 28.0;
      s0_svc.SetInteraction(s0_ic);
      const QString s0_ic_path =
          s0_cfg_dir.filePath(QStringLiteral("InteractionConfig.json"));
      Require(s0_svc.SaveInteractionFile(s0_ic_path),
              "SaveInteractionFile for Phase S0 failed");
      canvas::core::ConfigService s0_svc2;
      Require(
          s0_svc2.LoadFromDirectory(s0_cfg_dir.path()) &&
              !s0_svc2.interaction().auto_layout.enable_busbar_sld_layout &&
              s0_svc2.interaction().auto_layout.sld_exact_grid_max_buses ==
                  64 &&
              std::abs(s0_svc2.interaction().auto_layout.sld_busbar_end_margin -
                       20.0) < 1e-6 &&
              std::abs(
                  s0_svc2.interaction().auto_layout.sld_busbar_pin_spacing -
                  28.0) < 1e-6,
          "Phase S0 LayoutConfig fields must round-trip through JSON");
    }

    // 10) UI Batch 2 core model & serializer invariants.
    {
      canvas::core::CanvasModel b2_model;
      Require(!b2_model.show_signal_dimensions() &&
                  b2_model.hide_automatic_block_names(),
              "Batch 2 CanvasModel defaults must be dimensions off and hide "
              "auto names on");
      auto& auto_blk = b2_model.EnsureBlock(1, "Gain");
      auto_blk.generated_name = true;
      Require(!b2_model.BlockShouldShowName(1, false, false),
              "Generated block name must stay hidden when "
              "hide_automatic_block_names=true");
      b2_model.set_hide_automatic_block_names(false);
      Require(b2_model.BlockShouldShowName(1, false, false),
              "Generated block name must display when "
              "hide_automatic_block_names=false");
      auto_blk.force_hide_name = true;
      Require(!b2_model.BlockShouldShowName(1, false, true),
              "force_hide_name must still hide selected name even when "
              "hide_automatic_block_names=false");
      Require(b2_model.BlockShouldShowName(1, true, false),
              "Hover must still override force_hide_name when "
              "hide_automatic_block_names=false");

      canvas::core::SerializedProject b2_proj;
      canvas::core::SerializedPage pg;
      pg.page_id = 0;
      pg.name = "Model";
      pg.model.set_show_signal_dimensions(true);
      pg.model.set_hide_automatic_block_names(false);
      pg.blocks.push_back(localroute::Block{
          1, {0, 0, 60, 40}, canvas::core::BuildPinsForCounts(1, 1, 0, 0)});
      pg.blocks.push_back(localroute::Block{
          2, {120, 0, 180, 40}, canvas::core::BuildPinsForCounts(1, 1, 0, 0)});
      pg.conns.push_back(localroute::Conn{10, 1, 200, 2, 100});
      pg.model.EnsureSignal(10).signal_dimension = 3;
      b2_proj.pages.push_back(std::move(pg));

      const QByteArray bytes =
          canvas::core::ModelSerializer::SerializeToBytes(b2_proj);
      canvas::core::SerializedProject b2_loaded;
      std::string b2_err;
      Require(canvas::core::ModelSerializer::DeserializeFromBytes(
                  bytes, &b2_loaded, &b2_err) &&
                  b2_loaded.pages.size() == 1,
              "Batch 2 project JSON round-trip must succeed");
      const auto& loaded_m = b2_loaded.pages[0].model;
      Require(loaded_m.show_signal_dimensions() &&
                  !loaded_m.hide_automatic_block_names() &&
                  loaded_m.FindSignal(10) &&
                  loaded_m.FindSignal(10)->signal_dimension == 3,
              "Batch 2 model overlay flags and signal_dimension must "
              "round-trip cleanly");

      const QByteArray old_json =
          "{\"schema_version\":1,\"pages\":[{\"page_id\":0,\"name\":\"M\","
          "\"blocks\":[{\"id\":1,\"rect\":{\"l\":0,\"t\":0,\"r\":60,\"b\":40},"
          "\"pins\":[]},"
          "{\"id\":2,\"rect\":{\"l\":120,\"t\":0,\"r\":180,\"b\":40},\"pins\":["
          "]}],"
          "\"conns\":[{\"id\":10,\"src\":1,\"sp\":200,\"dst\":2,\"dp\":100,"
          "\"visual\":{\"name\":\"s\"}}],"
          "\"routes\":[],\"annotations\":[],\"dangling_signals\":[]}]}";
      canvas::core::SerializedProject old_loaded;
      Require(
          canvas::core::ModelSerializer::DeserializeFromBytes(
              old_json, &old_loaded, &b2_err) &&
              !old_loaded.pages[0].model.show_signal_dimensions() &&
              old_loaded.pages[0].model.hide_automatic_block_names() &&
              old_loaded.pages[0].model.FindSignal(10) &&
              old_loaded.pages[0].model.FindSignal(10)->signal_dimension == 1,
          "Legacy JSON without Batch 2 keys must load with safe defaults");

      const QByteArray bad_dim_json =
          "{\"schema_version\":1,\"pages\":[{\"page_id\":0,\"name\":\"M\","
          "\"blocks\":[{\"id\":1,\"rect\":{\"l\":0,\"t\":0,\"r\":60,\"b\":40},"
          "\"pins\":[]},"
          "{\"id\":2,\"rect\":{\"l\":120,\"t\":0,\"r\":180,\"b\":40},\"pins\":["
          "]}],"
          "\"conns\":[{\"id\":10,\"src\":1,\"sp\":200,\"dst\":2,\"dp\":100,"
          "\"visual\":{\"signal_dimension\":0}},"
          "{\"id\":11,\"src\":1,\"sp\":200,\"dst\":2,\"dp\":101,\"visual\":{"
          "\"signal_dimension\":-3}}],"
          "\"routes\":[],\"annotations\":[],\"dangling_signals\":[]}]}";
      canvas::core::SerializedProject bad_dim_loaded;
      Require(
          canvas::core::ModelSerializer::DeserializeFromBytes(
              bad_dim_json, &bad_dim_loaded, &b2_err) &&
              bad_dim_loaded.pages[0].model.FindSignal(10) &&
              bad_dim_loaded.pages[0].model.FindSignal(10)->signal_dimension ==
                  1 &&
              bad_dim_loaded.pages[0].model.FindSignal(11) &&
              bad_dim_loaded.pages[0].model.FindSignal(11)->signal_dimension ==
                  1,
          "Non-positive signal_dimension (0 or -3) in JSON must clamp to 1");
    }

    // Batch 4: destination/pin stub & corridor_end_clearance defaults & JSON
    // round-trip.
    {
      const canvas::core::InteractionConfig defaults;
      Require(
          std::abs(defaults.minimum_destination_stub_world_px - 16.0) < 1e-9 &&
              std::abs(defaults.preferred_pin_stub_world_px - 20.0) < 1e-9 &&
              std::abs(defaults.auto_layout.corridor_end_clearance - 16.0) <
                  1e-9,
          "Batch 4: InteractionConfig stub and corridor defaults must be "
          "16/20/16");

      QTemporaryDir cfg_dir;
      Require(cfg_dir.isValid(), "Batch 4 ConfigService dir failed");
      canvas::core::ConfigService svc;
      const QString ic_path =
          cfg_dir.filePath(QStringLiteral("InteractionConfig.json"));
      Require(svc.SaveInteractionFile(ic_path),
              "Batch 4 SaveInteractionFile failed");
      canvas::core::ConfigService svc2;
      Require(
          svc2.LoadFromDirectory(cfg_dir.path()) &&
              std::abs(svc2.interaction().minimum_destination_stub_world_px -
                       16.0) < 1e-9 &&
              std::abs(svc2.interaction().preferred_pin_stub_world_px - 20.0) <
                  1e-9 &&
              std::abs(svc2.interaction().auto_layout.corridor_end_clearance -
                       16.0) < 1e-9,
          "Batch 4: stub and corridor defaults must round-trip cleanly");

      auto write_settings = [&](const QByteArray& json) {
        QSaveFile file(ic_path);
        Require(file.open(QIODevice::WriteOnly) &&
                    file.write(json) == json.size() && file.commit(),
                "Cannot write interaction settings");
      };
      write_settings(R"({"action_bar_expand_delay_ms":750,
                          "action_bar_exit_grace_ms":660,
                          "preferred_pin_stub_world_px":10000,
                          "minimum_destination_stub_world_px":0})");
      Require(svc.LoadInteractionFile(ic_path) &&
                  svc.SaveInteractionFile(ic_path) &&
                  svc2.LoadInteractionFile(ic_path) &&
                  svc2.interaction().action_bar_expand_delay_ms == 750 &&
                  svc2.interaction().action_bar_exit_grace_ms == 660 &&
                  svc2.interaction().preferred_pin_stub_world_px == 10000 &&
                  svc2.interaction().minimum_destination_stub_world_px == 0,
              "Non-default action timing and stub bounds must round-trip");
      for (const char* bad_json :
           {R"({"preferred_pin_stub_world_px":10001})",
            R"({"minimum_destination_stub_world_px":-1})",
            R"({"action_bar_expand_delay_ms":2.5})",
            R"({"action_bar_exit_grace_ms":-1})"}) {
        write_settings(bad_json);
        Require(!svc2.LoadInteractionFile(ic_path) &&
                    svc2.interaction().action_bar_expand_delay_ms == 750 &&
                    svc2.interaction().preferred_pin_stub_world_px == 10000,
                "Invalid config must leave previous values intact");
      }
    }

    // Phase-0 P0 regression checks (P0-06 / P0-07 / P0-08).
    {
      // P0-06: SymbolEvaluator must reject deeply nested expressions cleanly.
      canvas::core::DefaultSymbolEvaluator eval;
      const std::string deep_parens =
          std::string(500, '(') + "1" + std::string(500, ')');
      const auto res_parens = eval.Evaluate(deep_parens);
      Require(
          !res_parens.ok && !res_parens.error.empty(),
          "P0-06: deep nested parentheses must fail without stack overflow");

      const std::string deep_unary = std::string(500, '-') + "1";
      const auto res_unary = eval.Evaluate(deep_unary);
      Require(!res_unary.ok && !res_unary.error.empty(),
              "P0-06: deep unary operators must fail without stack overflow");

      const auto res_ok = eval.Evaluate("(2 + 3) * 4");
      Require(res_ok.ok && std::abs(res_ok.numeric_value - 20.0) < 1e-9,
              "P0-06: normal expression evaluation must still succeed");

      // P0-07: ModelSerializer must reject negative/overflow IDs and clamp bad
      // enums.
      canvas::core::SerializedProject tmp_proj;
      std::string err;
      const QByteArray neg_page_json =
          "{\"schema_version\":1,\"active_page_id\":-1,\"pages\":[]}";
      Require(!canvas::core::ModelSerializer::DeserializeFromBytes(
                  neg_page_json, &tmp_proj, &err),
              "P0-07: negative active_page_id must be rejected");

      const QByteArray neg_blk_json =
          "{\"schema_version\":1,\"pages\":[{\"page_id\":0,\"name\":\"M\","
          "\"blocks\":[{\"id\":-5,\"rect\":{\"l\":0,\"t\":0,\"r\":60,\"b\":40},"
          "\"pins\":[]}],"
          "\"conns\":[],\"routes\":[],\"annotations\":[],\"dangling_signals\":["
          "]}]}";
      Require(!canvas::core::ModelSerializer::DeserializeFromBytes(
                  neg_blk_json, &tmp_proj, &err),
              "P0-07: negative block id must be rejected");

      const QByteArray overflow_conn_json =
          "{\"schema_version\":1,\"pages\":[{\"page_id\":0,\"name\":\"M\","
          "\"blocks\":[{\"id\":1,\"rect\":{\"l\":0,\"t\":0,\"r\":60,\"b\":40},"
          "\"pins\":[]},"
          "{\"id\":2,\"rect\":{\"l\":120,\"t\":0,\"r\":180,\"b\":40},\"pins\":["
          "]}],"
          "\"conns\":[{\"id\":4294967296,\"src\":1,\"sp\":200,\"dst\":2,\"dp\":"
          "100}],"
          "\"routes\":[],\"annotations\":[],\"dangling_signals\":[]}]}";
      Require(!canvas::core::ModelSerializer::DeserializeFromBytes(
                  overflow_conn_json, &tmp_proj, &err),
              "P0-07: > UINT32_MAX conn id must be rejected");

      const QByteArray bad_enum_json =
          "{\"schema_version\":1,\"pages\":[{\"page_id\":0,\"name\":\"M\","
          "\"blocks\":[{\"id\":1,\"rect\":{\"l\":0,\"t\":0,\"r\":60,\"b\":40},"
          "\"pins\":[],"
          "\"visual\":{\"kind\":999,\"shape\":-5,\"domain\":999}}],"
          "\"conns\":[],\"routes\":[],\"annotations\":[],\"dangling_signals\":["
          "]}]}";
      canvas::core::SerializedProject enum_proj;
      Require(canvas::core::ModelSerializer::DeserializeFromBytes(
                  bad_enum_json, &enum_proj, &err) &&
                  enum_proj.pages.size() == 1,
              "P0-07: out-of-range block enums must fallback safely");
      const auto* enum_blk = enum_proj.pages[0].model.FindBlock(1);
      Require(enum_blk && enum_blk->kind == canvas::core::BlockKind::kGeneric &&
                  enum_blk->shape == canvas::core::BlockShape::kStandardRect &&
                  enum_blk->domain == canvas::core::PhysicalDomain::kNone,
              "P0-07: out-of-range block enums must reset to defaults");

      // P0-08: ConfigService must enforce 0.01 <= minimum_zoom <= maximum_zoom
      // <= 100.0.
      QTemporaryDir zoom_dir;
      Require(zoom_dir.isValid(), "P0-08 QTemporaryDir failed");
      const QString zoom_ic =
          zoom_dir.filePath(QStringLiteral("InteractionConfig.json"));
      {
        QFile zf(zoom_ic);
        Require(zf.open(QIODevice::WriteOnly), "P0-08 write json failed");
        zf.write("{\"minimum_zoom\": 8.0, \"maximum_zoom\": 2.0}");
      }
      canvas::core::ConfigService zoom_svc;
      Require(zoom_svc.LoadInteractionFile(zoom_ic) &&
                  std::abs(zoom_svc.interaction().minimum_zoom - 2.0) < 1e-9 &&
                  std::abs(zoom_svc.interaction().maximum_zoom - 8.0) < 1e-9,
              "P0-08: inverted zoom bounds in JSON must be swapped cleanly");

      canvas::core::InteractionConfig bad_ic;
      bad_ic.minimum_zoom = std::numeric_limits<double>::quiet_NaN();
      bad_ic.maximum_zoom = 500.0;
      zoom_svc.SetInteraction(bad_ic);
      Require(
          std::isfinite(zoom_svc.interaction().minimum_zoom) &&
              std::isfinite(zoom_svc.interaction().maximum_zoom) &&
              zoom_svc.interaction().minimum_zoom >= 0.01 &&
              zoom_svc.interaction().minimum_zoom <=
                  zoom_svc.interaction().maximum_zoom &&
              zoom_svc.interaction().maximum_zoom <= 100.0,
          "P0-08: SetInteraction must normalize NaN/out-of-range zoom bounds");
    }

    {
      using canvas::core::ModelSerializer;
      using canvas::core::SerializedProject;
      SerializedProject project;
      auto& page = project.pages.emplace_back();
      page.zoom = 8.0;
      page.blocks.push_back({1, {0, 0, 64, 48}, {}});
      page.model.EnsureBlock(1, "B").z_order = 100;
      canvas::core::CanvasAnnotation note;
      note.id = 1;
      note.z_order = 125;
      note.connectors.push_back({90, 1, 0, {12, 10}});
      page.model.annotations().push_back(note);
      auto legacy = ModelSerializer::ToJson(project);
      legacy.remove(QStringLiteral("sample_time_filter"));
      SerializedProject restored;
      std::string error;
      Require(ModelSerializer::FromJson(legacy, &restored, &error) &&
                  restored.sample_time_filter.empty() &&
                  restored.pages.front().zoom == 8.0 &&
                  restored.pages.front().model.NextZOrder() > 125,
              "legacy filter default, supported zoom and sparse z-order");
      localroute::LocalOrthogonalRouter router;
      router.AddBlock(page.blocks.front());
      auto& model = restored.pages.front().model;
      canvas::core::PageIdCounters ids;
      canvas::core::HealingPair pair;
      pair.id = 8;
      model.healing_pairs().push_back(pair);
      Require(model.RecoverPageIds(router, &ids, &error) &&
                  ids.annotation == 91 && ids.healing == 9 && ids.block == 2,
              "external pages must reserve nested annotation and healing IDs");
    }

    // Optional exact-byte checks: keep hundreds of MiB out of ordinary UI runs.
    if (qEnvironmentVariableIsSet("LOCALROUTE_TEST_LARGE_PROJECT")) {
      using canvas::core::ModelSerializer;
      using canvas::core::SerializedProject;
      SerializedProject project;
      project.pages.emplace_back();
      project.app_version.clear();
      const int overhead = ModelSerializer::SerializeToBytes(project).size();
      const auto path = tmp_dir.filePath(QStringLiteral("size_limit.json"));
      constexpr int kLimit = 64 * 1024 * 1024;
      for (int delta : {-1, 0, 1}) {
        project.app_version.assign(kLimit + delta - overhead, 'x');
        std::string error;
        Require(
            ModelSerializer::SaveToFile(path, project, &error) == (delta <= 0),
            "save limit must be inclusive");
        SerializedProject reloaded;
        Require(ModelSerializer::LoadFromFile(path, &reloaded, &error) &&
                    static_cast<int>(reloaded.app_version.size()) + overhead ==
                        kLimit + std::min(delta, 0),
                "oversize save must preserve the last readable file");
      }
    }

    // Phase 2 Track C: ModelSerializer non-finite/inverted/malformed input
    // defense.
    {
      const double qnan = std::numeric_limits<double>::quiet_NaN();
      const double pinf = std::numeric_limits<double>::infinity();

      QJsonObject bad_rect;
      bad_rect.insert(QStringLiteral("l"), 200.0);
      bad_rect.insert(QStringLiteral("t"), 150.0);
      bad_rect.insert(QStringLiteral("r"), 100.0);  // inverted l > r
      bad_rect.insert(QStringLiteral("b"), 90.0);   // inverted t > b

      QJsonObject bad_pin;
      bad_pin.insert(QStringLiteral("id"), 100);
      bad_pin.insert(QStringLiteral("x"), qnan);
      bad_pin.insert(QStringLiteral("y"), 5.5);  // out-of-range [0, 1]
      bad_pin.insert(QStringLiteral("dirs"), 1);

      QJsonObject bad_blk;
      bad_blk.insert(QStringLiteral("id"), 1);
      bad_blk.insert(QStringLiteral("rect"), bad_rect);
      bad_blk.insert(QStringLiteral("pins"), QJsonArray{bad_pin});

      QJsonObject good_pt;
      good_pt.insert(QStringLiteral("x"), 10.0);
      good_pt.insert(QStringLiteral("y"), 20.0);
      QJsonObject nan_pt;
      nan_pt.insert(QStringLiteral("x"), qnan);
      nan_pt.insert(QStringLiteral("y"), pinf);

      QJsonObject bad_route;
      bad_route.insert(QStringLiteral("id"), 1);
      bad_route.insert(QStringLiteral("status"), 0);
      bad_route.insert(QStringLiteral("points"),
                       QJsonArray{good_pt, nan_pt, QJsonValue(42)});

      QJsonObject bad_page;
      bad_page.insert(QStringLiteral("page_id"), 0);
      bad_page.insert(QStringLiteral("name"), QStringLiteral("Sanitized"));
      bad_page.insert(QStringLiteral("zoom"), qnan);
      bad_page.insert(QStringLiteral("pan_x"), pinf);
      bad_page.insert(QStringLiteral("pan_y"), -pinf);
      bad_page.insert(QStringLiteral("blocks"), QJsonArray{bad_blk});
      bad_page.insert(QStringLiteral("conns"), QJsonArray{});
      bad_page.insert(QStringLiteral("routes"), QJsonArray{bad_route});
      bad_page.insert(QStringLiteral("annotations"), QJsonArray{});

      QJsonObject root;
      root.insert(QStringLiteral("schema_version"), 1);
      root.insert(QStringLiteral("pages"), QJsonArray{bad_page});

      canvas::core::SerializedProject sanitized;
      std::string err;
      Require(canvas::core::ModelSerializer::FromJson(root, &sanitized, &err) &&
                  sanitized.pages.size() == 1,
              "Track C: FromJson must sanitize non-finite/inverted fields");
      const auto& sp = sanitized.pages[0];
      Require(std::isfinite(sp.zoom) && sp.zoom >= 0.01 && sp.zoom <= 100.0 &&
                  std::isfinite(sp.pan_x) && std::isfinite(sp.pan_y),
              "Track C: NaN/Inf page viewport must normalize to finite values");
      Require(
          sp.blocks.size() == 1 && sp.blocks[0].rect.l < sp.blocks[0].rect.r &&
              sp.blocks[0].rect.t < sp.blocks[0].rect.b &&
              sp.blocks[0].pins.size() == 1 &&
              std::isfinite(sp.blocks[0].pins[0].x) &&
              sp.blocks[0].pins[0].x >= 0.0 && sp.blocks[0].pins[0].x <= 1.0 &&
              sp.blocks[0].pins[0].y >= 0.0 && sp.blocks[0].pins[0].y <= 1.0,
          "Track C: inverted rect & bad pin coords must normalize safely");
      Require(sp.routes.size() == 1 && sp.routes[0].second.points.size() == 1 &&
                  std::isfinite(sp.routes[0].second.points[0].x) &&
                  std::isfinite(sp.routes[0].second.points[0].y),
              "Track C: non-finite/non-object route points must be dropped");

      // Duplicate pin id on same block must be rejected.
      const QByteArray dup_pin_json =
          R"({"schema_version":1,"pages":[{"page_id":0,"name":"M",)"
          R"("blocks":[{"id":1,"rect":{"l":0,"t":0,"r":60,"b":40},)"
          R"("pins":[{"id":100,"x":0,"y":0.5,"dirs":1},)"
          R"({"id":100,"x":1,"y":0.5,"dirs":2}]}],)"
          R"("conns":[],"routes":[],"annotations":[]}]})";
      canvas::core::SerializedProject rej_proj;
      err.clear();
      Require(!canvas::core::ModelSerializer::DeserializeFromBytes(
                  dup_pin_json, &rej_proj, &err) &&
                  !err.empty(),
              "Track C: duplicate pin id on block must be rejected");

      // Non-object block / route entries must be rejected.
      const QByteArray bad_entry_json =
          R"({"schema_version":1,"pages":[{"page_id":0,"name":"M",)"
          R"("blocks":[123],"conns":[],"routes":[],"annotations":[]}]})";
      err.clear();
      Require(!canvas::core::ModelSerializer::DeserializeFromBytes(
                  bad_entry_json, &rej_proj, &err) &&
                  !err.empty(),
              "Track C: non-object block entry must be rejected");
    }

    // Pin-aware default kBelow name placement avoidance.
    {
      using canvas::core::NamePlacement;
      using canvas::core::ResolveEffectiveNamePlacement;
      const std::vector<localroute::Pin> horiz_pins = {
          {100, 0.0, 0.5, localroute::kLeft},
          {200, 1.0, 0.5, localroute::kRight},
      };
      const std::vector<localroute::Pin> gnd_pins = {
          {300, 0.5, 0.0, localroute::kUp},
      };
      const std::vector<localroute::Pin> vert_pins = {
          {300, 0.5, 0.0, localroute::kUp},
          {400, 0.5, 1.0, localroute::kDown},
      };
      const std::vector<localroute::Pin> mosfet_left_gate = {
          {100, 0.0, 0.5, localroute::kLeft},
          {300, 0.5, 0.0, localroute::kUp},
          {400, 0.5, 1.0, localroute::kDown},
      };
      const std::vector<localroute::Pin> mosfet_right_gate = {
          {200, 1.0, 0.5, localroute::kRight},
          {300, 0.5, 0.0, localroute::kUp},
          {400, 0.5, 1.0, localroute::kDown},
      };
      const std::vector<localroute::Pin> sum_bottom_pins = {
          {100, 0.0, 0.5, localroute::kLeft},
          {200, 1.0, 0.5, localroute::kRight},
          {400, 0.5, 1.0, localroute::kDown},
      };
      const std::vector<localroute::Pin> four_side_pins = {
          {100, 0.0, 0.5, localroute::kLeft},
          {200, 1.0, 0.5, localroute::kRight},
          {300, 0.5, 0.0, localroute::kUp},
          {400, 0.5, 1.0, localroute::kDown},
      };
      Require(ResolveEffectiveNamePlacement(
                  NamePlacement::kBelow, horiz_pins) == NamePlacement::kBelow,
              "Horizontal block must keep kBelow");
      Require(ResolveEffectiveNamePlacement(NamePlacement::kBelow, gnd_pins) ==
                  NamePlacement::kBelow,
              "Ground block with only kUp pin must keep kBelow");
      Require(ResolveEffectiveNamePlacement(NamePlacement::kBelow, vert_pins) ==
                  NamePlacement::kRight,
              "Vertical 2-pin block must relocate default kBelow to kRight");
      Require(
          ResolveEffectiveNamePlacement(
              NamePlacement::kBelow, mosfet_left_gate) == NamePlacement::kRight,
          "Left-gate vertical switch must relocate kBelow to kRight");
      Require(
          ResolveEffectiveNamePlacement(
              NamePlacement::kBelow, mosfet_right_gate) == NamePlacement::kLeft,
          "Right-gate vertical switch must relocate kBelow to kLeft");
      Require(
          ResolveEffectiveNamePlacement(
              NamePlacement::kBelow, sum_bottom_pins) == NamePlacement::kAbove,
          "Bottom-pin block with free top must relocate kBelow to kAbove");
      Require(
          ResolveEffectiveNamePlacement(
              NamePlacement::kBelow, four_side_pins) == NamePlacement::kBelow,
          "4-sided block must fall back to kBelow");
      Require(
          ResolveEffectiveNamePlacement(NamePlacement::kLeft, vert_pins) ==
                  NamePlacement::kLeft &&
              ResolveEffectiveNamePlacement(NamePlacement::kAbove, vert_pins) ==
                  NamePlacement::kAbove,
          "Explicit non-default name placements must be preserved");

      using canvas::core::ShouldOffsetBelowLabelFromDownPin;
      const std::vector<localroute::Pin> four_side_offcenter_down = {
          {100, 0.0, 0.5, localroute::kLeft},
          {200, 1.0, 0.5, localroute::kRight},
          {300, 0.5, 0.0, localroute::kUp},
          {400, 0.15, 1.0, localroute::kDown},
      };
      Require(ShouldOffsetBelowLabelFromDownPin(NamePlacement::kBelow,
                                                four_side_pins),
              "4-sided block with centered kDown pin must offset kBelow label");
      Require(!ShouldOffsetBelowLabelFromDownPin(NamePlacement::kBelow,
                                                 four_side_offcenter_down),
              "4-sided block with off-center kDown pin must not offset label");
      Require(!ShouldOffsetBelowLabelFromDownPin(NamePlacement::kAbove,
                                                 four_side_pins),
              "Explicit kAbove placement must not trigger kBelow pin offset");
      Require(!ShouldOffsetBelowLabelFromDownPin(NamePlacement::kBelow,
                                                 horiz_pins) &&
                  !ShouldOffsetBelowLabelFromDownPin(NamePlacement::kBelow,
                                                     vert_pins),
              "Non-4-sided blocks must not trigger kBelow pin offset");
    }

    // Electrical modeling rule: direct busbar-to-busbar connection guard.
    {
      canvas::core::CanvasBlockState bus_a;
      bus_a.kind = canvas::core::BlockKind::kBusbar;
      bus_a.shape = canvas::core::BlockShape::kBusbar;
      canvas::core::CanvasBlockState bus_b;
      bus_b.shape = canvas::core::BlockShape::kBusbar;
      canvas::core::CanvasBlockState line_blk;
      line_blk.kind = canvas::core::BlockKind::kPhysicalComponent;
      Require(canvas::core::IsBusbarVisual(&bus_a) &&
                  canvas::core::IsBusbarVisual(&bus_b) &&
                  !canvas::core::IsBusbarVisual(&line_blk) &&
                  !canvas::core::IsBusbarVisual(nullptr),
              "IsBusbarVisual must detect kBusbar kind/shape");
      Require(canvas::core::IsDirectBusbarToBusbarConnection(&bus_a, &bus_b),
              "Direct busbar-to-busbar link must be flagged");
      Require(
          !canvas::core::IsDirectBusbarToBusbarConnection(&bus_a, &line_blk) &&
              !canvas::core::IsDirectBusbarToBusbarConnection(&bus_a, nullptr),
          "Busbar-to-equipment link must be permitted");
    }

    // Orientation-aware signal wire label offset (vertical vs horizontal).
    {
      canvas::core::CanvasSignalState sig;
      const std::vector<localroute::Point> hwire = {{0.0, 50.0}, {100.0, 50.0}};
      const std::vector<localroute::Point> vwire = {{50.0, 0.0}, {50.0, 100.0}};
      const auto hoff =
          canvas::core::ResolveEffectiveSignalLabelOffset(sig, hwire);
      const auto voff =
          canvas::core::ResolveEffectiveSignalLabelOffset(sig, vwire);
      Require(std::abs(hoff.first - 0.0) < 1e-9 &&
                  std::abs(hoff.second - (-10.0)) < 1e-9,
              "Horizontal wire must keep default above-line label offset");
      Require(std::abs(voff.first - 6.0) < 1e-9 &&
                  std::abs(voff.second - 4.0) < 1e-9,
              "Vertical wire must shift default label right of the line");
      sig.label_offset_custom = true;
      sig.label_dx = -14.0;
      sig.label_dy = 12.0;
      const auto coff =
          canvas::core::ResolveEffectiveSignalLabelOffset(sig, vwire);
      Require(std::abs(coff.first - (-14.0)) < 1e-9 &&
                  std::abs(coff.second - 12.0) < 1e-9,
              "Custom signal label offset must be preserved on vertical wire");
    }

    // ShortcutRegistry defaults & inline-editing guard.
    {
      canvas::core::ShortcutRegistry shortcuts;
      shortcuts.RegisterDefaults();
      Require(shortcuts.Resolve(Qt::Key_F, canvas::core::kModNone, false) ==
                  "fit_to_view",
              "ShortcutRegistry must resolve F to fit_to_view");
      Require(shortcuts.Resolve(Qt::Key_F, canvas::core::kModNone, true).empty(),
              "ShortcutRegistry must block non-escape keys during inline edit");
      Require(shortcuts.Resolve(Qt::Key_Escape, canvas::core::kModNone, true) ==
                  "cancel_or_escape",
              "ShortcutRegistry must allow Escape during inline edit");
      Require(shortcuts.Resolve(Qt::Key_Z, canvas::core::kModControl, false) ==
                  "undo",
              "ShortcutRegistry must resolve Ctrl+Z to undo");
    }

    // Legacy block-0 relocation must not attach unattached dangling
    // stubs/branches, and duplicate/colliding dangling signal IDs must be
    // rejected.
    {
      const QByteArray legacy_json = R"({
        "schema_version": 1,
        "pages": [{
          "page_id": 0,
          "name": "Model",
          "blocks": [
            {"id": 0, "rect": [0, 0, 80, 40], "pins": [{"id": 200, "x": 1.0, "y": 0.5, "dirs": 2}]}
          ],
          "dangling_signals": [
            {"id": 10, "attached_block_id": 0, "attached_pin_id": 200, "points": [[80, 20], [120, 20]]},
            {"id": 11, "attached_block_id": 0, "attached_pin_id": 0, "is_branch_anchor": true, "points": [[40, 60], [90, 60]]}
          ]
        }]
      })";
      canvas::core::SerializedProject loaded;
      std::string err;
      Require(canvas::core::ModelSerializer::DeserializeFromBytes(
                  legacy_json, &loaded, &err),
              "Legacy block-0 project with dangling stubs must deserialize");
      Require(loaded.pages.size() == 1 &&
                  loaded.pages[0].model.dangling_signals().size() == 2,
              "Legacy project must preserve both dangling signals");
      Require(
          loaded.pages[0].model.dangling_signals()[0].attached_block_id != 0,
          "Attached stub must relocate to new block ID");
      Require(
          loaded.pages[0].model.dangling_signals()[1].attached_block_id == 0,
          "Unattached branch anchor must keep attached_block_id == 0");

      const QByteArray bad_entry =
          R"({"schema_version":2,"pages":[{"page_id":0,"dangling_signals":[42]}]})";
      Require(!canvas::core::ModelSerializer::DeserializeFromBytes(
                  bad_entry, &loaded, &err),
              "Non-object dangling_signals entry must be rejected");

      canvas::core::SerializedProject dup_proj;
      dup_proj.pages.resize(1);
      dup_proj.pages[0].conns.push_back({5, 1, 200, 2, 100});
      canvas::core::CanvasDanglingSignal stub;
      stub.id = 5;
      stub.points = {{0, 0}, {20, 0}};
      dup_proj.pages[0].model.AddDanglingSignal(stub);
      const QTemporaryDir tmp;
      Require(tmp.isValid(), "temp dir for serializer id collision check");
      canvas::core::ProjectSaveFailure fail_kind =
          canvas::core::ProjectSaveFailure::kNone;
      Require(
          !canvas::core::ModelSerializer::SaveToFile(
              tmp.filePath("dup.json"), dup_proj, &err, &fail_kind) &&
              fail_kind == canvas::core::ProjectSaveFailure::kInvalidProject,
          "SaveToFile must reject conn/dangling ID collision as "
          "kInvalidProject");
    }

    std::cout << "CANVAS_CORE_TESTS_PASS" << std::endl;
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "CANVAS_CORE_TESTS_FAIL: " << e.what() << std::endl;
    return 1;
  }
}
