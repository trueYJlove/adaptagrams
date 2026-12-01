#include <QCoreApplication>
#include <QDir>
#include <QEventLoop>
#include <QFile>
#include <QSaveFile>
#include <QTemporaryDir>
#include <QTimer>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <string>

#include "canvas/core/config_service.h"
#include "canvas/core/interaction_config.h"
#include "canvas/core/theme_config.h"

namespace {

void Require(bool cond, const char* msg) {
  if (!cond) {
    throw std::runtime_error(msg);
  }
}

bool WaitForSignal(QTimer& timeout, QEventLoop& loop, int max_ms) {
  timeout.setSingleShot(true);
  timeout.start(max_ms);
  loop.exec();
  return !timeout.isActive() ? false : true;
}

}  // namespace

int main(int argc, char* argv[]) {
  QCoreApplication app(argc, argv);
  try {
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
      inter.preserve_alignment_enabled = false;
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
      Require(!reader.interaction().edit_key_parameter_on_add &&
                  !reader.interaction().preserve_alignment_enabled &&
                  reader.interaction().block_name_hover_delay_ms == 180 &&
                  std::abs(reader.interaction().tunnel_half_gap_px - 4.5) <
                      1e-9 &&
                  !reader.interaction().crossing_vertical_under_horizontal &&
                  std::abs(reader.interaction().minimum_block_size_px - 5.0) <
                      1e-9,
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
        QSaveFile sf(theme_path);
        Require(sf.open(QIODevice::WriteOnly), "QSaveFile theme open failed");
        sf.write(
            "{\n"
            "  \"colors\": { \"canvas_background\": \"#FFF4F6FA\", "
            "\"selection\": \"#FF224488\" },\n"
            "  \"modern_theme_enabled\": true\n"
            "}\n");
        Require(sf.commit(), "QSaveFile theme commit failed");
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
        QSaveFile sf(inter_path);
        Require(sf.open(QIODevice::WriteOnly),
                "QSaveFile interaction open failed");
        sf.write(
            "{\n"
            "  \"block_name_hover_delay_ms\": 120,\n"
            "  \"edit_key_parameter_on_add\": true\n"
            "}\n");
        Require(sf.commit(), "QSaveFile interaction commit failed");
      }
      WaitForSignal(timeout, loop, 1000);
      timeout.stop();
      Require(inter_signals >= 1 &&
                  svc.interaction().block_name_hover_delay_ms == 120 &&
                  svc.interaction().edit_key_parameter_on_add,
              "Hot-reload failed on second atomic update");
    }

    std::cout << "CANVAS_CORE_TESTS_PASS" << std::endl;
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "CANVAS_CORE_TESTS_FAIL: " << e.what() << std::endl;
    return 1;
  }
}
