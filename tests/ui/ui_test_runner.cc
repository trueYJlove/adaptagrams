// Offscreen Qt UI test runner executing all UI integration test batches.
// Invokes interactions, layout/power, batches 1-2, and batch 3 sequentially.
// See docs/guide/15_testing_and_benchmarks.md

#include <algorithm>
#include <array>

#include "ui_test_common.h"

namespace {

struct UiGroup {
  const char* name;
  void (*run)(const ui_tests::UiTestContext&);
};

// No batch may depend on a previous window's settings, page, or undo stack.
void RunGroup(const UiGroup& group, const BlockTemplate& basic,
              const QString& capture_dir) {
  std::cout << "UI_GROUP " << group.name << std::endl;
  MainWindow win(0);
  win.show();
  QApplication::processEvents();
  group.run({win, win.canvas_widget(), basic, capture_dir});
}

}  // namespace

int main(int argc, char* argv[]) {
  bool hidpi_enabled = false;
  bool reverse_groups = false;
  QString selector;
  QString out_path;
  QString capture_dir;
  for (int i = 1; i < argc; ++i) {
    const QString arg = QString::fromLocal8Bit(argv[i]);
    if (arg.startsWith(QLatin1String("--group=")) ||
        arg.endsWith(QLatin1String("-only"))) {
      if (!selector.isEmpty()) {
        std::cerr << "Select only one UI test group" << std::endl;
        return 2;
      }
      selector = arg;
    } else if (arg == QLatin1String("--reverse-groups")) {
      reverse_groups = true;
    } else if (arg == QLatin1String("--hidpi=on")) {
      hidpi_enabled = true;
    } else if (arg == QLatin1String("--hidpi=off")) {
      hidpi_enabled = false;
    } else if (arg == QLatin1String("--smoke-out") && i + 1 < argc) {
      out_path = QString::fromLocal8Bit(argv[++i]);
    } else if (arg == QLatin1String("--capture-ui") && i + 1 < argc) {
      capture_dir = QString::fromLocal8Bit(argv[++i]);
    }
  }

  if (reverse_groups && !selector.isEmpty()) {
    std::cerr << "--reverse-groups needs the full UI suite" << std::endl;
    return 2;
  }
  if (hidpi_enabled) {
    QCoreApplication::setAttribute(Qt::AA_EnableHighDpiScaling);
    QCoreApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);
  }

  QCoreApplication::setAttribute(Qt::AA_DontUseNativeDialogs);
  QApplication app(argc, argv);
  if (!capture_dir.isEmpty()) {
    if (QStyle* fusion = QStyleFactory::create(QStringLiteral("Fusion"))) {
      app.setStyle(fusion);
    }
#ifdef Q_OS_WIN
    QFont ui_font(QStringLiteral("Microsoft YaHei UI"), 9);
    ui_font.setStyleStrategy(QFont::PreferAntialias);
    app.setFont(ui_font);
#endif
    QDir().mkpath(capture_dir);
  }

  try {
    if (selector == QLatin1String("--marquee-only")) {
      ui_tests::CheckMarqueeOverview();
      std::cout << "UI_MARQUEE_PASS" << std::endl;
      return 0;
    }
    if (selector == QLatin1String("--icons-only")) {
      QWidget host;
      host.show();
      QApplication::processEvents();
      const qreal scale = qEnvironmentVariable("QT_SCALE_FACTOR").toDouble();
      ui_tests::require(
          hidpi_enabled && qFuzzyCompare(host.devicePixelRatioF(), scale),
          "Icon test requires the requested QT_SCALE_FACTOR");
      ui_tests::CheckUiIcons(host);
      std::cout << "UI_ICONS_PASS scale=" << scale << std::endl;
      return 0;
    }
    const bool full = selector.isEmpty();
    if (full || selector == QLatin1String("--annotation-links-only")) {
      // The gesture fixture must not depend on another test's page or history.
      CanvasWidget canvas;
      canvas.resize(1024, 768);
      canvas.show();
      QApplication::processEvents();
      ui_tests::RunAnnotationLinkTests(canvas);
      if (!full) {
        std::cout << "UI_ANNOTATION_LINKS_PASS" << std::endl;
        return 0;
      }
    }

    BlockTemplate basic;
    basic.name = QStringLiteral("Basic");
    basic.block_name = basic.name;
    basic.width = 64.0;
    basic.height = 48.0;
    basic.left_pins = 1;
    basic.right_pins = 1;

    if (selector == QLatin1String("--windows-fidelity-only")) {
      // CTest deliberately uses offscreen, even on Windows. Do not let a
      // cross-platform pass stand in for the native release check.
#if defined(Q_OS_WIN) && defined(CANVAS_FIDELITY_RELEASE)
      ui_tests::require(
          QApplication::platformName() == QLatin1String("windows"),
          "native fidelity requires the Windows QPA plugin");
      ui_tests::require(
          QT_VERSION == QT_VERSION_CHECK(5, 12, 11) &&
              QString::fromLatin1(qVersion()) == QStringLiteral("5.12.11"),
          "native fidelity requires Qt 5.12.11 headers and runtime");
      ui_tests::RunCrossPageProjectRoundTrip(basic);
      std::cout << "WINDOWS_FIDELITY_PASS qt=" << qVersion()
                << " platform=windows build=Release fixture=synthetic"
                << std::endl;
      return 0;
#else
      std::cerr << "Native fidelity requires a Windows Release build"
                << std::endl;
      return 2;
#endif
    }

    if (selector == QLatin1String("--windows-save-recovery-only")) {
#ifdef Q_OS_WIN
      ui_tests::require(
          QApplication::platformName() == QLatin1String("windows"),
          "native save recovery requires the Windows QPA plugin");
      ui_tests::require(
          QT_VERSION == QT_VERSION_CHECK(5, 12, 11) &&
              QString::fromLatin1(qVersion()) == QStringLiteral("5.12.11"),
          "native save recovery requires Qt 5.12.11 headers and runtime");
      ui_tests::RunUiTestsSaveRecovery(basic);
      std::cout << "WINDOWS_SAVE_RECOVERY_PASS qt=" << qVersion()
                << " platform=windows" << std::endl;
      return 0;
#else
      std::cerr << "Native save recovery requires a Windows build" << std::endl;
      return 2;
#endif
    }

    if (selector == QLatin1String("--subsystem-port-move-only")) {
      ui_tests::RunSubsystemPortMoveTests(basic);
      std::cout << "UI_SUBSYSTEM_PORT_MOVE_PASS" << std::endl;
      return 0;
    }
    if (selector == QLatin1String("--quick-insert-only")) {
      ui_tests::RunQuickInsertTests(basic);
      std::cout << "UI_QUICK_INSERT_PASS" << std::endl;
      return 0;
    }

    // Temporary dialogs must not take focus from the keyboard fixture.
    if (full || selector == QLatin1String("--project-sessions-only")) {
      ui_tests::RunUiTestsProjectSessions(basic);
      ui_tests::RunCrossPageProjectRoundTrip(basic);
      if (!full) {
        std::cout << "PROJECT_SESSIONS_PASS" << std::endl;
        return 0;
      }
    }
    std::array<UiGroup, 4> groups = {{
        {"interactions", ui_tests::RunUiTestsInteractions},
        {"layout_power", ui_tests::RunUiTestsLayoutAndPower},
        {"batches12", ui_tests::RunUiTestsBatches12},
        {"batch3", ui_tests::RunUiTestsBatch3},
    }};
    if (reverse_groups) {
      std::reverse(groups.begin(), groups.end());
    }
    for (const auto& group : groups) {
      if (full ||
          selector == QStringLiteral("--group=") + QLatin1String(group.name)) {
        RunGroup(group, basic, capture_dir);
        if (!full) {
          std::cout << "UI_GROUP_PASS " << group.name << std::endl;
          return 0;
        }
      }
    }
    if (!full) {
      std::cerr << "Unknown UI group: " << selector.toStdString() << std::endl;
      return 2;
    }

    const std::string pass_msg =
        "UI_TESTS_PASS wheel_anchor=1 wheel_modes=1 space_modes=1 "
        "minimap_hold=1 space_pan=1 rotation_undo=1 "
        "edge_autoscroll=1 shift_timing=1 right_drag_clone=1 "
        "branch_gestures=1 endpoint_reattach=1 signal_healing=1 "
        "minimal_disturbance_drag=1 tunnel_hop=1 area_marquee=1 "
        "format_painter_trace=1 mask_history=1 narrow_bar_names=1 "
        "dangling_rigid_select_delete=1 "
        "clipboard_internal_wire=1 align_distribute=1 match_size=1 "
        "inline_guard=1 hierarchy_roundtrip=1 area_group=1 "
        "port_guard=1 preview_nondestructive=1 shortcuts=1 "
        "name_flip_nudge_merge=1 undo_limit=101 "
        "stage0_hover_clamp_theme_hotreload=1 stage2a_recursive_pa=1 "
        "stage2b_eval_quick_marquee_related_bus_tearoff_zoom=1 "
        "stage3_browser_portlabels_areadel_annot_viewmarks_json=1 "
        "stage4_portvalue14_timinglegend_multidomain=1 "
        "phase_a_workbench_symbols_library_inspector=1 "
        "phase_c_smooth_fit_browser_icons_overlay_layout=1 "
        "review30_regressions=1 phase_e2_hybrid_rtl=1 "
        "phase_s0_busbar_power_grid=1 phase_s1_ieee9bus_track_c=1 "
        "phase_s2_substation_32_bay=1 "
        "subsystem_signal_preservation=1 presets_minus9_10_11=1 "
        "ui_batch1_p0_p1=1 ui_batch1_review_fixes=1 ui_batch2=1 ui_batch2_review_fixes=1 ui_batch3=1 ui_batch4=1";
    std::cout << pass_msg << std::endl;
    if (!out_path.isEmpty()) {
      std::ofstream fout(out_path.toStdString());
      fout << pass_msg << '\n';
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "UI_TESTS_FAIL: " << e.what() << std::endl;
    if (!out_path.isEmpty()) {
      std::ofstream fout(out_path.toStdString());
      fout << "UI_TESTS_FAIL: " << e.what() << '\n';
    }
    return 1;
  }
}
