// Shared UiTestContext, require() helper, and UI test batch declarations.
// Coordinates offscreen MainWindow/CanvasWidget setup across UI test TUs.
// See docs/guide/15_testing_and_benchmarks.md

#pragma once

#include <QApplication>
#include <QComboBox>
#include <QCoreApplication>
#include <QDir>
#include <QDropEvent>
#include <QElapsedTimer>
#include <QEventLoop>
#include <QFile>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMimeData>
#include <QFont>
#include <QPalette>
#include <QPixmap>
#include <QSaveFile>
#include <QStyleFactory>
#include <QTemporaryDir>
#include <QTimer>
#include <QToolBar>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "canvas/core/config_service.h"
#include "canvas/render/block_symbol_painter.h"
#include "canvas/render/render_passes.h"
#include "canvas_render_helpers.h"
#include "library_widget.h"
#include "localroute/electrical_layout.h"
#include "localroute/spatial_grid_index.h"
#include "main_window.h"
#include "property_inspector_widget.h"
#include "theme_tokens.h"
#include "ui_icons.h"
#include "canvas_test_peer.h"

namespace ui_tests {

// Preset tests intentionally replace their scratch document. Production
// confirmation must behave identically on and off screen.
class PresetTestWindow : public MainWindow {
 public:
  using MainWindow::MainWindow;

 protected:
  QMessageBox::StandardButton AskToSave(CanvasWidget*) override {
    return QMessageBox::Discard;
  }
};

struct UiTestContext {
  MainWindow& win;
  CanvasWidget* canvas;
  const BlockTemplate& basic;
  const QString& capture_dir;
};

inline void require(bool condition, const char* message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

void RunUiTestsProjectSessions(const BlockTemplate& basic);
void RunUiTestsSaveRecovery(const BlockTemplate& basic);
void RunCrossPageProjectRoundTrip(const BlockTemplate& basic);
void RunAnnotationLinkTests(CanvasWidget& canvas);
void RunQuickInsertTests(const BlockTemplate& basic);
void RunSubsystemPortMoveTests(const BlockTemplate& basic);
void CheckUiIcons(QWidget& host);
void CheckMarqueeOverview();
void RunUiTestsInteractions(const UiTestContext& ctx);
void RunUiTestsLayoutAndPower(const UiTestContext& ctx);
void RunUiTestsBatches12(const UiTestContext& ctx);
void RunUiTestsBatch3(const UiTestContext& ctx);
void RunReattachEndpointTests(const BlockTemplate& basic);

inline void WaitForRouting(CanvasWidget& canvas) {
  QElapsedTimer elapsed;
  elapsed.start();
  while (canvas.is_async_timer_active() && elapsed.elapsed() < 20000) {
    QApplication::processEvents();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  require(!canvas.is_async_timer_active(), "canvas routing must settle");
}

}  // namespace ui_tests
