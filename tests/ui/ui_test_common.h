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
#include <QFont>
#include <QKeyEvent>
#include <QLabel>
#include <QLineEdit>
#include <QMimeData>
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
#include "canvas/core/theme_config.h"
#include "canvas/render/block_symbol_painter.h"
#include "canvas/render/render_passes.h"
#include "canvas_render_helpers.h"
#include "canvas_test_peer.h"
#include "library_widget.h"
#include "localroute/electrical_layout.h"
#include "localroute/spatial_grid_index.h"
#include "main_window.h"
#include "property_inspector_widget.h"
#include "ui_icons.h"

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

inline BlockTemplate MakeSubsystemTemplate(
    const BlockTemplate& basic,
    const QString& block_name = QStringLiteral("Subsystem")) {
  BlockTemplate sub = basic;
  sub.name = QStringLiteral("Subsystem");
  sub.block_name = block_name;
  sub.kind = canvas::core::BlockKind::kSubsystem;
  sub.shape = canvas::core::BlockShape::kSubsystem;
  return sub;
}

inline BlockTemplate MakeTypedTemplate(const BlockTemplate& basic,
                                       const QString& name,
                                       canvas::core::BlockKind kind,
                                       canvas::core::BlockShape shape,
                                       int left_pins = -1, int right_pins = -1,
                                       const QString& main_param = QString()) {
  BlockTemplate tmpl = basic;
  tmpl.name = name;
  tmpl.block_name = name;
  tmpl.kind = kind;
  tmpl.shape = shape;
  if (left_pins >= 0) tmpl.left_pins = left_pins;
  if (right_pins >= 0) tmpl.right_pins = right_pins;
  if (!main_param.isEmpty()) tmpl.main_parameter = main_param;
  return tmpl;
}

inline void PrepareCanvas(
    CanvasWidget& canvas,
    CanvasWidget::RouteMode mode = CanvasWidget::RouteMode::kSync,
    QSize size = QSize(1024, 768)) {
  canvas.resize(size);
  canvas.SetFitAnimationMs(0);
  canvas.LoadTopology(0);
  canvas.SetHudVisible(false);
  canvas.SetRouteMode(mode);
}

inline QPointF ViewportCenter(const CanvasWidget& canvas) {
  return QPointF(canvas.width() / 2, canvas.height() / 2);
}

inline QPointF BlockCenterPos(const CanvasWidget& canvas, localroute::Id bid) {
  const auto& r = canvas.router_view().block(bid).rect;
  return QPointF((r.l + r.r) * 0.5, (r.t + r.b) * 0.5);
}

inline QPointF PinWorldPos(const CanvasWidget& canvas, localroute::Id bid,
                           localroute::Id pid) {
  const auto& b = canvas.router_view().block(bid);
  for (const auto& p : b.pins) {
    if (p.id == pid) {
      return QPointF(b.rect.l + p.x * (b.rect.r - b.rect.l),
                     b.rect.t + p.y * (b.rect.b - b.rect.t));
    }
  }
  require(false, "pin id not found on block");
  return {};
}

inline void MouseClick(CanvasWidget* w, QPointF world_pos,
                       Qt::MouseButton button = Qt::LeftButton,
                       Qt::KeyboardModifiers mods = Qt::NoModifier) {
  CanvasTestPeer::StepSmokeMousePress(w, world_pos, button, mods);
  CanvasTestPeer::StepSmokeMouseRelease(w, world_pos, button, mods);
}

inline void MouseDrag(CanvasWidget* w, QPointF from_world, QPointF to_world,
                      Qt::MouseButton button = Qt::LeftButton,
                      Qt::KeyboardModifiers mods = Qt::NoModifier) {
  CanvasTestPeer::StepSmokeMousePress(w, from_world, button, mods);
  CanvasTestPeer::StepSmokeMouseMove(w, to_world, mods);
  CanvasTestPeer::StepSmokeMouseRelease(w, to_world, button, mods);
}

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
