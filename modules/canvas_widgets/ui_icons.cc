// Embedded SVG icon engine and themed QIcon/QPixmap rendering.
// Rasterizes vector UI icons with crisp DPI scaling and theme tinting.
// See docs/guide/14_canvas_widgets_and_app.md

#include "ui_icons.h"

#include <QByteArray>
#include <QFile>
#include <QHash>
#include <QIconEngine>
#include <QPainter>
#include <QRectF>
#include <QSvgRenderer>
#include <algorithm>
#include <cmath>
#include <mutex>

static void EnsureIconsResourceInit() {
  static std::once_flag once;
  std::call_once(once, []() { Q_INIT_RESOURCE(workbench_icons); });
}

namespace canvas::ui {
namespace {

struct IconSpec {
  const char* resource_path;
  QColor default_accent;
};

IconSpec ResolveSpec(UiIcon icon) {
  switch (icon) {
    case UiIcon::kAppLogo:
      return {":/icons/workflow.svg", QColor(0, 114, 189)};
    case UiIcon::kOpen:
      return {":/icons/folder-open.svg", QColor(51, 65, 85)};
    case UiIcon::kSave:
      return {":/icons/save.svg", QColor(51, 65, 85)};
    case UiIcon::kNew:
      return {":/icons/file-plus.svg", QColor(51, 65, 85)};
    case UiIcon::kUndo:
      return {":/icons/undo-2.svg", QColor(51, 65, 85)};
    case UiIcon::kRedo:
      return {":/icons/redo-2.svg", QColor(51, 65, 85)};
    case UiIcon::kAutoRoute:
      return {":/icons/waypoints.svg", QColor(0, 114, 189)};
    case UiIcon::kAutoArrange:
      return {":/icons/layout-grid.svg", QColor(0, 114, 189)};
    case UiIcon::kRouteAll:
      return {":/icons/network.svg", QColor(51, 65, 85)};
    case UiIcon::kCompile:
      return {":/icons/layers.svg", QColor(51, 65, 85)};
    case UiIcon::kSim:
      return {":/icons/play.svg", QColor(22, 163, 74)};
    case UiIcon::kTiming:
      return {":/icons/clock.svg", QColor(51, 65, 85)};
    case UiIcon::kDebug:
      return {":/icons/sliders-horizontal.svg", QColor(51, 65, 85)};
    case UiIcon::kLock:
      return {":/icons/lock.svg", QColor(217, 119, 6)};
    case UiIcon::kLockOpen:
      return {":/icons/lock-open.svg", QColor(51, 65, 85)};
    case UiIcon::kFit:
      return {":/icons/maximize.svg", QColor(51, 65, 85)};
    case UiIcon::kReset100:
      return {":/icons/scan.svg", QColor(51, 65, 85)};
    case UiIcon::kExportSvg:
      return {":/icons/download.svg", QColor(51, 65, 85)};

    case UiIcon::kToolPointer:
      return {":/icons/mouse-pointer-2.svg", QColor(51, 65, 85)};
    case UiIcon::kToolZoom:
      return {":/icons/zoom-in.svg", QColor(51, 65, 85)};
    case UiIcon::kToolAnnotation:
      return {":/icons/sticky-note.svg", QColor(51, 65, 85)};
    case UiIcon::kToolImage:
      return {":/icons/image.svg", QColor(51, 65, 85)};
    case UiIcon::kToolArea:
      return {":/icons/square-dashed.svg", QColor(51, 65, 85)};
    case UiIcon::kToolViewmark:
      return {":/icons/bookmark.svg", QColor(51, 65, 85)};

    case UiIcon::kActionEllipsis:
      return {":/icons/ellipsis.svg", QColor(71, 85, 105)};
    case UiIcon::kActionComment:
      return {":/icons/code-xml.svg", QColor(51, 65, 85)};
    case UiIcon::kActionRoute:
      return {":/icons/waypoints.svg", QColor(0, 114, 189)};
    case UiIcon::kActionNameToggle:
      return {":/icons/tag.svg", QColor(51, 65, 85)};
    case UiIcon::kActionFormatPainter:
      return {":/icons/paintbrush.svg", QColor(51, 65, 85)};
    case UiIcon::kActionRelated:
      return {":/icons/link-2.svg", QColor(51, 65, 85)};
    case UiIcon::kActionBusToggle:
      return {":/icons/git-merge.svg", QColor(51, 65, 85)};
    case UiIcon::kActionSubsystem:
      return {":/icons/boxes.svg", QColor(0, 114, 189)};
    case UiIcon::kActionArea:
      return {":/icons/square-dashed.svg", QColor(0, 114, 189)};
    case UiIcon::kActionBus:
      return {":/icons/git-fork.svg", QColor(51, 65, 85)};
    case UiIcon::kActionAlign:
      return {":/icons/align-start-vertical.svg", QColor(51, 65, 85)};
    case UiIcon::kActionTraceSrc:
      return {":/icons/arrow-left-from-line.svg", QColor(0, 114, 189)};
    case UiIcon::kActionTraceDst:
      return {":/icons/arrow-right-from-line.svg", QColor(0, 114, 189)};
    case UiIcon::kActionGotoFrom:
      return {":/icons/external-link.svg", QColor(51, 65, 85)};
    case UiIcon::kActionLog:
      return {":/icons/activity.svg", QColor(0, 114, 189)};

    case UiIcon::kPillExplorer:
      return {":/icons/folder-tree.svg", QColor(71, 85, 105)};
    case UiIcon::kPillLibrary:
      return {":/icons/layout-grid.svg", QColor(71, 85, 105)};
    case UiIcon::kPillData:
      return {":/icons/database.svg", QColor(71, 85, 105)};
    case UiIcon::kPillPerspectives:
      return {":/icons/panels-top-left.svg", QColor(71, 85, 105)};
    case UiIcon::kBreadcrumbModel:
      return {":/icons/box.svg", QColor(0, 114, 189)};
  }
  return {":/icons/box.svg", QColor(51, 65, 85)};
}

QByteArray LoadRawSvg(const char* resource_path) {
  EnsureIconsResourceInit();
  static std::mutex cache_mu;
  static QHash<QString, QByteArray> raw_cache;
  const QString key = QString::fromLatin1(resource_path);
  std::lock_guard<std::mutex> lock(cache_mu);
  auto it = raw_cache.constFind(key);
  if (it != raw_cache.constEnd()) {
    return it.value();
  }
  QFile file(key);
  QByteArray data;
  if (file.open(QIODevice::ReadOnly)) {
    data = file.readAll();
  }
  raw_cache.insert(key, data);
  return data;
}

QColor ResolveStrokeColor(const IconSpec& spec, QIcon::Mode mode,
                          QIcon::State state, const QColor& accent_override) {
  if (mode == QIcon::Disabled) {
    return QColor(148, 163, 184);
  }
  if (mode == QIcon::Selected || state == QIcon::On) {
    return QColor(0, 114, 189);
  }
  if (accent_override.isValid()) {
    return accent_override;
  }
  if (mode == QIcon::Active && spec.default_accent == QColor(51, 65, 85)) {
    return QColor(15, 23, 42);
  }
  return spec.default_accent.isValid() ? spec.default_accent
                                       : QColor(51, 65, 85);
}

QByteArray LoadTintedSvg(UiIcon icon, QIcon::Mode mode, QIcon::State state,
                         const QColor& accent_override) {
  const IconSpec spec = ResolveSpec(icon);
  QByteArray svg = LoadRawSvg(spec.resource_path);
  if (svg.isEmpty()) {
    return svg;
  }
  const QColor stroke =
      ResolveStrokeColor(spec, mode, state, accent_override);
  svg.replace("stroke=\"currentColor\"",
              QByteArray("stroke=\"") + stroke.name().toLatin1() + "\"");
  svg.replace("stroke-width=\"2\"", "stroke-width=\"1.85\"");
  return svg;
}

class UiSvgIconEngine final : public QIconEngine {
 public:
  UiSvgIconEngine(UiIcon icon, QColor accent_override)
      : icon_(icon), accent_override_(accent_override) {}

  QSize actualSize(const QSize& size, QIcon::Mode /*mode*/,
                   QIcon::State /*state*/) override {
    return size.isEmpty() ? QSize(16, 16) : size;
  }

  void paint(QPainter* painter, const QRect& rect, QIcon::Mode mode,
             QIcon::State state) override {
    if (!painter || rect.isEmpty()) return;
    const QByteArray svg = LoadTintedSvg(icon_, mode, state, accent_override_);
    if (svg.isEmpty()) return;
    QSvgRenderer renderer(svg);
    if (!renderer.isValid()) return;
    painter->save();
    painter->setRenderHint(QPainter::Antialiasing, true);
    painter->setRenderHint(QPainter::SmoothPixmapTransform, true);
    const int side = std::min(rect.width(), rect.height());
    const QRectF target(rect.x() + (rect.width() - side) * 0.5,
                        rect.y() + (rect.height() - side) * 0.5, side, side);
    renderer.render(painter, target);
    painter->restore();
  }

  QPixmap pixmap(const QSize& size, QIcon::Mode mode,
                 QIcon::State state) override {
    const QSize target = size.isEmpty() ? QSize(16, 16) : size;
    QPixmap pm(target);
    pm.fill(Qt::transparent);
    QPainter painter(&pm);
    paint(&painter, QRect(QPoint(0, 0), target), mode, state);
    return pm;
  }

  void virtual_hook(int id, void* data) override {
    if (id == QIconEngine::ScaledPixmapHook) {
      auto* arg = reinterpret_cast<QIconEngine::ScaledPixmapArgument*>(data);
      const double scale = std::max(1.0, arg->scale);
      const QSize logical =
          arg->size.isEmpty() ? QSize(16, 16) : arg->size;
      const QSize px_size(
          std::max(1, static_cast<int>(std::lround(logical.width() * scale))),
          std::max(1, static_cast<int>(std::lround(logical.height() * scale))));
      QPixmap pm(px_size);
      pm.fill(Qt::transparent);
      QPainter painter(&pm);
      paint(&painter, QRect(QPoint(0, 0), px_size), arg->mode, arg->state);
      pm.setDevicePixelRatio(scale);
      arg->pixmap = pm;
      return;
    }
    QIconEngine::virtual_hook(id, data);
  }

  QIconEngine* clone() const override {
    return new UiSvgIconEngine(icon_, accent_override_);
  }

 private:
  UiIcon icon_;
  QColor accent_override_;
};

}  // namespace

QIcon MakeUiIcon(UiIcon icon, const QColor& accent_override) {
  return QIcon(new UiSvgIconEngine(icon, accent_override));
}

QPixmap RenderUiIconPixmap(UiIcon icon, const QSize& logical_size, double dpr,
                           const QColor& accent_override) {
  const QSize target = logical_size.isEmpty() ? QSize(16, 16) : logical_size;
  const double safe_dpr = std::max(1.0, dpr);
  const QSize px_size(
      std::max(1, static_cast<int>(std::lround(target.width() * safe_dpr))),
      std::max(1, static_cast<int>(std::lround(target.height() * safe_dpr))));
  QPixmap pm(px_size);
  pm.fill(Qt::transparent);
  const QByteArray svg =
      LoadTintedSvg(icon, QIcon::Normal, QIcon::Off, accent_override);
  if (!svg.isEmpty()) {
    QSvgRenderer renderer(svg);
    if (renderer.isValid()) {
      QPainter painter(&pm);
      painter.setRenderHint(QPainter::Antialiasing, true);
      painter.setRenderHint(QPainter::SmoothPixmapTransform, true);
      const int side = std::min(px_size.width(), px_size.height());
      renderer.render(&painter,
                      QRectF((px_size.width() - side) * 0.5,
                             (px_size.height() - side) * 0.5, side, side));
    }
  }
  pm.setDevicePixelRatio(safe_dpr);
  return pm;
}

}  // namespace canvas::ui
