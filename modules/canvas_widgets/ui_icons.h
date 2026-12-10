// UiIcon enum and factory declarations for crisp vector toolbar/menu icons.
// Declares MakeUiIcon() and RenderUiIconPixmap() helpers.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_MODULES_CANVAS_WIDGETS_UI_ICONS_H_
#define LOCALROUTE_MODULES_CANVAS_WIDGETS_UI_ICONS_H_

#include <QColor>
#include <QIcon>
#include <QPixmap>
#include <QSize>

namespace canvas::ui {

// Built-in multi-tone vector icons rendered on demand at any logical size/DPR.
enum class UiIcon {
  kAppLogo,

  // Main toolbar
  kOpen,
  kSave,
  kNew,
  kUndo,
  kRedo,
  kAutoRoute,
  kAutoArrange,
  kRouteAll,
  kCompile,
  kSim,
  kTiming,
  kDebug,
  kLock,
  kLockOpen,
  kFit,
  kReset100,
  kExportSvg,

  // Left canvas editor palette
  kToolPointer,
  kToolZoom,
  kToolAnnotation,
  kToolImage,
  kToolArea,
  kToolViewmark,

  // Floating action bar
  kActionEllipsis,
  kActionComment,
  kActionRoute,
  kActionNameToggle,
  kActionFormatPainter,
  kActionRelated,
  kActionBusToggle,
  kActionSubsystem,
  kActionArea,
  kActionBus,
  kActionAlign,
  kActionTraceSrc,
  kActionTraceDst,
  kActionGotoFrom,
  kActionLog,

  // Corner pills & breadcrumb
  kPillExplorer,
  kPillLibrary,
  kPillData,
  kPillPerspectives,
  kBreadcrumbModel,
};

// Returns a DPR-aware vector QIcon for workbench toolbars, menus, and overlays.
QIcon MakeUiIcon(UiIcon icon, const QColor& accent_override = QColor());

// Rasterizes a UiIcon directly into a HiDPI QPixmap (useful for tests/previews).
QPixmap RenderUiIconPixmap(UiIcon icon, const QSize& logical_size,
                           double dpr = 2.0,
                           const QColor& accent_override = QColor());

}  // namespace canvas::ui

#endif  // LOCALROUTE_MODULES_CANVAS_WIDGETS_UI_ICONS_H_
