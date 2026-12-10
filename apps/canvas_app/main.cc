// Desktop application entry point (L4 canvas_app).
// Configures Fusion proxy style, light palette, ConfigService, and MainWindow.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <QCoreApplication>
#include <QFont>
#include <QPalette>
#include <QProxyStyle>
#include <QString>
#include <QStyleFactory>

#include "canvas/core/config_service.h"
#include "main_window.h"

namespace {

class WorkbenchProxyStyle final : public QProxyStyle {
 public:
  explicit WorkbenchProxyStyle(QStyle* base) : QProxyStyle(base) {}

  int styleHint(StyleHint hint, const QStyleOption* option = nullptr,
                const QWidget* widget = nullptr,
                QStyleHintReturn* return_data = nullptr) const override {
    if (hint == QStyle::SH_ComboBox_Popup) {
      return 0;
    }
    return QProxyStyle::styleHint(hint, option, widget, return_data);
  }
};

void ApplyModernWorkbenchTheme(QApplication* app) {
  if (!app) return;
  if (QStyle* fusion = QStyleFactory::create(QStringLiteral("Fusion"))) {
    app->setStyle(new WorkbenchProxyStyle(fusion));
  }
  QPalette pal;
  pal.setColor(QPalette::Window, QColor(241, 245, 249));
  pal.setColor(QPalette::WindowText, QColor(15, 23, 42));
  pal.setColor(QPalette::Base, QColor(255, 255, 255));
  pal.setColor(QPalette::AlternateBase, QColor(248, 250, 252));
  pal.setColor(QPalette::ToolTipBase, QColor(15, 23, 42));
  pal.setColor(QPalette::ToolTipText, QColor(248, 250, 252));
  pal.setColor(QPalette::Text, QColor(15, 23, 42));
  pal.setColor(QPalette::Button, QColor(255, 255, 255));
  pal.setColor(QPalette::ButtonText, QColor(30, 41, 59));
  pal.setColor(QPalette::Highlight, QColor(0, 114, 189));
  pal.setColor(QPalette::HighlightedText, QColor(255, 255, 255));
  pal.setColor(QPalette::Disabled, QPalette::Text, QColor(148, 163, 184));
  pal.setColor(QPalette::Disabled, QPalette::ButtonText, QColor(148, 163, 184));
  app->setPalette(pal);

#ifdef Q_OS_WIN
  QFont ui_font(QStringLiteral("Microsoft YaHei UI"), 9);
#else
  QFont ui_font = app->font();
  ui_font.setPointSize(9);
#endif
  ui_font.setStyleStrategy(QFont::PreferAntialias);
  app->setFont(ui_font);
}

}  // namespace

int main(int argc, char* argv[]) {
  bool hidpi_enabled = true;
  int initial_scale = -3;
  QString config_dir;
  for (int i = 1; i < argc; ++i) {
    const QString arg = QString::fromLocal8Bit(argv[i]);
    if (arg == QLatin1String("--hidpi=off")) {
      hidpi_enabled = false;
    } else if (arg == QLatin1String("--hidpi=on")) {
      hidpi_enabled = true;
    } else if (arg == QLatin1String("--config-dir") && i + 1 < argc) {
      config_dir = QString::fromLocal8Bit(argv[++i]);
    } else if (arg == QLatin1String("--scale") && i + 1 < argc) {
      bool ok = false;
      const int v = QString::fromLocal8Bit(argv[++i]).toInt(&ok);
      if (ok) initial_scale = v;
    }
  }

  if (hidpi_enabled) {
    QCoreApplication::setAttribute(Qt::AA_EnableHighDpiScaling);
    QCoreApplication::setAttribute(Qt::AA_UseHighDpiPixmaps);
  }

  QApplication app(argc, argv);
  ApplyModernWorkbenchTheme(&app);

  canvas::core::ConfigService config_service;
  if (config_dir.isEmpty()) {
    config_dir = canvas::core::ConfigService::ResolveDefaultConfigDir(
        QCoreApplication::applicationDirPath());
  }
  if (!config_dir.isEmpty()) {
    config_service.LoadFromDirectory(config_dir);
    config_service.EnableHotReload(true);
  }

  MainWindow win(initial_scale, &config_service);
  if (win.canvas_widget()) {
    win.canvas_widget()->SetFitAnimationMs(140);
  }
  win.show();
  return app.exec();
}
