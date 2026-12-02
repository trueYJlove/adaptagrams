#include <QApplication>
#include <QCoreApplication>
#include <QString>

#include "canvas/core/config_service.h"
#include "main_window.h"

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
