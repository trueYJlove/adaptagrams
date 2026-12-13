// Declares ConfigService for loading and persisting theme and interaction JSON.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#ifndef LOCALROUTE_MODULES_CANVAS_CORE_INCLUDE_CANVAS_CORE_CONFIG_SERVICE_H_
#define LOCALROUTE_MODULES_CANVAS_CORE_INCLUDE_CANVAS_CORE_CONFIG_SERVICE_H_

#include <QByteArray>
#include <QFileSystemWatcher>
#include <QJsonValue>
#include <QObject>
#include <QSettings>
#include <QString>
#include <QTimer>
#include <cstdint>
#include <memory>

#include "canvas/core/interaction_config.h"
#include "canvas/core/theme_config.h"

namespace canvas::core {

// Shared by file parsing, service setters and direct canvas binding.
void NormalizeInteractionBounds(InteractionConfig* cfg);
void NormalizeThemeWidths(ThemeConfig* cfg);

// Centralized configuration manager for ThemeConfig and InteractionConfig with
// JSON serialization, factory fallback defaults, unified QSettings, and
// debounced directory-level hot-reload safe against Windows atomic saves.
class ConfigService : public QObject {
  Q_OBJECT

 public:
  explicit ConfigService(QObject* parent = nullptr);

  static std::unique_ptr<QSettings> CreateSettings();
  static QString ResolveDefaultConfigDir(const QString& app_dir);
  static QString FormatColorHex(std::uint32_t argb);
  static bool ParseColorHex(const QJsonValue& val, std::uint32_t* out_argb);

  bool LoadFromDirectory(const QString& config_dir);
  bool LoadThemeFile(const QString& file_path);
  bool SaveThemeFile(const QString& file_path) const;
  bool LoadInteractionFile(const QString& file_path);
  bool SaveInteractionFile(const QString& file_path) const;

  void EnableHotReload(bool enabled);
  bool hot_reload_enabled() const { return hot_reload_enabled_; }

  const ThemeConfig& theme() const { return theme_; }
  void SetTheme(const ThemeConfig& cfg);

  const InteractionConfig& interaction() const { return interaction_; }
  void SetInteraction(const InteractionConfig& cfg);

  const QString& config_dir() const { return config_dir_; }

 signals:
  void ThemeConfigChanged();
  void InteractionConfigChanged();

 private slots:
  void OnWatchedDirectoryChanged(const QString& path);
  void OnWatchedFileChanged(const QString& path);
  void OnDebounceTimeout();

 private:
  void RefreshWatchedPaths();
  bool ReloadThemeIfModified();
  bool ReloadInteractionIfModified();

  ThemeConfig theme_;
  InteractionConfig interaction_;
  QString config_dir_;
  QString theme_file_path_;
  QString interaction_file_path_;
  QByteArray last_theme_bytes_;
  QByteArray last_interaction_bytes_;
  bool hot_reload_enabled_ = false;
  QFileSystemWatcher watcher_;
  QTimer debounce_timer_;
};

}  // namespace canvas::core

#endif  // LOCALROUTE_MODULES_CANVAS_CORE_INCLUDE_CANVAS_CORE_CONFIG_SERVICE_H_
