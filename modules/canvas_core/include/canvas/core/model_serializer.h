// Declares SerializedProject, SchemaMigrator, and ModelSerializer JSON I/O.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#ifndef LOCALROUTE_MODULES_CANVAS_CORE_MODEL_SERIALIZER_H_
#define LOCALROUTE_MODULES_CANVAS_CORE_MODEL_SERIALIZER_H_

#include <QByteArray>
#include <QJsonObject>
#include <QString>
#include <string>
#include <unordered_set>
#include <vector>

#include "canvas/core/canvas_model.h"
#include "localroute/local_route_solver.h"

namespace canvas::core {

struct SerializedPage {
  localroute::Id page_id = 0;
  std::string name = "Model";
  std::vector<localroute::Block> blocks;
  std::vector<localroute::Conn> conns;
  std::vector<std::pair<localroute::Id, localroute::Route>> routes;
  CanvasModel model;
  double zoom = 1.0;
  double pan_x = 0.0;
  double pan_y = 0.0;
};

// 读写共享 64 MiB（最终 UTF-8 JSON 字节）上限；
// v0/v1 旧工程仅在内存中升级为 v2，未知未来版本直接拒绝而不替换当前会话。
struct SerializedProject {
  // Readers that cannot round-trip a field must reject the file, not silently
  // discard the field on the next save. app_version is metadata, not a gate.
  static constexpr int kCurrentSchemaVersion = 2;
  int schema_version = kCurrentSchemaVersion;
  std::string app_version = "1.0.0";
  localroute::Id active_page_id = 0;
  std::vector<localroute::Id> navigation_stack;
  std::vector<SerializedPage> pages;
  std::vector<Viewmark> model_viewmarks;
  std::unordered_set<std::string> sample_time_filter;
};

// Upgrades older JSON project payloads in-place to kCurrentSchemaVersion
// before deserialization so persisted schematics stay backward-compatible.
class SchemaMigrator {
 public:
  static bool MigrateToLatest(QJsonObject* root, std::string* error = nullptr);
};

// A different path can help with destination errors, not invalid models.
enum class ProjectSaveFailure { kNone, kInvalidProject, kDestination };

// Round-trips multi-page SerializedProject state (blocks, routes, CanvasModel,
// and camera viewports) between memory, JSON bytes, and disk files.
class ModelSerializer {
 public:
  static QJsonObject ToJson(const SerializedProject& project);
  static bool FromJson(const QJsonObject& root, SerializedProject* out,
                       std::string* error = nullptr);

  static QByteArray SerializeToBytes(const SerializedProject& project);
  static bool DeserializeFromBytes(const QByteArray& bytes,
                                   SerializedProject* out,
                                   std::string* error = nullptr);

  // SaveToFile 走无缓冲 QSaveFile 原子写并校验短写，绝不回退为直接覆盖；
  // LoadFromFile 在临时对象内完成校验后才返回，失败时不会破坏当前活动工程。
  static bool SaveToFile(const QString& path, const SerializedProject& project,
                         std::string* error = nullptr,
                         ProjectSaveFailure* failure = nullptr);
  static bool LoadFromFile(const QString& path, SerializedProject* out,
                           std::string* error = nullptr);
};

}  // namespace canvas::core

#endif  // LOCALROUTE_MODULES_CANVAS_CORE_MODEL_SERIALIZER_H_
