// One atomic replacement attempt shared by project and configuration saves.
// Layer: L1 canvas_core private helper (Qt5::Core).
// See docs/guide/11_canvas_core.md

#pragma once

#include <QByteArray>
#include <QSaveFile>
#include <QString>
#include <string>

namespace canvas::core::internal {

inline bool WriteAtomicFile(const QString& path, const QByteArray& bytes,
                            std::string* error = nullptr) {
  QSaveFile file(path);
  file.setDirectWriteFallback(false);
  const auto fail = [&](const QString& stage) {
    if (error)
      *error =
          (stage + QStringLiteral(": ") + file.errorString()).toStdString();
    return false;
  };

  // A buffered Qt 5 write may acknowledge every byte and still commit only a
  // prefix on a short flush. Verify the temporary file before replacing
  // anything.
  if (!file.open(QIODevice::WriteOnly | QIODevice::Unbuffered))
    return fail(QStringLiteral("open"));
  const qint64 written = file.write(bytes);
  if (written != bytes.size())
    return fail(
        QStringLiteral("write: %1/%2 bytes").arg(written).arg(bytes.size()));
  if (!file.flush()) return fail(QStringLiteral("flush"));
  const qint64 actual = file.size();
  if (actual != bytes.size())
    return fail(
        QStringLiteral("size: %1/%2 bytes").arg(actual).arg(bytes.size()));
  if (!file.commit()) return fail(QStringLiteral("commit"));
  return true;
}

}  // namespace canvas::core::internal
