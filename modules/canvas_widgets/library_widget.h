// BlockTemplate descriptor, MIME serialization helpers, and LibraryWidget.
// Provides the dockable block palette for spawning blocks onto CanvasWidget.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_LIBRARY_WIDGET_H_
#define LOCALROUTE_CANVAS_WIDGETS_LIBRARY_WIDGET_H_

#include <QByteArray>
#include <QLineEdit>
#include <QString>
#include <QTreeWidget>
#include <QWidget>

#include "canvas/core/block_registry.h"
#include "canvas/core/canvas_model.h"

struct BlockTemplate {
  QString name;
  double width = 100.0;
  double height = 60.0;
  int left_pins = 1;
  int right_pins = 1;
  int top_pins = 0;
  int bottom_pins = 0;
  canvas::core::BlockShape shape = canvas::core::BlockShape::kStandardRect;
  QString block_name;
  QString main_parameter;
  canvas::core::PhysicalDomain domain = canvas::core::PhysicalDomain::kNone;
  QString type_id;
  canvas::core::BlockKind kind = canvas::core::BlockKind::kGeneric;
};

BlockTemplate MakeTemplateFromDescriptor(
    const canvas::core::BlockDescriptor& desc);

inline constexpr char kBlockTemplateMime[] = "application/x-localroute-block";

QByteArray EncodeBlockTemplate(const BlockTemplate& tmpl);
bool DecodeBlockTemplate(const QByteArray& data, BlockTemplate* out);

class LibraryWidget : public QWidget {
  Q_OBJECT

 public:
  explicit LibraryWidget(QWidget* parent = nullptr);

  QLineEdit* search_edit() const { return search_edit_; }
  QTreeWidget* tree_widget() const { return tree_; }
  int VisibleTemplateCount() const;

 signals:
  void TemplateActivated(const BlockTemplate& tmpl);

 private:
  void PopulateTemplates(const QString& filter = QString{});

  QLineEdit* search_edit_ = nullptr;
  QTreeWidget* tree_ = nullptr;
};

#endif  // LOCALROUTE_CANVAS_WIDGETS_LIBRARY_WIDGET_H_
