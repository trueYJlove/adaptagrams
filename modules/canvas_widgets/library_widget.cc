// Block library dock widget implementation with drag-and-drop MIME encoding.
// Populates categorized block templates and handles filtered tree display.
// See docs/guide/14_canvas_widgets_and_app.md

#include "library_widget.h"

#include <QDataStream>
#include <QDrag>
#include <QIODevice>
#include <QLabel>
#include <QMimeData>
#include <QPixmap>
#include <QTreeWidgetItem>
#include <QVBoxLayout>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "canvas/render/block_symbol_painter.h"

using namespace canvas::core;

namespace {

constexpr int kRoleTemplateData = Qt::UserRole + 1;

QPixmap RenderTemplateIcon(const canvas::core::BlockDescriptor& desc) {
  return QPixmap::fromImage(
      canvas::render::RenderBlockDescriptorIconImage(desc, 56, 36, 2.0));
}

class DraggableLibraryTree final : public QTreeWidget {
 public:
  explicit DraggableLibraryTree(QWidget* parent = nullptr)
      : QTreeWidget(parent) {
    setHeaderHidden(true);
    setDragEnabled(true);
    setIconSize(QSize(56, 36));
    setIndentation(14);
    setUniformRowHeights(false);
    setSelectionMode(QAbstractItemView::SingleSelection);
    setStyleSheet(
        "QTreeWidget { border: 1px solid #cbd5e1; border-radius: 5px; "
        "background: #ffffff; font-size: 12px; color: #1e293b; outline: 0; }"
        "QTreeWidget::item { padding: 4px 6px; border-radius: 3px; }"
        "QTreeWidget::item:hover { background: #f1f5f9; }"
        "QTreeWidget::item:selected { background: #e0f2fe; color: #0369a1; }"
        "QTreeWidget::item:selected:!active { background: #e0f2fe; color: #0369a1; }"
        "QTreeWidget::branch:hover { background: #f1f5f9; }"
        "QTreeWidget::branch:selected { background: #e0f2fe; }"
        "QTreeWidget::branch:selected:!active { background: #e0f2fe; }");
  }

 protected:
  void startDrag(Qt::DropActions /*supported_actions*/) override {
    QTreeWidgetItem* item = currentItem();
    if (!item) return;
    const QByteArray payload = item->data(0, kRoleTemplateData).toByteArray();
    if (payload.isEmpty()) return;
    auto* mime = new QMimeData();
    mime->setData(kBlockTemplateMime, payload);

    auto* drag = new QDrag(this);
    drag->setMimeData(mime);
    const QPixmap icon = item->icon(0).pixmap(iconSize());
    if (!icon.isNull()) {
      drag->setPixmap(icon);
      drag->setHotSpot(QPoint(icon.width() / 2, icon.height() / 2));
    }
    drag->exec(Qt::CopyAction);
  }
};

bool IsValidBlockShapeValue(quint32 raw) {
  switch (static_cast<BlockShape>(raw)) {
    case BlockShape::kStandardRect:
    case BlockShape::kPill:
    case BlockShape::kGainTriangle:
    case BlockShape::kSumCircle:
    case BlockShape::kSumRect:
    case BlockShape::kNarrowBar:
    case BlockShape::kSubsystem:
    case BlockShape::kModelReference:
    case BlockShape::kInBusElement:
    case BlockShape::kOutBusElement:
    case BlockShape::kGoto:
    case BlockShape::kFrom:
    case BlockShape::kBusbar:
      return true;
  }
  return false;
}

bool IsValidPhysicalDomainValue(quint32 raw) {
  switch (static_cast<PhysicalDomain>(raw)) {
    case PhysicalDomain::kNone:
    case PhysicalDomain::kElectrical:
    case PhysicalDomain::kMechanical:
    case PhysicalDomain::kThermal:
    case PhysicalDomain::kTwoPhase:
      return true;
  }
  return false;
}

bool IsValidBlockKindValue(quint32 raw) {
  using canvas::core::BlockKind;
  switch (static_cast<BlockKind>(raw)) {
    case BlockKind::kGeneric:
    case BlockKind::kConstant:
    case BlockKind::kStringConstant:
    case BlockKind::kGain:
    case BlockKind::kSum:
    case BlockKind::kInport:
    case BlockKind::kOutport:
    case BlockKind::kGoto:
    case BlockKind::kFrom:
    case BlockKind::kDataStoreRead:
    case BlockKind::kDataStoreWrite:
    case BlockKind::kScanString:
    case BlockKind::kSubsystem:
    case BlockKind::kModelReference:
    case BlockKind::kBusCreator:
    case BlockKind::kBusSelector:
    case BlockKind::kInBusElement:
    case BlockKind::kOutBusElement:
    case BlockKind::kMux:
    case BlockKind::kDemux:
    case BlockKind::kUnitDelay:
    case BlockKind::kScope:
    case BlockKind::kPhysicalComponent:
    case BlockKind::kObstacle:
    case BlockKind::kBusbar:
      return true;
  }
  return false;
}

constexpr double kMaxTemplateDimension = 1e5;
constexpr std::int64_t kMaxTemplatePins = 256;

}  // namespace

BlockTemplate MakeTemplateFromDescriptor(
    const canvas::core::BlockDescriptor& desc) {
  BlockTemplate t;
  t.name = QString::fromUtf8(desc.display_name.data(),
                             static_cast<int>(desc.display_name.size()));
  t.width = desc.default_width;
  t.height = desc.default_height;
  t.left_pins = desc.default_left_pins;
  t.right_pins = desc.default_right_pins;
  t.top_pins = desc.default_top_pins;
  t.bottom_pins = desc.default_bottom_pins;
  t.shape = desc.shape;
  t.block_name =
      QString::fromUtf8(desc.default_block_name.data(),
                        static_cast<int>(desc.default_block_name.size()));
  t.main_parameter =
      QString::fromUtf8(desc.default_main_parameter.data(),
                        static_cast<int>(desc.default_main_parameter.size()));
  t.domain = desc.default_domain;
  t.type_id = QString::fromUtf8(desc.type_id.data(),
                                static_cast<int>(desc.type_id.size()));
  t.kind = desc.kind;
  return t;
}

QByteArray EncodeBlockTemplate(const BlockTemplate& tmpl) {
  QByteArray bytes;
  QDataStream out(&bytes, QIODevice::WriteOnly);
  out.setVersion(QDataStream::Qt_5_12);
  out << tmpl.name << tmpl.width << tmpl.height << tmpl.left_pins
      << tmpl.right_pins << tmpl.top_pins << tmpl.bottom_pins;
  out << static_cast<quint32>(tmpl.shape) << tmpl.block_name
      << tmpl.main_parameter << static_cast<quint32>(tmpl.domain)
      << tmpl.type_id << static_cast<quint32>(tmpl.kind);
  return bytes;
}

bool DecodeBlockTemplate(const QByteArray& data, BlockTemplate* out) {
  if (!out || data.isEmpty()) {
    return false;
  }
  QDataStream in(data);
  in.setVersion(QDataStream::Qt_5_12);
  in >> out->name >> out->width >> out->height >> out->left_pins >>
      out->right_pins >> out->top_pins >> out->bottom_pins;
  quint32 shape = 0;
  quint32 domain = 0;
  in >> shape >> out->block_name >> out->main_parameter >> domain;
  if (in.status() != QDataStream::Ok || !IsValidBlockShapeValue(shape) ||
      !IsValidPhysicalDomainValue(domain)) {
    return false;
  }
  if (!std::isfinite(out->width) || !std::isfinite(out->height) ||
      out->width <= 0.0 || out->height <= 0.0 ||
      out->width > kMaxTemplateDimension ||
      out->height > kMaxTemplateDimension) {
    return false;
  }
  if (out->left_pins < 0 || out->right_pins < 0 || out->top_pins < 0 ||
      out->bottom_pins < 0) {
    return false;
  }
  const std::int64_t total_pins =
      static_cast<std::int64_t>(out->left_pins) +
      static_cast<std::int64_t>(out->right_pins) +
      static_cast<std::int64_t>(out->top_pins) +
      static_cast<std::int64_t>(out->bottom_pins);
  if (total_pins > kMaxTemplatePins) {
    return false;
  }
  out->shape = static_cast<BlockShape>(shape);
  out->domain = static_cast<PhysicalDomain>(domain);
  out->type_id.clear();
  out->kind = canvas::core::BlockKind::kGeneric;
  if (!in.atEnd()) {
    quint32 kind = 0;
    in >> out->type_id >> kind;
    if (in.status() != QDataStream::Ok || !IsValidBlockKindValue(kind)) {
      return false;
    }
    out->kind = static_cast<canvas::core::BlockKind>(kind);
  }
  return true;
}

LibraryWidget::LibraryWidget(QWidget* parent) : QWidget(parent) {
  auto* vbox = new QVBoxLayout(this);
  vbox->setContentsMargins(6, 6, 6, 6);
  vbox->setSpacing(6);

  search_edit_ = new QLineEdit(this);
  search_edit_->setPlaceholderText(QStringLiteral("搜索图元 (名称 / 分类 / 路径)..."));
  search_edit_->setClearButtonEnabled(true);
  search_edit_->setStyleSheet(
      "QLineEdit { border: 1px solid #cbd5e1; border-radius: 5px; "
      "padding: 4px 8px; background: #ffffff; font-size: 12px; }"
      "QLineEdit:focus { border-color: #2563eb; }");
  vbox->addWidget(search_edit_);

  tree_ = new DraggableLibraryTree(this);
  vbox->addWidget(tree_, 1);

  PopulateTemplates();

  connect(search_edit_, &QLineEdit::textChanged, this,
          [this](const QString& q) { PopulateTemplates(q); });
  connect(tree_, &QTreeWidget::itemDoubleClicked, this,
          [this](QTreeWidgetItem* item, int) {
            BlockTemplate tmpl;
            if (item && DecodeBlockTemplate(
                            item->data(0, kRoleTemplateData).toByteArray(),
                            &tmpl)) {
              emit TemplateActivated(tmpl);
            }
          });
}

void LibraryWidget::PopulateTemplates(const QString& filter) {
  tree_->clear();
  const QString q = filter.trimmed().toLower();
  std::unordered_map<std::string, QTreeWidgetItem*> cat_nodes;
  for (const canvas::core::BlockDescriptor& desc :
       canvas::core::BlockRegistry::Default().All()) {
    const BlockTemplate t = MakeTemplateFromDescriptor(desc);
    const QString path =
        QString::fromUtf8(desc.library_path.data(),
                          static_cast<int>(desc.library_path.size()));
    const QString details =
        QString::fromUtf8(desc.description.data(),
                          static_cast<int>(desc.description.size()));
    const QString category =
        QString::fromUtf8(desc.category.data(),
                          static_cast<int>(desc.category.size()));
    if (!q.isEmpty() && !t.name.toLower().contains(q) &&
        !category.toLower().contains(q) && !path.toLower().contains(q) &&
        !details.toLower().contains(q)) {
      continue;
    }

    QTreeWidgetItem* cat_item = nullptr;
    const auto it = cat_nodes.find(desc.category);
    if (it == cat_nodes.end()) {
      cat_item = new QTreeWidgetItem(tree_);
      cat_item->setText(0, category.isEmpty() ? QStringLiteral("Other") : category);
      QFont cf = cat_item->font(0);
      cf.setBold(true);
      cat_item->setFont(0, cf);
      cat_item->setFlags(Qt::ItemIsEnabled);
      cat_nodes.emplace(desc.category, cat_item);
    } else {
      cat_item = it->second;
    }

    auto* item = new QTreeWidgetItem(cat_item);
    item->setText(0, t.name);
    item->setIcon(0, QIcon(RenderTemplateIcon(desc)));
    item->setData(0, kRoleTemplateData, EncodeBlockTemplate(t));
    item->setToolTip(
        0, QString("%1\n%2\n拖拽到画布放置，或双击在视口中心创建")
               .arg(path, details));
  }
  tree_->expandAll();
}

int LibraryWidget::VisibleTemplateCount() const {
  int count = 0;
  for (int i = 0; i < tree_->topLevelItemCount(); ++i) {
    count += tree_->topLevelItem(i)->childCount();
  }
  return count;
}
