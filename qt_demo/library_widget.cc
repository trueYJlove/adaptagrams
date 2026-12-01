#include "library_widget.h"

#include <QDataStream>
#include <QDrag>
#include <QIODevice>
#include <QMimeData>
#include <QPainter>
#include <QPixmap>
#include <vector>

#include "canvas_geometry.h"

namespace {

constexpr int kRoleTemplateData = Qt::UserRole + 1;

QPixmap RenderTemplateIcon(const BlockTemplate& t) {
  QPixmap pix(72, 48);
  pix.fill(Qt::transparent);
  QPainter p(&pix);
  p.setRenderHint(QPainter::Antialiasing, true);

  const QRectF r(14, 8, 44, 32);
  const bool is_obstacle =
      (t.left_pins + t.right_pins + t.top_pins + t.bottom_pins) == 0;
  p.setPen(QPen(is_obstacle ? QColor(180, 95, 40) : QColor(0, 0, 0), 1.3));
  p.setBrush(is_obstacle ? QColor(255, 238, 224) : QColor(255, 255, 255));
  switch (t.shape) {
    case BlockShape::kPill:
      p.drawRoundedRect(r.adjusted(4, 5, -4, -5), 11.0, 11.0);
      break;
    case BlockShape::kGainTriangle:
      p.drawPolygon(canvas_geometry::GainTrianglePolygon(r));
      break;
    case BlockShape::kSumCircle:
      p.drawEllipse(r.adjusted(6.0, 0.0, -6.0, 0.0));
      break;
    case BlockShape::kNarrowBar:
      p.setPen(Qt::NoPen);
      p.setBrush(Qt::black);
      p.drawRect(QRectF(r.center().x() - 2.5, r.top(), 5.0, r.height()));
      break;
    case BlockShape::kSubsystem:
    case BlockShape::kModelReference:
      p.drawRect(r);
      p.drawRect(r.adjusted(4.0, 4.0, -4.0, -4.0));
      break;
    case BlockShape::kInBusElement:
    case BlockShape::kOutBusElement:
      p.drawRect(r.adjusted(0, 4, 0, -4));
      p.fillRect(QRectF(r.left(), r.top() + 4, 6.0, r.height() - 8),
                 QColor(0, 114, 189));
      break;
    case BlockShape::kGoto:
    case BlockShape::kFrom:
    case BlockShape::kSumRect:
    case BlockShape::kStandardRect:
      p.drawRect(r);
      break;
  }

  p.setPen(Qt::NoPen);
  p.setBrush(QColor(0, 114, 189));
  for (int i = 0; i < t.left_pins; ++i) {
    const double y =
        r.top() + (2.0 * i + 1.0) / (2.0 * t.left_pins) * r.height();
    p.drawEllipse(QPointF(r.left(), y), 2.3, 2.3);
  }
  for (int i = 0; i < t.right_pins; ++i) {
    const double y =
        r.top() + (2.0 * i + 1.0) / (2.0 * t.right_pins) * r.height();
    p.drawEllipse(QPointF(r.right(), y), 2.3, 2.3);
  }
  for (int i = 0; i < t.top_pins; ++i) {
    const double x =
        r.left() + (2.0 * i + 1.0) / (2.0 * t.top_pins) * r.width();
    p.drawEllipse(QPointF(x, r.top()), 2.3, 2.3);
  }
  for (int i = 0; i < t.bottom_pins; ++i) {
    const double x =
        r.left() + (2.0 * i + 1.0) / (2.0 * t.bottom_pins) * r.width();
    p.drawEllipse(QPointF(x, r.bottom()), 2.3, 2.3);
  }
  return pix;
}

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
  out->shape = static_cast<BlockShape>(shape);
  out->domain = static_cast<PhysicalDomain>(domain);
  out->type_id.clear();
  out->kind = canvas::core::BlockKind::kGeneric;
  if (!in.atEnd()) {
    quint32 kind = 0;
    in >> out->type_id >> kind;
    if (in.status() != QDataStream::Ok) {
      return false;
    }
    out->kind = static_cast<canvas::core::BlockKind>(kind);
  }
  return true;
}

LibraryWidget::LibraryWidget(QWidget* parent) : QListWidget(parent) {
  setDragEnabled(true);
  setSelectionMode(QAbstractItemView::SingleSelection);
  setIconSize(QSize(72, 48));
  setSpacing(4);
  PopulateTemplates();

  connect(
      this, &QListWidget::itemDoubleClicked, this,
      [this](QListWidgetItem* item) {
        BlockTemplate tmpl;
        if (item && DecodeBlockTemplate(
                        item->data(kRoleTemplateData).toByteArray(), &tmpl)) {
          emit TemplateActivated(tmpl);
        }
      });
}

void LibraryWidget::PopulateTemplates() {
  clear();
  for (const canvas::core::BlockDescriptor& desc :
       canvas::core::BlockRegistry::Default().All()) {
    const BlockTemplate t = MakeTemplateFromDescriptor(desc);
    auto* item =
        new QListWidgetItem(QIcon(RenderTemplateIcon(t)), t.name, this);
    item->setData(kRoleTemplateData, EncodeBlockTemplate(t));
    const QString path =
        QString::fromUtf8(desc.library_path.data(),
                          static_cast<int>(desc.library_path.size()));
    const QString details =
        QString::fromUtf8(desc.description.data(),
                          static_cast<int>(desc.description.size()));
    item->setToolTip(QString("%1\n%2\n拖拽到右侧画布放置，或双击在视口中心创建")
                         .arg(path, details));
  }
}

void LibraryWidget::startDrag(Qt::DropActions /*supported_actions*/) {
  QListWidgetItem* item = currentItem();
  if (!item) {
    return;
  }
  const QByteArray payload = item->data(kRoleTemplateData).toByteArray();
  auto* mime = new QMimeData();
  mime->setData(kBlockTemplateMime, payload);

  auto* drag = new QDrag(this);
  drag->setMimeData(mime);
  const QPixmap icon = item->icon().pixmap(iconSize());
  if (!icon.isNull()) {
    drag->setPixmap(icon);
    drag->setHotSpot(QPoint(icon.width() / 2, icon.height() / 2));
  }
  drag->exec(Qt::CopyAction);
}
