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

bool IsValidSimscapeDomainValue(quint32 raw) {
  switch (static_cast<SimscapeDomain>(raw)) {
    case SimscapeDomain::kNone:
    case SimscapeDomain::kElectrical:
    case SimscapeDomain::kMechanical:
    case SimscapeDomain::kThermal:
    case SimscapeDomain::kTwoPhase:
      return true;
  }
  return false;
}

}  // namespace

QByteArray EncodeBlockTemplate(const BlockTemplate& tmpl) {
  QByteArray bytes;
  QDataStream out(&bytes, QIODevice::WriteOnly);
  out.setVersion(QDataStream::Qt_5_12);
  out << tmpl.name << tmpl.width << tmpl.height << tmpl.left_pins
      << tmpl.right_pins << tmpl.top_pins << tmpl.bottom_pins;
  out << static_cast<quint32>(tmpl.shape) << tmpl.block_name
      << tmpl.main_parameter << static_cast<quint32>(tmpl.domain);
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
      !IsValidSimscapeDomainValue(domain)) {
    return false;
  }
  out->shape = static_cast<BlockShape>(shape);
  out->domain = static_cast<SimscapeDomain>(domain);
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
  const std::vector<BlockTemplate> presets = {
      {"基础模块 (1入 / 1出)", 92.0, 52.0, 1, 1, 0, 0,
       BlockShape::kStandardRect, "Block", "", SimscapeDomain::kNone},
      {"Gain 三角模块", 48.0, 44.0, 1, 1, 0, 0, BlockShape::kGainTriangle,
       "Gain", "K", SimscapeDomain::kNone},
      {"Sum 圆形模块", 48.0, 48.0, 2, 1, 0, 0, BlockShape::kSumCircle, "Sum",
       "+-", SimscapeDomain::kNone},
      {"Mux 黑条 (5px)", 5.0, 72.0, 3, 1, 0, 0, BlockShape::kNarrowBar,
       "Mux", "", SimscapeDomain::kNone},
      {"Demux 黑条 (5px)", 5.0, 72.0, 1, 3, 0, 0, BlockShape::kNarrowBar,
       "Demux", "", SimscapeDomain::kNone},
      {"Subsystem 子系统", 120.0, 80.0, 2, 2, 0, 0, BlockShape::kSubsystem,
       "Subsystem", "", SimscapeDomain::kNone},
      {"Model Reference", 120.0, 80.0, 2, 2, 0, 0, BlockShape::kModelReference,
       "Model", "", SimscapeDomain::kNone},
      {"Inport 胶囊", 44.0, 28.0, 0, 1, 0, 0, BlockShape::kPill, "Inport", "1",
       SimscapeDomain::kNone},
      {"Outport 胶囊", 44.0, 28.0, 1, 0, 0, 0, BlockShape::kPill, "Outport",
       "1", SimscapeDomain::kNone},
      {"In Bus Element", 118.0, 34.0, 0, 1, 0, 0, BlockShape::kInBusElement,
       "In Bus Element", "Bus.sig", SimscapeDomain::kNone},
      {"Out Bus Element", 118.0, 34.0, 1, 0, 0, 0, BlockShape::kOutBusElement,
       "Out Bus Element", "Bus.sig", SimscapeDomain::kNone},
      {"Goto 模块", 78.0, 36.0, 1, 0, 0, 0, BlockShape::kGoto, "Goto", "A",
       SimscapeDomain::kNone},
      {"From 模块", 78.0, 36.0, 0, 1, 0, 0, BlockShape::kFrom, "From", "A",
       SimscapeDomain::kNone},
      {"Simscape 电气块", 76.0, 46.0, 1, 1, 0, 0, BlockShape::kStandardRect,
       "Resistor", "R", SimscapeDomain::kElectrical},
      {"障碍物块 (0端口)", 120.0, 70.0, 0, 0, 0, 0, BlockShape::kStandardRect,
       "Obstacle", "", SimscapeDomain::kNone},
      {"Sum 方形节点", 60.0, 44.0, 2, 1, 0, 0, BlockShape::kSumRect, "Sum",
       "++", SimscapeDomain::kNone},
  };
  for (const auto& t : presets) {
    auto* item =
        new QListWidgetItem(QIcon(RenderTemplateIcon(t)), t.name, this);
    item->setData(kRoleTemplateData, EncodeBlockTemplate(t));
    item->setToolTip("拖拽到右侧画布放置，或双击在视口中心创建");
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
