// Layer 3 block body, port, icon, and inline label rendering on CanvasWidget.
// Draws block shapes, selection brackets, resize handles, and annotations.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QFontMetricsF>
#include <QPainter>
#include <QPainterPath>
#include <QPolygonF>
#include <QTextDocument>
#include <QtGlobal>
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "canvas/render/block_symbol_painter.h"
#include "canvas/render/render_passes.h"
#include "canvas_geometry.h"
#include "canvas_render_helpers.h"
#include "canvas_widget.h"

using namespace canvas::core;

using namespace canvas_geometry;
using namespace canvas_render_internal;

void CanvasWidget::DrawWorldTextInScreenSpace(
    QPainter* painter, const QRectF& world_r, int align_flags,
    const QString& txt, const QFont& base_f, const QColor& pen_col) const {
  const QRectF sr = QRectF(WorldToScreen(world_r.topLeft()),
                           WorldToScreen(world_r.bottomRight()))
                        .normalized();
  const double base_pt = base_f.pointSizeF() > 0.0 ? base_f.pointSizeF() : 9.0;
  const QFont sf = canvas::render::MakeCanvasFont(
      base_f.family(), std::max(1.0, base_pt * zoom_), base_f.weight());
  painter->save();
  painter->resetTransform();
  painter->setRenderHint(QPainter::TextAntialiasing, true);
  painter->setFont(sf);
  painter->setPen(pen_col);
  painter->drawText(sr, align_flags, txt);
  painter->restore();
}

std::vector<localroute::Id> CanvasWidget::CollectVisibleLayer3Blocks(
    const localroute::Rect& vp, bool low_detail, bool dynamic_pass) {
  const auto& view = ActiveView();
  const auto& backdrop = render_state_.backdrop;
  std::vector<localroute::Id> vis_ids;
  if (dynamic_pass) {
    vis_ids.reserve(backdrop.dynamic_blocks.size());
    for (localroute::Id bid : backdrop.dynamic_blocks) {
      if (view.all_blocks().count(bid) && view.block(bid).rect.Intersects(vp)) {
        vis_ids.push_back(bid);
      }
    }
    if (vis_ids.size() > 1 && !low_detail) {
      std::sort(vis_ids.begin(), vis_ids.end());
      std::stable_sort(
          vis_ids.begin(), vis_ids.end(),
          [&](localroute::Id a, localroute::Id b) {
            const CanvasBlockState* sa = canvas_model_.FindBlock(a);
            const CanvasBlockState* sb = canvas_model_.FindBlock(b);
            const std::uint64_t za = sa ? sa->z_order : 0;
            const std::uint64_t zb = sb ? sb->z_order : 0;
            return za < zb;
          });
    }
    return vis_ids;
  }

  const std::vector<localroute::Id> raw_vis_ids = view.QueryBlocks(vp);
  if (low_detail || raw_vis_ids.size() <= 1) {
    vis_ids = raw_vis_ids;
  } else {
    bool already_sorted = true;
    std::uint64_t prev_z = 0;
    std::vector<std::pair<std::uint64_t, localroute::Id>> sort_keys;
    sort_keys.reserve(raw_vis_ids.size());
    for (std::size_t i = 0; i < raw_vis_ids.size(); ++i) {
      const localroute::Id id = raw_vis_ids[i];
      const CanvasBlockState* s = canvas_model_.FindBlock(id);
      const std::uint64_t z = s ? s->z_order : 0;
      sort_keys.emplace_back(z, id);
      if (i > 0 && (z < prev_z || (z == prev_z && id < raw_vis_ids[i - 1]))) {
        already_sorted = false;
      }
      prev_z = z;
    }
    if (already_sorted) {
      vis_ids = raw_vis_ids;
    } else {
      std::stable_sort(sort_keys.begin(), sort_keys.end());
      vis_ids.reserve(sort_keys.size());
      for (const auto& kv : sort_keys) vis_ids.push_back(kv.second);
    }
  }
  render_state_.metrics.visible_block_count = vis_ids.size();
  if (backdrop.IsActiveMoveStaticPass() && !backdrop.dynamic_blocks.empty()) {
    vis_ids.erase(std::remove_if(vis_ids.begin(), vis_ids.end(),
                                 [&](localroute::Id id) {
                                   return backdrop.dynamic_blocks.count(id) !=
                                          0;
                                 }),
                  vis_ids.end());
  }
  return vis_ids;
}

void CanvasWidget::DrawBlockInnerGraphics(QPainter* painter,
                                          const localroute::Block& block,
                                          const CanvasBlockState* visual,
                                          BlockShape shape, const QRectF& rect,
                                          const QColor& fg,
                                          bool is_obstacle) const {
  // 4) Shape-specific inner graphics & labels (LOD guarded).
  painter->setRenderHint(QPainter::Antialiasing, true);
  const QString face_family =
      visual && !visual->font_family.empty()
          ? QString::fromUtf8(visual->font_family.c_str())
          : QString();
  const double face_pt = visual && visual->font_size > 0
                             ? static_cast<double>(visual->font_size)
                             : 10.0;
  const QFont body_font = canvas::render::MakeCanvasFont(face_family, face_pt);
  painter->setFont(body_font);
  const bool text_visible =
      zoom_ * body_font.pointSizeF() >= theme_config_.text_lod_screen_px;
  const bool symbol_visible =
      text_visible ||
      (visual && visual->kind == BlockKind::kPhysicalComponent &&
       zoom_ >= theme_config_.icon_lod_zoom);

  if (!visual || !symbol_visible) {
    return;
  }
  painter->setPen(fg);
  if (shape == BlockShape::kPill) {
    const QString port_num =
        visual->main_parameter.empty()
            ? QStringLiteral("1")
            : QString::fromUtf8(visual->main_parameter.c_str());
    DrawWorldTextInScreenSpace(painter, rect, Qt::AlignCenter, port_num,
                               body_font, fg);
  } else if (shape == BlockShape::kGainTriangle) {
    QRectF text_rect = rect;
    const int turns = (visual->quarter_turns % 4 + 4) % 4;
    if (turns == 0 && !visual->flipped) {
      text_rect = QRectF(rect.left() + rect.width() * 0.08, rect.top(),
                         rect.width() * 0.56, rect.height());
    } else if (turns == 2 || (turns == 0 && visual->flipped)) {
      text_rect = QRectF(rect.left() + rect.width() * 0.36, rect.top(),
                         rect.width() * 0.56, rect.height());
    }
    QString param;
    if (visual->main_parameter.empty()) {
      param = QStringLiteral("K");
    } else {
      const QFont sf = canvas::render::MakeCanvasFont(
          face_family, std::max(1.0, face_pt * zoom_));
      param = canvas::render::FormatBlockFaceParameter(
          *visual, sf, std::max(0.0, (text_rect.width() - 4.0) * zoom_));
    }
    DrawWorldTextInScreenSpace(painter, text_rect, Qt::AlignCenter, param,
                               body_font, fg);
  } else if (shape == BlockShape::kSumCircle &&
             visual->kind == BlockKind::kPhysicalComponent) {
    canvas::render::DrawBlockVectorSymbol(
        *painter, *visual, rect, fg, body_font, is_obstacle, theme_config_);
  } else if (shape == BlockShape::kSumCircle || shape == BlockShape::kSumRect) {
    std::string signs = visual->main_parameter;
    std::string filtered;
    for (char ch : signs) {
      if (ch == '+' || ch == '-') filtered.push_back(ch);
    }
    std::vector<const localroute::Pin*> input_pins;
    for (const localroute::Pin& p : block.pins) {
      if (IsInputPinSide(ClassifyPinSide(p))) input_pins.push_back(&p);
    }
    for (std::size_t idx = 0; idx < input_pins.size(); ++idx) {
      localroute::Point pp = PinPos(block, input_pins[idx]->id);
      const PinSide side = ClassifyPinSide(*input_pins[idx]);
      if (shape == BlockShape::kSumCircle) {
        const double rad = 0.5 * std::min(rect.width(), rect.height());
        const double cx = rect.center().x();
        const double cy = rect.center().y();
        if (side == PinSide::kLeft || side == PinSide::kRight) {
          const double dy = std::clamp(pp.y - cy, -rad, rad);
          const double dx = std::sqrt(std::max(0.0, rad * rad - dy * dy));
          pp.x = (side == PinSide::kLeft) ? (cx - dx) : (cx + dx);
        } else {
          const double dx = std::clamp(pp.x - cx, -rad, rad);
          const double dy = std::sqrt(std::max(0.0, rad * rad - dx * dx));
          pp.y = (side == PinSide::kTop) ? (cy - dy) : (cy + dy);
        }
      }
      const localroute::Point n = PinOutwardNormal(side);
      const QChar ch =
          idx < filtered.size() ? QChar(filtered[idx]) : QChar('+');
      const double inset = 9.0;
      const QPointF sp(pp.x - n.x * inset, pp.y - n.y * inset);
      DrawWorldTextInScreenSpace(painter,
                                 QRectF(sp.x() - 7.0, sp.y() - 7.0, 14.0, 14.0),
                                 Qt::AlignCenter, QString(ch), body_font, fg);
    }
  } else if (shape == BlockShape::kGoto || shape == BlockShape::kFrom) {
    const QString raw_tag =
        QString::fromUtf8(visual->tag.empty() ? visual->main_parameter.c_str()
                                              : visual->tag.c_str());
    const QString bracketed = QString("[%1]").arg(raw_tag);
    const QFont sf = canvas::render::MakeCanvasFont(
        face_family, std::max(1.0, face_pt * zoom_));
    const QFontMetricsF sfm(sf);
    const double avail_w = std::max(0.0, (rect.width() - 8.0) * zoom_);
    const QString drawn_tag =
        (sfm.horizontalAdvance(bracketed) > avail_w &&
         !visual->overflow_placeholder.empty())
            ? QString::fromUtf8(
                  visual->overflow_placeholder.data(),
                  static_cast<int>(visual->overflow_placeholder.size()))
            : bracketed;
    DrawWorldTextInScreenSpace(painter, rect.adjusted(4, 2, -4, -2),
                               Qt::AlignCenter, drawn_tag, body_font, fg);
  } else if (shape == BlockShape::kInBusElement ||
             shape == BlockShape::kOutBusElement) {
    QString port_part = QStringLiteral("Bus");
    QString elem_part = QStringLiteral("sig");
    if (!visual->port_labels.empty()) {
      port_part =
          QString::fromUtf8(visual->port_labels.front().port_name.c_str());
      elem_part =
          QString::fromUtf8(visual->port_labels.front().element_name.c_str());
    } else if (!visual->main_parameter.empty()) {
      const QString full = QString::fromUtf8(visual->main_parameter.c_str());
      const int dot = full.indexOf('.');
      if (dot > 0) {
        port_part = full.left(dot);
        elem_part = full.mid(dot + 1);
      } else {
        elem_part = full;
      }
    }
    const QString text = visual->bus_compact_notation
                             ? elem_part
                             : QString("%1.%2").arg(port_part, elem_part);
    const QRectF text_rect = shape == BlockShape::kInBusElement
                                 ? rect.adjusted(9.0, 2.0, -4.0, -2.0)
                                 : rect.adjusted(4.0, 2.0, -9.0, -2.0);
    const QFont sf = canvas::render::MakeCanvasFont(
        face_family, std::max(1.0, face_pt * zoom_));
    const QString elided = QFontMetricsF(sf).elidedText(
        text, Qt::ElideRight, std::max(0.0, text_rect.width() * zoom_));
    DrawWorldTextInScreenSpace(painter, text_rect, Qt::AlignCenter, elided,
                               body_font, fg);
  } else if (shape == BlockShape::kStandardRect) {
    canvas::render::DrawBlockVectorSymbol(
        *painter, *visual, rect, fg, body_font, is_obstacle, theme_config_);
  }
}

void CanvasWidget::DrawBlockPhysicalPorts(
    QPainter* painter, localroute::Id id, const localroute::Block& block,
    const CanvasBlockState* visual, const QRectF& rect,
    const QBrush& fill_brush, bool is_busbar, bool multi_domain,
    double chev_scale, const QPen& hot_chev_pen,
    const std::vector<localroute::Id>* connected_pins) const {
  // 4b) Physical conserving ports & busbar solder dots (after internal vector
  //     symbols so terminal stubs never draw over unconnected hollow
  //     squares).
  painter->setRenderHint(QPainter::Antialiasing, is_busbar);
  const double half = 3.0 * chev_scale;
  const int bus_turns = visual ? ((visual->quarter_turns % 4) + 4) % 4 : 0;
  const bool vert_bus =
      (rect.height() > rect.width() + 1e-6) ||
      (std::abs(rect.height() - rect.width()) <= 1e-6 && (bus_turns % 2) != 0);
  for (const localroute::Pin& pin : block.pins) {
    const bool connected =
        connected_pins &&
        std::find(connected_pins->begin(), connected_pins->end(), pin.id) !=
            connected_pins->end();
    const localroute::Point point = PinPos(block, pin.id);
    const bool hot = (interaction_.wiring.hover_pin.valid &&
                      interaction_.wiring.hover_pin.block_id == id &&
                      interaction_.wiring.hover_pin.pin_id == pin.id) ||
                     ((interaction_.pointer.drag_kind == DragKind::kWiring ||
                       interaction_.wiring.click_connect_active) &&
                      interaction_.wiring.wire_src.block_id == id &&
                      interaction_.wiring.wire_src.pin_id == pin.id);
    if (is_busbar) {
      if (connected) {
        const QPointF center_pt = vert_bus
                                      ? QPointF(rect.center().x(), point.y)
                                      : QPointF(point.x, rect.center().y());
        const QColor bus_col =
            canvas::render::ResolveBusbarColor(visual, theme_config_);
        const QColor stem_col =
            canvas::render::ApplyBlockBorderZoomFade(bus_col, zoom_);
        QPen stem_pen(
            stem_col,
            canvas::render::ComputePhysicalWireScreenWidthPx(zoom_, 1.4),
            Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin);
        stem_pen.setCosmetic(true);
        painter->setPen(stem_pen);
        painter->drawLine(QPointF(point.x, point.y), center_pt);
        painter->setPen(Qt::NoPen);
        painter->setBrush(stem_col);
        painter->drawEllipse(center_pt, 3.0, 3.0);
      } else if (hot) {
        painter->setPen(hot_chev_pen);
        painter->setBrush(fill_brush);
        painter->drawRect(
            QRectF(point.x - half, point.y - half, 2.0 * half, 2.0 * half));
      }
      continue;
    }
    if (connected) {
      continue;
    }
    const auto ps_it = visual->physical_signal_pins.find(pin.id);
    const bool is_phys_sig =
        ps_it != visual->physical_signal_pins.end() && ps_it->second;
    if (is_phys_sig) {
      continue;
    }
    const PhysicalDomain pin_dom = (multi_domain && pin.x > 0.5)
                                       ? visual->secondary_domain
                                       : visual->domain;
    const QColor pin_col =
        (visual && visual->foreground_color != 0)
            ? TokenColor(visual->foreground_color)
            : DomainColor(pin_dom, scene_.visual.physical_domains_color_enabled,
                          theme_config_);
    QPen physical_pen(
        pin_col,
        std::clamp(1.2 + 0.35 * std::sqrt(std::max(zoom_, 0.05)), 1.2, 2.4));
    physical_pen.setCosmetic(true);
    painter->setPen(hot ? hot_chev_pen : physical_pen);
    painter->setBrush(fill_brush);
    painter->drawRect(
        QRectF(point.x - half, point.y - half, 2.0 * half, 2.0 * half));
  }
}

namespace {

QBrush ResolveDefaultBlockFillBrush(const CanvasBlockState* visual,
                                    BlockShape shape, bool is_obstacle,
                                    const QRectF& target_rect,
                                    const QBrush& obs_brush,
                                    const QBrush& block_brush) {
  if (visual && visual->fill_color != 0) {
    return QBrush(TokenColor(visual->fill_color));
  }
  if (shape == BlockShape::kSubsystem) {
    return canvas::render::MakeSubsystemFillBrush(target_rect);
  }
  return is_obstacle ? obs_brush : block_brush;
}

}  // namespace

void CanvasWidget::DrawBlockSubsystemPreviewAndPorts(
    QPainter* painter, localroute::Id id, const localroute::Block& block,
    const CanvasBlockState* visual, BlockShape shape, const QRectF& rect) {
  // 5) Subsystem Content Preview (7 suppression rules + offscreen HiDPI
  // QPixmap cache quantized to 16px logical buckets).
  if (visual &&
      (!visual->content_preview.empty() ||
       !visual->content_preview_wires.empty()) &&
      canvas::core::ShouldRenderContentPreview(
          *visual, rect.width(), rect.height(), zoom_,
          static_cast<int>(scene_.pages.navigation_stack.size()),
          theme_config_)) {
    const double dpr = std::max(1.0, devicePixelRatioF());
    const double inset = theme_config_.content_preview_inset_px;
    const QRectF preview_rect =
        rect.adjusted(inset + 12.0, inset + 4.0, -(inset + 14.0), -inset - 4.0);
    if (preview_rect.width() > 6.0 && preview_rect.height() > 6.0) {
      const int target_w = std::clamp(
          ((static_cast<int>(std::ceil(preview_rect.width() * zoom_)) + 15) /
           16) *
              16,
          48, 512);
      const int target_h = std::clamp(
          ((static_cast<int>(std::ceil(preview_rect.height() * zoom_)) + 15) /
           16) *
              16,
          32, 512);
      auto preview_it = scene_.pages.content_preview_cache.find(id);
      if (preview_it == scene_.pages.content_preview_cache.end() ||
          std::abs(preview_it->second.dpr - dpr) > 1e-3 ||
          preview_it->second.version != scene_.pages.content_preview_version ||
          preview_it->second.logical_w != target_w ||
          preview_it->second.logical_h != target_h) {
        ContentPreviewEntry entry{
            BuildContentPreviewPixmap(*visual, target_w, target_h, dpr,
                                      theme_config_),
            dpr, scene_.pages.content_preview_version, target_w, target_h};
        preview_it = scene_.pages.content_preview_cache
                         .insert_or_assign(id, std::move(entry))
                         .first;
      }
      painter->save();
      painter->setClipRect(preview_rect);
      painter->setOpacity(1.0);
      painter->setRenderHint(QPainter::SmoothPixmapTransform, true);
      painter->drawPixmap(preview_rect, preview_it->second.pixmap,
                          QRectF(preview_it->second.pixmap.rect()));
      painter->restore();
    }
  }

  // 5b) Subsystem 4-mode Port Labels inside block edges (single-pass with
  // elision).
  if (!((shape == BlockShape::kSubsystem ||
         shape == BlockShape::kModelReference) &&
        (!visual || visual->port_label_mode != PortLabelMode::kNone) &&
        zoom_ >= 0.35)) {
    return;
  }
  const auto& view = ActiveView();
  const PortLabelMode pl_mode =
      visual ? visual->port_label_mode : PortLabelMode::kFromPortIcon;
  const QFont port_lbl_font = canvas::render::MakeCanvasFont(QString(), 8.0);
  painter->setFont(port_lbl_font);
  const QFontMetricsF port_fm(port_lbl_font);
  const QColor port_lbl_color(30, 35, 42);
  painter->setPen(port_lbl_color);
  int top_cnt = 0;
  int bot_cnt = 0;
  for (const localroute::Pin& p : block.pins) {
    if (p.dirs & localroute::kUp) {
      ++top_cnt;
    } else if (p.dirs & localroute::kDown) {
      ++bot_cnt;
    }
  }
  int in_ord = 0;
  int out_ord = 0;
  for (const localroute::Pin& p : block.pins) {
    const bool is_in = IsInputPinSide(ClassifyPinSide(p));
    const int ord = is_in ? ++in_ord : ++out_ord;
    QString pl_text;
    const canvas::core::PortElementLabel* custom_lbl = nullptr;
    if (visual) {
      for (const auto& entry : visual->port_labels) {
        if (entry.pin_id == p.id) {
          custom_lbl = &entry;
          break;
        }
      }
    }
    if (pl_mode == PortLabelMode::kSignalName) {
      for (localroute::Id cid : view.adjacent_conns(id)) {
        const auto cit = view.all_conns().find(cid);
        if (cit == view.all_conns().end()) continue;
        if ((cit->second.src == id && cit->second.sp == p.id) ||
            (cit->second.dst == id && cit->second.dp == p.id)) {
          if (const CanvasSignalState* sig = canvas_model_.FindSignal(cid);
              sig && !sig->name.empty()) {
            pl_text = QString::fromUtf8(sig->name.c_str());
          }
          break;
        }
      }
    }
    if (pl_text.isEmpty() && custom_lbl) {
      if (pl_mode == PortLabelMode::kFromPortBlockName &&
          !custom_lbl->port_name.empty()) {
        pl_text = QString::fromUtf8(custom_lbl->port_name.c_str());
      } else if (!custom_lbl->element_name.empty()) {
        pl_text = QString::fromUtf8(custom_lbl->element_name.c_str());
      } else if (!custom_lbl->port_name.empty()) {
        pl_text = QString::fromUtf8(custom_lbl->port_name.c_str());
      }
    }
    if (pl_text.isEmpty()) {
      if (pl_mode == PortLabelMode::kFromPortIcon) {
        pl_text = QString::number(ord);
      } else {
        pl_text = QString("%1%2").arg(is_in ? "In" : "Out").arg(ord);
      }
    }
    const localroute::Point pp = PinPos(block, p.id);
    double clamped_ly = pp.y - 8.0;
    if (rect.height() >= 48.0) {
      const double min_y = rect.top() + (top_cnt > 0 ? 18.0 : 2.0);
      const double max_y =
          std::max(min_y, rect.bottom() - (bot_cnt > 0 ? 34.0 : 18.0));
      clamped_ly = std::clamp(clamped_ly, min_y, max_y);
    }
    if (p.dirs & localroute::kLeft) {
      const double max_w = std::max(16.0, rect.width() * 0.42);
      const QString elided = port_fm.elidedText(pl_text, Qt::ElideRight, max_w);
      DrawWorldTextInScreenSpace(
          painter, QRectF(rect.left() + 4.0, clamped_ly, max_w, 16.0),
          Qt::AlignLeft | Qt::AlignVCenter, elided, port_lbl_font,
          port_lbl_color);
    } else if (p.dirs & localroute::kRight) {
      const double max_w = std::max(16.0, rect.width() * 0.42);
      const QString elided = port_fm.elidedText(pl_text, Qt::ElideRight, max_w);
      DrawWorldTextInScreenSpace(
          painter, QRectF(rect.right() - max_w - 4.0, clamped_ly, max_w, 16.0),
          Qt::AlignRight | Qt::AlignVCenter, elided, port_lbl_font,
          port_lbl_color);
    } else if (p.dirs & localroute::kUp) {
      const double max_w = std::clamp(
          rect.width() / static_cast<double>(std::max(1, top_cnt)) - 4.0, 14.0,
          56.0);
      const double min_x = rect.left() + 4.0;
      const double max_x = std::max(min_x, rect.right() - max_w - 4.0);
      const double lx = std::clamp(pp.x - max_w * 0.5, min_x, max_x);
      const QString elided = port_fm.elidedText(pl_text, Qt::ElideRight, max_w);
      DrawWorldTextInScreenSpace(
          painter, QRectF(lx, rect.top() + 3.0, max_w, 14.0), Qt::AlignCenter,
          elided, port_lbl_font, port_lbl_color);
    } else {
      const double max_w = std::clamp(
          rect.width() / static_cast<double>(std::max(1, bot_cnt)) - 4.0, 14.0,
          56.0);
      const double min_x = rect.left() + 4.0;
      const double max_x = std::max(min_x, rect.right() - max_w - 4.0);
      const double lx = std::clamp(pp.x - max_w * 0.5, min_x, max_x);
      const QString elided = port_fm.elidedText(pl_text, Qt::ElideRight, max_w);
      DrawWorldTextInScreenSpace(
          painter, QRectF(lx, rect.bottom() - 17.0, max_w, 14.0),
          Qt::AlignCenter, elided, port_lbl_font, port_lbl_color);
    }
  }
}

void CanvasWidget::DrawBlockPostOverlays(
    QPainter* painter, localroute::Id id, const localroute::Block& block,
    const CanvasBlockState* visual, const QRectF& rect, bool selected,
    bool hovered, double inv_zoom, double chev_scale,
    const QFont& comment_badge_font, const QFont& sample_badge_font,
    const QFont& diag_badge_font,
    const std::vector<localroute::Id>* connected_pins) {
  // 6) Commented Out / Commented Through veil + /* */ badge.
  if (visual && (visual->commented_out || visual->commented_through)) {
    painter->fillRect(rect, TokenColor(theme_config_.comment_veil));
    if (visual->commented_through) {
      QPen through_pen(TokenColor(theme_config_.comment_through_line),
                       std::max(1.2, 1.5 * inv_zoom), Qt::DashLine);
      painter->setPen(through_pen);
      painter->drawLine(QPointF(rect.left(), rect.center().y()),
                        QPointF(rect.right(), rect.center().y()));
    }
    painter->setFont(comment_badge_font);
    painter->setPen(QColor(51, 65, 85));
    painter->drawText(QRectF(rect.left() + 2.0, rect.top() + 1.0, 28.0,
                             theme_config_.comment_badge_px),
                      Qt::AlignLeft | Qt::AlignVCenter,
                      QStringLiteral("/* */"));
  }

  // 7) Auto-Hide Block Name (screen-space float point size, PreferNoHinting).
  if (canvas_model_.BlockShouldShowName(id, hovered, selected) &&
      zoom_ * 9.0 >= theme_config_.text_lod_screen_px) {
    QString display_name;
    int align = Qt::AlignCenter;
    const QRectF scr_name_rect = ComputeBlockNameScreenRect(
        id, hovered, selected, &display_name, &align);
    if (!scr_name_rect.isEmpty()) {
      const QFont sf = BlockNameFontForZoom(
          zoom_, visual && !visual->font_family.empty()
                     ? QString::fromUtf8(visual->font_family.c_str())
                     : QString());
      const QColor name_col =
          (selected || hovered || id == interaction_.selection.hover_block_id)
              ? TokenColor(theme_config_.selected_block_name)
              : TokenColor(theme_config_.block_border);
      painter->save();
      painter->resetTransform();
      painter->setRenderHint(QPainter::TextAntialiasing, true);
      painter->setFont(sf);
      painter->setPen(name_col);
      painter->drawText(scr_name_rect, align, display_name);
      painter->restore();
    }
  }

  // 8) Block Sample Time / Edit-Time Diagnostics badges.
  if (visual && scene_.visual.sample_time_text_preview_enabled &&
      !visual->sample_time.empty()) {
    const QRectF badge(rect.right() - 26.0, rect.top() - 12.0, 26.0, 11.0);
    painter->setPen(Qt::NoPen);
    painter->setBrush(SampleTimeBadgeColor(visual->sample_time, theme_config_));
    painter->drawRoundedRect(badge, 2.0, 2.0);
    painter->setPen(Qt::white);
    painter->setFont(sample_badge_font);
    painter->drawText(badge, Qt::AlignCenter,
                      QString::fromUtf8(visual->sample_time.c_str()));
  }
  const bool has_diag_err = visual && visual->edit_time_error;
  const bool has_diag_warn = visual && visual->edit_time_warning;
  if (!(visual && visual->edit_time_suppressed) &&
      (has_diag_err || has_diag_warn)) {
    const QColor badge_color =
        has_diag_err ? TokenColor(theme_config_.edit_time_error)
                     : TokenColor(theme_config_.edit_time_warning);
    // Subtle highlight outline around violating block
    painter->setPen(QPen(badge_color, 1.8 * inv_zoom));
    painter->setBrush(Qt::NoBrush);
    painter->drawRect(rect.adjusted(-1.5, -1.5, 1.5, 1.5));

    const QRectF icon_r(rect.right() - 12.0, rect.top() + 2.0, 11.0, 11.0);
    painter->setPen(Qt::NoPen);
    painter->setBrush(badge_color);
    if (has_diag_err) {
      painter->drawEllipse(icon_r);
    } else {
      const QPointF tri[] = {QPointF(icon_r.center().x(), icon_r.top()),
                             QPointF(icon_r.right(), icon_r.bottom()),
                             QPointF(icon_r.left(), icon_r.bottom())};
      painter->drawPolygon(tri, 3);
    }
    painter->setPen(Qt::white);
    painter->setFont(diag_badge_font);
    painter->drawText(icon_r, Qt::AlignCenter, QStringLiteral("!"));
    render_state_.signal_scratch.badge_hit_rects.push_back(
        {BadgeHitRect::Kind::kEditTime, id,
         QRectF(WorldToScreen(icon_r.topLeft()),
                WorldToScreen(icon_r.bottomRight()))
             .normalized()});
  }

  // 9) Hot connected pin dot on hover / active wiring.
  for (const localroute::Pin& pin : block.pins) {
    const bool connected =
        connected_pins &&
        std::find(connected_pins->begin(), connected_pins->end(), pin.id) !=
            connected_pins->end();
    if (!connected) continue;
    const bool hot = (interaction_.wiring.hover_pin.valid &&
                      interaction_.wiring.hover_pin.block_id == id &&
                      interaction_.wiring.hover_pin.pin_id == pin.id) ||
                     ((interaction_.pointer.drag_kind == DragKind::kWiring ||
                       interaction_.wiring.click_connect_active) &&
                      interaction_.wiring.wire_src.block_id == id &&
                      interaction_.wiring.wire_src.pin_id == pin.id);
    if (hot) {
      const localroute::Point point = PinPos(block, pin.id);
      painter->setPen(QPen(Qt::white, 1.4 * inv_zoom));
      painter->setBrush(QColor(0, 158, 96));
      const double radius =
          (zoom_ < 0.65) ? (4.2 * chev_scale) : (4.2 * inv_zoom);
      painter->drawEllipse(QPointF(point.x, point.y), radius, radius);
    }
  }
}

void CanvasWidget::DrawLayer3BlocksAndAnnotations(QPainter* painter,
                                                  const localroute::Rect& vp) {
  const auto& view = ActiveView();
  const bool mid_detail = zoom_ >= 0.15 && zoom_ < 0.35;
  const bool low_detail = zoom_ < 0.15;
  const bool crisp_1px =
      std::abs(zoom_ - 1.0) < 1e-4 && devicePixelRatioF() <= 1.01;
  const double inv_zoom = 1.0 / std::max(zoom_, 0.05);

  const bool dynamic_pass = render_state_.backdrop.IsActiveMoveDynamicPass();
  const std::vector<localroute::Id> vis_ids =
      CollectVisibleLayer3Blocks(vp, low_detail, dynamic_pass);

  const double border_width = canvas::render::ComputeBlockBorderScreenWidthPx(
      zoom_, theme_config_.block_border_world_px);
  const QBrush block_brush(TokenColor(theme_config_.block_fill));
  const QBrush obs_brush(QColor(255, 243, 232));
  const QBrush low_block_brush(QColor(186, 200, 218));
  const QFont sample_badge_font =
      canvas::render::MakeCanvasFont(QString(), 7.0);
  const QFont diag_badge_font =
      canvas::render::MakeCanvasFont(QString(), 7.0, QFont::Bold);
  const QFont comment_badge_font = canvas::render::MakeCanvasFont(
      QStringLiteral("Consolas"), 8.0, QFont::Bold);
  const double chev_scale = 1.0 / std::clamp(zoom_, 0.65, 1.0);
  const double chev_len = 5.5 * chev_scale;
  const double chev_half_w = 5.5 * chev_scale;

  QPen port_chev_pen(canvas::render::ApplyBlockBorderZoomFade(
                         TokenColor(theme_config_.block_border), zoom_),
                     std::max(1.3, 2.2 * zoom_), Qt::SolidLine, Qt::RoundCap,
                     Qt::MiterJoin);
  port_chev_pen.setMiterLimit(4.0);
  port_chev_pen.setCosmetic(true);
  QPen hot_chev_pen(QColor(0, 158, 96), std::max(1.8, 2.8 * zoom_),
                    Qt::SolidLine, Qt::RoundCap, Qt::MiterJoin);
  hot_chev_pen.setMiterLimit(4.0);
  hot_chev_pen.setCosmetic(true);

  if (low_detail) {
    painter->setRenderHint(QPainter::Antialiasing, false);
    QVector<QRectF> run_rects;
    run_rects.reserve(static_cast<int>(vis_ids.size()));
    bool run_selected = false;
    painter->setPen(Qt::NoPen);
    for (localroute::Id id : vis_ids) {
      const auto& b = view.block(id);
      const QRectF r(b.rect.l, b.rect.t, b.rect.r - b.rect.l,
                     b.rect.b - b.rect.t);
      const bool selected = !IsMarqueeBackdropPass() &&
                            interaction_.selection.blocks.count(id) != 0;
      if (!run_rects.isEmpty() && selected != run_selected) {
        painter->setBrush(run_selected
                              ? QBrush(TokenColor(theme_config_.selection))
                              : low_block_brush);
        painter->drawRects(run_rects);
        run_rects.clear();
      }
      run_selected = selected;
      run_rects.append(r);
    }
    if (!run_rects.isEmpty()) {
      painter->setBrush(run_selected
                            ? QBrush(TokenColor(theme_config_.selection))
                            : low_block_brush);
      painter->drawRects(run_rects);
    }
    return;
  }

  for (localroute::Id id : vis_ids) {
    painter->save();
    const localroute::Block& block = view.block(id);
    const CanvasBlockState* visual = canvas_model_.FindBlock(id);
    if (!sample_time_filter_.empty() && visual &&
        !visual->sample_time.empty() &&
        sample_time_filter_.count(visual->sample_time) == 0) {
      painter->setOpacity(0.28);
    }
    const BlockShape shape = visual ? visual->shape : BlockShape::kStandardRect;
    const bool is_busbar = shape == BlockShape::kBusbar ||
                           (visual && visual->kind == BlockKind::kBusbar);
    const bool borderless_power =
        visual && canvas::render::IsBorderlessPowerGridSymbol(visual->type_id);
    const bool selected = !IsMarqueeBackdropPass() &&
                          interaction_.selection.blocks.count(id) != 0;
    const bool hovered =
        (id == interaction_.selection.hover_name_revealed_block_id);
    const bool is_obstacle = block.pins.empty() && !is_busbar;
    const bool is_phys_block =
        visual && (visual->domain != PhysicalDomain::kNone ||
                   visual->kind == BlockKind::kPhysicalComponent || is_busbar);
    const QRectF rect(block.rect.l, block.rect.t, block.rect.r - block.rect.l,
                      block.rect.b - block.rect.t);

    QColor fg = TokenColor(theme_config_.block_border);
    if (visual && visual->foreground_color != 0) {
      fg = TokenColor(visual->foreground_color);
    } else if (scene_.visual.physical_domains_color_enabled && visual &&
               visual->domain != PhysicalDomain::kNone) {
      fg = DomainColor(visual->domain, true, theme_config_);
    } else if (is_obstacle) {
      fg = QColor(180, 95, 40);
    }
    const QColor border_color =
        (!is_phys_block && !is_obstacle)
            ? canvas::render::ApplyBlockBorderZoomFade(fg, zoom_)
            : fg;
    QPen border_pen(border_color, border_width);
    border_pen.setCosmetic(true);
    border_pen.setJoinStyle(Qt::MiterJoin);
    const QBrush fill_brush = ResolveDefaultBlockFillBrush(
        visual, shape, is_obstacle, rect, obs_brush, block_brush);

    if (mid_detail) {
      painter->setRenderHint(QPainter::Antialiasing, borderless_power);
      if (borderless_power) {
        const QFont mid_font = canvas::render::MakeCanvasFont(QString(), 8.0);
        canvas::render::DrawBlockVectorSymbol(
            *painter, *visual, rect, fg, mid_font, is_obstacle, theme_config_);
      } else {
        painter->setPen(border_pen);
        painter->setBrush(fill_brush);
        DrawOrientedBlockShape(painter, shape, rect, visual, false,
                               theme_config_, false, false, zoom_);
      }
      painter->restore();
      continue;
    }

    // 1) Draw unconnected port '>' BEFORE block rectangle so the opaque block
    //    fill cleanly clips the inward half.
    const auto connected_it = scene_.routing.connected_pins_by_block.find(id);
    const std::vector<localroute::Id>* connected_pins =
        connected_it == scene_.routing.connected_pins_by_block.end()
            ? nullptr
            : &connected_it->second;
    const bool multi_domain =
        is_phys_block && scene_.visual.physical_domains_color_enabled &&
        !(visual && visual->foreground_color != 0) &&
        visual->domain != PhysicalDomain::kNone &&
        visual->secondary_domain != PhysicalDomain::kNone &&
        visual->secondary_domain != visual->domain;

    painter->setRenderHint(QPainter::Antialiasing, true);
    for (const localroute::Pin& pin : block.pins) {
      const bool connected =
          connected_pins &&
          std::find(connected_pins->begin(), connected_pins->end(), pin.id) !=
              connected_pins->end();
      if (connected) {
        continue;
      }
      const auto ps_it =
          visual ? visual->physical_signal_pins.find(pin.id)
                 : std::unordered_map<localroute::Id, bool>::const_iterator{};
      const bool is_phys_sig = visual &&
                               ps_it != visual->physical_signal_pins.end() &&
                               ps_it->second;
      if (is_phys_block && !is_phys_sig) {
        continue;  // Unconnected physical conserving boxes draw after block
                   // body.
      }
      localroute::Point point = PinPos(block, pin.id);
      const PinSide side = ClassifyPinSide(pin);
      if (shape == BlockShape::kSumCircle) {
        const double rad = 0.5 * std::min(rect.width(), rect.height());
        const double cx = rect.center().x();
        const double cy = rect.center().y();
        if (side == PinSide::kLeft || side == PinSide::kRight) {
          const double dy = std::clamp(point.y - cy, -rad, rad);
          const double dx = std::sqrt(std::max(0.0, rad * rad - dy * dy));
          point.x = (side == PinSide::kLeft) ? (cx - dx) : (cx + dx);
        } else {
          const double dx = std::clamp(point.x - cx, -rad, rad);
          const double dy = std::sqrt(std::max(0.0, rad * rad - dx * dx));
          point.y = (side == PinSide::kTop) ? (cy - dy) : (cy + dy);
        }
      }
      const bool hot = (interaction_.wiring.hover_pin.valid &&
                        interaction_.wiring.hover_pin.block_id == id &&
                        interaction_.wiring.hover_pin.pin_id == pin.id) ||
                       ((interaction_.pointer.drag_kind == DragKind::kWiring ||
                         interaction_.wiring.click_connect_active) &&
                        interaction_.wiring.wire_src.block_id == id &&
                        interaction_.wiring.wire_src.pin_id == pin.id);
      const localroute::Point outward = PinOutwardNormal(side);
      const double tx = -outward.y;
      const double ty = outward.x;
      const bool is_input = IsInputPinSide(side);
      QPointF chevron[3];
      if (is_input) {
        chevron[0] = QPointF(point.x + outward.x * chev_len + tx * chev_half_w,
                             point.y + outward.y * chev_len + ty * chev_half_w);
        chevron[1] = QPointF(point.x, point.y);
        chevron[2] = QPointF(point.x + outward.x * chev_len - tx * chev_half_w,
                             point.y + outward.y * chev_len - ty * chev_half_w);
      } else {
        chevron[0] =
            QPointF(point.x + tx * chev_half_w, point.y + ty * chev_half_w);
        chevron[1] = QPointF(point.x + outward.x * chev_len,
                             point.y + outward.y * chev_len);
        chevron[2] =
            QPointF(point.x - tx * chev_half_w, point.y - ty * chev_half_w);
      }
      painter->setBrush(Qt::NoBrush);
      painter->setPen(hot ? hot_chev_pen : port_chev_pen);
      painter->drawPolyline(chevron, 3);
    }

    // 2) Screen-constant/zoom-scaled soft drop shadow (7-layer spread, LOD
    // gated).
    if (zoom_ >= theme_config_.shadow_lod_min_zoom &&
        (!visual || visual->shadow_enabled) &&
        shape != BlockShape::kNarrowBar && !is_busbar && !borderless_power) {
      const double sh_scale = canvas::render::ComputeSoftShadowScale(zoom_);
      const double dx =
          canvas::render::kSoftShadowOffsetXPx * sh_scale * inv_zoom;
      const double dy =
          canvas::render::kSoftShadowOffsetYPx * sh_scale * inv_zoom;
      const bool accent = visual && visual->show_shadow_accent;
      const QColor custom_base = (visual && visual->shadow_color != 0)
                                     ? TokenColor(visual->shadow_color)
                                     : QColor(0, 0, 0, accent ? 24 : 12);
      painter->save();
      painter->setRenderHint(QPainter::Antialiasing, true);
      painter->setPen(Qt::NoPen);
      for (std::size_t li = 0; li < canvas::render::kSoftShadowLayers.size();
           ++li) {
        const canvas::render::SoftShadowLayer& layer =
            canvas::render::kSoftShadowLayers[li];
        const double sp = layer.spread_px * sh_scale * inv_zoom;
        QColor layer_col = custom_base;
        if (!(visual && visual->shadow_color != 0)) {
          layer_col.setAlpha(accent ? layer.accent_alpha : layer.normal_alpha);
        } else {
          const double scale =
              static_cast<double>(li + 1) /
              static_cast<double>(canvas::render::kSoftShadowLayers.size());
          layer_col.setAlpha(std::max(
              2, static_cast<int>(
                     std::lround(custom_base.alpha() * 0.45 * scale))));
        }
        painter->setBrush(layer_col);
        DrawOrientedBlockShape(
            painter, shape, rect.translated(dx, dy).adjusted(-sp, -sp, sp, sp),
            visual, false, theme_config_, false, true);
      }
      painter->restore();
    }

    // 3) Block body & border (cosmetic continuous width, sharp corners).
    const bool round_shape =
        shape == BlockShape::kPill || shape == BlockShape::kGainTriangle ||
        shape == BlockShape::kSumCircle || shape == BlockShape::kInBusElement ||
        shape == BlockShape::kOutBusElement;
    const bool rect_crisp = crisp_1px && border_width <= 1.05;
    painter->setRenderHint(QPainter::Antialiasing, round_shape || zoom_ < 1.0);
    const bool is_signal_bus_bar = shape == BlockShape::kNarrowBar && visual &&
                                   (visual->kind == BlockKind::kBusCreator ||
                                    visual->kind == BlockKind::kBusSelector);
    const bool is_solid_narrow_bar =
        shape == BlockShape::kNarrowBar && !is_signal_bus_bar;
    const bool use_snapped_rect =
        zoom_ >= 1.0 && !borderless_power &&
        (canvas::render::IsAxisAlignedRectBlockShape(shape) ||
         is_solid_narrow_bar);
    if (use_snapped_rect) {
      const QRectF screen_rect = QRectF(WorldToScreen(rect.topLeft()),
                                        WorldToScreen(rect.bottomRight()))
                                     .normalized();
      if (is_solid_narrow_bar) {
        const QColor bar_accent = (visual && visual->foreground_color != 0)
                                      ? TokenColor(visual->foreground_color)
                                      : TokenColor(theme_config_.block_border);
        canvas::render::DrawSnappedRectBlockBorder(
            *painter, screen_rect, zoom_, theme_config_.block_border_world_px,
            QBrush(bar_accent), bar_accent, bar_accent);
      } else {
        const QColor left_col =
            multi_domain ? DomainColor(visual->domain, true, theme_config_)
                         : fg;
        const QColor right_col =
            multi_domain
                ? DomainColor(visual->secondary_domain, true, theme_config_)
                : fg;
        const QBrush snapped_fill = ResolveDefaultBlockFillBrush(
            visual, shape, is_obstacle, screen_rect, obs_brush, block_brush);
        canvas::render::DrawSnappedRectBlockBorder(
            *painter, screen_rect, zoom_, theme_config_.block_border_world_px,
            snapped_fill, left_col, right_col);
        if (shape == BlockShape::kModelReference) {
          const QRectF inner = rect.adjusted(3.0, 3.0, -3.0, -3.0);
          if (inner.width() > 6.0 && inner.height() > 6.0) {
            painter->save();
            QPen inner_pen(fg, std::max(0.7, border_width * 0.75));
            inner_pen.setCosmetic(true);
            painter->setPen(inner_pen);
            painter->setBrush(Qt::NoBrush);
            painter->drawRect(inner);
            painter->restore();
          }
        }
      }
    } else if (multi_domain) {
      painter->setPen(Qt::NoPen);
      painter->setBrush(fill_brush);
      DrawOrientedBlockShape(painter, shape, rect, visual, rect_crisp,
                             theme_config_);
      const double mid_x = rect.center().x();
      painter->save();
      painter->setClipRect(QRectF(rect.left() - 2.0, rect.top() - 2.0,
                                  mid_x - rect.left() + 2.0,
                                  rect.height() + 4.0));
      QPen left_pen(DomainColor(visual->domain, true, theme_config_),
                    border_width);
      left_pen.setCosmetic(true);
      left_pen.setJoinStyle(Qt::MiterJoin);
      painter->setPen(left_pen);
      painter->setBrush(Qt::NoBrush);
      DrawOrientedBlockShape(painter, shape, rect, visual, rect_crisp,
                             theme_config_);
      painter->restore();

      painter->save();
      painter->setClipRect(QRectF(mid_x, rect.top() - 2.0,
                                  rect.right() - mid_x + 2.0,
                                  rect.height() + 4.0));
      QPen right_pen(DomainColor(visual->secondary_domain, true, theme_config_),
                     border_width);
      right_pen.setCosmetic(true);
      right_pen.setJoinStyle(Qt::MiterJoin);
      painter->setPen(right_pen);
      painter->setBrush(Qt::NoBrush);
      DrawOrientedBlockShape(painter, shape, rect, visual, rect_crisp,
                             theme_config_);
      painter->restore();
    } else if (!borderless_power) {
      painter->setPen(border_pen);
      painter->setBrush(fill_brush);
      DrawOrientedBlockShape(painter, shape, rect, visual, rect_crisp,
                             theme_config_, false, false, zoom_);
    }

    DrawBlockInnerGraphics(painter, block, visual, shape, rect, fg,
                           is_obstacle);
    if (is_phys_block) {
      DrawBlockPhysicalPorts(painter, id, block, visual, rect, fill_brush,
                             is_busbar, multi_domain, chev_scale, hot_chev_pen,
                             connected_pins);
    }
    DrawBlockSubsystemPreviewAndPorts(painter, id, block, visual, shape, rect);
    DrawBlockPostOverlays(painter, id, block, visual, rect, selected, hovered,
                          inv_zoom, chev_scale, comment_badge_font,
                          sample_badge_font, diag_badge_font, connected_pins);
    painter->restore();
  }

  if (!dynamic_pass) {
    DrawLayer3Annotations(painter, vp);
  }
}
