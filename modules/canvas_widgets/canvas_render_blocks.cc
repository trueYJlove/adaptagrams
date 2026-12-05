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

using namespace canvas_geometry;
using namespace canvas_render_internal;

void CanvasWidget::DrawLayer3BlocksAndAnnotations(QPainter* painter,
                                                  const localroute::Rect& vp) {
  const auto& view = ActiveView();
  const bool mid_detail = zoom_ >= 0.15 && zoom_ < 0.35;
  const bool low_detail = zoom_ < 0.15;
  const bool crisp_1px = std::abs(zoom_ - 1.0) < 1e-4 &&
                         devicePixelRatioF() <= 1.01;
  const double inv_zoom = 1.0 / std::max(zoom_, 0.05);

  const std::vector<localroute::Id> raw_vis_ids = view.QueryBlocks(vp);
  std::vector<localroute::Id> vis_ids;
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
  visible_block_count_ = vis_ids.size();

  const double border_width =
      std::max(theme_config_.block_border_world_px, inv_zoom);
  const QBrush block_brush(TokenColor(theme_config_.block_fill));
  const QBrush obs_brush(QColor(255, 243, 232));
  const QBrush low_block_brush(QColor(186, 200, 218));
  const QFont default_body_font(QStringLiteral("Arial"), 10);
  const QFont default_name_font(QStringLiteral("Arial"), 9);
  const QFontMetricsF default_name_fm(default_name_font);
  const QFont sample_badge_font(QStringLiteral("Arial"), 7);
  const QFont diag_badge_font(QStringLiteral("Arial"), 7, QFont::Bold);
  const QFont comment_badge_font(QStringLiteral("Consolas"), 8, QFont::Bold);
  const double chev_scale = 1.0 / std::clamp(zoom_, 0.65, 1.0);
  const double chev_len = 5.5 * chev_scale;
  const double chev_half_w = 5.5 * chev_scale;

  QPen port_chev_pen(TokenColor(theme_config_.block_border),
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
      const bool selected = selected_blocks_.count(id) != 0;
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
    const BlockShape shape =
        visual ? visual->shape : BlockShape::kStandardRect;
    const bool is_busbar =
        shape == BlockShape::kBusbar ||
        (visual && visual->kind == BlockKind::kBusbar);
    const bool borderless_power =
        visual && canvas::render::IsBorderlessPowerGridSymbol(visual->type_id);
    const bool selected = selected_blocks_.count(id) != 0;
    const bool hovered = (id == hover_name_revealed_block_id_);
    const bool is_obstacle = block.pins.empty() && !is_busbar;
    const QRectF rect(block.rect.l, block.rect.t, block.rect.r - block.rect.l,
                      block.rect.b - block.rect.t);

    QColor fg = TokenColor(theme_config_.block_border);
    if (visual && visual->foreground_color != 0) {
      fg = TokenColor(visual->foreground_color);
    } else if (physical_domains_color_enabled_ && visual &&
               visual->domain != PhysicalDomain::kNone) {
      fg = DomainColor(visual->domain, true, theme_config_);
    } else if (is_obstacle) {
      fg = QColor(180, 95, 40);
    }
    QPen border_pen(fg, border_width);
    border_pen.setJoinStyle(Qt::MiterJoin);
    const QBrush fill_brush =
        visual && visual->fill_color != 0
            ? QBrush(TokenColor(visual->fill_color))
            : (is_obstacle ? obs_brush : block_brush);

    if (mid_detail) {
      painter->setRenderHint(QPainter::Antialiasing, borderless_power);
      if (borderless_power) {
        const QFont mid_font(QStringLiteral("Arial"), 8);
        canvas::render::DrawBlockVectorSymbol(*painter, *visual, rect, fg,
                                              mid_font, is_obstacle,
                                              theme_config_);
      } else {
        painter->setPen(border_pen);
        painter->setBrush(fill_brush);
        DrawOrientedBlockShape(painter, shape, rect, visual, false,
                               theme_config_);
      }
      painter->restore();
      continue;
    }

    // 1) Draw unconnected port '>' BEFORE block rectangle so the opaque block
    //    fill cleanly clips the inward half.
    const auto connected_it = connected_pins_by_block_.find(id);
    const std::vector<localroute::Id>* connected_pins =
        connected_it == connected_pins_by_block_.end()
            ? nullptr
            : &connected_it->second;
    const bool is_phys_block =
        visual && (visual->domain != PhysicalDomain::kNone ||
                   visual->kind == BlockKind::kPhysicalComponent || is_busbar);
    const bool multi_domain =
        is_phys_block && physical_domains_color_enabled_ &&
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
      const bool is_phys_sig =
          visual && ps_it != visual->physical_signal_pins.end() && ps_it->second;
      if (is_phys_block && !is_phys_sig) {
        continue;  // Unconnected physical conserving boxes draw after block body.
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
      const bool hot =
          (hover_pin_.valid && hover_pin_.block_id == id &&
           hover_pin_.pin_id == pin.id) ||
          ((drag_kind_ == DragKind::kWiring || click_connect_active_) &&
           wire_src_.block_id == id && wire_src_.pin_id == pin.id);
      const localroute::Point outward = PinOutwardNormal(side);
      const double tx = -outward.y;
      const double ty = outward.x;
      const bool is_input = IsInputPinSide(side);
      QPointF chevron[3];
      if (is_input) {
        chevron[0] =
            QPointF(point.x + outward.x * chev_len + tx * chev_half_w,
                    point.y + outward.y * chev_len + ty * chev_half_w);
        chevron[1] = QPointF(point.x, point.y);
        chevron[2] =
            QPointF(point.x + outward.x * chev_len - tx * chev_half_w,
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

    // 2) Subtle modern light-theme drop shadow (2-pass soft spread, LOD & theme gated).
    if (modern_theme_enabled_ && zoom_ >= theme_config_.shadow_lod_min_zoom &&
        visual && visual->shadow_enabled && shape != BlockShape::kNarrowBar &&
        !is_busbar && !borderless_power) {
      painter->setPen(Qt::NoPen);
      const int base_alpha = visual->show_shadow_accent ? 36 : 16;
      painter->setBrush(QColor(0, 0, 0, base_alpha));
      DrawOrientedBlockShape(painter, shape, rect.translated(2.0, 3.0), visual,
                             false, theme_config_);
      painter->setBrush(QColor(0, 0, 0, base_alpha + 10));
      DrawOrientedBlockShape(painter, shape, rect.translated(1.0, 1.5), visual,
                             false, theme_config_);
    }

    // 3) Block body & border (crisp 1px at zoom=1.0 for rect shapes).
    const bool round_shape =
        shape == BlockShape::kPill || shape == BlockShape::kGainTriangle ||
        shape == BlockShape::kSumCircle ||
        (visual && (visual->quarter_turns % 4) != 0);
    painter->setRenderHint(QPainter::Antialiasing,
                           round_shape || !crisp_1px);
    if (multi_domain) {
      painter->setPen(Qt::NoPen);
      painter->setBrush(fill_brush);
      DrawOrientedBlockShape(painter, shape, rect, visual, crisp_1px,
                             theme_config_);
      const double mid_x = rect.center().x();
      painter->save();
      painter->setClipRect(QRectF(rect.left() - 2.0, rect.top() - 2.0,
                                  mid_x - rect.left() + 2.0,
                                  rect.height() + 4.0));
      QPen left_pen(DomainColor(visual->domain, true, theme_config_),
                    border_width);
      left_pen.setJoinStyle(Qt::MiterJoin);
      painter->setPen(left_pen);
      painter->setBrush(Qt::NoBrush);
      DrawOrientedBlockShape(painter, shape, rect, visual, crisp_1px,
                             theme_config_);
      painter->restore();

      painter->save();
      painter->setClipRect(QRectF(mid_x, rect.top() - 2.0,
                                  rect.right() - mid_x + 2.0,
                                  rect.height() + 4.0));
      QPen right_pen(
          DomainColor(visual->secondary_domain, true, theme_config_),
          border_width);
      right_pen.setJoinStyle(Qt::MiterJoin);
      painter->setPen(right_pen);
      painter->setBrush(Qt::NoBrush);
      DrawOrientedBlockShape(painter, shape, rect, visual, crisp_1px,
                             theme_config_);
      painter->restore();
    } else if (!borderless_power) {
      painter->setPen(border_pen);
      painter->setBrush(fill_brush);
      DrawOrientedBlockShape(painter, shape, rect, visual, crisp_1px,
                             theme_config_);
    }

    // 4) Shape-specific inner graphics & labels (LOD guarded).
    painter->setRenderHint(QPainter::Antialiasing, true);
    QFont body_font(
        visual && !visual->font_family.empty()
            ? QString::fromUtf8(visual->font_family.c_str())
            : QStringLiteral("Arial"),
        visual && visual->font_size > 0 ? visual->font_size : 10);
    painter->setFont(body_font);
    const bool text_visible =
        zoom_ * body_font.pointSizeF() >= theme_config_.text_lod_screen_px;
    const bool symbol_visible =
        text_visible ||
        (visual && visual->kind == BlockKind::kPhysicalComponent &&
         zoom_ >= theme_config_.icon_lod_zoom);

    if (visual && symbol_visible) {
      painter->setPen(fg);
      if (shape == BlockShape::kPill) {
        const QString port_num =
            visual->main_parameter.empty()
                ? QStringLiteral("1")
                : QString::fromUtf8(visual->main_parameter.c_str());
        painter->drawText(rect, Qt::AlignCenter, port_num);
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
          param = canvas::render::FormatBlockFaceParameter(
              *visual, body_font, std::max(0.0, text_rect.width() - 4.0));
        }
        painter->drawText(text_rect, Qt::AlignCenter, param);
      } else if (shape == BlockShape::kSumCircle &&
                 visual->kind == BlockKind::kPhysicalComponent) {
        canvas::render::DrawBlockVectorSymbol(*painter, *visual, rect, fg,
                                              body_font, is_obstacle,
                                              theme_config_);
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
          painter->drawText(QRectF(sp.x() - 7.0, sp.y() - 7.0, 14.0, 14.0),
                            Qt::AlignCenter, QString(ch));
        }
      } else if (shape == BlockShape::kGoto || shape == BlockShape::kFrom) {
        const QString raw_tag = QString::fromUtf8(
            visual->tag.empty() ? visual->main_parameter.c_str()
                                : visual->tag.c_str());
        const QString bracketed = QString("[%1]").arg(raw_tag);
        const QFontMetricsF fm(body_font);
        const double avail_w = std::max(0.0, rect.width() - 8.0);
        const QString drawn_tag =
            (fm.horizontalAdvance(bracketed) > avail_w &&
             !visual->overflow_placeholder.empty())
                ? QString::fromUtf8(visual->overflow_placeholder.data(),
                                    static_cast<int>(
                                        visual->overflow_placeholder.size()))
                : bracketed;
        painter->drawText(rect.adjusted(4, 2, -4, -2), Qt::AlignCenter,
                          drawn_tag);
      } else if (shape == BlockShape::kInBusElement ||
                 shape == BlockShape::kOutBusElement) {
        QString port_part = QStringLiteral("Bus");
        QString elem_part = QStringLiteral("sig");
        if (!visual->port_labels.empty()) {
          port_part = QString::fromUtf8(visual->port_labels.front().port_name.c_str());
          elem_part =
              QString::fromUtf8(visual->port_labels.front().element_name.c_str());
        } else if (!visual->main_parameter.empty()) {
          const QString full =
              QString::fromUtf8(visual->main_parameter.c_str());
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
        const QRectF text_rect =
            shape == BlockShape::kInBusElement
                ? rect.adjusted(9.0, 2.0, -4.0, -2.0)
                : rect.adjusted(4.0, 2.0, -9.0, -2.0);
        const QString elided =
            QFontMetricsF(body_font).elidedText(text, Qt::ElideRight,
                                                text_rect.width());
        painter->drawText(text_rect, Qt::AlignCenter, elided);
      } else if (shape == BlockShape::kSubsystem ||
                 shape == BlockShape::kModelReference) {
        // Inward port labels along all 4 sides with elision.
        QFont pf = body_font;
        pf.setPointSize(std::max(7, body_font.pointSize() - 1));
        painter->setFont(pf);
        const QFontMetricsF fm(pf);
        for (const localroute::Pin& pin : block.pins) {
          const localroute::Point point = PinPos(block, pin.id);
          const PinSide side = ClassifyPinSide(pin);
          QString label;
          const auto label_it = std::find_if(
              visual->port_labels.begin(), visual->port_labels.end(),
              [&](const PortElementLabel& v) { return v.pin_id == pin.id; });
          if (label_it != visual->port_labels.end() &&
              !label_it->port_name.empty()) {
            label = QString::fromUtf8(label_it->port_name.c_str());
          } else {
            label = side == PinSide::kLeft || side == PinSide::kTop
                        ? QString("In%1").arg(pin.id % 100 + 1)
                        : QString("Out%1").arg(pin.id % 100 + 1);
          }
          const QString elided =
              fm.elidedText(label, Qt::ElideRight, std::max(14.0, rect.width() * 0.42));
          if (side == PinSide::kLeft) {
            painter->drawText(QRectF(point.x + 4.0, point.y - 7.0,
                                     rect.width() * 0.44, 14.0),
                              Qt::AlignLeft | Qt::AlignVCenter, elided);
          } else if (side == PinSide::kRight) {
            painter->drawText(QRectF(point.x - rect.width() * 0.44 - 4.0,
                                     point.y - 7.0, rect.width() * 0.44, 14.0),
                              Qt::AlignRight | Qt::AlignVCenter, elided);
          } else if (side == PinSide::kTop) {
            painter->drawText(QRectF(point.x - 18.0, point.y + 3.0, 36.0, 14.0),
                              Qt::AlignHCenter | Qt::AlignTop, elided);
          } else {
            painter->drawText(QRectF(point.x - 18.0, point.y - 16.0, 36.0, 14.0),
                              Qt::AlignHCenter | Qt::AlignBottom, elided);
          }
        }
        painter->setFont(body_font);
      } else if (shape == BlockShape::kStandardRect) {
        canvas::render::DrawBlockVectorSymbol(*painter, *visual, rect, fg,
                                              body_font, is_obstacle,
                                              theme_config_);
      }
    }

    // 4b) Physical conserving ports & busbar solder dots (after internal vector
    //     symbols so terminal stubs never draw over unconnected hollow squares).
    if (is_phys_block) {
      painter->setRenderHint(QPainter::Antialiasing, is_busbar);
      const double half = 3.0 * chev_scale;
      const int bus_turns = visual ? ((visual->quarter_turns % 4) + 4) % 4 : 0;
      const bool vert_bus =
          (rect.height() > rect.width() + 1e-6) ||
          (std::abs(rect.height() - rect.width()) <= 1e-6 &&
           (bus_turns % 2) != 0);
      for (const localroute::Pin& pin : block.pins) {
        const bool connected =
            connected_pins &&
            std::find(connected_pins->begin(), connected_pins->end(), pin.id) !=
                connected_pins->end();
        const localroute::Point point = PinPos(block, pin.id);
        const bool hot =
            (hover_pin_.valid && hover_pin_.block_id == id &&
             hover_pin_.pin_id == pin.id) ||
            ((drag_kind_ == DragKind::kWiring || click_connect_active_) &&
             wire_src_.block_id == id && wire_src_.pin_id == pin.id);
        if (is_busbar) {
          if (connected) {
            const QPointF center_pt =
                vert_bus ? QPointF(rect.center().x(), point.y)
                         : QPointF(point.x, rect.center().y());
            const QColor bus_col =
                canvas::render::ResolveBusbarColor(visual, theme_config_);
            QPen stem_pen(bus_col, 1.5, Qt::SolidLine, Qt::FlatCap);
            stem_pen.setCosmetic(true);
            painter->setPen(stem_pen);
            painter->drawLine(QPointF(point.x, point.y), center_pt);
            painter->setPen(Qt::NoPen);
            painter->setBrush(bus_col);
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
        const PhysicalDomain pin_dom =
            (multi_domain && pin.x > 0.5) ? visual->secondary_domain
                                          : visual->domain;
        const QColor pin_col =
            (visual && visual->foreground_color != 0)
                ? TokenColor(visual->foreground_color)
                : DomainColor(pin_dom, physical_domains_color_enabled_,
                              theme_config_);
        QPen physical_pen(pin_col, std::max(1.2, 1.5 * zoom_));
        physical_pen.setCosmetic(true);
        painter->setPen(hot ? hot_chev_pen : physical_pen);
        painter->setBrush(fill_brush);
        painter->drawRect(
            QRectF(point.x - half, point.y - half, 2.0 * half, 2.0 * half));
      }
    }

    // 5) Subsystem Content Preview (7 suppression rules + offscreen HiDPI QPixmap cache).
    if (visual &&
        canvas::core::ShouldRenderContentPreview(
            *visual, rect.width(), rect.height(), zoom_,
            static_cast<int>(navigation_stack_.size()), modern_theme_enabled_,
            theme_config_)) {
      const double dpr = std::max(1.0, devicePixelRatioF());
      auto preview_it = content_preview_cache_.find(id);
      if (preview_it == content_preview_cache_.end() ||
          std::abs(preview_it->second.dpr - dpr) > 1e-3 ||
          preview_it->second.version != content_preview_version_) {
        ContentPreviewEntry entry{
            BuildContentPreviewPixmap(*visual, dpr, theme_config_), dpr,
            content_preview_version_};
        preview_it =
            content_preview_cache_.insert_or_assign(id, std::move(entry)).first;
      }
      const double inset = theme_config_.content_preview_inset_px;
      const QRectF preview_rect =
          rect.adjusted(inset + 14.0, inset + 4.0, -(inset + 14.0), -inset - 4.0);
      if (preview_rect.width() > 6.0 && preview_rect.height() > 6.0) {
        painter->save();
        painter->setClipRect(preview_rect);
        painter->setOpacity(0.75);
        painter->drawPixmap(preview_rect, preview_it->second.pixmap,
                            QRectF(preview_it->second.pixmap.rect()));
        painter->restore();
      }
    }

    // 5b) Subsystem 4-mode Port Labels inside block edges.
    if (shape == BlockShape::kSubsystem &&
        (!visual || visual->port_label_mode != PortLabelMode::kNone) &&
        zoom_ >= 0.35) {
      const PortLabelMode pl_mode =
          visual ? visual->port_label_mode : PortLabelMode::kFromPortIcon;
      QFont port_lbl_font = painter->font();
      port_lbl_font.setPointSize(8);
      painter->setFont(port_lbl_font);
      painter->setPen(QColor(51, 65, 85));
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
        if (p.dirs & localroute::kLeft) {
          painter->drawText(QRectF(rect.left() + 4.0, pp.y - 8.0,
                                   std::max(16.0, rect.width() * 0.45), 16.0),
                            Qt::AlignLeft | Qt::AlignVCenter, pl_text);
        } else if (p.dirs & localroute::kRight) {
          painter->drawText(
              QRectF(rect.right() - std::max(16.0, rect.width() * 0.45) - 4.0,
                     pp.y - 8.0, std::max(16.0, rect.width() * 0.45), 16.0),
              Qt::AlignRight | Qt::AlignVCenter, pl_text);
        } else if (p.dirs & localroute::kUp) {
          painter->drawText(QRectF(pp.x - 24.0, rect.top() + 3.0, 48.0, 14.0),
                            Qt::AlignCenter, pl_text);
        } else {
          painter->drawText(
              QRectF(pp.x - 24.0, rect.bottom() - 17.0, 48.0, 14.0),
              Qt::AlignCenter, pl_text);
        }
      }
    }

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
      painter->drawText(
          QRectF(rect.left() + 2.0, rect.top() + 1.0, 28.0,
                 theme_config_.comment_badge_px),
          Qt::AlignLeft | Qt::AlignVCenter, QStringLiteral("/* */"));
    }

    // 7) Auto-Hide Block Name (HideAutomaticName lifecycle, 4-side support).
    if (canvas_model_.BlockShouldShowName(id, hovered, selected) &&
        zoom_ * 11.0 >= theme_config_.text_lod_screen_px) {
      const bool custom_font = visual && !visual->font_family.empty();
      if (custom_font) {
        QFont nf = body_font;
        nf.setPointSize(9);
        painter->setFont(nf);
      } else {
        painter->setFont(default_name_font);
      }
      painter->setPen(TokenColor(theme_config_.block_border));
      const QString name_text = QString::fromUtf8(visual->name.c_str());
      const double adv =
          custom_font ? QFontMetricsF(painter->font()).horizontalAdvance(name_text)
                      : default_name_fm.horizontalAdvance(name_text);
      const double fh =
          custom_font ? QFontMetricsF(painter->font()).height()
                      : default_name_fm.height();
      const double tw = std::max(12.0, adv) + 8.0;
      const double th = std::max(12.0, fh) + 4.0;
      const double cx = rect.center().x();
      const double cy = rect.center().y();
      QRectF name_rect;
      int align = Qt::AlignCenter;
      switch (visual->name_placement) {
        case NamePlacement::kAbove:
          name_rect = QRectF(cx - tw * 0.5, rect.top() - th - 2.0, tw, th);
          break;
        case NamePlacement::kBelow:
          name_rect = QRectF(cx - tw * 0.5, rect.bottom() + 2.0, tw, th);
          break;
        case NamePlacement::kLeft:
          name_rect = QRectF(rect.left() - tw - 4.0, cy - th * 0.5, tw, th);
          align = Qt::AlignRight | Qt::AlignVCenter;
          break;
        case NamePlacement::kRight:
          name_rect = QRectF(rect.right() + 4.0, cy - th * 0.5, tw, th);
          align = Qt::AlignLeft | Qt::AlignVCenter;
          break;
      }
      painter->drawText(name_rect, align, name_text);
    }

    // 8) Block Sample Time / Edit-Time Diagnostics badges.
    if (visual && compilation_visual_preview_enabled_ &&
        sample_time_text_preview_enabled_ && !visual->sample_time.empty()) {
      const QRectF badge(rect.right() - 26.0, rect.top() - 12.0, 26.0, 11.0);
      painter->setPen(Qt::NoPen);
      painter->setBrush(
          SampleTimeBadgeColor(visual->sample_time, theme_config_));
      painter->drawRoundedRect(badge, 2.0, 2.0);
      painter->setPen(Qt::white);
      painter->setFont(sample_badge_font);
      painter->drawText(badge, Qt::AlignCenter,
                        QString::fromUtf8(visual->sample_time.c_str()));
    }
    const bool preview_warning =
        compilation_visual_preview_enabled_ && (id % 13 == 0);
    const bool has_diag_err = visual && visual->edit_time_error;
    const bool has_diag_warn =
        (visual && visual->edit_time_warning) || preview_warning;
    if (edit_time_diagnostics_enabled_ &&
        !(visual && visual->edit_time_suppressed) &&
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
        const QPointF tri[] = {
            QPointF(icon_r.center().x(), icon_r.top()),
            QPointF(icon_r.right(), icon_r.bottom()),
            QPointF(icon_r.left(), icon_r.bottom())};
        painter->drawPolygon(tri, 3);
      }
      painter->setPen(Qt::white);
      painter->setFont(diag_badge_font);
      painter->drawText(icon_r, Qt::AlignCenter, QStringLiteral("!"));
      badge_hit_rects_.push_back(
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
      const bool hot =
          (hover_pin_.valid && hover_pin_.block_id == id &&
           hover_pin_.pin_id == pin.id) ||
          ((drag_kind_ == DragKind::kWiring || click_connect_active_) &&
           wire_src_.block_id == id && wire_src_.pin_id == pin.id);
      if (hot) {
        const localroute::Point point = PinPos(block, pin.id);
        painter->setPen(QPen(Qt::white, 1.4 * inv_zoom));
        painter->setBrush(QColor(0, 158, 96));
        const double radius = 4.2 * chev_scale;
        painter->drawEllipse(QPointF(point.x, point.y), radius, radius);
      }
    }
    painter->restore();
  }

  DrawLayer3Annotations(painter, vp);
}
