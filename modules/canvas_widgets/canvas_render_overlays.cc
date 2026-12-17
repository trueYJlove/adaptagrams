// Layer 4 interactive previews, Layer 5 screen overlays, minimap, and HUD.
// Draws snap guides, rubber-band marquee, minimap cache, and metrics HUD.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QCursor>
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

void CanvasWidget::DrawLayer4Previews(QPainter* painter) {
  const double inv_zoom = 1.0 / std::max(zoom_, 0.05);
  const auto& all_blocks = ActiveView().all_blocks();

  if (interaction_.pointer.drag_kind == DragKind::kLinkAnnotation) {
    if (const auto* link = Gesture<AnnotationLinkSession>()) {
      painter->save();
      painter->setPen(QPen(TokenColor(theme_config_.reference), 1.5 * inv_zoom,
                           Qt::DashLine));
      painter->drawLine(link->start, link->pointer);
      painter->restore();
    }
  }

  // Smart Guides (edge/centerline & equal-spacing guides).
  if (!interaction_.block_drag.active_guides.empty()) {
    painter->setRenderHint(QPainter::Antialiasing, false);
    QPen guide_pen(TokenColor(theme_config_.smart_guide),
                   theme_config_.smart_guide_width_px, Qt::DashLine);
    guide_pen.setCosmetic(true);
    painter->setPen(guide_pen);
    for (const SmartGuideLine& g : interaction_.block_drag.active_guides) {
      if (g.is_vertical) {
        painter->drawLine(QPointF(g.coord, g.span0), QPointF(g.coord, g.span1));
      } else {
        painter->drawLine(QPointF(g.span0, g.coord), QPointF(g.span1, g.coord));
      }
      if (g.is_equal_spacing) {
        const double tick = 4.0 * inv_zoom;
        if (g.is_vertical) {
          painter->drawLine(QPointF(g.coord - tick, g.span0),
                            QPointF(g.coord + tick, g.span0));
          painter->drawLine(QPointF(g.coord - tick, g.span1),
                            QPointF(g.coord + tick, g.span1));
        } else {
          painter->drawLine(QPointF(g.span0, g.coord - tick),
                            QPointF(g.span0, g.coord + tick));
          painter->drawLine(QPointF(g.span1, g.coord - tick),
                            QPointF(g.span1, g.coord + tick));
        }
      }
    }
  }

  // Compatible port indicators during click-to-connect OR when a single control
  // signal wire is selected at high detail (Branch Gesture #4). Physical wires
  // require dragging from a port (or Ctrl+Click) and never highlight unrelated
  // physical ports on selection.
  std::vector<PinHit> active_compat_targets;
  PinHit active_compat_src;
  localroute::Id sel_cid = 0;
  if (zoom_ >= 0.35 && interaction_.wiring.click_connect_active) {
    active_compat_targets = interaction_.wiring.compatible_port_targets;
    active_compat_src = interaction_.wiring.click_connect_src;
  } else if (zoom_ >= 0.35 && interaction_.pointer.drag_kind ==
                                  DragKind::kDragDanglingEndpoint) {
    active_compat_targets = interaction_.wiring.compatible_port_targets;
    active_compat_src = interaction_.wiring.wire_src;
  } else if (zoom_ >= 0.35 &&
             interaction_.pointer.drag_kind == DragKind::kNone &&
             AreHighlightedConnsSingleNet(&sel_cid)) {
    const CanvasSignalState* sel_sig = canvas_model_.FindSignal(sel_cid);
    const bool is_phys_sig = sel_sig && sel_sig->type == SignalType::kPhysical;
    const auto& all_conns = ActiveView().all_conns();
    const auto cit = all_conns.find(sel_cid);
    if (!is_phys_sig && cit != all_conns.end() &&
        all_blocks.count(cit->second.src)) {
      active_compat_src = {
          true, cit->second.src, cit->second.sp,
          PinPos(all_blocks.at(cit->second.src), cit->second.sp)};
      active_compat_targets = CollectCompatiblePortTargets(active_compat_src);
    }
  }
  if (!active_compat_targets.empty() && active_compat_targets.size() <= 256) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    QPen compat_pen(TokenColor(theme_config_.reference), 2.2, Qt::SolidLine,
                    Qt::RoundCap, Qt::MiterJoin);
    compat_pen.setCosmetic(true);
    painter->setPen(compat_pen);
    painter->setBrush(Qt::NoBrush);
    const double cs = 6.0 * inv_zoom;
    const double hs = 4.0 * inv_zoom;
    for (const PinHit& hit : active_compat_targets) {
      if (EffectivePinDomain(hit.block_id, hit.pin_id) !=
          PhysicalDomain::kNone) {
        painter->drawRect(QRectF(hit.world_pos.x - hs, hit.world_pos.y - hs,
                                 2.0 * hs, 2.0 * hs));
        continue;
      }
      const auto bit = all_blocks.find(hit.block_id);
      if (bit == all_blocks.end()) continue;
      for (const localroute::Pin& p : bit->second.pins) {
        if (p.id != hit.pin_id) continue;
        const PinSide side = ClassifyPinSide(p);
        const localroute::Point out = PinOutwardNormal(side);
        const double tx = -out.y;
        const double ty = out.x;
        const bool is_in = IsInputPinSide(side);
        QPointF chev[3];
        if (is_in) {
          chev[0] = QPointF(hit.world_pos.x + out.x * cs + tx * cs,
                            hit.world_pos.y + out.y * cs + ty * cs);
          chev[1] = QPointF(hit.world_pos.x, hit.world_pos.y);
          chev[2] = QPointF(hit.world_pos.x + out.x * cs - tx * cs,
                            hit.world_pos.y + out.y * cs - ty * cs);
        } else {
          chev[0] =
              QPointF(hit.world_pos.x + tx * cs, hit.world_pos.y + ty * cs);
          chev[1] = QPointF(hit.world_pos.x + out.x * cs,
                            hit.world_pos.y + out.y * cs);
          chev[2] =
              QPointF(hit.world_pos.x - tx * cs, hit.world_pos.y - ty * cs);
        }
        painter->drawPolyline(chev, 3);
      }
    }
  }
  if (zoom_ >= 0.35 && interaction_.wiring.click_connect_active &&
      !interaction_.wiring.compatible_dangling_targets.empty()) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    QPen d_pen(TokenColor(theme_config_.reference), 2.2);
    d_pen.setCosmetic(true);
    painter->setPen(d_pen);
    painter->setBrush(Qt::NoBrush);
    const double dr = 5.5 * inv_zoom;
    for (const localroute::Point& d_hit :
         interaction_.wiring.compatible_dangling_targets) {
      painter->drawEllipse(QPointF(d_hit.x, d_hit.y), dr, dr);
    }
  }
  if (interaction_.wiring.click_connect_active &&
      interaction_.wiring.click_connect_src.valid &&
      interaction_.wiring.hover_pin.valid &&
      ArePinsCompatible(interaction_.wiring.click_connect_src,
                        interaction_.wiring.hover_pin)) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    QPen prev_pen(TokenColor(theme_config_.port_preview), 2.0, Qt::SolidLine);
    prev_pen.setCosmetic(true);
    painter->setPen(prev_pen);
    const QPointF p0(interaction_.wiring.click_connect_src.world_pos.x,
                     interaction_.wiring.click_connect_src.world_pos.y);
    const QPointF p1(interaction_.wiring.hover_pin.world_pos.x,
                     interaction_.wiring.hover_pin.world_pos.y);
    const QPointF mid((p0.x() + p1.x()) * 0.5, p0.y());
    const QPointF mid2((p0.x() + p1.x()) * 0.5, p1.y());
    painter->drawLine(p0, mid);
    painter->drawLine(mid, mid2);
    painter->drawLine(mid2, p1);
  }

  // Interactive drag wiring / endpoint reattach / dangling endpoint reconnect
  // preview.
  if (interaction_.pointer.drag_kind == DragKind::kWiring ||
      interaction_.pointer.drag_kind == DragKind::kReattachEndpoint ||
      interaction_.pointer.drag_kind == DragKind::kDragDanglingEndpoint) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    // A reattach preview only snaps to pins accepted by ResolveReattachHit.
    const bool compat_ok =
        interaction_.pointer.drag_kind == DragKind::kReattachEndpoint ||
        interaction_.wiring.hover_busbar_target.valid ||
        !interaction_.wiring.hover_pin.valid ||
        ArePinsCompatible(interaction_.wiring.wire_src,
                          interaction_.wiring.hover_pin);
    QColor col = (interaction_.wiring.hover_pin.valid ||
                  interaction_.wiring.hover_busbar_target.valid)
                     ? (compat_ok ? QColor(0, 168, 107)
                                  : TokenColor(theme_config_.dangling_signal))
                     : TokenColor(theme_config_.port_preview);
    QPen wire_pen(col, 2.0, compat_ok ? Qt::SolidLine : Qt::DashLine);
    wire_pen.setCosmetic(true);
    painter->setPen(wire_pen);
    const QPointF mid((interaction_.pointer.drag_start_world.x() +
                       interaction_.pointer.drag_current_world.x()) *
                          0.5,
                      interaction_.pointer.drag_start_world.y());
    const QPointF mid2((interaction_.pointer.drag_start_world.x() +
                        interaction_.pointer.drag_current_world.x()) *
                           0.5,
                       interaction_.pointer.drag_current_world.y());
    painter->drawLine(interaction_.pointer.drag_start_world, mid);
    painter->drawLine(mid, mid2);
    painter->drawLine(mid2, interaction_.pointer.drag_current_world);

    if (interaction_.wiring.hover_branch_target.valid) {
      painter->setPen(QPen(Qt::white, 1.5 * inv_zoom));
      painter->setBrush(TokenColor(theme_config_.reference));
      painter->drawEllipse(
          QPointF(interaction_.wiring.hover_branch_target.point.x,
                  interaction_.wiring.hover_branch_target.point.y),
          4.5 * inv_zoom, 4.5 * inv_zoom);
    }
    if (interaction_.wiring.hover_busbar_target.valid) {
      painter->setPen(QPen(Qt::white, 1.5 * inv_zoom));
      painter->setBrush(QColor(0, 168, 107));
      painter->drawEllipse(
          QPointF(interaction_.wiring.hover_busbar_target.world_pos.x,
                  interaction_.wiring.hover_busbar_target.world_pos.y),
          4.5 * inv_zoom, 4.5 * inv_zoom);
    }
  }

  // Near-block preconnect preview (light blue bridge).
  if (interaction_.block_drag.preconnect_preview.active) {
    painter->setRenderHint(QPainter::Antialiasing, true);
    QPen pre_pen(TokenColor(theme_config_.port_preview), 2.2, Qt::DashLine);
    pre_pen.setCosmetic(true);
    painter->setPen(pre_pen);
    painter->drawLine(
        QPointF(interaction_.block_drag.preconnect_preview.p_moving.x,
                interaction_.block_drag.preconnect_preview.p_moving.y),
        QPointF(interaction_.block_drag.preconnect_preview.p_peer.x,
                interaction_.block_drag.preconnect_preview.p_peer.y));
  }

  // Multi-input dynamic '+' block highlight + new port number preview.
  if (interaction_.wiring.dynamic_plus_block_id != 0 &&
      all_blocks.count(interaction_.wiring.dynamic_plus_block_id)) {
    const localroute::Rect& r =
        all_blocks.at(interaction_.wiring.dynamic_plus_block_id).rect;
    QPen dp_pen(TokenColor(theme_config_.reference), 2.2);
    dp_pen.setCosmetic(true);
    painter->setPen(dp_pen);
    painter->setBrush(QColor(51, 153, 255, 25));
    painter->drawRect(QRectF(r.l, r.t, r.r - r.l, r.b - r.t));
  }

  // Drag-and-drop ghost preview.
  if (interaction_.wiring.has_drop_ghost) {
    const bool is_signal_bus_bar =
        interaction_.wiring.drop_ghost_tmpl.shape == BlockShape::kNarrowBar &&
        (interaction_.wiring.drop_ghost_tmpl.kind == BlockKind::kBusCreator ||
         interaction_.wiring.drop_ghost_tmpl.kind == BlockKind::kBusSelector);
    const bool preserve_exact =
        interaction_.wiring.drop_ghost_tmpl.shape == BlockShape::kBusbar ||
        interaction_.wiring.drop_ghost_tmpl.kind == BlockKind::kBusbar ||
        interaction_.wiring.drop_ghost_tmpl.type_id.startsWith(
            QStringLiteral("builtin.power."));
    double gw =
        interaction_.wiring.drop_ghost_tmpl.shape == BlockShape::kNarrowBar
            ? (theme_config_.mux_bar_world_width_px +
               (is_signal_bus_bar ? 2.0 : 0.0))
            : (preserve_exact
                   ? interaction_.wiring.drop_ghost_tmpl.width
                   : std::max(
                         interaction_.wiring.drop_ghost_tmpl.width,
                         std::max(
                             interaction_.wiring.drop_ghost_tmpl.top_pins,
                             interaction_.wiring.drop_ghost_tmpl.bottom_pins) *
                                 24.0 +
                             20.0));
    double gh =
        preserve_exact
            ? interaction_.wiring.drop_ghost_tmpl.height
            : std::max(
                  interaction_.wiring.drop_ghost_tmpl.height,
                  std::max(interaction_.wiring.drop_ghost_tmpl.left_pins,
                           interaction_.wiring.drop_ghost_tmpl.right_pins) *
                          20.0 +
                      16.0);
    if (interaction_.wiring.drop_ghost_tmpl.shape == BlockShape::kSumCircle &&
        !preserve_exact) {
      const double side = std::max(gw, gh);
      gw = side;
      gh = side;
    }
    const QRectF ghost(interaction_.wiring.drop_ghost_world.x() - gw * 0.5,
                       interaction_.wiring.drop_ghost_world.y() - gh * 0.5, gw,
                       gh);
    QPen g_pen(TokenColor(theme_config_.reference), 1.6, Qt::DashLine);
    g_pen.setCosmetic(true);
    painter->setPen(g_pen);
    painter->setBrush(QColor(51, 153, 255, 36));
    if (interaction_.wiring.drop_ghost_tmpl.shape == BlockShape::kSumCircle) {
      painter->drawEllipse(ghost);
    } else {
      painter->drawRoundedRect(ghost, 3.0, 3.0);
    }
  }
}

void CanvasWidget::DrawLayer5ScreenOverlays(QPainter* painter) {
  const auto& view = ActiveView();
  const auto& all_blocks = view.all_blocks();
  const auto& routes = view.all_routes();

  painter->save();
  painter->resetTransform();
  painter->setRenderHint(QPainter::Antialiasing, true);

  auto screen_rect_for_block = [&](localroute::Id id) {
    const auto it = all_blocks.find(id);
    if (it == all_blocks.end()) return QRectF{};
    const QPointF tl =
        WorldToScreen(QPointF(it->second.rect.l, it->second.rect.t));
    const QPointF br =
        WorldToScreen(QPointF(it->second.rect.r, it->second.rect.b));
    return QRectF(tl, br).normalized();
  };

  // 1) Associated blocks highlight (Goto/From/BusElement sharing tag).
  if (interaction_.selection.blocks.size() == 1) {
    const localroute::Id sel = *interaction_.selection.blocks.begin();
    const CanvasBlockState* sel_vis = canvas_model_.FindBlock(sel);
    if (sel_vis && !sel_vis->tag.empty() &&
        (sel_vis->shape == BlockShape::kGoto ||
         sel_vis->shape == BlockShape::kFrom ||
         sel_vis->shape == BlockShape::kInBusElement ||
         sel_vis->shape == BlockShape::kOutBusElement)) {
      for (const auto& kv : canvas_model_.blocks()) {
        if (kv.first == sel || kv.second.tag != sel_vis->tag) continue;
        const QRectF sr = screen_rect_for_block(kv.first);
        if (sr.isEmpty()) continue;
        painter->setPen(QPen(TokenColor(theme_config_.associated_glow), 6.0));
        painter->setBrush(Qt::NoBrush);
        painter->drawRect(sr);
        painter->setPen(
            QPen(TokenColor(theme_config_.associated_element), 2.0));
        painter->drawRect(sr);
      }
    }
  }

  // 2) Associated blocks highlight & Breakpoint-hit upstream blocks.

  // 3) Selection glow + crisp blue outline + multi-select group bounding box.
  const QColor selection_color = TokenColor(theme_config_.selection);
  const localroute::Rect vp = WorldViewportRect();
  const bool draw_per_block_outline = (zoom_ >= 0.15);
  QVector<QRectF> outline_rects;
  if (draw_per_block_outline) {
    outline_rects.reserve(static_cast<int>(
        std::min<std::size_t>(interaction_.selection.blocks.size(), 1024)));
  }

  for (localroute::Id id : interaction_.selection.blocks) {
    const auto it = all_blocks.find(id);
    if (it == all_blocks.end()) continue;
    const localroute::Rect& wr = it->second.rect;
    if (!draw_per_block_outline || !wr.Intersects(vp)) continue;

    const QPointF tl = WorldToScreen(QPointF(wr.l, wr.t));
    const QPointF br = WorldToScreen(QPointF(wr.r, wr.b));
    const QRectF block_rect = QRectF(tl, br).normalized();
    if (block_rect.isEmpty()) continue;
    outline_rects.append(block_rect);
  }

  if (!outline_rects.isEmpty()) {
    const bool draw_glow = outline_rects.size() <= 256;
    const QColor glow_color = TokenColor(theme_config_.selection_glow);
    if (draw_glow) {
      for (const QRectF& r : outline_rects) {
        canvas::render::DrawBlockSelectionFrame(
            *painter, r, zoom_, theme_config_.block_border_world_px,
            selection_color, glow_color, true);
      }
    } else {
      const double ow =
          canvas::render::ComputeBlockSelectionOutlineWidthPx(zoom_);
      QVector<QRectF> outline_strips;
      outline_strips.reserve(outline_rects.size() * 4);
      for (const QRectF& r : outline_rects) {
        const canvas::render::SnappedBlockFrame f =
            canvas::render::ComputeSnappedBlockFrame(
                r, zoom_, theme_config_.block_border_world_px);
        const QRectF oo = f.border_outer.adjusted(-ow, -ow, ow, ow);
        outline_strips.append(QRectF(oo.left(), oo.top(), oo.width(), ow));
        outline_strips.append(
            QRectF(oo.left(), f.border_outer.bottom(), oo.width(), ow));
        outline_strips.append(QRectF(oo.left(), f.border_outer.top(), ow,
                                     f.border_outer.height()));
        outline_strips.append(QRectF(f.border_outer.right(),
                                     f.border_outer.top(), ow,
                                     f.border_outer.height()));
      }
      painter->save();
      painter->resetTransform();
      painter->setRenderHint(QPainter::Antialiasing, false);
      painter->setPen(Qt::NoPen);
      painter->setBrush(selection_color);
      painter->drawRects(outline_strips);
      painter->restore();
    }
  }

  localroute::Rect multi_world{};
  if (HasMultiSelectionBox() &&
      ComputeSelectionWorldBounds(&multi_world, true, true)) {
    const QRectF selection_bounds =
        QRectF(WorldToScreen(QPointF(multi_world.l, multi_world.t)),
               WorldToScreen(QPointF(multi_world.r, multi_world.b)))
            .normalized();
    const double mb_outset = canvas::render::ComputeMultiBoxOutsetPx(
        zoom_, theme_config_.multi_box_outset_px,
        theme_config_.block_border_world_px);
    painter->setPen(QPen(selection_color, 1.0));
    painter->setBrush(Qt::NoBrush);
    painter->drawRect(selection_bounds.adjusted(-mb_outset, -mb_outset,
                                                mb_outset, mb_outset));
  }

  // 4) Reference Object outer 4-corner L-brackets (multi-selection only,
  //    when reference object is a non-busbar block).
  if (ShouldDrawReferenceBlockBrackets()) {
    const QRectF reference_rect =
        screen_rect_for_block(interaction_.selection.reference_block_id);
    if (!reference_rect.isEmpty()) {
      const double sel_outline_w =
          canvas::render::ComputeBlockSelectionOutlineWidthPx(zoom_);
      const QRectF outer =
          canvas::render::ComputeSnappedBlockFrame(
              reference_rect, zoom_, theme_config_.block_border_world_px)
              .border_outer;
      const double ref_outset =
          std::max(theme_config_.reference_outset_px, sel_outline_w + 4.0);
      const QRectF r =
          outer.adjusted(-ref_outset, -ref_outset, ref_outset, ref_outset);
      const double arm = theme_config_.reference_arm_px;
      painter->setPen(QPen(selection_color, 1.5, Qt::SolidLine, Qt::SquareCap));
      painter->drawLine(r.topLeft(), r.topLeft() + QPointF(arm, 0.0));
      painter->drawLine(r.topLeft(), r.topLeft() + QPointF(0.0, arm));
      painter->drawLine(r.topRight(), r.topRight() + QPointF(-arm, 0.0));
      painter->drawLine(r.topRight(), r.topRight() + QPointF(0.0, arm));
      painter->drawLine(r.bottomLeft(), r.bottomLeft() + QPointF(arm, 0.0));
      painter->drawLine(r.bottomLeft(), r.bottomLeft() + QPointF(0.0, -arm));
      painter->drawLine(r.bottomRight(), r.bottomRight() + QPointF(-arm, 0.0));
      painter->drawLine(r.bottomRight(), r.bottomRight() + QPointF(0.0, -arm));
    }
  }

  // 5) Keyboard Selection Mode ('M') blue dashed focus rectangle.
  if (interaction_.pointer.selection_mode &&
      interaction_.pointer.focused_block_id != 0 &&
      all_blocks.count(interaction_.pointer.focused_block_id)) {
    const QRectF focus =
        screen_rect_for_block(interaction_.pointer.focused_block_id)
            .adjusted(-3.0, -3.0, 3.0, 3.0);
    QPen focus_pen(TokenColor(theme_config_.reference),
                   theme_config_.focus_outline_px, Qt::DashLine);
    painter->setPen(focus_pen);
    painter->setBrush(Qt::NoBrush);
    painter->drawRect(focus);
  }

  // 6) Corner Resize Handles (hovered block or single selection while pointer
  // remains within the block/handle hover zone).
  const localroute::Id handle_block = ActiveResizeHandleBlock();
  if (handle_block != 0) {
    const QRectF r = screen_rect_for_block(handle_block);
    const double handle = interaction_config_.resize_handle_px;
    painter->setPen(QPen(TokenColor(theme_config_.reference), 1.2));
    painter->setBrush(Qt::white);
    if (IsBusbarBlock(handle_block)) {
      const auto bit = all_blocks.find(handle_block);
      const bool horiz = bit == all_blocks.end() ||
                         (bit->second.rect.r - bit->second.rect.l) >=
                             (bit->second.rect.b - bit->second.rect.t);
      const QPointF end_a = horiz ? QPointF(r.left(), r.center().y())
                                  : QPointF(r.center().x(), r.top());
      const QPointF end_b = horiz ? QPointF(r.right(), r.center().y())
                                  : QPointF(r.center().x(), r.bottom());
      for (const QPointF& ep : {end_a, end_b}) {
        painter->drawRect(QRectF(ep.x() - handle * 0.5, ep.y() - handle * 0.5,
                                 handle, handle));
      }
    } else {
      for (const QPointF& corner :
           {r.topLeft(), r.topRight(), r.bottomLeft(), r.bottomRight()}) {
        painter->drawRect(QRectF(corner.x() - handle * 0.5,
                                 corner.y() - handle * 0.5, handle, handle));
      }
    }
  }

  // 7) Connected-port hover reattach circle (only while pointer hovers the
  // connected pin).
  if (zoom_ >= theme_config_.icon_lod_zoom &&
      interaction_.pointer.pointer_in_canvas &&
      interaction_.pointer.drag_kind == DragKind::kNone &&
      interaction_.wiring.hover_pin.valid) {
    const auto& all_conns = view.all_conns();
    const double r_ep = interaction_config_.line_endpoint_handle_radius_px;
    for (localroute::Id id : interaction_.selection.highlighted_conns) {
      const auto route_it = routes.find(id);
      const auto conn_it = all_conns.find(id);
      if (route_it == routes.end() || conn_it == all_conns.end() ||
          route_it->second.points.size() < 2) {
        continue;
      }
      const bool hover_src =
          !interaction_.selection.last_trimmed_hi_conns.count(id) &&
          conn_it->second.src == interaction_.wiring.hover_pin.block_id &&
          conn_it->second.sp == interaction_.wiring.hover_pin.pin_id;
      const bool hover_dst =
          conn_it->second.dst == interaction_.wiring.hover_pin.block_id &&
          conn_it->second.dp == interaction_.wiring.hover_pin.pin_id;
      if (!hover_src && !hover_dst) continue;
      painter->setPen(QPen(TokenColor(theme_config_.reference), 2.0));
      painter->setBrush(Qt::white);
      if (hover_src) {
        const localroute::Point front_pt = route_it->second.points.front();
        painter->drawEllipse(WorldToScreen(QPointF(front_pt.x, front_pt.y)),
                             r_ep, r_ep);
      }
      if (hover_dst) {
        const localroute::Point back_pt = route_it->second.points.back();
        painter->drawEllipse(WorldToScreen(QPointF(back_pt.x, back_pt.y)), r_ep,
                             r_ep);
      }
    }
  }

  // 8) Marquee / ZoomBox / CreateArea rubber-band (Pure Screen Crispness).
  if (interaction_.pointer.drag_kind == DragKind::kRubberBand ||
      interaction_.pointer.drag_kind == DragKind::kZoomBox ||
      interaction_.pointer.drag_kind == DragKind::kCreateAreaBox) {
    const QPointF p0 = WorldToScreen(interaction_.pointer.drag_start_world);
    const QPointF p1 = WorldToScreen(interaction_.pointer.drag_current_world);
    const QRectF rb = QRectF(p0, p1).normalized();
    const QColor border =
        interaction_.pointer.drag_kind == DragKind::kCreateAreaBox
            ? TokenColor(theme_config_.area_grip)
            : TokenColor(theme_config_.marquee_border);
    painter->setPen(QPen(border, theme_config_.marquee_outline_px));
    painter->setBrush(TokenColor(theme_config_.marquee_fill));
    painter->drawRect(rb);
  }

  // 9) Signal Line Healing clickable floating pill.
  if (interaction_.pointer.active_healing_id != 0) {
    const auto it = std::find_if(
        canvas_model_.healing_pairs().begin(),
        canvas_model_.healing_pairs().end(), [&](const HealingPair& hp) {
          return hp.id == interaction_.pointer.active_healing_id;
        });
    if (it != canvas_model_.healing_pairs().end()) {
      const QPointF sp =
          WorldToScreen(QPointF(it->gap_center.x, it->gap_center.y));
      const double x =
          std::clamp(sp.x() - 78.0, 8.0, std::max(8.0, width() - 166.0));
      const double y =
          std::clamp(sp.y() - 36.0, 8.0, std::max(8.0, height() - 38.0));
      interaction_.pointer.healing_prompt_screen_rect =
          QRectF(x, y, 158.0, 28.0);
      painter->setPen(QPen(QColor(217, 119, 6), 1.1));
      painter->setBrush(QColor(255, 251, 235, 248));
      painter->drawRoundedRect(interaction_.pointer.healing_prompt_screen_rect,
                               5.0, 5.0);
      painter->setPen(QColor(146, 64, 14));
      painter->setFont(QFont(QStringLiteral("Arial"), 9, QFont::DemiBold));
      painter->drawText(
          interaction_.pointer.healing_prompt_screen_rect.adjusted(16.0, 0.0,
                                                                   0.0, 0.0),
          Qt::AlignCenter, QStringLiteral("Signal Line Healing"));
      const QPointF p0(x + 12.0, y + 7.0);
      const QPointF p1(x + 8.0, y + 14.0);
      const QPointF p2(x + 13.0, y + 14.0);
      const QPointF p3(x + 9.0, y + 21.0);
      const QPointF bolt[4] = {p0, p1, p2, p3};
      painter->setPen(QPen(QColor(217, 119, 6), 1.6, Qt::SolidLine,
                           Qt::RoundCap, Qt::RoundJoin));
      painter->drawPolyline(bolt, 4);
    }
  } else {
    interaction_.pointer.healing_prompt_screen_rect = QRectF();
  }

  // 11) Port Value Labels (Pure Screen cards, 14 states + bus leaf filter).
  if (scene_.visual.simulation_preview_enabled) {
    QFont vf(QStringLiteral("Consolas"), 8);
    const QFontMetricsF vfm(vf);
    for (const CachedRoute& cached : scene_.routing.route_cache) {
      const CanvasSignalState* sig = canvas_model_.FindSignal(cached.id);
      if (!sig || !sig->simulation_value_visible) continue;
      const auto rit = routes.find(cached.id);
      if (rit == routes.end() || rit->second.points.size() < 2) continue;
      const localroute::Point wp =
          RoutePointAtFraction(rit->second.points, 0.5);
      const QPointF sp = WorldToScreen(QPointF(wp.x, wp.y));
      if (!rect().adjusted(-80, -40, 80, 40).contains(sp.toPoint())) continue;

      const std::string display_str = canvas::core::PortValueStateDisplayText(
          sig->value_state, sig->value_text);
      const QString text = QString::fromUtf8(
          display_str.data(), static_cast<int>(display_str.size()));
      const bool muted = canvas::core::PortValueStateIsMuted(sig->value_state);
      const bool blue_pill =
          sig->value_state == PortValueState::kAction ||
          sig->value_state == PortValueState::kFunctionCall ||
          sig->value_state == PortValueState::kClickToAddSignals;

      std::vector<std::pair<std::string, std::string>> shown_leaves;
      for (const auto& leaf : sig->bus_leaf_values) {
        if (!sig->show_only_selected_leaves ||
            sig->selected_bus_leaves.count(leaf.first)) {
          shown_leaves.push_back(leaf);
        }
      }

      QString bus_line1;
      QString bus_line2;
      double w =
          std::max(sig->value_state == PortValueState::kEmpty ? 28.0 : 64.0,
                   vfm.horizontalAdvance(text) + 16.0);
      bool show_bus_rows = false;
      if (!sig->bus_leaf_values.empty()) {
        if (shown_leaves.empty() && sig->show_only_selected_leaves) {
          bus_line1 = QStringLiteral("click to add signals");
          w = std::max(72.0, vfm.horizontalAdvance(bus_line1) + 16.0);
        } else if (!shown_leaves.empty()) {
          show_bus_rows = true;
          bus_line1 = QString::fromUtf8(shown_leaves.front().first.c_str()) +
                      ": " +
                      QString::fromUtf8(shown_leaves.front().second.c_str());
          bus_line2 = shown_leaves.size() > 1
                          ? QString("+%1 more bus elements")
                                .arg(shown_leaves.size() - 1)
                          : QStringLiteral("1 bus element");
          w = std::max({72.0, vfm.horizontalAdvance(bus_line1) + 16.0,
                        vfm.horizontalAdvance(bus_line2) + 16.0});
        }
      }
      const double h = show_bus_rows ? 38.0 : 22.0;
      const QRectF bubble(sp.x() + 8.0, sp.y() + 6.0, w, h);
      painter->setPen(
          QPen(blue_pill ? QColor(59, 130, 246) : QColor(148, 163, 184), 1.0));
      painter->setBrush(QColor(255, 255, 255, 246));
      painter->drawRoundedRect(bubble, 4.0, 4.0);
      QFont row_font = vf;
      row_font.setItalic(muted);
      painter->setFont(row_font);
      painter->setPen(
          muted ? QColor(100, 116, 139)
                : (blue_pill ? QColor(29, 78, 216) : QColor(30, 41, 59)));
      if (!show_bus_rows) {
        painter->drawText(bubble.adjusted(6, 0, -6, 0),
                          Qt::AlignVCenter | Qt::AlignLeft,
                          bus_line1.isEmpty() ? text : bus_line1);
      } else {
        painter->drawText(bubble.adjusted(6, 3, -6, -18),
                          Qt::AlignVCenter | Qt::AlignLeft, bus_line1);
        painter->setPen(QColor(0, 114, 189));
        painter->drawText(bubble.adjusted(6, 18, -6, -2),
                          Qt::AlignVCenter | Qt::AlignLeft, bus_line2);
      }
      render_state_.signal_scratch.badge_hit_rects.push_back(
          {BadgeHitRect::Kind::kPortValue, cached.id, bubble});
    }
  }

  // 12) Bottom-left Bird's-Eye Minimap (Auto on overflow / Always / Off +
  // Space).
  if (ShouldShowMinimap()) {
    const QRectF map_rect = MinimapRect();

    const QSize target_sz(
        std::max(1, static_cast<int>(std::ceil(map_rect.width()))),
        std::max(1, static_cast<int>(std::ceil(map_rect.height()))));
    const double dpr = std::max(1.0, devicePixelRatioF());
    const localroute::Rect cur_bounds = MinimapWorldBounds();
    const auto& mm = render_state_.minimap;
    const bool cache_geom_changed =
        mm.image.isNull() || mm.logical_size != target_sz ||
        std::abs(mm.dpr - dpr) > 1e-3 ||
        std::abs(mm.bounds.l - cur_bounds.l) > 1e-3 ||
        std::abs(mm.bounds.r - cur_bounds.r) > 1e-3 ||
        std::abs(mm.bounds.t - cur_bounds.t) > 1e-3 ||
        std::abs(mm.bounds.b - cur_bounds.b) > 1e-3;
    if (mm.image.isNull() ||
        ((mm.dirty || cache_geom_changed) &&
         interaction_.pointer.drag_kind == DragKind::kNone &&
         !minimap_refresh_timer_.isActive())) {
      RebuildMinimapCache(map_rect);
    }

    painter->setPen(QPen(QColor(148, 163, 184, 220), 1.0));
    painter->setBrush(QColor(255, 255, 255, 242));
    painter->drawRoundedRect(map_rect, 6.0, 6.0);

    // Subtle header separator + title + close button.
    const double header_y = map_rect.top() + 20.0;
    painter->setPen(QPen(QColor(226, 232, 240, 210), 1.0));
    painter->drawLine(QPointF(map_rect.left() + 6.0, header_y),
                      QPointF(map_rect.right() - 6.0, header_y));
    painter->setPen(QColor(71, 85, 105));
    painter->setFont(QFont(QStringLiteral("Segoe UI"), 8, QFont::Medium));
    painter->drawText(QRectF(map_rect.left() + 8.0, map_rect.top() + 2.0,
                             map_rect.width() - 34.0, 17.0),
                      Qt::AlignLeft | Qt::AlignVCenter,
                      QStringLiteral("Miniature Map"));

    const QRectF close_r = MinimapCloseRect(map_rect);
    const QPointF cursor_local = mapFromGlobal(QCursor::pos());
    if (interaction_.pointer.minimap_close_hovered ||
        close_r.contains(cursor_local)) {
      painter->setPen(Qt::NoPen);
      painter->setBrush(QColor(226, 232, 240, 220));
      painter->drawRoundedRect(close_r, 3.0, 3.0);
    }
    painter->setPen(
        QPen(QColor(100, 116, 139), 1.4, Qt::SolidLine, Qt::RoundCap));
    const QRectF xr = close_r.adjusted(5.0, 4.0, -5.0, -4.0);
    painter->drawLine(xr.topLeft(), xr.bottomRight());
    painter->drawLine(xr.topRight(), xr.bottomLeft());

    if (!mm.image.isNull()) {
      painter->drawImage(map_rect.topLeft(), mm.image);
    }

    localroute::Rect bounds;
    double scale = 1.0;
    const QRectF inner = MinimapInnerRect(map_rect, &bounds, &scale);
    const QRectF raw_inner = map_rect.adjusted(6.0, 21.0, -6.0, -6.0);
    auto map_point = [&](double x, double y) {
      return QPointF(inner.left() + (x - bounds.l) * scale,
                     inner.top() + (y - bounds.t) * scale);
    };
    const localroute::Rect viewport = WorldViewportRect();
    const QRectF view_rect(map_point(viewport.l, viewport.t),
                           map_point(viewport.r, viewport.b));
    painter->save();
    painter->setClipRect(raw_inner);
    painter->setPen(QPen(TokenColor(theme_config_.selection), 1.5));
    painter->setBrush(QColor(51, 153, 255, 28));
    painter->drawRect(view_rect.normalized());
    painter->restore();
  }

  painter->restore();
}

void CanvasWidget::InvalidateMinimapCache(bool debounced) {
  render_state_.minimap.dirty = true;
  if (debounced) {
    if (!minimap_refresh_timer_.isActive()) {
      minimap_refresh_timer_.start(100);
    }
  } else {
    minimap_refresh_timer_.stop();
  }
}

void CanvasWidget::RebuildMinimapCache(const QRectF& map_rect) {
  const QSize target_sz(
      std::max(1, static_cast<int>(std::ceil(map_rect.width()))),
      std::max(1, static_cast<int>(std::ceil(map_rect.height()))));
  const double dpr = std::max(1.0, devicePixelRatioF());
  const QSize pix_sz(
      std::max(1, static_cast<int>(std::lround(target_sz.width() * dpr))),
      std::max(1, static_cast<int>(std::lround(target_sz.height() * dpr))));
  auto& mm = render_state_.minimap;
  if (mm.image.size() != pix_sz || std::abs(mm.dpr - dpr) > 1e-3) {
    mm.image = QImage(pix_sz, QImage::Format_ARGB32_Premultiplied);
    mm.image.setDevicePixelRatio(dpr);
  }
  mm.image.fill(Qt::transparent);

  const QRectF local_rect(0.0, 0.0, target_sz.width(), target_sz.height());
  localroute::Rect bounds;
  double scale = 1.0;
  const QRectF inner = MinimapInnerRect(local_rect, &bounds, &scale);

  QPainter mp(&mm.image);
  mp.setClipRect(local_rect.adjusted(6.0, 21.0, -6.0, -6.0));
  auto map_pt = [&](double x, double y) {
    return QPointF(inner.left() + (x - bounds.l) * scale,
                   inner.top() + (y - bounds.t) * scale);
  };

  // 1) Translucent Area landmark frames.
  mp.setPen(QPen(QColor(100, 116, 139, 95), 1.0));
  mp.setBrush(QColor(148, 163, 184, 34));
  for (const CanvasAnnotation& ann : canvas_model_.annotations()) {
    if (ann.kind != CanvasAnnotationKind::kArea) continue;
    const QRectF ar(map_pt(ann.rect.l, ann.rect.t),
                    map_pt(ann.rect.r, ann.rect.b));
    mp.drawRoundedRect(ar.normalized(), 2.0, 2.0);
  }

  // 2) Simplified valid signal wires (skipped above minimap_wire_limit).
  const auto& view = ActiveView();
  if (view.all_conns().size() <= interaction_config_.minimap_wire_limit) {
    const auto& all_routes = view.all_routes();
    QVector<QLineF> wire_segs;
    wire_segs.reserve(static_cast<int>(all_routes.size() * 2));
    for (const auto& rkv : all_routes) {
      const localroute::Route& rt = rkv.second;
      if (rt.status != localroute::Status::kValid || rt.points.size() < 2) {
        continue;
      }
      for (std::size_t i = 1; i < rt.points.size(); ++i) {
        wire_segs.append(QLineF(map_pt(rt.points[i - 1].x, rt.points[i - 1].y),
                                map_pt(rt.points[i].x, rt.points[i].y)));
      }
    }
    if (!wire_segs.isEmpty()) {
      mp.setPen(QPen(QColor(100, 116, 139, 76), 1.0));
      mp.drawLines(wire_segs);
    }
  }

  // 3) Batch-drawn blocks (neutral slate-blue vs selection highlight).
  const auto& all_blocks = view.all_blocks();
  QVector<QRectF> normal_rects;
  QVector<QRectF> selected_rects;
  normal_rects.reserve(static_cast<int>(all_blocks.size()));
  selected_rects.reserve(
      static_cast<int>(interaction_.selection.blocks.size()));
  for (const auto& entry : all_blocks) {
    QRectF r = QRectF(map_pt(entry.second.rect.l, entry.second.rect.t),
                      map_pt(entry.second.rect.r, entry.second.rect.b))
                   .normalized();
    if (r.width() < 1.5) r.setWidth(1.5);
    if (r.height() < 1.5) r.setHeight(1.5);
    if (interaction_.selection.blocks.count(entry.first) != 0) {
      selected_rects.append(r);
    } else {
      normal_rects.append(r);
    }
  }
  mp.setPen(Qt::NoPen);
  if (!normal_rects.isEmpty()) {
    mp.setBrush(QColor(100, 116, 139, 175));
    mp.drawRects(normal_rects);
  }
  if (!selected_rects.isEmpty()) {
    mp.setBrush(TokenColor(theme_config_.selection));
    mp.drawRects(selected_rects);
  }

  mm.logical_size = target_sz;
  mm.dpr = dpr;
  mm.bounds = bounds;
  mm.dirty = false;
  ++mm.rebuild_count;
}

QRectF CanvasWidget::HudRect() const {
  const double hud_w = std::min(368.0, std::max(260.0, width() - 24.0));
  const double hud_h = 160.0;
  const double max_x = std::max(12.0, width() - hud_w - 12.0);
  const double max_y = std::max(12.0, height() - hud_h - 12.0);
  if (scene_.visual.hud_has_custom_pos) {
    const double x = std::clamp(scene_.visual.hud_pos.x(), 12.0, max_x);
    const double y = std::clamp(scene_.visual.hud_pos.y(), 12.0, max_y);
    return QRectF(x, y, hud_w, hud_h);
  }
  return QRectF(max_x, 12.0, hud_w, hud_h);
}

QRectF CanvasWidget::HudHeaderRect(const QRectF& hud_rect) const {
  return QRectF(hud_rect.left(), hud_rect.top(), hud_rect.width(), 28.0);
}

QRectF CanvasWidget::HudCloseRect(const QRectF& hud_rect) const {
  return QRectF(hud_rect.right() - 24.0, hud_rect.top() + 5.0, 18.0, 18.0);
}

void CanvasWidget::DrawHud(QPainter* painter) {
  painter->save();
  painter->setRenderHint(QPainter::Antialiasing, true);

  const QRectF hud_rect = HudRect();
  const double header_h = 28.0;

  // Soft elevation shadow matching HintsPanelWidget / Minimap cards.
  painter->setPen(Qt::NoPen);
  painter->setBrush(QColor(15, 23, 42, 16));
  painter->drawRoundedRect(hud_rect.translated(0.0, 2.0), 7.0, 7.0);

  // Light Slate/White card surface.
  painter->setPen(QPen(QColor(203, 213, 225, 235), 1.0));
  painter->setBrush(QColor(255, 255, 255, 244));
  painter->drawRoundedRect(hud_rect, 7.0, 7.0);

  const std::size_t valid_count =
      scene_.routing
          .status_counts[static_cast<std::size_t>(localroute::Status::kValid)];
  const std::size_t pending_count =
      scene_.routing.status_counts[static_cast<std::size_t>(
          localroute::Status::kPending)];
  const std::size_t fallback_count =
      scene_.routing.status_counts[static_cast<std::size_t>(
          localroute::Status::kDisplayOnly)] +
      scene_.routing
          .status_counts[static_cast<std::size_t>(localroute::Status::kFailed)];

  // Subtle header strip clipped to the card's rounded top corners.
  painter->save();
  QPainterPath card_clip;
  card_clip.addRoundedRect(hud_rect.adjusted(0.5, 0.5, -0.5, -0.5), 6.5, 6.5);
  painter->setClipPath(card_clip);
  const QRectF header_rect(hud_rect.left(), hud_rect.top(), hud_rect.width(),
                           header_h);
  painter->setPen(Qt::NoPen);
  painter->setBrush(QColor(248, 250, 252, 248));
  painter->drawRect(header_rect);
  painter->setPen(QPen(QColor(226, 232, 240), 1.0));
  painter->drawLine(QPointF(hud_rect.left(), hud_rect.top() + header_h),
                    QPointF(hud_rect.right(), hud_rect.top() + header_h));
  painter->restore();

  // Header status indicator dot.
  QColor dot_color(0, 114, 189);
  if (pending_count > 0) {
    dot_color = QColor(217, 119, 6);
  } else if (fallback_count > 0) {
    dot_color = QColor(220, 38, 38);
  }
  painter->setPen(Qt::NoPen);
  painter->setBrush(dot_color);
  painter->drawEllipse(QPointF(hud_rect.left() + 13.0, hud_rect.top() + 14.0),
                       3.0, 3.0);

  // Header title.
  QFont ui_font(QStringLiteral("Segoe UI"), 9);
  ui_font.setPointSizeF(8.5);
  ui_font.setWeight(QFont::DemiBold);
  painter->setFont(ui_font);
  painter->setPen(QColor(30, 41, 59));
  painter->drawText(QRectF(hud_rect.left() + 21.0, hud_rect.top(),
                           hud_rect.width() - 102.0, header_h),
                    Qt::AlignLeft | Qt::AlignVCenter,
                    QStringLiteral("调试诊断 (HUD)"));

  // Header route-mode pill badge.
  const QString mode_str = (mode_ == RouteMode::kAsync)
                               ? QStringLiteral("Async")
                               : QStringLiteral("Sync");
  const QRectF mode_pill(hud_rect.right() - 76.0, hud_rect.top() + 6.0, 46.0,
                         16.0);
  painter->setPen(QPen(QColor(147, 197, 253), 1.0));
  painter->setBrush(QColor(239, 246, 255));
  painter->drawRoundedRect(mode_pill, 4.0, 4.0);
  QFont badge_font = ui_font;
  badge_font.setPointSizeF(7.8);
  painter->setFont(badge_font);
  painter->setPen(QColor(29, 78, 216));
  painter->drawText(mode_pill, Qt::AlignCenter, mode_str);

  // Header close ('x') button matching MinimapCloseRect styling.
  const QRectF close_r = HudCloseRect(hud_rect);
  const QPointF cursor_local = mapFromGlobal(QCursor::pos());
  if (scene_.visual.hud_close_hovered || close_r.contains(cursor_local)) {
    painter->setPen(Qt::NoPen);
    painter->setBrush(QColor(226, 232, 240, 220));
    painter->drawRoundedRect(close_r, 3.0, 3.0);
  }
  painter->setPen(
      QPen(QColor(100, 116, 139), 1.4, Qt::SolidLine, Qt::RoundCap));
  const QRectF xr = close_r.adjusted(5.0, 5.0, -5.0, -5.0);
  painter->drawLine(xr.topLeft(), xr.bottomRight());
  painter->drawLine(xr.topRight(), xr.bottomLeft());

  // 2-column key-value body rows.
  QFont label_font(QStringLiteral("Segoe UI"), 9);
  label_font.setPointSizeF(8.5);
  label_font.setWeight(QFont::Medium);

  QFont val_font(QStringLiteral("Consolas"), 9);
  if (!val_font.exactMatch()) {
    val_font = QFont(QStringLiteral("Monospace"), 9);
  }
  val_font.setPointSizeF(8.5);

  const char* nudge_str = scene_.visual.channel_nudging ? "ON" : "OFF";
  const int zoom_pct = static_cast<int>(std::lround(zoom_ * 100.0));
  struct HudRow {
    QString label;
    QString value;
    QColor value_color;
  };
  QColor status_val_color(15, 23, 42);
  if (pending_count > 0) {
    status_val_color = QColor(180, 83, 9);
  } else if (fallback_count > 0) {
    status_val_color = QColor(185, 28, 28);
  } else if (valid_count > 0) {
    status_val_color = QColor(21, 128, 61);
  }
  const HudRow rows[6] = {
      {QStringLiteral("规模"),
       QString("%1 blocks / %2 conns")
           .arg(scene_.routing.current_block_count)
           .arg(scene_.routing.current_conn_count),
       QColor(15, 23, 42)},
      {QStringLiteral("路由模式"),
       QString("%1 | 分轨 %2").arg(mode_str).arg(nudge_str),
       QColor(15, 23, 42)},
      {QStringLiteral("帧率 / 缩放"),
       QString("%1 fps | %2% (%3x)")
           .arg(render_state_.metrics.current_fps, 0, 'f', 1)
           .arg(zoom_pct)
           .arg(zoom_, 0, 'f', 2),
       QColor(15, 23, 42)},
      {QStringLiteral("布线耗时"),
       QString("%1 ms (P99 %2 ms)")
           .arg(render_state_.metrics.route_time_ms, 0, 'f', 3)
           .arg(RouteP99Ms(), 0, 'f', 3),
       QColor(15, 23, 42)},
      {QStringLiteral("绘制耗时"),
       QString("%1 ms (可见 %2 / %3)")
           .arg(render_state_.metrics.paint_time_ms, 0, 'f', 3)
           .arg(render_state_.metrics.visible_block_count)
           .arg(render_state_.metrics.visible_conn_count),
       QColor(15, 23, 42)},
      {QStringLiteral("连线状态"),
       QString("Valid %1 | Pending %2 | Display %3")
           .arg(valid_count)
           .arg(pending_count)
           .arg(fallback_count),
       status_val_color},
  };

  painter->setClipRect(hud_rect.adjusted(10.0, header_h + 1.0, -10.0, -6.0));
  const double row_h = 20.0;
  const double label_x = hud_rect.left() + 12.0;
  const double label_w = 82.0;
  const double val_x = hud_rect.left() + 96.0;
  const double val_w = std::max(40.0, hud_rect.right() - 12.0 - val_x);
  double row_y = hud_rect.top() + header_h + 6.0;
  for (const HudRow& row : rows) {
    painter->setFont(label_font);
    painter->setPen(QColor(100, 116, 139));
    painter->drawText(QRectF(label_x, row_y, label_w, row_h),
                      Qt::AlignLeft | Qt::AlignVCenter, row.label);

    painter->setFont(val_font);
    painter->setPen(row.value_color);
    painter->drawText(QRectF(val_x, row_y, val_w, row_h),
                      Qt::AlignLeft | Qt::AlignVCenter, row.value);
    row_y += row_h;
  }
  painter->restore();
}
