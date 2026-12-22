// Floating action bar overlay sync, command dispatch, and format painter.
// Manages overlay layout, hints mode, and multi-selection bounds helpers.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <QColorDialog>
#include <QContextMenuEvent>
#include <QCursor>
#include <QDragEnterEvent>
#include <QDragLeaveEvent>
#include <QDragMoveEvent>
#include <QDropEvent>
#include <QFocusEvent>
#include <QInputDialog>
#include <QKeyEvent>
#include <QMenu>
#include <QMimeData>
#include <QMouseEvent>
#include <QMoveEvent>
#include <QNativeGestureEvent>
#include <QShowEvent>
#include <QWheelEvent>
#include <QtGlobal>
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <string>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "canvas/core/config_service.h"
#include "canvas_cursors.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas::core;

using namespace canvas_geometry;

void CanvasWidget::LayoutOverlayWidgets() {
  if (overlays_.editor_palette) {
    overlays_.editor_palette->move(
        10, std::max(44, (height() - overlays_.editor_palette->height()) / 2));
    overlays_.editor_palette->raise();
  }
  if (overlays_.explorer_toggle_pill) {
    overlays_.explorer_toggle_pill->move(10, 10);
    overlays_.explorer_toggle_pill->raise();
  }
  if (overlays_.browser_toggle_pill && overlays_.explorer_toggle_pill) {
    overlays_.browser_toggle_pill->move(
        overlays_.explorer_toggle_pill->x() +
            overlays_.explorer_toggle_pill->width() + 6,
        10);
    overlays_.browser_toggle_pill->raise();
  }
  if (overlays_.minimap_toggle_pill) {
    const int my =
        std::max(10, height() - overlays_.minimap_toggle_pill->height() - 10);
    overlays_.minimap_toggle_pill->move(10, my);
    overlays_.minimap_toggle_pill->raise();
  }
  if (overlays_.perspectives_pill) {
    overlays_.perspectives_pill->move(
        std::max(10, width() - overlays_.perspectives_pill->width() - 10),
        std::max(10, height() - overlays_.perspectives_pill->height() - 10));
    overlays_.perspectives_pill->raise();
  }
  if (overlays_.hints_panel) {
    overlays_.hints_panel->adjustSize();
    const int bottom_clear = (overlays_.perspectives_pill &&
                              overlays_.perspectives_pill->isVisible())
                                 ? overlays_.perspectives_pill->height() + 18
                                 : 40;
    const int left_clear =
        (overlays_.editor_palette && overlays_.editor_palette->isVisible())
            ? overlays_.editor_palette->x() +
                  overlays_.editor_palette->width() + 8
            : 8;
    const int x =
        std::max(left_clear, width() - overlays_.hints_panel->width() - 12);
    const int y =
        std::max(8, height() - overlays_.hints_panel->height() - bottom_clear);
    overlays_.hints_panel->move(x, y);
    overlays_.hints_panel->raise();
  }
  if (overlays_.trace_nav_bar && overlays_.trace_nav_bar->isVisible()) {
    overlays_.trace_nav_bar->adjustSize();
    const int bottom_clear = (overlays_.minimap_toggle_pill &&
                              overlays_.minimap_toggle_pill->isVisible())
                                 ? overlays_.minimap_toggle_pill->height() + 20
                                 : 16;
    const int x = std::max(8, (width() - overlays_.trace_nav_bar->width()) / 2);
    const int y = std::max(
        8, height() - overlays_.trace_nav_bar->height() - bottom_clear);
    overlays_.trace_nav_bar->move(x, y);
    overlays_.trace_nav_bar->raise();
  }
  SyncActionBarOverlay();
}

void CanvasWidget::SetHintsMode(HintsMode mode) {
  if (overlays_.hints_panel) {
    overlays_.hints_panel->SetMode(mode);
    LayoutOverlayWidgets();
  }
}

bool CanvasWidget::HasMultiSelectionBox() const {
  std::size_t count = interaction_.selection.blocks.size() +
                      interaction_.selection.annotations.size() +
                      interaction_.selection.area_ids.size();
  if (interaction_.selection.selected_area_id != 0 &&
      interaction_.selection.area_ids.count(
          interaction_.selection.selected_area_id) == 0) {
    ++count;
  }
  return count >= 2;
}

bool CanvasWidget::ComputeSelectionWorldBounds(
    localroute::Rect* out_bounds, bool include_internal_wires,
    bool include_visible_labels) const {
  if (!out_bounds) {
    return false;
  }
  const auto& view = ActiveView();
  const auto& blocks = view.all_blocks();
  double min_l = std::numeric_limits<double>::max();
  double min_t = std::numeric_limits<double>::max();
  double max_r = std::numeric_limits<double>::lowest();
  double max_b = std::numeric_limits<double>::lowest();
  // Only measure labels actually drawn by DrawLayer3BlocksAndAnnotations.
  const bool include_names = include_visible_labels && zoom_ >= 0.15 &&
                             zoom_ * 9.0 >= theme_config_.text_lod_screen_px;
  bool ok = false;
  for (localroute::Id id : interaction_.selection.blocks) {
    const auto it = blocks.find(id);
    if (it == blocks.end()) continue;
    const localroute::Rect& wr = it->second.rect;
    min_l = std::min(min_l, wr.l);
    min_t = std::min(min_t, wr.t);
    max_r = std::max(max_r, wr.r);
    max_b = std::max(max_b, wr.b);
    ok = true;
  }
  if (include_names && ok) {
    const bool filter_perimeter = interaction_.selection.blocks.size() > 256;
    const double base_min_l = min_l;
    const double base_min_t = min_t;
    const double base_max_r = max_r;
    const double base_max_b = max_b;
    constexpr double kEstVert = 48.0;
    for (localroute::Id id : interaction_.selection.blocks) {
      if (!canvas_model_.BlockShouldShowName(id, false, true)) continue;
      if (filter_perimeter) {
        const auto it = blocks.find(id);
        if (it == blocks.end()) continue;
        const localroute::Rect& wr = it->second.rect;
        const CanvasBlockState* bs = canvas_model_.FindBlock(id);
        const double est_half_w = std::max(
            120.0, bs ? static_cast<double>(bs->name.size()) * 12.0 : 120.0);
        if (wr.l - est_half_w >= base_min_l &&
            wr.r + est_half_w <= base_max_r && wr.t - kEstVert >= base_min_t &&
            wr.b + kEstVert <= base_max_b) {
          continue;
        }
      }
      const localroute::Rect nr = ComputeBlockNameWorldRect(id, false, true);
      if (nr.r > nr.l && nr.b > nr.t) {
        min_l = std::min(min_l, nr.l);
        min_t = std::min(min_t, nr.t);
        max_r = std::max(max_r, nr.r);
        max_b = std::max(max_b, nr.b);
      }
    }
  }
  if (include_internal_wires || interaction_.selection.blocks.empty()) {
    for (const CanvasAnnotation& ann : canvas_model_.annotations()) {
      const bool sel =
          (ann.kind == CanvasAnnotationKind::kArea)
              ? (interaction_.selection.area_ids.count(ann.id) != 0 ||
                 interaction_.selection.selected_area_id == ann.id)
              : (interaction_.selection.annotations.count(ann.id) != 0);
      if (!sel) continue;
      min_l = std::min(min_l, ann.rect.l);
      min_t = std::min(min_t, ann.rect.t);
      max_r = std::max(max_r, ann.rect.r);
      max_b = std::max(max_b, ann.rect.b);
      ok = true;
    }
  }
  if (!ok) {
    return false;
  }
  if (include_internal_wires && !interaction_.selection.blocks.empty()) {
    constexpr double kWirePad = 4.0;
    const auto& conns = view.all_conns();
    const auto& routes = view.all_routes();
    if (interaction_.selection.blocks.size() * 4 < conns.size()) {
      for (localroute::Id id : interaction_.selection.blocks) {
        for (localroute::Id cid : view.adjacent_conns(id)) {
          const auto cit = conns.find(cid);
          if (cit == conns.end() || cit->second.src != id ||
              interaction_.selection.blocks.count(cit->second.dst) == 0) {
            continue;
          }
          const auto rit = routes.find(cid);
          if (rit == routes.end() ||
              rit->second.status != localroute::Status::kValid ||
              rit->second.points.empty()) {
            continue;
          }
          for (const localroute::Point& pt : rit->second.points) {
            if (!std::isfinite(pt.x) || !std::isfinite(pt.y)) continue;
            min_l = std::min(min_l, pt.x - kWirePad);
            min_t = std::min(min_t, pt.y - kWirePad);
            max_r = std::max(max_r, pt.x + kWirePad);
            max_b = std::max(max_b, pt.y + kWirePad);
          }
        }
      }
    } else {
      for (const CachedRoute& cr : scene_.routing.route_cache) {
        if (cr.status != localroute::Status::kValid) continue;
        if (!std::isfinite(cr.bounds.l) || !std::isfinite(cr.bounds.t) ||
            !std::isfinite(cr.bounds.r) || !std::isfinite(cr.bounds.b)) {
          continue;
        }
        if (cr.bounds.l - kWirePad >= min_l &&
            cr.bounds.t - kWirePad >= min_t &&
            cr.bounds.r + kWirePad <= max_r &&
            cr.bounds.b + kWirePad <= max_b) {
          continue;
        }
        if (interaction_.selection.blocks.count(cr.src) == 0 ||
            interaction_.selection.blocks.count(cr.dst) == 0) {
          continue;
        }
        min_l = std::min(min_l, cr.bounds.l - kWirePad);
        min_t = std::min(min_t, cr.bounds.t - kWirePad);
        max_r = std::max(max_r, cr.bounds.r + kWirePad);
        max_b = std::max(max_b, cr.bounds.b + kWirePad);
      }
    }
  }
  *out_bounds = {min_l, min_t, max_r, max_b};
  return true;
}

bool CanvasWidget::AreHighlightedConnsSingleNet(
    localroute::Id* out_anchor_cid) const {
  if (interaction_.selection.highlighted_conns.empty()) return false;
  const auto& view = ActiveView();
  const auto& all_conns = view.all_conns();
  bool any_physical = false;
  for (localroute::Id cid : interaction_.selection.highlighted_conns) {
    if (!all_conns.count(cid)) return false;
    const CanvasSignalState* sig = canvas_model_.FindSignal(cid);
    if (sig && sig->type == SignalType::kPhysical) {
      any_physical = true;
    }
  }
  static const std::unordered_map<localroute::Id, std::uint64_t> kEmptyNetIds;
  const auto& net_ids =
      any_physical ? CachedConnectionNetIds() : kEmptyNetIds;
  auto net_of = [&](localroute::Id cid) -> std::uint64_t {
    if (any_physical) {
      const auto nit = net_ids.find(cid);
      if (nit != net_ids.end()) return nit->second;
    }
    const localroute::Conn& c = all_conns.at(cid);
    return (static_cast<std::uint64_t>(c.src) << 32) |
           static_cast<std::uint64_t>(c.sp);
  };
  bool have_first = false;
  std::uint64_t first_net = 0;
  localroute::Id min_cid = 0;
  for (localroute::Id cid : interaction_.selection.highlighted_conns) {
    const std::uint64_t nk = net_of(cid);
    if (!have_first) {
      have_first = true;
      first_net = nk;
      min_cid = cid;
    } else {
      if (nk != first_net) return false;
      min_cid = std::min(min_cid, cid);
    }
  }
  if (out_anchor_cid) {
    *out_anchor_cid =
        (interaction_.selection.last_signal_click_conn_id != 0 &&
         interaction_.selection.highlighted_conns.count(
             interaction_.selection.last_signal_click_conn_id) != 0)
            ? interaction_.selection.last_signal_click_conn_id
            : min_cid;
  }
  return true;
}

void CanvasWidget::SyncActionBarOverlay() {
  if (!overlays_.action_bar) return;
  if (interaction_.pointer.drag_kind != DragKind::kNone ||
      interaction_.pointer.selection_mode || is_canvas_locked()) {
    overlays_.action_bar->hide();
    return;
  }
  const auto& view = ActiveView();

  auto place_action_bar = [&](const QRectF& target_screen, bool right_align) {
    const double bar_w = static_cast<double>(overlays_.action_bar->width());
    const double bar_h = static_cast<double>(overlays_.action_bar->height());
    const double max_x = std::max(8.0, static_cast<double>(width()) - bar_w - 8.0);
    const double max_y = std::max(8.0, static_cast<double>(height()) - bar_h - 8.0);

    QRectF top_pills_rect;
    if (overlays_.explorer_toggle_pill &&
        overlays_.explorer_toggle_pill->isVisible()) {
      top_pills_rect = top_pills_rect.united(
          QRectF(overlays_.explorer_toggle_pill->geometry()));
    }
    if (overlays_.browser_toggle_pill &&
        overlays_.browser_toggle_pill->isVisible()) {
      top_pills_rect = top_pills_rect.united(
          QRectF(overlays_.browser_toggle_pill->geometry()));
    }
    if (!top_pills_rect.isEmpty()) {
      top_pills_rect = top_pills_rect.adjusted(-4.0, -4.0, 6.0, 6.0);
    }
    QRectF palette_rect;
    if (overlays_.editor_palette && overlays_.editor_palette->isVisible()) {
      palette_rect = QRectF(overlays_.editor_palette->geometry())
                         .adjusted(-4.0, -4.0, 6.0, 6.0);
    }

    const double preferred_x = right_align
                                   ? (target_screen.right() - bar_w)
                                   : (target_screen.center().x() - bar_w * 0.5);
    double x = std::clamp(preferred_x, 8.0, max_x);
    const double y_above =
        target_screen.top() - bar_h - ThemeTokens::kActionBarOffsetPx;
    const double y_below =
        target_screen.bottom() + ThemeTokens::kActionBarOffsetPx;
    bool flip_below = (y_above < 8.0);
    if (!flip_below && !top_pills_rect.isEmpty() &&
        QRectF(x, y_above, bar_w, bar_h).intersects(top_pills_rect)) {
      flip_below = true;
    }
    double y = flip_below ? y_below : y_above;
    if (!palette_rect.isEmpty() &&
        QRectF(x, y, bar_w, bar_h).intersects(palette_rect)) {
      x = std::clamp(palette_rect.right() + 2.0, 8.0, max_x);
      if (!flip_below && !top_pills_rect.isEmpty() &&
          QRectF(x, y, bar_w, bar_h).intersects(top_pills_rect)) {
        y = y_below;
      }
    }
    y = std::clamp(y, 8.0, max_y);
    overlays_.action_bar->move(static_cast<int>(x), static_cast<int>(y));
    overlays_.action_bar->show();
    overlays_.action_bar->raise();
  };

  if (!interaction_.selection.blocks.empty()) {
    const bool has_other_sel =
        !interaction_.selection.highlighted_conns.empty() ||
        !interaction_.selection.dangling_ids.empty() ||
        !interaction_.selection.annotations.empty() ||
        !interaction_.selection.area_ids.empty() ||
        interaction_.selection.selected_area_id != 0;
    const bool is_single_block =
        (interaction_.selection.blocks.size() == 1 && !has_other_sel);
    localroute::Rect sel_world{};
    const bool multi = !is_single_block;
    if (!ComputeSelectionWorldBounds(&sel_world, multi, multi)) {
      overlays_.action_bar->hide();
      return;
    }
    const QRectF bounds =
        QRectF(WorldToScreen(QPointF(sel_world.l, sel_world.t)),
               WorldToScreen(QPointF(sel_world.r, sel_world.b)))
            .normalized();
    if (is_single_block) {
      const localroute::Id bid = *interaction_.selection.blocks.begin();
      const CanvasBlockState* vis = canvas_model_.FindBlock(bid);
      const bool commented = vis && (vis->commented_out || vis->commented_through);
      const bool name_shown = canvas_model_.BlockShouldShowName(bid, false, true);
      const bool is_bus =
          vis && (vis->shape == BlockShape::kInBusElement ||
                  vis->shape == BlockShape::kOutBusElement);
      const bool bus_compact = vis && vis->bus_compact_notation;
      overlays_.action_bar->Configure(
          FloatingActionBarWidget::TargetKind::kSingleBlock,
          overlays_.action_bar->is_expanded(), commented, name_shown, is_bus,
          bus_compact, false);
    } else {
      overlays_.action_bar->Configure(
          FloatingActionBarWidget::TargetKind::kMultiSelect,
          overlays_.action_bar->is_expanded(), false, false, false, false,
          false);
    }
    place_action_bar(bounds, /*right_align=*/true);
    return;
  }

  const bool no_non_conn_selection =
      interaction_.selection.dangling_ids.empty() &&
      interaction_.selection.annotations.empty() &&
      interaction_.selection.area_ids.empty() &&
      interaction_.selection.selected_area_id == 0;
  localroute::Id anchor_cid = 0;
  if (no_non_conn_selection && AreHighlightedConnsSingleNet(&anchor_cid)) {
    QPointF anchor_world;
    bool have_anchor = false;
    if (interaction_.selection.has_last_signal_click &&
        interaction_.selection.highlighted_conns.count(
            interaction_.selection.last_signal_click_conn_id) != 0 &&
        view.all_conns().count(
            interaction_.selection.last_signal_click_conn_id) != 0) {
      anchor_world = interaction_.selection.last_signal_click_world;
      have_anchor = true;
    } else {
      const auto rit = view.all_routes().find(anchor_cid);
      if (rit != view.all_routes().end() && rit->second.points.size() >= 2) {
        const auto& pts = rit->second.points;
        const localroute::Point mp = pts[pts.size() / 2];
        anchor_world = QPointF(mp.x, mp.y);
        have_anchor = true;
      } else if (view.all_conns().count(anchor_cid)) {
        const auto preview = view.Preview(anchor_cid);
        if (preview.size() >= 2) {
          const localroute::Point mp = preview[preview.size() / 2];
          anchor_world = QPointF(mp.x, mp.y);
          have_anchor = true;
        }
      }
    }
    if (have_anchor) {
      const QPointF sp = WorldToScreen(anchor_world);
      bool all_logged = !interaction_.selection.highlighted_conns.empty();
      for (localroute::Id cid : interaction_.selection.highlighted_conns) {
        const CanvasSignalState* sig = canvas_model_.FindSignal(cid);
        if (!sig || !sig->logged) {
          all_logged = false;
          break;
        }
      }
      overlays_.action_bar->Configure(
          FloatingActionBarWidget::TargetKind::kSignalLine,
          overlays_.action_bar->is_expanded(), false, false, false, false,
          all_logged);
      place_action_bar(QRectF(sp.x() - 1.0, sp.y() - 4.0, 2.0, 8.0),
                       /*right_align=*/false);
      return;
    }
  }
  if (interaction_.pointer.has_empty_box_cue &&
      interaction_.selection.blocks.empty() &&
      interaction_.selection.highlighted_conns.empty() &&
      no_non_conn_selection) {
    overlays_.action_bar->Configure(
        FloatingActionBarWidget::TargetKind::kEmptyMarquee, true, false, false,
        false, false, false);
    const QPointF tl =
        WorldToScreen(QPointF(interaction_.pointer.empty_box_world_rect.l,
                              interaction_.pointer.empty_box_world_rect.t));
    const QPointF br =
        WorldToScreen(QPointF(interaction_.pointer.empty_box_world_rect.r,
                              interaction_.pointer.empty_box_world_rect.b));
    const QRectF box_screen = QRectF(tl, br).normalized();
    const double left_min =
        (overlays_.editor_palette && overlays_.editor_palette->isVisible())
            ? static_cast<double>(overlays_.editor_palette->x() +
                                  overlays_.editor_palette->width() + 8)
            : 8.0;
    const double top_min =
        (overlays_.explorer_toggle_pill &&
         overlays_.explorer_toggle_pill->isVisible())
            ? static_cast<double>(overlays_.explorer_toggle_pill->y() +
                                  overlays_.explorer_toggle_pill->height() + 8)
            : 8.0;
    const double max_x = std::max(
        left_min,
        static_cast<double>(width() - overlays_.action_bar->width() - 8));
    const double max_y = std::max(
        top_min,
        static_cast<double>(height() - overlays_.action_bar->height() - 8));
    const double x = std::clamp(
        box_screen.center().x() - overlays_.action_bar->width() * 0.5, left_min,
        max_x);
    double y = box_screen.top() - overlays_.action_bar->height() - 8.0;
    if (y < top_min) {
      y = box_screen.bottom() + 8.0;
    }
    y = std::clamp(y, top_min, max_y);
    overlays_.action_bar->move(static_cast<int>(x), static_cast<int>(y));
    overlays_.action_bar->show();
    overlays_.action_bar->raise();
    return;
  }
  overlays_.action_bar->hide();
}

void CanvasWidget::HandleActionBarCommand(const QString& action_id,
                                          const QPoint& global_pos) {
  if (action_id == QStringLiteral("related_blocks")) {
    if (interaction_.selection.blocks.size() != 1) return;
    const localroute::Id bid = *interaction_.selection.blocks.begin();
    const CanvasBlockState* vis = canvas_model_.FindBlock(bid);
    std::vector<localroute::Id> peers;
    if (vis && !vis->tag.empty()) {
      for (const auto& kv : canvas_model_.blocks()) {
        if (kv.second.tag == vis->tag) {
          interaction_.selection.blocks.insert(kv.first);
          if (kv.first != bid) peers.push_back(kv.first);
        }
      }
    } else {
      const auto& view = ActiveView();
      for (localroute::Id cid : view.adjacent_conns(bid)) {
        const auto cit = view.all_conns().find(cid);
        if (cit == view.all_conns().end()) continue;
        const localroute::Id other =
            cit->second.src == bid ? cit->second.dst : cit->second.src;
        if (other != bid && view.all_blocks().count(other)) {
          interaction_.selection.blocks.insert(other);
          peers.push_back(other);
        }
      }
    }
    if (!peers.empty()) {
      std::sort(peers.begin(), peers.end());
      peers.erase(std::unique(peers.begin(), peers.end()), peers.end());
      if (interaction_.selection.related_anchor_block_id != bid) {
        interaction_.selection.related_anchor_block_id = bid;
        interaction_.selection.related_jump_index = 0;
      }
      const localroute::Id target =
          peers[static_cast<std::size_t>(
                    interaction_.selection.related_jump_index) %
                peers.size()];
      ++interaction_.selection.related_jump_index;
      const auto& blocks = ActiveView().all_blocks();
      if (const auto bit = blocks.find(target); bit != blocks.end()) {
        const localroute::Rect& r = bit->second.rect;
        PanViewportCenterTo(QPointF((r.l + r.r) * 0.5, (r.t + r.b) * 0.5));
      }
    }
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }
  if (action_id == QStringLiteral("trace_source")) {
    localroute::Id anchor_cid = 0;
    if (AreHighlightedConnsSingleNet(&anchor_cid)) {
      std::vector<localroute::Id> seeds(
          interaction_.selection.highlighted_conns.begin(),
          interaction_.selection.highlighted_conns.end());
      std::sort(seeds.begin(), seeds.end());
      StartSignalTraceSelection(seeds, anchor_cid, true);
    }
    return;
  }
  if (action_id == QStringLiteral("trace_dest")) {
    localroute::Id anchor_cid = 0;
    if (AreHighlightedConnsSingleNet(&anchor_cid)) {
      std::vector<localroute::Id> seeds(
          interaction_.selection.highlighted_conns.begin(),
          interaction_.selection.highlighted_conns.end());
      std::sort(seeds.begin(), seeds.end());
      StartSignalTraceSelection(seeds, anchor_cid, false);
    }
    return;
  }

  if (GuardCanvasLocked()) return;

  if (action_id == QStringLiteral("comment_out")) {
    ToggleCommentOutSelection();
  } else if (action_id == QStringLiteral("auto_route")) {
    AutoRouteSelection();
  } else if (action_id == QStringLiteral("toggle_name") &&
             interaction_.selection.blocks.size() == 1) {
    const localroute::Id bid = *interaction_.selection.blocks.begin();
    if (CanvasBlockState* b = canvas_model_.FindBlock(bid)) {
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kFormatBlocks;
      cmd.block_visuals.emplace_back(bid, *b);
      const bool currently_shown =
          canvas_model_.BlockShouldShowName(bid, false, true);
      b->force_show_name = !currently_shown;
      b->force_hide_name = currently_shown;
      cmd.after_block_visuals.emplace_back(bid, *b);
      PushEditPayload(std::move(cmd), QStringLiteral("Toggle Block Name"));
      SyncActionBarOverlay();
      update();
    }
  } else if (action_id == QStringLiteral("flip_name") &&
             interaction_.selection.blocks.size() == 1) {
    const localroute::Id bid = *interaction_.selection.blocks.begin();
    if (CanvasBlockState* b = canvas_model_.FindBlock(bid)) {
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kFormatBlocks;
      cmd.block_visuals.emplace_back(bid, *b);
      switch (b->name_placement) {
        case NamePlacement::kBelow:
          b->name_placement = NamePlacement::kAbove;
          break;
        case NamePlacement::kAbove:
          b->name_placement = NamePlacement::kBelow;
          break;
        case NamePlacement::kLeft:
          b->name_placement = NamePlacement::kRight;
          break;
        case NamePlacement::kRight:
          b->name_placement = NamePlacement::kLeft;
          break;
      }
      cmd.after_block_visuals.emplace_back(bid, *b);
      PushEditPayload(std::move(cmd), QStringLiteral("Flip Block Name"));
      SyncActionBarOverlay();
      update();
    }
  } else if (action_id == QStringLiteral("copy_format") &&
             interaction_.selection.blocks.size() == 1) {
    StartFormatPainter(*interaction_.selection.blocks.begin());
  } else if (action_id == QStringLiteral("create_area_from_marquee") &&
             interaction_.pointer.has_empty_box_cue) {
    if (!CheckIdCapacity(scene_.routing.next_annotation_id)) return;
    CanvasAnnotation area;
    area.id = scene_.routing.next_annotation_id++;
    area.kind = CanvasAnnotationKind::kArea;
    area.rect = {interaction_.pointer.empty_box_world_rect.l,
                 interaction_.pointer.empty_box_world_rect.t,
                 std::max(interaction_.pointer.empty_box_world_rect.l + 40.0,
                          interaction_.pointer.empty_box_world_rect.r),
                 std::max(interaction_.pointer.empty_box_world_rect.t + 32.0,
                          interaction_.pointer.empty_box_world_rect.b)};
    area.text = "Area";
    area.z_order = canvas_model_.NextZOrder();
    interaction_.pointer.has_empty_box_cue = false;
    EditPayload cmd;
    cmd.kind = EditPayload::Kind::kModifyAnnotations;
    cmd.before_annotations = canvas_model_.annotations();
    canvas_model_.annotations().push_back(std::move(area));
    cmd.after_annotations = canvas_model_.annotations();
    PushEditPayload(std::move(cmd), QStringLiteral("Create Area"));
    SyncActionBarOverlay();
    update();
  } else if (action_id == QStringLiteral("create_subsystem_from_marquee") &&
             interaction_.pointer.has_empty_box_cue) {
    const QPointF center((interaction_.pointer.empty_box_world_rect.l +
                          interaction_.pointer.empty_box_world_rect.r) *
                             0.5,
                         (interaction_.pointer.empty_box_world_rect.t +
                          interaction_.pointer.empty_box_world_rect.b) *
                             0.5);
    interaction_.pointer.has_empty_box_cue = false;
    BlockTemplate subsystem;
    subsystem.name = QStringLiteral("Subsystem");
    subsystem.block_name = subsystem.name;
    subsystem.width = 120.0;
    subsystem.height = 72.0;
    subsystem.left_pins = 1;
    subsystem.right_pins = 1;
    subsystem.shape = BlockShape::kSubsystem;
    (void)AddBlockFromTemplate(subsystem, center);
    SyncActionBarOverlay();
    update();
  } else if (action_id == QStringLiteral("toggle_bus_notation") &&
             interaction_.selection.blocks.size() == 1) {
    if (GuardCanvasLocked()) return;
    const localroute::Id bid = *interaction_.selection.blocks.begin();
    if (CanvasBlockState* b = canvas_model_.FindBlock(bid)) {
      EditPayload cmd;
      cmd.kind = EditPayload::Kind::kFormatBlocks;
      cmd.block_visuals.emplace_back(bid, *b);
      b->bus_compact_notation = !b->bus_compact_notation;
      cmd.after_block_visuals.emplace_back(bid, *b);
      PushEditPayload(std::move(cmd), QStringLiteral("Toggle Bus Notation"));
      SyncActionBarOverlay();
      update();
    }
  } else if (action_id == QStringLiteral("create_subsystem")) {
    CreateSubsystemFromSelection();
  } else if (action_id == QStringLiteral("create_area")) {
    CreateAreaFromSelection();
  } else if (action_id == QStringLiteral("create_bus")) {
    // Wrap multi-selection right outputs into a Mux/Bus Creator block.
    if (!interaction_.selection.blocks.empty()) {
      double max_r = std::numeric_limits<double>::lowest();
      double sum_y = 0.0;
      int cnt = 0;
      for (localroute::Id id : interaction_.selection.blocks) {
        if (ActiveView().all_blocks().count(id)) {
          const auto& r = ActiveView().block(id).rect;
          max_r = std::max(max_r, r.r);
          sum_y += (r.t + r.b) * 0.5;
          ++cnt;
        }
      }
      if (cnt > 0) {
        BlockTemplate bus;
        bus.name = QStringLiteral("Bus Creator");
        bus.block_name = bus.name;
        bus.type_id = QStringLiteral("builtin.routing.bus_creator");
        bus.kind = BlockKind::kBusCreator;
        bus.shape = BlockShape::kNarrowBar;
        bus.width = ThemeTokens::kMuxBarWorldWidthPx;
        bus.height = std::max(48.0, cnt * 24.0);
        bus.left_pins = cnt;
        bus.right_pins = 1;
        AddBlockFromTemplate(bus, QPointF(max_r + 80.0, sum_y / cnt));
      }
    }
  } else if (action_id == QStringLiteral("align_menu")) {
    QMenu menu(this);
    QAction* al = menu.addAction("Align Left");
    QAction* ac = menu.addAction("Align Center");
    QAction* ar = menu.addAction("Align Right");
    QAction* at = menu.addAction("Align Top");
    QAction* am = menu.addAction("Align Middle");
    QAction* ab = menu.addAction("Align Bottom");
    menu.addSeparator();
    QAction* dh = menu.addAction("Distribute Horizontally");
    QAction* dv = menu.addAction("Distribute Vertically");
    dh->setEnabled(interaction_.selection.blocks.size() > 2);
    dv->setEnabled(interaction_.selection.blocks.size() > 2);
    menu.addSeparator();
    QAction* mw = menu.addAction("Match Width");
    QAction* mh = menu.addAction("Match Height");
    QAction* mb = menu.addAction("Match Both");
    QAction* c = menu.exec(global_pos);
    if (c == al) AlignSelection(0);
    else if (c == ac) AlignSelection(1);
    else if (c == ar) AlignSelection(2);
    else if (c == at) AlignSelection(3);
    else if (c == am) AlignSelection(4);
    else if (c == ab) AlignSelection(5);
    else if (c == dh) DistributeSelection(true);
    else if (c == dv) DistributeSelection(false);
    else if (c == mw) MatchSizeSelection(true, false);
    else if (c == mh) MatchSizeSelection(false, true);
    else if (c == mb) MatchSizeSelection(true, true);
  } else if (action_id == QStringLiteral("convert_goto_from")) {
    localroute::Id anchor_cid = 0;
    if (AreHighlightedConnsSingleNet(&anchor_cid)) {
      ConvertWireToGotoFrom(anchor_cid);
    }
  } else if (action_id == QStringLiteral("toggle_log") &&
             !interaction_.selection.highlighted_conns.empty()) {
    bool all_logged = true;
    for (localroute::Id cid : interaction_.selection.highlighted_conns) {
      const CanvasSignalState* sig = canvas_model_.FindSignal(cid);
      if (!sig || !sig->logged) {
        all_logged = false;
        break;
      }
    }
    EditSelectedSignalFlags(
        QStringLiteral("Toggle Signal Logging"),
        [all_logged](auto& flags) { flags.logged = !all_logged; });
  }
}

void CanvasWidget::StartFormatPainter(localroute::Id source_block_id) {
  if (GuardCanvasLocked()) return;
  const CanvasBlockState* src = canvas_model_.FindBlock(source_block_id);
  if (!src) return;
  format_painter_active_ = true;
  format_painter_source_ = *src;
  setCursor(canvas_cursors::PaintbrushCursor());
  update();
}

void CanvasWidget::ApplyFormatPainterToBlock(localroute::Id target_block_id) {
  if (GuardCanvasLocked()) return;
  CanvasBlockState* dst = canvas_model_.FindBlock(target_block_id);
  if (!dst) return;
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kFormatBlocks;
  cmd.block_visuals.emplace_back(target_block_id, *dst);
  dst->foreground_color = format_painter_source_.foreground_color;
  dst->fill_color = format_painter_source_.fill_color;
  dst->shadow_enabled = format_painter_source_.shadow_enabled;
  dst->show_shadow_accent = format_painter_source_.show_shadow_accent;
  dst->font_family = format_painter_source_.font_family;
  dst->font_size = format_painter_source_.font_size;
  cmd.after_block_visuals.emplace_back(target_block_id, *dst);
  PushEditPayload(std::move(cmd), QStringLiteral("Apply Formatting"));
  update();
}

void CanvasWidget::ExitFormatPainter() {
  if (!format_painter_active_) return;
  format_painter_active_ = false;
  setCursor(Qt::ArrowCursor);
  update();
}

void CanvasWidget::StartSignalTrace(localroute::Id conn_id, bool to_source) {
  StartSignalTraceSelection({conn_id}, conn_id, to_source);
}

void CanvasWidget::StartSignalTraceSelection(
    const std::vector<localroute::Id>& seed_conns, localroute::Id anchor_conn,
    bool to_source) {
  const auto& view = ActiveView();
  if (seed_conns.empty() || !view.all_conns().count(anchor_conn)) return;
  trace_state_ = TraceState{};
  trace_state_.active = true;
  trace_state_.trace_to_source = to_source;
  trace_state_.anchor_conn = anchor_conn;

  std::queue<localroute::Id> q;
  for (localroute::Id cid : seed_conns) {
    if (view.all_conns().count(cid)) {
      q.push(cid);
    }
  }
  if (q.empty()) {
    trace_state_ = TraceState{};
    return;
  }
  while (!q.empty()) {
    const localroute::Id cur = q.front();
    q.pop();
    if (!trace_state_.traced_conns.insert(cur).second) continue;
    const auto cit = view.all_conns().find(cur);
    if (cit == view.all_conns().end()) continue;
    const localroute::Id blk_id = to_source ? cit->second.src : cit->second.dst;
    trace_state_.traced_blocks.insert(blk_id);
    for (localroute::Id adj : view.adjacent_conns(blk_id)) {
      const auto acit = view.all_conns().find(adj);
      if (acit == view.all_conns().end()) continue;
      const bool next_hop = to_source ? (acit->second.dst == blk_id)
                                      : (acit->second.src == blk_id);
      if (next_hop && !trace_state_.traced_conns.count(adj)) {
        if (q.empty()) {
          q.push(adj);
        } else {
          trace_state_.candidate_conns.push_back(adj);
        }
      }
    }
  }
  SetHintsMode(HintsMode::kSignalTracing);
  if (overlays_.trace_nav_bar) {
    overlays_.trace_nav_bar->SetInfo(
        to_source ? QStringLiteral("Trace to Source")
                  : QStringLiteral("Trace to Destination"),
        trace_state_.active_candidate_idx,
        static_cast<int>(trace_state_.candidate_conns.size()));
    overlays_.trace_nav_bar->show();
    LayoutOverlayWidgets();
  }
  update();
}

void CanvasWidget::StepSignalTrace(bool forward) {
  if (!trace_state_.active) return;
  const auto& view = ActiveView();
  const auto cit = view.all_conns().find(trace_state_.anchor_conn);
  if (cit == view.all_conns().end()) return;
  const localroute::Id blk = forward ? cit->second.dst : cit->second.src;
  for (localroute::Id adj : view.adjacent_conns(blk)) {
    const auto acit = view.all_conns().find(adj);
    if (acit == view.all_conns().end()) continue;
    if ((forward && acit->second.src == blk) ||
        (!forward && acit->second.dst == blk)) {
      StartSignalTrace(adj, !forward);
      return;
    }
  }
}

void CanvasWidget::CycleTraceCandidate(int delta) {
  if (!trace_state_.active || trace_state_.candidate_conns.empty()) return;
  const int n = static_cast<int>(trace_state_.candidate_conns.size());
  trace_state_.active_candidate_idx =
      (trace_state_.active_candidate_idx + delta % n + n) % n;
  if (overlays_.trace_nav_bar) {
    overlays_.trace_nav_bar->SetInfo(
        trace_state_.trace_to_source ? QStringLiteral("Trace to Source")
                                     : QStringLiteral("Trace to Destination"),
        trace_state_.active_candidate_idx, n);
  }
  update();
}

void CanvasWidget::ClearSignalTrace() {
  if (!trace_state_.active) return;
  trace_state_ = TraceState{};
  if (overlays_.trace_nav_bar) overlays_.trace_nav_bar->hide();
  SetHintsMode(interaction_.pointer.selection_mode
                   ? HintsMode::kKeyboardSelection
                   : HintsMode::kMovement);
  update();
}

void CanvasWidget::ConvertWireToGotoFrom(localroute::Id conn_id) {
  if (GuardCanvasLocked()) return;
  const auto& view = ActiveView();
  const auto cit = view.all_conns().find(conn_id);
  if (cit == view.all_conns().end()) return;
  const localroute::Conn orig = cit->second;
  const localroute::Point a = PinPos(view.block(orig.src), orig.sp);
  const localroute::Point b = PinPos(view.block(orig.dst), orig.dp);
  // Goto/From keys are page-local. A user can already have chosen even a
  // generated-looking key, including on an unpaired or legacy endpoint.
  const std::string base = "tag_" + std::to_string(conn_id);
  std::string tag = base;
  {
    std::unordered_set<std::string_view> used;
    for (const auto& entry : canvas_model_.blocks()) {
      const auto& block = entry.second;
      if (block.IsGotoOrFrom()) used.insert(block.EffectiveTag());
    }
    for (std::size_t suffix = 1; used.count(tag); ++suffix)
      tag = base + "_" + std::to_string(suffix);
  }

  if (!CheckIdCapacity(scene_.routing.next_block_id, 2) ||
      !CheckIdCapacity(scene_.routing.next_conn_id, 2))
    return;
  scene_.pages.undo_stack->beginMacro(QStringLiteral("Convert to Goto & From"));
  ClearAllSelectionSets();
  interaction_.selection.highlighted_conns.insert(conn_id);
  DeleteSelection();
  canvas_model_.ClearHealingPrompts();

  BlockTemplate go;
  go.name = QStringLiteral("Goto");
  go.block_name = QStringLiteral("Goto");
  go.kind = BlockKind::kGoto;
  go.shape = BlockShape::kGoto;
  go.width = 74.0;
  go.height = 34.0;
  go.left_pins = 1;
  go.right_pins = 0;
  go.main_parameter = QString::fromStdString(tag);
  const localroute::Id gid = AddBlockFromTemplate(go, QPointF(a.x + 65.0, a.y));

  BlockTemplate fr;
  fr.name = QStringLiteral("From");
  fr.block_name = QStringLiteral("From");
  fr.kind = BlockKind::kFrom;
  fr.shape = BlockShape::kFrom;
  fr.width = 74.0;
  fr.height = 34.0;
  fr.left_pins = 0;
  fr.right_pins = 1;
  fr.main_parameter = QString::fromStdString(tag);
  const localroute::Id fid = AddBlockFromTemplate(fr, QPointF(b.x - 65.0, b.y));

  AddWire(orig.src, orig.sp, gid, 100);
  AddWire(fid, 200, orig.dst, orig.dp);
  scene_.pages.undo_stack->endMacro();
}

