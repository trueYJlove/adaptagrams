// Block creation, clipboard copy/cut/paste, selection, and alignment ops.
// Implements template spawning, multi-block alignment, and deletion flows.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <QBuffer>
#include <QClipboard>
#include <QDateTime>
#include <QDebug>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QScreen>
#include <QtGlobal>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <stdexcept>
#include <utility>

#include "canvas/core/interaction_config.h"
#include "canvas/core/theme_config.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"

using namespace canvas::core;

using namespace canvas_geometry;

localroute::Id CanvasWidget::AddBlockFromTemplate(const BlockTemplate& tmpl,
                                                  QPointF world_center) {
  if (GuardCanvasLocked()) return 0;
  if (!CheckIdCapacity(scene_.routing.next_block_id)) return 0;
  return AddPreparedBlock(tmpl, PrepareBlockPlacement(tmpl, world_center));
}

CanvasWidget::BlockPlacement CanvasWidget::PrepareBlockPlacement(
    const BlockTemplate& tmpl, QPointF world_center) const {
  const QString default_name =
      tmpl.block_name.isEmpty() ? tmpl.name : tmpl.block_name;
  std::string default_name_utf8 = default_name.toUtf8().toStdString();
  const auto& registry = canvas::core::BlockRegistry::Default();
  const canvas::core::BlockDescriptor* desc =
      !tmpl.type_id.isEmpty()
          ? registry.FindByTypeId(tmpl.type_id.toUtf8().toStdString())
          : registry.FindBestMatch(tmpl.shape, default_name_utf8);
  const BlockKind eff_kind = (tmpl.kind != BlockKind::kGeneric)
                                 ? tmpl.kind
                                 : (desc ? desc->kind : BlockKind::kGeneric);
  const bool is_signal_bus_bar = tmpl.shape == BlockShape::kNarrowBar &&
                                 (eff_kind == BlockKind::kBusCreator ||
                                  eff_kind == BlockKind::kBusSelector);
  const bool preserve_exact_size =
      tmpl.shape == BlockShape::kBusbar || eff_kind == BlockKind::kBusbar ||
      tmpl.type_id.startsWith(QStringLiteral("builtin.power."));
  double min_h =
      preserve_exact_size
          ? tmpl.height
          : std::max(tmpl.height,
                     std::max(tmpl.left_pins, tmpl.right_pins) * 20.0 + 16.0);
  double min_w =
      tmpl.shape == BlockShape::kNarrowBar
          ? (theme_config_.mux_bar_world_width_px +
             (is_signal_bus_bar ? 2.0 : 0.0))
          : (preserve_exact_size
                 ? tmpl.width
                 : std::max(tmpl.width,
                            std::max(tmpl.top_pins, tmpl.bottom_pins) * 24.0 +
                                20.0));
  if (tmpl.shape == BlockShape::kSumCircle && !preserve_exact_size) {
    const double side = std::max(min_w, min_h);
    min_w = side;
    min_h = side;
  }
  ClampBlockDimensions(&min_w, &min_h,
                       interaction_config_.minimum_block_size_px);
  const localroute::Rect rect{
      world_center.x() - min_w * 0.5, world_center.y() - min_h * 0.5,
      world_center.x() + min_w * 0.5, world_center.y() + min_h * 0.5};
  return {std::move(default_name_utf8), desc, eff_kind, rect};
}

localroute::Id CanvasWidget::AddPreparedBlock(const BlockTemplate& tmpl,
                                              const BlockPlacement& placement) {
  const auto& [default_name_utf8, desc, eff_kind, rect] = placement;
  const localroute::Id new_id = scene_.routing.next_block_id++;
  localroute::Block blk{new_id, rect,
                        BuildPinsForCounts(tmpl.left_pins, tmpl.right_pins,
                                           tmpl.top_pins, tmpl.bottom_pins)};
  const std::string unique_name =
      canvas_model_.UniqueCopyName(default_name_utf8);
  CanvasBlockState& visual = canvas_model_.EnsureBlock(new_id, unique_name);
  visual.shape = tmpl.shape;
  visual.main_parameter = tmpl.main_parameter.toUtf8().toStdString();
  visual.domain = tmpl.domain;
  visual.kind = eff_kind;
  visual.type_id = tmpl.type_id.toUtf8().toStdString();
  if (desc) {
    if (visual.type_id.empty()) {
      visual.type_id = desc->type_id;
    }
    visual.key_parameter_name = desc->key_parameter_name;
    visual.overflow_placeholder = desc->overflow_placeholder;
    visual.supports_inline_value = desc->supports_inline_value;
    for (localroute::Id ps_pin : desc->default_physical_signal_pin_ids) {
      visual.physical_signal_pins[ps_pin] = true;
    }
  } else {
    visual.supports_inline_value = IsInlineValueBlockKind(visual.kind);
  }
  visual.generated_name = true;
  if (tmpl.shape == BlockShape::kGoto || tmpl.shape == BlockShape::kFrom) {
    visual.tag = visual.main_parameter.empty() ? "A" : visual.main_parameter;
  } else if (tmpl.shape == BlockShape::kInBusElement ||
             tmpl.shape == BlockShape::kOutBusElement) {
    visual.tag = "Bus";
    const localroute::Id real_pin_id =
        blk.pins.empty() ? 0 : blk.pins.front().id;
    visual.port_labels = {{real_pin_id, "Bus", "sig", true}};
  } else if (tmpl.shape == BlockShape::kSubsystem ||
             tmpl.shape == BlockShape::kModelReference) {
    visual.content_preview = {
        {0.18, 0.28, 0.24, 0.36, BlockShape::kStandardRect},
        {0.58, 0.28, 0.24, 0.36, BlockShape::kStandardRect}};
    visual.content_preview_wires = {{{0.05, 0.46}, {0.18, 0.46}},
                                    {{0.42, 0.46}, {0.58, 0.46}},
                                    {{0.82, 0.46}, {0.95, 0.46}}};
  }

  ClearAllSelectionSets();
  interaction_.selection.blocks.insert(new_id);
  SetReferenceBlock(new_id);

  QElapsedTimer timer;
  timer.start();
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kAddItems;
  cmd.blocks.push_back(blk);
  cmd.block_visuals.emplace_back(new_id, visual);
  AddBlockIncremental(std::move(blk));
  render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(render_state_.metrics.route_time_ms);
  PushEditPayload(std::move(cmd), QStringLiteral("Add Block"));
  RefreshAfterIncrementalEdit();
  emit HierarchyChanged();
  return new_id;
}

localroute::Id CanvasWidget::SpawnBlockAtCenter(const BlockTemplate& tmpl) {
  return AddBlockFromTemplate(
      tmpl, ScreenToWorld(QPointF(width() * 0.5, height() * 0.5)));
}

void CanvasWidget::CopySelection() { CaptureSelection(/*cutting=*/false); }

bool CanvasWidget::CaptureSelection(bool cutting) {
  const auto& view = ActiveView();
  if (interaction_.selection.blocks.empty()) return false;
  EditPayload payload;
  std::vector<localroute::Id> ids(interaction_.selection.blocks.begin(),
                                  interaction_.selection.blocks.end());
  std::sort(ids.begin(), ids.end());
  std::unordered_set<localroute::Id> selected(ids.begin(), ids.end());
  localroute::Rect bounds{std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::lowest(),
                          std::numeric_limits<double>::lowest()};
  for (localroute::Id id : ids) {
    const auto block = view.all_blocks().find(id);
    if (block == view.all_blocks().end()) return false;
    payload.blocks.push_back(block->second);
    bounds.l = std::min(bounds.l, block->second.rect.l);
    bounds.t = std::min(bounds.t, block->second.rect.t);
    bounds.r = std::max(bounds.r, block->second.rect.r);
    bounds.b = std::max(bounds.b, block->second.rect.b);
    if (const CanvasBlockState* visual = canvas_model_.FindBlock(id)) {
      payload.block_visuals.emplace_back(id, *visual);
    }
  }
  std::size_t boundary = 0;
  for (const auto& entry : view.all_conns()) {
    const localroute::Conn& conn = entry.second;
    const bool src = selected.count(conn.src);
    const bool dst = selected.count(conn.dst);
    if (src != dst) ++boundary;
    if (!src || !dst) continue;
    payload.conns.push_back(conn);
    if (const CanvasSignalState* visual = canvas_model_.FindSignal(conn.id)) {
      payload.signal_visuals.emplace_back(conn.id, *visual);
    }
    if (const auto route = view.all_routes().find(conn.id);
        route != view.all_routes().end()) {
      payload.before_routes.emplace_back(conn.id, route->second);
    }
  }
  // DeleteSelection removes every stub anchored on a deleted block, even
  // if the stub itself was not selected. It must travel with its owner.
  for (const auto& stub : canvas_model_.dangling_signals()) {
    if (selected.count(stub.attached_block_id))
      payload.dangling_signals.push_back(stub);
  }
  std::sort(payload.conns.begin(), payload.conns.end(),
            [](const localroute::Conn& a, const localroute::Conn& b) {
              return a.id < b.id;
            });
  std::vector<ClipboardPage> pages;
  if (!CaptureSubtrees(ids, &pages)) return false;
  // Deleting the original creates a new dangling wire per boundary edge.
  if (cutting &&
      !CheckCopyCapacity(
          ids.size(),
          payload.conns.size() + payload.dangling_signals.size() + boundary,
          pages))
    return false;
  clipboard_.pages = std::move(pages);
  clipboard_.command = std::move(payload);
  clipboard_.anchor_world =
      QPointF((bounds.l + bounds.r) * 0.5, (bounds.t + bounds.b) * 0.5);
  clipboard_.paste_count = 0;
  clipboard_.last_paste_cursor_pos = QPointF(-1e9, -1e9);
  clipboard_.has_payload = !clipboard_.command.blocks.empty();
  if (clipboard_.has_payload) {
    QApplication::clipboard()->setText(
        QStringLiteral("LocalRoute:%1 blocks")
            .arg(clipboard_.command.blocks.size()));
  }
  return clipboard_.has_payload;
}

void CanvasWidget::CutSelection() {
  if (GuardCanvasLocked()) return;
  if (interaction_.pointer.drag_kind != DragKind::kNone) CommitActiveDrag();
  if (!CaptureSelection(/*cutting=*/true)) return;
  // Only selected blocks, their stubs, and wires with both endpoints in
  // the selection travel together. Leave other selected items in place.
  interaction_.selection.annotations.clear();
  interaction_.selection.area_ids.clear();
  interaction_.selection.selected_area_id = 0;
  interaction_.selection.dangling_ids.clear();
  const auto& all_conns = ActiveView().all_conns();
  for (auto it = interaction_.selection.highlighted_conns.begin();
       it != interaction_.selection.highlighted_conns.end();) {
    const auto cit = all_conns.find(*it);
    const bool is_copied_internal =
        (cit != all_conns.end() &&
         interaction_.selection.blocks.count(cit->second.src) &&
         interaction_.selection.blocks.count(cit->second.dst));
    if (!is_copied_internal) {
      it = interaction_.selection.highlighted_conns.erase(it);
    } else {
      ++it;
    }
  }
  DeleteSelection();
}

QPointF CanvasWidget::InsertionAnchor() const {
  // Use canvas events, not the system cursor (unavailable on some desktops).
  if (interaction_.pointer.pointer_in_canvas &&
      rect().contains(interaction_.pointer.last_mouse_pos.toPoint())) {
    return interaction_.pointer.last_mouse_pos;
  }
  return QPointF(width() * 0.5, height() * 0.5);
}

void CanvasWidget::PasteSelection() {
  if (GuardCanvasLocked()) return;
  if (!clipboard_.has_payload || clipboard_.command.blocks.empty()) return;
  const QPointF paste_screen = InsertionAnchor();
  if (std::hypot(paste_screen.x() - clipboard_.last_paste_cursor_pos.x(),
                 paste_screen.y() - clipboard_.last_paste_cursor_pos.y()) >
      4.0) {
    clipboard_.paste_count = 0;
    clipboard_.last_paste_cursor_pos = paste_screen;
  }
  const QPointF cursor_world = ScreenToWorld(paste_screen);
  const QPointF offset =
      cursor_world - clipboard_.anchor_world +
      QPointF(static_cast<double>(clipboard_.paste_count) *
                  interaction_config_.repeated_paste_offset_x_world_px,
              static_cast<double>(clipboard_.paste_count) *
                  interaction_config_.repeated_paste_offset_y_world_px);
  std::vector<localroute::Id> roots;
  roots.reserve(clipboard_.command.blocks.size());
  for (const auto& source : clipboard_.command.blocks) {
    roots.push_back(source.id);
    const auto& r = source.rect;
    // Check the entire translated group before committing any block. The
    // router and project reader both require coordinates within ±10^7.
    if (!(r.l + offset.x() >= -1e7 && r.r + offset.x() <= 1e7 &&
          r.t + offset.y() >= -1e7 && r.b + offset.y() <= 1e7)) {
      emit StatusMessageRequested(
          tr("Cannot paste outside the canvas limits."));
      return;
    }
  }
  BlockCopies copies;
  if (!PrepareBlockCopies(roots, &copies, &clipboard_.pages)) return;
  ++clipboard_.paste_count;

  EditPayload command;
  command.kind = EditPayload::Kind::kAddItems;
  const auto& block_ids = copies.ids;
  std::unordered_map<localroute::Id, CanvasBlockState> visual_by_id;
  for (const auto& entry : clipboard_.command.block_visuals) {
    visual_by_id.emplace(entry.first, entry.second);
  }
  ClearAllSelectionSets();
  canvas::core::CopyNameBatch names(canvas_model_);
  for (const localroute::Block& source : clipboard_.command.blocks) {
    localroute::Block copy = source;
    copy.id = block_ids.at(source.id);
    copy.rect = {source.rect.l + offset.x(), source.rect.t + offset.y(),
                 source.rect.r + offset.x(), source.rect.b + offset.y()};
    CanvasBlockState visual;
    const auto original = visual_by_id.find(source.id);
    if (original != visual_by_id.end()) visual = original->second;
    visual.name = names.Allocate(visual.name);
    visual.z_order = canvas_model_.NextZOrder();
    canvas_model_.EnsureBlock(copy.id, visual.name) = visual;
    command.blocks.push_back(copy);
    command.block_visuals.emplace_back(copy.id, visual);
    AddBlockIncremental(copy);
    interaction_.selection.blocks.insert(copy.id);
  }

  std::unordered_map<localroute::Id, CanvasSignalState> signal_by_id;
  for (const auto& entry : clipboard_.command.signal_visuals) {
    signal_by_id.emplace(entry.first, entry.second);
  }
  std::unordered_map<localroute::Id, localroute::Route> route_by_id;
  for (const auto& entry : clipboard_.command.before_routes) {
    route_by_id.emplace(entry.first, entry.second);
  }
  for (const localroute::Conn& source : clipboard_.command.conns) {
    const auto src = block_ids.find(source.src);
    const auto dst = block_ids.find(source.dst);
    if (src == block_ids.end() || dst == block_ids.end()) continue;
    localroute::Conn copy = source;
    copy.id = scene_.routing.next_conn_id++;
    copy.src = src->second;
    copy.dst = dst->second;
    CanvasSignalState signal;
    if (const auto visual = signal_by_id.find(source.id);
        visual != signal_by_id.end()) {
      signal = visual->second;
    }
    signal.z_order = canvas_model_.NextZOrder();
    canvas_model_.EnsureSignal(copy.id) = signal;
    command.conns.push_back(copy);
    command.signal_visuals.emplace_back(copy.id, signal);

    localroute::Route copied_route;
    const auto saved = route_by_id.find(source.id);
    if (saved != route_by_id.end()) {
      copied_route = saved->second;
      for (localroute::Point& point : copied_route.points) {
        point.x += offset.x();
        point.y += offset.y();
      }
    }
    AddConnectorIncremental(
        copy, saved == route_by_id.end() ? nullptr : &copied_route,
        /*sync_nets=*/false);
    if (const auto route = ActiveView().all_routes().find(copy.id);
        route != ActiveView().all_routes().end()) {
      command.after_routes.emplace_back(copy.id, route->second);
    }
  }
  for (auto stub : clipboard_.command.dangling_signals) {
    stub.id = scene_.routing.next_conn_id++;
    stub.attached_block_id = block_ids.at(stub.attached_block_id);
    stub.z_order = canvas_model_.NextZOrder();
    stub.healing_prompt = false;
    for (auto& point : stub.points) {
      point.x += offset.x();
      point.y += offset.y();
    }
    command.dangling_signals.push_back(stub);
    canvas_model_.AddDanglingSignal(std::move(stub));
  }
  InstallCopiedPages(&copies);
  if (interaction_.selection.blocks.empty()) {
    ClearReferenceSelection();
  } else {
    SetReferenceBlock(*std::max_element(interaction_.selection.blocks.begin(),
                                        interaction_.selection.blocks.end()));
  }
  PushEditPayload(std::move(command), QStringLiteral("Paste"));
  RefreshAfterIncrementalEdit();
  emit HierarchyChanged();
}

void CanvasWidget::SelectAll() {
  interaction_.selection.blocks.clear();
  interaction_.selection.highlighted_conns.clear();
  interaction_.selection.dangling_ids.clear();
  interaction_.selection.area_ids.clear();
  interaction_.selection.selected_area_id = 0;
  interaction_.selection.annotations.clear();
  interaction_.selection.has_last_signal_click = false;
  interaction_.selection.last_signal_click_conn_id = 0;
  for (const auto& kv : ActiveView().all_blocks()) {
    interaction_.selection.blocks.insert(kv.first);
  }
  for (const auto& kv : ActiveView().all_conns()) {
    interaction_.selection.highlighted_conns.insert(kv.first);
  }
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    interaction_.selection.dangling_ids.insert(d.id);
  }
  for (const CanvasAnnotation& a : canvas_model_.annotations()) {
    if (a.kind == CanvasAnnotationKind::kArea) {
      interaction_.selection.area_ids.insert(a.id);
      if (interaction_.selection.selected_area_id == 0)
        interaction_.selection.selected_area_id = a.id;
    } else {
      interaction_.selection.annotations.insert(a.id);
    }
  }
  if (!interaction_.selection.blocks.empty()) {
    SetReferenceBlock(*interaction_.selection.blocks.begin());
  } else if (!interaction_.selection.highlighted_conns.empty()) {
    SetReferenceConn(*interaction_.selection.highlighted_conns.begin());
  } else {
    ClearReferenceSelection();
  }
  SyncActionBarOverlay();
  update();
  emit SelectionChanged();
}

void CanvasWidget::ClearSelection() {
  ClearAllSelectionSets();
  SyncActionBarOverlay();
  update();
  emit SelectionChanged();
}

void CanvasWidget::AlignSelection(int alignment) {
  if (GuardCanvasLocked()) return;
  if (interaction_.selection.blocks.size() < 2) return;
  const auto& blocks = ActiveView().all_blocks();
  localroute::Id reference =
      interaction_.selection.blocks.count(
          interaction_.selection.reference_block_id)
          ? interaction_.selection.reference_block_id
          : *std::min_element(interaction_.selection.blocks.begin(),
                              interaction_.selection.blocks.end());
  const auto ref = blocks.find(reference);
  if (ref == blocks.end()) return;
  const localroute::Rect target = ref->second.rect;
  EditPayload command;
  command.kind = EditPayload::Kind::kMoveBlocks;
  std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
  for (localroute::Id id : interaction_.selection.blocks) {
    const auto it = blocks.find(id);
    if (it == blocks.end()) continue;
    const localroute::Rect before = it->second.rect;
    localroute::Rect after = before;
    const double width = before.r - before.l;
    const double height = before.b - before.t;
    if (alignment == 0) {
      after.l = target.l;
      after.r = after.l + width;
    } else if (alignment == 1) {
      after.l = (target.l + target.r - width) * 0.5;
      after.r = after.l + width;
    } else if (alignment == 2) {
      after.r = target.r;
      after.l = after.r - width;
    } else if (alignment == 3) {
      after.t = target.t;
      after.b = after.t + height;
    } else if (alignment == 4) {
      after.t = (target.t + target.b - height) * 0.5;
      after.b = after.t + height;
    } else {
      after.b = target.b;
      after.t = after.b - height;
    }
    if (std::abs(after.l - before.l) <= 1e-6 &&
        std::abs(after.t - before.t) <= 1e-6) {
      continue;
    }
    command.before_rects.emplace_back(id, before);
    command.after_rects.emplace_back(id, after);
    moves.emplace_back(id, after);
  }
  if (moves.empty()) return;
  for (const auto& mv : moves)
    scene_.pages.content_preview_cache.erase(mv.first);
  ApplyBlockMovesDelta(moves);
  PushEditPayload(std::move(command), QStringLiteral("Align Blocks"));
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::MatchSizeSelection(bool match_width, bool match_height) {
  if (GuardCanvasLocked()) return;
  if (interaction_.selection.blocks.size() < 2 ||
      (!match_width && !match_height))
    return;
  const auto& blocks = ActiveView().all_blocks();
  const localroute::Id reference =
      interaction_.selection.blocks.count(
          interaction_.selection.reference_block_id)
          ? interaction_.selection.reference_block_id
          : *std::min_element(interaction_.selection.blocks.begin(),
                              interaction_.selection.blocks.end());
  const auto ref = blocks.find(reference);
  if (ref == blocks.end()) return;
  const localroute::Rect ref_rect = ref->second.rect;
  const double ref_width = ref_rect.r - ref_rect.l;
  const double ref_height = ref_rect.b - ref_rect.t;
  EditPayload command;
  command.kind = EditPayload::Kind::kMoveBlocks;
  std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
  for (localroute::Id id : interaction_.selection.blocks) {
    if (id == reference) continue;
    const auto it = blocks.find(id);
    if (it == blocks.end()) continue;
    const localroute::Rect before = it->second.rect;
    const double cx = (before.l + before.r) * 0.5;
    const double cy = (before.t + before.b) * 0.5;
    double width = match_width ? ref_width : before.r - before.l;
    double height = match_height ? ref_height : before.b - before.t;
    ClampBlockDimensions(&width, &height,
                         interaction_config_.minimum_block_size_px);
    const localroute::Rect after{cx - width * 0.5, cy - height * 0.5,
                                 cx + width * 0.5, cy + height * 0.5};
    if (std::abs(after.l - before.l) <= 1e-6 &&
        std::abs(after.t - before.t) <= 1e-6 &&
        std::abs(after.r - before.r) <= 1e-6 &&
        std::abs(after.b - before.b) <= 1e-6) {
      continue;
    }
    command.before_rects.emplace_back(id, before);
    command.after_rects.emplace_back(id, after);
    moves.emplace_back(id, after);
  }
  if (moves.empty()) return;
  for (const auto& mv : moves)
    scene_.pages.content_preview_cache.erase(mv.first);
  ApplyBlockMovesDelta(moves);
  PushEditPayload(std::move(command), QStringLiteral("Match Size"));
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::DistributeSelection(bool horizontal) {
  if (GuardCanvasLocked()) return;
  if (interaction_.selection.blocks.size() < 3) return;
  const auto& blocks = ActiveView().all_blocks();
  std::vector<localroute::Id> ids;
  for (localroute::Id id : interaction_.selection.blocks) {
    if (blocks.count(id)) ids.push_back(id);
  }
  std::sort(ids.begin(), ids.end(), [&](localroute::Id a, localroute::Id b) {
    const localroute::Rect& ra = blocks.at(a).rect;
    const localroute::Rect& rb = blocks.at(b).rect;
    const double ca = horizontal ? (ra.l + ra.r) * 0.5 : (ra.t + ra.b) * 0.5;
    const double cb = horizontal ? (rb.l + rb.r) * 0.5 : (rb.t + rb.b) * 0.5;
    return ca == cb ? a < b : ca < cb;
  });
  if (ids.size() < 3) return;
  const localroute::Rect first = blocks.at(ids.front()).rect;
  const localroute::Rect last = blocks.at(ids.back()).rect;
  double total_size = 0.0;
  for (localroute::Id id : ids) {
    const localroute::Rect& rect = blocks.at(id).rect;
    total_size += horizontal ? rect.r - rect.l : rect.b - rect.t;
  }
  const double span = horizontal ? last.r - first.l : last.b - first.t;
  const double gap = (span - total_size) / static_cast<double>(ids.size() - 1);
  double cursor = horizontal ? first.l : first.t;
  EditPayload command;
  command.kind = EditPayload::Kind::kMoveBlocks;
  std::vector<std::pair<localroute::Id, localroute::Rect>> moves;
  for (localroute::Id id : ids) {
    const localroute::Rect before = blocks.at(id).rect;
    localroute::Rect after = before;
    const double size = horizontal ? before.r - before.l : before.b - before.t;
    if (horizontal) {
      after.l = cursor;
      after.r = cursor + size;
    } else {
      after.t = cursor;
      after.b = cursor + size;
    }
    if (std::abs(after.l - before.l) > 1e-6 ||
        std::abs(after.t - before.t) > 1e-6) {
      command.before_rects.emplace_back(id, before);
      command.after_rects.emplace_back(id, after);
      moves.emplace_back(id, after);
    }
    cursor += size + gap;
  }
  if (moves.empty()) return;
  for (const auto& mv : moves)
    scene_.pages.content_preview_cache.erase(mv.first);
  ApplyBlockMovesDelta(moves);
  PushEditPayload(std::move(command), QStringLiteral("Distribute"));
  RefreshWorldBounds();
  RefreshAfterIncrementalEdit();
}

void CanvasWidget::ToggleCommentOutSelection() {
  if (GuardCanvasLocked()) return;
  if (interaction_.selection.blocks.empty()) return;
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kFormatBlocks;
  for (localroute::Id id : interaction_.selection.blocks) {
    CanvasBlockState* b = canvas_model_.FindBlock(id);
    if (!b) continue;
    cmd.block_visuals.emplace_back(id, *b);
    b->commented_out = !b->commented_out;
    if (b->commented_out) b->commented_through = false;
    cmd.after_block_visuals.emplace_back(id, *b);
  }
  if (!cmd.block_visuals.empty()) {
    PushEditPayload(std::move(cmd), QStringLiteral("Comment Out"));
    update();
  }
}

void CanvasWidget::ToggleCommentThroughSelection() {
  if (GuardCanvasLocked()) return;
  if (interaction_.selection.blocks.empty()) return;
  const auto& blocks = ActiveView().all_blocks();
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kFormatBlocks;
  for (localroute::Id id : interaction_.selection.blocks) {
    const auto bit = blocks.find(id);
    CanvasBlockState* b = canvas_model_.FindBlock(id);
    if (bit == blocks.end() || !b) continue;
    int in_cnt = 0;
    int out_cnt = 0;
    for (const localroute::Pin& p : bit->second.pins) {
      if (IsInputPinSide(ClassifyPinSide(p)))
        ++in_cnt;
      else
        ++out_cnt;
    }
    // Spec §3.1: Comment Through requires equal input & output port counts;
    // mixed selections silently skip unsupported blocks (R2023a+).
    if (in_cnt == 0 || in_cnt != out_cnt) continue;
    cmd.block_visuals.emplace_back(id, *b);
    b->commented_through = !b->commented_through;
    if (b->commented_through) b->commented_out = false;
    cmd.after_block_visuals.emplace_back(id, *b);
  }
  if (!cmd.block_visuals.empty()) {
    PushEditPayload(std::move(cmd), QStringLiteral("Comment Through"));
    update();
  }
}

void CanvasWidget::CreateAreaFromSelection() {
  if (GuardCanvasLocked()) return;
  if (interaction_.selection.blocks.empty()) return;
  const auto& blocks = ActiveView().all_blocks();
  localroute::Rect bounds{std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::lowest(),
                          std::numeric_limits<double>::lowest()};
  bool found = false;
  for (localroute::Id id : interaction_.selection.blocks) {
    const auto it = blocks.find(id);
    if (it == blocks.end()) continue;
    found = true;
    bounds.l = std::min(bounds.l, it->second.rect.l);
    bounds.t = std::min(bounds.t, it->second.rect.t);
    bounds.r = std::max(bounds.r, it->second.rect.r);
    bounds.b = std::max(bounds.b, it->second.rect.b);
  }
  if (!found) return;
  if (!CheckIdCapacity(scene_.routing.next_annotation_id)) return;
  CanvasAnnotation area;
  area.id = scene_.routing.next_annotation_id++;
  area.kind = CanvasAnnotationKind::kArea;
  area.rect = {bounds.l - 22.0, bounds.t - 32.0, bounds.r + 22.0,
               bounds.b + 20.0};
  area.text = "Area";
  area.z_order = canvas_model_.NextZOrder();
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kModifyAnnotations;
  cmd.before_annotations = canvas_model_.annotations();
  canvas_model_.annotations().push_back(std::move(area));
  cmd.after_annotations = canvas_model_.annotations();
  PushEditPayload(std::move(cmd), QStringLiteral("Create Area"));
  update();
}

void CanvasWidget::CreateSubsystemFromSelection() {
  if (GuardCanvasLocked()) return;
  if (interaction_.selection.blocks.empty()) return;
  const auto& view = ActiveView();
  const auto& blocks = view.all_blocks();
  localroute::Rect bounds{std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::max(),
                          std::numeric_limits<double>::lowest(),
                          std::numeric_limits<double>::lowest()};
  std::vector<localroute::Block> inner_blocks;
  std::vector<std::pair<localroute::Id, CanvasBlockState>> inner_visuals;
  for (localroute::Id id : interaction_.selection.blocks) {
    const auto bit = blocks.find(id);
    if (bit == blocks.end()) continue;
    inner_blocks.push_back(bit->second);
    if (const CanvasBlockState* bv = canvas_model_.FindBlock(id)) {
      inner_visuals.emplace_back(id, *bv);
    }
    bounds.l = std::min(bounds.l, bit->second.rect.l);
    bounds.t = std::min(bounds.t, bit->second.rect.t);
    bounds.r = std::max(bounds.r, bit->second.rect.r);
    bounds.b = std::max(bounds.b, bit->second.rect.b);
  }
  if (inner_blocks.empty()) return;

  const QPointF center((bounds.l + bounds.r) * 0.5,
                       (bounds.t + bounds.b) * 0.5);
  std::vector<localroute::Conn> ext_in;
  std::vector<localroute::Conn> ext_out;
  std::vector<localroute::Conn> internal_conns;
  std::vector<std::pair<localroute::Id, CanvasSignalState>>
      inner_signal_visuals;
  std::vector<std::pair<localroute::Id, localroute::Route>> inner_routes;
  std::unordered_map<localroute::Id, CanvasSignalState> ext_signals;
  std::vector<std::pair<localroute::Id, localroute::Id>> unselected_busbar_pins;
  const auto& all_routes = view.all_routes();
  for (const auto& kv : view.all_conns()) {
    const localroute::Conn& c = kv.second;
    const bool s_in = interaction_.selection.blocks.count(c.src) != 0;
    const bool d_in = interaction_.selection.blocks.count(c.dst) != 0;
    if (s_in && d_in) {
      internal_conns.push_back(c);
      if (const CanvasSignalState* sv = canvas_model_.FindSignal(c.id)) {
        inner_signal_visuals.emplace_back(c.id, *sv);
      }
      const auto rit = all_routes.find(c.id);
      if (rit != all_routes.end() &&
          rit->second.status != localroute::Status::kPending &&
          rit->second.points.size() >= 2) {
        inner_routes.emplace_back(c.id, rit->second);
      }
    } else if (!s_in && d_in) {
      ext_in.push_back(c);
      if (const CanvasSignalState* sv = canvas_model_.FindSignal(c.id)) {
        ext_signals.emplace(c.id, *sv);
      }
      if (IsBusbarBlock(c.src)) {
        unselected_busbar_pins.emplace_back(c.src, c.sp);
      }
    } else if (s_in && !d_in) {
      ext_out.push_back(c);
      if (const CanvasSignalState* sv = canvas_model_.FindSignal(c.id)) {
        ext_signals.emplace(c.id, *sv);
      }
      if (IsBusbarBlock(c.dst)) {
        unselected_busbar_pins.emplace_back(c.dst, c.dp);
      }
    }
  }
  auto by_conn_id = [](const localroute::Conn& a, const localroute::Conn& b) {
    return a.id < b.id;
  };
  std::sort(ext_in.begin(), ext_in.end(), by_conn_id);
  std::sort(ext_out.begin(), ext_out.end(), by_conn_id);

  std::vector<CanvasAnnotation> inner_annotations;
  std::unordered_set<localroute::Id> inner_annotation_ids;
  const localroute::Rect ann_bounds{bounds.l - 26.0, bounds.t - 36.0,
                                    bounds.r + 26.0, bounds.b + 24.0};
  for (const CanvasAnnotation& ann : canvas_model_.annotations()) {
    const bool inside_bounds = ann.rect.l >= ann_bounds.l - 1e-3 &&
                               ann.rect.r <= ann_bounds.r + 1e-3 &&
                               ann.rect.t >= ann_bounds.t - 1e-3 &&
                               ann.rect.b <= ann_bounds.b + 1e-3;
    bool include = false;
    if (ann.kind == CanvasAnnotationKind::kArea) {
      bool any_block_inside = false;
      bool any_unselected_inside = false;
      for (const auto& bkv : blocks) {
        const double cx = (bkv.second.rect.l + bkv.second.rect.r) * 0.5;
        const double cy = (bkv.second.rect.t + bkv.second.rect.b) * 0.5;
        if (cx >= ann.rect.l && cx <= ann.rect.r && cy >= ann.rect.t &&
            cy <= ann.rect.b) {
          any_block_inside = true;
          if (interaction_.selection.blocks.count(bkv.first) == 0) {
            any_unselected_inside = true;
            break;
          }
        }
      }
      include = any_block_inside ? !any_unselected_inside : inside_bounds;
    } else {
      bool all_connectors_internal = !ann.connectors.empty();
      for (const auto& ac : ann.connectors) {
        if (ac.target_block_id == 0 ||
            interaction_.selection.blocks.count(ac.target_block_id) == 0) {
          all_connectors_internal = false;
          break;
        }
      }
      include =
          all_connectors_internal || (inside_bounds && ann.connectors.empty());
    }
    if (include) {
      inner_annotations.push_back(ann);
      inner_annotation_ids.insert(ann.id);
    }
  }

  // The delete command already keeps the original stubs for undo. Carry
  // those anchored to grouped blocks into the child at the same coordinates.
  std::vector<CanvasDanglingSignal> inner_dangling;
  for (const auto& stub : canvas_model_.dangling_signals()) {
    if (interaction_.selection.blocks.count(stub.attached_block_id) == 0)
      continue;
    inner_dangling.push_back(stub);
    // The transient healing pair belongs to the original page, not the stub.
    inner_dangling.back().healing_prompt = false;
  }

  // Reserve IDs for the wrapper, its external wires and one child
  // block/wire per crossing. Keep both high sentinels free for recovery.
  const std::uint64_t crossings = ext_in.size() + ext_out.size();
  if (crossings > std::numeric_limits<int>::max() / 2 ||
      !canvas::core::PageIdCounters::CanAllocate(scene_.routing.next_block_id,
                                                 crossings + 1) ||
      !canvas::core::PageIdCounters::CanAllocate(scene_.routing.next_conn_id,
                                                 2 * crossings)) {
    emit StatusMessageRequested(tr("Not enough project IDs for a subsystem."));
    return;
  }
  BlockTemplate sub;
  sub.name = QStringLiteral("Subsystem");
  sub.block_name = QStringLiteral("Subsystem");
  sub.shape = BlockShape::kSubsystem;
  sub.width = 120.0;
  sub.height =
      std::max(72.0, std::max(ext_in.size(), ext_out.size()) * 24.0 + 24.0);
  sub.left_pins = static_cast<int>(std::max<std::size_t>(1, ext_in.size()));
  sub.right_pins = static_cast<int>(std::max<std::size_t>(1, ext_out.size()));
  ClampBlockDimensions(&sub.width, &sub.height,
                       interaction_config_.minimum_block_size_px);
  // Use the same pin factory as AddBlockFromTemplate: the 101st input
  // must not alias the first output. Validate generated blocks with the
  // router itself (including duplicate IDs, world and spatial-grid bounds).
  const auto stage_block = [&](localroute::LocalOrthogonalRouter& router,
                               localroute::Block block) {
    try {
      router.AddBlock(std::move(block));
      return true;
    } catch (const std::logic_error&) {
      emit StatusMessageRequested(
          tr("Subsystem ports or geometry exceed canvas limits."));
      return false;
    }
  };
  std::vector<localroute::Id> inputs, outputs;
  {
    localroute::LocalOrthogonalRouter check(view.config());
    const localroute::Rect rect{
        center.x() - sub.width * 0.5, center.y() - sub.height * 0.5,
        center.x() + sub.width * 0.5, center.y() + sub.height * 0.5};
    if (!stage_block(
            check, {scene_.routing.next_block_id, rect,
                    BuildPinsForCounts(sub.left_pins, sub.right_pins, 0, 0)})) {
      return;
    }
    for (const auto& pin : check.block(scene_.routing.next_block_id).pins) {
      const auto side = ClassifyPinSide(pin);
      if (side == PinSide::kLeft) inputs.push_back(pin.id);
      if (side == PinSide::kRight) outputs.push_back(pin.id);
    }
    if (inputs.size() != static_cast<std::size_t>(sub.left_pins) ||
        outputs.size() != static_cast<std::size_t>(sub.right_pins)) {
      emit StatusMessageRequested(tr("Cannot match all subsystem ports."));
      return;
    }
  }

  // Finish the child before opening the parent undo macro. In particular
  // a legal selection may put a generated port outside the canvas.
  auto snap = std::make_unique<PageSnapshot>();
  snap->router = std::make_unique<localroute::LocalOrthogonalRouter>(
      ActiveView().config());
  snap->mode = static_cast<int>(mode_);
  snap->zoom = 1.0;
  snap->pan_offset =
      QPointF(width() * 0.5 - center.x(), height() * 0.5 - center.y());
  snap->name = "Subsystem";
  snap->parent_subsystem_id = scene_.pages.current_page_id;
  localroute::Id snap_next_block_id = scene_.routing.next_block_id + 1;
  localroute::Id snap_next_conn_id =
      scene_.routing.next_conn_id + static_cast<localroute::Id>(crossings);
  for (const auto& b : inner_blocks) {
    snap->router->AddBlock(b);
    snap_next_block_id = std::max(snap_next_block_id, b.id + 1);
  }
  for (const auto& v : inner_visuals) {
    snap->model.EnsureBlock(v.first, v.second.name) = v.second;
  }
  for (const auto& c : internal_conns) {
    snap->router->AddConnector(c);
    snap->model.EnsureSignal(c.id);
    snap_next_conn_id = std::max(snap_next_conn_id, c.id + 1);
  }
  for (const auto& sv : inner_signal_visuals) {
    snap->model.EnsureSignal(sv.first) = sv.second;
  }
  snap->model.annotations() = std::move(inner_annotations);
  for (auto& stub : inner_dangling) {
    snap_next_conn_id = std::max(snap_next_conn_id, stub.id + 1);
    snap->model.AddDanglingSignal(std::move(stub));
  }
  if (!ext_in.empty() || !ext_out.empty()) {
    const double mid_y = 0.5 * (bounds.t + bounds.b);
    for (std::size_t i = 0; i < ext_in.size(); ++i) {
      const localroute::Id port_bid = snap_next_block_id++;
      const localroute::Id port_cid = snap_next_conn_id++;
      const double px = bounds.l - 96.0;
      const double py = mid_y +
                        (static_cast<double>(i) -
                         0.5 * static_cast<double>(ext_in.size() - 1)) *
                            44.0 -
                        14.0;
      localroute::Block pblk{port_bid,
                             {px, py, px + 44.0, py + 28.0},
                             BuildPinsForCounts(0, 1, 0, 0)};
      const auto port_pin = pblk.pins.front().id;
      if (!stage_block(*snap->router, std::move(pblk))) return;
      const auto sit = ext_signals.find(ext_in[i].id);
      const CanvasSignalState* sig =
          sit != ext_signals.end() ? &sit->second : nullptr;
      if (sig && sig->type == SignalType::kPhysical) {
        CanvasBlockState& pv =
            snap->model.EnsureBlock(port_bid, "ConnIn" + std::to_string(i + 1));
        pv.kind = BlockKind::kPhysicalComponent;
        pv.shape = BlockShape::kPill;
        pv.domain = sig->domain;
        pv.main_parameter = std::to_string(i + 1);
        if (const CanvasBlockState* dst_vis =
                snap->model.FindBlock(ext_in[i].dst)) {
          if (dst_vis->voltage_level_kv > 0.0) {
            pv.voltage_level_kv = dst_vis->voltage_level_kv;
          }
        }
      } else {
        CanvasBlockState& pv =
            snap->model.EnsureBlock(port_bid, "In" + std::to_string(i + 1));
        pv.type_id = "builtin.ports.inport";
        pv.kind = BlockKind::kInport;
        pv.shape = BlockShape::kPill;
        pv.main_parameter = std::to_string(i + 1);
      }
      snap->router->AddConnector(
          {port_cid, port_bid, port_pin, ext_in[i].dst, ext_in[i].dp});
      CanvasSignalState& port_sig = snap->model.EnsureSignal(port_cid);
      if (sig != nullptr) {
        port_sig = *sig;
      }
    }
    for (std::size_t i = 0; i < ext_out.size(); ++i) {
      const localroute::Id port_bid = snap_next_block_id++;
      const localroute::Id port_cid = snap_next_conn_id++;
      const double px = bounds.r + 52.0;
      const double py = mid_y +
                        (static_cast<double>(i) -
                         0.5 * static_cast<double>(ext_out.size() - 1)) *
                            44.0 -
                        14.0;
      localroute::Block pblk{port_bid,
                             {px, py, px + 44.0, py + 28.0},
                             BuildPinsForCounts(1, 0, 0, 0)};
      const auto port_pin = pblk.pins.front().id;
      if (!stage_block(*snap->router, std::move(pblk))) return;
      const auto sit = ext_signals.find(ext_out[i].id);
      const CanvasSignalState* sig =
          sit != ext_signals.end() ? &sit->second : nullptr;
      if (sig && sig->type == SignalType::kPhysical) {
        CanvasBlockState& pv = snap->model.EnsureBlock(
            port_bid, "ConnOut" + std::to_string(i + 1));
        pv.kind = BlockKind::kPhysicalComponent;
        pv.shape = BlockShape::kPill;
        pv.domain = sig->domain;
        pv.main_parameter = std::to_string(i + 1);
        if (const CanvasBlockState* src_vis =
                snap->model.FindBlock(ext_out[i].src)) {
          if (src_vis->voltage_level_kv > 0.0) {
            pv.voltage_level_kv = src_vis->voltage_level_kv;
          }
        }
      } else {
        CanvasBlockState& pv =
            snap->model.EnsureBlock(port_bid, "Out" + std::to_string(i + 1));
        pv.type_id = "builtin.ports.outport";
        pv.kind = BlockKind::kOutport;
        pv.shape = BlockShape::kPill;
        pv.main_parameter = std::to_string(i + 1);
      }
      snap->router->AddConnector(
          {port_cid, ext_out[i].src, ext_out[i].sp, port_bid, port_pin});
      CanvasSignalState& port_sig = snap->model.EnsureSignal(port_cid);
      if (sig != nullptr) {
        port_sig = *sig;
      }
    }
  }
  {
    const auto all_nets = canvas::core::BuildConnectionNetIds(
        snap->router->all_conns(), &snap->model);
    std::unordered_map<localroute::Id, std::uint64_t> phys_nets;
    for (const auto& nkv : all_nets) {
      const CanvasSignalState* sig = snap->model.FindSignal(nkv.first);
      if (sig && sig->type == SignalType::kPhysical) {
        phys_nets.emplace(nkv.first, nkv.second);
      }
    }
    snap->router->SetEquipotentialNetIds(std::move(phys_nets));
  }
  for (const auto& rkv : inner_routes) {
    if (rkv.second.status == localroute::Status::kValid ||
        rkv.second.user_modified) {
      snap->router->RestoreRoute(rkv.first, rkv.second);
    }
  }
  {
    std::vector<localroute::Id> missing_or_pending;
    const auto& snap_routes = snap->router->all_routes();
    for (const auto& ckv : snap->router->all_conns()) {
      const auto rit = snap_routes.find(ckv.first);
      if (rit == snap_routes.end() ||
          rit->second.status == localroute::Status::kPending ||
          rit->second.points.size() < 2) {
        missing_or_pending.push_back(ckv.first);
      }
    }
    if (!missing_or_pending.empty()) {
      std::sort(missing_or_pending.begin(), missing_or_pending.end());
      (void)snap->router->AutoRouteConnectors(missing_or_pending);
    }
  }
  snap->next_block_id = snap_next_block_id;
  snap->next_conn_id = snap_next_conn_id;
  snap->next_annotation_id = scene_.routing.next_annotation_id;

  // Group into a Subsystem block + saved child page inside undo macro.
  interaction_.selection.highlighted_conns.clear();
  interaction_.selection.dangling_ids.clear();
  interaction_.selection.selected_area_id = 0;
  interaction_.selection.area_ids.clear();
  interaction_.selection.annotations.clear();

  scene_.pages.undo_stack->beginMacro(QStringLiteral("Create Subsystem"));
  DeleteSelectionInternal(/*generate_dangling_and_healing=*/false,
                          /*prune_busbar_pins=*/false);
  if (!inner_annotation_ids.empty()) {
    EditPayload ann_cmd;
    ann_cmd.kind = EditPayload::Kind::kModifyAnnotations;
    ann_cmd.before_annotations = canvas_model_.annotations();
    auto& parent_anns = canvas_model_.annotations();
    parent_anns.erase(
        std::remove_if(parent_anns.begin(), parent_anns.end(),
                       [&](const CanvasAnnotation& a) {
                         return inner_annotation_ids.count(a.id) != 0;
                       }),
        parent_anns.end());
    ann_cmd.after_annotations = parent_anns;
    PushEditPayload(std::move(ann_cmd),
                    QStringLiteral("Move Annotations to Subsystem"));
  }
  const localroute::Id sub_id = AddBlockFromTemplate(sub, center);
  const CanvasBlockState* sub_vis = canvas_model_.FindBlock(sub_id);
  const std::string sub_name =
      (sub_vis && !sub_vis->name.empty()) ? sub_vis->name : "Subsystem";
  snap->name = sub_name;

  for (std::size_t i = 0; i < ext_in.size(); ++i) {
    const auto sit = ext_signals.find(ext_in[i].id);
    const CanvasSignalState* sig_ptr =
        sit != ext_signals.end() ? &sit->second : nullptr;
    (void)AddWire(ext_in[i].src, ext_in[i].sp, sub_id, inputs[i], sig_ptr);
  }
  for (std::size_t i = 0; i < ext_out.size(); ++i) {
    const auto sit = ext_signals.find(ext_out[i].id);
    const CanvasSignalState* sig_ptr =
        sit != ext_signals.end() ? &sit->second : nullptr;
    (void)AddWire(sub_id, outputs[i], ext_out[i].dst, ext_out[i].dp, sig_ptr);
  }
  SyncRouterEquipotentialNets();
  PruneOrphanBusbarPins(unselected_busbar_pins, /*push_undo_cmds=*/true);

  scene_.routing.next_block_id = snap_next_block_id;
  scene_.routing.next_conn_id = snap_next_conn_id;
  scene_.pages.saved_pages[sub_id] = std::move(snap);

  EditPayload sub_cmd;
  sub_cmd.kind = EditPayload::Kind::kCreateSubsystem;
  sub_cmd.subsystem_page_id = sub_id;
  for (const auto& item : inner_visuals) {
    if (item.second.shape == BlockShape::kSubsystem ||
        item.second.shape == BlockShape::kModelReference) {
      sub_cmd.grouped_pages.push_back(item.first);
    }
  }
  ReparentPages(sub_cmd.grouped_pages, sub_id);
  RefreshViewmarksValidity();
  PushEditPayload(std::move(sub_cmd), QStringLiteral("Save Subsystem Page"));

  ClearAllSelectionSets();
  interaction_.selection.blocks.insert(sub_id);
  SetReferenceBlock(sub_id);
  scene_.pages.undo_stack->endMacro();
  RefreshAfterIncrementalEdit();
  emit HierarchyChanged();
}

bool CanvasWidget::GetSelectedBlockPorts(localroute::Id* block_id, int* left,
                                         int* right, int* top,
                                         int* bottom) const {
  if (interaction_.selection.blocks.size() != 1) return false;
  const localroute::Id id = *interaction_.selection.blocks.begin();
  const auto& blocks = ActiveView().all_blocks();
  const auto it = blocks.find(id);
  if (it == blocks.end()) return false;
  int l = 0, r = 0, t = 0, b = 0;
  for (const auto& p : it->second.pins) {
    switch (ClassifyPinSide(p)) {
      case PinSide::kLeft:
        ++l;
        break;
      case PinSide::kRight:
        ++r;
        break;
      case PinSide::kTop:
        ++t;
        break;
      case PinSide::kBottom:
        ++b;
        break;
    }
  }
  if (block_id) *block_id = id;
  if (left) *left = l;
  if (right) *right = r;
  if (top) *top = t;
  if (bottom) *bottom = b;
  return true;
}

void CanvasWidget::AddAnnotationConnector(localroute::Id ann_id,
                                          localroute::Id target_block_id,
                                          localroute::Id target_area_id) {
  if (GuardCanvasLocked() || !scene_.pages.undo_stack || ann_id == 0 ||
      (target_block_id == 0) == (target_area_id == 0) ||
      target_area_id == ann_id)
    return;
  const auto& notes = canvas_model_.annotations();
  const auto source =
      std::find_if(notes.begin(), notes.end(),
                   [ann_id](const auto& a) { return a.id == ann_id; });
  if (source == notes.end()) return;

  localroute::Rect destination;
  if (target_block_id != 0) {
    const auto& blocks = ActiveView().all_blocks();
    const auto it = blocks.find(target_block_id);
    if (it == blocks.end()) return;
    destination = it->second.rect;
  } else {
    const auto it = std::find_if(notes.begin(), notes.end(),
                                 [target_area_id](const auto& a) {
                                   return a.id == target_area_id &&
                                          a.kind == CanvasAnnotationKind::kArea;
                                 });
    if (it == notes.end()) return;
    destination = it->rect;
  }
  if (!CheckIdCapacity(scene_.routing.next_annotation_id)) return;
  canvas::core::AnnotationConnector link;
  link.id = scene_.routing.next_annotation_id++;
  link.target_block_id = target_block_id;
  link.target_area_id = target_area_id;
  link.fallback_point = {(destination.l + destination.r) * 0.5,
                         (destination.t + destination.b) * 0.5};
  scene_.pages.undo_stack->push(
      new CanvasEditCommand(this,
                            EditPayload::MakeAnnotationDelta(
                                EditPayload::AnnotationLinkDelta{ann_id, link}),
                            QStringLiteral("Add Annotation Connector"),
                            /*already_applied=*/false));
  emit StatusChanged();
}

void CanvasWidget::DeleteSelection() {
  DeleteSelectionInternal(/*generate_dangling_and_healing=*/true);
}

void CanvasWidget::DeleteSelectionInternal(bool generate_dangling_and_healing,
                                           bool prune_busbar_pins) {
  if (GuardCanvasLocked()) return;
  if (interaction_.pointer.drag_kind != DragKind::kNone) CommitActiveDrag();
  if (interaction_.selection.blocks.empty() &&
      interaction_.selection.highlighted_conns.empty() &&
      interaction_.selection.dangling_ids.empty() &&
      interaction_.selection.selected_area_id == 0 &&
      interaction_.selection.area_ids.empty() &&
      interaction_.selection.annotations.empty()) {
    return;
  }
  std::unordered_set<localroute::Id> anns_to_delete =
      interaction_.selection.area_ids;
  if (interaction_.selection.selected_area_id != 0)
    anns_to_delete.insert(interaction_.selection.selected_area_id);
  for (localroute::Id aid : interaction_.selection.annotations) {
    anns_to_delete.insert(aid);
  }

  if (!anns_to_delete.empty() && interaction_.selection.blocks.empty() &&
      interaction_.selection.highlighted_conns.empty() &&
      interaction_.selection.dangling_ids.empty()) {
    EditPayload cmd;
    cmd.kind = EditPayload::Kind::kModifyAnnotations;
    cmd.before_annotations = canvas_model_.annotations();
    auto& anns = canvas_model_.annotations();
    anns.erase(std::remove_if(anns.begin(), anns.end(),
                              [&](const CanvasAnnotation& a) {
                                return anns_to_delete.count(a.id) != 0;
                              }),
               anns.end());
    interaction_.selection.selected_area_id = 0;
    interaction_.selection.area_ids.clear();
    interaction_.selection.annotations.clear();
    cmd.after_annotations = anns;
    PushEditPayload(std::move(cmd), QStringLiteral("Delete Annotation"));
    SyncActionBarOverlay();
    update();
    emit SelectionChanged();
    return;
  }

  const auto& view = ActiveView();
  const std::vector<localroute::Id> to_del_blocks(
      interaction_.selection.blocks.begin(),
      interaction_.selection.blocks.end());
  const std::vector<localroute::Id> to_del_conns(
      interaction_.selection.highlighted_conns.begin(),
      interaction_.selection.highlighted_conns.end());
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kDeleteItems;
  std::unordered_set<localroute::Id> seen_conns;
  auto record_conn = [&](localroute::Id cid) {
    if (seen_conns.insert(cid).second && view.all_conns().count(cid)) {
      cmd.conns.push_back(view.all_conns().at(cid));
      if (const CanvasSignalState* visual = canvas_model_.FindSignal(cid)) {
        cmd.signal_visuals.emplace_back(cid, *visual);
      }
      if (const auto rit = view.all_routes().find(cid);
          rit != view.all_routes().end()) {
        cmd.before_routes.emplace_back(cid, rit->second);
      }
    }
  };
  for (localroute::Id bid : to_del_blocks) {
    if (!view.all_blocks().count(bid)) continue;
    cmd.blocks.push_back(view.block(bid));
    if (const CanvasBlockState* visual = canvas_model_.FindBlock(bid)) {
      cmd.block_visuals.emplace_back(bid, *visual);
    }
    for (localroute::Id cid : view.adjacent_conns(bid)) record_conn(cid);
  }
  for (localroute::Id cid : to_del_conns) record_conn(cid);

  std::unordered_set<localroute::Id> explicitly_deleted_conns(
      to_del_conns.begin(), to_del_conns.end());
  std::unordered_set<localroute::Id> deleted_blocks(to_del_blocks.begin(),
                                                    to_del_blocks.end());
  const auto needs_stub = [&](const localroute::Conn& c) {
    return (deleted_blocks.count(c.src) != deleted_blocks.count(c.dst)) &&
           !explicitly_deleted_conns.count(c.id);
  };
  if (generate_dangling_and_healing &&
      !canvas::core::PageIdCounters::CanAllocate(scene_.routing.next_conn_id,
                                                 cmd.conns.size()) &&
      !CheckIdCapacity(
          scene_.routing.next_conn_id,
          std::count_if(cmd.conns.begin(), cmd.conns.end(), needs_stub)))
    return;
  canvas_model_.ClearHealingPrompts();
  if (generate_dangling_and_healing) {
    for (const localroute::Conn& conn : cmd.conns) {
      if (!needs_stub(conn)) continue;
      const bool attached_is_source = !deleted_blocks.count(conn.src);
      CanvasDanglingSignal dangling =
          MakeDanglingSignal(conn, attached_is_source, true);
      cmd.dangling_signals.push_back(dangling);
      canvas_model_.AddDanglingSignal(std::move(dangling));
    }
    if (to_del_blocks.size() == 1) {
      CreateHealingPairsForDeletedBlock(to_del_blocks.front(), cmd.conns, &cmd);
    }
  }

  std::vector<localroute::Id> removed_dangling_ids;
  for (const CanvasDanglingSignal& d : canvas_model_.dangling_signals()) {
    if (interaction_.selection.dangling_ids.count(d.id) ||
        deleted_blocks.count(d.attached_block_id)) {
      cmd.removed_dangling_signals.push_back(d);
      removed_dangling_ids.push_back(d.id);
    }
  }
  for (localroute::Id did : removed_dangling_ids) {
    canvas_model_.RemoveDanglingSignal(did);
  }
  interaction_.selection.blocks.clear();
  interaction_.selection.highlighted_conns.clear();
  interaction_.selection.dangling_ids.clear();
  interaction_.selection.has_last_signal_click = false;
  interaction_.selection.last_signal_click_conn_id = 0;

  ReconcileReferenceSelection();
  if (deleted_blocks.count(interaction_.pointer.focused_block_id))
    interaction_.pointer.focused_block_id = 0;
  if (deleted_blocks.count(interaction_.selection.hover_block_id))
    interaction_.selection.hover_block_id = 0;
  if (interaction_.wiring.hover_pin.valid &&
      deleted_blocks.count(interaction_.wiring.hover_pin.block_id)) {
    interaction_.wiring.hover_pin = PinHit{};
  }
  if (interaction_.wiring.click_connect_active &&
      (deleted_blocks.count(interaction_.wiring.click_connect_src.block_id) ||
       (interaction_.wiring.click_connect_dangling_id != 0 &&
        std::find(removed_dangling_ids.begin(), removed_dangling_ids.end(),
                  interaction_.wiring.click_connect_dangling_id) !=
            removed_dangling_ids.end()))) {
    CancelPortClickConnect();
  }
  if (seen_conns.count(bp_highlight_conn_id_)) {
    bp_highlight_conn_id_ = 0;
  }
  interaction_.pointer.active_healing_id = 0;
  if (trace_state_.active) {
    bool trace_affected = seen_conns.count(trace_state_.anchor_conn) != 0;
    if (!trace_affected) {
      for (localroute::Id bid : deleted_blocks) {
        if (trace_state_.traced_blocks.count(bid)) {
          trace_affected = true;
          break;
        }
      }
    }
    if (!trace_affected) {
      for (localroute::Id cid : seen_conns) {
        if (trace_state_.traced_conns.count(cid) ||
            trace_state_.custom_conns.count(cid) ||
            std::find(trace_state_.candidate_conns.begin(),
                      trace_state_.candidate_conns.end(),
                      cid) != trace_state_.candidate_conns.end()) {
          trace_affected = true;
          break;
        }
      }
    }
    if (trace_affected) {
      ClearSignalTrace();
    }
  }

  std::vector<std::pair<localroute::Id, localroute::Id>> cleanup_nets;
  std::vector<std::pair<localroute::Id, localroute::Id>> busbar_pin_candidates;
  for (const localroute::Conn& c : cmd.conns) {
    cleanup_nets.emplace_back(c.src, c.sp);
    if (prune_busbar_pins) {
      if (deleted_blocks.count(c.src) == 0 && IsBusbarBlock(c.src)) {
        busbar_pin_candidates.emplace_back(c.src, c.sp);
      }
      if (deleted_blocks.count(c.dst) == 0 && IsBusbarBlock(c.dst)) {
        busbar_pin_candidates.emplace_back(c.dst, c.dp);
      }
    }
  }
  if (prune_busbar_pins) {
    for (const CanvasDanglingSignal& d : cmd.removed_dangling_signals) {
      if (!d.is_branch_anchor &&
          deleted_blocks.count(d.attached_block_id) == 0 &&
          IsBusbarBlock(d.attached_block_id)) {
        busbar_pin_candidates.emplace_back(d.attached_block_id,
                                           d.attached_pin_id);
      }
    }
  }

  QElapsedTimer timer;
  timer.start();
  // Grouping transfers the same blocks into a new owner rather than deleting
  // them.
  cmd.regrouping = !generate_dangling_and_healing && !prune_busbar_pins;
  DetachPages(cmd);
  for (localroute::Id bid : to_del_blocks) RemoveBlockIncremental(bid);
  for (localroute::Id cid : to_del_conns) {
    if (ActiveView().all_conns().count(cid)) RemoveConnectorIncremental(cid);
  }
  for (const auto& net : cleanup_nets) {
    CleanupDegenerateSolderJoints(net.first, net.second);
  }
  if (!anns_to_delete.empty()) {
    cmd.before_annotations = canvas_model_.annotations();
    auto& anns = canvas_model_.annotations();
    anns.erase(std::remove_if(anns.begin(), anns.end(),
                              [&](const CanvasAnnotation& a) {
                                return anns_to_delete.count(a.id) != 0;
                              }),
               anns.end());
    interaction_.selection.selected_area_id = 0;
    interaction_.selection.area_ids.clear();
    interaction_.selection.annotations.clear();
    cmd.after_annotations = anns;
  }
  RefreshViewmarksValidity();
  render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(render_state_.metrics.route_time_ms);
  const bool deleted_blocks_any = !cmd.blocks.empty();
  const bool has_delete_payload = !cmd.blocks.empty() || !cmd.conns.empty() ||
                                  !cmd.dangling_signals.empty() ||
                                  !cmd.removed_dangling_signals.empty() ||
                                  !cmd.before_annotations.empty();
  if (has_delete_payload) {
    if (prune_busbar_pins && !busbar_pin_candidates.empty()) {
      scene_.pages.undo_stack->beginMacro(QStringLiteral("Delete Selection"));
      PushEditPayload(std::move(cmd), QStringLiteral("Delete Selection"));
      PruneOrphanBusbarPins(busbar_pin_candidates, true);
      scene_.pages.undo_stack->endMacro();
    } else {
      PushEditPayload(std::move(cmd), QStringLiteral("Delete Selection"));
    }
  } else if (prune_busbar_pins && !busbar_pin_candidates.empty()) {
    PruneOrphanBusbarPins(busbar_pin_candidates, false);
  }
  RefreshAfterIncrementalEdit();
  if (deleted_blocks_any) {
    emit HierarchyChanged();
  }
}

void CanvasWidget::ClearBlockWires(localroute::Id block_id) {
  if (GuardCanvasLocked()) return;
  const auto& view = ActiveView();
  if (!view.all_blocks().count(block_id)) return;
  const std::vector<localroute::Id> conns = view.adjacent_conns(block_id);
  if (conns.empty()) return;
  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kDeleteItems;
  std::vector<std::pair<localroute::Id, localroute::Id>> busbar_pin_candidates;
  for (localroute::Id cid : conns) {
    if (view.all_conns().count(cid)) {
      const auto& c = view.all_conns().at(cid);
      cmd.conns.push_back(c);
      if (IsBusbarBlock(c.src)) busbar_pin_candidates.emplace_back(c.src, c.sp);
      if (IsBusbarBlock(c.dst)) busbar_pin_candidates.emplace_back(c.dst, c.dp);
      if (const CanvasSignalState* visual = canvas_model_.FindSignal(cid)) {
        cmd.signal_visuals.emplace_back(cid, *visual);
      }
      if (const auto rit = view.all_routes().find(cid);
          rit != view.all_routes().end()) {
        cmd.before_routes.emplace_back(cid, rit->second);
      }
    }
  }
  for (localroute::Id cid : conns)
    interaction_.selection.highlighted_conns.erase(cid);
  QElapsedTimer timer;
  timer.start();
  for (localroute::Id cid : conns) RemoveConnectorIncremental(cid);
  render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(render_state_.metrics.route_time_ms);
  if (!busbar_pin_candidates.empty()) {
    scene_.pages.undo_stack->beginMacro(QStringLiteral("Clear Block Wires"));
    PushEditPayload(std::move(cmd), QStringLiteral("Clear Block Wires"));
    PruneOrphanBusbarPins(busbar_pin_candidates, true);
    scene_.pages.undo_stack->endMacro();
  } else {
    PushEditPayload(std::move(cmd), QStringLiteral("Clear Block Wires"));
  }
  RefreshAfterIncrementalEdit();
}
