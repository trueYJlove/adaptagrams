// Undo/redo execution, EditPayload application, RouteAll, and SVG export.
// Bridges CanvasEditCommand state snapshots with CanvasWidget and router.
// See docs/guide/14_canvas_widgets_and_app.md

#include <QApplication>
#include <QBuffer>
#include <QClipboard>
#include <QDateTime>
#include <QDebug>
#include <QFontMetricsF>
#include <QLineEdit>
#include <QMenu>
#include <QMessageBox>
#include <QPlainTextEdit>
#include <QScreen>
#include <QtGlobal>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <exception>
#include <initializer_list>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "canvas/core/interaction_config.h"
#include "canvas_geometry.h"
#include "canvas_widget.h"
#include "localroute/electrical_layout.h"
#include "localroute/layered_layout.h"

using namespace canvas::core;

using namespace canvas_geometry;

struct DetachedPages {
  std::unordered_map<localroute::Id, std::unique_ptr<CanvasPageSnapshot>> pages;
  std::unordered_map<localroute::Id, std::unique_ptr<QUndoStack>> stacks;
};

void CanvasWidget::PruneNavigationHistory() {
  int new_index = -1;
  std::vector<NavHistoryEntry> retained;
  for (int i = 0; i < static_cast<int>(scene_.pages.nav_history.size()); ++i) {
    auto& entry = scene_.pages.nav_history[static_cast<std::size_t>(i)];
    if (!BuildPagePath(entry.page_id, &entry.stack)) continue;
    if (i <= scene_.pages.nav_history_index)
      new_index = static_cast<int>(retained.size());
    if (!retained.empty() && retained.back().page_id == entry.page_id &&
        retained.back().zoom == entry.zoom &&
        retained.back().pan_offset == entry.pan_offset) {
      if (i <= scene_.pages.nav_history_index) --new_index;
      continue;
    }
    retained.push_back(std::move(entry));
  }
  scene_.pages.nav_history = std::move(retained);
  scene_.pages.nav_history_index = new_index;
}

void CanvasWidget::ReparentPages(const std::vector<localroute::Id>& ids,
                                 localroute::Id parent) {
  for (auto id : ids) {
    auto it = scene_.pages.saved_pages.find(id);
    if (it != scene_.pages.saved_pages.end())
      it->second->parent_subsystem_id = parent;
  }
  if (!ids.empty()) PruneNavigationHistory();
}

void CanvasWidget::DetachPages(EditPayload& cmd) {
  if (cmd.regrouping) return;
  std::vector<localroute::Id> pending;
  auto add = [&](localroute::Id id) {
    const auto it = scene_.pages.saved_pages.find(id);
    if (id && it != scene_.pages.saved_pages.end() &&
        it->second->parent_subsystem_id == scene_.pages.current_page_id)
      pending.push_back(id);
  };
  if (cmd.subsystem_page_id) add(cmd.subsystem_page_id);
  for (const auto& b : cmd.blocks) add(b.id);
  if (pending.empty()) return;
  std::unordered_map<localroute::Id, std::vector<localroute::Id>> children;
  for (const auto& page : scene_.pages.saved_pages) {
    if (page.first)
      children[page.second->parent_subsystem_id].push_back(page.first);
  }
  auto removed = std::make_shared<DetachedPages>();
  while (!pending.empty()) {
    const auto id = pending.back();
    pending.pop_back();
    if (id == scene_.pages.current_page_id ||
        !scene_.pages.saved_pages.count(id))
      continue;
    removed->pages.insert(scene_.pages.saved_pages.extract(id));
    if (scene_.pages.page_undo_stacks.count(id)) {
      removed->stacks.insert(scene_.pages.page_undo_stacks.extract(id));
    }
    scene_.pages.content_preview_cache.erase(id);
    if (scene_.pages.exited_subsystem_id == id)
      scene_.pages.exited_subsystem_id = 0;
    const auto& nested = children[id];
    pending.insert(pending.end(), nested.begin(), nested.end());
  }
  cmd.detached_pages = std::move(removed);
  PruneNavigationHistory();
}

void CanvasWidget::RestorePages(EditPayload& cmd) {
  if (!cmd.detached_pages) return;
  // A pasted child may have been edited before undo detached its subtree.
  // Its live snapshot, not the original add command, owns the preview.
  for (auto& visual : cmd.block_visuals) {
    const auto page = cmd.detached_pages->pages.find(visual.first);
    if (page != cmd.detached_pages->pages.end())
      page->second->UpdatePreview(&visual.second);
  }
  scene_.pages.saved_pages.merge(cmd.detached_pages->pages);
  scene_.pages.page_undo_stacks.merge(cmd.detached_pages->stacks);
  cmd.detached_pages.reset();
}

bool CanvasWidget::ExportViewportSvg(const QString& path) const {
  if (path.isEmpty()) return false;
  try {
    std::vector<localroute::Id> hi(
        interaction_.selection.highlighted_conns.begin(),
        interaction_.selection.highlighted_conns.end());
    ActiveView().ExportRegionToSvg(path.toStdString(), WorldViewportRect(), hi);
    return true;
  } catch (const std::exception& error) {
    qWarning() << "SVG export failed:" << path << error.what();
    return false;
  } catch (...) {
    qWarning() << "SVG export failed:" << path;
    return false;
  }
}

bool CanvasWidget::Undo() {
  if (GuardCanvasLocked()) return false;
  if (interaction_.pointer.drag_kind != DragKind::kNone) CommitActiveDrag();
  if (!scene_.pages.undo_stack || !scene_.pages.undo_stack->canUndo())
    return false;
  scene_.pages.undo_stack->undo();
  emit StatusChanged();
  return true;
}

bool CanvasWidget::Redo() {
  if (GuardCanvasLocked()) return false;
  if (interaction_.pointer.drag_kind != DragKind::kNone) CommitActiveDrag();
  if (!scene_.pages.undo_stack || !scene_.pages.undo_stack->canRedo())
    return false;
  scene_.pages.undo_stack->redo();
  emit StatusChanged();
  return true;
}

namespace {

// Commands own only the fields they changed. In particular, do not
// rewind independently updated route or simulation state from a copied model.
template <typename State, typename... Members>
bool ReplayChangedFields(State* current, const State& from, const State& to,
                         Members... members) {
  bool changed = false;
  const auto replay = [&](auto member) {
    if (from.*member == to.*member) return;
    changed = true;
    if (current) current->*member = to.*member;
  };
  (replay(members), ...);
  return changed;
}

// A child page can change between a parent edit and replay. Its preview
// belongs to the live page, never to an earlier parent block snapshot.
void ReplayBlockFormat(CanvasBlockState* current, const CanvasBlockState& from,
                       const CanvasBlockState& to) {
  using State = CanvasBlockState;
  ReplayChangedFields(
      current, from, to, &State::force_show_name, &State::force_hide_name,
      &State::name_placement, &State::port_label_mode, &State::port_labels,
      &State::commented_out, &State::commented_through,
      &State::foreground_color, &State::fill_color, &State::shadow_enabled,
      &State::show_shadow_accent, &State::bus_compact_notation,
      &State::font_family, &State::font_size);
}

bool ReplayInspectorBlock(CanvasBlockState* current,
                          const CanvasBlockState& from,
                          const CanvasBlockState& to) {
  using State = CanvasBlockState;
  return ReplayChangedFields(
      current, from, to, &State::name, &State::manually_renamed,
      &State::generated_name, &State::main_parameter, &State::tag,
      &State::foreground_color, &State::fill_color, &State::name_placement,
      &State::force_show_name, &State::force_hide_name, &State::commented_out,
      &State::commented_through, &State::sample_time, &State::domain,
      &State::secondary_domain, &State::port_label_mode,
      &State::content_preview_enabled);
}

bool ReplayInspectorSignal(CanvasSignalState* current,
                           const CanvasSignalState& from,
                           const CanvasSignalState& to) {
  using State = CanvasSignalState;
  return ReplayChangedFields(
      current, from, to, &State::name, &State::visible_name, &State::type,
      &State::domain, &State::sample_time, &State::logged, &State::test_point,
      &State::breakpoint, &State::value_state, &State::value_text,
      &State::simulation_value_visible);
}

}  // namespace

void CanvasWidget::UpdateBlockVisualFromInspector(
    localroute::Id id, const CanvasBlockState& updated) {
  if (GuardCanvasLocked() || !ActiveView().all_blocks().count(id)) return;
  const auto* current = canvas_model_.FindBlock(id);
  if (!current) return;
  // Archive only the two values for each changed property. Heavy previews,
  // bus values and other unrelated fields stay out of the undo history.
  CanvasBlockState after;
  if (!ReplayInspectorBlock(&after, *current, updated)) return;
  CanvasBlockState before;
  ReplayInspectorBlock(&before, updated, *current);

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kEditInspector;
  cmd.block_visuals.emplace_back(id, std::move(before));
  cmd.after_block_visuals.emplace_back(id, std::move(after));
  PushEditPayload(std::move(cmd), QStringLiteral("Edit Block Properties"),
                  /*already_applied=*/false);
}

void CanvasWidget::UpdateSignalVisualFromInspector(
    localroute::Id id, const CanvasSignalState& updated) {
  if (GuardCanvasLocked() || !ActiveView().all_conns().count(id)) return;
  const auto* current = canvas_model_.FindSignal(id);
  if (!current) return;
  // Archive only the two values for each changed property. Heavy previews,
  // bus values and other unrelated fields stay out of the undo history.
  CanvasSignalState after;
  if (!ReplayInspectorSignal(&after, *current, updated)) return;
  CanvasSignalState before;
  ReplayInspectorSignal(&before, updated, *current);

  EditPayload cmd;
  cmd.kind = EditPayload::Kind::kEditInspector;
  cmd.signal_visuals.emplace_back(id, std::move(before));
  cmd.after_signal_visuals.emplace_back(id, std::move(after));
  PushEditPayload(std::move(cmd), QStringLiteral("Edit Signal Properties"),
                  /*already_applied=*/false);
}

void CanvasWidget::EditSelectedSignalFlags(
    const QString& text,
    const std::function<void(EditPayload::SignalFlags&)>& edit) {
  if (GuardCanvasLocked()) return;
  EditPayload::SignalFlagChanges changes;
  for (const auto id : interaction_.selection.highlighted_conns) {
    const auto* s = canvas_model_.FindSignal(id);
    if (!s) continue;
    const EditPayload::SignalFlags before{s->logged, s->test_point,
                                          s->breakpoint};
    auto after = before;
    edit(after);
    if (after.logged != before.logged ||
        after.test_point != before.test_point ||
        after.breakpoint != before.breakpoint) {
      changes.push_back({id, before, after});
    }
  }
  if (!changes.empty()) {
    PushEditPayload(EditPayload::MakeSignalFlags(std::move(changes)), text,
                    /*already_applied=*/false);
  }
}

void CanvasWidget::ApplyEditPayload(EditPayload& cmd, bool is_redo) {
  QElapsedTimer timer;
  timer.start();
  const auto& view = ActiveView();

  // Move the latest live record into the command only when removing a wire.
  // Non-command port values may have changed since creation or the last undo.
  const auto detach_signals = [&](const auto& conns, auto& visuals) {
    visuals.clear();
    visuals.reserve(conns.size());
    for (const auto& conn : conns) {
      if (auto* s = canvas_model_.FindSignal(conn.id))
        visuals.emplace_back(conn.id, std::move(*s));
    }
  };
  const auto restore_signals = [&](auto& visuals) {
    for (auto& [id, signal] : visuals)
      canvas_model_.EnsureSignal(id) = std::move(signal);
    visuals.clear();
  };

  const auto replay_pin_visual = [&] {
    if (!cmd.block_visual_delta) return;
    using State = CanvasBlockState;
    const auto& from = is_redo ? cmd.block_visual_delta->before
                               : cmd.block_visual_delta->after;
    const auto& to = is_redo ? cmd.block_visual_delta->after
                             : cmd.block_visual_delta->before;
    ReplayChangedFields(canvas_model_.FindBlock(cmd.pin_block_id), from, to,
                        &State::quarter_turns, &State::flipped,
                        &State::port_labels, &State::main_parameter);
    scene_.pages.content_preview_cache.erase(cmd.pin_block_id);
  };

  switch (cmd.kind) {
    case EditPayload::Kind::kMoveBlocks: {
      const auto& rects = is_redo ? cmd.after_rects : cmd.before_rects;
      std::vector<std::pair<localroute::Id, localroute::Rect>> live;
      for (const auto& kv : rects) {
        if (view.all_blocks().count(kv.first)) live.push_back(kv);
      }
      ApplyBlockMovesDelta(live);
      if (!is_redo) {
        detach_signals(cmd.added_conns, cmd.added_signal_visuals);
        for (const localroute::Conn& conn : cmd.added_conns) {
          if (ActiveView().all_conns().count(conn.id)) {
            interaction_.selection.highlighted_conns.erase(conn.id);
            RemoveConnectorIncremental(conn.id);
          }
        }
        if (cmd.pin_block_id != 0 &&
            ActiveView().all_blocks().count(cmd.pin_block_id)) {
          const localroute::Rect cur_r =
              ActiveView().block(cmd.pin_block_id).rect;
          const localroute::Rect target_r =
              (cmd.old_rect.l < cmd.old_rect.r &&
               cmd.old_rect.t < cmd.old_rect.b &&
               std::isfinite(cmd.old_rect.l) && std::isfinite(cmd.old_rect.t) &&
               std::isfinite(cmd.old_rect.r) && std::isfinite(cmd.old_rect.b))
                  ? cmd.old_rect
                  : cur_r;
          if (mode_ == RouteMode::kSync && sync_router_) {
            (void)sync_router_->UpdateBlockPins(cmd.pin_block_id, target_r,
                                                cmd.old_pins);
          } else if (mode_ == RouteMode::kAsync && async_router_) {
            (void)async_router_->UpdateBlockPins(cmd.pin_block_id, target_r,
                                                 cmd.old_pins);
          }
          replay_pin_visual();
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.RemoveDanglingSignal(d.id);
        }
        restore_signals(cmd.signal_visuals);
        for (const localroute::Conn& conn : cmd.conns) {
          if (!ActiveView().all_conns().count(conn.id)) {
            const auto saved =
                std::find_if(cmd.before_routes.begin(), cmd.before_routes.end(),
                             [&](const auto& r) { return r.first == conn.id; });
            AddConnectorIncremental(
                conn,
                saved == cmd.before_routes.end() ? nullptr : &saved->second,
                /*sync_nets=*/false);
          }
        }
        RestoreRoutesBatch(cmd.before_routes);
      } else {
        detach_signals(cmd.conns, cmd.signal_visuals);
        for (const localroute::Conn& conn : cmd.conns) {
          if (ActiveView().all_conns().count(conn.id)) {
            interaction_.selection.highlighted_conns.erase(conn.id);
            RemoveConnectorIncremental(conn.id);
          }
        }
        if (cmd.pin_block_id != 0 &&
            ActiveView().all_blocks().count(cmd.pin_block_id)) {
          const localroute::Rect cur_r =
              ActiveView().block(cmd.pin_block_id).rect;
          const localroute::Rect target_r =
              (cmd.new_rect.l < cmd.new_rect.r &&
               cmd.new_rect.t < cmd.new_rect.b &&
               std::isfinite(cmd.new_rect.l) && std::isfinite(cmd.new_rect.t) &&
               std::isfinite(cmd.new_rect.r) && std::isfinite(cmd.new_rect.b))
                  ? cmd.new_rect
                  : cur_r;
          if (mode_ == RouteMode::kSync && sync_router_) {
            (void)sync_router_->UpdateBlockPins(cmd.pin_block_id, target_r,
                                                cmd.new_pins);
          } else if (mode_ == RouteMode::kAsync && async_router_) {
            (void)async_router_->UpdateBlockPins(cmd.pin_block_id, target_r,
                                                 cmd.new_pins);
          }
          replay_pin_visual();
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
        restore_signals(cmd.added_signal_visuals);
        for (const localroute::Conn& conn : cmd.added_conns) {
          if (!ActiveView().all_conns().count(conn.id)) {
            const auto saved =
                std::find_if(cmd.after_routes.begin(), cmd.after_routes.end(),
                             [&](const auto& r) { return r.first == conn.id; });
            AddConnectorIncremental(
                conn,
                (saved == cmd.after_routes.end() ||
                 saved->second.status == localroute::Status::kPending)
                    ? nullptr
                    : &saved->second,
                /*sync_nets=*/false);
          }
        }
        RestoreRoutesBatch(cmd.after_routes);
      }
      if (mode_ == RouteMode::kAsync && async_router_) async_router_->Settle();
      SyncAttachedDanglingSignals();
      if (!cmd.before_annotations.empty() || !cmd.after_annotations.empty()) {
        canvas_model_.annotations() =
            is_redo ? cmd.after_annotations : cmd.before_annotations;
      }
      break;
    }
    case EditPayload::Kind::kAddItems: {
      if (!is_redo) {
        DetachPages(cmd);
      } else {
        RestorePages(cmd);
      }
      if (!is_redo) {
        detach_signals(cmd.conns, cmd.signal_visuals);
        for (const auto& c : cmd.conns) {
          interaction_.selection.highlighted_conns.erase(c.id);
          RemoveConnectorIncremental(c.id);
        }
        for (const auto& b : cmd.blocks) {
          interaction_.selection.blocks.erase(b.id);
          RemoveBlockIncremental(b.id);
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.RemoveDanglingSignal(d.id);
        }
      } else {
        for (const auto& v : cmd.block_visuals) {
          canvas_model_.EnsureBlock(v.first, v.second.name) = v.second;
        }
        restore_signals(cmd.signal_visuals);
        for (const auto& b : cmd.blocks) AddBlockIncremental(b);
        std::unordered_map<localroute::Id, const localroute::Route*> saved;
        for (const auto& kv : cmd.after_routes)
          saved.emplace(kv.first, &kv.second);
        for (const auto& c : cmd.conns) {
          const auto sit = saved.find(c.id);
          AddConnectorIncremental(c, sit != saved.end() ? sit->second : nullptr,
                                  /*sync_nets=*/false);
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
      }
      break;
    }
    case EditPayload::Kind::kDeleteItems: {
      if (is_redo) {
        DetachPages(cmd);
      } else {
        RestorePages(cmd);
      }
      if (!is_redo) {
        for (const auto& v : cmd.block_visuals) {
          canvas_model_.EnsureBlock(v.first, v.second.name) = v.second;
        }
        restore_signals(cmd.signal_visuals);
        for (const auto& b : cmd.blocks) AddBlockIncremental(b);
        std::unordered_map<localroute::Id, const localroute::Route*> saved;
        for (const auto& kv : cmd.before_routes)
          saved.emplace(kv.first, &kv.second);
        for (const auto& c : cmd.conns) {
          const auto sit = saved.find(c.id);
          AddConnectorIncremental(c, sit != saved.end() ? sit->second : nullptr,
                                  /*sync_nets=*/false);
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.RemoveDanglingSignal(d.id);
        }
        for (const CanvasDanglingSignal& d : cmd.removed_dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
        canvas_model_.ClearHealingPrompts();
      } else {
        detach_signals(cmd.conns, cmd.signal_visuals);
        for (const auto& c : cmd.conns) {
          interaction_.selection.highlighted_conns.erase(c.id);
          RemoveConnectorIncremental(c.id);
        }
        for (const auto& b : cmd.blocks) {
          interaction_.selection.blocks.erase(b.id);
          RemoveBlockIncremental(b.id);
        }
        for (const CanvasDanglingSignal& d : cmd.removed_dangling_signals) {
          interaction_.selection.dangling_ids.erase(d.id);
          canvas_model_.RemoveDanglingSignal(d.id);
        }
        for (const CanvasDanglingSignal& d : cmd.dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
        if (cmd.blocks.size() == 1 && !cmd.dangling_signals.empty()) {
          const localroute::Block& deleted_blk = cmd.blocks.front();
          const localroute::Point gap_center{
              (deleted_blk.rect.l + deleted_blk.rect.r) * 0.5,
              (deleted_blk.rect.t + deleted_blk.rect.b) * 0.5};
          std::vector<localroute::Conn> incoming;
          std::vector<localroute::Conn> outgoing;
          for (const localroute::Conn& c : cmd.conns) {
            if (c.dst == deleted_blk.id && c.src != deleted_blk.id) {
              incoming.push_back(c);
            }
            if (c.src == deleted_blk.id && c.dst != deleted_blk.id) {
              outgoing.push_back(c);
            }
          }
          std::unordered_set<localroute::Id> used_stubs;
          const std::size_t pair_count =
              std::min(incoming.size(), outgoing.size());
          auto& stubs = canvas_model_.dangling_signals();
          for (std::size_t i = 0; i < pair_count; ++i) {
            const CanvasDanglingSignal* stub_in = nullptr;
            const CanvasDanglingSignal* stub_out = nullptr;
            for (const CanvasDanglingSignal& d : stubs) {
              if (used_stubs.count(d.id)) continue;
              if (d.is_output_free_end &&
                  d.attached_block_id == incoming[i].src &&
                  d.attached_pin_id == incoming[i].sp && !stub_in) {
                stub_in = &d;
              } else if (!d.is_output_free_end &&
                         d.attached_block_id == outgoing[i].dst &&
                         d.attached_pin_id == outgoing[i].dp && !stub_out &&
                         (!stub_in || d.id != stub_in->id)) {
                stub_out = &d;
              }
            }
            if (!stub_in || !stub_out) continue;
            used_stubs.insert(stub_in->id);
            used_stubs.insert(stub_out->id);
            if (!canvas::core::PageIdCounters::CanAllocate(
                    scene_.routing.next_healing_id))
              break;
            HealingPair hp;
            hp.id = scene_.routing.next_healing_id++;
            hp.stub_in_id = stub_in->id;
            hp.stub_out_id = stub_out->id;
            hp.src_block = incoming[i].src;
            hp.src_pin = incoming[i].sp;
            hp.dst_block = outgoing[i].dst;
            hp.dst_pin = outgoing[i].dp;
            hp.gap_center = gap_center;
            hp.visual = stub_in->visual;
            canvas_model_.healing_pairs().push_back(std::move(hp));
          }
        }
      }
      if (!cmd.before_annotations.empty() || !cmd.after_annotations.empty()) {
        canvas_model_.annotations() =
            is_redo ? cmd.after_annotations : cmd.before_annotations;
      }
      break;
    }
    case EditPayload::Kind::kUpdatePins: {
      if (view.all_blocks().count(cmd.pin_block_id)) {
        const auto& rect_target = is_redo ? cmd.new_rect : cmd.old_rect;
        const auto& pins_target = is_redo ? cmd.new_pins : cmd.old_pins;
        std::vector<localroute::Id> surviving;
        if (mode_ == RouteMode::kSync && sync_router_) {
          surviving = sync_router_->UpdateBlockPins(cmd.pin_block_id,
                                                    rect_target, pins_target);
          if (is_redo) {
            const auto ch = sync_router_->RerouteAffected({cmd.pin_block_id});
            UpdateRouteCacheForIds(ch);
          }
        } else if (mode_ == RouteMode::kAsync && async_router_) {
          surviving = async_router_->UpdateBlockPins(cmd.pin_block_id,
                                                     rect_target, pins_target);
          UpdateRouteCacheForIds(surviving);
        }
        if (!is_redo) {
          std::unordered_map<localroute::Id, const localroute::Route*> saved;
          for (const auto& kv : cmd.before_routes)
            saved.emplace(kv.first, &kv.second);
          restore_signals(cmd.signal_visuals);
          for (const auto& c : cmd.conns) {
            const auto sit = saved.find(c.id);
            AddConnectorIncremental(c,
                                    sit != saved.end() ? sit->second : nullptr,
                                    /*sync_nets=*/false);
          }
          for (localroute::Id cid : surviving) {
            if (const auto sit = saved.find(cid);
                sit != saved.end() &&
                sit->second->status != localroute::Status::kPending &&
                !sit->second->points.empty()) {
              if (mode_ == RouteMode::kSync && sync_router_) {
                sync_router_->RestoreRoute(cid, *sit->second);
              } else if (mode_ == RouteMode::kAsync && async_router_) {
                async_router_->RestoreRoute(cid, *sit->second);
              }
            }
          }
          if (mode_ == RouteMode::kSync && sync_router_ && !surviving.empty()) {
            std::vector<localroute::Id> missing_or_pending;
            const auto& routes = sync_router_->all_routes();
            for (localroute::Id cid : surviving) {
              const auto rit = routes.find(cid);
              if (rit == routes.end() ||
                  rit->second.status == localroute::Status::kPending ||
                  rit->second.points.size() < 2) {
                missing_or_pending.push_back(cid);
              }
            }
            if (!missing_or_pending.empty()) {
              const auto ch =
                  sync_router_->AutoRouteConnectors(missing_or_pending);
              UpdateRouteCacheForIds(ch);
            }
          }
          UpdateRouteCacheForIds(surviving);
        } else {
          detach_signals(cmd.conns, cmd.signal_visuals);
          for (const auto& c : cmd.conns) {
            interaction_.selection.highlighted_conns.erase(c.id);
            RemoveRouteCacheEntry(c.id);
            canvas_model_.RemoveSignal(c.id);
          }
          RestoreRoutesBatch(cmd.after_routes);
        }
        replay_pin_visual();
      }
      break;
    }
    case EditPayload::Kind::kModifyRoutes: {
      const auto& from =
          is_redo ? cmd.signal_visuals : cmd.added_signal_visuals;
      const auto& to = is_redo ? cmd.added_signal_visuals : cmd.signal_visuals;
      using State = CanvasSignalState;
      for (std::size_t i = 0; i < to.size(); ++i) {
        const auto& [id, target] = to[i];
        ReplayChangedFields(canvas_model_.FindSignal(id), from[i].second,
                            target, &State::is_diagonal_manual);
      }
      RestoreRoutesBatch(is_redo ? cmd.after_routes : cmd.before_routes);
      break;
    }
    case EditPayload::Kind::kEditLabels:
      if (const auto* edit = cmd.label_edit()) {
        ApplyLabelEdit(*edit, is_redo);
      }
      break;
    case EditPayload::Kind::kEditSignalFlags:
      if (const auto* changes = cmd.signal_flag_changes()) {
        for (const auto& change : *changes) {
          auto* s = canvas_model_.FindSignal(change.id);
          if (!s) continue;
          const auto& value = is_redo ? change.after : change.before;
          if (change.before.logged != change.after.logged)
            s->logged = value.logged;
          if (change.before.test_point != change.after.test_point)
            s->test_point = value.test_point;
          if (change.before.breakpoint != change.after.breakpoint)
            s->breakpoint = value.breakpoint;
        }
      }
      render_state_.backdrop.Invalidate();
      SyncActionBarOverlay();
      update();
      emit SelectionChanged();
      return;
    case EditPayload::Kind::kUpdateDiagram:
      if (const auto* changes = cmd.diagram_changes()) {
        for (const auto& change : *changes) {
          auto& sig = canvas_model_.EnsureSignal(change.id);
          const auto& value = is_redo ? change.after : change.before;
          if (change.before.type != change.after.type) sig.type = value.type;
          if (change.before.domain != change.after.domain)
            sig.domain = value.domain;
          if (change.before.width != change.after.width)
            sig.signal_dimension = value.width;
        }
      }
      // Signal metadata changes neither geometry nor page ownership.
      render_state_.backdrop.Invalidate();
      InvalidateMinimapCache(false);
      SyncRouterEquipotentialNets();
      SyncActionBarOverlay();
      update();
      emit SelectionChanged();
      return;
    case EditPayload::Kind::kEditText:
      if (const auto* edit = cmd.text_edit(); cmd.block_visual_delta && edit) {
        // Replay the actual result of the edit (including a legacy tag),
        // without reinterpreting the typed parameter.
        using State = CanvasBlockState;
        const auto& from = is_redo ? cmd.block_visual_delta->before
                                   : cmd.block_visual_delta->after;
        const auto& to = is_redo ? cmd.block_visual_delta->after
                                 : cmd.block_visual_delta->before;
        ReplayChangedFields(canvas_model_.FindBlock(edit->object_id), from, to,
                            &State::name, &State::manually_renamed,
                            &State::generated_name, &State::force_show_name,
                            &State::main_parameter, &State::tag,
                            &State::port_labels);
      } else {
        ApplyTextEdit(cmd, is_redo);
      }
      break;
    case EditPayload::Kind::kFormatBlocks:
    case EditPayload::Kind::kEditInspector: {
      const auto& from_blocks =
          is_redo ? cmd.block_visuals : cmd.after_block_visuals;
      const auto& to_blocks =
          is_redo ? cmd.after_block_visuals : cmd.block_visuals;
      for (std::size_t i = 0; i < to_blocks.size(); ++i) {
        const auto& [id, state] = to_blocks[i];
        auto* block = canvas_model_.FindBlock(id);
        if (cmd.kind == EditPayload::Kind::kFormatBlocks) {
          ReplayBlockFormat(block, from_blocks[i].second, state);
        } else {
          ReplayInspectorBlock(block, from_blocks[i].second, state);
          scene_.pages.content_preview_cache.erase(id);
        }
      }
      const auto& from_signals =
          is_redo ? cmd.signal_visuals : cmd.after_signal_visuals;
      const auto& to_signals =
          is_redo ? cmd.after_signal_visuals : cmd.signal_visuals;
      for (std::size_t i = 0; i < to_signals.size(); ++i) {
        const auto& [id, state] = to_signals[i];
        ReplayInspectorSignal(canvas_model_.FindSignal(id),
                              from_signals[i].second, state);
      }
      break;
    }
    case EditPayload::Kind::kHealSignal: {
      if (!is_redo) {
        detach_signals(cmd.conns, cmd.signal_visuals);
        for (const auto& c : cmd.conns) RemoveConnectorIncremental(c.id);
        for (const auto& d : cmd.removed_dangling_signals) {
          canvas_model_.AddDanglingSignal(d);
        }
      } else {
        for (const auto& d : cmd.removed_dangling_signals) {
          canvas_model_.RemoveDanglingSignal(d.id);
        }
        restore_signals(cmd.signal_visuals);
        std::unordered_map<localroute::Id, const localroute::Route*> saved;
        for (const auto& kv : cmd.after_routes)
          saved.emplace(kv.first, &kv.second);
        for (const auto& c : cmd.conns) {
          const auto sit = saved.find(c.id);
          AddConnectorIncremental(c, sit != saved.end() ? sit->second : nullptr,
                                  /*sync_nets=*/false);
        }
      }
      break;
    }
    case EditPayload::Kind::kModifyAnnotations:
      canvas_model_.annotations() =
          is_redo ? cmd.after_annotations : cmd.before_annotations;
      break;
    case EditPayload::Kind::kAnnotationDelta:
      if (const auto* delta = cmd.annotation_delta()) {
        std::visit(
            [&](const auto& d) {
              using T = std::decay_t<decltype(d)>;
              if constexpr (std::is_same_v<T,
                                           EditPayload::AnnotationLinkDelta>) {
                for (auto& note : canvas_model_.annotations()) {
                  if (note.id != d.source) continue;
                  auto& links = note.connectors;
                  if (is_redo) {
                    links.push_back(d.link);
                  } else {
                    const auto it = std::find_if(
                        links.begin(), links.end(),
                        [&](const auto& link) { return link.id == d.link.id; });
                    if (it == links.end()) return;
                    links.erase(it);
                  }
                  RefreshAfterAnnotationCommand(false, false);
                  return;
                }
              } else if constexpr (std::is_same_v<
                                       T, EditPayload::AnnotationMoveDelta>) {
                for (auto& note : canvas_model_.annotations()) {
                  if (note.id != d.source) continue;
                  note.rect = is_redo ? d.after : d.before;
                  RefreshAfterAnnotationCommand(true, false);
                  return;
                }
              } else if constexpr (std::is_same_v<
                                       T, EditPayload::AnnotationTextDelta>) {
                for (auto& note : canvas_model_.annotations()) {
                  if (note.id != d.id) continue;
                  if (is_redo) {
                    d.after.ApplyChanges(note, d.before);
                  } else {
                    d.before.ApplyChanges(note, d.after);
                  }
                  RefreshAfterAnnotationCommand(false, true);
                  return;
                }
              }
            },
            *delta);
      }
      return;
    case EditPayload::Kind::kCreateSubsystem:
      if (is_redo) {
        RestorePages(cmd);
        ReparentPages(cmd.grouped_pages, cmd.subsystem_page_id);
      } else {
        // Ungroup existing children; only the new wrapper belongs to this
        // command.
        ReparentPages(cmd.grouped_pages, scene_.pages.current_page_id);
        DetachPages(cmd);
      }
      break;
    case EditPayload::Kind::kAutoArrange: {
      const auto* arr = cmd.auto_arrange();
      const auto& rects = is_redo ? cmd.after_rects : cmd.before_rects;
      const auto& routes = is_redo ? cmd.after_routes : cmd.before_routes;
      const auto empty_pins = std::vector<
          std::pair<localroute::Id, std::vector<localroute::Pin>>>{};
      const auto& pin_updates =
          arr ? (is_redo ? arr->after_block_pins : arr->before_block_pins)
              : empty_pins;
      const bool routes_pruned = arr && arr->routes_pruned;
      std::vector<std::pair<localroute::Id, localroute::Rect>> live_rects;
      live_rects.reserve(rects.size());
      for (const auto& kv : rects) {
        if (view.all_blocks().count(kv.first)) {
          live_rects.push_back(kv);
        }
      }
      std::vector<std::pair<localroute::Id, std::vector<localroute::Pin>>>
          live_pins;
      live_pins.reserve(pin_updates.size());
      for (const auto& pk : pin_updates) {
        if (view.all_blocks().count(pk.first)) {
          live_pins.push_back(pk);
        }
      }
      std::vector<std::pair<localroute::Id, localroute::Route>> live_routes;
      live_routes.reserve(routes.size());
      for (const auto& kv : routes) {
        if (view.all_conns().count(kv.first)) {
          live_routes.push_back(kv);
        }
      }
      if (mode_ == RouteMode::kSync && sync_router_) {
        for (const auto& pk : live_pins) {
          const localroute::Rect cur_r = sync_router_->block(pk.first).rect;
          (void)sync_router_->UpdateBlockPins(pk.first, cur_r, pk.second);
        }
        if (!live_rects.empty()) {
          sync_router_->MoveBlocksBatch(live_rects);
        }
        if (routes_pruned) {
          RestoreRoutesBatch(live_routes);
          sync_router_->RouteAllParallel(0, /*reset_user_modified=*/false);
          // Routing may change a preserved automatic counterpart. The
          // recorded manual edit and its redo geometry are authoritative.
          RestoreRoutesBatch(live_routes);
        } else {
          RestoreRoutesBatch(live_routes);
        }
      } else if (mode_ == RouteMode::kAsync && async_router_) {
        if (routes_pruned) {
          async_router_->ApplyLayoutBatch(live_rects, live_pins, {});
          async_router_->StartAll();
          // Applying preserved overrides last drops those wires from the
          // pending wave and keeps stale worker results from replacing them.
          if (!live_routes.empty()) {
            async_router_->ApplyLayoutBatch({}, {}, live_routes);
          }
          EnsureAsyncTimerRunning();
        } else {
          async_router_->ApplyLayoutBatch(live_rects, live_pins, live_routes);
        }
      }
      ApplyLayoutVisuals(cmd, is_redo);
      SyncAttachedDanglingSignals();
      RebuildRouteCache();
      break;
    }
  }

  render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(render_state_.metrics.route_time_ms);
  InvalidateMinimapCache(false);
  PruneStaleSelectionAndClickConnect();
  RefreshAfterIncrementalEdit();
  if (cmd.kind != EditPayload::Kind::kMoveBlocks &&
      cmd.kind != EditPayload::Kind::kModifyRoutes &&
      cmd.kind != EditPayload::Kind::kEditLabels) {
    RefreshViewmarksValidity();
    emit HierarchyChanged();
  }
}

void CanvasWidget::RouteAll() {
  if (interaction_.pointer.drag_kind != DragKind::kNone) CommitActiveDrag();
  ClearUndoPreservingChanges();
  QElapsedTimer timer;
  timer.start();
  if (mode_ == RouteMode::kSync && sync_router_) {
    sync_router_->RouteAllParallel();
  } else if (mode_ == RouteMode::kAsync && async_router_) {
    async_router_->Prioritize(
        WorldViewportRect(),
        std::vector<localroute::Id>(interaction_.selection.blocks.begin(),
                                    interaction_.selection.blocks.end()));
    async_router_->StartAll();
    EnsureAsyncTimerRunning();
  }
  render_state_.metrics.route_time_ms =
      static_cast<double>(timer.nsecsElapsed()) / 1e6;
  RecordRouteSample(render_state_.metrics.route_time_ms);
  interaction_.selection.has_last_signal_click = false;
  interaction_.selection.last_signal_click_conn_id = 0;
  RebuildRouteCache();
  SyncActionBarOverlay();
  update();
  emit StatusChanged();
}
