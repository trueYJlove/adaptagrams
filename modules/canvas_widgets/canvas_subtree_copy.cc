// Value snapshots for copying subsystem trees without sharing undo stacks.
// See docs/guide/14_canvas_widgets_and_app.md

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "canvas_widget.h"

using namespace canvas::core;

namespace {
using localroute::Id;
using IdMap = std::unordered_map<Id, Id>;
using canvas::core::PageIdCounters;

bool IsContainer(const CanvasBlockState* block) {
  return block && (block->shape == BlockShape::kSubsystem ||
                   block->shape == BlockShape::kModelReference);
}

// An old annotation can still have a deleted target. Its fallback position
// survives; never let its old number bind to an unrelated pasted object.
Id Resolve(const IdMap& ids, Id id) {
  const auto it = ids.find(id);
  return it == ids.end() ? 0 : it->second;
}

std::uint64_t AnnotationIdCount(const std::vector<CanvasAnnotation>& items) {
  std::uint64_t count = items.size();
  for (const auto& item : items) count += item.connectors.size();
  return count;
}

// Allocate the entire group before resolving links: a note can point to
// an area that follows it in the document.
IdMap AssignAnnotationIds(std::vector<CanvasAnnotation>* items, Id* next) {
  IdMap ids;
  for (auto& item : *items) {
    ids.emplace(item.id, *next);
    item.id = (*next)++;
  }
  for (auto& item : *items)
    for (auto& link : item.connectors) link.id = (*next)++;
  return ids;
}

struct Owner {
  Id id;
  Id parent;
};

// Block/line IDs in imported documents may repeat on different pages.
// Only the owners of subsystem pages have project-wide identity.
void CopyPageContents(const canvas::core::SerializedPage& src, Id page_id,
                      PageIdCounters* next,
                      std::unordered_map<Id, Owner>* owners,
                      CanvasPageSnapshot* dest) {
  IdMap blocks;
  IdMap wires;
  CanvasModel& model = dest->model;
  model.set_show_signal_dimensions(src.model.show_signal_dimensions());
  model.set_hide_automatic_block_names(src.model.hide_automatic_block_names());
  for (auto block : src.blocks) {
    const Id old = block.id;
    block.id = next->block++;
    blocks.emplace(old, block.id);
    const auto* state = src.model.FindBlock(old);
    if (state) model.EnsureBlock(block.id, state->name) = *state;
    if (IsContainer(state)) (*owners)[old] = {block.id, page_id};
    dest->router->AddBlock(std::move(block));
  }
  for (auto wire : src.conns) {
    const Id old = wire.id;
    wire.id = next->connection++;
    wires.emplace(old, wire.id);
    wire.src = blocks.at(wire.src);
    wire.dst = blocks.at(wire.dst);
    if (const auto* state = src.model.FindSignal(old))
      model.EnsureSignal(wire.id) = *state;
    dest->router->AddConnector(wire);
  }
  for (const auto& route : src.routes)
    dest->router->RestoreRoute(wires.at(route.first), route.second);

  model.dangling_signals() = src.model.dangling_signals();
  for (auto& d : model.dangling_signals()) {
    wires.emplace(d.id, next->connection);
    d.id = next->connection++;
    d.attached_block_id = Resolve(blocks, d.attached_block_id);
  }
  model.healing_pairs() = src.model.healing_pairs();
  for (auto& pair : model.healing_pairs()) {
    pair.id = next->healing++;
    pair.stub_in_id = Resolve(wires, pair.stub_in_id);
    pair.stub_out_id = Resolve(wires, pair.stub_out_id);
    pair.src_block = Resolve(blocks, pair.src_block);
    pair.dst_block = Resolve(blocks, pair.dst_block);
  }
  model.annotations() = src.model.annotations();
  const auto annotations =
      AssignAnnotationIds(&model.annotations(), &next->annotation);
  for (auto& a : model.annotations()) {
    for (auto& link : a.connectors) {
      link.target_block_id = Resolve(blocks, link.target_block_id);
      link.target_area_id = Resolve(annotations, link.target_area_id);
    }
  }
  model.RestoreZOrder();
  dest->next_block_id = next->block;
  dest->next_conn_id = next->connection;
  dest->next_annotation_id = next->annotation;
}
}  // namespace

bool CanvasWidget::CaptureSubtrees(const std::vector<Id>& roots,
                                   std::vector<ClipboardPage>* pages) {
  // Breadth first: a child can only be instantiated after its owner. Capture
  // values now, not pointers into saved_pages_ or a mutable deletion command.
  std::vector<Owner> pending;
  std::unordered_set<Id> seen;
  auto enqueue = [&](Id id, Id parent, const CanvasModel& model) {
    if (!IsContainer(model.FindBlock(id))) return;
    if (scene_.pages.saved_pages.count(id)) pending.push_back({id, parent});
  };
  for (Id id : roots) enqueue(id, scene_.pages.current_page_id, canvas_model_);
  for (std::size_t i = 0; i < pending.size(); ++i) {
    const auto [id, parent] = pending[i];
    const auto& source = scene_.pages.saved_pages.at(id);
    if (!source || !source->router || source->parent_subsystem_id != parent ||
        !seen.insert(id).second) {
      emit StatusMessageRequested(tr("Cannot copy an inconsistent page tree."));
      return false;
    }
    pages->push_back(
        {PageData(id, *source), source->router->config(), source->mode});
    for (const auto& block : pages->back().data.blocks)
      enqueue(block.id, id, source->model);
  }
  return true;
}

bool CanvasWidget::CheckCopyCapacity(std::size_t blocks,
                                     std::size_t connections,
                                     const std::vector<ClipboardPage>& pages,
                                     std::uint64_t annotations) {
  // Match RecoverPageIds: leave both high sentinels unused. Check before
  // deleting on Cut, and again on Paste (the destination may have changed).
  std::uint64_t heals = 0;
  for (const auto& page : pages) {
    const auto& model = page.data.model;
    blocks += page.data.blocks.size();
    connections += page.data.conns.size() + model.dangling_signals().size();
    annotations += AnnotationIdCount(model.annotations());
    heals += model.healing_pairs().size();
  }
  if (PageIdCounters::CanAllocate(scene_.routing.next_block_id, blocks) &&
      PageIdCounters::CanAllocate(scene_.routing.next_conn_id, connections) &&
      PageIdCounters::CanAllocate(scene_.routing.next_annotation_id,
                                  annotations) &&
      PageIdCounters::CanAllocate(scene_.routing.next_healing_id, heals))
    return true;
  emit StatusMessageRequested(
      tr("Not enough project IDs to copy the selection."));
  return false;
}

bool CanvasWidget::PrepareBlockCopies(
    const std::vector<Id>& roots, BlockCopies* copies,
    const std::vector<ClipboardPage>* clipboard, std::uint64_t annotations) {
  std::vector<ClipboardPage> drag;
  if (!clipboard && !CaptureSubtrees(roots, &drag)) return false;
  const auto& pages = clipboard ? *clipboard : drag;
  const auto connections = clipboard
                               ? clipboard_.command.conns.size() +
                                     clipboard_.command.dangling_signals.size()
                               : ActiveView().all_conns().size();
  if (!CheckCopyCapacity(roots.size(), connections, pages, annotations))
    return false;
  PageIdCounters next{scene_.routing.next_block_id, scene_.routing.next_conn_id,
                      scene_.routing.next_annotation_id,
                      scene_.routing.next_healing_id};
  std::unordered_map<Id, Owner> owners;
  for (Id old : roots) {
    copies->ids.emplace(old, next.block);
    if (!pages.empty())
      owners.emplace(old, Owner{next.block, scene_.pages.current_page_id});
    ++next.block;
  }
  try {
    for (const auto& page : pages) {
      const auto& src = page.data;
      const auto [id, parent] = owners.at(src.page_id);
      if (scene_.pages.saved_pages.count(id) || copies->pages.count(id))
        throw std::logic_error("duplicate page ID");
      auto snapshot = std::make_unique<PageSnapshot>();
      snapshot->router =
          std::make_unique<localroute::LocalOrthogonalRouter>(page.config);
      snapshot->parent_subsystem_id = parent;
      snapshot->name = src.name;
      snapshot->mode = page.mode;
      snapshot->zoom = src.zoom;
      snapshot->pan_offset = QPointF(src.pan_x, src.pan_y);
      CopyPageContents(src, id, &next, &owners, snapshot.get());
      copies->pages.emplace(id, std::move(snapshot));
    }
  } catch (const std::logic_error& error) {
    emit StatusMessageRequested(tr("Cannot copy page: %1").arg(error.what()));
    return false;
  }
  scene_.routing.next_block_id = next.block;
  scene_.routing.next_conn_id = next.connection;
  scene_.routing.next_annotation_id = next.annotation;
  scene_.routing.next_healing_id = next.healing;
  return true;
}

bool CanvasWidget::BeginAreaCopy(BlockCopies* copies) {
  auto* area = Gesture<AreaDragSession>();
  if (!area) return false;
  auto& annotations = canvas_model_.annotations();
  std::unordered_map<Id, std::size_t> source;
  source.reserve(annotations.size());
  for (std::size_t i = 0; i < annotations.size(); ++i)
    source.emplace(annotations[i].id, i);
  std::vector<CanvasAnnotation> group;
  group.reserve(area->ann_initial.size() + 1);
  auto include = [&](Id id) {
    const auto it = source.find(id);
    if (it == source.end()) return false;
    group.push_back(annotations[it->second]);
    return true;
  };
  if (!include(area->area_id)) return false;
  for (const auto& child : area->ann_initial)
    if (!include(child.first)) return false;
  if (!PrepareBlockCopies(area->block_ids, copies, nullptr,
                          AnnotationIdCount(group)))
    return false;

  // Same-page copies keep live external targets. Missing ones retain only
  // their fallback point, never a number that a new object might acquire.
  const auto ids =
      AssignAnnotationIds(&group, &scene_.routing.next_annotation_id);
  const auto target = [](Id id, const IdMap& mapped, const auto& live) {
    if (const Id copy = Resolve(mapped, id)) return copy;
    return live.count(id) ? id : Id{0};
  };
  const auto& blocks = ActiveView().all_blocks();
  for (auto& item : group) {
    for (auto& link : item.connectors) {
      link.target_block_id = target(link.target_block_id, copies->ids, blocks);
      link.target_area_id = target(link.target_area_id, ids, source);
    }
  }

  area->dup_spawned = true;
  interaction_.block_drag.pending_dup_cmd = EditPayload{};
  interaction_.block_drag.pending_dup_cmd.kind = EditPayload::Kind::kAddItems;
  interaction_.block_drag.pending_dup_cmd.before_annotations = annotations;
  area->initial_rect = group.front().rect;
  area->area_id = group.front().id;
  interaction_.selection.selected_area_id = area->area_id;
  area->ann_initial.clear();
  for (auto& item : group) {
    item.z_order = canvas_model_.NextZOrder();
    if (item.id != area->area_id)
      area->ann_initial.emplace_back(item.id, item.rect);
    annotations.push_back(std::move(item));
  }
  return true;
}

void CanvasWidget::InstallCopiedPages(BlockCopies* copies) {
  for (const auto& entry : copies->pages) {
    const Id id = entry.first;
    auto& page = *entry.second;
    CanvasModel& parent =
        page.parent_subsystem_id == scene_.pages.current_page_id
            ? canvas_model_
            : copies->pages.at(page.parent_subsystem_id)->model;
    if (auto* block = parent.FindBlock(id)) {
      page.name = block->name;
      page.UpdatePreview(block);
    }
  }
  scene_.pages.saved_pages.merge(copies->pages);
}
