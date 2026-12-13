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
  IdMap annotations;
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
  for (auto& a : model.annotations()) {
    annotations.emplace(a.id, next->annotation);
    a.id = next->annotation++;
  }
  for (auto& a : model.annotations()) {
    for (auto& link : a.connectors) {
      link.id = next->annotation++;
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
    if (saved_pages_.count(id)) pending.push_back({id, parent});
  };
  for (Id id : roots) enqueue(id, current_page_id_, canvas_model_);
  for (std::size_t i = 0; i < pending.size(); ++i) {
    const auto [id, parent] = pending[i];
    const auto& source = saved_pages_.at(id);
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
                                     const std::vector<ClipboardPage>& pages) {
  // Match RecoverPageIds: leave both high sentinels unused. Check before
  // deleting on Cut, and again on Paste (the destination may have changed).
  std::uint64_t annotations = 0;
  std::uint64_t heals = 0;
  for (const auto& page : pages) {
    const auto& model = page.data.model;
    blocks += page.data.blocks.size();
    connections += page.data.conns.size() + model.dangling_signals().size();
    annotations += model.annotations().size();
    for (const auto& a : model.annotations())
      annotations += a.connectors.size();
    heals += model.healing_pairs().size();
  }
  constexpr std::uint64_t limit = std::numeric_limits<Id>::max() - 1;
  const auto fits = [](Id next, std::uint64_t count) {
    return next && next <= limit && count <= limit - next;
  };
  if (fits(next_block_id_, blocks) && fits(next_conn_id_, connections) &&
      fits(next_annotation_id_, annotations) && fits(next_healing_id_, heals))
    return true;
  emit StatusMessageRequested(
      tr("Not enough project IDs to copy the selection."));
  return false;
}

bool CanvasWidget::PrepareBlockCopies(
    const std::vector<Id>& roots, BlockCopies* copies,
    const std::vector<ClipboardPage>* clipboard) {
  std::vector<ClipboardPage> drag;
  if (!clipboard && !CaptureSubtrees(roots, &drag)) return false;
  const auto& pages = clipboard ? *clipboard : drag;
  const auto connections = clipboard
                               ? clipboard_command_.conns.size() +
                                     clipboard_command_.dangling_signals.size()
                               : ActiveView().all_conns().size();
  if (!CheckCopyCapacity(roots.size(), connections, pages)) return false;
  PageIdCounters next{next_block_id_, next_conn_id_, next_annotation_id_,
                      next_healing_id_};
  std::unordered_map<Id, Owner> owners;
  for (Id old : roots) {
    copies->ids.emplace(old, next.block);
    if (!pages.empty())
      owners.emplace(old, Owner{next.block, current_page_id_});
    ++next.block;
  }
  try {
    for (const auto& page : pages) {
      const auto& src = page.data;
      const auto [id, parent] = owners.at(src.page_id);
      if (saved_pages_.count(id) || copies->pages.count(id))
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
  next_block_id_ = next.block;
  next_conn_id_ = next.connection;
  next_annotation_id_ = next.annotation;
  next_healing_id_ = next.healing;
  return true;
}

void CanvasWidget::InstallCopiedPages(BlockCopies* copies) {
  for (const auto& entry : copies->pages) {
    const Id id = entry.first;
    auto& page = *entry.second;
    CanvasModel& parent =
        page.parent_subsystem_id == current_page_id_
            ? canvas_model_
            : copies->pages.at(page.parent_subsystem_id)->model;
    if (auto* block = parent.FindBlock(id)) {
      page.name = block->name;
      page.UpdatePreview(block);
    }
    HierarchyPage child;
    child.name = page.name;
    child.parent_subsystem_id = id;
    parent.hierarchy().push_back(std::move(child));
  }
  saved_pages_.merge(copies->pages);
}
