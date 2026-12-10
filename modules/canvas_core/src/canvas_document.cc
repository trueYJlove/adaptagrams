// Implements CanvasDocument multi-page creation, lookup, and navigation stack.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#include "canvas/core/canvas_document.h"

#include <algorithm>
#include <unordered_set>
#include <utility>

namespace canvas::core {

CanvasDocument::CanvasDocument() { Clear(); }

PageSession& CanvasDocument::ActivePage() { return *pages_.at(active_page_id_); }

const PageSession& CanvasDocument::ActivePage() const {
  return *pages_.at(active_page_id_);
}

PageSession& CanvasDocument::EnsureSubPage(
    localroute::Id page_id, std::string name, localroute::Id parent_page_id,
    localroute::Id parent_subsystem_block_id) {
  auto [it, inserted] = pages_.try_emplace(page_id);
  if (inserted) {
    auto page = std::make_unique<PageSession>();
    page->page_id = page_id;
    page->name = name.empty() ? ("Page_" + std::to_string(page_id))
                              : std::move(name);
    page->parent_page_id =
        (page_id != 0 && pages_.count(parent_page_id) != 0) ? parent_page_id
                                                            : 0;
    page->parent_subsystem_block_id = parent_subsystem_block_id;
    it->second = std::move(page);
  } else if (!name.empty()) {
    it->second->name = std::move(name);
  }
  return *it->second;
}

PageSession* CanvasDocument::FindPage(localroute::Id page_id) {
  const auto it = pages_.find(page_id);
  return it == pages_.end() ? nullptr : it->second.get();
}

const PageSession* CanvasDocument::FindPage(localroute::Id page_id) const {
  const auto it = pages_.find(page_id);
  return it == pages_.end() ? nullptr : it->second.get();
}

bool CanvasDocument::RemovePage(localroute::Id page_id) {
  if (page_id == 0 || pages_.count(page_id) == 0) {
    return false;
  }
  if (active_page_id_ == page_id) {
    const auto trail = BreadcrumbTrail(page_id);
    active_page_id_ = (trail.size() >= 2) ? trail[trail.size() - 2] : 0;
  }
  pages_.erase(page_id);
  PruneMissingHistoryEntries();
  return true;
}

bool CanvasDocument::NavigateToPage(localroute::Id page_id,
                                    bool record_history) {
  if (pages_.count(page_id) == 0) {
    return false;
  }
  if (active_page_id_ == page_id) {
    return true;
  }
  active_page_id_ = page_id;
  if (record_history) {
    if (history_cursor_ + 1 < nav_history_.size()) {
      nav_history_.erase(
          nav_history_.begin() +
              static_cast<std::ptrdiff_t>(history_cursor_ + 1),
          nav_history_.end());
    }
    if (nav_history_.empty() || nav_history_.back() != page_id) {
      nav_history_.push_back(page_id);
      history_cursor_ = nav_history_.size() - 1;
    }
  }
  return true;
}

bool CanvasDocument::NavigateBack() {
  if (!CanNavigateBack()) {
    return false;
  }
  --history_cursor_;
  active_page_id_ = nav_history_[history_cursor_];
  return true;
}

bool CanvasDocument::NavigateForward() {
  if (!CanNavigateForward()) {
    return false;
  }
  ++history_cursor_;
  active_page_id_ = nav_history_[history_cursor_];
  return true;
}

std::vector<localroute::Id> CanvasDocument::BreadcrumbTrail(
    localroute::Id page_id) const {
  std::vector<localroute::Id> trail;
  std::unordered_set<localroute::Id> visited;
  localroute::Id cur = page_id;
  while (pages_.count(cur) != 0 && visited.insert(cur).second) {
    trail.push_back(cur);
    if (cur == 0) {
      break;
    }
    cur = pages_.at(cur)->parent_page_id;
  }
  if (trail.empty() || trail.back() != 0) {
    if (pages_.count(0) != 0 && visited.count(0) == 0) {
      trail.push_back(0);
    }
  }
  std::reverse(trail.begin(), trail.end());
  return trail;
}

void CanvasDocument::Clear() {
  pages_.clear();
  auto root = std::make_unique<PageSession>();
  root->page_id = 0;
  root->name = "Root";
  pages_.emplace(0, std::move(root));
  active_page_id_ = 0;
  nav_history_ = {0};
  history_cursor_ = 0;
}

void CanvasDocument::PruneMissingHistoryEntries() {
  std::vector<localroute::Id> filtered;
  filtered.reserve(nav_history_.size());
  std::size_t new_cursor = 0;
  for (std::size_t i = 0; i < nav_history_.size(); ++i) {
    const localroute::Id id = nav_history_[i];
    if (pages_.count(id) != 0 &&
        (filtered.empty() || filtered.back() != id)) {
      filtered.push_back(id);
      if (i <= history_cursor_) {
        new_cursor = filtered.size() - 1;
      }
    }
  }
  if (filtered.empty()) {
    filtered.push_back(0);
    new_cursor = 0;
  }
  nav_history_ = std::move(filtered);
  history_cursor_ = std::min(new_cursor, nav_history_.size() - 1);
}

}  // namespace canvas::core
