// Implements CommandStack undo/redo execution and nested macro transactions.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#include "canvas/core/command_engine.h"

#include <algorithm>
#include <limits>
#include <utility>

namespace canvas::core {
namespace {

class MacroCommand final : public ICanvasCommand {
 public:
  MacroCommand(std::string label,
               std::vector<std::unique_ptr<ICanvasCommand>> children)
      : label_(std::move(label)), children_(std::move(children)) {}

  void Undo() override {
    for (auto it = children_.rbegin(); it != children_.rend(); ++it) {
      (*it)->Undo();
    }
  }

  void Redo() override {
    for (auto& child : children_) {
      child->Redo();
    }
  }

  std::string Label() const override { return label_; }

 private:
  std::string label_;
  std::vector<std::unique_ptr<ICanvasCommand>> children_;
};

}  // namespace

LambdaCommand::LambdaCommand(std::string label, std::function<void()> undo_fn,
                             std::function<void()> redo_fn)
    : label_(std::move(label)),
      undo_fn_(std::move(undo_fn)),
      redo_fn_(std::move(redo_fn)) {}

void LambdaCommand::Undo() {
  if (undo_fn_) {
    undo_fn_();
  }
}

void LambdaCommand::Redo() {
  if (redo_fn_) {
    redo_fn_();
  }
}

CommandStack::CommandStack(std::size_t undo_limit)
    : undo_limit_(undo_limit == 0 ? 1 : undo_limit) {}

void CommandStack::SetUndoLimit(std::size_t limit) {
  undo_limit_ = (limit == 0 ? 1 : limit);
  EnforceUndoLimit();
}

void CommandStack::Push(std::unique_ptr<ICanvasCommand> cmd,
                        bool already_applied) {
  if (!cmd) {
    return;
  }
  if (!already_applied) {
    cmd->Redo();
  }
  if (!macro_stack_.empty()) {
    macro_stack_.back().children.push_back(std::move(cmd));
    return;
  }
  CommitTopLevelCommand(std::move(cmd));
}

bool CommandStack::Undo() {
  if (cursor_ == 0 || !macro_stack_.empty()) {
    return false;
  }
  --cursor_;
  commands_[cursor_]->Undo();
  return true;
}

bool CommandStack::Redo() {
  if (cursor_ >= commands_.size() || !macro_stack_.empty()) {
    return false;
  }
  commands_[cursor_]->Redo();
  ++cursor_;
  return true;
}

void CommandStack::Clear() {
  commands_.clear();
  macro_stack_.clear();
  cursor_ = 0;
  clean_index_ = 0;
  clean_lost_ = false;
}

void CommandStack::BeginMacro(std::string label) {
  macro_stack_.push_back(MacroFrame{std::move(label), {}});
}

bool CommandStack::EndMacro() {
  if (macro_stack_.empty()) {
    return false;
  }
  MacroFrame frame = std::move(macro_stack_.back());
  macro_stack_.pop_back();
  if (frame.children.empty()) {
    return true;
  }
  std::unique_ptr<ICanvasCommand> packed;
  if (frame.children.size() == 1 && frame.label.empty()) {
    packed = std::move(frame.children.front());
  } else {
    packed = std::make_unique<MacroCommand>(std::move(frame.label),
                                            std::move(frame.children));
  }
  if (!macro_stack_.empty()) {
    macro_stack_.back().children.push_back(std::move(packed));
  } else {
    CommitTopLevelCommand(std::move(packed));
  }
  return true;
}

bool CommandStack::CancelMacro() {
  if (macro_stack_.empty()) {
    return false;
  }
  MacroFrame frame = std::move(macro_stack_.back());
  macro_stack_.pop_back();
  for (auto it = frame.children.rbegin(); it != frame.children.rend(); ++it) {
    (*it)->Undo();
  }
  return true;
}

void CommandStack::MarkClean() {
  clean_index_ = cursor_;
  clean_lost_ = false;
}

std::string CommandStack::UndoText() const {
  return cursor_ > 0 ? commands_[cursor_ - 1]->Label() : std::string();
}

std::string CommandStack::RedoText() const {
  return cursor_ < commands_.size() ? commands_[cursor_]->Label()
                                    : std::string();
}

void CommandStack::CommitTopLevelCommand(std::unique_ptr<ICanvasCommand> cmd) {
  if (cursor_ < commands_.size()) {
    if (!clean_lost_ && clean_index_ > cursor_) {
      clean_lost_ = true;
    }
    commands_.erase(
        commands_.begin() + static_cast<std::ptrdiff_t>(cursor_),
        commands_.end());
  }

  if (cursor_ > 0 && cmd->MergeId() >= 0 &&
      commands_[cursor_ - 1]->MergeId() == cmd->MergeId() &&
      commands_[cursor_ - 1]->TryMergeWith(*cmd)) {
    return;
  }

  commands_.push_back(std::move(cmd));
  cursor_ = commands_.size();
  EnforceUndoLimit();
}

void CommandStack::EnforceUndoLimit() {
  if (commands_.size() <= undo_limit_) {
    return;
  }
  const std::size_t excess = commands_.size() - undo_limit_;
  commands_.erase(
      commands_.begin(),
      commands_.begin() + static_cast<std::ptrdiff_t>(excess));
  cursor_ = (cursor_ > excess) ? (cursor_ - excess) : 0;
  if (!clean_lost_) {
    if (clean_index_ >= excess) {
      clean_index_ -= excess;
    } else {
      clean_lost_ = true;
      clean_index_ = std::numeric_limits<std::size_t>::max();
    }
  }
}

ScopedTransaction::ScopedTransaction(CommandStack& stack, std::string label)
    : stack_(stack), active_(true) {
  stack_.BeginMacro(std::move(label));
}

ScopedTransaction::~ScopedTransaction() {
  if (active_) {
    Commit();
  }
}

void ScopedTransaction::Commit() {
  if (!active_) {
    return;
  }
  active_ = false;
  stack_.EndMacro();
}

void ScopedTransaction::Rollback() {
  if (!active_) {
    return;
  }
  active_ = false;
  stack_.CancelMacro();
}

}  // namespace canvas::core
