// Declares ICanvasCommand, CommandStack, and ScopedTransaction for undo/redo.
// Layer: L1 canvas_core (Qt5::Core only; zero QtGui/QtWidgets dependencies).
// See docs/guide/11_canvas_core.md

#ifndef LOCALROUTE_CANVAS_CORE_COMMAND_ENGINE_H_
#define LOCALROUTE_CANVAS_CORE_COMMAND_ENGINE_H_

#include <cstddef>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "canvas/core/interaction_config.h"

namespace canvas::core {

/// Pure C++17 reversible command interface with optional sequential coalescing.
class ICanvasCommand {
 public:
  virtual ~ICanvasCommand() = default;
  virtual void Undo() = 0;
  virtual void Redo() = 0;
  virtual std::string Label() const = 0;
  virtual int MergeId() const { return -1; }
  virtual bool TryMergeWith(const ICanvasCommand& /*next*/) { return false; }
};

/// Simple closure-backed reversible command.
class LambdaCommand final : public ICanvasCommand {
 public:
  LambdaCommand(std::string label, std::function<void()> undo_fn,
                std::function<void()> redo_fn);

  void Undo() override;
  void Redo() override;
  std::string Label() const override { return label_; }

 private:
  std::string label_;
  std::function<void()> undo_fn_;
  std::function<void()> redo_fn_;
};

/// Bounded undo/redo history stack with command merging, nested macros,
/// transactional rollback, and clean-state tracking.
class CommandStack {
 public:
  explicit CommandStack(
      std::size_t undo_limit = InteractionConfig::kUndoStackLimit);

  void SetUndoLimit(std::size_t limit);
  std::size_t undo_limit() const { return undo_limit_; }

  void Push(std::unique_ptr<ICanvasCommand> cmd, bool already_applied = true);
  bool Undo();
  bool Redo();
  void Clear();

  void BeginMacro(std::string label);
  bool EndMacro();
  bool CancelMacro();

  void MarkClean();
  bool IsClean() const { return clean_index_ == cursor_; }

  bool CanUndo() const { return cursor_ > 0; }
  bool CanRedo() const { return cursor_ < commands_.size(); }
  std::size_t UndoCount() const { return cursor_; }
  std::size_t RedoCount() const { return commands_.size() - cursor_; }
  std::size_t Count() const { return commands_.size(); }
  int MacroDepth() const { return static_cast<int>(macro_stack_.size()); }

  std::string UndoText() const;
  std::string RedoText() const;

 private:
  struct MacroFrame {
    std::string label;
    std::vector<std::unique_ptr<ICanvasCommand>> children;
  };

  void EnforceUndoLimit();
  void CommitTopLevelCommand(std::unique_ptr<ICanvasCommand> cmd);

  std::size_t undo_limit_ = InteractionConfig::kUndoStackLimit;
  std::vector<std::unique_ptr<ICanvasCommand>> commands_;
  std::size_t cursor_ = 0;
  std::size_t clean_index_ = 0;
  bool clean_lost_ = false;
  std::vector<MacroFrame> macro_stack_;
};

/// RAII macro/transaction guard on CommandStack; commits on destruction unless
/// Commit() or Rollback() was already invoked.
class ScopedTransaction {
 public:
  ScopedTransaction(CommandStack& stack, std::string label);
  ~ScopedTransaction();

  ScopedTransaction(const ScopedTransaction&) = delete;
  ScopedTransaction& operator=(const ScopedTransaction&) = delete;

  void Commit();
  void Rollback();
  bool active() const { return active_; }

 private:
  CommandStack& stack_;
  bool active_ = false;
};

}  // namespace canvas::core

#endif  // LOCALROUTE_CANVAS_CORE_COMMAND_ENGINE_H_
