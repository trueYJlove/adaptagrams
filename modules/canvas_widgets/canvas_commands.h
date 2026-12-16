// Undo/redo command and edit payload declarations for CanvasWidget.
// Defines EditPayload, TextTarget, and CanvasEditCommand.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_CANVAS_COMMANDS_H_
#define LOCALROUTE_CANVAS_WIDGETS_CANVAS_COMMANDS_H_

#include <QPointer>
#include <QString>
#include <QUndoCommand>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <variant>
#include <vector>

#include "canvas_model.h"
#include "localroute/local_route_solver.h"

class CanvasWidget;
struct DetachedPages;

// A link edit owns just one connector on the current page. In particular,
// replay must not restore the source note's position, text or other links.
class AnnotationLinkCommand final : public QUndoCommand {
 public:
  AnnotationLinkCommand(CanvasWidget* canvas, localroute::Id source,
                        canvas::core::AnnotationConnector link);
  void undo() override;
  void redo() override;

 private:
  void Apply(bool add);
  QPointer<CanvasWidget> canvas_;
  localroute::Id source_;
  canvas::core::AnnotationConnector link_;
};

// Single-note moves own exactly two rectangles. Group edits keep their
// existing atomic snapshots and are never replayed through this command.
class AnnotationMoveCommand final : public QUndoCommand {
 public:
  AnnotationMoveCommand(CanvasWidget* canvas, localroute::Id source,
                        localroute::Rect before, localroute::Rect after);
  void undo() override;
  void redo() override;

 private:
  void Apply(localroute::Rect rect);
  QPointer<CanvasWidget> canvas_;
  localroute::Id source_;
  localroute::Rect before_;
  localroute::Rect after_;
};

// One inline edit, never a snapshot of all annotations on the page.
// Single-line titles have no formatting toolbar; replay only changed fields.
class AnnotationTextCommand final : public QUndoCommand {
 public:
  struct Content {
    std::string text;
    bool rich_text_html;
    bool tex_enabled;
    std::string link_url;

    bool ApplyChanges(CanvasAnnotation& note, const Content& from) const;
  };

  AnnotationTextCommand(CanvasWidget* canvas, localroute::Id id, Content before,
                        Content after);
  void undo() override;
  void redo() override;

 private:
  void Apply(const Content& from, const Content& to);
  QPointer<CanvasWidget> canvas_;
  localroute::Id id_;
  Content before_;
  Content after_;
  bool skip_first_redo_ = true;
};

struct EditPayload {
  enum class TextTarget {
    kNone,
    kBlockName,
    kBlockParameter,
    kSignalName,
    kAnnotationText
  };
  enum class Kind {
    kMoveBlocks,
    kAddItems,
    kDeleteItems,
    kUpdatePins,
    kModifyRoutes,
    kEditSignalFlags,
    kEditLabels,
    kEditText,
    kUpdateDiagram,
    kFormatBlocks,
    kEditInspector,
    kHealSignal,
    kModifyAnnotations,
    kCreateSubsystem,
    kAutoArrange,
  };

  Kind kind = Kind::kMoveBlocks;
  std::vector<std::pair<localroute::Id, localroute::Rect>> before_rects;
  std::vector<std::pair<localroute::Id, localroute::Rect>> after_rects;
  std::vector<localroute::Block> blocks;
  std::vector<localroute::Conn> conns;
  std::vector<localroute::Conn> added_conns;
  std::vector<std::pair<localroute::Id, CanvasBlockState>> block_visuals;
  std::vector<std::pair<localroute::Id, CanvasBlockState>> after_block_visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>> signal_visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>>
      after_signal_visuals;
  std::vector<std::pair<localroute::Id, CanvasSignalState>>
      added_signal_visuals;
  // Label gestures share neither full model records nor route snapshots.
  template <class Value>
  struct LabelChange {
    localroute::Id id;
    Value before;
    Value after;
  };
  struct SignalLabelPose {
    double t = 0.0;
    double dx = 0.0;
    double dy = 0.0;
    bool custom_offset = false;

    static SignalLabelPose Read(const CanvasSignalState& signal) {
      return {signal.label_t, signal.label_dx, signal.label_dy,
              signal.label_offset_custom};
    }

    void Apply(CanvasSignalState* signal) const {
      signal->label_t = t;
      signal->label_dx = dx;
      signal->label_dy = dy;
      signal->label_offset_custom = custom_offset;
    }

    bool operator==(const SignalLabelPose& other) const {
      return t == other.t && dx == other.dx && dy == other.dy &&
             custom_offset == other.custom_offset;
    }
  };
  using BlockLabelChange = LabelChange<NamePlacement>;
  using SignalLabelChange = LabelChange<SignalLabelPose>;
  using ExtraLabelChange =
      LabelChange<decltype(CanvasSignalState::extra_labels)>;
  using LabelEdit = std::variant<std::monostate, BlockLabelChange,
                                 SignalLabelChange, ExtraLabelChange>;
  LabelEdit label_edit;
  bool has_block_visual = false;
  CanvasBlockState old_block_visual;
  CanvasBlockState new_block_visual;
  std::vector<CanvasDanglingSignal> dangling_signals;
  std::vector<CanvasDanglingSignal> removed_dangling_signals;
  struct SignalFlags {
    bool logged;
    bool test_point;
    BreakpointState breakpoint;
  };
  struct SignalFlagChange {
    localroute::Id id;
    SignalFlags before;
    SignalFlags after;
  };
  std::vector<SignalFlagChange> signal_flag_changes;
  struct DiagramFields {
    SignalType type = SignalType::kScalar;
    PhysicalDomain domain = PhysicalDomain::kNone;
    int width = 1;
  };
  struct DiagramChange {
    localroute::Id id;
    DiagramFields before;
    DiagramFields after;
  };
  std::vector<DiagramChange> diagram_changes;
  TextTarget text_target = TextTarget::kNone;
  localroute::Id text_object_id = 0;
  std::string old_text;
  std::string new_text;
  std::vector<std::pair<localroute::Id, localroute::Route>> before_routes;
  std::vector<std::pair<localroute::Id, localroute::Route>> after_routes;
  localroute::Id pin_block_id = 0;
  localroute::Rect old_rect{};
  localroute::Rect new_rect{};
  std::vector<localroute::Pin> old_pins;
  std::vector<localroute::Pin> new_pins;
  std::vector<std::pair<localroute::Id, std::vector<localroute::Pin>>>
      before_block_pins;
  std::vector<std::pair<localroute::Id, std::vector<localroute::Pin>>>
      after_block_pins;
  // Auto-arrange owns geometry, not the complete visual records. Replay
  // must preserve later edits to labels, simulation values and styles.
  struct LayoutPoseChange {
    localroute::Id id;
    bool before_flipped;
    bool after_flipped;
    int before_turns;
    int after_turns;
  };
  std::vector<LayoutPoseChange> layout_poses;
  std::vector<localroute::Id> layout_cleared_diagonals;
  std::unordered_map<localroute::Id,
                     std::pair<localroute::Rect, localroute::Rect>>
      layout_annotation_rects;
  bool routes_pruned = false;
  std::vector<CanvasAnnotation> before_annotations;
  std::vector<CanvasAnnotation> after_annotations;
  localroute::Id subsystem_page_id = 0;
  // The command, not the live document, owns removed subtrees until undo.
  std::shared_ptr<DetachedPages> detached_pages;
  std::vector<localroute::Id> grouped_pages;
  bool regrouping = false;
  bool mergeable_nudge = false;
};

class CanvasEditCommand final : public QUndoCommand {
 public:
  CanvasEditCommand(CanvasWidget* canvas, EditPayload payload,
                    const QString& text = QString(),
                    bool already_applied = true);
  ~CanvasEditCommand() override;

  const EditPayload& payload() const { return payload_; }
  void PruneRoutes();

  int id() const override;
  bool mergeWith(const QUndoCommand* other) override;
  void undo() override;
  void redo() override;

 private:
  QPointer<CanvasWidget> canvas_;
  EditPayload payload_;
  bool skip_first_redo_ = true;
};

#endif  // LOCALROUTE_CANVAS_WIDGETS_CANVAS_COMMANDS_H_
