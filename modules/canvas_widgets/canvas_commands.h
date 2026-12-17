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

#include "canvas/core/canvas_model.h"
#include "localroute/local_route_solver.h"

class CanvasWidget;
struct DetachedPages;

struct EditPayload {
  EditPayload();
  EditPayload(const EditPayload&);
  EditPayload(EditPayload&&);
  EditPayload& operator=(const EditPayload&);
  EditPayload& operator=(EditPayload&&);
  ~EditPayload();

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
    kAnnotationDelta,
    kCreateSubsystem,
    kAutoArrange,
  };

  struct AnnotationLinkDelta {
    localroute::Id source = 0;
    canvas::core::AnnotationConnector link;
  };
  struct AnnotationMoveDelta {
    localroute::Id source = 0;
    localroute::Rect before{};
    localroute::Rect after{};
  };
  struct AnnotationTextContent {
    std::string text;
    bool rich_text_html = false;
    bool tex_enabled = false;
    std::string link_url;

    bool ApplyChanges(canvas::core::CanvasAnnotation& note,
                      const AnnotationTextContent& from) const;
  };
  struct AnnotationTextDelta {
    localroute::Id id = 0;
    AnnotationTextContent before;
    AnnotationTextContent after;
  };
  using AnnotationDelta =
      std::variant<std::monostate, AnnotationLinkDelta, AnnotationMoveDelta,
                   AnnotationTextDelta>;
  AnnotationDelta annotation_delta;

  Kind kind = Kind::kMoveBlocks;
  std::vector<std::pair<localroute::Id, localroute::Rect>> before_rects;
  std::vector<std::pair<localroute::Id, localroute::Rect>> after_rects;
  std::vector<localroute::Block> blocks;
  std::vector<localroute::Conn> conns;
  std::vector<localroute::Conn> added_conns;
  std::vector<std::pair<localroute::Id, canvas::core::CanvasBlockState>>
      block_visuals;
  std::vector<std::pair<localroute::Id, canvas::core::CanvasBlockState>>
      after_block_visuals;
  std::vector<std::pair<localroute::Id, canvas::core::CanvasSignalState>>
      signal_visuals;
  std::vector<std::pair<localroute::Id, canvas::core::CanvasSignalState>>
      after_signal_visuals;
  std::vector<std::pair<localroute::Id, canvas::core::CanvasSignalState>>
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

    static SignalLabelPose Read(const canvas::core::CanvasSignalState& signal) {
      return {signal.label_t, signal.label_dx, signal.label_dy,
              signal.label_offset_custom};
    }

    void Apply(canvas::core::CanvasSignalState* signal) const {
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
  using BlockLabelChange = LabelChange<canvas::core::NamePlacement>;
  using SignalLabelChange = LabelChange<SignalLabelPose>;
  using ExtraLabelChange =
      LabelChange<decltype(canvas::core::CanvasSignalState::extra_labels)>;
  using LabelEdit = std::variant<std::monostate, BlockLabelChange,
                                 SignalLabelChange, ExtraLabelChange>;
  LabelEdit label_edit;
  bool has_block_visual = false;
  canvas::core::CanvasBlockState old_block_visual;
  canvas::core::CanvasBlockState new_block_visual;
  std::vector<canvas::core::CanvasDanglingSignal> dangling_signals;
  std::vector<canvas::core::CanvasDanglingSignal> removed_dangling_signals;
  struct SignalFlags {
    bool logged;
    bool test_point;
    canvas::core::BreakpointState breakpoint;
  };
  struct SignalFlagChange {
    localroute::Id id;
    SignalFlags before;
    SignalFlags after;
  };
  std::vector<SignalFlagChange> signal_flag_changes;
  struct DiagramFields {
    canvas::core::SignalType type = canvas::core::SignalType::kScalar;
    canvas::core::PhysicalDomain domain = canvas::core::PhysicalDomain::kNone;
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
  std::vector<canvas::core::CanvasAnnotation> before_annotations;
  std::vector<canvas::core::CanvasAnnotation> after_annotations;
  localroute::Id subsystem_page_id = 0;
  // The command, not the live document, owns removed subtrees until undo.
  std::shared_ptr<DetachedPages> detached_pages;
  std::vector<localroute::Id> grouped_pages;
  bool regrouping = false;
  bool mergeable_nudge = false;

  static EditPayload MakeAnnotationDelta(AnnotationLinkDelta delta);
  static EditPayload MakeAnnotationDelta(AnnotationMoveDelta delta);
  static EditPayload MakeAnnotationDelta(AnnotationTextDelta delta);
  static EditPayload MakeLabelEdit(LabelEdit edit);

 private:
  template <typename T>
  EditPayload(std::in_place_type_t<T> tag, T&& delta)
      : annotation_delta(tag, std::forward<T>(delta)),
        kind(Kind::kAnnotationDelta) {}
  explicit EditPayload(LabelEdit edit)
      : kind(Kind::kEditLabels), label_edit(std::move(edit)) {}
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
