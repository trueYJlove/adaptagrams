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

template <typename T>
class CopyableBox {
 public:
  CopyableBox() = default;
  explicit CopyableBox(std::unique_ptr<T> value) : ptr_(std::move(value)) {}
  CopyableBox(const CopyableBox& other)
      : ptr_(other.ptr_ ? std::make_unique<T>(*other.ptr_) : nullptr) {}
  CopyableBox(CopyableBox&&) noexcept = default;
  CopyableBox& operator=(const CopyableBox& other) {
    if (this == &other) return *this;
    if (other.ptr_) {
      if (ptr_) {
        *ptr_ = *other.ptr_;
      } else {
        ptr_ = std::make_unique<T>(*other.ptr_);
      }
    } else {
      ptr_.reset();
    }
    return *this;
  }
  CopyableBox& operator=(CopyableBox&&) noexcept = default;
  ~CopyableBox() = default;

  template <typename... Args>
  T& Emplace(Args&&... args) {
    ptr_ = std::make_unique<T>(std::forward<Args>(args)...);
    return *ptr_;
  }
  T& Ensure() {
    if (!ptr_) ptr_ = std::make_unique<T>();
    return *ptr_;
  }
  void Reset() { ptr_.reset(); }
  explicit operator bool() const { return ptr_ != nullptr; }
  T* get() { return ptr_.get(); }
  const T* get() const { return ptr_.get(); }
  T* operator->() { return ptr_.get(); }
  const T* operator->() const { return ptr_.get(); }
  T& operator*() { return *ptr_; }
  const T& operator*() const { return *ptr_; }

 private:
  std::unique_ptr<T> ptr_;
};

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
  struct BlockVisualDelta {
    canvas::core::CanvasBlockState before;
    canvas::core::CanvasBlockState after;
  };
  CopyableBox<BlockVisualDelta> block_visual_delta;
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
  struct TextEditPayload {
    TextTarget target = TextTarget::kNone;
    localroute::Id object_id = 0;
    std::string old_text;
    std::string new_text;
  };
  std::vector<std::pair<localroute::Id, localroute::Route>> before_routes;
  std::vector<std::pair<localroute::Id, localroute::Route>> after_routes;
  localroute::Id pin_block_id = 0;
  localroute::Rect old_rect{};
  localroute::Rect new_rect{};
  std::vector<localroute::Pin> old_pins;
  std::vector<localroute::Pin> new_pins;
  // Auto-arrange owns geometry, not the complete visual records. Replay
  // must preserve later edits to labels, simulation values and styles.
  struct LayoutPoseChange {
    localroute::Id id;
    bool before_flipped;
    bool after_flipped;
    int before_turns;
    int after_turns;
  };
  struct AutoArrangePayload {
    std::vector<std::pair<localroute::Id, std::vector<localroute::Pin>>>
        before_block_pins;
    std::vector<std::pair<localroute::Id, std::vector<localroute::Pin>>>
        after_block_pins;
    std::vector<LayoutPoseChange> layout_poses;
    std::vector<localroute::Id> layout_cleared_diagonals;
    std::unordered_map<localroute::Id,
                       std::pair<localroute::Rect, localroute::Rect>>
        layout_annotation_rects;
    bool routes_pruned = false;
  };
  using SignalFlagChanges = std::vector<SignalFlagChange>;
  using DiagramChanges = std::vector<DiagramChange>;
  using Detail = std::variant<std::monostate, AnnotationDelta, LabelEdit,
                              SignalFlagChanges, DiagramChanges,
                              TextEditPayload, CopyableBox<AutoArrangePayload>>;
  Detail detail;
  std::vector<canvas::core::CanvasAnnotation> before_annotations;
  std::vector<canvas::core::CanvasAnnotation> after_annotations;
  localroute::Id subsystem_page_id = 0;
  // The command, not the live document, owns removed subtrees until undo.
  std::shared_ptr<DetachedPages> detached_pages;
  std::vector<localroute::Id> grouped_pages;
  bool regrouping = false;
  bool mergeable_nudge = false;

  const AnnotationDelta* annotation_delta() const {
    return std::get_if<AnnotationDelta>(&detail);
  }
  AnnotationDelta* annotation_delta() {
    return std::get_if<AnnotationDelta>(&detail);
  }
  const LabelEdit* label_edit() const {
    return std::get_if<LabelEdit>(&detail);
  }
  LabelEdit* label_edit() { return std::get_if<LabelEdit>(&detail); }
  const SignalFlagChanges* signal_flag_changes() const {
    return std::get_if<SignalFlagChanges>(&detail);
  }
  SignalFlagChanges* signal_flag_changes() {
    return std::get_if<SignalFlagChanges>(&detail);
  }
  const DiagramChanges* diagram_changes() const {
    return std::get_if<DiagramChanges>(&detail);
  }
  DiagramChanges* diagram_changes() {
    return std::get_if<DiagramChanges>(&detail);
  }
  const TextEditPayload* text_edit() const {
    return std::get_if<TextEditPayload>(&detail);
  }
  TextEditPayload* text_edit() { return std::get_if<TextEditPayload>(&detail); }
  const AutoArrangePayload* auto_arrange() const {
    const auto* box = std::get_if<CopyableBox<AutoArrangePayload>>(&detail);
    return box ? box->get() : nullptr;
  }
  AutoArrangePayload* auto_arrange() {
    auto* box = std::get_if<CopyableBox<AutoArrangePayload>>(&detail);
    return box ? box->get() : nullptr;
  }

  static EditPayload MakeAnnotationDelta(AnnotationLinkDelta delta);
  static EditPayload MakeAnnotationDelta(AnnotationMoveDelta delta);
  static EditPayload MakeAnnotationDelta(AnnotationTextDelta delta);
  static EditPayload MakeLabelEdit(LabelEdit edit);
  static EditPayload MakeSignalFlags(SignalFlagChanges changes);
  static EditPayload MakeDiagramChanges(DiagramChanges changes);
  static EditPayload MakeTextEdit(TextTarget target, localroute::Id object_id,
                                  std::string old_text, std::string new_text);
  static EditPayload MakeAutoArrange();

 private:
  template <typename T>
  EditPayload(std::in_place_type_t<T> tag, T&& delta)
      : kind(Kind::kAnnotationDelta),
        detail(std::in_place_type<AnnotationDelta>, tag,
               std::forward<T>(delta)) {}
  EditPayload(Kind k, Detail d) : kind(k), detail(std::move(d)) {}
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
