#ifndef LOCALROUTE_QT_DEMO_CANVAS_WIDGET_H_
#define LOCALROUTE_QT_DEMO_CANVAS_WIDGET_H_

#include <QElapsedTimer>
#include <QLineF>
#include <QPointF>
#include <QRectF>
#include <QTimer>
#include <QWidget>
#include <array>
#include <cstddef>
#include <deque>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "library_widget.h"
#include "localroute/async_local_router.h"
#include "localroute/local_orthogonal_router.h"

class CanvasWidget : public QWidget {
  Q_OBJECT

 public:
  enum class RouteMode { kAsync, kSync };

  explicit CanvasWidget(QWidget* parent = nullptr);
  ~CanvasWidget() override;

  void LoadTopology(unsigned block_count);
  void LoadPresetParallelBundle();
  void LoadPresetCascade();
  void SetRouteMode(RouteMode mode);
  void SetEnableChannelNudging(bool enabled);
  void SetHighlightFallback(bool enabled);
  std::vector<localroute::Id> AutoRouteSelection();
  void RouteAll();
  void FitAll();
  void ResetLocalView();
  bool ExportViewportSvg(const QString& path) const;
  bool Undo();
  bool Redo();
  bool can_undo() const { return !undo_stack_.empty(); }
  bool can_redo() const { return !redo_stack_.empty(); }
  std::size_t undo_count() const { return undo_stack_.size(); }
  std::size_t redo_count() const { return redo_stack_.size(); }
  bool is_async_timer_active() const { return async_timer_.isActive(); }
  double zoom() const { return zoom_; }
  QPointF pan_offset() const { return pan_offset_; }

  localroute::Id AddBlockFromTemplate(const BlockTemplate& tmpl,
                                      QPointF world_center);
  localroute::Id SpawnBlockAtCenter(const BlockTemplate& tmpl);
  bool GetSelectedBlockPorts(localroute::Id* block_id, int* left, int* right,
                             int* top, int* bottom) const;
  void SetSelectedBlockPorts(int left, int right, int top, int bottom);
  void SetBlockPorts(localroute::Id block_id, int left, int right, int top,
                     int bottom);
  localroute::Id AddWire(localroute::Id src_block, localroute::Id src_pin,
                         localroute::Id dst_block, localroute::Id dst_pin);
  void DeleteSelection();
  void ClearBlockWires(localroute::Id block_id);

  unsigned block_count() const { return current_block_count_; }
  unsigned conn_count() const { return current_conn_count_; }
  RouteMode route_mode() const { return mode_; }
  bool enable_channel_nudging() const { return channel_nudging_; }
  bool highlight_fallback() const { return highlight_fallback_; }
  std::size_t selected_block_count() const { return selected_blocks_.size(); }
  bool has_selected_conn() const { return !highlighted_conns_.empty(); }
  std::size_t selected_conn_count() const { return highlighted_conns_.size(); }
  const localroute::LocalOrthogonalRouter& router_view() const {
    return ActiveView();
  }

  double last_route_ms() const { return route_time_ms_; }
  double RouteP99Ms() const;
  double last_paint_ms() const { return paint_time_ms_; }
  std::size_t last_visible_blocks() const { return visible_block_count_; }
  std::size_t last_visible_conns() const { return visible_conn_count_; }
  void StepSmokeDrag(const std::vector<localroute::Id>& ids, double dx,
                     double dy);
  bool StepSmokeSegmentDrag(localroute::Id conn_id, std::size_t seg_index,
                            double new_coord);
  std::vector<localroute::Id> StepSmokeAutoRoute(
      const std::vector<localroute::Id>& conn_ids);
  double StepSmokeUndo(bool* ok_out = nullptr);
  double StepSmokeRedo(bool* ok_out = nullptr);
  void StepSmokeSelectBlocks(const std::vector<localroute::Id>& ids);
  void StepSmokeMousePress(QPointF world_pos, Qt::MouseButton button,
                           Qt::KeyboardModifiers mods = Qt::NoModifier);
  void StepSmokeMouseMove(QPointF world_pos,
                          Qt::KeyboardModifiers mods = Qt::NoModifier);
  void StepSmokeMouseRelease(QPointF world_pos, Qt::MouseButton button,
                             Qt::KeyboardModifiers mods = Qt::NoModifier);
  void StepSmokeKeyPress(int key, Qt::KeyboardModifiers mods = Qt::NoModifier);
  void StepSmokeFocusOut();
  void StepSmokeContextMenu(QPointF world_pos);
  bool StepSmokeHitTestWire(QPointF world_pos,
                            localroute::Id* out_conn_id) const;
  localroute::Rect StepSmokeCachedRouteBounds(localroute::Id conn_id) const;

 signals:
  void StatusChanged();
  void SelectionChanged();

 protected:
  void paintEvent(QPaintEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void keyPressEvent(QKeyEvent* event) override;
  void keyReleaseEvent(QKeyEvent* event) override;
  void focusOutEvent(QFocusEvent* event) override;
  void resizeEvent(QResizeEvent* event) override;
  void dragEnterEvent(QDragEnterEvent* event) override;
  void dragMoveEvent(QDragMoveEvent* event) override;
  void dragLeaveEvent(QDragLeaveEvent* event) override;
  void dropEvent(QDropEvent* event) override;
  void contextMenuEvent(QContextMenuEvent* event) override;

 private slots:
  void OnAsyncTick();

 private:
  struct CachedRoute {
    localroute::Id id = 0;
    localroute::Id src = 0;
    localroute::Id sp = 0;
    localroute::Id dst = 0;
    localroute::Id dp = 0;
    localroute::Rect bounds{0, 0, 0, 0};
    localroute::Status status = localroute::Status::kPending;
  };

  struct VisHSeg {
    double x0 = 0.0;
    double x1 = 0.0;
    double y = 0.0;
    localroute::Id src = 0;
    localroute::Id sp = 0;
    int bucket = 0;
  };
  struct VisVSeg {
    double x = 0.0;
    double y0 = 0.0;
    double y1 = 0.0;
    localroute::Id src = 0;
    localroute::Id sp = 0;
    int bucket = 0;
  };
  struct GapFadeCap {
    double x = 0.0;
    double solid_y = 0.0;
    double fade_y = 0.0;
    int start_alpha = 255;
  };
  struct ArrowHead {
    double x = 0.0;
    double y = 0.0;
    double dx = 0.0;
    double dy = 0.0;
    int bucket = 0;
  };

  struct PinHit {
    bool valid = false;
    localroute::Id block_id = 0;
    localroute::Id pin_id = 0;
    localroute::Point world_pos{0.0, 0.0};
  };

  enum class DragKind {
    kNone,
    kPan,
    kMoveBlocks,
    kRubberBand,
    kWiring,
    kMoveSegment
  };

  struct SmartGuideLine {
    bool is_vertical = false;
    double coord = 0.0;
    double span0 = 0.0;
    double span1 = 0.0;
  };

  struct EditCommand {
    enum class Kind {
      kMoveBlocks,
      kAddItems,
      kDeleteItems,
      kUpdatePins,
      kModifyRoutes,
    };
    Kind kind = Kind::kMoveBlocks;
    std::vector<std::pair<localroute::Id, localroute::Rect>> before_rects;
    std::vector<std::pair<localroute::Id, localroute::Rect>> after_rects;
    std::vector<localroute::Block> blocks;
    std::vector<localroute::Conn> conns;
    std::vector<std::pair<localroute::Id, localroute::Route>> before_routes;
    std::vector<std::pair<localroute::Id, localroute::Route>> after_routes;
    localroute::Id pin_block_id = 0;
    localroute::Rect old_rect{};
    localroute::Rect new_rect{};
    std::vector<localroute::Pin> old_pins;
    std::vector<localroute::Pin> new_pins;
  };

  const localroute::LocalOrthogonalRouter& ActiveView() const;
  void ResetCanvasStateForLoad();
  void InstallInitialRouter(localroute::LocalOrthogonalRouter initial);
  bool SafePollAsync(std::size_t max_results,
                     std::vector<localroute::Id>* updated_ids,
                     std::size_t* polled_count = nullptr);
  void PushUndoCommand(EditCommand cmd);
  void FinishBlockDrag();
  void FinishSegmentDrag();
  void CommitActiveDrag();
  void CancelActiveDrag();
  void ApplyBlockMovesDelta(
      const std::vector<std::pair<localroute::Id, localroute::Rect>>& moves);
  void AddBlockIncremental(localroute::Block blk);
  void RemoveBlockIncremental(localroute::Id bid);
  void AddConnectorIncremental(localroute::Conn conn,
                               const localroute::Route* opt_route = nullptr);
  void RemoveConnectorIncremental(localroute::Id cid);
  void RefreshAfterIncrementalEdit();
  void RefreshWorldBounds();
  static void FillCachedRouteEntry(
      const localroute::Conn& c,
      const std::unordered_map<localroute::Id, localroute::Block>& blocks,
      const std::unordered_map<localroute::Id, localroute::Route>& routes,
      CachedRoute* entry);
  void EnsureAsyncTimerRunning();
  void RestoreRoutesBatch(
      const std::vector<std::pair<localroute::Id, localroute::Route>>& routes);
  void RebuildRouteCache();
  void AddPinConnectionRef(localroute::Id block_id, localroute::Id pin_id);
  void RemovePinConnectionRef(localroute::Id block_id, localroute::Id pin_id);
  void AddRouteCacheEntry(localroute::Id conn_id);
  void RemoveRouteCacheEntry(localroute::Id conn_id);
  void UpdateRouteCacheForIds(const std::vector<localroute::Id>& ids);
  void UpdateRouteBoundsFromBlock(localroute::Id block_id);
  void RecordRouteSample(double ms);
  void UpdateViewportPriority();
  localroute::Rect WorldViewportRect() const;
  QPointF ScreenToWorld(const QPointF& p) const;
  QPointF WorldToScreen(const QPointF& p) const;
  localroute::Id HitTestBlock(const QPointF& world_pos) const;
  PinHit HitTestPin(const QPointF& screen_pos, double max_px = 12.0) const;
  bool HitTestWire(const QPointF& screen_pos,
                   localroute::Id* out_conn_id) const;
  bool HitTestWireSegment(const QPointF& screen_pos,
                          localroute::Id* out_conn_id,
                          std::size_t* out_seg_index,
                          bool* out_is_vertical) const;
  void DrawHud(QPainter* painter);

  RouteMode mode_ = RouteMode::kSync;
  bool channel_nudging_ = true;
  bool highlight_fallback_ = false;
  unsigned current_block_count_ = 0;
  unsigned current_conn_count_ = 0;
  localroute::Id next_block_id_ = 1;
  localroute::Id next_conn_id_ = 1;
  localroute::Rect world_bounds_{-400, -300, 400, 300};

  std::unique_ptr<localroute::LocalOrthogonalRouter> sync_router_;
  std::unique_ptr<localroute::AsyncLocalRouter> async_router_;

  std::vector<CachedRoute> route_cache_;
  std::unordered_map<localroute::Id, std::size_t> route_cache_index_;
  std::unordered_map<localroute::Id, std::vector<localroute::Id>>
      connected_pins_by_block_;
  std::array<std::size_t, 4> status_counts_{};

  // Reusable per-frame render scratch buffers to avoid heap churn.
  std::vector<VisHSeg> vis_h_;
  std::vector<VisVSeg> vis_v_;
  std::array<std::vector<GapFadeCap>, 6> gap_fades_;
  std::vector<double> cross_ys_;
  std::array<std::array<std::vector<QLineF>, 3>, 4> gap_tiers_;
  std::vector<ArrowHead> arrows_;

  double zoom_ = 1.0;
  QPointF pan_offset_{40.0, 40.0};

  DragKind drag_kind_ = DragKind::kNone;
  Qt::MouseButton pan_button_ = Qt::NoButton;
  bool space_pressed_ = false;
  QPointF last_mouse_pos_;
  QPointF drag_start_world_;
  QPointF drag_current_world_;
  std::unordered_set<localroute::Id> selected_blocks_;
  std::unordered_map<localroute::Id, localroute::Rect> drag_initial_rects_;
  std::unordered_set<localroute::Id> highlighted_conns_;

  // Segment drag, Ctrl+Drag duplicate, & Smart Guides state
  localroute::Id drag_seg_conn_id_ = 0;
  std::size_t drag_seg_index_ = 0;
  bool drag_seg_is_vertical_ = false;
  std::vector<std::pair<localroute::Id, localroute::Route>>
      seg_drag_before_routes_;
  std::vector<SmartGuideLine> active_guides_;
  bool ctrl_dup_armed_ = false;
  localroute::Id ctrl_click_block_ = 0;
  QPointF ctrl_press_screen_;
  bool ctrl_click_was_selected_ = false;
  bool has_pending_dup_cmd_ = false;
  EditCommand pending_dup_cmd_;
  std::unordered_set<localroute::Id> dup_prev_selected_blocks_;
  std::deque<EditCommand> undo_stack_;
  std::deque<EditCommand> redo_stack_;

  // Interactive wiring & library drop ghost state
  PinHit hover_pin_;
  PinHit wire_src_;
  bool has_drop_ghost_ = false;
  BlockTemplate drop_ghost_tmpl_;
  QPointF drop_ghost_world_;

  QTimer async_timer_;
  QElapsedTimer fps_clock_;
  std::deque<qint64> frame_timestamps_ms_;
  std::deque<double> route_samples_ms_;
  double route_time_ms_ = 0.0;
  double paint_time_ms_ = 0.0;
  double current_fps_ = 0.0;
  std::size_t visible_block_count_ = 0;
  std::size_t visible_conn_count_ = 0;
};

#endif  // LOCALROUTE_QT_DEMO_CANVAS_WIDGET_H_
