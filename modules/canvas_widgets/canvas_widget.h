// Primary desktop interactive canvas widget declaration (L3 canvas_widgets).
// Owns model state, async router bridge, DragKind state machine, and overlays.
// See docs/guide/14_canvas_widgets_and_app.md

#ifndef LOCALROUTE_CANVAS_WIDGETS_CANVAS_WIDGET_H_
#define LOCALROUTE_CANVAS_WIDGETS_CANVAS_WIDGET_H_

#include <QElapsedTimer>
#include <QImage>
#include <QLineF>
#include <QPixmap>
#include <QPointF>
#include <QPointer>
#include <QRectF>
#include <QString>
#include <QTimer>
#include <QUndoStack>
#include <QWidget>
#include <QWindow>
#include <array>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <variant>
#include <vector>

#include "canvas/core/canvas_model.h"
#include "canvas/core/config_service.h"
#include "canvas/core/interaction_config.h"
#include "canvas/core/model_serializer.h"
#include "canvas/core/shortcut_registry.h"
#include "canvas/core/spatial_scene_index.h"
#include "canvas/core/symbol_evaluator.h"
#include "canvas/core/theme_config.h"
#include "canvas/render/render_pass.h"
#include "canvas/render/viewport_camera.h"
#include "canvas_commands.h"
#include "canvas_geometry.h"
#include "canvas_overlays.h"
#include "canvas_widget_types.h"
#include "library_widget.h"
#include "localroute/async_local_router.h"
#include "localroute/local_orthogonal_router.h"
#include "localroute/spatial_grid_index.h"
#include "model_browser_widget.h"

class QFrame;
class QLabel;
class QLineEdit;
class QMouseEvent;
class QPlainTextEdit;
struct Layer2RenderState;
namespace canvas::render {
struct HighlightedBranchPlan;
}  // namespace canvas::render

struct CanvasTestPeer;

class CanvasWidget : public QWidget {
  Q_OBJECT
  friend struct CanvasTestPeer;

 public:
  friend class CanvasEditCommand;

  enum class RouteMode { kAsync, kSync };
  enum class ReferenceSelectionKind { kNone, kBlock, kConn };

  explicit CanvasWidget(QWidget* parent = nullptr);
  ~CanvasWidget() override;

  // Topology & presets
  void LoadTopology(unsigned block_count);
  void LoadPresetParallelBundle();
  void LoadPresetCascade();
  void LoadPresetModelingShowcase();
  void LoadPresetBoostConverter();
  void LoadPresetBoostClosedLoop();
  void LoadPresetThreePhaseAndIsolation();
  void LoadPresetIeee9BusWithFault();
  void LoadPresetSubstation32Bay();
  void LoadPresetDoubleBusbarWithCoupler();
  void LoadPresetPowerGridHybridControl();
  void LoadPresetProvincialGrid3000();
  void LoadPresetRealProvincialGrid1338();

  // Settings & debug visual-state toggles (no solver fabrication)
  void SetRouteMode(RouteMode mode);
  void SetEnableChannelNudging(bool enabled);
  void SetHighlightFallback(bool enabled);
  void SetCompilationVisualPreviewEnabled(bool enabled);
  bool compilation_visual_preview_enabled() const {
    return compilation_visual_preview_enabled_;
  }
  void SetSimulationVisualPreviewEnabled(bool enabled);
  bool simulation_visual_preview_enabled() const {
    return simulation_visual_preview_enabled_;
  }
  void SetWideLinesPreviewEnabled(bool enabled);
  bool wide_lines_preview_enabled() const {
    return wide_lines_preview_enabled_;
  }
  void SetSampleTimeTextPreviewEnabled(bool enabled);
  bool sample_time_text_preview_enabled() const {
    return sample_time_text_preview_enabled_;
  }
  void SetLogAndTestpointOverlayEnabled(bool enabled);
  bool log_testpoint_overlay_enabled() const {
    return log_testpoint_overlay_enabled_;
  }
  void SetEditTimeDiagnosticsEnabled(bool enabled);
  bool edit_time_diagnostics_enabled() const {
    return edit_time_diagnostics_enabled_;
  }
  void SetPhysicalDomainsColorEnabled(bool enabled);
  bool physical_domains_color_enabled() const {
    return physical_domains_color_enabled_;
  }
  void SetShowSignalDimensions(bool enabled);
  bool show_signal_dimensions() const {
    return canvas_model_.show_signal_dimensions();
  }
  void SetHideAutomaticBlockNames(bool enabled);
  bool hide_automatic_block_names() const {
    return canvas_model_.hide_automatic_block_names();
  }
  void SetBlockNameVisibilityMode(localroute::Id block_id, int mode);
  void SetCanvasLocked(bool locked);
  bool is_canvas_locked() const { return canvas_locked_; }
  bool AreResizeHandlesVisibleForBlock(localroute::Id block_id) const {
    return ActiveResizeHandleBlock() == block_id;
  }
  localroute::Id active_resize_handle_block() const {
    return ActiveResizeHandleBlock();
  }
  void SetHudVisible(bool visible);
  bool hud_visible() const { return hud_visible_; }
  QRectF hud_rect() const { return HudRect(); }
  QRectF hud_header_rect() const { return HudHeaderRect(HudRect()); }
  QRectF hud_close_rect() const { return HudCloseRect(HudRect()); }
  void SetScrollWheelControlsZoom(bool enabled);
  bool scroll_wheel_controls_zoom() const {
    return interaction_config_.scroll_wheel_controls_zoom;
  }
  void SetMarqueeSelectionPolicy(canvas::core::MarqueeSelectionPolicy policy);
  canvas::core::MarqueeSelectionPolicy marquee_selection_policy() const {
    return interaction_config_.block_selection;
  }
  void SetCrossStyle(canvas::core::CrossStyle style);
  canvas::core::CrossStyle cross_style() const {
    return interaction_config_.cross_style;
  }
  void BindConfigService(canvas::core::ConfigService* service);
  void ApplyThemeConfig(const canvas::core::ThemeConfig& cfg);
  void ApplyInteractionConfig(const canvas::core::InteractionConfig& cfg);
  const canvas::core::ThemeConfig& theme_config() const {
    return theme_config_;
  }
  const canvas::core::InteractionConfig& interaction_config() const {
    return interaction_config_;
  }
  void SetModernThemeEnabled(bool enabled);
  bool modern_theme_enabled() const { return modern_theme_enabled_; }
  void InvalidateOffscreenCaches();
  std::uint64_t content_preview_version() const {
    return content_preview_version_;
  }
  localroute::Id hover_name_revealed_block_id() const {
    return hover_name_revealed_block_id_;
  }

  // Actions
  std::vector<localroute::Id> AutoRouteSelection();
  void RouteAll();
  void ArrangeSystemAutomatically();
  void UpdateDiagram();
  void FitAll();
  void FitSelection();
  void ZoomToBlock(localroute::Id block_id);
  void ResetLocalView();
  void SetZoom100Percent();
  bool ExportViewportSvg(const QString& path) const;
  bool Undo();
  bool Redo();
  bool can_undo() const { return undo_stack_ && undo_stack_->canUndo(); }
  bool can_redo() const { return undo_stack_ && undo_stack_->canRedo(); }
  std::size_t undo_count() const {
    return undo_stack_ ? static_cast<std::size_t>(undo_stack_->index()) : 0;
  }
  std::size_t redo_count() const {
    return undo_stack_ ? static_cast<std::size_t>(undo_stack_->count() -
                                                  undo_stack_->index())
                       : 0;
  }

  // Hierarchy navigation
  bool EnterSubsystem(localroute::Id block_id, bool bypass_mask = false);
  bool LookUnderMask(localroute::Id block_id);
  bool NavigateToParent();
  bool NavigateToPageIndex(int stack_depth);
  bool NavigateHistoryBack();
  bool NavigateHistoryForward();
  std::vector<std::pair<localroute::Id, QString>> BreadcrumbSegments() const;
  QString hierarchy_breadcrumb() const;
  std::vector<HierarchyTreeNode> BuildHierarchyTreeNodes() const;
  bool NavigateToHierarchyTarget(localroute::Id block_id,
                                 localroute::Id parent_page_id);
  localroute::Id current_page_id() const { return current_page_id_; }
  bool SaveProjectFile(const QString& path, std::string* error = nullptr,
                       canvas::core::ProjectSaveFailure* failure = nullptr);
  bool LoadProjectFile(const QString& path, std::string* error = nullptr);
  bool is_project_dirty() const;
  const QString& project_path() const { return project_path_; }
  void FinishPendingEdits();
  bool CopySubsystemTo(localroute::Id id, CanvasWidget* target,
                       QString* name) const;
  std::unique_ptr<localroute::LocalOrthogonalRouter> CloneSubsystemPage(
      localroute::Id block_id, canvas::core::CanvasModel* out_model,
      QString* out_name) const;
  bool InstallExternalPage(localroute::LocalOrthogonalRouter router,
                           canvas::core::CanvasModel model,
                           const QString& page_name);

  // State accessors
  bool is_async_timer_active() const { return async_timer_.isActive(); }
  double zoom() const { return zoom_; }
  QPointF pan_offset() const { return pan_offset_; }
  bool minimap_visible() const { return minimap_visible_; }
  canvas::core::MinimapMode minimap_mode() const {
    return interaction_config_.minimap_mode;
  }
  void SetMinimapMode(canvas::core::MinimapMode mode);
  void CycleMinimapMode();
  bool ShouldShowMinimap() const;
  QRectF minimap_rect() const { return MinimapRect(); }
  QRectF minimap_close_rect() const { return MinimapCloseRect(MinimapRect()); }
  QRect editor_palette_geometry() const {
    return editor_palette_ ? editor_palette_->geometry() : QRect();
  }
  std::size_t minimap_cache_rebuild_count() const {
    return minimap_cache_rebuild_count_;
  }
  bool has_inline_editor() const {
    return inline_line_edit_ != nullptr || inline_text_edit_ != nullptr ||
           (quick_insert_popup_ && quick_insert_popup_->isVisible()) ||
           (bus_element_picker_ && bus_element_picker_->isVisible());
  }
  bool selection_mode() const { return selection_mode_; }
  bool format_painter_active() const { return format_painter_active_; }
  bool trace_mode_active() const { return trace_state_.active; }
  HintsMode current_hints_mode() const {
    return hints_panel_ ? hints_panel_->mode() : HintsMode::kMovement;
  }
  bool hints_panel_collapsed() const {
    return hints_panel_ && hints_panel_->is_collapsed();
  }
  ReferenceSelectionKind reference_kind() const { return reference_kind_; }
  localroute::Id reference_block_id() const { return reference_block_id_; }
  localroute::Id reference_conn_id() const { return reference_conn_id_; }
  static QFont BlockNameFontForZoom(double zoom,
                                    const QString& family = QString());
  const canvas::core::CanvasModel& canvas_model() const {
    return canvas_model_;
  }
  canvas::core::CanvasModel& mutable_canvas_model() { return canvas_model_; }

  // Block & wire mutations
  localroute::Id AddBlockFromTemplate(const BlockTemplate& tmpl,
                                      QPointF world_center);
  localroute::Id SpawnBlockAtCenter(const BlockTemplate& tmpl);
  bool GetSelectedBlockPorts(localroute::Id* block_id, int* left, int* right,
                             int* top, int* bottom) const;
  void SetSelectedBlockPorts(int left, int right, int top, int bottom);
  void SetBlockPorts(localroute::Id block_id, int left, int right, int top,
                     int bottom);
  void ResetBlockPorts(localroute::Id block_id);
  localroute::Id AddWire(
      localroute::Id src_block, localroute::Id src_pin,
      localroute::Id dst_block, localroute::Id dst_pin,
      const canvas::core::CanvasSignalState* initial_signal = nullptr);
  void DeleteSelection();
  void ClearBlockWires(localroute::Id block_id);
  void CopySelection();
  void CutSelection();
  void PasteSelection();
  void SelectAll();
  void ClearSelection();
  void AlignSelection(int alignment);
  void DistributeSelection(bool horizontal);
  void MatchSizeSelection(bool match_width, bool match_height);
  void ToggleCommentOutSelection();
  void ToggleCommentThroughSelection();
  void CreateSubsystemFromSelection();
  void CreateAreaFromSelection();
  void FitSelectedBlocksToContent();
  void SetSymbolEvaluator(std::shared_ptr<canvas::core::ISymbolEvaluator> eval);
  void SetWorkspaceVariable(const std::string& name, double value);
  void OpenBusElementPicker(localroute::Id block_id, const QPoint& screen_pos);
  void AddBusSelectorOutputPin(localroute::Id block_id,
                               const QString& signal_name);
  localroute::Id CreatePairedFromForGoto(localroute::Id source_block_id,
                                         QPointF world_center);
  void AddAnnotationConnector(localroute::Id ann_id,
                              localroute::Id target_block_id,
                              localroute::Id target_area_id);
  void BeginSubsystemPortLabelEdit(localroute::Id block_id, int pin_index);
  QPixmap CaptureViewportThumbnail(QSize size = QSize(140, 90));
  void RefreshViewmarksValidity();
  void AddCurrentViewmark(bool is_model, const QString& name);
  bool JumpToViewmarkById(const QString& id, bool is_model);
  const std::vector<canvas::core::Viewmark>& model_viewmarks() const {
    return viewmarks_;
  }
  ViewmarksGalleryWidget* OpenViewmarksGallery();
  void RequestPortValueRefresh();
  void SetSignalPortValue(localroute::Id conn_id,
                          canvas::core::PortValueState state,
                          const std::string& value_text);
  int port_value_refresh_count() const { return port_value_refresh_count_; }
  void SetSampleTimePreset(const std::string& preset_name);
  void SetSampleTimeFilter(
      const std::unordered_set<std::string>& enabled_rates);
  const std::unordered_set<std::string>& sample_time_filter() const {
    return sample_time_filter_;
  }
  bool FocusBlocksBySampleTime(const QString& rate_code);
  TimingLegendDialog* OpenTimingLegendDialog();
  const QString& last_clicked_annotation_link() const {
    return last_clicked_annotation_link_;
  }
  const std::unordered_set<localroute::Id>& selected_areas() const {
    return selected_area_ids_;
  }
  const std::unordered_set<localroute::Id>& selected_annotations() const {
    return selected_annotations_;
  }
  std::size_t selected_annotation_count() const {
    return selected_annotations_.size();
  }
  const std::unordered_set<localroute::Id>& highlighted_conns() const {
    return highlighted_conns_;
  }
  bool HealSignalPair(localroute::Id healing_id);

  // Command application hook (called by CanvasEditCommand)
  void ApplyEditPayload(EditPayload& payload, bool is_redo);

  unsigned block_count() const { return current_block_count_; }
  unsigned conn_count() const { return current_conn_count_; }
  RouteMode route_mode() const { return mode_; }
  bool enable_channel_nudging() const { return channel_nudging_; }
  bool highlight_fallback() const { return highlight_fallback_; }
  std::size_t selected_block_count() const { return selected_blocks_.size(); }
  const std::unordered_set<localroute::Id>& selected_blocks() const {
    return selected_blocks_;
  }
  bool has_selected_conn() const { return !highlighted_conns_.empty(); }
  std::size_t selected_conn_count() const { return highlighted_conns_.size(); }
  std::size_t selected_dangling_count() const {
    return selected_dangling_ids_.size();
  }
  bool GetSingleSelectedBlockId(localroute::Id* out_id) const;
  bool GetSingleSelectedConnId(localroute::Id* out_id) const;
  void UpdateBlockVisualFromInspector(
      localroute::Id block_id, const canvas::core::CanvasBlockState& updated);
  void UpdateSignalVisualFromInspector(
      localroute::Id conn_id, const canvas::core::CanvasSignalState& updated);
  std::shared_ptr<canvas::core::ISymbolEvaluator> symbol_evaluator() const {
    return symbol_evaluator_;
  }
  const std::string& current_page_name() const { return current_page_name_; }
  const localroute::LocalOrthogonalRouter& router_view() const {
    return ActiveView();
  }

  double last_route_ms() const { return route_time_ms_; }
  double RouteP99Ms() const;
  double last_paint_ms() const { return paint_time_ms_; }
  std::size_t last_visible_blocks() const { return visible_block_count_; }
  std::size_t last_visible_conns() const { return visible_conn_count_; }

  int context_menu_trigger_count() const { return context_menu_trigger_count_; }
  QuickInsertPopup* quick_insert_popup() const { return quick_insert_popup_; }
  FloatingActionBarWidget* action_bar() const { return action_bar_; }
  HintsPanelWidget* hints_panel() const { return hints_panel_; }
  EditorPaletteWidget* editor_palette() const { return editor_palette_; }
  QPushButton* perspectives_pill() const { return perspectives_pill_; }
  void SetFitAnimationMs(int ms);
  int fit_animation_ms() const { return interaction_config_.fit_animation_ms; }
  PortValuePopover* port_value_popover() const { return port_value_popover_; }
  BusElementPickerPopup* bus_element_picker() const {
    return bus_element_picker_;
  }
  QLineEdit* inline_line_edit() const { return inline_line_edit_; }
  QLabel* inline_eval_preview() const { return inline_eval_preview_; }

 signals:
  void StatusChanged();
  void StatusMessageRequested(const QString& message);
  void SelectionChanged();
  void HierarchyChanged();
  void BreadcrumbChanged(const QString& breadcrumb);
  void OpenSubsystemInNewTabRequested(localroute::Id block_id);
  void OpenSubsystemInNewWindowRequested(localroute::Id block_id);
  void ToggleExplorerBarRequested();
  void ToggleModelBrowserRequested();
  void AnnotationLinkClicked(const QString& url);
  void AboutToSavePage();

 protected:
  virtual std::unique_ptr<QSettings> OpenViewmarkSettings() const;
  bool event(QEvent* event) override;
  void paintEvent(QPaintEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void mouseDoubleClickEvent(QMouseEvent* event) override;
  void keyPressEvent(QKeyEvent* event) override;
  void keyReleaseEvent(QKeyEvent* event) override;
  void focusOutEvent(QFocusEvent* event) override;
  void leaveEvent(QEvent* event) override;
  void resizeEvent(QResizeEvent* event) override;
  void showEvent(QShowEvent* event) override;
  void moveEvent(QMoveEvent* event) override;
  void dragEnterEvent(QDragEnterEvent* event) override;
  void dragMoveEvent(QDragMoveEvent* event) override;
  void dragLeaveEvent(QDragLeaveEvent* event) override;
  void dropEvent(QDropEvent* event) override;
  void contextMenuEvent(QContextMenuEvent* event) override;
  bool eventFilter(QObject* watched, QEvent* event) override;

 private slots:
  void OnAsyncTick();
  void OnEdgeScrollTick();

 private:
  using CachedRoute = canvas_widget_detail::CachedRoute;
  using PageSnapshot = CanvasPageSnapshot;
  using NavHistoryEntry = canvas_widget_detail::NavHistoryEntry;
  using VisHSeg = canvas_widget_detail::VisHSeg;
  using VisVSeg = canvas_widget_detail::VisVSeg;
  using GapFadeCap = canvas_widget_detail::GapFadeCap;
  using ArrowHead = canvas_widget_detail::ArrowHead;
  using PinHit = canvas_widget_detail::PinHit;
  using BadgeHitRect = canvas_widget_detail::BadgeHitRect;
  using DragKind = canvas_widget_detail::DragKind;
  using SmartGuideLine = canvas_widget_detail::SmartGuideLine;
  using SplitTargetPreview = canvas_widget_detail::SplitTargetPreview;
  using PreconnectPreview = canvas_widget_detail::PreconnectPreview;
  using BranchTargetHit = canvas_widget_detail::BranchTargetHit;
  using BusbarAttachTarget = canvas_widget_detail::BusbarAttachTarget;
  using ContentPreviewEntry = canvas_widget_detail::ContentPreviewEntry;

  void HandleMousePressPrimaryCanvas(QMouseEvent* event);

  // Core lifecycle, cache, preset & mode helpers
  // (canvas_widget.cc, canvas_cache_ops.cc, canvas_presets.cc,
  //  canvas_editing.cc, canvas_config_and_modes.cc)
  const localroute::LocalOrthogonalRouter& ActiveView() const;
  void ResetCanvasStateForLoad();
  void MarkProjectModified();
  void ApplyLayoutVisuals(const EditPayload& cmd, bool is_redo);
  bool ApplySimulationPreviewDefaults();
  void ClearUndoPreservingChanges();
  bool BuildPagePath(localroute::Id page,
                     std::vector<localroute::Id>* path) const;
  bool NavigateHistoryTo(int index);
  struct ClipboardPage {
    canvas::core::SerializedPage data;
    localroute::Config config;
    int mode;
  };
  struct BlockCopies {
    std::unordered_map<localroute::Id, localroute::Id> ids;
    std::unordered_map<localroute::Id, std::unique_ptr<PageSnapshot>> pages;
  };
  static canvas::core::SerializedPage PageData(localroute::Id id,
                                               const PageSnapshot& snapshot);
  struct BlockPlacement {
    std::string default_name;
    const canvas::core::BlockDescriptor* descriptor;
    canvas::core::BlockKind kind;
    localroute::Rect rect;
  };
  BlockPlacement PrepareBlockPlacement(const BlockTemplate& tmpl,
                                       QPointF world_center) const;
  localroute::Id AddPreparedBlock(const BlockTemplate& tmpl,
                                  const BlockPlacement& placement);
  bool CaptureSelection(bool cutting);
  bool CaptureSubtrees(const std::vector<localroute::Id>& roots,
                       std::vector<ClipboardPage>* pages);
  bool CheckIdCapacity(localroute::Id next, std::uint64_t count = 1);
  bool CheckCopyCapacity(std::size_t blocks, std::size_t connections,
                         const std::vector<ClipboardPage>& pages,
                         std::uint64_t annotations = 0);
  bool PrepareBlockCopies(const std::vector<localroute::Id>& roots,
                          BlockCopies* copies,
                          const std::vector<ClipboardPage>* clipboard = nullptr,
                          std::uint64_t annotations = 0);
  bool BeginAreaCopy(BlockCopies* copies);
  void InstallCopiedPages(BlockCopies* copies);
  void DetachPages(EditPayload& cmd);
  void RestorePages(EditPayload& cmd);
  void ReparentPages(const std::vector<localroute::Id>& ids,
                     localroute::Id parent);
  void PruneNavigationHistory();
  std::vector<canvas::core::Viewmark> PersonalViewmarks() const;
  void StorePersonalViewmarks(const std::vector<canvas::core::Viewmark>& marks);
  void UpdateViewmark(canvas::core::Viewmark* mark);
  enum class ViewmarkAction { kRename, kRefresh, kDelete };
  void EditViewmark(const QString& id, bool is_model, ViewmarkAction action,
                    const QString& new_name = QString());
  void ClearTransientInteractionState();
  QUndoStack* EnsurePageUndoStack(localroute::Id page_id);
  void DeleteSelectionInternal(bool generate_dangling_and_healing,
                               bool prune_busbar_pins = true);
  void InstallInitialRouter(localroute::LocalOrthogonalRouter initial,
                            bool preserve_existing_routes = false);
  bool SafePollAsync(std::size_t max_results,
                     std::vector<localroute::Id>* updated_ids,
                     std::size_t* polled_count = nullptr);
  void PushEditPayload(EditPayload payload, const QString& text = QString(),
                       bool already_applied = true);
  void EditSelectedSignalFlags(
      const QString& text,
      const std::function<void(EditPayload::SignalFlags&)>& edit);
  void UnregisterLargeAutoArrangeCommand(CanvasEditCommand* cmd);
  void EnsureAsyncTimerRunning();
  void SyncObservedWindowAndDpr();
  void RestoreRoutesBatch(
      const std::vector<std::pair<localroute::Id, localroute::Route>>& routes);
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
  void RebuildRouteCache();
  void AddPinConnectionRef(localroute::Id block_id, localroute::Id pin_id);
  void RemovePinConnectionRef(localroute::Id block_id, localroute::Id pin_id);
  void AddRouteCacheEntry(localroute::Id conn_id);
  void RemoveRouteCacheEntry(localroute::Id conn_id);
  void UpdateRouteCacheForIds(const std::vector<localroute::Id>& ids);
  void InvalidateConnectionNetCache();
  const std::unordered_map<localroute::Id, std::uint64_t>&
  CachedConnectionNetIds() const;
  void UpdateRouteBoundsFromBlock(localroute::Id block_id);
  void RecordRouteSample(double ms);
  void UpdateViewportPriority();

  // Navigation, minimap cache & keyboard focus
  // (canvas_navigation.cc, canvas_render_overlays.cc,
  //  canvas_selection_nav.cc)
  void AnimateCameraTo(double target_zoom, const QPointF& target_pan);
  void CancelCameraAnimation();
  void StepCameraAnimation();
  void ApplyPendingInitialCenter(bool clear_flag);
  localroute::Rect WorldViewportRect() const;
  QPointF InsertionAnchor() const;
  QPointF ScreenToWorld(const QPointF& p) const;
  QPointF WorldToScreen(const QPointF& p) const;
  void ZoomAt(const QPointF& screen_anchor, double factor);
  void ZoomByKeyboard(double factor);
  void ScrollBy(const QPointF& screen_delta);
  bool ContentsExceedViewport() const;
  QRectF MinimapRect() const;
  QRectF MinimapCloseRect(const QRectF& map_rect) const;
  localroute::Rect MinimapWorldBounds() const;
  QRectF MinimapInnerRect(const QRectF& map_rect, localroute::Rect* out_bounds,
                          double* out_scale) const;
  void RefreshAfterAnnotationCommand(bool update_bounds, bool notify_hierarchy);
  void InvalidateMinimapCache(bool debounced = false);
  void RebuildMinimapCache(const QRectF& map_rect);
  void SyncMinimapTogglePill();
  void PanViewportCenterTo(const QPointF& world_point);
  void FocusNextBlock(Qt::Key direction);
  void FocusFarthestBlock(Qt::Key direction);
  void FocusTopLeftBlock();
  void ToggleFocusedBlockSelection();
  void MoveSelectionBy(double dx, double dy);
  void SaveCurrentPage();
  void ActivatePage(const PageSnapshot& snapshot);
  void PushNavHistory();
  QString BuildBreadcrumb() const;

  // Hit testing (canvas_hit_test.cc)
  localroute::Id HitTestBlock(const QPointF& world_pos) const;
  PinHit HitTestPin(const QPointF& screen_pos, double max_px = 8.0,
                    bool allow_narrow_interior = false) const;
  bool HitTestWire(const QPointF& screen_pos,
                   localroute::Id* out_conn_id) const;
  bool HitTestWireSegment(const QPointF& screen_pos,
                          localroute::Id* out_conn_id,
                          std::size_t* out_seg_index,
                          bool* out_is_vertical) const;
  bool HitTestWireVertex(const QPointF& screen_pos, localroute::Id* out_conn_id,
                         std::size_t* out_vertex_index) const;
  bool HitTestSelectedWireEndpoint(const QPointF& screen_pos,
                                   localroute::Id* out_conn_id,
                                   bool* out_is_start) const;
  bool HitTestResizeHandle(const QPointF& screen_pos, localroute::Id* block_id,
                           int* corner) const;
  bool HasMultiSelectionBox() const;
  bool HitTestMultiSelectionBoxEdge(const QPointF& screen_pos) const;
  localroute::Id ActiveResizeHandleBlock() const;
  bool IsPointInResizeHandleZone(const QPointF& screen_pos,
                                 localroute::Id block_id) const;
  bool GuardCanvasLocked();
  bool HitTestDanglingEndpoint(const QPointF& screen_pos,
                               localroute::Id* out_dangling_id) const;
  bool HitTestDanglingSignal(const QPointF& screen_pos,
                             localroute::Id* out_dangling_id) const;
  void SyncAttachedDanglingSignals();
  bool HitTestSubsystemEdge(const QPointF& screen_pos,
                            localroute::Id* out_block_id,
                            canvas_geometry::PinSide* out_side,
                            double* out_fraction) const;
  bool HitTestMultiInputDynamicEdge(const QPointF& screen_pos,
                                    localroute::Id* out_block_id,
                                    bool wiring_target_mode = false) const;
  bool IsBusbarBlock(localroute::Id block_id) const;
  bool ShouldSkipOppositeBusbarPin(const PinHit& wire_src,
                                   const PinHit& target) const;
  BusbarAttachTarget HitTestBusbarAttachTarget(const QPointF& screen_pos,
                                               const PinHit& wire_src) const;
  localroute::Id HitTestAreaGrip(const QPointF& screen_pos,
                                 int* out_edge = nullptr) const;
  localroute::Id HitTestAnnotation(const QPointF& world_pos,
                                   bool include_areas = false) const;
  bool HitTestBlockNameLabel(const QPointF& screen_pos,
                             localroute::Id* out_block_id) const;
  QRectF ComputeBlockNameScreenRect(localroute::Id block_id, bool hovered,
                                    bool selected,
                                    QString* out_display_name = nullptr,
                                    int* out_align = nullptr) const;
  localroute::Rect ComputeBlockNameWorldRect(localroute::Id block_id,
                                             bool hovered, bool selected) const;
  bool HitTestSignalLabel(const QPointF& screen_pos,
                          localroute::Id* out_conn_id) const;
  bool HitTestBadge(const QPointF& screen_pos, BadgeHitRect* out_hit) const;

  // Snapping, Split & Preconnect (canvas_snapping.cc)
  void ComputeBlockDragSnapping(double* dx, double* dy, bool skip_guides);
  void UpdateSplitAndPreconnectPreview(const localroute::Rect& raw_rect);
  bool CommitSplitOnWireIfActive(localroute::Id block_id, EditPayload* cmd);
  bool CommitPreconnectIfActive(localroute::Id block_id, EditPayload* cmd);

  // Wiring, branch gestures, segment edit, healing & drag commit
  // (canvas_wiring_drag.cc, canvas_wiring_heal.cc,
  //  canvas_wiring_commit.cc, canvas_action_bar.cc)
  void SyncRouterEquipotentialNets();
  bool IsPinConnected(localroute::Id block_id, localroute::Id pin_id) const;
  canvas::core::PhysicalDomain EffectivePinDomain(localroute::Id block_id,
                                                  localroute::Id pin_id) const;
  bool ArePinsCompatible(const PinHit& a, const PinHit& b,
                         const localroute::Conn* replacing = nullptr) const;
  std::vector<PinHit> CollectCompatiblePortTargets(const PinHit& source) const;
  std::vector<localroute::Point> CollectCompatibleDanglingTargets(
      const PinHit& source) const;
  localroute::Point DanglingAnchorWorldPos(
      const canvas::core::CanvasDanglingSignal& d) const;
  localroute::Point DanglingFreeEndWorldPos(
      const canvas::core::CanvasDanglingSignal& d) const;
  PinHit DanglingAttachedPinHit(
      const canvas::core::CanvasDanglingSignal& d) const;
  bool ConnectDanglingToPin(localroute::Id dangling_id,
                            const PinHit& target_pin);
  bool ConnectDanglingToBusbar(localroute::Id dangling_id,
                               const BusbarAttachTarget& busbar_target);
  void StartDanglingClickConnect(localroute::Id dangling_id,
                                 const PinHit& anchor_pin);
  void UpdateDragDanglingEndpoint(const QPointF& screen_pos);
  void FinishDragDanglingEndpoint(const QPointF& screen_pos);
  std::vector<localroute::Id> CollectBranchSubtreeConns(
      localroute::Id hit_cid, const QPointF& screen_pos,
      localroute::Point* out_click_world = nullptr) const;
  bool AreHighlightedConnsSingleNet(
      localroute::Id* out_anchor_cid = nullptr) const;
  BranchTargetHit FindBranchWireTarget(const QPointF& screen_pos) const;
  localroute::Id CreateDynamicBusbarPin(const BusbarAttachTarget& target,
                                        bool push_undo_cmd);
  void PruneOrphanBusbarPins(
      const std::vector<std::pair<localroute::Id, localroute::Id>>& candidates,
      bool push_undo_cmds);
  localroute::Id ConnectPinToBusbarDynamicPort(
      localroute::Id src_block, localroute::Id src_pin,
      const BusbarAttachTarget& target);
  void StartPortClickConnect(const PinHit& pin);
  void CancelPortClickConnect();
  bool TryAutoConnectBlocks(localroute::Id target_block_id);
  bool TryBranchToTargetBlock(localroute::Id conn_id,
                              localroute::Id target_block_id);
  void CleanupDegenerateSolderJoints(localroute::Id src_block,
                                     localroute::Id src_pin);
  void UpdateOrthogonalSegmentDrag(const QPointF& screen_pos,
                                   Qt::KeyboardModifiers modifiers);
  void UpdateVertexDiagonalDrag(const QPointF& screen_pos);
  struct ReattachHit {
    PinHit pin;
    BusbarAttachTarget busbar;
    bool cancel = false;
  };
  ReattachHit ResolveReattachHit(const QPointF& screen_pos) const;
  void ClearReattachPreview();
  void UpdateReattachEndpointDrag(const QPointF& screen_pos);
  void FinishReattachEndpointDrag(const QPointF& screen_pos);
  void FinishVertexDrag();
  void CancelVertexDrag();
  void RestoreSegmentPreview();
  void FinishSegmentDrag(bool allow_click);
  canvas::core::CanvasDanglingSignal MakeDanglingSignal(
      const localroute::Conn& conn, bool attached_is_source,
      bool healing_prompt);
  void CreateDanglingFromDrag(const PinHit& src, const QPointF& end_world,
                              bool is_branch_anchor = false);
  void DisconnectBoundaryWiresForShift();
  void CreateHealingPairsForDeletedBlock(
      localroute::Id block_id, const std::vector<localroute::Conn>& conns,
      EditPayload* cmd);
  void FinishBlockDrag();
  void FinishBlockResize();
  void UpdateBlockResize(const QPointF& screen_pos,
                         Qt::KeyboardModifiers modifiers);
  void TransformSelectedBlock(bool clockwise, bool flip_horizontal);
  void ClearAllSelectionSets();
  std::size_t TotalSelectedItemCount() const;
  bool IsMultiSelectionActive() const;
  bool IsReferenceConnEnhanced(localroute::Id cid) const;
  bool ShouldDrawReferenceBlockBrackets() const;
  void SetReferenceBlock(localroute::Id id);
  void SetReferenceConn(localroute::Id id);
  void ClearReferenceSelection();
  void ReconcileReferenceSelection();
  void UpdateRubberBandLiveSelection();
  void CaptureSelectedAnnotationsForDrag();
  void PruneStaleSelectionAndClickConnect();
  void CaptureInternalDragRoutes();
  std::vector<localroute::Id> BoundaryDragConnectors() const;
  void RestoreInternalDragRoutes(double dx, double dy,
                                 std::vector<localroute::Id>* restored_ids);
  void CommitActiveDrag();
  void CancelActiveDrag();
  void FinishLabelDrag(bool commit);
  void ApplyLabelEdit(const EditPayload::LabelEdit& edit, bool is_redo);

  // Overlays, trace, format painter, dialogs & context menus
  // (canvas_action_bar.cc, canvas_dialogs_and_ports.cc,
  //  canvas_mouse_press.cc, canvas_mouse_move.cc)
  void LayoutOverlayWidgets();
  bool ComputeSelectionWorldBounds(localroute::Rect* out_bounds,
                                   bool include_internal_wires,
                                   bool include_visible_labels) const;
  void SyncActionBarOverlay();
  void SetHintsMode(HintsMode mode);
  void HandleActionBarCommand(const QString& action_id,
                              const QPoint& global_pos);
  void StartFormatPainter(localroute::Id source_block_id);
  void ApplyFormatPainterToBlock(localroute::Id target_block_id);
  void ExitFormatPainter();
  void StartSignalTrace(localroute::Id conn_id, bool to_source);
  void StartSignalTraceSelection(const std::vector<localroute::Id>& seed_conns,
                                 localroute::Id anchor_conn, bool to_source);
  void StepSignalTrace(bool forward);
  void CycleTraceCandidate(int delta);
  void ClearSignalTrace();
  void ConvertWireToGotoFrom(localroute::Id conn_id);
  void AddSubsystemEdgePort(localroute::Id block_id,
                            canvas_geometry::PinSide side, double fraction);
  using AnnotationLinkSession = canvas_widget_detail::AnnotationLinkSession;
  using VertexDragSession = canvas_widget_detail::VertexDragSession;
  using ReattachEndpointSession = canvas_widget_detail::ReattachEndpointSession;
  using SegmentDragSession = canvas_widget_detail::SegmentDragSession;
  using SubsystemPortMoveSession =
      canvas_widget_detail::SubsystemPortMoveSession;
  using ResizeBlockSession = canvas_widget_detail::ResizeBlockSession;
  using HudDragSession = canvas_widget_detail::HudDragSession;
  using ActiveGesture =
      std::variant<std::monostate, AnnotationLinkSession, VertexDragSession,
                   SegmentDragSession, ReattachEndpointSession,
                   SubsystemPortMoveSession, ResizeBlockSession, HudDragSession,
                   EditPayload::LabelEdit>;
  template <typename T>
  T* Gesture() {
    return std::get_if<T>(&active_gesture_);
  }
  template <typename T>
  const T* Gesture() const {
    return std::get_if<T>(&active_gesture_);
  }
  template <typename T>
  std::optional<T> TakeGesture() {
    auto* active = std::get_if<T>(&active_gesture_);
    if (!active) return std::nullopt;
    std::optional<T> out(std::move(*active));
    active_gesture_.emplace<std::monostate>();
    return out;
  }
  void RestoreSubsystemPortMove(const SubsystemPortMoveSession& session);
  void PreviewSubsystemPortPins(localroute::Id block_id, localroute::Rect rect,
                                const std::vector<localroute::Pin>& pins);
  void BeginSubsystemPortMove(localroute::Id block_id, localroute::Id pin_id,
                              const QPointF& screen_pos);
  void UpdateSubsystemPortMove(const QPointF& screen_pos);
  void FinishSubsystemPortMove();
  void CancelSubsystemPortMove();
  void UpdateEdgeScrollTimer(const QPointF& screen_pos,
                             Qt::KeyboardModifiers modifiers,
                             Qt::MouseButtons buttons);
  void UpdateIdleCursor(const QPointF& pos, Qt::KeyboardModifiers mods,
                        bool has_precomputed_hover = false,
                        localroute::Id pre_hover_block = 0,
                        const PinHit* pre_pin = nullptr,
                        localroute::Id pre_area = 0,
                        localroute::Id pre_dyn_plus = 0);
  void ShowBreakpointsDialog();
  void StepDebugSimulation(bool step_in);
  void ShowViewmarksMenu(const QPoint& global_pos);

  // Inline editing & Quick Insert (canvas_inline_editor.cc)
  void BeginInlineEdit(EditPayload::TextTarget target, localroute::Id object_id,
                       const QPointF& screen_position,
                       const std::string& current_text, bool multiline = false);
  bool CheckQuickInsertRect(const localroute::Rect& rect);
  void BeginQuickInsert(const QPointF& screen_position,
                        localroute::Id dangling_id = 0, int initial_tab = 0,
                        bool prefer_annotation_first = false);
  void ReleaseInlineEditors();
  void CommitInlineEdit();
  void CancelInlineEdit();
  void ApplyTextEdit(const EditPayload& command, bool use_new_text);

  // Rendering helpers (canvas_render_*.cc)
  QVector<QLineF>* SignalBucketLines(int bucket);
  void InitRenderPipeline();
  void SyncCameraState();
  void DrawLayer1Areas(QPainter* painter, const localroute::Rect& vp);
  void DrawLayer2SignalsWires(QPainter* painter, const localroute::Rect& vp,
                              Layer2RenderState* st);
  void ResolveLayer2CrossingsAndGapFades(const localroute::Rect& vp,
                                         Layer2RenderState* st);
  void DrawBucketGapFades(QPainter* painter, int bucket, const QPen& line_pen,
                          std::size_t total_gap_fades);
  canvas::render::HighlightedBranchPlan BuildSelectionBranchPlan(
      const std::vector<localroute::Id>& routed_cids,
      const localroute::LocalOrthogonalRouter& view) const;
  void DrawAnnotationSelectionOutline(
      QPainter* painter,
      const canvas::core::CanvasAnnotation& annotation) const;
  void DrawLayer2Signals(QPainter* painter, const localroute::Rect& vp);
  void DrawRubberBandHighlightOverlay(
      QPainter& painter, const localroute::LocalOrthogonalRouter& view);
  void DrawDanglingSignals(QPainter* painter);
  bool IsMarqueeBackdropPass() const {
    return static_backdrop_pass_ && drag_kind_ == DragKind::kRubberBand;
  }
  void DrawLayer3BlocksAndAnnotations(QPainter* painter,
                                      const localroute::Rect& vp);
  void DrawLayer3Annotations(QPainter* painter, const localroute::Rect& vp);
  void DrawTraceModeOverlay(QPainter* painter, const localroute::Rect& vp);
  void DrawLayer4Previews(QPainter* painter);
  void DrawLayer5ScreenOverlays(QPainter* painter);
  QRectF HudRect() const;
  QRectF HudHeaderRect(const QRectF& hud_rect) const;
  QRectF HudCloseRect(const QRectF& hud_rect) const;
  void DrawHud(QPainter* painter);

  // Router & visual mode state
  RouteMode mode_ = RouteMode::kSync;
  bool canvas_locked_ = false;
  canvas::core::ThemeConfig theme_config_;
  canvas::core::InteractionConfig interaction_config_;
  QPointer<canvas::core::ConfigService> config_service_;
  QPointer<QWindow> observed_window_;
  double last_dpr_ = 1.0;
  canvas::core::CanvasModel canvas_model_;
  std::unordered_map<localroute::Id, ContentPreviewEntry>
      content_preview_cache_;
  std::uint64_t content_preview_version_ = 1;
  bool compilation_visual_preview_enabled_ = false;
  bool simulation_visual_preview_enabled_ = false;
  bool wide_lines_preview_enabled_ = true;
  bool sample_time_text_preview_enabled_ = true;
  bool log_testpoint_overlay_enabled_ = true;
  bool edit_time_diagnostics_enabled_ = true;
  bool physical_domains_color_enabled_ = false;
  bool modern_theme_enabled_ = true;
  bool hud_visible_ = true;
  bool hud_close_hovered_ = false;
  bool hud_has_custom_pos_ = false;
  QPointF hud_pos_{12.0, 12.0};
  bool channel_nudging_ = true;
  bool highlight_fallback_ = false;
  unsigned current_block_count_ = 0;
  unsigned current_conn_count_ = 0;
  localroute::Id next_block_id_ = 1;
  localroute::Id next_conn_id_ = 1;
  localroute::Id next_annotation_id_ = 1;
  localroute::Id next_healing_id_ = 1;
  localroute::Rect world_bounds_{-400, -300, 400, 300};

  std::unique_ptr<localroute::LocalOrthogonalRouter> sync_router_;
  std::unique_ptr<localroute::AsyncLocalRouter> async_router_;
  std::unordered_map<localroute::Id, std::unique_ptr<QUndoStack>>
      page_undo_stacks_;
  QUndoStack* undo_stack_ = nullptr;
  QString project_path_;
  bool project_modified_ = false;  // Persisted edits outside an undo stack.

  std::vector<CachedRoute> route_cache_;
  std::unordered_map<localroute::Id, std::size_t> route_cache_index_;
  canvas::core::SpatialSceneIndex route_spatial_index_{256.0};
  std::unordered_map<localroute::Id, std::vector<localroute::Id>>
      connected_pins_by_block_;
  std::array<std::size_t, 4> status_counts_{};

  mutable std::unordered_map<localroute::Id, std::uint64_t> conn_net_ids_cache_;
  mutable std::size_t conn_net_ids_conn_count_ = 0;
  mutable std::size_t conn_net_ids_signal_count_ = 0;
  mutable bool conn_net_ids_dirty_ = true;

  // Reusable per-frame render scratch buffers
  QVector<QLineF> render_valid_segs_;
  QVector<QLineF> render_pending_segs_;
  QVector<QLineF> render_display_segs_;
  QVector<QLineF> render_warn_segs_;
  QVector<QLineF> render_hi_valid_segs_;
  QVector<QLineF> render_hi_pending_segs_;
  QVector<QLineF> render_hi_display_segs_;
  QVector<QLineF> render_hi_warn_segs_;
  QVector<QLineF> render_ref_hi_valid_segs_;
  QVector<QLineF> render_ref_hi_pending_segs_;
  QVector<QLineF> render_ref_hi_display_segs_;
  QVector<QLineF> render_ref_hi_warn_segs_;
  std::array<std::vector<std::uint8_t>, 9> render_seg_flat_caps_;
  QImage minimap_cache_;
  bool minimap_cache_dirty_ = true;
  QSize minimap_cache_logical_size_;
  double minimap_cache_dpr_ = 1.0;
  localroute::Rect minimap_cache_bounds_{};
  QTimer minimap_refresh_timer_;
  std::size_t minimap_cache_rebuild_count_ = 0;
  std::vector<VisHSeg> vis_h_;
  std::vector<VisVSeg> vis_v_;
  std::array<std::vector<GapFadeCap>, 9> gap_fades_;
  std::vector<double> cross_ys_;
  std::array<std::array<std::vector<QLineF>, 3>, 4> gap_tiers_;
  std::vector<ArrowHead> arrows_;
  std::vector<BadgeHitRect> badge_hit_rects_;
  std::size_t last_total_gap_fades_ = 0;
  std::size_t last_hop_count_ = 0;

  double zoom_ = 1.0;
  QPointF pan_offset_{40.0, 40.0};
  bool pending_initial_center_ = false;
  canvas::render::ViewportCamera camera_;
  canvas::render::RenderPipeline render_pipeline_;
  // Keyboard shortcut lookup table with inline-editing guard.
  canvas::core::ShortcutRegistry shortcut_registry_;

  DragKind drag_kind_ = DragKind::kNone;
  Qt::MouseButton drag_button_ = Qt::NoButton;
  Qt::MouseButton pan_button_ = Qt::NoButton;
  bool right_drag_exceeded_ = false;
  bool space_pressed_ = false;
  bool space_gesture_consumed_ = false;
  bool shift_at_press_ = false;
  bool shift_click_toggle_pending_ = false;
  localroute::Id shift_click_block_ = 0;
  bool minimap_pan_has_offset_ = false;
  QPointF minimap_pan_grab_offset_world_;
  int axis_lock_ = 0;
  bool has_snap_x_lock_ = false;
  bool has_snap_y_lock_ = false;
  bool minimap_visible_ = false;
  bool minimap_close_hovered_ = false;
  bool selection_mode_ = false;
  bool marquee_additive_ = false;
  bool has_empty_box_cue_ = false;
  localroute::Rect empty_box_world_rect_{};
  localroute::Id active_healing_id_ = 0;
  QRectF healing_prompt_screen_rect_;
  localroute::Id focused_block_id_ = 0;
  bool pointer_in_canvas_ = false;
  QPointF last_mouse_pos_;
  QPointF last_paste_cursor_pos_{-1e9, -1e9};
  QPointF drag_start_world_;
  QPointF drag_current_world_;

  // Selection & hover
  struct MarqueeEntry {
    enum class Kind { kBlock, kConn } kind = Kind::kBlock;
    localroute::Id id = 0;
    bool operator==(const MarqueeEntry& other) const {
      return kind == other.kind && id == other.id;
    }
  };
  std::unordered_set<localroute::Id> selected_blocks_;
  ReferenceSelectionKind reference_kind_ = ReferenceSelectionKind::kNone;
  localroute::Id reference_block_id_ = 0;
  localroute::Id reference_conn_id_ = 0;
  std::vector<MarqueeEntry> marquee_enter_order_;
  std::unordered_set<localroute::Id> marquee_base_blocks_;
  std::unordered_set<localroute::Id> marquee_base_conns_;
  std::unordered_set<localroute::Id> marquee_base_dangling_;
  std::unordered_set<localroute::Id> marquee_base_annotations_;
  std::unordered_set<localroute::Id> marquee_base_areas_;
  localroute::Id marquee_base_area_id_ = 0;
  ReferenceSelectionKind marquee_base_ref_kind_ = ReferenceSelectionKind::kNone;
  localroute::Id marquee_base_ref_block_id_ = 0;
  localroute::Id marquee_base_ref_conn_id_ = 0;
  bool marquee_base_has_last_sig_click_ = false;
  QPointF marquee_base_last_sig_click_world_;
  localroute::Id marquee_base_last_sig_click_conn_id_ = 0;
  localroute::Id hover_block_id_ = 0;
  localroute::Id hover_name_revealed_block_id_ = 0;
  localroute::Id hover_area_id_ = 0;
  int hover_area_edge_ = -1;
  localroute::Id selected_area_id_ = 0;
  std::unordered_set<localroute::Id> selected_area_ids_;
  std::unordered_set<localroute::Id> selected_annotations_;
  localroute::Id active_annotation_id_ = 0;
  localroute::Rect annotation_drag_initial_rect_{};
  std::vector<localroute::Id> area_drag_block_ids_;
  std::unordered_map<localroute::Id, localroute::Rect> area_drag_block_initial_;
  std::vector<std::pair<localroute::Id, localroute::Rect>>
      area_drag_ann_initial_;
  std::vector<std::pair<localroute::Id, localroute::Route>>
      area_drag_before_routes_;
  bool area_drag_move_contents_ = true;
  bool area_drag_duplicate_ = false;
  bool area_dup_spawned_ = false;
  std::vector<canvas::core::Viewmark> viewmarks_;
  std::unordered_set<localroute::Id> highlighted_conns_;
  std::unordered_set<localroute::Id> last_trimmed_hi_conns_;
  std::unordered_set<localroute::Id> selected_dangling_ids_;
  QPointF last_signal_click_world_;
  bool has_last_signal_click_ = false;
  localroute::Id last_signal_click_conn_id_ = 0;
  localroute::Id click_selected_candidate_block_ = 0;
  qint64 click_selected_time_ms_ = -10000;
  bool pressed_already_single_selected_block_ = false;
  localroute::Id pressed_single_block_id_ = 0;
  int related_jump_index_ = 0;
  localroute::Id related_anchor_block_id_ = 0;
  bool goto_tear_off_active_ = false;
  localroute::Id goto_tear_off_source_id_ = 0;

  // Block drag, Split & Preconnect state
  std::unordered_map<localroute::Id, localroute::Rect> drag_initial_rects_;
  std::vector<std::pair<localroute::Id, localroute::Route>>
      drag_initial_routes_;
  std::vector<std::pair<localroute::Id, localroute::Rect>>
      drag_initial_annotations_;
  std::vector<canvas::core::CanvasAnnotation> drag_before_annotations_snapshot_;
  SplitTargetPreview split_preview_;
  PreconnectPreview preconnect_preview_;

  // Shift-detach / duplicate state
  bool drag_duplicate_ = false;
  bool shift_disconnect_performed_ = false;
  std::vector<localroute::Conn> shift_disconnected_conns_;
  std::vector<std::pair<localroute::Id, canvas::core::CanvasSignalState>>
      shift_signal_visuals_;
  std::vector<canvas::core::CanvasDanglingSignal> shift_dangling_signals_;

  // Inline editors & overlay widgets
  EditPayload::TextTarget inline_edit_target_ = EditPayload::TextTarget::kNone;
  localroute::Id inline_edit_object_id_ = 0;
  std::string inline_edit_original_text_;
  struct QuickInsertSession {
    QPointF screen_position;
    localroute::Id dangling_id;
  };
  std::optional<QuickInsertSession> quick_insert_session_;
  qint64 quick_insert_last_press_ms_ = -10000;
  QLineEdit* inline_line_edit_ = nullptr;
  QLabel* inline_eval_preview_ = nullptr;
  QPlainTextEdit* inline_text_edit_ = nullptr;
  QFrame* inline_annot_toolbar_ = nullptr;
  bool inline_annot_rich_ = false;
  bool inline_annot_tex_ = false;
  QString inline_annot_link_;
  bool inline_link_dialog_open_ = false;
  localroute::Id inline_port_label_block_id_ = 0;
  int inline_port_label_pin_index_ = -1;
  std::shared_ptr<canvas::core::ISymbolEvaluator> symbol_evaluator_;
  QString last_clicked_annotation_link_;
  QPointer<ViewmarksGalleryWidget> viewmarks_gallery_;
  QPointer<TimingLegendDialog> timing_legend_dialog_;
  std::unordered_set<std::string> sample_time_filter_;

  QuickInsertPopup* quick_insert_popup_ = nullptr;
  HintsPanelWidget* hints_panel_ = nullptr;
  EditorPaletteWidget* editor_palette_ = nullptr;
  TraceNavBarWidget* trace_nav_bar_ = nullptr;
  FloatingActionBarWidget* action_bar_ = nullptr;
  EditTimeCardPopup* edit_time_popup_ = nullptr;
  PortValuePopover* port_value_popover_ = nullptr;
  BusElementPickerPopup* bus_element_picker_ = nullptr;
  QPushButton* explorer_toggle_pill_ = nullptr;
  QPushButton* browser_toggle_pill_ = nullptr;
  QPushButton* data_badge_pill_ = nullptr;
  QPushButton* minimap_toggle_pill_ = nullptr;
  QPushButton* perspectives_pill_ = nullptr;
  PaletteTool palette_tool_ = PaletteTool::kPointer;

  // Format painter & Trace state
  bool format_painter_active_ = false;
  canvas::core::CanvasBlockState format_painter_source_;
  canvas::core::TraceState trace_state_;
  localroute::Id bp_highlight_conn_id_ = 0;

  // Right-press & clipboard
  QPointF right_press_screen_;
  QPointF right_press_world_;
  localroute::Id right_target_block_id_ = 0;
  localroute::Id right_target_conn_id_ = 0;
  EditPayload clipboard_command_;
  std::vector<ClipboardPage> clipboard_pages_;
  QPointF clipboard_anchor_world_;
  std::size_t clipboard_paste_count_ = 0;
  bool has_clipboard_payload_ = false;

  ActiveGesture active_gesture_;
  Qt::MouseButtons tracked_mouse_buttons_ = Qt::NoButton;
  std::vector<SmartGuideLine> active_guides_;
  bool ctrl_dup_armed_ = false;
  localroute::Id ctrl_click_block_ = 0;
  QPointF ctrl_press_screen_;
  bool ctrl_click_was_selected_ = false;
  bool has_pending_dup_cmd_ = false;
  EditPayload pending_dup_cmd_;
  std::unordered_set<localroute::Id> dup_prev_selected_blocks_;

  // Port click-connect, branch, multi-input '+' & subsystem port drag state
  PinHit hover_pin_;
  PinHit wire_src_;
  PinHit click_connect_src_;
  bool click_connect_active_ = false;
  localroute::Id click_connect_dangling_id_ = 0;
  std::vector<PinHit> compatible_port_targets_;
  std::vector<localroute::Point> compatible_dangling_targets_;
  localroute::Id drag_dangling_id_ = 0;
  QPointF drag_dangling_press_screen_;
  BranchTargetHit hover_branch_target_;
  BusbarAttachTarget hover_busbar_target_;
  localroute::Id dynamic_plus_block_id_ = 0;
  bool has_drop_ghost_ = false;
  BlockTemplate drop_ghost_tmpl_;
  QPointF drop_ghost_world_;

  // Timers & metrics
  QTimer async_timer_;
  QTimer edge_scroll_timer_;
  QTimer space_hold_timer_;
  QTimer hover_name_timer_;
  QTimer port_value_refresh_timer_;
  QTimer view_anim_timer_;
  QElapsedTimer view_anim_clock_;
  bool view_anim_active_ = false;
  double view_anim_start_zoom_ = 1.0;
  double view_anim_target_zoom_ = 1.0;
  QPointF view_anim_start_pan_;
  QPointF view_anim_target_pan_;
  bool port_value_refresh_pending_ = false;
  int port_value_refresh_count_ = 0;
  QElapsedTimer fps_clock_;
  std::deque<qint64> frame_timestamps_ms_;
  std::deque<double> route_samples_ms_;
  double route_time_ms_ = 0.0;
  double paint_time_ms_ = 0.0;
  double current_fps_ = 0.0;
  std::size_t visible_block_count_ = 0;
  std::size_t visible_conn_count_ = 0;
  QPointF edge_scroll_pointer_pos_;
  Qt::KeyboardModifiers edge_scroll_modifiers_ = Qt::NoModifier;
  Qt::MouseButtons edge_scroll_buttons_ = Qt::NoButton;

  // Hierarchy & view history
  std::unordered_map<localroute::Id, std::unique_ptr<PageSnapshot>>
      saved_pages_;
  std::vector<localroute::Id> navigation_stack_;
  std::vector<NavHistoryEntry> nav_history_;
  int nav_history_index_ = -1;
  bool restoring_history_ = false;
  localroute::Id current_page_id_ = 0;
  localroute::Id exited_subsystem_id_ = 0;
  std::string current_page_name_ = "Model";
  bool suppress_context_menu_popup_for_test_ = false;
  int context_menu_trigger_count_ = 0;

  // Static Layer 0-3 backdrop pixmap cache during rubber-band/box drags.
  std::deque<CanvasEditCommand*> large_auto_arrange_cmds_;
  QPixmap rubber_band_backdrop_;
  double backdrop_zoom_ = 0.0;
  QPointF backdrop_pan_;
  QSize backdrop_size_;
  double backdrop_dpr_ = 0.0;
  bool backdrop_valid_ = false;
  bool static_backdrop_pass_ = false;
};

#endif  // LOCALROUTE_CANVAS_WIDGETS_CANVAS_WIDGET_H_
