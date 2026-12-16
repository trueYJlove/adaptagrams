# 第 14 章：商业工作台视图与桌面应用入口（`modules/canvas_widgets/` + `apps/canvas_app/`）

## 本章你将弄懂什么

第 11、12 章介绍了无头领域内核（L1）与渲染引擎（L2）。本章介绍负责交互的 **工作台视图层（L3，`modules/canvas_widgets/`）** 与 **桌面应用入口（L4，`apps/canvas_app/main.cc`）**。

本章将工作台与桌面入口的源码按工程职责划分为 **6 个高内聚集群**，带你掌握：
1. **桌面应用启动与工作台壳层**：`main.cc` 如何配置 Qt 5.12.11 兼容 HiDPI 与 `WorkbenchProxyStyle`，`MainWindow` 如何组织多标签页、面包屑、左侧双栏（模型浏览器 + 元件库）与右侧 4 页属性检查器，以及 `UiSvgIconEngine` 如何解决 Qt 5.12 DPR 矢量图标裁切问题。
2. **Strangler-Fig 拆分法下的 `CanvasWidget`**：为什么把一个庞大的画布视图类横向拆成 30+ 个 `.cc` 翻译单元，以及过渡转发头如何平滑承接 L1/L2 能力。
3. **六层宿主渲染与万级性能保护**：`canvas_render_*.cc` 如何通过 `CallbackRenderPass` 接入 `RenderPipeline`，并用 `rubber_band_backdrop_`、`minimap_cache_` 与空间分桶守住 10k 节点流畅交互。
4. **编辑、撤销栈、自动排版与复杂连线手势**：`CanvasEditCommand`（合并微调 + 大型排版内存裁剪）、`ArrangeSystemAutomatically()`、`CommitActiveDrag()`/`CancelActiveDrag()`、4 种分支连线、悬空线自愈与“起手锁语义、拖中调约束”的鼠标键盘状态机。
5. **预设拓扑与悬浮交互套件**：涵盖控制/电气/1,338 块真实省级电网预设，以及 `QuickInsertPopup`、`FloatingActionBarWidget`、`HintsPanelWidget`、`EditorPaletteWidget`、内联改参和 `ViewmarksGalleryWidget`。

---

## 一、直觉先行：为什么 `CanvasWidget` 有三十多个 `.cc` 文件？

打开 `modules/canvas_widgets/`，你会发现大量以 `canvas_*.cc` 命名的文件，它们竟然全部属于同一个类 `CanvasWidget`！这并非设计失控，而是典型的 **Strangler-Fig（绞杀榕）渐进重构** 留下的清晰演进轨迹：
- 早期原型把画布逻辑集中在单文件中；随着商业化特性（6 层管线、4 种分支手势、母线动态滑口、自动排版、混合选区、小地图、画布锁）不断叠加，单文件膨胀到数万行；
- 团队采取了**双轨解耦策略**：
  1. **纵向抽离**：把纯模型/配置/快捷键抽进 L1 `canvas_core`，把纯绘制公式/符号/Tunnel 抽进 L2 `canvas_render`；
  2. **横向切分**：把仍需紧贴 `QWidget` 的 `CanvasWidget` 成员函数按职责拆进独立 `.cc` 文件（命中、吸附、连线、鼠标按下/移动/释放、键盘、6 层渲染、撤销回放、自动排版、预设等），每个文件严格控制在几百到一千行内，编译并行度和代码可读性大幅提升。

```mermaid
flowchart TB
  App["apps/canvas_app/main.cc (HiDPI + Fusion + ConfigService)"] --> MW["MainWindow (多标签/面包屑/菜单/工具栏)"]
  MW --> Docks["三侧栏 Dock: ModelBrowser / Library / PropertyInspector"]
  MW --> CW["CanvasWidget (核心画布宿主)"]
  CW --> Pipe["6 层宿主渲染 (canvas_render_*.cc -> RenderPipeline)"]
  CW --> Input["鼠标/键盘/连线/吸附/命中状态机"]
  CW --> Edit["QUndoStack + 自动排版 + 工程持久化"]
  CW --> Overlays["浮层套件 (ActionBar / QuickInsert / Hints / Palette / InlineEditor)"]
```

---

### 工程生命周期验证

用临时工程创建两层子系统，回到根页保存，再通过模型树定位孙页。修改孙页后返回根页，星号应保留；在孙页撤销到保存点，星号应消失。从根页复制子系统到新标签，取消首次保存，原文件不应变化。删除原子树后只能通过撤销恢复，不能通过历史或书签跳转。对应入口是 `MainWindow::ConfirmReplacement`、`CanvasWidget::SaveProjectFile`、`BuildPagePath` 与命令持有的 `DetachedPages`。详见 [ADR-0005](../adr/0005-project-session-and-hierarchy.md)。

再在根页剪切这个子系统并粘贴，保存后用另一画布重开，进入孙页核对模块、端口、手工线与注释目标。只看缩略预览不能验证数据是否落盘。执行 `test_canvas_ui --project-sessions-only` 可隔离验证层级编辑、两种路由模式下的键盘剪贴板、连续粘贴及拖拽复制回滚。

## 二、实战推演：用户在画布上“拖一个块并按 `Ctrl+Z` 撤销”的跨集群协作链

追踪一次最日常的拖拽加撤销，就能把 6 个集群串成一条活的调用链：
1. **按下快照（集群 4）**：`canvas_mouse_press.cc` 先经过 `Minimap` / `HUD` / 浮层拦截，再交由 `canvas_mouse_press_primary.cc` 的 `HandleMousePressPrimaryCanvas()` 调用 `canvas_hit_test.cc` 命中模块体，快照按下瞬间的 `shiftAtPress` 与 `ctrlAtPress`（隔离“Shift 断线起手”与“拖中 Shift 锁轴”）。
2. **拖中吸附与缓存更新（集群 2 & 4）**：`canvas_mouse_move.cc` 每帧调用 `canvas_snapping.cc` 的 `ComputeBlockDragSnapping()` 计算四级吸附偏移，通知 L0 路由器做局部最小扰动重路由，并在 `canvas_cache_ops.cc` 中按受影响 ID 增量更新 `UpdateRouteCacheForIds()`，触发 `canvas_render_*.cc` 重绘。
3. **松手原子提交（集群 3 & 4）**：正常松手时 `canvas_mouse_release.cc` 调用 `canvas_wiring_heal.cc` 的 `FinishBlockDrag()`（而在拖拽中途触发 `Undo`/`Redo`/`Delete` 时则由 `canvas_wiring_commit.cc` 的 `CommitActiveDrag()` 转发至 `FinishBlockDrag()`），打包前/后块位置与路由到 `EditPayload`，经 `canvas_widget.cc` 的 `PushEditPayload()` 压入当前页独立的 `QUndoStack`（`CanvasEditCommand`，每页上限 101 步）。
4. **撤销回放与 UI 同步（集群 1 & 3）**：用户按 `Ctrl+Z`，`canvas_keyboard.cc` 经 `ShortcutRegistry` 触发 `canvas_edit_commands.cc` 的 `Undo()` → `ApplyEditPayload()` 恢复位置与路由，并发出信号通知 `MainWindow` 与 `PropertyInspectorWidget` 刷新 `*` 脏标与属性面板。

验证命令边界：接一根线，点 Log，打开端口值显示后保存。依次撤销日志和接线，再重做两次，端口值与日志应和存档一致。日志只拥有自己的标记；接线撤销在移除前取得最新信号状态。再试着让现有 Goto/From 与待转换连线的默认标签重名；转换后执行 `Ctrl+D`，两对标签应彼此独立。

---

## 三、文件漫游（按 6 大功能集群拆解）

### 集群 1：桌面入口、工作台壳层、三侧栏 Dock 与矢量图标引擎（12 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `apps/canvas_app/main.cc` | 桌面应用唯一主入口 `main()`：解析 `--hidpi=on|off`、`--config-dir`、`--scale`；按 Qt 5.12.11 规范开启 `AA_EnableHighDpiScaling` / `AA_UseHighDpiPixmaps`；注入 `WorkbenchProxyStyle`（禁用 `QStyle::SH_ComboBox_Popup` 修复 Fusion 下拉框错位）与 `ApplyModernWorkbenchTheme()`；启动 `ConfigService` 热重载并构造 `MainWindow`（开启桌面端 140 ms `SetFitAnimationMs(140)` 拟合动画）。 |
| `modules/canvas_widgets/main_window.h` | 声明桌面主窗体 `MainWindow`（继承 `QMainWindow`），管理多标签画布、面包屑导航栏、工具栏、三侧栏 Dock、文件脏状态与 `CanvasTestPeer` 友元测试入口（生产头文件零 `StepSmoke*` 钩子）。 |
| `modules/canvas_widgets/main_window.cc` | 实现 `MainWindow` 核心协作：`SyncToolbarFromActiveCanvas()`、`SyncCanvasLockAction()`、`ConnectCanvasSignals()`、`RefreshModelBrowser()`、`RebuildBreadcrumbBar()`、`OnOpenSubsystemInNewTab()`、`OnOpenSubsystemInNewWindow()`、`OnScaleChanged()`、只读工程保护与失败后为同一工程另存。 |
| `modules/canvas_widgets/main_window_menus.cc` | 实现 `MainWindow::BuildMenuBar()`（文件/编辑/视图/格式/调试/帮助全量菜单与快捷键）与 `MainWindow::BuildDocks()`（左侧上下分栏的模型浏览器 + 元件库，右侧属性检查器）。 |
| `modules/canvas_widgets/library_widget.h` & `modules/canvas_widgets/library_widget.cc` | 左侧底部可搜索分类元件库 `LibraryWidget` 与支持拖拽 MIME 负载的 `DraggableLibraryTree`：由 `BlockRegistry::Default()` 驱动 `PopulateTemplates()`，全量展示 47 类语义块（含控制/电气/单线图）与 2x HiDPI 矢量图标，支持实时过滤（`VisibleTemplateCount()`）、拖放与双击建块。 |
| `modules/canvas_widgets/model_browser_widget.h` & `modules/canvas_widgets/model_browser_widget.cc` | 左侧顶部模型层级树 `ModelBrowserWidget` 与节点结构 `HierarchyTreeNode`：通过 `SetHierarchy()` 展示 `ModelReference` 根与嵌套 `Subsystem`，支持单击当前页、`Ctrl+单击` 新标签、`Shift+单击` 新窗口跳转。 |
| `modules/canvas_widgets/property_inspector_widget.h` & `modules/canvas_widgets/property_inspector_widget.cc` | 右侧上下文敏感 4 页属性检查器 `PropertyInspectorWidget`：`BuildOverviewPage()`（路由模式 `SyncRouteMode()`、交叉样式、分轨、现代主题、隐藏自动块名开关）、`BuildBlockPage()`（名称、主参数实时估值徽标 `UpdateParamEvalBadge()`、色板 `RefreshColorButton()`、物理域、采样率）、`BuildSignalPage()`（信号名、Port Value、Logging/TestPoint/Breakpoint）与 `BuildMultiPage()`（Align / Distribute / Match Size）。`CommitText()` 先比对显示基线，再由 `CommitBlockEdit()` / `CommitSignalEdit()` 将触发控件的值叠加到当前模型，避免把同页其他控件中的旧值写回。 |
| `modules/canvas_widgets/ui_icons.h` & `modules/canvas_widgets/ui_icons.cc` | 基于 `Qt5::Svg` 与 `QIconEngine` 的 HiDPI 矢量图标引擎：定义 `UiIcon` 枚举（41 枚 Lucide 开源 SVG 图标，含画布锁 `lock.svg` / `lock-open.svg`）与 `UiSvgIconEngine`，通过 `QIconEngine::ScaledPixmapHook` 将物理像素尺寸转交同一 `pixmap()` 路径。 |

### 集群 2：CanvasWidget 生命周期、过渡转发头、配置缓存与六层宿主渲染（17 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_widgets/canvas_widget.h` & `modules/canvas_widgets/canvas_widget.cc` | 核心画布控件 `CanvasWidget` 的类声明与主生命周期实现：管理多页快照与独立 `QUndoStack`（`EnsurePageUndoStack()`）、同步/异步路由器轮询（`SafePollAsync()`、`EnsureAsyncTimerRunning()`）、DPR 变化与 `screenChanged` 缓存失效、状态清理（`ClearTransientInteractionState()`）、边界刷新（`RefreshWorldBounds()`）、撤销入栈（`PushEditPayload()`）与大型自动排版命令内存回收（`UnregisterLargeAutoArrangeCommand()`）。 |
| `modules/canvas_widgets/canvas_widget_types.h` | 内部共享数据结构：`CanvasPageSnapshot`（单页隔离快照）、`CachedRoute`（带包围盒的连线缓存）、`NavHistoryEntry`（导航历史）、可见线段分桶结构 `VisHSeg`/`VisVSeg`/`GapFadeCap`/`ArrowHead` 与 `PinHit`。 |
| `modules/canvas_widgets/canvas_config_and_modes.cc` | 运行时模式与配置开关绑定：`SetRouteMode()`（Sync/Async 切换）、`SetEnableChannelNudging()`、`SetHighlightFallback()`、编译/仿真/宽线/采样率/日志调试视觉叠层开关（`SetCompilationVisualPreviewEnabled()` 等）及 `ConfigService` 热重载回调落地。 |
| `modules/canvas_widgets/canvas_cache_ops.cc` | 高频交互性能底座：维护引脚连接引用表（`AddPinConnectionRef()`/`RemovePinConnectionRef()`）、连线缓存增删改（`FillCachedRouteEntry()`、`AddRouteCacheEntry()`、`RemoveRouteCacheEntry()`、`RebuildRouteCache()`、`UpdateRouteCacheForIds()`）与等势网表缓存失效（`InvalidateConnectionNetCache()`），确保万级拖拽仅局部刷新变动连线。 |
| `modules/canvas_widgets/canvas_model.h`、`modules/canvas_widgets/canvas_geometry.h`、`modules/canvas_widgets/interaction_config.h`、`modules/canvas_widgets/theme_tokens.h` | **4 个 Strangler-Fig 过渡转发头**：将 `canvas::core::*` 中的领域模型、几何函数、交互配置与主题常量 `using` 进工作台命名空间（`canvas_geometry.h` 额外提供 Qt 侧便捷辅助 `CrispRect()`、`GainTrianglePolygon()`、`PointToSegDistSq()`），让 L3 工作台代码平滑对接 L1 而零重复定义。 |
| `modules/canvas_widgets/canvas_render_helpers.h` & `modules/canvas_widgets/canvas_render_pipeline_host.cc` | 宿主渲染管线桥接：`Layer2RenderState` 与 `BranchParentOverlayTrunk` 共享状态；`InitRenderPipeline()` 通过 `CallbackRenderPass` 把 6 个宿主绘制函数注册进 L2 `RenderPipeline`，同时提供 `DrawLayer1Areas()`、`DrawLayer3Annotations()`、`DrawTraceModeOverlay()` 及拉框静帧缓存复用。 |
| `modules/canvas_widgets/canvas_render_signals.cc`、`modules/canvas_widgets/canvas_render_signal_crossings.cc`、`modules/canvas_widgets/canvas_render_signal_badges.cc` | Layer 2 宿主信号线三件套：`DrawLayer2Signals()` 总控入口、`DrawLayer2SignalsWires()`（区分 1px 像素对齐控制线与随缩放抗锯齿物理线、两遍蓝晕+纯黑线芯、延迟自定义线 `DeferredCustomWire` 与 `ArrowPass` 箭头渲染），以及 `ResolveLayer2CrossingsAndGapFades()` / `DrawBucketGapFades()`（X/Y 64 空间分桶求交、>300 交点高速批绘降级与屏幕格点对齐渐变断口）。 |
| `modules/canvas_widgets/canvas_render_blocks.cc` | Layer 3 宿主模块绘制 `DrawLayer3BlocksAndAnnotations()`：复用 L2 的 7 层软阴影、连续缩放边框、`DrawSnappedRectBlockBorder()`、矢量符号与未连线端口标记。 |
| `modules/canvas_widgets/canvas_render_overlays.cc` | Layer 4/5 宿主叠层：`DrawLayer4Previews()`（Smart Guides、预连接箭头、线上插块、悬空预览）、`DrawLayer5ScreenOverlays()`（选中蓝框、参考角标、Resize 手柄、Port Value 浮窗）、HiDPI 离屏鸟瞰窗缓存（`InvalidateMinimapCache()`、`RebuildMinimapCache()`）以及默认开启的浅色卡片式性能诊断 HUD（`HudRect()`、`HudHeaderRect()`、`HudCloseRect()`、`DrawHud()`）。 |
| `modules/canvas_widgets/canvas_navigation.cc` | 视口导航与相机动画：委托 `ViewportCamera` 实现 `FitAll()`、`FitSelection()`、`ZoomToBlock()`、`ResetLocalView()`，以及 140 ms 三次缓出动画（`SetFitAnimationMs()`、`AnimateCameraTo()`、`StepCameraAnimation()`、`CancelCameraAnimation()`）与滚轮/触控板导航。 |

### 集群 3：编辑操作、撤销命令栈、自动排版与模型/选区导航（8 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_widgets/canvas_commands.h` & `modules/canvas_widgets/canvas_commands.cc` | 定义 `QUndoCommand` 子类 `CanvasEditCommand` 与负载 `EditPayload`（支持块移动、缩放、增删、文本修改、连线、自动排版等）：连续键盘微调通过 `id() == 1001` 与 `mergeWith()` 合并为单步 Undo；提供 `PruneRoutes()` 在超过大型排版快照保留上限时释放历史折线内存，防止万级全图排版撑爆内存。 |
| `modules/canvas_widgets/canvas_edit_commands.cc` | 实现 `Undo()`、`Redo()`、`ApplyEditPayload()`（统一正/反向回放所有 `EditPayload::Kind` 并收尾裁剪失效选区）、`RouteAll()` 与调试用 `ExportViewportSvg()`。 |
| `modules/canvas_widgets/canvas_editing.cc` | 实现全套图元编辑操作：`AddBlockFromTemplate()`（强制 `ClampBlockDimensions()` 5×5 下限）、`SpawnBlockAtCenter()`、`CopySelection()`、`CutSelection()`、`PasteSelection()`（支持连续粘贴阶梯偏移）、`SelectAll()`、`ClearSelection()`、多选对齐/分布/等尺寸（`AlignSelection()` 等）与混合选区删除。 |
| `modules/canvas_widgets/canvas_subtree_copy.cc` | `CaptureSubtrees()` 按父页优先捕获子树；`PrepareBlockCopies()` 重建各页引用，`InstallCopiedPages()` 关联新所有者并刷新内容预览。 |
| `modules/canvas_widgets/canvas_auto_arrange.cc` | 桥接 L0 排版引擎：`AutoRouteSelection()`（触发选中连线拥挤避让重布）与 `ArrangeSystemAutomatically()`（收集控制/电气/混合/母线单线图拓扑，调用 L0 `ComputeAutoLayout()`，经 `CanPublishLayout()` 预检候选几何，局部外连线校验失败时由 `RetryBoundaryPlacement()` 试移，路由提交后用 `ApplyLayoutVisuals()` 回写变更字段；撤销与重做复用同一字段逻辑，并在超过异步阈值时配合 `WaitCursorGuard` 保护界面响应）。 |
| `modules/canvas_widgets/canvas_diagram.cc` | 从 `UpdateDiagram()` 跟踪总线与标签传播：先按依赖求值，再把类型、物理域及维数的差异交给当前页撤销栈；排查反馈时先区分创建器环和纯标签环。 |
| `modules/canvas_widgets/canvas_model_ops.cc` | 模型状态与检查器联动：提供 `CaptureViewportThumbnail()`、Viewmarks 失效标灰（`RefreshViewmarksValidity()`、`AddCurrentViewmark()`、`JumpToViewmarkById()`、`OpenViewmarksGallery()`）、单选查询（`GetSingleSelectedBlockId()`/`GetSingleSelectedConnId()`）与属性检查器回写（`UpdateBlockVisualFromInspector()` 等）。 |
| `modules/canvas_widgets/canvas_selection_nav.cc` | Selection Mode 键盘焦点导航（`FocusNextBlock()`、`FocusFarthestBlock()`、`FocusTopLeftBlock()`、`ToggleFocusedBlockSelection()`）、Movement Mode 键盘微调（`MoveSelectionBy()`）、模型层级树构建与跳转（`BuildHierarchyTreeNodes()`、`NavigateToHierarchyTarget()`），以及调用 L1 `ModelSerializer` 的工程读写（`SaveProjectFile()` 等）。 |

### 集群 4：连线拖拽/自愈/提交、吸附命中与鼠标/键盘状态机（13 文件）

**排查端点改接**：先确认 `HitTestSelectedWireEndpoint` 命中的是哪条线的哪一端，再看 `ResolveReattachHit`。移动和松手分别调用它，`hover_pin_` 仅供预览。若源端无法更换，检查 `ArePinsCompatible` 是否只排除了原线对固定输入的那一次占用；不要提前删除原线再做试接。

**跟一次子系统端口拖动**：按住 Alt 走 `BeginSubsystemPortMove`；`UpdateSubsystemPortMove` 在第一次改变前记录原路线，后续移动不覆盖快照。查“撤销后走线不一致”时，沿 `FinishSubsystemPortMove` 的 `kUpdatePins` 与 `CancelSubsystemPortMove` 两条路径核对，必须先还原端口再恢复原路线。可用 `test_canvas_ui --subsystem-port-move-only` 单跑。

**跟一次快捷插入**：`canvas_keyboard.cc` 用 `InsertionAnchor()` 定位，双击则由 `canvas_mouse_release.cc` 传入点击点。沿 `BeginQuickInsert` → `QuickInsertPopup::AcceptCurrent` → `canvas_widget.cc` 的选择回调排查。浮窗提交前先隐藏，因此是否可提交由一次性会话决定，不由控件可见性决定。

**跟一次注释编辑**：从 `canvas_inline_editor.cc` 的 `CommitInlineEdit()` 看编辑器类型。只有多行 Note 能提交工具条状态。查历史回放时看 `AnnotationTextCommand::Content::ApplyChanges()`，提交和撤销共用这份字段清单。添加、删除或成组移动不是正文编辑，不能在这里还原整页。

**跟一条 Alt 注释连线**：从 `canvas_mouse_press_primary.cc` 进入 `kLinkAnnotation`，移动只更新 `annotation_link_.pointer`，由 `DrawLayer4Previews` 绘制。查“为什么没生成”先看 `canvas_mouse_release.cc` 的实际落点，再看 `AddAnnotationConnector` 的目标和 ID 预检。查“撤销改了不该改的内容”看 `AnnotationLinkCommand`；取消、失焦、保存时则从 `CancelActiveDrag` 追踪，不应调用普通注释移动的提交分支。

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_widgets/canvas_hit_test.cc` | 完整逆 Z-Order 命中测试体系：`HitTestBadge()`、`ActiveResizeHandleBlock()` / `IsPointInResizeHandleZone()` / `HitTestResizeHandle()`、`HitTestSelectedWireEndpoint()`（过滤分支裁剪后的源端幽灵手柄）、`HitTestDanglingEndpoint()` / `HitTestDanglingSignal()`、`HitTestPin()`（含 `kNarrowBar` 外侧投影防误触）及线段/块/Area/注释拾取。 |
| `modules/canvas_widgets/canvas_snapping.cc` | 拖拽吸附与高级连线辅助：`ComputeBlockDragSnapping()`、`UpdateSplitAndPreconnectPreview()`、`CommitSplitOnWireIfActive()`（拖块压线自动切开串接 Splice）与 `CommitPreconnectIfActive()`（端口对齐预连接）。 |
| `modules/canvas_widgets/canvas_wiring_drag.cc` | 专业级连线规则与多域防护：`IsPinConnected()`、`EffectivePinDomain()`、`ArePinsCompatible()`（严防物理守恒口与控制信号口跨类误连）、`CollectCompatiblePortTargets()`（驱动 Blue Chevron `>` 与物理方块提示）、`FindBranchWireTarget()`（4 入口分支匹配），母线动态滑口管理（`CreateDynamicBusbarPin()`、`PruneOrphanBusbarPins()`、`ConnectPinToBusbarDynamicPort()`），以及手调线段时桥接 L0 `LocalOrthogonalRouter::MoveRouteSegment()` / `AsyncLocalRouter::MoveRouteSegment()`。排查撤销时，先看 `SegmentDragSession` 中由路由器返回的 ID 标记为 `touched` 的路线；不要从选区或同源关系推断哪些路线应当回滚。 |
| `modules/canvas_widgets/canvas_wiring_heal.cc` | 断线、悬空线与块拖拽/缩放收口：`MakeDanglingSignal()`、`CreateDanglingFromDrag()`、`DisconnectBoundaryWiresForShift()`（`Shift+拖拽` 断开边界线）、`CreateHealingPairsForDeletedBlock()` / `HealSignalPair()`（删中间块后一键线路自愈）、`FinishBlockDrag()`、`UpdateBlockResize()`、`FinishBlockResize()`。 |
| `modules/canvas_widgets/canvas_wiring_commit.cc` | 拖拽事务原子安全门：`CommitActiveDrag()`（拖拽中途按 `Undo`/`Redo`/`Delete` 前强制原子提交，防止状态撕裂）与 `CancelActiveDrag()`（按 `Esc` 或切换画布锁时无痕回滚全部临时几何与框选前选区）。 |
| `modules/canvas_widgets/canvas_mouse_press.cc` & `modules/canvas_widgets/canvas_mouse_press_primary.cc` | 鼠标按下总入口与主画布分发：优先短路拦截 Minimap、HUD、画布锁与 Palette 工具，随后在 `HandleMousePressPrimaryCanvas()` 中快照 `shiftAtPress`/`ctrlAtPress`，按精确优先级启动拖拽、连线、分支、缩放或框选；并维护空闲态光标反馈 `UpdateIdleCursor()`。 |
| `modules/canvas_widgets/canvas_mouse_move.cc` | 鼠标移动状态机：处理块拖拽吸附、线段平移、`Shift` 斜线拉点、实时框选更新、悬停名称延时与画布边缘自动滚屏（`UpdateEdgeScrollTimer()`、`OnEdgeScrollTick()`）。 |
| `modules/canvas_widgets/canvas_mouse_release.cc` | 鼠标释放收口与实时框选引擎：`UpdateRubberBandLiveSelection()`（按进入序维护多选参考对象 `marquee_enter_order_`，并在松手时依据命中结果决定提交编辑、触发 `kEmptyMarquee` 动作栏或恢复空闲态）。实时命中集合扣除仍在框内的旧成员，仅对新成员按距离平方、种类和 ID 排序。检查待定 L 形线时，别漏掉可能更靠近框选起点的第二段。 |
| `modules/canvas_widgets/canvas_keyboard.cc` | 键盘事件处理：接入 L1 `ShortcutRegistry` 与 Inline Editing Guard，实现 `M` 双模态切换、`Space` 四态导航 FSM、方向键微调/焦点跳转、旋转翻转（`Ctrl+R`/`Ctrl+I`）、全选/复制粘贴/删除与 `F10`/`F11` 单步调试。 |
| `modules/canvas_widgets/canvas_dnd_and_menu.cc` | 拖拽放置（接收元件库块模板与 `Zm` 缩放工具 MIME 数据）与上下文右键菜单（区分空白、单块、多选、信号线、Area 与 `Goto`/`From` 配对生成，支持 `Format -> Block Name` 三态与 `Create Subsystem`）。 |
| `modules/canvas_widgets/canvas_cursors.h` & `modules/canvas_widgets/canvas_cursors.cc` | 按当前 DPR 离屏绘制并缓存的自定义矢量光标工厂：`PaintbrushCursor()`（格式刷）、`HollowCircleCursor()`（悬空/端口）与 `ArrowPlusBoxCursor()`（动态加口），通过内部 `CursorCache` 避免重复构图。 |

### 集群 5：控制/电气预设场景与真实 1,338 块省级电网数据（5 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_widgets/canvas_presets.cc` | 通用场景装载底座与控制流预设：`InstallInitialRouter()`（建图前统一执行 5×5 尺寸钳制并同步等势网）、`ResetCanvasStateForLoad()`、`LoadTopology()`（对接 L0 `topology_generator`），以及 `LoadPresetParallelBundle()`、`LoadPresetCascade()`、`LoadPresetModelingShowcase()`。 |
| `modules/canvas_widgets/canvas_presets_electrical.cc` | 电力电子与电力系统预设套件（基于轻量表驱动 `PresetBlockSpec`/`PresetWireSpec`）：涵盖 `LoadPresetBoostConverter()`、`LoadPresetBoostClosedLoop()`（混合域闭环）、`LoadPresetThreePhaseAndIsolation()`、`LoadPresetIeee9BusWithFault()`（IEEE 9 节点故障）、`LoadPresetSubstation32Bay()`（32 间隔变电站）与 `LoadPresetDoubleBusbarWithCoupler()`（双母线分段/母联）。 |
| `modules/canvas_widgets/canvas_preset_real_grid.cc`、`modules/canvas_widgets/resources/presets/real_grid_1338.tsv` | 真实省级电网压测预设：`LoadPresetRealProvincialGrid1338()` 从随 `workbench_icons.qrc` 内嵌的 Qt 资源 `:/presets/real_grid_1338.tsv` 按需解析并缓存 `RealGridDataset`（`RealGridBlockSpec`、`RealGridPinSpec`、`RealGridEdgeSpec`），1:1 装配 **1,338 个功能块、3,650 个引脚、1,825 条物理线**，专门用于验证 Track C Mode 3 省级电网单线图排版与万级渲染交互。 |

### 集群 6：悬浮叠层套件、动作栏、内联改参与专项弹窗（7 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_widgets/canvas_overlays.h` | 集中声明画布浮层套件：`HintsMode`、`PaletteTool`、`QuickInsertChoice`、`QuickInsertPopup`、`HintsPanelWidget`、`EditorPaletteWidget`、`TraceNavBarWidget`、`FloatingActionBarWidget`、`ViewmarksGalleryWidget`、`BusElementPickerPopup`、`ShortcutsHelpDialog` 等。 |
| `modules/canvas_widgets/canvas_overlay_bars.cc` | 实现快捷插入浮窗 `QuickInsertPopup`（`470 × 290` 左右分栏，`PopulateCatalog()`、`OpenAt()`、`RefreshList()`、`AcceptCurrent()`，空白双击首选项为 `Create Annotation`，键入即时检索 `BlockRegistry::Search()`）。 |
| `modules/canvas_widgets/canvas_overlay_widgets.cc` | 实现 5 个核心悬浮控件：`HintsPanelWidget`（6 种交互模态自动切换，按 `?` 折叠并持久化到 `QSettings("localroute", "block_canvas")`：`LoadPersistedCollapse()`/`SavePersistedCollapse()`）、`EditorPaletteWidget`（左侧浮动工具条 + 底部画布锁 `SetCanvasLocked()`、`SetActiveTool()`）、`TraceNavBarWidget`（信号追踪导航条）、`FloatingActionBarWidget`（`28×28` 紧凑图标条 `Configure()`，220 ms 展开延时 + 200 ms 离场宽限）与 `EditTimeCardPopup`。 |
| `modules/canvas_widgets/canvas_overlay_dialogs.cc` | 实现 `ViewmarksGalleryWidget`（Personal / Model 双标签缩略图画廊：`ActiveList()`、`Populate()`）、`BusElementPickerPopup`（`Bus Selector` 点号层级搜索弹框 `OpenForBlock()`）与全矢量无 Emoji 的 `ShortcutsHelpDialog`。 |
| `modules/canvas_widgets/canvas_action_bar.cc` | 浮层排版避让与动作栏业务分发：`LayoutOverlayWidgets()`（在 `640×480` 小视口下保证胶囊、左侧 Palette、Minimap、Hints 与 HUD 零重叠）、`HasMultiSelectionBox()`、`ComputeSelectionWorldBounds()`、`AreHighlightedConnsSingleNet()`、`SyncActionBarOverlay()`、`HandleActionBarCommand()`、`SetHintsMode()` 与 `StartFormatPainter()`。 |
| `modules/canvas_widgets/canvas_inline_editor.cc` | 三级内联改参引擎：`SetSymbolEvaluator()`、`SetWorkspaceVariable()`、`BeginInlineEdit()`（块名/主参数/信号名/注释/端口标签）、`BeginQuickInsert()`、`CommitInlineEdit()`、`CancelInlineEdit()`、`ApplyTextEdit()` 与一键撑开块尺寸的 `FitSelectedBlocksToContent()`；未回车确认前框底淡黄 `#FFFBE6`，并右侧实时浮出表达式估值。 |
| `modules/canvas_widgets/canvas_dialogs_and_ports.cc` | 子系统边界端口交互与专项调试弹窗：`AddSubsystemEdgePort()`（`Alt+单击` 边缘加口）、`UpdateSubsystemPortMove()` / `FinishSubsystemPortMove()`（`Alt+拖拽` 沿四边移口并重排编号）、`ShowBreakpointsDialog()`、`StepDebugSimulation()`、`ShowViewmarksMenu()`、`OpenBusElementPicker()` 与 `AddBusSelectorOutputPin()`。 |

---

## 四、为什么这样设计？核心工程决策与红线落地

1. **生产头文件零测试钩子（P0-12 Freeze Gate）**：
   早期测试曾把 `StepSmoke*` 辅助方法直接塞进 `canvas_widget.h`，污染了生产接口。如今全部 41 个测试钩子已迁入 `tests/ui/canvas_test_peer.h` / `tests/ui/canvas_test_peer.cc`，生产类只保留一行 `friend struct CanvasTestPeer;`，并由 `scripts/check_repo_redlines.py` 强制 `hook_baseline = 0`，一经新增即报错。
2. **只读画布锁与全入口防逃逸**：
   `SetCanvasLocked(bool)` 不仅在鼠标按下入口拦截，还在拖拽中途立即调用 `CancelActiveDrag()` 回滚未提交操作，并阻断键盘删除、剪切粘贴、自动排版、内联编辑与属性检查器写入，同时保留缩放平移与点击查看，实现严格的只读保护。
3. **Qt 5.12.11 兼容细节贯穿桌面壳层**：
   - `main.cc` 用 `AA_EnableHighDpiScaling` + `AA_UseHighDpiPixmaps`（禁用 Qt 5.14+ `setHighDpiScaleFactorRoundingPolicy`）；
   - `ui_icons.cc` 不重复乘 DPR：Qt 5 已在调用引擎前缩放请求尺寸，返回时还会根据实际像素数标记 DPR。只测逻辑尺寸可能漏掉两者同时翻倍的问题；
   - 全模块鼠标/滚轮事件使用 `localPos()`/`posF()`，进入事件使用 `enterEvent(QEvent*)`，零 `QOpenGLWidget`。

---

## 五、常见踩坑与排错指南

1. **在 `CanvasWidget` 中修改了块或线拓扑，却忘了同步更新增量缓存或等势网**
   - 现象：界面上能看到新线，但鼠标点不中、或者通道分轨把同一物理母线拆散了。
   - 解决：拓扑变更后务必调用 `canvas_cache_ops.cc` 的 `UpdateRouteCacheForIds()` / `InvalidateConnectionNetCache()`，并在必要时同步等势网 ID 至底层路由器。
2. **往 `canvas_widget.h` 或 `main_window.h` 添加 `*ForTest()` 辅助函数**
   - 现象：本地编译能过，但 `scripts/check_repo_redlines.py` 会直接报 `P0-12 freeze gate` 失败。
   - 解决：所有白盒测试驱动方法统一写进 `tests/ui/canvas_test_peer.h` / `tests/ui/canvas_test_peer.cc`，通过已有的 `friend struct CanvasTestPeer;` 访问内部状态。
3. **新增左侧或顶部浮层控件，却未在 `LayoutOverlayWidgets()` 中参与避让**
   - 现象：在 `1920×1080` 大屏下看不出问题，但在 `640×480` 小窗口或 UI 回归测试中会与 Minimap、EditorPalette 或 HUD 重叠。
   - 解决：任何画布子浮层控件都必须在 `canvas_action_bar.cc` 的 `LayoutOverlayWidgets()` 中统一计算避让坐标。
4. **误把 `CanvasEditCommand::mergeWith()` 的 `id()` 用于非微调操作**
   - 现象：连续两次不同的移动或编辑被错误合并成一步撤销，导致 `Ctrl+Z` 一次撤飞两步。
   - 解决：`id() == 1001` 仅限 `payload_.mergeable_nudge == true` 的纯块键盘微调，其他命令一律返回 `-1` 禁止合并。

---

## 本章小结

`modules/canvas_widgets/` 与 `apps/canvas_app/main.cc` 是整个系统的集大成者：通过 6 个清晰的功能集群，它把 L0 的万级正交布线/自动排版、L1 的无头领域模型/热配置/序列化、L2 的六层高保真渲染与快捷键守卫组装成了一套完整、流畅、品牌中性的商业级 MBD 框图桌面工作台。理解了这 6 个集群的边界后，无论你想加一个新元件、调一种新交互手势、还是修一个浮层避让细节，都能在 10 秒内精准定位到唯一的目标 `.cc` 文件。

---

## 动手验证

1. **运行 L3/L4 UI 全量离屏交互与渲染回归测试**（覆盖交互状态机、Auto Arrange、电力系统预设与 Batch 1–4 渲染）：
   ```bash
   ctest --test-dir out-Release -R qt.ui_interactions --output-on-failure
   ```
2. **启动桌面工作台体验真实省级电网预设**：
   ```bash
   ./out-Release/apps/canvas_app/canvas_app --hidpi=on
   ```
   在菜单中切换到 `Real Provincial Grid (1338)` 预设，测试缩放平移、左下角鸟瞰窗（Minimap）、画布锁定与 `Ctrl+Shift+L` 自动排版。
3. **验证红线门禁零违规**：
   ```bash
   python3 scripts/check_repo_redlines.py
   ```

---

## 自测问题

<details>
<summary>1. 为什么 <code>apps/canvas_app/main.cc</code> 要在 <code>Fusion</code> 样式外再包一层 <code>WorkbenchProxyStyle</code>？</summary>

Qt 的 `Fusion` 样式默认启用 `QStyle::SH_ComboBox_Popup = 1`，会导致工具栏和检查器里的下拉框以向上居中弹出的方式覆盖原控件并容易产生错位。`WorkbenchProxyStyle::styleHint()` 对 `SH_ComboBox_Popup` 返回 `0`，强制下拉框以标准向下列表方式展开。
</details>

<details>
<summary>2. <code>canvas_mouse_press_primary.cc</code> 为什么必须在按下瞬间快照 <code>shiftAtPress</code> 与 <code>ctrlAtPress</code>，而不是在 <code>mouseMoveEvent</code> 里实时查修饰键？</summary>

因为同一个修饰键在“起手瞬间”和“拖拽途中”承担完全不同的语义：例如 `Shift` 起手拖拽块表示“断开关联信号线并移出（Disconnect & Move）”，而裸拖起手后在半途按住 `Shift` 表示“正交锁轴移动”。如果不快照按下瞬间的修饰键，拖到一半按下或松开 `Shift` 就会导致语义跳变。
</details>

<details>
<summary>3. 为什么 <code>CanvasEditCommand</code> 要专门提供一个 <code>PruneRoutes()</code> 方法？</summary>

在大规模场景（如 1,338 块省网或万级拓扑）中执行自动排版时，单次 `EditPayload` 会记录全图数千条折线的 `before_routes` 和 `after_routes`。如果连续自动排版多次，历史撤销命令会占用大量内存；当超过 `auto_layout_max_undo_snapshots` 上限时，调用 `PruneRoutes()` 释放旧快照的折线数组（保留块坐标，撤销时按需重布），兼顾撤销可用性与内存安全。
</details>

<details>
<summary>4. 为什么 <code>modules/canvas_widgets/</code> 里存在 <code>canvas_model.h</code>、<code>interaction_config.h</code>、<code>theme_tokens.h</code> 这几个只有十几行的头文件？</summary>

它们是 Strangler-Fig（绞杀榕）架构演进期的过渡转发头，把已经下沉到 L1 `modules/canvas_core/include/canvas/core/` 的真实类型和函数以 `using` 声明引入，既避免了上百处存量业务代码一次性大规模改名，又确保全仓只有一份唯一权威定义（Single Source of Truth）。
</details>
