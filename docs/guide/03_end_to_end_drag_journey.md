# 第 03 章：主线贯穿——一次模块拖拽的端到端旅程

## 本章你将弄懂什么

- 以一个具体的 **3 模块、2 连线** 场景为例，从鼠标按下、拖动、松手到屏幕重绘，端到端贯通整条调用链。
- 清楚识别 `canvas_widgets`、`canvas_interaction`、`canvas_core`、`localroute`（同步/异步双轨）与 `canvas_render` 在一次拖拽中各自扮演什么角色。
- 带着具体坐标数字走完一遍：吸附如何修正 `(dx, dy)`、同步/异步路由器如何更新空间网格并算出 Z 字新折线、6 层渲染管线如何把新画面画到屏幕上。
- 避开一个新人最容易踩的“断点陷阱”：分清桌面端 `CanvasWidget` 的 `DragKind::kMoveBlocks` 与无头模块 `canvas_interaction` 中 `MoveBlocksTool` 的关系。

## 1. 先搭建我们的具体实验场景（3 块 2 线）

纸上谈兵容易晕，我们先在脑海里（也可以在画布上）摆好一个最经典的 3 块 2 线串联拓扑，所有坐标都是世界坐标（单位：px），缩放 `zoom_ = 1.0`、平移 `pan_offset_ = (0, 0)`：

- **模块 1（`id = 1`，Source）**：矩形 `rect = {0, 80, 80, 140}`（宽 80、高 60），右侧输出引脚 `sp = 1` 位于归一化 `(1.0, 0.5)` → 世界坐标 **`(80, 110)`**，出线方向 `kRight`。
- **模块 2（`id = 2`，Gain，本次被拖动的模块）**：初始矩形 `rect = {200, 80, 280, 140}`，左侧输入引脚 `dp = 1` 位于 **`(200, 110)`**（`kLeft`），右侧输出引脚 `sp = 2` 位于 **`(280, 110)`**（`kRight`）。
- **模块 3（`id = 3`，Scope）**：矩形 `rect = {400, 80, 480, 140}`，左侧输入引脚 `dp = 1` 位于 **`(400, 110)`**（`kLeft`）。
- **连线 10（`id = 10`）**：模块 1 引脚 1 → 模块 2 引脚 1，初始路径为水平直线 `{(80, 110), (200, 110)}`。
- **连线 11（`id = 11`）**：模块 2 引脚 2 → 模块 3 引脚 1，初始路径为水平直线 `{(280, 110), (400, 110)}`。

**用户操作**：鼠标左键点中模块 2 中心 `(240, 110)`，向右下拖动到 `(260, 170)`（位移 `dx = +20, dy = +60`），然后松开左键。

## 2. 全局鸟瞰：一帧拖拽的跨层数据流

我们先用一张流程图看清一次拖拽在 L0–L4 各层之间的流转全貌：

```mermaid
flowchart TD
    Q["Qt 鼠标事件 (mousePress / mouseMove / mouseRelease)"] --> W["L3 canvas_widgets: CanvasWidget 状态机"]
    W -->|"坐标换算与吸附"| S["ComputeBlockDragSnapping / SnapEngine (L1 canvas_core)"]
    W -->|"RouteMode::kSync"| RS["L0 LocalOrthogonalRouter::MoveBlocksBatch + RerouteConnectors"]
    W -->|"RouteMode::kAsync"| RA["L0 AsyncLocalRouter::Move / Settle / Poll"]
    RS -->|"SolveOne + ChannelNudger"| C["更新 route_cache_ 与空间索引"]
    RA -->|"后台 Worker Run() -> Poll() 取回"| C
    W -->|"松手 FinishBlockDrag"| U["PushEditPayload 压入 Undo 栈 (CommandStack)"]
    C --> P["update() -> paintEvent() -> L2 RenderPipeline::RenderFrame()"]
    P --> L6["按序绘制 Layer 0..5 六层画面"]
```

再通过时序图，把**按下（Press）→ 拖动（Move）→ 松手（Release）→ 重绘（Paint）**四个节拍的精确函数调用串起来：

```mermaid
sequenceDiagram
    actor User as "用户"
    participant CW as "CanvasWidget (canvas_widgets)"
    participant Snap as "吸附引擎 (canvas_snapping / SnapEngine)"
    participant Router as "L0 路由器 (Sync / Async)"
    participant Pipe as "RenderPipeline (canvas_render)"

    User->>CW: "按下左键 (240, 110)"
    CW->>CW: "mousePressEvent() -> HandleMousePressPrimaryCanvas()"
    CW->>CW: "HitTestBlock() 命中块 2, 记录 drag_initial_rects_, 进入 kMoveBlocks"
    CW->>Pipe: "update() -> paintEvent() 刷新选中高亮"

    User->>CW: "拖动鼠标至 (260, 170)"
    CW->>CW: "mouseMoveEvent() 跨过 startDragDistance 阈值"
    CW->>Snap: "ComputeBlockDragSnapping(&dx, &dy)"
    Snap-->>CW: "返回修正后的 (+20, +60) 与 Smart Guides"
    alt "同步模式 (RouteMode::kSync)"
        CW->>Router: "MoveBlocksBatch({2, {220,140,300,200}})"
        CW->>Router: "RerouteConnectors({10, 11}, settled=false)"
        Router-->>CW: "返回重算后的连线 10 和 11"
    else "异步模式 (RouteMode::kAsync)"
        CW->>Router: "AsyncLocalRouter::Move(moves, {10, 11})"
        CW->>Router: "SafePollAsync() -> Poll() 取回就绪结果并启动 async_timer_"
    end
    CW->>CW: "UpdateRouteCacheForIds() + InvalidateMinimapCache()"
    CW->>Pipe: "update() -> paintEvent() -> RenderFrame()"
    Pipe-->>User: "6 层画布刷新显示新位置与 Z 字折线"

    User->>CW: "松开左键"
    CW->>CW: "mouseReleaseEvent() -> FinishBlockDrag()"
    CW->>Router: "RerouteConnectors(..., settled=true) 或 AsyncLocalRouter::Settle()"
    CW->>CW: "组装 EditPayload::Kind::kMoveBlocks -> PushEditPayload()"
    CW->>Pipe: "update() -> paintEvent() 清除引导线并呈现终态"
```

## 3. 第一拍：鼠标按下（Press）——命中、选区与捕获初态

当你在 `(240, 110)` 按下鼠标左键时，事件进入 `modules/canvas_widgets/canvas_mouse_press.cc` 中的 `CanvasWidget::mousePressEvent()`：

1. **前置清理与高优先级浮层拦截**：
   - 先调用 `CancelCameraAnimation()` 停掉可能正在进行的缩放/拟合动画，关闭悬浮弹窗，重置 `axis_lock_`、`shift_disconnect_performed_` 等拖拽子状态。
   - 依次检查 Layer 5 的诊断 HUD（`HudRect()`）和小地图（`MinimapRect()`）——如果点在浮层上，直接拦截消费，不会穿透到画布。
   - 随后交给 `CanvasWidget::HandleMousePressPrimaryCanvas()`（位于 `modules/canvas_widgets/canvas_mouse_press_primary.cc`）。
2. **命中模块 2 并建立拖拽快照**：
   - `HitTestBlock()` 经空间索引查到鼠标落在模块 2 的 `{200, 80, 280, 140}` 内。
   - 清空旧选区并将 `2` 加入 `selected_blocks_`，调用 `SetReferenceBlock(2)` 将其设为参考块。
   - 切换状态机：`drag_kind_ = DragKind::kMoveBlocks`，记录 `drag_start_world_ = (240, 110)`。
   - 把选中块的初始矩形存入 `drag_initial_rects_`：`{2 -> {200, 80, 280, 140}}`。
   - 调用 `CaptureInternalDragRoutes()`：如果框选了多个块，会把块组**内部**连线的旧折线记下来，拖拽时只做刚性平移而不重算（最小扰动原则）；本例只选了 1 个块，内部连线为空，连线 10 和 11 都属于外部边界线。
   - 最后调用 `UpdateViewportPriority()`、`SyncActionBarOverlay()` 和 `update()`，触发一次重绘显示蓝色选中框。

> **重要架构提示：桌面端 `CanvasWidget` 与 `modules/canvas_interaction` 的分工**
> 你可能会问：我在 `modules/canvas_interaction/src/selection_nav_tools.cc` 里也看到了 `IdleSelectTool` 和 `MoveBlocksTool`，它们和上面这段代码是什么关系？
> - `modules/canvas_interaction` 是一套**完全不依赖 `QtWidgets` 的无头交互状态机**（通过 `IInteractionHost` 解耦，由 `tests/interaction/canvas_test_driver.cc` 在 `test_canvas_interaction` 中全量验证），其中 `MoveBlocksTool::OnMouseMove()` 直接调用 `canvas::core::SnapEngine::ComputeSnap()`。
> - 在桌面程序 `canvas_app` 中，`CanvasWidget` 已经集成了 `canvas::interaction::ShortcutRegistry`（`shortcut_registry_`）做快捷键与内联编辑态隔离，但指针拖拽主循环目前仍运行在 `CanvasWidget` 自身的 `DragKind::kMoveBlocks` 状态机中（`canvas_mouse_*.cc` + `canvas_snapping.cc`）。
> - 因此，**调试桌面 `canvas_app` 拖拽时，断点请打在 `CanvasWidget::mouseMoveEvent()`；调试无头交互回归测试时，断点请打在 `MoveBlocksTool::OnMouseMove()`**。

## 4. 第二拍：鼠标拖动（Move）——吸附、坐标更新与同步/异步双轨路由

鼠标从 `(240, 110)` 滑到 `(260, 170)`，触发 `modules/canvas_widgets/canvas_mouse_move.cc` 中的 `CanvasWidget::mouseMoveEvent()`，进入 `drag_kind_ == DragKind::kMoveBlocks` 分支：

### 4.1 防误触死区与轴锁

- 先校验屏幕位移是否超过 `QApplication::startDragDistance()`，避免轻轻一点就误把模块拖歪。本例位移 `sqrt(20^2 + 60^2) ≈ 63.2 px`，顺利放行。
- 通过 `ScreenToWorld(pos)` 得到原始世界位移 `dx = +20.0, dy = +60.0`。如果用户按住 `Shift`，则触发 `axis_lock_` 锁定主轴（水平或垂直）。

### 4.2 四级智能吸附（`ComputeBlockDragSnapping()`）

紧接着调用 `modules/canvas_widgets/canvas_snapping.cc` 中的 `CanvasWidget::ComputeBlockDragSnapping(&dx, &dy, skip_guides)`（按住 `Alt` 时 `skip_guides = true` 跳过辅助线）：
- **Tier 1（最高优先级）**：端口直线对齐——遍历模块 2 的相邻连线（10 和 11），检查模块 2 引脚 `(220, 170)` / `(300, 170)` 与对端引脚 `y = 110` 的差值。这里 `|170 - 110| = 60 px`，远大于默认端口吸附容差 `port_alignment_tolerance_px`，不触发直线吸附。
- **Tier 2**：邻近模块外边缘与中心线 Smart Guides——查询周围 `±420 px` 内的模块 1 和模块 3，比较顶边、底边、中心线，本例同样未命中。
- **Tier 3 / 4**：若开启网格吸附则对齐网格。本例假设最终有效位移保持 `dx = +20.0, dy = +60.0`。

于是计算出模块 2 的新矩形：
- `moves = { {2, {220, 140, 300, 200}} }`
- 新的引脚世界坐标：输入口 `(220, 170)`，输出口 `(300, 170)`。
- `BoundaryDragConnectors()` 收集出所有一端在选区内、一端在选区外的连线：`boundary = {10, 11}`。

### 4.3 核心分流：同步路由 vs. 异步路由

接下来代码根据 `mode_` 分成两条路线——这也是为什么本引擎既能在小图上实现零延迟同步响应，又能在 10,000 块大图上保住 60 FPS：

#### 路线 A：同步模式（`RouteMode::kSync`）

1. **`LocalOrthogonalRouter::MoveBlocksBatch(moves)`**（`src/local_orthogonal_router.cc`）：
   - 校验新矩形合法性（`CheckBox()`、`index_.Check()`）。
   - 调用 `index_.Update(2, {220, 140, 300, 200})` 增量刷新二维空间网格 `SpatialGridIndex`，并更新 `blocks_.at(2).rect`。
   - 遍历模块 2 的邻接表 `adjacent_[2]`，把连线 10 和 11 标记为脏（`Mark()`）。注意：**绝不触碰任何其他无关连线**。
2. **`LocalOrthogonalRouter::RerouteConnectors({10, 11}, /*settled=*/false)`**：
   - 对连线 10 调用 `SolveOne()`：起点 `a = (80, 110)`（`kRight`），终点 `b = (220, 170)`（`kLeft`）。
   - 跳过第零优先级（`user_modified == false`）和第一优先级（只有终点动了，不是整线平移）。
   - 进入第二优先级 **Simple L/Z 轻量候选（`RouteMethod::kSimple`）**：起止都是水平引脚，先尝试中点 `mid_x = (80 + 220) / 2 = 150`，生成 3 段 Z 字折线：
     `{(80, 110), (150, 110), (150, 170), (220, 170)}`
   - `accept()` 用全局 `SpatialGridIndex` 复验三段折线：均远离模块 1（`r=80`）、模块 2（`l=220`）且满足 `buffer = 8.0` 净空与出线方向 → **微秒级命中，直接返回 `Status::kValid`！**（如果此时中间横着一个障碍块 4 挡住了 `x = 150`，`accept()` 会把块 4 加入 `required`，再进入 `LazyHananAStarSolver` 走 `RouteMethod::kNative` 绕障。）
   - 同理，连线 11（`(300, 170)` → `(400, 110)`）命中中点 `mid_x = 350`，产出：
     `{(300, 170), (350, 170), (350, 110), (400, 110)}`
   - 随后若 `enable_channel_nudging == true`，调用 `ApplyChannelNudging({10, 11}, /*full_graph=*/false, /*allow_detour=*/false)`：实时拖拽帧只做轻量局部等距分轨，绝不触发耗时的 A* 硬避让绕行。
3. **回刷画布缓存**：`UpdateRouteCacheForIds({10, 11})` 刷新 `route_cache_` 和 `route_spatial_index_`（用于后续 Hit-Test 与视口裁剪）。

#### 路线 B：异步模式（`RouteMode::kAsync`，大场景自动启用）

1. **`AsyncLocalRouter::Move(moves, {10, 11})`**（`src/async_local_router.cc`）：
   - 先在主线程副本 `model_` 上调用 `MoveBlocksBatch(moves)`，让画布上模块 2 的位置立刻跟手移动。
   - 加锁把位移合并写入 `edits_[2] = {220, 140, 300, 200}`（如果鼠标 1 秒触发 120 次事件，同一模块的位移会原地覆盖合并，不会积压队列），把 `{10, 11}` 合入 `gesture_` 与 `pending_`，调用 `Refresh()` 递增 `generation_` 并唤醒后台工作线程，整个过程亚毫秒级返回。
2. **后台线程 `AsyncLocalRouter::Run()`**：
   - 在独享的 `snapshot` 副本上重放 `edits_`，依次求解 `{10, 11}` 并写入 `ready_` 队列。若计算期间主线程又拖动了新帧导致 `generation_` 变化，旧代结果会被自动丢弃并回滚，绝不污染最新画面。
3. **主线程非阻塞取回**：
   - 拖拽帧末尾调用 `SafePollAsync(128, &updated)`（内部调用 `AsyncLocalRouter::Poll()`）尝试当场收割已算完的连线；若还没算完，确保 `async_timer_` 启动，下一帧定时轮询取回并刷新 `route_cache_`。

无论是同步还是异步，本帧最后都会执行 `InvalidateMinimapCache(true)`、`SyncActionBarOverlay()` 和 `update()`，向 Qt 排入重绘请求。

## 5. 第三拍：松手收口（Release）与 Undo 事务提交

当你在 `(260, 170)` 松开左键，Qt 调用 `modules/canvas_widgets/canvas_mouse_release.cc` 中的 `CanvasWidget::mouseReleaseEvent()`，进入 `drag_kind_ == DragKind::kMoveBlocks` 分支并调用 `CanvasWidget::FinishBlockDrag()`（位于 `modules/canvas_widgets/canvas_wiring_heal.cc`）：

1. **退出拖拽态**：重置 `drag_kind_ = DragKind::kNone`，清空 `active_guides_`（对齐虚线消失），恢复鼠标光标。
2. **收口路由（`settled = true`）**：
   - 同步模式下调用 `sync_router_->RerouteConnectors(BoundaryDragConnectors(), /*settled=*/true)`：松手后允许 `ChannelNudger` 在极窄拥挤走廊中执行不可分簇硬避让绕行，使最终布线更干净。
   - 异步模式下调用 `async_router_->Settle()` 并 `SafePollAsync()`，按需触发松手收口分轨。
3. **记录原子撤销命令（Undo/Redo）**：
   - 对比 `drag_initial_rects_` 与 `ActiveView().block(2).rect`，确认坐标确实移动了（`any_moved == true`）。
   - 构造 `EditPayload`（`EditPayload::Kind::kMoveBlocks`），打包：
     - `before_rects`：`{2 -> {200, 80, 280, 140}}`
     - `after_rects`：`{2 -> {220, 140, 300, 200}}`
     - `before_routes` 与 `after_routes`（仅收集非 `Status::kPending` 的完整折线）
   - 调用 `PushEditPayload(std::move(move_cmd), "Move Blocks")` 压入命令栈（底层对应 `canvas::core::CommandStack`，上限 101 步）。你此时按 `Ctrl+Z`，模块 2 和两条线会原子回退到拖动前的精确状态。

## 6. 第四拍：6 层渲染管线重绘（Repaint）

`update()` 触发 Qt 绘制事件 `CanvasWidget::paintEvent()`（位于 `modules/canvas_widgets/canvas_render_pipeline_host.cc`）：

1. **组装只读渲染快照**：调用 `SyncCameraState()` 同步 `ViewportCamera`，把 `blocks`、`conns`、`routes`、`canvas_model_`、`camera_`、`theme_config_`、`interaction_config_` 打包进 `canvas::render::RenderSceneSnapshot`。
2. **驱动 6 层管线**：调用 `render_pipeline_.RenderFrame(painter, scene)`（实现位于 `modules/canvas_render/src/render_pipeline.cc`）。`RenderPipeline` 早在 `CanvasWidget::InitRenderPipeline()` 中按 `LayerIndex()` 升序注册好了 6 层 Pass，逐层 `painter.save()` → `pass->Render()` → `painter.restore()`：

| 层级 | Pass 名称（宿主装配） | 坐标系 | 本例中具体画了什么 |
| :---: | :--- | :---: | :--- |
| **Layer 0** | `GridBackgroundPass` | 屏幕/世界 | 浅色画布底色与缩放自适应背景点阵/网格 |
| **Layer 1** | `CanvasAreaPass` (`DrawLayer1Areas`) | 世界坐标 | Area 分区框（若画布锁定则叠加半透明灰罩） |
| **Layer 2** | `CanvasSignalPass` (`DrawLayer2Signals`) | 世界坐标 | 刚刚算出的两条 Z 字折线（连线 10 和 11）、终点实心箭头、Tunnel 交叉间隙与同源焊点 |
| **Layer 3** | `CanvasBlockPass` (`DrawLayer3BlocksAndAnnotations`) | 世界坐标 | 模块 1、新位置的模块 2（带蓝色选中外框与 8 个手柄）和模块 3 的本体与矢量符号 |
| **Layer 4** | `CanvasPreviewPass` (`DrawLayer4Previews`) | 世界坐标 | 拖拽中实时绘制 Smart Guides 绿色/蓝色对齐引导线（松手后已清空） |
| **Layer 5** | `CanvasScreenOverlayPass` (`DrawLayer5ScreenOverlays` + `DrawHud`) | 屏幕 DIP | 选区胶囊、悬浮操作栏、小地图与右上角性能诊断 HUD（显示本次 `route_time_ms_`） |

至此，一次看似简单的“拖动模块 2”，就完整走完了从 Qt 硬件事件到 L0 几何计算、再到 L2 像素落盘的闭环。

## 本章小结

- **四拍节奏**：Press（命中+快照）→ Move（吸附+局部增量路由+刷新缓存）→ Release（`settled=true` 收口+Undo 入栈）→ Paint（`RenderSceneSnapshot` 驱动 6 层 `RenderPipeline`）。
- **两大性能秘密**：一是只重算 `BoundaryDragConnectors()` 边界线（框选内部线靠 `RestoreInternalDragRoutes()` 刚性平移，无关线绝对静止）；二是实时拖拽帧（`settled=false`）保持轻量，把重型分轨绕行留到松手收口，大场景更通过 `AsyncLocalRouter` 将计算彻底剥离出 UI 主线程。
- **调试不迷路**：桌面程序 `canvas_app` 的拖拽断点打在 `CanvasWidget::mouseMoveEvent()`，无头单测 `test_canvas_interaction` 的拖拽断点打在 `MoveBlocksTool::OnMouseMove()`。

## 动手验证

1. 打开 `canvas_app`（或加载默认预设），按 `F3` 或在视图菜单开启右上角诊断 HUD，拖动任意一个模块，观察 HUD 中路由耗时（ms）和同步/异步模式切换的变化。
2. 在调试器中分别给 `CanvasWidget::mouseMoveEvent()`（`modules/canvas_widgets/canvas_mouse_move.cc`）和 `LocalOrthogonalRouter::SolveOne()`（`src/local_orthogonal_router.cc`）打断点，拖动一个带 2 条连线的模块，确认 `SolveOne()` 确实只被调用了 2 次，且在无障碍时命中的是 `RouteMethod::kSimple`。
3. 拖动该模块后再按一次 `Ctrl+Z`，在 `CanvasWidget::FinishBlockDrag()` 附近确认 `EditPayload::Kind::kMoveBlocks` 记录了完整的 `before_rects` / `after_rects`。

## 自测问题

<details>
<summary>1. 为什么拖动过程中 `CanvasWidget::mouseMoveEvent()` 传入 `RerouteConnectors(boundary)`（即 `settled = false`），而松手时 `FinishBlockDrag()` 要再传一次 `settled = true`？</summary>

实时拖拽帧（`settled = false`）以保帧率为第一目标，跳过不可分簇的 A* 硬避让绕行等重操作；松手收口（`settled = true`）只执行一次，此时允许 `ChannelNudger` 对极窄重叠通道执行完整绕行与收口分轨，兼顾交互流畅度与最终布线质量。

</details>

<details>
<summary>2. 如果我同时框选了模块 1 和模块 2 一起拖动，连线 10（1→2）和连线 11（2→3）分别会怎么处理？</summary>

连线 10 的起止模块都在选区内，属于内部连线：按下时 `CaptureInternalDragRoutes()` 会保存它的旧折线，拖动时由 `RestoreInternalDragRoutes(dx, dy)` 直接做刚性平移，不走重布；连线 11 一端在选区内、一端在选区外，会进入 `BoundaryDragConnectors()` 交给路由器实时重算。

</details>

<details>
<summary>3. 在异步模式下，如果用户快速来回甩动鼠标，后台线程算出一半的旧路径会不会覆盖到最新画面上？</summary>

不会。每次主线程调用 `AsyncLocalRouter::Move()` 都会合并位移到 `edits_` 并通过 `Refresh()` 递增 `generation_`。主线程 `Poll()` 会严格校验 `ready_generation_ == generation_`，任何滞后的旧代结果都会被丢弃，后台线程也会在重放新操作前将未消费的旧结果回滚为先前的合法路径快照。

</details>

<details>
<summary>4. 为什么 `RenderPipeline::RenderFrame()` 要把连线（Layer 2）画在模块（Layer 3）下面，而把引导线（Layer 4）画在模块上面？</summary>

连线画在模块下方可以保证连线端点干净地藏在模块边框与端口符号之下，不会盖住模块文字或外框；而 Smart Guides 对齐引导线与拖拽预览必须浮在模块上方（Layer 4）才能被用户清晰看见；HUD 和小地图则放在不受缩放平移影响的屏幕空间（Layer 5）。

</details>
