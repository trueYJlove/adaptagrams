# Local Orthogonal Router 架构设计与 API 接入说明

本文档对应仓库精简后的纯 C++17 正交布线引擎（命名空间 `localroute`），遵循 Google C++ Style Guide（仓库根目录 `.clang-format` 采用 `BasedOnStyle: Google`），涵盖整体分层架构、核心算法原理、线程模型、配置参数说明及 C++ / GUI 接入范例。

> **配套设计文档导航**：商业画布 UI、视觉、快捷键状态机与外置校准参数权威行为规格见 [docs/specs/canvas_ui_spec.md](specs/canvas_ui_spec.md)；分层自动排版（Auto Arrange V3）权威行为规格见 [docs/specs/auto_arrange_spec.md](specs/auto_arrange_spec.md)；电气无向图与混合域自动排版规格见 [docs/specs/electrical_hybrid_layout_spec.md](specs/electrical_hybrid_layout_spec.md)；电力母线单线图（SLD）架构规格见 [docs/specs/busbar_sld_architecture_spec.md](specs/busbar_sld_architecture_spec.md)；关键技术选型与重大行为取舍决策记录见 [docs/adr/](adr/)。

## 1. 设计目标、核心原则与工程契约

本引擎面向大规模电气拓扑与框图建模软件，针对 **1,000 ~ 10,000+ 模块、2,000 ~ 20,000+ 连线** 的交互式编辑场景设计，以专业框图编辑器的四大核心交互/布线原则作为长期架构准绳：

1. **最小扰动原则（Minimum Disturbance）**：智能布线的首要目标不是每次都重算全局最短路，而是**尽可能少地打扰已有布局**——拖动模块时非关联连线保持绝对静止；框选多块移动时内部拓扑刚性平移，仅外部连线重算；用户手动调整过的线段（`Route::user_modified = true`）在后续移动与分轨中应尽量保留，且模块层级遵循所见即所得（拖拽不临时置顶）。
2. **交互态与整理态严格分层**：高频交互拖拽追求亚毫秒级响应与低扰动（保持 `occupied_wires = nullptr`）；只有在用户显式触发 `AutoRouteConnectors`（`整理选中线 (Auto-route)`）或全图整理时，才执行更彻底的避障、拥挤分流（`wire_overlap_penalty`）与通道分轨。
3. **同源分线与动态焊点（Branching & Solder Joints）**：同一源引脚 `(src, sp)` 扇出的多条连线在视觉上共享主干并在分叉处以实心焊点（`ComputeSolderJoints`）明确标识连通；不同源连线的正交交叉默认通过无白底透明渐变断口（`CrossStyle::kTunnel`），亦支持切换为跳线弧（`CrossStyle::kHop`），清晰区分“跨过不连通”。
4. **可预测的避障与直线保持（Orthogonal Avoidance & Preserve Straightness）**：常规连线保持严格正交避障与引脚出线方向约束；当拖动单模块使端口近似对齐时提供直线吸附（Smart Guides），保持无拐直线；当模块重叠无法避障时提供不反转引脚方向的确定性外环兜底。

在此原则之上，工程实现严格恪守以下四条底层契约：

1. **零外部依赖、纯 C++17**：核心静态库 `local_router` 仅依赖 C++17 标准库与 `Threads::Threads`，无 `libavoid` 或任何第三方库依赖，跨平台支持 Windows（MSVC / Clang）与 Linux（GCC / Clang）。
2. **严格“移模块压线，线不动”**：拖动或编辑模块时**仅重算与移动模块直接相连的连线**，其余非关联连线保持绝对静止（允许临时穿模），不维护全局线段索引，从根本上避免无关连线跳变与拖动帧率抖动。
3. **严格全局几何复验**：所有候选路径（包括快路径复用、L/Z 候选与 A* 输出）均需通过基于完整 `SpatialGridIndex` 的全局碰撞、正交性、缓冲净空与引脚出线方向复验，绝不将漏障或退化直连误报为 `Status::kValid`。
4. **UI 线程与计算解耦**：同时提供同步批量接口（`LocalOrthogonalRouter`）与非阻塞异步会话接口（`AsyncLocalRouter`），后者将异步求解和波次分轨放在后台，前台每次按更新条数限量取回。拖动代理基准仅计一次提交和取回，不包含后台收敛、缓存或绘制，不是单帧时限保证。

## 2. 模块分层与文件职责

仓库按严格的五层有向无环图（DAG）组织，底层不得反向依赖上层（由 `scripts/check_repo_redlines.py` 自动门禁校验）：

- **L0 纯 C++ 路由与自动排版内核**（`include/localroute/`、`src/`）：零 Qt 依赖。提供增量局部正交路由、通道微调、控制流分层自动排版、电气物理网表（Track A 梯形骨架 / Track B PivotMDS + 2D VPSC）与混合域布局、以及母线 SLD 单线图引擎（Track C）。
- **L1 画布领域模型与配置层**（`modules/canvas_core/`）：仅依赖 `Qt5::Core` + `local_router`。承载画布状态、主题与交互配置（`ThemeConfig`/`InteractionConfig`）、快捷键注册表（`ShortcutRegistry`）、序列化与项目加载。
- **L2 渲染基础组件层**（`modules/canvas_render/`）：依赖 `Qt5::Gui` + L1。提供视口相机、`RenderPipeline` 管线骨架、单源视觉公式、矢量符号绘制器与跨越隧道数学。
- **L3 Qt 工作台控件**（`modules/canvas_widgets/`）：依赖 L0、L1、L2 与 `Qt5::Widgets`、`Qt5::Svg`。提供 `CanvasWidget`、主窗口、停靠面板、撤销栈与内置演示场景。`CanvasWidget` 围绕 5 个正交状态宿主组织内部状态（[`CanvasSceneState`](../modules/canvas_widgets/canvas_scene_state.h) 管辖多页会话/路由缓存/视觉开关，[`CanvasRenderState`](../modules/canvas_widgets/canvas_render_state.h) 管辖信号桶缓冲/鸟瞰图缓存/通用 `SceneBackdropCache`/相机动画/诊断指标，[`CanvasInteractionState`](../modules/canvas_widgets/canvas_interaction_state.h) 管辖选区/拖拽/连线/指针状态，[`CanvasOverlayHost`](../modules/canvas_widgets/canvas_overlay_host.h) 管辖内联编辑器与浮层控件，[`ActiveGesture`](../modules/canvas_widgets/canvas_widget.h) `std::variant` 管辖互斥拖拽会话（各会话结构体定义于 [`canvas_widget_types.h`](../modules/canvas_widgets/canvas_widget_types.h)）），主类仅保留 37 个核心协调字段；所有对外交互逻辑继续保持公开接口零破坏。工作台 SVG 图标统一经 `MakeUiIcon()` 创建；Qt 5 负责逻辑尺寸与设备像素的转换，`UiSvgIconEngine` 按收到的像素尺寸渲染。画布的可见线段缓存保存几何、端帽标记、渲染分桶和网络键（`net_key`）；交叉检测按网络键排除同网线段。
- **L4 桌面入口**（`apps/canvas_app/`）：链接 L3；Windows 另链接 `Qt5::WinMain`。生产目标不得引用 `tests/`。构建 `canvas_app` 时按内容同步程序旁的两份默认 JSON，不依赖可执行文件重新链接。显式 `--config-dir` 优先。

主窗口的工程打开与保存快捷键由文件菜单的 `QAction` 独占注册，工具栏点击复用同一槽函数。属性检查器按触发控件增量提交当前模型并记录字段级差异，在切换标签页或同页切换选中对象时先提交聚焦且已修改的文本，与内联编辑器共用 `CanvasBlockState::SetMainParameter()`（Goto/From 同步更新匹配 `tag`，转换或推导共用页内作用域 `EffectiveTag()`）。

信号标记命令与标签/折点/注释编辑均采用字段级增量回放（`EditPayload` 内部以 `CopyableBox<BlockVisualDelta>` 按需携带块视觉差异，并以类型化 `Detail` `std::variant` 独占承载 `AnnotationDelta`、`LabelEdit`、`SignalFlagChanges`、`DiagramChanges`、`TextEditPayload` 与 `CopyableBox<AutoArrangePayload>`，由 `MakeAnnotationDelta()` / `MakeLabelEdit()` / `MakeSignalFlags()` / `MakeDiagramChanges()` / `MakeTextEdit()` / `MakeAutoArrange()` 原地构造并统一通过 `CanvasEditCommand` 入栈），避免整页快照覆盖并发状态；拓扑命令在移除连线时转移信号记录所有权，子系统分组先核对两页 ID 上界并通过 `BuildPinsForCounts` 在子页独立完成构建后再开启父页撤销宏。

手势交互按 `DragKind` 独占隔离状态，各独占拖拽会话（`AnnotationLinkSession`、`VertexDragSession`、`SegmentDragSession`、`SubsystemPortMoveSession`、`ReattachEndpointSession`、`ResizeBlockSession`、`HudDragSession`、`MarqueeSession`、`AreaDragSession`、`AnnotationMoveSession` 与 `EditPayload::LabelEdit`）统一收纳于 `CanvasWidget::ActiveGesture`（`std::variant`）中，所有切换页面或关闭文档入口在克隆快照前统一执行 `FinishPendingEdits()`，确保未提交预览不会静默写入页面快照。

工程持久化统一由 L1 `PageIdCounters::CanAllocate`、序列化格式校验及无缓冲 `QSaveFile` 写盘保证，自动排版在选区避障后通过只读 `LocalOrthogonalRouter::CheckLayoutUpdates` 预检几何，仅当实际产生文档变化时才裁剪历史或写入撤销栈（保留未变化时的保存点与重做分支）。

测试构建用 CMake 导出各生产目标的直接链接、接口链接与源文件清单。CTest 的 `repo.redlines` 校验上述允许边和源码；单配置 Ninja 还通过 `repo.compiled_layers` 逐个匹配当前构建图中的生产对象与有效依赖记录（含自动生成的翻译单元），再检查传递头文件。缺失或过期的对象记录不能由同目标的其他对象替代，须先构建全部生产目标。其他生成器不提供这项编译依赖检查。

完整的逐文件职责索引与模块导航见 [`docs/guide/18_file_index.md`](guide/18_file_index.md) 与 [`docs/guide/00_index.md`](guide/00_index.md)。

## 3. 核心算法与机制详解

**统一排版预算**：信号、电气和混合域都以 `LayoutConfig::max_total_nodes_budget` 为本次请求的硬上限。可移动模块、各层 Area 代理和跨层虚节点共享预算；锁定模块只作为障碍物。超限时返回 `skipped_due_to_budget`，不返回可应用的局部结果。混合域先为物理区、停靠激励和控制区预留真实节点，剩余预算才可供各控制分量使用；可选质量检查只在最终合图上执行。详见[自动排版规格](specs/auto_arrange_spec.md)。

**排版提交边界**：同步与异步入口共享 `ApplyLayeredLayoutAndFallback(..., require_valid)`。若保护列表中的任一连线未在本批完成或最终状态不是 `kValid`，本次修改回滚并返回空列表，不向后台发布差量。默认保护列表为空，仍允许正常的仅显示结果。局部排版保护原本有效的跨可动集连线，先试原候选，必要时有限次整体平移；Track C 在装箱前分离独立岛重叠，并检查非对向单出口的端部净空。详见[排版规格](specs/auto_arrange_spec.md)和[单线图规格](specs/busbar_sld_architecture_spec.md)。

**短折线对齐**：四向 BK 平衡后，普通控制图的相邻端口与跨层通道可能只差几个世界坐标单位。分轨前按层内净空试移真实模块及其中心线直连组，仍由原走廊路由生成精确端点；不在绘制阶段隐藏短竖段。范围与跳过条件见[自动排版规格](specs/auto_arrange_spec.md)。

### 3.1 二维空间网格索引（`SpatialGrid<Item>`）

* **网格映射**：按 `Config::cell`（默认 `256.0`）使用 `std::floor(x / cell_)` 将二维坐标映射到整数格坐标，将 `(int32_t x, int32_t y)` 打包为 `uint64_t` 键，正确支持负坐标。
* **增量更新**：`Update(id, new_rect, allow_overflow = false)` 始终刷新精确包围盒；当新旧矩形覆盖的网格区间不变时直接原地刷新并跳过网格桶搬移，并完整支持普通网格桶与 `overflow_` 超大块桶（`GetRange(a).Count() > 1024`）之间的双向迁移。
* **内部单元免哈希优化与联合窄条查询**：`Query(area)` 遍历查询矩形覆盖的网格时，仅对边界格元素执行精确相交判断 `boxes_.at(id).Intersects(area)`；完全落入查询框内部的网格直接批量拷贝，最后排序去重。补充 `QueryUnion(areas)` 对多窄条矩形跨格键做单次去重合并，供分轨阶段规避长线二维外包框膨胀。即使某矩形触发全表扫描，也必须校验其余矩形，输入顺序不得掩盖无效坐标。
* **并发只读安全**：`Query()` 与 `QueryUnion()` 均为严格无副作用的 `const` 方法（不在实例内维护可变 `queryStamp`），支持 `RouteAllParallel()` 多线程并发只读查询。

### 3.2 多级路由管线（`LocalOrthogonalRouter::SolveOne`）

对每一条待求连线，按成本由低到高依次经过 4 个阶段，候选路线由 `accept()` 统一复验方向、直入段、同线自交和全局障碍：

`HasOrthoSelfContact` 对简化后的正交段采用闭区间检查，禁止同一条线的非相邻段穿越、相切或重叠。普通短线直接比较；超过 128 点的开放折线全检按横坐标扫描，复杂度为 $O(n \log n)$，同坐标先加入水平段，再查垂直段，最后移除水平段。已有闭合路径仅允许首尾在共同端点相接。单段分轨只需将移动段和两条邻段与同线其余非相邻段比较，耗时 $O(n)$，障碍查询仍限三段。

1. **前置退化检测与窄缝自适应放行**：
   * 起止引脚重合 → 标记 `Outcome::kCoincidentPins`、`Status::kFailed`；
   * 仅当起点或终点引脚埋入**第三方模块本体矩形 `rect.Inside(end)`** 内部时标记 `Outcome::kBuriedPin`、`Status::kDisplayOnly`；
   * 若引脚位于第三方模块 `2 * buffer` 膨胀净空缝隙中（`gap < 2 * cfg.buffer` 且未进入本体矩形），不直接弃算或落入 `[buffer, 2 * buffer)` 封闭死区，而是将对应起止端点与近距第三方障碍的有效缓冲通过 `PinchedBuffer(gap, cfg.buffer)` 统一收缩至 `std::clamp(gap * 0.5 - 0.5, 0.0, cfg.buffer)`（无方向距离口径：包含位于端口侧后方但距引脚 `< 2 * cfg.buffer` 的第三方障碍；`LazyHananAStarSolver`、`SolveOne::accept()`、`ValidateAndSimplifyRoute()` 与 `ValidateNudgedMiddleSegment()` 均通过共享 `ComputeFacingTerminalTuning` / `PinchedBuffer` 同步），允许从窄缝正常出线并执行完整 A* 避障；正对起止块自身基于正交轴投影重叠校验的 `FacingBlockGap(..., cfg.buffer)` 计算窄缝收缩（仅当 `gap > 2 * kMinPinchedBuf && gap < 2 * cfg.buffer` 时平滑收紧，非正对或大幅错开返回 `0.0` 并保持完整 `buffer` 与 `min_dst_stub`），且窄缝契约不变（`g = 4 px` 为 `Status::kDisplayOnly`，`g >= 8 px` 为 `Status::kValid`）。当启用 `Config::min_dst_stub > 0.0`（如 `canvas_widgets` 默认 `16.0 px` 避让入线实心箭头）时，`SolveOne` 先采集第三方障碍最小 `FrontGap`、调用 `ComputeFacingTerminalTuning` 计算实际 `eff_min_dst_stub`，再据此启用 `FrontGap` 与 `StubAwareObstacleBuffer`（`kMinStubObstacleClearance = 2.0`）：正前方缝隙 `< eff_min_dst_stub + 2.0` 才判定该入线方向走不通（消除 `10 ~ 17.9 px` 正对窄缝下误判 `kBuriedPin`；若 `dp.dirs` 全部正前方受阻，先尝试直连 2 点直线路径 `{a, b}`，仍不通再退回 `Outcome::kBuriedPin` / `Status::kDisplayOnly`）；缝隙在 `[eff_min_dst_stub + 2.0, eff_min_dst_stub + buffer)` 内按 `min(buf, fg - eff_min_dst_stub)` 收缩第三方障碍缓冲，同时对多方向引脚中单一方向极近障（`room < 2.0`）以 `max_safe = max(0.0, min(fg, RectPointGap(r, a)) - 0.5)` 封顶防反向膨胀吞没 `a/b`，保留其余合法入线方向并维护 `>= eff_min_dst_stub` 直入段。
   * **Simple L/Z 快速候选重排与去重**：`SolveOne()` 在水平与垂直方向的 Z 候选坐标尝试中采用栈上 `tried[6]`（容差 `1e-6`）去重以减少冗余空间查询，并固定按“中点 → `pin_stub` → `min_dst_stub` → `buffer`”顺序尝试，确保 `pin_stub` 充裕时不被更短的 `min_dst_stub` 抢占。
2. **轻量快路径与手动路径锁定（`Config::fast_paths` / `Route::user_modified`）**：
   * **第零优先级 — 手调路径保留（`user_modified == true`）**：当用户通过 `MoveRouteSegment()` 手动调整过连线线段后，在后续关联模块拖动（含松手 `settled = true`）时优先尝试整线平移与**端点正交修补复用（`RouteMethod::kReuse`）**（其中 3 点 L 线直接重算唯一正交拐点，并在验收前经 `SimplifyOrthoPoints` 消除共线冗余点与 180° 自重叠回折），通过 `accept()` 复验即保留 `user_modified = true` 与手调中段（不再被 `Simple` L/Z 强行覆盖）；仅当复用候选因自交、撞障、方向或直入段不合法而无法通过复验时，才回退常规求解并自动清除 `user_modified`。
   * **第一优先级 — 整线平移复用（`RouteMethod::kReuse`）**：当起止端点位移量 `(dx, dy)` 在 `1e-6` 容差内一致（典型为框选批量拖动内部连线）时，整条旧折线平移后直接复验，命中即微秒级返回。
   * **第二优先级 — L / Z 轻量候选（`RouteMethod::kSimple`）**：优先尝试 2 段 L 型折线及中点/缓冲边界对齐的 3 段 Z 型折线并复验；只要拖动后存在无障碍的简洁 2/3 段通路，折线会立即自动收直，彻底消除旧中段残留导致的 4 拐回折尾巴。在显式整理（`AutoRouteConnectors`）模式下，会跳过 `kReuse` 并检查候选是否与 `occupied_wires` 重叠，避免快路径强挤拥挤缝隙。
   * **第三优先级 — 端点修补复用（`RouteMethod::kReuse`）**：仅当 `Simple` 被障碍物阻挡无法通过且旧路径 `points.size() >= 3` 时，保持原折线中段不变，仅正交修正首尾拐点衔接新引脚位置并复验。
3. **局部窗口迭代补障 + 求解器调用（`RouteMethod::kNative`）**：
   * 初始窗口取起止点包围盒外扩 `padding + buffer`，随后每轮重试按 `padding * 2^attempt` 扩张（最多 `retries` 轮）。
   * 若窗口内障碍数超过 `budget`（默认 `120`），优先保留 `required` 集合（起止模块 + 前序轮次实际碰撞到的第三方模块），其余按到起止线段垂直距离用 `std::nth_element` 截断保留最近的障碍物。
   * 求解器返回候选折线后，`accept()` 逐段回查**完整全局 `SpatialGridIndex`**；若发生碰撞，将命中的实际障碍物写入 `required` 并进入下一轮重试。当某轮失败且 `out.outcome != Outcome::kCollision`（如截断窗口 A* 步数耗尽），若本轮截断后障碍集 `ids` 与上一轮完全一致（`attempt > 0`），或满足 `window_capped && attempt >= 1`，立即早停退出，消除截断窗口下的无效倍增重试。
   * `SolveOne` 在强制整理且 `wire_overlap_penalty > 0` 时预先采集一次占用线段，供简单候选和后续各轮求解共用。分轨绕行传入非空 `hard_avoid` 时优先执行硬避让，不依赖软惩罚开关。
   * 批量整理入口 `AutoRouteConnectors()` 在 `< 64` 串行与 `>= 64` 并发（`std::atomic<size_t>` + `std::async` 仅对只读图与 `SolveOne` 并发计算）下采用统一的快照两段式语义：均先基于同一清空快照完成全部 `SolveOne` 求解，再在主线程按有序 `changed` 列表统一执行 `Publish()` 与 `ApplyChannelNudging()`，确保跨 `64` 阈值无拥塞语义跳变。
4. **确定性外环兜底降级（`MakeOuterLoopFallback`）**：
   * 若出现引脚埋入（`Outcome::kBuriedPin`）、重试耗尽或超出障碍预算（`Outcome::kObstacleBudget` / `Outcome::kCollision`），保留 `Status::kDisplayOnly` 语义（绝不伪装为 `Status::kValid`），并按模块是否重叠严格分支：
     * **贴边顺向对齐**：`a == b` 或起止方向相对且顺向对齐（如 `Right -> Left` 且 `a.y == b.y && b.x >= a.x`）时直接返回 2 点短连线 `{a, b}`，无多余绕线；
     * **非重叠场景严格收紧（`!src.rect.Pad(cfg.buffer).Intersects(dst.rect.Pad(cfg.buffer))`）**：回退为紧凑的 2/3 段正交 L/Z 折线（`CompactFallback`），绝不因第三方遮挡或超预算生成跨大范围画布的外环；
     * **起止模块重叠 / 紧贴越界外环（`src.rect.Pad(cfg.buffer).Intersects(dst.rect.Pad(cfg.buffer))`）**：基于起止模块联合外包围盒 `U = union(src.rect, dst.rect)` 外扩 `margin = max(buffer * 2.5, 20.0)`，从 `sp.dirs` 沿外侧延伸、从 `dp.dirs` 逆向绕外侧进线，比较上下/左右外侧横梁到起止中心线的距离并择近（等距优先上方/左侧），生成严格满足 `sp.dirs` 与 `dp.dirs` 的干净 6 点 5 段外环（正交或同向组合对称简化）。

### 3.3 默认求解器：`LazyHananAStarSolver`

终点入口表有序且定长：每个方向最多保留最近和最远各一个合法转折，先按方向枚举，再由近到远。唯一方向的强制直入段依赖该顺序，不能用按总代价排序的候选替换它。测试 `local.NativeRouteKeepsEntryClear` 覆盖全部非空方向组合。

`LazyHananAStarSolver()` 返回的实现摒弃了传统全局可见性图指针链表，采用纯连续数组与线程局部工作区复用，核心流程如下：

1. **非均匀正交坐标离散化**：
   * 收集起止引脚精确坐标、所有局部障碍物按动态有效缓冲膨胀后的边界 `rect.Pad(eff_buf)` 及外围逃逸环，排序去重并保护引脚坐标不漂移。
   * 当坐标数 `< 200` 时，按空隙宽度优先向大通道注入中点（上限 `240`），使路径自然走通道中央而非紧贴模块边缘。
2. **微秒级二维阻塞位图（`edge_h` / `edge_v`）与拥挤度软惩罚（`kEdgeWireOccupied`）**：
   * 针对每个障碍物膨胀框，用二分定位其覆盖的网格区间并标记位掩码（`kBlkOther`、`kBlkSrc`、`kBlkDst`、`kEdgeBorder`）。
   * 预计算起点沿 `sp.dirs` 离开 `src` 缓冲框、终点沿 `dp.dirs` 离开 `dst` 缓冲框的合法逃逸射线，禁止在起止缓冲框内部提前拐弯，同时绝不豁免任何第三方障碍；当 `Config::pin_stub > Config::buffer` 时，逃逸射线在保持 `buffer` 离开点保底的前提下继续向 `pin_stub` 外延（仅当遇到前方障碍或重入自身缓冲时优雅退让回 `buffer`，并以非负软代价优先选用满足 `pin_stub` 的出/入端口直段）；当 `Config::min_dst_stub > 0.0` 时，额外向坐标网格注入 `b ± min_dst_stub` 候选线并强制终点逃逸距离 `>= min_dst_stub`（`dst_target = max(pin_stub, min_dst_stub)`）。
   * **窄缝多线拥挤度软惩罚与硬避让绕行（`occupied_hard` / `hard_avoid`）**：当 `Request::occupied_wires` 非空且 `(Config::wire_overlap_penalty > 0.0 || Request::occupied_hard)` 时，求解器先对直连快路径执行不同源共线重叠校验，再遍历 `occupied_wires`（跳过同源 `NetKey {src, sp}`）用二分定位覆盖的 `edge_h`/`edge_v` 微段置位 `kEdgeWireOccupied = 16`。常规整理模式叠加非负软代价 `+ cfg.wire_overlap_penalty`（保持启发式 `h` 严格可采纳）；当 `Request::occupied_hard = true`（由不可分簇绕行经 `SolveOne(..., hard_avoid)` 触发，此时跳过一切 `kReuse`）时，无论快路径还是 A* 扩展/起止逃逸都将 `kEdgeWireOccupied` 视为硬阻挡（Pass 1 步数上限收紧为 `800` 步且不执行 20,000 步 Pass 2，遇非碰撞失败或重试超 1 轮立即早停）。为守住万级 10k 拖拽 `< 5.0 ms` 性能红线，常规 `RouteAllParallel` 与高频 `RerouteAffected` 保持 `occupied_wires = nullptr` 零开销，仅在 `AutoRouteConnectors` 或窄缝不可分簇硬避让绕行时按需启用。
3. **带方向状态与最小拐点启发式（`MinRemainingBends`）**：
   * 搜索状态编码为 `((iy * w + ix) << 2) | dir_idx`（4 方向：`kUp/kDown/kLeft/kRight`，禁止 180° 掉头）。
   * 通过四方向坐标旋转将目标入口方向统一映射到 `+X`，按位移与当前朝向奇偶性精确计算最少剩余拐点数（0–4 拐），启发式 `h = manhattan + min_bends * penalty` 严格可采纳。
   * 所有可行终点入口方向相同时，若最小直入要求超出终点缓冲，预留从引脚到最近合法拐点之前的网格，避免穿过这段必经直线的低代价前缀挤掉合法绕行。多方向不统一封锁。每次降低目标代价前，沿父指针连同首尾逃逸段重建、简化并检查整条折线；有自交则继续搜索，原三阶段预算不变。
   * 贴边微段附加极小软偏置（`1e-4`），在等长路径间优先选择居中通道。
4. **三阶段搜索与零堆分配工作区**：
   * **Pass 1（精确最优）**：权重 `1.0`，紧凑步数上限（截断窗口 `800` 步、常规窗口 `2,500` 步），保证绝大多数连线获得最优低拐点居中路径。
   * **Pass 2（深层绕障回退）**：Pass 1 触及步数上限且 `!q.occupied_hard` 时，复用同一阻塞位图执行加权 A*（常规窗口 `w = 1.15`、上限 `20,000` 步；截断窗口 `w = 1.35`、对角走廊偏置 `0.02 * perp_dist`、上限 `7,000` 步）。
   * **Pass 3（强贪心快收口回退）**：Pass 2 仍耗尽步数且 `!q.occupied_hard` 时，执行强贪心搜索（`w = 2.5`、走廊偏置 `0.05`、上限 `8,000` 步）并临时放宽软线拥挤惩罚（`wire_penalty_scale = 0.0`），以极低耗时快速压低超窗长线 `DisplayOnly` 率。
   * 使用 `thread_local SolverWorkspace` 复用所有数组，并通过单调递增的 `run_stamp` 消除每轮大数组清零开销。

### 3.4 局部通道分轨（`ChannelNudger`，`src/channel_nudger.h` / `src/channel_nudger.cc`）

为消除多条独立连线走中间通道时重合叠成单线（如平行对连母线、级联走廊重叠）的问题，系统在 `Config::enable_channel_nudging = true` 时于单次重算/冷启动末尾执行轻量级 $O(K \log K)$ 通道分轨（支持通过 `LocalOrthogonalRouter::set_enable_channel_nudging(bool)` 与 `AsyncLocalRouter::set_enable_channel_nudging(bool)` 运行时切换）：

1. **活动线与只读锚定线严格隔离（`mutable_conns` vs Fixed Anchors）与局部尽力避让口径**：
   * 全图冷启动（`RouteAllParallel` 合并后或 `AsyncLocalRouter::StartAll()` 全图波次收口，`full_graph = true`）：全图 `Status::kValid` 且 `user_modified == false` 的连线属于可移动集，按确定性升序 `Id` 执行单趟全图等距分轨，保证全局分轨收敛；凡 `user_modified == true` 的连线在全图与局部模式下均作为只读锚定轨道（Fixed Anchors），不被擅自挪动。
   * 交互拖拽与局部编辑（`RerouteAffected`、`RouteConnector`、`AutoRouteConnectors` 及 `AsyncLocalRouter` 局部/优先波次，`full_graph = false`）：仅本次重算且未锁定（`!user_modified`）的直连线集为 `mutable_conns`。核心路由器不维护全局线段索引以保证零维护开销，`CollectParticipants()` 沿可移动中间段 `[1, pts.size() - 3]` 外扩 `max(2 * nudge_distance, 80.0)` 执行窄条空间查询（局部紧凑短段簇 `<= 32` 格合并一次 `Query()`，跨区短段按 `8` 条、超长段 `> 600 px` 按 `4` 条分批 `QueryUnion()`，达到参与上限 `cap = max(256, selected.size() + 128)`（预留 `kMaxFixedAnchors = 128` 个固定锚点名额，防止大批量选中时挤掉周边只读参考线）即早停；仅收集不足 `16` 条时回退补查起止端点及邻接块），对局部窗口内邻接模块关联线及全部 `user_modified == true` 线做**尽力避让（best-effort）**，确保拖拽时非关联线与手调线 100% 静止。
2. **中间段与电气网表语义（`NetKey`）**：仅平移 `pts.size() >= 4` 连线的中间正交段（索引 `[1, pts.size() - 3]`），绝不篡改起止引脚位置与出线方向；按 `NetKey { src_block, src_pin }` 归组——**同一源引脚扇出允许共享主干，不同 `NetKey` 独立信号强制分轨**（同源固定线已存在时新扇出优先锚定其主干）。增量模式下若整个坐标带或冲突簇内不含可移动线段，直接整段跳过。
3. **坐标带分桶 + 区间冲突聚类 + 宽通道弹性分轨**：分别处理垂直与水平中间段；冷启动按 `<= 1.5 px` 聚合共线坐标带（`NudgeAxis` 保持 `all_segs` 升序并在超宽 `max_band_span` 切带时从相邻左右边界带引入 `< band_gap` 的只读锚定上下文，避免跨带边界漏距），交互态按局部冲突阈值与跨度分簇。对纯活动组（含全图模式及无冲突固定线的局部组），结合障碍物膨胀框与同组线段实际起止引脚/邻点约束得到安全净宽 `avail = free_max - free_min`（`ComputeGroupFreeBounds` 当障碍物横跨原坐标 `group.coord0` 时直接折叠为空走廊，`free_min == free_max == group.coord0` 禁止穿障放置，并通过 `bounded_both` 标记是否同时受左右/上下障碍或起止端点夹逼，防止无障碍或单侧开放通道被 `search_span` 虚高撑爆）：
   * 通道极窄（`avail < (M - 1) * nudge_distance`）时启用**三级降级与不可分簇绕行闭环**：
     1. 若正常 `cfg.buffer` 走廊仍可容纳 `>= min_track_gap`（默认 `4.0 px`）线间距，按居中留边步长 `clamp(avail / (M + 1), min_track_gap, avail / (M - 1))` 等距排布；
     2. 否则当簇内确实存在间距 `< min_track_gap` 的紧密重叠对时（若 `close_count < 2` 且无固定锚点且所有可动组具有相同 `k` 跨度则跳过，反之保留逐组放置消除交错或固定线交叉），尝试将**第三方障碍**缓冲紧缩至 `Config::tight_clearance`（默认 `3.0 px`；起止块与端口相邻段仍严格保持 `cfg.buffer`，并在 `next_is_pin` 下按正交对齐 `FacingBlockGap(..., cfg.buffer)` 经 `EffectiveMinDstStub` 保留有效最小入线直段，使多条平行线共用 `gap < min_dst_stub + buffer` 窄走廊时仍保留可用分轨区间而不锁死净宽），在 `tight` 走廊内放得下时按 `>= min_track_gap` 分开；`tight` 标记严格绑定到单次簇内单条 `PlannedEdit::is_tight` 上（绝不跨轴、跨簇或跨回滚轮次泄漏），已提交的紧缩连线登记至 `tight_nudged_conns_` 以便后续 `SolveOne` 单遍平移/端点复用及 `MoveRouteSegment` 手调沿用 `tight_clearance`（重算回 `kSimple`/`kNative` 或宽通道重排时自动清除）。
     3. 若紧缩仍无法分开，在 `ApplyChannelNudging` 门控 `full_graph || allow_detour`（即全图冷启动、`RerouteAffected(..., settled=true)` 与 `AutoRouteConnectors`；实时拖拽 `settled=false` 帧一律保持零 A* 硬避让开销，松手收口后再执行硬避让绕行）下，由 `ChannelNudger` 在上限 `max_unseparable`（全图 `<= 256` 块 `32`、`> 256` 块 `8`、增量 `4`）内上报不可分簇；`ApplyChannelNudging` 结合簇内线段与 corridors 邻域 `Pad(nudge_distance + buffer)` 上限 `16` 条他线做硬避让局部绕行（若加邻域无解则自动退回仅避让簇内他线，限 `new_len <= 2 * orig_len + 400`，择总分最低者发布），无论绕行成功与否（含 `>= 3` 线簇剩余未绕行线），统一收集簇内全部 ID 送入无 `unseparable_out` 的二次 `Nudge` 完成等距收口或 `[tmin, tmax]` 紧缩比例兜底（超出 `max_unseparable` 的簇直接在 Pass 1 就地执行紧缩兜底；逐组 `PickNearestFreeTrack` 同样支持 `!can_report_unseparable` 紧缩兜底并仅在 `< min_track_gap` 真正紧贴冲突时触发 `stuck_conns` 回滚，杜绝宽通道空转）。
   * 通道充裕（`avail >= (M - 1) * nudge_distance`）且两侧有界时，按 `step = std::clamp((avail * 0.5) / M, nudge_distance, max_nudge_distance)` 计算弹性步长（开放或单侧无界通道保持基础 `nudge_distance`），以通道原中心 `coord0` 对称等距排布并夹紧至 `[free_min, free_max]`；
   * 存在只读固定锚定线产生距离冲突或同通道交叉冲突时，严格遵守**固定线绝对不动**铁律，可动线通过 `PickNearestFreeTrack()` 预过滤垂直相交横向锚点（`cross_anchors`）、将候选轨道按 `(displacement, coord)` 升序去重后搜索，优先落位到不小于 `nudge_distance` 的最近零交叉轨道；若净宽不足，则选择交叉数较少的可用轨道。纯活动组采用均衡等距候选时，逐只读锚点比较候选轨道与原轨道的交叉数；只有新增交叉才放弃均衡候选并转入逐组放置，手动固定锚点的新增交叉同时触发完整折线复核。
4. **安全净宽夹紧 + 双路径校验后提交与重规划回滚**：通过 `SpatialGridIndex::Query` 找出同跨度左右/上下障碍物膨胀框及相邻拐点约束得到安全通道 `[free_min, free_max]`；同一连线在同一冲突簇内命中多段时先校核 `seg_idx` 与原坐标/跨度匹配（若前段已化简改点数则安全跳过后续旧索引），对单段非退化平移优先调用 **`LocalOrthogonalRouter::ValidateNudgedMiddleSegment()`**，否则回退 `ValidateAndSimplifyRoute()`。无论是带固定冲突的逐组路径还是纯活动组均衡分轨路径，均统一采用“先暂存候选结果并逐条校验、通过后再写入”的双路径校验机制；若校验阶段出现被拒线（`newly_rejected`）或存在间距冲突但仍停留在 `coord0` 的受阻线（`stuck_conns`），将其锚定回原坐标纳入 `rejected_conns` 并迭代重规划（最多 `4` 轮）。末轮回退把距离撤销与完整折线交叉撤销放入同一联合不动点循环，候选完整折线与保留参与线或其他候选的交叉数高于原路线时撤销该候选，并重新检查两个约束；完整折线比较惰性构建路线包围盒网格，仅对候选包围盒相交的参与线路执行细粒度交叉计数；范围过大时查询会退化全量包围盒过滤以保持完整性。**100% 保留原有 `Valid` 合法率与间距单调不劣化**。

### 3.5 异步会话模型（`AsyncLocalRouter`）

* **双副本状态隔离**：主线程（Owner）仅操作 `model_`，后台工作线程独享一份通过 `Clone()` 完整拷贝的 `LocalOrthogonalRouter` 副本，彻底避免读写锁竞争或双副本状态漂移。
* **严格 FIFO 增量拓扑与拖动合并（`pending_ops_`）**：高频拖动调用 `Move()` 时，同模块位移合并覆盖到 `edits_`；当调用 `AddBlock`、`RemoveBlock`、`AddConnector`、`RemoveConnector`、`UpdateBlockPins`、`RestoreRoute`、`MoveRouteSegment` 或 `AutoRouteConnectors` 时，先经 `FlushCoalescedEditsLocked()` 将此前合并的 `edits_` 刷入有序队列 `pending_ops_` 末尾，再入队本次操作并递增 `generation_` 丢弃过期后台结果，确保双副本重放严格保序、零悬空 ID 竞态。
* **后台求解与分轨**：`SolveWave()` 按优先区和普通区切分；至少 64 条且有多核时，每组至多 64 条，最多 8 个并发求解任务，小波次逐条求解。普通结果受 `ready_.size() < 128` 背压控制。每个需要分轨的波次保留末组，待此前结果被取走后，由 Worker 在私有副本上执行 `FinishNudge()`。局部只备份种子；全图绕行可改动其他线，因此备份全图路线与紧缩标记，不克隆整个模型。
* **限量发布与版本隔离**：Worker 先发布已显示连线的分轨差量，末组直接发布最终路线。两者同享 `Poll(max_results, &updated)` 预算，已进入队列的分轨差量可跨多帧消费；返回值只统计新求解条数，可能为零而 `updated` 不为空。每次交付以单条完整路线及其紧缩标记为单位，不保证整个波次在同一帧显示。换代时只回滚未消费的结果，再按 FIFO 重放新编辑，不覆盖已接受的更新或手调路径。
* **析构与普通换代分开处理**：仅析构设置原子停止标记 `stopped_` 并唤醒、等待 Worker 退出。全图备份、分轨轴、分带、簇、重规划和绕行候选之间检查此标记，停止后直接舍弃私有副本，不发布部分结果。普通编辑仅改变代号，仍须按原规则完成未消费差量回滚。当前同步求解器调用不能被强制打断，析构不是固定毫秒时限的操作。
* **收敛与异常**：`NeedsPoll()` 覆盖待算、待发布、代际切换、拓扑/位置增量、尾部分轨和异常。单波次异常由 Worker 恢复未交付路线，当前代错误由 `Poll()` 一次性重抛，后续编辑仍可继续。分轨计算不持有队列锁；换代可以丢弃旧结果，但不会强行中断正在执行的求解器。

### 3.6 局部焊点检测、无损端口更新与手动调线

1. **按视口局部计算等势分叉焊点（`ComputeSolderJoints(conn_ids)` / `ComputeSolderJoints(conn_ids, conn_net_ids)`）**：
   * 纯只读局部查询接口（仅扫描调用方传入的当前视口可见连线子集，绝不扫描全图）：先过滤 `Status::kValid` 且点数 `>= 2` 的连线，当传入可选 `conn_net_ids` 时按统一等势网键分组（未传时向后兼容按 `(src, sp)` 分组），对单线组直接零分配跳过。
   * 对多线同网组提取水平/垂直线段并收集组内所有连线首尾端点集合，检出电气分叉点（排除组内所有起终点自身以防共享多线目标引脚边框误画圆点）：**T 型分叉点**（一方内顶点严格落在另一方线段内部）、**共享段分叉端点**（共线重叠区间端点处两条线朝不同方向离开），以及仅针对显式自定义/等电位物理网（`conn_net_ids`）启用的**同网十字交点**（默认按 `(src, sp)` 分组的控制信号分支树不把下游 `+` 字交叉记为焊点，而由 L3 按当前 Hop/Tunnel 交叉样式绘制；真实焊点在两种交叉样式下均跳过裁剪）。组内先对完全重合的候选去重，再按 X 扫描、在活动 Y 有序集合中查找容差内的端点；全局按坐标顺序保留首个 `1e-3` 容差代表点。不同网（不同 `net_id`）交叉绝不产生焊点。
   * 每个方向至多 32 段时直接检查；段数更多时，按严格开区间扫描内顶点与十字交点，正反向扫描共享区间两端。活动集合按精确轨道坐标而非容差分桶，按连线 ID 计重，匹配必须来自另一条线。同轨高扇出不再逐线配对；密集交叉或容差内大量不同轨道仍可能产生二次量级的候选访问。
   * 焊点几何与选区着色分离。L3 的 `HighlightedJointMask` 在当前帧使用裁剪后的高亮折线；焊点或线段不超过 16 时直接检验，否则分别沿两轴扫描。活动集合按线段方向排序，只保存容差带内未命中的焊点，命中即移除，避免共享主干反复扫描同一批焊点。掩码按原始点序输出，交叉裁剪和线路绘制共用 `SignalBucketLines` 的样式映射。
2. **原生无损端口更新与路径恢复（`UpdateBlockPins` / `RestoreRoute`）**：
   * `UpdateBlockPins(block_id, new_rect, new_pins)` 原地更新模块包围盒与端口列表，自动移除失效引脚上的连线，对仍保留引脚上的连线**保持原 `conn_id` 与 `user_modified` 锁定状态**并置脏待重算；`RestoreRoute(conn_id, route)` 用于轻量增量 `Undo/Redo` 微秒级回放路径状态，会对传入的 `Status::kValid` 快照执行 $O(1)$ 起止端点与当前 `PinPosition` 对齐校验（容差 `1e-6`，不对齐或点数 `< 2` 时自动降级为 `Status::kPending` 并置脏），在 `AsyncLocalRouter` 中恢复（或降级为）`Status::kPending` 时会保留/重入 `pending_` 等待异步收敛。
3. **手动拖拽连线线段与同源主干随拖联动（`MoveRouteSegment`）**：
   * `MoveRouteSegment()` 在下标访问前依次校验 `!std::isfinite(new_coord)` 与 `|new_coord| > 5e7`（`kMaxWorldCoord`）、目标路线非 `Status::kPending` 且点数至少为 2，以及 `seg_index < pts.size() - 1`（避免无符号加法回绕）；对 `kPending` 直接拒绝并返回 `false`，不修改原状态亦不固化为 `kDisplayOnly`，同源联动亦跳过 `kPending` 兄弟线。
   * 拖动中间段（`1 <= seg_index <= pts.size() - 3`）时平移该段端点坐标；拖动首/末段时先区分 `EndKind`（仅匹配同侧端部才与同源兄弟主干分叉联动，且分叉点钳制在 `[ov_k0 + margin, ov_k1 - margin]` 重叠区内），拖动 2 点直连时分别校核起/终点允许出线方向掩码再插入正交 4 点 Z 形或分叉桩折线；平移局部复用的 `try_translation_reuse` 采用 `1e-6` 位移容差并对 `size >= 3` 相邻端点段补齐正交坐标对齐。同时自动查找同源 `(src, sp)` 兄弟连线中共线重叠的共享主干段同步平移并置 `user_modified = true`，保持 T 型焊点不断裂。
   * **禁止推动非关联线**：`MoveRouteSegment()` 与鼠标松手绝不触发 `ChannelNudger`，手调线严格停留在用户指定位置（撞障即置为 `Status::kDisplayOnly`），保证周边任意连线零扰动。
4. **显式整理连线（`AutoRouteConnectors(conn_ids)`）**：
   * 仅当用户显式触发整理时，清除指定连线的 `user_modified = false`，跳过 `kReuse` 并采集局部邻近不同源 `Status::kValid` 线段（上限 `128` 条）传入 `Request::occupied_wires` 执行避障与拥挤分流求解，随后运行局部 `ChannelNudger` 完成等距分轨。
   * `AutoRouteConnectors()` 暂存目标路线节点和相应的待算、紧缩标记，避免旧几何参与拥塞评分；`RouteAllParallel` 将全图求解、发布、分轨及硬避让绕行视为一个批次。`reset_user_modified = false` 时先只读原路线求解，`true` 时先换出旧状态再求解。两种模式都保留原路线表、待算集合和紧缩标记，直至分轨结束；若求解器抛错，整批回滚后重抛，不提前清除手调位，也不保留本次新生成的路线。

## 4. 核心数据结构与配置参考

### 4.1 几何与拓扑模型（`include/localroute/local_route_solver.h`）

* **`Point { double x, y; }`**、**`Rect { double l, t, r, b; }`**（世界坐标系，要求 `l <= r` 且 `t <= b`）。
* **`Direction`**：位掩码枚举 `kUp = 1`, `kDown = 2`, `kLeft = 4`, `kRight = 8`，可按位或组合。
* **`Pin { Id id; double x, y; unsigned dirs; }`**: `x, y` 为相对模块矩形的 `[0.0, 1.0]` 归一化坐标；支持多条连线共享同一引脚扇出。
* **`Block { Id id; Rect rect; std::vector<Pin> pins; }`**、**`Conn { Id id, src, sp, dst, dp; }`**。
* **`OccupiedSegment { Point u, v; Id src_block, src_pin; }`**、**`Request::occupied_wires`** 与 **`Request::occupied_hard`**：可选的只读邻近他线线段视图（默认 `nullptr`），用于求解器在显式整理时以软惩罚规避不同源拥挤通道，或在 `occupied_hard = true`（`ApplyChannelNudging` 不可分簇绕行）时将 `kEdgeWireOccupied` 视为硬阻挡（同源 `(src_block, src_pin)` 仍允许共享主干）。

### 4.2 路由器配置 `localroute::Config`

构造、运行时 `set_stub_lengths()` 与画布配置共用 `Config::IsValidStubLength()`：两种端口引线长度均须为 `[0, 10000]` 内的有限值，非法更新不会部分生效。

画布的 JSON 加载与热更新、配置服务 setter、控件直接绑定共用 L1 的 `NormalizeInteractionBounds()` 和 `NormalizeThemeWidths()`。缩放上下限先限幅再排序；宽线屏幕下界不超过绘制上界 5 px，避免给 `std::clamp` 传入倒置的区间。

| 字段 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `cell` | `256.0` | `SpatialGridIndex` 单元格边长（建议为模块平均宽度的 2～3 倍） |
| `padding` | `250.0` | 初始局部路由窗口外扩边距，重试时按 $2^k$ 扩张 |
| `buffer` | `8.0` | 连线与模块边界的最小避障缓冲净空（近距排版场景可适当调小至 `4.0 ~ 6.0`） |
| `pin_stub` | `0.0` | 起止端口首选直出/直入引线长度（像素，核心库默认 `0.0` 以保持 10k 拖拽零开销；`canvas_widgets` 默认显式开启 `20.0` 并经 `set_stub_lengths()` 随配置热更新，空间充裕时优先在 `pin_stub` 处折弯，窄缝或遇障时自动优雅退让至 `buffer`） |
| `min_dst_stub` | `0.0` | 终点输入口最后一段硬性最小直入长度（像素，默认 `0.0` 保持兼容；`canvas_widgets` 默认启用 `16.0` 为入线实心箭头预留约 `8.0 px` 舒展直线段，且当横向或竖向正对（正交轴投影重叠 `FacingBlockGap(..., buffer)`）源/目标间距 `< min_dst_stub + buffer = 24.0 px` 时通过 `ComputeFacingTerminalTuning` / `EffectiveMinDstStub` 平滑退化到可用通道空间而不产生反向绕路；支持 `LocalOrthogonalRouter::set_stub_lengths` / `AsyncLocalRouter::set_stub_lengths` 运行时热更新） |
| `tight_clearance` | `3.0` | 窄缝多线重叠分轨时对第三方障碍允许紧缩的最小净空（像素；起止块与端口段仍保持 `buffer`） |
| `min_track_gap` | `4.0` | 窄缝分轨线间最小允许间距（像素；小于该值且紧缩仍放不下时判定为不可分簇并触发绕行） |
| `penalty` | `50.0` | 单次 90° 拐弯惩罚（越高越倾向少拐点） |
| `nudge_distance` | `12.0` | `ChannelNudger` 通道内相邻平行线基础最小间距（像素） |
| `max_nudge_distance` | `36.0` | `ChannelNudger` 宽通道自适应弹性分轨步长上限（像素，配置校验要求 `max_nudge_distance >= nudge_distance`） |
| `retries` | `3` | 局部窗口增量补障最大重试次数 |
| `budget` | `120` | 单次局部求解传入求解器的最大障碍物数量预算 |
| `settle_nudge` | `false` | 松手时是否传递 `nudge = true` 给求解器 |
| `fast_paths` | `true` | 是否启用旧折线整线平移、L/Z 轻量候选与端点修补快路径 |
| `profile` | `false` | 是否记录 `Route::profile` 分项耗时（查询、原生求解准备、建图、搜索、搜索后处理、复验）；默认不读取分项时钟 |
| `enable_channel_nudging` | `true` | **默认开启**：是否启用局部通道等距分轨（支持 `set_enable_channel_nudging(bool)` 实时切换） |
| `wire_overlap_penalty` | `25.0` | 窄缝多线共线重合软惩罚权重（设为 `0.0` 时关闭拥挤检测） |

### 4.3 路由结果状态 `Status`、`Outcome`、`RouteMethod` 与锁定标志

* **`Route::user_modified`**（`bool`，默认 `false`）：由 `MoveRouteSegment()` 置位，表示该路径含用户手动拖拽调整的线段，后续增量重算优先保留其中段且 `ChannelNudger` 不擅自移动；调用 `AutoRouteConnectors()` 或中段碰撞障碍回退重算后清除。

* **`Status`**：
  * `Status::kValid`：通过全部几何、方向与全局障碍复验的合法正交折线。
  * `Status::kPending`：异步模式或脏标等待重算中（可配合 `Preview(id)` 或保留的旧点列绘制虚线预览）。
  * `Status::kDisplayOnly`：物理被困或超预算降级（如 `Outcome::kBuriedPin`、`Outcome::kObstacleBudget`、`Outcome::kCollision`），仅用于展示，不计为避障成功。
  * `Status::kFailed`：求解异常、非法输入或零长度起止重合（如 `Outcome::kCoincidentPins`）。
* **`Outcome`**：`kNone`、`kCoincidentPins`、`kBuriedPin`、`kInvalidCandidate`、`kCollision`、`kObstacleBudget`。
* **`RouteMethod`**：`kNone`、`kReuse`、`kSimple`、`kNative`、`kLayered`、`kElectrical`。
* **`Profile`**（仅在 `Config::profile = true` 时填充）：记录 `query_ms`、`setup_ms`、`graph_ms`、`search_ms`、`validation_ms`、`native_other_ms` 及 `invalid_attempts`、`collision_attempts`、`capped_attempts`。

`SolveOne` 仅在进入原生求解时建立含起止模块的 `required` 集合，后续重试沿用该集合并累积碰撞障碍。仅在确定返回 `kDisplayOnly` 时生成展示折线；引脚重合仍直接返回 `kFailed` 和空点列。

### 4.4 排版引擎公开数据契约总览

除上述局部正交路由头文件外，L0 另提供三份公开头文件（完整算法与参数规格见 [docs/specs/](specs/)）：

* **[`include/localroute/layered_layout.h`](../include/localroute/layered_layout.h)**（控制流分层排版）：
  * 枚举：`LayoutPhysicalDomain`（`kNone` / `kElectrical` / `kMechanical` / `kThermal` / `kTwoPhase`）、`ElectricalRole`（`kAuto`、`kGroundRef`、`kPowerRail`、`kSource`、`kIsolationBarrier`、`kThreePhaseBundle`、`kSensor`、`kLoad`、`kBusbar`、`kTransmissionLine`、`kBreakerSwitch`、`kFaultBranch` 共 12 项）。
  * 输入/输出结构：`BlockLayoutHint`、`EdgeLayoutHint`、`LayoutConfig`（含控制流、电气/混合、母线 SLD 全部配置字段，如 `max_total_nodes_budget = 60000`、`corridor_end_clearance = 14.0`、`enable_busbar_sld_layout = true`、`sld_exact_grid_max_buses = 80`）、`LayoutQualityMetrics`、`LayoutResult`（含 `block_rects`、`block_flipped_states`、`block_quarter_turns`、`block_updated_pins`、`area_rects`、`layered_routes`、`fallback_route_conns`、`primary_route_method`、`route_methods`、`skipped_due_to_budget`、`skipped_by_quality_gate`）。
  * 入口函数：`ComputeLayeredLayout()`、`ResolvePartialLayoutAgainstFixedObstacles()`。
* **[`include/localroute/electrical_layout.h`](../include/localroute/electrical_layout.h)**（电气/混合/顶层分流排版）：
  * 数据结构：`TerminalRef`、`EquipotentialNet`、`SteinerSegment`、`SteinerTreeResult`。
  * 辅助函数：`SupportsElectricalPotentialAnchoring()`（仅 `kElectrical` 返回 `true`）、`TransformPhysicalBlockPins()`、`BuildEquipotentialNets()`、`BuildHvwRsmtWithStaggeredT()`。
  * 入口函数：`ComputeAutoLayout()`（顶层按物理边占比分流）、`ComputeElectricalLayout()`（Track C → Track A → Track B）、`ComputeHybridLayout()`（上物理、下控制闭环协同）。
* **[`include/localroute/topology_generator.h`](../include/localroute/topology_generator.h)**（确定性压测与演示拓扑生成）：
  * 数据结构与函数：`Topology`、`ControlBlockRole`、`ControlBlockMeta`、`ControlSystemTopology`、`GenerateTopology()`、`GenerateControlSystemTopology()`。

## 5. C++ API 接入指南

### 5.1 CMake 集成

在主工程 `CMakeLists.txt` 中引入本仓库（可关闭测试与演示程序）：

```cmake
set(LOCALROUTE_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(LOCALROUTE_BUILD_CANVAS_APP OFF CACHE BOOL "" FORCE)
add_subdirectory(path/to/local_orthogonal_router)

target_link_libraries(your_app PRIVATE local_router)
```

开发与 CI 门禁可额外传入 `-DLOCALROUTE_WERROR=ON`，将第一方目标的编译器告警视为错误。

### 5.2 同步模式接入示例（批处理 / 离线布局 / 简单交互）

```cpp
#include "localroute/local_orthogonal_router.h"

localroute::Config cfg;
cfg.buffer = 8.0;

localroute::LocalOrthogonalRouter router(cfg);  // 默认 LazyHananAStarSolver()

// 1. 注册模块与连线
router.AddBlock({1, {0, 0, 100, 60}, {{1, 1.0, 0.5, localroute::kRight}}});
router.AddBlock({2, {260, 0, 360, 60}, {{2, 0.0, 0.5, localroute::kLeft}}});
router.AddBlock({3, {130, -20, 220, 80}, {}});  // 中间障碍物
router.AddConnector({101, 1, 1, 2, 2});

// 2. 多线程首次全图布线（0 表示自动使用全部逻辑核心）
router.RouteAllParallel(0);

// 3. 拖拽模块并仅重算关联连线
router.MoveBlocksBatch({{1, {0, 40, 100, 100}}});
std::vector<localroute::Id> changed =
    router.RerouteAffected({1}, /*settled=*/false);

for (localroute::Id cid : changed) {
  const localroute::Route& r = router.route(cid);
  // r.status == Status::kValid 时，r.points 为严格正交折线点列
}

// 4. 手动微调连线线段、计算视口焊点与显式 Auto-route 恢复
router.MoveRouteSegment(101, /*seg_index=*/1, /*new_coord=*/180.0);
std::vector<localroute::Point> solder_joints = router.ComputeSolderJoints({101});
router.AutoRouteConnectors({101});
```

* 同步路由器另提供 `SetEquipotentialNetIds()`、`RerouteConnectors()`、`ExportRegionToSvg()`、`CheckLayoutUpdates()`、`ApplyLayeredRoutesBatch()` 与 `ApplyLayeredLayoutAndFallback()` 等接口，详见 [`include/localroute/local_orthogonal_router.h`](../include/localroute/local_orthogonal_router.h)。

### 5.3 异步模式接入示例（推荐用于万级节点 Qt / 桌面 GUI）

```cpp
#include "localroute/async_local_router.h"

// 1. 先在同步模型中构建初始拓扑
localroute::LocalOrthogonalRouter initial(localroute::Config{});
// ... AddBlock / AddConnector ...

// 2. 移交构造异步会话，立即设置视口优先级并启动后台全量计算
localroute::AsyncLocalRouter async_router(std::move(initial));
async_router.Prioritize(current_viewport_rect, selected_block_ids);
async_router.StartAll();

// 3. 鼠标拖拽事件（主线程，典型耗时 < 0.2 ms）
void OnMouseDrag(
    const std::vector<std::pair<localroute::Id, localroute::Rect>>& moves) {
  async_router.Move(moves);
  std::vector<localroute::Id> updated;
  async_router.Poll(128, &updated);  // 立即尝试拉取已就绪结果
  // 对仍为 Status::kPending 的连线，可用 async_router.view().Preview(cid) 绘制虚线预览
}

// 4. 16ms 定时刷新（60Hz）
void OnTimerTick() {
  std::vector<localroute::Id> updated;
  if (async_router.Poll(128, &updated) > 0 || !updated.empty()) {
    // 增量刷新 updated 对应连线的渲染缓存并触发重绘
  }
  if (!async_router.NeedsPoll()) {
    // 停止定时器（待算波次及延迟尾部分轨均已收敛）
  }
}

// 5. 鼠标松手
void OnMouseRelease() { async_router.Settle(); }
```

* 异步会话另提供 `StartDirty()`、`ApplyLayoutBatch()`、`ApplyLayeredLayoutAndFallback()`、`SetEquipotentialNetIds()`、`set_stub_lengths()`、`set_enable_channel_nudging()` 与 `PendingCount()` 等接口，详见 [`include/localroute/async_local_router.h`](../include/localroute/async_local_router.h)。

### 5.4 自定义求解器扩展

如需在未来替换或实验新的局部算法（例如引入强栅格吸附、自定义走廊偏好），只需继承 `LocalRouteSolver` 并注入构造即可，外层空间索引、快路径、复验与异步调度完全复用：

* **并发安全与保留引脚 ID 契约**：单个 `LocalRouteSolver` 实例在 `RouteAllParallel()` 等多线程场景下会被多个工作线程并发调用，因此 `Solve()` 实现必须保证并发调用安全（例如仅依赖只读配置、`thread_local` 临时工作区或内部线程同步，对应 `include/localroute/local_route_solver.h`）；此外，引脚 ID `0` 与 `2147483647u`（`0x7fffffffu`）为 `LocalOrthogonalRouter` 校验保留的哨兵值，业务注册引脚时应避免使用。

```cpp
class CustomSolver final : public localroute::LocalRouteSolver {
 public:
  const char* name() const override { return "CustomSolver"; }
  std::vector<localroute::Point> Solve(
      const localroute::Request& req) const override {
    // req.obstacles 包含局部障碍物（必含起止模块），req.conn 为目标连线
    return {};
  }
};

localroute::LocalOrthogonalRouter router(cfg, std::make_shared<CustomSolver>());
```

### 5.5 桌面工程会话

- **持久化与格式迁移**：L1 的 `ModelSerializer` 统一写入工程格式 v2。文件、字节流和 JSON 对象共用 `SchemaMigrator`：先验证 `schema_version`，将无版本、v0、v1 输入在内存中升级，再解码页面。应用版本 `app_version` 不参与判断；主题和交互配置独立版本化。
- **配置与原子写盘**：
  - L1 的 `ConfigService` 以同一组字段表读取和写入主题色、尺寸及调色板。随附模板与默认配置的序列化结果一致；旧主题仅兼容读取或保留，不向绘制层引入第二套参数。手柄尺寸的唯一生效来源是 `InteractionConfig`，具体规则见[画布规格 §9](specs/canvas_ui_spec.md#9-12-项外置校准清单与热配置映射)。
  - 保存链路通过 `ProjectSaveFailure` 区分工程校验失败与目标文件写入失败。工程、主题和交互配置共用 L1 私有的 `WriteAtomicFile`：校验通过后，无缓冲写 `QSaveFile` 临时文件，依次核对写入字节数、刷新结果和临时文件长度，再原子替换；不允许回退到直接覆盖。L3 仅在目标错误时提供直接另存入口，并把重试绑定到同一个画布，重新检查目标是否只读或已被其他工程打开。
- **会话所有权与切换**：
  - `MainWindow` 把保存、替换和关闭操作交给明确的目标画布，不用活动标签推断其他会话的文件名。`CanvasWidget` 聚合活动页的撤销保存点和工程改动；从根页遍历可达页面后同步提交，成功才记录路径与保存点。载入先在临时结构中验证所有权树、活动页及导航链，再切换会话。子系统副本与树内导航的语义见 [ADR-0005](adr/0005-project-session-and-hierarchy.md)。
  - 分轨开关随会话内的页面路由器保存。`ActivatePage` 与 `InstallExternalPage` 从目标路由器恢复开关；该勾选框位于 `PropertyInspectorWidget`（`ov_nudging_check_`），同步时使用 `QSignalBlocker` 阻断自身信号后再更新状态（主窗口无分轨菜单项）。恢复设置不调用用户切换入口，不额外重布线，也不改变页面撤销栈或工程保存点。工程文件未增加分轨字段。
- **撤销栈与增量编辑**：
  - 父页与子页使用独立的撤销栈。子系统缩略图由 `CreateSubsystemFromSelection`（及对应重做路径）和 `NavigateToParent` 根据真实子页快照更新（新建空白子系统不写入假预览图），不属于父页的块格式、文本或端口编辑。回放这些命令时，`ReplayChangedFields` 只写回命令职责范围内且前后值不同的字段，不用旧块快照替换当前记录。
  - 标签拖动使用独立的 `kEditLabels` 命令：单条记录关联目标 ID 与专有字段的前后值。普通标签的位置和复制产生的附加标签列表分开记录；取消拖动、撤销和重做共用同一字段写回，不借用块/连线快照或路由编辑。
- **剪贴板与复制命名**：
  - 画布内部剪贴板与保存共用 `PageData` 值快照，但不通过 JSON 中转。复制只遍历所选模块拥有的已实例化子树，剪切在快照完成并检查编号容量后才删除原选区。粘贴和拖拽复制分离页内编号映射与工程级页面所有权，在临时结构中重建子树，再将其挂到实际粘贴位置。`kAddItems` 的撤销与重做复用 `DetachPages` / `RestorePages`，不与原页共享撤销栈。
  - 区域拖拽复制在起拖时一次性校验当前页和所有待复制子页的编号容量，注释与注释连接线共用编号空间。整页复制和区域复制均先为整组注释分配新编号，再按模块、注释各自的映射表解析引用，允许指向稍后出现的嵌套区域。同页区域复制保留组外有效引用；子页副本不引用原页对象。
  - 粘贴、模块与区域的拖拽复制在目标页的单次操作内共用一个 `CopyNameBatch`。少量候选名直接核对，探测次数增加后只构建一次已占用名称集合，并按名称前缀记住已检查到的编号。每次分配即时预留；整个过程只添加、不释放。索引随本次操作结束而销毁，不需要在改名、删除或撤销时维护跨操作缓存。
- **仿真字段与保存保护**：仿真叠加开关是运行时状态，但信号的端口值可见性、显示状态、文本与总线叶值随工程保存。更新这些字段的交互使用 `MarkProjectModified()` 接入同一保存保护；仅切换路由模式或初始化内置预设不构成编辑。

## 6. 线程安全与商业工作台（`canvas_widgets` / `canvas_app`）交互能力说明

- **线程模型**：`LocalOrthogonalRouter` 面向单线程/快照读设计；UI 线程通过 `AsyncLocalRouter` 在后台工作线程运行增量路由与通道分轨（采用单调 `generation_` 丢弃过期结果），主线程只消费最新已提交快照，确保万级规模下拖拽与缩放不阻塞。**自动排版（`ComputeAutoLayout`）在主线程同步计算**（`>= 1,000` 块显示 `Qt::WaitCursor`，详见 [ADR-0004](adr/0004-v3-layered-auto-arrange-architecture.md)），随后通过 `ApplyLayeredLayoutAndFallback` 原子提交并向后台入队有序差量。
- **工作台交互与视觉规范**：画布支持多选/参考选择、智能吸附对齐、通道微调与手动改线、子系统层级导航、框选大场景离屏缓冲、电气/控制混合自动排版与母线 SLD 预设（含 Preset `-12`：基于 `real_grid_1338.tsv` 的 1,338 节点真实省网）。
  - 框选按“本帧命中集合减去上帧仍在框内的对象”维护进入序；块和线分开索引，拖动与释放共用。`SceneBackdropCache`（`CanvasRenderState::backdrop`）同时服务于框选静态底图（`Mode::kStaticOverlay`，不缓存首帧的选中状态）与高密度块/线段主动拖拽的静/动分层（`Mode::kActiveMove`，将静止背景图元一次缓存并仅重绘动态活跃子集）；概览下密集正交蓝晕共用批量矩形与圆帽，实时层和松手后的完整层都保持先晕后芯。线的相交策略和全包含策略分别按任一线段相交、所有显示顶点位于闭矩形内判定。
- **工程恢复边界**：文件读写共享 64 MiB 上限（含边界，以最终 UTF-8 JSON 字节计）。画布将控制系统预设中的块 0 映射为正编号，不改变 L0 生成器或根页 0。导入先构建临时页面并校验端口和连接引用，再替换当前文档；`CanvasModel::RecoverPageIds` 从模型与路由器联合恢复各类编号，`InstallExternalPage` 在编号校验失败时返回 `false`。缓存的自动路径必须通过布局候选几何校验，不能把信号拓扑建立在缓存是否存在之上。
- **模型更新**：`canvas_diagram.cc` 在当前页收集 `Bus Creator` 与同名 `Goto`/`From` 的实际信号依赖，迭代式 Tarjan 按依赖优先的顺序返回强连通分量。将分量内进入创建器的反馈按常量 1 截断后，若有截断再分解一次，剩余的纯标签环可直接合并外部输入求最小不动点。图求值时间与空间均为 O(V + E)，无递归和固定传播轮数。只有完整求值成功且有差异时，才用一个 `kUpdateDiagram` 命令提交字段增量。
- **阶段演进与详细规范索引**：各阶段功能设计、电气/母线 SLD 架构规格及历史验收细节已拆分沉淀至 [`docs/specs/`](specs/) 与 [`docs/guide/`](guide/)（完整演进记录以 `git log` 为准，此处不再追加阶段流水账）。

## 7. 万级规模实测性能基线（Release `-O3`，开启 `enable_channel_nudging = true`）

以下为默认 `LazyHananAStarSolver` + `ChannelNudger` 在 10,000 模块 / 20,000 连线（seed 42，含 15% 超长跨度连线，Windows Clang + Ninja Release，默认 `nudge_distance = 12.0`、`max_nudge_distance = 36.0`，2026-11-30 ~ 2026-12-02 实测）以及 Track C 省网 SLD 模式 3（2026-12-05 实测）基线数据（完整历史 `libavoid` 同台对照记录归档于 Git 标签 `v1-libavoid-baseline`）：

| 场景（10,000 模块 / 20,000 连线 & 省网 SLD） | 指标 | 实测表现 |
| :--- | :--- | :--- |
| 同步 4 线程全图冷启动（`D_cold`） | 总耗时 / 合法率 | **2629.21 ms**（`2424.36 ~ 3741.25 ms`） / **99.53%**（19,906 Valid, 94 DisplayOnly, 0 Failed） |
| 同步单长线局部拖拽（`D_drag`，10 帧） | P50 / P99 | **0.6179 ms**（`0.5948 ~ 0.9534 ms`） / **1.3094 ms**（`1.2673 ~ 2.8134 ms`） |
| 同步单模块拖拽（`A`，200 帧） | P50 / P99 | **0.6975 ms**（`0.6595 ~ 0.8820 ms`） / **3.8733 ms**（`3.1608 ~ 4.0694 ms`） |
| 同步 20 模块框选拖拽（`B20`，200 帧） | P50 / P99 | **3.0049 ms**（`2.8142 ~ 4.0677 ms`） / **5.0469 ms**（`4.0980 ~ 9.7585 ms`） |
| 同步 50 模块框选拖拽（`B50`，200 帧） | P50 / P99 | **11.2775 ms**（`10.0288 ~ 16.0860 ms`） / **27.2224 ms**（`22.3077 ~ 36.8467 ms`） |
| 同步穿插密集连线区（`C`，200 帧） | P50 / P99 | **1.9621 ms**（`1.8456 ~ 2.9496 ms`） / **3.4503 ms**（`3.3997 ~ 9.8407 ms`） |
| 异步 10k 全图冷启动（`async_full`） | 首次可交互 / 收敛总耗时 | **31.4969 ms**（`23.06 ~ 32.17 ms`） / **6458.68 ms**（`6139.41 ~ 6585.86 ms`，99.53% Valid） |
| 异步交互代理（`owner_A_proxy` / `owner_B20_proxy`） | P99 / 收口（`settled_A` / `B20`） | **0.0758 ms** / **0.1372 ms**（settled **`15.8551 ms`** / **`15.6460 ms`**） |
| Track C Mode 3 省网 3,000 节点 / 300 母线 / 3,837 线 | 总耗时 / 直出与回退路由 / 重叠 | **60.69 ms**（历史参考耗时） / **3,435 直出（89.5%）+ 402 跨区/受阻连线标记回退移交 `LocalOrthogonalRouter` 避障** / **0 overlaps** / **0 non_finite** |
| Track C Mode 3 省网 5,000 节点 / 500 母线 / 6,397 线 | 总耗时 / 直出与回退路由 / 重叠 | **116.47 ms**（历史参考耗时，远低于 `< 400 ms` 门禁） / **5,695 直出（89.0%）+ 702 跨区/受阻连线标记回退移交 `LocalOrthogonalRouter` 避障** / **0 overlaps** / **0 non_finite** |
| 画布 Preset `-11` 省网 3,000 节点 / 3,531 线（排版 + 全量回退布线） | 端到端耗时 / 宽高比 / 合法率 | **96.88 ms** / **`1.52:1`（`7042 × 4631`，`15 × 10` 离散列槽网格对齐 + 行内空洞率 `0.0118`）** / **`3,531 Valid (100.00%)` + `0 DisplayOnly`**（初态 `3,531 / 3,531` Valid） |
| `bench_canvas_smoke`（Sync/Async 10k 离线，2026-12-02） | 真实鼠标单块拖拽（Move + Paint）/ 拉框 Drag / 1,296 块松手 / 放大选区重绘 | **`3.17 + 5.46 = 8.62 ms`**（HiDPI **`8.52 ms`**） / **`2.03 ms`**（HiDPI **`1.71 ms`**） / **`1.20 ms`**（HiDPI **`0.57 ms`**） / **`12.52 ms`**（HiDPI **`8.28 ms`**） |

> [!NOTE]
> 早期参考基线详见 Git 标签 `v1-libavoid-baseline` 与上表。截至 2026-12-05，已完成五阶段工程内核建设与商业化桌面重构全四阶段、**10k/20k 交互与渲染热路径专项优化**、**分层自动排版引擎 V3（V3-A/B/C）**、**电气无向图与混合域自动排版 Phase E0–E2** 以及 **电力系统母线与单线图 SLD 全四阶段（Phase S0–S3：线状母线基建与动态插针/拉伸、Track C Modes 1–3 环网/3-2双母线/省网千级大图精排与励磁调速继保混合域联调）**。当时的历史验收结果（含现已退役的交互原型，并非当前清单）：Debug 与 Release `ctest` 均 **142/142 PASS**（含 136 项 `local.*`、`canvas.core`、`canvas.visual_golden`、`canvas.interaction`、`qt.ui_interactions`、`qt.ui_interactions_hidpi` 与 `repo.redlines`），且 `-std=c++17 -O2 -Wall -Wextra` 编译与全量单测零告警通过。

**定机复测**：上表是历史记录，不作跨机器阈值。按[第 15 章](guide/15_testing_and_benchmarks.md#1554-定机复测)用同一台机器、同一工具链与夹具复测省网、常规路由及离屏画布；先核对逐轮正确性和降级计数，再比较各轮指标的中位数与范围。共享环境的单轮检查不更新基线。

**当前验证入口**：`ctest --test-dir <build> -N` 列出当前配置实际注册的测试。基线 `6e26977` 完整构建为 141 项，已无单独的 `canvas.interaction`。当前完整构建包括 `local.*`、`canvas.config.*`、`canvas.core`、`canvas.visual_golden`、`qt.ui_annotation_links`、`qt.ui_project_sessions`、各自使用独立窗口的 `qt.ui_group_*`、1×/2× 的 `qt.ui_icons_*` 与 `qt.ui_marquee_*`、`repo.redlines`、`repo.engineering`、`repo.core_registration` 和单配置 Ninja 专有的 `repo.compiled_layers`。`repo.core_registration` 将编译产物列出的 L0 用例与 CTest 注册清单逐项比较，防止源格式变化导致用例静默漏跑。CI（`.github/workflows/validation.yml`）在 PR 与 `master` 推送上运行 5 个 Job：增量格式检查（`format`）、增量圈复杂度棘轮（`complexity`，`scripts/check_complexity.py`）、Linux 无 Qt 核心 Debug/Release（`core`，启用 `-DLOCALROUTE_WERROR=ON`）、Linux 核心 `sanitizers`（`ASan+UBSan`、`TSan`）以及 Linux Qt 5 离屏 Release（`canvas`，先用 `scripts/check_canvas_tests.py` 核对目标和必需用例再跑全量测试）；Windows Qt 5.12.11 双配置门禁由 `.github/workflows/windows-release.yml`（调用 `scripts/check_windows_release.py`）执行，详情见 [构建与验收指南](guide/02_build_run_debug.md)。代码路径、工具链与规模不同的性能结果单独报告。
