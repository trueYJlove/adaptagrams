# 第 18 章：全仓 178 个源码文件完整索引

## 使用指南

本章收录了仓库中**全部 178 个 C/C++ 头文件与源文件**（涵盖 `include/`、`src/`、`modules/`、`apps/`、`tests/`），按架构层级与对应导读章节分组排列。

- 当你在代码评审、Bug 定位或重构中遇到某个陌生文件时，直接按 `Ctrl+F` 搜索文件名，即可 3 秒看清它的**一句话职责**以及**应该翻开哪一章深入阅读**。
- 本索引与仓库源码保持 100% 完整覆盖（178 / 178，零遗漏）。

---

## 一、L0 纯 C++17 核心路由与自动排版引擎（`include/localroute/` & `src/`，43 个文件）

### 空间索引（对应第 04 章）

| 文件路径 | 所属章节 | 一句话职责 |
| :--- | :--- | :--- |
| `include/localroute/spatial_grid_index.h` | [第 04 章](04_spatial_grid_index.md) | 泛型二维均匀空间网格 `SpatialGrid<Item>` 与 `SpatialGridIndex`（支持溢出桶、联合窄条查询与并发只读） |

### 核心正交布线与 A* 求解器（对应第 05 章）

| 文件路径 | 所属章节 | 一句话职责 |
| :--- | :--- | :--- |
| `include/localroute/local_route_solver.h` | [第 05 章](05_routing_astar_solver.md) | 几何基元（`Point`/`Rect`/`Pin`/`Block`/`Conn`/`Route`）、`Config` 与求解器接口 `LocalRouteSolver` |
| `include/localroute/local_orthogonal_router.h` | [第 05 章](05_routing_astar_solver.md) | 同步路由器 `LocalOrthogonalRouter` 公开 API（拓扑管理、局部增量重算、批量整理与多线程冷启动） |
| `src/geometry_utils.h` | [第 05 章](05_routing_astar_solver.md) | 内部共享几何原语、集中常量、窄缝缓冲（`PinchedBuffer`）与模板化正交路由校验工具 |
| `src/parallel_for.h` | [第 05 章](05_routing_astar_solver.md) | L0 纯 C++17 并发索引循环工具 `ParallelForIndex`，供冷启动与批量并行求解共用 |
| `src/lazy_hanan_a_star_solver.cc` | [第 05 章](05_routing_astar_solver.md) | 默认求解器：非均匀正交坐标离散化、二维阻塞位图、线拥挤惩罚与三阶段方向感知 A* |
| `src/local_orthogonal_router.cc` | [第 05 章](05_routing_astar_solver.md) | 同步路由器核心实现：四级 `SolveOne` 管线、快路径复用、局部窗口补障、全局复验与外环兜底 |
| `src/route_segment_editor.cc` | [第 05 章](05_routing_astar_solver.md) | `MoveRouteSegment()` 手动线段拖拽编辑、正交补丁修复与同源共享主干联动 |
| `src/solder_joints.cc` | [第 05 章](05_routing_astar_solver.md) | `ComputeSolderJoints()` 视口级同源/等势网分叉焊点检测（T 型、共享段端与同网十字） |
| `src/svg_exporter.cc` | [第 05 章](05_routing_astar_solver.md) | `ExportRegionToSvg()` 区域 SVG 调试导出（支持 UTF-8 路径与确定性输出顺序） |

### 局部通道分轨（对应第 06 章）

| 文件路径 | 所属章节 | 一句话职责 |
| :--- | :--- | :--- |
| `src/channel_nudger.h` | [第 06 章](06_channel_nudger.md) | 轻量局部通道分轨器 `ChannelNudger` 接口与不可分簇上报结构定义 |
| `src/channel_nudger.cc` | [第 06 章](06_channel_nudger.md) | 按 `NetKey`/等势网分桶、宽通道弹性分轨、窄缝 `tight_clearance` 降级与双路径回滚校验实现 |

### 异步并发路由器（对应第 07 章）

| 文件路径 | 所属章节 | 一句话职责 |
| :--- | :--- | :--- |
| `include/localroute/async_local_router.h` | [第 07 章](07_async_router_and_threading.md) | 异步非阻塞路由会话 `AsyncLocalRouter` 公开 API（视口优先调度、`Move`/`Poll`/`Settle` 与 `NeedsPoll`） |
| `src/async_local_router.cc` | [第 07 章](07_async_router_and_threading.md) | 双副本隔离、FIFO `pending_ops_` 重放、代际版本回滚、64 线并发冷启动与工作线程异常自愈实现 |

### 分层自动排版 V3（对应第 08 章）

| 文件路径 | 所属章节 | 一句话职责 |
| :--- | :--- | :--- |
| `include/localroute/layered_layout.h` | [第 08 章](08_layered_auto_arrange.md) | 分层自动排版公开接口：`LayoutConfig`、`BlockLayoutHint`、`EdgeLayoutHint`、`LayoutResult` 与调度声明 |
| `src/layout_common_internal.h` | [第 08 章](08_layered_auto_arrange.md) | 排版引擎内部共用基础工具（四向旋转归一化 `NormalizeQuarterTurns`、单位方向向量与哈希） |
| `src/layered_layout_internal.h` | [第 08 章](08_layered_auto_arrange.md) | V3 分层排版内部共享结构体与四阶段子模块契约声明 |
| `src/layered_layout.cc` | [第 08 章](08_layered_auto_arrange.md) | 分层排版总编排器：WCC/3 层嵌套 Area 装箱、可选 RTL 水平镜像包络、质心锚定与质量门禁 |
| `src/layered_layering.cc` | [第 08 章](08_layered_auto_arrange.md) | 延迟感知 FAS 去环、保守反馈单链翻转、Network Simplex / 逆拓扑右推分层与共享虚节点 |
| `src/layered_placement.cc` | [第 08 章](08_layered_auto_arrange.md) | 北南端口代理、Fenwick 超边去交叉、迭代版 Brandes-Kopf 对齐与两级固定障碍消重叠 |
| `src/layered_channel_router.cc` | [第 08 章](08_layered_auto_arrange.md) | 方向感知 HCG + Kahn 走廊超边分轨器、穿层直通轨与高扇出外围总线布线 |

### 电气无向图与混合域排版（对应第 09 章）

| 文件路径 | 所属章节 | 一句话职责 |
| :--- | :--- | :--- |
| `include/localroute/electrical_layout.h` | [第 09 章](09_electrical_and_hybrid_layout.md) | 电气/混合域自动排版公开调度入口：`ComputeAutoLayout()`、`ComputeElectricalLayout()` 与引脚变换接口 |
| `src/electrical_placement_solvers.h` | [第 09 章](09_electrical_and_hybrid_layout.md) | 电气与 SLD 共享几何求解器接口（1D/2D-VPSC、货架装箱、去弓形 PivotMDS 与约束 Stress Majorization） |
| `src/electrical_placement_solvers.cc` | [第 09 章](09_electrical_and_hybrid_layout.md) | PAVA 1D-VPSC、最小重叠轴 2D-VPSC、标签扩展货架装箱、地标 PivotMDS 与应力主化求解实现 |
| `src/electrical_layout_internal.h` | [第 09 章](09_electrical_and_hybrid_layout.md) | 电气排版内部共享结构体、常量与各阶段子模块契约声明 |
| `src/electrical_track_a_ladder.cc` | [第 09 章](09_electrical_and_hybrid_layout.md) | Track A 电力电子梯形主干对齐摆位（`TryPlaceLadderTrackA`）与对称并联支路排布 |
| `src/electrical_track_b_pivot.cc` | [第 09 章](09_electrical_and_hybrid_layout.md) | Track B 二度链收缩-展开、Sparse Pivot Stress 摆位、电势拉普拉斯软锚定与纵横比均衡 |
| `src/electrical_post_placement.cc` | [第 09 章](09_electrical_and_hybrid_layout.md) | 落位后多端口 Hub 象限重分配、受保护 8 态离散朝向优化与局部引脚走廊共线对齐 |
| `src/electrical_layout.cc` | [第 09 章](09_electrical_and_hybrid_layout.md) | `ApplyPhysicalPose()` 与 `ComputeElectricalLayout()` / `ComputeAutoLayout()` 总调度分发入口 |
| `src/electrical_steiner_net.cc` | [第 09 章](09_electrical_and_hybrid_layout.md) | 等电位网并查集聚合、Rail 剥离、HVW-RSMT、正交平面化（`PlanarizeSegments`）与主干缝合 |
| `src/electrical_net_routing.cc` | [第 09 章](09_electrical_and_hybrid_layout.md) | `FlatRectGrid` 开放寻址索引、Trunk-and-Tap、2-Pin 阶梯错轨、三相保序线束与统一穿块验证 |
| `src/hybrid_layout_internal.h` | [第 09 章](09_electrical_and_hybrid_layout.md) | 混合域闭环协同内部共享上下文 `HybridLayoutContext` 与各阶段契约声明 |
| `src/hybrid_layout_coordinator.cc` | [第 09 章](09_electrical_and_hybrid_layout.md) | 混合域总编排器与 Stage 1–3：物理/控制切分、闭环 RTL 检测与开环激励外侧无碰撞贴靠 |
| `src/hybrid_layout_control_zone.cc` | [第 09 章](09_electrical_and_hybrid_layout.md) | 混合域 Stage 4 控制区排布：WCC 切分、双层同心流向选型与固定障碍两级消解 |
| `src/hybrid_layout_corridor.cc` | [第 09 章](09_electrical_and_hybrid_layout.md) | 混合域 Stage 5 跨域走廊布线：域内复验、候选取舍打分、外围逃逸轨与逐边结果合并 |

### 电力母线单线图 Track C（对应第 10 章）

| 文件路径 | 所属章节 | 一句话职责 |
| :--- | :--- | :--- |
| `src/busbar_sld_layout.h` | [第 10 章](10_busbar_sld_layout.md) | Track C 电网单线图（SLD）排版引擎外部入口声明 |
| `src/busbar_sld_internal.h` | [第 10 章](10_busbar_sld_layout.md) | Track C 内部子模块（Mode 1/2/3 与 Stage C3）共享数据结构与函数契约声明 |
| `src/busbar_sld_ring_grid.cc` | [第 10 章](10_busbar_sld_layout.md) | Mode 1 Tarjan BCC 主环正交网格展开、共线串联链对齐、双回线分轨与辐射子树外挂 |
| `src/busbar_sld_substation.cc` | [第 10 章](10_busbar_sld_layout.md) | Mode 2 变电站双母线与 3/2 间隔识别、平行双轨对齐、主轨极性翻转与侧翼目标排序 |
| `src/busbar_sld_pins.cc` | [第 10 章](10_busbar_sld_layout.md) | Stage C3 母线朝向选择、单轴尺寸伸缩、1D 最小间距滑动引脚投影与端头直连 |
| `src/busbar_sld_layout.cc` | [第 10 章](10_busbar_sld_layout.md) | Track C 总调度与 Mode 3 省网多级粗化、Dig-CoLa 跨行对齐、离散列槽格点与自适应走廊 |

### 共享拓扑生成器（对应第 15 章）

| 文件路径 | 所属章节 | 一句话职责 |
| :--- | :--- | :--- |
| `include/localroute/topology_generator.h` | [第 15 章](15_testing_and_benchmarks.md) | 纯 C++17 共享拓扑与控制系统预设生成器公开接口（供预设场景、单测与性能基准共用） |
| `src/topology_generator.cc` | [第 15 章](15_testing_and_benchmarks.md) | `GenerateTopology()` 与 `GenerateControlSystemTopology()` 的确定性拓扑生成实现 |

---

## 二、L1 无 GUI 领域与配置内核（`modules/canvas_core/`，23 个文件，对应第 11 章）

| 文件路径 | 所属章节 | 一句话职责 |
| :--- | :--- | :--- |
| `modules/canvas_core/include/canvas/core/block_registry.h` | [第 11 章](11_canvas_core.md) | 统一语义块目录 `BlockRegistry`、`BlockDescriptor` 与数值直显能力元数据声明 |
| `modules/canvas_core/include/canvas/core/canvas_document.h` | [第 11 章](11_canvas_core.md) | 多页隔离文档 `CanvasDocument`、`PageSession`、面包屑与层级导航历史声明 |
| `modules/canvas_core/include/canvas/core/canvas_geometry_core.h` | [第 11 章](11_canvas_core.md) | 纯 C++17 共享正交几何、引脚基址常量与 `PortRotationMode` 端口随转算法 |
| `modules/canvas_core/include/canvas/core/canvas_model.h` | [第 11 章](11_canvas_core.md) | 领域模型 `CanvasModel`、`BlockKind`、`PhysicalDomain`、14 态 `PortValueState` 与视觉数据结构 |
| `modules/canvas_core/include/canvas/core/command_engine.h` | [第 11 章](11_canvas_core.md) | 纯 C++17 `ICanvasCommand`、`CommandStack`（101 步上限/合并/宏）与 `ScopedTransaction` 声明 |
| `modules/canvas_core/include/canvas/core/config_service.h` | [第 11 章](11_canvas_core.md) | 外置 JSON 热配置服务 `ConfigService` 与统一 `QSettings` 工厂声明 |
| `modules/canvas_core/include/canvas/core/interaction_config.h` | [第 11 章](11_canvas_core.md) | 框选策略、缩放边界、吸附容差、交叉样式、Minimap、悬停延时与 V3 自动排版配置结构 |
| `modules/canvas_core/include/canvas/core/model_serializer.h` | [第 11 章](11_canvas_core.md) | 版本化（`schema_version=1`）多层级工程 `.json` 序列化器 `ModelSerializer` 与 `SchemaMigrator` |
| `modules/canvas_core/include/canvas/core/selection_model.h` | [第 11 章](11_canvas_core.md) | 混合选区 `SelectionModel`（块/线/悬空线/Area/注释、参考基准对象与焦点管理）声明 |
| `modules/canvas_core/include/canvas/core/snap_engine.h` | [第 11 章](11_canvas_core.md) | 四级优先级（`Port > Center > Edge > Grid`）与滞后锁存对齐引擎 `SnapEngine` 声明 |
| `modules/canvas_core/include/canvas/core/spatial_scene_index.h` | [第 11 章](11_canvas_core.md) | 安全 AABB 空间索引 `SpatialSceneIndex` 封装声明（防止重复插入与陈旧格残影） |
| `modules/canvas_core/include/canvas/core/symbol_evaluator.h` | [第 11 章](11_canvas_core.md) | 纯 C++17 `ISymbolEvaluator` 表达式求值契约与 `DefaultSymbolEvaluator` 声明 |
| `modules/canvas_core/include/canvas/core/theme_config.h` | [第 11 章](11_canvas_core.md) | `ThemeTokens` 出厂常量、`ThemeConfig`、`SampleTimePalette`（13 槽双预设）与 `ClampBlockDimensions` |
| `modules/canvas_core/src/block_registry.cc` | [第 11 章](11_canvas_core.md) | 47 类内建语义块（含控制、激励源、电气与电力 SLD 元件）注册、混合端口真值与排序搜索实现 |
| `modules/canvas_core/src/canvas_document.cc` | [第 11 章](11_canvas_core.md) | 多页会话创建、父子层级切换、面包屑生成与导航历史截断实现 |
| `modules/canvas_core/src/canvas_model.cc` | [第 11 章](11_canvas_core.md) | `CanvasModel`、`BuildConnectionNetIds()`（无向等势网并查集）、7 条预览裁决与 `ExpandTeXSymbols()` |
| `modules/canvas_core/src/command_engine.cc` | [第 11 章](11_canvas_core.md) | `CommandStack` 上限淘汰、`MergeId` 连续合并与 `ScopedTransaction` 事务提交/回滚实现 |
| `modules/canvas_core/src/config_service.cc` | [第 11 章](11_canvas_core.md) | 目录级 `QFileSystemWatcher` + 100 ms 防抖热重载、JSON 安全解析校验与 `QSaveFile` 原子写回 |
| `modules/canvas_core/src/model_serializer.cc` | [第 11 章](11_canvas_core.md) | Windows 原子 `QSaveFile` 5 次重试存盘、加载期 `5×5` 尺寸钳制、畸形 JSON 防御与失效 Viewmark 标灰 |
| `modules/canvas_core/src/selection_model.cc` | [第 11 章](11_canvas_core.md) | `SelectionModel` 混合选区维护、参考对象自动递补与删除后生命周期裁剪实现 |
| `modules/canvas_core/src/snap_engine.cc` | [第 11 章](11_canvas_core.md) | 缩放自适应吸附容差计算与双向滞后锁存对齐逻辑实现 |
| `modules/canvas_core/src/spatial_scene_index.cc` | [第 11 章](11_canvas_core.md) | 基于 `SpatialGrid` 的安全 `Upsert`/`Remove`/`Query`/`Clear` 场景空间索引实现 |
| `modules/canvas_core/src/symbol_evaluator.cc` | [第 11 章](11_canvas_core.md) | 递归下降算术/乘方、`pi`/`e` 常量与工作区变量表求值实现 |

---

## 三、L2 无 QWidget 六层渲染引擎（`modules/canvas_render/`，18 个文件，对应第 12 章）

| 文件路径 | 所属章节 | 一句话职责 |
| :--- | :--- | :--- |
| `modules/canvas_render/include/canvas/render/block_symbol_painter.h` | [第 12 章](12_canvas_render.md) | 纯 `Qt5::Gui` 矢量图元绘制 `DrawBlockVectorSymbol()` 与 2x 图标生成器 `RenderBlockDescriptorIconImage()` |
| `modules/canvas_render/include/canvas/render/render_cache_manager.h` | [第 12 章](12_canvas_render.md) | HiDPI `ContentPreview` 离屏 `QImage` LRU 缓存与单帧暂存缓冲 `RenderFrameScratch` 声明 |
| `modules/canvas_render/include/canvas/render/render_pass.h` | [第 12 章](12_canvas_render.md) | `IRenderPass` 抽象接口、只读场景快照 `RenderSceneSnapshot` 与 `RenderPipeline` 声明 |
| `modules/canvas_render/include/canvas/render/render_passes.h` | [第 12 章](12_canvas_render.md) | 6 层内置 `RenderPass`、`CallbackRenderPass`、`FormatBlockFaceParameter()` 与 `ResolveDomainColor()` |
| `modules/canvas_render/include/canvas/render/tunnel_crossing_math.h` | [第 12 章](12_canvas_render.md) | 精确分段线性 Tunnel 交叉零白底透明间隙数学求解器声明 |
| `modules/canvas_render/include/canvas/render/viewport_camera.h` | [第 12 章](12_canvas_render.md) | 视口投影相机 `ViewportCamera`（锚点缩放、`FitRect`、`Reset100KeepingCenter` 与世界/屏幕变换） |
| `modules/canvas_render/src/block_symbol_painter_internal.h` | [第 12 章](12_canvas_render.md) | 矢量符号绘制内部辅助声明（`MakeCosmeticPen`、`DrawCrispFaceText`、`DrawPhysicalComponentSymbol`） |
| `modules/canvas_render/src/block_symbol_painter.cc` | [第 12 章](12_canvas_render.md) | 控制模块、信号源、母线矢量符号及描述符 2x 预览位图渲染实现 |
| `modules/canvas_render/src/physical_symbol_painter.cc` | [第 12 章](12_canvas_render.md) | 20 类电气与电力系统物理元件原理图矢量符号绘制实现 |
| `modules/canvas_render/src/render_cache_manager.cc` | [第 12 章](12_canvas_render.md) | DPR/版本号感知缓存失效策略与子系统 `ContentPreview` 离屏合成实现 |
| `modules/canvas_render/src/render_passes_internal.h` | [第 12 章](12_canvas_render.md) | 渲染通道内部共享工具声明（颜色转换、物理域配色与相机矩阵应用） |
| `modules/canvas_render/src/render_passes.cc` | [第 12 章](12_canvas_render.md) | 渲染通道公共辅助、参数面板格式化与单源 `ResolveDomainColor()` 实现 |
| `modules/canvas_render/src/signal_crossing_pass.cc` | [第 12 章](12_canvas_render.md) | Layer 2 `SignalAndCrossingPass`：控制/物理连线、两遍法蓝晕、Tunnel/Hop 交叉与焊点绘制 |
| `modules/canvas_render/src/block_annotation_pass.cc` | [第 12 章](12_canvas_render.md) | Layer 3/4 `BlockAndAnnotationPass`：模块边框、软阴影 LOD、端口折角/方框与富文本注释绘制 |
| `modules/canvas_render/src/overlay_passes.cc` | [第 12 章](12_canvas_render.md) | Layer 0/1/4/5 `GridBackgroundPass`、`AreaPass`、`InteractionPreviewPass` 与 `ScreenOverlayPass` 实现 |
| `modules/canvas_render/src/render_pipeline.cc` | [第 12 章](12_canvas_render.md) | 6 层按序绘制调度 `RenderFrame()` 与离屏高分屏位图渲染入口 `RenderToImage()` |
| `modules/canvas_render/src/tunnel_crossing_math.cc` | [第 12 章](12_canvas_render.md) | 零白底净空（`alpha=0`）计算与重叠交叉斜坡截断拆分算法实现 |
| `modules/canvas_render/src/viewport_camera.cc` | [第 12 章](12_canvas_render.md) | 相机仿射坐标变换、鼠标锚点缩放与视口边界拟合计算实现 |

---

## 四、L2 无 QWidget 交互状态机（`modules/canvas_interaction/`，9 个文件，对应第 13 章）

| 文件路径 | 所属章节 | 一句话职责 |
| :--- | :--- | :--- |
| `modules/canvas_interaction/include/canvas/interaction/builtin_tools.h` | [第 13 章](13_canvas_interaction.md) | 12 个内建交互工具装配入口 `RegisterDefaultInteractionTools()` 声明 |
| `modules/canvas_interaction/include/canvas/interaction/input_events.h` | [第 13 章](13_canvas_interaction.md) | 零 QWidget 轻量值类型输入事件 `PointerEvent`、`WheelEvent`、`KeyEvent` 与 `KeyMod` |
| `modules/canvas_interaction/include/canvas/interaction/interaction_controller.h` | [第 13 章](13_canvas_interaction.md) | `InteractionController` 工具状态切换、快捷键分发与交互预览叠层回调声明 |
| `modules/canvas_interaction/include/canvas/interaction/interaction_tool.h` | [第 13 章](13_canvas_interaction.md) | `IInteractionTool` 工具接口、`IInteractionHost` 宿主契约与 `CanvasMode` 枚举声明 |
| `modules/canvas_interaction/include/canvas/interaction/shortcut_registry.h` | [第 13 章](13_canvas_interaction.md) | `ShortcutRegistry` 快捷键表与 `Inline Editing Guard` 隔离契约声明 |
| `modules/canvas_interaction/src/editing_tools.cc` | [第 13 章](13_canvas_interaction.md) | 7 个编辑工具实现：Wiring、WireEdit、ResizeBlock(5×5)、AreaEdit、Annotation、SubsystemPort、FormatPainter |
| `modules/canvas_interaction/src/interaction_controller.cc` | [第 13 章](13_canvas_interaction.md) | 工具注册切换、事件转发、`Esc`/撤销/模式切换与虚拟时钟步进调度实现 |
| `modules/canvas_interaction/src/selection_nav_tools.cc` | [第 13 章](13_canvas_interaction.md) | 5 个选择导航工具实现：IdleSelect、MoveBlocks(Snap)、Marquee(含空框选)、PanSpace(Fit/Minimap)、ZoomBox |
| `modules/canvas_interaction/src/shortcut_registry.cc` | [第 13 章](13_canvas_interaction.md) | 默认快捷键表注册（`RegisterDefaults`）与编辑态按键隔离解析（`Resolve`）实现 |

---

## 五、L3/L4 Qt5 商业工作台与桌面入口（`modules/canvas_widgets/` & `apps/canvas_app/`，61 个文件，对应第 14 章）

| 文件路径 | 所属章节 | 一句话职责 |
| :--- | :--- | :--- |
| `modules/canvas_widgets/canvas_geometry.h` | [第 14 章](14_canvas_widgets_and_app.md) | 过渡桥接头：封装 `canvas_geometry_core.h` 并补充 `QPointF`/`QRectF`/`QPolygonF` 适配辅助 |
| `modules/canvas_widgets/canvas_model.h` | [第 14 章](14_canvas_widgets_and_app.md) | Strangler-Fig 过渡转发头：将 `canvas::core` 领域模型符号导入工作台命名空间 |
| `modules/canvas_widgets/interaction_config.h` | [第 14 章](14_canvas_widgets_and_app.md) | Strangler-Fig 过渡转发头：导出 `canvas::core::InteractionConfig` 及策略枚举 |
| `modules/canvas_widgets/theme_tokens.h` | [第 14 章](14_canvas_widgets_and_app.md) | Strangler-Fig 过渡转发头：导出 `ThemeTokens`、`ThemeConfig`、`SampleTimePalette` 与 `ClampBlockDimensions` |
| `modules/canvas_widgets/canvas_widget_types.h` | [第 14 章](14_canvas_widgets_and_app.md) | `CanvasWidget` 内部共享数据结构（`CanvasPageSnapshot`、`CachedRoute`、`NavHistoryEntry`、可见线段桶） |
| `modules/canvas_widgets/canvas_render_helpers.h` | [第 14 章](14_canvas_widgets_and_app.md) | 渲染与路由配置轻量辅助（`BuildRouterConfig`、`BranchParentOverlayTrunk`、`Layer2RenderState`） |
| `modules/canvas_widgets/canvas_widget.h` | [第 14 章](14_canvas_widgets_and_app.md) | 核心画布控件 `CanvasWidget` 类声明（含 `friend struct CanvasTestPeer;` 零测试钩子隔离） |
| `modules/canvas_widgets/canvas_widget.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 画布构造、世界边界维护、安全异步轮询 `SafePollAsync()`、命令压栈与瞬态交互清理 |
| `modules/canvas_widgets/canvas_commands.h` | [第 14 章](14_canvas_widgets_and_app.md) | 轻量增量撤销载体 `EditPayload` 与 `QUndoCommand` 子类 `CanvasEditCommand` 声明 |
| `modules/canvas_widgets/canvas_commands.cc` | [第 14 章](14_canvas_widgets_and_app.md) | `CanvasEditCommand` 撤销/重做回放与连续方向键微调 `mergeWith()`（MergeId 1001）实现 |
| `modules/canvas_widgets/canvas_cursors.h` | [第 14 章](14_canvas_widgets_and_app.md) | 高分屏自定义矢量光标工厂接口声明 |
| `modules/canvas_widgets/canvas_cursors.cc` | [第 14 章](14_canvas_widgets_and_app.md) | DPR 感知自定义光标位图渲染与 `CursorCache` 缓存实现 |
| `modules/canvas_widgets/canvas_config_and_modes.cc` | [第 14 章](14_canvas_widgets_and_app.md) | `ConfigService` 绑定、主题/交互热更新、路由/交叉/视觉预览模式切换与跨屏 DPR 同步 |
| `modules/canvas_widgets/canvas_cache_ops.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 路线渲染缓存 `route_cache_`、引脚连接索引与 `SpatialSceneIndex` 增量同步维护 |
| `modules/canvas_widgets/canvas_model_ops.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 模型查询、选区状态判定、视口缩略图抓取与 Viewmark 书签有效性维护/跳转 |
| `modules/canvas_widgets/canvas_edit_commands.cc` | [第 14 章](14_canvas_widgets_and_app.md) | `Undo`/`Redo` 调度、`ApplyEditPayload()` 事务回放、`RouteAll()` 与 SVG 视口导出 |
| `modules/canvas_widgets/canvas_auto_arrange.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 一键自动排版 `ArrangeSystemAutomatically()`、`InferElectricalRole()` 与 `InferPhaseIndex()` 桥接实现 |
| `modules/canvas_widgets/canvas_editing.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 模板建块、剪贴板复制/剪切/粘贴、删除、对齐/分布/尺寸匹配与 `Ctrl+G` 创建子系统 |
| `modules/canvas_widgets/canvas_dialogs_and_ports.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 子系统边沿端口增删移动、断点列表/调试步进对话框与仿真状态交互 |
| `modules/canvas_widgets/canvas_action_bar.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 悬浮操作栏同步、紧凑视口浮层防重叠排布 `LayoutOverlayWidgets()` 与多选包围盒判定 |
| `modules/canvas_widgets/canvas_hit_test.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 模块、端口、缩放手柄、连线/端点/拐点、徽标、Area 与多选外框边带的缩放自适应命中测试 |
| `modules/canvas_widgets/canvas_snapping.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 块拖拽 Smart Guides 吸附、拖块自动切分信号线与预连接预览提交 |
| `modules/canvas_widgets/canvas_inline_editor.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 原位名称/参数表达式内联编辑、实时估值浮窗与双栏 `QuickInsertPopup` 触发管理 |
| `modules/canvas_widgets/canvas_keyboard.cc` | [第 14 章](14_canvas_widgets_and_app.md) | `keyPressEvent`/`keyReleaseEvent` 接入 `ShortcutRegistry`、`Space` 多义手势与模式热键处理 |
| `modules/canvas_widgets/canvas_mouse_press.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 滚轮锚点缩放、触摸板手势、空闲光标更新与鼠标按下外层分发 |
| `modules/canvas_widgets/canvas_mouse_press_primary.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 主画布左键/右键按下核心状态机（块/线/端口/分支/Area/注释/框选起手） |
| `modules/canvas_widgets/canvas_mouse_move.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 鼠标移动拖拽更新（块/线/缩放/拉线/框选/平移）与画布边缘自动滚屏定时器 |
| `modules/canvas_widgets/canvas_mouse_release.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 实时框选更新 `UpdateRubberBandLiveSelection()`、鼠标松手收口与双击进子系统/编辑 |
| `modules/canvas_widgets/canvas_dnd_and_menu.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 元件库拖放、焦点丢失保护、`showEvent`/`resizeEvent` 居中归位与上下文右键菜单 |
| `modules/canvas_widgets/canvas_wiring_drag.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 端口兼容性校验、4 种分支拉线手势与母线空白处动态插针创建/孤立引脚修剪 |
| `modules/canvas_widgets/canvas_wiring_heal.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 悬空红虚线创建、Shift 断离边界线、删块后 `Signal Line Healing` 自愈与拖拽收尾 |
| `modules/canvas_widgets/canvas_wiring_commit.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 活动拖拽统一原子落盘 `CommitActiveDrag()` 与 `Esc` 无损回滚 `CancelActiveDrag()` |
| `modules/canvas_widgets/canvas_navigation.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 相机委托、140 ms 三次缓出平滑拟合动画 `AnimateCameraTo()`、`FitAll()` 与视图历史导航 |
| `modules/canvas_widgets/canvas_selection_nav.cc` | [第 14 章](14_canvas_widgets_and_app.md) | Selection Mode 键盘焦点跳转（`Arrow`/`Ctrl+Home`/`Ctrl+Space`）与方向键微调 |
| `modules/canvas_widgets/canvas_render_pipeline_host.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 实时 `RenderPipeline` 初始化 `InitRenderPipeline()`、`paintEvent()`、Layer 1 Area 与 Trace 蒙版 |
| `modules/canvas_widgets/canvas_render_signals.cc` | [第 14 章](14_canvas_widgets_and_app.md) | Layer 2 控制与物理信号线、两遍法选中高亮与分支父干线裁剪绘制 |
| `modules/canvas_widgets/canvas_render_signal_crossings.cc` | [第 14 章](14_canvas_widgets_and_app.md) | Layer 2 X/Y 轴 64 分桶正交交叉求解、连续 `QLinearGradient` 渐隐与高密度分档批绘 |
| `modules/canvas_widgets/canvas_render_signal_badges.cc` | [第 14 章](14_canvas_widgets_and_app.md) | Layer 2 焊点、实心入线箭头、悬空红虚线、维数标签、采样率与 Port Value 徽标绘制 |
| `modules/canvas_widgets/canvas_render_blocks.cc` | [第 14 章](14_canvas_widgets_and_app.md) | Layer 3 视口裁剪模块本体、7 层柔边阴影、连续缩放黑框、矢量符号与 `ContentPreview` 绘制 |
| `modules/canvas_widgets/canvas_render_overlays.cc` | [第 14 章](14_canvas_widgets_and_app.md) | Layer 4/5 交互预览、批量选框轮廓、离屏缓存 Minimap 鸟瞰图与右上角诊断 HUD 绘制 |
| `modules/canvas_widgets/canvas_overlays.h` | [第 14 章](14_canvas_widgets_and_app.md) | 浮动子控件声明：QuickInsert、HintsPanel、EditorPalette、TraceNavBar、ActionBar、TimingLegend 等 |
| `modules/canvas_widgets/canvas_overlay_bars.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 双栏快捷插入浮窗 `QuickInsertPopup` 实现（`BlockRegistry::Search()` 即时检索与建注释入口） |
| `modules/canvas_widgets/canvas_overlay_widgets.cc` | [第 14 章](14_canvas_widgets_and_app.md) | `HintsPanelWidget`、左侧 `EditorPaletteWidget`、`TraceNavBarWidget`、`FloatingActionBarWidget` 与 `EditTimeCardPopup` 实现 |
| `modules/canvas_widgets/canvas_overlay_dialogs.cc` | [第 14 章](14_canvas_widgets_and_app.md) | `ShortcutsHelpDialog`、`TimingLegendDialog`、`PortValuePopover`、`BusElementPicker` 与 Viewmarks 画廊 |
| `modules/canvas_widgets/canvas_presets.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 路由器安装 `InstallInitialRouter()`、状态重置与控制/工业示范预设（Modeling Showcase 等） |
| `modules/canvas_widgets/canvas_presets_electrical.cc` | [第 14 章](14_canvas_widgets_and_app.md) | Boost 变换器、闭环控制、三相隔离、IEEE 9-Bus、32 间隔变电站与 3000 节点省网预设 |
| `modules/canvas_widgets/canvas_preset_real_grid_data.h` | [第 14 章](14_canvas_widgets_and_app.md) | 真实 426 站省级电网（Preset `-12`）静态数据表结构体声明 |
| `modules/canvas_widgets/canvas_preset_real_grid_data.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 真实 426 站 1,338 节点省级电网拓扑静态数据定义 |
| `modules/canvas_widgets/canvas_preset_real_grid.cc` | [第 14 章](14_canvas_widgets_and_app.md) | `LoadPresetRealProvincialGrid1338()` 加载真实省网数据并构建物理与母线拓扑 |
| `modules/canvas_widgets/ui_icons.h` | [第 14 章](14_canvas_widgets_and_app.md) | 工作台 SVG 图标枚举与 `Qt5::Svg` 图标加载工厂接口声明 |
| `modules/canvas_widgets/ui_icons.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 基于 `QIconEngine::ScaledPixmapHook` 的 HiDPI 状态着色矢量图标引擎 `UiSvgIconEngine` 实现 |
| `modules/canvas_widgets/library_widget.h` | [第 14 章](14_canvas_widgets_and_app.md) | `BlockTemplate` 与分类可搜索元件库面板 `LibraryWidget` 声明 |
| `modules/canvas_widgets/library_widget.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 由 `BlockRegistry::Default()` 驱动的过滤树、2x 矢量图标与拖拽建块 MIME 封装实现 |
| `modules/canvas_widgets/model_browser_widget.h` | [第 14 章](14_canvas_widgets_and_app.md) | 独立模型层次浏览器 `ModelBrowserWidget` 与 `HierarchyTreeNode` 声明 |
| `modules/canvas_widgets/model_browser_widget.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 模型层级树构建、2x HiDPI 矢量图标及当前页/新标签页/独立窗口点击导航实现 |
| `modules/canvas_widgets/property_inspector_widget.h` | [第 14 章](14_canvas_widgets_and_app.md) | 4 页上下文敏感属性检查器 `PropertyInspectorWidget` 类声明 |
| `modules/canvas_widgets/property_inspector_widget.cc` | [第 14 章](14_canvas_widgets_and_app.md) | Overview / Block / Signal / Multi-Selection 四套检查器页面构建与画布双向同步实现 |
| `modules/canvas_widgets/main_window.h` | [第 14 章](14_canvas_widgets_and_app.md) | 桌面工作台主窗体 `MainWindow` 声明（多标签页、双侧栏与 `friend struct CanvasTestPeer;`） |
| `modules/canvas_widgets/main_window.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 主窗体生命周期、预设下拉分发、工具栏/状态栏同步、多标签信号校验与工程原子保存保护 |
| `modules/canvas_widgets/main_window_menus.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 顶部 `QMenuBar`（File/Edit/View/Simulation/Debug/Help）与左右双侧 Dock 面板装配实现 |
| `apps/canvas_app/main.cc` | [第 14 章](14_canvas_widgets_and_app.md) | 唯一桌面可执行入口 `canvas_app`：解析 `--hidpi`/`--scale`/`--config-dir`、Fusion 风格与字体初始化 |

---

## 六、测试套件与性能基准（`tests/`，24 个 C/C++ 文件，对应第 15 章）

> 加上前面 L0 表格中归属第 15 章的 `include/localroute/topology_generator.h` 与 `src/topology_generator.cc`，第 15 章共涵盖 26 个 C/C++ 文件。

| 文件路径 | 所属章节 | 一句话职责 |
| :--- | :--- | :--- |
| `tests/topology_generator.h` | [第 15 章](15_testing_and_benchmarks.md) | 兼容转发头，仅 `#include "localroute/topology_generator.h"` |
| `tests/test_assert.h` | [第 15 章](15_testing_and_benchmarks.md) | L0 单元测试统一轻量断言宏 `CHECK(x)` 定义 |
| `tests/test_constants.h` | [第 15 章](15_testing_and_benchmarks.md) | L0 单元测试共享默认引脚 ID、模块尺寸与正交容差常量 |
| `tests/local_router_test_helpers.h` | [第 15 章](15_testing_and_benchmarks.md) | L0 测试几何/重叠/路线校验辅助函数与全部 135 个 `Test*()` 前置声明 |
| `tests/local_router_test.cc` | [第 15 章](15_testing_and_benchmarks.md) | `test_unit` 主入口与 `kCases[]` 135 项分域单测调度表 |
| `tests/local_router_routing_test.cc` | [第 15 章](15_testing_and_benchmarks.md) | L0 路由域 60 项单测：空间网格、窄缝避障、通道分轨、手调线、焊点与异步并发压测 |
| `tests/local_router_layered_test.cc` | [第 15 章](15_testing_and_benchmarks.md) | L0 分层排版域 26 项单测：反馈翻转、Network Simplex、BK 对齐、嵌套 Area 与 10k 走廊速度 |
| `tests/local_router_electrical_test.cc` | [第 15 章](15_testing_and_benchmarks.md) | L0 电气混合域 32 项单测：等势网、HVW-RSMT、Track A/B、8 态朝向、混合 RTL 与三相线束 |
| `tests/local_router_busbar_test.cc` | [第 15 章](15_testing_and_benchmarks.md) | L0 母线 SLD 域 14 项单测：IEEE 9-Bus、32 间隔 3/2 变电站、双母线与 3k/5k 省网 Mode 3 |
| `tests/bench_large_scale.cc` | [第 15 章](15_testing_and_benchmarks.md) | L0 性能基准 `bench_large_scale`：1k–10k 路由场景（`D_cold`/`D_drag`/`A`/`B20`/`B50`/`C`/`async`）与 3k/5k 省网基准 |
| `tests/core/canvas_core_test.cc` | [第 15 章](15_testing_and_benchmarks.md) | L1 `test_canvas_core` 无头单测：配置热重载、块目录、模型、选区、吸附、撤销栈、求值器与序列化 |
| `tests/visual/visual_golden_test.cc` | [第 15 章](15_testing_and_benchmarks.md) | L2 `test_visual_golden` 无 QWidget 离屏像素黄金测试：Tunnel 缺口、阴影 LOD、缩放淡化与矢量符号 |
| `tests/interaction/canvas_test_driver.h` | [第 15 章](15_testing_and_benchmarks.md) | L2 无头交互测试宿 `CanvasTestDriver` 类声明（实现 `IInteractionHost`） |
| `tests/interaction/canvas_test_driver.cc` | [第 15 章](15_testing_and_benchmarks.md) | `CanvasTestDriver` 事件注入、内存模型与离屏渲染驱动实现 |
| `tests/interaction/canvas_interaction_test.cc` | [第 15 章](15_testing_and_benchmarks.md) | L2 `test_canvas_interaction` 端到端单测：覆盖全部 12 个内建 `IInteractionTool` 与编辑态守卫 |
| `tests/ui/canvas_test_peer.h` | [第 15 章](15_testing_and_benchmarks.md) | L3 测试专用友元对等体 `CanvasTestPeer` 声明（承载全部 41 个 UI 探测与模拟钩子） |
| `tests/ui/canvas_test_peer.cc` | [第 15 章](15_testing_and_benchmarks.md) | `CanvasTestPeer` 模拟鼠标/键盘/滚轮/拖拽/缩放与动作栏调用实现 |
| `tests/ui/ui_test_common.h` | [第 15 章](15_testing_and_benchmarks.md) | L3 UI 回归共享上下文 `UiTestContext`、`require()` 断言与 4 组套件声明 |
| `tests/ui/ui_test_runner.cc` | [第 15 章](15_testing_and_benchmarks.md) | `test_canvas_ui` 主入口：解析 `--hidpi` / `--capture-ui` 并调度 4 组 UI 离屏回归 |
| `tests/ui/ui_test_interactions.cc` | [第 15 章](15_testing_and_benchmarks.md) | L3 基础交互、导航手势、分支自愈、Stage 0–4 与 Phase A 工作台回归套件 |
| `tests/ui/ui_test_layout_and_power.cc` | [第 15 章](15_testing_and_benchmarks.md) | L3 Auto Arrange V3、Phase E1/E2 混合闭环与 Phase S0/S1/S2 电力系统单线图回归套件 |
| `tests/ui/ui_test_batches12.cc` | [第 15 章](15_testing_and_benchmarks.md) | L3 子系统信号保留、预设 `-9/-10/-11` 与 UI Batch 1/2 回归套件 |
| `tests/ui/ui_test_batch3.cc` | [第 15 章](15_testing_and_benchmarks.md) | L3 UI Batch 3/4 连续缩放着色、裁剪与高密度交互回归套件 |
| `tests/bench/canvas_bench_runner.cc` | [第 15 章](15_testing_and_benchmarks.md) | L3 `bench_canvas_smoke`：10k 真实交互帧耗时冒烟与 `--bench-preset11` 3k 省网端到端压测 |

---

## 自查核对

- **覆盖统计**：L0（43）+ L1（23）+ L2 Render（18）+ L2 Interaction（9）+ L3/L4 Widgets & App（61）+ Tests（24）= **178 / 178 个文件**。
- 新增源码文件时，请同步在对应架构章节与本章索引表中补充条目，保持导读与仓库 1:1 对齐。
