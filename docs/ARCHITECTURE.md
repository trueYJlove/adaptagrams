# Local Orthogonal Router 架构设计与 API 接入说明

本文档对应仓库精简后的纯 C++17 正交布线引擎（命名空间 `localroute`），遵循 Google C++ Style Guide（仓库根目录 `.clang-format` 采用 `BasedOnStyle: Google`），涵盖整体分层架构、核心算法原理、线程模型、配置参数说明及 C++ / GUI 接入范例。

> **配套设计文档导航**：商业画布 UI、视觉、快捷键状态机与外置校准参数权威行为规格见 [docs/specs/canvas_ui_spec.md](specs/canvas_ui_spec.md)；分层自动排版（Auto Arrange V3）权威行为规格见 [docs/specs/auto_arrange_spec.md](specs/auto_arrange_spec.md)；电气无向图与混合域自动排版规格见 [docs/specs/electrical_hybrid_layout_spec.md](specs/electrical_hybrid_layout_spec.md)；关键技术选型与重大行为取舍决策记录见 [docs/adr/](adr/)。

## 1. 设计目标、核心原则与工程契约

本引擎面向大规模电气拓扑与框图建模软件，针对 **1,000 ~ 10,000+ 模块、2,000 ~ 20,000+ 连线** 的交互式编辑场景设计，以专业框图编辑器的四大核心交互/布线原则作为长期架构准绳：

1. **最小扰动原则（Minimum Disturbance）**：智能布线的首要目标不是每次都重算全局最短路，而是**尽可能少地打扰已有布局**——拖动模块时非关联连线保持绝对静止；框选多块移动时内部拓扑刚性平移，仅外部连线重算；用户手动调整过的线段（`Route::user_modified = true`）在后续移动与分轨中应尽量保留，且模块层级遵循所见即所得（拖拽不临时置顶）。
2. **交互态与整理态严格分层**：高频交互拖拽追求亚毫秒级响应与低扰动（保持 `occupied_wires = nullptr`）；只有在用户显式触发 `AutoRouteConnectors`（`整理选中线 (Auto-route)`）或全图整理时，才执行更彻底的避障、拥挤分流（`wire_overlap_penalty`）与通道分轨。
3. **同源分线与动态焊点（Branching & Solder Joints）**：同一源引脚 `(src, sp)` 扇出的多条连线在视觉上共享主干并在分叉处以实心焊点（`ComputeSolderJoints`）明确标识连通；不同源连线的正交交叉则通过跳线弧（Line Hops）清晰区分“跨过不连通”。
4. **可预测的避障与直线保持（Orthogonal Avoidance & Preserve Straightness）**：常规连线保持严格正交避障与引脚出线方向约束；当拖动单模块使端口近似对齐时提供直线吸附（Smart Guides），保持无拐直线；当模块重叠无法避障时提供不反转引脚方向的确定性外环兜底。

在此原则之上，工程实现严格恪守以下四条底层契约：

1. **零外部依赖、纯 C++17**：核心静态库 `local_router` 仅依赖 C++17 标准库与 `Threads::Threads`，无 `libavoid` 或任何第三方库依赖，跨平台支持 Windows（MSVC / Clang）与 Linux（GCC / Clang）。
2. **严格“移模块压线，线不动”**：拖动或编辑模块时**仅重算与移动模块直接相连的连线**，其余非关联连线保持绝对静止（允许临时穿模），不维护全局线段索引，从根本上避免无关连线跳变与拖动帧率抖动。
3. **严格全局几何复验**：所有候选路径（包括快路径复用、L/Z 候选与 A* 输出）均需通过基于完整 `SpatialGridIndex` 的全局碰撞、正交性、缓冲净空与引脚出线方向复验，绝不将漏障或退化直连误报为 `Status::kValid`。
4. **UI 线程与计算解耦**：同时提供同步批量接口（`LocalOrthogonalRouter`）与非阻塞异步会话接口（`AsyncLocalRouter`），后者保证 UI 主线程单帧提交与取回处于亚毫秒级。

## 2. 模块分层与文件职责

```text
include/localroute/
├── local_route_solver.h       # 几何基元、Config、Route 与求解器抽象 LocalRouteSolver
├── spatial_grid_index.h       # 泛型二维均匀空间网格 SpatialGrid<Item> 与 SpatialGridIndex
├── local_orthogonal_router.h  # 同步模型管理、指定连线重路由、局部窗口调度、全局复验与并发冷启动
├── async_local_router.h       # 异步后台工作线程会话、视口优先调度与过期结果丢弃
├── layered_layout.h           # 控制/数据流框图分层自动排版接口（LayoutConfig / BlockLayoutHint / LayoutResult）
├── electrical_layout.h        # 电气无向图 / 混合域自动排版调度器（ComputeAutoLayout）、HVW-RSMT 与 TransformPhysicalBlockPins 接口
└── topology_generator.h       # 纯 C++17 共享拓扑与控制系统预设生成器接口（供 canvas_widgets 预设与 L0 单测/基准共用，实现已下沉至 src/topology_generator.cc）

src/
├── parallel_for.h               # L0 并发索引循环工具 ParallelForIndex（供局部重路由与异步批处理共用）
├── layout_common_internal.h     # 排版内部共用工具（NormalizeQuarterTurns / DirUnitVector / IdPairHash）
├── geometry_utils.h             # 内部共享几何/引脚原语、集中常量（kMaxWorldCoord / kMaxWireMatchEps / kWireMatchNudgeRatio / kDefaultSpatialGridCellSize）、窄缝缓冲与模板化路由校验工具（OrderedDoubleLess / FinitePt / FiniteRect / FindPinPtr / PrimaryPinDir / SnapVal / SimplifyOrthoPoints / RouteBounds / ComputeTerminalBufGeneric / ValidateAndSimplifyOrthoRoute 等）
├── topology_generator.cc        # 共享拓扑与控制系统预设生成器实现（注册进 local_router 静态库）
├── lazy_hanan_a_star_solver.cc  # 默认求解器：非均匀正交网格 + 二维阻塞位图 + 三阶段正交 A*
├── local_orthogonal_router.cc   # 同步路由器核心实现、局部窗口调度、快速复用与全局碰撞复验
├── route_segment_editor.cc      # MoveRouteSegment 手动线段拖拽编辑与正交补丁修复
├── solder_joints.cc             # ComputeSolderJoints 同源分叉焊点检测
├── svg_exporter.cc              # ExportRegionToSvg SVG 区域调试导出
├── channel_nudger.h / .cc       # 轻量局部通道分轨（按 NetKey 等距无交叉分轨）
├── async_local_router.cc        # 异步双副本隔离与代际版本管理实现（含单锁零 Clone() 分层落盘）
├── layered_layout_internal.h    # 分层排版内部共享结构体与子模块契约声明
├── layered_layout.cc            # 分层排版总编排器（WCC / 3 层嵌套 Area / 质心锚定 / 可选 flow_right_to_left RTL 水平镜像包络 / 质量门禁）
├── layered_layering.cc          # 延迟感知 FAS、保守反馈链自动翻转、Network Simplex / 右推分层与共享虚节点
├── layered_placement.cc         # 北南端口代理、超边去交叉、2020 勘误迭代 BK 对齐与两级固定障碍消重叠
├── layered_channel_router.cc    # O(E log E) 走廊超边分轨器、穿层水平直通轨与高扇出外围总线布线
├── electrical_placement_solvers.h / .cc # 电气与 SLD 共享几何求解器（PAVA 1D-VPSC、统一扫描线最小重叠轴 2D-VPSC、标签扩展矩形/重居中/2D 货架装箱公共原语、去二次弓形 PivotMDS 与带约束 Stress Majorization）
├── electrical_layout_internal.h # 电气排版内部共享结构体、常量与阶段子模块契约声明
├── electrical_track_a_ladder.cc # Track A 电力电子阶梯/主干拓扑排版（TryPlaceLadderTrackA）
├── electrical_track_b_pivot.cc  # Track B 链收缩-展开、Sparse Pivot Stress 与纵横比平衡
├── electrical_post_placement.cc # 落位后 Hub 端口重分配、8 态朝向优化与局部引脚走廊对齐（AlignLocalPinCorridors）
├── electrical_layout.cc         # ApplyPhysicalPose 与 ComputeElectricalLayout / ComputeAutoLayout 总调度入口
├── electrical_steiner_net.cc    # 等电位网并查集、HVW-RSMT、正交平面化（PlanarizeSegments）与 Steiner 主干缝合
├── electrical_net_routing.cc    # FlatRectGrid 空间索引、路径校验/简化、2-Pin 物理边与多网路由验证（RouteElectricalNetsAndValidate）
├── busbar_sld_layout.h          # Track C 电网 SLD 引擎外部边界入口（复用 shared placement solvers）
├── busbar_sld_internal.h        # Track C 内部子模块共享契约（模式 1/2/3 与 Stage C3 共用声明）
├── busbar_sld_substation.cc     # Mode 2 变电站双母线平行双轨、主轨上下极性翻转与侧翼目标 X 排序
├── busbar_sld_pins.cc           # Stage C3 朝向选择、母线尺寸伸缩与引脚滑动分配
├── busbar_sld_ring_grid.cc      # Mode 1 Tarjan BCC 主环正交网格对齐、共线链展开与辐射子树外挂
├── busbar_sld_layout.cc         # Track C 总调度 + Mode 3 省网多级粗化、去弓形 Dig-CoLa 跨行对齐、均宽列槽 VPSC 与通道密度自适应走廊
├── hybrid_layout_internal.h     # 混合域闭环协同内部共享上下文（HybridLayoutContext）与阶段契约声明
├── hybrid_layout_coordinator.cc # Phase E2/S3 混合域闭环总编排器与 Stage 1–3（G_phys 上方切分、闭环 RTL 检测与开环外侧贴靠）
├── hybrid_layout_control_zone.cc # 混合域 Stage 4 控制区排布（WCC 切分、双层流向选型与固定障碍 2-tier 消解）
└── hybrid_layout_corridor.cc    # 混合域 Stage 5 跨域走廊布线（域内复验、候选取舍打分、外围逃逸轨与结果确定性合并）

modules/canvas_core/               # L1 无 GUI 领域与配置内核（C++17 + Qt5::Core）
├── include/canvas/core/
│   ├── block_registry.h         # 统一语义块目录 BlockRegistry、BlockDescriptor 与 8 类数值直显元数据
│   ├── canvas_document.h        # 多页隔离文档 CanvasDocument（PageSession、面包屑与 NavHistory）
│   ├── canvas_geometry_core.h   # 纯 C++17 共享正交几何、引脚基址常量（kLeftPinIdBase / kOverflowPinIdBase 等）、端口分布/分类与 PortRotationMode 端口随转算法
│   ├── canvas_model.h           # 领域模型 CanvasModel、BlockKind、PhysicalDomain 与视觉/层级数据结构
│   ├── command_engine.h         # 纯 C++17 ICanvasCommand、CommandStack（限 101 步/合并/宏）与 ScopedTransaction
│   ├── config_service.h         # 外部 JSON 热配置服务与统一 QSettings("localroute", "block_canvas") 工厂
│   ├── interaction_config.h     # 框选、缩放、吸附、分轨/交叉、悬停延时与参数编辑开关配置
│   ├── model_serializer.h       # 版本化（schema_version=1）多层级模型 .json 序列化与 SchemaMigrator
│   ├── selection_model.h        # 混合选区 SelectionModel（块/线/悬空线/Area/注释、统一参考块/线 kBlock/kConn 与焦点管理）
│   ├── snap_engine.h            # 四级优先级（Port > Center > Edge > Grid）与滞后锁存对齐引擎 SnapEngine
│   ├── spatial_scene_index.h    # 安全 AABB 空间索引 SpatialSceneIndex（防重复插入/陈旧格残影）
│   ├── symbol_evaluator.h       # 纯 C++17 ISymbolEvaluator 表达式与工作区符号求值契约
│   └── theme_config.h           # ThemeTokens 出厂常量、ThemeConfig、SampleTimePalette 与 ClampBlockDimensions
└── src/
    ├── block_registry.cc        # 47 类内建语义块（含 Sources 激励源、Electrical 电气图元与 Electrical / Power Grid 单线图元件）注册、混合端口元数据与排序检索实现
    ├── canvas_document.cc       # 多页会话创建、父子层级导航与历史截断实现
    ├── canvas_model.cc          # CanvasModel、BuildConnectionNetIds（无向物理等势网合并）、ShouldRenderContentPreview(7 规则) 与 ExpandTeXSymbols 实现
    ├── command_engine.cc        # Undo/Redo 上限淘汰、MergeId 合并与事务回滚实现
    ├── config_service.cc        # 目录级 QFileSystemWatcher + 100 ms 防抖热重载（防 Windows 原子保存丢监听）
    ├── model_serializer.cc      # Windows 原子 QSaveFile 5 次重试存盘、5×5 加载钳制与失效 Viewmark 标灰
    ├── selection_model.cc       # SelectionModel 混合选区维护、参考对象递补与生命周期裁剪实现
    ├── snap_engine.cc           # 缩放自适应容差与双向滞后吸附计算实现
    ├── spatial_scene_index.cc   # SpatialGrid 安全封装（Upsert / Remove / Query）实现
    └── symbol_evaluator.cc      # DefaultSymbolEvaluator 递归下降算术/常数值与变量表求值实现

modules/canvas_render/             # L2 无 QWidget 六层渲染引擎（Qt5::Gui + canvas_core）
├── include/canvas/render/
│   ├── block_symbol_painter.h   # Scope / UnitDelay / PhysicalComponent 等纯 Qt5::Gui 矢量图元与 2x 图标生成器
│   ├── render_cache_manager.h   # HiDPI ContentPreview 离屏 QImage LRU 缓存与帧暂存缓冲
│   ├── render_pass.h            # IRenderPass 抽象、RenderSceneSnapshot 与 RenderPipeline
│   ├── render_passes.h          # 6 层具体 RenderPass、CallbackRenderPass、FormatBlockFaceParameter 与统一物理域着色 ResolveDomainColor
│   ├── tunnel_crossing_math.h   # 精确分段线性 Tunnel 交叉透明间隙数学求解器
│   └── viewport_camera.h        # 锚点缩放、FitRect、Reset100KeepingCenter 与视口投影相机
└── src/
    ├── block_symbol_painter_internal.h # 矢量符号绘制内部共享辅助（MakeCosmeticPen / DrawCrispFaceText / DrawPhysicalComponentSymbol）
    ├── block_symbol_painter.cc  # 控制/信号源/母线矢量符号与描述符预览位图渲染实现
    ├── physical_symbol_painter.cc # 20 类电气/电力物理符号矢量绘制实现
    ├── render_cache_manager.cc  # DPR 感知缓存失效与 ContentPreview 离屏位图合成实现
    ├── render_passes_internal.h # 渲染通道内部共享辅助（Rgba / DomainColor / ApplyCameraTransform）
    ├── render_passes.cc         # 渲染通道共享工具、FormatBlockFaceParameter 与单源 ResolveDomainColor 实现
    ├── signal_crossing_pass.cc  # Layer 2 SignalAndCrossingPass 连线、Tunnel 交叉与焊点绘制
    ├── block_annotation_pass.cc # Layer 3/4 BlockAndAnnotationPass 模块外框、阴影 LOD 与文本标注绘制
    ├── overlay_passes.cc        # Layer 0/1/5 GridBackgroundPass / AreaPass / InteractionPreviewPass / ScreenOverlayPass 绘制
    ├── render_pipeline.cc       # 多层按序绘制与离屏 QImage::RenderToImage 入口实现
    ├── tunnel_crossing_math.cc  # 零白底净空（alpha=0）与重叠交叉斜坡截断拆分实现
    └── viewport_camera.cc       # 相机坐标变换与适配边界计算实现

modules/canvas_interaction/        # L2 无 QWidget 工具状态机与纯事件宿（Qt5::Gui + canvas_render + canvas_core）
├── include/canvas/interaction/
│   ├── builtin_tools.h          # RegisterDefaultInteractionTools 12 工具装配入口
│   ├── input_events.h           # 轻量值类型 PointerEvent / WheelEvent / KeyEvent / KeyMod
│   ├── interaction_controller.h # InteractionController 工具状态切换、快捷键调度与叠层绘制
│   ├── interaction_tool.h       # IInteractionTool 接口、IInteractionHost 契约与 CanvasMode
│   └── shortcut_registry.h      # ShortcutRegistry 与 Inline Editing Guard 编辑态快捷键隔离
└── src/
    ├── editing_tools.cc         # Wiring / WireEdit / ResizeBlock(5x5) / AreaEdit / Annotation / SubsystemPort / FormatPainter
    ├── interaction_controller.cc # 工具切换、跨阈值鼠标跟随转发与 Esc/Undo/Mode 分发
    ├── selection_nav_tools.cc   # IdleSelect / MoveBlocks(SnapEngine) / Marquee(含 kEmptyMarquee) / PanSpace(Fit/Minimap/Space+0) / ZoomBox
    └── shortcut_registry.cc     # 默认快捷键表与内联编辑守卫实现

config/
├── CanvasThemeConfig.json       # 出厂浅色/经典主题色值、LOD 与 Sample Time 调色板配置
└── InteractionConfig.json       # 出厂交互容差、延时与行为开关配置

scripts/
└── check_repo_redlines.py       # Qt 5.12.11 禁用 API、去品牌化命名与分层依赖 DAG 静态门禁

modules/canvas_widgets/            # L3 Qt5::Widgets 商业工作台控件库（静态库 canvas_widgets）
├── canvas_widget.h / .cc        # 画布生命周期、ConfigService 绑定、DPR 缓存失效、5x5 钳制与路由同步
├── canvas_widget_types.h / canvas_render_helpers.h # 内部共享交互/渲染数据结构与轻量配置工具
├── canvas_presets.cc / canvas_presets_electrical.cc / canvas_config_and_modes.cc / canvas_preset_real_grid.cc / canvas_preset_real_grid_data.h/.cc # 控制/电气预设场景、模式与配置绑定、真实省网拓扑数据表
├── canvas_edit_commands.cc / canvas_auto_arrange.cc / canvas_editing.cc / canvas_model_ops.cc / canvas_cache_ops.cc # Undo 命令回放、自动排版/自动布线、选区删除与对齐、模型读写与增量缓存维护
├── canvas_render_pipeline_host.cc / canvas_render_signals.cc / canvas_render_signal_crossings.cc / canvas_render_signal_badges.cc / canvas_render_blocks.cc / canvas_render_overlays.cc # 接入 RenderPipeline 的六层宿主渲染实现
├── canvas_action_bar.cc / canvas_dialogs_and_ports.cc / canvas_mouse_press.cc / canvas_mouse_press_primary.cc / canvas_mouse_move.cc / canvas_mouse_release.cc / canvas_keyboard.cc / canvas_dnd_and_menu.cc # 鼠标状态机、ShortcutRegistry 快捷键与上下文菜单
├── canvas_wiring_drag.cc / canvas_wiring_heal.cc / canvas_wiring_commit.cc # 4 种分支手势、自愈、Corner 缩放与提交
├── canvas_navigation.cc / canvas_selection_nav.cc # ViewportCamera 委托、平滑拟合动画与层级历史导航
├── canvas_hit_test.cc / canvas_snapping.cc / canvas_inline_editor.cc / canvas_commands.h/.cc / canvas_cursors.h/.cc
├── canvas_overlays.h / canvas_overlay_bars.cc / canvas_overlay_widgets.cc / canvas_overlay_dialogs.cc
├── resources/                     # Lucide 开源 SVG 图标库（ISC 协议）与 workbench_icons.qrc
├── ui_icons.h / .cc               # 基于 Qt5::Svg + QIconEngine::ScaledPixmapHook 的 HiDPI 矢量图标引擎（工具栏 / 左浮板 / 悬浮操作栏 / 角落胶囊）
├── library_widget.h / .cc       # 分类可搜索元件库（BlockRegistry::Default() 驱动）
├── model_browser_widget.h / .cc # 独立模型层级浏览器（附带 2x HiDPI 矢量图标）
├── property_inspector_widget.h / .cc # 4 页上下文敏感属性检查器（Overview/Block/Signal/Multi）
└── main_window.h / main_window.cc / main_window_menus.cc # 桌面工作台主窗体、菜单栏、矢量工具栏与双侧栏布局

apps/canvas_app/
├── CMakeLists.txt
└── main.cc                      # 商业化块图工作台唯一桌面主入口（canvas_app，支持 --hidpi=on|off、--config-dir、--scale）

tests/
├── test_assert.h                # L0 单元测试统一 CHECK 断言宏
├── test_constants.h             # L0 单元测试共享块尺寸、间距与引脚 ID 默认常量
├── local_router_test_helpers.h  # L0 单元测试辅助函数与 Test*() 前置声明（汇总引入 test_assert.h 与 test_constants.h）
├── local_router_test.cc         # L0 路由与排版引擎 136 项单元测试调度入口（test_unit）
├── local_router_routing_test.cc # 核心布线、空间网格、通道分轨、拖线与异步并发测试（60 项）
├── local_router_layered_test.cc # 分层自动排版 V3、走廊布线、Simplex 与嵌套区域测试（26 项）
├── local_router_electrical_test.cc # 电气/混合排版、等势网与多物理域测试（32 项）
├── local_router_busbar_test.cc  # 母线单线图 Mode 1/2/3、32 间隔变电站与省级电网测试（14 项）
├── bench_large_scale.cc         # L0 10k 节点路由与 3k/5k 省网 SLD 排版性能基准（bench_large_scale）
├── core/canvas_core_test.cc     # L1 canvas_core 无头单元测试（test_canvas_core）
├── visual/visual_golden_test.cc # L2 canvas_render 无 QWidget 像素级离屏黄金测试（test_visual_golden）
├── interaction/
│   ├── canvas_test_driver.h / .cc   # 无头事件驱动测试宿主 CanvasTestDriver（仅编入 test_canvas_interaction）
│   └── canvas_interaction_test.cc   # L2 canvas_interaction 无 QWidget 12 工具端到端测试（test_canvas_interaction）
├── ui/
│   ├── canvas_test_peer.h / .cc     # 测试专用 CanvasTestPeer 友元驱动（仅编入 test_canvas_ui 与 bench_canvas_smoke）
│   ├── ui_test_common.h             # L3 UI 回归共享上下文、断言与分组入口声明
│   ├── ui_test_runner.cc            # L3 UI 离屏交互回归主入口（test_canvas_ui，含 HiDPI 对照）
│   ├── ui_test_interactions.cc      # 基础交互、Stage 0–4 与 Phase A 回归
│   ├── ui_test_layout_and_power.cc  # Auto Arrange V3、Phase E1/E2 与 Phase S0/S1/S2 电力系统回归
│   ├── ui_test_batches12.cc         # 子系统信号保留与 UI Batch 1 / Batch 2 回归
│   └── ui_test_batch3.cc            # UI Batch 3 / Batch 4 与渲染裁剪/着色回归
└── bench/canvas_bench_runner.cc     # UI 10k 综合冒烟基准（bench_canvas_smoke）
```

## 3. 核心算法与机制详解

### 3.1 二维空间网格索引（`SpatialGrid<Item>`）

* **网格映射**：按 `Config::cell`（默认 `256.0`）使用 `std::floor(x / cell_)` 将二维坐标映射到整数格坐标，将 `(int32_t x, int32_t y)` 打包为 `uint64_t` 键，正确支持负坐标。
* **增量更新**：`Update(id, new_rect, allow_overflow = false)` 始终刷新精确包围盒；当新旧矩形覆盖的网格区间不变时直接原地刷新并跳过网格桶搬移，并完整支持普通网格桶与 `overflow_` 超大块桶（`GetRange(a).Count() > 1024`）之间的双向迁移。
* **内部单元免哈希优化与联合窄条查询**：`Query(area)` 遍历查询矩形覆盖的网格时，仅对边界格元素执行精确相交判断 `boxes_.at(id).Intersects(area)`；完全落入查询框内部的网格直接批量拷贝，最后排序去重。补充 `QueryUnion(areas)` 对多窄条矩形跨格键做单次去重合并，供分轨阶段规避长线二维外包框膨胀。
* **并发只读安全**：`Query()` 与 `QueryUnion()` 均为严格无副作用的 `const` 方法（不在实例内维护可变 `queryStamp`），支持 `RouteAllParallel()` 多线程并发只读查询。

### 3.2 多级路由管线（`LocalOrthogonalRouter::SolveOne`）

对每一条待求连线，按成本由低到高依次经过 4 个阶段，任一阶段产出均需通过统一的 `accept()` 全局碰撞与方向复验：

1. **前置退化检测与窄缝自适应放行**：
   * 起止引脚重合 → 标记 `Outcome::kCoincidentPins`、`Status::kFailed`；
   * 仅当起点或终点引脚埋入**第三方模块本体矩形 `rect.Inside(end)`** 内部时标记 `Outcome::kBuriedPin`、`Status::kDisplayOnly`；
   * 若引脚位于第三方模块 `2 * buffer` 膨胀净空缝隙中（`gap < 2 * cfg.buffer` 且未进入本体矩形），不直接弃算或落入 `[buffer, 2 * buffer)` 封闭死区，而是将对应起止端点与近距第三方障碍的有效缓冲通过 `PinchedBuffer(gap, cfg.buffer)` 统一收缩至 `std::clamp(gap * 0.5 - 0.5, 0.0, cfg.buffer)`（无方向距离口径：包含位于端口侧后方但距引脚 `< 2 * cfg.buffer` 的第三方障碍；`LazyHananAStarSolver`、`SolveOne::accept()`、`ValidateAndSimplifyRoute()` 与 `ValidateNudgedMiddleSegment()` 均通过共享 `ComputeFacingTerminalTuning` / `PinchedBuffer` 同步），允许从窄缝正常出线并执行完整 A* 避障；正对起止块自身基于正交轴投影重叠校验的 `FacingBlockGap(..., cfg.buffer)` 计算窄缝收缩（仅当 `gap > 2 * kMinPinchedBuf && gap < 2 * cfg.buffer` 时平滑收紧，非正对或大幅错开返回 `0.0` 并保持完整 `buffer` 与 `min_dst_stub`），且窄缝契约不变（`g = 4 px` 为 `Status::kDisplayOnly`，`g >= 8 px` 为 `Status::kValid`）。当启用 `Config::min_dst_stub > 0.0`（如 `canvas_widgets` 默认 `16.0 px` 避让入线实心箭头）时，`SolveOne` 先采集第三方障碍最小 `FrontGap`、调用 `ComputeFacingTerminalTuning` 计算实际 `eff_min_dst_stub`，再据此启用 `FrontGap` 与 `StubAwareObstacleBuffer`（`kMinStubObstacleClearance = 2.0`）：正前方缝隙 `< eff_min_dst_stub + 2.0` 才判定该入线方向走不通（消除 `10 ~ 17.9 px` 正对窄缝下误判 `kBuriedPin`；若 `dp.dirs` 全部正前方受阻，先尝试直连 2 点直线路径 `{a, b}`，仍不通再退回 `Outcome::kBuriedPin` / `Status::kDisplayOnly`）；缝隙在 `[eff_min_dst_stub + 2.0, eff_min_dst_stub + buffer)` 内按 `min(buf, fg - eff_min_dst_stub)` 收缩第三方障碍缓冲，同时对多方向引脚中单一方向极近障（`room < 2.0`）以 `max_safe = max(0.0, min(fg, RectPointGap(r, a)) - 0.5)` 封顶防反向膨胀吞没 `a/b`，保留其余合法入线方向并维护 `>= eff_min_dst_stub` 直入段。
   * **Simple L/Z 快速候选重排与去重**：`SolveOne()` 在水平与垂直方向的 Z 候选坐标尝试中采用栈上 `tried[6]`（容差 `1e-6`）去重以减少冗余空间查询，并固定按“中点 → `pin_stub` → `min_dst_stub` → `buffer`”顺序尝试，确保 `pin_stub` 充裕时不被更短的 `min_dst_stub` 抢占。
2. **轻量快路径与手动路径锁定（`Config::fast_paths` / `Route::user_modified`）**：
   * **第零优先级 — 手调路径保留（`user_modified == true`）**：当用户通过 `MoveRouteSegment()` 手动调整过连线线段后，在后续关联模块拖动（含松手 `settled = true`）时优先尝试整线平移与**端点正交修补复用（`RouteMethod::kReuse`）**（其中 3 点 L 线直接重算唯一正交拐点，并在非 `kNative` 验收前经 `SimplifyCoaxialOrtho` 消除共线冗余点与 180° 自重叠回折），通过 `accept()` 复验即保留 `user_modified = true` 与手调中段（不再被 `Simple` L/Z 强行覆盖）；仅当手调中段撞上障碍物或方向非法无法通过复验时，才回退常规求解并自动清除 `user_modified`。
   * **第一优先级 — 整线平移复用（`RouteMethod::kReuse`）**：当起止端点位移量 `(dx, dy)` 在 `1e-6` 容差内一致（典型为框选批量拖动内部连线）时，整条旧折线平移后直接复验，命中即微秒级返回。
   * **第二优先级 — L / Z 轻量候选（`RouteMethod::kSimple`）**：优先尝试 2 段 L 型折线及中点/缓冲边界对齐的 3 段 Z 型折线并复验；只要拖动后存在无障碍的简洁 2/3 段通路，折线会立即自动收直，彻底消除旧中段残留导致的 4 拐回折尾巴。在显式整理（`AutoRouteConnectors`）模式下，会跳过 `kReuse` 并检查候选是否与 `occupied_wires` 重叠，避免快路径强挤拥挤缝隙。
   * **第三优先级 — 端点修补复用（`RouteMethod::kReuse`）**：仅当 `Simple` 被障碍物阻挡无法通过且旧路径 `points.size() >= 3` 时，保持原折线中段不变，仅正交修正首尾拐点衔接新引脚位置并复验。
3. **局部窗口迭代补障 + 求解器调用（`RouteMethod::kNative`）**：
   * 初始窗口取起止点包围盒外扩 `padding + buffer`，随后每轮重试按 `padding * 2^attempt` 扩张（最多 `retries` 轮）。
   * 若窗口内障碍数超过 `budget`（默认 `120`），优先保留 `required` 集合（起止模块 + 前序轮次实际碰撞到的第三方模块），其余按到起止线段垂直距离用 `std::nth_element` 截断保留最近的障碍物。
   * 求解器返回候选折线后，`accept()` 逐段回查**完整全局 `SpatialGridIndex`**；若发生碰撞，将命中的实际障碍物写入 `required` 并进入下一轮重试。当某轮失败且 `out.outcome != Outcome::kCollision`（如截断窗口 A* 步数耗尽），若本轮截断后障碍集 `ids` 与上一轮完全一致（`attempt > 0`），或满足 `window_capped && attempt >= 1`，立即早停退出，消除截断窗口下的无效倍增重试。
   * 批量整理入口 `AutoRouteConnectors()` 在 `< 64` 串行与 `>= 64` 并发（`std::atomic<size_t>` + `std::async` 仅对只读图与 `SolveOne` 并发计算）下采用统一的快照两段式语义：均先基于同一清空快照完成全部 `SolveOne` 求解，再在主线程按有序 `changed` 列表统一执行 `Publish()` 与 `ApplyChannelNudging()`，确保跨 `64` 阈值无拥塞语义跳变。
4. **确定性外环兜底降级（`MakeOuterLoopFallback`）**：
   * 若出现引脚埋入（`Outcome::kBuriedPin`）、重试耗尽或超出障碍预算（`Outcome::kObstacleBudget` / `Outcome::kCollision`），保留 `Status::kDisplayOnly` 语义（绝不伪装为 `Status::kValid`），并按模块是否重叠严格分支：
     * **贴边顺向对齐**：`a == b` 或起止方向相对且顺向对齐（如 `Right -> Left` 且 `a.y == b.y && b.x >= a.x`）时直接返回 2 点短连线 `{a, b}`，无多余绕线；
     * **非重叠场景严格收紧（`!src.rect.Pad(cfg.buffer).Intersects(dst.rect.Pad(cfg.buffer))`）**：回退为紧凑的 2/3 段正交 L/Z 折线（`CompactFallback`），绝不因第三方遮挡或超预算生成跨大范围画布的外环；
     * **起止模块重叠 / 紧贴越界外环（`src.rect.Pad(cfg.buffer).Intersects(dst.rect.Pad(cfg.buffer))`）**：基于起止模块联合外包围盒 `U = union(src.rect, dst.rect)` 外扩 `margin = max(buffer * 2.5, 20.0)`，从 `sp.dirs` 沿外侧延伸、从 `dp.dirs` 逆向绕外侧进线，比较上下/左右外侧横梁到起止中心线的距离并择近（等距优先上方/左侧），生成严格满足 `sp.dirs` 与 `dp.dirs` 的干净 6 点 5 段外环（正交或同向组合对称简化）。

### 3.3 默认求解器：`LazyHananAStarSolver`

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
   * 贴边微段附加极小软偏置（`1e-4`），在等长路径间优先选择居中通道。
4. **三阶段搜索与零堆分配工作区**：
   * **Pass 1（精确最优）**：权重 `1.0`，紧凑步数上限（截断窗口 `800` 步、常规窗口 `2,500` 步），保证绝大多数连线获得最优低拐点居中路径。
   * **Pass 2（深层绕障回退）**：Pass 1 触及步数上限且 `!q.occupied_hard` 时，复用同一阻塞位图执行加权 A*（常规窗口 `w = 1.15`、上限 `20,000` 步；截断窗口 `w = 1.35`、对角走廊偏置 `0.02 * perp_dist`、上限 `7,000` 步）。
   * **Pass 3（强贪心快收口回退）**：Pass 2 仍耗尽步数且 `!q.occupied_hard` 时，执行强贪心搜索（`w = 2.5`、走廊偏置 `0.05`、上限 `8,000` 步）并临时放宽软线拥挤惩罚（`wire_penalty_scale = 0.0`），以极低耗时快速压低超窗长线 `DisplayOnly` 率。
   * 使用 `thread_local SolverWorkspace` 复用所有数组，并通过单调递增的 `run_stamp` 消除每轮大数组清零开销。

### 3.4 局部通道分轨（`ChannelNudger`，`src/channel_nudger.h/.cc`）

为消除多条独立连线走中间通道时重合叠成单线（如平行对连母线、级联走廊重叠）的问题，系统在 `Config::enable_channel_nudging = true` 时于单次重算/冷启动末尾执行轻量级 $O(K \log K)$ 通道分轨（支持通过 `LocalOrthogonalRouter::set_enable_channel_nudging(bool)` 与 `AsyncLocalRouter::set_enable_channel_nudging(bool)` 运行时切换）：

1. **活动线与只读锚定线严格隔离（`mutable_conns` vs Fixed Anchors）与局部尽力避让口径**：
   * 全图冷启动（`RouteAllParallel` 合并后或 `AsyncLocalRouter::StartAll()` 全图波次收口，`full_graph = true`）：全图 `Status::kValid` 且 `user_modified == false` 的连线属于可移动集，按确定性升序 `Id` 执行单趟全图等距分轨，保证全局分轨收敛；凡 `user_modified == true` 的连线在全图与局部模式下均作为只读锚定轨道（Fixed Anchors），不被擅自挪动。
   * 交互拖拽与局部编辑（`RerouteAffected`、`RouteConnector`、`AutoRouteConnectors` 及 `AsyncLocalRouter::Poll` 局部/优先波次，`full_graph = false`）：仅本次重算且未锁定（`!user_modified`）的直连线集为 `mutable_conns`。核心路由器不维护全局线段索引以保证零维护开销，`CollectParticipants()` 沿可移动中间段 `[1, pts.size() - 3]` 外扩 `max(2 * nudge_distance, 80.0)` 执行窄条空间查询（局部紧凑短段簇 `<= 32` 格合并一次 `Query()`，跨区短段按 `8` 条、超长段 `> 600 px` 按 `4` 条分批 `QueryUnion()`，达到参与上限 `cap = max(256, selected.size() + 128)`（预留 `kMaxFixedAnchors = 128` 个固定锚点名额，防止大批量选中时挤掉周边只读参考线）即早停；仅收集不足 `16` 条时回退补查起止端点及邻接块），对局部窗口内邻接模块关联线及全部 `user_modified == true` 线做**尽力避让（best-effort）**，确保拖拽时非关联线与手调线 100% 静止。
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
* **过期 `ready_` 回滚防污染与统一轮询判据（`NeedsPoll()`）**：后台工作线程在每批次开始计算前记录受影响连线当时的旧路径快照（`prior_routes`，新加连线对应 `Route{}`）；若计算完成后发生换代或有已入 `ready_` 却尚未被主线程 `Poll()` 消费的旧代结果（以及 `discarded_ids`），在重放新 `ops` 前将这些未消费/被丢弃路线全部回滚为 `prior_routes`，杜绝从 Worker `snapshot` 泄漏任何 UI 从未接受的降级/过期形状（保护最新已接受的 `user_modified` 手调路线）。外部 GUI 定时器与等待循环统一以 `NeedsPoll()`（同时覆盖 `failure_`、`pending_`、`ready_`、`ready_generation_ != generation_`、`pending_ops_`、`edits_` 及开启分轨时的 `dirty_for_nudge_` / `dirty_priority_for_nudge_`）作为启停判据，避免 `Poll()` 返回 `0` 条新路线但触发尾部分轨时漏停、漏刷缓存或遗漏异常重抛。
* **消除无意义换代与残留集合**：无 `settle_nudge` 且无需要补交的状态时 `Settle()` 不触发冗余 `Refresh()`；`Prioritize(viewport, selection)` 在切换视口时与新列表求交清理旧 `dirty_priority_for_nudge_`，且仅当在途待算连线优先级实际改变时重排；关闭 `enable_channel_nudging` 时跳过记录 `dirty_*_for_nudge_`；`StartAll()` 清空残留的 `nudged_` 与分轨脏集；`Poll()` 合并局部优先分轨与收口分轨改动回写的 `updated_ids` 并按首次出现顺序去重。
* **单波次异常隔离消费与工作线程自愈**：`Run()` 内单波次求解包裹在独立 `try/catch` 中，捕获异常后记录 `failure_` 并仅清空当前失败波次（`pending_` / `ready_` / `nudged_` / `full_wave_pending_`）而保持 Worker 线程存活继续等待后续波次；Owner 侧 `Poll()` 通过 `std::exchange(failure_, nullptr)` 一次性消费异常并清空 `dirty_for_nudge_` / `dirty_priority_for_nudge_`，重抛后 `NeedsPoll()` 即恢复为 `false`，会话可继续处理后续编辑。
* **大波次分块并发冷启动求解**：当单波次待算连线数 `>= 64` 且多核可用（`max_workers = min(8, hardware_concurrency)`）时，`Run()` 按 `64` 条为一组对只读 `snapshot` 通过 `std::async` 并行求解并按原序合并发布至 `ready_`；`< 64` 小波次保持逐条流式推进以保障交互尾延迟与让步响应。

### 3.6 局部焊点检测、无损端口更新与手动调线

1. **按视口局部计算等势分叉焊点（`ComputeSolderJoints(conn_ids)` / `ComputeSolderJoints(conn_ids, conn_net_ids)`）**：
   * 纯只读局部查询接口（仅扫描调用方传入的当前视口可见连线子集，绝不扫描全图）：先过滤 `Status::kValid` 且点数 `>= 2` 的连线，当传入可选 `conn_net_ids` 时按统一等势网键分组（未传时向后兼容按 `(src, sp)` 分组），对单线组直接零分配跳过。
   * 对多线同网组提取水平/垂直线段并收集组内所有连线首尾端点集合，检出三类电气分叉点（排除组内所有起终点自身以防共享多线目标引脚边框误画圆点）：**T 型分叉点**（一方内顶点严格落在另一方线段内部）、**共享段分叉端点**（共线重叠区间端点处两条线朝不同方向离开）、**同网十字交点**（同网水平段与垂直段严格内部相交）；结果按 `1e-3` 容差去重。不同网（不同 `net_id`）交叉绝不产生焊点。
2. **原生无损端口更新与路径恢复（`UpdateBlockPins` / `RestoreRoute`）**：
   * `UpdateBlockPins(block_id, new_rect, new_pins)` 原地更新模块包围盒与端口列表，自动移除失效引脚上的连线，对仍保留引脚上的连线**保持原 `conn_id` 与 `user_modified` 锁定状态**并置脏待重算；`RestoreRoute(conn_id, route)` 用于轻量增量 `Undo/Redo` 微秒级回放路径状态，会对传入的 `Status::kValid` 快照执行 $O(1)$ 起止端点与当前 `PinPosition` 对齐校验（容差 `1e-6`，不对齐或点数 `< 2` 时自动降级为 `Status::kPending` 并置脏），在 `AsyncLocalRouter` 中恢复（或降级为）`Status::kPending` 时会保留/重入 `pending_` 等待异步收敛。
3. **手动拖拽连线线段与同源主干随拖联动（`MoveRouteSegment`）**：
   * `MoveRouteSegment()` 首先检查 `!std::isfinite(new_coord)` 与 `|new_coord| > 5e7`，以及目标路线为 `Status::kPending` 的情况（与 Qt 交互一致，对 `kPending` 直接拒绝并返回 `false`，不修改原状态亦不固化为 `kDisplayOnly`，同源联动亦跳过 `kPending` 兄弟线）。
   * 拖动中间段（`1 <= seg_index <= pts.size() - 3`）时平移该段端点坐标；拖动首/末段时先区分 `EndKind`（仅匹配同侧端部才与同源兄弟主干分叉联动，且分叉点钳制在 `[ov_k0 + margin, ov_k1 - margin]` 重叠区内），拖动 2 点直连时分别校核起/终点允许出线方向掩码再插入正交 4 点 Z 形或分叉桩折线；平移局部复用的 `try_translation_reuse` 采用 `1e-6` 位移容差并对 `size >= 3` 相邻端点段补齐正交坐标对齐。同时自动查找同源 `(src, sp)` 兄弟连线中共线重叠的共享主干段同步平移并置 `user_modified = true`，保持 T 型焊点不断裂。
   * **禁止推动非关联线**：`MoveRouteSegment()` 与鼠标松手绝不触发 `ChannelNudger`，手调线严格停留在用户指定位置（撞障即置为 `Status::kDisplayOnly`），保证周边任意连线零扰动。
4. **显式整理连线（`AutoRouteConnectors(conn_ids)`）**：
   * 仅当用户显式触发整理时，清除指定连线的 `user_modified = false`，跳过 `kReuse` 并采集局部邻近不同源 `Status::kValid` 线段（上限 `128` 条）传入 `Request::occupied_wires` 执行避障与拥挤分流求解，随后运行局部 `ChannelNudger` 完成等距分轨。

## 4. 核心数据结构与配置参考

### 4.1 几何与拓扑模型（`include/localroute/local_route_solver.h`）

* **`Point { double x, y; }`**、**`Rect { double l, t, r, b; }`**（世界坐标系，要求 `l <= r` 且 `t <= b`）。
* **`Direction`**：位掩码枚举 `kUp = 1`, `kDown = 2`, `kLeft = 4`, `kRight = 8`，可按位或组合。
* **`Pin { Id id; double x, y; unsigned dirs; }`**: `x, y` 为相对模块矩形的 `[0.0, 1.0]` 归一化坐标；支持多条连线共享同一引脚扇出。
* **`Block { Id id; Rect rect; std::vector<Pin> pins; }`**、**`Conn { Id id, src, sp, dst, dp; }`**。
* **`OccupiedSegment { Point u, v; Id src_block, src_pin; }`**、**`Request::occupied_wires`** 与 **`Request::occupied_hard`**：可选的只读邻近他线线段视图（默认 `nullptr`），用于求解器在显式整理时以软惩罚规避不同源拥挤通道，或在 `occupied_hard = true`（`ApplyChannelNudging` 不可分簇绕行）时将 `kEdgeWireOccupied` 视为硬阻挡（同源 `(src_block, src_pin)` 仍允许共享主干）。

### 4.2 路由器配置 `localroute::Config`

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
| `profile` | `false` | 是否记录 `Route::profile` 分项耗时（建图、搜索、查询、复验） |
| `enable_channel_nudging` | `true` | **默认开启**：是否启用局部通道等距分轨（支持 `set_enable_channel_nudging(bool)` 实时切换） |
| `wire_overlap_penalty` | `25.0` | 窄缝多线共线重合软惩罚权重（设为 `0.0` 时关闭拥挤检测） |

### 4.3 路由结果状态 `Status`、`Outcome` 与锁定标志

* **`Route::user_modified`**（`bool`，默认 `false`）：由 `MoveRouteSegment()` 置位，表示该路径含用户手动拖拽调整的线段，后续增量重算优先保留其中段且 `ChannelNudger` 不擅自移动；调用 `AutoRouteConnectors()` 或中段碰撞障碍回退重算后清除。

* **`Status::kValid`**：通过全部几何、方向与全局障碍复验的合法正交折线。
* **`Status::kPending`**：异步模式或脏标等待重算中（可配合 `Preview(id)` 或保留的旧点列绘制虚线预览）。
* **`Status::kDisplayOnly`**：物理被困或超预算降级（如 `Outcome::kBuriedPin`、`Outcome::kObstacleBudget`、`Outcome::kCollision`），仅用于展示，不计为避障成功。
* **`Status::kFailed`**：求解异常、非法输入或零长度起止重合（如 `Outcome::kCoincidentPins`）。

## 5. C++ API 接入指南

### 5.1 CMake 集成

在主工程 `CMakeLists.txt` 中引入本仓库（可关闭测试与演示程序）：

```cmake
set(LOCALROUTE_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(LOCALROUTE_BUILD_CANVAS_APP OFF CACHE BOOL "" FORCE)
add_subdirectory(path/to/local_orthogonal_router)

target_link_libraries(your_app PRIVATE local_router)
```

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

## 6. 线程安全与商业工作台（`canvas_widgets` / `canvas_app`）交互能力说明

1. **同步对象线程契约**：`LocalOrthogonalRouter` 本身不是线程安全的；除其内部 `RouteAllParallel()` 冻结只读阶段外，禁止多线程并发读写同一实例。
2. **异步增量拓扑变更规则**：`AsyncLocalRouter` 通过 `AddBlock`、`RemoveBlock`、`AddConnector`、`RemoveConnector` 与 `UpdateBlockPins` 原生支持运行时增量拓扑编辑（与 `Move` 共用 FIFO `pending_ops_` 队列并递增 `generation_`），无需销毁重建会话或整图 `Clone()`。
3. **GUI 渲染与专业框图交互能力（`modules/canvas_widgets`）**：
   * **默认空状态安全与分组工具栏**：`CanvasWidget` 构造即默认初始化空 `sync_router_`，保障未显式 `LoadTopology` 时调用 `router_view()` / `ActiveView()` 安全（预设拓扑加载统一走 `ResetCanvasStateForLoad()`，避免冗余构造）；默认以 `Sync (同步)` 路由模式启动（在右侧属性检查器 Overview 页提供 `Sync (同步) / Async (异步)` 实时切换与双向同步）；顶部工具栏按“拓扑 / 布线 / 编辑 / 视图与导出”四组清爽排版，已移除重复路由模式下拉框、第三方压线重算开关与交叉样式切换控件，并在视图组旁、底部状态栏及右上角 HUD 同步实时展示当前画布缩放百分比（`5% ~ 1000%`，`maximum_zoom = 10.0`，任意连续滚轮缩放、`F` 适应全图与 `R` 恢复 100% 均即时刷新）。
   * **视口裁剪、增量缓存、正确 Z-Order、连续缩放保真与入线箭头**：通过 `view().QueryBlocks(viewport)` 做模块裁剪，并增量维护 `route_cache_` 与每块已连端口缓存 `connected_pins_by_block_`（`high_detail` `zoom >= 0.35` 直接 $O(1)$ 查询，避免逐帧遍历全图连接与堆分配）；渲染按严格图层顺序组织：**常规未高亮连线、常规入线箭头（`zoom >= 0.35`）与常规焊点均绘制在模块层之前**，确保常规线端元素不压盖模块，`kPending` 预览线的入线箭头朝向严格对齐实际末段（直线按 `a -> b`、`{b.x, a.y}` L 形按竖直进线）；`low_detail` 低缩放态按原空间查询顺序（同状态连续合批）绘制选中框，不临时跃迁置顶；全部缩放区间下模块黑框采用 `ComputeBlockBorderScreenWidthPx()` 平滑连续钳制为 `[1.0, 4.0] px` Cosmetic 线宽（且 `zoom < 1.0` 时经 `ApplyBlockBorderZoomFade` 与未选中控制/物理连线同步平滑淡化），`BlockSymbolPainter` 非物理细线（正弦波/坐标轴等）同步 `1.0 px` Cosmetic，物理组件矢量引脚/符号与母线已连短柄统一采用 `ComputePhysicalWireScreenWidthPx(zoom, 1.4)` 与物理连线同步缩放，7 层按 `ComputeSoftShadowScale(zoom) * inv_zoom` 缩放的柔边阴影沿模块轮廓铺开，文本统一由 `MakeCanvasFont`（`PreferNoHinting` + `kerning` + `PreferAntialias` 比例无衬线体）在屏幕空间连续缩放绘制并对齐 Name 命中盒；`high_detail`（`zoom >= 0.35`）下完整呈现标准端口视觉语义：未连线输入/输出端口采用 1:1 比例 90° 粗黑空心折角 `>`（描边随 `zoom_` 等比缩放，下限 `1.3 px` 且**先于模块矩形绘制**，由不透明模块填充与边框自然裁齐内侧；`HitTestPin` 按 `2.75 * chev_scale` 与缩放同步），连线后源端输出端口自动隐藏、目标输入端口由世界坐标等比缩放的 `8.0 × 8.8` 饱满实心三角箭头 `▶` 替代（正交箭头在屏幕空间与 `1px` 闭区间信号线像素中心严格共轴镜像对称；常规层尖端微退 `min(arrow_tip_inset_px, 1.2 * zoom_)` 防边框描边磨钝，选中态将连线蓝晕裁齐至箭头底边并抑制前向延伸以避免高亮穿出箭头，Pass 1 统一绘制 `Qt::RoundCap + Qt::RoundJoin` 圆角线晕与由 `ComputeSelectedArrowHaloWidthPx(zoom, is_reference)` 驱动的随缩放增长圆角箭头外蓝边，Pass 2 再叠绘纯黑 `1 px` 闭区间像素对齐线芯、箭头底边桥接段与实心原色内芯，保证线芯无断口贯入箭头且非整数缩放折角零缺失；悬停已连端口显示绿色圆点、悬停未连端口显示绿色粗折角，低缩放 LOD 自动剔除以保帧率）；`CanvasWidget` 通过 `MakeDemoConfig` 默认显式启用 `pin_stub = 20.0` 与 `min_dst_stub = 16.0`（`8.0` 箭头 + `8.0` 最小直段余量，窄间距平滑退化），严格杜绝窄缝中箭头穿过竖线或越出引出段。
   * **同源焊点、连续渐隐交叉与撞障警示**：`zoom >= 0.25` 时分常规与高亮网络分别绘制同源分叉焊点圆点（保证同源扇出完整性同时维持常规层与高亮层 Z-order）；`zoom >= 0.4` 时交叉渲染在 `kTunnel` 模式下读取 `tunnel_fade_length_px` 执行无底色缺口、无拐角/焊点退化的连续渐隐（拐角/焊点避让 `hop_corner_clearance_px` 仅作用于 `CrossStyle::kHop`），并通过对可见水平线段 `vis_h_` 执行 X 轴 64 分桶、复用预收集视口模块包围盒及焊点缓存、`vis_h_` / `vis_v_` / `gap_fades_` / `cross_ys_` / `gap_tiers_` 成员变量消除逐帧重分配与逐交叉 `QueryBlocks()` 堆分配；常规视图逐条 `QLinearGradient` 丝滑渐隐，高密度视图 `> 300` 自动按 `cap.start_alpha` 分为 4 组不透明度 × 3 档批绘 `drawLines` 以兼顾短间距渐隐层次与万级帧率；手调线段碰撞障碍物（`user_modified && Status::kDisplayOnly`）时固定以红色虚线警示，常规连线采用纯黑固定 `1px` 渲染（默认兜底线同色并支持 `兜底高亮` 开关）。
   * **多方式连线与主干随拖**：支持从端口圆点拉线，以及在已有信号线上 **`Ctrl+左键拖拽`** 直接分叉引出同源新分支；直接拖拽线段可平移线段并自动联动同源共享主干，拖拽过程支持向起止端口坐标直线吸附（`<= 5.0`，按住 `Alt` 取消），松手不推动任何旁路非关联线；点 `整理选中线 (Auto-route)` 恢复避障与分轨（`AutoRouteConnectors` 仅将其参数集合纳入 `mutable_set`，非目标邻线保持只读静止）。
   * **轻量增量 Undo/Redo、混合多选、分支树与局部重布**：支持 `Ctrl+Z / Ctrl+Y`（及工具栏按钮）基于轻量增量 `EditCommand` 回放移动、增删、改端口、手调线与 `Auto-route`（10k 规模 `< 1 ms`）；`Undo/Redo` 收尾统一通过 `PruneStaleSelectionAndClickConnect()` 清理失效块/线/悬空端/注释/Area 选区及失效 `click_connect` 状态，`RouteAll()` 若存在未收口拖拽先 `CommitActiveDrag()` 并清空 `undo_stack_ / redo_stack_`；`selected_blocks_`、`highlighted_conns_`、`selected_dangling_ids_`、`selected_annotations_` 与 `selected_area_ids_` 支持混合框选、混合拖拽/方向键微调（同步平移选中注释/Area 并纳入单步撤销）、`CutSelection`（仅删除已复制模块与内部连线以保未复制注释/外部线零丢失）、混合 `Delete`（同时被选中的边界连线直接删除不留悬空红虚线，而仅删单块时保留悬空与 `Healing`）及 `Ctrl+A` 全选；混合选区在 `GetSingleSelectedBlockId` / `GetSingleSelectedConnId` 与 `SyncActionBarOverlay` 统一按 `kMultiSelect` 处理，且 `PasteSelection` / `AddBlockFromTemplate` / `Ctrl+拖拽` 复制清空全选区；信号线按源端到点击点的连续公共前缀匹配分支子树，高亮渲染由分叉交点向下游裁剪且 `HitTestSelectedWireEndpoint` 过滤被裁剪连线的源端手柄；悬空红虚线自由端支持拖拽改坐标/拖至兼容端口接通（不兼容端口显示红色虚线预览且松手拒绝覆盖坐标）及与 `click_connect_active_` 双向点击接通；交叉线无论竖线/横线被选中均保留 `Tunnel`/`Hop` 断口/拱桥；`Ctrl+D` `UpdateDiagram()` 基于真实拓扑推导 `Bus Creator` / `Goto`→`From` 虚拟总线并严格保留手工 `kWide` 等显式线型；`FloatingActionBarWidget` 采用无裁切 `28×28` 紧凑图标条与发射前布局激活，并在改线后重置信号锚点刷新定位；`ResetLocalView()` 优先居中当前 `selected_blocks_` 包围盒中心，其次居中 `world_bounds_` 中心；关闭分轨开关（`SetEnableChannelNudging(false)`）纯拓扑重建时自动收集并还原全部 `user_modified == true` 手调路线（`ChannelNudger` 子簇通过 `min_span` 触发 `tight_clearance` 窄通道回退）；所有 `AsyncLocalRouter::Poll` 调用点均具备异常捕获与基于 `NeedsPoll()` 的定时器安全停止防护；支持 `Ctrl+拖拽` 模块复制（先收集新连线再统一插入以杜绝哈希表 rehash 迭代器失效，`>= 5 px` 触发，保留 `Ctrl+点击` 多选）、端口对齐 Smart Guides、工具栏 `导出 SVG`（Windows 下通过 `std::filesystem::u8path` 支持含中文与 Emoji 的 UTF-8 文件路径）以及左侧图元库拖放、右键/面板动态修改端口数。
   * **拖拽交互收尾与焦点安全**：统一由 `CommitActiveDrag()` / `CancelActiveDrag()` 收口活动拖拽状态——拖拽（含 `Ctrl+拖拽` 已生成副本）中途触发 `Undo`/`Redo` 或 `Delete`/`Backspace` 时先原子落盘当前拖拽为独立命令再执行撤销或删除（迟到鼠标释放绝不重复压栈）；`Esc` 完全回滚未完成移动、线段拖拽或未提交副本且不压栈；`focusOutEvent` 自动重置 `space_pressed_` 并清理 `kPan` 状态防止粘滞平移；仅当空闲态进入 `kPan` 且按住与起手一致的按键才允许结束平移；`R` / `F` 视图快捷键过滤 `Ctrl` / `Alt` 修饰键。
   * **独立桌面入口、测试拆离与 HiDPI 跨屏适配**：Windows 下以 `WIN32` 子系统链接 `Qt5::WinMain` 启动 `apps/canvas_app`（产出现有唯一商业桌面可执行程序 `canvas_app`，支持 `--hidpi=on|off` 默认开启 `AA_EnableHighDpiScaling`/`AA_UseHighDpiPixmaps`、`--scale <N>` 默认加载多领域示范模型，以及 `--config-dir <path>` 覆盖外置配置目录）；独立可执行测试/压测目标 `test_canvas_ui`、`test_canvas_core`、`test_visual_golden`、`test_canvas_interaction` 与 `bench_canvas_smoke` 分别链接静态库 `canvas_widgets` / `canvas_interaction` / `canvas_render` / `canvas_core`。`CanvasWidget` 在 `showEvent` / `moveEvent` 中跟踪顶层 `QWindow::screenChanged` 与 DPR 变化并自动递增版本号失效离屏缓存。
4. **近距模块缓冲**：若业务画布允许两个相连模块间距小于 `2 * cfg.buffer`（默认 `16 px`），建议将 `cfg.buffer` 调至 `4.0 ~ 6.0` 以减少缓冲框互叠导致的 `Status::kDisplayOnly` 退化。
5. **分层画布建模 UI（`canvas_core` + `canvas_render` + `canvas_interaction` + `canvas_widgets`）**：
   * **外置 JSON 热配置、领域内核、`BlockRegistry` 单一真相源与 5×5 px 硬下限**：`modules/canvas_core` 落地纯 C++17 无 GUI 领域内核——包含 `CanvasModel`（统一语义 `BlockKind`、中性化 `PhysicalDomain` / `SignalType::kPhysical` 与 8 类数值直显能力字段）、`BlockRegistry`（统一注册 47 类内建块，含 `Sources` 下的 `Step` / `Pulse Generator`、`Electrical` 下的 14 类电气元件、`Electrical / Power Grid` 下的 7 类电网单线图 SLD 元件及 `default_physical_signal_pin_ids` 混合端口真值、`key_parameter_name` / `overflow_placeholder` / 能力标记，并驱动 `LibraryWidget`、`QuickInsertPopup` 及 `AddBlockFromTemplate` / `AddWire` 混合信号自动识别）、`SelectionModel`（混合选区共存、`SetMixedSelection` 与参考块/焦点管理），以及基于 `QFileSystemWatcher` 目录监听 + 100 ms 防抖 + `QSaveFile` 原子写入的 `ConfigService`（管理 `CanvasThemeConfig.json` / `InteractionConfig.json` 并统一全部 `QSettings` 为 `("localroute", "block_canvas")`）；所有建块（`AddBlockFromTemplate`）、缩放（`UpdateBlockResize`）、匹配尺寸（`MatchSizeSelection`）与路由器加载（`InstallInitialRouter`）入口统一通过 `ClampBlockDimensions` 强制执行 `>= 5.0 × 5.0 px` 世界尺寸下限。`CanvasModel::BlockShouldShowName` 确立 Hover 最高优先级（悬停无视 `force_hide_name` 并配合可配置 `block_name_hover_delay_ms` 停顿显示，`edit_key_parameter_on_add` 仅对含非空 `key_parameter_name` 块生效）并支持模型级 `hide_automatic_block_names`（默认 `true`）与单块 `Auto / Name On / Name Off` 三态菜单；`CanvasSignalState::signal_dimension`（`UpdateDiagram()` 沿 `Bus Creator` 输入求和并跨 `Goto→From` 传播，保留无冲突显式非标量维数）与 `show_signal_dimensions` 在实时层与离屏 `RenderPipeline` 均通过共享 `ComputeSignalDimensionLabelPoints()` 绘制非标量维度标签。`CanvasRenderer` 全量绑定实时 `ThemeConfig`，并在 Classic 主题（`!modern_theme_enabled_`）与低缩放（`zoom_ < shadow_lod_min_zoom`）下严格跳过块阴影绘制。每个 `CanvasPageSnapshot` 持有独立 `QUndoStack`（上限 101 步），切页互不污染；`saved_pages_` 生命周期纳入 `EditPayload` 随 `Ctrl+G`/删除子系统的 Undo/Redo 自动托管，并在 `ResetCanvasStateForLoad` 统一清理；连续键盘箭头微调通过 `CanvasEditCommand::mergeWith()`（固定 ID `1001`）合并为单步 Undo。UI 侧已将路线空间索引统一切换为 `canvas::core::SpatialSceneIndex` 成员 `route_spatial_index_`（与 `canvas_geometry_core.h` 共享纯 C++17 正交几何工具），为连线/顶点/分支/切线/信号标签 Hit-Test 提供近 $O(1)$ 安全空间裁剪；同时 `SnapEngine`、`CommandStack` / `ScopedTransaction` 与 `CanvasDocument` / `PageSession` 已作为无 GUI 领域组件在 `canvas_core` 就绪并通过无头测试。
   * **实时框选与两遍选中高亮**：`kRubberBand` 拖动全程通过 `UpdateRubberBandLiveSelection()` 按相交/包含规则实时增减选中状态，并隐藏 `FloatingActionBarWidget` 且屏蔽每帧 `SelectionChanged()` 发射（松手一次提交，`Esc` 无损回滚至框选前快照）；选中信号线采用屏幕像素对齐两遍法（普通 `5/7 px`、多选参考线与分支父干线 `9 px` 奇数纯色 `#3399FF` 无渐变蓝晕，去除 `1 px` 中心后每侧 `2..4 px` + 严格 `1 px` `rgb(0,0,0)` 纯黑内芯，未悬停时不渲染静态两端圆圈、仅鼠标悬停已连端口时保留可拖离圆圈提示）；分支公共父干线仅在“单独选中单个分支网（无其他模块/注释/区域/悬空线选中）”或“多选参考基准 `reference_conn_id_` 命中该分支网”时通过 `ComputeCommonPrefixLength` 加粗为 `9 px`（下游子线与入线箭头保持普通 `5/7 px` 高亮），若框选模块与连线且基准为模块或他线则分支父干线保持普通 `5/7 px` 高亮；点击子线时通过 `trimmed_hi_routes` 保持上游父干线不高亮、仅子线高亮；按进入顺序 / `Shift`/`Ctrl` 优先级统一维护 `ReferenceSelectionKind`（`kBlock` / `kConn`）——仅当跨多元素总选中数 `>= 2` 且非单网分支树时，首入块绘制四角参考 L 型短角标，或首入信号线在两遍法中增强至 `9 px` 光晕与 `4.0 px` 箭头描边（单选不叠加多选参考装饰）；`<= 512` 可见元素全量实时重绘，`> 512` 使用离屏快照底图叠加实时命中高亮。
   * **六层高分屏渲染管线与连续缩放保真**：Layer 0（画布/Watermark/Trace Dim Veil）→ Layer 1（视口裁剪后的 Area 底框）→ Layer 2（固定 `1px` Cosmetic 信号线与编译态/物理域色、选中两遍法底晕 + 原色内芯、X 分桶无底色缺口连续 `QLinearGradient` 渐变断口 / `kHop` 跨线跳桥、度数 ≥ 3 焊点、悬空红虚线 stub、饱满 `8.0 × 8.8` 实心入线箭头；未选中控制线末端统一回缩 `tip_inset_world + 0.5 * arrow_len` 防止黑线穿出圆形加法器等尖端；`zoom < 1.0` 时未选中控制与物理/电气连线及母线短柄经 `ApplyBlockBorderZoomFade` 按 `0.15 + 0.85 * zoom` 平滑淡化）→ Layer 3（视口裁剪模块、按 `ComputeSoftShadowScale(zoom)` 随缩放从 `1.0×` 连续增强至 `2.5×` 的 7 层偏移 `(3.0, 3.5) px` 等效 ~38%–40% 软阴影、`[1.0, 4.0] px` 连续递增且 `zoom >= 1.0` 由 `DrawSnappedRectBlockBorder` 绘制的严格纯黑 `rgb(0,0,0)` 无灰边边框（`zoom < 1.0` 时控制边框按 `ComputeBlockBorderOpacityFactor` 同步平滑淡化）、按完整 `rect` 填充且空闲外侧限定端口/动态加口命中的 `kNarrowBar`、按 DPR/版本号缓存的 HiDPI `ContentPreview` 离屏 `QPixmap`、随 `zoom_` 等比描边的端口 `>` 与动态 `+`/独立裁剪的非 Area Annotation）→ Layer 4（Smart Guides/预连接提示/新建虚线框与 `#333399FF`/`#66A3FF` 选框）→ Layer 5（通过共享 `ComputeSnappedBlockFrame` / `DrawBlockSelectionFrame` 实现全缩放 0px 白缝紧贴黑框的连续缩放蓝色选中轮廓 `ComputeBlockSelectionOutlineWidthPx` / `ComputeBlockSelectionOutsetPx` 及纯外侧发光条、自适应避让蓝框的参考四角 L 括号、涵盖内部有效连线与选中注释/Area 的 `HasMultiSelectionBox()` 多选包围盒及 `HitTestMultiSelectionBoxEdge()` `±6 px` 外框边带整体拖拽、由 `ActiveResizeHandleBlock()` 驱动的悬停/块内热区 Corner Resize Handles、Action Bar `...`、Simulation 运行态浅灰编辑锁定蒙版、停靠左下角自动避让 `editor_palette_` 与角标胶囊的 HiDPI 离屏 `QImage` 缓存鸟瞰 Minimap、Hints、Palette 及右上角默认开启的现代浅色可拖拽性能诊断 HUD）。自定义光标按当前屏幕 DPR 渲染高分屏位图；100% 缩放对齐 `0.5px` 像素中心且强制 `Qt::MiterJoin`。
   * **完整导航、Area 组操作与操控闭环**：支持 `Scroll wheel controls zooming` 互斥、鼠标锚点缩放、触摸板 `ZoomNativeGesture`、左下角自动/可切换鸟瞰预览（`MinimapMode`: `auto` 超出视口自动浮现 / `always` 常驻 / `off` 关闭，含右上角 `×` 收起热区、左下角 `Map: ...` 胶囊与 `视图 -> 鸟瞰预览` 菜单，`minimap_wire_limit = 3000` 分级绘制 `Area`/信号线/普通与高亮选区块、支持点击跳转/框内拖移与滚轮缩放且主画布平移缩放零重建 `QImage` 缓存）、`Space` 多义手势（短按 Fit、长按 250ms 临时呼出 Minimap——帮助面板显式标注为 Demo 快捷键、按住平移、`Space+F/0/+/-/Arrow`，其中 `Space+0` 保持视口世界中心并恢复 100% 缩放）、`M` 切换 Movement / Selection 模式、双/多标签页（`Ctrl+双击`）与独立窗口（`Shift+双击`）打开子系统（`MainWindow` 所有多标签信号连接均校验发送者为当前激活标签页）、可点击面包屑、`Esc` 返回并高亮退出块、`Ctrl+[/]` 视图历史、`Ctrl+U` `Look Under Mask`；Area 支持拖曳顶栏/边框整组移动所含块与内嵌注释（+Undo/Redo）、`Alt+拖拽` 仅移动 Area 本身及 `Ctrl+拖拽` 整组复制（+Undo）；悬空红虚线可点击/框选选中与 `Delete`/右键删除（支持 `Undo/Redo`），且绑定模块移动/缩放/旋转/翻转时整条悬空折线严格正交刚性随动；Corner-only 缩放、缩放自适应吸附与 Hit-Test 容差、`mousePressEvent` 快照 `shiftAtPress/ctrlAtPress`、`Ctrl+Drag`/`RightDrag` 复制（与右键单击菜单零冲突）、4 级吸附优先级 + 滞后与拖块自动切分信号线。分层自动排版已通过 `ArrangeSystemAutomatically()` 独立落地（见下文），跨窗口双向同步仍拆出独立排期；纯重布线入口明确文案为 `"全图重新布线"` / `"重布"`。
   * **单输入防重连、4 种分支、内联隔离与快捷键分工**：连线校验对标量单输入端口阻止重复接入占用引脚，同时对 `PhysicalDomain != kNone` 物理守恒端口放行多线连接；支持完整 4 种分支手势、退化焊点清理、12px 最小 Lead-out 与缩放自适应 `<5px` 共线自动合并、`Shift+Drag` 拐点斜线、线端改接/脱开、中段删块 `Signal Line Healing` 恢复；使用 `Inline Editing Guard` 完全隔离编辑态快捷键，`Quick Insert` 支持 `Ctrl+.` 单击直开 Actions 页签、Blocks+Details（含 `library_path` 与语义描述）+上下文过滤与插块后主参数续编；`?` 切换 `HintsPanelWidget` 折叠态（带 `collapse_cache_` 仅模式变化读 `QSettings`），`F1` / `Ctrl+Shift+?` 打开 `ShortcutsHelpDialog`（全 UI 禁用彩色 Emoji，改用纯矢量图标与 ASCII 徽标）；`QDataStream` 剪贴板锁定 `QDataStream::Qt_5_12` 并显式包含 `<QTabBar>`。
   * **非破坏性编译态与仿真态视觉覆盖层**：顶栏 `Debug` 视觉覆盖下拉菜单及信号/模块模型中提供编译态线型、物理域色（`PhysicalDomain` / `SetPhysicalDomainsColorEnabled`）、Sample Time 文本角标、Logging/TestPoint/Breakpoint 列表联动（切换记录/测试点/断点已接入 `Undo`）、Edit-Time Diagnostic 卡片以及 Port Value Labels 数值/矩阵/Bus 气泡的渲染与热区交互切换；开启 `Compilation Visual Preview` 时以只读/暂存覆盖语义展示预览，关闭后完整恢复用户原有的 `domain`、`logged` 与 `sample_time`。
   * **最小扰动单块拖拽、物理端口随转、Selection Mode 完整键盘与前景遗传（Stage 2A）**：模块拖拽、缩放与键盘方向键微调严格遵循最小扰动原则——仅移动当前选中的模块并重布相邻连线，绝不连带移动未选中的邻接模块；`TransformBlockPins` 区分 `PortRotationMode::kDefault`（标准控制块翻转方向时保持上/下端口分布语义，顺/逆时针 `Ctrl+R` / `Ctrl+Shift+R` 旋转）与 `kPhysical`（物理域刚性随转全引脚并维持守恒域标签）；Selection Mode（`M`）支持 `Ctrl+Space` 切换焦点选中、`Arrow` 切换焦点、`Ctrl+Arrow` 仅移动焦点、`Shift+Arrow` / `Ctrl+Shift+Arrow`（跳过跳至最远块）增补多选以及 `Ctrl+Home` 跳至左上角首块并保持单击 `Space` 的 Fit/Pan/Minimap 手势不变；实时渲染器 `CanvasRenderer` 与 `canvas_render` 在 `kTunnel` 模式下同步接入零白底连续渐隐（含 `crossing_vertical_under_horizontal=false` 时的双向 Y 轴 64 分桶切割），出线及入线箭头继承源模块非黑 `foreground_color`，过窄块内关键参数按块型触发 `-K-` / `-C-` 紧凑溢出退化。
   * **表达式估值内联编辑、空画布双栏 Quick Insert、空框选/关联跳帧与总线/标签/拖放增强（Stage 2B）**：`canvas_core` 提供零 GUI 依赖的 `ISymbolEvaluator` / `DefaultSymbolEvaluator`（支持四则/乘方/括号、`pi`/`e` 与工作区符号表，通过 `SetSymbolEvaluator` / `SetWorkspaceVariable` 注入画布）；对已单选且支持 `supports_inline_value` 的模块单击块体即可原位编辑关键参数，未提交修改以浅黄底色（`#fffbe6`）及琥珀描边标注并在右侧实时浮出 `"= <val>"` / `"! <err>"` 表达式估值预览，`FitSelectedBlocksToContent()` / 右键 `Fit to Content` 自动按参数、标签与端口名称延展模块尺寸（+Undo）；`QuickInsertPopup` 升级为 `470×290` 左右分栏结构（右侧 `DetailsPane` 实时展示库路径、端口/直显能力徽标与语义描述），空画布双击打开时预选首行 `"Create Annotation"`；空框选释放激活 `FloatingActionBarWidget::kEmptyMarquee`（直达从框选区域创建 `Area` / `Subsystem`）；`Related` 动作除高亮同名 `Goto`/`From` 或直连邻居外通过 `PanViewportCenterTo` 自动将视口跳帧并轮询对准相关块；`Bus Selector` 右边界或右键触发 `BusElementPickerPopup` 收集上游信号与端口元素并发起 `AddBusSelectorOutputPin`（带 `PortElementLabel` 与完整 `Undo/Redo`）；`Goto`/`From` 支持 `Ctrl+Shift+Drag` 拖曳撕离与右键生成配对块（`CreatePairedFromForGoto`）；从左侧 `EditorPaletteWidget` 拖出 `Zm` 缩放工具（MIME `application/x-localroute-zoom-tool`）释放至目标块自动调用 `ZoomToBlock()` 特写居中。
   * **模型层次浏览、端口标签四模式、Content Preview 七规则、富文本注释连接线与工程序列化（Stage 3）**：新增与 `LibraryWidget` 彻底分离的 `ModelBrowserWidget`（挂载于 `ModelBrowserDock`，`ToggleModelBrowserRequested` 切换模型树面板，`Click` / `Ctrl+Click` / `Shift+Click` 分别支持当前页、新标签页与独立新窗口导航）；子系统支持 `Show Port Labels` 四种模式（`FromPortIcon` / `FromPortBlockName` / `SignalName` / `none`）、未封装保护的端口边沿重排与编号自动递增，以及 `F2` / `Ctrl+1` / `Ctrl+2` + `Up/Down` 连续快编相邻端口标签；`ShouldRenderContentPreview(...)` 在 `canvas_render` 与 `CanvasRenderer` 中严格裁决全部 7 条抑制规则（开关、封装、自定义图标、`has_custom_mask_image` / `no_read_or_write` / `protected_or_unloaded_model`、嵌套深度 `nesting_depth >= content_preview_max_depth` 与最小像素门槛）；框选同时覆盖 `Area` 与内部块按 `Delete` 时通过 `selected_area_ids_` 纳入单一原子 `kDeleteItems` 事务一键双删与单步 Undo；`CanvasAnnotation` 扩展富文本 HTML 渲染、悬浮格式化工具条、`ExpandTeXSymbols()` 希腊字母替换、`link_url` 超链接与随目标移动的 `Alt+拖拽` 注释 `AnnotationConnector`；`ViewmarksGalleryWidget` 提供 Personal/Model 双页签缩略图画廊，并在子系统删除或加载缺页时将对应书签标记 `dimmed = true` 变灰禁跳；`ModelSerializer`（`schema_version = 1`）与 `SchemaMigrator` 实现多层级工程、`signal_dimension` / `show_signal_dimensions` / `hide_automatic_block_names`、手调折点、注释与模型 Viewmark 的 `.json` 原子存取及 `MainWindow` `*` 脏状态提示，并对只读工程文件提供「设为可写并保存 / 另存为 / 取消」三选一保存保护。
   * **14 态 Port Value、13 槽 Timing Legend (`Ctrl+J`) 与多物理域端口体系（Stage 4）**：`PortValueState` 扩展至全部 14 种语义态（`kNoData`/`kGround`/`kAction`/`kFunctionCall`/`kNotADataSignal`/`kMatrix`/`kEllipsis`/`kClickToAddSignals`/`kEmpty`/`kInaccessible`/`kNotUsed`/`kRemoved`/`kOptimized`/`kUnavailable`）并配备 `PortValueStateDisplayText()`、`PortValueStateIsMuted()`、`port_value_refresh_interval_ms`（默认 `1000 ms`）合并节流计时器及仿真态单击信号线切换浮窗；`PortValuePopover` 升级为可勾选总线叶节点与 `"Show only selected"` 过滤并回写至 `CanvasSignalState`（同步纳入 `ModelSerializer` 持久化）；`SampleTimePalette` 提供 `classic` 与 Okabe-Ito `color_blind_accessible` 双预设及 `ResolveSampleTimeColor()` 全 13 槽映射，配套 `TimingLegendDialog`（`Ctrl+J` 与 `Debug -> Timing Legend...`，支持预设切换、`Period (s) / Freq (Hz)` 切换、速率勾选过滤变暗非匹配块及点击行聚焦源模块）；`CanvasBlockState` 支持主/副双物理域 `secondary_domain` 与 `physical_signal_pins`。无论是否开启 `Compilation Visual Preview`，`CanvasRenderer` 与离屏 `render_passes.cc` 均统一对**未连线物理守恒端口**无条件绘制空心小方框 `□`（置于块体填充与边框之后防裁剪），**连线后全部端口标记彻底隐藏**，混合控制口保留折线 `>` 与外向三角形，控制信号线采用固定 `1px` 闭区间像素对齐线宽并绘制随世界缩放且与 `1px` 信号线像素中心严格共轴对称的实心箭头；`SignalType::kPhysical` 电气/物理连线（含待提交与选中橡皮筋预览）区分于控制线，统一使用 `ComputePhysicalWireScreenWidthPx(zoom, 1.4)` 在世界坐标系下开启抗锯齿配合 `Qt::RoundCap + Qt::RoundJoin` 绘制（与电气元件内部引脚及母线短柄保持 1:1 同轴共线与同步缩放，选中态使用 `ComputeSelectedPhysicalWireHaloWidthPx(zoom, is_reference)` 自适应外包裹蓝晕；默认 `physical_domains_color_enabled = false` 呈纯黑色，开启物理域配色后按域着色）并**无条件隐藏终点实心箭头**；`CanvasModel::BuildConnectionNetIds` 按同物理域共享 `(block_id, pin_id)` 无向 Union-Find 为物理线分配等势网 ID（控制线沿用有向 `(src<<32)|sp`），同步驱动实时与离屏管线的 `ComputeSolderJoints(..., &conn_net_ids)` 等势 T 节点焊点、同网高亮与交叉跳线过滤，并通过 `SyncRouterEquipotentialNets()` / `SetEquipotentialNetIds(...)` 同步写入 `LocalOrthogonalRouter` 与 `AsyncLocalRouter`，使 `ChannelNudger` 与局部避障重布保持同物理网多源共享母线不裂散；交互拖拽、`TryAutoConnectBlocks`、`TryBranchToTargetBlock` 与反向分支（Branch Gesture #3）统一通过 `EffectivePinDomain` / `ArePinsCompatible` 拦截跨类误连。CMake `apps/canvas_app/` 产出唯一商业桌面主可执行程序 `canvas_app`（链接静态库 `modules/canvas_widgets`）。
   * **商业工作台壳层、矢量符号绘制、4 页上下文属性检查器与分类元件库（Phase A）**：
     * **`BlockSymbolPainter`（`modules/canvas_render`）**：基于纯 `Qt5::Gui` 的 `DrawBlockVectorSymbol(...)` 与 `RenderBlockDescriptorIconImage(...)`（按实际形状 `body_r` 贴边定位并保持 `kSumCircle` 等圆/`kGainTriangle` 默认宽高比居中缩放，支持圆弧投影及 `Bus` 蓝框双层竖条与深色 `Mux` 区分）为 `Scope`（深灰波形屏幕 + 青色波形）、`UnitDelay`（标准分式 `1/z`）、`Step` / `Pulse Generator`、`PhysicalComponent`（分域锯齿/电磁纹饰及全套电气原理图矢量符号：电阻/电感/电容/二极管/IGBT/电流与电压传感器/直流与受控电压源/接地/变压器/三相源与三相负载，按 $R_{\text{cw}}^{qt} \circ F_h$ 随 `quarter_turns`/`flipped` 刚性旋转翻转并保持内部文本正向可读）、`DataStoreRead/Write`、`Obstacle`（斜线阴影）及字符串等内建块提供精细矢量图元与 2x HiDPI 预览图标，同时接入 `RenderPipeline`、`CanvasRenderer`、`LibraryWidget` 与 `QuickInsertPopup`；`CanvasTestDriver::AddBlock` 同步继承 `default_physical_signal_pin_ids`。
     * **可搜索分类元件库（`LibraryWidget`）**：由扁平列表重构为“顶部实时过滤框 + 分类折叠树（`QTreeWidget`）”，内置 `BlockRegistry::Default()` 全量块并附带 2x 矢量图标，支持 `kBlockTemplateMime` 拖拽建块及双击触发 `TemplateActivated`；`ModelBrowserDock` 与 `LibraryDock` 改为左侧垂直分栏常驻显示，不再互相折叠遮挡。
     * **4 页上下文敏感属性检查器（`PropertyInspectorWidget`）**：挂载于右侧独立 Dock（`property_inspector()`），依据选区实时自动切换 **Overview（画布概览/全局开关） / Block（单一模块身份、参数求值、色彩/放置方位/注释态/物理域/采样率/子系统端口标签/端口增减） / Signal（信号名/Port Value 状态/记录/测试点/断点） / Multi-Selection（批量对齐/尺寸匹配/分布）** 四套专业视图并支持回写刷新渲染。
     * **完整桌面壳层与丰富内置启动场景**：`MainWindow` 增加标准顶部 `QMenuBar`（File / Edit / View / Simulation / Debug / Help）、矢量 HiDPI 工具栏图标、清爽浅色工作台 QSS，且 `main.cc` 默认以 `LoadPresetModelingShowcase()`（`initial_scale = -3`，支持 `--scale <N>` 参数）启动展示包含双 `Area`、矢量 `UnitDelay` / `Scope`、`Subsystem`、`OutBusElement`、`Goto/From`、多物理域电阻/执行器及 TeX 富文本注释连线的多领域工业示范图；并在 `scale_combo_` 中提供 `LoadPresetBoostConverter()`（`-4`）、`LoadPresetBoostClosedLoop()`（`-5`）、`LoadPresetThreePhaseAndIsolation()`（`-6`）、`LoadPresetIeee9BusWithFault()`（`-7`）、`LoadPresetSubstation32Bay()`（`-8`）、`LoadPresetDoubleBusbarWithCoupler()`（`-9`）、`LoadPresetPowerGridHybridControl()`（`-10`）、`LoadPresetProvincialGrid3000()`（`-11`）与真实 426 站省网 `LoadPresetRealProvincialGrid1338()`（`-12`）九大电气/混合域/电网场景预设；同时在 `CreateSubsystemFromSelection()` 中按需延迟修剪未选中母线引脚、完整快照并恢复内部及跨边界连线 `CanvasSignalState`、为跨边界连线自动生成对应物理/控制边界端口、迁移打包区域/注释，并在 `ActivatePage()` 与 `InstallExternalPage()` 中增量保留已有合法路由及物理等势网映射（`kAsync` 仅通过 `StartDirty()` 补算待定连线，不以 `StartAll()` 冲毁已保存路径）。
   * **渲染/相机/快捷键三层切换与单体文件模块化拆分（Phase B）**：
     * **`RenderPipeline` 与 `ViewportCamera` 正式切换**：`CanvasWidget` 内置 `ViewportCamera`（统一 `WorldToScreen`/`ScreenToWorld`/`WorldViewportRect`/锚点缩放与视口平移变换数学）与 `RenderPipeline`（以 `GridBackgroundPass` 作为 Layer 0，并通过 `CallbackRenderPass` 顺序调度 Layer 1 Areas → Layer 2 Signals/Crossings/Badges → Layer 3 Blocks/Annotations/Trace → Layer 4 Interactive Previews → Layer 5 Screen Overlays/HUD）。
     * **`ShortcutRegistry` 快捷键接入**：`CanvasWidget::keyPressEvent` 将帮助、提示开关、撤销/重做、创建子系统、`Look Under Mask` 及视图历史等热键统一交由 `canvas::interaction::ShortcutRegistry` 解析并延续 `Inline Editing Guard` 隔离契约。
     * **单体拆分治理**：提取 `canvas_widget_types.h` 与 `canvas_render_helpers.h`，消除原 `canvas_widget.cc`（3,513 行）、`canvas_events.cc`（4,249 行）、`canvas_renderer.cc`（3,161 行）、`canvas_wiring.cc`（1,985 行）、`canvas_overlays.cc`（1,513 行）、`canvas_navigation.cc`（1,039 行）、`main_window.cc`（888 行）等超级文件，全部 `.cc` 源码按职责拆分为 ≤ 795 行的独立编译单元。
   * **人机工学平滑视口动画、浏览器高分屏图标与紧凑视口防重叠（Phase C）**：
     * **平滑三次缓出拟合动画**：`CanvasWidget` 新增 `AnimateCameraTo(...)` / `SetFitAnimationMs(...)`，桌面端默认启用 `140 ms` 三次缓出（`1 - (1 - t)^3`）视口过渡并在鼠标滚轮/拖拽起手即刻中断以保持零滞后；当 `fit_animation_ms <= 0` 或离屏不可见时自动切换零延迟瞬时贴合以保证测试确定性。
     * **层次浏览器高分屏矢量图标**：`ModelBrowserWidget` 直接复用 `RenderBlockDescriptorIconImage` 为根节点（`ModelReference`）与各级 `Subsystem` 节点生成 `18×14 @2x` HiDPI 矢量图标。
     * **紧凑视口浮层防重叠布局**：重构 `LayoutOverlayWidgets()`，根据底部胶囊控件（`data_badge_pill_`、`perspectives_pill_`）与左侧工具条（`editor_palette_`）动态留白，`HintsPanelWidget` 与 `TraceNavBarWidget` 在 `640×480` 小视口下保持无遮挡零碰撞排布；完善 `QMenu` 分隔线与深色 `QToolTip` 视觉样式。
   * **商业工作台视觉升级、100% 启动居中与空框选悬浮栏统一（UI Polish）**：
     * **Lucide SVG 图标库与 HiDPI `QIconEngine`（`ui_icons.h/.cc` + `Qt5::Svg`）**：通过 `CMAKE_AUTORCC` 将 39 枚 Lucide 开源 SVG 图标（ISC 协议，`resources/workbench_icons.qrc`）内嵌进 `canvas_widgets`；`UiSvgIconEngine` 使用 `QSvgRenderer` 按 `Normal` / `Active` / `Selected` / `Disabled` 状态实时着色并正确实现 `QIconEngine::ScaledPixmapHook`（避免 Qt 5.12 `pixmap()` 重复乘算 DPR 导致图标翻倍与文本裁剪），全面替换顶部工具栏、左侧画布工具条（`EditorPaletteWidget`）、上下文悬浮操作栏（`FloatingActionBarWidget`）、面包屑与四角胶囊按钮的图标。
     * **原生 `QToolBar` 响应式布局、`Fusion` 主题与屏幕尺寸自适应**：移除非折叠的整条容器控件，改为 `QToolBar::addWidget` / `addSeparator` 原生工具栏排版（通用动作采用紧凑图标按钮，主功能保留图文按钮），`apps/canvas_app/main.cc` 启用 `Fusion` 风格（配合 `WorkbenchProxyStyle` 禁用 `SH_ComboBox_Popup` 使全部下拉列表贴合控件正下方弹出，并辅以全局 `combobox-popup: 0` 样式）与 `Microsoft YaHei UI` / `Segoe UI` 无衬线字体，按主屏可用区域限制初始窗体尺寸并显式通过 `resizeDocks` 均衡分配左右侧栏宽度，修正 `QTabBar::tab` 与面包屑裁剪。
     * **启动默认 100% 缩放与延迟居中（`pending_initial_center_`）**：`LoadPresetModelingShowcase()` 与 `InstallInitialRouter()` 统一默认 `ResetLocalView()`（100% 缩放）；针对窗口构造期视口尚未完成首次布局（`!isVisible() || width() <= 120`）的情况记录 `pending_initial_center_`，并在 `resizeEvent` / `showEvent` 中按真实视口尺寸完成居中归位。
     * **空框选单一悬浮操作栏**：移除 Layer 5 中旧版 `QPainter` 自绘 `EmptyBoxCue` 卡片，统一由 `FloatingActionBarWidget::kEmptyMarquee` 承载（隐藏多余 `⋯` 展开按钮、失焦不自动折叠、强制激活布局后在框选区域上方/下方居中避让定位，单击空白处立即收起）。
   * **万级交互与渲染热路径治理（10k/20k 60+ FPS Fast Paths）**：
     * **按需局部预检与跳过**：`UpdateSplitAndPreconnectPreview` 当模块全部端口已连线时直接跳过 `QueryBlocks`，消除冗余空间索引查询。
     * **工作台事件与样式节流解耦**：新增结构变更信号 `HierarchyChanged()`，将 `StatusChanged` 与 `ModelBrowserWidget` 全树重建 / 2x 图标光栅化及 `PropertyInspectorWidget` QSS 重算彻底解耦；`UpdateStatusSummary` 对窗口标题与 `QStatusBar` 文本实施变更去重与 80 ms 节流；`FloatingActionBarWidget::Configure` 缓存配置签名避免高频缩放/选区同步销毁重建按钮。
     * **六层绘制全视口裁剪、合批与静态背景缓存**：`ScreenToWorld` / `WorldToScreen` 改为内联仿射数学；`CanvasWidget::CachedConnectionNetIds()` / `InvalidateConnectionNetCache()` 缓存全图连接等势网映射（配合连接数与信号状态数防陈旧校验，并在路由缓存、属性面板、Undo/Redo、等势网同步与离屏缓存失效时同步失效）消除每帧重复 `BuildConnectionNetIds` 重建；`IsCompiledCustomWire` 与 Layer 2 信号覆盖过滤（`visible_overlay_conns`）消除默认 20k 连线的按值结构体拷贝与双遍全表扫描，且在 `route_cache_.size() > 256 && zoom_ >= 0.20` 时优先走 `route_spatial_index_.Query(vp)`；`low_detail` 低倍视图跳过次像素短线段与 10k `z_order` 排序；`DrawLayer5ScreenOverlays` 先做视口裁剪，在 `zoom >= 0.15` 下以 `QVector<QRectF>` 批量 `drawRects` 替代逐块抗锯齿描边（>256 块跳过外围发光描边），`low_detail` 下跳过逐块重复轮廓（仅留总包围盒与基准角标）；`kRubberBand` / `kZoomBox` / `kCreateAreaBox` 拉框期间将静态 Layers 0–3 缓存在 DPR 感知的 `rubber_band_backdrop_` `QPixmap` 中，实现约 1.7–2.0 ms/帧拉框实时反馈；框选松手连线相交检测同步切换为 `route_spatial_index_.Query(sel_box)`。
6. **分层自动排版引擎（Auto Arrange V3：`layered_*` + `canvas_core` + `canvas_widgets`，完整规格见 [auto_arrange_spec.md](specs/auto_arrange_spec.md)）**：
   * **L0 纯 C++17 四模块核心（`include/localroute/layered_layout.h` / `src/layered_*.cc`）**：提供 `BlockLayoutHint`（含 `pin_to_left_boundary`、`pin_to_right_boundary`、`is_flipped`、`locked`、`area_id`、`parent_area_id`、`is_state_or_delay`、`allow_auto_flip`、`has_orig_pos`/`orig_center_y`、`min_content_width` 与四向 `label_*_pad`）、`EdgeLayoutHint`（`label_width` / `label_height`）、`LayoutConfig`（含 `target_component_aspect_ratio = 1.6` 多连通分量 2D 货架装箱宽高比控制）、`LayoutQualityMetrics`、`ComputeLayeredLayout(..., edge_hints = {}, area_parent_map = {})` 及 `ResolvePartialLayoutAgainstFixedObstacles()`。核心流程涵盖：① 弱连通分量与**最多 3 层树形嵌套 `Area`** 自底向上装箱（当多节点连通分量超过 2 个且竖排高度超出目标宽高比时自动切换 `2D` 行优先货架装箱以避免超长单列竖条）、可选显值块宽适配（`resize_to_fit_content`）及预算门控（`max_total_nodes_budget = 60000`）；② **延迟感知语义 FAS + 保守顺时针纯反馈单链自动翻转**（严格要求移除后 SCC 余图无环以防耦合多环误翻），水平镜像规则与 `TransformBlockPins` 100% 一致，下置右向左独立通道实现**零反馈虚节点**；③ **$N \le 2000$ Network Simplex 最小边长分层 / $N > 2000$ 四轮逆拓扑右推启发式**，叠加同源 `NetKey` 共享虚节点链与高扇出外围总线；④ 共享 `ClassifyNorthSouthSide` / `ComputeNorthSouthClearanceParams` 统一活动北/南端口垂直占位（`ns_port_pad`）与代理预处理、超边跨度 Fenwick 去交叉（含原 `orig_center_y` 平局保护）、**迭代版 Brandes–Walter–Zink（2020 勘误）尺寸及端口感知 BK 对齐**（显式栈免疫万级栈溢出、多扇出最高目标优先偏向）及带近邻窗口/双向冲突保护的单遍 $O(V + E)$ 后置 N/S 垂直引出空间补足（`pref_stub >= 16 px`）；⑤ Y 重叠分簇物理桩线去重方向感知 HCG + Kahn 分轨（$C \le 128$，含窄走廊轨数压缩与 $O(C \log C)$ 区间着色兜底）动态定宽走廊布线（`RouteLayeredCorridors`，支持相邻 `E->N/S` 与 `N/S->W` 同隙防共线错层、1-bend L 形直出及同源 `NetKey` 竖直干线共享，`PinPosition()` 无吸附精确端点）与可选质量回归门禁（`enable_quality_gate`，默认关闭）。
   * **路由器与 L1 配置扩展**：新增 `RouteMethod::kLayered` 与 `LocalOrthogonalRouter::ApplyLayeredRoutesBatch()`（全量经 `ValidateAndSimplifyRoute()` 复验发布，被拒边自动并入 `fallback_route_conns`）；`AsyncLocalRouter::ApplyLayoutBatch(moves, pin_updates, routes)` 与零 `Clone()` 入口 `ApplyLayeredLayoutAndFallback(...)` 在单锁内先执行 `FlushCoalescedEditsLocked()` 后按 `kUpdateBlockPins -> kMoveBatch -> kSetRoute` 严格 FIFO 提交（并清理失效连接、保留未覆盖脏连接及 `tight_nudged_conns_` 状态）；`canvas::core::InteractionConfig` 持久化完整 V3 `auto_layout`（含 `target_component_aspect_ratio` 与 `max_col_gap >= base_col_gap` 约束）、`minimap_height_px >= 60.0` 下限以及 `auto_layout_max_undo_snapshots = 3` / `auto_layout_async_threshold = 0`。
   * **L3 画布集成与原子撤销（`Ctrl+Shift+A` / 工具栏 `自动排版`）**：解除 `2000/500` 硬上限，`scope_count >= 1000` 自动切换 `Qt::WaitCursor`；全图模式支持树形嵌套 `Area`（超节点与模块 ID 命名空间显式隔离）与信号标签留白并输出 `>= 1500` 模块分区域引导，同时对 `quarter_turns % 4 != 0` 的旋转块禁用 `allow_auto_flip`；局部框选调用 `ResolvePartialLayoutAgainstFixedObstacles()` 两级消重叠且绝对保持未选中外部块及选中内锁定块静止；翻转块朝向 `flipped`、镜像引脚 `Pin::dirs`、`content_preview_cache_`、收敛路由快照与 `Area`/注释（含 `target_area_id`）统一纳入 `EditPayload::Kind::kAutoArrange` 单步原子 `Undo/Redo`（零 `kPending` 污染）。
   * **电气无向图与混合域（Phase E0 + E1 + E2，[electrical_hybrid_layout_spec.md](specs/electrical_hybrid_layout_spec.md)）**：
     * **Phase E0（安全底座与调度分发）**：新增 `RouteMethod::kElectrical`、`LayoutPhysicalDomain` / `ElectricalRole` 及带默认值的 `BlockLayoutHint` / `EdgeLayoutHint` / `LayoutConfig` / `LayoutResult`（含 `block_quarter_turns`、`block_flipped_states`、`block_updated_pins` 与逐边 `route_methods`）扩展字段；`src/electrical_layout.cc` 实现 `ComputeAutoLayout`（`LayoutDispatcher` 对 $r_{\text{phys}} = 0$ 直接透传 `ComputeLayeredLayout` 保持纯控制图零回归、$r_{\text{phys}} = 1$ 路由至 `ComputeElectricalLayout`、$0 < r_{\text{phys}} < 1$ 路由至 `ComputeHybridLayout`）、Union-Find 无向等势超网合并、Rail 识别剥离（`kElectrical` 白名单与双域保守隔离、底部支路与 `kGroundRef` 走廊通道优选及向外网格对齐 `bus_y`）、Prim MST + Ho–Vijayan–Wong L 型 DP + 安全错位 3 路 T 节点消歧、$O((|H|+|V|)\log N + K)$ 平面化（含 $> 64$ 端安全回退）、开放寻址 CSR 空间网格（`FlatRectGrid`）零穿块校验与 `fallback_route_conns` 自动回退。
     * **Phase E1（电气美学摆位、一般图收缩-展开与 8 态旋转闭环）**：新增 **Track A 电力电子梯形骨架对齐摆位**（`TryPlaceLadderTrackA`，含叶节点首端优先、`ElectricalRole::kSensor`/`kLoad` 语义排序、主干水平引脚轴精确共线配合仅限 Track A 的 `RemoveOverlapsVpsc2D(..., preserve_unmoved_axes=true)` 保留未移动轴、并联支路上下垂直居中对称与底部标签避让及可选 `kGroundRef` 最左回流对齐保证回流节点度数 `<= 3`）、**Track B Sparse Pivot Stress**（`PlaceSparsePivotStressTrackB`：调用独立静态函数 `BuildTrackBChainContraction` 与 `ExpandTrackBContractedChains`，对 `min(w,h) < 64` 的紧凑二度串联链与并行多重束收缩为枢纽骨架，避免大尺寸 2 引脚变电站被误收缩；在 `avoid_quadratic_bow` 下执行 $k \le 50$ 最远点地标 BFS + PivotMDS 初尺度归一化 + 主轴 90 分位尾端软压缩与有界纵横比均衡 + 仅计入固定引脚的 8 对称刚性朝向对齐 + 仅限 `LayoutPhysicalDomain::kElectrical` 的直流电势拉普拉斯 Y 轴软锚定〔含 `kIsolationBarrier` `g_virt = 1e-3` 虚拟耦合与严格避开非电气域/X 轴〕+ 枢纽度数/链跨度感知走廊预排 2D VPSC + 收缩链沿走廊法向等距并排展开与最终零红黑树分配 2D VPSC 去重叠）、**多端口及变电站框象限重分配**（`ReassignHubPhysicalPorts`：由 `BlockLayoutHint::allow_port_side_reassign` 开启，含 `min(w,h) >= 64` 的 1/2 引脚大框变电站，按邻居相对象限与边软容量分配端口并沿各边按对端坐标排序防交叉）、非 Rail 多端网 **Trunk-and-Tap（直通水平干线 + 垂直抽头）** 与 **2-pin 同侧阶梯错轨布线**（`RouteTwoPinPhysicalEdges` + `AcceptedOrthoWireIndex`，拒绝非等电位共线重叠线段并对同侧多条拐折边分配递增阶梯偏移）、**受保护 8 态离散朝向优化**（`OptimizePhysicalOrientations` + `TransformPhysicalBlockPins`，仅在 `auto_rotate_physical_components == true`、`!orientation_locked` 且 `!allow_port_side_reassign` 时执行，并在纵横比变化后以 `preserve_unmoved_axes = true` 收口），Track B **分段隔离阶梯排版**（`TryPlaceIsolatedLadderComponent`）、**并联垂向双胞胎水平展平**（`SpreadParallelVerticalTwins`）、**按所属回流网 X 质心对齐的 `kGroundRef` 锚定** 与 Track A/B 统一的 **`EdgeLayoutHint::label_width` 边标签净距补偿**，以及 Track B 后置 **局部引脚共线对齐**（`AlignLocalPinCorridors`：对 2-pin 串联线路直通/L 形走廊与度-1 叶站执行无碰撞单轴精确对齐并一次 `preserve_unmoved_axes = true` 2D-VPSC 收口）；`canvas_auto_arrange.cc` 完成 L1/L3 `InferElectricalRole`（限纯电气 `kPhysicalComponent` 精确词元匹配，覆盖 `kSource`/`kGroundRef`/`kPowerRail`/`kIsolationBarrier`/`kSensor`/`kLoad`）、基于纯几何 `min(w,h) >= 64` 区分变电站框与线路子系统的朝向锁定/象限重分配透传、`ResolveEffectiveNamePlacement()` 与 `ShouldOffsetBelowLabelFromDownPin()` 底部 `kDown` 引脚默认 `kBelow` 标签自动避让及四边引脚块右侧偏移（L1/L2/L3 渲染、命中测试与自动排版留白统一）、`ResolveEffectiveSignalLabelOffset()` 竖直导线默认信号标签右偏避让、`IsDirectBusbarToBusbarConnection()` 禁止母线与母线零阻抗直连（全交互拖线/吸附/分支/插线/预连接/自愈/程序化入口统一拦截，混合控保预设 4 母线环网改由 `CB_1`/`Line_23`/`Line_34`/`Line_14` 显式串联）、`kAbove`/`kBelow` 未选中长名称居中省略与水平溢出留白、`kSubsystem` 单遍不重叠端口标签与空预览占位抑制、旋转锁与保守 4 态非翻转掩码透传（`0x0Fu | cur_pose_bit`）及旋转/翻转合并单步原子 `Undo/Redo`。
     * **Phase E2（V3 可选 RTL 镜像、`HybridLayoutCoordinator` 与三相并行线束）**：① `src/layered_layout.cc` 外层新增可选 `flow_right_to_left`（RTL）水平镜像包络（`x -> -x`、`pin.x -> 1 - pin.x`、`kLeft <-> kRight`，互换左右边界/标签留白约束后复用全部 V3 管线并精确反镜像合并 `block_flipped_states` / `block_updated_pins`，当 `flow_right_to_left == false` 时 100% 走原 LTR 路径零回归）；② 新增 `src/hybrid_layout_coordinator.cc` 实现正式 `ComputeHybridLayout`：按物理/控制切分 $G_{\text{phys}}$（含双域元件）与 $G_{\text{ctrl}}$，上方排物理主回路，由全图 BFS 收集完整闭环驱动节点 `loop_drive_nodes` 并统计传感与闭环驱动锚点均值，当 $\bar{x}_{\text{sense}} > \bar{x}_{\text{drive}} + 20.0$ 时自动为控制子图启用 `flow_right_to_left = true`；无传感仅有开环单输出激励块时按目标引脚朝向及已落位 `phys_res.layered_routes` `obs_buf` 线障净空做无碰撞局部贴靠，并在允许自动翻转且与目标引脚同向背靠时自动水平镜像翻转停靠块以实现 0 折直连（禁止翻转时就近绕行贴靠并禁止跌入下方全局走廊）；多独立无 Area/锁定的控制环路连通分量在控制区按物理锚点拆分两层排布，按锚点左右出线侧别与上下端口顺序自动选用同心嵌套 U 型零交叉流向（LTR/RTL），跨域边在全图障碍约束与零共线重叠下按交叉数、折数与曼哈顿总长联合打分择优直连、走廊轨道或外围/顶部绕行侧翼（flank）通道（含水平折入遇障 1 阶 Y-jog 绕行），经统一校验输出逐边 `route_methods`（`kElectrical` vs. `kLayered`）与精确 `fallback_route_conns` 回退；③ `RouteElectricalNetsAndValidate` 新增 `phase_index`（`0..2`）非 Rail 电气同端对**三相并行保序线束布线**（按 `grid_snap` 向上取整至 `>= wire_channel_step` 的等距无交叉 Z/L 通道并写入 `fallback_set` 防冲突），联动 `canvas_auto_arrange.cc` `InferPhaseIndex` 为纯电气连线填充相位索引。
     * **Phase S0（线状母线与电网 SLD 数据契约与基建，[busbar_sld_architecture_spec.md](specs/busbar_sld_architecture_spec.md)）**：① `include/localroute/layered_layout.h` 在 `ElectricalRole` 末尾扩展 `kBusbar` / `kTransmissionLine` / `kBreakerSwitch` / `kFaultBranch`，并在 `BlockLayoutHint` 与 `LayoutConfig` 末尾追加全默认初始化的母线伸缩、滑动端口间距、电压等级与厂站分组契约字段；② `canvas_core` 独立新增 `BlockShape::kBusbar` / `BlockKind::kBusbar`、`CanvasBlockState` 电网属性（`voltage_level_kv`、`substation_group_id`、`busbar_auto_resize`，向后兼容旧版 JSON）及 `Electrical / Power Grid` 分类 7 类单线图矢量元件（`Busbar`、`Sync Generator (SG)`、`Power Load`、`Transmission Line`、`Two-Winding Transformer`、`Circuit Breaker`、`Three-Phase Fault`）；③ `canvas_render` 与 `canvas_widgets` 统一实现 `4.5 px` 粗实线母线 + 端部 `///` 斜线 + 电压等级着色 + 已连线焊点渲染、选中母线主轴两端 2 手柄单轴拉伸（保持厚度不变并按世界坐标重归一化已有引脚，纳入原子 `Undo/Redo`）、拖线至母线空白处沿主轴网格吸附动态新建物理端口，以及排版前 `BlockLayoutHint` 母线与电网角色透传。
     * **Phase S1（Track C 电网环网精排引擎与 IEEE 9-Bus 验收，[busbar_sld_architecture_spec.md](specs/busbar_sld_architecture_spec.md)）**：新增 `src/busbar_sld_layout.h/.cc` 实现 **Track C**（由 `ComputeElectricalLayout` 在 `enable_busbar_sld_layout && 含显式母线 && N_bus <= sld_exact_grid_max_buses && 单分量模块数 <= kTrackCExactGridMaxNodes(400)` 时接入 Mode 1/2 精确网格排版；Phase S1 早期超限曾回退 Track A/B，自 Phase S3 起超限自动升级接入 `LayoutProvincialGridMode3`）：**Stage C0** 通过母线/枢纽串联链缩减与 Tarjan 双连通/2-core 剥离区分主环骨架（含核心非母线枢纽节点及无环母线树直径主干）与外挂辐射子树（含单母线自环小支路）；**Stage C1 模式 1** 完成主环正交展开（含对称 `2x2` 四节点环）、顶部干线同轴对齐、平行双回线分车道错开与串联元件等距定姿，并对**沿平行主轴连接母线的串联链路**自动实施**垂直走廊偏移**（多行/多列环网向环心内侧偏移并同步加宽行距/列距保护带，使严格长边出线的母线以干净的 1 折 L 型角点接入串联元件而不擦过端部斜线或母线标签）；**Stage C2** 在严格尊重 `orientation_locked`、`allowed_orientations_mask` 与 `auto_rotate_physical_components` 下按等权相邻边数决策母线横/竖朝向（平局按电力单线图惯例默认水平，使对称 2x2 四节点环四角母线水平摆放且纵向馈线直出长边），并将发电机、负荷与三相故障支路（`Fault_A/B/C + R + GND`）统一外挂至背离环质心/主干法向的外侧；**Stage C3** 在 `ApplyPhysicalPose` 同步旋转空闲及跨域控制引脚的基础上按 `allow_busbar_resize`/`allow_busbar_pin_slide` 执行（有界/无界）1D 最小间距投影、严格长边出线（禁止轴向端头直插，共线邻居均衡落至较空闲长边并对称居中）与抑制侧向共线邻居引起的母线过拉伸，并以两轮 VPSC 零重叠收口，下游统一正交布线同步对前向正交象限优先 1 折 L 形；同步在 `canvas_presets.cc` / `MainWindow` 新增 `LoadPresetIeee9BusWithFault()`（`-7`）及 L0/UI 一键 Auto Arrange 验收。
     * **Phase S2（变电站精细主接线模式：双母线与 3/2 接线，[busbar_sld_architecture_spec.md](specs/busbar_sld_architecture_spec.md)）**：① **Stage C0 变电站间隔识别（`SubstationBayCluster`，`src/busbar_sld_substation.cc`）**：在原块图 Tarjan BCC 上识别共享一对等电压等级主母线且存在 `>= 2` 条含断路器串联间隔（3/2 断路器串、双母线+母联开关或含断路器的 `kBreakerSwitch + kIsolationBarrier` 隔离/变压器串联间隔）的结构，自动提取共享节点 T 接/侧口 T 接馈线与上下主母线直挂 PT/辐射子树；② **Stage C1 模式 2 平行双轨求解器**：锁定双主母线水平平行（`qt = 0`）并经 Stage C3 端口归一化后强制左右端点等长对齐（在有界侧翼偏差 `<= 2.5 * flank_step` 时做围绕 `mid_x` 的对称等长均衡），各间隔按等距 `bay_pitch`（无侧向 T 接支路时紧凑取 `90 px`）横向铺排且列内断路器/刀闸与主母线内外侧直挂辐射元件（`SG` / `Load`）共同对齐至同一间隔列中心 `col_x`（上下对侧母线端口同坐标重合为单焊点），T 接馈线沿 `+X` 向等距展开；在 Mode 3 宏观展开后支持依据 `external_peer_dir`（当全站非主母线元件允许 4 态自由旋转时）自动翻转 `bus_top`/`bus_bot` 上下极性，由 `OrderRadialsAlongMainRail` 将跨站水平与纵向联络出线错位分置母线左右对向侧翼并为受线主母线预留来线侧翼长度、保留主母线外侧端口朝向（`clamp_unaligned_face = false`），且 Stage C3 有界重投影优先锚定本地 1 跳垂直对齐端口（`is_local_aligned`），将远端跨站来线端口纳入空闲侧翼槽位而避免将本地 `SG`/负荷推成 Z 折；③ `RouteElectricalNetsAndValidate`（`src/electrical_net_routing.cc`）补齐垂直干线对称 `Vertical Trunk-and-Tap` 快速通道，实现 3/2 垂直串 `0` 折直连与 T 接焊点 `<= 1` 折直角抽头；同步新增 `LoadPresetSubstation32Bay()`（`-8`）预设与 L0/UI 验收。
     * **Phase S3（省网千级大图多级排版引擎与混合域联调，[busbar_sld_architecture_spec.md](specs/busbar_sld_architecture_spec.md)）**：① **Stage C1 模式 3 多级粗化与分区展开求解器（`LayoutProvincialGridMode3`，`src/busbar_sld_layout.cc`）**：当显式母线数 `> sld_exact_grid_max_buses` 或可移动物理节点数 `> kTrackCExactGridMaxNodes (400)` 时自动启用（替代早期 Track B 简单回退）：**L1 多级粗化**优先按 `substation_group_id`、其次按 `voltage_level_kv` 与贪心亲和力（优先吸纳同电压非联络线内部设备与度数为 `<= 2` 的电源/负荷/接地辐射支路）将千级大图划分为 `<= 40` 节点 / `<= min(12, sld_exact_grid_max_buses)` 母线的厂站超节点并合并孤立碎片；**L3 簇内精排**先自底向上在各厂站内部独立运行 Mode 1/2（通过 `external_deg` 与宏观 `external_peer_dir` 将跨站联络出线置于母线左右外翼并匹配站外目标方向、保留 Mode 2 主母线外侧引脚朝向 `clamp_unaligned_face = false`，同步预留母线长度与标签留白以测得真实厂站包围盒）；**L2 宏观展开（`PlaceSupernodesDigColaAndRows`）**对每个连通分量独立执行 **去二次弓形 PivotMDS（正交化 `{1, cx, cx^2}`）+ Dig-CoLa 约束应力主化**（存在 `>= 2` 个有效 `voltage_level_kv > 0` 等级时在每轮迭代内沿 Y 轴区间投影，单电压/无标注图自然退化为无约束 2D PivotMDS+Stress）与全分量共享 `X` 归一化，在各电压带内对自由垂向坐标去 `{1, cx, cx^2}` 趋势并融合跨带边界净牵引与邻域平滑提取带内纵向序 `eta`，通过**列桶均分分排 + 全局 3 轮双向带内 2-opt 交换**在 `[0.55, 2.05]` 均衡宽高比约束下最小化跨行/跨列超边代价优选列数 `C`，再执行 **2-Pass 离散列槽格点对齐 `col_center[0..C-1]`**（满员行 1:1 映射、缺口行带步长约束单调 DP、单站顶行居中，异构超大节点回退 `1D-VPSC`）锁定笔直纵列与零行内空洞，同时分别基于 1D 水平区间重叠深度 `max_cut` 与跨行垂直穿行重叠深度 `max_v_cut` 动态递增加宽横向行间走廊（含 `W/H >= 0.55` 护栏）与纵向列间走线通道（多孤岛经 2D 货架装箱），随后按网格对齐全局平移各厂站、L2 后复算跨站 `external_peer_dir` 微调单簇 Mode 2 极性与侧翼、沿真实跨区连线方向重投影母线滑动端口，并通过基于 `SpatialGridIndex` 的 $O(N)$ 全局零重叠守卫（仅在检测到残余碰撞时按需补一轮最小重叠轴 `RemoveOverlapsVpsc2D` 与引脚重投影）确保千级大图低耗时零重叠收敛；② **混合域协同（`ComputeHybridLayout`）**：识别母线环网后，开环单输出激励优先朝环网外侧（避开环网内腔）无碰撞贴靠；当上区发电机/断路器控制引脚被母线/主环阻挡直下通道时，自动沿物理总包围盒左右外围分配独立错位 `perim_x` 逃逸走廊绕行接入下方励磁/调速器/继电保护闭环控制区，确保 `RouteMethod::kElectrical` 与 `kLayered` 清晰分层。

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
| Track C Mode 3 省网 3,000 节点 / 300 母线 / 3,837 线 | 总耗时 / 直出与回退路由 / 重叠 | **60.69 ms** / **3,101 直出（80.8%）+ 736 跨区联络线标记回退移交 `LocalOrthogonalRouter` 避障** / **0 overlaps** / **0 non_finite** |
| Track C Mode 3 省网 5,000 节点 / 500 母线 / 6,397 线 | 总耗时 / 直出与回退路由 / 重叠 | **116.47 ms**（远低于 `< 400 ms` 门禁） / **5,181 直出（81.0%）+ 1,216 跨区联络线标记回退移交 `LocalOrthogonalRouter` 避障** / **0 overlaps** / **0 non_finite** |
| 画布 Preset `-11` 省网 3,000 节点 / 3,531 线（排版 + 全量回退布线） | 端到端耗时 / 宽高比 / 合法率 | **96.88 ms** / **`1.52:1`（`7042 × 4631`，`15 × 10` 离散列槽网格对齐 + 行内空洞率 `0.0118`）** / **`3,531 Valid (100.00%)` + `0 DisplayOnly`**（初态 `3,531 / 3,531` Valid） |
| `bench_canvas_smoke`（Sync/Async 10k 离线，2026-12-02） | 真实鼠标单块拖拽（Move + Paint）/ 拉框 Drag / 1,296 块松手 / 放大选区重绘 | **`3.17 + 5.46 = 8.62 ms`**（HiDPI **`8.52 ms`**） / **`2.03 ms`**（HiDPI **`1.71 ms`**） / **`1.20 ms`**（HiDPI **`0.57 ms`**） / **`12.52 ms`**（HiDPI **`8.28 ms`**） |

> [!NOTE]
> 早期参考基线详见 Git 标签 `v1-libavoid-baseline` 与上表。截至 2026-12-05，已完成五阶段工程内核建设与商业化桌面重构全四阶段、**10k/20k 交互与渲染热路径专项优化**、**分层自动排版引擎 V3（V3-A/B/C）**、**电气无向图与混合域自动排版 Phase E0–E2** 以及 **电力系统母线与单线图 SLD 全四阶段（Phase S0–S3：线状母线基建与动态插针/拉伸、Track C Modes 1–3 环网/3-2双母线/省网千级大图精排与励磁调速继保混合域联调）**。最新终验实测结果：Debug 与 Release `ctest` 均 **142/142 PASS**（含 136 项 `local.*`、`canvas.core`、`canvas.visual_golden`、`canvas.interaction`、`qt.ui_interactions`、`qt.ui_interactions_hidpi` 与 `repo.redlines`），且 `-std=c++17 -O2 -Wall -Wextra` 编译与全量单测零告警通过。
