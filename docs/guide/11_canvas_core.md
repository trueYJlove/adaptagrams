# 第 11 章：L1 无头领域内核（`modules/canvas_core/`）

## 本章你将弄懂什么

在 `local_orthogonal_router` 的 L0–L5 严格单向依赖 DAG 中，L0（`local_router`）负责纯数学的正交布线与自动排版，而 **L1（`modules/canvas_core/`）** 则是整个商业级框图工作台的**“无头业务大脑”**。它只依赖 L0 与 `Qt5::Core`，严禁引入任何 `QtGui` 或 `QtWidgets` 头文件（由 `scripts/check_repo_redlines.py` 的 `CORE_FORBIDDEN_INC` 静态门禁强锁）。

读完本章，你将彻底掌握：
1. **领域模型与物理等势网**：`CanvasModel`、`BlockKind`、`PhysicalDomain` 如何承载控制流与多物理域语义，以及 `BuildConnectionNetIds()` 如何用并查集区分有向控制网与无向物理等势网。
2. **多页层级与统一元件目录**：`CanvasDocument` 如何管理多页隔离会话与导航历史，`BlockRegistry` 如何统一注册 47 类内建语义块与 8 类块面直显数值块。
3. **几何基元与端口随转**：`canvas_geometry_core.h` 中的引脚 ID 基址与溢出编码规则，以及 `TransformBlockPins()` 在 `kDefault` 与 `kPhysical` 两种旋转策略下的本质差异。
4. **核心引擎集群**：`CommandStack`/`ScopedTransaction` 事务栈、`SelectionModel` 混合选区与参考对象、`SnapEngine` 四级滞后吸附、`SpatialSceneIndex` 安全封装、`DefaultSymbolEvaluator` 表达式求值、`ModelSerializer` 版本迁移与 Windows 原子存盘、`ConfigService` 目录级防抖热重载。

---

## 一、直觉先行：为什么把画布拆出一个“不画画的 Core”？

初学者做 Qt 图形编辑器时，最容易把业务状态（块名、物理域、选区、撤销栈、JSON 读写）全部塞进一个庞大的 `QWidget` 子类里。结果很快就会遇到三个工程灾难：
- **无法无头单测**：测一次“删除块并撤销”或“四级吸附容差”必须启动 `QApplication` 和图形环境，CI 既慢又脆；
- **渲染与逻辑互锁**：离屏黄金测试（`test_visual_golden`）和交互状态机测试（`test_canvas_interaction`）无法独立复用模型和选区；
- **配置与序列化散落**：像素容差、颜色常量写死在 `.cc` 各处，改一个默认色值要翻十几个文件。

因此，`modules/canvas_core/` 把“**画布上有什么、能怎么改、怎么存、怎么吸**”彻底抽离到 L1：

```mermaid
graph TD
  L0["L0: local_router (纯 C++17 几何与布线)"] --> L1["L1: canvas_core (C++17 + Qt5::Core)"]
  L1 --> L2["L2: canvas_render (纯 Qt5::Gui 六层渲染)"]
  L1 --> L2I["L2: canvas_interaction (无 QWidget 工具状态机)"]
  L2 --> L3["L3: canvas_widgets (Qt5::Widgets 工作台视图)"]
  L2I --> L3
  L3 --> L4["L4: canvas_app (桌面可执行入口)"]
```

> **设计动机（ADR-0002）**：把 `canvas_core` 锁定在 `Qt5::Core`，使得 `test_canvas_core` 能在纯无头环境下亚秒级跑完所有序列化、吸附、求值与选区回归，同时也杜绝了底层数据模型反过来依赖 `QPainter` 或 `QWidget` 的架构腐化。

---

## 二、实战推演：一次“旋转物理模块 + 拖动吸附 + 原子存盘”在 L1 的完整流转

假设用户在画布上选中了一个直流电气元件（`PhysicalDomain::kElectrical`），执行了三步操作：
1. **顺时针旋转 90°**：上层调用 `TransformBlockPins(pins, true, false, PortRotationMode::kPhysical)`。因为是物理域守恒端口，不能像控制流块那样按引脚 ID 重新排序（否则正负极会互换！），函数只做刚性坐标变换 $(x, y) \mapsto (1 - y, x)$ 并同步旋转 `dirs` 掩码，保持物理端子的相对拓扑顺序不变。
2. **向右拖动模块并靠近邻块**：每帧调用 `SnapEngine::ComputeSnap()`。引擎先将像素容差换算到世界坐标（随 `zoom` 自适应），按 **`kPort > kCenter > kEdge > kGrid`** 优先级打分；一旦某轴锁定（`SnapState::x_lock`），就附带 `snap_hysteresis_px` 迟滞窗口，避免鼠标在临界像素附近抖动跳变。
3. **保存工程文件**：`ModelSerializer::SaveToFile()` 将 `SerializedProject` 序列化为带 `schema_version = 1` 的 JSON，并采用 `QSaveFile` 原子写入（在 Windows 上配合最多 5 次重试以对抗杀软或索引器短暂占锁），确保断电或冲突时不会写坏原有 `.json` 工程文件。

---

## 三、全量文件漫游（23 个文件逐一拆解）

为了避免清单式堆砌，我们按 **5 大职责子域** 将 `modules/canvas_core/` 的全部 23 个文件串联起来。

### 子域 A：领域模型、多页文档与元件目录（6 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_core/include/canvas/core/canvas_model.h` | 定义核心枚举 `BlockShape`、`BlockKind`、`PortLabelMode`、`NamePlacement`、`SignalType`、`PhysicalDomain`、`BreakpointState`、`PortValueState`、`CanvasAnnotationKind`，核心状态结构体 `CanvasBlockState`、`CanvasSignalState`、`CanvasDanglingSignal`、`HealingPair`、`AnnotationConnector`、`CanvasAnnotation`、`Viewmark`、`TraceState`、`HierarchyPage`，以及容器类 `CanvasModel` 与自由函数 `IsInlineValueBlockKind()`、`IsSemanticShowNameShape()`、`ResolveEffectiveNamePlacement()`、`ShouldOffsetBelowLabelFromDownPin()`、`IsBusbarVisual()`、`IsDirectBusbarToBusbarConnection()`、`ResolveEffectiveSignalLabelOffset()`、`ShouldRenderContentPreview()`、`ExpandTeXSymbols()`、`BuildConnectionNetIds()`。 |
| `modules/canvas_core/src/canvas_model.cc` | 实现 `CanvasModel::EnsureBlock()`、`EnsureSignal()`、`FindBlock()`、`FindSignal()`、`RemoveBlock()`、`RemoveSignal()`、`UniqueCopyName()`、`BlockShouldShowName()`、`AddDanglingSignal()`、`RemoveDanglingSignal()`、`ClearHealingPrompts()`、`Clear()`，以及 `ShouldRenderContentPreview()` 的 7 条抑制规则、`ExpandTeXSymbols()`（23 组希腊字母/数学符号替换）、`PortValueStateDisplayText()`/`PortValueStateIsMuted()` 与 `BuildConnectionNetIds()`。 |
| `modules/canvas_core/include/canvas/core/canvas_document.h` | 定义多页隔离会话 `PageSession`（每页独立持有路由块/线/模型/选区/视口状态）与文档管理器 `CanvasDocument`（`ActivePage()`、`EnsureSubPage()`、`FindPage()`、`RemovePage()`、`NavigateToPage()`、`NavigateBack()`、`NavigateForward()`、`BreadcrumbTrail()`、`PruneMissingHistoryEntries()`）。 |
| `modules/canvas_core/src/canvas_document.cc` | 实现多页文档的会话创建、父子层级面包屑溯源（防止循环父引用）、前进/后退历史栈维护（新跳转截断 forward 历史）及删除页面后的历史清理。 |
| `modules/canvas_core/include/canvas/core/block_registry.h` | 定义元数据描述符 `BlockDescriptor`（含 `type_id`、分类路径、默认宽高、端口计数、混合物理/信号引脚表 `default_physical_signal_pin_ids`、`key_parameter_name`、`overflow_placeholder` 等）与单例目录 `BlockRegistry`（`Default()`、`RegisterBuiltinBlocks()`、`RegisterDescriptor()`、`FindByTypeId()`、`FindBestMatch()`、`Search()`、`All()`）。 |
| `modules/canvas_core/src/block_registry.cc` | 注册 47 类内建语义块（覆盖控制流、Sources 激励源、Electrical 电气图元与 Electrical / Power Grid 单线图元件），并实现大小写不敏感前缀/子串加权排序检索 `BlockRegistry::Search()`（借助内部 `ToLowerAscii()`、`ContainsAscii()`、`RankedMatch`）。 |

**关键机制深挖**：
1. **`BuildConnectionNetIds()` 的双轨网表键编码**（`modules/canvas_core/src/canvas_model.cc`）：
   - 对普通控制信号线（非 `SignalType::kPhysical`），网表键直接拼装为 `(uint64_t(c.src) << 32) | uint64_t(c.sp)`——同源引脚扇出的所有信号线自然共享同一个 `NetKey`，用于同源主干分轨与动态焊点检测。
   - 对物理连线（`SignalType::kPhysical`），连接是**无向等势**的（两个电阻、一个母线和一个电容接在同一点上，无论谁是 `src` 谁是 `dst` 都等电位）。算法按 `TermDomKey{block_id, pin_id, domain}` 构建并查集（Union-Find），合并同一物理域内共享端子的所有物理连线，并用最高位掩码 `0x8000000000000000ULL | phys_cids[root]` 生成等势网 ID，既避免与有向控制网键冲突，又保证跨物理域（如电气域与热力学域）绝不误合并。
2. **`CanvasModel::BlockShouldShowName()` 的五级优先级裁决**（`modules/canvas_core/src/canvas_model.cc`）：
   - 名称为空直接返回 `false`；
   - **`hovered == true` 拥有最高豁免权**，无视 `force_hide_name` 等一切隐藏开关，始终返回 `true`；
   - 其次 `force_hide_name` 强制隐藏；
   - 再次满足 `force_show_name || manually_renamed || !generated_name || IsSemanticShowNameShape(shape) || !hide_automatic_block_names_` 时显示；
   - 否则仅在 `selected == true` 时显示。
3. **`ShouldRenderContentPreview()` 的 7 条硬抑制规则**（`modules/canvas_core/src/canvas_model.cc`）：
   - 关闭现代主题或块自身关闭预览、非 `kSubsystem`/`kModelReference`、存在不透明 Mask 或自定义 Mask 图、受保护/不可读写/未加载模型、嵌套深度超过 `theme.content_preview_max_depth`（默认 2）、世界尺寸小于 `60 × 40`、或屏幕投影尺寸小于 `36 × 36` 时，一律跳过子系统内部预览渲染，保护性能与可读性。

### 子域 B：几何基元与空间索引（3 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_core/include/canvas/core/canvas_geometry_core.h` | 纯头文件（header-only）几何库：像素半格对齐 `CrispCoord()`；引脚定位 `PinPos()`、`PinPosInRect()`；方向分类 `ClassifyPinSide()`、`PinOutwardNormal()`、`IsInputPinSide()`；引脚 ID 基址常量 `kLeftPinIdBase = 100`、`kRightPinIdBase = 200`、`kTopPinIdBase = 300`、`kBottomPinIdBase = 400`、`kStandardPinIdCapacity = 100`、`kOverflowPinIdBase = 10000`、`kOverflowPinSideStride = 1000` 及生成器 `BuildPinsForCounts()`；折线工具 `PointsBounds()`、`PointToSegmentDistSq()`、`ProjectPointToSegment()`、`SegmentIntersectsRect()`、`SimplifyPolyline()`、`ComputeCommonPrefixLength()`、`SplitPolylineAtArcLength()`；端口随转 `PortRotationMode` 与 `TransformBlockPins()`；信号维度锚点 `SignalDimensionAnchor`、`ComputeSignalDimensionAnchors()`、`ComputeSignalDimensionLabelPoints()`。 |
| `modules/canvas_core/include/canvas/core/spatial_scene_index.h` | 声明 `SpatialSceneIndex`，封装 L0 的 `localroute::SpatialGrid<localroute::Id>`，提供 `Clear()`、`Reserve()`、`Upsert()`、`Remove()`、`Contains()`、`Query()`。 |
| `modules/canvas_core/src/spatial_scene_index.cc` | 实现 `SpatialSceneIndex`：每次 `Upsert()` 先检查 `active_ids_` 集合，若 ID 已存在则先 `grid_.Remove(id)` 再 `grid_.Insert(id, NormalizeRect(bounds), true)`，彻底杜绝重复插入和旧格残影。 |

**为什么 `BuildPinsForCounts()` 要设计两套引脚 ID 编码？**
常规块每条边引脚数远小于 100，按边分配 `100..199`（左）、`200..299`（右）、`300..399`（上）、`400..499`（下），光看 `pin.id` 就能直观判断端口初始方位；但大型电网母线或高扇出 Bus 块单边可能超过 100 个引脚，若继续线性递增会撞进下一条边的号段！因此 `i >= kStandardPinIdCapacity (100)` 时自动切入溢出段 `kOverflowPinIdBase (10000) + side_idx * kOverflowPinSideStride (1000) + i`，保证永不碰撞。

### 子域 C：命令事务、混合选区与对齐吸附（6 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_core/include/canvas/core/command_engine.h` | 定义纯 C++17 命令抽象 `ICanvasCommand`（`Undo()`、`Redo()`、`Label()`、`MergeId()`、`TryMergeWith()`）、便捷闭包命令 `LambdaCommand`、栈管理器 `CommandStack`（默认上限 101 步，支持 `BeginMacro()`/`EndMacro()`/`CancelMacro()` 与 `MarkClean()`/`IsClean()`）以及 RAII 事务守卫 `ScopedTransaction`（`Commit()`、`Rollback()`）。 |
| `modules/canvas_core/src/command_engine.cc` | 实现内部复合命令 `MacroCommand`、`CommandStack` 推栈合并（连续相同 `MergeId()` 如键盘微调自动合并为单步 Undo）、超上限淘汰 `EnforceUndoLimit()` 及 `ScopedTransaction` 生命周期。 |
| `modules/canvas_core/include/canvas/core/selection_model.h` | 定义多选参考基准类型 `ReferenceSelectionKind`（`kNone`/`kBlock`/`kConn`）与混合选区类 `SelectionModel`（统一管理块、信号线、悬空线、Area、注释五类集合，维护参考基准对象与键盘焦点块 `SetFocusedBlock()`，并提供 `SetMixedSelection()` 与 `PruneRemovedIds()`）。 |
| `modules/canvas_core/src/selection_model.cc` | 实现单选/切换/批量设置/混合设置五类选区逻辑、参考对象失效自动递补 `EnsureValidReference()`，以及变更回调通知 `NotifyChanged()`。 |
| `modules/canvas_core/include/canvas/core/snap_engine.h` | 定义四级优先级 `SnapPriority`（`kNone < kGrid < kEdge < kCenter < kPort`）、参考线 `SnapGuideLine`、轴向滞后锁 `SnapAxisLock`、`SnapState`、`SnapResult` 与求解器 `SnapEngine::ComputeSnap()`。 |
| `modules/canvas_core/src/snap_engine.cc` | 实现缩放自适应容差换算、端口/中心/边缘/网格四级候选评估（`AxisCandidate`、`IsBetterAxisCandidate()`、`FindPin()`）及 X/Y 双轴独立滞后锁存与解锁逻辑。 |

```mermaid
flowchart LR
  Input["拖拽位移 (raw_dx, raw_dy) + zoom"] --> Scale["像素容差 / zoom 转世界容差"]
  Scale --> LockCheck{"轴向 SnapAxisLock 已锁定?"}
  LockCheck -- "偏移 <= acquire_tol + hysteresis" --> KeepLock["保持原吸附锁 (防抖)"]
  LockCheck -- "超出滞后阈值或未锁定" --> Eval["扫描候选集按优先级打分"]
  Eval --> Tier["kPort(4) > kCenter(3) > kEdge(2) > kGrid(1)"]
  Tier --> Out["输出修正位移 (dx, dy) + SnapGuideLine 列表"]
```

### 子域 D：外置热配置与主题常量（4 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_core/include/canvas/core/theme_config.h` | 定义出厂常量结构体 `ThemeTokens`（含 `kMinimumBlockSizePx = 5.0`）、采样率调色板 `SampleTimePalette`（`Classic()`、`ColorBlindAccessible()`、`ForPreset()`、`ResolveSampleTimeColor()`）、完整视觉配置 `ThemeConfig`，以及全局尺寸硬下限钳制函数 `ClampBlockDimensions()`。 |
| `modules/canvas_core/include/canvas/core/interaction_config.h` | 定义框选策略 `MarqueeSelectionPolicy`（`kIntersection`/`kContainment`）、交叉样式 `CrossStyle`（`kTunnel`/`kHop`/`kNone`）、小地图模式 `MinimapMode`（`kAuto`/`kAlways`/`kOff`）及完整交互配置 `InteractionConfig`（含 `DefaultAutoLayoutConfig()`）。 |
| `modules/canvas_core/include/canvas/core/config_service.h` | 声明继承自 `QObject` 的热配置服务 `ConfigService`（`CreateSettings()` 统一返回 `QSettings("localroute", "block_canvas")`、`ResolveDefaultConfigDir()`、`FormatColorHex()`、`ParseColorHex()`、`LoadFromDirectory()`、`LoadThemeFile()`/`SaveThemeFile()`、`LoadInteractionFile()`/`SaveInteractionFile()`、`EnableHotReload()`，以及 `ThemeConfigChanged()` / `InteractionConfigChanged()` 信号）。 |
| `modules/canvas_core/src/config_service.cc` | 实现 `CanvasThemeConfig.json` 与 `InteractionConfig.json` 的全字段读写与合法性归一化（如 `NormalizeZoomBounds()`），并用**目录级 + 文件级 `QFileSystemWatcher` 配合 100 ms 防抖定时器**（`OnWatchedDirectoryChanged()`、`OnWatchedFileChanged()`、`OnDebounceTimeout()`、`RefreshWatchedPaths()`）实现安全热重载。 |

**为什么 `ConfigService` 要同时监听目录和文件，还要加 100 ms 防抖？**
在 Windows 上，VS Code、Notepad++ 等编辑器保存文件通常采用“写临时文件 → 删除/重命名替换”的原子保存策略。如果只用 `QFileSystemWatcher` 监听单个文件路径，文件被替换的瞬间句柄失效，后续修改就会彻底丢监听！监听父目录后，每次目录变动触发 `OnDebounceTimeout()`，先调用 `RefreshWatchedPaths()` 重新挂载文件路径，再通过修改时间/内容比对（`ReloadThemeIfModified()` / `ReloadInteractionIfModified()`）安全重载，既防抖又防丢监听。

### 子域 E：版本化工程序列化与表达式求值（4 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_core/include/canvas/core/model_serializer.h` | 定义单页快照 `SerializedPage`、工程根结构 `SerializedProject`、版本迁移器 `SchemaMigrator::MigrateToLatest()` 与序列化入口 `ModelSerializer`（`ToJson()`/`FromJson()`、`SerializeToBytes()`/`DeserializeFromBytes()`、`SaveToFile()`/`LoadFromFile()`）。 |
| `modules/canvas_core/src/model_serializer.cc` | 实现完整多层级页面、块、端口、信号维度、手调折点、Area、富文本注释与 Viewmark 的 JSON 编解码；内置防御性读取工具 `ReadFiniteDouble()`、`ReadBoundedUnsigned()`、`ReadBoundedEnum()` 抵御畸形 JSON；加载时强制对所有块调用 `ClampBlockDimensions()` 守住 `5 × 5 px` 红线，并对缺页目标的 Viewmark 标灰；存盘使用 `QSaveFile` 原子提交并带重试机制。 |
| `modules/canvas_core/include/canvas/core/symbol_evaluator.h` | 定义求值结果 `EvalResult`、抽象接口 `ISymbolEvaluator::Evaluate()` 及默认实现 `DefaultSymbolEvaluator`（`SetVariable()`、`RemoveVariable()`、`ClearVariables()`、`TryGetVariable()`、`FormatNumber()`）。 |
| `modules/canvas_core/src/symbol_evaluator.cc` | 实现纯 C++17 递归下降算术解析器 `ExprParser`（`ParseExpr()` → `ParseTerm()` → `ParsePower()` → `ParseUnary()` → `ParsePrimary()`），内置 `DepthGuard` 防止恶意深嵌套表达式爆栈，支持常量 `pi`/`e` 与工作区变量表实时求值，支撑块面内联参数实时浮出 `"= <val>"` / `"! <err>"`。 |

---

## 四、常见踩坑与排错指南

1. **误以为 `ScopedTransaction` 析构时会自动回滚**
   - 陷阱：很多开发者习惯数据库事务的“不 Commit 就 Rollback”，但在 `modules/canvas_core/src/command_engine.cc` 中，`ScopedTransaction::~ScopedTransaction()` 在 `active_ == true` 时调用的是 **`Commit()`**（即 `stack_.EndMacro()`）！
   - 正确做法：如果中途出错或用户按 `Esc` 取消，必须**显式调用 `tx.Rollback()`**，否则半成品命令会被提交进撤销栈。
2. **在 `modules/canvas_core/` 中随手 `#include <QColor>` 或 `#include <QPointF>`**
   - 陷阱：`QColor` 属于 `Qt5::Gui`，一旦引入就会立刻触发 `scripts/check_repo_redlines.py` 的 L1 DAG 红线报错。
   - 正确做法：颜色在 L1 统一用 `std::uint32_t`（`0xAARRGGBB` 格式，配套 `ConfigService::FormatColorHex()`/`ParseColorHex()`），坐标统一用 `localroute::Point` / `localroute::Rect`。
3. **直接修改 `SpatialGrid` 而绕过 `SpatialSceneIndex::Upsert()`**
   - 陷阱：重复对同一个 ID 调用底层 `Insert()` 而不先 `Remove()`，会导致旧坐标格子里残留“幽灵 ID”，进而引发幽灵命中或框选漏选。始终通过 `SpatialSceneIndex::Upsert()` 和 `Remove()` 维护场景索引。
4. **物理块旋转误传 `PortRotationMode::kDefault`**
   - 陷阱：`PortRotationMode::kDefault` 会在旋转后按 `pin.id` 重新排列同边端口坐标，这对控制块（`In1` 在上、`In2` 在下）是加分项，但对电阻/电容/电源等物理块会破坏端子对应关系。务必对 `PhysicalDomain != kNone` 的块使用 `PortRotationMode::kPhysical`。

---

## 本章小结

`modules/canvas_core/` 以纯 C++17 + `Qt5::Core` 构筑了整个画布工作台的单一事实来源（Single Source of Truth）：用 `CanvasModel` + `CanvasDocument` + `BlockRegistry` 统一表达多层级控制与多物理域语义，用 `canvas_geometry_core.h` + `SpatialSceneIndex` + `SnapEngine` 沉淀所有无 GUI 几何计算，用 `CommandStack` + `SelectionModel` + `DefaultSymbolEvaluator` 承载编辑事务与求值，再用 `ConfigService` + `ModelSerializer` 打通热配置与高可靠持久化。正因为 L1 足够纯净，L2 渲染层与 L3 交互层才能彻底无头化测试并保持架构长期清爽。

---

## 动手验证

1. **运行 L1 无头单元测试**（验证序列化容错、4 级吸附、表达式求值、多页导航与混合选区）：
   ```bash
   ctest --test-dir out-Release -R canvas.core --output-on-failure
   ```
2. **运行仓库静态红线门禁**（验证 `modules/canvas_core/` 零 `QtGui`/`QtWidgets` 违规包含）：
   ```bash
   python3 scripts/check_repo_redlines.py
   ```
3. **体验外置配置热重载**：启动 `canvas_app` 后，直接编辑 `config/CanvasThemeConfig.json` 中的 `canvas_background` 或 `selection` 色值并保存，观察画布在 ~100 ms 防抖后无需重启即刻刷新。

---

## 自测问题

<details>
<summary>1. 为什么 <code>BuildConnectionNetIds()</code> 对控制信号线和物理连线采用两套完全不同的 NetKey 生成策略？</summary>

控制信号线是有向扇出（同源引脚 `(src, sp)` 分叉出的多条线属于同一信号网），因此直接用 `(uint64_t(src) << 32) | sp` 即可在 $O(1)$ 内归组；而物理连线（`SignalType::kPhysical`）是无向等势网络，同一物理域中任意共享端子的两条线无论起止方向都等电位，必须通过 Union-Find 合并，并用最高位 `0x8000000000000000ULL` 隔离命名空间，避免与有向控制网键冲突。
</details>

<details>
<summary>2. <code>CanvasModel::BlockShouldShowName()</code> 中，哪个条件拥有最高优先级的“显示豁免权”？</summary>

在名称非空的前提下，`hovered == true` 拥有最高优先级：即使块被显式设置了 `force_hide_name = true` 或全局开启了 `hide_automatic_block_names`，只要鼠标悬停（配合 UI 层 `block_name_hover_delay_ms` 延时）就会强制显示块名，保证用户在精简画布下总能快速辨认元件。
</details>

<details>
<summary>3. 在 <code>canvas_geometry_core.h</code> 中，如果一个单线图母线块左侧挂载了 120 个动态引脚，第 101 个引脚（索引 <code>i = 100</code>）的 ID 是多少？为什么不直接写成 <code>200</code>？</summary>

左侧标准基址 `kLeftPinIdBase = 100`，容量 `kStandardPinIdCapacity = 100`（覆盖 `100..199`）。如果直接写成 `200`，就会与右侧引脚基址 `kRightPinIdBase = 200` 冲突。因此 `BuildPinsForCounts()` 对 `i >= 100` 自动切入溢出段：`kOverflowPinIdBase (10000) + side_idx (0) * kOverflowPinSideStride (1000) + 100 = 10100`。
</details>

<details>
<summary>4. 为什么 <code>ConfigService</code> 的热重载不直接只 watch 两个 JSON 文件路径，而要额外监听所在目录？</summary>

Windows 上主流编辑器采用“写临时文件 → 原子替换原文件”的保存方式，单文件 `QFileSystemWatcher` 会在文件被替换后丢失监听。同时监听父目录并在 100 ms 防抖回调中执行 `RefreshWatchedPaths()`，可以在原子替换后自动重新挂载文件监听，保证热重载长期稳定有效。
</details>
