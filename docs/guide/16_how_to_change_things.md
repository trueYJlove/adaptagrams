# 第 16 章：常见改动实战手册（Change Cookbook）

## 本章你将弄懂什么

前面 15 章带你自底向上看完了整个系统的原理与代码组织。这一章我们切换成 **“拿来就能用”的实战菜谱模式**：当你接到一个真实需求时，不用满仓库翻找“到底要改哪几个文件、跑哪些测试、同步哪些文档”。

本章为你准备了 6 个最高频的工程改造配方：

1. **新增一个内建语义块 / 物理元件**
2. **调优正交布线代价与分轨惩罚参数**
3. **新增一个键盘快捷键或交互工具（`IInteractionTool`）**
4. **新增一个渲染通道（`IRenderPass`）或视觉覆盖层**
5. **新增一个 Theme / Interaction 外置 JSON 热配置项**
6. **新增一个内置演示/测试预设场景（Preset）**

每个配方都会严格标明：**精确改动文件与符号 → 必跑测试清单 → 必须同步的文档（遵循 `AGENTS.md`）**。

---

## 16.0 动手前必记的 4 条工程红线（来自 `AGENTS.md`）

无论执行下面哪个配方，提交前都必须守住这四条底线：

```mermaid
flowchart LR
    A["1. 遵守 L0-L3 单向 DAG - L0 零 Qt / L1 零 QtGui - L2 零 QtWidgets"] --> B["2. 严守 Qt 5.12.11 与品牌中性 - 禁用新 API 与竞品词"]
    B --> C["3. 全量测试 100% PASS - Debug + Release + redlines"]
    C --> D["4. 文档与源码 1:1 同步 - ARCHITECTURE.md + specs/ + adr/"]
```

- **绝对不要破坏分层**：不要在 `canvas_core` 里 `#include <QPainter>`，也不要在 `canvas_render`/`canvas_interaction` 里 `#include <QWidget>`。
- **核心算法改动必跑基准**：改了 `src/` 路由或排版逻辑，务必在 Release 下跑 `bench_large_scale` 确认无耗时/合法率回退。
- **文档同步**：凡修改 `include/localroute/` 公开 API、`localroute::Config`、核心算法或画布核心交互/渲染，必须在验收通过后同步更新 `docs/ARCHITECTURE.md` 与对应 `docs/specs/<feature>_spec.md`（重大决策同步记入 `docs/adr/`）。

---

## 16.1 配方 A：新增一个内建语义块 / 物理元件

假设你要在元件库中新增一个电气物理元件（例如“双向晶闸管”或新的控制模块），并让它在元件库、Quick Insert、属性面板、画布矢量渲染、以及自动排版中全部正常工作。

### 精确改动清单

1. **注册元信息（L1 单一真相源）**
   - 文件：`modules/canvas_core/src/block_registry.cc`
   - 符号：`BlockRegistry::RegisterBuiltinBlocks()`
   - 做法：调用 `RegisterDescriptor(BlockDescriptor{...})` 填入唯一的 `type_id`（例如 `"builtin.electrical.triac"`）、`display_name`、`default_block_name`、`category`（如 `"Electrical"` 或 `"Electrical / Power Grid"`）、`library_path`、`shape`、`kind`（如 `BlockKind::kPhysicalComponent`）、默认宽高、`default_left_pins` / `default_right_pins` / `default_top_pins` / `default_bottom_pins`、`primary_domain`、`default_physical_signal_pin_ids`（若是混合端口块）以及 `key_parameter_name` / `supports_inline_value` 等能力标记。
   - **好处**：`LibraryWidget`、`QuickInsertPopup` 和拖拽建块均由 `BlockRegistry::Default()` 驱动，注册完这一处，元件库分类树和搜索框就会自动出现它！
2. **绘制矢量图元与 2x 图标（L2 渲染层）**
   - 若为控制/信号源块：编辑 `modules/canvas_render/src/block_symbol_painter.cc` 中的 `DrawBlockVectorSymbol()`。
   - 若为电气/电力物理元件：编辑 `modules/canvas_render/src/physical_symbol_painter.cc` 中的 `DrawPhysicalComponentSymbol()`（注意严格在局部坐标系下绘制，让外层的 $R_{\text{cw}}^{qt} \circ F_h$ 旋转翻转矩阵自动生效，并保持内部文字正向可读；细线使用 `MakeCosmeticPen()`，物理引线使用 `ComputePhysicalWireScreenWidthPx()` 与外部物理线等粗对齐）。
   - `RenderBlockDescriptorIconImage()` 会自动复用你的绘制逻辑为元件库与 Quick Insert 生成 2x HiDPI 预览图标。
3. **（仅电气/电力元件）接入自动排版角色推理（L3 桥接层）**
   - 文件：`modules/canvas_widgets/canvas_auto_arrange.cc`
   - 符号：`InferElectricalRole()`（以及如需三相相位推导，检查 `InferPhaseIndex()`）
   - 做法：如果你的新元件在自动排版中需要扮演特定角色（如 `ElectricalRole::kSource`、`kLoad`、`kBreakerSwitch`、`kIsolationBarrier`、`kBusbar` 等），在 `InferElectricalRole()` 的精确词元匹配表中加入对应 `type_id` 或名称映射。
4. **（如新增了枚举值）同步序列化**
   - 若新增了 `BlockKind`、`BlockShape` 或 `PhysicalDomain` 枚举值，需同步更新 `modules/canvas_core/include/canvas/core/canvas_model.h` 与 `modules/canvas_core/src/model_serializer.cc` 的编解码映射。

### 必跑测试与文档同步

- **测试**：
  - `ctest -R "canvas.core|canvas.visual_golden|qt.ui_interactions|repo.redlines" --output-on-failure`
  - 建议在 `tests/core/canvas_core_test.cc` 验证 `BlockRegistry::Default().FindByTypeId(...)` 与端口元数据；在 `tests/visual/visual_golden_test.cc` 验证新元件的矢量渲染与 2x 图标像素非空。
- **文档同步**：更新 `docs/ARCHITECTURE.md` 中的内建块总数与列表，以及 `docs/specs/canvas_ui_spec.md`（若涉及电力/电气角色，同步 `docs/specs/electrical_hybrid_layout_spec.md` 或 `docs/specs/busbar_sld_architecture_spec.md`）。

---

## 16.2 配方 B：调优正交布线代价与分轨惩罚参数

假设你觉得某些拓扑里折线拐弯偏多、窄缝分轨太挤，或者想引入一个新的布线代价权重。

### 精确改动清单

1. **确认现有 `localroute::Config` 是否已提供参数**
   - 文件：`include/localroute/local_route_solver.h`
   - 结构体：`localroute::Config`（已有 `buffer`、`pin_stub`、`min_dst_stub`、`tight_clearance`、`min_track_gap`、`penalty`、`nudge_distance`、`max_nudge_distance`、`wire_overlap_penalty`、`retries`、`budget` 等）。
   - **如果要新增字段**：必须在 `Config` 中提供向后兼容的默认值，并在 `LocalOrthogonalRouter` 构造函数与对应 setter 中补充参数合法性钳制（参考 `set_stub_lengths()`、`set_enable_channel_nudging()`）。
2. **修改求解器或分轨器内部代价逻辑**
   - A* 拐弯/拥挤/贴边代价：`src/lazy_hanan_a_star_solver.cc`（注意：**任何新增代价项必须非负**，否则会破坏 `MinRemainingBends` 启发式的可采纳性，导致 A* 步数暴涨或次优！）。
   - 窄缝收缩与快路径门控：`src/local_orthogonal_router.cc`（`SolveOne()`）与 `src/geometry_utils.h`（`PinchedBuffer()`、`ComputeFacingTerminalTuning()`）。
   - 通道分轨间距与不可分簇绕行：`src/channel_nudger.cc`（`NudgeAxis()`、`PickNearestFreeTrack()`）与 `src/local_orthogonal_router.cc`（`ApplyChannelNudging()`）。
3. **如希望画布工作台透传该参数**
   - 文件：`modules/canvas_widgets/canvas_render_helpers.h`（`canvas_widget_detail::BuildRouterConfig()`）与 `modules/canvas_widgets/canvas_config_and_modes.cc`（`ApplyInteractionConfig()`）。

### 必跑测试与文档同步

- **测试**：
  - `ctest -R "local\\.|repo.redlines" --output-on-failure`（先跑全部 132 项 L0 单测，重点关注 `PinStubLeadInAndGracefulFallback`、`MinDstStubArrowClearance`、`TightCorridorNudgeAndDetour`、`ChannelNudging*` 与 `WireCongestionSoftPenalty`）。
  - **必跑性能回归**：Release 下运行 `./bench_large_scale local4 10000` 与 `./bench_large_scale provincial_grid`，确认 `D_cold` 合法率不低于基线（~99.53%）、`A` 场景 P99 `< 5.0 ms`、`unexpected_frames == 0`。
- **文档同步**：若修改或新增 `localroute::Config` 字段默认值或语义，同步更新 `docs/ARCHITECTURE.md` 第 4.2 节配置表与第 3 章算法说明。

---

## 16.3 配方 C：新增一个键盘快捷键或交互工具

本仓库的交互系统分为两层：L2 无头状态机（`modules/canvas_interaction`）和 L3 Qt 宿主（`modules/canvas_widgets`）。

### 情景 1：新增一个键盘快捷键

1. **在 `ShortcutRegistry` 中注册默认绑定（L2）**
   - 文件：`modules/canvas_interaction/src/shortcut_registry.cc`
   - 符号：`ShortcutRegistry::RegisterDefaults()`
   - 做法：调用 `Register(ShortcutBinding{"your_action_id", Qt::Key_X, kModCtrl, /*block_during_inline_edit=*/true})`。
   - **关键点**：`block_during_inline_edit` 默认必须为 `true`（仅 `Escape` 等少数键为 `false`），确保用户在行内编辑模块名或参数表达式时，单字母热键不会被误吞。
2. **在 L2 控制器或 L3 键盘入口分发该 `action_id`**
   - L2 无头路由：`modules/canvas_interaction/src/interaction_controller.cc`（处理 `ShortcutRegistry::Resolve()` 返回的 `action_id`）。
   - L3 工作台路由：`modules/canvas_widgets/canvas_keyboard.cc`（`CanvasWidget::keyPressEvent()`）。同时检查 `modules/canvas_widgets/main_window_menus.cc` 是否需要在顶部菜单或 `ShortcutsHelpDialog`（`modules/canvas_widgets/canvas_overlay_dialogs.cc`）中同步展示该快捷键。

### 情景 2：新增一个交互工具（`IInteractionTool`）

1. **实现 `IInteractionTool` 接口（L2）**
   - 参考 `modules/canvas_interaction/include/canvas/interaction/interaction_tool.h`。
   - 将选择/导航类工具放在 `modules/canvas_interaction/src/selection_nav_tools.cc`，编辑类工具放在 `modules/canvas_interaction/src/editing_tools.cc`。
   - 工具内部仅通过 `IInteractionHost` 与轻量 `PointerEvent`/`KeyEvent` 交互，严禁依赖 `QWidget`。
2. **注册进默认工具集**
   - 文件：`modules/canvas_interaction/src/editing_tools.cc` 或 `selection_nav_tools.cc` 中的 `RegisterDefaultInteractionTools()`（声明于 `modules/canvas_interaction/include/canvas/interaction/builtin_tools.h`）。
3. **如需要新光标或工具栏入口（L3）**
   - 光标：`modules/canvas_widgets/canvas_cursors.h` / `modules/canvas_widgets/canvas_cursors.cc`
   - 图标（如需要新 SVG）：放入 `modules/canvas_widgets/resources/` 并登记到 `workbench_icons.qrc` 与 `modules/canvas_widgets/ui_icons.h` / `modules/canvas_widgets/ui_icons.cc`。

### 必跑测试与文档同步

- **测试**：
  - `ctest -R "canvas.interaction|qt.ui_interactions|repo.redlines" --output-on-failure`
  - 注意：`tests/interaction/canvas_interaction_test.cc` 显式断言了 `driver.controller().ToolCount() == 12`，新增内建工具后请同步更新该计数并补充新工具的端到端测试（含 `Esc` 回滚与 `Inline Editing Guard` 验证）。
- **文档同步**：同步更新 `docs/specs/canvas_ui_spec.md` 的快捷键真值表与交互状态机，以及 `docs/ARCHITECTURE.md` 中的工具数量说明。

---

## 16.4 配方 D：新增一个渲染通道（`IRenderPass`）或视觉覆盖层

本仓库采用 6 层渲染管线（Layer 0 背景网格 → Layer 1 Area → Layer 2 信号与交叉 → Layer 3 模块与注释 → Layer 4 交互预览 → Layer 5 屏幕浮层与 HUD）。

### 精确改动清单

1. **实现通道类（L2 无 QWidget 管线）**
   - 接口定义：`modules/canvas_render/include/canvas/render/render_pass.h`（`IRenderPass`、`RenderSceneSnapshot`）。
   - 如果需要传递新的开关或只读状态，给 `RenderSceneSnapshot` 追加带默认值的字段。
   - 在 `modules/canvas_render/include/canvas/render/render_passes.h` 声明新 Pass（或复用 `CallbackRenderPass`），并在 `modules/canvas_render/src/overlay_passes.cc`（或新建对应 `.cc` 文件并登记到 `modules/canvas_render/CMakeLists.txt`）实现 `Name()`、`LayerIndex()` 与 `Render()`。
   - 在 `modules/canvas_render/src/render_pipeline.cc` 的 `RenderPipeline::AddDefaultPasses()` 中按正确 `LayerIndex()` 注册（`RenderPipeline` 会按图层顺序执行）。
2. **接入实时工作台宿主（L3）**
   - 文件：`modules/canvas_widgets/canvas_render_pipeline_host.cc`
   - 符号：`CanvasWidget::InitRenderPipeline()` 与 `CanvasWidget::paintEvent()`
   - 做法：在 `InitRenderPipeline()` 中将该 Pass（或对应 `CallbackRenderPass`）接入实时管线，并在 `paintEvent()` 组装 `RenderSceneSnapshot` 时填充新状态字段。
   - **性能铁律**：如果是世界空间覆盖层，务必先用 `scene.camera.WorldViewportRect()` 做视口裁剪；如果是 1px 细线，使用 `QPen::setCosmetic(true)`；低缩放（`zoom < 0.35`）下考虑做 LOD 剔除，避免拖垮 10k 帧率；严禁使用 `QGraphicsDropShadowEffect` 或 `QOpenGLWidget`（会被 `check_repo_redlines.py` 拦截）。

### 必跑测试与文档同步

- **测试**：
  - `ctest -R "canvas.visual_golden|qt.ui_interactions|qt.ui_interactions_hidpi|repo.redlines" --output-on-failure`
  - 在 `tests/visual/visual_golden_test.cc` 中新增离屏像素断言，验证开关开启/关闭时目标像素的精确变化以及 HiDPI（`dpr = 2.0`）表现。
- **文档同步**：更新 `docs/ARCHITECTURE.md` 中的 6 层渲染说明与 `docs/specs/canvas_ui_spec.md`。

---

## 16.5 配方 E：新增一个 Theme / Interaction 外置 JSON 热配置项

本仓库支持修改 `config/CanvasThemeConfig.json` 或 `config/InteractionConfig.json` 后 **100 ms 防抖热重载**，无需重启程序。

### 精确改动清单

1. **在 L1 结构体中定义字段与出厂默认值**
   - 主题视觉类：`modules/canvas_core/include/canvas/core/theme_config.h`（`ThemeConfig` / `ThemeTokens`）。
   - 交互行为类：`modules/canvas_core/include/canvas/core/interaction_config.h`（`InteractionConfig`）。
2. **接入 JSON 解析、校验与写回（L1）**
   - 文件：`modules/canvas_core/src/config_service.cc`
   - 做法：
     - 读取端：在 `LoadThemeFile()` 或 `LoadInteractionFile()` 中使用已有的安全辅助函数 `ReadColor()` / `ReadDouble()` / `ReadInt()` / `ReadBool()` 解析新键，并做好范围钳制（防止人工改坏 JSON 导致 `NaN` 或负间距）。
     - 写入端：在 `SaveThemeFile()` 或 `SaveInteractionFile()` 中同步写出该键，保持 JSON 往返一致。
3. **补充出厂默认 JSON 文件**
   - 文件：`config/CanvasThemeConfig.json` 或 `config/InteractionConfig.json`
   - 做法：将新键与默认值同步写入出厂配置文件（注意 JSON 语法严格合法，无尾逗号）。
4. **绑定到画布热更新槽（L3）**
   - 文件：`modules/canvas_widgets/canvas_config_and_modes.cc`
   - 符号：`CanvasWidget::ApplyThemeConfig()` 或 `CanvasWidget::ApplyInteractionConfig()`
   - 做法：消费新字段，并在必要时调用 `InvalidateOffscreenCaches()` 与 `update()` 触发即时重绘（如果涉及路由器参数，同步调用 `sync_router_` / `async_router_` 的运行时 setter）。

### 必跑测试与文档同步

- **测试**：
  - `ctest -R "canvas.core|qt.ui_interactions|repo.redlines" --output-on-failure`
  - 在 `tests/core/canvas_core_test.cc` 的 JSON 往返与非法值回退测试中补充新字段用例（验证合法值往返一致、非法类型/越界值安全回退默认值）。
- **文档同步**：同步更新 `docs/ARCHITECTURE.md` 与 `docs/specs/canvas_ui_spec.md` 中的外置校准参数映射表。

---

## 16.6 配方 F：新增一个内置演示/测试预设场景（Preset）

目前工作台下拉框已内置从 `-1` 到 `-12`（如 Modeling Showcase、Boost Converter、IEEE 9-Bus、32-Bay Substation、3000 节点省网、真实 426 站省网）等多种典型场景。假设你要新增预设 `-13`。

### 精确改动清单

1. **实现预设构建方法（L3）**
   - 控制类预设：放在 `modules/canvas_widgets/canvas_presets.cc`。
   - 电气/电力类预设：放在 `modules/canvas_widgets/canvas_presets_electrical.cc`（若包含海量静态拓扑数据表，仿照 `canvas_preset_real_grid.cc` + `canvas_preset_real_grid_data.h` / `canvas_preset_real_grid_data.cc` 独立拆分数据文件，避免单文件超长）。
   - 在 `modules/canvas_widgets/canvas_widget.h` 声明 `void LoadPresetYourScene();`。
   - 实现标准骨架：
     1. 调用 `ResetCanvasStateForLoad()` 清空旧模型、旧撤销栈与旧缓存；
     2. 构建 `localroute::LocalOrthogonalRouter initial(BuildRouterConfig(...))`；
     3. 注册模块与连线，并在 `canvas_model_` 中写入对应 `type_id`、`kind`、`shape`、`primary_domain`、电压等级等语义字段；
     4. 调用 `InstallInitialRouter(std::move(initial))`（会自动完成 `5×5` 尺寸钳制、等势网同步与初始布线）；
     5. 调用 `ResetLocalView()` 或 `FitAll()`。
2. **接入主窗体下拉菜单与命令行 `--scale` 参数**
   - 文件：`modules/canvas_widgets/main_window.cc`
   - 做法：在 `scale_combo_` 中增加新条目（例如 `userData = -13`），并在加载分发逻辑中将 `-13` 路由到 `canvas_->LoadPresetYourScene()`。这样既能从顶部工具栏切换，也能直接通过 `./canvas_app --scale -13` 启动直达。

### 必跑测试与文档同步

- **测试**：
  - `ctest -R "qt.ui_interactions|repo.redlines" --output-on-failure`
  - 在 `tests/ui/ui_test_layout_and_power.cc`（或 `ui_test_batches12.cc`）中补充对该预设的加载与 `ArrangeSystemAutomatically()` 回归校验（验证零崩溃、模块数/连线数正确、排版后零重叠）。
- **文档同步**：在 `docs/ARCHITECTURE.md` 的内置预设清单中补充新预设名称与编号。

---

## 本章小结

无论需求怎么变，在这个仓库里做改动都可以遵循一套高度确定性的路径：

1. **先定层级**：纯算法去 `src/`（L0），语义/配置/模型去 `canvas_core`（L1），绘制与无头工具去 `canvas_render`/`canvas_interaction`（L2），Qt 壳层与预设去 `canvas_widgets`（L3）。
2. **单一真相源优先**：加元件改 `BlockRegistry`，加配置改 `ConfigService`，加快捷键改 `ShortcutRegistry`，避免在多处复制粘贴硬编码。
3. **测试与文档闭环**：按影响面跑对应层级 CTest + 全量 `repo.redlines`（算法改动补跑 `bench_large_scale`），最后同步更新 `docs/ARCHITECTURE.md` 与 `docs/specs/`。

---

## 动手验证

选一个小实验练手（不提交，验证完用 `git checkout -- .` 还原即可）：

1. 打开 `config/InteractionConfig.json`，临时修改一个交互参数（例如 `block_name_hover_delay_ms`），运行 `ctest -R canvas.core --output-on-failure` 确认配置解析测试通过。
2. 尝试在 `modules/canvas_core/include/canvas/core/canvas_model.h` 中临时写一行 `#include <QWidget>`，然后运行 `python3 scripts/check_repo_redlines.py`，亲眼看看 L1 DAG 静态红线门禁如何立刻报错拦截，随后撤回修改并再次运行确认恢复 `REPO_REDLINES_PASS`。

---

## 自测问题

<details>
<summary>1. 如果你在 <code>src/lazy_hanan_a_star_solver.cc</code> 里给某种特殊路段加了一个“负数奖励”（减代价），可能会引发什么严重后果？</summary>

`LazyHananAStarSolver` 使用的是带方向状态与 `MinRemainingBends` 的可采纳启发式（$h = \text{manhattan} + \text{min\_bends} \times \text{penalty}$）。引入负代价会破坏启发式的可采纳性与一致性，轻则导致 A* 反复重开节点、搜索步数暴涨触及上限并退化为 `Status::kDisplayOnly`，重则引发性能雪崩。正确的做法永远是对“不希望走的路段”施加**非负软惩罚**（如贴边偏置 `1e-4`、线拥挤惩罚 `wire_overlap_penalty`）。

</details>

<details>
<summary>2. 新增一个内建电气元件后，为什么不需要手动去修改 <code>LibraryWidget</code> 和 <code>QuickInsertPopup</code> 的代码，它就能自动出现在分类树和搜索框里？</summary>

因为 `BlockRegistry::Default()`（`modules/canvas_core/src/block_registry.cc`）是全仓唯一的块目录真相源，`LibraryWidget` 与 `QuickInsertPopup` 均动态遍历 `BlockRegistry::Default()` 的描述符列表并调用 `RenderBlockDescriptorIconImage()` 生成 2x 矢量图标。

</details>

<details>
<summary>3. 为什么在 <code>ShortcutRegistry</code> 注册单字母快捷键时，<code>block_during_inline_edit</code> 必须保持为 <code>true</code>？</summary>

为了遵守 `Inline Editing Guard` 隔离契约：当用户正在行内编辑框输入模块名（如包含字母 `M`、`R`、`F`）或参数表达式时，所有受守卫保护的画布热键会被自动屏蔽，防止打字时意外触发切换选择模式（`M`）、恢复 100% 缩放（`R`）或适应全图（`F`）。

</details>
