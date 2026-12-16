# 第 15 章：测试金字塔、零钩子隔离与万级性能基准

## 本章你将弄懂什么

本章介绍如何按生产目标的依赖边界选择测试，并用 CTest 查看当前构建实际注册的用例：

- **5 层测试金字塔与 CTest 用例**：为什么我们把测试拆成纯 C++17 引擎（L0）、无头领域内核（L1）、无 QWidget 的像素渲染（L2）、离屏工作台交互（L3）以及跨层工程门禁（`repo.*`）五层？
- **24 个测试与拓扑生成源码文件的职责**：从 `tests/test_assert.h` / `tests/test_constants.h` 到 `CanvasTestPeer` 的“零测试钩子泄漏”设计。
- **如何优雅地新增一个测试**：无论你改的是布线算法、排版器、渲染管线还是 UI 交互，都能立刻找到最合适的落脚点。
- **如何看懂 `bench_large_scale` 与 `tests/run_benchmark.py`**：逐项拆解 `D_cold`、`D_drag`、`A`、`B20`、`B50`、`C`、`async_full` 与 `provincial_grid` 指标，以及如何判断一次改动有没有触发性能回退。

---

## 15.1 为什么是 5 层测试金字塔？

很多 C++/Qt 桌面项目到后期会陷入一个死循环：所有测试都绑在 `QApplication` 和主窗口上，跑一次要半分钟，且只要改了一点 UI 布局就大面积误报。生产架构从 L0 路由引擎到 L4 桌面入口。**5 层测试金字塔**不是五个生产目标的一一映射：前四层分别验证 L0 至 L3，跨层工程门禁另算一层。L4 的应用启动仍须单独验证。

```mermaid
flowchart TB
    Gate["跨层工程门禁: repo.* - 源码红线 / 目标图 / 工具回归 / Ninja 编译依赖"]
    L3["L3 工作台离屏回归: test_canvas_ui (普通 + HiDPI) & bench_canvas_smoke - 依赖 canvas_widgets + CanvasTestPeer"]
    L2V["L2 无头像素黄金测试: test_visual_golden - 依赖 canvas_render (QImage 像素级校验, 零 QWidget)"]
    L1["L1 无头领域内核: test_canvas_core - 依赖 canvas_core (纯 Qt5::Core, 零 GUI)"]
    L0["L0 纯 C++17 引擎: test_unit (分域单测) & bench_large_scale - 仅依赖 local_router (零 Qt, 毫秒级运行)"]

    Gate --> L3
    L3 --> L2V
    L2V --> L1
    L1 --> L0
```

> 注：在根目录 `CMakeLists.txt` 中，`ctest` 完整配置包括 `local.*` + `canvas.config.*` + `canvas.core` + `canvas.visual_golden` + `qt.ui_interactions` + `qt.ui_interactions_hidpi` + `qt.ui_annotation_links` + `qt.ui_quick_insert` + `qt.ui_subsystem_port_move` + `qt.ui_project_sessions` + `qt.ui_group_*` + `qt.ui_marquee_1x` + `qt.ui_marquee_2x` + `qt.ui_icons_1x` + `qt.ui_icons_2x` + `repo.redlines` + `repo.engineering` + `repo.core_registration`，另有单配置 Ninja 的 `repo.compiled_layers`。以 `ctest --test-dir <build> -N` 为准。所有依赖 Qt 图形平台的 L2/L3 测试均在 `CMakeLists.txt` 中自动注入了环境变量 `QT_QPA_PLATFORM=offscreen`，无需真实显示器即可在 CI 或无头终端下稳定运行。

---

## 15.2 本章涵盖的 25 个 C/C++ 文件全景

为了方便你随时对照定位，下表汇总了本章涉及的 C/C++ 文件（配套基准脚本见 15.5 节）：

| 层级 | 文件路径 | 核心职责与关键符号 |
| :--- | :--- | :--- |
| 共享拓扑 | `include/localroute/topology_generator.h` | 公开纯 C++17 拓扑与控制系统预设生成器接口：`Topology`、`ControlBlockRole`、`ControlBlockMeta`、`ControlSystemTopology`、`GenerateTopology()`、`GenerateControlSystemTopology()` |
| 共享拓扑 | `src/topology_generator.cc` | 生成器实现（已下沉并编入 `local_router` 静态库），生成确定性 `seed=42` 万级网格+长跨度连线及典型闭环控制系统拓扑 |
| 共享拓扑 | `tests/topology_generator.h` | 轻量兼容转发头，仅 `#include "localroute/topology_generator.h"`，保持历史测试与基准代码引用路径不变 |
| L0 公共底座 | `tests/test_assert.h` | 统一轻量断言宏 `CHECK(x)`，失败时抛出携带行号的 `std::runtime_error` |
| L0 公共底座 | `tests/test_constants.h` | 集中定义 L0 测试默认常量（`localroute::test_constants`：`kDefaultRightPinId`、`kDefaultLeftPinId`、`kDefaultBlockWidth`、`kDefaultBlockHeight`、`kDefaultPairSecondBlockX`） |
| L0 公共底座 | `tests/local_router_test_helpers.h` | 汇总引入断言与常量头，提供通用几何/排版校验工具（`MakeBlock()`、`AddPair()`、`SegmentsProperlyCross()`、`CheckRouteStrictOrthoAndNoFoldBack()`、`VerifyNoBlockOverlap()`、`VerifyDisjointRoutesAndFallback()`、`VerifyElectricalRouteGeometry()`）以及各域 `Test*()` 前置声明 |
| L0 调度入口 | `tests/local_router_test.cc` | `test_unit` 的 `main()` 入口，维护 `kCases[]` 名称→函数指针映射表，支持无参跑全量或传单个测试名精准运行 |
| L0 路由域 | `tests/local_router_routing_test.cc` | 核心测试：空间网格、脏集增量重算、窄缝避障、通道分轨、焊点、手调线段、`AutoRouteConnectors`、`AsyncLocalRouter` 并发/异常恢复与防死锁压测 |
| L0 分层排版域 | `tests/local_router_layered_test.cc` | V3 分层自动排版测试：反馈翻转、Network Simplex、Brandes-Kopf、N/S 端口、嵌套 Area、10k 走廊速度与零 `Clone()` 异步批量提交 |
| L0 电气混合域 | `tests/local_router_electrical_test.cc` | 电气/混合域测试：等势网并查集、HVW-RSMT、Track A 梯形/Track B 收缩展开与 5k Pivot Stress、8 态朝向、RTL 闭环/开环贴靠与三相保序线束 |
| L0 母线 SLD 域 | `tests/local_router_busbar_test.cc` | Track C 电网单线图测试：IEEE 9-Bus、32 间隔 3/2 接线、双母线+母联、3k/5k 省网 Mode 3 性能与 Dig-CoLa 通用拓扑 |
| L0 省网夹具 | `tests/provincial_grid_fixture.h` | 省网布线与性能基准共用的合成场景生成器 |
| L0 性能基准 | `tests/bench_large_scale.cc` | `bench_large_scale` 可执行程序：测量 1k–10k 路由基准（`D_cold`、`D_drag`、`A`、`B20`、`B50`、`C`、`async`）与 `provincial_grid` 3k/5k 省网排版基准 |
| L1 领域单测 | `tests/core/canvas_core_test.cc` | `test_canvas_core`：无 GUI 验证 `ClampBlockDimensions()`、`ConfigService` 热重载、`BlockRegistry`、`CanvasModel`、`SpatialSceneIndex`、`ShortcutRegistry`、`DefaultSymbolEvaluator` 与 `ModelSerializer` |
| L2 像素黄金 | `tests/visual/visual_golden_test.cc` | `test_visual_golden`：纯 `Qt5::Gui` 离屏像素与数学单测（Tunnel 透明断口数学、缩放边框/线宽淡化、箭头蓝晕、单源像素对齐外框、矢量符号与 `ViewportCamera` 变换） |
| L3 友元驱动 | `tests/ui/canvas_test_peer.h`、`tests/ui/canvas_test_peer.cc` | 测试专用友元类 `CanvasTestPeer`，集中承载全部 `StepSmoke*` / `*ForTest` 驱动方法，使生产头文件 `canvas_widget.h` / `main_window.h` 保持零测试钩子 |
| L3 UI 公共头 | `tests/ui/ui_test_common.h` | 定义 `ui_tests::UiTestContext`、`ui_tests::require()` 及各 UI 测试分组函数声明 |
| L3 UI 入口 | `tests/ui/ui_test_runner.cc` | `test_canvas_ui` 的 `main()`，解析 `--hidpi=on|off`、`--smoke-out`、`--capture-ui`，按序调度 UI 回归或单跑指定分组 |
| L1 短写保护 | `tests/core/canvas_core_test.cc` | Linux 的 `canvas.core` 在一次性子进程内把单文件写入限制为 256 字节，验证工程、主题、交互配置均报告失败且原件字节不变，恢复限制后可另存重开；不占满磁盘，不改父进程限制 |
| L3 保存恢复 | `tests/ui/ui_test_interactions.cc` | `qt.ui_project_sessions` 在临时工程上模拟 Windows 文件被占用或其他平台目录离线，验证后台标签保存失败后取消、拒绝占用路径、另存和重开，逐字节核对原件 |
| L3 工程往返 | `tests/ui/ui_test_project_roundtrip.cc` | `qt.ui_project_sessions` 中组合验证跨页剪贴、分页面撤销/重做、检查器焦点下的 `Ctrl+S`、从磁盘重开和切换工程标签页 |
| L3 注释连线 | `tests/ui/ui_test_annotation_links.cc` | `ui_tests::RunAnnotationLinkTests()`：使用独立画布验证同步/异步连线手势和历史 |
| L3 UI 交互组 | `tests/ui/ui_test_interactions.cc` | `ui_tests::RunUiTestsInteractions()`：覆盖基础导航、手势、分支/自愈、撤销上限、Stage 0–4 与 Phase A 工作台回归 |
| L3 UI 排版电力组 | `tests/ui/ui_test_layout_and_power.cc` | `ui_tests::RunUiTestsLayoutAndPower()`：覆盖 Auto Arrange V3、Phase E1/E2 混合闭环与 Phase S0/S1/S2 电力系统单线图回归 |
| L3 UI 批次 1–2 | `tests/ui/ui_test_batches12.cc` | `ui_tests::RunUiTestsBatches12()`：覆盖子系统信号保留、预设 `-9/-10/-11` 与 UI Batch 1/2 交互与评审修复回归 |
| L3 UI 批次 3–4 | `tests/ui/ui_test_batch3.cc` | `ui_tests::RunUiTestsBatch3()`：覆盖 UI Batch 3/4 连续缩放着色、裁剪与高密度交互回归 |
| L3 端点改接 | `tests/ui/ui_test_reattach.cc` | `RunReattachEndpointTests()`（`--group=interactions`）：同步/异步改接两端、取消与主动拖离、撤销/重做和保存重开 |
| L3 UI 压测 | `tests/bench/canvas_bench_runner.cc` | `bench_canvas_smoke`：真实 `MainWindow` + `CanvasWidget` 的 10k 交互帧耗时冒烟与 `--bench-preset11` 3,000 节点省网端到端排版压测 |

---

## 15.3 深入各层测试的设计巧思

### 15.3.1 L0：`test_unit` 的四域拆分与零依赖哲学

`local_router` 是整个项目的算法心脏，因此 L0 测试完全不引入 GoogleTest 等外部框架，而是采用极简的 `tests/test_assert.h`（`CHECK(x)` 宏）+ `tests/test_constants.h` + `tests/local_router_test_helpers.h`：

1. **为什么拆成 4 个 `.cc` 文件？**
   早期所有 100+ 项单测都塞在一个单文件里，改一行布线逻辑就要重新编译几千行排版测试。后来拆分为 4 个领域套件：
   - `tests/local_router_routing_test.cc`
   - `tests/local_router_layered_test.cc`
   - `tests/local_router_electrical_test.cc`
   - `tests/local_router_busbar_test.cc`
   总入口 `tests/local_router_test.cc` 通过 `kCases[]` 统一分发，而 `CMakeLists.txt` 配置时从 `kCases[]` 所在文件提取用例名，注册为独立的 `local.<TestName>` CTest 用例。这样你可以用 `ctest -R local.ChannelNudging` 只跑自己关心的模块，也可以直接执行 `./test_unit ChannelNudgingParallelBundle` 秒级定位。

2. **共享几何校验器（`tests/local_router_test_helpers.h`）**
   写路由和排版测试最怕“只测了结果非空，却漏掉了隐蔽的几何退化”。`local_router_test_helpers.h` 提供了现成的强约束校验器：
   - `CheckRouteStrictOrthoAndNoFoldBack()`：断言折线每段严格水平或垂直、无零长度段、且相邻两段绝不共线（杜绝 180° 自重叠回折）。
   - `VerifyNoBlockOverlap()`：两两检查所有排版后模块矩形绝无正面积重叠。
   - `VerifyDisjointRoutesAndFallback()`：确保 `LayoutResult::layered_routes` 与 `LayoutResult::fallback_route_conns` 严格互斥且并集恰好覆盖全图每一条连接。
   - `VerifyElectricalRouteGeometry()`：额外检查端点与引脚坐标对齐、非相邻线段零自交、且除自身起止块外绝不穿越任何模块本体。

3. **共享拓扑生成器为什么下沉到 `src/topology_generator.cc`？**
   早期 `topology_generator.h` 放在 `tests/` 下，但后来 `canvas_widgets` 里的预设场景（例如 `canvas_presets.cc`）也需要复用 `GenerateTopology()` 与 `GenerateControlSystemTopology()`。为了严格遵守 **生产 CMake 目标绝不能 include `tests/`** 的 DAG 红线（`scripts/check_repo_redlines.py` 强制拦截），实现被下沉到了 `include/localroute/topology_generator.h` 与 `src/topology_generator.cc` 并编入 `local_router` 静态库，`tests/topology_generator.h` 仅保留一行 `#include "localroute/topology_generator.h"` 转发。

### 15.3.2 L1 & L2：无 QWidget 的确定性测试防线

- **`test_canvas_core`（`tests/core/canvas_core_test.cc`）**：仅链接 `canvas_core`（`Qt5::Core`）。它能覆盖诸如“Windows 下 `QSaveFile` 原子替换是否会导致 `QFileSystemWatcher` 丢失监听”这类棘手问题——因为 `ConfigService` 监听的是目录而非单个文件，测试直接用临时目录写入 JSON 并等待 `ConfigService` 的防抖信号来验证。
- **`test_visual_golden`（`tests/visual/visual_golden_test.cc`）**：仅链接 `canvas_render`（`Qt5::Gui`）。管线测试显式添加背景和回调通道，构造 `QPainter painter(&img)`，执行 `pipeline.RenderFrame(painter, scene)` 并结束绘制。它检查回调顺序，还用 `img.pixelColor(10, 10)` 验证背景色。

### 15.3.3 L3：`CanvasTestPeer` 零测试钩子泄漏设计

在重构之前，`CanvasWidget` 和 `MainWindow` 的生产头文件里曾经塞了 41 个 `StepSmoke*` / `*ForTest` 测试专用方法。这带来了两个隐患：生产类的公开接口被测试污染，且生产二进制文件里残留了测试代码。

现在的架构采用了经典的 **Friend Peer（友元测试对等体）** 模式：

```mermaid
flowchart LR
    subgraph Prod["生产目标 canvas_widgets (零测试代码)"]
        CW["CanvasWidget - 仅声明 friend struct CanvasTestPeer;"]
        MW["MainWindow - 仅声明 friend struct CanvasTestPeer;"]
    end
    subgraph Test["仅测试目标 (test_canvas_ui / bench_canvas_smoke)"]
        Peer["CanvasTestPeer (tests/ui/canvas_test_peer.h / .cc)"]
        Runner["ui_test_runner.cc + UI 分组套件"]
        Bench["canvas_bench_runner.cc"]
    end
    Runner --> Peer
    Bench --> Peer
    Peer -. "friend 访问私有成员/方法" .-> CW
    Peer -. "friend 访问私有成员/方法" .-> MW
```

- 生产头文件 `modules/canvas_widgets/canvas_widget.h` 与 `modules/canvas_widgets/main_window.h` 中仅有一行前向友元声明 `friend struct CanvasTestPeer;`，**不编译任何测试代码**。
- 全部 41 个模拟鼠标/键盘/滚轮/拖放/缩放与内部状态探测方法都集中在 `tests/ui/canvas_test_peer.h` / `tests/ui/canvas_test_peer.cc`，仅被 `test_canvas_ui` 和 `bench_canvas_smoke` 两个测试目标编译链接。
- `scripts/check_repo_redlines.py` 设立了 **P0-12 零钩子门禁**：用正则扫描生产头文件中的 `StepSmoke\w*` 或 `\w+ForTest` 函数声明，只要大于 `0` 就直接让 `repo.redlines` 失败！
- `qt.ui_interactions` 和 `qt.ui_interactions_hidpi` 跑完整交互流程，后者通过 `--hidpi=on` 开启高分屏支持。仅开启支持不保证离屏窗口实际使用 2× 缩放。
- `qt.ui_annotation_links` 用 `--annotation-links-only` 单跑，也在普通和 HiDPI 全量流程中用新画布运行。独立组和全量组都要通过；新增需纳入离屏门禁的用例时，同步更新 `scripts/check_canvas_tests.py`。
- `qt.ui_quick_insert` 可用 `test_canvas_ui --quick-insert-only` 单跑。独立画布通过快捷键或双击打开浮窗，从搜索框回车确认；覆盖缩放、指针移出、取消、插入即改、悬空线接入与坐标边界。该用例也随 `--group=interactions` 和完整入口运行，不移动系统光标。
- `qt.ui_subsystem_port_move` 可用 `test_canvas_ui --subsystem-port-move-only` 单跑。交互组也通过 Alt + 左键移动真实的端口，分别验证同步、异步路由下子系统与模型引用的 Esc 回滚、原地松手、准确落点和手工线撤销/重做。
- `qt.ui_project_sessions` 单跑工程会话。交互、排版与电力、批次 1–2、批次 3 各自创建并销毁工作台窗口；用 `ctest --test-dir <build> -R "^qt[.]ui_group_" --output-on-failure` 在独立进程中逐组运行。单查一组可在构建目录设置 `QT_QPA_PLATFORM=offscreen` 后运行 `test_canvas_ui --group=layout_power`。
- 排查顺序耦合时，在同样的离屏环境运行 `test_canvas_ui --reverse-groups`。注释连线和工程会话仍先运行，随后四个工作台分组倒序执行；普通和 HiDPI 全量入口保持正序。
- `qt.ui_icons_1x` 和 `qt.ui_icons_2x` 在独立进程设置 `QT_SCALE_FACTOR`，用 `test_canvas_ui --hidpi=on --icons-only` 从真实窗口请求 `QIcon`，检查逻辑尺寸、物理像素、DPR 和非透明内容。
- 画布图像断言将逻辑坐标与采样范围按 DPR 映射为物理像素。缩小时边框淡化由归一化的跨笔画墨量验证，另检查 1× 为纯黑且 0.25× 仍可见；不以单一最深像素的变化代替整条笔画的覆盖量。抗锯齿物理线还分别检查黑色与域配色，不强求某一像素恰好得到全部覆盖。

---

### 15.3.4 Windows 发版：工程保真双检查

**第一步：原生自动化（内置场景与合成工程）。** 按 [Windows Qt 5.12.11 构建与验收](02_build_run_debug.md) 执行两种配置。Release 的 `test_canvas_ui.exe --windows-fidelity-only` 以 `QT_QPA_PLATFORM=windows` 运行；要求原生桌面允许窗口获得焦点，并使用独立测试会话，避免覆盖个人剪贴板。测试不接收工程路径。先用「建模工作台全特性演示」启动，仅替换路径选择，按 Ctrl+S 保存到临时目录、关闭窗口，检查磁盘上 12 条路径，再在新画布重开，核对 13 个模块、12 条线、控制器、两条命名信号及 3 个注释中的 TeX 连线。然后执行下述跨页回归。必须退出码为零，同时在**该次进程**标准输出中各出现一次完整标记：

```text
BUILTIN_PROJECT_PASS preset=showcase
WINDOWS_FIDELITY_PASS qt=5.12.11 platform=windows build=Release fixture=synthetic
```

验证程序检查构建配置、实际平台插件、编译与运行时 Qt 版本。离屏的 `qt.ui_project_sessions` 和完整交互组也运行同一跨页场景，但不能替代原生检查。同步、异步分别拖动正交手工折线，复制粘贴后撤销，再跨页剪贴四层工程中的子树；在叶页带焦点的检查器里改参数并按 Ctrl+S。核对持久化路径、页面数、手工点列、主标签偏移与附加标签；全新画布读盘与原会话跨页撤销/重做分别检查对象身份和保存点。记录提交号、标记行、退出码；不得用旧日志替代本次结果。

Debug 与 Release 都另外运行 `test_canvas_ui.exe --windows-save-recovery-only`，使用原生 `qwindows` 和 Qt 5.12.11，检查目标占用时真实的保存错误弹窗与恢复选项。必须退出码为零并输出一次完整的 `WINDOWS_SAVE_RECOVERY_PASS qt=5.12.11 platform=windows`。Windows Qt 5.12 的离屏插件不适合验证真实模态窗口，离屏工程会话验证相同的文件占用和保存恢复流程，不能替代原生验收。

**第二步：真实工程副本（独立人工验收）。** 仅使用获准的工程，关闭原工程后，在独立目录制作一次性副本，记录原件和副本初始 SHA-256。使用同一 Release 目录的 `apps\canvas_app\canvas_app.exe` 打开副本，确认标题/路径。旧格式升级只在副本上做，不覆盖原件，也不用旧版应用重存新文件。

1. 选两张父页 A、B 和 A 中带内容的嵌套子系统。记录原层级、叶页块与线数、引脚、手工折点、主/附标签和一个可识别参数。缺少场景时先在副本补齐并保存；缺少获准样本时记为**未验**。
2. 跨页 Ctrl+C/V，确认副本和原子树均可深入，再在 B 撤销粘贴。随后用 Ctrl+X/V 从 A 移到 B；A 不再拥有该子树，B 的叶页保留原手工线和标签。
3. 在 B 的叶页修改参数，焦点留在输入框，按 Ctrl+S。按页依次撤销参数、粘贴、剪切，确认 A 恢复、B 无残留且工程为未保存；按相反页序重做，确认仅回到保存点时恢复干净状态。
4. 关闭并重新启动应用，从磁盘重开副本。核对当前页路径、叶页内容、参数、连线端点、点列和标签，确认没有旧会话的撤销项。复核原件 SHA-256 不变。记录提交、版本、系统缩放、样本代号与逐步结果；任一步不符即停止发版，勿上传真实工程或在仓库保留其路径。

---

## 15.4 实战：如何正确新增一个测试？

新增测试前，先遵循 **“能放低层绝不放高层”** 的原则：

### 场景 A：新增一个 L0 路由或排版单测

1. 根据所属领域，选择以下 4 个文件之一添加 `void TestYourFeature()`（使用 `CHECK(...)` 和 `local_router_test_helpers.h` 中的几何校验工具）：
   - 路由/分轨/异步：`tests/local_router_routing_test.cc`
   - V3 分层排版：`tests/local_router_layered_test.cc`
   - 电气/混合域：`tests/local_router_electrical_test.cc`
   - Track C 母线 SLD：`tests/local_router_busbar_test.cc`
2. 在 `tests/local_router_test_helpers.h` 底部补充前置声明 `void TestYourFeature();`。
3. 在 `tests/local_router_test.cc` 的 `kCases[]` 数组中注册 `{"YourFeature", localroute::TestYourFeature},`。
   保持左花括号、双引号包围的用例名（字母、数字或下划线）及其后的逗号在同一行，行首只允许缩进。CMake 会监视该文件并自动提取名称。只有新增翻译单元时才需更新 `test_unit` 的源文件列表。
4. 运行 `cmake --build out-Release --target test_unit`，用 `ctest --test-dir out-Release -N -R "^local[.]YourFeature$"` 确认恰好注册一项，再去掉 `-N` 并追加 `--output-on-failure` 执行。

### 场景 B：新增一个 L1 / L2 / L3 测试

- **L1 领域逻辑**（模型、配置、撤销栈、序列化、求值器）：直接在 `tests/core/canvas_core_test.cc` 的 `main()` 中追加独立 `{ ... }` 作用域块，使用 `Require(...)` 断言。
- **L2 像素级渲染**（新符号、新交叉/淡化规则、新阴影/LOD）：在 `tests/visual/visual_golden_test.cc` 中构造最小 `RenderSceneSnapshot`，在 `QImage` 上用 `QPainter` 调用 `pipeline.RenderFrame(painter, scene)`，结束绘制后用像素坐标采样断言。
- **L3 完整工作台回归**（菜单、属性面板、多标签页、预设场景）：根据主题追加到 `tests/ui/ui_test_interactions.cc`、`ui_test_layout_and_power.cc`、`ui_test_batches12.cc` 或 `ui_test_batch3.cc`；如果必须访问 `CanvasWidget`/`MainWindow` 私有状态，**请将辅助方法加到 `tests/ui/canvas_test_peer.h` / `tests/ui/canvas_test_peer.cc`**，严禁往生产头文件里塞 `*ForTest` 方法。

---

## 15.5 读懂 `bench_large_scale` 与 `tests/run_benchmark.py`

### 15.5.1 `bench_large_scale` 支持的运行模式与场景指标

`tests/bench_large_scale.cc` 编译出 `bench_large_scale`，它使用 `GenerateTopology(n)` 生成固定种子（`seed = 42`）的 `n` 模块、`~2n` 连线（含 15% 超长跨度连线）的合成网格图，或者用内置的 `RunProvincialGridBench()` 生成 3,000 / 5,000 节点省级电网拓扑。

运行命令格式：
- 常规路由压测：`./bench_large_scale <mode> <N> [out_dir]`（`mode` 可选 `local1` / `local4` / `async` / `profile4` / `legacy4`，`N` 范围 `64 ~ 10000`）
- 省级电网 SLD 压测：`./bench_large_scale provincial_grid [3000|5000]`

核心场景指标含义如下（以 10,000 模块 / 20,000 连线 Release `-O3` 为参考）：

| 场景代号 | 测量内容 | 关键关注指标 | 当前参考基线（10k） |
| :--- | :--- | :--- | :--- |
| `D_cold` | 全图冷启动 `RouteAllParallel(threads)`（含全图分轨） | 总耗时、`valid / display_only / failed` | ~2,629 ms，**99.53% Valid**，0 Failed |
| `D_drag` | 中心模块 `n/2` 左右小步拖拽 10 帧（含长跨度连接） | `p50_ms` / `p99_ms` | P50 ~0.62 ms / P99 ~1.31 ms |
| `A` | 随机挑选 10 个度数为 `2..8` 的单模块，各拖拽 20 帧（共 200 帧） | `p50_ms` / `p99_ms`、`unexpected_frames` | P50 ~0.70 ms / P99 **~3.87 ms**（< 5 ms 红线） |
| `B20` | 框选 20 个相邻模块整体拖拽 200 帧（内部线应走 `kReuse` 整线平移） | `p50_ms` / `p99_ms`、`reused` 占比 | P50 ~3.00 ms / P99 ~5.05 ms |
| `B50` | 框选 50 个相邻模块整体拖拽 200 帧 | `p50_ms` / `p99_ms` | P50 ~11.28 ms / P99 ~27.22 ms |
| `C` | 选取度数最高的模块，穿插密集连线区拖拽 200 帧（若传 `out_dir` 且 `N=10000` 自动导出 `drag_before.svg` / `drag_after_lazy_astar.svg`） | `p50_ms` / `p99_ms`、`unexpected_frames` | P50 ~1.96 ms / P99 ~3.45 ms |
| `async` | `RunAsyncBench()`：`first_interactive_proxy`、`async_full`、`owner_A_proxy` / `owner_B20_proxy`、`settled_A` / `settled_B20` | 拖动代理只计 `Move()+Poll()`，另报冷启动与松手后收敛 | 不包含画布缓存和绘制 |
| `async` 的回收分布 | `cold_poll`、`settle_poll_A` / `settle_poll_B20` | 单次 `Poll(128)` 的 P99 和最大耗时，含空轮但不含休眠 | 新求解和分轨差量合计不得超出每次 128 条；无等待轮次时无耗时样本 |
| `provincial_grid` | `RunProvincialGridBench()`：3k / 5k 节点双母线多级省网 `ComputeElectricalLayout()` | `elapsed_ms`、`overlaps`、`routed_ratio` | 3k ~60.7 ms / 5k **~116.5 ms**（Release 硬门禁 `< 400 ms`） |

同步和异步的批量拖拽都按网格实际列数选块，每行最多 10 个。B20 和 B50 必须分别选择 20 和 50 个不同的有效编号，否则基准直接失败。

阅读结果时请区分正确性检查和性能观测：
- **`unexpected_frames`**：每帧都会核对 `RerouteAffected(ids)` 返回的 `changed` 集合是否**严格等于**移动模块的邻接连线集合。只要有任何一条非关联第三方连线被误重算，`unexpected_frames > 0`，`bench_large_scale` 直接返回退出码 `1`！这就是“移模块压线，线不动”铁律的自动化性能守卫。
- **分项耗时与失败归因（`profile4` 模式）**：开启 `cfg.profile = true` 后，输出还会拆出 `query_ms`、`setup_ms`、`graph_ms`、`search_ms`、`validation_ms`、`other_ms` 以及 5 类 `Outcome` 计数（`coincident`、`buried`、`invalid_candidate`、`collision`、`budget`），并在 `out_dir` 生成逐线 CSV（`profile4-<N>-lines.csv`），方便你用脚本定位到底是哪几条极端长线拖慢了 P99。

原生求解的 `setup_ms` 统计端口定位及净空准备，`graph_ms` 包含直连检查和建图，`search_ms` 统计搜索各轮，`other_ms`（`native_other_ms`）统计搜索结束后的结果整理。四段互不重叠，提前返回仅计入已经进入的阶段，重试在同一条路线上累加。未进入原生求解或未开启计时的零值不是耗时测量。逐线累计时间包含线程并行区间，不能与整图墙钟耗时直接相加或等同。

### 15.5.2 用 `tests/run_benchmark.py` 跑完整矩阵

矩阵执行完毕后，只要任一子进程启动失败、超时、返回非零、缺少场景或输出无效列，脚本就返回非零；其余组合仍继续执行，已有报告、标准输出和错误日志保留。退出成功只表明矩阵按格式执行完整，不代表耗时满足某一具体机器的性能要求。

当你需要对核心路由改动做全量性能回归对比时，使用 `tests/run_benchmark.py`：

```bash
python3 tests/run_benchmark.py \
  ./out-Release/bench_large_scale \
  ./bench_out \
  --rounds 3 \
  --scales 1000 3000 5000 10000 \
  --modes local1 local4 async
```

`run_benchmark.py` 会为每个 `(round, scale, mode)` 组合启动独立子进程并设置 900 秒超时保护（Windows 下还会通过 `psapi.GetProcessMemoryInfo` 采样峰值工作集内存 `peak_working_mib`），实时汇总输出两份报告：
- `benchmark_results.csv`：包含全部 35 个指标列的原始数据，可直接导入分析或做前后对比。
- `benchmark_results.md`：可读性友好的 Markdown 汇总表。

单轮保留原来的文件位置。多轮的逐线 CSV 和 SVG 分别保存在 `round-1/`、`round-2/` 等子目录；总表仍在输出根目录。请用 `--rounds` 重复测量，不要在同一命令中重复填写相同的规模或模式。不同批次比较请使用不同输出目录。

### 15.5.3 UI 侧压测：`bench_canvas_smoke`

如果你修改了渲染管线或高频交互事件，光跑 L0 基准还不够，需要运行 `bench_canvas_smoke`（`tests/bench/canvas_bench_runner.cc`）：
- 默认模式：加载 10,000 节点拓扑，测量真实鼠标拖拽（Move + Paint）、拉框拖拽、千块选区松手与放大选区重绘耗时。
- `--bench-preset11` 模式：加载 3,000 节点省网预设（`LoadPresetProvincialGrid3000()`），执行 `ArrangeSystemAutomatically()`，统计端到端排版+回退布线耗时、包围盒宽高比、最大行内空洞率与 500/220/110 kV 电压分层均值，并支持 `--preset11-before` / `--smoke-out` 截图验收。

### 15.5.4 定机复测

按[第 2 章](02_build_run_debug.md)准备当前仓库的 Ninja Release 全量构建，确保 Qt 运行库和离屏插件可用。先跑完 CTest，再在空闲的固定机器上测；同一电源模式，关闭其他构建和高负载任务。以下命令在仓库根目录执行，输出目录必须是新路径，放在仓库外：

```powershell
# 可选：单轮验证入口，不生成基线
python -B tests/run_fixed_baseline.py out-Release ../perf-smoke --machine ref-win --smoke
# 正式记录：仅限干净的 Git 工作区，--rounds 可选 3–10，默认 5
python -B tests/run_fixed_baseline.py out-Release ../perf-a --machine ref-win --rounds 5
```

脚本先增量构建两个目标。每轮串行执行省网 3k、5k，`local4 10000` 六场景和 `bench_canvas_smoke --hidpi=off`（Qt 离屏、缩放设为 1）。正式记录保留第 0 轮预热但不计入汇总。每个进程限时 900 秒，逐个保存 `.stdout` 和 `.log`。原生门禁不放宽：包括省网几何、`D_drag` 逐帧与输入拓扑邻接集合比对、画布撤销/重做。任一失败均非零退出，不汇总残缺数据；不要删除慢轮或把重试拼成一次成功记录。

比较两次 `run.json` 时，先确认 `status=complete`、机器标签与硬件、编译器和参数、Qt、夹具哈希及轮数一致，再看各轮 `checks`。特别核对直出/回退、Valid/DisplayOnly 与选中数量，不能把降级或少做工作当作提速。`summary_ms` 是各轮指标的中位数及最小/最大值，例如 `route.D_drag.p99_ms` 为每轮 10 帧的 P99 再跨轮统计，并非所有帧混算。离屏帧不等于显示器帧率，云端数值不作 Windows 阈值。

---

## 本章小结

1. 仓库的自动化测试由 `test_unit`、`test_canvas_core`、`test_visual_golden`、`test_canvas_ui`（普通 + HiDPI）及 `repo.*` 构成 CTest 防线。
2. L3 UI 测试使用友元类 `CanvasTestPeer` 隔离生产头文件，配合 `check_repo_redlines.py` 实现“零测试钩子泄漏”。
3. `bench_large_scale` 不仅测耗时（`D_cold`/`A`/`B20`/`B50`/`C`/`provincial_grid`），更通过 `unexpected_frames` 强守“零无关线扰动”契约；结合 `tests/run_benchmark.py` 与 `bench_canvas_smoke` 可完成从纯算法到桌面渲染的闭环性能回归。

---

## 动手验证

从仓库根目录依次执行以下命令（假设使用单配置构建目录 `out-Release`），亲手走一遍完整验证闭环：

```bash
# 1. 运行全量 CTest（含静态红线门禁与 HiDPI 离屏回归）
ctest --test-dir out-Release --output-on-failure

# 2. 单独运行一条 L0 单测，体验毫秒级反馈
./out-Release/test_unit ChannelNudgingParallelBundle

# 3. 单独运行静态红线检查脚本
python3 scripts/check_repo_redlines.py

# 4. 运行 1,000 节点快速路由基准与 3,000 节点省网排版基准
./out-Release/bench_large_scale local4 1000
./out-Release/bench_large_scale provincial_grid 3000
```

---

## 自测问题

<details>
<summary>1. 为什么不能在 <code>modules/canvas_widgets/canvas_widget.h</code> 中新增一个 <code>public</code> 的 <code>GetInternalStateForTest()</code> 方法？</summary>

因为 `scripts/check_repo_redlines.py` 启用了 P0-12 零钩子门禁（`hook_baseline = 0`），会自动扫描 `canvas_widget.h` 和 `main_window.h` 中所有 `StepSmoke*` 与 `*ForTest` 函数声明并直接阻断 CI。正确的做法是将探测或驱动方法添加到 `tests/ui/canvas_test_peer.h` / `tests/ui/canvas_test_peer.cc` 的 `CanvasTestPeer` 中，通过友元访问私有成员。

</details>

<details>
<summary>2. 在 <code>bench_large_scale</code> 中，场景 <code>B20</code> 与场景 <code>C</code> 分别在压力测试引擎的哪项核心能力？</summary>

- `B20`（框选 20 个相邻模块整体平移 200 帧）重点检验内部连线的 **整线平移快路径（`RouteMethod::kReuse`）** 命中率以及批量拖拽下的帧延迟与零外部线扰动。
- 拉框高亮与已选模块整体平移不是同一项。运行 `ctest -R qt.ui_marquee` 验证缩回无残影、块/线高亮及多选参考；`bench_canvas_smoke` 输出 `marquee10k_drag_move_ms` 和 `marquee10k_drag_paint_ms`（预热后 20 次的均值）、`marquee10k_frame_p95_ms`（每次移动与绘制合计的第 95 百分位），另列释放事件和松手后重绘时间。离屏耗时不等于显示器帧率。
- `C`（选取度数最高的核心模块穿插密集连线区拖拽 200 帧）重点检验高频避障下的 **局部窗口扩展、Lazy Hanan A* 搜索尾延迟** 以及“移模块压线，第三方连线绝对静止（`unexpected_frames == 0`）”契约。

</details>

<details>
<summary>3. 新增一条 L0 单元测试时，在已有源文件中写完测试函数后，还需要修改哪两处、如何确认注册？</summary>

1. `tests/local_router_test_helpers.h` 中添加 `void TestXxx();` 前置声明；
2. `tests/local_router_test.cc` 的 `kCases[]` 数组中注册 `"Xxx"` 映射；
3. 重新构建后用 `ctest --test-dir out-Release -N -R "^local[.]Xxx$"` 核对自动注册结果。

</details>
