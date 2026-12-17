# Local Orthogonal Router 新人上手指南总目录

欢迎加入 `local_orthogonal_router` 仓库！这是一套纯 C++17 零外部依赖的万级规模局部正交布线与自动排版引擎，以及基于 Qt 5.12.11 构建的模块化块图建模桌面工作台。

面对众多源码与测试文件，直接一头扎进 `src/` 或 `modules/` 很容易迷失方向。这份指南（`docs/guide/`）专门为第一次接触本仓库的工程师编写——我们不堆砌枯燥的 API 参数字典，而是以“问题动机 → 数据流 → 核心不变式 → 动手验证”的导师视角，带你从零跑通整套系统。

> **权威文档分工**：本指南侧重于“理解与上手”。如需查询精确的配置参数表、完整 C++ API 签名、快捷键真值表或已拍板的架构边界，请直接查阅仓库的权威文档：
> - 系统架构与算法总览：[../ARCHITECTURE.md](../ARCHITECTURE.md)
> - 架构决策记录（ADR）：[../adr/0001-custom-qpainter-spatial-grid-and-localroute.md](../adr/0001-custom-qpainter-spatial-grid-and-localroute.md) 至 [../adr/0004-v3-layered-auto-arrange-architecture.md](../adr/0004-v3-layered-auto-arrange-architecture.md)
> - 子系统行为规格：[canvas_ui_spec.md](../specs/canvas_ui_spec.md)、[auto_arrange_spec.md](../specs/auto_arrange_spec.md)、[electrical_hybrid_layout_spec.md](../specs/electrical_hybrid_layout_spec.md)、[busbar_sld_architecture_spec.md](../specs/busbar_sld_architecture_spec.md)

## 本章你将弄懂什么

- 如何根据你的时间预算和开发角色，选择最高效的阅读顺序，而不是从头到尾盲读。
- 全书 18 章（`00`–`18`，保留已退役的 `13` 编号空位）与仓库 L0–L4 分层源码的精确映射关系。
- 遇到具体问题（改布线、改排版、加图元、调渲染、排查卡顿）时，应该直接翻开哪一章。

## 推荐阅读路线

先别急着把 18 章全看完。我们按“时间预算”和“岗位角色”为你规划了四条经典路径：

```mermaid
flowchart LR
    S["开始上手"] --> P1["1 小时极速全景"]
    S --> P2["1 周完整深潜"]
    S --> P3["路由与排版算法方向"]
    S --> P4["画布 UI 与渲染方向"]

    P1 --> P1A["01 全景 -> 02 构建 -> 03 拖拽主线"]
    P2 --> P2A["01..03 入门 -> 04..10 L0 引擎 -> 11..14 UI 分层 -> 15..18 工程闭环"]
    P3 --> P3A["01 -> 02 -> 03 -> 04..10 -> 15 压测"]
    P4 --> P4A["01 -> 02 -> 03 -> 11..14 -> 16 实战改动配方 -> 18 文件索引"]
```

### 路线 A：1 小时极速全景（所有新人必读）

如果你今天刚拉下代码，只想用 1 小时建立全局心智模型并跑通一次测试和桌面程序：

1. [01_overview_and_domain.md](01_overview_and_domain.md)：搞懂项目解决什么问题、为什么放弃第三方通用框架、L0–L4 怎么分层。
2. [02_build_run_debug.md](02_build_run_debug.md)：用 CMake + Ninja + Qt 5.12.11 编译，跑通 `ctest`、`bench_large_scale` 和 `scripts/check_repo_redlines.py`。
3. [03_end_to_end_drag_journey.md](03_end_to_end_drag_journey.md)：顺着“拖动一个模块”的完整调用链，把鼠标事件、吸附、同步/异步路由和 6 层重绘串成一条线。

### 路线 B：1 周完整深潜（全栈维护者 / 核心开发）

- **第 1 天**：精读 `01`–`03`，并在调试器里亲手单步跟完一次模块拖拽。
- **第 2–3 天**：攻克 L0 实时路由底座 `04`–`07`（空间网格、正交 A* 求解器、通道分轨、双副本异步线程）。
- **第 4 天**：攻克 L0 自动排版三大赛道 `08`–`10`（控制流分层排版 V3、电气无向图与混合域、电力母线 SLD）。
- **第 5 天**：打通 L1–L4 桌面画布体系 `11`–`14`（无头领域内核、6 层纯 QtGui 渲染、快捷键与交互、工作台控件与主窗体）。
- **第 6–7 天**：掌握工程保障与扩展套路 `15`–`18`（测试金字塔与压测、6 大高频改动配方、中英术语表与 156 文件全量索引）。

### 路线 C：按岗位角色定向切入

| 你的方向 | 核心必读章节 | 建议顺带了解 |
| :--- | :--- | :--- |
| **路由与排版算法工程师** | `01` → `02` → `03` → `04` → `05` → `06` → `07` → `08` → `09` → `10` → `15` | `11`（了解 `CanvasModel` 与引脚坐标约定）、`16`（调优布线代价配方） |
| **画布 UI / 渲染 / 交互工程师** | `01` → `02` → `03` → `11` → `12` → `14` → `16` | `05`（理解 `Status::kValid` / `kDisplayOnly` 语义）、`07`（理解 `AsyncLocalRouter::Poll()` 与定时器驱动）、`17`（中英术语表） |
| **测试与性能回归工程师** | `01` → `02` → `15` → `18` | `03`（了解同步/异步分流）、`07`（了解并发压测与异常自愈）、`16`（新增场景与测试清单） |

## 案例速查：遇到问题该翻哪一章？

举几个你在日常开发中最常碰到的具体场景：

- **场景 1**：拖动模块时，两条平行信号线叠在了一起，想查为什么没分开。
  - 先看 `03_end_to_end_drag_journey.md` 确认拖拽态是否触发了分轨，再直奔 `06_channel_nudger.md` 查 `ChannelNudger` 与紧缩兜底逻辑。
- **场景 2**：想给元件库新增一个自定义电气或控制块，并支持面板参数直显。
  - 先看 `11_canvas_core.md`（`BlockRegistry`）和 `12_canvas_render.md`（矢量符号绘制），再按 `16_how_to_change_things.md` 配方 A 一步步落地。
- **场景 3**：提交前 `ctest` 中的 `repo.redlines` 报错，提示触发了 Qt 5.12.11 禁用 API 或跨层包含。
  - 查看 `02_build_run_debug.md` 了解门禁运行方式，查阅 `../adr/0002-qt512-redlines-brand-neutrality-and-layered-dag.md` 和 `15_testing_and_benchmarks.md` 定位替代写法。
- **场景 4**：团队成员平时更熟悉 `QGraphicsView`，想 10 分钟看懂 `CanvasWidget` 内部代码布局并定位修改位置。
  - 直接阅读 [`14_canvas_widgets_and_app.md`](14_canvas_widgets_and_app.md) 第一章（续）的 **“给熟悉 `QGraphicsView` 的工程师：10 分钟心智映射指南”**，按 `scene_` / `render_state_` / `interaction_` / `overlays_` / `active_gesture_` 对号入座。

## 全书 18 章导航总表

| 编号 | 章节文件 | 所属层级 | 核心内容概要 |
| :---: | :--- | :---: | :--- |
| 00 | [00_index.md](00_index.md) | 总览 | 导读、阅读路线图与全书 18 章索引 |
| 01 | [01_overview_and_domain.md](01_overview_and_domain.md) | 总览 | 项目定位、正交布线/排版/SLD 领域入门、L0–L4 DAG 与架构演进史 |
| 02 | [02_build_run_debug.md](02_build_run_debug.md) | 工程 | CMake + Ninja + Qt 5.12.11 构建、`ctest`/压测/红线检查、调试断点与最小复现 |
| 03 | [03_end_to_end_drag_journey.md](03_end_to_end_drag_journey.md) | 全链路 | 主线贯穿：3 块 2 线场景下拖动 1 个模块从鼠标事件到 6 层重绘的完整旅程 |
| 04 | [04_spatial_grid_index.md](04_spatial_grid_index.md) | L0 | `SpatialGrid<Item>` 二维空间网格索引、溢出桶与并发只读查询 |
| 05 | [05_routing_astar_solver.md](05_routing_astar_solver.md) | L0 | `LocalOrthogonalRouter` 多级路由管线、`LazyHananAStarSolver` 三阶段搜索、焊点与手调线段 |
| 06 | [06_channel_nudger.md](06_channel_nudger.md) | L0 | `ChannelNudger` 局部通道分轨、等势网共享主干、三级紧缩与不可分簇绕行 |
| 07 | [07_async_router_and_threading.md](07_async_router_and_threading.md) | L0 | `AsyncLocalRouter` 双副本隔离、FIFO 增量操作队列、换代丢弃与分块并发 |
| 08 | [08_layered_auto_arrange.md](08_layered_auto_arrange.md) | L0 | Auto Arrange V3 控制流分层排版：破环、分层、去交叉、BK 对齐与走廊分轨 |
| 09 | [09_electrical_and_hybrid_layout.md](09_electrical_and_hybrid_layout.md) | L0 | 电气无向图 Track A/B 排版、HVW-RSMT 平面化与混合域闭环协同 |
| 10 | [10_busbar_sld_layout.md](10_busbar_sld_layout.md) | L0 | 电力母线单线图（SLD）Mode 1/2/3、母线伸缩与动态滑动引脚 |
| 11 | [11_canvas_core.md](11_canvas_core.md) | L1 | `canvas_core` 领域模型、47 类元件注册表、快捷键注册表、表达式求值与序列化 |
| 12 | [12_canvas_render.md](12_canvas_render.md) | L2 | `canvas_render` 渲染管线框架、相机变换、单源视觉公式、Tunnel 交叉与矢量符号 |
| 14 | [14_canvas_widgets_and_app.md](14_canvas_widgets_and_app.md) | L3–L4 | `canvas_widgets` 5 状态宿主架构、`QGraphicsView` 心智映射指南、状态机与 `canvas_app` |
| 15 | [15_testing_and_benchmarks.md](15_testing_and_benchmarks.md) | 测试 | L0–L3 测试金字塔、`CanvasTestPeer`、离屏像素黄金测试与万级压测 |
| 16 | [16_how_to_change_things.md](16_how_to_change_things.md) | 实战 | 6 大高频改动配方：新增内建块、调优布线代价、新增交互/快捷键、渲染通道、热配置与预设 |
| 17 | [17_glossary.md](17_glossary.md) | 参考 | 43 条领域核心术语中英对照表、对应代码符号与首次出现章节 |
| 18 | [18_file_index.md](18_file_index.md) | 索引 | 全仓 160 个 C/C++ 源文件与头文件完整索引（零遗漏映射到各章节） |

## 本章小结

- **先串主线，再钻模块**：无论你是做算法还是做 UI，都强烈建议先把 `01`–`03` 三章通读一遍，建立起“分层边界 + 端到端数据流”的坐标系。
- **指南与权威文档互补**：日常查阅参数默认值、完整规格或架构拍板理由时，请配合 `../ARCHITECTURE.md`、`../specs/` 与 `../adr/` 使用。

## 动手验证

1. 在仓库根目录执行 `ls docs/ docs/adr/ docs/specs/`，对照上文的权威文档分工，确认每一类文档所在目录。
2. 打开 `AGENTS.md`，花 2 分钟读完四条长期维护铁律，在脑中标出“提交代码前必须同步更新的文档”和“禁止提交进仓库的临时文件”。

## 自测问题

<details>
<summary>1. 当我修改了 `localroute::Config` 的配置字段或核心布线行为，除了改代码和跑测试外，还需要更新哪些文档？</summary>

根据 `AGENTS.md` 第 2 条，凡修改 `include/localroute/` 公开接口、`localroute::Config`、核心布线/排版算法或画布核心交互与渲染能力，必须在测试验收通过后同步更新 `docs/ARCHITECTURE.md` 及对应的 `docs/specs/<feature>_spec.md`；若涉及重大技术选型或行为口径变更，还需补充或更新 `docs/adr/`。

</details>

<details>
<summary>2. 如果我只负责 L0 路由算法优化，能不能跳过 `03_end_to_end_drag_journey.md` 直接看 `05_routing_astar_solver.md`？</summary>

不建议跳过。`03_end_to_end_drag_journey.md` 解释了上层画布在实时拖拽帧（`settled = false`）与松手收口帧（`settled = true`）分别如何调用 `MoveBlocksBatch()` / `RerouteConnectors()` 或 `AsyncLocalRouter::Move()` / `Settle()`。理解调用方的节奏，才能避免在 L0 中引入破坏拖拽帧率的高开销操作。

</details>

<details>
<summary>3. 为什么仓库里同时存在 `README.md`、`docs/ARCHITECTURE.md`、`docs/specs/`、`docs/adr/` 和 `docs/guide/`？</summary>

五者各司其职：`README.md` 是极简门面与快速启动入口；`docs/ARCHITECTURE.md` 是架构、算法与 API 的唯一权威参考；`docs/specs/` 是品牌中性的功能行为契约；`docs/adr/` 记录“为什么这么选、否决了什么”；而 `docs/guide/` 则是面向新人的渐进式教学导读。

</details>
