# 第 01 章：项目全景、领域概念与架构演进

## 本章你将弄懂什么

- `local_orthogonal_router` 到底在解决什么工程问题，为什么万级模块规模下传统全局布线方案会“卡死”。
- 零基础也能看懂的四个核心领域概念：**正交布线（Orthogonal Routing）**、**局部增量重布（Local Incremental Rerouting）**、**分层自动排版（Sugiyama Auto-Arrange）**与**电气单线图 / 母线（SLD & Busbar）**。
- 仓库的 **L0–L5 严格单向依赖 DAG** 是如何划分职责、隔离 Qt 依赖的。
- 项目如何从 `v1-libavoid-baseline` 演进到今天自主可控的 `LazyHananAStarSolver` 与商业级块图建模工作台（结合 `docs/adr/0001`–`0004`）。

## 1. 这个项目在解决什么问题？

想象一下你在一款工业级控制系统或电力仿真建模软件里打开一张超大原理图：画布上有 **10,000 个功能模块** 和 **20,000 条正交连线**。现在你用鼠标轻轻拖动其中一个增益模块，往右移了 40 像素。

你对软件的直觉期待是什么？
1. **绝对跟手**：每一帧重算加渲染都在几毫秒内完成，画面不能掉帧、不能假死。
2. **绝不乱动**：你只动了这 1 个模块，画面上另外 19,996 条无关连线应该纹丝不动——绝不能因为你挪了一个小块，整张图纸像多米诺骨牌一样满屏乱跳。
3. **美观且不撒谎**：连线必须横平竖直、避开周围模块、多条平行线不能叠成一团；就算你硬把两个模块拖到重叠在一起，引擎也要诚实标记状态并给出干净的兜底走线，而不是把穿模路线伪装成“合法路径”。

这就是 `local_orthogonal_router` 诞生的全部原因。它由两大部分组成：
- **底层纯 C++17 核心静态库 `local_router`**：零第三方依赖，提供万级规模下的亚毫秒级局部正交布线、通道防重叠分轨、非阻塞异步增量求解，以及面向控制框图、电气电路和电力电网的三大自动排版引擎。
- **上层 Qt 5.12.11 桌面工作台 `canvas_app`**：基于模块化分层架构（`canvas_core` / `canvas_render` / `canvas_interaction` / `canvas_widgets`）构建的商业级块图编辑器，直接验证并承载底层引擎的所有交互能力。

完整的四大核心原则与底层工程契约，可随时对照 [../ARCHITECTURE.md](../ARCHITECTURE.md) 第 1 节。

## 2. 领域概念速成（零基础也能懂）

如果你以前没写过 EDA / 流程图 / 电力 CAD 软件，我们先用最直白的语言把四个高频词讲透。

### 2.1 正交布线（Orthogonal Routing）与 Hanan 网格

**正交布线**是指连线只能由严格水平或垂直的线段组成（拐角全是 90°），不能拉斜线。同时，连线还要满足三个基本规矩：
- **引脚出线方向（`Pin::dirs`）**：每个模块的端口（Pin）都有允许的出/入方向（如输出口只能向 `kRight` 出线，输入口只能从 `kLeft` 进线），连线不能反着插进模块肚子里。
- **障碍净空（`Config::buffer`）**：连线不能紧贴在别的模块边缘擦身而过，必须保持安全间距（默认 `8.0 px`）。
- **低拐点优先（`Config::penalty`）**：同样都能绕过障碍，拐 2 次弯的“Z 字线”显然比拐 6 次弯的“楼梯线”好读得多，因此每次转弯都会施加拐点惩罚。

你可能会问：平面上有无穷多个坐标点，怎么在上面跑 A* 寻路？答案是**正交离散网格（Hanan 网格思想）**——把起止引脚坐标、局部障碍物膨胀后的四条边，以及通道中点投影到 X 轴和 Y 轴，只在这组有限的横纵交点上搜索，就能既保证精确避障，又把搜索空间压缩到微秒级。

### 2.2 局部增量重布（Local Incremental Rerouting）

传统开源路由库（如 `libavoid`）倾向于维护一张覆盖全图的全局可见性图（Visibility Graph），移动一个模块可能触发大范围连线连锁重算。在 10,000 个模块的图纸上，这种全局维护的成本是灾难性的。

本项目的核心哲学是**最小扰动原则（Minimum Disturbance）**，工程上落脚为一句话：**“移模块压线，线不动”**。
- 拖动模块 `B` 时，只重算与 `B` 直接相连的那几条线（通过 `LocalOrthogonalRouter::RerouteAffected()` 或 `RerouteConnectors()`）。
- 即使你把 `B` 拖到压住了某条无关连线 `W_other`，`W_other` 依然保持静止，绝不趁乱全图重算。
- 求解 `B` 的关联连线时，也只通过二维空间网格 `SpatialGridIndex` 查询起止点附近一个局部窗口内的障碍物；如果局部绕障后全局复验发现漏撞了窗口外的块，再把那块补进必选障碍集合并倍增扩窗重试。

### 2.3 分层自动排版（Sugiyama Layered Auto-Arrange）

如果用户刚导入一批乱成一团的控制系统模块，一键“自动排版”需要把信号流整理成清晰的自左向右（或闭环反馈中的自右向左）层级结构。学术界和工业界最经典的框架是 **Sugiyama 分层图绘制算法**，本仓库在 Auto Arrange V3 中将其拆分为五个流水线阶段（详见 [../specs/auto_arrange_spec.md](../specs/auto_arrange_spec.md)）：

1. **去环（Cycle Removal）**：控制框图天然有反馈回路，先识别延迟感知反馈边并逻辑反向，把图变成有向无环图（DAG）。
2. **分层（Layering）**：为每个模块分配列号（中小图用 Network Simplex，大图平滑切换线性启发式）。
3. **去交叉（Crossing Reduction）**：在每一列内部重排模块上下顺序，尽量减少连线交叉。
4. **坐标对齐（Coordinate Assignment）**：使用迭代版 Brandes–Köpf 算法拉直主干信号线。
5. **走廊分轨（Corridor Routing）**：直接在相邻列之间的走廊里以 $O(E \log E)$ 分配轨道直出折线，避开万级规模下逐条跑 A* 的瓶颈。

### 2.4 电气无向图、等势网与电力母线单线图（SLD & Busbar）

控制框图是有向的（信号从左向右单向流动），但**电气电路与电力系统是无向物理连接**：
- **等势网（Equipotential Net）**：接在同一根导线上的电阻、电感、开关在电气上属于同一个等电位节点，画图时允许共享主干并以**实心焊点（Solder Joint）**表示连通；不同电位的线交叉则必须画**跳线弧 / 渐隐间隙（Tunnel）**表示跨过不连通。
- **单线图（SLD, Single-Line Diagram）与母线（Busbar）**：在变电站和省级电网拓扑中，三相线路抽象为一条单线，**母线（Busbar）**是汇集多条馈线和变压器间隔的粗长条形枢纽。它支持单轴伸缩长度、动态滑动端口，并按拓扑规模分为环形电网（Mode 1）、双母线变电站（Mode 2）和省级电网（Mode 3）三种专业排版策略（详见 [../specs/busbar_sld_architecture_spec.md](../specs/busbar_sld_architecture_spec.md)）。

## 3. L0–L5 严格单向依赖 DAG 全景

为了防止大型 C++/Qt 项目演变成“所有文件互相 include、UI 和算法搅成一团”的泥潭，本仓库在 CMake 目标与静态门禁（`scripts/check_repo_redlines.py`）两个层面同时锁死了严格的单向分层依赖（DAG）。

我们先看整张架构依赖图（依赖箭头方向为“上层依赖下层”）：

```mermaid
flowchart TD
    L4["L4 apps/canvas_app (桌面可执行入口)"]
    L3["L3 modules/canvas_widgets (Qt5::Widgets 工作台与画布视图)"]
    L2I["L2 modules/canvas_interaction (无 QWidget 工具状态机与快捷键)"]
    L2R["L2 modules/canvas_render (Qt5::Gui 六层渲染管线与矢量符号)"]
    L1["L1 modules/canvas_core (Qt5::Core 无 GUI 领域模型与配置)"]
    L0["L0 include/localroute + src/ (纯 C++17 零 Qt 路由与排版引擎)"]

    L4 --> L3
    L3 --> L2I
    L3 --> L2R
    L3 --> L1
    L3 --> L0
    L2I --> L2R
    L2I --> L1
    L2R --> L1
    L1 --> L0
```

> **关于层级编号的一个小细节**：你可能注意到 `docs/adr/0002-qt512-redlines-brand-neutrality-and-layered-dag.md` 早期曾按 `L0–L5` 编号将 `canvas_interaction` 记为 `L3`、`canvas_widgets` 记为 `L4`、`canvas_app` 记为 `L5`；随着 `canvas_interaction` 彻底剥离 `Qt5::Widgets`，`docs/ARCHITECTURE.md` 与 `scripts/check_repo_redlines.py` 已统一将其与 `canvas_render` 并列为 `L2`，`canvas_widgets` 为 `L3`，`canvas_app` 为 `L4`（`modules/canvas_interaction/CMakeLists.txt` 实际仅链接 `canvas_core`、`canvas_render` 与 `Qt5::Gui`）。记住实际代码红线即可：**`local_router` 零 Qt，`canvas_core` 零 Gui/Widgets，`canvas_render` 与 `canvas_interaction` 零 Widgets**。

我们用一个具体例子来感受这种分层的好处：
- 假如你要测试一个复杂的正交避障用例，只需编入 `L0 local_router` 跑 `test_unit`，连 Qt 都不需要初始化，毫秒级出结果。
- 假如你要验证 6 层渲染管线画出的 Tunnel 交叉像素对不对，只需链接到 `L2 canvas_render` 跑 `test_visual_golden`，离屏渲染成 `QImage` 做像素断言，完全不需要弹出桌面窗口。

## 4. 仓库是如何一步步演进到今天的？

看懂一个代码库最好的方式，是知道它曾经踩过什么坑、为什么否定某些看起来很热门的方案。结合仓库的 Git 演进脉络与四篇核心 ADR，整个发展历程可以清晰分为四个阶段：

```mermaid
timeline
    title local_orthogonal_router 架构演进路线
    v1-libavoid-baseline : 基于 adaptagrams/libavoid 对照基线 : 引入 LazyHananAStarSolver 替代全局可见性图 : 默认关闭第三方连线重算
    自主底座确立 (ADR-0001 / 0002) : 剥离 libavoid 零第三方依赖纯 C++17 : 拒绝 QGraphicsView 与 Boost.Geometry : 确立 Qt 5.12.11 红线与 L0-L5 单向 DAG
    交互原则与排版 V3 (ADR-0003 / 0004) : 移除 Preserve Alignment 邻块联动 : 落地 Auto Arrange V3 走廊分轨与迭代 BK 对齐 : 解除 2000 块自动排版上限
    电气与电力 SLD 商业化闭环 : 落地电气 Track A/B 与混合域闭环协同 : 落地电网 SLD Mode 1/2/3 与省网 5k 排版 : 完成 UI Batch 1-4 精修与可读性重构
```

### 阶段一：告别全局可见性图（`v1-libavoid-baseline`）

仓库早期曾挂接在 `adaptagrams/libavoid` 旁边做同台对比压测（该历史基线完整归档在 Git 标签 `v1-libavoid-baseline`）。在对比中团队发现：面向万级拓扑时，维护全局可见性图链表不仅堆内存碎片严重，而且局部改动容易引发不可控的全局级联重算。于是在 Phase 3 中诞生了纯数组实现的 `LazyHananAStarSolver`，并将默认策略锁定为“不重算第三方受阻连线”，随后彻底剥离了 `libavoid` 依赖。

### 阶段二：为什么拒绝 `QGraphicsView` 和 `Boost.Geometry`？（ADR-0001 & ADR-0002）

你可能会问：Qt 自带 `QGraphicsView`，C++ 社区也有现成的 `Boost.Geometry` R*-tree，为什么不直接拿来用？

[ADR-0001](../adr/0001-custom-qpainter-spatial-grid-and-localroute.md) 给出了非常务实的回答：
1. `QGraphicsScene` 在高频动态拖拽大量图元时容易触发 `BspTreeIndex` 重建退化，且自带的 `QGraphicsDropShadowEffect` 会带来严重的性能悬崖；采用自定义 `QWidget`（`CanvasWidget`）配合 6 层 `QPainter` `RenderPipeline` 和 `ViewportCamera`，可以把世界坐标与屏幕 DIP 坐标显式分离，并实现离屏静帧缓存、LOD 剔除与无白底渐隐交叉。
2. 自主实现的 `SpatialGrid` / `SpatialSceneIndex` 只有几百行头文件，零第三方依赖，避免了 Windows 下引入 Boost 带来的编译与依赖噩梦。
3. 同时 [ADR-0002](../adr/0002-qt512-redlines-brand-neutrality-and-layered-dag.md) 确立了 **Qt 5.12.11 API 红线**（拦截 Qt 5.14+/Qt 6 幻觉接口）、**全仓品牌中性化**与 **L0–L5 单向依赖**，全部交由 `scripts/check_repo_redlines.py` 自动把关。

### 阶段三：忍痛砍掉“邻块联动”与升级自动排版 V3（ADR-0003 & ADR-0004）

- **砍掉 Preserve Alignment（[ADR-0003](../adr/0003-minimal-perturbation-drag-over-preserve-alignment.md)）**：早期曾尝试在拖动多端口块时自动推着相连的 1–2 端口小块一起平移，结果发现这会悄悄破坏用户未选中区域的布局，还和 `Space` 平移手势打架。团队果断移除了该特性，将“严格最小扰动单块拖拽”写进铁律。
- **Auto Arrange V3（[ADR-0004](../adr/0004-v3-layered-auto-arrange-architecture.md)）**：V2 自动排版曾因为全量调用 A* 和异步 `Clone()` 被迫把上限锁在 2,000 块；V3 引入 $O(E \log E)$ 纯算法走廊直出分轨（再经 `ValidateAndSimplifyRoute()` 逐条复验）以及迭代版 Brandes–Köpf 对齐，把 10,000 块 / 19,660 线端到端耗时压到了 200 ms 量级，从而彻底取消了块数上限，也避免了给自动排版引入复杂的后台写锁。

### 阶段四：从纯控制框图迈向电气、混合域与省级电网 SLD

在稳固控制框图底座后，引擎继续扩展出电气无向图（Track A 电力电子阶梯拓扑 + Track B 通用枢纽网络）、控制+电气混合域闭环协同，以及电力母线单线图（Mode 1 环网 / Mode 2 双母线变电站 / Mode 3 省级电网），并完成了多轮商业化 UI 精修与模块拆分重构（如把测试钩子全部收敛到 `tests/ui/canvas_test_peer.cc`，让生产头文件零测试钩子）。

## 本章小结

- 本仓库的核心竞争力不是“功能堆得多”，而是**万级规模下的确定性与最小扰动**：L0 纯 C++17 引擎负责亚毫秒级局部路由与专业排版，L1–L5 分层画布负责高性能渲染与精细交互。
- 四条工程底线贯穿全仓：**零外部依赖（L0）**、**严格 L0–L5 单向 DAG**、**Qt 5.12.11 兼容红线**、**全仓品牌中性化**。
- 读懂四篇 ADR，就读懂了仓库 80% 的“为什么这样设计而不那样设计”。

## 动手验证

1. 打开 `scripts/check_repo_redlines.py`，找到 `CORE_FORBIDDEN_INC`、`RENDER_FORBIDDEN_INC` 和 `ROUTER_FORBIDDEN_INC` 三个正则表达式，核对它们与本章 L0–L5 DAG 图的对应关系。
2. 查看 `modules/canvas_core/CMakeLists.txt`、`modules/canvas_render/CMakeLists.txt`、`modules/canvas_interaction/CMakeLists.txt` 与 `modules/canvas_widgets/CMakeLists.txt` 中的 `target_link_libraries`，亲眼确认各层的真实链接依赖。

## 自测问题

<details>
<summary>1. 什么是“移模块压线，线不动”？为什么要坚持这条规则？</summary>

“移模块压线，线不动”是指拖动模块时，引擎**只重算与被移动模块直接相连的连线**，其他无关连线即使临时被移动模块压住也保持绝对静止。坚持这条规则有两个原因：一是符合用户的最小扰动直觉，避免无关连线满屏跳变；二是核心路由器无需维护全局线段空间索引，从而在 10,000 模块规模下守住亚毫秒级拖拽性能。

</details>

<details>
<summary>2. 为什么仓库没有采用 `QGraphicsView` + `Boost.Geometry` + `libavoid` 的常见组合？</summary>

根据 ADR-0001：`QGraphicsScene` 在高频动态万级场景下易出现 `BspTreeIndex` 重建退化且 `QGraphicsDropShadowEffect` 性能差；`Boost.Geometry` 会引入沉重的第三方头文件依赖；`libavoid` 基于全局可见性图，难以满足万级局部最小扰动与零堆分配的性能目标。自主 `QPainter` 6 层管线 + `SpatialGrid` + `LazyHananAStarSolver` 在可控性与万级性能上全面胜出。

</details>

<details>
<summary>3. 为什么 Auto Arrange V3 在 10,000 块规模下依然选择在主线程同步计算，而不是放到后台线程？</summary>

根据 ADR-0004，引入走廊 $O(E \log E)$ 超边直出分轨后，10,000 块 / 19,660 线的端到端排版与复验落盘耗时已压到约 175 ms（低于 250–300 ms 的异步拆分阈值）。采用主线程同步计算配合 `Qt::WaitCursor`，既能保持体感流畅，又能彻底规避后台排版写锁与主线程编辑之间的状态竞态。

</details>

<details>
<summary>4. 控制框图自动排版与电气电路自动排版最本质的区别是什么？</summary>

控制框图是有向信号流（通常自左向右分层，辅以闭环反馈边处理），适合 Sugiyama 分层框架；而电气电路与电力系统是无向物理连接，同一等势网的引脚可以共享主干并用焊点连通，且不具备全局单向流向，因此需要专门的等势网并查集、HVW-RSMT 平面化以及电力母线单线图（SLD）排版策略。

</details>
