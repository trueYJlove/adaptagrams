# 第 09 章：电气无向图与数模混合域自动排版

## 本章你将弄懂什么

第 08 章的分层排版（Auto Arrange V3）天生为“有向信号流”而生：信号从左向右流动，模块有明确的输入口和输出口。但如果把这套引擎直接套在**电气原理图**（例如 Boost 升压变换器、H 桥逆变器、三相电机驱动）上，会发生什么灾难？

读完本章，你将彻底掌握本仓库如何用一套独立、零回归的双引擎架构解决电气无向图与数模混合闭环排版：

- **电气无向图为何与控制有向图截然不同**：物理守恒端口没有“输入/输出”之分、同一电气节点是多端等势网（Hypernet）、高扇出地轨会导致“毛球塌缩”、器件可以自由旋转与镜像。
- **顶层硬分流器 `ComputeAutoLayout()`**：如何根据物理边占比 $r_{\text{phys}}$ 零成本分流到纯控制（零回归）、纯电气与数模混合三大引擎。
- **等势网并查集与 Rail 剥离**：如何在摆位前剥离高扇出电源/地轨、摆位后再铺设平直母线，同时恪守“绝不静默修改网表”的红线。
- **双轨互补摆位引擎（Track A vs Track B）**：中小型电力电子电路如何走 **Track A 阶梯/主干对齐**还原教科书式原理图；一般复杂网状电路与千级网表如何走 **Track B 链收缩 + PivotMDS + 约束应力 + 2D-VPSC + 8 态朝向优化**。
- **无向多端正交布线**：三相线束保序（`RouteThreePhaseBundles()`）、电源/地轨母线（`RoutePowerGroundRailNet()`）、Trunk-and-Tap 与 HVW-RSMT 斯坦纳树（`RouteMultiPinSteinerNet()`）以及错位 3 路 T 节点消歧。
- **混合域闭环协同（`ComputeHybridLayout()`）**：上方物理回路 + 开环激励就近贴靠 + 闭环自适应 RTL 翻转控制区 + 跨域走廊综合打分布线。

---

## 1. 为什么不能用 Sugiyama 排电气原理图？

### 1.1 直觉对比：单行道流水线 vs 双向连通水管网

控制框图是**单行道信号流**：信息单向传递，不存在“电流从电阻左边流进来又流回去”的双向能量守恒。而电气/热力/机械等物理网络是一张**双向连通的物理守恒网**：

1. **无向性**：一根物理导线连接电感右端和二极管左端，只表示它们电位相等，没有“源 $\to$ 汇”的因果方向。硬做拓扑分层会把并联支路拆得七零八落。
2. **高扇出地轨的“毛球塌缩”**：一张电路里往往有十几个元件全部接到同一个 `GND` 等势网。如果不做特殊处理，图布局算法会把这十几个元件全部拽向 `GND` 缩成一团无法辨认的毛球。
3. **器件姿态与引脚刚性**：控制块通常固定从左进右出；而电阻、电容、MOSFET 常常需要旋转 90° 竖直跨接在主干和地轨之间，且物理引脚旋转必须严格刚性对应（不能像控制块那样重排端口序号）。
4. **“十字交叉是否导通”的歧义**：控制图里两条线交叉几乎总是不连通（画跳线弧即可）；而电气原理图里，4 条线交于一点容易让人分不清是“十字交叉跨越”还是“四路连通焊点”，必须拆分成错位的 **3 路 T 节点**。

### 1.2 手工演练：Boost 变换器 + PI 电压闭环

想象一个经典的**数模混合 Boost 升压变换器**：

- **物理主回路（$G_{\text{phys}}$）**：直流电源 `Vs` $\to$ 电感 `L` $\to$ 二极管 `D` $\to$ 负载 `R`；在 `L` 与 `D` 之间向下并联开关管 `MOSFET` 到公共底轨；输出端并联滤波电容 `C` 与电压传感器 `V_sense` 到公共底轨；同时有一个开环脉冲源或闭环控制回路驱动 `MOSFET` 栅极。
- **控制闭环（$G_{\text{ctrl}}$）**：右侧的 `V_sense` 采出输出电压信号 $\to$ 送入下方的 `Sum`（与参考值比较）$\to$ `PI` 控制器 $\to$ `PWM` 发生器 $\to$ 驱动左侧 `MOSFET` 的栅极。

套用本章的混合引擎走一遍：

1. **分流**：物理边占比 $0 < r_{\text{phys}} < 1$，`ComputeAutoLayout()` 自动路由至 `ComputeHybridLayout()`。
2. **上方电气主回路（Track A）**：并查集把底部所有回流端合并为一条 `Rail` 等势网并在摆位期剥离；Track A 提取顶部串联主干 `Vs - L - D - R` 排成水平直线，把 `MOSFET`、`C`、`V_sense` 按角色有序垂直挂在对应主干下方，底部拉出一条对称平直的回流母线。
3. **下方控制闭环（自适应 RTL）**：引擎计算采样锚点均值 $\bar{x}_{\text{sense}}$（在右侧）与驱动锚点均值 $\bar{x}_{\text{drive}}$（在左侧），发现 $\bar{x}_{\text{sense}} > \bar{x}_{\text{drive}} + 20.0$，自动打开 `ctrl_cfg.flow_right_to_left = true`，让下方的 V3 引擎按**右到左**排布 `Sum -> PI -> PWM`，整张图形成一个优雅的顺时针大闭环！
4. **跨域走廊布线**：在上下两区之间的走廊中，对采样线和驱动线按交叉数、拐点数与线长综合打分择优布线，全部过全局障碍复验。

### 1.3 顶层硬分流与三轨体系总览

```mermaid
flowchart TD
    Entry["ComputeAutoLayout() 顶层分流器"] --> Check{"计算物理边占比 r_phys"}
    Check -- "r_phys == 0 (纯控制)" --> V3["ComputeLayeredLayout() V3 控制引擎 (零回归)"]
    Check -- "r_phys == 1 (纯物理)" --> Elec["ComputeElectricalLayout() 电气引擎"]
    Check -- "0 < r_phys < 1 (混合)" --> Hyb["ComputeHybridLayout() 混合域协调器"]
    Hyb --> Upper["上方 G_phys: ComputeElectricalLayout()"]
    Hyb --> Lower["下方 G_ctrl: ComputeLayeredLayout() (支持自动 RTL)"]
    Elec --> TrackCheck{"拓扑分轨判定"}
    TrackCheck -- "含显式母线" --> TC["Track C: TryPlaceBusbarSldTrackC() (见第 10 章)"]
    TrackCheck -- "中小型梯形主干" --> TA["Track A: TryPlaceLadderTrackA()"]
    TrackCheck -- "复杂网状 / 大规模" --> TB["Track B: PlaceSparsePivotStressTrackB()"]
    TA --> Post["落位后优化 + RouteElectricalNetsAndValidate()"]
    TB --> Post
```

---

## 2. 本章文件全览（File Walkthrough）

本章覆盖电气无向图与混合域排版的全部 **14 个文件**，按职责分为四大组：

| 分组 | 文件路径 | 核心职责与关键符号 |
| :--- | :--- | :--- |
| **公共接口与调度** | `include/localroute/electrical_layout.h` | 公开契约：`TerminalRef`, `EquipotentialNet`, `SteinerTreeResult`, `SupportsElectricalPotentialAnchoring()`, `TransformPhysicalBlockPins()`, `BuildEquipotentialNets()`, `BuildHvwRsmtWithStaggeredT()`, `ComputeElectricalLayout()`, `ComputeHybridLayout()`, `ComputeAutoLayout()` |
| | `src/electrical_layout_internal.h` | 内部共享常量（`kMaxSteinerTerminals = 64` 等）、`PlanarOrthoGraph` 与各阶段子模块契约声明 |
| | `src/electrical_layout.cc` | 顶层分流器 `ComputeAutoLayout()`、电气总编排 `ComputeElectricalLayout()`、物理区区域边界 `ComputeElectricalAreaRects()` 与刚性姿态变换 `TransformPhysicalBlockPins()` / `ApplyPhysicalPose()` |
| **共享几何求解器** | `src/electrical_placement_solvers.h` | 供 Track A/B/C 共用的 1D/2D-VPSC、PivotMDS、Stress Majorization 与 2D 货架装箱声明 |
| | `src/electrical_placement_solvers.cc` | `Solve1DVpsc()` (PAVA)、`RemoveOverlapsVpsc2D()`、`ComputePivotMdsInit()`（去二次弓形）、`RunPivotStressIterations()`、`PackComponentBoxes2DShelf()`、`RecenterPlacedBlocks()` |
| **电气摆位与后优化** | `src/electrical_track_a_ladder.cc` | Track A 电力电子梯形/主干摆位：`TryPlaceLadderTrackA()` |
| | `src/electrical_track_b_pivot.cc` | Track B 链收缩-展开与稀疏地标应力：`BuildTrackBChainContraction()`, `ExpandTrackBContractedChains()`, `BalanceEmbeddingAspectRatio()`, `PlaceSparsePivotStressTrackB()` |
| | `src/electrical_post_placement.cc` | 落位后三步精修：`ReassignHubPhysicalPorts()`, `OptimizePhysicalOrientations()`, `AlignLocalPinCorridors()` |
| **等势网与正交布线** | `src/electrical_steiner_net.cc` | `DisjointSet` 并查集建网 `BuildEquipotentialNets()`、HVW-RSMT 与错位 T 节点 `BuildHvwRsmtWithStaggeredT()`、平面化 `PlanarizeSegments()`、`FindShortestSteinerPath()`、`StitchPinToSteinerSpine()` |
| | `src/electrical_net_routing.cc` | `FlatRectGrid` 空间索引、路径复验 `ValidateAndSimplifyElectricalRoute()`、三相线束 `RouteThreePhaseBundles()`、电源/地轨 `RoutePowerGroundRailNet()`、多端斯坦纳网 `RouteMultiPinSteinerNet()`、2-Pin 边 `RouteTwoPinPhysicalEdges()` 与总入口 `RouteElectricalNetsAndValidate()` |
| **混合域闭环协同** | `src/hybrid_layout_internal.h` | 混合域共享上下文 `HybridLayoutContext`、`HybridLayoutParams` 与 Stage 4/5 接口声明 |
| | `src/hybrid_layout_coordinator.cc` | 总编排 `ComputeHybridLayout()` 与 Stage 1–3：`PartitionHybridSubgraphs()`, `PartitionHybridEdges()`, `ArrangePhysicalUpperZone()`, `AnalyzeCrossDomainAnchorsAndLoop()`, `DockOpenLoopExcitations()`, `ResolveClosedLoopRtlAndUpperBounds()` |
| | `src/hybrid_layout_control_zone.cc` | Stage 4 控制区排布：`ArrangeControlLowerZone()`, `PartitionControlWeakComponents()`, `LayoutSingleControlComponent()`, `PackMultiComponentControlRows()`, `ResolveControlZoneFixedObstacles()` |
| | `src/hybrid_layout_corridor.cc` | Stage 5 跨域走廊与收口：`RouteHybridCorridorAndFinalize()`, `ReverifyIntraDomainRoutes()`, `RouteCrossDomainCorridorEdges()`, `RouteSingleCrossDomainEdge()`, `MergeAndSortHybridResult()`, `RecenterHybridResult()` |

---

## 3. 顶层分流、刚性引脚变换与等势网构建

### 3.1 零回归硬分流（`src/electrical_layout.cc`）

`ComputeAutoLayout()` 是全仓库自动排版的统一入口。如果 `cfg.enable_electrical_layout == false`，或者画布中物理边占比 `r_phys == 0.0`，它**直接透传** `ComputeLayeredLayout()`，保证纯控制框图字节级零回归；当 `phys_edges == total_edges` 且 `total_edges > 0` 时进入 `ComputeElectricalLayout()`；其余混合场景进入 `ComputeHybridLayout()`。

电气元件旋转和翻转时，`TransformPhysicalBlockPins()` 严格执行与 L1 `PortRotationMode::kPhysical` 同源的刚性几何变换（例如顺时针 90°：`x' = 1 - y, y' = x` 并同步旋转 `Pin::dirs`），**绝不重排引脚序号**；`ApplyPhysicalPose()` 则按“撤销原旋转 $\to$ 撤销原翻转 $\to$ 应用目标翻转 $\to$ 应用目标旋转”的标准顺序，将任意姿态无损转换到目标姿态。

排查“为什么整图没有变化”时，先看 `skipped_due_to_budget`，再看 `skipped_by_quality_gate`。前者要把物理区、已停靠激励和多个控制分量一起计数；后者只比较合图后的候选。可运行 `local.WholeLayoutBudgetAndQualityGate` 对照锁定块、两个控制分量和 Area 代理的边界。

### 3.2 等势网并查集与 Rail 识别（`src/electrical_steiner_net.cc`）

在 `BuildEquipotentialNets()` 中：

1. **并查集合并**：遍历所有 `EdgeLayoutHint::is_physical == true` 的连接，以 `TerminalRef { block_id, pin_id }` 为最小单元通过 `DisjointSet`（路径压缩 + 按秩合并）归并连通分量，每个分量就是一条无向超边 `EquipotentialNet`。
2. **多物理域语义隔离**：只有 `SupportsElectricalPotentialAnchoring(domain)` 为真（即严格等于 `LayoutPhysicalDomain::kElectrical`）的网才参与电势与电源/地轨启发式；机械（`kMechanical`）、热力（`kThermal`）、两相流（`kTwoPhase`）被 `IsNonElectricalPhysicalDomain()` 严格隔离，避免把机械轴或热沉误拉到电气地轨。
3. **Rail 标记**：连接至 `ElectricalRole::kGroundRef` / `kPowerRail`，或扇出度数达到 `cfg.rail_fanout_threshold`（默认 `6`）且具公共回流特征的电气网标记为 `is_rail = true`（细分 `is_ground_rail` 与 `is_power_rail`），在摆位阶段临时剥离以防毛球塌缩。

---

## 4. 共享几何求解器与双轨摆位引擎

### 4.1 共享几何求解器（`src/electrical_placement_solvers.h` 与 `src/electrical_placement_solvers.cc`）

这个模块是整个物理布局族（Track A、Track B 与第 10 章的 Track C）的数学引擎底座：

- **精确 $O(m)$ 1D-VPSC（`Solve1DVpsc()`）**：使用经典 PAVA（Pool Adjacent Violators Algorithm）单调栈，在满足相邻间距约束 $x_{i+1} - x_i \ge \frac{w_i + w_{i+1}}{2} + \text{gap}$ 的前提下，最小化所有节点偏离目标坐标的平方和 $\sum (x_i - \text{target}_i)^2$。
- **统一扫描线 2D-VPSC 消重叠（`RemoveOverlapsVpsc2D()`）**：通过 `MakeLabelPaddedRect()` 将模块本体、四向标签留白与安全间隙打包为扩展矩形，按扫描线检测重叠并沿最小穿透轴交替推开。它支持一个关键开关 `preserve_unmoved_axes`：Track A 置 `true` 以保护已经拉直的串联主干不被二次重吸附破坏；Track B 与通用场景置 `false`，按初始归一化中心距比对称分离，防止把方形集群单轴压扁。
- **去二次弓形 PivotMDS（`ComputePivotMdsInit()`）**：用最远点采样选出最多 $k$ 个地标（Pivot），做 BFS 测地距离矩阵的双中心化谱初始化。当 `avoid_quadratic_bow == true` 时，通过 `OrthogonalResidualFraction()` 检测并把第 2 主轴对 $\{1, cx, cx^2\}$ 正交化，彻底消除宽矩形电网在谱嵌入中常见的“U 型弯曲弓形”。
- **带约束应力主化（`RunPivotStressIterations()`）**：以 $O(k \cdot m)$ 复杂度局部迭代优化测地距离匹配，并原生支持 `PivotStressBandConstraints`（供第 10 章省网多电压带 Dig-CoLa 投影复用）。
- **通用装箱与锚定**：`PackComponentBoxes2DShelf()` 提供统一的 2D 货架装箱，`RecenterPlacedBlocks()` 将结果质心对齐回原包围盒中心。

### 4.2 Track A：电力电子梯形/主干摆位（`src/electrical_track_a_ladder.cc`）

当 `movable_ids.size() <= cfg.ladder_max_blocks`（默认 `120`）时，优先尝试 `TryPlaceLadderTrackA()`：

1. **提取电源到负载的串联主干**：在剥离 Rail 后的物理图中，优先从度 $\le 1$ 的叶电源（或垂直端接的独立电源相连的输入主干节点）出发，提取最长串联主干，排成顶部水平一行（左源右载），并按水平引脚 Y 偏移精确对齐到同一 `spine_axis_y`，让串联器件的左右引脚天然共线。
2. **有序垂直挂接并联支路**：跨接在主干节点与底轨之间的并联器件，按 `ElectricalRole`（源 $\to$ 传感器 `kSensor` / 混合受控块 $\to$ 普通无源 $\to$ 负载 `kLoad`）有序垂直排在对应主干节点下方，保持垂直居中对齐；显式 `kGroundRef` 置于对称底部回流母线下方，且顶部引脚 X 对齐最左非地回流端子，避免产生 4 路十字交汇。
3. **无损消重叠**：调用 `RemoveOverlapsVpsc2D(..., preserve_unmoved_axes = true)` 与固定障碍避让，若当前拓扑不具备清晰的梯形主干特征，则返回 `false` 无缝回落到 Track B。

### 4.3 Track B：链收缩 + PivotMDS + 直流电势锚定（`src/electrical_track_b_pivot.cc`）

对于一般复杂网状电路或大规模网表，`PlaceSparsePivotStressTrackB()` 执行一套兼顾速度与美观的流水线：

1. **紧凑二端链收缩（`BuildTrackBChainContraction()`）**：把两个枢纽（Hub）之间串联的若干紧凑二端元件（`min(rw, rh) < 64.0`、度为 2、非电源/地/母线）临时收缩成一条带跨度权重的“超边”（`ContractedChain`），大幅降低图规模并防止长串联支路在力导引中被揉成麻花。
2. **稀疏地标应力 + 纵横比平衡**：对收缩后的枢纽图调用 `ComputePivotMdsInit()` 与 `RunPivotStressIterations()`，随后通过 `BalanceEmbeddingAspectRatio()` 用主轴 PCA 旋转对齐、90 分位尾端软拉回与有界缩放，把过细过长的嵌入收拢至目标宽高比（默认 `1.6`）。
3. **仅限电气域的直流电势 Y 轴软锚定**：对 `LayoutPhysicalDomain::kElectrical` 节点施加温和的高电势偏上、低电势偏下 Y 轴软引力；并在 `ElectricalRole::kIsolationBarrier`（变压器/光耦）原副边之间注入极小虚拟电导，防止隔离孤岛导致拉普拉斯矩阵奇异产生 `NaN`，且绝不拿电势去推 X 坐标（避免对称 H 桥水平塌缩）。
4. **分段隔离阶梯、并联垂向展平与边标签净距**：
   - 当连通分量含 `kIsolationBarrier` 将原/副边划分为清晰隔离域时，`TryPlaceIsolatedLadderComponent()` 直接采用分段水平阶梯摆位（原边 → 隔离器 → 副边），让串联主干与隔离器上引脚共线，避免直流电势软锚定拉出斜向阶梯。
   - 对一般图里跨接相同上下等势网（包括被剥离的回流母线）的 2 引脚垂向并联器件（`kUp + kDown`），`SpreadParallelVerticalTwins()` 会按角色有序水平并排展开，杜绝 VPSC 纵向堆叠；各隔离域的 `kGroundRef` 则按各自回流网的非地节点 X 质心自然落在对应域正下方。
   - Track A 主干间距与 Track B 水平边（含 2 节点三相线束）均消费 `EdgeLayoutHint::label_width`，为带文字标签的连线动态留足水平净距。
4. **链展开与 2D-VPSC 收口**：调用 `ExpandTrackBContractedChains()` 将收缩的串联元件沿两枢纽连线均匀展开回真实坐标，最后经 `RemoveOverlapsVpsc2D()` 与 `PackComponentBoxes2DShelf()` 完成全图无重叠落位。

### 4.4 落位后三步精修（`src/electrical_post_placement.cc`）

在 Track A 或 Track B 确定块中心位置之后、`RouteElectricalNetsAndValidate()` 布线之前，`ComputeElectricalLayout()` 依次调用三个后处理函数：

1. **`ReassignHubPhysicalPorts()`**：对于允许重分配端口侧边（`allow_port_side_reassign == true`）的多端枢纽块，依据相邻块实际落位方位重新分配引脚所在的上下左右边，大幅减少绕背线。
2. **`OptimizePhysicalOrientations()`**：当 `cfg.auto_rotate_physical_components == true` 且 `!orientation_locked` 时，按块做坐标下降，在 `allowed_orientations_mask` 允许的最多 8 种姿态（4 旋转 $\times$ 2 镜像）中枚举，最小化 `HPWL + 端口背向折返惩罚 + 偏离原姿态惩罚`，同时严格保护有极性/文字朝向要求的器件不被非法倒置。
3. **`AlignLocalPinCorridors()`**：仅在 Track B 后运行，微调近邻耦合模块的局部坐标，使相连引脚对齐到直通走廊，消除微小的阶梯 Z 折。

---

## 5. 无向多端布线与零穿块复验（`src/electrical_steiner_net.cc` & `src/electrical_net_routing.cc`）

### 5.1 HVW-RSMT 与错位 3 路 T 节点（`src/electrical_steiner_net.cc`）

对于 $k \ge 3$ 端的普通电气等势网，`BuildHvwRsmtWithStaggeredT()` 实现完整的直角斯坦纳最小树算法：

1. **Prim MST + Ho–Vijayan–Wong（1990）L 型动态规划**：先构造端子间的曼哈顿最小生成树，再在树上自底向上做动态规划——每条非共线树边有“先横后竖”和“先竖后横”两种 L 型折法（`EmitLSegments()`），DP 枚举组合并最大化父子节点共享重叠段长度（`ComputeSharedOverlapAtNode()`），从而把星型多线合并成共享主干。
2. **正交平面化（`PlanarizeSegments()`）**：将所有生成的水平/垂直线段在所有交点处切分并量化去重（`QuantizePoint()`），建出精确的平面正交图 `PlanarOrthoGraph`。
3. **错位 3 路 T 节点消歧（`TrySplitCrossJunction()`）**：扫描平面图中所有度数 $\ge 4$ 的十字交汇点，沿母线方向微移一个 `grid_snap` 步长，将其拆分为两个间距清晰的 **3 路 T 节点**并累计 `staggered_junction_count`，彻底消除原理图视觉歧义。
4. **主干缝合**：每对需走线的引脚通过 `FindShortestSteinerPath()` 在平面图上取最短主干路径，再由 `StitchPinToSteinerSpine()` 将起止引脚出口精确缝合到主干上。

### 5.2 四类电气网的分层布线与全局复验（`src/electrical_net_routing.cc`）

`RouteElectricalNetsAndValidate()` 首先用 `FlatRectGrid` 构建全图块矩形（含标签留白）的轻量空间网格索引，并维护一个 `AcceptedOrthoWireIndex` 防止不同等势网共线重叠，然后按优先级依次处理四类连线：

1. **三相平行线束（`RouteThreePhaseBundles()`）**：识别 `EdgeLayoutHint::phase_index` 为 `0/1/2`（A/B/C 三相）的并行边簇，按相序分配平行等距轨道，保证三相线束整齐并行不打结。
2. **电源/地轨母线（`RoutePowerGroundRailNet()`）**：对 `is_rail == true` 的高扇出网，在主回路顶部（电源轨）或底部（地轨）铺设水平直母线 `bus_y`，用最短垂直抽头接入各元件端口；若规模过大或通道被阻挡导致验证不通过，则整网安全退回 `fallback_set`。
3. **多端斯坦纳网（`RouteMultiPinSteinerNet()`）**：先检查 **Trunk-and-Tap 快速路径**——如果所有水平端口共线于同一 `y_trunk` 且所有垂直端口位于同侧并朝向该线，直接铺设一条直通干线加垂直抽头（Boost 顶轨的教科书效果正源于此）；否则调用 `BuildHvwRsmtWithStaggeredT()` 生成斯坦纳主干并逐边缝合。
4. **2-Pin 物理边（`RouteTwoPinPhysicalEdges()`）**：为普通二端物理边生成紧凑的直线、L 型或错峰出线 Z 型候选。

**零穿块铁律**：以上四类布线产出的每一条折线，都必须经过 `ValidateAndSimplifyPreparedRoute()` / `ValidateAndSimplifyElectricalRoute()` 的严格检验（包括 `ComputeTerminalBuf()` 窄缝缓冲收缩、第三方障碍 `IsSegmentExternallyBlocked()` 碰撞检测、起止方向校验与共线简化）。任何未通过的连线**绝不硬塞**，一律写入 `fallback_set` 交由 `LocalOrthogonalRouter` 与 `ChannelNudger` 完成安全兜底。

---

## 6. 数模混合域闭环协同（`src/hybrid_layout_*.cc`）

当画布同时存在物理电路与控制逻辑时，`ComputeHybridLayout()` 通过 `HybridLayoutContext` 串联起清晰解耦的 **5 个阶段**：

```mermaid
flowchart LR
    S1["Stage 1: 域切分 PartitionHybridSubgraphs() / PartitionHybridEdges()"] --> S2["Stage 2: 上方物理区 ArrangePhysicalUpperZone() + 锚点分析"]
    S2 --> S3["Stage 3: 开环激励贴靠 DockOpenLoopExcitations() + 闭环 RTL 判定"]
    S3 --> S4["Stage 4: 下方控制区 ArrangeControlLowerZone() (多分量协同 + 两级避障)"]
    S4 --> S5["Stage 5: 跨域走廊 RouteHybridCorridorAndFinalize() (复验 + 打分择优 + 合并)"]
```

### 6.1 Stage 1–3：域切分、上方物理区、激励贴靠与 RTL 自适应（`src/hybrid_layout_coordinator.cc`）

1. **Stage 1（图切分）**：`PartitionHybridSubgraphs()` 将所有 `is_physical == true` 的块（含双域混合块，如受控源、传感器、开关管）划入 $G_{\text{phys}}$，其余划入 $G_{\text{ctrl}}$；`PartitionHybridEdges()` 将连线拆为 `phys_conns`、`ctrl_conns` 和跨域边 `cross_conn_ids`。
2. **Stage 2（上方物理区与闭环分析）**：`ArrangePhysicalUpperZone()` 调用 `ComputeElectricalLayout()` 排布 $G_{\text{phys}}$；随后 `AnalyzeCrossDomainAnchorsAndLoop()` 在控制子图上做 BFS 找出所有从物理采样点可达的闭环驱动节点 `loop_drive_nodes`，统计采样端口平均 X 与驱动端口平均 X。
3. **Stage 3（开环贴靠与 RTL 判定）**：
   - `DockOpenLoopExcitations()` 识别仅直接驱动物理端口、无内部控制连线的独立开环激励源（如 `Step`、`Pulse`）。在避开已落位物理块和 `phys_res.layered_routes`（含 `obs_buf` 净空）的前提下，直接贴靠在目标物理端口旁；水平停靠净距自动计入 `EdgeLayoutHint::label_width` 防止线标签压框；当目标引脚朝上/下而水平信号块不可垂直旋转时采用无绕线 L 形角点停靠，并在允许翻转且背靠背时自动水平镜像。
   - `ResolveClosedLoopRtlAndUpperBounds()` 对比采样与驱动锚点均值：一旦 `mean_sense > mean_drive + 20.0`（右侧采样、左侧驱动），自动置 `ctx->ctrl_cfg.flow_right_to_left = true`，并汇总上方物理区、物理走线与贴靠块的联合包围盒 `upper_escape_bbox` 与底边界 `upper_pad_b`。

### 6.2 Stage 4：下方控制区多分量协同（`src/hybrid_layout_control_zone.cc`）

`ArrangeControlLowerZone()` 负责排布扣除已贴靠激励源后剩下的控制子图 `rem_ctrl_set`：

- 通过 `CollectRemainingControlSubgraph()` 收集剩余子图，并依据 `ComputePeakIntervalTracks()` 估算跨域走廊所需的竖向高度，留出 `[corridor_lo_y, corridor_hi_y]` 走廊带。
- 若剩余控制区不含 `Area` 且全部未锁定、并包含 `>= 2` 个弱连通控制环路分量，`PartitionControlWeakComponents()` 会拆分各环路分量：由 `LayoutSingleControlComponent()` 按各分量自身关联的物理锚点独立决定 LTR/RTL（形成嵌套括号零交叉），再由 `PackMultiComponentControlRows()` 将高处环内开关的保护回路折入下层外围行 `row1`、主层 `row0` 严格对齐物理锚点外侧；否则走 `LayoutSingleRegionControlZone()` 整体调用 `ComputeLayeredLayout()`。
- 最后由 `ResolveControlZoneFixedObstacles()` 对上方物理障碍与锁定块执行两级消重叠。

### 6.3 Stage 5：跨域走廊打分布线与确定性合并（`src/hybrid_layout_corridor.cc`）

`RouteHybridCorridorAndFinalize()` 为整张混合图收口：

1. **全图域内复验（`ReverifyIntraDomainRoutes()`）**：把上下两区与贴靠块的全部最终矩形建入统一 `SpatialGridIndex`，重新调用 `ValidateAndSimplifyHybridRoute()` 校验所有物理内线和控制内线，把因跨域拼接导致冲突的极少数边安全转入回退列表。
2. **跨域走廊择优（`RouteCrossDomainCorridorEdges()` & `RouteSingleCrossDomainEdge()`）**：对 `CollectAndSortCrossDomainItems()` 排序后的每条跨域边，生成多组候选折线（直连 L/Z、自适应水平走廊轨、左右外侧与顶部逃逸侧翼 flank）。每条候选必须同时通过全图障碍检测与 `ConflictsWithExistingWires()` 零共线重叠校验，随后按统一代价函数择优：
   $$\text{Cost} = \text{crossings} \times 10000 + \text{bends} \times 80 + \text{manhattan\_len}$$
   所有候选均不可行时自动加入 `fallback_route_conns`。
3. **确定性合并（`MergeAndSortHybridResult()`）**：按 `Id` 升序合并上下区及贴靠块的 `block_rects`、`block_flipped_states`、`block_quarter_turns`、`block_updated_pins`、`area_rects` 与 `layered_routes`，并为每条路线精准标注 `route_methods[cid]`（`kElectrical` 或 `kLayered`）。

---

## 7. 常见边界条件与踩坑提示

1. **绝不静默改网表**：不要在自动排版中“好心”把高扇出 `GND` 替换成多个局部接地符号或网络标签——这会破坏用户的网表拓扑等价性（`docs/specs/electrical_hybrid_layout_spec.md` 红线 #2）。
2. **严禁跨物理域误用直流电势**：机械、热力、两相流元件同样有 `is_physical = true`，必须始终经由 `SupportsElectricalPotentialAnchoring(domain)` 门禁，切勿把机械参考点拉到底部地轨。
3. **HVW-RSMT 端子数上限**：`kMaxSteinerTerminals = 64` 限制了单网动态规划规模；超过上限的超大等势网在 `RouteMultiPinSteinerNet()` 中会自动降级，避免在极端网表上耗尽时间。
4. **物理引脚旋转的不可交换性**：`ApplyPhysicalPose()` 中先撤销旋转再撤销翻转、再应用新翻转再应用新旋转的顺序是刚性的，不能随意颠倒，否则旋转+镜像复合态下引脚坐标会与 L1/L3 渲染层错位。

---

## 本章小结

本章完整覆盖了电气无向图与数模混合域排版的 14 个核心文件：`ComputeAutoLayout()` 以零回归硬分流守住控制引擎基线；`BuildEquipotentialNets()` 通过并查集与 Rail 剥离解决无向等势网的毛球塌缩；`electrical_placement_solvers.cc` 提供 PAVA 1D-VPSC、统一扫描线 2D-VPSC 与去二次弓形 PivotMDS 底座；Track A 与 Track B 分别攻克电力电子梯形电路与大规模一般网状图；`electrical_post_placement.cc` 负责端口重分配、8 态朝向与走廊对齐；`electrical_steiner_net.cc` 与 `electrical_net_routing.cc` 以三相线束、Rail 母线与错位 T 节点 HVW-RSMT 产出零穿块走线；最后 `hybrid_layout_*.cc` 用 5 阶段协同把上方物理主回路、开环贴靠与下方自适应 RTL 控制环路无缝编织成一张完整图纸（无锁定块时经 `RecenterHybridResult()` 将整体质心回锚至原图中心）。

---

## 动手验证

在仓库根目录运行 L0 电气与混合域专项测试集（`tests/local_router_electrical_test.cc`）：

```bash
cmake -B out-Release -DCMAKE_BUILD_TYPE=Release
cmake --build out-Release --target test_unit -j
./out-Release/test_unit
```

你可以重点查看 `tests/local_router_electrical_test.cc` 中的以下验证点：
- 等势网合并、Rail 识别与多物理域（`kMechanical` / `kThermal`）隔离断言；
- `BuildHvwRsmtWithStaggeredT()` 消除度数 $\ge 4$ 十字节点的验证；
- Boost 变换器 Track A 梯形对齐与混合闭环自动触发 RTL 翻转的端到端测试。

---

## 自测问题

1. **为什么在电气排版摆位前要把高扇出电源/地轨（Rail）从距离矩阵中临时剥离，摆位后再重建走线？**
   <details>
   <summary>查看参考答案</summary>
   因为一张电路中往往有大量元件共同接入电源轨或地轨（`GND`）。如果在距离矩阵中保留这条高扇出超边，所有接地元器件之间的图距离都会变成 1 或 2，PivotMDS / Stress 求解器会把它们全部拉向同一个中心点，造成严重的“毛球塌缩”。摆位期临时剥离、摆位后再由 `RoutePowerGroundRailNet()` 铺设顶部/底部平直母线并用垂直抽头接入，既能保持主回路舒展，又严格不修改用户网表拓扑。
   </details>

2. **Track B 在对电气域做直流电势 Y 轴软锚定时，为什么要给 `kIsolationBarrier`（变压器/光耦）注入极小虚拟电导，且为何只锚定 Y 轴而不推导 X 轴？**
   <details>
   <summary>查看参考答案</summary>
   第一，存在电气隔离器件时，原边和副边在直流意义上不连通，拉普拉斯矩阵会变成奇异矩阵（$\det(L) = 0$），直接求解会产生 `NaN`；注入极小虚拟电导可以保证矩阵非奇异。第二，在对称 H 桥中点或三相平衡负载中，对称支路电势相等（$\Delta V = 0$），若用其推导 X 坐标会导致对称支路水平塌缩重合，因此只能作为温和的 Y 轴软引力。
   </details>

3. **在 `BuildHvwRsmtWithStaggeredT()` 中，为什么必须通过 `TrySplitCrossJunction()` 把度数 $\ge 4$ 的交汇点拆成错位 3 路 T 节点？**
   <details>
   <summary>查看参考答案</summary>
   在工程电气原理图规范中，两条正交导线呈“十”字相交时，读图者极易混淆它们是“跨越不连通”还是“四路电气相连”。将度数 $\ge 4$ 的交汇点沿母线微移一个 `grid_snap` 步长拆成两个清晰的 3 路 T 节点，可以从几何拓扑上彻底消除这种视觉歧义。
   </details>

4. **`ComputeHybridLayout()` 如何自动决定下方控制区采用 LTR 还是 RTL 流向？为什么开环激励源（如 `Step`/`Pulse`）不直接扔进下方控制区？**
   <details>
   <summary>查看参考答案</summary>
   在 Stage 2–3 中，`AnalyzeCrossDomainAnchorsAndLoop()` 通过 BFS 找出所有从物理采样点可达的闭环驱动节点，计算采样端口平均 X（`mean_sense`）与驱动端口平均 X（`mean_drive`）；若 `mean_sense > mean_drive + 20.0`（典型右采左驱闭环），`ResolveClosedLoopRtlAndUpperBounds()` 会开启 `ctrl_cfg.flow_right_to_left = true`，让下方控制回路从右向左自然回流，大幅减少跨域线长和交叉。而独立开环激励源无内部控制连线，由 `DockOpenLoopExcitations()` 直接无碰撞贴靠到目标物理端口旁（必要时自动水平镜像实现 0 折直连），避免把孤立驱动源拖到遥远的底部走廊。
   </details>
