# 第 08 章：控制框图分层自动排版（Auto Arrange V3）

## 本章你将弄懂什么

当你在一张画布上拖进几十甚至上万个控制模块（如激励源、求和点、增益、积分器、延时器、示波器），并连成错综复杂的反馈闭环时，如何一键把一团乱麻整理成“从左到右信号流清晰、反馈回路顺时针走下方、交叉最少、连线横平竖直且不穿块”的工程图纸？

读完本章，你将彻底掌握 `local_orthogonal_router` 中 **Auto Arrange V3** 分层自动排版引擎的完整流水线：

- **Sugiyama 分层框架的工程直觉**：为什么不能直接套用教科书版 Sugiyama，以及本仓库如何围绕“信号流 + 端口位置 + 反馈语义 + 万级性能”做深度改造。
- **破环与保守反馈翻转**：引擎如何在不误伤前向主干的前提下，自动识别纯反馈链并水平翻转模块，以及如何用延迟感知打分（FAS）打破复杂耦合环。
- **规模自适应分层与虚节点治理**：为什么 `N <= 2000` 用 Gansner Network Simplex、而 `N > 2000` 自动切换拓扑右推，以及共享 `NetKey` 虚节点和高扇出外围总线如何防止“走廊变黑带”。
- **端口感知去交叉与 2020 勘误版 Brandes–Köpf 对齐**：树状数组超边交叉计数、北/南端口代理键、显式迭代栈版 BK 4 趟纵坐标对齐，以及局部排版时的两级固定障碍消重叠。
- **走廊超边直出分轨、RTL 镜像包络与质量门禁**：如何绕开昂贵的全量 A* 求解，在 $O(E \log E)$ 内直出通道折线；如何零侵入地支持右到左（RTL）镜像排布；以及质量回归门禁如何兜底防劣化。

---

## 1. 从生活直觉到 Sugiyama 分层框架

### 1.1 为什么控制框图适合“分层排布”？

把控制系统的信号流想象成一条**多车道装配流水线**：原材料（输入源）从最左侧进入，依次经过若干加工工位（乘法、滤波、PID、被控对象），成品（输出/示波器）从最右侧送出；如果产线末端需要把质检结果送回入口做反馈修正，工人不会把退货逆着传送带硬塞回去，而是沿着产线**下方专设的回流通道**从右向左送回起点。

学术界将这种“把有向图排成有序层级并尽量拉直连线、减少交叉”的经典框架称为 **Sugiyama 框架**，通常拆为四个阶段：

1. **去环（Cycle Removal）**：有向图里可能有反馈闭环，先挑出尽量少的“反馈边”临时反向，把图变成有向无环图（DAG）。
2. **分层（Layering）**：给每个节点分配所在列号（第 0 列、第 1 列……），保证每条正向边都严格从左列指向右列；如果一条边跨越多列，则在中间每一列插入一个隐形的“虚节点（Dummy Node）”占位，相当于为穿层导线预留直通走廊。
3. **层内排序去交叉（Crossing Reduction）**：逐列来回扫描，调整每一列内部模块的上下顺序，尽量让相邻两列之间的连线少打架。
4. **坐标分配（Coordinate Assignment）**：确定每个模块的精确 $(x, y)$ 像素坐标，尽量把主干连线拉成水平直线，同时避免模块重叠。

### 1.2 手工演练一个小闭环例子

假设我们有一个最简单的 4 块负反馈闭环：

- `Step`（激励源）$\to$ `Sum`（求和点）$\to$ `Plant`（被控对象）$\to$ `Scope`（输出）；
- 另有一条反馈路径：`Plant` $\to$ `UnitDelay`（单位延时器，`is_state_or_delay = true`）$\to$ `Sum`。

按本仓库 V3 引擎的视角走一遍：

1. **反馈链识别**：强连通分量（SCC）包含 `{Sum, Plant, UnitDelay}`。其中 `UnitDelay` 的入度为 1、出度为 1，移除它之后剩余子图 `Sum -> Plant` 严格无环！因此引擎判定 `UnitDelay` 是一条无歧义的纯反馈链，自动将其水平镜像翻转（右侧进、左侧出），并标记为反馈链节点，不再参与正向列的分层。
2. **正向分层**：前向主干 `Step -> Sum -> Plant -> Scope` 顺理成章地分到第 `0, 1, 2, 3` 列；`UnitDelay` 则安放在主干下方对应跨度的中间列，形成经典的顺时针回流，且**零反馈虚节点**。
3. **端口对齐与直出布线**：`Step -> Sum -> Plant -> Scope` 经 4 趟 Brandes–Köpf 对齐到同一水平端口 Y 轴，走廊分轨器直接为相邻列生成 0 拐直线或干净的 Z 形通道线，无需启动全局 A*。

### 1.3 V3 引擎总体数据流

```mermaid
flowchart TD
    In["ComputeLayeredLayout() 入口"] --> RtlCheck{"cfg.flow_right_to_left?"}
    RtlCheck -- "是" --> RtlWrap["ComputeLayeredLayoutRtl() 水平镜像包络"]
    RtlWrap --> MainPipe["标准 LTR 主管线"]
    RtlCheck -- "否" --> MainPipe
    MainPipe --> AreaTree["嵌套 Area 森林自底向上递归 LayoutSubgraph()"]
    AreaTree --> WccSplit["弱连通分量 WCC 拆解 + 孤立块沉底"]
    WccSplit --> S1["阶段 1-2: RunComponentLayering() 反馈链/FAS + 分层 + 共享虚节点"]
    S1 --> S2["阶段 3-4: RunComponentOrderingAndPlacement() 去交叉 + 迭代 BK + N/S 补足"]
    S2 --> S3["列宽定界 + 质心锚定 + 2D 货架装箱 + 固定障碍两级避让"]
    S3 --> S4["阶段 5: RouteLayeredCorridors() 走廊 HCG 分轨 + 外围总线"]
    S4 --> Gate["EvaluatePostLayoutQualityAndGate() 质量门禁评估"]
    Gate --> Out["返回 LayoutResult"]
```

---

## 2. 本章文件全览（File Walkthrough）

本章覆盖分层自动排版子系统的全部 **7 个文件**，它们同属纯 C++17 的 L0 核心库（零 Qt 依赖）：

| 文件路径 | 角色定位 | 核心符号 |
| :--- | :--- | :--- |
| `include/localroute/layered_layout.h` | 公开 API 与数据结构契约 | `LayoutPhysicalDomain`, `ElectricalRole`, `BlockLayoutHint`, `EdgeLayoutHint`, `LayoutConfig`, `LayoutQualityMetrics`, `LayoutResult`, `ComputeLayeredLayout()`, `ResolvePartialLayoutAgainstFixedObstacles()` |
| `src/layout_common_internal.h` | 跨排版引擎公共内联小工具 | `NormalizeQuarterTurns()`, `DirUnitVector()`, `IdPairHash` |
| `src/layered_layout_internal.h` | 分层排版内部共享结构体与子模块边界声明 | `ClassifyNorthSouthSide()`, `ComputeNorthSouthClearanceParams()`, `SubNode`, `SubEdge`, `LocalEdge`, `LayeredNode`, `SegEdge`, `ComponentRoutePlan`, `ComponentLayeringResult`, `FlipBlockPinsHorizontal()`, `RunComponentLayering()`, `RunComponentOrderingAndPlacement()`, `RouteLayeredCorridors()` |
| `src/layered_layout.cc` | 总编排器：嵌套 Area、WCC、RTL 镜像与质量门禁 | `LayoutSubgraph()`, `SweepMaxConcurrentTracks()`, `CountOverlappingBlockPairsSweep()`, `ComputeLayeredLayoutRtl()`, `EvaluatePostLayoutQualityAndGate()`, `ComputeLayeredLayout()` |
| `src/layered_layering.cc` | 阶段 1–2：反馈翻转、FAS、分层、高扇出总线与共享虚节点 | `ComputeSccs()`, `DetectPureFeedbackChains()`, `ComputeNetworkSimplexLayers()`, `FlipBlockPinsHorizontal()`, `RunComponentLayering()` |
| `src/layered_placement.cc` | 阶段 3–4：端口代理、交叉优化、迭代 BK 与两级避障 | `FenwickTree`, `ComputePortOrderBias()`, `ComputePortLocalSortKey()`, `RunBrandesKopfPass()`, `RunComponentOrderingAndPlacement()`, `ResolvePartialLayoutAgainstFixedObstacles()` |
| `src/layered_channel_router.cc` | 阶段 5：走廊 HCG 分轨、穿层直通轨与外围总线直出 | `NetSpanItem`, `TrackXCoordinate()`, `AssignCorridorTrackX()`, `AppendOrthoPoint()`, `RouteLayeredCorridors()` |

---

## 3. 核心数据结构与公共契约

### 3.1 `include/localroute/layered_layout.h`

这个公开头文件是所有排版引擎（控制分层、电气无向、混合域、电网单线图）共享的统一入口契约。为了严格向后兼容（ADR-0004 的非破坏性扩展原则），所有 V3、Phase E0–E2 与 Phase S0–S3 新增字段都带有安全默认值：

- **`BlockLayoutHint`**：描述单个模块的语义提示。与分层排版最相关的是：
  - 边界钉死：`pin_to_left_boundary`、`pin_to_right_boundary`（例如子系统的输入/输出端口块）；
  - 锁定与区域：`locked`（锁定块不可移动，自动转为固定障碍物）、`area_id` 与 `parent_area_id`（支持树形嵌套 Area）；
  - 反馈与空间记忆：`is_state_or_delay`（延时/状态块优先作为破环点）、`allow_auto_flip`、`is_flipped`、`has_orig_pos` 与 `orig_center_y`（用于平局保持用户原有上下记忆）；
  - 标签留白与文本宽容度：`label_top_pad` / `label_bottom_pad` / `label_left_pad` / `label_right_pad`、`min_content_width`。
- **`EdgeLayoutHint`**：记录连线标签尺寸 `label_width` / `label_height`（分层走廊定宽只读取 `label_width`），以及供电气引擎使用的 `is_physical`、`physical_domain`、`phase_index`。
- **`LayoutConfig`**：集中控制所有阈值，例如 `base_col_gap = 60.0`、`max_col_gap = 360.0`、`row_gap = 32.0`、`max_total_nodes_budget = 60000`、`global_net_fanout_threshold = 15`、`max_area_nesting_depth = 3`、`target_component_aspect_ratio = 1.6`、`flow_right_to_left = false`、`enable_quality_gate = false`。
- **`LayoutPass`**：每次分层排版只建立一个预算账户。每个可移动块和 Area 代理只进入一个子图，跨层虚节点按实际生成量扣除，所有非连通分量与嵌套层共享上限。超出预算直接返回空布局与 `skipped_due_to_budget`，不交付已算出的部分结果。
- **`LayoutResult`**：除新矩形 `block_rects` 与 `area_rects` 外，还回传被自动翻转模块的 `block_flipped_states` 与镜像后的 `block_updated_pins`，以及直出走廊折线 `layered_routes` 和需要交回 A* 兜底的 `fallback_route_conns`。

### 3.2 `src/layout_common_internal.h` 与 `src/layered_layout_internal.h`

- `src/layout_common_internal.h` 非常精炼，提供三个被分层、电气、混合与 SLD 引擎共同复用的无状态工具：`NormalizeQuarterTurns()`（将任意正负旋转圈数规范化到 `0..3`）、`DirUnitVector()`（把 `kRight/kLeft/kDown/kUp` 转为单位向量）和 `IdPairHash`（用于无序/有序 `(Id, Id)` 哈希键）。
- `src/layered_layout_internal.h` 定义了 `layered_detail` 命名空间内的阶段间数据管道，其中两个内联函数值得特别留意：
  - `ClassifyNorthSouthSide(dirs, pin_y)`：统一判断引脚属于北口（`-1`）、东西口（`0`）还是南口（`+1`）。只有纯南北口或紧贴上下边界（`pin_y <= 0.05` / `pin_y >= 0.95`）的引脚才被归为 N/S，确保分层留白、去交叉排序和走廊布线三阶段口径完全一致。
  - `ComputeNorthSouthClearanceParams(cfg)`：统一计算 `obs_clear`、`pref_stub >= 16.0`、`min_stub >= 8.0` 和 `ns_port_pad >= max(pref_stub, min_stub + obs_clear)`，保证前置分层预留的上下占位一定够后续走廊引出和转弯使用。

---

## 4. 阶段 1–2：破环、保守翻转与规模自适应分层（`src/layered_layering.cc`）

`RunComponentLayering()` 接收单个弱连通分量，完成从“任意有向图”到“带共享虚节点的分层 DAG”的全部拓扑转换。

### 4.1 延迟感知语义打分与保守纯反馈链翻转

在打破有向环之前，引擎先给每条边计算反馈语义分 `fb_score`：

- 起点或终点是状态/延时块（`is_state_or_delay`）：`+6`；
- 起点仅左出或终点仅右入：`+4`；
- 起点或终点已经处于翻转态（`is_flipped`）：`+3`；
- 终点钉在左边界（`pin_to_left_boundary`）：`+2`。

接着，若开启 `cfg.auto_flip_feedback`，调用 `DetectPureFeedbackChains()`：

1. 先调用 `ComputeSccs()`（迭代 Tarjan 算法，避免递归爆栈）找出所有节点数 `> 1` 的强连通分量。
2. 在每个非平凡 SCC 内，寻找由纯 `(1, 1)` 度数节点组成的极大简单路径 $C$（要求节点 `allow_auto_flip == true`、非左右边界块、非 Area 超节点）。
3. **严格无歧义门禁**：把候选路径 $C$ 从 SCC 中临时移除，再检查余图是否**严格无环**。为什么要这么严格？根据 ADR-0004，如果遇到“双闭环共用一个传感器”这种耦合多环，移除其中一条支路后余图仍有环，强行翻转很可能误翻前向核心被控对象；此时宁可保守退回常规同向排布，也不冒险翻错。
4. 只有通过无环校验、且路径语义/端口方向得分显著胜出时，才接受翻转：将链上节点标记为 `is_feedback_chain_node`，调用 `ApplyFlipToNodeEdges()` 更新内部边方向，并在最终阶段通过 `FlipBlockPinsHorizontal()` 对引脚执行与 L1 `TransformBlockPins` 完全等价的水平镜像（`p.x = 1.0 - p.x`、`kLeft <-> kRight` 互换，`kUp/kDown/p.y/p.id` 不变）。

随后对剩余仍存在环的活跃子图执行两步 **FAS（Feedback Arc Set）**：
- 先按 `fb_score` 降序遍历环内有语义分的边，用 `IsReachable()` 确认删掉该边后终点仍可达起点（即确实在环上），将其标记 `reversed = true` 并重算 SCC，直到无非平凡 SCC；
- 若仍有零语义分的纯对称环，最后用迭代三色 DFS（`FasCycleDfsFrame`）按“左边界块优先 $\to$ 零入度优先 $\to$ 出度减入度大优先”的确定性种子顺序翻转回边（back-edge）。

### 4.2 Network Simplex vs 逆拓扑右推（`N <= 2000` 阈值分流）

去环得到正向 DAG 后，如何给每个节点分配列号 `dag_layer`？

- **中小图（`cfg.enable_network_simplex_layering && dag_n <= 2000 && dag_n > 1`）**：调用 `ComputeNetworkSimplexLayers()`，实现 Gansner（1993）经典的 **Network Simplex 最小总边长分层**。核心思想是维护一棵“紧生成树（每条树边跨度恰好为 1）”，不断寻找割值（cut value）为负的树边并用最小松弛的非树边替换，直到所有边长加权和最优。所有左边界钉死节点通过一个虚拟超源以 `10000` 的超高权重钉在第 0 列；同时设置迭代上限 `min(max(64, 4 * V), 4000)` 和零差防循环计数，确保绝不死循环。
- **超大规模图（`dag_n > 2000`）**：Network Simplex 的枢轴交换在万级图上可能出现长尾抖动（见 ADR-0004），因此平滑降级为线性复杂度的 **Kahn 拓扑最长路径分层 + 4 轮 $O(k(V+E))$ 逆拓扑右推启发式**——先按最长路径推出所有节点的基准层，再把非左边界的辅助前驱链向右拉紧到离消费者最近的一列，既保住 `10k` 级别百毫秒耗时，又避免前驱块全堆在第 0 列。

### 4.3 高扇出外围总线与共享 `NetKey` 虚节点

如果一个全局时钟/复位信号从第 0 列扇出到 20 个不同列的模块，传统做法会在中间每列插入 20 个虚节点，把画布撑成一条密密麻麻的“黑带”。`RunComponentLayering()` 用两招治本：

1. **高扇出外围总线**：统计每个 `net_key = (src_block << 32) | src_pin` 的出边扇出数与跨层跨度；当扇出 $\ge$ `cfg.global_net_fanout_threshold`（默认 `15`）且最大跨度 `> 3` 层时，整网剥离出主图虚节点体系，记入 `global_bus_order`，后续统一铺设在画布顶部或底部的水平外围总线上。
2. **共享 `NetKey` 虚节点链**：启用 `cfg.enable_shared_net_dummies` 时，同一 `(src_block, src_pin)` 跨越多个中间层时，在每个中间层**只插入 1 个共享虚节点**（`edge_dummy_lnodes` 记录每条边所经过的虚节点索引），同源多目标共享同一条水平直通轨，直到目标所在列前才分叉。如果累积节点数超过 `budget_limit`（默认 `60000`），立刻置 `skipped_due_to_budget = true` 熔断退出。

---

## 5. 阶段 3–4：端口感知去交叉、迭代 BK 与两级避障（`src/layered_placement.cc`）

`RunComponentOrderingAndPlacement()` 负责确定每一列里模块的上下顺序和精确 Y 坐标。

### 5.1 北/南端口代理与 $O(E \log E)$ 超边交叉计数

很多控制块除了左右东西口，还有顶部（北）和底部（南）使能/复位/触发端口。如果直接按 `pin_y` 排序，多个北口的 `pin_y` 全是 `0.0`，排序键会撞在一起。

为此，`ComputePortOrderBias()` 和 `ComputePortLocalSortKey()` 把 E/W/N/S 四向端口映射到互不冲突的虚拟纵序偏置区间：北口统一落在东西口上方并按 `pin_x` 严格拉开，南口落在东西口下方同样按 `pin_x` 拉开；同时在后续水平对齐阶段，凡 `left_ns_side != 0 || right_ns_side != 0` 的边都不会强行做东西向水平拉直。

在交叉计数与重排上：
- 使用 `FenwickTree`（树状数组）在 $O(E \log E)$ 内按唯一 `(left_lnode, left_port_key, net_key)` 统计二分图逆序对（近似超边交叉数）；
- 交替执行左向右与右向左中位数/重心扫描；当平局且启用 `cfg.preserve_mental_map_ties` 时，用 `QuantizeSortKey(orig_center_y, 1e3)` 优先沿用用户原有的上下次序，保护空间记忆；
- 当 `real_node_count > 2000` 时，扫描轮数自动封顶至 `<= 4` 轮并跳过平方级相邻交换，守住万级性能红线。

### 5.2 2020 勘误版迭代 Brandes–Köpf（`RunBrandesKopfPass()`）

确定列内顺序后，要把同一条主干链上的模块尽量拉平到同一水平高度。引擎实现了 Brandes–Walter–Zink（2020 勘误版）Alg. 3a + Alg. 3b，并融合了三项关键工程改进：

1. **Rüegg（GD 2015）`inner_shift` 端口精确对齐**：传统 BK 对齐的是节点中心，遇到高矮不一的模块时端口依然错位。代码在建立垂直对齐链时累算 `inner_shift[v] = inner_shift[u] + pass_port_off(u, se.left_pin_y) - pass_port_off(v, se.right_pin_y)`，直接把相连的两个端口对齐到同一像素 Y 线。
2. **显式迭代栈 `place_block_iter`**：Windows 默认线程栈只有 1 MB，万级图下经典递归 `place_block` 极易栈溢出。代码用 `std::vector<PlaceFrame> place_stack` 改写为显式迭代，并在 Phase 2 严格分离“块内基线计算（Alg. 3a）”与“类别 DAG 逆拓扑 `shift` 传播（Alg. 3b，外加最多 6 轮有界松弛防残余交叉成环）”，彻底消除原版 2001 论文中的跨类别嵌套重叠 Bug。
3. **四向平衡 + 多扇出偏向 + Post-BK N/S 补足**：分别跑 UL/UR/DL/DR 四趟对齐并取中间两值的平均（平衡取中值）；对非虚节点的多扇出边优先偏向最高目标端口以减少十字四叉分线；最后执行一趟 $O(V+E)$ 的 Post-BK 扫描，为邻层 N/S 进出边在不拉歪远距水平锚定块的前提下补足 `pref_stub` 垂直引出净空。

四向平衡可能留下近乎水平的小台阶。反馈链就位后，`AlignShortJogs()` 在不改变分量上下边界和列内间距约束的前提下试移真实节点，虚节点只作锚点。排查时先比较端口和虚通道的 Y 坐标，不要直接删除折点，否则会形成斜线或脱离端口。详见[自动排版规格](../specs/auto_arrange_spec.md)。

### 5.3 局部排版的固定障碍两级避让（`ResolvePartialLayoutAgainstFixedObstacles()`）

当用户只框选画布中的一部分模块触发“局部自动排版”时，未选中的模块与外部 `Area` 必须纹丝不动（ADR-0003 最小扰动原则）。`ResolvePartialLayoutAgainstFixedObstacles()` 提供两级策略：

- **Tier 1（刚性平移保对齐）**：如果排好版的局部子图与固定障碍物发生碰撞，在局部半径内按位移平方和递增搜索最近的无碰撞整体平移向量 `(dx, dy)`；一旦命中，同步平移 `block_rects` 和 `layered_routes`，100% 保留列对齐与直出走线，返回 `true`。
- **Tier 2（密集围困逐块消重叠）**：若周围障碍物太密导致整体放不下，则清空 `layered_routes` 交回路由器兜底，保持全部固定障碍物绝对静止，按确定性扫描顺序为每个选中模块就近找空位（支持跨越小于块宽的固定障碍窄缝），返回 `false`。

---

排查局部排版时，请区分“矩形放得下”与“外连线能布通”。前者由上述两级避让负责，后者由 `ApplyLayeredLayoutAndFallback` 校验。若后者失败，`RetryBoundaryPlacement` 同步移动模块、直出线和跟随注释，再重试提交。两端被夹且没有安全候选时，应看到提示而不是多出一条撤销记录。

## 6. 阶段 5：走廊超边分轨与直出（`src/layered_channel_router.cc`）

为什么 Auto Arrange V3 能在 10,000 模块规模下跑到 ~175 ms？核心秘密就在 `RouteLayeredCorridors()`：对于绝大多数规整的相邻列 DAG 连线、穿层共享虚节点连线以及外围全局总线，走廊本身已经是无障碍矩形通道，完全不需要启动重型 A* 搜索，只需给每条 `net_key` 分配一根不打架的竖直轨道 `track_x` 即可直出折线！

```mermaid
flowchart LR
    Col["Post-Snap 实际列边界 col_l / col_r"] --> Band["统计同列实块 Y 区间 col_bands"]
    Band --> Dummy["校验穿层虚节点安全 Y (避让 obs_buf)"]
    Dummy --> Cluster["按 Y 重叠将走廊内 NetSpanItem 划簇"]
    Cluster --> SizeCheck{"簇内网数 C <= 128?"}
    SizeCheck -- "是" --> Hcg["构建水平约束图 HCG + Kahn 拓扑排序"]
    Hcg --> TightCheck{"单轨距 < 4.0 px?"}
    TightCheck -- "是且着色更少" --> Color["降级为方向感知 O(C log C) 区间着色"]
    TightCheck -- "否" --> Emit["TrackXCoordinate() 映射 X 并直出正交折线"]
    SizeCheck -- "否 (大图)" --> Color
    Color --> Emit
    Emit --> Fallback["自环/跨Area/不可直出边并入 fallback_out"]
```

核心函数 `AssignCorridorTrackX()` 的设计非常精妙：

1. **端坐标去重（`kCrossEps = 1e-3`）**：先对每条网的 `left_ys` / `right_ys` 排序并原地去重，避免 1 对 $K$ 同源扇出在计算交叉代价时把 1 次物理交叉误计成 $K$ 次。
2. **中小型簇（`C <= 128`）使用水平约束图（HCG）**：对于 Y 区间重叠的任意两条网 $a, b$，分别比较“$a$ 在 $b$ 左边”产生的交叉数 $c_{ab}$ 和“$b$ 在 $a$ 左边”产生的交叉数 $c_{ba}$（用 `CountSortedInRange()` 二分计数），按净优势建有向约束边并做 Kahn 拓扑排序（遇环时按 `out_weight - in_weight` 破环并同步扣减未放置前驱的 `out_weight`），随后贪心分配最早且不与已有区间冲突的轨号。如果狭缝里 HCG 传递链导致单轨距 `< 4.0 px`（`kMinHcgTrackSpacing`），且区间着色能用更少轨数，则自动压缩回退。
3. **超大簇（`C > 128`）自动切换 $O(C \log C)$ 方向感知区间着色**：根据整簇边整体偏向下行还是上行（`dir_score > 0`），用最大堆或最小堆做扫描线区间着色，严格守住万级时间复杂度。
4. **邻层 N/S 共干线与精准端点铁律**：所有折线起止点直接使用 `PinPosition(rect, updated_pin)`，**严禁对首尾端点做 `grid_snap`**（否则会偏离真实引脚中心）；所有直出路线随后仍须在调用侧经 `ApplyLayeredRoutesBatch()` + `ValidateAndSimplifyRoute()` 逐条复验，任何未通过者自动并入 `fallback_route_conns` 由 `AutoRouteConnectors()` 兜底，绝不绕过零穿块红线。

---

## 7. 总编排、嵌套 Area、RTL 镜像与质量门禁（`src/layered_layout.cc`）

`ComputeLayeredLayout()` 把上述全部子模块串成一套高鲁棒的顶层编排器：

### 7.1 嵌套 Area 森林与 2D 货架装箱（`LayoutSubgraph()`）

- **有限深度树形嵌套 Area（`max_area_nesting_depth = 3`）**：依据 `area_parent_map` 识别严格包含关系的父子 `Area` 树，**自底向上**先对最内层 `Area` 调用 `LayoutSubgraph()` 排布并算出紧凑包围盒，将其封装为一个 `is_supernode = true` 的超节点（`MakeAreaSubNode()`）参与父层排布；顶层落位后再**自顶向下**把世界偏移加回内层模块，还原所有层级坐标。
- **动态走廊定宽（`SweepMaxConcurrentTracks()`）**：相邻列之间先用扫描线算出最大并发不同 `NetKey` 轨数，结合 `EdgeLayoutHint::label_width` 与 `corridor_end_clearance` 动态确定列间距（夹在 `[base_col_gap, max_col_gap]` 之间）。
- **WCC 多分量 2D 货架装箱**：多节点弱连通分量超过 2 个且单列总高超出 `cfg.target_component_aspect_ratio`（默认 `1.6`）时，自动启用行优先 2D 货架装箱把多个孤立子系统收拢成均衡的横向矩形；孤立无连线块统一沉底按紧凑网格排列；整体通过原质心锚定防止画布剧烈漂移。

### 7.2 零侵入 RTL 水平镜像包络（`ComputeLayeredLayoutRtl()`）

在混合域闭环（第 09 章）中，当上方物理回路右侧采样、左侧驱动时，下方控制回路如果从右向左（RTL）流动，跨域连线会短得多。如何给整套 V3 分层引擎加上 RTL 能力而不重写上千行方向逻辑？

`ComputeLayeredLayoutRtl()` 采用了一个极其优雅的**坐标镜像包络（Mirror Wrapper）**：

1. **预处理镜像**：把所有模块矩形沿 $X = 0$ 水平镜像（`l' = -r, r' = -l`），对调 `pin_to_left_boundary` 与 `pin_to_right_boundary`、对调 `label_left_pad` 与 `label_right_pad`；记录每个可翻转模块是否需要为 RTL 翻转（`want_flip`），并将不可翻转模块的引脚预先水平镜像。
2. **复用原版 LTR 引擎**：将 `m_cfg.flow_right_to_left = false`，直接递归调用标准 `ComputeLayeredLayout()`。
3. **后处理还原与异或（XOR）翻转合并**：把输出的 `block_rects`、`area_rects` 和 `layered_routes` 的 X 坐标再次取反还原回真实世界；最后对比 `want_flip` 与内部反馈检测产出的 `inner_flipped`——当 `want_f != inner_f`（异或为真）时，才对原模块输出翻转态与镜像引脚。两次翻转自动抵消，既支持 RTL 主干、又天然兼容 RTL 内部的子反馈环！

### 7.3 质量回归门禁（`EvaluatePostLayoutQualityAndGate()`）

当用户开启 `cfg.enable_quality_gate = true` 时，引擎会在排版前后分别统计四项指标（`LayoutQualityMetrics`）：

$$\text{Score} = 10000 \times \text{overlapping\_pairs} + 200 \times \text{crossings} + 30 \times \text{bends} + 0.1 \times \text{wire\_length}$$

其中重叠块对数通过 $O(N \log N)$ 扫描线函数 `CountOverlappingBlockPairsSweep()` 高效统计。如果原图本身已经零重叠、新布局也零重叠，但综合代价没有至少降低 `5%`（即 `s_after >= s_before * 0.95`），门禁会置 `skipped_by_quality_gate = true` 并清空改动，防止把用户精心手排好的图纸越排越差。

---

## 8. 常见边界条件与踩坑提示

1. **首尾端点严禁 `grid_snap`**：走廊布线生成的折线中间拐点可以吸附到对齐坐标，但首尾点必须精确等于 `PinPosition(rect, updated_pin)`，否则会在 `ValidateAndSimplifyRoute()` 处因端点错位而被整条拒收退回 A*。
2. **绝对禁止在 `std::sort` 比较器里写浮点 `epsilon`**：例如 `a - b < -1e-6` 会破坏 Strict Weak Ordering，在 MSVC Debug 或大数据集下直接触发崩溃或死循环。`src/layered_placement.cc` 通过 `QuantizeSortKey(v, 1e3)` 将浮点坐标先量化为离散网格值再做严格 `<` 比较，这是值得效仿的标准写法。
3. **翻转门禁宁缺毋滥**：不要为了“多翻几个块”而放宽 `DetectPureFeedbackChains()` 的“移除链后 SCC 余图严格无环”条件，否则双闭环耦合系统里前向主干块被翻反后，整张控制图的可读性会瞬间崩塌。
4. **嵌套 Area 超过深度上限或部分交叠**：当 `Area` 嵌套深度超过 `max_area_nesting_depth`（默认 `3`）时超深叶层会被折叠；若两个 `Area` 仅部分交叠而非严格包含，会自动降级为扁平排布以防包围盒互相吞噬。

---

## 本章小结

Auto Arrange V3 用四个高度内聚的纯 C++17 模块把经典的 Sugiyama 框架升级成了可支撑 10,000+ 控制模块的工业级排版引擎：`layered_layering.cc` 负责语义破环、保守反馈翻转与规模自适应分层（`N <= 2000` 用 Network Simplex、`N > 2000` 用拓扑右推）；`layered_placement.cc` 用北/南端口代理、树状数组超边去交叉和显式迭代栈 2020 勘误版 BK 实现像素级端口拉直；`layered_channel_router.cc` 用 HCG 与方向感知区间着色在走廊内直出零碰撞折线；`layered_layout.cc` 则用嵌套 Area、WCC 货架装箱、RTL 镜像包络和质量门禁完成全局收口。

---

## 动手验证

在仓库根目录下构建并运行 L0 分层排版专项测试与 10k 基准：

```bash
# 编译并运行 L0 单元测试（含 tests/local_router_layered_test.cc 中的 26 项分层排版回归）
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target test_unit bench_large_scale -j
./out-Release/test_unit
```

你也可以直接阅读 `tests/local_router_layered_test.cc` 中的用例，观察纯反馈链自动翻转、Network Simplex 最小边长、嵌套 Area、RTL 镜像以及质量回归门禁的输入构造与断言口径。

---

## 自测问题

1. **为什么 `ComputeLayeredLayout()` 在 `dag_n <= 2000` 时使用 `ComputeNetworkSimplexLayers()`，而在 `dag_n > 2000` 时切换为最长路径 + 逆拓扑右推？**
   <details>
   <summary>查看参考答案</summary>
   Network Simplex 能够求得全局总边长最优的分层结果，但在超大规模图（如 10,000 节点）上枢轴交换可能产生不稳定的长尾耗时。因此在 `dag_n > 2000` 时平滑降级为 $O(k(V+E))$ 线性复杂度的最长路径 + 4 轮逆拓扑右推，既能把辅助前驱链右拉贴近消费者，又能把万级全流程端到端耗时稳固控制在百毫秒量级。
   </details>

2. **`DetectPureFeedbackChains()` 为什么要求“移除候选链后，SCC 剩余子图必须严格无环”？**
   <details>
   <summary>查看参考答案</summary>
   这是为了防范双闭环共用传感器等耦合多环场景下的误翻转。如果移除一条 `(1, 1)` 链后余图仍然有环，说明无法仅凭局部拓扑唯一判定哪条支路是真正的“纯反馈链”，强行翻转可能把前向核心块翻反。满足严格无环门禁时，反馈语义清晰无歧义，才能安全镜像翻转并零虚节点排布于主干下方。
   </details>

3. **`RunBrandesKopfPass()` 相比 2001 年原始 Brandes–Köpf 算法做了哪两项关键工程改进？**
   <details>
   <summary>查看参考答案</summary>
   第一，采用 Brandes–Walter–Zink（2020 勘误版）Alg. 3a + Alg. 3b 分离块内基线与类别 DAG 逆拓扑 `shift` 传播，并叠加 Rüegg（GD 2015）`inner_shift` 实现端口级而非节点中心级拉直；第二，将 `place_block` 改写为基于 `std::vector<PlaceFrame>` 的显式迭代栈（`place_block_iter`），彻底避免 Windows 1 MB 默认线程栈在 10k 规模图下的深层递归栈溢出。
   </details>

4. **`ComputeLayeredLayoutRtl()` 是如何做到几乎零重复代码就支持右到左（RTL）排版，且同时兼容内部反馈链翻转的？**
   <details>
   <summary>查看参考答案</summary>
   它在入口将所有模块的矩形、左右边界提示和左右标签留白沿 $X=0$ 做水平镜像，然后关闭 `flow_right_to_left` 直接复用标准 LTR 的 `ComputeLayeredLayout()`，返回后再把所有矩形与折线 X 坐标取反还原；对于模块翻转态，将外层 `want_flip_for_rtl` 与内层产出的 `inner_flipped` 做异或（`want_f != inner_f`），两次翻转自动抵消，从而天然兼容 RTL 内部的子反馈环。
   </details>
