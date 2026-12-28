# 第 10 章：电力系统单线图（SLD）与线状母线排版（Track C）

## 本章你将弄懂什么

上一章的 Track A 和 Track B 解决了电力电子电路（如 Boost、H 桥）与一般无向物理图的自动排版。但如果你面对的是一张**电力系统单线图（Single-Line Diagram, SLD）**——比如 IEEE 9 节点输电网、3/2 接线超高压变电站，或者包含 3,000–5,000 个模块的多电压等级省级电网——核心主角不再是点状器件，而是**可以伸缩长短、自由滑动引脚的线状母线（Busbar）**！

读完本章，你将系统掌握 **Track C** 母线中心分级排版引擎的全部设计：

- **电网单线图与母线的零基础直觉**：什么是 SLD？为什么母线必须作为“可伸缩、带滑动端口的一维导电轨”来建模，而不是普通固定大小的矩形块？
- **Track C 三态分级调度**：`TryPlaceBusbarSldTrackC()` 如何在同一入口下统一覆盖 **Mode 1（环网精排）**、**Mode 2（变电站双母线与 3/2 间隔）** 与 **Mode 3（3k–5k 省级电网多级布局）**。
- **Mode 1 环网正交网格精排**：Tarjan 双连通分量（BCC）提取主环骨架、共线输电链展开、对称立柱对齐与辐射子树外置。
- **Mode 2 变电站主接线精排**：双母线平行主轨锁定、断路器串联间隔列齐、3/2 接线 T 接出线、跨站极性自动翻转与外翼方位排序。
- **Mode 3 省网级多级粗化与 Dig-CoLa 展开**：按厂站/电压等级多级粗化、去二次弓形 PivotMDS + Dig-CoLa 电压带投影、均宽离散列槽对齐与通道密度自适应加宽。
- **Stage C3 母线终局精修（`src/busbar_sld_pins.cc`）**：母线横/竖朝向全局决策、自适应伸缩与定长有界重投影，以及如何让馈线实现 **0 折垂直直出**。

---

## 1. 零基础理解电力系统单线图（SLD）与母线

### 1.1 用地铁换乘站理解“母线”与“单线图”

电力系统实际传输的是三相交流电（A/B/C 三根导线），但如果把三根线全画在省网图纸上，画面会瞬间爆炸。电力工程师发明了**单线图（SLD）**：用**一根线代表整回三相线路**，用标准矢量符号代表发电机（SG）、变压器（双圆环）、断路器（小方框/叉号）和负荷（倒三角箭头）。

而在单线图里，**母线（Busbar）**就像一座**地铁换乘站的长条站台**：
- 它是变电站里所有进线、出线、变压器和发电机的公共汇流排；
- 站台不是一个死板的小方块——挂接的线路越多，站台就需要**动态拉长**（`allow_busbar_resize`）；
- 每条线路接入站台的闸机口也不是写死的，而是可以沿着站台边缘**自由滑动**（`allow_busbar_pin_slide`），精确对齐到对端元件的中心，让导线以 **0 拐角直线**垂直进出站台！

### 1.2 手工演练：IEEE 9 节点电网单线图

想象经典的 IEEE 9 节点系统（`Bus1`–`Bus9`）：

- 核心是一个由 6 条输电线围成的六母线环网：`Bus7 - Line7_8 - Bus8 - Line8_9 - Bus9 - Line6_9 - Bus6 - Line4_6 - Bus4 - Line4_5 - Bus5 - Line5_7 - Bus7`。
- `Bus7` 和 `Bus9` 分别经变压器接出 `Bus2-SM_2` 和 `Bus3-SM_3`；`Bus4` 向下挂出 `T1-Bus1-SM_1` 与三相短路故障支路；`Bus5/6/8` 各自外挂负荷 `Load_1/2/3`。

当这些元件凌乱堆在画布上时，Track C 会按四阶段（C0–C3）把它理顺：

1. **C0 拓扑分解**：收缩串联二端元件（输电线/变压器）成母线间链边，用 Tarjan BCC 分离出中心主环与外挂辐射子树。
2. **C1 骨架落位（Mode 1）**：把主环映射到规整的二维正交整数网格——顶部 `Bus2 - T2 - Bus7 - Line7_8 - Bus8 - Line8_9 - Bus9 - T3 - Bus3` 共线成一条笔直横梁，左右两侧 `Bus5/Bus6` 对称成双立柱，底部 `Bus4` 居中收口。
3. **C2 朝向决策与子树外挂**：`Bus7/8/9/2/3` 主要受水平主干牵引，自动设为**竖向母线**（左右直出）；`Bus4/5/6/1` 主要受垂直馈线牵引，设为**横向母线**（上下直出）；各辐射子树背离主环质心向外展开。
4. **C3 伸缩与滑动端口**：根据相连支路对端坐标动态伸缩每根母线长度，滑动引脚精准对准每个元件出口，最后复用第 09 章的 `RouteElectricalNetsAndValidate()`，整张图呈现横平竖直、0 重叠、馈线 0 折直出的专业调度图效果。

### 1.3 Track C 总体调度流图

```mermaid
flowchart TD
    In["ComputeElectricalLayout() 检测到显式母线"] --> Entry["TryPlaceBusbarSldTrackC()"]
    Entry --> Scale{"busbar_set.size() > sld_exact_grid_max_buses (80) 或 movable > 400?"}
    Scale -- "是 (省网千级)" --> M3["Mode 3: LayoutProvincialGridMode3()"]
    M3 --> M3L1["L1 多级粗化 (厂站/电压/社区)"]
    M3L1 --> M3L2["L2 PlaceSupernodesDigColaAndRows() Dig-CoLa + 列槽对齐"]
    M3L2 --> M3L3["L3 区内精排 (递归调用 LayoutSingleComponent)"]
    Scale -- "否 (中小型)" --> Comp["按连通分量循环调用 LayoutSingleComponent()"]
    Comp --> BayCheck{"TryDetectSubstationBayCluster() 命中双母线/3-2 间隔?"}
    BayCheck -- "是 (变电站)" --> M2["Mode 2: TryLayoutSubstationBayMode2() 平行双轨 + 间隔列齐"]
    BayCheck -- "否 (环网/辐射)" --> M1["Mode 1: Tarjan BCC 环网正交网格 + 链展开 + 辐射子树"]
    M1 --> C3["Stage C3: SolveBusbarResizingAndPins() + ResolveComponentOverlapsAndReprojectBuses()"]
    M2 --> C3
    M3L3 --> C3
    C3 --> Fin["FinalizeSldOutputs() 回写矩形/旋转态/滑动引脚"]
```

---

## 2. 本章文件全览（File Walkthrough）

本章覆盖 Track C 电网单线图引擎的全部 **6 个文件**：

| 文件路径 | 角色定位 | 核心符号 |
| :--- | :--- | :--- |
| `src/busbar_sld_layout.h` | Track C 对外唯一边界入口（供 `electrical_layout.cc` 调用） | `TryPlaceBusbarSldTrackC()` |
| `src/busbar_sld_internal.h` | Track C 内部共享数据结构、安全几何原语与子模块契约 | `kTrackCExactGridMaxNodes` (`400`), `IncidentEdge`, `PinSlot`, `BayTapFeeder`, `SubstationBay`, `SubstationBusRadial`, `SubstationBayCluster`, `SanitizeRect()`, `SnapCoord()` |
| `src/busbar_sld_layout.cc` | Track C 总调度器 + Mode 3 省网多级引擎（3k–5k 规模） | `SuperEdge`, `GridAssignment`, `PlaceSupernodesDigColaAndRows()`, `LayoutProvincialGridMode3()`, `FinalizeSldOutputs()`, `TryPlaceBusbarSldTrackC()` |
| `src/busbar_sld_ring_grid.cc` | Mode 1 常规输配电网（IEEE 9–300）环网正交精排与单分量调度 | `ChainSegment`, `LayoutSingleComponent()` |
| `src/busbar_sld_substation.cc` | Mode 2 变电站双母线与 3/2 间隔精排 + 公共消重叠重投影 | `OrderRadialsAlongMainRail()`, `TryDetectSubstationBayCluster()`, `TryLayoutSubstationBayMode2()`, `HasPaddedRectOverlap()`, `ResolveComponentOverlapsAndReprojectBuses()` |
| `src/busbar_sld_pins.cc` | Stage C3 朝向选择、母线动态伸缩、1D 间距约束与滑动端口分配 | `EnforceMinSpacing1D()`, `EnforceBoundedMinSpacing1D()`, `IsQuarterTurnAllowed()`, `ChooseBusbarQuarterTurn()`, `ChooseBestQuarterTurns()`, `ApplyBlockOrientation()`, `OrientedDims()`, `SolveBusbarResizingAndPins()` |

---

## 3. Mode 1：中小型环网正交精排（`src/busbar_sld_ring_grid.cc`）

当连通分量规模在精确网格阈值内（`N_bus <= cfg.sld_exact_grid_max_buses` 且总节点数 `<= kTrackCExactGridMaxNodes` 即 `400`）时，`TryPlaceBusbarSldTrackC()` 按连通分量调用 `LayoutSingleComponent()`。该函数首先尝试调用 Mode 2 变电站检测（`TryLayoutSubstationBayMode2()`）；若不是变电站双母线主接线，则执行 Mode 1 环网正交精排：

1. **母线间链边收缩（`ChainSegment`）**：识别串联在两根母线之间的纯二端元件链（如输电线、双绕组变压器、断路器），将其收缩为带元件长度权重的超边 `ChainSegment`，构成精简的母线骨架图。
2. **Tarjan 双连通分量（BCC）与主环提取**：在母线骨架图上运行 Tarjan BCC，将全图拆成**主环骨架**与**单割点挂载的辐射子树**。提取最长外围主环并映射到二维正交整数网格 `(gx, gy)`。
3. **共线链与对称立柱对齐**：
   - 将主环顶边/底边连续串联的多段输电链锁定在同一 `gy` 行均匀铺开；
   - 对左右并行下降支路锁定对称列 `gx` 与同层 `gy`；
   - 将每个 `ChainSegment` 中的中间元件沿两端母线连线等距展开，自动按连线轴向赋予水平（`qt = 0`）或垂直（`qt = 1`）姿态；当串联链路沿平行于母线主轴方向行进（横向链路端接横向母线，或纵向链路两端均为竖向母线）时，向环心垂直偏移进走廊通道并预留行列间距，让严格从母线长边引出的连接以干净 1 折 L 型接入而不再绕出 3 折回钩压盖母线标签或端头斜线。
4. **母线横/竖朝向全局决策与辐射子树外置**：
   - 对每根未锁定朝向的母线统计主干链边的水平权重 $W_h$ 与垂直权重 $W_v$（等权 `1.0` 比较，$W_h > W_v$ 设为竖向母线，$W_v \ge W_h$ 按电力单线图惯例默认设为横向母线）：
   - 计算主环几何质心，将每根母线外挂的辐射子树沿背离质心、垂直母线主轴的空白侧做 1D 无重叠展开，三相分相故障支路（如 `Fault_A/B/C`）保持等距并行列。

---

## 4. Mode 2：变电站双母线与 3/2 间隔精排（`src/busbar_sld_substation.cc`）

在超高压变电站中，最典型的主接线是**双母线接线**和**一个半断路器（3/2）接线**：上下两条平行主母线之间跨接若干垂直平行的断路器串联间隔（Bay），每条间隔中间 T 接出线到主变或输电线路。

### 4.1 变电站结构识别（`TryDetectSubstationBayCluster()`）

检测是否存在共享同一对同电压等级主母线 `(bus_top, bus_bot)` 且之间存在 `>= 2` 条并行串联开关间隔（含 `kBreakerSwitch` 或 `2–7` 个串联元件，允许串联 `kIsolationBarrier` 变压器/隔离器，严格拒绝输电线/电源/负荷/接地/故障支路），或母联/分段开关连接同电压双母线。命中后组装为 `SubstationBayCluster`（含 `bays`、`top_bus_radials`、`bot_bus_radials`）。

### 4.2 平行双轨与间隔列齐（`TryLayoutSubstationBayMode2()`）

1. **平行双轨与间隔列中心对齐**：锁定 `bus_top` 和 `bus_bot` 为水平平行轨（`qt = 0`），轨距由最长断路器串联间隔高度加余量决定；各 `SubstationBay` 从左到右按列等距排布（母联开关居中），每列内的串联断路器与主母线上下直挂的本地径向元件（SG、负荷）共同对齐到同一 `col_x`，让上下对侧引脚在母线上视觉合并为单焊点并实现 0 折垂直串联。
2. **T 接出线与外翼排序（`OrderRadialsAlongMainRail()`）**：3/2 接线的中间 `BayTapFeeder` 交错或按外部方向引出；在 Mode 3 省网嵌套调用下，主母线上带有跨站外联（`external_deg`）的支路被放到左右空闲外翼，依据宏观跨站方向向量 `external_peer_dir` 将向左外联排左翼、向右外联排右翼，显著降低跨站走线交叉。
3. **极性自动翻转**：当全站非主母线器件允许自由旋转、且外部跨站引力把原 `bus_top` 拉向下方时，自动翻转 `bus_top` / `bus_bot` 上下极性并同步反转间隔内串联顺序与 T 接位置，避免整座变电站所有跨站线全部交叉倒挂。
4. **公共消重叠与母线重投影（`ResolveComponentOverlapsAndReprojectBuses()`）**：Mode 1 和 Mode 2 共同复用此函数——先通过 `HasPaddedRectOverlap()` 检测是否需要触发 2D-VPSC，若发生位置移动则立即重新投影受影响母线的滑动引脚（对 Mode 2 主母线传入 `clamp_unaligned_face = false` 以保留外侧来线朝向）。

---

## 5. Mode 3：省网 3k–5k 级多级粗化与 Dig-CoLa 展开（`src/busbar_sld_layout.cc`）

当母线数超过 `cfg.sld_exact_grid_max_buses`（默认 `80`）或总节点数超过 `kTrackCExactGridMaxNodes`（`400`）时，`TryPlaceBusbarSldTrackC()` 自动切换至 `LayoutProvincialGridMode3()`，以三层架构将 5,000 节点省网压进 `400 ms` 内且保证 0 重叠：

### 5.1 L1 宏观粗化（厂站与电压分区）

优先按显式 `BlockLayoutHint::substation_group_id` 分组；对未标注厂站的散落节点，按 `voltage_level_kv` 结合图连通/社区聚类聚合为超节点（每座厂站一个超节点），并在超节点之间汇总跨站联络边 `SuperEdge`。

### 5.2 L2 区域宏观展开（`PlaceSupernodesDigColaAndRows()`）

这是省网视觉质量最核心的一步，直接复用了第 09 章 `src/electrical_placement_solvers.cc` 的两大通用求解器：

1. **去二次弓形 PivotMDS + Dig-CoLa 电压带投影**：调用 `ComputePivotMdsInit(..., avoid_quadratic_bow = true)` 消除宽省网的 U 型弯曲；如果存在多电压等级（如 500 kV / 220 kV / 110 kV），构建 `PivotStressBandConstraints` 传入 `RunPivotStressIterations()`，在每轮应力迭代内把不同电压等级的厂站投影到由高到低的 Y 轴电压带区间中（单电压图自然退化为无约束 2D PivotMDS + Stress）。
2. **去趋势纵向序与列桶分排**：在各电压带内对自由垂向坐标执行 $\{1, cx, cx^2\}$ 二次去趋势并融合跨带净牵引得到带内序 `eta`，在 `[0.55, 2.05]` 宽高比约束下评估最优列数 `C`，结合 3 轮双向带内 2-opt 交换把厂站分配到整齐的矩阵行中（`GridAssignment`）。
3. **离散列槽格点对齐与通道自适应加宽**：满员行直接 1:1 映射均宽列槽 `col_center[0..C-1]`，局部缺口行用带步长限制的单调动态规划（DP）匹配最优空槽，异构超大厂站回退全行 1D-VPSC；随后用区间扫描统计每条横向和纵向通道的最大并发跨站连线深度（`max_cut` / `max_v_cut`），按拥挤度自适应加宽走廊间距（带 `W/H >= 0.55` 护栏防过瘦），多孤岛分量经 `PackComponentBoxes2DShelf()` 收拢。

### 5.3 L3 区内精排与全局 VPSC 终检

- 先在 L2 前对各厂站预跑一次 `LayoutSingleComponent()` 测得真实紧凑包围盒；
- L2 落位后再将每座厂站指向邻居厂站的真实宏观方向 `external_peer_dir` 回传给 Mode 2 触发极性与侧翼方位微调，并按真实跨站来线方向重投影所有受影响母线的滑动引脚；
- 最后执行全局 2D-VPSC 与固定障碍检查（`ResolvePartialLayoutAgainstFixedObstacles()`），一旦任何块被推离原位，立即调用 `reproject_affected_busbars` 同步修正相邻母线引脚，最后由 `FinalizeSldOutputs()` 统一输出。

---

## 6. Stage C3：朝向选择、母线伸缩与滑动端口分配（`src/busbar_sld_pins.cc`）

无论前面走的是 Mode 1、Mode 2 还是 Mode 3，最终都要汇入 `src/busbar_sld_pins.cc` 完成母线与元件的精密端口对接。

### 6.1 朝向约束与引脚变换工具

- `IsQuarterTurnAllowed()` 与 `ResolveAllowedQuarterTurn()`：严格核对 `orientation_locked`、`auto_rotate_physical_components` 与 `allowed_orientations_mask`，绝不越权旋转被用户锁定的器件；
- `ChooseBusbarQuarterTurn()` 与 `IsBusbarVerticalAtQt()`：根据 `prefer_vertical` 与初始宽高比决定母线应取横置还是竖置；
- `ChooseBestQuarterTurns()`：对普通元件枚举所有合法 90° 旋转态，按“各引脚出线单位向量 `DirUnitVector()` 与指向对端方向的点积最大化”自动选出最顺手、零绕背的朝向；
- `ApplyBlockOrientation()` 与 `OrientedDims()`：统一调用 `electrical_detail::ApplyPhysicalPose()` 更新工作副本引脚并计算旋转后的真实宽高。

### 6.2 母线动态伸缩与滑动端口算法（`SolveBusbarResizingAndPins()`）

这是让母线呈现“自动伸缩 + 0 折垂直出线”的核心函数：

1. **投影收集与长边分配**：遍历母线上每个已连接引脚的对端位置，将其投影到母线主轴上得到理想坐标 `t_ideal`，同时记录对端位于母线的哪一侧（`side0_slots` 为上/左侧，`side1_slots` 为下/右侧）。
   - 若开启 `clamp_unaligned_face`，对侧向共线邻近节点限制偏置不超过 `spacing`，防止母线被同行远邻无限制拉长；
   - 严格遵循电力单线图规范：**所有引脚仅允许挂接在母线两条长边（水平母线 `kUp/kDown`，竖向母线 `kLeft/kRight`），禁止轴向端头直插**；同轴共线邻居自动分配到引脚较少的一侧长边，并对称居中展开。
2. **1D 最小间距约束（分可伸缩 vs 定长两种模式）**：
   - **可伸缩母线（`can_resize == true`）**：两侧分别按 `OrderedDoubleLess(t_ideal)` + 相序 `phase` + `peer_block` + `pin_id` 确定性排序，调用 `EnforceMinSpacing1D()`（内部直接复用 `Solve1DVpsc()`）对称推开间距小于 `spacing`（默认 `24.0 px`）的相邻引脚；随后按 `[min_t - end_margin, max_t + end_margin]`（且不低于 `min_busbar_span`，默认 `56.0 px`）更新母线矩形长度，保持母线厚度恒定。
   - **定长母线有界重投影（`can_resize == false`）**：在 `[inner_lo, inner_hi]` 范围内优先把单邻边直连、邻近母线侧面的本地 1 跳对齐引脚（`is_local_aligned`）锚定在原 `t_ideal` 不动，把其他跨站弹性引脚（`flex`）塞入锚点之间的可用空槽并用 `EnforceBoundedMinSpacing1D()` 推开；仅当空槽容量不足时才退回全侧有界 1D-VPSC，防止本地发电机/负荷被远端跨站线挤歪产生 Z 形微折。
3. **归一化回写**：把每个引脚的最终世界坐标 `t_final` 归一化回 `[0.0, 1.0]`，横向母线写入 `p.x = norm_t, p.y = 0.0 / 1.0, p.dirs = kUp / kDown`，竖向母线写入 `p.y = norm_t, p.x = 0.0 / 1.0, p.dirs = kLeft / kRight`，经 `LayoutResult::block_updated_pins` 原子提交回画布。

---

## 7. 常见边界条件与踩坑提示

1. **严禁使用浮点 `epsilon` 做 `std::sort` 比较器**：全模块统一使用 `OrderedDoubleLess()` 保证 C++17 Strict Weak Ordering，并对所有输入矩形与配置经过 `SanitizeRect()` / `FiniteOr()` 防御 `NaN/Inf`。
2. **Mode 2 主母线的 `clamp_unaligned_face = false`**：普通环网母线需要 `clamp_unaligned_face = true` 防止被侧向邻居拉长；但 Mode 2 变电站主母线在 Mode 3 省网中可能从左右外翼接收斜向/横向跨站来线，必须放开该限制以保留外侧端口朝向。
3. **全局 VPSC 移动后必须重投影母线**：在 `TryPlaceBusbarSldTrackC()` 末尾，无论是全局 2D-VPSC 还是固定障碍避让，只要有元件或母线被微调了坐标，就必须立刻调用 `reproject_affected_busbars` 重算相关母线的滑动引脚，否则原本 0 折的直连馈线会出现细小的阶梯拐角。
4. **混合域电网+控制回路无缝衔接**：由于 Track C 完全挂接在 `ComputeElectricalLayout()` 内部，当 IEEE 9 节点电网带有发电机励磁/调速控制回路时，`ComputeHybridLayout()` 会自动把整个电网交给 Track C 排在上方、控制回路交给 V3 排在下方并自动判定 RTL 与跨域走廊，无需额外胶水代码。

---

## 本章小结

Track C 用 6 个内聚文件把电力系统单线图的三大场景全部打通：`TryPlaceBusbarSldTrackC()` 作为总入口按规模和结构自动分流至 Mode 1（`busbar_sld_ring_grid.cc` Tarjan BCC 环网正交网格）、Mode 2（`busbar_sld_substation.cc` 变电站双母线平行双轨与 3/2 间隔）和 Mode 3（`busbar_sld_layout.cc` 省网多级粗化 + 去弓形 Dig-CoLa + 离散列槽对齐）；最后由 `busbar_sld_pins.cc` 统一完成朝向决策、母线自适应伸缩与滑动端口归一化，实现从 9 节点教学电网到 5,000 节点省级电网的全尺度 0 重叠直出排版。

---

## 动手验证

运行 L0 母线单线图专项测试（`tests/local_router_busbar_test.cc`，17 项用例）与 3k/5k 省网性能基准（`tests/bench_large_scale.cc`）：

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target test_unit bench_large_scale -j
./build/test_unit
./build/bench_large_scale provincial_grid 3000
```

你可以在 `tests/local_router_busbar_test.cc` 中查看 IEEE 9-Bus 环网、3/2 接线双母线变电站、32 间隔大型变电站以及省网多电压等级用例的断言口径。

---

## 自测问题

1. **为什么 Track C 要按 `busbar_set.size() > cfg.sld_exact_grid_max_buses`（默认 80）或 `movable_ids.size() > 400` 在 Mode 1/2 与 Mode 3 之间切分？**
   <details>
   <summary>查看参考答案</summary>
   中小型电网（Mode 1 环网与 Mode 2 变电站）追求极致的正交网格对称性与间隔列齐，适合在单图上做精细的 Tarjan BCC 主环映射或双母线间隔排布；而 1,000–5,000 节点的省级电网包含上百座厂站与多级电压，直接全局精排会超时且宏观分区模糊。切入 Mode 3 后，先按厂站/电压多级粗化再用去弓形 Dig-CoLa + 离散列槽展开宏观网格，再对每座厂站内部递归调用 `LayoutSingleComponent()` 做局部精排，兼顾了 400 ms 内的性能与宏观/微观双层可读性。
   </details>

2. **在 Mode 3 的 `PlaceSupernodesDigColaAndRows()` 中，为什么要在调用 `ComputePivotMdsInit()` 时开启 `avoid_quadratic_bow = true`？**
   <details>
   <summary>查看参考答案</summary>
   宽矩形拓扑（如省网主干网架）在经典谱嵌入（PivotMDS）中，第 2 特征向量经常与第 1 特征向量的二次项 $cx^2$ 高度相关，导致本应平直铺开的网格弯成一个大“U 型弓形”。将第 2 主轴对 $\{1, cx, cx^2\}$ 正交化后，可以从数学源头拉平弓形畸变，为后续 Dig-CoLa 电压带投影和离散列槽对齐提供规整初值。
   </details>

3. **在 `SolveBusbarResizingAndPins()` 处理定长母线（`!can_resize`）有界重投影时，为什么要把 `is_local_aligned` 引脚作为固定锚点（`anchors`）优先保留？**
   <details>
   <summary>查看参考答案</summary>
   在一座变电站内，本地直挂在母线上下两侧的同步发电机（SG）和负荷已经与间隔列精确对齐。如果不区分本地锚点和远端跨站弹性引脚（`flex`），全侧一起做 1D-VPSC 推开时，远端跨站线会把本地直连器件的引脚挤偏，产生难看的 Z 形微折。把 `is_local_aligned` 锚定在原 `t_ideal` 并仅将 `flex` 引脚分配到锚点间的可用空槽，可以最大程度保持本地馈线 0 折直连。
   </details>

4. **Mode 2 变电站模式在被 Mode 3 省网嵌套调用时，是如何避免“跨站来线全部交叉倒挂”的？**
   <details>
   <summary>查看参考答案</summary>
   L2 宏观落位完成后，Mode 3 会计算每座变电站指向邻居厂站的真实方向向量 `external_peer_dir` 并回传给 Mode 2：一方面，如果外部引力把原 `bus_top` 拉向下方且站内器件允许旋转，Mode 2 自动翻转上下母线极性并逆序同步间隔与 T 接位置；另一方面，`OrderRadialsAlongMainRail()` 依据 `external_peer_dir` 的水平分量把向左外联排到母线左翼、向右外联排到右翼，大幅压低跨站连线交叉。
   </details>
