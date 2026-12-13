# 第 6 章：局部通道分轨器（ChannelNudger）

## 本章你将弄懂什么

学完本章，你将彻底理解 `ChannelNudger` 如何在不触碰任何起止引脚、不破坏既有有效路径的前提下，把“挤成一根”的平行连线优雅地摊开：

1. **为什么会出现平行重线**：单线独立 A* 求解器天生偏好走通道正中央，导致多条独立信号线在走廊里完全重合。
2. **按 `NetKey` 归组与电气等势网表共享**：为什么同源扇出和同电位物理母线必须留在同一轨道，而不同信号必须分开。
3. **宽通道弹性分轨 + 窄缝三级降级与不可分簇绕行**：通道宽时怎么均匀舒展、通道窄时怎么启用 `tight_clearance` 甚至回调 A* 硬避让绕行。
4. **固定锚点不可侵犯、均衡交叉守卫与级联回滚不动点**：如何保证手调线与非关联线 100% 静止、绝不因分轨引入新交叉、且合法率与间距单调不劣化。

---

## 1. 直觉与类比：为什么 A* 算出来的线会叠成一根？

回忆第 5 章的 `LazyHananAStarSolver`：为了走得美观，它给每个宽通道注入了**中线**（`InjectChannelMidlines`），还给贴边微段加了微小惩罚（`kEdgeBorder`）。并且为了保证万级冷启动和拖拽的亚毫秒速度，常规布线时每条线是**独立求解**的（`occupied_wires = nullptr`）。

结果就像多辆自动驾驶汽车同时开进一条宽阔的双向大道——如果每辆车都严格沿着“道路正中线”行驶，3 条独立连线在视觉上就会完全重合叠成 1 根线，用户根本分不清哪根连着哪根！

**通道分轨（Channel Nudging）** 扮演的就是**交通标线与车道分配员**的角色：
- 只微调 4 点及以上折线的**中间正交段**（索引 `[1, pts.size() - 3]`），绝不篡改起止引脚位置与出线方向；
- 先把同一条信号（同一个 `NetKey`）归为一组——同一路公交车的几节车厢应该共享一条车道（共享主干 + 焊点），不同车次的车必须分道行驶；
- 在左右/上下障碍物围出的安全走廊 `[free_min, free_max]` 内，把各条独立车道等距、无交叉地排开。

---

## 2. 迷你数值推演：弹性步长与排序防交叉

假设有两个模块上下错位，中间有一条宽敞的垂直走廊，左右两侧均有障碍物夹逼（`bounded_both = true`），安全净宽 `free_min = 100.0`、`free_max = 260.0`，总可用宽度 `avail = 160.0 px`。

现在有 `M = 3` 条独立信号线的垂直中间段都叠在通道中线 `coord0 = 180.0` 上，配置 `nudge_distance = 12.0`、`max_nudge_distance = 36.0`：

1. **检查是否满足常规最小跨度**：
   - `min_span = (M - 1) * nudge_distance = 2 * 12.0 = 24.0 px`。
   - `avail = 160.0 >= 24.0`，空间充裕！
2. **计算弹性步长（`PlanClusterTrackEdits`）**：
   - 因为两侧有界（`bounded_both == true`），步长公式为：
     $$\text{step} = \text{clamp}\left(\frac{\text{avail} \times 0.5}{M},\ \text{nudge\_distance},\ \text{max\_nudge\_distance}\right) = \text{clamp}\left(\frac{80.0}{3},\ 12.0,\ 36.0\right) \approx 26.67\text{ px}$$
   - （如果是单侧或双侧无障碍的开放走廊，`bounded_both == false`，步长直接锁定为基础值 `12.0 px`，防止开放空间被搜索半径 `search_span` 虚高撑散！）
3. **对称排布并夹紧**：
   - `spread = (3 - 1) * 26.67 = 53.33 px`；
   - `start = clamp(180.0 - 26.67, 100.0, 260.0 - 53.33) = 153.33 px`；
   - 3 条轨道最终坐标为 `153.33`、`180.00`、`206.67`，既居中舒展，又留足两边缓冲余量。
4. **排序防交叉（`ComputeGroupStats`）**：
   - 哪条线分到最左（`153.33`），哪条分到最右（`206.67`）？不能按 ID 瞎排，否则会人为制造“麻花交叉”！
   - `ComputeGroupStats()` 根据中间段的进出方向（`in_neg = prev_prim < coord`、`out_pos = next_prim > coord`）将每组分为 3 类 `shape_class`（Z 型穿行 `0`、左进左出 U 型 `1`、右进右出 U 型 `2`），并计算 `order_key`（例如 Z 型向下折的按 `-a` 排，向上折的按 `a` 排），确保排序后各条线的左右顺序与进出口拓扑自然顺畅、零多余交叉。

---

## 3. 核心架构与数据流图

```mermaid
flowchart TD
    A["ChannelNudger::Nudge()"] --> B["CollectParticipants() 收集活动线与局部只读锚定线"]
    B --> C["NudgeAxis(kVertical) 后 NudgeAxis(kHorizontal)"]
    C --> D["ExtractMiddleSegments() 提取首尾之间的中间段并解析 NetKey"]
    D --> E["坐标带分桶 (band_gap / max_band_span) + BuildBandSegmentsWithContext()"]
    E --> F["按 cross 轴区间重叠聚类 (Conflict Cluster)"]
    F --> G["迭代规划与校验循环 (最多 kMaxClusterAttempts = 4 轮)"]
    G --> H["PlanClusterTrackEdits(): 均衡弹性分轨 或 窄缝紧缩 或 逐组 PickNearestFreeTrack()"]
    H --> I["ValidateAndResolveClusterRoutes(): 优先 ValidateNudgedMiddleSegment() 校验"]
    I --> J{"有 rejected / stuck 或新增交叉?"}
    J -->|"是且轮次 < 4"| K["将受阻/被拒线锚回原坐标加入 rejected_conns, 重规划"]
    K --> G
    J -->|"末轮仍有冲突"| L["联合不动点回退: 撤销距离冲突 + reject_new_crossings() 完整折线交叉"]
    J -->|"全部通过"| M["提交至 router->routes_ 并记录 tight_committed / changed"]
    L --> M
```

---

## 4. 文件导读（File Walkthrough）

本章覆盖 2 个文件：`src/channel_nudger.h` 与 `src/channel_nudger.cc`。

### 4.1 `src/channel_nudger.h` — 分轨器静态入口

仅声明了单一静态方法 `ChannelNudger::Nudge(router, mutable_conns, full_graph, unseparable_out, tight_committed_out, max_unseparable)`：
- `full_graph == true`：全图冷启动模式，全图所有 `Status::kValid && !user_modified` 连线均为可动线；
- `full_graph == false`：增量局部模式，仅 `mutable_conns` 中未锁定的连线可移动，周边邻接连线及所有 `user_modified == true` 的线严格作为只读固定锚点（Fixed Anchors）；
- 通过输出参数 `unseparable_out` 将紧缩净空后仍无法分开的拥挤簇上报给 `LocalOrthogonalRouter::ApplyChannelNudging()` 执行硬避让局部绕行；通过 `tight_committed_out` 精准标记实际采用了 `tight_clearance` 的连线 ID。

### 4.2 `src/channel_nudger.cc` — 核心算法全解

全文件按清晰的数据处理流水线组织为 7 个核心环节：

1. **网表归组键 `NetKey` 与 `ResolveNetKey()`**
   - `NetKey` 包含 `{use_custom, custom_id, src_block, src_pin}`。
   - 若 `router->equipotential_net_ids_` 中存在该连线的等势网 ID（例如无向物理电路中多条相连导线属于同一个电气等势节点，历史提交 `d088f69`），则以 `custom_id` 归为同网；否则按有向信号源 `(conn.src, conn.sp)` 归组。
   - 凡同属一个 `NetKey` 的线段共享同一轨道；若同组内已存在一条固定锚定线（`fixed_rep`），同组的可动线会自动对齐吸附到 `fixed_rep->coord`，保持共享母线/主干连贯。

2. **增量参与者收集 `CollectParticipants()`**
   - 核心路由器刻意不维护全局线段空间索引（保证拖动零维护开销），因此增量模式下 `CollectParticipants()` 沿所有可动中间段外扩 `pad = max(2 * nudge_distance, 80.0)` 构造窄条：
     - 长度 `<= 600 px` 的短段若整体包围盒不超过 `32` 个网格单元，合并为单次 `index.Query(short_bounds)`；否则按 8 条一批调用 `index.QueryUnion(batch)`；
     - 长度 `> 600 px` 的长段按 4 条一批（最多 1~4 批）调用 `QueryUnion()`；
     - 总参与上限 `cap = max(kMaxLocalConns(256), selected.size() + kMaxFixedAnchors(128))`，为周边只读参考线预留至少 128 个名额，达上限即早停；仅收集不足 16 条时回退补查起止块与端点周围。

3. **两级分桶与跨带上下文 `NudgeAxis()` / `BuildBandSegmentsWithContext()`**
   - 先对垂直轴（`Axis::kVertical`，调 `x`）、再对水平轴（`Axis::kHorizontal`，调 `y`）各跑一趟。
   - 第一级按主坐标 `coord` 分带：全图模式 `band_gap = 1.5 px`、`max_band_span = 2.5 px`（未分轨前重线都挤在 1.5 px 内）；增量模式放宽至 `band_gap = max(1.5, max(nudge_distance, 0.5 * max_nudge_distance + 0.5) - 1e-3)`，使新布的线能感知弹性通道内已有的固定锚线。
   - 当连续带宽被 `max_band_span` 截断时，`BuildBandSegmentsWithContext()` 会从相邻左右边界带引入距离 `< band_gap` 的只读上下文（并将左带已更新的可动线刷新为最新坐标作为锚点），防止跨带边界漏判间距（参见单测 `ChannelNudgingLargeBatchAndBandBoundary`）。
   - 第二级在每个带内按副轴跨度 `[min_k, max_k]` 排序并合并重叠区间，形成互不干扰的独立冲突簇（Conflict Cluster）。

4. **安全走廊计算 `ComputeGroupFreeBounds()` 与 `ComputeTightAwareFreeBounds()`**
   - 查询与当前组跨度相交的障碍物膨胀框，收缩 `[free_min, free_max]` 并标记 `bounded_both`；如果某个障碍物直接横跨了 `group.coord0`，立即将走廊折叠为空（`free_min = free_max = group.coord0`），严禁穿障。
   - 同时受相邻拐点 `prev_prim` / `next_prim` 约束，且尊重 `cfg.pin_stub` 与 `cfg.min_dst_stub`（当 `next_is_pin` 时通过 `FacingBlockGap` 与 `EffectiveMinDstStub` 计算有效最小入线直段下限，避免锁死窄走廊）。
   - 若启用 `tight_clearance`，仅对**第三方障碍物**收缩缓冲，起止块本身及端口相邻段仍严格保持 `cfg.buffer`。

5. **簇内轨道规划 `PlanClusterTrackEdits()`（均衡分轨 + 三级降级 + 逐组放置）**
   - **路径 A — 均衡分轨（`can_use_balanced`）**：
     1. 宽走廊（`avail >= (M - 1) * nudge_distance`）：两侧有界时弹性步长，开放走廊用基础 `nudge_distance`，居中排布；
     2. 次窄走廊（`avail / (M - 1) >= min_track_gap`）：在常规 `buffer` 内按 `clamp(avail / (M + 1), min_step, max_step)` 紧凑等距排布；
     3. 极窄走廊（连 `min_track_gap` 都放不下且存在紧密重叠对 `close_count >= 2`）：先尝试 `tight_clearance` 走廊；仍放不下且允许上报时，调用 `EmitUnseparableCluster()`（支持把簇内真正紧贴的子集 `sub_groups` 单独切出上报，其余线继续正常分轨，见单测 `ChannelNudgerSubClusterTightFallback`），交由 `LocalOrthogonalRouter::ApplyChannelNudging()` 触发硬避让 A* 绕行后二次分轨收口；若超上限不再上报，则就地按 `avail / (M + 1)` 比例兜底摊开。
   - **均衡交叉守卫（Balanced Crossing Guard）**：均衡方案算出后，必须逐一核对每个固定锚点 `cluster_fixed_anchors`——既不能距离过近（`hits_fixed`），也不能使 `CountGroupCrossings(g, target, a) > CountGroupCrossings(g, g.coord0, a)`。一旦检测到新增交叉，立即放弃均衡方案转入逐组放置；若涉及手调固定线，置位 `balanced_crossing_detected` 触发后续全折线复核。
   - **路径 B — 逐组放置 `PickNearestFreeTrack()`**：
     - 预过滤可能产生交叉的横向锚点 `cross_anchors`；
     - 收集候选轨道：`coord0`、`free_min`/`free_max`、各锚点左右 `±d` 以及相邻锚点中点；按 `(displacement, coord)` 升序去重；
     - 优先返回第一个满足 `min_dist >= nudge_distance` 且零交叉（`cross == 0`）的轨道；否则择交叉最少者；若空间不足则在最大化最小间距的前提下择交叉最少者。

6. **双路径校验与重规划回滚 `ValidateAndResolveClusterRoutes()`**
   - 同一连线在同一簇内若命中多段，先核对 `seg_idx` 与原坐标/跨度未被前序化简改变；
   - 对单段非退化平移优先调用轻量级的 `LocalOrthogonalRouter::ValidateNudgedMiddleSegment()`（只对受影响的 3 段查询障碍，但每段还要与同线的非相邻段检查自交，见 `NudgeAvoidsOwnReturnLeg`），否则回退全路径 `ValidateAndSimplifyRoute()`；
   - 若出现校验被拒的线（`newly_rejected`）或存在紧贴冲突却停留在原位的受阻线（`stuck_conns`），把它们锚定回原坐标加入 `rejected_conns` 并重跑本簇规划（最多 `kMaxClusterAttempts = 4` 轮）；
   - **末轮联合不动点回退**：若第 4 轮仍有冲突，进入双约束不动点循环——反复撤销与 `rejected_conns` 原轨距离 `< nudge_distance` 的候选，并调用 `reject_new_crossings()`（惰性构建 `SpatialGrid<Id> route_bounds_index` 过滤相交包围盒，对比完整折线 `CountRouteCrossings`）撤销任何使总交叉数增加的候选，直到两个约束同时收敛。

---

## 5. 为什么这样设计？（设计权衡）

1. **为什么把 `ChannelNudger` 放在路由之后作为后处理，而不是在 A* 里全局避让所有已有线段？**
   - 在万级画布上，若每条线 A* 都去感知并硬避让所有已有线段，一是需要维护庞大的全局线段空间索引（严重拖慢拖拽帧率），二是先算的线会占据通道中央，后算的线被迫绕大弯，产生强烈的顺序依赖。先独立 A* 找到拓扑最优通道，再由 `ChannelNudger` 对同走廊的平行段统一做对称弹性分轨，既快（$O(K \log K)$）又对称美观。
2. **为什么 `tight` 标记绑定在单次 `PlannedTrackEdit::is_tight` 上，并同步到 `tight_nudged_conns_`？**
   - 如果紧缩净空全局生效或跨簇泄漏，会导致宽通道里不该贴近模块的连线也违规贴边；而如果不记录已提交的紧缩线，下次拖动触发 `SolveOne` 复用或 `MoveRouteSegment` 手调时，常规 `cfg.buffer` 校验就会把刚刚合法分轨的紧缩线误杀回退。通过 `tight_nudged_conns_` 精准追踪并在重算回宽通道时自动清除，完美闭环。

---

## 6. 边界情况与常见坑

- **只处理 `pts.size() >= 4` 的折线**：2 点直线（无拐点）和 3 点 L 线（只有 1 个拐点，首尾段都直接连着引脚）没有可平移的中间段，因此 `ExtractMiddleSegments()` 直接跳过它们。
- **实时拖拽 vs 松手收口**：在 `LocalOrthogonalRouter::ApplyChannelNudging()` 中，不可分簇的硬避让 A* 绕行受 `full_graph || allow_detour` 门控——实时拖拽帧（`settled = false`）绝不触发硬避让 A*，只在全图冷启动、松手 `settled = true` 或 `AutoRouteConnectors` 时才执行，守住交互帧率。
- **跨带边界与超大批次**：`CollectParticipants()` 的 `cap` 上限刻意写成 `max(256, selected.size() + 128)`，避免用户一次性框选 300 条线时把周边只读锚定线名额全部挤光。

---

## 本章小结

`ChannelNudger` 是 `local_router` 视觉整洁度的关键支柱：它通过 `NetKey`（含等势物理网表）区分“共享主干”与“独立分轨”，用窄条 `QueryUnion` 免去全局线段索引维护，结合双层分桶、宽通道弹性步长、窄缝三级降级 + 硬避让绕行闭环，以及 4 轮重规划与全折线交叉不动点回退，在亚毫秒级开销内实现了零穿模、零新增交叉、固定线绝对不动的通道分轨。

---

## 动手验证

运行覆盖 `ChannelNudger` 全部核心特性的 L0 单元测试：

```bash
./out-Release/test_unit ChannelNudgingParallelBundle
./out-Release/test_unit ChannelNudgingElasticSpacing
./out-Release/test_unit ChannelNudgingCascadeAndNoHook
./out-Release/test_unit ChannelNudgingRollbackSafety
./out-Release/test_unit ChannelNudgingBalancedCrossingSafety
./out-Release/test_unit ChannelNudgingLargeBatchAndBandBoundary
./out-Release/test_unit ChannelNudgerPhysicalEquipotentialNetSharedBus
./out-Release/test_unit TightCorridorNudgeAndDetour
./out-Release/test_unit ChannelNudgerSubClusterTightFallback
```

---

## 自测问题

1. **为什么 `ChannelNudger` 只平移 `pts.size() >= 4` 折线的中间段（索引 `[1, pts.size() - 3]`），而不动首段和尾段？**
   <details>
   <summary>查看参考答案</summary>
   首段连接起点引脚 `a`，尾段连接终点引脚 `b`。若直接平移首段或尾段，会导致引脚坐标漂移或破坏引脚允许的出线方向 `sp.dirs`/`dp.dirs`。平移中间段 `[1, pts.size() - 3]` 只会伸缩相邻两段的长度，起止引脚坐标与出线方向 100% 保持不变。
   </details>

2. **当 `bounded_both == false`（开放或单侧无障碍通道）时，为什么弹性分轨不使用 `(avail * 0.5) / M` 而强制回退为基础 `nudge_distance`？**
   <details>
   <summary>查看参考答案</summary>
   在没有双侧障碍夹逼的开放通道里，`free_min` 或 `free_max` 只是由人工设定的搜索半径 `search_span` 截断出来的虚拟边界。如果拿这个虚高的 `avail` 算弹性步长，几条原本紧凑的平行线会被无端撑开到 `max_nudge_distance`（36 px），显得松散凌乱；回退为基础 `nudge_distance`（12 px）可保证视觉紧凑一致。
   </details>

3. **在 `ValidateAndResolveClusterRoutes()` 中，如果第 1 轮校验有某条线碰撞被拒，为什么不直接丢弃这条线的修改就完事，而要把它加入 `rejected_conns` 重规划？**
   <details>
   <summary>查看参考答案</summary>
   如果某条被拒线退回原坐标 `coord0`，而同簇里另一条通过校验的线恰好被分到了 `coord0` 附近（距离 `< nudge_distance`），直接提交会导致两条线重新粘在一起甚至重合！把被拒线标记为 `rejected_conns` 作为固定锚点锚定在 `coord0` 后重规划（最多 4 轮），就能让其他可动线自动避开它的原位；若 4 轮后仍无法完全解开，末轮联合不动点回退会级联撤销冲突候选，确保间距与交叉数绝不劣化。
   </details>

4. **等势网表 `equipotential_net_ids_` 对 `ChannelNudger` 的行为有什么影响？**
   <details>
   <summary>查看参考答案</summary>
   对于普通有向控制信号，`ResolveNetKey()` 按 `(src_block, src_pin)` 归组；但在无向电气拓扑中，多条连接在同一个物理节点的导线可能源块不同却电气等势。传入 `equipotential_net_ids_` 后，`ResolveNetKey()` 返回 `{true, custom_id, 0, 0}`，使同一等势网的所有导线在 `ChannelNudger` 中被视为同一组，共享同一母线轨道而不被错误拆开。
   </details>
