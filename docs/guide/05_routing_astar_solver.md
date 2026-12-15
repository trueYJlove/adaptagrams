# 第 5 章：局部正交路由与三阶段 Hanan A* 求解器

## 本章你将弄懂什么

学完本章，你将吃透整个 `local_router` 同步布线内核的 9 个核心文件，理解一条连线从“模块被拖动”到“输出严格无碰撞正交折线”的全链路：

1. **核心抽象与几何底座**：`Point`/`Rect`/`Pin`/`Block`/`Conn`/`Route`/`Config` 契约，以及 `src/geometry_utils.h` 中的窄缝缓冲收缩（`PinchedBuffer`、`ComputeFacingTerminalTuning`、`StubAwareObstacleBuffer`）与全局路径校验。
2. **Hanan 网格 + 二维阻塞位图 + 三阶段正交 A***：`LazyHananAStarSolver` 如何把连续二维平面离散为非均匀网格，用 `thread_local SolverWorkspace` + `run_stamp` 实现零堆分配重用，并靠 Pass 1 / 2 / 3 兼顾最优居中路径与深层绕障收敛。
3. **四级路由管线（`LocalOrthogonalRouter::SolveOne`）**：手调路径锁定、快路径复用（整线平移 / L-Z 候选 / 端点修补）、自适应局部窗口倍增扩窗与确定性外环兜底（`MakeOuterLoopFallback`）。
4. **外围核心能力**：`RerouteAffected` 脏集检测、`ParallelForIndex` 无锁任务窃取并发、`MoveRouteSegment` 手动拖线与同源主干联动、`ComputeSolderJoints` 焊点检测、`ExportRegionToSvg` 调试导出。

---

## 1. 直觉与类比：为什么正交布线不需要铺满像素网格？

假如你在 $10000 \times 10000$ 的画布上用普通 1 像素网格跑 A* 寻路，状态数会高达 $10^8$，根本算不动。

但如果仔细观察正交布线，你会发现一个美妙的几何性质（**Hanan Grid 原理**）：在只有水平和垂直线段的二维平面上，最优避障路径的拐点**只会落在“引脚坐标”或“障碍物膨胀边界的延长线”交点上**！

你可以把它想象成城市里的立交桥路网：你不需要把整座城市的每一平方厘米都画成格子，只需要把所有大楼（障碍物）四面外墙的延长线、加上起点和终点的十字线画出来，再加上宽马路中间的“中线（`InjectChannelMidlines`）”，就能用几十到两百条坐标线，构建出一张极小却包含最优路径的**非均匀正交路网**。

在这个路网上，把每条微段标记成一个 8-bit 阻塞位图（`edge_h` / `edge_v`），再把搜索状态扩展为 `(ix, iy, dir)`（4 方向，禁止 180° 掉头，拐弯加罚分 `cfg.penalty`），A* 就能在**微秒级**搜出最少拐点、自动走通道中央的正交路径。

---

## 2. 迷你数值推演：Hanan 坐标、窄缝收缩与最小剩余拐点

### 推演 A：窄缝缓冲收缩（`PinchedBuffer`）

默认缓冲 `cfg.buffer = 8.0 px`。假设起点引脚 `a` 位于 `(100, 50)`，右侧有一个第三方障碍物 `obs`，其左边界 `obs.l = 110.0`，两者净距 `gap = 10.0 px`：
- 如果死守 `8.0 px` 膨胀，起点的 `src` 膨胀框右边界在 `108.0`，`obs` 膨胀框左边界在 `102.0`，两者完全交叉封死！
- `PinchedBuffer(10.0, 8.0)` 计算 `std::clamp(10.0 * 0.5 - 0.5, 0.0, 8.0) = 4.5 px`。
- 于是 `src` 膨胀至 `104.5`，`obs` 膨胀至 `105.5`，中间恰好留出 `1.0 px` 的合法出线缝隙，A* 可以正常穿缝而出，且不会误报 `kBuriedPin`。

### 推演 B：最小剩余拐点启发式（`MinRemainingBends`）

假设当前搜索点在 `(100, 100)`，朝向 `kRight`（`dir_idx = 3`），终点 `b = (200, 150)`，允许从左侧进线（即终点外向 `dp_dirs = kLeft`，对应进入方向 `d_enter = kRight`）：
- `dx = 100 > 0`，`dy = 50 != 0`。
- `MinBendsToEnterRight(100, 50, 3)` 判定：虽然已经在向右走，但 `y` 没对齐，且最终也要向右进入 `b`，至少需要“向下转一拐 + 再向右转一拐”= **2 拐**。
- 因此启发式 $h = |dx| + |dy| + 2 \times \text{penalty} = 100 + 50 + 2 \times 50 = 250$。这个下界绝对不会高估真实代价，保证了 Pass 1（权重 `1.0`）的严格可采纳性与最优性。

---

## 3. 核心架构与数据流图

```mermaid
flowchart TD
    S["LocalOrthogonalRouter::SolveOne()"] --> D0{"起点 == 终点?"}
    D0 -->|"是"| F0["kCoincidentPins / kFailed"]
    D0 -->|"否"| D1{"引脚埋入第三方模块本体?"}
    D1 -->|"是"| F1["kBuriedPin / kDisplayOnly"]
    D1 -->|"否"| P0["阶段 0: user_modified 手调路径优先平移/修补复用"]
    P0 -->|"accept() 通过"| OK["返回 Status::kValid"]
    P0 -->|"未命中或失败"| P1["阶段 1: 整线平移复用 (kReuse)"]
    P1 -->|"通过"| OK
    P1 -->|"未命中"| P2["阶段 2: L / Z 轻量候选 (kSimple)"]
    P2 -->|"通过"| OK
    P2 -->|"被障阻挡"| P3["阶段 3: 旧中段端点修补复用 (kReuse)"]
    P3 -->|"通过"| OK
    P3 -->|"失败"| W["阶段 4: 局部窗口倍增扩窗 (padding * 2^attempt)"]
    W --> A["LazyHananAStarSolver::Solve()"]
    A --> V{"accept() 全局 SpatialGridIndex 碰撞复验"}
    V -->|"通过"| OK
    V -->|"撞上漏网障碍"| R["将碰撞块加入 required, 下一轮重试"]
    R -->|"attempt <= retries"| W
    R -->|"重试耗尽或超 budget"| FB["MakeOuterLoopFallback() / CompactFallback() -> kDisplayOnly"]
```

---

## 4. 文件导读（File Walkthrough）

本章涵盖实时路由与几何底座的全部 9 个核心文件：

### 4.1 `include/localroute/local_route_solver.h` — 几何原语、配置与求解器接口

本文件定义了整个 L0 引擎的公共数据契约：
- **基础几何**：`Id`（`uint32_t`）、`Point`、`Rect`（提供 `Pad()`、`Intersects()`、`Inside()`）与 `Box(a, b)`。
- **方向与引脚**：`Direction` 位掩码（`kUp=1, kDown=2, kLeft=4, kRight=8`）；`Pin` 使用归一化坐标 `x, y ∈ [0, 1]`（注：引脚 ID `0` 与 `2147483647u` 为保留哨兵值，会被路由器校验拒绝）。
- **拓扑与配置**：`Block`、`Conn`、`Config`（集中管理 `cell=256.0`、`padding=250.0`、`buffer=8.0`、`pin_stub`、`min_dst_stub`、`tight_clearance=3.0`、`min_track_gap=4.0`、`penalty=50.0`、`nudge_distance=12.0`、`max_nudge_distance=36.0`、`retries=3`、`budget=120`、`wire_overlap_penalty=25.0` 等开关与参数）。
- **状态与诊断**：`Status`（`kValid / kDisplayOnly / kFailed / kPending`）、`Outcome`（失败/降级原因）、`RouteMethod`（`kReuse / kSimple / kNative / kLayered / kElectrical`）、`Profile`（细分各阶段毫秒耗时与重试统计）与 `Route`（含 `user_modified` 手调锁标志）。
- **扩展点**：`LocalRouteSolver` 抽象基类（要求 `Solve(const Request&)` 在多线程下严格线程安全）及默认工厂函数 `LazyHananAStarSolver()`；`Request` 额外携带 `occupied_wires` 与 `occupied_hard` 支持拥挤软惩罚与硬避让绕行。

### 4.2 `include/localroute/local_orthogonal_router.h` — 同步路由器主类接口

`LocalOrthogonalRouter` 是同步单线程操作（批量并发冷启动除外）的中心模型：
- 内部维护 `index_`（`SpatialGridIndex`）、`blocks_`、`conns_`、`adjacent_`（块到关联连线的邻接表）、`routes_`、`equipotential_net_ids_`（无向电气等势网表映射）、`tight_nudged_conns_`（处于紧缩净空态的连线集合）与 `dirty_`（脏连线有序集合）。
- 将 `AsyncLocalRouter` 与 `ChannelNudger` 声明为友元，使两者能零拷贝访问内部表与校验方法；并提供 `Clone()` 供异步副本隔离使用。

### 4.3 `src/geometry_utils.h` — 内部共享几何原语与模板化校验

把原先散落各处的几何校验与窄缝数学收敛到单一内部头文件（历史提交 `95d8184`）：
- **集中常量**：`kMinStubObstacleClearance = 2.0`、`kGeomEps = 1e-6`、`kMaxWorldCoord = 5e7`、`kMaxWireMatchEps = 1.5`、`kWireMatchNudgeRatio = 0.25`、`kDefaultSpatialGridCellSize = 256.0`。
- **安全比较与防御**：`OrderedDoubleLess()`（处理 `NaN` 保证严格弱序）、`FinitePt()`/`FiniteRect()`、`PinPosition()`（当归一化坐标为 `1.0` 时精确贴合 `a.r`/`a.b`，杜绝浮点舍入误差）、`OrthoDir()`、`Crosses()`、`SimplifyOrthoPoints()`（原地合并共线点与 180° 自重叠回折）、`OrthoSegmentsTouchOrOverlap()`、`OrthoSegmentsCollinearOverlap()`。
- **窄缝与入线箭头直段数学**：
  - `RectPointGap()` 与 `PinchedBuffer()`：无方向窄缝缓冲收缩。
  - `FacingBlockGap()` + `ComputeFacingTerminalTuning()` + `EffectiveMinDstStub()`：当两个正对模块相距很近且启用了 `min_dst_stub`（如画布为实心箭头预留 `16 px`）时，平滑协调起止块缓冲与有效最小入线直段 `eff_min_dst_stub`，避免 `10~17.9 px` 正对窄缝被误杀。
  - `FrontGap()` + `StubAwareObstacleBuffer()`：针对第三方障碍物在终点入线正前方的距离，动态收紧第三方障碍缓冲，同时用 `max_safe` 封顶防止反向膨胀吞没端点。
- **通用模板**：`ComputeTerminalBufGeneric()` 与 `ValidateAndSimplifyOrthoRoute()`，使路由器与电气排版器共享同一套正交合法性、无自交、出块合法性（`CanExitBlock()`）校验逻辑。

### 4.4 `src/parallel_for.h` — L0 无锁动态负载均衡并行循环

仅 74 行的纯标准库并发工具 `ParallelForIndex(count, max_threads, fn)`：
- 当 `worker_count <= 1` 时直接当前线程顺序执行，零线程开销。
- 多线程时使用 `std::atomic<std::size_t> next_idx{0}` 配合 `fetch_add(1, std::memory_order_relaxed)` 实现**动态任务窃取**——相比静态等分，在布线耗时极不均匀（有的线 1 μs 复用，有的线 1 ms 跑 A*）的场景下负载均衡效果好得多。
- 主线程自身也参与执行 `work()`，只额外拉起 `worker_count - 1` 个 `std::async(std::launch::async, ...)`；所有 worker 均通过 `wf.get()` 完整汇合，并捕获并重抛首个 `std::exception_ptr`，杜绝悬空线程。

### 4.5 `src/lazy_hanan_a_star_solver.cc` — 默认求解器实现

`LazyHananAStarSolverImpl::Solve()` 的执行分为 5 步：

1. **端距计算与共线直连快路径**：先用 `PinchedBuffer`、`ComputeFacingTerminalTuning`、`StubAwareObstacleBuffer` 计算每个障碍的有效膨胀框 `obs_rect`。若 `a`、`b` 共线且方向吻合、不撞任何障碍且（在开启 `check_wires` 时）不与不同源 `occupied_wires` 共线重叠，直接返回 `{a, b}`。
2. **非均匀坐标离散化**：使用 `thread_local SolverWorkspace ws` 复用 `xs`/`ys`。收集 `a`、`b`、可选的 `pin_stub`/`eff_min_dst_stub` 坐标、所有障碍物膨胀框四边以及外围逃逸环 `pad_out = max(buffer * 2.0, 32.0)`。经 `DedupPreservePins()`（容差 `1e-9` 去重但绝不覆盖引脚精确值）与 `InjectChannelMidlines()`（当坐标数 `< 200` 时，按空隙宽度用 `std::nth_element` 优先向最宽通道注入中点，上限 `240`）构建路网。若状态数超 `kMaxGridStates = 1 << 22` 则安全放弃。
3. **二维阻塞位图（`edge_h` / `edge_v`）**：
   - 每个微段占 1 字节位掩码：`kBlkOther(1)`、`kBlkSrc(2)`、`kBlkDst(4)`、`kEdgeBorder(8)`、`kEdgeWireOccupied(16)`、`kEdgePinStub(32)`。
   - 用 `std::lower_bound`/`std::upper_bound` 二分定位每个障碍物覆盖的横/纵微段置位，并把贴着障碍物膨胀框边缘的微段标上 `kEdgeBorder`（搜索时附加 `1e-4` 软偏置，引导路径走通道中线而非贴边）。
   - 若启用 `check_wires`，跳过同源 `(src_block, src_pin)` 线段，把其他占线微段置位 `kEdgeWireOccupied`。
4. **预计算逃逸射线（起点与终点 `entries[8]`）**：
   - 沿 `dp->dirs` 从终点 `b` 向外射出射线，直到离开 `bb` 且满足 `dist >= eff_min_dst_stub`，记录合法入线点（`EntryTarget`）。4 个方向各保留至多 2 个，容量上限为 8。按方向分组、近点在前是正确性约束：后续以首尾方向判定唯一入口，并用首点保留最后一段直入空间；不能直接按代价重排。用 `local.NativeRouteKeepsEntryClear` 检查 15 种非空方向掩码与 3 种引出长度。若 `dst_target > buffer`，会保留“刚离开 `bb` 的保底点（带 `dst_short_stub_penalty`）”和“延伸至 `dst_target` 的理想点”两个候选，遇障优雅退让。起点同理。
5. **三阶段正交 A* 与零清零时间戳**：
   - `SolverWorkspace::PrepareStates()` 通过单调递增的 `run_stamp` 判断 `visited_stamp[s] == stamp` / `closed_stamp[s] == stamp`，**彻底省去每轮对几十万字节大数组的 `memset` 清零**。
   - 状态编码 `((iy * w + ix) << 2) | dir_idx`，禁止 180° 掉头，拐弯加 `cfg.penalty`，启发式 `h = manhattan + MinRemainingBends(...) * penalty`。
   - 同一网格点的不同方向是不同状态，且终点直入段会跳过中间格。仅检查终点状态不能排除自交。唯一可行入向有强制延长段时，先用当前时间戳保留该段内部和终点，最近可转弯点仍能到达。再用 `accept_goal` 复原完整路径，只有不自交的候选才能写入目标优先队列。
   - **三阶段策略**：
     - **Pass 1（精确最优）**：权重 `1.0`，走廊偏置 `0.0`，步数上限 `2500`（截断窗口或 `occupied_hard` 时收紧至 `800`）。
     - **Pass 2（温和加权回退）**：Pass 1 耗尽步数且非 `occupied_hard` 时，复用同一位图执行加权 A*（常规 `w=1.15, cap=20000`；截断窗口 `w=1.35, corridor=0.02, cap=7000`）。
     - **Pass 3（强贪心快收口）**：Pass 2 仍耗尽步数且非 `occupied_hard` 时，`w=2.5, corridor=0.05, cap=8000` 且临时关闭软线拥挤罚分（`wire_penalty_scale = 0.0`），极大压低超长跨窗线的 `DisplayOnly` 率。

### 4.6 `src/local_orthogonal_router.cc` — 同步路由器核心调度

本文件实现了 `LocalOrthogonalRouter` 的全部主干方法：
- **拓扑维护与脏标记**：`AddBlock`、`RemoveBlock`、`AddConnector`、`RemoveConnector`、`MoveBlocksBatch`、`MoveBlock`、`UpdateBlockPins`（保留有效连线、仅删除失联引脚的连线）、`RestoreRoute`（Undo/Redo 恢复，若端点偏移超 `1e-6` 自动降级为 `kPending` 并标脏）。
- **排版预检**：`CheckLayoutUpdates(moves, pin_updates)` 只校验模型中仍存在的块，不修改索引或脏集合。非法矩形、空间网格越界或非法引脚会抛出 `std::logic_error` 的派生异常。此接口不判断引脚增删意图；自动排版还要在画布层确认引脚 ID 集合不变。
- **核心契约“移模块压线，线不动”**：`MoveBlocksBatch` 仅遍历被移动模块的 `adjacent_` 表调用 `Mark(id)` 标脏；`RerouteAffected(moved, settled)` 只重算 `dirty_` 与 `moved` 邻接连线，绝不扫描无关第三方连线（参见 `docs/adr/0003-minimal-perturbation-drag-over-preserve-alignment.md`）。
- **四级路由调度 `SolveOne()`**：
  1. 前置检测：`a == b` 返回 `kCoincidentPins`；引脚落入第三方模块本体返回 `kBuriedPin`；若 `min_dst_stub > 0` 且 `dp.dirs` 全部正前方被第三方障碍堵死（`dst_front_blocked`），仅尝试直连 `{a, b}`，不通则退回 `kBuriedPin`。
  2. 快路径（受 `cfg_.fast_paths` 控制）：顺序严格为 **手调路径锁定（`user_modified`）→ 整线平移复用（`try_translation_reuse`）→ L/Z 轻量候选（`Elbow` 与 `try_simple_z`，内部用 `tried[6]` 去重，按“中点 → `pin_stub` → `min_dst_stub` → `buffer`”顺序尝试）→ 旧中段端点修补复用（`try_endpoint_patch_reuse`）**。
  3. 局部窗口倍增扩窗与截断：每轮窗口外扩 `std::ldexp(cfg_.padding, attempt)`（即 $\text{padding} \times 2^{\text{attempt}}$）。若窗口内障碍超 `cfg_.budget`，用 `std::nth_element` 保留 `required`（起止块 + 前序碰撞块）及到起止线段垂直距离最近的障碍。若本轮非碰撞失败且截断后的障碍集与上轮完全相同，或 `window_capped && attempt >= 1`，立即早停。
  4. 全局复验与外环兜底：`accept()` 先对简化后的整线调用 `HasOrthoSelfContact`，再逐段回查完整 `SpatialGridIndex`。自定义求解器和手调复用候选也不能豁免；若全部失败，才构造 `MakeOuterLoopFallback()`（非重叠模块收紧为 `CompactFallback()` 2/3 段 L/Z 线，重叠/紧贴模块按起止联合外包框外扩 `max(buffer * 2.5, 20.0)` 生成 5 段外环）。
- **批量并发与快照一致性**：
  - `RouteAllParallel()` 排序连线 ID 后调用 `ParallelForIndex` 并发 `SolveOne`，主线程统一 `Publish`，最后执行全图 `ApplyChannelNudging({}, true)`。此处 `Publish` 仍为批内写入，不能提前丢弃旧状态：分轨可能再次调用自定义求解器做硬避让。只有整批完成才可释放旧路线表和状态集合；旧路线表用 `swap` 暂存，不复制折线或拓扑。
  - `AutoRouteConnectors()` 无论 `< 64` 串行还是 `>= 64` 并发，均采用**统一两段式快照**（先清空目标旧路线，基于同一快照全部 `SolveOne`，再统一 `Publish` + `ApplyChannelNudging`），避免跨 64 阈值产生行为跳变（历史提交 `16cd15c`）。
  - `ApplyLayeredRoutesBatch()` 为第 8/9/10 章自动排版结果提供全局碰撞复验与批量发布，不合格连线ID 原样返回交由回退重算。

### 4.7 `src/route_segment_editor.cc` — 手动拖拽线段编辑

实现 `LocalOrthogonalRouter::MoveRouteSegment(conn_id, seg_index, new_coord, changed_out)`：
- **四类线段拓扑变形**：
  - 中间段（`pts.size() >= 4` 且非首尾段）：直接平移 `cand[seg_idx]` 与 `cand[seg_idx+1]` 的主坐标；
  - 2 点直线段（`pts.size() == 2`）：若两端允许向拖动方向出线则拉成 4 点 U/Z 线，否则在起止端各留出 `stub` 后拉成 6 点折线；
  - 首段（`seg_index == 0`）或尾段（`seg_index + 2 == pts.size()`）：在中点 `split_coord` 处插入一个正交台阶，确保引脚出线坐标与方向绝不被破坏。
- **同源共享主干联动**：拖拽某条线的线段时，自动扫描 `adjacent_[base_conn.src]` 中所有同 `(src, sp)` 且共线重叠超过 `1e-3` 的兄弟连线（`siblings`），同步平移它们的对应重叠段，并在首尾段拆分时将 `split_coord` 夹紧在重叠区间内，确保分叉焊点不撕裂。
- **手调锁定与紧缩继承**：提交时打上 `user_modified = true` 与 `RouteMethod::kReuse`；若原线处于 `tight_nudged_conns_` 且常规校验未过，允许沿用 `cfg_.tight_clearance` 复验；仍未过则降级为 `Status::kDisplayOnly` 仍尊重用户手调位置。

### 4.8 `src/solder_joints.cc` — 同源分叉焊点检测

实现 `LocalOrthogonalRouter::ComputeSolderJoints()`（含支持外部等势网表 `conn_net_ids` 的重载）：
- 仅考虑 `Status::kValid` 连线，按 `(src << 32) | sp`（或外部 `conn_net_ids`）分组，仅在组内不同连线之间检测三类连通交点：
  1. **T 型丁字接点**：一条线的内部拐点严格落在另一条线的水平/垂直线段内部；
  2. **共享共线主干分叉点**：两条同网线段的重叠长度大于容差，在重叠区间任一端，两条线均有非零且不同的离开方向；
  3. **同网正交十字交叉**：同一等势网的水平段与垂直段在内部正交相交。
- 每个方向按段数选择有界直接检查或扫描。大组中，`FindInteriorJoints` 让线段在严格内部区间生效，处理同一坐标时先移除、再查询、最后加入；`FindDivergences` 只需查询两个起点中较晚的那个，再镜像坐标重复一次即可覆盖另一端。活动集合按精确轨道及连线 ID 计重，分叉检测还区分离开方向。即使同一条线有多个重叠段，某一段到期也不会误删其他段。
- 计算容差边界时保留原始比较方式。例如 `1 - 0.999 > 1e-3` 与 `0.999 < 1 - 1e-3` 在双精度下结果不同，不能把重叠长度判据替换为严格内部判据。可用 `local.HighFanoutJointsAndTerminalTolerance` 对照两种搜索在转置、反序和容差边界上的结果。
- 每个网先按精确坐标去重，`AppendNonTerminals` 用 X 滑动窗口与 Y 有序多重集合排除本网络的引脚端点，避免每个候选反复扫描全网端点。最后依 `(x, y)` 顺序按双轴 `kEps = 1e-3` 容差保留第一个代表点；近似相等不具传递性，不能提前当作哈希相等。

### 4.9 `src/svg_exporter.cc` — 轻量级 SVG 调试导出

实现 `LocalOrthogonalRouter::ExportRegionToSvg(path, viewport, highlight)`：
- 使用 `std::filesystem::u8path(path)` 支持 UTF-8 中文路径，固定 `std::locale::classic()` 防止本地化小数点逗号污染 SVG。
- 用 `index_.Query(viewport)` 导出视口内模块（浅灰矩形）和引脚（黑圆点）；按升序 `route_ids`（保证输出确定性，对应单测 `ExportRegionToSvgDeterministicOrder`）导出与 `viewport` 相交的连线：异常线标红、高亮线标蓝、普通线 `#667`、`kPending` 用虚线 `Preview()` 渲染。

---

## 5. 为什么这样设计？（设计权衡）

1. **为什么把 `route_segment_editor.cc`、`solder_joints.cc`、`svg_exporter.cc` 从 `local_orthogonal_router.cc` 拆出？**
   - 历史提交 `0a20bb0`（`readability-batch-2`）将外围操作拆分为独立编译单元，使核心调度文件 `local_orthogonal_router.cc` 聚焦于路由管线与校验，降低单文件认知负担。
2. **为什么 `LazyHananAStarSolver` 选择 `thread_local SolverWorkspace` + `run_stamp`？**
   - 在万级连线冷启动（`RouteAllParallel`）下，每条连线都要构建临时网格与 A* 开放集。若每次都 `new`/`std::vector` 分配几十 KB 并 `memset` 清零，内存分配器锁竞争和缓存抖动会成为绝对瓶颈。`thread_local` 让每个工作线程独享一份持久化缓冲区，`run_stamp` 让“清空访问表”从 $O(W \cdot H)$ 降为 $O(1)$ 整数自增。
3. **为什么 `RerouteAffected` 和 `RouteAllParallel` 默认传 `occupied_wires = nullptr`？**
   - 依据 `docs/ARCHITECTURE.md`，实时拖拽必须守住万级 10k 场景 `< 5.0 ms` 的性能红线，高频拖拽时收集周边线段并标记位图会引入额外开销；因此仅在用户显式触发 `AutoRouteConnectors` 或第 6 章不可分簇硬避让绕行时按需开启拥挤感知。

---

## 6. 边界情况与常见坑

- **保留引脚 ID**：`Pin::id` 禁止为 `0` 或 `2147483647u`（`0x7fffffffu`），否则 `ValidatePins()` 会直接抛出 `std::invalid_argument("invalid pin")`。
- **同块自环（`c.src == c.dst`）**：`LazyHananAStarSolver` 专门区分了 `same_block` 时的 `src_escape_blk` 与 `dst_escape_blk`（仅阻挡 `kBlkOther`，允许起点/终点各自逃逸同一块自身缓冲框），确保自环能合法绕出。
- **手调线段与 `kPending`**：`MoveRouteSegment()` 明确拒绝 `Status::kPending` 状态的连线（返回 `false`），防止在后台尚未算完的过时几何上拖拽产生非法状态（参见单测 `MoveSegmentRejectsPending`）。
- **无意义倍增重试陷阱**：当局部窗口内障碍超过 `cfg_.budget` 触发截断时，如果下一轮窗口倍增但按距离截断出的障碍集与上轮完全一致，继续重试毫无意义；`SolveOne` 通过 `ids == prev_obs_ids` 与 `window_capped && attempt >= 1` 早停机制避免了这类性能黑洞。

---

## 本章小结

本章串起了同步布线内核的全部 9 个文件：`local_route_solver.h` 与 `geometry_utils.h` 定义了数据契约与窄缝几何数学；`LazyHananAStarSolver` 用非均匀 Hanan 网格、8-bit 阻塞位图、零分配工作区与三阶段 A* 提供核心避障能力；`LocalOrthogonalRouter` 用四级管线（手调锁定 → 快路径复用 → 局部倍增扩窗 → 外环兜底）与全局复验守住“最小扰动 + 零漏障”底线；`ParallelForIndex`、`MoveRouteSegment`、`ComputeSolderJoints` 与 `ExportRegionToSvg` 则补齐了并发冷启动、手动拖线、焊点识别与可视化调试。

---

## 动手验证

运行本章核心机制对应的 L0 单元测试：

```bash
./out-Release/test_unit LocalObstacleAvoidance
./out-Release/test_unit AdaptiveWindowExpansion
./out-Release/test_unit LazyHananAStarBoundaryCases
./out-Release/test_unit SolveOneCappedWindowEarlyExitAndPass3
./out-Release/test_unit FastReuseAndNoThirdPartyReroute
./out-Release/test_unit ManualSegmentDragAndPreserve
./out-Release/test_unit SolderJointDetection
./out-Release/test_unit ExportRegionToSvgDeterministicOrder
```

如果想直观看到布线结果，可以在 `TestExportRegionToSvgUtf8Path` 中查看 `ExportRegionToSvg` 生成的 SVG 文件结构，用浏览器直接打开即可观察模块、引脚与折线。

---

## 自测问题

1. **为什么 `LocalOrthogonalRouter::SolveOne()` 在调用完 `LazyHananAStarSolver` 后，还要用 `accept()` 回查完整的 `SpatialGridIndex`？**
   <details>
   <summary>查看参考答案</summary>
   为了保证亚毫秒级速度，`SolveOne()` 只把局部窗口内（且受 `cfg_.budget` 截断）的障碍物子集传给求解器。求解器可能为了绕开窗口内障碍而向外绕行，撞上窗口之外的第三方模块。`accept()` 回查全局 `SpatialGridIndex` 能 100% 拦下这种漏网碰撞，把实际撞到的模块 ID 加入 `required` 集合，驱动下一轮窗口扩增与重算，确保绝不把穿模路径误报为 `Status::kValid`。
   </details>

2. **`LazyHananAStarSolver` 的三阶段（Pass 1 / 2 / 3）分别扮演什么角色？什么情况下不会进入 Pass 2/3？**
   <details>
   <summary>查看参考答案</summary>
   Pass 1 是权重 `1.0` 的严格可采纳 A*，步数上限紧凑（常规 2500 / 截断 800），用来快速产出最优低拐点居中路径；Pass 2 在 Pass 1 耗尽步数时启用温和加权（`w=1.15` 或 `1.35`）与大步数上限，解决深层迷宫绕障；Pass 3 在 Pass 2 仍耗尽时用强贪心（`w=2.5`）并临时取消软线拥挤惩罚，快速收口降低 `DisplayOnly` 率。当 `q.occupied_hard == true`（窄缝硬避让绕行）或前序 Pass 不是因为步数耗尽而是彻底无路可走（开放集为空）时，不会进入 Pass 2/3。
   </details>

3. **为什么 `SolverWorkspace` 要引入 `run_stamp`？如果不引入会有什么性能问题？**
   <details>
   <summary>查看参考答案</summary>
   状态数组 `visited_stamp` 和 `closed_stamp` 的大小是 `w * h * 4`，在大窗口下可达数十万个元素。如果每次调用 A*（包括同一条线的 Pass 1/2/3）都执行 `std::fill` 清零，清零本身的内存带宽开销甚至会超过搜索本身。引入单调递增的 `run_stamp` 后，只需把 `run_stamp` 加 1，判断 `visited_stamp[s] == stamp` 即可等价于“本轮已访问”，将初始化开销降为 $O(1)$（仅在 `uint32_t` 溢出时清零一次）。
   </details>

4. **当用户手动拖拽一条同源分叉线的主干段时，`MoveRouteSegment()` 如何避免焊点撕裂？**
   <details>
   <summary>查看参考答案</summary>
   `MoveRouteSegment()` 会扫描源块 `adjacent_[base_conn.src]` 下所有同 `(src, sp)` 的兄弟连线，找出与被拖线段同方向、同坐标（容差 `1e-3`）且存在重叠区间（`> 1e-3`）的线段，将它们与主线一起平移到 `new_coord`；如果拖动的是首段或尾段需要插入正交台阶，还会把共享拆分点 `split_coord` 夹紧在重叠区间内，使兄弟连线保持共线贴合，焊点位置连贯不撕裂。
   </details>
