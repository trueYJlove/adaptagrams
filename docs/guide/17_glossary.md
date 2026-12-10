# 第 17 章：全仓中英术语表（Glossary）

## 使用指南

本术语表收录了 `local_orthogonal_router` 仓库在路由引擎（L0）、自动排版（V3 / Electrical / Busbar SLD）、无头领域内核（L1）、渲染与交互管线（L2）及商业工作台（L3）中反复出现的核心概念。

阅读其他章节或源码时，若遇到不熟悉的英文缩写、算法专有名词或架构术语，可直接按表格中的**代码符号**与**首次出现章节**双向回溯。

---

## 核心术语对照表

| 中文术语 | 英文术语 | 代码符号 | 一句话解释 | 首次出现章节 |
| :--- | :--- | :--- | :--- | :--- |
| 正交布线 | Orthogonal Routing | `LocalOrthogonalRouter` | 仅使用水平与垂直线段连接模块端口并避开障碍物的布线方式 | 第 01 章 |
| 最小扰动原则 | Minimum Disturbance | `RerouteAffected()` | 拖动模块时仅重算直接关联连线，非关联第三方连线保持绝对静止 | 第 01 章 |
| 绞杀者模式 | Strangler-Fig Pattern | `modules/canvas_core/` 等 | 通过逐步抽取 L1/L2 无 GUI 模块并保留过渡转发头，渐进替换旧单体 UI 的演进策略 | 第 12 / 14 章 |
| 分层依赖有向无环图 | Layered Dependency DAG | `scripts/check_repo_redlines.py` | 严格约束 `L0 (local_router) ← L1 (canvas_core) ← L2 (render/interaction) ← L3 (canvas_widgets) ← L4 (canvas_app)` 单向依赖 | 第 01 章 |
| 静态红线门禁 | Static Redline Gate | `scripts/check_repo_redlines.py` | 自动化检查 Qt 5.12.11 禁用 API、品牌中性化、DAG 违规与零测试钩子泄漏的脚本 | 第 02 章 |
| 均匀空间网格索引 | Spatial Grid Index | `SpatialGrid<Item>` / `SpatialGridIndex` | 将二维世界坐标按固定网格边长分桶，实现近 $O(1)$ 局部障碍与线段查询 | 第 04 章 |
| 超大块溢出桶 | Overflow Bucket | `SpatialGrid::overflow_` | 当单个矩形覆盖超过 1024 个网格单元时，将其归入独立溢出桶以避免网格爆炸 | 第 04 章 |
| 懒惰哈南网格 | Lazy Hanan Grid | `LazyHananAStarSolver()` | 仅针对局部窗口障碍物按需构建非均匀正交坐标线与阻塞位图，替代全图可见性图 | 第 05 章 |
| 最小剩余拐点启发式 | Min Remaining Bends Heuristic | `MinRemainingBends()` | 结合曼哈顿距离与四方向旋转下最少剩余 90° 拐点数的严格可采纳 A* 启发函数 | 第 05 章 |
| 窄缝自适应缓冲 | Pinched Buffer | `PinchedBuffer()` | 当两模块净距小于 `2 * buffer` 但未侵入本体时，平滑收缩有效缓冲允许安全出线 | 第 05 章 |
| 端口直出/直入引线 | Pin Stub / Min Dst Stub | `Config::pin_stub` / `Config::min_dst_stub` | 端口离开与进入模块时的首选与硬性最小直线段长度，用于避让入线实心箭头 | 第 05 章 |
| 外环兜底降级 | Outer Loop Fallback | `MakeOuterLoopFallback()` | 模块重叠或超预算无法常规避障时，生成满足端口方向的确定性展示级折线并标为 `Status::kDisplayOnly` | 第 05 章 |
| 同源分叉焊点 | Solder Joint | `ComputeSolderJoints()` | 同一源引脚或同一等势网多条连线分叉处绘制的实心圆点，用于区分连通与跨线 | 第 05 章 |
| 局部通道分轨 | Channel Nudging | `ChannelNudger` | 在单次重算或冷启动末尾，将同通道重合的不同信号中间段按安全净宽等距错开 | 第 06 章 |
| 网络键（信号源键） | Net Key | `NetKey { src_block, src_pin }` | 标识信号源头的二元组：同 `NetKey` 扇出允许共享主干，不同 `NetKey` 强制分轨 | 第 06 章 |
| 固定锚定轨道 | Fixed Anchor | `ChannelNudger` 只读锚点 | 增量分轨中保持 100% 静止的非关联邻线与用户手调锁定线（`Route::user_modified == true`） | 第 06 章 |
| 不可分簇硬避让绕行 | Unseparable Cluster Detour | `Request::occupied_hard` | 窄缝紧缩至 `tight_clearance` 仍放不下多条线时，触发 A* 将他线视为硬阻挡另寻通道 | 第 06 章 |
| 双副本状态隔离 | Dual-Copy Isolation | `AsyncLocalRouter` | 主线程操作 `model_`，后台线程独享 `Clone()` 副本，通过 FIFO `pending_ops_` 同步避免锁竞争 | 第 07 章 |
| 代际版本丢弃 | Generation Stale Discard | `AsyncLocalRouter::generation_` | 每次拓扑变更递增代际号，自动回滚并丢弃后台尚未消费的过期旧代路由结果 | 第 07 章 |
| 杉山分层排版框架 | Sugiyama Layered Layout | `ComputeLayeredLayout()` | 面向有向控制/数据流图的经典四步排版：去环、分层、去交叉、坐标分配与走廊布线 | 第 08 章 |
| 延迟感知反馈弧集 | Delay-Aware FAS | `src/layered_layering.cc` | 去环阶段优先切开含延迟/积分器的真实反馈回路，并保守翻转纯反馈单链以消除虚节点 | 第 08 章 |
| 网络单纯形分层 | Network Simplex Layering | `src/layered_layering.cc` | 在 $N \le 2000$ 规模下求解全局最小边长总和的经典线性规划分层算法 | 第 08 章 |
| Brandes-Kopf 对齐 | Brandes-Kopf (2020 Errata) | `src/layered_placement.cc` | 线性时间水平/垂直坐标对齐算法，结合迭代显式栈拉直主干信号线 | 第 08 章 |
| 水平约束图走廊分轨 | HCG Corridor Routing | `RouteLayeredCorridors()` | 在相邻层间走廊内构建水平约束图并按 Kahn 拓扑分轨，避免多条跨层折线重叠 | 第 08 章 |
| 等电位网（等势网） | Equipotential Net | `BuildConnectionNetIds()` | 无向物理守恒连接通过并查集聚合的同电位网络，共享母线并统一生成 T 型焊点 | 第 09 章 |
| Ho-Vijayan-Wong 直角斯坦纳树 | HVW-RSMT | `src/electrical_steiner_net.cc` | 基于 Prim MST 与 L 型动态规划的近似最小直角斯坦纳树算法，用于多端等势网布线 | 第 09 章 |
| 稀疏地标多维尺度变换 | Sparse PivotMDS | `src/electrical_placement_solvers.cc` | 利用最远点地标 BFS 做线性时间图谱嵌入，为一般无向电气图提供无二次弓形的初始坐标 | 第 09 章 |
| 变量投影分离约束 | VPSC (1D / 2D) | `RemoveOverlapsVpsc2D()` | 基于池相邻违背算法（PAVA）的高效去重叠求解器，以最小位移消除所有矩形冲突 | 第 09 章 |
| 混合域闭环协同 | Hybrid Layout Coordination | `ComputeHybridLayout()` | 上方排布无向物理主回路、下方按传感/驱动锚点自动选择 LTR/RTL 排布闭环控制区的混合调度器 | 第 09 章 |
| 单线图（母线接线图） | Single-Line Diagram (SLD) | `src/busbar_sld_layout.cc` | 电力系统工程标准画法，以粗实线母线为核心，用单条线表达三相电网拓扑 | 第 10 章 |
| Tarjan 双连通分量 | Tarjan BCC | `src/busbar_sld_ring_grid.cc` | 识别电网主环骨架与外挂辐射子树，以及变电站双母线平行间隔簇的核心图论算法 | 第 10 章 |
| 有向约束布局 | Dig-CoLa | `PlaceSupernodesDigColaAndRows()` | 在应力主化迭代中叠加电压等级 Y 轴区间投影，实现 500/220/110 kV 省网分层展开 | 第 10 章 |
| 统一语义块目录 | Block Registry | `BlockRegistry::Default()` | 全仓唯一的内建语义块元数据真相源，驱动元件库、快速插入与混合端口校验 | 第 11 章 |
| 四级滞后对齐引擎 | 4-Tier Snap Engine | `SnapEngine` | 按 `Port > Center > Edge > Grid` 优先级与双向滞后锁存计算拖拽对齐辅助线 | 第 11 章 |
| 增量事务撤销栈 | Scoped Command Stack | `CommandStack` / `ScopedTransaction` | 上限 101 步、支持 `MergeId` 连续微调合并与异常回滚的无头命令引擎 | 第 11 章 |
| 零白底透明渐隐交叉 | Tunnel Crossing | `TunnelCrossingMath` | 两条不同源正交线相交时，下层线在交叉点两端渐隐至 `alpha=0`，透出真实底层背景或 Area 色彩 | 第 12 章 |
| 跨线跳线弧 | Line Hop | `CrossStyle::kHop` | 两条不同源正交线相交时，在交叉点处绘制半圆拱桥以标识“跨过不连通” | 第 12 章 |
| 像素级装饰线宽 | Cosmetic Pen | `MakeCosmeticPen()` | 无论画布如何缩放始终保持固定物理像素宽度（如 1px）的 Qt 画笔模式 | 第 12 章 |
| 离屏内容预览缓存 | Content Preview Cache | `RenderCacheManager` | 按设备像素比（DPR）与模型版本号缓存子系统缩略图的离屏 LRU 位图池 | 第 12 章 |
| 交互工具状态机 | Interaction Tool FSM | `InteractionController` / `IInteractionTool` | 将选择、拖拽、拉线、框选、缩放、格式刷等 12 种手势解耦为无 QWidget 可测状态机 | 第 13 章 |
| 行内编辑快捷键守卫 | Inline Editing Guard | `ShortcutRegistry::Resolve()` | 当用户正在编辑模块名或参数表达式时自动屏蔽单字母画布热键，防止误触发 | 第 13 章 |
| 无头交互测试宿 | Headless Test Driver | `CanvasTestDriver` | 在 `tests/interaction/` 中实现 `IInteractionHost`，零 `QWidget` 驱动完整工具交互测试 | 第 15 章 |
| 友元测试对等体 | Friend Test Peer | `CanvasTestPeer` | 仅编译进 L3 测试目标的友元类，集中承载全部 UI 探测与模拟钩子，保证生产头文件零泄漏 | 第 15 章 |

---

## 自查清单

如果你已经能够顺畅回答下面 3 个问题，说明这些术语已经内化成你的工程直觉了：

<details>
<summary>1. <code>NetKey</code> 和 <code>Equipotential Net</code> 在语义上有什么区别？</summary>

`NetKey {src_block, src_pin}` 用于**有向控制信号**：同一输出引脚扇出的多条线共享同一 `NetKey`；而 `Equipotential Net`（等电位网）用于**无向物理守恒域**：只要多条物理线在同一个物理域内通过共享引脚连通，无论谁是 `src` 谁是 `dst`，都会经并查集合并为同一个等电位网。

</details>

<details>
<summary>2. 为什么 <code>Tunnel Crossing</code> 强调“零白底透明间隙（<code>alpha=0</code>）”？</summary>

如果简单地用白色矩形盖住下层线段来画交叉缺口，一旦交叉点位于带底色的 `Area` 区域框上方，就会露出一块丑陋的白色补丁。`TunnelCrossingMath` 通过分段线性截断与渐隐，让下层线段真正透明消失，使底层的 `Area` 色彩自然透出。

</details>

<details>
<summary>3. <code>CanvasTestDriver</code> 和 <code>CanvasTestPeer</code> 分别服务于哪一层测试？</summary>

- `CanvasTestDriver` 服务于 **L2（`test_canvas_interaction`）**，通过实现 `IInteractionHost` 在零 `QWidget` 环境下测试 12 个无头交互工具；
- `CanvasTestPeer` 服务于 **L3（`test_canvas_ui` 与 `bench_canvas_smoke`）**，通过 `friend` 声明访问 `CanvasWidget` 与 `MainWindow` 私有状态，在不污染生产头文件的前提下驱动真实 Qt 工作台回归测试。

</details>
