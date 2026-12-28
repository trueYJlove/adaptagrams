# 分层自动排版（Auto Arrange）功能行为规格

本文档为 `local_orthogonal_router` 仓库分层自动排版子系统的品牌中性权威行为规格，与真实源码（`include/localroute/layered_layout.h`、`src/layered_*.cc`、`modules/canvas_core/`、`modules/canvas_widgets/canvas_auto_arrange.cc`、`modules/canvas_widgets/canvas_edit_commands.cc`）保持 1:1 对齐。

> **架构与决策导航**：系统分层与全量 API 总览见 [ARCHITECTURE.md](../ARCHITECTURE.md)；设计权衡见 [ADR-0004](../adr/0004-v3-layered-auto-arrange-architecture.md)；画布交互总规见 [canvas_ui_spec.md](canvas_ui_spec.md)。

---

## 1. 触发入口、作用域与规模政策

| 场景 | 触发条件 | 作用域与行为 |
| :--- | :--- | :--- |
| **全图一键自动排版** | 工具栏“自动排版”或 `Ctrl+Shift+A`，当前选中模块 `< 2` | 对当前页全部未锁定模块执行全图排版（支持 10,000+ 模块规模；已解除 `> 2000` 拒绝截断）；排版前后保持当前视窗缩放与平移位置不变，由 L0 质心回锚实现原地居中稳定重排 |
| **局部子图自动排版** | 框选/多选 `>= 2` 个模块后触发 | 仅对选中模块及其内部连接执行排版；未选中外部块与外部 `Area` 设为严格不可动固定障碍物（遵循 [ADR-0003](../adr/0003-minimal-perturbation-drag-over-preserve-alignment.md)），采用两级消重叠求解；排版前后保持当前视窗缩放与平移位置不变 |
| **预算熔断保护（信号、电气、混合域）** | 可移动模块（不含锁定障碍）、各层 Area 代理与跨层虚节点的合计数超过 `LayoutConfig::max_total_nodes_budget`（默认 `60000`） | 置 `LayoutResult::skipped_due_to_budget = true` 并通过状态栏提示用户改用局部框选，不修改画布状态 |
| **大图可读性引导** | 全图排版模块数 `>= 1500` 落盘后 | 状态栏温和建议将高内聚模块归入 `Area` 或子系统以提升可读性 |

---

## 2. L0 纯 C++17 核心排布管线（`src/layered_*.cc`）

整体按弱连通分量（WCC）与有限深度嵌套 `Area` 森林拆解：孤立块沉底按紧凑网格收拢；多节点连通分量不超过 2 个时纵向排列，超过 2 个且单列总高 `total_stack_h > max_comp_w / target_component_aspect_ratio`（即单列宽高比 `W/H < target_component_aspect_ratio`，默认 `1.6`）时自动启用行优先 **2D 货架装箱（Shelf Packing）**收拢为横向矩形（设 `<= 0.0` 可恢复纯单列竖排），每个多节点连通分量确定性执行以下五阶段：

### 2.1 语义反馈破环与保守顺时针自动翻转（`layered_layering.cc`）

1. **延迟感知语义打分（FAS）**：优先反转具有回流语义的边，权重叠加：`is_state_or_delay == true`（`+6`）、源仅左出/目标仅右入（`+4`）、已翻转块（`+3`）、目标为左边界端口（`+2`）。
2. **保守纯反馈单链自动翻转（`auto_flip_feedback`）**：
   - 在每个非平凡强连通分量（SCC）内检索全 `(1,1)` 度数、允许翻转（L0 `src/layered_layering.cc` 校验 `allow_auto_flip == true` 且非左右边界接口；“非子系统/模型引用块、且 `quarter_turns % 4 == 0` 未旋转”由 L3 `canvas_auto_arrange.cc` 在生成 `BlockLayoutHint::allow_auto_flip` 时前置过滤）的极大简单路径 $C$；
   - **严格无歧义门禁**：仅当移除 $C$ 后 SCC 剩余子图**严格无环**（杜绝双闭环共用传感器等多环耦合 SCC 误翻前向核心块），且路径方向不逆转入口/出口主干、语义/端向评分显著胜出时才接受翻转；
   - 被接受链上的未翻转模块通过 `FlipBlockPinsHorizontal()` 执行与 `canvas::core::TransformBlockPins(..., flip_horizontal=true)` 完全一致的水平镜像（`pin.x = 1.0 - pin.x`，`kLeft <-> kRight` 互换，`kUp`/`kDown`/`pin.y`/`pin.id` 不变），下置于主链下方按右向左独立通道排布（**零反馈虚节点**），并经 `LayoutResult::block_flipped_states` 与 `block_updated_pins` 回传。

### 2.2 规模自适应拓扑分层与全局网表压缩（`layered_layering.cc`）

| 连通分量规模 | 分层策略 | 高扇出与虚节点治理 |
| :--- | :--- | :--- |
| **$N \le 2000$**（且 `enable_network_simplex_layering = true`） | Gansner（1993）**Network Simplex 最小边长分层**：紧生成树割值交换（设 `min(max(64, 4*V), 4000)` 迭代上限与零差防循环计数），左边界节点经虚拟超源高权重（`10000`）钉在第 0 列 | 1. **高扇出外围总线**：同源 `NetKey` 扇出 $\ge$ `global_net_fanout_threshold`（默认 `15`）且跨度 $> 3$ 层的信号不拆入主图虚节点，改铺顶/底外围水平总线；<br>2. **同源共享 `NetKey` 虚节点链**：启用 `enable_shared_net_dummies` 时，同一 `(src_block, src_pin)` 跨多层仅在各中间层插入 1 个共享虚节点与水平直通轨 |
| **$N > 2000$** | 拓扑最长路径分层 + 4 轮 $O(k(V+E))$ **逆拓扑右推启发式**（将非左边界多级辅助前驱链整体右推贴紧消费者） | 同上，单连通分量总节点预算超限时提前熔断；另支持可选 `flow_right_to_left` 水平镜像复用同一 LTR 求解器（`ComputeLayeredLayoutRtl`，供混合域闭环控制区调用） |

### 2.3 端口代理、超边去交叉与 2020 勘误版 Brandes–Köpf 对齐（`layered_placement.cc`）

1. **北/南端口代理与活动 N/S 引脚占位**：由共享辅助函数 `ClassifyNorthSouthSide()` 与 `ComputeNorthSouthClearanceParams(cfg)` 统一约束三阶段 N/S 间距参数（`obs_clear`、`pref_stub >= 16.0`、`min_stub >= 8.0`、`ns_port_pad >= max(pref_stub, min_stub + obs_clear)`）；在 `layered_layering.cc` 中扫描实际连线端点为活动北/南连线模块在 `top_ext`/`bot_ext` 预留 `ns_port_pad`；排布前按 `Pin::dirs` 与位置映射北/南口为互相分离的虚拟纵序偏置键（如多北口按 `pin.x` 严格保序），消除多北/南口交叉键碰撞，并将其排除在东西向水平拉直对齐之外。
2. **超边跨度交叉优化**：按左端节点顺序、端口排序键和 `net_key` 分组，每组只保留排序后的中位右端口（偶数取靠后者）。树状数组（Fenwick Tree）按分组顺序执行 $O(E \log E)$ 交叉计数；$N > 2000$ 时扫描轮数封顶 $\le 4$ 轮并跳过邻接交换（即使 $N \le 2000$，单层节点数 `> 128` 时也跳过该层的成对邻接交换）；L3 在 `scope_count > 500` 时将 `max_crossing_sweeps` 封顶为 `4`，并在局部选中模式下关闭 `respect_areas`。启用 `preserve_mental_map_ties` 时，同层平局优先按原始中心 `orig_center_y` 升序决胜以保护空间记忆。
3. **2020 勘误版尺寸与端口感知 Brandes–Köpf**：按 Brandes–Walter–Zink（2020）Alg. 3a + Alg. 3b 编码（显式迭代栈实现以彻底免疫万级图栈溢出，分离块内基线计算与类别 DAG 拓扑 `shift` 传播以消除跨类别嵌套重叠），叠加 Rüegg（GD 2015）`inner_shift` 使互连端口精确对齐至同一 Y 坐标；四向（UL/UR/DL/DR）平衡取中值，并对多扇出非虚节点优先偏向最高目标端口以减少四叉分支十字分线。
4. **Post-BK N/S 垂直引出空间补足（$O(V + E)$）**：在 BK 平衡与同层非重叠扫描完成后，对存在邻层 N/S 入边且无 `E->W` 入边锚定 Y 的非虚节点执行单遍扫描，基于统一 `pref_stub` 并带对称近邻窗口守卫（对 `E->N/S` 与受 `E->W` 出边锚定的 `N/S->W` 仅微调近邻窗口内节点，对双向引出冲突弃置单边强推）与同列向下非重叠传递，在不拉歪远距水平锚定块的前提下补足垂直引出净空。
   - **短折微调**：仅启用 BK、直线对齐和分层走廊的控制图，在反馈链处理后检查纵差不超过 5 个世界坐标单位的正向东西口边（含长边端部）。优先移动左端，失败再试右端。已对齐的中心线组整体平移，每组最多 8 个节点，每节点最多 12 段邻边、最多移动一次；不移动虚通道、反馈节点或分量上下边界，不打破列内行距，不将邻边反向或变成新的短折。组内有南北口约束、非中心线直连或净空不足则放弃。含锁定块、有效 Area、物理或母线提示的请求以及包含全局总线的分量不执行微调。该步骤为有界局部优化，不保证全部连线拉直。

### 2.4 走廊超边分轨与直出契约（`layered_channel_router.cc` + `local_orthogonal_router.cc`）

1. **动态走廊定宽与端头净空**：相邻列 $L \leftrightarrow L+1$ 依据最大并发不同 `NetKey` 垂直轨数 $T_{\max}(L)$ 与信号标签宽度 `EdgeLayoutHint::label_width` 计算间隙（受 `base_col_gap` 与 `max_col_gap` 约束）；走廊左右两端净空严格满足 `>= corridor_end_clearance`（`canvas_widgets` 同步取 `max(pin_stub, min_dst_stub, buffer)`）。
2. **方向感知 HCG 分轨、邻层 N/S 共干线与精准端点**：`RouteLayeredCorridors` 使用 Post-Snap 实际矩形边界与 `PinPosition(rect, updated_pin)` 生成精确起止点（**严禁对首尾端点做 `grid_snap`**）：
   - `AssignCorridorTrackX()` 先将左右出线坐标 `left_ys`/`right_ys` 按 `kCrossEps` 原地去重（避免 1 对 $K$ 同源扇出将 1 次物理交叉误计为 $K$ 次），按 Y 重叠区间划分为局部簇：对 $C \le 128$ 构建立体 HCG 并经 Kahn 拓扑排序（破环时同步扣减未放置前驱 `out_weight`）与区间兼容性分轨，当狭窄走廊中 HCG 传递链导致单轨距低于 `4.0 px` 且区间着色轨数更少时自动压缩回退，对下行/上行束彻底消除伪交叉；对 $C > 128$ 大簇自动切换方向感知 $O(C \log C)$ 区间着色兜底以保证万级复杂度边界；
   - 除常规 `E->W` 及反馈回流边（`is_reverse_corridor`）外，相邻零虚节点 `E->N/S` 与 `N/S->W` 边经 `ClassifyNorthSouthSide` 识别与 `col_bands` 同列垂直间隙校验后纳入直出走廊：同一列间间隙存在多组不同 `net_key`（如同侧多 N/S 端口或对向南/北端口）时按无交叉 X/朝向序分层错开水平折点 Y（`>= 4.0 px`，并禁止共享间隙走 `ns_direct_l`；间隙不足时整组安全回退 `fallback_set`）；单网络且对端 Y 落入安全区间时直接走 1-bend L 形直连；与同源 `E->W` 分支共存时汇入共享 `NetKey` 竖直干线 `xk`（近直线微折亦优先复用 `xk`），消除双干线闭环与共线重叠。
3. **全局复验与兜底闭环**：L0 路由器提供 `ApplyLayeredRoutesBatch()`，逐条调用 `ValidateAndSimplifyRoute()` 复验后以 `Status::kValid`、`RouteMethod::kLayered` 与 `user_modified = false` 发布（后续拖块仍可正常触发增量避障重布）；未通过复验者以及自环、跨 `Area`、反馈折返边等统一合并进 `fallback_route_conns` 交由 `AutoRouteConnectors` 兜底。兜底路径仅在确认降级为 `kDisplayOnly` 时生成展示折线，不覆盖求解失败原因和重试计数；引脚重合仍返回 `kFailed`，不绘制零长度展示线。
4. **异步批次的失败语义**：`ApplyLayoutBatch` 与 `ApplyLayeredLayoutAndFallback` 在写入前校验本批仍存在的全部模块矩形和引脚。校验失败时不执行移线、删线或后台换代。若分层兜底求解抛错，恢复涉及的模块、邻接关系、索引和路线后向调用方报告异常；普通拖动不需要整图副本。
5. **全图重算的失败语义**：同步 `RouteAllParallel` 无论保留还是重置手工路线，若在初次求解或后续分轨绕行中抛出异常，均将所有连线恢复到调用前的状态（含从未发布、待算和紧缩净空），调用方可重试。该保证不扩展到逐线增量接口。

---

## 3. 复杂画布边界、嵌套区域与质量门禁

1. **局部固定障碍两级消重叠（`ResolvePartialLayoutAgainstFixedObstacles`）**：
   - **Tier 1**：对碰撞外部固定障碍物（未选中块 / 非归属 `Area`）的选中子图，在局部半径内按位移平方和递增搜索最近零碰撞整体平移向量，命中时同步平移全部 `layered_routes`，零变形保留列对齐；
   - **Tier 2**：在密集围困无法整体落位时清空 `layered_routes` 转兜底布线，保持全部固定障碍物绝对静止，按确定性扫描顺序为各选中模块就近避让（支持跨越小于块宽的固定障碍窄缝）。
   - **外连线保护**：跨越实际可动集、排版前为 `kValid` 的连接必须在本批仍为 `kValid`，包括另一端为已选锁定块的情况。第一次提交不满足时先完整回滚，再按左、右、上、下尝试一格平移，必要时以向上取整至网格的 `max(2 × obstacle_buffer, corridor_end_clearance)` 重试四向，最多八次。平移同步作用于直出线路和跟随注释，重验固定障碍与坐标范围，不降低路由约束。仍失败则提示并保持原位置、路线、选择和历史；成功时只记一次撤销。不保证穷尽所有可行布局。
2. **有限深度树形嵌套 Area 装箱（`max_area_nesting_depth = 3`）**：
   - 祖先无需有直属块。折叠时先从直属成员表移出超深节点，再向保留祖先追加；新建祖先键不得跨越仍在使用的表迭代器。每个模块只归入一个保留节点，输入顺序不因重哈希改变。
   - L3 自动识别严格包含关系的父子 `Area` 树（深度超过上限时折叠超深叶层），部分交叠非包含冲突组自动降级为扁平排布；
   - L0 由深至浅（自底向上）递归完成内层 `Area` 装箱与超节点抽象，顶层定位后再自顶向下回传世界坐标并重算各层紧凑包围盒。
3. **可选文本适配与质量回归门禁**：
   - `resize_to_fit_content`（默认 `false`）启用时按 `min_content_width` 放宽显值块宽（不低于 `5×5` 下限）；
   - `enable_quality_gate`（默认 `false`）启用时对比排版前后重叠块对数、近似交叉数、预估拐点数与曼哈顿总线长：若原图零重叠且综合改善 $< 5\%$，设置 `skipped_by_quality_gate = true`、跳过修改并在状态栏提示用户。任何模式开启门禁后，重叠对数增加也会拒绝候选。电气和混合域使用[全图端点估算](electrical_hybrid_layout_spec.md)，不按分区分别否决。

---

## 4. `kAsync` 零拷贝提交与单步原子 Undo/Redo

- **全图和选区预检**：完成选区避障、Area 和附注位置计算后，校验候选模块矩形与网格覆盖、引脚合法性及 ID 集合、注释矩形与候选折线坐标。坐标必须有限且在 `[-1e7, 1e7]` 内。预检失败仅在状态栏提示；不改路由、视觉状态、注释、选区、保存点或撤销/重做栈，不发送后台布局更新。
- **单锁无 `Clone()` 提交**：`AsyncLocalRouter::ApplyLayeredLayoutAndFallback(moves, pin_updates, layered_routes, fallback_conns)` 直接在主线程 `model_` 完成全量批处理与局部兜底后，同一把锁内执行 `FlushCoalescedEditsLocked()` 并按严格 FIFO 顺序入队 `kUpdateBlockPins -> kMoveBatch -> kSetRoute`，彻底消除 `Clone()` 内存峰值与多线程抢跑。
- **单步回放（`EditPayload::Kind::kAutoArrange`）**：`Ctrl+Z / Ctrl+Y` 恢复模块矩形、引脚和路由。视觉部分只记录有变化的翻转与旋转（`layout_poses`）、被清除的手工斜线标记（`layout_cleared_diagonals`）及 Area 和跟随注释的前后矩形（`layout_annotation_rects`，同时支持 `target_block_id` 与 `target_area_id`）。回放时按 ID 更新并清理受影响的内容预览缓存，不回写整份视觉记录或注释，不覆盖后续写入的仿真值、端口值显示开关和文本。
- **空操作**：全图和局部排版均按落地结果逐项精确比较模块及注释矩形、引脚、姿态、手工斜线标记，以及各路线的点列、手工锁定、状态、算法和结果。仅求解计数或耗时变化不入栈；不改变选区、保存点、撤销或重做分支。即使位置不变，清除手工标记等真实编辑仍须单步可撤销。
- **历史裁剪**：大文档按 `auto_layout_max_undo_snapshots`（默认 `3`，配置热重载调小时立即裁剪存量）修剪最旧快照的自动路由。任一方向包含手工走线的连线保留前后两份快照，撤销恢复精确手工点列，重做使用排版后的状态；其余路线按复原后的块位和引脚重新计算。

---

## 5. 核心外置配置真值表（`config/InteractionConfig.json` -> `auto_layout`）

| 字段 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `base_col_gap` / `max_col_gap` | `60.0` / `360.0` | 相邻列基础/上限走廊宽度（px） |
| `wire_channel_step` / `row_gap` | `12.0` / `32.0` | 走廊并发线轨步长 / 同列竖向行距（px） |
| `corridor_end_clearance` / `obstacle_buffer` | `16.0` / `8.0` | 走廊左右端引出净空与穿层垂直净空对齐缓冲（px；注：L0 C++ `LayoutConfig` 裸结构体默认值为 `14.0`，`InteractionConfig.json` 与 `DefaultAutoLayoutConfig()` 默认值为 `16.0`） |
| `dummy_track_height` / `self_loop_headroom` | `18.0` / `24.0` | 穿层虚节点水平轨道高度与自环顶部留白（px） |
| `enable_shared_net_dummies` / `global_net_fanout_threshold` | `true` / `15` | 共享 `NetKey` 虚节点链与高扇出外围总线扇出阈值 |
| `enable_layered_channel_routing` / `enable_network_simplex_layering` | `true` / `true` | 走廊超边直出布线与中小图 Network Simplex 分层开关 |
| `enable_port_aware_bk` / `auto_flip_feedback` | `true` / `true` | 2020 勘误版端口感知 BK 与保守反馈链自动水平翻转 |
| `preserve_mental_map_ties` / `respect_areas` | `true` / `true` | 平局原 Y 序位继承与有限深度 Area 树形装箱开关 |
| `enable_quality_gate` / `resize_to_fit_content` | `false` / `false` | 可选质量回归门禁与可选参数宽容度适配 |
| `max_total_nodes_budget` / `max_area_nesting_depth` | `60000` / `3` | 全图共享节点数硬上限（等于上限可执行，超限不返回局部布局）与嵌套 Area 最大层数 |
| `target_component_aspect_ratio` | `1.6` | 多节点连通分量超过 2 个时 2D 货架装箱的目标宽高比（`<= 0.0` 恢复纯单列竖排；支持 `InteractionConfig.json` 持久化） |
| `auto_layout_max_undo_snapshots` | `3` | 顶层交互配置：大文档撤销快照上限 |

> 注：`config/InteractionConfig.json -> auto_layout` 另持久化了 `component_gap`、`area_padding`、`grid_snap`、`max_crossing_sweeps`、`pull_sources_right`、`align_sinks_right`、`align_ports_straight` 以及 4 项母线 SLD 字段（`enable_busbar_sld_layout`、`sld_exact_grid_max_buses`、`sld_busbar_end_margin`、`sld_busbar_pin_spacing`）。
