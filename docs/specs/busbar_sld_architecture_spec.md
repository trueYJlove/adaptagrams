# 线状母线与省网级单线图（SLD）自动排版全栈技术方案

> **适用代码库**：`localroute` 核心布局引擎（`include/localroute/`、`src/`）及桌面工作台（`modules/canvas_core/`、`modules/canvas_render/`、`modules/canvas_widgets/`、`apps/canvas_app/`）  
> **工程约束**：C++17（`-Wall -Wextra` 0 警告）、Qt 5.12.11 兼容、100% 品牌中性（必须通过 `python3 scripts/check_repo_redlines.py`）、现有 V3 控制回路与 Phase E0–E2 电气/混合域零回归。

---

## 1. 目标范围与总体架构

本方案正式纳入**带显式线状母线（Busbar）的电力系统单线图（Single-Line Diagram, SLD）**全栈支持，同时覆盖三类核心业务规模，并打通底层自动排版算法与上层图元/交互/验收预设：

1. **常规输配电网单线图（10–300 节点）**：如 IEEE 9/14/30/39 节点系统，包含多环网、横/竖线状母线、同步发电机（SG）、双绕组变压器、输电线、负荷、三相接地故障分支，以及与励磁/调速等控制回路的混合域混排。
2. **变电站精细主接线**：双母线接线、双母线带旁路、3/2 接线（一个半断路器接线）、母联/分段开关及间隔内串联断路器/隔离开关。
3. **省网级超大规模电网（1,000–5,000+ 节点）**：多电压等级（500 kV / 220 kV / 110 kV）、多厂站分区的大规模环状+辐射混合网。

### 1.1 引擎分流设计（Track A / B / C 并行）

在 `ComputeElectricalLayout`（`src/electrical_layout.cc`）入口新增 **Track C（母线中心分级排版引擎，拆分实现于 `src/busbar_sld_layout.cc`、`src/busbar_sld_substation.cc`、`src/busbar_sld_ring_grid.cc`、`src/busbar_sld_pins.cc`，并复用 `src/electrical_placement_solvers.cc` 几何求解器）**，与现有双轨完全正交：

```text
ComputeAutoLayout / ComputeHybridLayout
  └─ ComputeElectricalLayout (G_phys)
       ├─ has_explicit_busbar && config.enable_busbar_sld_layout
       │    └─► [Track C] sld_detail::TryPlaceBusbarSldTrackC (src/busbar_sld_*.cc)
       │          ├─ C0: 拓扑分解（主环 / 变电站双母线间隔 / 辐射子树）
       │          ├─ C1: 三态分级骨架布局（环网精排 / 变电站间隔 / 省网多级）
       │          ├─ C2: 母线横竖朝向全局决策 + 辐射子树外置
       │          └─ C3: 母线动态伸缩 + 滑动端口归一化 + 0 折直出
       ├─ TryPlaceLadderTrackA 成功
       │    └─► [Track A] 电力电子梯形主干（现有，零改动）
       └─ 否则
            └─► [Track B] Sparse Pivot Stress + 2D VPSC（现有，零改动）
  └─ 下游统一复用：ComputeHybridLayout 控制回路停靠 → Phase E2 三相线束并行 → 正交布线与等势焊点
```

### 1.2 三类场景调度矩阵

| 场景 | 触发条件 | Track C 核心求解器 | 目标时延 | 核心视觉保证 |
| :--- | :--- | :--- | :--- | :--- |
| 常规输配电网（IEEE 9–300） | 含显式母线，`N_bus <= 80` 且非主接线间隔 | Tarjan BCC 提主环 → 平面正交网格对齐 → 共线链拉伸 + 辐射树外置 | `< 5–30 ms` | 环网横平竖直、对称支路成柱、馈线垂直母线 0 折直出 |
| 变电站精细主接线（双母线 / 3/2） | 存在平行主母线对，或同对母线间挂接 `>= 2` 条串联开关间隔 | 锁定双母线平行主轨 → 间隔（Bay）聚类并等距横向排布 → 串联开关共轴对齐 | `< 15 ms` | 双母线严格平行等长、间隔列齐、T 接出线垂直引出 |
| 省网大规模电网（1,000–5,000+） | `N_bus > 80` 或总节点数 `> 400` | 按 `substation_group_id` / `voltage_level_kv` / 社区聚类多级粗化 → 区域宏观 Pivot Stress + 2D VPSC → 区内母线局部精排 | `120–400 ms` | 厂站/电压分区清晰、跨区主干短直、0 重叠 |

---

## 2. 核心 C++ 数据契约扩展（零破坏复用 `LayoutResult`）

现有 `LayoutResult` 已自带 `block_rects`（可回写母线新长度）、`block_quarter_turns`（可回写母线横/竖朝向）和 `block_updated_pins`（可回写滑动后的引脚坐标），因此只需对输入提示与配置做**全默认初始化**的向后兼容扩展。

### 2.1 `include/localroute/layered_layout.h`

```cpp
enum class ElectricalRole {
  kAuto = 0,
  kGroundRef,         // Explicit ground/reference node
  kPowerRail,         // Power rail/positive bus
  kSource,            // Independent or controlled source
  kIsolationBarrier,  // Transformer/optocoupler isolation barrier
  kThreePhaseBundle,  // Three-phase component (A/B/C order-preserving)
  kSensor,            // Voltage/current sensor
  kLoad,              // Terminal load element
  kBusbar,            // NEW: Explicit linear busbar (resizable + sliding pins)
  kTransmissionLine,  // NEW: Series transmission line / feeder segment
  kBreakerSwitch,     // NEW: Circuit breaker / disconnector / bay switch
  kFaultBranch,       // NEW: Shunt fault or grounding branch
};

struct BlockLayoutHint {
  // ... 保留所有既有字段与默认值 ...

  // Busbar / Power-Grid SLD extensions (Phase S0-S3).
  bool is_busbar = false;              // 显式线状母线标记
  bool allow_busbar_resize = true;     // 允许自动排版动态拉伸/缩短母线长度
  bool allow_busbar_pin_slide = true;  // 允许自动排版沿母线重排滑动端口坐标
  double min_busbar_span = 56.0;       // 母线最小跨度（世界坐标 px）
  double busbar_pin_spacing = 24.0;    // 母线相邻挂接点最小间距（世界坐标 px）
  double voltage_level_kv = 0.0;       // 可选：电压等级（用于省网分区/着色）
  Id substation_group_id = 0;          // 可选：所属厂站/变电站分组 ID
};

struct LayoutConfig {
  // ... 保留所有既有字段与默认值 ...

  // Busbar / Power-Grid SLD extensions (Phase S0-S3).
  bool enable_busbar_sld_layout = true;      // 启用 Track C 线状母线单线图引擎
  std::size_t sld_exact_grid_max_buses = 80; // 超过阈值自动切换省网多级求解
  double sld_busbar_end_margin = 16.0;       // 母线首尾端点留白
  double sld_busbar_pin_spacing = 24.0;      // 全局默认母线端口最小间距
};
```

### 2.2 `modules/canvas_core/include/canvas/core/canvas_model.h`

- `BlockShape` 新增 `kBusbar`（与信号路由 `kNarrowBar` 彻底解耦，避免混淆信号总线与电气母线的渲染、命中和连线规则）。
- `BlockKind` 新增 `kBusbar`。
- `CanvasBlockState` 新增可选字段（全部默认初始化，同步接入 `ModelSerializer` JSON 序列化）：
  - `double voltage_level_kv = 0.0;`
  - `localroute::Id substation_group_id = 0;`
  - `bool busbar_auto_resize = true;`

---

## 3. Track C 四阶段核心算法详设（`src/busbar_sld_*.cc`）

所有容器排序均必须满足 C++17 **Strict Weak Ordering**（禁止在 `std::sort` 比较器中使用浮点 `epsilon` 容差），所有坐标计算须对 `NaN/Inf` 做防御性检查。

### Stage C0：拓扑分解与母线/间隔识别

1. **母线与超边收缩**：建立以显式母线（`hint.is_busbar || hint.electrical_role == ElectricalRole::kBusbar`）为核心节点的无向物理图；串联在两根母线之间的纯二端元件链（如 `Bus7 - Line7_8 - Bus8`、`Bus2 - T2 - Bus7`）合并为带长度权重的**母线间链边（BusChainEdge）**。
2. **双连通分量与 2-core 剥离**：运行 Tarjan 算法分离：
   - **主环骨架（Core Biconnected Subgraph）**：所有位于环上的母线及其链边；
   - **辐射外挂子树（Radial Trees）**：仅通过单一割点/母线接入主环的子树（如 `Load_1/2/3`、`Bus4 -> T1 -> Bus1 -> SM_1`、`Bus4 -> B12 -> Fault_A/B/C -> R -> GND`）。
3. **变电站主接线间隔识别（Substation Bay Detection）**：
   - 检测共享同一对同电压等级主母线 `(B_top, B_bot)` 且之间存在 `bays.size() >= 2 && bays_with_breaker >= 2` 条并行串联开关间隔支路（每条间隔含 `1–7` 个串联元件；含断路器的串联间隔及双母线联络间隔允许串联 `kIsolationBarrier` 隔离/变压器元件，仍严格拒绝 `kTransmissionLine` / 源 / 负荷 / 接地 / 故障支路；若无出线间隔则要求全部母联间隔长度 `<= 3` 且仅由 `kBreakerSwitch` / `kIsolationBarrier` 组成；单个母联开关不会单独触发 Mode 2）；
   - 将此类结构打包为 `SubstationBayCluster`，标记为变电站模式。

   - 变电站串联路径按邻接查找结果判空，抽头引脚按显式可选值判空。注：虽然 `busbar_sld_substation.cc` 内部接受编号 `0`，但 `LocalOrthogonalRouter` 保留引脚 ID `0`（与 `0x7fffffffu`）为哨兵值且 `busbar_sld_pins.cc` 会跳过 `my_pin == 0`，业务与测试注册引脚时仍应使用正整数 ID。

### Stage C1：三态分级骨架布局

在精排分支中，无母线独立连通分量也先检查内部重叠，再按更新后的包围盒参与装箱；分离时沿用双轴 VPSC，不改引脚姿态。分量内若单向端口正对另一端的避障区且不存在对向窄缝通道，则复用同一分离与母线端口重投影流程，保留两端净空。已可用的对向窄缝仍服从原路由判定；这是候选改善，不是可布通性证明。

1. **模式 1：中小型环网正交精排（`N_bus <= config.sld_exact_grid_max_buses`）**
   - 提取最长外围主环（或最大平面环面），将环上母线按拓扑跳数和链边元件数均匀映射到二维正交整数网格 `(gx, gy)`；
   - **共线主干对齐**：对于顶边/底边连续多段输电链（如 `Bus2 - T2 - Bus7 - Line7_8 - Bus8 - Line8_9 - Bus9 - T3 - Bus3`），强制锁定同一 `gy` 行，元件按水平间距均布；
   - **对称立柱对齐**：对主环左右两侧并行下降支路（如 `Bus7 - Line5_7 - Bus5 - Line4_5 - Bus4` 与 `Bus9 - Line6_9 - Bus6 - Line4_6 - Bus4`），锁定对应母线同列 `gx`、同层级 `gy` 对齐；
   - 将链边上的中间元件（输电线、变压器、断路器）沿两点连线等距展开，自动按连线方向设置水平（`qt = 0`）或垂直（`qt = 1`）朝向；若该串联链路沿平行于端接母线主轴方向行进（横向链路连接横向母线，或纵向链路两端均为竖向母线），自动执行**垂直走廊偏移**（多行/多列环网向环心内侧偏移，多回线按同向从偏移基准外推排布并同步加宽对应相邻行距/列距保护带），使长边出线的母线以对称 1 折 90° L 形角点干净接入，杜绝 3 折回钩压过母线文字或擦过端部斜线；
2. **模式 2：变电站精细主接线模式（`src/busbar_sld_substation.cc`）**
   - 锁定主母线对为水平平行轨（`qt = 0`），上下轨间距由最长断路器串联间隔高度 + 上下连线余量决定；
   - 按间隔（Bay）顺序从左到右等距排布各串联断路器/刀闸列（无侧向 T 接馈线时基础列距取 `90 px`），每列内所有串联元件与主母线上下直挂的本地径向元件（`SG`、负荷、并联支路）共同对齐至同一间隔列中心 `col_x`，使母线上下对侧端口坐标完全重合、视觉合并为单焊点并实现 0 折垂直串联；超出间隔数的本地径向元件外溢排布至母线空闲外翼，且为接收直接跨站来线的主母线预留来线侧翼宽度并在侧翼不对称度 `<= 2.5 * flank_step` 时做围绕间隔中线 `mid_x` 的对称等长均衡；
   - 3/2 接线中间 T 接出线统一**水平向右**（`ox = 1.0, oy = 0.0`，从 `anchor_right`）引出至主变/出线端子，母联/分段开关居中放置；Mode 3 下存在跨站邻边的主母线直挂出线（`external_deg`）通过 `OrderRadialsAlongMainRail` 置于母线左右外翼并依据宏观 `external_peer_dir` 按目标水平方位排布（负 `dx` 在左、正 `dx` 在右，跨侧对向纵线放最外侧拐角，无水平偏移的纵向外联自动偏好与对侧主母线水平外联相反的空翼）；当启用 `cfg.auto_rotate_physical_components == true`（默认 `false`）、全站非主母线器件允许 4 态自由旋转且外部跨站引力满足 `pull_a - pull_b > 10.0` 将原 `bus_a` 拉向下方时，L2 后精排自动翻转 `bus_top` / `bus_bot` 极性并逆序同步间隔与 T 接位置，同时在重投影时保留主母线外侧端口朝向（`clamp_unaligned_face = false`）。
3. **模式 3：省网超大规模多级布局（`src/busbar_sld_layout.cc`，`N_bus > 80` 或总节点 `> 400`）**
   - **L1 宏观粗化**：优先按 `substation_group_id`；未分组部分按 `(is_busbar, voltage_bucket, degree, id)` 种子与启发式亲和度评分（`1..4`）执行**优先队列贪心 BFS 边界扩张**聚类（目标 `32` 节点、上限 `40` 节点、每簇母线上限 `min(cfg.sld_exact_grid_max_buses, 12)`，仅合并 `<= 2` 节点的孤立非母线碎簇，无固定最小 5 节点下限）。未分组簇一旦已包含母线，即把 `kTransmissionLine` 视为站间边界，仅吸收为端点而不穿过其切入相邻变电站，避免双母线厂站被拦腰拆分。
   - **L2 区域展开（`PlaceSupernodesDigColaAndRows`）**：对每个连通分量执行**去二次 U 型弓形 PivotMDS**（将谱第 2 主轴正交化于 `{1, cx, cx^2}`）+ 通用 **Dig-CoLa 约束应力主化**（多电压等级在每轮 Stress 迭代内沿 Y 轴带区间投影，单电压/无标注图自然退化为无约束 2D PivotMDS + Stress）并归一化全分量 `X` 坐标系；随后在各电压带内对自由垂向坐标执行 `{1, cx, cx^2}` 线性/二次弓形去趋势并融合跨带边界净牵引与同源邻域平滑得到带内纵向序 `eta`，按 **列桶均分分排 + 全局 3 轮双向带内 2-opt 交换** 在 `[0.55, 2.05]` 均衡宽高比约束下按跨行/跨列超边代价最小化优选列数 `C`，再经 **离散列槽格点对齐 `col_center[0..C-1]`**（满员行直接 1:1 映射列槽、局部缺口行采用带步长限制的单调 DP 匹配最优空槽、单节点行 `k == 1` 取无碰撞居中重心，异构超大节点回退全行紧缩 `1D-VPSC`）对齐成纵列笔直、零行内空洞与左右悬挑且横向与纵向多行通道分别按区间扫描重叠深度 `max_cut` / `max_v_cut` 自适应递增加宽（带 `W/H >= 0.55` 护栏）的厂站网格，多孤岛再经 2D 货架装箱；
   - **带内 2-opt 的顺序**：每轮先正向扫描相邻行，再交换行内相邻节点，最后反向扫描相邻行。反向仅改变行对的访问顺序，行对内仍按相同顺序试探；代价降幅不超过 `1e-9` 时撤销交换。
   - **L3 区内精排**：先测得各厂站真实包围盒并在 L2 后回传跨区向量 `external_peer_dir` 触发 Mode 2 极性与侧翼方位微调，并依据真实跨区连线方向重投影厂站母线滑动端口（Mode 2 主母线保持外侧朝向）；
   - **全局 2D VPSC 终检**：保证全图 0 重叠，整体耗时控制在 `400 ms` 内。

### Stage C2：母线横/竖朝向全局决策与辐射子树外挂

1. **母线朝向决策**：对每根未锁定朝向的母线，统计所有主干链边的入射轴向权重（按等权 `1.0` 比较水平权重 `W_h` 与垂直权重 `W_v`，平局按电力单线图惯例默认水平；多列环网顶行挂有源端子树时叠加水平边权重 `wh += 1.0`，从而偏向竖向母线 `prefer_vert = (wh > wv)`）：
   - `W_h > W_v` → 设为**竖向母线**（`quarter_turns = 1`，主轴沿 Y，左右直出水平主干线，如 `Bus2/Bus7/Bus8/Bus9/Bus3`）；
   - `W_v >= W_h` → 设为**横向母线**（`quarter_turns = 0`，主轴沿 X，上下直出垂直馈线，如 `Bus4/Bus5/Bus6/Bus1`）。
2. **辐射子树外挂**：
   - 计算主环几何质心 `C_ring`，每根母线的外挂首选方向为背离 `C_ring` 且垂直于母线主轴的空白侧（如 `Bus5`/`Bus6` 向下挂 `Load_1`/`Load_2`，`Bus4` 向下挂 `T1-Bus1-SM_1` 与三相故障支路，`Bus8` 向右/上挂 `Load_3`）；
   - 多棵子树共挂同一母线时，按子树包围盒宽度沿母线主轴做 1D 无重叠排布，绝不侵入主环内部；
   - 三相分相故障支路（如 `Fault_A/B/C` 并联）识别为并行分支列，保持等距对称排列并复用 Phase E2 三相线束对齐。

### Stage C3：母线自适应伸缩、滑动端口与正交直出

1. **收集投影坐标**：对每根 `allow_busbar_resize == true` 的母线，收集全部相连支路对端端口在母线主轴上的坐标 `{t_k}`；在 `clamp_unaligned_face = true` 下对侧向共线邻近节点同样限制平滑偏置，防止母线朝同行邻居过拉伸；严格遵循电力单线图规范：**所有支路引脚仅允许分布在母线两条长边（水平母线为 `kUp`/`kDown`，竖向母线为 `kLeft`/`kRight`），禁止从母线轴向端头直插**；同轴共线邻居自动均衡分配至较空闲长边并保持母线对称居中。
2. **1D 最小间距约束**：对 `{t_k}` 按确定性序排序（`t_ideal` 升序，次键依次为 `phase_index`、`peer_block`、母线自身 `pin_id`），对间距小于 `spacing` 的不同连接端口执行对称 1D 推开（或同侧并列、对侧共享同一点）；在定长母线有界重投影（`!can_resize`）阶段，对单邻边直连、邻近母线侧面的本地 1 跳对齐引脚（`is_local_aligned`）优先保持原 `t_ideal` 锚定，仅将冲突的远端跨站引脚分配至最近可用空槽区间（容不下时回退全局 1D VPSC 推开），防止本地 `SG`/负荷被外线推挤产生 Z 形微折；
3. **动态更新母线外框**：
   - `span_min = min(t_k) - end_margin`
   - `span_max = max(t_k) + end_margin`
   - 若 `span_max - span_min < min_busbar_span`，向两侧对称补足至 `min_busbar_span`；
   - 保持母线厚度恒定（取输入矩形钳制至 `[4.0, 24.0]` px；`BlockRegistry` 默认 `6.0 px` 命中盒 / `4.5 px` 视觉线宽），写入 `LayoutResult::block_rects`。
4. **回写滑动端口**：将母线上每个挂接引脚的归一化坐标写入 `LayoutResult::block_updated_pins`：
   - 横向母线：`pin.x = (t_k - span_min) / (span_max - span_min)`，`pin.y = is_top_branch ? 0.0 : 1.0`，`pin.dirs = is_top_branch ? kUp : kDown`；
   - 竖向母线：`pin.y = (t_k - span_min) / (span_max - span_min)`，`pin.x = is_left_branch ? 0.0 : 1.0`，`pin.dirs = is_left_branch ? kLeft : kRight`；
5. **收尾校验与布线**：执行一次受保护的 2D VPSC（不破坏母线与直出支路的共轴对齐），随后进入现有 `RouteElectricalNetsAndValidate`（及 Phase E2 三相线束），实现母线出线 0 拐角直连。

---

## 4. UI 全栈打通规范（`canvas_core` / `canvas_render` / `canvas_widgets`）

### 4.1 线状母线图元（`BlockShape::kBusbar`）渲染与交互

- **视觉规范**（`block_symbol_painter.cc`、`canvas_render_pipeline_host.cc`、`render_passes.cc` 三处一致）：
  - 主体为 `4.5 px` 粗实线（默认深灰/深蓝 `#0f172a` 或按 `voltage_level_kv` 映射色），在首端绘制标准单线图短斜线标记（`///`），支持横/竖旋转（`quarter_turns = 0/1`）。
  - 未连接时的默认占位端口隐藏或仅在悬停时高亮，**已连线节点在母线交点处绘制小实心节点圆点**（复用现有等势焊点风格）。
- **单轴拉伸交互**（`canvas_hit_test.cc`、`canvas_mouse_move.cc`、`canvas_editing.cc`）：
  - 选中 `kBusbar` 时仅在主轴两端显示 2 个拉伸手柄；拖拽两端仅沿主轴伸缩长度（不改变母线厚度），且原有连线引脚按世界坐标保持不动并自动重新归一化到新外框中（纳入 Undo/Redo 原子事务）。
- **动态滑动端口吸附建口**（`canvas_wiring_commit.cc` / `canvas_wiring_drag.cc` / `canvas_wiring_heal.cc` / `canvas_mouse_press_primary.cc`）：
  - 用户从任意物理元件拉线并悬停/释放到 `kBusbar` 本体任意位置时，自动沿母线主轴吸附最近网格点（`grid_snap`），动态为母线新增一个物理端口并完成连线（无需提前手工设置引脚数）。

### 4.2 电力系统单线图元件库（`Electrical / Power Grid`）

在 `BlockRegistry` 中注册 7 类标准矢量元件，并同步实现 `BlockSymbolPainter` 矢量绘制与 2x 图元库缩略图：

| `type_id` | 名称 | 默认形状 / 角色 | 默认引脚与符号特征 |
| :--- | :--- | :--- | :--- |
| `builtin.power.busbar` | Busbar | `kBusbar` / `kBusbar` | 横向 `120 × 6`，动态滑动物理端口，端部 `///` 标记 |
| `builtin.power.sync_generator` | Sync Generator (SG) | `kSumCircle` / `kSource` | `40 × 40` 正圆，内绘 `SG` 或正弦波符号，单物理出线口 |
| `builtin.power.load` | Power Load | `kStandardRect`（无框矢量） / `kLoad` | `32 × 36` 空心倒三角负荷箭头，单物理进线口 |
| `builtin.power.transmission_line` | Transmission Line | `kStandardRect` / `kTransmissionLine` | `56 × 14` 细长空心矩形输电线段，左右双物理口 |
| `builtin.power.two_winding_xfmr` | Two-Winding Transformer | `kStandardRect` / `kIsolationBarrier` | `44 × 44` 双交叠圆环（内绘 `Y` / `Δ` 绕组标识），双物理口 |
| `builtin.power.circuit_breaker` | Circuit Breaker | `kStandardRect` / `kBreakerSwitch` | `28 × 28` 断路器/故障开关（`×` 或小方框断口），双物理口 |
| `builtin.power.three_phase_fault` | Three-Phase Fault | `kStandardRect` / `kFaultBranch` | `48 × 36` 三相短路故障模块，三相物理端口 |

### 4.3 三大内置验收预设（`canvas_presets_electrical.cc` & `MainWindow`）

1. **`LoadPresetIeee9BusWithFault()`**：完整复现 IEEE 9 节点单线图（`Bus1`–`Bus9`、`SM_1/2/3`、`T1/2/3`、`Load_1/2/3`、`Line4_5/4_6/5_7/6_9/7_8/8_9` 及 `Bus4` 下挂三相故障分支 `Fault_A/B/C + R + GND`），以凌乱初态加载，一键 Auto Arrange 验收。
2. **`LoadPresetSubstation32Bay()`**：双平行主母线 + 3 个完整 3/2 串联断路器间隔 + 出线 T 接，验收变电站主接线模式。
3. **`RunProvincialGridBench` 与 `LoadPresetProvincialGrid3000()`（Preset `-11`）**：`bench_large_scale provincial_grid [3000|5000]` 程序化生成 3,000 / 5,000 节点多电压等级省网（验收 `< 400 ms` 与 0 重叠）；画布预设 `-11` 采用邻接网格近平面三级电网拓扑（30×500kV + 60×220kV + 60×110kV 共 150 座变电站、3,000 模块、3,531 连线，150 座变电站均具独立 `substation_group_id`，纵向级联自然采用 `Bus_B -> Bus_A` 极性、同级联络采用 `Bus_A -> Bus_A` 且仅在相邻层级边界实施降压下送；初态按跨层级双射置换与站内错位初始化且所有符号统一使用与 `BlockRegistry` 一致的规范 `qt = 0` 引脚定义，使上母线负荷在自动排版后旋转为 `qt = 2` 朝上、下母线负荷保持 `qt = 0` 朝下），验证端到端自动排版 + 全量并行回退布线 `< 200 ms` 与均衡宽高比（`<= 2.2:1`）。

---

## 5. 四阶段迭代路线图（Phase S0–S3）与硬性验收门禁

每个阶段独立提交、独立验收，均须通过以下通用门禁：
- 核心库与 L0 单测以 `g++ -std=c++17 -O2 -Wall -Wextra -pthread` 编译 **0 warning**，全部测试 100% PASS；
- Qt 5.12.11 工程编译通过，全部 Qt `ctest` 通过；
- `python3 scripts/check_repo_redlines.py` 返回 `REPO_REDLINES_PASS`。

| 阶段 | 交付内容 | 核心修改文件 | 专项验收指标 |
| :--- | :--- | :--- | :--- |
| **Phase S0** 契约与母线基建 | 扩展 `layered_layout.h`、`canvas_model.h`；实现 `BlockShape::kBusbar` 渲染、单轴拉伸与连线动态滑动建口；注册 7 类电网单线图元件与矢量符号 | `layered_layout.h`, `canvas_model.h`, `block_registry.cc`, `block_symbol_painter.cc`, `canvas_render_blocks.cc`, `canvas_render_pipeline_host.cc`, `render_passes.cc`, `canvas_editing.cc`, `canvas_wiring_commit.cc`, `canvas_wiring_drag.cc`, `canvas_wiring_heal.cc` | 母线可单轴拉伸、连线任意吸附建口、Undo/Redo 原子生效；7 类元件图元库与画布所见即所得；既有全量 L0 零回归 |
| **Phase S1** Track C 环网精排 | 新增 `src/busbar_sld_*.cc` 实现 C0/C1(模式1)/C2/C3；接入 `ComputeElectricalLayout` 分流；内置 IEEE 9-Bus + 故障分支一键验收预设 | `src/busbar_sld_*.cc`, `src/electrical_layout.cc`, `canvas_presets_electrical.cc`, `tests/local_router_busbar_test.cc`, `tests/ui/ui_test_layout_and_power.cc` | IEEE 9-Bus 凌乱初态一键排版：0 重叠、主环对称横平竖直、母线自动横竖定向与动态伸缩、馈线直出、耗时 `< 5 ms` |
| **Phase S2** 变电站主接线 | 在 C0/C1 增加双母线与 3/2 接线间隔识别与平行双轨求解器；内置 3/2 接线变电站预设与单测 | `src/busbar_sld_substation.cc`, `canvas_presets_electrical.cc`, `tests/local_router_busbar_test.cc`, `tests/ui/ui_test_layout_and_power.cc` | 双母线严格平行等长、断路器间隔列齐无交叉、出线 T 接水平向右引出、耗时 `< 15 ms` |
| **Phase S3** 省网千级与混合域 | 实现 C1(模式3) 多级粗化与分区展开；联调 `ComputeHybridLayout` 电网+控制回路混排；补齐 3k/5k 省网压测与 `docs/ARCHITECTURE.md` 同步 | `src/busbar_sld_layout.cc`, `src/hybrid_layout_coordinator.cc`, `tests/bench_large_scale.cc`, `tests/local_router_busbar_test.cc`, `docs/ARCHITECTURE.md` | 5,000 节点省网 `< 400 ms`、0 重叠、混合控制回路正确外侧停靠、全量回归与红线全绿 |
