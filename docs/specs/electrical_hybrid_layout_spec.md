# 电气无向图与混合域自动排版工程架构规格书（Spec）

**版本**：v1.0  
**适用代码基线**：Auto-Arrange V3（`layered_layout` + `LocalOrthogonalRouter` + `ChannelNudger`，全量 L0 单测通过）  
**核心目标**：在**零改动、零回归现有 V3 控制有向图引擎**的前提下，为纯物理/电气无向图及数模混合闭环图（如 Boost/Buck/H 桥/三相逆变器 + 控制回路）提供独立的自动排版与正交布线子系统。

## 1. 设计原则与五条不可妥协的红线

1. **纯控制有向图零回归**：当画布中物理边占比 $r_{\text{phys}} = 0$ 时，顶层调度器直接透传现有 `ComputeLayeredLayout()`，行为与性能与当前 V3 完全一致。
2. **绝不静默修改网表拓扑**：自动排版（Auto-Arrange）只改变图元几何位置、合法朝向与走线折点，**严禁**静默增删接地符号、电源符号、网络标签或断开/合并逻辑连接（例如将大扇出地网转为局部标签，参考 [Weave (2026)](https://arxiv.org/html/2607.03835v1) 的做法仅可作为独立的显式重构工具，不得混入自动排版）。
3. **候选不等于可发布路线**：电气与混合排版先筛选候选，路由器在正式提交时按当前引脚和净空复验。被拒绝的连线交给兜底路由，不能只因候选已通过就标成有效。
4. **多物理域语义隔离**：直流电势（上正下负）Y 轴软锚定严格限定在 `PhysicalDomain::kElectrical`，绝不作用于 `kMechanical`、`kThermal`、`kTwoPhase` 等其他物理域，避免把机械参考点或热沉误拉至底部地轨。
5. **工程合规红线**：全部新增代码与文档严格遵循 Qt 5.12.11 API 兼容约束、仓库 DAG 依赖方向与品牌中立规范，确保 `scripts/check_repo_redlines.py` 零告警通过。

### 几何验收的三道边界

| 阶段 | 负责校验 | 不通过时 |
| --- | --- | --- |
| 排版候选 `ValidateAndSimplifyOrthoRoute` | 坐标、端点与方向、正交性、自接触和候选障碍物；不代替终点最短直入要求 | 放弃该候选或转兜底 |
| 正式提交 `ApplyLayeredRoutesBatch` → `ValidateAndSimplifyRoute` | 按现行端口和障碍索引复验整线，含终点直入、近端净空与第三方障碍规则 | 返回被拒绝的已有连接 ID，不发布该候选；上层决定兜底或受保护批次回滚 |
| 分轨局部 `ValidateNudgedMiddleSegment` | 在已验收路线基础上检查受影响的三段、端部约束与自接触 | 拒绝本次微调；不把三段检查用作任意新路线的发布许可 |

例如终点要求直入 10、缓冲 4，无遮挡的 9 单位末段可能通过候选筛选，仍须被正式提交拒绝；10 与 11 在同一构型中应通过。见 `local.MinDstStubArrowClearance`。这也不同于 `CheckLayoutUpdates` 的输入预检异常，或 `RestoreRoute` 遇到过期端点降为待重算。

## 2. 顶层分流架构与模块隔离

在自动排版入口提供轻量级顶层调度函数 **`ComputeAutoLayout()`**（声明于 `include/localroute/electrical_layout.h`），直接依据现有 L1/L3 物理域建模字段计算物理边占比 $r_{\text{phys}} = |E_{\text{phys}}| / \max(1, |E|)$，实施硬分流：

| 场景分类 | 判定条件 | 路由目标引擎 | 路由方法标记 | 对现有 V3 控制引擎的影响 |
| :--- | :--- | :--- | :--- | :--- |
| **纯控制有向图** | $r_{\text{phys}} = 0$ | 现有 `ComputeLayeredLayout()` | `RouteMethod::kLayered` | **零改动**，100% 保持原路径 |
| **纯物理/电气无向图** | $r_{\text{phys}} = 1$ | `ComputeElectricalLayout()`（内部优先检查 Track C `TryPlaceBusbarSldTrackC`，否则分流 Track A / Track B） | `RouteMethod::kElectrical` | **完全隔离**，仅复用 VPSC 与路由器基础件 |
| **数模混合闭环图** | $0 < r_{\text{phys}} < 1$ | `ComputeHybridLayout()` | 分区标记 `kElectrical` / `kLayered` | **仅需在 Phase E2 为 V3 增加可选 RTL 镜像开关**（默认 LTR 不变） |

### 模块文件规划

| 文件路径 | 职责说明 | 阶段 |
| :--- | :--- | :--- |
| `include/localroute/local_route_solver.h` | 在 `enum class RouteMethod` 追加 `kElectrical` | Phase E0 |
| `include/localroute/layered_layout.h` | 为 `BlockLayoutHint`、`EdgeLayoutHint`、`LayoutConfig`、`LayoutResult` 追加带默认值的向后兼容扩展字段（含电气/混合与母线 SLD 配置项） | Phase E0–S3 |
| `include/localroute/electrical_layout.h` | 声明 `ComputeAutoLayout()`、`ComputeElectricalLayout()`、`ComputeHybridLayout()` 及等势网/Steiner 树公共接口 | Phase E0–E2 |
| `src/electrical_placement_solvers.h / .cc` | 共享 PAVA 1D-VPSC（`Solve1DVpsc`）、统一扫描线最小重叠轴 2D-VPSC（`RemoveOverlapsVpsc2D`）、去二次弓形 `ComputePivotMdsInit` 与 `RunPivotStressIterations` | Phase E1–S3 |
| `src/electrical_layout_internal.h` | 电气排版与净空布线内部共享数据结构、工具函数及子模块接口声明 | Phase E0–E2 |
| `src/electrical_layout.cc`（拆分：`electrical_track_a_ladder.cc`、`electrical_track_b_pivot.cc`、`electrical_post_placement.cc`） | 实现 `ComputeAutoLayout()`、Track C→A→B 分流、轨道 A 梯形/骨架对齐、轨道 B Sparse Pivot Stress、电势 Y 锚定、Hub 端口重分配与 8 态朝向优化 | Phase E0–S3 |
| `src/electrical_net_routing.cc`（拆分：`electrical_steiner_net.cc`） | 实现并查集等势网合并、Rail 识别剥离、HVW-RSMT、错位 3 路 T 节点、三相并行线束与 `FlatRectGrid` 避障校验回退 | Phase E0–E2 |
| `src/hybrid_layout_coordinator.cc`（拆分：`hybrid_layout_internal.h`、`hybrid_layout_control_zone.cc`、`hybrid_layout_corridor.cc`） | 实现数模分区、上下走廊布局、闭环 RTL 流向自适应与跨域走线协同 | Phase E2 |
| `modules/canvas_core/`（控制器与文档层） | 透传 `canvas_model.h` 物理域字段、接入 `ApplyLayoutBatch` 旋转同步与 `EditPayload::Kind::kAutoArrange` Undo 快照 | Phase E0–E1 |

## 3. 数据契约与 L0/L1/L3 接口对齐

**预算与质量判定**：`max_total_nodes_budget` 是一次排版请求的共享硬上限，等于上限可执行。真实可动模块（含停靠块）、分层虚节点和 Area 代理各计一次，锁定模块不计。控制分量不能重复使用先前分量已消耗的余额。超限返回 `skipped_due_to_budget`，整批无可应用的几何、姿态或走线。

电气与混合域仅在显式启用 `enable_quality_gate` 时计算 `quality_before/after`。混合域不对物理区、控制区分别判定，等最终走廊合并后再比较。对两侧都用当前引脚坐标，统计端点曼哈顿距离和双轴错位的预估折点（每边 2 个）；不假定物理边有左右方向。边数不超过 400 时计入不共端模块的端点弦严格交叉数。代价沿用分层权重：交叉 × 200 + 折点 × 30 + 长度 × 0.1。此处是同口径布局估值，不是回退路由完成后的实测总线长。重叠对数增多，或原图无重叠且代价未低于原值的 95%，均拒绝并清空可应用结果，保留估值供诊断。默认门禁关闭，不增加这项估算开销。

### 3.1 复用现有 L1/L3 物理域模型（无需改动用户数据模型）

当前 `modules/canvas_core/include/canvas/core/canvas_model.h` 与 `canvas_geometry_core.h` 已具备完整物理域描述，控制器层直接透传至 L0：

| 现有 L1/L3 字段 | 所在文件 | 透传至 L0 的语义映射 |
| :--- | :--- | :--- |
| `CanvasBlockState::kind == BlockKind::kPhysicalComponent` | `canvas_model.h` | `BlockLayoutHint::is_physical = true` |
| `CanvasBlockState::domain` / `secondary_domain` (`PhysicalDomain`) | `canvas_model.h` | `BlockLayoutHint::physical_domain` / `secondary_physical_domain` |
| `CanvasBlockState::physical_signal_pins` | `canvas_model.h` | 区分物理守恒端口与有向控制端口（用于混合元件如受控源、传感器、IGBT 栅极） |
| `CanvasBlockState::quarter_turns` / `flipped` | `canvas_model.h` | `BlockLayoutHint::quarter_turns` / `is_flipped` |
| `CanvasSignalState::type == SignalType::kPhysical` | `canvas_model.h` | `EdgeLayoutHint::is_physical = true`（无向守恒边） |
| `CanvasSignalState::domain` | `canvas_model.h` | `EdgeLayoutHint::physical_domain` |
| `PortRotationMode::kPhysical` | `canvas_geometry_core.h` | L0 与 L3 共用刚性引脚旋转逻辑，严禁重排物理引脚序号 |

### 3.2 L0 增量结构体契约（全默认值向后兼容）

```cpp
// include/localroute/local_route_solver.h
enum class RouteMethod { kNone, kReuse, kSimple, kNative, kLayered, kElectrical };

// include/localroute/layered_layout.h (新增轻量枚举与扩展字段)
enum class LayoutPhysicalDomain { kNone = 0, kElectrical, kMechanical, kThermal, kTwoPhase };

enum class ElectricalRole {
  kAuto = 0,
  kGroundRef,          // 显式接地/参考节点
  kPowerRail,          // 电源母线/正轨
  kSource,             // 独立或受控电源
  kIsolationBarrier,   // 变压器/光耦等电气隔离器件
  kThreePhaseBundle,   // 三相器件（A/B/C 保序）
  kSensor,             // 电压/电流传感器
  kLoad,               // 终端负载元件
  kBusbar,             // 显式线状母线（可伸缩 + 滑动引脚）
  kTransmissionLine,   // 串联输电线/馈线
  kBreakerSwitch,      // 断路器/隔离开关/间隔开关
  kFaultBranch         // 并联故障或接地支路
};

struct BlockLayoutHint {
  // ... 保留全部现有 V3 字段 ...
  bool is_physical = false;
  LayoutPhysicalDomain physical_domain = LayoutPhysicalDomain::kNone;
  LayoutPhysicalDomain secondary_physical_domain = LayoutPhysicalDomain::kNone;
  ElectricalRole electrical_role = ElectricalRole::kAuto;
  int quarter_turns = 0;               // 当前 0..3 顺时针 90 度旋转态
  std::uint8_t allowed_orientations_mask = 0x01;  // bit[0..3]=0/90/180/270, bit[4..7]=flipped+0/90/180/270
  bool orientation_locked = false;     // true 时禁止自动旋转与翻转
  bool allow_port_side_reassign = false;

  // Busbar / Power-Grid SLD extensions (Phase S0-S3).
  bool is_busbar = false;
  bool allow_busbar_resize = true;
  bool allow_busbar_pin_slide = true;
  double min_busbar_span = 56.0;
  double busbar_pin_spacing = 24.0;
  double voltage_level_kv = 0.0;
  Id substation_group_id = 0;
};

struct EdgeLayoutHint {
  double label_width = 0.0;
  double label_height = 0.0;
  bool is_physical = false;
  LayoutPhysicalDomain physical_domain = LayoutPhysicalDomain::kNone;
  int phase_index = -1;                // 三相保序索引：0=A, 1=B, 2=C，-1=非三相
};

struct LayoutConfig {
  // ... 保留全部现有 V3 字段 ...
  bool flow_right_to_left = false;     // Phase E2：V3 可选 RTL 水平镜像模式，默认 LTR
  bool enable_electrical_layout = true;
  bool auto_rotate_physical_components = false;  // 默认关闭或显式开启，保护元件文字/图标朝向
  std::size_t rail_fanout_threshold = 6;         // 识别高扇出母线/地轨的度数阈值
  std::size_t ladder_max_blocks = 120;           // 优先启用梯形/骨架对齐的规模上限

  // Busbar / Power-Grid SLD extensions (Phase S0-S3).
  bool enable_busbar_sld_layout = true;
  std::size_t sld_exact_grid_max_buses = 80;
  double sld_busbar_end_margin = 16.0;
  double sld_busbar_pin_spacing = 24.0;
};

struct LayoutResult {
  // ... 保留全部现有 V3 字段 ...
  std::vector<std::pair<Id, int>> block_quarter_turns;  // 仅当旋转态变化时写入
  RouteMethod primary_route_method = RouteMethod::kLayered;
  std::unordered_map<Id, RouteMethod> route_methods;    // 按连线记录路由方法（如混合域分区标记）
};
```

### 3.3 旋转/翻转与 Undo 原子落盘契约

当 `ComputeElectricalLayout()` 启用 `auto_rotate_physical_components` 并产生 `quarter_turns` 或 `flipped` 变更时，必须遵守以下原子契约：

1. **引脚变换同源**：L0 计算新朝向下的引脚坐标时，必须复用与 L3 `TransformBlockPins(..., PortRotationMode::kPhysical)` 完全等价的刚性旋转数学模型。
2. **原子批次落盘**：复用现有 `ApplyLayoutBatch` / `ApplyLayeredLayoutAndFallback` 管线，在同一事务中一次性提交 `block_rects`、`block_quarter_turns`、`block_flipped_states`、`block_updated_pins` 与 `layered_routes`（标记为 `RouteMethod::kElectrical`）。
3. **Undo/Redo 无退化**：在 `EditPayload::AutoArrangePayload`（`EditPayload::Kind::kAutoArrange`）中记录 `before_block_pins`、`after_block_pins` 与 `layout_poses`（`LayoutPoseChange`：`id`、`before_flipped`、`after_flipped`、`before_turns`、`after_turns`），确保撤销操作可完整恢复块姿态、引脚位置与既有路由，不退化为 `kPending`。

## 4. 核心算法流水线设计

### 4.1 等势网合并与 Rail 识别剥离（防毛球塌缩）

无向物理网络中多条物理线连接在同一电气节点上属于同一等势网（Equipotential Net）。

1. **并查集等势网构建**：遍历所有 `EdgeLayoutHint::is_physical == true` 的连接，以 `(block_id, pin_id)` 为端点做 Union-Find，生成无向超边（Hypernet）集合。
2. **Rail 识别**：满足以下任一条件的等势网标记为 Rail：
   - 显式连接至 `ElectricalRole::kGroundRef` 或 `kPowerRail`；
   - 网络扇出度数 $\ge \text{rail\_fanout\_threshold}$（默认 6），且具备“多支路共底/共顶回流”特征（如 Boost 转换器底部公共回流线）。
3. **布局期剥离与布局后重建**：
   - 摆位阶段将 Rail 超边从距离矩阵中临时剔除，避免高扇出地网把所有元件拉成中心团块（毛球塌缩）；
   - 摆位完成后，中小规模电路在主回路顶部/底部绘制水平直母线，并用最短垂直支线就近接入元件端口；超大规模电路（母线跨度过长或支路拥挤）直接交由 `LocalOrthogonalRouter` 路由，**绝不删改网表**。

### 4.2 三轨互补摆位引擎（Track C 优先 + 梯形/骨架对齐 + Sparse Pivot Stress）

`ComputeElectricalLayout()` 首先检查是否存在显式线状母线且 `enable_busbar_sld_layout == true`，若是则优先分流至 **Track C（`sld_detail::TryPlaceBusbarSldTrackC`，详见 [busbar_sld_architecture_spec.md](busbar_sld_architecture_spec.md)）**；否则按电路形态在 Track A / Track B 间自动判定：

| 轨道 | 适用拓扑 | 核心算法 | 视觉效果 |
| :--- | :--- | :--- | :--- |
| **轨道 A：梯形/SPQR 骨架对齐** | `blocks.size() <= ladder_max_blocks` 且具备明显电源→负载串联主干与并联支路（如 Boost/Buck/半桥/全桥/滤波梯形网） | 借鉴 [Template-Based SPQR-Tree](https://www.techrxiv.org/doi/pdf/10.36227/techrxiv.21769298) 与 [PowSyBl Single Line Diagrams](https://powsybl.readthedocs.io/projects/powsybl-diagram/latest/single_line_diagrams/layout/layout.html) 母线思想：以所有非并联 `kSource` 块为起点（仅在串联回溯竖向并联电源邻接或无电源兜底时偏好度 `<= 1` 的叶节点）提取电源到负载的最长串联主干排成顶部水平行（左源右载），按 `nt = spine_axis_y - py_off` 精确对齐水平引脚 Y 轴并仅在 Track A 通过 `RemoveOverlapsVpsc2D(..., preserve_unmoved_axes=true)` 保留未移动轴不二次重吸附；跨接主干与底轨的并联器件按 `ElectricalRole`（源 → 传感器 `kSensor`/受控混合块 → 普通无源 → 负载 `kLoad`）有序垂直挂接在对应主干节点下方，底部回流母线 `bus_y` 按对称下垂量 `bottom_drop = max(top_drop, max_shunt_bottom_pad + stub_dist + obs_buf)` 居中包夹并联支路并清障底部标签（无显式 `GND` 亦可独立成立；若含显式 `kGroundRef` 则自动置于对称 `bus_y` 下方且顶部引脚 X 对齐最左非地回流端子，保证度数 `<= 3`） | 精准还原教科书级电力电子原理图（顶部水平串联引脚共线直连 + 垂直严格居中的并联支路 + 底部对称平直回流线与紧凑无 4 路十字交汇） |
| **轨道 B：Sparse Pivot Stress + VPSC** | 一般无向网状图、非梯形复杂拓扑，或 `blocks.size() > ladder_max_blocks` 的中大规模电路 | 符合条件时（`non_chain_cnt >= 4 && chains.size() >= 8`）先执行串联链收缩（`BuildTrackBChainContraction` / `ExpandTrackBContractedChains`）；选取自适应地标 Pivot（默认上限 `50`、收缩态 `40`、`m > 1000` 降为 `16`），基于剥离 Rail 后的图测地距离迭代最小化加权 Stress（默认 `20` 轮、收缩态 `28`、`m > 1000` 降为 `8`），执行宽高比均衡（`BalanceEmbeddingAspectRatio`）与 `RemoveOverlapsVpsc2D(..., preserve_unmoved_axes=false)` 去重叠对齐网格；收尾按需运行 `ReassignHubPhysicalPorts`（`allow_port_side_reassign`）与 `AlignLocalPinCorridors` | $O(k \cdot (V + E))$ 线性近似复杂度，1k–10k 规模下布局舒展、无重叠且宽高比均衡 |

### 4.3 仅限电气域的直流电势 Y 轴软锚定（规避两类数学退化）

对于轨道 B 布局，若元件属于 `LayoutPhysicalDomain::kElectrical`，可引入温和的直流电势 Y 轴软引力（高电势偏上、地轨偏下），但必须内置两项数学护栏：

1. **隔离孤岛虚拟耦合桥**：对标记为 `ElectricalRole::kIsolationBarrier`（变压器、光耦等）的原副边端口之间注入极小电导虚拟边（如 $g_{\text{virt}} = 10^{-3}$），确保拉普拉斯矩阵 $L$ 在存在电气隔离孤岛时非奇异（$\det(L) \ne 0$），杜绝 `NaN` 崩溃。
2. **分段隔离阶梯排版（`TryPlaceIsolatedLadderComponent`）**：当单个连通分量包含单个 `ElectricalRole::kIsolationBarrier` 将电路划分为原/副边隔离域且伴随垂直并联支路或独立地轨时，自动按“原边源/串联 → 隔离器件 → 副边串联/并联支路”的通用分段水平阶梯排布，使上部串联主干与隔离器件上侧引脚共线平直，避免一般图电势锚定造成对角阶梯畸变。
3. **一般图并联垂向双胞胎水平展平（`SpreadParallelVerticalTwins`）**：在 Track B 一般图货架装箱与 `RemoveOverlapsVpsc2D` 去重叠**之前**，对共享同一对上下等势网（含被剥离的回流母线）且具有严格上下引脚（`kUp + kDown`）的非电源（显式跳过 `ElectricalRole::kSource`）2 引脚并联器件组按角色水平并排展平，防止被 VPSC 纵向叠罗汉；同时对挂接于独立回流母线的 `kGroundRef` 按所属等势网非地节点 X 质心对齐。
4. **物理边标签宽动态留白**：Track A 相邻串联主干间隙与 Track B 2 节点线束及多节点水平边统一消费 `EdgeLayoutHint::label_width`，保证相邻块净距满足 `>= label_width + 32 px`，防止多相线束（如 `Phase A/B/C`）与带标注串联支路标签撞框。
5. **仅作 Y 轴软约束**：对称 H 桥中点、三相平衡负载等节点在单位电导下存在 $\Delta V = 0$。电势结果**只能**作为 Y 轴弱权重软锚定，绝不用于推导 X 轴坐标或强制翻转元件，避免对称支路水平塌缩重合。

### 4.4 受保护的 8 态离散朝向优化

在块中心坐标基本稳定后，若 `auto_rotate_physical_components == true` 且 `!hint.orientation_locked`，按块执行坐标下降搜索：

- 枚举 `allowed_orientations_mask` 允许的候选姿态（最多 4 旋转 × 2 镜像 = 8 态）；
- 代价函数最小化：`HPWL（半周长线长） + λ_uturn * 端口背向折返惩罚 + λ_orient * 偏离原姿态惩罚`；
- 二极管、电解电容、受控源等有极性或图标可读性要求的器件，由 L1/L3 通过 `allowed_orientations_mask` 限制合法姿态（例如禁止文字倒置的 180° 翻转）。

### 4.5 无向多端 HVW-RSMT 布线与错位 3 路 T 节点

电气连线不区分源/汇方向，不能直接套用有向干线假设，采用以下三步生成规整正交走线：

1. **Trunk-and-Tap 与 HVW-RSMT 拓扑生成**：对每个非 Rail 的 $k$ 端等势网（$k \ge 3$；当终端数 `> kMaxSteinerTerminals = 64`、或 Rail 满足 `terminals > 64 || phys_block_count > ladder_max_blocks || span > 4000.0` 时回退至路由器避障），首先检查 **Trunk-and-Tap 快速路径**（含水平干线与纵向干线两种对称情形）——若所有水平端口（`kLeft`/`kRight`）共线于精确 `y_trunk` 且所有垂直端口（`kUp`/`kDown`）均位于 `y_trunk` 同侧并朝向 `y_trunk`（纵向干线同理），直接铺设直通干线与正交抽头（仅当全网线段均通过 `ValidateAndSimplifyElectricalRoute` 时采用）；其余非 Rail 网先构 Prim 最小生成树，再执行纯 C++17 Ho–Vijayan–Wong（1990）L 型动态规划，最大化共享直角线段，消除星型连线冗余。
2. **错位 3 路 T 节点消歧**：检查生成树中所有度数 $\ge 4$ 的交汇点，沿母线方向微移 1 个网格步长（`grid_snap`），将其拆分为两个间距清晰的 **3 路 T 节点**，严格避免原理图中“十字交叉是否电气相连”的歧义。
3. **候选筛选、正式复验与自动回退**：电气候选折线（包括 Rail 母线与 HVW-RSMT 支线）统一调用 `ValidateAndSimplifyElectricalRoute()`（包装 `ValidateAndSimplifyOrthoRoute()`）筛选；通过者写入 `layered_routes` 并标记 `RouteMethod::kElectrical`，正式提交时由 `ApplyLayeredRoutesBatch()` → `ValidateAndSimplifyRoute()` 复验（与第 1 节三道边界一致），未通过者自动写入 `fallback_route_conns`，交由现有 `LocalOrthogonalRouter::AutoRouteConnectors` 与 `ChannelNudger` 完成最终安全布线。

对于成束的双端三相连线，按无序模块对分组，组内按 `phase_index`、连线 ID 排序。反向连线在输出时恢复原始源端到目标端的点序。

### 4.6 混合域双引擎协同（`ComputeHybridLayout`）

当画布同时包含物理电气回路与有向控制逻辑（如截图中的 Boost 主回路 + Step/Pulse 驱动 + 未来可能扩展的 PI 电压电流闭环）时：

1. **图切分**：按 `BlockLayoutHint::is_physical` 将节点分为物理子图 $G_{\text{phys}}$（含双域混合元件如受控源、电压/电流传感器、开关管）与控制子图 $G_{\text{ctrl}}$；连接两者的有向控制线归入跨域边集 $E_{\text{cross}}$。
2. **上方排物理主回路**：调用 `ComputeElectricalLayout(G_phys)` 排布电气区，获得物理区包围盒 $B_{\text{phys}}$、当 `respect_areas = true` 时按 `area_parent_map` 自底向上生成的物理区 `area_rects`（同步纳入下方控制区避让边界）及所有跨域接口端口在 $B_{\text{phys}}$ 上的锚点 X 坐标。
3. **自动判定下方控制区流向（LTR vs. RTL）**：
   - 由全图 BFS 统计所有闭环可达驱动节点 `loop_drive_nodes` 并计算所有“物理→控制”采样边源端口的平均 X 坐标 $\bar{x}_{\text{sense}}$ 及闭环“控制→物理”驱动边目标端口的平均 X 坐标 $\bar{x}_{\text{drive}}$；
   - 若 $\bar{x}_{\text{sense}} > \bar{x}_{\text{drive}} + \delta$（默认迟滞 $\delta = 20.0\text{ px}$；典型闭环特征：右侧采样、左侧驱动），设置 `ctrl_cfg.flow_right_to_left = true`，让下方现有 V3 控制引擎按 **RTL 右到左**流向排布，使反馈控制链路自然从右向左回流，大幅压低跨域总长与交叉数；
   - 若存在垂直端接的独立电源支路（如 Boost 受控电压源通过上/下物理口接入输入节点与地轨，且保留不少于 2 个串联主干元件），轨道 A 将其归入垂直并联支路首位（位于电流/电压传感器左外侧），并从其关联输入主干节点起提取最左到右串联主干。
   - 若同时存在开环独立激励源（如 `Step` 驱动受控源、`Pulse` 驱动开关管且无内部控制连线）或存在闭环控制路径时，`fits_cleanly` 会同时避让已落位物理块与 `phys_res.layered_routes`（含 `obs_buf` 线障净空），优先无碰撞就近贴靠至目标物理端口旁，再对完整 `loop_drive_nodes` 闭环控制链应用 $\bar{x}_{\text{sense}} > \bar{x}_{\text{drive}} + \delta$ 自适应 RTL 翻转判断；当停靠块允许自动翻转且与目标引脚背靠同向时同步水平镜像翻转该停靠块实现 0 折直连（禁止翻转时仅在局部上/下紧邻贴靠域绕行，禁止跌入全局底部走廊）。
4. **控制环路分分量协同、跨域交叉最小化与无锁质心回锚**：
   - 当剩余控制子图（无 Area 且均未锁定）包含 `>= 2` 个弱连通控制环路分量时，按各分量关联的物理锚点分别计算同心零交叉 `flow_right_to_left`（左右单侧闭环按采样/驱动引脚纵向次序自动选用 LTR/RTL 形成嵌套括号），将高处环内开关（如断路器）保护回路折入下层外围行 `row1`，主层 `row0` 严格对齐各物理锚点外侧；
   - 跨域边在严格通过全图障碍检测与零共线重叠检验下，按 `(crossings * 10000 + bends * 80 + manhattan_len)` 综合打分，从直连 L/Z、自适应水平走廊轨道与外侧/顶部绕行侧翼（flank）中择优，冲突边自动回退至 `LocalOrthogonalRouter`；
   - 在合并 `block_rects`、`area_rects` 与 `layered_routes` 后，若全图无任何锁定模块（`locked == true`），`RecenterHybridResult()` 按 `grid_snap` 将合并结果的整体包围盒质心平移回排版前原始模块包围盒中心，避免物理/控制上下分区造成世界坐标整体漂移与 `Ctrl+Z` 撤销跳屏。

## 5. 分期实施路线与验收标准

| 阶段 | 核心交付范围 | 关键验收标准（DoD） |
| :--- | :--- | :--- |
| **Phase E0：数据贯通与安全底座** | 1. 追加 `RouteMethod::kElectrical` 与 `BlockLayoutHint`/`EdgeLayoutHint` 物理域字段；<br>2. 控制器层透传 `canvas_model.h` 物理域属性；<br>3. 实现 `ComputeAutoLayout()` 硬分流；<br>4. 实现 Union-Find 等势网、Rail 识别剥离、HVW-RSMT 与错位 3 路 T 节点，接入 `ValidateAndSimplifyElectricalRoute()` 候选筛选、`ApplyLayeredRoutesBatch()` 正式复验与现有路由器回退。 | - 全量 L0 单测 100% 通过，纯控制图输出字节级零变化；<br>- 新增等势网、错位 T 节点、零穿块回退单测全部通过；<br>- `scripts/check_repo_redlines.py` 零告警。 |
| **Phase E1：电气美学摆位与旋转闭环** | 1. 实现轨道 A（梯形/SPQR 骨架对齐，覆盖 Boost/Buck/H 桥）；<br>2. 实现轨道 B（Sparse Pivot Stress + VPSC + 仅限 `kElectrical` 的电势 Y 软锚定与隔离虚拟桥）；<br>3. 实现受保护 8 态朝向优化及 `ApplyLayoutBatch` / `EditPayload::Kind::kAutoArrange` 旋转 Undo 闭环。 | - Boost 转换器基准用例自动产出“上串联主干 + 垂直并联支路 + 下平直回流线”，零穿块、零 4 路十字节点；<br>- 反激变压器隔离电路与 H 桥对称电路无 `NaN`、无水平塌缩；<br>- 5,000 器件合成电气网表排版耗时 < 150 ms；<br>- Undo/Redo 完整恢复旋转态、引脚与路由，无 `kPending` 退化。 |
| **Phase E2：混合闭环协同与工业打磨** | 1. 落地 `ComputeHybridLayout()`（内部上下文 `HybridLayoutContext`：上电气 + 跨域走廊 + 下 V3 控制）；<br>2. 为 V3 增加可选 `flow_right_to_left`（RTL）水平镜像模式；<br>3. 实现开环驱动源就近贴靠与闭环 $\bar{x}_{\text{sense}} > \bar{x}_{\text{drive}}$ 自动 RTL 切换；<br>4. 支持 `phase_index`（A/B/C）三相平行线束保序布线与端到端网表连通性不变测试。 | - 闭环电力电子+PI 控制基准图跨域线长显著下降，零块重叠、零穿块；<br>- 纯控制图默认 LTR 行为 100% 无变化；<br>- 端到端自动排版前后网表连通性（等势网集合与有向边集合）完全一致。 |

## 6. 边界条件与风险防控清单

1. **局部选中排版（Partial Auto-Arrange）**：当用户仅框选部分电气元件执行排版时，电气引擎输出同样必须走现有 `ResolvePartialLayoutAgainstFixedObstacles()` 二级避障管线，确保不撞击未选中的静止元件。
2. **跨多物理域混合元件**：当元件同时拥有 `domain = kElectrical` 与 `secondary_domain = kMechanical`（如直流电机）时，将其视为电气域与机械域的边界桥接节点，仅对其电气端口应用等势网与电势锚定，不把机械轴端口拉向电气地轨。
3. **用户手动走线保护**：延续 V3 的 `user_modified` 保护机制，除非用户显式触发全图重排，否则不覆盖已锁定的手工布线；开启 `enable_quality_gate` 时，若新布局在块重叠或线长指标上发生显著退化，允许安全回滚。
4. **品牌中立检查**：新增头文件、源码、注释与测试用例中不得出现任何受限商业品牌关键词，每次提交前运行 `python3 scripts/check_repo_redlines.py` 校验。
