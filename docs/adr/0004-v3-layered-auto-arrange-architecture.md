# ADR-0004：分层自动排版 V3 架构演进、纯算法走廊分轨与安全门禁决策

* **状态**：Accepted（已按 V3-A / V3-B / V3-C 分三阶段完整落地并验收通过）
* **日期**：2026-12-02

## 背景

V2 初版自动排版（`95f6799`）虽打通了 L0–L3 分层排布与原子撤销闭环，但在大型复杂控制/拓扑模型中逐渐暴露出五类工程与美学瓶颈：
1. **万级规模耗时与内存瓶颈**：全量依赖 `AutoRouteConnectors()` + `LazyHananAStarSolver` 寻找全部长跨度线路径，以及 `kAsync` 模式下先整图 `Clone()` 再入队导致内存翻倍与秒级卡顿（V2 因而被迫设置了 `2000` 块全局拒绝上限与 `500` 块框选上限）；
2. **多目标与高扇出虚节点爆炸**：未按唯一 `NetKey` 共享虚节点且缺少高扇出外围总线分流，全局时钟/复位/配置总线把主图中间走廊撑成黑带；
3. **美观上限**：最长路径分层导致多级辅助前驱链滞留最左列；三轮局部端口松弛无法全局保直长主干；缺少延迟语义破环与纯反馈单链自动水平翻转；
4. **局部/复杂边界缺口**：仅支持扁平一层 `Area` 与固定 4 方向退避，未覆盖密集画布两级固定障碍避让、多层嵌套 `Area` 装箱、信号标签宽度留白及 10k 大文档撤销内存膨胀；
5. **10k 主线程调度未知**：是否需要引入复杂的后台异步排版读写锁，需以万级实测耗时而非臆测决定。

## 决策

**分 V3-A / V3-B / V3-C 三阶段渐进式演进分层自动排版架构，并确立以下五项核心工程决策：**

1. **走廊 $O(E \log E)$ 超边直出分轨 + 全局 `ValidateAndSimplifyRoute()` 统一兜底**：
   * 绝不绕过核心路由器几何复验——所有 `layered_routes` 均须通过 `ApplyLayeredRoutesBatch()` 逐条复验才以 `RouteMethod::kLayered` 发布（端点直接复用 `PinPosition()`，严禁对首尾做 `grid_snap`），未通过者以及自环/跨 `Area`/反馈折返边统一并入 `fallback_route_conns` 交由 `AutoRouteConnectors()` 兜底；
   * 常规 DAG 连线在单阶段内直出零碰撞通道折线，将万级 10k 规模端到端耗时稳固压入 200 ms 量级。
2. **以 V3-A/V3-B 万级实测决定不耦合后台排版写锁**：
   * 实测 10,000 块 / 19,660 线场景下“L0 分层对齐与走廊分轨 + L3 复验落盘”端到端耗时控制在 175 ms 左右（远低于 `250–300 ms` 异步拆分阈值），因此解除 2,000/500 硬上限后采用**主线程同步计算 + 达到 1,000 块（`>= 1,000`）触发 `Qt::WaitCursor`**，规避多写入口状态锁竞态，`AsyncLocalRouter::ApplyLayeredLayoutAndFallback` 亦保持零 `Clone()` 单锁原子提交。
3. **采用迭代版 2020 勘误 Brandes–Köpf 与延迟感知保守反馈翻转**：
   * 纵坐标对齐严格遵循 Brandes–Walter–Zink（2020）Alg. 3a + Alg. 3b 勘误版并叠加 Rüegg（GD 2015）`inner_shift`，同时将 `place_block` 改为显式栈迭代以消除 Windows 1 MB 默认线程栈在 10k 图下的深层递归溢出风险；
   * 自动翻转坚持**严格无歧义门禁**（移除链后 SCC 余图必须严格无环），遇到双闭环共用传感器等耦合多环时保守退回同向排布，严禁误翻前向核心块；翻转块引脚镜像与历史状态（`Pin::dirs`、`CanvasBlockState::flipped`、`PageSessionState::content_preview_cache`）统一纳入单步原子 `Undo/Redo`。
4. **中小图用 Network Simplex，超大规模（$N > 2000$）平滑切换线性启发式**：
   * 避免 $N > 2000$ 时 Network Simplex 枢轴交换带来不稳定长尾耗时，自动降级为 $O(k(V+E))$ 逆拓扑右推并压缩交叉扫描轮数（`<= 4` 轮、跳过平方级交换）。
5. **非破坏性扩展与默认不拦截用户触发**：
   * 保持 `ComputeLayeredLayout()` 向后兼容（可选默认参数 `edge_hints = {}`、`area_parent_map = {}`）；`enable_quality_gate` 与 `resize_to_fit_content` 默认均为 `false`，尊重用户主动触发预期且不擅自改写已有模块几何尺寸。

**局部排版补充决策**：质量开关默认关闭不代表可以把原本有效的外连线变成仅显示。拒绝仅靠矩形避让判定成功，也不为试排复制整图；在同步和异步共用的增量提交日志内核验保护连线，失败时先恢复，再进行有界的整体平移试排。重试可能增加失败场景耗时，因此不扩大至全图多轮重排。

**跨域判定**：共享预算是资源限制，不因图被分成多个区域而重置；可选质量门禁需要看到最终停靠、控制区平移和跨域连接，因此不在中间分区独立否决，避免局部判定与最终结果互相矛盾。

## 后果

* 完整实现并收口了商用控制框图水准的 L0 纯 C++17 分层排版四模块体系（[layered_layout.cc](../../src/layered_layout.cc)、[layered_layering.cc](../../src/layered_layering.cc)、[layered_placement.cc](../../src/layered_placement.cc)、[layered_channel_router.cc](../../src/layered_channel_router.cc)）；
* 任何后续自动排版行为变更须同步更新 [auto_arrange_spec.md](../specs/auto_arrange_spec.md) 与 [ARCHITECTURE.md](../ARCHITECTURE.md)，并保持 10k 基准耗时与全量 `ctest` 100% PASS。
