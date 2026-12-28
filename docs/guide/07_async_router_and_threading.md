# 第 7 章：异步路由器与多线程模型（AsyncLocalRouter）

## 本章你将弄懂什么

`AsyncLocalRouter` 如何隔离计算与显示、限制一次取回的工作量，并在编辑打断求解时保护已接受的路线：

1. **双副本状态隔离**：Owner 线程独享 `model_`，Worker 线程独享 `Clone()` 出来的 `snapshot`，两者仅通过短锁 FIFO 增量队列通信。
2. **代际版本控制与过期 `ready_` 回滚**：`generation_` 与 `ready_generation_` 如何秒弃过期后台结果，以及 `ReadyRoute::previous` 如何防止未被 UI 消费的脏形状污染 Worker `snapshot`。
3. **高频拖动合并 + 严格 FIFO 拓扑同步**：`edits_` 如何把 60Hz 连续拖动折叠成最新坐标，遇到拓扑变更时经 `FlushCoalescedEditsLocked()` 保序刷入 `pending_ops_`。
4. **视口优先调度、64 连线并发波次与背压**：`Prioritize()` 如何让屏幕内连线先算先分轨，大波次如何按 `64` 条分块并发求解，以及 `ready_.size() < 128` 背压机制。
5. **单锁零 `Clone()` 分层批提交与工作线程异常自愈**：`ApplyLayeredLayoutAndFallback()` 的无拷贝提交路径，以及单波次 `try/catch` 异常隔离消费与 `NeedsPoll()` 统一轮询判据。

---

## 1. 直觉与类比：前厅（UI）与后厨（Worker）

想象一家生意火爆的餐厅：
- **前厅（Owner / UI 主线程）** 必须每 16 ms 响应一次顾客（鼠标拖拽、缩放、渲染），绝对不能因为后厨正在炒一道复杂的硬菜（A* 绕障）而被卡在门口等锁。
- **后厨（Worker 后台线程）** 手里有一份独立的菜单副本（`snapshot = model_.Clone()`）。
- 顾客每拖一下鼠标，前厅把最新坐标记在小黑板 `edits_` 上（如果顾客连续改了 5 次位置，小黑板只覆盖保留**最后一次**位置），然后把“菜单版本号 `generation_`”加 1，顺手敲一下传菜铃 `wake_.notify_one()` 就立刻回去渲染了。
- 后厨听到铃声，把小黑板和点菜单 `pending_ops_` 拿进厨房，同步到自己的 `snapshot` 里，专心炒菜，炒好一盘就放进传菜口 `ready_`。
- 如果后厨刚炒到一半，前厅把版本号 `generation_` 改大了，后厨在下一个版本检查点丢弃尚未交付的结果，并回滚相应路线（`ReadyRoute::previous`），绝不把半成品端上桌！

这就是 `AsyncLocalRouter` 的核心设计哲学：**不共享可变图结构，只传递轻量增量指令与结果**。

---

## 2. 迷你数值推演：代际号、拖动合并与 未消费路线回滚

假设画布上有连线 `c1`（用户之前手调过，`user_modified = true`）和连线 `c2`。当前 `generation_ = 10`：

1. **连续拖动合并（`Move`）**：
   - 第 1 帧拖动块 `B1` 到 `x = 100`：`model_.MoveBlocksBatch` 立即更新，`edits_[B1] = Rect(100, ...)`，`generation_` 变为 `11`。
   - Worker 还没来得及抢到锁，第 2 帧又拖到 `x = 110`：`edits_[B1]` 被直接覆盖为 `Rect(110, ...)`，`generation_` 变为 `12`。
   - Worker 醒来时，只看到 1 次 `kMoveBatch(B1 -> 110)`，第 1 帧的中间位置自动折叠省掉！

2. **过期 `ready_` 回滚防污染**：
   - 假设 `generation_ = 12` 时，Worker 算出了 `c1` 的一条降级路线 `R_bad`，已经写进 `snapshot.Publish(c1, R_bad)` 并放入 `ready_`（此时 `ready_generation_ = 12`）。
   - 主线程**尚未调用 `Poll()`**，就先触发了新的编辑（比如移动另一块 `B2`），导致 `generation_` 升为 `13`。
   - 当主线程调用 `Poll()` 时，发现 `ready_generation_(12) != generation_(13)`，直接返回 `0`，`R_bad` 从未被 UI 接受！
   - 紧接着 Worker 醒来准备执行第 13 代：在重放新 `ops` 之前，Worker 把未消费的 `c1` 从 `ReadyRoute::previous` 恢复到 `snapshot`（即恢复回原本的 `user_modified` 手调路线）。如果没有这一步，`snapshot` 里就会永久残留一条 UI 从未认可的降级路线 `R_bad`！（参见单测 `AsyncStaleReadyKeepsManualRoute`）

---

## 3. 核心架构与线程交互时序图

```mermaid
sequenceDiagram
    participant UI as "Owner / UI 线程 (持有 model_)"
    participant Q as "互斥锁共享区 (mutex_ / pending_ops_ / ready_)"
    participant W as "Worker 线程 (独享 snapshot)"

    UI->>UI: "Move() / AddBlock() / ApplyLayeredLayoutAndFallback()"
    UI->>Q: "短锁: 更新 edits_ 或 FlushCoalescedEditsLocked() + push pending_ops_"
    UI->>Q: "++generation_; wake_.notify_one()"
    Q-->>W: "wake_.wait() 唤醒"
    W->>Q: "短锁: 取出 ready_ 待回滚ID, swap pending_ops_, 按 priority_ 排好 ids"
    W->>W: "1. 回滚尚未接受的路线与紧缩标记"
    W->>W: "2. 按 FIFO 重放 ops 到 snapshot"
    W->>W: "3. 若 ids >= 64 按 64 条分块 ParallelForIndex 并发 SolveOne()"
    W->>Q: "普通批次按代际入队，优先区和全波次均保留末组"
    UI->>Q: "Poll(max_results) 限量取走原始结果"
    W->>W: "4. 前序队列排空后，在私有副本上分轨"
    W->>Q: "版本仍匹配：交换差量队列，含末组最终路线"
    UI->>Q: "Poll 限量取走差量和末组；NeedsPoll 判断收敛"
    UI->>UI: "按完整路线和紧缩标记更新 model_ 及显示缓存"
```

---

## 4. 文件导读（File Walkthrough）

本章覆盖 2 个文件：`include/localroute/async_local_router.h` 与 `src/async_local_router.cc`。

### 4.1 `include/localroute/async_local_router.h` — 异步会话接口与状态字段

`AsyncLocalRouter` 禁用拷贝构造与拷贝赋值，析构函数置位 `stopped_ = true`、`wake_.notify_one()` 并 `worker_.join()`。Worker 在分轨期间不持有队列锁，因此停止位为原子量。只有整个会话销毁时才可在分轨途中停止；普通换代仍要保留已显示结果，并精确回滚未交付差量。不能分离仍在访问会话的线程，也不能强制取消正在运行的外部求解器。

核心私有成员按职责可分为 4 组：
- **Owner 独占状态**：`model_`（`LocalOrthogonalRouter`，外部通过 `view()` 只读访问，Worker 永不触碰）。
- **同步与增量队列**（受 `mutex_` 保护）：`wake_`、`edits_`（块 ID 到最新矩形的合并表）、`pending_ops_`（`std::deque<PendingOp>`，涵盖 `kMoveBatch / kAddBlock / kRemoveBlock / kAddConnector / kRemoveConnector / kUpdateBlockPins / kSetRoute / kSetEquipotentialNetIds` 共 8 种指令）、配置同步标志（`has_nudging_update_`、`has_stub_update_`）。
- **调度与代际状态**：`generation_`、`ready_generation_`、`pending_`（待算连线集）、`gesture_`（本轮手势拖动连线集，供 `Settle()` 使用）、`priority_`（视口与选区高优连线集）、`nudged_`（需 `settled = true` 求解的连线集）、`ready_`（已算好待 `Poll()` 消费的结果队列）。
- **分轨收口与异常状态**：`full_wave_pending_`、`dirty_for_nudge_`、`retired_seeds_`、`failure_`（`std::exception_ptr`）。

### 4.2 `src/async_local_router.cc` — 异步编排与后台执行核心

1. **构造与双副本隔离**
   - 构造函数接收初始 `LocalOrthogonalRouter`，移动存入 `model_`，调用 `model_.Clone()` 生成独立 `snapshot` 并清空 `snapshot.dirty_`，移交给后台 `std::thread` 运行 `Run(std::move(s))`。

2. **严格 FIFO 增量保序（`FlushCoalescedEditsLocked`）**
   - 仅 `Move()` 会把块位移写入 `edits_` 做高频合并。
   - 任何拓扑变更（`AddBlock`、`RemoveBlock`、`AddConnector`、`RemoveConnector`、`UpdateBlockPins`）、路线覆写（`RestoreRoute`、`MoveRouteSegment`、`AutoRouteConnectors`），在向 `pending_ops_` 入队前，都**必须先调用 `FlushCoalescedEditsLocked()`** 把此前合并的 `edits_` 打包为一条 `kMoveBatch` 刷进 `pending_ops_` 末尾，再入队本次操作。
   - 这样绝不会出现“先删了块，后回放旧 `edits_` 导致访问悬空 ID”的竞态，也保证 `UpdateBlockPins` 与移动的先后顺序在双副本上完全一致（参见单测 `AsyncIncrementalTopoFifoOrder`）。

3. **选择性重算与视口优先调度（`Move` 重载与 `Prioritize`）**
   - `Move(moves, connectors_to_reroute)` 允许上层（如框选多块刚性平移时）只重算外部连线，内部连线保持刚性不动（参见单测 `AsyncSelectiveMoveKeepsInternalRouteRigid`）；同时过滤不存在的连线 ID，防止无效 ID 滞留在 `pending_` 造成活锁（历史提交 `9fd06d8` / 单测 `AsyncMoveUnknownConnDoesNotLivelock`）。
   - `Prioritize(viewport, selection)` 查询视口内模块与选中块的关联连线构成新 `ids`。它只在 `ids != priority_` 时持锁更新，并做两项精细优化：
     - 分轨时用当前优先集合过滤已发布的脏种子；
     - 仅当当前在途 `pending_` 中有连线的优先级真正发生变化（`pending_pri_changed`）时才调用 `Refresh()` 换代重排，避免空转抖动。

4. **单锁零 `Clone()` 分层批提交（`ApplyLayeredLayoutAndFallback`）**
   - 位移和引脚更新先整体校验。分层提交只记录受影响的块和连线，兜底求解器抛错时先回滚再重抛；后台不会收到半个批次（参见 `AsyncLayoutValidationAtomicity` 与 `AutoRouteExceptionRollback`）。
   - 当用户执行自动排版（第 8/9/10 章）时，成百上千个模块和引脚会同时改变。旧方案往往需要整体重建或 `Clone()` 路由器。
   - `ApplyLayeredLayoutAndFallback()` 复用了 `LocalOrthogonalRouter::LayoutDelta`（`delta.Apply(...)`）在主线程 `model_` 上直接更新引脚与模块位置，调用 `model_.ApplyLayeredRoutesBatch()` 验证并发布走廊路线，仅对非分层连线 + 被拒连线执行 `model_.AutoRouteConnectors()` 兜底；最后**仅加一次 `mutex_` 锁**，经 `CommitBatchOpsLocked()` + `PushSetRouteOpLocked()` 把全部引脚更新、位移与最终路线按序压入 `pending_ops_` 并 `Refresh()`，全程零 `Clone()`。

5. **后台求解与分轨（`SolveWave` 和 `FinishNudge`）**
   - Worker 按视口优先顺序处理。大波次用 `ParallelForIndex` 在只读副本上并发求解，每组至多 64 条；小波次逐条求解。普通组开算前检查队列背压及停止、换代信号。
   - 优先区最后一组和整轮最后一组先不对外发布。等此前原始批次消费完毕，Worker 在不持队列锁的情况下完成分轨；先交付已显示连线的调整，再交付末组最终几何。此处优先区边界由连接集合决定，不由 UI 取回时机决定。
   - `ReadyRoute` 同时带有新旧路线及紧缩标记。换代时仅回滚未接受的后缀，再重放下一批操作；求解器在全图绕行中抛错时也应恢复未交付的修改。Worker 不会强制抢占正在执行的求解器。

6. **限量消费与收敛（`Poll` 和 `NeedsPoll`）**
   - `Poll(max_results, &updated)` 取锁不成功或代际不符时直接返回零。原始求解和分轨差量共用上限，完整路线及紧缩标记逐条交付，追加的 ID 不超过 `max_results`，不会改写传入的前缀。返回值只统计原始求解数。
   - 画布必须处理返回零但 `updated` 有内容的情况。定时器拖动时每次最多取回 128 条，否则 512 条，以 `NeedsPoll()` 判断是否停止。全图收口可以跨多次轮询，不承诺一次显示完整波次。
   - Worker 在单波次内部捕获异常、回滚未交付路线；当前代的异常留给 `Poll` 消费一次，下一次编辑可以继续。所有性能指标应区分后台收敛、单次取回、缓存与绘制。

---

## 5. 为什么这样设计？（设计权衡）

1. **为什么不用 `std::shared_mutex` 读写锁共享一份 `LocalOrthogonalRouter`，而是维护两份完整副本？**
   - 拖动鼠标时主线程每 16 ms 就要写 `model_`（移动模块、更新 `SpatialGridIndex`），如果共享同一份数据，主线程写锁必须等待后台正在进行的 A* 读锁全部释放，或者反过来频繁打断后台，导致主线程帧率抖动。双副本彻底把“主线程写”与“后台读/算”物理隔离，分轨期间无需持有队列锁。
2. **为什么大波次按 `64` 条分块并发，而不是一次性把全图 20,000 条线全部扔进 `ParallelForIndex`？**
   - 一次性并行 20,000 条线有两大弊端：一是用户需要等全部算完才能看到视口里的第一批线（失去渐进式渲染体验）；二是如果用户在冷启动第 100 ms 就拖动了鼠标，无法及时响应换代取消。按 `64` 条分块既能吃满多核加速，又能在每 64 条边界检查 `version != generation_` 和 `ready_.size() < 128` 背压，兼顾吞吐与交互响应性。
3. **为什么 `SetEquipotentialNetIds()` 先调用 `model_.SetEquipotentialNetIds(net_ids)` 再加锁？**
   - 历史提交 `de76e60` 修复了 `SetEquipotentialNetIds` 的自锁问题：先无锁更新 Owner 侧 `model_`，再在 `mutex_` 短锁下刷入 `edits_` 并向 `pending_ops_` 入队/合并 `PendingOp::Kind::kSetEquipotentialNetIds`，避免持锁期间执行非必要拷贝。

---

## 6. 边界情况与常见坑

- **只靠 `PendingCount() > 0` 判断是否结束会漏掉尾部分轨**：当最后一条待算连线被删除时，`PendingCount()` 已经为 `0`，但如果还有待执行的尾部分轨或异常未消费，提前停止轮询会导致画面缺分轨或吞掉异常。务必使用 `NeedsPoll()` 作为唯一循环判据（参见单测 `AsyncTailNudgeNoStall`）。
- **`Settle()` 的无意义换代保护**：当 `gesture_.empty()` 或 `cfg.settle_nudge == false` 时，`Settle()` 不会调用 `Refresh()`，避免松手时触发多余的代际递增和 Worker 空醒。
- **并发波次内的 `ReadyRoute::previous` 记录**：并发求解只读副本，Worker 在写入每条结果之前保存旧路线和紧缩标记。

---

## 本章小结

`AsyncLocalRouter` 用双副本隔离（`model_` vs `snapshot`）、严格 FIFO 增量重放（`edits_` + `pending_ops_`）、代际版本 + 未消费路线回滚防污染、视口优先与 64 连线并发分块波次、单锁零 `Clone()` 批提交以及单波次异常隔离自愈，把同步布线内核无缝升级为面向万级交互画布的非阻塞并发引擎。

---

## 动手验证

运行覆盖 `AsyncLocalRouter` 全部并发、换代、优先调度与异常恢复契约的 L0 单元测试：

```bash
./out-Release/test_unit AsyncDiscardsStaleResults
./out-Release/test_unit AsyncIncrementalTopoFifoOrder
./out-Release/test_unit AsyncSelectiveMoveKeepsInternalRouteRigid
./out-Release/test_unit AsyncViewportPriorityNudge
./out-Release/test_unit AsyncBoundedNudgeAndStaleSuffix
./out-Release/test_unit AsyncStaleReadyKeepsManualRoute
./out-Release/test_unit AsyncTailNudgeNoStall
./out-Release/test_unit AsyncLayeredLayoutZeroCloneAndUndo
./out-Release/test_unit AsyncWorkerExceptionConsumedAndRecovers
./out-Release/test_unit AsyncParallelColdStartValidAndDeterministic
./out-Release/test_unit AsyncParallelChurnStressNoDeadlockOrCorrupt
./out-Release/test_unit AsyncParallelCancelAndRestartCleanRecovery
```

---

## 自测问题

1. **为什么 `AsyncLocalRouter` 在 `AddBlock`、`RemoveBlock` 等操作入队 `pending_ops_` 前，必须先调用 `FlushCoalescedEditsLocked()`？**
   <details>
   <summary>查看参考答案</summary>
   `Move()` 为了折叠高频拖动，把位移暂存在无序哈希表 `edits_` 中而非直接入队 `pending_ops_`。如果不先刷入 `edits_`，假设主线程顺序执行了“移动块 A → 修改块 A 引脚（或删除块 A）”，Worker 重放时就会先把 `pending_ops_` 里的删块/改引脚执行掉，或者把旧位移覆盖到新引脚矩形上，破坏双副本严格的 FIFO 状态一致性。
   </details>

2. **如果 Worker 已经把第 12 代的算路结果写进了 `snapshot` 并推入 `ready_`，但主线程还没 `Poll()` 就发起了第 13 代编辑，`ReadyRoute::previous` 起什么作用？**
   <details>
   <summary>查看参考答案</summary>
   由于主线程在 `Poll()` 时因 `ready_generation_ != generation_` 丢弃了第 12 代结果，UI 侧的 `model_` 从未接受这些路线。Worker 开启第 13 代前，必须利用 `ReadyRoute::previous` 将尚未交付的结果恢复为最后一次已接受的路线，防止 Worker `snapshot` 永久残留 UI 从未认可的过期或降级形状（尤其是保护用户此前手调过的 `user_modified` 路线）。
   </details>

3. **为什么外部 GUI 定时器应该轮询 `NeedsPoll()`，而不是只检查 `PendingCount() > 0`？**
   <details>
   <summary>查看参考答案</summary>
   `PendingCount()` 仅返回 `pending_.size()`。但即使 `pending_` 为空，仍可能存在：后台捕获的 `failure_` 尚未被 `Poll()` 消费重抛、`ready_` 队列尚有未取走的结果、`ready_generation_ != generation_` 尚待同步、`pending_ops_`/`edits_` 尚未被 Worker 消费，或者已落盘连线在 `dirty_for_nudge_` 中等待触发尾部分轨。`NeedsPoll()` 完整覆盖了所有这些条件。
   </details>

4. **当 Worker 线程在求解某波次时遇到自定义求解器抛出异常，整个 `AsyncLocalRouter` 会死掉吗？它是如何恢复的？**
   <details>
   <summary>查看参考答案</summary>
   不会死掉。`Run()` 内部对每一轮波次的 `ops` 重放和求解都包在独立的 `try/catch` 中。捕获异常后，Worker 将异常保存到 `failure_`，仅清空当前失败波次的 `pending_`、`ready_`、`nudged_` 和 `full_wave_pending_`，然后回到主循环继续等待后续波次；Owner 线程调用 `Poll()` 时通过 `std::exchange(failure_, nullptr)` 一次性消费并重抛该异常，之后会话即可正常处理新的编辑请求。
   </details>
