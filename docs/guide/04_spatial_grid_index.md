# 第 4 章：二维均匀空间网格索引（SpatialGridIndex）

## 本章你将弄懂什么

学完本章，你将彻底掌握 `localroute` 引擎底层空间查询引擎的运作原理：

1. **为什么不用 R-tree / 四叉树，而是手写 250 行的均匀空间网格**：理解万级框图场景下“近 $O(1)$ 增量更新 + 零第三方依赖”的工程权衡。
2. **坐标分桶与 64 位键值打包**：如何用 `std::floor` 与位拼接无歧义地处理负坐标和超大坐标。
3. **超大矩形溢出桶（`overflow_`）与双向迁移**：为什么会有 `1024` 格阈值、`65536` 格硬上限，以及 `Update()` 如何在普通格与溢出桶之间安全搬家。
4. **零副作用并发只读查询**：`Query()` 的边界精确判交 / 内部格免哈希批量拷贝优化，以及 `QueryUnion()` 如何为通道分轨消除窄条外包框膨胀。

---

## 1. 直觉与类比：为什么需要空间索引？

想象你在一个有 **10,000 个模块**的巨型电路画布上拖动一个模块。每当你移动几像素，路由引擎都要问一个问题：“在起点到终点外扩 250 px 的局部窗口里，挡路的模块有哪些？”

如果每次都遍历全图的 10,000 个模块做矩形相交检测（$O(N)$），拖动一次、重算 10 条关联连线，每帧就要做几十万次矩形比较，帧率瞬间崩塌。

如果把整个二维画布想象成一张**巨大的围棋棋盘**（每个格子默认 $256 \times 256$ px）：
- 每个模块只登记在它覆盖的那几个棋盘格子里（通常 1~4 个格子）；
- 查某个窗口里有哪些模块，只需要算一下窗口压住了哪几行、哪几列格子，把这些格子里的模块 ID 捞出来去重即可。

这就是 **Uniform Spatial Grid（二维均匀空间网格）** 的核心直觉：用一张哈希表记录“非空格子 -> 模块 ID 列表”，查询复杂度只跟**窗口覆盖的格子数**有关，与全图总模块数 $N$ 几乎无关。

---

## 2. 迷你数值推演：坐标、负坐标与格子范围

假设网格单元大小 `cell_ = 256.0`，画布上有一个模块 `id = 7`，位于负坐标象限，矩形为 `Rect{l = -300.0, t = -10.0, r = -200.0, b = 30.0}`：

1. **计算格子坐标**（`Coord(x)` 使用 `std::floor(x / cell_)`）：
   - `l = -300.0` → $\lfloor -300.0 / 256.0 \rfloor = \lfloor -1.171875 \rfloor = -2$
   - `r = -200.0` → $\lfloor -200.0 / 256.0 \rfloor = \lfloor -0.78125 \rfloor = -1$
   - `t = -10.0` → $\lfloor -10.0 / 256.0 \rfloor = \lfloor -0.039 \rfloor = -1$
   - `b = 30.0` → $\lfloor 30.0 / 256.0 \rfloor = \lfloor 0.117 \rfloor = 0$
   - 于是 `GetRange(a)` 返回 `Range{l = -2, t = -1, r = -1, b = 0}`，覆盖格数 `Count() = (1 + (-1) - (-2)) * (1 + 0 - (-1)) = 2 * 2 = 4` 个格子。
   - **为什么必须用 `std::floor` 而不是 C++ 整数截断 `static_cast<int>(x / cell_)`？** 因为 `-10.0 / 256.0` 截断会变成 `0`，导致 `(-256, 256)` 整个宽度为 512 的区间全都挤进 `0` 号格，破坏均匀性。`std::floor` 保证每个格子严格对应半开区间 $[k \cdot \text{cell}, (k+1)\cdot \text{cell})$。

2. **64 位格键打包（`PackKey(int x, int y)`）**：
   - 将有符号 `int` 先强转为无符号 `std::uint32_t`，再左移 32 位与 `y` 做按位或：
     `(uint64_t(uint32_t(x)) << 32) | uint32_t(y)`
   - 例如 `(-2, -1)` 打包为 `0xFFFFFFFEFFFFFFFF`；如果不先转 `uint32_t`，负数 `y` 在提升为 64 位时会发生符号扩展，把高 32 位的 `x` 全部污染成 `1`！

3. **增量更新的原地快速路径**：
   - 现在用户把模块 `7` 向右轻拖 5 px，新矩形变为 `{-295.0, -10.0, -195.0, 30.0}`。
   - 新范围依然是 `Range{-2, -1, -1, 0}`，与 `old_range` 四个边界完全一致！
   - `Update()` 直接覆写 `boxes_.at(7) = a` 后立即返回，**零哈希桶删除、零向量搬移**。

---

## 3. 核心架构与数据流图

```mermaid
flowchart TD
    A["Rect 输入 (Insert / Update / Query)"] --> B["GetRange() & Coord()"]
    B -->|"NaN / Inf / |c| > 1e9"| E1["抛出 std::out_of_range"]
    B -->|"l > r 或 t > b"| E2["抛出 std::invalid_argument"]
    B --> C{"Count() > 1024 且 allow_overflow?"}
    C -->|"是"| D["存入 overflow_ 哈希表 (跳过格桶)"]
    C -->|"否"| F{"Count() > 65536?"}
    F -->|"是"| E3["Check() 抛出 std::length_error"]
    F -->|"否"| G["写入 boxes_ 并登记至 cells_ 网格桶"]
```

---

## 4. 文件导读（File Walkthrough）

本章仅对应 1 个纯头文件模板实现：`include/localroute/spatial_grid_index.h`。

### `include/localroute/spatial_grid_index.h`

该文件定义了泛型模板类 `SpatialGrid<Item>` 以及类型别名 `using SpatialGridIndex = SpatialGrid<Id>;`。之所以做成泛型模板，是因为除了 `LocalOrthogonalRouter` 用 `SpatialGrid<Id>` 索引模块（`Block`）外，第 6 章的 `ChannelNudger` 在做全折线交叉复核时也复用了 `SpatialGrid<Id>` 来惰性索引路线包围盒，而上层 `modules/canvas_core` 中的 `SpatialSceneIndex` 也直接复用该模板。

核心数据结构（私有成员）：
- `cells_`（`std::unordered_map<Key, std::vector<Item>>`）：稀疏网格桶，只为非空格子分配内存；当桶内最后一个元素被移除时，立即 `cells_.erase(k)` 回收空桶。
- `boxes_`（`std::unordered_map<Item, Rect>`）：所有常规对象的精确包围盒，用于查询时的精确相交测试，以及 `Remove()`/`Update()` 时反查旧格子范围。
- `overflow_`（`std::unordered_map<Item, Rect>`）：超大对象的溢出桶，避免一条横跨几千像素的长连线包围盒把成千上万个格子塞满。
- `cell_`（`double`，默认 `256.0`）：网格边长，构造时校验 `cell_size > 0.0 && std::isfinite(cell_size)`，否则抛出 `std::invalid_argument("cell")`。

核心成员函数逐一拆解：

1. **`Check(Rect a)` 与 `GetRange(Rect a)` / `Coord(double x)`**
   - `GetRange(a)` 首先检查矩形合法性 `a.l <= a.r && a.t <= a.b`（否则抛出 `std::invalid_argument("box")`）。
   - `Coord(x)` 计算 `std::floor(x / cell_)`，并拦下非有限值（`NaN`/`Inf`）以及绝对值超过 `1e9` 的极端网格坐标（抛出 `std::out_of_range("grid coordinate")`），防止整数溢出或死循环。
   - `Check(a)` 限制普通入格对象最多覆盖 `65536` 个格子（超过抛出 `std::length_error("oversized block")`）。

2. **`Insert(Item id, Rect a, bool allow_overflow = false)`**
   - 当 `allow_overflow == true` 且 `GetRange(a).Count() > 1024` 时，直接放入 `overflow_` 而不展开到 `cells_`；否则先调 `Check(a)`，再写入 `boxes_` 并通过 `Visit(GetRange(a), ...)` 把 `id` 追加到所有覆盖格的 `cells_[k]` 中。
   - **跨区判重**：无论插入 `overflow_` 还是 `boxes_`，都会同时检查另一张表是否已存在同一 `id`，存在则抛出 `std::invalid_argument("duplicate block")`。

3. **`Remove(Item id)`**
   - 优先尝试 `overflow_.erase(id)`，命中即返回；否则从 `boxes_.at(id)` 算回旧 `Range`，遍历覆盖格从 `cells_.at(k)` 中移除 `id`（桶空则删键），最后删 `boxes_`。

4. **`Update(Item id, Rect a, bool allow_overflow = false)`**
   - 完整支持**四象限状态迁移**（对应历史提交 `16cd15c` 修复的溢出桶更新缺陷）：
     - `overflow_ -> overflow_`：仍在溢出区间内，直接原地更新 `oit->second = a`；
     - `overflow_ -> boxes_`：超大对象缩小后，先 `Check(a)`，再从 `overflow_` 抹掉并 `Insert()` 进普通网格；
     - `boxes_ -> overflow_`：普通对象放大超 `1024` 格且允许溢出，调 `Remove(id)` 再 `Insert(id, a, true)`；
     - `boxes_ -> boxes_`：若新旧 `Range` 完全一致，仅原地更新 `boxes_.at(id) = a`（零格桶变更）；否则 `Remove` + `Insert`。

5. **`Query(Rect a) const`**
   - **自适应退化防慢查**：若查询框覆盖格数 `g.Count() > std::max<std::int64_t>(32, boxes_.size())`（例如全图缩放到极小比例，查询框跨越上万个空格子，而图上只有几百个模块），直接线性扫描 `boxes_` 比逐格做几万次哈希查找快得多！
   - **内部单元免哈希优化**：常规分支遍历 `y ∈ [g.t, g.b]`、`x ∈ [g.l, g.r]` 时，仅对查询框四条边上的**边界格**（`y == g.t || y == g.b || x == g.l || x == g.r`）逐元素查 `boxes_.at(id).Intersects(a)`；而完全落入查询框内部的格子，其格内任何对象几何上必然与 `a` 相交，直接整段 `ids.insert(ids.end(), it->second.begin(), it->second.end())` 批量拷贝，省去大量哈希查找！
   - 最后线性补查 `overflow_`，再对 `ids` 执行 `std::sort` + `std::unique` 去重并返回。

6. **`QueryUnion(const std::vector<Rect>& areas) const`**
   - 当调用方有一组互不相邻的细长矩形（如第 6 章 `ChannelNudger::CollectParticipants()` 沿多条可移动中间段外扩得到的窄条）时，若求它们的联合大包围盒再调 `Query()`，会扫进大量无关的中间空白区。
   - `QueryUnion(areas)` 把每个 `areas[i]` 覆盖的 `(Key, area_index)` 收集起来按 `Key` 排序归并，**每个网格桶只查一次 `cells_.find(k)`**，只和落在该格上的那几个窄条做相交判断，最后同样补查 `overflow_` 并排序去重。
   - 如果其中任意一个 `areas[i]` 格数过大（超过 `max(32, boxes_.size())`），同样自动退化为线性扫 `boxes_` 和 `overflow_`。

---

## 5. 为什么这样设计？（设计权衡）

1. **为什么选均匀空间网格，而不是 `Boost.Geometry R*-tree` 或四叉树？（依据 `docs/adr/0001-custom-qpainter-spatial-grid-and-localroute.md`）**
   - **零第三方依赖**：`local_router` 是 L0 纯 C++17 核心库，拒绝引入庞大的 Boost 头文件树，极大降低 Windows MSVC/Clang/MinGW 与 Linux 的构建复杂度。
   - **动态交互更新成本**：框图编辑器中模块的尺寸分布非常均匀（通常几十到几百像素），而且高频拖拽时每帧都在 `Update()` 模块坐标。均匀网格在单格内移动只需改一次 `boxes_`（$O(1)$），跨格也只是常数个哈希桶增删；而 R-tree 在高频移动时需要反复触发节点分裂/合并与树重平衡。
   - **并发只读零锁**：传统空间索引常在实例内部维护自增 `query_stamp` 数组来做去重，导致 `Query()` 不可并发调用。`SpatialGrid` 的 `Query()` 和 `QueryUnion()` 均为严格无副作用的 `const` 方法（栈上局部 `std::vector` 排序去重），因此第 5 章 `RouteAllParallel()` 和第 7 章 64 连线并发波次可以无锁并发查询同一份 `SpatialGridIndex`。

2. **为什么默认 `cell_size = 256.0`？**
   > [!NOTE] 工程默认值说明：典型框图模块尺寸在 60~160 px 左右，加上默认局部窗口外扩 `padding = 250.0`、`buffer = 8.0`，默认 `256.0` 与上述尺度相匹配，使单个模块通常只落入 1~4 个格子，局部查询窗口覆盖格数保持在个位数到十几个之间，兼顾内存占用与去重开销。

---

## 6. 边界情况与常见坑

- **非有限坐标与超大坐标**：`SpatialGrid` 并不把 `NaN`/`Inf` 放进 `overflow_`——只要传入 `NaN`、`Inf` 或 `|floor(x / cell_)| > 1e9`，`Coord()` 会直接抛出 `std::out_of_range("grid coordinate")`；反向矩形（`l > r` 或 `t > b`）抛出 `std::invalid_argument("box")`。调用方（如 `LocalOrthogonalRouter`）在上层还会用 `CheckBox()` 提前拦截。
- **重复插入与跨桶冲突**：同一个 `id` 不能同时存在于 `boxes_` 和 `overflow_`，重复 `Insert` 会抛出 `std::invalid_argument("duplicate block")`（参见单测 `SpatialGridCrossRegionDuplicateCheck`）。
- **默认不开启 `allow_overflow`**：`LocalOrthogonalRouter::AddBlock()` 插入普通模块时使用默认值 `allow_overflow = false`，超大块会直接被 `Check()` 拒绝（`> 65536` 格抛 `std::length_error`）；只有像 `ChannelNudger` 索引超长折线包围盒时才显式传入 `allow_overflow = true`。
- **更新不存在的 ID**：`Update()` 和 `Remove()` 在 `boxes_.at(id)` 未命中时会抛出 `std::out_of_range`。调用方需保证生命周期一致（上层 `canvas_core` 的 `SpatialSceneIndex` 就是在其外层封装了 `Upsert` 语义）。

---

## 本章小结

`SpatialGrid<Item>` 用不到 260 行纯 C++17 代码，通过 `std::floor` 负坐标安全分桶、64 位 `(x, y)` 打包键、`overflow_` 超大矩形双向迁移、边界格精确判交 / 内部格批量拷贝、以及 `QueryUnion()` 多窄条合并去重，为整个布线与排版引擎提供了近 $O(1)$ 均摊更新与线程安全并发只读的空间查询底座。

---

## 动手验证

构建并运行与 `SpatialGridIndex` 直接相关的 3 个 L0 单元测试（位于 `tests/local_router_routing_test.cc`）：

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target test_unit -j
./out-Release/test_unit SpatialGridBasic
./out-Release/test_unit SpatialGridCrossRegionDuplicateCheck
./out-Release/test_unit SpatialGridUpdateOverflowBucket
```

你应该看到三行 `PASS` 输出。可以进一步阅读 `tests/local_router_routing_test.cc` 中的 `TestSpatialGridUpdateOverflowBucket()`，观察超大矩形在 `boxes_` 与 `overflow_` 间反复缩放迁移的断言。

---

## 自测问题

1. **为什么 `SpatialGrid::PackKey(int x, int y)` 必须先把 `x` 和 `y` 转成 `std::uint32_t`，再转 `uint64_t` 拼接？**
   <details>
   <summary>查看参考答案</summary>
   如果 `y` 是负数（例如 `-1`），直接将有符号 `int` 隐式提升为 `uint64_t` 会触发二进制补码的符号扩展，变成 `0xFFFFFFFFFFFFFFFF`。再与 `(x << 32)` 做按位或时，高 32 位全被覆写成 `1`，导致所有负 `y` 坐标的格子键值发生严重碰撞。先转为 `std::uint32_t` 可以确保零扩展，高低 32 位互不干扰。
   </details>

2. **在 `SpatialGrid::Query(Rect a)` 中，为什么只有边界格需要逐元素调用 `boxes_.at(id).Intersects(a)`，而内部格可以直接批量拷贝？**
   <details>
   <summary>查看参考答案</summary>
   设查询框 `a` 覆盖的网格范围是 `[g.l, g.r] × [g.t, g.b]`。对于严格位于内部的格子 `(x, y)`（满足 `g.l < x < g.r` 且 `g.t < y < g.b`），整个格子矩形完全被 `a` 包裹。任何登记在该格内的对象，其包围盒必然与该格相交，因而几何上必然与 `a` 相交，无需再查 `boxes_` 做精确相交测试，省去大量哈希查找。
   </details>

3. **什么时候 `Query()` 会放弃遍历网格桶，转而直接线性扫描 `boxes_`？为什么要这样设计？**
   <details>
   <summary>查看参考答案</summary>
   当 `g.Count() > std::max<std::int64_t>(32, boxes_.size())` 时（即查询窗口覆盖的格子总数超过了当前已存储对象数且大于 32）。当用户把视口缩放到极大范围查询稀疏画布时，逐格哈希查找可能要查几万次空桶，而直接遍历 `boxes_` 只需要 $O(|boxes\_|)$，避免了“大框查空地”的性能退化。
   </details>

4. **`QueryUnion()` 相比“先求多个矩形的外包框再调 `Query()`”解决了什么问题？**
   <details>
   <summary>查看参考答案</summary>
   通道分轨时，多条待查询的中间线段可能呈对角线分布或相距较远，它们的联合大外包框会囊括大片无关空白区域，导致捞出大量无关模块。`QueryUnion()` 把每个细长窄条分别映射到各自覆盖的网格，再按格键排序合并，每个网格桶只查一次 `cells_.find(k)`，既避免了外包框膨胀，又避免了重复查同一个格子。
   </details>
