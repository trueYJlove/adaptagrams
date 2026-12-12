# ADR-0001：采用自定义 `QPainter` 管线、`SpatialSceneIndex` 与纯 C++17 `localroute`

* **状态**：Accepted（已采纳并全量落地）
* **日期**：2026-12-01

## 背景与待解决的问题

在画布 UI 改造初期，外部深度调研文档基于通用 Qt 工程经验建议采用 **`QGraphicsView` + `Boost.Geometry R*-tree` + `libavoid`** 技术栈来搭建画布与正交布线引擎。然而本仓库在前期演化中已建设出纯 C++17 零第三方依赖的局部正交路由引擎（`localroute`）、视口空间网格索引及直接绘制的 `QPainter` 原型，并在万级规模场景上验证了性能优势。继续推进正式商业级桌面工程时，需要明确底层技术路线：是推倒重构引入第三方方案，还是在既有自主底座上进行模块化演进。

## 决策

**拒绝引入 `QGraphicsView`、`Boost.Geometry` 与 `libavoid`，正式锁定以下三项自主核心技术底座**：

1. **自定义 `QWidget`（`CanvasWidget`）+ 6 层 `QPainter` `RenderPipeline` + `ViewportCamera`**（`modules/canvas_render` / `modules/canvas_widgets`）：
   * 以世界坐标 / 屏幕 DIP 坐标显式分离替代 `QGraphicsScene` 图元树，绕开动态场景下 `BspTreeIndex` 重建退化与 `QGraphicsDropShadowEffect` 模糊性能悬崖；
   * 支持 `rubber_band_backdrop_` 离屏静帧缓存、LOD 阴影/文字剔除与 `QLinearGradient(QGradient::LogicalMode)` 无白底连续渐隐 Tunnel。
2. **自主空间索引 `SpatialSceneIndex`**（`modules/canvas_core`）+ **`LocalOrthogonalRouter::SpatialGrid`**：
   * 在零第三方库条件下提供近 $O(1)$ 视口块/线/焊点裁剪、Hit-Test 与对齐候选查询，避免引入 `Boost` 重量级头文件依赖（大幅降低 Windows MSVC/Clang/MinGW 构建复杂度）。
3. **纯 C++17 零依赖 `local_router`（`LazyHananAStarSolver` + `ChannelNudger` + `AsyncLocalRouter`）**（`include/localroute/` / `src/`）：
   * 原生遵循“局部最小扰动、同步/异步分离、共享主干随拖、`user_modified` 锁定”原则，异步会话的拖动代理、冷启动回收、后台收敛和整帧绘制分别度量。拖动代理 P99 目标不等于全帧时限。

## 影响与约束

* 后续所有画布 UI 与交互特性均须基于现有 6 层 `RenderPipeline`、`SpatialSceneIndex` 与 `local_router` 演进；
* `include/localroute/` 与 `src/` 严禁引入 Qt 或任何第三方 C++ 库（遵守 [AGENTS.md](../../AGENTS.md)）。


## 补充决策：异步波次的分轨归属

仅限制取回的原始求解数量，仍可能使一次画布定时器回调执行全图分轨并刷新上万条线。沿用单个 Worker 和私有副本，将普通与视口优先分轨都移到 Worker；按完整路线发布带代际的差量，保留未交付部分的回滚信息。代价是全图收口需暂存路线，显示会分多次更新。拒绝用关闭分轨或仅延后整批 UI 工作替代修复。
