# 第 12 章：L2 纯 Qt5::Gui 六层渲染引擎（`modules/canvas_render/`）

## 本章你将弄懂什么

在架构 DAG 中，**L2（`modules/canvas_render/`）** 是完全脱离 `QWidget` 的纯图形渲染层——它只链接 `canvas_core` 与 `Qt5::Gui`，严禁包含 `<QWidget>`、`<QApplication>` 或 `<QtWidgets>`（由 `scripts/check_repo_redlines.py` 的 `RENDER_FORBIDDEN_INC` 静态拦截）。

读完本章，你将掌握：
1. **双坐标空间投影**：`ViewportCamera` 如何统一世界坐标与屏幕 DIP 坐标的双向变换，并支撑光标锚定缩放、`FitRect()` 与保持中心重置 `100%`。
2. **六层确定性 Z-Order 管线**：`RenderPipeline`、`IRenderPass` 与 `CallbackRenderPass` 如何把背景、区域、信号线/交叉、模块/标注、交互预览与屏幕叠层清晰拆成 6 个 Pass，既支持直接渲染到窗口，也支持 `RenderToImage()` 离屏黄金像素回归。
3. **无白底透明 Tunnel 交叉数学**：`tunnel_crossing_math` 如何通过分段线性 $\alpha(p) = \min_i \alpha_i(p)$ 与 `QLinearGradient(QGradient::LogicalMode)` 实现真正的 `alpha = 0` 净空断口，在彩色 Area 上绝不穿帮。
4. **单源几何与着色协议**：`render_passes.cc` 里的 `ResolveDomainColor()`、像素对齐外框 `ComputeSnappedBlockFrame()`/`DrawSnappedRectBlockBorder()`、`DrawBlockSelectionFrame()` 与分支树裁剪 `BuildHighlightedBranchPlan()` 如何保证实时画布与离屏测试 100% 像素一致。
5. **矢量符号与 HiDPI 缓存**：`block_symbol_painter.cc` 与 `physical_symbol_painter.cc` 如何用纯矢量代码绘制控制/信号源/母线与 20 类电气物理图元，`RenderCacheManager` 如何用 DPR 感知的 LRU 缓存加速子系统 `ContentPreview`。

---

## 一、直觉先行：为什么放弃 `QGraphicsView` 而手写 6 层 `QPainter` 管线？

很多 Qt 工程师第一反应是用 `QGraphicsView` / `QGraphicsScene` 做框图画布。但在 **1,000 ~ 10,000+ 模块、2,000 ~ 20,000+ 连线** 的动态编辑场景下，以及严格的 **Qt 5.12.11** 工具链红线下，`QGraphicsView` 会踩中三道硬墙（详见 `docs/adr/0001-custom-qpainter-spatial-grid-and-localroute.md`）：
- **动态图元树退化**：高频拖拽大量块与折线时，`QGraphicsScene` 的 `BspTreeIndex` 重建和海量 `QGraphicsItem` 虚函数分发会产生明显帧抖动；
- **特效性能悬崖**：`QGraphicsDropShadowEffect` 属于本仓红线禁用 API，大批量模块挂载模糊特效会直接拖垮软件渲染帧率；
- **像素对齐与跨层裁剪困难**：在 `134%` 或 `150%` 等非整数缩放下，想让 1px 控制信号线横竖等宽、让蓝色选中框紧贴纯黑边框零 1px 白缝、让 Tunnel 交叉在彩色 Area 上真正透明而不盖白块，直接掌控 `QPainter` 与世界/屏幕双坐标系反而是最简洁、最可控的方案。

```mermaid
flowchart TB
  Snap["RenderSceneSnapshot (只读场景快照 + ViewportCamera)"] --> Pipe["RenderPipeline::RenderFrame()"]
  Pipe --> L0["Layer 0: GridBackgroundPass (背景与对齐网点)"]
  L0 --> L1["Layer 1: AreaPass (区域底框与标题)"]
  L1 --> L2["Layer 2: SignalAndCrossingPass (控制/物理连线、Tunnel/Hop、焊点与箭头)"]
  L2 --> L3["Layer 3: BlockAndAnnotationPass (软阴影、模块外框、矢量符号、标注)"]
  L3 --> L4["Layer 4: InteractionPreviewPass (Smart Guides、虚线预览与预连接)"]
  L4 --> L5["Layer 5: ScreenOverlayPass (三态选中蓝框、参考角标、Port Value 浮窗)"]
```

---

## 二、实战推演：一条竖线从两条密集横线下穿过时，Tunnel 算法做了什么？

想象一条垂直控制信号线 $x = 200, y \in [0, 100]$ 在 $y_1 = 40$ 和 $y_2 = 52$ 两处先后与两条不同网表的横线相交。假设 `half_gap = 3.0`，`fade_len = 7.0`：
1. **为什么不能在交点盖白色矩形？** 如果这两条线正好画在淡灰蓝色 `Area` 容器上方，盖白色矩形会立刻露出刺眼的“白补丁”。
2. **分段线性最小透明度**：`ComputeTunnelCrossings()` 把每个交点 $c_i$ 定义为一个局部函数 $\alpha_i(p)$：在 $[c_i - 3, c_i + 3]$ 内严格为 `0`（完全透明），向两侧用 `7.0` 长度线性恢复到 `255`。
3. **重叠斜坡自动融合**：因为 $c_2 - c_1 = 12 < 2 \times (3 + 7) = 20$，第一个交点的上升坡 $[43, 50]$ 与第二个交点的下降坡 $[42, 49]$ 发生交叠！`ComputeTunnelCrossings()` 会额外求解相邻斜坡的精确交点，并在所有关键点上调用 `EvaluateTunnelAlpha()` 取 $\min_i \alpha_i(p)$，最终拆分成若干完全不透明的 `solid_spans` 与单调渐变的 `fade_spans`。
4. **屏幕像素格点对齐绘制**：`SignalAndCrossingPass::Render()` 对每个 `fade_span` 构造 `QLinearGradient`（使用 Qt 5.12.11 兼容的默认 `QGradient::LogicalMode`，严禁使用 Qt 5.13+ 的 `QGradient::ObjectMode`），并用屏幕空间整数对齐的 1px 矩形填充，在任意非整数缩放（如 `134%`）下既无白底又无 1px 错位。

---

## 三、全量文件漫游（18 个文件逐一拆解）

我们按 **4 大渲染子域** 覆盖 `modules/canvas_render/` 的全部 18 个文件。

### 子域 A：视口相机与渲染管线骨架（4 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_render/include/canvas/render/viewport_camera.h` | 声明 `ViewportCamera`：管理视口宽高、DPR、缩放比与平移偏移，提供 `SetViewport()`、`SetZoom()`、`SetPan()`、`WorldToScreen()`、`ScreenToWorld()`、`VisibleWorldRect()`、`SetZoomAtAnchor()`、`FitRect()`、`Reset100KeepingCenter()`、`PanByScreenDelta()`。 |
| `modules/canvas_render/src/viewport_camera.cc` | 实现相机坐标变换矩阵与锚点缩放数学（缩放前后保证光标对应的世界点屏幕位置不变），以及 `FitRect()` 的留白计算与 `Reset100KeepingCenter()` 的居中保锚算法。 |
| `modules/canvas_render/include/canvas/render/render_pass.h` | 定义只读绘制输入 `RenderSceneSnapshot`、通道抽象接口 `IRenderPass`（`Name()`、`LayerIndex()`、`Render()`）与管线编排器 `RenderPipeline`（`AddDefaultPasses()`、`AddPass()`、`ClearPasses()`、`PassCount()`、`RenderFrame()`、`RenderToImage()`）。 |
| `modules/canvas_render/src/render_pipeline.cc` | 实现 `RenderPipeline`：按 `LayerIndex()` 排序或追加默认 6 个 Pass；`RenderToImage()` 按给定逻辑宽高和 DPR 创建 `QImage::Format_ARGB32_Premultiplied`（调用 `setDevicePixelRatio(dpr)`），驱动完整 6 层离屏渲染，是 `test_visual_golden` 像素级回归的直接入口。 |

### 子域 B：六层渲染通道与单源视觉公式（7 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_render/include/canvas/render/render_passes.h` | 声明全部 6 个具体 Pass 类（`GridBackgroundPass`、`AreaPass`、`SignalAndCrossingPass`、`BlockAndAnnotationPass`、`InteractionPreviewPass`、`ScreenOverlayPass`）、便于宿主增量挂接的 `CallbackRenderPass`，以及跨 L2/L4 共享的单源视觉函数：`ResolveDomainColor()`、`MakeCanvasFont()`、`ComputeBlockBorderScreenWidthPx()`、`ComputeBlockBorderOpacityFactor()`、`ApplyBlockBorderZoomFade()`、`ComputeBlockSelectionOutlineWidthPx()`、`ComputeBlockSelectionGlowWidthPx()`、`ComputeBlockSelectionOutsetPx()`、`ComputeMultiBoxOutsetPx()`、`ComputeAdaptiveArrowGeometry()`、`TrimHighlightedRouteAgainstUnselected()`、`BuildHighlightedBranchPlan()`、`ComputeSoftShadowScale()`、`IsAxisAlignedRectBlockShape()`、`ComputeSnappedBlockFrame()`、`DrawSnappedRectBlockBorder()`、`DrawBlockSelectionFrame()`、`ComputeSelectedWireHaloWidthPx()`、`ComputeSelectedArrowHaloWidthPx()`、`ComputePhysicalWireScreenWidthPx()`、`ComputeSelectedPhysicalWireHaloWidthPx()`、`MakeSelectedWireHaloPen()`、`MakeSelectedArrowHaloPen()`、`FormatBlockFaceParameter()`。 |
| `modules/canvas_render/src/render_passes_internal.h` | 通道内部共享辅助：`detail::Rgba()`（将 L1 的 `uint32_t` ARGB 转 `QColor`）、`detail::DomainColor()`、`detail::ApplyCameraTransform()`（把 `ViewportCamera` 变换应用到 `QPainter`）。 |
| `modules/canvas_render/src/render_passes.cc` | 实现 `render_passes.h` 中所有共享几何与着色公式：例如 `zoom < 1.0` 时的连续淡化系数 `0.15 + 0.85 * zoom`（`ComputeBlockBorderOpacityFactor()`）、100%→`1.0 px` 至 1000%→`4.0 px` 的连续边框线宽（`ComputeBlockBorderScreenWidthPx()`）、零 1px 白缝的屏幕对齐外框与蓝晕（`ComputeSnappedBlockFrame()`/`DrawSnappedRectBlockBorder()`/`DrawBlockSelectionFrame()`）、单源物理域着色 `ResolveDomainColor()`、分支树高亮裁剪 `BuildHighlightedBranchPlan()` 与块面参数溢出占位退化 `FormatBlockFaceParameter()`。 |
| `modules/canvas_render/src/overlay_passes.cc` | 实现 Layer 0 `GridBackgroundPass::Render()`、Layer 1 `AreaPass::Render()`、Layer 4 `InteractionPreviewPass::Render()` 与 Layer 5 `ScreenOverlayPass::Render()`（绘制选中蓝框、多选参考角括号、Port Value 状态浮窗等）。 |
| `modules/canvas_render/src/signal_crossing_pass.cc` | 实现 Layer 2 `SignalAndCrossingPass::Render()`：调用 `core::BuildConnectionNetIds()` 识别同源/等势网，执行正交/斜线分类、Tunnel/Hop 交叉求解、两遍选中蓝晕+顶层纯黑线芯渲染（避免高亮压住线芯或刺出箭头）、物理线随缩放线宽同步，以及 `ComputeSignalDimensionAnchors()` 信号维度标注。 |
| `modules/canvas_render/src/block_annotation_pass.cc` | 实现 Layer 3 `BlockAndAnnotationPass::Render()`：在 Modern Theme 且 `zoom >= shadow_lod_min_zoom` 下绘制 7 层连续缩放高斯羽化软阴影（零 `QGraphicsDropShadowEffect`），按 `BlockShape` 与 `IsBorderlessPowerGridSymbol()` 绘制语义外框或母线 `DrawBusbarShape()`，调用 `ShouldRenderContentPreview()` + `RenderCacheManager` 贴出子系统缩略图，绘制未连线端口标记（`>` 或物理空心方框 `□`），最后经 `ResolveEffectiveNamePlacement()` 与 `ShouldOffsetBelowLabelFromDownPin()`（带 `kDown` 底部引脚的默认 `kBelow` 块自动避让至无引脚侧，四边均有引脚且居中 `kDown` 时右偏对齐避开底线穿字）渲染块名与非 Area 注释。 |
| `modules/canvas_render/include/canvas/render/tunnel_crossing_math.h` & `modules/canvas_render/src/tunnel_crossing_math.cc` | 独立、无 Qt 依赖的 Tunnel 数学内核：`TunnelFadeSpan`、`TunnelDecomposition`、`SingleCrossingAlpha()`、`EvaluateTunnelAlpha()` 与 `ComputeTunnelCrossings()`。把数学逻辑与 `QPainter` 彻底解耦，确保可以单独做高精度边界单测。 |

### 子域 C：纯 Qt5::Gui 矢量图元绘制器（4 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_render/include/canvas/render/block_symbol_painter.h` | 声明块内矢量符号与 2x 元件库图标渲染接口：`ResolveBusbarColor()`、`DrawBusbarShape()`、`IsBorderlessPowerGridSymbol()`、`DrawBlockVectorSymbol()`、`RenderBlockDescriptorIconImage()`。 |
| `modules/canvas_render/src/block_symbol_painter_internal.h` | 内部共享辅助：`detail::MakeCosmeticPen()`（创建与缩放无关的 1px 细线笔）、`detail::DrawCrispFaceText()`（按屏幕真实浮点字号绘制清晰块面文字）与物理符号分发声明 `detail::DrawPhysicalComponentSymbol()`。 |
| `modules/canvas_render/src/block_symbol_painter.cc` | 实现控制流与通用模块矢量图元：`DrawScopeWaveform()`（示波器波形）、`DrawUnitDelayFraction()`（$1/z$ 分式）、`DrawStepSymbol()`、`DrawPulseSymbol()`、`DrawDataStoreSymbol()`、单线图母线 `DrawBusbarShape()`（含电压等级着色与端部斜线锚点），以及驱动左侧元件库与模型浏览器 2x HiDPI 图标的 `RenderBlockDescriptorIconImage()`。 |
| `modules/canvas_render/src/physical_symbol_painter.cc` | 实现 20 类电气与电力系统物理图元的纯矢量绘制（`detail::DrawPhysicalComponentSymbol()`，辅以 `DrawSineWaveInBox()`、`DrawPolarityPlus()`、`DrawPolarityMinus()`）：涵盖电阻、电感、电容、二极管、MOSFET/IGBT、直流/交流源、接地、变压器、同步发电机、断路器、负荷等，严格遵循刚性旋转与文本正向可读规则。 |

### 子域 D：HiDPI 离屏缓存与帧暂存区（2 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_render/include/canvas/render/render_cache_manager.h` | 声明每帧复用缓冲区 `RenderFrameScratch`（复用 `crossing_coords` 避免每帧堆分配）与离屏缓存管理器 `RenderCacheManager`（按 `(block_id, cache_version, dpr)` 索引的有界 LRU，默认上限 256 条）。 |
| `modules/canvas_render/src/render_cache_manager.cc` | 实现 `BuildPreviewImage()`（将子系统 `PreviewBlock` 缩略图合成到 `dpr` 缩放的 `QImage` 并调用 `setDevicePixelRatio(dpr)`）、`RenderCacheManager::SetDpr()`（DPR 变化自动全量失效）、`InvalidateAll()`（递增 `cache_version_` 并清空 LRU）与 `GetOrBuildPreview()`。 |

---

## 四、为什么这样设计？关键架构权衡

1. **`CallbackRenderPass` 实现 Strangler-Fig 渐进迁移**：
   `CanvasWidget` 早期有大量交互态叠层细节（如动态悬浮提示、局部缓存优化），通过 `CallbackRenderPass`，L4 的 `CanvasWidget` 可以把自定义回调挂载进 `RenderPipeline` 的精确图层位置，既保持了 6 层统一 Z-Order 调度，又允许逐步把通用渲染逻辑下沉到 L2，而不会一次性破坏线上画布。
2. **单源视觉函数消除“实时画布 vs 离屏黄金图”漂移**：
   选中蓝框的线宽、外发光宽度、母线着色、窄缝自适应箭头长度全部收口在 `render_passes.cc`。无论是 L2 离屏 `RenderPipeline::RenderToImage()` 还是 L4 实时 `canvas_render_*.cc`，调用的都是同一套函数，确保黄金图测试真正守护桌面渲染保真度。
3. **严格遵守 Qt 5.12.11 图形红线**：
   - 用 7 层手动羽化半透明矩形替代 `QGraphicsDropShadowEffect`；
   - 用 `QLinearGradient(QGradient::LogicalMode)` 替代 Qt 5.13+ 才有的 `QGradient::ObjectMode`；
   - 文字测量统一使用 `QFontMetricsF::horizontalAdvance()` 而非已弃用的 `width()`；
   - 字体构造统一走 `MakeCanvasFont()`（比例无衬线 + `QFont::PreferNoHinting` + `Kerning`），避免跨平台字体回退导致字符裁切。

---

## 五、常见踩坑与排错指南

1. **在 `modules/canvas_render/` 中误引 `<QWidget>` 或 `<QApplication>`**
   - 后果：直接破坏 L2 纯 `Qt5::Gui` 边界，触发 `scripts/check_repo_redlines.py` 拦截，且导致无 `QApplication` 离屏黄金测试无法链接。
   - 解决：只用 `QPainter`、`QImage`、`QFont`、`QPen`、`QBrush`、`QColor`、`QPainterPath` 等 `Qt5::Gui` 类型。
2. **忘记在多屏切换（DPR 变更）时调用 `RenderCacheManager::SetDpr()`**
   - 后果：把窗口从 100% 屏拖到 150%/200% 高分屏后，子系统 `ContentPreview` 会变模糊或尺寸错位。`SetDpr()` 在检测到 DPR 变化时会自动 `InvalidateAll()`，上层 `CanvasWidget` 在 `screenChanged` 时必须同步调用。
3. **在非整数缩放下直接用世界坐标画 1px 选中框与黑框**
   - 后果：由于浮点取整误差，黑框与外围蓝框之间会出现刺眼的 1px 白缝。务必使用 `ComputeSnappedBlockFrame()` + `DrawSnappedRectBlockBorder()` + `DrawBlockSelectionFrame()` 这组屏幕空间像素对齐原语。
4. **给 `QLinearGradient` 设置 `QGradient::ObjectMode`**
   - 后果：在 Qt 5.12.11 上直接编译失败并被红线脚本拦下。所有 Tunnel 渐变必须使用世界/屏幕显式起止坐标的 `LogicalMode`。

---

## 本章小结

`modules/canvas_render/` 展示了如何用纯 `Qt5::Gui` 打造工业级高保真画布渲染器：`ViewportCamera` 管住双坐标变换，`RenderPipeline` 用 6 个确定性 Pass 管住图层顺序，`tunnel_crossing_math` 用纯数学解决无白底透明交叉，`block_symbol_painter` + `physical_symbol_painter` 提供全矢量清晰图元，`RenderCacheManager` 兜住 HiDPI 离屏缓存性能。所有渲染规则在 L2 即可被 `test_visual_golden` 逐像素锁定。

---

## 动手验证

1. **运行 L2 无 QWidget 像素级离屏黄金测试**：
   ```bash
   ctest --test-dir out-Release -R canvas.visual_golden --output-on-failure
   ```
2. **检查 L2 模块依赖纯净度**：
   ```bash
   python3 scripts/check_repo_redlines.py
   ```
3. **验证 Tunnel 无白底效果**：在 `canvas_app` 中创建一个带淡灰底色的 `Area`，在 `Area` 内交叉布设两条控制信号线并放大至 `400%`，确认交叉处下穿线平滑透明渐隐，直接透出 `Area` 底色而无白色方块。

---

## 自测问题

<details>
<summary>1. 为什么 <code>SignalAndCrossingPass</code> 对选中连线采用“两遍绘制”（先画全部蓝晕，再画全部顶层黑芯与箭头）而不是逐条画完？</summary>

如果逐条画完，后画的选中连线的蓝色宽晕（5–9 px）会盖住先画连线的 1 px 纯黑线芯或交汇箭头，导致交叉/分支处出现蓝晕吞线的视觉破绽。两遍绘制保证所有蓝晕都在最底层，所有 1 px 纯黑线芯和实心箭头都在最顶层，无缝贯通。
</details>

<details>
<summary>2. 当两条横线相距极近（小于 <code>2 * (half_gap + fade_len)</code>）同时穿过同一条竖线时，<code>ComputeTunnelCrossings()</code> 如何避免两个渐变斜坡互相覆盖？</summary>

它会把每个交点的关键边界点以及相邻上升坡与下降坡的交点全部收集并排序，然后在每段子区间中点通过 `EvaluateTunnelAlpha()` 计算 $\alpha(p) = \min_i \alpha_i(p)$，从而把重叠区域的透明度自然压低并拆分成严格单调的 `TunnelFadeSpan`，绝不会出现先变亮再变暗的错误叠加。
</details>

<details>
<summary>3. 为什么 <code>RenderCacheManager</code> 的缓存键必须同时包含 <code>cache_version</code> 和 <code>dpr</code>？</summary>

主题切换、模型内容修改会递增 `cache_version_`（全量逻辑失效），而窗口跨显示器拖动会改变 `dpr`（物理像素分辨率变化）。把两者同时纳入缓存校验，可以确保既不会显示旧主题/旧拓扑的残影，也不会在 2x 屏上误用 1x 模糊位图。
</details>

<details>
<summary>4. 为什么 <code>RenderPipeline</code> 同时提供 <code>AddDefaultPasses()</code> 和 <code>CallbackRenderPass</code>？</summary>

`AddDefaultPasses()` 组装 6 个纯 L2 标准 Pass，供离屏黄金测试和标准渲染直接使用；而 `CallbackRenderPass` 允许 L4 宿主（`CanvasWidget`）在逐步演进期间把带有局部 UI 交互态（如实时拖框 backdrop 缓存、悬浮小地图）的绘制函数按精确 `LayerIndex` 注入同一条管线，保持 Z-Order 一致性。
</details>
