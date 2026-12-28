# 商业级 MBD 框图画布 UI 与交互权威规格（`canvas_ui_spec`）

> **文档定位**：本文档提炼自画布 UI 深度调研（R2023b–R2026b 交互参考基线）与当前代码库多阶段落地实践，并已与 `modules/canvas_core`、`modules/canvas_render`、`modules/canvas_widgets` 及 `apps/canvas_app` 源码逐项核验对齐。本文档为画布视觉外观、交互状态机、快捷键真值表、调试叠层与外置校准参数的**唯一功能行为规格**。
> **关联文档**：系统架构与模块依赖见 [ARCHITECTURE.md](../ARCHITECTURE.md)；关键技术选型与行为取舍见 [docs/adr/](../adr/)。

---

## 1. 证据分级体系与美学总纲

### 1.1 五级证据标记约定

为区分硬性行为契约、视觉风格目标与可调手感参数，本规格沿用五级证据标记（外置校准项一律禁止硬编码）：

| 证据标记 | 含义与来源边界 | 工程落地约束 |
| :--- | :--- | :--- |
| **`[规范契约]`** | 明确的用户可见交互语义与几何不变量 | 必须在核心状态机与数据模型中严格保证，并有自动化单测覆盖 |
| **`[行业视觉实证]`** | 行业标准 MBD 框图编辑器证实的符号几何、线型与色彩编码语义 | 保留几何轮廓与视觉语义（如三角形 Gain、三线虚拟总线），像素尺寸与色值参数化 |
| **`[真机实测]`** | 实机对照观察验证的图形学渲染目标（如无白底 Tunnel 渐隐断口） | 必须采用无遮罩透明合成算法，不得退化为实色补丁 |
| **`[工程架构决策]`** | 为实现万级节点 60+ FPS 与零第三方重依赖而选定的实现路线 | 遵循已批准 ADR，严禁擅自推翻既定架构边界 |
| **`[外置校准项]`** | 未公开精确阈值的色值、像素容差、动画时长与悬停延时 | **严禁写死在 `.cc` 中**，统一收敛于 [CanvasThemeConfig.json](../../config/CanvasThemeConfig.json) 与 [InteractionConfig.json](../../config/InteractionConfig.json) |

### 1.2 单一浅色主题与“静默默认、语义着色”原则

* **单一浅色基线**：画布仅提供浅色工作台视觉体系（柔和投影 + Content Preview）。现阶段不引入旧版扁平经典主题、暗色主题、系统暗色监听或双色板反转逻辑。
* **视觉克制原则**：常规拓扑元素（块框 `#FFFFFFFF` / `#FF000000`、标量细实线、未连线端口 `>`）保持高对比黑灰中性色；高饱和语义色仅在瞬态交互或诊断语义出现时介入：
  * 蓝色系：选区轮廓（`#FF3399FF`）、参考基准角括号（`#FF3399FF`，复用 `theme_config_.selection`）、Smart Guides（`#FF4DA6FF`）、端口对齐预连接（`#FF5EB3F6`）；
  * 红色系：悬空未连接线（`#FFD93025`）、编辑时错误（`#FFD93025`）；
  * 琥珀 / 黄色系：编辑时警告（`#FFE69228`）、未回车确认内联输入框（`#FFFBE6`）、信号追踪通路（`#FFF7D154`）；Port Value 浮窗采用白底（`QColor(255, 255, 255, 246)`）配灰/蓝描边；
  * 绿色系：端口悬停反馈、条件断点命中高亮（`#FF2E9E47`）；
  * 紫色系：断点信号高亮（`#FF8E44AD`）；
  * 物理域与采样率：按域/速率语义调色板着色。

---

## 2. 四项核心基础硬约束

| 约束编号 | 规格契约与实现落点 | 证据标记 |
| :--- | :--- | :--- |
| **C1 · 语义几何外框与元数据驱动** | 严禁所有模块画成统一圆角矩形。全部内置块元数据统一由 `canvas::core::BlockRegistry`（[block_registry.cc](../../modules/canvas_core/src/block_registry.cc)，47 类内建块，含 `Sources` 激励源、`Electrical` 电气图元、`Electrical / Power Grid` 7 类单线图 SLD 元件及 `default_physical_signal_pin_ids` 混合端口真值）注册，并在 `BlockSymbolPainter` 与画布 Layer 3 绘制函数（`canvas_render_blocks.cc`）中按 `BlockShape`（含线状母线 `BlockShape::kBusbar`）、`BlockKind`、`type_id` 与 `(quarter_turns, flipped)` 刚性随转变换（$R_{\text{cw}}^{qt} \circ F_h$，保持文本正向可读；`kBusbar` 按几何宽/高与电压等级自适应绘制 `4.5 px` 粗实线、端部 `///` 锚定斜线与已连线焊点）绘制语义外框及专业原理图矢量符号；物理域外框着色统一受 `physical_domains_color_enabled` 控制，并优先尊重用户非零 `foreground_color` 覆写。 | `[行业视觉实证]` + `[工程架构决策]` |
| **C2 · 三级内联改参与占位符退化** | 1) **插入即改**：`edit_key_parameter_on_add = true` 时，通过 Quick Insert / 库拖拽新增 `key_parameter_name` 非空的模块立即进入 `kBlockParameter` 内联输入；<br>2) **快捷键唤出**：选中模块按 `Alt+Enter` 编辑主参数；<br>3) **块面单击直改**：针对 **8 类数值直显块**（`Constant`、`String Constant`、`Gain`、`Goto`、`From`、`Data Store Read`、`Data Store Write`、`Scan String`，见 `IsInlineValueBlockKind`），已单选后单击块面参数区即可原位改写。未回车确认前框底为浅黄 `#FFFBE6`（琥珀描边），变量/表达式通过 `ISymbolEvaluator` 在右侧浮出 `"= <val>"` / `"! <err>"` 实时估值。面积不足时按 `QFontMetricsF::horizontalAdvance()` 自动退化为 `overflow_placeholder`（`-K-` / `-C-` / `-S-` / `-%-` / `-A-`），支持 `Fit to Content` 一键撑开。 | `[规范契约]` + `[行业视觉实证]` |
| **C3 · 块名显示优先级、全局开关与 Hover 最高权** | `CanvasModel` 维护模型级 `hide_automatic_block_names`（默认 `true`，随 `.json` 持久化，可通过 `调试` 菜单或 Inspector Overview 页切换）；`CanvasModel::BlockShouldShowName(id, hovered, selected)`（[canvas_model.cc](../../modules/canvas_core/src/canvas_model.cc)）严格按如下优先级裁决：<br>1) 名称为空 → `false`；<br>2) **`hovered == true` → 立即返回 `true`（无视 `force_hide_name` 等一切隐藏开关）**，UI 配合 `block_name_hover_delay_ms`（默认 `250 ms`）停顿触发；<br>3) `force_hide_name == true` → `false`；<br>4) `force_show_name \|\| manually_renamed \|\| !generated_name \|\| IsSemanticShowNameShape(shape) \|\| !hide_automatic_block_names_` → `true`；<br>5) 否则仅在 `selected == true` 时显示；单块右键 `Format -> Block Name` 提供 `Auto / Name On / Name Off` 三态切换（接入 Undo）。<br>默认放置方位：水平端口块在**块下方**（`kBelow`），含下行引脚的垂直端口块按 `!has_up -> kAbove`、`!has_right -> kRight`、`!has_left -> kLeft` 回退（典型的上下双引脚垂直端口块落在**块右侧**）；支持 `Flip Name` 与拖放至四边；信号标签默认水平在线上（`dy = -10`）、垂直在线右（`dx = +6`），支持 `Ctrl+拖` 复制信号标签。 | `[规范契约]` |
| **C4 · 模块 `5 × 5 px` 世界尺寸硬下限** | 所有模块世界尺寸强制满足 `width >= 5.0 && height >= 5.0`（`InteractionConfig::minimum_block_size_px = 5.0`，由 `ClampBlockDimensions` 在建块 `AddBlockFromTemplate`、缩放 `UpdateBlockResize`、匹配尺寸 `MatchSizeSelection`、模型加载 `ModelSerializer` 及路由器加载 `InstallInitialRouter` 全入口统一钳制）。 | `[规范契约]` |

---

## 3. 视口导航与 `Space` 多态状态机

### 3.1 滚轮与触控板导航互斥真值表

| 输入操作 | `scroll_wheel_controls_zoom = true`（默认） | `scroll_wheel_controls_zoom = false` | 行为细节与配置项 |
| :--- | :--- | :--- | :--- |
| **裸 `Wheel`** | 光标锚定缩放 | 垂直平移 | 缩放步进 `wheel_zoom_step = 1.15`，范围 `[minimum_zoom = 0.10, maximum_zoom = 10.0]`（支持至 1000% 任意连续缩放） |
| **`Ctrl + Wheel`** | 垂直平移 | 光标锚定缩放 | `wheel_pan_step_px = 40.0`，两者严格互斥 |
| **`Shift + Wheel`** | 水平平移 | 水平平移 | `wheel_pan_step_px = 40.0` |
| **触控板双指缩放** | 触发 `ZoomNativeGesture` | 触发 `ZoomNativeGesture` | 以手势中心为世界坐标锚点 |
| **中键 / `Space + 左键拖拽`** | 平移画布 | 平移画布 | 仅空闲态进入 `kPan`；`focusOutEvent` 强制复位 `interaction_.pointer.space_pressed` 防粘滞 |
| **Palette 缩放工具图标（`zoom-in.svg`）拖放** | 拖至模块上特写居中 | 同左 | MIME `application/x-localroute-zoom-tool` 调用 `ZoomToBlock()` |

### 3.2 `Space` 键多态 FSM 与拟合动画

`Space` 键同时承担“自适应全图 / 组合缩放平移 / 长按小地图 / 拖拽平移”四重职责，状态机必须忽略操作系统键盘自动重复事件（`isAutoRepeat()`）：

1. **`SpacePending`（首次按下 `Space`）**：在非拖拽状态（且处于 Movement Mode 时可触发短按 Fit，Selection Mode 下 `Ctrl+Space` 优先用于切换焦点选中，且松开裸 `Space` **不触发** `FitAll()`）记录 `interaction_.pointer.space_pressed = true`，启动 `minimap_delay_ms`（默认 `250 ms`）一次性定时器；若在拖拽中（`interaction_.pointer.drag_kind != DragKind::kNone`）按下 `Space`，仅抑制小地图与释放后的 `FitAll()`，不打断当前拖拽。
2. **`SpaceChord`（计时器窗口内或按住期间触发组合输入）**：
   * `Space + F`：适应当前选区（`FitSelection()`，包含选中模块、高亮连线与选中的 `Area`/文本图片注释，并按与 `FitAll()` 相同的 `UsableViewportInsets` 扣除左侧可见 `EditorPaletteWidget` 占位宽度后在可用视口内居中）；裸按 `F`（无 `Ctrl`/`Alt`）调用 `FitAll()`；
   * `Space + 0` / `Ctrl + 0` / `Alt + 1`：保持当前视口世界中心不变并恢复 `100%` 缩放；裸按 `R`（无 `Ctrl`/`Alt`）调用 `ResetLocalView()`（恢复 `100%` 缩放并优先居中当前 `interaction_.selection.blocks` 包围盒中心，其次居中 `scene_.routing.world_bounds` 中心）；
   * `Space + +/-` / `Ctrl + +/-`：中心或光标缩放；
   * `Space + Arrow` / `Shift + Space + Arrow`：按 `keyboard_pan_step_px = 32.0` 单步平移或按视口尺寸 `keyboard_pan_page_fraction = 0.8` 整页平移。
   触发以上任一分支后抑制松开时的 Fit 动作。
3. **`SpacePan`（`Space + 左键拖拽`）**：按住鼠标左键进入平移态，释放后不触发 Fit。
4. **`Minimap & Hints`（`minimap_delay_ms = 250 ms` 到期无其他输入）**：在局部视图下临时弹出左下角 `Minimap` 与 Pan & Zoom 模式提示（帮助面板显式标注为 Demo 快捷键），松开 `Space` 清除临时呼出态且不执行 Fit。
5. **左下角常驻/自动浮现鸟瞰预览窗（`MinimapMode` + 离屏 `QImage` 缓存）**：
   * **显隐策略**：支持三态 `MinimapMode`——`kAuto`（默认，画布非空且内容超出当前视口时自动在左下角浮现，全图可见时自动隐藏）、`kAlways`（始终显示）、`kOff`（关闭，仍允许长按 `Space >= 250 ms` 在局部视图下兜底呼出），可通过小窗右上角 `×` 热区（切换至 `kOff`）、左下角 `Map: Auto/Always/Off` 胶囊或顶部 `视图 -> 鸟瞰预览` 菜单实时切换；
   * **左下角防遮挡与操作**：停靠画布左下角（默认 `220 × 150 px`，`minimap_height_px` 最小校验下限 `60.0 px`），动态预留左下角 `Map` 胶囊、顶部左上方 `Explorer`/`Browser` 胶囊、`EditorPaletteWidget`（`RefreshWorldBounds()` 同步汇总全部模块、注释/`Area` 矩形及路由折线顶点，使 `FitAll()` / `FitSelection()` 与鸟瞰预览共用完整视觉包围盒并扣除左侧浮动工具条占位宽度以防首尾元素遮挡）及右侧 `Trace` 导航栏 / `Hints` 面板空间并主动避让；Layer 5 对小窗矩形内所有鼠标按键（左/右/中键、双击及 `contextMenuEvent`）与 Idle Hover 执行最高优先级短路拦截（排在 Format Painter 与非指针 Palette 工具之前），支持点击跳转、框内拖拽（`Esc` 或松开 `Space` 隐藏小窗时立即取消 `kMinimapPan` 防幽灵拖拽，松手不关闭 `kAuto`/`kAlways`）以及在预览窗内滚轮以视口中心缩放；
   * **HiDPI 离屏底图缓存与分级内容**：在 `render_state_.minimap.image`（DPR 自适应 `QImage`）中依次绘制 `Area` 半透明地标、`all_conns.size() <= minimap_wire_limit`（默认 `3000`）时的 1 px 简化 `kValid` 信号线以及中性色普通块 / 主题高亮选中块；仅在拓扑/布局/选区/Area/DPR 变更时标脏（拖拽/异步更新期配合 100 ms 防抖），主画布日常平移与缩放零重绘底图、仅实时叠画 1 个当前视口高亮框。
6. **短按释放（仅 Movement Mode 下非拖拽态、既未触发组合键/拖拽、也未超时）**：执行 **Fit to View**（`fit_padding_fraction = 0.05`，最小边距 `fit_padding_min_px = 24.0`）。
7. **平滑动画、初始居中与自动排版视角不变**：桌面端默认启用 `fit_animation_ms = 140` 三次缓出动画（`1 - (1 - t)^3`），鼠标滚轮或拖拽起手即刻中断；离屏或 `fit_animation_ms <= 0`（JSON 默认基线 `0`）时采用零延迟瞬时贴合保障测试确定性。窗口构造期未完成布局时通过 `pending_initial_center_` 延后至 `showEvent`/`resizeEvent` 按真实视口居中并保持 `100%` 缩放。`ArrangeSystemAutomatically()`（无论全图或局部）保持当前视窗缩放与平移位置不变，仅通过 L0 质心回锚机制实现原地稳定重排，不主动改变相机视角。

---

## 4. 选择模态（`M`）、修饰键时序与最小扰动拖拽

### 4.1 两种全局键盘交互模态与三态高亮

按 **`M`** 键在 **Movement Mode（默认，移动模式）** 与 **Selection Mode（选择模式）** 之间切换（由 [ShortcutRegistry](../../modules/canvas_core/src/shortcut_registry.cc) 结合 `Inline Editing Guard` 解析，进入内联编辑时自动屏蔽画布单键热键）：

* **三态蓝色高亮体系**：
  1. 所有选中模块：由 Layer 3 与 Layer 5 共享 `ComputeSnappedBlockFrame` / `DrawSnappedRectBlockBorder` / `DrawBlockSelectionFrame` 实现像素精准对齐：矩形控制模块边框按整数像素宽度渐进分档（`100%–249% → 1 px`、`250%–549% → 2 px`、`550%–849% → 3 px`、`850%–1000% → 4 px`，避免亚像素对称半宽取整跳档）；在原有纯黑边框外侧**零间隙紧贴**（`ComputeBlockSelectionOutsetPx(zoom, border_base_px) = 0.5 * border_w + 0.5 * outline_w`）绘制连续缩放并取整对齐的蓝色实线框（`ComputeBlockSelectionOutlineWidthPx(zoom)`：100%→`3.0 px` 连续增至 1000%→`7.5 px`，`#FF3399FF`）+ 同向向外扩展 `2.0 px` 的柔和外发光（仅位于蓝框外侧四条非重叠边缘条内，绝不向内遮盖纯黑边框且消除 100% 及任意缩放下的 1 px 白缝）；选中态与悬停态块名同步染亮蓝（`selected_block_name = #FF1E88E5`），非选中显式名称保持黑色；
  2. **多选参考基准（`ReferenceSelectionKind`: `kNone / kBlock / kConn`）**：实时框选（按 `MarqueeSession::enter_order` 维护进入序，缩回移出立即取消并顺延）与 `Ctrl/Shift` 加选均准确记录首个选中对象。仅当总选中图元数 `>= 2` 时生效：
     * **① 非母线模块角标**：若首选参考对象为非母线模块，以 `ComputeSnappedBlockFrame(...).border_outer` 为基准在模块蓝框外发光外围绘制 4 角 L 形基准标记（外扩 `std::max(reference_outset_px, sel_outline_w + 4.0)`、`reference_arm_px = 4.8`、线宽 `1.5 px`、`#FF3399FF`，复用 `theme_config_.selection`）；
     * **② 跨元素首选连线加粗**：若首选参考对象为连线且属于跨多元素组合选区（而非单网分支子树），仅该首选连线升级为加粗纯色蓝晕（`9 px`，两边各 `4 px`，箭头蓝边 `4.0 px`）且仍保留中心 `1 px` `rgb(0,0,0)` 纯黑线芯与实心黑芯（单选连线或首选为块时不加粗、模块不画角标）；
     * **③ 分支网父干线高亮与裁剪**：当且仅当**单独选中单个分支网（无任何模块、注释、区域或悬空线选中）**或**框选/多选时首选基准落在当前分支网连线上（`interaction_.selection.reference_kind == kConn` 且经统一网表键命中当前分支网）**时，共享父干线才加粗为 `9 px` 蓝晕，所有下游子线与入线箭头保持普通 `5/7 px` 高亮；若框选全部模块与连线且首选基准为模块（或另一条连线），分支父干线同样保持普通 `5/7 px` 高亮而不额外加粗；若仅选中下游子线，则通过 `BuildHighlightedBranchPlan` / `trimmed_hi_routes`（实时画布与 `>512` 框选叠层共享同一拆分规则）裁剪共享父干线使父线保持未选中原状，仅子线自身正常高亮；
     * **④ 多选蓝色包围框（`HasMultiSelectionBox()`）**：只要选中（块数 + 非 Area 注释数 + Area 数）`>= 2`，即由 `HasMultiSelectionBox()` 触发绘制多选蓝色包围框（外扩由共享连续函数 `ComputeMultiBoxOutsetPx(zoom, multi_box_outset_px, border_base_px)` 计算，基线 `multi_box_outset_px = 4.0`，并在高缩放下始终大于单块蓝框与外发光外沿），与 `FloatingActionBarWidget` 统一调用 `ComputeSelectionWorldBounds`，将块矩形、可见标签留白、选中注释/Area 及两端均在选区内的 `Status::kValid` 内部连线极值（`±4.0 px`）一并纳入，并支持通过 `±6 px` 外框边带 `HitTestMultiSelectionBoxEdge`（悬停 `Qt::SizeAllCursor`）整体拖拽平移全选区与单步 Undo；
  3. **实时框选与回滚**：拖动 `kRubberBand` 矩形（填充 `marquee_fill = #333399FF`、描边 `marquee_border = #FF66A3FF`）期间，每帧通过 `UpdateRubberBandLiveSelection()` 实时更新命中高亮且保持 `overlays_.action_bar` 隐藏（不在拖中逐帧广播 `SelectionChanged()`）；可见图元数 `<= 512` 时实时重绘、`> 512` 时于静态 backdrop 叠画命中层；按 `Esc` 通过 `CancelActiveDrag()` 无损恢复框选前选区与参考对象；
     - 实时参考顺序只保留仍命中的对象，新进入者沿用原距离与类型/ID 规则；加选基底不参与进入时间判定。包围框只为当前细节级别实际显示的块名留白。大图静帧不烘入首帧块/线/注释高亮；低于 15% 时随命中集合实时填充选中块，缩回即清除。低于 35% 时，密集、不透明的普通正交线按像素批绘蓝晕与线芯，仍先按网表裁剪共享干线；箭头、物理线、参考加粗和非正交线的实时样式保留原绘制路径。连线使用 `containment` 时整条显示折线（含所有转折点）必须位于框内或边界上；未完成线路以预览 L 形判定，悬空线以引脚平移后的实际位置判定。默认 `intersection` 仍由任一相交段触发。
     - 同帧新进入的块与线按距框选起点的最小距离平方升序排列。仅数值完全相同时，先块后线、同类按 ID 升序；不得用两两容差判等。待定 L 形连接的两段均参与命中与距离计算。移出后再次进入的对象排在仍命中者之后。
  4. Selection Mode 键盘焦点元素：绘制 `focus_outline_px = 1.5` 蓝色虚线焦点框。
* **双模态键盘行为对照**：

| 快捷键 | Movement Mode（默认） | Selection Mode（按 `M` 进入） |
| :--- | :--- | :--- |
| **`Arrow`** | 移动选中块（`keyboard_nudge_world_px = 1.0`；连续微调合并为单步 Undo，merge ID `1001`） | 焦点跳至该方向最近元素并设为选中 |
| **`Shift + Arrow`** | 10 倍步进加速微调移动选中块（`keyboard_nudge_world_px * keyboard_nudge_shift_multiplier = 10.0 px`；**键盘移块不触发断线**，断线移出为鼠标 `Shift` 起手拖拽手势） | 连续累加选中该方向相邻元素 |
| **`Ctrl + Arrow`** | — | 仅移动虚线键盘焦点，**不改变现有选区** |
| **`Ctrl + Shift + Arrow`** | — | 跳过邻近项，直接选至该方向最远/跨组元素 |
| **`Ctrl + Space`** | — | 切换/累加当前焦点块至选区 |
| **`Enter`** | 单选 `Subsystem`/`ModelReference` 时进入下层子系统 | 切换当前焦点块至选区 |
| **`Ctrl + Home`** | — | 聚焦并选中画布左上角首个元素 |
| **`Ctrl + Alt + A` / 点空白** | 清空全部选区 | 清空全部选区 |

* **其他通用编辑与调试快捷键**：`Ctrl + A` 全选（含全部模块、信号线、悬空线、Area 与文本注释）、`Ctrl + D` 更新模型（基于真实拓扑推导信号类型，如 `Bus Creator` 输出及 `Goto`/`From` 传播推导为 `SignalType::kVirtualBus`）、`Ctrl + C / X / V` 复制剪切粘贴、`Ctrl + Z` 撤销、`Ctrl + Y` / `Ctrl + Shift + Z` 重做、`Ctrl + Shift + X` Comment Out、`Ctrl + Shift + Y` Comment Through、`F10 / F11` 单步仿真调试。

### 4.2 修饰键“起手锁定语义、过程实时调制约束”消歧表

在 `mousePressEvent` 瞬间快照 `shiftAtPress` 与 `ctrlAtPress`，彻底隔离起手动作与拖中约束：

| 命中目标 | `shiftAtPress / ctrlAtPress` 与实时按键 | 确定性语义行为 |
| :--- | :--- | :--- |
| **模块体** | `Shift` 起手按住拖拽 | **断开该块全部关联信号线并移出（Disconnect & Move）** |
| **模块体** | 裸拖起手，拖拽过程中按住 `Shift` | **正交锁轴移动**（投影至 $\|\Delta x\| \ge \|\Delta y\|$ 主轴，不退化为断线） |
| **模块体** | `Ctrl` 起手拖拽（位移 `>= QApplication::startDragDistance()`）或右键拖拽 | **复制并移动所选块及内部连线**（与右键单击弹出上下文菜单严格隔离；未达拖动阈值保留 `Ctrl+点击` 多选语义） |
| **已连信号线** | `Ctrl + 左键拖拽` 或右键拖拽 | 从信号线拉出同源新分支（见第 5 节） |
| **四角 Resize 手柄** | 由 `ActiveResizeHandleBlock()` 裁决：悬停块即时显示，单选块仅当指针位于块体/手柄热区内时显示（`resize_handle_px = 6.0`），指针移出块及手柄热区立即隐去手柄同时保持选中蓝框与块名 | 裸拖自由缩放；拖中 `Shift` 保持宽高比；拖中 `Ctrl` 以块中心对称缩放 |
| **多选 / 混合选区与分支语义** | `Ctrl + 点击` / 框选 / 单击线 | 解除 `interaction_.selection.blocks`、`highlighted_conns`、`dangling_ids`、`annotations` 互斥限制：混合框选同时选中相交模块、信号线、悬空线与注释，混合移动（鼠标拖拽及键盘微调）同步平移选中注释/Area 并维持内部几何连线与外部重布，`CutSelection` 携带模块、内部连线和附着在所剪模块上的悬空线，保留其他注释/Area/悬空线，跨边界连接在留存端生成悬空线，`PasteSelection` / `AddBlockFromTemplate` / `Ctrl+拖拽` 复制清空全选区集合不留残留，混合选区在动作栏与检查器统一判为 `kMultiSelect` 而非单选，混合 `Delete` 直接删除同被选中的边界线（仅单选模块且未选中边界线时仍生成悬空线与 `Signal Line Healing`），`Undo/Redo` 收尾裁剪失效选区与失效 `click_connect` 状态，`Ctrl + A` 全选全部图元；**信号线分支树语义**：非物理网按源端到点击点的连续共线公共前缀匹配整棵下游分支树（消除焊点下游误吸兄弟分支），绘制蓝色高亮时从最后未选中兄弟分叉交点向下游裁剪（焊点圆点仅在选中子树覆盖其上游时染蓝），且 `HitTestSelectedWireEndpoint` 自动过滤被裁剪连接的源端幽灵手柄 |

### 4.3 最小扰动拖拽原则与 4 级对齐吸附

* **最小扰动原则（工程实态口径，见 [ADR-0003](../adr/0003-minimal-perturbation-drag-over-preserve-alignment.md)）**：上游调研曾讨论“移动 ≥3 端口块时连带拖动周边 1–2 端口块”的 Preserve Alignment 机制；经实际手感与确定性评审，本仓库已于提交 `59b5dbe` 显式移除该邻块联动逻辑。无论鼠标拖拽、Resize 还是键盘方向键移动，均**严格仅移动当前选中模块并局部增量重算关联连线**，绝不私自移动未选中的邻接模块。
* **4 级优先级吸附（[CanvasWidget::ComputeBlockDragSnapping](../../modules/canvas_widgets/canvas_snapping.cc)，[声明](../../modules/canvas_widgets/canvas_widget.h)）**：拖拽时按住 `Alt` 临时关闭所有吸附；默认按优先级递减裁决，并带 `snap_hysteresis_px = 2.0` 防抖迟滞：
  1. **端口对齐（`kPort`，`port_alignment_tolerance_px = 5.0`）**；
  2. **Smart Guides 中心与边沿对齐（`kCenter` / `kEdge`，`smart_guide_tolerance_px = 6.0`）**；
  3. **等间距分布（`equal_spacing_tolerance_px = 6.0`）**；
  4. **隐式网格对齐（`kGrid`，`implicit_grid_world_px = 5.0`）**。
* **旋转与翻转策略（`TransformBlockPins`）**：
  * `Ctrl + R` 顺时针 90°、`Ctrl + Shift + R` 逆时针 90°、`Ctrl + I` 水平翻转；
  * `PortRotationMode::kDefault`（控制流模块）：旋转/翻转后按标准阅读顺序重排端口坐标；
  * `PortRotationMode::kPhysical`（物理域模块）：刚性旋转全引脚并严格保留原有相对端口顺序与守恒域标签。
* **原子撤回与拖拽安全**：每个 `CanvasPageSnapshot` 拥有独立 `QUndoStack`（`kUndoStackLimit = 101`，切页互不污染）；拖拽中途触发 `Undo`/`Redo`/`Delete` 时先通过 `CommitActiveDrag()` 原子提交拖拽结果；按 `Esc` 通过 `CancelActiveDrag()` 无痕回滚且不压栈。

---

## 5. 智能连线、分支、动态端口与线路自愈

1. **五类高效连线与预览路径**：
   * **基础拖拽连线与跨类兼容防护**：从源输出口（`port_hit_radius_px = 8.0`、`narrow_block_hit_outset_px = 4.0`）拖至目标输入口；标量单输入端口阻止重复接入已有连线，物理守恒端口（`PhysicalDomain != kNone` 且未标入 `physical_signal_pins`）允许合法多线并联；拖拽连线、`TryAutoConnectBlocks`、`TryBranchToTargetBlock` 与反向拖线分支（Branch Gesture #3）统一通过 `EffectivePinDomain` + `ArePinsCompatible` 拦截物理口与控制口跨类误连；
   * **端口/线型/等势焊点与通道分轨一致渲染**：无论是否开启 `Compilation Visual Preview`，画布绘制（含离屏 `QT_QPA_PLATFORM=offscreen` 测试）均对**未连线物理守恒端口**无条件绘制空心小方框 `□`（置于块体填充与边框之后防裁剪，连线后全部端口标记彻底隐藏），对 `SignalType::kPhysical` 物理连线（含待提交 `kPending` 物理线）**无条件不画终点实心箭头**；通过 `BuildConnectionNetIds` 按同物理域共享 `(block_id, pin_id)` 无向 Union-Find 构建等势网 ID，统一驱动 `ComputeSolderJoints(..., &conn_net_ids)` 等势 T 节点焊点（排除组内起终点、仅在同网组内出点，跨网十字交叉不画焊点）、同网高亮、交叉跳线过滤，并经 `SyncRouterEquipotentialNets()` / `SetEquipotentialNetIds(...)` 同步至 `LocalOrthogonalRouter` 与 `AsyncLocalRouter`，保证 `ChannelNudger` 在局部拖拽重布时保持同物理等势网多源共享母线不裂散；
   * **端口对齐预连接（Preconnect）**：移动块使输入/输出口对齐且间距落在 `preconnect_tolerance_px = 10.0` / 无遮挡范围时浮现淡蓝方向箭头预览，单击即连；
   * **Blue Chevron 提示与连续连线**：在 `zoom >= 0.35`（高细节态）且可见兼容目标 `<= 256` 时，单击控制输出口在兼容未连输入口旁显示蓝色尖括号 `>` 提示，物理守恒端口则跳过已连线端口并在空闲同域端口上绘制无方向方形提示框，悬停 preview、单击固化，按住 `Shift` 连续连接多目标；
   * **多块批量连线**：选中多个源块后 `Ctrl + 点击` 目标块，按垂直序一一配对自动连线；
   * **线上直接插块（Splice）**：拖拽单输入单输出模块压到现有信号线上对齐时，切开原线并串接两端，整步纳入单条 Undo。
2. **四入口分支与主干拖拽**：
   * 四种合法分支入口：① 已有线 `Ctrl + 左键拖拽`；② 已有线右键拖拽；③ 从未连输入口拖到已有线上；④ 选中单条**控制**信号线后（`!is_physical`，高细节态 `zoom >= 0.35` 标示未连兼容输入口，物理线不点亮无关物理端口），点击兼容未连输入口（`>`）或 `Ctrl + 点击` 目标模块直接分叉连线（`TryBranchToTargetBlock`）；
   * 直接拖拽正交线段以左键松手位置为准，仅平移该段及共线共享主干（支持 `<= 5.0` 端口对齐吸附，`Alt` 取消）。最终几何改变的路线置 `user_modified = true`，共用一次撤销，**不回放同源但未联动的旁路**。按 Esc 或沿垂直于线段的方向回到按下位置，恢复原折线和各自的手调标记，保留撤销与重做历史。在仿真预览中，只有原地点击才切换信号值的显示，拖回原位不算点击。
   * `Shift + 拖拽` 线段拐点（`wire_vertex_hit_px = 6.0`）可拉出斜线段（`is_diagonal_manual = true`）。按 Esc 取消，或将拐点移回原位再松手，恢复拖动前的路由和手动斜线标记，不增加撤销记录。选线点击 **Auto-route** 恢复正交避障并清理手动锁。
   * **选中连线后拖动端点**：源端可改接其他兼容输出，目标端可改接空闲兼容输入；物理端口和母线仍按所属域与方向校验。以左键松手位置为准，不以上次悬停位置提交。原地点击、回到原口、命中不兼容或被其他信号占用的输入、落到普通块体或画布外，以及按 Esc 或失焦，都保留原线和撤销历史。拖至空白画布并达到系统拖动距离时才转为悬空线。改接或主动拖离均可一步撤销。
   * **同线几何**：自动布线、移动模块后复用手调线和自动分轨，都不得将非相邻线段自交、相切或重叠的折线标为有效。手调线可合法修补时保留锁定；修补后自交则继续尝试常规布线。分轨候选自交时拒绝该移动并按既有规则重排。不同连线之间的交叉和同网分叉不属于此判据。
3. **动态增口、Bus Selector 与线路自愈**：
   * 拖线靠近多输入块左边缘（`dynamic_edge_band_px = 6.0`）高亮预览新端口号并自动加口；悬停出现带框 `+` 可拖出新口与悬空线；多输入口支持选中按 `Delete` 删口；
   * `Bus Selector` 右边界点击或连入触发 `BusElementPickerPopup`，支持层级点号（如 `bus.sub.sig`）搜索并回车自动创建带 `PortElementLabel` 的输出口（+Undo）；
   * **悬空红虚线（`CanvasDanglingSignal`）**：可点击/框选删除并接入 Undo，绑定块移动/旋转/翻转时全折线刚性跟随；悬空末端（`dangling_endpoint_radius_px = 5.0`，未选中时若与实体引脚重叠则让位引脚）支持拖拽更新自由端坐标或拖至兼容端口（展示正交预览与蓝色端口提示；悬停不兼容端口展示红色虚线禁用预览并在松手时拒绝覆盖坐标），松手命中兼容端口在单条撤销宏内删除悬空线并 `AddWire` 建立正式连接，同时支持与 `interaction_.wiring.click_connect_active` 双向点击接通（端口→悬空端或悬空端→端口）；末端双击弹出上下文预测 Quick Insert。兼容悬空端的高亮缓存只保存自由端世界坐标，实际接线时仍按悬空线 ID 查找并重新校验端口兼容性；
   * **Signal Line Healing**：删除串联中间块后形成 `HealingPair` 断口提示，点击即刻重连上下游；
   * **引线配置校验**：`preferred_pin_stub_world_px` 与 `minimum_destination_stub_world_px` 的取值均为 `[0, 10000]`。引线或动作栏延时非法时，配置服务报告字段名并拒绝整次更新，保留此前配置。
   * **异步画布更新**：分轨在后台执行，画布拖动模块时每次最多接收 128 条完整路线，其他时间最多 512 条，含仅调整轨道的更新。以更新 ID 刷新缓存，以 `NeedsPoll()` 判断是否收敛；不得因原始求解条数为零而漏刷分轨差量。焊点只在当前可见同网集合内排除起终点，按坐标升序及双轴 `1e-3` 容差去重。同一条线的自交或重复段不单独成点。高扇出与普通网络使用相同的严格内部相交、共享段分叉和端点排除规则；不得因扇出增加而采样或省略焊点。
   * **选中焊点**：完整绘制自 25% 缩放开始显示焊点。按裁剪后的选中折线判断上游覆盖，裁剪起点本身不染蓝；另有选中路径已覆盖该点上游时仍染蓝。仅检查正交段（轴向容差 `1e-3`），点在线段上的容差为 `1e-2`，沿折线累计至投影点的距离须严格大于 `1e-2`。选中顺序与扇出数量不得影响判定。
   * **释放旧异步会话**：重置或切换页面若销毁旧路由器，后台分轨在安全检查点停止，等待工作线程退出后释放会话。未完成的分轨结果不能进入新页面。普通拖动换代仍保留已接受的线路，不按销毁处理。
   * **引出段与焊点几何约定**：`minimum_lead_out_world_px = 12.0`、`preferred_pin_stub_world_px = 20.0`、`minimum_destination_stub_world_px = 16.0`（经 `ApplyInteractionConfig` 与 `canvas_widget_detail::BuildRouterConfig` 实时下发至底层路由器；扣掉 `8.0 px` 实心入线箭头后仍保留约 `8.0 px` 舒展直线段，`auto_layout.corridor_end_clearance = 16.0`，且当横向或竖向正对（正交轴投影重叠）源/目标块间距 `< min_dst_stub + buffer = 24.0 px` 时通过 `ComputeFacingTerminalTuning` / `EffectiveMinDstStub` 平滑退化到可用通道空间而不产生反向绕路或锁死多线分轨净宽；若极端窄缝导致末端 `stub_len < arrow_len + tip_inset_world`，渲染层通过 `ComputeAdaptiveArrowGeometry` 按 `eff_arrow_len = clamp(stub_len - 1.0, 4.0, arrow_len)` 自适应微缩箭头并保留选中末段蓝晕；常规场景入线箭头长度仍保持固定视觉尺寸 `input_arrow_length_px = 8.0`，宽线与多轨总线按 `0.85 * eff_len` 裁剪防斜边刺出）、共线合并阈值 `collinear_merge_tolerance_px = 5.0`，拓扑度数 `>= 3` 汇接点自动绘制实心焊点圆点。控制信号网（按 `(src, sp)` 分组的有向分支树）在下游分支 `+` 字正交交叉处**不生成焊点**，并按当前交叉样式绘制跳桥（Hop）或渐隐断口（Tunnel）；真实焊点位置在 Hop 与 Tunnel 两种模式下均跳过交叉裁剪；物理等电位网保留原有 `+` 字汇接焊点语义。

---

## 6. Smart Editing 浮层套件与商业工作台壳层

| 组件 | 触发方式与尺寸/延时 | 核心交互与当前实现约定 |
| :--- | :--- | :--- |
| **`QuickInsertPopup`** | 空白双击 / 悬空线末端双击 / `Ctrl+.`（单击开 Actions、双击切 Blocks） | `470 × 290` 左右分栏，右侧详情面板 `QFrame`（objectName `"QuickInsertDetailsPane"`）显示库路径、端口/直显徽标与功能描述；空白画布双击默认首选项为 `Create Annotation`（直接回车创建注释）；键入字符检索目录并支持上下选择。键盘触发时使用画布内最近的指针事件坐标；尚无位置、已移出或坐标越界时取当前视口中心。双击使用实际点击点。浮窗贴边避让不改变插入位置。取消后不再响应本次选择；模块、注释、标记或区域的完整矩形越出工程坐标范围时提示并拒绝，保留撤销和重做历史。 |
| **`FloatingActionBarWidget`** | 选区附近 `...` 浮标（`action_bar_expand_delay_ms = 220` 展开，`action_bar_exit_grace_ms = 200` 离场宽限，均为可热更新、可持久化的非负整数毫秒） | `kSingleBlock`/`kMultiSelect`/`kSignalLine` 采用 `28×28` 紧凑图标条（`2px` 内边距防图标裁切）+ Tooltip（`kEmptyMarquee` 保留图文按钮），展开/收起发射信号前显式激活并同步尺寸消除布局滞后。单块：`Name Toggle`、`Copy Formatting`、`Related`；`Goto`/`From` 支持 `Ctrl+Shift+Drag` 撕离配对与右键生成配对块；信号线：通过 `AreHighlightedConnsSingleNet` 兼容分支树同网多选，并将 `Auto-route` / `Log` / `Highlight Source/Dest` 作用于选中子树，点击选中锚定于 `interaction_.selection.last_signal_click_world`（拖拽线段/顶点改动路由或执行 `Auto-route`/`RouteAll` 后重置锚点回退中点并刷新定位）；多选：`Create Subsystem`（`Ctrl+G`）、`Create Area`；**空白框选**：统一由 `kEmptyMarquee` 承载 `Create Area` / `Create Subsystem`；**边缘防遮挡**：目标靠近画布顶部或碰撞左上角胶囊 / 左侧 `overlays_.editor_palette` 时自动翻转至目标下方并右移避让。 |
| **`HintsPanelWidget`** | 随交互态自动切入 6 种模态 | 覆盖 Keyboard Selection（`M`）、Movement、Keyboard Movement、Signal Tracing、Pan & Zoom（长按 `Space`）与 Resize；按 **`?`** 切换折叠态并**分模式独立持久化**至 `QSettings("localroute", "block_canvas")`；按 `F1` / `Ctrl+Shift+?` 打开全Vector无Emoji快捷键帮助弹窗 `ShortcutsHelpDialog`。 |
| **`LibraryWidget`** | 左侧顶部常驻可搜索分类树 Dock（默认 `520 px`） | 顶部实时过滤框 + 分类折叠 `QTreeWidget`，全量加载 `BlockRegistry::Default()` 47 类语义块与 2x 矢量图标（含 `Electrical` 分类、`Electrical / Power Grid` 7 类 SLD 元件与混合端口图标），支持拖放与双击建块；混合电气块通过 `physical_signal_pins` 自动隔离物理守恒口与控制信号口连线。 |
| **`ModelBrowserWidget`** | 左侧底部常驻 Dock（默认 `260 px`，与 `LibraryWidget` 垂直分栏，由 `HierarchyChanged()` 驱动刷新） | 显示 `ModelReference` 根与各级 `Subsystem`（`18×14 @2x` HiDPI 矢量图标）；支持 **单击**（当前标签页）、**`Ctrl+单击`**（新标签页）、**`Shift+单击`**（独立新窗口）打开对应层级页面。 |
| **`PropertyInspectorWidget`** | 右侧上下文敏感 4 页 Dock | 自动切换 **Overview / Block / Signal / Multi-Selection** 四视图：Overview 提供路由模式（`Sync / Async`）、交叉样式/分轨/`Signal Dimensions` 与 `Hide Automatic Block Names` 开关及快捷调试按钮（`Viewmarks Gallery...`）；Block 编辑名称/主参数（含实时表达式求值）/颜色/方位/注释态/物理域/采样率/子系统端口标签；Signal 编辑名/Port Value/Logging/TestPoint/Breakpoint；Multi-Selection 提供 Align / Distribute / Match Size。 |
| **桌面壳层、画布锁与 SVG 图标** | `MainWindow` + `EditorPaletteWidget`（`apps/canvas_app` + `modules/canvas_widgets`） | 采用 `Fusion` + `WorkbenchProxyStyle`（禁用 `SH_ComboBox_Popup` 修复上弹错位）、原生折叠自适应 `QToolBar`、左侧悬浮 `EditorPaletteWidget` 底部 **画布锁**（`lock_btn_`，与 `编辑 -> 锁定画布` `act_canvas_lock_` 双向同步）、39 枚 Lucide SVG 图标（映射 42 个 `UiIcon` 枚举，含 `lock.svg` / `lock-open.svg`，Qt 5 的 `ScaledPixmapHook` 入参已是物理像素，`UiSvgIconEngine` 不再乘 DPR；16×16 逻辑图标在 1× / 2× 下分别返回 16×16、32×32 像素且 DPR 分别为 1、2，非方形请求保持画布宽高并居中等比绘制）、动态防碰撞 `LayoutOverlayWidgets()`（`640×480` 小视口零重叠）。**画布锁定**：通过左侧工具条锁图标或 `编辑 -> 锁定画布` 调用 `SetCanvasLocked(bool)` 进入 `is_canvas_locked()` 只读模式后，画布渲染浅灰编辑锁定底色并即刻回滚进行中拖拽，阻塞一切拓扑与几何修改（块/线/注释拖拽、Resize、连线/拆线、Delete、Cut/Paste、Auto-Arrange、Inline Edit 及属性检查器写入等），保留缩放平移与点击查看选区，再次点击锁图标即可解锁恢复编辑。 |

---

## 7. 层级导航、Content Preview、Area、注释、Viewmarks 与持久化

**文件往返约束**：v1 与 v2 可省略原本可选的集合字段；若存在，必须是数组，包括页面的 `annotations` 和每条注释的 `connectors`，不能把对象或 `null` 当成空列表。0 表示空引用或根页，旧文件明确写出的零号块沿用迁移规则。新实体的最大 ID 是 `UINT_MAX-2`；`UINT_MAX-1` 表示计数器耗尽，`UINT_MAX` 保留作命中哨兵。实体耗尽时拒绝新增，不回绕；拒绝打开不替换当前页栈和历史，拒绝保存不覆盖原文件或移动保存点。

1. **层级导航与子系统端口流**：
   * `Ctrl+G` 将选中模块组成子系统。跨边界的输入和输出各自从 1 编序，左侧接输入、右侧接输出；单侧第 101 个起使用扩展端口编号。若编号不足、端口冲突或生成的块越界，则提示并取消分组，保留原拓扑、选区、保存状态与撤销历史；
   * 双击进子系统（当前页）、`Ctrl+双击` 新标签页、`Shift+双击` 新窗口；带 Mask 子系统双击默认打开参数/检查器，点击左下角向下徽章或 **`Ctrl+U`**（Look Under Mask）进入下层；
   * 新标签或新窗口中的子系统是**独立副本**，包含下级页面，不继承源路径。首次保存须另选文件；工作台拒绝使用其他已打开会话的文件。页内导航仍属于原工程。清空、切换预设、打开其他文件、关闭标签或退出窗口前，逐个检查受影响的工程；选择“取消”或保存失败时保留原会话；
   * `Ctrl+C` / `Ctrl+X` 保存所选子系统与模型引用的完整已实例化子树。每次 `Ctrl+V` 为所有者及后代分配新编号；只平移当前页图元，子页保持原几何、手工线和视口。剪切前若页面归属不一致或编号不足则不删除。模块与区域的拖拽复制也复制子树，取消时不留孤页。撤销粘贴移除新树，重做恢复其当前内容，预览根据实际子页重建。
   * 粘贴与拖拽复制按原有复制顺序为目标页模块分配名称。原名空闲时保留；重名时去掉末尾数字（纯数字名保留整串作前缀），从 1 起取最小未占用编号。例如已有 `Gain1`、`Gain3`，复制 `Gain3` 得到 `Gain2`。取消或撤销后，下次复制以页面实际名称为准。
   * 任一活动页偏离保存点、工程显示选项或模型书签变化，均使工程显示 `*`。清空撤销栈不能清除未保存状态。删除子系统断开其整个子树和历史入口；撤销恢复页面及页内撤销栈。旧文件含孤立页、多父页、循环或错误的活动路径时拒绝替换当前工程，不自动删除疑似遗失的内容；
   * 菜单与画廊共用书签读取、新增、跳转；在画廊对两种书签均可改名、刷新、删除。刷新以当前页面、视口和缩略图替换书签目标。个人书签只写入本机设置，不影响工程保存状态；
   * 当前会话中，新子页继承父页的通道分轨设置；返回父页、通过历史切换页面或在新标签中打开子系统时，菜单与检查器总览显示目标页面路由器的实际开关。恢复勾选状态不触发用户切换操作；
   * 编辑父页子系统的名称、参数、显示样式、端口标签或朝向后，再进入子页修改内容并返回。此时在父页撤销或重做这些编辑，应保留返回时更新的子页预览（块与连线）和子页自身的撤销历史；
   * 面包屑路径条 + `Ctrl+[/]` 导航历史（`scene_.pages.nav_history` 上限 64 条） + `Esc` 返回父级并高亮刚才退出的子系统；
   * 未封装且未受保护的 `Subsystem` / `ModelReference` 支持按住 **`Alt + 拖拽端口`** 沿四边移动端口并重排显示顺序（保留原端口 ID）。有效移动只产生一次撤销；Esc 或回到按下位置时恢复原端口和连线几何（含手工走线），单击端口不改动文档。支持按住 **`Alt + 单击子系统边缘`** 动态新增端口（防止劫持正常连线与拖拽）；支持 `PortLabelMode` 四模式（`FromPortIcon` / `FromPortBlockName` / `SignalName` / `none`）及 `F2` / `Ctrl+1` / `Ctrl+2` + `Up`/`Down` 连续快编相邻端口标签。
2. **默认子系统视觉与 Content Preview 完整 7 条抑制规则**：
   默认 `kSubsystem` 模块底色采用基于显式矩形坐标的垂直浅灰渐变（`MakeSubsystemFillBrush`，顶部 `#FFFFFF` 平滑过渡至底部 `#DCDFE4`，不使用 `QGradient::ObjectMode`），预览缓存按 `16 px` 逻辑桶与 DPR 动态生成（`[48,512]×[32,512]`）并以 `1.0` 不透明度配合 `SmoothPixmapTransform` 绘制；内部示意连线为中灰色并附带指向目标子块边界的实心灰箭头，子块采用白底灰边，端口编号采用清晰深灰屏幕空间文字（`QColor(30, 35, 42)`）。新建空白子系统不写入硬编码假预览图（保持干净渐变面板与端口编号）；`CreateSubsystemFromSelection()` 及对应重做路径在建立子页后立即调用 `UpdatePreview` 生成真实内部拓扑缩略图；`UpdatePreview` 计算子页包围盒时同步纳入所有路由折点并附加留白与宽高比均衡，避免转角裁切或单行拓扑过度拉伸。
   `ShouldRenderContentPreview(...)`（[canvas_model.cc](../../modules/canvas_core/src/canvas_model.cc)）同时校验以下 7 条（任一命中即不渲染预览）：
   1. 本块禁用预览（`!block.content_preview_enabled`）；
   2. 仅 `kSubsystem` 与 `kModelReference` 支持内部预览；
   3. 存在不透明 Mask 或自定义 Mask 图标（`opaque_mask || has_custom_mask_image`）；
   4. 子系统权限为读写禁绝或引用模型未加载/受保护（`no_read_or_write || protected_or_unloaded_model`）；
   5. 嵌套深度超限（`nesting_depth > theme.content_preview_max_depth`，默认 `2`）；
   6. 块世界宽高低于阈值（`< content_preview_min_block_width_px (60.0) × content_preview_min_block_height_px (40.0)`）；
   7. 当前屏幕缩放投影像素不足（`block_w * zoom < 36.0 || block_h * zoom < 36.0`）。
3. **Area 容器语义与差异化删除**：
   * 位于下层（Layer 1），带标题与边缘灰色拖拽条（`area_fill = #FFF2F4F7`、`area_grip = #FF8C96A3`）；
   * 拖拽边缘/顶栏连同内部所有块、线、内嵌注释整体平移（+Undo）；**`Alt + 拖拽`** 仅移动 Area 外框；**`Ctrl + 拖拽`** 整组复制；拖拽四角缩放范围；
   * 复制 Area 时，副本的注释连接线指向一同复制的模块、Area 本身或内嵌 Area 的副本；指向同页组外现存对象的连接保留原目标，目标已不存在时只保留原回退点。仅当两端模块都在组内时才复制信号线。编号不足时整组不复制，不产生撤销记录；
   * **差异化删除**：直接单击选中 Area 本身按 `Delete` 仅移除 Area 容器并保留内部元件；框选覆盖 Area 与内部块按 `Delete` 时通过 `interaction_.selection.area_ids` 纳入单一原子 `kDeleteItems` 事务一键连带删除并支持单步 Undo。
4. **富文本 / TeX 注释与连接线（Connector）**：
   * `CanvasAnnotation` 支持 `rich_text_html`、双击 Note 弹出悬浮格式化工具条、`ExpandTeXSymbols()`（23 组希腊字母与数学运算符如 `\alpha`→`α`、`\rightarrow`→`→`）、左键点击含 `link_url` 注释触发 `AnnotationLinkClicked`；
   * Note 多行编辑用 `Ctrl+Enter` 提交，Area 标题与 Markup 单行编辑用 `Enter` 提交，失焦同样提交。单行编辑仅改文字，不继承上次工具条的格式或链接。取消（Esc）或未改动不新增编辑记录；一次提交只撤销、重做当前注释变化的正文、富文本标志、TeX 标志与链接，不改变位置、样式、连接线或其他注释。
   * 在非 Area 注释上按 **`Alt + 左键拖拽`** 至目标块或 Area 拉出 `AnnotationConnector`，随目标移动自动跟随并支持 Undo。
   * 拖动中仅显示虚线预览，松开时重新命中：模块优先；普通注释不作为区域目标，也不穿透它连接下方区域。空白、自身、普通注释、Esc、失焦、保存中断或离页均不生成连接，不改注释位置、脏状态或撤销历史。有效连接独占一步撤销，重做复用原 ID。程序化创建仍允许 Area 作为来源。
   * 普通单条移动的撤销与重做只恢复矩形，保留后续更新的文字和连接；多选成组移动仍作为一步整体回放，Esc 恢复拖动前的位置。
5. **Viewmarks 缩略图画廊与 `.json` 工程持久化**：
   * `ViewmarksGalleryWidget` 提供 `Personal`（本机）与 `Model`（随工程保存）双标签页缩略图、重命名与 `Refresh`；目标子系统被删或加载缺页时对应 Viewmark 自动置 `dimmed = true` 变灰并禁止跳转；
   * `ModelSerializer` + `SchemaMigrator`（`schema_version = 2`）完整存取多层级页面（含 `show_signal_dimensions` 与 `hide_automatic_block_names`）、块、端口、信号维度（`signal_dimension`）、手调折点（含 `is_diagonal_manual`）、Area、富文本注释与 Connector、Model Viewmarks、Sample Time 与 Port Value 过滤选择，向后兼容缺省字段旧 JSON，加载入口强制执行 `5×5` 尺寸钳制，`MainWindow` 维护 `*` 脏状态提示；**只读工程保护**：允许只读 `.json` 打开后进行内存编辑并标记 `*`，保存时检测目标只读属性并弹出三选一提示（**设为可写并保存** / **另存为...** / **取消**并保留脏状态）。
   * **工程快捷键**：文件菜单唯一注册 `Ctrl+O` 和 `Ctrl+S`；工具栏按钮走同一打开/保存入口，但不再重复绑定。焦点在画布或检查器时，`Ctrl+S` 保存当前标签页；保存或确认关闭前先提交有焦点且已修改的检查器文本。
   * **保存失败恢复**：目标目录不可写、文件无法替换等错误会显示目标路径；详情提供失败阶段和可用的系统信息。默认“取消”保留编辑、原路径和撤销保存点，并阻止关闭。“另存为...”针对失败的工程，即使它在后台标签页。取消选文件或选择另一已打开工程的文件均不继续关闭。另存成功后才切换该工程的路径与保存点。工程内容校验失败不提示换路径。
   * **检查器字段**：回车、失焦或保存只提交实际编辑的字段；同一对象刷新时保留正在输入的文本。切换工程标签页时，检查器重绑前先把尚在编辑的文本提交到原工程的当前页，记入原页的撤销栈，不修改新标签页，也不自动写盘。信号改名不能覆盖更新后的总线类型、维度或端口值。编辑 Goto/From 主参数同步修改匹配标签，两者作为一条命令撤销和重做。仅聚焦、重复提交不产生历史。
   * **信号回放**：动作条 Log 统一打开混合选区的日志，全部已打开时统一关闭；右键日志和测试点逐条取反，断点设置为指定值。未改变的标记不产生历史。撤销和重做标记、标签拖动或折点编辑时，不回退独立更新的端口值、显示开关或总线内容。 块名拖放、主信号标签拖动与 `Ctrl+拖` 复制，分别只改变块名方位、主标签位置、附加标签列表；取消拖动不新增历史，也不恢复块或信号的其他属性。撤销接线时暂存移除前的信号记录，重做后还原；非命令式修改仍以保存为准清除脏标。
   * **自动配对**：将连线转换为 Goto/From 时，先在当前页检查所有 Goto 和 From 的有效键（非空 `tag`，否则用 `main_parameter`），包含尚未成对的端点。优先使用 `tag_<连线编号>`，冲突时取第一个空闲的 `_1`、`_2` 等后缀。整对共用一个新键，整次转换可一步撤销和重做；不重命名既有块，不限制用户手工同名。
   * **连线保真**：工程保存连线附加标签的文字、路径比例与次序，以及分支悬空线的锚定类型和世界坐标折点。旧文件省略这些字段时，按无附加标签、端口锚定处理。创建子系统时，挂在选中块上的悬空连线随块进入子页，挂在未选中块上的连线留在父页，撤销/重做不丢失或复制这些连线。
   * **版本边界**：无版本或版本为 0、1 的旧工程仅在内存中升级，保留已有的 `extra_labels` 和 `is_branch_anchor`。显式版本必须是 0 至 2 的整数；拒绝其他版本或类型，不替换当前工程。保存与另存为均写 v2，仅支持 v1 的程序不能打开。
   * **升级操作**：先关闭旧版会话并独立备份，再用新版另存为不同文件名。版本检查不是文件锁，不能阻止已打开的旧会话或旧版“另存为”覆盖同一路径。尚未重新保存的 v1 文件仍有被旧程序回存丢字段的风险；已经丢失的信息无法由迁移恢复。
   * **容量及兼容**：64 MiB（67,108,864 字节）为读写共同上限。超过上限时在打开目标文件之前拒绝保存，保留原文件和未保存状态。读取旧预设时仅将显式块 ID 0 和它的端点引用映射到未使用的正编号，根页 ID 仍为 0。
   * **重开后继续编辑**：普通线与悬空线共用编号；注释与其连接共用另一编号。重开后从全工程恢复下一编号，保留失效模型书签引用的已删页 ID，层序从各页现存对象的最大值继续。工程根字段 `sample_time_filter` 为采样率字符串数组，缺省或空数组均为不过滤；页缩放文件范围为 `[0.01, 100]`，激活时再按当前交互配置限幅。
   * **工程导入**：缺失块或引脚、非法方向、重复或无主的路线引用应返回诊断且不替换当前画布。同步与异步共享待修复集合：缺失、待算、端点失配或未通过几何校验的自动路径局部重算；保留端点正确的手调正交路径以及显式标记为手调斜线的折点，不全局重排。

---

## 8. 六层渲染管线、Tunnel 算法与调试叠层

### 8.1 六层 `RenderPipeline` 与双坐标空间

画布以独立 `ViewportCamera` 隔离世界坐标与屏幕 DIP 坐标，由 L2 `RenderPipeline` 按确定性 Z-Order 调度 6 个渲染 Pass（Layer 0 为 `GridBackgroundPass`，Layer 1–5 由 `canvas_render_pipeline_host.cc` 注册 5 个 `CallbackRenderPass` 实例，拾取优先级与绘制逆序）：

| 图层 | Pass 名称（宿主装配） | 关键图形学与性能规范 |
| :--- | :--- | :--- |
| **Layer 0** | `GridBackgroundPass` | 仅填充纯色画布背景 `scene.canvas_background` |
| **Layer 1** | `CanvasAreaPass` | 视口裁剪后绘制全部 Area 底框、半透明标题与边缘灰条 |
| **Layer 2** | `CanvasSignalPass` | 严格区分 `1px` Cosmetic 控制信号线与抗锯齿物理/电气连线；支持 `zoom < 1.0` 连续淡化、`kPending` 虚线预览、编译态线型、Tunnel/Hop 交叉、焊点、信号 `Sample Time` 徽章、共轴入线箭头及选中态两遍蓝晕绘制（细则见下文） |
| **Layer 3** | `CanvasBlockPass` | 绘制 7 层连续缩放软阴影、`[1.0, 4.0] px` 块边框、屏幕对齐直角矩形与 `kNarrowBar`、未连线端口 `>` / `□`、矢量符号、精细字号文本、块 `Sample Time` / `Edit-Time` 徽章、`trace_dim_veil` 追踪压暗遮罩（`DrawTraceModeOverlay`）、非 Area 注释与 Connector（细则见下文） |
| **Layer 4** | `CanvasPreviewPass` | 当前工具预览：Smart Guides、端口对齐预连接、框选/建块/拖线/注释连接预览等交互瞬态图形 |
| **Layer 5** | `CanvasScreenOverlayPass` | 三态选中框与多选参考角括号（`>256` 块省略外发光并按 `QVector<QRectF>` 批量 `drawRects`）、Resize 手柄、已连端口悬停重接/拖离圆圈提示（选中连线未悬停时不绘制静态两端圆圈）、`Signal Line Healing` 提示胶囊、Port Value 气泡、默认开启的现代浅色卡片式性能诊断 HUD（`#ffffff`/`#f8fafc` 浅底 + `#cbd5e1` 边框 + 标题栏拖拽定位与 `×` 关闭按钮 + 全卡片鼠标/滚轮事件屏蔽以防边缘自动滚屏穿透，并与 `调试` 菜单同步）；拉框与高密度块/线段主动拖拽期间 `Layers 0–3` 缓存为 DPR 感知 `SceneBackdropCache` `QPixmap`（支持 `Mode::kStaticOverlay` 与 `Mode::kActiveMove`） |

* **Layer 2（`CanvasSignalPass`）渲染细则**：
  * **控制信号线 vs 物理/电气连线**：控制信号线采用固定 `1px` Cosmetic 线宽与屏幕整数闭区间像素填充（`draw_crisp_ortho_segs`，任意非整数缩放下横竖等宽且折角零 1px 缺失）；物理/电气连线（`SignalType::kPhysical`）统一采用 `ComputePhysicalWireScreenWidthPx(zoom, 1.4)`（100% 为 `1.4 px`，随缩放线性同步缩放并保留 `1.0 px` 可见性下限）在世界坐标系下开启抗锯齿配合 `Qt::RoundCap + Qt::RoundJoin` 绘制，使之与电气元件矢量引脚（`BlockSymbolPainter`）及母线已连短柄保持完全共轴、同宽与同步缩放（任意缩放均呈连续一体直线）。
  * **低缩放连续淡化**：`zoom < 1.0` 时，全部未选中控制连线（含正交控制线、Tunnel 渐隐过渡段、Hop 拱桥、入线箭头、焊点、自定义/总线/悬空线）及全部未选中物理/电气连线（含默认纯黑与物理域着色态、母线已连短柄）均通过共享 `ApplyBlockBorderZoomFade(..., zoom)` 按 `0.15 + 0.85 * zoom` 连续平滑淡化，而 `zoom >= 1.0` 与选中高亮连线（蓝晕与顶层线芯）保持全不透明不变。
  * **线型、交叉、焊点与箭头**：支持编译态线型、块前景色→输出线继承、无白底 Tunnel / Hop 交叉（1px 控制线 Tunnel 渐隐过渡段 `DrawBucketGapFades` 与 `tunnel_crossing_math.h/.cc` `fade_spans` 同步按屏幕空间 `std::lround` 格点对齐，消除非整数缩放如 `134%` 下的交叉处 1px 错位）、度数 `>= 3` 实心焊点、悬空红虚线、随世界坐标按比例连续缩放的已连入线 `8.0 × 8.8` 实心三角箭头 `▶`（正交箭头在屏幕空间与 1px 控制信号线像素中心严格共轴镜像对称；所有未选中带箭头控制连线统一在末端裁剪 `tip_inset_px * inv_zoom + 0.5 * arrow_len`，确保 1px 线芯稳稳接入实心箭头内部而不从圆形 `SumCircle` 等无矩形外框的尖端穿出）。
  * **选中连线两遍绘制**：选中连线全路径（含常规/Tunnel/Hop/自定义/总线/物理路径）执行**严格两遍绘制**——Pass 1 绘制底层 `#FF3399FF` 无渐变纯色圆角蓝晕（控制线使用 `MakeSelectedWireHaloPen` `Qt::RoundCap + Qt::RoundJoin`，总宽由 `ComputeSelectedWireHaloWidthPx` 锁定为 `[5, 9] px` 奇数整数；物理线使用 `ComputeSelectedPhysicalWireHaloWidthPx(zoom, is_reference)` 按同步线宽自适应外扩包边；带箭头末端裁剪至箭头底边并抑制前向延伸，杜绝线高亮穿出箭头）与随缩放同步增长的圆角箭头外包裹蓝边（`MakeSelectedArrowHaloPen` 采用 `Qt::RoundCap + Qt::RoundJoin`，线宽由 `ComputeSelectedArrowHaloWidthPx(zoom, is_reference)` 计算，外露包裹厚度始终不小于线单侧高亮）；Pass 2 在全部蓝晕之上绘制顶层控制线 `1 px` 严格 `rgb(0,0,0)` 纯黑正交像素对齐线芯或物理线同步缩放抗锯齿线芯、箭头底边 `1 px` 桥接芯线及实心原色箭头填充，确保线芯无断口无缝贯入箭头。
* **Layer 3（`CanvasBlockPass`）渲染细则**：
  * **连续缩放软阴影**：Modern Theme 且 `zoom >= shadow_lod_min_zoom (0.35)` 下绘制按 `ComputeSoftShadowScale(zoom) * inv_zoom` 换算的 **7 层连续缩放高斯羽化软阴影**（`ComputeSoftShadowScale`：100%→`1.0×` 连续增至 1000%→`2.5×`，基于 `kSoftShadowOffsetXPx = 3.0 px, kSoftShadowOffsetYPx = 3.5 px` 与 `0.0..4.5 px` 羽化扩散同步缩放，核心叠加等效不透明度 ~38%–40%，保证放大后阴影不被加粗黑框吞没且不发散）。
  * **块边框宽度与屏幕像素对齐**：模块边框采用连续平滑递增的 `[1.0, 4.0] px` Cosmetic 笔（`ComputeBlockBorderScreenWidthPx`：100%→`1.0 px`、400%→`2.0 px`、700%→`3.0 px`、1000%→`4.0 px`），`zoom >= 1.0` 时严格保持默认 `rgb(0,0,0)` 纯黑全不透明，`zoom < 1.0` 时控制模块边框通过 `ComputeBlockBorderOpacityFactor(zoom)`（`0.15 + 0.85 * zoom`）连续平滑淡化；`zoom >= 1.0` 时轴对齐直角矩形块与实心 `kNarrowBar` 通过共享 `DrawSnappedRectBlockBorder` 在屏幕空间无抗锯齿实色绘制消除灰边并与 Layer 5 选中高亮零间隙衔接（圆形/胶囊/三角形保留抗锯齿且纯黑全不透明，`zoom < 1.0` 保留自然抗锯齿）。
  * **窄条 `kNarrowBar` 与未连线端口 `>`**：`kNarrowBar` 无论处于默认窄条还是人工拉伸放大尺寸均严格按完整块 `rect` 实色/骨架绘制（仅 Library `56×36` 图标保持居中窄条）；未连线端口 `>` 先于块填充绘制由边框自然裁齐内侧，描边宽度随 `zoom_` 等比缩放（下限 `1.3 px`）以保持各缩放比例下的几何宽高比一致，且 `kNarrowBar` 在空闲悬停/点击时要求指针位于条体外侧（`outward_proj > 1.5 px`）方触发端口连线或左边缘动态加口，点击条体本身优先归块选中与整体拖拽（仅拖拽连线吸附态保持宽松磁吸）。
  * **符号、字体、注释与 LOD**：`BlockSymbolPainter` 细线（如正弦波、坐标轴）统一使用 `1.0 px` Cosmetic 笔；块名及块内文本统一由 `MakeCanvasFont`（比例无衬线 + `QFont::PreferNoHinting` + `Kerning` + `TextAntialiasing`）按屏幕空间真实浮点字号绘制；独立裁剪非 Area 注释与 Connector；`text_lod_screen_px (4.5)` 字体剔除。

* **Qt 5.12.11 渲染保真约束**：100% 缩放 `0.5px` 像素对齐 + `Qt::MiterJoin`；自定义光标与离屏缓存按屏幕 `dpr` 构造并调用 `setDevicePixelRatio(dpr)`；`CanvasWidget` 监听顶层 `QWindow::screenChanged` 与 `moveEvent` 自动失效缓存；禁止使用 `QGraphicsDropShadowEffect`、`QGradient::ObjectMode` 与 `QOpenGLWidget`。

### 8.2 无白底渐变 Tunnel（`CrossStyle::kTunnel`）算法

严禁在交叉点绘制白色矩形遮罩（会在彩色 Area 与图片注释上穿帮）。`CrossStyle::kTunnel` 沿下穿线段构建分段线性 Alpha 衰减函数：
$$\alpha(p) = \min_{i=1..k} \alpha_i(p)$$
其中每个严格非连通内点交叉 $p_i$ 具有完全透明半宽 $h = \text{tunnel\_half\_gap\_px}$（默认 `3.0 px`）与羽化长度 $f = \text{tunnel\_fade\_length\_px}$（默认 `7.0 px`）：在 $[p_i - h, p_i + h]$ 严格 $\alpha_i(p) = 0$，两侧线性恢复至 $1$。交点排序后按相邻交点中点划分最近交点区间，在每段内直接裁剪两侧渐变及实线；排序后仅需一次线性扫描。`ComputeTunnelCrossings` 与点采样一致，将 `f <= 1e-9` 作为硬断口，不在断口外生成渐变；主画布仍按缩放将实际羽化长度限制在 `[3.5, 11]`。
* **平局方向开关、选中态断口保真与万级性能保护**：由 `crossing_vertical_under_horizontal` 控制默认下穿方向（`true` 竖穿横、`false` 横穿竖），单选交叉竖线或横线时始终保留交叉点 Tunnel 渐变断口或 Hop 拱桥（不在交叉判定中跳过与已高亮线相交的底线），X/Y 双向均启用 64 空间分桶与成员变量零堆分配缓存；当视口可见交点超过 `300` 时自动切换 `4` 档透明度 × `3` 档 `drawLines` 高速批绘回退；`hop_corner_clearance_px (8.0)` 仅作用于 `CrossStyle::kHop`。

### 8.3 编译态线型、物理域与调试信息叠层

* **模型更新边界**：`Ctrl+D` 只更新当前页。一次完成任意深度的级联，维数限制在 1～65536；同环内输入到 `Bus Creator` 的反馈项各计 1。同名标签合并输入维数最大值和虚拟总线标记的逻辑或；无外部输入的纯标签环取标量 1。失去来源的 `From` 清除上次推导的虚拟总线并回到标量 1；未匹配标签的显式标量维数保留。普通块、总线选择器和子系统边界不隐式传递输入维数。改变类型、物理域或维数时整次记为一次可撤销编辑；重复执行且无变化不改变保存点。
* **编辑态、真实拓扑更新（`Ctrl+D`）、信号维度叠层与 8 种 `SignalType`**：新建常规与 `Bus Creator` 输出线在更新前默认保持 `1px` 细黑标量线，严禁按连接 ID 取模（如 `cid % 8` / `cid % N`）伪造线型、信号维度、物理域、采样率或断点；通过菜单或 `Ctrl + D` 执行 `UpdateDiagram()` 后仅在自动推导范围内更新——依据真实源块拓扑推导 `SignalType::kVirtualBus`（`Bus Creator` 输出及经 `BlockKind/BlockShape` 识别的 `Goto`→`From` 传播链路，切换为紧密三线束 `virtual_bus_offset_px = 2.0`）与 `signal_dimension`（`Bus Creator` 输出求和输入维数并沿 `Goto`→`From` 传播，保留无冲突显式非标量维数），保守物理连线保持 `SignalType::kPhysical`（蓝色无箭头），标量线保持 `kScalar`，同时严格保留用户或预设显式设置的 `kWide`、`kControl`、`kVariableSize`、`kNonvirtualBus` 与 `kArrayBus`；开启 `Signal Dimensions` 后，对 `signal_dimension > 1` 连线近源端与目标端绘制维度数字（标量不绘且遵循 `text_lod_screen_px`）；基于真实信号属性直接渲染全部 8 种类型：标量 `kScalar`（`1px` 细实线）、`kWide`（`wide_wire_world_px = 2.5` 加粗实线，底限 `2.0 px`）、`kControl`（点画/虚线）、`kVariableSize`（加粗虚线）、`kVirtualBus`（三线束）、`kNonvirtualBus`（双轨，各宽 1.3 px、偏移 ±1.2 px）、`kArrayBus`（`array_bus_offset_px = 1.6` 复合阵列总线）与 `kPhysical`；切换 `Signal Logging / Test Point / Breakpoint` 仅更新目标信号标记本身，不自动开启全局视觉预览。
* **4 种 `PhysicalDomain` 多域物理连接与线状母线（`BlockShape::kBusbar` / Track C SLD）**：默认状态下 `physical_domains_color_enabled` 为 `false`，物理连线（统一采用与电气元件内部引脚及母线连接短柄一致的 `ComputePhysicalWireScreenWidthPx(zoom, 1.4)` 缩放同步抗锯齿线宽）与块框均以纯黑色 `#FF000000` 绘制并露出空心方框保守口 `□` 与开口尖括号物理信号口 `>`（由 `physical_signal_pins` 区分）；开启“物理域配色”叠层后按域着色，支持 `kElectrical`（`#FF0072BD`）、`kMechanical`（`#FF2E9E47`）、`kThermal`（`#FFE58B2A`）、`kTwoPhase`（`#FF69BFE8`）与 `secondary_domain` 双物理域左右双色描边。对显式线状母线（`BlockShape::kBusbar` / `BlockKind::kBusbar`），支持沿主轴网格吸附动态插入物理端口、选中母线主轴两端 2 手柄单轴缩放（保持母线厚度恒定且按世界坐标重归一化现有引脚，支持单步 `Undo/Redo`），以及在顶部下拉预设中提供 `-7`（IEEE 9-Bus + 三相故障）、`-8`（500kV 3/2 接线变电站）、`-9`（双母线 + 母联）、`-10`（电网 + 混合闭环控制）、`-11`（3,000 节点省网）与 `-12`（1,338 节点真实省网）等触发 Track C（Modes 1–3）电网一键自动精排的预设。
* **Sample Time 13 槽调色板与 Timing Legend（`Ctrl+J`）**：`SampleTimePalette` 覆盖 `continuous`、`fixed_minor`、`discrete_1..5`、`asynchronous`、`init_term_reset`、`constant`、`multirate`、`union_rate`、`triggered` 共 13 个语义槽位，内置 `classic` 与 Okabe-Ito `color_blind_accessible` 双预设，通过 `TimingLegendDialog`（`Ctrl+J` 或主工具栏 `采样率` 按钮）提供 `Period (s) / Freq (Hz)` 切换、按速率过滤变暗及点击定位源块。
* **Port Value Labels（14 态 + 1 秒节流 + 总线过滤）**：支持全部 14 种语义态（`no data yet`、`ground`、`action`、`fcn-call`、`not a data signal`、`[m×n]`、`...`、`click to add signals`、空、`inaccessible`、`not used`、`removed`、`optimized`、`unavailable`）；启用 `port_value_refresh_interval_ms`（默认 `1000 ms`）合并节流定时器，支持仿真期单击信号线开关白色数值浮窗及 `PortValuePopover` 总线叶勾选与 `Show only selected` 过滤。仿真叠加开关实际改动保存字段时，以及单击线段（未拖动即释放）或低缩放下直接点选信号线切换浮窗时，标题显示 `*` 并触发关闭前保存保护。重复设置相同开关不重置已选浮窗；锁定画布时点线不改变可见性。
* **诊断与追踪徽章**：集成信号记录/测试点开关（接入 Undo）、`BreakpointState` 断点列表与绿色命中箭头、Edit-Time 红/黄诊断卡片；进入 TraceMode 后（仅在 `DrawTraceModeOverlay` 统一绘制，移除 Layer 2 重复未对齐底带），追踪信号线采用屏幕空间像素对齐的严格奇数宽光晕（`ComputeTraceWireHaloWidthPx`：`<3×` 为 `5 px`、`[3×,6×)` 为 `7 px`、`≥6×` 为 `9 px`，当前候选 `+2 px`）叠加中心 `1 px` `fillRect` 线芯以确保两侧像素严格对称且随缩放增长；追踪模块复用 `DrawBlockSelectionFrame`（`≥1.0×` 轴对齐矩形）或无偏移 `bw + 2.0 * ow` 随缩放光晕（非矩形或 `<1.0×`），紧贴边框零缝隙并重绘真实内部图形、子系统渐变与预览/端口标签；支持 **`Left / Right`** 沿源/目标步进追踪、**`Up / Down`** 切换分支候选、**`L`** 开关锚定信号 Port Value 浮窗及 **`Ctrl + Shift + H`** 清除追踪（`Esc` 不退出 TraceMode）。

---

## 9. 12 项外置校准清单与热配置映射

启动时若提供非空 `--config-dir`，只读取该目录。否则从程序目录向上查找默认 `config/`；构建 `canvas_app` 会同步程序旁的默认副本，不改写外部目录。

所有未定死的设计参数均归口于 [ConfigService](../../modules/canvas_core/include/canvas/core/config_service.h)，采用 `config/` **目录级 `QFileSystemWatcher` + `100 ms` 防抖 + `QSaveFile` 原子写**实现零 C++ 重编译热重载（并保持 `ThemeTokens` 编译期默认回退）：

| 校准编号 | 校准目标 | 对应配置字段与文件 |
| :--- | :--- | :--- |
| **`Calibration #1`** | 选框与光晕颜色、块名选中色、参考角括号、焦点框 | `ThemeConfig`: `selection`, `reference`, `selection_glow`, `selected_block_name`, `reference_arm_px`, `reference_outset_px`, `focus_outline_px`, `multi_box_outset_px` (`CanvasThemeConfig.json`) |
| **`Calibration #2`** | 框选矩形填充/描边（默认采用相交即选中策略） | `ThemeConfig`: `marquee_fill`, `marquee_border`, `marquee_outline_px` (`CanvasThemeConfig.json`) |
| **`Calibration #3`** | 块边框、标量/宽线/控制线世界线宽与屏幕保底宽度 | `ThemeConfig`: `block_border_world_px`, `scalar_wire_world_px`, `wide_wire_world_px`, `wide_wire_floor_px`, `control_wire_world_px` |
| **`Calibration #4`** | 阴影与字号/图标 LOD 阈值、Content Preview 尺寸与深度 | `ThemeConfig`: `shadow_lod_min_zoom`, `text_lod_screen_px`, `icon_lod_zoom`, `content_preview_max_depth`, `content_preview_min_*` |
| **`Calibration #5`** | 缩放手柄、端口/线/拐点命中热区、引出段长、预连接与入线箭头几何 | `InteractionConfig`: `port_hit_radius_px`, `narrow_block_hit_outset_px`, `resize_handle_px`, `minimum_block_size_px`, `minimum_lead_out_world_px`, `preferred_pin_stub_world_px`, `minimum_destination_stub_world_px`, `dangling_endpoint_radius_px`, `preconnect_tolerance_px`, `dynamic_edge_band_px`, `wire_segment_hit_px`, `wire_vertex_hit_px`, `line_endpoint_handle_radius_px`；`ThemeConfig`: `input_arrow_*`, `mux_bar_world_width_px`, `arrow_tip_inset_px` |
| **`Calibration #6`** | 4 级吸附容差、共线合并阈值、5px 隐式网格与防抖迟滞 | `InteractionConfig`: `port_alignment_tolerance_px`, `smart_guide_tolerance_px`, `equal_spacing_tolerance_px`, `collinear_merge_tolerance_px`, `implicit_grid_world_px`, `snap_hysteresis_px`；`ThemeConfig`: `smart_guide`, `smart_guide_width_px` |
| **`Calibration #7`** | Action Bar `...` 位置、紧凑/展开尺寸与悬停/离场延时 | `InteractionConfig`: `action_bar_expand_delay_ms`, `action_bar_exit_grace_ms`；`ThemeTokens`: `ActionBar*` 尺寸 |
| **`Calibration #8`** | 滚轮互斥、缩放倍率/上下限、Minimap 模式/延时/连线阈值与 Fit 动画时长 | `InteractionConfig`: `scroll_wheel_controls_zoom`, `wheel_zoom_step`, `wheel_pan_step_px`, `minimum_zoom`, `maximum_zoom`, `fit_padding_*`, `minimap_mode`, `minimap_wire_limit`, `minimap_delay_ms`, `fit_animation_ms`, `minimap_width_px`, `minimap_height_px`, `keyboard_pan_*`, `keyboard_nudge_*` |
| **`Calibration #9`** | Commented Out 灰罩、Comment Through 线色与 `/* */` 徽标尺寸 | `ThemeConfig`: `comment_veil`, `comment_through_line`, `comment_badge_px` |
| **`Calibration #10`** | 交叉样式开关、Tunnel 半宽/羽化与平局下穿方向、Hop 拐角避让 | `InteractionConfig`: `cross_style`, `tunnel_fade_length_px`, `tunnel_half_gap_px`, `crossing_vertical_under_horizontal`, `hop_corner_clearance_px`, `line_hop_radius_px` |
| **`Calibration #11`** | 总线间距、4 种物理域色彩与 13 槽 Sample Time 调色板 | `ThemeConfig`: `virtual_bus_offset_px`, `array_bus_offset_px`, `domain_*`, `sample_time_palette`（`classic` / `color_blind_accessible`） |
| **`Calibration #12`** | 块名悬停延时、Port Value 刷新周期、连续粘贴步长与边缘自动滚屏 | `InteractionConfig`: `edit_key_parameter_on_add`, `block_name_hover_delay_ms`, `port_value_refresh_interval_ms`, `repeated_paste_offset_*`, `edge_scroll_*` |

**边界规则**：缩放下限约束为 `[0.01,100]`，上限为 `[0.5,100]`，限幅后若顺序颠倒则交换。滚轮缩放步长小于 1.01 使用默认值。标量、宽线与控制线世界线宽以及宽线屏幕下界小于 0.5 或非有限时回退到对应默认值；`wide_wire_floor_px` 超过 5 时按 5 处理。整数配置项不将小数或溢出值解释为显式的 0；引线和动作条延时仍遵循整次拒绝规则。

### 主题 v1：生效项与旧文件兼容

[随附主题](../../config/CanvasThemeConfig.json) 与默认配置显式保存后的 JSON 对象一致。`schema_version` 是版本标记，不是视觉开关。调色板先应用 `sample_time_palette.preset`，再用显式色槽覆盖；若要使用新预设的全部颜色，请去掉旧色槽，只保留预设名。读取、热重载均不改写原文件；显式保存输出规范化配置，不保留未知键或原排版。

| 旧主题键 | 画布真正使用的设置 | 兼容行为 |
| --- | --- | --- |
| `colors.virtual_bus`、`colors.nonvirtual_bus`、`colors.array_bus` | 普通未高亮总线使用源块前景色，未指定时回退到 `colors.block_border`。 | 三个旧键一直未生效，读取忽略，保存省略。 |
| `dimensions.selection_outline_px`、`dimensions.selection_glow_px` | 选框宽度随缩放从 3.0 到 7.5 px；绘制光晕时再向外延伸 2 px。颜色由 `colors.selection`、`colors.selection_glow` 控制。 | 两个固定宽度键读取忽略，保存省略，保持原缩放和框选行为。 |
| `dimensions.nonvirtual_bus_width_px` | 非虚拟总线采用固定双轨，不能用单线宽度替代；虚拟和数组总线的偏移量见校准 #11。 | 读取忽略，保存省略。 |
| `dimensions.resize_handle_px` | 仅 [InteractionConfig.json](../../config/InteractionConfig.json) 的顶层 `resize_handle_px` 同时控制手柄绘制和命中。 | 旧主题中的合法自定义值仍会读写，默认值 6 保存时省略；主题值不会覆盖交互配置。 |
