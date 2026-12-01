# Simulink R2023b–R2025b 画布核心建模交互 1:1 复刻工程规格书（v3.1 定稿）

> **基准版本**：MATLAB / Simulink R2023b–R2025b（默认浅色现代主题 `EditorModernTheme = "on"`，区别于关闭后的 pre-R2012b `Use classic diagram theme` 模式，参见 [Simulink Settings](https://www.mathworks.com/help/simulink/slref/simulinksettings.html)）。
> **目标读者**：C++17 / Qt（5.12+）画布引擎开发者与 Coding Agent。
> **文档边界**：完整覆盖画布核心建模交互——视口导航与滚轮互斥、缩放渲染与高分屏半像素对齐、选区与框选判定、视觉状态颜色、未连红虚线与编译态线型、差异化模块几何与端口/箭头规范、微角标与 Content Preview、模块操控/四角缩放（不含四边一维缩放）/旋转/Bus Element Port/4 级吸附、信号线正交编辑/主干焊点/端点改接/4 种分支手势/Signal Line Healing、名称内联编辑与事件隔离、Quick Insert 与内嵌浮层、复制粘贴/右键菜单/Undo 事务、完整光标表、状态机拆解与 Qt 六层绘制/事件消解。

---

## 1. 证据分级与复刻精度边界

MathWorks 未公开内部 UI Design Tokens（精确 RGB、命中热区 px、悬停延迟 ms、动画缓动曲线），本文对所有规格条目强制标注三级证据来源，便于 Agent 严格区分“不可更改的行为契约”与“可配置常量”：

| 标记 | 含义 | 开发处理策略 |
| :--- | :--- | :--- |
| **[官方实证]** | 直接来自 MathWorks 官方文档、Release Notes 或 Guy on Simulink 官方工程博客 | **强制 1:1 遵循**，作为行为验收基准 |
| **[行为推演]** | 来自 MATLAB Answers 实测反馈或从官方文档的导出/渲染行为反推 | **默认按此实现**，并在架构上保留可配置开关 |
| **[工程参考值]** | 官方未公开的像素、毫秒、光标或 RGB 数值，基于浅色主题视觉与 Qt 实践给出 | **抽取为 `ThemeTokens` / `InteractionConfig` 常量**，后续对照真机微调 |

---

## 2. 画布坐标系、视口导航与缩放渲染机制

### 2.1 视口平移、缩放与导航交互（含滚轮模式互斥规则）

| 分类 | 交互行为 | 触发手势 / 快捷键 | 锚点与行为契约 | 证据与来源 |
| :--- | :--- | :--- | :--- | :--- |
| **缩放（滚轮）** | `Scroll wheel controls zooming = ON`（默认） | `Wheel` | **以当前鼠标指针所在世界坐标为缩放锚点**（Cursor-Centered Zoom）；触摸板同步支持双指捏合（`QNativeGestureEvent::ZoomNativeGesture`） | [官方实证] [Simulink Settings](https://www.mathworks.com/help/simulink/slref/simulinksettings.html) |
| **缩放（滚轮）** | `Scroll wheel controls zooming = OFF` | `Ctrl + Wheel` | 同上（光标锚点）；此时裸 `Wheel` 切换为垂直平移，**两者严格互斥，不可同时触发** | [官方实证] [Simulink Settings](https://www.mathworks.com/help/simulink/slref/simulinksettings.html) |
| **缩放（键盘）** | 步进放大 / 缩小 | `Ctrl + +`（Qt 须兼容主键盘 `Ctrl + =`）/ `Space + +`；`Ctrl + -` / `Space + -` | 以选区中心（若有选中）或视口中心为锚点 | [官方实证] [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| **缩放（预设）** | 重置为 100%（Normal View） | `Alt + 1`、`Ctrl + 0` 或 `Space + 0` | 视口中心复位至 100% 缩放 | [官方实证] [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| **缩放（适配）** | 适应整个模型 / 当前选区 | 短按 `Space`（Fit to View）；`Space + F`（Fit Selection） | 四周保留适度留白（[工程参考值] 视口宽高 5% 或 `24px`），避免紧贴边缘 | [官方实证] [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| **平移（鼠标）** | 自由拖动画布 | 鼠标中键拖拽，或按住 `Space` + 左键拖拽 | 1:1 跟随指针位移 | [官方实证] [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| **平移（滚轮）** | 垂直 / 水平平移 | **ON 模式**：`Ctrl + Wheel`（垂直）、`Shift + Wheel`（水平）；**OFF 模式**：`Wheel`（垂直）、`Shift + Wheel`（水平） | 水平滚轮（Tilt Wheel）直接触发水平平移 | [官方实证] [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| **平移（键盘）** | 步进 / 翻页平移（滚动条可见时） | `Space + Arrow`（步进）；`Shift + Space + Arrow`（翻页） | 消费当前 `Space` 按下事件，松手不再触发 Fit | [官方实证] [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| **导航（层级）** | 进入子系统 / 返回父层 / 历史 / Mask | 当前页进入：双击或 `Enter`；新标签页：**`Ctrl + 双击`**；新窗口：**`Shift + 双击`**；返回父层：**`Esc`**（高亮刚退出模块）；历史后退/前进：**`Ctrl + [`** / **`Ctrl + ]`**；查看 Mask 下层：**`Ctrl + U`**；顶部 Explorer Bar 面包屑直跳 | 返回父层时恢复父层先前的缩放与视口位置并高亮刚退出的子系统块 | [官方实证] [Navigate Model Hierarchy](https://www.mathworks.com/help/simulink/ug/navigate-model-hierarchies.html)、[Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| **导航（浮层）** | 迷你地图（Miniature Map）与 Viewmarks | 模型局部可见时**长按 `Space`** 弹出 Minimap（点击跳转、拖高亮框平移）；左侧 Palette 管理 Viewmarks（`Personal` / `Model` 双标签） | Minimap 仅在内容超出当前视口时出现 | [官方实证] [Bookmark Your Place](https://www.mathworks.com/help/simulink/ug/bookmark-your-place-in-models.html) |

### 2.2 缩放比例变化时的边框、线宽与高分屏锐利渲染规则

公开资料已证实如下基础事实：
* Simulink Editor 是连续百分比缩放的矢量画布（`ZoomFactor` 参数支持数值百分比、`'FitSystem'`、`'FitSelection'`）[官方实证] ([Simulink Editor](https://www.mathworks.com/help/simulink/slref/simulinkeditor.html), [Model Appearance Parameters](https://www.mathworks.com/help/simulink/slref/model-appearance-parameters.html))。
* 信号线不提供用户级像素线宽设置，仅提供 `WideLines` 开关区分标量线与非标量宽线 [官方实证] ([Model Appearance Parameters](https://www.mathworks.com/help/simulink/slref/model-appearance-parameters.html))。
* 高 DPI 屏与 Metafile 导出观测表明：常规信号线在 100% 缩放下约 1px 逻辑宽度，且画布缩小时具备**“最小屏幕像素保底（Minimum Cosmetic Floor）”**机制 [行为推演] ([MATLAB Answers 284440](https://ch.mathworks.com/matlabcentral/answers/284440-how-to-change-simulink-model-line-widths))。

在 Qt 5.12+ 中必须将所有图元严格划分为 **3 类缩放策略**：

| 图元类别 | 涵盖对象 | 缩放行为模型 | Qt `QPainter` 实现建议 [工程参考值] |
| :--- | :--- | :--- | :--- |
| **A. 固定屏幕像素 / 保底线宽（Cosmetic / Clamped）** | 标量/悬空信号线（Fixed `1px` Cosmetic）；模块边框、宽线与 Area 边框（Clamped Floor） | 常规信号线与悬空红虚线 **无论放大缩小恒定为 `1.0px` 屏幕宽度**（不随画布放大变粗）；模块边框与宽线在缩小时屏幕宽度不低于保底像素，防止亚像素断裂 | 常规/悬空信号线固定 `w = 1.0` 且**强制 `pen.setCosmetic(true)`**；边框与宽线按需保底或启用 Cosmetic |
| **B. 纯世界空间缩放（Pure World-Space）** | 模块矩形尺寸（最小 `5×5` px [官方实证]）、端口锚点、块内图标、Content Preview 缩略图、信号线拐点、模块名/信号标签文字、焊点与箭头基础尺寸 | 严格乘以 `zoom` 矩阵变换；极小缩放下文字触发 LOD 降级 | 随 `QPainter::setWorldTransform` 绘制；建议 LOD 阈值：`fontPt * zoom < 4.5px` 时跳过文字绘制；焊点/箭头在 `zoom < 0.5` 时做 `2.0px` 屏幕保底 |
| **C. 屏幕空间恒定覆盖层（Screen-Space Invariant）** | 选中蓝框外轮廓与**蓝色四角括号**、多选组合外框、键盘焦点蓝色虚线框、四角 **Resize Handles**、信号线端点重连手柄、框选矩形（Marquee）、悬浮 **Action Bar (`...`)**、端口蓝 `>` 与加号框 `+`、Smart Guides 参考线、Signal Line Healing 提示、Port Value Labels 气泡、左侧 Palette、右下 Hints Panel、Miniature Map | **无论缩放比例如何（10%–800%），屏幕视觉尺寸与线宽恒定** | 在独立 Overlay Pass 中 `painter.resetTransform()`，经 `worldToScreen(pt)` 映射后直接按 DIP 绘制 |

**Qt Windows High-DPI 锐利绘制规范 [工程参考值]**：
* **半像素对齐（Crisp 1px Lines）**：在 `zoom == 1.0` 且 `devicePixelRatio == 1.0` 时，奇数屏幕像素宽（`1px`）的纯水平/垂直信号线和模块矩形边框若开启抗锯齿并落在整数坐标上，会被渲染为 2px 灰模糊线。绘制纯正交线段与轴对齐模块外框时，建议在屏幕空间对齐至 `std::floor(x) + 0.5`（或仅对正交段临时关闭 `QPainter::Antialiasing`，而对斜线、三角形箭头、圆弧 Hop、焊点、投影和文字保持 `Antialiasing` 开启）。
* **线帽与拐角**：正交信号线必须使用 `Qt::MiterJoin`（尖角，杜绝默认 `BevelJoin` 导致的 90° 外角缺口）与 `Qt::FlatCap`；信号线末段直接连接至端口锚点并由不透明实心箭头完整覆盖，不做大段回退截断，防止非抗锯齿直线与抗锯齿三角形底边之间出现微弱接缝。

---

## 3. 视觉设计规范、状态颜色、模块几何与微角标体系

### 3.1 交互状态颜色与图形变化对照表（Classic Light Theme）

| 交互对象 / 状态 | 官方已证实视觉表现 [官方实证] | 工程参考色值与尺寸（Light Theme）[工程参考值] | 来源 |
| :--- | :--- | :--- | :--- |
| **画布背景** | 纯白矢量背景；追踪信号时非追踪区域变暗为**深灰色**（darker gray） | 常规 `#FFFFFF`；追踪遮罩 `rgba(128, 128, 128, 0.25)` | [Highlight Signal Sources](https://www.mathworks.com/help/simulink/ug/displaying-signal-sources-and-destinations.html) |
| **普通模块（默认态）** | 现代浅色主题带轻微**投影（drop shadow）**；前景控制边框、背景控制填充；关闭现代主题后无投影 | 填充 `#FFFFFF`；边框 `#000000` (`1.0px`)；默认微投影 `offset(1,2) blur 4 rgba(0,0,0,0.14)`；`Format > Shadow` 加深 | [Configure Model Style Elements](https://www.mathworks.com/help/simulink/ug/configure-model-style-elements.html) |
| **模块悬停（Hover）** | 指针停留在模块上时，临时显示自动隐藏的模块名，并在**四个角显示 Resize Handles**（悬停手柄进入缩放态并弹 Hints Panel）；**不显示** Action Bar `...` | 名称淡入显示；四角手柄 `6×6px` 白底 `#0072BD` 框（屏幕空间恒定） | [Configure Model Layout](https://www.mathworks.com/help/simulink/ug/configure-model-layout.html)、[Configure Names](https://www.mathworks.com/help/simulink/ug/configure-model-element-names-and-labels.html) |
| **选中态（单选 / 多选）** | 选中元素外围显示**实心蓝色轮廓（solid blue outline）**与悬停 `...` Action Bar；**仅多选（≥ 2）**显示围绕整体选区的**组合外框**（拖边框或内部块整体移，点框内空白取消选区） | 外轮廓 `#3399FF`（`2.0px` screen-space）+ 外围光晕 `rgba(51,153,255,0.22)`；多选组合框 `1px` `#3399FF` | [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| **最近选中项（Reference / Primary）** | 除实心蓝框外，额外在四角显示**蓝色角括号（blue corner brackets）**；同时作为 Align / Match Size 的**基准锚点** | `#0072BD`（`2.0px` 实线，每边臂长 `6px`，外扩 `4px` screen-space） | [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html)、[Stateflow Editor](https://www.mathworks.com/help/stateflow/ref/statefloweditor.html) |
| **键盘选择光标（`M` 选择模式）** | 当前聚焦元素外围显示**蓝色虚线框** | `#0072BD`（`1.5px` `Qt::DashLine`，外扩 `4px`） | [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| **框选矩形（Marquee）** | 空白处拖拽绘制选框；支持 `Shift` 追加；空白框选触发建 Subsystem / Area；[行为推演 / 待真机校准] 工程上推荐普通模块与信号线支持相交（Intersection）或可配置 Containment，Area 采用防误选规则（完全包含或命中其边界/标题） | 边框 `#3399FF` (`1.0px`)；填充 `rgba(51,153,255,0.10)` | [Connect Blocks](https://www.mathworks.com/help/simulink/ug/connect-blocks.html)、[Area Annotations](https://www.mathworks.com/help/simulink/ug/visually-organize-models-using-areas.html) |
| **未连接信号线（Unconnected / Dangling）** | **任何一端悬空的信号线（含删块留下的 stub）均绘为红色虚线**，输出悬空端带红色空心 `>`；支持单击/框选选中与 `Delete`/右键删除（可撤销）；**关联块移动/缩放/旋转时整条折线必须刚性平移以保持严格正交（禁止只改单端产生斜线）**；两端接通后立即转为黑色实线 | `#D93025`（`Qt::DashLine`，固定 `1.0px` Cosmetic） | [Connect Blocks](https://www.mathworks.com/help/simulink/ug/connect-blocks.html) |
| **关联模块（Goto / From / Bus Element）** | 选中 `Goto`、`From`、`State Reader`/`Writer`、`In Bus Element` 重复元素或 Dashboard 关联块时，关联块及父子系统呈**紫色高亮** | `#8E44AD` 外框 + 淡紫光晕 `rgba(155,81,224,0.25)` | [Search Model Contents](https://www.mathworks.com/help/simulink/ug/search-model-contents.html)、[In Bus Element](https://www.mathworks.com/help/simulink/slref/inbuselement.html) |
| **Preserve Alignment 联动（R2024a+）** | 移动/缩放/加端口于 ≥ 3 端口块时，联动保持直线拉直的 1–2 端口块及连线呈**绿色高亮**（按住 `Space` 禁用） | `#2E9E47` 外框与信号线高亮（`2.5px`） | [R2024a Release Notes](https://www.mathworks.com/help/simulink/release-notes-R2024a.html) |
| **信号追踪（Trace）** | 追踪路径**黄色**高亮（自定义追加为**红色**）；多分支候选路径呈**蓝色**；其余画布暗灰；伴随底部追踪导航条；须按 **`Ctrl+Shift+H`** 清除高亮（`Esc` 不清空） | 追踪黄 `#F7D154`（`5px` 底层带）；候选蓝 `#1F8CEB`；自定义红 `#E53935` | [Highlight Signal Sources](https://www.mathworks.com/help/simulink/ug/displaying-signal-sources-and-destinations.html)、[sltrace.Graph.highlight](https://www.mathworks.com/help/simulink/slref/sltrace.graph.highlight.html) |
| **端口符号与连线预览** | 未连 `>`，已连输出消失/输入变实心黑色箭头；点击端口显示兼容蓝 `>` + 浅蓝预览线；拖线到多输入块左边时块图标变蓝并显新端口号；块贴近对齐时现浅蓝预连接提示；不兼容域为红虚线/红点 | 未连 `>` `#000000`；提示 `>` `#0072BD`；预览线 `#5EB3F6`；不兼容红 `#D93025` 虚线 | [Connect Blocks](https://www.mathworks.com/help/simulink/ug/connect-blocks.html)、[MATLAB Answers 112221](https://ch.mathworks.com/matlabcentral/answers/112221-problem-in-simulink-connections) |
| **Smart Guides 参考线** | 拖拽模块时动态出现**浅蓝色**对齐/等距参考线（按住 `Alt` 临时跳过） | `#4DA6FF` (`1.0px` screen-space) | [Simulink R2009a Blog](https://blogs.mathworks.com/simulink/2009/03/13/new-%C2%A0release-%E2%80%93-simulink-r2009a/)、[MATLAB Answers 1666829](https://in.mathworks.com/matlabcentral/answers/1666829-simulink-freezes-when-moving-blocks) |
| **Commented Out / Through** | `Ctrl+Shift+X`（断开接地）、`Ctrl+Shift+Y`（直通，入出端口数相等）；R2023a+ 混合选中静默跳过不支持块 | 块内半透明灰罩 + 左上角 `/* */` 角标（Through 叠加水平直通虚线） | [Connect Blocks](https://www.mathworks.com/help/simulink/ug/connect-blocks.html)、[R2023a Release Notes](https://www.mathworks.com/help/simulink/release-notes-R2023a.html) |
| **Area & Markup Annotation** | Area 为实心底色（`Format > Foreground` 改色），悬停边缘现**灰条**，永远位于模块与连线之下；Markup 注释为**浅蓝背景** | Area 默认 `#F2F4F7` + 灰条 `#8C96A3`（高 `6px`）；Markup `#E6F2FF` | [Area Annotations](https://www.mathworks.com/help/simulink/ug/visually-organize-models-using-areas.html)、[Annotate Models](https://www.mathworks.com/help/simulink/ug/annotate-models.html) |

### 3.2 典型模块几何形态、端口分布与名称显示规则

1:1 复刻 Simulink 画布时，核心模块不可全部简化为相同矩形，须遵守以下形态与端口契约：

* **差异化基础外形** [官方实证]：
  * `Inport` / `Outport`：左右半圆的**胶囊形（Pill / Rounded Rectangle）**，内部居中显示端口号 `1`、`2`...。
  * `Gain`：**等腰三角形**（输入在底边中点，输出在顶点，随旋转/翻转变换方向），内显增益表达式（如 `K`、`2`）。
  * `Sum`：**圆形**（默认 `IconShape = 'round'`）或矩形（`'rectangular'`），内部在对应端口侧显示 `+` / `-` 符号。
  * `Mux` / `Demux` / `Bus Creator` / `Bus Selector`：**极窄实心黑条（宽约 `4–6px`）**；Qt Hit-Test 必须对其包围盒向外扩充 `±4px` 容差，防止鼠标难以点中。
  * `Subsystem` / `Model Reference`：标准矩形，左/右/上/下内侧绘制与内部 `Inport`/`Outport` 对应的**端口标签文字**（超出块高度时截断/省略）。
* **端口几何、法向与箭头精确规范** [官方实证 + 工程参考值]：
  * **沿边分布**：同侧 `N` 个端口沿该边均匀分布于 `(2*i - 1) / (2*N)` 位置（`i = 1..N`）；每个端口携带单位外法向向量 `n ∈ {E, W, N, S}`（随旋转/翻转同步变换）。
  * **未连符号 `>`**：位于模块边缘外侧，尖端方向沿信号流向（输入口指向模块内，输出口指向模块外）。
  * **已连实心箭头**：输入口绘制黑色实心等腰三角形（[工程参考值] 饱满比例长 `8.0px`、底宽 `8.8px`，即 `a_half_w = 0.55 * a_len`），常规层尖端微退 `min(0.6 / zoom, 1.2)` 防边框描边磨钝，信号线末段直连锚点并由不透明实心三角形自然覆盖（不做末段大段截断留缝）；输出口已连时隐藏 `>`，线从锚点沿 `n` 引出。
* **自动隐藏模块名（`HideAutomaticName`）生命周期** [官方实证] ([Configure Names](https://www.mathworks.com/help/simulink/ug/configure-model-element-names-and-labels.html))：
  1. 默认自动生成名（如 `Gain`、`Gain1`）在常规态隐藏，悬停或选中时临时显示。
  2. 一旦用户手动改名，转为永久显示。
  3. Action Bar 的 `Show/Hide Block Name` 可显式覆写 `ShowName`。
  4. `Inport`、`Outport`、`Subsystem`、`Goto`、`From`、`Data Store Memory` 等语义标识块默认**始终显示名称**。

### 3.3 完整信号线型、物理域端口与交叉样式

* **编辑态 vs 编译态** [官方实证]：编辑时所有已连信号均绘为细实线（未连信号绘为红色虚线）；执行 `Update Diagram (Ctrl+D)` 或仿真后才呈现类型线型，且仅非标量宽线可由用户开关 ([Signal Basics](https://www.mathworks.com/help/simulink/ug/signal-basics.html))。

| 信号 / 端口类型 | 官方实证 / 社区视觉规范 | Qt 绘制建议 [工程参考值] | 来源 |
| :--- | :--- | :--- | :--- |
| **Unconnected（未连线）** | **红色虚线** + 末端红色空心 `>` [官方实证] | `#D93025` `Qt::DashLine`（固定 `1.0px` Cosmetic） | [Connect Blocks](https://www.mathworks.com/help/simulink/ug/connect-blocks.html) |
| **Scalar（标量）** | 细实线 | 固定 `1.0px` 实线 Cosmetic（不随缩放变粗） | [Signal Basics](https://www.mathworks.com/help/simulink/ug/signal-basics.html) |
| **Wide Nonscalar（向量/矩阵）** | 开启 `Wide Nonscalar Lines` 后绘为粗实线 | `2.5px` 实线（Cosmetic） | [Display Signal Attributes](https://www.mathworks.com/help/simulink/ug/displaying-signal-properties.html) |
| **Control / Function-Call** | **点划线（dot-dashed line）** [官方实证] | `Qt::DashDotLine`（`1.2px`） | [Action Port](https://www.mathworks.com/help/simulink/slref/actionport.html)、[If](https://au.mathworks.com/help/simulink/slref/if.html) |
| **Variable-Size（变尺寸）** | **粗虚线（thick dashed line）** [行为推演] | `Qt::DashLine`（`2.5px`） | [MATLAB Answers 28459](https://www.mathworks.com/matlabcentral/answers/28459-the-find-block-in-simulink-is-fixed-size-but-labeled-as-variable) |
| **Virtual / Nonvirtual Bus & Array of Buses** | 官方 `Signal Basics` 表格区分三种独立线型（文本未给像素参数，需按截图校准） | 经典视觉：Virtual Bus 细三线/虚实复合、Nonvirtual Bus 粗实线带双芯感、Array of Buses 宽双线 [工程参考值] | [Signal Basics](https://www.mathworks.com/help/simulink/ug/signal-basics.html)、[Array of Buses](https://www.mathworks.com/help/simulink/ug/combining-buses-into-an-array-of-buses.html) |
| **Simscape 物理守恒端口与连线** | **无方向性（无箭头）**，仅同域可连；开启 `Simscape Domains` 后按域着专属色并传播至块图标（关闭则全黑）[官方实证] | 守恒端口绘为空心小方块 `□`；常见域色：电=蓝、机=绿、热=橙、两相流=浅蓝 | [Domain-Specific Line Styles](https://www.mathworks.com/help/simscape/ug/domain-specific-line-styles.html)、[Basic Principles](https://www.mathworks.com/help/simscape/ug/basic-principles-of-modeling-physical-networks.html) |
| **交叉样式（`EditorPathXStyle`）** | 默认且 UI 唯一保留 **Tunnel**（`"grad_pin"`，无底色真缺口的交点端头连续渐变断口）；工具栏不加回交叉样式下拉框（`Hop`/`None` 仅作可选底层配置） | **严禁使用白色矩形覆盖或硬裁完全透明缺口**：直接在横线交点 `cy` 上下沿 `fade_len = clamp(7/zoom, 3.5, 11.0)` 施加 `QLinearGradient` 连续渐隐至 `kMinFadeAlpha = 16`（保持淡灰连接感且兼容所有背景/Area） | [Simulink Settings](https://www.mathworks.com/help/simulink/slref/simulinksettings.html) |

* **官方默认采样时间调色板（`simulink.sampletimecolors.Palette`）** [官方实证] ([View Sample Time Information](https://www.mathworks.com/help/simulink/ug/how-to-view-sample-time-information.html))：Continuous `#000000`、Fixed-in-minor-step `#7D7D7D`、Asynchronous `#C05CFB`、Init/Term/Reset `#CB845D`、Constant `#D1048B`、Multirate `#8B6606`、Union `#674C06`。

### 3.4 画布微角标（Badges）、Port Value Labels 与 Content Preview

| 画布叠加物 | 官方实证交互与视觉规则 | 触发/开关与来源 |
| :--- | :--- | :--- |
| **Signal Logging 徽章** | 信号线上显示**蓝色徽章**；右键徽章打开 Instrumentation Properties | `Debug > Information Overlays > Log & Testpoint` ([Signal Logging](https://www.mathworks.com/help/simulink/ug/exporting-signal-data-using-signal-logging.html)) |
| **Test Point 徽章** | 输出口 `TestPoint = 'on'` 时显示画布图标（与 Signal Logging 同时启用时呈现组合图标）；外部 `Simulink.Signal` 配置不显示 | 同上 `Log & Testpoint` ([Test Points](https://www.mathworks.com/help/simulink/ug/working-with-test-points.html)) |
| **Signal Breakpoint 徽章** | 信号线上显示**红色圆点**（支持 `Enabled`/`Disabled`/`Invalid` 三态）；点击打开 Breakpoints List 并**紫色**高亮；命中暂停时叠**绿色箭头**且上游模块**绿色高亮**（单步调试 `F10`/`F11`/`Shift+F11`） | [Breakpoints List](https://www.mathworks.com/help/simulink/slref/breakpointslist.html)、[Signal Breakpoints](https://www.mathworks.com/help/simulink/ug/conditional-breakpoints.html) |
| **Edit-Time 错误/警告角标** | 违规模块高亮，悬停显示错误/警告图标，点击弹出卡片含描述、**Fix**、**Suppress** 与 `?` 按钮 | `Debug > Diagnostics > Edit-Time Errors & Warnings` ([Simulink Editor](https://www.mathworks.com/help/simulink/slref/simulinkeditor.html)) |
| **Sample Time 文本徽章** | 输出端口/线上显示**黑色文本角标**，R2023b+ 编译后无需重新 Update 即可开关；标准文本：`D1..Di`、`Cont`、`FiM`、`Inf`、`V1..Vi`、`A1..Ai`、`U#`、`IE`、`RI#`、`RE#`、`TE`、`N/A` | `Debug > Information Overlays > Text` ([Specify Sample Time](https://www.mathworks.com/help/simulink/ug/how-to-specify-the-sample-time.html)) |
| **Port Value Labels 气泡** | 仿真期间**单击信号线**切换悬浮数值气泡（默认刷新周期 **1 秒**，不随模型保存）；总线信号展开为叶元素列表，点击打开可搜索树选择器；含 `no data yet`、`ground`、`action`、`fcn-call`、`[m*n]` 等状态文案 | [Port Value Labels](https://www.mathworks.com/help/simulink/ug/displaying-block-outputs.html) |
| **Subsystem Content Preview** | `ContentPreviewEnabled = 'on'` 默认开启，在子系统/Model/Variant/Stateflow 块内等比缩略渲染内部拓扑、信号色与高亮；**开启 classic diagram theme 或块小于默认库尺寸或带 Opaque Mask 时自动关闭** | `Format > Content Preview` ([Preview Content](https://www.mathworks.com/help/simulink/ug/preview-content-of-hierarchical-items.html)) |

---

## 4. 交互状态机拆解（FSM Architecture）

### 4.1 顶层画布状态集合

1. `Idle`（悬停命中检测：光标切换、自动隐藏块名临时显示、悬停/已选模块四角 Resize Handles、已选线端点改接手柄、已选对象 Action Bar `...`、Subsystem 边缘加端口十字）
2. `SpacePending` / `Panning`（区分 `Space` 短按 Fit、长按 Miniature Map、`Space+Drag` 平移、`Space+F/0/+/-/Arrow` 组合键）
3. `MarqueeSelecting` / `EmptyBoxCue`（空白处框选、`Shift` 追加、空框建 Subsystem/Area）
4. `BlockDragPending` / `BlockDragging`（`Shift` 先按断线 vs 拖后按轴向锁、`Ctrl` 复制、`Alt` 关 Smart Guides、`Space` 关 Preserve Alignment、拖上信号线切分并自动旋转、块靠块近距离自动预连接、多选块与内部连线刚性平移）
5. `BlockResizing`（**仅通过四角 Resize Handles 缩放，无四边一维缩放**，彻底避免与 Subsystem 四边加端口及窄条 `Mux` 冲突：`Shift` 等比、`Ctrl` 中心对称、`Alt` 禁吸附、`Space` 禁 Preserve Alignment 绿色联动、最小 `5×5` px 下限）
6. `PortClickConnect` / `PortWiring` / `BranchDragging` / `LineEndpointReattaching`（单击蓝 `>` 预览、拖线智能路由、`Shift` 绕障、悬空红虚线与末端圆圈双击、4 种分支手势与焊点清理、已连线端点重连改接）
7. `SegmentDragging` / `VertexDragging` / `LabelDragging`（正交线段平移、主干焊点随动、共线吸附消点、`Shift+Drag` 拐点斜线、信号名与模块名位置拖拽）
8. `QuickInsertOpen` / `InlineEditing`（双击空白/两次 `Ctrl+.`/线端圆圈双击；双击信号线编辑信号名；双击模块名或 `F2`/`Alt+Enter`；插入后主参数内联框；**全量隔离画布快捷键**）
9. `FormatPainterMode`（Action Bar **Copy Formatting** 触发，光标变**刷子**，点击目标复制色/字体/投影，`Esc` 或点空白退出 [官方实证] ([Configure Style](https://www.mathworks.com/help/simulink/ug/configure-model-style-elements.html))）
10. `TraceMode`（信号溯源高亮态：`Left`/`Right` 步进、`Up`/`Down` 切蓝候选、`L` 显值、底部 Trace 导航条、**`Ctrl+Shift+H`** 清除退出）

### 4.2 状态机 A：选区、框选、键盘模式与 `Space` 多义手势转移表

| 当前状态 | 输入事件 + 修饰键 | 守卫条件（Guard） | 执行动作（Action） | 下一状态 | 来源 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `Idle` | `KeyPress(Space)` (非自动重复) | 非文本编辑态 | 记录按下时间；启动 Miniature Map 延迟计时器（[工程参考值] `250ms`） | `SpacePending` | [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| `SpacePending` | `TimerTimeout(250ms)` | 视口未全显且未消费 | 显示 Miniature Map + Pan/Zoom Hints Panel | `SpacePending` | [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| `SpacePending` | `MousePress(Left)` / `KeyPress(F/0/+/-/Arrow)` | — | `consumed=true`；左键进入平移，或执行对应缩放/滚屏 | `Panning` / `SpacePending` | [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| `SpacePending` | `KeyRelease(Space)` | `!consumed` | 执行 **Fit Diagram to Window**；隐藏 Miniature Map | `Idle` | [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| `Idle` | `MousePress(Left)` on Empty Canvas（含多选组合框内空白） | — | 无 `Shift` 则清选区；记录 `p0` | `MarqueePending` | [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| `MarqueeSelecting` | `MouseRelease(Left)` | 命中 ≥ 1 元素 / 命中 0 元素 | 块与线按配置判据（相交/包围）、Area 按完全包含判定；≥ 1 提交选区（多选显示组合外框与 `...`）；0 弹出建 Subsystem / Area 提示 | `Idle` / `EmptyBoxCue` | [Area Annotations](https://www.mathworks.com/help/simulink/ug/visually-organize-models-using-areas.html) |
| `Idle` | `KeyPress(M)` | 非文本编辑态 | 切换 **Movement Mode**（方向键微移选中块，`Shift+Arrow` 大步移）与 **Selection Mode**（方向键移动蓝色虚线焦点框，`Space`/`Enter` 切换选中） | `Idle` | [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |

### 4.3 状态机 B：模块拖拽、四角缩放、吸附优先级、对齐基准与 Bus Element Port

| 当前状态 | 输入事件 + 修饰键 | 守卫条件（Guard） | 执行动作（Action） | 下一状态 | 来源 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `Idle` | `MousePress(Left)` on Block / Multi-Box Border | — | 更新选区，该块成为 **Reference Object（蓝色四角括号）**；快照 `shiftAtPress`、`ctrlAtPress` | `BlockDragPending` | [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| `BlockDragPending` | `MouseMove` | 超过 `dragThreshold` | `ctrlAtPress`→克隆副本（In/Out Bus Element R2024a+ 弹 **New Port / New Element / Duplicate**）；`shiftAtPress`→**断线自由移动**；否则→带线拖动（多选块间的内部连线整体**刚性平移不重路由**，仅跨边界线增量重路由） | `BlockDragging` | [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html)、[In Bus Element](https://www.mathworks.com/help/simulink/slref/inbuselement.html) |
| `BlockDragging` | `MouseMove` | 拖后按 `Shift` / 持 `Alt` / 持 `Space` | 拖后 `Shift`→轴向锁；`Alt`→跳过 Smart Guides 与吸附；`Space`→禁 Preserve Alignment 绿色联动；端口近距离对齐另一块端口时显**浅蓝预连接提示** | `BlockDragging` | [R2024a Release Notes](https://www.mathworks.com/help/simulink/release-notes-R2024a.html)、[MATLAB Answers 1666829](https://in.mathworks.com/matlabcentral/answers/1666829-simulink-freezes-when-moving-blocks) |
| `BlockDragging` | `MouseMove` → `Release` | 端口落于已有信号线上 | 预览输出 `>` 消失、输入变实心箭头并自动旋转匹配流向；松手切分并接入两端 | `Idle` | [Connect Blocks](https://www.mathworks.com/help/simulink/ug/connect-blocks.html)、[Configure Model Layout](https://www.mathworks.com/help/simulink/ug/configure-model-layout.html) |
| `Idle` | `MousePress(Left)` on Corner Resize Handle | **仅限四角手柄**（无四边缩放） | 记录对角锚点与初始宽高比；`Shift+drag` 保持长宽比、`Ctrl+drag` 围绕中心对称缩放 [官方实证]、`Alt` 禁吸附、`Space` 禁绿色联动；强制 ≥ `5×5` px 下限 | `BlockResizing` | [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html)、[Configure Model Layout](https://www.mathworks.com/help/simulink/ug/configure-model-layout.html) |

* **Smart Guides 与隐式网格吸附优先级** [行为推演 + 工程参考值]：
  1. **最高**：相连端口水平/垂直拉直对齐（Straight-Line Port Snap）；
  2. **次高**：邻近模块外边缘/中心线对齐（Smart Guides 浅蓝参考线）；
  3. **第三**：三块以上等间距分布提示（Equal-Spacing Guides）；
  4. **兜底**：底层隐式逻辑网格（[工程参考值] `5px` 步长）；按住 `Alt` 暂时跳过全部 1–3 级吸附。
* **多选对齐、分布与等尺寸基准锚点** [官方实证]：
  * **Align / Match Size（Width/Height/Size）**：以带有蓝色四角括号的 **Reference Object** 为基准（逐个点选时为**最后选中项**；右键任意已选对象可将其指定为 Reference；`Match` 也可先选基准块再 `Shift+框选` 其他块）([Stateflow Editor](https://www.mathworks.com/help/stateflow/ref/statefloweditor.html), [Configure Model Layout](https://www.mathworks.com/help/simulink/ug/configure-model-layout.html), [MATLAB Answers 1570063](https://ch.mathworks.com/matlabcentral/answers/1570063-match-block-sizes-in-simulink-2021b))。
  * **Distribute / Even Gaps**：在**选区整体包围盒跨度**（最左块左边到最右块右边 / 最上到最下）内均分中心距或空白间隙 ([Stateflow Editor](https://www.mathworks.com/help/stateflow/ref/statefloweditor.html))。
* **模块旋转与端口拖移** [官方实证]：`Ctrl+R`/`Ctrl+Shift+R` 旋转、`Ctrl+I` 水平翻转；默认策略会重排端口以维持左→右/上→下编号，Mask 块可选物理端口旋转与 Icon Rotation；在 Subsystem/Model/Stateflow 上可将端口直接拖至**四条任意边**并自动重编号，悬停四边变十字单击可新建蓝色高亮端口（`Format > Reset Ports` 恢复默认）([Configure Model Layout](https://www.mathworks.com/help/simulink/ug/configure-model-layout.html), [R2023b Release Notes](https://www.mathworks.com/help/simulink/release-notes-R2023b.html))。
* **In/Out Bus Element 块** [官方实证]：双字段点分标签 `PortName.Element`，Action Bar 切换 **Compact / Expanded Notation**，支持按顶层端口或嵌套总线着色；R2024b 起支持叶元素名传播 `<chirp>` ([In Bus Element](https://www.mathworks.com/help/simulink/slref/inbuselement.html))。

### 4.4 状态机 C：端口连线、正交段编辑、4 种分支手势、改接、自愈与 Undo/Copy

| 交互场景 | 触发事件 + 修饰键 | 执行动作与几何/拓扑契约 | 来源 |
| :--- | :--- | :--- | :--- |
| **点击式连线** | 单击端口 | 所有兼容目标旁显示**蓝色 `>`**；悬停显**浅蓝预览线**；单击提交黑线（按住 `Shift` 连续连线） | [Connect Blocks](https://www.mathworks.com/help/simulink/ug/connect-blocks.html) |
| **拖拽式连线** | 端口拖拽 | 实时智能正交路由预览（`Shift` 绕障）；松手于空白处生成**红色虚线未连端**并出现末端圆圈/Quick Insert 提示；双击圆圈按端口方向弹出上下文推荐块列表；**悬空红虚线可点击/框选选中、按 `Delete`/右键删除并撤销，且关联块移动时整线正交刚性随动** | [Smart Signal Routing](https://blogs.mathworks.com/simulink/2012/10/11/smart-signal-routing/)、[Add Blocks](https://www.mathworks.com/help/simulink/ug/add-blocks-to-models.html) |
| **块对块自动连线** | 选中源块 → `Ctrl+Click` 目标块 | 按端口序自动连线（支持多源块）；此外拖动块紧贴另一块未连端口时显浅蓝预连接提示 | [Connect Blocks](https://www.mathworks.com/help/simulink/ug/connect-blocks.html) |
| **4 种分支手势与焊点规则** | 1. `Ctrl+LeftDrag` 信号线；2. `RightDrag` 信号线；3. 从目标输入端口**反向拖至已有信号线**（现焊点预览后松手）；4. 选中已有信号线后配合 `Ctrl+Click` 目标块或单击兼容端口蓝 `>` | 在命中点建立**焊点（Solder Joint，仅逻辑分叉度数 ≥ 3 绘制实心圆点，普通十字交叉不画焊点）**；删除冗余分支使度数降回 2 后自动消除焊点并合并共线段 | [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html)、[Solder Joint Blog](https://blogs.mathworks.com/simulink/2012/10/22/you-say-%E2%80%9Cs%C8%AF-d%C9%99r%E2%80%9D-i-say-%E2%80%9Csol-d%C9%99r%E2%80%9D/) |
| **正交段编辑与主干联动** | 左键拖动正交线段 / `Shift+Drag` 拐点 | 水平段仅垂直移、垂直段仅水平移；与端口相连的引出段保留最小 **Lead-out 长度**（[工程参考值] `12px`），禁止拖入块内；拖动**主干段**时挂载其上的**焊点同步随动**，分支首段自动伸缩；与相邻平行段接近（`< 5px`）时自动吸附并在松手时**合并消除零长度拐点** | [行为推演] [Connect Blocks](https://www.mathworks.com/help/simulink/ug/connect-blocks.html) |
| **已连信号线端点改接** | 选中信号线 → 拖拽末端**蓝色圆形端点手柄** | 将信号线从原端口断开并改接到另一兼容端口；拖到空白处松手则转为未连红色虚线 | [官方实证] [Connect Blocks](https://www.mathworks.com/help/simulink/ug/connect-blocks.html) |
| **信号线与模块名内联交互** | 双击已连信号线 / 拖信号标签 / 双击或慢速二次单击模块名 / 拖模块名 | 双击信号线直接编辑信号名；信号标签可沿线拖移并吸附四侧，`Ctrl/Right+Drag` 可复制标签；拖动模块名可在块顶/底侧切换（`NamePlacement`） | [官方实证] [Signal Basics](https://www.mathworks.com/help/simulink/ug/signal-basics.html) |
| **中段删块与 Signal Line Healing** | 选中在线路中间的模块按 `Delete`/`Backspace` | **不静默自动重连**，保留两端**红色虚线断线（stubs）**并在缺口处弹出可点击的 **Signal Line Healing** 提示，点击后自动重接两段为黑实线；忽略并进行他处操作后提示消失 | [Guy on Simulink R2015b](https://blogs.mathworks.com/simulink/2015/09/15/whats-new-in-r2015b-part-1/)、[Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| **复制与粘贴（Copy / Paste）** | `Ctrl+C` / `Ctrl+X` / `Ctrl+V` | 粘贴优先落在**鼠标指针当前位置**（未移动鼠标连续粘贴则按阶梯偏移如 `(+20, +20)` 错开）；自动生成唯一后缀名（`Gain`→`Gain1`→`Gain2`）并继承自动隐藏态；多块间的内部信号线连同几何一并复制；粘贴后新元素自动设为唯一选区 | [行为推演] [Simulink Editor](https://www.mathworks.com/help/simulink/slref/simulinkeditor.html) |
| **Undo / Redo 事务** | `Ctrl+Z` / `Ctrl+Y` | 官方深度上限 **101 步**；参数修改支持撤销并带数值变化视觉提示；极少数不可撤销参数会清空 Undo 栈 [官方实证]。Qt 端须将单次连续拖拽（含 Preserve Alignment 联动块与自动重路由）打包为**单个原子 `QUndoCommand`** | [Simulink Editor](https://www.mathworks.com/help/simulink/slref/simulinkeditor.html) |

### 4.5 画布内嵌浮层组件与右键菜单（Palette、Hints Panel、Action Bar、Quick Insert 与 Context Menu）

* **左侧悬浮 Editor Palette** [官方实证] ([Simulink Editor](https://www.mathworks.com/help/simulink/slref/simulinkeditor.html), [Bookmark Your Place](https://www.mathworks.com/help/simulink/ug/bookmark-your-place-in-models.html))：固定于画布左侧边缘，提供 **Zoom**（可拖到图元上放大）、**Annotation**、**Image**、**Area**、**Viewmarks / Viewmark This View**；四角辅以 Explorer Bar 开关、Model Browser 开关、左下角 Data 徽章、右下角 Perspectives 入口。
* **右下角 Hints Panel（`?` 键）** [官方实证] ([Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html))：针对 **6 种模式**动态出现——`Keyboard Selection`、`Movement`、`Keyboard Movement`、`Signal tracing`、`Pan and zoom`、`Resize`。按 **`?`** 折叠为按钮或展开，**按模式独立记忆并跨会话持久化**；按 **`Shift+?`** 打开完整快捷键文档。
* **Quick Insert 与插入后主参数框** [官方实证] ([Add Blocks](https://www.mathworks.com/help/simulink/ug/add-blocks-to-models.html), [R2024b Release Notes](https://in.mathworks.com/help/simulink/release-notes-R2024b.html), [R2014b Blog](https://blogs.mathworks.com/simulink/2014/10/08/r2014b-my-favorite-things/))：双击空白 / 连按两次 `Ctrl+.` / 线端圆圈双击唤起；R2024b+ 含 Blocks/Actions 切换与 Details 面板（也可直接选 Create Annotation）；插入后在块下方弹出主参数内联输入框（`Alt+Enter` 可再次唤出），`Enter` 提交、`Esc` 取消保留默认值、点画布外部提交并失焦。
* **悬浮 Action Bar (`...`)** [官方实证]：仅在对象**被选中**时显示 `...` 触发点，悬停展开；单块含 Comment Out / Auto-route / Show-Hide Name / Copy Formatting / Related Blocks；多选组合框含 Create Subsystem (`Ctrl+G`) / Area / Bus / Align / Distribute / Match Size / Auto-route；信号线含 Trace to Source & Destination / Auto-route / Convert to Goto & From / Log Signal。
* **画布右键菜单核心项（Context Menu）** [官方实证 + 工程参考值]：
  * **空白画布**：Paste、Select All、Arrange System Automatically (`Ctrl+Shift+A`)、Zoom / Fit to View、Remove Highlighting (`Ctrl+Shift+H`)。
  * **单模块**：Cut / Copy / Delete、Block Parameters、Rotate & Flip、Format（Foreground/Background/Shadow/Show Name）、Comment Out / Through、Highlight Signal to Source/Destination、Signals & Ports（Add Port / Auto-route）。
  * **多选**：Create Subsystem from Selection (`Ctrl+G`)、Create Area、Set as Reference Object（右键点击的已选块切为蓝色角括号锚点）、Align / Distribute / Match Size、Auto-route Lines。
  * **信号线**：Cut / Copy / Delete、Auto-route Line、Highlight Signal to Source / Destination、Log Selected Signals、Create/Edit Signal Name、Convert to Goto & From、Properties。
  * **Area**：Format（Color/Font）、Fit Area to Contents、Delete Area Only（不删内部块）。

---

## 5. 完整鼠标光标映射表与边缘自动滚屏规范

### 5.1 鼠标光标全集映射表

| 场景 / 命中目标 | 官方文档实证形态 | Qt `QCursor` 实现建议 | 来源 |
| :--- | :--- | :--- | :--- |
| Copy Formatting 模式 | **刷子（Paintbrush）**（`Esc` 或点空白退出） | 自定义 24×24 刷子位图光标 | [官方实证] [Configure Style](https://www.mathworks.com/help/simulink/ug/configure-model-style-elements.html) |
| 未连接信号线端点 / 已选线改接端点 | **圆圈（Circle）**（未连端双击开 Quick Insert） | 自定义空心圆圈光标 | [官方实证] [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| 多输入块左边缘动态加端口 | 光标旁带**方框 `+`** | 自定义箭头+方框加号光标 | [官方实证] [Connect Blocks](https://www.mathworks.com/help/simulink/ug/connect-blocks.html) |
| Annotation 外轮廓 / Subsystem 边缘 / 端口 | **十字（Crosshair）** | `Qt::CrossCursor` | [官方实证] [Annotate Models](https://www.mathworks.com/help/simulink/ug/annotate-models.html)、[R2023b Release Notes](https://www.mathworks.com/help/simulink/release-notes-R2023b.html) |
| Area 边缘拖条 | 边缘显现**灰色拖条（Gray Bar）** | 配合 `Qt::SizeAllCursor` | [官方实证] [Area Annotations](https://www.mathworks.com/help/simulink/ug/visually-organize-models-using-areas.html) |
| 画布平移（`Space` / 中键） | 官方未命名光标图标 | `Qt::OpenHandCursor` / 拖拽时 `Qt::ClosedHandCursor` | [工程参考值] |
| 四角 Resize Handles | 官方未命名光标图标 | 左上/右下 `Qt::SizeFDiagCursor`；右上/左下 `Qt::SizeBDiagCursor` | [工程参考值] |
| 水平 / 垂直信号线段悬停 | 官方未命名光标图标 | 水平段上下移 `Qt::SizeVerCursor`；垂直段左右移 `Qt::SizeHorCursor` | [工程参考值] |

### 5.2 拖拽边缘自动滚屏（Edge Auto-Scroll）

MathWorks 官方文档未公布边缘滚屏触发边距与速度公式 [工程参考值]。建议在 `BlockDragging` / `MarqueeSelecting` / `PortWiring` / `BranchDragging` / `SegmentDragging` / `LineEndpointReattaching` 状态下挂载 `16ms`（60Hz）`QTimer`：
* **触发带（Edge Band）**：指针距视口四边 `d < 32px` 时激活。
* **速度曲线**（单位：`px/frame`，建议 `v_min = 4.0`、`v_max = 24.0`）：

```cpp
double t = (32.0 - d) / 32.0;
double v = v_min + (v_max - v_min) * (t * t);
```

同步更新画布平移偏移与当前拖拽世界坐标。

---

## 6. 完整键鼠交互速查表（R2023b–R2025b）

所有快捷键源自 [Keyboard Shortcuts](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html)、[Navigate Model Hierarchy](https://www.mathworks.com/help/simulink/ug/navigate-model-hierarchies.html) 与 [Configure Model Layout](https://www.mathworks.com/help/simulink/ug/configure-model-layout.html)（macOS 用 `⌘` 换 `Ctrl`，`Option` 换 `Alt`）：

| 领域 | 功能 | 快捷键 / 鼠标手势 |
| :--- | :--- | :--- |
| **选区与剪贴板** | 全选 / 取消全选 / 切换移动与选择模式 | `Ctrl+A` / `Ctrl+Alt+A` / `M` |
| **选区与剪贴板** | 复制 / 剪切 / 粘贴 / 删除 / 撤销 / 重做 | `Ctrl+C` / `Ctrl+X` / `Ctrl+V` / `Delete`(`Backspace`) / `Ctrl+Z` / `Ctrl+Y` |
| **视口缩放与导航** | Fit / Fit 选区 / 100% / 步进缩放 / 视图历史 | 短按 `Space` / `Space+F` / `Alt+1`(`Ctrl+0`/`Space+0`) / `Ctrl+ +/-` / `Ctrl+[` 与 `Ctrl+]` |
| **模块变换与微调** | 顺/逆时针旋转 90° / 水平翻转 / 注释与直通 / 键盘微移 | `Ctrl+R` / `Ctrl+Shift+R` / `Ctrl+I` / `Ctrl+Shift+X` / `Ctrl+Shift+Y` / `Arrow`(`Shift+Arrow`) |
| **模块拖拽与缩放** | 复制 / 先按 `Shift` 断线移 / 拖后按 `Shift` 锁轴 / 缩放等比与中心缩放 | `Ctrl+Drag`(或右键拖) / 先 `Shift`+拖 / 拖后+`Shift` / 拖角+`Shift`(等比) 与 拖角+`Ctrl`(中心) |
| **编辑与布局** | 改名 / 主参数 / 信号名 / 自动整理 / 临时关吸附与联动 | `F2`(双击块名) / `Alt+Enter` / 双击信号线 / `Ctrl+Shift+A` / 拖时按 `Alt` 与 `Space` |
| **布线与追踪** | 自动连线 / 分支 / 绕障与斜线 / 清追踪高亮 | `Ctrl+Click` / `Ctrl+Drag`(或右键拖) / `Shift+Drag` / `Ctrl+Shift+H` |
| **搜索、层级与调试** | Actions / Quick Insert / 建子系统 / 进入（当前/新标签/新窗口）/ 返回父级 / 看 Mask / 步进与 Hints | `Ctrl+.` / 两次 `Ctrl+.`(双击空白) / `Ctrl+G` / 双击(`Ctrl+双击`/`Shift+双击`) / `Esc` / `Ctrl+U` / `F10`/`F11` / `?` 与 `Shift+?` |

---

## 7. Qt 5.12+ 六层渲染管线、Hit-Test 优先级与事件消解

### 7.1 六层渲染管线（严格 WYSIWYG 持久化 `zOrder`）

| 层级 | 坐标系 | 绘制内容 | Hit-Test 优先级与热区 [工程参考值] |
| :--- | :--- | :--- | :--- |
| **Layer 0** | Screen | 画布底色 `#FFFFFF`；`TraceMode` 暗灰遮罩 | 优先级 9（最低）：空白画布 → Marquee / 双击 Quick Insert |
| **Layer 1** | World | **Area** 实心背景与标题（恒位于所有模块与信号线之下，按持久化 `zOrder`） | 优先级 8：边缘 `6px` 灰条优先拖整体；内部空白不阻断模块与框选命中 |
| **Layer 2** | World + Cosmetic 1px | 信号线本体（固定 `1px` Cosmetic 标量/悬空红虚线，点划/粗虚/总线/Simscape域色）、无缺口连续渐变断口交叉、焊点（仅度数 ≥ 3）、`8.0 × 8.8` 实心箭头、信号标签、Logging/Breakpoint/TestPoint 徽章、追踪黄带 | 优先级 4–5：徽章与标签包围盒；拐点 `6px/zoom`；正交线段及悬空红虚线 `7px` |
| **Layer 3** | World + Floor | 模块投影、差异化几何填充/边框（胶囊/三角/圆形/黑条/矩形）、图标与 Content Preview、未连 `>`、端口内侧标签、模块名、Commented/Edit-Time 角标、Sample Time 黑底角标、普通/Markup Annotation（按 `zOrder`） | 优先级 3 & 6–7：端口磁吸热区 `8px/zoom`（高于模块本体）；动态 `+` / Subsystem 加端口边缘带 `6px`；模块本体按逆 `zOrder`（极窄黑条外扩 `±4px`） |
| **Layer 4** | Hybrid | 拖拽实时正交预览线、浅蓝提示线、切分预览、近距离预连接提示、Smart Guides 浅蓝线 | 仅浅蓝预览线与预连接提示接受点击确认 |
| **Layer 5** | Pure Screen | 实心蓝框、蓝色四角括号、多选组合外框、键盘虚线框、四角 Resize Handles、已选线末端改接蓝圆点、Marquee、Action Bar `...`、Signal Line Healing 提示、Port Value Labels、Trace 底部导航条、左侧 Palette、右下 Hints Panel、Minimap | 优先级 1–2（最高）：浮层按钮/Action Bar/Healing 按钮精确命中；**四角手柄 `6px`** 与线端改接手柄 `6px` |

### 7.2 Qt 四大事件冲突消解模板

* **右键单击菜单 vs 右键拖拽（分支/复制）**：禁默认菜单，在 `mousePressEvent(Right)` 记录 `pressPos`；`mouseMoveEvent` 超 `QApplication::startDragDistance()` 时进入 `BranchDragging` / `DuplicateDragging`；仅在 `mouseReleaseEvent` 且未进入拖拽态时弹右键菜单（同时可提供将目标设为 Reference Object 的菜单项）。
* **`Space` 短按 Fit vs 长按 Minimap vs `Space+Drag` 平移**：`keyPressEvent` 首行必须 `if (e->isAutoRepeat()) return;`；`250ms` 定时器弹 Minimap；发生左键拖拽或 `F/0/+/-/Arrow` 时置 `consumed = true`；仅 `!consumed` 在 `keyReleaseEvent` 触发 Fit。
* **`Shift` 先按断线 vs 拖后按轴向锁**：`mousePressEvent(Left)` 快照 `shiftAtPress`；首次超 `startDragDistance()` 时仅 `shiftAtPress == true` 执行断线；若为 `false`，后续 `mouseMoveEvent` 实时读取 `e->modifiers() & Qt::ShiftModifier` 控制轴向锁定。
* **内联编辑态全局事件隔离（Inline Editing Guard）**：只要画布处于模块名编辑、信号名编辑、主参数框、Quick Insert 或 Annotation 文本编辑态，所有键盘事件（`Space`、`Delete`、`Backspace`、`M`、`?`、`Arrow`、`Ctrl+A/C/V/Z/Y`）必须由当前激活的文本输入控件独占消费，严禁透传至画布状态机；单行框 `Enter` 提交、`Esc` 取消还原，多行 Annotation 框 `Enter` 换行、`Ctrl+Enter` 提交。

---

## 8. 真机实测校准清单（Calibration Checklist）

以下 12 项参数未在 MathWorks 公开文本中给出精确数值，开发初期使用文中 `[工程参考值]` 跑通，后续对照本地 Simulink R2023b–R2025b 截屏/录屏完成 1:1 最终校准：

1. 选中实心蓝框、多选组合外框与蓝色四角括号的精确 Hex 色值、屏宽（px）与外扩边距。
2. 框选矩形（Marquee）边框色、填充透明度及普通模块/信号线/Area 的精确相交与包围判定规则。
3. 25% / 50% / 100% / 200% / 400% 五档缩放下模块边框、标量信号线（固定 `1px` Cosmetic）与宽线的实测像素宽。
4. 文本、图标与 Subsystem Content Preview 触发 LOD 隐藏/退化的精确缩放与尺寸阈值。
5. 端口磁吸热区半径（px）、最小 Lead-out 引出段长度（px）、未连线端圆圈光标尺寸及近距离预连接容差。
6. Smart Guides 浅蓝参考线色值、实/虚线样式、隐式网格步长及吸附释放滞后（Hysteresis px）。
7. Action Bar `...` 定位偏移、悬停展开延迟（ms）与移出宽限期（ms）。
8. `Space` 长按唤出 Minimap 延迟（ms）、Fit 是否带平滑缓动动画及滚轮缩放单步倍率。
9. Commented Out / Through 遮罩透明度与 `/* */` 角标尺寸。
10. 无底色真缺口的连续渐变断口（`grad_pin`：`fade_len` 与 `kMinFadeAlpha`）渐变范围，以及（若程序配置启用时）`hop` 拱桥半径（px）。
11. Virtual Bus / Nonvirtual Bus / Array of Buses 的三线/双线精确像素结构与 Simscape 各域 RGB 色表。
12. `Ctrl+V` 连续粘贴偏移步长与拖拽边缘自动滚屏触发边距/速度曲线。