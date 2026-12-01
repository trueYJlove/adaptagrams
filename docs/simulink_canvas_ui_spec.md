# Simulink 画布交互调研与 Qt 实现边界（R2023b–R2025b）

> **调研基线**：Simulink R2023b–R2025b 的公开帮助、版本说明及 MathWorks 官方博客。此文件是面向 Qt 画布实现的调研记录，不是对 Simulink 内部实现的反向工程承诺。
>
> **仓库文档边界**：仓库实际实现、公开 API、配置字段、线程模型和性能基线仍以 [ARCHITECTURE.md](ARCHITECTURE.md) 为唯一权威；本文只记录 Simulink 对标事实、待核实项和候选实现建议。
>
> **重要限制**：MathWorks 公开资料没有给出完整 UI 设计 token、像素命中热区、悬停延迟、动画曲线或全部状态转移。公开帮助中心会滚动到较新版本；涉及版本差异时以相应 Release Notes 为准。没有官方依据的颜色、尺寸、阈值和 Qt 绘制方式只列为项目实现候选值，不能称为“Simulink 1:1 规格”。

## 1. 证据标记与使用规则

| 标记 | 含义 | 实现时如何使用 |
| :--- | :--- | :--- |
| **[官方行为]** | MathWorks 帮助、版本说明或官方博客明确描述的用户可见行为 | 可作行为兼容目标；仍须注意版本范围和设置项 |
| **[官方示例]** | 官方图示或示例显示的外观/行为，但未给出精确数值 | 可用于定性对照，不从图片反推精确 RGB 或像素 |
| **[用户真机实测]** | 用户在实际 Simulink 编辑器中打开并观察到的效果 | 保留为实测视觉目标；补记具体 release、主题、缩放和背景后再判断能否推广到整个版本范围 |
| **[Qt 建议]** | 为本项目实现而提出的架构、绘制或交互方案 | 由项目需求决定，不代表 Simulink 内部方案 |
| **[本机校准]** | 公开资料没有回答或不同版本/偏好可能不同 | 用目标版本实际录屏、截屏和交互验证后再定 |

“官方文档没有提到”不等于“产品一定没有该行为”。它表示现有公开证据不足以把该行为列作跨版本契约。

## 2. 对原报告的关键勘误

| 原说法 | 调研后的修正 | 依据 |
| :--- | :--- | :--- |
| 长按 Space 250 ms 才弹出 Miniature Map；短按 Space 才 Fit | 官方快捷键将 Space 列为 Fit diagram to window，Space+拖拽用于平移；Space 也用于显示 Pan and Zoom hints，部分视图下可通过按 Space 显示 Miniature Map。官方没有公布 250 ms 长按阈值，也没有把这些行为规定为本文所写的定时状态机。实现时不要把该阈值标成官方值。 | [Keyboard Shortcuts and Mouse Actions](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html) |
| Preserve Alignment 从 R2024a 起就有完整的绿色拖动联动语义 | R2024a 引入保持短直连线形状的行为；R2025a 扩展为拖动/缩放过程中，线一旦被拉直后继续保持直线，并明确说明键盘移动不触发、分支线和 Simscape 连接不受影响。版本说明应拆开写。 | [R2024a Release Notes](https://www.mathworks.com/help/simulink/release-notes-R2024a.html)、[R2025a Release Notes](https://www.mathworks.com/help/simulink/release-notes-R2025a.html) |
| Gain 是三角形，Inport/Outport 是胶囊形 | 这不是通用 Simulink 块形状契约。标准 Gain 图标是矩形块，内部显示参数值或占位符；Inport 的默认图标显示端口号。Sum 的 Icon shape 可配置，Sum 默认圆形，而 Add、Subtract 等默认矩形。Mux 的默认显示选项是 bar；不能把 Mux、Demux 和各种 Bus 块统一说成 4–6 px 黑条。 | [Configure Model Layout](https://www.mathworks.com/help/simulink/ug/configure-model-layout.html)、[Inport](https://www.mathworks.com/help/simulink/slref/inport.html)、[Sum](https://www.mathworks.com/help/simulink/slref/sum.html)、[Mux](https://www.mathworks.com/help/simulink/slref/mux.html) |
| 自动生成块名在悬停时显示、选中时临时显示；若干语义块永远显示 | 官方规则是：默认自动名通常在未选中时隐藏、选中时显示；改名后默认总是显示。Name On / Name Off / Auto Name 和模型级 Hide Automatic Block Names 可改变结果。Display 名称于 Tooltip 是单独设置，不能把 hover 当作自动名通用规则。 | [Configure Model Element Names and Labels](https://www.mathworks.com/help/simulink/ug/configure-model-element-names-and-labels.html) |
| 默认 Tunnel 是无底色连续渐变断口；不应使用白色矩形硬裁 | **保留为 [用户真机实测]**：用户在 Simulink 编辑器中观察到交叉处没有不透明背景色块，线条以连续渐隐的视觉效果通过。MathWorks 设置文档将 Tunnel 描述为交点前后出现 slight gap，并另列 Line Hop 与 None；该文字没有规定像素合成细节，不能据此否定用户观察。grad_pin 是程序参数值。记录目标 release、主题、缩放和背景后，用实机截图校准此视觉目标；不要将其误改成白色矩形补洞。 | [Simulink Settings](https://www.mathworks.com/help/simulink/slref/simulinksettings.html) + 用户实测 |
| 1 px Cosmetic 线、固定 RGB、5×5 px 模块下限、端口均匀分布公式、12 px 引线等均属官方证实 | 这些精确数值和 Qt 画法没有在引用的 MathWorks 文档中找到依据，应降级为项目候选值或删除。块的端口位置可由块类型、参数、旋转策略和用户拖动决定；不存在可据此推广到所有块的均匀分布公式。 | [Configure Model Layout](https://www.mathworks.com/help/simulink/ug/configure-model-layout.html) |
| Quick Insert 插入块后总会弹出块下方主参数输入框 | 官方快捷键说明的是使用 Alt+Enter 为选中块设置主参数；Quick Insert 的官方说明是打开、搜索、选择和插入。不要把插入后自动显示参数框列为通用行为。R2024b 增加 Details pane 和 Blocks/Actions 切换。 | [Keyboard Shortcuts and Mouse Actions](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html)、[R2024b Release Notes](https://www.mathworks.com/help/simulink/release-notes-R2024b.html) |
| 一份固定右键菜单、完整 Action Bar 清单适用于 R2023b–R2025b | 这些入口会随选择对象、上下文、版本和加载的产品变化。R2026a 还更改了上下文菜单设计，已超出本规格版本范围。应记录目标版本截图，不要维护不带版本标记的“完整固定菜单”。 | [Simulink Release Notes](https://www.mathworks.com/help/simulink/release-notes.html) |

## 3. R2023b–R2025b 版本差异

| 版本 | 与画布交互有关的公开变化 | 对本项目规格的影响 |
| :--- | :--- | :--- |
| **R2023b** | 作为本文范围的起始版本。键鼠行为以对应版本帮助和实际安装版为准。 | 记录本机版本、主题、操作系统和编辑器偏好，避免将后续 UI 变化回填为 R2023b 行为。 |
| **R2024a** | 移动或缩放带三个及以上端口的块时，附近连接的一/二端口块可移动，以保持原先的短直信号线形状；受影响对象有绿色高亮。分支线和 Simscape 连接不受该功能影响；Space 可临时关闭。 | 把它写成有前提的块与线联动规则，不要推广到所有拖动、所有线路或所有版本。 |
| **R2024b** | Quick Insert 增加 Details pane；可切换搜索 Blocks 与 Actions。 | Details pane 是此版本及以后行为；旧版本不应按此验收。 |
| **R2025a** | 扩展 Preserve Alignment：移动/缩放时若某条线被拉直，后续拖动中保持直线；键盘移动不使用此功能；分支线和 Simscape 连接仍不受影响。 | 如果目标是 R2025a/b，应区分“拖动期间保持直线”与“R2024a 保持已有短直线”的情形。 |
| **R2025b** | Release Notes 将 Simulink 更新概括为质量和稳定性改进，没有列出新的通用画布手势。 | 不因年份升级而臆造新增手势。右键菜单变化发生在 R2026a，超出本规格范围。 |

参考：[R2024a](https://www.mathworks.com/help/simulink/release-notes-R2024a.html)、[R2024b](https://www.mathworks.com/help/simulink/release-notes-R2024b.html)、[R2025a](https://www.mathworks.com/help/simulink/release-notes-R2025a.html)、[R2025b](https://www.mathworks.com/help/simulink/release-notes.html)。

## 4. 已有公开依据的核心画布行为

### 4.1 视口导航、缩放和平移

| 操作 | 官方说明 |
| :--- | :--- |
| Fit 全图 / Fit 选区 | Space / Space+F |
| 放大 / 缩小 | Ctrl++ 或 Space++ / Ctrl+- 或 Space+- |
| 100% 缩放 | Ctrl+0、Alt+1 或 Space+0 |
| 鼠标滚轮缩放 | 默认设置下裸 Wheel 缩放；关闭 Scroll wheel controls zooming 后 Ctrl+Wheel 缩放 |
| 鼠标滚轮平移 | 默认设置下 Ctrl+Wheel 垂直平移、Shift+Wheel 水平平移；关闭滚轮缩放后，裸 Wheel 用于垂直平移 |
| 鼠标平移 | 中键拖动，或 Space+左键拖动 |
| 键盘平移 | Space+方向键；Shift+Space+方向键按页平移 |
| Miniature Map | 可点击目标区域，或拖动高亮视口框平移。官方快捷键页说，当只显示模型局部时按 Space 直到 Miniature Map 出现；未公开长按时长。 |

滚轮设置默认值为 on，参数为 EditorScrollWheelZooms。公开文档没有承诺缩放锚点必须是鼠标位置，也没有给出缩放倍率、平滑曲线或触控板到 Qt 原生事件的映射；这些属于[本机校准]或[Qt 建议]。

来源：[Simulink Settings](https://www.mathworks.com/help/simulink/slref/simulinksettings.html)、[Keyboard Shortcuts and Mouse Actions](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html)。

### 4.2 选择、移动、复制和调整块尺寸

- **[官方行为] 选择模式**：默认是 Movement mode；按 M 在 Movement 与 Selection mode 间切换。选中元素有蓝色实线轮廓，最近选中的元素另有蓝色角括号；键盘选择时当前焦点有蓝色虚线框。
- **[官方行为] 框选**：从画布空白位置拖动选择框。Shift 可追加选择。对空选区，官方支持从选框生成 Subsystem 或 Area；未规定所有元素通用的相交/完全包含判定规则。
- **[官方行为] 移动**：拖动元素移动；拖动选区框或选中对象可整体移动多选内容。拖动过程中再按 Shift 可限制为水平或垂直方向。
- **[官方行为] 断开连接后移动**：先按 Shift 再拖动块会断开相关连接后移动。此操作与“拖动后按 Shift 锁轴”取决于 Shift 的按下时机。
- **[官方行为] 复制拖动**：Ctrl+拖动或使用鼠标右键拖动可复制所选模型元素。复制粘贴后的精确落点、连续粘贴偏移量不在公开快捷键表中。
- **[官方行为] 缩放块**：指针停在块上时，四角出现 Resize handles。Shift+拖手柄保持宽高比；Ctrl+拖手柄以块中心为基准缩放。文档没有给所有块适用的最小尺寸像素。
- **[官方行为] 多选尺寸/布局**：提供 Match Size、Match Width、Match Height 和 Auto Arrange。不要将这些功能等同于某个固定的多选外框颜色/命中算法。

来源：[Keyboard Shortcuts and Mouse Actions](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html)、[Configure Model Layout](https://www.mathworks.com/help/simulink/ug/configure-model-layout.html)。

### 4.3 连线、分支与线路编辑

- **[官方行为] 建立连接**：输出端口拖到输入端口；或点击端口后使用兼容目标旁的蓝色 chevron 提示。连接预览可以通过点击确认；Shift 可连续建立多个连接。
- **[官方行为] 分支**：Ctrl+拖动已有信号线到目标输入端口；也可将未连接输入端口拖到已有线，或选中线后点击目标端口旁的蓝色 chevron。右键拖动信号线也列为分支操作。
- **[官方行为] 多输入块**：可从源块把线拖到支持多输入的块左侧，预览中会显示新端口号并可自动添加端口；也可以悬停块边缘出现加号后拖出新线。
- **[官方行为] 在线路上插入块**：将块拖到现有信号线上，使块端口对齐信号线后释放，可以把线路接入该块。
- **[官方行为] 线路几何**：可拖动信号线段调整线路；Shift+拖动连接线段的 vertex 可将该段改为斜线。官方没有规定一般性的焊点半径、最小 Lead-out、共线合并阈值或“度数 ≥ 3 才画焊点”的实现规则。
- **[官方行为] 中间块删除后的自愈**：MathWorks R2015b 官方博客描述，删除线路中的块后，会出现可点击提示，将进入和离开块的未连接线自动连接。提示的精确位置、停留时间和不同版本视觉表现需要本机校准。
- **[官方示例] 未连接线**：MathWorks 建模指南的示例将未连接信号线绘为红色虚线；键鼠文档说明悬空线末端指针变为圆圈，双击末端可通过 Quick Insert 添加并连接块。公开资料没有规定本文所列的固定红色 Hex、恒定 Cosmetic 宽度或所有悬空端的 “>” 形状。

来源：[Connect Blocks](https://www.mathworks.com/help/simulink/ug/connect-blocks.html)、[Keyboard Shortcuts and Mouse Actions](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html)、[R2015b Signal Line Healing](https://blogs.mathworks.com/simulink/2015/09/15/whats-new-in-r2015b-part-1/)、[Modeling Guidelines example](https://www.mathworks.com/help/pdf_doc/simulink/simulink_mab_guidelines.pdf#page=123)。

### 4.4 层级导航、命名、Quick Insert 与快捷键提示

- **[官方行为] 层级导航**：双击进入子系统/引用模型/Stateflow chart；Ctrl+双击在新标签页打开；Shift+双击在新窗口打开。Enter 进入选中的层级对象，Esc 返回父级；Ctrl+[ / Ctrl+] 切换层级历史；Ctrl+U 查看块 Mask 下层。
- **[官方行为] 命名**：F2 或单击/双击标签可重命名；双击信号线编辑其名称；Ctrl+拖动信号标签可复制标签。块名可拖到任意一侧，或用 Format > Flip Name 改变名称位置。
- **[官方行为] Quick Insert**：双击画布打开块搜索；Ctrl+. 两次可打开并搜索块，Ctrl+. 可搜索 Actions。R2024b 起菜单含 Details pane，并提供 Blocks/Actions 切换。悬空线端点光标变圆圈时双击，也可打开 Quick Insert 并连接新块。
- **[官方行为] 主参数编辑**：选中块后按 Alt+Enter 设置主参数；不应假定插入任何块后都自动出现参数输入框。
- **[官方行为] Hints Panel**：六类上下文提示包括 Keyboard Selection、Movement、Keyboard Movement、Signal tracing、Pan and zoom、Resize。? 折叠/展开当前模式提示；各模式的显示状态分别保存并跨会话保持。Shift+? 打开快捷键帮助页。

来源：[Navigate Model Hierarchy](https://www.mathworks.com/help/simulink/ug/navigate-model-hierarchies.html)、[Keyboard Shortcuts and Mouse Actions](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html)、[Configure Model Element Names and Labels](https://www.mathworks.com/help/simulink/ug/configure-model-element-names-and-labels.html)、[R2024b Release Notes](https://www.mathworks.com/help/simulink/release-notes-R2024b.html)。

## 5. 外观与信号显示：可确认事实和边界

### 5.1 块图标、名称与主题

- Simulink 块图标由块类型、参数、Mask/自定义图标和尺寸共同决定；不要按块名称推断统一几何外框。
- 标准 Gain 块显示参数值；空间不足时可显示 -K- 等占位符。Sum 的 IconShape 支持 round/rectangular，默认值依块类型而异；Mux 的 Display option 默认是 bar。
- Inport/Outport 端口号、Subsystem 外部端口标签和旋转/翻转后的端口编号应按真实端口属性呈现。旋转时端口重排与否取决于 block port rotation type；端口也可在部分块上拖至其他边。
- 默认自动块名通常选中时显示、未选中时隐藏；改名后默认常显。Name On、Name Off、Auto Name 和模型级偏好可以覆盖默认状态。
- 默认块有投影；可调整投影深度。可以为块、线、Area 和 annotation 配置颜色与字体。背景、前景、阴影的具体默认 RGB 和像素宽度未公开为稳定 token。
- EditorModernTheme（R2012b 视觉主题）默认为 on；Use classic diagram theme 开启后使用旧主题，并且不显示 Content Preview。

来源：[Configure Model Layout](https://www.mathworks.com/help/simulink/ug/configure-model-layout.html)、[Simulink Settings](https://www.mathworks.com/help/simulink/slref/simulinksettings.html)、[Configure Model Style Elements](https://www.mathworks.com/help/simulink/ug/configure-model-style-elements.html)、[Configure Names](https://www.mathworks.com/help/simulink/ug/configure-model-element-names-and-labels.html)。

### 5.2 信号线型、交叉、Sample Time 与 Simscape

- **编辑阶段与更新后的线型**：构建模型时信号均以细实线显示；Update Diagram 或开始仿真后，才按信号类型使用不同线型。Wide nonscalar lines 可改变非标量线显示；它不是全体信号的像素宽度设置。
- **交叉线**：默认 Line crossing style 为 Tunnel；官方文字将其描述为线路交点前后有轻微 gap，另有 Line Hop 和 None。用户打开 Simulink 后实测到的 Tunnel 外观是无不透明背景补丁、以连续渐隐过渡呈现；本文保留此为目标环境的实测视觉结果。公开文字没有规定渐隐的 alpha 曲线或像素范围。Qt 可用渐隐绘制逼近该观感，但具体绘制算法和参数属于项目实现，并需与目标版本截图校准。
- **Sample Time overlay**：可在 Debug > Information Overlays 中显示颜色、文字和 Timing Legend。R2024b 起可用 simulink.sampletimecolors.Palette 自定义调色板；默认/用户调色板可能不同，颜色不应硬编码成跨模型契约。
- **Simscape domain style**：物理域可显示各自的线型和颜色，块图标也可能采用域样式；可通过 Simscape Legend 查看当前域颜色，并通过 Information Overlays 开关。支持自定义域，不能将电/机/热的某组 RGB 归纳为所有模型固定色表。
- 官方 Signal Basics 以图示给出 scalar、nonscalar、control、virtual bus、nonvirtual bus、array of buses、variable-size 等显示差异，但没有规定 Qt QPen 线宽或 Qt dash pattern。

来源：[Signal Basics](https://www.mathworks.com/help/simulink/ug/signal-basics.html)、[Simulink Settings](https://www.mathworks.com/help/simulink/slref/simulinksettings.html)、[View Sample Time Information](https://www.mathworks.com/help/simulink/ug/how-to-view-sample-time-information.html)、[Domain-Specific Line Styles](https://www.mathworks.com/help/simscape/ug/domain-specific-line-styles.html)。

### 5.3 Area、视图书签和数据叠加

- **Area**：拥有实色背景和可编辑标签；区域内元素会随 Area 移动。悬停边缘出现灰条后可拖动 Area；按 Alt 拖动可移动 Area 而不移动内容；Ctrl 拖动会复制 Area 和其内容。公开文档未定义 Area 与所有图层之间的统一 z-order 数值。
- **Viewmarks**：在 Editor Palette 中管理；Personal 标签保存本机 viewmarks，Model 标签保存到 SLX 文件。Viewmark 记录层级位置与视图，可用于跳到模型局部。
- **Port Value Labels**：仿真期间默认可通过单击信号线添加/移除；更新频率约为每秒一次。总线标签默认显示叶元素名称和值，可配置显示项；文案可能包括 no data yet、action、fcn-call、ground 等。
- **Content Preview**：对新层级元素默认开启，可用于 Subsystem、Model、Variant Subsystem、Stateflow chart 等。小于库默认尺寸、classic theme、特定 Opaque Mask 等情况下可能不显示。
- Logging、Test Point、Breakpoint、Edit-Time diagnostic 等显示由模型状态、Debug overlay、授权产品和版本决定。没有目标版本截图前，不把角标颜色、状态图标、菜单位置和组合徽章写成固定契约。

来源：[Area Annotations](https://www.mathworks.com/help/simulink/ug/visually-organize-models-using-areas.html)、[Bookmark Your Place](https://www.mathworks.com/help/simulink/ug/bookmark-your-place-in-models.html)、[Port Value Labels](https://www.mathworks.com/help/simulink/ug/displaying-block-outputs.html)、[Content Preview](https://www.mathworks.com/help/simulink/ug/preview-content-of-hierarchical-items.html)。

## 6. Qt 画布的实现建议（项目决策，不是 Simulink 内部规格）

1. **坐标变换分层**：模型、线路和块图标使用世界坐标；工具栏、选中手柄、命中热区和 Hints 等界面覆盖物可用屏幕坐标。用 worldToScreen/screenToWorld 作为统一入口，避免散落在绘制和命中代码中的变换。
2. **按用途决定线宽**：对模型内容采用世界空间线宽或经视觉对照的屏幕最小值；Cosmetic pen 可作为 Qt 方案，但“固定 1 px”不是已证实的 Simulink 行为。DPI、缩放和抗锯齿需针对本项目测试。
3. **显式区分状态与修饰键时机**：Shift+按下后拖块用于断线移动；拖动中再按 Shift 用于限制方向；Shift+拖动线 vertex 用于形成斜段。Ctrl+拖动块是复制，Ctrl+拖动信号线是分支，应先依据命中目标确定操作。
4. **剪贴板与 Undo**：Simulink 的 Undo/Redo 可回退最多 101 项，少数参数变更会清空其历史。Qt 可将一次拖动或拓扑编辑封装成单条命令，但具体合并粒度属于产品设计；不要由 Simulink 的 101 步上限推导 QUndoStack 必须设成 101。
5. **视图输入**：按官方快捷键实现 Space/F/0/+/− 与滚轮设置互斥。Space 还承担平移与提示面板/小地图交互；需用实际版本验证 key press、key release、自动重复和组合键时序，不凭 250 ms 假设还原。
6. **绘制分层**：建议把背景、Area/注释、线路、块、连线预览、选择与提示等拆成便于局部失效更新的绘制 pass。pass 数量、Z-order、交叉线渐变、半像素对齐和 Hit-Test 优先级都是本项目的实现选择。
7. **交互配置集中管理**：将候选颜色、手柄尺寸、命中容差、最小导线长度、自动滚屏边距/速度和 LOD 阈值放在项目主题/交互配置中；每个值保留来源注释（官方、实测或项目假设）。

## 7. 目标版本的本机校准清单

在可用的 Simulink R2023b、R2024a/b、R2025a/b 环境中分别录屏或截屏，记录 MATLAB release、操作系统、DPI、EditorModernTheme、滚轮缩放设置和模型设置。

1. Space、Space+拖动、Space+F、连续按 Space 与 Miniature Map/Hints 的事件时序。
2. 滚轮设置 on/off 时，裸 Wheel、Ctrl+Wheel、Shift+Wheel 和倾斜滚轮的效果；缩放锚点、步进倍率与触控板行为。
3. 自动名显示、手动名显示、名称拖动、Action Bar 出现条件和工具提示。
4. Resize handles 的实际尺寸，以及 Shift/Ctrl 修饰键效果；不同块、Mask 和自定义图标的最小尺寸行为。
5. 多选框对线、块、Area 和 annotation 的选中判定；空选区的 Subsystem/Area 操作提示。
6. 不同信号类型、Wide nonscalar lines、Tunnel/Line Hop/None 在各缩放倍率与 DPI 下的线型和实际像素宽。
7. 未连接线颜色、末端指针、点选/框选/删除行为；删除中间块时 Healing 提示的位置和时机。
8. Preserve Alignment 在 R2024a、R2025a/b 对块拖动、缩放、端口调整、键盘移动、分支线和 Simscape 线的差异。
9. 端口自动预览、端口号、旋转/翻转后的端口排列以及用户拖动端口后编号的变化。
10. Quick Insert 的双击、Ctrl+.、Blocks/Actions、Details pane 和块主参数编辑入口。
11. 主题阴影、选中蓝框、角括号、焦点虚线、Marquee、Smart Guides 等颜色与 DIP/物理像素关系。
12. Edge auto-scroll、Action Bar 延时、提示浮层关闭范围、连续粘贴偏移等公开帮助未规定的阈值。

## 8. 一手资料索引

- [Keyboard Shortcuts and Mouse Actions for Simulink Modeling](https://www.mathworks.com/help/simulink/ug/summary-of-mouse-and-keyboard-actions.html)
- [Navigate Model Hierarchy](https://www.mathworks.com/help/simulink/ug/navigate-model-hierarchies.html)
- [Connect Blocks](https://www.mathworks.com/help/simulink/ug/connect-blocks.html)
- [Configure Model Layout](https://www.mathworks.com/help/simulink/ug/configure-model-layout.html)
- [Simulink Settings](https://www.mathworks.com/help/simulink/slref/simulinksettings.html)
- [Configure Model Element Names and Labels](https://www.mathworks.com/help/simulink/ug/configure-model-element-names-and-labels.html)
- [Configure Model Style Elements](https://www.mathworks.com/help/simulink/ug/configure-model-style-elements.html)
- [Signal Basics](https://www.mathworks.com/help/simulink/ug/signal-basics.html)
- [Group Blocks into Subsystems](https://www.mathworks.com/help/simulink/ug/creating-subsystems.html)
- [Visually Organize Models Using Area Annotations](https://www.mathworks.com/help/simulink/ug/visually-organize-models-using-areas.html)
- [Bookmark Your Place in Models](https://www.mathworks.com/help/simulink/ug/bookmark-your-place-in-models.html)
- [View Sample Time Information](https://www.mathworks.com/help/simulink/ug/how-to-view-sample-time-information.html)
- [Domain-Specific Line Styles](https://www.mathworks.com/help/simscape/ug/domain-specific-line-styles.html)
- [View Signal Values Using Port Value Labels](https://www.mathworks.com/help/simulink/ug/displaying-block-outputs.html)
- [Preview Content of Model Components](https://www.mathworks.com/help/simulink/ug/preview-content-of-hierarchical-items.html)
- [Simulink Editor](https://www.mathworks.com/help/simulink/slref/simulinkeditor.html)
- [R2024a Release Notes](https://www.mathworks.com/help/simulink/release-notes-R2024a.html)
- [R2024b Release Notes](https://www.mathworks.com/help/simulink/release-notes-R2024b.html)
- [R2025a Release Notes](https://www.mathworks.com/help/simulink/release-notes-R2025a.html)
- [R2025b Release Notes](https://www.mathworks.com/help/simulink/release-notes.html)
- [R2015b official blog: Signal Line Healing](https://blogs.mathworks.com/simulink/2015/09/15/whats-new-in-r2015b-part-1/)
