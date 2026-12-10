# 第 13 章：无 QWidget 交互工具状态机层（`modules/canvas_interaction/`）

## 本章你将弄懂什么

在画布架构分层中，`modules/canvas_interaction/` 处于 **无 `QWidget` 的纯交互逻辑层**（`CMakeLists.txt` 仅链接 `canvas_core`、`canvas_render` 与 `Qt5::Gui`，严禁引入 `<QWidget>` / `<QtWidgets>`，由 `scripts/check_repo_redlines.py` 与 L2 同级强锁）。

读完本章，你将彻底理解：
1. **无窗口宿抽象**：`IInteractionHost` 如何把点击命中、吸附查询、预览/提交、撤销/重做抽象成纯虚契约，让所有交互工具既能运行在真实的 `CanvasWidget` 上，也能被无头测试宿主 `CanvasTestDriver` 毫秒级驱动。
2. **工具状态机调度**：`InteractionController` 与 `IInteractionTool` 如何管理 12 个内建工具的进入（`OnEnter`）、退出（`OnExit`）、取消回滚（`OnCancel`）与跨阈值鼠标跟随转发。
3. **无冲突快捷键与内联编辑守卫**：`ShortcutRegistry` 如何解析 19 组默认快捷键，并在内联改参期间通过 `block_during_inline_edit` 精准隔离画布单键热键（仅放行 `Esc`）。
4. **12 个内建工具的职责划分**：`selection_nav_tools.cc`（选择与导航 5 工具）与 `editing_tools.cc`（编辑与绘图 7 工具）如何各自闭环，消除传统 `QWidget` 中几千行 `if/else` 鼠标状态面条代码。

---

## 一、直觉先行：为什么交互层不能直接写死在 `QMouseEvent` 里？

传统 Qt 图形编辑器往往把所有鼠标/键盘逻辑全堆在 `mousePressEvent(QMouseEvent*)` 的巨型 `switch (drag_mode_)` 中。这种写法在功能超过 5 种交互手势后会迅速失控：
- **Qt 事件类型耦合**：`QMouseEvent` 绑定 `QWidget` 窗口系统，导致在无头 CI 中构造逼真的“按下 → 移动 10 像素跨阈值 → 按住 Shift → 释放”时序极其痛苦；
- **状态泄漏**：从“框选”切到“拖拽”或按 `Esc` 中断时，某个临时标志位漏清就会引发“幽灵拖拽”；
- **快捷键打架**：用户正在输入框里改 Gain 值为 `"M"` 或按 `Space` 打空格，结果触发了画布的“切换 Selection Mode”或“Fit to View”。

`modules/canvas_interaction/` 用**事件值类型 + 宿主接口 + 工具状态机 + 快捷键守卫**四板斧彻底根治这些问题：

```mermaid
stateDiagram-v2
  [*] --> idle_select: "RegisterDefaultInteractionTools()"
  idle_select --> move_blocks: "点中块并拖过阈值"
  idle_select --> marquee: "点中空白并拖过阈值"
  idle_select --> wiring: "点中端口引脚"
  idle_select --> wire_edit: "点中已有信号线段"
  idle_select --> resize_block: "点中四角 Resize 手柄"
  idle_select --> area_edit: "点中 Area 拖拽区"
  idle_select --> pan_space: "按下 Space (非自动重复)"
  idle_select --> zoom_box: "切换至拉框缩放工具"
  move_blocks --> idle_select: "kFinishTool / kCancelTool"
  marquee --> idle_select: "kFinishTool / kCancelTool"
  wiring --> idle_select: "kFinishTool / kCancelTool"
  wire_edit --> idle_select: "kFinishTool / kCancelTool"
  resize_block --> idle_select: "kFinishTool / kCancelTool"
  area_edit --> idle_select: "kFinishTool / kCancelTool"
  pan_space --> idle_select: "松开 Space 或 Esc"
  zoom_box --> idle_select: "释放选框或 Esc"
```

---

## 二、实战推演：一次“按住 Space 长按呼出小地图 → 拖动画布 → 松开复位”的完整事件流

追踪用户按住 `Space` 键并拖动画布的过程，能把整个 `modules/canvas_interaction/` 的协作机制看得一清二楚：
1. **事件标准化**：上层把原生按键包装成轻量值类型 `KeyEvent{Qt::Key_Space, kModNone, is_auto_repeat, now_ms}`，送入 `InteractionController::DispatchKeyPress()`。
2. **快捷键解析与内联守卫**：`ShortcutRegistry::Resolve()` 查到 `"space_nav"`；如果此时 `ctx_.inline_editing_active == true`，因为 `"space_nav"` 的 `block_during_inline_edit == true`，直接返回空串并交还输入框处理——**彻底避免打字时误触 Fit**。
3. **工具激活与自动重复屏蔽**：非内联态下，`InteractionController` 检查 `!e.is_auto_repeat` 后调用 `ActivateTool("pan_space")`，先触发 `idle_select` 的 `OnExit()`，再触发 `PanSpaceTool::OnEnter()` 并转发该 `KeyEvent`。
4. **时钟推进与小地图延时**：外部计时器定期调用 `InteractionController::AdvanceTime(now_ms)`，转发给 `PanSpaceTool::AdvanceTime()`；超过 `minimap_delay_ms`（默认 250 ms）且无其他组合键时，置 `ctx_.minimap_visible = true`。
5. **拖动平移与收口**：若期间按下左键拖动，`PanSpaceTool::OnMouseMove()` 调用 `ctx_.host.Camera().PanByScreenDelta()`；松开 `Space` 时 `OnKeyRelease()` 返回 `ToolResult::kFinishTool`，`InteractionController::ApplyToolResult()` 自动切回 `idle_tool_name_`（`"idle_select"`）并清理临时状态。

---

## 三、全量文件漫游（9 个文件逐一拆解）

### 子域 A：轻量事件、宿主契约与工具调度中心（5 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_interaction/include/canvas/interaction/input_events.h` | 定义与 `QWidget` 完全解耦的纯值类型输入事件：枚举 `MouseButton`（`kNone`/`kLeft`/`kRight`/`kMiddle`）、位掩码 `KeyMod`（`kModNone`/`kModShift`/`kModControl`/`kModAlt`）、光标语义 `CursorShape`（8 种光标），以及结构体 `PointerEvent`、`WheelEvent`、`KeyEvent`（含 `is_auto_repeat` 与 `timestamp_ms`）。 |
| `modules/canvas_interaction/include/canvas/interaction/interaction_tool.h` | 定义工具返回状态 `ToolResult`（`kIgnored`/`kHandled`/`kFinishTool`/`kCancelTool`）、全局键盘模态 `CanvasMode`（`kMovement`/`kSelection`）、缩放角 `ResizeCorner`、引脚命中结果 `PinHitResult`、纯虚宿主接口 `IInteractionHost`（涵盖 `Document()`/`Camera()`/配置、5 类 `HitTest*()`、`Snap()`、块/线/缩放/区域/注释/样式/端口的 `Preview*()` 与 `Commit*()`、`FitToView()`/`DeleteSelection()`/`Undo()`/`Redo()`）、跨工具交接上下文 `InteractionContext`（含 `request_transition` 回调），以及工具基类 `IInteractionTool`（`Name()`、`OnEnter()`、`OnExit()`、`OnMousePress()`/`Move`/`Release`、`OnWheel()`、`OnKeyPress()`/`Release`、`OnCancel()`、`AdvanceTime()`、`PaintOverlay()`、`ActiveCursor()`）。 |
| `modules/canvas_interaction/include/canvas/interaction/interaction_controller.h` | 声明状态机调度中心 `InteractionController`：负责工具注册（`RegisterTool()`、`SetIdleToolName()`）、切换与取消（`ActivateTool()`、`CancelActiveTool()`）、全量输入分发（`DispatchMousePress()`/`Move`/`Release`、`DispatchWheel()`、`DispatchKeyPress()`/`Release`、`AdvanceTime()`）、叠层绘制转发（`PaintActiveOverlay()`）与光标查询（`ActiveCursor()`）。 |
| `modules/canvas_interaction/src/interaction_controller.cc` | 实现 `InteractionController` 核心状态流转。值得特别关注的细节是 `DispatchMouseMove()` 中的**跨阈值跟随转发**：当旧工具在 `OnMouseMove()` 内部通过 `ctx_.request_transition` 切换到新工具（例如 `idle_select` 拖过阈值切到 `move_blocks`）时，`InteractionController` 检测到 `active_tool_ != before` 后会立即把同一帧 `PointerEvent` 再转发给新工具，确保首帧拖拽零延迟、不丢位移。 |
| `modules/canvas_interaction/include/canvas/interaction/builtin_tools.h` | 声明一键装配函数 `RegisterDefaultInteractionTools(InteractionController& controller)`，统一注册全部 12 个内建工具并将 `"idle_select"` 设为默认空闲工具。 |

### 子域 B：冲突隔离快捷键注册表（2 文件）

| 文件路径 | 核心职责与关键符号 |
| :--- | :--- |
| `modules/canvas_interaction/include/canvas/interaction/shortcut_registry.h` | 定义快捷键绑定项 `ShortcutBinding`（`action_id`、`key`、`modifiers`、`block_during_inline_edit`）与注册表类 `ShortcutRegistry`（`RegisterDefaults()`、`Register()`、`Resolve()`、`bindings()`）。 |
| `modules/canvas_interaction/src/shortcut_registry.cc` | 注册 19 组默认快捷键（含 `M` 切模态、`Space` 导航、`F` Fit、`R` 100% 缩放、`Delete`/`Backspace` 删除、`Ctrl+Z/Y` 撤销重做、`Ctrl+G` 建子系统、`Ctrl+D` 更新模型、`Ctrl+.` 快捷插入、`F1`/`?` 帮助与提示、`Ctrl+[/]` 层级历史、`Ctrl+U` Look Under Mask、`Ctrl+Space`/`Ctrl+Home` 选择模式焦点控制，以及**唯一将 `block_during_inline_edit` 设为 `false` 的 `Esc`（`"cancel_or_escape"`）**）。`Register()` 按 `action_id` 覆盖更新，避免重复绑定冲突。 |

### 子域 C：12 个内建交互工具实现（2 文件）

| 文件路径 | 包含工具与核心行为 |
| :--- | :--- |
| `modules/canvas_interaction/src/selection_nav_tools.cc` | 实现 **5 个选择与导航工具**：<br>1. `IdleSelectTool`（`"idle_select"`）：默认空闲中枢，按 Hit-Test 优先级（Resize 手柄 → 端口引脚 → 模块体 → 信号线段 → Area → 空白）决定选中或经 `request_transition` 派发至对应子工具，同时处理滚轮缩放/平移；<br>2. `MoveBlocksTool`（`"move_blocks"`）：调用 `host.Snap().ComputeSnap()` 执行四级滞后吸附，支持按住 `Alt` 临时关吸附、按住 `Shift` 正交锁轴，实时 `PreviewMoveBlocks()` 并在松手时 `CommitMoveBlocks()`、`Esc` 时回滚；<br>3. `MarqueeTool`（`"marquee"`）：拉框实时更新选区，若松手时框内为空且拖过最小阈值则置 `ctx_.empty_marquee_triggered = true`（供上层触发空框选 `Create Area` / `Create Subsystem` 动作栏）；<br>4. `PanSpaceTool`（`"pan_space"`）：实现 `Space` 键多态 FSM（短按 Fit、组合键 `Space+0`/`Space+F`、长按 250 ms 呼出 Minimap、按住左键拖拽平移）；<br>5. `ZoomBoxTool`（`"zoom_box"`）：框选目标区域后调用 `Camera().FitRect()` 局部放大。 |
| `modules/canvas_interaction/src/editing_tools.cc` | 实现 **7 个编辑与绘图工具** + `RegisterDefaultInteractionTools()` 装配入口：<br>1. `WiringTool`（`"wiring"`）：从源引脚起手拖出正交预览线，检测 `CanConnectPins()`，命中兼容目标端口后 `CommitAddWire()`；<br>2. `WireEditTool`（`"wire_edit"`）：拖拽已有信号线中间段，实时 `PreviewWireSegmentOffset()` 并在松手时 `CommitWireRoute()`；<br>3. `ResizeBlockTool`（`"resize_block"`）：拖拽四角手柄缩放模块，内置 `ClampBlockDimensions()` 强制守住 `5 × 5 px` 世界尺寸下限，支持 `Shift` 等比与 `Ctrl` 中心对称缩放；<br>4. `AreaEditTool`（`"area_edit"`）：拖拽 Area 移动（默认连同内部元素整体平移，按住 `Alt` 仅移外框）；<br>5. `AnnotationTool`（`"annotation"`）：点击或拉框通过 `CommitAddAnnotation()` 创建画布注释；<br>6. `SubsystemPortTool`（`"subsystem_port"`）：沿子系统四边调整端口相对位置并提交 `CommitRepositionPin()`；<br>7. `FormatPainterTool`（`"format_painter"`）：将源块的 `copied_fill_color` / `copied_foreground_color` 通过 `CommitBlockStyleCopy()` 刷到目标块。 |

---

## 四、为什么这样设计？架构边界与历史演进

1. **为什么 `canvas_interaction` 链接 `Qt5::Gui` 而不是纯 `Qt5::Core`？**
   虽然大部分状态机逻辑只需要 `Qt5::Core`，但每个工具都允许在 Layer 4 叠加自己的瞬态绘制反馈（如 `MarqueeTool` 的蓝半透明框、`WiringTool` 的待连虚线、`MoveBlocksTool` 的 Smart Guides），因此 `IInteractionTool::PaintOverlay()` 接收 `QPainter&`，模块通过 `Qt5::Gui` 获得 `QPainter` 与 `QPointF`，同时严格禁止 `QtWidgets`——既免去了重新发明一套绘图抽象的冗余成本，又保住了 100% 无窗口可测性。
   > [!NOTE] 层级边界说明：早期 `docs/adr/0002-qt512-redlines-brand-neutrality-and-layered-dag.md` 初稿曾将 `canvas_interaction` 规划为“L3 (`Qt5::Widgets` 输入抽象)”；随着后续彻底剥离 `Qt5::Widgets`，`modules/canvas_interaction/CMakeLists.txt`、`docs/ARCHITECTURE.md` 与 `scripts/check_repo_redlines.py` 已统一将其锁定为**零 `QtWidgets`（仅 `Qt5::Gui`）的 L2 层**（见 ADR-0002 文末演进注记）。
2. **为什么 `InteractionController` 用 `AdvanceTime(now_ms)` 而不是内置 `QTimer`？**
   如果把 `QTimer` 写死在 `PanSpaceTool` 里，单元测试测“长按 `Space` 250 ms 弹出小地图”就必须真的 `sleep(250ms)`，既慢又容易在 CI 负载抖动时偶发失败。注入逻辑时钟 `AdvanceTime(now_ms)` 后，`test_canvas_interaction` 可以在 0.1 毫秒内确定性地推进任意虚拟时间！
3. **与 `CanvasWidget` 的渐进演进关系（Strangler-Fig）**：
   目前 `canvas_widgets` 仍在逐步吸收 `canvas_interaction` 的工具逻辑（如 `ShortcutRegistry` 已被 `CanvasWidget` 接入用于按键解析，而复杂的多手势分支连线与混合选区逻辑仍部分驻留在 `canvas_widgets/canvas_mouse_*.cc` 中）。本章的 12 个无头工具代表了交互层长期演进的目标架构与无头回归基线。

---

## 五、常见踩坑与排错指南

1. **在工具内部忘记通过 `InteractionContext::request_transition` 传递 `start_event`**
   - 现象：用户按下鼠标并跨阈值切入 `MoveBlocksTool` 或 `WiringTool` 后，新工具丢失了按下时的初始坐标，导致块瞬间跳偏。
   - 解决：切工具时把原始 `PointerEvent` 传给 `ctx.request_transition("move_blocks", &press_event)`，`ActivateTool()` 会在 `OnEnter()` 后自动补调一次 `OnMousePress(*start_event, ctx_)` 完成初始化。
2. **新增快捷键时漏设 `block_during_inline_edit = true`**
   - 现象：用户在块面内联编辑器输入参数文本时，键入该字母会意外触发画布全局命令。
   - 解决：除 `Esc`（退出编辑）外，所有画布单键与编辑快捷键都必须保持 `block_during_inline_edit = true`（结构体默认值即为 `true`）。
3. **忘记过滤键盘 `is_auto_repeat`**
   - 现象：长按 `Space` 时操作系统连续发送重复 `KeyPress`，反复重入 `pan_space` 工具并重置 250 ms 计时器，导致小地图永远弹不出来。
   - 解决：参考 `InteractionController::DispatchKeyPress()` 对 `"space_nav"` 的判断，对长按多态键务必检查 `!e.is_auto_repeat`。

---

## 本章小结

`modules/canvas_interaction/` 用不到 10 个文件构建了一套高度解耦、零 `QtWidgets` 依赖的交互状态机：`input_events.h` 标准化输入，`IInteractionHost` 隔离宿主，`InteractionController` 统筹 12 个 `IInteractionTool` 的生命周期与跨阈值事件转发，`ShortcutRegistry` 用 Inline Editing Guard 护航快捷键零冲突，`AdvanceTime(now_ms)` 赋予长按/延时手势 100% 确定性可测性。

---

## 动手验证

1. **运行 L2/L3 无头 12 工具端到端交互测试**（由 `tests/interaction/canvas_test_driver.cc` 驱动）：
   ```bash
   ctest --test-dir out-Release -R canvas.interaction --output-on-failure
   ```
2. **验证零 `QtWidgets` 静态门禁**：
   ```bash
   python3 scripts/check_repo_redlines.py
   ```
3. **源码对照练习**：打开 `modules/canvas_interaction/src/shortcut_registry.cc`，观察所有 19 个快捷键注册项，验证哪些绑定在 `inline_editing_active = true` 时会被屏蔽、哪个绑定被显式放行。

---

## 自测问题

<details>
<summary>1. <code>InteractionController::DispatchMouseMove()</code> 为什么要检查 <code>if (active_tool_ != before && active_tool_)</code> 并再调一次 <code>OnMouseMove()</code>？</summary>

当用户在 `IdleSelectTool` 中按住鼠标并拖过位移阈值时，`IdleSelectTool::OnMouseMove()` 会通过 `request_transition` 切换到 `MoveBlocksTool` 或 `MarqueeTool`。如果不把当前这帧 `PointerEvent` 立即转发给新工具，用户跨过阈值的第一帧位移就会被吃掉，产生拖拽滞后感；立即补发一次 `OnMouseMove()` 可实现无缝丝滑衔接。
</details>

<details>
<summary>2. 在 <code>ShortcutRegistry::RegisterDefaults()</code> 中，唯一把 <code>block_during_inline_edit</code> 设为 <code>false</code> 的快捷键是什么？为什么？</summary>

是 `Qt::Key_Escape`（`"cancel_or_escape"`）。因为用户处于内联编辑态时，其他所有画布热键（如 `M`、`F`、`Space`、`Delete`）都必须让位给文本输入，但按下 `Esc` 需要被控制器识别为取消并退出内联编辑态。
</details>

<details>
<summary>3. 为什么 <code>PanSpaceTool</code> 的 250 ms 小地图延时不直接用 <code>QTimer</code>，而是暴露 <code>AdvanceTime(std::int64_t now_ms)</code>？</summary>

避免在核心状态机中绑定真实事件循环和挂钟时间。通过由宿主注入单调毫秒时间戳 `now_ms`，真实桌面端可以由定时器驱动，而无头测试 `CanvasTestDriver` 可以零等待地精确模拟 249 ms 与 250 ms 临界边界，测试既快又 100% 稳定。
</details>

<details>
<summary>4. <code>IInteractionTool::OnCancel()</code> 与 <code>OnExit()</code> 的职责有什么区别？</summary>

`OnExit()` 在任何工具离开（无论是正常完成 `kFinishTool` 还是取消 `kCancelTool`）时都会被调用，用于释放常规临时状态；而 `OnCancel()` 仅在用户按 `Esc` 或外部强制取消时在 `OnExit()` 之前调用，专门负责把未提交的预览状态（如正在拖拽的块位置或半成品连线）无痕回滚到操作前状态。
</details>
