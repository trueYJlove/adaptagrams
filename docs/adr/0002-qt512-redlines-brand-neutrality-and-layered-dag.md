# ADR-0002：Qt 5.12.11 兼容红线、品牌中性化规范与 L0–L5 单向依赖 DAG

* **状态**：Accepted（已采纳并由自动化门禁守护）
* **日期**：2026-12-01

## 背景

在多阶段工程演进与 AI Agent 辅助开发过程中，出现三类高频工程退化风险：
1. **Qt 版本幻觉**：代码生成器易输出 Qt 5.14+ / Qt 6 专属接口，导致在目标工具链 **Qt 5.12.11** 上编译失败或出现静默失效（如 `enterEvent(QEnterEvent*)`）；
2. **依赖耦合回流**：底层纯数据模型或渲染层混入 `QtGui`/`QtWidgets`，或出现 God Object 循环包含；
3. **品牌命名污染**：外部竞品调研术语直接渗入正式类名、配置键值、Target 名称与正式文档。

## 原始决策（层级编号已由下方演进注记替代）

1. **锁定 L0–L5 严格单向依赖 DAG**（由 CMake Target 与静态扫描共同强制）：
   * `L0 local_router`（纯 C++17，零 Qt 头文件）
   * `L1 canvas_core`（纯 C++17 + `Qt5::Core`，禁止 `QtGui`/`QtWidgets`）
   * `L2 canvas_render`（`Qt5::Gui`，禁止 `QtWidgets`）
   * `L3 canvas_interaction`（`Qt5::Widgets` 输入抽象与状态机工具）
   * `L4 canvas_widgets`（工作台浮层与画布交互视图）
   * `L5 canvas_app`（独立桌面可执行入口 `WIN32 EXE`）
   * 独立测试层（`tests/`）通过 `CanvasTestDriver` 驱动交互，禁止向生产头文件写入测试专用 `StepSmoke*` 钩子。
2. **确立 Qt 5.12.11 API 禁用红线**（含 `QWheelEvent::position()`、`QMouseEvent::position()`、`enterEvent(QEnterEvent*)`、`Qt::SkipEmptyParts`、`Qt::endl`、`setHighDpiScaleFactorRoundingPolicy`、`QGraphicsDropShadowEffect`、`QGradient::ObjectMode`、`QOpenGLWidget`、`QFontMetrics::width()`、`QWidget::screen()`），强制使用 `posF()`/`localPos()`/`enterEvent(QEvent*)`/`QString::SkipEmptyParts`/`horizontalAdvance()` 等兼容写法，并在 HiDPI 环境下显式开启 `AA_EnableHighDpiScaling` / `AA_UseHighDpiPixmaps` 及跨屏 `screenChanged` 缓存失效。
3. **全仓品牌中性化与单一浅色主题基线**：除被 `.gitignore` 隔离的本地参考目录 `research/` 外，全仓代码、命名空间（`canvas::*` / `localroute::*`）、配置、`QSettings("localroute", "block_canvas")` 及正式文档严格使用中性 MBD 术语，并由 [check_repo_redlines.py](../../scripts/check_repo_redlines.py)（CTest `repo.redlines`）在每次构建自动拦截。

## 演进注记（2026-12）

独立的 `canvas_interaction` 原型及其测试已退役，快捷键注册表归入 L1，实际手势与编辑操作由 L3 工作台负责。现行依赖按五个生产目标编号：L0 `local_router`、L1 `canvas_core`、L2 `canvas_render`、L3 `canvas_widgets`、L4 `canvas_app`。早期材料中的 L0–L5 为历史编号，现行允许边和测试入口以[架构说明](../ARCHITECTURE.md)为准。测试通过 `CanvasTestPeer` 访问必要的内部状态。
