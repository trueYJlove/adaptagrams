# Local Orthogonal Router

![C++17](https://img.shields.io/badge/C%2B%2B-17-blue.svg)
![L0 Dependencies](https://img.shields.io/badge/L0%20Deps-Zero-brightgreen.svg)
![Qt](https://img.shields.io/badge/Qt-5.12.11%2B-41cd52.svg)
![CTest](https://img.shields.io/badge/CTest-Core%20%2B%20Qt-informational.svg)

零外部依赖的纯 C++17 万级局部正交布线与多域自动排版引擎，面向大规模控制框图、电气电路与电力系统单线图（SLD）建模场景，支持 **10,000 模块 / 20,000 连线** 规模下的亚毫秒级增量局部重算、异步非阻塞路由与 Qt 5 桌面建模工作台。

> **文档导航**：新人上手指南见 **[docs/guide/00_index.md](docs/guide/00_index.md)** · 权威架构与 API 说明见 **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)** · 子系统规格见 **[docs/specs/](docs/specs/)** · 架构决策见 **[docs/adr/](docs/adr/)** · 工程规范见 **[AGENTS.md](AGENTS.md)**。

## 效果展示

### 1. 桌面建模工作台全貌（元件库 / 模型层次树 / 六层画布 / 属性检查器 / 实时 HUD）

![桌面建模工作台全貌](docs/images/workbench_showcase.png)

### 2. 电力-控制混合域闭环协同排版（四母线主回路 + 调速/励磁/保护闭环）

![电力-控制混合域闭环协同排版](docs/images/hybrid_power_control.png)

### 3. IEEE 9-Bus 环形电网 SLD 自动排版前后对比

![IEEE 9-Bus 自动排版前后对比](docs/images/ieee9bus_before_after.png)

### 4. 500 kV 3/2 接线双母线变电站自动排版前后对比

![500 kV 3/2 接线变电站自动排版前后对比](docs/images/substation_32_before_after.png)

## 核心特性

- **万级局部正交布线（最小扰动原则）**：拖动模块仅重算关联连线，非关联连线保持绝对静止；内置二维空间网格索引（`SpatialGrid`）、三阶段正交 A*（`LazyHananAStarSolver`）、局部通道防重叠等距分轨（`ChannelNudger`）、同源/等势网动态焊点与手调线段锁定，并支持 `AsyncLocalRouter` 后台线程异步调度与过期版本自动丢弃。
- **四大专业自动排版引擎**：
  - **控制流分层排版 V3**：延迟感知破环、Network Simplex 分层、去交叉、Brandes–Köpf 对齐与 $O(E \log E)$ 走廊分轨。
  - **电气无向图排版（Track A 梯形骨架 / Track B PivotMDS + 2D VPSC）**：并查集等势网归组、HVW-RSMT 平面化布线、梯形/PivotMDS 布局与 2D VPSC 去重叠。
  - **电力母线单线图 SLD（Track C）**：支持环形电网（Mode 1）、双母线/3/2 接线变电站（Mode 2）与 3,000–5,000 节点省级电网（Mode 3），支持母线单轴伸缩与动态滑动引脚。
  - **混合域闭环协同**：上方排布无向物理主回路，下方按传感/驱动锚点自动选择 LTR/RTL 排布闭环控制区。
- **高保真 Qt 5 桌面建模工作台（`canvas_app`）**：纯 `QPainter` 六层确定性渲染管线、零白底透明 Tunnel 交叉、47 类纯矢量控制/电气/电力图元、外置 JSON 热加载主题与交互配置、多层级子系统与原子 JSON 工程存盘。
- **严格工程红线与测试安全网**：L0–L4 单向依赖 DAG 由源码、CMake 目标及 Ninja 编译依赖检查共同验证，配套 CTest（覆盖 L0 核心单测、L1 无头领域、L2 离屏像素黄金测试、L3 普通/HiDPI 桌面交互回归）与万级规模基准压测。

## 分层架构

仓库按严格单向依赖 DAG 组织（底层零反向依赖），遵循 **Google C++ Style Guide**（根目录已配置 `.clang-format`）：

| 层级 | 目录 | 依赖边界 | 核心职责 |
| :---: | :--- | :--- | :--- |
| **L0** | `include/localroute/`、`src/` | 纯 C++17（零 Qt、零第三方库） | 局部正交路由、异步调度、控制/电气/混合/母线 SLD 四大自动排版引擎 |
| **L1** | `modules/canvas_core/` | `Qt5::Core` + L0 | 领域模型、`BlockRegistry`、快捷键注册表、表达式求值、热配置与原子序列化 |
| **L2** | `modules/canvas_render/` | `Qt5::Gui` + L1 | `ViewportCamera`、`RenderPipeline` 骨架、单源视觉公式、Tunnel 数学与矢量符号 |
| **L3** | `modules/canvas_widgets/` | `Qt5::Widgets` + `Qt5::Svg` + L0/L1/L2 | `CanvasWidget`、主窗体、三侧栏 Dock、撤销栈、交互状态机与内置场景预设 |
| **L4** | `apps/canvas_app/` | L3（Windows 另链接 `Qt5::WinMain`） | 桌面建模工作台主程序入口 |

## 目录结构

```text
.
├── .clang-format                      # Google C++ 代码格式化规范
├── .github/workflows/                 # CI 验证与 Windows 发版门禁工作流
├── AGENTS.md                          # 仓库长期工程约束铁律
├── CLAUDE.md                          # 指向 AGENTS.md 的兼容入口
├── CMakeLists.txt
├── README.md
├── docs/
│   ├── ARCHITECTURE.md                # 权威文档：架构设计、算法与 API 接入说明
│   ├── guide/                         # 新人中文上手指南（00_index.md ~ 18_file_index.md）
│   ├── images/                        # README 与文档展示截图
│   ├── specs/                         # 子系统功能行为规格
│   └── adr/                           # 架构决策记录（ADR）
├── include/localroute/                # L0 公开纯 C++17 头文件（7 个）
├── src/                               # L0 路由、通道分轨、异步与四大排版引擎实现（36 个）
├── modules/
│   ├── canvas_core/                   # L1 领域模型、元件目录、快捷键与序列化（零 GUI）
│   ├── canvas_render/                 # L2 渲染管线框架、相机、Tunnel 数学与矢量符号
│   └── canvas_widgets/                # L3 Qt5 工作台控件、属性检查器与画布视图
├── apps/canvas_app/                   # L4 桌面建模工作台入口
├── config/                            # 运行时热加载主题与交互 JSON 配置
├── scripts/                           # 红线、格式化、圈复杂度、测试与发版门禁脚本
└── tests/                             # L0–L3 分层单元测试、离屏回归与万级压测
```

## 快速开始

默认测试构建需 Python 3.8+。仅编译生产目标可设 `-DLOCALROUTE_BUILD_TESTS=OFF`。验证清单见[架构说明](docs/ARCHITECTURE.md)。

### Windows（VS 2022 + Clang + Ninja + Qt 5.12.11）

```powershell
# 1. 配置并构建 Release（含核心库、全部测试与 canvas_app 工作台）
cmd /c "`"C:/Program Files/Microsoft Visual Studio/2022/Community/VC/Auxiliary/Build/vcvars64.bat`" && cmake -S . -B out-Release -G Ninja -DCMAKE_MAKE_PROGRAM=`"C:/Program Files/Microsoft Visual Studio/2022/Common7/IDE/CommonExtensions/Microsoft/CMake/Ninja/ninja.exe`" -DCMAKE_CXX_COMPILER=`"C:/Program Files/LLVM/bin/clang++.exe`" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=C:/Qt/Qt5.12.11/5.12.11/msvc2017_64 && cmake --build out-Release -j 8"

# 2. 运行全量单元测试与工程门禁
ctest --test-dir out-Release --output-on-failure

# 3. 运行 10,000 模块规模基准压测（支持 local4 / local1 / profile4 / provincial_grid 模式）
out-Release\bench_large_scale.exe local4 10000

# 4. 启动 Qt 桌面建模工作台（支持 --scale、--hidpi=on|off、--config-dir <path>）
out-Release\apps\canvas_app\canvas_app.exe
```

### Linux / 仅构建纯 C++17 L0 核心库（零 Qt 依赖）

```bash
cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release -DLOCALROUTE_BUILD_CANVAS_APP=OFF
cmake --build build-release -j
ctest --test-dir build-release --output-on-failure
```

### 代码格式与红线校验

```bash
python3 scripts/check_repo_redlines.py
# 使用 clang-format 18.1.4。全量模式检查所有受 Git 跟踪的 .cc/.h，包含嵌套目录。
python3 scripts/check_format.py
# 增量模式检查相对指定基线新增、修改的行（含已暂存文件；新文件先 git add）。
# 与 HEAD 比较工作树，或将 HEAD 换成分支起点提交。移动文件按完整新文件检查。
python3 scripts/check_format.py --since HEAD
# 仅列各失败文件的第一条诊断，失败仍返回非零；省略 --since 也适用于全量检查。
python3 scripts/check_format.py --since HEAD --summary
# 生产 C++ 增量圈复杂度棘轮门禁（使用 lizard 1.26.1；新函数 CCN <= 50，存量超标函数只降不升）。
python3 scripts/check_complexity.py --since HEAD
```

GitHub Validation（`.github/workflows/validation.yml`）对 PR 和 `master` 推送运行 5 个 Job：增量格式检查（`format`）、增量圈复杂度棘轮（`complexity`）、Linux 无 Qt 核心 Debug/Release（`core`，启用 `-DLOCALROUTE_WERROR=ON`）、Linux 核心 `sanitizers`（`ASan+UBSan`、`TSan`）以及 Linux Qt 5 离屏 Release（`canvas`）。Windows Qt 5.12.11 双配置门禁由 `.github/workflows/windows-release.yml`（调用 `scripts/check_windows_release.py`）覆盖，详见 [Windows Qt 5.12.11 双配置验收](docs/guide/02_build_run_debug.md)。

> **大场景调试提示**：若需带调试符号排查 **1,000 模块以上（含 3,000–10,000 节点）** 拓扑，建议使用 **`-DCMAKE_BUILD_TYPE=RelWithDebInfo`**；工作台与测试目标在 Windows 下默认链接 8 MB 栈空间（`/STACK:8388608`），且 Debug 模式下加载 `>= 1,000` 模块场景会自动切换为异步路由以避免阻塞主线程。

> **历史基线**：包含 `adaptagrams/libavoid` 原生对比与三阶段同台压测记录的历史版本已归档于 Git 标签 `v1-libavoid-baseline`（`git checkout v1-libavoid-baseline`）。
