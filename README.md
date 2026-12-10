# Local Orthogonal Router (Large-Scale C++17 Routing Engine)

> 新人上手导读请参阅 **[docs/guide/00_index.md](docs/guide/00_index.md)**；权威架构、算法与 API 说明请参阅 **[docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)**；协作与工程规范请参阅 **[AGENTS.md](AGENTS.md)**。

零外部依赖的纯 C++17 万级局部正交布线引擎，支持 10,000 模块 / 20,000 连线规模下的亚毫秒级同步局部重算、异步非阻塞增量更新与商业化 Qt 块图建模工作台。代码命名、文件命名与格式规范遵循 **Google C++ Style Guide**（仓库根目录已配置 `.clang-format`）。

> 历史对照基线（包含 `adaptagrams/libavoid` 原生对比与三阶段同台压测记录）已归档于 Git 标签 `v1-libavoid-baseline`，可通过 `git checkout v1-libavoid-baseline` 查看。

## 目录结构

```text
.
├── .clang-format                      # Google C++ 代码格式化规范
├── AGENTS.md                          # 仓库长期工程约束铁律
├── CLAUDE.md                          # 指向 AGENTS.md 的兼容入口
├── CMakeLists.txt
├── README.md
├── docs/
│   ├── ARCHITECTURE.md                # 唯一权威文档：架构设计、算法与 API 接入说明
│   ├── guide/                         # 新人中文上手指南（00_index.md ~ 18_file_index.md）
│   ├── specs/                         # 品牌中性子系统功能行为规格
│   └── adr/                           # 架构决策记录（ADR）
├── include/localroute/
│   ├── local_route_solver.h           # 求解器抽象 LocalRouteSolver 与配置/几何类型
│   ├── spatial_grid_index.h           # 2D 空间网格索引
│   ├── local_orthogonal_router.h      # 同步局部正交路由器
│   └── async_local_router.h           # 异步增量会话与优先级调度
├── src/
│   ├── lazy_hanan_a_star_solver.cc    # 零堆链表、阻塞位图 + 三阶段正交 A* 求解器
│   ├── local_orthogonal_router.cc     # 局部窗口查询、快速复用与全局碰撞复验
│   ├── channel_nudger.h / .cc         # 局部通道防重叠等距分轨
│   ├── async_local_router.cc          # 后台工作线程与版本丢弃
│   ├── layered_*.cc                   # 控制流分层排版 V3（破环、分层、BK 对齐与走廊分轨）
│   ├── electrical_*.cc / hybrid_*.cc  # 电气无向图 Track A/B 与混合域闭环协同排版
│   └── busbar_sld_*.cc                # 电力母线单线图（SLD）Mode 1/2/3 与滑动引脚
├── modules/
│   ├── canvas_core/                   # 领域模型、BlockRegistry、序列化、对齐求解器（零 GUI 依赖）
│   ├── canvas_render/                 # 纯 Qt5::Gui 六层渲染管线、ViewportCamera 与矢量符号绘制
│   ├── canvas_interaction/            # 交互控制器、快捷键注册表与工具抽象（零 QtWidgets 依赖）
│   └── canvas_widgets/                # Qt5::Widgets 工作台控件、属性检查器、分类元件库与画布视图
├── apps/
│   └── canvas_app/                    # 桌面建模工作台主程序入口
├── config/                            # 运行时热加载主题与交互 JSON 配置
└── tests/
    ├── topology_generator.h           # 转发头（实现位于 include/localroute/ 与 src/topology_generator.cc）
    ├── local_router_test_helpers.h    # L0 单元测试共享断言、辅助函数与前置声明
    ├── local_router_test.cc           # L0 核心单元测试入口（132 项，test_unit）
    ├── local_router_routing_test.cc   # L0 核心布线、空间网格与通道分轨单测（60 项）
    ├── local_router_layered_test.cc   # L0 分层排版与嵌套区域单测（26 项）
    ├── local_router_electrical_test.cc # L0 电气/混合排版与物理域单测（32 项）
    ├── local_router_busbar_test.cc    # L0 母线单线图 Mode 1/2/3 与省级电网单测（14 项）
    ├── bench_large_scale.cc           # 1k / 3k / 5k / 10k 同步/异步/分项压测
    ├── core/ / visual/ / interaction/ / ui/ / bench/
    └── run_benchmark.py
```

## 构建与运行（Windows / VS 2022 + Clang + Ninja + Qt 5）

```powershell
# 配置 Release（含核心库、测试与 canvas_app 工作台）
cmd /c "`"C:/Program Files/Microsoft Visual Studio/2022/Community/VC/Auxiliary/Build/vcvars64.bat`" && cmake -S . -B out-Release -G Ninja -DCMAKE_MAKE_PROGRAM=`"C:/Program Files/Microsoft Visual Studio/2022/Common7/IDE/CommonExtensions/Microsoft/CMake/Ninja/ninja.exe`" -DCMAKE_CXX_COMPILER=`"C:/Program Files/LLVM/bin/clang++.exe`" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=C:/Qt/Qt5.12.11/5.12.11/msvc2017_64 && cmake --build out-Release -j 8"

# 运行单元测试
ctest --test-dir out-Release --output-on-failure

# 运行 10,000 模块基准压测
out-Release\bench_large_scale.exe local4 10000

# 运行 Qt 万级建模工作台（支持 --scale 0/10000 等参数）
out-Release\apps\canvas_app\canvas_app.exe

# 使用 clang-format 检查 / 格式化代码
clang-format --dry-run --Werror include/localroute/*.h src/*.cc modules/canvas_widgets/*.h modules/canvas_widgets/*.cc apps/canvas_app/*.cc tests/*.h tests/*.cc
```

> **Windows 大场景调试提示**：若需带调试符号测试或排查 **1,000 模块以上（含 3,000–10,000 节点）** 规模拓扑，强烈建议使用 **`-DCMAKE_BUILD_TYPE=RelWithDebInfo`**（而非纯无优化 Debug 构建），兼顾断点调试与接近 Release 的路由/排版吞吐；工作台与测试目标已默认在 Windows 链接 8 MB 栈空间（`/STACK:8388608`），且 Debug 模式下加载 `>= 1,000` 模块场景会自动切换为 `kAsync` 异步路由以避免阻塞 UI 主线程。
