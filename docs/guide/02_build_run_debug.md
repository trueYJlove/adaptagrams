# 第 02 章：构建、运行、测试与调试实战

## 本章你将弄懂什么

- 如何使用 CMake + Ninja + Qt 5.12.11 分别构建 Debug、RelWithDebInfo 与 Release 版本，以及为什么调试大场景时必须优先选 `RelWithDebInfo`。
- 如何运行 `ctest` 全量回归、单个 L0 单元测试（`test_unit`）、万级压测（`bench_large_scale`）、桌面工作台（`canvas_app`）以及静态红线门禁（`scripts/check_repo_redlines.py`）。
- 针对路由算法、通道分轨、交互拖拽和渲染四类问题，应该把调试器断点下在哪些精确函数上。
- 如何把桌面端发现的疑难布线现象，快速抽成一个 30 行以内的 L0 最小复现用例，并导出 SVG 直观排查。

## 1. 工具链准备与 CMake 选项

我们先看整套开发构建与验证闭环：

```mermaid
flowchart LR
    A["CMake 配置 (Ninja + Qt 5.12.11)"] --> B["编译目标 (local_router / canvas_app / tests)"]
    B --> C["运行 ctest 全量测试"]
    C --> D["运行 scripts/check_repo_redlines.py"]
    D --> E["核心改动追加 bench_large_scale 压测"]
    E --> F["clang-format 格式核验后提交"]
```

仓库根目录 `CMakeLists.txt` 强制启用 C++17（`CMAKE_CXX_STANDARD 17`，关闭编译器扩展），提供三个常用开关：

| CMake 选项 | 默认值 | 作用说明 |
| :--- | :---: | :--- |
| `LOCALROUTE_BUILD_TESTS` | `ON` | 需 Python 3.8+，构建所有单元/UI 测试及 `bench_large_scale`、`bench_canvas_smoke` |
| `LOCALROUTE_BUILD_CANVAS_APP` | `ON` | 构建 `modules/canvas_*` 与桌面主程序 `canvas_app`（关闭时完全不依赖 Qt） |
| `LOCALROUTE_WERROR` | `OFF` | 将第一方代码编译器告警升级为错误（配合 `-Wall -Wextra` 或 `/W4`） |

> **小技巧**：如果你只改 L0 路由或排版算法，且当前机器没有安装 Qt 5.12.11，可以直接传 `-DLOCALROUTE_BUILD_CANVAS_APP=OFF`，此时只编译纯 C++17 的 `local_router`、`test_unit` 和 `bench_large_scale`，几秒钟就能完成一轮编辑-编译-测试闭环。

## 2. 构建 Debug / RelWithDebInfo / Release

### Windows（VS 2022 + LLVM Clang + Ninja + Qt 5.12.11）

这是仓库 `README.md` 验证的标准工具链。在 PowerShell 中先加载 `vcvars64.bat`，再配置并构建：

```powershell
# 1) Release 构建（全量测试与性能压测首选）
cmd /c "`"C:/Program Files/Microsoft Visual Studio/2022/Community/VC/Auxiliary/Build/vcvars64.bat`" && cmake -S . -B out-Release -G Ninja -DCMAKE_MAKE_PROGRAM=`"C:/Program Files/Microsoft Visual Studio/2022/Common7/IDE/CommonExtensions/Microsoft/CMake/Ninja/ninja.exe`" -DCMAKE_CXX_COMPILER=`"C:/Program Files/LLVM/bin/clang++.exe`" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=C:/Qt/Qt5.12.11/5.12.11/msvc2017_64 && cmake --build out-Release -j 8"

# 2) Debug 构建（单步跟踪小场景、触发完整断言）
cmd /c "`"C:/Program Files/Microsoft Visual Studio/2022/Community/VC/Auxiliary/Build/vcvars64.bat`" && cmake -S . -B out-Debug -G Ninja -DCMAKE_MAKE_PROGRAM=`"C:/Program Files/Microsoft Visual Studio/2022/Common7/IDE/CommonExtensions/Microsoft/CMake/Ninja/ninja.exe`" -DCMAKE_CXX_COMPILER=`"C:/Program Files/LLVM/bin/clang++.exe`" -DCMAKE_BUILD_TYPE=Debug -DCMAKE_PREFIX_PATH=C:/Qt/Qt5.12.11/5.12.11/msvc2017_64 && cmake --build out-Debug -j 8"

# 3) RelWithDebInfo 构建（带调试符号排查 1,000~10,000 模块大场景强烈推荐）
cmd /c "`"C:/Program Files/Microsoft Visual Studio/2022/Community/VC/Auxiliary/Build/vcvars64.bat`" && cmake -S . -B out-RelWithDebInfo -G Ninja -DCMAKE_MAKE_PROGRAM=`"C:/Program Files/Microsoft Visual Studio/2022/Common7/IDE/CommonExtensions/Microsoft/CMake/Ninja/ninja.exe`" -DCMAKE_CXX_COMPILER=`"C:/Program Files/LLVM/bin/clang++.exe`" -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_PREFIX_PATH=C:/Qt/Qt5.12.11/5.12.11/msvc2017_64 && cmake --build out-RelWithDebInfo -j 8"
```

你可能会问：为什么调试 `>= 1,000` 模块的场景时，指南和 `README.md` 都反复强调要用 **`RelWithDebInfo`** 而不是纯 `Debug`？
- 纯 `Debug` 模式下关闭了内联优化且开启了 STL 迭代器调试检查，A* 内循环与空间网格查询会比优化构建慢一个数量级。
- 尽管 `CMakeLists.txt` 已经为 Windows 下的测试与工作台目标默认链接了 8 MB 栈空间（`LINKER:/STACK:8388608`），且工作台在 Debug 下加载 `>= 1,000` 块会自动切到 `kAsync` 异步路由防止界面卡死，但用 `RelWithDebInfo` 既能打断点看变量，又能保持接近 Release 的吞吐，排查大场景体验天差地别。

### Linux（GCC / Clang + Ninja）

如果你在 Linux 下只构建和测试 L0 引擎（或已安装系统 Qt5）：

```bash
# 纯 L0 核心引擎 + 单元测试 + 压测（零 Qt 依赖）
cmake -S . -B out-Release -G Ninja -DCMAKE_BUILD_TYPE=Release -DLOCALROUTE_BUILD_CANVAS_APP=OFF
cmake --build out-Release -j $(nproc)
```

### Qt 工作台门禁与最低版本验收

Linux CI 保留无 Qt 的 Debug/Release；另设 Qt 5 Release 离屏作业。Ubuntu 24.04 上按 [Validation 工作流](../../.github/workflows/validation.yml) 安装依赖后，在仓库根目录运行：

```bash
cmake -S . -B build-qt -G Ninja -DCMAKE_BUILD_TYPE=Release \
  -DLOCALROUTE_BUILD_CANVAS_APP=ON -DLOCALROUTE_BUILD_TESTS=ON -DLOCALROUTE_WERROR=ON
cmake --build build-qt --parallel 2
python3 scripts/check_canvas_tests.py build-qt
QT_QPA_PLATFORM=offscreen ctest --test-dir build-qt --timeout 300 --output-on-failure
```

`check_canvas_tests.py` 面向单配置 Ninja。它检查工作台、测试与压测产物、配置同步用例和必需套件是否真实注册并启用；UI 独立分组还核对调用参数和缩放环境。它不执行测试，不能代替后面的全量 CTest。使用 CMake 3.16 时，在相应的构建目录运行 `ctest --output-on-failure`，不用 `--test-dir`（下同）。

**发版或画布大改必须另留 Windows Qt 5.12.11 的结果。** 在 VS 2022 x64 开发者 PowerShell 中准备好 LLVM、Ninja、Python 3.8+；从仓库根目录使用新的构建目录，按实际安装位置调整 `$qt`。保留提交号、Qt 与编译器版本、两份 CTest 清单及各自的 `Testing/Temporary/LastTest.log`；任一步失败都不算通过。

```powershell
$qt = 'C:\Qt\Qt5.12.11\5.12.11\msvc2017_64'
$env:Path = "$qt\bin;$env:Path"
git rev-parse HEAD
clang++ --version
$version = & "$qt\bin\qmake.exe" -query QT_VERSION
Write-Host "Qt $version ($qt)"
if ($LASTEXITCODE -or $version -ne '5.12.11') { throw 'Wrong Qt version' }
foreach ($cfg in 'Debug', 'Release') {
    $dir = "out-qt512-$cfg"
    cmake -S . -B $dir -G Ninja "-DCMAKE_BUILD_TYPE=$cfg" "-DCMAKE_PREFIX_PATH=$qt" `
        -DCMAKE_CXX_COMPILER=clang++ -DLOCALROUTE_WERROR=ON `
        -DLOCALROUTE_BUILD_TESTS=ON -DLOCALROUTE_BUILD_CANVAS_APP=ON
    if ($LASTEXITCODE) { throw "Configure $cfg" }
    $expected = "Qt5Core_DIR:PATH=$($qt.Replace('\','/'))/lib/cmake/Qt5Core"
    if ((Get-Content "$dir/CMakeCache.txt") -notcontains $expected) { throw 'Unexpected Qt5Core_DIR' }
    cmake --build $dir --parallel 4
    if ($LASTEXITCODE) { throw "Build $cfg" }
    python scripts/check_canvas_tests.py $dir
    if ($LASTEXITCODE) { throw "Inventory $cfg" }
    Push-Location $dir
    try {
        ctest -N | Tee-Object -FilePath tests.txt
        if ($LASTEXITCODE) { throw "List $cfg" }
        ctest --output-on-failure --timeout 300
        if ($LASTEXITCODE) { throw "Test $cfg" }
    } finally { Pop-Location }
}
```

发版时还要完成 [Windows 工程保真双检查](15_testing_and_benchmarks.md#1534-windows-发版工程保真双检查)：原生自动化与真实工程副本分别记录，离屏成功不代替任一项。

## 3. 运行测试、压测、红线检查与桌面工作台

### 3.1 运行全量与定向 `ctest`

`CMakeLists.txt` 注册了完整的测试套件：独立注册的 `local.*` L0 用例、`canvas.config.*`、`canvas.core`、`canvas.visual_golden`、普通与 HiDPI 交互、`qt.ui_annotation_links`、`qt.ui_project_sessions`、`qt.ui_group_*`、1×/2× 的图标与框选分组（离屏 `QT_QPA_PLATFORM=offscreen` 自动注入）以及 `repo.redlines`、`repo.engineering`、`repo.core_registration`。单配置 Ninja 另有 `repo.compiled_layers`；先构建全部目标，再执行 CTest。

```bash
# 列出当前配置注册的全部测试和 L0 测试；-N 只列清单，不运行
ctest --test-dir out-Release -N
ctest --test-dir out-Release -N -R "^local[.]"

# 运行全量测试，仅在失败时打印详细输出
ctest --test-dir out-Release --output-on-failure

# 只跑某一类测试（支持正则过滤）
ctest --test-dir out-Release -R "^local\.BusbarSld" --output-on-failure
ctest --test-dir out-Release -R "^qt\.ui" --output-on-failure
```

### 3.2 直接运行 `test_unit`（毫秒级精准定位）

在 `tests/local_router_test.cc` 的 `main()` 中，`test_unit` 支持不带参数运行全部 L0 用例，或传入单个用例名精准运行：

```bash
# 运行单个 L0 用例
./out-Release/test_unit LocalObstacleAvoidance
./out-Release/test_unit ChannelNudgingParallelBundle
./out-Release/test_unit AsyncDiscardsStaleResults
```

如果传入的名字拼错了，`test_unit` 会返回退出码 `2`；断言失败则抛异常并打印错误信息、返回退出码 `1`。

### 3.3 运行万级基准压测 `bench_large_scale`

`tests/bench_large_scale.cc` 用来验证核心路由、异步吞吐与大规模省网 SLD 排版的耗时与合法率回归：

```bash
# 在 10,000 模块规模下运行同步局部路由基准（输出 CSV 行：A/B20/B50/C 四个场景）
./out-Release/bench_large_scale local4 10000

# 如传入第 3 个参数（输出目录），在 10k 场景 C 前后会自动导出 drag_before.svg 与 drag_after_lazy_astar.svg
./out-Release/bench_large_scale local4 10000 ./tmp_svg
```

### 3.4 运行静态红线门禁 `check_repo_redlines.py`

提交代码或文档前，务必单独跑一次静态门禁（它也会作为 `repo.redlines` 在 `ctest` 中执行）：

```bash
python3 scripts/check_repo_redlines.py
```

脚本会扫描仓库根目录的文件和 `include/`、`src/`、`modules/`、`apps/`、`config/`、`tests/`、`docs/`、`scripts/`，拦截四类违规（详见 [../adr/0002-qt512-redlines-brand-neutrality-and-layered-dag.md](../adr/0002-qt512-redlines-brand-neutrality-and-layered-dag.md)）：
1. **品牌中性化违规**：文件名或正文出现禁用商业品牌词。
2. **Qt 5.12.11 禁用 API**：如 `QWheelEvent::position()`、`QMouseEvent::position()`、`enterEvent(QEnterEvent*)`、`Qt::SkipEmptyParts`、`QFontMetrics::width()`、`QOpenGLWidget` 等。
3. **L0–L4 跨层包含**：例如 `src/` 包含任意 `<Q...>` 头文件，或 `canvas_render` 包含 `"QWidget"`。
4. **测试反向污染**：生产模块 `CMakeLists.txt` 引用 `tests/`，或生产控件头文件残留测试专用钩子（`StepSmoke*` / `*ForTest`）。

直接运行脚本只检查文本，包括根 CMake 中生产目标对测试目录的直接引用。变量和间接依赖需在启用测试的构建中核对：`repo.redlines` 还读取当前配置的生产目标链接白名单、源文件和包含目录，拒绝未经批准的中间目标。单配置 Ninja 的 `repo.compiled_layers` 对照 `ninja -t targets all` 与 `ninja -t deps`，要求每个生产对象都有有效记录，再核对其中可见的项目头和 Qt 模块路径。两者不覆盖未构建的配置或全部外部库。

### 3.5 启动桌面工作台 `canvas_app`

只改仓库里的配置后也要运行 `cmake --build out-Release --target canvas_app`。构建会更新程序旁的默认配置，不需要重链。用 `ctest --test-dir out-Release -R "^canvas[.]config" --output-on-failure` 检查两份文件是否逐字节一致。要保留个人设置，请把配置放在构建产物以外，通过 `--config-dir` 指向该目录。

`apps/canvas_app/main.cc` 中的 `main()` 解析三个常用启动参数，非常适合定向复现 UI 问题：

```bash
# 默认启动（加载默认预设，开启 HiDPI 缩放与配置热重载）
./out-Release/apps/canvas_app/canvas_app

# 关闭 HiDPI 缩放对照测试渲染清晰度
./out-Release/apps/canvas_app/canvas_app --hidpi=off

# 指定自定义配置目录（修改 CanvasThemeConfig.json / InteractionConfig.json 后 100ms 热重载）
./out-Release/apps/canvas_app/canvas_app --config-dir ./config

# 启动时直接加载 10,000 模块压力场景（或 0 空白场景、负数为内置控制/电气/电网预设）
./out-Release/apps/canvas_app/canvas_app --scale 10000
```

### 3.6 代码格式化检查

按 [README 的格式与红线入口](../../README.md#代码格式与红线校验) 固定使用 clang-format 18.1.4。提交前先暂存新增文件，再运行 `python3 scripts/check_format.py --since HEAD --summary`；检查整组提交时用分支基点代替 `HEAD`。省略 `--since` 可盘点所有受 Git 跟踪的 `.cc`/`.h`，包括嵌套目录。

PR 对比目标分支基线，推送到 `master` 对比推送前的提交。不要在保存时自动重排整份存量文件；如确需批量重排，单开纯格式提交并将其提交号登记到 `.git-blame-ignore-revs`，不要与功能修改混合。

## 4. 推荐调试断点清单

面对陌生代码库，最怕不知道断点打在哪。下表按常见排查场景整理了最精准的入口函数（遵循仓库规范，只记文件路径与符号名）：

| 排查场景 | 推荐断点文件 | 关键函数 / 符号 | 重点观察变量 |
| :--- | :--- | :--- | :--- |
| 单条线为何走成绕路或 `kDisplayOnly` | `src/local_orthogonal_router.cc` | `LocalOrthogonalRouter::SolveOne()` | `c`（起止引脚）、`settled`、快路径是否命中、`required` 障碍集 |
| A* 搜索为何步数耗尽或偏离预期 | `src/lazy_hanan_a_star_solver.cc` | `LazyHananAStarSolver` 内部 `Solve()` | 离散坐标 `xs`/`ys`、阻塞位图 `edge_h`/`edge_v`、Pass 1/2/3 切换 |
| 平行线为何叠在一起或回滚 | `src/channel_nudger.cc` | `ChannelNudger::Nudge()` | `mutable_conns`、`avail` 净宽、`rejected_conns` / `stuck_conns` |
| 异步拖动为何出现延迟或丢帧 | `src/async_local_router.cc` | `AsyncLocalRouter::Move()` / `Poll()` / `Run()` | `generation_`、`ready_generation_`、`pending_`、`edits_` |
| 拖动模块时吸附跳变或没触发重布 | `modules/canvas_widgets/canvas_mouse_move.cc` | `CanvasWidget::mouseMoveEvent()` | `drag_kind_`、`dx`/`dy`、`mode_`（`kSync` vs `kAsync`） |
| 松手后 Undo 异常或分轨未收口 | `modules/canvas_widgets/canvas_wiring_heal.cc` | `CanvasWidget::FinishBlockDrag()` | `BoundaryDragConnectors()`、`move_cmd`、`PushEditPayload()` |
| 某图层没画出来或被遮挡 | `modules/canvas_render/src/render_pipeline.cc` | `RenderPipeline::RenderFrame()` | `passes_` 排序后的 `LayerIndex()` 与 `scene.camera` |

## 5. 实战案例：构造最小 L0 复现用例并导出 SVG

假设你在桌面工作台里拖着一个模块绕过障碍物时，发现连线拐角不对劲。**千万不要直接在 GUI 里反复拖鼠标碰运气**——最高效的做法是把涉事的 2–3 个模块矩形和 1–2 条连线抄出来，在 `tests/local_router_routing_test.cc` 里写一个 25 行的纯 L0 最小复现函数（并在 `tests/local_router_test.cc` 临时注册），配合 `ExportRegionToSvg()` 把几何现场导出来看：

```cpp
// 示例：最小 3 块 1 线障碍绕行复现片段（纯 L0，无需 Qt）
void TestReproMinimalDetour() {
  localroute::Config cfg;
  cfg.buffer = 8.0;
  localroute::LocalOrthogonalRouter router(cfg);

  // 起点块 1、终点块 3，以及挡在正中间的障碍块 2
  router.AddBlock({1, {0, 80, 80, 140}, {{1, 1.0, 0.5, localroute::kRight}}});
  router.AddBlock({2, {180, 70, 260, 150}, {}});
  router.AddBlock({3, {360, 80, 440, 140}, {{1, 0.0, 0.5, localroute::kLeft}}});
  router.AddConnector({10, 1, 1, 3, 1});

  router.RouteAllParallel();
  const localroute::Route& r = router.route(10);
  // 导出局部区域 SVG，直接用浏览器打开检查障碍物膨胀框与折线拐点
  router.ExportRegionToSvg("repro_detour.svg", {-40, 0, 480, 220}, {10});
  CHECK(r.status == localroute::Status::kValid);
}
```

这个套路的威力在于：**剥离一切 UI 噪声，1 秒内稳定复现，断点直击 `LocalOrthogonalRouter::SolveOne()`**。将函数放在 `namespace localroute` 中，在 `tests/local_router_test_helpers.h` 补前置声明，然后在 `tests/local_router_test.cc` 的 `kCases[]` 添加 `{"ReproMinimalDetour", localroute::TestReproMinimalDetour},`。重新构建后用 `ctest --test-dir out-Release -N -R "^local[.]ReproMinimalDetour$"` 确认正好一项，再去掉 `-N` 执行。仅新增翻译单元时才需要修改 CMake 的源文件列表。

## 本章小结

- 牢记三套构建策略：纯改算法可关 `LOCALROUTE_BUILD_CANVAS_APP=OFF` 秒编；常规验证用 `Release`；调试千级以上大场景优先用 `RelWithDebInfo`。
- 养成提交前跑完 `ctest --output-on-failure` + `scripts/check_repo_redlines.py` + `clang-format` 的习惯。
- 遇到疑难路由问题，第一时间用 `LocalOrthogonalRouter` + `ExportRegionToSvg()` 降维成纯 L0 最小复现。

## 动手验证

1. 在终端运行 `python3 scripts/check_repo_redlines.py`，确认输出 `REPO_REDLINES_PASS` 及当前扫描的文件总数。
2. 完成一次编译后，执行 `test_unit SpatialGridBasic` 和 `ctest --test-dir <build_dir> -R "^local\.ChannelNudging" --output-on-failure`，观察单个用例与批量正则过滤的输出差异。
3. 尝试启动 `canvas_app --scale 0` 与 `canvas_app --scale -3`，对比空白画布与默认预设场景的加载效果。

## 自测问题

<details>
<summary>1. 为什么在 Windows 下调试 3,000 模块场景时，不建议使用纯 `Debug` 构建？</summary>

纯 `Debug` 构建关闭了内联优化且开启了 STL 调试迭代器检查，导致高频 A* 寻路与空间网格查询比优化构建慢一个数量级。使用 `RelWithDebInfo` 可以在保留调试符号与断点能力的同时，维持接近 `Release` 的路由与排版吞吐。

</details>

<details>
<summary>2. `ctest` 运行 `canvas.visual_golden` 和 `qt.ui_interactions` 时为什么不会弹出桌面窗口？</summary>

`CMakeLists.txt` 为这些测试目标配置了环境变量 `QT_QPA_PLATFORM=offscreen`，Qt 会在无头离屏平台插件下完成渲染和事件驱动，既不抢占桌面焦点，也方便在 CI 环境中无人值守运行。

</details>

<details>
<summary>3. 如果我只修改了 `src/channel_nudger.cc`，怎样用最快速度验证改动没有破坏核心分轨逻辑？</summary>

先增量编译 `test_unit` 目标，然后直接执行 `./out-Release/test_unit ChannelNudgingParallelBundle` 或 `ctest --test-dir out-Release -R "ChannelNudging" --output-on-failure`；确认定向用例通过后，再补跑全量 `ctest` 与 `bench_large_scale` 性能回归。

</details>
