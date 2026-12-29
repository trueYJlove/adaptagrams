# Local Orthogonal Router 仓库工程约束（AGENTS.md）

本文件为 `local_orthogonal_router` 仓库的长期维护铁律，所有人工维护与 AI Coding Agent 在本仓库开发时均须严格遵守：

0. **第一性原理与协作准则**
   - 第一性原理是我们企业的核心价值观，请以它为准来思考。你不能总是假设我很清楚自己想要什么、该怎么得到。请保持审慎，从原始需求和问题出发——如果动机或目标不清晰，停下来和我讨论，不要替我补全假设；如果目标清晰、但路径不是最短的那条，直接告诉我，并给出更好的办法。

1. **文档唯一权威分工**
   - [README.md](README.md) 仅维护项目简介、仓库目录结构、环境要求与快速构建/运行入口，禁止堆砌详细设计或阶段性报告。
   - [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) 为系统架构、模块依赖 DAG、核心路由/排版算法原理、线程模型、公开 C++ API、配置总览与性能基线的**唯一权威文档**。
   - [docs/specs/](docs/specs/) 为品牌中性、与真实源码 1:1 对齐的**功能行为规格**目录（如 `canvas_ui_spec.md`），记录交互状态机、快捷键真值表、渲染/算法契约及外置校准映射，作为各子系统的长期设计依据。
   - [docs/adr/](docs/adr/) 为轻量级**架构决策记录（ADR）**目录（如 `0001-*.md`），记录关键技术选型、被否决替代路线及重大行为调整，防止后续反复推翻已拍板决策。
   - [docs/guide/](docs/guide/) 为面向新人工程师的**中文渐进式上手指南**目录（入口为 [docs/guide/00_index.md](docs/guide/00_index.md)），侧重问题动机、端到端数据流、核心不变式、动手验证与 100% 源码文件索引，与权威规格互补而不重复抄写参数字典。

2. **架构与规格文档同步更新规则**
   - 凡修改 `include/localroute/` 公开接口、`localroute::Config` 配置字段、核心布线/排版算法（`src/`），或画布分层模块（`modules/canvas_*`、`apps/canvas_app/`）的核心交互与渲染能力，**必须在所有测试与验收通过后同步更新 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) 及对应的 `docs/specs/<feature>_spec.md`**；涉及重大架构选型或行为口径变更时，须补充或更新 `docs/adr/`；若新增/删除/重命名源码文件或改动核心数据流与扩展入口，须同步更新 [docs/guide/](docs/guide/) 对应章节与 `docs/guide/18_file_index.md`，再执行最终 Git 提交。

3. **原始调研资料与一次性过程文档隔离**
   - 外部竞品调研原稿、原始截图与多 Agent 草稿归属主干外部参考（可放于本地 `.gitignore` 忽略的 `research/` 目录），**严禁直接提交进 `docs/`**，须经品牌中性化与源码核验后提炼入 `docs/specs/` 与 `docs/adr/`。
   - `phase*_plan.md`、`*_plan.md`、`*_review.md`、`*_results.md` 等均属一次性过程方案或评审记录，**禁止长期残留主干**。相关内容验收并合入正式文档后，提交前须将其删除（并已由 `.gitignore` 拦截误提交）。

4. **技术栈与编码红线**
   - 核心静态库 `local_router` 保持**纯 C++17、零第三方依赖**（仅依赖标准库与 `Threads::Threads`）。
   - 代码命名、文件命名（`snake_case.h` / `snake_case.cc`）与排版严格遵循 **Google C++ Style Guide**（仓库根目录已配置 `.clang-format`）。
   - **源码注释规范**：新增或重构复杂逻辑时，使用**简洁中文**补充「为什么这样做（Why）、隐含不变量、前置条件/回滚语义与算法阶段路标」；严禁逐行翻译代码、严禁硬编码易过期的数量统计。不同函数/区块可与既有英文注释共存，但**单个注释块内语言必须唯一，严禁在同一注释块内堆叠重复的中英文**（补充既有英文注释块时须整块合并改写为单一完整的中文注释）；所有新增注释须通过 `scripts/check_format.py` 与 `scripts/check_repo_redlines.py`。
   - 任何提交合入前，Debug 与 Release 全量单元测试必须 **100% PASS**，核心改动需通过 `bench_large_scale` 性能回归验证，且所有入库源码、配置与正式文档须通过 `scripts/check_repo_redlines.py`（Qt 5.12.11 禁用 API、品牌中性化、L0–L4 生产依赖 DAG 与生产/测试边界检查）零告警；CI 门禁同时执行 `scripts/check_format.py`（`clang-format 18.1.4`）、`scripts/check_complexity.py`（`lizard 1.26.1`，生产 C++ 新增函数 `CCN <= 50` 棘轮）、`-DLOCALROUTE_WERROR=ON`、Linux Sanitizers（`ASan+UBSan` / `TSan`）与 Windows Qt 5.12.11 双配置发版检查 `scripts/check_windows_release.py`。
