# AI 编码代理开发契约（AGENTS.md）

本文件面向在本仓库中协作开发、排障或评审 PR 的所有 AI 编码代理（Claude Code、Codex、Cursor、Copilot、Antigravity 等）。
完整贡献规范见 [`CONTRIBUTING.md`](CONTRIBUTING.md)，PR 分级验收与 `merge-check` 协议见 [`TESTING.md`](TESTING.md)。开始任何修改前必须先阅读三者。

---

## 1. 项目概览与单一真相源

`HC-teleop-robotic` 是与具体机器人硬件解耦的**双臂 / 人形机器人遥操作、PyBullet 仿真、多模态录制与 DAgger 接管软件栈**，核心采用多进程硬隔离架构（控制仲裁、相机 WebRTC、MCAP 录制、LeRobot 转码、100 Hz 逆解分别拆进程运行）。

- 系统架构与快速启动：[`README.md`](README.md)
- 外部真机驱动 ROS 2 契约：[`interfaces/hardware_interface_v2.yaml`](interfaces/hardware_interface_v2.yaml)
- 对外统一控制与订阅 API：[`docs/ROBOT_PUBLIC_API.md`](docs/ROBOT_PUBLIC_API.md)
- 当前状态、实测基线、环境坑点与优先级：[`HANDOFF.md`](HANDOFF.md)（按需检索，勿在功能 PR 中直接改写）
- 分支整合与子模块范围：[`docs/MAIN_HUMANOID_INTEGRATION.md`](docs/MAIN_HUMANOID_INTEGRATION.md)
- PR 分级验证与复核协议：[`TESTING.md`](TESTING.md)

---

## 2. 运行环境、构建与测试铁律

本仓库存在 **4 套严格隔离的运行环境**，切勿混用解释器：

1. **主运行时与 ROS 2 Humble（默认）**：必须使用系统 `/usr/bin/python3`（Python 3.10 + 局部 `.deps/`，NumPy 1.x）。**严禁让 Conda Python 劫持 `PATH` 导致 ROS 2 / C++ ABI 冲突。**
2. **Pinocchio + CasADi 逆解环境**：独立 Conda 环境（`~/miniconda3/envs/hc-teleop-controller`），通过 `./run_generic_controller.sh --check` 只读自检。
3. **LeRobot 异步导出环境**：独立 Python 3.12 虚拟环境 `.venv-lerobot`（`lerobot==0.4.3`）。
4. **独立上传客户端（`upload_client/`）**：零 ROS 依赖包，严禁引入 `rclpy` 等 ROS 依赖。

### 常用验证命令

```bash
# Phase 1 快速检查（语法 + shell + 前端 .cjs + CI 门禁自测 + 纯 Python 核心单测 + metric_gate，无需 ROS）
./tools/ci/run_fast_tests.sh

# Phase 2 隔离域 ROS 2 + PyBullet 集成测试（自动每文件独立 ROS_DOMAIN_ID + ROS_LOCALHOST_ONLY=1 + metric_gate）
./tools/ci/run_ros_tests.sh

# Phase 2 无头 PyBullet 仿真定量冒烟回归（改动控制/仿真/接口路径时分别在 main 与 PR head 上运行）
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD:$PWD/upload_client:$PWD/.deps${PYTHONPATH:+:$PYTHONPATH}" \
  /usr/bin/python3 tools/ci/hc_smoke.py --profile x1 --seconds 6

# C++17 原生扩展编译（修改 adapters/**/cpp 或 middleware/**/cpp 时必跑）
./tools/build_native.sh

# 只读校验 Motion 子模块指针与工作区一致性
/usr/bin/python3 tools/runtime/verify_checkout.py
```

- **跳过项不等于覆盖率**：`skipped` 的测试（例如缺少 ROS 2、Pinocchio、LeRobot、真机硬件或 `HC_PLATFORM_SOURCE`）必须在报告中如实列出，**禁止把 skipped 计入已验证覆盖**。
- **未运行就明说**：在无 ROS / 无真机 / 无 Jetson / 无 Windows 环境下无法执行的验证，必须在 PR 的 `**Not tested**` 中如实声明。

---

## 3. 核心开发规则

### 3.1 范围控制与并发防撞车
- **开工前先查重**：修改前先检索现有 Open PR / Issue（如 `gh pr list --search "<keywords>"`），若已有进行中的 PR，先告知用户而非重复造轮子。
- **只做要求的事，绝不顺手扩scope**：禁止顺手重命名、重排导入、大面积改写注释、顺手升级依赖，或对整个历史文件跑格式化工具（仅格式化自己改动的代码行）。发现无关问题记录并提醒用户，不要夹带进当前 PR。
- **单 PR 粒度**：每个 PR 只解决一个逻辑问题，非测试/非生成代码净改动控制在 **≤ ~400 行**。超过 ~800 行必须在 PR 描述中补充 `**Why not split**` 说明理由；大任务写代码前先向用户提出拆分方案（推荐顺序：无行为变化准备 → 门控/未启用新逻辑与测试 → 开启启用 → 诊断与配置），采用 Stacked PR（描述顶部写 `Stacked on #N`）。
- **跨仓库契约提醒**：若改动 [`interfaces/hardware_interface_v2.yaml`](interfaces/hardware_interface_v2.yaml) 或 `adapters/robots/*`，必须在 PR 描述中明确说明对外部真机硬件仓（如 `HC_X1`）的兼容性影响。
- **文档更新边界**：用户可见行为或接口变化同步更新 [`README.md`](README.md) 或对应 `docs/*.md`；**禁止在功能 PR 中改写 [`HANDOFF.md`](HANDOFF.md)**，若改动使其中结论过期，在 PR 描述的 `**Handoff delta**` 中指出即可。
- **目录布局红线**：受 `tests/test_project_layout.py` 强制约束，**禁止在根目录新建 `scripts/`、`vendor/`、`robot_configs/`、`adapter/` 等已废弃顶层目录**，所有 CI 与辅助脚本统一放在 `tools/`（如 `tools/ci/`）。

### 3.2 提交规范
- **仅在用户明确要求时执行 `git commit`**。
- 主题行使用英文：`<area>: <what the change does>`（≤ 72 字符），例如 `control: reject stale permit epoch after source switch`。
- 允许的 `<area>`：`control`、`v23`、`motion`、`media`、`recording`、`profiles`、`sim`、`upload`、`windows`、`interfaces`、`frontend`、`tools`、`tests`、`ci`、`docs`。
- 正文写清根因、关键不变量与实测结果；每个 commit 保持独立可测以支持 `git bisect`；提审前压缩 `wip`/`fixup` 提交。
- 建议在提交 trailer 附加 `Assisted-by: <tool> (<exact model>)`（可选），但在 PR 描述 `**AI use**` 中**必填**。

### 3.3 测试纪律
- 修复 Bug 必须附带“修复前失败、修复后通过”的回归测试；新增逻辑必须附带单元测试或隔离集成测试（纯文档、日志文案、纯重命名除外）。
- **禁止**通过 `pytest.mark.skip`、删除用例、放宽断言阈值来“让测试变绿”。
- **先跑再报**：汇报结果必须包含真实执行的精确命令及 `passed / failed / skipped` 计数。

### 3.4 物理安全与硬红线（Never）
1. **严禁不隔离 ROS 域运行测试**：所有自动化或本地 ROS 测试必须设置 `ROS_LOCALHOST_ONLY=1` 与独立 `ROS_DOMAIN_ID`，防止误向局域网真机发指令。
2. **严禁破坏控制安全不变量**：
   - 不得混淆 `/control/hardware/enabled`（硬件执行门控）与 `/control/teleop/enabled`（VR 输入开关）；
   - 不得削弱 `/control/motion/permit` 限时过期与代际（epoch）校验；
   - 不得绕过看门狗超时止动、软件急停 `/control/emergency_stop`、复位握手 `SolverRearmGate` 或自碰撞守卫；
   - 零速度停止、切源或超时路径必须停止输出/清退过期指令，**严禁继续向底层队列回灌采样位置或重放过期位置目标**。
3. **严禁提交禁止文件与凭据**：不得提交录制数据（`.mcap`、`.bag`、`.mp4`、`.avi`、`.mkv`、`.parquet`）、编译产物（`.so`、`.dll`、`.exe`）、归档压缩包（`.zip`、`.tar.gz`）、密钥/证书（`.pem`、`.key`）或明文访问令牌；未经明确授权不得向 `adapters/robots/` 提交内置机型（`openarmx`、`x1`、`x1l`、`HC_REALMAN`）以外的用户配置包。
4. **严禁随意修改子模块指针**：`src/humanoid_motion_interfaces` 与 `src/humanoid_motion_server` 源码应在各自仓库修改后再更新本仓指针，禁止在普通 PR 中夹带未验证的子模块指针变化或脏子模块状态。
5. **严禁越权外部操作**：除非用户在当前会话明确指令，**绝不执行** `git push`、创建/更新 PR、或在 GitHub 发布 Issue / Comment / Review。
6. **严禁编造证据**：不得手写或篡改测试计数、`hc-smoke v1` 回归块或 `merge-check` 报告。

---

## 4. PR 描述与 AI 披露要求

严格按 [`.github/pull_request_template.md`](.github/pull_request_template.md) 填写，所有英文粗体标题供 `tools/ci/pr_check.py` 机读校验，**不可删除或保留占位符**。

- 在 `**AI use**` 中**必须写明精确工具名与模型名**（例如 `Antigravity / Gemini 4 Neon` 或 `Claude Code / Claude Opus 4`）以及 AI 实际承担的工作；不知道精确型号就明确写“unknown”，禁止猜测。
- 本仓库当前采取“实名披露 + 严格门禁与人工复核”策略（不预设小模型黑名单，但在 `tools/ci/pr_check.py` 保留可按需启用的 `BANNED_MODELS` 开关）。

---

## 5. 评审或验证他人 PR

当用户要求你验证或 `merge-check` 某个 PR（如 `"test #123"`）时：

1. 阅读 [`TESTING.md`](TESTING.md)，按改动文件判定 **Tier 0–3** 风险等级；
2. 在独立临时 `git worktree` 中将 PR 合并到最新 `origin/main` 后测试（严禁在脏树或过期基线上验证）；
3. 执行对应 Tier 的全部验证命令并通读**完整 diff**（重点审查范围、并发与安全不变量、测试真实覆盖）；
4. 按 [`TESTING.md`](TESTING.md) 中的精确英文协议格式输出 `merge-check` 块与清晰裁决（`verdict: safe to merge` 或 `verdict: not yet: <reason>`），**Tier 3 高危改动必须注明需人类维护者安全终审**；
5. 除非用户在本次会话明确要求发布，否则只在终端输出报告供用户审核，不要自行发到 GitHub。
