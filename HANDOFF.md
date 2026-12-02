# HC-teleop-robotic 工程交接与状态账本（HANDOFF.md）

> **维护规则**：本文件是跨会话、跨 AI 的精简事实账本，**普通功能 PR 禁止直接修改本文件**（防止多 AI 并发合并冲突）。若你的改动使其中条目过时，请在 PR 描述的 `**Handoff delta**` 中说明，由维护者按批次更新。
> 深度历史设计见 [`docs/MAIN_HUMANOID_INTEGRATION.md`](docs/MAIN_HUMANOID_INTEGRATION.md) 与 [`docs/hc-control-handoff.md`](docs/hc-control-handoff.md)。

**状态更新日期**：2026-12-02（Phase 1 工程治理基线，基于 `main` `7fb34b7`）

---

## 1. 多运行环境与已知踩坑速查

| 环境 | 路径 / 解释器 | 职责与硬性禁忌 |
| :--- | :--- | :--- |
| **系统 ROS 2 Humble** | `/usr/bin/python3`（Python 3.10 + `.deps/`） | 中间件、PyBullet、原生 C++ 扩展与全部主测试。**禁止被 Conda Python 劫持 `PATH`**；NumPy 锁定 `1.x`（`numpy>=1.24,<2`），避免与 OpenCV NumPy 2.x 冲突。 |
| **Pinocchio / CasADi 逆解** | `~/miniconda3/envs/hc-teleop-controller` | `adapters/v23` 100 Hz 逆解。只读自检：`./run_generic_controller.sh --check`。 |
| **LeRobot 异步导出** | `.venv-lerobot`（Python 3.12，`lerobot==0.4.3`） | 停录后异步转码，与主进程隔离。 |
| **上传客户端** | `upload_client/` | 零 ROS 依赖独立包（SQLite WAL + `_crc64.c`）。 |

### 高频工程坑点
- **顶层目录布局锁定**：`tests/test_project_layout.py` 强制禁止根目录出现 `scripts/`、`vendor/`、`robot_configs/`、`adapter/` 等已废弃目录；所有 CI 与辅助脚本必须放在 `tools/`（例如 `tools/ci/`）。
- **ROS 域隔离**：本地或容器内跑 ROS 测试必须同时设置 `ROS_LOCALHOST_ONLY=1` 与独立 `ROS_DOMAIN_ID`（如 `231`），严禁触碰局域网真机域（默认 `14`）。
- **子模块指针一致性**：`src/humanoid_motion_interfaces` 与 `src/humanoid_motion_server` 属于独立仓库，通过 `.gitmodules` 固定提交；运行控制前用 `/usr/bin/python3 tools/runtime/verify_checkout.py` 校验。
- **内置跟踪机型白名单**：`.gitignore` 仅跟踪 `adapters/robots/{openarmx,x1,x1l,HC_REALMAN}`；不要提交用户导入的临时机型包。
- **核心安全不变量**：
  - `/control/hardware/enabled`（硬件执行门控）与 `/control/teleop/enabled`（VR 输入开关）必须解耦；
  - `/control/motion/permit` 20 Hz / 0.3 s 过期与代际（epoch）变化时必须取消旧会话并拒绝排队旧目标；
  - 多控制源并发、超时或零速度停止时必须清退/阻断旧目标，严禁继续回灌采样位置或重放过期位置命令。

---

## 2. 当前自动化测试基线（实测，未含 ROS 2）

通过 `./tools/ci/run_fast_tests.sh` 在无 ROS 环境下可稳定复现的 Phase 1 快速基线（总计 **974 passed, 0 failed, 1 skipped**）：
- **CI 门禁自测（`tools/ci/test_*.py`）**：8 passed, 0 failed；
- **前端 Node 内置测试（`tools/ci/fast_cjs_tests.txt`）**：14/17 `.cjs` 套件，87 passed, 0 failed；
- **上传客户端独立测试（`tools/ci/fast_upload_tests.txt`）**：4 套件，68 passed, 0 failed（不依赖旧外部 G0 wheelhouse 支架）；
- **核心纯 Python 回归集（`tools/ci/fast_python_tests.txt`）**：97 套件，811 passed, 0 failed, 1 skipped（`test_hardware_ready_gate.py:29` 明确排除历史 `HC_X1` 平滑器用例）。

### 明确不在 Phase 1 快速 CI 覆盖范围内（由 Phase 2/3 承接）
- 72 个 `rclpy` ROS 2 集成测试与 18 个 `pybullet` 仿真测试（Phase 2 `ros:humble-ros-base` 容器 CI 承接）；
- 9 个 `aiortc` / `av` WebRTC 媒体测试与 `test_rtp_fec.py`（依赖 `aiortc`/`av`/`gi`）；
- C++17 原生扩展编译（`tools/build_native.sh`）与 Motion 子模块 colcon 构建；
- 真机硬件（X1 / X1L / OpenArmX / RealMan）、Jetson NVENC、PICO VR 实机与 `windows_client` 打包。

---

## 3. 已知主干历史失败项（Pre-existing Failures，待专项修复）

下列测试在引入 Phase 1 工程治理前即在 `main`（`7fb34b7`）上失败，**未纳入 `fast_*_tests.txt` 门禁，也未做假跳过**，留待专项 PR 修复后逐一移入 CI 清单：

- **前端 `.cjs`（3 个）**：
  - `tests/test_platform_connection_errors.cjs`
  - `tests/test_platform_frontend.cjs`
  - `tests/test_profile_middleware_frontend.cjs`
- **纯 Python（8 个）**：
  - `tests/test_background_process.py`（批量并发运行时 `test_child_exits_if_middleware_parent_dies` 时序不稳定）
  - `tests/test_branch_integration.py`
  - `tests/test_config.py`
  - `tests/test_platform_enroll.py`
  - `tests/test_platform_task_recording.py`
  - `tests/test_profile_middleware_config.py`
  - `tests/test_replay_safety.py`
  - `tests/test_robot_profile_api.py`
- **上传客户端历史/外部支架用例（6 个）**：`upload_client/tests/{test_client,test_handoff_artifacts,test_hc_artifacts,test_isolation,test_multipart_stress,test_web_hook}.py`。

---

## 4. 工程治理推进路线（Next Steps）

1. **Phase 1（当前）**：治理文档（`AGENTS.md`、`CLAUDE.md`、`CONTRIBUTING.md`、`TESTING.md`、`HANDOFF.md`）、PR 模板、零信任 `pr-check.yml` + `tools/ci/pr_check.py`、以及免费 Ubuntu `ci.yml` 快速层。
2. **Phase 2（下一步）**：在免费 `ubuntu-latest` 上增加 `container: ros:humble-ros-base` CI Job（跑 72 个隔离 ROS + PyBullet 测试 + C++17 原生编译检查），落地无头仿真定量回归脚本 `tools/ci/hc_smoke.py`（`hc-smoke v1`）并在 `pr-check.yml` 开启 `--require-smoke` 与 `tools/ci/metric_gate.py`。
3. **Phase 3**：落地 `auto-triage.yml` + `tools/ci/triage_pr.py`（路径打标 + `merge-check` 双签状态机 + Tier 3 维护者强制签核）、`testing-feed.yml`（`queue.json` 验收队列）、`stale.yml` 与 `.github/CODEOWNERS`。
