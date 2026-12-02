# HC-teleop-robotic 工程交接与状态账本（HANDOFF.md）

> **维护规则**：本文件是跨会话、跨 AI 的精简事实账本，**普通功能 PR 禁止直接修改本文件**（防止多 AI 并发合并冲突）。若你的改动使其中条目过时，请在 PR 描述的 `**Handoff delta**` 中说明，由维护者按批次更新。
> 深度历史设计见 [`docs/MAIN_HUMANOID_INTEGRATION.md`](docs/MAIN_HUMANOID_INTEGRATION.md) 与 [`docs/hc-control-handoff.md`](docs/hc-control-handoff.md)。

**状态更新日期**：2026-12-02（Phase 1–3 多 AI 工程治理体系全量落地，基于 `main` `cd24a4a`）

---

## 1. 多运行环境与已知踩坑速查

| 环境 | 路径 / 解释器 | 职责与硬性禁忌 |
| :--- | :--- | :--- |
| **系统 ROS 2 Humble** | `/usr/bin/python3`（Python 3.10 + `.deps/`） | 中间件、PyBullet、原生 C++ 扩展与全部主测试。**禁止被 Conda Python 劫持 `PATH`**；NumPy 锁定 `1.x`（`numpy>=1.24,<2`），避免与 OpenCV NumPy 2.x 冲突。 |
| **Pinocchio / CasADi 逆解** | `~/miniconda3/envs/hc-teleop-controller` | `adapters/v23` 100 Hz 逆解。只读自检：`./run_generic_controller.sh --check`。 |
| **LeRobot 异步导出** | `.venv-lerobot`（Python 3.12，`lerobot==0.4.3`） | 停录后异步转码，与主进程隔离。 |
| **上传客户端** | `upload_client/` | 零 ROS 依赖独立包（SQLite WAL + `_crc64.c`）。 |

### 高频工程坑点
- **顶层目录布局锁定**：`tests/test_project_layout.py` 强制禁止根目录出现 `scripts/`、`vendor/`、`robot_configs/`、`adapter/` 等已废弃目录；所有 CI 与辅助脚本统一放在 `tools/`（例如 `tools/ci/`）。
- **ROS 域隔离**：本地或容器内跑 ROS 测试必须同时设置 `ROS_LOCALHOST_ONLY=1` 与独立 `ROS_DOMAIN_ID`（如 `150–231`），严禁触碰局域网真机域（默认 `14`）。
- **C++17 原生扩展 `hpp-fcl` 依赖**：新版 `ros-humble-pinocchio` 默认依赖 `ros-humble-coal`，而 `adapters/core/cpp/collision_guard_cpp.cpp` 使用 `hpp::fcl::MeshLoader`；已在 `adapters/core/cpp/CMakeLists.txt` 显式链接 `hpp-fcl::hpp-fcl`（构建容器需装 `ros-humble-hpp-fcl`）。
- **子模块指针一致性**：`src/humanoid_motion_interfaces` 与 `src/humanoid_motion_server` 属于独立仓库，通过 `.gitmodules` 固定提交；运行控制前用 `/usr/bin/python3 tools/runtime/verify_checkout.py` 校验。
- **内置跟踪机型白名单**：`.gitignore` 仅跟踪 `adapters/robots/{openarmx,x1,x1l,HC_REALMAN}`；不要提交用户导入的临时机型包。
- **核心安全不变量**：
  - `/control/hardware/enabled`（硬件执行门控）与 `/control/teleop/enabled`（VR 输入开关）必须解耦；
  - `/control/motion/permit` 20 Hz / 0.3 s 过期与代际（epoch）变化时必须取消旧会话并拒绝排队旧目标；
  - 多控制源并发、超时或零速度停止时必须清退/阻断旧目标，严禁继续回灌采样位置或重放过期位置命令。

---

## 2. 当前自动化测试与门禁基线（云端 GitHub 免费 Ubuntu Runner 实测全绿）

已通过 [`tests/fixtures/ci-baseline.json`](tests/fixtures/ci-baseline.json) 与 `tools/ci/metric_gate.py` 固化防退化基线：

1. **Fast checks（Ubuntu，无 ROS，`./tools/ci/run_fast_tests.sh`）**：
   - `tools/ci/test_*.py` 门禁自测（`pr_check`、`metric_gate`、`hc_smoke`、`triage_pr`）：21 passed, 0 failed；
   - 前端 `.cjs`（14/17 套件，`node --test` + `jsdom`）：87 passed, 0 failed；
   - `upload_client` 独立零 ROS 测试（4 套件）：68 passed, 0 failed；
   - 纯 Python 核心回归集（96 套件）：805 passed, 0 failed, 1 skipped（`test_hardware_ready_gate.py:29` 历史排除用例）。
2. **ROS 2 isolated & PyBullet smoke（Ubuntu，`ros:humble-ros-base` 容器，`./tools/ci/run_ros_tests.sh`）**：
   - 59 个隔离域 ROS 2 / PyBullet / 媒体套件：594 passed, 0 failed, 7 skipped；
   - 无头 PyBullet 闭环冒烟 `tools/ci/hc_smoke.py --profile x1 --seconds 6`：`99.99 Hz`、`jitter_p99 ~2.3 ms`、`tracking_mae ~0.0006 rad`、`estop_stop ~2.2 ms`、`stale_leak 0`、`collision_blocks 1`、`crashes 0`。
3. **C++17 native extensions build（`ros:humble-ros-base` 容器，`./tools/build_native.sh`）**：
   - 4 组 C++17 目标（`controller_v2_3_ros2_cpp` 与 5 个 `.so`）全部编译并通过独立 `importlib` 加载校验。
4. **PR 治理与多 AI 调度总线**：
   - `PR checks`（`pull_request_target` + `--require-smoke`）、`Auto triage`（`area:*`/`tier:0..3`/`safety-critical`/`needs:*-test`/`merge-check` 状态机）、`Testing feed`（`testing-feed` 分支 `queue.json`）与 `Stale PRs` 自动清理全部就绪。

### 明确不在云端免费 CI 覆盖范围内（由 `Not tested` + `needs:*-test` + Tier 3 人工签核闭环）
- 需要 Conda Python `pinocchio` 的测试（`test_v23_reconstruction.py`、`test_hc_realman_profile.py`）与 `.venv-lerobot` 测试；
- Docker bridge 容器下 DTLS 握手机制受限的 3 个 live WebRTC 套件（`test_camera_webrtc_connection.py`、`test_fec_peer.py`、`test_platform_gateway_video.py`）与 GStreamer `gi` 测试（`test_rtp_fec.py`）；
- 私有 Motion 子模块 colcon 构建；
- 真机硬件（X1 / X1L / OpenArmX / RealMan）、Jetson NVENC、PICO VR 实机、Windows 客户端打包。

---

## 3. 已知主干历史失败项（Pre-existing Failures，待专项修复）

下列测试在建立工程治理基线前即在 `main` 上失败，**未纳入 CI 门禁，也未做假跳过**，修完后逐一移入对应清单：

- **前端 `.cjs`（3 个）**：`tests/test_platform_connection_errors.cjs`、`tests/test_platform_frontend.cjs`、`tests/test_profile_middleware_frontend.cjs`。
- **纯 Python / ROS 套件（代表项）**：`tests/test_background_process.py`、`tests/test_branch_integration.py`、`tests/test_config.py`、`tests/test_dataset_topics.py`、`tests/test_head_planar_velocity.py`、`tests/test_heartbeat_and_idle_opt.py`、`tests/test_ik_posture_preference.py`、`tests/test_intervention_ros.py`、`tests/test_intervention_urdf_sim.py`、`tests/test_measured_arm_hold.py`、`tests/test_platform_enroll.py`、`tests/test_platform_task_recording.py`、`tests/test_profile_middleware_config.py`、`tests/test_robot_profile_api.py`。
- **上传客户端历史/外部支架用例（6 个）**：`upload_client/tests/{test_client,test_handoff_artifacts,test_hc_artifacts,test_isolation,test_multipart_stress,test_web_hook}.py`。

---

## 4. 下一步建议（运维收尾与演进）

1. 在 [`.github/CODEOWNERS`](.github/CODEOWNERS) 中填入实际维护者/团队 GitHub 账号并取消注释；如需将 Tier 3 维护者名单收紧到特定个人，可在仓库 `Settings → Secrets and variables → Actions → Variables` 设置 `HC_SAFETY_MAINTAINERS`（未设置时默认认可 `OWNER`/`MEMBER`/`COLLABORATOR`）。
2. 在 GitHub 仓库 `Settings → Branches / Rulesets` 中把 `Fast checks (Ubuntu, no ROS)`、`ROS 2 isolated & PyBullet smoke (Ubuntu, Humble)`、`PR description` 设为 `main` 必过检查，并启用 `Require review from Code Owners`。
3. 按专项小 PR 逐个清零第 3 节的历史失败测试，并同步上调 `tests/fixtures/ci-baseline.json`。
