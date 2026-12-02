# PR 分级测试与 `merge-check` 复核手册（TESTING.md）

本手册面向被指派验收、测试或评审 PR 的协作者与 AI 验证代理（例如 `"test #123"`）。
目标是将每一次验证转化为**结构化、机器可解析、带明确合并裁决（verdict）的复核记录**，让维护者无需从杂乱日志中猜测一个 PR 是否安全可合。

---

## 1. 选单与认领（防多个验证者重复劳动）

1. 在动手复核前，先确认目标 PR：
   - 非 Draft 状态；
   - 与 `origin/main` 无合并冲突；
   - `CI` 与 `PR checks` 均已通过（绿灯）。
   - 也可直接拉取由 `.github/workflows/testing-feed.yml` 自动维护的机器可读待验队列（已过滤掉 Draft、冲突、CI/PR 检查未绿或已达标 `ready-to-merge` 的 PR，按 `safety-critical` > `checks-disagree` > `needs-human-safety-signoff` 优先排序）：
     `https://raw.githubusercontent.com/HCEmbodiedIntelligence/HC-teleop-robotic/testing-feed/queue.json`
2. 如需执行完整 `merge-check`，先检查当前 `head` commit 是否已有 2 个有效认领/复核（已有 2 个时，仅当出现意见分歧或需要补齐未覆盖硬件环境如真机/Jetson/Windows 时才介入）。
3. 在**该 PR 下**发布认领评论（首行固定英文协议，6 小时后自动过期；完成后直接编辑该评论为正式 `merge-check` 报告）：

```text
merge-check claim
head: <full PR head commit SHA>
```

---

## 2. 按改动路径选择验证等级（Tier 0–3）

**不要把每个小 PR 都跑成全套重型测试，也绝不能让高危控制 PR 只跑轻量单测。** 始终按“改动文件触及的最高等级”执行：

| Tier | 触及路径范围 | 必须完成的验证 | 合并签核要求 |
| :--- | :--- | :--- | :--- |
| **Tier 0** | `docs/`、`*.md`、`.github/`、`tools/ci/`、纯测试文件、纯前端文案/样式 | 全 diff 审读 + `./tools/ci/run_fast_tests.sh`（语法、`bash -n`、`.cjs`、`scripts/ci` 自测）+ 改动到的单测 | 1–2 次独立 `safe to merge` |
| **Tier 1** | `upload_client/`、`middleware/core/config.py`、Profile 导入解析、非控制 Web API、离线诊断工具、`windows_client/` 纯逻辑 | 独立 `git worktree` clean merge 到 `origin/main` + 全 diff 审读 + `./tools/ci/run_fast_tests.sh` + 对应模块 pytest / `.cjs` | 2 次独立 `safe to merge` |
| **Tier 2** | `middleware/core/{media,recording,robot,uploads}/`、`simulation/`、`tools/camera/`、非控制 C++ 扩展（`_rtp_fec_cpp` / `_recording_cdr_cpp`）、`adapters/robots/*` | Tier 1 全部项 + 隔离域 ROS 2 pytest（`ROS_LOCALHOST_ONLY=1`）+（改动 C++ 时）`./tools/build_native.sh` +（Phase 2 起）`hc-smoke v1` 无头 PyBullet `main` vs `PR` 对比 | 2 次独立 `safe to merge`（如涉 Jetson/Windows 需注明硬件盲区） |
| **Tier 3（安全关键）** | `middleware/core/control/`、`adapters/core/`、`adapters/v23/`、`interfaces/hardware_interface_v2.yaml`、`run.sh`、`src/humanoid_motion_*` | Tier 2 全部项 + DAgger/控制边界测试 + 安全不变量逐条核查（见第 4 节）+ 离线日志/MCAP 指标检查 | **至少包含 1 位人类维护者的 `safe to merge` 安全终审**；涉及真机路径须注明 `needs:real-robot-test` 或附台架实测 |

---

## 3. 隔离工作区本地验证步骤

**严禁修改本地 `main`、严禁在脏工作区或过期基线上验证 PR。** 始终用临时 detached `git worktree` 模拟真实合并结果：

```bash
git fetch origin
git worktree add ../wt-check-<PR> --detach origin/main
cd ../wt-check-<PR>
git fetch origin pull/<PR>/head:pr-<PR>
git merge --no-edit pr-<PR>             # 验证能否与最新 main 干净合并
git diff --check origin/main..HEAD      # 检查冲突标记与尾随空白

# 1) 所有 Tier 必跑的快速验证（使用系统 Python 3.10，禁止被 Conda 劫持）
./tools/ci/run_fast_tests.sh

# 2) Tier 2/3：运行完整隔离域 ROS 2 + PyBullet 回归套件与 hc-smoke v1 冒烟
./tools/ci/run_ros_tests.sh
source /opt/ros/humble/setup.bash
PYTHONPATH="$PWD:$PWD/upload_client:$PWD/.deps${PYTHONPATH:+:$PYTHONPATH}" \
  /usr/bin/python3 tools/ci/hc_smoke.py --profile x1 --seconds 6 --json-out /tmp/hc-smoke-x1.json
/usr/bin/python3 tools/ci/metric_gate.py smoke --json /tmp/hc-smoke-x1.json

# 3) 若改动了 C++ 扩展（adapters/**/cpp 或 middleware/**/cpp）
./tools/build_native.sh

# 4) 若改动了子模块指针
/usr/bin/python3 tools/runtime/verify_checkout.py
```

验证完毕后务必清理临时工作区与分支：

```bash
cd -
git worktree remove ../wt-check-<PR>
git branch -D pr-<PR>
```

---

## 4. 全 Diff 审查与安全检查清单

在给出 `verdict: safe to merge` 前，必须通读 `git diff origin/main..pr-<PR>`：

- **范围与体积**：是否遵守单 PR 单目标（净改动 ≤ ~400 行，或 >800 行已给出充分 `Why not split` 理由）？有无夹带顺手格式化或无关改动？
- **测试真实性**：新增测试是否真的能拦截该 Bug？有无通过 `skip`、放宽断言、mock 掉核心逻辑来造假？
- **安全不变量（Tier 2/3 必查）**：
  - ROS 测试与默认仿真模式是否保持 `ROS_LOCALHOST_ONLY=1` 隔离？
  - `/control/hardware/enabled` 与 `/control/teleop/enabled` 是否严格分离？
  - 切源、停止、超时、`permit` 代际变化时，是否彻底阻断旧命令并清空待发目标（绝不重放过期指令或零速回灌旧位姿）？
  - 是否破坏 `interfaces/hardware_interface_v2.yaml` 对外部硬件仓的向后兼容性？
- **文件与凭据**：有无混入 `.mcap`/`.mp4`/`.so`/大二进制/明文令牌，或擅自改写 `HANDOFF.md`？

---

## 5. 标准机读 `merge-check` 报告格式

自动化分诊脚本（Phase 3 `tools/ci/triage_pr.py`）解析首行 `merge-check`、`head:` SHA 与 `verdict:` 行。**请严格保持英文键名与裁决前缀**（内容可用中文或英文简洁陈述，**禁止只贴原始计数不下结论**）：

```text
merge-check
base: <full origin/main commit SHA you merged into>
head: <full PR head commit SHA>
tier: Tier 0 | Tier 1 | Tier 2 | Tier 3
merge: clean | conflicts
tests: <exact command(s)> -> N passed, N failed, M skipped (SKIPPED reasons: <none or details>)
safety_review: <concrete findings in the full diff, most serious first; write "none" only after reading the entire diff; explicitly list untested hardware such as real robot / Jetson / PICO VR / Windows>
smoke: <hc-smoke v1 comparison result, or "n/a (Tier 0/1)" / "not run (reason)">
verdict: safe to merge | not yet: <specific blocker or missing evidence>
env / tool and model: <OS, Python, ROS 2, hardware> / <manual, or exact tool and model name>
```

### 裁决纪律（Verdict discipline）
- 仅当合并干净、对应 Tier 的测试无新增失败、已通读全 diff 且无未解决严重隐患、证据匹配 Tier 时，才能写 `verdict: safe to merge`。
- 只要存在任何阻断项（测试失败、安全不变量风险、测试覆盖缺失、范围失控、未声明的硬件盲区、缺失或退化的回归对比），一律写 `verdict: not yet: <具体原因>`。
- **一票否决**：只要存在任一未解决的严重问题或实测退化，无论有多少其他 `safe to merge`，都不得合并。
- **严禁捏造**：绝不伪造测试计数、命令输出或 `hc-smoke v1` 数据；未实际运行的环境必须如实记录。
- **AI 代理约束**：除非用户在当前会话明确指令发布到 GitHub，否则只将填写完整的 `merge-check` 块打印给用户审阅后再由用户发布。
