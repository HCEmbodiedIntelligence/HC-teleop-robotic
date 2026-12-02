# 贡献指南（CONTRIBUTING.md）

欢迎为 `HC-teleop-robotic` 贡献代码。本仓库服务于真实双臂 / 人形机器人遥操作与数据采集，且面向大量 AI 辅助并发开发场景，因此所有规则只为一个目标：

> **让每一个 PR 审查成本低到 1 分钟、验证证据可复现、真机安全边界不可突破。**

无论代码由人类手写还是 AI 辅助生成，适用完全相同的准入标准。不符合准入要求的 PR 会被 CI 拦截，或在不做深度审查的情况下被退回/关闭。

---

## 1. PR 合并准入清单（What a PR needs to be merged）

1. **必填自动检查全绿**：
   - `CI`（GitHub 免费 Ubuntu Runner 快速检查；Phase 2 起增加隔离 ROS 2 Humble 容器集成测试）；
   - `PR checks`（基于 `pull_request_target` 运行主干分支上的 `tools/ci/pr_check.py`，校验模板必填章节、占位符、文件红线、PR 体积、子模块声明及回归块）。
2. **完整的安全影响与真实测试证据**：
   - 在 `**Safety & Blast Radius**` 中说明是否触及控制输出、权限仲裁、急停/自碰撞、真机 ROS 域或外部硬件契约；
   - 在 `**Tested**` 中给出精确运行环境、命令与真实的 `passed / failed / skipped` 计数（`skipped` 不算覆盖）；
   - 在 `**Not tested**` 中诚实列出未验证的硬件或环境（例如真机 X1/OpenArmX/RealMan、Jetson NVENC、PICO VR 实机、Windows 客户端）。
3. **运行时/控制改动的定量回归（Phase 2 强制）**：
   - 修改控制/仿真/契约核心路径时，需附带 `tools/ci/hc_smoke.py` 在 `main` 祖先提交与 PR `head` 提交（无未提交改动）上产出的两份 `hc-smoke v1` 回归块；每次 push 需重跑。
   - 若仅修改测试代码却触及核心目录，维护者审查后可加贴 `test-only` 标签豁免当次修订的冒烟校验（推送新 commit 后需重新审查并重贴）。
4. **无禁止文件与敏感数据**：
   - 严禁提交 `.mcap`、`.bag`、`.mp4`、`.avi`、`.mkv`、`.parquet`、`.so`、`.dll`、`.exe`、`.zip`、`.tar.gz`、`.pem`、`.key`、明文凭据，或白名单以外的大于 1 MB 的二进制文件；
   - 白名单仅限内置机型模型（`adapters/robots/{openarmx,x1,x1l,HC_REALMAN}/meshes/**/*.stl`）与 ≤ 1 MB 的合成测试固件（`tests/fixtures/`）。
5. **可干净合入且粒度受控**：
   - 无合并冲突（使用 `git rebase origin/main` 更新分支，禁止反向 `git merge main`）；
   - 非测试/非生成代码净改动目标 **≤ ~400 行**；超过 **~800 行**必须在 PR 中补充 `**Why not split**` 说明不可拆分的理由。
6. **高危路径的人工安全终审（Tier 3）**：
   - 触及 `middleware/core/control/`、`adapters/core/`、`adapters/v23/`、`interfaces/hardware_interface_v2.yaml`、`run.sh` 或 `src/humanoid_motion_*` 的 PR，**必须至少获得 1 位人类维护者的安全审查签核**，禁止仅靠 AI 互相评审合入。

> 任何伪造测试输出、篡改计数或未实际运行却宣称通过的行为，将直接关闭 PR。

---

## 2. 开始开发之前

1. **先查重**：搜索已有 Open PR 与 Issue，避免多个开发者或 AI 同时改同一模块。
2. **较大改动先对齐方案**：超过小修范围的改动，先在 Issue 中用 3–5 句话说明目标、涉及模块与安全边界，确认方向一致后再写代码。
3. **一件事一个 PR**：排查过程中顺带发现的另一个 Bug 或重构想法，另开独立 PR。

---

## 3. 小步 PR 与拆分方法

AI 可以在一小时内生成 2,000 行代码，但没有任何审查者能在一小时内安全审完 2,000 行机器人控制代码。请主动拆分：

1. **无行为变化准备**：提取辅助函数、拆分文件、调整类型定义（行为 100% 等价）；
2. **新逻辑与测试**：新增实现（默认关闭或未接入主路径）及完整测试；
3. **切换启用**：将新逻辑接入运行路径并附带回归对比；
4. **诊断与配置开关**：日志、指标采集、Web 界面开关单独提交。

相互依赖的 PR 请采用 **Stacked PR**：全部以 `main` 为基线打开，在描述首行注明 `Stacked on #N` 并说明本 PR 新增的 commit 范围。在自测完成前，请以 **Draft PR** 打开。

---

## 4. PR 描述模板

使用 [`.github/pull_request_template.md`](.github/pull_request_template.md)。其中英文粗体标题为 `tools/ci/pr_check.py` 机读锚点，**请勿改名或删减**：

```markdown
<!-- 用 2-4 句话说明改了什么、为什么改；关联 Issue：Fixes #N / Part of #N；堆叠 PR 顶部写 Stacked on #N -->

**What is in it**
- 按模块/文件列出核心改动；说明是否修改外部契约（interfaces/hardware_interface_v2.yaml）或 submodule 指针

**Safety & Blast Radius**
- 是否影响控制输出 / 权限仲裁 / 急停 / 碰撞守卫 / ROS 域隔离 / 外部硬件契约；最坏失效模式与回滚方案

**Tested**
- 环境：OS、Python 版本（/usr/bin/python3）、ROS 2 版本（或无 ROS）
- 命令与真实计数：例如 `./tools/ci/run_fast_tests.sh` -> N passed, 0 failed, M skipped
- 明确列出 skipped 原因（如无 ROS / 无真机）

**Regression run**
- Phase 2 起，改动核心控制/仿真路径需贴入 `main` 与本 PR `head` 的两份 `hc-smoke v1` 块；纯文档/测试 PR 写 N/A 并简述原因

**Not tested**
- 诚实列出未验证范围，例如：真机 X1/OpenArmX/RealMan、Jetson NVENC、PICO VR 实机、Windows 客户端

**AI use**
- none / 使用的工具、精确模型名与承担范围（写代码 / 写测试 / 写文档 / 仅辅助评审）
```

---

## 5. 提交信息规范（Commits）

提交主题统一使用英文 `<area>: <what the change does>`（≤ 72 字符），正文可用英文或简洁中英双语说明**原因、根因与验证结果**：

```text
control: revoke queued servo targets when motion permit epoch changes
profiles: normalize auxiliary joint limits during ZIP import
ci: enforce zero-trust PR description and artifact guardrails
```

- **允许的 `<area>`**：`control`、`v23`、`motion`、`media`、`recording`、`profiles`、`sim`、`upload`、`windows`、`interfaces`、`frontend`、`tools`、`tests`、`ci`、`docs`。
- **禁止**使用模糊标题（如 `update file.py`、`fix bug`、`wip`）。
- **保证可 `git bisect`**：每个提交独立可运行且测试通过；提审前用 `git rebase -i` 合并 fixup 提交，再 force-push 特性分支。

---

## 6. 跨仓库契约、子模块与文档维护

- **外部硬件接口**：[`interfaces/hardware_interface_v2.yaml`](interfaces/hardware_interface_v2.yaml) 与 [`docs/ROBOT_PUBLIC_API.md`](docs/ROBOT_PUBLIC_API.md) 是与独立硬件仓（如 `HC_X1`）的边界契约。破坏性改动必须升级 schema 或保持向后兼容，并在 PR 中显式标注。
- **Git 子模块**：`src/humanoid_motion_interfaces` 与 `src/humanoid_motion_server` 属于独立仓库，请先在对应子仓库合入后再在本仓提指针更新 PR，并附带 `tools/runtime/verify_checkout.py` 校验结果。
- **文档边界**：
  - 用户可见功能、启动命令或配置项变更，同步更新 [`README.md`](README.md) 与 `docs/`；
  - [`HANDOFF.md`](HANDOFF.md) 是跨会话共享账本，**普通功能 PR 请勿直接修改它**；若你的改动使其中某条状态或基线过期，请在 PR 描述末尾增加 `**Handoff delta**` 节，由维护者合并批次后统一更新。

---

## 7. AI 辅助贡献规范

欢迎使用 AI 编程与验收工具，但必须遵守以下底线：

1. **人类是唯一责任人**：提交 PR 的人必须完整阅读并理解每一行 diff，能够不依赖 AI 直接回答审查问题。审查中“这是 AI 写的”不是有效答复。
2. **禁止无人值守自动开 PR**：PR 必须由人类开发者检查后打开或确认；AI 辅助撰写的审查意见须经人类核对每一条后再发布。
3. **如实披露模型**：在 `**AI use**` 中写清工具名、精确模型名与承担范围。本仓库暂不设硬性模型黑名单，但对低质量、未经自测或充斥生成套话的 PR 直接退回（并在 `tools/ci/pr_check.py` 保留可按需启用的黑名单机制）。
4. **保持描述精炼真实**：删除营销式空话与逐行复述 diff 的废话，确保维护者能在 1 分钟内抓住变更本质与风险点。

AI 编码代理的精简执行手册见 [`AGENTS.md`](AGENTS.md)（Claude Code 同时读取 [`CLAUDE.md`](CLAUDE.md)）。
