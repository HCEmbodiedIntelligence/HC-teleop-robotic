<!-- 用 2-4 句话说明本 PR 改了什么、为什么改。关联 Issue："Fixes #N" / "Part of #N"。堆叠 PR 在首行注明："Stacked on #N"。 -->

**What is in it**
- 按模块/文件列出主要变更；如涉及 interfaces/hardware_interface_v2.yaml 或 submodule 指针请明确注明

**Safety & Blast Radius**
- 是否触及 /action/*、command_mux/permit、急停/碰撞守卫、ROS 域隔离或外部硬件契约；说明最坏失效后果与回滚方式

**Tested**
- 环境（OS、/usr/bin/python3 版本、ROS 2 版本或无 ROS、硬件）:
- 命令与真实计数（例如 `./tools/ci/run_fast_tests.sh`: N passed, 0 failed, M skipped；列出 skipped 原因）:

**Regression run**
<!-- 改动控制/仿真/契约核心路径时（Phase 2 起强制）：分别在 main 与本 PR head（无未提交改动）运行 tools/ci/hc_smoke.py，粘贴两份 hc-smoke v1 块，每次 push 重跑。纯文档/测试/CI 改动请写 N/A 并说明原因。 -->
- N/A（或粘贴 main / PR 两份 hc-smoke v1 块）

**Not tested**
- 诚实列出未验证范围（例如：真机 X1/OpenArmX/RealMan、Jetson NVENC、PICO VR 实机、Windows 客户端）

**AI use**
- none / 工具名、精确模型名与承担范围（例如：Claude Code / Claude Opus 4，负责实现与单测）

<!-- 如净改动超过 ~800 行，取消下方注释并说明为何无法拆分：
**Why not split**
- 说明不可拆分原因
-->

<!-- 如本 PR 使 HANDOFF.md 中某条状态或基线过期，请勿直接修改 HANDOFF.md，取消下方注释写明变更点：
**Handoff delta**
- 指出 HANDOFF.md 需要更新的具体条目
-->
