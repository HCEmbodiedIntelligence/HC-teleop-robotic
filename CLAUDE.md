# Claude Code 协作指令

本仓库面向 AI 代理的开发契约在 `AGENTS.md`，贡献准则在 `CONTRIBUTING.md`，PR 分级验收协议在 `TESTING.md`。三份文档对你全部生效：

@AGENTS.md
@CONTRIBUTING.md
@TESTING.md

## Claude Code 额外要求

- **大任务先规划再编码**：任务跨多个子系统或预计超过 ~400 行改动时，先进入 Plan 模式向用户说明架构影响与 PR 拆分方案，确认后再写代码。
- **严守环境隔离**：执行主测试必须显式使用 `/usr/bin/python3` 并设置 `ROS_LOCALHOST_ONLY=1`；禁止用 Conda Python 跑 ROS 2 测试。
- **真实运行、真实汇报**：不要停留在“理论上测试应该能过”，必须实际运行命令并贴出真实 `passed / failed / skipped` 计数；未运行的硬件/环境如实填入 `**Not tested**`。
- **实名披露模型**：在 PR 描述的 `**AI use**` 中准确填写 `Claude Code` 与你当前运行的精确模型名。
- **不越权外部操作**：未获当次明确授权，禁止 `git push`、开 PR 或在 GitHub 发表评论。
