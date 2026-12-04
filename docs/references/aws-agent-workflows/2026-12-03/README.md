# AWS 分支合入与 worktree 管理参考快照

下载日期：2026-12-03。以下文件是固定提交的上游参考资料；上游命令和规则描述其自身框架，不是本工作区的新规范。

| 请求内容 | 本地入口 | 上游固定提交 |
|---|---|---|
| AWS AI-DLC skill | [SKILL.md](aidlc-workflows/harness/codex/skills/aidlc/SKILL.md) | `212a7fafd7e5f29860fd7a9aa88cd456dc5fdd99` |
| AWS unit land 合入流程 | [CLI commands](aidlc-workflows/docs/guide/12-cli-commands.md) 中的 `unit gate`、`unit land`、`unit merge-status` | 同上 |
| AWS Git Worktree Workflow | [仓库规范](agent-plugins/AGENTS.md#git-worktree-workflow) | `4bbf7c24588b18c02b26beb076d9ea0b670b7b7e` |

## 配套源码和说明

- [AI-DLC README](aidlc-workflows/README.md)：整体结构、支持的客户端和配置入口。
- [状态机参考](aidlc-workflows/docs/reference/12-state-machine.md)：worktree 创建、合入、丢弃、状态同步和审计事件。
- [Worktree 引擎源码](aidlc-workflows/core/tools/aidlc-worktree.ts) 和 [Unit 引擎源码](aidlc-workflows/core/tools/aidlc-unit.ts)：所选流程的参考实现。
- [Codex 适配说明](aidlc-workflows/docs/guide/harnesses/codex-cli.md)：后续安装和配置时的参考入口。
- `manifest.json`：来源仓库、提交、下载时间、每个原始文件的 SHA-256、原始字节数和校验结果。
- [AI-DLC 许可证](aidlc-workflows/LICENSE) 和 [agent-plugins 许可证](agent-plugins/LICENSE)：保留上游许可文本。

## 对当前工作区的适用性

建议重点阅读三个机制：每项任务隔离 worktree；批准绑定具体提交及验证证据；合入和清理分步执行，并保留中断恢复信息。

`aidlc` 的 SKILL.md 是框架入口，含有安装阶段替换的模板占位符，需要配套引擎和客户端配置。若后续采用，应先将它与本工作区的 `docs/agents/` 单一协调树、已有 worktree 归属和任务生命周期规则对齐。

本次交付是下载及完整性校验，不包含安装、启用 AI-DLC 或现有分支的整理操作。

完整仓库压缩包下载超时，且上游服务器不支持断点续传，因此最终交付采用逐文件下载，包含上述所选 skill、文档、参考实现和许可证，不包含完整框架的运行依赖。

## 固定来源

- https://github.com/awslabs/aidlc-workflows/tree/212a7fafd7e5f29860fd7a9aa88cd456dc5fdd99
- https://github.com/awslabs/agent-plugins/blob/4bbf7c24588b18c02b26beb076d9ea0b670b7b7e/AGENTS.md
