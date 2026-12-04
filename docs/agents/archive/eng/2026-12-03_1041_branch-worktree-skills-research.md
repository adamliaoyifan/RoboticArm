# 2026-12-03 -- Public branch integration and worktree skills research

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Searched public Google and AWS repositories for branch integration and Git worktree agent skills. Google Gemini CLI ships a bot-specific `prs` skill covering PR preparation and maintenance, plus an experimental native worktree feature. AWS AI-DLC ships an `aidlc` skill backed by deterministic worktree and landing commands; it is a broader workflow rather than a standalone merge skill. AWS agent-plugins also publishes repository worktree rules in AGENTS.md. Community Superpowers provides focused `using-git-worktrees` and `finishing-a-development-branch` skills. These are source-level findings, not an installation or execution evaluation. No skills were installed.

For reusable standalone instructions, examine the two Superpowers skills. For a company-owned end-to-end workflow reference, examine AWS AI-DLC. Google bot-specific instructions and AWS repository rules require adaptation to this workspace's contracts.

## Pointers

- `docs/agents/FORMAT.md`
- Google PR skill: https://github.com/google-gemini/gemini-cli/blob/main/tools/gemini-cli-bot/.gemini/skills/prs/SKILL.md
- Google native worktrees: https://github.com/google-gemini/gemini-cli/blob/main/docs/cli/git-worktrees.md
- AWS AI-DLC skill: https://github.com/awslabs/aidlc-workflows/blob/main/harness/codex/skills/aidlc/SKILL.md
- AWS AI-DLC landing commands: https://github.com/awslabs/aidlc-workflows/blob/main/docs/guide/12-cli-commands.md
- AWS worktree lifecycle: https://github.com/awslabs/aidlc-workflows/blob/main/docs/reference/12-state-machine.md
- AWS repository worktree rules: https://github.com/awslabs/agent-plugins/blob/main/AGENTS.md#git-worktree-workflow
- Community worktree skill: https://github.com/obra/superpowers/blob/main/skills/using-git-worktrees/SKILL.md
- Community integration skill: https://github.com/obra/superpowers/blob/main/skills/finishing-a-development-branch/SKILL.md
