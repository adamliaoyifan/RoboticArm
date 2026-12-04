# 2026-10-08 -- Instance fix frozen; n=3 not started

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open

Review: `docs/agents/reviews/2026-10-08_1636_st09-instance-workpackage-close.md`.

## Summary

Commit `fb26620` on `integration/st09-converge-i-g3-fix`. Install check
`checked=247 problems=0 scripts_not_installed=20 commit=fb26620 dirty=1`.
The dirty file is the untracked figure script
`scripts/st09_i/render_pick_size_ambiguity.py`. Installed perception and
planning match the committed sources.

n=3 was not started. A Gazebo launch is already up in this worktree,
pid 1754886, started 16:38, `box_count:=12 sequence_ids:=carryon`. A second
world was not launched.

## Pointers

- `docs/agents/reviews/2026-10-08_1636_st09-instance-workpackage-close.md`
