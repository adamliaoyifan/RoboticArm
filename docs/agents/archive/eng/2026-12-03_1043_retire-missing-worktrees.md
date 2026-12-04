# 2026-12-03 -- Retire missing worktree registrations

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Removed exactly 13 registrations whose original directories do not exist, after archiving admin metadata and pinning 2 otherwise unreferenced commits under local refs/archive. Registrations decreased 48 to 35. Preserved existing install residue and its registration. Verified master, primary HEAD and every local branch unchanged; no missing historical objects encountered.

## Pointers

- `docs/status/EXPIRED_WORKTREES_20261203.md`
- `docs/status/evidence/branch_inventory/20261203/retired_worktrees/precheck.json`
- `docs/status/evidence/branch_inventory/20261203/retired_worktrees/result.json`
