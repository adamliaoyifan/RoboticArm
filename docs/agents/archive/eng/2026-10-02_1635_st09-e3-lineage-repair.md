# 2026-10-02 -- ST09-E3 lineage repair

- role: eng
- agent: codex-certifier
- model: gpt-6
- cli: codex
- status: done

## Summary

Reissued the reusable ST09-E2 implementation as a clean E3 component commit from exact base `075103478f442383457d4335766c881a87e82355`, preserving `scripts/frame_migration_st09_replay.sh`.

## Pointers

- Clean worktree: `/tmp/st09-e3-clean`
- Branch: `st09-e3-clean`
- Commit: `cc8df27bd346d020d57f54fd01b72f949dd313fd`
- Evidence: `/tmp/st09-e3-clean/docs/status/evidence/frame_migration/ST09-parallel-E-075103478f44/SUMMARY.md`
- Review: `docs/agents/reviews/2026-10-02_1632_st09-e2-commit-lineage-review.md`

## Verification

- `python3 -m pytest tests/st09_parallel/E -q`: pass, 11 tests.
- `python3 -m pytest tests/st09_parallel/C tests/st09_parallel/E -q`: pass, 30 tests.
- `python3 -m pytest tests/st09_parallel/E/test_evidence_runner.py::test_replay_shell_entrypoint_refuses_live_domain -q`: pass.
- `bash scripts/check_agent_contract.sh`: pass after overlaying primary `docs/agents/` into the exact-base satellite worktree as uncommitted test context.
- Parent check: `cc8df27bd346d020d57f54fd01b72f949dd313fd` parent is `075103478f442383457d4335766c881a87e82355`.
- Replay check: `scripts/frame_migration_st09_replay.sh` is present and unchanged from `075103478f442383457d4335766c881a87e82355`.
