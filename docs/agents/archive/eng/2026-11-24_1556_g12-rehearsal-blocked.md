# 2026-11-24 -- G12 rehearsal blocked before scoring

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: PACKING-SEARCH-20261119
- subtask: G12-REHEARSAL
- base_revision: cc41a2e88b57df3c249675f1e37a5ed5c52d97d6
- started_at: 2026-11-24T15:53:06+08:00
- completed_at: n/a

## Summary

Reviews accepts the disclosed T1 aggregation deviation for scoped T3 and keeps
both maintenance debts separate. Exact unscored rehearsal then found missing
semantic model assets in the isolated installation; no live release was issued.

## Requirement

Execute the immutable bundle rehearsal and preserve every boundary failure.
Fresh STARTUP_READY plus zero residuals must precede release and live handoff.

## Changed

Evidence and review disposition only; no source, frozen inputs or install edit.

## Verification

`dispatch_bundle.json commands.verify`: exit0 before and after,6904 protected
files and semantic dependency receipt intact.
`commands.rehearsal`: exit1; coordinator7.63s, attempt7.18s, no READY. First
launch error SEMANTIC_VENDOR_MISSING; installed/source CLIP and YOLO checkpoint
absent in isolated worktree, present in primary. Exact argv/logs/receipt retained
in g12_t3_release/20261124 plus bundle-bound claude_eval/rehearsal.
Runner teardown exit0, residuals_after=[] and process scan no owned remnants.
Scored_units0; original one-box sample unconsumed. No retry or release file.

## Result

Blocked at readiness, per approved plan2a79819a21f5b83261e7ee9bf538b4346fbe40a9.
No single-box owner/capture/P1/product verdict exists. Installation asset
closure must be repaired and qualified in a new freeze before resuming.

## Pointers

- `docs/agents/reviews/2026-11-24_1551_g12-t3-authorization.md`
- `docs/status/evidence/g12_t3_release/20261124/REPORT.md`
- `docs/status/evidence/g12_t3_release/20261124/asset_inventory.json`
- `docs/status/evidence/g12_control_completion/20261124/claude_eval/rehearsal/summary.json`
