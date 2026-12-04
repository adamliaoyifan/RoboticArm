# 2026-11-29 -- Residual module cleanup

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: UNUSED-MODULE-CLEANUP-20261129
- subtask: RESIDUAL
- base_revision: 2fe09cd4fe2bb8fd2a535c21cd987088d7461299
- started_at: 2026-11-29T15:37:51+08:00
- completed_at: 2026-11-29T15:45:00+08:00

## Summary

Removed ten user-selected obsolete modules after current callers, entry/state-machine paths and Git history checks. Extracted the still-active 10 ms sampling constant before deleting the Python graph certifier. Atlas layout and assets were preserved byte-for-byte. No simulation or hardware run.

## Requirement

- User explicitly requested double-check of inactivity and historical use, including main entries/state machines; preserve atlas/layout.py. Plan 5afaf069.
- File age does not establish last execution. Historical callers survived in the obsolete compatibility chain until prior retirement; current main-chain isolation is established, but no claim that old compatibility was never manually enabled.

## Changed

- Implementation f401391a: ten modules and six exclusive old tests retired; mixed payload test preserved; shared constant extracted; installed cleanup/checks updated.
- Six entry/state-machine implementation files unchanged; all existing sampling/validity functions and classes AST-identical. Five protected layout files unchanged.

## Verification

- Installed build passed, 10.18 s, no source changes during build.
- Installed 61-file suite: 953 passed, 225 explicitly gated skips, 4 subtests passed, zero failures.
- 345 installed closure checks passed; 7 migration behavior tests passed.
- Fifteen before/after installed sampling cases byte-identical; zero direct/relative imports of deleted modules in remaining source/tools/tests.

## Result

- pass at a26af09945fd1171a152b5e78badbe55c3f9fd2f; clean isolated worktree, no push. No performance/capacity claim.

## Pointers

- `docs/agents/discuss/2026-11-29_1537_residual-module-cleanup.md`
- `build/agent-worktrees/retire-segmented-routing-20261129/docs/status/RESIDUAL_MODULE_CLEANUP_20261129.md`
- `docs/status/evidence/residual_module_cleanup/20261129/final_audit.json`
- `docs/status/evidence/residual_module_cleanup/20261129/history.json`
- `docs/status/evidence/residual_module_cleanup/20261129/install_check01.json`
