# 2026-11-21 -- G10-LOCAL exact collision-volume repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: G10-LOCAL
- base_revision: 3ae61fd8903b8f772d5d739b1c274c3cca29dd35
- started_at: 2026-11-21T11:42:58+08:00
- completed_at: 2026-11-21T12:02:22+08:00

## Summary

Measured and repaired native collision cost without relaxing geometry or budgets; scoped verification passes, whole-product acceptance pending.

## Requirement

Check G9 construction-only diagnosis against archived counters and controlled native replay; reduce proven bottleneck and freeze new read-only acceptance.

## Changed

Shared blocked-volume producer emits an exact deterministic box union, preserving all occupied/unknown cells, free/inactive holes, clipping and one-time margins. Native diagnostics expose initialization, pick/place, inclusive IK and collision timing. Ownership documentation and focused behavioral tests updated; no new protocol, retries or planning budget.

## Verification

26 native calls: original/profile controls, all16 archived local queries under unchanged2s (16 complete:12 valid/4 NO_PLACE), obstacle negative, and independent full-arm witness validation in original/merged scenes with rejection controls. Actual map has96489 blocked cells;5381 vertical objects become2220 exact prisms, full scene5384→2223. Construction-only hypothesis disproved: initialization~0.03s versus~1.95s collision work. Final installed suite563 passed,1 optional historical fixture deselected;286/286 install checks;15-package build exit0/concurrent_changes=[]. Development failures retained.

## Result

Pass at `825cc8fb084d894d113c5e13028c0895206e36f9` for repair scope. Whole Prepare, physical cycle, original3 and capacity remain not_evaluated. Finite replay outcomes do not estimate reliability. No Gazebo, robot execution or scored product sample; all native processes stopped. G9 and earlier verdicts unchanged.

## Pointers

- `docs/agents/discuss/2026-11-21_1142_g10-local-check-repair.md`
- `docs/status/evidence/g10_local_check_repair/20261121/REPORT.md`
- `docs/plans/G10_LOCAL_CHECK_ACCEPTANCE_20261121.md`
