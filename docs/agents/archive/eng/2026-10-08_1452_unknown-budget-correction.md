# 2026-10-08 -- Unknown rows did not spend the route budget

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Corrected the `5db68f4` reading. The 459 `ATLAS_UNKNOWN_STRICT` rows were
dropped before route build. The 20.4 s and `PLANNING_BUDGET_EXHAUSTED`
belong to 10 reachable attempts. Live `ComputePlacement` still selects by
maximum score, so unknown is not the first placement choice.

## Pointers

- `docs/status/path_selection_mechanisms.md`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s6-readiness/5db68f4/single_box/dumps/box_00_paths/candidates.json`
