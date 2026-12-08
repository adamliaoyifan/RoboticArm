# 2026-12-08 -- Stable placement region index

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Implemented user-authorized region pregrouping, main commit d6682e03f (isolated commit 9e2357af9). Frozen floor/upper membership reused by coverage, frontier and regional streams; no scoring, budget, collision or memory-ownership changes. 56 installed Python tests pass; cap1/cap6 same-frozen-input callback comparisons preserve all decisions/traces apart from added grouping timings. Synthetic 4096-input/128-visit classification count reduced 524288 to4096, not a production speed claim. Python-only isolated install verified by import path and hashes; main runtime install unchanged, no simulation. Existing unrelated dirty changes preserved. Report details initial harness/profile failures, retained logs and exact comparison boundaries. Status report remains local under existing ignore policy; code/tests committed.

## Pointers

- `docs/agents/discuss/2026-12-08_1645_placement-region-index.md`
- `docs/status/PLACEMENT_REGION_INDEX_20261208.md`
- `docs/status/evidence/placement_region_index/20261208/installed_identity.json`
- `docs/status/evidence/placement_region_index/20261208/comparison02.json`
- `docs/status/evidence/placement_region_index/20261208/pytest03.log`
- `src/luggage_planning/luggage_planning/joint_operation/placement_coverage.py`
