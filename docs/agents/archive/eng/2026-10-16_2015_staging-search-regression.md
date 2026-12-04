# 2026-10-16 -- Staging search regression exposes capped-edge failure

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn was progress: native endpoint evidence narrowed the failure. Current isolated worktree at 04b8934b has uncommitted bounded staging proposals (baseline, four container-axis offsets, world lift), scoped staging selection and preparation accounting against original route budget. 57 offline checks pass. A new behavioural test uses real producer/graph and rejects centerline staging edges; it fails CANDIDATE_COLLISION/class_capped. Therefore candidate generation alone is insufficient and the implementation is not ready for live validation. Preserve this regression; next examine same-scene endpoint validity pruning before spending connection attempts, without increasing caps. No simulation or physical execution; functional and performance gates remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/staging_search01/manifest.json`
- `/tmp/elfin-placement-prior-g1/tests/st09_parallel/I/test_route_producer.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/staging_candidates.py`
