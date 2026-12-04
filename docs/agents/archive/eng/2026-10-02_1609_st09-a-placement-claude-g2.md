# 2026-10-02 -- ST09-A placement generation 2 executed

- role: eng
- agent: claude-map
- model: glm-5.3
- cli: claude-code
- status: done
- parent: FRAME-MIGRATION-20260929
- subtask: ST09-A
- base_revision: ba0505dc0d5c180310ee778a5888771f5a8d9cde
- started_at: 2026-10-02T15:18:21+08:00
- completed_at: 2026-10-02T16:09:44+08:00

## Summary

ST09-A generation 2 implemented at `2cb46f9` on
`implementation/st09-converge-a`: exact chamfered-hull legality before
truncation (all 24 saved slanted-wall candidates rejected, 444.6-463.1 mm
chamfer binding reproduced within 0.02 mm), frozen deep-first
`sorting_key` selection, `OBSERVATION_REQUIRED` starvation outcome with
`ObservationRequirement` emission, support-tilt gate, aperture-derived
depth datum, and the frozen `CandidateGenerator` adapter.

## Requirement

Own only the ST09-A files from `st09_contracts/st09_acceptance_manifest.json`.
Reject all 24 saved slanted-wall candidates, run the 16-case yaw/scene/
depth matrix, centers and corners within 1e-9 of independent expectations,
named unknown and observation-required outcomes, unsupported tilt
rejected, `candidate_replay.json` evidence, exact test node IDs, clean
commit; no shared schemas, drivers, executor, mapper or route edits.

## Result

- outcome: pass
- revision: `2cb46f9` (implementation/st09-converge-a)
- tests: tests/st09_parallel/A 29 passed; luggage_packing 127+81 subtests
  (1 standing-exempt live node `ATLAS_IDENTITY_UNVERIFIED`); luggage_
  description 197+59 (5 pre-existing); luggage_planning 791+171
  (1 pre-existing); tests/st09_parallel 98 passed.
- evidence: `docs/status/evidence/frame_migration/ST09-parallel-A-ba0505d/`
  (candidate_replay.json + SUMMARY.md) in the task worktree.
- Behaviour updates in A-owned focused tests, each tied to a named
  outcome: `test_hook_prior_reorders_selection` (prior now reorders
  through the score term inside the frozen deep-first key),
  `test_unobserved_support_is_observation_required` (S1 4.3 names the
  observation deficit instead of PLACE_CANDIDATE_EXHAUSTED).

## Pointers

- `docs/agents/discuss/2026-10-02_1516_st09-a-placement-claude-g2.md`
- `/tmp/elfin-st09-converge-a` (worktree, branch implementation/st09-converge-a)
- `docs/status/evidence/frame_migration/ST09-parallel-A-ba0505d/candidate_replay.json`
- `docs/plans/frame_migration_st09_parallel_execution.md` (section 4 ST09-A)
