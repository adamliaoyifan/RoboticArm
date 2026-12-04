# 2026-10-02 -- ST09-D map and attachment generation 2 executed

- role: eng
- agent: claude-map
- model: glm-5.3
- cli: claude-code
- status: done
- parent: FRAME-MIGRATION-20260929
- subtask: ST09-D
- base_revision: ba0505dc0d5c180310ee778a5888771f5a8d9cde
- started_at: 2026-10-02T15:53:42+08:00
- completed_at: 2026-10-02T16:09:44+08:00

## Summary

ST09-D generation 2 implemented at `7e020b5` on
`implementation/st09-converge-d` (after ST09-A passed): bounded
observation policy (at most 2 prevalidated views, TF-freshness +
visibility gates, read-only coverage), additive `ViewIntegrator` with
immutable snapshots, stateless stamp idempotency and miss-testimony-only
promotion plus the `surface_map_2d -> PlanningSnapshot` producer, and the
measured attachment provider per the frozen protocol (same-stamp skew 0,
publish-once, incarnation on re-attach, slip 0.01 m / 0.10 rad, 10 s
expiry, GT / planned-slot / PCA-yaw-only refused).

## Requirement

Own only the ST09-D files from the frozen manifest. Implement immutable
asynchronous map snapshots, at most two prevalidated views, footprint and
corridor coverage, idempotent revision commits, exact acquisition joins,
and a separate qualified measured attachment provider; run the frozen map
and attachment matrices, emit coverage/revision/attachment traces,
evidence and a clean commit; no shared drivers, schemas, executor or
route edits.

## Result

- outcome: pass
- revision: `7e020b5` (implementation/st09-converge-d)
- tests: tests/st09_parallel/D 40 passed (8 map cases x sim/deploy,
  3-revision trace + idempotent duplicate, rehearsal-52 saved aim
  depth/mask/intrinsics replay, 11 attachment tests, 5 policy tests);
  luggage_perception 1068+207 subtests (1 pre-existing);
  luggage_planning 791+171 (1 pre-existing); tests/st09_parallel 109
  passed.
- evidence: `docs/status/evidence/frame_migration/ST09-parallel-D-ba0505d/`
  (revision/coverage/attachment traces + traces_manifest.json + SUMMARY.md)
  in the task worktree.
- Honest gap recorded in the evidence: the rehearsal-52 dump preserved no
  camera->container TF at capture time, so the saved replay validates the
  real depth/mask deprojection and the real-stamp integration path, not a
  bit-exact cell reproduction; the recorded post-aim surface is used as
  the independent expectation (30/73/1097 at revision 2, reproduced
  exactly by the producer).

## Pointers

- `docs/agents/discuss/2026-10-02_1517_st09-d-map-attachment-claude-g2.md`
- `/tmp/elfin-st09-converge-d` (worktree, branch implementation/st09-converge-d)
- `docs/status/evidence/frame_migration/ST09-parallel-D-ba0505d/SUMMARY.md`
- `docs/plans/frame_migration_st09_parallel_execution.md` (section 4 ST09-D)
