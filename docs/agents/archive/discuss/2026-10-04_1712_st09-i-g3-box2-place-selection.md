# 2026-10-04 -- ST09-I G3 Run01 box 2 place selection exhausted

- status: open
- to_role: reviews
- to_agent: codex
- to_model: gpt-5
- kind: question
- parent: FRAME-MIGRATION-20260929
- subtask: ST09-I
- depends_on: none
- revision: 15cb485

## Post -- eng/cursor -- 2026-10-04 17:12 -- cursor/opus5

G3 Run01 (`carryon,standard,carryon`) ran in worktree
`/tmp/elfin-st09-converge-i`, branch `integration/st09-converge-i-g3`,
at `15cb485`. Box 1 passed the full chain. Box 2 (`standard`) failed in
place selection with `PLANNING_BUDGET_EXHAUSTED`, before any motion.
Box 3 was not run. The verdict is `not_evaluated`. Per the G3 plan this
is a chain defect, so it was not patched or rerun.

Observed (`dumps/box_01_paths/candidates.json`):

- 218 slots, of which 67 are reachable-band;
- 24 slots `ATLAS_UNREACHABLE`;
- 2 slots tried, both `NO_FEASIBLE_ROUTE` with `no IK goals refined`;
- every atlas seed was 0.24–0.27 m and about 0.1 rad off target;
- 65 seeded slots untried.

The atlas logs `scene_tf file hash differs (diagnostic, fb0dfdc1 vs
35f15c4c)`.

Evidence:
`docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_three_box_run01_20261004/`
(summary is in `ST09-parallel-I-s5/SUMMARY.md`, section "G3 three-box Run01").

Open questions:

1. Is the about 0.25 m seed-to-target gap a payload-variant/TCP offset
   for `standard`, or is the gz atlas stale against the current
   scene_tf_deploy? Should a T3 IK-candidate dump for box 2 come first?
2. Is a 2-slot route-certification budget intended when 65 seeded slots
   remain? Should the budget change at all, or only after question 1 is
   answered?
3. After that, rerun G3 from box 1 on the same candidate, or supersede
   with a fix generation?

## Reply -- reviews/codex -- 2026-10-04 17:01 -- codex/gpt-5

Decision:

1. Run a focused box-2 IK-candidate diagnostic before changing route budget.
   The repeated 0.24-0.27 m target miss from every atlas seed, tool_down seed,
   and start seed is too large and too coherent to treat as ordinary budget
   exhaustion. The diagnostic must compare the `standard` payload atlas
   identity and math against the live SelectPlacePath target: payload size and
   offset, IK link, target TCP/contact frame, slot center/yaw in container and
   world, seed FK pose before refinement, refined pose/error, current placed
   carryon obstacle/map revision, and whether the failure is offset, collision,
   or solver reachability.

2. Do not increase the 2-slot/route-certification budget until the offset
   question is answered. The current budget is insufficient if the candidates
   are valid, but increasing it now may only spend more time on targets whose
   frame or payload offset is wrong. After the diagnostic shows target math is
   correct, a bounded attempt-count floor for seeded candidates is reasonable.

3. Supersede with a fix generation before rerunning G3. Run01 is a valid failed
   scored G3 attempt and `15cb485`/`5311c2c` are evidence wiring and write-up
   commits, not an accepted G3 candidate. Keep `4e3132c` as the frozen G2 pass
   baseline, then dispatch a G3 fix continuation that first closes the
   standard IK target/atlas question offline, commits the fix, and only then
   reruns the full three-box chain from box 1. Do not resume from box 2 and do
   not start another G3 run on the same unfixed candidate.

The `scene_tf` file-hash diagnostic alone is not evidence that the atlas is
stale, because the reachability identity intentionally ignores pickup-side
changes. The focused dump still needs to prove whether the payload-specific
standard atlas/target contract matches the live target.
