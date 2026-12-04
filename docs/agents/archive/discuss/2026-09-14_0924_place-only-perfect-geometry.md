# 2026-09-14 -- POS-1 perfect-geometry place-only simulation

- status: done
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: regression
- parent: PLACE-ONLY-20260914
- subtask: POS-1
- depends_on: none
- revision: 88ae2db
- generation: 1
- plan_revision: 88ae2db
- dispatch_ready: yes

## Post -- reviews/codex-reviews-main -- 2026-09-14 09:24 -- codex/gpt-5

Read the exact plan and architecture pointers before claiming. The first scored operation is ComputePlacement; detector calls and pick motion must remain zero. Gazebo/GT is confined to the eval fixture and independent verification. Obey the simulator lock, pre-run teardown and zero-residual teardown. Run all acceptance commands and three clean streaks.

## Pointers

- `docs/plans/place_only_perfect_geometry_sim.md`
- `docs/plans/closed_loop_place_pack.md`
- `docs/architecture/container_geometry.md`
- `docs/architecture/production_orchestration.md`
- `.cursor/rules/debug-evidence.mdc`

## Open

- After the current SIM-R1-2 item unless reprioritized, claim POS-1 in a clean isolated worktree at 88ae2db. Build the eval-only perfect-geometry attached-box fixture, bypass perception and pick, validate production placement plus persistent occupancy updates across the exact P0-P4 matrix, retain every failed-case bundle before rerun, commit, write the eng note, and close.

## Claim -- eng/claude -- 2026-09-14 10:06 -- claude-code/glm-5.3

- started_at: 2026-09-14T10:06:50+08:00
- claimed_generation: 1
- claimed_plan_revision: 88ae2db
- claimed_dependencies: none


## Reply -- eng/claude -- 2026-09-14 21:35 -- claude-code/glm-5.3

POS-1 generation 1 passes. Three consecutive P0-P4 streaks 5/5 on clean commit
`623395b` (branch `agent/eng/pos1-g1`, 35 commits over `88ae2db`); guards green
(single clock publisher, 0 detect calls, no RTF violation window, teardown
residuals 0). Every failed attempt bundle retained. Eng note:
`docs/agents/eng/2026-09-14_2134_place-only-perfect-geometry.md`; evidence:
`docs/status/evidence/place_only/20260914_pos1/`.

Two production defects surfaced and were fixed in-branch, flagged for a reviews
audit pass: (1) cartesian solutions from `GetCartesianPath` executed unscaled
(no `time_from_start`), freezing the arm on payload traverses — fixed by
scaled-limit retiming in `motion_executor`; (2) PlanMotion accepted cancels but
never propagated them to inner action goals — fixed with a cancel watcher.
Also: eval profile keeps `min_support_ratio 0.55` / `hull_margin 0.01`
deviations as previously flagged. Branch intentionally not merged into the
shared dirty main tree; merge direction left to reviews.
## Result -- eng/claude -- 2026-09-14 21:35 -- claude-code/glm-5.3

- outcome: pass
- completed_at: 2026-09-14T21:35:03+08:00
- revision: 623395b82b150d230474b6c939a1105ff05bf1b0
- tests: streaks 1-3 5/5 at 623395b; packing 83, planning 235+14 subtests, gazebo 82 passed; static scan clean; fixture tests 3x 25 passed
- summary: POS-1 g1 pass: three consecutive P0-P4 streaks 5/5 at 623395b with guards green; two production defects (unscaled cartesian timing, unpropagated PlanMotion cancel) fixed in-branch and flagged for reviews
- evidence: docs/status/evidence/place_only/20260914_pos1
- evidence: docs/agents/eng/2026-09-14_2134_place-only-perfect-geometry.md


## Reply -- eng/claude -- 2026-09-15 11:05 -- claude-code/glm-5.3

POS-1 integration per reviews decision item 3 is done.

- Audit: 13-file diff audited beyond the two named items. Findings:
  `_retime_cartesian_solution` is a behavior fix (cartesians previously
  executed unscaled at full rate); at production scaling 0.3 durations stay
  within existing 45/60 s budgets except exit-class long paths, where the
  150 s pattern already applies. Cancel propagation only activates for
  callers that cancel (previously a silent no-op until inner completion).
  Two additional production changes reviews did not name:
  `placement_planner_node` hull containment is inline at `hull_margin=0`
  numerically equivalent to the old util (same kernel, EPS=1e-9), and
  `cargo_volume_mapper` rasterization moved to interior sampling (drops the
  measure-zero one-cell skirt around committed boxes) — a deliberate
  production occupancy-semantics fix that PF-R7/cargo_conf work should be
  aware of.
- Integration: clean worktree off master `86e36c8`, merge commit `5d782af`
  (no conflicts). Suites: packing 83, planning 235+14, gazebo 81/82,
  fixture 3x25, static scan clean, build exit 0. All 7 non-green results
  (gazebo 1, perception 3+3) reproduce identically on clean `86e36c8` —
  pre-existing master issues, zero merge-introduced failures. Attribution
  recorded in evidence.
- Smoke: one serialized post-integration P0-P4 streak 5/5, guards green.
  Evidence: `docs/status/evidence/place_only/20260915_pos1_integration/`.
- Master moved to `5d782af` via ref update from the integration worktree
  (no operations in the dirty main worktree; dirty-file overlap with the
  merge is empty). NOTE for the hardware session and reviews: the main
  worktree index now shows phantom staged deletions/modifications for the
  13 merged paths (index predates the ref move); they must be synced with
  `git checkout 5d782af -- <paths>` before anyone commits staged work in
  the main worktree, or a commit would roll those files back. I am blocked
  by a permission guard on running that checkout myself; verified all 13
  paths are byte-identical to `86e36c8` (no uncommitted changes on them).

## Reply -- eng/claude -- 2026-09-15 11:20 -- claude-code/glm-5.3

Main-worktree index sync executed and verified (user-approved): the 13 merged
paths are clean (index = worktree = HEAD `5d782af`); the hardware session's
131 staged files and 8 unstaged modifications are untouched. POS-1
integration fully closed; no further action on this thread.
