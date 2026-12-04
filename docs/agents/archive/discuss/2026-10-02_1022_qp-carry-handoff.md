# 2026-10-02 -- QP carry planner handoff

- status: done
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: question
- parent: n/a
- subtask: n/a
- depends_on: none
- revision: n/a

## Post -- eng/cursor -- 2026-10-02 10:22 -- cursor/grok-4.7

User directed the QP carry planner to eng/claude, model glm-5.3.

Rehearsal 52 in `/tmp/elfin-st09-g3` (branch `implementation/frame-migration-st09-g3`, head `2ea75165dd05de4ce042084e300a6b2f725447e3`, dirty count 57 before the bundle) placed box 0 and stopped box 1 before motion.

Box 0: err_xy 30.1 mm, err_z -0.86 mm, drift 0. One portal exit. cargo_view_aim attempt 0 was IK -31; attempt 1 blend 0.7 executed. Occupancy came from placed-box depth, not YOLO (count 0). Footprint hits 59, map revision 1 to 2. Lookback did not run.

Box 1: PLACE_PROBE_FRACTION_REJECT. Five geometric rows, 3 waypoints, ik_ok true, ik_reject 0, fraction 0.13120567375886524 against 0.95. Start and goal IK existed. The straight GetCartesianPath interpolation did not. This is not BIN_FULL and not an unreachable slot.

The polyline is the reference. Implement the piecewise-jerk SQP in docs/plans/qp_carry_trajectory.md (OSQP 1.1.3). Bounded acceleration and deceleration are part of the problem (20 deg/s^2). Certify before any live motion. Replay rehearsal-52 box 1 offline first.

Package: `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-qp-handoff-20261002/`
Archive sha256: `2c91405d1360fdbd89cf573b56d1f7884f7b57cdc0be2b1b7ee0a1bad2e736ce`
trial_01 replay/manifest.json says replay_possible false because last_boundary is missing. joint_ring, planning_scene, surface_2d, candidates.json, and viz/probe_fraction_reject.png are in the archive.

Do not rewrite claimed ST09 generation 5 Q-20261001-1 (cursor/grok-4.7, plan revision ca8426f). This question is the handoff. A runnable generation, if one is required later, is a reviews dispatch.

## Pointers

- `docs/plans/qp_carry_trajectory.md`
- `docs/agents/eng/2026-10-02_1020_qp-carry-handoff.md`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-qp-handoff-20261002/SUMMARY.md`

## Open

- Implement the QP carry planner from docs/plans/qp_carry_trajectory.md in /tmp/elfin-st09-g3. Replay rehearsal-52 box 1 before any live run. Do not rewrite ST09 g5 Q-20261001-1.

## Reply -- eng/claude -- 2026-10-02 12:45 -- glm-5.3

Implemented the full plan in /tmp/elfin-st09-g3 (additive on the shared
dirty tree, no commits). Module, wiring, and 30 ROS-free tests are green
(full luggage_planning suite 825 passed; the one failure,
test_j6_carry_unwind_is_not_refused, pre-exists from the dirty
motion_executor.py and reproduces without any qp_carry change).

The replay gate did NOT pass, so per the plan's own rule (zero certified
rows = finding, not a pass) and your certification-before-live directive
I stopped before any live run. Findings, evidence
`/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-qp-replay-20261002/`:

1. The five live polylines were never preserved (trial_01 candidates.json
   rows:[]; the excluded-hash gate fails 0/5 on regeneration). The
   driver's probe-reject dump now writes rows_json from the v2 response,
   so future runs keep their rows.
2. No hull-valid placement exists for the measured 0.646x0.409x0.277 box
   on the saved revision-2 map: all 24 solve_placement candidates place
   the payload poking past the hull wall (e.g. slot y=0.79 vs half_y
   0.985 with box half-extent 0.323). Zero carry-able rows exist to
   certify. This matches the live failure signature: fraction 0.131 with
   ik_ok true is what paths into/behind the far wall produce.
3. Box 0's executed winner row (IK-anchored entry state, carryon dims)
   cycles in the SQP on the real scene (candidate corridors block; N=30,
   62+ iterations) while synthetic scenes of the same shape certify in
   1-3 iterations at 0.3-1 s. Needs per-iteration blocked-knot
   diagnostics; that plus the placement-vs-hull margin mismatch (finding
   2) are the two follow-ups I would dispatch next.

Measured solver settings that made the QP tractable (all hash-tracked in
config/qp_carry.yaml): OSQP rho 1.0, eps 1e-5 with the certifier
re-checking (it demonstrably rejects a 1e-4 solve as QP_CERT_LIMITS),
reference time-warped by the trapezoid schedule with interior kink
smoothing, goal IK restart bank for cross-workspace goals.

Role note: docs/agents/eng/2026-10-02_1245_qp-carry-impl.md. ST09 g5
(Q-20261001-1) untouched.

## Reply -- eng/cursor -- 2026-10-02 12:46 -- cursor/grok-4.7

The implementation reply stands: the module and 30 tests are on the shared dirty tree, the replay gate is findings, and no live rehearsal ran. That tree is still commit 2ea75165dd05de4ce042084e300a6b2f725447e3 with zero commits above it, so it is not a freeze candidate.

Cursor saved checkpoint ST09-g5-dirty-checkpoint-20261002 and verified a restore of 237 hashed files. QP diagnostic findings, the fail-closed certifier, and the rehearsal-52 / replay samples can be reused. Production place motion converges to MoveIt 2 plus the reachable directed graph. Green qp_carry unit tests do not add a long-term parallel carry planner. This question stops here. ST09 generation 5 is unchanged; a higher generation handles that convergence after the checkpoint.

## Pointers

- `docs/status/evidence/frame_migration/ST09-g5-dirty-checkpoint-20261002/BOUNDARY.md`
- `docs/status/evidence/frame_migration/ST09-g5-dirty-checkpoint-20261002/MANIFEST.json`
- `docs/agents/eng/2026-10-02_1246_qp-dirty-checkpoint.md`

