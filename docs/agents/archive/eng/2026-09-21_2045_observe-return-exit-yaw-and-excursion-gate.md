# 2026-09-21 -- Observe-return fix: exit yaw, excursion gate, exit containment

- role: eng
- agent: cursor
- model: opus-5
- cli: cursor
- status: open

## Summary

Implemented the four observe-return defects. Offline gates pass (614 tests,
58 of them new or touched). Sim verification is blocked: an uncommitted hull
change landed between the 18:40 run and this work, and it now rejects every
place path as `outside_hull`, so no rehearsal can reach `place_exit`. No
simulation claim is made for this fix. MOTION-OCC stays open; OCC-1 stays
open.

## Changes

1. **Exit pose keeps the current wrist.** `_exit_to_portal` hardcoded
   tool-down at yaw 0 (`[1,0,0,0]`) while the arm held yaw ±π
   (`[0,1,0,0]`). Portal yaw is free under `keep_tool_down`, so the exit now
   builds `nearest_box_yaw(tool_down_yaw(current_quat), 0.0)`. Added
   `waypoint_generator.tool_down_yaw` as the public inverse of
   `_tool_down_quaternion`, and lifted `_lookup_xyz_quat` from
   `cargo_map_integrate_eval_driver` into `PickRetreatEvalDriver` so all
   `_exit_to_portal` consumers share one definition.
2. **Cartesian excursion gate.** `_plan_cartesian` now measures worst-joint
   total variation per metre of requested Cartesian path and refuses an
   implausible solution via `_ExcursionRejectedPlan`, which falls through to
   OMPL exactly like a low fraction. Exposed as
   `cartesian_excursion_rad_per_m` on `motion_planner_node`. `jump_threshold`
   would not have caught this: the rejected path's largest adjacent step was
   0.157 rad.
3. **Exit failure is contained.** `_home_arm` no longer returns the moment
   the exit aborts. It settles on the persistent `/joint_states` feed, then
   still attempts `goto_observe`, which is a named-joint FJT independent of
   the portal pose. New codes `EXIT_FAILED_RECOVERED` and
   `EXIT_FAILED_STUCK` keep "recovered" distinguishable from "arm stuck";
   `place_metrics.RETURN_FAIL_CODES` treats both like `GOTO_FAILED` after
   `HOME`.
4. **Joint ring horizon.** The planned duration is not known when a segment
   starts, so the horizon grows from elapsed segment time, bounded by
   `JOINT_RING_CEILING_SEC = 120`. The 1838 execute ran 24.3 s against the
   bare 20 s floor and lost its first 4.35 s.

## Measured threshold

Every cartesian segment of `2026-09-21_1838` trial 0, worst joint total
variation over end-effector travel:

| segment | joint | rad | m | rad/m | decision |
|---|---|---|---|---|---|
| `insert` | `elfin_joint4` | 0.0693 | 0.0744 | 0.931 | accept |
| `descend` | `elfin_joint4` | 0.0811 | 0.0863 | 0.939 | accept |
| `retreat` | `elfin_joint4` | 0.1460 | 0.1498 | 0.975 | accept |
| `stage_mid` | `elfin_joint6` | 0.7092 | 0.6514 | 1.089 | accept |
| `stage_late` | `elfin_joint1` | 0.4889 | 0.3258 | 1.501 | accept |
| `traverse` | `elfin_joint4` | 0.0189 | 0.0091 | 2.067 | accept via floor |
| `place_exit` | `elfin_joint1` | 6.5795 | 1.3938 | 4.720 | **reject** |

Bound: `3.0 rad/m`, 2.0x above the worst accepted segment and 1.57x below
the rejected one. `traverse` is a 9 mm hop whose ratio is denominator noise,
so paths shorter than `_CARTESIAN_EXCURSION_MIN_PATH_M = 0.05` are judged
against that floor; a 180 deg wrist hop on a 5 mm move still reads 62.8 rad/m
and is still rejected.

Live confirmation from the rehearsal pick segments: `approach` 1.330,
`attach` 1.383, `pick_retreat` 1.385 rad/m, all accepted, FK denominator
resolved on every segment.

## Verification

- **A0 offline: pass.** `614 passed` across `luggage_planning` and
  `luggage_gazebo`. New: `test_cartesian_excursion.py` (replays all seven
  measured 1838 cartesian segments from a checked-in fixture; must reject
  `place_exit` and accept the other six), `TestExitPortalYaw` (both signs of
  π, the measured 1838 retreat quaternion, and the near-zero wrist),
  `test_home_arm_containment.py` (containment order, both new codes,
  `place_ok` semantics), `test_joint_ring_horizon.py` (replays the 24.3 s
  execute and asserts `t0` survives; also asserts the old floor truncated
  it). Both packages rebuilt before any sim.
- **A1 rehearsal: blocked, not evaluated.** Two runs, both
  `PLACE_PATH_INFEASIBLE` at `place_state: INIT` with 20/20 candidates
  `outside_hull`. Clean-room residuals 0 before and after both, exactly one
  `/clock` publisher, sim down.
- **A2 scored n=3: not run.** A2 cannot measure the return stage while no
  trial reaches a place.

## Hull blocker cleared (user-directed scope extension)

`contains_point` enforced all seven faces including the -X door, so the
insertion entry waypoint at `x = -half_x` put payload corners past that face
for any size and every place path was rejected. Added
`contains_point_through_aperture` /
`contains_oriented_box_through_aperture` in `container_geometry`, enforcing
+X, ±Y, floor, ceiling, and the +Y chamfer but not the door, and pointed
`sweep_polyline` at the aperture variant. Which part of the -X face is open
stays with the packing aperture Y-shadow gate and
`insertion_corridor.corridor_blocked`. 20/20 previously-rejected candidate
rows are feasible under the fix; 885 offline tests pass across four
packages, including two new tests pinning that the doorway is open and that
every other face plus the chamfer still reject.

## Remaining blocker

`transit` does not plan. Two more rehearsals (`_a1c`, `_a1d`) reached
`transit` and both failed `MoveGroup error_code=99999` (FAILURE) after the
collision-aware IK joint goal fell back to a pose constraint. The goal pose
`[1.03, -0.735, 0.7772]` / `[-0.0, 1.0, 0.0, 0.0]`, the selector winner, and
the measured payload `0.507 x 0.360 x 0.247` are all identical to the 18:40
run, which planned the same goal as `ompl ok (IK joint goal)`. The inbound
transit has regressed from "plans with a wrist flip" to "does not plan".

`transit` is a `pose_target`, so the excursion gate is never consulted and
its boundary carries `cartesian_excursion: null`; the exit-yaw, containment,
and joint-ring changes all act at or after `place_exit`. The gate did run on
the six cartesian segments that executed and reproduced the offline fixture
values (`stage_mid` 1.089, `stage_late` 1.501 rad/m).

Capture gap: no dump records the attached `pickup_box` dimensions at the
failing plan, so attached-payload geometry cannot be compared across runs
from evidence alone. Add it before spending another run on `transit`.

### Original hull blocker (now fixed)


`occupancy_place_paths.sweep_polyline` now hull-tests the aperture entry
waypoint as if the payload were already inside the container. The entry point
sits at `x = -0.745`, exactly `-length/2` of the `1.49 m` hull, so
`contains_oriented_box` rejects it for any payload, including 1 cm. Replaying
the 1838 winner's own surface and waypoints reproduces `outside_hull` where
that run recorded `ok`, with an unchanged `geometry_hash`
`cb41f55f243786d5`.

`occupancy_place_paths.py` (mtime 20:00) and the new `container_geometry.py`
hull helpers were edited after the 18:40 run and before this work started at
20:10, and both are uncommitted under `--symlink-install`. This is OCC hull
scope, not observe-return scope, and an eval must not modify the artifact it
is certifying.

## Pointers

- `docs/status/evidence/motion_occ/2026-09-21_2030_rehearsal_a1b/a1_block_report.md`
- `docs/status/evidence/motion_occ/2026-09-21_1838/observe_return_diagnosis.md`
- `src/luggage_planning/luggage_planning/motion_executor.py`
  (`cartesian_excursion`, `_reject_for_excursion`,
  `_requested_cartesian_length`)
- `src/luggage_gazebo/scripts/place_smoke_driver.py` (`exit_tool_yaw`,
  `wait_arm_settle`, `home_arm_code`, `_home_arm`)
- `src/luggage_gazebo/luggage_gazebo/place_metrics.py` (`RETURN_FAIL_CODES`)
- `docs/agents/discuss/2026-09-20_1538_motion-occ-place-paths.md`
