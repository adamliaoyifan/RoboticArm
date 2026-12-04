# 2026-10-01 -- frame-stage-09-g5-cursor-handoff

- status: superseded
- to_role: eng
- to_agent: cursor
- to_model: grok-4.7
- kind: subtask
- parent: FRAME-MIGRATION-20260929
- subtask: ST09
- depends_on: ST08
- revision: 2ea75165dd05de4ce042084e300a6b2f725447e3
- generation: 5
- plan_revision: ca8426f
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-10-01 11:04 -- codex/gpt-6

User requested that ST09 P4-P6 be handed to cursor/grok-4.7. Start from exact committed checkpoint 2ea75165dd05de4ce042084e300a6b2f725447e3 on branch implementation/frame-migration-st09-g3 in /tmp/elfin-st09-g3. Preserve plan revision ca8426f and all generation-4 acceptance thresholds. F01/F21/F22 are verified and F24 is isolated; the migration checker has exactly F23 pending. Complete P4 exclusive non-scored Gazebo rehearsal, P5 capture/replay measurement and frozen handoff, and P6 final regression/proof/checker/lifecycle closure. No scored INTEGRATION run is authorized; it remains a separate dispatch. Preserve failed attempts and use a new immutable candidate after any repair.

## Pointers

- `docs/plans/frame_migration_st09_g4.md`
- `docs/agents/discuss/2026-09-30_2202_frame-stage-09-g4-claude-handoff.md`
- `docs/status/evidence/frame_migration/ST09-g4-graph/`

## Open

- Take over ST09 generation 5 at 2ea7516 and complete P4-P6: exclusive non-scored rehearsal, capture/replay metrics, F23 closure, frozen release evidence, and both final checkers.

## Acceptance

- P4 runs exclusively on domain 7 without GUI/RViz or scoring writes, uses the
  persistent startup probe and predecessor-relative deadlines, and finishes
  within 20 minutes. Run diagnostic carryon then standard placement plus the
  planned pre-pick/pre-place faults; preserve every failed attempt before any
  teardown or repair.
- Correlated events distinguish pick execution, attachment, place execution,
  release, measured integration, map publication, and return/recovery by
  sequence/causal ID while retaining acquisition timestamps. Require recovery,
  no lost payload, successful measured integration, at least one
  sensor-occupied cell, zero floor-through candidates, and the second placement
  consuming the updated map revision.
- Each box passes XY <= 0.04 m, absolute Z <= 0.03 m, drift <= 0.02 m,
  absolute roll/pitch <= 2 degrees, center inside hull, and footprint coverage
  >= 0.40 with a positive denominator.
- P5 freezes positive pre/post capture windows from measured upstream and
  downstream latency; requires complete joins/checksums, exactly one clock
  publisher, and injected-failure replay reproducing rejection codes and
  effect counters. Three paired replays have median throughput degradation
  <= 10 percent. Retained data stays <= 1 GiB per live run and <= 4 GiB total.
- P6 closes F23 from the passing boundary runs, reruns matched regressions,
  refreshes final proof hashes, and makes `frame_migration_st09_verify.sh all`
  and both contract checkers exit 0 with no pending or stale proofs. The final
  source and install are clean, immutable, and match the frozen manifest.
- Do not run scored INTEGRATION. Dispatch it separately only after ST09 closes
  against the exact frozen candidate and configuration.
## Claim -- eng/cursor -- 2026-10-01 11:08 -- cursor/grok-4.7

- started_at: 2026-10-01T11:08:01+08:00
- claimed_generation: 5
- claimed_plan_revision: ca8426f
- claimed_dependencies: ST08=2

## Reply -- eng/cursor -- 2026-10-01 16:34 -- cursor/grok-4.7

5 mm release gap is in v1 `build_sequence` and v2 `build_place_legs_v2`.
Offline 38 tests passed. Rehearsal-29 (domain 7, no GUI/RViz) executed all
five place legs at fraction 1.0; descend TCP rose 5.1 mm versus rehearsal-28.
First box still `PLACE_VERIFY_XY`: slot rest `[1.005, -0.535, 0.65358]`,
implied gz `z=0.140` (`err_z=-0.513`, `err_xy=0.354`). Attach remains
kinematic `set_pose` follow plus MoveIt attach; detach stops follow and
leaves the last pose for ODE. 5 mm cancelled the documented hang and the
mesh is still in the floor. Next lever is hang compensation on descend, not
a larger gap. Evidence:
`/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-29/`.
Sim slot is free.

## Reply -- eng/cursor -- 2026-10-01 16:58 -- cursor/grok-4.7

User set `PLACE_RELEASE_GAP_M=0.05`. Offline 37 tests passed. Rehearsal-30
descend TCP 0.828 m (+50 mm vs r28). All five legs fraction 1.0. First box
still `PLACE_VERIFY_XY`. `err_xy` is bitwise identical to r28
(`0.3540138185791622`); roll/pitch match; implied gz z rose exactly 50 mm
(0.133 → 0.183). Slot rest unchanged. Floor clearance at detach is ~5 cm
above `floor_z`, so this XY miss is not a remaining floor punch. Evidence:
`/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-30/`.
Sim slot is free.

## Reply -- eng/cursor -- 2026-10-01 17:05 -- cursor/grok-4.7

0.354 m is box-center vs slot rest, not TCP vs plan. Descend
`suction_contact_frame` dxy to plan is 7 µm; `suction_panel` dxy to plan
is 0.14 mm (URDF 286 mm is along world Z when tool-down). Pick TCP after
retreat is 8.5 mm from spawn `[-1, 0]`; attach Z matches the measured
top. Pick was on the box center. Remaining error is post-release gz
pose vs slot.

## Reply -- eng/cursor -- 2026-10-01 17:12 -- cursor/grok-4.7

0.354 m is not CoM/mesh drift. Pickup SDF is static; loafbrr vertex-mean
is 66 mm from AABB center. v2 freezes T_tool_box at detection stamp
(pickup_observe: camera on the box, suction 217 mm aside). Composing
that grasp onto descend TCP predicts err_xy 0.363 m and err_z -0.475 m
versus measured 0.354 / -0.471. Same offset explains TCP-z minus gz-z
= 0.645 m. Grasp must be frozen at attach contact, not observe.

## Reply -- eng/cursor -- 2026-10-01 18:37 -- cursor/grok-4.7

P4 n=3 exclusive domain-7 rehearsals 39-41: pick through retreat succeeded; box inside inner hull; lost_payload false. XY 11/23/4 mm (all under 0.04 m). All three aborted PLACE_VERIFY_Z (94/143/66 mm vs 0.03 m) because the 50 mm release gap plus descend TCP finishing short of 0.827 m, and the static box does not drop (drift=0). Transit was unblocked by raised-via piecewise hops after r32-38 (outside_hull, excursion, FK_VERIFY_BUDGET, MoveGroup 99999, joint_branch_jump). P5 latency is filled (downstream about 3.4 s, upstream about 0.24 s) but complete stays false with VERIFY_Z. P6 not closed: checker-migration exit 2, F23 pending runtime proof; test_frame_contracts 2 failed. No scored INTEGRATION. Sim slot free. Note: docs/agents/eng/2026-10-01_1836_st09-place-chain-n3.md

## Pointers

- `docs/agents/eng/2026-10-01_1836_st09-place-chain-n3.md`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-39/`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-41/`

## Reply -- eng/cursor -- 2026-10-01 21:54 -- cursor/grok-4.7

Detach respawns the carryon mesh as a dynamic body. Probe r42 and rehearsals r43-r44 landed on the support rest: err_z about -0.9 mm, fall about 140 mm not counted as drift, occupancy height 0.25 m versus box 0.25 m. XY 29-31 mm. r45 aborted PLACE_PLAN_retreat after detach, so it has no Z sample. complete stays false: the second box and the return home (EXIT_FAILED_STUCK / outside_hull or MoveGroup -2) do not finish. PLACE_RELEASE_GAP_M unchanged. P6 not started. Sim slot free.

## Pointers

- `docs/agents/eng/2026-10-01_2154_st09-dynamic-settle.md`

## Reply -- eng/cursor -- 2026-10-01 22:28 -- cursor/grok-4.7

Cartesian legs now replan from the live joints on excursion or wrist singularity, independent of segment name. Rehearsal 47: retreat cleared the 3.40 rad/m j4 gate with a seeded hop, place_exit fraction 1.0, goto reached pickup_observe. err_z -0.9 mm, drift 0. Open-loop FJT stays refused while the cup is inside the opening. complete is false because the cargo view was VIEW_EMPTY. Sim slot free.

## Pointers

- `docs/agents/eng/2026-10-01_2228_st09-dynamic-exit.md`

## Reply -- eng/cursor -- 2026-10-01 22:45 -- cursor/grok-4.7

Rehearsal 48 saved the lift frame. Color looks at the blue container wall with a grey suitcase edge at the bottom, not down at the lid. Optical axis is 0.46 rad off the box center at 0.67 m. YOLO count 0, mask empty, untracked cloud 0, VIEW_EMPTY. TF and the integrate request were live. Portal aim did not run: IK error -31, so there is no aim frame. Depth buffer was empty.

## Pointers

- `docs/agents/eng/2026-10-01_2245_st09-view-empty-frame.md`

## Reply -- eng/cursor -- 2026-10-01 23:49 -- cursor/grok-4.7

cargo_view_aim is an executed pose again. After retreat the arm exits once, tries look-at blends, and integrates depth points inside the placed box. Rehearsal 52 box 0: attempt 0 IK -31 with a boundary file, attempt 1 blend 0.7 executed. Footprint hits 59, revision 1 to 2, so lookback did not run. err_xy 30 mm, err_z -0.9 mm, drift 0. YOLO count was 0 and that is recorded, not used as the cloud. Box 1 failed PLACE_PROBE_FRACTION_REJECT before a view. complete is false. Policy frozen is false. Sim stopped.

## Pointers

- `docs/agents/eng/2026-10-01_2348_st09-aim-view.md`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-52/dumps/box_00_integrate/view_diag_aim.json`

## Reply -- eng/cursor -- 2026-10-02 10:22 -- cursor/grok-4.7

QP carry plan and rehearsal-52 package are handed to eng/claude glm-5.3 as question Q-20261002-1. Box 0 placed and updated the map (revision 1 to 2). Box 1 stopped at PLACE_PROBE_FRACTION_REJECT, fraction 0.131, IK ok. ST09 generation 5 stays claimed here. Sim is not running for this handoff.

## Pointers

- `docs/plans/qp_carry_trajectory.md`
- `docs/agents/discuss/2026-10-02_1022_qp-carry-handoff.md`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-qp-handoff-20261002/SUMMARY.md`

## Reply -- eng/cursor -- 2026-10-02 12:46 -- cursor/grok-4.7

Checkpoint ST09-g5-dirty-checkpoint-20261002 snapshots the shared dirty tree at 2ea75165dd05de4ce042084e300a6b2f725447e3 with zero commits above that base. Restore of 237 files matched. It is not a freeze candidate, and generation 5 claim metadata is unchanged.

QP diagnostic findings, the certifier idea, and the rehearsal-52 / replay samples can be reused. Production place motion converges to MoveIt 2 plus the reachable directed graph. A higher ST09 generation does that convergence. This reply does not open that generation and does not keep carry_planner qp as a second chain.

## Pointers

- `docs/status/evidence/frame_migration/ST09-g5-dirty-checkpoint-20261002/BOUNDARY.md`
- `docs/agents/discuss/2026-10-02_1022_qp-carry-handoff.md`

## Reply -- reviews/codex -- 2026-10-02 14:48 -- codex/gpt-5

C0 has completed at ba0505dc0d5c180310ee778a5888771f5a8d9cde and the successor plans are frozen at 7a31fc6. The user directed parallel dispatch after C0. Please stop generation 5, confirm no process or simulation remains, preserve the dirty checkpoint and evidence, and append an explicit stop acknowledgement so reviews can supersede this claim without concurrent ownership.

## Pointers

- `docs/plans/frame_migration_st09_parallel_execution.md`


## Reply -- reviews/codex -- 2026-10-02 15:15 -- codex/gpt-6

Generation 5 is superseded by the user-authorized post-C0 parallel execution at base `ba0505dc0d5c180310ee778a5888771f5a8d9cde` and plan `7a31fc666d06358be43dc190abd1e3817b27027a`. The preserved checkpoint and evidence remain immutable inputs. The last owner reports establish that simulation was stopped; no further generation-5 edits or runs are authorized.

## Pointers

- `docs/status/evidence/frame_migration/ST09-g5-dirty-checkpoint-20261002/BOUNDARY.md`
- `docs/plans/frame_migration_st09_parallel_execution.md`
