# 2026-10-08 -- Run08 carrying TRAVERSE handoff, offline diagnosis

- role: eng
- agent: cursor
- model: claude-sonnet-5.5
- cli: cursor
- status: done

> Update: the 0.30 rad goal-tolerance candidate in "Mechanism" is withdrawn;
> see `2026-10-08_0905_handoff-wait-impl.md` (finding 2).

Commit `f544800`, no code changed, no sim run. Evidence (local, gitignored):
`docs/status/evidence/two_box_confirm/2026-10-08_m3_n3_run08/` -- `launch.log`,
`bag/` (`/joint_states`, `/clock`, `/vacuum/state`),
`dumps/trial_02_PLACE_PLAN_traverse/{segments.jsonl,replay/joint_ring.jsonl,state_timeline.jsonl}`.
Helper used for the cross-trajectory check: `/tmp/settle_tail.py` (not committed).

## Records kept separate

Run08 and Run09 are different failures. Run08: slot 15 certified, then carrying
TRAVERSE refused at execution handoff. Run09: planning budget exhausted for
box 3, no winner. Slot numbers are not comparable across the two requests.
Run07 passed n=2 under the frozen commit-mode criteria (coverage gate not
applied), not the original coverage gate. Run08's n=3 is unfinished.
S6/S7, stability and n=3 are not signed.

## Corrections to earlier notes

1. Run05 authorizing frame was `measure`. The hold/tracker attribution is
   withdrawn. The origin of the anomalous 1.256 m size is unresolved.
2. "Full-cell floor-through = 0" is a coarse 50 mm grid metric. It does not
   prove absence of geometric overlap and does not replace the independent
   5 cm same-layer clearance and collision checks. Coverage gate not applied
   is limited to commit-mode acceptance; `MAP_EVIDENCE_POINTS` is not
   equivalent to coverage.

## Observation: four-way alignment

Mismatch record (`launch.log:1641`, wall 1791391763.267), joint order
`elfin_joint1..6`, identical in the mismatch JSON, the ring and the bag.

| Joint | measured at gate | TRAVERSE first knot | delta (rad) |
|---|---|---|---|
| 1 | -2.218353 | -2.218311 | 0.00004 |
| 2 | -1.384024 | -1.212007 | **0.17202** |
| 3 | 1.872592 | 1.873460 | 0.00087 |
| 4 | -2.237264 | -2.237272 | 0.00001 |
| 5 | -1.566978 | -1.567003 | 0.00003 |
| 6 | -0.647528 | -0.647520 | 0.00001 |

Gate tolerance 0.01 rad. Measured vector equals ring sample stamp 360.17
(`joint_ring.jsonl`), so the gate read a fresh sample, not a stale one.

Timeline (sim stamp / wall):

| Event | Sim | Wall |
|---|---|---|
| transit-2 goal accepted | ~332.6 | 735.604 |
| controller "Goal reached, success!" | ~358.6 | 761.613 (duration 26.01 s, plan_sec 26.15) |
| TRANSIT -> TRAVERSE state | 360.166 | 763.20 |
| start gate fires | ~360.17 | 763.267 (1.65 s after "Goal reached") |
| ring ends (abort) | 361.82 | |

Joint 2 from the bag (`/joint_states`): -1.5109 at 358.6 (goal reached),
-1.3864 at 360.16, -1.2660 at 361.75, -1.2138 at 362.5, -1.2120 at 363.0.
Rate about 0.077 rad/s, linear, delivered as a staircase of ~0.17 s bursts.
Joints 1 and 3-6 are within 1 mrad of their final value the whole time.

## Diagnosis

- **Controller not converged: supported.** At "Goal reached" joint 2 was
  0.298 rad short of where it ended up, and it needed 4.08 s more to settle.
  The next leg was admitted 1.65 s after success, inside the settling window.
- **Adjacent trajectories discontinuous: not supported.** The arm's final
  settled joint 2 (-1.2120 at 363.0) equals the TRAVERSE first knot
  (-1.212007) to ~7 microrad, and the other five joints agree within 0.9 mrad.
  The certified route's join is continuous. Limit: the last knot of
  transit-2 itself was not captured (see gaps), so continuity is inferred
  from settled position, not read from the trajectory.
- **Stale state / joint mapping: not supported.** Name order identical in all
  three sources; five of six joints match; the gate sample is fresh and the
  arm was physically moving.

Cross-trajectory check (offline, bag + launch.log): deficit between the pose
at "Goal reached" and the pose after settling, for each controller goal whose
settle was measurable before the next goal.

| Run | Goals | Settle measurable | Deficit > 0.01 rad |
|---|---|---|---|
| 07 | 37 | 18 | 1 (0.029 rad, 0.61 s, 3.39 s trajectory) |
| 08 | 43 | 21 | 2: 0.023 rad (0.52 s, 3.4 s traj), **0.298 rad (4.08 s, 26.0 s traj)** |
| 09 | 41 | 19 | 1 (0.036 rad, 0.75 s, 3.38 s traj) |

The 26.0 s transit is the only trajectory over 12 s in these three runs. The
other cases settle within ~0.8 s and passed the 1.6 s handoff. About half of
the goals have no measurable settle (next goal followed within ~0.1 s), so
the table does not bound them.

## Mechanism (source-established vs inference)

- Source-established: `elfin_controllers_sim.yaml` (loaded through the URDF
  xacro) sets goal tolerance 0.30 rad on joints 1-4, 0.50 rad joint 5, 3.14
  rad joint 6, `goal_time` 5 s, `stopped_velocity_tolerance` 0.0. So the
  controller may report success with up to 0.30 rad residual error.
- Inference, not verified: the observed deficit 0.2979 rad is one 20 Hz
  action-monitor step (~0.004 rad at 0.077 rad/s) below the 0.30 tolerance,
  consistent with success firing the first monitor tick after joint 2 error
  fell under tolerance. The yaml also sets `open_loop_control: true`; whether
  the installed controller then compares reference or measured state was not
  checked, so this is a candidate explanation only.
- Unresolved: why joint 2 lags the commanded path by more than 0.3 rad at the
  end of a 26 s trajectory (candidates: payload/gravity load on joint 2,
  sim position-tracking rate limit; not tested).

## Gaps (incomplete evidence)

- `replay/manifest.json`: `capture_complete=false`, `replay_possible=false`,
  missing `last_boundary` (`/motion_planner/last_boundary` recorded 0 messages
  in the bag).
- The committed transit-2 trajectory (last point, time_from_start) and the
  controller's commanded reference are not in the dump. The ring begins at
  360.16, after "Goal reached" at ~358.6, so it does not show the settle tail.
- Not recorded: `/clock` publisher count, camera/inference rate for this run.

## Decision (not yet implemented)

The start gate stays at 0.01 rad. This is the same class as Run17c/d
(controller reported success before the certified knot was reached) but at a
different magnitude (0.298 vs 0.011 rad) and with no bound on the settle time.
Do not reuse the retreat wait as-is. Candidate fix, pending owner decision:
before submitting a certified-route leg, wait for measured joints to reach the
previous leg's final knot (all six joints, <= 0.01 rad, velocity-quiet),
bounded by a timeout derived from the observed tail (>= 4.1 s here) and failing
with a distinct code (for example `HANDOFF_SETTLE_TIMEOUT`) rather than
`QP_START_STATE_MISMATCH`. Separate question: whether the 0.30 rad sim goal
tolerance should be tightened. Prerequisite before any reproduction: capture
the committed trajectory last knot, the controller reference, and measured
joints from "Goal reached" through the next leg start (T2 window for the
execution boundary), so one rerun can settle the open mechanism.

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> Run08 and Run09 are different failures. Run08: slot 15 certified, then carrying
> TRAVERSE refused at execution handoff. Run09: planning budget exhausted for
> box 3, no winner. Slot numbers are not comparable across the two requests.
> Run07 passed n=2 under the frozen commit-mode criteria (coverage gate not
> applied), not the original coverage gate. Run08's n=3 is unfinished.
> S6/S7, stability and n=3 are not signed.

## Pointers

- `docs/status/evidence/agent_contract_repair/20261117/originals/docs/agents/eng/2026-10-08_0845_run08-handoff-offline.md`
