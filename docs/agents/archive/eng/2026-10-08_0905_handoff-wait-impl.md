# 2026-10-08 -- Leg handoff wait, timeout code, boundary capture

- role: eng
- agent: cursor
- model: claude-sonnet-5.5
- cli: cursor
- status: done

Follows `docs/agents/eng/2026-10-08_0845_run08-handoff-offline.md` and the
decision `docs/agents/reviews/2026-10-08_0844_st09-handoff-wait-decision.md`.
Commits `bd9a139` (gate) and `94a320a` (topic fix) on
`integration/st09-converge-i-g3-fix`. `install-st09` rebuilt; manifest
`checked=245 problems=0 commit=94a320a8 dirty=0`. Controller tolerance not
changed. Executor start gate stays 0.01 rad.

## What changed

- `luggage_gazebo/handoff_settle.py` (pure, injected clock): continuity check,
  then bounded wait. `HANDOFF_ENDPOINT_MISMATCH` for a structural mismatch,
  `HANDOFF_SETTLE_TIMEOUT` for expiry, abort reason passthrough.
- `place_smoke_driver.py`: `_execute_segment` typed branch calls
  `_await_leg_handoff` before submitting leg N+1. The previous endpoint is the
  typed segment actually submitted (`_note_leg_submitted`), not the planned
  route. Wait polls `rclpy.ok()`, vacuum hold on carrying legs, and
  `CheckExecutionAdmission` once per second. No motion is sent. The executor's
  own start check still runs at submission.
- Policy (rehearsal only): 6 s monotonic from the action success result; all
  six `|velocity| <= 0.01 rad/s`; both endpoints within 0.01 rad; hold 0.3 s
  of fresh, strictly advancing, name-aligned samples; sample gap >0.25 s
  resets the hold; newest sample older than 0.5 s cannot be ready; missing or
  non-finite velocity is never zero. Not a measured bound, not hardware-approved.
- Added a second stillness test, the finite difference of positions over the
  hold window (<= 0.01 rad/s). Reason below.
- Capture: per-leg handoff record in `trial.json` extras (`handoffs`), full
  record as `handoff.json` on refusal (samples with per-joint residuals, policy,
  continuity, action result times, controller reference window). Bag now
  records `/elfin_arm_controller/controller_state`.
- `descend -> retreat` is skipped (retreat owns that handoff). A leg without a
  timed endpoint on either side is recorded `skipped: no_timed_endpoint`, not
  silently passed.

## Offline behaviour tests

`test_handoff_settle.py` (30) and `test_handoff_driver_gate.py` (14), real
`_execute_segment` typed branch with a fake typed client. Cases: already
settled, delayed convergence (synthetic Run08 tail: 0.298 rad short, 0.077
rad/s, reported velocity -0.0007), never converging, oscillating at the
threshold, in-tolerance but moving, in-tolerance with velocity above limit,
missing/partial/NaN velocity, stalled / duplicated / reordered / gapped
feedback, near only one endpoint, shuffled joint order, endpoint mismatch,
cancellation, vacuum loss, admission revoked, tolerance 0.0101 refused. Every
refusal leaves zero next-leg submissions; success exactly one. Mutation check
removing the finite-difference test, the stale-feedback test, the tolerance
default or the continuity branch each fails the suite. The synthetic tail
tests the algorithm, not the historical trajectory (Run08's previous last knot
was never captured).

Regression: `src/luggage_gazebo/test` 357 passed, 4 failed. The same 4 test IDs
fail at `f544800` (frame_migration_tools admission lifecycle,
payload_attachment_gate return flow, planning_request_capture, verify_selected
map admission). `tests/st09_parallel/PD`: 8 failed / 7 errors, deploy-asset
tests, not touched by this change and not compared against `f544800`.

## One non-scored verification (not a campaign)

`handoff_verify01`: `s5_m3_run.sh --n 1 --sequence carryon`, deploy scene,
confirmation gate on, domain 7, headless, commit `bd9a139`, dirty 0. Stack
stopped by the script (teardown 62 s); no residual sim processes afterwards.
One `/clock` publisher during the run. Camera and inference rates were not
recorded. Evidence (local, gitignored):
`docs/status/evidence/two_box_confirm/2026-10-08_handoff_verify01/`.

Dump matrix for this run: T0 manifest + summary; T1 per-leg `handoffs` in
`trial.json` (all 9 legs); T2 `handoff.json` full record only on refusal;
bag with `/joint_states` and controller_state; budget bag 104 MB (cap 1 GiB).

Observed (direct): 1 box placed, `fail_code ""`, verdict not scored for
reliability. 9 handoffs: 8 `ready`, 1 `skipped` (descend -> retreat). No
timeout, no mismatch, no abort. Added wait (loop time) 0.003-0.588 s per leg.
Continuity between submitted knots was <= 9.8e-5 rad at every join.

- `transit -> traverse`: at the action result the arm was 0.072 rad from the
  next first knot and needed about 1.2 s (result to in-tolerance) to arrive.
  The wait loop only began about 1.2 s after the result (driver work between
  legs), so in this run the old code would have submitted at roughly the
  moment the arm arrived; the margin is thin, and it is the same mechanism as
  Run08 at small size.
- Reported `/joint_states` velocity during that settle was erratic
  (0.001 to 0.17 rad/s, positive), not a faithful rate. This is why velocity
  alone is not used.

## Findings that change earlier statements

1. The topic `/S20/elfin_arm_controller/controller_state` has no publisher;
   `/elfin_arm_controller/controller_state` does (50 Hz, one publisher). The
   verification run recorded the controller window as `available: false` with
   an explicit reason, which exposed this. Fixed in `94a320a`. The fix is
   verified at message-parse level (real `JointTrajectoryControllerState`)
   and by a live probe of the topic, but no recorded run has yet carried the
   controller reference through a handoff.
2. On an idle arm the live `feedback` equals `reference` (error ~1e-14), as
   `open_loop_control: true` implies. If that also holds while moving, the
   controller's goal-tolerance test is vacuous and "success" fires at the
   reference's end time. This withdraws the 0.30 rad tolerance explanation
   offered as a candidate in the 0845 note (the 0.2979 vs 0.30 coincidence
   is not a mechanism). Verified idle only, not during a trajectory.
3. Measured joint position must come from `/joint_states`; controller_state
   `feedback` cannot supply "actual".

## Not demonstrated

- The timeout, mismatch, abort and `handoff.json` paths ran only offline, not
  live. No live case exceeded 0.6 s of added wait, so nothing shows the 6 s
  bound is adequate; the Run08 26 s transit tail (4.08 s) was not reproduced.
- Why joint 2 lags the reference by about 0.3 rad at the end of a long
  trajectory, and whether that exceeds the certified tracking assumption, is
  still open. Waiting for arrival does not answer it.
- The driver process aborted at exit (`terminate called without an active
  exception`, rc 134) after `summary.json` was written. 1 of 59 recorded
  `driver_end` events has rc 134; cause unattributed, no claim about this
  change either way.
- Success rate, stability, n=3, S6/S7: nothing signed.

## Next, unscheduled

Separate change (not made): investigate joint 2 lag against the controller
reference with a recorded run, then decide on tolerance. Needs the owner to
decide whether one more focused non-scored run is wanted to confirm the
controller reference capture with the corrected topic.

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> - `luggage_gazebo/handoff_settle.py` (pure, injected clock): continuity check,
>   then bounded wait. `HANDOFF_ENDPOINT_MISMATCH` for a structural mismatch,
>   `HANDOFF_SETTLE_TIMEOUT` for expiry, abort reason passthrough.
> - `place_smoke_driver.py`: `_execute_segment` typed branch calls
>   `_await_leg_handoff` before submitting leg N+1. The previous endpoint is the
>   typed segment actually submitted (`_note_leg_submitted`), not the planned
>   route. Wait polls `rclpy.ok()`, vacuum hold on carrying legs, and
>   `CheckExecutionAdmission` once per second. No motion is sent. The executor's
>   own start check still runs at submission.
> - Policy (rehearsal only): 6 s monotonic from the action success result; all
>   six `|velocity| <= 0.01 rad/s`; both endpoints within 0.01 rad; hold 0.3 s
>   of fresh, strictly advancing, name-aligned samples; sample gap >0.25 s
>   resets the hold; newest sample older than 0.5 s cannot be ready; missing or
>   non-finite velocity is never zero. Not a measured bound, not hardware-approved.
> - Added a second stillness test, the finite difference of positions over the
>   hold window (<= 0.01 rad/s). Reason below.
> - Capture: per-leg handoff record in `trial.json` extras (`handoffs`), full
>   record as `handoff.json` on refusal (samples with per-joint residuals, policy,
>   continuity, action result times, controller reference window). Bag now
>   records `/elfin_arm_controller/controller_state`.
> - `descend -> retreat` is skipped (retreat owns that handoff). A leg without a
>   timed endpoint on either side is recorded `skipped: no_timed_endpoint`, not
>   silently passed.

## Pointers

- `docs/agents/eng/2026-10-08_0845_run08-handoff-offline.md`
- `docs/agents/reviews/2026-10-08_0844_st09-handoff-wait-decision.md`
- `src/luggage_gazebo/test`
- `tests/st09_parallel/PD`
