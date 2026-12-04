# 2026-09-15 -- Elfin real trajectory control review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Treat the site failure as two separate defects. Prevent CPS parameter rejection
by reading the controller limits and validating the entire command before any
motion. Remove stop-start execution by replacing sequential `HRIF_WayPoint`
RPCs with a controller-buffered trajectory interface. Do not add LQR or MPC to
the current TCP command path: the vendor controller already closes the joint
loops, while the observed defect is command validation and queue semantics.

## Recommendation

1. Immediate safety fix: on connection call `HRIF_ReadJointMaxVel`,
   `HRIF_ReadJointMaxAcc`, and `HRIF_ReadJointMaxJerk`; keep a configurable
   safety margin; preflight every point and reject the whole ROS goal before
   motion if any generated command is outside the observed controller domain.
   Do not call `HRIF_SetJointMaxAcc` as an application workaround. Until the
   limits are read and the current 80 deg/s^2 patch is hardware-qualified, use
   the already accepted 60 deg/s^2 profile and constrain velocity below it.
2. Production execution: resample the MoveIt trajectory to a fixed 20 ms grid
   and prototype the SDK's buffered `ServoEsJ` path with 0.2 s lookahead. Push
   bounded batches (the SDK documents at most 500 points), refill according to
   `HRIF_ReadServoEsJState`, preserve the exact final point, and implement
   cancel/underrun as a controlled stop. Separate telemetry from the command
   cadence so CPS reads and logging cannot delay the setpoint stream.
3. Fallback: if the installed controller firmware does not safely support
   `ServoEsJ`, use `MovePathJOL` or controller-side `MovePathJ` for whole-path
   queuing. Re-check swept-path deviation because controller-side filtering and
   retiming no longer preserve MoveIt's exact time parameterization.
4. Keep the final suction descent as a slow, exact-stop segment. Add contact or
   vacuum confirmation separately if the task needs surface adaptation. Only
   consider impedance/admittance, LQR, or MPC after a supported deterministic
   servo/force interface and the required force/pose feedback exist.

## Acceptance

- Limit qualification: record the six joint velocity, acceleration, and jerk
  limits returned by the actual controller and the CPS/controller versions;
  command-side limits stay at or below 80% of the returned minima unless a
  separately approved machine profile says otherwise.
- Preflight regression: malformed or over-limit goals produce zero motion and
  a specific action error; valid goals never produce CPS 40083.
- Dry-run motion matrix: `pre_grasp`, `approach`, and `attach` on the real cell,
  10 repetitions each at the conservative profile, then 10 full dry cycles.
  Require 30/30 segment successes and 10/10 cycle successes, zero CPS errors,
  zero command-buffer underruns, final TCP error at most 5 mm, and no internal
  zero-speed interval of 80 ms or longer using the same 2 deg/s deadband as the
  2026-09-15 analysis.
- Buffered-backend tracking: with desired samples and actual joints captured at
  at least 100 Hz, require maximum per-joint path error at most 2 degrees and
  final per-joint error at most 0.5 degrees. Preserve command timestamps,
  actual joints, CPS return codes, buffer state/index, TCP FK, and network
  timing for every failed case before teardown or rerun.
- Loaded suction qualification follows only after dry runs pass: 10/10
  standardized fixture contacts must reach the attach endpoint, assert vacuum,
  and retreat without a CPS error. Stop immediately on collision, protective
  stop, or a contact-height error above the fixture's approved tolerance.

## Risks

- The measured accepted acceleration domain is only `[60, 108)` deg/s^2;
  `MAX_ACCEL_DEG=80` is plausible but remains unverified on this controller.
- Increasing ROS-side send frequency without a fixed-period buffered API can
  increase jitter and queue faults. Frequency must match the negotiated servo
  period; it is not an unrestricted throughput knob.
- `ServoEsJ` capability and stop semantics must be verified against the exact
  site firmware before loaded motion. `MovePathJOL` is a fallback, not assumed
  equivalent to MoveIt's timed trajectory.

## Pointers

- `docs/status/evidence/site_replay/20260915_0915/RESULT.md`
- `deployment_ws/src/elfin_trajectory_executor/elfin_trajectory_executor/huayan_interface.py`
- `third_party/huayan_python_sdk/CPS.py`
- `SDK_sample/CppLinux_SDK/src/Sample_Servo.cpp`
- `SDK_sample/CppLinux_SDK/include/HR_Pro.h`
