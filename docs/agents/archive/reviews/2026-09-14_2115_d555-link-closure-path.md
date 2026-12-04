# 2026-09-14 -- D555 link closure path

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Cancel the obsolete HE-1 mechanical-datum requirement without claiming that
generation 2 passed. The product contract uses `camera_link` as the calibrated
anchor and an identity `camera_link` to `d555_link` ROS alias; an authoritative
D555 housing-origin to left-IR transform is optional mechanical audit data and
does not gate perception, planning, or the locked ChArUco Layer 3. A replacement
HE-1 generation is unnecessary unless release policy explicitly asks for a new
frame-contract certification task.

## Acceptance

- The normative architecture explicitly distinguishes the ROS frame alias,
  calibrated optical transform, and approximate visualization envelope.
- Existing source tests and HB-1 evidence verify the identity edge, expanded
  URDF, driver child frames, optical-transform invariance, and lack of a
  production dependency on a housing-origin datum.
- HE-1 generation 2 is cancelled, not rewritten as passing; its claimed owner
  acknowledges the stop before its mailbox row is removed.
- HE-2 is either cancelled if no further calibration audit is wanted, or
  superseded with CAD comparison made diagnostic rather than pass-gating.
- No `cam_mount_*`, Livox, flange, D555 collision-envelope, or production
  threshold value changes as part of this closure.

## Risks

- Publishing the same TF edge from both robot_state_publisher and the camera
  driver would create a duplicate-authority defect; verification must check
  ownership of each edge, not only frame names.
- Cancelling the old task is not equivalent to a passing result and must not be
  represented as one.

## Pointers

- `docs/architecture/eef_sensor_frames.md`
- `docs/plans/d555_handeye_calibration.md`
- `docs/agents/discuss/2026-09-09_1218_d555-handeye-he-1-generation2.md`
- `docs/agents/discuss/2026-09-09_1219_d555-handeye-he-2-generation2.md`
- `docs/status/evidence/d555_bringup/20260908_1951_hb1/SUMMARY.md`
- `src/luggage_description/urdf/realsense_d435.urdf.xacro`
