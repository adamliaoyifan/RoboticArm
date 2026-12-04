# 2026-10-01 -- ST09 lift view is the wall, not the lid

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open
- parent: FRAME-MIGRATION-20260929
- subtask: ST09
- base_revision: 2ea75165dd05de4ce042084e300a6b2f725447e3
- started_at: 2026-10-01T22:38:00+08:00
- completed_at: n/a

## Summary

Rehearsal 48 saved the lift color and mask that r47 did not. The camera
is looking at the container wall. A grey suitcase edge sits at the bottom
of the frame. YOLO count is 0 and the mask is empty, so the untracked
cloud stays empty and integrate returns `VIEW_EMPTY`. The portal aim
did not run: IK error -31.

## Requirement

- Capture bounded color, mask, depth-availability, optical-axis, range, and
  detector diagnostics for every attempted post-place observation so an empty
  cargo integration can be attributed to viewpoint, perception, or IK.
- Attempt the portal aim only after the lift view produces no sensor-occupied
  cells; accept a view only when measured integration produces at least one
  sensor-occupied cell, otherwise preserve the evidence and keep the rehearsal
  blocked.

## Changed

Worktree `/tmp/elfin-st09-g3`.

- `cargo_view_integration.py`: `optical_axis_angle_rad`.
- `cargo_map_integrate_eval_driver.py`: each integrate view writes
  `{view}_color.png`, `{view}_mask.png`, depth when the buffer has a
  frame, and `view_diag_{view}.json` (axis angle, range, YOLO count).
  If the lift cloud has no sensor cells, `_aim_from_portal` runs and
  its cloud is integrated. The first view with `n_sensor_occupied >= 1`
  is the one that counts.

## Verification

- `unittest test_cargo_view_integration.py`: 23 passed.
- Rehearsal 48, domain 7, no GUI. Lift: axis angle 0.463 rad, range
  0.670 m, `yolo_count` 0, `cloud_n` 0, `filter_source` `hold_track`,
  `VIEW_EMPTY`. Files `lift_color.png`, `lift_mask.png`. Depth buffer
  empty. Aim: `IK failed error_code=-31 (no pose-constraint fallback)`,
  so no aim frame. Sim slot released.

## Result

- blocked: the empty cloud is the lift viewpoint. The lid is not what
  the camera is looking at, and YOLO emits nothing. Aim did not provide
  a second view.

## Pointers

- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-48/dumps/box_00_integrate/lift_color.png`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-48/dumps/box_00_integrate/lift_mask.png`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-48/dumps/box_00_integrate/view_diag_lift.json`
