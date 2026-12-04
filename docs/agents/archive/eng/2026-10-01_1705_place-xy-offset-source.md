# 2026-10-01 -- place XY offset is not plan or pick-center

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open
- parent: FRAME-MIGRATION-20260929
- subtask: ST09
- base_revision: 2ea75165dd05de4ce042084e300a6b2f725447e3
- started_at: 2026-10-01T17:04:00+08:00
- completed_at: n/a

## Summary

The 0.354 m place `err_xy` is box-center versus slot rest, not TCP versus
the planned waypoint. Descend `suction_contact_frame` and `suction_panel`
XY both match the plan. Pick TCP sits 8.5 mm from the spawn center.

## Requirement

Decide whether the observed offset is a wrong place waypoint or a
pick-time off-center grasp. Confirm suction panel XY versus plan XY.
If those match, check whether pick TCP was the box center.

## Changed

- none

## Verification

- Rehearsal-30 descend: plan `[1.005156, -0.534954]`, contact after
  `[1.005163, -0.534957]`, dxy 7e-6 m. Panel reconstructed from URDF
  `xyz="0 -0.286 0"` rpy `π/2`: `[1.005015, -0.534951]`, dxy to plan
  0.14 mm. Contact +Z is world -Z.
- Pick after retreat (same XY as attach): contact
  `[-1.00257, -0.00811]` versus spawn `[-1.0, 0.0]`, dxy 8.5 mm. Attach Z
  matches platform 0.86 + measured h 0.247. `vac_attach` succeeded.
- not run: live `box_gz` during pick/place; tf_trace left it null.

## Result

- blocked: waypoint and pick centering are not the 0.354 m source. The
  remaining mismatch is post-release gz model pose versus slot rest.

## Pointers

- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-30/dumps/trial_00_PLACE_VERIFY_XY/segments.jsonl`
- `src/luggage_description/urdf/suction_panel_mount.urdf.xacro`
