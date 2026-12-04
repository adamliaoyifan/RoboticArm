# 2026-10-04 -- ST09-I ground-spawn camera repro

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open
- parent: FRAME-MIGRATION-20260929
- subtask: ST09-I
- base_revision: 14b65272be0c42f35e49adc9d8f42dbeaf8fa238
- started_at: 2026-10-04T09:07:00+08:00
- completed_at: n/a

## Summary

Reproduced the ground-spawn observe view with the camera at world
`(1.0, 0.0, 1.9)`. Depth sees the carryon at the image center. The
semantic segmenter does not box it. The only cargo box is a right-edge
gripper strip, which acceptance clears, so the cargo cloud stays empty.

## Evidence

`/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g2_ground_camera_repro_20261004/`

- `rgb.png`, `rgb_box_vs_yolo.png`, `depth_colormap.png`, `stages.png`
- `report.json`

Camera error against `(1, 0, 1.9)` was 0.1 mm. Spawned carryon center
`(1.0, 0.0, 0.119)`. Image-center depth lands on the lid
`(0.986, 0.054, 0.248)`. Suitcase pixels are `u=266..374`, `v=128..210`.
The only detection is bbox `[594, 64, 640, 237]`, confidence 0.41,
`predicate_unavailable_edge_strip` on the snapshot and `outside_workspace`
on earlier frames of the same box. Cleared cargo pixels are 7958, equal
to that bbox area. Mask labels are background and robot arm.
`cargo_count=0`, `cargo_unraised_drop=0`, untracked cloud width 0.

A ray through the suitcase onto `workspace_plane_z=0.86` hits `(1, 0)`,
2.0 m from `workspace_center_xy=[-1, 0]` (accept radius 0.65 m). That
gate would also reject a correct suitcase box. No threshold was changed.
The stack was stopped after the capture.

## Pointers

- `docs/status/evidence/agent_contract_repair/20261117/originals/docs/agents/eng/2026-10-04_0920_st09-i-g2-ground-camera-repro.md`

## Requirement

Historical task context: `docs/agents/discuss/2026-10-04_0824_st09-i-finish-g2-cursor-g3.md`. This is a provenance reference, not a new requirement.

> Continue ST09-I from the documented G2 single-box handoff in /tmp/elfin-st09-converge-i: test and commit detector instrumentation, rebuild install-st09, run G2 run4, add 1-box verdict support, pass G2, then proceed to G3 M3 under the existing acceptance contract.

## Result

Original note excerpt; retained as a historical claim, not a new task verdict.

> Reproduced the ground-spawn observe view with the camera at world
> `(1.0, 0.0, 1.9)`. Depth sees the carryon at the image center. The
> semantic segmenter does not box it. The only cargo box is a right-edge
> gripper strip, which acceptance clears, so the cargo cloud stays empty.
