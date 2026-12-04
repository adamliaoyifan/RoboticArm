# 2026-10-01 -- 5 mm place release gap (rehearsal-29 still floor-through)

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open
- parent: FRAME-MIGRATION-20260929
- subtask: ST09
- base_revision: 2ea75165dd05de4ce042084e300a6b2f725447e3
- started_at: 2026-10-01T11:08:01+08:00
- completed_at: n/a

## Summary

Added `PLACE_RELEASE_GAP_M=0.005` to v1 and v2 descend TCP (slot rest pose
unchanged). Offline tests pass. Exclusive rehearsal-29 applied the +5 mm lift
and still aborted `PLACE_VERIFY_XY` with the box on world ground.

## Requirement

User-directed 5 mm release gap on descend contact TCP only. Confirm sim
attach/release is kinematic `set_pose` follow plus MoveIt attach, then test
one exclusive non-scored domain-7 rehearsal. Do not lift ComputePlacement
`pose_world`. Do not rewrite `vacuum_backend.py`.

## Changed

- `src/luggage_planning/luggage_planning/waypoint_generator.py`
- `src/luggage_planning/luggage_planning/place_tcp.py`
- `src/luggage_planning/test/test_waypoint_generator.py`
- `src/luggage_planning/test/test_frame_migration_selector.py`

## Verification

- `python3 -m pytest src/luggage_planning/test/test_waypoint_generator.py src/luggage_planning/test/test_frame_migration_selector.py::TcpMatrix::test_place_legs_use_tcp_and_distinct_lifts src/luggage_planning/test/test_st09_typed_build.py::test_place_build_typed_output -q --tb=short`: 38 passed.
- Copied both modules into `/tmp/elfin-st09-g3/install/luggage_planning/local/lib/python3.10/dist-packages/luggage_planning/` (sha256 match).
- `scripts/frame_migration_st09_rehearsal.sh --install /tmp/elfin-st09-g3/install --out docs/status/evidence/frame_migration/ST09-g5-rehearsal-29`: driver_exit 1, first box `PLACE_VERIFY_XY`.
- Descend TCP world Z 0.778135 (rehearsal-28) → 0.783230 (rehearsal-29), delta +5.095 mm. Insert/retreat shifted with it. Traverse stayed the selector splice (0.827 m).
- Slot rest still `[1.005, -0.535, 0.65358]`. Implied gz after detach `z=0.140` (`err_z=-0.5135`, `err_xy=0.354`), same world-ground rest as 28. `inside_inner_box=false`.
- `box_gz` is null in the place tf_trace; abort skips `extras["verify"]`. Z/XY reconstructed from `err_*` versus slot.
- Sim slot released: `stop_sim.sh` reports no launch and no leftover stack.

## Result

- open: 5 mm gap is live; P4 first-box verify still fails. Next lever is hang
  compensation on descend (atlas notes GT hang ~5 mm low; rehearsal has
  `atlas_enabled:=false` so `target_z_lift_m=0.008` never applies), not a
  larger release gap.

## Pointers

- `docs/agents/discuss/2026-10-01_1104_frame-stage-09-g5-cursor-handoff.md`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-29/`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-28/`
