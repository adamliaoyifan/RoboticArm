# 2026-10-01 -- ST09 dynamic settle; occupancy height matches

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open
- parent: FRAME-MIGRATION-20260929
- subtask: ST09
- base_revision: 2ea75165dd05de4ce042084e300a6b2f725447e3
- started_at: 2026-10-01T21:26:00+08:00
- completed_at: n/a

## Summary

Place detach now deletes the static carry mesh and respawns the same mesh
as a dynamic body at the release pose. The box falls onto the container
support. `err_z` is the settled center versus the slot support rest, not
the planned release height. `PLACE_RELEASE_GAP_M` is unchanged. After
`VERIFIED`, the cargo-map column height must sit within one 0.05 m voxel
of the suitcase height.

Probe r42 and rehearsals r43-r44 landed. Occupancy height was 0.25 m
against a 0.25 m box. r45 detached, then `PLACE_PLAN_retreat` aborted
before verification. `complete` stays false: the rehearsal requires two
full cases, and the return home still fails.

## Requirement

- Dynamic body only after vacuum-off. Carry stays static.
- Score Z against support rest after settle. Residual drift excludes the fall.
- Occupancy height versus suitcase height, one voxel.
- One domain-7 probe, then n=3. No P6, no scored INTEGRATION, no 10 mm lift.

## Changed

Worktree `/tmp/elfin-st09-g3`, branch `implementation/frame-migration-st09-g3`.

- `src/luggage_description/luggage_description/suitcase_visual.py`
  `pickup_visual_sdf(..., static=True)` by default; detach passes `static=False`.
- `src/luggage_gazebo/luggage_gazebo/place_metrics.py`
  sparse settle window.
- `src/luggage_gazebo/scripts/place_smoke_driver.py`
  remove/create at the release pose, then residual drift.
- `src/luggage_perception/luggage_perception/cargo_view_integration.py`
  `footprint_sensor_height` / `occupancy_height_matches`.
- `src/luggage_gazebo/scripts/cargo_map_integrate_eval_driver.py`
  `OCC_HEIGHT` when the column and the box differ by more than one voxel.
- Install copies under `/tmp/elfin-st09-g3/install` updated for the rehearsals.

## Verification

- `python3 -m unittest` `test_suitcase_visual.py`, `test_place_metrics.py`,
  `test_cargo_view_integration.py`: passed (54, then 10 after the settle fix).
- `bash scripts/frame_migration_st09_rehearsal.sh --install /tmp/elfin-st09-g3/install`:
  domain 7, no GUI/RViz, scoring_writes false. Sim slot released after each run.

Box 0 (carryon). `dynamic_body=dynamic`. Occupancy is the sensor column
`height_above_floor` median versus catalog height 0.25 m.

| run | err_xy m | err_z m | drift m | fall m | occ m | settled | fail_code | complete |
|---|---|---|---|---|---|---|---|---|
| r42 probe | 0.0290 | -0.00086 | 0.00010 | 0.140 | 0.25 | false | EXIT_FAILED_STUCK | false |
| r43 | 0.0291 | -0.00086 | 0.0 | 0.144 | 0.25 | false | EXIT_FAILED_RECOVERED | false |
| r44 | 0.0306 | -0.00086 | 0.0 | 0.146 | 0.25 | true | EXIT_FAILED_STUCK | false |
| r45 | — | — | — | — | — | — | PLACE_PLAN_retreat | false |

- r42/r43 `settled=false` is the sparse pose-query window (one sample, or
  two samples more than 0.4 s apart). r44 after the window fix:
  `window_move_m=0`. The landed `err_z` was already under 1 mm.
- XY is 29-31 mm, under the 40 mm gate. Z versus support rest is under 1 mm,
  under the 30 mm gate. The fall is about 140 mm and is not counted as drift.
- `measured_verification`, `measured_integration`, and `map_update` succeeded
  on r42-r44 box 0. `occupancy_height_ok` true.
- `complete` is false because evidence requires both carryon and standard
  through every stage. Box 1 did not: r43 `PLACE_PROBE_FRACTION_REJECT`,
  r44 `EXIT_FAILED_RECOVERED` with a null selector. Return home on box 0
  is `place_exit` / `outside_hull` or MoveGroup `error_code=-2`, so
  `return_complete` is false when the code is `EXIT_FAILED_STUCK`.
- r45: detach succeeded, retreat planning failed in about 40 ms
  (`PLACE_PLAN_retreat`, fraction 1.0, no new boundary). No Z or occupancy
  sample.
- not run: P6 checkers, scored INTEGRATION.

## Result

- blocked: the placed carryon rests on the support and the occupancy column
  matches the box height. The rehearsal `complete` flag is still false
  because the second box and the return home do not finish.

## Pointers

- `docs/agents/discuss/2026-10-01_1104_frame-stage-09-g5-cursor-handoff.md`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-42/`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-43/`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-44/`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-45/`
