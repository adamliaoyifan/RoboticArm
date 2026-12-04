# 2026-10-01 -- PLACE_RELEASE_GAP 50 mm (rehearsal-30)

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open
- parent: FRAME-MIGRATION-20260929
- subtask: ST09
- base_revision: 2ea75165dd05de4ce042084e300a6b2f725447e3
- started_at: 2026-10-01T16:55:00+08:00
- completed_at: n/a

## Summary

User set `PLACE_RELEASE_GAP_M` to 50 mm. Constant is live in v1 and v2.
Exclusive rehearsal-30 raised descend TCP by 50 mm versus the zero-gap run
and still aborted `PLACE_VERIFY_XY` with the same XY/rpy as rehearsal-28.

## Requirement

Change `PLACE_RELEASE_GAP` to 5 cm (50 mm). Slot rest pose stays unlifted.
Do not rewrite `vacuum_backend.py`. One exclusive non-scored domain-7
rehearsal after the install copy.

## Changed

- `src/luggage_planning/luggage_planning/waypoint_generator.py` (`PLACE_RELEASE_GAP_M = 0.05`)
- install copy of `waypoint_generator.py` and `place_tcp.py` under `/tmp/elfin-st09-g3/install/`

## Verification

- `python3 -m pytest src/luggage_planning/test/test_waypoint_generator.py src/luggage_planning/test/test_frame_migration_selector.py::TcpMatrix::test_place_legs_use_tcp_and_distinct_lifts -q --tb=short`: 37 passed.
- `scripts/frame_migration_st09_rehearsal.sh --install /tmp/elfin-st09-g3/install --out /tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-30`: driver_exit 1, first box `PLACE_VERIFY_XY`.
- Descend TCP world Z: 0.778135 (r28, 0 mm) → 0.783230 (r29, 5 mm) → 0.828038 (r30, 50 mm). Suction after descend 0.82932.
- Slot rest still `[1.005, -0.535, 0.65358]`. `err_xy` r28 and r30 are identical `0.3540138185791622`; r29 `0.3540245285795886`. Roll/pitch match to 1e-6 (`-0.21312`, `-0.01598`). Implied gz z 0.133 / 0.140 / 0.183: r30 minus r28 is +50.0 mm.
- Floor clearance at detach from TCP 0.829 minus mesh 0.25 is ~0.58 m, above `floor_z=0.53`. The remaining XY error does not move when the gap changes.
- `scripts/stop_sim.sh`: no launch and no leftover stack.

## Result

- blocked: 50 mm gap is live; first-box verify still `PLACE_VERIFY_XY`. The
  reported gz pose tracks descend TCP with a fixed XY/rpy offset; raising
  the gap only raises Z by the same amount.

## Pointers

- `docs/agents/discuss/2026-10-01_1104_frame-stage-09-g5-cursor-handoff.md`
- `/tmp/elfin-st09-g3/docs/status/evidence/frame_migration/ST09-g5-rehearsal-30/`
- `/tmp/elfin-st09-g3/src/luggage_planning/luggage_planning/waypoint_generator.py`
