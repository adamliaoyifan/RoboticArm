# 2026-09-16 -- DSIM-2 generation 2 pickup observe geometry

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: D555-SIM-DEPTH-20260909
- subtask: DSIM-2
- base_revision: 6339e00c5bdd7bf3a5ec22b2a0e70490a04c18cb
- started_at: 2026-09-16T23:30:31+08:00
- completed_at: 2026-09-16T23:43:50+08:00

## Summary

DSIM-2 generation 2 passed on `e15d6e1`. The existing sim `pickup_observe` pose already clears optical Z, FOV margin, valid-depth, settle, and `min_support_points=80` for every lying catalog model, so the named pose was not retuned.

## Requirement

- Measure then requalify `pickup_observe` for carryon/standard/large after the DSIM-1 640x360 profile. Do not lower the 0.26 m near clip or change extrinsics.

## Changed

- `scripts/dsim2_observe_geometry.py`
- `src/luggage_gazebo/test/test_dsim2_observe_geometry.py`
- `src/luggage_gazebo/CMakeLists.txt`

## Verification

- `python3 -m pytest -vv src/luggage_gazebo/test/test_dsim2_observe_geometry.py`: 4 passed.
- C0 catalog at old pose: optical Z 0.66–0.73 m, valid-depth 1.0, margin 51–84 px, support inliers ≥16835, joint error 0.
- C1: no pose change.
- C2: standing 0.80 m at the old pose is 0.24 m and fails the 0.30 m gate; 0.20 m synthetic depth yields zeros.

## Result

- pass at `e15d6e16b4684abd833aa8342f27a7c22b4eee25`.

## Pointers

- `docs/agents/discuss/2026-09-16_2328_d555-sim-dsim2-g2-observe-geometry.md`
- `docs/status/evidence/d555_sim_depth/dsim2_20260916_2330/`
- worktree: `/home/adamliao/work/elfin_humble_ws_dsim1`
