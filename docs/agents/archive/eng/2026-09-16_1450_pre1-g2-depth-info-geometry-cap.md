# 2026-09-16 -- PRE-1 G2 depth CameraInfo key and geometry dt cap

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: TASK-20260916-PRE
- subtask: PRE-1
- base_revision: 68e37781ebf6cd5827211a1b1f7f669ee3bfe751
- started_at: 2026-09-16T14:42:22+08:00
- completed_at: 2026-09-16T14:47:55+08:00

## Summary

Fixed the PRE-1 blocking lookup: depth CameraInfo is nearest to the depth
stamp, not the RGB stamp. `paired_exact` remains co-stamp identity.
`geometry_ok` may be true for a non-exact pair when the motion gate accepts
and `depth_dt <= camera_geometry_max_depth_dt_sec` (default 0.005).

## Requirement

Line review `docs/agents/reviews/2026-09-16_1427_pre1-line-review.md`.
Reproduce RGB 1.200 / depth 1.201 / depth infos 1.199 and 1.201 emitting
`depth_info_stamp=1.201`. 1 ms pair under a stable gate is geometry_ok;
10 ms at the default cap is not. Four YAML profiles declare the cap.

## Changed

- `src/luggage_perception/luggage_perception/sensor_preprocessor.py`
- `src/luggage_perception/scripts/sensor_preprocessor_node.py`
- `src/luggage_perception/config/sensor_preprocessor.yaml`
- `src/luggage_perception/config/preprocessor_d555_live.yaml`
- `src/luggage_perception/config/preprocessor_d555_site.yaml`
- `deployment_ws/src/elfin_trajectory_executor/config/preprocessor_d555_replay.yaml`
- `docs/architecture/sensor_data_pipeline.md`
- `src/luggage_perception/test/test_sensor_preprocessor.py`
- `src/luggage_perception/test/test_d555_backend_contract.py`

## Verification

- `python3 -m pytest src/luggage_perception/test -q`: 832 passed, 1 skipped,
  44 subtests (PRE-1 baseline 827 passed; five new cases).
- `python3 -m pytest deployment_ws/src/elfin_trajectory_executor/test -q`:
  61 passed.
- No Gazebo.

## Result

- pass at `7d6d59aaa543cf75951ed6da980fff1ccde2dbea`.

## Pointers

- `docs/agents/discuss/2026-09-16_1441_pre1-g2-depth-info-geometry-cap.md`
- `docs/agents/reviews/2026-09-16_1427_pre1-line-review.md`
- `docs/agents/discuss/2026-09-16_1258_pre1-honest-rgbd-pairing.md`
