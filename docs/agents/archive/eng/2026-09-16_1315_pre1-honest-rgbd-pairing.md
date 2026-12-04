# 2026-09-16 -- PRE-1 honest RGB-D pairing and CameraInfo provenance

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: TASK-20260916-PRE
- subtask: PRE-1
- base_revision: 12dd65459c24c4d7b281076198a85765a020cabe
- started_at: 2026-09-16T12:58:37+08:00
- completed_at: 2026-09-16T13:15:00+08:00

## Summary

Defects 4 and 5 of the dirty-tree audit are fixed. A colour/depth pair that is
not exactly co-stamped is still emitted for 2D detection, but it now reports
`paired_exact=false`, forces `geometry_ok=false`, counts in `tolerance_pairs`,
and keeps both source stamps, so no consumer can mistake two exposures for one
acquisition. `CameraInfo` cross-slot substitution is replaced by a declared
`camera_info_shared` alias, and the site upstream restamper groups by exact
device stamp instead of a 50 ms approximate synchroniser.

## Requirement

Tolerance pairing stays configurable but must be honest (user decision): keep
original stamps, publish no rewritten image header, downgrade the observation
instead of relabelling it. Scope includes the site upstream `d555_host_stamp`.
Findings-only constraints from the audit no longer apply to this subtask.

## Changed

- `src/luggage_perception/luggage_perception/sensor_preprocessor.py`:
  `camera_info_shared` constructor flag; no cross-slot info copy;
  `paired_exact` downgrade; `tolerance_pairs`,
  `missing_color_camera_info`, `missing_depth_camera_info` counters;
  `pair_mode`, per-product stamps and info deltas in `diagnostics()`.
- `src/luggage_perception/luggage_perception/sensor_types.py`:
  `paired_exact` and `info_aliased` flags; `color_info_stamp` /
  `depth_info_stamp` on `SyncedObservation`.
- `src/luggage_perception/scripts/sensor_preprocessor_node.py`: startup gate
  for info provenance, depth info topic owns one slot, per-product publish
  stamps, `camera_info_shared` parameter.
- `src/luggage_perception/config/sensor_preprocessor.yaml`,
  `config/preprocessor_d555_live.yaml`, `config/preprocessor_d555_site.yaml`,
  `deployment_ws/.../config/preprocessor_d555_replay.yaml`: declared
  `camera_info_shared`; sim and live tolerance to exact; dead
  `camera_emit_rgb_only` removed from the site profile.
- `deployment_ws/.../elfin_trajectory_executor/d555_host_stamp_node.py`:
  `ExactStampGrouper` replaces `ApproximateTimeSynchronizer`; one host stamp
  per device stamp; `unpaired_color` / `unpaired_depth` / `duplicates` /
  `clock_resets` on `/clock_sync/master`; `slop_s` retired.
- `docs/architecture/sensor_data_pipeline.md`: the node publishes each product
  under its own stamp; tolerance pairs cannot claim geometry; CameraInfo
  aliasing must be declared; upstream restampers group on exact device stamps.
- Tests: `test_sensor_preprocessor.py`, `test_d555_backend_contract.py`,
  `test_host_stamp.py`.

## Verification

- `python3 -m pytest src/luggage_perception/test -q`: 827 passed, 1 skipped,
  44 subtests (pre-change baseline 820 passed, 1 skipped, 44 subtests; the
  delta is the seven new cases).
- `python3 -m pytest deployment_ws/src/elfin_trajectory_executor/test -q`:
  51 passed (baseline 42; `test_host_stamp.py` went 9 to 17).
- `colcon build --packages-select luggage_perception`: success.
- Startup-gate probe on `ROS_DOMAIN_ID=7`: shared-only starts, two-real-infos
  starts, contradictory refuses, neither refuses.
- No Gazebo run: this change is covered by unit and static contract tests.

## Result

- pass at `558731137bf3f39a7d69bdae0f0cb42e7f01a7a8`.

## Pointers

- `docs/agents/discuss/2026-09-16_1258_pre1-honest-rgbd-pairing.md`
- `docs/agents/discuss/2026-09-16_1228_dirty-tree-defect-audit.md`
- `docs/architecture/sensor_data_pipeline.md`
