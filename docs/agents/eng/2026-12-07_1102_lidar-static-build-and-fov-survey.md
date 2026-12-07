# 2026-12-07 -- LiDAR-only Stage 1 (static observer build) and Stage 2 (inverted-roll survey, scene-box screening, LiDAR post-place scoring)

- role: eng
- agent: cursor
- model: gemini-4-neon
- cli: cursor
- status: done

## Summary

Completed Stage 1 and Stage 2 of the LiDAR-only occupancy mapping plan on branch
`refactor/packing-call-route-consolidation-20261116`:

1. **Stage 1 (`55b09d9f`)**: Fixed the `uld_occ_observer` shared-library regression by declaring
   `uld_occ_observer_core` and `uld_occ_observer_io` explicitly `STATIC` in
   `src/uld_occ_observer/CMakeLists.txt`, and added a behavioral linkage guard in
   `scripts/production/check_install.py` asserting static `.a` archives, no stale `.so`, and zero
   dynamic `NEEDED` dependency on `libuld_occ_observer_{core,io}.so` in `observer_node`.
2. **Stage 2 (`fb851066`)**: Resolved the doorway-top LiDAR blind spot and pure-LiDAR camera
   coupling:
   - Added 18 inverted-roll (`up = -vertical`, `livox_frame +Z` upward) proposals (`entry_flip_*`)
     to `entry_intent_pool` when `'lidar'` is enabled;
   - Added heuristic `ObservationViewInputs.scene_box_collision()` pre-screening (mesh vertices +
     robot `<box>` collision primitives vs public scene boxes) in `entry_view_intent` to demote
     pedestal/platform-colliding hints before native IK;
   - Unlocked `startup_view_intent` for pure `'lidar'` and forwarded `enabled_sensors`;
   - Added Mid-360S elevation-cone (`[-7, +52]` deg) post-place scoring in `release_coverage.py`
     and `PostPlaceExplorer` without requiring `CameraInfo` in pure-`lidar` mode.

## Verification

- **Build & Install**:
  - `build_static_01`: exit 0 (14.9 s); `check_install.py`: 378/378 passed; `check_hot_path.py`:
    `hot_path=pass clock_sites=4`; `readelf -d observer_node` shows zero `libuld_occ_observer_{core,io}.so`.
  - `build_stage2_01`: exit 0 (10.4 s); `check_install.py`: 378/378 passed.
- **Unit tests**: 142 passed on both source tree and production install prefix
  (`test_entry_view_intent.py`, `test_entry_survey.py`, `test_startup_view_intent.py`,
  `test_startup_view_inputs.py`, `test_operation_launch.py`, `test_post_place_explore.py`,
  `test_post_place_completion.py`, `test_cargo_transition_runtime.py`).
- **Live simulation (`--entry-survey-only`, `entry_survey_v2.json`, `operation_o_sources: lidar`,
  `operation_lidar_require_settled: false`, clean teardown verified)**:

| Run | Views (IK refusals) | `QUEUE_FULL` | `preparation_ms` mean / p50 | e2e p50 / p90 / p99 (ms) | Final unknown | All-free cols (`/7425`) | Doorway-top unknown | Layer-0 occ |
|---|---|---|---|---|---|---|---|---|
| `obs_lidar_only_static_01` (Stage 1) | 2/4 (2 refused: `d0_u0_v0`, `d0_u1_v0`) | 0 / 704 | 13.75 / 11.32 | 22.0 / 124.0 / 192.0 | 32,608 | 5,015 | 14,828 | 2 (+x wall base) |
| `obs_lidar_only_stage2_01` (Stage 2) | **4/4 (0 refused)** | **0 / 971** | **11.54 / 11.07** | 22.0 / 60.0 / 217.9 | **7,703** | **6,913** | **1,118** | 3 (+x wall base) |

- In `obs_lidar_only_stage2_01`, `entry_flip_d2_u2_v2` (view 2) alone reduced unknown from 55,938
  to 9,350 (−46,588 cells) and doorway-top unknown from 16,463 to 1,494. All 7,703 final remaining
  unknown cells sit behind the `+y` aperture edge (`y > 0.398`). Both runs passed `lidar_evidence.py`
  (`verdict: PASS`) with zero residual sim/bridge processes after teardown.
- The 14/977 frames with e2e > 200 ms had `self_mask_tf_wait=0 ms` and `obs_queue=0 ms`, pointing to
  the Python `observer_lidar_node.py` hop as the main remaining tail-latency source (next target:
  Stage 3 C++ frontend consolidation).

## Pointers

- Commits: `55b09d9f` (Stage 1), `fb851066` (Stage 2)
- Evidence: `docs/status/evidence/five_box_mixed_closed_loop/20261207/` (`build_static_01`,
  `build_stage2_01`, `obs_lidar_only_static_01`, `obs_lidar_only_stage2_01`,
  `input_profile_lidar_only.yaml`)
