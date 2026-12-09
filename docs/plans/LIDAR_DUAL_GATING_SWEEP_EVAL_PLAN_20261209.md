# LiDAR OCC Dual-Gating Parameter Sweep & Visualization Evaluation Plan

- owner: test/cursor/grok-4.7
- branch: jerk5-observed-placement
- tested_code_revision: 23c861efaaa78844b07c6bb3e21e88c228961a09
- isolated_prefix: build-lidar-p0 / install-lidar-p0 / log-lidar-p0
- status: ready_for_execution
- dispatch_channel: direct_handoff (no agent_notify / OPEN.md row)

## 1. Objective and Hard Boundaries

Evaluate the newly parameterized `OccupancyModelConfig` (`lidar_prob_hit`, `lidar_prob_miss`, `lidar_occupancy_threshold`, `lidar_clamping_min`, `lidar_clamping_max`) combined with `lidar_free_ray_pullback_m = 0.030` and optional `lidar_veil_filter_enabled` at commit `23c861efaaa78844b07c6bb3e21e88c228961a09`, producing **both quantitative metrics and side-by-side visual PNGs** across simulation and real-hardware bags so the user can select the production candidate.

### Hard Boundaries

- **Product defaults remain untouched (`0.7 / 0.4 / 0.5`, `pullback=0.0`, `veil=false`, `ror=false`)** throughout this evaluation.
- **Primary `install/` and `build/` untouched**: Use ONLY `build-lidar-p0` / `install-lidar-p0` / `log-lidar-p0`. Record pre/post SHA-256 of primary `install/`.
- **No Gazebo / no live simulation**: Purely offline C++ controls and bag/db3 replays on isolated `ROS_DOMAIN_ID=62`.
- **Disable aggressive ROR (`lidar_ror_enabled=false`)**: Per P0 evaluation (`LIDAR_P0_PREPROCESS_OFFLINE_EVAL_20261209.md`), `2 cm / min_neighbors=3` ROR dropped 44.4% of valid `run03` points and failed to reduce box-top Z spikes.
- **No permanent-occupied lock**: Every candidate MUST be tested for box-removal clearing speed (must clear to `free` within a bounded number of frames).

## 2. Candidate Sweep Matrix (All Single-Factor / Incremental Steps)

| Config ID | `pullback_m` | `prob_hit` | `prob_miss` | `occ_thres` | `clamping_min/max` | `veil` | `ror` | Role |
|---|---:|---:|---:|---:|---|---:|---:|---|
| **M0** | `0.000` | `0.70` | `0.40` | `0.50` | `0.1192 / 0.971` | `false` | `false` | Legacy baseline |
| **C0** | `0.030` | `0.70` | `0.40` | `0.50` | `0.1192 / 0.971` | `false` | `false` | P0 `M1b` pullback-only reference |
| **C1** | `0.030` | `0.60` | `0.40` | `0.65` | `0.1192 / 0.971` | `false` | `false` | 2-hit entry gate (`logodds(0.60)=+0.405 < +0.619`, `2*0.405=+0.811`) |
| **C2** | `0.030` | `0.60` | `0.45` | `0.65` | `0.1192 / 0.971` | `false` | `false` | 2-hit entry + conservative miss (`-0.201`/miss) |
| **C3** | `0.030` | `0.60` | `0.45` | `0.65` | `0.1192 / 0.971` | `true` | `false` | Dual-gating + pre-deskew `Veil` edge filter |

## 3. Frozen Workloads (Closing Previous `not_evaluated` Items)

- **W1 (C++ Controls)**:
  - `./build-lidar-p0/luggage_perception/test_lidar_frontend` (`18/18` expected)
  - `ctest --test-dir build-lidar-p0/uld_occ_observer --output-on-failure -R "observer_(queue_capacity|cargo_state|observation_evidence|snapshot_clock|cargo_geometry|verified_empty|structure|fingerprint|initial_input|profile|keyset|free_ray_pullback|validity|hot_path_disassembly|config_entry|measured_input)"` (`16/16` expected)
- **W2 (`run03` 232-Frame Erosion + Synthetic Box-Removal Clearing Check)**:
  - Replay `docs/status/evidence/planning_optimization_0_4/20261209/recapture/runs/run03/sensor_window/sensor_window_6.db3` (`map1832 -> map1956`, 232 frames) across `M0, C0, C1, C2, C3`.
  - Report: final matched columns `/475`, residual lost columns out of `137`, and integration wall time.
  - **Box-removal clearing probe**: On a saturated `occupied` cell (`clamping_max=0.971`), measure exact number of clear-ray frames required to flip `occupied -> free` under `M0/C0` (`prob_miss=0.40`) vs `C2/C3` (`prob_miss=0.45`) and verify full clearing (zero permanent lock).
- **W3 (`teleop_jerk5` Real Pure-LiDAR Bag — `t = 73.7 s` AND Full Bag ~1,877 Frames)**:
  - Bag: `/home/adamliao/work/robotarm_bags/teleop_jerk/teleop_jerk5` (`ROS_DOMAIN_ID=62`, isolated `install-lidar-p0`, `source scripts/setup/env.sh && source install-lidar-p0/setup.bash`).
  - Run lockstep (`worker_queue_capacity=32`, `QUEUE_FULL=0`) at `t = 73.7 s` AND **full bag (~1,877 frames)**; also record real default queue (`capacity=2`) `QUEUE_FULL` check if applicable.
  - Evaluate on the exact frozen 3 box-top ROIs (`box_a`, `box_b`, `box_c` from `docs/status/evidence/lidar_p0_preprocess/20261209/jerk5_ablation.json`):
    1. Mean cavity/drop ratio and relative reduction vs `M0` (target `>= 30%`);
    2. `spikes_above_median_plus_2cm` total (target: substantially below `C0`'s `143` and `<= M0`'s `102`);
    3. `aisle_new_occupied_columns` (target: reduced vs `C0`'s `13–14`);
    4. **Interior unknown-voxel fill count** (`3D` voxels strictly below box-top surface that are `unknown` in `M0` — MUST be `0` hallucinated `occupied` fills);
    5. `OCC - D555 TSDF` median height gap (m), `noise_filter_ms` and `occ_total_ms` (mean/P99), `0` missed boxes.
- **W4 (Cross-Bag Real-Hardware Generalization Check)**:
  - Replay `/home/adamliao/work/robotarm_bags/teleop_jerk/teleop_jerk6` or `teleop_jerk7` (state explicitly which bag) under `M0, C0, C2, C3` to confirm gains are not overfitted to `teleop_jerk5`.

## 4. Mandatory User-Decision Visualizations (PNGs)

Generate clean, high-contrast PNGs under `docs/status/evidence/lidar_dual_gating/20261209/figs/` with matching colorbars, ROI outlines, and sample counts:

1. `fig1_run03_top_comparison.png`: Side-by-side `run03` `map1956` box-top matched/missing column maps for `M0, C0, C1, C2, C3` (`matched/475` annotated per panel).
2. `fig2_jerk5_top_and_aisle_grid.png`: `teleop_jerk5` (`t = 73.7 s` and/or end-of-bag) top-view + aisle section (`y in [-0.30, -0.19]`) across `M0, C0, C1, C2, C3` in the same layout as `jerk5_inside/occ_top_side.png`.
3. `fig3_jerk5_diff_vs_m0.png`: Spatial diff maps (`C0-M0`, `C1-M0`, `C2-M0`, `C3-M0`) color-coded by: green = recovered real box top, red = new/remaining high spikes (`> median + 2 cm`), yellow = aisle/edge occupied changes.
4. `fig4_clearing_and_crossbag.png`: Box-removal clearing curve (log-odds & occupied fraction vs clear frames for `M0/C0` vs `C2/C3`) + cross-bag (`jerk6`/`jerk7`) top-view comparison (`M0` vs `C2`/`C3`).

## 5. Acceptance Gates & Determinism

- **G1**: `test_lidar_frontend` `18/18` pass + `uld_occ_observer` core `16/16` pass (`observer_hot_path_disassembly` pass); `M0` reproduces `run03` `176/475` (`137` lost) identically.
- **G2**: `run03` recovery table across `M0, C0, C1, C2, C3` + proven finite-frame box-removal clearing (`0` permanent lock).
- **G3**: `teleop_jerk5` (`t = 73.7 s` + full bag) + cross-bag (`jerk6`/`jerk7`) quantitative table including **interior unknown-voxel fill count (`0`)**, `spikes_sum`, `cavity_or_drop_ratio`, `aisle_new_occupied_columns`, `OCC-vs-TSDF` gap, and `occ_total_ms`.
- **G4**: All 4 visual comparison PNG figures generated, legible, and self-consistent with JSON tables.
- **G5**: `2/2` deterministic replay SHA match on `run03` offline ablation outputs; primary `install/` `0` changed files; `manifest.json` (`capture_complete: true`, `replay_possible: true`).

## 6. Deliverables

1. **Report**: `docs/status/LIDAR_DUAL_GATING_SWEEP_EVAL_20261209.md` (with full `M0 / C0 / C1 / C2 / C3` table, figure links, G1–G5 verdicts, and clear parameter recommendation for user sign-off).
2. **Evidence bundle (`<= 120 MiB`)**: `docs/status/evidence/lidar_dual_gating/20261209/` (`manifest.json`, `cpp_controls.json`, `run03_sweep.json`, `jerk5_sweep.json`, `crossbag_sweep.json`, `determinism_check.json`, `figs/*.png`, and replay scripts).
3. **Test role note**: `docs/agents/test/2026-12-09_HHMM_lidar-dual-gating-eval.md` citing tested commit `23c861efaaa78844b07c6bb3e21e88c228961a09`.
