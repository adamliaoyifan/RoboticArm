# P0 LiDAR Preprocessing & Free-Ray Pullback: Offline Test Plan and Acceptance Criteria

- owner: test/cursor/grok-4.7
- branch: jerk5-observed-placement
- tested_code_revision: 99f8ea85457c4dd8fca06f62a6cafbee0a146a38
- isolated_prefix: build-lidar-p0 / install-lidar-p0 / log-lidar-p0
- status: ready_for_execution
- dispatch_channel: direct_handoff (no agent_notify / OPEN.md row per user instruction)

## 1. Objective and Hard Boundaries

Verify the P0 LiDAR preprocessing pipeline (`filter_veil_points` -> `FkDeskew` with cached joint indices -> `filter_voxel_ror`) and `uld_occ_observer` `free_ray_pullback_m` / `lidar_free_ray_pullback_m` at commit `99f8ea85457c4dd8fca06f62a6cafbee0a146a38` via **strictly offline, single-factor ablations** on frozen C++ synthetic controls, frozen `run03` erosion frames, and real-hardware `teleop_jerk5` bags.

### Hard Boundaries

- **No product code edits during scored evaluation** (do not modify `src/` under a scored run; if a test harness/wiring defect appears, fix only offline test tooling in a non-scored rehearsal or stop and report as blocked).
- **Primary `install/` and `build/` untouched**: Build/source ONLY `build-lidar-p0` / `install-lidar-p0` / `log-lidar-p0`. Record pre/post SHA-256 proof (or unchanged mtime/hash manifest) for primary `install/luggage_perception` and `install/uld_occ_observer`.
- **No Gazebo / no live simulation**: Purely offline C++ tests and isolated ROS domain (`ROS_DOMAIN_ID=62`, never touching active domains or foreign bags).
- **No silent fabrication or relaxed thresholds**: Missing inputs MUST be marked `not_evaluated`. Report exact measured numbers even when a hypothesis is only partially confirmed (especially `run03` near-endpoint pullback vs long-grazing mixed-voxel rays). Make zero live closed-loop reliability claims.

## 2. Environment and Build Identity

- **Interpreter**: `/usr/bin/python3` after `source scripts/setup/env.sh && source install-lidar-p0/setup.bash` (conda deactivated).
- **Isolated build verification command** (already built at `99f8ea85`, rebuild only if verifying clean build):
  ```bash
  source scripts/setup/env.sh
  colcon --log-base log-lidar-p0 build \
    --build-base build-lidar-p0 --install-base install-lidar-p0 \
    --packages-select uld_occ_observer luggage_perception \
    --allow-overriding uld_occ_observer luggage_perception \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DAMENT_CMAKE_SYMLINK_INSTALL=OFF
  ```
- **ROS parameters under test** (all default to disabled / `0.0` for backward parity):
  - `observer_self_mask_node`: `lidar_veil_filter_enabled`, `lidar_veil_angle_bin_rad` (`0.015`), `lidar_veil_max_ray_angle_deg` (`8.0`), `lidar_veil_min_depth_jump_m` (`0.04`), `lidar_ror_enabled`, `lidar_ror_voxel_size_m` (`0.02`), `lidar_ror_min_neighbors` (`3`).
  - `uld_occ_observer`: YAML `free_ray_pullback_m` (`0.0`), ROS param `lidar_free_ray_pullback_m` (`0.0` default; test `0.025` and `0.030`).

## 3. Single-Factor Ablation Matrix (No Bundled Attribution)

| Config ID | `lidar_veil_filter_enabled` | `lidar_ror_enabled` | `lidar_free_ray_pullback_m` | Purpose |
|---|---:|---:|---:|---|
| **M0** | `false` | `false` | `0.0` | Baseline parity (reproduces legacy OCC + verifies `fk()` cache 0-diff) |
| **M1a** | `false` | `false` | `0.025` | Isolates `2.5 cm` free-ray pullback |
| **M1b** | `false` | `false` | `0.030` | Isolates `3.0 cm` free-ray pullback |
| **M2** | `true` | `true` | `0.0` | Isolates Veil + Voxel ROR frontend preprocessing |
| **M3a** | `true` | `true` | `0.025` | Combined P0 (`2.5 cm` pullback) |
| **M3b** | `true` | `true` | `0.030` | Combined P0 (`3.0 cm` pullback) |

## 4. Frozen Workload Matrix and Exact Procedures

### W1: C++ Unit, Behavioral, Disassembly & Latency Controls
- **Commands**:
  1. `source scripts/setup/env.sh && source install-lidar-p0/setup.bash && ./build-lidar-p0/luggage_perception/test_lidar_frontend`
  2. `source scripts/setup/env.sh && source install-lidar-p0/setup.bash && ctest --test-dir build-lidar-p0/uld_occ_observer --output-on-failure -R "observer_(queue_capacity|cargo_state|observation_evidence|snapshot_clock|cargo_geometry|verified_empty|structure|fingerprint|initial_input|profile|keyset|free_ray_pullback|validity|hot_path_disassembly|config_entry|measured_input)"`
- **Expected**: `18/18` passed in `test_lidar_frontend`, `16/16` passed in `uld_occ_observer` core CTest (note: 4 legacy tests referencing absent `docs/status/evidence/occ_o6_o7_20261029/` stay explicitly listed as `not_evaluated: archived_fixture_absent`).

### W2: `run03` 232-Frame Top-Erosion Frozen Replay (`map1832 -> map1956`)
- **Frozen inputs**:
  - `docs/status/evidence/run03_top_erosion/20261209/` (`manifest.json`, `first_free_137.csv`, `attribution.json`)
  - `docs/status/evidence/planning_optimization_0_4/20261209/recapture/runs/run03/sensor_window/sensor_window_6.db3` (`observed10537..10768`, 232 frames, starting from archived `map1832` ReadCells, 2 cm grid).
- **Procedure**:
  - Replay all 232 frames under **M0, M1a, M1b, M2, M3a, M3b** using the compiled `install-lidar-p0` `OccupancyGrid` / `lidar_frontend`.
  - Confirm **M0** matches the archived `run03` end state (`map1956`, `176/475` matched top columns, `137` lost `occupied->free` columns) identically.
  - For each config, record:
    1. Final matched box-top columns (`out of 475`) and coverage ratio (`%`);
    2. How many of the `137` eroded columns are recovered vs still eroded;
    3. Distance-to-endpoint distribution of the remaining eroding rays (separating near-endpoint `< 3 cm` vs long-grazing `>= 3 cm` rays traversing the air upper half of 2 cm mixed voxels, per `docs/status/RUN03_TOP_EROSION_ROOTCAUSE_20261209.md`);
    4. `hit_keys`, `free_keys`, `pullback_short_rays`, `veil_removed`, `ror_removed`, and total integration wall time.

### W3: Real-Hardware `teleop_jerk5` Pure-LiDAR Replay + Pre-Check
- **Frozen inputs**:
  - Bag: `/home/adamliao/work/robotarm_bags/teleop_jerk/teleop_jerk5` (`/livox/lidar/zstd`, `/joint_states`)
  - Reference scripts & baselines: `docs/status/evidence/teleop_jerk/20261209/replay_jerk5_inside.py`, `jerk5_inside/summary.json`, `jerk5_inside/occ_vs_tsdf.json` (M0 baseline median OCC-below-TSDF top gap `3.4 cm`, `7346 / 8406` occupied column tops).
- **Part W3-Pre (P0-3 Clock Offset & Container-TF Audit, reported separately from filter metrics)**:
  1. Compare static-arm vs moving-arm box-top Z thickness (`p95 - p50`, `p99 - p50`) on `teleop_jerk5` to measure whether Livox-vs-`joint_states` clock offset introduces motion smear.
  2. Cite and bound the container-TF alignment shift (`frame_audit.json` / rigid move into bag container from `occ_vs_tsdf.json`) so calibration offset is never conflated with filter gain.
- **Part W3-Ablation (M0, M1a, M1b, M2, M3a, M3b on `ROS_DOMAIN_ID=62`, isolated `install-lidar-p0`)**:
  - Evaluate at BOTH the `t = 73.7 s` deepest-reach snapshot (`626` integrated frames) AND full bag (`~1,877` integrated frames).
  - For each config, measure over the 3 real box-top ROIs (defined once from M0/TSDF and held fixed across all M0..M3b!):
    1. Interior cavity / drop-column ratio (`%` of box-top ROI columns that are `free`/`unknown` or drop `> 5 cm` below ROI median top);
    2. Top-surface Z spread (`p95 - p50`, `p99 - p50`) and count of isolated high-spike columns (`> ROI median + 2 cm`);
    3. OCC-vs-D555-TSDF top-height median gap (comparing directly against M0's `3.4 cm` gap) and occupied-top count inside hull;
    4. Conservative safety invariants: (i) newly added `occupied` cells inside known `free` aisle ROI (`must not block aisle`), (ii) newly added `occupied` cells inside unobserved box interior (`unknown` cavity underneath box tops MUST remain `0` hallucinated fills), (iii) zero whole-box missed detections;
    5. Runtime health: `veil_removed`, `ror_removed`, `noise_filter_ms` (mean/P99), OCC `total_ms` (mean/P99), and `QUEUE_FULL` receipt count vs M0.

## 5. Repetitions, Aggregation, and Decision-Complete Acceptance Gates

- **Determinism repetition rule**: Run offline replay evaluation **2 consecutive times** (`run1`, `run2`) on the same frozen inputs for `W2` (and deterministic offline slice/snapshot extraction for `W3`, or explicitly separate ROS-transport timing jitter if live pub/sub causes `QUEUE_FULL` nondeterminism — prefer deterministic direct-library or throttled zero-drop replay for `W3` so `run1` and `run2` match byte-identically!). Report exact SHA-256 comparison (`2/2` pass; deterministic offline verification only, zero reliability claim).
- **7 Mandatory Acceptance Gates**:
  1. **G1 — Zero-breaking M0 parity**: `test_lidar_frontend` `18/18` pass, `uld_occ_observer` core `16/16` pass (`observer_hot_path_disassembly` pass); `W2` M0 matches archived `map1956` (`176/475`, `137` lost) identically.
  2. **G2 — Synthetic accuracy & anti-miss safety**: Veil removal `>= 95%` with flat-plane false positive `<= 1%`; isolated 1–2 pt ROR removal `100%` with `3 cm` thin box-edge retention `>= 95%`; `pullback > 0` writes `0` `free` voxels with center `< d_guard` from endpoint while keeping `occupied` set `100%` identical; all-filtered scan preserves `ScanTiming` & `PAYLOAD_PENDING`.
  3. **G3 — `run03` erosion honest attribution & recovery**: Complete recovery table across M0..M3b for all `137` lost columns, explicitly separating near-endpoint recovery from any residual long-grazing mixed-voxel misses (`>= 3 cm` from endpoint). Zero fabricated claims if grazing rays remain.
  4. **G4 — Real-hardware `teleop_jerk5` quality & safety (fixed 3 box-top ROIs, `t = 73.7 s`)**:
     - Interior cavity / drop-column ratio reduced by **`>= 30%` relative to M0** in best P0 config (`M3a` or `M3b`), with **`0`** box-level missed detections;
     - Top-surface Z spread (`p95 - p50` / `p99 - p50`) narrowed vs M0 and isolated high-spike count reduced **`>= 50%`** (or explicitly report exact measured delta if dominated by physical box curvature/tilt);
     - OCC-vs-TSDF median top gap reported alongside M0 (`3.4 cm`);
     - `0` hallucinated `occupied` fills inside unobserved box interiors and no anomalous aisle blockage.
  5. **G5 — Pre-check separation (`P0-3`)**: Static vs moving top-surface thickness comparison and container-TF offset impact reported in `jerk5_clock_tf_audit.json`, strictly separated from filter gains.
  6. **G6 — Real-time performance**: `NoiseFilter.ReleaseLatency20kPoints` `mean <= 2.0 ms`, `p99 <= 4.0 ms`; in `W3` `teleop_jerk5` replay, OCC integration `total_ms` and `QUEUE_FULL` count under M3 do not regress above M0.
  7. **G7 — Determinism, isolation & evidence integrity**: `2/2` deterministic replay SHA match on offline deterministic outputs; primary `install/` unchanged (`0` modified files); `manifest.json` passes capture-health gate (`capture_complete: true`, `replay_possible: true`).

## 6. Evidence Layout and Dump Matrix (`.cursor/rules/debug-evidence.mdc`)

Store all outputs under `docs/status/evidence/lidar_p0_preprocess/20261209/` (`<= 100 MiB` total; do NOT delete prior evidence).

| Boundary | T1 trace | Failure trigger | T2/T3 payload | Pre/post window | Format and size budget | Replay/inspection command |
|---|---|---|---|---|---|---|
| `cpp_unit_and_bench` | Pass/fail counts, `mean_ms`, `p99_ms`, clock sites | Any test fail, `mean > 2 ms`, `p99 > 4 ms`, or disassembly fail | Full failing GTest/CTest stdout + objdump excerpt | Single test invocation (`+-0`) | JSON + log, `<= 5 MiB` | `./build-lidar-p0/luggage_perception/test_lidar_frontend` |
| `run03_erosion_replay` | Config ID, final matched cols `/475`, recovered `/137`, `free_keys`, `hit_keys`, `pullback_short_rays` | M0 mismatch vs `map1956`, unexpected `occupied` drop, or repeat SHA mismatch | Per-column flip table (`137` cols), representative eroding ray distance-to-endpoint breakdown | `map1832..map1956` (`232` frames) | JSON + CSV, `<= 25 MiB` | `/usr/bin/python3 docs/status/evidence/lidar_p0_preprocess/20261209/run_w2_run03_ablation.py` |
| `jerk5_real_lidar_replay` | Config ID, ROI cavity %, Z `p50/p95/p99`, spike count, OCC-vs-TSDF gap, `veil/ror_removed`, `QUEUE_FULL` | Missed box, interior unknown fill `> 0`, aisle blockage, or perf regression | Per-config `occ_top_side` PNG, M3-vs-M0 diff PNG, `occ_vs_tsdf` JSON, slice stats | Deepest reach `t=73.7 s` (`+-1 s`) + full bag summary | JSON + PNG, `<= 50 MiB` | `/usr/bin/python3 docs/status/evidence/lidar_p0_preprocess/20261209/run_w3_jerk5_ablation.py` |
| `jerk5_clock_tf_audit` | Static vs moving Z spread, rigid-TF residual | Unexplained smear `> 3 cm` or missing TF stamp | Sample static & moving frame point-plane residual histograms | 5 static + 5 fast-moving frames | JSON + PNG, `<= 10 MiB` | `/usr/bin/python3 docs/status/evidence/lidar_p0_preprocess/20261209/run_w3_clock_tf_audit.py` |

## 7. Required Deliverables

1. **Evaluation report**: `docs/status/LIDAR_P0_PREPROCESS_OFFLINE_EVAL_20261209.md` (with M0–M3b comparison tables, explicit pass/fail/not_evaluated verdict for G1–G7, and clear go/no-go recommendation on promoting P0 defaults or escalating to deferred P2 grazing-angle/log-odds work).
2. **Evidence bundle**: `docs/status/evidence/lidar_p0_preprocess/20261209/` (`manifest.json`, `cpp_controls.json`, `run03_ablation.json`, `jerk5_ablation.json`, `jerk5_clock_tf_audit.json`, `determinism_check.json`, comparison PNGs, and replay scripts).
3. **Test role note**: `docs/agents/test/2026-12-09_HHMM_lidar-p0-preprocess-eval.md` citing tested commit `99f8ea85457c4dd8fca06f62a6cafbee0a146a38` and evidence pointers.
