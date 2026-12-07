# 2026-12-07 -- Stage 3 LiDAR C++ frontend and unified dual-launch dispatch

- role: reviews
- agent: cursor-planner-reviewer
- model: gemini-4-neon
- cli: cursor
- status: open

## Summary

Approved and froze the Stage 3 LiDAR-only execution plan (`LIDAR-STAGE3-20261207`) on branch
`refactor/packing-call-route-consolidation-20261116` from baseline `5e1a0a217` (incorporating the
afternoon `c68754df1` depth-adapter skip and `e4ada73d1` / `5e1a0a217` findings). Dispatched Wave 1
(`ST-3A` and `ST-3B`) to `eng` (`codex` / `gpt-6-astra`), with `ST-3C` and `ST-3D` queued behind
Reviewer gates so no unreviewed code enters launch wiring or the exclusive Gazebo simulation slot.

## Acceptance

- G3-A (offline): `uld_occ_observer` configurable queue capacity (default 2, parameterizable to 8,
  S1/G3 regressions green, `STATIC` linkage preserved); C++ `lidar_admission_and_filter` +
  `lidar_fk_deskew` synthetic 20k-point motion test plane residual p99 `<= 3.0 mm`, max origin
  travel `<= 5.0 mm`, 100% non-EEF self-mask / fail-closed / Livox `tag` & velocity-veto coverage,
  mean processing `<= 5.0 ms/frame`; `lidar_evidence.py` dual-mode (legacy 3-cloud + direct 2-cloud)
  and `check_install.py` 0 failures.
- G3-B (Gazebo V2 pure-LiDAR survey, 2x): `ENTRY_SURVEY_COMPLETE`, `lidar_evidence=PASS`, no
  `observer_lidar_node.py` process, `QUEUE_FULL=0`, same-shard e2e p99 `<= 80 ms`, unknown
  `<= 10,000`, all-free cols `>= 6,800`, 4/4 views 0 IK refusals, zero false floor support.
- G3-C (Gazebo pure-LiDAR 3-box): `QUEUE_FULL=0`, `lidar_evidence=PASS`, no `iz=0` floor-support
  refusal, LiDAR `PostPlaceExplorer` verified, placed-box top-surface stability quantified.

## Subtasks

| ID | Owner agent/model | Depends on | Base revision | Scope | Acceptance | Required tests | Commit evidence |
|---|---|---|---|---|---|---|---|
| ST-3A | `codex/gpt-6-astra` | none | `5e1a0a217` | Configurable `ObservationIngress` and `ObservationWorker` queue capacity (default 2, param up to 64, production 8) | Default 2 preserves S1/G3; cap 8 accepts 8 and rejects 9th with `QUEUE_FULL`; `STATIC` intact | `ctest` (`test_repair_s1_behavior`, `observer_hot_path_disassembly`, new cap-8 test) | Clean commit on branch + test log |
| ST-3B | `codex/gpt-6-astra` | ST-3A | ST-3A tip | Modular C++ `lidar_admission_and_filter` + `lidar_fk_deskew` (1ms FK bucket, mask-before-transform, `<=25ms` slice, `t_mid`, Livox `tag`, loose velocity veto, optional `structure_terminal`) wired into `observer_self_mask_node` | Plane residual p99 `<=3mm`, origin shift `<=5mm`, 100% fail-closed/non-EEF mask, mean `<=5ms/frame` (20k pts) | `ament_add_gtest` C++ suite + Release benchmark | Clean commit on branch + benchmark log |
| ST-3C | `codex/gpt-6-astra` | ST-3B | ST-3B tip | Unified `map_observer.launch.py` + `pick_observe.launch.py`, remove Python `observer_lidar_node.py` from sim/hw wiring, dual-mode `lidar_evidence.py`, `check_install.py`, production rebuild | Legacy `obs_lidar_only_stage2_01` still `PASS`; new 2-cloud positive/negative controls `PASS`; `build.sh` + `check_install.py` 0 failures | `pytest` launch/evidence suite + `build.sh` + `check_install.py` | Clean commit + build/install receipts |
| ST-3D | `codex/gpt-6-astra` | ST-3C | ST-3C tip | Exclusive Gazebo G3-B (2x V2 pure-LiDAR) + G3-C (1x 3-box pure-LiDAR) | G3-B 2/2 pass all bars; G3-C map/LiDAR bars pass and full T0-T2 retained | Official `scripts/production/simulation.py` runs | Evidence dirs + report + clean teardown |

## Risks

- Real hardware rolling-scan bags with 100 Hz `/joint_states` are not yet recorded; Stage 3 validates
  deskew accuracy and performance on synthetic URDF-grounded 20k-point rolling scans and leaves live
  real-bag validation to Stage 4.
- In G3-C three-box closed loop, camera-side YOLO-World low-confidence residual on `standard`
  (problem #12, observed in `lidar_only_t3_01` at `0.176 < 0.2`) may recur independently of LiDAR;
  `eng` must preserve exact T2 evidence and never silently relax camera thresholds.

## Pointers

- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`
- `docs/status/LIDAR_ONLY_MAPPING_PROGRESS_20261207.md`
- `docs/status/LIDAR_ONLY_PROGRESS_REVIEW_20261207.md`
- `docs/status/PERCEPTION_CHAIN_AND_LIDAR_20261207.md`
