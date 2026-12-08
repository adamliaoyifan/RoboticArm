# 2026-12-08 09:45 — Problem #12 Closure & Stage 3 LiDAR Three-Box Campaign Summary

- role: reviews
- agent: antigravity-coordinator
- model: gemini-4-neon
- cli: antigravity
- status: done
- parent: LIDAR-STAGE3-20261207
- revisions: `e17ae379ac1236bd7b6f31a105e9d2b26b41e902`, `4d51fcb082703b664fc951903983888a874a5c17`

## Summary

- **Problem #12 (Box 2 `standard` YOLO miss / `DETECT_NO_CLOUD`) closed and verified live**:
  - Phase 1 offline root-cause diagnosis (`claude/glm-5.4[1m]`) proved that `semantic_segmenter_node.py` passed `rgb8` arrays directly into `BboxFillSegmenter.segment()` and `YoloWorldSam2Segmenter.segment()`, while Ultralytics `.predict()` flips NumPy arrays assuming OpenCV BGR — causing YOLO-World to run on R/B-swapped colors. It also identified a border-clipped pedestal selection bug in `nested_inner_box()` under no-gate (hardware) mode.
  - Phase 2 engineering (`codex/gpt-6-astra`, medium) landed `e17ae379a` (+111/−8) converting RGB→BGR strictly at the Ultralytics `.predict()` boundary (preserving RGB for SAM2/overlay and normalizing `bgr8` at node ingress) plus border-aware & coincident-confidence `nested_inner_box()` selection, with prompts and `0.2` thresholds unchanged. Offline replay lifted Box 2 from `0 → 0.576 / 0.530`, Box 1 `0.613 → 0.719`, empty platform `0` FPs, `120/120` across all 4 perturbation cells, and `test_vintage_pose_regression.py` 3/3 PASS (`yaw67`: `0.171 → 0.397`).
- **Two newly exposed Stage 3 post-Box-2 blockers fixed and verified live (`4d51fcb08`)**:
  - `three_box_lidar_cpp_02` (`build_stage3_03`, `cursor/grok-4.7 xhigh`) unblocked Box 2 detection/prepare for the first time on pure-LiDAR Stage 3 and exposed: (1) `lidar_evidence.py --allow-priors` rejecting canonical placed-cargo cells (`evidence == 5`, 7,015 cells from Box 1); (2) carried-payload LiDAR self-hits (`+7.5 mm` past `payload.half_size` vs `0.005 m` URDF link padding, 24 points in `sensor_window_6.db3` writing `(47, 35..38, 16)` → `SETTLED_BOX_ADMISSION_REFUSED`).
  - `4d51fcb08` (`codex/gpt-6-astra`, medium) admitted `values==2 & evidence==5` under `allow_priors=True` (with healthy & negative controls) and added an independent `payload_mask_padding_m` (`0.035 m` shared sim/hardware default, active only when `payload.mode == 2`, zero impact on robot-link self-mask or MoveIt/admission geometry). Offline verification: C++ 13/13 PASS (benchmark mean 2.16–2.25 ms / p99 3.25–3.31 ms), Python 113 PASS, `lidar_evidence.py` PASS on all 3 runs, `sensor_window_6.db3` leaked points `24 → 0`, `build_stage3_04` `"passed": true`, `check_install.py` 380/380 PASS.
- **Live Gazebo Gen 2 (`three_box_lidar_cpp_03`, `build_stage3_04`, `cursor/grok-4.7 xhigh`)**:
  - **Passed**: 3/3 boxes (`carryon`, `standard`, `large`) detected with `HEIGHT_SOURCE_MEASURED_SUPPORT` and 0 phantom picks; Box 1 and Box 2 placed, finalized, `PostPlaceExplorer` lifted top coverage (`0.436 → 0.855` and `0.016 → 0.706`), and both top layers held 100% unchanged; `lidar_evidence.verdict == PASS` (`cpp_direct`, `capture_complete=true`, `missing=[]`, `QUEUE_FULL=0`, `SETTLED_BOX_ADMISSION_REFUSED=0`, same-shard e2e p50/p90/p99 = `41/49/66 ms <= 110 ms`); pre-placement interior `iz=0` (`ix ∈ [1..72]`) = 0 (only 1 cell on `-x` wall boundary `ix=0, iy=69`).
  - **Remaining blocker (0/2 FAIL; Run 2 not spent)**: Box 3 (`large`, measured `0.7127×0.4856×0.3164 m` vs physical `0.800×0.500×0.320 m`) passed `prepare` (650 s) and collided during `EXECUTING:3` with placed Box 1 (`pickup_box_0003_large::body_collision` × `pickup_box_0001_carryon::rim_collision_px`, 16,435 physics contact messages in `reference/summary.json`) → `ENDPOINT_CHECK_FAILED:MEASURED_JOINTS_MISMATCH`. Confirmed as pre-existing **Problem #9** (top-surface length underestimation ~10%); deferred to a dedicated follow-up plan per user decision.

## Pointers

- `docs/status/FIVE_BOX_MIXED_OPEN_PROBLEMS_20261206.md`
- `docs/agents/eng/2026-12-08_0745_box2-phase2.md`
- `docs/agents/eng/2026-12-08_0845_stage3-blocker-fixes.md`
- `docs/agents/test/2026-12-08_0820_g3c-full.md`
- `docs/agents/test/2026-12-08_0924_g3c-full-g2.md`
- `docs/status/evidence/lidar_stage3_20261208/g3c_full/summary.md`
- `docs/status/evidence/lidar_stage3_20261208/g3c_full_g2/summary.md`
- `docs/status/evidence/five_box_mixed_closed_loop/20261208/build_stage3_04/manifest.json`
