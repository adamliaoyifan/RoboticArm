# 2026-12-07 -- ST-3D g3 StructureTerminal acceptance

- role: test
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3D
- revision: 1916d2065149a05ecf97ebfa56445b2edd72dd0f

## Summary

Independent G3-B and G3-C on unchanged `build_stage3_02` binaries with the empirical floor `StructureTerminal` profile. Both empty-ULD surveys pass the interior-floor, queue, evidence, and latency bars. The heavy self-mask bucket is sampled on `obs_lidar_cpp_v2_06` (compute p90/p99 4.0/4.6 ms) and is unsampled on `obs_lidar_cpp_v2_05`. The three-box run placed box 1 and stopped at box 2 on an empty YOLO frame (`DETECT_NO_CLOUD`). Placed-box top occupancy held.

## Commands

- `scripts/agent_start.sh --thread 2026-12-07_2225_lidar-stage3-st3d-sim-acceptance-g3.md --role test --agent cursor --model grok-4.7 --cli cursor`
- `ROS_DOMAIN_ID=7 scripts/production/run.sh python3 scripts/production/simulation.py --evidence .../obs_lidar_cpp_v2_05` with the Option A survey flags — exit 0, `ENTRY_SURVEY_COMPLETE`
- same command for `obs_lidar_cpp_v2_06` — exit 0, `ENTRY_SURVEY_COMPLETE`
- `ROS_DOMAIN_ID=7 scripts/production/run.sh python3 scripts/production/simulation.py --evidence .../three_box_lidar_cpp_01 --three-box --start ... --capture-physics` — driver exit 1, outcome `INCOMPLETE`
- `scripts/stop_sim.sh` after each run — no residual sim or bridge processes

## Evidence

- `docs/status/evidence/lidar_stage3_20261207/st3d_g3/summary.md`
- `docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_cpp_v2_05/`
- `docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_cpp_v2_06/`
- `docs/status/evidence/five_box_mixed_closed_loop/20261207/three_box_lidar_cpp_01/`

## Result

- pass

## Pointers

- `docs/agents/discuss/2026-12-07_2225_lidar-stage3-st3d-sim-acceptance-g3.md`
- `docs/plans/STAGE3_SELFMASK_PERF_OPTIMIZATION_20261207.md`
