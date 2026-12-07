# 2026-12-07 -- ST-3D g2 Gazebo acceptance

- role: test
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3D
- revision: 1916d2065149a05ecf97ebfa56445b2edd72dd0f

## Summary

Independent production build `build_stage3_02`, install and hot-path checks,
Release `test_lidar_frontend` (12/12, KR1/KR2 inside limits), and the related
pytest plus legacy lidar replay passed. G3-B is 1/2. Both entry surveys meet
the latency bars, including `>=1500` self-mask hop p90/p99. `obs_lidar_cpp_v2_03`
fails the `iz=0` wall/post-only bar (two interior floor cells). G3-C was not
started. Outcome is blocked.

## Commands

- `scripts/agent_start.sh --thread 2026-12-07_2112_lidar-stage3-st3d-sim-acceptance-g2.md --role test --agent cursor --model grok-4.7 --cli cursor`
- `scripts/production/build.sh --evidence docs/status/evidence/lidar_stage3_20261207/build_stage3_02` — exit 0
- `scripts/production/run.sh python3 scripts/production/check_install.py --output docs/status/evidence/lidar_stage3_20261207/st3d_g2/check_install.json` — 380/380
- `python3 src/uld_occ_observer/test/check_hot_path.py build/uld_occ_observer/CMakeFiles/uld_occ_observer_core.dir/src/occupancy_grid.cpp.o` — `clock_sites=4`
- `cmake -S src/luggage_perception -B /tmp/grok_st3d_g2_gtest -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON` and `test_lidar_frontend` — 12/12, then `rm -rf /tmp/grok_st3d_g2_gtest`
- targeted pytest via `scripts/production/run.sh` on the G3-A files, `src/luggage_mapping/test`, and the lidar/observer perception tests — 444 passed, 0 failed
- `lidar_evidence.py --run .../obs_lidar_only_stage2_01 --consumer entry-survey` — PASS, `legacy_three_cloud`
- `ROS_DOMAIN_ID=7 scripts/production/run.sh python3 scripts/production/simulation.py --evidence .../obs_lidar_cpp_v2_03` with the generation-2 survey flags — `ENTRY_SURVEY_COMPLETE`
- same command for `obs_lidar_cpp_v2_04` — `ENTRY_SURVEY_COMPLETE`
- G3-C `three_box_lidar_cpp_01`: not run

## Evidence

- `docs/status/evidence/lidar_stage3_20261207/st3d_g2/summary.md`
- `docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_cpp_v2_03/`
- `docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_cpp_v2_04/`

## Result

- blocked

## Pointers

- `docs/plans/STAGE3_SELFMASK_PERF_OPTIMIZATION_20261207.md`
- `docs/agents/discuss/2026-12-07_2112_lidar-stage3-st3d-sim-acceptance-g2.md`
