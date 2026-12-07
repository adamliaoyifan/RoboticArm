# 2026-12-07 -- ST-3D Gazebo G3-B acceptance

- role: test
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: open
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3D
- revision: e41fabfcee633f022823aaeb8df1e291e4b0ed61
- base_revision: 361d30ecf8098561bbf192d8fbfa3311da3acb32
- started_at: 2026-12-07T18:44:18+08:00
- completed_at: n/a

## Summary

Independent Gazebo acceptance of pure-LiDAR V2 entry survey (G3-B) on the
`build_stage3_01` install. Run 1 passes every G3-B bar. Run 2 fails same-shard
e2e p90, final unknown, and doorway-top unknown. G3-C was not started.
Outcome is blocked.

## Requirement

G3-B requires two fresh entry surveys, `obs_lidar_cpp_v2_01` and
`obs_lidar_cpp_v2_02`, both passing: `ENTRY_SURVEY_COMPLETE`,
`capture_complete`, empty residuals, `lidar_evidence` PASS with
`frontend_mode=cpp_direct`, no `observer_lidar_node.py` and no
`observer_depth_node.py`, `QUEUE_FULL=0`, `ROBOT_NOT_SETTLED=0`,
`ROBOT_VELOCITY_EXCEEDED=0`, same-shard `/livox/lidar` to receipt latency
p50 ≤ 25 ms, p90 ≤ 50 ms, p99 ≤ 80 ms, `preparation_ms` mean ≤ 14,
`total_ms` mean ≤ 22, final unknown ≤ 10,000, all-free columns
≥ 6,800/7,425, doorway-top unknown ≤ 1,500, 4/4 views with zero IK refusals,
and at most four `iz=0` occupied cells, all on the wall/post line.
G3-C runs only after 2/2. A failed bar stops the sequence. Thresholds stay
as written.

## Commands

- `ROS_DOMAIN_ID=7 scripts/production/run.sh python3 scripts/production/simulation.py --evidence docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_cpp_v2_01 --semantic-deps /home/adamliao/work/elfin_humble_ws/third_party/python/pydeps-frozen --build-receipt docs/status/evidence/five_box_mixed_closed_loop/20261207/build_stage3_01/manifest.json --start --entry-survey-only --entry-survey-config scripts/production/config/entry_survey_v2.json --map-initialization observed-only --observation-sources lidar --profile-config docs/status/evidence/five_box_mixed_closed_loop/20261207/input_profile_stage3_lidar.yaml` — exit 0, `ENTRY_SURVEY_COMPLETE`.
- Same command with `--evidence .../obs_lidar_cpp_v2_02` — exit 0, `ENTRY_SURVEY_COMPLETE`, map and p90 bars failed.
- G3-C `three_box_lidar_cpp_01`: not run: G3-B was not 2/2.

## Evidence

- `docs/status/evidence/lidar_stage3_20261207/st3d/summary.md`
- `docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_cpp_v2_01/`
- `docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_cpp_v2_02/`

## Result

- blocked

## Pointers

- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`
- `docs/agents/discuss/2026-12-07_1653_lidar-stage3-st3d-sim-acceptance.md`
