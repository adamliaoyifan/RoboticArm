# 2026-12-06 -- Lidar integration verification round: switches landed, verification in progress

- role: eng
- agent: claude
- model: glm-5.4
- cli: claude-code
- status: open

## Summary

The user approved a plan to verify in simulation what can be verified about lidar integration
(10 Hz map updates, lidar integrating while the arm moves, depth endpoint discretization
equivalence, floor-return margin, then the five-box closed loop). Step V0 is done: two switches
that default to the old behaviour were added (depth update rate limit, lidar stationarity gate),
wired through the launch and profile, covered by tests, and the production install was rebuilt
and checked. V1a, V1b and V2 are done (results in the updates below). V2 missed three of its
five criteria; V3 and V4 are paused until the user decides how to proceed.

## Result

- `operation_depth_max_rate_hz` (default `0`): at most one admitted depth frame per rate window
  on the acquisition clock. One frame per window, not a minimum interval since the last frame,
  because a strict 100 ms interval leaves a 15 Hz source at 7.5 Hz. Motion-refused frames do not
  claim a window. The lidar adapter is not rate limited (the sensor already runs at 10 Hz).
- `operation_lidar_require_settled` (default `true`): when false, the stationarity gate is
  skipped; frame, xyz, freshness and stamp-order checks are unchanged.
- Both keys are declared launch arguments, because an undeclared profile key is rejected with
  `UNKNOWN_PROFILE_SETTING`.
- One deviation from the plan text: the plan described the rate limit as a minimum interval
  since the last admitted frame; the implemented rule is one frame per window, for the reason
  above.

## Verification

- `pytest src/luggage_perception/test/test_observer_depth.py src/luggage_perception/test/test_observer_lidar.py -q`
  against the source tree: 17 passed. Against the rebuilt install: 17 passed.
- `pytest src/luggage_gazebo/test/test_operation_launch.py -q` against the source tree: 48 passed.
  Against the rebuilt install: 48 passed.
- `pytest` on `test_startup_probe.py`, `test_semantic_asset_resolution.py`, `test_platform_model.py`,
  `test_sim_livox_bridge.py`, `test_operation_map_selection.py`: 60 passed, 3 skipped.
- `scripts/production/build.sh --evidence docs/status/evidence/five_box_mixed_closed_loop/20261206/build_lidar_01`:
  17 packages, exit 0.
- `scripts/production/run.sh python3 scripts/production/check_install.py --output .../build_lidar_01/install.json`:
  passed, 375 checks.
- V1a, V1b: done, see the update below.
- V2: done, three of five criteria missed, see the second update below.
- V3, V4: not run; paused until the user decides on the observer build and the depth budget.

## Update: V1a and V1b done

- V1a (depth endpoint discretization, offline replay of the campaign02 recording): the replay
  pipeline first reproduces the recording. The 810 continuously recorded integrated frames
  (483 depth, 327 lidar) give, frame by frame, the same sensor, observed revision and
  free/hit/changed key counts as the receipts (810/810), and the replayed map has the same
  cell states as the recorded first map (rev 237, 549,450 cells). The recording only covers
  frames 1-810 of the 927 integrations before that map, so the equality also relies on the
  117 unrecorded frames not changing any state (23 cells differ in log-odds only).
- With `discretize_endpoints: true` on the same 810 frames, 158 cell states differ (0.029%):
  131 free cells become unknown and 27 free cells become occupied next to structural cells.
  Hit keys are identical; depth free keys drop 2.8%. Depth frame time in the single-threaded
  replayer falls from 79.0 to 34.2 ms. Verdict: not equivalent; the switch stays off.
- V1b (floor-return margin per pose): in campaign02 (6 poses), prefill01 (3) and prefill02 (8)
  the median floor return is about 1.00 mm below the configured floor plane at every pose.
  campaign02 and prefill01 have no point above the plane. prefill02 has six poses where one
  beam lands above the plane, up to +0.60 mm, one point per frame in the same layer-0 cell;
  the depth misses cleared those cells in the recorded first map. The Diagnostic-52 mechanism
  therefore still exists; a false cell needs a sustained lidar hit in a cell the depth does not
  clear. The 11-27 original3 recording is in cold storage (`.zst`) and was not decompressed.

## Update: V2 done, three of five criteria missed, V3 and V4 paused

- Run `evidence/five_box_mixed_closed_loop/20261206/obs_lidar_10hz_01` (revision `235a6ee9`):
  `ENTRY_SURVEY_COMPLETE`, survey 46.4 s, four view attempts with one refused by IK. Profile
  `20261206/input_profile.yaml`: the 12-05 five-box recipe with `operation_o_sources: rgbd_lidar`,
  `operation_depth_max_rate_hz: 10.0`, `operation_lidar_require_settled: 'false'`.
- Passed: lidar `ROBOT_NOT_SETTLED` is 0 (721 of 721 frames admitted); layer-0 occupied cells are
  the same post-line cluster as campaign02 (one transient cell, gone after the next view).
- Missed: `QUEUE_FULL` lidar 129 and depth 25 of 1,163 receipts; lidar end-to-end latency
  p50 39 / p99 411 ms and depth p50 110 / p99 458 ms (criterion p99 below 200 ms); survey-end map
  unknown 12,455 with 6,566 all-free columns (criterion at most 12,000 and at least 6,700;
  campaign02 10,786 and 6,800).
- Lidar in motion works: 221 of the 229 raw lidar frames taken while the arm moved were integrated
  (campaign02: 7 of 242). After the first view the map has 37,663 unknown cells against 55,596.
- The map shortfall is the refused view, not lidar in motion and not the drops. campaign02's fourth
  view `entry_d2_u2_v2` takes unknown from 13,037 to 10,828; V2 executed three views only, because
  view 2 picked `entry_d2_u1_v0` (score 556 against 555 for `baseline`) and IK found no solution.
  No earlier survey run (10 runs, 40 views) had a refused view. Replaying every published frame of
  V2, including the 156 dropped ones, gives 12,394 unknown; replaying the 1,009 integrated frames
  reproduces the recorded map cell for cell.
- Drop root cause 1: the production observer library is now a shared library and each frame costs
  1.47 times what it did. The 12-01 campaign build linked `libuld_occ_observer_core.a`; the
  production install has the `.so` since the 12-04 19:29 rebuild. Same 810 frames, same machine,
  same flags: 12-01 source built statically 54.9 ms per depth frame, HEAD source built statically
  55.6 ms, HEAD shared library 80.2 ms. The whole difference is in ray collection (44.5 to 66.0 ms
  on no-key depth frames). Cause: `add_library` has no type, and `ament_cmake_ros` writes
  `BUILD_SHARED_LIBS` into the cache during `find_package`, after `add_library`. A fresh build
  directory configures static libraries once and `-fPIC -shared` from the second configure on
  (measured in an empty directory). With `-fPIC`, default-visibility functions are not inlined
  across functions; `-fno-semantic-interposition` or `-fvisibility=hidden` restores 44.0 to 44.7 ms.
  This affects every run since 12-04, including the six five-box runs of 12-05 (no-key depth
  frames collect in 68.4 ms there, 47.5 ms on 12-01).
- Drop root cause 2: at heavy views a depth frame carries about 450,000 free keys and took 157 ms
  even with the static library, so 10 Hz alone exceeds the single integration thread. At the
  static-library speed the estimated thread load is 0.66 at ordinary views and about 1.0 at heavy
  views, so pacing alone cannot bring `QUEUE_FULL` to zero.
- Environment: another agent's GPU job ran throughout (55 percent GPU). The same fixture replayed
  before and during that job differs by 1.01 to 1.02, so it does not explain the timings. Twelve
  idle ROS helper nodes left over from my own offline validation of this morning (domain 93) were
  present and have been stopped.
- Not done, by the standing rule that a failed gate is diagnosed only: no product or build change,
  no rerun, V3 and V4 not started. Decisions needed are listed in the status document under
  "待决策" items 6 to 8.

## Update: 2026-12-07, Livox message format and de-skew inputs (research only)

- The user asked what the Livox driver publishes, whether a real recording with lidar and joint
  angles exists under `work`, what de-skew needs, whether the scan pattern is required, and whether
  Livox provides a de-skew interface.
- No real recording on this machine. `~/work` holds no rosbag; the only recordings above 1 MB under
  `/home/adamliao` are simulation evidence; `~/work/robotarm_bags` holds the Orin perception notes
  only. The September teach-pendant bags and their decoded archive are gone. The user was asked for
  the location.
- Format, read from the official driver source (`livox_ros_driver2/src/lddc.cpp`): with
  `xfer_format: 0`, which the site launch files use, `/livox/lidar` is a PointCloud2 with x, y, z,
  intensity (float32), tag, line (uint8) and timestamp (float64), point_step 26. The header stamp is
  the first point's time; each point's `timestamp` is its absolute time in ns. With
  `xfer_format: 1` the CustomMsg carries `timebase` (first point) and a per-point `offset_time`
  relative to it.
- Correction written into the status document: an earlier line there said `xfer_format: 0` carries
  no per-point time. That was wrong.
- De-skew inputs: per-point time (available); the lidar pose at each point time from
  `/joint_states` at 100 Hz or more plus the kinematic chain; the lidar-to-host clock offset (PTPv2
  or measured); points sorted by time; one reference time per frame. The scan pattern is not
  needed. Neither the driver nor SDK2 de-skews. The official `livox_cloud_undistortion` is a ROS1
  reference that interpolates between the frame-head and frame-tail poses; without a given motion it
  uses the gyro and corrects rotation only.
- Cost, measured on the dev machine with a synthetic 20,000-point frame (script in `/tmp`, volatile):
  one tf2 lookup per point takes 213 ms per frame, a per-point Python loop 23.9 ms (27.8 ms with
  8 threads, because of the GIL), and a vectorized path with one pose per 1 ms bucket 1.63 ms.
  The pose is a function of time, so it is computed per bucket, not per point; no threads needed.
  Not measured on the Orin.
- No product code change, no simulation run.

## Update: 2026-12-07, perception chain overview document

- The user asked for one document covering the whole perception chain and the lidar questions
  discussed since 12-06. It is `docs/status/PERCEPTION_CHAIN_AND_LIDAR_20261207.md`, listed in
  `docs/status/README.md` and in the snapshot table under `docs/status/architecture/`.
- Method: three read-only subagents mapped the camera observation chain, the occupancy mapping
  chain, and survey, refresh and map consumption, each with file:line citations. I then checked
  every citation the document carries (file exists, line in range, first and last line of each
  range read) and the numbers against the status document and the run evidence.
- One correction came out of it. Survey view scoring has a visibility model for each enabled
  source, a pinhole projection for the camera and an elevation cone of minus 7 to plus 52 degrees
  for the lidar, OR-ed together and chosen by `integrated_sensors`. My earlier line saying the
  survey uses a camera model only was wrong; it is corrected in the status document and in memory.
- Facts not written down before: the installed profile keeps lidar out of the map
  (`operation_o_sources: rgbd`); lidar reaches the map through three processes and two hops; the
  operation runtime does not check evidence age (static environment premise); `query_freespace`
  and `wait_snapshot` have no production caller.
- No product code change, no simulation run.

## Update: 2026-12-07 afternoon, lidar-only verification plan, first step

- User direction: verify lidar performance according to the plan, in this order: commit the
  review and correct the documents, change the launch wiring and rebuild, rerun pure-lidar
  V2 for latency, then pure-lidar three-box and five-box closed loops.
- The other session's review is committed unchanged (`3a5fb4469`); the progress document and
  the overview carry its three corrections (`a5b3b42d8`).
- Change: with `operation_o_sources: lidar` the operation launch no longer starts
  `observer_depth_node.py`. A lidar-only map reads no depth rays, and the self-mask's
  single-threaded executor queued each lidar cloud behind depth clouds (hop p50 of 5, 56 and
  116 ms with 0, 1 and 2 optical outputs ahead, measured by the review). `rgbd` and
  `rgbd_lidar` are unchanged. The manifest records `observer_depth.adapter_started`. The
  simulation driver only subscribes to the depth topics for capture and diagnostics; no
  readiness gate waits on them.
- Tests: the parametrized composition test now asserts the adapter's presence per source.
  118 + 24 targeted tests pass on the source tree.
- Environment: another agent's GPU training job (4 hour budget) runs until about 16:59. Runs
  before then carry that co-tenant; the official latency reading is taken after it ends.

## Pointers

- `docs/status/PERCEPTION_CHAIN_AND_LIDAR_20261207.md` (perception chain overview, 2026-12-07)
- `docs/status/FIVE_BOX_MIXED_OPEN_PROBLEMS_20261206.md` (section 雷达接入验证轮; problems 13 and 14; 待决策 6 to 8)
- `docs/status/evidence/five_box_mixed_closed_loop/20261206/build_lidar_01/`
- `docs/status/evidence/five_box_mixed_closed_loop/20261206/input_profile.yaml` (lidar at 10 Hz recipe)
- `docs/status/evidence/five_box_mixed_closed_loop/20261206/obs_lidar_10hz_01/` (V2 run)
- `src/luggage_perception/luggage_perception/observer_depth.py`, `src/luggage_perception/luggage_perception/observer_lidar.py`
- `src/luggage_gazebo/luggage_gazebo/operation_launch.py`, `src/luggage_gazebo/launch/sim_world.launch.py`
