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
and checked. V1a, V1b and V2 are done (results in the updates below). The `rgbd_lidar` V2 missed
three of its five criteria. After the user set the direction to lidar-only mapping, the lidar-only V2
passed all five criteria twice, and the lidar-only three-box run completed box 1 and stopped at box 2
on a camera-side detection failure; V4 is paused until the user decides how to proceed. In the evening the
lidar-only map was compared with the earlier maps in figures, and the wall holes were traced to the +y side
wall's surface layer and to crossed frames undoing hits (research only, see the last update).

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
- Lidar-only V2: done, five of five criteria passed twice; lidar-only V3: done, `INCOMPLETE` at box 2
  (camera-side detection). See the 2026-12-07 afternoon update below.
- V4: not run; paused until the user decides.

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

## Update: 2026-12-07 afternoon, lidar-only V2 and V3 results

- Evidence root: `docs/status/evidence/five_box_mixed_closed_loop/20261207/`, revision `c68754df1`,
  profile `input_profile_lidar_only.yaml`, build `build_lidar_only_depthskip_01` (check_install 378 pass).
- The other agent's GPU job ended before 13:53, so the clean reading was taken then.

| Run | Content | GPU co-tenant | Outcome | Integrated / raw | `QUEUE_FULL` | Latency p50 / p90 / p99 | Max | Final map unknown / all-free columns |
|---|---|---|---|---|---|---|---|---|
| `lidar_only_v2_depthskip_01` | survey only | yes (81 percent at start) | `ENTRY_SURVEY_COMPLETE`, 2 min 24 s | 1,095 / 1,101 | 0 | 19 / 45 / 64 ms | 189 ms | 9,582 / 6,810 |
| `lidar_only_v2_depthskip_02` | survey only | no | `ENTRY_SURVEY_COMPLETE`, 2 min 28 s | 1,082 / 1,088 | 0 | 19 / 43 / 60 ms | 410 ms | 7,623 / 6,917 |
| `lidar_only_t3_01` | three boxes | yes (74 percent at start) | `INCOMPLETE`, 11 min 36 s | 1,439 / 1,533 | 0 | 54 / 74 / 101 ms | 504 ms | survey-end 9,759 / 6,887 |

- V2 passes all five criteria in both runs. `ROBOT_NOT_SETTLED` is 0. Layer-0 occupied cells are the
  same three at the +x wall base. Every frame that was not integrated has a reason: 6 and 5 payload
  transitions in the survey runs, plus one raw frame in the clean run that the gate did not pass
  (25.3 s); in the three-box run the self-mask refused 91 frames, 88 with acquisition stamps
  within the first 9.2 s of sim time (each waits out its 0.2 s timeout), before
  the TF tree connects `livox_frame` to `elfin_base`, and 3 are payload transitions.
- Frames above 200 ms (0, 1 and 3 per run) are the first frame of a new recorder file. The self-mask's
  own TF wait and the observer's timing on those frames are normal; the recorder restart separates the
  receive times of the two hops. Not processing time.
- Controlled comparison for the wiring change, self-mask hop: Stage 2 run (depth adapter running)
  p50 5 / p90 36.9 / p99 176.9 ms with 79 of 972 frames above 50 ms; adapter stopped, p50 4 /
  p90 21-23 / p99 43-45 ms in both runs.
- The GPU co-tenant has no visible effect on this chain (p99 64 against 60 ms).
- The three-box run is 35 ms slower per frame than survey-only, and the cause is phase, not load: in
  that run `/tf` stamps are 30 ms later than lidar stamps (lidar 10 Hz, `/tf` 20 Hz, phase set by the
  start order), so the self-mask waits for the first TF after the acquisition stamp on every frame
  (tf_wait p50 32.3, p99 37.9 ms). In both survey runs the two are in phase and the wait is 0.
  Processing itself is about 6 ms. On the robot `/joint_states` runs near 100 Hz, so this is at most 10 ms.
- Three-box, box 1 (carryon): prepare, execute, release and settled admission all pass with a lidar-only
  map. Post-place top coverage 0.448 (213/475, threshold 0.6); the explorer chose `interior_probe_07`
  (lidar-cone ranking) and coverage became 0.865.
- 36 current-source checks during box 1: no `CURRENT_SOURCE_REFUSED`, no refresh triggered by new
  occupied cells. 34 found the map equal to the planned one; 2 found it changed and admitted the
  source (in carry: 7 added, 21 removed; after release: 576 added, 5,405 removed).
- The lidar numbers of the three-box run cover two recorded windows only: the entry survey (t <= 120 s)
  and the failure window of box 2 (t = 600-653 s). The map revision in the receipts goes from 589 at the
  end of the survey to 1260 at the end of the run.
- Three-box, box 2 (standard): `COMPLETE_MATCHING_OBSERVATION_UNAVAILABLE` after 30 s at the named
  observe pose. The failure frame has `yolo=[]`, `DETECT_NO_CLOUD`. Offline, the same model
  (`yolov8s-world.pt`, same 8 prompts) on the same frame gives at most 0.176 for the suitcase
  (threshold 0.2), as a loose box that includes the suction panel. Box 1 was detected from the same
  pose. This is the residual recorded under problem 12 (YOLO returns nothing), seen online for the
  first time. It is in the camera chain and unrelated to lidar mapping.
- Not done, by the standing rule that a failed gate is diagnosed only: no product change, no rerun,
  V4 not started. The choice between rerunning V3, fixing the standard-box detection first, or going
  to V4 is recorded as decision 9 in the status document.
- Documents: results in `PERCEPTION_CHAIN_AND_LIDAR_20261207.md` 9.11 (problem table, decisions and
  evidence list updated to match) and in the status document's "纯雷达仿真验证" block, problem 12 and
  decision 9.
- Scripts (volatile): `/tmp/box4/survey_metrics.py` (per-hop and end-to-end latency from a run's bags),
  `/tmp/box4/maprev_trace.py` (map revision per 30 s bucket), `/tmp/box4/outlier_probe.py`,
  `/tmp/box4/yolo_check.py`, figure `/tmp/box4/runs/t3_box2_failure_rgb.png`.

## Update: 2026-12-07 evening, map comparison figures and the cause of the wall holes

- Request: intuitive figures comparing the lidar-only occupancy map with the earlier maps, and a definite
  account of what the wall holes are. Research and figures only; no product change, no simulation run.
- Figures in `docs/status/evidence/lidar_progress_review/20261207/claude_viz/`, each with a JSON of its
  numbers and a clean text audit: `map_compare_sections.png` (top view of the unknown cells below 0.89 m
  and a y-z section at x = -0.435 m, four recipes), `map_compare_3d.png` (unknown and occupied cells in
  3D, three recipes, four angles, true scale), `wall_holes_face.png` (the +y wall surface layer, fused
  against lidar-only), `wall_holes_mechanism.png` (one frame's beam lattice, beams crossing the surface
  layer, the log-odds trace of a hole cell, the far end's endpoint positions). `render_*.py` render from
  the three npz files next to them; `extract/` holds the scripts that built those files.
- Same-metric comparison of survey-end maps (structure cells = occupied in at least 3 of 6 maps, 4,875):

  | Map | Unknown | All-free columns of 7,425 | Door-top unknown | Unknown below 0.89 m | Structure marked free |
  |---|---|---|---|---|---|
  | camera only, one fixed view (12-05 production) | 106,000 | 3,144 | 8,764 | 48,880 | 531 |
  | camera + lidar, survey v2 (12-06) | 12,455 | 6,566 | 1,874 | 2,409 | 122 |
  | lidar only, no flipped views (12-07 stage 1) | 32,608 | 5,015 | 14,828 | 3,229 | 755 |
  | lidar only, flipped views (12-07) | 7,623 | 6,917 | 1,111 | 454 | 486 |

  Not a controlled comparison: the fused map predates the flipped survey views.
- The camera-only map's unknown volume is 91 percent in the +y half (90,992 of 97,236 cells outside the
  door-top zone), at every x. The survey-v2 maps keep a pocket on the +y side near the door (x < -0.3 m,
  z 0.9-1.7 m).
- **Correction of my earlier answer.** I had said the holes are on the far wall (x > 0.6 m). They are in the
  +y side wall's surface voxel layer (y 0.955-0.975 m, surface at 0.9697 m): 232 of 3,657 wall cells read
  free in the lidar-only map against 33 with camera + lidar. The far end's panel is at x = 0.7657 m, outside
  the map's x limit (0.755), so 88 percent of lidar and 91 percent of camera returns with x >= 0.715 m are
  not integrated and both maps show free voxels up to the edge.
- Cause, verified by replaying every one of the 1,082 lidar frames with the store's own rule (hit +0.847,
  crossed -0.405, clamp to [-2.0, +3.511] after every frame, octomap's exact ray traversal): the model
  reproduces all 3,657 cell states.
  - One frame's endpoints on the wall form a lattice with median gaps of 40 mm along x and 80 mm along z;
    the densest frame hits 242 of the 2,070 voxels in the z 0.95-1.55 m window.
  - Beams that end in a neighbouring voxel cross the 14.7 mm of air inside the surface voxel (one frame:
    130 beams hit 130 voxels, 12 more voxels are crossed without an endpoint; incidence median 62 degrees).
  - The clamp at +3.511 is worth 9 crossed frames, so a long run of crossed frames undoes any number of
    earlier hits. Hole voxels get an endpoint in a median 0.36 of the frames that touch them (occupied
    voxels 0.67; with the camera every touched wall voxel gets an endpoint), and their longest run of
    touched frames without an endpoint has a median of 20 frames (occupied voxels 3).
  - Every hole voxel was hit at some point; 27 of the 33 fused-map holes were never hit by the camera.
- Not verified: whether a real Mid-360 (non-repetitive scan) leaves such holes, and whether the holes
  matter to planning. Possible fixes (all in the observer's C++) are listed and not made.
- Documents: `PERCEPTION_CHAIN_AND_LIDAR_20261207.md` 9.12 (also one-page item 9, problem 15, decision 7,
  evidence list) and the status document's new block after "纯雷达仿真验证".

## Update: 2026-12-07 night, V3 and V4 against the parallel Stage 3 line, box 2 on both builds

- Request: what V3 and V4 are, and whether other agents are advancing them. Read-only; no product
  change, no simulation run.
- V3 is this round's lidar-only three-box closed loop and V4 its lidar-only five-box mixed closed loop
  (V0 build and tests, V1 offline equivalence and V2 survey only come first). V3 ran once
  (`lidar_only_t3_01`, stopped at box 2). V4 has not been started.
- A parallel campaign, LIDAR-STAGE3-20261207, is run from another session (cursor/gemini-4-neon) with
  Codex on ST-3B (self-mask performance, `6d3c22f2b`) and Grok-4.7 on the exclusive Gazebo acceptance
  ST-3D. Its gate G3-B is this round's V2 and its gate G3-C is this round's V3. Its plan has no
  five-box item, and `docs/agents/discuss/OPEN.md` has no row for V4.
- ST-3D g3 (22:28 to 23:00, `build_stage3_02`, `frontend_mode=cpp_direct`): G3-B 2/2 pass. G3-C
  `three_box_lidar_cpp_01` placed box 1 and stopped at box 2 with
  `COMPLETE_MATCHING_OBSERVATION_UNAVAILABLE`, failure frame `yolo` length 0, `DETECT_NO_CLOUD`: the
  same stop as `lidar_only_t3_01`. It is recorded as pass against the gate's lidar-side bars; the run
  itself is `INCOMPLETE`. Evidence: `docs/status/evidence/lidar_stage3_20261207/st3d_g3/summary.md`.
- Offline recheck of both failure frames with the same model and prompts, boxes drawn back on the
  frames: both are the same top-down view with the standard box whole and centred in the image. The box
  that fits the suitcase scores 0.062 (Stage 3 run) and 0.094 (`lidar_only_t3_01`). The higher boxes
  (0.103 to 0.136 and 0.127 to 0.176) sit on the whole platform or on the grey block at the right, not
  on the suitcase. All are below 0.2. So the 0.176 recorded earlier is not the suitcase being just
  under the threshold: at this pose the detector barely responds to the suitcase, and a threshold of
  0.1 would admit the platform and block boxes first. Comparison figure `/tmp/box2_fail_boxes.png`
  (volatile).
- Three stale `b3_o_rerun.sh` polling loops from 2026-11-05 are still alive under `/tmp/occ-compare-g3/`;
  not mine, left alone.
- Documents: status document problem 12 (evening addendum), its table row, decision 9 and the V3
  bullet; `PERCEPTION_CHAIN_AND_LIDAR_20261207.md` 9.11.

## Pointers

- `docs/status/PERCEPTION_CHAIN_AND_LIDAR_20261207.md` (perception chain overview, 2026-12-07)
- `docs/status/FIVE_BOX_MIXED_OPEN_PROBLEMS_20261206.md` (section 雷达接入验证轮; problems 13 and 14; 待决策 6 to 8)
- `docs/status/evidence/lidar_progress_review/20261207/claude_viz/` (map comparison figures, wall-hole accounting, extraction scripts)
- `docs/status/evidence/five_box_mixed_closed_loop/20261206/build_lidar_01/`
- `docs/status/evidence/five_box_mixed_closed_loop/20261206/input_profile.yaml` (lidar at 10 Hz recipe)
- `docs/status/evidence/five_box_mixed_closed_loop/20261206/obs_lidar_10hz_01/` (V2 run)
- `src/luggage_perception/luggage_perception/observer_depth.py`, `src/luggage_perception/luggage_perception/observer_lidar.py`
- `src/luggage_gazebo/luggage_gazebo/operation_launch.py`, `src/luggage_gazebo/launch/sim_world.launch.py`
