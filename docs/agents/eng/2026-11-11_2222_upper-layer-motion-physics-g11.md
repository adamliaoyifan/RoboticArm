# 2026-11-11 -- Upper-layer motion and physics integration progress

- historical_attempt_completed_at: 2026-11-12T00:36:49+08:00
- historical_status: superseded
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- parent: ULD-UPPER-LAYER-20261110
- subtask: MOTION-PHYSICS
- base_revision: e36b51206b08b210bcbb59b071ae1b1db2a4c81f
- started_at: 2026-11-11T21:41:19+08:00
- completed_at: n/a
## Summary

Whole-arm source-mesh queries, settled simulation input capture, connected stage
planning and native-call watchdog implemented in the isolated research worktree.
Integration remains active: no complete action or physical push has passed.

## Requirement

G9 A–D and section18 G11: joint choice before pick, actual controller/contact
physics, 54 release units and five full-action seeds. Geometry or endpoint IK
alone never satisfies the goal. Preserve collision/support thresholds.

## Changed

- Research-only full_arm.py, runtime_io.py, motion_feasibility.py,
  path_planning.py, stage_planner.py, planning_worker.py, controller_io.py.
- Fair candidate enumeration and contact-tolerance support-plane grouping.
- Runtime configuration, source model manifests and isolated FCL/OMPL pins.
- Effective self policy excludes only adjacent/fixed assemblies; sampled SRDF
  Never pairs do not exempt sensors against moving links in the new poses.

## Verification

- `source /opt/ros/humble/setup.bash; /tmp/uld-upper-python/bin/python -m unittest discover -s research/uld_upper_layer/tests -q`: 35 pass before final source binding.
- state_capture_g11_01: readiness failed because a capped high-rate clock
  buffer never spanned five seconds; raw poses retained, joint evidence missing.
- state_capture_g11_02: 24 lower boxes, actual payload and joints captured;
  exactly one clock, teardown complete. Actual pickup platform top differs from
  source config height; use observed settled box, never nominal spawn pose.
- endpoints_g11_01: two robot-collision-free handoff poses, not full actions.
- connected_paths_g11_01: aborted slow native-query/path attempt. Missing last
  native input/RNG state explicitly marks incomplete evidence; zero scored units.
- connected_paths_g11_02/03: watchdog-limited 120s diagnostic searches, no full
  plans. Full boundary trajectory/seed/query inputs now retained for replay.
- cProfile ten identical state checks: .164s, .106s in global self contacts.
  Removed computation of already-exempt fixed/adjacent pairs before querying.
- clearance_probe_g11.json: conservative AABB lower bound .0050197m versus
  exact .0324123m at identical q; addressed excessively fine interval refinement
  by exact queries near the conservative bound. Safety margin stays .005m.

## Result

In progress; no integration pass, no physical feasibility or reliability claim.
The worktree's intentional cleanup deletions remain unstaged. Evidence is only
under the primary workspace. No simulation remains running.

## Pointers

- docs/agents/discuss/2026-11-11_2143_uld-upper-layer-motion-physics-g11.md
- /tmp/elfin_uld_upper_layer_g1/docs/plans/ULD_UPPER_LAYER_V1.md
- docs/status/evidence/uld_upper_layer_v1/state_capture_g11_02/observation.json
- docs/status/evidence/uld_upper_layer_v1/connected_paths_g11_03/summary.json
- docs/status/evidence/uld_upper_layer_v1/query_profile_g11.pstats
- docs/status/evidence/uld_upper_layer_v1/clearance_probe_g11.json

Additional progress: 38 behavioural contracts pass, including native OMPL API,
mid-segment collision rejection, source-mesh invariance under common-ancestor
rotation, orientation interleaving and narrow-window endpoint preservation.
The optional ContactSurface callback was unavailable on installed DART, so its
uncommitted prototype was retired. The isolated pinned upstream Physics patch
compiled successfully; 4968/4968 positive contact messages contained complete
normals/depth in contact_capture_g11_03. Observed pickup-platform penetration was
approximately 1.38e-8m, not a configured fake value. No force feedback is used.
Evidence contains upstream/binary hashes and the exact observation-only diff.

Current connected_paths_g11_09 is an offline diagnostic search on settled inputs;
no physical controller execution, release calibration or final five-seed scoring
has run. Default 5mm safety and support policies are preserved. Diagnostics use
600s overall / 60s per-path budgets; default source remains 600s / 5s. These
intermediate results do not close MOTION-PHYSICS.


Further G11 progress: research commits 5182b83e and 492bcbfa preserve source-mesh
paths, native contact observation, necessary push endpoint screening and an
explicit ideal-vacuum physics-step adapter. Actual FollowJointTrajectory hold
was exercised in controller_rehearsal_g11_02: error_code=0, joint hold drift=0,
two distinct processed detach acknowledgements, detached pose commands=0.
This is wiring only; attachment, release stability and pushing remain untested.
The ideal adapter preserves collision masks/gravity and records command counts;
attach still requires an executor-side actual-contact gate.

connected_paths_g11_10 completed 73 candidate attempts, zero complete plans.
Necessary push sampling rejected the first 72; subsequent free inversion route
failed. RRT range is now external ompl_range_rad=.35rad (unscored diagnosis).
connected_paths_g11_11 was interrupted after about240s during geometric withdrawal
SAT; its yielded candidates had not been flushed, so diagnostic_stop.json marks
capture incomplete. Native sampled CPU profiling was denied by ptrace policy;
only the preserved KeyboardInterrupt stack identifies the active operation.
Added incremental geometry boundaries/deadlines before rerunning. Conservative
AABB projection prefilter retains original SAT for near/overlapping obstacles;
40 tests pass, including rotated and margin collision cases. New run12 generated
400 geometry proposals in7.47s and is still searching connected paths. No chosen
pose, contact condition or margin is hardcoded to force success. All these runs
are unscored. Native and ROS wiring rehearsal owned teardown completed.


Commit6fc62c25 adds full-action pick-IK branch backtracking and bounded incremental
geometry traces;42 tests pass. Cartesian direct free-inversion probe hit actual
link3/camera clearance4.694mm, so no straight path claim. Guided flip probe also
rejected camera/arm-payload approaches; failures are under search12. Alternative
outside lateral-guide test is an unscored hypothesis probe. Search13 runs the
committed branch-backtracking implementation, zero scored units, large diagnostic
1800s budget. None of these partial gates establishes a complete executable plan.


Source4fe278f1 derives per-body joint radii from URDF downstream translations and
actual collision vertices, including attached TCP offset; unknown bodies reject.
45 source/behaviour contracts passed. Source-bound free inversion certified479
checks/104224 virtual1mm subdivisions in the direct probe; still only a segment.
Search14 exposed a distinct RRT simplifier path-proof defect: both raw paths
(18/22 states) were fully certified, edited paths lost edge proof and exhausted
phase time. No unproved path accepted; stop marked incomplete missing returned
path states. Instrumented replay captured all states/per-edge cache statuses;
historical source reconstruction matches every recorded hash in returned_edge_proof_probe/source.

Commit5288af67 retains the original certified RRT path if edited edges lack proof,
caps simplifier queries with runtime0.5s phase budget, and shares geometry/path
outer deadlines. An aborted worker's late completed result cannot count.47 tests
pass including genuine native RRT detour and external deadline propagation.
Two replayed source-mesh flip segments both pass after repair in11.19s; only one
edited path was certified, the other used its original certified RRT path. No
whole-action or physical feasibility claim. Search15 is now unscored on5288af67,
400 proposals/1800s global/15s path diagnostic, source/config frozen for this run.
No owned Gazebo is running; physical release54/5seed gates remain outstanding.


Generation1 stopped and acknowledged as superseded by G12 generation2. No
integration pass. One complete source-certified nominal12-stage plan is durable
at connected_paths_g11_15/action_0073/result.json (309.323581s), but no physical
full action. Native1kHz q/payload/wrist observations and SDF panel identity added;
51 tests and controller_rehearsal_g11_03 pass. Native FK discrepancy~3e-15m.
New authoritative thread2026-11-12_0036_uld-upper-layer-motion-physics-g12.md;
plan/source004fae997d1bda9d64f76b4cf70e7c3a9669ca05. No Gazebo remains.
