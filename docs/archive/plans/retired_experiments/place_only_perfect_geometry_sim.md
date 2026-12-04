# Place-only simulation with perfect cargo geometry

Date: 2026-09-14

Parent: `PLACE-ONLY-20260914`

Subtask: `POS-1`

Owner: `claude/glm-5.3`

Execution base and plan revision: `88ae2db`

## Objective

Validate placement planning, carried-payload execution, physical release, and
container occupancy-map commit without waiting for perception or pick.

The simulator starts each case with the end effector at a deterministic carry
start pose directly over the test box. The eval harness supplies an exact 3D
box pose/size, attaches the physical box to the suction tool and PlanningScene,
and invokes the production chain beginning at `ComputePlacement`.

This is an eval-only perfect-input experiment. It proves the place/map segment;
it does not prove detection, geometry estimation, pick, or full orchestration.

## Isolation and architecture constraints

- Add a separate place-only launch/profile and driver, or an explicit
  eval-only mode in the existing place smoke driver. Production defaults and
  the normal orchestrator path must remain unchanged.
- Do not start semantic/perception nodes. Do not call `DetectLuggage`, generate
  pick waypoints, execute a pick segment, or wait for YOLO/camera readiness.
- The exact cargo descriptor is constructed only in the eval driver and is
  passed through the ordinary `ComputePlacement` and `BuildMotionSequence`
  service contracts. Production planning nodes must not import Gazebo/eval
  truth or branch on a `sim_mode` success path.
- Container geometry uses the normalized descriptor and `geometry_hash` from
  the authoritative geometry kernel. Placement containment uses the oriented
  payload box and swept geometry, not center-only or AABB-only acceptance.
- Initial occupancy is a declared, serialized map fixture. Subsequent map
  changes use the production `AddPlacedBox`/cargo-map commit path only.
- Commit occurs only after successful release and physical pose verification.
  Failed planning/execution/release cases must not mutate occupancy.
- Use a clean isolated worktree. One Gazebo stack only; acquire the simulator
  lifecycle lock, run `scripts/stop_sim.sh` before each independent streak,
  remove orphan bridge/systemd processes described by the lifecycle rule, and
  prove zero residual relevant processes after teardown.

## Required implementation behavior

1. Reset the world and cargo map to the declared case fixture.
2. Spawn the selected catalog box at the known pickup fixture pose.
3. Move or initialize the arm so the suction center is on the box top-center
   within 5 mm XY and 5 mm Z; enable vacuum and verify both simulator attachment
   and the matching attached collision object. This setup is not scored as
   pick.
4. Create an exact `DetectedLuggage`/placement request from the declared box
   size and pose. Record `input_source=eval_perfect_geometry`.
5. Call the production `ComputePlacement`; validate its map revision and
   geometry hash; build the production place sequence.
6. Execute transit/traverse/insert/descend, settle, release, retreat, and verify
   the physical final pose.
7. Commit exactly once through the production cargo-map API. Query and save the
   post-commit surface map before the next box.
8. On any failure, freeze evidence before teardown/rerun and preserve the box
   when carrying until the eval recovery path explicitly secures/releases it.

## Workload

Use `ROS_DOMAIN_ID=7`, headless Fortress, the calibrated scene/container
configuration at the execution revision, and fixed seeds recorded in the
manifest.

Run three consecutive clean streaks. Each streak contains these cases in order:

| Case | Initial map | Cargo | Expected result |
|---|---|---|---|
| P0 | empty known-free interior | carryon | successful floor placement and first commit |
| P1 | P0 committed map | standard | successful non-overlapping placement and second commit |
| P2 | P1 committed map | large | successful non-overlapping placement and third commit |
| P3 | serialized saturated fixture with no valid footprint | carryon | fail closed as `BIN_FULL`/`NO_FEASIBLE_CANDIDATE`, with no motion and no map change |
| P4 | serialized obstacle leaving a geometrically tempting but swept-path-blocked slot | standard | candidate rejected before execution, or a different collision-free candidate succeeds |

P0-P2 are persistent within a streak: placed boxes remain in Gazebo,
PlanningScene, and the cargo map. A new streak resets the complete world/map.

## Acceptance criteria

All three streaks must pass on one clean implementation commit.

### A. Isolation and setup

- Perception/semantic nodes are absent and detector inference count is zero.
- Detect service calls, pick motion segments and pick action goals are exactly
  zero. The first scored production operation is `ComputePlacement`.
- Every P0-P2 setup has simulator attachment and one matching PlanningScene
  attached object before placement; tool-to-box-top error is at most 5 mm per
  axis and the supplied box dimensions exactly equal the case manifest.
- Setup failure is `FIXTURE_SETUP_FAILED`, not a place failure, and forces a
  replacement case after evidence is saved.

### B. Placement planning

- P0-P2 return a candidate whose request ID, map revision and geometry hash
  match the input snapshot.
- The full oriented box is inside the authoritative inner hull with at least
  10 mm configured clearance. Its footprint has zero intersection with every
  previously committed footprint; swept geometry has zero collision against
  container, robot-external obstacles, and placed boxes.
- Every generated candidate and rejection reason is retained. Exhausting
  candidates must not be relabelled `BIN_FULL` unless the geometric capacity
  test independently proves no footprint fits.
- P3 produces zero motion goals and preserves the exact pre-case map digest.

### C. Motion, release and physical placement

- P0-P2 complete all required place segments. `insert` and `descend` Cartesian
  fraction are each at least 0.95; `descend` uses no OMPL fallback.
- Vacuum remains enabled and payload attachment remains true until successful
  descend plus release-settle. Release precedes retreat; map commit follows
  physical verification and retreat.
- Final box center error from the selected slot is less than 40 mm XY and
  30 mm Z; absolute roll and pitch are below 2 degrees; one-second post-release
  drift is below 20 mm; the oriented box is fully inside the inner hull.
- No payload loss, container collision, placed-box collision, uncontrolled
  detach, or carrying-state recovery violation occurs.

### D. Occupancy-map update

- Map revision increases exactly once for each successful P0-P2 commit and
  never changes for P3 or a failed P4.
- `committed_box_count` equals successful unique box identities: 1, 2, then 3.
  Repeating an identical commit is idempotent and does not change revision,
  count, or grid digest.
- For each new box, the changed-cell footprint has IoU at least 0.90 with the
  independently rasterized oriented GT footprint after resolution clipping.
  Changed-cell height differs from the verified box top by no more than one
  grid resolution; cells outside the footprint do not change.
- The next `ComputePlacement` consumes the exact prior post-commit revision and
  does not overlap earlier boxes. Saved pre/post maps must replay to identical
  candidate IDs and rejection codes.

### E. Repetition, resources and teardown

- P0-P2 pass in all three consecutive streaks (9/9 place successes); P3 passes
  its negative assertion 3/3; P4 satisfies its safe alternative 3/3.
- Record per-stage wall/ROS duration, MoveIt error/fraction, controller result,
  real-time factor, CPU/RSS, queue/drop counters and map-commit latency. No
  process crash, executor starvation, unbounded buffer, or RTF below 0.8 for
  more than five consecutive wall seconds is allowed.
- `/clock` has exactly one publisher during scoring. After every streak,
  relevant simulator, bridge, MoveIt and test-driver process counts are zero.

## Required commands and tests

The owner records final exact commands in the evidence manifest. At minimum:

1. Focused unit tests for fixture construction, perfect descriptor isolation,
   no-pick/no-detect guards, commit ordering/idempotency, occupancy diff scoring,
   P3/P4 failure classification, and dump completeness: three consecutive runs,
   zero failures/errors/skips/retries.
2. Existing placement, waypoint, packing, cargo-map and orchestration contract
   tests: one full run with zero regressions or newly skipped tests.
3. `colcon build --packages-up-to luggage_gazebo --event-handlers console_direct+`
   with exit code zero.
4. One dry-run planning matrix before physical execution; then the three clean
   P0-P4 streaks above. A failed streak is retained and does not count; fix the
   cause and restart from streak 1 on a new clean stack.
5. Static scan proving production planning/orchestration files contain no new
   Gazebo/eval-truth import and the eval-only mode is not a production default.

## Failure evidence and dump matrix

Evidence root: `docs/status/evidence/place_only/<timestamp>/`.

| Boundary | T1 trace | Failure trigger | T2/T3 payload | Window | Format / budget | Replay/inspection |
|---|---|---|---|---|---|---|
| Fixture setup to exact cargo request | case/seed, entity, dimensions, tool/box transforms, attach states | pose tolerance, identity, vacuum or scene-attach mismatch | world/entity pose, TF, joint state, collision object, exact request and setup log | setup plus 2 s before/after | JSON/MCAP, 20 MiB | fixture-focused test/driver case replay |
| Occupancy snapshot to placement candidates | geometry hash, map revision/digest, candidate/rejection IDs | no candidate, stale identity, overlap, hull or P3 classification error | complete pre-map, cargo request, every candidate and rejection reason | one request | JSON/NPZ gzip, 25 MiB | offline placement replay |
| Selected slot to MoveIt/controller | waypoint/segment IDs, scene digest, fractions, error codes, latency | planning failure, fallback, collision, timeout | TF, joint state, PlanningScene/ACM/attached object, requests/responses, trajectory | 2 s pre, full segment, 2 s post | MCAP/JSON/YAML, 80 MiB | isolated planning replay |
| Release/retreat to physical verification | vacuum/attachment events, planned-vs-actual joints, box pose, settle/drift | early detach, payload loss, pose/drift/tilt/hull failure | controller trace, Gazebo reference pose, vacuum state, scene before/after | 3 s pre through 3 s post | MCAP/CSV/JSON, 80 MiB | release verification replay |
| Verified pose to map commit and next request | commit ID, pre/post revision/digest/count, changed-cell stats | missing/double/failed commit, bad footprint/height, outside-cell mutation | full pre/post surface maps, independent GT raster, API request/response, next request | commit plus next planning request | JSON/NPZ/PNG, 30 MiB | occupancy-diff and next-candidate replay |

T0 manifest and T1 trace are mandatory for every case. T2 freezes the first
divergent boundary before rerun. T3 is enabled only for the localized module
and may add IK candidates, collision contacts, scorer terms, or mapper cell
writes. A T3 run is marked debug-overhead and is not scored for timing.

Limit retained output to 150 MiB per case, 600 MiB per streak, and 2 GiB total.
Keep all failures plus the final three passing streak summaries; compress MCAP
and numeric arrays. T1 overhead must stay below 5% wall time and 75 MiB RSS.
Missing/unjoinable artifacts or `capture_complete=false` make the case invalid
and require instrumentation repair before another attempt.

## Completion

Commit implementation/tests, write an eng role note, and close the mailbox item
with the exact commit, commands, case table, evidence pointer, capture-health
result, and teardown proof. State explicitly that the result validates only
perfect-input place/map behavior and leaves perception and pick unvalidated.
