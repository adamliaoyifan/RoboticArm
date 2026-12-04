# MOTION-OCC — occupancy-aware multi-path place motion

- status: draft
- parent: REAL-SCENARIO-20260920
- subtask: MOTION-OCC
- generation: 2
- owner: eng/cursor/grok-4.6
- base_revision: 870c1ff49044e97914bade3893c3df294e4c65cc
- dispatch_ready: no
- closes: RS-27
- simulator: exclusive Gazebo for A1 only; A0 is launch-free

Generation 2 adds **multiple target placements** and a first-version
trajectory selector over `(slot, path)` pairs. Generation 1 covered a
single `ComputePlacement` slot only.

Confirmed scope:
- Extend `ComputePlacement.srv` with a ranked candidate list (`slot` stays
  the top-scoring one).
- Wire the ROS-free module, production `motion_planner_node`, and a
  `motion_occ` eval driver.
- OMPL: inject occupancy into the PlanningScene **and** re-sweep the
  returned trajectory (fail closed if the sweep rejects).

## Goal

Every place-motion planner (cartesian interpolation, OMPL, or later search)
must query the **current cargo occupancy** at the request `geometry_hash` /
`map_revision`, emit a **set** of occupancy-checked paths **across the
top-K placements**, and select one by a scalar cost with four terms:
**placement**, **dimension**, **safety**, and **efficiency**. Execute the
winner. An empty feasible set fails closed with a motion/path reason, never
`BIN_FULL` or `PLACE_CANDIDATE_EXHAUSTED`.

Normative contract: `docs/architecture/placement.md` (Place motion through
occupancy). Tracked gap: `RS-27`.

This subtask does **not** close OCC-1 coverage ≥ 0.40. It does not remove
the planned-geometry `AddPlacedBox` lock (`RS-2` / `RS-3`). It does not
treat Gazebo contacts as occupancy.

`dispatch_ready` stays `no` until this file is in a Git commit used as
`plan_revision`.

## Why OCC-1 trial 1 failed

Evidence `docs/status/evidence/cargo_map_integrate/2026-09-20_1405/`:
carryon placed, then standard `PLACE_PLAN_traverse` cartesian fraction
0.859 (portal `(0.605, 0.14, 1.65)` → above-slot `(1.18, 0.14, 0.957)`),
OMPL fallback `FAILURE` 99999. Humble `motion_executor` collision-checks
MoveIt URDF, the attached payload, and `scene_manager` boxes. It does not
read `surface_2d`, does not keep a scored path set, and does not raise /
offset / detour around occupied columns.

Retrying the same occupancy-blind line is out of contract.

## Data flow

```text
ComputePlacement (top-K slots + scores)
        |
        v
PlacePathPlanner  <----  /luggage/cargo_map/surface_2d
        |
        +--> occupancy_place_paths: per-slot path variants
        +--> swept-payload occupancy sweep
        +--> ProbeMotionSegment (IK + cartesian fraction)
        +--> selector: min cost over (slot, path)
        |
        v
PlanMotion / motion_executor (honor waypoints)
        |
        +--> PlanningScene cargo_occ_* boxes (cartesian + OMPL)
        +--> FK re-sweep of returned joint trajectory
```

Placement-level selection lives in the caller (`PlacePathPlanner` / eval
driver). `motion_planner_node` still executes one `PlanMotion` segment;
it injects occupancy and re-sweeps.

## Design

ROS-free module `src/luggage_planning/luggage_planning/place/occupancy_place_paths.py`.
ROS-free orchestrator `src/luggage_planning/luggage_planning/place_path_planner.py`.
The node/executor calls them. Those modules must not import `rclpy` or
`moveit_msgs`.

### Top-K placements

`src/luggage_msgs/srv/ComputePlacement.srv`:

- request `int32 max_candidates` (0 = planner default, typically 5)
- response `SlotSpec[] candidates` (score-sorted, feasible only;
  `candidates[0] == slot`)
- response `float64[] candidate_scores` and `string[] candidate_reasons`

`placement_planner_node` fills these from the existing
`solve_placement` ranked feasible list. No solver algorithm change.
Empty feasible list keeps today's `reason_code` taxonomy.

### Occupancy query

Input is the same height field the solver reads: per-column `peak`, `state`,
`confidence`, plus `geometry_hash` and `map_revision`. Fail closed on hash
or revision mismatch with the `ComputePlacement` request that produced the
slot.

Treat as obstacles for the swept payload and arm:

- occupied columns (sensor or geometry);
- `unknown_above_floor` columns;
- occupied columns inflated by `inflate_m` (config; default 0.05 m) so a
  partial sensor blob still blocks a corridor.

Unknown-at-floor (`peak ≈ floor_z`, `floor_prior`) is free at heights above
the floor. Do not fill unobserved columns from the planned slot (`RS-2`).

Sweep the oriented payload AABB (plus a conservative arm-capsule radius
from config) along each polyline at map resolution. Collision is
**infeasible**, not a finite cost.

### Candidate generation

When planning a place carry segment (`transit` / `traverse` at minimum),
produce a set, not one discarded cartesian plus one failed OMPL call.

Required generators (N ≥ 2 whenever the first candidate is in collision,
below `cartesian_min_fraction`, or has no IK; cap `max_candidates`, default
8):

| Method | What |
|---|---|
| `direct` | Current portal → above-slot cartesian |
| `raised` | Same XY, portal and via z raised by `{0.05, 0.10, 0.15}` m, capped by remaining inner height |
| `offset` | Lateral offsets inside the hull (`±0.10`, `±0.20` m on the opening-tangent axis) |
| `via_clear` | One via beside the occupied peak (highest column under the direct segment), then to the slot |

If that cartesian set is empty, request additional free-space searches
(OMPL or equivalent). Convert each joint trajectory to an EE+payload
polyline and run the **same** occupancy sweep. A MoveIt-only collision
world of URDF plus `scene_manager` boxes is not sufficient; occupancy must
be in the check (inject occupied columns as collision objects **or** reject
any search path that fails the sweep).

`waypoint_generator.corridor_clearance` (1-D max height) is not the
selector. It may seed `raised` heights. `MotionSegment.waypoints` may carry
the selected polyline; cartesian execute must honor intermediate waypoints,
not only `target_pose`.

### Cartesian and OMPL occupancy

`motion_executor.py`:

- `_plan_cartesian` sends `request.waypoints = list(segment.waypoints) +
  [target_pose]` so a selected polyline is flown, not a straight line.
- `set_occupancy(snapshot, payload)` hook. After `GetCartesianPath` and
  after an OMPL `MoveGroup` plan (`plan_only=True` when occupancy is set),
  convert the returned `joint_trajectory` to an EE polyline via
  `GetPositionFK` and re-sweep. Sweep failure is `PLACE_PATH_INFEASIBLE`
  before `ExecuteTrajectory`.
- Keep `avoid_collisions=True`. Occupancy is an added gate.

`motion_planner_node.py`:

- Subscribe `/luggage/cargo_map/surface_2d` (transient-local).
- Parameters: `inflate_m`, `arm_radius_m`, selector weights,
  `max_candidates`, `max_occ_objects` (default 200). Wall-clock
  `occupancy_freshness_s` default 0 (latched map is valid; revision pin
  is the freshness contract). A live-cloud 0.20 s window must not
  invalidate a latched map.
- Before place carry segments (`transit`, `traverse`), publish merged
  occupancy columns as PlanningScene boxes `cargo_occ_<ix>_<iy>` via
  `planning_scene_client` (batch apply), remove them after the segment.
  This is what makes `RRTConnect` route around cargo; the re-sweep is
  the proof.
- Stale/absent occupancy while occupied cells exist fails closed.

### Trajectory selector v1 (multi-placement)

`PlacePathPlanner` takes the K slots from `ComputePlacement`, builds
per-slot carry variants (`direct` / `raised` / `offset` / `via_clear`),
sweeps occupancy, probes IK plus cartesian fraction, and scores survivors.

Feasibility gates (reject, never a finite cost): sweep collision, no IK,
fraction below `cartesian_min_fraction` with no occupancy-clean OMPL
alternative, payload wider than the free aperture along the path.

```text
cost = w_placement * C_place + w_dimension * C_dim
     + w_safety * C_safe + w_efficiency * C_eff
```

- `C_place = 1 - normalized solver score` so a cheap path into a worse
  slot does not beat a slightly longer path into a better slot.
- `C_dim` — swept payload versus the minimum free aperture; 0 with
  margin, rising to 1 as clearance approaches payload size.
- `C_safe = 1 - clip(min_clearance / safety_ref_m, 0, 1)`,
  `safety_ref_m = 0.10`.
- `C_eff = 0.5 * max(0, path_length / straight_length - 1)
  + 0.5 * (1 - cartesian_fraction)`.

Weights live in
`src/luggage_planning/config/place_path_selector.yaml`
(`w_placement 1.0`, `w_dimension 1.0`, `w_safety 1.5`,
`w_efficiency 0.5`). Tests pin the file, not call-site constants.

Execute the minimum-cost feasible `(slot, path)`. Dump every tried row:
slot index, method, waypoints, infeasible/reason, the four cost terms,
total, selected flag.

New fail-closed code: `PLACE_PATH_INFEASIBLE`. Do not reuse `BIN_FULL`.
Segment names `PLACE_PLAN_traverse` remain the execute-stage label when a
selected path still fails MoveIt execute.

## Out of scope

- OCC-1 footprint coverage ≥ 0.40
- Production `IntegrateCargoView` caller (`RS-7`)
- Planned-pose cargo-map commit (`RS-2`)
- Numeric weights in `docs/architecture/`
- Replacing OMPL with a custom global search as the only generator
- Pick-path selection (place carry only)

## Acceptance

Dirty-state rule: scored A1 records `git rev-parse HEAD` and dirty file
count in T0. A passing Result still requires a real commit (user must ask
to commit). A0 may run dirty.

### A0 — launch-free (required)

Command:

```bash
python3 -m pytest -q \
  src/luggage_planning/test/test_occupancy_place_paths.py \
  src/luggage_planning/test/test_place_path_planner.py \
  src/luggage_planning/test/test_waypoint_generator.py \
  src/luggage_packing/test/test_placement_solver.py
```

Expected: all new tests pass; existing waypoint and solver tests stay green.

| ID | Fixture | Expected observation |
|---|---|---|
| A0-1 | Occupied patch on the direct portal→slot line; raised path clear | `direct` infeasible; `raised` feasible; selector returns `raised` |
| A0-2 | All candidates collide or undersized aperture | `select` is `None`, reason `PLACE_PATH_INFEASIBLE`, not `BIN_FULL` |
| A0-3 | Two feasible paths, same weights: tighter clearance vs longer clear path | Winner equals the weighted sum; dump includes `C_dim`, `C_safe`, `C_eff` |
| A0-4 | Hash or revision mismatch | fail closed before any sweep |
| A0-5 | First candidate below cartesian fraction 0.95 | generator emits at least one more method; N ≥ 2 in the dump |
| A0-6 | Two slots: A best solver score but occupancy-blocked at every variant, B feasible | selector picks a slot B path; dump shows both slots tried |
| A0-7 | Worse slot has a cheaper path; `w_placement=1.0` vs `0` | winner flips when `w_placement` is zero (term is live) |
| A0-8 | Solver `max_candidates` ranked list | `candidates[0]` matches `selected` / `slot` |

Do not import ROS. Do not read Gazebo.

### A1 — exclusive Gazebo (required)

Environment: one stack; `ROS_DOMAIN_ID=7`; `gui:=false`; `use_rviz:=false`;
PID file `/tmp/elfin_humble_sim.pid`; `scripts/stop_sim.sh` after the
driver; clean-room gate (one `/clock` publisher). Queue if another sim is
up. Do not lower OCC-1 coverage 0.40 on that thread.

Workload: n=2, sequence `carryon,standard`, `keep_placed=true`, no
cargo-map `AddPlacedBox`. Occupancy from `IntegrateCargoView` after the
first settled place. Second `traverse` must go through the selector.

Command (implement the driver/script in this subtask; name may match):

```bash
scripts/motion_occ_place_path_run.sh \
  --out docs/status/evidence/motion_occ/<run>/ \
  --n 2
```

Pass when all hold:

- Trial 1 place reaches release (second box in the container), **or** if
  occupancy plus hull truly admit no carry, `PLACE_PATH_INFEASIBLE` with
  at least 2 slots and at least 2 path variants per slot dumped as
  occupancy-checked rows. A single occupancy-blind cartesian 0.85 plus
  OMPL 99999 is a fail.
- PlanningScene occupancy-object count greater than 0 for the carry
  segment.
- Selected path occupancy-sweep is collision-free at the recorded
  hash/revision.
- Reason is never `BIN_FULL` for an occupancy-blocked carry.
- T0 manifest present; T1 trace present; on failure T2 frozen before
  teardown.
- Teardown residual 0; exactly one `/clock` during the scored window.

Aggregation: one clean scored run. Do not count a contaminated dual-clock
run.

### Addendum 2026-10-12: transit hull scope narrowed to the container shadow

The "occupancy plus hull" acceptance line above is restated for the
`transit` segment only: the executor sweep now runs `sweep_polyline`
with `hull_mode="shadow"` for `transit` (closed faces enforced where the
payload footprint touches the container footprint rectangle; the
unconditional ceiling no longer covers container-exterior air, which the
MoveIt collision world owns — container mesh, pedestal, attached/placed
boxes, `cargo_occ_*`). Every other segment, and the in-container carry
contract this plan froze, keep `hull_mode="hull"` unchanged. Rationale
and control (`transit_hull_scope`, default `shadow`, `hull` restores the
old scope): `docs/architecture/placement.md` "Hull-gate scope per
segment", evidence
`docs/status/evidence/base_container_tf/2026-10-12_yaw180_atlas_pack/`
(`failure_replay.md` 后续三). Over-container flight remains
`outside_hull`; this is a scope narrowing, not a gate removal.

## Dump matrix

Evidence root: `docs/status/evidence/motion_occ/<run>/`.
Max per run 400 MiB; retain failing runs and the latest pass; compress
clouds.

| Boundary | T1 trace | Failure trigger | T2/T3 payload | Pre/post window | Format and size budget | Replay/inspection command |
|---|---|---|---|---|---|---|
| Occupancy snapshot | stamp, `geometry_hash`, `map_revision`, occupied/unknown counts, inflate_m | hash/revision mismatch, empty map when a prior place exists | `surface_2d` identity + occupied column list (not GT) | request ± 1 s | JSON ≤ 5 MiB | `python3 -c` print hash/revision/counts |
| Candidate generation | N, method names, waypoint counts, IK/fraction flags | N < 2 when first is infeasible | full waypoint polylines | that plan call | JSON ≤ 2 MiB | inspect `candidates.json` |
| Occupancy sweep | per-path collide flag, min_clearance, first-hit cell | collision on selected path | swept AABB samples, occupancy patch around hit | failing segment ± 2 s | JSON/NPZ ≤ 20 MiB | replay `sweep_path` unit helper |
| Placement candidate set | K, per-slot score, reason | K < 2 when the solver enumerated more | full `candidates.json` | that plan call | JSON ≤ 2 MiB | inspect `candidates.json` |
| Selector | slot index, method, feasible, C_place/C_dim/C_safe/C_eff, total, winner | empty feasible set, or winner collides | all `(slot, path)` cost rows plus occupancy patch around first hit | that plan call | JSON/NPZ ≤ 20 MiB | `test_place_path_planner.py` A0-6 |
| MoveIt cartesian/OMPL | fraction, error_code, planner_id, scene occupancy-object count | fraction < 0.95, 99999, IK -2 | request/response, joint traj, occupancy objects added | segment ± pipeline latency | JSON ≤ 10 MiB | compare traj polyline vs sweep |
| Execute | joint actual vs planned, attach state | MOTION_PLAN_INVALIDATED, timeout | controller trace | 2 s pre through settle | JSONL ≤ 15 MiB | overlay planned/actual |
| Lifecycle | commit, dirty count, ROS_DOMAIN_ID, `/clock` publisher count, stop_sim | dual clock, leftover stack | pgrep snapshot, launch log | launch through teardown | JSON ≤ 1 MiB | T0 `t0_manifest.json` |

T0 every run. T1 every scored case. T2 on first failure of the above
triggers; freeze before `stop_sim.sh`. T3 only if T2 localizes
`occupancy_place_paths` or `motion_executor` internals (RANSAC not
applicable). Capture-health: missing `candidates.json`, selector rows, or occupancy
hash/revision → `capture_complete=false`, do not score.

## Implementation notes

- Keep `GetCartesianPath avoid_collisions=True` for URDF/self-collision.
  Occupancy is an additional gate, not a replacement.
- Do not copy `request.placed` planned AABBs into the sweep to hide
  commit–reality disagreement (`RS-3`).
- Eval truth (gz model pose, catalog WDH) stays in a separate reference
  record.
- Existing suction pick candidate selection is not this selector; do not
  overload it.
- Occupancy boxes are merged column runs, capped by `max_occ_objects`.
- Payload hangs a full box height below the suction frame (tool-down).
  Sweep uses that hanging AABB plus `arm_radius_m`.

## Pointers

- `docs/architecture/placement.md`
- `docs/architecture/real_scenario.md` `RS-27`
- `src/luggage_planning/luggage_planning/motion/motion_executor.py`
- `src/luggage_planning/luggage_planning/place/waypoint_generator.py`
- `docs/status/evidence/cargo_map_integrate/2026-09-20_1405/`
- `docs/agents/discuss/2026-09-20_1446_rs27-occupancy-aware-place-motion.md`
