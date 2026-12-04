# 2026-11-12 -- Current design review for a three-box observed loading baseline

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only product-code audit at HEAD `4909614c70b79e90fea8c725ee5e760b59be2ea2`
plus the current shared dirty workspace. No ROS nodes, simulator, controller,
or hardware were started. No product behavior was changed. User confirmed an
explicit acceptance workload: first two boxes on the floor, third box stacking;
positions remain observation- and trajectory-derived. Production keeps its
floor-first default. This note proposes next work; it does not claim a new
implementation dispatch or a successful physical/full-model cycle.

## Current route and demonstrated boundary

The grouped `joint_operation.profile.yaml` selects the new route. Bare
`sim_world.launch.py` still defaults to `legacy_segments`. The grouped route
composes stationary depth and XYZ LiDAR adapters, one native O owner, shared
placement logic, full-model native planning, plan preparation and the bound
execution Action under the motion owner. Initial empty declaration is once per
session, recorded separately from actual sensor observations. Static ULD and
pedestal meshes remain required; an empty declaration does not remove them.

Placement uses directed quarter turns and same-snapshot volumetric admission;
the default ordering prefers floor/lower support. The whole-operation route
couples pre-grasp contact/J6, fixed actual attachment, placement and trajectory.
Opening exterior/plane/interior constraints occur inside the carrying leg.
Atlas hints require reviewed model/scene identity and current native checks.
Map-content changes trigger recertification rather than acceptance by counter.

Existing evidence demonstrates initial-empty/LiDAR source integration in a
40 cm synthetic native fixture, and isolated whole-plan/native checks. It does
not demonstrate actual wrist LiDAR/RGB-D coverage plus a completed full S20
Gazebo carry/release/exit/adoption cycle. Prior link6/ULD refusal was an
observation endpoint against the static STL, not evidence of a product-box
trajectory or a voxel-padding collision. The initial-ULD observation is no
longer mandatory, so that historical refusal is not a measured blocker of the
new entry. Pickup observation remains and has not been requalified live here.

## Source-established gaps and remaining hypotheses

| Item | Current source/evidence | Consequence / next check |
|---|---|---|
| Reproducible installed route | Seven selected source/install pairs match. ExecuteJointOperationV2.action, runtime.py and runtime_ports.py are currently untracked; other concurrent dirty changes exist. | Freeze the complete effective artifact before a live baseline; these seven matches do not certify the entire install. |
| Multi-box driver | OperationSimDriver.run initializes once, spawns once, prepares once and executes once. | Add persistent-session cycles; each next cycle must consume the previous measured O result without reinitialization. |
| Explicit stacking workload | Current preparation/placement wire has no support-layer task field; normal order is floor-first. | Add one shared semantic task constraint with default unchanged; propagate through prepare and actual-geometry revalidation. Do not hand-author a stack XYZ or use simulator geometry. |
| Sensor-to-full-ULD map | Simulation bridge declares PointCloud2 on /livox/lidar; real coverage/self-return behavior not measured by the small native fixture. | First preserve full-resolution source snapshots, acquisition TF and source labels at actual stationary poses; inspect geometry alignment, floor/ULD returns and robot/payload returns. No self-filter correctness claim. |
| Collision margin | operation_launch and prepare/runtime default collision_margin_m=.05. Snapshot volume shapes add 2*margin to each dimension. | 1 cm voxels do not remove 5 cm per-side expansion. Re-review uncertainty, voxel representation, layout spacing, tool/payload envelope and release separately; do not zero all margins or assert padding caused an unobserved failure. |
| Local release/retreat policy | waypoint_generator still has release gap .05 m, local place clearance .15 m, extra exit lift .10 m. | Aperture entry does not resolve support settling uncertainty or qualify an exit back outside. Preserve values until geometry/physics evidence supports an agreed change. |
| Post-release observation | Runtime settles at the end of retreat and waits for observed_target; no alternative-view selection is present in that path. | If coverage is insufficient, waiting cannot create visibility. Need map-driven next-best observation with collision-checked motion, bounded search and retained failure artifacts. |
| Adoption criterion | observed_target compares every raster center inside the predicted top footprint to occupied height within one voxel. It uses aggregate surface state and a recent global integration stamp. | This is not measured box pose estimation, a same-box uniqueness proof, or per-column freshness evidence. Thresholds need a justified observation model; do not simply lower coverage to make it pass. |
| Released collision object | finalize_world retains a uniquely named released box from the predicted scene; it explicitly does not write O. | Do not count this bookkeeping as measured occupancy. Source code in these runtime ports does not implement the approved unique-association replacement of duplicate O geometry. Compare measured release geometry, retained object and O before carrying the next box. |
| Initial declaration after release | Contract requires measured affected-space authority; current top-surface check alone cannot establish the whole affected volume or moved-neighbor absence. | Audit the transition/invalidation boundary before accepting repeated cycles; no recurring initial-empty declaration. |
| Atlas use | Reviewed Gazebo atlas receipt exists; runtime exact identity and native refinement are required. | Record proposals/seeds consumed and fallback reasons in the actual full-model run; no new full-model trajectory witness from this audit. |

Candidate retention, source-map age, full-map RPC cost and bounded IK/connector
budgets may become performance bottlenecks, but this audit has not measured a
new live failure or speed improvement. Do not reorder/tune them on inference.

## Proposed execution order and review checkpoints

1. Freeze inputs and current branch selection. Reconcile tracked/untracked
   runtime ownership, source/install/model/scene/atlas identities and the new
   three-box workload in a superseding acceptance plan. Resolve any disputed
   physical margin/release policy with the user before changing it.
2. Rehearse the existing Fortress full model and actual sensor bridge. Use
   depth first as the already established simulation input; keep independent
   Livox diagnostics and use it when its actual coverage/TF passes. Both feed
   the same O owner and native resolution. Capture ULD OCC/surface views with
   declared-free distinguished from sensor-free/occupied/unknown, not another
   synthetic single-point fixture.
3. Complete one floor-box cycle first, using the actual retained plan and
   physical attach/release adapters. Preserve the first failed boundary before
   repair. Review collision pairs/phase/contact coordinates and whether a
   controller was ever submitted; distinguish modeled from physical contact.
4. Close release-to-observation-to-next-plan authority: measure release result,
   identify the same box conditionally, retain ambiguous O, select additional
   views only when needed, and establish measured support usable by placement.
   Whole top coverage and same-box identity must not be assumed equivalent.
5. Add persistent three-cycle orchestration and the explicit support-layer
   task constraint through shared placement and complete-operation admission.
   Box 2 uses measured O after box 1; box 3 uses measured O/support after box 2.
   Task selection never overrides unknown-space, support, penetration, or
   trajectory gates. An infeasible stack returns incomplete/refused.
6. Run the agreed three-box full-model witness and report stages/timings, actual
   floor/stack observations, all plan/certificate/attachment/map bindings,
   outside-exit completion and final measured OCC. Simulator truth is permitted
   only for physics and separate evaluation. A successful three-box witness is
   one functional witness, not a reliability estimate or production latency SLA.

Review checkpoints: after actual map visualization, after first successful
floor-box cycle, after measured support/adoption qualification, and after the
three-box witness. Each checkpoint reports direct observations, source-derived
mechanisms and unresolved hypotheses separately. Any change to margins,
release method, identity/coverage evidence or allowed priors returns to user
discussion. Next runnable dispatch must state exact commands, budgets,
input dimensions/seeds, per-box support criteria and evidence thresholds;
this design review does not silently invent those missing acceptance inputs.

## Verification

Read-only source inspection and SHA256 equality of seven selected installed
files; raw paths/digests in current_inputs.json. No test suite or live cycle was
run, and no current collision or coverage failure was reproduced.

## Pointers

- `docs/status/evidence/three_box_design_review/20261112/current_inputs.json`
- `docs/agents/discuss/2026-11-12_1735_gazebo-operation-integration.md`
- `docs/status/evidence/o_initial_livox/20261112/summary.json`
- `src/luggage_gazebo/config/joint_operation.profile.yaml`
- `src/luggage_gazebo/luggage_gazebo/operation_launch.py`
- `src/luggage_gazebo/scripts/joint_operation_sim_driver.py`
- `src/luggage_planning/luggage_planning/joint_operation/runtime.py`
- `src/luggage_planning/luggage_planning/joint_operation/runtime_ports.py`
- `src/luggage_planning/luggage_planning/placement_prior/snapshot.py`
- `docs/architecture/placement.md`
- `docs/architecture/production_orchestration.md`
