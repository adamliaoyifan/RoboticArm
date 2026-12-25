# Offline ULD upper-layer placement

Use this directory to generate a fixture, plan upper-layer placement, or audit
recorded poses and release attempts. The planner models insertion under the ULD
ceiling, transfer onto lower cargo, panel withdrawal, and a straight push.
It can start with a measured grasp. These tools neither launch a simulator nor
send robot commands. Physical execution remains `not_evaluated`.

The [reference fixture](fixtures/README.md) preserves the experiment's
original geometry. To use the current deployment, pass
`--scene-config src/luggage_description/config/scene_tf_deploy_update.yaml`.

## Run the offline tools

Run these commands from the workspace root with ROS Humble, NumPy, SciPy,
Shapely, trimesh, python-fcl, and OMPL available. Use fresh directories under
`docs/status/evidence` in the primary workspace for each output.

```bash
source scripts/setup/env.sh
ULD=research/uld_upper_layer
/usr/bin/python3 "$ULD/scene.py" --output "$SCENE_DIR"
/usr/bin/python3 "$ULD/check_scene.py" \
    --fixture "$SCENE_DIR/fixture.json" --poses "$POSES_JSONL"
```

`scene.py` writes `fixture.json`, `standalone.sdf`, and `overlay.sdf`. The SDF
retains historical plugin metadata for comparisons. Generation leaves those
plugins unloaded. Supply a matching recording to `check_scene.py`. Each JSON
message has `header.stamp` and a `pose` array with model names, positions, and
quaternions. The command prints a JSON report and exits with status 1 for an
incomplete capture or excessive drift.

To evaluate an existing observation or plan a request, use the matching scene
and input files. Use separate evidence directories for the two commands.

```bash
/usr/bin/python3 "$ULD/motion_feasibility.py" \
    --scene-dir "$SCENE_DIR" --observation "$OBSERVATION_JSON" \
    --evidence "$FEASIBILITY_DIR"
/usr/bin/python3 "$ULD/request_planner.py" \
    --request "$REQUEST_JSON" --scene-config "$SCENE_YAML" \
    --config "$UPPER_YAML" --execution-policy "$EXECUTION_YAML" \
    --evidence "$PLANNING_DIR"
```

For release audits, `release_calibration.verify_enrollment` checks a saved
enrollment against the scene, source fixture, and recorded plugin file hashes.
`release_calibration.assess_attempt` checks the attempt manifest, evidence hashes,
and replay verdict. A missing witness leaves the outcome `not_evaluated`.
`run.py` and `action.py` cover the original geometry-only workspace study.

## Run the regression tests

The controller feedback and clock delivery tests publish synthetic messages.
First check that your isolated ROS domain has no peers. The remaining tests
use local fixtures, recorded evidence, or test doubles.

```bash
ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="$ISOLATED_DOMAIN" /usr/bin/python3 -m pytest \
    -p no:launch_testing -p no:launch_ros -rs research/uld_upper_layer/tests
```

The fixture tests always parse XML and verify the SDF joint references. When
the SDFormat checker is installed, they also validate the exported model with
`ign sdf -k`. Archive-specific cases skip if the original request or prior
index is absent. The current-fixture goal test runs independently.

## Request and result

`placement_request.PlacementRequest` is an immutable value object. All poses are
row-major 4x4 transforms in `container_link`, with **absolute container Z**. The
box reference is its geometric centre, distinct from the suction TCP. Sizes are in metres.
Joints are in radians. Base/world/container transforms come from the active scene.
The current action inserts container +X, corresponding to base -Y in this cell.
The box's long edge must align with insertion.

| Input | Meaning and consumer |
|---|---|
| `box` | Dimensions, current geometric-centre pose, COM assumption, optional measured mass. Geometry and payload effort screen consume it. |
| `snapshot` | Occupied geometry, horizontal support rectangles/absolute heights, floor/ceiling and identity. All obstacles remain in the collision scene. A support point alone cannot describe support area. |
| `start_q` | Six measured joints at the planning boundary. |
| `final_box_poses` | One or more permitted final box-centre transforms. The planner does not silently shift an exact goal. The caller supplies allowed small adjustments. |
| `support_source_ids` | Allowed support rectangles in this snapshot. This selects support without removing other collision objects. |
| `start_attached`, `confirmed_box_T_tool` | Measured grasp that stays fixed throughout carry. |

`request_planner.UpperPlacementPlanner.plan(request, evidence_directory, seed)`
returns `valid`, a reason, complete-plan count, `plans`, `selection` and input
revision. `valid` means at least the configured minimum of complete **nominal**
plans passed certificates and scoring. Each plan contains the final box pose,
handoff, suction/push transforms, stage paths, timed controller trajectories,
clearance witnesses and bound input/model/configuration identities. The planner
records the inputs needed to audit each stage.

Each request owns private collision scenes and bounded planning workers. The planner
freezes a copy of the inputs for each request.
Persisted results remain auditable, but a changed snapshot, attachment, start,
configuration, model or certified source invalidates their use for execution.

## Nominal planning

1. Generate alternative handoffs, grasps (unless already fixed) and CAD-derived
   panel push contacts for every permitted target. Check whole-panel fit in the
   unsupported area, geometric support coverage and COM margin.
2. Choose connected IK branches and collision-free transitions. For an attached
   box, plan nine stages. Invert and approach, insert upward, lower onto the
   support, clear the release, withdraw, reposition, establish contact, push,
   and retreat. Certify the paths between IK endpoints.
3. Certify interpolated paths and timed trajectories against source geometry,
   limits and configured clearance. Repair free-box repositioning against the
   box uncertainty envelope. Optional gravity screening uses payload mass to check
   actuator limits.
4. Reject incomplete/unsafe plans before scoring. Rank robot clearance first,
   then support within the configured collision tie band. Keep distinct complete
   schemes. The default target is 3 with a minimum of 1.

The model assumes that the box orientation stays fixed throughout the push.
The offline monitors check recorded contact, motion, and stability against the
execution policy. A nominal plan cannot establish force safety or reliability.

`upper_config.yaml`, `selection_policy.yaml`, and `execution_policy.yaml` define
the settings. The planner reloads YAML on each call. `support_com_margin_m`
defaults to 0.020 m. `support_area_ratio_min` measures geometric near-contact
coverage and defaults to 0.60. The panel push frame comes from CAD.

The separately enabled E-EDGE1 mode permits bounded source-planned leading-bottom
edge / support-entry-top edge traversal only during detached push. It requires
independent strict native top/bottom support, 100um material-edge proximity,
50um penetration, both normal cones within 1deg, a 10mm source-event progress
band and a 1s nonresetting episode limit. All settings are external execution
policy fields. The default stays strict. No side-wall or arm collision exemption
is introduced.

## Read-only placement prior

`upper_prior.UpperPlacementPrior.query(request, goals, budget) -> PriorHints` is
a deterministic hint source consumed by `UpperPlacementPlanner` when
`prior_enabled` is true in the runtime configuration (default false). The prior
reads the occupancy snapshot and returns seeds and ordering suggestions.
The planner rechecks each hint against the current inputs.

Inputs are the ordinary request objects plus the allowed final box-centre SE3
goals. The prior recomputes, from the live source model in every process, the
link6-fixed assembly projection and the necessary ceiling-fit window per goal.
A candidate is pre-dropped only when its whole assembly and box lie inside the
ceiling footprint with a confirmed attachment and the recomputed required gap
exceeds the available gap. Entrance or tilted candidates whose tool lies partly
outside the footprint are never killed by that global threshold. They keep the
exact mesh checks of the normal chain. Detached requests only receive
informational windows under archived representative attachments.

Archived artefacts are consulted read-only when `prior_index_path` names the
primary-workspace posture-prior catalogue. Route templates (stage waypoints,
handoff/push families) whose snapshot/attachment identity mismatches are marked
stale, keep `seed_only` authority and never become executable certificates.
Their archived handoff support and motion-only duration are re-evaluated against
the current runtime configuration (COM margin, execution budget). IK branch
seeds come from the four-direction atlas by position/rotation neighborhood
after the archived joint-XML signature matches the live URDF. Seeds are initial
values only and are refined onto exact targets by consumers.

Each process keeps a private read-only cache of the assembly projection, archive
index, and atlas trees. `PriorHints` is immutable and valid for
one request only. Any snapshot, model, start, attachment or configuration
change requires a new query. Missing, unreadable or signature-incompatible
indexes, empty neighborhoods and exhausted per-goal budget slices (fair shares,
5 s total by default) degrade to plain search without crashing. Effective
switch, radius, branch, budget and index values are recorded in
`prior_query.json` per request. The prior never resamples a confirmed grasp and
never widens the caller's goal set. Ordering and necessary rejection are its
only planning effects.

## Historical result

The `profiles/nominal_physics_planning.yaml` and
`profiles/nominal_physics_execution.yaml` files preserve the single-case settings.
They request one complete plan, enable source-mass screening and E-EDGE1, and
reserve 750 MB for recorded traces. The defaults request up to three schemes
and keep strict support checks.

At revision `14e6f73a`, case 10 completed all nine controller stages and the
final stable dwell. The independent final error was about 1.22 mm. Maximum
lower-body translation was 1.39 mm against a 3 mm limit. This historical
ideal-input case gives no estimate of the success rate. Calibration, contact
error bounds, and hardware qualification remain open.
