# Planning routes and module ownership

The Python algorithms live under `luggage_planning/`, grouped by responsibility.
Prior and atlas are inputs to planning. Prepare/ExecuteJointOperationV2 is the
only packing execution chain. Independent pickup/debug and read-only planning
have explicitly separate launch entries; segmented packing is retired from the
hardware driver.

Atlas qualification is owned by `joint_operation/atlas_qualification.py` and the
real `load_operation_atlas` consumer. v1 retains exact raw-model matching; an
explicitly migrated v2 also compares the resource-content identity from
`luggage_description.atlas_model_identity`. Only the declared Gazebo controller
YAML path may relocate; mesh/YAML content changes still reject reuse. Source
NPZ/YAML and sampler metadata keep their original qualification. Raw
`EndpointModel.model_sha256` still binds issued plans and execution certification.

The operation launch knob `operation_atlas_mode` is `optional` by default;
`required` checks qualification before launching and actual prepare wiring at
driver readiness, while `disabled` does not load an atlas. Prepare exposes
read-only `atlas_activation_status` after wiring both router and hints. A launch
preflight match alone is not activation. No mode grants motion authority or
changes the native current-scene checks.

`joint_operation/pickup_recovery.py` owns the bounded node-layer pre-pick
workflow. It consumes explicit observation-deficit probes, uses the actual
empty-view Action and runtime continuation, and returns a plan for the existing
complete-operation consumer. The observed simulation adapter owns its sensor
joins/map leases in `luggage_gazebo/operation_pickup.py`; it supplies no geometry
from physics spawn responses. No recovery configuration means no extra views.

`motion/static_scene_sync.py` owns the bounded static workspace transaction;
`scene_manager_node.py` owns its single-flight lock and sticky write-failure
state. It probes a responsive scene read, merges the current ACM and applies
configured container/boxes in one diff, then verifies actual geometry/ACM.
The30s total sync deadline fits inside45s motion readiness. Expired writes are
not automatically repeated; only a pre-write read-only probe can retry.
`motion/planning_scene_client.py` shares each RPC allowance between discovery
and response and logs `SCENE_RPC` timing. `STATIC_SYNC` logs identify the probe,
combined apply and verification stage. Service discovery alone is not readiness.

```text
luggage_planning/
├── joint_operation/    complete pick/carry/place preparation and bound execution
├── standalone/         read-only O snapshot + native-core adapters
├── isolated_pick/      phased independent pickup adapter, no packing strategy
├── placement_prior/    read-only candidate screening and snapshot evidence
├── routing/            segmented route production and connection strategies
├── atlas/              sampling, qualified proposals, graph and seed helpers
└── *.py                shared attachment, geometry, observation and motion ports
```

| Responsibility | ROS / launch entry | Python entry | Main modules |
|---|---|---|---|
| Whole operation | `joint_operation_prepare.launch.py`, `/joint_operation/prepare` | [joint_operation/prepare_node.py](luggage_planning/joint_operation/prepare_node.py) | `preparation`, `candidates`, `planner`, `aperture`, `certification`, `revalidation` |
| Bound execution | `motion_planner_node.py`, prepared-operation consumer | [joint_operation/runtime.py](luggage_planning/joint_operation/runtime.py) | `runtime_ports`, `execution`, `attachment`, `actual_contact` |
| Placement prior | `place_prior_node.py`, `/placement_prior/prepare` | [placement_prior/worker.py](luggage_planning/placement_prior/worker.py) | `core`, `snapshot`, `pick`, `local_paths`, `ranking`, `adoption` |
| Independent planning | `planning_diagnostics.launch.py`, retained V2 planning services | [standalone/context.py](luggage_planning/standalone/context.py) | `select`, `probe`, `place_path`, shared native ports |
| Independent pickup | `hardware_pick.launch.py`, `hardware_pick_driver.py` | [isolated_pick/service.py](luggage_planning/isolated_pick/service.py) | phased Build; typed joint execution, DI0/retry/hold/release |
| Frozen compatibility | explicit legacy registration only | [routing/factory.py](luggage_planning/routing/factory.py) | frozen G/fixtures; excluded from O production |
| Atlas | builder tools and planning consumers; no independent execution service | [atlas/proposals.py](luggage_planning/atlas/proposals.py), [atlas/runtime.py](luggage_planning/atlas/runtime.py) | `model`, `wavefront`, `graph`, `seed_chain`, `frame_contracts` |

`hardware_pick_driver.py --dry-run` is detection-only, including when
`--observe-pose` names a stored pose. Position the arm beforehand: this mode
does not move to observe, require movement/vacuum services, or command vacuum.
It reports ranked measured candidates and their coverage, residual and boundary
clearance; an unavailable detection exits with code 3. Ordinary pick mode
retains its observe motion. Dry-run output is not an execution certificate.

The standalone `scripts/todo3_pick_driver.py` and
`scripts/select_place_path_probe.py` implementations were retired on 2026-11-18.
Their original paths now refuse with exit 2 before loading ROS, including the
probe's old `--v2` mode. Use the independent pickup/planning entries above.
Original bytes and reasons:
[retirement archive](../../docs/archive/code/v1_wire_tools_20261118/README.md).
The installed Gazebo compatibility drivers remain required by existing
evaluators and replay tests; this retirement does not remove their wires.

## Whole-operation route

Native snapshot IK retains at most one decoded full message and one constructed
private `PlanningScene` per fixed loaded model. The full CDR bytes must match,
including snapshot state, world, attachments, transforms, padding/scaling and
ACM. A miss destroys the previous scene before constructing its replacement;
invalid replacements are never retained. The existing 64 MiB input limit bounds
wire storage; the single native scene bound includes collision backend ownership,
and benchmark RSS includes its actual native allocations (no exact byte bound is
inferred from CDR length). The complete query holds the instance mutex, including
KDL and collision callbacks, because const backend APIs do not promise separate
scratch state. Every request copies an independent `RobotState` and query ACM,
checks limits and collisions, and validates final FK. No target, IK outcome or
reachability verdict is cached. Cache timings and occupancy are diagnostic only.

```text
joint_operation_prepare_node.py
  → joint_operation.prepare_node
  → preparation / measured contact search
  → bound geometry → placement admission → private phase scenes
  → planner → aperture / ik / connection
  → certification / issuance
  → retained complete plan
motion_planner_node.py → joint_operation.runtime → execution / runtime_ports
```

PrepareJointOperationV2 accepts optional `placement_task_mode` (`floor`/`stack`),
exclusive with explicit slots. The owner enumerates through the same shared
observed placement kernel after retaining the measured contact acquisition. This
binds candidate-grid parity, box dimensions, support height and native planning
to one geometry; clients do not regenerate dimensions after selecting slots.
Regenerate ROS interfaces when updating this field.

The same prepare node exposes the read-only
`/joint_operation/prepare_pickup_view` O recovery prerequisite (`view_owner`,
`view_context`, `view_motion`). It accepts only an owner-retained unresolved
contact from `SEARCH_INCOMPLETE`, uses the exact acquisition and latest O/full
scene, and re-admits the original placement before native view planning. Camera
sampling, optical range, IK and time budgets are explicit request inputs. It
returns an independently retained `PickupViewPlanV2`, not a six-leg operation or
execution permission. Controller dispatch, settling, new acquisition and unique
same-box association remain separate orchestration work. Ordinary successful
preparation does not query raw camera evidence or execute an observation.

An unavailable later acquisition with complete box/instance/generation/frame/model
identity does not revoke independently valid earlier acquisitions. Preparation
selects the exact requested record within its original lifetime, then performs
the same frozen-quality and freshness admission. The current-frame quality
service becomes unavailable. Explicit reset, changed identity/model, malformed
scope and conflicting exact acquisitions still revoke affected evidence. The
latest rejected domain and before/after history are captured at request boundaries.

Preparation groups directed headings at the same XYZ and orders observed targets
by floor, depth region, then compactness. One common region width comes from the
current measured box's larger horizontal dimension. After binding a measured
contact, `placement_frontier` adds targets along the actual conservative envelope's
feasible hull boundary, with nearby admitted original interior targets retained
for native search. A geometric boundary point is not proof of a collision-free
trajectory. Centre targets participate in the same ordering.

`candidate_geometry` binds contact, attachment and waypoints before expensive
private scene construction. The existing placement admission predicate first
checks this geometry against the observed hull/support/volume. Rejected branches
build no phase scenes; admitted branches still require native complete-model
planning and final certification. `admission_replay` preserves the exact map,
geometry and predicate inputs; `search_accounting` separates positions, directed
poses and branches, including work not attempted.
Within one pinned request, bound grasps share the native support model and
parsed map revision. Support queries still include each footprint, support
height and threshold. A support model from another surface is rejected; a map
change requires the existing fresh admission/recertification path.

Compact placement (2026-11-26) keeps the first retained opportunity in each
region, then interleaves EMS-edge proposals, retained interior coverage and the
existing bound frontier. `compact_layout` extracts inclusion-maximal known-free
rectangles per support layer and measured occupied side boundaries. These are
snapshot-local 2D hints, not full-height clearance or reachability certificates;
every proposal uses the actual directed attachment and unchanged admission.
Unequal-height neighbors count above the support bottom. Gap metrics name their
source (`observed_occupied_grid_face` or `hull_bound_hint`); they do not claim
subvoxel physical box-face measurements. Unknown never supplies a neighbor.
Qualified atlas lookup can order a bounded admitted target pair before scene
materialization. Missing seeds keep the target eligible for online planning.
Full refinement, entry/release/retreat checking and certification remain required.
Certified selection first keeps the preferred floor/support layer, then compares
only the deepest certified region and its adjacent shallower region. The anchor
never follows a shallower winner toward the door. Within that window, the largest
rectangle in opening-connected known-free space, connected area and fragmentation
precede side gap/alignment, wall gap and layout expansion. Actual aperture lateral
bounds seed connectivity; depth, certified motion duration and stable identity
break later ties. All these are geometric preferences, not motion permission.
Improvement retains the first certificate and may continue beyond one regional
round, within the unchanged improvement deadline and request/native/branch caps.
A compactness metric is not a certificate of future capacity.

For an offline finite-domain investigation, `scripts/production/audit_placement_admission.py`
accepts a frozen JSON domain (`schema=measured_admission_domain_v1`,
`snapshot_sha256`, `binding_records`, `points_xy`) and explicit call/time limits.
It reuses the validated replay predicate and preserves full-precision points,
full binding identities and a lossless per-pair verdict matrix. Exit 0 means the
declared finite domain completed; exit 3 means budget-limited incomplete work,
and invalid evidence is an error. Zero accepted samples do not establish
continuous-space infeasibility, motion reachability or container capacity.

At each target preparation tries the primary measured contact for both directed
tool headings before requesting alternate centres. Exact immutable contact
predicates share a request-local `ContactSearchCache`. `search_schedule` gives
floor work 80% of the search interval after the existing certification reserve,
then upper fallback; unused fallback time resumes the same floor cursors.
Without upper work, floor search uses the whole interval. An upper plan adopted
with pending floor work records `floor_search_incomplete`; finite stream or cap
exhaustion never establishes that the physical floor is full.
`max_contact_proposals_per_direction` (1..4, default2) controls that search; the
simulation option is `operation_max_contact_proposals_per_direction`. Alternatives
spread across the measured feasible support; frontier targets separately reuse
the same measured contact without manufacturing new quality evidence.
Each heading shares the existing `max_center_checks` geometric budget, and native
candidate/branch caps and the global deadline remain unchanged. These are work
bounds, not error tolerances or reachability boundaries. All contacts require
the full observed footprint and frozen quality; prepare never moves the robot.

The aperture generator belongs to this route and retains its ordered waypoints
inside the carry leg. ComputePlacement provides geometric slots. Actual attachment
geometry, current occupancy, configured ULD and native complete-model collision
checks decide whether a candidate has a valid complete trajectory.
The opening cross-section bounds the conservative payload, not an orthographic
projection of every fixed camera/head part. Those parts may remain outside the
ULD; full-model IK, edge checks and whole-chain certification still check them.
The outside/plane/inside witnesses and ordered carry connection remain required.

The standalone native connector derives OMPL's segment fraction from its own
joint-check step and the loaded group's extent. Search and returned-path checks
therefore use compatible resolution even when no external OMPL YAML is supplied.
Opening IK retains both endpoint seeds before its bounded atlas proposals;
remaining atlas seeds are ranked by raw joint travel, preserving winding.
Native IK selects the seed-nearest legal full-turn equivalent before checking
and retaining a new solution. This never clamps a joint or rewrites an issued
path. Whole-chain refusal traces retain the certification reason and each
timed leg's knot count and duration.
Align and carry retain the checked joint polyline and stop at its corners.
Only numerical collinear redundancy is removed; all three opening waypoints
remain explicit. Rest-to-rest quintic segments use the configured velocity and
acceleration limits without globally stretching the path for one short corner.
Local Cartesian contact, lift, release and retreat keep their existing timing.
The simulation profile exposes per-edge connection time and global/per-candidate
branch limits. Its diagnostic search uses 5s per edge and 8 total branches,
at most 2 per coupled candidate, within the existing 300s preparation watchdog.
An explicit capacity exploration profile raises preparation/execution budgets to
1200/1200s and position/native/branch quotas to32/64/32, keeping two branches per
candidate and all local solver/safety limits. Normal defaults remain unchanged.
These are search budgets, not reachability decisions or a production latency SLA.
Regional candidate slices end geometric search. A complete route found within
its slice may use the existing `certification_reserve_s` for time parameterization
and independent whole-chain certification, including when layout scoring is
enabled. This reserve is capped by the original request deadline; it does not
admit a late geometric result, relax certification, or add branch credits.
Production preparation also proposes a uniform integer-turn variant of each
native place branch using the loaded revolute-joint bounds and the entire local
path. Each place family gets its preferred winding before raw fallbacks; every
variant retains provenance and must pass full native certification. Issued paths
are never wrapped at execution. Carry search shares remaining time among known
branch attempts within existing caps, keeping one opening search from consuming
another known branch's share. This does not schedule unenumerated future slots.
Native connection replies are recorded by their own completion callback even
when the parent search has stopped waiting. Such late evidence never promotes
the stopped call into a plan or sends another request. Pending transport still
blocks a second request; every returned path retains its exact endpoint/scene
binding and must pass whole-chain certification.
Runtime phase diffs replace the owned world payload directly and send remove or
detach operations only for objects actually present in the captured live scene.
Owned box comparison composes object and primitive poses, so MoveIt's equivalent
pose storage and quaternion sign cannot appear as an external geometry change.
Layout re-admission checks the original bound slot; the existing FK accuracy
check and exact FK-derived release obstacle still govern native suffix collision
certification. Runtime uses that same release geometry for the retreat scene.
Within one action, the user-confirmed static-environment premise permits retained
O evidence while the wrist sensors look away from ULD. The age allowance ends
with the action budget, preserves the original timestamps, and is recorded in
`stationary_map_scope.json`. Epoch/config/validity and changed-content checks
remain active. Preparation still requires its configured fresh observation;
post-release adoption still requires an actual acquisition after release/settle.
Preparation pins immutable lease pages without demanding a newer counter stay
unchanged during transfer. Its final source checks compare fresh complete O
classification/support content using the same comparison as execution; a
log-odds-only revision cannot force refusal, while changed content still enters
the existing full-chain latest-map certification path.
Frozen contact evidence must pass the original age limit when opening a new
action. Only that admitted action retains it through its bounded deadline,
without renewing its timestamp; perception-owner revocation still applies.
Execution boundary archives use the same lossless gzip/raw-hash convention as
prepare, and their unchanged storage cap counts compressed bytes.
Prepare evidence stores lossless gzip CDR files; `boundaries.jsonl` records raw
and stored sizes/hashes. Decompress before deserialization; the budget counts
stored bytes and still refuses when full.
Before general search, that same connector tries a dense straight joint segment
on the full private scene. A blocked interior point discards that proposal and
retains standard OMPL processing under the original remaining deadline/state
cap; it does not prove the endpoints unreachable. Exact winding, full-arm and
attached-payload checks, path constraints and later whole-chain certification
remain mandatory. Phase diagnostics distinguish direct checking from pipeline
wall time; the library's reported planning time is only a subset. This changes
no edge allowance or candidate scheduling and adds no result cache.

## Selecting the route

`luggage_gazebo` selects the route with `planning_pipeline`: `joint_operation`
uses the complete-operation flow; `legacy_segments` uses the segmented flow.
The bare simulation launch loads the grouped
[joint-operation profile](../luggage_gazebo/config/joint_operation.profile.yaml)
by default, so its effective route is `joint_operation`. CLI settings override
the profile, which overrides built-in fallbacks. An empty `profile_config`
retains the built-in `legacy_segments` fallback; selecting that route explicitly
is a compatibility choice. Read the resolved run `launch.json`, not just
`_default_launch_values`, to identify a complete-operation run's settings.
`frame_runtime` is a separate compatibility setting, not the route selector.
The default profile currently integrates RGB-D only (`operation_o_sources=rgbd`)
after measured simulated LiDAR floor returns generated a false support cell.
The full LiDAR model and point outputs remain available; `rgbd_lidar` explicitly
restores both measured inputs after source qualification. No O cells are erased
and all native collision/unknown-space gates remain unchanged.
`occupancy_backend=observer|grid_g` selects exactly one map owner; the default is
O/`observer`. Prepare and execution receive matching `map_backend` parameters.
This implementation choice does not establish G or mixed-sensor qualification.
See [production orchestration](../../docs/architecture/production_orchestration.md)
for authorization and map-owner rules.

## Shared interfaces and installation

Modules used across routes stay outside these folders until their ownership can
be established independently. In particular, placement-prior `contracts` also
contains existing shared geometry types; this move does not redefine that type
ownership. Native C++ backends in `src/` serve multiple routes. ROS wrappers stay
under `scripts/`; launch, config and test paths retain their existing names.

Repository imports use explicit new paths, for example:

```python
from luggage_planning.joint_operation.planner import JointOperationPlanner
from luggage_planning.routing.factory import build_production_route_producer
```

The complete old-to-new Python path map is
[python_module_layout.json](config/python_module_layout.json). Old internal
Python paths are retired; there is no duplicate implementation or import hook.
The former `placement_prior.py` name now denotes the `placement_prior/` package;
its former functions live explicitly in `placement_prior.core`.
ROS service types/names, executable names and launch arguments are preserved.
Build with `scripts/production/build.sh`: it removes only mapped obsolete Python
modules after the replacement install succeeds. The installed checker imports
every moved module, compares its source bytes and rejects old import paths.

### Pre-pick carrying connection repair

`joint_operation/connection_repair.py` owns bounded pre-pick recovery of the
unconstrained inside-opening-to-place connection (also an already-inside start).
The normal full-scene native search runs first. An incomplete `DEADLINE` or
`NO_CONNECTION` may then use `connection_guidance.py` to propose a path without
generated OCC primitives; this separate guide is not a map snapshot. Static ULD,
precise placed boxes, robot and attached payload remain in the guide. Every
proposal is checked by `geometric_check.py` against the original complete scene.
On a native collision, retain its checked prefix and repair the suffix in that
same original scene. Retrying backs off to an earlier checked prefix point.
`connection_guide_repair_enabled` defaults true; `connection_max_repairs` defaults
2 (allowed 1–8). All calls share the existing absolute branch deadline and per-edge
budget. Constrained opening crossings and exact plane knots are unchanged.
These geometric checks grant no execution authority: the existing timed six-leg
whole-operation certificate and execution revalidation are still required.
No repair is initiated after suction, and no target or attachment is changed.

### Successful whole-operation path reuse

Offline current-route case extraction lives in `eval/operation_corpus.py` and
`scripts/joint_operation/operation_corpus.py`; its README defines captured inputs,
hash/identity checks and explicit missing strata. Extraction is not a native
replay or an Atlas/cache benefit experiment, and never supplies motion permission.

`joint_operation/path_cache.py` stores bounded geometric/timed proposals only
after terminal, payload-free successful execution. `successful_path_cache_directory`
(default `~/.ros/luggage_successful_paths`; empty disables) must be the same for
prepare and execution owners. Its exact key binds robot/model, ULD/scene identity,
start joints and spatial pick/release tool poses. Body poses, map revision and dimensions
are deliberately outside the key: a hit is reconstructed with current identity
and attachment and independently passes the full native whole-chain certifier.
No cached certificate, contact permission or map evidence is reused. Failure
returns to local/connection search. Current execution checks and event barriers
still apply. The first implementation requires exact spatial keys; it does not
claim approximate endpoint repair or measured latency improvement.

### Phased isolated pickup

The independent hardware pickup tool defaults to typed V2 and cannot continue
into segmented packing. Packing uses Prepare/ExecuteJointOperationV2 only.
`isolated_pick/` owns its BuildMotionSequenceV2 adapter, not packing strategy:
`pick` returns unloaded incoming joint paths; `attached_exit` uses confirmed
AttachmentGeometry and the current O/full scene; `retry_reverse` certifies
unloaded recovery. A named pose is an isolated debug action. Planning shares
`joint_operation/` native/map/static/timing/certification ports. Cartesian
proposals remain plan inputs; the executor receives joint paths only.

`enable_legacy_interfaces` defaults false on service/action providers. A legacy
fixture must select compatibility explicitly; packing motion ownership and
legacy behavioural endpoints cannot be combined. G remains frozen.

### Runtime goal and pose-admission boundaries

Runtime admits exclusive ownership before opening a new goal. Opening resets
request-local state, never unresolved RPCs, physical ownership or the durable
journal. Certificate checks bind their argument to the retained issued plan;
native suffix revalidation changes map evidence while retaining that plan.
`SelectedPoseAdmission.pose_verdict` is shared by standalone, bound and replay
consumers: malformed pose input is a refusal; predicate/storage failures remain
errors. Quaternion tilt and directed-yaw tolerances retain distinct meanings.


Post-release observation uses the existing maximum three checked empty-tool
motions. Top coverage remains the adoption gate; remaining view opportunities
can target predicted lower side faces without occupied map evidence. Prediction
only ranks where to look; actual sensors update the map. Incomplete side coverage
is recorded as best effort and never clears occupied cells or relaxes the next
placement's complete admission. See `joint_operation/release_side_views.py` and
`post_place_explore.py` for the focused geometry/coordination boundary.
