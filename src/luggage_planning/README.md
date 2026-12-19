# Planning routes and module ownership

The Python algorithms live under `luggage_planning/`, grouped by responsibility.
Prepare/ExecuteJointOperationV2 is the
only packing execution chain. Independent pickup/debug and read-only planning
have explicitly separate launch entries; segmented packing and its Route Graph implementation are retired.

## Choosing a packing route

| Use | Entry and boundary |
|---|---|
| Standard simulation | `sim_world.launch.py` loads `joint_operation.profile.yaml`. The C++ decision selector is off. |
| Measured C++ simulation | The [adaptive profile](../../docs/architecture/live_decision.md) submits a draft to Prepare. Adaptive execution reads the issued selection through `check_prepared_v3`. |
| Hardware packing | `hardware_packing.launch.py` uses whole-operation planning. The `legacy` search mode is its serial baseline. |
| [Retired segmented packing](#retired-segmented-implementation) | The old drivers exit before ROS initialization. A refused plan never activates them. |

All packing searches require `top_fresh`. The `legacy_sides` comparison is
retired. The wrist may still turn after release to observe the top face.

Start `hardware_packing.launch.py` once for packing. It composes the shared
graph with `planning_pipeline=joint_operation`. Neither a separate pick driver
nor a placement service launch is needed. Service startup grants no motion
authority. `hardware_pick.launch.py` remains available for isolated pickup
diagnostics. The old standalone placement switches and replay command fail
before startup. Offline adapter tests retain independent map-source checks.

## Source map

| Layer | Location in this package | Responsibility |
|---|---|---|
| Whole operation | `luggage_planning/joint_operation/` | Candidate scheduling, phase binding, request sharing, certification and operation state |
| Native geometry/path search | `src/connection_search.cpp`, `src/snapshot_joint_path_node.cpp`, `src/grasp_local_check_node.cpp` | OMPL EIT*/RRTConnect, phase-local paths and scene checks |
| Motion adapters | `luggage_planning/motion/` | MoveIt execution, scene transactions, timing and frame boundaries |
| Trajectory postprocessing | `luggage_planning/trajectory_postprocess/`, `src/trajectory_postprocess_worker.cpp` | Shortcut/TOTG, Drake, TrajOpt proposals and validation boundaries |
| ROS entry adapters | `scripts/` | Nodes exposing algorithms; not another algorithm implementation |
| Independent routes | `luggage_planning/isolated_pick/`, `standalone/` | Explicit independent pickup/read-only planning |

Historical colcon prefixes such as `install-mo` and `install-st09` are
**not source modules** and were retired from the primary workspace on
2026-12-04. New generated outputs live under `build/`, `install/` and `log/`.
See [workspace layout](../../docs/architecture/workspace_layout.md) for ownership,
and [connection backends](../../docs/architecture/connection_backends.md) for
algorithm configuration and experimental reuse details.

## Runtime boundaries

Preparation input validation and finalization remain in `joint_operation/preparation.py`.
`preparation_candidates.py` owns each request's resumable contact/frontier cursors,
admission, candidate materialization and selection. Dependencies enter through
constructor fields; caches and the selected candidate belong to that producer.
The split preserves scheduler accounting, deadlines and evidence ordering.

Online packing uses direct IK and reports `ATLAS_DISABLED`. The simulation
launch and Prepare node reject requests to reactivate historical hints.
Offline atlas qualification and independent deployment manifest checks
retain their recorded resource identities. The native certificate still
binds the issued plan to `EndpointModel.model_sha256`.

`joint_operation/pickup_recovery.py` owns the bounded node-layer pre-pick
workflow. It consumes explicit observation-deficit probes, uses the actual
empty-view Action and runtime continuation, and returns a plan for the existing
complete-operation consumer. The observed simulation adapter owns its sensor
joins/map leases in `luggage_gazebo/operation_pickup.py`; it supplies no geometry
from physics spawn responses. No recovery configuration means no extra views.

`motion/static_scene_sync.py` owns the bounded static workspace transaction;

Preparation and pickup-view currentness now use the same lifecycle/world
boundary as execution. Their four `planning_current` callbacks read only O lease
or G summary metadata: exact authority identity, VALID/fresh state and monotonic
revisions. The retained static world and frozen observation/start must still
match. Sensor-driven voxel/support changes alone no longer restart finalization.
`LatestMapFinalizer` retains world-change refresh and complete certification;
pickup-view validation still captures and certifies the latest complete map.
This does not replace the full fresh native check before motion described below.

Execution source gating (`joint_operation/runtime_ports.py:source_current`)
verifies certificate validity, contact-observation currency, attached payload
geometry, static world equality, and map-owner lifecycle (`VALID`, same
`epoch` / `scene_revision` / `geometry_hash` / `config_digest` /
`validity_generation`, via lightweight observer lease metadata without re-reading
voxel pages). Each leg still runs fresh native collision and support
certification (`validate_route_v2` + `admit_settled_box`) in `ports.validate()`
against a freshly captured OCC map; routine same-epoch live-sensor voxel jitter
no longer triggers per-voxel SHA equality refusals (2026-12-11 ruling).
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
├── adapters/           shared ROS boundary and trajectory serialization
├── atlas/              sampling, qualified proposals and seed helpers
└── *.py                shared attachment, geometry, observation and motion ports
```

| Responsibility | ROS / launch entry | Python entry | Main modules |
|---|---|---|---|
| Whole operation | `joint_operation_prepare.launch.py`, `/joint_operation/prepare` | [joint_operation/prepare_node.py](luggage_planning/joint_operation/prepare_node.py) | `preparation`, `candidates`, `planner`, `aperture`, `certification`, `revalidation` |
| Bound execution | `motion_planner_node.py`, prepared-operation consumer | [joint_operation/runtime.py](luggage_planning/joint_operation/runtime.py) | `runtime_ports`, `execution`, `attachment`, `actual_contact` |
| Placement prior | `place_prior_node.py`, `/placement_prior/prepare` | [placement_prior/worker.py](luggage_planning/placement_prior/worker.py) | `core`, `snapshot`, `pick`, `local_paths`, `ranking`, `adoption` |
| Independent planning | `planning_diagnostics.launch.py`, retained V2 planning services | [standalone/context.py](luggage_planning/standalone/context.py) | `select`, `probe`, `place_path`, shared native ports |
| Independent pickup | `hardware_pick.launch.py`, `hardware_pick_driver.py` | [isolated_pick/service.py](luggage_planning/isolated_pick/service.py) | phased Build; typed joint execution, DI0/retry/hold/release |
| Atlas | builder tools and planning consumers; no independent execution service | [atlas/proposals.py](luggage_planning/atlas/proposals.py), [atlas/runtime.py](luggage_planning/atlas/runtime.py) | `model`, `wavefront`, `frame_contracts` |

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

`joint_operation/search_steps.py` exposes local solving, align/carry connection,
timed draft assembly and whole-chain certification as separate callable
boundaries. The legacy planner retains its ordering, deadlines, scoring and
adoption checks. Proposal binding, admission and phase-scene construction keep
their existing focused owners. `search_types.py` defines immutable request-local
records that reference those results; they never own another writable map or
grant execution authority. `orientations.py` names all six dimension permutations
separately from physical rotation; current operation configuration accepts only
the horizontal `wdh`/`dwh` subset. Native witnesses still require complete-plan
certification and live execution admission.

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

## External pickup evidence

For isolated pickup with perception on another host, enable its
[request-indexed capture](../luggage_perception/pickup_evidence.md) and use
`start_perception:=false remote_pickup_evidence:=true` in
`hardware_pick.launch.py` on the planner. This omits the planner's continuous
debug readers for depth images and untracked semantic clouds. Occupancy,
current box, joint state and motion failure diagnostics remain available.
The failure sidecar records which inputs are absent locally. Retrieve the
exact pickup request on the perception host. The launch switch does not
verify capture on that host.

For explicit debug runs, `remote_pickup_debug:=true` restores both readers.
The default, local perception and joint operation keep their existing behavior.

## Selecting the route

`planning_pipeline=joint_operation` is the only packing route. Explicit
`legacy_segments` rejects before composition or evidence-directory creation.
The default joint-operation profile supplies the motion and observation settings;
an empty profile does not enable a retired fallback. Independent pickup and
read-only selection keep their own launch entries and frame-runtime contract.
`search_mode` is `legacy`, `shared`, `joint`, `batched`, or `canonical`.
`legacy` is the whole-operation serial baseline, not segmented routing.
`hardware_packing.launch.py` still defaults that argument to `legacy`.
The simulation profile `joint_operation.profile.yaml` selects `canonical`,
`builtin_1cm`, `top_fresh`, and EIT* on the V2 connection service with graph
reuse off. `batched` and `canonical` stay opt-in until their named gates pass.

For hardware checks without motion, pass `plan_only:=true` to
`hardware_packing.launch.py`. This disables CPS startup and MoveIt trajectory
execution and selects stub vacuum. Supply measured joint states separately.
Omitting the argument inherits the hardware profile, which defaults to
`false`. Deployment asset checks still apply.

The joint packing detector publishes `/luggage/suction_top_domain_v2` and
provides frozen observation services in both the separate and in-process
pickup graphs. Event pickup keeps the original request and local recording
path. Independent pickup leaves this export disabled. If another host owns
pickup, use `start_perception:=false` locally and enable the export there.
Check for one detector and one domain publisher before Prepare. Map ownership
is independent. Set `map_owner:=external` to suppress the local O writer.

Hardware packing inherits the search and position ranking options from the
hardware profile unless the launch command overrides them. The defaults are
`operation_search_mode:=legacy` and `operation_position_ranker:=native`.
For a plan-only model check, pass `plan_only:=true`, a compatible search
such as `operation_search_mode:=batched`, `operation_position_ranker:=learned`
and `operation_policy_weights:=/absolute/WA/model.safetensors`. Hybrid also
requires a release. Both modes accept batched or canonical searches and
require a matching scene geometry and adjacent `model.json`. Review the
model digests in `launch.json` and Prepare's loading receipt. To return to the
native ordering, start a new session with `operation_position_ranker:=native`
and omit weights. This clears inherited weights.

The default profile integrates LiDAR occupancy only
(`operation_o_sources=lidar`). RGB-D remains the pickup sensor. `rgbd` and
`rgbd_lidar` are explicit overrides. No O cells are erased and all native
collision/unknown-space gates remain unchanged.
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

The read-only `/joint_operation/check_local_phase` V1 service shares the native
IK/collision core with `CheckGraspLocalPaths`. Each returned branch has complete
incoming and outgoing validation. `complete` reports requested seed coverage;
`DEADLINE` or `BRANCH_LIMIT` may retain valid branches. Only processed seed indices
are resumable progress. The new path never merges nearby contact joints; raw
paths and winding remain distinct. The old wire and timeout behavior stay intact.
`phase_endpoints.py` checks identity, structure, progress and caller deadline and
retains late raw responses through the existing RPC owner. Witnesses grant no
execution authority. `operation_local_phase_replay` is an offline native-core
replay executable; its controlled clock is absent from the live service contract.

`SearchSession` owns request-local phase witnesses, connection results, exact
attempts, consumers and the retained certificate dependencies. Keys include the
immutable context and every checker input; seed/config/budget allocations use a
separate attempt key. Semantic ROS fields exclude only serialization padding;
raw original RPC captures keep their identities. Identical running checks share
one future, and valid consumers reference the same result. An incomplete attempt
is retained as attempted work, never as geometric infeasibility. Explicit new
seed/budget allocations can continue it. The default 256 MiB repository limit
counts shared payloads once; active consumers and incumbent dependencies prevent
eviction. Resource stops retain the incumbent and never reject geometry. The
same limit covers provenance added by suppressed duplicate attempts. Peak
reporting includes final diagnostic growth. Each capacity check visits mutable ownership boundaries and reuses recursively
immutable subgraph charges. The ownership index itself is charged to the same
limit; eviction releases unreachable index nodes. Immutable snapshot semantic
keys and phase-query templates are request-owned, and queued native work carries
its prepared witness/attempt keys. Current-context checks still precede dispatch.
The serial shared planner uses these ports while preserving candidate ordering,
layout scoring and full certification; production still selects legacy.

Aperture, connection-repair and qualified atlas refinement expose resumable
work iterators. Each yielded NativeWork performs one original backend call;
resuming retains verified intermediates and does not submit hidden calls. The
legacy serial entry drains the same iterator with unchanged inputs and ordering.
The iterator owns no time budget; SearchSchedule controls joint dispatch.

### Request search modes

`search_mode` selects `legacy`, `shared`, `joint`, `batched` or `canonical` at the
preparation node. Launch profiles select the mode with `operation_search_mode`.
All modes keep the same executor and safety checks.

The default placement orientations are `wdh,dwh` (+H up). To include both wrist
rotations with +D up, pass `operation_search_allowed_orientations:=wdh,dwh,whd,hwd`
to `sim_world.launch.py` or `hardware_packing.launch.py`. Pass
`operation_search_allowed_orientations:=whd,hwd` to search only the two side
placements. The prepare node accepts the corresponding string array in
`search_allowed_orientations`. Use the native position ranker with Python
decision search. The optional simulation C++ decision backend requires the
default pair. Width-up `dhw,hdw` remains unsupported.

For `whd` the footprint is W × H, for `hwd` it is H × W, and both stand D high.
Each permits two opposite headings. The measured pickup box and grip stay
fixed relative to one another as the wrist rotates. The tool withdraws sideways
after release. Each trajectory still needs a complete motion certificate.
Offline preparation tests cover both poses on a synthetic model. They do
not establish hardware performance.

`batched` keeps EMS/EP and the existing finite-set layout comparator. It forms
at most eight exact position/orientation/support entries from a visit of at most
64 raw bound/progress rows or five wall seconds, whichever ends first. Empty and
short batches retain the producer cursor. Grasps are alternatives within an exact
position, not extra positions. The position key is exact settled XYZ, stable
orientation ID and support identity; opposite physical headings remain distinct
bindings within that position. Bindings use the same layout comparator, with
stable indices so paused motion cursors and position time budgets survive new
arrivals. Proven bound-target rejection precedes all phase
scene materialization; grasp-dependent checks remain explicitly bound checks.
Batch ranking uses geometric quality and stable identity, with unknown motion
cost zero. For batched and canonical searches, an optional `position_ranker`
receives an immutable `PositionRankingWindow` in native order after grasp
ranking. It must return each position ID once. The source applies layer credits
and the batch limit afterward. A cancelled, late or invalid response prevents
dispatch and Prepare rejects the result, including any earlier incumbent.
Native runs keep the existing search identity and skip the extra snapshot.

To compare D with a baseline, source the installed workspace, add both
planning and perception test directories to `PYTHONPATH`, then run
`/usr/bin/python3 src/luggage_planning/test/position_ranking_fixture.py --out "$E/D" --repeat 100`.
Compare `cases.json` byte for byte across revisions. It records dispatch,
grasp IDs, remaining credits, configuration identity and Prepare results.
`wall_ns.json` contains each iteration across the five window sizes per
configuration.

Set `ELFIN_POSITION_DECISIONS` to an absolute output directory before launching
Gazebo or hardware Prepare for a batched or canonical search. This opt-in
journal records positions, dispatch, work, certificates and search exit. It
leaves sensor recording, entry survey, planning budgets and execution checks
unchanged. Both the journal and the full `ELFIN_PLACEMENT_COLLECTION` campaign
are off by default. Enabling both is a startup error.

With either destination set, each request writes a journal under
the SHA-256 of its request ID. `decision_window` records every waiting position
before policy selection, with stable binding IDs, the measured domain reference
and the admission snapshot digest. The admission store owns the original map.
`position-decision-v2` includes a SHA-256 over pending cursors in insertion order
in the window digest. It covers spent time, restarts and each grasp's progress
and completion. The reader recomputes it and verifies the insertion order.
Archived `position-decision-v1` windows retain their original digest. The report
marks them `cursor_digest_bound: false` because only the outer journal checksum
covers their cursor state.
`decision_dispatch` records policy order, eligible and selected positions and
the remainder. Join actual work and certificate decisions by request and
candidate ID. A selected position can receive no work after an earlier success.

Run `/usr/bin/python3 scripts/production/collection_capture.py --decisions "$REQUEST"`
on the closed request directory. The reader verifies the journal and replays
native ranking. It exits nonzero for missing or corrupt records and quota loss.
Collection errors leave planning in charge. Run
`/usr/bin/python3 src/luggage_planning/test/decision_window_fixture.py --out "$E/on" --repeat 100 --capture`
and repeat with a new output directory and no `--capture` for a control.

The shared `CandidateWorkflow` then handles the original native stages
in rank order:20s per position, followed by up to40s in original order only when
valid local witnesses exist. Resumable native boundaries survive the first sweep;
finished attempts may get one explicit new allocation without resetting credits.
The original global1200s and configured32/64/32 ledger remain authoritative.
No work starts without its complete frozen allowance; transport overrun is logged.
First complete certification returns through current-scene finalization, without
starting the joint mode's improvement interval. This mode is experimental until
its offline and closed-loop gates pass. It changes no execution/ownership API.


Joint search resumes one native work item per regional visit, keeps local
paths across visits, and prioritizes a ready whole-operation certificate.
SearchSchedule owns the original layer, branch and global time allowances.
Each backend receives its full frozen stage allowance or is deferred; a
short remaining interval is not repeatedly submitted as a new attempt.
Partial phase witnesses may arrive after the solver allowance, but must
arrive before the global deadline. Cache references retain the original
RPC identity and never replace complete-operation certification.


### Failed-box recovery and skip

`/joint_operation/recover_or_skip_box` is a separate explicit Action. It binds
an arrival, failed request/plan, retained motion owner and opaque feeder token.
Held return uses the original execution deadline, measured attachment and raw
current joints; `recovery_geometry`, `recovery_planner`, `recovery_motion` and
`recovery_ports` own its support, three-stage route, native admission and event
boundaries. Every segment is independently timed/certified and checked again
against the current scene before dispatch. The original packing plan remains
unchanged. A late controller result or failed release never clears ownership.

`safe_skip` orders terminal/empty proof, held return when needed, feeder removal
and pickup-clear confirmation. `box_ledger` counts only full LOADED receipts;
SKIPPED and released-but-incomplete FAULT receipts remain separate. Simulation
opts in with `--safe-skip`, identically for legacy and joint search. Its physics
feeder confirms fresh model absence and saves idempotent receipts; GT poses stay
inside that physics adapter. Native or pure controls alone are not a live
held-return qualification.

### Request memory accounting diagnostics

`SearchSession.record().accounting` records accounting calls, cumulative wall
and current-thread CPU seconds, maximum duration, trigger reasons and bounded
samples. `incremental_memory.py` indexes only recursively immutable objects;
mutable containers are inspected at every resource boundary. `bytes` includes
payload and ownership-index bytes; `payload_bytes` and `index_bytes` expose the
tradeoff. The index holds object references, so Python ID reuse cannot alias an
old object. Root rows count visited boundary objects and mutable bytes, not
transitive attribution of already-indexed paths. The historical full scanner
remains available for independent diagnostics, not the active session loop.
Sampling stays first/every128/max32; diagnostic objects remain charged. This is
retained Python ownership, not RSS or native allocator capacity.

The bound-target prefilter compiles the frozen scene's interpreted box geometry
once and runs before phase-scene materialization. It preserves the old one-sided
SAT proof, tolerances, ACM semantics and unsupported-geometry deferral. Failure
inputs retain one original scene plus exact per-binding transforms/dimensions.
No geometric prefilter grants motion validity. Native connection diagnostics
classify each checked state once in bounds/constraints/collision order; contact
body types distinguish world from robot/attached self contact without extra FCL
calls. `first_geometry_s` is solver return before final dense checking.

Passive runtime storage checks freeze closed sibling sizes once and measure the
active run and actual free filesystem bytes each poll. Closed evidence must stay
immutable; archival size reduction is conservatively ignored. A newly appearing
sibling writer stops the collector with an explicit resource-accounting error.

`scripts/joint_operation/profile_retained_accounting.py --run RUN --output NEW_DIR`
checks captured boundary hashes and profiles a partial reconstructed object graph
without native solver calls. Run against an installed package. Its report declares
missing roots; JSON decoding does not preserve runtime sharing, and final response
trace rows can postdate search. Checkpoints at work results must therefore be
interpreted separately from the final response. Neither is an original heap snapshot.

Shared independent-planning/pickup wire serialization is owned by
`adapters/trajectory_records.py`; it does not construct or authorize routes.
Whole-operation collision diagnostics are owned by `motion/collision_diagnostics.py`.
Neither requires the historical segmented search implementation.

## Retired segmented implementation

RouteProducer/factory, ST09 Route Graph, corridor lattice/supergraph/grid search,
Atlas graph/prior/seed-chain builders and their exclusive campaigns are removed.
Historical replay requires an isolated checkout of `fdecaf3e`; original evidence
is unchanged. Public old packing-driver executables return exit 2 before ROS init.
Deployment manifest v2 retains scene/model/Atlas byte checks without graph assets;
v1 validation still requires and checks its original graph files. The checked-in
manifest migration retains original hashes and explicitly records that it is not
a new physical-asset measurement. Missing old deploy assets remain a rejection.

Shared TimedTrajectory serialization is in `adapters/trajectory_records.py`,
collision diagnostics in `motion/collision_diagnostics.py`, and offline FK used
by collision visualization in `motion/fk_samples.py`. Atlas hints, aperture
routing, native certification, O/G, independent pickup and readonly planning stay.
This cleanup changes no safety geometry or search/trace-accounting policy and
makes no runtime speed or capacity claim.

Independent SelectPlacePathV2 diagnostics require O/observer. The historical G
segmented diagnostic selection rejects at launch before identity or node creation.
Joint-operation simulation continues to support both O and G map owners.

Residual ST09 target generation, graph map-revalidation, Python graph certifier,
old capture helpers and their exclusive tests are retired. Active execution is
`joint_operation/runtime.py` -> `execution.py` -> `runtime_ports.py`, with
`joint_operation/revalidation.py` issuing current-scene native checks. Independent
pickup uses `PickSession` and `IsolatedPickBuildService`; standalone O planning
uses its own native ports. These entry/state-machine paths do not use the retired
algorithms. The shared 10 ms validation bound now belongs to
`motion/certification_sampling.py`; its value and controller sampling are unchanged.
`atlas/layout.py` and layout research assets are deliberately retained.

## Preparation observability (ST-1B)

`StageTimings` preserves legacy `timing` and `timing_interval` rows and adds
`timing_cpu` with wall endpoints, thread/process CPU durations, outcome and unit.
Nested durations overlap; use interval union or exclusive attribution.
Every incremental memory scan emits a compact `accounting_interval`; detailed
root payloads remain sampled. Diagnostic storage is charged to the existing
request cap and can cause earlier resource refusal near that cap.

`direct_dependencies.py` records the witnesses actually consumed by a certified
path, including selected local-phase seed provenance and composed aperture edges.
These diagnostic references never replace cumulative cursor dependencies or
incumbent pinning. Weak response identities avoid extending payload ownership.
The explicit `joint_operation.g0.profile.yaml` belongs to isolated G0 verification.
ST-1B acceptance is still open: see the status report for the measured overhead
gate failure and the limits of the primary-install inventory.

### Experimental Track 1 request scene ownership

`joint_operation/frozen_scene.py` owns compact immutable scene images for
one preparation call. Every consumer receives a fresh mutable ROS graph; full
wire bytes key the cache and exact immutable object fields key semantic reuse.
Images use a private in-process codec; wire/archive inputs always use ROS CDR.
Expanded field tuples are transient, so retaining templates does not multiply
the memory-accounting index.
Signed floating zero and array order are preserved. Cache roots are retained by
SearchSession for the existing 2 GiB accounting policy. This is a client cost
optimization only: complete native certification and its actual raw-byte hash
remain mandatory. Qualification status is in
`docs/status/PLANNING_TRACK1_CLIENT_REUSE_20261210.md`; no speedup is implied.

`joint_operation/frontier_inputs.py` separately owns request-local immutable
bounds and attachment digests. Complete private input bytes are checked on every
lookup, including signed floating values and nested geometry fields. Each
operation retains at most 128 entries and 1 MiB of input keys; oversized inputs
still compute normally. Cache owners and mutable accounting metadata are explicit
SearchSession roots, including LRU updates and eviction. Reuse never caches
admission, cancellation or incumbent decisions, and never removes work events.
This experimental reuse has installed behavioral controls and finite microbenchmarks;
it has not satisfied the complete Track 1 performance gate.
