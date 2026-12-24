# Production Orchestration

This document defines the production loading-cell orchestration contract. The
same state machine and exploration contracts apply in simulation and on
hardware. Adapters may differ by backend; authorization, state progression, and
online map inputs may not.

## Implemented boundaries and simulation adapter (2026-12-03)

The shared-state-machine statement above is the required architecture, not a
claim that the entire hardware and simulation lifecycle is already unified.
Current ownership is:

| Boundary | Product owner | Simulation adapter |
|---|---|---|
| Preparation and full certification | `luggage_planning.joint_operation` | Calls Prepare |
| Admitted plan execution and payload barriers | `JointOperationExecution` / runtime | Calls Execute |
| Auxiliary map consumer configuration | `map_inputs.operation_consumer_parameters` | `operation_driver_map` translates frozen launch fields |
| Return-observation collision scene and cleanup | `return_observation` | Supplies read/apply/motion ports and active scene transform |
| Repeated arrivals and full-cycle ledger progression | `joint_operation.cycle.advance` checks verified events | `OperationSimDriver.run` and `operation_cycle` supply receipts and own retry and skip policy |
| Initial observation and handoff | Adapter-specific authorization and map session | Initial survey or explicitly selected initialization |
| Simulation spawning, physics finalization, capture and scoring | Simulation only | Gazebo driver / experiment tools |

`return_observation.ReturnObservationPorts` is an internal runtime interface,
not a new public action or an independent motion authority. The caller must
supply its existing serialized motion entry, authorization and remaining box
execution deadline. The helper reads the current O snapshot, validates canonical
cargo against the published scene, adds scoped temporary OCC/pickup objects,
and removes only those objects after acknowledged terminal motion. On motion
failure it retains them for explicit recovery; it never restores a whole scene
or writes O. Container transforms come from the active scene.

All auxiliary map readers must select `canonical_phase_geometry` from the same
frozen operation policy as preparation and execution. This boolean declares
support for versioned cargo; it is neither an OCC write permission nor a geometry
certificate. O refuses a noncanonical consumer when canonical cargo is present.
Downstream identity, phase and published geometry checks remain mandatory.
The simulation driver now uses this shared configuration and return runtime.

`hardware_packing.launch.py` currently starts the complete-operation services,
not an autonomous multi-box lifecycle. Its declared search default remains
`legacy`; matching configuration must be explicit when comparing with canonical
simulation. The foreground `deploy.hardware_cycle.HardwareCycle` accepts
verified events after an admitted map handoff. Both adapters require the
same arrival and request, terminal empty execution, a newer release observation
in the same epoch, consistent cargo, return and a recorded receipt before
admitting another arrival. Simulation records these transitions in each
cycle's manifest. A safe skip requires its own removal receipt and return.
Cancellation and inconsistent events stop the sequence. The reducer neither
dispatches commands nor replaces authorization, runtime ports or the ledger.
The hardware event adapter alone does not qualify a physical session.

## Startup Boundary

`WAIT_START` is the initial state. Launch completion, lifecycle activation,
service readiness, sensor readiness, timers, and ordinary `run` / `step`
commands must not authorize robot motion, vacuum changes, or detection.

The simulation controller-manager watchdog requires a typed read-only response,
not a graph advertisement. A still-pending query alone is not proof that the
manager is absent: additional read-only probes use the same client/executor and
original total deadline at a declared positive interval. Earlier pending replies
remain eligible, every attempt is captured, and outstanding futures are removed
at teardown. This never repeats a control command or extends the startup budget.
The production simulation runner admits its current launch's hash-checked typed
watchdog receipt, as well as existing active-controller/scene/sensor checks,
before dispatching an explicitly authorized cargo job. A failed/missing receipt
or terminal launch dispatches no job. Configuration, readiness and receipt wait
share one180s runner startup deadline; operation budgets are unchanged.

Static workspace synchronization is single-flight and has one30s budget inside
the existing45s static readiness window. Discovery and reply share each RPC's
allowance; a responsive read supplies the live ACM before one combined diff
replaces configured static geometry and removes disabled owned objects. Other
obstacles and ACM allowances are retained. Only a read-only warmup failure may
retry automatically; an unconfirmed mutation or failed post-write verification
stops further writes until restart. A late reply is not proof of nonexecution.
Readiness checks actual configured geometry and declared structure ACM pairs
under its original absolute deadline. Per-RPC and sync-stage timings must remain
observable. No generic startup retry or extra scored case follows from this.

The only initial authorization event is an explicit operator `start` command.
After it is accepted, the orchestrator establishes the cargo-map session before
prompting for a placed box. User ruling2026-11-12 permits a declared initially
empty ULD to skip initial container exploration, under the source/provenance
contract in real_scenario.md. An undeclared or retained-content ULD still needs
sufficient observation. A reset alone is never an empty-container declaration.
The explicit-start diagnostic driver initializes this declared empty session
through the O owner and has no mandatory portal motion. Optional diagnostic
views remain explicit; normal pickup observation is retained.

The opt-in observed-only diagnostic route must first observe the ULD, then
return to pickup perception. With no explicit view input it uses a single
aperture-derived camera intent, fitted to the current CameraInfo intrinsics;
collision-aware IK supplies a joint goal before full-route MoveGroup validation.
It supports up to three explicit initial views. A legacy portal name does not
establish that its optical axis faces the ULD.
Startup view goals protect the whole undeclared ULD interior with a request-local
collision box derived from the owner descriptor and active scene transform.
MoveIt must admit the full arm route outside that volume; neither a site-pose
flag nor a successful motion proves useful observation. Actual O validity,
provenance and subsequent complete Prepare still decide usability. No declaration,
reset or relaxation of unknown follows a rejected view.

For observed-only startup, verify stationary named joints against each requested
goal, including the return to pickup. The aperture goal uses ±0.001 rad and
site poses use ±0.01 rad. At each ULD view, require a same-epoch integrated
acquisition strictly newer than both the settled joint stamp and the prior
observation. Receipts may wake the bounded wait. The leased snapshot supplies
acquisition evidence, while validity reports the owner lifecycle. Record
coverage for diagnosis only. Pickup itself requires no ULD hit.

For subsequent boxes, prefer qualifying RGB-D or LiDAR observations from normal
post-release exit/return stops; add a collision-checked observation pose only
when relevant coverage is insufficient. A fixed portal pose is not a production
requirement. LiDAR integration requires its actual range/frame/time semantics,
not relabelling Cartesian laser points as optical-Z depth. Startup camera IK
joint goals may select equivalent winding only within the active expanded
robot's bounded-joint limits, preserving FK and model identity. A nearby
endpoint is not path evidence: full-arm guarded route admission remains
mandatory; endpoint selection grants no motion or retry authority.
Observed-only startup qualification checks coherent fresh sensor provenance,
not a plan: content revisions may advance during its native lease read. It
must still reject declarations or lifecycle state/epoch/generation changes.
Preparation and execution independently retain their current-map and native
path certification requirements.
For the once-per-empty-ULD policy, select an explicit `--entry-survey-config`.
It replaces that legacy initial-view sequence with the full-volume entry gate
defined in [observation_priors.md](observation_priors.md). It does not run on
subsequent boxes, and rejects reactive ULD-view jobs in the recovery config.
Sensors share one map
owner and source resolution. Startup and execution authorization stay unchanged.

The observed three-box simulation profile uses 2cm source resolution and 2cm
lateral O obstacle expansion. It adds no extra vertical O expansion: the complete
source voxel height remains blocked, and the existing attachment envelope retains
payload height uncertainty. This explicit policy must be identical during prepare
and execution recertification. Isolated g2 replay showed vertical dilation raising
floor voxels into the carrying envelope; removing only extra vertical dilation
restored the inward local branches while retaining every occupied/unknown voxel.
The complete trajectory and actual placement still require validation. Other
profiles retain their explicitly configured collision-margin policy.

Before issuing a whole-operation plan, an incomplete native internal carrying
connection may use a separately typed geometric guide that omits only generated
OCC primitives. The guide retains static ULD, robot, precise placed boxes and
attached payload, but carries no map evidence or execution authority. Its entire
path is checked against the original complete scene. A native first-collision
index may select an already checked prefix for bounded suffix repair, followed
by another original-scene full-path check. Start, goal, joint winding and
attachment remain fixed. The existing absolute branch deadline and per-query
budget apply; default maximum repair attempts is2. Complete invalid endpoints,
source/transport errors and cancellation do not trigger this search fallback.
Constrained opening crossings retain their exact required plane knots. Every
accepted geometric connection still needs timed whole-operation certification
and execution revalidation. This fallback never initiates a loaded reroute after
suction. Implementation ownership is under `joint_operation/connection_*` and
`geometric_check`, injected only into ApertureRouter's internal connection.

## Qualified observation and verified spatial priors

The P1 pre-pick observation recovery and P2/P3 map-owner priors follow
[observation_priors.md](observation_priors.md). Their optional activation does
not repurpose legacy InitializeEmpty or grant unknown-space traversal.

## Full-operation simulation adapter

Configured static workspace geometry is part of the motion contract. The shared
`motion.static_workspace` specification supplies pedestal and pickup-platform
BOX poses/sizes to scene synchronization, whole-operation preparation, execution
scene admission and simulation readiness. Platform translation names its bottom
frame; collision centre composes the rotated half-height. Every enabled static
object must be present with matching shape and world pose. A responsive scene
service or an object id alone is insufficient. Platform remains in local, guide,
timed-certificate and execution scenes; no arm/platform collision permission is
declared. Nominal-safe pickup support treatment, when implemented and qualified,
must be limited to departure and cannot exempt later transport collisions.

`luggage_gazebo` selects `planning_pipeline=joint_operation` explicitly through
its grouped profile. The legacy `frame_runtime` peer graph is a separate
compatibility mechanism, not the complete-operation identity or activation flag.
The new mode selects exactly one owner with `occupancy_backend=observer|grid_g`,
measured optical rays, common placement,
prepare/native services and the bound execution consumer. All model readers use
the same expanded full URDF/SRDF. No automatic startup FJT hold is issued in this
mode. A diagnostic client requires explicit `--start` before map reset, observation
motion, detection or cycle execution. Gazebo spawn output is physics-only; only
measured detector and selected map outputs populate online planning requests.
Legacy mapper and segmented selector owners must not coexist with this composition.
The grouped profile defaults to O and to LiDAR occupancy. RGB-D remains the
pickup sensor. G selection uses the same physical/self-masked inputs, native
resolution and whole-operation consumer ports. The existing `operation_o_sources`
launch knob selects `rgbd`, `lidar` or `rgbd_lidar` for either backend.
G explicitly waits for the operator-start empty declaration before observation
writes, preventing an initialization/first-cloud race. Reset revokes declaration
and permits measured rebuilding. Backend selection alone is not G physical
three-box qualification.

`OperationMapSession` owns selected lifecycle/initialization transport. Both
snapshot ports expose `pin_reference`: native O lease or G qualified summary token
retains the immutable epoch/revision/geometry request reference without first
transporting the volume. Preparation independently captures its complete map.
The reference is released on success, refusal or late response; it never grants
stale execution authority. Driver readiness, return-view collision input and
failure capture use the same selected port as preparation and execution.

Diagnostic sensor callbacks must not synchronously compress or write retained
CDR streams. The capture owner bounds its queue, raw-record cardinality, disk
and index separately, and records exhaustion as incomplete evidence. Source
acquisition stamps and an independent clock callback track window progress;
only the closed recorder's actual bytes certify that window. An explicitly
selected LiDAR evaluation additionally joins raw, stationary-admitted, masked
and integrated acquisition identities against its immutable observed map.
Projected coverage and receipt acknowledgement cannot replace this evidence.

For diagnostic observation repair, `--view-poses` may supply explicit JSON goals
using `diagnostic_observation_poses_v1`, bound to the exact model SHA256 and scene
revision. The runner archives this input. These goals override observation names
only; MoveGroup must still plan and execute each empty-load motion, and actual
settled RGB-D/O evidence must establish visibility. Offline IK or static-state
collision success does not establish a usable view or permit filling unknown
space. Such diagnostic goals are not calibrated real-cell poses.

## Operator Request Correlation

The orchestrator publishes each operator prompt with a generated request ID,
prompt kind, current state, and display text. Prompt messages must not contain
box geometry, pose, identity, dimensions, or simulation truth.

An operator pickup-ready event authorizes one cycle only when it carries the
exact current request ID and the expected schema version. Missing, blank,
stale, duplicate, malformed, or wrong-ID confirmations must not emit motion or
detection effects.

## Pure State Contract

The state reducer is a ROS-free contract. It may consume plain decoded events
and return declarative effects, but it must not call ROS, sleep, read YAML,
lookup TF, inspect Gazebo, or execute motion.

Effects describe work for a node layer, for example `CALL_ACTION`,
`CALL_SERVICE`, `PUBLISH_PROMPT`, and `PUBLISH_STATUS`. Effects that may move
the robot, change vacuum, or trigger detection must mark that capability
explicitly so tests can assert startup and request-correlation safety.

## Required Cycle

The required nominal progression is:

```text
WAIT_START
  -> RESET_CARGO_MAP
  -> EXPLORE_CONTAINER
  -> RETURN_PICK_OBSERVE
  -> WAIT_PICKUP_READY
  -> DETECT
  -> COMPUTE_PLACEMENT
  -> PLAN_PICK
  -> EXEC_PICK
  -> PLAN_PLACE
  -> EXEC_PLACE
  -> COMMIT_AND_VERIFY
  -> RETURN_PICK_OBSERVE
  -> WAIT_PICKUP_READY
```

Every return to `WAIT_PICKUP_READY` must happen after reaching
`pick_observe_pose`. The cargo map persists across placed boxes and is updated
only from live depth integration and explicit placement commits.

## Failure Boundaries

### Bound complete-plan consumer

The independently prepared complete-operation path uses
`JointOperationExecution` as a pure effect/state contract. It requires consumer
identity/digest admission and live start validation before issuing motion. Its
node adapter dispatches each correlated effect once. An `execute_leg` effect
consumes the original frozen timed path, without J6 edits or replanning.

Before carrying, `confirm_attachment` must produce a valid, confirmed measured
attachment from the existing attachment provider. Then `validate_attached_suffix`
checks provider freshness, actual q, actual frozen geometry, current scene,
certificate liveness and intended placement under the actual grasp. A mismatch
may pass only through that actual-geometry revalidation; refusal enters a carry
fault for bounded repair/recovery. It must not rewrite the prediction or release.

Before retreat, release confirmation must precede application of the released
box as a world obstacle and retreat validation. A failed release confirmation
retains payload responsibility. A confirmed release followed by blocked retreat
stops motion. Cancellation during controller execution waits for its terminal
result; transport errors alone cannot establish that motion has stopped.
Duplicate/stale callbacks issue no new effects.

This consumer has no ROS, global planner or vacuum dependency. Production node
adoption must implement and verify its effects against the native scene and
controller; pure consumer tests do not certify that adoption. Existing startup,
operator correlation and map ownership requirements apply to the complete-plan
path as well as the nominal cycle above.

The motion-free preparation core appends a `preparation_search_evidence_v1`
receipt to its response trace, bound to the measured top-domain digest. It
separates proposal work, complete quality refusals, incomplete quality receipts
and candidates yielded to the native planner. A yielded candidate does not prove
the native solver attempted it: shared work caps and deadlines remain effective.
Binary unproven support cells do not distinguish missing depth from off-face or
defective support. This receipt therefore leaves observation deficiency
`NOT_ESTABLISHED`; it cannot authorize an automatic observation movement or
convert finite search failure into physical unreachability. Pre-core missing
inputs retain their separate node-level reason/evidence.

`NativeOperationRevalidationPort` supplies the read-only native portion of
these validation effects. It accepts only the original canonical six-leg chain
and exact pick/pick/carry/carry/carry/retreat phases. Every current capture must
bind the same scene revision, model, geometry and map revision, with explicit
six-joint winding consistent with both the original leg start and the captured
robot state. The current world's owned payload must actually match the admitted
load phase; reconstructing private phase scenes cannot hide a missing, duplicate
or changed live attachment. Unrelated obstacles survive.

The port checks original release FK under the actual attachment against the
bound nominal box target, using the existing endpoint tolerances. The configured
release gap determines a predicted settled box pose from that grasp; this is not
an observed placement and cannot authorize an OCC commit. Only numerical pose
equivalence from the operation contract canonicalizes floating representation.
The caller must explicitly provide issued-certificate liveness, current source /
attachment freshness, whole-footprint actual-contact admission while carrying,
and current settled-box occupancy admission. A predicted grasp approval cannot
stand in for actual-contact approval after an attachment change. Each must
return literal true; absent, stale, exceptional or incomplete answers refuse.
Certificate and source liveness are checked again after native validation.

Selected settled-target admission emits a bounded `settled_box_admission_v1`
record with the actual map source, attachment geometry digest and the same
predicate's concrete verdict. Reached support checks include area/ratio, support
height span, tilt limit and native resolution; missing fields mean that an earlier
gate refused. This diagnostic does not grant permission or change the support
policy. Raw retained map pages remain the replay authority. Evidence capture
failures propagate; they cannot silently authorize motion.

The native request retains original knots and controller-interpolated samples
of every remaining leg in full private phase scenes, including the released
world obstacle. Compatible changed geometry can pass without global replanning;
a target miss, collision, deadline or identity change yields no accepted receipt.
When capture is enabled, a native suffix refusal also records a bounded summary
of failed leg, phase-scene index, first invalid sample/TCP and contact pairs with
their matched world/attached geometry. Preserve the full request/response CDR.
The summary reports model collisions; object names and contact enums establish
neither physical contact nor cargo ownership and authorize no obstacle removal.
The receipt retains the original plan/certificate binding plus a separate native
validation digest. The port has no controller, vacuum, planner, scene-write or
map-write capability. Production adapters still need to implement the required
owner callbacks and consume its receipts before actual controller submission;
native fixture/consumer tests do not certify that adoption.

The preparation owner retains a bounded process-local issuance registry only
after the final complete response has been captured. Its read-only
`/joint_operation/check_prepared` service decodes the submitted plan against
the independently retained identity/digest. An arbitrary nonempty certificate
field is not issuance evidence. Checks do not renew retention. Restart, expiry,
capacity eviction or a successfully replaced plan makes the old plan fail
liveness. Failed preparation or response capture cannot issue a plan. The
default retention is 16 plans / 16 MiB canonical payload / 300 monotonic seconds,
with explicit node parameters; these are storage limits, not geometric or
observation thresholds. A liveness success still requires every current-source,
actual-contact, occupancy and native suffix gate before controller submission.

Production preparation first retains its exact measured acquisition through the
perception-owned frozen observation service. The initial domain is selected by
the request's exact box/generation/acquisition/frame/model key from a bounded
published-domain history, rather than whichever stream message arrived last.
This preserves an already-selected observation across map RPC latency; it does
not substitute geometry, renew timestamps or exempt freshness/quality checks.
Perception resolves that domain's digest to the exact original quality samples.
Unavailable, invalidated or conflicting handoff inputs refuse preparation.
An unavailable domain and an unavailable current joint state have distinct
refusal reasons; if both are absent the boundary records both. Input
unavailability alone does not establish an observation-coverage deficit and
must not trigger an automatic camera motion. The failure archive retains the
requested acquisition, individual availability and history clear provenance.

An unavailable single frame is distinct from session-wide revocation. When its
box, instance, generation, acquisition, frame and contact-model identity are
complete, remove only that acquisition's handoff; retain other same-identity
immutable records without renewing timestamps or retention. The current-frame
quality service becomes unavailable. Only exact named historical queries may
continue, subject to ordinary stationary-box, freshness and quality admission.
Identity/model changes, malformed scope and malformed claimed-valid domains
still revoke the preceding history; explicit resets retain their global revoke
semantics. Invalid producer messages therefore carry loaded model identity even
when no domain can be fitted. Keep one latest rejected raw message and history
transition in memory and archive them at the next request boundary; do not log
an unbounded stream or reinterpret old messages lacking model identity as scoped.

Candidate quality queries use the independent
`EvaluateFrozenSuctionV2` service; the existing current-frame service is unchanged.
Pre-pick candidate recovery preserves the admitted target while trying distinct
observed contact centres and native IK/opening branches. Primary directed
contacts are evaluated first; alternative quality queries are deferred until
their candidates are needed. Per-heading geometric/contact work limits and the
global native candidate/branch/deadline limits remain explicit. Already-admitted
headings at exactly one position are tried together without changing targets or
inventing rotations. An exhausted budget is incomplete search, not proof of
unreachability. No part of this search permits changing an attached grasp.
On `SEARCH_INCOMPLETE`, preparation may return `SuctionSupportProbeV2` hypotheses
for failed geometric contacts, bound to the exact domain/model and already
admitted placement. Only actually checked failed centres are ranked by missing
support; a too-small observed grid may instead carry its centre as an explicit
hypothesis. These records cannot be converted to accepted contact queries and
never authorize a grasp or observation motion. Success and other refusals return
no probes. Ordinary successful preparation makes no raw-view RPC or extra motion.

Pre-pick observation assessment separately consumes the exact acquisition-bound
camera inputs. It rasterizes the complete projected physical footprint, including
partial pixels and out-of-image regions. Missing depth inside the consumed region
or clipping by the actual image may establish a conditional information need;
mask exclusions and finite-depth quality/IK/backend failures alone do not. Bbox
provenance remains explicit. Assessment never fills the support grid. Camera
hypotheses use caller-supplied sampling, actual intrinsics/plane/camera distance,
explicit optical-Z range and configured work bounds; no production motion count
or pose defaults are implied. Predicted visibility is only a ranking heuristic.
Each view still requires full-model, payload/ULD/O-scene motion validation,
settled measurement and conditional unique same-box association before reuse.
Instance ID equality alone cannot establish association; ambiguous acquisitions
remain separate. This pure proposal layer does not implement those execution
and association gates.

The ROS-free continuation core compares calibrated world-point depth and paired
RGB from the original observed region against every newly reported candidate,
including held and duplicate entries. Its caller supplies the entire named
matching policy and provenance; there are no default sensor accuracy constants.
It requires an explicitly stationary box, exact domain/acquisition bindings and
a new acquisition strictly after actual view settling. Only one compatible
candidate, no unresolved competitor, and agreement with the selected candidate
permit conditional association. Changed IDs do not invalidate a measured match;
equal IDs do not establish one. Missing evidence remains unresolved.

Information gain samples the same ORIGINAL world contact footprint in both raw
acquisitions. It records each target's measured/not-measured status and gain/loss,
without fusing support or replacing independent directed contact quality. The
durable view ledger can adopt that matched acquisition under the original task;
adoption retains count, opening time and limits, including after the last allowed
motion. Identical proof retries never renew budgets; another task cannot reuse
an adopted acquisition. These core operations alone do not dispatch views,
reprepare from actual joints or complete recovery in the production cycle.

Native pickup-view preparation derives the optical/tool mount from the captured
URDF's same six-joint rigid sensor branch. It uses a full private copy of the
caller-admitted O/static scene and a measured stationary pickup box, forbidding
all robot-box contact during observation. Existing attachments or conflicting
object association reject. Other obstacles, unknown-space collision objects,
meshes, padding and unrelated ACM entries survive. The owner supplies static
world admission and current-source checks; a pure Snapshot type alone does not
prove that its O/ULD contents are complete or current.

A view path requires exact-target native IK, private-scene connection, timing
that retains checked polyline corners, and independent native certification of
the controller-interpolated path. Native certification checks velocity and
acceleration extrema inside each controller interpolation interval, as well as
knots; rest at knots does not prove an interval is within limits. Linear, cubic
and quintic selection follows the installed controller's lowest-common endpoint
derivative fields. Positive request limits apply unchanged. Explicit search/time/sample/velocity limits
apply. Refused, partial, cancelled or source-revoked work returns no plan. Its
certificate binds the original source, derived scene, measured acquisition,
camera/tool target and starting joints. This is plan-only evidence: dispatch
still requires current-source/start validation and terminal-result ownership.
Later camera frames cannot substitute samples or replace the retained acquisition
identity. After certification and the final full-scene read, preparation checks
the same non-renewing owner token, live six-joint start and pinned confirmed OCC.
Unavailable, revoked, expired or changed-model evidence cannot issue PLAN_READY.

`/joint_operation/prepare_pickup_view` is the read-only O adapter for this
prerequisite. It accepts only the exact request/domain/query retained from this
owner's `SEARCH_INCOMPLETE` response, under explicit non-renewing resource limits.

The dedicated `/joint_operation/execute_pickup_view` Action is an empty pre-pick
motion, composed with the same runtime/motion owner as complete operations. It
internally prepares from actual joints, checks independently retained provenance
through `/joint_operation/check_pickup_view`, and revalidates the exact path in
the current full O/static/pickup scene. It must not write vacuum, attachments,
maps or support. Fresh post-admission `/vacuum/state` receipt must report off and
detached; the headerless transport signal does not certify physical contact.
Timeout/cancel acknowledgement does not free motion ownership until the actual
terminal controller/RPC result is consumed. Restart with unresolved journal holds.
An unexpected vacuum-on or attachment signal after dispatch cancels the empty
motion and retains task ownership for operator reconciliation, even after the
controller terminates; no automatic loaded recovery or vacuum release follows.

Each caller supplies a stable pickup task key and explicit count/total-time
limits. A durable ledger starts time on first attempt, preserves limits and
dispatch count through retries/restart, and forbids renaming the same acquisition
to renew the budget. Planning consumes recovery time but not a motion unit;
every controller dispatch attempt consumes a unit, even if rejected or cancelled.
Zero disables; no measured production default is implied. A successful Action
proves terminal empty motion and fresh joint settling only. The returned settling
stamp is a lower bound for a later acquisition, never proof of new support,
same-box identity, useful information gain or complete recovery.

The read-only `/joint_operation/reprepare_after_pickup_view` adapter accepts the
exact owner-issued view plus caller-forwarded actual settle stamp and new
measured detection. It cannot prove that the view was physically executed.
It reconstructs the original physical need and sole placement target from the
owner's immutable context, compares exact raw acquisitions under an explicit
matching policy, and hands new measured geometry/current node joints to ordinary
whole-operation preparation. A private recovery flag captures latest O in the
same epoch/config after fresh domain admission; the resulting bound request is
recorded. All ordinary contact, geometry, payload, six-leg, final-map and issuance
checks remain authoritative. No gain may invent support. Independent preparation
may admit already decidable contact alternatives even when measured gain is zero.
The adapter neither executes nor adopts ledger aliases. Runtime must forward its
actual terminal receipt and adopt the returned exact match under the original
task before another recovery motion; default-cycle wiring remains separate.

The runtime `/joint_operation/continue_after_pickup_view` service uses that same
wire, but verifies the previous view and settle stamp against its actual Action
terminal record in the durable original-task ledger. Only successful, submitted,
terminal, settled empty views are recorded before replying Action success.
The continuation budget is bounded by original task time remaining, independent
of exhausted motion count. Verified new acquisitions inherit that original task
before any returned plan or unresolved probe can be used. An independent plan
refusal can still retain a verified alias; matching never supplies suction
support. Late read-only results are captured in their own evidence scope and
cannot adopt aliases or issue plans. Sensor acquisition and complete-operation
dispatch remain caller/orchestration responsibilities; this service never moves.

The observed cycle uses `operation_pickup.ObservedPickupPreparation` and the
shared `joint_operation.pickup_recovery` workflow. Initial read-only preparation
releases its O lease before any extra motion. Only exact owner-issued localized
`SEARCH_INCOMPLETE` probes may cause a view. An explicit optional
`--pickup-recovery-config` supplies count/time/sampling/association limits;
absence or zero count disables extra views without rejecting healthy plans.
The production simulation runner accepts the same option, validates and archives
the exact JSON bytes, then forwards the frozen copy only to its explicitly started
driver; its separate readiness client receives no recovery configuration.
These are not calibrated production error defaults. The existing `--start`
authorization still precedes detection or motion. One task key spans all prepare
retries for the same box; a detector ID change never creates a new budget. The
adapter retains the first recovery deadline across those retries, including the
ordinary fallback; the runtime ledger independently enforces durable limits.

After a successful empty view, the cycle requires a matching Action plan and a
new exact detection/domain acquisition strictly after actual settling. Runtime
continuation keeps the original target first. New verified geometry supersedes
old probes. Count exhaustion may run ordinary preparation on that verified
observation while time remains, under the same deadline, to try other decidable
contacts/targets. No-terminal/loaded/uncertain results stop automatic recovery.
The workflow only returns a bound plan; the normal complete-operation Action
remains its sole loading-motion consumer. Map-lease/cancel cleanup may finish
after a deadline but grants no additional planning or motion budget.

The diagnostic empty site-view caller keeps one 90-second Action window and
consumes its existing three planning attempts as sequential single-candidate
MoveGroup requests. Only terminal `ABORTED/INVALID_MOTION_PLAN` with no executed
joint or multi-DOF trajectory may try the same goal again. Each rejected candidate
is retained. Partial execution, another error, uncertain transport, or deadline
exhaustion stops; no collision exemption or timing tolerance is changed. This
caller is separate from loaded complete-operation recovery.

The exact-domain pickup-view evidence port optionally retains the original RGB
image and every candidate reported by that acquisition's detector message,
including competing and duplicate boxes, plus the selected ROI index. RGB,
depth and detector metadata must share the actual stamp, optical frame and
image dimensions. The detector reuses its existing bounded RGB history; no
latest-frame substitution is permitted. Reported-list completeness does not
assert complete physical-scene detection. Missing or over-budget optional
association inputs retain the independently valid depth and contact evidence
with an explicit unavailable reason. These bytes authorize no cross-view
identity, support fusion or recovery. The extended PickupViewEvidenceV2 wire
requires a coordinated interface/consumer rebuild; mixing older generated
interfaces or native binaries is not supported.
It reads the exact raw acquisition, checks a localized decision-relevant gap,
re-admits the original placement on latest O content in the same epoch, and uses
the same full static-world admission and collision-margin policy as whole-plan
preparation. Explicit camera sampling, optical range, IK and time budgets are
search inputs, not calibrated uncertainty. Live joints, frozen observation,
camera evidence, static scene and O content are checked again before issuing
the independent typed view receipt. Both preparation services share one lock.
Absent optional view context cannot change an ordinary plan result. G is an
explicit unsupported recovery backend until its lifecycle adapter is qualified.
This service does not dispatch motion, imply a new observation, establish same-box
association, fill support or change the sealed grasp. Its receipt needs a future
execution-owner lookup and fresh certification; six-leg execution accepts only
its existing complete-operation type.

Issuance stores the immutable contact binding with the exact issued plan and
counts its metadata in the bounded byte budget. A duplicate publication cannot
replace or drop that binding. The read-only issuance check returns this owner
provenance, independently of the submitted plan. It still does not assert
observation liveness or physical seal; execution must check the actual perception
and attachment owners before native/controller admission. A stored binding is
not a new view, a pose correction or a reason to skip any execution gate.

The original map source is also retained independently with the issued plan:
epoch, map/observed revisions, acquisition stamp, hull/config digests, clock,
validity generation and full content digest. CheckPreparedOperationV2 returns
typed OperationMapSourceV2; duplicate issuance cannot replace or drop it and
its bytes count against retention. The preparation root selects one O/G snapshot
port for surface, full volume and source, and checks current planning content
before issuance. G uses one original query token across surface/dense pages;
separately joined topics or legacy volume reads cannot authorize preparation.
Changed map content needs fresh native validation before execution;
changed epoch/config/model/hull invalidate the original source association.
Optional pickup-view preparation, execution and continuation use the same selected
backend and bound source. RuntimePorts selects the shared port through the same
map_backend parameter as preparation. An issued source from another backend is
refused before owned scene/vacuum/controller effects. Source-adapter support does
not itself qualify G sensor ingress, initialization or whole-model execution.

A later complete O/G capture admits an original source when backend, epoch,
validity generation, hull/config digests and clock match, revisions and acquisition
stamp have not gone backwards, and the selected reader admits evidence age.
Runtime comparison distinguishes exact map equality from equal or weaker motion
constraints. With identical native grid and active mask, an unchanged complete
support surface, and no formerly FREE active cell becoming UNKNOWN or OCCUPIED,
the current blocked volume is contained in the checked volume. UNKNOWN remains
blocked; UNKNOWN/OCCUPIED transitions do not change collision geometry. Vertical
run merging and unchanged nonnegative padding preserve this containment. The
comparison records its relation and changed/added/removed cell counts separately
from exact equality, without replacing the checked snapshot or its timestamps.
Source, static-world, observation, actual attachment and certificate gates still
apply; native suffix validation before dispatch remains mandatory. Stronger or
unproven constraints, changed support or baseline scene require fresh native
suffix certification; this is not permission to reroute a loaded robot. Generic
exact-content comparisons elsewhere are unchanged. Each page of one capture
still requires its entire exact snapshot identity.
Retain the original source acquisition stamp and provenance; record the later
lease separately. Global observation activity does not renew the age of an
unobserved region or establish per-region freshness. Regional age admission
requires spatial coverage evidence and is not supplied by this version check.

The ULD static-world premise is conditional: during a normal operation only the
current cargo moves. Contact by the robot or current cargo can displace other
cargo and invalidates that premise. A collision/protective-stop indication,
execution fault, or observed displacement must revoke continuation under the
old world assumption. Request stop and retain motion ownership until a real
terminal result; preserve suction if still carrying. Do not automatically
resume the original suffix or reverse it as a recovery motion. Recovery needs
fresh observation and a separately admitted plan using the actual fixed
attachment (if still sealed). A successful geometric check or absence of an
error message does not establish absence of physical contact.

Any consumer of a cycle-frozen background map must state how that premise is
monitored, including signal ownership, timestamps, loss of signal and occluded
cargo. Robot current or torque availability cannot be assumed, nor may contact
thresholds be invented. The static-world premise alone does not authorize
discarding new O occupancy, carving out a planned cargo footprint, or ignoring
an occupied voxel. Until the monitoring and current-cargo association policy
are admitted, the current-map/native admission rules above remain in force.

The strict operation motion transport submits one original timed leg through
MoveIt ExecuteTrajectory. It retains every joint coordinate (including full
turns), timestamp, derivative and effort value. A native receipt must bind the
original identity/certificate/index and actual carry geometry; source liveness
and fresh measured raw joint coordinates are checked again immediately before
submission. SUCCEEDED alone is insufficient: MoveIt SUCCESS and a fresh measured
endpoint within the owner's explicit joint tolerance are also required.

The production owner must share one motion lock with every other motion entry
point. Pending acceptance, timeout, cancellation acknowledgement and transport
exceptions do not prove a stopped controller. The transport retains that lock
until a real rejection or terminal result is consumed, cancels late accepted
goals after a stop request, and refuses overlapping submissions. Uncertain
transport has no force-clear shortcut. This port has no vacuum, planner, scene
or map writes; fixture coverage does not certify production owner adoption.

`MotionPlannerNode` now owns one `MotionOwnership` instance for its actual
PlanMotion, PlanMotionV2 and GoToRobotPose callbacks. Busy callbacks abort before
entering their planner/controller work. Legacy MoveGroup, ExecuteTrajectory and
FJT clients explicitly track dispatch, acceptance and terminal result through
this owner. A handler returning or throwing cannot release an unresolved goal;
late accepted goals are cancelled, with ownership held until terminal status.
Unknown or nonterminal results cannot authorize a legacy fallback. Public result
futures are completed only after the owner consumes the same result, so executor
callback ordering cannot overlap consecutive submissions.
The node's action-cancel callback stops only the session bound to that exact
ServerGoalHandle. It cancels accepted inner goals, remembers the stop for late
acceptance and prevents fallback submissions; a pending cancel cannot release
the session. A terminal inner result still waits for the owning callback to
finish. An already cancelled outer goal never enters its planning/controller
body. Cancelling a stale or different goal cannot stop the current owner.

A complete-operation adapter must acquire this same owner's session across all
legs and vacuum/event barriers, and give its separate `motion_lock` to the strict
transport per leg. It must finish the session only after the strict transport
consumes terminal status and releases that lock. The session excludes legacy
requests even between legs. This process-local owner does not arbitrate unrelated
nodes or direct controller clients; the production launch/driver must route every
motion entry through the owning node. Complete-operation and driver adoption
remain required; ownership wiring alone is not a completed execution chain.

Before suction, input contact xyz is a proposal on the observed box face. The
planner may select another fully supported contact and directed attitude to
serve the target placement, but must return the final pick pose, J6 and bound
complete trajectories before motion. After suction the rigid box/tool relation
is fixed. Rotating the arm moves that fixed box and tool together; it never
selects another contact or edits the issued joint trajectories.

For the user-confirmed stationary pre-seal box, the complete-operation
`StationaryOperationAttachmentPort` qualifies the actual VacuumCommandV2
request/response against the original issued plan and perception-owner token.
It requires current nonrenewing retention plus an actual full-footprint and
surface-quality result under the returned actual G. The existing measured
attachment provider has a separate `record_stationary_attachment` entry for
this qualified source; ordinary `record_attachment` still requires zero skew.
The record acquisition stamp remains the original box stamp. Its independent
StationaryAttachmentEvidence binds the later actual TCP confirmation stamp,
both measured poses, every typed request/response field, original frozen binding, actual
footprint result, conservative geometry, box identity and generation. Neither
storage retention nor confirmation time renews the existing acquisition age.
A valid stationary seal cannot be overwritten through either provider entry;
a replay after invalidation cannot revive it. This read-only qualification
layer does not command vacuum, certify a changed grasp's remaining path or
complete production execution; those event and native admission gates remain.
Raw CDR is retained for replay; stable receipt hashes use canonical typed ROS
fields because DDS alignment padding can change for identical messages.

The vacuum boundary must read the measured TCP again after the actuator
confirms sealing; a pose read before a blocking seal wait is not confirmation
evidence. Preserve the original stationary box timestamp and the new TCP
timestamp. If sealing succeeded but this later measurement cannot qualify,
report physical success with `has_measured_attachment=false` and the explicit
`SEALED_ATTACHMENT_MEASUREMENT_UNQUALIFIED` diagnostic. Keep vacuum enabled;
the operation owner must refuse carrying and retain the unresolved payload.
Do not detach or invent a measured relation to turn this into a clean failure.

Actual full-footprint contact revalidation may use the same box's retained,
frozen pre-grasp RGB-D top observation and the measured attachment relation.
Its acquisition frame/pose remain fixed; a new wrist-camera frame must not
replace this evidence. Invalidated box identity, model or observation refuses
continuation. Re-evaluate the actual footprint against those measured samples;
the original planned-grasp quality verdict is not sufficient after an offset.

Failure handling must distinguish pre-pick, carrying, release, verification,
abort, and recovery boundaries.

Before payload attachment, failures return to a non-moving wait or explicit
retry/recovery boundary. While carrying, failures transition to a carry fault
and preserve vacuum until an explicit recovery confirms payload release.
Placement commits are idempotent and must not double-count attempts.

## Exploration Boundary

Exploration policy contracts are immutable, serializable, ROS-free plain data.
Policies may propose or score candidate views, but they must not execute
motion, mutate the map, read TF, or receive ground truth.

Exploration integration must correlate the settled view request ID, source
acquisition stamp, expected map revision, and container geometry hash. Stale,
ambiguous, repeated, or mismatched view integration fails closed.

Simulation evaluation may read Gazebo truth only offline or in test/eval scope.
The online production path must not branch on `sim_mode`, consume GT, or use a
fake production success path. Drivers that call production services
(`DetectLuggage`, `ComputePlacement`, cargo-map commit, MoveIt) are in that
online path even when they live under `luggage_gazebo`. Catalog size,
`GetCurrentBox`, and unverified planned poses are GT for this rule. The
defect catalog is [real_scenario.md](real_scenario.md).

### Explicit joint-operation simulation release

The joint-operation Gazebo composition sets `physical_release_on_detach=true`.
Its simulation vacuum backend stops follow and drains the active follow call,
then invokes `/pickup_box_spawner/release_sim_box` with physical model name and
expected generation. The spawner uses its original spawn SDF and the observed
current physical pose to recreate that same body as dynamic, restoring its full
collision mask. Geometry and visual mesh remain unchanged. It observes deletion
before one creation attempt; unresolved/duplicate requests do not issue another
destructive replacement. The separate simulation release report contains the
exact SDF and handover trace for evaluation.

This service accepts no requested placement pose, measured planning dimensions
or map writes. Its acknowledgement proves only dynamic body presence. Actual
settling and post-place sensor observations remain required; the online planner
and O receive no simulator geometry or pose. Legacy simulation routes keep their
existing release owner (`physical_release_on_detach=false`) to avoid duplicate
physical replacement. Hardware does not call this simulation actuator service.

### Bounded post-release exploration

The explicit joint-operation simulation profile enables at most three extra
post-place camera motions (`operation_post_place_views`; zero disables). They
run after the original six legs and confirmed physical release, under the same
motion session and action deadline. Reuse geometry-derived camera positions,
aim at the current missing footprint centre, and rank calibrated FOV coverage
then camera travel. For LiDAR alone, weight each projected column by the
downward incidence cosine from the scanner. The observer's historical best
cosine is private. Only actual subsequent O observations decide coverage.

Try at most one turn from the current wrist per exploration. After a measured
carry view, distinct carry, wrist and interior poses compete on the same
score. After a wrist attempt, give remaining viable interior probes priority
for the last view. On the last view, prefer proposals projecting enough
missing columns to reach the configured ratio. Rank by incidence and camera
travel within each group, retaining partial proposals if none can cover the
deficit. If the camera-to-LiDAR offset could put a scanner at or below the
nominal top, regenerate the same grid a quarter aperture height higher.
Keep the aperture and wall checks and require the aimed scanner above the top.
Before ranking LiDAR interior probes at either height, use the pinned URDF
and the current aim to exclude poses beyond the S20 arm's geometric reach.

Unloaded observation IK and MoveIt connection use a private copy of the
pinned scene with a 2 mm ULD clearance target plus the numerical contact
allowance. Native route validation uses the original scene. Newton simulation
also requires a continuous clearance proof against its pinned static triangles
for the timed path, including any optimized replacement. A refused proposal
can yield to another view. Any submitted motion failure ends exploration.

After optional postprocessing and on every source refresh, check the selected
timed observation path before dispatch. Require at least two knots with finite
joint positions and strictly increasing, nonnegative times from start. Limit
duration to 60 s. For each joint, use raw angles without wrapping and limit
each absolute step to 5.5 rad, the full range to 6 rad and the sum of absolute
steps to 7.5 rad. Record a trajectory quality refusal separately from geometric
clearance and try the next bounded proposal without spending a measured view.

Before dispatch, the motion owner checks the exact timed knots and native
request and response. Changed valid sources require a new full check.
Unresolved motion retains ownership. Each view needs its own evidence and
leaves the six-leg certificate unchanged. Exploration never writes to O or
adds artificial free cells.

After each settled view, at most three O
snapshots check actual acquisitions at or after settling and strictly after
release. Integration receipts only wake the reader. Paced fallback reads and
a 20 s wall timeout are bounded by the action deadline. The existing
complete-top-footprint/one-voxel height gate remains unchanged. Exhaustion
leaves the operation incomplete.

### Guarded observation returns

The simulation driver checks each successful, unexecuted MoveGroup plan
before the sampled Newton ULD check. Observation returns and post-release
exploration share the trajectory quality check in `trajectory_quality.py`.
Both require the canonical joint order, complete finite positions, velocities
and accelerations, and strictly increasing times starting at zero.

The return profile allows 90 s, a 5.5 rad step, 9 rad range and 16 rad total
travel per joint in unwrapped coordinates. Record the verdict and metrics in
the planning attempt. A refusal consumes one attempt within the original
deadline. Only the checked trajectory may be dispatched. Partial execution,
uncertain transport and failed dispatch remain terminal.

### Explicit joint-operation release observation and persistent diagnostic

With exact suction-input diagnostics enabled, the simulation driver reads the
existing exact pickup-view service immediately after joining detection/domain,
before any map admission. This lets the owner's existing diagnostic hook pin
the selected evaluator inputs even if a later map query refuses. It is not a new
observation or retention authority. Disabled diagnostics create no client/read;
enabled reads share the existing observation deadline, record failures, and never
replace the selected acquisition or trigger retries. Final capture audit still
requires the exact persisted inputs; a successful read alone is not that proof.

The explicit Gazebo joint profile passes its existing `min_support_ratio` into
`release_observation_min_ratio` (currently0.6); bare consumers default1.0. The
ratio applies only to fresh directly occupied columns within one source voxel
of the planned top shifted down by the midpoint of the last accepted
pre-dispatch settlement interval. Legacy observations retain zero shift.
A shifted match requires valid sensor elevation V1 evidence acquired in
that column strictly after release. Project the nominal tilted footprint
before shifting aim points. Keep the scanner above the nominal targets.

Bind the prediction to the accepted leg 4 validation, plan, candidate,
actual attachment, requested and FK targets, gap, support settings and
admitted snapshot with elevation digest. Routine sensor updates during
travel do not renew it. Freeze it on confirmed vacuum release and record
the interval, midpoint and final accepted observation source after exploration.
Withdraw verified-empty authority through the maximum predicted descent.
The shift changes only the diagnostic top search and observation window.
Retained cargo and independent negative-space proof remain unchanged.
The separate P13 packing release verifier uses nominal coverage. Wave 1
excludes fourth-layer stacking. Third-tier cargo cannot supply direction
authority for another continuous placement.

Completion does not claim full rectangular reconstruction,
instance association or support suitability; missing O cells are not filled.
The next shared placement query retains all support/tilt/known-volume hard gates.
`joint_operation_sim_driver.py --three-box --failure-hold-s 25` explicitly drives
floor/floor/stack in one selected-map epoch, initializes empty once, finalizes each
actual simulated box without deleting it, and returns with the actual map before next pickup.
All slots are filtered/ranked from exact pinned observed surface+volume; simulator
spawn dimensions/poses remain actuator/eval-only. This diagnostic flag is not a
new planner or a claim that bare launch defaults changed.

The production simulation runner forwards that workload to the same installed
driver. Three-box diagnostics retain a separate acquisition-keyed pickup input
window (RGB-D/intrinsics, semantic/instance masks, cargo cloud and available TF/
joints) before each prepare request. A missing exact-acquisition input is reported
explicitly; a later image cannot substitute for it. This capture is passive and
cannot change perception or motion admission. It covers the retained recent
window, not unrecorded older geometry extrema. An optional separate Gazebo
reference process records actual poses and contact examples by execution phase;
reference data never enter the online sensor/map/attachment interfaces.

### Shared arm settings

The observed Newton profile and real-cell packing launch inherit the installed
[luggage_description arm profile](../../src/luggage_description/config/arm_operation_shared.yaml).
An explicit profile setting overrides its base and an explicit launch argument
overrides either. Each launch records the resolved values, per-setting sources
and operation digest. Historical receipts are self-contained. Site geometry,
device ownership, clock, CPS limits and motion authorization remain local.
The hardware receipt identifies the active policies separately where real-clock
admission still excludes the experimental C++ decision, continuous support
and adaptive vertical selection.
Hardware defaults to `legacy` search until canonical activation is qualified.
Only an explicit site or CLI selection enables canonical search. The inherited
`builtin_1cm` policy applies only to canonical search without a calibration.
Explicit spatial sources must be compatible with the selected mode and exclusive.

The planning host and Orin use the same site profile for map settings and
operation budgets. Perception retains frozen bindings for the issued plan
lifetime, including the preparation and execution budgets. Acquisition
timestamps and freshness checks remain unchanged.

Newton and the ros2_control bringup use `elfin_control/config/elfin_controllers.yaml`.
The real-cell CPS WayPoint executor also checks the final measured position
against each joint's goal tolerance before reporting success. The motion owner
independently checks the measured endpoint at 0.01 rad. The Gazebo controller
file remains a historical model identity input.

### Observed C++ vertical simulation profile

`observed_cpp_vertical.yaml` enables `elevation_stats_v1` with
`operation_elevation_stats_enabled` and selects `continuous_plane_contact_v2`
with `operation_support_policy`. Launch rejects this combination without the
observer and C++ decision path. Prepare and Execute require simulated time
and an elevation-enabled observer configuration. Both receive the same
read-only `support_policy`, `support_thresholds_json` and `min_support_ratio`.
The default remains `native_horizontal_contact_v1` with elevation disabled.

The profile assumes stationary cargo in the ULD between placements.
`operation_elevation_history_scans: 256` averages up to 25.6 seconds of
accepted scan means at 10 Hz before exponential forgetting. Shallower
views below 75% of the best incidence cosine do not refresh elevation. The
session horizon of `operation_elevation_max_age_ms: 3600000` lets a settled
box remain out of LiDAR view for several minutes. A measured `FREE` voxel
invalidates local support, a step resets column history, and an observer
reset clears the grid. The 3D occupancy and collision checks remain in force.

`launch.json` records the effective `elevation_stats` fields (or just
`enabled: false`) and `support_policy` with the policy name and canonical
thresholds for replay. S20 hardware C++ activation and clock qualification
remain deferred to Follow-up B.

### Joint simulation sensor density and render-resource lifecycle

The named joint profile samples actual paired depth pixels with stride2; bare
launch retains4. `operation_depth_pixel_stride` is recorded under observer_depth
in launch.json. This changes direct measured ray density, never O resolution or
unknown-state policy. Explicit joint simulation gives the spawner a run-owned
render_asset_root. Every generated/replaced visual uses a unique file URI with
content-identical copies of the original model assets and a complete file hash
manifest. Collision geometry and original texture content stay unchanged. Asset
preparation precedes deletion of a previous pickup instance. This avoids OGRE
stale mesh/material reuse after deletion; it supplies no perception geometry.
Joint controller startup now advances standard spawners only on successful exit;
one fresh standard spawner may query/recover an already-loaded controller after
a lost service reply, then a repeated failure requests named shutdown. Bare
legacy startup remains unchanged. The recovery branch has behavioral event
coverage; healthy live rehearsal alone is not failure-rate qualification.

### Initial support and pickup departure

The scoped pickup departure rule uses the frozen measured box/support relation
as its initial datum. Measured support height need not numerically equal the
configured platform top. Keep that configured platform in every scene; do not
snap perception, enlarge a tolerance or grant an operation-wide collision
permission. Initial nominal model overlap alone is not physical penetration.
The nominal footprint must be inside the support and its observed top above
the configured support plane; the fixed outward lift must finish with the
entire conservative payload clear.

While that payload overlaps the named support, every nominal and conservative
box vertex must stay at or above its own initial support-normal coordinate.
Ordered trajectory checks additionally require each coordinate to be
nondecreasing until clearance. Stateless IK trials do not advance that history.
For any rigid point enclosed by the conservative cuboid, the same property
follows by convex combination: at checked samples it cannot move below its own
initial height. This is a non-worsening departure guarantee, not a calibrated
sensor-error bound or initial physical-contact certification. Once clear,
ordinary collision checks apply and re-entry is refused. Only the explicit
payload/support pair on pick_lift can receive this treatment; robot/platform
and all other collisions remain active. Existing arithmetic epsilon is not a
physical uncertainty allowance. Final physical qualification is separate.

### Configured simulation fixture geometry

`sim_world.launch.py` must bind both the pickup platform and robot pedestal
visual/collision box dimensions and bottom-centred half-height poses to the
selected `scene_tf` configuration. A stock SDF's dimensions are not an independent
source of truth. The exact same configured pedestal dimensions drive MoveIt's
static world and robot base height. Runtime supplies a private configured SDF to
Gazebo create; the template on disk remains unchanged. Scene agreement must be
checked before interpreting observed occupancy or motion refusals as robot or
ULD reachability problems. No sensor points or observed cargo geometry are
replaced by fixture configuration.

### Joint-profile simulated fixed attachment

The explicit complete-operation profile uses Fortress's native DetachableJoint
for its simulated vacuum attachment. After the existing identity-preserving carry
replacement, cargo is dynamic with gravity disabled, keeps all collision/visual
geometry and existing p04-only carry mask. The spawner loads the built-in system
onto the actual S20 model entity, naming the current cargo identity, and requires
its emitted `attached` state before reporting actuator success. The vacuum backend
then stops issuing SetPose follow commands. Physical detach must emit `detached`
before the existing dynamic release handover. The initial physical relation is
preserved; no cargo reference geometry enters perception or planning. Legacy
profiles keep SetPose following. One built-in plugin per cargo remains for the
world lifetime; this campaign has three, with no unlimited-run cleanup claim.

## Isolated pickup and compatibility endpoints

The real-cell packing entry is `hardware_packing.launch.py`; the simulation
default is the joint-operation profile. Both expose Prepare/Execute as the only
packing execution chain. Their motion owner does not register PlanMotionV2 or
ProbeMotionSegmentV2. `hardware_pick.launch.py` remains an isolated pick/debug
composition. `planning_diagnostics.launch.py` provides read-only Compute,
Select, Build and Probe against an existing O/complete scene and exposes no
execution action. Mixing whole-operation, legacy and diagnostics-only execution
flags rejects before action registration. Launching a profile never dispatches
a task, initializes an empty ULD or authorizes vacuum changes.

The hardware packing entry reuses calibrated bringup, MoveIt and measured
perception. Its O owner consumes self-masked LiDAR by default. It records exact model,
scene, collision policy, owner files and native resolution in a fresh run
directory. It does not start G, Livox, an independent selector or a waypoint
packing owner. Hardware qualification and real ULD acquisition remain separate
from no-motion launch validation.

The [two-host acceptance contract](../../deployment_ws/ACCEPTANCE.md)
defines the Orin and planning host roles, read-only preview and recording.

Independent O Select and Probe capture through `standalone.context` and use the
same complete-scene native IK, local endpoint, aperture, timing and sampled
certification ports as whole-operation planning. Select has a bound
OperationMapSource, AttachmentGeometry and redundant-field crosschecks; it
returns certified carry/release/hypothetical-retreat legs and no release event
authority. Probe certifies a joint path or plans one typed pose/Cartesian target
in the captured scene. Actual attachment geometry is mandatory when loaded.
Neither adapter changes the live scene, occupancy, vacuum or controller.

Repeated observations of the same planning content may change observation ID
and acquisition time without invalidating a source binding. This comparison
does not refresh the original evidence age. Content, epoch, configuration,
validity generation and initialization identity remain part of admission.
O's content digest hashes the canonical grid, support/confidence, native states
and geometry/configuration; request IDs and acquisition stamps remain separate
provenance. Two independent lease readers must obtain the same content digest
for unchanged content. No comparison rewrites the original acquisition time.
The O read-only Select adapter cannot authenticate instance/generation claims:
legacy box_id/generation must be empty/zero; actual scene geometry is checked.
Its returned path hash can be excluded by a subsequent diagnostic request.

Packing production uses `PrepareJointOperationV2` then
`ExecuteJointOperationV2`. The production simulation profile is also the bare
simulation launch's default profile; a fresh explicit evidence directory is
required. Historical segmented fixtures select a legacy profile explicitly.

`hardware_pick_driver.py` is an isolated pickup/debug tool. Its default is the
typed runtime, with explicit `--compatibility-v1` only for migration. It never
computes a post-pick packing operation. `--plan-place-after-pick` is refused
before ROS actions. Holding preserves vacuum at process exit. Release must be
explicit and successful before removing the attachment representation.

Independent `BuildMotionSequenceV2` pickup is phased. `pick` certifies the three
unloaded incoming joint legs for the explicitly selected measured candidate.
After confirmed suction, `attached_exit` captures current O/full static scene,
requires the exact actual conservative attachment body, and certifies departure.
`retry_reverse` requires an unloaded scene and certifies the recorded Cartesian
reverse as joint motion. Configured named poses remain isolated unloaded debug
motion. All phases reuse the whole-operation O snapshot, exact native model,
connection/timing, static admission and sampled collision certification ports.
They confer no packing authority. Cartesian proposals are never sent directly
to the execution-only motion endpoint.

The existing scoped pickup-support departure rule applies to attached exit.
Native IK uses its stateless support predicate; final timed certification uses
its ordered predicate and requires complete final clearance. It does not exempt
ULD, other cargo, arm links or unidentified supports. No uncertainty magnitudes
or release height change during interface migration.

Legacy behavioural endpoints register only with explicit
`enable_legacy_interfaces=true`; it cannot coexist with whole-operation motion
ownership. Frozen G compatibility remains separately listed and is not migrated
or certified by this O-only work. Old IDL retained for frozen imports is not
proof that a production endpoint is registered.


## Safe skip and held recovery boundary

Arrival identity survives failed preparation and execution requests. Only a full
physical placement, withdrawal and confirmation is LOADED. A physically released
box with incomplete withdrawal/confirmation is a separate FAULT observation.
SKIPPED requires terminal motion, confirmed empty tool, successful feeder removal
and confirmed pickup clearance; it contributes neither count nor volume. Duplicate
receipts are inert and conflicting terminal receipts refuse. Loaded arrival indices
may be noncontinuous; reports must retain all intervening skips and faults.

Held recovery binds the failed operation and retained motion session. Old paths
can supply seeds only. Neither action can renew an acquisition timestamp, clear
a payload fault, reconcile a restart or authorize an ordinary packing plan.

`RecoverOrSkipBoxV1` on `/joint_operation/recover_or_skip_box` retains its
original ownership and deadline contract. Held V1 attempts use the earlier of
their own deadline and the original execution deadline. The V1 simulation path
remains available. V1 has no authority to clear a physical pickup area.

`RecoverHeldPayloadV2` on `/joint_operation/recover_held_payload_v2` requires
a separate operator request. The failed operation journal records the request,
plan digest, arrival and original owner token. The arrival and feeder identity
are the hardware pickup epoch's instance ID. The token binds the retained session
sequence, arrival and digest. The receipt binds the full V2 goal, including the
pickup task, clearance authorization and reason. Replaying the same request
returns its receipt without effects. Rebinding the ID refuses.

V2 can outlive the business deadline. Its monotonic deadline is bounded by the
requested budget, 60 seconds, and the remaining physical hold qualification
(`recovery_hold_limit_s`, at most 60 seconds from the earlier of continuous seal
and measured TCP confirmation). The original box acquisition, measured grasp,
association, failure reason, IO history and controller identity remain evidence.
A fresh DI0 sample cannot repair a broken seal history. Require the matching
verified executor stop, a new stationary joint interval, unchanged calibration
and arrival, and fresh complete map and collision scene captures. A newer map
in the same valid epoch requires independent timed native certification of
`return_carry`, `return_lower` and `return_retreat`. Recheck each leg before
dispatch, obtain one hardware grant per leg and validate retreat before release.

A qualified `PickupClearancePort` must cover the full `pickup_platform` region
under a continuous feeder hold through release. Check positive CLEAR evidence
at most 250 ms old before planning, immediately before lowering and before
release. Empty YOLO detections confer no clearance. Without an independent
provider or an enabled, scene-verified support, refuse with
`RECOVERY_PICKUP_CLEARANCE_UNAVAILABLE`. This is the current site default.

`HOLD_REQUIRED` and `FAULT` retain responsibility. A verified return, empty
tool and completed retreat without `/loading_cell/remove_pickup_box` yield
`RETURNED_AWAITING_REMOVAL` with success and pickup clearance both false.
Keep the returned object in MoveIt and block the next arrival. Only a matching
removal receipt with confirmed clearance permits scene cleanup and `SKIPPED`.
An unresolved journal after restart requires reconciliation.

The current installed recovery gate demonstrates native local solving, three
independent route certificates and exact ROS action dispatch with a synthetic
controller. Changed path/scene/source/deadline controls submit no motion. This
does not qualify physical vacuum release, gravity settling or feeder removal.
Those remain explicit live gates. A blocked skip writes its shutdown checkpoint
without publishing feedback on an already terminal action. ROS numeric arrays
are converted to plain finite numeric dimensions at the driver ledger boundary.

## Repeated-work experiment boundary

`pipeline_mode=reference|deduplicated|prefetched` is selected at composition;
`reference` remains the default until the frozen acceptance campaign passes.
All modes keep the same placement, motion constraints, suffix certification and
1200-second owner deadline. Modes do not supply additional execution authority.

The optimized map reader always acquires and admits a fresh O lease and reads
cargo identity. One cached immutable page set may serve the same epoch, map
revision, validity generation, geometry/configuration and cargo/provenance.
Acquisition metadata comes from the new lease; cached content never renews age.
A private scene reuses its world only when complete content and non-joint MoveIt
state match; measured joint state is refreshed. Unknown-to-free floor discovery
may weaken motion obstacles, but changed occupied support, newly blocked cells,
world/ACM, owner identity and attachment still require new checks.

Native witnesses retain the original request/response identity. Current start,
contact, settled-box admission and source validity remain mandatory before a hit
can become a new admission receipt. Native request keys preserve every collision,
curve and constraint field; they omit only work budget and seed joints when
world obstacles use `world` and attachments use their owning link frame. Other
frames retain seed joints because loading the scene can consume that state before
`validate_route_node` resets it. Only modified message shells are copied; caller
messages remain unchanged. CDR padding is not
semantic identity. The request-local cache has a 64 MiB payload allowance,
including its bounded scene-text memo; this is separate from search accounting.

Prefetch owns at most one read-only worker and one next-suffix request, bounded
by five seconds and the original operation deadline. It starts after controller
acceptance, stays within the same attachment phase and never crosses pickup or
release. The next dispatch still performs current admission. Completion/cancel
joins the worker; a late native call remains owned and cannot authorize motion.
The runtime retains the request owner until a late response/error is durably
recorded. Transport ambiguity remains unresolved; opening another goal cannot
discard it. Five seconds limits the solver/wait budget; non-preemptible Python
key construction and serialization overhead are charged as actual wall time.

A MoveIt cancel acknowledgement alone does not release motion ownership. The
transport sends the supported `trajectory_execution_event=stop` for its accepted
goal and requires the action terminal, fresh inactive controller status and
measured speed <=0.01 rad/s for 100 ms. If these are absent after five seconds,
it records unresolved stop and retains ownership. This is measured standstill,
not a claim about hardware emergency-stop performance.

### S20 certified dispatch and physical payload ownership

On the Humble planning host, `/validate_route_v2` requires six positive
finite velocity and acceleration bounds. The hardware server enforces the
18 deg/s and 20 deg/s² ceilings. The launch-time simulation clock selects
the simulation envelope. Only `/validate_geometric_route_v2` permits disabled
derivative checks. Its prefixed route digest has no execution authority.

Before submitting each hardware leg to MoveIt, the owner registers a short-lived
one-use grant with `/trajectory_executor/authorize_hardware_leg_v1`. The trusted
planning host owns this service boundary. The executor binds the grant to the
actual FollowJointTrajectory UUID, controller session, limits, fixed WayPoint
parameters and every ordered knot field. All knots go to WayPoint with zero
blend. WayPoint accepts scalar speed and acceleration parameters. Physical
timing and tracking still require site qualification.

Hardware stop confirmation requires the terminal action and the executor's
matching `ExecutorStopStateV1` evidence of inactive, measured standstill.
A hardware stop before FJT admission revokes the pending grant and uses the
grant ID to correlate its stop receipt. A delayed terminal or unverified stop
retains the motion owner. During carry, physical `/vacuum/io_v2` loss,
contradictory outputs or a freshness gap latch `CARRY_FAULT` and request stop
even when terminal success arrives concurrently. Only the owning stationary
release transaction can permit seal break. Faults retain payload responsibility
because the payload location is unknown. The telemetry callback never consumes
the terminal action or initiates release or recovery.
