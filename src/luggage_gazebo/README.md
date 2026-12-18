# Gazebo scene geometry

## Packing entry and configuration

`sim_world.launch.py` defaults `profile_config` to
[joint_operation.profile.yaml](config/joint_operation.profile.yaml), selecting
complete-operation packing with O/`observer` and LiDAR occupancy. RGB-D
remains enabled for pickup sensing. Explicit CLI arguments override that
profile; the profile overrides built-in fallbacks.
An empty profile path exposes the built-in `legacy_segments` fallback.
`frame_runtime` is a separate compatibility option. See
[planning route ownership](../luggage_planning/README.md#selecting-the-route)
and the [production build/run guide](../../scripts/production/README.md).
Launch starts the graph; a cycle still requires explicit operator/client start.

The opt-in `scripts/production/config/entry_survey_discrete.json` keeps the
`uld_entry_survey_v2` partial-map policy. For each successful view move, the
driver records a ROS clock bound after `observe_pose` returns. It requires a
later sensor acquisition with an `INTEGRATED` O receipt, a higher
`observed_revision`, and a matching snapshot from the same owner before it
counts the view. A bounded receipt history joins the exact owner epoch and
revision even when a newer callback arrives during the snapshot read. The
driver reads at most two full snapshots per view within its view deadline.
The join record includes the sensor and observation IDs,
acquisition stamp, owner epoch, map versions, content digest, and newly
confirmed cell count. A valid integrated view can have zero cell gain.
Missing or stale evidence consumes the existing survey deadline and stops
the survey. The default V2 config retains its existing policy.

`scripts/production/config/entry_survey_surface.json` adds the opt-in
`prefer_surface_views` ranking to that strict V2 policy. The first view uses
the usual unknown-volume ranking. Later views sample active unknown O cells
at or above nearby sensor-observed occupied cells above the floor grid layer.
These are native container grid indices, with `iz=0` at the configured inner
floor; no cargo height or pose is inferred. The selector favors untried
central eyes above the aperture center when their RGB-D or LiDAR prediction
sees those targets from above. If none does, it uses the existing ranking.
`surface_roi` records the measured ROI count, sampled target count and selected
downward-visible count. This ranking never changes the four-attempt limit,
snapshot authority, full-arm unknown guard, native IK or deadlines.

The production build includes the pinned
[`ignition_rendering_vendor`](../vendor/ignition_rendering_vendor/PROVENANCE.md)
core and Ogre1 plugin. It repairs the GPU LiDAR final ray's range/direction
association and texture-coordinate roundoff. Sourcing the production install
selects the paired libraries; readiness checks their actual mapped paths and
hashes. No map cells or sensor endpoints are removed to compensate for the old
renderer. The native plane/obstacle controls qualify this specific mechanism,
not all simulator sensor errors or physical LiDAR accuracy.

## Physical attachment confirmation

The complete-operation profile reserves each cargo attempt before replacement
and injects the native DetachableJoint plugin at most once. The installed
`rigid_attachment_probe` uses typed ignition-transport requests and full world
state to confirm exactly one fixed joint between the current parent/child link
IDs. A service acknowledgement or `attached` topic alone cannot authorize carry.
A timed-out acknowledgement is reconciled within the same deadline; it never
triggers another injection. Unknown outcomes block carry, duplicate replacement,
clear and finalize, including adapter reconstruction in the same run.

Carry replacement plus attachment share 12 seconds within the existing 15-second
client wait. Detach plus physical release replacement share nine seconds within
the existing 12-second release wait. The three-second overhead reserve is an
internal bound, not a measured production latency SLA. Confirmed detach clears
ownership; repeated attachment of the same model remains prohibited. A new run
requires a fresh world and fresh `operation_run_dir`.

`carry_transition.CarryTransitionCoordinator` owns carry/release ordering,
shared deadlines and cached release outcomes; the spawner only supplies ROS
actuator ports and serializes callbacks. Every destructive path, including
restoring collision masks after adapter reconstruction, uses the attachment
owner's persistent replacement guard. Node callbacks must not infer ownership
from an in-memory pending field.

`operation_run_dir/physical_attachment/<model>/` retains reservation identity,
replacement report, native request, baseline/latest state snapshots, native stage
timings, complete helper stdout/stderr and release identity. Missing confirmation
fails closed. The helper is installed by colcon with the package; no manual link
or overlay is needed. These simulator identities never feed planning geometry.

## Selected acquisition diagnostics

`AcquisitionCapture` records the passive view of the selected geometry inputs.
It preserves exact-stamp gaps in `missing_at_acquisition` and records the chosen
RGB file, original acquisition stamp and signed offset in `rgb_association`.
For passive-only audits, `rgb-nearest-15hz-v1` allows a retained RGB within
67 ms inclusive, preferring the earlier frame on equal distance.

In-process event pickup with `--capture-suction-inputs` also requires the
[local Pick record](../../docs/architecture/pickup_recording.md#simulation-capture).
The offline audit takes the exact RGB consumed by segmentation from that
record and checks any exact passive copy against it. The driver manifest
alone cannot establish the final audit result.

Each manifest adds `capture_diagnostics`: frozen monotonic time and
receive sequence, at most 32 topic counter records, and the latest 64 eviction
records with memory/time reasons. This identifies receiver-side observations,
not publisher/transport causes. The retention and byte limits are unchanged.

When an exact missing callback arrives after freeze, `post_freeze.jsonl` records
its topic/stamp and receipt time once. At most 64 pending exact keys are tracked;
inactive capture performs no raw serialization or export. These late records do
not repair the frozen manifest or authorize a pass. Test controls cover eviction,
late callback wiring and bounded RGB association; capture overhead under
live load remains unmeasured.

## Scene geometry

`sim_world.launch.py` spawns the pickup platform using the selected
`scene_tf_config` dimensions. `luggage_gazebo.platform_model.platform_sdf`
copies the stock SDF and sets both visual and collision box sizes and their
bottom-centred poses before passing XML to `ros_gz_sim create -string`.
The stock model is a template, not an independent source of platform height.
Platform-top TF and pickup box spawning use the same scene configuration.

This matters because pickup boxes are static until release: a box spawned
above a shorter stock platform will not settle onto it. Measured top-minus-
support height then includes the air gap. Do not compensate by feeding scene
height or reference box dimensions into perception.

With `pickup_in_process:=true`, the segmenter must use the same workspace,
model and required backend as the separate nodes. Load both node-specific
YAML files before the shared launch overrides. On ROS 2 Humble, putting a
wildcard override first can let the YAML defaults replace the scene centre
and disable the point filter's untracked cloud. The regression in
`test/test_operation_launch.py` checks the parameters that ROS resolves in
both modes.

Behavioural regression: `test/test_platform_model.py` checks visual/collision
top agreement with platform TF at two sizes, invalid dimensions, and the actual
launch action's generated model arguments. Live depth acquisition is still
required to verify measured geometry after changes to simulation assets.

The prior rehearsal starts its launch in a private session and tears down with
`scripts/stop_sim.sh --owned-pgid <launch-pid>`. This mode never searches for a
replacement launch or uses a foreign pidfile. Keep the one-simulation rule;
private teardown scope does not authorize concurrent worlds.

The default `joint_operation.profile.yaml` selects observed, retained whole-chain
planning. `operation_source_refresh_attempts` bounds full suffix recertifications
after a source-change refusal before controller submission; every retry retains
the original action deadline and all O/static-model collision checks. The profile
sets `operation_source_refresh_attempts: 8`; the current diagnostic rationale is
recorded next to that value in the profile. The built-in fallback is two.
These are bounded diagnostic retry settings, not a production latency target.

`joint_operation_sim_driver.py --map-initialization observed-only` is the default
coverage qualification path for the `observer` backend. It preserves the owner's
initial unknown map and accepted sensor evidence, rejects an existing empty
declaration or epoch change, and adds no observation motions. Only the existing
`--views`/`--view-poses` sequence and pickup observation run. Before preparation it
requires a VALID measured map and a coherent full snapshot; unknown cells remain
blocked by the existing preparation consumers. Missing observations are reported
as observation insufficiency. This mode does not establish that those views can
produce a complete plan; that requires the actual preparation gate. Explicit `declared-empty` remains available for controlled legacy use;
`grid_g` is rejected in observed-only mode because its
current launch requires an initial declaration.

The existing default observed-only startup intent may be ranked using a complete
pre-view snapshot when both RGB-D and LiDAR are explicitly integrated. The
immutable initialization context passes that already acquired evidence directly
to the view boundary; it does not cache or refresh map authority. Four fixed
input-derived intents, sparse unknown-cell sampling, calibrated aperture ray
passage and own/public foreground geometry form a bounded prediction. A candidate
must improve floor visibility counts without reducing volume visibility counts.
Otherwise the baseline remains. This is one intent for the existing single native
IK and full-arm guarded action, under the existing IK deadline; it does not
write free cells, add motion or establish observed coverage. See
[`SIMULATION.md`](../../scripts/production/SIMULATION.md) for limits and failure
semantics. Prediction geometry and source binding live in `startup_visibility.py`
and `startup_view_inputs.py`; policy lives in `startup_view_intent.py`.
Finite nonzero optical distortion keeps the baseline because this optional
prediction assumes a pinhole camera. Nonfinite intrinsics or distortion are
corrupt inputs and refuse before native IK or motion, rather than falling back.

For source-change diagnosis, `joint_operation_sim_driver.py --failure-hold-s 25`
retains ten seconds of mapper input clouds, TF, joints and O receipts, then records
a stationary post-refusal window. It only triggers on terminal
source or native-admission refusal, performs no motion or map writes, and bounds RAM to
96MiB and stored CDR blocks to256MiB. `observer_failure/index.jsonl` locates each
independently gzip-compressed message in `cdr.gzblocks`; `summary.json` reports
capture gaps. This instrumented timing is diagnostic, not a latency benchmark.

`--prepick-replans 1` explicitly permits one new complete plan after a terminal,
empty-tool source/native refusal. The driver obtains fresh detection/contact and
O, uses the actual current joints, and requires the same observed instance. It
never retries a carrying or uncertain action and never changes a sealed grasp.
Every original plan, result and preparation trace remains preserved.
Re-observation returns to the existing pickup view with the latest native O
volume temporarily present in MoveIt's scene, using the exact launch-recorded
collision policy. Unknown and occupied voxels remain obstacles. Only generated
O object IDs are removed after acknowledged terminal success; an unresolved
motion retains them. Unrelated static/world objects are never replaced.

Optional pre-pick view recovery has two different time scopes. The configured
recovery allowance persists across the box's views and planning calls; each
individual view Action is bounded by the resolved `operation_execution_budget_s`
that also configures the runtime server. `pickup_view_budget.json` records the
requested allowance, effective action budget and both deadlines. Capping one
action neither renews the box allowance nor changes motion-count/empty-tool gates.

The physical attachment owner keeps one `rigid_attachment_probe --serve` process
for the spawner's lifetime. Each serialized command retains its own deadline,
entity identity and evidence directory; there is still one mutation followed by
read-only reconciliation. Repeated short-lived ignition-transport clients can
reuse a response address while the server retains its old routing association.
The persistent endpoint avoids that reuse between this owner's operations.
Worker exit, timeout, malformed response or explicit refusal is terminal: no
restart/replay, and unresolved cargo ownership stays held. Spawner teardown
closes the worker. `process.json` binds the worker PID and transport log; native
results include response endpoint/identity and per-read transport flags.

Failure-map capture uses `ObserverSnapshotPort.capture_diagnostics`, which can
archive an old but identity-valid lease. Its receipt explicitly reports age and
staleness and contains no planning snapshot. Planning freshness and unknown-space
rules remain enforced by the normal capture API; a diagnostic read cannot renew
or authorize a plan.

### Promoted joint-operation defaults (2026-12-08)

The installed default profile selects canonical cargo/OCC ownership, LiDAR
occupancy (`operation_o_sources: lidar`), builtin_1cm engineering qualification,
and top_fresh termination. RGB-D remains the pickup sensor. `rgbd` and
`rgbd_lidar` are explicit overrides. Occupied cells are not inflated:
`collision_margin_m` and `vertical_collision_margin_m` are 0. A carried box is
masked by the safety envelope plus `operation_payload_mask_padding_m` 0.040 m
on every face; robot self-mask padding is not added to that shell. Spawned
suitcase collision is `meshes/suitcase_shell.stl`, the visual mesh after soft
straps are removed. Planning still uses the safety-envelope cuboid, not that
mesh. Simulation and the driver default to observed-only initialization. This
does not fill unseen cells or manufacture measured support.

Trajectory selection is EIT* v2, seed 1, ordered aperture routing, direct check
off and graph reuse off. Carry and existing observation motions use bounded
OMPL shortcut/TOTG with independent certification and original-plan retention
on failed optimization. Drake/TrajOpt remain explicit experimental selections.
Preparation/execution budgets are 1200 s each; request quotas are 32 positions,
64 native candidates and 32 branch attempts, with 1 GiB session accounting.
Explicit profile/launch overrides and legacy library fallbacks remain available.

User authorization promotes this configuration, not its acceptance verdict:
latest top-tilt repair has offline controls but no new complete single/three-box
run. No capacity, reliability or whole-cycle speed improvement is claimed.

## Default physics step

As approved on 2026-12-08, `worlds/airport_loading.sdf` uses a 0.01 s (10 ms)
physics step and a real-time factor target of 1.0. The default simulation and
calibration launches resolve this installed world. An explicit `world_sdf`
override retains its own physics settings, including historical experiment fixtures.
This setting does not change controller tolerances or planning budgets.
Historical 1/5/10 ms single cycles passed; current multi-box qualification remains
separate. Changing the default does not retrospectively change frozen evidence.

In the LiDAR-only entry ranking, the selector prefers less
joint travel among collision-equivalent views reaching at least 98% of the
highest predicted gain. This trial band lets the shorter of the two close
F2 second-view proposals compete. It has no effect on measured coverage,
motion validity, or the number of permitted attempts.

`entry_survey_grazing.json` trials a 15 degree minimum grazing angle in
the first LiDAR-only view ranking. For each sampled unknown cell, FK gives
the world position of livox_frame. The elevation of that origin above
the cell's horizontal plane must reach the configured angle to earn gain.
The approach uses no prior cargo geometry. Actual surface coverage must
still be measured. Later views, RGB-D fusion, and baseline V2 keep the
ordinary gain. The threshold grants no clearance or support.

For an opt-in single moving LiDAR view, strict V2 with max_views=1 accepts
lidar_sweep_views. Each proposal gives outside distance and lateral shift
as fractions of aperture width, then elevation above centre as a fraction
of height. The optical pose looks toward the opening with inverted roll.
The driver requires a measured initial snapshot and LiDAR as sole source.
These are proposals only. Normal native IK, movement checks, new integration
at arrival and return remain mandatory. The two-view audit remains separate.
For these proposals the ranking clips predicted lines of sight to the current
O grid and rejects rays through measured occupied voxels before the target.
It leaves UNKNOWN unchanged. The trial is configured in
`scripts/production/config/entry_survey_single_sweep.json`.

The single-sweep trial scores the union of visible sampled UNKNOWN keys at
25%, 50%, 75%, and 100% of joint interpolation from the measured seed to each
refined goal. The coarse bound uses the same samples, so an endpoint with
less gain cannot hide a better approach. Each key counts once. Each sample
uses the calibrated sensor FK, aperture, FOV, configured grazing angle, robot
occlusion, and measured OCC sightlines. Ordinary entry ranking is unchanged.

The four samples predict opportunities on one motion. They are not waypoints
or an executable path, and they do not establish visibility on the planned
return. The trial adds one proposal `[0.22, 0, 0.40]` to the existing pool.
`max_views=1`, strict arrival evidence, and the mandatory return remain in
force. The 15 degree grazing angle remains an unvalidated trial setting.
No sensor extrinsic or scan pattern changes.

The selection record includes `path_prediction` with fractions, joint names,
and measured seed. Candidate `predicted_gain` counts the union;
`endpoint_predicted_gain` counts the endpoint; `path_only_predicted_gain`
counts keys visible only in transit. `occluded_by_map` still describes the
endpoint. All counts are predictions over the bounded UNKNOWN sample.
Only new sensor integrations can change the map or establish coverage.

### Snapshot loss during a strict entry view

If a surface or volume page returns `INVALID_OR_EXPIRED_HANDLE`, discard the
entire read. A strict view can spend its remaining second read on a new lease
within the original view deadline. The adapter checks the epoch again and
requires the new snapshot's own post-arrival receipt. It never reissues motion.
Identity, validity and transport errors still abort. A second lost handle
also aborts. The observer's five-second lease is unchanged.
