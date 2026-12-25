# Production build and runtime boundary

For a new whole-operation simulation, follow the [MuJoCo guide](SIMULATION.md)
from [fixture selection](SIMULATION.md#build-and-select-the-installed-fixture)
through teardown and receipt verification. For an existing recording, use
the reader for its original layout. [Policy experiments](POLICY.md) include
both offline replay and separate Newton research tools.

Use the [Orin perception probe](orin_perception_probe.md) to inspect retained
three-box inputs, compare pickup events and count passive DDS traffic.

`postprocess_matrix.py` and `postprocess_budget_sweep.py` share
`postprocess_certification.OfflineTrajectoryCertifier`. It binds replacement
trajectories to the original ordered anchors, records native requests/responses,
and retains `native_busy` after an RPC timeout. Campaign drivers own workload
matrices and must stop a case whose native completion is uncertain.

New outputs use `build/`, `install/`, `log/`. Resolve paths through
`workspace_layout.py`; do not add another task-named top-level install prefix.
Existing frozen installs remain at their recorded paths and require their
recorded runner revision. See [workspace layout](../../docs/architecture/workspace_layout.md).

The production closure also explicitly builds the existing
`deployment_ws/src/elfin_trajectory_executor` on this host's Humble and the bounded
URDF-reader vendor plugin. Neither starts hardware during simulation. No Jazzy
overlay, manual install link or stub executor is required. The separate site
workspace remains independently buildable on its declared distribution.
Disabled executor/camera includes resolve optional packages only when visited.

The builder and install checker compile installed Python in memory: colcon's
copy-only success does not establish Python syntax validity. Install checks also
reject `.pre_current_*` backup prefixes; rollback archives belong outside the
active installation. Native control libraries must match build output bytes.

For new runs use the [resource and timing tools](SIMULATION.md#timing-resources-and-compatibility-tools).
Archived `runtime_metrics.py` traces contain joint states, actual FJT
feedback UUIDs, host timestamps, ROS stamps, process CPU/RSS, GPU samples
and real-time factor. The passive recorder sent no goals or perception
inputs. MuJoCo runs do not start it automatically. MoveIt's ExecuteTrajectory
goal UUID differs from its internal FJT UUID. Associate them only when the
observed execution interval and desired joint path match unambiguously.
Retain both identities and mark ambiguity `not_evaluated`.

The historical balanced workload used `freeze_capacity_workload.py --count 30
--balanced-ids inch20 carryon inch28 standard large --seed 0`, then seeds 1
and 2. The generator set inputs only. Keep the frozen future order private
from the planner.

The offline three-box O diagnosis is `scripts/production/run.sh /usr/bin/python3
scripts/production/diagnose_packing.py --run RUN --output NEW_OUT --archive-dir
NEW_ARCHIVE --result-json NEW_RESULT --render`. It imports kernels only from
this run's verified source archive, requires its effective XY/Z collision policy
from `runtime/launch.json`, and resolves scene/attachment configuration through
the recorded package shares into that archive. Missing inputs yield a named
`not_evaluated` result; today's defaults are never substituted. Recorded release
gaps must agree with the archived kernel. It checks candidate prefixes, pool
cardinality and adopted poses for three successful units, without creating a
ROS node or executing motion. This scoped diagnostic pass is not product
acceptance. All output paths must be fresh and separate from the raw run.

`--render` writes overlays and `render_metadata.json` using each case's actual
map epoch, recorded clearance and measured unassigned driver time. Candidate
replay is geometry evidence; unattempted placements have no native reachability
verdict. The same-grasp floor sweep keeps the recorded enclosure, release gap
and O margins and does not authorize new poses.

New preparation traces retain the existing `timing` rows and add
`timing_interval, scope, stage, begin_monotonic_s, end_monotonic_s, outcome, unit`.
Execution manifests record `monotonic_ns` before serialization and
`written_monotonic_ns` after payload writing. These share the host's monotonic
clock with preparation boundary journals. Union intervals before reporting a
total; duration rows nest and cannot be added across scopes. Execution stage
JSON keeps its ROS timestamp. Historical runs without host boundary timestamps
remain `not_evaluated` for exact wall-time attribution; ROS seconds are not wall
seconds. Capture changes require rebuilding before a new frozen live experiment.

The timing reader selects action codecs by the exact journal boundary name.
`execute_goal` / `execute_result` belong to `ExecuteJointOperationV2`;
`pickup_view_execute_goal` / `pickup_view_execute_result` belong to
`ExecutePickupViewV2` and appear separately under `pickup_view_execution`.
Both keep their original identities, terminals and motion timing. A suffix match
is insufficient: it confuses these distinct CDR protocols. Missing view terminals
remain incomplete evidence, and damaged CDR must fail decoding rather than be
discarded. Rejudging an archive writes new output with a new judge identity; it
does not replace the frozen run or authorize a scored retry.

The measured diagnosis and review gate are in
`docs/status/evidence/o_packing_diagnosis/20261117/REPORT.md` and
`docs/archive/plans/packing_acceptance_202611/O_PACKING_DIAGNOSIS_20261117.md`.

Build from ROS Humble with `scripts/production/build.sh`. It writes the standard
`build/`, `install/` and `log/` directories resolved by
`scripts/production/workspace_layout.py`; the historical `*-production`,
`install-mo` and `install-st09` prefixes are never selected. A prefix that still
holds files from an older build fails the install check, so rebuild into an empty
`install/`. An existing evidence directory refuses overwrite; later rebuilds
use `--evidence docs/status/evidence/<task>/<new-run>`.

Use `scripts/production/run.sh COMMAND [ARGS...]` for all production commands.
It clears inherited Python/library/workspace overlays, sources ROS Humble and
only the named production local setup. It does not authorize robot movement.

Real-cell packing uses `hardware_packing.launch.py operation_run_dir:=/absolute/fresh/path`.
Launch starts services only. An explicit Prepare/Execute request is still
required. The real-cell collision margins remain 0.05 m lateral and vertical.
The [MuJoCo vertical policy](../../src/luggage_planning/config/vertical_adaptive.yaml)
adds zero lateral and vertical expansion to the occupancy geometry and uses
a separate 0.002 m tool/arm planning margin. Use each archive's own launch
receipt for replay, including older 0.02 m lateral / 0 vertical cases.

`hardware_pick.launch.py` and `hardware_pick_driver.py` are isolated pickup/debug
tools. `planning_diagnostics.launch.py model_parameters:=...` is read-only,
against the existing exact O/MoveIt scene. Leave its native-backend option off
when those services already run in production. No G or Livox qualification is
included in this call-route migration.

Verify installation with:

```bash
scripts/production/run.sh python3 scripts/production/check_install.py \
  --output docs/status/evidence/<task>/<new-result>/install.json
scripts/production/run.sh ros2 launch luggage_planning hardware_pick.launch.py --show-args
scripts/production/run.sh ros2 launch luggage_planning joint_operation_prepare.launch.py --show-args
```

The checker imports actual modules, verifies resolved origins and source bytes,
checks executable installation and package resources. A passing installation
check is not a map/model/trajectory or whole-cycle qualification. Current default
flow convergence is tracked in
`docs/plans/PRODUCTION_PLACEMENT_CONVERGENCE_G3_20261112.md`.

Planning module ownership and actual route entries are indexed in
`src/luggage_planning/README.md`. After a successful stable-source build, the
builder removes only the obsolete Python modules explicitly mapped in
`src/luggage_planning/config/python_module_layout.json`. It first requires every
replacement source and installed file to exist. The checker imports all relocated
modules and requires their old paths to be unimportable; stale installed files
cannot silently preserve an obsolete route implementation.

## MuJoCo simulation and readiness

[Rehearsal](SIMULATION.md#readiness-without-motion) checks one headless
MuJoCo startup on domain 88 with `ROS_LOCALHOST_ONLY=1`. It never requests
motion or retries. Require `STARTUP_READY`, a matching sealed `ready` pass,
driver `READY_ONLY` and clean teardown before reusing the slot. Preserve
failed attempts. Follow the [owner and stop rules](SIMULATION.md#one-owner-and-one-clock).

Only `simulation.py` with explicit `--start` authorizes simulated motion.
A [bounded operation](SIMULATION.md#bounded-operations) defaults to one
measured pickup. The [uncapped research trial](SIMULATION.md#operational-saturation)
uses pickup truth. It retains the next Prepare refusal as `INCOMPLETE`.
Only the independent sealed verdict can establish operational saturation.
Neither mode grants hardware authorization.

The [observed profile](config/observed_cpp_vertical.yaml) uses the LiDAR
observer for occupancy and RGB-D for measured pickup. The camera publishes
reliable color. Inspect `operation_profile.json`, `operation/launch.json`,
`operation/driver/manifest.json` and the [sealed world receipt](SIMULATION.md#check-a-completed-simulation).
Use the [historical readers](SIMULATION.md#historical-evidence-and-offline-readers)
for other engine identities.

### Archived mixed-sensor snapshots

Earlier runners recorded the requested map owner and observation sources
alongside their resolved settings. Mixed snapshots included raw Livox,
unmasked and masked LiDAR and optical-point topics. Check that both
modalities supplied accepted observations. The 512 MiB cache covered a
traffic-dependent interval. Use per-cloud self-mask and LiDAR preprocessing
status to distinguish upstream refusal, missing acquisition-time TF and
unresolved payload barriers. Recorder ordering alone cannot establish a TF
arrival race.

## Recheck selected pickup inputs

Use the following offline audit for recordings with the historical
`driver/manifest.json` and `suction_inputs/` layout. The old capture stored
the detector's consumed acquisition transform, selected instance, generation,
stamp and original depth bytes. It added no observation or motion. Keep any
incomplete capture separate from the operation's Action result. A startup
with no selected pickup is `NOT_EVALUATED`. Capture overhead precludes a
timing claim. Current measured MuJoCo runs keep pickup evidence in `pickup/`
and use the [world audit](SIMULATION.md#check-a-completed-simulation).

The driver identifies selected inputs by instance, generation and acquisition
stamp. Count each selection once. Malformed, duplicate or orphan records fail
the audit. The optional `post_freeze.jsonl` and receiver counters help diagnose
late arrivals. They cannot repair a frozen selection.

- **In-process event pickup.** The audit requires an exact local decision
  record under `pickup_records/`. The driver manifest retains any missing
  passive RGB. Local RGB must match any exact passive copy. Neither a nearby
  frame nor a later callback can replace a missing local record.
- **Passive-only capture.** The default `rgb-nearest-15hz-v1` policy accepts
  the nearest retained RGB within 67 ms of the selected stamp, inclusive.
  Ties use the earlier frame. This RGB is context. The audit records the
  original stamp and signed offset. Use `--rgb-policy exact` to require
  exact RGB in this path.

Both paths require the selected depth, masks and cloud. See the
[validation rules](../../docs/architecture/validation.md#preserve-identity-and-limit-retesting)
and [history required for full detection replay](../../docs/architecture/pickup_recording.md#replaying-measurements-across-frames).

Re-audit an existing local Pick run from the matching workspace root.
`run.sh` loads that workspace's installed packages. A checkout alone does
not update them. Set `RUN` to the archived run directory and `NEW_RESULT`
to an unused JSON path. Keep the original verdict unchanged.

```bash
source scripts/setup/env.sh
scripts/production/run.sh /usr/bin/python3 -c 'from luggage_perception.pickup_evidence import PickupEvidence; import luggage_perception.pickup_evidence_store' &&
  scripts/production/run.sh /usr/bin/python3 scripts/production/suction_input_evidence.py "$RUN" --output "$NEW_RESULT"
```

If the import fails, restore the run's matching installation or build the
matching source in a clean workspace and run `check_install.py` before retrying.
A missing module prevents the audit from checking the archived frames.

Exit 0 means COMPLETE or explicitly NOT_EVALUATED; exit 1 is INCOMPLETE, exit 2
is an invocation/output error. Historical campaign verdicts remain unchanged.
Exact input slots are selected when planning successfully retains a frozen
observation or reads an explicitly named pickup view. A post-view acquisition
is therefore preserved even if subsequent association refuses. Read-only
detection checks do not spend slots. Bound view checks and repeated retention
checks deduplicate the same acquisition. Missing exact staged inputs stay
missing. The earlier capture included raw selected windows on explicitly
started observed cycles, including single-box runs. The audit checks the
selected-domain receipts even when a window directory is absent.

### Archived depth-dropout evidence

The Gazebo depth adapter used the frozen `simulation_depth_dropout_v1`
configuration. Check its model hash and scene revision against the original
launch. Preserve the reference observation and input SHA256, world and
optical frames, unit `reference_axis_world`, `pitch_pixels`,
`square_side_pixels` and `active_axis_cone_rad`. These experiment parameters
carry no hardware calibration claim.

Inside the optical-axis cone the adapter set periodic pixel squares to
unknown depth 0. Outside it, rendered depth passed unchanged. Optical roll
alone could not clear the cone. On a timeout or overflow waiting for exact
stamped TF, the adapter forwarded the original frame and recorded why no
fault was injected. The bounded `depth_dropout/` ring pinned the original
and output frames selected by suction capture and flushed its summary at
teardown. A missing or truncated selection makes the diagnostic incomplete.
Keep the operation result unchanged. The capture cannot establish latency.
The caller counted any recovery allowance once per box and retained the
producer's planning and recovery deadlines.

The fault capture included same-stamp ambiguity records under
`detector_inputs/`. The bounded sensor bag held semantic masks, detections,
tracked and untracked cargo clouds, color intrinsics and segmenter statistics.
Anomaly receipts pinned exact depth pairs without selecting a grasp. Up to
four marked unselected tail frames could survive teardown. All roles shared
sixteen payload slots of at most 2 MiB each, a 31 MiB trace limit and a
64 MiB total including metadata. Keep missing anomaly inputs explicit.
Never substitute a tail frame or nearest image. Exclude failed or invalid
domain diagnostics from selected-pick inventories.

## Measured pickup and workspace

Selected pickup camera inputs are retained with the task's frozen observation,
inside its existing record/byte/lifetime bounds. View preparation forwards the
exact frozen binding to the read-only evidence service; rolling-frame pressure
cannot replace its images. Retention responses expose camera availability and
retained bytes. Missing camera inputs leave ordinary quality checks usable;
bound view reads refuse without a latest-frame fallback. Generated services and
all consumers must be rebuilt together after this interface change.

The MuJoCo segmenter reads pickup workspace center, half extents, top-plane Z
and world frame from the selected `scene_tf_config` platform. These override the
historical semantic YAML region; confidence and workspace margin stay unchanged.
The existing plane predicate requires a horizontal platform. With the platform
disabled, its acceptance predicate is disabled. This uses known static scene
geometry, not box geometry or planned occupancy; hardware entry is unaffected.

## Archived reference and startup evidence

### Physical reference pose transport

For archived Gazebo reference captures, [accept_simulation.py](accept_simulation.py)
calls the read-only [reference audit](historical_reference.py).
The earlier `physics_reference.py` held one persistent `ign topic -e` pose
subscriber. `reference_pose_stream.py` retained bounded complete messages.
Each periodic or phase sample required a new frame. Subscriber failure
was terminal. The 16 MiB frame and 1 MiB stderr bounds limited capture
resources. Preserve exit, PID, sequence, raw stderr, partial tail and latest
frame. The original
`reference_capture_audit.py` checked hashes and independently parsed each
sampled Pose_V. An unexpected exit, malformed or unfinished sample, stale
stream or resource limit makes capture incomplete. Earlier one-shot records
retain their exit-code semantics, including rejection of a crashed producer
with nonempty stdout.

### Startup capture prehistory

For a historical `sensor_window/*.db3` capture, set `RUN` to the original
run directory, `LATEST_SIM_NS` to the recorded admission clock in integer
nanoseconds and `NEW_RESULT` to an unused JSON path outside the run.
Replay the recorded-byte guard in the matching installation.

```bash
scripts/production/run.sh /usr/bin/python3 scripts/production/capture_readiness.py \
  --run "$RUN" --latest-sim-ns "$LATEST_SIM_NS" --output "$NEW_RESULT"
```

The guard required the newest contiguous 16 seconds on all five failure-window
topics, gaps at most 1 second and a fresh final stamp. Warmup advanced the
window past early gaps. Check each topic's suffix and discarded-prefix
count. Missing, short, stale, future or persistently gapped data refused
admission. Preserve final per-topic subscription coverage and any diagnostic
snapshot requested after early failure with the 15-second cleanup allowance.
A successful diagnostic cannot admit a failed startup. Current MuJoCo
[failure windows](SIMULATION.md#storage-and-failure-windows) have separate
triggers and retention limits.

## Frozen connection replay inputs

`connection_replay_inputs.py --evidence NEW_DIRECTORY` accepts three explicit
source options. `--runs` reads native preparation queries; `--postplace-runs`
derives joint-center benchmarks from recorded MoveGroup goals and preserves
their original tolerances and action bytes. `--exploration-runs` reads original
native post-release view queries from closed execution captures, preserving
their RPC identities and exact request/response bytes. These view queries are
separate from the MoveGroup return to pickup.

Exploration captures must be finished, complete and free of missing inputs or
residual processes. Missing pairs, corrupt bytes, inconsistent identities and
loaded/diff scenes refuse rather than supply defaults. Each recorded native
RPC owns only its original query allowance; the parent execution budget is
provenance, not an additional planning allowance. An unloaded-only corpus can
be captured correctly while the full align/carry/unloaded workload remains
incomplete. Adding inputs creates a new corpus; it does not amend a completed
experiment or establish a performance result without replay.

Focused provenance controls use the installed environment and disable unrelated
pytest plugin autoloading:

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 scripts/production/run.sh /usr/bin/python3 -m pytest --noconftest -q \
  scripts/production/test_connection_exploration_inputs.py \
  scripts/production/test_connection_replay_inputs.py
```


`preparation_backend_replay.py --search-mode batched` overrides only the internal
search organization of the frozen measured fixture, recording the effective
profile and its digest. Omitting it retains the fixture's original mode. Native
backend, ordered/soft routing, seed, repair and direct-check settings remain
explicit independent inputs. The six-hour batch experiment compares a frozen old
install against the new install; the old same-artifact campaign judge is therefore
not its acceptance gate. No P95 or broad reliability claim follows from three
cases and one seed.

Fresh worktrees omit ignored semantic assets. For simulation, build with
`build.sh --semantic-assets-source /absolute/source/luggage_perception --evidence NEW`.
This explicit option links the existing CLIP package/dependencies/checkpoint and
YOLO-World checkpoint read-only, refuses conflicting destinations, and records
content hashes in the build receipt. No download or source-tree fallback occurs.
`check_install.py` now refuses missing/empty required installed assets before a
world starts. Its asset check proves deployment presence, not neural inference.

Canonical cargo experiments use `canonical_preparation_inputs.py` to freeze
measured attachment / final world authorities for the three historical
preparation fixtures. `preparation_backend_replay.py --search-mode canonical
--cargo-inputs FILE` requires that explicit derived file. Original sensor pages,
physical boxes and journals remain unchanged; the derived composition is
reported separately and never represented as a historical observer response.
Missing measurements, changed configuration bytes, scene shape mismatch or
incomplete cargo coverage refuse the fixture. Other modes require the original
inputs without derived authorities. These comparisons measure the combined
geometry/support/scheduling intervention, not a single-factor speedup.

`canonical_geometry_replay.py` checks the frozen 4,032-cell old-free failure;
`canonical_candidate_replay.py` closes the original 227-binding ledger and
replays actual-layer credit eligibility for the 18 unattempted upper bindings.
The latter is a controlled grant test, not evidence that those bindings have
valid motion. Run these through `run.sh` after the installed source check.
Cargo constraints do not create observed support. A real settled-envelope
reduction additionally requires source-bound spatial calibration and the
independent removed-volume proof; temporal free evidence alone is insufficient.

`canonical_geometry_campaign.py` freezes exactly six seed-0 preparation cells
before launching three workers. Each case compares `batched` and `canonical` on
the same two physical cores (all SMT siblings), with A/C, C/A, A/C order. Both
use EIT*, ordered aperture routing, identical direct-check/repair settings and
1200-second requests. The current clean build and installed check are mandatory;
private per-unit caches and fresh native processes prevent experience transfer.
The coordinator preserves failed/incomplete units and names unstarted units.
Keep its offline disk reserve separate from the [MuJoCo storage limits](SIMULATION.md#storage-and-failure-windows).
The 148 GiB entry gate belonged to earlier simulation campaigns. Judge
placement quality with the retained layout policy and score.

## Site preview and recorded packing sessions

Use the installed Humble environment. The default H4 command reads one H2
handoff, shows the recorded operator, control status, map identity, current
arrival and next check, and exits. All three commands are offline. They never
issue motion, sign a confirmation, or resume an earlier plan.

```bash
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_site_session.py "$RECORDING/1/handoff"
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_site_session.py --recording "$RECORDING" --out "$NEW_EXPORT"
scripts/production/run.sh /usr/bin/python3 scripts/production/packing_site_session.py --inspect "$NEW_EXPORT"
```

The input contains a session.json with the H2 owner, operator, session, epoch,
scene, geometry and calibration identities, a process instance_id and the
recorded box_count. Numbered directories start at 1 for new arrivals. Each
contains a verified H2 handoff/ and a post-release C1 after/ whose case_id is
the request ID and tick is the new arrival index. The effects.json binds the
box, plan, receipt, map, joints, measured world release and settled poses,
support, old-box review and return. Keep independent scans, layout references
and physical measurements under a separate reference/ directory. The offline
export preserves those files without supplying them to planning.

events.jsonl uses H3 event names and data, per-event stamp_ns in the source
clock, instance_id, session_id and owner_id. The existing H2 operator control
fields are checked again on a distinct recorded Confirmed event between
Prepared and Executed. This event must name ExecuteJointOperationV2 and bind
the handoff digest, new challenge, plan, request, arrival, observation, map
and expiry. Executed must record the matching dispatch and dispatch_ns.
The H2 preview challenge cannot substitute for this event. The operator ID
is checked against the archived handoff. Authenticating a live operator and
checking the live owner remain the responsibility of the site controls.
See test_packing_site_session.py for a synthetic two-box recording.

Each successful receipt persists its numbered result.json and before/ C1
snapshot. A failed export retains the recording and completed prefix. Only
a complete session with a verified final index.json is replayable. Use a
fresh output directory for every export. Optional research measurements
are reported under the N3 criteria separately from the site verdict. Missing
measurements stay unevaluated. Replay covers the recorded H3 events only.
