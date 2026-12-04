# Production build and runtime boundary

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

`runtime_metrics.py` passively records all received joint states, actual FJT
feedback UUIDs, host timestamps, ROS stamps, process CPU/RSS, GPU samples and
real-time factor. `simulation.py` starts it before readiness and audits it after
teardown. It sends no goal and feeds no perception or map data. MoveIt's
ExecuteTrajectory goal UUID and its internally created FJT UUID are different:
associate them only with an unambiguous observed execution interval and matching
desired joint path, retaining both identities; ambiguity is not_evaluated.

For the approved balanced workload use `freeze_capacity_workload.py --count 30
--balanced-ids inch20 carryon inch28 standard large --seed 0` (then seeds1,2).
This changes generator inputs only. Frozen future order is not planner input.

The offline three-box O diagnosis is `scripts/production/run.sh python3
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

Build from ROS Humble with `scripts/production/build.sh`. The current master
layout writes `build/`, `install/` and `log/` through
[workspace_layout.md](../../docs/architecture/workspace_layout.md).
`build-production/`, `install-production/` and `log-production/` are historical
prefixes, not the new default. An existing evidence directory refuses overwrite;
later rebuilds use `--evidence docs/status/evidence/<task>/<new-run>`.

Use `scripts/production/run.sh COMMAND [ARGS...]` for all production commands.
It clears inherited Python/library/workspace overlays, sources ROS Humble and
only the named production local setup. It does not authorize robot movement.

Packing uses `hardware_packing.launch.py operation_run_dir:=/absolute/fresh/path`
on the real cell and the default joint-operation simulation profile. Launch
starts services only; an explicit Prepare/Execute request is still required.
The real-cell entry retains the existing hardware collision-policy defaults
(0.05 m lateral/vertical); the measured simulation profile explicitly uses
0.02 m lateral/0 vertical. This interface refactor does not tune those values.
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
`docs/archive/plans/production_route_202611/PRODUCTION_PLACEMENT_CONVERGENCE_G3_20261112.md`.

Planning module ownership and actual route entries are indexed in
`src/luggage_planning/README.md`. After a successful stable-source build, the
builder removes only the obsolete Python modules explicitly mapped in
`src/luggage_planning/config/python_module_layout.json`. It first requires every
replacement source and installed file to exist. The checker imports all relocated
modules and requires their old paths to be unimportable; stale installed files
cannot silently preserve an obsolete route implementation.

For installed-route startup rehearsal with a wall-clock budget, use
`rehearsal.py` as documented in [SIMULATION.md](SIMULATION.md). It invokes the
same one-shot runner without motion and retains every failed startup.

`simulation.py --occupancy-backend observer|grid_g` selects the map owner.
Optional `--observation-sources rgbd|rgbd_lidar` forwards the existing
`operation_o_sources` launch setting for either owner. Omission preserves the
installed profile's choice. The run manifest records the requested override and
the actual resolved source selection. In mixed mode its existing bounded sensor
snapshot also includes raw Livox, unmasked/masked LiDAR and optical-point topics.
Topic selection alone does not qualify sensor integration: a mixed-sensor run
must retain accepted measured observations from both modalities. The snapshot
cache remains 512 MiB, so its retained time window depends on actual traffic.
The capture includes the self-mask node's existing per-cloud status and, in
mixed mode, the LiDAR preprocessing status. These distinguish upstream refusal,
missing acquisition-time TF and unresolved payload barriers when a point-cloud
output disappears. Recorder ordering can suggest a TF arrival race; the actual
node status is needed before attributing a missing output to that cause.

For a simulation diagnostic that needs exact suction-input replay, add
`--capture-suction-inputs` to `simulation.py`. This enables the detector's existing
bounded input capture under that run's `suction_inputs/`; it records the actual
consumed acquisition transform instead of reconstructing it from a truncated TF
window. It adds no observation or motion. At teardown the runner audits selected
instance/generation/stamp and original depth bytes. Missing or mismatched selected
inputs make the diagnostic capture incomplete; an operation's own Action result
remains separately retained. Startup without a selected pickup is
`NOT_EVALUATED`. This optional capture has overhead and is not a timing benchmark.

The driver's selected-domain receipts define unique instance/generation/stamp
identities for this audit. An incomplete acquisition contributes one failed
selection, not another selected case; malformed, duplicate or orphan evidence
still fails closed. The independent consumed-input case never replaces a missing
raw acquisition. Receiver freeze/eviction counters and optional
`post_freeze.jsonl` provide diagnostics. The receipt also lists all retained RGB
timestamps, including future frames outside the allowed association window.
Each acquisition stream has its own ordered callback group, so unrelated
service/domain callbacks do not block its bounded sensor queue; this does not
guarantee delivery by the best-effort transport. RGB context alone may use the nearest
retained frame within inclusive67ms under `rgb-nearest-15hz-v1`; ties prefer the
earlier frame. The audit verifies the saved RGB bytes, original timestamp and
optical frame, and records its signed offset. Depth/mask/cloud acquisition and
consumed depth parity remain exact. Associated RGB is not proof of the precise
RGB consumed by segmentation. No timestamp is rewritten or callback awaited.
Offline re-audit writes a new result and refuses an existing output:
`scripts/production/run.sh python3 scripts/production/suction_input_evidence.py RUN --output NEW.json`.
Use `--rgb-policy exact` to audit the former exact-RGB policy. A new-policy audit
of an old run is a separate result; it never rewrites that run's frozen verdict.
Exit 0 means COMPLETE or explicitly NOT_EVALUATED; exit 1 is INCOMPLETE, exit 2
is an invocation/output error. Historical campaign verdicts remain unchanged.
Exact input slots are selected when planning successfully retains a frozen
observation or reads an explicitly named pickup view. A post-view acquisition
is therefore preserved even if subsequent association refuses. Read-only
detection checks do not spend slots;bound view checks deduplicate their stamp.
Repeated retention checks deduplicate the same acquisition; missing exact staged
inputs are recorded without choosing another frame or changing the operation.
Raw selected windows are recorded for every explicitly started observed cycle,
including single-box runs. The audit also reads actual selected-domain receipts:
a missing window is incomplete evidence even if no window directory exists.

For an explicit simulated sensor-loss experiment, add `--depth-dropout-fixture
CONFIG.json` together with `--start --capture-suction-inputs`. The runner freezes
the exact configuration, checks its model hash and scene revision against the
actual launch, and binds only the Gazebo depth adapter. Configuration schema
`simulation_depth_dropout_v1` requires model/scene identities, reference
observation and input SHA256, world/optical frames, unit `reference_axis_world`,
`pitch_pixels`, `square_side_pixels` and `active_axis_cone_rad`. These are experiment
parameters, with no production defaults or hardware calibration claim.

Within that optical-axis cone the adapter changes only periodic pixel squares
to unknown depth0. Outside it, actual rendered depth passes unchanged; optical
roll alone cannot clear the cone. Exact stamped TF is required. Its bounded
nonblocking TF wait forwards the original frame on timeout/overflow and records
why no fault was injected. `depth_dropout/` owns a bounded original/output ring,
pins exact frames selected by suction capture, and flushes its summary on owned
teardown. Missing/truncated selected evidence makes the diagnostic incomplete;
it does not rewrite operation results. With the flag absent the normal callback
has no fixture TF subscription, timer or queue. This capture is not a latency
benchmark. The diagnostic caller includes any explicitly enabled recovery time
budget once per box; producer planning and recovery deadlines remain unchanged.

The explicit depth-fault mode also enables the detector's existing same-stamp
ambiguity capture under `detector_inputs/` and records semantic masks, detections
and tracked/untracked cargo clouds, color intrinsics and segmenter decision
statistics in the bounded sensor bag. Its anomaly receipts pin exact
original/output depth without selecting a grasp. Up to four unselected tail
frames survive teardown; they are marked as such and cannot stand in for an
actual selected acquisition. All saved frame roles share sixteen payload slots
of at most2MiB;trace is limited to31MiB,leaving metadata within64MiB retained.
Missing exact anomaly inputs are explicit;no nearest image is substituted.
Failure/invalid domain diagnostics are excluded from selected-pick inventories.
These additions affect only explicitly enabled diagnostic capture.

Selected pickup camera inputs are retained with the task's frozen observation,
inside its existing record/byte/lifetime bounds. View preparation forwards the
exact frozen binding to the read-only evidence service; rolling-frame pressure
cannot replace its images. Retention responses expose camera availability and
retained bytes. Missing camera inputs leave ordinary quality checks usable;
bound view reads refuse without a latest-frame fallback. Generated services and
all consumers must be rebuilt together after this interface change.

The Gazebo segmenter reads pickup workspace center, half extents, top-plane Z
and world frame from the selected `scene_tf_config` platform. These override the
historical semantic YAML region; confidence and workspace margin stay unchanged.
The existing plane predicate requires a horizontal platform. With the platform
disabled, its acceptance predicate is disabled. This uses known static scene
geometry, not box geometry or planned occupancy; hardware entry is unaffected.
