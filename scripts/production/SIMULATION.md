# Complete-operation simulation entry

## Stack14 private preload cases

`--stack14-case A|B|C|D|E|F|G` selects a private preloaded SDF before the
observed-only V2 survey. The cases contain 0, 1, 4, 12, 12, 12, and 10 old boxes.
Stack14 builds OCC exclusively from Mid-360 LiDAR. The runner checks the
resolved source before launch and rejects `rgbd` or `rgbd_lidar`. Select
`--observation-sources lidar` or use the installed LiDAR profile. RGB-D
remains available for pickup perception. Verify that the launch reports
`integrated_sensors=["lidar"]` and `observer_depth.adapter_started=0`,
and that every integrated sensor receipt comes from Livox.

E shifts the three columns by +8, -6, and +5 mm, respectively, at every row.
F changes the top layer heights and shifts its boxes laterally.
G removes only `Base_12` (top middle) and `Base_11` (top right) from D in the
front view. It keeps `Base_06` and all other remaining boxes unchanged.
`--stack14-dynamic` opts into freely
moving old boxes; the static and dynamic variants use the same uniform-box
mass, inertia, collision dimensions, and friction. Dynamic contact stability
requires a separate live check.

The normalized fixture in `config/stack14_fixture.json` pins source Git blob
`33639451166b256158584b06990652110aa5d6d0` from
`research/shiki/experiments/s20_online_mixed8_20261024/straight_place/stack14_layout.json`
at revision `28843dac918c8dd3ca02a59aa520b59290947ed1`. It contains only
preloaded box IDs, dimensions and positions. All selectors pin its SHA-256.
Stack14 positions measure X depth inward from the active aperture plane.
The aperture must have coplanar corners on negative X and point inward along +X.
The runner verifies the active hull, box support and non-overlap, freezes a
content-addressed world, and records its digest. Neither the fixture nor a
layer or target hint is passed to the operation driver. One or two measured
box jobs use `--box-count 1|2`; `--entry-survey-only` stops before a job.

Example, using fresh paths and an installed profile/build receipt:

```bash
source scripts/setup/env.sh
scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py \
  --evidence /absolute/fresh/stack14-d --semantic-deps /absolute/frozen/semantic-deps \
  --build-receipt /absolute/build/receipt.json --start \
  --map-initialization observed-only --occupancy-backend observer \
  --entry-survey-config scripts/production/config/entry_survey_v2.json \
  --observation-sources lidar --capture-suction-inputs --capture-physics \
  --stack14-case D --box-count 2
```

### Two-view moving LiDAR survey

For an opt-in simulation run, set `runtime.operation_lidar_require_settled`
to `false` in a copy of the full joint-operation profile. Keep
`runtime.operation_o_sources` set to `lidar`. Freeze the profile and use it
for both rehearsal and capture. The following command uses surface ranking with at most two views, a fresh integration after each
arrival, and a return to the starting observation pose.
When surface ranking finds eligible central views with downward visibility,
a LiDAR-only follow-up ranks them by total predicted visible targets, then
downward targets, shorter joint travel and pool order. Only integrated
observations establish coverage.

```bash
scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py \
  --evidence "$E/stack14-g-two-views" --semantic-deps "$SEM" \
  --build-receipt "$BUILD" --profile-config "$PROFILE" --start \
  --map-initialization observed-only --occupancy-backend observer \
  --stack14-case G --entry-survey-only --observation-sources lidar \
  --entry-survey-config scripts/production/config/entry_survey_two_views.json
```

Verify `operation_lidar_require_settled` resolves to false in
`runtime/launch.json`. Check each view against the Livox receipts and
timestamped arm TF. Use only the current post-return surface and volume
for placement. The survey can finish with unknown cells. It grants no
motion authority. The simulator supplies frame timestamps only.

Current production builds include the bounded URDF reader described in
`src/vendor/gz_ros2_control/PROVENANCE.md`. Typed read attempts, response timeouts
and terminal outcomes are logged; a30s overall read deadline cannot leave
Configure waiting forever. A historical matching log signature alone still
does not identify why a particular DDS request/reply failed.

The runner now retains a passive `metrics/trace.jsonl.gz` plus summary: original
joint winding, FJT feedback UUID/desired/actual/error, host monotonic and sensor
stamps, process resources and sampled simulated time. Collector failure or a
storage budget stop makes capture incomplete. The driver preserves its failure
window separately from the runner's end-of-run snapshot, including raw RGB-D;
the pre-trigger memory cap is512MiB and its summary reports actual coverage and
memory evictions. Selected acquisitions remain durable outside either ring.

Prepare campaign-level summaries, helper scripts and log files before starting
a collector. While a run is active, write new artifacts only inside that run or
outside its campaign parent. `CampaignStorage` freezes closed siblings once;
creating even a small new sibling file triggers `CONCURRENT_CAMPAIGN_WRITER`.
Do not disable that guard or recursively rescan history to work around it.
A pre-product interruption must retain its incomplete-capture receipt and prove
zero presented boxes before using the startup-repair protocol.

Use Gazebo Fortress with the existing full S20, camera, suction panel, ULD meshes
and controller. This is the integration baseline environment; sim success does
not establish hardware contact/uncertainty performance. Sim vacuum uses measured
planning attachment and a separate Gazebo kinematic-follow physics adapter.

Build with `scripts/production/build.sh --evidence <fresh-build-folder>` and use
only `scripts/production/run.sh`, which sources this workspace’s standard
`install/`. The legacy rehearsal shell wrapper is not this entry. Check installed hashes with `check_install.py`.

The build also selects `src/vendor/ignition_rendering_vendor` and
`src/vendor/ignition_sensors_vendor`. Their pinned local sources build the paired
Fortress rendering core/Ogre1 plugin and GPU lidar publisher offline; colcon
installs the required libraries, resources and environment hooks. Runtime
metrics retain actual mapped library hashes (under the historical
`loaded_control_libraries` evidence key). Readiness requires both renderer
libraries and the indexed-angle GPU lidar publisher from this install, rejecting
distro fallback or mismatched bytes.
A successful build or a plugin search-path setting alone is insufficient.

For one empty-ULD entry survey, supply
`--map-initialization observed-only --entry-survey-config scripts/production/config/entry_survey_v1.json`.
This is an explicit new policy; historical configs retain their original behavior.
The runner freezes exact config bytes and adds its600s diagnostic allowance once
per session, not per box. An explicit `--driver-timeout-s` remains the outer cap.
Recovery configs must set `max_container_view_jobs: 0`; explicit initial
`--view-poses` cannot be combined with the survey's owned proposal pool.
The entry-only sampler ranks 27 geometry-derived outside-aperture proposals;
at most four selected view attempts share the same600s deadline. It samples
remaining unknown cells for prediction; only complete native captures establish
coverage. Neither proposal expansion nor prediction grants motion permission.

For the first **unscored survey-only** experiment, also pass `--start
--entry-survey-only` under a fresh build/freeze and the normal sim ownership and
capture gates. This authorizes observation motion and return only, with zero
spawn/Prepare/product units. Success is `ENTRY_SURVEY_COMPLETE`, never
`FULL_CYCLE_PASS`. Each whole-volume coverage result, source identity, remaining
unknown keys, selected intent, actual gain and elapsed time is retained in the
driver's indexed `entry_survey.json` records alongside existing request CDR.
Only zero unconfirmed active cells passes. Known obstacles still require route
planning; missing authority or sensor blind areas stop loading without declaring
unknown free. A valid independent P2 record can be supplied using the existing
`verified-empty` mode. After a survey-only pass, legal native carry evidence is
still required before issuing a new product evaluation contract.

For a campaign whose wall allowance is independent of its box cap, pass
`--driver-timeout-s <seconds>` to `simulation.py --start`. The runner records the
actual client allowance and gives the reference collector the same allowance plus
its existing60s flush headroom. Readiness and per-box preparation budgets stay
unchanged; omitting the option retains the existing count-scaled default.

Select explicitly:

```bash
scripts/production/run.sh ros2 launch luggage_gazebo sim_world.launch.py \
  profile_config:=/home/adamliao/work/elfin_humble_ws/install/luggage_gazebo/share/luggage_gazebo/config/joint_operation.profile.yaml \
  operation_run_dir:=/absolute/fresh/run \
  semantic_pydeps_dir:=/absolute/frozen/semantic/dependencies
```

Set ROS_DOMAIN_ID=7 before launching. Check exclusive sim ownership and follow
`.cursor/rules/sim-lifecycle.mdc`; own the launch process group and tear it down
with `scripts/stop_sim.sh --owned-pgid <pgid> --pidfile <pidfile>` after each run.
The frozen dependency prefix requires a DEPLOYED.json inventory; the legacy
self-referential pydeps-frozen symlink is not a valid dependency installation.

Before starting nodes, `simulation.py` freezes the effective profile and checks
its selected evidence consumer. A started `lidar`/`rgbd_lidar` workload using
`declared-empty` initialization refuses with
`LIDAR_EVIDENCE_REQUIRES_OBSERVED_OR_VERIFIED_MAP`: the existing measured-LiDAR
judge rejects legacy declarations. Profile selection and the explicit sensor
override use the same resolver as launch. This check does not change the map or
weaken that judge. A startup-only rehearsal has no map consumer and therefore
does not establish compatibility of a later started workload.

The same offline check is callable through `capture_contract.py --input JSON
--output NEW_JSON`; input fields are `profile`, optional `observation_sources`,
`map_initialization`, and boolean `start`. A PASS covers input compatibility
only. Observed/verified inputs still need their existing geometry, acquisition,
native-consumer and final capture audits. Preserve failed run verdicts; changing
initialization requires a separately frozen workload, not a scored retry.

The grouped profile selects `planning_pipeline=joint_operation`. It starts one
mapper using `occupancy_backend=observer|grid_g` (default observer), observed depth-to-optical-rays adapter, dynamic suction
support export, common ComputePlacement, prepare, native endpoint/connection/
certification services, full-model MoveIt and bound six-leg execution. Old
SelectPlacePath and the automatic startup FJT hold are disabled. All model readers
consume identical expanded URDF/SRDF bytes; launch.json records model and map-owner
identity. The old frame_runtime switch belongs to the legacy peer graph and must
remain false here; complete-operation typed identity is bound independently.

For an experiment that requires atlas proposals, set
`operation_atlas_mode:=required` in its frozen launch/profile. Launch preflight
uses the real qualification loader. Driver readiness additionally reads the
prepare node's read-only `atlas_activation_status`, checking current raw model,
artifact and actual router/hints wiring before any observed cycle. Default
`optional` explicitly records an online-only fallback; `disabled` skips loading.
Relocatable v2 qualification never changes the raw model hash used by execution.

To select G, add `occupancy_backend:=grid_g` to the launch command, or pass
`--occupancy-backend grid_g` to `scripts/production/simulation.py`. Exactly one
map owner starts. `cargo_map_resolution_m` remains the shared launch resolution
knob; the grouped profile sets0.02m. The existing `operation_o_sources` knob
selects RGB-D or RGB-D/LiDAR inputs for either owner. G waits for the driver's
explicit-start empty declaration before integrating observations, so startup
does not depend on beating the first cloud. Reset permits measured rebuilding
and does not repeat the declaration. G selection is wired; full-model three-box
qualification is a separate run and must not be inferred from component tests.

Launch performs no authorized cycle. Readiness-only client:

```bash
scripts/production/run.sh ros2 run luggage_gazebo joint_operation_sim_driver.py \
  --run-dir /absolute/fresh/run --evidence /absolute/fresh/run/readiness
```

Explicit simulation operator start:

```bash
scripts/production/run.sh ros2 run luggage_gazebo joint_operation_sim_driver.py \
  --start --run-dir /absolute/fresh/run --evidence /absolute/fresh/run/driver
```

The client observes ULD at configured named views through collision-checked MoveIt,
returns to pickup view, spawns physics cargo, observes measured detection/domain,
requests an empty-slot complete plan, and executes that exact issued plan. Spawned
box truth is not used by perception or placement. Default portal view is a
synthetic site pose, not proven sufficient O coverage; partial coverage must refuse
and requires measured view redesign. Driver records the first failure and original
RPC/action messages; prepare/runtime retain full native scene/collision inputs.
Capture bounded raw sensor/TF/joint data during integration for replay.

`planning_pipeline=legacy_segments` retains the old segmented services/profile.
`start_placement_prior`, `volume_evidence_source` or `frame_runtime` alone never
select complete-operation planning. New mode is the explicit integration entry;
whole-cycle success, default production promotion and real baseline remain open.

The owned runner captures a bounded sensor snapshot and tears down its process
group automatically.

The controller-manager startup watchdog requires an actual typed
`ListControllers` response. Global service names also include clients, so names
alone cannot qualify readiness. Discovery and the single read-only request share
the existing total timeout. The runner saves its request/response and outcome
under `startup/controller_manager`; missing replies remain named startup failures.
This gate does not certify active controllers or repair a lost vendor-plugin
URDF response. The driver separately requires active controllers and sensors.

Readiness rehearsal (a later `--start` cycle also requires a frozen compatible
map initialization; default fused sensing rejects `declared-empty`):

```bash
scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py \
  --evidence /absolute/fresh/rehearsal \
  --semantic-deps /absolute/frozen/semantic/dependencies \
  --build-receipt /absolute/passing/build/manifest.json
```

For a wall-clock-bounded rehearsal campaign of this same installed route:

```bash
scripts/production/run.sh /usr/bin/python3 scripts/production/rehearsal.py \
  --evidence /absolute/fresh/startup-campaign \
  --semantic-deps /absolute/frozen/semantic/dependencies \
  --build-receipt /absolute/passing/build/manifest.json \
  --profile-config /absolute/frozen/joint_operation.profile.yaml \
  --wall-time-s 600 --cleanup-time-s 90 \
  --domain 7 --occupancy-backend observer --observation-sources rgbd
```

Use the same position ranking options in `rehearsal.py` and `simulation.py`.
For example, pass `--position-ranker learned --policy-weights /absolute/WA/model.safetensors`.
The adjacent `model.json` must match the file and the active scene geometry.
Both `learned` and `hybrid` require a `batched` or `canonical` search profile.
Hybrid reorders at most the first four native positions. Only Prepare receives
the model path and expected digests. Read the resolved selection in
`runtime/launch.json` and verify the loaded model in Prepare's receipt.

The equivalent launch and YAML keys are `operation_position_ranker` and
`operation_policy_weights`. Omitted options inherit the profile and default
to native ordering without a worker. An explicit `--position-ranker native`
clears inherited weights. Supplying nonempty weights with native is an error.
Start a fresh session when changing the selection.

The 600s example bounds startup work; interruption permits up to 90s extra for
owned-runner cleanup. There is no attempt-count limit. Each attempt uses the
existing `simulation.py` without motion flags, with exact suction-input capture.
Only controller-manager service unavailability together with the documented
URDF log symptom is retryable. Missing capture, residuals, source/input drift,
scored activity and unrelated failures stop. A matching symptom does not prove
the underlying race cause. Cleanup timeout stops with `CLEANUP_INCOMPLETE` and
requires owner review of the retained pidfile before another launch.

The coordinator preserves per-attempt evidence/logs, commands, durations and
failed-attempt counts in its own `summary.json`. Its identity check covers build
sources, production Python tools, profile, model and manifest when enabled,
build receipt and DEPLOYED.json;
the campaign still owns full install/library/dependency identity proof. This
produces startup observations, never a product pass or reliability estimate.
After readiness, use a separate frozen scored invocation with its own budget.
The legacy `sim_startup_rehearsal.sh` is not this route; sharing the colcon
directory name does not make its startup protocol equivalent.

The complete-operation entry defaults to `atlas_runtime_gazebo_operation.yaml`,
whose unchanged empty-load seed arrays passed all12,098 FK/native state checks
against the exact full Gazebo model. The hardware model retains its separate
receipt. `atlas_runtime_config` explicitly overrides this selection.
`runtime/launch.json` reports the actual model/scene/artifact binding. Any mismatch
remains an explicit online-IK fallback; runtime never reissues a receipt. Atlas
qualification alone does not establish live consumption or a successful cycle.

The client binds preparation to a real current O snapshot lease. GetValidity
metadata is transition-time evidence, not the latest map revision. Settled view
RGB/depth/intrinsics/joints and the initial full PlanningScene are saved at their
stage boundaries so later motion cannot evict them from the failure sensor ring.

### Synthetic preplaced cargo in a separate Gazebo world

After the normal readiness check, select `config/preload_f1.json` for the
floor channel or `config/preload_f2.json` for the upper layer. The empty
control is `config/preload_f0.json`. Use a fresh evidence folder for every
run. First survey the layout with no new arrivals.

```bash
scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py \
  --evidence "$E/survey-f1" --semantic-deps "$SEM" --build-receipt "$BUILD" \
  --start --entry-survey-only --preload-case scripts/production/config/preload_f1.json \
  --map-initialization observed-only --occupancy-backend observer --observation-sources lidar \
  --entry-survey-config scripts/production/config/entry_survey_v2.json \
  --capture-physics --case-disk-limit-gib 64
```

Check `ENTRY_SURVEY_COMPLETE`, the first and final observed map records,
in-domain sensor counts and remaining unknown cells. For the authorized
two-box comparison repeat the command with a fresh folder and replace
`--entry-survey-only` with `--box-count 2 --capture-suction-inputs`. The spawner
presents inch20 then carryon. The first Prepare receives only the observed
task layer (`floor` or `stack`). The next Prepare uses ordinary ranking.

The run manifest's `preload_case` and `preload/` preserve the selector,
frozen C2 JSON, world SDF and hashes. Both runs should have identical
world hashes. The container and free old boxes enter physics together.
Only the two new arrivals belong in the driver ledger. Compare their
map revisions, return observations and commit receipts with the offline
pose and contact records. `TWO_BOX_PASS` alone does not verify physical
support. These synthetic cuboids use assumed friction and mass properties.
Omitting `--preload-case` retains the original world and spawner settings.

### Three-box workload

```bash
scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py \
  --evidence /absolute/fresh/three-box \
  --semantic-deps /absolute/frozen/semantic/dependencies \
  --build-receipt /absolute/passing/build/manifest.json \
  --start --three-box --capture-physics --map-initialization observed-only
```

Three-box uses the installed production driver, one initially-empty O epoch,
the existing task budgets and a bounded 25s failure capture. Every terminal driver
exception with capture enabled receives this stationary hold, including initial
observation failures in a single-box run; recovered refusals do not. The hold
is bounded by wall time while checking actual simulated-time topic progress.
It cannot reconstruct missing pre-failure history. The sensor-window audit still decides completeness.
It does not select
another planner. `--prepick-replans` explicitly enables up to two existing
pre-pick retries; default is zero. Readiness never forwards motion/cycle flags.
`--capture-physics` enables a separate eval-only Gazebo pose/contact recorder;
its examples retain original acquisition stamps and execution phases. The
recorder starts after world readiness and before the first spawn, so an early
missing world topic cannot consume its first measurement timeout. The original
failed startup capture remains evidence; its summary is never rewritten.
The reference is never a sensor/geometry input. Report functional execution and
sampled physical model coverage separately; capture absence is not proof of no
physical contact. The recorder gets the existing global driver allowance plus60s
for first-pose readiness and final snapshot;900s times box count is a global
allowance, not an individual box watchdog. It samples every10s and on phase
changes without a pose-count cutoff. Contact allowance is256 distinct pairs per
phase; the message/tail buffers are16MiB, compressed files1GiB and reserved
serialized metadata256MiB. Budget exhaustion is capture failure. Contact tail
evictions are explicit. These bounds do not change product policy.

Before scoring, require the recorder's first actual pose. During the driver,
unexpected recorder exit stops capture; final teardown consumes the official
`reference_capture_audit.py --run RUN --process-exit-code CODE --output NEW_JSON`
verdict. Require owner-requested shutdown, error-free stream, original
pose/contact hashes, driver interval/cadence coverage and a post-release-stage
pose for each independently enumerated completed plan. Pose cadence allowance14s
comes from10s sampling +3s query +1s phase polling. Execution directory joins
use a unique16-character plan prefix and retain that limited association scope.
A sampled post-release pose does not by itself prove settled physical support.
Missing bytes/coverage veto capture; clean child exit alone cannot pass.

Sensor-window flush uses a typed Snapshot RPC from the runner's existing ROS
discovery node. A missing or negative response stays an evidence failure even
if a partial bag exists. Startup and snapshot teardown retain separate outcomes.
Unavailable acquisition handoffs dump the requested key, live-joint availability,
bounded history keys and the last explicit invalidation cause before refusal.


The v2 recorder can return exit1/capture=false when no contact event was
published before an independently proven first-prepare refusal. The audit
retains those raw flags and requires a complete driver journal, zero completions,
no execute goal/stage/directory, consistent zero counters and a verified empty
tail before classifying contacts `not_evaluated` (actual0/minimum1). All pose,
owner, interval and cadence obligations still apply. Any execution evidence or
other recorder error prevents the exception. Silence never proves collision
freedom. Write a separate rejudgment; preserve the original verdict.
An empty decompressed tail has a valid zero-byte SHA/size identity; a required
nonempty tail refuses with `REFERENCE_RAW_EMPTY`, independently of identity.
The gzip artifact itself must exist and contain a valid, nonempty gzip stream.

For multi-case qualification, freeze one `qualification-campaign-v1` JSON with
`campaign_id`, nonempty absolute `frozen_files` SHA-256 map and ordered `cases`.
Each case declares `id`, fresh absolute `evidence`, exact `argv` with that one
`--evidence` argument, and positive `timeout_s`. Invoke one owner:

```
python3 scripts/production/qualification_campaign.py --contract FROZEN.json \
  --control CONTROL.json --output FRESH_OWNER --result-json FRESH_RESULT.json
```

The separate control file is `{"campaign_id":"the-frozen-id","state":"run"}`.
To stop, atomically replace it with matching `state=stop` and a reason. Missing,
malformed or mismatched control refuses launch. Only this owner signals its
exact child PID, at most once, then allows180s for owned cleanup. Repeated stop
notifications cannot send another interrupt into teardown. Do not additionally
signal the simulator or start a sibling simulation. The owner hashes inputs
before/after each case and preserves original logs, partial manifests and exits.
Its terminal output prevents reinvocation. Capture/execution/unknown failures
stop the list; qualified bounded search/observation stops may finish a sequence.
Owner PASS means the declared list finished, not that a ULD is physically full.

Failure windows are measured per high-rate topic, not from bag-wide duration:
latched `/tf_static` can inflate that duration while all camera frames precede
or follow the failure. During the driver's existing25s stationary failure hold,
the runner records the trigger and requests one snapshot after the observed
metric clock advances6s (5s post interval plus one boundary-sample interval).
It does not flush at the trigger: Humble's writer mutex blocks message writes
while the snapshot splits storage, which can create a gap in the very window
being captured. The normal final snapshot covers an earlier driver exit;
actual bytes still decide coverage. Repeated polls cannot repeat the RPC. The live
cache is2GiB per native buffer. Fused-source runs also request one passive snapshot at each
completed authorized initial observation boundary (at most four; no new motion).
Including preflight, failure and final snapshots, the ordinary four-view bound
retains at most seven snapshots /14GiB. Entry surveys allow four views plus
return, at most eight snapshots /16GiB including all three fixed snapshots.
An ambiguous snapshot RPC
is recorded and never resent. Actual sensor bytes, rather than RPC success,
qualify coverage. Current observed-only
startup view and simulated-time hold behavior are specified below; operation
deadlines remain unchanged.

After writers close, `failure_window.py --run RUN --output NEW_JSON` binds the
refused-stage host endpoint to adjacent actual joint-clock samples. It requires
raw RGB, depth, camera info, joints and TF each cover at least10s before and5s
after the failure. It reports counts and rejects a missing-window gap>1s inside
that interval (a diagnostic coverage bound, not a sensor accuracy/latency bar).
Missing clock brackets/topics/bytes, short windows or failed snapshot receipts
veto parent capture. A verified successful product driver with no refusal, or
an independently unstarted driver, is explicitly not_evaluated; a failed driver
without its failure stage is incomplete. Old capture flags are not rewritten.
The actual native ROS recorder short-cache controls and historical negatives are
in `docs/status/evidence/final_qualification/20261119/window_repair/`.

Execution stages classify the returned action payload as well as exceptions.
A terminal `CARRY_FAULT` therefore writes a `refused` stage before the stationary
failure hold, allowing the collector to retain the continuous failure window.
A recoverable pre-pick refusal remains in the journal while the cycle owner
performs its explicitly budgeted recovery. If that campaign completes with no
failure hold, the terminal failure-window audit reports `RECOVERED_REFUSALS_ONLY`
as `not_evaluated`; it does not require a nonexistent failure window. A failure
hold is always audited even if a later manifest claims success.

For explicit `--observation-sources rgbd_lidar` or `lidar` scoring runs,
`lidar_evidence.py` must additionally qualify an acquisition-matched raw,
stationary-admitted and masked LiDAR scan with an integrated in-domain receipt
and a usable observed-only map. Missing minimum samples veto parent capture.
The report measures active 3-D free/unknown/occupied cells, fully-free columns,
vertical blocked runs and actual native scene/timing records. Any-height ray
coverage does not establish whole-column clearance. No coverage percentage or
speed improvement is assumed. See `lidar_evidence.md` for the exact report
contract and bounded input limits; synthetic controls remain separate from live
evidence. Existing default source selection is unchanged.

For measured-coverage qualification, the installed diagnostic driver supports
`--map-initialization observed-only` (observer backend only). With no explicit
view input it first attempts `uld_aperture_aim`, then returns to pickup
perception. This camera target uses the active opening geometry and actual
CameraInfo to look into the aperture. The driver first performs one deterministic
IK seed refinement from the captured measured joint state using its expanded
launch robot model. A converged, independently FK-checked result is only a hint
for the existing single collision-aware native IK call; nonconvergence retains
the original seed and is recorded explicitly. Both stages share the existing
ten-second IK allowance. The native result still supplies the joint intent.
The driver selects a nearby equivalent winding relative to the original
measured state within the expanded launch
robot's actual bounded-joint limits, bound to the launch model identity. It
records the measured/refined seed, native result, selected target, winding turns,
FK residuals and stage durations; this is endpoint selection, not a route,
visibility or reliability claim. It adds no native IK calls,
views, action retries or planning time. MoveIt still admits the full guarded route.
Fitting the opening into the image does not prove unobstructed depth rays:
the arm or environmental foreground can block the camera. Equivalent winding
cannot change that physical occlusion. Only actual observations update the map;
neither seed refinement nor predicted visibility authorizes unknown as free.
For explicit RGB-D+LiDAR input with an already VALID observed-only snapshot,
the driver retains that existing capture in an immutable initialization context
and reuses its existing before-view scene read. A bounded selector compares the
full-opening baseline with three half-standoff, centre-aiming intents (centred
and shifted by plus/minus a quarter opening width). These fractions sample view
intents; they are not margins or a completeness guarantee. At most four local
refinements and visibility predictions share the same ten-second native-IK
allowance. The source-bound own collision meshes, public scene boxes, calibrated
portal, optical CameraInfo/range and Mid-360S angular envelope predict a union
of potential rays; omitted shapes and detection limits are recorded explicitly.
Only a deterministic lattice of at most1200 active unknown targets is scored.
An alternative must improve the sampled unknown-floor count without reducing
the sampled unknown-volume count; counts do not imply set containment. Ties use
measured-start joint travel and fixed order. Missing pre-view evidence,
single-sensor inputs, unsupported prediction models or no qualifying gain keep
the baseline with a reason. Corrupt identities and total time exhaustion refuse.
There is no new map RPC, observation action or native IK retry. Native IK may
choose a different physical branch from the predicted hint; diagnostics retain
that difference, and actual measured map gain remains a separate live metric.
Explicit diagnostic views override that intent (at most
three distinct views). Each startup view carries a request-local collision box
enclosing the entire unknown ULD interior in the active world frame. MoveIt
must admit the full arm route; a legacy pose can safely refuse. The view must
produce real O evidence; this option rejects a map with a prior declaration or an
epoch change. It does not create observed-free cells or prove that a complete
placement corridor exists. Provenance qualification reads one coherent fresh
lease, then rechecks VALID state, epoch and validity generation within the same
deadline; ordinary sensor content updates need not stop during that read. This
does not relax preparation or execution map-currentness checks. The ordinary
Prepare and full-arm checks still decide that. The default declared-empty route
is retained pending actual observed-map
preparation qualification. This option is not a new scored acceptance recipe.

The owned `simulation.py` runner forwards `--map-initialization observed-only`
to its installed driver and rejects this policy with `grid_g` before launch.
Readiness-only calls still have no `--start` authorization. Use the same explicit
policy for coverage qualification and any dependent formal case; switching back
to declared-empty after a coverage refusal does not qualify observed-only.

`--eval-declared-size` (requires `--start`) turns on the evaluation fixture of
`docs/architecture/privilege_boundary.md` ("Declared-size fixture"): the launch
argument `eval_declared_size:=true` makes the detector
(`luggage_perception/declared_size.py`) emit the spawner's declared
width/depth/height instead of the measured ones, in the detection and in the
suction top domain alike, so the domain/detection binding is unchanged. The
fixture publishes no detection without a ground truth that belongs to the box
announced on `/luggage/current_box` and is within 0.85-1.35 of the measured
size; the frame then carries the reason (for example
`DECLARED_SIZE_GROUND_TRUTH_STALE`). The started driver only witnesses the
fixture: every observation must already carry the declared size
(`DECLARED_SIZE_NOT_APPLIED` otherwise) and writes a `declared_size.json`
receipt. The driver manifest, its cycle records and the outer manifest carry
`size_source: eval_perfect_geometry`, and a successful outcome is suffixed
`_DECLARED_SIZE`. Such a run separates "measured size too small" from
"planning or execution cannot place the box". It is never a perception
result.

Before a started product driver is launched, the owned runner waits for actual
recorded history on color/depth/info/joints/TF: at least sixteen simulation seconds
each, no gap above one second, within a 90 wall-second allowance shared with the
existing startup deadline. `capture_readiness.json` binds one recorder snapshot
and its per-topic byte-derived coverage. This qualifies retention for the full
10s pre +5s post interval and1s boundary reserve; the final failure audit remains mandatory.
Readiness-only runs send no motions.
Earlier startup failures retain their genuinely short windows and are unscored.

Terminal failure capture waits for five simulation seconds of every required
topic inside `--failure-hold-s` (the existing wall-clock cap). Missing topics,
clock reset or a paused/slow simulation cannot become successful capture; the
original product reason is preserved and `failure_capture_wait.json` records the
incomplete wait. The final SQLite audit remains authoritative. Empty contact
evidence before observation/preparation refusal is not applicable only when
independent journals prove no execution; pose, raw-byte and recorder obligations
are still audited. Zero completed boxes alone never grants this exception.


The driver's observer CDR callbacks enqueue immutable serialized messages; one
owned worker compresses/writes them. Each ring's512MiB raw cap includes queued
and currently compressed records, with65536 metadata rows,32MiB per record and
16MiB index caps. Terminal disk remains256MiB (existing operation streams retain
their own384/768MiB caps). Early operation capture forks a separately bounded
terminal reserve, so both owners can retain up to1GiB raw bytes in total; these
are payload caps, not a total process RSS promise. Per-owner summaries report
peak usage, overflow reasons, pending records and writer closure. Any real
overflow or unsettled writer remains incomplete. G6's measured simulation-stamp
pre10/post5 unit fits the unchanged terminal caps in offline replay; its actual
sensor gaps still fail, and this replay does not establish live throughput.

Automatic post-place capture retains ten source-clock seconds before and after
its trigger, plus each topic's right-bracketing sample. It does not stream through
all subsequent views and the return motion: a fixed disk cap cannot cover an
unbounded operation duration. Out-of-window records are counted separately;
in-window overflow still fails capture. Explicit `--capture-operation` retains
its whole-operation diagnostic semantics and its own resource limits.
The independent terminal ring remains rolling through return-to-pick and freezes
at actual completion or failure. Capture rotation/closure have explicit driver
stages, so their failures can trigger the outer sensor-window recorder as well.


Snapshot cache sizing uses aggregate serialized bytes per **simulation** second
for a simulation-time window. G7 retained536211380 bytes against512MiB and only
8.247..8.36 simulation seconds; the required10s cannot fit at that observed
load. The2GiB recorder budget leaves roughly32sim-s at64.6MB/sim-s; this is a
capacity estimate, not a guaranteed future retention or a DDS throughput claim.
The actual SQLite readiness/window gates remain authoritative.

Native rosbag2_cpp has a producer and a consumer buffer: two2GiB payload caps
can coexist during a flush (4GiB), excluding allocator/DDS/node memory. Existing
driver windows may retain another1GiB raw payload. Record host/cgroup memory
headroom separately from disk. For frozen G8 evaluation,64GiB/case and128GiB
campaign budgets include the existing32GiB metrics cap, up to16GiB snapshot
payload and remaining bounded captures; keep20GiB disk reserve and record real
usage. Entry surveys add a fifth initial-observation snapshot (four views plus
return), so their maximum is eight snapshots /16GiB payload including readiness,
failure and terminal captures. The current LiDAR judge allows26GiB total consumed
input, including8GiB headroom for bag overhead and native/map records; the
existing64GiB case/128GiB campaign disk and20GiB reserve remain. Snapshot mode does not make increased disk upper bounds
zero. No topic is removed: preprocessing protects selected acquisitions, while
raw/settled/masked LiDAR protects source lineage.

## Current-policy capacity experiments

Use explicit `--map-initialization observed-only --observation-sources rgbd_lidar`
and `--entry-survey-config scripts/production/config/entry_survey_v2.json`.
The resolved sensor inputs in the launch receipt are authoritative; the base
profile remains a single-sensor historical baseline. V2 permits planning on a
valid measured partial map; it does not declare unknown free or grant motion.
V1 retains the historical full-volume entry gate. Keep reactive ULD jobs zero.

The driver records `cycles` with host-monotonic begin/end, task/plan identity,
placement confirmation and complete/failed status. A cycle completes only after
return to pickup-ready, including the final box. `placed=null` means physical
placement has not been established by the completed operation; inspect the
execution journal on an interrupted release/retreat, never count null as false.
The next box is not spawned before this boundary; map epoch and placed bodies
persist. Entry observation is a separate one-time session cost.

Run the existing timing CLI with `--boxes-directory NEW_DIRECTORY` to export
`boxes.jsonl`, `boxes.csv` and measurement summary. The report retains failed
requests and all preparation attempts; missing samples are not zero. Historical
runs without explicit cycle boundaries remain not_evaluated for this ledger.
The timing tool is diagnostic, not a product judge. Capacity sequences stop on
the first failed box or configured cap; no refusal automatically means full.
# Native timing identity

IK calls have a port-local wire sequence so candidate-local Atlas IDs cannot
alias across candidates. A caller terminal records its own elapsed interval
even when the service response arrives after the caller deadline. It does not
claim native completion. Historical records without this boundary remain
partial; timing reduction matches request/response scene identities and never
guesses between ambiguous repeated IDs. Keep that diagnostic verdict separate
from physical cycle success.


### Extended capacity exploration profile

`freeze_capacity_workload.py --exploration-budgets` creates a separate profile:
1200s preparation, 1200s execution, 32 distinct placement positions, 64 bound
native candidates, 32 total branch attempts, two per candidate. Normal defaults
remain 300/600s and 8/16/8. Local solver limits and all safety thresholds are
unchanged. `--prefix-profile` preserves that profile's exact spawn-only prefix;
the remaining choices are deterministic from the declared seed/catalog. Prefix
identity and count are recorded in the workload manifest. Online consumers still
see only the current measured box.

The runner derives its box-level outer timeout and reference-capture lifetime
from the frozen profile's preparation/execution budgets. An explicit
`--driver-timeout-s 43200` imposes the 12h seed cap. Report a timeout as budget
exhaustion, never as a full ULD. The 64-box cap establishes only a completed-prefix
lower bound; three sequences do not estimate per-unit reliability. Freeze the
entire profile and capture/judge identity before the first scored unit.

For this extended campaign pass `--case-disk-limit-gib 128
--campaign-disk-limit-gib 384 --boundary-resource-stop`. The existing20GiB
reserve also supplies finishing headroom: a passive collector requests a stop
before the next box when any storage budget has less than that reserve left.
The driver journals the request as `resource_limit` before spawning new cargo.
Crossing a hard collector limit still terminates the owned runner; neither stop
is a packing-capacity result. Ordinary runs retain their existing8/32GiB case
and128GiB campaign collector limits unless explicitly overridden.


Preparation CDR storage follows the configured preparation watchdog: the normal
300-second profile retains a 256 MiB request allowance; 1200-second exploration
retains 1 GiB. This is a stored-byte limit, not a guarantee that every workload
fits. Each request also reserves 16 MiB for terminal response/issuance-failure
records so search exhaustion remains diagnosable. The separate admission replay
store retains its content-deduplicated 256 MiB cap. These per-request allowances
do not replace the case/campaign disk limits or the pre-box resource gate.

Local native path requests retain a hash/identity-bound caller terminal even
when the caller deadline or transport failure prevents a response. The LiDAR
evidence judge reports caller-only outcomes separately from server measurements:
unknown server elapsed time, completion and counters remain null/unavailable.
A request missing both its response and a valid caller terminal is incomplete
evidence. A caller terminal does not certify a path or retrospectively complete
an older journal.


`--safe-skip` selects the shared failed-box protocol for either search mode.
Removal requires a terminal empty robot and confirmed feeder clearance. Held
return is an explicit action under retained ownership and the original box
execution deadline. Refused return, release or evidence capture stops the run.
The driver reports an `arrival-box-ledger-v1` ledger and preserves noncontinuous
loaded indices; skipped boxes add no loaded volume. A box released into the ULD
without completed withdrawal/confirmation remains a FAULT. Search selection is
`operation_search_mode:=legacy|shared|joint`; legacy remains the default.

For the joint-search comparison, freeze30 boxes using
`--complete-inch-catalog --balanced-ids inch20 inch22 inch24 inch26 inch28 inch30`.
Missing catalog rows are exported from the repository's INCH_SIZE_TIERS; existing
rows must agree with those dimensions and masses. The manifest retains the exact
spawner yaw/XY random draws separately from the shuffled sequence RNG. Future
workload data stays with the feeder and offline scorer.

`joint_capacity_report.py` recomputes LOADED count and scoring-side artifact
volume divided by the frozen true hull volume, including its chamfer. Hull
bounds are container-absolute; dimensions remain sizes. It separately reports
online measured volume. Exact rational artifact-volume/utilization values accompany
the display floats, so rounding or arrival order cannot invent a strict gain.
Any incomplete30-box sequence or missing safety/evidence
gate yields not_evaluated for full fixed-sequence capacity benefit. All per-seed
changes remain visible even if the aggregate dual-metric gate passes.
The runner/campaign preserve BOX_SEQUENCE_PROCESSED_WITH_SKIPS as its own result;
it cannot satisfy a required all-box loading checkpoint.

Capacity A/C profiles set `operation_path_cache_scope: run_local`. Preparation
and execution share that fresh run's proposal directory; later algorithms
cannot inherit earlier successful paths. The default remains the historical
shared proposal directory. Neither directory grants collision validity.


For non-scored skip qualification, `--safe-skip-control prepick|held-return|held-binding-refusal`
requires explicit `--start --safe-skip --box-count 1`. The pre-pick control fails
before Prepare. Held controls cancel the actual Execute action after completed
pick lift (before or during carry); they neither alter attachment measurements
nor manufacture controller terminal state. Binding refusal changes only the
recovery request's original-plan binding. A held-control verdict requires evidence
that the loaded cancellation boundary was reached; an earlier preparation refusal
cannot pass it. The runner labels successful diagnostic runs SAFE_SKIP_CONTROL_COMPLETE,
never a product loading success.

Each safe skip triggers the existing failure rings and retains at least the
normal post window before the next arrival. The rosbag snapshot allocation adds
one possible flush per arrival (2GiB per native buffer, two buffers). The final
auditor checks every original failure's10s pre/5s post interval with at most1s
sample gaps, rather than only the last refusal. Runtime and physics removal
receipts are joined by arrival and content hashes, with before/after physical
presence checks. Only proved all-pre-pick skips can mark an empty contact stream
not_evaluated; held recovery keeps the normal contact evidence requirement.

Exact suction-input retention now has an explicit per-run configuration receipt.
The runner freezes the declared arrival count, extra view count and pre-pick
replan count; identities and stamps are bounded from those work limits (at
least the historical4/4 allowance). The detector records the consumed config
hash. Selected files are never evicted to admit a later box. Tiny-array public
stage/pin controls reproduce the historical fifth-identity refusal and verify
all30 identities remain on disk with the campaign configuration. Default direct
consumers retain their historical limits; ring memory and the8MiB per-case cap
are unchanged. The case's128GiB guard still limits total retained evidence.

### Single moving LiDAR sweep trial

Use the same observed-only command and LiDAR-only moving profile as the
two-view survey above. In the profile set `runtime.operation_lidar_local_surface`
to `true` and supply `--entry-survey-config scripts/production/config/entry_survey_single_sweep.json`.
Keep the same frozen profile for rehearsal and capture. One observation
target plus the required return replaces two targets plus return. Three
aperture-relative outside proposals compete for that one target. The 15 degree
trial angle affects ranking only. The recorded `occluded_by_map` count excludes
predicted rays that pass through already observed occupancy. An unblocked
prediction does not make a cell free. Only LiDAR updates the map.

Read the original audit as a two-view check. Expect
`FEWER_THAN_TWO_INDEPENDENT_GAINING_VIEWS` for a single sweep. Inspect
the fresh arrival receipt, matched TF, integration during motion, return
snapshot, known volume and available supports separately. A completed sweep
confers no planning permission. The trial does not change production defaults.
