# Complete-operation simulation entry

[simulation.py](simulation.py) runs **one headless MuJoCo world** on ROS 2
domain **88**, localhost only. A full graph without `--start` checks readiness
and shuts down. Only an explicit `--start` authorizes a simulated operation.
A simulator result grants no hardware authority.

Use the [development runbook](../../docs/runbooks/sim-chain-development.md)
for installed tests, resource capture and case review. The
[orchestration contract](../../docs/architecture/production_orchestration.md)
defines admission, motion and release. Use one Bash session at the workspace
root for the following examples. Run only the case you intend to authorize.

## Build and select the installed fixture

Use a clean checkout, ROS 2 Humble and `/usr/bin/python3` with MuJoCo installed.
Deactivate conda. Keep the approved S20 package and isolated interpreter at
their recorded absolute paths. Adjust the example host paths to match the
local installation. Use the same NumPy and SciPy versions for planning
and replay. The controller check reconstructs the exact sampled motion
and lift endpoint. When isolating `HOME` for a trial, preserve the original
`PYTHONUSERBASE` if those packages came from the user installation.

```bash
source scripts/setup/env.sh
set -eo pipefail
test -z "${CONDA_PREFIX:-}"
test -z "$(git status --porcelain)"
export ROS_DOMAIN_ID=88 ROS_LOCALHOST_ONLY=1
export ELFIN_LIDAR_RAY_TIMING=per_ray ELFIN_LIDAR_GEOMETRY=double
export LUGGAGE_SEMANTIC_PYDEPS="$PWD/third_party/python/pydeps-frozen"
P="$PWD/scripts/production"
ASSETS="$HOME/.local/share/elfin-assets/newton/a5-492adf93-v1"
NEWTON_PY="$HOME/.local/share/elfin-envs/packing-pe-merged/bin/python3.12"
PROFILE="$P/config/observed_cpp_vertical.yaml"
test -x "$NEWTON_PY"
test -f "$ASSETS/manifest.json"
test -f "$LUGGAGE_SEMANTIC_PYDEPS/DEPLOYED.json"
mkdir -p docs/status/evidence/sim-mainline
OUT=$(mktemp -d "$PWD/docs/status/evidence/sim-mainline/run.XXXXXXXX")
git rev-parse HEAD > "$OUT/revision.txt"
```

The retained `--newton-python` and `--newton-assets` names bind the isolated
S20 forward-kinematics and feedback worker and the installed fixture. The
interpreter needs the pinned Newton 1.6.1 and Warp 1.17.0 dependencies.
The build checks the MuJoCo Python module and its native library with the
same interpreter and environment used by the cargo worker. The receipt
records their paths, versions and file digests. The runner selects MuJoCo
by default and accepts only `--sim-engine mujoco`.

Start with empty `build/` and `install/` directories when migrating from the
old stack. Preserve any historical prefixes that recorded trials still need.
The builder rejects retired simulation packages in either prefix. The runner
checks the installation before sourcing its setup. The installation report
records the same check as `retired_sim_packages_absent`. It also rejects
the old simulation controller YAML, atlas configuration and atlas directory.

Use the recorded model pair for historical replay. The live robot description
omits simulator tags, so expanding today's Xacro can give a different model
digest even when every link transform agrees. Keep the original scene,
URDF, SRDF, mesh bytes and receipts together. The deployed atlas retains
its original sampled model. Its historical semantic file is a test fixture
and must stay out of the live planning configuration.

The measured RGB-D pipeline and readiness check need frozen Python dependencies
with a real `DEPLOYED.json` and local YOLO-World and CLIP assets. The normal
build takes the model and CLIP files from `third_party/perception/vendor/`.
If those files are absent, supply `--semantic-assets-source "$SEMANTIC_ASSETS"`
to the build with a read-only source containing `vendor/clip_models`,
`vendor/clip_pkg`, `vendor/deps` and `yolov8s-world.pt`. Keep link targets
available. The deployer rejects conflicting installed targets.

```bash
PYTHONPATH="$PWD/src/luggage_newton:$PYTHONPATH" /usr/bin/python3 "$P/newton_assets.py" verify "$ASSETS"
"$P/build.sh" --newton-python "$NEWTON_PY" --newton-assets "$ASSETS" --evidence "$OUT/build"
BUILD="$OUT/build/manifest.json"
"$P/run.sh" /usr/bin/python3 "$P/check_install.py" --output "$OUT/install-check.json"
jq -e --arg revision "$(git rev-parse HEAD)" \
  '.passed and .revision==$revision and .dirty==[] and .concurrent_changes==[]' "$BUILD"
jq -e '.passed' "$OUT/install-check.json"
```

`build.sh` writes the standard `build/`, `install/` and `log/` trees.
`run.sh` drops inherited overlays and sources this workspace's installation.
Keep its matching build receipt. Preflight checks the revision, runner bytes,
isolated bundle, asset digest, scene calibration and control files. Rebuild
after changing those inputs. Do not mix a prior receipt with a new prefix.
The source override above is only for the pre-build asset utility.

The `luggage.newton.assets/1` manifest inventories relative files, roles,
sizes, hashes, calibration, frames and units. To create the package on an
export host, point `HISTORY` at the original `newton-migration` evidence and
`FRESH_ASSETS` at an unused destination. The source archive stays read-only.

```bash
PYTHONPATH="$PWD/src/luggage_newton:$PYTHONPATH" /usr/bin/python3 "$P/newton_assets.py" export \
  --source "$HISTORY" --out "$FRESH_ASSETS"
```

Use the verified package as `ASSETS` for both build and run. To restore a
prior release, use its installation, runner, interpreter, package and build
receipt together. Retain the original auditor for pre-package recordings
whose mesh paths refer to the original host.

## One owner and one clock

Queue behind any existing simulation. Check the [lifecycle rules](../../.cursor/rules/sim-lifecycle.mdc),
the owner of `/tmp/elfin_humble_sim.pid`, existing bridge and driver processes,
and the domain-88 clock before starting. Wait for a free slot. The runner
holds an exclusive world socket and refuses residual processes or a pidfile.
The bridge rejects a foreign clock, controller manager or execution owner.
Expect zero, one and zero `/clock` publishers before, during and after the run.

The runner owns a dedicated bridge session and supervises the driver separately.
For cancellation interrupt the foreground owner once and let it collect evidence
and finish teardown. It calls `scripts/stop_sim.sh --owned-pgid` with its
bridge group and pidfile. For an abandoned **owned** session, verify ownership
first, then use `scripts/stop_sim.sh` with the recorded pidfile. The helper
checks a live leader for a MuJoCo bridge, escalates INT, TERM and KILL only
within the target session and removes only a matching pidfile. A missing
pidfile targets nothing. Never signal a foreign group or infer cleanliness
from that no-op. Check `teardown.log`, `teardown_exit_code=0`,
`residuals_after=[]`, driver exit, pidfile removal and the clock before reuse.

## Readiness without motion

The following array is shared by the full-graph examples. Each invocation
requires a fresh `--evidence` path. The only supported profile is
[observed_cpp_vertical.yaml](config/observed_cpp_vertical.yaml).

```bash
SIM=("$P/run.sh" /usr/bin/python3 "$P/simulation.py" --domain 88
     --build-receipt "$BUILD" --newton-assets "$ASSETS" --profile-config "$PROFILE"
     --newton-arm --newton-cycle --newton-sensors both)
"${SIM[@]}" --newton-clock-steps 40000 --evidence "$OUT/ready"
```

A typed `ListControllers` response must bind to this launch and show active
controllers. Readiness also checks six joints, clock progress, sensors, scene,
map owner and the V2 pickup endpoints. Discovery, read retries and startup
admission share the 180 s startup deadline. A valid ready run records
`start_authorized=false`, driver `READY_ONLY` and `mode=ready` with no goals,
vacuum requests or arm movement. It establishes startup only.

For a wall-bounded readiness check, use the one-shot coordinator.

```bash
"$P/run.sh" /usr/bin/python3 "$P/rehearsal.py" --domain 88 \
  --evidence "$OUT/rehearsal" --build-receipt "$BUILD" --newton-assets "$ASSETS" \
  --newton-clock-steps 40000 --profile-config "$PROFILE" \
  --wall-time-s 600 --cleanup-time-s 90
```

The coordinator owns one attempt and never retries. It supplies the arm,
cycle and both sensors itself. It checks source and asset identity before
and after, verifies the sealed receipt independently and matches launch,
driver, controller admission and no-motion evidence. Inspect `identity.json`,
`attempt01.log`, `attempt01/` and `summary.json`. Success requires
`STARTUP_READY` with zero scored units. A timeout or interrupt signals the
owned runner and permits up to the cleanup allowance. A late success cannot
pass. `CLEANUP_INCOMPLETE` requires owner review before another world starts.

## Bounded operations

The first command authorizes one **measured** RGB-D pickup. The second is a
separate two-arrival **research** run using privileged pickup geometry.
Run them individually and check teardown after each.

```bash
"${SIM[@]}" --start --newton-clock-steps 60000 --evidence "$OUT/measured"
```

```bash
"${SIM[@]}" --start --sim-pickup-truth --box-count 2 \
  --newton-clock-steps 120000 --evidence "$OUT/truth-pair"
```

- Without a workload option a started run requests **one** box. Explicit
  `--box-count N` requires `--start` and a positive integer. Completion of
  the requested count says nothing about remaining space.
- Bounded runs require a positive `--newton-clock-steps`. The default
  `--newton-dt-ms` is 10, with 5 also supported. A started run permits up to
  600 simulated seconds per requested box, or 60,000 steps at 10 ms and
  120,000 at 5 ms per box. A cycle without start permits at most 40,000
  steps. A clock or unloaded arm diagnostic permits at most 10,000.
- The driver wall allowance derives from the survey and per-box budgets.
  The current shared profile allows 1,200 s for preparation and 1,200 s
  for execution per box. The 64 native candidate setting limits the
  search within a preparation, independently of the number of arrivals.
  Bounded truth mode doubles that allowance unless `--driver-timeout-s`
  supplies a positive finite total. See `session_budget.driver_s`.
  Startup, stalled physics, per-action and trajectory checks remain active.
  Truth mode allows up to 120 wall seconds to observe a stable 0.5 simulated
  second joint interval within the action deadline.
- Both modes keep a single LiDAR observer, unknown-space blocking, measured
  post-release observations and the same preparation and execution checks.
  In truth mode an active carryon must be supported and settled for 100 ms
  of simulated time. A changed generation or interrupted series resets the
  interval. The simulated mesh and pose supply pickup dimensions, position,
  orientation and suction surface. This bypasses YOLO while retaining RGB-D
  publication and calibration. It cannot qualify detection or real LiDAR.
  Truth review requires `per_ray` timing and `double` geometry throughout.

### Observation and decision inputs

The driver initializes the observer with `observed-only`. With the standard
entry it uses the current opening and intrinsics to aim at the aperture and
returns to pickup. Local IK refinement and equivalent winding are hints
within measured joint limits. MoveIt must still admit the full route around
the guarded unknown interior. Only integrated measurements establish known
space. Each plan binds a real O snapshot lease, epoch and revision.

For an optional one-time survey, add `--entry-survey-config` with a packaged
`config/entry_survey_v2.json`, `config/entry_survey_surface.json` or
`config/entry_survey_single_sweep.json` to a started run. The runner freezes
the exact bytes and records their digest. Review actual view acquisitions,
timestamps, transforms and coverage. A partial map retains unknown cells.
A projected view or a single sweep cannot establish two independent gains.

`--min-support-ratio` and `--post-place-min-coverage-ratio` independently
override the sensor profile in [0.60, 1.00]. Omitted settings inherit the
shared arm profile, currently 0.60 each. Review `operation_profile.json`
and `operation/launch.json` for `resolved`, `setting_sources` and
`operation_ratios_sha256`. Restart to change settings. The separate view
limit is `operation_post_place_views`. Operation uses online IK with the
atlas disabled. The driver and motion owner check observation paths and
the six operation legs against the installed ULD geometry before dispatch.
Sampled clearance alone cannot prove continuous clearance between samples.

`--record-position-decisions` requests a journal in the run. Avoid conflicting
`ELFIN_POSITION_DECISIONS` or `ELFIN_PLACEMENT_COLLECTION` destinations.
Record any explicit `--newton-attachment-config` as a distinct started case,
including the frozen policy and digest. No evidence option authorizes motion.

## Operational saturation

Use a fresh world for **one uncapped trial**. Omit both watchdog overrides to
use the independent six-hour defaults.

```bash
"${SIM[@]}" --until-saturation --start --sim-pickup-truth \
  --evidence "$OUT/saturation"
```

`--until-saturation` requires `--start --sim-pickup-truth` and excludes
`--box-count`. It selects the arm, cycle and both sensors. The session records
`until_saturation=true`, `box_count=null` and `session_budget.boxes=null`.
There is no box cap or preallocated future roster. MuJoCo starts with one
body and adds a body on each subsequent arrival. Released bodies continue
to move. Consecutive cycles share the world and map history. Each arrival
has a generation-bound name, a V2 spawn receipt and its own ledger entry.
A completed box requires release, withdrawal, confirmation, finalization
and return to pickup readiness.

| Watchdog | Default in this mode | Independent override |
|---|---|---|
| Driver wall time | 21,600 s from driver readiness, also bounded by the outer deadline | `--driver-timeout-s` in positive finite seconds |
| Physics time | 21,600 simulated seconds, 2,160,000 steps at 10 ms or 4,320,000 at 5 ms | `--newton-clock-steps` as a positive step count |

A slow run may hit the wall watchdog first. Increasing one allowance does
not increase the other. Per-stage budgets, progress checks, storage and
cleanup limits remain in force. The judge runs after teardown.

Read the three records separately.

1. The raw driver exits **1** on the next Prepare refusal. Keep
   `operation/driver/manifest.json` with `outcome=INCOMPLETE`, the terminal
   `FAULT` receipt, full failure window and exact reason
   `RuntimeError:PREPARE:CPP_DECISION_REFUSED:NO_CERTIFIED_PLAN_IN_BOUNDED_CANDIDATES`.
   The refused arrival has no Execute dispatch, attachment or placement.
   Every arm sample from that arrival onward must match the last joint
   positions before arrival, with zero joint velocities.
2. The runner may record `SATURATION_CAPTURED`, `terminal_refusal` and
   `loaded_boxes=N` only after checking the failure capture and ledger.
   This requires a nonempty consecutive loaded prefix and exactly one
   refused arrival N+1, no skips, no partial placement and no expired limit.
   The raw driver record remains intact. A later failure during shutdown,
   including a storage overrun, remains in `secondary_failures` and rules
   out successful saturation.
3. Only a sealed `acceptance.json` with `engine=mujoco`,
   `mode=mujoco_saturation`, `verdict=PASS` and runner exit 0 establishes
   **operational saturation for this fixture, policy, observation history
   and bounded search**. Check `checks.saturation` for the count and refused
   index. The independent judge verifies dispatch, coverage, clearance,
   support through the floor or earlier cargo, settling, drift and teardown.
   It checks each V2 request and response against the physical arrival.
   Keep the original driver record order even if a snapshot release
   acknowledgement falls between the finalization request and response.
   The judge replays the terminal search against the recorded map, contacts, joint
   state and frozen attachment policy. Keep the terminal snapshot's
   acquisition, pages and successful release under the same handle.
   Retain any `attachment-<sha256>.yaml`
   snapshot alongside the manifest when relocating the run.
   Keep `pickup_platform.stl` in the world and use the MuJoCo version
   identified by `hello.json`. The judge replays every free body and
   contact on the CPU and checks the measured arm and held box against
   the original commands, joint positions and mesh geometry.
   It checks the timed controller goals and successful terminal results
   for both operation legs and observation views. Each motion admission
   needs the original native collision request and response for the
   remaining trajectory before goal submission. Keep the MoveIt scenes
   and observer pages for every check. The judge rebuilds the collision
   objects, samples each observation trajectory again and checks its
   connection and ULD clearance records. Each additional view uses the
   latest acquisition. A static map can retain previously measured cells
   with their original timestamps. Final coverage still needs measurements
   after release and settling. Start each proposed view at attempt zero.
   Save the original scene in `explore_proposal_scene.cdr`. A source change
   during optimization or admission invalidates the proof and verdict.
   Before retrying, verify that the last source check admitted the map
   lifecycle and detected a changed world. An optimizer stop alone cannot
   authorize a retry. Each retry must capture the map again without going
   back to an older revision, retain `explore_refresh_scene.cdr` and obtain a fresh proof
   and native collision check for that scene. Check the current source
   before recording the goal and again after admission. Keep the source
   requests, responses and leases for each leg and view. Keep every
   prepared-plan check, attachment update, contact response and placement
   decision. A source retry cannot clear a native timeout or collision.
   If the optimizer chooses a faster path, retain its seed, input scene,
   output trajectory and the new collision check. The judge checks the net time saved and
   matches the selected path to the controller goal. On a scene refresh,
   recertify the selected trajectory with its original knots and timing.
   `motion_dispatch.json` records intent. The clearance must remain valid
   through the return of `send_goal_async`, timed in `motion_acceptance`.
   The judge uses the observer pages to determine the release interval
   and measure the final top surface. Preserve the
   execution journals, `operation/graph_teardown.json`, `manager.pid` and
   `child_teardown.json`. A premature node exit or forced shutdown
   invalidates the capture.

A timeout, search deadline, first-box refusal, crash, cancellation, missing
capture, collision, dropped cargo, incomplete coverage or count limit cannot
establish saturation. Preserve the first failure and any loaded prefix for
diagnosis. The result gives no mathematical maximum, packing optimality or
hardware capacity claim.

## Check a completed simulation

After teardown, `manifest.json` records the session and `evidence.json` seals
the closed inventory. A separate judge writes its verdict outside the world.
For uncapped trials, the storage limits include the seal and the final
acceptance receipt. Publication also checks the live campaign and disk reserve.
The runner checks that verdict against the judge's exit code, stdout, run ID
and seal before publishing `acceptance.json` atomically. SIGINT and SIGTERM
remain active through publication. Cancellation withdraws any provisional
success and preserves the failure in the final manifest and receipt.
Check the original process exit and the receipt together. Inspect `run_id`,
`revision`, `engine`, `mode`, `verdict`, `first_failure`, `secondary_failures`
and the seal digest. A raw outcome or a matching pair of failures cannot
establish success.

| Mode | Scope |
|---|---|
| `ready` | Stationary startup with no dispatch |
| `camera`, `lidar` | Corresponding stream diagnostic |
| `diagnostic` | Clock, arm or controlled fixture check |
| `environment_execution` | Bounded measured perception, planning and execution |
| `environment_pickup_truth` | Bounded truth pickup with LiDAR and execution checks |
| `mujoco_saturation` | Uncapped trial under the conditions above |

Exit 0 means the required checks for the reported mode passed. Exit 1 can
mean failure, refusal or incomplete evidence. Exit 2 covers argument errors
or rejected configuration. Retain any reported resource conflict (75) or
cancellation (130). An early failure may lack a receipt. A `REFUSED` verdict
requires native Prepare evidence and proof of no dispatch for that refusal.

Set `WORLD` to a closed run directory. The offline checker accepts the directory
or its `manifest.json`. Keep outputs outside the world, including for historical
recordings. The example retains the recheck exit code even on failure.

```bash
WORLD="$OUT/saturation"
REVIEW=$(mktemp -d "$OUT/review.XXXXXXXX")
judge_rc=0
"$P/run.sh" /usr/bin/python3 "$P/accept_simulation.py" "$WORLD" \
  --output "$REVIEW/recheck.json" || judge_rc=$?
printf '%s\n' "$judge_rc" > "$REVIEW/recheck.exit"
jq '{run_id,engine,mode,verdict,first_failure,secondary_failures,exit_code}' "$REVIEW/recheck.json"
cmp "$WORLD/acceptance.json" "$REVIEW/recheck.json"
test "$judge_rc" -eq 0
```

### Free-drop diagnostic

For a separate MuJoCo **free-drop diagnostic**, run a clock-only case for
at least one simulated second, then check the recorded drop independently.
This case has no arm or pickup command. The solver uses convex mesh hulls
and 0.5 ms internal steps. Each 10 ms macro step advances 20 substeps.
Check the solver and version in `hello.json`. The recorded contact counts
and 0.5 s settling window do not establish substep impulses.

```bash
"$P/run.sh" /usr/bin/python3 "$P/simulation.py" --domain 88 --newton-assets "$ASSETS" \
  --build-receipt "$BUILD" --newton-clock-steps 100 --evidence "$OUT/drop"
"$P/run.sh" /usr/bin/python3 "$P/check_drop.py" "$OUT/drop"
```

### Historical evidence and offline readers

`accept_simulation.py` still reads historical Gazebo, Newton and Isaac Lab
evidence. These identities exist for read-only replay. Use the compatible
recorded prefix and assets. Keep every original exit, refusal and seal.
For an archive predating run IDs and seals the checker derives `legacy-`
plus the manifest digest. Omit `cmp` when no original receipt exists.
Missing or changed seals on modern runs fail verification.

Archived Newton declared-size evaluations require
`--newton-eval-assets "$ASSETS"` with the original package. Check
`mode=declared_size` and `size_source=eval_perfect_geometry` separately
from measured `production`. The historical V1 single-box floor audit requires
positive held clearance and a completed return. From five seconds after release
it checks tilt within 1°, horizontal drift within 25 mm and centre height
0.63–0.70 m. From eight seconds it checks mean floor load 78.4 ± 1 N.
The audit covers the recorded duration. Historical reference captures,
`contacts.bin` and associated per-step hashes stay with those worlds.

## Evidence retention and replay

Follow the [evidence rules](../../.cursor/rules/debug-evidence.mdc). Freeze
the case, inputs, tool versions and dump matrix before scoring. Preserve
successful and failed runs, including partial records. Keep original logs,
process exits, commands, environment and revision, raw capture, configuration,
digests and judge outputs together. Record thresholds, disk and time budgets,
overhead, missing inputs and replay commands. Use a new directory for any
repeat or focused diagnostic. Keep truth and reference files separate from
measured inputs. Never edit, reseal or restore files inside an original world.

### Storage and failure windows

The case limit defaults to 8 GiB for one box and 32 GiB for larger or uncapped
runs. `--case-disk-limit-gib` accepts 1–128. An optional
`--campaign-disk-limit-gib` accepts 1–384. Supply `--campaign-root` as an
ancestor of the world to account across nested runs. Otherwise the scope
is its parent. The collector polls about every ten wall seconds and checks
20 GiB of free headroom. Polls can overshoot. Before starting, create any
campaign logs and helpers. During collection write only inside the active
run or outside the monitored tree. New siblings can trigger
`CONCURRENT_CAMPAIGN_WRITER`. Resource exhaustion stops the run.

For more than two requested boxes and for saturation, the runner gives
the driver a 25 s wall allowance for post-failure capture. The wait tracks
five simulated seconds of RGB, depth, camera info, joints and TF per topic.
Retain the ten-second prehistory, clock brackets, trigger, stage journal,
`failure_post_capture`, exact CDRs and observer indexes and blocks. Check
the bytes and the recorded join identities. For saturation, combine the
immediately preceding terminal ring with the final arrival ring. Match
the five streams to their original CDR timestamps and reject any gap over
one simulated second across the requested window. The driver freezes the
final ring's `/clock` sample on receipt of the failed Prepare response,
before writing the response. The later of that tick and the latest
admitted sensor stamp sets `trigger_source_ns`. The judge uses physical
step receipts to cover ten seconds before the server response through
five seconds after the driver received it, including ticks in flight.

For saturation, the driver opens the release window on
`apply_release_and_validate_retreat` feedback. This checkpoint runs even
when a fresh top observation makes another camera view unnecessary.
Feedback can cross a simulation tick. The judge uses physical step receipts
to locate both the executor checkpoint and the driver's trigger. Window
bounds use integer source nanoseconds. Before rotating the recorder, wait
for the first sample strictly beyond the upper bound on all five streams.
The 25-second wall deadline starts at completion of `return_pick_ready`
and includes recording and lock acquisition. The cycle and recorder must
agree on the wait interval and outcome. This mode excludes the driver's
`--capture-operation` flag.

Check both rings of each completed load. The judge compares image bytes and
intrinsics with the recorded exposures and joint positions and velocities
with the step at each source timestamp. It recomputes all six dynamic
link transforms from that step and the frozen robot description. It
decodes every VacuumCommandV2 request and response and compares each
with its execution journal, pickup identity and physical transition.
Missing topics, dropped records,
clock resets, writer failures or incomplete windows fail capture. Preserve
the original refusal even if capture also fails. Earlier short runs and
startup failures may lack a full window.

For the saturation LiDAR stream, the first 100 ms initializes sampling.
Each subsequent complete 100 ms interval contributes one acquisition,
including intervals without a finite return. The judge derives the final
expected frame from the recorded step count and time step. It checks the
acquisition timestamps, joint motion, sampler and loss counters against
the physical trace. A partial final interval adds casts only. Keep the
frame receipts and summary together. The receipts include wire hashes
but do not retain the full raw point clouds for rehashing.

Each observer ring permits 512 MiB of raw data including queued and in-flight
records, at most 65,536 rows, 32 MiB per record and a 16 MiB index. The
multi-arrival operation window has a 384 MiB disk allowance. Its separately
reserved terminal ring has 256 MiB. The post-place window retains ten source
seconds on either side plus boundary samples. The terminal ring continues
through return and freezes on completion or failure. Retain both windows
for every applicable cycle, including `observer_failure`, `observer_boxN`
and the corresponding `_terminal` directories. Payload limits do not bound
total process memory.

### Step evidence

Each acknowledged step contributes one compact JSON record to `steps.chunks/`.
A Zstd frame contains at most 250 records. The writer submits partial frames
on the first step after five wall seconds and drains on exit. It syncs frames
before indexing them in `steps_index.jsonl`. The watchdog follows complete
entries. `complete.json` binds the final index digest, counts and format
`luggage.steps.zstd/1`. A missing close receipt, truncated index or mixed
legacy and chunk formats fails verification. Install Python `zstandard` or
`/usr/bin/zstd`. Retain all frames, indexes and the close receipt alongside
`camera.jsonl`, `lidar_frames.jsonl`, `lidar_summary.json`, `cycle_entities.jsonl`,
`vacuum.jsonl` and applicable truth and operation traces.

Use `luggage_newton.step_trace.iter_steps(world)` for either format. Export
verified steps to a new file outside the world. Fields and ordering are
preserved, while JSON spacing may differ from a legacy capture.

```bash
"$P/run.sh" /usr/bin/python3 -c \
  'import sys; from luggage_newton.step_trace import restore_steps_jsonl; restore_steps_jsonl(*sys.argv[1:])' \
  "$WORLD" "$REVIEW/restored-steps.jsonl"
```

### Timing, resources and compatibility tools

Use the [runbook](../../docs/runbooks/sim-chain-development.md) to collect
`process.json`, `samples.jsonl` and `world/` under a fresh probe directory.
For closed samples set `CASE_DIR` to that directory. For historical component
replay set `COMPONENTS` to the original capture and `ASSETS` to its package.
Select the corresponding command for the available material.

```bash
"$P/run.sh" /usr/bin/python3 "$P/resource_probe.py" --case cycle --replay "$CASE_DIR"
"$P/run.sh" /usr/bin/python3 "$P/chain_timing.py" "$CASE_DIR" --recheck
/usr/bin/python3 "$P/resource_probe.py" --case assets --assets "$ASSETS" "$COMPONENTS"
/usr/bin/python3 "$P/resource_probe.py" --case engines --assets "$ASSETS" "$COMPONENTS"
```

The component archive covers 28 sensor windows and 19 physics windows.
Earlier process formats cannot recover unrecorded birth times or subscriber
latency. CPU 100% represents one logical core. GPU utilization is board-wide,
while memory is sampled for the process tree. Do not sum per-asset rendering
costs. Record elapsed time, real-time factor, missed samples and overhead as
diagnostics. A failed process may have an unqualified completed prefix.

### Historical campaign interpretation

Keep the frozen inventory and replay inputs with the original workload.
For older Stack14 or synthetic preload cases this includes the case ID,
private world hash, static or dynamic setting, source transforms, initial
and final map snapshots, LiDAR acquisition receipts and view selection.
The old Stack14 A–G layouts contained 0, 1, 4, 12, 12, 12 and 10 preloaded
boxes respectively. Never feed the scoring geometry back into online
placement. Preserve separate records for observed, verified and declared
initialization. The old full-volume gate and a V2 partial-map result have
different scopes.

For archived native recorder runs, retain the original sensor bags,
snapshot acknowledgements, reference audit, metrics trace and serialized
requests. A snapshot acknowledgement cannot repair a missing frame.
Separate early unstarted sessions and recovered pre-pick refusals from
terminal failures. A terminal hold still requires a window audit even if a
later summary claims success. A reference with no contact events is
inapplicable only where independent records establish no execution.
Preserve acquisition-specific RGB-D, intrinsics, masks, cloud, joints and
TF. A later frame cannot replace the selected input.

For native preparation journals, preserve the caller terminal and exact
request/scene hashes even on transport loss. The stored request allowance
scales from 256 MiB for 300 s to 1 GiB for 1,200 s with a separate 16 MiB
terminal reserve. The admission replay store has its own 256 MiB limit.
Treat absent server times as unknown. Proposal caches never certify a path.

Keep the original capture format for these additional offline tools.

| Reader | Input and interpretation |
|---|---|
| [capture_contract.py](capture_contract.py) | `--input` JSON with `profile`, optional `observation_sources`, `map_initialization` and boolean `start`, plus fresh `--output`. Checks input compatibility only. A declared-empty map fails a started measured-LiDAR contract. |
| [failure_window.py](failure_window.py) | Historical `--run` with native bag and metrics, fresh `--output`. Bracket the refused stage against joint clocks. Check 10 s before, 5 s after and gaps at most 1 s per required topic. A latched TF or successful snapshot RPC cannot prove coverage. |
| [LiDAR evidence](lidar_evidence.md) | Match raw, admitted, masked and integrated acquisitions to the consumer and observed map. Any-height coverage cannot establish whole-column clearance. Keep [survey audits](uld_scan_audit.md) and their recorded view count. |
| [timing_report.py](timing_report.py) | On compatible journals use `--run`, fresh `--output` and `--boxes-directory` for JSONL and CSV. Preserve all attempts, missing samples and failed requests. Match IK wire sequences and scene identities. Caller-only terminals leave native completion and timing unknown. |
| [joint_capacity_report.py](joint_capacity_report.py) | For frozen fixed sequences retain the original contract, feeder draws, bounds, case order, per-seed results and ledger. The report distinguishes measured and artifact volume, uses exact hull utilization and excludes skips from loaded count. Incomplete sequences cannot establish a fixed-sequence benefit. |

For existing `qualification-campaign-v1` records keep the ordered case IDs,
timeouts, absolute input hashes, argv and evidence path bindings. The legacy
owner expects `driver/manifest.json` at the case root. Its campaign-bound
control file accepts `run` or `stop`. A missing or mismatched control refuses
launch. The owner sends at most one interrupt to its exact child and allows
180 s for cleanup. Preserve its terminal result and logs. A completed list,
a bounded stop or a sequence with skips cannot certify saturation.
