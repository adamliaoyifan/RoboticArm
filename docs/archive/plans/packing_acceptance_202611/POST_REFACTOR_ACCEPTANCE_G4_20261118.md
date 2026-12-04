# 2026-11-18 -- O/RGB-D post-refactor acceptance, generation 4

## Frozen assignment

- Parent: POST-REFACTOR-ACCEPTANCE-20261118.
- Subtask: O-RGBD-INTEGRATION; generation 4; owner test/claude/glm-5.3, CLI claude-code.
- Base revision: 9e8781fa8135c5cee05e37a3b5c8a304606cec70.
- Dependencies: FRAME-INVENTORY-REPAIR generation 1, pass at 81840996;
  ACCEPTANCE-PREREQUISITE-REPAIR generation 1, pass at df5c4e5e;
  RIGID-ATTACHMENT-REPAIR generation 1, pass at 9e8781fa8135c5cee05e37a3b5c8a304606cec70.
- Exact plan revision: commit introducing this file, pinned by dispatch.
- This standalone procedure supersedes gen3 prospectively. Preserve attempt01/02/03,
  their blocked Results and original causal claims; do not rewrite them.

The user authorizes read-only acceptance of the current full-model O/RGB-D
simulation after the attachment repair and retained prerequisite repairs. Claude may build with existing tools,
run the commands below, and write evidence/reports/role notes. Claude must not
modify source, tests, scripts, configs, IDL, models, dependencies, thresholds,
profiles or installed files manually, add links/overlays, or fix failures.
Evidence-only collection/statistics code must be archived and must not replace
or inject product behavior. Record confirmed defects and suspicions separately.

Scope is one carryon×3 observed simulation, not hardware qualification, independent
G/Livox/Atlas certification, density optimization, ten-box or capacity evaluation.
Current model/scene/Atlas identity and all selected-path safety gates still apply.

## Fixed workload, identities and resources

Use workspace install-production through scripts/production/run.sh. Resolve
PROFILE from the installed luggage_gazebo share/config/joint_operation.profile.yaml.
Require byte equality to its current source and archive both identities.
Keep joint_operation/observer/rgbd/ogre, full S20/model/ULD, GUI=false/RViz=false,
0.02m O resolution, carryon, yaw=0, XY jitter=0, profile execution budget 600s,
eight refreshes and at most three post-place views. Change no geometry, clearance,
release/support threshold, ordering, render/backend or future-box information.
DEPS=/home/adamliao/.cache/elfin-semantic/20261112-operation-g1; require the existing
DEPLOYED.json, dependencies and weights, without deployment or substitution.

A is a fresh absolute docs/status/evidence/post_refactor_acceptance/20261118/attempt04.
Create A/offline, A/native and A/diagnostics, but not A/build or the fresh runner
evidence directories. Never overwrite previous evidence. Budget: build 1800s;
CP2 1200s; fresh native fixture, if needed, 1200s; each diagnostic 120s; CP5 startup
600s plus at most 90s cleanup; CP6 total 3600s including startup/capture/cleanup.
Retain at most 96GiB, require >=100GiB free before running. Build evidence <=2GiB,
each offline/native scope <=4GiB, each CP5/CP6 campaign <=32GiB. A size/capture
failure stops; do not truncate replay-critical inputs or delete others' data.
Queue behind foreign native/sim work; stop only owned processes.

## Checkpoints and decisions

| CP | Workload / procedure | Required observation |
|---|---|---|
| CP0 | Freeze actual source, dirty bytes, tools, rules, profile/dependency and environment; compare against repair evidence | No unexpected drift from the recorded pre-existing dirty inputs plus committed repair. Archive actual bytes, SHA-256 inventory, model/environment and commands. Slot free; no foreign process stopped |
| CP1 | One production build and install audit | build passed=true/exit0, concurrent_changes=[]; 264/264 install checks, seven production imports plus placement/spawner scripts and native attachment helper match their source/build; all 12 retired IDL exports/definitions absent from active install. Unreachable backup prefixes remain debt, not a cleanup action |
| CP2 | Independently compare collect/execute parent identities to cp2_expected_final.json, then execute fixed set | Exactly 515 parents, zero fail/error/skip or nested failure elements. Count subtests separately; no failure may be hidden by a passing parent |
| CP3 | Reuse archived native observations only with fresh identity/dependency proof; otherwise run the same 11 native cases once | 11/11, zero skip, requests/responses joinable and no owned residuals. Record evidence_reused and new_runs. Synthetic robot fixture scope stays explicit |
| CP4 | Frame baseline/migration, call routes and three launch show-args probes | baseline exit0, 50/50 geometry; migration exit2, baseline_pass=true, migration_ready=false, 27 pending. Selected-path wiring must pass; unrelated hardware executor debt stays recorded |
| CP5 | Production rehearsal coordinator, wall-clock budget | STARTUP_READY, zero scored work, O+RGB-D/full-model and unique owners, complete nonempty required sensor capture, zero residuals. Retain every failed attempt and reason; unknown/incomplete/unsafe failure stops |
| CP6 | First scored campaign in a fresh world, carryon×3, with only the pre-driver exception below | runner and driver THREE_BOX_PASS/exit0, all 3 boxes complete, each adopted request/candidate/plan/action/release/post-observation trace joins, existing native/support/envelope/identity gates pass, complete capture and zero residuals |
| CP7 | Per-CP, scoped product and project-debt results | Every result has sample count, reason, identity and evidence; no source/config/tool edits. Missing required selected-path evidence yields not_evaluated/incomplete |

Selected-path failures or uncertain dependency impact stop dependent CPs. The
hardware_pick missing elfin_trajectory_executor and pending global migration
proofs are NOT passing observations. Confirm they remain outside the selected
Gazebo composition before continuing. Their presence alone does not veto a scoped
simulation result. An outer hardware_packing show-args pass does not qualify its
included hardware launch. Never exempt a current frame/safety check as old debt.

The scoped functional gate is an AND over the three observed boxes: each must
pass, no observed failure is tolerated. It is a single workload demonstration;
population reliability, latency SLA and capacity are not_evaluated. N=0 or fewer
than three completed units cannot produce PASS_SCOPED_O_RGBD_THREE_BOX. Startup
counts/rates describe this campaign only, including failures before readiness.

## Commands

Run from workspace root; archive argv, stdout/stderr, exit code and monotonic
interval for every command. Set A and DEPS to the absolute paths above.

```bash
scripts/production/build.sh --evidence "$A/build"
scripts/production/run.sh python3 scripts/production/check_install.py --output "$A/install.json"
```

CP1 imports luggage_mapping.{source,snapshot,observer,grid_g},
luggage_planning.standalone.context, luggage_planning.joint_operation.runtime_ports
and luggage_gazebo.rigid_attachment;
archive resolved paths and byte equality to current source, plus the installed
placement_planner_node.py. Check these 12 retired msg/srv/action types individually
in generated exports/modules and active share definitions: EvaluateCargoViews,
OrchestratorStep, GoToJointValues, AimCameraAtContainer, ValidateMotionSequence,
PickupReady, InspectContainer, VerifyPlacedBox, GetNextSlot, PlanNextCargoView,
OperatorPrompt, LoadTaskStatus. Active stale artifacts stop with
STALE_INSTALL_ARTIFACT; never clean them manually to make the gate pass.

For CP0 compare the selected package sources to the exact frozen hash keyset in
`docs/status/evidence/rigid_attachment_repair/20261118/build04/manifest.json`
(`source_after`). The committed repair is the declared code delta from GEN3;
never treat its intentional differences as unexpected drift or silently permit
other source changes. Also freeze scripts/production, active profile/dependencies,
the native helper binary and its resolved shared libraries. Archive current dirty
bytes/deletions and the entire selected input set, detecting new files and later
drift. Source_identity.json binds the clean build-to-source comparison. Subsequent
agent/evidence/plan-only changes are allowed only with their exact paths recorded.

CP2's authoritative file list and expected parent IDs are in
`docs/status/evidence/rigid_attachment_repair/20261118/checks/cp2_expected_final.json`
at the base commit. It contains GEN3's original 455 identities plus 60 affected
attachment, native boundary, entity replacement, release and spawner identities.
Synthetic native controls compile a test-only ECS peer through CMake in the fresh
basetemp and invoke the installed helper; they launch no Gazebo, do not count as
product units, and may not be skipped. Preserve generated cases/build diagnostics.
Read test_files into a Bash array TEST_FILES without altering or filtering it.

```bash
scripts/production/run.sh env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  python3 scripts/production/test_source.py --collect-only -q "${TEST_FILES[@]}" \
  -o cache_dir="$A/offline/collect-cache"
scripts/production/run.sh env OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 \
  python3 scripts/production/test_source.py -q "${TEST_FILES[@]}" \
  --basetemp="$A/offline/cases" --junitxml="$A/offline/junit.xml" \
  -o cache_dir="$A/offline/pytest-cache"
```

CP3 compares actual installed native/O executable and shared-library bytes,
generated interfaces, fixture source/model/config, runtime environment and command
dependencies against attempt01 and attempt02/native/identity_proof.json. Reused
observations remain old: 11 cases, 383 CDR records, 46 request/response pairs.
Missing old hashes require an explicit source/install/dependency argument, not
today's hash relabelled as original. If proof is incomplete, run the fixture once:
domain175 must be free; use production/run.sh env with JOINT_NATIVE_ENDPOINT_EXECUTABLE,
JOINT_NATIVE_CONNECTOR_EXECUTABLE, JOINT_NATIVE_CERTIFIER_EXECUTABLE set respectively
to install-production/luggage_planning/lib/luggage_planning/{grasp_local_check_node,
snapshot_joint_path_node,validate_route_node} absolute paths, and
JOINT_ENDPOINT_EVIDENCE_DIR="$A/native/owner". Collect and execute
src/luggage_planning/test/test_joint_operation_observer_native.py through
scripts/production/test_source.py, retaining JUnit/basetemp/logs. No concurrent sim/native
test; missing binaries or evidence stops. No skipped fixture can qualify CP3.

```bash
scripts/production/run.sh python3 scripts/check_frame_contracts.py --mode baseline --output "$A/frame-baseline"
scripts/production/run.sh python3 scripts/check_frame_contracts.py --mode migration --output "$A/frame-migration"
python3 scripts/joint_plan/audit_call_routes.py --output "$A/diagnostics/call_routes.json"
scripts/production/run.sh ros2 launch luggage_planning hardware_packing.launch.py --show-args
scripts/production/run.sh ros2 launch luggage_planning hardware_pick.launch.py --show-args
scripts/production/run.sh ros2 launch luggage_planning joint_operation_prepare.launch.py --show-args
scripts/production/run.sh python3 scripts/production/rehearsal.py \
  --evidence "$A/startup" --semantic-deps "$DEPS" --build-receipt "$A/build/manifest.json" \
  --profile-config "$PROFILE" --wall-time-s 600 --cleanup-time-s 90 \
  --domain 7 --occupancy-backend observer --observation-sources rgbd
```

Only after healthy CP5 and teardown, invoke CP6 with a new directory THREE:

```bash
scripts/production/run.sh python3 scripts/production/simulation.py \
  --evidence "$THREE" --semantic-deps "$DEPS" --build-receipt "$A/build/manifest.json" \
  --profile-config "$PROFILE" --domain 7 --occupancy-backend observer --observation-sources rgbd \
  --capture-suction-inputs --start --three-box --failure-hold-s 25 --prepick-replans 0
```

## Attachment-specific evidence

Do not repeat the maintainer's native repair cases. Their native04 callback
fixture uses real Fortress physics with fixture spawn/remove commands; it does
not qualify ROS dispatch, RGB-D load, ULD settling or three-box execution. CP6
must exercise those actual production boundaries. Hash the installed helper and
its dependencies before/after CP5/CP6 and retain its frozen source/build binding.

For every reached attachment, archive the resolved operation_run_dir's
physical_attachment/<model> directory, including reservation, replacement report,
attach/detach process.json, complete diagnostics, native_events.jsonl, request and
baseline/latest protobuf states, and released.json when confirmed. Join model and
attempt identity to the vacuum/action ledger and observed cargo generation. A
successful carry requires one injection_submit and one exact fixed joint between
the frozen current parent/child link IDs; successful release requires confirmed
joint removal before entity handover. A failed/unknown operation must remain a
refusal; the evaluator may not inject, retry, clear or finalize it manually.

Record acknowledgement status separately from actual-state confirmation and native
stage durations, including missing/unreached stages. No ambiguous path observed
means zero live ambiguous-path samples, not an improved failure-rate claim. Old
GEN3's historical service nonresponse is still unresolved, not proven congestion.
The 12s carry and 9s release producer bounds are shared inside existing 15s/12s
consumer waits; no timing/profile edits are permitted. Report intervals only where
captured, with unassigned time explicit. The helper's read-only full world state
is physics-actuator evidence, never a planning/observation replacement.

## CP6 pre-driver exception and stopping

One scored campaign is authorized, not one environment-process invocation.
Before the first invocation record a monotonic pre-driver launch deadline of
600s and the total CP6 deadline of 3600s. Use fresh A/three_box_start01, 02, ...
directories and archive each command/result. No new launch after either deadline;
an in-flight startup retains the existing runner's 180s startup deadline and
owned cleanup, all within the total CP6 resource limit. This is a bounded launch
window, distinct from CP5's interrupting 600s coordinator deadline.

On any completed failed invocation, FIRST preserve/inspect its manifest, runtime
ledger, launch log and controller-manager request/result. Retry the same frozen
command only if ALL hold: no manifest stage named driver ever began; zero product
cases/cursor advance is evidenced; failure is exactly the documented connected-to-
service/no-Received-URDF plus CONTROLLER_MANAGER_SERVICE_UNAVAILABLE symptom;
capture_complete=true, missing=[], residuals_after=[]; all frozen hashes match;
both deadlines permit another launch. Record the failure as a startup observation,
never erase it or infer the underlying transport cause. If any condition cannot
be established, stop with not_evaluated/incomplete; this is not a product failure
rate sample. Do not modify a seed, cursor, input or revision to retry.

The first manifest driver stage conservatively consumes the single scored-start
budget. After that boundary, no relaunch, repeated box, world reset, second scored
campaign or manual recovery is permitted, regardless of final success/case count.
Failure stays fail/incomplete. A lost capture, artifact drift, residual or unrelated
error also stops. The evaluator only reports; repairs return to the maintainer.

## Metrics, evidence and final report

Record per box: measured dimensions/grasp; generation, request, candidate/branch,
map source/revision/content, model/scene, plan/action; preparation, execution,
release and observed post-place result. Adopted targets must be traceable.
Report candidate counts by floor/layer, deep region and orientation at generation,
admission, retention, attempted search and adoption; separate candidate and branch
failures (geometry/unknown/support/envelope/order/budget/IK/local/whole-chain).
Missing history stays unknown; unattempted is not unreachable. Explain third-box
floor-candidate disposition only as far as records establish it.
Report completed count, first stacking, observed utilization/support/clearance with
formulas, denominators, frames and measured/nominal sources; insufficient data is
not_evaluated. No new 60%, 3cm or 0.85 requirement. Targets do not fill unknown maps.
Time startup/init, per-box preparation/execution/return/capture and available
sub-stages; union concurrent intervals and show unassigned time. Report capture
overhead; do not reuse historical 453s as a current measurement or latency gate.

| Boundary | Always-on trace | Failure preservation and inspection |
|---|---|---|
| Build/install/CLI | commands, inputs/outputs, imports and hashes | Complete command interval, original diagnostics, source/archive and manifests; JSON/text/tar, <=2GiB build and <=4GiB offline; inspect receipts and JUnit identities |
| Native/map/planning | request/candidate/branch, source/model, stage result and time | Fixture/scene/ACM/lease and native CDR inputs→outputs, chosen trajectory and reasons; JSON/CDR/NPZ, <=4GiB native or live budget; deserialize offline and join by IDs, never replay to a live robot |
| Perception/observation | acquisition/generation/stamp, validity/refusal/queue and timings | Exact selected RGB/depth/intrinsics/TF/mask/cloud and detector diagnostics; selected acquisition retained, existing 512MiB ring's actual first/last timestamps through existing failure hold/flush; rosbag/NPZ/JSON within <=32GiB/campaign; bag info and selected-input audit |
| Execution/commit/post-place | action/feedback, barriers, attach/vacuum/release and measured map result | Full action goal→result events/trajectory/actual joints and post-place evidence, sensor window as above through existing 25s hold/flush; JSON/CDR/rosbag within live budget; cross-check runner/driver/action identities and results |

Every run has T0 identity/config/command/clock/size/hash manifest. Preserve failed
boundary payloads before teardown; missing data cannot be replaced by a summary.
Measure ring duration and whether it covers observed TF/observation joins; empty
startup sensor capture may be inapplicable only before sensors start, never for
healthy readiness. No T3 instrumentation or new action/view is authorized here.

Deliver REPORT.md, summary.json, per-box JSON/CSV, issue ledger, timing intervals,
archive inventory/hash and a test role note. Update the existing report index and
reply in this generation's thread. Report scoped_verdict, startup_attempts with
all failures, and whole_project_verdict/debts separately. A scoped pass permits
task outcome pass with PASS_SCOPED_O_RGBD_THREE_BOX only when every in-scope CP
passes; unresolved hardware/global migration keep whole_project_verdict=incomplete.
Otherwise close blocked. No statement of full-project, hardware, reliability or
capacity qualification follows from this task.

## Pointers

- docs/architecture/validation.md
- .cursor/rules/sim-lifecycle.mdc
- .cursor/rules/debug-evidence.mdc
- .agents/skills/elfin-regression-closure/SKILL.md
- scripts/production/SIMULATION.md
- docs/status/evidence/acceptance_prerequisite_repair/20261118/verification.json
- docs/status/evidence/rigid_attachment_repair/20261118/checks/cp2_expected_final.json
- docs/status/evidence/rigid_attachment_repair/20261118/verification.json
- docs/status/evidence/rigid_attachment_repair/20261118/REPORT.md
