# S3 current O full-model regression after bounded connection repair

Owner eng/codex/gpt-6; parent LOADING-TOLERANCE-GO-20261113;
subtask S3-O-REGRESSION generation2; depends_on S3-CONNECTION-REPAIR;
base/plan revision ac45f3b73a858d2ca534e21bda43edba3dd03275.

## Scope and frozen procedure

One default production installed full S20+sensor+panel+ULD Gazebo job, observed
RGB-D/native2cm O, floor/floor/stack, existing fixture/yaw/jitter, no caller slots,
no planned OCC, no estimator/fusion/margin/release-height/scoring edits. Verify
current build66 source_after bytes and installation qualification. Foreign dirty
baseline archived unchanged. No application edits during this run. Bind current
full model/scene and qualified operation Atlas from actual launch and traces;
no fallback IK re-labelled Atlas success. Historical envelope issue remains open.

Run command, relative to workspace:

```
scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py --evidence docs/status/evidence/loading_tolerance_go/20261114/o_connection_repair_23 --semantic-deps /home/adamliao/.cache/elfin-semantic/20261112-operation-g1 --build-receipt docs/status/evidence/loading_tolerance_go/20261114/build66/manifest.json --start --three-box --capture-physics --capture-suction-inputs
```

Exclusive domain7, GUI/RVizfalse. Check sim/bridge processes and prior clock via
runner persistent readiness participant. Existing readiness-only driver precedes
scored driver; exactly1clock and active controller/sensor messages required.
Startup180s; pre-scored deterministic startup rehearsal loop at most600s wall,
new folders and complete failed capture/teardown each time. No restart after first
box attempted. Three-box driver2700s diagnostic bound, not production SLA.
Use existing runner handles; observation timeout is not process termination.

## Decision-complete finite acceptance

1. Root and driver THREE_BOX_PASS; exactly3 actual Action terminal results
status4/success/COMPLETE/motion_terminal and may_have_payload=false; actual
floor/floor/stack placement confirmed by separate physical reference.
2. Exactly1explicit empty initialization. Bound O identity/native2cm/current
model/scene across all3; actual release observation feeds subsequent box;
unknown, support, full model/payload/native/controller/event barriers retained.
3. All3 preparation traces contain QUALIFIED_PROPOSALS with qualified current
model/scene identity; online refinement/fallback reported separately.
4. Zero forbidden recorded robot/cargo/ULD moving collision pairs; distinguish
allowed suction/support/final-side contacts. At least1loaded reference pose per
box. Sampled envelope excess has its own pass/fail/not_evaluated result and is
not evidence of real sensor error; do not tune product to pass it. A forbidden
collision/penetration cannot count as full success.
5. T0/T1/T2 complete and joinable, original CDR/gzip hashes valid, source_after
no drift, snapshot flush success, owned workers terminal, teardown0/residuals[].

AND over these3 required cases qualifies this finite job only, not per-box
reliability; no production acceptable success rate or latency target is inferred.
Missing any required box/result/physical sample => not_evaluated, never pass.
Failure remains preserved and diagnosed before new scored task/revision.

## Capture matrix, budgets, health and inspection

| Boundary | T1 | Failure/T2 | Window | Format/cap | Inspection |
|---|---|---|---|---|---|
| source/startup | revision/dirty/hash/PID/readiness/rates | source archive/build/dependency/launch/control replies | startup phase | tar.gz/JSON/log128MiB | manifest + startup receipts |
| detect/prepare | acquisition/frame/domain/task/stage/latency | exact selected RGB-D/TF/joints/mask/top/detection, scenes/IK/native CDRs | selected frames plus bounded512MiB sensor ring,25s failure hold | gzip/CDR/bag1.5GiB | audit_run.py and suction-input audit |
| execute/release/map | phase/source/terminal/timing | trajectory/controller/vacuum/map pages/current proofs/actual release observation | each3boxes,25s failure hold | gzip/CDR1.5GiB | audit_run.py + typed action and source audit |
| physics reference | pair/phase/stamp/pose | separate actual collision model/contacts and loaded vertices | each box, poses sampled by recorder | JSON/gzip512MiB | review_sampled_containment.py + recorded contact/stack audit |

Per-run total4GiB; retain all attempts, no overwrite/delete of failures. Measure
actual retained bytes and capture errors. Debug capture timing is descriptive,
not speedup evidence. If required stage artifacts absent/truncated/unjoinable,
label incomplete and instrument before retry. Preserve exact failing boundary
and upstream/downstream artifacts before teardown. Sensor ring flush and physics
termination precede owned launch teardown; no interactive world left running.

Post-run read-only audit command:
```
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261113/audit_run.py docs/status/evidence/loading_tolerance_go/20261114/o_connection_repair_23
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261113/review_sampled_containment.py docs/status/evidence/loading_tolerance_go/20261114/o_connection_repair_23
```
Supplement typed terminal/model/Atlas/init/physics and source-drift review under
new run paths. Verify command output paths before executing: never overwrite a
prior artifact. Report exact stages/time and remaining G/common-ingress work.

## Lifecycle

Record role note, claim, run and read-only audit; evidence-only result names
frozen Git revision. No code commit required absent a justified code repair.
Parent full-goal remains open, including common ingress/G init/G full three-box,
continuous-update paging, mixed sources, real repeatability and independent eval.

## Procedure erratum before first launch

Both read-only auditors require --output. Append respectively
--output docs/status/evidence/loading_tolerance_go/20261114/o_connection_repair_23/actions_audit23.json
and --output docs/status/evidence/loading_tolerance_go/20261114/o_connection_repair_23/sampled_containment23.json.
No acceptance, workload, ownership, dependencies or frozen product revision changed.

## Generation2 measured prerequisite

Supersedes generation1 after its complete job22 failure capture and localization.
S3-CONNECTION-REPAIR at ac45f3b73a858d2ca534e21bda43edba3dd03275 passed build66/install66,1277checks per source/install,2499byte comparisons. Exactly2new frozen native attempts yielded1incomplete/1original-scene success; this authorizes finite integration, no reliability claim. New production fallback is enabled by Prepare root defaults (max2attempts); original constraints, map/payload/margins/remaining budgets unchanged. No edits to source during this scored run. Keep both old and new failures; no product restart after box1 starts.

## Post-run contact diagnostic, product source remains frozen

Job23 functional THREE_BOX_PASS but physical gate failed:box2/platform contact
during EXECUTING carry,515.093–520.077s ROS time,4960messages; no robot pair.
Captured successful full carrying scene has ULD/precise first box/pedestal and
O columns, but no pickup_platform. StaticWorldAdmission/scene_manager currently
require/sync only ULD and pedestal. Before any behavioral fix, replay box2's
original controller-sampled carry leg twice through actual native ValidateRoute:
original full scene positive; same scene plus configured static platform negative.
Use exact recorded model/knots/samples, source config-derived platform pose/size,
no physics truth as planning input, no actuator. Budget30s per native diagnostic
query, max30s readiness, fresh files/raw inputs/outputs/source and owned terminal
cleanup. Any missing reply/native contact => diagnostic incomplete. Preserve the
failed physical gate; this reproduction does not turn job23 into a pass.
