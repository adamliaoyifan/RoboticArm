# Current O full-model regression after shared G/O runtime changes

Owner eng/codex/gpt-6; parent LOADING-TOLERANCE-GO-20261113;
subtask S3-O-REGRESSION generation5; depends_on S6-CORPUS-PREPARATION;
base/plan revision 4b66f98d520960320d906d3c0cfb1302fa2f87ed.

## Scope and frozen procedure

One default production installed full S20+sensor+panel+ULD Gazebo job, observed
RGB-D/native2cm O, floor/floor/stack, existing fixture/yaw/jitter, no caller slots,
no planned OCC, no estimator/fusion/margin/release-height/scoring edits. Verify
current build85 source_after bytes and installation qualification. Foreign dirty
baseline archived unchanged. No application edits during this run. Bind current
full model/scene and qualified operation Atlas from actual launch and traces;
no fallback IK re-labelled Atlas success. Historical envelope issue remains open.

Run command, relative to workspace:

```
scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py --evidence docs/status/evidence/loading_tolerance_go/20261114/o_measured_support_28 --semantic-deps /home/adamliao/.cache/elfin-semantic/20261112-operation-g1 --build-receipt docs/status/evidence/loading_tolerance_go/20261114/build85/manifest.json --start --three-box --capture-physics --capture-suction-inputs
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
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261113/audit_run.py docs/status/evidence/loading_tolerance_go/20261114/o_measured_support_28
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261113/review_sampled_containment.py docs/status/evidence/loading_tolerance_go/20261114/o_measured_support_28
```
Supplement typed terminal/model/Atlas/init/physics and source-drift review under
new run paths. Verify command output paths before executing: never overwrite a
prior artifact. Report exact stages/time and remaining G/common-ingress work.

## Lifecycle

Record role note, claim, run and read-only audit; evidence-only result names
frozen Git revision. No code commit required absent a justified code repair.
Parent full-goal remains open, including common ingress/G init/G full three-box,
continuous-update paging, mixed sources, real repeatability and independent eval.



## Generation5 scope and prerequisites

Supersedes generation4 only for latest-revision regression; original O27 functional
witness remains valid at its frozen revision. Build85 has2165unchanged source
inputs, source/installed corpus tests62each; shared runtime comparator previously
qualified684units plus43native/50motion cases in each environment. Diagnostic
selected-input pin source/install101each. No claim that these tests replace this
whole-chain run. Freeze foreign dirty files using existing source archive.

Current G04 second-box refusal is map-age admission after51.55seconds away from
ULD. The user cross-box stationary-map question remains pending. Do not alter
age or static-premise scope in this O run. Measure whether O displays the same
refusal; record actual source timestamps and next-box stage rather than inferring
behavior from the previous revision. This run also supplies current-schema O
records for later offline evaluation; it is not itself an Atlas/cache comparison.

Use existing read-only O auditor with fresh outputs:
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/s3_o_regression/review_job.py docs/status/evidence/loading_tolerance_go/20261114/o_measured_support_28 --suffix 28
scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/s3_o_regression/review_departure.py docs/status/evidence/loading_tolerance_go/20261114/o_measured_support_28 --output docs/status/evidence/loading_tolerance_go/20261114/o_measured_support_28/departure_audit28.json

If complete, use current corpus extractor against this new run and G04 with a
fresh output and verify. If any stage fails, preserve exact diagnostic inputs and
locate first failing boundary before retry. A latest-regression failure cannot
retroactively erase older O27 evidence, and older O27 cannot pass this new run.
No additional product change or restart after a scored box. Stop owned stack on
all terminal paths. Parent remains active regardless of finite-run result.
