# G complete-operation full-model witness — generation 3

Parent LOADING-TOLERANCE-GO-20261113; subtask G-FULL-MODEL;
depends G-PINNED-RETENTION; base/plan revision
f0629629893f3d4a67121f190e696daec13b208b; installed build81.

## Frozen workload and procedure

Full S20, sensors, panel, ULD and pickup platform, same model/scene/native2cm
RGB-D/box fixture as O job27; selected G owner. Exactly three boxes with modes
floor/floor/stack, actual perception, no caller slots/planned OCC/GT online.
No product edits during scored run. G startup rehearsal g_startup_01 already
passed (42 CDRs,23 correct pre-init cloud refusals, clean teardown). Production
runner still requires readiness and controller admission before --start driver.
One exclusive domain7 Gazebo, GUI/RViz off. Initialization explicit once, then
actual observed map affects each next plan. Shared Atlas proposals/current model
qualified; report online fallback honestly. No latency/SLA threshold inferred.

Command:
scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py --evidence docs/status/evidence/loading_tolerance_go/20261114/g_full_model_03 --semantic-deps /home/adamliao/.cache/elfin-semantic/20261112-operation-g1 --build-receipt docs/status/evidence/loading_tolerance_go/20261114/build81/manifest.json --occupancy-backend grid_g --start --three-box --capture-physics --capture-suction-inputs

Startup180s, pre-scored wiring rehearsal bounded600s total; preserve failed
attempt before retry. Three-box driver2700s diagnostic bound. No restart after
first box attempted; failed run remains failure for this revision/workload.
Use same live process handle until terminal; poll timeout is not termination.

## Finite acceptance

Root/driver THREE_BOX_PASS, exactly3 terminal Action COMPLETE status4/success,
no retained payload, correct floor/floor/stack. Actual physics reference shows
third supported on earlier box. Exactly1 accepted initializer, UUID string
identity preserved across G lifecycle, measured observed revisions after release
feed subsequent prepare. Native2cm/full model/static platform retained in all
scene certificates. All3 have bound QUALIFIED_PROPOSALS; identity/artifact matches
and any online-refinement attribution is separate. Zero forbidden recorded loaded
or robot collision pairs; at least1 loaded reference sample per box, missing
sample is not_evaluated. Envelope coverage separately pass/fail/not_evaluated;
known excess cannot establish real error and does not authorize threshold tuning.

T0/T1/T2 hashes and selected acquisition windows complete; actual sensor ring
flush success, build inputs/current revision unchanged, teardown0/residuals[].
AND of3cases qualifies this finite functional/contact witness only, not a
statistical success-rate target. Any missing case/required sample is incomplete,
not success. No per-box reliability target claimed; future production campaign
must define its own sample/acceptance rule.

## Audit and dump matrix

Read-only tools frozen under docs/status/evidence/loading_tolerance_go/20261114/g_full_model/;
review_job.py changes prior O auditor's expected owner to G; action/source contract
checks remain intact. Run through production/run.sh:
review_job.py docs/status/evidence/loading_tolerance_go/20261114/g_full_model_03 --suffix g03
review_departure.py docs/status/evidence/loading_tolerance_go/20261114/g_full_model_03 --output docs/status/evidence/loading_tolerance_go/20261114/g_full_model_03/departure_audit_g03.json
Supplement actual initializer/source refresh CDR and physical ingress receipts
against selected snapshot identities; no ID-only assumption of measured updates.

| Boundary | T1 | Failure T2 | Window/format |
|---|---|---|---|
| startup/source | revision/dirty/model/backend/PIDs/deadlines | source archive, launch/controller typed replies | whole startup,128MiB logs |
| detect/prepare | stamps/frames/task/latency/rejections | selected RGB-D/TF/joints/masks/domain/detection; native scenes/IK/query CDRs | selected acquisitions +512MiB sensor ring,25s failure hold,1.5GiB |
| execute/map/release | phases/identity/terminal | trajectories/controller/vacuum, G summary/dense/source refresh, release observation | three boxes,25s failure hold,1.5GiB |
| physical reference | sampled pose/contact/phase | separate true model vertices/contact ledger | three boxes,512MiB |

Total4GiB, compressed archives, retain failed attempts. Do not tear down before
capture flush, never overwrite evidence. Missing replay inputs require capture
repair before retry. Capture overhead recorded; no speedup conclusion. Runner
stops owned sim on every terminal path, never foreign stack. No perception,
uncertainty, fusion, collision margin, release height or policy tuning for score.

Report first failing boundary with measured facts, competing explanations and
next evidence needed. Passing witness does not close independent Atlas/cache
experiments, compact deep-first policy, mixed sensors/continuous paging or real
ULD/hardware/measurement work in parent goal.

## Generation3 prerequisite and evidence distinction

Supersedes generation2 after actual box1 release followed by page8 SNAPSHOT_EXPIRED;
full-model02 remains incomplete, no physical/perception threshold was changed.
Component f0629629/build81 retains live-token generations under original5s/128/
512MiB constraints. Source/installed each558tests+22subtests pass, including full
1cm/2cm volume bytes across2physical analytical updates with real token clock.
Earlier atomic source commit0cb16249 remains. Same2cm full-model run, not1cm SLA.

Before motion runner repeats readiness. During run no product edits/restarts.
Physical contact/envelope audit separate;7.344mm previous measured simulation
excess remains evidence only, not real accuracy or authority to inflate bounds.
Supplement native execution query audit with decode_execution_queries.py and
per-source measured release verification. Explicitly distinguish no same failure
seen from a statistical success-rate claim.
