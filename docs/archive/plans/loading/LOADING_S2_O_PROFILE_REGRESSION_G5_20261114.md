# Full-model O production-profile regression generation5 after normal pickup recovery wiring

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-O-PROFILE-REGRESSION
- owner: eng/codex/gpt-6
- base_revision: d47a345f99fa2a8eee3d0c0eecbad5819731b1a5
- depends_on: S2-VIEW-CYCLE-INTEGRATION
- artifact: normal observed pickup preparation/recovery adapter;544source/106installed passes,229install checks

## Purpose and scope

Read-only certification of the actual installed complete-operation entry at the
current production profile. Prior coarse toy-fixture failure remains a legitimate
collision counterexample at0.1m O plus default0.05m margins, reproduced before/after
S2 changes. Do not tune or reinterpret it as production-model success. No product,
perception, map, margins, ordering or sensor suppression change during this run.
This nominal regression does not certify active-view recovery or same-box matching.

## Frozen workload, environment and procedure

One exclusive Gazebo Fortress full S20+sensor+panel+ULD/controller stack, installed
production prefix, ROS_DOMAIN_ID7, no GUI/RViz. Use existing joint_operation profile:
2cm native O, horizontal2cm/vertical0 extra O expansion, RGB-D, atlas binding as
actual launch reports. One initial-empty declaration then exactly floor/floor/stack,
three sequential boxes, current catalog fixture and zero yaw/jitter from profile.
No caller-chosen placement coordinates or planned-slot OCC. Sensors/placement read
measured inputs; physics/GT recorder is separate and never online authority.

Source/build: ../20261114/build_34_view_cycle_final/manifest.json must pass and every
source_after hash must match. Current commit and all foreign dirty changes archived
by the existing runner. Source changes during the campaign invalidate it. Verify
229 installed parity checks; dependency DEPLOYED.json must exist and own loader
validation must pass. No second sim; missing readiness is an unscored startup
failure, not a consumed box. Repeat startup only after complete failed evidence
and clean teardown; existing driver readiness must prove one clock publisher,
active controller and real sensor messages. Any attempted scored box fixes this
revision/workload: no blind restart or product edit to salvage the same witness.

Exact command:

```
scripts/production/run.sh /usr/bin/python3 scripts/production/simulation.py --evidence docs/status/evidence/loading_tolerance_go/20261114/o_three_box_12 --semantic-deps /home/adamliao/.cache/elfin-semantic/20261112-operation-g1 --build-receipt docs/status/evidence/loading_tolerance_go/20261114/build_34_view_cycle_final/manifest.json --start --three-box --capture-physics
```

Readiness-only client precedes scored driver inside this runner. Existing watchdogs:
readiness180s; driver3*900s at prepick_replans0; per-operation actual budgets unchanged.
These are diagnostic work bounds, not an adopted production SLA. Observe the same
live process handle until terminal. Teardown uses runner-owned process group via
scripts/stop_sim.sh; require exit0 and no residuals before next source edits.

## Acceptance and aggregation

Functional witness: root+driver THREE_BOX_PASS, three actual status4 terminal Action
results COMPLETE/success/motion_terminal, no held payload, bound O source, same
epoch, observed_revision>0 and floor/floor/stack modes. Exactly three completed
boxes; initialization only once; no planned-only map success. Every native/scene/
controller/event barrier remains active. Record atlas binding and actual use;
missing/mismatched atlas is explicit and cannot satisfy final atlas qualification.

AND across the three required units is completion of this one requested job, not
an estimate of a production per-box success probability or three-consecutive rate
claim. No production reliability threshold is set. A required false terminal,
missing result/capture, source violation or forbidden recorded moving contact
fails this witness. One sample per required box; zero samples=not_evaluated.

Physical model coverage/contact results are separate: preserve original measured
and reference geometries and maximum excess; do not infer real error from sim or
convert functional success into hardware qualification. Missing physical samples
are not_evaluated. Captured forbidden robot/cargo/ULD collisions or penetration
cannot be called functional success; support/suction/allowed final side contact
are classified explicitly from original pair/phase evidence. Preserve prior
coverage failure as an open issue even if this functional witness succeeds.

## Dump matrix and health

| Boundary | T1 | Failure/T2 | Window | Format/cap | Inspection |
|---|---|---|---|---|---|
| source/startup | revision/hash/PID/readiness | launch/source/build/deps/typed controller-manager replies | startup phase | archived source+logs,128MiB | runner manifest and startup JSON |
| acquire/prepare | task/acquisition/domain/stage/time | exact RGB-D/TF/joints/detection/domain, frozen selected frame, scenes/IK/native requests/responses | each selected box plus25s failure ring | gzip/CDR/bag,2GiB | audit_run.py+stage receipts |
| execute/release/observe | phase/source/result | all knots/controller/vacuum/map-source barriers and actual post-release evidence | one box, failure25s | gzip/CDR,1GiB | typed action audit/native contacts |
| physics reference | body pairs/stamps/excess | separate pose/contact/coverage files, never fed to planner | each box | JSON/CDR,512MiB | physics summaries + phase-correlated contacts |

Total cap4GiB this run; expected debug capture overhead reported, no latency claim.
Retain every attempt with fresh folder names; no overwrite/deletion of failures.
Capture health requires complete joinable raw/source/model/scene boundaries,
hash-valid gzip/raw records, snapshot flush receipt, terminal workers, teardown0,
source drift[] and residuals[]. Existing audit_run.py must show hashes_pass and
functional_action_contract_complete true. Supplement full-model/atlas/profile/
physical analysis in separately hashed artifacts, never rewrite original verdicts.

## Generation5 boundary

Current normal adapter and fresh multi-object join must preserve healthy nominal
flow: no recovery config is supplied, so no extra-view effects occur. This run
is an O nominal regression only; active-view recovery remains not_evaluated.
Original actor/camera/physics work, placement order and budgets are unchanged.
Run the built-in read-only readiness rehearsal, then at most one scored job. A
startup failure is unscored and must be captured/cleaned before any startup repair.
All original failures and run11 remain; no post-score tuning to obtain success.

Use existing audit helpers under docs/status/evidence/loading_tolerance_go/20261113
(audit_run.py, review_sampled_containment.py, review_recorded_contacts.py,
review_operation_costs.py) with explicit fresh paths. Audit inputs first; absence
is not_evaluated. Require all twelve production package sources frozen throughout.
The original nominal full model and Atlas must still bind to actual runtime
identities. Separate +5.32mm historic coverage issue remains open regardless of
this sample. Compact/deep-first stacking review is not altered in this campaign.
