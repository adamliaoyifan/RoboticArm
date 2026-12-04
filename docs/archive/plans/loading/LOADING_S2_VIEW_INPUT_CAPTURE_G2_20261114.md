# Selected-input capture on every authorized observed cycle

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-INPUT-CAPTURE
- generation: 2
- owner: eng/codex/gpt-6
- base_revision: 45ce20f4b42b42a1c90de3a3cd2536f62b3fb337
- depends_on: S2-VIEW-CYCLE-INTEGRATION

## Measured defect and scope

Full-model raw acquisition15 completed its real whole-operation Action and saved
one exact consumed suction case. However,OperationSimDriver constructs raw
AcquisitionCapture only for three_box. Single-box normal planning uses the same
ObservedPickupPreparation,so no selected raw window was exported. The optional
audit found zero directories and returned NOT_EVALUATED; the aggregate runner
still reported FULL_CYCLE_PASS. This is an instrumentation/wiring failure; retain
original run and don't label acquisition acceptance passed.

Enable raw selected capture for every explicitly started driver cycle,regardless
of single/multi-box mode; readiness-only remains passive. Do not change detection,
planning,trajectory,event,map or recovery policies. The existing bounded memory/
per-acquisition capture and after-view rearm/export logic stay owned by their
current modules. Keep the optional exact-input mode and default environment.

The audit must enumerate actual selected top_domain CDR receipts,not only existing
raw directories. Each selected domain stamp requires its exact raw acquisition
manifest and consumed-input case; deduplicate repeated identical receipts.
Missing directory must be INCOMPLETE even if zero directories were found.
No selected domain remains NOT_EVALUATED. Existing identity/depth/hash checks stay
active. Never infer an image/TF window from copied later images. Exceptions still
cannot skip owned teardown.

## Acceptance and procedure

Finite AND mechanism conformance,not a per-box reliability estimate; >=1sample
per branch,zero=not_evaluated. Real driver constructor tests for authorized single,
authorized three-box and readiness use actual ROS bindings/node construction with
site/config fixtures,no simulator. Verify actual sensor subscription callbacks
can place exact-stamp input bytes in the selected capture for both authorized
modes,and readiness has none. No request to detect/move is sent during construction.
Test actual selected-domain CDR without raw directory is INCOMPLETE;domain+raw+
consumed capture passes;different selected stamp refuses;duplicate receipts don't
create duplicate expected windows;zero selected domains is NOT_EVALUATED.

Run source and installed behavior for new constructor/audit cases plus existing
driver/capture/recovery/simulation checks. Installed constructor imports the actual
installed driver script; fixtures alone may come from test directories. Require
all named cases,0fail/unexpected skip,and before/after source hashes equal. Save
CDR/NPZ/JSON/fixture configs,logs,exact command/JUnit/revision/dirty/imports in fresh
numbered evidence folders. Build all12packages/check_install before installed
gate; commit owned narrow changes and closest README. No scored sim is required
for this repair unit. Apply new audit read-only to run15 and require it to expose
the previously missing window,while preserving operation Action success.

Live single-box capture will be requalified during the next full-model triggered
recovery witness; don't spend another unchanged nominal cycle just to mask run15.
Exact consumed run15 suction and recomputed-top control already reproduce its
archived domain digest. Five of six declared dropout patterns issue real production
unresolved-contact proposals and conditional information needs;this prepares a
fixture,not full owner/motion qualification. Original broader raw matrix remains
explicitly partial pending additional real acquisitions.

## Evidence and bounds

Whole finite gate256MiB,unchanged8s/256MiB input ring and8frame/16case consumed
capture bounds. T1/T2 per selected case:actual typed domain+raw CDR,instance/stamp,
input hashes/configs,NPZ,constructor subscriptions/callback records,decision and
failure reason;whole finite case retained before fresh run. Startup wiring tests
must exercise behavior,not source text. No source mutation during an installed or
scored gate. Historical raw15/run03 capture failures stay durable; no perception
threshold,motion,margin,packing order or hardware accuracy claim.
