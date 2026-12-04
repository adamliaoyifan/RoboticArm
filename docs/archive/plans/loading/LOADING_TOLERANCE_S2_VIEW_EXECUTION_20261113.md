# S2 actual pre-pick view execution lifecycle

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-EXECUTION
- owner: eng/codex/gpt-6
- base_revision: 8060eabe7dffa8f00a618d67bbb88c78b9f64989
- dependency: S2-VIEW-OWNER

## Contract

Add a dedicated pre-pick view Action composed with the existing complete-operation
runtime. It internally prepares from current measured joints, obtains independent
owner provenance and rechecks full O/static/pickup scene plus native path before
controller dispatch. Shared motion ownership, cancellation, durable unresolved
journal and late controller/RPC reconciliation apply. No vacuum/attachment/map
writes, support filling, fusion, perception thresholds or loaded replanning.
A periodic vacuum-state transport sample received after action admission must
report vacuum off and detached; this headerless signal is not physical contact
or suction-certification evidence. Absence/attachment refuses dispatch.

Explicit stable pickup_task_id, max_extra_view_motions, total_recovery_budget_s
and per-attempt budget required. First attempt fixes limits and starts the shared
wall budget (planning included). Durable ledger preserves counts across retries
and restart. Domain-to-task binding prevents renaming the same acquisition to
reset count. Limits cannot be silently raised; no TTL eviction resets budgets.
Capacity exhaustion refuses new sessions. Zero disables. Charge each attempted
controller dispatch, including transport uncertainty, failure and cancellation;
planning/refusal before dispatch charges time only. No production defaults.

Success means exact certified empty motion terminal plus distinct, fresh measured
settling samples; return settled stamp as a lower bound for a future acquisition.
It does not mean useful observation, same-box match or recovery success. Those,
actual-joint reprepare and the triggered full-model/three-box gate remain next.

## Acceptance

Environment source Python + installed Humble interfaces/native workers on domain
175, no Gazebo/hardware; constructed actuator and measured-input fixtures labelled.
One sample per deterministic mechanism; AND conformance, no reliability or timing
claim. At least one trigger for each row, otherwise not_evaluated.

| Mechanism | Required result |
|---|---|
| Ledger | zero, positive, exact boundary, retry/new prepare ID, changed limits, domain rename, restart and total deadline each produce declared counts/refusals |
| Owner receipt | exact retained view roundtrips; forged/expired/replaced input refuses; no CDR-reserialization equality assumption |
| Dispatch | actual native O owner/IK/connection/certification then one exact timed ExecuteTrajectory goal; no vacuum, global replan or map write |
| Admission | loaded/missing vacuum, shared busy, source/scene change, invalid native certificate, stale joints and cancellation before dispatch send zero goals |
| Terminal | success/failure/cancel/late result; uncertain transport holds owner/lock until actual terminal consumed; no automatic resubmit |
| Settling | distinct post-terminal timestamped joints required; missing/moving samples cannot report settled success |
| Regression | existing view owner/motion and complete O lifecycle/preparation native suites pass; build and installed-byte check pass |

Exact procedures: new test_pickup_view_execution.py, test_pickup_view_budget.py,
test_pickup_view_execution_native.py via scripts/production/test_source.py under
scripts/production/run.sh. Evidence runner s2_view_execution_gate.py freezes source,
plan, command/env, dirty diff, raw CDR and worker/controller/owner terminal receipts.
Build: scripts/production/build.sh --evidence <fresh directory>; check_install.py.
Do not edit during verification; source drift invalidates a scored result.

## Evidence dump matrix

| Boundary | T1 | Trigger/T2 | Window | Format/budget | Inspect |
|---|---|---|---|---|---|
| Action/ledger/owner | IDs, reason, counts/deadline | all requests, ledger before/after, retained domain/probe/receipt | one case | JSON/CDR gzip 64MiB/case | pytest + hash inventory |
| O/static/native | source identity, checks | exact O input, scenes, native requests/responses, trajectories | one case | CDR gzip 64MiB/case | archived source + native logs |
| controller/settle | dispatch, terminal, sample stamps | exact goal/result/cancel, measured joints, journal/ownership | one case | CDR/JSON 64MiB/case | terminal and count assertions |

Every attempt retained under docs/status/evidence/loading_tolerance_go/20261113.
Total stage cap 512MiB, gzip level1, no overwrite. Capture is diagnostic overhead,
not a production latency sample. Capture health requires hash-valid complete raw
boundaries, logs, source/no drift, sizes and terminal workers before teardown.

## Pre-seal boundary clarification

If an unexpected attached/vacuum-on sample arrives after dispatch, stop and
retain task ownership for operator reconciliation even after controller terminal.
Later off samples do not silently undo an unexplained attachment. No loaded
automatic recovery or vacuum command is added. Minimum one constructed signal
sample must show this hold, latched original sample and durable may_have_payload.
Headerless vacuum receipt clock/consumed fields are captured at admission,
dispatch and terminal/hold; report transport freshness, never an acquisition age.
A durable dispatch reservation immediately precedes send; a crash/uncertain send
never refunds it. This is conservative crash accounting, not exactly-once network
delivery. Preparation child RPC budgets are capped by the existing preparation
watchdog within the unchanged total recovery deadline.

## Regression fixture details

The existing shared-motion/post-release native regression uses domain174 and
JOINT_CERTIFICATION_EVIDENCE_DIR, one native certifier. Run it sequentially as
--native --suite controller; require native_exit_code0, joined worker, raw hashes
and controller_manifest motion_lock_released with observed planner calls0. The
three-worker O suites use domain175. Also run the already-present shared-workspace
untracked test_joint_operation_cycle_native.py read-only (--suite cycle): one
complete actual O action, exactly6 original controller legs, vacuum[true,false],
COMPLETE, no held payload/owner, planner calls0. Archive its exact source but do
not edit or commit another agent's file. Neither suite estimates reliability.
