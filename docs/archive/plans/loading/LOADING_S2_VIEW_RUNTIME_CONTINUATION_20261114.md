# Runtime settlement ownership and original-budget continuation

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-RUNTIME-CONTINUATION
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: bf697dd6a58090483340ffff75bd724b130d7f9b
- depends_on: S2-VIEW-REPREPARE-OWNER

## Scope and invariants

Persist one latest exact successful empty-view planCDR/route/domain/settle receipt
under each existing budget task, after the actual Action has terminated and
settled with no payload. Store no sensor or GT inference. Rejected/cancelled/
uncertain/nonsettled/loaded results cannot create a receipt. Repeated identical
receipt is idempotent; replacement after a later charged motion is allowed, but
a different receipt with the same dispatch count is refused. Retain count/open
clock/limits through restart. Bound bytes explicitly as a resource cap.

Add runtime service /joint_operation/continue_after_pickup_view using the existing
ReprepareAfterPickupViewV2 wire. Match exact receipt and settle stamp to its
stable task; clients cannot rename the task. The service does not move or acquire
sensors. It calls the existing read-only preparation owner, with budget bounded
by caller budget, runtime watchdog and original task time remaining. The last
allowed view may still contribute evidence; motion-count exhaustion forbids more
motion, not measured continuation. Require unchanged actual Action ownership and
no pending view/controller RPC before continuing.

On associated evidence, validate the typed association's source/view/policy/
settle identities and exact returned measured detection/domain; adopt that alias
in the existing ledger before returning any plan or unresolved probes. Retain
original counts/opening/time/limits, including ordinary preparation refusal.
Positive plan must correlate request/domain/model and decode as an ordinary full
operation plan; its eventual execution still uses independent existing checks.
No loaded rerouting/vacuum/attachment/map writes. A late RPC result can be captured
but cannot adopt an alias or publish a plan. Failures have inactive plan/probes.
Capture continuation RPC separately with the existing bounded ROS recorder so a
late read-only result cannot be written into another Action's evidence directory.

This completes runtime settlement/adoption ownership, not sensor acquisition or
default-cycle recovery dispatch. Those and triggered full-model recovery remain
required next; no relabelling finite fixtures as physical success.

## Acceptance matrix and exact procedure

Finite conformance AND, not production reliability. Every mechanism has >=1
constructed sample; absent required sample is not_evaluated. Require all normal
assertions pass and0unexpected skips. Ledger cases: first/identical/later receipt,
wrong domain, malformed or oversized receipt, uncharged or same-count rebind,
restart equality, time exhaustion/clock rollback; last-motion continuation
allowed while another dispatch refused. Runtime cases: exact settled request,
actual Action terminal registration, mismatch/missing receipt, busy owner,
active/uncertain motion, association ambiguity and input/policy/source mismatch,
ordinary plan/refusal, no gain independently decided, expired time, evidence or
ledger write failure, late success captured without adoption, inactive failures.

Run new test_pickup_view_runtime_continuation.py plus existing pickup-view
execution/budget/alias/reprepare/context/native service and whole-operation RPC
regressions through production/run.sh/test_source.py. Freeze exact list and
commands in runner before first invocation. Include actual ROS continuation
service transport/teardown with scripted ordinary planning explicitly labelled.
Build all12production packages,check_install allchecks,new installed module
origin+behavior smoke. No source edits during gate/build. Commit only owned code,
closest architecture and focused tests; preserve foreign dirty files.

## Capture matrix before evaluation

|Boundary|Inputs/output|Trigger/window|Format/replay|Cap|
|---|---|---|---|---|
|terminal ledger|all requests,exact Action result,CDR,before/after durable bytes,clock|each finite case;finally on failure|CDR/JSON plus source recipe|32MiB|
|runtime continuation|exact request,original receipt/domain/policy,ordinary result,adoption proof,all reasons/calls/lock|one complete finite case before/finally|existing ROS recorder + CDR/JSON|64MiB|
|late RPC|request/result/terminal/persistence before-after|bounded one late call|CDR/JSON and event states|16MiB|
|revision/environment|all relevant source bytes/hashes,dirty patch,exactcommand,JUnit,manifest|each gate|tar.gz/JSON/log|128MiB|

Total256MiB/gate. Required capture-health checks raw boundaries,hashes,required
mechanism samples and worker teardown. Preserve any failure before rerun; repair
instrumentation first if incomplete. No Gazebo required by this finite unit.
