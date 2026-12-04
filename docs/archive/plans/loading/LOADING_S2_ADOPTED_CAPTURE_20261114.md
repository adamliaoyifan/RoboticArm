# Capture adopted planning acquisitions without consuming slots on detection reads

- parent:LOADING-TOLERANCE-GO-20261113
- subtask:S2-ADOPTED-CAPTURE
- generation:1
- owner:eng/codex/gpt-6
- base_revision:6c151354617e9dabe2eb588db0378e293c8c2b9b
- depends_on:S2-FROZEN-VIEW-RETENTION

Actual19 completes one active view and full loading operation,but strict evidence
is incomplete. Four diagnostic slots are consumed by valid Detect reads,three
before settling;actual adopted post-view stamp28314000000ns records capture_limit.
See O_TRIGGERED_VIEW_19_REPORT.md. Fix diagnostic ownership before another live
attempt. No source changes during actual19;archive1895 files unchanged.

Successful frozen-observation retention names the acquisition adopted for
planning. Add an optional diagnostic callback at that boundary,passing the exact
retained domain(instance_id,generation,integer stamp),rather than treating every
read-only Detect response as adoption. The detector uses it to pin previously
staged evaluator inputs. Missing staged data,capture limit,I/O errors are explicit
diagnostics,never alternate frames or a changed retention/quality/planning result.
Expected-binding rechecks can deduplicate the same exact frame;no extra slots,
expiry renewal or data substitution. Failed retains must never select a frame.

Scope:FrozenSuctionService optional callback/registration,detector wiring and
focused tests,closest normative pipeline documentation. No wire changes,capacity
increase,perception/TF/quality/geometry/motion/placement policy tuning. Packing
notification(deepest stacking then outward) remains queued,not edited here.

## Finite acceptance and exact procedure

One finite behavioral AND matrix,>=1 case per branch,0 failures/errors/skips:
1) Replay actual19 selection timestamps against unchanged4 slots and demonstrate
   incidental reads exhaust them before adoption(prechange baseline).
2) Multiple valid Detect reads return identical detections/confidence and use0
   slots;successful real retention pins exact adopted domain and preserves source
   depth/plane-label input;box_id may differ from instance_id.
3) Repeat expected-binding checks use1 slot;new retained acquisition uses next
   slot;4 adopted acquisitions fit,5th explicitly hits existing cap.
4) Staging-ring eviction/missing identity,generation,stamp never choose nearest;
   revoked/bad detection/policy retains produce0 diagnostic selections.
5) Missing callback,throwing callback,missing/limited exact capture keep ordinary
   typed retention result/binding/quality invariant;warnings expose capture health.
6) Exercise real detector callback and actual registration forwarding;disabled
   capture is a no-op. Retained view/frozen quality/fixture/raw acquisition and
   whole recovery owner regressions remain passing.

Use scripts/production/run.sh /usr/bin/python3 finite gate.py source SOURCE_DIR,
which invokes scripts/production/test_source.py on new tests plus existing
detector_suction_boundary,suction_input_capture,frozen_suction_service,
frozen_suction_observation,frozen_pickup_view,pickup_view_service and fixture/raw
capture tests named in gate.py. Preserve pre-edit baseline,source copies,case
CDRs/arrays/exact commands/JUnit/log before retest. Build12packages with fresh
build49 receipt,check_install,then same finite matrix on installed modules and
installed detector script with --noconftest and origin/byte-equality checks.
ROS isolated domains173/174,explicit FROZEN_SUCTION evidence environment,0 skips.
No sim/scored run in this repair. Source hashes must be stable per gate/build;
foreign dirty files recorded and unchanged. Owned commit and done role note.

|Boundary|T1|T2 payload/window|Cap|Inspection|
|---|---|---|---|---|
|adoption/Detect|domain/stamp,selection status|one actual typed retention exchange,staged arrays,raw event replay|8MiB/case,unchanged4 cases/identity|new finite tests|
|failure|reason,binding,quality identity|same exact request/response,input and callback diagnostics|same case|new finite tests|
|source/install|command,hash,origin,timing|source snapshot,case artifacts,Junit/log|256MiB whole unit|gate.py source/installed|

No full recovery,production latency,reliability or hardware qualification claim
from finite tests. Missing required samples/artifacts=not_evaluated and incomplete.
Actual19 stays strict INCOMPLETE;higher generation live acceptance only after
repair prerequisites pass,with unchanged raw/physical obligations.
