# Existing O owner: measured continuation and original-target reprepare

- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-REPREPARE-OWNER
- generation: 1
- owner: eng/codex/gpt-6
- base_revision: eeaad0352cc5b5a5f92497762e964b5b806d89fd
- depends_on: S2-VIEW-CONTINUATION-CORE

## Scope and interface

Add a read-only ReprepareAfterPickupViewV2 service under the existing preparation
owner. It takes the exact previously issued view receipt, a caller-forwarded
settle stamp, stationary premise, new measured detection/generation, explicit
matching policy, information sample shape, new request ID and shared time budget.
No motion, sensing acquisition, budget adoption, support fusion or loaded recovery
occurs here. The later runtime must supply its actual terminal/settled receipt;
this planning service cannot establish that a motion actually occurred.

Under the existing preparation lock, look up the immutable original request,
probe, domain and raw view by exact issued CDR/route. Re-assess the original
physical footprint with the existing model; clients cannot supply another need
or target. Read fresh actual joints owned by this node, find the exact new domain
in its existing acquisition history, read exact new raw view, run core association
and same-original-region comparison. Capture both complete proofs before reuse.
Reject ambiguity/missing evidence/changed model/source, expired context, stale
joints, repeated/pre-settle acquisition or zero/invalid limits explicitly.

Build a new ordinary PrepareJointOperationV2 request with exactly the original
probe's placement pose, new measured detection/domain, actual joints, same model,
geometry/epoch and remaining budget. Clear placement task mode, use that one
explicit slot. Do not silently choose another position. Reuse _prepare, adding
only a private latest_map keyword (default False) so recovery captures latest O
once after initial domain admission and records the resulting bound map request.
Normal public preparation semantics remain unchanged. Full support, geometry,
contact, payload, six-leg trajectory, final-map and issuance checks stay intact.
No measured gain may fabricate support; zero gain is reported, and an independent
ordinary prepare may still admit already decidable alternative contacts.

Return the independent prepare result, source-bound new domain/detection and
association/information JSON. Failed outcomes carry inactive plans. Do not claim
default-cycle or runtime ledger wiring; that remains next, followed by triggered
native/full-model recovery and G/O alignment.

## Finite acceptance and commands

Constructed calibrated16x16 scenes use only the prior fixture-only policy:
5mm residual,20RGB L2,0pixel margin,6points,0.8fraction,256samples; no hardware
defaults. A measured physical contact model and actual unresolved probe must
produce the original need. At least one triggered case for each mechanism:
changed-ID unique match; exact original target and measured joints retained;
local gain and zero gain; duplicate ambiguity; missing RGB; wrong receipt,
query/model/source/stamp; stale/missing joints; no localized need; expired context;
invalid policy/shape/budget; busy owner; evidence failure; independent preparation
refusal; no plan/motion authorized by association alone. Check original records
unchanged. Matching refusal must invoke zero ordinary preparations. One successful
case uses actual ROS service request/response serialization and worker teardown,
with a scripted preparation boundary explicitly labelled (not full motion proof).

Run new test_pickup_view_reprepare_owner.py plus existing core, context, owner,
observation and preparation regressions through production/run.sh/test_source.py;
the gate freezes the exact list before first execution. Every required mechanism
needs a sample, otherwise not_evaluated. AND conformance is not a per-box reliability
estimate. Require all non-opt-in assertions pass, skip reasons retained. Build the
complete12-package closure after new interfaces and run check_install; all new
generated interfaces must import from the production prefix. Preserve unrelated
dirty changes, no source edits during gates. Commit code+contract+focused tests.

## Evidence before evaluation

|Boundary|Raw input/output/window|Budget and replay|
|---|---|---|
|owner continuation|every constructed request, original context/probe/domain/view, new domain/view, policy, actual joints, all proofs and result|64MiB CDR/JSON/NPZ, decode source fixtures|
|ordinary prepare handoff|complete transformed request, exact slot, result/refusal and call count, latest-map flag|32MiB CDR/JSON|
|native service|request/response CDR, clocks and worker-terminal record|16MiB CDR/JSON|
|revision/environment|source archive/hashes, dirty patch, exact command, JUnit and capture manifest|128MiB|

Total256MiB per numbered gate. Capture inputs before invoking the boundary;
finally capture output/errors/worker status even on assertions. Preserve failed
attempts and add missing capture before repeating a failure. No Gazebo needed.

## Follow-up raised by user

User observed loose three-box packing and expected deep-first stacking then
outward progression. Record for measured placement-policy review; current
floor/floor/stack acceptance is a different explicit workload. Do not change
candidate policy or infer ComputePlacement is defective from the observation
alone. Continue this already planned recovery unit.
