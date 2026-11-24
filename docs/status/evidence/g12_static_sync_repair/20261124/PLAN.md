# G12 static scene startup repair and replacement qualification

## Evidence and scope

Preserve g12_shared_assets/20261124/claude_eval rehearsal failure and old freeze.
Observed: one remove request reached MoveIt, sync lock remained held through
the static readiness deadline, then owned teardown; no product unit launched.
Source-established: nested wait_for_service and response waits each reuse a
full timeout; multiple mutations/ACM operations have no shared sync deadline.
Not established: exact slow RPC, machine load or exclusive causal sufficiency
of service discovery. A read probe alone cannot guarantee later writes respond.

Repair startup ownership/budgets and evidence, not geometry, safety parameters,
scored retry policy or packing strategy. Keep single-flight locking: releasing
it between related changes would permit overlapping writers. Replace serial
remove/add operations with one owned-object diff, retaining unrelated geometry
and merging the live ACM. Read-only warmup may repeat while no write occurred;
unconfirmed mutation must not be resubmitted automatically. Defaults: one30s
sync budget inside existing45s static readiness, <=2s read-only warmup probe.
These are explicit startup scheduling budgets, not production performance bars.

## Implementation

PlanningSceneClient RPC discovery and reply share a monotonic deadline. Preserve
public callers' defaults and return contracts, clean expired pending futures,
and log method/outcome/budget/discovery/reply/total timing. No callback starvation
or hidden resend. Static sync owns config validation, mesh loading, responsive
ACM probe, one batched apply and full scene/ACM verification under its30s
deadline. Disabled owned static boxes are removed; enabled IDs are ADD-replaced
once without an initial empty-world interval. Keep extra world objects and ACM
allowances. Record sync stage elapsed/remaining/outcome. No further auto-write
after uncertain apply or unverified post-write state. Busy ticks return promptly.

Readiness must pass the same absolute45s deadline into each get_scene request,
retry read-only unavailability within that deadline, and verify configured
geometry plus the existing declared pedestal ACM pairs. No partial/empty/diff
scene or late state may authorize motion. No new ROS IDL.

## Verification before live scoring

Preserve argv, exact source revision, environment, workload, all failed attempts
and stage receipts under this directory. Deterministic tests exercise discovery
cost+reply sharing, no request after expiry, delayed replies/pending cleanup,
negative/null replies, one complete static diff, unrelated geometry/ACM retained,
disabled-owned removal, invalid config zero writes, probe unavailable zero
writes then healthy retry, single-flight concurrency, apply uncertainty sticky
no-resend, verification failure and readiness hard deadline/ACM refusal.

Native ROS control, without Gazebo, must use installed scene_manager and real
services on an isolated domain. Cases: healthy, delayed warmup then healthy,
probe never responds (zero apply), apply no response (one apply only), explicit
apply rejection, wrong verified geometry. Use recorded Get/Apply/Sync request/
response CDR, timestamps and counts, bound each case15s and all native controls
180s. Test-only sync budget3s is explicit; production remains30s. Every case
runs once; no pass from logs alone. Controls do not estimate startup reliability.

Build a new isolated committed product, never change old tested install. Shared
CLIP/YOLO links remain authorized with exact new receipt. Run installed parity
(expected291), focused changed-scope tests, old owner36 controls and relevant
offline regression. Previously flaky25ms test is not silently retried: retain
first outcome; prior scoped acceptance disposition is historical only. Reuse
unaffected native13/T2 reports only with explicit source/ABI dependency identity;
changed static-scene scope requires new tests/native receipts, not blanket reuse.

## Rehearsal, freeze and dispatch

After offline pass: fresh installed headless/domain7 production rehearsal,
600s+90cleanup, no driver/scoring, actual loaded native libraries/capture and
zero residuals. Existing recognized URDF policy only; no generic retry for
STATIC_WORLD_GEOMETRY_NOT_READY. Preserve an unrelated failure and repair before
reissuing. One successful rehearsal is finite evidence, not a reliability rate.

New generation must bind new product/build/installed bytes, controls and
readiness, unchanged workload/P1 policy and explicit unaffected evidence reuse.
Qualify acceptance gates through healthy+negative real CLI controls. Dispatcher
owns independent live release. Claude read-only entry rehearsal and conditional
single1 -> original3 -> mixed seed0/1/2 ten each -> optional seed0 thirty retain
the exact G12 linked-assets workload/order, resource, four-verdict and no scored
retry contract. Scored cases before this new release remain0. Missing capture
or any unverified prerequisite leaves downstream not_evaluated.

## Deliverables and acceptance

Code/tests/nearest documentation, diagnostic cause-boundary ledger, replayable
controls+CDR, build/install/identity receipts, rehearsal, replacement bundle/
contracts/reviews release, concrete Claude mailbox dispatch, role note and
thread Result. Repair pass requires deterministic/native controls and installed
rehearsal pass; product/P1/capacity remain separate, not inferred. Preserve all
historical verdicts and primary unrelated dirty/untracked files.

## Exact continuation contract

The complete workload, aggregation, resource, timing, T1/T2/T3 dump matrix and
four-verdict contract is incorporated from the immutable prior
`docs/status/evidence/g12_shared_assets/20261124/PLAN.md` and its
`CLAUDE_EXECUTION.md`. Only product/startup identity and evidence paths change;
new bundle argv are authoritative. New concrete evaluator is test/claude/
glm-5.3, G12-LIVE-ASSETS generation2. The failed generation1 remains blocked
with zero scored product units. Dispatcher reviews explicitly binds old
independent mechanism reports plus fresh changed-scope evidence; the evaluator
cannot authorize itself or edit frozen bytes.
