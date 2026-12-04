# G pinned-generation retention — generation 1

Parent LOADING-TOLERANCE-GO-20261113; subtask G-PINNED-RETENTION.
Base/plan revision0cb162490bff651b2d68572f33522f1336e9f84c;
depends G-ATOMIC-SOURCE. Full-model generation2 incomplete; its artifacts remain.

## Evidence, decision and scope

Actual first box releases, then page8 returns SNAPSHOT_EXPIRED. Original local
recorder file-write interval from CURRENT request to failure is0.616s, against
existing5sTTL (wall file timestamps, not server-side monotonic proof). Registry
keeps newest+previous generation and deletes sessions for older generations.
Analytical native owner/query reproduction with token clock fixed:0/1updates OK,
2updates expiry at elapsed0. See g_full_model_02/REPORT.md and
pinned_eviction_reproduction02/. This is an owner-retention defect affecting
continuous measured updates, not a simulation-specific perception issue.

Retain the normal newest/previous generations plus generations pinned by live
same-epoch sessions. Never renew token lifetime on read, resume or publication.
Keep existing5sTTL,128sessions,512MiB budget and explicit resource-limit failure
semantics; do not silently exceed memory or serve a different generation. Epoch
reset invalidates old sessions. Closing/expiry reclaims unneeded generations and
derived dense caches with accurate accounting. Ordinary source qualification
still requires current identity, atomic source binding unchanged. Client page
refusal should preserve native status/reason separately from identity mismatch.
No blind retries, sensor/fusion changes, larger margins or loaded rerouting.

## Decision-complete finite acceptance

1. Same analytical typed-query reproduction as failure, updates0/1/2/8 after
first page, token elapsed0: all later pages retain same full identity, bytes and
complete coverage until explicitly released; latest owner reflects all updates.
Test both native1cm/2cm fixture grids. At least1case per combination (8cases).
2. Token lifetime boundaries: original lifetime-1ns admits, exact expiry and
expiry+1 refuse per current registry convention (verify boundary comparator
before freezing tests; document any existing exact-boundary behavior rather than
silently changing it). Repeated reads/resume/updates do not move original expiry.
At least3age cases with updates and without,6samples.
3. Reset refuses old token even while pinned; forged identity/cursor refuses;
retained older token cannot borrow current lifecycle source; current query and
new observation still work. At least1sample per refusal and clean-release path.
4. Memory: derive actual allocation accounting, test fitting budget and1byte below
required budget using a test-only injected cap. Existing RESOURCE_LIMIT remains
explicit on overrun, no mixed/stale CURRENT. No product constant increased.
Releasing/expiring last lease reclaims extras/caches; multiple tokens on one
identity share data without double charging. Existing128session boundary retained.
5. Full native deployment volume at1cm and2cm: capture all pages with actual
clock while interleaving2accepted analytical physical updates. Archive original
complete map bytes, generated messages and final assembled volume. Require
byte-identical pinned volume, latest owner advanced, no leaked sessions; report
capture time/retained bytes/counters. Existing5s token lifetime is a constraint,
not a new production SLA. Missing completion => not_evaluated or explicit failure,
never skipped/claimed pass. One run/resolution; no statistical latency claim.
6. Existing shared O/G preparation, lifecycle, initialization, physical ingress,
source and port regressions pass source/installed. Update tests that intentionally
encode old two-generation eviction to the new live-token contract; preserve reset,
TTL and unauthorized-stale negatives. Zero failures/errors/skips.

Gate is AND of finite deterministic contract cases, not an estimate of per-box
reliability. Minimum sample rules above; absent sample cannot pass. Freeze exact
runner/test list and fixture manifest before first test. Build81 is next proposed
fresh build folder; inspect current workspace before using it, never overwrite.

## Procedure and artifacts

Claim G-PINNED-RETENTION before edits. Inspect applicable query contracts, current
source and foreign changes. First behavioral test must reproduce original expiry
on unchanged registry with fixed clock; use saved reproduction as evidence.
Implement cohesive registry ownership/pruning, focused diagnostics and docs.

Commands, through scripts/production/run.sh /usr/bin/python3 except build shell:
- docs/status/evidence/loading_tolerance_go/20261114/g_pinned_retention/run_tests.py source source01
- scripts/production/build.sh --evidence docs/status/evidence/loading_tolerance_go/20261114/build81
- docs/status/evidence/loading_tolerance_go/20261114/g_pinned_retention/run_tests.py installed installed01
- docs/status/evidence/loading_tolerance_go/20261114/g_pinned_retention/qualify.py

Source/install owned runtime must match; all build inputs stable; exact owned
commit only. If repair needed, keep failed fixture/source/log/CDRs and use new
attempt names. Capture source/fixture archive, origins, timing/JUnit, dirty state,
commit and postcommit byte checks. No Gazebo in this component.

## Dump matrix and follow-on

T0 every run: exact revision/environment/input resolution/clock/budget/commands,
counts/times/result/resource accounting. T1 open->page->writer publication->page
->release/expiry sequence with token/full identity, source stamps, retained
identities and actual time; use controlled events, not sleep-based ordering.
T2 failures: complete typed CDRs, original and assembled state bytes, analytical
updates and their outputs, before/after registry session/generation/accounting,
fixture/code archive and traceback. One query plus bounded8update window,
max256MiB/case and2GiB/component, compression allowed; never overwrite failures.
Replay via exact runner with fresh attempt folder. Missing stage inputs or
unjoinable tokens => incomplete evidence; add capture before another same-gate run.

After qualification/commit supersede G-FULL-MODEL with generation3 at new revision;
repeat frozen full-model floor/floor/stack with sampled contact/envelope distinction.
Do not change packing policy/perception just to make that run pass. Parent remains
open for three-box G, continuous/mixed sensors, tolerant recovery, real baseline,
compact/deep-first strategy and independent Atlas/cache evaluations.
