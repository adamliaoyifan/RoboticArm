# G12 static world startup repair

Product: `347f0f9b3` in `/home/adamliao/.cache/elfin-g12-static-sync`.
Historical product `cc41a2e8` / failed Claude startup verdict unchanged.

## Findings and limits

Source-established: old static sync serially removed/added mesh and boxes and
performed ACM RPCs under one lock. Each RPC could spend its full timeout on
both discovery and response. There was no total transaction budget; discovery
alone triggered writes. The consumer allowed only45s for the entire static
scene. This is a reachable timeout mismatch, independently of mesh complexity.
Observed historical failure: repeated BUSY, at least43.4s without sync completion,
with an initial remove serviced. The historical trace does NOT identify the
stalled RPC or establish machine-load/transport cause. SIGINT aftermath is not
causal evidence. A read probe alone would not guarantee the next write responds.

## Repair

One30s deadline covers loading, read-only live ACM probe (at most2s), one diff
of owned geometry plus ACM merge, and full scene verification. The configured
container mesh and enabled boxes are ADD-replaced together, disabled owned boxes
removed; unrelated objects and ACM entries remain. The whole-operation lock
remains: per-step unlocking would permit interleaved mutations. A busy tick
yields immediately. Missing read-only probe can retry; uncertain/rejected apply
or failed post-write verification stops both auto and manual resubmission until
restart. No hidden mutation retry or new startup-retry signature.

Each actual scene RPC now shares discovery/reply allowance and releases timed-out
pending futures. This does not cancel receiver execution. Structured SCENE_RPC
and STATIC_SYNC records provide budget, discovery/reply/stage elapsed, remaining
allowance and outcome. Readiness uses one45s deadline, full configured geometry
and existing pedestal ACM verification; a late/empty/partial scene cannot pass.
Margins, support, unknown, release, frames, mesh fidelity and P1 policy unchanged.
A pathological local CPU stall cannot be preempted by Python deadlines; no new
hard real-time guarantee is claimed.

## Verification

See engineering_verification.json for exact result files/hashes.

- Production build15 packages, exit0,86.98s, source before/after equal.
- Install291/291; authorized four shared links137 files; actual semantic consumer
  constructed offline from new installation.
- Original455 exact regression cases passed on first attempt, no fail/error/skip.
- All36 owner controls and59 changed-scope installed controls passed with zero
  source product imports. The earlier18-case run is a subset, not additional36.
- Fresh native13/13 build/test passed. Real map owner42 main+5 release RPCs passed.
- Six real installed scene-manager controls passed in20.05s: healthy, slow probe
  then healthy, no probe, applied-but-late ACK, explicit rejection, wrong verify
  geometry. Every request/response is retained as CDR with event times/counts.
  The late-ACK control changed receiver state but sent exactly one mutation;
  repeated Sync was refused. These are synthetic controls, not reliability rates.
- Fresh production rehearsal STARTUP_READY33.40s, zero scored units, complete
  capture, no missing artifacts or residuals. It exercised one expired read-only
  probe before readiness, then a new probe, one apply (~38ms) and verify (~53ms).
  Actual loaded-library identities are preserved in the run manifest/metrics.
- Conditional acceptance gate22 healthy/negative real CLI controls passed.

## Attempt ledger

All outputs retained. focused01 hit unrelated pytest auto-plugin collection;
focused02/03 selected the old installed gazebo module due to a development
launcher root error. focused04 then passed53; added independent boundary tests
passed57/59 in05/06, final installed run59. Native01 harness called a builder
with missing frame/operation; native02 repeated that harness error because the
patch command used the isolated cwd. Neither started the tested manager or
issued native control RPCs. Corrected replayable native03 passed six cases.
No failed scored case was retried. The complete36 owner run follows an18-case
subset selection; both retained. Native tests overlapped the unscored rehearsal,
so rehearsal timing is contextual, not a performance improvement comparison.

## Prevention and remaining scope

Startup invariant now lives in the owning sync module, boundary tests and nearest
architecture/README. The recurring class is discovery mistaken for readiness
plus nested allowances larger than the outer gate; single shared deadlines and
receiver-state verification enforce it. Timeout is not nonexecution, so uncertain
writes fail closed without resending. No generic retry hides startup failures.
Old independent T1/T2 results are reused only for unchanged prior mechanism scope,
with source dependency hashes and fresh changed-scope tests/native controls;
not as whole-product identity reuse. Product full cycle, P1 useful-gain sample,
original3, mixed sequence and capacity remain not_evaluated for this generation.
No startup population success-rate claim follows from this finite verification.

## Fresh-build inventory disclosure

Initial freeze construction stopped before writing a bundle because the new
clean prefix lacks two historical core/io `.so` files (old prefix contains both
`.a` and `.so`). Readelf confirms current observer consumers embed static core/io
and have no NEEDED on those two shared libraries. Identical owner source was
freshly compiled; native13, real owner42+5 and rehearsal qualify the actual new
consumer, with no old binary copied and no ABI-identity reuse. See
fresh_build_inventory_delta.json for exact ELF identities/dynamic tables.
CMake's implicit add_library type before ROS sets BUILD_SHARED_LIBS is separate
build-determinism debt; no library type or production build flag changed here.
The new freeze records the two absent old artifacts explicitly; an unexpected
missing old input remains an error, not a blanket skip. Failed freeze.log is
retained; it produced no contract or release.
