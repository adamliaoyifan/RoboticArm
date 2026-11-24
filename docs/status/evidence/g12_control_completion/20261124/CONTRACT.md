# G12 generation 2: three missing controls and read-only evaluation

Product: `cc41a2e88b57df3c249675f1e37a5ed5c52d97d6`. Plan:
`b9196c096b15130141f78bf78f1b162d2d2dfee4` and its reviewed G12 experiment note.
The primary workspace remains shared and dirty; **the tested workspace is
`/home/adamliao/.cache/elfin-g12-e0`**. Use its production environment and
installed binaries. Do not use the primary workspace's old install prefix.

## Ready stages

T1 and T2 are ready for independent Claude execution. T3 is separately gated;
T4 real deployment inputs remain missing. This task does not authorize a
Gazebo rehearsal, scored unit, original3, mixed sequence or capacity run.
`evaluator_contract.json` contains the complete one-box argv, but its child
requires independent reviews release before it can execute simulation. Do not
invoke the underlying simulation argv directly or create that release yourself.

`FREEZE.json` anchors the bundle, protected manifest and evaluator contract.
`dispatch_bundle.json` holds every absolute argv, working directory, exact test
identity set, resource value, input identity and output path. `protected.sha256`
lists the exact source/install/input hashes (count is in FREEZE.json). The semantic dependency receipt is
also frozen; the gate independently verifies all 14,666 dependency files against
that receipt. Hashing and reading a receipt are not a Gazebo run.

## T1 procedure

Work in the bundle's `cwd`. Preserve stdout/stderr, command argv, exit status,
elapsed wall time and all failure inputs under `claude_eval/`. Create that output
directory once, never overwrite a previous attempt.

1. Execute `commands.verify`, then `commands.install`. Require exit 0, install
   `passed=true`, `failures=[]`, and no protected input drift.
2. Execute `commands.regression`. Require the exact 455 original testcase IDs,
   no duplicates/missing/extra and zero failure/error/skip. The runner compares
   IDs itself and fails if the set differs.
3. Execute `commands.owner_controls`. Require exactly the separate 36 IDs in
   `expected_owner_case_ids`, all pass, no source-module imports. This includes
   the 11 provenance controls, two motion-capture controls, five initial-source
   consumers 16 frozen configuration/temporal controls, and two X-03 transport-failure variants.
4. Execute `native_configure` → `native_build` → `native_tests` **sequentially**.
   Require build exit 0 before CTest; all 13 exact native test IDs pass. Never
   use the engineering build as a newly compiled evaluator binary.
5. Save `T1.json`: `passed`, complete `expected_case_ids`, observed IDs and
   per-suite results/paths/hashes; list missing or unexercised requirements.

One command ≤900 seconds, either build ≤1,800 seconds, T1/T2 combined ≤4 hours.
Finite deterministic AND, no population reliability target. Historical CDR
transport test is explicitly excluded; it is neither pass nor skip. The user's
untracked native-cycle file is absent from the isolated source, remains intact
in the primary workspace, and is not a test sample for this generation.

## T2 procedure

1. Execute `commands.native_owner` once on domain 207, with no Gazebo/robot.
   Require `passed=true`, all nine typed identity/time/source refusals,
   idempotence/conflict, both mixed-initialization order refusals and all five
   durable-owner flags. The engineering reference produced 42 counted main
   RPCs plus five separately recorded release RPCs, with all five responses;
   report actual evaluator counts rather than assuming these values.
2. Execute `commands.release_gate_controls`: all six real CLI controls pass.
   These use synthetic releases and check-only mode; no live child is launched.
3. For every row of `mechanism_matrix.json`, join its frozen pytest/native
   controls to the actual T1/T2 output. State which named positive and negative
   variants actually occurred. A green enclosing suite alone is insufficient
   for a missing variant. No evaluator-authored replacement probes or inferred
   pass. Missing branch/input/artifact means `not_evaluated` and blocks T3;
   implementation inconsistency means fail and returns to engineering.
4. Save `T2.json` with `passed` and exactly 36 `groups`, each carrying `id`,
   `verdict`, variant observations, artifact paths/hashes and remaining gaps.
   Save new explicit RPC/process counts, failed attempts and elapsed intervals.
   Bounds: ≤512 new explicit RPCs, ≤128 new explicit CLI/process launches;
   regression-internal calls are separately accounted. New probe evidence ≤2GiB.
5. Rerun `commands.verify` and record post identity. Preserve failures; no
   changes to source, tests, configuration, thresholds, scripts or frozen hashes.

## Later T3 release

Return T1/T2 to reviews. Only reviews can create the independent release bound
to the exact bundle SHA and reports. A separate live dispatch must confirm
capture health, free slot, 600s startup +90s cleanup, ≥84GiB free disk and
≥20GiB available RAM. These are experiment resource reserves, not performance
or safety thresholds. Rehearsal has no recovery-config option and does not prove
P1 motion. Fresh STARTUP_READY is also required by the release gate.

Then and only then, the qualified campaign owner may launch coverage1 once:
observed-only O/rgbd_lidar, carryon first box, spawner seed 0, 4,200s case,
3,600s driver, 25s terminal hold, shared 1,200s recovery allowance, jobs2 and
four extra motion attempts. The 1,200s value is an explicit experimental
allocation scaled from a prior 600s simulation workload; it is not a measured
time guarantee. Sampling/association values retain their simulation-only
provenance and are not deployment calibration. No scored retry.

Owner, capture, P1 mechanism and product verdicts remain separate. Product pass
requires exactly one completed box, FULL_CYCLE_PASS, capture complete and zero
residuals. No qualifying P1 need/actual observation → P1 live not_evaluated.
P2/P3 real-source operation remains not_evaluated. Existing g4 and later FAIL /
INCOMPLETE / not_evaluated verdicts remain unchanged. No capacity claim.

## Failure capture and mutable state

Freeze covers the actual consumer source, IDL, installed binaries/libraries,
profile and recovery input. Journals generated by synthetic controls and eval
outputs are mutable only at the bundle's declared paths. The real deployment
journal is never invented or enabled. Evaluator may use the exact control file
for stop; only the campaign owner signals its child. The gate uses exec to keep
the owner's child PID and cancellation ownership intact.

Need/ROI/deadline/reservation are persisted before a guarded motion, including
guard refusal; snapshot pages and MoveGroup request/results retain their own
existing recorders. A reserved attempt is not measured executed joint travel.
For live failures, preserve each required topic's actual 10s pre/5s post
simulation-time content and ≤1s gap, exact source/scene/map/branch identities,
raw sensor provenance and stage timings. Missing coverage remains incomplete;
bag-wide duration or a nonempty file is insufficient. No safety-margin,
support/release/unknown-policy changes are authorized by this contract.

## Generation 2 delta and mandatory observations

The product, installed prefix and build receipt are byte-identical to generation
1; reuse.json binds the original build receipt. No product rebuild or product
behavior change is claimed. The copied native CTest XML supplies expected IDs
only; T1 still configures/builds/runs its own new native directory. Historical
generation1 blocked and its 33 pass / 3 not_evaluated remain unchanged.

- X-03: both named pytest variants rpc-timeout and rpc-refusal must raise the
  exact injected error from the real release coordinator. At and after the
  withdrawal failure, released=true, stamp=123 and target retained; exactly one
  physical confirmation and one bounded withdrawal, no fake occupied writes.
  The actuator and transport are explicit doubles; no hardware claim.
- P3-04: independently hash native_owner/structure.json and compare with
  bad-sha.yaml (valid bytes, configured zero digest). Python reader must refuse
  STRUCTURE_ARTIFACT_CORRUPT. Actual installed observer_node must exit 3 within
  10s with that exact reason in saved stdout/stderr. The same unchanged file
  with correct digest must start and return INTEGRATED through real ROS RPC.
  Do not accept observer_config_entry alone as this variant.
- P2-01: verified_empty_placement.json and both placement replay stores bind
  the exact same target and geometry to actual owner/reader snapshots. Before
  applying authority require accepted=false/reason=volume_unknown; after require
  accepted=true/reason=null from BoundPlacementAdmission (hull, support, volume
  and release envelope). Centre cell index66 must go unknown(0) -> free(1),
  evidence_source=verified_geometry(4), sensor observed_revision stays1. Actual
  native CDRs and lease identities must agree; structural occupied negative
  and measured occupied preservation remain required in the same owner run.

No enclosing-suite inference replaces these observations. Independently decode
CDRs and replay stores; no evaluator-authored replacement control. Exact budget
remains512 explicit RPC /128 processes /2GiB probes /4h offline; the engineering
reference used42 main+5 release RPC and5 owner process starts. Generation2 T1/T2
pass still does not release T3. No Gazebo, rehearsal or scored invocation here.
