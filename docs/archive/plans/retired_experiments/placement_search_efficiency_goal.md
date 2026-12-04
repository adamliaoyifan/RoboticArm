# Placement search correctness and efficiency goal

Status: reviewable goal prompt; not dispatched, no execution started.
Base: G3 commit 478323fc in /tmp/elfin-master-pack-baseline-g3.
Scope: graph planning after occupancy-scene unification; research and diagnostic
work only until a separate online functional gate is frozen.

## Goal

Determine whether the corrected production graph planner can select a fully
certified placement route for occupied-container requests within 60 seconds,
identify the dominant measured cost, and implement at most one bounded
optimization that reduces time to the first certified route without reducing
observed task coverage or changing safety constraints. Produce a reproducible
baseline even if no optimization earns acceptance. Do not create an agent goal
or launch simulations merely because this document exists.

## Fixed contract

- Base runtime is 478323fc; record its full SHA before work. Keep graph mode,
  measured box dimensions and occupancy, deployed TF/assets, Atlas identity,
  60 s per-placement monotonic wall budget and 2 s final certification budget.
- Preserve collision geometry policy, ACM/touch links, support/clearance,
  Cartesian fraction, singularity, joint continuity, controller and handoff
  thresholds. Record current retry counts; do not silently raise them.
- No CPU-time replacement for wall deadlines, no GT substitution for obstacles,
  no fixed winning slot, no n=3, policy training, production merge or hardware.
- Stage initialization wait separately from the 60 s search interval. Report
  total caller-visible latency; moving work before the clock is not search gain.
- Primary workspace coordination only; use a clean isolated branch/worktree.
  Do not alter another agent's runtime tree. Pin this plan's revision at dispatch.
- Fix capture and deterministic wiring before freezing measurement. Each run
  uses a new directory; never overwrite a failed run. Preserve artifacts before
  teardown. Observe the existing single-simulation lifecycle contract.

## G0: Scene and cache correctness before live motion

Verify occupancy equality semantically, not by counts or object-name presence.
Canonical comparison includes column IDs, shapes, dimensions, poses, frame,
container transform, source surface content digest, map revision, ACM and load.
Use exact shared data before transport and <=1e-6 m/rad numerical tolerance
after message round-trip. A real height change must change the digest even if
map revision or geometry_hash is unchanged. Record attached and released bodies
separately from previous occupancy.

Required behavioral matrix, all cases must pass:

1. Empty surface produces zero prior-occupancy bodies in both loads.
2. A nonidentity translated/rotated container and at least three distinct column
   heights produce identical world geometry in graph, lattice scene construction,
   certification and the MoveIt monitor. Reproduce the saved 77-column fixture
   if its complete input exists; never hardcode 77 as a general invariant.
3. With only occupancy as obstacle, a known penetrating state is invalid and
   names the occupancy body; removing that body makes the same state valid.
4. Missing, misplaced or wrong-sized required world geometry causes zero
   MoveGroup submissions and a named scene-synchronization failure.
5. Carrying -> unloaded -> next candidate carrying preserves prior occupancy,
   removes obsolete candidate release bodies and attaches the correct payload.
6. Cache hit under identical geometry/load/start/goal/settings avoids a builder
   call and preserves the final certification. Changed column height, released
   position, attachment, ACM, model or relevant interpolation settings cannot
   reuse an unchecked edge. Revalidation is an acceptable alternative to eviction.
7. Failure memoization cannot turn a timeout or randomized invalid path into
   permanent geometric unreachability, including after the scene changes.
8. A legal supported release and retreat remain valid; a deliberate support
   penetration fails. Payload touch links are not world-support exemptions.

Inspect implicit cache invalidation, not just cache key fields. If any case
fails, repair and test that correctness defect before performance work. This
becomes a separately committed base repair, followed by the instrumented baseline.
An unchanged aggregate failure count does not satisfy these cases.

## G1: Measurement and failure classification

Give every request, candidate attempt and actual edge invocation its own ID.
Preserve raw MoveIt error codes, planner ID, exact start/goal, scene/load digest,
RNG seed or explicit unfixed status, budget, attempt count and cache disposition.
Deduplicate large payloads by hash, but keep a row for every invocation.

Minimum disjoint timing buckets: initialization/readiness, Atlas query and seed
refinement, target/IK generation, graph bookkeeping, scene apply/readback,
MoveGroup round-trip, local trajectory processing/validation, final certification,
map revalidation and unaccounted time. Nested server timings are separate from
exclusive client timings; do not double-count overlapping intervals.

Record MoveGroup server planning time when available, CPU time for its process
over the call window, wall time, host load and callback/transport wait where
observable. Process CPU totals are not per-request solver CPU. Missing internal
stage or iteration measurements stay null with a reason, never inferred from
total latency. RTF is diagnostic, not a proxy for planning throughput.

Classify each failure as timeout, invalid start, invalid goal, invalid computed
path, IK miss, Cartesian fraction refusal, certification refusal, synchronization
failure, other named failure or unknown. Preserve -2 vs -6 explicitly. Capture
raw/simplified/postprocessed trajectories when exposed; otherwise do not assign
the first source of invalidity. A failed path does not imply an infeasible slot.

Acceptance:
- Every edge call has a result row, including exceptions and cancellation;
  row counts equal adapter call counters; cache hits have no hidden builder call.
- Every failure has a named classification or explicit unknown plus raw detail.
- Exclusive buckets reconcile to request wall time within max(100 ms, 5%).
  Larger residuals make timing attribution incomplete, not a performance pass.
- Behavioral injected -2, -6, scene mismatch, cache hit and cancellation cases
  all produce the expected rows and submission counts.
- If failure capture lacks required inputs, stop that diagnosis as incomplete.

## G2: Freeze a workload and establish the baseline

Use six distinct production-shaped requests: two empty-container first-box,
two second-box, and two more-occupied requests. These are measured snapshots,
not GT-built scenes. Include the historical run02 box-2 request and its actual
submission scene. Freeze complete candidate lists/order, dimensions, grasp,
start, surface, world geometry, ACM, model and parameters in fixtures.json.
If two more-occupied captures do not exist, report the missing stratum as
not_evaluated; do not generate new multi-box motion merely to fill the table.
Synthetic fixtures may supplement correctness tests but cannot replace this
production performance stratum.

For each available request run three independently reset repetitions in each
of two conditions:
A. Isolated planning services.
B. Full-stack stationary planning, with ordinary camera/inference/simulation
   workload active; fixed planning inputs and no trajectory execution.
Freeze TF and prevent live updates from changing the request scene during a
trial; record exact scene before each call. Use the same executable/planner
configuration in A/B. Export runtime parameters, not launch defaults.

At full coverage this is 6 x 3 x 2 = 36 Select calls per artifact. Order trials
in predeclared alternating condition blocks. Use matched RNG schedules where
supported; otherwise declare uncontrolled randomness and retain all outcomes.
Do not claim CPU contention solely from an A/B difference: the environments
also differ in scheduling and transport. Record those observations separately.

Per trial report full-certification success, first-success time, candidates
tried, edge calls/result distribution, failed-edge time, scene synchronization
time, cache hit/miss/invalidation counts and initialization latency.
Aggregate by stratum and environment, never only across all requests. Report
P50, P95 and max, with sample counts and quantile method. Small-sample P95 is
descriptive only. Failures stay in the denominator; report success-only latency
alongside all-trial capped time min(elapsed, 60 s), with failures charged 60 s.
Record overshoot separately. Completion after the 60 s deadline is not success.

## G3: Select at most one optimization

After G2, rank measured exclusive costs. Select one named bottleneck only if
it accounts for >=20% of aggregate route time in full-stack second/more-occupied
trials, and occurs in at least three trials spanning two distinct requests.
Otherwise finish with a measured baseline and no optimization claim.

Eligible bounded changes:
- Reuse validated shared transit edges with explicit dependency identities.
- Avoid redundant scene writes, while verifying monitor convergence and not
  trusting a local marker after another writer or cleanup modified the world.
- Split invalid-path and timeout retry handling, retaining existing wall and
  attempt caps; do not change safety or declare targets unreachable from misses.

Do not combine these changes. If CPU contention appears dominant, report it
for a separate resource-isolation experiment; do not suspend confirmation,
collision or execution monitoring as a performance fix.

Freeze baseline A and optimized B commits with identical instrumentation and
dependencies. Repeat the G2 matrix for B. Compare only matched complete fixtures.

Optimization acceptance, all required:
- G0/G1 pass and zero new failing regression test IDs versus A.
- Every request/environment with at least one baseline certified success retains
  at least one optimized certified success; total successes do not decrease in
  any stratum/environment. Every success passes unchanged final certification.
- Full-stack occupied workload capped-time P50 improves >=20%, and observed
  P95 does not worsen by >10%; require >=12 trials from >=4 distinct occupied
  requests per artifact. Missing samples => not_evaluated, not pass.
- The selected bottleneck's mean exclusive cost per occupied trial decreases
  >=20%, showing where the benefit came from. Include unsuccessful trials.
- Report caller-visible latency separately; no claimed gain from shifted clocks.

These are engineering comparison thresholds, not a statistical reliability
certificate. Three repetitions do not establish a 95% per-attempt success rate;
no deployment success-rate target is signed by this task. The comparison's
per-unit requirement is a fully certified route within 60 s; observed coverage
must not decrease. If the thresholds fail, retain the baseline and report the
optimization as unaccepted, without another optimization cycle in this scope.

## G4: One non-scored online two-box functional witness

Run only after G0/G1 and the chosen artifact's regression/install checks pass.
Select the baseline if no optimization passed. Freeze code, assets, parameters
and install manifest; dirty runtime files = 0. Use the existing G3 deployed
profile and two sequential inch20 boxes, normal measured perception and no
locked slots. Reuse scripts/g3/run.sh and inspect.sh with their documented
arguments; capture the exact expanded commands in the run directory.

Exactly one motion-bearing n=2 attempt in this task. Startup failures before
motion consume no functional sample but are bounded by 20 minutes total.
On motion/planning failure preserve the boundary bundle, stop and diagnose;
do not modify the artifact and silently repeat the functional gate.

Pass requires both boxes complete pick, certified placement, release, existing
four-threshold verification, retreat/return, commit and confirmation. Box 2 must
consume box 1's confirmed map. Every recorded planning scene must satisfy G0;
both Select calls must satisfy 60 s and certification 2 s budgets. Report release
transport failures separately; they fail the full-cycle witness but do not erase
valid planning-stage observations. One pass is a functional witness only, not
n=3, capacity, S6/S7 or reliability acceptance. If n=2 data are absent, G4 is
not_evaluated even when all offline stages pass.

## Resource limits, artifacts and close-out

Bound the complete task to 4 hours wall time after dependencies are ready,
including <=120 minutes of active planning services and <=30 minutes of online
simulation use. Finish partial stages as not_evaluated when the bound is hit.
No request budget is increased. Do not run competing Gazebo/Isaac stacks.

Create one versioned runner for G0-G3, plus a report checker. Before running
the matrix, commit their CLI/help, exact commands, fixture hashes and profile
to commands.sh and campaign.json; these are required preparation deliverables,
not scripts presumed to exist today. The checker recomputes counts, timings,
thresholds and verdicts directly from artifacts and rejects missing samples.

Evidence root: docs/status/evidence/placement_search_efficiency/<campaign>/.
Required files: campaign.json, fixtures.json, commands.sh, install_manifest.json,
per-trial request/scene/certification bundles, edge_calls.jsonl, timings.json,
cache_events.jsonl, baseline_vs_optimized.json, regression_ids.json and verdict.md.
Use separate per-trial directories and preserve failed and superseded runs.

Final report answers: (1) scene/cache correctness, (2) remaining online planning
success and latency, (3) largest measured cost, (4) whether the one optimization
passed, (5) online n=2 witness outcome, and (6) exact unmeasured boundaries.
Write the role note and lifecycle result in the existing lineage when dispatched.
No automatic merge. An unsuccessful optimization does not block delivery of a
complete diagnostic result, but must not be labelled an optimization pass.
