# Packing search optimization implementation and evidence

Latest: measured post-G1 repair passes engineering at `bfd0007d`:1,083 parents
+153 subtests,15-package build,279 install checks, six-leg measured-input native
validation and unscored startup. See `repair_g2/REPORT.md` and `summary.json`.
New artifact product efficacy is not_evaluated; a concrete generation2 proposal
is pending its scored-budget decision. The following G1 verdict stays unchanged.

Engineering gates pass. Fresh original-three-box evaluation fails its 3/3 gate:
2 boxes completed; third preparation returns SEARCH_INCOMPLETE. Mixed seeds0/1/2 complete2/0/1 boxes, respectively; each first-three gate also
fails with SEARCH_INCOMPLETE. All four failed-case captures are complete.
Frozen product artifact is d8f60324 plus archived working bytes. No density,
capacity or population reliability improvement is claimed.

Implemented: geometry admission before private scenes; actual-envelope frontier
with retained nearby interior candidates; floor/depth-region/compactness order;
exact request-local contact reuse; resumable80/20 search after certification
reserve; replayable actual admission inputs; separate position/pose/branch ledger;
complete time accounting. Margins/support/release/motion limits remain unchanged.

The final offline gate passes1,057 parent tests and153 subtests with exact parent
ID equality and0 failures/errors/skips. Final15-package build passes; installed
imports/resources279/279 agree. Native synthetic prepare passes. On actual archived
S20 accepted-contact inputs, the first exact boundary candidate collides, then
its retained interior continuation [.515,-.095,.63873339] certifies all six legs
in22.47s. All native requests/responses and cleanup are durable. This is a changed-
target native validation, not full historical preparation replay or live packing.

Fixed-work evidence: recorded1425-object scene plus explicitly synthetic refusal
case,3 alternating pairs, median1.562861s→0.115816s with identical refusal and
scene calls1→0. Contact cache preserves82 archived frozen query outputs (8 unique),
median ratio0.225 on that fixed workload. Full historical260k-scan proposal order
is unavailable; no claim that the entire144.8s historical stage now takes this
microbenchmark time. New admission controls reproduce48/48 decisions; historical
rejected branches lacking R_bc/effective inputs remain not_evaluated.

O5 re-reports all3 historical runs,7 preparations and4 executions with zero time
accounting residual. Native search, trajectory parameterization, planned duration
and actual execution are separate; unavailable timeout/retry branches remain
not_evaluated. Existing timers now capture geometry and scenes independently.

Startup preflight passed once in35.335s with complete capture and clean teardown.
Fresh evaluation is constrained by the frozen O6 contract: original3/3 and each
mixed seed0/1/2 first3 required, mixed runs continue at most10 for exploration;
no30-box extension, no scored retry, no evaluator source/tool/config changes.

## Evidence

- O1/README.md and O1/gen8_inventory.json: replay completeness and missing inputs.
- O2/early_admission_benchmark.json and O2/pause_controls.log: same-work improvement
  and pending-candidate continuation.
- O3/native_deep/README.md and attempt05/audit.json: actual S20 full-chain proof.
- O4/: exact cache controls and archived query subset.
- O5/: timing reports and measured coverage.
- offline_final/: exact collection/execution, logs, JUnit and runner.
- build_final/: build receipt and installed parity.
- O6/freeze/: source archive,dirty bytes,7,434 original protected inputs.
- O6/dispatch_receipt.json: final7,439 protected files and exact contract hash.
- O6/claude_eval/: actual independent campaign outcomes; inspect terminal owner
  result and evaluator StopAck before treating campaign evidence as complete.

## Original-three-box observed failure (G1 completed)

Driver completed two boxes, retained the third failed preparation and its
stationary capture, and classified the stop as search_incomplete with
capture_complete=true. This is neither a full-container claim nor unreachable.
First/second preparations took28.364/31.324s at the service boundary; their
actual adopted positions are deep floor targets, with exact admission plots in
analysis/original3/request01 and request02. Full driver prepare stages include
additional boundary work and take30.886/33.815s.

Third response0243_prepare_response.cdr reports295.569s. Its recorded stage
measurements include candidate_geometry134.775s, placement_frontier103.904s,
scene materialization19.779s and local paths9.648s. These are stage measurements,
not an independently partitioned wall ledger; whole_preparation is nested and
must not be added again.519 bound branches comprise511 admission refusals
(260 outside hull,251 occupied) and8 native candidates. Recorded floor targets
are in depth region1, x[-.235,.085]; the eight native candidates are upper. The
80/20 handoff records floor_search_incomplete explicitly.

Source-established mechanism: bind_candidate_geometry calls
admit_pickup_association for every binding, and that function deserializes the
complete frozen PlanningScene. This is a candidate repeated-work cause, not yet
a profiled attribution of all134.775s. Similarly, bound_frontier generates a
cross-product of occupied-cell-derived coordinates before its128 admission cap;
the cap does not bound raw proposal generation. Exact contribution and competing
causes need offline profiling after the live campaign, avoiding measurement
interference. No runtime fix or new scored retry is made during the freeze.

Raw derived measurements: analysis/original3_third_prepare_failure.json.
Planned motion durations: analysis/original3_planned_motion_partial.json.
The first/second carry plans are61.117/30.401s; these are not actual execution
durations or measured timeouts. Driver complete execution stages are177.826/
264.503s, respectively; their internal motion/observation waits require the
completed timing ledger before attributing the difference.

The original3 second-box post-place view interval is114.951s. Its recorded
observation-motion plan is97.972s over9 vertices, versus first-box7.475s over3.
Dispatch-to-terminal is107.721s versus7.568s; second view native request/response
is0.533s. Planned joint4 cumulative travel is13.221rad while signed displacement
is-2.848rad, demonstrating substantial backtracking in the selected trajectory.
This proves planned path length contributes to the long execution; it does not
prove why the native search selected that route or that a shorter certified route
exists. Source: analysis/original3_observation_motion_plans.json and
analysis/original3_execution_stage_intervals.json. Motion behavior remains fixed.

## G1 final product outcomes and verified follow-up

Original3=2/3; mixed0=2/3,mixed1=0/3,mixed2=1/3. The campaign owner PASS is
serial ownership only; the product report is FAIL. No full-capacity claim and no
rescore of G1. All four failure windows were captured.

After live cases ended, profile03 reconstructed the exact original3 third-request
map (confirmed bytes equal) and private scene from saved inputs. One association
call takes0.335s under cProfile,0.334s in scene deserialization. One frontier call
constructs51,238 Transform/PlacementCandidate pairs before128 admission checks.
The first128 replay candidate IDs and decisions/reasons exactly equal the live
prefix (prefix_parity.json); all128 reject. Timings are component profiles, not
extrapolated replacement wall measurements. profile01 has a diagnostic-script
argument error; profile02 stops on an overly restrictive pickup-presence assertion;
profile03 explicitly records the actual legal absent-pickup path. These are
offline instrumentation attempts, not additional product runs.

O3 read-only review is docs/agents/eng/2026-11-19_1341_packing-frontier-failure-review.md.
It identifies permanent prefix truncation and nested contact-stream starvation.
Seed1 spends75.662s, with contact proposal0.685s and carry connection53.780s;
its terminal BRANCH_CAP_OR_DEADLINE occurs before the floor deadline, proving
global branch-cap exhaustion. Eight native candidates share one geometry and
+90deg heading. This differs from the nearly300s original3/seed0 failures.

All nine actual preparation requests have separate accounting summaries and
exact-input geometry figures under analysis/<case>/requestNN; visual_manifest.json
records rendering/parity status. These figures do not substitute predicted poses
for actual occupancy or prove motion reachability.
