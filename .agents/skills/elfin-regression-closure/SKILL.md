---
name: elfin-regression-closure
description: Diagnose recurring failures or multi-round rework in the elfin workspace, audit acceptance tools, and turn demonstrated common causes into verified prevention. Use for retrospectives, recurring repair, or reissuing acceptance after retirement/startup failures, rather than routine first-time edits. Closing a merged branch, its eval data, plans, or discussions belongs to elfin-repo-closure, not this skill.
---

# Elfin regression closure

Resolve the repository root with `git rev-parse --show-toplevel`. Read
`docs/agents/INDEX.md` and `docs/architecture/validation.md`; follow their task
lifecycle and evidence pointers. The historical case catalogue is
`docs/status/reviews/MONTHLY_REWORK_REVIEW_20261117.md`.

Closing one merged branch, its worktree, plans, discussions, and eval data is
[elfin-repo-closure](../elfin-repo-closure/SKILL.md). Do not reuse this
retrospective procedure for that cleanup.

For a retrospective, freeze the requested time window, local-ref scope and dirty
state before analysis. Index commit subjects and dated notes, then inspect
primary records and relevant diffs for candidate families. Count search hits
as leads, not bugs. Separate requirement changes, valid exploration, tool bugs,
product bugs and incomplete evidence. Record unavailable chats, discarded edits
and missing original bytes as limits; do not manufacture effort totals.
Before claiming an artifact lacks a field or event, inspect its bound original.
A diagnostic projection may intentionally omit it; absence from that projection
does not establish absence from the run. Cite the original path and identity.

For an active recurring repair, identify the violated invariant and trace the
whole producer → transport → actual consumer → verdict path. A second local
repair calls for that trace, not another guess at the latest symptom. Compare
competing explanations against the first failing event and preserve the exact
consumed input before another live attempt. Teardown errors and topic presence
alone are not causal proof. Simulation authorization and exclusivity remain
governed by the existing lifecycle rules; this skill grants no extra actions.

Connect each proposed common cause to independent observed cases. Choose the
smallest enforceable prevention: an existing-tool invocation, a boundary
regression, a rule at its owning document, or a focused reusable automation.
Avoid adding prose that repeats a rule already present; identify where it was
not enforced. State what the prevention would catch and what it cannot prove.

When changing a judge or runner, qualify healthy and negative cases through
its real CLI, checking exit status, verdict and the specific violated rule.
Use `scripts/validation/gate_controls.py` with a caller-owned control matrix;
read `docs/architecture/validation.md` for its schema and limits. Preserve all
failed controls. A healthy factory is appropriate in tests, never as a source
of observed production facts. Do not route a control through a private helper
and claim coverage of an official path it never called.

Reuse archived failures offline first. For changed runtime code, use the
existing production build/install parity checks and retain affected-scope
evidence. Keep collector identity separate from judge identity. Write a new
rejudgment result; do not overwrite historical verdicts or substitute current
hashes for missing original ones. New live cases require their existing
rehearsal, capture-health and freeze gates, not merely this skill's controls.

Before reissuing acceptance after retirement/startup failures, apply
`docs/architecture/validation.md`'s current-consumer and scoring-scope rules:

- Verify which repairs already exist. Retired IDL/tool references must disappear
  from active inventories and tests in the same change, while historical evidence
  remains untouched. PF-A1's old implementation-name assertions are a recorded
  counterexample: retain supported-boundary behavior, not dead source structure.
- Keep environment readiness separate from scored product units and unrelated
  hardware/migration debt. Do not copy a one-product-run limit into rehearsal.
  For the installed O/RGB-D route, use `scripts/production/rehearsal.py`; the
  legacy `sim_startup_rehearsal.sh` sources a different install environment.
  Read `scripts/production/SIMULATION.md` for the exact command and retry limits.
- A matching URDF log signature identifies a symptom, not a proven root cause
  or proof that a refactor is uninvolved. Retain attempt counts and elapsed time;
  never retry scored failures or hide failed starts behind the final ready result.
- Supersede the claimed generation with a frozen replacement plan. Qualify any
  changed coordinator through its real CLI with synthetic healthy and negative
  producers before assigning a read-only evaluator; these controls do not prove
  live simulation success. Record the evaluator's no-edit constraint explicitly.

Finish with a case-to-cause-to-prevention ledger, actual command results,
remaining `not_evaluated` items, and a role note. A scoped tool or finite
regression pass must retain its scope in the task Result and user report.


For an ambiguous simulator/control RPC, separate transport acknowledgement from
receiver state. An exit-zero CLI can still report a timeout on stderr: retain
both streams and timings. Test absent, acknowledged and applied-with-delayed-
reply controls through the actual adapter. Topic absence does not prove
nonexecution, and a StringMsg lacks entity/attempt identity. Reconcile the
actual receiver state against frozen entity IDs; keep unknown ownership across
exceptions, outer timeouts and duplicate callbacks. Do not resend a mutation
without proven nonexecution or receiver-side deduplication. Share a deadline
across nested producer stages within the caller's existing response budget.
The demonstrated case is `docs/status/evidence/rigid_attachment_repair/20261118/`;
its native fixed-joint controls establish finite coverage, not a population
success rate or proof of the historical transport root cause.


For production startup and long-run capture repairs, prove the installed native
library actually mapped by the simulator; rebuilding a vendored source does not
select it. Compare effective controller parameters with the previous qualified
run: a URDF transport repair must not silently activate an unrelated gain patch.
A bounded idempotent parameter read may retry within one steady-clock deadline;
remove expired pending requests and keep terminal refusals distinct from retries.

For sensor/voxel disagreements, trace the exact rejected map identity back to
individual raw rays before changing occupancy policy. An iz0 voxel top is a
quantized bound, not a measured obstacle height. Qualify a sensor-generator fix
on both a known empty surface and a real raised obstacle, with unchanged-ray
controls; geometric reference stays offline. Test texture endpoints and corners
through the native renderer: arithmetic angle equality alone missed UV roundoff
that returned a fixed range sentinel. Preserve failed patches and loaded-library
mismatches separately from product failures. The Fortress last-ray controls and
colcon installation proof are in
`docs/status/evidence/capacity_closure/20261125/g3_failure_review/`.

For native rendered-sensor controls, retain the first frame and subsequent
steady frames separately. An internal stitching canvas initially visible to
the physical scene produced first-frame-only obstacles; hiding it at creation
restored first/steady equality without changing steady data. Do not discard
the first frame to qualify the sensor. Bind the analytic oracle to finite
fixture extents and range limits: an infinite-plane distance outside the SDF
is not ground truth. Keep those out-of-domain returns in a separate error
count, rather than silently omitting them. Controls and rejected precision
candidates: `capacity_closure/20261125/provenance_diagnostic/analysis/sensor_direction/`.

Check diagnostic budgets at their ownership boundary: request, box and campaign
are different lifetimes. In particular, a box's recovery allowance cannot be
sent unchanged as a single Action budget: bind its cap to the same resolved
runtime setting and test the actual acceptance boundary. Follow every owned child, not only the first failing
collector: compare its time/cardinality/storage bounds with the maximum workload,
and require its liveness, final summary and per-unit raw-byte coverage in the
actual parent verdict. A clean exit or one early sample cannot prove whole-run
coverage. The reference recorder's old3600s/300-pose/global256-pair limits were
missed after the driver/request budget repair; the new official
`reference_capture_audit.py` controls preserve that counterexample. Preserve prior files when renewing a request allowance,
and classify capture exhaustion separately from product search or capacity.
Exercise passive collectors with real ROS native array types and unavailable
JointState values; preserve nonfinite measurements explicitly rather than
crashing or substituting zero. A live process alone does not prove capture: gate
on received sensor/clock data and actual loaded-library identity. Production
builds must compile installed Python in memory because colcon copy/install can
exit zero with invalid Python. Controls and limits from the demonstrated case
are in `docs/status/evidence/final_qualification/20261119/engineering/`.

When an evaluator sees an unexpected signal or child exit, reread its authoritative
thread and stop record before classifying it or launching again. The GEN5
reference-capture engineering stop was wrongly called a harness signal leak;
its attempted restart was rejected before node creation. Preserve the original
observation, append the correction, and honor the frozen no-retry scope.


For sparse or event-driven streams, establish stage applicability before imposing
minimum samples. GEN6 seed1 never reached execution and the contact sensor only
publishes on contact: zero events could not measure collision freedom and was
not evidence of transport loss. Require independent complete stage journals and
consistent raw empty-byte identity before a narrowly scoped `not_evaluated`.
Never let that classification waive pose, owner, cadence or execution obligations.
Keep recorder identity/raw exit separate from the new consumer rejudgment.

Bind diagnostic parameters to effective run receipts and archived configuration,
not similarly named defaults. The packing diagnostic's .05/.05 margins disagreed
with recorded .02/0, and the native URDF gain patch could have silently activated
.8 instead of effective .1. Test actual CLI failure on missing/unarchived inputs
and vary renderer inputs to prove captions follow the measurement. These repairs
must not change product margins or controller gains.

A prose STOP did not prevent GEN6's next launch; a second actor then interrupted
owned cleanup. Use the qualified `qualification_campaign.py` owner and matching
atomic control file for future serial cases. Only that owner signals its child,
at most once; original terminal outputs forbid restart. Control-file and repeated
cancellation CLI tests exercise the boundary. They do not prove product reliability.
Case/control evidence: `docs/status/evidence/final_qualification/20261119/evidence_repair/`.

Measure time coverage from each required topic's actual retained timestamps;
snapshot flushes themselves can block recording. Replay real archived traffic
through the recorder and check continuity across file boundaries before changing
the capture schedule. A deferred full-window flush must qualify retention for
both pre/post intervals, not just prehistory; keep the final gap gate unchanged.
The capacity renderer-generation failure review includes native split/deferred
controls and the distinct Action-budget failure.
nonempty bytes and bag-wide duration cannot establish a pre/post failure window.
GEN6/7's25s hold outlasted a~15s cache, and a latched static TF inflated metadata
to334s despite missing every pre-failure camera frame. Earlier request/reference
budget repairs did not enforce this final consumer. `failure_window.py` now
consumes actual high-rate topic indexes and clock brackets in the parent verdict;
runner-owned pre/post snapshots preserve the trigger window without changing
product hold/actions. Real ROS short-cache positive/delayed-negative controls
exercise the same parent polling/RPC boundary. Treat the new collector control
pass separately from old incomplete runs; neither a written rule nor a fresh
happy-path product pass covers a failure path it never reached.

Check alternate evidence providers before generalizing one missing artifact to
all upstream data. The GEN7 canonical sensor bag lacked its pre-window, while
the per-box observer CDR ring retained most inputs (~9.94..10.02s by topic).
Preserve each clock/trigger scope and check gaps; min/max over unrelated box
windows can manufacture false coverage. Report missing canonical replay bytes
separately from unavailable causal inputs, and append corrections explicitly.

For slow preparation, distinguish contact proposals, candidate geometry/scene
construction, native path search and trajectory time parameterization before
calling the whole delay an optimizer timeout. GEN8 seed0/2 spent about279s
constructing bound candidates, including private phase scenes before cheap
placement admission; seed2's earlier box instead spent187s in carry connection.
Profile recorded inputs offline after scored runs stop. Keep safety isolation
and ownership checks; assess earlier rejection or immutable caching only with
equivalent admission/scene behavior. A profiled subfunction is not an exact
historical wall-time attribution. See `final_qualification/20261119/root_g8_analysis/`
under `docs/status/evidence/`. Role-note metadata is another consumer boundary:
run the existing scoped document validator before closure, keep lifecycle status
separate from product verdict, and preserve originals when normalizing reports.

For layered packing search, test rejected work and time-slice expiration through
the scheduler, not only successful candidate yields. Keep the exact paused
contact/candidate cursor: consuming its dedup key before a handoff and then
advancing loses an untried branch. Validate boundary proposals together with
nearby retained interior candidates under the native candidate cap; hull equality
does not prove positive native mesh clearance. The 2026-11-19 packing-search
controls demonstrate these scheduling properties, not live packing capacity.
Early-admission benchmarks must compare identical decisions and accepted private
scenes; cache benchmarks must compare identical proposals and complete work.
Missing historical transforms or predicate inputs are `not_evaluated`, even when
today's fixture replay passes. Evidence and executable controls:
`docs/status/evidence/packing_search_optimization/20261119/` and
`src/luggage_planning/test/test_early_candidate_admission.py`.


When a bounded search still spends its budget before native work, measure the
producer as well as the consumer. A post-materialization prefix cap does not bound
Cartesian generation; test generated-object counts and exact pause/resume order.
Profile the dependency closure of a supposedly pure bind: G1 still decoded the
entire immutable scene for every association check. Own that validation once per
request and test fresh-request rejection, standalone compatibility and identical
outputs before caching it. Preserve full scene isolation for accepted branches.

Separate scene reuse from IK-result reuse. In the 2026-11-27 terminal archive,
35 of47 identical successful IK request pairs returned different joint vectors;
memoizing one answer would remove observed search diversity. Compare model,
full scene/ACM/attachment, target, raw seed and budget before calling requests
duplicates. A finite failed IK search is not a permanent negative certificate.
For private phase-scene copies, determine which mutable values actually escape:
retained immutable CDR outputs can preserve isolation without repeatedly copying
every static mesh. Verify decoded fields and retained outputs; freshly serialized
wire equality is a separate measurement from frozen artifact hash identity.
See `docs/status/evidence/capacity_geometry_efficiency/20261127/evaluation/`
`analysis_search_continuation_review/` and `analysis_scene_materialization/`.

Test opportunity fairness at the actual consuming cap across regions AND grasps.
The earlier repair made boundary/interior/contact groups atomic to preserve grasp
alternatives; original3 then spent all eight placement credits in one deep band.
Neither local round-robin nor an associated group proves whole-search coverage.
Keep associations as evidence, but permit branch-level preemption and retain
nominal targets without waiting for a frontier suffix. Protect both properties
through the production preparation/native boundary, with deep-refusal/shallow-
success and alternate-contact controls, not private iterator spelling.

Audit every independent stop bound (placement, native, branch, wall clock) before
calling an early return a timeout. Original3 had eight admitted slot names,
16 native branches and no native-cap event: the old-source control reproduces
closed generators with pending frontier work and ineffective floor continuation.
Remaining wall allowance does not prove an orphan worker; record outstanding RPCs
at response and distinguish unavailable historical server traces. Check native
credits before pulling an expensive candidate, not after materialization.

Anytime search must retain the selected plan together with its own candidate,
scene identity and receipt. Test later refusal, equal score, cancellation, late
certification, and latest-map rejection; the last yielded candidate is not the
incumbent. Suspended regional producers retain geometry, not full phase scenes.
Shape metrics run only for certified alternatives and serialize native numeric
types; unknown cells and zero Atlas seeds must not become false safety proofs.
Controls: `test_search_coverage.py`, `test_search_incumbent.py`,
`test_search_schedule.py` under `src/luggage_planning/test/`. Old failures and
new measurements: `docs/status/evidence/packing_search_coverage/20261119/`.
These are mechanism controls, not product/capacity/reliability qualification.

For search-coverage repair, count coverage at the consuming native boundary.
In g3, three nominal regions rotated but actual native work stayed in the deep
region: rejected first representatives and uneven frontier production let the
fast region spend all shared slots. Exercise delayed/empty producers, rejected
representatives with later legal interior poses, time deferrals and phase handoff;
assert actual admitted/native regions, not placement_attempt rows. Charge scarce
credits at dispatch and keep deferred work distinct from exhausted work. Historical
winning poses are hypotheses until checked against the current map and grasp.
Controls: `src/luggage_planning/test/test_native_region_coverage.py`; preserved
stage correction: `docs/status/evidence/packing_search_coverage/20261119/g3_review/`.

After a cheap prefilter, recheck cancellation and the owning slice deadline
before charging native credit or querying Atlas: the filter itself can exhaust
the slice. Assert actual native dispatches equal charged credits. For logical
timeout tests that write CDR or issue fake RPCs, share a controlled clock between
the loop and RPC boundary; a tiny real-time allowance tests machine load instead.
Preserve the original failure and validate unchanged refusal semantics, rather
than rerunning unchanged bytes to green. Controls: `test_preparation_geometry_prefilter.py`
and `test_operation_runtime_maps.py`; evidence: `capacity_geometry_efficiency/20261127/`.

For observed-map admission failures, join records by their producer and exact
identity before subtracting counts. G11's384 release-reason rows were352 bound
branches plus32 frontier checks; the reproduced nominal feasible pool matched
all22 admitted preparation poses. Different stage units did not establish lost
candidates. If one archived request belongs to both a terminal cohort and a
positive-control cohort, compare the frozen index's exact identity multiset and
report memberships separately from unique witnesses. Do not silently deduplicate
or claim independent extra samples. The20261127 prefilter's128 memberships were
127 requests and19 positive rows were18 witnesses; its corrected auditor rejects
arbitrary duplicate substitution and preserves the first failed audit. Its pytest
selection controls also distinguish complete parameter IDs from similar name
prefixes (`engineering/test_offline_audit.py`).
`audit_placement_admission.py` retains exact point/binding keys and
lossless pair verdicts; its finite-domain completion does not prove continuous
infeasibility. Native surface top is a voxel upper face, not measured obstacle
height. A compatible measured hit is not its unique historical cause, and
suppressing a hit leaves unknown rather than authorizing free. Compare both
unknown and occupied blockers where a first-failure label can hide coexistence.
The bounded diagnosis, cache parity and remaining physical-source limits are in
`docs/status/evidence/packing_admission_repair/20261122/engineering/REPORT.md`.

For observed-only qualification, distinguish an integrated acquisition from a
useful ray through the owner's domain. Join epoch, geometry/config identity,
observed revision AND acquisition cutoff; a map revision may stay unchanged
while later observations continue. Compare valid finite prefixes with the
actual failing enclosure before blaming filtering or adding dwell. An endpoint
before an unknown cell is evidence of foreground occlusion, never permission
to clear behind it. FOV containment and limit-legal winding do not establish
visibility; q+2pi changes coordinates, not the physical robot branch. Compare
alternative physical IK branches with the same camera target, actual robot
model and guarded full-arm route, preserving one native call/action budget.
Own-robot predicted visibility is not measured environmental clearance. The
qualified static controls and explicit residual limits are preserved under
`docs/status/evidence/packing_admission_repair/20261122/observation_followup/`.

For dual-sensor view changes, compare both sensors from their own calibrated
origins and clip rays through the actual opening polygon. FOV-only gains can
include rays passing through a side wall; transformed edge tangencies need a
numerical control. A floor-only gain can lose substantial upper-volume coverage.
Condition paired baseline/alternative predictions on the same available measured
unknown cells and preserve gained AND lost keys; counts are not set dominance.
Use a complete pre-view snapshot already captured by its owner through an
explicit immutable context, not another map RPC or mutable driver cache. Bound
local refinement/prediction within the existing native-call deadline. Keep one
intent/native call/action; native or guard refusal cannot trigger another view.
Predicted own/public occlusion remains a ranking model with stated omissions,
never observed free space or actual information gain. Controls and the archived
selector fixture: `src/luggage_gazebo/test/test_startup_view_{intent,inputs}.py`
and `docs/status/evidence/packing_admission_repair/20261122/view_intent_implementation/`.

Optional-model fallback must distinguish valid unsupported inputs from corrupt
ones. Check finite calibration before raising an exception the selector catches
as compatibility: nonfinite distortion previously reached native IK and motion.
Exercise refusal at the driver boundary with zero downstream requests, alongside
a finite unsupported control that retains the existing guarded baseline. See
`docs/status/evidence/packing_admission_repair/20261122/view_input_boundary/`.

For repeated native service timeouts, bind both response address and routing
identity before attributing sensor load or increasing timeouts. A controlled
receiver callback can finish while its response is unroutable. Qualify fresh,
reused-address and persistent-client cases separately; keep diagnostic endpoint
forcing out of product code. Attachment's single native worker owns one endpoint
and never restarts/replays after uncertainty. This finite transport counterexample
is in `capacity_closure/20261125/recovery_generation/failure_review/transport_control/`.
Diagnostic snapshots may retain stale evidence without returning a planning
snapshot; test that the same lease remains forbidden by planning admission.
