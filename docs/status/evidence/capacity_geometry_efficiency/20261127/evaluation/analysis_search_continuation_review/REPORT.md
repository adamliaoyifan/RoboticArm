# Seed0 terminal search continuation: independent design review

This is a read-only review of the closed terminal evidence `a0c0f114` and frozen
product `6ca6abfb7f59bf5ce2736a12f3e8851d3dbc7ddd`. It proposes no already-validated
behavior fix. No product, contract, frozen engineering tool or previous result
was changed; no native/ROS/simulator call or future box sequence was consumed.

**Exact repeated successful IK calls are not interchangeable search results.**
Of 47 pairs of successful plane queries with identical effective request fields,
35 returned different joint vectors; 29 differ by more than 1e-6 rad and 21 by
more than 0.01 rad in at least one joint. The largest difference is 3.976371679
rad (2.988079292 rad after per-joint wrapping), from requests `15308.cdr.gz` and
`15560.cdr.gz`. This is more than serialization noise or a full-turn-only change.
Their request/response hashes, input fields and outputs are in `ik_inputs.json`
and `effects.json`. Reusing one successful result would remove observed seed
diversity; it is not an equivalent computation shortcut. This does **not** prove
that any of those alternate states leads to a successful outside IK or route.

The priorities supported by the evidence remain Python scene construction and
the floor/upper opportunity policy. Skipping already-useless inside checks would
save only 0.536 s of archived native-call host intervals, and is not a material
explanation or proposed main repair for this approximately 1,199 s preparation.

## 1. Why the remaining floor work did not resume

Floor used 25 branches (`32-ceil(32/5)`) at request +195.890 s, long before its
80% time boundary. Upper then inherited the complete remaining planning deadline.
It materialized 367 candidates: 365 geometric prefilter refusals and two time
deferrals, with no native upper candidate. Refusals correctly do not charge
native/branch credits. Upper did not exhaust its retained iterator; it reached
the deadline, where `not stopped()` prevented `floor_continuation`. Final credits
were slots 7/32, native 13/64, branches 25/32. A finite budget failure is not
floor exhaustion, bin-full or an unreachable-box conclusion.

The narrow policy owner is `joint_operation/search_schedule.py:134`
`SearchSchedule.candidates()`. An initial finite upper window after early floor
credit exhaustion could return time to retained floor work. This changes
opportunity allocation; it has not established another legal carry witness.
The exact upper window formula and trigger remain design choices, not values
validated by this review. Existing normative 80/20 allocation and unused-share
transfer are at `docs/architecture/placement.md:122`.

Ten deterministic controls in `schedule/` establish the following boundaries:

- Merely shortening `active_deadline` still blocks continuation: restore the
  next phase deadline **before** calling `stopped()` at the transition.
- Reuse the same floor/upper iterators and monotone global counters. In the
  illustrative synthetic workload, floor resumes at index 13 and branch counts
  reach 32 without resetting native, slot or branch usage.
- If floor then exhausts while upper remains pending, revisit the same upper
  iterator. Otherwise an added finite upper window creates a new work-loss bug.
- Cancellation, total time, improvement deadline and exhausted global credits
  still win. An upper stage that uses all remaining branches leaves none for
  floor even if its time window ends early.
- Returning to the floor producer does not resume a candidate's abandoned
  native branch loop. `planner.py:343–357` has no retained pick/place cursor.

The detailed source hooks, expected observations, negative controls and second
order effects are in `schedule/REPORT.md`. A shorter upper window can postpone
a feasible upper candidate or change the eventual incumbent. Candidate scene
construction is synchronous and lacks a deadline argument, so cooperative
handoff can occur only after that work returns; no hard overrun bound was tested.

## 2. What actually repeats in the 25 carry attempts

`review_ik_inputs.py` decodes only the 2,100 archived aperture requests through
the frozen `campaign_report.Evidence` / production CDR decoder. It validates each
stored/raw boundary hash and scene byte hash, then compares every effective
request field: snapshot, model, complete scene bytes (by validated SHA), target
pose, **raw** seed joints, pickup-departure descriptor, support payload ID and
budget. Only the unique request ID is excluded from the comparison. Scene bytes
include current robot state, attachment geometry, world objects and ACM; neither
pose coordinates nor joints are rounded or wrapped for identity.

| Phase | Calls | Scene + target identities | Complete effective identities | Extra repeated memberships |
| --- | ---: | ---: | ---: | ---: |
| Plane | 1,800 | 360 | 1,344 | 456 |
| Outside | 150 | 26 | 138 | 12 |
| Inside | 150 | 26 | 138 | 12 |

Every repeated identity occurs twice, within one candidate's two different carry
branches. All requests share the same model, 0.2 s budget, empty support payload
ID and default empty pickup-departure descriptor. There are 13 distinct scene
and snapshot identities, 25 place-entry seed vectors and four current-carry seed
vectors. The 13 local candidates each supplied two native pick and two native
place branches. Twelve candidates received two carry attempts and the last one
received one.

`pick:generic-0` is a candidate-local branch label, not proof of identical full
queries. `planner.py:338–350` visits picks outermost, places innermost; the
production candidate cap is two (`prepare_node.py:158`).
`LocalBranchSearch.placements()` first emits one preferred legal winding from
each place family, then raw fallbacks. Thus two place families under the first
pick exhaust the candidate cap before the second pick is tried. The baseline
behavior control reproduces exactly this with two picks/two places/cap two.
The 37 `equivalent_local_branch` diagnostics in the terminal record are proposals,
not 37 additional native attempts or proof of connected routes.

The native second-pick outgoing state also cannot universally be collapsed into
the first pick: seven of thirteen pairs are near integer-turn variants with
different raw paths; other pairs have substantial wrapped differences (maximum
3.141585356 rad). Bounded joint winding, alignment and route motion remain relevant.
Round-robin pick/place opportunity ordering under the existing cap is a plausible
separate policy change; it would trade a place-family opportunity for a pick-family
opportunity and is not yet justified as a higher-success ordering.

For outside IK, the 26 scene/target identities each contain three or six calls.
Seed differences reach 9.412294545 rad raw and approximately pi after wrapping;
138 complete-input identities is the proper exact count. The seed is the preceding
successful plane result, so the observed plane variation directly changes outside
inputs. A scene/target-only negative cache would erase those distinct attempts.

Of the 456 repeated plane groups, 409 pairs failed and 47 pairs succeeded; no pair
changed its success/failure class in this finite record. All 12 repeated outside
pairs failed. This observation does not make failure permanent: native
`snapshot_tool_ik.hpp:139–159` gives `setFromIK` at most 0.05 s, bounds checked-state
count and query time, and returns `NO_VALID_IK` for an unsuccessful finite search.
`complete` records that budget/check-cap completion contract, not exhaustive IK
infeasibility. `last_contact` is not a complete reason distribution.

## 3. Computation savings and the evidence still required

| Candidate change and exact owner | Existing evidence | Required boundary and second order effect |
| --- | --- | --- |
| Remove three private scene deepcopies in `scenes.build_operation_scenes` (called by `candidate_geometry.py:31`, `preparation.py:405`) | Terminal `candidate_scenes` union 906.929 s; independent review of isolated `a8cffcd5` found no changed ownership/ACM boundary; 41 + 65 existing controls and one full decoded-message comparison passed | Best-supported computation optimization. Current frozen product remains unchanged. One microbenchmark is not a latency distribution, total-cycle speedup or extra floor opportunity. Integrate/install/test only in a separate generation. |
| Finite initial upper window in `SearchSchedule.candidates()` | Actual quota/time trace plus ten source-level synthetic controls | Opportunity-policy change. Preserve generator tails, resource counters, cancellation, improvement and validation reserve; exercise real preparation/planner consumer. No new carry success demonstrated. |
| Pick-family diversity before second place family in `planner.py:338–357` | Pick-major order plus cap two explains all 25 first-pick attempts | Requires explicit order/cursor ownership, alignment-cache accounting and controlled native comparisons. May lose the second place family's successful opportunity or add alignment cost. Do not increment existing caps merely to conceal this tradeoff. |
| Avoid `inside` refinement after failed/incomplete `outside` in `aperture.py:139–145` | All 150 inside calls are discarded; current behavior independently reproduced for both complete and incomplete outside refusal | Logically redundant for that crossing tuple, but low priority: only 0.535853 s host union / 0.170688 s service sum. Must distinguish skipped diagnostics, preserve interrupt behavior and test the success path. Does not fix missing outside witness. |
| Cache IK positive/negative outcomes in `ik.py` or router | Same-input positive results vary materially; finite negatives are not exhaustive | **Not an equivalence optimization.** Even positive reuse changes successor seeds. Any limited attempt memoization must be declared a changed search policy and evaluated; never turn finite failure into permanent infeasibility. |
| Hoist geometry/scene processing before full phase materialization | 365 proven necessary-condition refusals still paid materialization cost | Possible future redesign, not verified here. It must construct the exact same unloaded/attached geometry, transforms, ID removal and ACM support semantics; compare full actual-query verdicts and legal positive controls. Target-only or old-proxy geometry is insufficient. |

For the discarded inside call, the current router stores no successful result
for a subsequent tuple: `_seeds()` derives seeds from start, goal and Atlas, and
the local inside variable is lost at `continue`. The native result remains useful
diagnostic evidence only. Removing the call changes `aperture_crossing_ik`'s second
reason; a skipped field must say `not_attempted` rather than manufacture an IK
failure. The caller terminal reason remains finite aperture search incomplete.
`NativeSnapshotIKPort.refine` checks stop/busy/readiness before dispatch and owns
RPC identities; skipping a call must not create an RPC receipt, fabricated duration
or global native credit. The 64 native credits here count candidate local solves,
not the 2,100 aperture IK RPCs; branch and pose credits also remain unchanged.
Skipping an IK call can alter timing and solver internal evolution, so logical
dead-work elimination is not a bitwise whole-run equivalence claim.

Appropriate existing behavior-test homes are `test_search_schedule.py`,
`test_joint_operation_planner.py` (failed carry alternative, child expiry, alignment
failure and candidate cap), `test_local_branch_search.py`, and
`test_aperture_routing.py` (ordered plane witness, alternatives, cancellation,
deadline and endpoint-seed retention). This review ran three additional baseline
Python controls using those frozen fixtures, not a proposed product patch.

Before claiming that pick diversity, different aperture seed ordering or bounded
duplicate suppression improves carry, use a prospectively frozen native control
matrix on these exact archived candidate scenes/model/targets: both pick starts,
both place families, raw winding preserved, equal total attempts/time, all repeated
positive and failed inputs retained. Capture exact returned states, budgets,
contacts and attempted edges. Define fixed repetition/sample rules and record
partial/timeout outcomes; one failed seed is never a hard rejection. A successful
outside IK still needs ordered outside/plane/inside edge validation and full-chain
certification. These native controls were **not run**; their result is
`not_evaluated`.

## Reproduction and limits

Run `review_ik_inputs.py --output NEW_PATH` through the frozen workspace's
`scripts/production/run.sh /usr/bin/python3` with `PYTHONDONTWRITEBYTECODE=1`, then
`summarize_effects.py` against its declared local input. The scripts refuse to
overwrite outputs. `baseline_behavior_controls.py` uses the same frozen Python
environment; `schedule/synthetic_controls.py` uses plain Python. Hash manifests
bind code, archive inputs and generated outputs. The first extractor attempt
failed because `campaign_report` exports no interval-union helper; its log is
preserved. The corrected script has an explicit interval union with overlapping
and empty controls, and produced `ik_inputs02.log` / `ik_inputs.json`.

Eleven identity/union assertions, three baseline consumer controls and ten
schedule design controls passed. They are deterministic finite invariants, not
population reliability or native feasibility measurements. Native service times
are contained in host call intervals, and those lie inside carry/search stages;
none is added to parent elapsed time. Archived duplicate-call intervals describe
observed work, not guaranteed counterfactual savings. No changes to safety margins,
geometry uncertainty, ACM permissions, search cap or scoring were made.
