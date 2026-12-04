# 2026-11-19 -- Read-only O3 failure review

- role: eng
- agent: codex-frontier
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only continuation of O3 at source revision
`e9dbf2dfe8c90ee7c2069af02aa5f5144f2c0b62`. No runtime/test/config/install changes,
replays, native processes or simulation. G1 campaign remains frozen. Applied
`elfin-regression-closure`; this note records recommendations, not implemented
repairs or qualification. Root owns the repeated scene-deserialization analysis.

Generation1 O3 implementation completed its assigned finite module checks, and
generation2 paired-interior continuation passed its stated controls and archived
S20 native branch. Those checks did not cover the new live counterexamples.
This review exposes an original next-deep opportunity KR coverage gap, not a
retroactive claim that live acceptance passed. Repair design remains subject to
root's aggregate review after evaluator StopAck; no new implementation was claimed
and approved within-region compactness priority is not silently changed.

## Observed evidence

| Case | Relevant observation | Supported conclusion |
|---|---|---|
| original3 third | 295.57 s; geometry134.775/frontier103.904 s; 511 bound refusals,8 native; floor region1 265 attempted; upper region0 12 attempted | Most time is before native; next-deep original poses were attempted, floor not exhausted |
| seed0 third | geometry147.317/frontier93.003 s;82 frontier calls;593 bound refusals,8 native; floor region1 379 attempted/3231 unattempted; upper region0 19/19 | Repeated frontier work is substantial, but internal costs are not profiled |
| seed1 first |75.662 s; frontier.6745 s,continuations.7990 s,carry53.7798 s;8 native;floor region0 15 attempted/3525 unattempted,region1 4028 unattempted | Global native branch cap (root read actual terminal trace), not wall exhaustion |

Seed1's eight native proposals are four boundary/interior pairs, all exact
geometry digest `3334f61e7698f5fd1fab2da15221b3e17e186a9fc7cd0583d2fcb39ba6ade42b`,
heading +90 degrees and floor region0. Boundary x=.4244845080118656, interior
x=.405; paired y values in order -.505,+.115,-.005,-.025. Thus inner continuation
works, but all native opportunities are concentrated in one geometry/heading/
region; the last two pairs differ by only .02 m in y. Four align and eight carry
timers are consistent with two carry branches per four candidates. The small
summary deliberately stores no native-failure trace. Root subsequently read the
actual prepare response: final c045_030_f1_h0 branch reports
BRANCH_CAP_OR_DEADLINE at75.662s, before the~230s floor deadline, identifying the
global branch cap. request.candidate_limit=8 and admitted slots=8 coincide, but
the observed direct termination is branch cap, not global wall expiry.

## Source-established mechanisms

1. `bound_frontier` builds all unique x/y coordinates for each Z/quaternion slice,
   including occupied-cell offsets and every old transverse y. It materializes
   their full in-bounds Cartesian product and sorts it before the128 check limit.
   The limit bounds admission checks, not raw generation, sorting or memory.
   Cost is O(sum_s(|occupied|+|old|+|X_s||Y_s|)) generation plus raw sorting.
   The same map-derived axes are rebuilt for each exact geometry/floor cache key.
2. Prefix order is support height,depth region,-x,hash-derived slot ID. Admission
   refusals consume the128 quota. Compactness ranks only accepted members of that
   prefix, so it cannot rescue an unexamined next-deep proposal or other heading.
3. The result has incomplete status but no next cursor. Preparation caches this
   partial result for `(geometry.digest(),is_floor)` and never resumes the tail.
   A finite counterexample is >128 inadmissible deep raw poses followed by an
   admissible nonlattice next-deep pose: that pose never reaches admission even
   with time remaining. The stated O3 next-deep-before-centre KR is not guaranteed.
4. Old poses and identities are retained and sorted by depth; this is real
   continuation, demonstrated by region1 attempts in original3/seed0. It cannot
   restore missing continuous poses and has no finite-time coverage guarantee.
   `pair_boundary_continuations` starts only from accepted new poses, so an empty
   accepted prefix also yields no paired old interior opportunity.
5. Preparation prepends the same geometry's full cached frontier sequence for
   every associated contact/old placement. Global exact dedup prevents duplicate
   poses for the same receipt, but each stream can still advance the same geometry
   to its next frontier target before exposing alternatives. Eight distinct
   admitted slots and bounded native branch attempts can end opportunity while
   most original poses, headings and contacts remain untried.

The two long frontier stage totals do NOT identify which fraction is Cartesian
construction, sort, rank topology, admission, or diagnostic capture. No internal
profile or archived counterfactual was run. The exact128-prefix region mix in the
live failures is likewise not in these summaries. Mechanism is established;
historical contribution and achievable speedup remain not_evaluated.

## Minimal repair recommendation after StopAck and dispatch

Do not merely raise/remove128 or add a centimetre margin. Separate request-local
proposal discovery/cursor from bounded consumption. Preserve original candidates,
exact geometry/map/slice binding and current approved region/compactness priority.
128 should be a resumable work chunk, not a permanently discarded suffix. Keep
an explicit cursor across layer handoff; check cancellation during generation,
ranking and admission; record generated/check/rejected/pending counts by region.
Only claim exhaustion when that cursor and the retained finite pool are exhausted.

For a first performance change, consume pending proposals when requested instead
of eagerly checking128 before offering any native opportunity; reuse immutable
map row/column edge coordinates per support slice. Preserve candidate sets exactly
before considering more aggressive neighbor-pair sparsification. A lazy Cartesian
merge can preserve the current raw order without constructing every Transform;
changing compactness priority needs a separately checked ordering contract. Avoid
ranking only a convenient partial chunk and claiming global compactness order.

Separately, interleave bounded frontier work across measured-contact/heading
streams while retaining each cursor. Keep each boundary and its nearest admitted
old interior consecutive; then yield the stream so one geometry does not spend
all8 placement opportunities before another is offered. This affects scheduling
and belongs with root, not an unannounced tie-break change in compactness ranking.
Region fairness under a finite native cap must be explicitly agreed: strict deep
lexicographic order cannot also guarantee next-region attempts before thousands
of unresolved deeper poses without a scheduling budget policy. Untried deeper
work must remain incomplete, never be called physically unreachable.

## Follow-up comparison: preserve ranking while exposing alternate contacts

Root confirms actual seed1 terminal trace is global branch cap. The additional
source mechanism is `for contact in evidence.contacts: yield from
admitted_candidates(contact,...)`: the first contact drains its frontier before
its peer is visited. A naive local two-contact interleave with quantum2 is still
insufficient. The outer schedule also takes2 yields per placement. With four
placements P0..P3, each first yields A(boundary,interior); eight candidates may
still all be A before any placement resumes B. Test this nested consumer shape.

Strict target-centric order A(boundary),B(boundary),A(interior),B(interior)
respects target rank but loses the established cap-two boundary/interior safety
opportunity when both boundary checks fail. Global geometry-centric pair
round-robin instead can promote B's lower-ranked pair above A's higher-ranked
pair, changing approved compactness precedence. Neither is a silent equivalent.

Preferred bounded recommendation for review is target-pair-centric: retain the
existing pair ordering by floor/region/compactness, and for the CURRENT pair
process A(boundary,interior),B(boundary,interior) before the next pair/Y. It spends
some finite branch opportunities on alternate measured contact at the current
high-ranked target pair, rather than moving an unrelated lower-ranked pair ahead.
Both actual poses must be independently admitted for B's exact geometry; do not
reuse A's verdict, invent a substitute pose, or discard B's own later proposals
because this pair fails B. A changed grasp can legitimately reject both current
poses. Native success for B here remains not_evaluated.

The scheduling work unit must explicitly retain this current pair and its
validated contact cursor across outer handoffs; merely nesting another
interleave generator under each old placement reproduces starvation. No extra
native cap or physical margin is proposed. Tradeoff: at fixed branch cap, fewer
Y pairs receive attempts while more actual contacts receive attempts per pair.
The approved rank remains the order of pairs, not a fabricated claim of full
pose-by-pose compactness order (boundary/interior pairing already groups poses).

## Required behavioral controls

- >128 rejected deepest proposals plus a feasible nonlattice next-deep proposal:
  resume to that exact pose before nominal centre; no admission bypass; old
  identities preserved. Assert which counters bound work versus accepted results.
- Interrupt mid-generation and after admission at a floor/upper handoff; resume
  each exact untried pose once, including the second chunk and final remainder.
- At least four outer placement streams, each exposing two already-certified
  contact geometries/headings with a native cap8: first geometry offers more
  than8 colliding boundary pairs, alternate offers a certified candidate. Verify
  actual consumer scheduling offers alternate within its declared quantum while
  each boundary/interior pair stays adjacent; add all-fail finite-cap control.
  Count native branch attempts, not just candidate yields; boundary local refusal
  may consume zero branch attempts while its interior consumes two.
- Controlled clock distinguishes time-slice end, global deadline, native branch
  cap and placement cap; ample-walltime cap termination remains SEARCH_INCOMPLETE.
- Map/support/origin/heading/geometry change invalidates cursor; alternate grasps
  remain independent; unknown/support/release gates are unchanged.
- Before timing claims, compare complete proposal set/order and admission decisions
  against reference on the same archived map and fixed workload; separately measure
  raw axes/cartesian cardinality,generation/sort/rank/check/capture times. Report
  repetitions and equal completed work, not merely an earlier truncated return.

## Exact source references

- `src/luggage_planning/luggage_planning/joint_operation/placement_frontier.py:197`: frontier contract and128 bound; `:239` imports all old y coordinates; `:251` Cartesian construction; `:263` pre-admission priority; `:268` permanent prefix admission; `:283` interior pairing.
- `src/luggage_planning/luggage_planning/joint_operation/preparation.py:164`: pergeometry/floor partial-result cache; `:182` whole cached frontier prepended; `:286` contact-by-contact drain through yield-from.
- `src/luggage_planning/luggage_planning/joint_operation/search_schedule.py:9`: outer placement interleave default quantum2.
- `src/luggage_planning/luggage_planning/joint_operation/planner.py:294`: global branch cap or deadline termination.

## Pointers

- `docs/agents/discuss/2026-11-19_1203_packing-search-frontier.md`
- `docs/agents/discuss/2026-11-19_1222_packing-search-frontier-g2.md`
- `docs/agents/eng/2026-11-19_1216_packing-search-frontier.md`
- `docs/agents/eng/2026-11-19_1226_packing-search-frontier-g2.md`

- `.agents/skills/elfin-regression-closure/SKILL.md`
- `docs/plans/PACKING_SEARCH_OPTIMIZATION_20261119.md`
- `src/luggage_planning/luggage_planning/joint_operation/placement_frontier.py`
- `src/luggage_planning/luggage_planning/joint_operation/preparation.py`
- `src/luggage_planning/luggage_planning/joint_operation/planner.py`
- `docs/status/evidence/packing_search_optimization/20261119/analysis/original3_third_prepare_failure.json`
- `docs/status/evidence/packing_search_optimization/20261119/analysis/seed0/case_summary.json`
- `docs/status/evidence/packing_search_optimization/20261119/analysis/seed1/case_summary.json`
