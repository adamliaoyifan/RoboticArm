# Packing search measured repair after G1

Continuation of PACKING-SEARCH-20261119, original plan
`docs/plans/PACKING_SEARCH_OPTIMIZATION_20261119.md`. G1 product gates fail:
original3=2/3; mixed0/1/2=2/0/1. G1 records/verdicts remain immutable. No repair
starts in the protected tree until the independent evaluator StopAck and final
identity audit. This plan repairs demonstrated implementation gaps in the existing
objectives; safety geometry, global budgets, branch caps and motion behavior stay
fixed. New evaluation requires its own frozen artifact and explicit generation;
this document does not permit a retry or rescore of G1.

## Evidence and causal scope

Evidence root: `docs/status/evidence/packing_search_optimization/20261119/`.
`analysis/original3/case_summary_v2.json`, `analysis/seed0/case_summary.json`,
`analysis/seed1/case_summary.json`, `analysis/seed2/case_summary_final.json` bind
actual requests, adopted plans, stage timers and candidate/branch accounting.

1. Original3 third geometry134.775s/frontier103.904s; seed0 third
   geometry147.317s/frontier93.003s. profile03 reproduces first128 frontier IDs,
   reasons and decisions exactly. Association call .334/.335s is scene decode;
   frontier constructs51,238 candidate/transform pairs before128 checks.
2. Bound frontier permanently caches the incomplete prefix without a continuation.
   Old lattice candidates remain, but the omitted continuous next-deep suffix is
   never resumed for that geometry. Rejected proposals consume the128 limit.
3. Seed1 contact proposal .685s; branch cap stops at75.662s before floor deadline.
   Eight native candidates (four boundary/interior pairs) share one exact geometry
   and heading. Sequential draining of each contact inside placement interleaving
   starves the other already verified contact. No claim that it would be reachable.

## R1 request-owned association validation (root)

Move immutable snapshot/domain/pickup association validation to construction of a
request-owned binding context. Standalone binding still validates. Do not expose
an unchecked boolean/token or reuse across requests/maps. Pure target/grasp binds
then consume the owned context. Existing candidate IDs, waypoints and scene/ACM
ownership semantics stay identical for equal inputs. Record association time once.

KR: actual deserialize call count1 for N binds in one request; fresh context
revalidates; matching/absent/foreign/duplicate pickup controls; same bound outputs
and source immutability. Actual captured large-scene fixed-work benchmark with
three alternating pairs: identical outcomes and median ratio<1; no claim of whole
pipeline speedup from that component. Test context ownership, cancellation and
standalone compatibility through supported boundaries.

## R2 bounded, resumable frontier (codex-frontier; root integrates)

Generate the same initial ordered proposals lazily. A batch limit bounds the
producer work as well as admission, without building the full XY product. Keep
an exact per-request/per-geometry/per-layer cursor; resume its unchecked suffix
under the existing deadline. Yield on refusal/interrupt and retain old lattice
continuations. No candidate is removed because another grasp failed.

KR: old/new first128 IDs and decisions equal for the captured profile03 case;
full finite-domain enumeration equal in order and identity on bounded controls;
>128 rejected deep proposals followed by an admitted next-deep proposal eventually
reach that proposal; pause/resume does not restart or drop it; snapshot change
cannot reuse old cursor. Counts distinguish raw generation, admission, pending and
exhausted. Test large-coordinate cardinality structurally: prefix consumption must
not construct the full Cartesian product. Preserve boundary/interior pairing and
actual 3D hull/admission semantics. No invented tolerance values.

## R3 contact search opportunities (root; reviewed with frontier owner)

Preserve floor/depth/compactness target-pair order. At the current high-ranked
boundary/interior pair, offer the already verified contact alternatives before
advancing to another pair with the first contact. Each contact independently
passes its exact bound admission; no copied receipt, inferred contact, grasp
pruning or branch-cap increase. Retain each contact's own frontier continuation.
Nested placement/contact streams must not defeat the intended opportunity order.

KR: production-level fake native ports with >=4 placement streams, >=2 verified
contacts each, >8 potential targets per contact, boundary local rejection and
interior consuming2 failing branches. Another verified contact must reach native
work before the unchanged global branch cap8. Keep the existing boundary/interior
cap2 continuation control; compare floor/region/pair order and all pending work
identities. Counterexample must fail on G1. This guarantees opportunity, not success.
If preserving these ordering contracts proves incompatible, record the precise
counterexample and bring that policy choice back to the user before changing it.

## Integration and evaluation boundaries

Owners perform focused behavioral controls and scoped commits; root integrates
and runs the affected offline suite with exact collection/execution identities,
production build/install parity and native validation on preserved current inputs.
No source-text spelling assertions or arbitrary numerical latency bar. Fixed-work
benchmarks use3 paired alternations; finite semantic controls run once.

All diagnostic attempts use fresh evidence directories under `repair_g2/` and
retain inputs, errors and exact code/config identity. Role/discuss notes remain
in the primary mailbox. Final integration updates the nearest documentation and
existing regression-closure skill with the actual demonstrated prevention.

Original G1 formal budget is consumed. A further scored campaign is not implied
by this repair: after repair results are concrete, publish the exact new artifact,
rehearsal, workload/case count and read-only evaluator contract for a new-generation
budget decision. Do not reset cursors, reuse G1 verdicts or silently rerun failures.
