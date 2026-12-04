# 2026-10-14 -- BASELINE G2 incomplete-work review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

G2 not passed; 3263f8e is not approved for integration. Current evidence does not
establish an external blocker requiring a new clearance or IK policy. Continue
within the existing claimed G2 requirements, rather than declare the remaining
unimplemented tests/capture repairs outside scope or create G3 prematurely.
No implementation, merge, service launch or simulation was performed by reviews.

## Findings

### P1: Scene identity and checker lifetime can disagree

`route_producer.py:938-951` reuses a checker by state_key, while checking the current
live digest separately. `lattice_route.py:108-110` keeps the first prepared scene
forever within that checker. A new live scene digest can be paired with validation
against an old world/ACM. This violates the G2-2 different-scene contract and can
incorrectly prune feasible anchors or keep newly invalid ones. Final certification
remains a separate defense; this finding does not establish an executed collision.

`anchor_payload_gate.py:40-82` additionally hashes mesh counts rather than vertex
geometry and omits ACM default entries. Offline counterexamples change a vertex
by 0.1 m or an ACM default and retain the same digest. Digest, checker and verdict
must refer to one immutable, semantically complete scene. Test the production
composition/caching path, not only fake string keys.

### P2: Retreat twins are not constrained to the claimed same pose/scope

`reachable_graph.py:716-737` scans all region nodes and checks position only.
It does not require membership in the current candidate scope, equivalent TCP
orientation, or membership in the actual entry chain. An offline counterexample
registers an out-of-scope node rotated 180 degrees. Downstream edge certification
still applies, but cannot substitute for the promised target semantics; unrelated
nodes can also consume the two-target quota. The existing test checks a constant,
not this behavior. Repair inside the existing no-new-corridor G2 boundary.

### P2: Slot 794 certification failure is not replay-complete

The row preserves contacts, but not the full ValidateRouteV2 input, frozen load
scenes, failed leg/sample and full precision trajectory needed to compare edge
construction with certification. The final failed Select response returns no
segments; portal captures are not this certification boundary. Capture that
boundary before any next attempt intended to diagnose this failure. Do not label
0.18-0.8 mm penetration harmless, compensate it, or change thresholds without
establishing the source.

### P2: Acceptance status and stopping rationale need correction

The frozen plan calls two complete cold-reset Select runs G2-3, not G2-4. G2-2
still lacks the original missing-limit fix, capture identity repair and ten-row
matrix. G2-4 includes regression and final revision/install identity, and is not
fully satisfied by a failure-count comparison. G2-5 has the certification capture
gap. Baseline replay used the wrong Atlas/model identity and has not been redone;
it cannot support an improvement claim versus the corrected replay. Input byte
audit alone does not prove complete harness fidelity.

The goal is one valid route within 60 s, not traversal of all 828 slots. A mean
of about 2 s per tried slot is not an impossibility proof or justification for an
unbudgeted sweep. Roughly 10/60 minutes consumed and unfinished in-scope repairs
do not yet demonstrate a resource or external-decision blocker.

## Existing-Scope Continuation

1. Correct checker/scene identity and retreat target semantics; complete the
   original classifier/capture fixes and behavioral matrix with focused tests.
2. Before further MoveIt use, make slot-794 certification failure capture complete.
   Reuse the saved request and unchanged graph/budgets/gates. A focused repeat is
   diagnostic, not a substitute for the two full-request acceptance runs.
3. Use the corrected harness for baseline and fix comparisons, recording actual
   runtime identities and clocks. Classify whether any collision disagreement is
   due to scene, geometry/TF, or interpolated sampling before proposing a policy change.
4. If an evidenced repair fits G2, finish it and run G2-3 after a clean freeze.
   If only prohibited changes can proceed, preserve the specific counterevidence
   and report that external decision. No new policy, threshold, ordering, TF,
   Atlas, box-size change, Gazebo run or SEED-CHAIN is authorized here.

This is review feedback on existing acceptance, not an in-place change to claimed
requirements or an expanded experiment budget. The thread remains open. Do not
call agent_complete with pass; an actual external blocker should be closed out
with the required blocked Result helper and exact missing decision/evidence.

## Verification

Seven existing tests passed in 0.34 s; the three additional offline counterexamples
above expose uncovered behavior. No rerun of full suites or validity services.
The owner's 13-vs-14 regression report is not independently reverified here.

## Pointers

- `docs/plans/master_pack_baseline_g2_portal_payload.md`
- `docs/agents/discuss/2026-10-13_2104_master-pack-baseline-g2-portal-payload.md`
- `docs/status/evidence/master_pack_recovery/2026-10-13_g2/review_20261014.md`
- `docs/status/evidence/master_pack_recovery/2026-10-13_g2/verdict.md`
- `docs/status/evidence/master_pack_recovery/2026-10-13_g2/diagnostic/frozen_fix_try6/`
- `/tmp/elfin-master-pack-baseline-g2/src/luggage_planning/luggage_planning/anchor_payload_gate.py`
- `/tmp/elfin-master-pack-baseline-g2/src/luggage_planning/luggage_planning/route_producer.py`
- `/tmp/elfin-master-pack-baseline-g2/src/luggage_planning/luggage_planning/reachable_graph.py`
