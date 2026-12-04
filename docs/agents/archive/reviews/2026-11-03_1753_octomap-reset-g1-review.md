# 2026-11-03 -- Reset gen1 review: bounded corrections before integration

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Owner records gen1 done/pass at a2f4337fc32860816ad20f7f6f82839804bc3b0e; its worktree is clean and score_g1 contains 210 V1, 30 V2, 240 V3 and 60 ownership records. These observations are retained. Integration qualification is not accepted: two existing-contract defects are established below. No live run or product timing was repeated. No new threshold is introduced.

## Findings

1. Contract §§2–3 requires the candidate generation from planning admission to survive through commit. Both actual planner callbacks call `_validity_commit(self._admission.validity.generation)` (placement_planner_node.py:979,1370). This reads the current generation at commit rather than the generation used to compute the candidate. A bounded gate reproduction admits generation 2, resets and recovers generation 4 with fresh map/robot state, then proves the node argument admits the old computation whereas the captured generation rejects it. This establishes a call-site defect, not a claim that a live robot executed an old plan. Preserve an immutable admission token per request and check that token at commit; exercise the real callback boundary with reset AND recovery occurring during computation. V1/V2 must verify actual caller wiring, not only the shared gate class.

2. Contract §§5–7 requires disk recomputation and rejection of missing evidence. reset_judge.py trusts each record's problems/status for much of V2/V3 and does not derive timing bounds from events. On copies of the actual healthy score: (a) V3 pairing/reset/visibility all set to 9999 ms, (b) removal of robot_refresh, (c) ownership settle_ms=9999 with empty residual all still return pass/problems=[]. The copied test directory also has no cases/ or observer.log. These are injected judge counterexamples, not measured product timing failures. V2 currently records only variant/robot_refresh/problems/status and ownership lacks the final-owner event needed to independently validate release. Correct collection and judge together: raw input/event identities, transition and robot acquisition stamps, per-case stage coverage, exact formal repeats=30, final-owner release and subsequent byte samples; absent/nonfinite/wrong-type evidence must fail or be explicitly incomplete, never pass. Derive V3 request/visibility latency from the proper start/linearization events and enforce 500/200 ms. The runner currently uses pairing_ms > 4*REQUEST_DEADLINE_MS as a separate cutoff, which cannot implement the 500 ms pairing gate.

## Verification

- `python3 docs/status/evidence/occ_reset_validity_20261103/review_g1/audit.py`: original judge pass; three corrupted evidence copies incorrectly pass; current-generation commit true, captured-generation commit false.
- Source inspection bound to clean worktree `/tmp/elfin-occ-reset-g1` at a2f4337f. Source/call-site evidence and offline injected cases are distinguished from the owner's live observations.

## Acceptance

Gen2 retains c95068934bdcaafbc2b80db7e717c4dfe1c8e013 and fixes only the existing contract issues above. Add healthy/invalid/reset-and-recovered callback cases for both planner callbacks, then the three judge counterexamples and missing artifact evidence through the real collection→disk judge chain. Existing negative fixtures remain required. Collect fresh V1 210/V2 30/V3 240/ownership 60 records on the frozen corrected candidate with per-case evidence; record timing/capture and original failures. Scope and original metrics remain fixed. No P/H/L/R long scoring until qualification is accepted; no rewrite of historical gen1 evidence or Result.

## Pointers

- docs/plans/OCTOMAP_RESET_VALIDITY_NEXT_20261103.md
- docs/agents/discuss/2026-11-03_1555_octomap-reset-validity-impl.md
- docs/status/evidence/occ_reset_validity_20261103/review_g1/audit.py
- docs/status/evidence/occ_reset_validity_20261103/review_g1/RESULTS.json
