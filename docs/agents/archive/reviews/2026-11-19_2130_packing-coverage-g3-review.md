# 2026-11-19 -- g3 coverage stage-accounting correction

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only source/trace review confirms original3 FAIL1/3 and mixed cases not
evaluated. It corrects the interpretation of coverage, without changing the
frozen product, evaluator artifacts, previous verdicts or budgets.

Box1 has six nominal proposal attempts but only three native candidates, all
floor region0. Its certified target is approximately (0.501,-0.375), not a
center/shallow fallback. Box2 has eight nominal proposal attempts, ten native
bindings over eight exact poses: eight bindings in floor region0 and two in
upper region0. Nine native bindings return NO_PLACE_LOCAL_BRANCH; one reaches
two CARRY_CONNECTION_MISS branches. Slots/native/branches consumption is
8/10/2, not eight native representative points distributed across regions.
Both traces explicitly report floor regions1/2 without native attempts.

Box2 nominal middle-region bindings fail release_envelope_volume_occupied;
shallow-region bindings fail release_envelope_outside_hull. Deep-region frontier
bindings consume the shared slot allowance before middle/shallow native work.
SLOTS_CAP is directly recorded, but increasing the cap alone is not a proven
repair. Exact pose keys also distinguish approximately 1e-16 differences in
one pair of bound poses; this is quota fragmentation, not evidence that arbitrary
rounding is safe for collision certification.

## Mechanism and next engineering scope

Source establishes producer round-robin with None yields and a global cumulative
slot cap. This does not guarantee native opportunities when regions produce
admissible candidates at different rates. Each region has two active long-lived
placement producers, and frontier output is buffered until a 128-check window
or exhaustion. The existing test_search_coverage fixture starts with interior
nominal targets and does not establish fairness after region-dependent nominal
rejections or delayed frontier production. The live failure exposes that gap.

Before another scored generation:

1. Replay current measured box2 inputs through admission/production boundaries;
   associate region, cursor progress, accepted pending work and native dispatch.
   Distinguish no legal candidate found yet from exhausted region. A current-map
   native counterfactual is still needed before claiming GEN6's old target wins.
2. Make search opportunity distribution explicit at the admitted/native boundary,
   with bounded lightweight queues and resumable cursors. Prevent a fast region
   from consuming all shared slots while other regions remain unresolved; reclaim
   reservations after exhaustion or bounded time, not after a single rejection.
   Preserve floor/upper semantics and total native/branch/time bounds.
3. Add within-region progressive spatial coverage after rejected representatives;
   do not drain a long frontier from one nominal seed before advancing all other
   members. Avoid hardcoded GEN6 coordinates, future-box data or Atlas seed-count
   hard gates. Deduplicate scheduling identities independently of exact geometry
   and certificate identities; assess this separately rather than round poses.
4. Add behavioral controls with occupied/outside first choices, uneven producer
   delays, a viable later middle/shallow choice, exhausted/unknown regions and
   cancellation. Assert actual native dispatch coverage and finite work, not just
   nominal attempts. Preserve the existing incumbent/latest-map checks.
5. Only after engineering verification/build/freeze, issue a new read-only
   original3 gate and then mixed cases. Retain g3 FAIL; no live retries here.

These are next-scope recommendations, not implemented behavior or a claim that
all regions contain reachable placements. Producer fairness is established as
insufficient; precise feasibility and the best budget allocation remain to test.

## Verification

Ran g3_review/extract.py against both original traces. Assertions reconcile
native counts, exact distinct poses and region membership with search_completion.
No source/tests/config/install edits or simulation. Historical reports unchanged.

## Pointers

- `docs/status/evidence/packing_search_coverage/20261119/g3_review/extract.py`
- `docs/status/evidence/packing_search_coverage/20261119/g3_review/summary.json`
- `docs/status/evidence/packing_search_coverage/20261119/evaluation/claude_eval/REPORT.md`
- `docs/agents/discuss/2026-11-19_2006_packing-search-claude-g3.md`
- `src/luggage_planning/luggage_planning/joint_operation/preparation.py`
- `src/luggage_planning/luggage_planning/joint_operation/search_schedule.py`
- `src/luggage_planning/test/test_search_coverage.py`
