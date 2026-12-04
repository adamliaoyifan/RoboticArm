# 2026-11-13 -- Archived stack support and reach evidence

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User asked whether stack failure was size/support/reach or planning time. Replayed only regression06 archived identity-admitted O surface and volume pages, checked input hashes and exact admission-source parity to the run revision. Reproduced 6020 total feasible and 326 feasible stacking proposals, matching the original receipt. No new simulation, planner request, product edit or parameter change.

Third-box measured W/D/H is 0.4955154027/0.3685490385/0.2471333877 m; the first two boxes are approximately the same dimensions. First attempted center at container [0.485,-0.675,0.9135666939] has 92.4978% surface-policy support for 90/270-degree headings. The later attempted center has 78.9398% for 90/270-degree and 73.0738% for 0/180-degree proposals; a row at an attempted center does not prove its heading was actually searched. Current policy requires 60% and counts heights in a 5 cm band below the bottom. That band is a support-height predicate, not obstacle inflation or box spacing. These ratios do not prove full physical contact, stability or hardware accuracy. The policy deserves later review; do not change it to salvage the frozen run.

Preparation wall elapsed297.475s, internal292.426s, carry connections265.856s, local paths6.379s, candidate generation1.144s. First eight local replies had no place branch, ninth had two; no third-box execution. Recorded alternate-branch diagnostic additionally gives one independently checked inside-opening to place-entry connection in three shifted trials, versus three raw timeouts. This establishes a feasible recorded edge, not a robust planner or full six-leg execution. Do not label the region unreachable or call this a proven physical collision.

Initial review-helper attempt failed because the mandatory volume_verifier keyword was omitted; preserved the error, supplied the existing archived verifier, reran successfully. All five reviewed admission modules match the original run revision. The foreign Gazebo launch2180468/ign2180626 remained live during this turn; loading's frozen G3 stays queued.

## Pointers

- `docs/status/evidence/loading_tolerance_go/20261113/o_three_box_06/stack_support_review.json`
- `docs/status/evidence/loading_tolerance_go/20261113/o_three_box_06/stack_support_review_manifest.json`
- `docs/status/evidence/loading_tolerance_go/20261113/o_three_box_06/stack_support_review_attempt01.json`
- `docs/status/evidence/loading_tolerance_go/20261113/review_stack_support_06.py`
- `docs/status/evidence/loading_tolerance_go/20261113/O_PROFILE_REGRESSION_06_REPORT.md`
- `docs/status/evidence/loading_tolerance_go/20261113/ROUTE_BRANCH_DIAGNOSTIC_REPORT.md`
