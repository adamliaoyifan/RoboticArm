# 2026-10-16 -- Bounded interior collision recovery

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Progress, goal incomplete. e361881b adds exact certificate failure edge/sample/knot location, removal of rejected graph edges, and at most two redraws for interior PORTAL_TRANSIT/RETURN collisions within existing candidate and Select budgets. Endpoint/Cartesian/unknown failures are not retried; replacement full routes must certify. Tests cover recovery, exhaustion, budget expiry, and no invalid-edge reuse. Updated attachment expiry test to exceed the actual unchanged policy rather than hard-coded 20 seconds. Native fresh_views_cycle04 triggered recovery but failed rebuilding: launch log reports INSERT Cartesian fraction 0.556; no placement execution. Structured secondary exception had been overwritten, fixed at 015c5db6 and regression added. 110 tests and builds pass. Do not claim live recovery success. Own sim stopped and domain empty. Next inspect preserved secondary exact inputs and stabilize connection repair; F0-F3/performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/fresh_views_cycle04/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/fresh_views_cycle04/launch.log`
- `docs/status/evidence/placement_prior/g1/fresh_views_cycle04/dumps/box_00_paths/candidates.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- Isolated worktree commits `e361881b`, `015c5db6`.
