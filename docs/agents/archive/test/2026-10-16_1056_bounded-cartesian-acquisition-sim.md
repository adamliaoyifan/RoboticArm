# 2026-10-16 -- Bounded Cartesian acquisition and simulation diagnostic

- role: test
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User authorized four complete captured Select replays, at most 60 seconds each,
then simulation verification. Used the clean independent runtime at `223d3a7a`;
all 13 checked source/install module hashes match. No product source, safety
threshold, other agent's worktree, or runtime configuration file was changed.
Diagnostic harnesses and new evidence reside only under the evidence directory.

All four acquisition attempts are consumed: two successful empty-world Select
calls yielded 24 exact Cartesian request/scene/response boundaries; two occupied
requests exhausted their budgets before Cartesian. Twelve TRAVERSE responses
have fraction 0.983333 but miss their requested endpoint by about 18.75 mm.
These are newly measured endpoint failures, not historical fraction-below-0.95
captures. Formal six-fixture freeze remains incomplete for the occupied stratum;
the 36 paired trials and conditional complete-route campaign were not run.

Four non-scored startup attempts preserved logs; the fourth completed native
simulation diagnostics on two inputs, once per strategy. The positive INSERT
passed in both strategies with one Cartesian call. The negative TRAVERSE failed
in both: straight one call/0.974 s; bounded 13 calls/6.570 s, every attempt
refused by the spline acceleration check. No recovery benefit was demonstrated.
No diagnostic Cartesian execution goal was sent; standard startup held the
observation pose. All stacks stopped; final residual list is empty.

Request audit also found the current runner prepends a source waypoint to the
original 12-waypoint request. Its straight request is therefore not byte
identical; this diagnostic must not be promoted to the formal unchanged-straight
baseline. Product repair remains outside this no-code-change run. The owning
thread remains open; this note completes only the bounded diagnostic work.

## Pointers

- `docs/agents/discuss/2026-10-16_0010_bounded-cartesian-g1.md`
- `docs/status/evidence/bounded_cartesian/g1/acquisition_20261016_1025/README.md`
- `docs/status/evidence/bounded_cartesian/g1/acquisition_20261016_1025/manifest.json`
- `docs/status/evidence/bounded_cartesian/g1/acquisition_20261016_1025/capture_analysis.json`
- `docs/status/evidence/bounded_cartesian/g1/acquisition_20261016_1025/runtime_manifest.json`
- `docs/status/evidence/bounded_cartesian/g1/acquisition_20261016_1025/sim_diagnostic04/summary.json`
