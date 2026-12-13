# 2026-12-09 -- P2 native validator isolation and controls

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Under the root generation 3 claim, isolated branch `perf/p2-validator-20261209`
implements request-private RobotState reuse, bounds/constraints before collision
transforms, and synchronous six-value scratch reuse. Product commit `c2d5573c`
is not promoted because the completed G2 matrix failed the memory nonincrease gate. No primary install was changed.
Baseline and candidate each pass 15 corrected native controls. The original
baseline failed one stale zero-penetration assertion; its raw evidence remains.
The test now follows the existing 1 mm policy and includes fixed 0.5 mm acceptance
and 2 mm rejection. Exporter 8 tests pass. All 529 original calls match ordered request
hashes in the prior audit, including 126 cap and 8 deadline failures. Rehearsal 1 call
passed with native output verification; it overlapped P3 and is not timing evidence.
Additional native differential control (`4137a7f0`) passes 900 samples alternating all 4 verdicts on the same reused state against fresh copy/full update reference.
Timed ABBA matrix completed all 2116 calls. Individual optimization cost
attribution and segmented check costs are not evaluated.

## Pointers

- `docs/agents/discuss/2026-12-09_1537_planning-closure-g3.md`
- `docs/plans/PLANNING_P0_P3_CLOSURE_20261209.md`
- `docs/status/evidence/planning_optimization_closure/20261209/p2/manifest.json`
- `docs/status/evidence/planning_optimization_closure/20261209/p2/mapping.json`
- Isolated source/tool commits: `c2d5573c`, `941712c0`, `a58022d7`, `4a366d7c`.

## Result

All 2116 G2 calls completed with zero A→B success regressions and zero invalid
successful outputs. Wall/CPU ratios A/B were 1.010849/1.010989. Sampled group peak
RSS increased from 502038528 to 503775232 bytes, failing nonincrease; product
`c2d5573c` remains isolated and must not be promoted. Both configurations also lose
some historical original successes; complete lists remain in the evidence.
All native processes exited 0 and teardown is recorded. No whole-preparation or
per-check attribution claim. Final details: `docs/status/evidence/planning_optimization_closure/20261209/p2/RESULT.md`.
