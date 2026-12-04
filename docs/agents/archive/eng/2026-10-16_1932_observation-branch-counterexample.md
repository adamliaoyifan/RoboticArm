# 2026-10-16 -- Observation branch hypothesis tested and reverted

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn made evidence progress; this continuation reproduced the exact saved target/start. Current-start Newton IK fails with59.6mm positional residual; tool-down fallback succeeds on a distant elbow/wrist branch. Limit-valid full-turn equivalents preserve FK to5e-16 and endpoints pass native whole-arm collision checks.

fc344c13 tested nearest full-turn representation for observation goals only (8 tests, build pass). coverage_floor02 launch correctly refused completed obs_rel_07 residual processes; lifecycle rc0 at19:25:37 verified before targeted cleanup. coverage_floor03 atfc344c13 certified a157.953105507s lower observation leg, worse than94.103588041s historical case. This counterexample disproves using endpoint angular distance as sufficient route-performance evidence. No low-view measurement or full placement accepted. Experiment aborted/bounded and saved; owned-group teardown complete/domain empty. Revertedfc344c13 in247df585 and rebuilt planning package. No proposed speedup remains enabled.

Four bounded offline wrist seed probes then found two exact same-target alternate IK branches. Both pass native endpoint bounds/collision in the original frozen scene. J6 seed minuspi yields goal[3.1840874321,-2.6606858603,-2.0263147185,3.2676686593,3.4359162314,1.7424445741], all displacements from saved actual start less than1.7rad. This is a candidate for complete route comparison, not a certified path or measured speed improvement. Next implement bounded observation branch alternatives with normal full-edge certification, retaining existing budgets and refusal semantics; do not blindly reinstate nearest-angle wrapping. F1-F3 and paired performance remain incomplete; goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/coverage_floor01/ik_branch_audit.json`
- `docs/status/evidence/placement_prior/g1/coverage_floor01/ik_seed_probe.json`
- `docs/status/evidence/placement_prior/g1/observation_equivalent01/native.log`
- `docs/status/evidence/placement_prior/g1/observation_equivalent01/alternative_seeds.log`
- `docs/status/evidence/placement_prior/g1/coverage_floor03/cert_boundaries/cert_request_3.json`
- `docs/status/evidence/placement_prior/g1/coverage_floor03/bounded_abort.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `247df585`
