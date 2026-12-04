# 2026-10-17 -- Explicit prior functional rehearsal

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Committed cd7f93db: explicit non-scored typed prior rehearsal gate requires all requested cycles, preserves legacy evidence, rejects missing/failed units and disabled certification. 38 tests/6 subtests and build pass. One fresh clean serial sim completes offset pick/place (actual xy +67.957/-9.866mm),8/8legs, release/HOME/confirmed OCC, XY error0.956mm, driverexit0. Exact CDR audit preserves target and attachment. Runtime off. Original F1, actual deployment F2, frozen F3 and performance remain incomplete; goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/prior_rehearsal_gate01/summary.md`
- `docs/status/evidence/placement_prior/g1/prior_rehearsal_gate01/manifest.json`
- `docs/status/evidence/placement_prior/g1/prior_rehearsal_cycle01/functional_audit.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
