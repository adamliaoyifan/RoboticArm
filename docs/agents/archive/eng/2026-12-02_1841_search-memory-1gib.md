# One GiB request memory exploration

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: CANONICAL-GEOMETRY-20261202
- subtask: MEMORY-1GIB
- base_revision: 1d55eabf
- started_at: 2026-12-02T18:29:19+08:00
- completed_at: 2026-12-02T18:41:03+08:00

## Summary

Raised request-search default to1GiB as authorized, deferred engineering optimization. Original3 fixtures each once, all native-certified. No production search-mode switch or live simulation.

## Requirement

Freeze one-GiB exploration while preserving original1200s/32/64/32 and geometry/solver semantics; report all outcomes and memory separately from RSS. Plan b24e452f.

## Changed

- Search defaults and launch default1GiB, replay explicit session limit, retain payload/index metrics.
- Product883e3b38; report9fe2faf8; clean installed artifactb24e452f.

## Verification

-674 installed behaviors;367 install checks;256 installed module imports, zero source.
-Three cases certified:24.550,34.570,527.212s. Raw response certificates/digests/six legs and1GiB allowance independently verified.
-Case2 peak217.514MiB, below old256MiB. No causal benefit of increased memory established. Prior failure retained; no repeats.
-All owned solver processes exited; no sim launched.

## Result

- pass: requested budget implementation and finite exploration complete; not global performance ceiling or unified-geometry live acceptance.

## Pointers

- `build/agent-worktrees/canonical-phase-geometry-20261202/docs/status/SEARCH_MEMORY_1GIB_20261202.md`
- `docs/status/evidence/search_memory_1gib/20261202/summary.json`
- `docs/status/evidence/search_memory_1gib/20261202/raw_response_verification.json`
