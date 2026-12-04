# 2026-10-02 -- ST09 C and E delivery review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Accepted `f3033e55c7b80c802fab04e385a5244dfa1eedcf` and `a1ec287e78d669b55dbf5ceb9d95f0b79737caa6` as implementation increments, but rejected their task-level Result/pass claims because the frozen C/E acceptance matrices and durable evidence were not completed. Dispatched ST09-C generation 2 from the combined head; ST09-E generation 2 will be bound to the accepted C2 head.

## Acceptance

- C2 must record all six map conditions in both sim and deploy profiles, the complete trajectory mutation matrix, nine named attachment negatives with effect deltas, and measured mock-controller stop latency/envelope.
- C2 evidence must include `certification_results.json`, mock traces, stop measurements, exact test node IDs, and a summary under `docs/status/evidence/frame_migration/ST09-parallel-C-<rev>/`.
- E2 must later prove unknown schema, datum, identity and overlay conflict rejection; removal sensitivity for every required sample; truncated trajectory rejection; fault replay reason/effect reproduction; and complete three-box/two-handoff joins.
- Smoke outcomes `not_evaluated` and existing pending frame-contract failures remain visible and cannot count as pass.

## Risks

- The current ST09-E sample manifest checks file presence. Empty or malformed named sample files could satisfy presence without proving the underlying observation unless E2 validates content and joins.
- Current C stop testing uses constructed timestamps and counters. It does not yet constitute a measured stop-latency artifact.

## Pointers

- `docs/agents/discuss/2026-10-02_1449_st09-c-certifier.md`
- `docs/agents/discuss/2026-10-02_1449_st09-e-evidence.md`
- `docs/agents/discuss/2026-10-02_1531_st09-c-certifier-g2.md`
- `docs/plans/frame_migration_st09_parallel_execution.md`
