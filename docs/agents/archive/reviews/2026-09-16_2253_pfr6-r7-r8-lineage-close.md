# 2026-09-16 -- PF-R6 PF-R7 PF-R8 lineage retirement

- role: reviews
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

User-directed close of the PF-R6, PF-R7, and PF-R8 work-item lineages. Mailbox rows were already absent. PF-R6 G3 and PF-R8 G1 remain `done` / `pass` on their recorded scopes. PF-R7 G10 remains `cancelled` / non-certified. No further generations. The DSIM wait for a passing PF-R7 audit is waived; DSIM-1 generation 1 is still not claimable.

## Acceptance

- Do not claim or dispatch PF-R6, PF-R7, or PF-R8 again unless the user reopens a higher generation.
- Do not rewrite the R6 or R8 passing Results, and do not treat R7 as `outcome: pass`.
- Do not set DSIM `dispatch_ready: yes` on generation 1.

## Pointers

- `docs/agents/discuss/2026-09-08_1047_pf-r6-generation3-claude-user-directed.md`
- `docs/agents/discuss/2026-09-16_0930_pf-r7-generation10-acceptance-redefinition.md`
- `docs/agents/discuss/2026-09-07_2039_pf-r8-cargo-detection-availability.md`
- `docs/agents/discuss/2026-09-09_1522_d555-sim-dsim1-backend-profile.md`
- `docs/agents/discuss/2026-09-09_1522_d555-sim-integration.md`
- `docs/agents/reviews/2026-09-16_2252_pfr7-pfr8-contract-status.md`
