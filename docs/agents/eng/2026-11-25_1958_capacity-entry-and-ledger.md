# 2026-11-25 -- Capacity entry policy and cycle accounting

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open

## Summary

Implementing user-approved capacity O1-O7. V2 permits planning on measured partial maps without changing coverage or motion permission; strict v1 retained. Cycle completion now includes final return, with explicit boundaries and placed/complete distinction. Added per-box timing export. Source-mode focused152 and safety96 pass. Earlier test invocation failures (environment/collection, then one fixture lacking newly required flush) retained, not independent acceptance. Whole-chain engineering and independent evaluation remain outstanding.

## Pointers

- `docs/agents/discuss/2026-11-25_1946_current-policy-capacity-closure.md`
- `docs/status/evidence/capacity_closure/20261125/PLAN.md`
- `docs/status/evidence/capacity_closure/20261125/engineering/checks/focused01.log`
- `docs/status/evidence/capacity_closure/20261125/engineering/checks/safety02.log`
