# 2026-09-22 -- Time-indexed observation under event pick and later closed loop

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Keep detect-plan-execute as the production cycle. The foundation to build now
is one host clock and per-stream time rings, so a later VLA or RL policy can
query the same history. Do not switch the cell to a visuomotor loop yet.

## Pointers

- `docs/architecture/sensor_data_pipeline.md`
- `docs/architecture/production_orchestration.md`
- `docs/agents/eng/2026-09-22_1058_orin-perception-execution-plan.md`
