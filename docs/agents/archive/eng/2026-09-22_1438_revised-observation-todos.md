# 2026-09-22 -- Revised todos under the shared observation contract

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Event pick stays the production cycle. Todos now treat per-stream host-time
rings as the only observation source. DetectLuggage reads one stamp. Action
timestamps are specified but not added to PlanMotion until both machines
rebuild together.

## Pointers

- `docs/agents/eng/2026-09-22_1058_orin-perception-execution-plan.md`
- `docs/agents/eng/2026-09-22_1434_closed-loop-foundation.md`
- `docs/architecture/sensor_data_pipeline.md`
