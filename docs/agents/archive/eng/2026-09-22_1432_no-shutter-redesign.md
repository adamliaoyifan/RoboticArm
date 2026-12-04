# 2026-09-22 -- Shutter talk does not add a design change

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Global shutter and the absence of a hardware trigger do not revise the plan.
Keep software mapping from device clock to host capture time. Do not add
rolling-shutter deskew or a trigger timestamp.

## Pointers

- `docs/agents/eng/2026-09-22_1058_orin-perception-execution-plan.md`
- `docs/architecture/motion_compensation.md`
