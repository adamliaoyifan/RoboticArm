# 2026-09-22 -- This cell is look-then-move, not AD-style visuo-motor

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

The product is detect-at-settle then plan/execute, not a 10-30 Hz
perception-to-actuator loop. That is eye-in-hand plus a static-box contract,
not the missing CPS encoder stamp.

## Pointers

- `docs/architecture/production_orchestration.md`
- `docs/architecture/motion_compensation.md`
- `docs/hardware/real_deployment_pickup_control.md`
