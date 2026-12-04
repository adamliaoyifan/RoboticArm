# 2026-09-20 -- Gazebo pick-authorization retest at 870c1ff

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Exclusive `pick_retreat` n=3 vacuum at `870c1ff` passed detect/plan/retreat/pick
100 percent with zero unauthorized picks. Trial 1 waited then authorized.
First launch at 15:08 was discarded (dsim1 overlay, no YOLO). Stack stopped;
residuals none.

## Pointers

- `docs/status/evidence/pick_authorization/2026-09-20_1512/manifest.json`
- `docs/status/evidence/pick_authorization/2026-09-20_1512/scored_summary.json`
- `docs/status/evidence/pick_authorization/2026-09-20_1508/launch.log`
