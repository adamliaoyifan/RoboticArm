# 2026-11-11 -- OCC motion with extended search budget

- role: test
- agent: codex
- model: gpt-6.1-sol
- cli: codex
- status: done

## Summary

One non-scored carry-on run using system Python 3.10, deploy_update, and a
900-second Select budget tried 161 slots and returned
`PLANNING_BUDGET_EXHAUSTED` without final certification. Verified the exact
Select request and bound pre-call scene plus four edge submission scenes.
The terminal artifacts were saved before a separate manifest Git lookup
failure. Owned teardown left no sim residuals.

## Pointers

- `docs/status/evidence/occ_motion_diagnostics_20261111/extended_900s/`
- `599bf289f66d9474b8117eb47f6d58c40d00587f`
