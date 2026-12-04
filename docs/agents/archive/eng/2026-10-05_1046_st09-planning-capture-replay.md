# 2026-10-05 -- Planning capture and Box 2 replay

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Rejected place rows now keep candidate id, slot pose, TCP targets,
reachability and seed sources. A complete fixture replays atlas-on and
atlas-off through the shared prior. The new two-box rehearsal still ends
`PLANNING_BUDGET_EXHAUSTED` on one reachable slot after 11 s of route
search. Atlas-on agrees with the 24 unreachable labels. Budget, atlas and
candidate order were not changed. Attempt 2 was not started.

## Pointers

- `docs/agents/reviews/2026-10-05_1045_st09-p10-pass-planning-capture-block.md`
- `/tmp/elfin-st09-converge-i/docs/status/evidence/frame_migration/ST09-parallel-I-s5/m3/g3_p10_capture_repro_20261005/`
