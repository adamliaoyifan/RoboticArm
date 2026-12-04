# 2026-10-16 -- Fresh observation rehearsal and interface repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Progress, not goal completion. Implemented bounded fresh observations at e3892586: max four per pose, strictly newer depth stamps, chained owner revisions, original confirmation criteria, pinned frame capture, and no semantic fallback for failed explicit crops. Full non-scored simulation reached release/retreat but failed at observation entry because MotionOccDriver override omitted depth_msg. Preserved evidence and stopped owned stack; dedicated domain residuals empty. Fixed actual override at 9ded82e3 with a forwarding regression. 63 focused tests and luggage_gazebo build pass. Latest repair has not yet undergone a full simulation. F0-F3 final gates and paired performance remain incomplete; no speedup or reliability claim.

## Pointers

- `docs/status/evidence/placement_prior/g1/fresh_views_cycle01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/fresh_views_cycle01/driver.log`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- Isolated worktree commits `e3892586`, `9ded82e3`.
