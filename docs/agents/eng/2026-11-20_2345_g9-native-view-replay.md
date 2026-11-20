# 2026-11-20 -- G9 native startup-view comparison

- role: eng
- agent: codex-native-replay
- model: gpt-6
- cli: codex
- status: done

## Summary

Ran six isolated plan-only native calls over archived g6/g8 full models and guarded scenes. g8 original exhausted its 10-second native planning budget; the nearest limit-legal equivalent goal planned in 0.286 seconds with 9.397 rad L1 travel. g6 original and nearest both planned, with travel reducing 19.411 to 12.791 rad. Same-state positive and explicit collision negative controls passed. All endpoints are limit legal, and analytical camera FK is unchanged to numerical precision. One sample per cell establishes a mechanism comparison, not historical pipeline equivalence or reliability. Native child exited 0; no simulator, build, install, controller, scoring, or product edits.

Historical MoveGroup effective planner parameters, historical mesh content identity and a MoveIt-native FK response are unavailable and explicitly not_evaluated. Full requests, responses, model/scene inputs, executable/mesh hashes, parameters and logs are preserved.

## Pointers

- `docs/agents/discuss/2026-11-20_2333_g9-view-goal-repair.md`
- `docs/plans/G9_VIEW_GOAL_REPAIR_20261120.md`
- `docs/status/evidence/g9_view_repair/20261120/native_replay/REPORT.md`
- `docs/status/evidence/g9_view_repair/20261120/native_replay/manifest.json`
