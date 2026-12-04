# 2026-11-20 -- G8 view-goal causal review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Offline g6/g8 CDR comparison contradicts intrinsics drift: camera calibration,
camera target and IK seed are identical, while successful IK branches differ.
G8 joint4 requested difference is -454.318 degrees; g6 joint6 also requested
-465.389 degrees but its view motion passed. Branch/winding selection warrants
controlled native replay, not a proven one-line named-pose fix. Product and
historical verdicts unchanged; no live runs or new dispatch.

Mid360 benefit and later product stages remain not_evaluated; retain the
prior corrected coverage analysis and independent capture findings. The report
records a bounded repair sequence and prevention ledger under the existing
regression-closure skill.

## Pointers

- `docs/status/evidence/g8_view_goal_review/20261120/REPORT.md`
- `docs/status/evidence/g8_view_goal_review/20261120/audit.json`
- `docs/agents/discuss/2026-11-20_2249_g8-snapshot-cache-claude.md`
- `docs/status/evidence/g6_lidar_feasibility_review/20261120/REPORT.md`
