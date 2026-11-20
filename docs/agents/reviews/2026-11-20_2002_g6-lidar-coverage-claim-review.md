# 2026-11-20 -- G6 LiDAR coverage and scene-cost review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Audited the actual g6 map/native CDR and the supplied Mid360 counterfactual offline. The reported 7279 columns use any-height coverage, not full active-cell clearance. With the same mask, complete free columns are 2434 -> 2437, while vertically merged blocked runs are 5083 -> 12068. Actual native requests contain 5083 O objects and 2s budgets; outputs are 11 DEADLINE and 3 NO_PLACE_LOCAL_BRANCH, without a demonstrated heavy-scene cause or physical-impossibility proof. Existing rgbd_lidar selection remains a valid experiment, but needs raw/masked LiDAR evidence and capture-consumer qualification before another scored dispatch. No product changes, no live runs, no old verdict edits. The report records input hashes, replay command, consumer trace and prevention ledger.

## Pointers

- docs/status/evidence/g6_lidar_feasibility_review/20261120/REPORT.md
- docs/status/evidence/g6_lidar_feasibility_review/20261120/audit.json
- docs/agents/discuss/2026-11-20_1733_g5-startup-observation-claude-g6.md
