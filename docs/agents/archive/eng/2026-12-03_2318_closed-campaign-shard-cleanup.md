# 2026-12-03 -- Closed campaign shard cleanup

- role: eng
- agent: cursor-grok
- model: grok-4.7
- cli: cursor
- status: done

## Summary

Deleted non-bag capture shards from seven finished evidence trees. Reports, scores, cold bags, failure replay windows, and the small qualification trees still cited by code remain. 790842 shard files, 21.29 GB, plus 5486 copied header files, about 33 MB.

## Pointers

- `docs/status/evidence/CLEANUP_20261203_closed_campaign_shards.json`
- `docs/status/evidence/loading_tolerance_go`
- `docs/status/evidence/placement_prior`
- `docs/status/evidence/packing_search_optimization`
- `docs/status/evidence/three_box_observed`
- `docs/status/evidence/moveit_atlas_joint_plan`
- `docs/status/evidence/policy_atlas_sensors`
- `docs/status/evidence/frame_migration`
