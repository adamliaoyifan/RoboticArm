# 2026-10-16 -- Placement prior core and native screening progress

- historical_status: in_progress
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
## Summary

Created isolated /tmp/elfin-placement-prior-g1 at a920f4bd and pinned plan ee9ea9f3.
Claimed PLACEMENT-PRIOR-20261016/CORE; INTEGRATION waits on CORE. Initial runtime
commit d889e9db adds immutable contracts, bounded latest-only worker, native
read-only tool collision service and pickup bridge; 17 behaviour tests pass.
Native ROS service exactly rechecks the saved radar/container target: centre
fails, 20 mm world +X offset clears with fixed box target. This is rigid-tool
feasibility only; no measured seal qualification or full route/execution claim.

A rehearsal exposed stale collision-body transforms after manually positioning
fixed links; preserved failure and fixed explicit cache update. No occupancy,
shared scene, product safety gate or other agent's dirty changes modified.
No simulation/hardware motion. Full objective remains active and incomplete.

## Pointers

- docs/plans/placement_prior_g1.md
- docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md
- docs/status/evidence/placement_prior/g1/README.md
- docs/status/evidence/placement_prior/g1/tool_service01/result.json
