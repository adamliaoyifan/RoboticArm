# 2026-10-25 -- OCC incremental query index plan

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

User-requested detailed plan committed as c15d002d on isolated documentation branch agent/reviews/occ-query-index-g1-plan over product352191b3. Covers all six operations with mutation journaling, version-bound read-only query APIs, incremental frontier/stats/instance/block indexes, dirty-column height projection, and exact bounded nearest-obstacle queries. No backend migration or immediate full ESDF requirement.

S1 fast status/frontier is independently deliverable; subsequent indexes must not delay resolving the current status/heartbeat failure. Complete acceptance includes same-semantics oracles, rollback/shadow/overlap coverage, snapshot immutability, actual received heartbeat max gap<1s, same-input resource/query/update benchmarks and full ComputePlacement p95<=5s/max<=20s. These are prospective gates, not measured claims.

Important contracts: cell ID binds epoch/grid; sensor instance is not committed-box identity; existing surface digest is not assumed to cover all3D content; new voxel identity is explicit; truncated/unknown/stale queries never mean free. Query cost and transaction/index upkeep are both measured.

## Verification

- Read mapper allocations/mutation/retraction, projections, store snapshot construction and node query/publish callback paths.
- Documentation-only commit, git diff --cached --check passed; plan worktree clean after commit.
- No tests, ROS, simulator, deployment or implementation dispatch. Existing untracked admission_lease_probe.py in integration worktree untouched.

## Pointers

- /tmp/elfin-occ-query-index-g1-plan/docs/plans/OCC_INCREMENTAL_QUERY_INDEX_G1_20261025.md
- c15d002d
- /tmp/elfin-master-pack-baseline-g3/src/luggage_perception/luggage_perception/cargo_volume_mapper.py
- /tmp/elfin-master-pack-baseline-g3/src/luggage_perception/luggage_perception/occupancy_map_store.py
