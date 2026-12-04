# 2026-10-26 -- OCC backend decision discussion

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Discussion recommendation only, not migration authorization: avoid writing a new octree and avoid replacing the complete OCC owner with octomap_server. Evaluate native OctoMap as a replaceable spatial evidence backend behind the existing Store and ULD clipping contract. Existing bounded block/grid incrementality remains the comparison baseline; OctoMap performance superiority is unproven. G4 process isolation and tree representation are orthogonal. No code, active task scope, or acceptance thresholds changed.

Freeze ULD-local frame, origin/resolution/key alignment, XY ownership plus explicit Z bounds and hull mask. AABB alone does not implement chamfer legality. Clip ray evidence independently of endpoint acceptance; outside endpoints must not become fake occupied boundary hits or erase valid interior free evidence. Preserve unknown/free distinction. Preserve Store idempotency, pending/confirmation, committed ledger, epoch/digest and snapshot isolation. Removing an instance must not delete independent sensor/overlapping-instance evidence. Stock OcTree occupancy updates are not a substitute for this operation contract. Native change detection does not cover all provenance changes. Coarse node expansion/projection, probability thresholds, saturation, ray discretization and pruning require explicit semantic comparison. Use an offline same-input adapter prototype and existing operation/crop/read/placement oracle before any product migration; approved semantic differences require a new plan, not relaxed expected values.

## Pointers

- /tmp/elfin-master-pack-baseline-g3/src/luggage_perception/luggage_perception/occupancy_map_store.py
- /tmp/elfin-occ-query-g4-dispatch-plan/docs/plans/OCC_QUERY_G4_AB_PROTOCOL_20261026.md
- https://github.com/OctoMap/octomap/blob/devel/octomap/include/octomap/OccupancyOcTreeBase.h
- https://octomap.github.io/octomap/doc/classoctomap_1_1OcTree.html
- https://octomap.github.io/octomap/doc/classoctomap_1_1OcTreeBaseImpl.html
