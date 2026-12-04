# 2026-10-26 -- Observation, index and snapshot update separation

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Discussion only; no product changes or authorization to change G4 contracts. Continuous acquisition does not require full map/index reconstruction or full snapshot transport per frame. Distinguish repeated operation replay, new evidence in existing cells, occupancy/geometry changes, provenance/confirmation changes, and reset. Recommend persistent incremental mapping, complete dependency dirty sets, immutable block reuse, and request-pinned planning snapshots. Geometry-stable frames may still update confidence/free-space evidence and must not be discarded by scene similarity alone. Separate evidence and derived-view generations is a proposed future contract, not current permission to suppress revisions or accepted commits.

OctoMap official documentation/source checked: insertPointCloud computes free/occupied key sets, then updates existing nodes; optional discretization reduces raycasts, lazy_eval defers inner occupancy maintenance. Spatial keys and hierarchical traversal index occupied/free volume, not an original-point KD-tree. Saturated log-odds updates may be skipped, but rays/key generation still cost work. Built-in changed keys are not a complete provenance/semantic delta protocol. Tree integration and ROS map publication are separate responsibilities.

## Pointers

- https://octomap.github.io/octomap/doc/OccupancyOcTreeBase_8hxx_source.html
- https://octomap.github.io/octomap/doc/classoctomap_1_1OcTreeBaseImpl.html
- https://github.com/OctoMap/octomap/blob/devel/octomap/include/octomap/OccupancyOcTreeBase.h
- /tmp/elfin-occ-query-g4-dispatch-plan/docs/plans/OCC_QUERY_G4_AB_PROTOCOL_20261026.md @ 1c0049d4
