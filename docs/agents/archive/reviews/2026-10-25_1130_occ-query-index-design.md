# 2026-10-25 -- OCC query indexing recommendation

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Discussed indexed/region/distance queries versus full-map frontier enumeration. Recommend retaining OccupancyMapStore authority and introducing version-bound read-only query projections only as needed. Current grid already supports indexed cell lookup; the expensive operation is global discovery of frontier membership, not point lookup.

For the current six-neighbor frontier predicate, a changed cell's state affects membership only at itself and its six neighbors (include active-mask changes). Maintain membership/count incrementally through store updates; reset/regrid initializes a new epoch. Global reinitialization and large updates remain bounded-work concerns. Spatial block summaries can accelerate region filtering without replacing dense storage. Nearest-obstacle distance fields are separate derived indexes; they do not certify full rectangular payload fit, support or unknown-space safety.

OctoMap provides hierarchical occupancy and bounded-box leaf iteration; DynamicEDT3D provides incremental distances/closest-obstacle queries. Neither automatically preserves the project's source tags, sensor shadow, geometry locks, pending facts or snapshot/transaction contracts. Do not migrate backends solely to fix expensive stats. Query results must carry snapshot identity, index revision, completeness/truncation and unknown policy; stale required indexes fail or wait explicitly, never fabricate zero/free values.

## Pointers

- /tmp/elfin-master-pack-baseline-g3/src/luggage_perception/luggage_perception/cargo_volume_mapper.py
- https://octomap.github.io/octomap/doc/index
- https://github.com/OctoMap/octomap/blob/devel/dynamicEDT3D/include/dynamicEDT3D/dynamicEDT3D.h
