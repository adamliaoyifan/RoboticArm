# 2026-10-29 -- Faster occupancy backend options

- migrated_at: 2026-11-17T23:20:07+08:00
- historical_import: agent-contract-20261117
- historical_note_time: unknown
- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Research only; no implementation or new acceptance gates. nanoflann is a KD-tree nearest-neighbor library, not a probabilistic free/occupied map replacement. UFOMap is a relevant CPU probabilistic-octree alternative; its published speed results do not predict this ULD workload. OctoMap-RT is a GPU/CPU mapping alternative with ray-tracing hardware and integration costs; its acceleration does not automatically address our block-maintenance cost.

Current local OccupancyGrid calls updateNode(key, hit, false). OctoMap supports lazy_eval updates with a subsequent updateInnerOccupancy; this is a small experimental candidate before backend migration, not a proven speedup. Full-tree propagation cost and different pruning/serialization structure require attention; compare per-cell probabilities and query behavior, not only serialized tree bytes. First separate tree-update from block-maintenance time. No production switch proposed by this note.

## Pointers

Adoption follow-up: MoveIt documents OctoMap perception integration and FCL supports OctoMap, establishing concrete ecosystem advantages. UFOMap's published ROS tutorial uses catkin/roscpp and its ROS2 support issue #18 remains open. These indicate adaptation and support uncertainty, not proof that the core map is unstable. Open ARM64/RViz reports likewise are reports, not reproduced defects in our environment. No quantitative adoption survey or comparative reliability test was performed. Prefer existing OctoMap integration for the current closeout; UFOMap remains an optional measured alternative.

- https://moveit.picknik.ai/main/doc/examples/perception_pipeline/perception_pipeline_tutorial.html
- https://github.com/flexible-collision-library/fcl
- https://github.com/UnknownFreeOccupied/ufomap/issues/18
- https://github.com/UnknownFreeOccupied/ufomap/wiki/ROS-Tutorials

- `/tmp/elfin-occ-octomap-perf-cursor-g1/src/uld_occ_observer/src/occupancy_grid.cpp`
- https://github.com/jlblancoc/nanoflann
- https://github.com/UnknownFreeOccupied/ufomap
- https://arxiv.org/abs/2003.04749
- https://graphics.ewha.ac.kr/projects/details/octomap-rt/
- https://octomap.github.io/octomap/doc/classoctomap_1_1OccupancyOcTreeBase.html

## Historical provenance

Imported from `docs/agents/eng/2026-10-29_occ-backend-options.md`; original SHA-256 `254b5e8a0ae77f1d92342a5c838e775efaf06530d81af81c4975a005ca68dfaa`.
Migration time is not the original work time. Registry: `docs/status/evidence/agent_contract_repair/20261117/imports.json`.

- `historical_note_time`: unknown. Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.
