# 2026-10-26 -- Production depth input and relaxed write cadence

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

User explicitly allows slower cadence and input sizes above30k. Checked b33 source: semantic_point_filter uses preprocessed camera depth image, intrinsics and mask; cargo mapper consumes cargo_points_untracked, buffers clouds and integrates only via IntegrateCargoView/Store with timestamp, settled and TF gates.30k is a historical synthetic benchmark point count, not memory or input cap. max_raycast_points default2000 is separate ray sampling policy. No deployed live sensor count/rate measured this turn.

Recorded user precedence in Claude thread: do not treat sustained2Hz as production necessity or pursue extra fusion work solely for that goal. Historical gates/results preserved; a new formal acceptance generation must encode relaxed cadence before scoring, not silently revise claimed requirements. Continue scoped optimization, report actual throughput/latency/age and input counts; no arbitrary replacementHz or semantic changes authorized. No code edits, tests, ROS or simulation run.

## Pointers

- /tmp/elfin-master-pack-baseline-g3/src/luggage_perception/scripts/semantic_point_filter_node.py
- /tmp/elfin-master-pack-baseline-g3/src/luggage_perception/scripts/cargo_volume_mapper_node.py
- /tmp/elfin-occ-query-index-g2-plan/docs/plans/OCC_QUERY_ONLY_G2_20261025.md
- docs/agents/discuss/2026-10-26_1727_occ-block-incremental-g4a-g2.md
