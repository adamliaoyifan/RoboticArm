# 2026-11-11 -- Payload-aware fast planning discussion

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Discussion only; no implementation, dispatch, simulation, or performance claim. Inspected working-tree source at HEAD `599bf289f66d9474b8117eb47f6d58c40d00587f`; this is not a clean-revision certification. User-provided rejection counts were not independently replayed.

The update atlas metadata confirms unloaded contact-frame sampling. Current route preparation refines anchor seeds, then already screens carrying anchors before routing. Moving that screen earlier alone cannot recover missing solutions: recovery needs distinct IK branches and, where necessary, alternate portal/approach poses within the task constraints. Anchor preparation does not directly take atlas seeds. Rebuilding an unchanged unloaded atlas is not an established fix.

Overlay selection chooses the smallest enveloping payload when available, but otherwise the largest available payload, which need not enclose the measured box. Even a genuinely larger overlay's infeasibility does not prove that a smaller payload is infeasible. Treat such results as search hints unless a rejection implication is established.

Recommended direction: reconcile contact/release query semantics; preserve exact scene and attachment snapshots; use bounded payload-aware branch/anchor recovery; reuse topology and successful solutions with scene-sensitive revalidation; certify full carrying and return paths. Measure first certified trajectory latency, timeout frequency, distinct branches, collision pairs, and stage costs in exact captured-request replays before setting a dispatch-ready acceptance budget. Finite seed rejection establishes exhausted attempts, not physical impossibility.

Public references support repeat-motion reuse, lookahead plus handoff validation (MoveIt Pro), and parallel collision-free IK/trajectory optimization (cuRobo). Published hardware benchmarks do not establish this cell's latency.

## Pointers

- `src/luggage_planning/luggage_planning/route_producer.py`
- `src/luggage_planning/luggage_planning/anchor_payload_gate.py`
- `src/luggage_packing/luggage_packing/placement_reachability.py`
- `src/luggage_planning/data/reachability_atlas_deploy_update/s20_container_collision_aware.yaml`
- `docs/architecture/placement_prior.md`
- https://docs.picknik.ai/how_to/robotics_applications/pipeline_bin_picks/
- https://developer.nvidia.com/blog/?p=72424
