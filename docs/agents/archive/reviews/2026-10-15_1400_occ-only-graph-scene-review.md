# 2026-10-15 -- Occupancy-only graph scene review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only source review of G3 worktree at 55c3e355 and wave5_status.md.
No simulation, tests or product edits were performed. Occupancy-only integration
is not complete despite channel removal and unchanged regression failures.

GraphRoutePlanner._scenes in reachable_graph.py constructs the carrying
SceneState with payload only, leaving placed_boxes empty. Its unloaded state
calls scene_boxes_from_snapshot, which generates fixed-height columns using
snapshot local XY without the container-to-world transformation. In contrast,
RouteProducer.edge_scene_states uses occupancy_boxes_from_surface with the
request surface and transform, retaining occupancy in both load states.
This is a concrete divergence between graph edge planning and certification.
It establishes why carrying planning is not guaranteed to see the request's
occupancy; it does not independently explain every historical zero-column
capture or cleanup sequence.

MoveItEdgeAdapter._portal_submission_scene directly requests live world
geometry, attached objects and ACM. Its capture path does not call
_is_planning_artifact. That filter belongs to moveit_state_validity's scene
composition. The artifact-filter explanation is unsupported on this path.

The adapter's _verify_scene checks only presence/absence of the attached
payload, not requested world-object geometry. Its existing scene dump already
records world_boxes. Counts alone cannot verify pose, size, frame or content.

Repair scope should unify graph and certification scene construction from the
same immutable request surface/transform and verify actual monitor geometry
before submitting edges. Both carrying and unloaded retain prior occupancy;
release changes only the current payload representation. Scene transitions
must reconcile additions/removals without accumulating released artifacts or
deleting prior occupancy needed by subsequent edges. Recheck cache invalidation
against the same scene identity.

Required focused behavior evidence: a nonidentity-transform height-varying
occupancy fixture appears identically in graph carrying, unloaded and certifier
scenes; a production planning validity query with only occupancy rejects a
penetrating state and accepts the same state after removing that obstacle;
missing or mismatched requested world geometry prevents MoveGroup submission;
failed-candidate cleanup and scene reuse preserve the correct obstacle set.
An empty-container first-box success does not exercise occupied planning.

The assertion that payload touch links replace support-object exemptions is
not established. Touch links govern attached-object/robot pairs, not arbitrary
payload/support world contacts. Validate legal release clearance, supported
stacking and post-release retreat explicitly rather than inferring them from
unchanged tests. This review does not require restoring broad exemptions.

Keep the release-pose transport failure separate. No further scored full-chain
run is justified until the occupancy planning invariant has behavior evidence.

## Pointers

- docs/status/evidence/master_pack_recovery/2026-10-14_g3/wave5_status.md
- /tmp/elfin-master-pack-baseline-g3/src/luggage_planning/luggage_planning/reachable_graph.py
- /tmp/elfin-master-pack-baseline-g3/src/luggage_planning/luggage_planning/moveit_edge_adapter.py
- /tmp/elfin-master-pack-baseline-g3/src/luggage_planning/luggage_planning/route_producer.py
- /tmp/elfin-master-pack-baseline-g3/src/luggage_planning/luggage_planning/moveit_state_validity.py
