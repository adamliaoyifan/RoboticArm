# 2026-11-13 -- G surface/volume token protocol reproduction

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only production-source review and actual G store/service generated-message
reproduction confirm the retained-surface/first-dense-current race. Original
consumer refuses after current changes; an explicit request-rewrite control
binding that dense read to the retained token returns the old coherent snapshot.
No G fusion, consumer source, ROS graph or running O product source was changed.
This is a protocol diagnosis, not live G execution or a performance experiment.

## Findings

Original evidence script01 could not construct a mapper from a dummy geometry
hash without its descriptor; preserved as a fixture error. Script02 uses the
actual normalized cuboid descriptor and its hash. Both original-refusal and
pinned-wire-control expected outcomes pass against real OccupancyMapStore /
MapQueryService and serialized generated requests/responses. Recordings expose
both the original request and the control rewrite; no counterfactual is called
an implemented repair. Existing consumer test wrongly asserts first-dense current
acquire; successor behavior tests must cover concurrent revision and token expiry.

## Pointers

- docs/plans/LOADING_TOLERANCE_G_SNAPSHOT_TOKEN_20261113.md
- docs/status/evidence/loading_tolerance_go/20261113/test_g_token_producer_repro_02.py
- docs/status/evidence/loading_tolerance_go/20261113/g_token_producer_repro_02.log
- docs/status/evidence/loading_tolerance_go/20261113/g_token_producer_repro_02/
- src/luggage_packing/scripts/placement_planner_node.py
- src/luggage_perception/luggage_perception/cargo_map_query_service.py
