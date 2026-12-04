# 2026-10-17 -- Measured private scene decoding optimization

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn localized substantial prior cost outside native collision checks (progress). Offline profiling uses 32 actual second-box collision request poses and the exact captured scene with injected immediate transport; it does not perform or prove collision checks. Before change, construction took 4.976728311 s without capture and 5.304568068 s with capture. cProfile attributes 12.381 of 12.464 profiled seconds to 32 repeated deserializations. An initial profiling helper named profile.py shadowed the standard library and failed after partial measurements; its console and artifacts are retained. Renamed client_profile.py completed the measurements.

Product d6a7e258 retains one private read-only decoded scene matched on full immutable CDR bytes, not revision labels. Changed scene contents decode anew; every native request still carries the full scene and obtains a new collision verdict. No shared scene/OCC changes and no safety policy changes. Twenty-six focused tests and build pass, including same labels/different contents invalidation and preserving earlier request contents. After change, the same offline construction is 0.131508542 s without capture and 0.650759272 s with capture. Profile observes one decode instead of 32. These are single-run microbenchmarks, not campaign latency claims.

Clean native exact measured prior replay at d6a7e258 returns READY/32 choices cold in 3.464202871 s and cached in 0.671935314 s. Stale snapshot and unconfirmed occupancy negative cases refuse with zero choices. All 32 choices are exactly equal to the saved earlier physical_prior_cache01 response and current cached response; model identity matches. Earlier native runtime differs, so cold timing comparison is diagnostic rather than an isolated scored effect. Exit zero, dedicated domains empty, no simulation/motion. Full functional gates and paired benchmark remain incomplete; goal active.

## Pointers

- `/tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/placement_prior_collision_port.py`
- `/tmp/elfin-placement-prior-g1/src/luggage_planning/test/test_prior_scene_decode_cache.py`
- `docs/status/evidence/placement_prior/g1/prior_transport_profile01/client_profile.py`
- `docs/status/evidence/placement_prior/g1/prior_transport_profile01/result.json`
- `docs/status/evidence/placement_prior/g1/prior_transport_profile01/profile.txt`
- `docs/status/evidence/placement_prior/g1/prior_transport_profile01/cache_tests.log`
- `docs/status/evidence/placement_prior/g1/prior_transport_profile02/result.json`
- `docs/status/evidence/placement_prior/g1/prior_transport_profile02/choice_equivalence.json`
- `docs/status/evidence/placement_prior/g1/decoded_scene_native01/result.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
