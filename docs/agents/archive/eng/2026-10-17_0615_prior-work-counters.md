# 2026-10-17 -- Native prior consumer work counters

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Completed request-local refinement and MoveIt edge boundary observation in product commit f9e5ecfc94fda80d8c5f90fbaadb8801f22e0eb4. Three focused tests and the luggage_planning build passed. A clean native isolated replay through the hardware consumer preserved the captured Select request and certified all eight route edges in 3.873298488 seconds. Counters recorded 161 refinement attempts, zero refinement exceptions, two move_group calls, six Cartesian calls and 113 edge scene-apply attempts. Scene-apply durations are not currently collected. Native internal IK/collision counts and total service calls remain unknown; completeness is explicitly false. This diagnostic does not establish speedup, deployed hardware F2, or formal F3 reliability. No simulation or motion was started. Owned replay completed with exit zero, callbacks stopped, and dedicated-domain process inspection returned empty.

The previous explanatory turn clarified the contract but added no functional measurement. This continuation adds actual native evidence. The full goal remains active; paired performance collection and pinned functional acceptance remain outstanding.

## Pointers

- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/exact_route_replay.py`
- `docs/status/evidence/placement_prior/g1/work_counters01/tests.log`
- `docs/status/evidence/placement_prior/g1/work_counters01/build.log`
- `docs/status/evidence/placement_prior/g1/work_counters01/native.log`
- `docs/status/evidence/placement_prior/g1/work_counter_replay01/result.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
