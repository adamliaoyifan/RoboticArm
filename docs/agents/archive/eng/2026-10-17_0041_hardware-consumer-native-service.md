# 2026-10-17 -- Hardware consumer native ROS service replay

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Commit 13c1cd085c3a8c46d92bed92760e0c509abccb37 extends exact_route_replay with explicit attachment request/response, prior response and choice index. It invokes production replay_place/plan_attached_box/TypedDriverAdapter request construction, transports the generated Select over a live ROS service to the native route producer, captures both client/server CDR, and requires generated request equality with the original. Diagnostic transport does not exercise deployment runtime readiness and explicitly leaves F2 not_evaluated. Fifteen hardware consumer/replay tests and diff checks pass.

First input attempt at hardware_consumer_native01 was rejected before launch: successful trial surface dump is post-placement revision 24, original Select is revision 21. Failure preserved, no relabeling. Used the exact failed second-box capture from retain_measure_cycle01 with matching pre-placement surface and carrying scene instead. At clean 13c1cd08, hardware_consumer_native02 passes full eight-edge native certification in 5.958 s and confirms exact Select message equality. Source models match original capture. Domain 8 empty after owned teardown, no Gazebo or motion.

Hardware startup evidence still uses archived deployment scene 98313fb8, while current measured simulation records use scene 413055f4. These cannot be silently rebound for hardware F2. This turn closes the live consumer/transport/native certification gap, not deployment input compatibility or F2 cache/stale/retry matrix. F0-F3 and paired performance deliverables remain incomplete; goal active.

## Pointers

- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/exact_route_replay.py`
- `docs/status/evidence/placement_prior/g1/hardware_consumer_native01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/hardware_consumer_native02/result.json`
- `docs/status/evidence/placement_prior/g1/hardware_consumer_native02/consumer_boundaries/boundaries.jsonl`
- `docs/status/evidence/placement_prior/g1/hardware_startup01/diagnosis.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
