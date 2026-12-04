# 2026-10-20 -- G3 and prior merge scope audit

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Read-only source/history audit of integration HEAD `2eef0835`. Both G3
`ce361117` and prior `f3209f3f` are ancestors. Merge `8af46ad4` has parents
`8b80b387` and `f3209f3f`. Integration is checked out in
`/tmp/elfin-master-pack-baseline-g3`; the path name is not its branch name.
Tracked files are clean; untracked `pydeps-frozen` exists. Neither source tip
is contained in current master according to branch containment queries.

Relative to G3, final integration changes 233 files, 17,324 insertions and
396 deletions (including documentation/tests). This is not just an opt-in
prior sidecar. Shared route construction adds occupancy corridor heights,
staging alternatives and target ladders. Shared Cartesian timing now applies
spline derivative time scaling. MotionExecutor uses the minimum of certified
duration plus overhead and the G3 wait formula. These changes are not gated
by successful prior adoption; no causal claim about handoff failure follows
from this source inspection alone.

Depth-view writes are explicitly parked in the mapper node; associated tests
are skipped. Pack hook forwarding was repaired in `acba6893`. Runtime stale
st09_contracts installation and the failed online adoption are user-reported
evidence, not independently replayed in this audit. No tests, builds or
simulation were run. Ancestry completeness is confirmed; whole-chain semantic
correctness and deployed-artifact consistency are not signed off.

## Pointers

- `8af46ad4`, `ce361117`, `f3209f3f`, `2eef0835`, `acba6893`
- `src/luggage_planning/luggage_planning/route_producer.py`
- `src/luggage_planning/luggage_planning/trajectory_timing.py`
- `src/luggage_planning/luggage_planning/motion_executor.py`
- `src/luggage_perception/scripts/cargo_volume_mapper_node.py`
- `src/luggage_gazebo/scripts/pack_eval_driver.py`
