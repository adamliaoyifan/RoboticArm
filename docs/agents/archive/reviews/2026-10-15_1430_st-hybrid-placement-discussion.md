# 2026-10-15 -- ST and hybrid placement planning discussion

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Advisory discussion only; no implementation, dispatch or simulation.
ST speed planning parameterizes progress along an already selected path.
For an arm this requires a joint-space path q(s), including its IK branch,
payload transform and load phase; TCP position alone does not specify robot
collision geometry. With fixed geometry, a collision at s remains forbidden
at all times. Waiting or slowing cannot remove it. Time scaling can improve
tracking but cannot replace geometric planning or dynamics validation.

Recommended architecture for this event-driven packing task: authoritative
request-frozen occupancy; dimension-aware geometric placement candidates;
several corridor/grasp/IK-branch proposals; full-arm/payload swept validation;
then time parameterization and execution monitoring. An s-by-branch or
s-by-corridor diagnostic plot is more immediately useful than an ST plot for
static blocked passages. Plot each failed interval with object pair and load
phase; validate branch-changing edges rather than treating branches as
interchangeable at equal TCP pose.

Receding-horizon execution is possible but requires a verified stopping
trajectory and a viable continuation or retreat. Do not enter a narrow
container with only a collision-free prefix and no completed insertion/release/
exit plan. A previously traversed segment is not automatically a valid reverse
trajectory after changing payload, world state or dynamics. Plan replacement
from current measured state, preserve unaffected certified segments when their
scene dependencies remain valid, and replan only when changed occupancy or
other relevant constraints invalidate the current solution. Sensor occlusion
alone does not make occupied space free.

First close the already identified graph/certification occupancy mismatch.
Then expose route progress and collision/branch diagnostics and reuse validated
common transit segments with explicit scene/load/start-state cache keys. Learned
Top-K proposals can supply route alternatives behind this validator; ST timing
does not cure model or scene inconsistency.

## Pointers

- docs/agents/reviews/2026-10-15_1400_occ-only-graph-scene-review.md
- https://apollo.baidu.com/docs/apollo/9.x/md_modules_2planning_2tasks_2speed__bounds__decider_2README__cn.html
- https://arxiv.org/abs/1807.08048
- https://moveit.picknik.ai/main/doc/concepts/hybrid_planning/hybrid_planning.html
- https://moveit.picknik.ai/main/doc/examples/hybrid_planning/hybrid_planning_tutorial.html
