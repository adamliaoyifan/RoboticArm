# 2026-10-16 -- MoveIt search cost and custom strategy discussion

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Recommended measuring the existing pipeline before replacing its planner.
Application-specific candidate ordering, multiple IK branches, local
insertion/retreat checks and reuse can reduce search requests while retaining
MoveIt/OMPL. A custom general-purpose solver is not established as faster.

Static configuration observations: KDL with timeout 0.05 s;
OMPL default RRTConnect with automatic range (0.0); motion collision
discretization fraction 0.002. MotionExecutor constructor defaults include
5 s allowed planning time and 10 attempts, passed into its joint-goal
request. These are not confirmed effective parameters for the user's slow
run. Attempts must not be interpreted as ten output trajectories or blindly
multiplied by the timeout. A separate placement_motion_filter_node.py uses
rospy and is not evidence of the live ROS 2 path.

Suggested diagnostic decomposition: request/scene waits, goal IK sampling,
first solution, collision-check count and cost, simplification/retiming,
validation, and application retries. Compare first valid trajectory and K
distinct valid trajectories separately using frozen scenes/start/goals,
identical collision authority and repeated seeds. No experiment or tuning
was performed; no cause, speedup, or runtime parameter loading was verified.

## Pointers

- `src/elfin_moveit_config/config/kinematics.yaml`
- `src/elfin_moveit_config/config/ompl_planning.yaml`
- `src/luggage_planning/luggage_planning/motion_executor.py`
- `docs/agents/reviews/2026-10-16_1412_placement-motion-feasibility.md`
- https://moveit.picknik.ai/humble/doc/examples/ompl_interface/ompl_interface_tutorial.html
