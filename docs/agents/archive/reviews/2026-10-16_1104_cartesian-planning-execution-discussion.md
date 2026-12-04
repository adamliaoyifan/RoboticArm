# 2026-10-16 -- Cartesian freedom and staged execution discussion

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User asks whether straight waypoints overconstrain the task and whether iterative
planning/execution improves feasibility. Discussion recommendation, not a new
dispatch or authorization to change policy: express tool-axis tilt and wrist
twist separately, retain whole-robot/tool/payload collision and joint/dynamic
constraints, and allow more path freedom in transport than insertion/placement.
Tool-down orientation is a full-chain property, not a J6 angle alone.

Distinguish iterative search before motion from executing a prefix before its
continuation is known. Favor state-conditioned multi-stage planning with upstream
backtracking, and preserve the existing whole-route certification contract.
Any future staged execution/replanning requires measured state/scene joins and
safe stopping/continuation contracts; it does not automatically improve success
and can strand the robot at a bad intermediate IK branch.

The latest two-case diagnostic establishes no detour recovery benefit. Its
negative paths hit spline acceleration validation, so it does not establish that
straight geometry is the cause or that widening position/orientation freedom
will fix the observed refusal. Request fidelity and retiming/validation should
be isolated using existing captures before further claims.

## Pointers

- `docs/architecture/placement.md`
- `docs/plans/bounded_cartesian_corridor_experiment.md`
- `docs/status/evidence/bounded_cartesian/g1/acquisition_20261016_1025/README.md`
- https://moveit.picknik.ai/main/doc/concepts/motion_planning.html
- https://moveit.picknik.ai/main/doc/examples/time_parameterization/time_parameterization_tutorial.html
- https://moveit.picknik.ai/main/doc/concepts/hybrid_planning/hybrid_planning.html
