# 2026-11-27 -- Connection acceleration options

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only archive reduction plus official upstream documentation review; no
product changes or planner runs. G7 coverage1:213connections,125direct-valid,
88planner invocations. Server phase sums: initialization4.688s,
direct checking2.809s, pipeline376.038s, returned-path checking6.245s.
Before first solution:8connections,2planner invocations,pipeline9.404s.
These are nested timings, not additional preparation time. Pipeline timings do
not separate sampling, internal validation and simplification.

Current native connector already checks direct interpolation then RRTConnect,
preserves exact endpoints, uses dense collision/constraint validation, and
enforces the opening through the aperture router. Current IK uses setFromIK;
elfin configuration selects KDL. A different IK plugin alone does not replace
joint-space connection planning. Local Humble headers expose simplifySolutions,
but whether simplification dominates these requests is not established.

Recommended first experiment: separate pipeline solve/simplify/validate timing
and compare bounded simplification against baseline on archived requests. Then
evaluate request-local exact scene/endpoint/constraint-bound reuse, opening IK
branch continuity and proposal ordering. Maintain bounded alternative branches;
nearest joint-space endpoint is not proof of a feasible connection. LazyPRM
reuse is a later option with current-scene and attachment revalidation.

cuRobo is a feasible alternative proposal backend: adapt exact joint endpoints,
robot/tool/payload spheres, occupied AND blocked-unknown geometry and constraints;
retain required opening knots and existing final certifier. Start with one
unconstrained connection segment, not wholesale replacement. CUDA warmup, world
upload, transport and certification must be included in end-to-end timing.
Documentation reviewed includes versioned v0.7.6 API; pin an actual dependency
version rather than mixing its API with current main. CPU VAMP is another
backend option, not a no-cost MoveIt plugin: Elfin geometry/code generation and
payload/scene parity still need qualification. No speedup or success-rate claim.

## Pointers

- `docs/status/evidence/compact_capacity_exploration/20261126/comparison/connection_cost_review.py`
- `src/luggage_planning/src/snapshot_joint_path_node.cpp`
- `src/luggage_planning/luggage_planning/joint_operation/aperture.py`
- `src/luggage_planning/include/luggage_planning/snapshot_tool_ik.hpp`
- https://moveit.picknik.ai/main/doc/examples/ompl_interface/ompl_interface_tutorial.html
- https://moveit.picknik.ai/main/doc/examples/kinematics_configuration/kinematics_configuration_tutorial.html
- https://moveit.picknik.ai/main/doc/examples/ikfast/ikfast_tutorial.html
- https://moveit.picknik.ai/main/doc/how_to_guides/pick_ik/pick_ik_tutorial.html
- https://nvlabs.github.io/curobo/v0.7.6/_api/curobo.wrap.reacher.motion_gen.html
- https://nvlabs.github.io/curobo/v0.7.6/get_started/2c_world_collision.html
- https://github.com/KavrakiLab/vamp
- https://moveit.picknik.ai/main/doc/how_to_guides/parallel_planning/parallel_planning_tutorial.html
