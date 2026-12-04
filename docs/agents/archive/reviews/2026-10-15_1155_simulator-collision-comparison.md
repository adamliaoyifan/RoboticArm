# 2026-10-15 -- Simulator collision and asset workflow comparison

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Advisory comparison only; no migration, model edit or engine execution. Isaac Sim
provides asset editing/import and collision approximation tooling; Isaac Lab is
the task/training framework rather than a replacement name for the physics engine.
MuJoCo suits compact scripted state/contact/control experiments. The existing
Gazebo stack remains useful for ROS/MoveIt/perception integration regression.
No universal speed, realism or stability ranking is supported without matched tests.

## Recommendation

Use a shared, versioned asset source with separate visual, physics collision,
planning collision, inertial and observable-measurement definitions. Validate frame,
scale, origins and dimensions after each conversion. Keep the container hollow:
convexifying the complete container shell can close its opening. Prefer primitive
boxes for a declared box approximation, wall solids for the enclosure, and local
convex decomposition only where important geometry requires it. Preserve contact
patch details needed by suction experiments. Primitive replacement still requires
dimensional verification; it does not repair a factor-of-two height error.

Assign MuJoCo to initial structured-state Top-K/tracking diagnostics, Isaac to
visual asset inspection/sensor/randomized training workloads, and Gazebo to current
production-chain validation. Do not run three independent asset definitions or make
both engines' dynamics match by disabling load physics. The reported compensated
research demo cannot establish physical payload feasibility.

## Sources

- https://docs.isaacsim.omniverse.nvidia.com/5.1.0/physics/simulation_fundamentals.html
- https://docs.omniverse.nvidia.com/kit/docs/omni_physics/latest/dev_guide/rigid_bodies_articulations/collision.html
- https://isaac-sim.github.io/IsaacLab/main/source/overview/core-concepts/task_workflows.html
- https://mujoco.readthedocs.io/en/3.8.0/computation/
- https://mujoco.readthedocs.io/en/stable/python.html
- https://gazebosim.org/api/sim/8/model_and_optimize_meshes.html
- https://gazebosim.org/api/sim/9/physics.html

## Pointers

- `docs/plans/learned_placement_research/05_step_bpp_dual_sim_topk_master_plan.md`
- `docs/agents/reviews/2026-10-15_1147_box-dimension-semantics.md`
