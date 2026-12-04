# 2026-11-29 -- Transferable manipulation planning research

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only research answering whether established, transferable implementations address repeated aperture crossings and complete pick/place/retreat planning. User correctly rejects a mandatory single-crossing route. Correction to previous explanation: current outside/plane/inside checkpoints impose particular intermediate states, but do not by themselves prove an actual crossing-count limit; individual unconstrained edges can recross. Recommend keeping aperture information as proposals/sampling guidance with unrestricted geometric fallback under the same request budget. Do not confuse repeat visits to a workspace region at different joint states with a useless loop through the identical complete state.

Direct source findings: MoveIt Task Constructor supports generators, forward/backward propagators, connectors, and alternative/fallback containers. Humble tutorial explicitly includes attachment, place, detach, retreat, and return home. MTC addresses staged candidate composition, not automatic discovery of arbitrary symbolic actions or a narrow-passage solver. OMPL supplies general geometric planners and LazyPRM multi-query roadmap reuse with explicit validity-reset API; scene/attachment/contact changes must invalidate validity. Persistent roadmap topology may remain useful as proposal data but existing certificates must not transfer. No claim that LazyPRM always outperforms RRTConnect or that the installed MoveIt wrapper automatically handles all invalidation.

cuRobo offers GPU-parallel IK, collision checking, geometric search, and trajectory optimization. Current official main is a V2 API rewrite; old v1 docs and timings must not be silently treated as current API or this cell's measured performance. Recommend an isolated proposal backend only after collision-model/attachment equivalence and warmup/cache accounting, retaining the current independent validator. Drake GCS/IRIS is implemented and supports mode-specific region subgraphs, but constructing/updating adequate configuration-space coverage is a real cost; GcsTrajectoryOptimization is explicitly experimental. PDDLStream is relevant if future task order, regrasp, or temporary-placement decisions become variables; it is not a necessary geometric-search speed fix for the current fixed action order.

Architecture recommendation is an inference: search over joint configuration + manipulation mode + actual attachment + scene/contact identity. Keep semantic attach/release transitions explicit; permit repeated aperture crossings inside a mode. Generate place candidates with local release/retreat and a return-to-ready feasibility obligation in the post-placement scene before selecting a complete branch. Planning mode transitions does not replace physical attachment/release confirmation or guarantee recovery after observations change. Full return motion may require an explicit extension of the existing whole-chain certificate boundary; this note does not assert it is currently included.

Evaluate complete-chain certification under fixed wall-clock/CPU/GPU budgets, failures and timeout denominators, first-certificate latency, tail latency, execution duration, and memory. Include perturbed geometry, payload/grasp variation, multiple IK branches, and multi-crossing cases plus unrelated manipulation scenes. MotionBenchMaker provides 40 datasets from 5 robots in 8 environments and an extensible generator; its legacy ROS tooling requires adaptation rather than assuming Humble compatibility. No new implementation, build, simulator, benchmark, or capacity run was started. Original capacity campaign remains paused. No measured improvement or generic finite-time success guarantee is claimed.

## Pointers

- `docs/status/evidence/physics_step_performance/20261129/optimization_diagnosis01.json`
- `build/agent-worktrees/joint-packing-search-g2-20261129/src/luggage_planning/luggage_planning/joint_operation/aperture.py`
- [MTC original paper](https://ieeexplore.ieee.org/document/8793898/)
- [MTC stage composition](https://moveit.github.io/moveit_task_constructor/basics.html)
- [Humble complete pick/place tutorial](https://moveit.picknik.ai/humble/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html)
- [OMPL planner catalogue](https://ompl.kavrakilab.org/core/planners.html)
- [LazyPRM API including clearQuery and clearValidity](https://ompl.kavrakilab.org/classompl_1_1geometric_1_1LazyPRM.html)
- [MoveIt persistent roadmap documentation](https://moveit.picknik.ai/main/doc/examples/ompl_interface/ompl_interface_tutorial.html)
- [Current cuRobo source and V2 migration notice](https://github.com/NVlabs/curobo)
- [Original cuRobo paper](https://arxiv.org/abs/2310.17274)
- [Drake GCS implementation and experimental status](https://drake.mit.edu/doxygen_cxx/classdrake_1_1planning_1_1trajectory__optimization_1_1_gcs_trajectory_optimization.html)
- [Drake IRIS implementations and differing certification semantics](https://drake.mit.edu/doxygen_cxx/group__planning__iris.html)
- [PDDLStream implementation](https://github.com/caelan/pddlstream)
- [MotionBenchMaker multi-robot multi-environment paper](https://www.kavrakilab.org/publications/chamzas2022-motion-bench-maker.pdf)
