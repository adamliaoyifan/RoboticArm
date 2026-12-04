# 2026-11-11 -- Upper-layer trajectory method assessment

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- completed_at: 2026-11-11T18:05:00+08:00

## Summary

Discussion-only assessment; no action implementation, simulation or new plan.
The configured MoveIt OMPL/RRTConnect infrastructure can provide free-space
segments, but the existing scene and historical stage IK do not establish a
connected, collision-free, physically executable upper-layer operation.
Recommend explicit contact-mode stages with existing joint-space planning for
outside inversion/reposition and constrained Cartesian insertion/pushing.
MTC is an optional composition framework, not a contact-physics solver.

The decisive feasibility condition is a nonempty handoff interval: sufficient
insertion for a supported COM with margin while the upward-facing tool remains
clear of lower cargo and has a connected withdrawal route. Exactly half inserted
is not a robust support criterion. Offset grasp and tool yaw must be searched
jointly with slot and full-arm branches. All connecting paths, time-parameterized
controller samples and post-release world payload must be validated. During
pushing the object moves independently of attachment; ordinary static-world
collision planning does not model this contact transition or force balance.

Optimization (CHOMP or related methods) can refine motion but does not remove
geometric impossibility. Contact-aware optimization such as STOCS is a research
alternative with more modeling/integration effort; it has no demonstrated result
in this ULD fixture. Lower boxes remain dynamic and their motion under pushing
must be measured, not disabled to make a run pass. A prescribed open-loop path
is not proof of reliable execution with camera-only feedback.

## Pointers

- src/elfin_moveit_config/config/ompl_planning.yaml
- docs/architecture/placement.md
- docs/architecture/privilege_boundary.md
- docs/agents/eng/2026-11-11_1735_uld-upper-layer-aligned-scene.md
- /tmp/elfin_uld_upper_layer_g1/research/uld_upper_layer/action.py
- /tmp/elfin_uld_upper_layer_g1/research/uld_upper_layer/README.md
- https://moveit.picknik.ai/main/doc/tutorials/pick_and_place_with_moveit_task_constructor/pick_and_place_with_moveit_task_constructor.html
- https://moveit.picknik.ai/main/doc/how_to_guides/pilz_industrial_motion_planner/pilz_industrial_motion_planner.html
- https://moveit.picknik.ai/humble/doc/how_to_guides/chomp_planner/chomp_planner_tutorial.html
- https://arxiv.org/abs/2306.06465
