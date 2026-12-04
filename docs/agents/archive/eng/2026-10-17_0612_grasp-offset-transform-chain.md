# 2026-10-17 -- Grasp offset transform chain clarification

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Clarified the design requested by the user; no product code or runtime was changed. Use a directed measured box frame and a full box-from-suction-contact transform G, rather than passing a world-frame displacement. For each candidate placement and admissible measured grasp, compute the tool placement as T_world_container * T_container_box_goal * G. Screen the complete rigid end-effector geometry and box against an immutable owner snapshot in private state; screen entry/retreat and require subsequent whole-arm route certification. Translate the selected grasp to pickup as T_world_box_pick * G. After attachment, replace the proposal with the admitted actual grasp inverse(T_world_box_actual) * T_world_tool_actual, then revalidate against current scene and actual joints. A standard-box prior remains hypothetical until measured geometry and suction support are checked. Offset can resolve tool interference but cannot repair box/world intersection with an unchanged box goal.

## Pointers

- `docs/architecture/frame_contracts.md`
- `src/luggage_description/luggage_description/frame_transforms.py`
- `/tmp/elfin-placement-prior-g1/docs/architecture/placement_prior.md` (Grasp and tool boundary; Hardware place planning boundary)

No experiment was run; this note makes no feasibility or performance claim.
