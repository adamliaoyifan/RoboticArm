# 2026-10-16 -- Grasp offset and placement transform chain

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Design clarification only; no code changes, service startup or execution.
Use T_A_B to map B coordinates into A. Preserve a directed box frame B,
robot base W, container C, contact TCP E and flange F. A selected grasp is
G=T_B_E, including rotation and surface/contact height, not a world XYZ offset.
For fixed desired box pose P=T_W_C*T_C_B_goal, screen complete rigid tool
geometry at T_W_E=P*G against a private snapshot, including entry and retreat.
Screening is not whole-arm IK or trajectory certification.

Bind a measured valid suction candidate before pickup; compute
T_W_E_pick=T_W_B_pick*G. If the planner targets flange F, use
T_W_F=T_W_E*inverse(T_F_E). Actual attachment becomes authoritative after
pickup: T_W_E_place=P*G_actual. Box-frame displacement maps into different
world displacements at pick/place according to their box rotations.

Minimum inputs: confirmed OCC snapshot and its frame/revision, static world
and complete tool collision model, container transform, box geometry and
desired box poses, candidate contact transforms with measured surface validity.
Current joints and actual attachment are additionally required for complete
planning. Templates support speculative screening only. Reject stale binding
or unsupported suction offsets; never publish prior scene/OCC changes.

## Pointers

- `docs/architecture/eef_sensor_frames.md`
- `docs/architecture/real_scenario.md`
- `src/luggage_description/urdf/suction_panel_mount.urdf.xacro`
- `/tmp/elfin-placement-prior-g1/docs/architecture/placement_prior.md`
