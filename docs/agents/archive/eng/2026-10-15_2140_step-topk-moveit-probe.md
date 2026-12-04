# 2026-10-15 -- STEP-TOPK MoveIt teacher-search probe

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

## Summary

The user decided on 2026-10-15:

- Suction adhesion and drop are out of scope in simulation (rigid attach), so
  no sim result evidences payload-torque capacity.
- Teacher search uses plan-only MoveIt, with no Gazebo.
- Episodes are closed loop with privileged placed-box poses and box size.
- Grasp face (lying/side/end) is an action now.

Research commit `beca7e3` adds:

- the research SRDF, which enforces 26 vendor-disabled tooling-vs-arm pairs;
- grasp-face candidate geometry, with tests that reproduce the G2 waypoints;
- a plan-only `move_group` probe with a MuJoCo cross-check.

Commit `5e0cae5` adds whole-route clearance and exact-mesh MoveIt arbitration
with controls. Tests: 55 pass.

Measured over 60 candidates (2 states x 4 boxes x 3 faces x up to 3
placements):

- MoveIt completed 23, with a median of 2.2 s planning per candidate.
- MuJoCo rejected all 23.
- Exact-mesh arbitration (both controls held) shows two causes:
  - the validator's elfin_link3 convex hull and 1 cm container voxels
    over-reject (34 of 42 deepest samples have no exact contact);
  - MoveIt's default motion-check resolution missed shallow real contact
    (0.4 to 4.2 mm) in 7 returned plans.

Planner and validator geometry must agree before search output can be a
label. The user chooses the fix.

## Pointers

- Evidence: `docs/status/evidence/step_topk/moveit_probe/2026-10-15_212627_beca7e3/README.md`
- Code: `research/step-bpp-topk/scripts/topk/moveit_probe.py`, `ros_moveit_probe.py`,
  `moveit_probe_clearance.py`, `moveit_exact_check.py`, `topk/search/candidates.py`,
  `topk/assets/research_srdf.py`
- Earlier plan: `research/step-bpp-topk/docs/topk/M1_HELDOUT_VALID_PLAN.md`
