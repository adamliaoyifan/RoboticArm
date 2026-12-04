# 2026-11-11 -- Atlas grasp and route consumption design

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Produced a discussion draft for MoveIt atlas sampling, structured branch/edge consumption, pre-pick eccentric-grasp and desired-box-center joint selection, and successful trajectory reuse. User explicitly assumes empty boxes and excludes eccentricity/overturning-moment limits for this phase, while requiring the entire suction footprint to lie inside the box face. The draft treats complete footprint containment plus existing boundary margin as a hard gate independent of 95% mask coverage. Existing surface quality, collision and frozen post-pick attachment contracts remain.

No product code/config changes, simulation, sampling, dispatch, performance test or performance claim. The design is not dispatch-ready; target tolerance, workload identities and final acceptance budgets remain discussion items. Reviewed current source at HEAD `599bf289f66d9474b8117eb47f6d58c40d00587f` in a shared dirty workspace. The current 0.18 m square footprint is a conservative CAD envelope, not a newly measured suction seal. Future gripper support retains SE(3) grasp interfaces but requires model-dependent artifact invalidation.

## Pointers

- `docs/plans/MOVEIT_ATLAS_GRASP_CLOSED_LOOP_20261111.md`
- `docs/agents/reviews/2026-11-11_0943_moveit-atlas-route-retrospective.md`
- `src/luggage_description/config/suction_contact_model.yaml`
- `src/luggage_perception/luggage_perception/suction_patch_evaluator.py`
- `src/luggage_planning/luggage_planning/placement_prior_pick.py`
