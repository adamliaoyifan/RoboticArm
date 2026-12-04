# 2026-11-11 -- Pick wrist and place route coupling

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Expanded the discussion design to explicitly choose the relative tool yaw, full pick IK branch/winding, final placement branch and carrying connection jointly. Current candidate waypoint builder selects tool yaw from detection/fallback, so the proposal is a behavior change for a later implementation, not an already-wired feature. Full suction-footprint containment remains required for each directed grasp; empty-box scope remains unchanged.

Clarified that TCP yaw is not identical to J6, and changing pre-grasp tool yaw cannot remove the required box rotation when initial and final box orientations are fixed. It changes viable joint configurations, gripper alignment and paths. Added target-backward grasp proposal, forward pick/lift connection, provisional pre-pick versus actual post-attach validation, and behavioral acceptance cases. No implementation or experiment.

## Pointers

- `docs/plans/MOVEIT_ATLAS_GRASP_CLOSED_LOOP_20261111.md`
- `src/luggage_planning/luggage_planning/suction_candidate_waypoints.py`
- `src/luggage_planning/luggage_planning/placement_prior_pick.py`
