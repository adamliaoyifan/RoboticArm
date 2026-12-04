# 2026-10-16 -- Placement-driven grasp offset transform chain

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Clarified the design in response to the user's coordinate-chain question; no code changes or runtime experiments. Keep the desired box placement fixed and select a feasible box-to-suction-contact rigid transform G before pickup. Read-only prior screening uses an immutable OCC/scene snapshot and complete rigid end-effector geometry, then whole-arm IK and insertion/retraction checks. Endpoint screening alone is not a full-route certificate. Speculative standard-box results require measured grasp and geometry validation before adoption.

With T_A_B mapping B into A, pickup is T_W_Bpick G and place is T_W_C T_C_Bplace G. An offset vector is rotated between box and world axes, never copied unchanged between differently oriented pickup and placement frames. After grasping, actual attachment G_actual supersedes the planned G for the final tool target. Require consistent directed box axes, calibrated tool/component transforms, scene/map identity, measured suction patches, and actual start state for final route validation. No success-rate or runtime improvement is asserted.

## Pointers

- `docs/architecture/frame_contracts.md`
- `docs/architecture/placement.md`
- `src/luggage_planning/luggage_planning/pick_frame_contracts.py`
- `docs/plans/placement_prior_g1.md`
