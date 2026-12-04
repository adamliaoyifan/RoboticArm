# 2026-10-16 -- Prior grasp transform chain clarification

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only source review for the user's design question; no code changes or runs. Define T_A_B as coordinates B expressed in A. Select a measured sealable contact and tool orientation, retain G=T_box_tcp, and compose pick TCP=T_world_box_pick*G and place TCP=T_world_container*T_container_box_goal*G. Convert TCP goals to flange goals only when the IK interface requires it. Attachment uses inverse(G). Box-axis symmetry must retain the selected directed grasp branch.

Proposed prior evaluates bounded pairs of placement and grasp candidates against a private immutable snapshot, checking full end-effector geometry, payload, arm IK/self-collision, insertion and retreat. It cannot infer the required offset from a Cartesian shortfall or endpoint contact alone. Actual measured geometry/contact and attachment must revalidate the prior before execution; prior does not write authoritative OCC or shared scene. Nominal-box computation supplies suggestions, not executable certification. Required inputs include placement box pose, box geometry/contact region, frame calibration, scene identity, and tool model; actual pick pose and joints are needed to finalize the full route.

## Pointers

- `docs/architecture/eef_sensor_frames.md`
- `docs/architecture/placement.md`
- `src/luggage_description/luggage_description/frame_transforms.py`
- `src/luggage_planning/luggage_planning/attachment_frame_contracts.py`
- `src/luggage_planning/luggage_planning/place_targets.py`
- `src/luggage_msgs/msg/SuctionCandidate.msg`
- `src/luggage_msgs/srv/SelectPlacePathV2.srv`
