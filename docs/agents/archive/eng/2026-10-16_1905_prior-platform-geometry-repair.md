# 2026-10-16 -- Repair platform geometry before prior functional acceptance

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Continuation made concrete progress: exact support capture replay establishes a simulation input defect. At 20.989 s raw depth yields support 0.6601131382416292 m (873 inliers), top 1.1072511266782195 m, height 0.44713798843659025 m. Selected scene places platform top and static pickup spawning at 0.86 m, but installed stock platform visual/collision top is 0.66 m. Static boxes do not settle into the 0.20 m gap. Replay rules out median-history drift for this case; no GT was supplied to detection.

Commit 375ebf26 in /tmp/elfin-placement-prior-g1 generates private pickup-platform SDF visual and collision dimensions from selected scene config; TF and spawn now share size authority. Six behavioural tests pass, including launch argument generation; luggage_gazebo copy build passes. Initial test collection required sourcing ROS; initial launch test fixture lacked container TF and was corrected using the repository scene. No safety thresholds or perception values changed.

Previous support_capture01 is terminal (driver exit 1, acquisition-only, no pick/place). Current dedicated-domain processes include another worktree's master-pack capture; no new sim launched or foreign process terminated. Live repair validation remains pending. Earlier depth_lowview04 rejected a full route for link4/container collision before extra observation; timeout forwarding repair remains unverified live. F1-F3 and paired performance gates are incomplete; goal and CORE remain active.

## Pointers

- `docs/status/evidence/placement_prior/g1/support_capture01/support_root_cause.json`
- `docs/status/evidence/placement_prior/g1/support_capture01/support_geometry/case-00/inputs.npz`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- `/tmp/elfin-placement-prior-g1/src/luggage_gazebo/README.md`
- `375ebf26`
