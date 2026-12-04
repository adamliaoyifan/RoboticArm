# 2026-09-16 -- Structural review S1-S10 rollup

- role: reviews
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Findings-only walk of first-party structure against `AGENTS.md` and architecture rules is complete. Tracked exceptions still stand. Highest-leverage new deviations: latest-TF in `semantic_segmenter_node`, ROS messages in `rgbd_codec.py` and mapper viz, god-nodes (`luggage_detector_node`, catkin `orchestrator_node`, rospy `cargo_exploration_planner_node`), AABB corridor vs hull, and watchdog reason over-specificity. No product code was changed and no eng row was dispatched.

## Acceptance

- S1 through S10 each have a reviews note.
- Parent thread lists every slice reply.
- Product tree untouched by this program.

## Pointers

- `docs/agents/discuss/2026-09-16_1032_struct-review.md`
- `docs/agents/reviews/2026-09-16_1033_struct-review-s1.md`
- `docs/agents/reviews/2026-09-16_1034_struct-review-s2.md`
- `docs/agents/reviews/2026-09-16_1035_struct-review-s3.md`
- `docs/agents/reviews/2026-09-16_1036_struct-review-s4.md`
- `docs/agents/reviews/2026-09-16_1037_struct-review-s5.md`
- `docs/agents/reviews/2026-09-16_1038_struct-review-s6.md`
- `docs/agents/reviews/2026-09-16_1039_struct-review-s7.md`
- `docs/agents/reviews/2026-09-16_1040_struct-review-s8.md`
- `docs/agents/reviews/2026-09-16_1041_struct-review-s9.md`
- `docs/agents/reviews/2026-09-16_1042_struct-review-s10.md`
- `docs/architecture/README.md`
