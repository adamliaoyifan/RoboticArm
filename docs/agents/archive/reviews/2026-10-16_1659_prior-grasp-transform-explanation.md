# 2026-10-16 -- Prior grasp offset transform chain

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Clarified design only; no code changes, services or motion. Fix the desired box placement P=T_container_box and choose a measured feasible grasp G=T_box_tcp. Screen the entire rigid tool and payload at P*G in a private immutable scene, including entry/retreat candidates; final whole-arm trajectory certification remains required. Before pick, use T_world_box_pick*G. After attachment, use actual admitted G to regenerate T_world_container*P*G; never transfer a container-axis delta directly into world pickup coordinates. Jointly screen slot/grasp pairs, preserve directed box axes and observation identity, and reject unavailable suction patches. A template prior needs nominal dimensions and explicit grasp hypotheses; execution needs measured box pose, geometry and validated contact candidates. OCC alone is insufficient for full tool collision geometry. These are coordinate/ownership decisions, not evidence of end-to-end success or performance gains.

## Pointers

- docs/architecture/frame_contracts.md
- docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md
- /tmp/elfin-placement-prior-g1/docs/architecture/placement_prior.md
- /tmp/elfin-placement-prior-g1/src/luggage_planning/luggage_planning/placement_prior_pick.py
