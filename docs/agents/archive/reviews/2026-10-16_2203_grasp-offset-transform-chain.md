# 2026-10-16 -- Grasp offset and placement transform chain

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Design clarification only; no product code changed or runtime launched. Preserve the box placement target and select a box-relative rigid grasp transform G = T_box_tcp. Evaluate candidate tool poses at the target and along insertion/withdrawal using a private scene built from a revision-bound read-only snapshot. Include the complete tool collision geometry, payload, robot IK configurations and path checks; an endpoint check alone is insufficient. Candidate offsets must remain within measured sealable suction patches and be feasible at pickup as well as placement. A nominal-box prior is provisional until measured geometry and pickup pose arrive.

Use T_world_tcp_pick = T_world_box_pick * G and T_world_tcp_place = T_world_container * T_container_box_goal * G. Convert the explicit TCP target to any solver-required link with its calibrated fixed transform. After attachment, bind the measured/authoritative attachment transform and revalidate; do not preserve a nominal G by assumption. The worker writes neither OCC nor the shared planning scene and cannot authorize execution. No experimental feasibility or speed claim is made by this clarification.

## Pointers

- `docs/architecture/frame_contracts.md`
- `docs/architecture/eef_sensor_frames.md`
- `src/luggage_planning/luggage_planning/suction_candidate_waypoints.py`
- `src/luggage_planning/luggage_planning/attachment_frame_adapters.py`
- `docs/plans/placement_prior_g1.md`
