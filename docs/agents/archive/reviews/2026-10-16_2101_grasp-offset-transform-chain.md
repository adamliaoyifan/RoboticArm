# 2026-10-16 -- Placement collision to pick offset design clarification

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Design clarification only; no code changes or runtime execution. Select a joint placement/grasp candidate using an immutable measured OCC snapshot and private collision scene. Keep the desired box placement fixed while searching the box-relative TCP transform G = T_box_tcp; check the full EEF geometry, arm IK, attached payload insertion and unloaded withdrawal. A collision contact normal is a search hint, not a certified offset. Propagate the selected G to pick through T_world_tcp_pick = T_world_box_pick * G. After attachment, bind the measured G_actual and derive T_world_tcp_place = T_world_container * T_container_box_goal * G_actual. Payload attachment uses inverse(G_actual). Bind candidates to snapshot, object, robot/tool geometry and directed box-axis identity; revalidate against the current scene and actual start before execution. Nominal box priors are provisional and cannot certify an unseen actual grasp or full path. Explicitly retain acquisition-time TF for measured poses and scene identity for static goals. This note does not claim existing implementation or acceptance coverage.

## Pointers

- `docs/architecture/frame_contracts.md`
- `docs/architecture/eef_sensor_frames.md`
- `src/luggage_planning/luggage_planning/pick_frame_contracts.py`
- `src/luggage_planning/luggage_planning/place_tcp.py`
