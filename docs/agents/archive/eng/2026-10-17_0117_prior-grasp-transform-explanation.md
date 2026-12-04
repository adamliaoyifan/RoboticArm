# 2026-10-17 -- Prior collision and grasp transform design clarification

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Answered the coordinate-chain design question; no product code or runtime changed. Proposed a read-only snapshot consumer which searches paired box placement and box-relative grasp transforms. For T_A_B mapping B into A, G=T_box_tcp; pick target is T_world_box_pick G and place target is T_world_container T_container_box_goal G. Search checks complete tool/robot/payload geometry, insertion and unloaded withdrawal, then actual pickup reachability. Predicted box dimensions and seal regions are hypotheses until measured; final planning uses measured attachment G_actual=inverse(T_world_box_attach) T_world_tcp_attach and a current validated scene. A world-space displacement at place must be rotated into box coordinates before reuse at pick. An endpoint collision pass alone does not certify the whole trajectory. Outputs bind candidate/object, directed box axes, snapshot/calibration/model identity, and grasp transform; this is a design explanation, not an acceptance result.

## Pointers

- `docs/architecture/frame_contracts.md`
- `docs/architecture/eef_sensor_frames.md`
- `src/luggage_description/luggage_description/frame_transforms.py`
- `src/luggage_planning/luggage_planning/typed_driver_adapter.py`
