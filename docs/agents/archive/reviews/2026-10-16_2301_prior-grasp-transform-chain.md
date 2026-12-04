# 2026-10-16 -- Prior collision screening and grasp transform chain

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Design clarification only; no code changes or runtime launches. A read-only prior worker should jointly select a box placement target and a box-relative suction contact transform. Screen complete EEF geometry, robot IK branches, payload and approach/release/withdrawal paths in a private scene snapshot; a collision-free endpoint alone is insufficient. OCC supplies measured occupancy but does not replace full robot/environment collision geometry. Cache candidates with snapshot/model/calibration identity, not executable authority.

With T_A_B mapping B into A, propagate grasp G=T_box_tcp into pick as T_world_box_pick*G and place as T_world_container*T_container_box_goal*G. Express offsets in directed box axes, preserving tool orientation and box symmetry representatives. Bind the suggested contact to measured sealable surface before pick. After attachment freeze measured T_tcp_box, then derive place TCP using its inverse and revalidate against current state/scene. A nominal box allows provisional candidates only; actual dimensions/contact feasibility can invalidate them. Prior work must not mutate shared OCC or planning scene.

## Pointers

- `docs/architecture/frame_contracts.md`
- `docs/architecture/eef_sensor_frames.md`
- `src/luggage_planning/luggage_planning/pick_frame_contracts.py`
- `src/luggage_planning/luggage_planning/place_targets.py`
- `src/luggage_planning/luggage_planning/attachment_provider.py`
