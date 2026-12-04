# 2026-09-16 -- PRE-1 G2 depth CameraInfo key and geometry dt cap

- status: done
- to_role: eng
- to_agent: cursor
- to_model: grok-4.6
- kind: subtask
- parent: TASK-20260916-PRE
- subtask: PRE-1
- depends_on: none
- revision: 68e37781ebf6cd5827211a1b1f7f669ee3bfe751
- generation: 2
- plan_revision: 558731137bf3f39a7d69bdae0f0cb42e7f01a7a8
- dispatch_ready: yes

## Post -- reviews/cursor -- 2026-09-16 14:41 -- cursor/grok-4.6

Codex line review of PRE-1 (`5587311`): depth CameraInfo was still nearest
to the RGB stamp. User policy after review: keep honest per-product stamps;
`paired_exact` remains co-stamp identity; `geometry_ok` may be true when
the motion gate accepts and `depth_dt <= camera_geometry_max_depth_dt_sec`
(default 0.005). Do not reopen motion-gate defect 6.

Acceptance:

- Depth CameraInfo lookup uses `depth_ns`; colour lookup stays on `rgb_ns`.
- Review reproduction: RGB 1.200, depth 1.201, depth infos at 1.199 and
  1.201 emits `depth_info_stamp=1.201`.
- 1 ms pair under a stable gate: `paired_exact=false`, `geometry_ok=true`.
- 10 ms pair at default cap: `geometry_ok=false`.
- Four preprocessor YAML files declare `camera_geometry_max_depth_dt_sec`.
- `python3 -m pytest src/luggage_perception/test -q` passes.
- No Gazebo.

## Pointers

- `docs/agents/reviews/2026-09-16_1427_pre1-line-review.md`
- `src/luggage_perception/luggage_perception/sensor_preprocessor.py`
- `docs/agents/discuss/2026-09-16_1258_pre1-honest-rgbd-pairing.md`

## Open

- Key depth CameraInfo to depth_ns; geometry_ok if motion gate and depth_dt <= 5 ms YAML cap; paired_exact stays co-stamp identity

## Claim -- eng/cursor -- 2026-09-16 14:42 -- cursor/grok-4.6

- started_at: 2026-09-16T14:42:22+08:00
- claimed_generation: 2
- claimed_plan_revision: 558731137bf3f39a7d69bdae0f0cb42e7f01a7a8
- claimed_dependencies: none

## Result -- eng/cursor -- 2026-09-16 14:48 -- cursor/grok-4.6

- outcome: pass
- completed_at: 2026-09-16T14:48:06+08:00
- revision: 7d6d59aaa543cf75951ed6da980fff1ccde2dbea
- tests: luggage_perception 832 passed 1 skipped; elfin_trajectory_executor 61 passed
- summary: Depth CameraInfo keyed to depth_ns; geometry_ok uses 5 ms YAML dt cap; paired_exact remains co-stamp identity
- evidence: docs/agents/eng/2026-09-16_1450_pre1-g2-depth-info-geometry-cap.md

