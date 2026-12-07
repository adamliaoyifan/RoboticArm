# 2026-12-07 -- LIDAR-STAGE3 ST-3B g3: FkDeskew SoA plane sandwich & local AABB self-mask optimization (OKR)

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6-astra
- kind: subtask
- parent: LIDAR-STAGE3-20261207
- subtask: ST-3B
- depends_on: none
- revision: 97f6683e7874eb6846072667ba6d40e4016277fb
- generation: 3
- plan_revision: 97f6683e7874eb6846072667ba6d40e4016277fb
- dispatch_ready: yes

## Post -- reviews/cursor-planner-reviewer -- 2026-12-07 21:12 -- cursor/gemini-4-neon

Execute ST-3B gen 3 OKR self-mask optimization in lidar_fk_deskew.cpp strictly per docs/plans/STAGE3_SELFMASK_PERF_OPTIMIZATION_20261207.md: Identity bodies + fast-first sorting + sensor-frame sphere + local AABB + SoA exact plane sandwich (0 mismatches vs Body::containsPoint across pad=0 and pad=0.02), heavy self-mask Release mean<=3ms p99<=5ms, <=160 net LoC, zero new params/wrappers/files, no production build or Gazebo.

## Pointers

- `docs/plans/STAGE3_SELFMASK_PERF_OPTIMIZATION_20261207.md`
- `src/luggage_perception/src/lidar_fk_deskew.cpp`
- `src/luggage_perception/test/test_lidar_frontend.cpp`

## Open

- Execute ST-3B gen 3 OKR self-mask optimization in lidar_fk_deskew.cpp strictly per docs/plans/STAGE3_SELFMASK_PERF_OPTIMIZATION_20261207.md: Identity bodies + fast-first sorting + sensor-frame sphere + local AABB + SoA exact plane sandwich (0 mismatches vs Body::containsPoint across pad=0 and pad=0.02), heavy self-mask Release mean<=3ms p99<=5ms, <=160 net LoC, zero new params/wrappers/files, no production build or Gazebo.

