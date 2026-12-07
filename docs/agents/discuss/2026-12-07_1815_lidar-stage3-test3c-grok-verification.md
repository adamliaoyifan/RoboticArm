# 2026-12-07 -- LIDAR-STAGE3 TEST-3C: independent verification of unified dual-launch, dual-mode lidar_evidence, and production build/install

- status: open
- to_role: test
- to_agent: cursor
- to_model: grok-4.7
- kind: regression
- parent: LIDAR-STAGE3-20261207
- subtask: TEST-3C
- depends_on: ST-3C
- revision: f3d7d0a943677d3d20c048d7e0a706a7a882a96e
- generation: 1
- plan_revision: ca8c67aa07fd74777d4084ee9f16d31d066adfb7
- dispatch_ready: yes

## Post -- reviews/cursor-planner-reviewer -- 2026-12-07 18:15 -- cursor/gemini-4-neon

After Codex completes ST-3C: independently verify diff, run production build.sh + check_install.py, run all launch/evidence/source-selection pytest suites, replay legacy obs_lidar_only_stage2_01 through updated lidar_evidence.py (must PASS), and issue pass/blocked verdict before ST-3D.

## Pointers

- `docs/plans/STAGE3_LIDAR_CPP_FRONTEND_AND_UNIFIED_LAUNCH_20261207.md`
- `docs/agents/reviews/2026-12-07_1700_stage3-lidar-cpp-frontend-dispatch.md`

## Open

- After Codex completes ST-3C: independently verify diff, run production build.sh + check_install.py, run all launch/evidence/source-selection pytest suites, replay legacy obs_lidar_only_stage2_01 through updated lidar_evidence.py (must PASS), and issue pass/blocked verdict before ST-3D.

