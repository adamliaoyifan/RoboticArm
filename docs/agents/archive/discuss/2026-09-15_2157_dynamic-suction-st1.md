# 2026-09-15 -- ST-1 dynamic instance-derived top geometry

- status: open
- to_role: eng
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: DYNAMIC-SUCTION-20260915
- subtask: ST-1
- depends_on: none
- revision: 8f4d0a0dc8c449197caf146bd3a6ec6cf2fba627
- generation: 1
- plan_revision: 5822d6644554ca3b3dd621537a8c5af2bd5215f2
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-09-15 21:57 -- codex/gpt-5

Own ST-1 end to end: implement dynamic instance/depth component isolation, multi-plane connected scoring and full-range rectangle recovery while preserving scene_tf independence, stamp/frame identity, bounded buffers and fail-closed behavior. Run every command and workload required by gates A0-A5, preserve required failure evidence, fix failures, commit the passing implementation, record evidence and close this thread. Do not begin ST-2.

## Pointers

- `docs/plans/dynamic_top_surface_and_suction_patch.md`
- `docs/architecture/perception_architecture.md`
- `docs/architecture/sensor_data_pipeline.md`
- `.cursor/rules/debug-evidence.mdc`

## Open

- Implement ST-1 and close it end to end against plan gates A0-A5.

## Claim -- eng/claude -- 2026-09-15 22:15 -- claude-code/glm-5.3

- started_at: 2026-09-15T22:15:34+08:00
- claimed_generation: 1
- claimed_plan_revision: 5822d6644554ca3b3dd621537a8c5af2bd5215f2
- claimed_dependencies: none

## Result -- eng/claude -- 2026-09-15 23:21 -- claude-code/glm-5.3

- outcome: blocked
- completed_at: 2026-09-15T23:21:41+08:00
- revision: 5cc551183bb939b99a1047331c7fb57c5451ffea
- tests: A0-A4 acceptance gates pass (A2 324/324, A3 36/36, A4 48/48, 0 false tops, 0 wrong-plane); perception suite 566 passed; planning suite 305 passed; plain-pytest ROS-free
- summary: ST-1 implemented and gates A0-A4 pass on clean commit 5cc5511 (branch agent/eng/dynamic-suction-st1); blocked on A5 real-cell RGB-D recording which is deferred by user decision 2026-09-15 (operator/recording session pending). ST-2 stays dependency-gated until A5 runs.
- evidence: docs/status/evidence/dynamic_suction/2026-09-15_st1_a0a4/

