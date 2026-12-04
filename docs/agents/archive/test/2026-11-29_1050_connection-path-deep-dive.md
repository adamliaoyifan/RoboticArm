# 2026-11-29 -- Carry connection implementation and raw timing deep dive

- role: test
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read-only user-requested deeper explanation. Re-read frozen8e implementation; decoded original1/5/10ms raw PlanSnapshotJointPathV2 and RefineSnapshotToolTargetV2 CDR with source hash/size validation. Carry connects lift-exit through outside/plane/inside joints to place-entry; four edges, guide repair restricted to interior. RRTConnect fallback after dense raw-joint interpolation check; full scene/constraints and postcheck retained.

10ms74 actual connection calls,50success24deadline,39pipeline invokes; native173.143s of which pipeline167.370s. Outer connection233.578s is broader than native. Correct previous attribution: apertureIK outer174.663s versus native19.123s, RPC record21.515s; native numericIK11.033s, scene build7.350s. Python/cache/accounting overhead needs further profiling before assigning a cause. No source change/live rerun.

Selected1ms carry has J1/J6 absolute travel17.799/16.823rad despite~0.6rad net endpoint deltas; confirms path detour explains some execution difference, no physical bottleneck claim. Original capacity goal remains paused.

## Pointers

- docs/status/evidence/physics_step_performance/20261129/CONNECTION_DETAILS.md
- docs/status/evidence/physics_step_performance/20261129/connection_deep_dive01.json
- docs/status/evidence/physics_step_performance/20261129/carry_joint_travel01.json
