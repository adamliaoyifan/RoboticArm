# 2026-11-13 -- loading-startup-controller-rpc

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: STARTUP-RPC
- depends_on: S2-PREPICK
- revision: eec3d3e9
- generation: 1
- plan_revision: eec3d3e91d8db1fb7e1e84f0d77322adb998e50a
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-13 14:57 -- codex/gpt-6

Replace phantom graph-name controller readiness with actual typed response; real ROS absent/responding/unresponsive cases, capture, owned startup rehearsal.

## Pointers

- `docs/plans/LOADING_STARTUP_CONTROLLER_PROBE_20261113.md`

## Open

- Replace phantom graph-name controller readiness with actual typed response; real ROS absent/responding/unresponsive cases, capture, owned startup rehearsal.

## Claim -- eng/codex -- 2026-11-13 14:57 -- codex/gpt-6

- started_at: 2026-11-13T14:57:54+08:00
- claimed_generation: 1
- claimed_plan_revision: eec3d3e91d8db1fb7e1e84f0d77322adb998e50a
- claimed_dependencies: S2-PREPICK=1


## Reply -- eng/codex -- 2026-11-13 15:03 -- codex/gpt-6

Plan SHA256 d6cbfa247cccf9efefe5807f1ef8ebb29e4dfeffc22a5c21a8ceac34a942cd5b.
The launch success marker and startup_failed prefix remain. The old specific
plugin_urdf_not_received failure label is replaced by controller_manager_not_ready
plus an actual unavailable/response-timeout reason, because a missing manager
alone does not prove the vendor-plugin cause. The historical rehearsal reader
accepts both labels so archived logs remain readable. This is diagnostic naming,
not new startup retry or relaxed admission. Three actual generated service cases
pass; full focused suite42 passed/3skipped. Live readiness follows build/parity.
## Result -- eng/codex -- 2026-11-13 15:09 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-13T15:09:13+08:00
- revision: 372fc11d912c73b2c64ffbc460e3ceba85a31888
- tests: 42 focused tests pass/3skip including3 real ROS response cases; build07 PASS;194 installed checks PASS; readiness02 STARTUP_READY with actual response captured, teardown0/residuals empty.
- summary: Manager readiness now requires actual typed response; absent/unresponsive services distinguished; real startup rehearsal passes. Underlying RMW/vendor response loss remains unresolved; current full-model regression pending.
- evidence: docs/status/evidence/loading_tolerance_go/20261113/STARTUP_RPC_REPORT.md

