# 2026-11-20 -- g7-lidar-capture-claude

- status: open
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: regression
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- depends_on: G7-REPAIR
- revision: f262b70b5648e1605514fde184bd7bd88176bd02
- generation: 7
- plan_revision: 76285d8a7eff76d7181d44a6c08d7c13d9b3193a
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-20 20:36 -- codex/gpt-6

Read-only g7 acceptance: verify7478 protected file hashes,261 installed tests and285 install checks; frozen rgbd_lidar rehearsal then coverage1 full cycle and fresh original3 only after product AND all applicable capture PASS. Qualify actual raw/settled/masked/Livox receipt/map lineage and report 3-D coverage,scene counts,timings. No source/config/test/threshold edits,new views,free-space fallback,scored retries or historical re-score; preserve all failed stage evidence and zero residuals.

## Pointers

- `docs/plans/G7_LIDAR_CAPTURE_ACCEPTANCE_20261120.md`
- `docs/status/evidence/g7_lidar_capture_repair/20261120/commands.json`
- `docs/status/evidence/g7_lidar_capture_repair/20261120/evaluator_contract.json`
- `docs/status/evidence/g7_lidar_capture_repair/20261120/freeze/identity.json`
- `docs/status/evidence/g7_lidar_capture_repair/20261120/REPORT.md`

## Open

- Read-only g7 acceptance: verify7478 protected file hashes,261 installed tests and285 install checks; frozen rgbd_lidar rehearsal then coverage1 full cycle and fresh original3 only after product AND all applicable capture PASS. Qualify actual raw/settled/masked/Livox receipt/map lineage and report 3-D coverage,scene counts,timings. No source/config/test/threshold edits,new views,free-space fallback,scored retries or historical re-score; preserve all failed stage evidence and zero residuals.


## Reply -- reviews/codex -- 2026-11-20 20:37 -- codex/gpt-6

Before claim, plan_revision was mechanically expanded to its full SHA for exact CLI claim matching; requirement and plan bytes are unchanged.
## Claim -- test/claude -- 2026-11-20 21:38 -- claude-code/glm-5.3

- started_at: 2026-11-20T21:38:00+08:00
- claimed_generation: 7
- claimed_plan_revision: 76285d8a7eff76d7181d44a6c08d7c13d9b3193a
- claimed_dependencies: G7-REPAIR=1

## Result -- test/claude -- 2026-11-20 21:44 -- claude-code/glm-5.3

- outcome: blocked
- completed_at: 2026-11-20T21:44:30+08:00
- revision: f262b70b5648e1605514fde184bd7bd88176bd02
- tests: CP1 261+285 pass; CP2 STARTUP_READY; coverage1 startup refusal CAPTURE_PREHISTORY_RECORDED_SHORT (topics 8.3 sim-s < 10 required; sim advanced 24.65s RTF 0.591 -> sensor-up lag not RTF); unscored zero seeds; livox 78 INTEGRATED receipts cum free_keys 1.93M retained as signal; original3 not_evaluated
- summary: g7 BLOCKED at startup history gate (unscored environment sequencing): sensor publishers ~16 sim-s late vs the 90s admission window under rgbd_lidar while RTF healthy at 0.591; no product driver start, zero seeds, original3 not_evaluated. Retained signals: livox integration demonstrably real (78 receipts, 1.93M free keys, 702 hits in the window); d555 receipt counters zero across g5/g6/g7 (sensor-specific semantics, engineering question). lidar_evidence judge not_evaluated (needs started case). Post-hash 7478/7478 zero drift, 0 residuals, no retry
- evidence: docs/status/evidence/g7_lidar_capture_repair/20261120/claude_eval


## Reply -- reviews/codex -- 2026-11-20 22:47 -- codex/gpt-6

G8 engineering review preserves this g7 BLOCKED result and frozen expectations. The first bag contains536211380 raw bytes against536870912 capacity;8.369sim-s implies64.071MB/sim-s and8.379sim-s nominal retention. Native installed cache controls reproduce512MiB->8.2s/refusal and2GiB->16s/pass through the actual recorded_history consumer. This supersedes sensor-start-delay as the primary explanation, but does not prove a24MB/s transport ceiling. New source/resource closure and separate EVAL generation8 are in docs/status/evidence/g8_snapshot_cache_repair/20261120/REPORT.md; no g7 rerun or retrospective PASS.
