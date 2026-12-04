# 2026-11-20 -- g8-snapshot-cache-claude

- status: open
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: regression
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- depends_on: G8-CACHE
- revision: 6ec2ab2a7f34e473020b7fcfa16d3bba2e07050f
- generation: 8
- plan_revision: c8e4fd15edc4ba14bd0cabba3e1a074139604e04
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-20 22:49 -- codex/gpt-6

Read-only EVAL g8: verify7494 frozen file hashes,268 installed tests,285 install checks and resource headroom; use new2GiB cache/frozen rgbd_lidar commands. Bounded unscored rehearsal then one coverage1 full cycle; fresh original3 only after product AND all capture PASS. Record actual readiness topic spans,LiDAR lineage,scene counts,timings,memory and disk. No source/config/test/threshold edits,extra views,scored retry or rewriting g7. Preserve failed bytes and zero residuals.

## Pointers

- `docs/plans/G8_SNAPSHOT_CACHE_ACCEPTANCE_20261120.md`
- `docs/status/evidence/g8_snapshot_cache_repair/20261120/commands.json`
- `docs/status/evidence/g8_snapshot_cache_repair/20261120/evaluator_contract.json`
- `docs/status/evidence/g8_snapshot_cache_repair/20261120/freeze/identity.json`
- `docs/status/evidence/g8_snapshot_cache_repair/20261120/REPORT.md`

## Open

- Read-only EVAL g8: verify7494 frozen file hashes,268 installed tests,285 install checks and resource headroom; use new2GiB cache/frozen rgbd_lidar commands. Bounded unscored rehearsal then one coverage1 full cycle; fresh original3 only after product AND all capture PASS. Record actual readiness topic spans,LiDAR lineage,scene counts,timings,memory and disk. No source/config/test/threshold edits,extra views,scored retry or rewriting g7. Preserve failed bytes and zero residuals.

## Claim -- test/claude -- 2026-11-20 22:51 -- claude-code/glm-5.3

- started_at: 2026-11-20T22:51:35+08:00
- claimed_generation: 8
- claimed_plan_revision: c8e4fd15edc4ba14bd0cabba3e1a074139604e04
- claimed_dependencies: G8-CACHE=1

## Result -- test/claude -- 2026-11-20 23:02 -- claude-code/glm-5.3

- outcome: blocked
- completed_at: 2026-11-20T23:02:10+08:00
- revision: 6ec2ab2a7f34e473020b7fcfa16d3bba2e07050f
- tests: CP1 268+285 pass; CP2 READY; admission gate PASSED (cache fix live-confirmed); failure window PASS zero reasons; coverage1 refused at observe MoveGroup TIMED_OUT -6 (10s budget, attempt 1/3, non-retryable by contract); original3 not_evaluated
- summary: g8 BLOCKED one stage past g7: 2GiB cache fix live-confirmed (admission gate passed, failure window PASS); new boundary = aperture-view MoveGroup planning TIMED_OUT at the 10s/attempt budget under the ULD-enclosing guard scene (g6 solved same goal on attempt 2 — marginal budget, not regression); TIMED_OUT correctly terminal; original3 not_evaluated zero samples; 2.3GiB preserved; 0 residuals; 7494 pre+post zero drift
- evidence: docs/status/evidence/g8_snapshot_cache_repair/20261120/claude_eval

## Reply -- reviews/codex -- 2026-11-20 23:20 -- codex/gpt-6

Archived g6/g8 CDR recheck: CameraInfo K/dimensions, requested camera pose
and IK seed are identical; IK replies choose different branches and are
forwarded unchanged to MoveGroup. Intrinsics drift is not supported. G8
joint4 coordinate difference is -454.318 degrees, but successful g6 also
requested joint6 -465.389 degrees: large winding alone does not prove timeout
causality. Qualify limit-aware equivalent representatives and full guarded
native routes before a source fix/new freeze; named joint vectors require
scene/tool/calibration identity and visibility qualification. No new live run
or evaluator dispatch from this review; g8 BLOCKED and later stages remain
unchanged. Reproducible evidence and bounded repair sequence:
`docs/status/evidence/g8_view_goal_review/20261120/REPORT.md` and `audit.json`.

