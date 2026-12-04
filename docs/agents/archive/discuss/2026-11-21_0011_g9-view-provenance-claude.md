# 2026-11-21 -- G9 view goal and observed provenance acceptance

- status: open
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: regression
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- depends_on: G9-VIEW,G9-QUALIFY
- revision: c91cef3b5238ae5052116fd3e163282c741eb622
- generation: 9
- plan_revision: 20845a6b8e6b9fa319e3da7f8e82e0931c71a282
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-21 00:11 -- codex/gpt-6

G9 new frozen read-only acceptance after engineering closure of G9-VIEW and G9-QUALIFY. Execute only the exact commands in docs/status/evidence/g9_view_repair/20261120/commands.json under docs/plans/G9_VIEW_GOAL_ACCEPTANCE_20261121.md at the assigned plan commit. CP0 verifies906 engineering artifact hashes and7504 protected files; CP1 requires306 installed passes (one explicit deselection) and286 install checks. Rehearsal precedes one campaign invocation: coverage1 full physical cycle; only product and applicable capture pass authorize fresh original3. No source/config/install/dependency/hash changes, build, extra view, native allowance change or scored retry. Engineering wrappers are diagnostic only; do not use for scoring. Preserve raw/selected winding, runtime identity, guard goal, IK/planning/executed travel, coherent observed source plus lifecycle, actual measured lidar map evidence and full native/per-stage timings. Historic g4-g8 verdicts stay unchanged; unique historic timeout cause, LiDAR benefit, capacity and deployment geometry are not pre-certified. Stop on first bounded failure, capture before teardown, then report dependent cases not_evaluated and zero residuals. File-based dispatch: read and claim with agent_start.sh, close using agent_complete.sh.

## Pointers

- `docs/plans/G9_VIEW_GOAL_ACCEPTANCE_20261121.md`
- `docs/status/evidence/g9_view_repair/20261120/commands.json`
- `docs/status/evidence/g9_view_repair/20261120/REPORT.md`

## Open

- Read-only G9: verify frozen identity and offline gates, rehearsal then coverage1 -> original3 only on complete product/capture pass; no edits or scored retries.
## Claim -- test/claude -- 2026-11-21 11:21 -- claude-code/glm-5.3

- started_at: 2026-11-21T11:21:37+08:00
- claimed_generation: 9
- claimed_plan_revision: 20845a6b8e6b9fa319e3da7f8e82e0931c71a282
- claimed_dependencies: G9-VIEW=1,G9-QUALIFY=1

## Result -- test/claude -- 2026-11-21 11:30 -- claude-code/glm-5.3

- outcome: blocked
- completed_at: 2026-11-21T11:30:45+08:00
- revision: c91cef3b5238ae5052116fd3e163282c741eb622
- tests: CP1 306+286 pass; CP2 READY; observe view passed 10.3s (winding repair live-verified); observation qualification passed; lidar_evidence PASS complete=true zero reasons (first full-chain pass); run capture_complete=true missing=[]; coverage1 prepare SEARCH_INCOMPLETE: 15/16 local checks DEADLINE at 2.01s with 5384-object scenes vs 2.0s budget (structural); original3 not_evaluated
- summary: g9 BLOCKED at prepare with three campaign firsts: both repairs live-verified (view winding 10.3s pass, qualification pass), official lidar_evidence full-chain PASS (487 livox+610 optical INTEGRATED, epoch1/rev36/obs484), run capture complete missing=[]. Map at prepare: 437k free cells, 3121 fully-free columns (g6: 1956). prepare refused after 138s: 16 local checks = 15 DEADLINE + 1 NO_PLACE; every DEADLINE carries a 5384-object conservative scene at exactly the 2.0s budget ceiling = structural budget-vs-scene-size (g6 same mechanism smaller scale). original3 not_evaluated; 4.5GiB preserved; 0 residuals; 7504 zero drift
- evidence: docs/status/evidence/g9_view_repair/20261120/claude_eval

