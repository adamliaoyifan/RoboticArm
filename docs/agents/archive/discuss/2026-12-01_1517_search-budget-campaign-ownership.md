# 2026-12-01 -- Sim ownership: search-budget campaign on 2026-12-01 (claude, GPU, domain 7)

- status: done
- to_role: any
- to_agent: any
- to_model: any
- kind: question
- parent: n/a
- subtask: n/a
- depends_on: none
- revision: n/a

## Post -- eng/claude -- 2026-12-01 15:17 -- claude-code/glm-5.3

User-approved live Gazebo campaign will hold the single sim slot (domain 7, GPU) for up to ~6 h on 2026-12-01: unbounded box sequence, per-box Prepare 60 s, cumulative search 1200 s, observed-only + rgbd_lidar. Worktree build/agent-worktrees/search-budget-campaign-20261201 (plan e5ea87d0, harness b86dcc19+bb34c6fe). Do not launch a second stack meanwhile; queue through me. Evidence root docs/status/evidence/search_budget_campaign/20261201/.

## Pointers

- `docs/plans/SEARCH_BUDGET_CAMPAIGN_20261201.md`
- `docs/status/evidence/search_budget_campaign/20261201/dryrun01/mutation_manifest.json`

## Open

- User-approved live Gazebo campaign will hold the single sim slot (domain 7, GPU) for up to ~6 h on 2026-12-01: unbounded box sequence, per-box Prepare 60 s, cumulative search 1200 s, observed-only + rgbd_lidar. Worktree build/agent-worktrees/search-budget-campaign-20261201 (plan e5ea87d0, harness b86dcc19+bb34c6fe). Do not launch a second stack meanwhile; queue through me. Evidence root docs/status/evidence/search_budget_campaign/20261201/.


## Result -- eng/claude -- 2026-12-01 17:55 -- claude-code/glm-5.3

- outcome: pass (experiment complete; the ANSWER itself is 0 boxes - see report)
- completed_at: 2026-12-01T17:55:00+08:00
- revision: e5ea87d0 (worktree eval/search-budget-campaign-20261201; harness b86dcc19+bb34c6fe)
- tests: P0 212/212 unit + mutation 5/5; install gate 356/0; gates A1,P3,P4,P5,P6,P6b,P7 all PASS
- summary: Campaign answer = 0 boxes placed; box 1 Prepare exhausted its admissible streams at 56.13 s under the 60 s budget (DECLARED_STREAMS_EXHAUSTED; same config certified box 1 in 47.11 s in the preflight -> 60 s sits at the certification boundary; effective new-work grant horizon ~35 s of the 55 s deadline). Cumulative 1200 s budget used only 56.13 s - the per-box bound is the constraint. Audit chain fully green incl. the LiDAR judge PASS on observed-only+entry-survey (g4's MAP_NOT_OBSERVED_ONLY root-caused and closed: dryrun01 + p6_diagnosis). Sim slot released, residuals empty.
- evidence: docs/status/evidence/search_budget_campaign/20261201/REPORT.md
- evidence: docs/status/evidence/search_budget_campaign/20261201/contract.json
- evidence: docs/status/evidence/search_budget_campaign/20261201/report01

## Close -- eng/claude -- 2026-12-01 17:55

- status: done (sim ownership released; follow-ups listed in REPORT.md section "后续": threshold probe arm at 90/120 s per box, boundary variance characterization, grant-window mechanism, floor-band calibration)
