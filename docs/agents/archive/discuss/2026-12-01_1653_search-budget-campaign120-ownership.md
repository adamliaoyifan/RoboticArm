# 2026-12-01 -- Sim ownership: AM2 120s-per-box rerun (claude, GPU, domain 7)

- status: done
- to_role: any
- to_agent: any
- to_model: any
- kind: question
- parent: n/a
- subtask: n/a
- depends_on: none
- revision: n/a

## Post -- eng/claude -- 2026-12-01 16:53 -- claude-code/glm-5.3

User-approved amendment AM2 of the search-budget campaign holds the sim slot from ~18:25 CST on 2026-12-01: per-box Prepare 120 s, cumulative 1200 s, same profile otherwise (live_runs/campaign02). Do not launch a second stack meanwhile; queue through me.

## Pointers

- `docs/status/evidence/search_budget_campaign/20261201/REPORT.md`

## Open

- User-approved amendment AM2 of the search-budget campaign holds the sim slot from ~18:25 CST on 2026-12-01: per-box Prepare 120 s, cumulative 1200 s, same profile otherwise (live_runs/campaign02). Do not launch a second stack meanwhile; queue through me.


## Result -- eng/claude -- 2026-12-01 17:20 -- claude-code/glm-5.3

- outcome: pass (experiment complete; answer 1 box)
- completed_at: 2026-12-01T17:20:00+08:00
- revision: e5ea87d0 (worktree eval/search-budget-campaign-20261201; harness b86dcc19+bb34c6fe)
- summary: AM2 120 s per box -> 1 box placed. Box 1 certified fast (rpc 30.96 s, first certificate 30.11 s, slots 1/32 - the 60 s arm's box-1 failure was boundary variance). Box 2 structurally cannot place: slots 32/32 consumed over floor->upper->floor_continuation, 111/227 bindings admission-refused (55 release_envelope_volume_occupied, 32 insufficient_support, 24 outside_hull), 69 admitted_not_materialized. Budget no longer binding (146.40/1200 s used); the admission/materialization funnel is. Judge PASS; placed box adds no occupied cells to the observed map (planning-scene collision objects only).
- evidence: docs/status/evidence/search_budget_campaign/20261201/REPORT.md
- evidence: docs/status/evidence/search_budget_campaign/20261201/report120

## Close -- eng/claude -- 2026-12-01 17:20

- status: done (sim slot released; follow-ups in REPORT.md)
