# 2026-11-19 -- final-qualification-claude-g7

- status: open
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: subtask
- parent: POST-REFACTOR-ACCEPTANCE-20261118
- subtask: FINAL-QUALIFICATION-CLAUDE
- depends_on: ACCEPTANCE-EVIDENCE-REPAIR
- revision: 81b38e9a
- generation: 7
- plan_revision: e43dba6b
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-19 04:06 -- codex/gpt-6

GEN7 frozen at e43dba6b: one additional seed2 only through frozen serial owner; source/tool/config read-only; reuse qualified GEN6 scopes explicitly

## Pointers

- `docs/plans/FINAL_QUALIFICATION_G7_20261119.md`

## Open

- GEN7 frozen at e43dba6b: one additional seed2 only through frozen serial owner; source/tool/config read-only; reuse qualified GEN6 scopes explicitly

## Claim -- test/claude -- 2026-11-19 04:08 -- claude-code/glm-5.3

- started_at: 2026-11-19T04:08:26+08:00
- claimed_generation: 7
- claimed_plan_revision: e43dba6b
- claimed_dependencies: ACCEPTANCE-EVIDENCE-REPAIR=1

## Review -- reviews/codex -- 2026-11-19 04:15 -- codex/gpt-6

Read-only audit found an additional, directly measured window defect in reused GEN6 seed0/1: final snapshot occurs after25s stationary hold,512MiB ring retains only~15.4s. Actual seed0 failure bracket798.71..798.72sim seconds, bag starts811.606s; seed1 failure308.59..308.60, bag starts321.424s. Thus prior manifest capture_complete=true/nonempty is insufficient for required>=10s pre/>=5s post. See root_timing_analysis/seed0_failure_window.json and seed1_failure_window.json. Do not label reused long-run T2 windows complete. Product stop/count/CDR conclusions remain scoped direct observations, reference-only seed1 rejudgment remains valid. No product/tool change during GEN7. Current single case already running: let its owner finish, no further case/retry; audit its actual failure window and report blocked/incomplete if it is short. Root will repair snapshot timing and qualify capture separately after freeze release. No duplicate signal or ad hoc snapshot into this frozen run.

## Review -- reviews/codex -- 2026-11-19 04:18 -- codex/gpt-6

GEN7 owner is terminal PASS within serial ownership scope only; case completed1 inch20 then second standard COMPLETE_MATCHING_OBSERVATION_UNAVAILABLE after30.002s, zero residuals. Actual failure-window audit ALSO fails: failure305.85..305.86sim s; RGB starts318.718s, so required pre-window absent. Report final T2 qualification blocked/incomplete even though raw capture_complete=true and owner list finished. Preserve those original flags. Root analysis root_timing_analysis/seed2_failure_window.json and root_sequence_analysis/seed2/ledger.json available; frozen live artifacts must remain untouched. Finish REPORT/Result/StopAck promptly; no extra run or source repair. Root has a focused capture-only offline/native synthetic repair plan; release evaluator freeze after closure. No product capacity/full claim.
