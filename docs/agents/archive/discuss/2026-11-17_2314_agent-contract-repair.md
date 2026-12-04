# 2026-11-17 -- Repair 198 agent-document contract findings

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: regression
- parent: AGENT-CONTRACT-20261117
- subtask: REPAIR-198
- depends_on: none
- revision: 08e1d6aa7c9976b91f6f6b34775fb686e8dd395d
- generation: 1
- plan_revision: 52f2ee5547400bf1f50c05ddc88ac4a2f625d0af
- dispatch_ready: yes

## Post -- eng/codex -- 2026-11-17 23:14 -- codex/gpt-6

User explicitly requested implementation of the approved repair plan.
Acceptance and finite offline test matrix: `docs/plans/AGENT_CONTRACT_REPAIR_20261117.md`.
Preserve other workers' edits; original bytes and all 198 dispositions go under
`docs/status/evidence/agent_contract_repair/20261117/`. No product or sim changes.
## Claim -- eng/codex -- 2026-11-17 23:15 -- codex/gpt-6

- started_at: 2026-11-17T23:15:00+08:00
- claimed_generation: 1
- claimed_plan_revision: 52f2ee5547400bf1f50c05ddc88ac4a2f625d0af
- claimed_dependencies: none


## Schema correction -- eng/codex -- 2026-11-17 23:24 -- codex/gpt-6

Correct owner-created routing kind from subtask to regression: this user-assigned
contract regression repair was not dispatched by reviews. Scope, generation,
owner, plan revision and acceptance remain those claimed above. Initial global
check failure is retained in the evidence after_migration.log.
## Result -- eng/codex -- 2026-11-17 23:35 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-17T23:35:26+08:00
- revision: 8507ccaea9e427acd6772ced12e611601f7f091e
- tests: global contract 0 findings; 6 unittest methods; 11 judge controls; 3 lifecycle/freshness smoke gates pass; staged whitespace passes
- summary: Closed all 198 baseline findings; 54 explicitly unknown historical fields retained, no product acceptance claim.
- evidence: docs/status/reviews/AGENT_CONTRACT_REPAIR_20261117.md
- evidence: docs/status/evidence/agent_contract_repair/20261117/ledger.json
