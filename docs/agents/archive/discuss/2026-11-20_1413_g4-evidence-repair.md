# 2026-11-20 -- g4-evidence-repair

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: PACKING-SEARCH-20261119
- subtask: EVIDENCE-REPAIR
- depends_on: none
- revision: d720dc1d6915896bad18ce8e1bc092336c605456
- generation: 1
- plan_revision: 9bacbb7a4b2118e5c3b7325384ddb97e6bfeaedf
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-20 14:13 -- codex/gpt-6

Implement frozen G4_EVIDENCE_REPAIR scope: semantic failure capture, source-proven replay identity repair, bounded observation/init audit; preserve recovery and safety; focused tests/build parity, no scored runs.

## Pointers

- `docs/plans/G4_EVIDENCE_REPAIR_20261120.md`

## Open

- Implement frozen G4_EVIDENCE_REPAIR scope: semantic failure capture, source-proven replay identity repair, bounded observation/init audit; preserve recovery and safety; focused tests/build parity, no scored runs.

## Claim -- eng/codex -- 2026-11-20 14:14 -- codex/gpt-6

- started_at: 2026-11-20T14:14:20+08:00
- claimed_generation: 1
- claimed_plan_revision: 9bacbb7a4b2118e5c3b7325384ddb97e6bfeaedf
- claimed_dependencies: none
## Result -- eng/codex -- 2026-11-20 14:31 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-20T14:31:45+08:00
- revision: a7aeff1dcbed9100d0b189ca65bd9eacc0ead04e
- tests: 103 installed tests;15 package build;283/283 install checks
- summary: Scoped semantic failure capture and opt-in observed-only qualification repaired; exact archive model identity verified already correct. Actual observed-map Prepare and live g4 remain not_evaluated; default init unchanged; no scored runs.
- evidence: docs/status/evidence/g4_evidence_repair/20261120/REPORT.md
