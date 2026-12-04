# 2026-11-20 -- g4-repair-acceptance-claude-g5

- status: open
- to_role: test
- to_agent: claude
- to_model: glm-5.3
- kind: regression
- parent: PACKING-SEARCH-20261119
- subtask: EVAL
- depends_on: EVIDENCE-REPAIR
- revision: 58888142eeea58c487655363dbb9fab49022b5e7
- generation: 5
- plan_revision: 58888142eeea58c487655363dbb9fab49022b5e7
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-20 14:43 -- codex/gpt-6

Read-only g5: verify7456 frozen inputs,103 installed tests and283 install checks; rehearsal; run frozen owner once: observed-only coverage1 full simulated cycle then only on PASS fresh original3. No extra views, edits, fallback or retries. Preserve failures/capture and timing, report product separately.

## Pointers

- `docs/plans/G4_EVIDENCE_ACCEPTANCE_20261120.md`
- `docs/status/evidence/g4_evidence_acceptance/20261120/commands.json`
- `docs/status/evidence/g4_evidence_acceptance/20261120/evaluator_contract.json`
- `docs/status/evidence/g4_evidence_acceptance/20261120/freeze/identity.json`

## Open

- Read-only g5: verify7456 frozen inputs,103 installed tests and283 install checks; rehearsal; run frozen owner once: observed-only coverage1 full simulated cycle then only on PASS fresh original3. No extra views, edits, fallback or retries. Preserve failures/capture and timing, report product separately.
## Claim -- test/claude -- 2026-11-20 14:45 -- claude-code/glm-5.3

- started_at: 2026-11-20T14:45:35+08:00
- claimed_generation: 5
- claimed_plan_revision: 58888142eeea58c487655363dbb9fab49022b5e7
- claimed_dependencies: EVIDENCE-REPAIR=1

## Result -- test/claude -- 2026-11-20 14:51 -- claude-code/glm-5.3

- outcome: blocked
- completed_at: 2026-11-20T14:51:11+08:00
- revision: 58888142eeea58c487655363dbb9fab49022b5e7
- tests: CP1 103/283/40 all pass; CP2 STARTUP_READY; coverage1 refused INSUFFICIENT_OBSERVATION:NO_OBSERVED_MAP (observation_insufficient, 0 boxes); original3 not_evaluated; capture repair engaged live with new window-short finding
- summary: g5 BLOCKED at coverage gate: CP0 7456/7456 pre+post; CP1 103/283/40 pass; CP2 READY. coverage1 observed-only cold start refused ~60s with NO_OBSERVED_MAP (observation_insufficient, 0 boxes) — live confirmation of the g3 observation-coverage prerequisite; policy verified (no declaration receipt, argv observed-only); original3 never launched (not_evaluated, gate held, no sample consumed). Capture repair engaged live: stage found (no T2_FAILURE_STAGE_MISSING) but pre/post windows content-short on all five topics (new bounded finding); owner BLOCKED CASE_CAPTURE_INCOMPLETE; 341MiB preserved; 0 residuals; no retry/fallback/edits
- evidence: docs/status/evidence/g4_evidence_acceptance/20261120/claude_eval

