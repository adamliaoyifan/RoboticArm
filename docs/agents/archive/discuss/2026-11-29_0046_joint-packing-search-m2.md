# 2026-11-29 -- Joint packing search M2 phase-native partial witnesses

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: JOINT-PACKING-SEARCH-20261128
- subtask: M2
- depends_on: M1
- revision: 042ad8ed76fa27e363efd7d0a12a5aacdc62f95f
- generation: 1
- plan_revision: 335225247605376bf8f35e014ea786ac5aa95289
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-29 00:46 -- codex/gpt-6

Implement new read-only CheckOperationLocalPhaseV1 service using the existing native core, retain complete branches on later timeout, exact path identity and resumable explicit seed progress; retain old CDR and behavior. Add Python adapter with strict provenance and late/cancel rejection. Installed behavioral controls must pass for partial-success deadline with controlled clock, exact path identity including close contact and winding, seed progress, invalid identities and malformed responses; native phase and combined calls must agree on fixed geometric witnesses, preserve a legal partial branch and independently certify it. Record every attempt, no real-sleep timing test, no physical capacity claim.

## Pointers

- `docs/plans/JOINT_PACKING_SEARCH_20261128.md`

## Open

- Implement new read-only CheckOperationLocalPhaseV1 service using the existing native core, retain complete branches on later timeout, exact path identity and resumable explicit seed progress; retain old CDR and behavior. Add Python adapter with strict provenance and late/cancel rejection. Installed behavioral controls must pass for partial-success deadline with controlled clock, exact path identity including close contact and winding, seed progress, invalid identities and malformed responses; native phase and combined calls must agree on fixed geometric witnesses, preserve a legal partial branch and independently certify it. Record every attempt, no real-sleep timing test, no physical capacity claim.

## Claim -- eng/codex -- 2026-11-29 00:46 -- codex/gpt-6

- started_at: 2026-11-29T00:46:25+08:00
- claimed_generation: 1
- claimed_plan_revision: 335225247605376bf8f35e014ea786ac5aa95289
- claimed_dependencies: M1=1

## Result -- eng/codex -- 2026-11-29 00:57 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-29T00:57:26+08:00
- revision: a8b29e0ff3e4f4700683743cf572a1279a8a4f05
- tests: 309 installed checks; 88 offline controls; 2 phase-native and 8 legacy-native controls passed; RPC late capture controls passed
- summary: M2 phase-local partial witnesses certified natively; legacy wire retained
- evidence: docs/status/evidence/joint_packing_search/20261128/m2_native_02
- evidence: docs/status/evidence/joint_packing_search/20261128/m2_legacy_native_01
- evidence: docs/status/evidence/joint_packing_search/20261128/m2_failure_diagnosis.json

