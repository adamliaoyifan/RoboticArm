# 2026-11-29 -- Joint packing search M1 callable stages and typed state

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: JOINT-PACKING-SEARCH-20261128
- subtask: M1
- depends_on: M0
- revision: 281104a3e6e7eec25223ee1800fca86fa9a9f98a
- generation: 1
- plan_revision: 335225247605376bf8f35e014ea786ac5aa95289
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-29 00:29 -- codex/gpt-6

Scope and full M0-M7 constraints: docs/plans/JOINT_PACKING_SEARCH_20261128.md at 33522524. Worktree build/agent-worktrees/joint-packing-search-20261128. Preserve existing geometry/admission/scenes owners; extract local, align, carry, assembly, certification calls; retain current planner interface. Add typed immutable request/proposal/alternative/branch/work/result/incumbent records and six orientation IDs with horizontal operation subset. Required installed verification: run existing nine-file M0 regression with evidence installed_pytest.py (all executable cases pass, conditional skip explicitly counted); run planner_parity.py and require JSON exact equality to m1_parity_baseline.json for seven deterministic cases: success, failed carry alternative, local refusal, certificate refusal, late carry, identity mismatch, incumbent retained. Run real native test_complete_plan_uses_real_native_endpoints_connections_and_certificate once from installed binaries; require PLAN_READY, six legs, start/FK/digest/certificate checks and full native requests/responses. Same validator required, no exact random IK vector requirement. Preserve every failure and repair only demonstrated causes; one pass per control is concrete-case coverage, no success-rate claim. Default route remains legacy and no live movement is authorized by local witness alone.

## Pointers

- `docs/plans/JOINT_PACKING_SEARCH_20261128.md`
- `docs/status/evidence/joint_packing_search/20261128/m1_parity_baseline.json`

## Open

- Extract callable operation stages and immutable search records without changing legacy order, inputs, budgets or scoring.

## Claim -- eng/codex -- 2026-11-29 00:30 -- codex/gpt-6

- started_at: 2026-11-29T00:30:50+08:00
- claimed_generation: 1
- claimed_plan_revision: 335225247605376bf8f35e014ea786ac5aa95289
- claimed_dependencies: M0=1


## Evidence clarification -- eng/codex -- 2026-11-29 00:46

The original parity generator recreated ROS CDR and therefore changed padding bytes and derived identities between processes. Original mismatches remain in evidence. Capture exact baseline identity/candidate/endpoint fixtures once, replay identical trusted fixtures in both installs, and compare all inputs/calls/results without normalization: m1_parity_result.json records seven exact matches. This corrects the harness input condition, not the acceptance threshold. Initial context representation test also mixed identities from different snapshots; repaired the fixture only. m1_offline_01 preserves that failure.
## Result -- eng/codex -- 2026-11-29 00:46 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-29T00:46:05+08:00
- revision: 042ad8ed76fa27e363efd7d0a12a5aacdc62f95f
- tests: 169 passed, 1 skipped; 308 install checks; 7 exact frozen-input parity cases; 1 native full-plan positive
- summary: M1 callable stages and immutable records preserve legacy behavior
- evidence: docs/status/evidence/joint_packing_search/20261128/m1_offline_02
- evidence: docs/status/evidence/joint_packing_search/20261128/m1_parity_result.json
- evidence: docs/status/evidence/joint_packing_search/20261128/m1_native_01

