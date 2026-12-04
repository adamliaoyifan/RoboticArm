# 2026-11-29 -- Joint packing search M3 request-local sharing

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: JOINT-PACKING-SEARCH-20261128
- subtask: M3
- depends_on: M2
- revision: a8b29e0ff3e4f4700683743cf572a1279a8a4f05
- generation: 1
- plan_revision: 335225247605376bf8f35e014ea786ac5aa95289
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-29 00:57 -- codex/gpt-6

Implement SearchSession sole owner with exact witness and attempt keys, valid-reference sharing and concurrent duplicate coalescing, scoped refusals, seed progress, invalidation, bounded 256 MiB memory and pinned certified dependencies. Wrap phase and geometric connection ports without renaming raw RPC provenance; retain serial candidate schedule for shared mode. Behavioral tests use controlled clock: each unique exact check once, identical running callers merge, changed phase/payload/ACM/map/start/tool/verification inputs produce zero stale hits, timeout remains incomplete, new seed or allocated budget enables new attempt, late/cancel/end invalidates, memory exhaustion never means infeasible and never drops incumbent. Native installed multi-placement positive must share PICK and a legal connection and still independently certify the full plan. All attempts and failure artifacts preserved; no capacity claim.

## Pointers

- `docs/plans/JOINT_PACKING_SEARCH_20261128.md`

## Open

- Implement SearchSession sole owner with exact witness and attempt keys, valid-reference sharing and concurrent duplicate coalescing, scoped refusals, seed progress, invalidation, bounded 256 MiB memory and pinned certified dependencies. Wrap phase and geometric connection ports without renaming raw RPC provenance; retain serial candidate schedule for shared mode. Behavioral tests use controlled clock: each unique exact check once, identical running callers merge, changed phase/payload/ACM/map/start/tool/verification inputs produce zero stale hits, timeout remains incomplete, new seed or allocated budget enables new attempt, late/cancel/end invalidates, memory exhaustion never means infeasible and never drops incumbent. Native installed multi-placement positive must share PICK and a legal connection and still independently certify the full plan. All attempts and failure artifacts preserved; no capacity claim.

## Claim -- eng/codex -- 2026-11-29 00:57 -- codex/gpt-6

- started_at: 2026-11-29T00:57:49+08:00
- claimed_generation: 1
- claimed_plan_revision: 335225247605376bf8f35e014ea786ac5aa95289
- claimed_dependencies: M2=1

## Result -- eng/codex -- 2026-11-29 01:15 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-29T01:15:14+08:00
- revision: e98a3b53ddb84609fe55acbe595b29ecf9e26ce8
- tests: 104 installed offline controls; 313 install checks; 7 legacy parity cases; native two-placement full certificates with 2 saved RPCs
- summary: M3 request-local sharing and memory/invalidation controls verified
- evidence: docs/status/evidence/joint_packing_search/20261128/m3_offline_02
- evidence: docs/status/evidence/joint_packing_search/20261128/m3_native_02
- evidence: docs/status/evidence/joint_packing_search/20261128/m3_parity_result.json

