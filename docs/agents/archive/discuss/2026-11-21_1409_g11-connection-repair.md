# 2026-11-21 -- g11-connection-repair

- status: open
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: PACKING-SEARCH-20261119
- subtask: G11-CONNECTION
- depends_on: none
- revision: 27517dbcbf7840125e798a97164033cfbf0ff915
- generation: 1
- plan_revision: 1bfe2622d0b442e939347756fd9e8f8326282bcb
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-21 14:09 -- codex/gpt-6

Measure full43 native connections, correct budget/cache attribution, instrument before bounded geometry-preserving repair, verify native controls/build/install, then freeze read-only EVAL g11.

## Pointers

- `docs/plans/G11_CONNECTION_REPAIR_20261121.md`

## Open

- Measure full43 native connections, correct budget/cache attribution, instrument before bounded geometry-preserving repair, verify native controls/build/install, then freeze read-only EVAL g11.

## Claim -- eng/codex -- 2026-11-21 14:09 -- codex/gpt-6

- started_at: 2026-11-21T14:09:13+08:00
- claimed_generation: 1
- claimed_plan_revision: 1bfe2622d0b442e939347756fd9e8f8326282bcb
- claimed_dependencies: none

## Result -- eng/codex -- 2026-11-21 14:27 -- codex/gpt-6

- outcome: blocked
- completed_at: 2026-11-21T14:27:37+08:00
- revision: 01c00dce84b528ef151710306be46e190b7833e6
- tests: 142 native controls retained; first30/43 and context27/43 valid; independent paths passed; optional smoothing disabled path length up to10.71x requires final-policy qualification
- summary: Superseded prospectively by G11-CONNECTION generation2: retain standard OMPL quality; final artifact not yet qualified. No scored samples.
- evidence: docs/status/evidence/g11_connection_repair/20261121/path_comparison.json

## Measurement correction -- 2026-11-21

Full ledger includes a separate real production Python-port service call in each fixture matrix. G1 native total is144, not preliminary142; G2 adds71, lineage215 within256. Both G1 matrices used18 actual calls each, not17. Prior Result and claimed plan remain unchanged. Canonical counts and raw port CDR pointers: docs/status/evidence/g11_connection_repair/20261121/native_call_ledger.json.
