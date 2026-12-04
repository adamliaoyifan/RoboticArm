# 2026-11-18 -- Retire obsolete helpers and unused legacy wire clients

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: regression
- parent: ARCH-EVOLUTION-20261117
- subtask: HELPER-WIRE-RETIREMENT
- depends_on: none
- revision: 8ee7de47191c48ba25a67fced7f1d8ca2e9018df
- generation: 1
- plan_revision: 30a4695a0222a9597a5f874e2dc4954cb7fe5f76
- dispatch_ready: yes

## Post -- eng/codex -- 2026-11-18 00:16 -- codex/gpt-6

Scope and exact offline acceptance matrix: docs/plans/HELPER_WIRE_RETIREMENT_20261118.md. Preserve dirty state and shared install. Three helpers; conditional standalone CLI retirement; keep Gazebo drivers with direct/transitive users. No sim or motion.

## Pointers

- `docs/plans/HELPER_WIRE_RETIREMENT_20261118.md`

## Open

- Implement user-authorized D01/D02/D03 and retire only unused v1 tools after consumer double-check.

## Claim -- eng/codex -- 2026-11-18 00:17 -- codex/gpt-6

- started_at: 2026-11-18T00:17:16+08:00
- claimed_generation: 1
- claimed_plan_revision: 30a4695a0222a9597a5f874e2dc4954cb7fe5f76
- claimed_dependencies: none

## Result -- eng/codex -- 2026-11-18 00:36 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-18T00:36:43+08:00
- revision: 42d3dc984f36e1fa1f407260f348f8d71c9a39ed
- tests: 158 existing + 14 deployment/CLI + 24 installed cases passed; 261 install checks passed. Frame baseline: 50 cases pass, pre-existing F19 source pointer fails.
- summary: Scoped helper/client retirement passed; retained three consumed Gazebo drivers. Whole-chain runtime not evaluated; pre-existing frame inventory remains blocked.
- evidence: docs/status/reviews/HELPER_WIRE_RETIREMENT_20261118.md
- evidence: docs/status/evidence/helper_wire_retirement/20261118/summary.json
