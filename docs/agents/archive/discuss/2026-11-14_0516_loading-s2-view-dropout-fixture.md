# 2026-11-14 -- loading-s2-view-dropout-fixture

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: subtask
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-VIEW-DROPOUT-FIXTURE
- depends_on: S2-VIEW-INPUT-CAPTURE
- revision: a51115650bd543263e47bc79391234c29f19e5b1
- generation: 1
- plan_revision: a51115650bd543263e47bc79391234c29f19e5b1
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-11-14 05:16 -- codex/gpt-6

Implement explicit default-off simulated depth dropout and bounded exact input evidence,freeze model-bound config,account for configured recovery in diagnostic outer deadline;no generic perception/planner changes

## Pointers

- `docs/plans/LOADING_S2_VIEW_DROPOUT_FIXTURE_20261114.md`

## Open

- Implement explicit default-off simulated depth dropout and bounded exact input evidence,freeze model-bound config,account for configured recovery in diagnostic outer deadline;no generic perception/planner changes

## Claim -- eng/codex -- 2026-11-14 05:20 -- codex/gpt-6

- started_at: 2026-11-14T05:20:44+08:00
- claimed_generation: 1
- claimed_plan_revision: a51115650bd543263e47bc79391234c29f19e5b1
- claimed_dependencies: S2-VIEW-INPUT-CAPTURE=2

## Result -- eng/codex -- 2026-11-14 05:34 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-11-14T05:34:25+08:00
- revision: 4f814e1daf9b0611a982f9c660fe4f9b48af968d
- tests: source167,installed167,check_install237,build12,actual-run15 global/region replay parity
- summary: Default-off Gazebo depth dropout and exact selected before/after evidence implemented;finite source/installed conformance pass,no live recovery claim
- evidence: docs/status/evidence/loading_tolerance_go/20261114/VIEW_DROPOUT_FIXTURE_REPORT.md

