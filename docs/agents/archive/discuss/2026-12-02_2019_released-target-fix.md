# 2026-12-02 -- released-target-fix

- status: done
- to_role: eng
- to_agent: codex
- to_model: gpt-6
- kind: regression
- parent: CANONICAL-GEOMETRY-20261202
- subtask: RELEASE-TARGET
- depends_on: none
- revision: 9fe2faf8
- generation: 1
- plan_revision: user-approved-released-target-fix
- dispatch_ready: yes

## Post -- reviews/codex -- 2026-12-02 20:19 -- codex/gpt-6

Fix demonstrated nominal-versus-derived released target comparison; replay original operands, preserve collision gates, installed positive/negative controls; no live retry in this scoped repair.

## Pointers

- `docs/status/evidence/released_target_fix/20261202/probe.json`

## Open

- Fix demonstrated nominal-versus-derived released target comparison; replay original operands, preserve collision gates, installed positive/negative controls; no live retry in this scoped repair.

## Claim -- eng/codex -- 2026-12-02 20:20 -- codex/gpt-6

- started_at: 2026-12-02T20:20:09+08:00
- claimed_generation: 1
- claimed_plan_revision: user-approved-released-target-fix
- claimed_dependencies: none

## Result -- eng/codex -- 2026-12-02 20:23 -- codex/gpt-6

- outcome: pass
- completed_at: 2026-12-02T20:23:55+08:00
- revision: c7b411005b5e325796a79bb0e5e6ad16dddeceb5
- tests: 728 installed tests incl native suffix;367 installation checks;recorded boundary positive and three negatives
- summary: Nominal slot compared to derived release target caused failure; dual identity contract repaired with unchanged tolerances; no live replay claim.
- evidence: docs/status/evidence/released_target_fix/20261202/recorded_boundary_controls.json
- evidence: build/agent-worktrees/canonical-phase-geometry-20261202/docs/status/RELEASED_TARGET_FIX_20261202.md

