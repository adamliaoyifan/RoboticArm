# 2026-09-14 -- SIM-R1-2 ROS-free exploration policy and coordinator

- role: eng
- agent: claude
- model: glm-5.3
- cli: claude
- status: done
- parent: SIM-R1-20260904
- subtask: SIM-R1-2
- base_revision: 88ae2db
- plan_revision: 88ae2db
- started_at: 2026-09-14T09:30:00+08:00
- completed_at: 2026-09-14T10:35:00+08:00

## Summary

Implemented the SIM-R1-2 policy/coordinator boundary on branch
`agent/eng/sim-r1-2-g1` (base `88ae2db`, result `3dca6f9`): an allowlist
policy registry with fail-closed selection, `HeuristicNbvPolicy` adapting
the existing corridor view generator plus interior-view scorer to the
SIM-R1-1 contracts, and `ExplorationCoordinator` with one policy-independent
14-gate validation path, deterministic tie-breaking, session accounting,
distinct termination reason codes, correlated view integration, and T0/T1/T2
evidence capture. The pure corridor generator moved to
`corridor_candidate_views` (re-exported by `geometry_view_generator` for
existing callers) so production modules import without ROS. A test-only
deterministic model double proves replaceability; it is not installed and
cannot be selected from any production registry.

## Pointers

- `docs/agents/discuss/2026-09-14_0917_sim-r1-2-glm53-parallel-planning.md`
- `docs/status/evidence/sim_r1/2026-09-14_0930_sim-r1-2/r2/summary.md`
- `src/luggage_planning/luggage_planning/exploration_policy.py`
- `src/luggage_planning/luggage_planning/exploration_coordinator.py`
- `src/luggage_planning/luggage_planning/corridor_candidate_views.py`

## Requirement

- Implement SIM-R1-2 as a ROS-free exploration policy/coordinator unit with
  bounded validation, evidence capture, and no online model dependency.

## Result

- pass; committed as `3dca6f9` with focused evidence under
  `docs/status/evidence/sim_r1/2026-09-14_0930_sim-r1-2/r2/`.

## Open

- (none for this unit; SIM-R1-3 depth/map integration is next and remains
  gated on external TCIG-2; final SIM-R1 integration still requires real
  perception evidence per the PF-R10 waiver boundary)
