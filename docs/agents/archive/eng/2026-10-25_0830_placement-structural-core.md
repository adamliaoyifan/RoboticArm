- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PLACEMENT-GRID-LAYOUT-20261023
- subtask: STRUCTURAL-CORE
- base_revision: 777924a1
- plan_revision: 33ba6745
- started_at: 2026-10-25T08:20:00+08:00
- completed_at: 2026-10-25T10:05:00+08:00

## Summary

User-bounded unit (2026-10-25 /goal): structural candidates + cheap
snug ranking + lazy grid fallback + same-input old/new offline
comparison; NO simulation. Delivered three ROS-free deterministic
modules (placement_support_index, placement_structural_candidates,
placement_snug_ranking) + the compare eval script, commit d1ba2e87 on
agent/eng/placement-structural-core from 777924a1. Core question
answered YES with numbers: at deployment 1cm the first ranked answer
drops from 6.6-7.1s (exhaustive) to 0.051-0.151s (45-139x); 2cm from
0.55s to 0.009-0.043s; structural hit rate 10/10 (fallback unneeded
for the first answer in these loads). Correctness all-oracle-pass:
evaluate_window is exactly the exhaustive chain per window (full-grid
identity test), structural feasible sets have zero false-legals, and a
FULL fallback traversal reproduces the exhaustive feasible ID set
exactly (completeness language only after full traversal; budget cuts
reported as budget_exhausted). 24 new tests + 49 baseline tests green,
zero regressions.

## Requirement

- Plan 33ba6745 S4/S5/S8 STRUCTURAL-CORE deliverables; user bounds:
  no simulation, offline comparison only, verify whether structural
  search reduces placement computation.

## Changed

- New: src/luggage_packing/luggage_packing/{placement_support_index,
  placement_structural_candidates, placement_snug_ranking}.py
- New tests: test_placement_{support_index,structural_candidates,
  snug_ranking}.py (24)
- New: scripts/g3/placement_structural_eval.py (compare subcommand)
- Commit d1ba2e87; clean tree. Solver untouched (new modules reuse its
  exported primitives).

## Verification

- 73 passed / 5 deselected (live) across new tests + solver/atlas/
  hull-gates baselines.
- compare: 10 cases (0.05/0.02/0.01 x 0/5/20 + equal-height A demo),
  all_oracles_pass=true; evidence compare/compare.json.

## Result

- pass -- deliverables and frozen oracles green; the "does structural
  search reduce placement computation" question is answered
  affirmatively with same-input evidence. Not included (by user
  bounds): simulation, ROS service/session wiring, formal P95 (these
  stay with STRUCTURAL-INTEGRATION).

## Pointers

- docs/status/evidence/occ_owner_b1/placement_structural_g3_20261024/
- docs/agents/discuss/2026-10-25_0820_placement-structural-core-g3.md
