# 2026-12-03 -- Optimizer next-direction discussion

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read the final optimizer review summary and targeted current worktree sources.
This is analysis for user discussion: no optimizer change, solver run, build,
execution qualification, simulation, or new empirical performance claim.
Historical statistics below are attributed to the review, not independently
rerun here. No unrelated queued agent task was claimed.

## Verification

- Primary checkout is 6ec699e2; master is 5dd3b73a. Source inspection used
  build/agent-worktrees/joint-packing-baseline-20261128, not the old primary
  checkout. This was not an installed-artifact identity audit.
- Read summary sections 0, 3--7, 9--11 and existing optimizer skill/case notes.
- Current Drake constructor still uses index-uniform seed parameters, quintic
  interpolation, finite collision collocation and an optional contact-Jacobian
  derivative mode. That mode already exists; proposing its implementation anew
  would be redundant. It does not remove exact-mesh query cost or nonsmoothness.
- Current TrajOpt profile optimizes joint smoothing/collision costs; its call
  does not accept original per-span path-region constraints. Native final
  checks remain necessary; optimizer constraints need their own parity review.
- Native modes 0/1 time each anchor span independently, zeroing derivatives at
  those endpoints. Being an exact geometric anchor alone does not establish
  that a physical stop is required. Actual direction discontinuities can still
  require stops absent a separately validated geometric blend.
- Research driver adopts against original duration, not mode-0 baseline. Its
  net_cost_s is adopted-or-retained duration plus wall time, without subtraction.
  Summary glossary instead defines a candidate-minus-original difference but
  reverses its sign interpretation. Do not reinterpret all published aggregates
  using this inconsistent glossary; raw fields must determine each calculation.

## Judgment

Keep shortcut+TOTG as the measured reference. Review reports no net improvement
over that reference among 59 offline adopted candidates; these are repeated
configuration units, not 59 independent scenes or real executions.

First establish final-curve collision/constraint coverage, margin/model parity,
physical stop reasons and the source of the 1.172 duration dilation. Keep the
guard until an alternative controller interpolant independently passes limits.
Then test fixed-path retiming independently of geometric optimization; TOPPRA
is a bounded alternative, not a guaranteed faster replacement. Its path must
preserve validated geometry, and final interpolation still requires validation.

For geometric optimization, seed from the best certified shortcut result.
Repair actual seed-curve feasibility before changing solver limits. TrajOpt
local-span optimization is the smaller next experiment; Drake's global spline
requires a separate nonuniform-time/shape-preserving seed repair and interval
coverage gate. Do not force 10 ms optimization constraints merely to mimic the
native checker; retain the checker and measure adaptive refinement separately.

Use positive saving = baseline remaining motion minus (additional wall plus
candidate motion) at the same decision boundary. Include failed-attempt cost.
Do not overlap/double-charge common sunk work; asynchronous benefit requires
its own measured execution/snapshot contract. Keep view/carry/return workloads
separate and do not add observations after a fresh accepted top.

## Pointers

- docs/status/OPTIMIZER_REVIEW_SUMMARY_20261202.md
- docs/agents/eng/2026-12-02_1340_optimizer-message-review.md
- build/agent-worktrees/joint-packing-baseline-20261128/scripts/production/postprocess_budget_sweep.py
- build/agent-worktrees/joint-packing-baseline-20261128/src/luggage_planning/src/trajectory_postprocess_worker.cpp
- build/agent-worktrees/joint-packing-baseline-20261128/src/luggage_planning/luggage_planning/trajectory_postprocess/drake_backend.py
- build/agent-worktrees/joint-packing-baseline-20261128/src/luggage_planning/luggage_planning/trajectory_postprocess/trajopt_backend.py
- https://moveit.picknik.ai/humble/doc/examples/time_parameterization/time_parameterization_tutorial.html
- https://drake.mit.edu/doxygen_cxx/classdrake_1_1planning_1_1trajectory__optimization_1_1_kinematic_trajectory_optimization.html
- https://drake.mit.edu/doxygen_cxx/classdrake_1_1multibody_1_1_toppra.html
- https://osqp.org/docs/interfaces/solver_settings.html
