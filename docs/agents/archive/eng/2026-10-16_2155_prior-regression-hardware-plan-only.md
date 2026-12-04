# 2026-10-16 -- Focused regression and hardware plan-only launch preparation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Progress toward F0/F2. At f487c682, 328 tests plus 79 subtests passed across prior, pick, attachment, execution and route contracts; another 32 typed-boundary/hardware/selector tests passed. Added hardware launch plan_only mode: disable CPS include, disable MoveIt trajectory execution, use vacuum stub (transport evidence only, never a measured physical grasp). Humble keeps scalar OMPL plugin config; Jazzy overlays array config. Four actual launch-callback/condition behavior cases cover both execution modes and both distro configs; existing nine launch regressions also pass. Built planning and the repository hardware executor package into isolated install solely to satisfy launch description dependencies. Installed hardware launch --show-args now succeeds; no nodes, robot connections, simulation or motion started. Commit 380f7819. Combined regression manifest/result under f0_regression01 ties exact command and clean revision. F2 real ROS boundary exercise, final F0 requirement coverage audit, F1/F3 and performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/f0_regression01/manifest.json`
- `docs/status/evidence/placement_prior/g1/f0_regression01/combined.log`
- `docs/status/evidence/placement_prior/g1/f0_regression01/hardware-launch-args-installed.txt`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- Isolated commit `380f7819`.
