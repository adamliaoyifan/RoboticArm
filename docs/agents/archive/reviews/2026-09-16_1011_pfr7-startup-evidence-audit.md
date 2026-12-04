# 2026-09-16 -- PF-R7 startup evidence audit

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Confirmed the recorded 9/10 baseline, 10/10 bounded-launch sample, stage
timings, and 27/109 behavioural test results; recomputation found one G10
probability error and a contradictory stop rule. Corrected the installed
plugin version to 0.7.20 and narrowed the established
mechanism to an incomplete parameter future; the lower-level request, reply,
or executor cause was not measured. Added measurement-before-inference as a
repository-wide principle. Paused G10 dispatch because its stop/restart rules
cannot complete the 18-case campaign after the one ordinary failure it permits.

## Risks

- The fixed-launch sample never exercised the watchdog abort or relaunch path;
  it demonstrates wiring and offline failure handling, not improved startup
  reliability.
- One failure in twenty launches is an observed sample rate, not a stable
  estimate of the underlying failure probability.
- The G10 plan's at-most-one-failure probability at `p=0.85` is 0.224, not
  0.16; it also lacks declared operating points for false acceptance and false
  rejection.
- The watchdog observes controller-manager absence but names every such event
  `plugin_urdf_not_received`; that classification needs log corroboration or a
  stage-level reason name.

## Pointers

- `AGENTS.md`
- `.cursor/rules/sim-lifecycle.mdc`
- `docs/status/evidence/platform_free_height/2026-09-16_startup_rehearsal/RESULT.md`
- `docs/agents/discuss/2026-09-16_0930_pf-r7-generation10-acceptance-redefinition.md`
- `src/luggage_gazebo/scripts/wait_controller_manager.py`
- `src/luggage_gazebo/test/test_startup_probe.py`
