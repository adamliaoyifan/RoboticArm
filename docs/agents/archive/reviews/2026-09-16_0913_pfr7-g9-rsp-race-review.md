# 2026-09-16 -- PF-R7 G9 RSP race review

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

G9 correctly stopped without scoring or restart, but `robot_spawn_missing` was
caused by a gate-domain race rather than a broken stock launch edge. The eval
probe completed its own RSP read at 2.55 s and started the 2 s spawn deadline;
the launch helper controlling `OnProcessExit` was still blocked in a separate
`ros2 param get` with a 5 s per-call timeout. Teardown SIGINT killed the helper
and only then caused the unconditional exit handler to emit the spawn marker.
G9 remains blocked and must not be rerun.

## Acceptance

- A future replacement uses the launch helper's successful completion as the
  sole authoritative stage-1 transition and anchors the spawn deadline there.
- It removes concurrent CLI parameter polling from the critical path,
  preferably using one persistent `rclpy` async parameter client with bounded
  attempts and total deadline.
- Stock `OnProcessExit(target_action=...)` continues to perform target
  matching, while return-code handling schedules S20 only on zero and shuts
  down on helper failure; no `event.action is target` matcher returns.
- Offline tests cover a call lasting beyond the former 2 s cross-probe window,
  nonzero and SIGINT exits, ordered markers, and exactly-once S20 scheduling.
- The plugin remains the sole controller-manager owner; all frozen workload
  and product thresholds remain unchanged.

## Risks

- Merely increasing the 2 s spawn threshold would hide the race and retain two
  disagreeing stage-1 authorities.
- Unconditional `OnProcessExit` actions can emit a misleading spawn marker on
  teardown even though launch is already shutting down.
- This review does not authorize another live launch or dispatch a higher
  generation.

## Pointers

- `docs/agents/discuss/2026-09-15_2210_pf-r7-generation9-robot-spawn-wiring.md`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g9/rev_3b0189e2eaf75cc9e4d32498195998c977fcb224/live/verdict.json`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g9/rev_3b0189e2eaf75cc9e4d32498195998c977fcb224/live/startup/attempt_1/ready.json`
- `3b0189e2eaf75cc9e4d32498195998c977fcb224`
