# 2026-10-16 -- Exact insertion capture and native execution wait

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Progress, goal incomplete. c3b694f6 captures at most four INSERT scene/request/response CDR boundaries, including failed fractions; 69 capture/route tests and build passed. insert_capture_cycle01 produced a complete certified route with no collision rebuild and a full INSERT, so prior 55.6% failure was not reproduced. Transit duration 175.001096 s and outer wait 235.001096 s; native executor returned ExecuteTrajectory timeout while MoveIt logged SUCCEEDED at the end. Source confirms inner timed execution used fixed execute_timeout without trajectory duration; synchronous cancel return timing remains unmeasured. e610b911 shares duration validation between outer caller and native executor, adds duration to native result wait without changing trajectory, and adds an actual executor submission/wait regression. 38 focused execution/frame/handoff tests and planning/gazebo builds pass. Latest repair not yet live-tested. Own stack stopped, domain empty. Full F0-F3 and performance remain incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/insert_capture_cycle01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/insert_capture_cycle01/portal_boundaries/`
- `docs/status/evidence/placement_prior/g1/insert_capture_cycle01/launch.log`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
- Isolated commits `c3b694f6`, `e610b911`.
