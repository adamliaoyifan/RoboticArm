# 2026-09-15 -- PF-R7 G9 live stopped at robot_spawn_missing

- role: test
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: PFH-REMEDIATION-20260904
- subtask: PF-R7
- revision: 3b0189e2eaf75cc9e4d32498195998c977fcb224

## Summary

G9 replaced G8's identity matcher with stock `OnProcessExit`, passed offline on clean `3b0189e`, and used its one permitted live startup. Stage 1 returned 22613 bytes at 2.55 s, then the 2 s spawn gate classified `robot_spawn_missing` at 4.80 s. `wait_robot_description` was still blocked inside `ros2 param get`; teardown SIGINT made `OnProcessExit` emit `spawn_robot: create S20`. No restart, `n_attempts=0`, residuals 0.

## Commands

- `AGENT_COORD_ROOT=/home/adamliao/work/elfin_humble_ws /tmp/pfr7_g9/scripts/pf_r7_generation9_live.sh offline`
- `AGENT_COORD_ROOT=/home/adamliao/work/elfin_humble_ws /tmp/pfr7_g9/scripts/pf_r7_generation9_live.sh live`

## Evidence

- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g9/rev_3b0189e2eaf75cc9e4d32498195998c977fcb224/offline/`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g9/rev_3b0189e2eaf75cc9e4d32498195998c977fcb224/live/verdict.json`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g9/rev_3b0189e2eaf75cc9e4d32498195998c977fcb224/live/startup/attempt_1/ready.json`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g9/rev_3b0189e2eaf75cc9e4d32498195998c977fcb224/live/teardown.json`

## Result

- blocked / `inconclusive/infrastructure_invalid`
- classified `robot_spawn_missing`, not RSP timeout
- no second launch

## Pointers

- `docs/plans/pf_r7_generation9_robot_spawn_wiring.md`
- `docs/agents/discuss/2026-09-15_2210_pf-r7-generation9-robot-spawn-wiring.md`
- `3b0189e2eaf75cc9e4d32498195998c977fcb224`
