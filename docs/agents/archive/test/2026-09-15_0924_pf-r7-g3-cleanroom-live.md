# 2026-09-15 -- PF-R7 G3 clean-room live eligible_fail

- role: test
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: PFH-REMEDIATION-20260904
- subtask: PF-R7
- revision: 86e36c8c869b8960297368fdd9cc97f5e61e6d6b

## Summary

Sim slot was idle. After `stop_sim.sh` and a clean-room check (`/clock`=0 before launch, evaluator `86e36c8` dirty=0, production `60dafb7`), one bounded live campaign ran. Preflight passed with one `/clock`. Attempt 1 (`carryon_00`) scored `eligible_fail` on `full3d_rate 0.903 < 0.950`. Stale frames were quarantined and did not fail. Dump complete. No rerun. PF-R7 stays open.

## Commands

- `scripts/stop_sim.sh`
- `python3 scripts/pf_r7_bounded_acceptance.py --live --overlay /tmp/pfr10_g6 --git-commit 86e36c8c869b8960297368fdd9cc97f5e61e6d6b --production-commit 60dafb7deee50a6f3a76d48076b743bf3e3e1bc8 --ros-domain-id 7`

## Evidence

- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g3/eval_86e36c8c869b/RESULT.md`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g3/eval_86e36c8c869b/live/attempts.jsonl`
- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g3/eval_86e36c8c869b/live/dumps/trial_01_ok_ok_pickup_box_0001_carryon/`

## Result

- fail

## Pointers

- `docs/agents/discuss/2026-09-14_1828_pf-r7-generation3-bounded-conditional-acceptance.md`
- H1 window commit `93a9a479b20f043da886d79ffa910bac222154a4`
