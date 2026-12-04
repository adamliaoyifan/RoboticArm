# 2026-09-14 -- PF-R7 generation-3 live campaign scored fail

- role: test
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: PFH-REMEDIATION-20260904
- subtask: PF-R7
- revision: 60dafb7deee50a6f3a76d48076b743bf3e3e1bc8

## Summary

Waited for POS-1 to leave the exclusive sim slot, ran leftover `stop_sim.sh`, then one bounded live campaign on production `60dafb7` (`/tmp/pfr10_g6`, `ROS_DOMAIN_ID=7`). G0-G3/A1/Gate1 passed offline. The campaign stopped on attempt 1 (`carryon_00`) with scored `eligible_fail`: stale instance frames and FULL_3D rate 0.925. Dump is complete and replayable. No auto-rerun. PF-R7 is not passed. Harness sources remain uncommitted.

## Commands

- `python3 -m pytest` G0/G1/G2a/G3a/G4h/A1 on `/tmp/pfr7_e2e` with overlay `/tmp/pfr10_g6`
- `python3 scripts/pf_r7_bounded_acceptance.py --live --out .../live --overlay /tmp/pfr10_g6 --ros-domain-id 7`

## Evidence

- `docs/status/evidence/platform_free_height/2026-09-14_pfr7_g3/sha_60dafb7/RESULT.md`
- `docs/status/evidence/platform_free_height/2026-09-14_pfr7_g3/sha_60dafb7/live/verdict.json`
- `docs/status/evidence/platform_free_height/2026-09-14_pfr7_g3/sha_60dafb7/live/attempts.jsonl`

## Result

- fail

## Pointers

- `docs/plans/pf_r7_generation3_bounded_acceptance.md`
- `docs/agents/discuss/2026-09-14_1828_pf-r7-generation3-bounded-conditional-acceptance.md`
