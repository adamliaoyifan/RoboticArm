# 2026-09-16 -- PF-R7 G10 live: slot 1 passed, availability blocked

- role: test
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: PFH-REMEDIATION-20260904
- subtask: PF-R7
- revision: ac66e28bd18be038217a688228acd05a5d916b74

## Summary

G10 offline passed (130 focused x3, startup_probe 27 x3, Gate4 37, RSS 10, preflight). The scored live started: launch ready in 7.0 s with zero restarts. Slot 1 scored 6/6 `eligible_pass`. Slot 2 stopped after three consecutive carryon `known_detector_miss` values (confidence 0.036-0.051). Verdict is `inconclusive/perception_availability_blocked`, C2 `not_evaluated`, residuals 0. That is a PF-R8 availability finding, not a PF-R7 geometry fail. The 18-case G10 accept bar was not met.

## Commands

- `AGENT_COORD_ROOT=/home/adamliao/work/elfin_humble_ws bash scripts/pf_r7_generation10_live.sh offline`
- `AGENT_COORD_ROOT=/home/adamliao/work/elfin_humble_ws bash scripts/pf_r7_generation10_live.sh live`

## Evidence

- `docs/status/evidence/platform_free_height/2026-09-16_pfr7_g10/rev_ac66e28bd18be038217a688228acd05a5d916b74/`

## Result

- inconclusive: slot 1 6/6 pass; slot 2 three consecutive carryon known misses; 18 eligible cases not completed

## Pointers

- `docs/agents/discuss/2026-09-16_0930_pf-r7-generation10-acceptance-redefinition.md`
- `docs/plans/pf_r7_generation10_acceptance_redefinition.md`
- `src/luggage_perception/luggage_perception/eval/pf_r7_g10.py`
