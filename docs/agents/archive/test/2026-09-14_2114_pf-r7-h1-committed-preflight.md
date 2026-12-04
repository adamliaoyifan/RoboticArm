# 2026-09-14 -- PF-R7 H1 committed; live preflight not scored

- role: test
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: PFH-REMEDIATION-20260904
- subtask: PF-R7
- revision: 93a9a479b20f043da886d79ffa910bac222154a4

## Summary

H1 drain-then-score and stale-split landed in `93a9a47` (evaluator dirty=0). Offline suites passed. Two subsequent Gazebo launches died in preflight (`controller_manager` never appeared after `get_parameters` timeout) and are not scored attempts. POS-1 holds the exclusive sim slot. PF-R7 generation 3 remains open.

## Commands

- `python3 -m pytest src/luggage_perception/test/eval/test_pf_r7_classifier.py src/luggage_perception/test/eval/test_pf_r7_campaign.py src/luggage_perception/test/eval/test_pf_r7_score_window.py` (3 consecutive runs, 44 passed)
- `python3 -m pytest src/luggage_perception/test/test_pf_g4h_evaluator.py` (37 passed)
- `python3 -m pytest src/luggage_perception/test/test_pf_r10_g6s_rss.py` (10 passed, Humble overlay)
- `python3 scripts/pf_r7_bounded_acceptance.py --live` (preflight timeout; not scored)

## Evidence

- `docs/status/evidence/platform_free_height/2026-09-14_pfr7_g3/h1_93a9a479b20f/live/preflight.json`
- `docs/status/evidence/platform_free_height/2026-09-14_pfr7_g3/h1_3028aba62ee5/live/preflight.json`
- `docs/status/evidence/platform_free_height/2026-09-14_pfr7_g3/sha_60dafb7/RESULT.md`

## Result

- blocked

## Pointers

- `docs/agents/discuss/2026-09-14_1828_pf-r7-generation3-bounded-conditional-acceptance.md`
- `docs/agents/reviews/2026-09-14_1956_pf-r7-g3-live-root-cause.md`
- evaluator `93a9a479b20f043da886d79ffa910bac222154a4`
- production `60dafb7deee50a6f3a76d48076b743bf3e3e1bc8`
