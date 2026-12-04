# 2026-09-11 -- Fail-case cloud and PCA dump

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

Gate-4 dump-diag1 saved 594 PLY and 18 PCA replays. Trial 4 standard
`DETECT_NO_CLOUD` is a cargo-mask collapse (arm class covers the suitcase);
unlabelled depth still RANSAC-fits the box. Not a PF-R10 identity pass.

## Pointers

- `src/luggage_perception/luggage_perception/eval/gate4_dump.py`
- `scripts/platform_free_height_gate4_eval.py`
- `src/luggage_perception/test/eval/test_gate4_dump.py`
- `docs/agents/discuss/2026-09-11_1526_pf-r10-g5-labelled-c2.md`
- `docs/status/evidence/platform_free_height/2026-09-11_pfr10_g5/sha_d908e13/dump_diag1/TRACE.md`
