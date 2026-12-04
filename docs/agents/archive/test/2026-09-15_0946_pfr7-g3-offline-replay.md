# 2026-09-15 -- PF-R7 G3 offline replay: window vs join

- role: test
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done
- parent: PFH-REMEDIATION-20260904
- subtask: PF-R7
- revision: 86e36c8c869b8960297368fdd9cc97f5e61e6d6b

## Summary

Offline replay of the saved `carryon_00` dump attributes `full3d_rate 0.903` to the G3 settled-window start, not to an exact-stamp raw-depth join break. All 15 stamp-mismatch rows are `hold_track` (designed no-fuse). Once `measure` starts, four `UNSTABLE` frames fill the five-sample support filter, then `FULL_3D` holds at 140/141 except one isolated `UNOBSERVABLE`. G3 stays fail/open. Do not mutate 0.95, do not rerun live, do not promote this dump.

## Commands

- `PYTHONPATH=src/luggage_perception python3` replay of `scores.jsonl` with `gate4_scoring.split_warmup` / `_category`

## Evidence

- `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g3/eval_86e36c8c869b/offline_replay.md`

## Result

- fail (generation 3 still open; diagnosis complete)

## Pointers

- `docs/agents/discuss/2026-09-14_1828_pf-r7-generation3-bounded-conditional-acceptance.md`
- `docs/agents/reviews/2026-09-15_0940_pfr7-pos1-next-step.md`
- dump `docs/status/evidence/platform_free_height/2026-09-15_pfr7_g3/eval_86e36c8c869b/live/dumps/trial_01_ok_ok_pickup_box_0001_carryon/`
