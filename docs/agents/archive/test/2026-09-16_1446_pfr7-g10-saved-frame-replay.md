# 2026-09-16 -- PF-R7 G10 saved-frame replay

- role: test
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Replayed the PF-R7 G10 slot-2 saved RGB snapshots with the local
`yolov8s-world.pt` checkpoint at `conf=0.01`. The replay reproduced one cargo
box per snapshot and kept all confidences below the production 0.20 floor:
trial 07 `0.05023`, trial 08 `0.03597`, trial 09 `0.03816`. CUDA was not
available in this shell, so the replay used CPU; the values match the recorded
live ledger within small device/runtime differences. No physical real-data
PF-R7 G10 bag was present under the G10 evidence root.

## Pointers

- `docs/status/evidence/platform_free_height/2026-09-16_pfr7_g10/rev_ac66e28bd18be038217a688228acd05a5d916b74/live/dumps/`
- `docs/status/evidence/platform_free_height/2026-09-16_pfr7_g10/rev_ac66e28bd18be038217a688228acd05a5d916b74/live/miss_ledger.jsonl`
- `docs/agents/discuss/2026-09-16_0930_pf-r7-generation10-acceptance-redefinition.md`
