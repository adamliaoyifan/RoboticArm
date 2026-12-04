# 2026-09-16 -- PF-R7 real-bag confidence replay

- role: test
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Corrected the earlier real-data availability assumption and replayed three ROS 2
MCAP bags under `/home/adamliao/work/robotarm_bags/0915` with the repo's
offline pendant-bag evaluator. The real-bag result does not reproduce the G10
low-confidence simulated misses: 240 sampled real frames all had selected
cargo detections above `0.20`, with minima `0.9322`, `0.6840`, and `0.6033`.

## Pointers

- `docs/status/evidence/platform_free_height/2026-09-16_pfr7_real_bag_replay/RESULT.md`
- `docs/status/evidence/platform_free_height/2026-09-16_pfr7_real_bag_replay/g5_20260915_205125/summary.json`
- `docs/status/evidence/platform_free_height/2026-09-16_pfr7_real_bag_replay/pendant_20260915_200450/summary.json`
- `docs/status/evidence/platform_free_height/2026-09-16_pfr7_real_bag_replay/pendant_20260915_200806/summary.json`
- `docs/agents/test/2026-09-16_1446_pfr7-g10-saved-frame-replay.md`
