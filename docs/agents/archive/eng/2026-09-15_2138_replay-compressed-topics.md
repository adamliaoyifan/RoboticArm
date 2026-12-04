# 2026-09-15 -- Compressed-topic support for pendant YOLO replay

- role: eng
- agent: cursor
- model: grok-4.6
- cli: cursor
- status: done

## Summary

`evaluate_bag` now selects raw or compressed D555 colour/depth the same way site-pick and Open3D export already did, so the 0915 `record_site` bags (compressed-only) can run through `pendant_bag_replay_eval.py`. Fixture tests still use uncompressed Image topics.

## Pointers

- `src/luggage_perception/luggage_perception/eval/replay_evaluate.py`
- `src/luggage_perception/test/eval/test_replay_evaluate.py`
- `docs/status/evidence/site_replay/20260915_0915/RESULT.md`
- `/home/adamliao/work/robotarm_bags/0915_replay_out`
