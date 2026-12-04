# 2026-10-16 -- Exact mapper replay explains zero occupied hits

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous goal turn corrected observation geometry but did not claim map confirmation. Replayed 12 saved optical depth acquisitions with exact bag TF through production CargoVolumeMapper, then original aim/lookback depth crops, floor filter and integrate. Bootstrap exactly matches live revision13, unknown .3172514619883041 and17 occupied voxels. Aim377 crop ->255 finite/93 downsampled; lookback323 ->214/92, revision15, matching live. Hit voxels71/76 respectively; zero occupied in both. All first-hit voxels start log odds -2, first hit yields -1.152702, second maximum -.305404 < occupied threshold .5. Points reach mapper; prior free evidence requires further independent hits. This is a measured causal explanation, not a filtering guess.

Next implement bounded fresh post-release observations at existing threshold, unique timestamps and owner revisions, with explicit confirmation/exhaustion. Never integrate same frame repeatedly, reset/free-force state, or write GT occupancy. Three hits on the same voxel suffice algebraically but actual new-frame coverage remains unverified. No new simulation or product code change this turn; goal active, full F3 and performance still incomplete.

## Pointers

- `docs/status/evidence/placement_prior/g1/mapper_replay01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/mapper_replay01/replay.py`
- `docs/status/evidence/placement_prior/g1/mapper_replay01/result.json`
- `src/luggage_perception/luggage_perception/voxel_log_odds.py`
