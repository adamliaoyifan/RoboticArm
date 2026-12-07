# 2026-12-07 -- Double check of the LiDAR-only Stage 1/2 progress report

- role: reviews
- agent: claude
- model: glm-5.4[1m]
- cli: claude-code
- status: done

## Summary

Read-only verification of `docs/status/LIDAR_ONLY_MAPPING_PROGRESS_20261207.md` (`106e06c32`) and its
engineering log (`63ba409d0`), on user request. Every number was traced to primary evidence and
recomputed from the run directories; nothing in the repository, the install tree or a run directory
was modified.

Outcome, in `docs/status/LIDAR_ONLY_PROGRESS_REVIEW_20261207.md`:

- Stage 1 and Stage 2 status and core numbers hold. Static archives are in place with no core/io
  `.so`, 142 targeted tests pass in both trees, and the Stage 2 run (`unknown` 7,703, fully-free
  columns 6,913 of 7,425, doorway-top 1,118) was produced by code byte-identical to `fb851066`.
- Three findings change downstream decisions. (1) The latency tail is not in the Python
  `observer_lidar_node.py` hop: across four runs its p99 is at most 1 ms, while the tail sits in the
  single-threaded C++ `observer_self_mask_node` that queues lidar behind optical clouds (0, 1, 2
  optical outputs ahead give a hop p50 of 5, 56, 116 ms), and in recorder split gaps. Removing the
  Python node will not reach p99 < 80 ms. (2) `campaign02` is not the best historical fusion map (43
  of 74 fusion runs have lower `unknown`, lowest 10,440), and the comparison is not controlled.
  (3) PTP is not deployed at the cell; the recording spec also relies on `rate_hz`, which is
  ignored in `real` mode, and on a speed band that `real` mode hard-codes past.
- Twenty wording and scope issues are listed in the review; none reverses a conclusion.
- `PostPlaceExplorer` LiDAR scoring and the `startup_view_intent` change have no run-level evidence.

The parallel agent pass lost 17 of 50 agents to account rate limiting; the failed groups and every
headline number were redone with local tools. Where agent notes disagree with the review, the
review prevails.

## Pointers

- `docs/status/LIDAR_ONLY_PROGRESS_REVIEW_20261207.md`
- `docs/status/evidence/lidar_progress_review/20261207/` (`recompute.sh`, `review_recompute.py`, `recompute_output.txt`)
- `docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_only_stage2_01/`
- `docs/status/evidence/five_box_mixed_closed_loop/20261207/obs_lidar_only_static_01/`
- `docs/status/evidence/five_box_mixed_closed_loop/20261206/obs_lidar_10hz_01/`
- `docs/status/evidence/search_budget_campaign/20261201/live_runs/campaign02/`
- Commits `55b09d9f`, `fb851066`, `63ba409d0`, `106e06c32`
