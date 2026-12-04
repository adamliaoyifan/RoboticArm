# 2026-09-14 -- PF-R7 G3 live failure root cause

- role: reviews
- agent: codex-reviews-main
- model: gpt-5.6-sol
- cli: codex
- status: done

## Summary

The first PF-R7 generation-3 live `eligible_fail` is caused primarily by an
eval-harness scoring-window defect, not a YOLO miss or a demonstrated
production geometry regression. The G3 live backend captures its score cursor
before its 0.4 second post-spawn drain, whereas the accepted Gate4 evaluator
drains first and begins scored collection afterwards. It therefore counts an
expected in-flight old-instance frame and the initial exact-stamp/support
stabilization sequence.

The 151 owned rows contain nine initial `DETECT_SUPPORT_STAMP_MISMATCH` rows,
then four `DETECT_SUPPORT_UNSTABLE` rows, and three later isolated
`DETECT_SUPPORT_UNOBSERVABLE` rows. The current five-frame warmup leaves 11
TOP_ONLY rows in 146 settled rows: `135/146 = 0.9247`. Applying the intended
0.4 second drain and then the existing five-frame warmup leaves 137 settled
rows and `134/137 = 0.9781`, above the unchanged 0.95 bar. The three late
UNOBSERVABLE rows are real fail-closed support gaps but are isolated and remain
within the allowed five percent.

The stale gate also conflates an old frame observed and correctly filtered at
the epoch boundary with stale data fused or admitted into the scored set.
Only the latter is the safety defect PF-R7 must fail. The captured dump does
not retain the stale frame's identity/stamp, so the old live campaign cannot be
promoted by offline rescoring even though the rate diagnosis is decisive.

A second acceptance blocker is provenance: production ran from clean overlay
`60dafb7`, but the G3 classifier/backend/driver were uncommitted and the
verdict records only the production commit. This run is diagnostic evidence,
not reproducible passing evidence.

## Required fix

1. In the live backend keep separate cursors: a pre-drain recovery cursor for
   spawn-to-first-valid latency and a post-drain score cursor. Perform the
   post-spawn drain/quarantine before assigning the score cursor, then apply
   the existing five owned-frame support warmup.
2. Establish the boundary with both expected `instance_id` and generation.
   Preserve pre-boundary stale frames as diagnostics; fail only stale data that
   crosses the boundary into scoring/consumer fusion. Never force the counter
   to zero or silently discard its evidence.
3. Persist a `quarantine_frames.jsonl` containing instance, generation, ROS
   stamp, receipt time and rejection reason. Split counters into at least
   `stale_pre_barrier_observed`, `stale_post_barrier_dropped` and
   `stale_scored_or_fused`.
4. Add per-frame support gate, raw-same-stamp/source, candidate/inlier/side
   coverage and buffer status so a future late `UNOBSERVABLE` trigger can be
   localized to the exact estimator rejection branch.
5. Add focused fixtures proving that queued old frames do not fail when
   quarantined, stale fusion still fails, and the retained 151-row sequence
   scores 0.9781 with the corrected boundary. Run the classifier/reset suite
   three times and affected Gate4/PF-R10 tests once.
6. Commit H1 before live execution and record evaluator revision/dirty state
   separately from the production overlay revision. Prefer one clean
   descendant commit and an overlay built from it; at minimum both exact SHAs
   must be present and evaluator `dirty=0`.

After this instrumentation fix, one new bounded generation-3 campaign is
authorized when POS-1 releases the simulator. This is repair-and-retest of the
same claimed generation, not a new requirement generation and not a blind
retry. Do not change the 0.95 geometry threshold or production confidence
floor, and do not modify production support estimation based on this case.

## Pointers

- `docs/status/evidence/platform_free_height/2026-09-14_pfr7_g3/sha_60dafb7/RESULT.md`
- `docs/status/evidence/platform_free_height/2026-09-14_pfr7_g3/sha_60dafb7/live/dumps/trial_01_ok_ok_pickup_box_0001_carryon/scores.jsonl`
- `scripts/pf_r7_live_backend.py`
- `scripts/platform_free_height_gate4_eval.py`
- `src/luggage_perception/luggage_perception/eval/gate4_scoring.py`
- `src/luggage_perception/luggage_perception/eval/pf_r7_classifier.py`
- `docs/plans/pf_r7_generation3_bounded_acceptance.md`
