# 2026-10-08 -- Where the 1.25 m pick size first appears

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

Review: `docs/agents/reviews/2026-10-08_1204_st09-p04-fixed-pick-size-blocker.md`.
Offline only, from `2026-10-08_n3_p04_filter01` trial 1 (`standard`,
`BUILD_FAILED`, MoveIt −26 on `pre_grasp`). No code change, no simulation.
Catalog `standard` is 0.70 × 0.45 × 0.28 m. That number was not used to clip
the measurement.

## Boundary

The authorizing selected frame is already 1.246 × 0.403 × 0.277 m
(stamp 135.367, generation 4, `pca_source=measure`, 10141 points). The
authorization message and the scene box copy that triple
(`selected_frame_size_matches_pick` and `scene_size_matches_pick` are both
true). The enlargement is not in the handoff from frame to message to scene.

The same instance alternates, inside one authorization window:

| stamp | YOLO count | instance-mask pixels | cargo points | source | width m | support |
|---|---|---|---|---|---|---|
| 134.838 | 1 | 32045 | 9037 | measure | 0.630 | unstable |
| 134.904 | 2 | 0 | 10141 | measure | 1.246 | unstable |
| 135.102–135.234 | 1 | 32045 | 9037 | measure | 0.630 | unstable |
| 135.367 | 2 | 0 | 10141 | measure | 1.246 | ok (selected) |
| 135.432 | 1 | — | 9037 | measure | (not the selected size) | ok |

1.246 m is first in this window at 134.904, a measure, 66 ms after a 0.630 m
measure of the same id. Depth stays 0.403 m. The authorizer took 135.367
because it was the support-valid measure; the 0.630 m rows in the window were
`DETECT_SUPPORT_UNSTABLE`. A 9037-point measure became support-valid at
135.432, after that choice.

## What the split matches

`primary_cargo_instance_id` returns None when the instance map has no positive
id on cargo pixels. `filter_depth` then keeps every cargo-labelled pixel and
may grow it. A nonempty instance map binds cargo to that one id. The wide
rows are exactly the empty-instance, two-detection measures (15223 measured
points). The narrow rows are the bound-instance, one-detection measures
(13543). No TF trace was stored for this trial, and the two modes are one
frame apart while the arm is still at the pick observation, so this is not a
message rewrite downstream of the measure.

The cloud, instance image, and the two boxes for 134.904 / 135.367 were not
kept. The bag's throttled `/luggage/capture/cargo_points` nearest the failure
is stamp 136.026: 9037 points, camera-frame span 0.662 × 0.434 × 0.049 m,
which is the narrow mode. It cannot replay the wide frame.

## Not claimed

This is not identified as the same cause as Run05. The wide cloud itself was
not reconstructed, so which second detection (placed carry-on, a second
suitcase box, or a grown mask) supplies the extra ~0.62 m is not settled.
Another full n=3 was not run.

A capture that can settle it is the cargo cloud, the instance mask, and both
detection boxes on a frame with `yolo_count=2` for this instance, plus the
0.630 m frame beside it. Not a catalog clamp and not a looser collision check.

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> The authorizing selected frame is already 1.246 × 0.403 × 0.277 m
> (stamp 135.367, generation 4, `pca_source=measure`, 10141 points). The
> authorization message and the scene box copy that triple
> (`selected_frame_size_matches_pick` and `scene_size_matches_pick` are both
> true). The enlargement is not in the handoff from frame to message to scene.

## Pointers

- `docs/agents/reviews/2026-10-08_1204_st09-p04-fixed-pick-size-blocker.md`
