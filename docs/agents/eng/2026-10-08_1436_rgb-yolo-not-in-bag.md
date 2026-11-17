# 2026-10-08 -- Authorized frame has no RGB or YOLO boxes

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

Offline read of `2026-10-08_n3_p04_filter01`. No simulation.

## Summary

Stamp 135.367 recorded `yolo_count=2` and an instance mask with 0 positive
pixels. The semantic mask on that same join still had 66605 nonzero pixels,
and the unbound measure was 15223 points, width 1.246 m. A bound frame of the
same instance (134.838) had 32045 instance pixels and width 0.630 m. The
1.246 m size is the cargo cloud from that unbound mask, not one stored YOLO
rectangle.

`/luggage/semantic/yolo_detections` and the overlay were not recorded.
`publish_overlay` was false. `stream_stats` keeps the detection count only.
Color, depth, and instance mask in the bag are the 3 s captures. The nearest
color is 135.828 s, 0.46 s later, when `yolo_count` was already 1. The
instance masks saved at 133.056 s and 136.026 s are all zeros.

## Evidence

- `dumps/trial_01_BUILD_FAILED/trial.json` join rows at 134.838 and 135.367
- bag topics in `bag/metadata.yaml`
- nearest colors under `nearest_rgb/color_135.828.png` and `color_136.026.png`

## Pointers

- `docs/status/evidence/agent_contract_repair/20261117/originals/docs/agents/eng/2026-10-08_1436_rgb-yolo-not-in-bag.md`
