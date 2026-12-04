# 2026-10-08 -- Capture loss boundary correction

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Corrects the preceding review using the user's additional observations. The 131.934/132.000 bundles were never persisted; older directories still existed below the directory cap. Their primary loss was before writing, at the independent exact-stamp join. Directory eviction later removed other bundles and is a second distinct loss boundary. Queue-depth-one callback loss is the reported mechanism, not independently instrumented here.

Recommended repair: capture the exact input detections already consumed by the detector alongside their cloud/mask provenance, rather than attempting to reacquire them through an independent lossy subscriber. Snapshot immutable references/data at the event boundary and enqueue bounded asynchronous I/O so encoding/writing does not block inference. Do not substitute nearest or latest detections for a missing same-stamp message.

Persist a partial manifest on trigger with stamp, box/epoch, counts, received components and missing reasons even when the bundle cannot complete. Expose separate counters for received, matched, expired, overflowed, written and write failures. Increasing queue depth alone cannot guarantee complete capture. Pin first triggered bundles per box and one valid control before successful flush; enforce explicit bounded storage and emit an evidence-incomplete result on exhaustion rather than silently dropping the target case.

Offline behavioural checks should delay or omit one input, saturate the pending queue, and generate more than eight later events. Require a durable incomplete record for missing components and retention of first-case complete evidence when available. Capture repair does not change grasp authorization or perception geometry. No new simulation or implementation in this review.

## Pointers

- `docs/agents/reviews/2026-10-08_1524_st09-repro-scene01-review.md`
- `docs/agents/eng/2026-10-08_1518_repro-second-box-scene.md`
- `docs/status/evidence/two_box_confirm/2026-10-08_n3_repro_scene01/`
