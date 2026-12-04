# 2026-10-08 -- Unbound multi-detection size cannot authorize a pick

- role: eng
- agent: cursor
- model: grok-4.7
- cli: cursor
- status: done

Review: `docs/agents/reviews/2026-10-08_1221_st09-pick-instance-ambiguity.md`.
Commit `33eb1ef`. Install check `checked=247 problems=0 commit=33eb1ef8 dirty=0`.
No simulation. The extra points' source is unchanged and still open.

## Admission

`target_association_ambiguous` is true only when this stamp has at least two
detections and an instance mask that was observed with no positive id. That is
the case where `filter_depth` does not bind cargo to one instance. A bound
mask stays usable with several detections. A missing mask is not this verdict.
`admit_pick_frame` returns nothing for an ambiguous current frame and has no
argument for an older frame.

`DetectLuggage` reads those two facts from the YOLO message and the instance
mask joined on the cloud stamp. It leaves `pca_valid` and `support_valid` as
measured, sets `pca_reason` to `DETECT_TARGET_ASSOCIATION_AMBIGUOUS`, and does
not return the box. `latest()` is not walked backward. The reason is in the
retry list, so the detector waits for a newer frame. `pick_authorized` is
false when the reason is on that sample, including when height and support
would otherwise pass. The authorization loop then waits inside its existing
window. Stamp 135.432 is a later sample; nothing writes it back onto 135.367.

## Capture

`AmbiguityCapture` writes one directory per stamp only after the filter's
unbound measurement and the YOLO message for that same stamp both exist, and
only when there are at least two detections. The bundle is `frame.json`
(boxes, class, score, the confidence/area selection marked unused, epoch, TF,
frame ids) and `arrays.npz` (depth, label map, instance map, cargo before the
instance bind, cargo after). At most eight bundles. The runner points
`ELFIN_AMBIGUITY_CAPTURE` at `$OUT/ambiguity`. The 1.246 m cloud from the
failed n=3 was not in the bag, so this path was checked with a synthetic
stamp, not by replaying that frame's pixels.

## Tests

Recorded window: detections/pixels `(1, 32045)`, `(2, 0)`, `(2, 0)`,
`(1, 32045)` are ambiguous only for the two `(2, 0)` rows. Authorization: a
support-valid box carrying the new reason does not authorize; the next fresh
measured-support sample does, on attempt 2, inside the 5 s window.

## Summary

Original note excerpt; retained as a historical claim, not a new task verdict.

> `target_association_ambiguous` is true only when this stamp has at least two
> detections and an instance mask that was observed with no positive id. That is
> the case where `filter_depth` does not bind cargo to one instance. A bound
> mask stays usable with several detections. A missing mask is not this verdict.
> `admit_pick_frame` returns nothing for an ambiguous current frame and has no
> argument for an older frame.

## Pointers

- `docs/agents/reviews/2026-10-08_1221_st09-pick-instance-ambiguity.md`
