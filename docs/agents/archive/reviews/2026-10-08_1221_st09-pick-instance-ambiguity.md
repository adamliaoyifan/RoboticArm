# 2026-10-08 -- Pick instance ambiguity boundary

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Report-based review; no independent code or raw artifact audit. The oversized measurement already exists in the selected frame. Reported mechanism retains all cargo pixels when no positive instance ID exists; wide measurements coincide with two detections and an empty instance map. The spatial origin of extra points is not captured and Run05 equivalence is unproven.

Separate diagnosis from admission: a single-target grasp must require a demonstrated association between its geometry and selected target. Multiple detections with absent instance attribution and union-of-cargo geometry cannot be made valid merely by a successful support check. Add or reuse a named ambiguous-association refusal, keep it distinct from missing detection/support failures, and wait for another fresh valid frame within the unchanged authorization budget. Do not pick a smaller measurement simply because it resembles a catalog box, or reuse an earlier support-unstable frame.

Do not reject every two-detection frame: reliable instance association or another explicitly validated target association may be valid. Do not assume every one-detection/no-instance frame is valid either; retain only documented single-target fallback contracts. Attach association provenance to the same stamped DetectionFrame as dimensions and support results; asynchronous latest stats must not supply the authorization predicate.

Minimal capture is a bounded same-stamp bundle at the segmentation/filter boundary: RGB/depth references or frames needed for reconstruction, semantic and instance masks, boxes/classes/scores and selected target, pre/post-filter cloud, transforms, epoch and association mode. Trigger before authorization on multi-detection/missing-instance combinations and preserve one adjacent valid association control; no full n=3 needed. Late periodic bags already missed the failure frame.

Focused tests: ambiguous union plus valid support still refuses with zero grasp submission; next fresh associated/support-valid frame authorizes once; two detections with valid association may pass; missing association never masquerades as measure-quality target geometry. Both indefinite ambiguity and capture failure must stop within the existing budget. The source investigation remains independent of this fail-closed boundary repair.

P04 cleanup after an attached failure remains untested by this pre-grasp abort; no expanded coverage claim.

## Pointers

- `docs/agents/reviews/2026-10-08_1204_st09-p04-fixed-pick-size-blocker.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- Reported run lineage: `2026-10-08_n3_p04_filter01`.
