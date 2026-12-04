# 2026-10-08 -- Robot points admitted after instance loss

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Review of user-reported pickup-only paired capture; image and source not independently inspected. The abnormal cloud's long-axis outliers project onto robot/tool pixels rather than the table's yellow surface. This locates the contamination in this reproduction, not in the missing historical 131.934/132.000 frames. Exact semantic class IDs remain unavailable.

The reported chain is overlapping live box and temporal_hold detections, empty instance map, union-of-cargo fallback and robot points entering dimensions. Temporal duplicate causing empty IDs remains a code-boundary hypothesis until detection-to-instance construction is replayed. Keep the association authorization refusal in place.

Prioritize an offline replay of the captured detection/mask inputs through instance construction: determine why a live detection plus its temporal continuation loses the valid instance. Preserve detector origin/track association and prefer fresh evidence over a duplicate hold of the same target; do not blanket-collapse distinct objects merely because boxes overlap. When target association is unavailable, do not publish union geometry as qualified single-object geometry.

Separately inspect the existing robot self-filter at this frame: robot model availability, timestamped transforms/joints, projected coverage and exclusion counts. Robot points in the result show inadequate exclusion for this case but do not yet identify missing meshes, transforms or semantics as the cause. Do not substitute a fixed image crop, catalog size clamp or broad tool-area deletion. Self-filter repair and temporal association repair should have distinct tests and evidence.

Acceptance for the local defect: bound control still yields valid target geometry; duplicate temporal detection does not erase that target's association; robot outliers are excluded or the sample is refused; genuinely separate detections remain separate; absent/invalid target association cannot authorize despite valid support. Use captured inputs, not a synthetic narrow-size expectation. One pickup-only behavioural confirmation follows repair if needed, then return to n=3 with candidate frozen; do not spend another full sequence on pixel attribution.

## Pointers

- `docs/status/evidence/two_box_confirm/2026-10-08_pickup_observe_capture02/unbound_points.png`
- `docs/agents/reviews/2026-10-08_1221_st09-pick-instance-ambiguity.md`
- `docs/agents/reviews/2026-10-08_1526_st09-capture-loss-correction.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
