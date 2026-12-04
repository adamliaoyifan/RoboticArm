# OCC-only container clipping plan

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

User requested a detailed crop/acceleration plan that does not affect pick suitcase top segmentation. Plan committed at e6a5b19f and copied to primary; no production code changed. Confirmed default pick and OCC subscriptions are separate. Proposed OCC-local pure preparation after timestamped TF, exact hull hit cropping before downsampling, independent ray evidence with original sample phase/budget, conservative interval skipping, Store-only writes, and frozen parameter/geometry ownership. Explicit pick message/output isolation tests, scalar geometry/ray oracles and paired 30-sample workload gates prevent a speed claim based only on fewer points. Real replay missing data yields not_evaluated. Planned interfaces and test scripts are not claimed implemented.

## Pointers

- `docs/plans/OCC_CONTAINER_CROP_20261023.md`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_perception/scripts/semantic_point_filter_node.py`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_perception/scripts/luggage_detector_node.py`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_perception/luggage_perception/depth_view_rays.py`
- `e6a5b19f`
