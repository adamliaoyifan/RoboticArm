# 2026-11-22 -- Current packing goal and remaining work

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Align the broad packing objective with the active eight-hour engineering task. The overall product goal remains incomplete; offline repair verification does not certify a live cycle or packing capacity.

## Decision

The product objective is safe online packing of measured arriving boxes without future size/sequence knowledge or privileged simulation inputs. Prefer the lowest layer, then deeper regions, then compact arrangements; measure density and cycle time together. Demonstrate the full single-box cycle and original-three regression before mixed-size/order capacity exploration. A search stop does not establish that the ULD is full.

The active eight-hour task covers admission root-cause diagnosis and evidence-supported necessary optimization with maintainable code. If physical causality is unresolved, preserve that boundary and deliver deployable collection/replay requirements. It does not authorize new scored runs. Product repair `16769c75` passed 220 focused tests, 11 native tests, 15-package build and 287 installation checks; all 15,152 archived verdicts remained unchanged. Resource deviations remain disclosed, so full-plan compliance is not claimed.

Latest static follow-up separates two unresolved mechanisms. Eight lowest-layer occupied cells retain compatible pre-snapshot measured hits, but their physical floor/bump/calibration origin remains unclassified. Separately, a nominal-valid candidate's release envelope intersects 453 unknown voxels; none intersect retained valid finite measured prefixes from 393 pre-snapshot clouds in the continuous geometric analysis. In one aperture frame, 371 voxels have sampled directions whose measured returns stop before the voxels. This establishes measured foreground occlusion for that frame, not robot-link attribution or permission to clear unseen space. No additional map writes, admission calls or scored cases were used for this follow-up.

Remaining order: finish the bounded causal report and observation-policy proposal; qualify an occlusion-aware view/IK route without automatically adding actions; resolve or explicitly retain the floor measurement dependency; implement only supported changes with focused safety controls and build/install verification; then prepare a new frozen read-only single-box/original-three acceptance task. Connection changes still require live coverage. Mixed-sequence capacity and full preparation/execution/return/observation timing remain later product work.

## Pointers

- `docs/plans/PACKING_ADMISSION_REPAIR_20261122.md`
- `docs/agents/discuss/2026-11-21_2354_admission-root-repair.md`
- `docs/status/evidence/packing_admission_repair/20261122/engineering/REPORT.md`
- `docs/status/evidence/packing_admission_repair/20261122/engineering/completion_audit.json`
- `docs/status/evidence/packing_admission_repair/20261122/observation_followup/unknown_segment_intersections.json`
- `docs/status/evidence/packing_admission_repair/20261122/observation_followup/foreground_and_mask.json`
- `docs/status/evidence/packing_admission_repair/20261122/observation_followup/strict_historical_witnesses.json`
