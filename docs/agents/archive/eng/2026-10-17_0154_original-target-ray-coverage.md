# 2026-10-17 -- Original target clearance ray audit

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Mapped20 blocking OCC runs to container x centers0.68/0.73 and y[-0.11,0.39]. Existing depth integration reserves a voxel-diagonal terminal band0.08660m at resolution0.05m. Added bounded explicit eye/target JSON proposals and admitted-free-end bounds to offline tools, with architecture documentation. Actual execution: 12 IK proposals pass native whole-robot endpoint bounds/collision checks against captured unloaded scene. No connecting trajectory or view coverage claim.

Reprocessed all20 captured depth views with exact-stamp TF: maximum free endpoint x0.682463m, below x29 lower boundary0.705m. A diagnostic volume replay with20000-ray budget (maximum10513 admitted per frame, so no ray decimation) leaves598 unknown voxels and0 free in the20 target runs; two cells are occupied in the diagnostic reconstruction. This reconstruction is not the captured live volume and cannot replace it. Increasing the same acquisition's sampling cannot close the near-back-wall gap. Do not launch another identical observation run or infer physical obstruction. Next evaluate whether changed viewing geometry can reach required cells under unchanged terminal policy, and assess directed grasp/tool orientation alternatives; original-target full route and scored execution remain incomplete. No simulator or ROS service graph launched this turn.

## Pointers

- `docs/status/evidence/placement_prior/g1/original_target_views01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/original_target_views01/ik/result.json`
- `docs/status/evidence/placement_prior/g1/original_target_views01/collision.log`
- `docs/status/evidence/placement_prior/g1/original_target_views01/all_rays.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
