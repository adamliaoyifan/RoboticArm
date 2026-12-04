# 2026-11-11 -- Reachable packing frontier and depth fallback

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Discussion continuation of the atlas/grasp design. User accepts shallow/fast placement as fallback but wants to preserve packing capacity and avoid repeatedly considering unreachable deep space. Recommend a conditional effective packing domain, not a single global hard depth cutoff inferred from finite IK samples. No implementation, dispatch, sampling, or performance claim.

For each measured payload and allowed fully-contained grasp, transform branch-connected TCP atlas samples into box-center hypotheses and intersect with legal placement/support geometry. Preserve orientation, lateral position, height, grasp and corridor connectivity; maximum depth alone cannot encode holes or disconnected regions. After attachment freeze only the actual grasp remains eligible. Static empty-container domain is an optimistic prior relative to evolving occupancy.

Separate proven geometric/kinematic exclusion, sampled/refined connected feasible proposals, and unmeasured or finite-search-failed space. A maximum-reach outer bound can hard-exclude sufficiently distant poses but is loose; sampled failure or clearance erosion alone cannot certify an entire cell unreachable or reachable. Tool/payload and full-path checks remain online. An empirical operating boundary may exclude expensive unknown space as an explicit throughput policy, recording forgone space rather than claiming physical impossibility or BIN_FULL.

Use depth tiers referenced to the conditional feasible domain, favor deep candidates with diverse grasp/route alternatives, and allocate a bounded deep-search budget with a complete-route reserve for shallow fallback. Penalize shallow placements that close ingress or fragment useful support; compare remaining executable access/usable geometry, not depth or motion time alone. These are cheap capacity proxies, not guarantees of final box count. Retain failed scene/grasp-specific attempts to avoid repeated work; revise only on relevant identity changes. Compute cold geometry outside the gripping window where possible.

Evaluate final loaded count/volume and total cycle time together; do not optimize successful placement latency by excluding difficult slots without accounting for capacity loss. Thresholds and workload remain to be agreed.

## Pointers

- `docs/plans/MOVEIT_ATLAS_GRASP_CLOSED_LOOP_20261111.md`
- `docs/agents/reviews/2026-11-11_0943_moveit-atlas-route-retrospective.md`
- `docs/architecture/placement.md`
