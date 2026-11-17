# 2026-11-13 -- Upper-layer prior wiring UPPER-PRIOR

- role: eng
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: ULD-UPPER-LAYER-20261110
- subtask: UPPER-PRIOR
- base_revision: 94fdcfc12eb8a891672e8136ec242d93da7d7eb8
- implementation_revision: c4effd099db9de0a1c4869e79c872a97b09c54aa
- started_at: 2026-11-13T09:57:49+08:00
- completed_at: 2026-11-13T10:15:00+08:00

## Summary

Implemented the read-only, ROS-free `UpperPlacementPrior.query(request, goals,
budget) -> PriorHints` and wired it into `UpperPlacementPlanner` behind
`prior_enabled` (default false; disabled path byte-identical to the previous
search). Source-model geometry windows are recomputed per process (all four
axis-aligned modes reproduce the archived 607.803/405/255/405mm required gaps
at 0.000mm delta); necessary ceiling rejection applies only to
confirmed-attachment candidates fully inside the ceiling footprint, entrance /
tilted candidates keep exact mesh checks. Archived route templates keep
`seed_only` authority with stale identity marking, and their handoff support
and motion-only duration are re-admitted against runtime configuration
(archived 65.0mm COM margin flips SUPPORTED -> COM_SUPPORT_MARGIN at 80mm;
1267.337s record flips only its duration row between 1200s and 1400s budgets).
Atlas IK branch seeds are neighborhood lookups after joint-XML signature match
and are refined onto exact targets by consumers. All plan section 20.3
behavior gates pass as independent unit runs; full research suite 260/260
green (242 pre-existing + 18 new). No simulator was launched; MOTION-PHYSICS
G12 generation 2 remains open and untouched.

## Evidence

- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/core/REPORT.md`
- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/core/prior_query_live_request.json`
- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/core/test_suite_full.log`

## Commands

```bash
source /opt/ros/humble/setup.bash
cd /tmp/elfin_uld_upper_layer_g1
/tmp/uld-upper-python/bin/python -m unittest discover -s research/uld_upper_layer/tests
```

## Pointers

- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/core/REPORT.md`
- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/core/prior_query_live_request.json`
- `docs/status/evidence/uld_upper_layer_v1/claude_prior_size_g1/core/test_suite_full.log`
- `research/uld_upper_layer/tests`

## Requirement

Historical task context: `docs/agents/discuss/2026-11-13_0922_upper-prior-claude-g1.md`. This is a provenance reference, not a new requirement.

> User-authorized continuation; owner eng/claude, model glm-5.3 resolved from current local Claude settings (opus alias -> glm-5.3[1m]), not stale RUNTIME. Record actual model/context on Claim. If model changed, follow higher-generation rerouting before claiming; do not fake model identity.

## Result

Original note excerpt; retained as a historical claim, not a new task verdict.

> Implemented the read-only, ROS-free `UpperPlacementPrior.query(request, goals,
> budget) -> PriorHints` and wired it into `UpperPlacementPlanner` behind
> `prior_enabled` (default false; disabled path byte-identical to the previous
> search). Source-model geometry windows are recomputed per process (all four
> axis-aligned modes reproduce the archived 607.803/405/255/405mm required gaps
> at 0.000mm delta); necessary ceiling rejection applies only to
> confirmed-attachment candidates fully inside the ceiling footprint, entrance /
> tilted candidates keep exact mesh checks. Archived route templates keep
> `seed_only` authority with stale identity marking, and their handoff support
> and motion-only duration are re-admitted against runtime configuration
> (archived 65.0mm COM margin flips SUPPORTED -> COM_SUPPORT_MARGIN at 80mm;
> 1267.337s record flips only its duration row between 1200s and 1400s budgets).
> Atlas IK branch seeds are neighborhood lookups after joint-XML signature match
> and are refined onto exact targets by consumers. All plan section 20.3
> behavior gates pass as independent unit runs; full research suite 260/260
> green (242 pre-existing + 18 new). No simulator was launched; MOTION-PHYSICS
> G12 generation 2 remains open and untouched.
