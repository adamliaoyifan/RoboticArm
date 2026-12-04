# 2026-11-20 -- Retreat decision validation g3 (T1-T6)

- role: test
- agent: claude
- model: glm-5.3
- cli: claude-code
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: RETREAT-DATA
- revision: d1bbb48eb42b3939f0b2790eec069091d3c56a45
- generation: 3
- plan_revision: 9619b335f4d5ad5ea871ba29e4c5161c5fcd9268
- started_at: 2026-11-20T13:09:02+08:00
- completed_at: 2026-11-20T17:00:00+08:00

## Summary

Read-only T1-T6 validation pass. T1: new exact geometry adapter passes all 7
analytic control groups (1e-8); archived g2 defect reproduced (0.20 vs 0.04);
all g2 distance numbers withdrawn. T2: the archived validator request carries
the caller-sampled states; sample181 equals the archived refusal sample
(0.0); exact camera-box geometry over every archived sample: voxel collision
at sample181 (native verdict/index reproduced), camera->planning-mesh minimum
2.95cm no collision, release leg camera->voxel 6.74cm; mesh-link sweeps
not_evaluated (budget). T3: all five gen2 responses carry full leg_results;
R0 vs R1 differ only by the 3 culprit instances; 274->273 unique identities
(g2 "271" corrected). T4: InitializeEmpty marks every active in-hull cell
declared-free; no isolated evidence=2 reset; unknown==occupied blocked set
(narrow control through the real converter); broad unknown-init at map13
coverage blocks 7425/7425 columns (13 free vs 5775). T5 through real
services: P0 baseline LOCAL_PATHS_VALID; P2/P3 culprit column ->
NO_PLACE_LOCAL_BRANCH (place empty, pick intact); P4 six-leg verbatim
certification all_valid=true; P1 producer-level and P5 not_evaluated with
exact reasons (byte-archived robot_description string absent; 14 sensor-free
cells pre-decision). T6: 11 existing behavioral tests pass + held-payload and
capture-gap source-traced. Decision: initialization mechanism proven
(P2/P3/P4), usable packing requires an observation-coverage prerequisite;
retreat fallback not forced (camera clears mesh 2.95cm). g4 FAIL preserved.

## Requirement

`Q-20261120-1` generation3 per
`docs/plans/RETREAT_DECISION_VALIDATION_G3_20261120.md` (plan `9619b335`).

## Pointers

- `docs/status/evidence/retreat_feasibility/20261120/claude_collect_g3/REPORT.md`
- Thread: `docs/agents/discuss/2026-11-20_1304_retreat-decision-claude-g3.md`
- Gen1/Gen2 evidence preserved under `.../claude_collect/` and `.../claude_collect_g2/`
- Review driving scope: `docs/agents/reviews/2026-11-20_1258_retreat-g2-result-review.md`

## Pitfalls hit

- The archived ValidateRouteV2 request embeds the caller-side sample arrays —
  no sampling must be reimplemented; decode them.
- grasp_local_check identity = sha(URDF_xml + SRDF_xml) of the composed
  launch strings; shell `$(cat)` strips trailing newlines AND the original
  launch string itself is not byte-archived (xacro/composition differences)
  -> verbatim local-check replay impossible from archive; synthetic
  mechanism controls (hash-aligned) are the honest fallback.
- grasp_local_check needs `robot_description_kinematics` (params-file, not
  inline -p JSON) or every call dies IK_SOLVER_UNAVAILABLE.
- AABB cull margins decide whether exact distances are computable or silently
  absent: 1mm margin -> empty cull -> honest "no collision, distance
  unbounded" only if recognized; use 5cm.
