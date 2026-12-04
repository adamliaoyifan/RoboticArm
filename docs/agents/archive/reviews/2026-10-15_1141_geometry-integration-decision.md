# 2026-10-15 -- Integration boundary before geometry repair

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

Recommend consolidating accepted BASELINE dependencies and reviewed G3 fixes on a
single clean integration branch, then fixing the geometry contract there. Do not
merge an unexplained geometry mismatch into master as an accepted online baseline.
No merge, product edit, service or simulation was performed in this review.

## Decision

- G2's full accepted chain through 56b2a41 is the reviewed offline foundation,
  not a whole-simulation or ComputePlacement correctness certificate.
- Separate G3 driver/deadline repairs from the released-body physics change for
  review and regression. e7fe0ed6 includes both and is not an atomic geometry proof.
- The new primitive uses the provided size directly; comments promising identical
  mesh outer extents are not proof when the mesh scaling/origin chain is disputed.
  Keep primitive mode in the declared simulation profile until extents/origin and
  release continuity are verified. Do not make global product defaults follow it
  merely because this rehearsal executes faster.
- Master remains a920f4bd in this checkout. The user's G3 result belongs to the
  separate e7fe0ed6 branch, not master. Preserve the current dirty master work.

## Geometry Contract

Do not choose catalog, mesh or perception as a universal authority. The simulation
generator must produce one declared physical object: catalog/asset definition,
transformed visual/depth geometry, collision extents/origins and GT metadata agree.
Measured perception remains the only box-geometry input to online planning; physical
truth is a diagnostic/evaluation reference, not a substitute input or clamp.

Audit one exact authorized frame and one box identity through raw mesh bounds,
per-axis scale and local origins, spawn/attach/release transforms, depth support/top
planes, published size/center, primitive size and final placement pose. Compare
height as top_z minus support_z in the same frame. Only then fix the earliest
divergence. Do not divide measured height by two or subtract 0.104 m in the solver
to compensate for an unexplained upstream discrepancy.

The observed 0.4174 versus 0.209 m implies a floor-supported center difference of
about 0.1042 m. It does not by itself identify whether perception, model scaling,
origin/support frame or evaluation metadata is defective, or prove the cause of
every candidate and the measured XY slip. Require matched evidence before naming
that mechanism; do not expand this to a new planner strategy.

## Integration Gates

Before accepting a combined baseline: scene/box dimension and pose round trips,
positive/negative perception-height fixtures, primitive-versus-mesh extents/origin
and release continuity checks, mapper handoff and driver tests, affected-suite
regression, clean install identity. Re-run the two frozen G2 requests without
rewriting their captured dimensions, because planning code changed. Separately
test corrected new live inputs and their resulting placement heights. Then resume
single-box B2 confirmation and the authorized frozen two-box gate. No n=3 or new
scored retry is authorized by this advisory decision.

## Pointers

- `docs/agents/discuss/2026-10-14_1143_master-pack-baseline-g3-online-integration.md`
- `docs/agents/reviews/2026-10-14_1124_baseline-g2-review-closure.md`
- `docs/agents/reviews/2026-10-15_1131_unmerged-important-commits.md`
- `docs/architecture/privilege_boundary.md`
- `e7fe0ed684f8c7d1d83e7f552f23ba5df8a335ad`
