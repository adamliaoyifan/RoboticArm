# Prospective O-domain precision qualification

Same-owner Codex engineering/review/test. New scope, all old global failures
retained. No scored units. Freeze every scene/resource/command before launch.

Matrix: archived current and old plane sensor poses, each with Euler pitch
offset exactly -5 degrees and +5 degrees (four NEW poses, unchanged sensor
origin and other Euler components). Same 360x32 angular grid, range, finite
20m plane, actual per-world transform. Compare nearest-only and V2 candidate
at identical optical calibration and indexed publisher: eight native worlds,
three frames each. Add one current-pose plane with vertical samples=1 and
min=max=0; same two modes (two further worlds, three frames). Total ten,
90s capture +40s teardown each, wall<=1800s, disk<=1GiB. Retain every failure.

Candidate source: projection_ab01/interpolated_resources with the sole
additional guard `texSize.x<3 || texSize.y<3 -> nearest`. Same compiled
projection library/indexed publisher. Original nominal plane/raised control
reuse is source-conditional: guard inactive at their archived dimensions;
retain all original numerical and boundary results, including failures.

Per-frame gates for each NEW 32-row view:
1. Native capture exit0, expected libraries mapped, all input hashes equal,
   three frames, zero residuals. First/steady XYZ and finite masks identical.
2. Actual declared ray directions <=2e-7 rad (index-derived, no accumulated
   float angle). Candidate/nearest finite masks equal; finite nonplanar
   fallback must match nearest XYZ exactly when samples exist. Empty fallback
   set is not_evaluated for that variant; archived nonempty controls retained.
3. Finite analytic floor intersections whose XY lie on the authoritative
   active floor footprint (length/width/chamfer from archived geometry) are
   the measurement domain. At least100 such rays per view. All must return
   finite, and all plane-normal errors<=20um. Also report global numerical
   regressions separately; do not change or hide those diagnostic failures.
4. Feed all native frames through the unchanged installed O owner with the
   archived authoritative configuration, observed-only startup. Exactly three
   INTEGRATED receipts and observed revisions1/2/3; zero occupied active cells,
   >0 known free, all cell identities/unknown counts and surface retained.
   Analytic plane control through same adapter must pass the same assertions.

One-row gates: dimensions360x1, three complete stable frames, finite count>0,
index-derived direction error<=2e-7rad, masks equal between modes. This tests
supported row shape, not full coverage or readiness. Full O floor gates are
not applied to this sparse sensor variant.

Aggregation: AND of finite behavioral controls, not a population reliability
estimate. All minima explicit; missing sample => not_evaluated, never pass.
No repeated scored trials or unchanged native retry. Collector faults retain
their attempted commands and require a fresh directory.

Artifacts: plan/commands/hashes/SDF/cloud3frames/native logs/per-frame metrics,
analytic+native O DTOs, complete cells/surface and receipts. Bound readback
data to all three frames (no continuous recording). Compilation uses existing
owner_replay.cpp + installed libs; no live ROS graph needed for O replay.

After pass: qualify retained true raised positives and fallback controls;
vendor only the justified implementation, clean full build/install checks,
actual installed library controls, fresh freeze and rehearsal. Product scoring
and capacity remain not_evaluated until that separate gate is satisfied.
