# 2026-11-14 -- G physical measured endpoint semantics

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: G-PHYSICAL-SEMANTICS
- base_revision: 65c9a31b3e45505345d0622670c91863c8931d3f
- started_at: 2026-11-14T18:18:42.985078+08:00
- completed_at: 2026-11-14T18:39:10.666680+08:00

## Summary

Measure near-wall hit loss and align physical endpoints/input admission with O.

## Requirement

Frozen finite physical semantics plan; no simulation-derived perception tuning.

## Changed

Native-grid physical ray preparation and thin owner integration retain near-face ordinary hits; LiDAR finite/nonzero admission now matches O. Production acquisition wrapper moved out of legacy conservative helper; updated exact oracle tests and cargo_grid.md. No estimator, fusion threshold, margin or rounding changes.

## Verification

`scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/g_physical_semantics/run_tests.py source source03`:149 tests+22 subtests pass.

`scripts/production/build.sh --evidence docs/status/evidence/loading_tolerance_go/20261114/build74`:exit0,2144 source files stable.

`scripts/production/run.sh /usr/bin/python3 docs/status/evidence/loading_tolerance_go/20261114/g_physical_semantics/run_tests.py installed installed02`:149+22 pass, zero failure/error/skip.

`.../probe.py .../before.json` and `.../probe.py .../after.json` (full commands in REPORT.md): same12cases, nine near-face misses repaired. Actual O core12endpoint and5input cases pass; compile/run receipts retained. Independent256-case voxel oracle passes. Six installed runtime modules match source bytes.

## Result

Pass at `32c071fa490fa15786e4073b5c0db7e6b036500c` for the frozen finite physical semantics matrix. G explicit-empty initialization, default production backend selection and full-model three-box execution remain pending. Parent goal active; no real sensor-error, reliability or speedup claim.

## Pointers

- docs/plans/LOADING_G_PHYSICAL_SEMANTICS_20261114.md
- docs/status/evidence/loading_tolerance_go/20261114/g_physical_semantics/

- docs/status/evidence/loading_tolerance_go/20261114/g_physical_semantics/REPORT.md
