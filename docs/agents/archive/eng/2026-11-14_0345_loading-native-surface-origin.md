# 2026-11-14 -- native surface origin

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-NATIVE-SURFACE-ORIGIN
- base_revision: 98ad18f5003b4aa52db514588fd85a58bc0b04e7
- started_at: 2026-11-14T03:18:05+08:00
- completed_at: 2026-11-14T03:32:46.527388+08:00

## Summary

Retain declared native origin throughout selected support, generated centres and
edge scans; preserve legacy absent-origin fallbacks and all admission policies.

## Requirement

Coordinate conformance per LOADING_NATIVE_SURFACE_ORIGIN_20261114.md; no deployment
constants, resampling or widening support/collision rules.

## Changed

- Shared luggage_packing/surface_grid.py and selected/solver consumers.
- Focused native-origin behavioral matrix, install module check, placement architecture.

## Verification

- Before36fail/80pass; final210source/210installed pass,140 exact new cases equal.
-34 retained leases/6 maps/12 comparisons;376 original raw objects verified.
- Build37 pass,2090 source hashes stable;232 install checks; diff check pass.

## Result

- pass at 7ff68fa1ee701ed5027fa837241fee8d7a8c2973; only coordinate unit closes.
- Third-box support_tilt_unsupported persists. No new live3box qualification.

## Pointers

- docs/status/evidence/loading_tolerance_go/20261114/NATIVE_SURFACE_ORIGIN_REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/native_surface_origin/manifest03.json
