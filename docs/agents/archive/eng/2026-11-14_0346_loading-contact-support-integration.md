# 2026-11-14 -- shared horizontal contact support

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: LOADING-TOLERANCE-GO-20261113
- subtask: S2-CONTACT-SUPPORT-INTEGRATION
- base_revision: 7ff68fa1ee701ed5027fa837241fee8d7a8c2973
- started_at: 2026-11-14T03:36:57+08:00
- completed_at: 2026-11-14T03:46:36.218321+08:00

## Summary

Shared native contact area/centre geometry across production scoring, prepare and
runtime; existing0.6 retained, lower ledges excluded from contact but not obstacles.

## Requirement

LOADING_CONTACT_SUPPORT_INTEGRATION_20261114.md, reviewed contact definition and
unchanged native origin/full-volume/unknown/motion rules. No sim/perception tuning.

## Changed

- horizontal_contact_support.py, SelectedPoseAdmission, production query dependency.
- solver injection, install guard, focused contact and diagnostics tests.
- Normative placement and short rule; legacy direct offline semantics retained.

## Verification

-339source/339installed pass;244 exact contact+origin case outputs equal.
-34original leases/12 comparisons reference/source/installed parity,376 raw hashes.
- Build38/233install checks;2092source hashes stable; diff check pass.
- First installed wrapper path error retained,0tests; corrected wrapper only.

## Result

- pass at a07631484813ed2ee401b745025eadcebfa5f231, scoped offline integration only.
- Live complete-model O, triggered recovery and G/O remain open.

## Pointers

- docs/status/evidence/loading_tolerance_go/20261114/CONTACT_SUPPORT_INTEGRATION_REPORT.md
- docs/status/evidence/loading_tolerance_go/20261114/contact_support_integration/manifest04.json
