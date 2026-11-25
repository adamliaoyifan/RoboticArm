# 2026-11-26 -- Floor provenance and native sensor diagnosis

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- base_revision: fa4842c90b43dd185bf560467c983771be71eca2

## Summary

Codex continues engineering, review and testing under explicit user authorization; this review is not independent. Capacity has not started. The clock generation remains single-box PASS and original3 FAIL (0/3). One new non-scored diagnostic completed a full cycle with complete capture and timing; it does not replace the scored failure.

Two native defects are demonstrated separately: incremental float angle generation drifts from the declared grid; the internal renderer canvas creates first-frame-only returns. The latter has a narrow product patch and eight passing native controls. Steady planar accuracy remains under investigation. A combined projection/angle/interpolation candidate passes target-plane and real-obstacle interior controls but fails the global per-ray error-regression gate, so it is not integrated.

## Changed

- Previously committed `e9fafc5e`: bounded bottom-layer producer evidence and certification caller terminal records. No map or safety policy changes.
- Previously committed `fa4842c9`: native fixture reads a fresh lease; exact observation increment assertion retained.
- Committed `5d5fdcd1` (format-only `45cbb2bc`) vendor patch hides only the internal stitching canvas at creation. Colcon applies the patch; no system library replacement or manual product link is required.
- Native evidence includes original failures, diagnostic intensity labels, three-frame controls, source/resource/library identities and finite-world geometric measurements.
- The regression skill now requires separate first/steady-frame evidence and a finite-fixture oracle.

## Verification

The non-scored diagnostic used 424 installed regressions, 302 install checks, nine native controls, 17 official CLI controls and a fresh rehearsal. It completed prepare in 95.425 s, execute in 166.385 s and return in 26.614 s; all 7,484 post-run identities matched.

Canvas A/B controls at two poses pass eight checks: repaired first/steady frames are identical, steady data exactly matches the old renderer, and both original first-frame negative controls fail. A clean focused colcon build passed in 59.95 s with all source hashes unchanged. Eight further controls against the actual colcon-installed core/plugin passed, including mapped-library identity, first/steady equality and unchanged baseline steady data. Evidence is under `canvas_control01/` and `canvas_installed01/`.

Rejected candidates and limits are explicit in the diagnostic report. Native/live endpoint equality failed the 20 micrometre gate. Previous six-cell physical provenance is still unavailable. The corrected aspect candidate has 5–6 per-ray regressions per fixture; mostly finite-plane boundaries, plus a raised-box edge and one interior numerical residual. The later same-projection 10-world control passes all fallback/no-return invariants, but retains 1–3 per-fixture range regressions (maximum 0.1591/0.02185 mm) and full interpolated-plane normal errors 28.12/22.88 micrometres. The precision candidate is still unintegrated. No accuracy threshold was loosened, no occupied cell cleared, and no new scored run launched.

## Pointers

- `docs/status/evidence/capacity_closure/20261125/provenance_diagnostic/REPORT.md`
- `docs/status/evidence/capacity_closure/20261125/provenance_diagnostic/analysis/sensor_direction/canvas_control01/verdict.json`
- `docs/status/evidence/capacity_closure/20261125/provenance_diagnostic/analysis/sensor_direction/projection_control01/range_comparison.json`
- `docs/agents/eng/2026-11-25_2100_capacity-monitor.md`
