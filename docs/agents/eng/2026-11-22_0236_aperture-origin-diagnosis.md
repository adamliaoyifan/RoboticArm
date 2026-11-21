# 2026-11-22 -- Full-aperture origin comparison

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done
- parent: PACKING-SEARCH-20261119
- subtask: ADMISSION-ROOT-REPAIR
- base_revision: fbec90acf4a96d70df29cbe946a9b30e6558ce77
- started_at: 2026-11-22T02:28:31+08:00
- completed_at: 2026-11-22T02:39:56+08:00

## Summary

Five full-aperture intents supplied no improvement witness in the fixed domain. Three seed refinements converged; two did not. No native request or runtime edit was spent on the worse/unrefined alternatives. Next compare partial framing as a separate bounded intent decision, not a hidden fallback.

## Requirement

Execute generation3 plan `a43834c3e2aa858fd59b2efba7770221d3974d05` within the original eight-hour deadline. Use calibrated opening, measured inputs, actual robot and public scene priors; do not alter safety semantics, add actions or launch live cases.

## Changed

Only diagnostic code/evidence and this note. The five-cell result and ranking are frozen before possible native work. Runtime remains `04155d5f`.

## Verification

`commands/five_origins01/result.json` retains the exact official-environment command, exit0,13.73s wall time and454864KiB child maxRSS. Baseline camera pose matches archive within1e-9m/rad; analytic segment/triangle controls pass; all five framing projections pass. Three converged candidates predict125/71/12 visible sparse-floor points out of240. The two failures are not reachability verdicts. New native/map/admission/action/scored counts are0.

## Result

Diagnostic matrix completed, pass at833524a8404cb3c650b68f85f67f7730db7834f1; no improved intent found in these five samples. This is not continuous-space completeness, physical impossibility, observed map gain or product acceptance. See the frozen result and report before changing the candidate domain.

## Pointers

- `docs/plans/PACKING_VIEWPOINT_DIAGNOSIS_20261122.md`
- `docs/agents/discuss/2026-11-22_0228_aperture-origin-g3.md`
- `docs/status/evidence/packing_admission_repair/20261122/viewpoint_followup/REPORT.md`
- `docs/status/evidence/packing_admission_repair/20261122/viewpoint_followup/camera_origins.json`
- `docs/status/evidence/packing_admission_repair/20261122/viewpoint_followup/matrix_freeze.json`
