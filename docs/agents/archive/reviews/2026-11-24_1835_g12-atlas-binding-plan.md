# 2026-11-24 -- Correct G12 atlas identity diagnosis and next plan

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Updated the future repair/acceptance plan after independently checking the
analysis amendment (SHA-256 `9fc5cf28f77b4f4853bd78c1c21129c6fe2d04c65a5fe148a2588386d784cd31`).
The model identity is raw robot URDF+SRDF, not a box model. This archived pair
differs only in the Gazebo controller YAML path; both referenced files contain
identical bytes. Nine audit checks pass. This proves this atlas qualification
refusal's identity difference, not the cause of every online IK failure.

The plan separates raw execution identity from versioned atlas reuse identity,
preserves all source artifact qualification layers, requires real installed
consumer activation before an atlas-required experiment, and isolates carry
replay before search tuning. A narrow prevention rule was added to the existing
validation architecture. No product files, old receipts, frozen plan, evaluator
REPORT or verdicts were changed. No simulation/native calls or new eval dispatch.

## Acceptance

- `audit01.json` records nine passing comparisons with all consumed input hashes.
- `verify_review.py` checks actual refusal in the archived prepare trace,
  remeasures audit inputs and checks historical report/plan/freeze bindings.
- Actual results: 19/19 review checks and 1/1 scoped role-note check pass;
  actual refusal is trace row0. Old REPORT still matches its original manifest.
- O2–O5 remain unexecuted. C1–C14/A1–A6 are future implementation controls,
  not coverage claimed by this document review.
- Historical g2 coverage1 product FAIL, later not_evaluated and P1 need0
  remain unchanged. No automatic receipt regeneration or global path stripping.

## Risks

Canonicalization can accidentally erase physical dependencies. Keep raw plan
certification unchanged, qualify dependency content changes as negatives, and
keep atlas hints subject to current native collision/route certification.
Old analysis sections I–IV contain superseded claims; section V and this review
govern future planning. Historical failures outside this archived pair have not
been independently assigned the same cause.

## Pointers

- `docs/status/evidence/g12_atlas_binding_review/20261124/PLAN.md`
- `docs/status/evidence/g12_atlas_binding_review/20261124/audit_binding.py`
- `docs/status/evidence/g12_atlas_binding_review/20261124/audit01.json`
- `docs/status/evidence/g12_atlas_binding_review/20261124/verify_review.py`
- `docs/status/evidence/g12_atlas_binding_review/20261124/verification01.json`
- `docs/status/evidence/g12_static_sync_repair/20261124/claude_eval/ANALYSIS_candidate_selection.md`
- `docs/agents/discuss/2026-11-24_1735_g12-static-sync-live-claude-g2.md`
- `docs/architecture/validation.md`
