---
name: elfin-regression-closure
description: Diagnose recurring failures or multi-round rework in the elfin workspace, audit acceptance tools, and turn demonstrated common causes into verified prevention. Use for explicit retrospectives or recurring repair, rather than routine first-time edits.
---

# Elfin regression closure

Resolve the repository root with `git rev-parse --show-toplevel`. Read
`docs/agents/INDEX.md` and `docs/architecture/validation.md`; follow their task
lifecycle and evidence pointers. The historical case catalogue is
`docs/status/reviews/MONTHLY_REWORK_REVIEW_20261117.md`.

For a retrospective, freeze the requested time window, local-ref scope and dirty
state before analysis. Index commit subjects and dated notes, then inspect
primary records and relevant diffs for candidate families. Count search hits
as leads, not bugs. Separate requirement changes, valid exploration, tool bugs,
product bugs and incomplete evidence. Record unavailable chats, discarded edits
and missing original bytes as limits; do not manufacture effort totals.

For an active recurring repair, identify the violated invariant and trace the
whole producer → transport → actual consumer → verdict path. A second local
repair calls for that trace, not another guess at the latest symptom. Compare
competing explanations against the first failing event and preserve the exact
consumed input before another live attempt. Teardown errors and topic presence
alone are not causal proof. Simulation authorization and exclusivity remain
governed by the existing lifecycle rules; this skill grants no extra actions.

Connect each proposed common cause to independent observed cases. Choose the
smallest enforceable prevention: an existing-tool invocation, a boundary
regression, a rule at its owning document, or a focused reusable automation.
Avoid adding prose that repeats a rule already present; identify where it was
not enforced. State what the prevention would catch and what it cannot prove.

When changing a judge or runner, qualify healthy and negative cases through
its real CLI, checking exit status, verdict and the specific violated rule.
Use `scripts/validation/gate_controls.py` with a caller-owned control matrix;
read `docs/architecture/validation.md` for its schema and limits. Preserve all
failed controls. A healthy factory is appropriate in tests, never as a source
of observed production facts. Do not route a control through a private helper
and claim coverage of an official path it never called.

Reuse archived failures offline first. For changed runtime code, use the
existing production build/install parity checks and retain affected-scope
evidence. Keep collector identity separate from judge identity. Write a new
rejudgment result; do not overwrite historical verdicts or substitute current
hashes for missing original ones. New live cases require their existing
rehearsal, capture-health and freeze gates, not merely this skill's controls.

Finish with a case-to-cause-to-prevention ledger, actual command results,
remaining `not_evaluated` items, and a role note. A scoped tool or finite
regression pass must retain its scope in the task Result and user report.
