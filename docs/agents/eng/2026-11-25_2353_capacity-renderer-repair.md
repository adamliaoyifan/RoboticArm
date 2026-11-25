# 2026-11-25 -- Capacity renderer repair and direct continuation

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open

## Summary

Codex owns implementation, review and test by explicit user instruction; this
is not independent acceptance. Q7 coverage1 PASS and original3 FAIL are retained.
No new scored boxes have run. Exact release-admission provenance isolated ten
new sensor iz0 cells; 78 recorded offending endpoints all use the final Livox
horizontal ray. Native static controls reproduce the renderer's preceding-ray
range/last-ray direction mismatch. A pinned upstream patch repairs that mapping
and UV boundary roundoff, without occupancy deletion or safety-policy changes.

The offline colcon vendor package builds without network access and installs its
paired core/plugin/resources/hooks. Native installed-package controls pass11/11;
the scoped runner suite passes28/28 after documented test-fixture setup errors.
Failed patch/native loading attempts remain in evidence. Broader product and
capacity behavior remains untested on this change.

## Acceptance

1. Freeze a new isolated commit/install; bind local vendor archive/patch and
   actual mapped core+plugin hashes. Leave old cache/receipts/FAIL unchanged.
   Full production build exit0, no concurrent source changes; official install
   check all pass. Repeat the previously scoped395 installed regressions, plus
   changed runner tests, with exact collected/executed IDs and all attempts kept.
2. Fresh non-scored rehearsal, startup/capture/loaded-library health and owned
   teardown all pass. Startup work is wall-clock bounded at900s; no scored retry.
3. Reuse Q7 workload profiles, entry survey/recovery policy and limits verbatim:
   coverage1 once, then original3 once only if coverage1 completes. Both require
   every planned box completed, capture complete and zero residuals. These are
   finite case requirements, not a population success-rate claim. The change
   fixes sensor generation; no retuning strategy, margins or unknown semantics.
4. Only after those gates, run each balanced mixed seed0/1/2 once to its first
   explicit stop or30 boxes. Future order belongs only to generator/evaluator.
   Before capacity require30-box storage projection<=128GiB and free>=148GiB;
   preserve20GiB reserve. Each case retains raw failures, occupancy identities,
   candidate/IK/connection/admission/trajectory timings, attachment/release,
   capture and final layout through existing production owners/report tools.
5. Separate product, capture and task verdicts. Report successful prefixes,
   timing distributions and exact stop causes; bounded search is not physical
   capacity. Connection changes remain unverified until actually exercised.
   Required metrics with no samples remain not_evaluated. Maximum94 new box
   attempts in this new generation; previous two Q7 attempts remain in ledger.

## Verification

Native g2/g3 used the wrong library; g4/g5 are genuine failed candidate patches;
g6 repaired geometry and g7 installed-package selection pass the same numerical
gates. Unaffected6901 finite rays per scene remain exactly equal; target-floor
max error0.289mm, raised-object max error0.344mm,32 first/last ray max difference
0.746mm. Single clouds are mechanism witnesses, not a reliability estimate.
Earlier cold-scene timing, static-scene startup and this sensor defect are not
merged into one cause.

Runner attempts01/02 failed collection;03 ran28 tests with seven missing-fixture
imports;04 uses the established five test-fixture directories and passes28.
No test/assertion/threshold was weakened. Premature v2 install and missing
upstream alias/install attempts are retained; final installs exit0.

## Pointers

- `docs/agents/eng/2026-11-25_2100_capacity-monitor.md`
- `docs/agents/discuss/2026-11-25_1946_current-policy-capacity-closure.md`
- `src/vendor/ignition_rendering_vendor/PROVENANCE.md`
- `docs/status/evidence/capacity_closure/20261125/g3_failure_review/RENDERER_REPAIR.md`
- `docs/status/evidence/capacity_closure/20261125/g3_failure_review/native_g7_verdict.json`
- `docs/status/evidence/capacity_closure/20261125/g3_failure_review/manifest.sha256`
