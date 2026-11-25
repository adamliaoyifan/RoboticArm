# 2026-11-26 -- Integrate scoped sensor sampling repair

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- base_revision: 3f15dc70

## Summary

Codex owns engineering/review/test by user authorization; no independent-review
claim. Integrate only fixed optical projection, coplanar inverse-depth sampling
and indexed-angle publishing. Unknown, support, collision margins and packing
policy remain unchanged. Full build/freeze/scoring is still pending; historical
original3 FAIL is retained and capacity is unstarted.

## Changed

- Existing rendering vendor gains one patch; no alternate renderer or runtime
  feature flag. Nonplanar/invalid/undersized neighborhoods retain nearest data.
- New narrow sensors vendor builds only the pinned 6.9.0 GPU lidar component,
  with colcon installation/environment hooks and a checked base ABI.
- Build selection, install parity and actual loaded-library readiness include
  that component. The existing readiness test covers missing, stale, duplicate
  and mismatched sensor libraries.
- Closest build/runtime/provenance documentation records the scope and retained
  global numerical failures. No model-specific floor correction or point deletion.

## Verification

First-pass trace: two worlds, three frames, XYZ bit-equal to original candidate;
all four residual regression rays already have first-pass texture error.
Reciprocal-W experiment failed and was not integrated.

Prospective consumer_scope01: four new +/-5 degree views, plus one-row shape,
nearest/candidate pairs (ten worlds). Each full view has335–626 footprint rays;
max normal error2.97–5.23um against unchanged20um bound. Installed O sees
nearest false-floor counts15/35/1/3 and candidate0/0/0/0; analytic controls pass.
All36 new O integrations complete. Prior true obstacles remain preserved.

Clean focused colcon build of both packages passed65.89s, source unchanged.
Actual installed five-fixture/three-frame outputs match prototype XYZ exactly,
including raised obstacles and one-row shape; original intensity is preserved,
all required libraries mapped, zero residuals.41 focused runner tests passed.
Two earlier test invocations had environment/collection errors and are retained;
they are not product failures or successful test attempts.

## Pointers

- `docs/agents/reviews/2026-11-26_0543_sensor-consumer-acceptance-scope.md`
- `docs/status/evidence/capacity_closure/20261125/provenance_diagnostic/analysis/sensor_direction/consumer_scope01/verdict.json`
- `docs/status/evidence/capacity_closure/20261125/provenance_diagnostic/engineering/precision_install/native/verdict.json`
- `docs/agents/eng/2026-11-25_2100_capacity-monitor.md`
