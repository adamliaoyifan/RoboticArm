# 2026-11-26 -- Preserve certification time after regional search

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: open
- base_revision: eb1ba6e2363b6911d7006682d57d86f340e15e21

## Summary

Precision generation single PASS, original3 FAIL2/3; box3 stopped during prepare.
Capture/timing complete, zero residuals, post7,534 identity pass. Capacity never
started. The eight-branch cap was the final stop label, not the whole mechanism:
last carry succeeded, time parameterization crossed its candidate slice by2.72ms,
and certification started after that slice. Scored layout search discarded the
existing5s certification reserve although total300s had not expired.

The repair gives a timely geometric route its existing certification reserve,
capped by the request deadline. No branch credits, total budget, safety policy,
geometry, sensing or ranking changes. Late geometry remains rejected. README
and five deterministic boundary controls are updated together.

## Verification

Before fix: four new controls fail, one passes. After fix: five pass. Scoped
planner/schedule/coverage/certification/finalization regression120 passes.
Two broader-test invocations failed collection because the fixture search path
was incomplete; both logs and launcher versions remain, no assertions changed.

Unissued box3 reconstruction preserves exact six-leg knot counts/durations,
each archived scene, original-scene guide recheck, geometry digest, model and
endpoint/aperture FK. Three native RPC controls on the installed actual model:
archived positive pass0.984s; box3 full chain pass1.100s (carry10,624 samples);
injected obstacle refuses with COLLISION0.974s. Zero native residuals. Two
pre-RPC extraction errors (wrong service family, wrong diagnostic string) are
retained; no native run was retried. This establishes finite native feasibility,
not an issued live plan or changed historical score.

Next: clean build/install/freeze, fresh rehearsal and a new once-only scored
ladder. Codex owns eng/reviews/test by user authorization; no Claude dispatch or
independent-review claim. Existing capacity timer remains active.

## Pointers

- `docs/status/evidence/capacity_closure/20261125/precision_generation/REPORT.md`
- `docs/status/evidence/capacity_closure/20261125/precision_generation/failure_review/`
- `docs/agents/eng/2026-11-25_2100_capacity-monitor.md`
