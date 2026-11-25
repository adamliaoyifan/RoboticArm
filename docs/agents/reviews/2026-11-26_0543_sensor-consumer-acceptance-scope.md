# 2026-11-26 -- Sensor repair acceptance follows the O consumer

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: open

## Summary

User authorizes Codex engineering, review and testing; this is same-owner
review, not an independent release. Capacity remains unstarted. No historical
FAIL is changed, and no safety/map threshold is changed.

The original PLANAR_REPAIR_PLAN requires <=20 micrometres floor ROI error,
<=1 mm true-obstacle interior error, seam/boundary preservation and no-return
controls. Later diagnostic plans added a full 20 m finite-plane, per-ray
non-regression requirement. That stronger gate is an engineering experiment,
not a demonstrated requirement of the O hull consumer. The extended gate
still FAILS; it must not be relabelled passed or omitted from disclosures.

Actual installed-O replay now separates application effects: nearest sampling
creates 19 false floor cells, while the interpolation candidate creates zero
and retains all analytic obstacle occupied keys, including a true iz0 hit.
First-pass readback is output-bit-preserving and locates residual error
already in rasterized texels; further nine-point averaging and reciprocal-W
experiments did not eliminate the global failures. Continuing to tune those
without an application requirement is not justified.

Prospectively authorize a **new, scoped qualification**, not a rejudgment:
four unmeasured view perturbations, exact physical planes, complete usable
floor footprint (broader than the original ROI), actual O consumer and a
one-row shape control. All old global numerical failures remain disclosed.
Product adoption requires the new controls plus original real-obstacle and
fallback controls and an installed build. No scoring is authorized by this
note alone. General renderer accuracy, hardware LiDAR accuracy, readiness,
whole motion and capacity cannot be inferred from these fixtures.

## Required tests

`consumer_scope01/PLAN.md` defines the exact matrix, prospective metrics,
sample minima, budget, failure retention and next-stage gate. A new failure
returns to engineering; no position may be dropped or tuned after results.
Candidate is the existing V2 interpolation + fixed optical projection +
indexed publisher + hidden canvas, adding only the generic <3 texture-size
fallback. Neither rejected least-squares nor reciprocal-W is selected.

## Pointers

- `docs/status/evidence/capacity_closure/20261125/provenance_diagnostic/analysis/PLANAR_REPAIR_PLAN.md`
- `docs/status/evidence/capacity_closure/20261125/provenance_diagnostic/analysis/sensor_direction/raster_trace01/analysis.json`
- `docs/status/evidence/capacity_closure/20261125/provenance_diagnostic/analysis/sensor_direction/owner_replay02/REPORT.md`
- `docs/status/evidence/capacity_closure/20261125/provenance_diagnostic/analysis/sensor_direction/consumer_scope01/PLAN.md`
