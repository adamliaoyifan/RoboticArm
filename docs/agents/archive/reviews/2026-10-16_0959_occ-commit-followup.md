# 2026-10-16 -- Occupancy commit follow-up review

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Reviewed 0bf3053ff7da8f0211797ecc30ef36e89ac4d5ef. Production pack missing-anchor
rejection, selection audit refresh, and success-only local append address
the three driver findings. NaN/infinity and excessive tolerance are rejected.
One service-boundary validation hole remains: negative finite tolerance
still skips the anchor gate despite the new comment declaring only zero
as legacy. Treat this as P2; the normal pack caller sends positive 0.10.

## Verification

- Re-ran both focused test files: 22 passed, no skips.
- Invoked the actual mapper callback through the existing test fixture with
  tolerance=-0.1 and a 0.65 m slot/anchor discrepancy: accepted=True,
  marks=1. Add a negative-tolerance rejection before the optional gate and
  assert zero marks/revision changes on rejection.
- No simulation, product edits, merge, or broad regression rerun.
- The unrelated motion_planner_node.py edit was not touched.

## Remaining Scope

Zero-tolerance legacy remains available at the service, independently of the
pack compatibility environment variable. Therefore the verified-evidence
invariant is currently enforced by the pack caller, not globally by the occ
owner. Evidence session/box binding remains explicitly deferred to Plan B.
The 0.30 m ceiling limits a caller's tolerance but does not establish a
product accuracy requirement. The ledger stores an agreement summary, not
the measured coordinates or a resolvable verify evidence record.

## Pointers

- `0bf3053ff7da8f0211797ecc30ef36e89ac4d5ef`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_perception/scripts/cargo_volume_mapper_node.py:738`
- `/tmp/elfin-master-pack-baseline-g3/src/luggage_gazebo/scripts/pack_eval_driver.py:390`
- `docs/agents/reviews/2026-10-16_0936_occ-commit-review.md`
