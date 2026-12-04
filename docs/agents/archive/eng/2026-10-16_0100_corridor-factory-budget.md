# 2026-10-16 -- Corridor factory and request budget

- role: eng
- agent: codex
- model: gpt-5
- cli: codex
- status: open

## Summary

Committed explicit experiment factory and per-request corridor deadline at
91397979 in /tmp/elfin-bounded-cartesian-g1. Production default remains legacy.
No native planning RPC, simulator or motion was started in this increment.
The experiment goal remains incomplete.

## Verification

- Factory plus edge integration tests: 18 passed. Tests exercise explicit
  opt-in, separate graph identity, reserve-aware request deadline and refusal
  before a request budget is established.
- Clean-environment independent build: nine packages; 87 focused corridor
  tests passed; installed ROS request/CDR smoke passed. This smoke makes no
  service call and does not establish native planning validity.
- Earlier source regression for the factory edits: 967 passed, 11 failed,
  four native tests deselected; baseline 880 passed with the same 11 failed
  IDs. No new failing IDs. The additional factory test was run separately.
- git diff --check passed before commit. Independent install rebuilt;
  master and shared install directories were not changed.

## Remaining

- Exact historical Cartesian failures have not yet been frozen into six
  faithful edge fixtures. Rounded diagnostic rows are insufficient.
- Awaiting the requested clarification on bounded offline fixture acquisition
  if historical captures cannot supply exact edges. No acquisition was run.
- The 36 edge trials and conditional eight Select trials remain not_evaluated.
  No recovery rate, latency benefit or full-route compatibility claim.

## Pointers

- docs/plans/bounded_cartesian_corridor_experiment.md
- docs/agents/discuss/2026-10-16_0010_bounded-cartesian-g1.md
- docs/status/evidence/bounded_cartesian/g1/factory_budget01/
- docs/status/evidence/bounded_cartesian/g1/regression/comparison.json
- 91397979
