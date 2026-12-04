# Review historical placement decision recomputation

- role: reviews
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Read recompute report, KR coverage and input inventory. Adopt4523.8s driver
span and4497.3s cycle sum with the declared boundaries. Native substage costs
remain missing; no performance/capacity/reachability claim follows.

## Pointers

- docs/status/PLACEMENT_DECISION_RECOMPUTE_20261203.md
- docs/status/evidence/placement_decision_collection/h_recompute_20261203/kr_coverage.csv
- docs/status/evidence/placement_decision_collection/h_recompute_20261203/input_inventory.json

## Result

Four missing metrics are T16 checker classifications, C12 blocking-cell identity,
C14 map body for geometric ablation and C20 three-timepoint map states.
Audit original CDR/map/scene archives before new capture: absence from trace
alone is not proof of absence from the full run archive.
96 exact mismatches with generated points do not prove missing feasible coverage;
reference points have not been checked. Above-target nominal gap is a proxy,
not proven recoverable space. Prioritize score/stop semantics, then recover
frozen map inputs and geometry admission, then bounded full motion replay.
No code changes or new experiment. Existing historical report left unchanged.
