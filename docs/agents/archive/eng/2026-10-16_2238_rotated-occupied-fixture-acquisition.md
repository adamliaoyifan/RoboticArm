# 2026-10-16 -- Rotated occupied-scene fixture acquisition

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

ad1fa384 adds bounded one/two-box rehearsal and exact runtime identity capture. The existing cargo driver retains placed cargo and measured OCC. Frozen acquisition configuration uses two carryon boxes, yaw 0.35 rad, RNG seed 1701, unchanged 60 s Select budget. This is unscored fixture acquisition, not an accepted F3 scenario.

First run stopped before pick: YOLO_NOT_READY, fresh semantic image stamps and zero detections over the five-frame window. Existing place driver omitted RGB/depth/mask at that gate, so evidence could not distinguish occlusion from model miss. 89283cc6 adds stamp-pinned failure-frame dumping before any further run. 11 focused tests/build pass. Second run passed perception and pickup, adopted candidate C072_060 / slot c017_003_f0_h0, but Select returned NO_FEASIBLE_ROUTE. Graph diagnostics show three attempted PORTAL_TRANSIT edges (two success results, one MoveIt -2), no completed insertion chain, and 58.976 s remaining of 59.858 s. Thus this is not total-budget timeout; physical infeasibility is unproven. Exact service/cert/scene inputs and runtime identity retained. No second box reached; occupied-scene F3 requirement remains untested.

Both exclusive stacks stopped with no domain 7 residuals. No thresholds, budgets or planning behavior changed. Next diagnose incomplete entry-chain connectivity from this exact rotated request instead of resampling a simpler orientation. Goal remains active; F1/F2/F3/performance outstanding.

## Pointers

- `docs/status/evidence/placement_prior/g1/rotated_occupied_fixture01/input.json`
- `docs/status/evidence/placement_prior/g1/rotated_occupied_fixture01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/rotated_occupied_cycle01/cycle/trials.jsonl`
- `docs/status/evidence/placement_prior/g1/rotated_occupied_cycle02/dumps/box_00_paths/candidates.json`
- `docs/status/evidence/placement_prior/g1/rotated_occupied_cycle02/dumps/runtime_identity.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
