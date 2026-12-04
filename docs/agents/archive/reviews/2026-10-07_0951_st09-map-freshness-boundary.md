# 2026-10-07 -- Map freshness and validity boundaries

- role: reviews
- agent: codex
- model: gpt-5
- cli: codex
- status: done

## Summary

User-reported evidence review only; no raw artifact audit, code change or simulation. Four conclusions remain separate: occupancy collision negative control passed; the old saved request solved twice; partial online timing does not account for the full request; online GOAL_STATE_INVALID remains unexplained without its submission scene.

The old successful pose exists near-identically at index 7 of the new request, where MAP_STALE_REPEATED rejected it at acquisition_age about 69.3 s against 10 s. This is a directly observed obstruction, not evidence of insufficient geometric candidates. The timestamp-refreshed 26-candidate replay is a counterfactual feasibility check, not fidelity replay. It changes freshness and omits 198 candidates.

Prioritize the map lifecycle: capture acquisition, request admission, per-candidate checks and execution admission on the same clock; establish whether the map was already stale at entry or aged during search. A 180 s search must have an explicit freshness policy. Keep original acquisition timestamps; acquire genuinely new observations when required, and define bounded restart or revalidation when snapshot content changes. Do not simply renew timestamps or exempt old scenes from execution validation. Same revision and equal cell count do not prove unchanged geometry, as six cell heights differ here.

Separately reconcile MoveGroup success with validator COLLISION on elfin_base / robot_pedestal. The rebuilt scene did not reproduce the online target-dependent rejection. Compare effective scene transforms, ACM and collision policies at both consumers before changing allowed collisions. If this is intended fixed mounting contact, its narrow allowance requires model/contract justification and consistent application, not a blanket collision bypass.

Capture code is source-only: install and behaviourally verify bounded submission capture before another diagnostic online run. Save the full candidate input once (224 candidates as reported), with attempted rows separately. Record non-overlapping wall-time stages for the entire request. Reported 89.0 + 20.5 = 109.5 s; if 121.9 s includes other recorded work, label the additional 12.4 s and the approximately 58.1 s remainder explicitly.

No n=3 launch or planner redesign recommended now. Close freshness semantics and collision-policy consistency first, then verify a complete captured second-box request with genuine map timestamps.

## Pointers

- `docs/agents/reviews/2026-10-07_0931_st09-online-portal-rejection.md`
- `docs/agents/discuss/2026-10-04_1710_st09-i-g3-fix-g2.md`
- `docs/architecture/placement.md`
- Reported evidence lineage: `g3_twobox_rehearsal_20261007b/goal_state_invalid.json`.
