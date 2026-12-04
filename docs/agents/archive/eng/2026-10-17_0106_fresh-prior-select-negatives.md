# 2026-10-17 -- Fresh prior Select chain and native refusal cases

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Fresh prior from exact_prior_native01 cold computation selects the same C064_054 grasp/slot as the captured run; choice, surface and model identity agree. At clean 05ad1ae2, fresh_prior_select01 feeds this newly computed reply through hardware replay_place/plan_attached_box to real ROS Select/native certification. Generated request equals captured Select and all eight edges certify, elapsed4.018s. This connects computation to planning rather than treating separate successful calls as chain evidence. No motion or scored latency claim.

02276699 adds --negative-checks to exact_prior_replay: persist deliberately perturbed map revision and unconfirmed fixture publication separately from measured inputs. Clean exact_prior_negative01 cold5.655s/cache0.496s both READY21choices; stale revision rejected with snapshot identity mismatch, unconfirmed map rejected with NO_CONFIRMED_OCC_SNAPSHOT, both zero choices/cache_hit=false. Seventeen focused surface/request tests pass. Both owned domain8 replays torn down with zero residuals. Fixture confirmation setting remains an explicit replay assumption.

Still incomplete: actual hardware deployment identity/input compatibility, candidate-retry binding matrix, original F1 complete regression/patch authorization, F0 requirement audit, frozen repeated F3 campaign and actual paired performance runner/workload collection. User hardware-input question remains pending, no answer inferred. Goal active.

## Pointers

- `docs/status/evidence/placement_prior/g1/fresh_prior_select01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/exact_prior_negative01/result.json`
- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/exact_prior_replay.py`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
