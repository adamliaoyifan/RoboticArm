# 2026-10-17 -- Exact measured prior cold and cache service replay

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

05ad1ae2 adds exact_prior_replay.py: measured captured Prepare request, baseline scene, exact volume response and pre-Select surface publications feed isolated production prior/checker nodes via read-only fixture providers. Request/surface/volume identity and native model hash checked. Owner require_confirmed_map=true is explicitly a replay assumption, not a fresh hardware observation. Original 10s/32-candidate bounds retained; no simulator, MoveIt execution or shared scene writes. 21 focused prior/confirmation/resource tests pass.

Clean exact_prior_native01 cold computation succeeds READY in 5.665s, 21 choices, 24 native collision calls. Same request cache hit succeeds in 0.497s, same 21 choices and zero collision calls. Candidate messages, snapshot ID and surface exactly equal between calls. Cold prior CPU5.58s/RSS334376960 bytes; cache prior CPU0.48s/RSS367210496 bytes (sampled aggregate peaks, not lifetime independent sums). Both resource windows complete, domain8 empty after owned teardown. This establishes online cold/cache behavior with captured measured inputs, not full end-to-end latency gain or deployment F2.

Next combine freshly prepared prior with complete Select, exercise native stale/candidate-retry cases, acquire deployment-compatible inputs, and finish original acceptance before the formal six-workload paired benchmark. User question about current hardware captures remains pending; no answer assumed. Goal active.

## Pointers

- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/exact_prior_replay.py`
- `docs/status/evidence/placement_prior/g1/exact_prior_native01/result.json`
- `docs/status/evidence/placement_prior/g1/exact_prior_native01/diagnosis.json`
- `docs/status/evidence/placement_prior/g1/exact_prior_native01/cold.resources.json`
- `docs/status/evidence/placement_prior/g1/exact_prior_native01/cached.resources.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
