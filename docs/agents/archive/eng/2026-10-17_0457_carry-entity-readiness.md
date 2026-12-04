# 2026-10-17 -- Confirm simulation carry entity replacement before attachment

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Previous turn captured an absent carried model after attach success. Commit de36ddc4 adds bounded fresh entity lifecycle checks: query current pose, delete once, observe actual absence, create once, confirm the same pose persists under existing tolerance/persistence settings. Query failures never mean absence; missing/ambiguous completion refuses readiness without issuing blind replacement retries. Cached spawn pose cannot mask an absent entity. Ten-second helper bound fits existing15s carry service response window; command discovery/response allowances share the remaining budget. Prior, OCC, collision policy and real hardware behavior unchanged. Owned rehearsal captures structured lifecycle trace.

24 behavioral tests cover delayed deletion, acknowledged-but-missing creation, unavailable queries, transient presence, command refusal, real carry callback failure/no state mutation and fresh-pose success; build/diff checks pass. An isolated native no-robot-motion probe at clean de36ddc4 spawns one box and switches carry/full masks254/255. Both transitions observe absence then two present samples and succeed in1.994/1.984s. Harness exits0 after15.467s; domains7/8 empty. This is one healthy native pair, not reproduction of the original rare loss or full-cycle regression. Formal F1/F2/F3/performance and historical47.3mm root cause remain incomplete. Goal stays active.

## Pointers

- `docs/status/evidence/placement_prior/g1/carry_entity_readiness01/tests_final.log`
- `docs/status/evidence/placement_prior/g1/carry_entity_readiness01/build.log`
- `docs/status/evidence/placement_prior/g1/carry_entity_native01/manifest.json`
- `docs/status/evidence/placement_prior/g1/carry_entity_native01/carry_replacement.jsonl`
- `/tmp/elfin-placement-prior-g1/src/luggage_gazebo/luggage_gazebo/entity_replacement.py`
