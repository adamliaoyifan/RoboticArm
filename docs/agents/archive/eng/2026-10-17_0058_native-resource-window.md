# 2026-10-17 -- Native Select resource collection rehearsal

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

32dceb37 adds optional --measure-resources to exact native replay. It samples the in-process route producer and owned MoveIt descendants over the request window, before teardown. Empty prior roots explicitly mean no live prior process, with prior_process_present=false; captured prior hints must not be treated as zero-cost measured preparation. 23 collector/benchmark tests and planning build pass.

Clean native_resources01 passes exact hardware-consumer request equality and eight-edge certification. Request elapsed 3.984 s; sampled window 3.997 s, observed CPU 2.48 s, aggregate RSS peak 686387200 bytes, 55 samples and six processes, no lost processes/read errors. Join of launch log process IDs to resource ownership confirms MoveGroup, native validator and two state/TF publishers were measured (plus producer/launcher). The separately captured live-process listing occurred during teardown and is not the ownership proof; resource_process_join.json is the correct join. Domain 8 empty after teardown. These are diagnostic measurements with capture overhead, no baseline/prior comparison or speedup claim.

Asked user asynchronously for current hardware scene/calibration/OCC/grasp capture paths: known recorded simulation identity differs from archived deployment identity. No answer assumed, no reauthorization required for ongoing offline work. Native online prior preparation, paired runner, actual six-workload freeze and original functional/deployment acceptance remain. Goal active, not blocked: independent offline work remains available.

## Pointers

- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/exact_route_replay.py`
- `docs/status/evidence/placement_prior/g1/native_resources01/result.json`
- `docs/status/evidence/placement_prior/g1/native_resources01/resources.json`
- `docs/status/evidence/placement_prior/g1/native_resources01/resource_process_join.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
