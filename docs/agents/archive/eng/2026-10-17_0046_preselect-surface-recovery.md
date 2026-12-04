# 2026-10-17 -- Exact pre-Select surface recovery

- role: eng
- agent: codex
- model: gpt-6
- cli: codex
- status: done

## Summary

Commit 7ec802f9840263b047631e10be5afdec0a29ebbf adds extract_replay_surface.py. It reads captured sqlite bags only, requires typed surface equality with the exact Select embedded message, validates legacy grid/geometry/known heights/confirmation against the typed record and preceding map stats, rejects ambiguous matching content, and preserves original JSON/CDR with hashes and receive stamps. No version relabeling, scene mutation or execution authority. Eleven focused join tests pass, including NaN and stale/pending input refusals.

Recovered successful rebuild_scene_cycle01 box0/box1 pre-placement map revisions 21/24 into preselect_surface_00/01, whereas post-trial dumps were revisions 24/27. At clean 7ec802f9, hardware_consumer_native03 replays box0 through hardware consumer -> real ROS Select -> eight-edge native certification successfully (3.847 s), with exact generated request equality and matching robot models. Domain 8 empty after teardown. Thus successful cycles now retain usable pre-placement replay inputs instead of depending on failed-case dumps. This is not hardware deployment F2 or a comparative performance sample.

Goal remains active. Missing unified functional/benchmark harnesses, F0 coverage audit, F1 complete original-geometry recovery, deployment-compatible F2 matrix, frozen repeated F3 campaign and paired performance remain acceptance work. Use recovered measured inputs for upcoming cases without substituting isolated replay for full acceptance.

## Pointers

- `/tmp/elfin-placement-prior-g1/scripts/placement_prior/extract_replay_surface.py`
- `/tmp/elfin-placement-prior-g1/tests/test_extract_prior_surface.py`
- `docs/status/evidence/placement_prior/g1/rebuild_scene_cycle01/preselect_surface_00/manifest.json`
- `docs/status/evidence/placement_prior/g1/rebuild_scene_cycle01/preselect_surface_01/manifest.json`
- `docs/status/evidence/placement_prior/g1/hardware_consumer_native03/result.json`
- `docs/agents/discuss/2026-10-16_1508_placement-prior-core-g1.md`
